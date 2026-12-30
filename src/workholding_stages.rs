//! Multi-Stage Workholding Planner, Compile-Time Coverage/Transition Proofs,
//! and Automatic Operation Splitter for ClearNC (`mill_3axis`).
//!
//! Enables a setup to declare `workholding { stages: [ stage(...), stage(...), ... ] }`
//! with 2, 3, or N in-place clamp configurations (supporting `mirror: [x] | [y] | [x, y]`).
//!
//! Guarantees enforced at compile time:
//! - `CNC-M17`: 100% coverage — no machined hole, contour segment, pocket, or face area
//!   may be blocked by active clamps (including cutter + shank + holder clearance) in ALL stages.
//! - `CNC-M18`: Disjoint consecutive transitions — `Stage[k] ∩ Stage[k+1] == ∅` in XY
//!   (unless `allow_overlapping_stages: true`) so the operator can tighten Stage `k+1` clamps
//!   BEFORE removing Stage `k` clamps without ever unclamping or shifting the workpiece.
//! - `CNC-M07`: `safety.retract_z` must strictly clear `max(clamp.z_top)` across all stages.
//! - `CNC-M19`: Warning if any stage has fewer than 2 clamps.
//! - `CNC-M20`: Advisory warning if a finish face/profile pass is split across stages.

use std::collections::{BTreeSet, HashMap};

use crate::compiler_mill3::{contour_paths, ContourPath2D, PathSeg2D};
use crate::diagnostics::ValidationReport;
use crate::expander::{
    EvalVal, EvaluatedContour, ExpandedOp, ExpandedProgram, ExpandedSetup, ExpandedStep, Transform2D,
};
use crate::geom2d::{
    contour_is_pre_offset, contour_to_polygon, parse_eval_vertices, point_in_polygon,
    point_to_segment_dist, polygon_bounds, tessellate_loop, DEFAULT_ARC_SEGS,
};
use crate::gouge_verify::signed_dist_contour;
use crate::units::{Dimension, Quantity};
use crate::validator::{parse_tool_holder_stages, resolve_op_points};

/// Default extra radial clearance beyond tool/shank/holder radius around active clamps.
pub const DEFAULT_CLAMP_CLEARANCE_MM: f64 = 2.5;
/// Default XY overlap where split `face_mill` or contour segments rejoin across stages.
pub const DEFAULT_BLEND_OVERLAP_MM: f64 = 4.0;
/// Default outward overhang past the workpiece edge toward the T-slot for edge-relative clamps.
pub const DEFAULT_CLAMP_OVERHANG_MM: f64 = 40.0;
/// Default outer diameter of a protruding clamp threaded stud + flange nut/washer (M12/M16 hardware).
pub const DEFAULT_STUD_DIA_MM: f64 = 22.0;
/// Minimum recommended strap-clamp bite on ferrous/work-hardening alloys (steels, stainless, titanium, cast iron).
pub const MIN_CLAMP_BITE_FERROUS_MM: f64 = 10.0;
/// Minimum recommended strap-clamp bite on non-ferrous/polymer materials (aluminum, brass, copper, plastics).
pub const MIN_CLAMP_BITE_NONFERROUS_MM: f64 = 8.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum ClampEdge {
    PosX,
    NegX,
    PosY,
    NegY,
}

impl ClampEdge {
    pub fn parse(raw: &str) -> Option<Self> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "+x" | "x+" | "pos_x" | "right" => Some(Self::PosX),
            "-x" | "x-" | "neg_x" | "left" => Some(Self::NegX),
            "+y" | "y+" | "pos_y" | "rear" | "back" => Some(Self::PosY),
            "-y" | "y-" | "neg_y" | "front" => Some(Self::NegY),
            _ => None,
        }
    }

    pub fn canonical_str(self) -> &'static str {
        match self {
            Self::PosX => "+x",
            Self::NegX => "-x",
            Self::PosY => "+y",
            Self::NegY => "-y",
        }
    }

    pub fn flip_x(self) -> Self {
        match self {
            Self::PosX => Self::NegX,
            Self::NegX => Self::PosX,
            other => other,
        }
    }

    pub fn flip_y(self) -> Self {
        match self {
            Self::PosY => Self::NegY,
            Self::NegY => Self::PosY,
            other => other,
        }
    }

    pub fn is_x_edge(self) -> bool {
        matches!(self, Self::PosX | Self::NegX)
    }
}

/// Active workpiece XY bounding box for a milling setup (`[x_min, x_max, y_min, y_max]`).
#[derive(Debug, Clone, Copy)]
pub struct WorkpieceXyBounds {
    /// Raw stock XY bounds in this setup's local XY frame.
    pub raw_stock: [f64; 4],
    /// Effective workpiece XY bounds in this setup's local XY frame.
    /// Equals `raw_stock` unless a prior setup cut `profile_outside` deep enough to establish
    /// a smaller finished outer perimeter on the face being clamped.
    pub effective: [f64; 4],
    /// True if a prior setup's outer profile reduced `effective` relative to `raw_stock`.
    pub reduced_from_prior: bool,
    /// 1-based setup index of the prior setup that established the reduced outer perimeter.
    pub prior_setup_index: Option<usize>,
}

/// Measured grip geometry of a strap clamp against both effective workpiece and raw stock bounds.
#[derive(Debug, Clone, Copy)]
pub struct ClampGrip {
    /// Inward overlap onto the effective workpiece bounds (mm). `0.0` if no part contact.
    pub bite_mm: f64,
    /// Inward overlap onto the raw stock bounds (mm). `0.0` if outside raw stock.
    pub stock_bite_mm: f64,
    /// Outward overhang distance past the effective workpiece edge toward the T-slot (mm).
    pub overhang_mm: f64,
    /// Outward overhang distance past the raw stock edge (mm).
    pub stock_overhang_mm: f64,
    /// Dominant clamping axis (`Some('x')` for ±X edge, `Some('y')` for ±Y edge, `None` for interior).
    pub axis: Option<char>,
    /// True if clamp sits strictly inside the effective workpiece bounds (2.0mm edge tolerance).
    pub strictly_inside: bool,
}

#[derive(Debug, Clone)]
pub struct StageClamp {
    pub name: String,
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_top: f64,
    /// Optional top Z height (above Z0) of protruding clamp stud / flange nut (`>= z_top`).
    pub stud_z_top: Option<f64>,
    /// Optional distance from the clamp's part-bite tip back toward the T-slot heel (mm).
    /// Defaults to 60% of clamp depth away from the part-bite tip when `stud_z_top` is set.
    pub stud_offset: Option<f64>,
    /// Optional outer diameter of protruding stud + flange nut/washer (mm). Defaults to `22.0mm`.
    pub stud_dia: Option<f64>,
    pub polygon: Option<Vec<(f64, f64)>>,
    pub raw_eval: EvalVal,
}

impl StageClamp {
    /// Highest Z coordinate of this clamp including any protruding threaded stud / flange nut.
    pub fn effective_z_top(&self) -> f64 {
        self.stud_z_top
            .filter(|v| v.is_finite())
            .map_or(self.z_top, |sz| sz.max(self.z_top))
    }

    /// Exact XY bounding box and top Z height `([x_min, x_max], [y_min, y_max], stud_z_top)` of the
    /// protruding clamp stud / flange nut, respecting `edge:` orientation and `mirror:` transforms.
    /// Returns `None` when `stud_z_top` is omitted (100% backward compatible).
    pub fn stud_keepout_box(&self) -> Option<([f64; 2], [f64; 2], f64)> {
        let sz_top = self.stud_z_top.filter(|v| v.is_finite())?;
        let r = self
            .stud_dia
            .filter(|v| v.is_finite() && *v > 0.0)
            .unwrap_or(DEFAULT_STUD_DIA_MM)
            * 0.5;
        let cx = 0.5 * (self.x_min + self.x_max);
        let cy = 0.5 * (self.y_min + self.y_max);
        let dx = (self.x_max - self.x_min).max(0.0);
        let dy = (self.y_max - self.y_min).max(0.0);

        let explicit_edge = match &self.raw_eval {
            EvalVal::Call { kwargs, .. } => kwargs
                .get("edge")
                .and_then(EvalVal::as_str)
                .and_then(ClampEdge::parse),
            _ => None,
        };

        let edge_opt = if let Some(edge) = explicit_edge {
            Some(edge)
        } else if is_through_hole_clamp(self) && self.stud_offset.is_none() {
            None
        } else if cx.abs() < 1e-4 && cy.abs() < 1e-4 {
            None
        } else if dy > dx + 1e-3 && cy.abs() > 1e-3 {
            Some(if cy >= 0.0 {
                ClampEdge::PosY
            } else {
                ClampEdge::NegY
            })
        } else if dx > dy + 1e-3 && cx.abs() > 1e-3 {
            Some(if cx >= 0.0 {
                ClampEdge::PosX
            } else {
                ClampEdge::NegX
            })
        } else if cy.abs() >= cx.abs() {
            Some(if cy >= 0.0 {
                ClampEdge::PosY
            } else {
                ClampEdge::NegY
            })
        } else {
            Some(if cx >= 0.0 {
                ClampEdge::PosX
            } else {
                ClampEdge::NegX
            })
        };

        let (scx, scy) = match edge_opt {
            Some(ClampEdge::PosY) => {
                let off = self
                    .stud_offset
                    .filter(|v| v.is_finite() && *v >= 0.0)
                    .unwrap_or(0.60 * dy);
                (cx, self.y_min + off)
            }
            Some(ClampEdge::NegY) => {
                let off = self
                    .stud_offset
                    .filter(|v| v.is_finite() && *v >= 0.0)
                    .unwrap_or(0.60 * dy);
                (cx, self.y_max - off)
            }
            Some(ClampEdge::PosX) => {
                let off = self
                    .stud_offset
                    .filter(|v| v.is_finite() && *v >= 0.0)
                    .unwrap_or(0.60 * dx);
                (self.x_min + off, cy)
            }
            Some(ClampEdge::NegX) => {
                let off = self
                    .stud_offset
                    .filter(|v| v.is_finite() && *v >= 0.0)
                    .unwrap_or(0.60 * dx);
                (self.x_max - off, cy)
            }
            None => (cx, cy),
        };

        Some(([scx - r, scx + r], [scy - r, scy + r], sz_top))
    }

    /// Returns true if a disk of radius `margin` centered at `(x, y)` intersects this clamp's protruding stud box.
    pub fn stud_blocks_xy(&self, x: f64, y: f64, margin: f64) -> bool {
        let Some(([sx0, sx1], [sy0, sy1], _)) = self.stud_keepout_box() else {
            return false;
        };
        let m = margin.max(0.0);
        if x < sx0 - m || x > sx1 + m || y < sy0 - m || y > sy1 + m {
            return false;
        }
        let dx = if x < sx0 {
            sx0 - x
        } else if x > sx1 {
            x - sx1
        } else {
            0.0
        };
        let dy = if y < sy0 {
            sy0 - y
        } else if y > sy1 {
            y - sy1
        } else {
            0.0
        };
        dx * dx + dy * dy < m * m - 1e-6
    }

    /// Returns the forbidden X interval `[xmin, xmax]` at a given `y` for this clamp's protruding stud box.
    pub fn stud_x_keepout_at_y(&self, y: f64, margin: f64) -> Option<(f64, f64)> {
        let ([sx0, sx1], [sy0, sy1], _) = self.stud_keepout_box()?;
        let m = margin.max(0.0);
        if y < sy0 - m || y > sy1 + m {
            return None;
        }
        let dy = if y < sy0 {
            sy0 - y
        } else if y > sy1 {
            y - sy1
        } else {
            0.0
        };
        if dy >= m {
            return None;
        }
        let dx_ext = (m * m - dy * dy).max(0.0).sqrt();
        Some((sx0 - dx_ext, sx1 + dx_ext))
    }
    /// Returns true if a disk of radius `margin` centered at `(x, y)` intersects this clamp.
    pub fn blocks_xy(&self, x: f64, y: f64, margin: f64) -> bool {
        let m = margin.max(0.0);
        if x < self.x_min - m || x > self.x_max + m || y < self.y_min - m || y > self.y_max + m {
            return false;
        }
        if let Some(poly) = &self.polygon {
            if poly.len() >= 3 {
                if point_in_polygon(x, y, poly) {
                    return true;
                }
                for i in 0..poly.len() {
                    let a = poly[i];
                    let b = poly[(i + 1) % poly.len()];
                    if point_to_segment_dist(x, y, a, b) < m - 1e-6 {
                        return true;
                    }
                }
                return false;
            }
        }
        let dx = if x < self.x_min {
            self.x_min - x
        } else if x > self.x_max {
            x - self.x_max
        } else {
            0.0
        };
        let dy = if y < self.y_min {
            self.y_min - y
        } else if y > self.y_max {
            y - self.y_max
        } else {
            0.0
        };
        dx * dx + dy * dy < m * m - 1e-6
    }

    /// Returns the forbidden X interval `[xmin, xmax]` at a given `y` for a disk of radius `margin`,
    /// or `None` if `y` is clear of the clamp's inflated Y span.
    pub fn x_keepout_at_y(&self, y: f64, margin: f64) -> Option<(f64, f64)> {
        let m = margin.max(0.0);
        if y < self.y_min - m || y > self.y_max + m {
            return None;
        }
        if self.polygon.is_none() {
            let dy = if y < self.y_min {
                self.y_min - y
            } else if y > self.y_max {
                y - self.y_max
            } else {
                0.0
            };
            if dy >= m {
                return None;
            }
            let dx_ext = (m * m - dy * dy).max(0.0).sqrt();
            return Some((self.x_min - dx_ext, self.x_max + dx_ext));
        }
        Some((self.x_min - m, self.x_max + m))
    }

    /// True if two clamps' physical XY footprints overlap.
    pub fn overlaps_xy(&self, other: &StageClamp) -> bool {
        if self.x_max <= other.x_min + 1e-4
            || other.x_max <= self.x_min + 1e-4
            || self.y_max <= other.y_min + 1e-4
            || other.y_max <= self.y_min + 1e-4
        {
            return false;
        }
        // If both are boxes, AABB overlap is exact.
        if self.polygon.is_none() && other.polygon.is_none() {
            return true;
        }
        // Conservative sample check for polygons
        let x0 = self.x_min.max(other.x_min);
        let x1 = self.x_max.min(other.x_max);
        let y0 = self.y_min.max(other.y_min);
        let y1 = self.y_max.min(other.y_max);
        for ix in 0..=8 {
            for iy in 0..=8 {
                let x = x0 + (x1 - x0) * (ix as f64) / 8.0;
                let y = y0 + (y1 - y0) * (iy as f64) / 8.0;
                if self.blocks_xy(x, y, 0.05) && other.blocks_xy(x, y, 0.05) {
                    return true;
                }
            }
        }
        false
    }
}

#[derive(Debug, Clone)]
pub struct WorkholdingStage {
    pub index: usize,
    pub name: String,
    pub clamps: Vec<StageClamp>,
}

#[derive(Debug, Clone)]
pub struct StageConfig {
    pub stages: Vec<WorkholdingStage>,
    pub clamp_clearance_mm: f64,
    pub blend_overlap_mm: f64,
    pub allow_overlapping_stages: bool,
}

fn eval_mm(v: Option<&EvalVal>) -> Option<f64> {
    v.and_then(EvalVal::as_qty)
        .filter(|q| matches!(q.dimension, Dimension::Length | Dimension::Diameter | Dimension::Count))
        .map(|q| q.value)
}

pub fn parse_clamp_eval(it: &EvalVal, fallback_idx: usize) -> Option<StageClamp> {
    let EvalVal::Call { name, kwargs, .. } = it else {
        return None;
    };
    if name != "clamp" && name != "polygon_clamp" {
        return None;
    }
    let cname = kwargs
        .get("name")
        .and_then(EvalVal::as_str)
        .map(str::to_owned)
        .unwrap_or_else(|| format!("clamp_{}", fallback_idx + 1));
    let z_top = eval_mm(kwargs.get("z_top")).unwrap_or(16.0);
    let stud_z_top = eval_mm(kwargs.get("stud_z_top"));
    let stud_offset = eval_mm(kwargs.get("stud_offset"));
    let stud_dia = eval_mm(kwargs.get("stud_dia"));

    if let Some(poly_val) = kwargs.get("polygon").or_else(|| kwargs.get("points")) {
        let verts = parse_eval_vertices(Some(poly_val), kwargs.get("bulges"));
        let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
        if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
            return Some(StageClamp {
                name: cname,
                x_min: x0,
                x_max: x1,
                y_min: y0,
                y_max: y1,
                z_top,
                stud_z_top,
                stud_offset,
                stud_dia,
                polygon: Some(pts),
                raw_eval: it.clone(),
            });
        }
    }

    let center = match kwargs.get("center") {
        Some(EvalVal::Tuple(t)) if t.len() == 2 => {
            match (eval_mm(t.first()), eval_mm(t.get(1))) {
                (Some(cx), Some(cy)) => Some((cx, cy)),
                _ => None,
            }
        }
        _ => None,
    }?;
    let size = match kwargs.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() == 2 => {
            match (eval_mm(t.first()), eval_mm(t.get(1))) {
                (Some(sx), Some(sy)) if sx > 0.0 && sy > 0.0 => Some((sx, sy)),
                _ => None,
            }
        }
        _ => None,
    }?;

    let hx = size.0 * 0.5;
    let hy = size.1 * 0.5;
    Some(StageClamp {
        name: cname,
        x_min: center.0 - hx,
        x_max: center.0 + hx,
        y_min: center.1 - hy,
        y_max: center.1 + hy,
        z_top,
        stud_z_top,
        stud_offset,
        stud_dia,
        polygon: None,
        raw_eval: it.clone(),
    })
}

/// Returns true if a clamp declares `mount: through_hole` (bolted through a part hole into a subplate).
pub fn is_through_hole_clamp(c: &StageClamp) -> bool {
    match &c.raw_eval {
        EvalVal::Call { kwargs, .. } => kwargs
            .get("mount")
            .and_then(EvalVal::as_str)
            .is_some_and(|m| m.eq_ignore_ascii_case("through_hole")),
        _ => false,
    }
}

/// Minimum recommended strap-clamp bite (mm) based on workpiece material family:
/// - `10.0 mm` for work-hardening / ferrous steels, stainless, titanium, cast iron
/// - `8.0 mm` for aluminum, brass/copper, and engineering plastics
pub fn min_recommended_clamp_bite_mm(material: &str) -> f64 {
    let mech = crate::turning_geom::material_mechanics(material);
    match mech.name {
        "Aluminum Alloy" | "Brass / Copper Alloy" | "Engineering Polymer (Acetal/Delrin)" => {
            MIN_CLAMP_BITE_NONFERROUS_MM
        }
        _ => MIN_CLAMP_BITE_FERROUS_MM,
    }
}

/// Under-part support block (parallel, riser, subplate, or machinist jack) beneath the workpiece
/// in a setup (Issue #45 Bug #3, v0.25.8). Checked by validator (`CNC-M06`, `CNC-M23`, `CNC-M24`),
/// simulator (`CNC-SIM02` + 3D `under_supports`), and formal certifier.
#[derive(Debug, Clone)]
pub struct UnderSupportBox {
    pub name: String,
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
    pub z_top: f64,
    pub z_bottom: f64,
    /// `None` for setup-wide `workholding.risers`/`parallels`/`supports` (active in ALL stages);
    /// `Some(stage_name)` for temporary per-stage supports declared inside `stage(...)`.
    pub stage_name: Option<String>,
}

fn default_under_support_z_top(prog: &ExpandedProgram, setup: &ExpandedSetup) -> f64 {
    eval_mm(setup.workholding.get("parallels_top_z")).unwrap_or_else(|| {
        let z_zero_is_bottom = setup
            .datum
            .get("z_zero")
            .and_then(EvalVal::as_str)
            .is_some_and(|z| matches!(z, "stock_bottom" | "bottom" | "vise_jaw"));
        if z_zero_is_bottom {
            0.0
        } else {
            let stock_h = eval_mm(setup.datum.get("part_thickness")).unwrap_or_else(|| {
                match prog.stock.get("size") {
                    Some(EvalVal::Tuple(v)) if v.len() >= 3 => eval_mm(v.get(2)).unwrap_or(20.0),
                    _ => 20.0,
                }
            });
            -stock_h.abs()
        }
    })
}

fn parse_under_support_items(
    items: &[EvalVal],
    default_z_top: f64,
    stage_name: Option<&str>,
    seq: &mut usize,
    out: &mut Vec<UnderSupportBox>,
) {
    for it in items {
        let EvalVal::Call { name, kwargs, .. } = it else {
            continue;
        };
        if !matches!(
            name.as_str(),
            "parallel" | "riser" | "support" | "block" | "jack"
        ) {
            continue;
        }
        *seq += 1;
        let base_name = kwargs
            .get("name")
            .and_then(EvalVal::as_str)
            .map(str::to_string)
            .unwrap_or_else(|| format!("{name}_{}", *seq));
        let center = match kwargs.get("center") {
            Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                match (eval_mm(t.first()), eval_mm(t.get(1))) {
                    (Some(cx), Some(cy)) => Some((cx, cy)),
                    _ => None,
                }
            }
            _ => match (eval_mm(kwargs.get("x")), eval_mm(kwargs.get("y"))) {
                (Some(cx), Some(cy)) => Some((cx, cy)),
                _ => None,
            },
        };
        let size = match kwargs.get("size") {
            Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                match (eval_mm(t.first()), eval_mm(t.get(1))) {
                    (Some(sx), Some(sy)) if sx > 0.0 && sy > 0.0 => Some((sx, sy)),
                    _ => None,
                }
            }
            _ => match (
                eval_mm(kwargs.get("width")),
                eval_mm(kwargs.get("length")).or_else(|| eval_mm(kwargs.get("depth"))),
            ) {
                (Some(sx), Some(sy)) if sx > 0.0 && sy > 0.0 => Some((sx, sy)),
                _ => None,
            },
        };
        let (Some((cx, cy)), Some((sx, sy))) = (center, size) else {
            continue;
        };
        let z_top = eval_mm(kwargs.get("z_top")).unwrap_or(default_z_top);
        let height = eval_mm(kwargs.get("height")).unwrap_or(25.0).max(1.0);
        let z_bottom = z_top - height;

        let mut mirror_x = false;
        let mut mirror_y = false;
        match kwargs.get("mirror") {
            Some(EvalVal::List(axes)) => {
                for a in axes {
                    if let Some(s) = a.as_str() {
                        match s.to_ascii_lowercase().as_str() {
                            "x" => mirror_x = true,
                            "y" => mirror_y = true,
                            "xy" | "both" => {
                                mirror_x = true;
                                mirror_y = true;
                            }
                            _ => {}
                        }
                    }
                }
            }
            Some(v) => {
                if let Some(s) = v.as_str() {
                    match s.to_ascii_lowercase().as_str() {
                        "x" => mirror_x = true,
                        "y" => mirror_y = true,
                        "xy" | "both" => {
                            mirror_x = true;
                            mirror_y = true;
                        }
                        _ => {}
                    }
                }
            }
            None => {}
        }

        let xs: Vec<(f64, &str)> = if mirror_x && cx.abs() > 1e-4 {
            vec![(cx, "_px"), (-cx, "_mx")]
        } else {
            vec![(cx, "")]
        };
        let ys: Vec<(f64, &str)> = if mirror_y && cy.abs() > 1e-4 {
            vec![(cy, "_py"), (-cy, "_my")]
        } else {
            vec![(cy, "")]
        };
        let hx = sx * 0.5;
        let hy = sy * 0.5;
        for &(mx, sx_tag) in &xs {
            for &(my, sy_tag) in &ys {
                out.push(UnderSupportBox {
                    name: format!("{base_name}{sx_tag}{sy_tag}"),
                    x_min: mx - hx,
                    x_max: mx + hx,
                    y_min: my - hy,
                    y_max: my + hy,
                    z_top,
                    z_bottom,
                    stage_name: stage_name.map(str::to_string),
                });
            }
        }
    }
}

/// Parse optional setup-level `workholding.parallels` / `workholding.risers` / `workholding.supports`
/// (`stage_name: None`, active in ALL stages) AND per-stage `stages[*].parallels` / `risers` / `supports`
/// (`stage_name: Some(stage.name)`).
///
/// Supports `parallel(...)`, `riser(...)`, `support(...)`, `block(...)`, and `jack(...)` entries with:
/// - `name: "..."`
/// - `center: (x, y)` + `size: (w, h)` (or `x:`, `y:`, `width:`, `length:`/`depth:`)
/// - optional `z_top:` (defaults to `parallels_top_z` or `-part_thickness` / `-stock_z`)
/// - optional `height:` (defaults to `25.0mm`)
/// - optional `mirror: [x] | [y] | [x, y]`
pub fn extract_under_supports(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> Vec<UnderSupportBox> {
    let default_z_top = default_under_support_z_top(prog, setup);
    let mut out = Vec::new();
    let mut seq = 0usize;
    for key in ["parallels", "risers", "supports"] {
        if let Some(EvalVal::List(items)) = setup.workholding.get(key) {
            parse_under_support_items(items, default_z_top, None, &mut seq, &mut out);
        }
    }
    if let Some(EvalVal::List(stage_vals)) = setup.workholding.get("stages") {
        for (idx, sv) in stage_vals.iter().enumerate() {
            if let EvalVal::Call { name, kwargs, .. } = sv {
                if name != "stage" {
                    continue;
                }
                let sname = kwargs
                    .get("name")
                    .and_then(EvalVal::as_str)
                    .map(str::to_owned)
                    .unwrap_or_else(|| format!("Stage {}", idx + 1));
                for key in ["parallels", "risers", "supports"] {
                    if let Some(EvalVal::List(items)) = kwargs.get(key) {
                        parse_under_support_items(
                            items,
                            default_z_top,
                            Some(&sname),
                            &mut seq,
                            &mut out,
                        );
                    }
                }
            }
        }
    }
    out
}

/// Extract active under-part supports for a specific workholding stage (or setup-wide when `stage_name` is `None`):
/// always includes setup-wide supports (`stage_name: None`) PLUS any per-stage supports matching `stage_name`.
pub fn extract_under_supports_for_stage(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    stage_name: Option<&str>,
) -> Vec<UnderSupportBox> {
    let target = stage_name.map(|s| s.trim());
    extract_under_supports(prog, setup)
        .into_iter()
        .filter(|sup| match (&sup.stage_name, target) {
            (None, _) => true,
            (Some(sn), Some(t)) => sn.trim().eq_ignore_ascii_case(t),
            (Some(_), None) => false,
        })
        .collect()
}

/// Compute raw stock XY bounds and effective active workpiece XY bounds for `setup`.
///
/// For Op 1 (or when no prior full-depth outer perimeter cut exists), `effective == raw_stock`.
/// For flipped setups (`from_setup` > 0) where the prior setup cut `profile_outside` deep enough
/// to establish the finished perimeter wall on the face being clamped (e.g. `z_bottom <= -(part_h - 1.0)`),
/// `effective` reflects the flipped finished outer contour bounds!
pub fn setup_workpiece_xy_bounds(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> WorkpieceXyBounds {
    let (raw_sx, raw_sy, raw_sz) = match prog.stock.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() >= 3 => (
            eval_mm(t.first()).unwrap_or(100.0).abs().max(1.0),
            eval_mm(t.get(1)).unwrap_or(100.0).abs().max(1.0),
            eval_mm(t.get(2)).unwrap_or(20.0).abs().max(1.0),
        ),
        Some(EvalVal::Tuple(t)) if t.len() == 2 => (
            eval_mm(t.first()).unwrap_or(100.0).abs().max(1.0),
            eval_mm(t.get(1)).unwrap_or(100.0).abs().max(1.0),
            20.0,
        ),
        _ => (100.0, 100.0, 20.0),
    };

    let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let resolved_ori = resolved_oris.iter().find(|o| o.setup_index == setup.index);
    let rot = resolved_ori
        .map(|o| o.rot)
        .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&setup.orientation));
    let (local_sx, local_sy, local_sz) =
        crate::motion::setup_local_extents(rot, (raw_sx, raw_sy, raw_sz));

    let raw_stock = if let Some(poly_raw) = prog
        .stock
        .get("points")
        .or_else(|| prog.stock.get("vertices"))
    {
        let verts = parse_eval_vertices(Some(poly_raw), prog.stock.get("bulges"));
        let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
        if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
            [x0, x1, y0, y1]
        } else {
            [-local_sx * 0.5, local_sx * 0.5, -local_sy * 0.5, local_sy * 0.5]
        }
    } else {
        [-local_sx * 0.5, local_sx * 0.5, -local_sy * 0.5, local_sy * 0.5]
    };

    let mut bounds = WorkpieceXyBounds {
        raw_stock,
        effective: raw_stock,
        reduced_from_prior: false,
        prior_setup_index: None,
    };

    let Some(from_idx) = resolved_ori.and_then(|o| o.from_setup) else {
        return bounds;
    };
    let Some(prev_setup) = prog.setups.iter().find(|s| s.index == from_idx) else {
        return bounds;
    };

    let is_opp = crate::motion::is_opposite_axis(&prev_setup.orientation, &setup.orientation);
    let is_same = crate::motion::is_same_axis(&prev_setup.orientation, &setup.orientation);
    if !is_opp && !is_same {
        return bounds;
    }

    let flip_mode = resolved_ori
        .map(|o| o.flip_mode)
        .unwrap_or(if is_same { "none" } else { "flip_front_to_back" });

    // Compute prior setup's top facing removal and faced Z plane
    let mut prev_max_from_z: Option<f64> = None;
    let mut prev_min_to_z: Option<f64> = None;
    for st in &prev_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                let fz = eval_mm(op.fields.get("from_z")).unwrap_or(0.0);
                let tz = eval_mm(op.fields.get("to_z")).unwrap_or(0.0);
                prev_max_from_z = Some(prev_max_from_z.map_or(fz, |m| m.max(fz)));
                prev_min_to_z = Some(prev_min_to_z.map_or(tz, |m| m.min(tz)));
            }
        }
    }
    let prev_removed_top_alw = match (prev_max_from_z, prev_min_to_z) {
        (Some(fz), Some(tz)) => (fz - tz).max(0.0),
        _ => 0.0,
    };
    let prev_faced_to_z = prev_min_to_z.unwrap_or(0.0);

    // Part thickness in this setup
    let part_h = eval_mm(setup.datum.get("part_thickness"))
        .or_else(|| {
            eval_mm(setup.workholding.get("parallels_top_z"))
                .filter(|&z| z < 0.0)
                .map(f64::abs)
        })
        .unwrap_or_else(|| (local_sz - prev_removed_top_alw).max(1.0));

    // Z threshold in prev_setup where profile_outside reaches the face clamped in `setup`
    let depth_threshold = if is_opp {
        prev_faced_to_z.min(0.0) - (part_h - 1.0)
    } else {
        prev_faced_to_z - 1.0
    };

    // Scan prev_setup for deep profile_outside ops and find the finished outer contour bounds
    // Keyed by contour name -> (min_leave_wall, transformed_bounds)
    let mut best_by_contour: HashMap<String, (f64, [f64; 4])> = HashMap::new();
    for st in &prev_setup.steps {
        for op in &st.ops {
            if op.kind != "profile_outside" {
                continue;
            }
            let z_bot = eval_mm(op.fields.get("z_bottom")).unwrap_or(0.0);
            if z_bot > depth_threshold {
                continue;
            }
            let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) else {
                continue;
            };
            let Some(cont) = prog.contours.get(cname) else {
                continue;
            };
            let Some(raw_poly) = contour_to_polygon(cont) else {
                continue;
            };
            let flipped_pts: Vec<(f64, f64)> = raw_poly
                .into_iter()
                .map(|(x, y)| {
                    let (tx, ty) = op.transform.apply_xy(x, y);
                    crate::motion::transform_xy_for_flip(tx, ty, flip_mode)
                })
                .collect();
            let Some((px0, px1, py0, py1)) = polygon_bounds(&flipped_pts) else {
                continue;
            };
            let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0).max(0.0);
            let entry = best_by_contour
                .entry(cname.to_string())
                .or_insert((leave_w, [px0, px1, py0, py1]));
            if leave_w < entry.0 {
                entry.0 = leave_w;
                entry.1 = [px0, px1, py0, py1];
            }
        }
    }

    // Pick the largest-area deep outer contour (the workpiece perimeter)
    let mut best_outer: Option<(f64, [f64; 4])> = None;
    for (_, (leave_w, [px0, px1, py0, py1])) in best_by_contour {
        let ex0 = (px0 - leave_w).max(raw_stock[0]);
        let ex1 = (px1 + leave_w).min(raw_stock[1]);
        let ey0 = (py0 - leave_w).max(raw_stock[2]);
        let ey1 = (py1 + leave_w).min(raw_stock[3]);
        if ex1 <= ex0 + 0.5 || ey1 <= ey0 + 0.5 {
            continue;
        }
        let area = (ex1 - ex0) * (ey1 - ey0);
        if best_outer.map_or(true, |(best_a, _)| area > best_a) {
            best_outer = Some((area, [ex0, ex1, ey0, ey1]));
        }
    }

    if let Some((_, eff)) = best_outer {
        let reduced = eff[0] > raw_stock[0] + 0.1
            || eff[1] < raw_stock[1] - 0.1
            || eff[2] > raw_stock[2] + 0.1
            || eff[3] < raw_stock[3] - 0.1;
        if reduced {
            bounds.effective = eff;
            bounds.reduced_from_prior = true;
            bounds.prior_setup_index = Some(from_idx);
        }
    }

    bounds
}

/// Resolve edge-relative `clamp(edge: ..., at: ..., width: ..., bite: ..., overhang: ...)` calls
/// into concrete `(center, size)` tuples across all setups (`workholding.keep_out`,
/// `workholding.stages[*].keep_out`, and `clamp_swap.install_clamps`), automatically using
/// Op 2 effective workpiece bounds when Op 1 established the finished outer wall.
pub fn resolve_edge_clamps_in_program(prog: &mut ExpandedProgram, report: &mut ValidationReport) {
    if !matches!(prog.flavor.as_str(), "mill_3axis" | "mill_5axis") {
        return;
    }

    // Precompute setup bounds from immutable view of `prog` so Op 2 sees Op 1's contours/ops cleanly
    let setup_bounds: Vec<WorkpieceXyBounds> = prog
        .setups
        .iter()
        .map(|s| setup_workpiece_xy_bounds(prog, s))
        .collect();

    for (s_idx, setup) in prog.setups.iter_mut().enumerate() {
        let bounds = setup_bounds[s_idx];
        let s_title = setup.title.clone();
        let span = setup.span;

        if let Some(EvalVal::List(items)) = setup.workholding.get_mut("keep_out") {
            resolve_edge_clamp_list(items, &bounds, &s_title, None, span, report);
        }
        if let Some(EvalVal::List(stages)) = setup.workholding.get_mut("stages") {
            for (st_idx, st) in stages.iter_mut().enumerate() {
                if let EvalVal::Call { name, kwargs, .. } = st {
                    if name == "stage" {
                        let st_name = kwargs
                            .get("name")
                            .and_then(EvalVal::as_str)
                            .map(str::to_owned)
                            .unwrap_or_else(|| format!("Stage {}", st_idx + 1));
                        if let Some(EvalVal::List(items)) = kwargs.get_mut("keep_out") {
                            resolve_edge_clamp_list(
                                items,
                                &bounds,
                                &s_title,
                                Some(&st_name),
                                span,
                                report,
                            );
                        }
                    }
                }
            }
        }
        for step in &mut setup.steps {
            for op in &mut step.ops {
                if op.kind == "clamp_swap" {
                    if let Some(EvalVal::List(items)) = op.fields.get_mut("install_clamps") {
                        resolve_edge_clamp_list(
                            items,
                            &bounds,
                            &s_title,
                            Some(&step.title),
                            op.span,
                            report,
                        );
                    }
                }
            }
        }
    }
}

fn resolve_edge_clamp_list(
    items: &mut [EvalVal],
    bounds: &WorkpieceXyBounds,
    setup_title: &str,
    stage_name: Option<&str>,
    span: crate::diagnostics::SourceSpan,
    report: &mut ValidationReport,
) {
    let [wx0, wx1, wy0, wy1] = bounds.effective;
    for (idx, it) in items.iter_mut().enumerate() {
        let EvalVal::Call { name, kwargs, .. } = it else {
            continue;
        };
        if name != "clamp" {
            continue;
        }
        let Some(edge_val) = kwargs.get("edge") else {
            continue;
        };
        if kwargs.contains_key("center") && kwargs.contains_key("size") {
            continue;
        }
        let cname = kwargs
            .get("name")
            .and_then(EvalVal::as_str)
            .map(str::to_owned)
            .unwrap_or_else(|| format!("clamp_{}", idx + 1));
        let label = match stage_name {
            Some(sn) => format!("Stage '{sn}' clamp '{cname}'"),
            None => format!("Clamp '{cname}'"),
        };

        let Some(edge) = edge_val.as_str().and_then(ClampEdge::parse) else {
            report.add_error(
                "CNC-M06",
                "invalid_clamp_geometry",
                format!(
                    "{label} has invalid edge specification. Expected one of \"+x\", \"-x\", \"+y\", \"-y\" (or right, left, rear/back, front)."
                ),
                Some(span),
                Some(setup_title),
                None,
                Some("Specify e.g. edge: \"+y\", at: 150mm, width: 50mm, bite: 18mm, overhang: 40mm."),
            );
            continue;
        };

        let at = match kwargs.get("at") {
            Some(v) => match eval_mm(Some(v)) {
                Some(mm) if mm.is_finite() => mm,
                _ => {
                    report.add_error(
                        "CNC-M06",
                        "invalid_clamp_geometry",
                        format!("{label} 'at' parameter must be a valid length in mm."),
                        Some(span),
                        Some(setup_title),
                        None,
                        None,
                    );
                    continue;
                }
            },
            None => 0.0,
        };

        let width = match eval_mm(kwargs.get("width")) {
            Some(w) if w.is_finite() && w > 0.0 => w,
            _ => {
                report.add_error(
                    "CNC-M06",
                    "invalid_clamp_geometry",
                    format!("{label} using `edge:` syntax must specify a strictly positive `width` in mm."),
                    Some(span),
                    Some(setup_title),
                    None,
                    Some("Add e.g. `width: 50mm`."),
                );
                continue;
            }
        };

        let bite = match eval_mm(kwargs.get("bite")) {
            Some(b) if b.is_finite() => b,
            _ => {
                report.add_error(
                    "CNC-M06",
                    "invalid_clamp_geometry",
                    format!("{label} using `edge:` syntax must specify `bite` (inward overlap onto workpiece in mm)."),
                    Some(span),
                    Some(setup_title),
                    None,
                    Some("Add e.g. `bite: 18mm`."),
                );
                continue;
            }
        };

        let overhang = match kwargs.get("overhang") {
            Some(v) => match eval_mm(Some(v)) {
                Some(o) if o.is_finite() => o,
                _ => {
                    report.add_error(
                        "CNC-M06",
                        "invalid_clamp_geometry",
                        format!("{label} 'overhang' parameter must be a valid length in mm."),
                        Some(span),
                        Some(setup_title),
                        None,
                        None,
                    );
                    continue;
                }
            },
            None => DEFAULT_CLAMP_OVERHANG_MM,
        };

        let depth = bite + overhang;
        if depth <= 0.0 {
            report.add_error(
                "CNC-M06",
                "invalid_clamp_geometry",
                format!("{label} total clamp length (`bite + overhang` = {depth:.1}mm) must be strictly positive."),
                Some(span),
                Some(setup_title),
                None,
                Some("Ensure `bite` and `overhang` sum to a positive length (e.g. `bite: 18mm, overhang: 40mm`)."),
            );
            continue;
        }

        let (cx, cy, sx, sy) = match edge {
            ClampEdge::PosY => {
                let y_min = wy1 - bite;
                let y_max = wy1 + overhang;
                (at, 0.5 * (y_min + y_max), width, depth)
            }
            ClampEdge::NegY => {
                let y_max = wy0 + bite;
                let y_min = wy0 - overhang;
                (at, 0.5 * (y_min + y_max), width, depth)
            }
            ClampEdge::PosX => {
                let x_min = wx1 - bite;
                let x_max = wx1 + overhang;
                (0.5 * (x_min + x_max), at, depth, width)
            }
            ClampEdge::NegX => {
                let x_max = wx0 + bite;
                let x_min = wx0 - overhang;
                (0.5 * (x_min + x_max), at, depth, width)
            }
        };

        kwargs.insert(
            "center".into(),
            EvalVal::Tuple(vec![
                EvalVal::Qty(Quantity::new(cx, Dimension::Length)),
                EvalVal::Qty(Quantity::new(cy, Dimension::Length)),
            ]),
        );
        kwargs.insert(
            "size".into(),
            EvalVal::Tuple(vec![
                EvalVal::Qty(Quantity::new(sx, Dimension::Length)),
                EvalVal::Qty(Quantity::new(sy, Dimension::Length)),
            ]),
        );
    }
}

fn clamp_grip_against_rect(c: &StageClamp, rect: [f64; 4]) -> (f64, f64, Option<char>, bool) {
    let [rx0, rx1, ry0, ry1] = rect;
    let ov_x = (c.x_max.min(rx1) - c.x_min.max(rx0)).max(0.0);
    let ov_y = (c.y_max.min(ry1) - c.y_min.max(ry0)).max(0.0);
    let out_x = (c.x_max - rx1).max(0.0).max((rx0 - c.x_min).max(0.0));
    let out_y = (c.y_max - ry1).max(0.0).max((ry0 - c.y_min).max(0.0));
    let overhang = out_x.max(out_y);
    let strictly_inside =
        c.x_min > rx0 + 2.0 && c.x_max < rx1 - 2.0 && c.y_min > ry0 + 2.0 && c.y_max < ry1 - 2.0;

    if ov_x <= 1e-6 || ov_y <= 1e-6 {
        let axis = if out_y >= out_x { Some('y') } else { Some('x') };
        return (0.0, overhang, axis, false);
    }
    if out_y > 1e-4 && out_x <= 1e-4 {
        (ov_y, overhang, Some('y'), strictly_inside)
    } else if out_x > 1e-4 && out_y <= 1e-4 {
        (ov_x, overhang, Some('x'), strictly_inside)
    } else if out_x > 1e-4 && out_y > 1e-4 {
        let axis = if out_y >= out_x { Some('y') } else { Some('x') };
        (ov_x.min(ov_y), overhang, axis, strictly_inside)
    } else {
        (ov_x.min(ov_y), overhang, None, strictly_inside)
    }
}

/// Measure exact clamp bite, raw-stock bite, and outward overhang for `c` against `bounds`.
pub fn compute_clamp_grip(c: &StageClamp, bounds: &WorkpieceXyBounds) -> ClampGrip {
    let (bite_mm, overhang_mm, axis, strictly_inside) =
        clamp_grip_against_rect(c, bounds.effective);
    let (stock_bite_mm, stock_overhang_mm, _, _) = clamp_grip_against_rect(c, bounds.raw_stock);
    ClampGrip {
        bite_mm,
        stock_bite_mm,
        overhang_mm,
        stock_overhang_mm,
        axis,
        strictly_inside,
    }
}

/// Validate physical strap-clamp bite (`CNC-M22`) and table edge reach (`CNC-M21`) for a single clamp.
pub fn validate_strap_clamp_bite_and_overhang(
    c: &StageClamp,
    bounds: &WorkpieceXyBounds,
    material: &str,
    setup_title: &str,
    stage_label: Option<&str>,
    span: crate::diagnostics::SourceSpan,
    report: &mut ValidationReport,
) {
    if is_through_hole_clamp(c) {
        return;
    }
    let grip = compute_clamp_grip(c, bounds);
    let min_bite = min_recommended_clamp_bite_mm(material);
    let prefix = match stage_label {
        Some(st) => format!("Stage '{st}' strap clamp '{}'", c.name),
        None => format!("Strap clamp '{}'", c.name),
    };
    let wall_span = match grip.axis {
        Some('x') => (bounds.effective[1] - bounds.effective[0]).abs(),
        Some('y') => (bounds.effective[3] - bounds.effective[2]).abs(),
        _ => (bounds.effective[1] - bounds.effective[0])
            .abs()
            .min((bounds.effective[3] - bounds.effective[2]).abs()),
    };

    if grip.bite_mm <= 1e-3 {
        let detail = if bounds.reduced_from_prior && grip.stock_bite_mm > 0.1 {
            let prior_n = bounds.prior_setup_index.unwrap_or(1);
            format!(
                "{prefix} has ZERO contact on the finished workpiece ({:.1}mm on raw stock -> 0.0mm on finished {:.0}mm wall after Op {prior_n} outer profile).",
                grip.stock_bite_mm, wall_span
            )
        } else {
            format!(
                "{prefix} ({:.1}..{:.1}mm X, {:.1}..{:.1}mm Y) does not overlap the workpiece at all (0.0mm bite).",
                c.x_min, c.x_max, c.y_min, c.y_max
            )
        };
        report.add_error(
            "CNC-M22",
            "clamp_no_part_contact",
            detail,
            Some(span),
            Some(setup_title),
            None,
            Some("Move the clamp inward onto the workpiece or use edge-relative syntax (e.g. `clamp(edge: \"+y\", at: ..., width: 50mm, bite: 18mm, overhang: 40mm)`)."),
        );
        return;
    }

    if grip.bite_mm < min_bite - 1e-6 {
        let detail = if bounds.reduced_from_prior && grip.stock_bite_mm > grip.bite_mm + 0.5 {
            let prior_n = bounds.prior_setup_index.unwrap_or(1);
            format!(
                "{prefix} has insufficient workpiece bite: {:.1}mm on raw stock -> only {:.1}mm on finished {:.0}mm wall after Op {prior_n} outer profile (recommended >= {:.0}mm for {material}).",
                grip.stock_bite_mm, grip.bite_mm, wall_span, min_bite
            )
        } else {
            format!(
                "{prefix} has insufficient workpiece bite ({:.1}mm < recommended {:.0}mm for {material}).",
                grip.bite_mm, min_bite
            )
        };
        report.add_warning(
            "CNC-M22",
            "clamp_insufficient_bite",
            detail,
            Some(span),
            Some(setup_title),
            None,
            Some("Increase clamp overlap onto the workpiece or use edge-relative syntax (e.g. `clamp(edge: \"+y\", at: ..., width: 50mm, bite: 18mm, overhang: 40mm)`) so Op 2 automatically grips the finished wall."),
        );
    }

    if grip.strictly_inside {
        report.add_warning(
            "CNC-M21",
            "floating_strap_clamp",
            format!(
                "{prefix} ({:.1}..{:.1}mm X, {:.1}..{:.1}mm Y) sits completely inside the stock without reaching a table edge; real table strap clamps must extend past a stock edge to a T-slot (or set `mount: through_hole` if bolted through a hole into a subplate).",
                c.x_min, c.x_max, c.y_min, c.y_max
            ),
            Some(span),
            Some(setup_title),
            None,
            Some("Extend the clamp keep-out box across the nearest stock edge onto the T-slot, or mark `mount: through_hole` for subplate through-bolts."),
        );
    }
}

/// Validate strap-clamp bite (`CNC-M22`) and overhang (`CNC-M21`) for a single-stage setup
/// (`workholding.keep_out` and any manual `clamp_swap.install_clamps`).
pub fn validate_single_stage_strap_clamps(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    report: &mut ValidationReport,
) {
    let wh_type = setup
        .workholding
        .get("type")
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    if wh_type != "strap_clamps" {
        return;
    }
    let bounds = setup_workpiece_xy_bounds(prog, setup);
    if let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") {
        for (ci, item) in items.iter().enumerate() {
            if let Some(c) = parse_clamp_eval(item, ci) {
                validate_strap_clamp_bite_and_overhang(
                    &c,
                    &bounds,
                    &prog.material,
                    &setup.title,
                    None,
                    setup.span,
                    report,
                );
            }
        }
    }
    for step in &setup.steps {
        for op in &step.ops {
            if op.kind == "clamp_swap" {
                if let Some(EvalVal::List(items)) = op.fields.get("install_clamps") {
                    for (ci, item) in items.iter().enumerate() {
                        if let Some(c) = parse_clamp_eval(item, ci) {
                            validate_strap_clamp_bite_and_overhang(
                                &c,
                                &bounds,
                                &prog.material,
                                &setup.title,
                                Some(&step.title),
                                op.span,
                                report,
                            );
                        }
                    }
                }
            }
        }
    }
}

/// Resolve the workpiece bottom Z plane (mm) for seating checks on under-part supports.
fn setup_workpiece_z_bottom(prog: &ExpandedProgram, setup: &ExpandedSetup) -> f64 {
    let z_zero_is_bottom = setup
        .datum
        .get("z_zero")
        .and_then(EvalVal::as_str)
        .is_some_and(|z| matches!(z, "stock_bottom" | "bottom" | "vise_jaw"));
    if z_zero_is_bottom {
        return 0.0;
    }
    if let Some(ptz) = eval_mm(setup.workholding.get("parallels_top_z")) {
        return ptz;
    }
    if let Some(pt) = eval_mm(setup.datum.get("part_thickness")) {
        return -pt.abs();
    }
    let (raw_sx, raw_sy, raw_sz) = match prog.stock.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() >= 3 => (
            eval_mm(t.first()).unwrap_or(100.0).abs().max(1.0),
            eval_mm(t.get(1)).unwrap_or(100.0).abs().max(1.0),
            eval_mm(t.get(2)).unwrap_or(20.0).abs().max(1.0),
        ),
        _ => (
            100.0,
            100.0,
            eval_mm(
                prog.stock
                    .get("thickness")
                    .or_else(|| prog.stock.get("height")),
            )
            .unwrap_or(20.0)
            .abs()
            .max(1.0),
        ),
    };
    let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let rot = resolved_oris
        .iter()
        .find(|o| o.setup_index == setup.index)
        .map(|o| o.rot)
        .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&setup.orientation));
    let (_, _, local_sz) = crate::motion::setup_local_extents(rot, (raw_sx, raw_sy, raw_sz));
    -local_sz.abs()
}

/// Resolve effective plate thickness (mm, floored at 2.0mm) for cantilever deflection physics.
fn setup_plate_thickness_mm(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    seated_supports: &[&UnderSupportBox],
) -> f64 {
    if let Some(pt) = eval_mm(setup.datum.get("part_thickness")) {
        return pt.abs().max(2.0);
    }
    let z_zero_is_bottom = setup
        .datum
        .get("z_zero")
        .and_then(EvalVal::as_str)
        .is_some_and(|z| matches!(z, "stock_bottom" | "bottom" | "vise_jaw"));
    let mut min_face_to_z: Option<f64> = None;
    let mut max_face_from_z: Option<f64> = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                if let Some(tz) = eval_mm(op.fields.get("to_z")) {
                    min_face_to_z = Some(min_face_to_z.map_or(tz, |m| m.min(tz)));
                }
                if let Some(fz) = eval_mm(op.fields.get("from_z")) {
                    max_face_from_z = Some(max_face_from_z.map_or(fz, |m| m.max(fz)));
                }
            }
        }
    }
    if let Some(sup_top) = seated_supports
        .iter()
        .map(|s| s.z_top)
        .reduce(f64::max)
    {
        if let Some(top_z) = min_face_to_z {
            let diff = top_z - sup_top;
            if diff >= 2.0 {
                return diff;
            }
        } else if !z_zero_is_bottom && sup_top < -1.0 {
            return sup_top.abs().max(2.0);
        }
    }
    if !z_zero_is_bottom {
        if let Some(ptz) = eval_mm(setup.workholding.get("parallels_top_z")).filter(|&z| z < -1.0) {
            return ptz.abs().max(2.0);
        }
    }
    let (raw_sx, raw_sy, raw_sz) = match prog.stock.get("size") {
        Some(EvalVal::Tuple(t)) if t.len() >= 3 => (
            eval_mm(t.first()).unwrap_or(100.0).abs().max(1.0),
            eval_mm(t.get(1)).unwrap_or(100.0).abs().max(1.0),
            eval_mm(t.get(2)).unwrap_or(20.0).abs().max(1.0),
        ),
        _ => (
            100.0,
            100.0,
            eval_mm(
                prog.stock
                    .get("thickness")
                    .or_else(|| prog.stock.get("height")),
            )
            .unwrap_or(20.0)
            .abs()
            .max(1.0),
        ),
    };
    let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let rot = resolved_oris
        .iter()
        .find(|o| o.setup_index == setup.index)
        .map(|o| o.rot)
        .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&setup.orientation));
    let (_, _, local_sz) = crate::motion::setup_local_extents(rot, (raw_sx, raw_sy, raw_sz));
    let face_alw = match (max_face_from_z, min_face_to_z) {
        (Some(fz), Some(tz)) => (fz - tz).max(0.0),
        _ => 0.0,
    };
    (local_sz - face_alw).max(2.0)
}

/// Compute the fraction (`0.0..=1.0`) of a clamp's contact pad on the workpiece that is directly
/// backed by at least one seated under-support box. Returns `None` if the clamp has no part contact.
pub fn compute_clamp_under_support_ratio(
    c: &StageClamp,
    wp_bounds: &WorkpieceXyBounds,
    seated_supports: &[&UnderSupportBox],
) -> Option<f64> {
    let [wx0, wx1, wy0, wy1] = wp_bounds.effective;
    let bx0 = c.x_min.max(wx0);
    let bx1 = c.x_max.min(wx1);
    let by0 = c.y_min.max(wy0);
    let by1 = c.y_max.min(wy1);
    if bx1 <= bx0 + 0.5 || by1 <= by0 + 0.5 {
        return None;
    }
    if seated_supports.is_empty() {
        return Some(0.0);
    }
    // Exact analytical 2D sweep-line union area for rectangular clamps (zero grid quantization error)
    if c.polygon.as_ref().map_or(true, |p| p.len() < 3) {
        let pad_area = (bx1 - bx0) * (by1 - by0);
        if pad_area <= 1e-6 {
            return None;
        }
        let mut xs = Vec::with_capacity(seated_supports.len() * 2 + 2);
        xs.push(bx0);
        xs.push(bx1);
        for s in seated_supports {
            if s.x_max > bx0 && s.x_min < bx1 && s.y_max > by0 && s.y_min < by1 {
                xs.push(s.x_min.clamp(bx0, bx1));
                xs.push(s.x_max.clamp(bx0, bx1));
            }
        }
        xs.sort_by(|a, b| a.total_cmp(b));
        xs.dedup_by(|a, b| (*a - *b).abs() < 1e-9);

        let mut covered_area = 0.0;
        let mut y_spans: Vec<(f64, f64)> = Vec::with_capacity(seated_supports.len());
        for w in xs.windows(2) {
            let x0 = w[0];
            let x1 = w[1];
            let dx = x1 - x0;
            if dx <= 1e-9 {
                continue;
            }
            let xm = 0.5 * (x0 + x1);
            y_spans.clear();
            for s in seated_supports {
                if s.x_min <= xm + 1e-9 && s.x_max >= xm - 1e-9 {
                    let y0 = s.y_min.clamp(by0, by1);
                    let y1 = s.y_max.clamp(by0, by1);
                    if y1 > y0 + 1e-9 {
                        y_spans.push((y0, y1));
                    }
                }
            }
            if y_spans.is_empty() {
                continue;
            }
            y_spans.sort_by(|a, b| a.0.total_cmp(&b.0));
            let mut cur_y0 = y_spans[0].0;
            let mut cur_y1 = y_spans[0].1;
            let mut y_len = 0.0;
            for &(ny0, ny1) in &y_spans[1..] {
                if ny0 <= cur_y1 + 1e-9 {
                    cur_y1 = cur_y1.max(ny1);
                } else {
                    y_len += cur_y1 - cur_y0;
                    cur_y0 = ny0;
                    cur_y1 = ny1;
                }
            }
            y_len += cur_y1 - cur_y0;
            covered_area += dx * y_len;
        }
        return Some((covered_area / pad_area).clamp(0.0, 1.0));
    }

    let nx = ((bx1 - bx0) / 0.5).ceil().clamp(16.0, 64.0) as usize;
    let ny = ((by1 - by0) / 0.5).ceil().clamp(16.0, 64.0) as usize;
    let dx = (bx1 - bx0) / (nx as f64);
    let dy = (by1 - by0) / (ny as f64);

    let mut total = 0usize;
    let mut supported = 0usize;
    for ix in 0..nx {
        let px = bx0 + (ix as f64 + 0.5) * dx;
        for iy in 0..ny {
            let py = by0 + (iy as f64 + 0.5) * dy;
            if let Some(ref poly) = c.polygon {
                if poly.len() >= 3 && !point_in_polygon(px, py, poly) {
                    continue;
                }
            }
            total += 1;
            if seated_supports.iter().any(|s| {
                px >= s.x_min - 1e-4
                    && px <= s.x_max + 1e-4
                    && py >= s.y_min - 1e-4
                    && py <= s.y_max + 1e-4
            }) {
                supported += 1;
            }
        }
    }
    if total == 0 {
        None
    } else {
        Some((supported as f64) / (total as f64))
    }
}

/// Check a single clamp against active seated under-supports and emit `CNC-M23`
/// (`clamp_over_unsupported_air`, High-Risk Warning) whenever `< 50%` of its contact pad is supported.
#[allow(clippy::too_many_arguments)]
fn check_clamp_over_unsupported_air(
    c: &StageClamp,
    wp_bounds: &WorkpieceXyBounds,
    seated_supports: &[&UnderSupportBox],
    datum_frame: &crate::datum_frame::Mill3DatumFrame,
    setup_index: usize,
    setup_title: &str,
    stage_name: Option<&str>,
    span: crate::diagnostics::SourceSpan,
    report: &mut ValidationReport,
) {
    let Some(supported_ratio) = compute_clamp_under_support_ratio(c, wp_bounds, seated_supports)
    else {
        return;
    };
    if supported_ratio >= 0.50 {
        return;
    }
    let unsupported_pct = ((1.0 - supported_ratio) * 100.0).round();
    let stage_paren = match stage_name {
        Some(sn) => format!(" (Stage {sn})"),
        None => String::new(),
    };
    let prev_len = report.diagnostics.len();
    report.add_warning(
        "CNC-M23",
        "clamp_over_unsupported_air",
        format!(
            "{unsupported_pct:.0}% of clamp '{}'{} presses over unsupported air outside the declared riser/base — tightening will bow the plate and cause spring-back flatness errors when unclamped.",
            c.name, stage_paren
        ),
        Some(span),
        Some(setup_title),
        None,
        Some("Move the clamp over the declared riser/subplate, or add a matched riser block / machinist screw jack directly under the clamp."),
    );
    if report.diagnostics.len() > prev_len {
        report.attach_last_hierarchy(Some(setup_index), None, stage_name.map(str::to_string));
        let [wx0, wx1, wy0, wy1] = wp_bounds.effective;
        let cx_int = 0.5 * (c.x_min.max(wx0) + c.x_max.min(wx1));
        let cy_int = 0.5 * (c.y_min.max(wy0) + c.y_max.min(wy1));
        let (mx, my) = datum_frame.to_machine_xy(cx_int, cy_int);
        report.attach_last_location(crate::diagnostics::DiagnosticLocation {
            setup_index: Some(setup_index),
            x: (mx * 100.0).round() / 100.0,
            y: (my * 100.0).round() / 100.0,
            z: 0.0,
            dia: None,
            kind: Some("clamp_over_air".into()),
            overlay_kind: Some("zone_ring".into()),
            short_label: Some(format!("CNC-M23 · {} ({unsupported_pct:.0}% over air)", c.name)),
            radius_mm: Some(0.5 * (c.x_max - c.x_min).hypot(c.y_max - c.y_min).clamp(15.0, 60.0)),
            ..Default::default()
        });
    }
}

/// Estimate milling vertical/bending cutting load `F_cut_n` (Newtons) for cantilever plate deflection.
fn estimate_op_cantilever_load_n(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    material: &str,
) -> (f64, f64) {
    let mech = crate::turning_geom::material_mechanics(material);
    let e_mpa = mech.youngs_modulus_gpa * 1000.0;
    let tdia = eval_mm(tool.get("dia"))
        .or_else(|| eval_mm(tool.get("tip_dia")))
        .unwrap_or(12.0)
        .max(1.0);
    let flutes = tool
        .get("flutes")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or(if op.kind == "face_mill" { 5.0 } else { 4.0 })
        .max(1.0);

    let (vc_m_min, rpm) = match op.fields.get("speed").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::SurfaceSpeed && q.value > 0.0 => {
            let vc = q.value;
            let r = (vc * 1000.0) / (std::f64::consts::PI * tdia);
            (vc, r.max(10.0))
        }
        Some(q)
            if matches!(q.dimension, Dimension::SpindleSpeed | Dimension::Count)
                && q.value > 0.0 =>
        {
            let r = q.value;
            let vc = std::f64::consts::PI * tdia * r / 1000.0;
            (vc.max(5.0), r)
        }
        _ => {
            let vc = if mech.specific_cutting_force_n_mm2 >= 1800.0 {
                95.0
            } else {
                220.0
            };
            let r = (vc * 1000.0) / (std::f64::consts::PI * tdia);
            (vc, r.max(10.0))
        }
    };

    let vf_mm_min = match op.fields.get("feed").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::FeedPerMin && q.value > 0.0 => q.value,
        Some(q) if q.dimension == Dimension::FeedPerTooth && q.value > 0.0 => {
            q.value * flutes * rpm
        }
        Some(q) if q.dimension == Dimension::FeedPerRev && q.value > 0.0 => q.value * rpm,
        _ => 240.0,
    };

    let ap_mm = eval_mm(op.fields.get("step_down")).unwrap_or_else(|| {
        if op.kind == "face_mill" {
            let fz = eval_mm(op.fields.get("from_z")).unwrap_or(1.5);
            let tz = eval_mm(op.fields.get("to_z")).unwrap_or(0.0);
            (fz - tz).abs().clamp(0.2, 5.0)
        } else {
            let zt = eval_mm(op.fields.get("z_top")).unwrap_or(0.0);
            let zb = eval_mm(op.fields.get("z_bottom")).unwrap_or(-5.0);
            (zt - zb).abs().clamp(0.2, tdia * 1.5)
        }
    });

    let ae_mm = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent && q.value > 0.0 => tdia * (q.value / 100.0),
        Some(q) if q.dimension == Dimension::Length && q.value > 0.0 => q.value,
        _ => match op.kind.as_str() {
            "face_mill" => tdia * 0.60,
            "slot" => tdia,
            "profile_outside" | "profile_inside" => tdia * 0.25,
            _ => tdia * 0.45,
        },
    };

    let p_kw = crate::turning_geom::estimate_milling_power_kw(
        mech.specific_cutting_force_n_mm2,
        ap_mm,
        ae_mm,
        vf_mm_min,
        0.80,
    );
    let f_tan = (p_kw * 0.80 * 60_000.0) / vc_m_min.max(10.0);
    let is_light_hem = op.kind != "face_mill" && ae_mm <= 0.22 * tdia;
    let k_ax = if is_light_hem { 0.30 } else { 0.65 };
    let kc_ratio = (mech.specific_cutting_force_n_mm2 / 2400.0).clamp(0.10, 1.30);
    // Physically realistic edge-ploughing / axial hammering floor when milling metal with dull/positive inserts
    let f_floor = kc_ratio * tdia.clamp(6.0, 80.0) * if is_light_hem { 2.5 } else { 7.5 };
    let f_cut_n = (f_tan * k_ax).max(f_floor);
    (f_cut_n, e_mpa)
}

#[derive(Debug, Clone)]
struct OverhangAudit {
    max_overhang_mm: f64,
    worst_pt: (f64, f64),
    dominant_x: bool,
    sides_label: String,
}

fn evaluate_points_overhang(
    pts: &[(f64, f64)],
    seated_supports: &[&UnderSupportBox],
) -> Option<OverhangAudit> {
    if pts.is_empty() || seated_supports.is_empty() {
        return None;
    }
    let mut env_x0 = f64::INFINITY;
    let mut env_x1 = f64::NEG_INFINITY;
    let mut env_y0 = f64::INFINITY;
    let mut env_y1 = f64::NEG_INFINITY;
    for s in seated_supports {
        env_x0 = env_x0.min(s.x_min);
        env_x1 = env_x1.max(s.x_max);
        env_y0 = env_y0.min(s.y_min);
        env_y1 = env_y1.max(s.y_max);
    }

    let mut max_neg_x = 0.0f64;
    let mut max_pos_x = 0.0f64;
    let mut max_neg_y = 0.0f64;
    let mut max_pos_y = 0.0f64;
    let mut max_mid = 0.0f64;

    let mut global_max = 0.0f64;
    let mut worst_pt = pts[0];
    let mut worst_dom_x = true;

    for &(px, py) in pts {
        let mut best_dist = f64::INFINITY;
        let mut best_dx = 0.0f64;
        let mut best_dy = 0.0f64;
        for s in seated_supports {
            let cx = px.clamp(s.x_min, s.x_max);
            let cy = py.clamp(s.y_min, s.y_max);
            let dx = px - cx;
            let dy = py - cy;
            let d = dx.hypot(dy);
            if d < best_dist {
                best_dist = d;
                best_dx = dx;
                best_dy = dy;
            }
        }
        if best_dist <= 1e-4 {
            continue;
        }
        let outside_env =
            px < env_x0 - 1e-4 || px > env_x1 + 1e-4 || py < env_y0 - 1e-4 || py > env_y1 + 1e-4;
        let l_eff = if outside_env {
            best_dist
        } else {
            // Fixed-fixed / bridged span between supports is ~8x stiffer than a free cantilever -> L_eff = dist / 2
            best_dist * 0.5
        };
        let dom_x = best_dx.abs() >= best_dy.abs();
        if outside_env {
            if dom_x {
                if best_dx < 0.0 {
                    max_neg_x = max_neg_x.max(l_eff);
                } else {
                    max_pos_x = max_pos_x.max(l_eff);
                }
            } else if best_dy < 0.0 {
                max_neg_y = max_neg_y.max(l_eff);
            } else {
                max_pos_y = max_pos_y.max(l_eff);
            }
        } else {
            max_mid = max_mid.max(l_eff);
        }
        if l_eff > global_max {
            global_max = l_eff;
            worst_pt = (px, py);
            worst_dom_x = dom_x;
        }
    }

    if global_max <= 1e-3 {
        return None;
    }

    let thresh = global_max * 0.90;
    let mut sides: Vec<&'static str> = Vec::new();
    if max_neg_x >= thresh {
        sides.push("left (-X)");
    }
    if max_pos_x >= thresh {
        sides.push("right (+X)");
    }
    if max_neg_y >= thresh {
        sides.push("front (-Y)");
    }
    if max_pos_y >= thresh {
        sides.push("rear (+Y)");
    }
    if sides.is_empty() && max_mid >= thresh {
        sides.push("interior span");
    }
    let sides_label = if sides.is_empty() {
        "overhanging edge".to_string()
    } else {
        sides.join(" & ")
    };

    Some(OverhangAudit {
        max_overhang_mm: global_max,
        worst_pt,
        dominant_x: worst_dom_x,
        sides_label,
    })
}

fn sample_op_cut_points(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    wp_bounds: &WorkpieceXyBounds,
    stage_clamps: &[StageClamp],
    earlier_stages: &[&WorkholdingStage],
    clamp_clearance_mm: f64,
) -> Vec<(f64, f64)> {
    let [wx0, wx1, wy0, wy1] = wp_bounds.effective;
    let mut pts = Vec::new();

    if op.kind == "face_mill" {
        let (fx0, fx1, fy0, fy1) = if let Some(bname) = op.fields.get("boundary").and_then(EvalVal::as_str) {
            if let Some(cont) = prog.contours.get(bname) {
                if let Some(poly) = contour_to_polygon(cont) {
                    let tpoly: Vec<(f64, f64)> = poly
                        .into_iter()
                        .map(|(x, y)| op.transform.apply_xy(x, y))
                        .collect();
                    if let Some((x0, x1, y0, y1)) = polygon_bounds(&tpoly) {
                        (x0.max(wx0), x1.min(wx1), y0.max(wy0), y1.min(wy1))
                    } else {
                        (wx0, wx1, wy0, wy1)
                    }
                } else {
                    (wx0, wx1, wy0, wy1)
                }
            } else {
                (wx0, wx1, wy0, wy1)
            }
        } else {
            (wx0, wx1, wy0, wy1)
        };
        if fx1 <= fx0 + 0.5 || fy1 <= fy0 + 0.5 {
            return pts;
        }
        let nx = ((fx1 - fx0) / 10.0).ceil().clamp(16.0, 72.0) as usize;
        let ny = ((fy1 - fy0) / 10.0).ceil().clamp(10.0, 36.0) as usize;
        for ix in 0..=nx {
            let px = fx0 + (fx1 - fx0) * (ix as f64) / (nx as f64);
            for iy in 0..=ny {
                let py = fy0 + (fy1 - fy0) * (iy as f64) / (ny as f64);
                if stage_clamps.iter().any(|c| c.blocks_xy(px, py, 0.5)) {
                    continue;
                }
                if !earlier_stages.is_empty() {
                    // Point was already machined in an earlier stage unless EVERY earlier stage blocked it
                    // within its clamp footprint (+ radial clearance, since face-mill cutter edge reaches clamp + clearance)
                    let still_unfaced = earlier_stages.iter().all(|prev_st| {
                        prev_st
                            .clamps
                            .iter()
                            .any(|c| c.blocks_xy(px, py, clamp_clearance_mm + 1.0))
                    });
                    if !still_unfaced {
                        continue;
                    }
                }
                pts.push((px, py));
            }
        }
        return pts;
    }

    let cname = op
        .fields
        .get("contour")
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str);
    let Some(cont) = cname.and_then(|cn| prog.contours.get(cn)) else {
        return pts;
    };
    let Some(raw_poly) = contour_to_polygon(cont) else {
        return pts;
    };
    let poly: Vec<(f64, f64)> = raw_poly
        .into_iter()
        .map(|(x, y)| op.transform.apply_xy(x, y))
        .collect();
    if poly.len() < 2 {
        return pts;
    }

    if op.kind == "profile_outside" || op.kind == "profile_inside" {
        for i in 0..poly.len() {
            let a = poly[i];
            let b = poly[(i + 1) % poly.len()];
            let len = (b.0 - a.0).hypot(b.1 - a.1);
            let segs = ((len / 10.0).ceil() as usize).clamp(1, 60);
            for k in 0..=segs {
                let t = (k as f64) / (segs as f64);
                let px = (a.0 + (b.0 - a.0) * t).clamp(wx0, wx1);
                let py = (a.1 + (b.1 - a.1) * t).clamp(wy0, wy1);
                if stage_clamps.iter().any(|c| c.blocks_xy(px, py, 0.5)) {
                    continue;
                }
                pts.push((px, py));
            }
        }
    } else if let Some((cx0, cx1, cy0, cy1)) = polygon_bounds(&poly) {
        let bx0 = cx0.max(wx0);
        let bx1 = cx1.min(wx1);
        let by0 = cy0.max(wy0);
        let by1 = cy1.min(wy1);
        if bx1 > bx0 + 0.5 && by1 > by0 + 0.5 {
            let nx = ((bx1 - bx0) / 10.0).ceil().clamp(8.0, 48.0) as usize;
            let ny = ((by1 - by0) / 10.0).ceil().clamp(8.0, 32.0) as usize;
            for ix in 0..=nx {
                let px = bx0 + (bx1 - bx0) * (ix as f64) / (nx as f64);
                for iy in 0..=ny {
                    let py = by0 + (by1 - by0) * (iy as f64) / (ny as f64);
                    if poly.len() >= 3 && !point_in_polygon(px, py, &poly) {
                        continue;
                    }
                    if stage_clamps.iter().any(|c| c.blocks_xy(px, py, 0.5)) {
                        continue;
                    }
                    pts.push((px, py));
                }
            }
            // Also include polygon vertices clamped to workpiece bounds for exact edge sampling
            for &(vx, vy) in &poly {
                let px = vx.clamp(wx0, wx1);
                let py = vy.clamp(wy0, wy1);
                if !stage_clamps.iter().any(|c| c.blocks_xy(px, py, 0.5)) {
                    pts.push((px, py));
                }
            }
        }
    }
    pts
}

/// Validate Clamping-Over-Air (`CNC-M23`, `clamp_over_unsupported_air`) AND Cantilever Plate
/// Overhang Deflection & Chatter Physics (`CNC-M24`, `workpiece_overhang_chatter` /
/// `workpiece_overhang_advisory`) for a milling setup.
///
/// **CRITICAL GUARD:** Immediately returns with ZERO diagnostics whenever no under-part supports
/// (`risers` / `parallels` / `supports`) are explicitly declared for the setup/stage.
pub fn validate_setup_under_support_physics(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    stage_cfg: Option<&StageConfig>,
    report: &mut ValidationReport,
) {
    let all_supports = extract_under_supports(prog, setup);
    if all_supports.is_empty() {
        return;
    }

    let wp_bounds = setup_workpiece_xy_bounds(prog, setup);
    let wp_z_bottom = setup_workpiece_z_bottom(prog, setup);
    let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, setup);
    let s_title = setup.title.as_str();

    // -------------------------------------------------------------------------
    // 1. Clamping-Over-Unsupported-Air Safety Gate (CNC-M23)
    // -------------------------------------------------------------------------
    if let Some(cfg) = stage_cfg {
        for st in &cfg.stages {
            let stage_sups = extract_under_supports_for_stage(prog, setup, Some(&st.name));
            if stage_sups.is_empty() {
                continue;
            }
            let seated: Vec<&UnderSupportBox> = stage_sups
                .iter()
                .filter(|s| s.z_top >= wp_z_bottom - 2.0)
                .collect();
            for c in &st.clamps {
                check_clamp_over_unsupported_air(
                    c,
                    &wp_bounds,
                    &seated,
                    &datum_frame,
                    setup.index,
                    s_title,
                    Some(&st.name),
                    setup.span,
                    report,
                );
            }
        }
    } else {
        let setup_sups = extract_under_supports_for_stage(prog, setup, None);
        if !setup_sups.is_empty() {
            let seated: Vec<&UnderSupportBox> = setup_sups
                .iter()
                .filter(|s| s.z_top >= wp_z_bottom - 2.0)
                .collect();
            if let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") {
                for (ci, item) in items.iter().enumerate() {
                    if let Some(c) = parse_clamp_eval(item, ci) {
                        check_clamp_over_unsupported_air(
                            &c,
                            &wp_bounds,
                            &seated,
                            &datum_frame,
                            setup.index,
                            s_title,
                            None,
                            setup.span,
                            report,
                        );
                    }
                }
            }
            for step in &setup.steps {
                for op in &step.ops {
                    if op.kind == "clamp_swap" {
                        if let Some(EvalVal::List(items)) = op.fields.get("install_clamps") {
                            for (ci, item) in items.iter().enumerate() {
                                if let Some(c) = parse_clamp_eval(item, ci) {
                                    check_clamp_over_unsupported_air(
                                        &c,
                                        &wp_bounds,
                                        &seated,
                                        &datum_frame,
                                        setup.index,
                                        s_title,
                                        Some(&step.title),
                                        op.span,
                                        report,
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
    }

    // -------------------------------------------------------------------------
    // 2. Cantilever Plate Overhang Deflection & Chatter Physics (CNC-M24)
    // -------------------------------------------------------------------------
    let [wx0, wx1, wy0, wy1] = wp_bounds.effective;
    let plate_x = (wx1 - wx0).abs().max(1.0);
    let plate_y = (wy1 - wy0).abs().max(1.0);

    // Single-stage active clamps (for clipping face_mill footprint if clamps are declared)
    let single_stage_clamps: Vec<StageClamp> = if stage_cfg.is_none() {
        setup
            .workholding
            .get("keep_out")
            .and_then(|v| match v {
                EvalVal::List(items) => Some(
                    items
                        .iter()
                        .enumerate()
                        .filter_map(|(i, it)| parse_clamp_eval(it, i))
                        .collect(),
                ),
                _ => None,
            })
            .unwrap_or_default()
    } else {
        Vec::new()
    };

    // Track worst CNC-M24 finding per (stage_key, step_index) so multiple rough/finish passes
    // in the same step report one clear, highest-severity diagnostic rather than duplicate spam.
    struct WorstOverhangFinding {
        is_high: bool,
        defl_um: f64,
        ld_plate: f64,
        l_overhang: f64,
        t_mm: f64,
        airy_mm: f64,
        sides_label: String,
        worst_pt: (f64, f64),
        op_kind: String,
        tool_name: String,
        step_title: String,
        step_index: usize,
        stage_name: Option<String>,
        span: crate::diagnostics::SourceSpan,
    }
    let mut worst_by_key: HashMap<(Option<String>, usize), WorstOverhangFinding> = HashMap::new();
    let mut key_order: Vec<(Option<String>, usize)> = Vec::new();

    for step in &setup.steps {
        for op in &step.ops {
            if !matches!(
                op.kind.as_str(),
                "face_mill" | "pocket" | "rest_pocket" | "profile_outside" | "profile_inside" | "slot"
            ) {
                continue;
            }
            let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
            let Some(tool) = prog.tools.get(tool_name) else {
                continue;
            };
            let (f_cut_n, e_mpa) = estimate_op_cantilever_load_n(op, tool, &prog.material);

            if let Some(cfg) = stage_cfg {
                let (filter, _) = parse_op_stage_filter(op, cfg);
                let eligible_indices: Vec<usize> = (0..cfg.stages.len())
                    .filter(|&i| filter.allowed.get(i).copied().unwrap_or(true))
                    .collect();

                let mut earlier_stages: Vec<&WorkholdingStage> = Vec::new();
                for &s_idx in &eligible_indices {
                    let st = &cfg.stages[s_idx];
                    let stage_sups = extract_under_supports_for_stage(prog, setup, Some(&st.name));
                    if stage_sups.is_empty() {
                        earlier_stages.push(st);
                        continue;
                    }
                    let seated: Vec<&UnderSupportBox> = stage_sups
                        .iter()
                        .filter(|s| s.z_top >= wp_z_bottom - 2.0)
                        .collect();
                    if seated.is_empty() {
                        earlier_stages.push(st);
                        continue;
                    }

                    // For non-face_mill contour ops, only evaluate in stages that aren't completely
                    // blocked if an earlier stage already ran the entire contour cleanly.
                    let pts = sample_op_cut_points(
                        op,
                        prog,
                        &wp_bounds,
                        &st.clamps,
                        if op.kind == "face_mill" {
                            &earlier_stages
                        } else {
                            &[]
                        },
                        cfg.clamp_clearance_mm,
                    );
                    if let Some(audit) = evaluate_points_overhang(&pts, &seated) {
                        let t_mm = setup_plate_thickness_mm(prog, setup, &seated);
                        let l_ov = audit.max_overhang_mm;
                        let ld_plate = l_ov / t_mm;
                        let (perp_w, span_len) = if audit.dominant_x {
                            (plate_y, plate_x)
                        } else {
                            (plate_x, plate_y)
                        };
                        let b_mm = perp_w.min(2.0 * l_ov).max(10.0);
                        let i_mm4 = b_mm * t_mm.powi(3) / 12.0;
                        let defl_um = (f_cut_n * l_ov.powi(3) / (3.0 * e_mpa * i_mm4)) * 1000.0;

                        if ld_plate > 3.5 || defl_um >= 25.0 {
                            let is_high = ld_plate >= 6.0 || defl_um >= 50.0;
                            let map_key = (Some(st.name.clone()), step.index);
                            let replace = match worst_by_key.get(&map_key) {
                                None => {
                                    key_order.push(map_key.clone());
                                    true
                                }
                                Some(prev) => {
                                    (is_high && !prev.is_high)
                                        || (is_high == prev.is_high && defl_um > prev.defl_um)
                                }
                            };
                            if replace {
                                worst_by_key.insert(
                                    map_key,
                                    WorstOverhangFinding {
                                        is_high,
                                        defl_um,
                                        ld_plate,
                                        l_overhang: l_ov,
                                        t_mm,
                                        airy_mm: 0.22 * span_len,
                                        sides_label: audit.sides_label,
                                        worst_pt: audit.worst_pt,
                                        op_kind: op.kind.clone(),
                                        tool_name: tool_name.to_string(),
                                        step_title: step.title.clone(),
                                        step_index: step.index,
                                        stage_name: Some(st.name.clone()),
                                        span: op.span,
                                    },
                                );
                            }
                        }
                    }

                    // For non-face_mill contour ops that fit completely unobstructed in this stage,
                    // the multistage planner schedules them in this single stage only.
                    if op.kind != "face_mill" && !pts.is_empty() {
                        let op_z_bot = op_bottom_z(op, tool);
                        let all_clear = pts.iter().all(|&(px, py)| {
                            point_clear_of_stage(px, py, st, tool, op_z_bot, cfg.clamp_clearance_mm)
                        });
                        if all_clear {
                            break;
                        }
                    }
                    earlier_stages.push(st);
                }
            } else {
                let setup_sups = extract_under_supports_for_stage(prog, setup, None);
                if setup_sups.is_empty() {
                    continue;
                }
                let seated: Vec<&UnderSupportBox> = setup_sups
                    .iter()
                    .filter(|s| s.z_top >= wp_z_bottom - 2.0)
                    .collect();
                if seated.is_empty() {
                    continue;
                }
                let pts = sample_op_cut_points(
                    op,
                    prog,
                    &wp_bounds,
                    &single_stage_clamps,
                    &[],
                    DEFAULT_CLAMP_CLEARANCE_MM,
                );
                if let Some(audit) = evaluate_points_overhang(&pts, &seated) {
                    let t_mm = setup_plate_thickness_mm(prog, setup, &seated);
                    let l_ov = audit.max_overhang_mm;
                    let ld_plate = l_ov / t_mm;
                    let (perp_w, span_len) = if audit.dominant_x {
                        (plate_y, plate_x)
                    } else {
                        (plate_x, plate_y)
                    };
                    let b_mm = perp_w.min(2.0 * l_ov).max(10.0);
                    let i_mm4 = b_mm * t_mm.powi(3) / 12.0;
                    let defl_um = (f_cut_n * l_ov.powi(3) / (3.0 * e_mpa * i_mm4)) * 1000.0;

                    if ld_plate > 3.5 || defl_um >= 25.0 {
                        let is_high = ld_plate >= 6.0 || defl_um >= 50.0;
                        let map_key = (None, step.index);
                        let replace = match worst_by_key.get(&map_key) {
                            None => {
                                key_order.push(map_key.clone());
                                true
                            }
                            Some(prev) => {
                                (is_high && !prev.is_high)
                                    || (is_high == prev.is_high && defl_um > prev.defl_um)
                            }
                        };
                        if replace {
                            worst_by_key.insert(
                                map_key,
                                WorstOverhangFinding {
                                    is_high,
                                    defl_um,
                                    ld_plate,
                                    l_overhang: l_ov,
                                    t_mm,
                                    airy_mm: 0.22 * span_len,
                                    sides_label: audit.sides_label,
                                    worst_pt: audit.worst_pt,
                                    op_kind: op.kind.clone(),
                                    tool_name: tool_name.to_string(),
                                    step_title: step.title.clone(),
                                    step_index: step.index,
                                    stage_name: None,
                                    span: op.span,
                                },
                            );
                        }
                    }
                }
            }
        }
    }

    for k in key_order {
        let Some(f) = worst_by_key.remove(&k) else {
            continue;
        };
        let safe_l = 3.0 * f.t_mm;
        let stage_ctx = match &f.stage_name {
            Some(sn) => format!(" (Stage {sn})"),
            None => String::new(),
        };
        let (rule, msg) = if f.is_high {
            (
                "workpiece_overhang_chatter",
                format!(
                    "Unsupported workpiece overhang of {:.1}mm ({:.1}× plate thickness) on {}{} under '{}' ({}) — estimated cantilever wing deflection ~{:.0} µm will cause severe chatter and flatness error.",
                    f.l_overhang, f.ld_plate, f.sides_label, stage_ctx, f.op_kind, f.tool_name, f.defl_um
                ),
            )
        } else {
            (
                "workpiece_overhang_advisory",
                format!(
                    "Moderate unsupported workpiece overhang of {:.1}mm ({:.1}× plate thickness) on {}{} under '{}' ({}) — estimated cantilever wing deflection ~{:.0} µm may cause chatter or surface finish marks.",
                    f.l_overhang, f.ld_plate, f.sides_label, stage_ctx, f.op_kind, f.tool_name, f.defl_um
                ),
            )
        };
        let hint = format!(
            "Add matched support blocks or machinist screw jacks under the overhanging ends (keep overhang <= {safe_l:.0}mm = 3× plate thickness) during {}, or space two vises ~{:.0}mm inward from each end with a center support.",
            if f.op_kind == "face_mill" { "facing" } else { "milling" },
            f.airy_mm
        );
        let prev_len = report.diagnostics.len();
        report.add_warning(
            "CNC-M24",
            rule,
            msg,
            Some(f.span),
            Some(s_title),
            Some(&f.step_title),
            Some(&hint),
        );
        if report.diagnostics.len() > prev_len {
            report.attach_last_hierarchy(
                Some(setup.index),
                Some(f.step_index),
                f.stage_name.clone(),
            );
            let (mx, my) = datum_frame.to_machine_xy(f.worst_pt.0, f.worst_pt.1);
            report.attach_last_location(crate::diagnostics::DiagnosticLocation {
                setup_index: Some(setup.index),
                x: (mx * 100.0).round() / 100.0,
                y: (my * 100.0).round() / 100.0,
                z: 0.0,
                dia: None,
                kind: Some("workpiece_overhang".into()),
                overlay_kind: Some("zone_ring".into()),
                short_label: Some(format!(
                    "CNC-M24 · {:.0}mm overhang (~{:.0} µm)",
                    f.l_overhang, f.defl_um
                )),
                radius_mm: Some((f.l_overhang * 0.25).clamp(15.0, 50.0)),
                ..Default::default()
            });
        }
    }
}

fn strip_mirror_suffix(name: &str) -> &str {
    let mut s = name;
    for suf in ["_px_py", "_px_my", "_mx_py", "_mx_my", "_px", "_mx", "_py", "_my"] {
        if let Some(base) = s.strip_suffix(suf) {
            if !base.is_empty() {
                s = base;
                break;
            }
        }
    }
    s
}

/// Format a concise operator-checklist grip summary for a list of installed clamps
/// (e.g. `~18.0mm bite on part, ~37.0mm outside edge`).
pub fn format_clamp_group_grip_summary(
    clamps: &[StageClamp],
    bounds: &WorkpieceXyBounds,
) -> Option<String> {
    if clamps.is_empty() {
        return None;
    }
    // Preserve declaration order per base clamp group name
    let mut groups: Vec<(String, f64, f64, bool)> = Vec::new();
    for c in clamps {
        let base = strip_mirror_suffix(&c.name).to_string();
        let through = is_through_hole_clamp(c);
        let grip = compute_clamp_grip(c, bounds);
        if let Some(existing) = groups.iter_mut().find(|g| g.0 == base) {
            existing.1 = existing.1.min(grip.bite_mm);
            existing.2 = existing.2.min(grip.overhang_mm);
            existing.3 = existing.3 && through;
        } else {
            groups.push((base, grip.bite_mm, grip.overhang_mm, through));
        }
    }
    let parts: Vec<String> = groups
        .iter()
        .map(|(base, bite, over, through)| {
            if *through {
                if groups.len() == 1 {
                    "through-hole subplate mount".to_string()
                } else {
                    format!("{base}: through-hole mount")
                }
            } else if groups.len() == 1 {
                format!("~{bite:.1}mm bite on part, ~{over:.1}mm outside edge")
            } else {
                format!("{base}: ~{bite:.1}mm bite on part, ~{over:.1}mm outside edge")
            }
        })
        .collect();
    if parts.is_empty() {
        None
    } else {
        Some(parts.join("; "))
    }
}

/// Extract multi-stage workholding configuration from `setup.workholding`, if declared,
/// automatically adding any active `datum { pickup: rough_visual, visual_margin: ... }` margin
/// to `clamp_clearance_mm` so visual positioning offset can never bring a cutter into a strap clamp.
pub fn extract_stage_config_for_setup(setup: &ExpandedSetup) -> Option<StageConfig> {
    let mut cfg = extract_stage_config(&setup.workholding)?;
    let vm = crate::datum_frame::rough_visual_margin_mm(setup);
    if vm > 0.0 {
        cfg.clamp_clearance_mm += vm;
    }
    Some(cfg)
}

/// Extract multi-stage workholding configuration from `setup.workholding`, if declared.
pub fn extract_stage_config(wh: &HashMap<String, EvalVal>) -> Option<StageConfig> {
    let EvalVal::List(stage_vals) = wh.get("stages")? else {
        return None;
    };
    if stage_vals.is_empty() {
        return None;
    }
    let clamp_clearance_mm = eval_mm(wh.get("clamp_clearance"))
        .unwrap_or(DEFAULT_CLAMP_CLEARANCE_MM)
        .max(0.5);
    let blend_overlap_mm = eval_mm(wh.get("blend_overlap"))
        .unwrap_or(DEFAULT_BLEND_OVERLAP_MM)
        .max(0.0);
    let allow_overlapping_stages = wh
        .get("allow_overlapping_stages")
        .and_then(EvalVal::as_bool)
        .unwrap_or(false);

    let mut stages = Vec::with_capacity(stage_vals.len());
    for (idx, sv) in stage_vals.iter().enumerate() {
        if let EvalVal::Call { name, kwargs, .. } = sv {
            if name != "stage" {
                continue;
            }
            let sname = kwargs
                .get("name")
                .and_then(EvalVal::as_str)
                .map(str::to_owned)
                .unwrap_or_else(|| format!("Stage {}", idx + 1));
            let mut clamps = Vec::new();
            if let Some(EvalVal::List(items)) = kwargs.get("keep_out") {
                for (ci, item) in items.iter().enumerate() {
                    if let Some(c) = parse_clamp_eval(item, ci) {
                        clamps.push(c);
                    }
                }
            }
            stages.push(WorkholdingStage {
                index: stages.len(),
                name: sname,
                clamps,
            });
        }
    }

    if stages.is_empty() {
        return None;
    }

    Some(StageConfig {
        stages,
        clamp_clearance_mm,
        blend_overlap_mm,
        allow_overlapping_stages,
    })
}

/// Computes the required XY radial clearance from tool axis to a clamp box, accounting for:
/// 1. Cutter cutting radius (`dia / 2`)
/// 2. Shank radius (`shank_dia / 2`) if `op_z_bot + flute_len < clamp_z_top + 1.0`
/// 3. Tool holder radius (`holder_dia / 2`) if `op_z_bot + reach < clamp_z_top + 1.0`
/// 4. Multi-stage stepped holder profile (`holder_stages`) for every stage below `clamp_z_top + 1.0`
///
/// Returns `None` only if `op_z_bot > clamp_z_top + 1.0` (tool stays completely above the clamp).
pub fn effective_radial_margin(
    tool: &HashMap<String, EvalVal>,
    op_z_bot: f64,
    clamp_z_top: f64,
    base_clearance: f64,
) -> Option<f64> {
    if op_z_bot > clamp_z_top + 1.0 {
        return None;
    }
    let tdia = eval_mm(tool.get("dia"))
        .or_else(|| eval_mm(tool.get("tip_dia")))
        .unwrap_or(10.0);
    let mut max_r = tdia * 0.5;

    if let Some(sdia) = eval_mm(tool.get("shank_dia")) {
        let flen = eval_mm(tool.get("flute_len")).unwrap_or(0.0);
        if op_z_bot + flen < clamp_z_top + 1.0 {
            max_r = max_r.max(sdia * 0.5);
        }
    }
    if let Some(hdia) = eval_mm(tool.get("holder_dia")) {
        let reach = eval_mm(tool.get("reach"))
            .or_else(|| eval_mm(tool.get("max_depth")))
            .unwrap_or(30.0);
        if op_z_bot + reach < clamp_z_top + 1.0 {
            max_r = max_r.max(hdia * 0.5);
        }
    }
    let reach = eval_mm(tool.get("reach")).or_else(|| eval_mm(tool.get("max_depth")));
    let stages = parse_tool_holder_stages(tool, reach);
    for st in stages {
        if op_z_bot + st.z_from_tip_mm < clamp_z_top + 1.0 {
            max_r = max_r.max(st.dia_mm * 0.5);
        }
    }

    Some(max_r + base_clearance)
}

/// Returns true if `(x, y)` is clear of EVERY active clamp in `stage` for `tool` cutting to `op_z_bot`.
pub fn point_clear_of_stage(
    x: f64,
    y: f64,
    stage: &WorkholdingStage,
    tool: &HashMap<String, EvalVal>,
    op_z_bot: f64,
    base_clearance: f64,
) -> bool {
    for c in &stage.clamps {
        if let Some(m) = effective_radial_margin(tool, op_z_bot, c.z_top, base_clearance) {
            if c.blocks_xy(x, y, m) {
                return false;
            }
        }
        if let Some((_, _, sz_top)) = c.stud_keepout_box() {
            if let Some(sm) = effective_radial_margin(tool, op_z_bot, sz_top, base_clearance) {
                if c.stud_blocks_xy(x, y, sm) {
                    return false;
                }
            }
        }
    }
    true
}

/// Returns true if every sample along the 2D line segment `(x0, y0) -> (x1, y1)` is clear
/// of every active clamp in `stage` for `tool` cutting to `op_z_bot`.
pub fn segment_clear_of_stage(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    stage: &WorkholdingStage,
    tool: &HashMap<String, EvalVal>,
    op_z_bot: f64,
    base_clearance: f64,
) -> bool {
    let dist = (x1 - x0).hypot(y1 - y0);
    let steps = ((dist / 2.0).ceil() as usize).clamp(1, 200);
    for i in 0..=steps {
        let t = (i as f64) / (steps as f64);
        let x = x0 + (x1 - x0) * t;
        let y = y0 + (y1 - y0) * t;
        if !point_clear_of_stage(x, y, stage, tool, op_z_bot, base_clearance) {
            return false;
        }
    }
    true
}

/// Returns true if the entire `stage` is below `op_z_bot - 1.0` (so no clamp or protruding stud can interfere).
pub fn stage_vertically_cleared(stage: &WorkholdingStage, op_z_bot: f64) -> bool {
    stage
        .clamps
        .iter()
        .all(|c| op_z_bot > c.effective_z_top() + 1.0)
}

/// Computes the effective setup-local stock XY dimensions `(eff_sx, eff_sy)` matching
/// `compiler_mill3.rs`: honors BOTH `setup_local_extents` (for `±X/±Y` side-face setups)
/// AND `2 * visual_margin_mm` (for `datum { pickup: rough_visual }`).
pub fn effective_setup_stock_xy(prog: &ExpandedProgram, setup: &ExpandedSetup) -> (f64, f64) {
    let (raw_sx, raw_sy, raw_sz) = if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() >= 3 {
            (
                eval_mm(t.first()).unwrap_or(100.0).abs().max(1.0),
                eval_mm(t.get(1)).unwrap_or(100.0).abs().max(1.0),
                eval_mm(t.get(2)).unwrap_or(25.0).abs().max(1.0),
            )
        } else if t.len() == 2 {
            (
                eval_mm(t.first()).unwrap_or(100.0).abs().max(1.0),
                eval_mm(t.get(1)).unwrap_or(100.0).abs().max(1.0),
                25.0,
            )
        } else {
            (100.0, 100.0, 25.0)
        }
    } else if let Some(poly_raw) = prog
        .stock
        .get("points")
        .or_else(|| prog.stock.get("vertices"))
    {
        let verts = parse_eval_vertices(Some(poly_raw), prog.stock.get("bulges"));
        let poly = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
        if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
            let sz = eval_mm(
                prog.stock
                    .get("thickness")
                    .or_else(|| prog.stock.get("height")),
            )
            .unwrap_or(25.0)
            .abs()
            .max(1.0);
            ((x1 - x0).max(1.0), (y1 - y0).max(1.0), sz)
        } else {
            (100.0, 100.0, 25.0)
        }
    } else if let Some(d) = eval_mm(prog.stock.get("dia").or_else(|| prog.stock.get("od"))) {
        let h = eval_mm(prog.stock.get("height").or_else(|| prog.stock.get("length")))
            .unwrap_or(25.0)
            .abs()
            .max(1.0);
        (d.abs().max(1.0), d.abs().max(1.0), h)
    } else {
        (100.0, 100.0, 25.0)
    };

    let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let rot = resolved_oris
        .iter()
        .find(|o| o.setup_index == setup.index)
        .map(|o| o.rot)
        .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&setup.orientation));
    let (local_sx, local_sy, _) =
        crate::motion::setup_local_extents(rot, (raw_sx, raw_sy, raw_sz));
    let vm = crate::datum_frame::rough_visual_margin_mm(setup).max(0.0);
    (local_sx + 2.0 * vm, local_sy + 2.0 * vm)
}

fn op_top_z(op: &ExpandedOp) -> f64 {
    match op.kind.as_str() {
        "face_mill" => eval_mm(op.fields.get("from_z")).unwrap_or(1.0),
        "edge_break" => eval_mm(op.fields.get("z_face")).unwrap_or(0.0),
        "engrave" => eval_mm(op.fields.get("z_face"))
            .or_else(|| eval_mm(op.fields.get("z_top")))
            .unwrap_or(0.0),
        "countersink" => eval_mm(op.fields.get("z_top"))
            .or_else(|| eval_mm(op.fields.get("z_face")))
            .unwrap_or(0.0),
        _ => eval_mm(op.fields.get("z_top")).unwrap_or(0.0),
    }
}

fn op_bottom_z(op: &ExpandedOp, tool: &HashMap<String, EvalVal>) -> f64 {
    match op.kind.as_str() {
        "face_mill" => eval_mm(op.fields.get("to_z")).unwrap_or(0.0),
        "edge_break" => {
            let zf = eval_mm(op.fields.get("z_face")).unwrap_or(0.0);
            let sz = eval_mm(op.fields.get("size")).unwrap_or(0.5);
            let tip_off = eval_mm(op.fields.get("tip_offset")).unwrap_or(0.5);
            zf - (sz + tip_off)
        }
        "engrave" => {
            let zf = op_top_z(op);
            let dep = eval_mm(op.fields.get("depth")).unwrap_or(0.25);
            zf - dep
        }
        "countersink" => {
            if let Some(g) = crate::validator::resolve_orbital_countersink_geom(op, tool, None, "") {
                return g.z_bottom;
            }
            let zt = op_top_z(op);
            if let Some(zb) = eval_mm(op.fields.get("z_bottom")) {
                zb
            } else {
                let dep = eval_mm(op.fields.get("depth")).unwrap_or(5.0);
                zt - dep
            }
        }
        "bore" | "circle_mill" => {
            if let Some(bg) = crate::validator::resolve_helical_bore_geom(op, tool) {
                return bg.z_bottom;
            }
            let zt = eval_mm(op.fields.get("z_top")).unwrap_or(0.0);
            if let Some(zb) = eval_mm(op.fields.get("z_bottom")) {
                zb
            } else {
                let dep = eval_mm(op.fields.get("depth")).unwrap_or(10.0);
                zt - dep
            }
        }
        "spot_drill" | "drill" | "ream" | "tap" => {
            let zt = eval_mm(op.fields.get("z_top")).unwrap_or(0.0);
            let dep = eval_mm(op.fields.get("depth")).unwrap_or(10.0);
            let _ = tool;
            zt - dep
        }
        _ => eval_mm(op.fields.get("z_bottom")).unwrap_or(-10.0),
    }
}

/// Returns `(face_footprint_radius_mm, orbital_excursion_radius_mm)` for point-based hole ops.
/// Orbital `countersink` and helical `bore`/`circle_mill` sweep larger diameters than the cutter,
/// so both surface-readiness checks and clamp/holder clearance checks must include the orbit!
fn hole_op_footprint_and_orbit(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    material: &str,
) -> (f64, f64) {
    let tool_r = eval_mm(tool.get("dia")).unwrap_or(6.0) * 0.5;
    if let Some(g) = crate::validator::resolve_orbital_countersink_geom(op, tool, None, material) {
        return ((g.csk_dia * 0.5).max(tool_r), g.orbit_r);
    }
    if let Some(bg) = crate::validator::resolve_helical_bore_geom(op, tool) {
        return ((bg.bore_dia * 0.5).max(tool_r), bg.orbit_r_finish);
    }
    (tool_r, 0.0)
}

// =============================================================================
// 1. INTERVAL HELPERS
// =============================================================================

fn subtract_interval_1d(intervals: Vec<(f64, f64)>, cut: (f64, f64), min_len: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for (a, b) in intervals {
        if cut.1 <= a || cut.0 >= b {
            out.push((a, b));
        } else {
            if cut.0 - a >= min_len {
                out.push((a, cut.0));
            }
            if b - cut.1 >= min_len {
                out.push((cut.1, b));
            }
        }
    }
    out
}

fn merge_intervals_1d(mut ivs: Vec<(f64, f64)>, eps: f64) -> Vec<(f64, f64)> {
    if ivs.is_empty() {
        return ivs;
    }
    ivs.sort_by(|a, b| a.0.total_cmp(&b.0));
    let mut out: Vec<(f64, f64)> = vec![ivs[0]];
    for (a, b) in ivs.into_iter().skip(1) {
        let last = out.last_mut().unwrap();
        if a <= last.1 + eps {
            last.1 = last.1.max(b);
        } else {
            out.push((a, b));
        }
    }
    out
}

fn intersect_intervals_1d(a_list: &[(f64, f64)], b_list: &[(f64, f64)], min_len: f64) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for &(a0, a1) in a_list {
        for &(b0, b1) in b_list {
            let lo = a0.max(b0);
            let hi = a1.min(b1);
            if hi - lo >= min_len {
                out.push((lo, hi));
            }
        }
    }
    merge_intervals_1d(out, 1e-4)
}

// =============================================================================
// 2. FACE MILL STAGE CLIPPING & COVERAGE
// =============================================================================

/// Resolve a user-facing stage selector (`"Stage 1A"`, `"1A"`, `"1"`, `"2"`, etc.) to a 0-based
/// stage index in `cfg.stages`.
pub fn resolve_stage_selector(cfg: &StageConfig, selector: &str) -> Option<usize> {
    let trimmed = selector.trim();
    if trimmed.is_empty() {
        return None;
    }
    if let Ok(num) = trimmed.parse::<usize>() {
        if num >= 1 && num <= cfg.stages.len() {
            return Some(num - 1);
        }
        return None;
    }
    let norm = |s: &str| -> String {
        s.chars()
            .filter(|c| c.is_ascii_alphanumeric())
            .map(|c| c.to_ascii_lowercase())
            .collect()
    };
    let needle = norm(trimmed);
    if let Some(idx) = cfg.stages.iter().position(|st| norm(&st.name) == needle) {
        return Some(idx);
    }
    // Prefix or suffix match (e.g. "1a" matches both "1A End Clamps" and "Stage 1A")
    cfg.stages
        .iter()
        .position(|st| norm(&st.name).starts_with(&needle) || norm(&st.name).ends_with(&needle))
        .or_else(|| cfg.stages.iter().position(|st| norm(&st.name).contains(&needle)))
}

/// Optional per-stage Z override for `face_mill`
/// (`stage_z: [stage(name: "Stage 1A", skip: true, already_at_z: -1.5mm), stage(name: "Stage 1B", from_z: 0.3mm, to_z: -1.5mm)]`).
#[derive(Debug, Clone, Copy)]
pub struct FaceMillStageZOverride {
    pub from_z: Option<f64>,
    pub to_z: Option<f64>,
    pub step_down: Option<f64>,
    pub skip: bool,
    pub already_at_z: Option<f64>,
}

/// Resolved per-stage Z state for a `face_mill` operation across all declared workholding stages.
#[derive(Debug, Clone, Copy)]
pub struct StageZState {
    /// Initial stock top Z in this stage's XY region before this setup runs.
    pub initial_z: f64,
    /// Finished top Z in this stage's XY region after this `face_mill` completes (or `already_at_z` if skipped).
    pub finished_z: f64,
    /// Optional per-stage `step_down` override.
    pub step_down: Option<f64>,
    /// True when facing is skipped in this stage (`skip: true`, `from_z == to_z`, `skip_stages`, or runtime recovery override).
    pub skipped: bool,
}

/// Per-operation stage allow/deny filter (`stages: [...]` and/or `skip_stages: [...]`).
#[derive(Debug, Clone)]
pub struct OpStageFilter {
    /// `allowed[s]` is true if stage `s` is permitted for this operation.
    pub allowed: Vec<bool>,
    /// True if the user explicitly specified `stages:` or `skip_stages:` on this step or operation.
    pub is_filtered: bool,
    /// Names of stages explicitly excluded by this filter.
    pub excluded_stage_names: Vec<String>,
}

impl OpStageFilter {
    pub fn allow_all(n_stages: usize) -> Self {
        Self {
            allowed: vec![true; n_stages],
            is_filtered: false,
            excluded_stage_names: Vec::new(),
        }
    }

    pub fn any_excluded(&self) -> bool {
        self.allowed.iter().any(|&a| !a)
    }

    pub fn apply_skip_all_override(&mut self, cfg: &StageConfig, stage_idx: usize) {
        if stage_idx < self.allowed.len() && self.allowed[stage_idx] {
            self.allowed[stage_idx] = false;
            self.is_filtered = true;
            if !self.excluded_stage_names.contains(&cfg.stages[stage_idx].name) {
                self.excluded_stage_names.push(cfg.stages[stage_idx].name.clone());
            }
        }
    }
}

fn parse_stage_selector_eval_list(
    val: &EvalVal,
    cfg: &StageConfig,
    field_name: &str,
) -> (Vec<usize>, Vec<String>) {
    let mut indices = Vec::new();
    let mut errors = Vec::new();
    let items: Vec<&EvalVal> = match val {
        EvalVal::List(list) => list.iter().collect(),
        single => vec![single],
    };
    for it in items {
        let stage_idx = if let Some(s) = it.as_str() {
            resolve_stage_selector(cfg, s)
        } else if let Some(q) = it.as_qty() {
            let n = q.value.round() as isize;
            if n >= 1 && (n as usize) <= cfg.stages.len() {
                Some((n - 1) as usize)
            } else {
                None
            }
        } else {
            None
        };
        match stage_idx {
            Some(idx) => {
                if !indices.contains(&idx) {
                    indices.push(idx);
                }
            }
            None => {
                errors.push(format!(
                    "{field_name} references an unknown workholding stage (valid stages: {}).",
                    cfg.stages
                        .iter()
                        .map(|s| format!("\"{}\"", s.name))
                        .collect::<Vec<_>>()
                        .join(", ")
                ));
            }
        }
    }
    (indices, errors)
}

/// Parse optional `stages: [...]` (allow-list) and `skip_stages: [...]` (deny-list) on an op
/// (including inherited step-level `_step_stages` / `_step_skip_stages`).
pub fn parse_op_stage_filter(
    op: &ExpandedOp,
    cfg: &StageConfig,
) -> (OpStageFilter, Vec<String>) {
    let n = cfg.stages.len();
    let mut allowed = vec![true; n];
    let mut is_filtered = false;
    let mut errors = Vec::new();

    for key in ["stages", "_step_stages"] {
        if let Some(val) = op.fields.get(key) {
            is_filtered = true;
            let (idxs, errs) = parse_stage_selector_eval_list(
                val,
                cfg,
                if key == "_step_stages" { "step stages" } else { "stages" },
            );
            errors.extend(errs);
            for (s, a) in allowed.iter_mut().enumerate() {
                if !idxs.contains(&s) {
                    *a = false;
                }
            }
        }
    }
    for key in ["skip_stages", "_step_skip_stages"] {
        if let Some(val) = op.fields.get(key) {
            is_filtered = true;
            let (idxs, errs) = parse_stage_selector_eval_list(
                val,
                cfg,
                if key == "_step_skip_stages" {
                    "step skip_stages"
                } else {
                    "skip_stages"
                },
            );
            errors.extend(errs);
            for idx in idxs {
                if idx < allowed.len() {
                    allowed[idx] = false;
                }
            }
        }
    }
    let excluded_stage_names: Vec<String> = cfg
        .stages
        .iter()
        .enumerate()
        .filter(|(i, _)| !allowed[*i])
        .map(|(_, st)| st.name.clone())
        .collect();
    (
        OpStageFilter {
            allowed,
            is_filtered,
            excluded_stage_names,
        },
        errors,
    )
}

/// Parse optional `stage_z: [...]` per-stage Z allowances / skip / pre-machined Z on a `face_mill` op.
pub fn parse_face_mill_stage_z(
    op: &ExpandedOp,
    cfg: &StageConfig,
) -> (HashMap<usize, FaceMillStageZOverride>, Vec<String>) {
    let mut out = HashMap::new();
    let mut errors = Vec::new();
    let Some(EvalVal::List(items)) = op.fields.get("stage_z") else {
        return (out, errors);
    };
    for item in items {
        let EvalVal::Call { name, args, kwargs } = item else {
            errors.push("stage_z entries must be stage(name: \"...\", from_z: ..., to_z: ..., skip: ..., already_at_z: ...) calls.".into());
            continue;
        };
        if name != "stage" && name != "stage_z" {
            errors.push(format!("Unknown stage_z entry '{name}(...)'; expected stage(...)."));
            continue;
        }
        let sel_val = kwargs
            .get("stage")
            .or_else(|| kwargs.get("name"))
            .or_else(|| args.first());
        let stage_idx = if let Some(s) = sel_val.and_then(EvalVal::as_str) {
            resolve_stage_selector(cfg, s)
        } else if let Some(q) = sel_val.and_then(EvalVal::as_qty) {
            let n = q.value.round() as isize;
            if n >= 1 && (n as usize) <= cfg.stages.len() {
                Some((n - 1) as usize)
            } else {
                None
            }
        } else {
            None
        };
        let Some(s_idx) = stage_idx else {
            errors.push("stage_z entry references an unknown workholding stage.".into());
            continue;
        };
        let fz = eval_mm(kwargs.get("from_z"));
        let tz = eval_mm(kwargs.get("to_z"));
        let sd = eval_mm(kwargs.get("step_down"));
        let skip = kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false);
        let already_at_z = eval_mm(kwargs.get("already_at_z"));
        if !skip {
            if let (Some(f), Some(t)) = (fz, tz) {
                if f < t - 1e-6 {
                    errors.push(format!(
                        "stage_z for '{}' has from_z ({f:.3}mm) below to_z ({t:.3}mm).",
                        cfg.stages[s_idx].name
                    ));
                    continue;
                }
            }
        }
        out.insert(
            s_idx,
            FaceMillStageZOverride {
                from_z: fz,
                to_z: tz,
                step_down: sd,
                skip,
                already_at_z,
            },
        );
    }
    (out, errors)
}

/// Resolve concrete per-stage `StageZState` for a `face_mill` operation combining op defaults,
/// DSL `stage_z`, op/step `stages`/`skip_stages` filter, and optional runtime recovery overrides.
pub fn resolve_face_mill_stage_states(
    op: &ExpandedOp,
    cfg: &StageConfig,
    stage_z_map: &HashMap<usize, FaceMillStageZOverride>,
    filter: &OpStageFilter,
    recovery_overrides: &HashMap<usize, crate::motion::StageRecoveryOverride>,
) -> Vec<StageZState> {
    let op_from_z = eval_mm(op.fields.get("from_z")).unwrap_or(1.0);
    let op_to_z = eval_mm(op.fields.get("to_z")).unwrap_or(0.0);
    (0..cfg.stages.len())
        .map(|s_idx| {
            let ov = stage_z_map.get(&s_idx);
            let rec = recovery_overrides.get(&s_idx);
            let eff_to_z = ov.and_then(|o| o.to_z).unwrap_or(op_to_z);
            let eff_from_z = rec
                .and_then(|r| r.from_z_mm)
                .or_else(|| ov.and_then(|o| o.from_z))
                .unwrap_or(op_from_z);
            let eff_step_down = ov.and_then(|o| o.step_down);
            let explicitly_skipped = !filter.allowed.get(s_idx).copied().unwrap_or(true)
                || ov.is_some_and(|o| o.skip)
                || rec.is_some_and(|r| r.skip_facing || r.skip_all_ops);
            let zero_removal = (eff_from_z - eff_to_z).abs() <= 1e-6;
            let skipped = explicitly_skipped || zero_removal;
            if skipped {
                let pre_z = rec
                    .and_then(|r| r.already_at_z_mm)
                    .or_else(|| ov.and_then(|o| o.already_at_z))
                    .unwrap_or(eff_to_z);
                StageZState {
                    initial_z: pre_z,
                    finished_z: pre_z,
                    step_down: eff_step_down,
                    skipped: true,
                }
            } else {
                StageZState {
                    initial_z: eff_from_z,
                    finished_z: eff_to_z,
                    step_down: eff_step_down,
                    skipped: false,
                }
            }
        })
        .collect()
}

/// Extract world-space `(x_min, x_max, y_min, y_max)` bounds for a `face_mill` with optional
/// `boundary:` / `contour:` field. Returns `None` when facing the full stock rectangle.
pub fn face_mill_boundary_bounds(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    cut_dir: &str,
) -> Option<(f64, f64, f64, f64)> {
    let cname = op
        .fields
        .get("boundary")
        .or_else(|| op.fields.get("contour"))
        .and_then(EvalVal::as_str)?;
    let cont = prog.contours.get(cname)?;
    let rings = contour_paths(cont, 0.0, &op.transform, false, cut_dir);
    let mut x_min = f64::INFINITY;
    let mut x_max = f64::NEG_INFINITY;
    let mut y_min = f64::INFINITY;
    let mut y_max = f64::NEG_INFINITY;
    for ring in &rings {
        let mut push_pt = |px: f64, py: f64| {
            x_min = x_min.min(px);
            x_max = x_max.max(px);
            y_min = y_min.min(py);
            y_max = y_max.max(py);
        };
        let mut cur = ring.start;
        push_pt(cur.0, cur.1);
        for seg in &ring.segs {
            match *seg {
                PathSeg2D::Line { to } => {
                    push_pt(to.0, to.1);
                    cur = to;
                }
                PathSeg2D::Arc { to, center, ccw } => {
                    let r = (cur.0 - center.0).hypot(cur.1 - center.1);
                    let a0 = (cur.1 - center.1).atan2(cur.0 - center.0);
                    let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                    let mut sweep = a1 - a0;
                    if ccw {
                        while sweep <= 0.0 {
                            sweep += std::f64::consts::TAU;
                        }
                    } else {
                        while sweep >= 0.0 {
                            sweep -= std::f64::consts::TAU;
                        }
                    }
                    for k in 1..=16 {
                        let a = a0 + sweep * (k as f64) / 16.0;
                        push_pt(center.0 + r * a.cos(), center.1 + r * a.sin());
                    }
                    push_pt(to.0, to.1);
                    cur = to;
                }
            }
        }
    }
    if x_min.is_finite() && x_max > x_min + 0.1 && y_max > y_min + 0.1 {
        Some((x_min, x_max, y_min, y_max))
    } else {
        None
    }
}

/// Effective flat-bottom cutting diameter for face mills after subtracting insert corner radius
/// or 45° lead chamfer (`tdia_eff = dia - 2 * lead_chamfer`), preventing inter-pass ridges at
/// high step-over.
pub fn face_mill_effective_flat_dia(tool: &HashMap<String, EvalVal>) -> f64 {
    let tdia = eval_mm(tool.get("dia")).unwrap_or(50.0);
    let explicit_chamfer = eval_mm(tool.get("lead_chamfer"))
        .or_else(|| eval_mm(tool.get("corner_rad")))
        .or_else(|| eval_mm(tool.get("corner_radius")))
        .or_else(|| eval_mm(tool.get("nose_rad")));
    let chamfer = if let Some(c) = explicit_chamfer {
        c.max(0.0)
    } else if tool.get("type").and_then(EvalVal::as_str) == Some("face_mill") {
        // Typical 45° face-mill insert corner/chamfer flat-bottom reduction
        (tdia * 0.015).clamp(0.5, 1.5)
    } else {
        0.0
    };
    (tdia - 2.0 * chamfer).max(tdia * 0.5).max(1.0)
}

#[derive(Debug, Clone)]
pub struct FaceMillPassLayout {
    pub pass_ys: Vec<f64>,
    pub ae_each: f64,
    pub x_left: f64,
    pub x_right: f64,
    pub is_one_way: bool,
    pub effective_dia: f64,
}

/// Unified raster pass layout shared by validator, multi-stage distributor, and 3-axis compiler.
/// Correctly handles both percentage (`step_over: 55%`) and length (`step_over: 30mm`) quantities,
/// caps Pass 1 radial engagement to `max_ae`, enforces a `min_overlap` floor on the effective
/// flat cutting diameter (`dia - 2 * lead_chamfer`), and honors `pattern: one_way`.
pub fn compute_face_mill_pass_layout(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    sx: f64,
    sy: f64,
    cut_dir: &str,
) -> FaceMillPassLayout {
    compute_face_mill_pass_layout_in_bounds(op, tool, sx, sy, cut_dir, None)
}

/// Compute `face_mill` raster layout over either the full stock `[-sx/2, +sx/2] x [-sy/2, +sy/2]`
/// or an explicit selective facing `boundary` bounding box `(bx0, bx1, by0, by1)`.
///
/// When `bounds` is provided:
/// - Sides reaching the stock edge extend `tr + 2.5mm` into open air for clean lead-in/out.
/// - Interior boundary edges stop the cutter center at `bx0 + tr` / `bx1 - tr` (and `by0 + tr` /
///   `by1 - tr`) so the cutter covers 100% of the boundary without intruding outside it.
pub fn compute_face_mill_pass_layout_in_bounds(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    sx: f64,
    sy: f64,
    cut_dir: &str,
    bounds: Option<(f64, f64, f64, f64)>,
) -> FaceMillPassLayout {
    let tdia = eval_mm(tool.get("dia")).unwrap_or(50.0);
    let tr = tdia * 0.5;
    let tdia_eff = face_mill_effective_flat_dia(tool);
    let tr_eff = tdia_eff * 0.5;
    let chamfer = (tr - tr_eff).max(0.0);
    let is_one_way = op
        .fields
        .get("pattern")
        .and_then(EvalVal::as_str)
        .is_some_and(|p| p.eq_ignore_ascii_case("one_way"));
    let default_so_pct = tool
        .get("max_step_over")
        .and_then(EvalVal::as_qty)
        .map(|q| {
            if q.dimension == Dimension::Percent {
                q.value
            } else if q.dimension == Dimension::Length && tdia > 0.5 {
                (q.value / tdia) * 100.0
            } else {
                65.0
            }
        })
        .map(|m| m.clamp(10.0, 90.0).min(75.0))
        .unwrap_or(65.0);
    let max_ae = match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Percent => tdia * (q.value.clamp(10.0, 95.0) / 100.0),
        Some(q) if q.dimension == Dimension::Length => q.value.clamp(1.0, tdia * 0.95),
        Some(q) => tdia * (q.value.clamp(10.0, 95.0) / 100.0),
        None => tdia * (default_so_pct / 100.0),
    }
    .max(1.0);
    let min_overlap = (tdia_eff * 0.08).clamp(1.5, 5.0).min(tdia_eff * 0.25);
    let max_pitch_no_gap = (tdia_eff - min_overlap).max(1.0);
    // Keep outer-edge radial engagement on Pass 1 <= max_ae AND adjacent flat overlap >= min_overlap
    let eff_max_ae = (max_ae - chamfer).max(1.0).min(max_pitch_no_gap).max(1.0);

    let (bx0, bx1, by0, by1) = bounds.unwrap_or((-sx * 0.5, sx * 0.5, -sy * 0.5, sy * 0.5));
    let x_left = if bx0 <= -sx * 0.5 + 1.0 {
        bx0 - tr - 2.5
    } else if bx1 - bx0 > tdia {
        bx0 + tr
    } else {
        0.5 * (bx0 + bx1)
    };
    let x_right = if bx1 >= sx * 0.5 - 1.0 {
        bx1 + tr + 2.5
    } else if bx1 - bx0 > tdia {
        bx1 - tr
    } else {
        0.5 * (bx0 + bx1)
    };

    let region_sy = (by1 - by0).max(0.5);
    let cy = 0.5 * (by0 + by1);
    let y_touches_pos = by1 >= sy * 0.5 - 1.0;
    let y_touches_neg = by0 <= -sy * 0.5 + 1.0;
    let min_single_overhang = (tdia_eff * 0.05).clamp(1.0, 3.0).min(tdia_eff * 0.15);

    let (pass_ys, ae_each) = if bounds.is_some() && (!y_touches_pos || !y_touches_neg) {
        // Selective interior Y boundary: keep cutter centers inside [by0 + tr, by1 - tr] on interior sides
        let y_hi_c = if y_touches_pos { by1 + tr_eff - eff_max_ae.min(region_sy) } else { by1 - tr };
        let y_lo_c = if y_touches_neg { by0 - tr_eff + eff_max_ae.min(region_sy) } else { by0 + tr };
        if y_hi_c <= y_lo_c + 1e-3 {
            (vec![cy], region_sy)
        } else {
            let span = y_hi_c - y_lo_c;
            let n_int = (span / eff_max_ae).ceil().max(1.0) as usize;
            let pitch = span / (n_int as f64);
            let ys: Vec<f64> = if cut_dir != "conventional" {
                (0..=n_int).map(|k| y_hi_c - (k as f64) * pitch).collect()
            } else {
                (0..=n_int).map(|k| y_lo_c + (k as f64) * pitch).collect()
            };
            (ys, pitch)
        }
    } else {
        // Symmetric multi-pass layout with Pass 1 radial engagement strictly capped <= max_ae
        // and full flat-chord coverage at both +Y and -Y stock edges (zero corner cusps).
        let min_oh_for_ae = (tdia - max_ae).max(0.0);
        let default_oh = (tdia * 0.08)
            .clamp(2.0, 5.0)
            .min(tdia * 0.15)
            .max(min_single_overhang + chamfer);
        let edge_overhang = default_oh.max(min_oh_for_ae).min(tr_eff * 0.92);
        let c_outer = (region_sy * 0.5 + edge_overhang - tr).max(0.0);
        let span = 2.0 * c_outer;
        let max_pitch = max_ae.min(max_pitch_no_gap).max(1.0);
        if span <= 1e-3 && region_sy <= tdia_eff - 2.0 * min_single_overhang + 1e-6 && region_sy <= max_ae + 1e-6 {
            (vec![cy], region_sy)
        } else {
            let n_intervals = (span / max_pitch).ceil().max(1.0) as usize;
            let n_passes = n_intervals + 1;
            let pitch = span / (n_intervals as f64);
            let ys: Vec<f64> = if cut_dir != "conventional" {
                (0..n_passes)
                    .map(|k| (cy + c_outer) - (k as f64) * pitch)
                    .collect()
            } else {
                (0..n_passes)
                    .map(|k| (cy - c_outer) + (k as f64) * pitch)
                    .collect()
            };
            (ys, pitch)
        }
    };
    FaceMillPassLayout {
        pass_ys,
        ae_each,
        x_left,
        x_right,
        is_one_way,
        effective_dia: tdia_eff,
    }
}

#[derive(Debug, Clone)]
pub struct FaceMillPassSeg {
    pub y: f64,
    pub x_start: f64,
    pub x_end: f64,
    /// Optional open-air `(entry_x, entry_y)` coordinate to plunge in open air and roll laterally
    /// into `(entry_x, y)` -> `(x_start, y)` at `z_next` when both `x_start` and `x_end` lie over stock.
    pub entry_xy: Option<(f64, f64)>,
    /// True if this pass can step directly at `z_next` from the end of the previous pass
    /// without retracting (zigzag linking, clear of clamps).
    pub link_from_prev: bool,
    /// True if the plunge point is strictly in open air.
    pub starts_in_air: bool,
}

#[derive(Debug, Clone)]
pub struct FaceMillStagePlan {
    /// For each stage `0..N`, the exact list of `(y, x_start, x_end)` raster segments to run.
    pub stage_passes: Vec<Vec<FaceMillPassSeg>>,
    /// Any stock points `(x, y)` that remained uncovered after all stages (must be empty!).
    pub uncovered_samples: Vec<(f64, f64)>,
    /// Earliest stage index that faced each grid cell (`iy * grid_nx + ix`).
    pub cell_stage: Vec<Option<usize>>,
    pub grid_nx: usize,
    pub grid_ny: usize,
    pub stock_sx: f64,
    pub stock_sy: f64,
    /// Stage/row seams where active clamps clipped `blend_overlap_mm` below half the requested overlap:
    /// `(stage_idx, pass_y, achieved_overlap_mm)`.
    pub clipped_blend_overlaps: Vec<(usize, f64, f64)>,
    /// Per-stage resolved initial/finished Z and skip flags (empty when constructed directly without op context).
    pub stage_z_states: Vec<StageZState>,
}

impl FaceMillStagePlan {
    /// Returns the stage index owning grid cell at `(x, y)`, or `None` if outside the stock rectangle.
    pub fn cell_stage_at(&self, x: f64, y: f64) -> Option<usize> {
        if self.grid_nx == 0 || self.grid_ny == 0 || self.cell_stage.is_empty() {
            return None;
        }
        let half_x = self.stock_sx * 0.5;
        let half_y = self.stock_sy * 0.5;
        if x < -half_x - 1e-4 || x > half_x + 1e-4 || y < -half_y - 1e-4 || y > half_y + 1e-4 {
            return None;
        }
        let dx = self.stock_sx / (self.grid_nx as f64);
        let dy = self.stock_sy / (self.grid_ny as f64);
        let ix = (((x + half_x) / dx).floor() as isize).clamp(0, (self.grid_nx as isize) - 1) as usize;
        let iy = (((y + half_y) / dy).floor() as isize).clamp(0, (self.grid_ny as isize) - 1) as usize;
        self.cell_stage[iy * self.grid_nx + ix]
    }

    /// Returns the local initial stock top Z at `(x, y)` when `stage_z_states` is populated.
    pub fn initial_z_for_point(&self, x: f64, y: f64) -> Option<f64> {
        let st = self.cell_stage_at(x, y)?;
        self.stage_z_states.get(st).map(|s| s.initial_z)
    }

    /// Returns the local finished top Z within radius `r` of `(x, y)` when `stage_z_states` is populated.
    pub fn finished_z_for_point(&self, x: f64, y: f64, r: f64) -> Option<f64> {
        if self.grid_nx == 0 || self.grid_ny == 0 || self.cell_stage.is_empty() || self.stage_z_states.is_empty() {
            return None;
        }
        let half_x = self.stock_sx * 0.5;
        let half_y = self.stock_sy * 0.5;
        let dx = self.stock_sx / (self.grid_nx as f64);
        let dy = self.stock_sy / (self.grid_ny as f64);
        let rad = r.max(0.5);
        if x + rad < -half_x || x - rad > half_x || y + rad < -half_y || y - rad > half_y {
            return None;
        }
        let ix_min = (((x - rad + half_x) / dx).floor() as isize)
            .clamp(0, (self.grid_nx as isize) - 1) as usize;
        let ix_max = (((x + rad + half_x) / dx).ceil() as isize)
            .clamp(0, (self.grid_nx as isize) - 1) as usize;
        let iy_min = (((y - rad + half_y) / dy).floor() as isize)
            .clamp(0, (self.grid_ny as isize) - 1) as usize;
        let iy_max = (((y + rad + half_y) / dy).ceil() as isize)
            .clamp(0, (self.grid_ny as isize) - 1) as usize;
        let rad2 = rad * rad;
        let mut out_z: Option<f64> = None;
        for iy in iy_min..=iy_max {
            let gy = -half_y + (iy as f64 + 0.5) * dy;
            let dy_c = gy - y;
            for ix in ix_min..=ix_max {
                let gx = -half_x + (ix as f64 + 0.5) * dx;
                let dx_c = gx - x;
                if dx_c * dx_c + dy_c * dy_c <= rad2 + (dx * dx + dy * dy) * 0.5 {
                    if let Some(st) = self.cell_stage[iy * self.grid_nx + ix] {
                        if let Some(state) = self.stage_z_states.get(st) {
                            out_z = Some(out_z.map_or(state.finished_z, |z| z.max(state.finished_z)));
                        }
                    }
                }
            }
        }
        out_z
    }

    /// Returns the earliest stage index by which the stock region within radius `r` of `(x, y)`
    /// has been completely faced. Returns `0` if `(x, y)` lies outside the stock rectangle.
    pub fn ready_stage_for_point(&self, x: f64, y: f64, r: f64) -> usize {
        if self.grid_nx == 0 || self.grid_ny == 0 || self.cell_stage.is_empty() {
            return 0;
        }
        let half_x = self.stock_sx * 0.5;
        let half_y = self.stock_sy * 0.5;
        let dx = self.stock_sx / (self.grid_nx as f64);
        let dy = self.stock_sy / (self.grid_ny as f64);
        let rad = r.max(0.5);
        if x + rad < -half_x || x - rad > half_x || y + rad < -half_y || y - rad > half_y {
            return 0;
        }
        let ix_min = (((x - rad + half_x) / dx).floor() as isize)
            .clamp(0, (self.grid_nx as isize) - 1) as usize;
        let ix_max = (((x + rad + half_x) / dx).ceil() as isize)
            .clamp(0, (self.grid_nx as isize) - 1) as usize;
        let iy_min = (((y - rad + half_y) / dy).floor() as isize)
            .clamp(0, (self.grid_ny as isize) - 1) as usize;
        let iy_max = (((y + rad + half_y) / dy).ceil() as isize)
            .clamp(0, (self.grid_ny as isize) - 1) as usize;
        let rad2 = rad * rad;
        let mut max_stage = 0usize;
        for iy in iy_min..=iy_max {
            let gy = -half_y + (iy as f64 + 0.5) * dy;
            let dy_c = gy - y;
            for ix in ix_min..=ix_max {
                let gx = -half_x + (ix as f64 + 0.5) * dx;
                let dx_c = gx - x;
                if dx_c * dx_c + dy_c * dy_c <= rad2 + (dx * dx + dy * dy) * 0.5 {
                    if let Some(st) = self.cell_stage[iy * self.grid_nx + ix] {
                        if st > max_stage {
                            max_stage = st;
                        }
                    }
                }
            }
        }
        max_stage
    }
    /// Returns `true` if every stock grid cell within radius `r` of `(x, y)` has been faced
    /// by stage `<= completed_stage` (or `(x, y)` lies outside the stock rectangle).
    pub fn is_point_faced_by_stage(&self, x: f64, y: f64, r: f64, completed_stage: usize) -> bool {
        if self.grid_nx == 0 || self.grid_ny == 0 || self.cell_stage.is_empty() {
            return true;
        }
        let half_x = self.stock_sx * 0.5;
        let half_y = self.stock_sy * 0.5;
        let dx = self.stock_sx / (self.grid_nx as f64);
        let dy = self.stock_sy / (self.grid_ny as f64);
        let rad = r.max(0.5);
        if x + rad < -half_x || x - rad > half_x || y + rad < -half_y || y - rad > half_y {
            return true;
        }
        let ix_min = (((x - rad + half_x) / dx).floor() as isize)
            .clamp(0, (self.grid_nx as isize) - 1) as usize;
        let ix_max = (((x + rad + half_x) / dx).ceil() as isize)
            .clamp(0, (self.grid_nx as isize) - 1) as usize;
        let iy_min = (((y - rad + half_y) / dy).floor() as isize)
            .clamp(0, (self.grid_ny as isize) - 1) as usize;
        let iy_max = (((y + rad + half_y) / dy).ceil() as isize)
            .clamp(0, (self.grid_ny as isize) - 1) as usize;
        let rad2 = rad * rad;
        for iy in iy_min..=iy_max {
            let gy = -half_y + (iy as f64 + 0.5) * dy;
            let dy_c = gy - y;
            for ix in ix_min..=ix_max {
                let gx = -half_x + (ix as f64 + 0.5) * dx;
                let dx_c = gx - x;
                if dx_c * dx_c + dy_c * dy_c <= rad2 + (dx * dx + dy * dy) * 0.5 {
                    match self.cell_stage[iy * self.grid_nx + ix] {
                        Some(st) if st <= completed_stage => {}
                        _ => return false,
                    }
                }
            }
        }
        true
    }

    /// Per-stage Z-aware readiness query: returns the earliest stage index by which the region
    /// within radius `r` of `(x, y)` has been faced down to/past `op_z_top`, accounting for
    /// skipped/pre-machined stages (`already_at_z`) and different per-stage `to_z` values.
    pub fn ready_stage_for_point_at_z(&self, x: f64, y: f64, r: f64, op_z_top: f64) -> usize {
        if self.stage_z_states.is_empty() {
            return self.ready_stage_for_point(x, y, r);
        }
        if self.grid_nx == 0 || self.grid_ny == 0 || self.cell_stage.is_empty() {
            return 0;
        }
        let half_x = self.stock_sx * 0.5;
        let half_y = self.stock_sy * 0.5;
        let dx = self.stock_sx / (self.grid_nx as f64);
        let dy = self.stock_sy / (self.grid_ny as f64);
        let rad = r.max(0.5);
        if x + rad < -half_x || x - rad > half_x || y + rad < -half_y || y - rad > half_y {
            return 0;
        }
        let ix_min = (((x - rad + half_x) / dx).floor() as isize)
            .clamp(0, (self.grid_nx as isize) - 1) as usize;
        let ix_max = (((x + rad + half_x) / dx).ceil() as isize)
            .clamp(0, (self.grid_nx as isize) - 1) as usize;
        let iy_min = (((y - rad + half_y) / dy).floor() as isize)
            .clamp(0, (self.grid_ny as isize) - 1) as usize;
        let iy_max = (((y + rad + half_y) / dy).ceil() as isize)
            .clamp(0, (self.grid_ny as isize) - 1) as usize;
        let rad2 = rad * rad;
        let mut max_stage = 0usize;
        for iy in iy_min..=iy_max {
            let gy = -half_y + (iy as f64 + 0.5) * dy;
            let dy_c = gy - y;
            for ix in ix_min..=ix_max {
                let gx = -half_x + (ix as f64 + 0.5) * dx;
                let dx_c = gx - x;
                if dx_c * dx_c + dy_c * dy_c <= rad2 + (dx * dx + dy * dy) * 0.5 {
                    if let Some(st) = self.cell_stage[iy * self.grid_nx + ix] {
                        if let Some(state) = self.stage_z_states.get(st) {
                            if !state.skipped
                                && state.finished_z < state.initial_z - 1e-6
                                && (op_z_top <= state.finished_z + 0.05
                                    || op_z_top < state.initial_z - 0.05)
                                && st > max_stage
                            {
                                max_stage = st;
                            }
                        } else if st > max_stage {
                            max_stage = st;
                        }
                    }
                }
            }
        }
        max_stage
    }
}

/// Per-stage initial & finished Z surface map for a multi-stage setup, shared across
/// compiler, hole clearance, voxel simulator, CAD solid preview, and formal certifier.
#[derive(Debug, Clone)]
pub struct StageInitialSurface {
    pub cfg: StageConfig,
    pub stage_initial_z: Vec<f64>,
    pub stage_finished_z: Vec<f64>,
    pub stage_skipped: Vec<bool>,
    pub max_initial_z: f64,
    pub min_initial_z: f64,
    pub face_plan: Option<FaceMillStagePlan>,
    pub face_tool_rad_mm: f64,
    pub stock_half_x: f64,
    pub stock_half_y: f64,
}

impl StageInitialSurface {
    pub fn has_raised_initial_stock(&self) -> bool {
        self.max_initial_z > 1e-4
    }

    pub fn has_pre_machined_stage(&self) -> bool {
        self.stage_initial_z.iter().any(|&z| z < -1e-4)
    }

    pub fn has_nonuniform_initial_z(&self) -> bool {
        self.has_raised_initial_stock() || self.has_pre_machined_stage()
    }

    /// Returns true if `(x, y)` (in unshifted workpiece-center coordinates) is strictly outside
    /// the stock block by at least `face_tool_rad_mm` (guaranteed open air for face-mill plunge).
    pub fn is_open_air_xy(&self, x: f64, y: f64) -> bool {
        let m = self.face_tool_rad_mm.max(0.5);
        x < -self.stock_half_x - m
            || x > self.stock_half_x + m
            || y < -self.stock_half_y - m
            || y > self.stock_half_y + m
    }

    /// Returns the stage index owning `(x, y)` in unshifted workpiece-center coordinates.
    pub fn stage_index_at(&self, x: f64, y: f64) -> Option<usize> {
        if let Some(ref plan) = self.face_plan {
            if let Some(s) = plan.cell_stage_at(x, y) {
                return Some(s);
            }
        }
        if x < -self.stock_half_x - 1e-4
            || x > self.stock_half_x + 1e-4
            || y < -self.stock_half_y - 1e-4
            || y > self.stock_half_y + 1e-4
        {
            return None;
        }
        // Fallback: earliest stage whose clamps do not cover (x, y)
        let margin = self.cfg.clamp_clearance_mm.max(1.0);
        self.cfg
            .stages
            .iter()
            .position(|st| !st.clamps.iter().any(|c| c.blocks_xy(x, y, margin)))
            .or(Some(0))
    }

    /// Returns the initial stock top Z at `(x, y)` (unshifted workpiece-center coordinates).
    pub fn initial_z_at(&self, x: f64, y: f64) -> f64 {
        if let Some(s) = self.stage_index_at(x, y) {
            self.stage_initial_z.get(s).copied().unwrap_or(0.0)
        } else {
            0.0
        }
    }
}

/// Extract per-stage initial & finished Z surface for a multi-stage setup (works both before
/// and after `distribute_multistage_program_with_options`, including when stages are skipped).
pub fn setup_stage_initial_surface(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> Option<StageInitialSurface> {
    let cfg = extract_stage_config_for_setup(setup)?;
    let n_stages = cfg.stages.len();
    if n_stages == 0 {
        return None;
    }
    let (sx, sy) = effective_setup_stock_xy(prog, setup);
    let cut_dir = setup
        .safety
        .get("cut_direction")
        .and_then(EvalVal::as_str)
        .unwrap_or("climb");

    // 1. Prefer authoritative metadata recorded during multi-stage distribution
    let meta_init: Option<Vec<f64>> = match setup.workholding.get("_ms_stage_initial_z") {
        Some(EvalVal::List(vs)) if vs.len() == n_stages => {
            Some(vs.iter().map(|v| eval_mm(Some(v)).unwrap_or(0.0)).collect())
        }
        _ => None,
    };
    let meta_fin: Option<Vec<f64>> = match setup.workholding.get("_ms_stage_finished_z") {
        Some(EvalVal::List(vs)) if vs.len() == n_stages => {
            Some(vs.iter().map(|v| eval_mm(Some(v)).unwrap_or(0.0)).collect())
        }
        _ => None,
    };
    let meta_skip: Option<Vec<bool>> = match setup.workholding.get("_ms_stage_face_skipped") {
        Some(EvalVal::List(vs)) if vs.len() == n_stages => {
            Some(vs.iter().map(|v| v.as_bool().unwrap_or(false)).collect())
        }
        _ => None,
    };

    // 2. Locate first face_mill op (or stored face metadata when all face_mill stages were skipped)
    let first_face_op = setup
        .steps
        .iter()
        .flat_map(|st| st.ops.iter())
        .find(|op| op.kind == "face_mill");

    let mut stage_initial_z = meta_init.unwrap_or_else(|| vec![0.0; n_stages]);
    let mut stage_finished_z = meta_fin.unwrap_or_else(|| vec![0.0; n_stages]);
    let mut stage_skipped = meta_skip.unwrap_or_else(|| vec![false; n_stages]);
    let has_meta = setup.workholding.contains_key("_ms_stage_initial_z");

    if !has_meta {
        if let Some(fop) = first_face_op {
            let (sz_map, _) = parse_face_mill_stage_z(fop, &cfg);
            let (flt, _) = parse_op_stage_filter(fop, &cfg);
            let states = resolve_face_mill_stage_states(fop, &cfg, &sz_map, &flt, &HashMap::new());
            for (i, st) in states.iter().enumerate() {
                stage_initial_z[i] = st.initial_z;
                stage_finished_z[i] = st.finished_z;
                stage_skipped[i] = st.skipped;
            }
        }
    }

    let mut face_tool_rad_mm = 0.0_f64;
    let face_plan = if let Some(fop) = first_face_op {
        let tname = fop.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
        prog.tools.get(tname).map(|tool| {
            face_tool_rad_mm = eval_mm(tool.get("dia")).unwrap_or(50.0) * 0.5;
            let min_to_z = stage_finished_z
                .iter()
                .copied()
                .fold(eval_mm(fop.fields.get("to_z")).unwrap_or(0.0), f64::min);
            let bounds = face_mill_boundary_bounds(prog, fop, cut_dir);
            let layout = compute_face_mill_pass_layout_in_bounds(fop, tool, sx, sy, cut_dir, bounds);
            let mut plan = plan_face_mill_stages_in_bounds(
                &cfg,
                sx,
                sy,
                tool,
                min_to_z,
                &layout.pass_ys,
                layout.ae_each,
                layout.x_left,
                layout.x_right,
                layout.is_one_way,
                cut_dir,
                bounds,
            );
            plan.stage_z_states = (0..n_stages)
                .map(|i| StageZState {
                    initial_z: stage_initial_z[i],
                    finished_z: stage_finished_z[i],
                    step_down: None,
                    skipped: stage_skipped[i],
                })
                .collect();
            plan
        })
    } else if let Some(tname) = setup.workholding.get("_ms_face_tool").and_then(EvalVal::as_str) {
        prog.tools.get(tname).map(|tool| {
            face_tool_rad_mm = eval_mm(tool.get("dia")).unwrap_or(50.0) * 0.5;
            let min_to_z = stage_finished_z.iter().copied().fold(0.0, f64::min);
            let mut synth_fields = HashMap::new();
            synth_fields.insert("tool".into(), EvalVal::Str(tname.to_string()));
            if let Some(so) = setup.workholding.get("_ms_face_step_over") {
                synth_fields.insert("step_over".into(), so.clone());
            }
            if let Some(pat) = setup.workholding.get("_ms_face_pattern") {
                synth_fields.insert("pattern".into(), pat.clone());
            }
            if let Some(bnd) = setup.workholding.get("_ms_face_boundary") {
                synth_fields.insert("boundary".into(), bnd.clone());
            }
            let synth_op = ExpandedOp {
                kind: "face_mill".into(),
                fields: synth_fields,
                setup_title: setup.title.clone(),
                step_title: String::new(),
                step_index: 0,
                op_index: 0,
                transform: Default::default(),
                work_plane: None,
                macro_trace: Vec::new(),
                span: setup.span,
            };
            let bounds = face_mill_boundary_bounds(prog, &synth_op, cut_dir);
            let layout = compute_face_mill_pass_layout_in_bounds(&synth_op, tool, sx, sy, cut_dir, bounds);
            let mut plan = plan_face_mill_stages_in_bounds(
                &cfg,
                sx,
                sy,
                tool,
                min_to_z,
                &layout.pass_ys,
                layout.ae_each,
                layout.x_left,
                layout.x_right,
                layout.is_one_way,
                cut_dir,
                bounds,
            );
            plan.stage_z_states = (0..n_stages)
                .map(|i| StageZState {
                    initial_z: stage_initial_z[i],
                    finished_z: stage_finished_z[i],
                    step_down: None,
                    skipped: stage_skipped[i],
                })
                .collect();
            plan
        })
    } else {
        None
    };

    let max_initial_z = stage_initial_z.iter().copied().fold(0.0_f64, f64::max);
    let min_initial_z = stage_initial_z.iter().copied().fold(0.0_f64, f64::min);

    Some(StageInitialSurface {
        cfg,
        stage_initial_z,
        stage_finished_z,
        stage_skipped,
        max_initial_z,
        min_initial_z,
        face_plan,
        face_tool_rad_mm,
        stock_half_x: sx * 0.5,
        stock_half_y: sy * 0.5,
    })
}

/// Computes the unique `(to_z, FaceMillStagePlan)` list for all `face_mill` operations in `setup`.
/// Deterministic both before and after `distribute_multistage_program`, preserving per-stage
/// initial/finished Z states (`stage_z_states`).
pub fn face_mill_plans_for_setup(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    cfg: &StageConfig,
) -> Vec<(f64, FaceMillStagePlan)> {
    let (sx, sy) = effective_setup_stock_xy(prog, setup);
    let cut_dir = setup
        .safety
        .get("cut_direction")
        .and_then(EvalVal::as_str)
        .unwrap_or("climb");
    let meta_states: Option<Vec<StageZState>> = match (
        setup.workholding.get("_ms_stage_initial_z"),
        setup.workholding.get("_ms_stage_finished_z"),
        setup.workholding.get("_ms_stage_face_skipped"),
    ) {
        (Some(EvalVal::List(inits)), Some(EvalVal::List(fins)), Some(EvalVal::List(skips)))
            if inits.len() == cfg.stages.len()
                && fins.len() == cfg.stages.len()
                && skips.len() == cfg.stages.len() =>
        {
            Some(
                (0..cfg.stages.len())
                    .map(|i| StageZState {
                        initial_z: eval_mm(inits.get(i)).unwrap_or(0.0),
                        finished_z: eval_mm(fins.get(i)).unwrap_or(0.0),
                        step_down: None,
                        skipped: skips.get(i).and_then(EvalVal::as_bool).unwrap_or(false),
                    })
                    .collect(),
            )
        }
        _ => None,
    };
    let mut seen: Vec<(String, i64, i64)> = Vec::new();
    let mut out = Vec::new();
    for step in &setup.steps {
        for op in &step.ops {
            if op.kind != "face_mill" {
                continue;
            }
            let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
            let Some(tool) = prog.tools.get(tname) else {
                continue;
            };
            let (sz_map, _) = parse_face_mill_stage_z(op, cfg);
            let (flt, _) = parse_op_stage_filter(op, cfg);
            let states = meta_states.clone().unwrap_or_else(|| {
                resolve_face_mill_stage_states(op, cfg, &sz_map, &flt, &HashMap::new())
            });
            let min_state_to_z = states
                .iter()
                .map(|s| s.finished_z)
                .fold(eval_mm(op.fields.get("to_z")).unwrap_or(0.0), f64::min);
            let plan_to_z = eval_mm(op.fields.get("_ms_plan_to_z")).unwrap_or(min_state_to_z);
            let bounds = face_mill_boundary_bounds(prog, op, cut_dir);
            let layout = compute_face_mill_pass_layout_in_bounds(op, tool, sx, sy, cut_dir, bounds);
            let key = (
                tname.to_string(),
                (plan_to_z * 100.0).round() as i64,
                (layout.ae_each * 100.0).round() as i64,
            );
            if seen.contains(&key) {
                continue;
            }
            seen.push(key);
            let mut plan = plan_face_mill_stages_in_bounds(
                cfg,
                sx,
                sy,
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
            plan.stage_z_states = states;
            out.push((plan_to_z, plan));
        }
    }
    out
}

/// Computes exact per-stage clipped `face_mill` raster segments across all `stages`,
/// guaranteeing:
/// - Zero tool/shank/holder collision with active clamps in every stage
/// - Zero axial plunging into solid stock (always plunges in open air on -X, +X, or ±Y, or links at cutting Z)
/// - Minimal redundant recutting (Stage k > 0 only cuts uncovered stock + `blend_overlap`)
/// - Exact 2D stock coverage verification across the entire `[−sx/2, +sx/2] × [−sy/2, +sy/2]` face
#[allow(clippy::too_many_arguments)]
pub fn plan_face_mill_stages(
    cfg: &StageConfig,
    sx: f64,
    sy: f64,
    tool: &HashMap<String, EvalVal>,
    to_z: f64,
    pass_ys: &[f64],
    ae_each: f64,
    x_left: f64,
    x_right: f64,
    is_one_way: bool,
    cut_dir: &str,
) -> FaceMillStagePlan {
    plan_face_mill_stages_in_bounds(
        cfg, sx, sy, tool, to_z, pass_ys, ae_each, x_left, x_right, is_one_way, cut_dir, None,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn plan_face_mill_stages_in_bounds(
    cfg: &StageConfig,
    sx: f64,
    sy: f64,
    tool: &HashMap<String, EvalVal>,
    to_z: f64,
    pass_ys: &[f64],
    ae_each: f64,
    x_left: f64,
    x_right: f64,
    is_one_way: bool,
    cut_dir: &str,
    bounds: Option<(f64, f64, f64, f64)>,
) -> FaceMillStagePlan {
    let tdia = eval_mm(tool.get("dia")).unwrap_or(50.0);
    let tr = tdia * 0.5;
    let tdia_eff = face_mill_effective_flat_dia(tool);
    let tr_eff = tdia_eff * 0.5;
    let half_x = sx * 0.5;
    let half_y = sy * 0.5;
    let prefer_pos_x = cut_dir != "conventional";

    // Fine 2D coverage grid over the finished stock face (2.0mm cell size)
    let cell = 2.0f64;
    let nx = ((sx / cell).ceil() as usize).max(4);
    let ny = ((sy / cell).ceil() as usize).max(4);
    let dx = sx / (nx as f64);
    let dy = sy / (ny as f64);
    let mut covered = vec![false; nx * ny];
    let mut cell_stage: Vec<Option<usize>> = vec![None; nx * ny];
    // When selective `boundary:` is provided, pre-mark cells outside the boundary as already covered
    // so multi-stage planning only faces the bounded target region.
    if let Some((bx0, bx1, by0, by1)) = bounds {
        for iy in 0..ny {
            let gy = -half_y + (iy as f64 + 0.5) * dy;
            for ix in 0..nx {
                let gx = -half_x + (ix as f64 + 0.5) * dx;
                if gx < bx0 || gx > bx1 || gy < by0 || gy > by1 {
                    covered[iy * nx + ix] = true;
                }
            }
        }
    }

    let mark_swept = |covered: &mut [bool],
                      cell_stage: &mut [Option<usize>],
                      s_idx: usize,
                      y: f64,
                      xa: f64,
                      xb: f64| {
        let lo_x = xa.min(xb);
        let hi_x = xa.max(xb);
        let eff_r = (tr_eff - 0.15).max(0.5);
        let eff_r2 = eff_r * eff_r;
        let iy_min = (((y - eff_r + half_y) / dy).floor() as isize).clamp(0, (ny as isize) - 1) as usize;
        let iy_max = (((y + eff_r + half_y) / dy).ceil() as isize).clamp(0, (ny as isize) - 1) as usize;
        let ix_min = (((lo_x - eff_r + half_x) / dx).floor() as isize).clamp(0, (nx as isize) - 1) as usize;
        let ix_max = (((hi_x + eff_r + half_x) / dx).ceil() as isize).clamp(0, (nx as isize) - 1) as usize;
        for iy in iy_min..=iy_max {
            let gy = -half_y + (iy as f64 + 0.5) * dy;
            let d_y = gy - y;
            let dy2 = d_y * d_y;
            if dy2 > eff_r2 {
                continue;
            }
            for ix in ix_min..=ix_max {
                let idx = iy * nx + ix;
                if covered[idx] {
                    continue;
                }
                let gx = -half_x + (ix as f64 + 0.5) * dx;
                let d_x = if gx < lo_x {
                    lo_x - gx
                } else if gx > hi_x {
                    gx - hi_x
                } else {
                    0.0
                };
                if d_x * d_x + dy2 <= eff_r2 {
                    covered[idx] = true;
                    cell_stage[idx] = Some(s_idx);
                }
            }
        }
    };

    let mut stage_passes: Vec<Vec<FaceMillPassSeg>> = Vec::with_capacity(cfg.stages.len());
    let mut clipped_blend_overlaps: Vec<(usize, f64, f64)> = Vec::new();
    let eff_r_cov = (tr_eff - 0.15).max(0.5);
    let band_half = (ae_each * 0.55).max(tr_eff * 0.55).min(eff_r_cov * 0.96);
    let y_pos_air = half_y + tr + 2.5;
    let y_neg_air = -(half_y + tr + 2.5);

    for (s_idx, stage) in cfg.stages.iter().enumerate() {
        let mut passes_out: Vec<FaceMillPassSeg> = Vec::new();
        if covered.iter().all(|&c| c) {
            stage_passes.push(passes_out);
            continue;
        }

        // Collect raw (y, xa, xb) segments for this stage first
        let mut raw_segs: Vec<(f64, f64, f64)> = Vec::new();
        for &y in pass_ys {
            let mut clear_ivs = vec![(x_left, x_right)];
            for c in &stage.clamps {
                if let Some(margin) = effective_radial_margin(tool, to_z, c.z_top, cfg.clamp_clearance_mm) {
                    if let Some(ko) = c.x_keepout_at_y(y, margin) {
                        clear_ivs = subtract_interval_1d(clear_ivs, ko, 0.25);
                    }
                }
                if let Some((_, _, sz_top)) = c.stud_keepout_box() {
                    if let Some(sm) = effective_radial_margin(tool, to_z, sz_top, cfg.clamp_clearance_mm) {
                        if let Some(sko) = c.stud_x_keepout_at_y(y, sm) {
                            clear_ivs = subtract_interval_1d(clear_ivs, sko, 0.25);
                        }
                    }
                }
            }
            if clear_ivs.is_empty() {
                continue;
            }

            let desired_ivs: Vec<(f64, f64)> = if s_idx == 0 {
                clear_ivs
            } else {
                let iy_min = (((y - band_half + half_y) / dy).floor() as isize).clamp(0, (ny as isize) - 1) as usize;
                let iy_max = (((y + band_half + half_y) / dy).ceil() as isize).clamp(0, (ny as isize) - 1) as usize;
                let mut uncovered_x = Vec::new();
                let mut run_start: Option<f64> = None;
                let mut max_uncov_dy = 0.0_f64;
                for ix in 0..nx {
                    let mut any_uncov = false;
                    for iy in iy_min..=iy_max {
                        if !covered[iy * nx + ix] {
                            let gy = -half_y + (iy as f64 + 0.5) * dy;
                            let d = (gy - y).abs();
                            if d <= eff_r_cov {
                                any_uncov = true;
                                if d > max_uncov_dy {
                                    max_uncov_dy = d;
                                }
                            }
                        }
                    }
                    let gx0 = -half_x + (ix as f64) * dx;
                    let gx1 = gx0 + dx;
                    if any_uncov {
                        if run_start.is_none() {
                            run_start = Some(gx0);
                        }
                    } else if let Some(rs) = run_start.take() {
                        uncovered_x.push((rs, gx0));
                    }
                    if ix + 1 == nx {
                        if let Some(rs) = run_start.take() {
                            uncovered_x.push((rs, gx1));
                        }
                    }
                }
                if uncovered_x.is_empty() {
                    continue;
                }
                let h_eff = max_uncov_dy.min(eff_r_cov * 0.96);
                let dx_chord = ((eff_r_cov * eff_r_cov - h_eff * h_eff).max(0.0).sqrt() - dx).max(0.0);
                let merged_uncov = merge_intervals_1d(uncovered_x, dx * 2.0);
                let mut target_cx = Vec::new();
                for &(ux0, ux1) in &merged_uncov {
                    let tx0 = (ux0 - cfg.blend_overlap_mm).max(-half_x);
                    let tx1 = (ux1 + cfg.blend_overlap_mm).min(half_x);
                    // Exact circular flat-chord seam offset: place cutter center so its effective
                    // flat edge across the Y-band reaches `tx0`/`tx1` with exact `blend_overlap_mm`
                    // rather than over-sweeping `~tr` back across already-faced Stage 1A stock.
                    let mut cx0 = if tx0 <= -half_x + 1.0 {
                        x_left
                    } else {
                        (tx0 + dx_chord).clamp(x_left, x_right)
                    };
                    let mut cx1 = if tx1 >= half_x - 1.0 {
                        x_right
                    } else {
                        (tx1 - dx_chord).clamp(x_left, x_right)
                    };
                    if cx0 > cx1 {
                        let mid = 0.5 * (tx0 + tx1);
                        cx0 = (mid - 0.5).max(x_left);
                        cx1 = (mid + 0.5).min(x_right);
                    }
                    target_cx.push((cx0, cx1));
                }
                let merged_target = merge_intervals_1d(target_cx, 1.0);
                let clipped = intersect_intervals_1d(&merged_target, &clear_ivs, 0.25);
                // Detect if tight clamps clipped requested blend_overlap_mm down near zero at an interior seam
                if cfg.blend_overlap_mm > 0.5 {
                    let min_req = (cfg.blend_overlap_mm * 0.5).min(1.0);
                    for &(ux0, ux1) in &merged_uncov {
                        if ux0 > -half_x + 1.0 {
                            let best_left_reach = clipped
                                .iter()
                                .map(|&(ca, _)| ca - dx_chord)
                                .reduce(f64::min);
                            if let Some(lr) = best_left_reach {
                                let achieved = (ux0 - lr).max(0.0);
                                if achieved < min_req {
                                    clipped_blend_overlaps.push((s_idx, y, achieved));
                                }
                            }
                        }
                        if ux1 < half_x - 1.0 {
                            let best_right_reach = clipped
                                .iter()
                                .map(|&(_, cb)| cb + dx_chord)
                                .reduce(f64::max);
                            if let Some(rr) = best_right_reach {
                                let achieved = (rr - ux1).max(0.0);
                                if achieved < min_req {
                                    clipped_blend_overlaps.push((s_idx, y, achieved));
                                }
                            }
                        }
                    }
                }
                clipped
            };

            for (xa, xb) in desired_ivs {
                // Skip pure-air passes AND tiny air-grazing slivers (< 1.0mm stock overlap)
                let stock_lo = (xa - tr).max(-half_x);
                let stock_hi = (xb + tr).min(half_x);
                if stock_hi - stock_lo < 1.0 {
                    continue;
                }
                // Also drop tiny sliver on the outside of an end clamp that only barely clips the stock corner
                // (e.g., < 2.5mm engagement outside a clamp when the other stage covers that end cleanly).
                let is_outer_sliver_left = xa <= x_left + 1.0 && (xb + tr - (-half_x)) < 3.0;
                let is_outer_sliver_right = xb >= x_right - 1.0 && (half_x - (xa - tr)) < 3.0;
                if is_outer_sliver_left || is_outer_sliver_right {
                    continue;
                }
                raw_segs.push((y, xa, xb));
            }
        }

        // Cluster raw segments by contiguous X-region so multi-patch stages (e.g. Stage B
        // with left/center/right patches around clamps) zigzag-link smoothly across adjacent
        // Y rows instead of retracting and feeding from ±Y open air on every single row.
        let mut ordered_segs: Vec<(f64, f64, f64)> = Vec::with_capacity(raw_segs.len());
        let mut used = vec![false; raw_segs.len()];
        for start_idx in 0..raw_segs.len() {
            if used[start_idx] {
                continue;
            }
            let mut cur_idx = start_idx;
            used[cur_idx] = true;
            ordered_segs.push(raw_segs[cur_idx]);
            loop {
                let (cy, cxa, cxb) = raw_segs[cur_idx];
                let mut best: Option<(usize, f64)> = None;
                for j in 0..raw_segs.len() {
                    if used[j] {
                        continue;
                    }
                    let (ny, nxa, nxb) = raw_segs[j];
                    let dy = (ny - cy).abs();
                    if dy <= 1e-3 || dy > ae_each * 1.45 {
                        continue;
                    }
                    // Prefer segments in the same X-region whose nearest endpoint can link directly
                    let d_end = (cxb - nxb)
                        .abs()
                        .min((cxb - nxa).abs())
                        .min((cxa - nxa).abs())
                        .min((cxa - nxb).abs());
                    let x_overlap = cxb.min(nxb) - cxa.max(nxa);
                    if d_end <= tdia * 1.25 || x_overlap > 1.0 {
                        let score = d_end + dy * 0.1;
                        if best.is_none_or(|(_, bs)| score < bs) {
                            best = Some((j, score));
                        }
                    }
                }
                if let Some((next_idx, _)) = best {
                    used[next_idx] = true;
                    ordered_segs.push(raw_segs[next_idx]);
                    cur_idx = next_idx;
                } else {
                    break;
                }
            }
        }

        // Convert ordered segments into open-air-entering / smoothly linked passes (ZERO axial plunge into steel!)
        for (y, xa, xb) in ordered_segs {
            let left_in_air = xa + tr <= -half_x - 0.5;
            let right_in_air = xb - tr >= half_x + 0.5;
            let y_in_air = (y - tr >= half_y + 0.5) || (y + tr <= -half_y - 0.5);

            // Check if we can smoothly zigzag-link at cutting depth `z_next` from the previous pass
            // in this same stage (adjacent Y row, connecting segment completely clear of clamps!).
            // Never zigzag-link when `pattern: one_way` is requested (preserves unidirectional climb finish).
            let mut linked_seg: Option<FaceMillPassSeg> = None;
            if !is_one_way {
                if let Some(prev) = passes_out.last() {
                    let dy_step = (y - prev.y).abs();
                    if dy_step > 1e-3 && dy_step <= ae_each * 1.45 {
                        let dist_to_a = (prev.x_end - xa).hypot(dy_step);
                        let dist_to_b = (prev.x_end - xb).hypot(dy_step);
                        let (cand_start, cand_end) = if dist_to_b < dist_to_a {
                            (xb, xa)
                        } else {
                            (xa, xb)
                        };
                        // Only link directly if the stepover is short (stays on the same side of any clamp)
                        // and the connecting segment is 100% clear of all active clamps!
                        if (prev.x_end - cand_start).abs() <= tdia * 1.25
                            && segment_clear_of_stage(
                                prev.x_end,
                                prev.y,
                                cand_start,
                                y,
                                stage,
                                tool,
                                to_z,
                                cfg.clamp_clearance_mm,
                            )
                        {
                            linked_seg = Some(FaceMillPassSeg {
                                y,
                                x_start: cand_start,
                                x_end: cand_end,
                                entry_xy: None,
                                link_from_prev: true,
                                starts_in_air: false,
                            });
                        }
                    }
                }
            }

            let mut split_second_half: Option<FaceMillPassSeg> = None;
            let seg = if let Some(ls) = linked_seg {
                ls
            } else if is_one_way {
                // Honor unidirectional cutting direction (`xa -> xb` for climb, `xb -> xa` for conventional).
                let (pref_start, pref_end, pref_air, opp_air) = if prefer_pos_x {
                    (xa, xb, left_in_air || y_in_air, right_in_air)
                } else {
                    (xb, xa, right_in_air || y_in_air, left_in_air)
                };
                if pref_air {
                    FaceMillPassSeg {
                        y,
                        x_start: pref_start,
                        x_end: pref_end,
                        entry_xy: None,
                        link_from_prev: false,
                        starts_in_air: true,
                    }
                } else {
                    // Try rolling in from ±Y open air directly at `pref_start` to keep 100% unidirectional climb!
                    let y_cands = if (y_pos_air - y).abs() <= (y_neg_air - y).abs() {
                        [y_pos_air, y_neg_air]
                    } else {
                        [y_neg_air, y_pos_air]
                    };
                    let mut one_way_entry = None;
                    for ey in y_cands {
                        if segment_clear_of_stage(pref_start, ey, pref_start, y, stage, tool, to_z, cfg.clamp_clearance_mm) {
                            one_way_entry = Some((pref_start, ey));
                            break;
                        }
                    }
                    if let Some((ex, ey)) = one_way_entry {
                        FaceMillPassSeg {
                            y,
                            x_start: pref_start,
                            x_end: pref_end,
                            entry_xy: Some((ex, ey)),
                            link_from_prev: false,
                            starts_in_air: true,
                        }
                    } else if opp_air {
                        FaceMillPassSeg {
                            y,
                            x_start: pref_end,
                            x_end: pref_start,
                            entry_xy: None,
                            link_from_prev: false,
                            starts_in_air: true,
                        }
                    } else {
                        // Fall back to open-air ±Y entry at the opposite end if blocked at `pref_start`
                        let mut alt_entry = None;
                        for ey in y_cands {
                            if segment_clear_of_stage(pref_end, ey, pref_end, y, stage, tool, to_z, cfg.clamp_clearance_mm) {
                                alt_entry = Some((pref_end, ey));
                                break;
                            }
                        }
                        if let Some((ex, ey)) = alt_entry {
                            FaceMillPassSeg {
                                y,
                                x_start: pref_end,
                                x_end: pref_start,
                                entry_xy: Some((ex, ey)),
                                link_from_prev: false,
                                starts_in_air: true,
                            }
                        } else {
                            FaceMillPassSeg {
                                y,
                                x_start: pref_start,
                                x_end: pref_end,
                                entry_xy: None,
                                link_from_prev: false,
                                starts_in_air: false,
                            }
                        }
                    }
                }
            } else if left_in_air || y_in_air {
                FaceMillPassSeg {
                    y,
                    x_start: xa,
                    x_end: xb,
                    entry_xy: None,
                    link_from_prev: false,
                    starts_in_air: true,
                }
            } else if right_in_air {
                // Right end is in open air: plunge in air at `xb` and feed inward to `xa`!
                FaceMillPassSeg {
                    y,
                    x_start: xb,
                    x_end: xa,
                    entry_xy: None,
                    link_from_prev: false,
                    starts_in_air: true,
                }
            } else {
                // Both X ends lie over stock (e.g., Stage 1A bounded by left & right end clamps).
                // Plunge in 100% open air off the ±Y stock edge and roll laterally into the pass!
                let mut candidates = [
                    (xa, xb, xa, y_pos_air, (y_pos_air - y).abs()),
                    (xa, xb, xa, y_neg_air, (y_neg_air - y).abs()),
                    (xb, xa, xb, y_pos_air, (y_pos_air - y).abs()),
                    (xb, xa, xb, y_neg_air, (y_neg_air - y).abs()),
                ];
                candidates.sort_by(|a, b| a.4.total_cmp(&b.4));
                let mut chosen = None;
                for (xs, xe, ex, ey, _) in candidates {
                    if segment_clear_of_stage(ex, ey, ex, y, stage, tool, to_z, cfg.clamp_clearance_mm) {
                        chosen = Some((xs, xe, ex, ey));
                        break;
                    }
                }
                if let Some((xs, xe, ex, ey)) = chosen {
                    FaceMillPassSeg {
                        y,
                        x_start: xs,
                        x_end: xe,
                        entry_xy: Some((ex, ey)),
                        link_from_prev: false,
                        starts_in_air: true,
                    }
                } else {
                    // Search interior X coordinates along `[xa, xb]` for a clear ±Y open-air entry corridor.
                    // Split into two non-overlapping halves (`ex -> xa` then rapid back to cleared `ex -> xb`)
                    // so we NEVER double-back and re-cut `[ex, xa]` twice!
                    let mut interior_chosen = None;
                    let y_order = if (y_pos_air - y).abs() <= (y_neg_air - y).abs() {
                        [y_pos_air, y_neg_air]
                    } else {
                        [y_neg_air, y_pos_air]
                    };
                    for ey in y_order {
                        for frac in [0.5, 0.25, 0.75, 0.15, 0.85, 0.35, 0.65] {
                            let ex = xa + (xb - xa) * frac;
                            if segment_clear_of_stage(ex, ey, ex, y, stage, tool, to_z, cfg.clamp_clearance_mm)
                                && segment_clear_of_stage(ex, y, xa, y, stage, tool, to_z, cfg.clamp_clearance_mm)
                                && segment_clear_of_stage(ex, y, xb, y, stage, tool, to_z, cfg.clamp_clearance_mm)
                            {
                                interior_chosen = Some((ex, ey));
                                break;
                            }
                        }
                        if interior_chosen.is_some() {
                            break;
                        }
                    }
                    if let Some((ex, ey)) = interior_chosen {
                        if (ex - xa).abs() > 1.0 && (xb - ex).abs() > 1.0 {
                            split_second_half = Some(FaceMillPassSeg {
                                y,
                                x_start: ex,
                                x_end: xb,
                                entry_xy: None,
                                link_from_prev: false,
                                starts_in_air: true,
                            });
                            FaceMillPassSeg {
                                y,
                                x_start: ex,
                                x_end: xa,
                                entry_xy: Some((ex, ey)),
                                link_from_prev: false,
                                starts_in_air: true,
                            }
                        } else {
                            let (xs, xe) = if (ex - xa).abs() <= (xb - ex).abs() {
                                (xa, xb)
                            } else {
                                (xb, xa)
                            };
                            FaceMillPassSeg {
                                y,
                                x_start: xs,
                                x_end: xe,
                                entry_xy: Some((ex, ey)),
                                link_from_prev: false,
                                starts_in_air: true,
                            }
                        }
                    } else {
                        FaceMillPassSeg {
                            y,
                            x_start: xa,
                            x_end: xb,
                            entry_xy: None,
                            link_from_prev: false,
                            starts_in_air: false,
                        }
                    }
                }
            };

            mark_swept(&mut covered, &mut cell_stage, s_idx, y, xa, xb);
            passes_out.push(seg);
            if let Some(second) = split_second_half {
                passes_out.push(second);
            }
        }

        stage_passes.push(passes_out);
    }

    let mut uncovered_samples = Vec::new();
    for iy in 0..ny {
        for ix in 0..nx {
            if !covered[iy * nx + ix] {
                let gx = -half_x + (ix as f64 + 0.5) * dx;
                let gy = -half_y + (iy as f64 + 0.5) * dy;
                uncovered_samples.push((gx, gy));
            }
        }
    }

    FaceMillStagePlan {
        stage_passes,
        uncovered_samples,
        cell_stage,
        grid_nx: nx,
        grid_ny: ny,
        stock_sx: sx,
        stock_sy: sy,
        clipped_blend_overlaps,
        stage_z_states: Vec::new(),
    }
}

// =============================================================================
// 3. EXACT CONTOUR PATH SLICING (PROFILE / EDGE_BREAK)
// =============================================================================

#[derive(Debug, Clone)]
struct SegParam {
    from: (f64, f64),
    seg: PathSeg2D,
    s_start: f64,
    length: f64,
}

impl SegParam {
    fn eval(&self, local_s: f64) -> (f64, f64) {
        let t = (local_s / self.length.max(1e-9)).clamp(0.0, 1.0);
        match self.seg {
            PathSeg2D::Line { to } => (
                self.from.0 + (to.0 - self.from.0) * t,
                self.from.1 + (to.1 - self.from.1) * t,
            ),
            PathSeg2D::Arc { to, center, ccw } => {
                let r = (self.from.0 - center.0).hypot(self.from.1 - center.1);
                let a0 = (self.from.1 - center.1).atan2(self.from.0 - center.0);
                let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                let sweep = arc_sweep(a0, a1, ccw);
                let ang = a0 + sweep * t;
                (center.0 + r * ang.cos(), center.1 + r * ang.sin())
            }
        }
    }

    fn eval_tangent(&self, local_s: f64) -> (f64, f64) {
        let t = (local_s / self.length.max(1e-9)).clamp(0.0, 1.0);
        match self.seg {
            PathSeg2D::Line { to } => {
                let dx = to.0 - self.from.0;
                let dy = to.1 - self.from.1;
                let len = dx.hypot(dy).max(1e-9);
                (dx / len, dy / len)
            }
            PathSeg2D::Arc { to, center, ccw } => {
                let a0 = (self.from.1 - center.1).atan2(self.from.0 - center.0);
                let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                let sweep = arc_sweep(a0, a1, ccw);
                let ang = a0 + sweep * t;
                if ccw {
                    (-ang.sin(), ang.cos())
                } else {
                    (ang.sin(), -ang.cos())
                }
            }
        }
    }

    fn sub_segment(&self, s0: f64, s1: f64) -> Option<((f64, f64), PathSeg2D)> {
        if s1 - s0 <= 1e-4 {
            return None;
        }
        let p0 = self.eval(s0);
        let p1 = self.eval(s1);
        match self.seg {
            PathSeg2D::Line { .. } => Some((p0, PathSeg2D::Line { to: p1 })),
            PathSeg2D::Arc { center, ccw, .. } => Some((
                p0,
                PathSeg2D::Arc {
                    to: p1,
                    center,
                    ccw,
                },
            )),
        }
    }
}

fn arc_sweep(a0: f64, a1: f64, ccw: bool) -> f64 {
    let tau = std::f64::consts::TAU;
    let mut d = a1 - a0;
    if ccw {
        while d <= 1e-9 {
            d += tau;
        }
        if d > tau + 1e-6 {
            d -= tau;
        }
    } else {
        while d >= -1e-9 {
            d -= tau;
        }
        if d < -tau - 1e-6 {
            d += tau;
        }
    }
    d
}

fn parameterize_path(path: &ContourPath2D) -> (Vec<SegParam>, f64, bool) {
    let mut out = Vec::with_capacity(path.segs.len());
    let mut cur = path.start;
    let mut total = 0.0;
    for seg in &path.segs {
        let (next, len) = match *seg {
            PathSeg2D::Line { to } => (to, (to.0 - cur.0).hypot(to.1 - cur.1)),
            PathSeg2D::Arc { to, center, ccw } => {
                let r = (cur.0 - center.0).hypot(cur.1 - center.1);
                let a0 = (cur.1 - center.1).atan2(cur.0 - center.0);
                let a1 = (to.1 - center.1).atan2(to.0 - center.0);
                let sw = arc_sweep(a0, a1, ccw).abs();
                (to, r * sw)
            }
        };
        if len > 1e-5 {
            out.push(SegParam {
                from: cur,
                seg: seg.clone(),
                s_start: total,
                length: len,
            });
            total += len;
        }
        cur = next;
    }
    let is_closed = (cur.0 - path.start.0).hypot(cur.1 - path.start.1) <= 0.05;
    (out, total, is_closed)
}

fn eval_path_at(params: &[SegParam], total_len: f64, s: f64) -> (f64, f64) {
    if params.is_empty() {
        return (0.0, 0.0);
    }
    let sc = s.clamp(0.0, total_len);
    for sp in params {
        if sc <= sp.s_start + sp.length + 1e-7 {
            return sp.eval(sc - sp.s_start);
        }
    }
    let last = params.last().unwrap();
    last.eval(last.length)
}

fn eval_path_pos_tangent_at(
    params: &[SegParam],
    total_len: f64,
    s: f64,
) -> ((f64, f64), (f64, f64)) {
    if params.is_empty() {
        return ((0.0, 0.0), (1.0, 0.0));
    }
    let sc = s.clamp(0.0, total_len);
    for sp in params {
        if sc <= sp.s_start + sp.length + 1e-7 {
            let ls = sc - sp.s_start;
            return (sp.eval(ls), sp.eval_tangent(ls));
        }
    }
    let last = params.last().unwrap();
    (last.eval(last.length), last.eval_tangent(last.length))
}

fn path_is_ccw(params: &[SegParam], total_len: f64) -> bool {
    if params.is_empty() || total_len <= 1e-6 {
        return true;
    }
    let n = 64usize;
    let mut area2 = 0.0;
    let mut prev = eval_path_at(params, total_len, 0.0);
    for i in 1..=n {
        let cur = eval_path_at(params, total_len, total_len * (i as f64) / (n as f64));
        area2 += prev.0 * cur.1 - cur.0 * prev.1;
        prev = cur;
    }
    area2 >= 0.0
}

fn dist_point_to_seg(px: f64, py: f64, from: (f64, f64), seg: &PathSeg2D) -> f64 {
    match *seg {
        PathSeg2D::Line { to } => {
            let dx = to.0 - from.0;
            let dy = to.1 - from.1;
            let len2 = dx * dx + dy * dy;
            if len2 <= 1e-12 {
                return (px - from.0).hypot(py - from.1);
            }
            let t = (((px - from.0) * dx + (py - from.1) * dy) / len2).clamp(0.0, 1.0);
            let qx = from.0 + dx * t;
            let qy = from.1 + dy * t;
            (px - qx).hypot(py - qy)
        }
        PathSeg2D::Arc { to, center, ccw } => {
            let r = (from.0 - center.0).hypot(from.1 - center.1);
            let a0 = (from.1 - center.1).atan2(from.0 - center.0);
            let a1 = (to.1 - center.1).atan2(to.0 - center.0);
            let sweep = arc_sweep(a0, a1, ccw);
            let ap = (py - center.1).atan2(px - center.0);
            let tau = std::f64::consts::TAU;
            let mut rel = ap - a0;
            let on_arc = if ccw {
                while rel < -1e-9 {
                    rel += tau;
                }
                while rel >= tau - 1e-9 {
                    rel -= tau;
                }
                rel <= sweep + 1e-6
            } else {
                while rel > 1e-9 {
                    rel -= tau;
                }
                while rel <= -tau + 1e-9 {
                    rel += tau;
                }
                rel >= sweep - 1e-6
            };
            if on_arc {
                ((px - center.0).hypot(py - center.1) - r).abs()
            } else {
                (px - from.0)
                    .hypot(py - from.1)
                    .min((px - to.0).hypot(py - to.1))
            }
        }
    }
}

pub(crate) fn dist_point_to_contour_path(px: f64, py: f64, path: &ContourPath2D) -> f64 {
    let mut cur = path.start;
    let mut best = (px - cur.0).hypot(py - cur.1);
    for seg in &path.segs {
        let d = dist_point_to_seg(px, py, cur, seg);
        if d < best {
            best = d;
        }
        cur = match *seg {
            PathSeg2D::Line { to } => to,
            PathSeg2D::Arc { to, .. } => to,
        };
    }
    best
}

/// Cumulative per-stage wall/slot coverage produced by a prior milling operation
/// (`profile_outside`, `profile_inside`, `slot`, `pocket`, `rest_pocket`) on a contour.
/// Used to intersect multi-stage `edge_break` spans with walls that have ACTUALLY been
/// milled by Stage `0..=k`, preventing short chamfer tools from plunging into uncut stock.
#[derive(Debug, Clone)]
pub(crate) enum MilledCoverageKind {
    /// Entire contour wall was milled intact in stage `s_idx`.
    WholeAtStage(usize),
    /// Contour wall/slot toolpaths milled in each stage `0..N` at signed `offset` from the nominal wall.
    Paths {
        offset: f64,
        stage_paths: Vec<Vec<ContourPath2D>>,
    },
    /// Narrow-slot pocket decomposition along centerline `axis`.
    NarrowSlot {
        axis: NarrowSlotAxis,
        stage_segs: Vec<Vec<NarrowSlotStageSeg>>,
    },
}

#[derive(Debug, Clone)]
pub(crate) struct ContourMilledStagePlan {
    pub(crate) contour_name: String,
    pub(crate) transform_sig: [i64; 7],
    pub(crate) kind: MilledCoverageKind,
}

fn edge_break_signed_offset(
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    cont: &EvaluatedContour,
) -> (bool, f64) {
    let ins = op.fields.get("side").and_then(EvalVal::as_str) == Some("inside");
    if contour_is_pre_offset(cont) {
        return (ins, 0.0);
    }
    let tip_r = tool
        .get("tip_dia")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value * 0.5)
        .unwrap_or_else(|| eval_mm(tool.get("tip_rad")).unwrap_or(0.2))
        .max(0.0);
    let tip_off = eval_mm(op.fields.get("tip_offset")).unwrap_or(0.5).max(0.0);
    let angle_deg = tool
        .get("angle")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value)
        .unwrap_or(90.0)
        .clamp(10.0, 170.0);
    let half_tan = (angle_deg * 0.5).to_radians().tan();
    let center_off = tip_r + tip_off * half_tan;
    (ins, if ins { -center_off } else { center_off })
}

fn point_milled_by_stage(
    px: f64,
    py: f64,
    nx: f64,
    ny: f64,
    eb_offset: f64,
    stage_idx: usize,
    milled_plans: &[&ContourMilledStagePlan],
) -> bool {
    for mp in milled_plans {
        let ok = match &mp.kind {
            MilledCoverageKind::WholeAtStage(s) => stage_idx >= *s,
            MilledCoverageKind::NarrowSlot { axis, stage_segs } => {
                let s_proj = (px - axis.cx) * axis.ux + (py - axis.cy) * axis.uy;
                let check_seg = |seg: &NarrowSlotStageSeg| -> bool {
                    if s_proj < -axis.half_c - 0.1 {
                        seg.has_neg_cap
                    } else if s_proj > axis.half_c + 0.1 {
                        seg.has_pos_cap
                    } else {
                        s_proj >= seg.s_start - 0.05 && s_proj <= seg.s_end + 0.05
                    }
                };
                let any_all = stage_segs.iter().any(|segs| segs.iter().any(check_seg));
                if !any_all {
                    // Fallback: check nearest stage covering `s_proj`
                    let mut best_all = f64::INFINITY;
                    let mut best_cum = f64::INFINITY;
                    for (si, segs) in stage_segs.iter().enumerate() {
                        for seg in segs {
                            let d = if s_proj < seg.s_start {
                                seg.s_start - s_proj
                            } else if s_proj > seg.s_end {
                                s_proj - seg.s_end
                            } else {
                                0.0
                            };
                            if d < best_all {
                                best_all = d;
                            }
                            if si <= stage_idx && d < best_cum {
                                best_cum = d;
                            }
                        }
                    }
                    best_cum <= best_all + 0.05
                } else {
                    stage_segs
                        .iter()
                        .take(stage_idx + 1)
                        .any(|segs| segs.iter().any(check_seg))
                }
            }
            MilledCoverageKind::Paths { offset, stage_paths } => {
                let delta = *offset - eb_offset;
                let mx = px + nx * delta;
                let my = py + ny * delta;
                let mut best_all = f64::INFINITY;
                let mut best_cum = f64::INFINITY;
                for (si, paths) in stage_paths.iter().enumerate() {
                    for p in paths {
                        let d = dist_point_to_contour_path(mx, my, p);
                        if d < best_all {
                            best_all = d;
                        }
                        if si <= stage_idx && d < best_cum {
                            best_cum = d;
                        }
                    }
                }
                // `best_cum <= best_all + 0.05` is 0.05mm exact along milled walls/fillets
                // and naturally handles sharp inner corners where no stage reaches 0.0mm.
                !best_all.is_finite() || best_cum <= best_all + 0.05
            }
        };
        if !ok {
            return false;
        }
    }
    true
}

pub(crate) fn contour_transform_sig(t: &crate::expander::Transform2D) -> [i64; 7] {
    let q = |v: f64| (v * 10000.0).round() as i64;
    [q(t.a), q(t.b), q(t.tx), q(t.c), q(t.d), q(t.ty), q(t.dz)]
}

/// Computes cumulative per-stage milled wall coverage plans for all `profile_outside`,
/// `profile_inside`, `slot`, `pocket`, and `rest_pocket` operations in `setup` that mill
/// `(target_contour, target_xsig)`. Deterministic both before and after
/// `distribute_multistage_program`, matching `face_mill_plans_for_setup`.
pub(crate) fn contour_milled_plans_for_setup(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    cfg: &StageConfig,
    target_contour: &str,
    target_xsig: [i64; 7],
    face_plans: &[(f64, FaceMillStagePlan)],
) -> Vec<ContourMilledStagePlan> {
    let cut_dir = setup
        .safety
        .get("cut_direction")
        .and_then(EvalVal::as_str)
        .unwrap_or("climb");
    let n_stages = cfg.stages.len();
    let mut seen: BTreeSet<(String, String, i64, i64, i64, usize)> = BTreeSet::new();
    let mut out = Vec::new();

    for step in &setup.steps {
        for op in &step.ops {
            let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
            let Some(tool) = prog.tools.get(tname) else {
                continue;
            };
            let op_xsig = contour_transform_sig(&op.transform);
            if op_xsig != target_xsig {
                continue;
            }
            let op_z_top = op_top_z(op);
            let op_z_bot = op_bottom_z(op, tool);
            let min_s = op
                .fields
                .get("_ms_min_stage")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value.round() as usize)
                .unwrap_or(0);
            let ms_mode = op.fields.get("_ms_stage_mode").and_then(EvalVal::as_str);
            let ms_stage_idx = op
                .fields
                .get("_ms_stage_index")
                .and_then(EvalVal::as_qty)
                .map(|q| q.value.round() as usize);

            match op.kind.as_str() {
                "profile_outside" | "profile_inside" => {
                    if op.kind == "profile_outside"
                        && op.fields.get("sides").and_then(EvalVal::as_str).unwrap_or("all") != "all"
                    {
                        continue;
                    }
                    let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) else {
                        continue;
                    };
                    if cname != target_contour {
                        continue;
                    }
                    let Some(cont) = prog.contours.get(cname) else {
                        continue;
                    };
                    let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                    let dedup_key = (
                        op.kind.clone(),
                        tname.to_string(),
                        (op_z_top * 100.0).round() as i64,
                        (op_z_bot * 100.0).round() as i64,
                        (leave_w * 1000.0).round() as i64,
                        min_s,
                    );
                    if !seen.insert(dedup_key) {
                        continue;
                    }
                    if ms_mode == Some("full") {
                        if let Some(si) = ms_stage_idx {
                            out.push(ContourMilledStagePlan {
                                contour_name: cname.to_string(),
                                transform_sig: op_xsig,
                                kind: MilledCoverageKind::WholeAtStage(si),
                            });
                            continue;
                        }
                    }
                    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                    let tr = tdia * 0.5;
                    let ins = op.kind == "profile_inside";
                    let raw_off = if ins { -(tr + leave_w) } else { tr + leave_w };
                    let eff_off = if contour_is_pre_offset(cont) { 0.0 } else { raw_off };
                    let rings = contour_paths(cont, eff_off, &op.transform, ins, cut_dir);
                    let prefer_whole = leave_w <= 1e-6;
                    let mut stage_paths: Vec<Vec<ContourPath2D>> = vec![Vec::new(); n_stages];
                    for ring in &rings {
                        let cplan = plan_contour_stages(
                            cfg,
                            ring,
                            tool,
                            op_z_top,
                            op_z_bot,
                            min_s,
                            prefer_whole,
                            face_plans,
                        );
                        for (si, sp) in cplan.stage_paths.into_iter().enumerate() {
                            for (p, _) in sp {
                                stage_paths[si].push(p);
                            }
                        }
                    }
                    out.push(ContourMilledStagePlan {
                        contour_name: cname.to_string(),
                        transform_sig: op_xsig,
                        kind: MilledCoverageKind::Paths {
                            offset: eff_off,
                            stage_paths,
                        },
                    });
                }
                "slot" => {
                    let bname = op
                        .fields
                        .get("contour")
                        .or_else(|| op.fields.get("boundary"))
                        .and_then(EvalVal::as_str);
                    if bname != Some(target_contour) {
                        continue;
                    }
                    let Some(cont) = prog.contours.get(target_contour) else {
                        continue;
                    };
                    let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                    let dedup_key = (
                        op.kind.clone(),
                        tname.to_string(),
                        (op_z_top * 100.0).round() as i64,
                        (op_z_bot * 100.0).round() as i64,
                        (leave_w * 1000.0).round() as i64,
                        min_s,
                    );
                    if !seen.insert(dedup_key) {
                        continue;
                    }
                    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                    let tr = tdia * 0.5;
                    let slot_inset = if contour_is_pre_offset(cont) { 0.0 } else { tr + leave_w };
                    let rings = extract_slot_op_paths(prog, op, tool, cut_dir);
                    let mut stage_paths: Vec<Vec<ContourPath2D>> = vec![Vec::new(); n_stages];
                    for ring in &rings {
                        let cplan = plan_contour_stages(
                            cfg,
                            ring,
                            tool,
                            op_z_top,
                            op_z_bot,
                            min_s,
                            true,
                            face_plans,
                        );
                        for (si, sp) in cplan.stage_paths.into_iter().enumerate() {
                            for (p, _) in sp {
                                stage_paths[si].push(p);
                            }
                        }
                    }
                    out.push(ContourMilledStagePlan {
                        contour_name: target_contour.to_string(),
                        transform_sig: op_xsig,
                        kind: MilledCoverageKind::Paths {
                            offset: -slot_inset,
                            stage_paths,
                        },
                    });
                }
                "pocket" | "rest_pocket" => {
                    let bname = op
                        .fields
                        .get("boundary")
                        .or_else(|| op.fields.get("contour"))
                        .and_then(EvalVal::as_str);
                    let matches_boundary = bname == Some(target_contour);
                    let matches_island = op.fields.get("islands").is_some_and(|v| match v {
                        EvalVal::Str(s) => s == target_contour,
                        EvalVal::List(items) => items
                            .iter()
                            .any(|it| it.as_str() == Some(target_contour)),
                        _ => false,
                    });
                    if !matches_boundary && !matches_island {
                        continue;
                    }
                    let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                    let dedup_key = (
                        format!("{}:{}", op.kind, if matches_boundary { "b" } else { "i" }),
                        tname.to_string(),
                        (op_z_top * 100.0).round() as i64,
                        (op_z_bot * 100.0).round() as i64,
                        (leave_w * 1000.0).round() as i64,
                        min_s,
                    );
                    if !seen.insert(dedup_key) {
                        continue;
                    }
                    let pplan = plan_pocket_stages(prog, op, cfg, tool, cut_dir, min_s, face_plans);
                    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                    let tr = tdia * 0.5;
                    match pplan.kind {
                        PocketSplitKind::Atomic(s_idx) => {
                            out.push(ContourMilledStagePlan {
                                contour_name: target_contour.to_string(),
                                transform_sig: op_xsig,
                                kind: MilledCoverageKind::WholeAtStage(s_idx),
                            });
                        }
                        PocketSplitKind::NarrowSlot { axis, stage_segs } if matches_boundary => {
                            out.push(ContourMilledStagePlan {
                                contour_name: target_contour.to_string(),
                                transform_sig: op_xsig,
                                kind: MilledCoverageKind::NarrowSlot { axis, stage_segs },
                            });
                        }
                        PocketSplitKind::General2D { stage_regions } => {
                            let cont = prog.contours.get(target_contour);
                            let pre_off = cont.is_some_and(contour_is_pre_offset);
                            let off = if pre_off {
                                0.0
                            } else if matches_boundary {
                                -(tr + leave_w)
                            } else {
                                tr + leave_w
                            };
                            let stage_paths: Vec<Vec<ContourPath2D>> = stage_regions
                                .into_iter()
                                .map(|reg| {
                                    let src = if matches_boundary {
                                        reg.wall_paths
                                    } else {
                                        reg.island_paths
                                    };
                                    src.into_iter().map(|(p, _)| p).collect()
                                })
                                .collect();
                            out.push(ContourMilledStagePlan {
                                contour_name: target_contour.to_string(),
                                transform_sig: op_xsig,
                                kind: MilledCoverageKind::Paths {
                                    offset: off,
                                    stage_paths,
                                },
                            });
                        }
                        _ => {}
                    }
                }
                _ => {}
            }
        }
    }
    out
}

fn extract_subpath(params: &[SegParam], s0: f64, s1: f64) -> Option<ContourPath2D> {
    if s1 - s0 <= 0.1 || params.is_empty() {
        return None;
    }
    let mut start_pt = None;
    let mut segs = Vec::new();
    for sp in params {
        let seg_end = sp.s_start + sp.length;
        if seg_end <= s0 + 1e-5 || sp.s_start >= s1 - 1e-5 {
            continue;
        }
        let lo = (s0 - sp.s_start).max(0.0);
        let hi = (s1 - sp.s_start).min(sp.length);
        if let Some((p0, seg)) = sp.sub_segment(lo, hi) {
            if start_pt.is_none() {
                start_pt = Some(p0);
            }
            segs.push(seg);
        }
    }
    start_pt.filter(|_| !segs.is_empty()).map(|start| ContourPath2D { start, segs })
}

fn point_face_ready(
    x: f64,
    y: f64,
    r: f64,
    stage_idx: usize,
    op_z_top: f64,
    face_plans: &[(f64, FaceMillStagePlan)],
) -> bool {
    for (face_to_z, plan) in face_plans {
        if !plan.stage_z_states.is_empty() {
            if plan.ready_stage_for_point_at_z(x, y, r, op_z_top) > stage_idx {
                return false;
            }
        } else if op_z_top <= *face_to_z + 0.05 && plan.ready_stage_for_point(x, y, r) > stage_idx {
            return false;
        }
    }
    true
}

fn required_face_stage(
    x: f64,
    y: f64,
    r: f64,
    op_z_top: f64,
    face_plans: &[(f64, FaceMillStagePlan)],
) -> usize {
    let mut req = 0usize;
    for (face_to_z, plan) in face_plans {
        if !plan.stage_z_states.is_empty() {
            req = req.max(plan.ready_stage_for_point_at_z(x, y, r, op_z_top));
        } else if op_z_top <= *face_to_z + 0.05 {
            req = req.max(plan.ready_stage_for_point(x, y, r));
        }
    }
    req
}

/// Returns the local finished top Z surface at `(x, y)` (within radius `r`) from active face plans,
/// or `None` if no multi-stage face plan covers `(x, y)`.
pub fn local_finished_top_z_at(
    x: f64,
    y: f64,
    r: f64,
    face_plans: &[(f64, FaceMillStagePlan)],
) -> Option<f64> {
    let mut z_out: Option<f64> = None;
    for (_, plan) in face_plans {
        if let Some(fz) = plan.finished_z_for_point(x, y, r) {
            z_out = Some(z_out.map_or(fz, |prev| prev.min(fz)));
        }
    }
    z_out
}

/// Returns the local finished top Z for a specific stage index `s_idx` across active face plans.
fn stage_finished_top_z(
    s_idx: usize,
    face_plans: &[(f64, FaceMillStagePlan)],
) -> Option<f64> {
    let mut z_out: Option<f64> = None;
    for (_, plan) in face_plans {
        if let Some(state) = plan.stage_z_states.get(s_idx) {
            z_out = Some(z_out.map_or(state.finished_z, |prev| prev.min(state.finished_z)));
        }
    }
    z_out
}

/// True if every point along `path` is completely clear of `stage`'s clamps (with tool/holder clearance),
/// has already been faced by `stage.index` if `face_plans` apply, AND has already been milled by
/// cumulative stages `0..=stage.index` of any `milled_plans` (used for `edge_break`).
#[allow(clippy::too_many_arguments)]
pub(crate) fn contour_path_clear_in_stage_with_milled(
    path: &ContourPath2D,
    stage: &WorkholdingStage,
    tool: &HashMap<String, EvalVal>,
    op_z_top: f64,
    op_z_bot: f64,
    base_clearance: f64,
    face_plans: &[(f64, FaceMillStagePlan)],
    eb_offset: f64,
    milled_plans: &[&ContourMilledStagePlan],
) -> bool {
    let (params, total_len, _) = parameterize_path(path);
    if total_len <= 1e-4 {
        return true;
    }
    let is_ccw = if !milled_plans.is_empty() {
        path_is_ccw(&params, total_len)
    } else {
        true
    };
    let step = 1.0f64;
    let n = ((total_len / step).ceil() as usize).max(8);
    for i in 0..=n {
        let s = total_len * (i as f64) / (n as f64);
        let ((x, y), (tx, ty)) = eval_path_pos_tangent_at(&params, total_len, s);
        if !point_clear_of_stage(x, y, stage, tool, op_z_bot, base_clearance)
            || !point_face_ready(x, y, 0.5, stage.index, op_z_top, face_plans)
        {
            return false;
        }
        if !milled_plans.is_empty() {
            let (nx, ny) = if is_ccw { (ty, -tx) } else { (-ty, tx) };
            if !point_milled_by_stage(x, y, nx, ny, eb_offset, stage.index, milled_plans) {
                return false;
            }
        }
    }
    true
}

/// True if every point along `path` is completely clear of `stage`'s clamps (with tool/holder clearance)
/// AND has already been faced by `stage.index` if `face_plans` apply.
pub(crate) fn contour_path_clear_in_stage(
    path: &ContourPath2D,
    stage: &WorkholdingStage,
    tool: &HashMap<String, EvalVal>,
    op_z_top: f64,
    op_z_bot: f64,
    base_clearance: f64,
    face_plans: &[(f64, FaceMillStagePlan)],
) -> bool {
    contour_path_clear_in_stage_with_milled(
        path,
        stage,
        tool,
        op_z_top,
        op_z_bot,
        base_clearance,
        face_plans,
        0.0,
        &[],
    )
}

#[derive(Debug, Clone)]
pub(crate) struct ContourStagePlan {
    /// For each stage `0..N`, `(sub_path, is_closed_full_loop)` pairs to cut in that stage.
    pub(crate) stage_paths: Vec<Vec<(ContourPath2D, bool)>>,
    /// Any `(x, y)` sample along the contour blocked in EVERY stage (must be empty!).
    pub(crate) uncovered_samples: Vec<(f64, f64)>,
}

/// Splits a contour path across `cfg.stages` (starting from `min_stage`), preserving exact
/// arcs & lines and adding `cfg.blend_overlap_mm` overlap where split segments rejoin.
/// If `prefer_atomic_whole` is true and any stage `s >= min_stage` clears the ENTIRE contour,
/// assigns the entire unbroken closed loop to that stage.
#[allow(clippy::too_many_arguments)]
pub(crate) fn plan_contour_stages(
    cfg: &StageConfig,
    path: &ContourPath2D,
    tool: &HashMap<String, EvalVal>,
    op_z_top: f64,
    op_z_bot: f64,
    min_stage: usize,
    prefer_atomic_whole: bool,
    face_plans: &[(f64, FaceMillStagePlan)],
) -> ContourStagePlan {
    plan_contour_stages_with_milled(
        cfg,
        path,
        tool,
        op_z_top,
        op_z_bot,
        min_stage,
        prefer_atomic_whole,
        face_plans,
        0.0,
        &[],
    )
}

/// Splits a contour path across `cfg.stages` while also intersecting each stage `k` against
/// cumulative Stage `0..=k` milled coverage (`milled_plans`) when non-empty (e.g. `edge_break`).
#[allow(clippy::too_many_arguments)]
pub(crate) fn plan_contour_stages_with_milled(
    cfg: &StageConfig,
    path: &ContourPath2D,
    tool: &HashMap<String, EvalVal>,
    op_z_top: f64,
    op_z_bot: f64,
    min_stage: usize,
    prefer_atomic_whole: bool,
    face_plans: &[(f64, FaceMillStagePlan)],
    eb_offset: f64,
    milled_plans: &[&ContourMilledStagePlan],
) -> ContourStagePlan {
    let n_stages = cfg.stages.len();
    let mut stage_paths: Vec<Vec<(ContourPath2D, bool)>> = vec![Vec::new(); n_stages];
    let (params, total_len, is_closed) = parameterize_path(path);
    if total_len <= 1e-4 || min_stage >= n_stages {
        return ContourStagePlan {
            stage_paths,
            uncovered_samples: Vec::new(),
        };
    }

    // Check if an atomic whole-contour assignment is possible (ideal for finish passes & holes!)
    if prefer_atomic_whole {
        for s_idx in min_stage..n_stages {
            if contour_path_clear_in_stage_with_milled(
                path,
                &cfg.stages[s_idx],
                tool,
                op_z_top,
                op_z_bot,
                cfg.clamp_clearance_mm,
                face_plans,
                eb_offset,
                milled_plans,
            ) {
                stage_paths[s_idx].push((path.clone(), is_closed));
                return ContourStagePlan {
                    stage_paths,
                    uncovered_samples: Vec::new(),
                };
            }
        }
    }

    // Fine arc-length sampling (~0.5mm) for exact clear-mask & coverage tracking
    let n_bins = ((total_len / 0.5).ceil() as usize).clamp(32, 4000);
    let ds = total_len / (n_bins as f64);
    let mut covered = vec![false; n_bins];
    let is_ccw = if !milled_plans.is_empty() {
        path_is_ccw(&params, total_len)
    } else {
        true
    };

    // Precompute per-stage bin clearance (clamp clearance + top-face readiness + milled wall readiness)
    let mut stage_clear: Vec<Vec<bool>> = vec![vec![false; n_bins]; n_stages];
    for s_idx in min_stage..n_stages {
        let stage = &cfg.stages[s_idx];
        for i in 0..n_bins {
            let s_a = (i as f64) * ds;
            let s_m = (i as f64 + 0.5) * ds;
            let s_b = ((i + 1) as f64) * ds;
            let ((xa, ya), (txa, tya)) = eval_path_pos_tangent_at(&params, total_len, s_a);
            let ((xm, ym), (txm, tym)) = eval_path_pos_tangent_at(&params, total_len, s_m);
            let ((xb, yb), (txb, tyb)) = eval_path_pos_tangent_at(&params, total_len, s_b);
            let milled_ok = if milled_plans.is_empty() {
                true
            } else {
                let norm = |tx: f64, ty: f64| if is_ccw { (ty, -tx) } else { (-ty, tx) };
                let (nxa, nya) = norm(txa, tya);
                let (nxm, nym) = norm(txm, tym);
                let (nxb, nyb) = norm(txb, tyb);
                point_milled_by_stage(xa, ya, nxa, nya, eb_offset, s_idx, milled_plans)
                    && point_milled_by_stage(xm, ym, nxm, nym, eb_offset, s_idx, milled_plans)
                    && point_milled_by_stage(xb, yb, nxb, nyb, eb_offset, s_idx, milled_plans)
            };
            stage_clear[s_idx][i] =
                point_clear_of_stage(xa, ya, stage, tool, op_z_bot, cfg.clamp_clearance_mm)
                    && point_clear_of_stage(xm, ym, stage, tool, op_z_bot, cfg.clamp_clearance_mm)
                    && point_clear_of_stage(xb, yb, stage, tool, op_z_bot, cfg.clamp_clearance_mm)
                    && point_face_ready(xm, ym, 0.5, s_idx, op_z_top, face_plans)
                    && milled_ok;
        }
    }

    let min_frag_bins = ((4.0 / ds).ceil() as usize).max(1);

    for s_idx in min_stage..n_stages {
        if covered.iter().all(|&c| c) {
            break;
        }
        let clear_bin = &stage_clear[s_idx];

        // If ALL bins are clear and none were covered yet, emit the unbroken loop!
        if clear_bin.iter().all(|&b| b) && covered.iter().all(|&c| !c) {
            covered.fill(true);
            stage_paths[s_idx].push((path.clone(), is_closed));
            break;
        }

        // Pick bins to cut in this stage: every uncovered clear bin
        let mut cut_bin = vec![false; n_bins];
        for i in 0..n_bins {
            if !covered[i] && clear_bin[i] {
                cut_bin[i] = true;
            }
        }

        // Suppress tiny isolated fragments (< 4mm) in earlier stages whenever a later stage
        // covers every bin of that tiny fragment cleanly (prevents micro-sliver corner plunges!)
        if s_idx + 1 < n_stages {
            let mut i = 0usize;
            while i < n_bins {
                if !cut_bin[i] {
                    i += 1;
                    continue;
                }
                let start = i;
                while i < n_bins && cut_bin[i] {
                    i += 1;
                }
                let end = i;
                // Don't suppress if this run wraps across seam 0/n_bins on a closed loop
                let wraps = is_closed && ((start == 0 && cut_bin[n_bins - 1]) || (end == n_bins && cut_bin[0]));
                if !wraps && (end - start) < min_frag_bins {
                    let all_covered_later = (start..end).all(|k| {
                        ((s_idx + 1)..n_stages).any(|ns| stage_clear[ns][k])
                    });
                    if all_covered_later {
                        for k in start..end {
                            cut_bin[k] = false;
                        }
                    }
                }
            }
        }

        if !cut_bin.iter().any(|&b| b) {
            continue;
        }

        // Expand blend overlap along clear bins adjacent to newly cut bins
        let ov_bins = ((cfg.blend_overlap_mm / ds).ceil() as usize).min(n_bins / 4);
        if ov_bins > 0 && s_idx > min_stage {
            let orig_cut = cut_bin.clone();
            for i in 0..n_bins {
                if !orig_cut[i] {
                    continue;
                }
                // Check if i is at a left boundary of a newly cut run
                let prev_i = if i == 0 {
                    if is_closed { Some(n_bins - 1) } else { None }
                } else {
                    Some(i - 1)
                };
                if prev_i.is_some_and(|p| !orig_cut[p]) {
                    for step in 1..=ov_bins {
                        let idx = if i >= step {
                            Some(i - step)
                        } else if is_closed {
                            Some(n_bins + i - step)
                        } else {
                            None
                        };
                        if let Some(k) = idx {
                            if clear_bin[k] {
                                cut_bin[k] = true;
                            } else {
                                break;
                            }
                        }
                    }
                }
                // Check if i is at a right boundary of a newly cut run
                let next_i = if i + 1 == n_bins {
                    if is_closed { Some(0) } else { None }
                } else {
                    Some(i + 1)
                };
                if next_i.is_some_and(|nx| !orig_cut[nx]) {
                    for step in 1..=ov_bins {
                        let idx = if i + step < n_bins {
                            Some(i + step)
                        } else if is_closed {
                            Some((i + step) % n_bins)
                        } else {
                            None
                        };
                        if let Some(k) = idx {
                            if clear_bin[k] {
                                cut_bin[k] = true;
                            } else {
                                break;
                            }
                        }
                    }
                }
            }
        }

        // Mark newly covered bins
        for i in 0..n_bins {
            if cut_bin[i] {
                covered[i] = true;
            }
        }

        // Convert contiguous `cut_bin` runs into exact `ContourPath2D` sub-paths
        // If closed and both bin 0 and bin n_bins-1 are cut, wrap the seam cleanly!
        let mut runs: Vec<(usize, usize)> = Vec::new();
        let mut cur_start: Option<usize> = None;
        for i in 0..n_bins {
            if cut_bin[i] {
                if cur_start.is_none() {
                    cur_start = Some(i);
                }
            } else if let Some(st) = cur_start.take() {
                runs.push((st, i));
            }
        }
        if let Some(st) = cur_start {
            runs.push((st, n_bins));
        }

        // Merge wrap-around run for closed loops
        if is_closed && runs.len() >= 2 && runs[0].0 == 0 && runs.last().unwrap().1 == n_bins {
            let last_run = runs.pop().unwrap();
            let first_run = runs.remove(0);
            let p_tail = extract_subpath(&params, (last_run.0 as f64) * ds, total_len);
            let p_head = extract_subpath(&params, 0.0, (first_run.1 as f64) * ds);
            if let (Some(mut tail), Some(head)) = (p_tail, p_head) {
                tail.segs.extend(head.segs);
                stage_paths[s_idx].push((tail, false));
            } else if let Some(p) = extract_subpath(&params, (last_run.0 as f64) * ds, total_len) {
                stage_paths[s_idx].push((p, false));
            } else if let Some(p) = extract_subpath(&params, 0.0, (first_run.1 as f64) * ds) {
                stage_paths[s_idx].push((p, false));
            }
        }

        for (b0, b1) in runs {
            let s0 = (b0 as f64) * ds;
            let s1 = (b1 as f64) * ds;
            if let Some(sub) = extract_subpath(&params, s0, s1) {
                let full_loop = is_closed && b0 == 0 && b1 == n_bins;
                stage_paths[s_idx].push((sub, full_loop));
            }
        }
    }

    let mut uncovered_samples = Vec::new();
    for i in 0..n_bins {
        if !covered[i] {
            let s = (i as f64 + 0.5) * ds;
            uncovered_samples.push(eval_path_at(&params, total_len, s));
        }
    }

    ContourStagePlan {
        stage_paths,
        uncovered_samples,
    }
}

/// Checks if a pocket/slot boundary polygon (plus all interior points and actual inset cutter centers)
/// is completely clear in `stage`.
pub fn pocket_clear_in_stage(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    stage: &WorkholdingStage,
    tool: &HashMap<String, EvalVal>,
    base_clearance: f64,
) -> bool {
    let bname = op
        .fields
        .get("boundary")
        .or_else(|| op.fields.get("contour"))
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    let Some(cont) = prog.contours.get(bname) else {
        return true;
    };
    let Some(poly) = contour_to_polygon(cont) else {
        return true;
    };
    let pts: Vec<(f64, f64)> = poly
        .into_iter()
        .map(|(x, y)| op.transform.apply_xy(x, y))
        .collect();
    let op_z_bot = op_bottom_z(op, tool);
    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
    let tr = tdia * 0.5;
    let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
    let eff_inset = if contour_is_pre_offset(cont) {
        0.0
    } else {
        tr + leave_w
    };

    // Exact check along the inset cutter-center wall perimeter against full effective_radial_margin
    // (handles diagonal clamp corners where `margin - tr` at the wall is slightly less conservative
    // than checking the actual cutter center against `margin`).
    let inset_rings = contour_paths(cont, -eff_inset, &op.transform, true, "climb");
    for ring in &inset_rings {
        let (params, total_len, _) = parameterize_path(ring);
        if total_len > 1e-4 {
            let n = ((total_len / 1.5).ceil() as usize).max(8);
            for i in 0..=n {
                let s = total_len * (i as f64) / (n as f64);
                let (cx, cy) = eval_path_at(&params, total_len, s);
                if !point_clear_of_stage(cx, cy, stage, tool, op_z_bot, base_clearance) {
                    return false;
                }
            }
        }
    }

    for c in &stage.clamps {
        if let Some(margin) = effective_radial_margin(tool, op_z_bot, c.z_top, base_clearance) {
            let wall_margin = (margin - tr).max(base_clearance);
            for &(px, py) in &pts {
                if c.blocks_xy(px, py, wall_margin) {
                    return false;
                }
            }
            // Also check edges of the pocket polygon (for long slots like 274mm!)
            for i in 0..pts.len() {
                let a = pts[i];
                let b = pts[(i + 1) % pts.len()];
                let seg_len = (b.0 - a.0).hypot(b.1 - a.1);
                let steps = ((seg_len / 3.0).ceil() as usize).max(1);
                for s in 1..steps {
                    let t = (s as f64) / (steps as f64);
                    let px = a.0 + (b.0 - a.0) * t;
                    let py = a.1 + (b.1 - a.1) * t;
                    if c.blocks_xy(px, py, wall_margin) {
                        return false;
                    }
                }
            }
            // Also check if the clamp center or any clamp corner lies inside the pocket!
            let ccx = 0.5 * (c.x_min + c.x_max);
            let ccy = 0.5 * (c.y_min + c.y_max);
            let probe_pts = [
                (ccx, ccy),
                (c.x_min, c.y_min),
                (c.x_max, c.y_min),
                (c.x_max, c.y_max),
                (c.x_min, c.y_max),
            ];
            for (qx, qy) in probe_pts {
                if point_in_polygon(qx, qy, &pts) {
                    return false;
                }
            }
        }
        if let Some(([sx0, sx1], [sy0, sy1], sz_top)) = c.stud_keepout_box() {
            if let Some(sm) = effective_radial_margin(tool, op_z_bot, sz_top, base_clearance) {
                let stud_wall_margin = (sm - tr).max(base_clearance);
                for &(px, py) in &pts {
                    if c.stud_blocks_xy(px, py, stud_wall_margin) {
                        return false;
                    }
                }
                for i in 0..pts.len() {
                    let a = pts[i];
                    let b = pts[(i + 1) % pts.len()];
                    let seg_len = (b.0 - a.0).hypot(b.1 - a.1);
                    let steps = ((seg_len / 3.0).ceil() as usize).max(1);
                    for s in 1..steps {
                        let t = (s as f64) / (steps as f64);
                        let px = a.0 + (b.0 - a.0) * t;
                        let py = a.1 + (b.1 - a.1) * t;
                        if c.stud_blocks_xy(px, py, stud_wall_margin) {
                            return false;
                        }
                    }
                }
                let stud_probe_pts = [
                    (0.5 * (sx0 + sx1), 0.5 * (sy0 + sy1)),
                    (sx0, sy0),
                    (sx1, sy0),
                    (sx1, sy1),
                    (sx0, sy1),
                ];
                for (qx, qy) in stud_probe_pts {
                    if point_in_polygon(qx, qy, &pts) {
                        return false;
                    }
                }
            }
        }
    }
    true
}

// =============================================================================
// 3B. MULTI-STAGE POCKET & SLOT DECOMPOSITION
// =============================================================================

#[derive(Debug, Clone)]
pub(crate) struct NarrowSlotAxis {
    pub cx: f64,
    pub cy: f64,
    pub ux: f64,
    pub uy: f64,
    pub half_c: f64,
    pub r_peel: f64,
}

#[derive(Debug, Clone)]
pub(crate) struct NarrowSlotStageSeg {
    pub s_start: f64,
    pub s_end: f64,
    pub has_neg_cap: bool,
    pub has_pos_cap: bool,
    pub entry_s: f64,
    pub entry_in_cleared: bool,
}

#[derive(Debug, Clone)]
pub(crate) struct GeneralPocketStageRegion {
    pub raster_segs: Vec<((f64, f64), (f64, f64), bool)>,
    pub wall_paths: Vec<(ContourPath2D, bool)>,
    pub island_paths: Vec<(ContourPath2D, bool)>,
    pub entry_spot: Option<((f64, f64), f64, bool)>,
}

#[derive(Debug, Clone)]
pub(crate) enum PocketSplitKind {
    Atomic(usize),
    NarrowSlot {
        axis: NarrowSlotAxis,
        stage_segs: Vec<Vec<NarrowSlotStageSeg>>,
    },
    General2D {
        stage_regions: Vec<GeneralPocketStageRegion>,
    },
}

#[derive(Debug, Clone)]
pub(crate) struct PocketStagePlan {
    pub kind: PocketSplitKind,
    pub uncovered_samples: Vec<(f64, f64)>,
}

fn eval_tuple_xy(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    match v {
        Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
            Some((eval_mm(t.first())?, eval_mm(t.get(1))?))
        }
        _ => None,
    }
}

fn detect_narrow_slot_axis(
    cont: &EvaluatedContour,
    tf: &Transform2D,
    tdia: f64,
    eff_inset: f64,
) -> Option<NarrowSlotAxis> {
    let det = tf.a * tf.d - tf.b * tf.c;
    if (det.abs() - 1.0).abs() >= 0.02 {
        return None;
    }
    cont.items.iter().rev().find_map(|it| match it.kind.as_str() {
        "rect" => {
            let (cx, cy) = eval_tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
            let (w, h) = eval_tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
            let (hx, hy) = (w * 0.5, h * 0.5);
            let short_h = hx.min(hy);
            let long_h = hx.max(hy);
            let cr = eval_mm(it.fields.get("corner_rad")).unwrap_or(0.0).clamp(0.0, short_h);
            let r_peel = short_h - eff_inset;
            let half_c = (long_h - short_h).max(0.0);
            if cr >= short_h * 0.85
                && short_h * 2.0 <= tdia * 3.0
                && long_h >= short_h * 2.0
                && r_peel >= -1e-3
                && half_c > 0.5
            {
                let (ux, uy) = if hy >= hx { (0.0, 1.0) } else { (1.0, 0.0) };
                Some(NarrowSlotAxis {
                    cx,
                    cy,
                    ux,
                    uy,
                    half_c,
                    r_peel: r_peel.max(0.0),
                })
            } else {
                None
            }
        }
        "polygon" => {
            let p1 = eval_tuple_xy(it.fields.get("from"))?;
            let p2 = eval_tuple_xy(it.fields.get("to"))?;
            let width = eval_mm(it.fields.get("width"))?;
            let rad = width * 0.5;
            let dx = p2.0 - p1.0;
            let dy = p2.1 - p1.1;
            let len = dx.hypot(dy);
            let r_peel = rad - eff_inset;
            if width <= tdia * 3.0 && len >= width && r_peel >= -1e-3 && len > 1.0 {
                Some(NarrowSlotAxis {
                    cx: (p1.0 + p2.0) * 0.5,
                    cy: (p1.1 + p2.1) * 0.5,
                    ux: dx / len,
                    uy: dy / len,
                    half_c: len * 0.5,
                    r_peel: r_peel.max(0.0),
                })
            } else {
                None
            }
        }
        _ => None,
    })
}

/// Extract exact 2D toolpath ring(s) for a `slot` op (matching `compiler_mill3.rs`).
pub(crate) fn extract_slot_op_paths(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    cut_dir: &str,
) -> Vec<ContourPath2D> {
    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
    let tr = tdia * 0.5;
    let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
    if let Some(EvalVal::LinePath { start, end }) = op.fields.get("path") {
        let p1 = op.transform.apply_xy(start.0, start.1);
        let p2 = op.transform.apply_xy(end.0, end.1);
        let (a, b) = if op.transform.is_reflected() {
            (p2, p1)
        } else {
            (p1, p2)
        };
        return vec![ContourPath2D {
            start: a,
            segs: vec![PathSeg2D::Line { to: b }],
        }];
    }
    let cname = op
        .fields
        .get("contour")
        .or_else(|| op.fields.get("path"))
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str);
    let Some(c) = cname.and_then(|n| prog.contours.get(n)) else {
        return Vec::new();
    };
    let slot_inset = if contour_is_pre_offset(c) {
        0.0
    } else {
        tr + leave_w
    };
    let slot_geom = c.items.iter().find_map(|it| {
        if it.kind == "polygon" {
            let p1 = eval_tuple_xy(it.fields.get("from"))?;
            let p2 = eval_tuple_xy(it.fields.get("to"))?;
            let width = eval_mm(it.fields.get("width"))?;
            Some((p1, p2, width * 0.5))
        } else {
            None
        }
    });
    if let Some((p1, p2, r_half)) = slot_geom {
        if slot_inset <= r_half + 1e-6 {
            if (r_half - slot_inset).abs() < 1e-3 {
                let a = op.transform.apply_xy(p1.0, p1.1);
                let b = op.transform.apply_xy(p2.0, p2.1);
                let (a, b) = if op.transform.is_reflected() {
                    (b, a)
                } else {
                    (a, b)
                };
                return vec![ContourPath2D {
                    start: a,
                    segs: vec![PathSeg2D::Line { to: b }],
                }];
            }
            return contour_paths(c, -slot_inset, &op.transform, true, cut_dir);
        }
        return Vec::new();
    }
    contour_paths(c, -slot_inset, &op.transform, true, cut_dir)
}

fn pocket_step_over_mm(op: &ExpandedOp, tdia: f64) -> f64 {
    match op.fields.get("step_over").and_then(EvalVal::as_qty) {
        Some(q) if q.dimension == Dimension::Length => q.value.clamp(0.1, tdia * 0.9),
        Some(q) => (tdia * q.value.clamp(10.0, 90.0) / 100.0).max(0.1),
        None => (tdia * 0.5).max(0.1),
    }
}

/// Plans multi-stage execution for a `pocket` or `rest_pocket` across `cfg.stages` (starting at `min_stage`).
///
/// 1. Fast path: if any single eligible stage clears the entire pocket (and its top face is ready),
///    returns `PocketSplitKind::Atomic(s_idx)` so single-stage pockets run completely unchanged.
/// 2. Narrow straight slot path: decomposes along centerline `s ∈ [-half_c, +half_c]` checking the
///    full peel disk of radius `r_peel` against active clamps (including stepped holder + clearance)
///    with `blend_overlap_mm` across adjacent stages.
/// 3. General 2D pocket path: decomposes arbitrary 2D boundaries (with or without islands) into
///    per-stage clamp-clear raster segments + clipped wall/island loops with `blend_overlap_mm`
///    and verifies 100% interior & perimeter coverage.
#[allow(clippy::too_many_arguments)]
pub(crate) fn plan_pocket_stages(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    cfg: &StageConfig,
    tool: &HashMap<String, EvalVal>,
    cut_dir: &str,
    min_stage: usize,
    face_plans: &[(f64, FaceMillStagePlan)],
) -> PocketStagePlan {
    let n_stages = cfg.stages.len();
    if n_stages == 0 || min_stage >= n_stages {
        return PocketStagePlan {
            kind: PocketSplitKind::Atomic(0),
            uncovered_samples: Vec::new(),
        };
    }

    let bname = op
        .fields
        .get("boundary")
        .or_else(|| op.fields.get("contour"))
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    let Some(cont) = prog.contours.get(bname) else {
        return PocketStagePlan {
            kind: PocketSplitKind::Atomic(min_stage.min(n_stages - 1)),
            uncovered_samples: Vec::new(),
        };
    };

    let op_z_top = op_top_z(op);
    let op_z_bot = op_bottom_z(op, tool);
    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
    let tr = tdia * 0.5;
    let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
    let eff_inset = if contour_is_pre_offset(cont) {
        0.0
    } else {
        tr + leave_w
    };
    let step_over_mm = pocket_step_over_mm(op, tdia);

    let mut island_contours: Vec<&EvaluatedContour> = Vec::new();
    if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
        for iv in isl_list {
            if let Some(iname) = iv.as_str() {
                if let Some(ic) = prog.contours.get(iname) {
                    island_contours.push(ic);
                }
            }
        }
    }

    // 1. Fast path: atomic single-stage assignment whenever one stage clears the ENTIRE pocket
    //    AND its top face is already ready in that stage.
    let mut face_req_all = 0usize;
    if let Some(poly) = contour_to_polygon(cont) {
        for i in 0..poly.len() {
            let a = op.transform.apply_xy(poly[i].0, poly[i].1);
            let b = op.transform.apply_xy(poly[(i + 1) % poly.len()].0, poly[(i + 1) % poly.len()].1);
            face_req_all = face_req_all.max(required_face_stage(a.0, a.1, 0.5, op_z_top, face_plans));
            let seg_len = (b.0 - a.0).hypot(b.1 - a.1);
            if seg_len > 4.0 {
                let steps = ((seg_len / 4.0).ceil() as usize).min(100);
                for k in 1..steps {
                    let t = (k as f64) / (steps as f64);
                    let mx = a.0 + (b.0 - a.0) * t;
                    let my = a.1 + (b.1 - a.1) * t;
                    face_req_all =
                        face_req_all.max(required_face_stage(mx, my, 0.5, op_z_top, face_plans));
                }
            }
        }
    }
    let atomic_start = min_stage.max(face_req_all);
    for s_idx in atomic_start..n_stages {
        if pocket_clear_in_stage(prog, op, &cfg.stages[s_idx], tool, cfg.clamp_clearance_mm) {
            return PocketStagePlan {
                kind: PocketSplitKind::Atomic(s_idx),
                uncovered_samples: Vec::new(),
            };
        }
    }

    // 2. Narrow straight slot decomposition (exact 1D centerline bins checking full peel disk!)
    if op.kind != "rest_pocket" && island_contours.is_empty() {
        if let Some(axis) = detect_narrow_slot_axis(cont, &op.transform, tdia, eff_inset) {
            let vx = -axis.uy;
            let vy = axis.ux;
            let to_world = |s: f64, t: f64| -> (f64, f64) {
                op.transform
                    .apply_xy(axis.cx + s * axis.ux + t * vx, axis.cy + s * axis.uy + t * vy)
            };
            let span_len = 2.0 * axis.half_c;
            let n_bins = ((span_len / 0.5).ceil() as usize).clamp(32, 4000);
            let ds = span_len / (n_bins as f64);
            let mut stage_clear: Vec<Vec<bool>> = vec![vec![false; n_bins]; n_stages];

            let disk_clear_in_stage = |s_val: f64, s_idx: usize, stage: &WorkholdingStage| -> bool {
                let c_pt = to_world(s_val, 0.0);
                if !point_clear_of_stage(c_pt.0, c_pt.1, stage, tool, op_z_bot, cfg.clamp_clearance_mm)
                    || !point_face_ready(c_pt.0, c_pt.1, 0.5, s_idx, op_z_top, face_plans)
                {
                    return false;
                }
                if axis.r_peel > 1e-4 {
                    const DIAG: f64 = std::f64::consts::FRAC_1_SQRT_2;
                    let r = axis.r_peel;
                    let offsets = [
                        (r, 0.0),
                        (-r, 0.0),
                        (0.0, r),
                        (0.0, -r),
                        (r * DIAG, r * DIAG),
                        (r * DIAG, -r * DIAG),
                        (-r * DIAG, r * DIAG),
                        (-r * DIAG, -r * DIAG),
                    ];
                    for (ds_o, dt_o) in offsets {
                        let p = to_world(s_val + ds_o, dt_o);
                        if !point_clear_of_stage(p.0, p.1, stage, tool, op_z_bot, cfg.clamp_clearance_mm)
                            || !point_face_ready(p.0, p.1, 0.5, s_idx, op_z_top, face_plans)
                        {
                            return false;
                        }
                    }
                }
                true
            };

            for s_idx in min_stage..n_stages {
                let stage = &cfg.stages[s_idx];
                for i in 0..n_bins {
                    let s_a = -axis.half_c + (i as f64) * ds;
                    let s_m = s_a + 0.5 * ds;
                    let s_b = s_a + ds;
                    stage_clear[s_idx][i] = disk_clear_in_stage(s_a, s_idx, stage)
                        && disk_clear_in_stage(s_m, s_idx, stage)
                        && disk_clear_in_stage(s_b, s_idx, stage);
                }
            }

            let min_frag_bins = ((4.0 / ds).ceil() as usize).max(1);
            let ov_bins = ((cfg.blend_overlap_mm / ds).ceil() as usize).min(n_bins / 2);
            let mut covered = vec![false; n_bins];
            let mut stage_segs: Vec<Vec<NarrowSlotStageSeg>> = vec![Vec::new(); n_stages];

            for s_idx in min_stage..n_stages {
                if covered.iter().all(|&c| c) {
                    break;
                }
                let clear_bin = &stage_clear[s_idx];
                let mut cut_bin = vec![false; n_bins];
                for i in 0..n_bins {
                    if !covered[i] && clear_bin[i] {
                        cut_bin[i] = true;
                    }
                }

                // Suppress tiny isolated fragments (< 4mm) when a later stage covers them cleanly
                if s_idx + 1 < n_stages {
                    let mut i = 0usize;
                    while i < n_bins {
                        if !cut_bin[i] {
                            i += 1;
                            continue;
                        }
                        let start = i;
                        while i < n_bins && cut_bin[i] {
                            i += 1;
                        }
                        let end = i;
                        if (end - start) < min_frag_bins {
                            let all_later = (start..end)
                                .all(|k| ((s_idx + 1)..n_stages).any(|ns| stage_clear[ns][k]));
                            if all_later {
                                for k in start..end {
                                    cut_bin[k] = false;
                                }
                            }
                        }
                    }
                }

                if !cut_bin.iter().any(|&b| b) {
                    continue;
                }

                // Expand blend_overlap into adjacent already-covered bins that are clear in this stage
                if ov_bins > 0 {
                    let orig_cut = cut_bin.clone();
                    for i in 0..n_bins {
                        if !orig_cut[i] {
                            continue;
                        }
                        if i > 0 && !orig_cut[i - 1] && covered[i - 1] {
                            for step in 1..=ov_bins {
                                if i >= step {
                                    let k = i - step;
                                    if clear_bin[k] {
                                        cut_bin[k] = true;
                                    } else {
                                        break;
                                    }
                                }
                            }
                        }
                        if i + 1 < n_bins && !orig_cut[i + 1] && covered[i + 1] {
                            for step in 1..=ov_bins {
                                let k = i + step;
                                if k < n_bins && clear_bin[k] {
                                    cut_bin[k] = true;
                                } else {
                                    break;
                                }
                            }
                        }
                    }
                }

                // Extract contiguous runs before updating `covered` so we know which ends are already cleared
                let mut cur_start: Option<usize> = None;
                for i in 0..=n_bins {
                    let on = i < n_bins && cut_bin[i];
                    if on {
                        if cur_start.is_none() {
                            cur_start = Some(i);
                        }
                    } else if let Some(b0) = cur_start.take() {
                        let b1 = i;
                        let s_start = -axis.half_c + (b0 as f64) * ds;
                        let s_end = -axis.half_c + (b1 as f64) * ds;
                        let left_cleared = covered[b0];
                        let right_cleared = b1 > 0 && covered[b1 - 1];
                        let (entry_s, entry_in_cleared) = if left_cleared {
                            (s_start, true)
                        } else if right_cleared {
                            (s_end, true)
                        } else {
                            (0.5 * (s_start + s_end), false)
                        };
                        stage_segs[s_idx].push(NarrowSlotStageSeg {
                            s_start,
                            s_end,
                            has_neg_cap: b0 == 0,
                            has_pos_cap: b1 == n_bins,
                            entry_s,
                            entry_in_cleared,
                        });
                    }
                }

                for i in 0..n_bins {
                    if cut_bin[i] {
                        covered[i] = true;
                    }
                }
            }

            let mut uncovered_samples = Vec::new();
            for i in 0..n_bins {
                if !covered[i] {
                    let s_m = -axis.half_c + (i as f64 + 0.5) * ds;
                    uncovered_samples.push(to_world(s_m, 0.0));
                }
            }

            return PocketStagePlan {
                kind: PocketSplitKind::NarrowSlot { axis, stage_segs },
                uncovered_samples,
            };
        }
    }

    // 3. General 2D pocket decomposition (arbitrary boundaries, with or without islands, or rest_pocket)
    let mut stage_regions: Vec<GeneralPocketStageRegion> = (0..n_stages)
        .map(|_| GeneralPocketStageRegion {
            raster_segs: Vec::new(),
            wall_paths: Vec::new(),
            island_paths: Vec::new(),
            entry_spot: None,
        })
        .collect();
    let mut uncovered_samples: Vec<(f64, f64)> = Vec::new();

    // 3a. Clip outer wall & island perimeter loops across stages via `plan_contour_stages`
    let wall_rings = contour_paths(cont, -eff_inset, &op.transform, true, cut_dir);
    for ring in &wall_rings {
        let cplan = plan_contour_stages(
            cfg,
            ring,
            tool,
            op_z_top,
            op_z_bot,
            min_stage,
            false,
            face_plans,
        );
        uncovered_samples.extend(cplan.uncovered_samples);
        for (s_idx, sp) in cplan.stage_paths.into_iter().enumerate() {
            stage_regions[s_idx].wall_paths.extend(sp);
        }
    }

    let island_insets: Vec<(&EvaluatedContour, f64)> = island_contours
        .iter()
        .map(|ic| {
            let exp = if contour_is_pre_offset(ic) {
                0.0
            } else {
                tr + leave_w
            };
            (*ic, exp)
        })
        .collect();

    for &(ic, exp) in &island_insets {
        let irings = contour_paths(ic, exp, &op.transform, false, cut_dir);
        for ring in &irings {
            let cplan = plan_contour_stages(
                cfg,
                ring,
                tool,
                op_z_top,
                op_z_bot,
                min_stage,
                false,
                face_plans,
            );
            uncovered_samples.extend(cplan.uncovered_samples);
            for (s_idx, sp) in cplan.stage_paths.into_iter().enumerate() {
                stage_regions[s_idx].island_paths.extend(sp);
            }
        }
    }

    if op.kind == "rest_pocket" {
        return PocketStagePlan {
            kind: PocketSplitKind::General2D { stage_regions },
            uncovered_samples,
        };
    }

    // 3b. Interior 2D feasible cutter-center grid & per-stage raster decomposition
    let Some(poly) = contour_to_polygon(cont) else {
        return PocketStagePlan {
            kind: PocketSplitKind::General2D { stage_regions },
            uncovered_samples,
        };
    };
    let wpts: Vec<(f64, f64)> = poly
        .into_iter()
        .map(|(x, y)| op.transform.apply_xy(x, y))
        .collect();
    let Some((bx0, bx1, by0, by1)) = polygon_bounds(&wpts) else {
        return PocketStagePlan {
            kind: PocketSplitKind::General2D { stage_regions },
            uncovered_samples,
        };
    };

    let span_x = (bx1 - bx0).max(1.0);
    let span_y = (by1 - by0).max(1.0);
    let cell = (tdia * 0.25).clamp(0.5, 2.0);
    let nx = ((span_x / cell).ceil() as usize).clamp(4, 160);
    let ny = ((span_y / cell).ceil() as usize).clamp(4, 160);
    let dx = span_x / (nx as f64);
    let dy = span_y / (ny as f64);

    let point_wall_room = |x: f64, y: f64| -> Option<f64> {
        let sd_out = signed_dist_contour((x, y), cont, &op.transform)?;
        let mut room = sd_out - eff_inset;
        if room < -1e-3 {
            return None;
        }
        for &(ic, exp) in &island_insets {
            if let Some(sd_isl) = signed_dist_contour((x, y), ic, &op.transform) {
                let isl_room = (-sd_isl) - exp;
                if isl_room < -1e-3 {
                    return None;
                }
                room = room.min(isl_room);
            }
        }
        Some(room.max(0.0))
    };

    let mut active = vec![false; nx * ny];
    let mut covered = vec![true; nx * ny];
    for iy in 0..ny {
        let gy = by0 + (iy as f64 + 0.5) * dy;
        for ix in 0..nx {
            let gx = bx0 + (ix as f64 + 0.5) * dx;
            if point_wall_room(gx, gy).is_some() {
                let idx = iy * nx + ix;
                active[idx] = true;
                covered[idx] = false;
            }
        }
    }

    let ae = step_over_mm.min(tdia * 0.75).max(0.5);
    let y_lo = by0 + eff_inset;
    let y_hi = by1 - eff_inset;
    let mut scan_ys = Vec::new();
    if y_hi >= y_lo - 1e-4 {
        let n_rows = (((y_hi - y_lo) / ae).ceil() as usize).max(1);
        let row_step = if n_rows > 1 {
            (y_hi - y_lo) / (n_rows as f64)
        } else {
            0.0
        };
        if n_rows == 1 && (y_hi - y_lo) < 1e-3 {
            scan_ys.push(0.5 * (y_lo + y_hi));
        } else {
            for r in 0..=n_rows {
                scan_ys.push(y_lo + (r as f64) * row_step);
            }
        }
    }

    let cover_r = (ae * 0.65).max(tr * 0.55).max(dx.hypot(dy));
    let cover_r2 = cover_r * cover_r;
    let mark_seg_covered = |cov: &mut [bool], p0: (f64, f64), p1: (f64, f64)| {
        let min_x = p0.0.min(p1.0) - cover_r;
        let max_x = p0.0.max(p1.0) + cover_r;
        let min_y = p0.1.min(p1.1) - cover_r;
        let max_y = p0.1.max(p1.1) + cover_r;
        let ix0 = (((min_x - bx0) / dx).floor() as isize).clamp(0, (nx as isize) - 1) as usize;
        let ix1 = (((max_x - bx0) / dx).ceil() as isize).clamp(0, (nx as isize) - 1) as usize;
        let iy0 = (((min_y - by0) / dy).floor() as isize).clamp(0, (ny as isize) - 1) as usize;
        let iy1 = (((max_y - by0) / dy).ceil() as isize).clamp(0, (ny as isize) - 1) as usize;
        for iy in iy0..=iy1 {
            let gy = by0 + (iy as f64 + 0.5) * dy;
            for ix in ix0..=ix1 {
                let idx = iy * nx + ix;
                if cov[idx] {
                    continue;
                }
                let gx = bx0 + (ix as f64 + 0.5) * dx;
                let d = point_to_segment_dist(gx, gy, p0, p1);
                if d * d <= cover_r2 {
                    cov[idx] = true;
                }
            }
        }
    };

    let band_half = (ae * 0.6).max(dy);
    let x_sample_step = (dx * 0.5).clamp(0.25, 1.0);
    let nx_sample = ((span_x / x_sample_step).ceil() as usize).clamp(8, 800);
    let dxs = span_x / (nx_sample as f64);

    for s_idx in min_stage..n_stages {
        let stage = &cfg.stages[s_idx];
        let prev_covered = covered.clone();

        // Mark cells covered by this stage's clipped wall & island loops
        let mark_path_covered = |cov: &mut [bool], cp: &ContourPath2D| {
            let (params, total_len, _) = parameterize_path(cp);
            if total_len <= 1e-4 {
                return;
            }
            let steps = ((total_len / 1.5).ceil() as usize).clamp(4, 400);
            let mut prev_pt = eval_path_at(&params, total_len, 0.0);
            for k in 1..=steps {
                let s = total_len * (k as f64) / (steps as f64);
                let cur_pt = eval_path_at(&params, total_len, s);
                mark_seg_covered(cov, prev_pt, cur_pt);
                prev_pt = cur_pt;
            }
        };

        let mut new_raster: Vec<((f64, f64), (f64, f64), bool)> = Vec::new();
        for &y in &scan_ys {
            // 1. Feasible clear intervals of C at row `y`
            let mut clear_ivs: Vec<(f64, f64)> = Vec::new();
            let mut run_x0: Option<f64> = None;
            let mut last_good_x = bx0;
            for k in 0..=nx_sample {
                let x = bx0 + (k as f64) * dxs;
                let ok = point_wall_room(x, y).is_some()
                    && point_clear_of_stage(x, y, stage, tool, op_z_bot, cfg.clamp_clearance_mm)
                    && point_face_ready(x, y, 0.5, s_idx, op_z_top, face_plans);
                if ok {
                    if run_x0.is_none() {
                        run_x0 = Some(x);
                    }
                    last_good_x = x;
                } else if let Some(rx0) = run_x0.take() {
                    if last_good_x - rx0 >= 0.05 {
                        clear_ivs.push((rx0, last_good_x));
                    }
                }
            }
            if let Some(rx0) = run_x0.take() {
                if last_good_x - rx0 >= 0.05 {
                    clear_ivs.push((rx0, last_good_x));
                }
            }
            if clear_ivs.is_empty() {
                continue;
            }

            // 2. For later stages, restrict to uncovered active cells + blend_overlap_mm
            let desired_ivs: Vec<(f64, f64)> = if s_idx == min_stage {
                clear_ivs
            } else {
                let iy_min = (((y - band_half - by0) / dy).floor() as isize)
                    .clamp(0, (ny as isize) - 1) as usize;
                let iy_max = (((y + band_half - by0) / dy).ceil() as isize)
                    .clamp(0, (ny as isize) - 1) as usize;
                let mut uncov_ivs = Vec::new();
                let mut rs: Option<f64> = None;
                for ix in 0..nx {
                    let any_uncov = (iy_min..=iy_max).any(|iy| !covered[iy * nx + ix]);
                    let gx0 = bx0 + (ix as f64) * dx;
                    let gx1 = gx0 + dx;
                    if any_uncov {
                        if rs.is_none() {
                            rs = Some(gx0);
                        }
                    } else if let Some(x0) = rs.take() {
                        uncov_ivs.push((x0, gx0));
                    }
                    if ix + 1 == nx {
                        if let Some(x0) = rs.take() {
                            uncov_ivs.push((x0, gx1));
                        }
                    }
                }
                if uncov_ivs.is_empty() {
                    continue;
                }
                let expanded: Vec<(f64, f64)> = merge_intervals_1d(uncov_ivs, dx * 2.0)
                    .into_iter()
                    .map(|(a, b)| (a - cfg.blend_overlap_mm - tr * 0.25, b + cfg.blend_overlap_mm + tr * 0.25))
                    .collect();
                let merged_exp = merge_intervals_1d(expanded, 0.5);
                intersect_intervals_1d(&merged_exp, &clear_ivs, 0.1)
            };

            let cell_was_covered = |x: f64, y_val: f64| -> bool {
                let ix = (((x - bx0) / dx).floor() as isize).clamp(0, (nx as isize) - 1) as usize;
                let iy = (((y_val - by0) / dy).floor() as isize).clamp(0, (ny as isize) - 1) as usize;
                active[iy * nx + ix] && prev_covered[iy * nx + ix]
            };

            for (xa, xb) in desired_ivs {
                let a_cov = cell_was_covered(xa, y);
                let b_cov = cell_was_covered(xb, y);
                let (p0, p1, in_clr) = if a_cov {
                    ((xa, y), (xb, y), true)
                } else if b_cov {
                    ((xb, y), (xa, y), true)
                } else {
                    ((xa, y), (xb, y), false)
                };
                mark_seg_covered(&mut covered, p0, p1);
                new_raster.push((p0, p1, in_clr));
            }
        }

        // Zigzag-alternate adjacent raster rows that do not already require a specific cleared entry end
        for k in 1..new_raster.len() {
            if !new_raster[k].2 {
                let prev_end = new_raster[k - 1].1;
                let (p0, p1, _) = new_raster[k];
                let d0 = (p0.0 - prev_end.0).hypot(p0.1 - prev_end.1);
                let d1 = (p1.0 - prev_end.0).hypot(p1.1 - prev_end.1);
                if d1 + 1e-3 < d0 {
                    new_raster[k] = (p1, p0, false);
                }
            }
        }

        for (wp, _) in &stage_regions[s_idx].wall_paths {
            mark_path_covered(&mut covered, wp);
        }
        for (ip, _) in &stage_regions[s_idx].island_paths {
            mark_path_covered(&mut covered, ip);
        }

        // Find best stage-safe helical entry spot inside this stage's clear zone
        let mut best_entry: Option<((f64, f64), f64, bool)> = None;
        if !new_raster.is_empty()
            || !stage_regions[s_idx].wall_paths.is_empty()
            || !stage_regions[s_idx].island_paths.is_empty()
        {
            for iy in 0..ny {
                let gy = by0 + (iy as f64 + 0.5) * dy;
                for ix in 0..nx {
                    let idx = iy * nx + ix;
                    if !active[idx] {
                        continue;
                    }
                    let gx = bx0 + (ix as f64 + 0.5) * dx;
                    let Some(wall_r) = point_wall_room(gx, gy) else {
                        continue;
                    };
                    if !point_clear_of_stage(gx, gy, stage, tool, op_z_bot, cfg.clamp_clearance_mm)
                        || !point_face_ready(gx, gy, 0.5, s_idx, op_z_top, face_plans)
                    {
                        continue;
                    }
                    // Distance to nearest active clamp's (and protruding stud's) inflated keep-out
                    let mut clamp_r = f64::INFINITY;
                    for c in &stage.clamps {
                        if let Some(m) =
                            effective_radial_margin(tool, op_z_bot, c.z_top, cfg.clamp_clearance_mm)
                        {
                            let dcx = if gx < c.x_min {
                                c.x_min - gx
                            } else if gx > c.x_max {
                                gx - c.x_max
                            } else {
                                0.0
                            };
                            let dcy = if gy < c.y_min {
                                c.y_min - gy
                            } else if gy > c.y_max {
                                gy - c.y_max
                            } else {
                                0.0
                            };
                            clamp_r = clamp_r.min(dcx.hypot(dcy) - m);
                        }
                        if let Some(([sx0, sx1], [sy0, sy1], sz_top)) = c.stud_keepout_box() {
                            if let Some(sm) = effective_radial_margin(
                                tool,
                                op_z_bot,
                                sz_top,
                                cfg.clamp_clearance_mm,
                            ) {
                                let sdx = if gx < sx0 {
                                    sx0 - gx
                                } else if gx > sx1 {
                                    gx - sx1
                                } else {
                                    0.0
                                };
                                let sdy = if gy < sy0 {
                                    sy0 - gy
                                } else if gy > sy1 {
                                    gy - sy1
                                } else {
                                    0.0
                                };
                                clamp_r = clamp_r.min(sdx.hypot(sdy) - sm);
                            }
                        }
                    }
                    let avail_r = wall_r.min(clamp_r);
                    if avail_r <= 0.1 {
                        continue;
                    }
                    let in_clr = prev_covered[idx];
                    let better = match best_entry {
                        None => true,
                        Some((_, prev_r, prev_clr)) => {
                            (in_clr && !prev_clr && avail_r > 0.3)
                                || (in_clr == prev_clr && avail_r > prev_r)
                        }
                    };
                    if better {
                        best_entry = Some(((gx, gy), avail_r, in_clr));
                    }
                }
            }
        }

        stage_regions[s_idx].raster_segs = new_raster;
        stage_regions[s_idx].entry_spot = best_entry;
    }

    // 3c. Verify 100% interior coverage: every active cell must be clear in >= 1 stage AND swept!
    for iy in 0..ny {
        let gy = by0 + (iy as f64 + 0.5) * dy;
        for ix in 0..nx {
            let idx = iy * nx + ix;
            if !active[idx] {
                continue;
            }
            let gx = bx0 + (ix as f64 + 0.5) * dx;
            let any_stage_clear = (min_stage..n_stages).any(|s_idx| {
                point_clear_of_stage(gx, gy, &cfg.stages[s_idx], tool, op_z_bot, cfg.clamp_clearance_mm)
                    && point_face_ready(gx, gy, 0.5, s_idx, op_z_top, face_plans)
            });
            if !any_stage_clear || !covered[idx] {
                uncovered_samples.push((gx, gy));
            }
        }
    }

    PocketStagePlan {
        kind: PocketSplitKind::General2D { stage_regions },
        uncovered_samples,
    }
}

// =============================================================================
// 4. COMPILE-TIME VALIDATION PROOFS (CNC-M17, CNC-M18, CNC-M07, CNC-M19, CNC-M20, CNC-M23)
// =============================================================================

#[inline]
fn hole_key_xy(x: f64, y: f64) -> (i64, i64) {
    ((x * 100.0).round() as i64, (y * 100.0).round() as i64)
}

#[inline]
fn transform_sig_2d(t: &Transform2D) -> [i64; 7] {
    let q = |v: f64| (v * 10000.0).round() as i64;
    [q(t.a), q(t.b), q(t.tx), q(t.c), q(t.d), q(t.ty), q(t.dz)]
}

#[derive(Debug, Clone)]
struct PriorNeckFeature {
    x_min: f64,
    x_max: f64,
    y_min: f64,
    y_max: f64,
    z_top: f64,
    z_bot: f64,
    last_stage: usize,
}

impl PriorNeckFeature {
    fn overlaps_point(&self, x: f64, y: f64, pad: f64) -> bool {
        x >= self.x_min - pad
            && x <= self.x_max + pad
            && y >= self.y_min - pad
            && y <= self.y_max + pad
    }
}

fn transformed_contour_polygon(cont: &EvaluatedContour, t: &Transform2D) -> Option<Vec<(f64, f64)>> {
    let raw = contour_to_polygon(cont)?;
    if raw.len() < 3 {
        return None;
    }
    Some(raw.into_iter().map(|(x, y)| t.apply_xy(x, y)).collect())
}

fn contour_path_sample_points(path: &ContourPath2D) -> Vec<(f64, f64)> {
    let mut pts = vec![path.start];
    let mut cur = path.start;
    for seg in &path.segs {
        match *seg {
            PathSeg2D::Line { to } => {
                let len = (to.0 - cur.0).hypot(to.1 - cur.1);
                let n = ((len / 4.0).ceil() as usize).clamp(1, 64);
                for i in 1..=n {
                    let f = (i as f64) / (n as f64);
                    pts.push((cur.0 + (to.0 - cur.0) * f, cur.1 + (to.1 - cur.1) * f));
                }
                cur = to;
            }
            PathSeg2D::Arc { to, center: (cx, cy), ccw } => {
                let r = (cur.0 - cx).hypot(cur.1 - cy);
                let a0 = (cur.1 - cy).atan2(cur.0 - cx);
                let a1 = (to.1 - cy).atan2(to.0 - cx);
                let mut da = a1 - a0;
                if ccw {
                    if da <= 1e-6 {
                        da += std::f64::consts::TAU;
                    }
                } else if da >= -1e-6 {
                    da -= std::f64::consts::TAU;
                }
                let arc_len = r * da.abs();
                let n = ((arc_len / 4.0).ceil() as usize).clamp(4, 64);
                for i in 1..=n {
                    let a = a0 + da * ((i as f64) / (n as f64));
                    pts.push((cx + r * a.cos(), cy + r * a.sin()));
                }
                cur = to;
            }
        }
    }
    pts
}

fn tslot_prerequisite_stage(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool: &HashMap<String, EvalVal>,
    pts: &[(f64, f64)],
    op_z_top: f64,
    active_face_plans: &[(f64, FaceMillStagePlan)],
    contour_min_stage: &HashMap<(String, [i64; 7]), usize>,
    hole_min_stage: &HashMap<(i64, i64), usize>,
    prior_necks: &[PriorNeckFeature],
) -> usize {
    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
    let tr = tdia * 0.5;
    let mut min_s = pts
        .iter()
        .map(|&(px, py)| required_face_stage(px, py, tr, op_z_top, active_face_plans))
        .max()
        .unwrap_or(0);

    let op_xsig = transform_sig_2d(&op.transform);
    if let Some(cname) = op
        .fields
        .get("contour")
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str)
    {
        if let Some(&cs) = contour_min_stage.get(&(cname.to_string(), op_xsig)) {
            min_s = min_s.max(cs);
        }
    }

    if let Some(spec) = crate::engrave_tslot::parse_tslot_spec(op, prog, Some(tool)) {
        let pad = (spec.neck_width * 0.5).max(1.0) + 0.5;
        for nf in prior_necks {
            if nf.z_bot <= spec.z_top - 0.1 && nf.z_top >= spec.z_bottom - 0.5 {
                if pts.iter().any(|&(px, py)| nf.overlaps_point(px, py, pad)) {
                    min_s = min_s.max(nf.last_stage);
                }
            }
        }
        if let crate::engrave_tslot::TSlotEntry::PreBore { at, .. } = spec.entry {
            let candidates: Vec<(f64, f64)> = match at {
                Some(p) => vec![p],
                None => vec![spec.from, spec.to],
            };
            for (ex, ey) in candidates {
                for (&(hx_q, hy_q), &hs) in hole_min_stage {
                    let hx = (hx_q as f64) / 100.0;
                    let hy = (hy_q as f64) / 100.0;
                    if (hx - ex).hypot(hy - ey) <= 1.5 {
                        min_s = min_s.max(hs);
                    }
                }
            }
        }
    }

    min_s
}

fn tslot_extra_lateral_clearance(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    tool: &HashMap<String, EvalVal>,
) -> f64 {
    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
    crate::engrave_tslot::parse_tslot_spec(op, prog, Some(tool))
        .map(|s| ((s.slot_width - tdia) * 0.5).max(0.0))
        .unwrap_or(0.0)
}

struct ProbeAdjustPlanInfo {
    contour_name: Option<String>,
    points: Vec<(f64, f64)>,
    z_depth: f64,
    check_tools: Vec<HashMap<String, EvalVal>>,
    cut_tool_name: Option<String>,
    min_stage: usize,
}

fn resolve_probe_adjust_plan_info(
    op: &ExpandedOp,
    prog: &ExpandedProgram,
    active_face_plans: &[(f64, FaceMillStagePlan)],
    contour_min_stage: &HashMap<(String, [i64; 7]), usize>,
    hole_min_stage: &HashMap<(i64, i64), usize>,
) -> ProbeAdjustPlanInfo {
    let cname = op
        .fields
        .get("contour")
        .or_else(|| op.fields.get("boundary"))
        .and_then(EvalVal::as_str)
        .map(str::to_string);
    let op_xsig = transform_sig_2d(&op.transform);
    let z_depth = eval_mm(op.fields.get("z_depth")).unwrap_or(-3.0);

    let mut min_s = 0usize;
    let mut points: Vec<(f64, f64)> = Vec::new();

    if let Some(ref cn) = cname {
        if let Some(&cs) = contour_min_stage.get(&(cn.clone(), op_xsig)) {
            min_s = min_s.max(cs);
        } else {
            for ((k_name, _), &cs) in contour_min_stage {
                if k_name == cn {
                    min_s = min_s.max(cs);
                }
            }
        }
        if let Some(cont) = prog.contours.get(cn) {
            let feature_ov = op.fields.get("feature").and_then(EvalVal::as_str);
            let axis_ov = op.fields.get("axis").and_then(EvalVal::as_str);
            let nominal_ov = eval_mm(op.fields.get("nominal"));
            if let Some(feat) = crate::inprocess_probe::infer_feature_from_contour(
                cont,
                &op.transform,
                true,
                feature_ov,
                axis_ov,
                nominal_ov,
            ) {
                let (cx, cy) = feat.center_xy;
                points.push((cx, cy));
                let hw = feat.width_x_mm * 0.5;
                let hh = feat.width_y_mm * 0.5;
                if feat.feature.is_internal() {
                    points.push((cx - hw, cy));
                    points.push((cx + hw, cy));
                    points.push((cx, cy - hh));
                    points.push((cx, cy + hh));
                } else {
                    let approach = 5.0;
                    match feat.axis {
                        crate::inprocess_probe::ProbeAxis::X => {
                            points.push((cx - hw - approach, cy));
                            points.push((cx + hw + approach, cy));
                        }
                        crate::inprocess_probe::ProbeAxis::Y => {
                            points.push((cx, cy - hh - approach));
                            points.push((cx, cy + hh + approach));
                        }
                        crate::inprocess_probe::ProbeAxis::Diameter => {
                            points.push((cx - hw - approach, cy));
                            points.push((cx + hw + approach, cy));
                            points.push((cx, cy - hh - approach));
                            points.push((cx, cy + hh + approach));
                        }
                    }
                }
                if let Some(&hs) = hole_min_stage.get(&hole_key_xy(cx, cy)) {
                    min_s = min_s.max(hs);
                }
            }
            if let Some(poly) = transformed_contour_polygon(cont, &op.transform) {
                let step = (poly.len() / 16).max(1);
                for p in poly.into_iter().step_by(step) {
                    points.push(p);
                }
            }
        }
    }

    if !points.is_empty() {
        let face_req = points
            .iter()
            .map(|&(px, py)| required_face_stage(px, py, 3.0, 0.0, active_face_plans))
            .max()
            .unwrap_or(0);
        min_s = min_s.max(face_req);
    }

    let mut check_tools: Vec<HashMap<String, EvalVal>> = Vec::new();
    let probe_tool_name = op
        .fields
        .get("probe_tool")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .or_else(|| crate::inprocess_probe::find_default_probe_tool(prog));
    if let Some(ref ptn) = probe_tool_name {
        if let Some(pt) = prog.tools.get(ptn) {
            check_tools.push(pt.clone());
        }
    }
    let cut_tool_name = op
        .fields
        .get("tool")
        .and_then(EvalVal::as_str)
        .filter(|s| !s.is_empty())
        .map(str::to_string);
    let recut = op
        .fields
        .get("recut")
        .and_then(EvalVal::as_bool)
        .unwrap_or(true);
    if recut || check_tools.is_empty() {
        if let Some(ref ctn) = cut_tool_name {
            if let Some(ct) = prog.tools.get(ctn) {
                check_tools.push(ct.clone());
            }
        }
    }
    if check_tools.is_empty() {
        let mut stylus = HashMap::new();
        stylus.insert("dia".into(), EvalVal::Qty(Quantity::new(6.0, Dimension::Length)));
        check_tools.push(stylus);
    }

    ProbeAdjustPlanInfo {
        contour_name: cname,
        points,
        z_depth,
        check_tools,
        cut_tool_name,
        min_stage: min_s,
    }
}

struct Op3dClearanceSpec {
    segments: Vec<((f64, f64), (f64, f64), f64)>,
    points: Vec<(f64, f64)>,
    min_z: f64,
    contour_name: Option<String>,
}

fn extract_3d_op_clearance_spec(
    prog: &ExpandedProgram,
    op: &ExpandedOp,
    tool: &HashMap<String, EvalVal>,
    sx: f64,
    sy: f64,
    retract_z: f64,
    op_z_bot: f64,
) -> Op3dClearanceSpec {
    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0).max(0.5);
    let tr = tdia * 0.5;
    let bname = op
        .fields
        .get("boundary")
        .or_else(|| op.fields.get("contour"))
        .and_then(EvalVal::as_str)
        .map(str::to_string);

    let mut segments: Vec<((f64, f64), (f64, f64), f64)> = Vec::new();
    let mut points: Vec<(f64, f64)> = Vec::new();
    let mut min_z = op_z_bot;

    if let Some(EvalVal::List(raw_items)) = op.fields.get("moves") {
        let mut cur_lx = 0.0f64;
        let mut cur_ly = 0.0f64;
        let mut cur_z = retract_z;
        let mut has_xy = false;
        let mut observed_min_z = f64::INFINITY;
        for item in raw_items {
            let EvalVal::Call { name, args, kwargs } = item else {
                continue;
            };
            if !matches!(
                name.as_str(),
                "rapid" | "line" | "linear" | "cut" | "arc_cw" | "arc_ccw"
            ) {
                continue;
            }
            let lx = kwargs
                .get("x")
                .or_else(|| args.first())
                .and_then(EvalVal::as_qty)
                .map(|q| q.value);
            let ly = kwargs
                .get("y")
                .or_else(|| args.get(1))
                .and_then(EvalVal::as_qty)
                .map(|q| q.value);
            let lz = kwargs
                .get("z")
                .or_else(|| args.get(2))
                .and_then(EvalVal::as_qty)
                .map(|q| q.value);

            let prev_w = op.transform.apply_xy(cur_lx, cur_ly);
            let next_lx = lx.unwrap_or(cur_lx);
            let next_ly = ly.unwrap_or(cur_ly);
            let next_w = op.transform.apply_xy(next_lx, next_ly);
            let next_z = match lz {
                Some(z) => z,
                None if name != "rapid" && !observed_min_z.is_finite() => op_z_bot,
                None => cur_z,
            };

            if next_z < observed_min_z {
                observed_min_z = next_z;
            }
            if has_xy {
                let seg_z = cur_z.min(next_z);
                segments.push((prev_w, next_w, seg_z));
            } else if lx.is_some() || ly.is_some() {
                segments.push((next_w, next_w, next_z));
                has_xy = true;
            }
            if lx.is_some() || ly.is_some() {
                points.push(next_w);
            }
            cur_lx = next_lx;
            cur_ly = next_ly;
            cur_z = next_z;
        }
        if observed_min_z.is_finite() {
            min_z = observed_min_z;
        }
    } else if let Some(ref bn) = bname {
        if let Some(cont) = prog.contours.get(bn) {
            if let Some(poly) = transformed_contour_polygon(cont, &op.transform) {
                if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
                    let nx = (((x1 - x0) / 8.0).ceil() as usize).clamp(4, 24);
                    let ny = (((y1 - y0) / 8.0).ceil() as usize).clamp(4, 24);
                    for ix in 0..=nx {
                        let px = x0 + (x1 - x0) * (ix as f64) / (nx as f64);
                        for iy in 0..=ny {
                            let py = y0 + (y1 - y0) * (iy as f64) / (ny as f64);
                            if point_in_polygon(px, py, &poly) {
                                points.push((px, py));
                            }
                        }
                    }
                    if points.is_empty() {
                        points.push(((x0 + x1) * 0.5, (y0 + y1) * 0.5));
                    }
                }
            }
        }
    } else {
        let hx = (sx * 0.5 - tr).max(0.0);
        let hy = (sy * 0.5 - tr).max(0.0);
        let nx = (((2.0 * hx) / 10.0).ceil() as usize).clamp(4, 20);
        let ny = (((2.0 * hy) / 10.0).ceil() as usize).clamp(4, 20);
        for ix in 0..=nx {
            let px = -hx + (2.0 * hx) * (ix as f64) / (nx as f64);
            for iy in 0..=ny {
                let py = -hy + (2.0 * hy) * (iy as f64) / (ny as f64);
                points.push((px, py));
            }
        }
    }

    Op3dClearanceSpec {
        segments,
        points,
        min_z,
        contour_name: bname,
    }
}

fn is_3d_op_clear_in_stage(
    spec: &Op3dClearanceSpec,
    stage: &WorkholdingStage,
    tool: &HashMap<String, EvalVal>,
    base_clearance: f64,
) -> bool {
    if !spec.segments.is_empty() {
        spec.segments.iter().all(|&(p0, p1, seg_z)| {
            segment_clear_of_stage(p0.0, p0.1, p1.0, p1.1, stage, tool, seg_z, base_clearance)
        })
    } else {
        spec.points.iter().all(|&(px, py)| {
            point_clear_of_stage(px, py, stage, tool, spec.min_z, base_clearance)
        })
    }
}

/// Cavity geometry machined in an earlier stage that reaches the clamped top face (used for `CNC-M23`).
#[derive(Debug, Clone)]
enum MachinedCavityShape {
    Polygon {
        outer: Vec<(f64, f64)>,
        bbox: [f64; 4],
        islands: Vec<Vec<(f64, f64)>>,
    },
    SlotPaths {
        polylines: Vec<Vec<(f64, f64)>>,
        half_width: f64,
        bbox: [f64; 4],
    },
    Hole {
        cx: f64,
        cy: f64,
        radius: f64,
    },
}

#[derive(Debug, Clone)]
struct MachinedCavity {
    label: String,
    stage_idx: usize,
    /// When `Some((tool, z_bot, min_stage))`, this cavity came from a split op spanning multiple
    /// stages; point `(x, y)` was machined before `clamp_stage` only if it was clear of clamps in
    /// some stage `s` in `min_stage..clamp_stage`.
    split_filter: Option<(HashMap<String, EvalVal>, f64, usize)>,
    shape: MachinedCavityShape,
}

impl MachinedCavity {
    fn contains_xy(&self, x: f64, y: f64) -> bool {
        match &self.shape {
            MachinedCavityShape::Polygon { outer, bbox, islands } => {
                if x < bbox[0] || x > bbox[1] || y < bbox[2] || y > bbox[3] {
                    return false;
                }
                if !point_in_polygon(x, y, outer) {
                    return false;
                }
                for isl in islands {
                    if point_in_polygon(x, y, isl) {
                        return false;
                    }
                }
                true
            }
            MachinedCavityShape::SlotPaths {
                polylines,
                half_width,
                bbox,
            } => {
                if x < bbox[0] || x > bbox[1] || y < bbox[2] || y > bbox[3] {
                    return false;
                }
                for pl in polylines {
                    if pl.len() == 1 {
                        if (x - pl[0].0).hypot(y - pl[0].1) <= *half_width {
                            return true;
                        }
                    } else {
                        for w in pl.windows(2) {
                            if point_to_segment_dist(x, y, w[0], w[1]) <= *half_width {
                                return true;
                            }
                        }
                    }
                }
                false
            }
            MachinedCavityShape::Hole { cx, cy, radius } => {
                (x - cx).hypot(y - cy) <= *radius
            }
        }
    }

    fn active_before_stage_at(
        &self,
        x: f64,
        y: f64,
        clamp_stage: usize,
        cfg: &StageConfig,
    ) -> bool {
        if !self.contains_xy(x, y) {
            return false;
        }
        match &self.split_filter {
            None => self.stage_idx < clamp_stage,
            Some((tool, z_bot, min_s)) => {
                if *min_s >= clamp_stage {
                    return false;
                }
                (*min_s..clamp_stage).any(|s| {
                    point_clear_of_stage(x, y, &cfg.stages[s], tool, *z_bot, cfg.clamp_clearance_mm)
                })
            }
        }
    }

    fn is_exempt_for_through_hole_clamp(&self, clamp: &StageClamp) -> bool {
        if !is_through_hole_clamp(clamp) {
            return false;
        }
        if let MachinedCavityShape::Hole { cx, cy, radius } = self.shape {
            let min_dim = (clamp.x_max - clamp.x_min).min(clamp.y_max - clamp.y_min);
            clamp.blocks_xy(cx, cy, 0.5) && (radius * 2.0) < (min_dim - 1.0).max(0.0)
        } else {
            false
        }
    }
}

fn validate_stage_clamps_over_cavities(
    cfg: &StageConfig,
    wp_bounds: &WorkpieceXyBounds,
    cavities: &[MachinedCavity],
    s_title: &str,
    span: crate::diagnostics::SourceSpan,
    report: &mut ValidationReport,
) {
    if cavities.is_empty() || cfg.stages.len() < 2 {
        return;
    }
    let [wx0, wx1, wy0, wy1] = wp_bounds.effective;

    for k in 1..cfg.stages.len() {
        let st = &cfg.stages[k];
        for c in &st.clamps {
            let bx0 = c.x_min.max(wx0);
            let bx1 = c.x_max.min(wx1);
            let by0 = c.y_min.max(wy0);
            let by1 = c.y_max.min(wy1);
            if bx1 <= bx0 + 0.5 || by1 <= by0 + 0.5 {
                continue;
            }
            let nx = ((bx1 - bx0) / 1.0).ceil().clamp(8.0, 40.0) as usize;
            let ny = ((by1 - by0) / 1.0).ceil().clamp(8.0, 40.0) as usize;
            let dx = (bx1 - bx0) / (nx as f64);
            let dy = (by1 - by0) / (ny as f64);

            let mut total_samples = 0usize;
            let mut cavity_samples = 0usize;
            let mut first_cavity_label: Option<&str> = None;

            for ix in 0..nx {
                let px = bx0 + (ix as f64 + 0.5) * dx;
                for iy in 0..ny {
                    let py = by0 + (iy as f64 + 0.5) * dy;
                    if let Some(ref poly) = c.polygon {
                        if poly.len() >= 3 && !point_in_polygon(px, py, poly) {
                            continue;
                        }
                    }
                    total_samples += 1;
                    if let Some(cav) = cavities.iter().find(|cav| {
                        !cav.is_exempt_for_through_hole_clamp(c)
                            && cav.active_before_stage_at(px, py, k, cfg)
                    }) {
                        cavity_samples += 1;
                        if first_cavity_label.is_none() {
                            first_cavity_label = Some(cav.label.as_str());
                        }
                    }
                }
            }

            if total_samples == 0 {
                continue;
            }
            let cx = (bx0 + bx1) * 0.5;
            let cy = (by0 + by1) * 0.5;
            let center_cavity = cavities.iter().find(|cav| {
                !cav.is_exempt_for_through_hole_clamp(c)
                    && cav.active_before_stage_at(cx, cy, k, cfg)
            });
            let center_in_cavity = center_cavity.is_some();
            if first_cavity_label.is_none() {
                first_cavity_label = center_cavity.map(|cav| cav.label.as_str());
            }

            let solid_ratio = 1.0 - (cavity_samples as f64) / (total_samples as f64);
            let solid_pct = solid_ratio * 100.0;
            let cav_desc = first_cavity_label.unwrap_or("machined cavity");

            if solid_ratio < 0.50 || center_in_cavity {
                let reason = if center_in_cavity && solid_ratio >= 0.50 {
                    format!(
                        "part-bite center ({cx:.1}mm, {cy:.1}mm) lands directly over {cav_desc} machined in an earlier stage (remaining solid bearing {solid_pct:.0}%)"
                    )
                } else {
                    format!(
                        "only {solid_pct:.0}% solid bearing area remains under part bite (< 50% minimum) due to {cav_desc} machined in an earlier stage"
                    )
                };
                report.add_error(
                    "CNC-M23",
                    "clamp_over_machined_cavity",
                    format!(
                        "Stage '{}' clamp '{}' clamps over a previously machined cavity: {reason}.",
                        st.name, c.name
                    ),
                    Some(span),
                    Some(s_title),
                    None,
                    Some("Reposition this Stage clamp onto solid un-machined top stock (or use `mount: through_hole` if intentionally bolting through a mounting hole)."),
                );
            } else if solid_ratio < 0.75 {
                report.add_warning(
                    "CNC-M23",
                    "clamp_partial_cavity_bearing",
                    format!(
                        "Stage '{}' clamp '{}' has reduced solid bearing area ({solid_pct:.0}% < 75%) due to {cav_desc} machined in an earlier stage.",
                        st.name, c.name
                    ),
                    Some(span),
                    Some(s_title),
                    None,
                    Some("Shift this Stage clamp onto solid un-machined top surface to avoid crushing thin webs or losing clamping rigidity."),
                );
            }
        }
    }
}

pub fn validate_multistage_setup(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    cfg: &StageConfig,
    report: &mut ValidationReport,
) {
    let s_title = setup.title.as_str();
    let (sx, sy) = effective_setup_stock_xy(prog, setup);
    let cut_dir = setup
        .safety
        .get("cut_direction")
        .and_then(EvalVal::as_str)
        .unwrap_or("climb");
    let retract_z = eval_mm(setup.safety.get("retract_z")).unwrap_or(25.0);

    // 1. Validate minimum stages, clamp stability, physical edge-reach/bite, and retract_z above ALL stage clamps
    let wh_type = setup
        .workholding
        .get("type")
        .and_then(EvalVal::as_str)
        .unwrap_or("");
    let wp_bounds = setup_workpiece_xy_bounds(prog, setup);
    let mut max_clamp_z = f64::NEG_INFINITY;
    for st in &cfg.stages {
        if st.clamps.len() < 2 {
            report.add_warning(
                "CNC-M19",
                "multistage_weak_clamping",
                format!(
                    "Workholding stage '{}' has only {} clamp(s); use at least 2 spaced clamps to prevent workpiece shift or chatter.",
                    st.name,
                    st.clamps.len()
                ),
                Some(setup.span),
                Some(s_title),
                None,
                Some("Add a symmetric second clamp (e.g. `mirror: [x]` or `mirror: [x, y]`)."),
            );
        }
        for c in &st.clamps {
            max_clamp_z = max_clamp_z.max(c.effective_z_top());
            if retract_z <= c.z_top + 1.0 {
                report.add_error(
                    "CNC-M07",
                    "mill_retract_below_clamp",
                    format!(
                        "safety.retract_z ({retract_z:.1}mm) must clear stage '{}' clamp '{}' top (Z={:.1}mm) by > 1.0mm.",
                        st.name, c.name, c.z_top
                    ),
                    Some(setup.span),
                    Some(s_title),
                    None,
                    Some("Increase safety.retract_z above the tallest clamp across all stages."),
                );
            } else if let Some(sz) = c.stud_z_top {
                if retract_z <= sz + 1.0 {
                    report.add_error(
                        "CNC-M07",
                        "mill_retract_below_clamp_stud",
                        format!(
                            "safety.retract_z ({retract_z:.1}mm) must clear stage '{}' clamp '{}' protruding stud top (stud_z_top={sz:.1}mm) by > 1.0mm.",
                            st.name, c.name
                        ),
                        Some(setup.span),
                        Some(s_title),
                        None,
                        Some("Increase safety.retract_z above the tallest clamp stud (`stud_z_top`) across all stages or shorten the clamp stud."),
                    );
                }
            }
            if wh_type == "strap_clamps" {
                validate_strap_clamp_bite_and_overhang(
                    c,
                    &wp_bounds,
                    &prog.material,
                    s_title,
                    Some(&st.name),
                    setup.span,
                    report,
                );
            }
        }
    }

    // 2. Disjoint consecutive stage footprints proof (CNC-M18: tighten next BEFORE releasing prev!)
    if !cfg.allow_overlapping_stages {
        for k in 0..cfg.stages.len().saturating_sub(1) {
            let a = &cfg.stages[k];
            let b = &cfg.stages[k + 1];
            for ca in &a.clamps {
                for cb in &b.clamps {
                    if ca.overlaps_xy(cb) {
                        report.add_error(
                            "CNC-M18",
                            "overlapping_stage_clamps",
                            format!(
                                "Stage '{}' clamp '{}' overlaps Stage '{}' clamp '{}' in XY — operator cannot tighten Stage {} clamps before releasing Stage {} clamps without losing workpiece datum.",
                                a.name, ca.name, b.name, cb.name, k + 2, k + 1
                            ),
                            Some(setup.span),
                            Some(s_title),
                            None,
                            Some("Move Stage clamps to disjoint XY footprints so the part stays locked during every clamp swap (or set `allow_overlapping_stages: true` if pinned on a dowel subplate)."),
                        );
                    }
                }
            }
        }
    }

    // 3. Full-Coverage Proof (CNC-M17), Split-Finish Advisory (CNC-M20), & Cavity-Bearing Proof (CNC-M23)
    let mut warned_split_face = false;
    let mut warned_split_profile = false;
    let mut active_face_plans: Vec<(f64, FaceMillStagePlan)> = Vec::new();
    let mut hole_min_stage: HashMap<(i64, i64), usize> = HashMap::new();
    let mut contour_min_stage: HashMap<(String, [i64; 7]), usize> = HashMap::new();
    let mut prior_necks: Vec<PriorNeckFeature> = Vec::new();
    let mut cavities: Vec<MachinedCavity> = Vec::new();
    let clamped_face_z = setup
        .steps
        .iter()
        .flat_map(|s| s.ops.iter())
        .filter(|o| o.kind == "face_mill")
        .filter_map(|o| eval_mm(o.fields.get("to_z")))
        .fold(0.0_f64, f64::min);
    let empty_recovery: HashMap<usize, crate::motion::StageRecoveryOverride> = HashMap::new();
    let mut active_contour_milled: Vec<ContourMilledStagePlan> = Vec::new();

    for step in &setup.steps {
        let st_title = step.title.as_str();
        for op in &step.ops {
            let (stage_filter, filter_errs) = parse_op_stage_filter(op, cfg);
            for err_msg in filter_errs {
                report.add_error(
                    "CNC-M17",
                    "invalid_op_stage_filter",
                    format!("Operation '{}' {err_msg}", op.kind),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    Some("Use valid stage names or 1-based stage indices in `stages: [...]` / `skip_stages: [...]`."),
                );
            }
            if stage_filter.is_filtered && stage_filter.any_excluded() {
                report.add_info(
                    "CNC-M17I",
                    "multistage_stage_excluded",
                    format!(
                        "Operation '{}' explicitly excludes stage(s): {} (treated as intentionally excluded/pre-machined for CNC-M17).",
                        op.kind,
                        stage_filter.excluded_stage_names.join(", ")
                    ),
                    Some(op.span),
                    Some(s_title),
                    Some(st_title),
                    None,
                );
            }

            if matches!(
                op.kind.as_str(),
                "clamp_swap" | "reclamp" | "locate_datum" | "datum_pickup" | "dwell" | "optional_stop" | "check_tool"
            ) {
                continue;
            }
            if op.kind == "probe_adjust" {
                let info = resolve_probe_adjust_plan_info(
                    op,
                    prog,
                    &active_face_plans,
                    &contour_min_stage,
                    &hole_min_stage,
                );
                if !info.points.is_empty() {
                    let any_clear = cfg.stages.iter().skip(info.min_stage).any(|st| {
                        info.check_tools.iter().all(|ct| {
                            info.points.iter().all(|&(px, py)| {
                                point_clear_of_stage(
                                    px,
                                    py,
                                    st,
                                    ct,
                                    info.z_depth,
                                    cfg.clamp_clearance_mm,
                                )
                            })
                        })
                    });
                    if !any_clear {
                        report.add_error(
                            "CNC-M17",
                            "incomplete_stage_coverage",
                            format!(
                                "Operation 'probe_adjust' on '{}' is blocked by active clamps in ALL eligible workholding stages (min stage {}).",
                                info.contour_name.as_deref().unwrap_or("<target>"),
                                info.min_stage + 1
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Reposition clamps clear of the probed feature in a stage at or after the feature is machined."),
                        );
                    }
                }
                continue;
            }
            let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
            let Some(tool) = prog.tools.get(tool_name) else {
                continue;
            };
            let op_z_top = op_top_z(op);
            let op_z_bot = op_bottom_z(op, tool);

            match op.kind.as_str() {
                "engrave" => {
                    if let Some((_, layout)) = crate::engrave_tslot::engrave_strokes_world(op, prog) {
                        let pts: Vec<(f64, f64)> = layout
                            .strokes
                            .iter()
                            .flat_map(|s| s.points.iter().copied())
                            .collect();
                        if !pts.is_empty() {
                            let req_face_s = pts
                                .iter()
                                .map(|&(px, py)| required_face_stage(px, py, 1.0, op_z_top, &active_face_plans))
                                .max()
                                .unwrap_or(0);
                            let any_clear = cfg.stages.iter().skip(req_face_s).any(|st| {
                                pts.iter().all(|&(px, py)| {
                                    point_clear_of_stage(px, py, st, tool, op_z_bot, cfg.clamp_clearance_mm)
                                })
                            });
                            if !any_clear {
                                report.add_error(
                                    "CNC-M17",
                                    "incomplete_stage_coverage",
                                    format!(
                                        "Operation 'engrave' ({tool_name}) is blocked by active clamps in ALL eligible workholding stages."
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    Some("Reposition one stage's clamps clear of the engraved text zone or add a 3rd workholding stage."),
                                );
                            }
                        }
                    }
                }
                "t_slot" => {
                    let pts = crate::engrave_tslot::tslot_sample_points_world(op, prog, Some(tool));
                    if !pts.is_empty() {
                        let min_s = tslot_prerequisite_stage(
                            op,
                            prog,
                            tool,
                            &pts,
                            op_z_top,
                            &active_face_plans,
                            &contour_min_stage,
                            &hole_min_stage,
                            &prior_necks,
                        );
                        let extra_lat = tslot_extra_lateral_clearance(op, prog, tool);
                        let any_clear = cfg.stages.iter().skip(min_s).any(|st| {
                            pts.iter().all(|&(px, py)| {
                                point_clear_of_stage(
                                    px,
                                    py,
                                    st,
                                    tool,
                                    op_z_bot,
                                    cfg.clamp_clearance_mm + extra_lat,
                                )
                            })
                        });
                        if !any_clear {
                            report.add_error(
                                "CNC-M17",
                                "incomplete_stage_coverage",
                                format!(
                                    "Operation 't_slot' ({tool_name}) is blocked by active clamps in ALL eligible workholding stages (min stage {} after neck/face prerequisites).",
                                    min_s + 1
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Reposition one stage's clamps clear of the T-slot zone in a stage at or after its neck slot/pocket."),
                            );
                        }
                    }
                }
                "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap" | "thread_mill" => {
                    let pts = resolve_op_points(op, prog);
                    let (hole_r, orbit_r) = hole_op_footprint_and_orbit(op, tool, &prog.material);
                    let mut stage_assigned_pts: HashMap<usize, Vec<(f64, f64)>> = HashMap::new();
                    for (px, py) in pts {
                        let hk = hole_key_xy(px, py);
                        let req_face_s = required_face_stage(px, py, hole_r, op_z_top, &active_face_plans);
                        let min_s = hole_min_stage.get(&hk).copied().unwrap_or(0).max(req_face_s);
                        let chosen = (min_s..cfg.stages.len()).find(|&s| {
                            point_clear_of_stage(
                                px,
                                py,
                                &cfg.stages[s],
                                tool,
                                op_z_bot,
                                cfg.clamp_clearance_mm + orbit_r,
                            )
                        });
                        if let Some(s_idx) = chosen {
                            stage_assigned_pts.entry(s_idx).or_default().push((px, py));
                            let entry = hole_min_stage.entry(hk).or_insert(0);
                            if s_idx > *entry {
                                *entry = s_idx;
                            }
                            if !matches!(op.kind.as_str(), "spot_drill" | "countersink")
                                && hole_r * 2.0 >= 8.0 - 1e-6
                                && op_z_top >= clamped_face_z - 0.5
                                && op_z_bot <= clamped_face_z - 1.0
                            {
                                cavities.push(MachinedCavity {
                                    label: format!(
                                        "Ø{:.1}mm {} hole at ({px:.1}mm, {py:.1}mm)",
                                        hole_r * 2.0,
                                        op.kind
                                    ),
                                    stage_idx: s_idx,
                                    split_filter: None,
                                    shape: MachinedCavityShape::Hole {
                                        cx: px,
                                        cy: py,
                                        radius: hole_r,
                                    },
                                });
                            }
                        } else {
                            report.add_error(
                                "CNC-M17",
                                "incomplete_stage_coverage",
                                format!(
                                    "Operation '{}' ({tool_name}) at ({px:.2}mm, {py:.2}mm) is blocked by active clamps (including tool/holder clearance) in ALL eligible workholding stages.",
                                    op.kind,
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Reposition one stage's clamps clear of this hole or add a 3rd workholding stage."),
                            );
                        }
                    }
                    // Issue #45 Bug #2: Warn if a multi-hole traverse in any stage skims within
                    // `< 1.0mm` over `clamp_clearance` beside an active stage clamp nose.
                    if matches!(op.kind.as_str(), "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "tap") {
                        let clr_z = eval_mm(setup.safety.get("clearance_z")).unwrap_or(2.0);
                        let r_plane_est = op_z_top + clr_z;
                        let mut warned_tight = false;
                        for (s_idx, spts) in &stage_assigned_pts {
                            if warned_tight || spts.len() < 2 {
                                continue;
                            }
                            let stg = &cfg.stages[*s_idx];
                            let ordered_spts = crate::hole_opt::optimize_hole_order(
                                spts,
                                None,
                                crate::hole_opt::is_hole_order_strict(prog, setup, step, op),
                            );
                            'hop_scan: for w in ordered_spts.windows(2) {
                                let (p1, p2) = (w[0], w[1]);
                                let seg_len = (p2.0 - p1.0).hypot(p2.1 - p1.1);
                                let samples = ((seg_len / 2.0).ceil() as usize).clamp(4, 240);
                                for c in &stg.clamps {
                                    let check_box = |bx0: f64, bx1: f64, by0: f64, by1: f64, bz_top: f64| -> Option<f64> {
                                        if bz_top < r_plane_est - 0.5 {
                                            return None;
                                        }
                                        let env_r = effective_radial_margin(tool, r_plane_est, bz_top, 0.0)
                                            .unwrap_or(hole_r)
                                            .max(hole_r);
                                        let mut min_d = f64::INFINITY;
                                        for k in 0..=samples {
                                            let t = (k as f64) / (samples as f64);
                                            let x = p1.0 + (p2.0 - p1.0) * t;
                                            let y = p1.1 + (p2.1 - p1.1) * t;
                                            let dx = if x < bx0 { bx0 - x } else if x > bx1 { x - bx1 } else { 0.0 };
                                            let dy = if y < by0 { by0 - y } else if y > by1 { y - by1 } else { 0.0 };
                                            min_d = min_d.min(dx.hypot(dy));
                                        }
                                        Some(min_d - env_r - cfg.clamp_clearance_mm)
                                    };
                                    let body_margin = check_box(c.x_min, c.x_max, c.y_min, c.y_max, c.z_top);
                                    let stud_margin = c
                                        .stud_keepout_box()
                                        .and_then(|([sx0, sx1], [sy0, sy1], sz_top)| {
                                            check_box(sx0, sx1, sy0, sy1, sz_top)
                                        });
                                    let margin_over_cc = match (body_margin, stud_margin) {
                                        (Some(a), Some(b)) => a.min(b),
                                        (Some(a), None) => a,
                                        (None, Some(b)) => b,
                                        (None, None) => continue,
                                    };
                                    if margin_over_cc >= -1e-3 && margin_over_cc < 1.0 {
                                        warned_tight = true;
                                        report.add_warning(
                                            "CNC-M14",
                                            "mill_drill_tight_clamp_clearance",
                                            format!(
                                                "Hole traverse for '{}' ({tool_name}) in stage '{}' passes within {margin_over_cc:.2}mm above clamp_clearance ({:.1}mm) beside clamp '{}' — forcing G80 + full Z retract before crossing.",
                                                op.kind, stg.name, cfg.clamp_clearance_mm, c.name
                                            ),
                                            Some(op.span),
                                            Some(s_title),
                                            Some(st_title),
                                            Some("Verify physical strap-clamp nose position or increase clamp_clearance; ClearNC automatically inserts G80 + full retract_z for safety."),
                                        );
                                        break 'hop_scan;
                                    }
                                }
                            }
                        }
                    }
                }
                "face_mill" => {
                    let (stage_z_map, stage_z_errs) = parse_face_mill_stage_z(op, cfg);
                    for err_msg in stage_z_errs {
                        report.add_error(
                            "CNC-M17",
                            "invalid_face_mill_stage_z",
                            err_msg,
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Use `stage_z: [stage(name: \"Stage 1A\", skip: true, already_at_z: -1.5mm), stage(name: \"Stage 1B\", from_z: 0.3mm, to_z: -1.5mm)]` with valid stage names and `from_z >= to_z`."),
                        );
                    }
                    let stage_states = resolve_face_mill_stage_states(
                        op,
                        cfg,
                        &stage_z_map,
                        &stage_filter,
                        &empty_recovery,
                    );
                    for (s_i, st_state) in stage_states.iter().enumerate() {
                        if st_state.skipped {
                            report.add_info(
                                "CNC-M17I",
                                "multistage_face_stage_skipped",
                                format!(
                                    "face_mill ({tool_name}) skips stage '{}' (pre-machined surface Z={:.2}mm; intentionally excluded from CNC-M17 coverage).",
                                    cfg.stages[s_i].name, st_state.initial_z
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                    let min_stage_to_z = stage_states
                        .iter()
                        .map(|s| s.finished_z)
                        .fold(op_z_bot, f64::min);
                    let bounds = face_mill_boundary_bounds(prog, op, cut_dir);
                    let layout = compute_face_mill_pass_layout_in_bounds(op, tool, sx, sy, cut_dir, bounds);
                    let mut plan = plan_face_mill_stages_in_bounds(
                        cfg,
                        sx,
                        sy,
                        tool,
                        min_stage_to_z,
                        &layout.pass_ys,
                        layout.ae_each,
                        layout.x_left,
                        layout.x_right,
                        layout.is_one_way,
                        cut_dir,
                        bounds,
                    );
                    plan.stage_z_states = stage_states.clone();
                    if !plan.clipped_blend_overlaps.is_empty() {
                        let (st_i, py, ach) = plan.clipped_blend_overlaps[0];
                        if !stage_states.get(st_i).is_some_and(|s| s.skipped) {
                            report.add_warning(
                                "CNC-M20",
                                "face_mill_blend_overlap_clipped",
                                format!(
                                    "face_mill ({tool_name}) stage {} pass at Y={py:.1}mm had blend_overlap clipped by active clamps to {ach:.2}mm (requested {:.1}mm).",
                                    st_i + 1,
                                    cfg.blend_overlap_mm
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Increase clamp spacing between stages or reduce clamp_clearance to preserve full blend overlap across the seam."),
                            );
                        }
                    }
                    if !plan.uncovered_samples.is_empty() {
                        let (ux, uy) = plan.uncovered_samples[0];
                        report.add_error(
                            "CNC-M17",
                            "incomplete_stage_coverage",
                            format!(
                                "face_mill ({tool_name}) cannot achieve 100% top-face coverage across {} stages: {} sample point(s) remain blocked in every stage (first at X={ux:.1}mm, Y={uy:.1}mm).",
                                cfg.stages.len(),
                                plan.uncovered_samples.len()
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Ensure consecutive stage clamps are separated by at least 2 × clamp_clearance so the face mill overlaps cleanly across stages."),
                        );
                    } else {
                        let active_stages = plan
                            .stage_passes
                            .iter()
                            .enumerate()
                            .filter(|(i, p)| !p.is_empty() && !stage_states.get(*i).is_some_and(|s| s.skipped))
                            .count();
                        let from_z = eval_mm(op.fields.get("from_z")).unwrap_or(1.0);
                        let is_finish = op_z_bot.abs() <= 0.05 && (from_z - op_z_bot) <= 0.6;
                        if active_stages > 1 && is_finish && !warned_split_face {
                            warned_split_face = true;
                            report.add_warning(
                                "CNC-M20",
                                "split_finish_pass_advisory",
                                format!(
                                    "Finish face_mill ({from_z:.2}mm -> {op_z_bot:.2}mm) is split across {active_stages} workholding stages with {:.1}mm blend overlap; verify flatness tolerance or use sub-flush clamping for an unbroken finish skim.",
                                    cfg.blend_overlap_mm
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                None,
                            );
                        }
                    }
                    active_face_plans.push((min_stage_to_z, plan));
                }
                "profile_outside" | "profile_inside" | "edge_break" => {
                    let cname = op.fields.get("contour").and_then(EvalVal::as_str);
                    let Some(cont) = cname.and_then(|n| prog.contours.get(n)) else {
                        continue;
                    };
                    let op_xsig = contour_transform_sig(&op.transform);
                    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                    let tr = tdia * 0.5;
                    let (inside, eff_off, leave_w) = if op.kind == "edge_break" {
                        let (ins, off) = edge_break_signed_offset(op, tool, cont);
                        (ins, off, 0.0)
                    } else {
                        let lw = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                        let ins = op.kind == "profile_inside";
                        let raw_off = if ins { -(tr + lw) } else { tr + lw };
                        let eoff = if contour_is_pre_offset(cont) { 0.0 } else { raw_off };
                        (ins, eoff, lw)
                    };
                    let rings = contour_paths(cont, eff_off, &op.transform, inside, cut_dir);
                    let mut active_stages: BTreeSet<usize> = BTreeSet::new();
                    let matching_milled: Vec<&ContourMilledStagePlan> = if op.kind == "edge_break" {
                        cname
                            .map(|cn| {
                                active_contour_milled
                                    .iter()
                                    .filter(|m| m.contour_name == cn && m.transform_sig == op_xsig)
                                    .collect()
                            })
                            .unwrap_or_default()
                    } else {
                        Vec::new()
                    };
                    let mut milled_stage_paths: Vec<Vec<ContourPath2D>> =
                        vec![Vec::new(); cfg.stages.len()];
                    for ring in &rings {
                        let prefer_whole = op.kind == "edge_break" || leave_w <= 1e-6;
                        let cplan = plan_contour_stages_with_milled(
                            cfg,
                            ring,
                            tool,
                            op_z_top,
                            op_z_bot,
                            0,
                            prefer_whole,
                            &active_face_plans,
                            eff_off,
                            &matching_milled,
                        );
                        if !cplan.uncovered_samples.is_empty() {
                            let (ux, uy) = cplan.uncovered_samples[0];
                            report.add_error(
                                "CNC-M17",
                                "incomplete_stage_coverage",
                                format!(
                                    "{} on contour '{}' ({tool_name}) is blocked by active clamps in ALL {} stages ({} blocked samples, first at X={ux:.1}mm, Y={uy:.1}mm).",
                                    op.kind,
                                    cname.unwrap_or(""),
                                    cfg.stages.len(),
                                    cplan.uncovered_samples.len()
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Shift a stage's clamps away from this contour zone or use interior clamping in Stage 2."),
                            );
                        } else {
                            let used: Vec<usize> = cplan
                                .stage_paths
                                .iter()
                                .enumerate()
                                .filter(|(_, p)| !p.is_empty())
                                .map(|(i, _)| i)
                                .collect();
                            for &u in &used {
                                active_stages.insert(u);
                            }
                            if used.len() > 1 && op.kind == "profile_outside" && leave_w <= 1e-6 && !warned_split_profile {
                                warned_split_profile = true;
                                report.add_warning(
                                    "CNC-M20",
                                    "split_finish_pass_advisory",
                                    format!(
                                        "Finish profile_outside on '{}' is split across {} workholding stages with {:.1}mm tangent blend overlap.",
                                        cname.unwrap_or(""),
                                        used.len(),
                                        cfg.blend_overlap_mm
                                    ),
                                    Some(op.span),
                                    Some(s_title),
                                    Some(st_title),
                                    None,
                                );
                            }
                        }
                        if op.kind != "edge_break" {
                            for (si, sp) in cplan.stage_paths.into_iter().enumerate() {
                                for (p, _) in sp {
                                    milled_stage_paths[si].push(p);
                                }
                            }
                        }
                    }
                    if op.kind != "edge_break"
                        && (op.kind != "profile_outside"
                            || op.fields.get("sides").and_then(EvalVal::as_str).unwrap_or("all") == "all")
                    {
                        if let Some(cn) = cname {
                            active_contour_milled.push(ContourMilledStagePlan {
                                contour_name: cn.to_string(),
                                transform_sig: op_xsig,
                                kind: MilledCoverageKind::Paths {
                                    offset: eff_off,
                                    stage_paths: milled_stage_paths,
                                },
                            });
                        }
                    }
                    if let Some(&last_s) = active_stages.iter().next_back() {
                        if let Some(cn) = cname {
                            if active_stages.len() == 1 || leave_w <= 1e-6 {
                                let entry = contour_min_stage.entry((cn.to_string(), op_xsig)).or_insert(0);
                                if last_s > *entry {
                                    *entry = last_s;
                                }
                            }
                        }
                        if op.kind == "profile_inside" {
                            if let Some(poly) = transformed_contour_polygon(cont, &op.transform) {
                                if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
                                    prior_necks.push(PriorNeckFeature {
                                        x_min: x0,
                                        x_max: x1,
                                        y_min: y0,
                                        y_max: y1,
                                        z_top: op_z_top,
                                        z_bot: op_z_bot,
                                        last_stage: last_s,
                                    });
                                    if op_z_top >= clamped_face_z - 0.5 && op_z_bot <= clamped_face_z - 0.1 {
                                        let split_filter = if active_stages.len() > 1 {
                                            Some((tool.clone(), op_z_bot, *active_stages.iter().next().unwrap_or(&0)))
                                        } else {
                                            None
                                        };
                                        cavities.push(MachinedCavity {
                                            label: format!("profile_inside '{}'", cname.unwrap_or("")),
                                            stage_idx: *active_stages.iter().next().unwrap_or(&0),
                                            split_filter,
                                            shape: MachinedCavityShape::Polygon {
                                                outer: poly,
                                                bbox: [x0, x1, y0, y1],
                                                islands: Vec::new(),
                                            },
                                        });
                                    }
                                }
                            }
                        }
                    }
                }
                "slot" => {
                    let rings = extract_slot_op_paths(prog, op, tool, cut_dir);
                    let cname = op
                        .fields
                        .get("contour")
                        .or_else(|| op.fields.get("boundary"))
                        .and_then(EvalVal::as_str);
                    let cname_disp = cname.unwrap_or("slot");
                    let op_xsig = contour_transform_sig(&op.transform);
                    let mut active_stages: BTreeSet<usize> = BTreeSet::new();
                    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                    let tr = tdia * 0.5;
                    let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                    let slot_off = if cname.and_then(|cn| prog.contours.get(cn)).is_some_and(contour_is_pre_offset) {
                        0.0
                    } else {
                        -(tr + leave_w)
                    };
                    let mut milled_stage_paths: Vec<Vec<ContourPath2D>> =
                        vec![Vec::new(); cfg.stages.len()];
                    for ring in &rings {
                        let cplan = plan_contour_stages(
                            cfg,
                            ring,
                            tool,
                            op_z_top,
                            op_z_bot,
                            0,
                            true,
                            &active_face_plans,
                        );
                        if !cplan.uncovered_samples.is_empty() {
                            let (ux, uy) = cplan.uncovered_samples[0];
                            report.add_error(
                                "CNC-M17",
                                "incomplete_stage_coverage",
                                format!(
                                    "slot '{}' ({tool_name}) is obstructed by active clamps in ALL {} workholding stages ({} blocked samples, first at X={ux:.1}mm, Y={uy:.1}mm).",
                                    cname_disp,
                                    cfg.stages.len(),
                                    cplan.uncovered_samples.len()
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Reposition one stage's clamps clear of this slot zone or add a 3rd workholding stage."),
                            );
                        } else {
                            for (i, p) in cplan.stage_paths.iter().enumerate() {
                                if !p.is_empty() {
                                    active_stages.insert(i);
                                }
                            }
                        }
                        for (si, sp) in cplan.stage_paths.into_iter().enumerate() {
                            for (p, _) in sp {
                                milled_stage_paths[si].push(p);
                            }
                        }
                    }
                    if let Some(&last_s) = active_stages.iter().next_back() {
                        if let Some(cn) = cname {
                            let entry = contour_min_stage.entry((cn.to_string(), op_xsig)).or_insert(0);
                            if last_s > *entry {
                                *entry = last_s;
                            }
                        }
                        let half_w = eval_mm(op.fields.get("width"))
                            .unwrap_or(tdia)
                            .max(tdia)
                            * 0.5;
                        let polylines: Vec<Vec<(f64, f64)>> =
                            rings.iter().map(contour_path_sample_points).collect();
                        let mut x0 = f64::INFINITY;
                        let mut x1 = f64::NEG_INFINITY;
                        let mut y0 = f64::INFINITY;
                        let mut y1 = f64::NEG_INFINITY;
                        for pl in &polylines {
                            for &(px, py) in pl {
                                x0 = x0.min(px - half_w);
                                x1 = x1.max(px + half_w);
                                y0 = y0.min(py - half_w);
                                y1 = y1.max(py + half_w);
                            }
                        }
                        if x0.is_finite() {
                            prior_necks.push(PriorNeckFeature {
                                x_min: x0,
                                x_max: x1,
                                y_min: y0,
                                y_max: y1,
                                z_top: op_z_top,
                                z_bot: op_z_bot,
                                last_stage: last_s,
                            });
                            if op_z_top >= clamped_face_z - 0.5 && op_z_bot <= clamped_face_z - 0.1 {
                                let split_filter = if active_stages.len() > 1 {
                                    Some((tool.clone(), op_z_bot, *active_stages.iter().next().unwrap_or(&0)))
                                } else {
                                    None
                                };
                                let shape = cname
                                    .and_then(|cn| prog.contours.get(cn))
                                    .and_then(|c| transformed_contour_polygon(c, &op.transform))
                                    .and_then(|poly| {
                                        let (px0, px1, py0, py1) = polygon_bounds(&poly)?;
                                        Some(MachinedCavityShape::Polygon {
                                            outer: poly,
                                            bbox: [px0, px1, py0, py1],
                                            islands: Vec::new(),
                                        })
                                    })
                                    .unwrap_or(MachinedCavityShape::SlotPaths {
                                        polylines,
                                        half_width: half_w,
                                        bbox: [x0, x1, y0, y1],
                                    });
                                cavities.push(MachinedCavity {
                                    label: format!("slot '{cname_disp}'"),
                                    stage_idx: *active_stages.iter().next().unwrap_or(&0),
                                    split_filter,
                                    shape,
                                });
                            }
                        }
                    }
                    if let Some(cn) = cname {
                        if prog.contours.contains_key(cn) {
                            active_contour_milled.push(ContourMilledStagePlan {
                                contour_name: cn.to_string(),
                                transform_sig: op_xsig,
                                kind: MilledCoverageKind::Paths {
                                    offset: slot_off,
                                    stage_paths: milled_stage_paths,
                                },
                            });
                        }
                    }
                }
                "pocket" | "rest_pocket" => {
                    let bname = op
                        .fields
                        .get("boundary")
                        .or_else(|| op.fields.get("contour"))
                        .and_then(EvalVal::as_str);
                    let op_xsig = contour_transform_sig(&op.transform);
                    let pplan = plan_pocket_stages(
                        prog,
                        op,
                        cfg,
                        tool,
                        cut_dir,
                        0,
                        &active_face_plans,
                    );
                    if !pplan.uncovered_samples.is_empty() {
                        let (ux, uy) = pplan.uncovered_samples[0];
                        report.add_error(
                            "CNC-M17",
                            "incomplete_stage_coverage",
                            format!(
                                "{} '{}' ({tool_name}) cannot achieve 100% coverage across {} workholding stages: {} sample point(s) remain blocked by active clamps in ALL stages (first at X={ux:.1}mm, Y={uy:.1}mm).",
                                op.kind,
                                bname.unwrap_or(""),
                                cfg.stages.len(),
                                pplan.uncovered_samples.len()
                            ),
                            Some(op.span),
                            Some(s_title),
                            Some(st_title),
                            Some("Reposition one stage's clamps so the union of clear stage regions covers 100% of this pocket/slot, or add a 3rd workholding stage."),
                        );
                    } else {
                        let active_vec: Vec<usize> = match &pplan.kind {
                            PocketSplitKind::Atomic(s) => vec![*s],
                            PocketSplitKind::NarrowSlot { stage_segs, .. } => stage_segs
                                .iter()
                                .enumerate()
                                .filter(|(_, segs)| !segs.is_empty())
                                .map(|(i, _)| i)
                                .collect(),
                            PocketSplitKind::General2D { stage_regions } => stage_regions
                                .iter()
                                .enumerate()
                                .filter(|(_, reg)| {
                                    !reg.raster_segs.is_empty()
                                        || !reg.wall_paths.is_empty()
                                        || !reg.island_paths.is_empty()
                                })
                                .map(|(i, _)| i)
                                .collect(),
                        };
                        if let Some(&last_s) = active_vec.last() {
                            if let Some(bn) = bname {
                                let entry = contour_min_stage.entry((bn.to_string(), op_xsig)).or_insert(0);
                                if last_s > *entry {
                                    *entry = last_s;
                                }
                                if let Some(cont) = prog.contours.get(bn) {
                                    if let Some(poly) = transformed_contour_polygon(cont, &op.transform) {
                                        if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
                                            prior_necks.push(PriorNeckFeature {
                                                x_min: x0,
                                                x_max: x1,
                                                y_min: y0,
                                                y_max: y1,
                                                z_top: op_z_top,
                                                z_bot: op_z_bot,
                                                last_stage: last_s,
                                            });
                                            if op_z_top >= clamped_face_z - 0.5 && op_z_bot <= clamped_face_z - 0.1 {
                                                let mut islands = Vec::new();
                                                if let Some(EvalVal::List(isl_list)) = op.fields.get("islands") {
                                                    for iv in isl_list {
                                                        if let Some(iname) = iv.as_str() {
                                                            if let Some(ic) = prog.contours.get(iname) {
                                                                if let Some(ip) = transformed_contour_polygon(ic, &op.transform) {
                                                                    islands.push(ip);
                                                                }
                                                            }
                                                        }
                                                    }
                                                }
                                                let split_filter = if active_vec.len() > 1 {
                                                    Some((tool.clone(), op_z_bot, active_vec[0]))
                                                } else {
                                                    None
                                                };
                                                cavities.push(MachinedCavity {
                                                    label: format!("{} '{bn}'", op.kind),
                                                    stage_idx: active_vec[0],
                                                    split_filter,
                                                    shape: MachinedCavityShape::Polygon {
                                                        outer: poly,
                                                        bbox: [x0, x1, y0, y1],
                                                        islands,
                                                    },
                                                });
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if let Some(bn) = bname {
                        let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                        let tr = tdia * 0.5;
                        let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                        let off = if prog.contours.get(bn).is_some_and(contour_is_pre_offset) {
                            0.0
                        } else {
                            -(tr + leave_w)
                        };
                        match pplan.kind {
                            PocketSplitKind::Atomic(s_idx) => {
                                active_contour_milled.push(ContourMilledStagePlan {
                                    contour_name: bn.to_string(),
                                    transform_sig: op_xsig,
                                    kind: MilledCoverageKind::WholeAtStage(s_idx),
                                });
                            }
                            PocketSplitKind::NarrowSlot { axis, stage_segs } => {
                                active_contour_milled.push(ContourMilledStagePlan {
                                    contour_name: bn.to_string(),
                                    transform_sig: op_xsig,
                                    kind: MilledCoverageKind::NarrowSlot { axis, stage_segs },
                                });
                            }
                            PocketSplitKind::General2D { stage_regions } => {
                                let stage_paths: Vec<Vec<ContourPath2D>> = stage_regions
                                    .into_iter()
                                    .map(|reg| reg.wall_paths.into_iter().map(|(p, _)| p).collect())
                                    .collect();
                                active_contour_milled.push(ContourMilledStagePlan {
                                    contour_name: bn.to_string(),
                                    transform_sig: op_xsig,
                                    kind: MilledCoverageKind::Paths {
                                        offset: off,
                                        stage_paths,
                                    },
                                });
                            }
                        }
                    }
                }
                "level_rough" | "surface_finish" | "sampled_surface" | "raw_toolpath" => {
                    let spec = extract_3d_op_clearance_spec(
                        prog,
                        op,
                        tool,
                        sx,
                        sy,
                        retract_z,
                        op_z_bot,
                    );
                    if !spec.segments.is_empty() || !spec.points.is_empty() {
                        let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                        let tr = tdia * 0.5;
                        let mut min_s = spec
                            .points
                            .iter()
                            .map(|&(px, py)| required_face_stage(px, py, tr, op_z_top, &active_face_plans))
                            .max()
                            .unwrap_or(0);
                        let op_xsig = transform_sig_2d(&op.transform);
                        if let Some(ref cn) = spec.contour_name {
                            if let Some(&cs) = contour_min_stage.get(&(cn.clone(), op_xsig)) {
                                min_s = min_s.max(cs);
                            }
                        }
                        let chosen = (min_s..cfg.stages.len()).find(|&s| {
                            is_3d_op_clear_in_stage(
                                &spec,
                                &cfg.stages[s],
                                tool,
                                cfg.clamp_clearance_mm,
                            )
                        });
                        if let Some(s_idx) = chosen {
                            if let Some(ref cn) = spec.contour_name {
                                let entry = contour_min_stage.entry((cn.clone(), op_xsig)).or_insert(0);
                                if s_idx > *entry {
                                    *entry = s_idx;
                                }
                            }
                        } else {
                            report.add_error(
                                "CNC-M17",
                                "incomplete_stage_coverage",
                                format!(
                                    "Operation '{}' ({tool_name}) is blocked by active clamps in ALL eligible workholding stages.",
                                    op.kind
                                ),
                                Some(op.span),
                                Some(s_title),
                                Some(st_title),
                                Some("Reposition one stage's clamps clear of this 3D toolpath envelope or add a 3rd workholding stage."),
                            );
                        }
                    }
                }
                _ => {}
            }
        }
    }

    // 4. Stage k+1 clamping over Stage 0..k machined cavities proof (CNC-M23)
    validate_stage_clamps_over_cavities(
        cfg,
        &wp_bounds,
        &cavities,
        s_title,
        setup.span,
        report,
    );
}

// =============================================================================
// 5. AUTOMATIC MULTI-STAGE LOWERING PASS (DISTRIBUTES OPS ACROSS STAGES)
// =============================================================================

/// Distributes all multi-stage setups (`workholding.stages`) in `prog` into concrete
/// stage-ordered steps separated by automatic `clamp_swap` (`M00`) checkpoints carrying
/// exact `install_clamps` and `release_clamps` lists.
///
/// Single-stage setups without `workholding.stages` pass through untouched.
pub fn distribute_multistage_program(prog: &ExpandedProgram) -> ExpandedProgram {
    distribute_multistage_program_with_filter(prog, None, None)
}

/// Distributes all multi-stage setups (`workholding.stages`) in `prog` with optional single-stage
/// export (`only_stage`) or resume-from-stage (`resume_from_stage`) filtering.
///
/// Distribution ALWAYS plans all stages first so Stage 1B retains its exact uncovered regions and
/// never re-cuts Stage 1A's already-machined stock; filtering then emits only the requested stage(s).
pub fn distribute_multistage_program_with_filter(
    prog: &ExpandedProgram,
    only_stage: Option<&str>,
    resume_from_stage: Option<&str>,
) -> ExpandedProgram {
    let mut opts = crate::motion::Mill3PostOptions::default();
    opts.only_stage = only_stage.map(str::to_string);
    opts.resume_from_stage = resume_from_stage.map(str::to_string);
    distribute_multistage_program_with_options(prog, &opts)
}

/// Distributes all multi-stage setups (`workholding.stages`) in `prog` honoring both DSL
/// (`stage_z`, `stages:`, `skip_stages:`, `only_stage`, `resume_from_stage`) and runtime
/// `Mill3PostOptions` (`only_stage`, `resume_from_stage`, `stage_overrides`).
pub fn distribute_multistage_program_with_options(
    prog: &ExpandedProgram,
    mill3_post: &crate::motion::Mill3PostOptions,
) -> ExpandedProgram {
    let mut out = prog.clone();
    if out.flavor != "mill_3axis" {
        return out;
    }

    let only_stage = mill3_post.only_stage.as_deref();
    let resume_from_stage = mill3_post.resume_from_stage.as_deref();

    for setup in &mut out.setups {
        let Some(cfg) = extract_stage_config_for_setup(setup) else {
            continue;
        };
        let n_stages = cfg.stages.len();
        if n_stages == 0 {
            continue;
        }

        // Resolve optional runtime per-stage recovery overrides
        let mut recovery_map: HashMap<usize, crate::motion::StageRecoveryOverride> = HashMap::new();
        for ov in &mill3_post.stage_overrides {
            if let Some(idx) = resolve_stage_selector(&cfg, &ov.stage) {
                recovery_map.insert(idx, ov.clone());
            }
        }

        // Resolve optional stage filter (CLI/API options override DSL workholding fields)
        let dsl_only = setup.workholding.get("only_stage").and_then(|v| {
            v.as_str()
                .map(str::to_string)
                .or_else(|| v.as_qty().map(|q| format!("{}", q.value.round() as usize)))
        });
        let dsl_resume = setup.workholding.get("resume_from_stage").and_then(|v| {
            v.as_str()
                .map(str::to_string)
                .or_else(|| v.as_qty().map(|q| format!("{}", q.value.round() as usize)))
        });
        let eff_only = only_stage
            .filter(|s| !s.trim().is_empty())
            .map(str::to_string)
            .or(dsl_only);
        let eff_resume = resume_from_stage
            .filter(|s| !s.trim().is_empty())
            .map(str::to_string)
            .or(dsl_resume);

        let emitted_stages: Vec<usize> = if let Some(ref sel) = eff_only {
            if let Some(idx) = resolve_stage_selector(&cfg, sel) {
                vec![idx]
            } else {
                (0..n_stages).collect()
            }
        } else if let Some(ref sel) = eff_resume {
            if let Some(idx) = resolve_stage_selector(&cfg, sel) {
                (idx..n_stages).collect()
            } else {
                (0..n_stages).collect()
            }
        } else {
            (0..n_stages).collect()
        };
        let base_start_stage = emitted_stages.first().copied().unwrap_or(0);

        let (sx, sy) = effective_setup_stock_xy(prog, setup);
        let retract_z = eval_mm(setup.safety.get("retract_z")).unwrap_or(25.0);
        let cut_dir = setup
            .safety
            .get("cut_direction")
            .and_then(EvalVal::as_str)
            .unwrap_or("climb");

        // Pre-stage steps (e.g. `locate_datum` in Op 2 before any cutting)
        let mut pre_stage_ops: Vec<(String, Option<String>, ExpandedOp)> = Vec::new();
        // Per-stage ordered list of (step_title, optional_split_tag, op)
        let mut stage_buckets: Vec<Vec<(String, Option<String>, ExpandedOp)>> =
            vec![Vec::new(); n_stages];

        // Track per-stage initial & finished Z surfaces for voxel sim, compiler, hole_opt, CAD & certifier
        let mut setup_stage_initial_z: Vec<f64> = vec![0.0; n_stages];
        let mut setup_stage_finished_z: Vec<f64> = vec![0.0; n_stages];
        let mut setup_stage_face_skipped: Vec<bool> = vec![false; n_stages];
        let mut seen_first_face_mill = false;
        let mut first_face_meta: Option<(String, Option<EvalVal>, Option<EvalVal>, Option<EvalVal>)> = None;
        for (s_idx, rec) in &recovery_map {
            if let Some(az) = rec.already_at_z_mm {
                if rec.skip_facing || rec.skip_all_ops {
                    setup_stage_initial_z[*s_idx] = az;
                    setup_stage_finished_z[*s_idx] = az;
                    setup_stage_face_skipped[*s_idx] = true;
                }
            } else if let Some(fz) = rec.from_z_mm {
                setup_stage_initial_z[*s_idx] = fz;
            }
        }

        // Precedence trackers so intra-hole, intra-contour, neck-slot, and face-readiness ordering is strictly preserved
        let mut hole_min_stage: HashMap<(i64, i64), usize> = HashMap::new();
        let mut contour_min_stage: HashMap<(String, [i64; 7]), usize> = HashMap::new();
        let mut prior_necks: Vec<PriorNeckFeature> = Vec::new();
        let mut tool_last_stage: HashMap<String, usize> = HashMap::new();
        let mut active_face_plans: Vec<(f64, FaceMillStagePlan)> = Vec::new();
        let mut active_contour_milled: Vec<ContourMilledStagePlan> = Vec::new();
        let mut prev_op_stages: Vec<usize> = vec![0];
        let mut recovery_notes: Vec<String> = Vec::new();

        let hole_key = |x: f64, y: f64| -> (i64, i64) { ((x * 100.0).round() as i64, (y * 100.0).round() as i64) };
        let transform_sig = contour_transform_sig;
        let inject_stage_local_top_z = |sop: &mut ExpandedOp,
                                        s_idx: usize,
                                        face_plans: &[(f64, FaceMillStagePlan)]| {
            let Some(local_z) = stage_finished_top_z(s_idx, face_plans) else {
                return;
            };
            sop.fields.insert(
                "_ms_local_top_z".into(),
                EvalVal::Qty(Quantity::new(local_z, Dimension::Length)),
            );
            let is_auto_z = sop
                .fields
                .get("_auto_z_top")
                .and_then(EvalVal::as_bool)
                .unwrap_or(false);
            if (!sop.fields.contains_key("z_top") && !sop.fields.contains_key("z_face")) || is_auto_z {
                let distinct_to_z = face_plans.iter().any(|(_, p)| {
                    p.stage_z_states
                        .first()
                        .is_some_and(|first| {
                            p.stage_z_states
                                .iter()
                                .any(|s| (s.finished_z - first.finished_z).abs() > 1e-4)
                        })
                });
                if local_z < -1e-4 || (distinct_to_z && local_z.abs() > 1e-4) {
                    let z_bot_ok = eval_mm(sop.fields.get("z_bottom"))
                        .map_or(true, |zb| local_z > zb + 0.05);
                    if z_bot_ok {
                        let key = if sop.fields.contains_key("z_face") && !sop.fields.contains_key("z_top") {
                            "z_face"
                        } else {
                            "z_top"
                        };
                        sop.fields.insert(
                            key.into(),
                            EvalVal::Qty(Quantity::new(local_z, Dimension::Length)),
                        );
                    }
                }
            }
        };

        let mut seen_any_cut = false;

        for step in &setup.steps {
            let step_start_lens: Vec<usize> = stage_buckets.iter().map(Vec::len).collect();
            let mut step_total_holes = 0usize;
            let mut step_stage_holes: Vec<usize> = vec![0; n_stages];
            let mut step_work_stages: BTreeSet<usize> = BTreeSet::new();

            for op in &step.ops {
                if matches!(op.kind.as_str(), "locate_datum" | "datum_pickup" | "reclamp") && !seen_any_cut {
                    pre_stage_ops.push((step.title.clone(), None, op.clone()));
                    continue;
                }
                if op.kind == "clamp_swap" {
                    // Explicit manual clamp_swap ignored inside auto-staged setup
                    continue;
                }

                // Resolve per-op / per-step stage filter + runtime skip_all_ops overrides
                let (mut stage_filter, _) = parse_op_stage_filter(op, &cfg);
                for (&s_idx, rec) in &recovery_map {
                    if rec.skip_all_ops {
                        stage_filter.apply_skip_all_override(&cfg, s_idx);
                    }
                }

                if op.kind == "check_tool" {
                    let tname = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("");
                    let used_stages: Vec<usize> = (0..n_stages)
                        .filter(|&s| {
                            stage_buckets[s].iter().any(|(_, _, prev_op)| {
                                prev_op.kind != "check_tool"
                                    && prev_op.fields.get("tool").and_then(EvalVal::as_str) == Some(tname)
                            })
                        })
                        .collect();
                    let target_stages: Vec<usize> = if let Some(s) =
                        op.fields.get("stage").and_then(EvalVal::as_str)
                    {
                        let sl = s.trim().to_ascii_lowercase();
                        if sl == "all" {
                            used_stages
                        } else if sl == "first" {
                            used_stages.first().copied().into_iter().collect()
                        } else if sl == "last" {
                            used_stages
                                .last()
                                .copied()
                                .or_else(|| tool_last_stage.get(tname).copied())
                                .map(|idx| idx.min(n_stages - 1))
                                .into_iter()
                                .collect()
                        } else if let Some(idx) = resolve_stage_selector(&cfg, s) {
                            vec![idx]
                        } else {
                            used_stages
                        }
                    } else if let Some(q) = op.fields.get("stage").and_then(EvalVal::as_qty) {
                        let idx = (q.value.round() as usize).saturating_sub(1).min(n_stages - 1);
                        vec![idx]
                    } else {
                        // Default: emit ONLY in stages where this tool actually cut!
                        used_stages
                    };
                    for s in target_stages {
                        if stage_filter.allowed.get(s).copied().unwrap_or(true) {
                            stage_buckets[s].push((step.title.clone(), None, op.clone()));
                        }
                    }
                    continue;
                }
                if op.kind == "optional_stop" {
                    let target_stages: Vec<usize> = if let Some(s) =
                        op.fields.get("stage").and_then(EvalVal::as_str)
                    {
                        let sl = s.trim().to_ascii_lowercase();
                        if sl == "all" {
                            (0..n_stages).collect()
                        } else if sl == "first" {
                            vec![0]
                        } else if sl == "last" {
                            vec![n_stages - 1]
                        } else if let Some(idx) = resolve_stage_selector(&cfg, s) {
                            vec![idx]
                        } else {
                            prev_op_stages.clone()
                        }
                    } else if let Some(q) = op.fields.get("stage").and_then(EvalVal::as_qty) {
                        let idx = (q.value.round() as usize).saturating_sub(1).min(n_stages - 1);
                        vec![idx]
                    } else {
                        prev_op_stages.clone()
                    };
                    for s in target_stages {
                        if stage_filter.allowed.get(s).copied().unwrap_or(true) {
                            stage_buckets[s].push((step.title.clone(), None, op.clone()));
                        }
                    }
                    continue;
                }
                if op.kind == "dwell" {
                    if let Some(s) = (0..n_stages).find(|&i| stage_filter.allowed[i]) {
                        stage_buckets[s].push((step.title.clone(), None, op.clone()));
                    }
                    continue;
                }
                if op.kind == "probe_adjust" {
                    seen_any_cut = true;
                    let info = resolve_probe_adjust_plan_info(
                        op,
                        prog,
                        &active_face_plans,
                        &contour_min_stage,
                        &hole_min_stage,
                    );
                    let chosen = if !info.points.is_empty() {
                        (info.min_stage..n_stages)
                            .find(|&s| {
                                stage_filter.allowed[s]
                                    && info.check_tools.iter().all(|ct| {
                                        info.points.iter().all(|&(px, py)| {
                                            point_clear_of_stage(
                                                px,
                                                py,
                                                &cfg.stages[s],
                                                ct,
                                                info.z_depth,
                                                cfg.clamp_clearance_mm,
                                            )
                                        })
                                    })
                            })
                            .or_else(|| {
                                if stage_filter.is_filtered {
                                    None
                                } else {
                                    Some(info.min_stage.min(n_stages - 1))
                                }
                            })
                    } else if stage_filter.is_filtered {
                        (info.min_stage..n_stages).find(|&s| stage_filter.allowed[s])
                    } else {
                        Some(info.min_stage.min(n_stages - 1))
                    };
                    if let Some(s) = chosen {
                        let mut sop = op.clone();
                        inject_stage_local_top_z(&mut sop, s, &active_face_plans);
                        stage_buckets[s].push((step.title.clone(), None, sop));
                        if let Some(ctn) = info.cut_tool_name {
                            tool_last_stage.insert(ctn, s);
                        }
                        step_work_stages.insert(s);
                        prev_op_stages = vec![s];
                    }
                    continue;
                }

                seen_any_cut = true;
                let tool_name = op.fields.get("tool").and_then(EvalVal::as_str).unwrap_or("").to_string();
                let Some(tool) = prog.tools.get(&tool_name) else {
                    if let Some(s) = (0..n_stages).find(|&i| stage_filter.allowed[i]) {
                        stage_buckets[s].push((step.title.clone(), None, op.clone()));
                    }
                    continue;
                };
                let op_z_top = op_top_z(op);
                let op_z_bot = op_bottom_z(op, tool);
                let prev_lens: Vec<usize> = stage_buckets.iter().map(Vec::len).collect();

                match op.kind.as_str() {
                    "face_mill" => {
                        let (stage_z_map, _) = parse_face_mill_stage_z(op, &cfg);
                        let stage_states = resolve_face_mill_stage_states(
                            op,
                            &cfg,
                            &stage_z_map,
                            &stage_filter,
                            &recovery_map,
                        );
                        let min_stage_to_z = stage_states
                            .iter()
                            .map(|s| s.finished_z)
                            .fold(op_z_bot, f64::min);
                        let bounds = face_mill_boundary_bounds(prog, op, cut_dir);
                        let layout = compute_face_mill_pass_layout_in_bounds(op, tool, sx, sy, cut_dir, bounds);
                        let mut plan = plan_face_mill_stages_in_bounds(
                            &cfg,
                            sx,
                            sy,
                            tool,
                            min_stage_to_z,
                            &layout.pass_ys,
                            layout.ae_each,
                            layout.x_left,
                            layout.x_right,
                            layout.is_one_way,
                            cut_dir,
                            bounds,
                        );
                        plan.stage_z_states = stage_states.clone();

                        // Record per-stage initial & finished surface Z for downstream sim/compiler/certifier
                        if !seen_first_face_mill {
                            seen_first_face_mill = true;
                            first_face_meta = Some((
                                tool_name.clone(),
                                op.fields.get("step_over").cloned(),
                                op.fields.get("pattern").cloned(),
                                op.fields
                                    .get("boundary")
                                    .or_else(|| op.fields.get("contour"))
                                    .cloned(),
                            ));
                            for (i, st_state) in stage_states.iter().enumerate() {
                                setup_stage_initial_z[i] = st_state.initial_z;
                                setup_stage_finished_z[i] = st_state.finished_z;
                                setup_stage_face_skipped[i] = st_state.skipped;
                            }
                        } else {
                            for (i, st_state) in stage_states.iter().enumerate() {
                                setup_stage_finished_z[i] = setup_stage_finished_z[i].min(st_state.finished_z);
                                if st_state.initial_z > setup_stage_initial_z[i] {
                                    setup_stage_initial_z[i] = st_state.initial_z;
                                }
                            }
                        }

                        for (i, st_state) in stage_states.iter().enumerate() {
                            if st_state.skipped {
                                let note = format!(
                                    "SKIP FACE {} (AT Z{:.2})",
                                    cfg.stages[i].name, st_state.initial_z
                                );
                                if !recovery_notes.contains(&note) {
                                    recovery_notes.push(note);
                                }
                            }
                        }

                        // Emit ONLY non-skipped stages with actual passes (no empty no-op buckets or tool changes!)
                        let active_indices: Vec<usize> = plan
                            .stage_passes
                            .iter()
                            .enumerate()
                            .filter(|(i, p)| {
                                !p.is_empty()
                                    && !stage_states.get(*i).is_some_and(|s| s.skipped)
                            })
                            .map(|(i, _)| i)
                            .collect();
                        let last_active = active_indices.last().copied().unwrap_or(0);

                        for s_idx in active_indices {
                            let st_state = stage_states[s_idx];
                            let mut sop = op.clone();
                            sop.fields.insert(
                                "from_z".into(),
                                EvalVal::Qty(Quantity::new(st_state.initial_z, Dimension::Length)),
                            );
                            sop.fields.insert(
                                "to_z".into(),
                                EvalVal::Qty(Quantity::new(st_state.finished_z, Dimension::Length)),
                            );
                            if let Some(sd) = st_state.step_down {
                                sop.fields.insert(
                                    "step_down".into(),
                                    EvalVal::Qty(Quantity::new(sd, Dimension::Length)),
                                );
                            }
                            sop.fields.insert(
                                "_ms_plan_to_z".into(),
                                EvalVal::Qty(Quantity::new(min_stage_to_z, Dimension::Length)),
                            );
                            sop.fields.insert(
                                "_ms_stage_index".into(),
                                EvalVal::Qty(Quantity::new(s_idx as f64, Dimension::Count)),
                            );
                            sop.fields.insert("_ms_stage_mode".into(), EvalVal::Str("split".into()));
                            sop.fields
                                .insert("_ms_emit_cad".into(), EvalVal::Bool(s_idx == last_active));
                            stage_buckets[s_idx].push((step.title.clone(), None, sop));
                            tool_last_stage.insert(tool_name.clone(), s_idx);
                        }
                        active_face_plans.push((min_stage_to_z, plan));
                    }

                    "engrave" => {
                        let pts: Vec<(f64, f64)> = crate::engrave_tslot::engrave_strokes_world(op, prog)
                            .map(|(_, lay)| lay.strokes.into_iter().flat_map(|s| s.points).collect())
                            .unwrap_or_default();
                        let req_face_s = pts
                            .iter()
                            .map(|&(px, py)| required_face_stage(px, py, 1.0, op_z_top, &active_face_plans))
                            .max()
                            .unwrap_or(0);
                        let chosen = (req_face_s..n_stages)
                            .find(|&s| {
                                stage_filter.allowed[s]
                                    && pts.iter().all(|&(px, py)| {
                                        point_clear_of_stage(px, py, &cfg.stages[s], tool, op_z_bot, cfg.clamp_clearance_mm)
                                    })
                            })
                            .or_else(|| {
                                if stage_filter.is_filtered {
                                    None
                                } else {
                                    Some(req_face_s.min(n_stages - 1))
                                }
                            });
                        if let Some(s) = chosen {
                            let mut sop = op.clone();
                            inject_stage_local_top_z(&mut sop, s, &active_face_plans);
                            stage_buckets[s].push((step.title.clone(), None, sop));
                            tool_last_stage.insert(tool_name.clone(), s);
                        }
                    }

                    "t_slot" => {
                        let pts = crate::engrave_tslot::tslot_sample_points_world(op, prog, Some(tool));
                        let min_s = tslot_prerequisite_stage(
                            op,
                            prog,
                            tool,
                            &pts,
                            op_z_top,
                            &active_face_plans,
                            &contour_min_stage,
                            &hole_min_stage,
                            &prior_necks,
                        );
                        let extra_lat = tslot_extra_lateral_clearance(op, prog, tool);
                        let chosen = (min_s..n_stages)
                            .find(|&s| {
                                stage_filter.allowed[s]
                                    && pts.iter().all(|&(px, py)| {
                                        point_clear_of_stage(
                                            px,
                                            py,
                                            &cfg.stages[s],
                                            tool,
                                            op_z_bot,
                                            cfg.clamp_clearance_mm + extra_lat,
                                        )
                                    })
                            })
                            .or_else(|| {
                                if stage_filter.is_filtered {
                                    None
                                } else {
                                    Some(min_s.min(n_stages - 1))
                                }
                            });
                        if let Some(s) = chosen {
                            let mut sop = op.clone();
                            inject_stage_local_top_z(&mut sop, s, &active_face_plans);
                            stage_buckets[s].push((step.title.clone(), None, sop));
                            tool_last_stage.insert(tool_name.clone(), s);
                        }
                    }

                    "spot_drill" | "drill" | "countersink" | "ream" | "bore" | "circle_mill" | "tap" | "thread_mill" => {
                        let pts = resolve_op_points(op, prog);
                        step_total_holes += pts.len();
                        let (hole_r, orbit_r) = hole_op_footprint_and_orbit(op, tool, &prog.material);
                        let mut per_stage: Vec<Vec<(f64, f64)>> = vec![Vec::new(); n_stages];
                        for (px, py) in pts {
                            let hk = hole_key(px, py);
                            let face_req = required_face_stage(px, py, hole_r, op_z_top, &active_face_plans);
                            let min_s = hole_min_stage.get(&hk).copied().unwrap_or(0).max(face_req);
                            let chosen = (min_s..n_stages)
                                .find(|&s| {
                                    stage_filter.allowed[s]
                                        && point_clear_of_stage(px, py, &cfg.stages[s], tool, op_z_bot, cfg.clamp_clearance_mm + orbit_r)
                                })
                                .or_else(|| {
                                    if stage_filter.is_filtered {
                                        None
                                    } else {
                                        Some(min_s.min(n_stages - 1))
                                    }
                                });
                            if let Some(s) = chosen {
                                per_stage[s].push((px, py));
                                let entry = hole_min_stage.entry(hk).or_insert(0);
                                if s > *entry {
                                    *entry = s;
                                }
                            }
                        }

                        for (s_idx, spts) in per_stage.into_iter().enumerate() {
                            if spts.is_empty() {
                                continue;
                            }
                            step_stage_holes[s_idx] += spts.len();
                            let mut sop = op.clone();
                            // Replace `at` with concrete already-transformed stage points and reset transform to identity
                            let ev_pts: Vec<EvalVal> = spts
                                .into_iter()
                                .map(|(x, y)| {
                                    EvalVal::Tuple(vec![
                                        EvalVal::Qty(Quantity::new(x, Dimension::Length)),
                                        EvalVal::Qty(Quantity::new(y, Dimension::Length)),
                                    ])
                                })
                                .collect();
                            sop.fields.insert("at".into(), EvalVal::List(ev_pts));
                            sop.transform = Default::default();
                            inject_stage_local_top_z(&mut sop, s_idx, &active_face_plans);
                            stage_buckets[s_idx].push((step.title.clone(), None, sop));
                            tool_last_stage.insert(tool_name.clone(), s_idx);
                        }
                    }

                    "profile_outside" | "profile_inside" | "edge_break" => {
                        let cname = op.fields.get("contour").and_then(EvalVal::as_str);
                        let Some(cont) = cname.and_then(|n| prog.contours.get(n)) else {
                            if let Some(s) = (0..n_stages).find(|&i| stage_filter.allowed[i]) {
                                stage_buckets[s].push((step.title.clone(), None, op.clone()));
                            }
                            continue;
                        };
                        let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                        let tr = tdia * 0.5;
                        let (inside, eff_off, leave_w) = if op.kind == "edge_break" {
                            let (ins, off) = edge_break_signed_offset(op, tool, cont);
                            (ins, off, 0.0)
                        } else {
                            let lw = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                            let ins = op.kind == "profile_inside";
                            let raw_off = if ins { -(tr + lw) } else { tr + lw };
                            let eoff = if contour_is_pre_offset(cont) { 0.0 } else { raw_off };
                            (ins, eoff, lw)
                        };
                        let rings = contour_paths(cont, eff_off, &op.transform, inside, cut_dir);

                        // Respect prior hole/contour dependencies (e.g. drill -> profile_inside -> edge_break)
                        let op_xsig = transform_sig(&op.transform);
                        let mut min_s = cname
                            .and_then(|n| contour_min_stage.get(&(n.to_string(), op_xsig)).copied())
                            .unwrap_or(0);
                        // Also check if this contour is a circle centered on a previously drilled hole!
                        if let Some(item) = cont.items.first() {
                            if item.kind == "circle" {
                                if let Some(EvalVal::Tuple(cxy)) = item.fields.get("center") {
                                    if let (Some(cx), Some(cy)) = (eval_mm(cxy.first()), eval_mm(cxy.get(1))) {
                                        let (tx, ty) = op.transform.apply_xy(cx, cy);
                                        if let Some(&hs) = hole_min_stage.get(&hole_key(tx, ty)) {
                                            min_s = min_s.max(hs);
                                        }
                                    }
                                }
                            }
                        }

                        let matching_milled: Vec<&ContourMilledStagePlan> = if op.kind == "edge_break" {
                            cname
                                .map(|cn| {
                                    active_contour_milled
                                        .iter()
                                        .filter(|m| m.contour_name == cn && m.transform_sig == op_xsig)
                                        .collect()
                                })
                                .unwrap_or_default()
                        } else {
                            Vec::new()
                        };

                        // If explicitly stage-filtered and single ring fits atomically in an allowed stage, run it there!
                        let filtered_atomic = if stage_filter.is_filtered && rings.len() == 1 {
                            (min_s..n_stages)
                                .find(|&s| {
                                    stage_filter.allowed[s]
                                        && contour_path_clear_in_stage_with_milled(
                                            &rings[0],
                                            &cfg.stages[s],
                                            tool,
                                            op_z_top,
                                            op_z_bot,
                                            cfg.clamp_clearance_mm,
                                            &active_face_plans,
                                            eff_off,
                                            &matching_milled,
                                        )
                                })
                                .or_else(|| {
                                    if min_s > 0 {
                                        (0..min_s).find(|&s| {
                                            stage_filter.allowed[s]
                                                && contour_path_clear_in_stage_with_milled(
                                                    &rings[0],
                                                    &cfg.stages[s],
                                                    tool,
                                                    op_z_top,
                                                    op_z_bot,
                                                    cfg.clamp_clearance_mm,
                                                    &active_face_plans,
                                                    eff_off,
                                                    &matching_milled,
                                                )
                                        })
                                    } else {
                                        None
                                    }
                                })
                        } else {
                            None
                        };

                        let prefer_whole = op.kind == "edge_break" || leave_w <= 1e-6;
                        // Determine effective min_stage: try `min_s` first so unbroken finish/chamfer
                        // passes run after prior split roughing whenever possible; if `min_s > 0`
                        // leaves uncovered samples (e.g. a split `profile_inside` right after a split
                        // `pocket`), fall back to stage 0 so each stage roughs then finishes its zone!
                        let plan_rings_for_min =
                            |start_s: usize| -> (BTreeSet<usize>, Option<usize>, bool, Vec<Vec<ContourPath2D>>) {
                                let mut stages_set: BTreeSet<usize> = BTreeSet::new();
                                let mut atomic: Option<usize> = None;
                                let mut any_uncov = false;
                                let mut per_stage_paths: Vec<Vec<ContourPath2D>> = vec![Vec::new(); n_stages];
                                if rings.len() == 1 {
                                    let cplan = plan_contour_stages_with_milled(
                                        &cfg,
                                        &rings[0],
                                        tool,
                                        op_z_top,
                                        op_z_bot,
                                        start_s,
                                        prefer_whole,
                                        &active_face_plans,
                                        eff_off,
                                        &matching_milled,
                                    );
                                    any_uncov = !cplan.uncovered_samples.is_empty();
                                    let used: Vec<usize> = cplan
                                        .stage_paths
                                        .iter()
                                        .enumerate()
                                        .filter(|(_, p)| !p.is_empty())
                                        .map(|(i, _)| i)
                                        .collect();
                                    if used.len() == 1
                                        && cplan.stage_paths[used[0]].len() == 1
                                        && cplan.stage_paths[used[0]][0].1
                                    {
                                        atomic = Some(used[0]);
                                    }
                                    for u in used {
                                        stages_set.insert(u);
                                    }
                                    for (si, sp) in cplan.stage_paths.into_iter().enumerate() {
                                        for (p, _) in sp {
                                            per_stage_paths[si].push(p);
                                        }
                                    }
                                } else {
                                    for ring in &rings {
                                        let cplan = plan_contour_stages_with_milled(
                                            &cfg,
                                            ring,
                                            tool,
                                            op_z_top,
                                            op_z_bot,
                                            start_s,
                                            prefer_whole,
                                            &active_face_plans,
                                            eff_off,
                                            &matching_milled,
                                        );
                                        if !cplan.uncovered_samples.is_empty() {
                                            any_uncov = true;
                                        }
                                        for (i, sp) in cplan.stage_paths.into_iter().enumerate() {
                                            if !sp.is_empty() {
                                                stages_set.insert(i);
                                            }
                                            for (p, _) in sp {
                                                per_stage_paths[i].push(p);
                                            }
                                        }
                                    }
                                }
                                (stages_set, atomic, any_uncov, per_stage_paths)
                            };

                        let (eff_min_s, active_stages, is_atomic_stage, milled_stage_paths) =
                            if let Some(s_idx) = filtered_atomic {
                                let mut set = BTreeSet::new();
                                set.insert(s_idx);
                                (min_s, set, Some(s_idx), vec![Vec::new(); n_stages])
                            } else {
                                let (s_try, a_try, uncov_try, mp_try) = plan_rings_for_min(min_s);
                                if uncov_try && min_s > 0 {
                                    let (s0, a0, _, mp0) = plan_rings_for_min(0);
                                    (0, s0, a0, mp0)
                                } else {
                                    (min_s, s_try, a_try, mp_try)
                                }
                            };

                        let record_milled = op.kind != "edge_break"
                            && (op.kind != "profile_outside"
                                || op.fields.get("sides").and_then(EvalVal::as_str).unwrap_or("all") == "all");

                        if let Some(s_idx) = is_atomic_stage {
                            if stage_filter.allowed[s_idx] {
                                // Runs completely intact as a single closed loop in `s_idx`!
                                let mut sop = op.clone();
                                sop.fields.insert(
                                    "_ms_stage_index".into(),
                                    EvalVal::Qty(Quantity::new(s_idx as f64, Dimension::Count)),
                                );
                                sop.fields.insert("_ms_stage_mode".into(), EvalVal::Str("full".into()));
                                sop.fields.insert("_ms_emit_cad".into(), EvalVal::Bool(true));
                                inject_stage_local_top_z(&mut sop, s_idx, &active_face_plans);
                                stage_buckets[s_idx].push((step.title.clone(), None, sop));
                                tool_last_stage.insert(tool_name.clone(), s_idx);
                                if let Some(cn) = cname {
                                    let entry = contour_min_stage.entry((cn.to_string(), op_xsig)).or_insert(0);
                                    if s_idx > *entry {
                                        *entry = s_idx;
                                    }
                                    if record_milled {
                                        active_contour_milled.push(ContourMilledStagePlan {
                                            contour_name: cn.to_string(),
                                            transform_sig: op_xsig,
                                            kind: MilledCoverageKind::WholeAtStage(s_idx),
                                        });
                                    }
                                }
                                if op.kind == "profile_inside" {
                                    if let Some(poly) = transformed_contour_polygon(cont, &op.transform) {
                                        if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
                                            prior_necks.push(PriorNeckFeature {
                                                x_min: x0,
                                                x_max: x1,
                                                y_min: y0,
                                                y_max: y1,
                                                z_top: op_z_top,
                                                z_bot: op_z_bot,
                                                last_stage: s_idx,
                                            });
                                        }
                                    }
                                }
                            }
                        } else {
                            let active_vec: Vec<usize> = active_stages
                                .into_iter()
                                .filter(|&s| stage_filter.allowed[s])
                                .collect();
                            let last_active = active_vec.last().copied().unwrap_or(0);
                            for s_idx in active_vec {
                                let mut sop = op.clone();
                                sop.fields.insert(
                                    "_ms_stage_index".into(),
                                    EvalVal::Qty(Quantity::new(s_idx as f64, Dimension::Count)),
                                );
                                sop.fields.insert(
                                    "_ms_min_stage".into(),
                                    EvalVal::Qty(Quantity::new(eff_min_s as f64, Dimension::Count)),
                                );
                                sop.fields.insert("_ms_stage_mode".into(), EvalVal::Str("split".into()));
                                sop.fields
                                    .insert("_ms_emit_cad".into(), EvalVal::Bool(s_idx == last_active));
                                inject_stage_local_top_z(&mut sop, s_idx, &active_face_plans);
                                stage_buckets[s_idx].push((step.title.clone(), None, sop));
                                tool_last_stage.insert(tool_name.clone(), s_idx);
                            }
                            if let Some(cn) = cname {
                                if leave_w <= 1e-6 && last_active > 0 {
                                    let entry = contour_min_stage.entry((cn.to_string(), op_xsig)).or_insert(0);
                                    if last_active > *entry {
                                        *entry = last_active;
                                    }
                                }
                                if record_milled {
                                    active_contour_milled.push(ContourMilledStagePlan {
                                        contour_name: cn.to_string(),
                                        transform_sig: op_xsig,
                                        kind: MilledCoverageKind::Paths {
                                            offset: eff_off,
                                            stage_paths: milled_stage_paths,
                                        },
                                    });
                                }
                            }
                            if op.kind == "profile_inside" {
                                if let Some(poly) = transformed_contour_polygon(cont, &op.transform) {
                                    if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
                                        prior_necks.push(PriorNeckFeature {
                                            x_min: x0,
                                            x_max: x1,
                                            y_min: y0,
                                            y_max: y1,
                                            z_top: op_z_top,
                                            z_bot: op_z_bot,
                                            last_stage: last_active,
                                        });
                                    }
                                }
                            }
                        }
                    }

                    "slot" => {
                        let bname = op
                            .fields
                            .get("contour")
                            .or_else(|| op.fields.get("boundary"))
                            .and_then(EvalVal::as_str);
                        let op_xsig = transform_sig(&op.transform);
                        let min_s = bname
                            .and_then(|n| contour_min_stage.get(&(n.to_string(), op_xsig)).copied())
                            .unwrap_or(0);
                        let rings = extract_slot_op_paths(prog, op, tool, cut_dir);
                        if rings.is_empty() {
                            if let Some(chosen) = (min_s..n_stages)
                                .find(|&s| stage_filter.allowed[s])
                                .or_else(|| if stage_filter.is_filtered { None } else { Some(min_s.min(n_stages - 1)) })
                            {
                                let mut sop = op.clone();
                                inject_stage_local_top_z(&mut sop, chosen, &active_face_plans);
                                stage_buckets[chosen].push((step.title.clone(), None, sop));
                                tool_last_stage.insert(tool_name.clone(), chosen);
                            }
                            continue;
                        }
                        let filtered_atomic = if stage_filter.is_filtered && rings.len() == 1 {
                            (min_s..n_stages)
                                .find(|&s| {
                                    stage_filter.allowed[s]
                                        && contour_path_clear_in_stage(
                                            &rings[0],
                                            &cfg.stages[s],
                                            tool,
                                            op_z_top,
                                            op_z_bot,
                                            cfg.clamp_clearance_mm,
                                            &active_face_plans,
                                        )
                                })
                                .or_else(|| {
                                    if min_s > 0 {
                                        (0..min_s).find(|&s| {
                                            stage_filter.allowed[s]
                                                && contour_path_clear_in_stage(
                                                    &rings[0],
                                                    &cfg.stages[s],
                                                    tool,
                                                    op_z_top,
                                                    op_z_bot,
                                                    cfg.clamp_clearance_mm,
                                                    &active_face_plans,
                                                )
                                        })
                                    } else {
                                        None
                                    }
                                })
                        } else {
                            None
                        };
                        let plan_slot_for_min =
                            |start_s: usize| -> (BTreeSet<usize>, Option<usize>, bool, Vec<Vec<ContourPath2D>>) {
                                let mut set = BTreeSet::new();
                                let mut atomic = None;
                                let mut any_uncov = false;
                                let mut per_stage_paths: Vec<Vec<ContourPath2D>> = vec![Vec::new(); n_stages];
                                for (ri, ring) in rings.iter().enumerate() {
                                    let cplan = plan_contour_stages(
                                        &cfg,
                                        ring,
                                        tool,
                                        op_z_top,
                                        op_z_bot,
                                        start_s,
                                        true,
                                        &active_face_plans,
                                    );
                                    if !cplan.uncovered_samples.is_empty() {
                                        any_uncov = true;
                                    }
                                    let used: Vec<usize> = cplan
                                        .stage_paths
                                        .iter()
                                        .enumerate()
                                        .filter(|(_, p)| !p.is_empty())
                                        .map(|(i, _)| i)
                                        .collect();
                                    if rings.len() == 1
                                        && ri == 0
                                        && used.len() == 1
                                        && cplan.stage_paths[used[0]].len() == 1
                                        && contour_path_clear_in_stage(
                                            ring,
                                            &cfg.stages[used[0]],
                                            tool,
                                            op_z_top,
                                            op_z_bot,
                                            cfg.clamp_clearance_mm,
                                            &active_face_plans,
                                        )
                                    {
                                        atomic = Some(used[0]);
                                    }
                                    for u in used {
                                        set.insert(u);
                                    }
                                    for (si, sp) in cplan.stage_paths.into_iter().enumerate() {
                                        for (p, _) in sp {
                                            per_stage_paths[si].push(p);
                                        }
                                    }
                                }
                                (set, atomic, any_uncov, per_stage_paths)
                            };
                        let (eff_min_s, active_stages, is_atomic, milled_stage_paths) =
                            if let Some(s_idx) = filtered_atomic {
                                let mut set = BTreeSet::new();
                                set.insert(s_idx);
                                (min_s, set, Some(s_idx), vec![Vec::new(); n_stages])
                            } else {
                                let (s_try, a_try, uncov_try, mp_try) = plan_slot_for_min(min_s);
                                if uncov_try && min_s > 0 {
                                    let (s0, a0, _, mp0) = plan_slot_for_min(0);
                                    (0, s0, a0, mp0)
                                } else {
                                    (min_s, s_try, a_try, mp_try)
                                }
                            };

                        let slot_last_stage: Option<usize> = if let Some(s_idx) = is_atomic {
                            if stage_filter.allowed[s_idx] {
                                let mut sop = op.clone();
                                inject_stage_local_top_z(&mut sop, s_idx, &active_face_plans);
                                stage_buckets[s_idx].push((step.title.clone(), None, sop));
                                tool_last_stage.insert(tool_name.clone(), s_idx);
                                if let Some(bn) = bname {
                                    let entry = contour_min_stage.entry((bn.to_string(), op_xsig)).or_insert(0);
                                    if s_idx > *entry {
                                        *entry = s_idx;
                                    }
                                    active_contour_milled.push(ContourMilledStagePlan {
                                        contour_name: bn.to_string(),
                                        transform_sig: op_xsig,
                                        kind: MilledCoverageKind::WholeAtStage(s_idx),
                                    });
                                }
                                Some(s_idx)
                            } else {
                                None
                            }
                        } else {
                            let active_vec: Vec<usize> = active_stages
                                .into_iter()
                                .filter(|&s| stage_filter.allowed[s])
                                .collect();
                            if active_vec.is_empty() {
                                if !stage_filter.is_filtered {
                                    let chosen = eff_min_s.min(n_stages - 1);
                                    let mut sop = op.clone();
                                    inject_stage_local_top_z(&mut sop, chosen, &active_face_plans);
                                    stage_buckets[chosen].push((step.title.clone(), None, sop));
                                    tool_last_stage.insert(tool_name.clone(), chosen);
                                    Some(chosen)
                                } else {
                                    None
                                }
                            } else {
                                let last_active = *active_vec.last().unwrap();
                                for s_idx in active_vec {
                                    let mut sop = op.clone();
                                    sop.fields.insert(
                                        "_ms_stage_index".into(),
                                        EvalVal::Qty(Quantity::new(s_idx as f64, Dimension::Count)),
                                    );
                                    sop.fields.insert(
                                        "_ms_min_stage".into(),
                                        EvalVal::Qty(Quantity::new(eff_min_s as f64, Dimension::Count)),
                                    );
                                    sop.fields.insert("_ms_stage_mode".into(), EvalVal::Str("split".into()));
                                    sop.fields
                                        .insert("_ms_emit_cad".into(), EvalVal::Bool(s_idx == last_active));
                                    inject_stage_local_top_z(&mut sop, s_idx, &active_face_plans);
                                    stage_buckets[s_idx].push((step.title.clone(), None, sop));
                                    tool_last_stage.insert(tool_name.clone(), s_idx);
                                }
                                if let Some(bn) = bname {
                                    let entry = contour_min_stage.entry((bn.to_string(), op_xsig)).or_insert(0);
                                    if last_active > *entry {
                                        *entry = last_active;
                                    }
                                    let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                                    let tr = tdia * 0.5;
                                    let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                                    let slot_off = if prog.contours.get(bn).is_some_and(contour_is_pre_offset) {
                                        0.0
                                    } else {
                                        -(tr + leave_w)
                                    };
                                    active_contour_milled.push(ContourMilledStagePlan {
                                        contour_name: bn.to_string(),
                                        transform_sig: op_xsig,
                                        kind: MilledCoverageKind::Paths {
                                            offset: slot_off,
                                            stage_paths: milled_stage_paths,
                                        },
                                    });
                                }
                                Some(last_active)
                            }
                        };
                        if let Some(slot_last_s) = slot_last_stage {
                            let tdia_s = eval_mm(tool.get("dia")).unwrap_or(10.0);
                            let half_w = eval_mm(op.fields.get("width")).unwrap_or(tdia_s).max(tdia_s) * 0.5;
                            let mut sx0 = f64::INFINITY;
                            let mut sx1 = f64::NEG_INFINITY;
                            let mut sy0 = f64::INFINITY;
                            let mut sy1 = f64::NEG_INFINITY;
                            for ring in &rings {
                                for (px, py) in contour_path_sample_points(ring) {
                                    sx0 = sx0.min(px - half_w);
                                    sx1 = sx1.max(px + half_w);
                                    sy0 = sy0.min(py - half_w);
                                    sy1 = sy1.max(py + half_w);
                                }
                            }
                            if sx0.is_finite() {
                                prior_necks.push(PriorNeckFeature {
                                    x_min: sx0,
                                    x_max: sx1,
                                    y_min: sy0,
                                    y_max: sy1,
                                    z_top: op_z_top,
                                    z_bot: op_z_bot,
                                    last_stage: slot_last_s,
                                });
                            }
                        }
                    }

                    "pocket" | "rest_pocket" => {
                        let bname = op
                            .fields
                            .get("boundary")
                            .or_else(|| op.fields.get("contour"))
                            .and_then(EvalVal::as_str);
                        let op_xsig = transform_sig(&op.transform);
                        let mut min_s = bname
                            .and_then(|n| contour_min_stage.get(&(n.to_string(), op_xsig)).copied())
                            .unwrap_or(0);
                        // Preserve pilot -> pocket ordering when a pilot sits at the contour center
                        if let Some(cont) = bname.and_then(|n| prog.contours.get(n)) {
                            if let Some(item) = cont.items.first() {
                                if let Some(EvalVal::Tuple(cxy)) = item.fields.get("center") {
                                    if let (Some(cx), Some(cy)) = (eval_mm(cxy.first()), eval_mm(cxy.get(1))) {
                                        let (tx, ty) = op.transform.apply_xy(cx, cy);
                                        if let Some(&hs) = hole_min_stage.get(&hole_key(tx, ty)) {
                                            min_s = min_s.max(hs);
                                        }
                                    }
                                }
                            }
                        }

                        // If explicitly stage-filtered and pocket fits atomically in an allowed stage, assign it there!
                        let filtered_atomic = if stage_filter.is_filtered {
                            (min_s..n_stages)
                                .find(|&s| {
                                    stage_filter.allowed[s]
                                        && pocket_clear_in_stage(
                                            prog,
                                            op,
                                            &cfg.stages[s],
                                            tool,
                                            cfg.clamp_clearance_mm,
                                        )
                                })
                                .or_else(|| {
                                    if min_s > 0 {
                                        (0..min_s).find(|&s| {
                                            stage_filter.allowed[s]
                                                && pocket_clear_in_stage(
                                                    prog,
                                                    op,
                                                    &cfg.stages[s],
                                                    tool,
                                                    cfg.clamp_clearance_mm,
                                                )
                                        })
                                    } else {
                                        None
                                    }
                                })
                        } else {
                            None
                        };

                        let pocket_last_stage: Option<usize> = if let Some(chosen) = filtered_atomic {
                            let mut sop = op.clone();
                            inject_stage_local_top_z(&mut sop, chosen, &active_face_plans);
                            stage_buckets[chosen].push((step.title.clone(), None, sop));
                            tool_last_stage.insert(tool_name.clone(), chosen);
                            if let Some(bn) = bname {
                                let entry = contour_min_stage.entry((bn.to_string(), op_xsig)).or_insert(0);
                                if chosen > *entry {
                                    *entry = chosen;
                                }
                                active_contour_milled.push(ContourMilledStagePlan {
                                    contour_name: bn.to_string(),
                                    transform_sig: op_xsig,
                                    kind: MilledCoverageKind::WholeAtStage(chosen),
                                });
                            }
                            Some(chosen)
                        } else {
                            let mut eff_min_s = min_s;
                            let mut pplan = plan_pocket_stages(
                                prog,
                                op,
                                &cfg,
                                tool,
                                cut_dir,
                                eff_min_s,
                                &active_face_plans,
                            );
                            if !pplan.uncovered_samples.is_empty() && eff_min_s > 0 {
                                eff_min_s = 0;
                                pplan = plan_pocket_stages(
                                    prog,
                                    op,
                                    &cfg,
                                    tool,
                                    cut_dir,
                                    0,
                                    &active_face_plans,
                                );
                            }

                            let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                            let tr = tdia * 0.5;
                            let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);

                            match pplan.kind {
                                PocketSplitKind::Atomic(chosen) => {
                                    if stage_filter.allowed[chosen] {
                                        let mut sop = op.clone();
                                        inject_stage_local_top_z(&mut sop, chosen, &active_face_plans);
                                        stage_buckets[chosen].push((step.title.clone(), None, sop));
                                        tool_last_stage.insert(tool_name.clone(), chosen);
                                        if let Some(bn) = bname {
                                            let entry = contour_min_stage.entry((bn.to_string(), op_xsig)).or_insert(0);
                                            if chosen > *entry {
                                                *entry = chosen;
                                            }
                                            active_contour_milled.push(ContourMilledStagePlan {
                                                contour_name: bn.to_string(),
                                                transform_sig: op_xsig,
                                                kind: MilledCoverageKind::WholeAtStage(chosen),
                                            });
                                        }
                                        Some(chosen)
                                    } else {
                                        None
                                    }
                                }
                                PocketSplitKind::NarrowSlot { axis, stage_segs } => {
                                    let active_vec: Vec<usize> = stage_segs
                                        .iter()
                                        .enumerate()
                                        .filter(|(i, segs)| !segs.is_empty() && stage_filter.allowed[*i])
                                        .map(|(i, _)| i)
                                        .collect();
                                    if active_vec.is_empty() {
                                        if !stage_filter.is_filtered {
                                            let chosen = eff_min_s.min(n_stages - 1);
                                            let mut sop = op.clone();
                                            inject_stage_local_top_z(&mut sop, chosen, &active_face_plans);
                                            stage_buckets[chosen].push((step.title.clone(), None, sop));
                                            tool_last_stage.insert(tool_name.clone(), chosen);
                                            Some(chosen)
                                        } else {
                                            None
                                        }
                                    } else {
                                        let last_active = *active_vec.last().unwrap();
                                        for s_idx in active_vec {
                                            let mut sop = op.clone();
                                            sop.fields.insert(
                                                "_ms_stage_index".into(),
                                                EvalVal::Qty(Quantity::new(s_idx as f64, Dimension::Count)),
                                            );
                                            sop.fields.insert(
                                                "_ms_min_stage".into(),
                                                EvalVal::Qty(Quantity::new(eff_min_s as f64, Dimension::Count)),
                                            );
                                            sop.fields.insert("_ms_stage_mode".into(), EvalVal::Str("split".into()));
                                            sop.fields.insert(
                                                "_ms_emit_cad".into(),
                                                EvalVal::Bool(s_idx == last_active),
                                            );
                                            inject_stage_local_top_z(&mut sop, s_idx, &active_face_plans);
                                            stage_buckets[s_idx].push((step.title.clone(), None, sop));
                                            tool_last_stage.insert(tool_name.clone(), s_idx);
                                        }
                                        if let Some(bn) = bname {
                                            let entry = contour_min_stage.entry((bn.to_string(), op_xsig)).or_insert(0);
                                            if last_active > *entry {
                                                *entry = last_active;
                                            }
                                            active_contour_milled.push(ContourMilledStagePlan {
                                                contour_name: bn.to_string(),
                                                transform_sig: op_xsig,
                                                kind: MilledCoverageKind::NarrowSlot { axis, stage_segs },
                                            });
                                        }
                                        Some(last_active)
                                    }
                                }
                                PocketSplitKind::General2D { stage_regions } => {
                                    let active_vec: Vec<usize> = stage_regions
                                        .iter()
                                        .enumerate()
                                        .filter(|(i, reg)| {
                                            stage_filter.allowed[*i]
                                                && (!reg.raster_segs.is_empty()
                                                    || !reg.wall_paths.is_empty()
                                                    || !reg.island_paths.is_empty())
                                        })
                                        .map(|(i, _)| i)
                                        .collect();
                                    if active_vec.is_empty() {
                                        if !stage_filter.is_filtered {
                                            let chosen = eff_min_s.min(n_stages - 1);
                                            let mut sop = op.clone();
                                            inject_stage_local_top_z(&mut sop, chosen, &active_face_plans);
                                            stage_buckets[chosen].push((step.title.clone(), None, sop));
                                            tool_last_stage.insert(tool_name.clone(), chosen);
                                            Some(chosen)
                                        } else {
                                            None
                                        }
                                    } else {
                                        let last_active = *active_vec.last().unwrap();
                                        for s_idx in active_vec {
                                            let mut sop = op.clone();
                                            sop.fields.insert(
                                                "_ms_stage_index".into(),
                                                EvalVal::Qty(Quantity::new(s_idx as f64, Dimension::Count)),
                                            );
                                            sop.fields.insert(
                                                "_ms_min_stage".into(),
                                                EvalVal::Qty(Quantity::new(eff_min_s as f64, Dimension::Count)),
                                            );
                                            sop.fields.insert("_ms_stage_mode".into(), EvalVal::Str("split".into()));
                                            sop.fields.insert(
                                                "_ms_emit_cad".into(),
                                                EvalVal::Bool(s_idx == last_active),
                                            );
                                            inject_stage_local_top_z(&mut sop, s_idx, &active_face_plans);
                                            stage_buckets[s_idx].push((step.title.clone(), None, sop));
                                            tool_last_stage.insert(tool_name.clone(), s_idx);
                                        }
                                        if let Some(bn) = bname {
                                            let entry = contour_min_stage.entry((bn.to_string(), op_xsig)).or_insert(0);
                                            if last_active > *entry {
                                                *entry = last_active;
                                            }
                                            let off = if prog.contours.get(bn).is_some_and(contour_is_pre_offset) {
                                                0.0
                                            } else {
                                                -(tr + leave_w)
                                            };
                                            let stage_paths: Vec<Vec<ContourPath2D>> = stage_regions
                                                .into_iter()
                                                .map(|reg| reg.wall_paths.into_iter().map(|(p, _)| p).collect())
                                                .collect();
                                            active_contour_milled.push(ContourMilledStagePlan {
                                                contour_name: bn.to_string(),
                                                transform_sig: op_xsig,
                                                kind: MilledCoverageKind::Paths {
                                                    offset: off,
                                                    stage_paths,
                                                },
                                            });
                                        }
                                        Some(last_active)
                                    }
                                }
                            }
                        };
                        if let Some(pocket_last_s) = pocket_last_stage {
                            if let Some(cont) = bname.and_then(|n| prog.contours.get(n)) {
                                if let Some(poly) = transformed_contour_polygon(cont, &op.transform) {
                                    if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
                                        prior_necks.push(PriorNeckFeature {
                                            x_min: x0,
                                            x_max: x1,
                                            y_min: y0,
                                            y_max: y1,
                                            z_top: op_z_top,
                                            z_bot: op_z_bot,
                                            last_stage: pocket_last_s,
                                        });
                                    }
                                }
                            }
                        }
                    }

                    "level_rough" | "surface_finish" | "sampled_surface" | "raw_toolpath" => {
                        let spec = extract_3d_op_clearance_spec(
                            prog,
                            op,
                            tool,
                            sx,
                            sy,
                            retract_z,
                            op_z_bot,
                        );
                        let tdia = eval_mm(tool.get("dia")).unwrap_or(10.0);
                        let tr = tdia * 0.5;
                        let mut min_s = spec
                            .points
                            .iter()
                            .map(|&(px, py)| required_face_stage(px, py, tr, op_z_top, &active_face_plans))
                            .max()
                            .unwrap_or(0);
                        let op_xsig = transform_sig(&op.transform);
                        if let Some(ref cn) = spec.contour_name {
                            if let Some(&cs) = contour_min_stage.get(&(cn.clone(), op_xsig)) {
                                min_s = min_s.max(cs);
                            }
                        }
                        let chosen = if !spec.segments.is_empty() || !spec.points.is_empty() {
                            (min_s..n_stages)
                                .find(|&s| {
                                    stage_filter.allowed[s]
                                        && is_3d_op_clear_in_stage(
                                            &spec,
                                            &cfg.stages[s],
                                            tool,
                                            cfg.clamp_clearance_mm,
                                        )
                                })
                                .or_else(|| {
                                    if stage_filter.is_filtered {
                                        None
                                    } else {
                                        Some(min_s.min(n_stages - 1))
                                    }
                                })
                        } else if stage_filter.is_filtered {
                            (min_s..n_stages).find(|&s| stage_filter.allowed[s])
                        } else {
                            Some(min_s.min(n_stages - 1))
                        };
                        if let Some(s) = chosen {
                            let mut sop = op.clone();
                            inject_stage_local_top_z(&mut sop, s, &active_face_plans);
                            stage_buckets[s].push((step.title.clone(), None, sop));
                            tool_last_stage.insert(tool_name.clone(), s);
                            if let Some(ref cn) = spec.contour_name {
                                let entry = contour_min_stage.entry((cn.clone(), op_xsig)).or_insert(0);
                                if s > *entry {
                                    *entry = s;
                                }
                            }
                        }
                    }

                    _ => {
                        if let Some(s) = (0..n_stages).find(|&i| stage_filter.allowed[i]) {
                            stage_buckets[s].push((step.title.clone(), None, op.clone()));
                            tool_last_stage.insert(tool_name.clone(), s);
                        }
                    }
                }
                let changed: Vec<usize> = (0..n_stages)
                    .filter(|&s| stage_buckets[s].len() > prev_lens[s])
                    .collect();
                if !changed.is_empty() {
                    for &s in &changed {
                        step_work_stages.insert(s);
                    }
                    prev_op_stages = changed;
                }
            }

            // Issue #40 Bug #5: Annotate steps that were actually split across multiple stages
            // with accurate stage subset info (hole counts and/or partial/remainder) placed right
            // in the stage prefix so 72-char G-code step comments never truncate or mislead!
            if step_work_stages.len() > 1 {
                let active_stages: Vec<usize> = step_work_stages.into_iter().collect();
                for (pos, &s_idx) in active_stages.iter().enumerate() {
                    let start_i = step_start_lens[s_idx];
                    if start_i >= stage_buckets[s_idx].len() {
                        continue;
                    }
                    let is_last = pos + 1 == active_stages.len();
                    let part_word = if is_last { "remainder" } else { "partial" };
                    let stage_has_milling = stage_buckets[s_idx][start_i..].iter().any(|(_, _, o)| {
                        matches!(
                            o.kind.as_str(),
                            "face_mill"
                                | "profile_outside"
                                | "profile_inside"
                                | "slot"
                                | "pocket"
                                | "rest_pocket"
                                | "edge_break"
                                | "engrave"
                                | "t_slot"
                        )
                    });
                    let tag = if step_total_holes > 0 && !stage_has_milling {
                        format!("{}/{} holes", step_stage_holes[s_idx], step_total_holes)
                    } else if step_total_holes > 0 && stage_has_milling {
                        format!("{}/{} holes + {}", step_stage_holes[s_idx], step_total_holes, part_word)
                    } else {
                        part_word.to_string()
                    };
                    for item in &mut stage_buckets[s_idx][start_i..] {
                        item.1 = Some(tag.clone());
                    }
                }
            }
        }

        // Skip completely empty stages (no unnecessary M00 clamp swaps when all ops in a stage are skipped!)
        let active_emitted_stages: Vec<usize> = emitted_stages
            .iter()
            .copied()
            .filter(|&s| !stage_buckets[s].is_empty())
            .collect();
        let effective_emitted: Vec<usize> = if active_emitted_stages.is_empty() {
            emitted_stages.clone()
        } else {
            active_emitted_stages
        };
        let start_stage = effective_emitted.first().copied().unwrap_or(base_start_stage);

        // Stages strictly earlier than `start_stage` already ran (e.g. resume_from_stage / all Stage 1A ops skipped)
        if start_stage > 0 && seen_first_face_mill {
            for s in 0..start_stage {
                setup_stage_initial_z[s] = setup_stage_finished_z[s];
                setup_stage_face_skipped[s] = true;
            }
        }

        // Populate `workholding["keep_out"]` and internal multi-stage metadata for compiler/sim/certifier
        let init_evals: Vec<EvalVal> = cfg.stages[start_stage]
            .clamps
            .iter()
            .map(|c| c.raw_eval.clone())
            .collect();
        setup
            .workholding
            .insert("keep_out".into(), EvalVal::List(init_evals));
        setup.workholding.insert(
            "_ms_start_stage".into(),
            EvalVal::Qty(Quantity::new(start_stage as f64, Dimension::Count)),
        );
        setup.workholding.insert(
            "_ms_emitted_stages".into(),
            EvalVal::List(
                effective_emitted
                    .iter()
                    .map(|&s| EvalVal::Qty(Quantity::new(s as f64, Dimension::Count)))
                    .collect(),
            ),
        );
        setup.workholding.insert(
            "_ms_stage_initial_z".into(),
            EvalVal::List(
                setup_stage_initial_z
                    .iter()
                    .map(|&z| EvalVal::Qty(Quantity::new(z, Dimension::Length)))
                    .collect(),
            ),
        );
        setup.workholding.insert(
            "_ms_stage_finished_z".into(),
            EvalVal::List(
                setup_stage_finished_z
                    .iter()
                    .map(|&z| EvalVal::Qty(Quantity::new(z, Dimension::Length)))
                    .collect(),
            ),
        );
        setup.workholding.insert(
            "_ms_stage_face_skipped".into(),
            EvalVal::List(
                setup_stage_face_skipped
                    .iter()
                    .map(|&b| EvalVal::Bool(b))
                    .collect(),
            ),
        );
        let max_init_z = setup_stage_initial_z.iter().copied().fold(0.0_f64, f64::max);
        setup.workholding.insert(
            "_ms_max_initial_stock_z".into(),
            EvalVal::Qty(Quantity::new(max_init_z, Dimension::Length)),
        );
        if let Some((tname, so, pat, bnd)) = first_face_meta {
            setup
                .workholding
                .insert("_ms_face_tool".into(), EvalVal::Str(tname));
            if let Some(v) = so {
                setup.workholding.insert("_ms_face_step_over".into(), v);
            }
            if let Some(v) = pat {
                setup.workholding.insert("_ms_face_pattern".into(), v);
            }
            if let Some(v) = bnd {
                setup.workholding.insert("_ms_face_boundary".into(), v);
            }
        }

        let mut header_notes = Vec::new();
        if emitted_stages.len() < n_stages {
            if eff_only.is_some() {
                header_notes.push(format!("SINGLE-STAGE EXPORT: {}", cfg.stages[start_stage].name));
            } else {
                header_notes.push(format!("RESUME FROM STAGE: {}", cfg.stages[start_stage].name));
            }
        }
        if !recovery_notes.is_empty() {
            header_notes.push(format!("RECOVERY: {}", recovery_notes.join(", ")));
        }
        if !header_notes.is_empty() {
            setup
                .workholding
                .insert("_ms_stage_filter_note".into(), EvalVal::Str(header_notes.join(" | ")));
        }

        // Rebuild `setup.steps` cleanly: pre-stage steps -> active Stage k -> auto clamp_swap -> ...
        let mut new_steps: Vec<ExpandedStep> = Vec::new();
        fn push_grouped_ops(
            new_steps: &mut Vec<ExpandedStep>,
            prefix: Option<&str>,
            ops: Vec<(String, Option<String>, ExpandedOp)>,
        ) {
            for (title, split_tag, mut op) in ops {
                let full_title = match (prefix, split_tag) {
                    (Some(p), Some(tag)) => format!("[{p} - {tag}] {title}"),
                    (Some(p), None) => format!("[{p}] {title}"),
                    (None, _) => title,
                };
                if let Some(last) = new_steps.last_mut() {
                    if last.title == full_title {
                        op.step_index = last.index;
                        op.step_title = full_title;
                        op.op_index = last.ops.len() + 1;
                        last.ops.push(op);
                        continue;
                    }
                }
                let st_idx = new_steps.len() + 1;
                op.step_index = st_idx;
                op.step_title = full_title.clone();
                op.op_index = 1;
                let span = op.span;
                let op_done = op
                    .fields
                    .get("_already_done")
                    .and_then(EvalVal::as_bool)
                    .unwrap_or(false);
                new_steps.push(ExpandedStep {
                    index: st_idx,
                    title: full_title,
                    order: None,
                    already_done: op_done,
                    ops: vec![op],
                    span,
                });
            }
        }

        push_grouped_ops(&mut new_steps, None, pre_stage_ops);

        for (emit_pos, &s_idx) in effective_emitted.iter().enumerate() {
            if emit_pos > 0 {
                let prev_s_idx = effective_emitted[emit_pos - 1];
                let prev = &cfg.stages[prev_s_idx];
                let curr = &cfg.stages[s_idx];
                let prev_names: Vec<String> = prev.clamps.iter().map(|c| c.name.clone()).collect();
                let curr_names: Vec<String> = curr.clamps.iter().map(|c| c.name.clone()).collect();
                let release_eval = EvalVal::List(prev_names.iter().map(|n| EvalVal::Str(n.clone())).collect());
                let install_eval = EvalVal::List(curr.clamps.iter().map(|c| c.raw_eval.clone()).collect());
                let reason = format!(
                    "CLAMP SWAP -> {}: TIGHTEN NEW FIRST, THEN REMOVE OLD",
                    curr.name
                );
                let _ = &curr_names;
                let mut fields = HashMap::new();
                fields.insert("release_clamps".into(), release_eval);
                fields.insert("install_clamps".into(), install_eval);
                fields.insert("stage_name".into(), EvalVal::Str(curr.name.clone()));
                fields.insert("pause_reason".into(), EvalVal::Str(reason));

                let st_idx = new_steps.len() + 1;
                let swap_title = format!("Clamp Swap: {} -> {}", prev.name, curr.name);
                let swap_op = ExpandedOp {
                    kind: "clamp_swap".into(),
                    fields,
                    setup_title: setup.title.clone(),
                    step_title: swap_title.clone(),
                    step_index: st_idx,
                    op_index: 1,
                    transform: Default::default(),
                    work_plane: None,
                    macro_trace: Vec::new(),
                    span: setup.span,
                };
                new_steps.push(ExpandedStep {
                    index: st_idx,
                    title: swap_title,
                    order: Some("strict".into()),
                    already_done: false,
                    ops: vec![swap_op],
                    span: setup.span,
                });
            }

            let bucket = std::mem::take(&mut stage_buckets[s_idx]);
            push_grouped_ops(&mut new_steps, Some(&cfg.stages[s_idx].name), bucket);
        }

        setup.steps = new_steps;
    }

    out
}

/// Helper to collect ALL clamps across all stages in a setup (Stage 0 + all subsequent stages)
/// with their owning `stage_index` (`0` = installed at setup start; `k > 0` = installed at swap `k`).
pub fn extract_all_stage_clamps(wh: &HashMap<String, EvalVal>) -> Option<Vec<(usize, StageClamp)>> {
    let cfg = extract_stage_config(wh)?;
    let mut out = Vec::new();
    for st in cfg.stages {
        for c in st.clamps {
            out.push((st.index, c));
        }
    }
    Some(out)
}
