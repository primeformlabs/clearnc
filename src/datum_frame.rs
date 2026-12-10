//! Native Corner G54/G55 Datum Frame & Rough Visual Setup Mode for 3-Axis Milling (`mill_3axis`).
//!
//! ClearNC evaluates contours, holes, pockets, and edge-relative clamps in an internal
//! stock-center coordinate frame `[-sx/2, +sx/2] × [-sy/2, +sy/2]`. When a `mill_3axis` setup
//! declares a corner or edge datum in `datum { ... }` (via `corner:` shorthand and/or explicit
//! `x_zero:` / `y_zero:`), this module computes the exact `(shift_x, shift_y)` translation from
//! ClearNC's internal stock-center frame into the machine's active G54/G55 work coordinate frame:
//!
//!   `x_machine = x_internal + shift_x`
//!   `y_machine = y_internal + shift_y`
//!
//! For example, `corner: front_left` (`x_zero: stock_left, y_zero: stock_front`) places machine
//! `X0 Y0` at `(-sx/2, -sy/2)` so all stock sits in `+X, +Y` (`[0..sx] × [0..sy]`).
//!
//! For `stock_center` (the default), `shift_x == 0.0 && shift_y == 0.0`, preserving 100%
//! backwards-compatibility with all existing programs and golden tests.

use std::collections::HashSet;

use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::geom2d::{contour_to_polygon, polygon_bounds};
use crate::motion::Move;
use crate::units::Dimension;

/// Default visual positioning uncertainty margin when `pickup: rough_visual` is enabled.
pub const DEFAULT_VISUAL_MARGIN_MM: f64 = 3.0;
/// Extra safety buffer above `visual_margin` required on all 4 sides of raw stock for `rough_visual`.
pub const ROUGH_VISUAL_EXTRA_ALLOWANCE_MM: f64 = 2.0;
/// Advisory warning threshold (mm) for raw-stock corner zero without finished-wall datum transfer.
pub const RAW_CORNER_WARN_ALLOWANCE_MM: f64 = 3.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum XZeroKind {
    StockCenter,
    StockLeft,
    StockRight,
    PartLeft,
    PartRight,
}

impl XZeroKind {
    pub fn is_raw_stock_edge(self) -> bool {
        matches!(self, Self::StockLeft | Self::StockRight)
    }

    pub fn is_part_wall(self) -> bool {
        matches!(self, Self::PartLeft | Self::PartRight)
    }

    pub fn is_non_center(self) -> bool {
        self != Self::StockCenter
    }

    pub fn canonical_str(self) -> &'static str {
        match self {
            Self::StockCenter => "stock_center",
            Self::StockLeft => "stock_left",
            Self::StockRight => "stock_right",
            Self::PartLeft => "part_left",
            Self::PartRight => "part_right",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum YZeroKind {
    StockCenter,
    StockFront,
    StockRear,
    PartFront,
    PartRear,
}

impl YZeroKind {
    pub fn is_raw_stock_edge(self) -> bool {
        matches!(self, Self::StockFront | Self::StockRear)
    }

    pub fn is_part_wall(self) -> bool {
        matches!(self, Self::PartFront | Self::PartRear)
    }

    pub fn is_non_center(self) -> bool {
        self != Self::StockCenter
    }

    pub fn canonical_str(self) -> &'static str {
        match self {
            Self::StockCenter => "stock_center",
            Self::StockFront => "stock_front",
            Self::StockRear => "stock_rear",
            Self::PartFront => "part_front",
            Self::PartRear => "part_rear",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DatumPickupMode {
    Standard,
    RoughVisual,
}

/// Resolved XY datum coordinate frame & pickup mode for a `mill_3axis` setup.
#[derive(Debug, Clone)]
pub struct Mill3DatumFrame {
    pub x_zero: XZeroKind,
    pub y_zero: YZeroKind,
    pub corner_name: Option<&'static str>,
    /// Translation added to internal stock-center coordinates to obtain machine G54/G55 coordinates.
    pub shift_x: f64,
    pub shift_y: f64,
    /// Raw stock XY bounds `[x_min, x_max, y_min, y_max]` in internal stock-center frame.
    pub raw_stock_bounds: [f64; 4],
    /// Finished part outer XY bounds `[x_min, x_max, y_min, y_max]` in internal stock-center frame.
    pub part_bounds: Option<[f64; 4]>,
    pub pickup_mode: DatumPickupMode,
    /// Visual margin in mm (`0.0` unless `pickup: rough_visual`).
    pub visual_margin_mm: f64,
}

impl Default for Mill3DatumFrame {
    fn default() -> Self {
        Self {
            x_zero: XZeroKind::StockCenter,
            y_zero: YZeroKind::StockCenter,
            corner_name: None,
            shift_x: 0.0,
            shift_y: 0.0,
            raw_stock_bounds: [-50.0, 50.0, -50.0, 50.0],
            part_bounds: None,
            pickup_mode: DatumPickupMode::Standard,
            visual_margin_mm: 0.0,
        }
    }
}

impl Mill3DatumFrame {
    pub fn is_shifted(&self) -> bool {
        self.shift_x.abs() > 1e-9 || self.shift_y.abs() > 1e-9
    }

    pub fn is_corner(&self) -> bool {
        self.x_zero.is_non_center() || self.y_zero.is_non_center()
    }

    pub fn is_rough_visual(&self) -> bool {
        self.pickup_mode == DatumPickupMode::RoughVisual
    }

    pub fn uses_raw_stock_edge(&self) -> bool {
        self.x_zero.is_raw_stock_edge() || self.y_zero.is_raw_stock_edge()
    }

    pub fn uses_part_wall(&self) -> bool {
        self.x_zero.is_part_wall() || self.y_zero.is_part_wall()
    }

    #[inline]
    pub fn to_machine_xy(&self, x: f64, y: f64) -> (f64, f64) {
        (x + self.shift_x, y + self.shift_y)
    }

    #[inline]
    pub fn to_internal_xy(&self, x: f64, y: f64) -> (f64, f64) {
        (x - self.shift_x, y - self.shift_y)
    }

    /// Human-readable description of the corner/edge location (e.g. `"front-left raw corner"`).
    pub fn corner_description(&self) -> String {
        let x_word = match self.x_zero {
            XZeroKind::StockLeft | XZeroKind::PartLeft => Some("left"),
            XZeroKind::StockRight | XZeroKind::PartRight => Some("right"),
            XZeroKind::StockCenter => None,
        };
        let y_word = match self.y_zero {
            YZeroKind::StockFront | YZeroKind::PartFront => Some("front"),
            YZeroKind::StockRear | YZeroKind::PartRear => Some("rear"),
            YZeroKind::StockCenter => None,
        };
        let surface_kind = if self.uses_part_wall() && !self.uses_raw_stock_edge() {
            "finished-wall"
        } else if self.uses_raw_stock_edge() && !self.uses_part_wall() {
            "raw"
        } else {
            "stock/part"
        };
        match (y_word, x_word) {
            (Some(y), Some(x)) => format!("{y}-{x} {surface_kind} corner"),
            (None, Some(x)) => format!("{x} {surface_kind} edge (Y center)"),
            (Some(y), None) => format!("{y} {surface_kind} edge (X center)"),
            (None, None) => "stock center".to_string(),
        }
    }

    /// Short corner label for 3D markers and chips (e.g. `"Front-Left"`, `"Rear-Left"`).
    pub fn short_corner_label(&self) -> String {
        let x_word = match self.x_zero {
            XZeroKind::StockLeft | XZeroKind::PartLeft => Some("Left"),
            XZeroKind::StockRight | XZeroKind::PartRight => Some("Right"),
            XZeroKind::StockCenter => None,
        };
        let y_word = match self.y_zero {
            YZeroKind::StockFront | YZeroKind::PartFront => Some("Front"),
            YZeroKind::StockRear | YZeroKind::PartRear => Some("Rear"),
            YZeroKind::StockCenter => None,
        };
        match (y_word, x_word) {
            (Some(y), Some(x)) => format!("{y}-{x}"),
            (None, Some(x)) => format!("{x} Edge"),
            (Some(y), None) => format!("{y} Edge"),
            (None, None) => "Center".to_string(),
        }
    }

    /// Primary 10-second operator setup instruction for Rough Visual mode or 2-edge corner pickup.
    pub fn operator_pickup_instruction(&self, work_offset: &str) -> Option<String> {
        if self.is_rough_visual() {
            let corner_desc = if self.is_corner() {
                self.corner_description()
            } else {
                "stock center".to_string()
            };
            return Some(format!(
                "ROUGH VISUAL CORNER PICKUP (±{:.1}mm): Jog spindle visually near {} and set {} X0 Y0 — no edge finder required.",
                self.visual_margin_mm, corner_desc, work_offset
            ));
        }
        if !self.is_corner() {
            return None;
        }
        let x_desc = match self.x_zero {
            XZeroKind::StockLeft => "left (-X) raw stock wall",
            XZeroKind::StockRight => "right (+X) raw stock wall",
            XZeroKind::PartLeft => "finished left (-X) part wall",
            XZeroKind::PartRight => "finished right (+X) part wall",
            XZeroKind::StockCenter => "stock X center",
        };
        let y_desc = match self.y_zero {
            YZeroKind::StockFront => "front (-Y) raw stock wall",
            YZeroKind::StockRear => "rear (+Y) raw stock wall",
            YZeroKind::PartFront => "finished front (-Y) part wall",
            YZeroKind::PartRear => "finished rear (+Y) part wall",
            YZeroKind::StockCenter => "stock Y center",
        };
        if self.x_zero.is_non_center() && self.y_zero.is_non_center() {
            Some(format!(
                "2-EDGE CORNER PICKUP: Touch {} -> {} X0 and {} -> {} Y0 ({}).",
                x_desc,
                work_offset,
                y_desc,
                work_offset,
                self.corner_description()
            ))
        } else {
            Some(format!(
                "EDGE DATUM PICKUP: Set {} X0 = {}, {} Y0 = {}.",
                work_offset, x_desc, work_offset, y_desc
            ))
        }
    }

    /// Header comment lines emitted into `SetupMotion.datum_comments` for corner/rough-visual setups.
    pub fn header_comments(&self, work_offset: &str) -> Vec<String> {
        let mut out = Vec::new();
        if let Some(instr) = self.operator_pickup_instruction(work_offset) {
            out.push(instr);
        }
        if self.is_rough_visual() {
            out.push(format!(
                "ROUGH VISUAL SAFETY MARGIN: +{:.1}mm added to clamp clearance and outer roughing approach.",
                self.visual_margin_mm
            ));
        }
        out
    }

    /// Shift a compiled `Move` (and its embedded `meta` XY coordinates for CAD events & datum markers)
    /// from ClearNC's internal stock-center frame into the active machine G54/G55 frame.
    /// Incremental arc center offsets (`i`, `j`) are invariant under pure translation.
    pub fn shift_move_in_place(&self, mv: &mut Move) {
        if !self.is_shifted() {
            return;
        }
        let dx = self.shift_x;
        let dy = self.shift_y;
        if let Some(ref mut x) = mv.x {
            *x += dx;
        }
        if let Some(ref mut y) = mv.y {
            *y += dy;
        }
        if let Some(obj) = mv.meta.as_object_mut() {
            for (kx, ky) in [("datum_x", "datum_y"), ("datum_x2", "datum_y2")] {
                if let Some(v) = obj.get_mut(kx) {
                    if let Some(f) = v.as_f64() {
                        *v = serde_json::json!(r2(f + dx));
                    }
                }
                if let Some(v) = obj.get_mut(ky) {
                    if let Some(f) = v.as_f64() {
                        *v = serde_json::json!(r2(f + dy));
                    }
                }
            }
            if let Some(cad_ev) = obj.get_mut("cad_event") {
                shift_cad_event_json(cad_ev, dx, dy);
            }
        }
    }
}

fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn shift_cad_contour_json(val: &mut serde_json::Value, dx: f64, dy: f64) {
    let Some(obj) = val.as_object_mut() else {
        return;
    };
    let shape = obj
        .get("shape")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();
    match shape.as_str() {
        "rect" | "circle" => {
            if let Some(v) = obj.get_mut("cx") {
                if let Some(f) = v.as_f64() {
                    *v = serde_json::json!(r2(f + dx));
                }
            }
            if let Some(v) = obj.get_mut("cy") {
                if let Some(f) = v.as_f64() {
                    *v = serde_json::json!(r2(f + dy));
                }
            }
        }
        "polygon" => {
            if let Some(pts) = obj.get_mut("pts").and_then(|v| v.as_array_mut()) {
                for pt in pts {
                    if let Some(pair) = pt.as_array_mut() {
                        if pair.len() >= 2 {
                            if let (Some(x), Some(y)) = (pair[0].as_f64(), pair[1].as_f64()) {
                                pair[0] = serde_json::json!(r2(x + dx));
                                pair[1] = serde_json::json!(r2(y + dy));
                            }
                        }
                    }
                }
            }
        }
        _ => {}
    }
}

fn shift_cad_event_json(val: &mut serde_json::Value, dx: f64, dy: f64) {
    let Some(obj) = val.as_object_mut() else {
        return;
    };
    let kind = obj
        .get("kind")
        .and_then(|v| v.as_str())
        .unwrap_or("")
        .to_string();
    match kind.as_str() {
        "hole" => {
            if let Some(v) = obj.get_mut("x") {
                if let Some(f) = v.as_f64() {
                    *v = serde_json::json!(r2(f + dx));
                }
            }
            if let Some(v) = obj.get_mut("y") {
                if let Some(f) = v.as_f64() {
                    *v = serde_json::json!(r2(f + dy));
                }
            }
        }
        "flat_cut" => {
            for k in ["x_min", "x_max"] {
                if let Some(v) = obj.get_mut(k) {
                    if let Some(f) = v.as_f64() {
                        *v = serde_json::json!(r2(f + dx));
                    }
                }
            }
            if let Some(v) = obj.get_mut("y_plane") {
                if let Some(f) = v.as_f64() {
                    *v = serde_json::json!(r2(f + dy));
                }
            }
        }
        "pocket" => {
            if let Some(bnd) = obj.get_mut("boundary") {
                shift_cad_contour_json(bnd, dx, dy);
            }
            if let Some(isls) = obj.get_mut("islands").and_then(|v| v.as_array_mut()) {
                for isl in isls {
                    shift_cad_contour_json(isl, dx, dy);
                }
            }
        }
        "outer_profile" | "edge_break" => {
            if let Some(cont) = obj.get_mut("contour") {
                shift_cad_contour_json(cont, dx, dy);
            }
        }
        _ => {}
    }
}

/// Parse `datum.corner` shorthand into `(canonical_name, is_left, is_front)`.
pub fn parse_corner_shorthand(raw: &str) -> Option<(&'static str, bool, bool)> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "front_left" | "bottom_left" => Some(("front_left", true, true)),
        "rear_left" | "top_left" => Some(("rear_left", true, false)),
        "front_right" | "bottom_right" => Some(("front_right", false, true)),
        "rear_right" | "top_right" => Some(("rear_right", false, false)),
        _ => None,
    }
}

/// Parse explicit `datum.x_zero` identifier for `mill_3axis`.
pub fn parse_x_zero_mill3(raw: &str) -> Option<XZeroKind> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "stock_center" | "center" | "part_center" | "datum_bore" | "touch_center" => {
            Some(XZeroKind::StockCenter)
        }
        "stock_left" => Some(XZeroKind::StockLeft),
        "stock_right" => Some(XZeroKind::StockRight),
        "part_left" => Some(XZeroKind::PartLeft),
        "part_right" => Some(XZeroKind::PartRight),
        _ => None,
    }
}

/// Parse explicit `datum.y_zero` identifier for `mill_3axis`.
pub fn parse_y_zero_mill3(raw: &str) -> Option<YZeroKind> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "stock_center" | "center" | "part_center" | "datum_bore" | "touch_center" => {
            Some(YZeroKind::StockCenter)
        }
        "stock_front" => Some(YZeroKind::StockFront),
        "stock_rear" => Some(YZeroKind::StockRear),
        "part_front" => Some(YZeroKind::PartFront),
        "part_rear" => Some(YZeroKind::PartRear),
        _ => None,
    }
}

/// Parse `datum.pickup` and optional `datum.visual_margin`.
pub fn parse_pickup_mode(setup: &ExpandedSetup) -> Result<(DatumPickupMode, f64), String> {
    let Some(raw_val) = setup.datum.get("pickup") else {
        return Ok((DatumPickupMode::Standard, 0.0));
    };
    let Some(raw_str) = raw_val.as_str() else {
        return Err("non-string pickup value".to_string());
    };
    match raw_str.trim().to_ascii_lowercase().as_str() {
        "rough_visual" => {
            let margin = setup
                .datum
                .get("visual_margin")
                .and_then(EvalVal::as_qty)
                .filter(|q| q.dimension == Dimension::Length)
                .map(|q| q.value.max(0.0))
                .unwrap_or(DEFAULT_VISUAL_MARGIN_MM);
            Ok((DatumPickupMode::RoughVisual, margin))
        }
        "standard" | "edge_finder" | "probe" | "precision" | "manual" => {
            Ok((DatumPickupMode::Standard, 0.0))
        }
        other => Err(other.to_string()),
    }
}

/// Convenience helper returning the active rough-visual margin in mm (`0.0` if not in `rough_visual` mode).
pub fn rough_visual_margin_mm(setup: &ExpandedSetup) -> f64 {
    match parse_pickup_mode(setup) {
        Ok((DatumPickupMode::RoughVisual, m)) => m.max(0.0),
        _ => 0.0,
    }
}

fn eval_mm(v: Option<&EvalVal>) -> Option<f64> {
    v.and_then(EvalVal::as_qty)
        .filter(|q| q.dimension == Dimension::Length)
        .map(|q| q.value)
}

fn has_block_or_poly_stock(prog: &ExpandedProgram) -> bool {
    matches!(prog.stock.get("size"), Some(EvalVal::Tuple(t)) if t.len() >= 2)
        || prog.stock.contains_key("points")
        || prog.stock.contains_key("vertices")
}

/// Infer finished outer part XY bounds `[x_min, x_max, y_min, y_max]` in `setup`'s internal center frame.
pub fn infer_setup_part_xy_bounds(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    wp_bounds: &crate::workholding_stages::WorkpieceXyBounds,
) -> Option<[f64; 4]> {
    // 1. If a prior setup already cut full-depth outer walls, `wp_bounds.effective` is exact.
    if wp_bounds.reduced_from_prior {
        return Some(wp_bounds.effective);
    }

    // Collect island contour names in this setup so we never confuse an internal boss with the outer perimeter.
    let mut island_names: HashSet<String> = HashSet::new();
    for st in &setup.steps {
        for op in &st.ops {
            if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                if let Some(EvalVal::List(isls)) = op.fields.get("islands") {
                    for it in isls {
                        if let Some(s) = it.as_str() {
                            island_names.insert(s.to_string());
                        }
                    }
                }
            }
        }
    }

    // 2. Check current setup's `profile_outside` ops (largest non-island contour bbox).
    let mut best_cur: Option<(f64, [f64; 4])> = None;
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind != "profile_outside" {
                continue;
            }
            let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) else {
                continue;
            };
            if island_names.contains(cname) {
                continue;
            }
            let Some(cont) = prog.contours.get(cname) else {
                continue;
            };
            let Some(poly) = contour_to_polygon(cont) else {
                continue;
            };
            let pts: Vec<(f64, f64)> = poly
                .into_iter()
                .map(|(x, y)| op.transform.apply_xy(x, y))
                .collect();
            if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                let area = (x1 - x0) * (y1 - y0);
                if best_cur.map_or(true, |(ba, _)| area > ba) {
                    best_cur = Some((area, [x0, x1, y0, y1]));
                }
            }
        }
    }
    if let Some((_, b)) = best_cur {
        return Some(b);
    }

    // 3. If this setup has a prior setup (`from_setup` or `index > 1`), inspect its `profile_outside`
    //    ops at any depth (e.g. top-half machined walls used for Op 2 pickup) flipped into this setup's frame.
    let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let resolved_ori = resolved_oris.iter().find(|o| o.setup_index == setup.index);
    if let Some(from_idx) = resolved_ori.and_then(|o| o.from_setup) {
        if let Some(prev_setup) = prog.setups.iter().find(|s| s.index == from_idx) {
            let is_opp = crate::motion::is_opposite_axis(&prev_setup.orientation, &setup.orientation);
            let is_same = crate::motion::is_same_axis(&prev_setup.orientation, &setup.orientation);
            if is_opp || is_same {
                let flip_mode = resolved_ori
                    .map(|o| o.flip_mode)
                    .unwrap_or(if is_same { "none" } else { "flip_front_to_back" });
                let mut prev_islands: HashSet<String> = HashSet::new();
                for st in &prev_setup.steps {
                    for op in &st.ops {
                        if matches!(op.kind.as_str(), "pocket" | "rest_pocket") {
                            if let Some(EvalVal::List(isls)) = op.fields.get("islands") {
                                for it in isls {
                                    if let Some(s) = it.as_str() {
                                        prev_islands.insert(s.to_string());
                                    }
                                }
                            }
                        }
                    }
                }
                let mut best_prev: Option<(f64, [f64; 4])> = None;
                for st in &prev_setup.steps {
                    for op in &st.ops {
                        if op.kind != "profile_outside" {
                            continue;
                        }
                        let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) else {
                            continue;
                        };
                        if prev_islands.contains(cname) {
                            continue;
                        }
                        let Some(cont) = prog.contours.get(cname) else {
                            continue;
                        };
                        let Some(poly) = contour_to_polygon(cont) else {
                            continue;
                        };
                        let pts: Vec<(f64, f64)> = poly
                            .into_iter()
                            .map(|(x, y)| {
                                let (tx, ty) = op.transform.apply_xy(x, y);
                                crate::motion::transform_xy_for_flip(tx, ty, flip_mode)
                            })
                            .collect();
                        if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                            let area = (x1 - x0) * (y1 - y0);
                            if best_prev.map_or(true, |(ba, _)| area > ba) {
                                best_prev = Some((area, [x0, x1, y0, y1]));
                            }
                        }
                    }
                }
                if let Some((_, b)) = best_prev {
                    return Some(b);
                }
            }
        }
    }

    None
}

/// Compute stock allowance `[left_mm, right_mm, front_mm, rear_mm]` between the raw stock perimeter
/// and the setup's machined part/feature envelope.
pub fn setup_stock_side_allowances(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> Option<[f64; 4]> {
    if !has_block_or_poly_stock(prog) {
        return None;
    }
    let wp_bounds = crate::workholding_stages::setup_workpiece_xy_bounds(prog, setup);
    let raw = wp_bounds.raw_stock;

    // Prefer finished outer part perimeter if declared via `profile_outside`.
    if let Some(pb) = infer_setup_part_xy_bounds(prog, setup, &wp_bounds) {
        return Some([
            pb[0] - raw[0],
            raw[1] - pb[1],
            pb[2] - raw[2],
            raw[3] - pb[3],
        ]);
    }

    // Fallback: bounding box of all machined features (pockets, profiles, slots, holes) in this setup.
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut any = false;

    for st in &setup.steps {
        for op in &st.ops {
            if let Some(cname) = op
                .fields
                .get("boundary")
                .or_else(|| op.fields.get("contour"))
                .and_then(EvalVal::as_str)
            {
                if let Some(cont) = prog.contours.get(cname) {
                    if let Some(poly) = contour_to_polygon(cont) {
                        let pts: Vec<(f64, f64)> = poly
                            .into_iter()
                            .map(|(x, y)| op.transform.apply_xy(x, y))
                            .collect();
                        if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                            min_x = min_x.min(x0);
                            max_x = max_x.max(x1);
                            min_y = min_y.min(y0);
                            max_y = max_y.max(y1);
                            any = true;
                        }
                    }
                }
            }
            if matches!(
                op.kind.as_str(),
                "drill" | "spot_drill" | "tap" | "ream" | "bore" | "counterbore" | "countersink" | "thread_mill"
            ) {
                let rad = eval_mm(op.fields.get("dia"))
                    .or_else(|| {
                        op.fields
                            .get("tool")
                            .and_then(EvalVal::as_str)
                            .and_then(|tn| prog.tools.get(tn))
                            .and_then(|tf| tf.get("dia"))
                            .and_then(EvalVal::as_qty)
                            .map(|q| q.value)
                    })
                    .unwrap_or(0.0)
                    * 0.5;
                for (px, py) in crate::validator::resolve_op_points(op, prog) {
                    min_x = min_x.min(px - rad);
                    max_x = max_x.max(px + rad);
                    min_y = min_y.min(py - rad);
                    max_y = max_y.max(py + rad);
                    any = true;
                }
            }
        }
    }

    if !any {
        return None;
    }

    Some([
        min_x - raw[0],
        raw[1] - max_x,
        min_y - raw[2],
        raw[3] - max_y,
    ])
}

/// Resolve the active XY datum coordinate frame for a `mill_3axis` setup.
pub fn resolve_mill3_xy_datum(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> Mill3DatumFrame {
    let (pickup_mode, visual_margin_mm) =
        parse_pickup_mode(setup).unwrap_or((DatumPickupMode::Standard, 0.0));

    if prog.flavor != "mill_3axis" || !has_block_or_poly_stock(prog) {
        return Mill3DatumFrame {
            pickup_mode,
            visual_margin_mm,
            ..Default::default()
        };
    }

    let wp_bounds = crate::workholding_stages::setup_workpiece_xy_bounds(prog, setup);
    let raw_stock_bounds = wp_bounds.raw_stock;
    let part_bounds = infer_setup_part_xy_bounds(prog, setup, &wp_bounds);

    let mut x_zero = XZeroKind::StockCenter;
    let mut y_zero = YZeroKind::StockCenter;
    let mut corner_name: Option<&'static str> = None;

    if let Some(raw_corner) = setup.datum.get("corner").and_then(EvalVal::as_str) {
        if let Some((canon, is_left, is_front)) = parse_corner_shorthand(raw_corner) {
            corner_name = Some(canon);
            if wp_bounds.reduced_from_prior {
                x_zero = if is_left { XZeroKind::PartLeft } else { XZeroKind::PartRight };
                y_zero = if is_front { YZeroKind::PartFront } else { YZeroKind::PartRear };
            } else {
                x_zero = if is_left { XZeroKind::StockLeft } else { XZeroKind::StockRight };
                y_zero = if is_front { YZeroKind::StockFront } else { YZeroKind::StockRear };
            }
        }
    }

    if let Some(raw_x) = setup.datum.get("x_zero").and_then(EvalVal::as_str) {
        if let Some(xk) = parse_x_zero_mill3(raw_x) {
            x_zero = xk;
        }
    }
    if let Some(raw_y) = setup.datum.get("y_zero").and_then(EvalVal::as_str) {
        if let Some(yk) = parse_y_zero_mill3(raw_y) {
            y_zero = yk;
        }
    }

    // Derive canonical corner_name if both axes are non-center and `corner` wasn't explicitly set.
    if corner_name.is_none() && x_zero.is_non_center() && y_zero.is_non_center() {
        let is_left = matches!(x_zero, XZeroKind::StockLeft | XZeroKind::PartLeft);
        let is_front = matches!(y_zero, YZeroKind::StockFront | YZeroKind::PartFront);
        corner_name = Some(match (is_left, is_front) {
            (true, true) => "front_left",
            (true, false) => "rear_left",
            (false, true) => "front_right",
            (false, false) => "rear_right",
        });
    }

    let pb = part_bounds.unwrap_or(raw_stock_bounds);
    let shift_x = match x_zero {
        XZeroKind::StockCenter => 0.0,
        XZeroKind::StockLeft => -raw_stock_bounds[0],
        XZeroKind::StockRight => -raw_stock_bounds[1],
        XZeroKind::PartLeft => -pb[0],
        XZeroKind::PartRight => -pb[1],
    };
    let shift_y = match y_zero {
        YZeroKind::StockCenter => 0.0,
        YZeroKind::StockFront => -raw_stock_bounds[2],
        YZeroKind::StockRear => -raw_stock_bounds[3],
        YZeroKind::PartFront => -pb[2],
        YZeroKind::PartRear => -pb[3],
    };

    Mill3DatumFrame {
        x_zero,
        y_zero,
        corner_name,
        shift_x,
        shift_y,
        raw_stock_bounds,
        part_bounds,
        pickup_mode,
        visual_margin_mm,
    }
}

/// Multi-vise / multi-station execution order inside a single `mill_3axis` setup.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StationOrder {
    /// Default: run each tool across all active stations (`G54 -> G55 -> ...`) before tool change.
    #[default]
    ByTool,
    /// Run the entire setup at `G54`, retract safely, switch to `G55`, run full setup, etc.
    ByStation,
}

impl StationOrder {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::ByTool => "by_tool",
            Self::ByStation => "by_station",
        }
    }
}

/// Maximum number of stations supported in a single multi-vise `datum.work_offsets` list.
pub const MAX_MULTI_VISE_STATIONS: usize = 6;
/// Minimum number of stations in `datum.work_offsets` (single-station setups use `work_offset`).
pub const MIN_MULTI_VISE_STATIONS: usize = 2;

/// Parse and canonicalize a work coordinate offset string (`G54`..`G59` or extended `G54.1 P1`..`P300`).
pub fn normalize_work_offset(raw: &str) -> Option<String> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return None;
    }
    let up = trimmed.to_ascii_uppercase();
    match up.as_str() {
        "G54" | "G55" | "G56" | "G57" | "G58" | "G59" => return Some(up),
        _ => {}
    }
    if let Some(rest) = up.strip_prefix("G54.1") {
        let rest = rest.trim();
        if let Some(p_digits) = rest.strip_prefix('P') {
            let p_digits = p_digits.trim();
            if !p_digits.is_empty() && p_digits.bytes().all(|b| b.is_ascii_digit()) {
                if let Ok(p_num) = p_digits.parse::<u32>() {
                    if (1..=300).contains(&p_num) {
                        return Some(format!("G54.1 P{p_num}"));
                    }
                }
            }
        }
    }
    None
}

/// Parse `datum.station_order` (`by_tool` default | `by_station`).
pub fn parse_station_order(setup: &ExpandedSetup) -> Result<Option<StationOrder>, String> {
    let Some(val) = setup.datum.get("station_order") else {
        return Ok(None);
    };
    let Some(raw) = val.as_str() else {
        return Err("<non-string>".into());
    };
    match raw.trim().to_ascii_lowercase().as_str() {
        "by_tool" => Ok(Some(StationOrder::ByTool)),
        "by_station" => Ok(Some(StationOrder::ByStation)),
        other => Err(other.to_string()),
    }
}

/// Resolve effective `StationOrder` for a setup (defaults to `StationOrder::ByTool`).
pub fn resolve_station_order(setup: &ExpandedSetup) -> StationOrder {
    parse_station_order(setup)
        .ok()
        .flatten()
        .unwrap_or(StationOrder::ByTool)
}

/// Resolve canonicalized multi-vise work offsets from `datum.work_offsets` (returns empty `Vec`
/// when `work_offsets` is absent or invalid/single-station).
pub fn resolve_setup_work_offsets(setup: &ExpandedSetup) -> Vec<String> {
    let Some(EvalVal::List(items)) = setup.datum.get("work_offsets") else {
        return Vec::new();
    };
    let mut out = Vec::with_capacity(items.len());
    for it in items {
        let Some(raw) = it.as_str() else {
            return Vec::new();
        };
        let Some(norm) = normalize_work_offset(raw) else {
            return Vec::new();
        };
        if !out.contains(&norm) {
            out.push(norm);
        }
    }
    if out.len() >= MIN_MULTI_VISE_STATIONS && out.len() <= MAX_MULTI_VISE_STATIONS {
        out
    } else {
        Vec::new()
    }
}

/// Convert canonical ISO work offset (`G54`..`G59`, `G54.1 P1`..`P194`) to native Okuma OSP `G15 H<n>`.
pub fn okuma_wcs_from_iso(wo: &str) -> String {
    let up = wo.trim().to_ascii_uppercase();
    if up.starts_with("G15") {
        return up;
    }
    if let Some(norm) = normalize_work_offset(&up) {
        let h_num: u32 = match norm.as_str() {
            "G54" => 1,
            "G55" => 2,
            "G56" => 3,
            "G57" => 4,
            "G58" => 5,
            "G59" => 6,
            other => {
                if let Some(p_str) = other.strip_prefix("G54.1 P") {
                    6 + p_str.parse::<u32>().unwrap_or(1)
                } else {
                    1
                }
            }
        };
        return format!("G15 H{h_num}");
    }
    "G15 H1".into()
}

/// Convert Okuma OSP `G15 H<n>` register number back to canonical ISO work offset string.
pub fn iso_wcs_from_okuma_h(h: i64) -> String {
    match h {
        1 => "G54".into(),
        2 => "G55".into(),
        3 => "G56".into(),
        4 => "G57".into(),
        5 => "G58".into(),
        6 => "G59".into(),
        n if (7..=200).contains(&n) => format!("G54.1 P{}", n - 6),
        other => format!("G15 H{other}"),
    }
}
