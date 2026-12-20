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

/// Set of workpiece faces declared as already machined prior to this program or setup.
///
/// Indexed by axis `(0: X, 1: Y, 2: Z)` and side (`min`: `-X`/`-Y`/`-Z`, `max`: `+X`/`+Y`/`+Z`).
/// - On `stock { pre_machined: ... }`, faces are in canonical Op 1 stock coordinates and are
///   projected through each setup's 3D `Mat3i` orientation matrix into local edges.
/// - On `datum { pre_machined: ... }`, faces are a setup-local override in local setup axes.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PreMachinedFaces {
    /// `[left (-X), front (-Y), bottom (-Z)]`
    pub min: [bool; 3],
    /// `[right (+X), rear (+Y), top (+Z)]`
    pub max: [bool; 3],
}

impl PreMachinedFaces {
    pub const fn all() -> Self {
        Self {
            min: [true; 3],
            max: [true; 3],
        }
    }

    pub fn any(&self) -> bool {
        self.min.iter().any(|&b| b) || self.max.iter().any(|&b| b)
    }

    /// Apply a single face token (case-insensitive) to this face set.
    pub fn apply_token(&mut self, raw: &str) -> Result<(), String> {
        match raw.trim().to_ascii_lowercase().as_str() {
            "left" | "-x" | "x_min" => self.min[0] = true,
            "right" | "+x" | "x_max" => self.max[0] = true,
            "front" | "-y" | "y_min" => self.min[1] = true,
            "rear" | "back" | "+y" | "y_max" => self.max[1] = true,
            "top" | "+z" | "z_max" => self.max[2] = true,
            "bottom" | "-z" | "z_min" => self.min[2] = true,
            "xy" | "sides" => {
                self.min[0] = true;
                self.max[0] = true;
                self.min[1] = true;
                self.max[1] = true;
            }
            "all" => {
                *self = Self::all();
            }
            "none" => {}
            other => return Err(other.to_string()),
        }
        Ok(())
    }

    /// Project canonical Op 1 pre-machined faces through a setup's `Mat3i` rotation matrix into
    /// local XY edge flags `[left (-X), right (+X), front (-Y), rear (+Y)]`.
    pub fn project_local_xy(&self, rot: crate::motion::Mat3i) -> [bool; 4] {
        let (ax, sgn) = rot_axes(rot);
        let proj = |k: usize| -> (bool, bool) {
            let a = ax[k];
            if sgn[k] > 0 {
                (self.min[a], self.max[a])
            } else {
                (self.max[a], self.min[a])
            }
        };
        let (left, right) = proj(0);
        let (front, rear) = proj(1);
        [left, right, front, rear]
    }

    /// Extract setup-local XY edge flags `[left (-X), right (+X), front (-Y), rear (+Y)]`
    /// directly without canonical rotation (for `datum.pre_machined`).
    pub const fn local_xy(&self) -> [bool; 4] {
        [self.min[0], self.max[0], self.min[1], self.max[1]]
    }
}

/// Parse a `pre_machined` field value (`true`/`false`, single face token, or list of face tokens).
///
/// Returns `Err(bad_tokens)` listing every unrecognized token or invalid value type.
pub fn parse_pre_machined_val(val: &EvalVal) -> Result<PreMachinedFaces, Vec<String>> {
    let mut faces = PreMachinedFaces::default();
    match val {
        EvalVal::Bool(true) => Ok(PreMachinedFaces::all()),
        EvalVal::Bool(false) => Ok(faces),
        EvalVal::Str(s) | EvalVal::Ident(s) => {
            if let Err(bad) = faces.apply_token(s) {
                return Err(vec![bad]);
            }
            Ok(faces)
        }
        EvalVal::List(items) => {
            let mut bad = Vec::new();
            for item in items {
                match item {
                    EvalVal::Str(s) | EvalVal::Ident(s) => {
                        if let Err(tok) = faces.apply_token(s) {
                            bad.push(tok);
                        }
                    }
                    _ => bad.push("<non-identifier>".to_string()),
                }
            }
            if !bad.is_empty() {
                return Err(bad);
            }
            Ok(faces)
        }
        _ => Err(vec!["<invalid value>".to_string()]),
    }
}

/// Resolve setup-local `[left, right, front, rear]` pre-machined face flags for `setup`.
///
/// Honors `datum.pre_machined` in local setup axes as a setup-local override when present;
/// otherwise projects canonical `stock.pre_machined` through the setup's 3D `Mat3i` rotation.
fn resolve_local_pre_machined_xy(prog: &ExpandedProgram, setup: &ExpandedSetup) -> [bool; 4] {
    if let Some(local_val) = setup.datum.get("pre_machined") {
        return parse_pre_machined_val(local_val)
            .map(|f| f.local_xy())
            .unwrap_or([false; 4]);
    }
    if let Some(stock_val) = prog.stock.get("pre_machined") {
        let Ok(faces) = parse_pre_machined_val(stock_val) else {
            return [false; 4];
        };
        if !faces.any() {
            return [false; 4];
        }
        let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
        let cur_rot = resolved_oris
            .iter()
            .find(|o| o.setup_index == setup.index)
            .map(|o| o.rot)
            .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&setup.orientation));
        return faces.project_local_xy(cur_rot);
    }
    [false; 4]
}

/// Per-edge resolved finished part walls in a setup's internal stock-center XY frame.
///
/// Each edge is `Some(coord_mm)` only when a prior setup's machined geometry (a full-face
/// `face_mill` 3D plane or a `profile_outside` wall) projects onto that edge in the current
/// setup's 3D orientation (`Mat3i`). Edges that have not been machined by any prior setup
/// remain `None` so callers never silently fall back to raw stock bounds.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ResolvedPartEdges {
    /// Finished `-X` (left) wall coordinate in setup-local stock-center frame.
    pub x_min: Option<f64>,
    /// Finished `+X` (right) wall coordinate in setup-local stock-center frame.
    pub x_max: Option<f64>,
    /// Finished `-Y` (front) wall coordinate in setup-local stock-center frame.
    pub y_min: Option<f64>,
    /// Finished `+Y` (rear) wall coordinate in setup-local stock-center frame.
    pub y_max: Option<f64>,
}

impl ResolvedPartEdges {
    pub fn any_resolved(&self) -> bool {
        self.x_min.is_some()
            || self.x_max.is_some()
            || self.y_min.is_some()
            || self.y_max.is_some()
    }

    pub fn all_resolved(&self) -> bool {
        self.x_min.is_some()
            && self.x_max.is_some()
            && self.y_min.is_some()
            && self.y_max.is_some()
    }

    /// Merge resolved finished edges with `raw_stock` for any unresolved edge.
    /// Returns `None` if no edges were resolved.
    pub fn merged_with_raw(&self, raw_stock: [f64; 4]) -> Option<[f64; 4]> {
        if !self.any_resolved() {
            return None;
        }
        Some([
            self.x_min.unwrap_or(raw_stock[0]),
            self.x_max.unwrap_or(raw_stock[1]),
            self.y_min.unwrap_or(raw_stock[2]),
            self.y_max.unwrap_or(raw_stock[3]),
        ])
    }
}

/// Description of a requested `part_left` / `part_right` / `part_front` / `part_rear` datum edge
/// whose finished wall cannot be resolved from any prior setup's machined geometry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UnresolvedPartDatumEdge {
    /// Datum field name (`"x_zero"` or `"y_zero"`).
    pub field: &'static str,
    /// Requested datum edge keyword (`"part_left"`, `"part_right"`, `"part_front"`, or `"part_rear"`).
    pub edge: &'static str,
    /// Canonical Op 1 stock face corresponding to this local edge (e.g. `"+Z (TOP)"`, `"+Y (REAR)"`).
    pub canonical_face: &'static str,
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
    /// Per-edge finished walls resolved from prior setups' machined 3D planes / outer profiles.
    pub resolved_part_edges: ResolvedPartEdges,
    /// Optional single-setup finished-wall contour name declared via `datum { part_ref: ... }`.
    pub part_ref: Option<String>,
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
            resolved_part_edges: ResolvedPartEdges::default(),
            part_ref: None,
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

    /// True if this datum frame requests a `part_*` wall that was NOT resolved from any prior setup.
    pub fn has_unresolved_part_edge(&self) -> bool {
        let bad_x = match self.x_zero {
            XZeroKind::PartLeft => self.resolved_part_edges.x_min.is_none(),
            XZeroKind::PartRight => self.resolved_part_edges.x_max.is_none(),
            _ => false,
        };
        let bad_y = match self.y_zero {
            YZeroKind::PartFront => self.resolved_part_edges.y_min.is_none(),
            YZeroKind::PartRear => self.resolved_part_edges.y_max.is_none(),
            _ => false,
        };
        bad_x || bad_y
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
        if let Some(ref ref_name) = self.part_ref {
            let mut offsets = Vec::new();
            match self.x_zero {
                XZeroKind::PartLeft => {
                    if let Some(x) = self.resolved_part_edges.x_min {
                        let d = x - self.raw_stock_bounds[0];
                        let dir = if d >= 0.0 { "inside" } else { "outside" };
                        offsets.push(format!("{:.2}mm {dir} raw -X", d.abs()));
                    }
                }
                XZeroKind::PartRight => {
                    if let Some(x) = self.resolved_part_edges.x_max {
                        let d = self.raw_stock_bounds[1] - x;
                        let dir = if d >= 0.0 { "inside" } else { "outside" };
                        offsets.push(format!("{:.2}mm {dir} raw +X", d.abs()));
                    }
                }
                _ => {}
            }
            match self.y_zero {
                YZeroKind::PartFront => {
                    if let Some(y) = self.resolved_part_edges.y_min {
                        let d = y - self.raw_stock_bounds[2];
                        let dir = if d >= 0.0 { "inside" } else { "outside" };
                        offsets.push(format!("{:.2}mm {dir} raw -Y", d.abs()));
                    }
                }
                YZeroKind::PartRear => {
                    if let Some(y) = self.resolved_part_edges.y_max {
                        let d = self.raw_stock_bounds[3] - y;
                        let dir = if d >= 0.0 { "inside" } else { "outside" };
                        offsets.push(format!("{:.2}mm {dir} raw +Y", d.abs()));
                    }
                }
                _ => {}
            }
            if !offsets.is_empty() {
                out.push(format!(
                    "FINISHED-WALL DATUM REF (part_ref={ref_name}): {work_offset} origin is {}.",
                    offsets.join(", ")
                ));
            }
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
        || prog.stock.contains_key("contour")
        || crate::turning_geom::extract_revolved_stock(prog).is_some()
}

/// Extract `(canon_axis, canon_sign)` from a signed-permutation rotation matrix `rot`
/// mapping setup-local vector `s` -> canonical Op 1 vector `p = rot * s`.
///
/// For each local axis `k in {0:X, 1:Y, 2:Z}`:
///   `p[canon_axis[k]] = canon_sign[k] * s[k]`
///   `s[k] = canon_sign[k] * p[canon_axis[k]]`
fn rot_axes(rot: crate::motion::Mat3i) -> ([usize; 3], [i8; 3]) {
    let mut canon_axis = [0usize; 3];
    let mut canon_sign = [1i8; 3];
    for k in 0..3 {
        for r in 0..3 {
            if rot[r][k] != 0 {
                canon_axis[k] = r;
                canon_sign[k] = rot[r][k];
                break;
            }
        }
    }
    (canon_axis, canon_sign)
}

/// Raw canonical Op 1 centered 3D stock bounds `(min[3], max[3])`.
fn raw_canonical_stock_bounds(prog: &ExpandedProgram) -> Option<([f64; 3], [f64; 3])> {
    if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() >= 2 {
            let sx = eval_mm(t.first()).unwrap_or(100.0).abs().max(1.0);
            let sy = eval_mm(t.get(1)).unwrap_or(100.0).abs().max(1.0);
            let sz = if t.len() >= 3 {
                eval_mm(t.get(2)).unwrap_or(20.0).abs().max(1.0)
            } else {
                20.0
            };
            return Some((
                [-sx * 0.5, -sy * 0.5, -sz * 0.5],
                [sx * 0.5, sy * 0.5, sz * 0.5],
            ));
        }
    }
    if let Some(rev) = crate::turning_geom::extract_revolved_stock(prog) {
        let (sx, sy, sz) = rev.bounding_box_dims();
        return Some((
            [-sx * 0.5, -sy * 0.5, -sz * 0.5],
            [sx * 0.5, sy * 0.5, sz * 0.5],
        ));
    }
    if let Some(cname) = prog.stock.get("contour").and_then(EvalVal::as_str) {
        if let Some(c) = prog.contours.get(cname) {
            if let Some(pts) = crate::geom2d::contour_to_polygon(c) {
                if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
                    let sz = eval_mm(
                        prog.stock
                            .get("thickness")
                            .or_else(|| prog.stock.get("height")),
                    )
                    .unwrap_or(25.0)
                    .abs()
                    .max(1.0);
                    return Some(([x0, y0, -sz * 0.5], [x1, y1, sz * 0.5]));
                }
            }
        }
    }
    if let Some(poly_raw) = prog
        .stock
        .get("points")
        .or_else(|| prog.stock.get("vertices"))
    {
        let verts = crate::geom2d::parse_eval_vertices(Some(poly_raw), prog.stock.get("bulges"));
        let pts = crate::geom2d::tessellate_loop(&verts, crate::geom2d::DEFAULT_ARC_SEGS);
        if let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) {
            let sz = eval_mm(
                prog.stock
                    .get("thickness")
                    .or_else(|| prog.stock.get("height")),
            )
            .unwrap_or(25.0)
            .abs()
            .max(1.0);
            return Some(([x0, y0, -sz * 0.5], [x1, y1, sz * 0.5]));
        }
    }
    None
}

/// Cumulative 3D canonical face-plane state across prior setups in Op 1 centered coordinates.
struct CanonicalMachinedPlanes {
    raw_min: [f64; 3],
    raw_max: [f64; 3],
    cur_min: [f64; 3],
    cur_max: [f64; 3],
    min_machined: [bool; 3],
    max_machined: [bool; 3],
    min_face_milled: [bool; 3],
    max_face_milled: [bool; 3],
}

impl CanonicalMachinedPlanes {
    fn new(raw_min: [f64; 3], raw_max: [f64; 3]) -> Self {
        Self {
            raw_min,
            raw_max,
            cur_min: raw_min,
            cur_max: raw_max,
            min_machined: [false; 3],
            max_machined: [false; 3],
            min_face_milled: [false; 3],
            max_face_milled: [false; 3],
        }
    }

    fn raw_local_xy(&self, rot: crate::motion::Mat3i) -> [f64; 4] {
        let (ax, sgn) = rot_axes(rot);
        let proj = |k: usize| -> (f64, f64) {
            let a = ax[k];
            if sgn[k] > 0 {
                (self.raw_min[a], self.raw_max[a])
            } else {
                (-self.raw_max[a], -self.raw_min[a])
            }
        };
        let (x0, x1) = proj(0);
        let (y0, y1) = proj(1);
        [x0, x1, y0, y1]
    }

    fn current_local_xy(&self, rot: crate::motion::Mat3i) -> [f64; 4] {
        let (ax, sgn) = rot_axes(rot);
        let proj = |k: usize| -> (f64, f64) {
            let a = ax[k];
            if sgn[k] > 0 {
                (self.cur_min[a], self.cur_max[a])
            } else {
                (-self.cur_max[a], -self.cur_min[a])
            }
        };
        let (x0, x1) = proj(0);
        let (y0, y1) = proj(1);
        [x0, x1, y0, y1]
    }

    /// Project all machined canonical planes into a setup's local XY frame via `rot`.
    /// Returns `(ResolvedPartEdges, [left_fm, right_fm, front_fm, rear_fm])`.
    fn project_machined_xy(&self, rot: crate::motion::Mat3i) -> (ResolvedPartEdges, [bool; 4]) {
        let (ax, sgn) = rot_axes(rot);
        let proj = |k: usize| -> (Option<f64>, Option<f64>, bool, bool) {
            let a = ax[k];
            if sgn[k] > 0 {
                (
                    self.min_machined[a].then_some(self.cur_min[a]),
                    self.max_machined[a].then_some(self.cur_max[a]),
                    self.min_face_milled[a],
                    self.max_face_milled[a],
                )
            } else {
                (
                    self.max_machined[a].then_some(-self.cur_max[a]),
                    self.min_machined[a].then_some(-self.cur_min[a]),
                    self.max_face_milled[a],
                    self.min_face_milled[a],
                )
            }
        };
        let (x_min, x_max, fm_xl, fm_xr) = proj(0);
        let (y_min, y_max, fm_yf, fm_yr) = proj(1);
        (
            ResolvedPartEdges {
                x_min,
                x_max,
                y_min,
                y_max,
            },
            [fm_xl, fm_xr, fm_yf, fm_yr],
        )
    }

    fn apply_prior_setup(
        &mut self,
        prog: &ExpandedProgram,
        prev_setup: &ExpandedSetup,
        prev_rot: crate::motion::Mat3i,
    ) {
        let (ax, sgn) = rot_axes(prev_rot);
        let raw_xy = self.raw_local_xy(prev_rot);
        let cur_xy = self.current_local_xy(prev_rot);

        // 1. Collect island contour names in `prev_setup` so internal bosses are never treated
        //    as the outer workpiece perimeter.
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

        // 2. Scan `profile_outside` ops in `prev_setup`, grouped by contour name with per-side
        //    minimum `leave_wall` tracking (honoring `sides: x_ends | left | right | y_ends | front | rear`).
        //    Entry: (bbox_area, [Option<(min_leave_w, edge_coord)>; 4]) for [left, right, front, rear].
        let mut by_contour: std::collections::HashMap<String, (f64, [Option<(f64, f64)>; 4])> =
            std::collections::HashMap::new();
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
                    .map(|(x, y)| op.transform.apply_xy(x, y))
                    .collect();
                let Some((x0, x1, y0, y1)) = polygon_bounds(&pts) else {
                    continue;
                };
                let area = (x1 - x0).max(0.0) * (y1 - y0).max(0.0);
                if area <= 1e-6 {
                    continue;
                }
                let leave_w = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0).max(0.0);
                let (cut_l, cut_r, cut_f, cut_b) = match op
                    .fields
                    .get("sides")
                    .and_then(EvalVal::as_str)
                    .map(|s| s.trim().to_ascii_lowercase())
                    .as_deref()
                {
                    Some("x_ends") => (true, true, false, false),
                    Some("left") => (true, false, false, false),
                    Some("right") => (false, true, false, false),
                    Some("y_ends") => (false, false, true, true),
                    Some("front") => (false, false, true, false),
                    Some("rear") => (false, false, false, true),
                    _ => (true, true, true, true),
                };
                let entry = by_contour
                    .entry(cname.to_string())
                    .or_insert((area, [None; 4]));
                if area > entry.0 {
                    entry.0 = area;
                }
                let side_updates = [
                    (cut_l, 0usize, x0 - leave_w),
                    (cut_r, 1usize, x1 + leave_w),
                    (cut_f, 2usize, y0 - leave_w),
                    (cut_b, 3usize, y1 + leave_w),
                ];
                for (enabled, idx, coord) in side_updates {
                    if !enabled {
                        continue;
                    }
                    let replace = match entry.1[idx] {
                        None => true,
                        Some((prev_lw, _)) => leave_w < prev_lw - 1e-9,
                    };
                    if replace {
                        entry.1[idx] = Some((leave_w, coord));
                    }
                }
            }
        }

        let best_profile_sides: Option<[Option<(f64, f64)>; 4]> = by_contour
            .into_values()
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, sides)| sides);

        // Effective XY footprint of the workpiece in `prev_setup` (used to decide whether a
        // bounded `face_mill` covers the full workpiece face or only a local partial pad/boss).
        let mut eff_face_xy = cur_xy;
        if let Some(sides) = best_profile_sides {
            if let Some((_, lx)) = sides[0] {
                eff_face_xy[0] = eff_face_xy[0].max(lx);
            }
            if let Some((_, rx)) = sides[1] {
                eff_face_xy[1] = eff_face_xy[1].min(rx);
            }
            if let Some((_, fy)) = sides[2] {
                eff_face_xy[2] = eff_face_xy[2].max(fy);
            }
            if let Some((_, ry)) = sides[3] {
                eff_face_xy[3] = eff_face_xy[3].min(ry);
            }
        }

        // 3. Scan full-face `face_mill` ops in `prev_setup` and advance the canonical up-face plane.
        let mut fm_max_from_z: Option<f64> = eval_mm(
            prev_setup.workholding.get("_ms_max_initial_stock_z"),
        )
        .filter(|&z| z > 0.0);
        let mut fm_min_to_z: Option<f64> = None;
        let mut has_full_face_mill = false;

        for st in &prev_setup.steps {
            for op in &st.ops {
                if op.kind != "face_mill" {
                    continue;
                }
                // Check optional boundary/contour: partial/selective facing of a local pad/boss
                // does NOT establish the global outer face datum plane unless it covers the full
                // active workpiece face.
                if op.fields.contains_key("boundary") || op.fields.contains_key("contour") {
                    let Some((bx0, bx1, by0, by1)) =
                        crate::workholding_stages::face_mill_boundary_bounds(prog, op, "climb")
                    else {
                        continue;
                    };
                    let covers_full = bx0 <= eff_face_xy[0] + 0.5
                        && bx1 >= eff_face_xy[1] - 0.5
                        && by0 <= eff_face_xy[2] + 0.5
                        && by1 >= eff_face_xy[3] - 0.5;
                    if !covers_full {
                        continue;
                    }
                }

                let op_fz = eval_mm(op.fields.get("from_z")).unwrap_or(0.0);
                let op_tz = eval_mm(op.fields.get("to_z")).unwrap_or(0.0);
                if let Some(EvalVal::List(stage_items)) = op.fields.get("stage_z") {
                    for it in stage_items {
                        if let EvalVal::Call { kwargs, .. } = it {
                            if kwargs.get("skip").and_then(EvalVal::as_bool).unwrap_or(false) {
                                if let Some(az) = eval_mm(kwargs.get("already_at_z")) {
                                    fm_min_to_z = Some(fm_min_to_z.map_or(az, |m| m.min(az)));
                                    has_full_face_mill = true;
                                }
                            } else {
                                let sfz = eval_mm(kwargs.get("from_z")).unwrap_or(op_fz);
                                let stz = eval_mm(kwargs.get("to_z")).unwrap_or(op_tz);
                                if sfz >= stz - 1e-6 {
                                    fm_max_from_z = Some(fm_max_from_z.map_or(sfz, |m| m.max(sfz)));
                                    fm_min_to_z = Some(fm_min_to_z.map_or(stz, |m| m.min(stz)));
                                    has_full_face_mill = true;
                                }
                            }
                        }
                    }
                } else if op_fz >= op_tz - 1e-6 {
                    fm_max_from_z = Some(fm_max_from_z.map_or(op_fz, |m| m.max(op_fz)));
                    fm_min_to_z = Some(fm_min_to_z.map_or(op_tz, |m| m.min(op_tz)));
                    has_full_face_mill = true;
                }
            }
        }

        if has_full_face_mill {
            if let Some(tz) = fm_min_to_z {
                let initial_top_z = fm_max_from_z.unwrap_or(0.0).max(0.0);
                let removed = (initial_top_z - tz).max(0.0);
                let up_axis = ax[2];
                // On the first full `face_mill` of a canonical face (`!max_face_milled` /
                // `!min_face_milled`), `from_z` is relative to the raw stock face (`raw_max` /
                // `raw_min`), NOT a partial `profile_outside` wall cut from a perpendicular
                // setup — otherwise the allowance gets subtracted twice (GitHub Issue #61).
                // Taking `.min(cur_max)` / `.max(cur_min)` preserves any tighter finished wall
                // already established by a deeper `profile_outside`.
                if sgn[2] > 0 {
                    let base = if self.max_face_milled[up_axis] {
                        self.cur_max[up_axis]
                    } else {
                        self.raw_max[up_axis]
                    };
                    self.cur_max[up_axis] = (base - removed)
                        .min(self.cur_max[up_axis])
                        .max(self.cur_min[up_axis]);
                    self.max_machined[up_axis] = true;
                    self.max_face_milled[up_axis] = true;
                } else {
                    let base = if self.min_face_milled[up_axis] {
                        self.cur_min[up_axis]
                    } else {
                        self.raw_min[up_axis]
                    };
                    self.cur_min[up_axis] = (base + removed)
                        .max(self.cur_min[up_axis])
                        .min(self.cur_max[up_axis]);
                    self.min_machined[up_axis] = true;
                    self.min_face_milled[up_axis] = true;
                }
            }
        }

        // 4. Project `prev_setup`'s outer `profile_outside` walls into canonical planes.
        if let Some(sides) = best_profile_sides {
            // Local -X wall
            if let Some((_, lx)) = sides[0] {
                if lx >= raw_xy[0] - 0.5 && lx < raw_xy[1] {
                    let a = ax[0];
                    if sgn[0] > 0 {
                        self.cur_min[a] = self.cur_min[a].max(lx).min(self.cur_max[a]);
                        self.min_machined[a] = true;
                    } else {
                        self.cur_max[a] = self.cur_max[a].min(-lx).max(self.cur_min[a]);
                        self.max_machined[a] = true;
                    }
                }
            }
            // Local +X wall
            if let Some((_, rx)) = sides[1] {
                if rx <= raw_xy[1] + 0.5 && rx > raw_xy[0] {
                    let a = ax[0];
                    if sgn[0] > 0 {
                        self.cur_max[a] = self.cur_max[a].min(rx).max(self.cur_min[a]);
                        self.max_machined[a] = true;
                    } else {
                        self.cur_min[a] = self.cur_min[a].max(-rx).min(self.cur_max[a]);
                        self.min_machined[a] = true;
                    }
                }
            }
            // Local -Y wall
            if let Some((_, fy)) = sides[2] {
                if fy >= raw_xy[2] - 0.5 && fy < raw_xy[3] {
                    let a = ax[1];
                    if sgn[1] > 0 {
                        self.cur_min[a] = self.cur_min[a].max(fy).min(self.cur_max[a]);
                        self.min_machined[a] = true;
                    } else {
                        self.cur_max[a] = self.cur_max[a].min(-fy).max(self.cur_min[a]);
                        self.max_machined[a] = true;
                    }
                }
            }
            // Local +Y wall
            if let Some((_, ry)) = sides[3] {
                if ry <= raw_xy[3] + 0.5 && ry > raw_xy[2] {
                    let a = ax[1];
                    if sgn[1] > 0 {
                        self.cur_max[a] = self.cur_max[a].min(ry).max(self.cur_min[a]);
                        self.max_machined[a] = true;
                    } else {
                        self.cur_min[a] = self.cur_min[a].max(-ry).min(self.cur_max[a]);
                        self.min_machined[a] = true;
                    }
                }
            }
        }
    }
}

/// Project all prior setups' (`prev.index < setup.index`) machined 3D planes (both full-face
/// `face_mill` finished Z surfaces and `profile_outside` X/Y walls) through `Mat3i` into
/// `setup`'s local XY stock-center frame.
fn infer_prior_machined_part_edges_with_flags(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> (ResolvedPartEdges, [bool; 4]) {
    let Some((raw_min, raw_max)) = raw_canonical_stock_bounds(prog) else {
        return (ResolvedPartEdges::default(), [false; 4]);
    };
    let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let rot_for = |s: &ExpandedSetup| -> crate::motion::Mat3i {
        resolved_oris
            .iter()
            .find(|o| o.setup_index == s.index)
            .map(|o| o.rot)
            .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&s.orientation))
    };

    let mut prior_setups: Vec<&ExpandedSetup> = prog
        .setups
        .iter()
        .filter(|s| s.index < setup.index)
        .collect();
    prior_setups.sort_by_key(|s| s.index);

    let mut planes = CanonicalMachinedPlanes::new(raw_min, raw_max);
    for prev in prior_setups {
        let prev_rot = rot_for(prev);
        planes.apply_prior_setup(prog, prev, prev_rot);
    }

    let cur_rot = rot_for(setup);
    planes.project_machined_xy(cur_rot)
}

/// Public per-edge query returning finished part walls in `setup`'s internal stock-center frame
/// established by all prior setups (`face_mill` 3D planes and `profile_outside` walls).
pub fn infer_setup_prior_part_edges(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> ResolvedPartEdges {
    infer_prior_machined_part_edges_with_flags(prog, setup).0
}

/// Return any requested `part_left` / `part_right` / `part_front` / `part_rear` datum edges in
/// `setup` that CANNOT be resolved from any prior setup's machined 3D planes or outer profiles.
///
/// Used by validation (`CNC-M15`) to reject unmachined finished-wall datum requests instead of
/// silently falling back to raw stock bounds.
pub fn unresolved_part_datum_edges(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
) -> Vec<UnresolvedPartDatumEdge> {
    if prog.flavor != "mill_3axis" || !has_block_or_poly_stock(prog) {
        return Vec::new();
    }
    let frame = resolve_mill3_xy_datum(prog, setup);
    let resolved_oris = crate::motion::resolve_setup_orientations(&prog.setups);
    let rot = resolved_oris
        .iter()
        .find(|o| o.setup_index == setup.index)
        .map(|o| o.rot)
        .unwrap_or_else(|| crate::motion::default_rotation_for_axis(&setup.orientation));
    let faces = crate::motion::SetupFaceMapping::from_rot(rot);

    let mut out = Vec::new();
    match frame.x_zero {
        XZeroKind::PartLeft if frame.resolved_part_edges.x_min.is_none() => {
            out.push(UnresolvedPartDatumEdge {
                field: "x_zero",
                edge: "part_left",
                canonical_face: crate::motion::SetupFaceMapping::face_name(faces.left),
            });
        }
        XZeroKind::PartRight if frame.resolved_part_edges.x_max.is_none() => {
            out.push(UnresolvedPartDatumEdge {
                field: "x_zero",
                edge: "part_right",
                canonical_face: crate::motion::SetupFaceMapping::face_name(faces.right),
            });
        }
        _ => {}
    }
    match frame.y_zero {
        YZeroKind::PartFront if frame.resolved_part_edges.y_min.is_none() => {
            out.push(UnresolvedPartDatumEdge {
                field: "y_zero",
                edge: "part_front",
                canonical_face: crate::motion::SetupFaceMapping::face_name(faces.movable_jaw),
            });
        }
        YZeroKind::PartRear if frame.resolved_part_edges.y_max.is_none() => {
            out.push(UnresolvedPartDatumEdge {
                field: "y_zero",
                edge: "part_rear",
                canonical_face: crate::motion::SetupFaceMapping::face_name(faces.fixed_jaw),
            });
        }
        _ => {}
    }
    out
}

/// Infer finished outer part XY bounds `[x_min, x_max, y_min, y_max]` in `setup`'s internal center frame.
pub fn infer_setup_part_xy_bounds(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    wp_bounds: &crate::workholding_stages::WorkpieceXyBounds,
) -> Option<[f64; 4]> {
    // 1. Project all prior setups' machined 3D planes (both `face_mill` Z planes and
    //    `profile_outside` walls) into `setup`'s local XY frame via exact `Mat3i` rotation.
    let prior_edges = infer_setup_prior_part_edges(prog, setup);
    if prior_edges.all_resolved() {
        return prior_edges.merged_with_raw(wp_bounds.raw_stock);
    }

    // Also honor `wp_bounds.reduced_from_prior` if a full-depth prior profile was detected.
    if wp_bounds.reduced_from_prior {
        return Some([
            prior_edges.x_min.unwrap_or(wp_bounds.effective[0]),
            prior_edges.x_max.unwrap_or(wp_bounds.effective[1]),
            prior_edges.y_min.unwrap_or(wp_bounds.effective[2]),
            prior_edges.y_max.unwrap_or(wp_bounds.effective[3]),
        ]);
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

    // 2. Check current setup's `profile_outside` ops (largest non-island contour bbox) — used
    //    for stock-allowance analysis and merging with partial prior machined edges.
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

    if prior_edges.any_resolved() {
        let fallback = best_cur.map(|(_, b)| b).unwrap_or(wp_bounds.raw_stock);
        return Some([
            prior_edges.x_min.unwrap_or(fallback[0]),
            prior_edges.x_max.unwrap_or(fallback[1]),
            prior_edges.y_min.unwrap_or(fallback[2]),
            prior_edges.y_max.unwrap_or(fallback[3]),
        ]);
    }

    best_cur.map(|(_, b)| b)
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
    let (mut resolved_part_edges, prior_face_milled) =
        infer_prior_machined_part_edges_with_flags(prog, setup);
    let mut part_bounds = infer_setup_part_xy_bounds(prog, setup, &wp_bounds);
    let local_pre_machined = resolve_local_pre_machined_xy(prog, setup);

    // Optional single-setup finished-wall contour reference (`datum { part_ref: <contour> }`).
    // Populates only unresolved `resolved_part_edges` so prior setup machined planes always win.
    let (part_ref, part_ref_bounds): (Option<String>, Option<[f64; 4]>) = match setup
        .datum
        .get("part_ref")
        .and_then(|v| match v {
            EvalVal::Ident(s) | EvalVal::Str(s) => Some(s.as_str()),
            _ => None,
        }) {
        Some(ref_name) => {
            let bounds = prog
                .contours
                .get(ref_name)
                .and_then(contour_to_polygon)
                .and_then(|pts| polygon_bounds(&pts))
                .map(|(x0, x1, y0, y1)| [x0, x1, y0, y1]);
            if bounds.is_some() {
                (Some(ref_name.to_string()), bounds)
            } else {
                (None, None)
            }
        }
        None => (None, None),
    };
    if let Some(rb) = part_ref_bounds {
        if resolved_part_edges.x_min.is_none() {
            resolved_part_edges.x_min = Some(rb[0]);
        }
        if resolved_part_edges.x_max.is_none() {
            resolved_part_edges.x_max = Some(rb[1]);
        }
        if resolved_part_edges.y_min.is_none() {
            resolved_part_edges.y_min = Some(rb[2]);
        }
        if resolved_part_edges.y_max.is_none() {
            resolved_part_edges.y_max = Some(rb[3]);
        }
        if part_bounds.is_none() {
            part_bounds = Some(rb);
        }
    }
    let has_part_ref = part_ref_bounds.is_some();

    // Apply declared `pre_machined` faces for any edge NOT already resolved from an earlier setup:
    // - If `part_bounds` exists (e.g. finished outer profile wall in this setup while ends are still raw),
    //   resolve that edge to `part_bounds[edge]`.
    // - Otherwise (e.g. hole/pocket Op 2 program on a pre-squared blank), resolve to `raw_stock_bounds[edge]`.
    let fallback_pre_bounds = part_bounds.unwrap_or(raw_stock_bounds);
    if local_pre_machined[0] && resolved_part_edges.x_min.is_none() {
        resolved_part_edges.x_min = Some(fallback_pre_bounds[0]);
    }
    if local_pre_machined[1] && resolved_part_edges.x_max.is_none() {
        resolved_part_edges.x_max = Some(fallback_pre_bounds[1]);
    }
    if local_pre_machined[2] && resolved_part_edges.y_min.is_none() {
        resolved_part_edges.y_min = Some(fallback_pre_bounds[2]);
    }
    if local_pre_machined[3] && resolved_part_edges.y_max.is_none() {
        resolved_part_edges.y_max = Some(fallback_pre_bounds[3]);
    }

    let mut x_zero = XZeroKind::StockCenter;
    let mut y_zero = YZeroKind::StockCenter;
    let mut corner_name: Option<&'static str> = None;

    if let Some(raw_corner) = setup.datum.get("corner").and_then(EvalVal::as_str) {
        if let Some((canon, is_left, is_front)) = parse_corner_shorthand(raw_corner) {
            corner_name = Some(canon);
            let use_part_x = if is_left {
                (wp_bounds.reduced_from_prior && resolved_part_edges.x_min.is_some())
                    || prior_face_milled[0]
                    || local_pre_machined[0]
                    || has_part_ref
            } else {
                (wp_bounds.reduced_from_prior && resolved_part_edges.x_max.is_some())
                    || prior_face_milled[1]
                    || local_pre_machined[1]
                    || has_part_ref
            };
            let use_part_y = if is_front {
                (wp_bounds.reduced_from_prior && resolved_part_edges.y_min.is_some())
                    || prior_face_milled[2]
                    || local_pre_machined[2]
                    || has_part_ref
            } else {
                (wp_bounds.reduced_from_prior && resolved_part_edges.y_max.is_some())
                    || prior_face_milled[3]
                    || local_pre_machined[3]
                    || has_part_ref
            };
            x_zero = match (is_left, use_part_x) {
                (true, true) => XZeroKind::PartLeft,
                (true, false) => XZeroKind::StockLeft,
                (false, true) => XZeroKind::PartRight,
                (false, false) => XZeroKind::StockRight,
            };
            y_zero = match (is_front, use_part_y) {
                (true, true) => YZeroKind::PartFront,
                (true, false) => YZeroKind::StockFront,
                (false, true) => YZeroKind::PartRear,
                (false, false) => YZeroKind::StockRear,
            };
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

    let shift_x = match x_zero {
        XZeroKind::StockCenter => 0.0,
        XZeroKind::StockLeft => -raw_stock_bounds[0],
        XZeroKind::StockRight => -raw_stock_bounds[1],
        XZeroKind::PartLeft => -resolved_part_edges.x_min.unwrap_or(raw_stock_bounds[0]),
        XZeroKind::PartRight => -resolved_part_edges.x_max.unwrap_or(raw_stock_bounds[1]),
    };
    let shift_y = match y_zero {
        YZeroKind::StockCenter => 0.0,
        YZeroKind::StockFront => -raw_stock_bounds[2],
        YZeroKind::StockRear => -raw_stock_bounds[3],
        YZeroKind::PartFront => -resolved_part_edges.y_min.unwrap_or(raw_stock_bounds[2]),
        YZeroKind::PartRear => -resolved_part_edges.y_max.unwrap_or(raw_stock_bounds[3]),
    };

    Mill3DatumFrame {
        x_zero,
        y_zero,
        corner_name,
        shift_x,
        shift_y,
        raw_stock_bounds,
        part_bounds,
        resolved_part_edges,
        part_ref,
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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diagnostics::ValidationReport;
    use crate::expander::expand_program;
    use crate::parser::parse;

    fn expand_src(src: &str) -> ExpandedProgram {
        let ast = parse(src).expect("parse failed");
        let mut rep = ValidationReport::default();
        expand_program(&ast, &mut rep)
    }

    #[test]
    fn sideflip_3d_face_mill_planes_project_all_orientations() {
        // Stock: 120(X) x 100(Y) x 80(Z) -> canonical [-60,60] x [-50,50] x [-40,40].
        // Op 1 (+Z): face -2.0mm -> canonical +Z = +38.0
        // Op 2 (+Y, stand_back_up): face -3.0mm -> canonical +Y = +47.0
        // Op 3 (-Z, flip_front_to_back): face -1.5mm (0 -> -1.5mm convention!) -> canonical -Z = -38.5
        // Op 4 (-Y, stand_front_up): face -2.5mm (rough 2.5->0.3 + finish 0.3->0) -> canonical -Y = -47.5
        // Op 5 (-X, stand_left_up): local X = +canon Z ([-38.5, +38.0]), local Y = +canon Y ([-47.5, +47.0])
        // Op 6 (+X, stand_right_up): local X = -canon Z ([-38.0, +38.5]), local Y = +canon Y ([-47.5, +47.0])
        let src = r#"
clearnc v1
program "SixFaceProj" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
}
setup "Op1 +Z" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -60mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Z" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
setup "Op2 +Y" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -80mm }
  datum { work_offset: "G55", x_zero: stock_center, y_zero: part_front, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Y" {
    face_mill { tool: fm50, from_z: 3.0mm, to_z: 0mm, step_down: 1.5mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
setup "Op3 -Z" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", jaw_top_z: -60mm }
  datum { work_offset: "G56", x_zero: stock_center, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -Z" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -1.5mm, step_down: 1.5mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
setup "Op4 -Y" (axis: -Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_front_up", jaw_top_z: -80mm }
  datum { work_offset: "G57", x_zero: stock_center, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -Y Rough+Finish" {
    face_mill { tool: fm50, from_z: 2.5mm, to_z: 0.3mm, step_down: 1.1mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
    face_mill { tool: fm50, from_z: 0.3mm, to_z: 0mm, step_down: 0.3mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
setup "Op5 -X" (axis: -X) {
  workholding { type: vise, from_setup: 1, flip: "stand_left_up", jaw_top_z: -95mm }
  datum { work_offset: "G58", x_zero: part_right, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -X" {
    face_mill { tool: fm50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
setup "Op6 +X" (axis: +X) {
  workholding { type: vise, from_setup: 5, flip: "flip_left_to_right", jaw_top_z: -95mm }
  datum { work_offset: "G59", x_zero: part_left, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +X" {
    face_mill { tool: fm50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
        let prog = expand_src(src);

        // Op 2 (+Y, stand_back_up): local Y = -canon Z, so +Z (+38.0) -> part_front = -38.0!
        let f2 = resolve_mill3_xy_datum(&prog, &prog.setups[1]);
        assert!(unresolved_part_datum_edges(&prog, &prog.setups[1]).is_empty());
        assert_eq!(f2.resolved_part_edges.x_min, None);
        assert_eq!(f2.resolved_part_edges.x_max, None);
        assert!((f2.resolved_part_edges.y_min.unwrap() - (-38.0)).abs() < 1e-6);
        assert_eq!(f2.resolved_part_edges.y_max, None);
        assert!((f2.shift_y - 38.0).abs() < 1e-6);

        // Op 3 (-Z, flip_front_to_back): local Y = -canon Y, so +Y (+47.0) -> part_front = -47.0!
        let f3 = resolve_mill3_xy_datum(&prog, &prog.setups[2]);
        assert!(unresolved_part_datum_edges(&prog, &prog.setups[2]).is_empty());
        assert!((f3.resolved_part_edges.y_min.unwrap() - (-47.0)).abs() < 1e-6);
        assert!((f3.shift_y - 47.0).abs() < 1e-6);

        // Op 4 (-Y, stand_front_up): local Y = +canon Z, so -Z (-38.5) -> y_min = -38.5, +Z (+38.0) -> y_max = +38.0!
        let f4 = resolve_mill3_xy_datum(&prog, &prog.setups[3]);
        assert!(unresolved_part_datum_edges(&prog, &prog.setups[3]).is_empty());
        assert!((f4.resolved_part_edges.y_min.unwrap() - (-38.5)).abs() < 1e-6);
        assert!((f4.resolved_part_edges.y_max.unwrap() - 38.0).abs() < 1e-6);
        assert!((f4.shift_y - (-38.0)).abs() < 1e-6);

        // Op 5 (-X, stand_left_up): local X = +canon Z ([-38.5, +38.0]), local Y = +canon Y ([-47.5, +47.0])
        let f5 = resolve_mill3_xy_datum(&prog, &prog.setups[4]);
        assert!(unresolved_part_datum_edges(&prog, &prog.setups[4]).is_empty());
        assert!((f5.resolved_part_edges.x_min.unwrap() - (-38.5)).abs() < 1e-6);
        assert!((f5.resolved_part_edges.x_max.unwrap() - 38.0).abs() < 1e-6);
        assert!((f5.resolved_part_edges.y_min.unwrap() - (-47.5)).abs() < 1e-6);
        assert!((f5.resolved_part_edges.y_max.unwrap() - 47.0).abs() < 1e-6);
        assert!((f5.shift_x - (-38.0)).abs() < 1e-6);
        assert!((f5.shift_y - (-47.0)).abs() < 1e-6);

        // Op 6 (+X, from_setup: 5, flip_left_to_right == stand_right_up):
        // local X = -canon Z ([-38.0, +38.5]), local Y = +canon Y ([-47.5, +47.0])
        let f6 = resolve_mill3_xy_datum(&prog, &prog.setups[5]);
        assert!(unresolved_part_datum_edges(&prog, &prog.setups[5]).is_empty());
        assert!((f6.resolved_part_edges.x_min.unwrap() - (-38.0)).abs() < 1e-6);
        assert!((f6.resolved_part_edges.x_max.unwrap() - 38.5).abs() < 1e-6);
        assert!((f6.resolved_part_edges.y_min.unwrap() - (-47.5)).abs() < 1e-6);
        assert!((f6.resolved_part_edges.y_max.unwrap() - 47.0).abs() < 1e-6);
        assert!((f6.shift_x - 38.0).abs() < 1e-6);
        assert!((f6.shift_y - (-47.0)).abs() < 1e-6);
    }

    #[test]
    fn partial_edge_resolution_and_selective_face_mill_rejected() {
        // Op 1 faces ONLY a small local pad (not full stock), and cuts profile_outside sides: left only.
        // Op 2 (-X, stand_left_up) asks for part_right (canonical +Z -> partial pad, NOT resolved!)
        // and part_rear (canonical +Y -> never machined, NOT resolved!).
        let src = r#"
clearnc v1
program "PartialPadCheck" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 80mm) }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
  tool em10 { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 40mm, center_cutting: true }
}
contour small_pad { rect center: (0mm, 0mm), size: (30mm, 30mm) }
contour outer_box { rect center: (0mm, 0mm), size: (110mm, 90mm) }
setup "Op1 +Z" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -60mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Partial Pad Face + Left Wall" {
    face_mill { tool: fm50, boundary: small_pad, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
    profile_outside { tool: em10, contour: outer_box, sides: left, z_top: 0mm, z_bottom: -10mm, step_down: 5mm, speed: 5000 rpm, feed: 800 mm/min, coolant: flood }
  }
}
setup "Op2 +Y" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -80mm }
  datum { work_offset: "G55", x_zero: part_left, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Check" {
    face_mill { tool: fm50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
        let prog = expand_src(src);
        let f2 = resolve_mill3_xy_datum(&prog, &prog.setups[1]);
        // In Op 2 (+Y, stand_back_up):
        // - local -X (part_left) = canonical -X -> machined by Op 1 `profile_outside sides: left` -> -55.0!
        // - local +X (part_right) = canonical +X -> NOT machined (`sides: left` only)!
        // - local -Y (part_front) = canonical +Z -> only small_pad faced (partial!) -> NOT resolved!
        assert!((f2.resolved_part_edges.x_min.unwrap() - (-55.0)).abs() < 1e-6);
        assert_eq!(f2.resolved_part_edges.x_max, None);
        assert_eq!(f2.resolved_part_edges.y_min, None);
        assert_eq!(f2.resolved_part_edges.y_max, None);

        let unres = unresolved_part_datum_edges(&prog, &prog.setups[1]);
        assert_eq!(unres.len(), 1);
        assert_eq!(unres[0].field, "y_zero");
        assert_eq!(unres[0].edge, "part_front");
        assert_eq!(unres[0].canonical_face, "+Z (TOP)");
    }

    #[test]
    fn pre_machined_token_parser_accepts_aliases_and_rejects_bogus() {
        let all_bool = parse_pre_machined_val(&EvalVal::Bool(true)).unwrap();
        assert_eq!(all_bool, PreMachinedFaces::all());

        let none_bool = parse_pre_machined_val(&EvalVal::Bool(false)).unwrap();
        assert!(!none_bool.any());

        let all_str = parse_pre_machined_val(&EvalVal::Ident("ALL".into())).unwrap();
        assert_eq!(all_str, PreMachinedFaces::all());

        let sides = parse_pre_machined_val(&EvalVal::Ident("xy".into())).unwrap();
        assert_eq!(sides.min, [true, true, false]);
        assert_eq!(sides.max, [true, true, false]);

        let aliases = parse_pre_machined_val(&EvalVal::List(vec![
            EvalVal::Str("-X".into()),
            EvalVal::Str("y_min".into()),
            EvalVal::Ident("Back".into()),
            EvalVal::Str("+z".into()),
        ]))
        .unwrap();
        assert_eq!(aliases.min, [true, true, false]);
        assert_eq!(aliases.max, [false, true, true]);

        let err = parse_pre_machined_val(&EvalVal::List(vec![
            EvalVal::Ident("left".into()),
            EvalVal::Ident("bogus".into()),
        ]))
        .unwrap_err();
        assert_eq!(err, vec!["bogus".to_string()]);
    }

    #[test]
    fn pre_machined_stock_projects_through_3d_flips_and_preserves_prior_cuts() {
        // Stock 120 x 100 x 80 -> canonical [-60,60] x [-50,50] x [-40,40].
        // Declare canonical `left` (-X), `rear` (+Y), and `top` (+Z) as pre_machined.
        // Setup 1 (+Z) faces +Z by 2.0mm -> canonical +Z moves to +38.0 (prior cut must win over raw +40.0!).
        // Setup 2 (-Z, flip_front_to_back): local X = +canon X, local Y = -canon Y ->
        //   local left (-X) = canon left (pre_machined -> -60.0),
        //   local front (-Y) = canon rear (pre_machined -> -50.0),
        //   local rear (+Y) = canon front (NOT pre_machined -> None!).
        // Setup 3 (+Y, stand_back_up): local X = +canon X, local Y = -canon Z ->
        //   local front (-Y) = canon top (machined by Op 1 face_mill -> -38.0, NOT -40.0!),
        //   local rear (+Y) = canon bottom (NOT pre_machined -> None!).
        let src = r#"
clearnc v1
program "PreMachinedFlip" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6" (95 HB)
  author: engineer
}
stock { form: block, size: (120mm, 100mm, 80mm), pre_machined: [left, rear, top] }
tools {
  tool fm50 { pocket: 1, type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }
}
setup "Op1 +Z" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -60mm }
  datum { work_offset: "G54", x_zero: part_left, y_zero: part_rear, z_zero: finished_top_face }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Z" {
    face_mill { tool: fm50, from_z: 2.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
setup "Op2 -Z" (axis: -Z) {
  workholding { type: vise, from_setup: 1, flip: "flip_front_to_back", jaw_top_z: -60mm }
  datum { work_offset: "G55", x_zero: part_left, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face -Z" {
    face_mill { tool: fm50, from_z: 0mm, to_z: -1.0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
setup "Op3 +Y" (axis: +Y) {
  workholding { type: vise, from_setup: 1, flip: "stand_back_up", jaw_top_z: -80mm }
  datum { work_offset: "G56", x_zero: part_left, y_zero: part_front, z_zero: stock_top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Face +Y" {
    face_mill { tool: fm50, from_z: 1.0mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, speed: 3000 rpm, feed: 900 mm/min, coolant: flood }
  }
}
"#;
        let prog = expand_src(src);

        let f1 = resolve_mill3_xy_datum(&prog, &prog.setups[0]);
        assert!(unresolved_part_datum_edges(&prog, &prog.setups[0]).is_empty());
        assert!((f1.resolved_part_edges.x_min.unwrap() - (-60.0)).abs() < 1e-6);
        assert_eq!(f1.resolved_part_edges.x_max, None);
        assert_eq!(f1.resolved_part_edges.y_min, None);
        assert!((f1.resolved_part_edges.y_max.unwrap() - 50.0).abs() < 1e-6);

        let f2 = resolve_mill3_xy_datum(&prog, &prog.setups[1]);
        assert!(unresolved_part_datum_edges(&prog, &prog.setups[1]).is_empty());
        assert!((f2.resolved_part_edges.x_min.unwrap() - (-60.0)).abs() < 1e-6);
        assert!((f2.resolved_part_edges.y_min.unwrap() - (-50.0)).abs() < 1e-6);
        assert_eq!(f2.resolved_part_edges.y_max, None);

        let f3 = resolve_mill3_xy_datum(&prog, &prog.setups[2]);
        assert!(unresolved_part_datum_edges(&prog, &prog.setups[2]).is_empty());
        assert!((f3.resolved_part_edges.x_min.unwrap() - (-60.0)).abs() < 1e-6);
        assert!(
            (f3.resolved_part_edges.y_min.unwrap() - (-38.0)).abs() < 1e-6,
            "Prior Op 1 face_mill (+38.0 -> local -38.0) must win over pre_machined raw bound (-40.0), got {:?}",
            f3.resolved_part_edges.y_min
        );
    }
}
