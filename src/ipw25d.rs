//! Unified Live 2.5D In-Process Workpiece (`LiveIpw25D`) for 3-Axis Milling.
//!
//! Combines:
//! 1. A compact fixed-point 2.5D heightfield (`i16` scaled at 0.01 mm, adaptive ~1.0–1.5 mm
//!    pitch capped at `<= 65,536` cells = 128 KiB) for fast O(1)/O(bbox) stock-top queries,
//!    stage recovery overrides, open-air checks, and local radial engagement estimation (`ae`).
//! 2. The exact analytical cleared-region ledger for zero-regression 3-axis compilation:
//!    - `outer_profile_cleared`: per-`(contour, stage_opt)` cleared `(leave_w, z_top, z_bot)` bands
//!    - `stage_pocket_cleared_segs`: per-`(contour, xform_sig, stage_idx)` roughed pocket zones
//!    - `trimmed_face_rim`: profile-aware trimmed face_mill scrap rim bounds & top Z
//!    - `rest_stock`: exact 2D swept-circle remaining-stock tracker (`RestStock2D`)

use std::collections::HashMap;
use std::f64::consts::TAU;

use crate::expander::ExpandedOp;
use crate::geom2d::point_in_polygon;
use crate::motion::Move;
use crate::rest_stock2d::{ClearedRecord, RestStock2D};

/// Heightfield quantization quantum (0.01 mm per `i16` LSB; covers ±327.67 mm).
pub const IPW_HEIGHT_SCALE_MM: f64 = 0.01;
const INV_HEIGHT_SCALE: f64 = 100.0;

/// Maximum cell budget for the compact 2.5D heightfield (`64 Ki` cells = 128 KiB of `i16`).
pub const IPW_MAX_CELLS: usize = 65_536;
/// Target default cell pitch in mm (adapts smoothly upward on huge plates to stay `<= 64k` cells).
pub const IPW_DEFAULT_PITCH_MM: f64 = 1.25;
/// Maximum cells along a single axis.
const MAX_AXIS_CELLS: usize = 512;

#[inline]
fn z_to_i16(z: f64) -> i16 {
    (z * INV_HEIGHT_SCALE)
        .round()
        .clamp(i16::MIN as f64, i16::MAX as f64) as i16
}

#[inline]
fn i16_to_z(h: i16) -> f64 {
    (h as f64) * IPW_HEIGHT_SCALE_MM
}

#[inline]
fn point_seg_dist_sq(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let l2 = dx * dx + dy * dy;
    if l2 <= 1e-12 {
        let ex = p.0 - a.0;
        let ey = p.1 - a.1;
        return ex * ex + ey * ey;
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / l2).clamp(0.0, 1.0);
    let qx = a.0 + t * dx;
    let qy = a.1 + t * dy;
    let ex = p.0 - qx;
    let ey = p.1 - qy;
    ex * ex + ey * ey
}

fn point_dist_to_segs(p: (f64, f64), segs: &[((f64, f64), (f64, f64))]) -> f64 {
    let mut best_sq = f64::INFINITY;
    for &(a, b) in segs {
        let d2 = point_seg_dist_sq(p, a, b);
        if d2 < best_sq {
            best_sq = d2;
        }
    }
    best_sq.sqrt()
}

/// Recorded XY cutting centerline zone & cut depth of a stage-split `pocket`/`rest_pocket`.
/// Used so subsequent split `profile_inside` finish passes never overrun the preceding stage's
/// roughed pocket boundary and always plunge in open air inside the roughed interior.
#[derive(Debug, Clone)]
pub struct StagePocketClearedZone {
    pub tool_r: f64,
    pub leave_w: f64,
    pub z_bottom: f64,
    pub bbox: (f64, f64, f64, f64),
    pub linear_bbox: Option<(f64, f64, f64, f64)>,
    pub segs: Vec<((f64, f64), (f64, f64))>,
    pub linear_segs: Vec<((f64, f64), (f64, f64))>,
}

impl StagePocketClearedZone {
    pub fn from_segs(
        tool_r: f64,
        leave_w: f64,
        z_bottom: f64,
        segs: Vec<((f64, f64), (f64, f64))>,
        linear_segs: Vec<((f64, f64), (f64, f64))>,
    ) -> Option<Self> {
        if segs.is_empty() || !z_bottom.is_finite() {
            return None;
        }
        let (mut x0, mut x1, mut y0, mut y1) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for &(a, b) in &segs {
            x0 = x0.min(a.0).min(b.0);
            x1 = x1.max(a.0).max(b.0);
            y0 = y0.min(a.1).min(b.1);
            y1 = y1.max(a.1).max(b.1);
        }
        let linear_bbox = if linear_segs.is_empty() {
            None
        } else {
            let (mut lx0, mut lx1, mut ly0, mut ly1) = (
                f64::INFINITY,
                f64::NEG_INFINITY,
                f64::INFINITY,
                f64::NEG_INFINITY,
            );
            for &(a, b) in &linear_segs {
                lx0 = lx0.min(a.0).min(b.0);
                lx1 = lx1.max(a.0).max(b.0);
                ly0 = ly0.min(a.1).min(b.1);
                ly1 = ly1.max(a.1).max(b.1);
            }
            Some((lx0, lx1, ly0, ly1))
        };
        Some(Self {
            tool_r,
            leave_w,
            z_bottom,
            bbox: (x0, x1, y0, y1),
            linear_bbox,
            segs,
            linear_segs,
        })
    }

    /// True if this roughed pocket stage actually cut at least as deep as `target_z`.
    pub fn covers_z(&self, target_z: f64) -> bool {
        self.z_bottom <= target_z + 0.05
    }

    /// True if a `profile_inside` finish point `pt` (with inward wall normal `inward_n`
    /// and tool radius `fin_tr`) lies within the wall-finish envelope backed by this roughed
    /// pocket stage.
    pub fn covers_wall_pt_with_normal(
        &self,
        pt: (f64, f64),
        inward_n: (f64, f64),
        fin_tr: f64,
        is_arc: bool,
        is_controller: bool,
    ) -> bool {
        let ctrl_shift = if is_controller { fin_tr } else { 0.0 };
        let shift = (ctrl_shift + self.leave_w + (self.tool_r - fin_tr).max(0.0)).max(0.0);
        let shifted = (pt.0 + inward_n.0 * shift, pt.1 + inward_n.1 * shift);
        let tol = 0.03;
        if shifted.0 < self.bbox.0 - tol
            || shifted.0 > self.bbox.1 + tol
            || shifted.1 < self.bbox.2 - tol
            || shifted.1 > self.bbox.3 + tol
        {
            return false;
        }
        let check_segs = if !is_arc && !self.linear_segs.is_empty() {
            &self.linear_segs
        } else {
            &self.segs
        };
        point_dist_to_segs(shifted, check_segs) <= tol
    }

    /// True if an interior open-air plunge / lead-in tool-center point `pt` lies strictly inside
    /// the already-roughed interior of this pocket stage (never past the roughed seam).
    pub fn covers_interior_pt(&self, pt: (f64, f64), fin_tr: f64) -> bool {
        let extra_r = (self.tool_r - fin_tr).max(0.0);
        let pad = extra_r + 0.05;
        let check_bbox = self.linear_bbox.unwrap_or(self.bbox);
        let in_lin_bbox = pt.0 >= check_bbox.0 - pad
            && pt.0 <= check_bbox.1 + pad
            && pt.1 >= check_bbox.2 - pad
            && pt.1 <= check_bbox.3 + pad;
        let in_full_bbox = pt.0 >= self.bbox.0 - pad
            && pt.0 <= self.bbox.1 + pad
            && pt.1 >= self.bbox.2 - pad
            && pt.1 <= self.bbox.3 + pad;
        if !in_full_bbox {
            return false;
        }
        let d = point_dist_to_segs(pt, &self.segs);
        d <= extra_r + 0.02
            || (in_lin_bbox
                && (d <= self.leave_w + extra_r + 0.05 || d <= (self.tool_r * 0.48 + extra_r)))
    }
}

/// Single stage-aware 2.5D In-Process Workpiece combining a compact fixed-point heightfield
/// (`i16` @ 0.01 mm, `<= 64k` cells) with the exact analytical cleared-region ledger.
#[derive(Debug, Clone)]
pub struct LiveIpw25D {
    x_min: f64,
    x_max: f64,
    y_min: f64,
    y_max: f64,
    nx: usize,
    ny: usize,
    dx: f64,
    dy: f64,
    initial_z: f64,
    min_z_bottom: f64,
    heights: Vec<i16>,

    // Unified analytical cleared-region ledger
    outer_profile_cleared: HashMap<(String, Option<usize>), Vec<(f64, f64, f64)>>,
    outer_profile_side_cleared: HashMap<(String, String, Option<usize>), Vec<(f64, f64, f64)>>,
    stage_pocket_cleared_segs: HashMap<(String, [i64; 7], usize), Vec<StagePocketClearedZone>>,
    trimmed_face_rim: Option<((f64, f64, f64, f64), f64)>,
    rest_stock: RestStock2D,
}

impl LiveIpw25D {
    /// Construct a new `LiveIpw25D` initialized across `[x_min, x_max] × [y_min, y_max]`
    /// with uniform top surface `initial_z` and stock bottom at `initial_z - stock_thickness`.
    /// Uses an adaptive ~1.0–1.5 mm pitch capped strictly at `<= 65,536` cells.
    pub fn new(
        x_min: f64,
        x_max: f64,
        y_min: f64,
        y_max: f64,
        initial_z: f64,
        stock_thickness: f64,
    ) -> Self {
        Self::with_pitch(
            x_min,
            x_max,
            y_min,
            y_max,
            initial_z,
            stock_thickness,
            IPW_DEFAULT_PITCH_MM,
        )
    }

    /// Construct a `LiveIpw25D` with an explicit target pitch (mm), still strictly capped at
    /// `IPW_MAX_CELLS` (`<= 65,536` cells).
    pub fn with_pitch(
        x_min: f64,
        x_max: f64,
        y_min: f64,
        y_max: f64,
        initial_z: f64,
        stock_thickness: f64,
        target_pitch_mm: f64,
    ) -> Self {
        let (lo_x, hi_x) = if x_max > x_min + 1e-3 {
            (x_min, x_max)
        } else {
            (x_min - 0.5, x_min + 0.5)
        };
        let (lo_y, hi_y) = if y_max > y_min + 1e-3 {
            (y_min, y_max)
        } else {
            (y_min - 0.5, y_min + 0.5)
        };
        let sx = (hi_x - lo_x).max(1.0);
        let sy = (hi_y - lo_y).max(1.0);
        let base_pitch = target_pitch_mm.clamp(0.25, 5.0);
        let min_pitch_for_budget = (sx * sy / (IPW_MAX_CELLS as f64)).sqrt();
        let pitch = base_pitch
            .max(min_pitch_for_budget)
            .max(sx / (MAX_AXIS_CELLS as f64))
            .max(sy / (MAX_AXIS_CELLS as f64))
            .max(1e-3);

        let mut nx = ((sx / pitch).ceil() as usize).clamp(4, MAX_AXIS_CELLS);
        let mut ny = ((sy / pitch).ceil() as usize).clamp(4, MAX_AXIS_CELLS);
        if nx * ny > IPW_MAX_CELLS {
            let scale = ((IPW_MAX_CELLS as f64) / ((nx * ny) as f64)).sqrt();
            nx = ((nx as f64 * scale).floor() as usize).clamp(4, MAX_AXIS_CELLS);
            ny = ((ny as f64 * scale).floor() as usize).clamp(4, MAX_AXIS_CELLS);
            while nx * ny > IPW_MAX_CELLS {
                if nx >= ny && nx > 4 {
                    nx -= 1;
                } else if ny > 4 {
                    ny -= 1;
                } else {
                    break;
                }
            }
        }
        let dx = sx / (nx as f64);
        let dy = sy / (ny as f64);
        let init_z = if initial_z.is_finite() { initial_z } else { 0.0 };
        let thick = stock_thickness.abs().max(1.0);
        let min_z_bottom = init_z - thick;
        let init_q = z_to_i16(init_z);

        Self {
            x_min: lo_x,
            x_max: hi_x,
            y_min: lo_y,
            y_max: hi_y,
            nx,
            ny,
            dx,
            dy,
            initial_z: init_z,
            min_z_bottom,
            heights: vec![init_q; nx * ny],
            outer_profile_cleared: HashMap::new(),
            outer_profile_side_cleared: HashMap::new(),
            stage_pocket_cleared_segs: HashMap::new(),
            trimmed_face_rim: None,
            rest_stock: RestStock2D::new(),
        }
    }

    /// Lightweight clone copying ONLY the heightfield grid and stock bounds (empty analytical
    /// ledgers). Used by engagement-aware feed modulation to simulate sequential material removal
    /// in ~15 microseconds without duplicating `RestStock2D` or `HashMap`s.
    pub fn clone_heightfield(&self) -> Self {
        Self {
            x_min: self.x_min,
            x_max: self.x_max,
            y_min: self.y_min,
            y_max: self.y_max,
            nx: self.nx,
            ny: self.ny,
            dx: self.dx,
            dy: self.dy,
            initial_z: self.initial_z,
            min_z_bottom: self.min_z_bottom,
            heights: self.heights.clone(),
            outer_profile_cleared: HashMap::new(),
            outer_profile_side_cleared: HashMap::new(),
            stage_pocket_cleared_segs: HashMap::new(),
            trimmed_face_rim: self.trimmed_face_rim,
            rest_stock: RestStock2D::new(),
        }
    }

    #[inline]
    pub fn dims(&self) -> (usize, usize) {
        (self.nx, self.ny)
    }

    #[inline]
    pub fn pitch_mm(&self) -> (f64, f64) {
        (self.dx, self.dy)
    }

    #[inline]
    pub fn cell_count(&self) -> usize {
        self.heights.len()
    }

    #[inline]
    pub fn bounds_xy(&self) -> (f64, f64, f64, f64) {
        (self.x_min, self.x_max, self.y_min, self.y_max)
    }

    #[inline]
    pub fn initial_z(&self) -> f64 {
        self.initial_z
    }

    #[inline]
    pub fn min_z_bottom(&self) -> f64 {
        self.min_z_bottom
    }

    /// Count of heightfield cells currently carved below `initial_z - 0.02 mm`.
    pub fn carved_cell_count(&self) -> usize {
        let thresh = z_to_i16(self.initial_z - 0.02);
        self.heights.iter().filter(|&&h| h < thresh).count()
    }

    #[inline]
    fn cell_x(&self, ix: usize) -> f64 {
        self.x_min + (ix as f64 + 0.5) * self.dx
    }

    #[inline]
    fn cell_y(&self, iy: usize) -> f64 {
        self.y_min + (iy as f64 + 0.5) * self.dy
    }

    #[inline]
    fn x_range_indices(&self, lo: f64, hi: f64) -> Option<(usize, usize)> {
        if hi < self.x_min || lo > self.x_max {
            return None;
        }
        let ix0 = (((lo - self.x_min) / self.dx).floor() as isize).clamp(0, (self.nx - 1) as isize) as usize;
        let ix1 = (((hi - self.x_min) / self.dx).floor() as isize).clamp(0, (self.nx - 1) as isize) as usize;
        Some((ix0.min(ix1), ix0.max(ix1)))
    }

    #[inline]
    fn y_range_indices(&self, lo: f64, hi: f64) -> Option<(usize, usize)> {
        if hi < self.y_min || lo > self.y_max {
            return None;
        }
        let iy0 = (((lo - self.y_min) / self.dy).floor() as isize).clamp(0, (self.ny - 1) as isize) as usize;
        let iy1 = (((hi - self.y_min) / self.dy).floor() as isize).clamp(0, (self.ny - 1) as isize) as usize;
        Some((iy0.min(iy1), iy0.max(iy1)))
    }

    // ------------------------------------------------------------------------
    // Heightfield Carving & Stage Recovery
    // ------------------------------------------------------------------------

    /// Carve an axis-aligned rectangle `[x0, x1] × [y0, y1]` down to `z_floor`.
    pub fn carve_rect(&mut self, x0: f64, x1: f64, y0: f64, y1: f64, z_floor: f64) {
        if !z_floor.is_finite() {
            return;
        }
        let (lx, hx) = (x0.min(x1), x0.max(x1));
        let (ly, hy) = (y0.min(y1), y0.max(y1));
        let (Some((ix0, ix1)), Some((iy0, iy1))) =
            (self.x_range_indices(lx, hx), self.y_range_indices(ly, hy))
        else {
            return;
        };
        let zq = z_to_i16(z_floor.max(self.min_z_bottom));
        let nx = self.nx;
        for iy in iy0..=iy1 {
            let cy = self.cell_y(iy);
            if cy < ly || cy > hy {
                continue;
            }
            let row = iy * nx;
            for ix in ix0..=ix1 {
                let cx = self.cell_x(ix);
                if cx >= lx && cx <= hx {
                    let cell = &mut self.heights[row + ix];
                    if zq < *cell {
                        *cell = zq;
                    }
                }
            }
        }
    }

    /// Carve a closed 2D polygon interior down to `z_floor`.
    pub fn carve_polygon(&mut self, poly: &[(f64, f64)], z_floor: f64) {
        if poly.len() < 3 || !z_floor.is_finite() {
            return;
        }
        let (mut lx, mut hx, mut ly, mut hy) = (
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        );
        for &(px, py) in poly {
            lx = lx.min(px);
            hx = hx.max(px);
            ly = ly.min(py);
            hy = hy.max(py);
        }
        let (Some((ix0, ix1)), Some((iy0, iy1))) =
            (self.x_range_indices(lx, hx), self.y_range_indices(ly, hy))
        else {
            return;
        };
        let zq = z_to_i16(z_floor.max(self.min_z_bottom));
        let nx = self.nx;
        for iy in iy0..=iy1 {
            let cy = self.cell_y(iy);
            let row = iy * nx;
            for ix in ix0..=ix1 {
                let cx = self.cell_x(ix);
                if point_in_polygon(cx, cy, poly) {
                    let cell = &mut self.heights[row + ix];
                    if zq < *cell {
                        *cell = zq;
                    }
                }
            }
        }
    }

    /// Carve a circular footprint centered at `(cx, cy)` with `radius` down to `z_floor`.
    pub fn carve_circle(&mut self, cx: f64, cy: f64, radius: f64, z_floor: f64) {
        if radius <= 1e-4 || !z_floor.is_finite() {
            return;
        }
        let (Some((ix0, ix1)), Some((iy0, iy1))) = (
            self.x_range_indices(cx - radius, cx + radius),
            self.y_range_indices(cy - radius, cy + radius),
        ) else {
            return;
        };
        let r_eff = radius;
        let r2 = r_eff * r_eff;
        let zq = z_to_i16(z_floor.max(self.min_z_bottom));
        let nx = self.nx;
        for iy in iy0..=iy1 {
            let py = self.cell_y(iy);
            let dy_c = py - cy;
            let dy2 = dy_c * dy_c;
            if dy2 > r2 {
                continue;
            }
            let row = iy * nx;
            for ix in ix0..=ix1 {
                let px = self.cell_x(ix);
                let dx_c = px - cx;
                if dx_c * dx_c + dy2 <= r2 {
                    let cell = &mut self.heights[row + ix];
                    if zq < *cell {
                        *cell = zq;
                    }
                }
            }
        }
    }

    /// Carve a swept-circle capsule along segment `(ax, ay) -> (bx, by)` with `tool_rad`
    /// down to `z_floor`.
    pub fn carve_segment(
        &mut self,
        ax: f64,
        ay: f64,
        bx: f64,
        by: f64,
        tool_rad: f64,
        z_floor: f64,
    ) {
        if tool_rad <= 1e-4 || !z_floor.is_finite() {
            return;
        }
        let seg_dx = bx - ax;
        let seg_dy = by - ay;
        let l2 = seg_dx * seg_dx + seg_dy * seg_dy;
        if l2 <= 1e-8 {
            self.carve_circle(bx, by, tool_rad, z_floor);
            return;
        }
        let pad = tool_rad;
        let (Some((ix0, ix1)), Some((iy0, iy1))) = (
            self.x_range_indices(ax.min(bx) - pad, ax.max(bx) + pad),
            self.y_range_indices(ay.min(by) - pad, ay.max(by) + pad),
        ) else {
            return;
        };
        let r2 = pad * pad;
        let inv_l2 = 1.0 / l2;
        let zq = z_to_i16(z_floor.max(self.min_z_bottom));
        let nx = self.nx;
        let x_min = self.x_min;
        let dx = self.dx;
        for iy in iy0..=iy1 {
            let py = self.cell_y(iy);
            let row = iy * nx;
            for ix in ix0..=ix1 {
                let idx = row + ix;
                if zq >= self.heights[idx] {
                    continue;
                }
                let px = x_min + (ix as f64 + 0.5) * dx;
                let t = (((px - ax) * seg_dx + (py - ay) * seg_dy) * inv_l2).clamp(0.0, 1.0);
                let ex = px - (ax + t * seg_dx);
                let ey = py - (ay + t * seg_dy);
                if ex * ex + ey * ey <= r2 {
                    self.heights[idx] = zq;
                }
            }
        }
    }

    /// Carve a swept-circle circular arc from `from` to `to` around `center` down to `z_floor`.
    pub fn carve_arc(
        &mut self,
        from: (f64, f64),
        to: (f64, f64),
        center: (f64, f64),
        cw: bool,
        tool_rad: f64,
        z_floor: f64,
    ) {
        if tool_rad <= 1e-4 || !z_floor.is_finite() {
            return;
        }
        let r = (from.0 - center.0).hypot(from.1 - center.1);
        if r <= 1e-4 {
            self.carve_segment(from.0, from.1, to.0, to.1, tool_rad, z_floor);
            return;
        }
        let a0 = (from.1 - center.1).atan2(from.0 - center.0);
        let a1 = (to.1 - center.1).atan2(to.0 - center.0);
        let mut sweep = if cw {
            -((a0 - a1).rem_euclid(TAU))
        } else {
            (a1 - a0).rem_euclid(TAU)
        };
        if sweep.abs() < 1e-6 && (from.0 - to.0).hypot(from.1 - to.1) < 1e-3 {
            sweep = if cw { -TAU } else { TAU };
        }
        let arc_len = r * sweep.abs();
        let max_chord = (tool_rad * 0.5).max(1.0);
        let steps = ((arc_len / max_chord).ceil() as usize).clamp(2, 48);
        let mut prev = from;
        for k in 1..=steps {
            let next = if k == steps {
                to
            } else {
                let ang = a0 + sweep * (k as f64 / steps as f64);
                (center.0 + r * ang.cos(), center.1 + r * ang.sin())
            };
            self.carve_segment(prev.0, prev.1, next.0, next.1, tool_rad, z_floor);
            prev = next;
        }
    }

    /// Sweep a slice of emitted `Move`s into the 2.5D heightfield for a given `tool_dia`.
    pub fn carve_moves(&mut self, moves: &[Move], tool_dia: f64, init_pos: (f64, f64, f64)) {
        let tool_rad = tool_dia * 0.5;
        if tool_rad <= 1e-4 || moves.is_empty() {
            return;
        }
        let (mut cx, mut cy, mut cz) = init_pos;
        for mv in moves {
            match mv.kind.as_str() {
                "rapid" => {
                    cx = mv.x.unwrap_or(cx);
                    cy = mv.y.unwrap_or(cy);
                    cz = mv.z.unwrap_or(cz);
                }
                "linear" => {
                    let nx = mv.x.unwrap_or(cx);
                    let ny = mv.y.unwrap_or(cy);
                    let nz = mv.z.unwrap_or(cz);
                    let z_cut = cz.min(nz);
                    if z_cut <= self.initial_z + 0.05 {
                        self.carve_segment(cx, cy, nx, ny, tool_rad, z_cut);
                    }
                    cx = nx;
                    cy = ny;
                    cz = nz;
                }
                "arc_cw" | "arc_ccw" => {
                    let nx = mv.x.unwrap_or(cx);
                    let ny = mv.y.unwrap_or(cy);
                    let nz = mv.z.unwrap_or(cz);
                    let z_cut = cz.min(nz);
                    if z_cut <= self.initial_z + 0.05 {
                        let center = (cx + mv.i.unwrap_or(0.0), cy + mv.j.unwrap_or(0.0));
                        self.carve_arc(
                            (cx, cy),
                            (nx, ny),
                            center,
                            mv.kind == "arc_cw",
                            tool_rad,
                            z_cut,
                        );
                    }
                    cx = nx;
                    cy = ny;
                    cz = nz;
                }
                "cycle_drill" | "cycle_peck" | "cycle_bore" | "cycle_ream" | "cycle_tap"
                | "cycle_helix_thread" => {
                    let nx = mv.x.unwrap_or(cx);
                    let ny = mv.y.unwrap_or(cy);
                    if let Some(zb) = mv.z {
                        self.carve_circle(nx, ny, tool_rad, zb);
                    }
                    cx = nx;
                    cy = ny;
                }
                _ => {}
            }
        }
    }

    /// Apply a multi-stage recovery surface Z override (e.g. `already_at_z` pre-machined face or
    /// `from_z` thicker stock) across either the entire workpiece (`region = None`) or a specific
    /// XY sub-region `Some((x_min, x_max, y_min, y_max))`.
    pub fn apply_stage_recovery_z(
        &mut self,
        region: Option<(f64, f64, f64, f64)>,
        recovery_z: f64,
    ) {
        if !recovery_z.is_finite() {
            return;
        }
        if recovery_z > self.initial_z {
            self.initial_z = recovery_z;
        }
        if recovery_z < self.min_z_bottom {
            self.min_z_bottom = recovery_z;
        }
        let zq = z_to_i16(recovery_z);
        match region {
            None => {
                for h in &mut self.heights {
                    *h = zq;
                }
            }
            Some((x0, x1, y0, y1)) => {
                let (lx, hx) = (x0.min(x1), x0.max(x1));
                let (ly, hy) = (y0.min(y1), y0.max(y1));
                let (Some((ix0, ix1)), Some((iy0, iy1))) =
                    (self.x_range_indices(lx, hx), self.y_range_indices(ly, hy))
                else {
                    return;
                };
                let nx = self.nx;
                for iy in iy0..=iy1 {
                    let cy = self.cell_y(iy);
                    if cy < ly || cy > hy {
                        continue;
                    }
                    let row = iy * nx;
                    for ix in ix0..=ix1 {
                        let cx = self.cell_x(ix);
                        if cx >= lx && cx <= hx {
                            self.heights[row + ix] = zq;
                        }
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // Heightfield Queries & Engagement Estimation
    // ------------------------------------------------------------------------

    /// Query the current stock top surface Z (mm) at `(x, y)`.
    /// Returns `min_z_bottom` when `(x, y)` lies strictly outside the stock footprint.
    #[inline]
    pub fn stock_top_z(&self, x: f64, y: f64) -> f64 {
        if x < self.x_min - 1e-6
            || x > self.x_max + 1e-6
            || y < self.y_min - 1e-6
            || y > self.y_max + 1e-6
        {
            return self.min_z_bottom;
        }
        let ix = (((x - self.x_min) / self.dx).floor() as isize).clamp(0, (self.nx - 1) as isize) as usize;
        let iy = (((y - self.y_min) / self.dy).floor() as isize).clamp(0, (self.ny - 1) as isize) as usize;
        i16_to_z(self.heights[iy * self.nx + ix])
    }

    /// Query the maximum (highest remaining) stock surface Z (mm) across `[x_min, x_max] × [y_min, y_max]`.
    /// Returns `min_z_bottom` if the query box does not overlap the stock footprint.
    pub fn region_stock_top_z(&self, x_min: f64, x_max: f64, y_min: f64, y_max: f64) -> f64 {
        let (lx, hx) = (x_min.min(x_max), x_min.max(x_max));
        let (ly, hy) = (y_min.min(y_max), y_min.max(y_max));
        let (Some((ix0, ix1)), Some((iy0, iy1))) =
            (self.x_range_indices(lx, hx), self.y_range_indices(ly, hy))
        else {
            return self.min_z_bottom;
        };
        let nx = self.nx;
        let mut best = i16::MIN;
        let mut any = false;
        for iy in iy0..=iy1 {
            let row = iy * nx;
            for ix in ix0..=ix1 {
                let h = self.heights[row + ix];
                if !any || h > best {
                    best = h;
                    any = true;
                }
            }
        }
        if any {
            i16_to_z(best)
        } else {
            self.min_z_bottom
        }
    }

    /// True if `(x, y, z)` is currently open air (either outside the stock footprint or strictly
    /// above the remaining stock top surface within `0.02 mm`).
    #[inline]
    pub fn is_open_air_at(&self, x: f64, y: f64, z: f64) -> bool {
        if x < self.x_min - 1e-6
            || x > self.x_max + 1e-6
            || y < self.y_min - 1e-6
            || y > self.y_max + 1e-6
        {
            return true;
        }
        self.stock_top_z(x, y) <= z + 0.02
    }

    /// Estimate peak radial engagement `ae` (mm, in `[0, 2 * tool_rad]`) along a cutting segment
    /// `(ax, ay) -> (bx, by)` at depth `z` with cutter radius `tool_rad`.
    ///
    /// Samples the leading semicircle across `N = 17` uniform perpendicular slices at multiple
    /// stations along the cut. Full-width slotting into solid returns `~2 * tool_rad`, side
    /// milling with stepover `w` returns `~w`, internal corners spike above nominal `w`, and
    /// open-air moves return `0.0`.
    pub fn estimate_radial_engagement(
        &self,
        ax: f64,
        ay: f64,
        bx: f64,
        by: f64,
        z: f64,
        tool_rad: f64,
    ) -> f64 {
        if tool_rad <= 1e-4 || !z.is_finite() {
            return 0.0;
        }
        let dx_s = bx - ax;
        let dy_s = by - ay;
        let len = dx_s.hypot(dy_s);
        if len <= 1e-5 {
            return 0.0;
        }
        let ux = dx_s / len;
        let uy = dy_s / len;
        let nx = -uy;
        let ny = ux;

        let n_stations: usize = if len < 2.0 {
            1
        } else if len < 10.0 {
            3
        } else {
            5
        };
        const N_SLICES: usize = 17;
        let z_thresh = z + 0.02;
        let tool_dia = 2.0 * tool_rad;
        let r_sample = tool_rad * 0.96;
        let mut max_ae = 0.0f64;

        for st in 0..n_stations {
            let t = if n_stations == 1 {
                0.5
            } else {
                0.15 + 0.75 * (st as f64 / (n_stations - 1) as f64)
            };
            let px = ax + dx_s * t;
            let py = ay + dy_s * t;
            let mut engaged = 0usize;
            for k in 0..N_SLICES {
                // Uniformly distributed perpendicular offsets s in (-r_sample, +r_sample)
                let frac = ((k as f64) + 0.5) / (N_SLICES as f64) * 2.0 - 1.0;
                let s = frac * r_sample;
                let fwd = (r_sample * r_sample - s * s).max(0.0).sqrt();
                let qx = px + ux * fwd + nx * s;
                let qy = py + uy * fwd + ny * s;
                if self.stock_top_z(qx, qy) > z_thresh {
                    engaged += 1;
                }
            }
            let ae = (engaged as f64 / N_SLICES as f64) * tool_dia;
            if ae > max_ae {
                max_ae = ae;
            }
        }
        max_ae.clamp(0.0, tool_dia)
    }

    // ------------------------------------------------------------------------
    // Unified Analytical Cleared-Region Ledger
    // ------------------------------------------------------------------------

    /// Record a completed `profile_outside` pass `(leave_w, z_top, z_bot)` for `(contour, stage)`.
    pub fn record_outer_profile_cleared(
        &mut self,
        contour: &str,
        stage: Option<usize>,
        leave_w: f64,
        z_top: f64,
        z_bot: f64,
    ) {
        self.outer_profile_cleared
            .entry((contour.to_string(), stage))
            .or_default()
            .push((leave_w, z_top, z_bot));
    }

    /// Record a completed partial-side `profile_outside` pass `(leave_w, z_top, z_bot)` for
    /// `(contour, side, stage)` where `side` is `"front"`, `"left"`, `"rear"`, or `"right"`.
    pub fn record_outer_profile_side_cleared(
        &mut self,
        contour: &str,
        side: &str,
        stage: Option<usize>,
        leave_w: f64,
        z_top: f64,
        z_bot: f64,
    ) {
        self.outer_profile_side_cleared
            .entry((contour.to_string(), side.to_string(), stage))
            .or_default()
            .push((leave_w, z_top, z_bot));
    }

    /// Exact check whether prior `profile_outside` clearing on `contour` (globally or in `stage`)
    /// already cleared the trimmed face rim down from `rim_z_top` to `z_bot`.
    pub fn outer_profile_cleared_covers_rim(
        &self,
        contour: &str,
        stage: Option<usize>,
        rim_z_top: f64,
        z_bot: f64,
    ) -> bool {
        if contour.is_empty() {
            return false;
        }
        let has_key = |sk: Option<usize>| -> bool {
            self.outer_profile_cleared
                .get(&(contour.to_string(), sk))
                .is_some_and(|hist| {
                    hist.iter()
                        .any(|&(_, hzt, hzb)| hzt >= rim_z_top - 1e-4 && hzb <= z_bot + 1e-6)
                })
        };
        has_key(None) || stage.is_some_and(|si| has_key(Some(si)))
    }

    /// Compute the minimum `leave_wall` already cleared across the full Z interval `[z_bot, z_top]`
    /// for `contour` (combining global `None` and optional `stage` history).
    pub fn min_outer_profile_cleared_lw(
        &self,
        contour: &str,
        stage: Option<usize>,
        z_top: f64,
        z_bot: f64,
    ) -> Option<f64> {
        if contour.is_empty() {
            return None;
        }
        let mut combined: Vec<(f64, f64, f64)> = Vec::new();
        if let Some(h) = self.outer_profile_cleared.get(&(contour.to_string(), None)) {
            combined.extend_from_slice(h);
        }
        if let Some(si) = stage {
            if let Some(h) = self.outer_profile_cleared.get(&(contour.to_string(), Some(si))) {
                combined.extend_from_slice(h);
            }
        }
        Self::min_lw_covering_z(&combined, z_top, z_bot)
    }

    /// Compute the minimum `leave_wall` already cleared across the full Z interval `[z_bot, z_top]`
    /// on `side` (`"front"`, `"left"`, `"rear"`, `"right"`) of `contour`, consulting both per-side
    /// records and full-perimeter `outer_profile_cleared` records.
    pub fn min_outer_profile_side_cleared_lw(
        &self,
        contour: &str,
        side: &str,
        stage: Option<usize>,
        z_top: f64,
        z_bot: f64,
    ) -> Option<f64> {
        if contour.is_empty() {
            return None;
        }
        let mut combined: Vec<(f64, f64, f64)> = Vec::new();
        if let Some(h) = self.outer_profile_cleared.get(&(contour.to_string(), None)) {
            combined.extend_from_slice(h);
        }
        if let Some(si) = stage {
            if let Some(h) = self.outer_profile_cleared.get(&(contour.to_string(), Some(si))) {
                combined.extend_from_slice(h);
            }
        }
        if let Some(h) = self
            .outer_profile_side_cleared
            .get(&(contour.to_string(), side.to_string(), None))
        {
            combined.extend_from_slice(h);
        }
        if let Some(si) = stage {
            if let Some(h) = self
                .outer_profile_side_cleared
                .get(&(contour.to_string(), side.to_string(), Some(si)))
            {
                combined.extend_from_slice(h);
            }
        }
        Self::min_lw_covering_z(&combined, z_top, z_bot)
    }

    fn min_lw_covering_z(
        combined: &[(f64, f64, f64)],
        z_top: f64,
        z_bot: f64,
    ) -> Option<f64> {
        if combined.is_empty() {
            return None;
        }
        let mut cands: Vec<f64> = combined.iter().map(|&(lw, _, _)| lw).collect();
        cands.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
        cands.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        let target_lo = z_bot.min(z_top);
        let target_hi = z_top.max(z_bot);
        for cand_lw in cands {
            let mut spans: Vec<(f64, f64)> = combined
                .iter()
                .filter(|&&(lw, _, _)| lw <= cand_lw + 1e-6)
                .map(|&(_, zt, zb)| (zb.min(zt), zt.max(zb)))
                .collect();
            spans.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            let mut covered_hi = target_lo;
            for (lo, hi) in spans {
                if hi < target_lo - 1e-4 {
                    continue;
                }
                if lo > covered_hi + 1e-4 {
                    break;
                }
                if hi > covered_hi {
                    covered_hi = hi;
                }
                if covered_hi >= target_hi - 1e-4 {
                    return Some(cand_lw);
                }
            }
        }
        None
    }

    /// Record a stage-clipped pocket clearing zone for `(contour, xsig, stage_idx)`.
    pub fn record_stage_pocket_cleared(
        &mut self,
        contour: &str,
        xsig: [i64; 7],
        stage_idx: usize,
        zone: StagePocketClearedZone,
    ) {
        self.stage_pocket_cleared_segs
            .entry((contour.to_string(), xsig, stage_idx))
            .or_default()
            .push(zone);
    }

    /// Collect all stage-clipped pocket clearing zones up through `max_stage_idx` that reach at
    /// least `z_bot`.
    pub fn stage_pocket_cleared_zones_up_to(
        &self,
        contour: &str,
        xsig: [i64; 7],
        max_stage_idx: usize,
        z_bot: f64,
    ) -> Vec<StagePocketClearedZone> {
        let mut out = Vec::new();
        for st_prev in 0..=max_stage_idx {
            if let Some(zs) = self
                .stage_pocket_cleared_segs
                .get(&(contour.to_string(), xsig, st_prev))
            {
                out.extend(zs.iter().filter(|z| z.covers_z(z_bot)).cloned());
            }
        }
        out
    }

    /// Record profile-aware `face_mill` trimmed bounds & uncut outer scrap rim top Z.
    pub fn record_trimmed_face_rim(&mut self, bounds: (f64, f64, f64, f64), rim_z_top: f64) {
        self.trimmed_face_rim = Some((
            bounds,
            self.trimmed_face_rim
                .map_or(rim_z_top, |(_, prev_z)| prev_z.max(rim_z_top)),
        ));
    }

    /// Inspect trimmed face rim `(bounds, uncut_rim_top_z)` if present.
    #[inline]
    pub fn trimmed_face_rim(&self) -> Option<((f64, f64, f64, f64), f64)> {
        self.trimmed_face_rim
    }

    /// True if a profile-aware `face_mill` left an uncut outer scrap rim.
    #[inline]
    pub fn has_trimmed_face_rim(&self) -> bool {
        self.trimmed_face_rim.is_some()
    }

    /// Borrow the exact 2D rest-stock tracker.
    #[inline]
    pub fn rest_stock(&self) -> &RestStock2D {
        &self.rest_stock
    }

    /// Mutably borrow the exact 2D rest-stock tracker.
    #[inline]
    pub fn rest_stock_mut(&mut self) -> &mut RestStock2D {
        &mut self.rest_stock
    }

    /// Record cutting moves into both the exact `RestStock2D` ledger (when `record_in_rest_stock`
    /// is true) and the compact 2.5D heightfield.
    #[allow(clippy::too_many_arguments)]
    pub fn record_op_moves(
        &mut self,
        op: &ExpandedOp,
        tool_name: &str,
        tool_dia: f64,
        tip_angle_deg: Option<f64>,
        is_twist_drill: bool,
        moves: &[Move],
        init_pos: (f64, f64, f64),
        record_in_rest_stock: bool,
    ) {
        if record_in_rest_stock {
            self.rest_stock.record_op_moves(
                op,
                tool_name,
                tool_dia,
                tip_angle_deg,
                is_twist_drill,
                moves,
                init_pos,
            );
        }
        self.carve_moves(moves, tool_dia, init_pos);
    }

    /// Take accumulated `RestStock2D` cleared records at setup finalization.
    pub fn take_rest_stock_records(&mut self) -> Vec<ClearedRecord> {
        std::mem::take(&mut self.rest_stock.records)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn heightfield_memory_is_bounded_and_carves_accurately() {
        let mut ipw = LiveIpw25D::new(-200.0, 200.0, -125.0, 125.0, 1.5, 25.0);
        assert!(ipw.cell_count() <= IPW_MAX_CELLS);
        let (dx, dy) = ipw.pitch_mm();
        assert!(dx >= 1.0 && dx <= 1.6, "unexpected dx={dx}");
        assert!(dy >= 1.0 && dy <= 1.6, "unexpected dy={dy}");

        // Face central region [-150, 150] x [-100, 100] to Z=0.0 (leaving outer rim at 1.5)
        ipw.carve_rect(-150.0, 150.0, -100.0, 100.0, 0.0);
        assert!((ipw.stock_top_z(0.0, 0.0) - 0.0).abs() < 0.02);
        assert!((ipw.stock_top_z(190.0, 0.0) - 1.5).abs() < 0.02);
        assert!((ipw.region_stock_top_z(-140.0, 140.0, -90.0, 90.0) - 0.0).abs() < 0.02);
        assert!((ipw.region_stock_top_z(160.0, 195.0, -50.0, 50.0) - 1.5).abs() < 0.02);

        // Carve pocket polygon down to Z=-10.0
        let poly = [(-40.0, -30.0), (40.0, -30.0), (40.0, 30.0), (-40.0, 30.0)];
        ipw.carve_polygon(&poly, -10.0);
        assert!((ipw.stock_top_z(0.0, 0.0) - (-10.0)).abs() < 0.02);
        assert!(ipw.is_open_air_at(0.0, 0.0, -5.0));
        assert!(!ipw.is_open_air_at(0.0, 0.0, -12.0));

        // Drill hole at (80, 0) R5 to Z=-20.0
        ipw.carve_circle(80.0, 0.0, 5.0, -20.0);
        assert!((ipw.stock_top_z(80.0, 0.0) - (-20.0)).abs() < 0.02);
    }

    #[test]
    fn radial_engagement_distinguishes_full_slot_side_cut_and_open_air() {
        let mut ipw = LiveIpw25D::new(-60.0, 60.0, -60.0, 60.0, 0.0, 20.0);
        let r = 5.0; // 10 mm tool

        // 1. Full slot in solid stock -> ae ~ 10 mm
        let full_ae = ipw.estimate_radial_engagement(-30.0, 0.0, 30.0, 0.0, -5.0, r);
        assert!(full_ae >= 8.5 && full_ae <= 10.01, "expected full-slot ae ~10, got {full_ae}");

        // Carve half-space y < 0 down to -5.0
        ipw.carve_rect(-60.0, 60.0, -60.0, 0.0, -5.0);

        // 2. Side cut with tool center at y = -2.5 -> top 2.5 mm of tool engages y > 0 -> ae ~ 2.5 mm
        let side_ae = ipw.estimate_radial_engagement(-30.0, -2.5, 30.0, -2.5, -5.0, r);
        assert!(side_ae >= 1.5 && side_ae <= 4.0, "expected side-cut ae ~2.5, got {side_ae}");

        // 3. Open air at y = -20.0 -> ae = 0.0
        let air_ae = ipw.estimate_radial_engagement(-30.0, -20.0, 30.0, -20.0, -5.0, r);
        assert!(air_ae < 0.1, "expected open-air ae ~0, got {air_ae}");
    }
}
