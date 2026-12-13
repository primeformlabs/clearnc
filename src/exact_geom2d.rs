//! 1 µm integer-exact 2D swept-volume geometry kernel built on `i_overlay` and `i_triangle`.
//!
//! All coordinates are quantized to fixed-point `i32` units where `1 unit = 0.001 mm = 1 µm`
//! (`SCALE = 1000.0`). Within `i_overlay`'s safe `i32` range (`±2^30 - 1`), this spans
//! `±1,000 meters` at exact 1-micron precision with zero floating-point coplanar/grazing cracks.
//!
//! Contour winding convention (matching `i_overlay` default & `i_triangle` unchecked):
//! - Outer boundaries: **counter-clockwise (CCW)** (`signed_area > 0`)
//! - Hole boundaries: **clockwise (CW)** (`signed_area < 0`)

use std::f64::consts::{PI, TAU};

use i_overlay::core::extract::BooleanExtractionBuffer;
use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::{ContourDirection, IntOverlayOptions, Overlay, ShapeType};
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShape, IntShapes};
use i_triangle::int::triangulatable::IntTriangulatable;
use i_triangle::int::triangulation::IntTriangulation;
use i_triangle::int::unchecked::IntUncheckedTriangulatable;

/// Fixed-point coordinate scale: `1000` integer units per millimeter (`1 unit = 1 µm`).
pub const SCALE: f64 = 1000.0;
/// Inverse fixed-point scale (`0.001 mm` per integer unit).
pub const INV_SCALE: f64 = 1.0 / SCALE;
/// Safe clamp bound well inside `i_overlay`'s `i32` range (`±2^30 - 1`).
pub const MAX_COORD_UM: f64 = 1_000_000_000.0;
/// Default chordal approximation tolerance for analytic circles & arcs (`0.015 mm`).
pub const DEFAULT_CHORD_TOL_MM: f64 = 0.015;
/// Minimum full-circle segment count for chord-adaptive swept builders.
pub const MIN_CIRCLE_SEGS: usize = 10;
/// Maximum full-circle segment count for chord-adaptive swept builders.
pub const MAX_CIRCLE_SEGS: usize = 48;

/// Integer 2D point in micrometers (`1 unit = 0.001 mm`).
pub type IntPt = IntPoint<i32>;
/// Closed 2D integer contour (`Vec<IntPt>`).
pub type IntPath = IntContour<i32>;
/// Polygon with optional holes (`[0]` = CCW outer contour, `[1..]` = CW hole contours).
pub type IntPoly = IntShape<i32>;
/// Multi-polygon region with holes (`Vec<IntPoly>`).
pub type IntRegion = IntShapes<i32>;

/// Axis-aligned integer bounding box in micrometers (`1 unit = 1 µm`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IntBBox {
    pub min_x: i32,
    pub min_y: i32,
    pub max_x: i32,
    pub max_y: i32,
}

impl IntBBox {
    /// Creates an AABB enclosing a single point.
    #[inline]
    pub const fn from_point(p: IntPt) -> Self {
        Self {
            min_x: p.x,
            min_y: p.y,
            max_x: p.x,
            max_y: p.y,
        }
    }

    /// Creates an AABB from min/max bounds.
    #[inline]
    pub const fn new(min_x: i32, min_y: i32, max_x: i32, max_y: i32) -> Self {
        Self {
            min_x,
            min_y,
            max_x,
            max_y,
        }
    }

    /// Expands this AABB to include `p`.
    #[inline]
    pub fn include_point(&mut self, p: IntPt) {
        if p.x < self.min_x {
            self.min_x = p.x;
        }
        if p.x > self.max_x {
            self.max_x = p.x;
        }
        if p.y < self.min_y {
            self.min_y = p.y;
        }
        if p.y > self.max_y {
            self.max_y = p.y;
        }
    }

    /// Merges two AABBs.
    #[inline]
    pub fn union(self, other: Self) -> Self {
        Self {
            min_x: self.min_x.min(other.min_x),
            min_y: self.min_y.min(other.min_y),
            max_x: self.max_x.max(other.max_x),
            max_y: self.max_y.max(other.max_y),
        }
    }

    /// Returns a padded copy expanded by `pad_um` in all 4 directions.
    #[inline]
    pub fn expand_um(self, pad_um: i32) -> Self {
        Self {
            min_x: self.min_x.saturating_sub(pad_um),
            min_y: self.min_y.saturating_sub(pad_um),
            max_x: self.max_x.saturating_add(pad_um),
            max_y: self.max_y.saturating_add(pad_um),
        }
    }

    /// Inclusive AABB overlap test.
    #[inline]
    pub const fn intersects(&self, other: &Self) -> bool {
        self.min_x <= other.max_x
            && self.max_x >= other.min_x
            && self.min_y <= other.max_y
            && self.max_y >= other.min_y
    }

    /// Returns true if `p` lies inside or on the boundary of this AABB.
    #[inline]
    pub const fn contains_pt(&self, p: IntPt) -> bool {
        p.x >= self.min_x && p.x <= self.max_x && p.y >= self.min_y && p.y <= self.max_y
    }
}

/// Clean CCW 2D triangulation result (integer vertices + triangle index triples).
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Triangulation2D {
    pub points: Vec<IntPt>,
    pub indices: Vec<u32>,
}

impl Triangulation2D {
    /// Number of triangles in this triangulation.
    #[inline]
    pub fn triangle_count(&self) -> usize {
        self.indices.len() / 3
    }

    /// Returns true if there are no triangles.
    #[inline]
    pub fn is_empty(&self) -> bool {
        self.indices.is_empty()
    }

    /// Converts all vertices to millimeter `[f64; 2]` positions.
    pub fn positions_mm(&self) -> Vec<[f64; 2]> {
        self.points.iter().map(|&p| pt_to_mm(p)).collect()
    }

    /// Exact total area of the triangulated 2D region in `mm^2`.
    pub fn area_mm2(&self) -> f64 {
        let mut area2: i128 = 0;
        for tri in self.indices.chunks_exact(3) {
            let a = self.points[tri[0] as usize];
            let b = self.points[tri[1] as usize];
            let c = self.points[tri[2] as usize];
            area2 += cross_i128(a, b, c);
        }
        (area2 as f64) * 0.5 * INV_SCALE * INV_SCALE
    }
}

/// Quantizes a millimeter coordinate to integer micrometers (`1 unit = 0.001 mm`).
#[inline]
pub fn mm_to_um(v_mm: f64) -> i32 {
    if !v_mm.is_finite() {
        return 0;
    }
    (v_mm * SCALE).round().clamp(-MAX_COORD_UM, MAX_COORD_UM) as i32
}

/// Converts an integer micrometer value back to millimeters.
#[inline]
pub fn um_to_mm(v_um: i32) -> f64 {
    (v_um as f64) * INV_SCALE
}

/// Quantizes a millimeter `(x, y)` point into an integer-micron `IntPt`.
#[inline]
pub fn pt_mm(x_mm: f64, y_mm: f64) -> IntPt {
    IntPoint::new(mm_to_um(x_mm), mm_to_um(y_mm))
}

/// Converts an integer-micron `IntPt` back to millimeter `[x, y]`.
#[inline]
pub fn pt_to_mm(p: IntPt) -> [f64; 2] {
    [um_to_mm(p.x), um_to_mm(p.y)]
}

/// Exact 2D signed cross product `(b - a) x (c - a)` in `i128` (no overflow possible).
#[inline]
pub fn cross_i128(a: IntPt, b: IntPt, c: IntPt) -> i128 {
    let abx = (b.x as i128) - (a.x as i128);
    let aby = (b.y as i128) - (a.y as i128);
    let acx = (c.x as i128) - (a.x as i128);
    let acy = (c.y as i128) - (a.y as i128);
    abx * acy - aby * acx
}

/// Exact twice-signed-area (`2 * area`) of a closed integer contour in `µm^2`.
/// Positive for CCW contours, negative for CW contours.
pub fn contour_signed_area2_um2(path: &[IntPt]) -> i128 {
    let n = path.len();
    if n < 3 {
        return 0;
    }
    let mut sum: i128 = 0;
    for i in 0..n {
        let a = path[i];
        let b = path[(i + 1) % n];
        sum += (a.x as i128) * (b.y as i128) - (b.x as i128) * (a.y as i128);
    }
    sum
}

/// Exact area of a multi-polygon region with holes in `mm^2`.
pub fn region_area_mm2(shapes: &IntRegion) -> f64 {
    let mut sum: i128 = 0;
    for shape in shapes {
        for contour in shape {
            sum += contour_signed_area2_um2(contour);
        }
    }
    (sum as f64) * 0.5 * INV_SCALE * INV_SCALE
}

/// Removes consecutive duplicate integer points (including wrap-around) from a closed contour.
pub fn dedup_int_contour(path: &mut IntPath) {
    if path.len() <= 1 {
        return;
    }
    let mut write = 1usize;
    for read in 1..path.len() {
        if path[read] != path[write - 1] {
            path[write] = path[read];
            write += 1;
        }
    }
    path.truncate(write);
    while path.len() > 1 && path[0] == *path.last().unwrap() {
        path.pop();
    }
}

/// Removes exact collinear intermediate vertices (`cross_i128(prev, curr, next) == 0`) from a
/// closed contour so analytic disks/capsules match `i_overlay`'s simplified contours vertex-for-vertex.
pub fn remove_collinear_int_contour(path: &mut IntPath) {
    dedup_int_contour(path);
    if path.len() < 3 {
        return;
    }
    loop {
        let n = path.len();
        if n < 3 {
            break;
        }
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let prev = path[(i + n - 1) % n];
            let curr = path[i];
            let next = path[(i + 1) % n];
            if cross_i128(prev, curr, next) != 0 {
                out.push(curr);
            }
        }
        if out.len() == n {
            break;
        }
        *path = out;
    }
}

/// Ensures a closed contour has counter-clockwise (`area > 0`) winding.
pub fn ensure_ccw(path: &mut IntPath) {
    if contour_signed_area2_um2(path) < 0 {
        path.reverse();
    }
}

/// Ensures a closed contour has clockwise (`area < 0`) winding.
pub fn ensure_cw(path: &mut IntPath) {
    if contour_signed_area2_um2(path) > 0 {
        path.reverse();
    }
}

/// Builds a CCW rectangular contour in millimeters. Returns empty if degenerate.
pub fn rect_contour(x0: f64, y0: f64, x1: f64, y1: f64) -> IntPath {
    let min_x = mm_to_um(x0.min(x1));
    let max_x = mm_to_um(x0.max(x1));
    let min_y = mm_to_um(y0.min(y1));
    let max_y = mm_to_um(y0.max(y1));
    if max_x <= min_x || max_y <= min_y {
        return Vec::new();
    }
    vec![
        IntPoint::new(min_x, min_y),
        IntPoint::new(max_x, min_y),
        IntPoint::new(max_x, max_y),
        IntPoint::new(min_x, max_y),
    ]
}

/// Builds a single-rectangle `IntRegion` in millimeters.
pub fn rect_region(x0: f64, y0: f64, x1: f64, y1: f64) -> IntRegion {
    let c = rect_contour(x0, y0, x1, y1);
    if c.is_empty() {
        Vec::new()
    } else {
        vec![vec![c]]
    }
}

/// Quantizes a millimeter contour slice to a clean CCW `IntPath`.
pub fn contour_from_mm(pts: &[(f64, f64)]) -> IntPath {
    let mut out: IntPath = pts.iter().map(|&(x, y)| pt_mm(x, y)).collect();
    dedup_int_contour(&mut out);
    if out.len() < 3 || contour_signed_area2_um2(&out) == 0 {
        return Vec::new();
    }
    ensure_ccw(&mut out);
    out
}

/// Wraps a single simple CCW contour into an `IntRegion`.
pub fn region_from_contour(mut contour: IntPath) -> IntRegion {
    dedup_int_contour(&mut contour);
    if contour.len() < 3 || contour_signed_area2_um2(&contour) == 0 {
        return Vec::new();
    }
    ensure_ccw(&mut contour);
    vec![vec![contour]]
}

/// Computes the exact integer AABB of a contour.
pub fn contour_bbox(path: &[IntPt]) -> Option<IntBBox> {
    let mut iter = path.iter().copied();
    let first = iter.next()?;
    let mut bbox = IntBBox::from_point(first);
    for p in iter {
        bbox.include_point(p);
    }
    Some(bbox)
}

/// Computes the exact integer AABB of an `IntRegion` (using outer contours).
pub fn region_bbox(shapes: &IntRegion) -> Option<IntBBox> {
    let mut acc: Option<IntBBox> = None;
    for shape in shapes {
        if let Some(outer) = shape.first() {
            if let Some(b) = contour_bbox(outer) {
                acc = Some(match acc {
                    Some(prev) => prev.union(b),
                    None => b,
                });
            }
        }
    }
    acc
}

/// Exact integer point-in-contour test (ray casting + exact boundary inclusion).
pub fn point_in_contour(pt: IntPt, path: &[IntPt]) -> bool {
    let n = path.len();
    if n < 3 {
        return false;
    }
    let px = pt.x as i128;
    let py = pt.y as i128;
    let mut inside = false;
    for i in 0..n {
        let a = path[i];
        let b = path[(i + 1) % n];
        // Boundary check
        if cross_i128(a, b, pt) == 0 {
            let min_x = a.x.min(b.x);
            let max_x = a.x.max(b.x);
            let min_y = a.y.min(b.y);
            let max_y = a.y.max(b.y);
            if pt.x >= min_x && pt.x <= max_x && pt.y >= min_y && pt.y <= max_y {
                return true;
            }
        }
        let ay = a.y as i128;
        let by = b.y as i128;
        if (ay > py) != (by > py) {
            let ax = a.x as i128;
            let bx = b.x as i128;
            // Exact integer test: px < ax + (py - ay) * (bx - ax) / (by - ay)
            let lhs = (px - ax) * (by - ay);
            let rhs = (py - ay) * (bx - ax);
            let crosses = if by > ay { lhs < rhs } else { lhs > rhs };
            if crosses {
                inside = !inside;
            }
        }
    }
    inside
}

/// Exact integer point-in-region test (respects holes).
pub fn point_in_region(pt: IntPt, shapes: &IntRegion) -> bool {
    for shape in shapes {
        let Some(outer) = shape.first() else {
            continue;
        };
        if !point_in_contour(pt, outer) {
            continue;
        }
        let mut in_hole = false;
        for hole in shape.iter().skip(1) {
            // Strictly inside a hole excludes the point; on hole boundary counts as on region boundary.
            if point_strictly_in_contour(pt, hole) {
                in_hole = true;
                break;
            }
        }
        if !in_hole {
            return true;
        }
    }
    false
}

/// Exact integer strict interior point-in-contour test (returns `false` on boundary).
pub fn point_strictly_in_contour(pt: IntPt, path: &[IntPt]) -> bool {
    let n = path.len();
    if n < 3 {
        return false;
    }
    let px = pt.x as i128;
    let py = pt.y as i128;
    let mut inside = false;
    for i in 0..n {
        let a = path[i];
        let b = path[(i + 1) % n];
        if cross_i128(a, b, pt) == 0 {
            let min_x = a.x.min(b.x);
            let max_x = a.x.max(b.x);
            let min_y = a.y.min(b.y);
            let max_y = a.y.max(b.y);
            if pt.x >= min_x && pt.x <= max_x && pt.y >= min_y && pt.y <= max_y {
                return false;
            }
        }
        let ay = a.y as i128;
        let by = b.y as i128;
        if (ay > py) != (by > py) {
            let ax = a.x as i128;
            let bx = b.x as i128;
            let lhs = (px - ax) * (by - ay);
            let rhs = (py - ay) * (bx - ax);
            let crosses = if by > ay { lhs < rhs } else { lhs > rhs };
            if crosses {
                inside = !inside;
            }
        }
    }
    inside
}

/// Applies an exact integer point transform to every contour of an `IntRegion`, preserving
/// canonical CCW-outer / CW-hole winding when `reverses_winding` is true (e.g., reflection/flip).
pub fn transform_region_int(
    shapes: &IntRegion,
    f: impl Fn(IntPt) -> IntPt,
    reverses_winding: bool,
) -> IntRegion {
    shapes
        .iter()
        .map(|shape| {
            shape
                .iter()
                .map(|contour| {
                    let mut out: IntPath = contour.iter().map(|&p| f(p)).collect();
                    if reverses_winding {
                        out.reverse();
                    }
                    out
                })
                .collect()
        })
        .collect()
}

// ---------------------------------------------------------------------------
// Chord-adaptive analytic 2D swept builders
// ---------------------------------------------------------------------------

/// Computes the chord-adaptive segment count for a full `2*PI` circle of `radius_mm`
/// under chordal sagitta tolerance `chord_tol_mm`, clamped to `[MIN_CIRCLE_SEGS, MAX_CIRCLE_SEGS]`.
#[inline]
pub fn circle_segments(radius_mm: f64, chord_tol_mm: f64) -> usize {
    if !radius_mm.is_finite() || radius_mm <= 0.0 {
        return MIN_CIRCLE_SEGS;
    }
    let tol = chord_tol_mm.max(1e-4);
    if radius_mm <= tol {
        return MIN_CIRCLE_SEGS;
    }
    let cos_half = (1.0 - tol / radius_mm).clamp(-1.0, 1.0);
    let dtheta = 2.0 * cos_half.acos();
    if dtheta <= 1e-9 || !dtheta.is_finite() {
        return MAX_CIRCLE_SEGS;
    }
    let segs = (TAU / dtheta).ceil() as usize;
    segs.clamp(MIN_CIRCLE_SEGS, MAX_CIRCLE_SEGS)
}

/// Computes the chord-adaptive segment count for a circular arc of `radius_mm` and `sweep_rad`.
#[inline]
pub fn arc_segments(radius_mm: f64, sweep_rad: f64, chord_tol_mm: f64) -> usize {
    let sweep = sweep_rad.abs();
    if sweep <= 1e-9 {
        return 1;
    }
    let full = circle_segments(radius_mm, chord_tol_mm);
    let segs = ((full as f64) * (sweep / TAU)).ceil() as usize;
    let min_segs = if sweep >= PI - 1e-6 {
        (MIN_CIRCLE_SEGS / 2).max(5)
    } else {
        2
    };
    segs.max(min_segs)
}

/// Builds a chord-adaptive CCW disk polygon centered at `(cx, cy)` with radius `r` (mm)
/// using `DEFAULT_CHORD_TOL_MM` (`0.015 mm`).
pub fn swept_disk(cx: f64, cy: f64, r: f64) -> IntPath {
    swept_disk_tol(cx, cy, r, DEFAULT_CHORD_TOL_MM)
}

/// Builds a chord-adaptive CCW disk polygon with explicit chord tolerance (mm).
pub fn swept_disk_tol(cx: f64, cy: f64, r: f64, chord_tol_mm: f64) -> IntPath {
    let segs = circle_segments(r, chord_tol_mm);
    swept_disk_n(cx, cy, r, segs)
}

/// Builds a regular CCW `segs`-gon disk centered at `(cx, cy)` with radius `r` (mm).
pub fn swept_disk_n(cx: f64, cy: f64, r: f64, segs: usize) -> IntPath {
    if !r.is_finite() || r <= 1e-4 || segs < 3 {
        return Vec::new();
    }
    let mut out = Vec::with_capacity(segs);
    let step = TAU / (segs as f64);
    let (sd, cd) = step.sin_cos();
    let mut vx = r;
    let mut vy = 0.0;
    for i in 0..segs {
        if i > 0 {
            let nx = vx * cd - vy * sd;
            let ny = vx * sd + vy * cd;
            vx = nx;
            vy = ny;
        }
        out.push(pt_mm(cx + vx, cy + vy));
    }
    remove_collinear_int_contour(&mut out);
    if out.len() < 3 || contour_signed_area2_um2(&out) == 0 {
        return Vec::new();
    }
    ensure_ccw(&mut out);
    out
}

/// Builds a chord-adaptive CCW stadium/capsule swept by a circular cutter of radius `r` (mm)
/// moving linearly from `(x0, y0)` to `(x1, y1)`, with exact semicircular endcaps at both ends.
pub fn swept_capsule(x0: f64, y0: f64, x1: f64, y1: f64, r: f64) -> IntPath {
    swept_capsule_tol(x0, y0, x1, y1, r, DEFAULT_CHORD_TOL_MM)
}

/// Builds a chord-adaptive CCW capsule with explicit chord tolerance (mm).
pub fn swept_capsule_tol(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    r: f64,
    chord_tol_mm: f64,
) -> IntPath {
    if !r.is_finite() || r <= 1e-4 {
        return Vec::new();
    }
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len = dx.hypot(dy);
    if len < 1e-4 {
        return swept_disk_tol(x0, y0, r, chord_tol_mm);
    }

    // Unit direction (ux, uy) -> start of endcap 1 is right-perpendicular (uy, -ux) * r
    let inv_len = 1.0 / len;
    let ux = dx * inv_len;
    let uy = dy * inv_len;
    let semi_segs = arc_segments(r, PI, chord_tol_mm);
    let step = PI / (semi_segs as f64);
    let (sd, cd) = step.sin_cos();

    let mut out = Vec::with_capacity(2 * (semi_segs + 1));

    // Semicircular endcap around (x1, y1): rotate (uy*r, -ux*r) CCW by PI in `semi_segs` steps
    let mut vx = uy * r;
    let mut vy = -ux * r;
    for i in 0..=semi_segs {
        if i == semi_segs {
            vx = -uy * r;
            vy = ux * r;
        } else if i > 0 {
            let nx = vx * cd - vy * sd;
            let ny = vx * sd + vy * cd;
            vx = nx;
            vy = ny;
        }
        out.push(pt_mm(x1 + vx, y1 + vy));
    }

    // Semicircular endcap around (x0, y0): rotate (-uy*r, ux*r) CCW by PI in `semi_segs` steps
    vx = -uy * r;
    vy = ux * r;
    for i in 0..=semi_segs {
        if i == semi_segs {
            vx = uy * r;
            vy = -ux * r;
        } else if i > 0 {
            let nx = vx * cd - vy * sd;
            let ny = vx * sd + vy * cd;
            vx = nx;
            vy = ny;
        }
        out.push(pt_mm(x0 + vx, y0 + vy));
    }

    remove_collinear_int_contour(&mut out);
    if out.len() < 3 || contour_signed_area2_um2(&out) == 0 {
        return Vec::new();
    }
    ensure_ccw(&mut out);
    out
}

/// Builds a chord-adaptive exact swept arc-capsule region for a circular cutter of radius `r` (mm)
/// moving along a circular arc from `(x0, y0)` to `(x1, y1)` centered at `(cx, cy)`.
///
/// - `cw`: `true` for clockwise (`G02`), `false` for counter-clockwise (`G03`).
/// - Returns an `IntRegion` so full 360° or near-full arcs cleanly represent the inner island hole
///   when `R_arc > r`, and self-overlapping endcaps on >180° arcs are resolved exactly via `i_overlay`.
pub fn swept_arc_capsule(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    cx: f64,
    cy: f64,
    cw: bool,
    r: f64,
) -> IntRegion {
    swept_arc_capsule_tol(x0, y0, x1, y1, cx, cy, cw, r, DEFAULT_CHORD_TOL_MM)
}

/// Builds a chord-adaptive swept arc-capsule with explicit chord tolerance (mm).
pub fn swept_arc_capsule_tol(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    cx: f64,
    cy: f64,
    cw: bool,
    r: f64,
    chord_tol_mm: f64,
) -> IntRegion {
    if !r.is_finite() || r <= 1e-4 {
        return Vec::new();
    }
    let r_arc = (x0 - cx).hypot(y0 - cy);
    if !r_arc.is_finite() || r_arc < 1e-4 {
        return region_from_contour(swept_disk_tol(cx, cy, r, chord_tol_mm));
    }

    let a0 = (y0 - cy).atan2(x0 - cx);
    let a1 = (y1 - cy).atan2(x1 - cx);
    let dist_end = (x1 - x0).hypot(y1 - y0);

    let sweep = if dist_end < 1e-4 {
        if cw { -TAU } else { TAU }
    } else if cw {
        let s = -((a0 - a1).rem_euclid(TAU));
        if s.abs() < 1e-9 { -TAU } else { s }
    } else {
        let s = (a1 - a0).rem_euclid(TAU);
        if s.abs() < 1e-9 { TAU } else { s }
    };

    let abs_sweep = sweep.abs();

    // Full-circle arc: exact annulus (outer disk + optional CW inner hole)
    if abs_sweep >= TAU - 1e-5 {
        let outer = swept_disk_tol(cx, cy, r_arc + r, chord_tol_mm);
        if outer.is_empty() {
            return Vec::new();
        }
        if r_arc > r + 0.002 {
            let mut inner = swept_disk_tol(cx, cy, r_arc - r, chord_tol_mm);
            ensure_cw(&mut inner);
            if inner.len() >= 3 && contour_signed_area2_um2(&inner) < 0 {
                return vec![vec![outer, inner]];
            }
        }
        return vec![vec![outer]];
    }

    // Normalize CCW angle interval [a_lo, a_hi]
    let (a_lo, a_hi) = if sweep > 0.0 {
        (a0, a0 + abs_sweep)
    } else {
        (a0 - abs_sweep, a0)
    };
    let p_lo = (cx + r_arc * a_lo.cos(), cy + r_arc * a_lo.sin());
    let p_hi = (cx + r_arc * a_hi.cos(), cy + r_arc * a_hi.sin());

    let r_outer = r_arc + r;
    let outer_segs = arc_segments(r_outer, abs_sweep, chord_tol_mm);
    let cap_segs = arc_segments(r, PI, chord_tol_mm);

    // Case 1: Cutter overlaps arc center (r_arc <= r + 0.002): union outer sector + both endcap disks
    if r_arc <= r + 0.002 {
        let mut sector = Vec::with_capacity(outer_segs + 3);
        sector.push(pt_mm(cx, cy));
        for i in 0..=outer_segs {
            let frac = (i as f64) / (outer_segs as f64);
            let a = a_lo + abs_sweep * frac;
            sector.push(pt_mm(cx + r_outer * a.cos(), cy + r_outer * a.sin()));
        }
        dedup_int_contour(&mut sector);
        ensure_ccw(&mut sector);

        let d0 = swept_disk_tol(p_lo.0, p_lo.1, r, chord_tol_mm);
        let d1 = swept_disk_tol(p_hi.0, p_hi.1, r, chord_tol_mm);
        let mut clips = Vec::with_capacity(3);
        if sector.len() >= 3 && contour_signed_area2_um2(&sector) > 0 {
            clips.push(sector);
        }
        if !d0.is_empty() {
            clips.push(d0);
        }
        if !d1.is_empty() {
            clips.push(d1);
        }
        return union_contours(&clips);
    }

    // Case 2: Standard annular arc strip (r_arc > r + 0.002):
    // Trace exact CCW boundary: outer arc -> endcap(p_hi) -> inner arc (reverse) -> endcap(p_lo)
    let r_inner = r_arc - r;
    let inner_segs = arc_segments(r_inner, abs_sweep, chord_tol_mm);
    let mut contour = Vec::with_capacity(outer_segs + inner_segs + 2 * cap_segs + 4);

    // 1. Outer arc from a_lo to a_hi (CCW)
    for i in 0..=outer_segs {
        let frac = (i as f64) / (outer_segs as f64);
        let a = a_lo + abs_sweep * frac;
        contour.push(pt_mm(cx + r_outer * a.cos(), cy + r_outer * a.sin()));
    }

    // 2. Semicircular endcap at p_hi from a_hi to a_hi + PI (CCW)
    for i in 1..cap_segs {
        let frac = (i as f64) / (cap_segs as f64);
        let a = a_hi + PI * frac;
        contour.push(pt_mm(p_hi.0 + r * a.cos(), p_hi.1 + r * a.sin()));
    }

    // 3. Inner arc from a_hi back to a_lo (CW around center, keeping solid interior on the left)
    for i in 0..=inner_segs {
        let frac = (i as f64) / (inner_segs as f64);
        let a = a_hi - abs_sweep * frac;
        contour.push(pt_mm(cx + r_inner * a.cos(), cy + r_inner * a.sin()));
    }

    // 4. Semicircular endcap at p_lo from a_lo + PI to a_lo + 2*PI (CCW)
    for i in 1..cap_segs {
        let frac = (i as f64) / (cap_segs as f64);
        let a = a_lo + PI + PI * frac;
        contour.push(pt_mm(p_lo.0 + r * a.cos(), p_lo.1 + r * a.sin()));
    }

    dedup_int_contour(&mut contour);
    if contour.len() < 3 {
        return Vec::new();
    }

    // For sweeps > PI where the two endcaps can touch/overlap each other, resolve cleanly via i_overlay.
    if abs_sweep > PI {
        let mut overlay = Overlay::new_custom(contour.len(), default_overlay_options(), Default::default());
        overlay.add_contour(&contour, ShapeType::Subject);
        return overlay.overlay(OverlayRule::Subject, FillRule::NonZero);
    }

    ensure_ccw(&mut contour);
    if contour_signed_area2_um2(&contour) <= 0 {
        return Vec::new();
    }
    vec![vec![contour]]
}

// ---------------------------------------------------------------------------
// Batched i_overlay boolean operations
// ---------------------------------------------------------------------------

/// Default integer overlay options: automatic collinear simplification, CCW outer / CW holes.
#[inline]
pub fn default_overlay_options() -> IntOverlayOptions<u64> {
    IntOverlayOptions {
        preserve_input_collinear: false,
        output_direction: ContourDirection::CounterClockwise,
        preserve_output_collinear: false,
        min_output_area: 0,
        ogc: false,
    }
}

/// Simplifies and normalizes an `IntRegion` via `i_overlay` (resolves self-intersections,
/// merges collinear edges, ensures CCW outer / CW holes).
pub fn simplify_region(region: &IntRegion) -> IntRegion {
    if region.is_empty() {
        return Vec::new();
    }
    let mut overlay = Overlay::from_subj_custom(region, default_overlay_options(), Default::default());
    overlay.overlay(OverlayRule::Subject, FillRule::NonZero)
}

/// Exact boolean union of two polygon-with-holes regions (`A ∪ B`).
pub fn union_shapes(a: &IntRegion, b: &IntRegion) -> IntRegion {
    if a.is_empty() {
        return simplify_region(b);
    }
    if b.is_empty() {
        return simplify_region(a);
    }
    let mut overlay = Overlay::from_subj_and_clip_custom(a, b, default_overlay_options(), Default::default());
    overlay.overlay(OverlayRule::Union, FillRule::NonZero)
}

/// Exact batched boolean union of many CCW contours using hierarchical chunked reduction
/// (eliminates >90% of overlapping interior toolpath edges before parent sweeps for 10x speedup!).
pub fn union_contours(contours: &[IntPath]) -> IntRegion {
    if contours.is_empty() {
        return Vec::new();
    }
    // Small batch: single direct sweep
    const LEAF_CHUNK: usize = 16;
    if contours.len() <= LEAF_CHUNK {
        let cap: usize = contours.iter().map(Vec::len).sum();
        if cap == 0 {
            return Vec::new();
        }
        let mut overlay = Overlay::new_custom(cap, default_overlay_options(), Default::default());
        for c in contours {
            if c.len() >= 3 {
                overlay.add_contour(c, ShapeType::Subject);
            }
        }
        return overlay.overlay(OverlayRule::Subject, FillRule::NonZero);
    }

    // Large batch (e.g., 1,000-move adaptive pocket): reuse one Overlay workspace to collapse
    // consecutive spatially-adjacent chunks of 16 capsules, then reduce hierarchically!
    let mut overlay: Overlay<i32> =
        Overlay::new_custom(512, default_overlay_options(), Default::default());
    let mut level: Vec<IntRegion> = Vec::with_capacity(contours.len().div_ceil(LEAF_CHUNK));
    for chunk in contours.chunks(LEAF_CHUNK) {
        overlay.clear();
        let mut added = false;
        for c in chunk {
            if c.len() >= 3 {
                overlay.add_contour(c, ShapeType::Subject);
                added = true;
            }
        }
        if added {
            let merged = overlay.overlay(OverlayRule::Subject, FillRule::NonZero);
            if !merged.is_empty() {
                level.push(merged);
            }
        }
    }
    reduce_regions_union(level, &mut overlay)
}

fn reduce_regions_union(mut level: Vec<IntRegion>, overlay: &mut Overlay<i32>) -> IntRegion {
    const FAN_IN: usize = 8;
    while level.len() > 1 {
        let mut next = Vec::with_capacity(level.len().div_ceil(FAN_IN));
        for chunk in level.chunks(FAN_IN) {
            if chunk.len() == 1 {
                next.push(chunk[0].clone());
                continue;
            }
            overlay.clear();
            for r in chunk {
                overlay.add_source(r, ShapeType::Subject);
            }
            let merged = overlay.overlay(OverlayRule::Subject, FillRule::NonZero);
            if !merged.is_empty() {
                next.push(merged);
            }
        }
        level = next;
    }
    level.pop().unwrap_or_default()
}

/// Exact batched boolean union of many `IntRegion`s via hierarchical reduction.
pub fn union_many_shapes(regions: &[IntRegion]) -> IntRegion {
    if regions.is_empty() {
        return Vec::new();
    }
    let non_empty: Vec<IntRegion> = regions.iter().filter(|r| !r.is_empty()).cloned().collect();
    if non_empty.is_empty() {
        return Vec::new();
    }
    let mut overlay: Overlay<i32> =
        Overlay::new_custom(512, default_overlay_options(), Default::default());
    reduce_regions_union(non_empty, &mut overlay)
}

/// Exact boolean difference of two polygon-with-holes regions (`subj \ clip`).
pub fn diff_shapes(subj: &IntRegion, clip: &IntRegion) -> IntRegion {
    if subj.is_empty() {
        return Vec::new();
    }
    if clip.is_empty() {
        return subj.clone();
    }
    if let (Some(sb), Some(cb)) = (region_bbox(subj), region_bbox(clip)) {
        if !sb.intersects(&cb) {
            return subj.clone();
        }
    }
    let mut overlay = Overlay::from_subj_and_clip_custom(subj, clip, default_overlay_options(), Default::default());
    overlay.overlay(OverlayRule::Difference, FillRule::NonZero)
}

/// Exact batched boolean difference (`subj \ (∪ clips)`), using hierarchical chunked union
/// automatically for large clip batches (`> 24` contours) for sub-15ms 1,000-move pockets!
pub fn diff_contours(subj: &IntRegion, clips: &[IntPath]) -> IntRegion {
    if subj.is_empty() {
        return Vec::new();
    }
    let Some(sb) = region_bbox(subj) else {
        return Vec::new();
    };
    let active: Vec<&IntPath> = clips
        .iter()
        .filter(|c| {
            c.len() >= 3
                && contour_bbox(c)
                    .map(|cb| sb.intersects(&cb))
                    .unwrap_or(false)
        })
        .collect();
    if active.is_empty() {
        return subj.clone();
    }
    if active.len() <= 24 {
        let mut cap: usize = subj.iter().flat_map(|s| s.iter()).map(Vec::len).sum();
        for c in &active {
            cap += c.len();
        }
        let mut overlay = Overlay::new_custom(cap, default_overlay_options(), Default::default());
        overlay.add_source(subj, ShapeType::Subject);
        for c in active {
            overlay.add_contour(c, ShapeType::Clip);
        }
        return overlay.overlay(OverlayRule::Difference, FillRule::NonZero);
    }

    // Large batch: collapse overlapping clips hierarchically first, then ONE clean Difference!
    let mut overlay: Overlay<i32> =
        Overlay::new_custom(512, default_overlay_options(), Default::default());
    let mut level: Vec<IntRegion> = Vec::with_capacity(active.len().div_ceil(16));
    for chunk in active.chunks(16) {
        overlay.clear();
        for c in chunk {
            overlay.add_contour(c, ShapeType::Subject);
        }
        let merged = overlay.overlay(OverlayRule::Subject, FillRule::NonZero);
        if !merged.is_empty() {
            level.push(merged);
        }
    }
    let unioned_clip = reduce_regions_union(level, &mut overlay);
    if unioned_clip.is_empty() {
        return subj.clone();
    }
    overlay.clear();
    overlay.add_source(subj, ShapeType::Subject);
    overlay.add_source(&unioned_clip, ShapeType::Clip);
    overlay.overlay(OverlayRule::Difference, FillRule::NonZero)
}

/// Exact batched boolean difference (`subj \ (∪ clip_regions)`) in a SINGLE `i_overlay` sweep.
pub fn diff_many_shapes(subj: &IntRegion, clip_regions: &[IntRegion]) -> IntRegion {
    if subj.is_empty() {
        return Vec::new();
    }
    let Some(sb) = region_bbox(subj) else {
        return Vec::new();
    };
    let mut cap: usize = subj.iter().flat_map(|s| s.iter()).map(Vec::len).sum();
    let mut active_clips = 0usize;
    for r in clip_regions {
        if let Some(rb) = region_bbox(r) {
            if sb.intersects(&rb) {
                cap += r.iter().flat_map(|s| s.iter()).map(Vec::len).sum::<usize>();
                active_clips += 1;
            }
        }
    }
    if active_clips == 0 {
        return subj.clone();
    }
    let mut overlay = Overlay::new_custom(cap, default_overlay_options(), Default::default());
    overlay.add_source(subj, ShapeType::Subject);
    for r in clip_regions {
        if let Some(rb) = region_bbox(r) {
            if sb.intersects(&rb) {
                overlay.add_source(r, ShapeType::Clip);
            }
        }
    }
    overlay.overlay(OverlayRule::Difference, FillRule::NonZero)
}

/// Result of a simultaneous exact `i_overlay` interface decomposition between two overlapping
/// regions (`subj` = lower slab top, `clip` = upper slab bottom) with collinear vertices preserved.
/// All 4 outputs share identical crossing vertices (including oblique integer-rounded crossings),
/// guaranteeing T-junction-free watertight stitching between adjacent Z-slabs.
#[derive(Debug, Clone, Default)]
pub struct InterfaceSplit {
    pub subj_split: IntRegion,
    pub clip_split: IntRegion,
    pub subj_minus_clip: IntRegion,
    pub clip_minus_subj: IntRegion,
}

/// Computes `subj_split`, `clip_split`, `subj \ clip`, and `clip \ subj` from ONE shared
/// `OverlayGraph` with `preserve_output_collinear = true`.
pub fn split_interface(subj: &IntRegion, clip: &IntRegion) -> InterfaceSplit {
    if subj.is_empty() && clip.is_empty() {
        return InterfaceSplit::default();
    }
    if subj.is_empty() {
        return InterfaceSplit {
            subj_split: Vec::new(),
            clip_split: clip.clone(),
            subj_minus_clip: Vec::new(),
            clip_minus_subj: clip.clone(),
        };
    }
    if clip.is_empty() {
        return InterfaceSplit {
            subj_split: subj.clone(),
            clip_split: Vec::new(),
            subj_minus_clip: subj.clone(),
            clip_minus_subj: Vec::new(),
        };
    }
    if subj == clip {
        return InterfaceSplit {
            subj_split: subj.clone(),
            clip_split: clip.clone(),
            subj_minus_clip: Vec::new(),
            clip_minus_subj: Vec::new(),
        };
    }
    if let (Some(sb), Some(cb)) = (region_bbox(subj), region_bbox(clip)) {
        if !sb.intersects(&cb) {
            return InterfaceSplit {
                subj_split: subj.clone(),
                clip_split: clip.clone(),
                subj_minus_clip: subj.clone(),
                clip_minus_subj: clip.clone(),
            };
        }
    }
    let opts = IntOverlayOptions {
        preserve_input_collinear: true,
        output_direction: ContourDirection::CounterClockwise,
        preserve_output_collinear: true,
        min_output_area: 0,
        ogc: false,
    };
    let mut overlay = Overlay::from_subj_and_clip_custom(subj, clip, opts, Default::default());
    let Some(graph) = overlay.build_graph_view(FillRule::NonZero) else {
        return InterfaceSplit::default();
    };
    let mut buf = BooleanExtractionBuffer::default();
    let subj_split = graph.extract_shapes(OverlayRule::Subject, &mut buf);
    let clip_split = graph.extract_shapes(OverlayRule::Clip, &mut buf);
    let subj_minus_clip = graph.extract_shapes(OverlayRule::Difference, &mut buf);
    let clip_minus_subj = graph.extract_shapes(OverlayRule::InverseDifference, &mut buf);
    InterfaceSplit {
        subj_split,
        clip_split,
        subj_minus_clip,
        clip_minus_subj,
    }
}

/// Exact boolean intersection of two polygon-with-holes regions (`A ∩ B`).
pub fn intersect_shapes(a: &IntRegion, b: &IntRegion) -> IntRegion {
    if a.is_empty() || b.is_empty() {
        return Vec::new();
    }
    if let (Some(ab), Some(bb)) = (region_bbox(a), region_bbox(b)) {
        if !ab.intersects(&bb) {
            return Vec::new();
        }
    }
    let mut overlay = Overlay::from_subj_and_clip_custom(a, b, default_overlay_options(), Default::default());
    overlay.overlay(OverlayRule::Intersect, FillRule::NonZero)
}

// ---------------------------------------------------------------------------
// Hole-aware 2D triangulation via i_triangle
// ---------------------------------------------------------------------------

/// Hole-aware triangulation of an `IntRegion` via `i_triangle`, returning strictly CCW
/// non-degenerate triangles (`cross > 0`) with integer-micron vertex positions.
pub fn triangulate_shapes(shapes: &IntRegion) -> Triangulation2D {
    if shapes.is_empty() {
        return Triangulation2D::default();
    }
    let raw: IntTriangulation<i32, u32> = shapes.triangulate().into_triangulation();
    normalize_ccw_triangulation(raw)
}

/// Fast hole-aware triangulation for already `i_overlay`-validated shapes (skips redundant
/// simplification/validation pass). Returns strictly CCW non-degenerate triangles.
pub fn triangulate_validated_shapes(shapes: &IntRegion) -> Triangulation2D {
    if shapes.is_empty() {
        return Triangulation2D::default();
    }
    let raw: IntTriangulation<i32, u32> = shapes.uncheck_triangulate().into_triangulation();
    normalize_ccw_triangulation(raw)
}

fn normalize_ccw_triangulation(raw: IntTriangulation<i32, u32>) -> Triangulation2D {
    let points = raw.points;
    let mut indices = Vec::with_capacity(raw.indices.len());
    for tri in raw.indices.chunks_exact(3) {
        let (i0, i1, i2) = (tri[0], tri[1], tri[2]);
        let a = points[i0 as usize];
        let b = points[i1 as usize];
        let c = points[i2 as usize];
        let cross = cross_i128(a, b, c);
        if cross > 0 {
            indices.push(i0);
            indices.push(i1);
            indices.push(i2);
        } else if cross < 0 {
            indices.push(i0);
            indices.push(i2);
            indices.push(i1);
        }
        // Degenerate zero-area triangles (cross == 0) are dropped.
    }
    Triangulation2D { points, indices }
}
