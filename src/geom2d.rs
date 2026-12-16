//! Pure-Rust 2D polygon, polyline-with-bulge, arc tessellation, scanline interval,
//! signed-distance, and offset geometry utilities for ClearNC v2.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::expander::{EvalVal, EvaluatedContour};

pub const DEFAULT_ARC_SEGS: usize = 12;
pub const DEFAULT_CIRCLE_SEGS: usize = 32;
pub const DEFAULT_CORNER_ARC_SEGS: usize = 8;

/// A 2D polyline vertex with an optional DXF-style arc bulge on the outgoing edge
/// to the next vertex (`bulge = tan(sweep_angle / 4)`; positive = CCW, negative = CW, 0 = line).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PolyVertex {
    pub x: f64,
    pub y: f64,
    #[serde(default)]
    pub bulge: f64,
}

impl PolyVertex {
    pub const fn new(x: f64, y: f64) -> Self {
        Self { x, y, bulge: 0.0 }
    }

    pub const fn with_bulge(x: f64, y: f64, bulge: f64) -> Self {
        Self { x, y, bulge }
    }
}

/// Signed area (positive for CCW, negative for CW) using the shoelace formula.
pub fn polygon_signed_area(pts: &[(f64, f64)]) -> f64 {
    if pts.len() < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..pts.len() {
        let j = (i + 1) % pts.len();
        sum += pts[i].0 * pts[j].1 - pts[j].0 * pts[i].1;
    }
    0.5 * sum
}

/// Returns `(x_min, x_max, y_min, y_max)` of a non-empty point slice.
pub fn polygon_bounds(pts: &[(f64, f64)]) -> Option<(f64, f64, f64, f64)> {
    if pts.is_empty() {
        return None;
    }
    let mut x0 = f64::INFINITY;
    let mut x1 = f64::NEG_INFINITY;
    let mut y0 = f64::INFINITY;
    let mut y1 = f64::NEG_INFINITY;
    for &(x, y) in pts {
        if x < x0 {
            x0 = x;
        }
        if x > x1 {
            x1 = x;
        }
        if y < y0 {
            y0 = y;
        }
        if y > y1 {
            y1 = y;
        }
    }
    Some((x0, x1, y0, y1))
}

/// Remove consecutive near-duplicate vertices (including wrap-around duplicate for closed loops).
pub fn dedup_ring(pts: &[(f64, f64)], eps: f64) -> Vec<(f64, f64)> {
    let eps2 = eps * eps;
    let mut out: Vec<(f64, f64)> = Vec::with_capacity(pts.len());
    for &p in pts {
        if let Some(&last) = out.last() {
            let dx = p.0 - last.0;
            let dy = p.1 - last.1;
            if dx * dx + dy * dy <= eps2 {
                continue;
            }
        }
        out.push(p);
    }
    while out.len() > 1 {
        let first = out[0];
        let last = *out.last().unwrap();
        let dx = first.0 - last.0;
        let dy = first.1 - last.1;
        if dx * dx + dy * dy <= eps2 {
            out.pop();
        } else {
            break;
        }
    }
    out
}

/// Check if a simple closed polygon is convex.
pub fn is_convex(pts: &[(f64, f64)]) -> bool {
    let n = pts.len();
    if n < 3 {
        return true;
    }
    let mut sign = 0.0f64;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        let c = pts[(i + 2) % n];
        let cross = (b.0 - a.0) * (c.1 - b.1) - (b.1 - a.1) * (c.0 - b.0);
        if cross.abs() > 1e-6 {
            if sign == 0.0 {
                sign = cross;
            } else if sign * cross < 0.0 {
                return false;
            }
        }
    }
    true
}

/// Tessellate a single bulge arc from `p0` to `p1` (excluding `p1` so loops stitch cleanly).
pub fn tessellate_arc_bulge(
    p0: (f64, f64),
    p1: (f64, f64),
    bulge: f64,
    arc_segs: usize,
) -> Vec<(f64, f64)> {
    if bulge.abs() < 1e-6 {
        return vec![p0];
    }
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;
    let chord = (dx * dx + dy * dy).sqrt();
    if chord < 1e-9 {
        return vec![p0];
    }
    let theta = 4.0 * bulge.atan();
    let half_theta = theta / 2.0;
    let sin_half = half_theta.sin();
    if sin_half.abs() < 1e-9 {
        return vec![p0];
    }
    let radius = (chord / (2.0 * sin_half)).abs();
    let h = chord / (2.0 * half_theta.tan());
    let mx = 0.5 * (p0.0 + p1.0);
    let my = 0.5 * (p0.1 + p1.1);
    let ux = dx / chord;
    let uy = dy / chord;
    // Left-hand perpendicular (-uy, ux); sign of h handles CCW (bulge > 0) vs CW (bulge < 0)
    let cx = mx - uy * h;
    let cy = my + ux * h;
    let a0 = (p0.1 - cy).atan2(p0.0 - cx);
    let segs = ((theta.abs() / (PI / 2.0)).ceil() as usize * arc_segs.max(4)).clamp(4, 64);
    let mut out = Vec::with_capacity(segs);
    for k in 0..segs {
        let frac = (k as f64) / (segs as f64);
        let ang = a0 + theta * frac;
        out.push((cx + radius * ang.cos(), cy + radius * ang.sin()));
    }
    out
}

/// Tessellate an arc from `p0` to `p1` given radius `r` and direction (`cw = true` for G02, `false` for G03).
pub fn tessellate_arc_rad(
    p0: (f64, f64),
    p1: (f64, f64),
    radius: f64,
    cw: bool,
    arc_segs: usize,
) -> Vec<(f64, f64)> {
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;
    let chord = (dx * dx + dy * dy).sqrt();
    let r = radius.abs();
    if chord < 1e-9 || r < chord * 0.5 - 1e-6 {
        return vec![p0];
    }
    let r_eff = r.max(chord * 0.5);
    let h = (r_eff * r_eff - 0.25 * chord * chord).max(0.0).sqrt();
    let mx = 0.5 * (p0.0 + p1.0);
    let my = 0.5 * (p0.1 + p1.1);
    let ux = dx / chord;
    let uy = dy / chord;
    // Positive radius chooses minor arc (<= 180 deg); negative radius chooses major arc (> 180 deg).
    let left_center = (!cw && radius > 0.0) || (cw && radius < 0.0);
    let sign = if left_center { 1.0 } else { -1.0 };
    let cx = mx - sign * uy * h;
    let cy = my + sign * ux * h;
    let a0 = (p0.1 - cy).atan2(p0.0 - cx);
    let a1 = (p1.1 - cy).atan2(p1.0 - cx);
    let mut sweep = a1 - a0;
    if cw {
        while sweep >= 0.0 {
            sweep -= 2.0 * PI;
        }
        if radius > 0.0 && sweep < -PI - 1e-5 {
            sweep += 2.0 * PI;
        }
    } else {
        while sweep <= 0.0 {
            sweep += 2.0 * PI;
        }
        if radius > 0.0 && sweep > PI + 1e-5 {
            sweep -= 2.0 * PI;
        }
    }
    let segs = ((sweep.abs() / (PI / 2.0)).ceil() as usize * arc_segs.max(4)).clamp(4, 64);
    let mut out = Vec::with_capacity(segs);
    for k in 0..segs {
        let frac = (k as f64) / (segs as f64);
        let ang = a0 + sweep * frac;
        out.push((cx + r_eff * ang.cos(), cy + r_eff * ang.sin()));
    }
    out
}

/// Tessellate a closed loop of `PolyVertex` (vertices with optional bulges) into a dense 2D polygon.
pub fn tessellate_loop(verts: &[PolyVertex], arc_segs: usize) -> Vec<(f64, f64)> {
    if verts.is_empty() {
        return Vec::new();
    }
    let n = verts.len();
    let mut out = Vec::with_capacity(n * 2);
    for i in 0..n {
        let v0 = verts[i];
        let v1 = verts[(i + 1) % n];
        if v0.bulge.abs() > 1e-6 {
            out.extend(tessellate_arc_bulge((v0.x, v0.y), (v1.x, v1.y), v0.bulge, arc_segs));
        } else {
            out.push((v0.x, v0.y));
        }
    }
    dedup_ring(&out, 1e-5)
}

/// Ray-casting point-in-polygon test.
pub fn point_in_polygon(x: f64, y: f64, poly: &[(f64, f64)]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[j];
        let intersect = ((yi > y) != (yj > y))
            && (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-30) + xi);
        if intersect {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Distance from point `(x, y)` to line segment `a..b`.
pub fn point_to_segment_dist(x: f64, y: f64, a: (f64, f64), b: (f64, f64)) -> f64 {
    let vx = b.0 - a.0;
    let vy = b.1 - a.1;
    let len2 = vx * vx + vy * vy;
    if len2 < 1e-12 {
        return ((x - a.0).powi(2) + (y - a.1).powi(2)).sqrt();
    }
    let t = (((x - a.0) * vx + (y - a.1) * vy) / len2).clamp(0.0, 1.0);
    let px = a.0 + t * vx;
    let py = a.1 + t * vy;
    ((x - px).powi(2) + (y - py).powi(2)).sqrt()
}

/// Exact signed distance to a closed polygon: negative inside, positive outside, 0 on boundary.
pub fn point_to_polygon_signed_dist(x: f64, y: f64, poly: &[(f64, f64)]) -> f64 {
    let n = poly.len();
    if n < 3 {
        return f64::INFINITY;
    }
    let mut min_d = f64::INFINITY;
    for i in 0..n {
        let d = point_to_segment_dist(x, y, poly[i], poly[(i + 1) % n]);
        if d < min_d {
            min_d = d;
        }
    }
    if point_in_polygon(x, y, poly) {
        -min_d
    } else {
        min_d
    }
}

/// Exact horizontal scanline intersection intervals `(x_left, x_right)` inside a simple polygon at `y`.
/// Works for arbitrary convex and concave polygons (L-shapes, U-shapes, stepped pockets, etc.).
pub fn polygon_x_intervals_at_y(poly: &[(f64, f64)], y: f64) -> Vec<(f64, f64)> {
    let n = poly.len();
    if n < 3 {
        return Vec::new();
    }
    // Slight deterministic perturbation if y lands exactly on a vertex to avoid double-counting.
    let y_eval = if poly.iter().any(|&(_, py)| (py - y).abs() < 1e-7) {
        y + 1.37e-5
    } else {
        y
    };
    let mut xs: Vec<f64> = Vec::new();
    for i in 0..n {
        let (x0, y0) = poly[i];
        let (x1, y1) = poly[(i + 1) % n];
        if (y0 <= y_eval && y1 > y_eval) || (y1 <= y_eval && y0 > y_eval) {
            let t = (y_eval - y0) / (y1 - y0);
            xs.push(x0 + t * (x1 - x0));
        }
    }
    xs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let mut intervals = Vec::new();
    let mut i = 0;
    while i + 1 < xs.len() {
        let a = xs[i];
        let b = xs[i + 1];
        if b - a > 1e-4 {
            intervals.push((a, b));
        }
        i += 2;
    }
    intervals
}

/// Offset a simple closed polygon by `offset` mm (`offset > 0` expands outward, `offset < 0` shrinks inward).
/// Returns a CCW polygon, or an empty `Vec` if an inward offset collapses the polygon.
pub fn offset_polygon(raw_pts: &[(f64, f64)], offset: f64) -> Vec<(f64, f64)> {
    let mut pts = dedup_ring(raw_pts, 1e-5);
    if pts.len() < 3 {
        return Vec::new();
    }
    if offset.abs() < 1e-6 {
        if polygon_signed_area(&pts) < 0.0 {
            pts.reverse();
        }
        return pts;
    }
    let orig_area = polygon_signed_area(&pts);
    if orig_area.abs() < 1e-4 {
        return Vec::new();
    }
    if orig_area < 0.0 {
        pts.reverse();
    }

    // Build outward edge normals (for CCW polygon, right-hand normal is outward: (dy/len, -dx/len)).
    let n = pts.len();
    let mut edges: Vec<((f64, f64), (f64, f64), (f64, f64))> = Vec::with_capacity(n);
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        let dx = b.0 - a.0;
        let dy = b.1 - a.1;
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-6 {
            continue;
        }
        let nx = dy / len;
        let ny = -dx / len;
        let oa = (a.0 + nx * offset, a.1 + ny * offset);
        let ob = (b.0 + nx * offset, b.1 + ny * offset);
        edges.push((oa, ob, (nx, ny)));
    }
    let m = edges.len();
    if m < 3 {
        return Vec::new();
    }

    let miter_limit = offset.abs() * 2.5 + 1e-3;
    let mut out = Vec::with_capacity(m);
    for i in 0..m {
        let prev = edges[(i + m - 1) % m];
        let curr = edges[i];
        let orig_v = pts[i % n];
        if let Some(ix) = line_intersect(prev.0, prev.1, curr.0, curr.1) {
            let d = ((ix.0 - orig_v.0).powi(2) + (ix.1 - orig_v.1).powi(2)).sqrt();
            if d <= miter_limit {
                out.push(ix);
            } else {
                // Bevel sharp spikes to stay within miter limit
                out.push(prev.1);
                out.push(curr.0);
            }
        } else {
            // Parallel edges
            out.push(curr.0);
        }
    }

    let out = dedup_ring(&out, 1e-4);
    if out.len() < 3 {
        return Vec::new();
    }
    let new_area = polygon_signed_area(&out);
    if offset < 0.0 {
        // Inward offset must stay positive area and smaller than original
        if new_area <= 0.1 || new_area >= orig_area.abs() {
            return Vec::new();
        }
        // Sanity check: for inward offset, ensure centroid / vertices are still inside original polygon
        let inside_count = out.iter().filter(|&&(x, y)| point_in_polygon(x, y, &pts)).count();
        if inside_count * 2 < out.len() {
            return Vec::new();
        }
    } else if new_area <= 0.1 {
        return Vec::new();
    }
    out
}

fn line_intersect(
    a0: (f64, f64),
    a1: (f64, f64),
    b0: (f64, f64),
    b1: (f64, f64),
) -> Option<(f64, f64)> {
    let r = (a1.0 - a0.0, a1.1 - a0.1);
    let s = (b1.0 - b0.0, b1.1 - b0.1);
    let denom = r.0 * s.1 - r.1 * s.0;
    if denom.abs() < 1e-9 {
        return None;
    }
    let qp = (b0.0 - a0.0, b0.1 - a0.1);
    let t = (qp.0 * s.1 - qp.1 * s.0) / denom;
    Some((a0.0 + t * r.0, a0.1 + t * r.1))
}

/// Minimum bounding-box span of a polygon (used for pocket tool fit check).
pub fn polygon_min_span(pts: &[(f64, f64)]) -> Option<f64> {
    let (x0, x1, y0, y1) = polygon_bounds(pts)?;
    let dx = (x1 - x0).max(0.0);
    let dy = (y1 - y0).max(0.0);
    Some(dx.min(dy))
}

/// Parse a list of vertices (`[(x, y), (x, y, bulge), vertex(x: ..., y: ..., bulge: ...)]`)
/// with an optional parallel `bulges: [...]` list into `Vec<PolyVertex>`.
pub fn parse_eval_vertices(
    pts_val: Option<&EvalVal>,
    bulges_val: Option<&EvalVal>,
) -> Vec<PolyVertex> {
    let mut verts = Vec::new();
    let Some(EvalVal::List(items)) = pts_val else {
        return verts;
    };
    let bulges: Vec<f64> = match bulges_val {
        Some(EvalVal::List(bs)) => bs
            .iter()
            .map(|b| b.as_qty().map(|q| q.value).unwrap_or(0.0))
            .collect(),
        _ => Vec::new(),
    };
    for (idx, item) in items.iter().enumerate() {
        match item {
            EvalVal::Tuple(t) if t.len() >= 2 => {
                if let (Some(xq), Some(yq)) = (t[0].as_qty(), t[1].as_qty()) {
                    let b = t
                        .get(2)
                        .and_then(EvalVal::as_qty)
                        .map(|q| q.value)
                        .or_else(|| bulges.get(idx).copied())
                        .unwrap_or(0.0);
                    verts.push(PolyVertex::with_bulge(xq.value, yq.value, b));
                }
            }
            EvalVal::Call { name, args, kwargs } if name == "vertex" || name == "pt" => {
                let x = kwargs
                    .get("x")
                    .or_else(|| args.first())
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value);
                let y = kwargs
                    .get("y")
                    .or_else(|| args.get(1))
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value);
                let b = kwargs
                    .get("bulge")
                    .or_else(|| args.get(2))
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value)
                    .or_else(|| bulges.get(idx).copied())
                    .unwrap_or(0.0);
                if let (Some(xv), Some(yv)) = (x, y) {
                    verts.push(PolyVertex::with_bulge(xv, yv, b));
                }
            }
            _ => {}
        }
    }
    verts
}

/// Check if a contour is marked `pre_offset: true` (meaning coordinates are already tool-center paths).
pub fn contour_is_pre_offset(cont: &EvaluatedContour) -> bool {
    cont.items.iter().any(|it| {
        it.fields
            .get("pre_offset")
            .and_then(EvalVal::as_bool)
            .unwrap_or(false)
    })
}

/// Convert any `EvaluatedContour` (`rect`, `circle`, `polygon`, `polyline`, `slot`, or
/// `start`/`line`/`arc` sequence) into a CCW closed 2D polygon in contour-local coordinates.
pub fn contour_to_polygon(cont: &EvaluatedContour) -> Option<Vec<(f64, f64)>> {
    // 1. Primitive items: rect, circle, polygon, polyline, slot
    for it in &cont.items {
        match it.kind.as_str() {
            "rect" => {
                let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
                let (w, h) = tuple_xy(it.fields.get("size")).unwrap_or((40.0, 40.0));
                let hx = (w / 2.0).max(0.1);
                let hy = (h / 2.0).max(0.1);
                let cr = q_or(it.fields.get("corner_rad"), 0.0).clamp(0.0, (hx.min(hy) - 0.05).max(0.0));
                let pts = if cr > 0.25 {
                    let corners = [
                        (cx + hx - cr, cy - hy + cr, -PI / 2.0, 0.0),
                        (cx + hx - cr, cy + hy - cr, 0.0, PI / 2.0),
                        (cx - hx + cr, cy + hy - cr, PI / 2.0, PI),
                        (cx - hx + cr, cy - hy + cr, PI, 1.5 * PI),
                    ];
                    let mut p = Vec::with_capacity(4 * (DEFAULT_CORNER_ARC_SEGS + 1));
                    for (acx, acy, a0, a1) in corners {
                        for s in 0..=DEFAULT_CORNER_ARC_SEGS {
                            let a = a0 + (a1 - a0) * (s as f64) / (DEFAULT_CORNER_ARC_SEGS as f64);
                            p.push((acx + cr * a.cos(), acy + cr * a.sin()));
                        }
                    }
                    dedup_ring(&p, 1e-5)
                } else {
                    vec![
                        (cx - hx, cy - hy),
                        (cx + hx, cy - hy),
                        (cx + hx, cy + hy),
                        (cx - hx, cy + hy),
                    ]
                };
                return Some(pts);
            }
            "circle" => {
                let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
                let rad = (q_or(it.fields.get("dia"), 20.0) / 2.0).max(0.1);
                let pts = (0..DEFAULT_CIRCLE_SEGS)
                    .map(|k| {
                        let a = 2.0 * PI * (k as f64) / (DEFAULT_CIRCLE_SEGS as f64);
                        (cx + rad * a.cos(), cy + rad * a.sin())
                    })
                    .collect();
                return Some(pts);
            }
            "polygon" | "polyline" => {
                let raw_pts = it
                    .fields
                    .get("points")
                    .or_else(|| it.fields.get("vertices"));
                let verts = parse_eval_vertices(raw_pts, it.fields.get("bulges"));
                if verts.len() >= 3 {
                    let mut pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
                    if polygon_signed_area(&pts) < 0.0 {
                        pts.reverse();
                    }
                    if pts.len() >= 3 {
                        return Some(pts);
                    }
                }
            }
            "slot" => {
                // Obround / stadium slot between `from` and `to` (or `center`, `length`, `width`, `angle`)
                let width = q_or(it.fields.get("width"), 10.0).max(0.5);
                let r = width / 2.0;
                let (p0, p1) = if let (Some(a), Some(b)) =
                    (tuple_xy(it.fields.get("from")), tuple_xy(it.fields.get("to")))
                {
                    (a, b)
                } else {
                    let (cx, cy) = tuple_xy(it.fields.get("center")).unwrap_or((0.0, 0.0));
                    let len = (q_or(it.fields.get("length"), 30.0) - width).max(0.1);
                    let ang = q_or(it.fields.get("angle"), 0.0).to_radians();
                    let dx = 0.5 * len * ang.cos();
                    let dy = 0.5 * len * ang.sin();
                    ((cx - dx, cy - dy), (cx + dx, cy + dy))
                };
                let dx = p1.0 - p0.0;
                let dy = p1.1 - p0.1;
                let ang = dy.atan2(dx);
                let mut pts = Vec::with_capacity(2 * (DEFAULT_CORNER_ARC_SEGS + 1));
                for s in 0..=DEFAULT_CORNER_ARC_SEGS {
                    let a = (ang - PI / 2.0) + PI * (s as f64) / (DEFAULT_CORNER_ARC_SEGS as f64);
                    pts.push((p1.0 + r * a.cos(), p1.1 + r * a.sin()));
                }
                for s in 0..=DEFAULT_CORNER_ARC_SEGS {
                    let a = (ang + PI / 2.0) + PI * (s as f64) / (DEFAULT_CORNER_ARC_SEGS as f64);
                    pts.push((p0.0 + r * a.cos(), p0.1 + r * a.sin()));
                }
                let mut pts = dedup_ring(&pts, 1e-5);
                if polygon_signed_area(&pts) < 0.0 {
                    pts.reverse();
                }
                return Some(pts);
            }
            _ => {}
        }
    }

    // 2. Path-style contour: sequence of start / line / arc items
    let mut path_pts: Vec<(f64, f64)> = Vec::new();
    let mut prev: Option<(f64, f64)> = None;
    for it in &cont.items {
        if !matches!(it.kind.as_str(), "start" | "line" | "arc") {
            continue;
        }
        let Some(pt) = tuple_xy(it.fields.get("point")) else {
            continue;
        };
        match it.kind.as_str() {
            "start" => {
                path_pts.push(pt);
                prev = Some(pt);
            }
            "line" => {
                if prev.is_none() {
                    path_pts.push(pt);
                } else {
                    path_pts.push(pt);
                }
                prev = Some(pt);
            }
            "arc" => {
                if let Some(p0) = prev {
                    if let Some(b) = it.fields.get("bulge").and_then(EvalVal::as_qty).map(|q| q.value) {
                        let arc_pts = tessellate_arc_bulge(p0, pt, b, DEFAULT_ARC_SEGS);
                        if arc_pts.len() > 1 {
                            path_pts.extend_from_slice(&arc_pts[1..]);
                        }
                        path_pts.push(pt);
                    } else if let Some(r) = it.fields.get("rad").and_then(EvalVal::as_qty).map(|q| q.value) {
                        let cw = it.fields.get("direction").and_then(EvalVal::as_str) == Some("cw");
                        let arc_pts = tessellate_arc_rad(p0, pt, r, cw, DEFAULT_ARC_SEGS);
                        if arc_pts.len() > 1 {
                            path_pts.extend_from_slice(&arc_pts[1..]);
                        }
                        path_pts.push(pt);
                    } else {
                        path_pts.push(pt);
                    }
                } else {
                    path_pts.push(pt);
                }
                prev = Some(pt);
            }
            _ => {}
        }
    }
    let mut cleaned = dedup_ring(&path_pts, 1e-5);
    if cleaned.len() >= 3 {
        if polygon_signed_area(&cleaned) < 0.0 {
            cleaned.reverse();
        }
        return Some(cleaned);
    }
    None
}

/// True if `cont` uses `polygon`, `polyline`, `slot`, or `start`/`line`/`arc` path items.
pub fn contour_is_polygonal(cont: &EvaluatedContour) -> bool {
    cont.items.iter().any(|it| {
        matches!(
            it.kind.as_str(),
            "polygon" | "polyline" | "slot" | "start" | "line" | "arc"
        )
    })
}

fn tuple_xy(v: Option<&EvalVal>) -> Option<(f64, f64)> {
    if let Some(EvalVal::Tuple(t)) = v {
        if t.len() >= 2 {
            return Some((t[0].as_qty()?.value, t[1].as_qty()?.value));
        }
    }
    None
}

fn q_or(v: Option<&EvalVal>, default: f64) -> f64 {
    v.and_then(EvalVal::as_qty).map(|q| q.value).unwrap_or(default)
}

fn closest_pt_on_segment(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> (f64, f64) {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-18 {
        return a;
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0);
    (a.0 + t * dx, a.1 + t * dy)
}

fn segments_intersect_2d(
    a1: (f64, f64),
    b1: (f64, f64),
    a2: (f64, f64),
    b2: (f64, f64),
) -> Option<(f64, f64)> {
    let r = (b1.0 - a1.0, b1.1 - a1.1);
    let s = (b2.0 - a2.0, b2.1 - a2.1);
    let rxs = r.0 * s.1 - r.1 * s.0;
    if rxs.abs() <= 1e-12 {
        return None;
    }
    let qp = (a2.0 - a1.0, a2.1 - a1.1);
    let t = (qp.0 * s.1 - qp.1 * s.0) / rxs;
    let u = (qp.0 * r.1 - qp.1 * r.0) / rxs;
    if (-1e-9..=1.0 + 1e-9).contains(&t) && (-1e-9..=1.0 + 1e-9).contains(&u) {
        let tc = t.clamp(0.0, 1.0);
        Some((a1.0 + tc * r.0, a1.1 + tc * r.1))
    } else {
        None
    }
}

/// Exact minimum edge-to-edge distance (mm) and gap midpoint `(mx, my)` between two closed
/// contours transformed into world space. Returns `0.0` if the contours touch or overlap.
pub fn min_contour_gap_mm(
    c1: &EvaluatedContour,
    tf1: &crate::expander::Transform2D,
    c2: &EvaluatedContour,
    tf2: &crate::expander::Transform2D,
) -> Option<(f64, (f64, f64))> {
    let p1: Vec<(f64, f64)> = contour_to_polygon(c1)?
        .into_iter()
        .map(|(x, y)| tf1.apply_xy(x, y))
        .collect();
    let p2: Vec<(f64, f64)> = contour_to_polygon(c2)?
        .into_iter()
        .map(|(x, y)| tf2.apply_xy(x, y))
        .collect();
    if p1.len() < 3 || p2.len() < 3 {
        return None;
    }
    // Check containment overlap first
    for &(x, y) in &p1 {
        if point_in_polygon(x, y, &p2) {
            return Some((0.0, (x, y)));
        }
    }
    for &(x, y) in &p2 {
        if point_in_polygon(x, y, &p1) {
            return Some((0.0, (x, y)));
        }
    }

    let n1 = p1.len();
    let n2 = p2.len();
    let mut best_d2 = f64::INFINITY;
    let mut best_mid = (0.0, 0.0);

    for i in 0..n1 {
        let a1 = p1[i];
        let b1 = p1[(i + 1) % n1];
        for j in 0..n2 {
            let a2 = p2[j];
            let b2 = p2[(j + 1) % n2];
            if let Some(ip) = segments_intersect_2d(a1, b1, a2, b2) {
                return Some((0.0, ip));
            }
            let candidates = [
                (a1, closest_pt_on_segment(a1, a2, b2)),
                (b1, closest_pt_on_segment(b1, a2, b2)),
                (closest_pt_on_segment(a2, a1, b1), a2),
                (closest_pt_on_segment(b2, a1, b1), b2),
            ];
            for (q1, q2) in candidates {
                let d2 = (q1.0 - q2.0).powi(2) + (q1.1 - q2.1).powi(2);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_mid = (0.5 * (q1.0 + q2.0), 0.5 * (q1.1 + q2.1));
                }
            }
        }
    }

    if best_d2.is_finite() {
        Some((best_d2.sqrt(), best_mid))
    } else {
        None
    }
}
