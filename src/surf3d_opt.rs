//! 3D Steep-and-Shallow Surfacing, Adaptive Step-Up Z-Slice Roughing, and
//! 5-Axis In-Plane Short Linking & Minimum-Angle Rotary Indexing Optimizers.
//!
//! Pure geometric & kinematic helpers consumed by:
//! - `compiler_mill3::emit_level_rough_or_surface_finish` (`level_rough`, `surface_finish`)
//! - `compiler_mill5` (same-plane 3+2 short linking & obstacle clearance)
//! - `post_mill5` (shortest-delta rotary indexing within machine axis limits)

use crate::expander::WorkPlaneSpec;

/// Default slope threshold (degrees from horizontal) separating Steep walls (`>= 45°`)
/// from Shallow / flat zones (`< 45°`).
pub const DEFAULT_STEEP_ANGLE_DEG: f64 = 45.0;

/// Default horizontal terrace gap multiplier triggering adaptive intermediate Z slices
/// in `level_rough` (`horizontal_gap > 1.5 * step_over`).
pub const DEFAULT_ADAPTIVE_GAP_RATIO: f64 = 1.5;

/// Classification of a 3D surface region for Steep-and-Shallow finishing.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SurfaceZone {
    /// Steep wall region (`slope_deg >= steep_angle_deg`): machined with constant-Z contour passes.
    Steep,
    /// Shallow or flat region (`slope_deg < steep_angle_deg`): machined with constant-scallop raster/offset passes.
    Shallow,
}

/// Classify a local surface slope angle (degrees from horizontal, `0° = flat`, `90° = vertical wall`).
#[inline]
pub fn classify_slope_zone(slope_deg: f64, steep_angle_deg: f64) -> SurfaceZone {
    if slope_deg.abs() >= steep_angle_deg {
        SurfaceZone::Steep
    } else {
        SurfaceZone::Shallow
    }
}

/// Compute constant-scallop horizontal step-over (mm) for a ball/bull-nose cutter of radius
/// `ball_radius_mm` machining a shallow region at `slope_deg` from horizontal.
///
/// For a ball of radius `R` and target cusp height `h`:
/// - On a flat surface (`slope = 0°`): `ae = 2 * sqrt(2*R*h - h^2)`
/// - On a shallow slope `α`: `ae_xy = ae * cos(α)`
pub fn constant_scallop_step_over(
    ball_radius_mm: f64,
    scallop_mm: f64,
    slope_deg: f64,
    min_step_mm: f64,
    max_step_mm: f64,
) -> f64 {
    let r = ball_radius_mm.max(0.25);
    let h = scallop_mm.max(0.001).min(r * 0.5);
    let chord = 2.0 * (2.0 * r * h - h * h).max(0.0).sqrt();
    let cos_a = slope_deg.clamp(0.0, 89.0).to_radians().cos().max(0.15);
    let lo = min_step_mm.max(0.1);
    let hi = max_step_mm.max(lo);
    (chord * cos_a).clamp(lo, hi)
}

/// Compute constant-Z axial step-down (mm) for steep walls (`>= steep_angle_deg`)
/// using target scallop height `scallop_mm` and cutter corner/ball radius `ball_radius_mm`.
pub fn steep_constant_z_step_down(
    ball_radius_mm: f64,
    scallop_mm: Option<f64>,
    step_over_mm: f64,
    min_step_mm: f64,
    max_step_mm: f64,
) -> f64 {
    let raw = if let Some(h_raw) = scallop_mm {
        let r = ball_radius_mm.max(0.25);
        let h = h_raw.max(0.001).min(r * 0.5);
        2.0 * (2.0 * r * h - h * h).max(0.0).sqrt()
    } else {
        step_over_mm
    };
    let lo = min_step_mm.max(0.15);
    let hi = max_step_mm.max(lo);
    raw.clamp(lo, hi)
}

/// Analytical 3D wall/cavity surface profile used for adaptive Z-slice planning.
#[derive(Debug, Clone, Copy)]
pub enum SurfaceModel3D {
    /// Pure vertical prismatic walls (`90°`): zero horizontal terrace gap between Z levels.
    VerticalWall,
    /// Vertical upper wall transitioning into a flat floor through a circular fillet of radius
    /// `corner_rad` (e.g., ball-end-mill or bull-nose-end-mill floor transition).
    FloorFillet {
        z_top: f64,
        z_bottom: f64,
        corner_rad: f64,
    },
    /// Sloped / tapered 3D cavity wall at `wall_slope_deg` from horizontal (`0° < α < 90°`).
    /// As Z descends from `z_top` to `z_bottom`, the wall steps inward horizontally by
    /// `(z_top - z) / tan(wall_slope_deg)`.
    TaperedWall {
        z_top: f64,
        z_bottom: f64,
        wall_slope_deg: f64,
    },
    /// Curved spherical/domed 3D dish cavity transitioning smoothly from steep perimeter walls
    /// near `z_top` to a shallow bowl at `z_bottom`.
    DomedCavity {
        z_top: f64,
        z_bottom: f64,
        span_radius: f64,
    },
}

impl SurfaceModel3D {
    /// Horizontal offset (mm) measured inward from the `z_top` outer boundary at height `z`.
    pub fn horizontal_offset_at_z(&self, z: f64) -> f64 {
        match *self {
            Self::VerticalWall => 0.0,
            Self::FloorFillet { z_bottom, corner_rad, .. } => {
                let r = corner_rad.max(0.0);
                if r <= 1e-6 {
                    return 0.0;
                }
                let h = (z - z_bottom).clamp(0.0, r);
                // On the quarter-circle fillet of radius r:
                // h = r -> x = 0 (tangent to vertical wall), h = 0 -> x = r (tangent to flat floor).
                r - (2.0 * r * h - h * h).max(0.0).sqrt()
            }
            Self::TaperedWall {
                z_top,
                z_bottom,
                wall_slope_deg,
            } => {
                let zc = z.clamp(z_bottom, z_top);
                let dz = (z_top - zc).max(0.0);
                let tan_a = wall_slope_deg.clamp(1.0, 89.9).to_radians().tan();
                dz / tan_a
            }
            Self::DomedCavity {
                z_top,
                z_bottom,
                span_radius,
            } => {
                let depth = (z_top - z_bottom).max(1e-6);
                let rad = span_radius.max(depth);
                let u = ((z_top - z) / depth).clamp(0.0, 1.0);
                // Ellipsoidal dish: r(u) = rad * sqrt(1 - u^2); inward offset = rad - r(u).
                rad * (1.0 - (1.0 - u * u).max(0.0).sqrt())
            }
        }
    }

    /// Invert a target horizontal offset `x` back to the exact `z` height in `[z_lo, z_hi]`
    /// (used to place adaptive intermediate slices at uniform horizontal terrace spacing).
    pub fn z_for_horizontal_offset(&self, target_x: f64, z_hi: f64, z_lo: f64) -> f64 {
        match *self {
            Self::VerticalWall => 0.5 * (z_hi + z_lo),
            Self::FloorFillet { z_bottom, corner_rad, .. } => {
                let r = corner_rad.max(1e-6);
                let x = target_x.clamp(0.0, r);
                let rem = (r - x).clamp(0.0, r);
                let h = r - (r * r - rem * rem).max(0.0).sqrt();
                (z_bottom + h).clamp(z_lo, z_hi)
            }
            Self::TaperedWall {
                z_top,
                wall_slope_deg,
                ..
            } => {
                let tan_a = wall_slope_deg.clamp(1.0, 89.9).to_radians().tan();
                (z_top - target_x * tan_a).clamp(z_lo, z_hi)
            }
            Self::DomedCavity {
                z_top,
                z_bottom,
                span_radius,
            } => {
                let depth = (z_top - z_bottom).max(1e-6);
                let rad = span_radius.max(depth);
                let frac = (1.0 - target_x / rad).clamp(0.0, 1.0);
                let u = (1.0 - frac * frac).max(0.0).sqrt();
                (z_top - u * depth).clamp(z_lo, z_hi)
            }
        }
    }

    /// Local surface slope angle (degrees from horizontal; `90°` = vertical wall, `0°` = flat floor).
    pub fn slope_deg_at_z(&self, z: f64) -> f64 {
        match *self {
            Self::VerticalWall => 90.0,
            Self::FloorFillet { z_bottom, corner_rad, .. } => {
                let r = corner_rad.max(0.0);
                if r <= 1e-6 {
                    return 90.0;
                }
                let h = z - z_bottom;
                if h >= r {
                    90.0
                } else if h <= 0.0 {
                    0.0
                } else {
                    // cos(slope) = (r - h) / r  =>  slope = acos((r - h) / r)
                    (((r - h) / r).clamp(-1.0, 1.0)).acos().to_degrees()
                }
            }
            Self::TaperedWall { wall_slope_deg, .. } => wall_slope_deg.clamp(0.0, 90.0),
            Self::DomedCavity {
                z_top,
                z_bottom,
                span_radius,
            } => {
                let depth = (z_top - z_bottom).max(1e-6);
                let eps = (depth * 1e-3).max(1e-4);
                let z0 = (z + eps).min(z_top);
                let z1 = (z - eps).max(z_bottom);
                let dz = (z0 - z1).abs();
                let dx = (self.horizontal_offset_at_z(z1) - self.horizontal_offset_at_z(z0)).abs();
                let _ = span_radius;
                if dx <= 1e-9 {
                    90.0
                } else {
                    dz.atan2(dx).to_degrees()
                }
            }
        }
    }

    /// Horizontal step gap (mm) across a Z slice interval `[z_lo, z_hi]`.
    #[inline]
    pub fn horizontal_gap_between(&self, z_hi: f64, z_lo: f64) -> f64 {
        (self.horizontal_offset_at_z(z_lo) - self.horizontal_offset_at_z(z_hi)).abs()
    }

    /// Whether lower Z slices physically narrow inward relative to `z_top` (so step-up
    /// intermediate terrace slices should use `radial_inset_delta = horizontal_offset_at_z(z)`).
    #[inline]
    pub fn narrows_with_depth(&self) -> bool {
        matches!(self, Self::TaperedWall { .. } | Self::DomedCavity { .. })
    }
}

/// A planned Z-level roughing slice (either primary `step_down` or an adaptive intermediate
/// step-up slice inserted in a shallow terrace zone).
#[derive(Debug, Clone, Copy)]
pub struct AdaptiveZSlice {
    /// Target Z cutting height (mm).
    pub z: f64,
    /// Upper stock reference Z (mm) above this slice for safe ramp/entry start.
    pub z_stock_top: f64,
    /// `true` when this slice is an adaptive intermediate step-up slice inserted to eliminate
    /// tall staircase cusps where `horizontal_gap > max_gap_ratio * step_over`.
    pub is_adaptive_intermediate: bool,
    /// Extra inward radial inset (mm) from outer boundary for tapered/domed walls (`0.0` for floor fillets).
    pub radial_inset_delta: f64,
    /// Local slope angle (degrees from horizontal).
    pub slope_deg: f64,
    /// Horizontal terrace gap (mm) to the adjacent slice.
    pub horizontal_gap_mm: f64,
    /// Steep vs. shallow classification.
    pub zone: SurfaceZone,
}

/// Compute primary + adaptive intermediate Z slices for `level_rough`.
///
/// - Generates primary Z slices from `z_top` down to `z_bottom` spaced by `step_down`.
/// - Whenever a primary band `(z_hi, z_lo)` produces a horizontal step gap
///   `dx > max_gap_ratio * step_over` (default `1.5 * step_over`):
///   - Inserts `n_sub - 1` adaptive intermediate Z slices placed at uniform horizontal terrace
///     spacing along the 3D surface profile so every terrace gap is `<= max_gap_ratio * step_over`.
///   - For true tapered/domed walls (`narrows_with_depth() == true`), emits the primary slice
///     at `z_lo` followed by bottom-up **step-up** intermediate terrace slices ascending from
///     `z_lo` toward `z_hi` (each with exact `radial_inset_delta` for that terrace height).
///   - For `FloorFillet` (curved ball/bull-nose tip transition inside a vertical boundary),
///     emits the adaptive intermediate slices in monotonic descending order before `z_lo` so
///     every slice removes a uniform thin chip down into the corner fillet.
pub fn plan_adaptive_z_slices(
    z_top: f64,
    z_bottom: f64,
    step_down: f64,
    step_over: f64,
    model: &SurfaceModel3D,
    max_gap_ratio: f64,
) -> Vec<AdaptiveZSlice> {
    let mut out = Vec::new();
    if z_bottom >= z_top - 1e-6 {
        return out;
    }
    let sd = step_down.max(0.1);
    let so = step_over.max(0.1);
    let max_gap = (so * max_gap_ratio.max(0.5)).max(0.15);

    let mut primary_zs = Vec::new();
    let mut zc = z_top;
    while zc > z_bottom + 1e-6 {
        let zn = (zc - sd).max(z_bottom);
        primary_zs.push((zc, zn));
        zc = zn;
    }

    for (z_hi, z_lo) in primary_zs {
        let x_hi = model.horizontal_offset_at_z(z_hi);
        let x_lo = model.horizontal_offset_at_z(z_lo);
        let h_gap = (x_lo - x_hi).abs();
        let band_slope = model.slope_deg_at_z(0.5 * (z_hi + z_lo));

        if h_gap > max_gap + 1e-4 && (z_hi - z_lo) > 0.15 {
            let n_sub = ((h_gap / max_gap).ceil() as usize).clamp(2, 12);
            let sub_gap = h_gap / (n_sub as f64);

            // Compute exact intermediate Z levels splitting horizontal terrace gap uniformly
            let mut inter_zs: Vec<f64> = Vec::with_capacity(n_sub - 1);
            for k in 1..n_sub {
                let frac = (k as f64) / (n_sub as f64);
                let target_x = x_hi + (x_lo - x_hi) * frac;
                let z_mid = model.z_for_horizontal_offset(target_x, z_hi, z_lo);
                if z_mid < z_hi - 0.05 && z_mid > z_lo + 0.05 {
                    if inter_zs.last().is_none_or(|&prev| (prev - z_mid).abs() > 0.05) {
                        inter_zs.push(z_mid);
                    }
                }
            }

            if model.narrows_with_depth() {
                // Step-up roughing: cut primary deeper level first, then step UP through the shallow
                // terrace rings ascending from z_lo toward z_hi!
                out.push(AdaptiveZSlice {
                    z: z_lo,
                    z_stock_top: z_hi,
                    is_adaptive_intermediate: false,
                    radial_inset_delta: x_lo,
                    slope_deg: model.slope_deg_at_z(z_lo),
                    horizontal_gap_mm: sub_gap,
                    zone: classify_slope_zone(band_slope, DEFAULT_STEEP_ANGLE_DEG),
                });
                for &z_sub in inter_zs.iter().rev() {
                    let sl = model.slope_deg_at_z(z_sub);
                    out.push(AdaptiveZSlice {
                        z: z_sub,
                        z_stock_top: z_hi,
                        is_adaptive_intermediate: true,
                        radial_inset_delta: model.horizontal_offset_at_z(z_sub),
                        slope_deg: sl,
                        horizontal_gap_mm: sub_gap,
                        zone: classify_slope_zone(sl, DEFAULT_STEEP_ANGLE_DEG),
                    });
                }
            } else {
                // Descending adaptive intermediate slices (e.g., ball/bull-nose floor fillet transition)
                let mut prev_top = z_hi;
                for &z_sub in &inter_zs {
                    let sl = model.slope_deg_at_z(z_sub);
                    out.push(AdaptiveZSlice {
                        z: z_sub,
                        z_stock_top: prev_top,
                        is_adaptive_intermediate: true,
                        radial_inset_delta: 0.0,
                        slope_deg: sl,
                        horizontal_gap_mm: sub_gap,
                        zone: classify_slope_zone(sl, DEFAULT_STEEP_ANGLE_DEG),
                    });
                    prev_top = z_sub;
                }
                out.push(AdaptiveZSlice {
                    z: z_lo,
                    z_stock_top: prev_top,
                    is_adaptive_intermediate: false,
                    radial_inset_delta: 0.0,
                    slope_deg: model.slope_deg_at_z(z_lo),
                    horizontal_gap_mm: sub_gap,
                    zone: classify_slope_zone(band_slope, DEFAULT_STEEP_ANGLE_DEG),
                });
            }
        } else {
            let inset_delta = if model.narrows_with_depth() { x_lo } else { 0.0 };
            out.push(AdaptiveZSlice {
                z: z_lo,
                z_stock_top: z_hi,
                is_adaptive_intermediate: false,
                radial_inset_delta: inset_delta,
                slope_deg: band_slope,
                horizontal_gap_mm: h_gap,
                zone: classify_slope_zone(band_slope, DEFAULT_STEEP_ANGLE_DEG),
            });
        }
    }

    out
}

/// Plan for Steep-and-Shallow 3D `surface_finish` combining constant-Z contour-hugging passes
/// on steep walls (`>= steep_angle_deg`) and constant-scallop raster passes on shallow zones.
#[derive(Debug, Clone)]
pub struct SteepShallowFinishPlan {
    pub steep_angle_deg: f64,
    /// Constant-Z waterline levels (descending from `z_top` down to `target_bot`) for steep walls.
    pub steep_z_levels: Vec<f64>,
    /// Constant-scallop horizontal step-over (mm) for shallow floor/terrace passes.
    pub shallow_step_over_mm: f64,
    /// Maximum smooth in-plane linking distance (mm) before lifting to `safe_link_z`.
    pub max_smooth_link_mm: f64,
}

/// Build a Steep-and-Shallow 3D finishing plan from operation parameters (zero new syntax required).
pub fn plan_steep_and_shallow_finish(
    z_top: f64,
    target_bot: f64,
    tool_dia: f64,
    ball_radius: f64,
    explicit_step_down: Option<f64>,
    explicit_step_over: Option<f64>,
    scallop_mm: Option<f64>,
    steep_angle_deg: f64,
) -> SteepShallowFinishPlan {
    let shallow_step_over_mm = if let Some(so) = explicit_step_over {
        so.max(0.2)
    } else if let Some(h) = scallop_mm {
        constant_scallop_step_over(ball_radius, h, 0.0, 0.25, (tool_dia * 0.4).max(0.25))
    } else {
        (tool_dia * 0.15).max(0.5)
    };

    let depth = (z_top - target_bot).max(0.0);
    let mut steep_z_levels = Vec::new();
    if depth > 1e-4 {
        let raw_dz = explicit_step_down
            .map(|v| v.max(0.1))
            .unwrap_or_else(|| {
                steep_constant_z_step_down(
                    ball_radius,
                    scallop_mm,
                    shallow_step_over_mm,
                    0.35,
                    (tool_dia * 0.35).max(0.5),
                )
            });
        // Cap steep contour pass count to <= 32 so ultra-fine scallops stay compact & crisp.
        let n_levels = ((depth / raw_dz).ceil() as usize).clamp(1, 32);
        let dz = depth / (n_levels as f64);
        for k in 1..=n_levels {
            let z = if k == n_levels {
                target_bot
            } else {
                z_top - (k as f64) * dz
            };
            steep_z_levels.push(z);
        }
    }

    SteepShallowFinishPlan {
        steep_angle_deg,
        steep_z_levels,
        shallow_step_over_mm,
        max_smooth_link_mm: (shallow_step_over_mm * 3.0).max(tool_dia * 0.75),
    }
}

// ============================================================================
// 5-AXIS MINIMUM-ANGLE ROTARY INDEXING & IN-PLANE SHORT LINKING HELPERS
// ============================================================================

/// Normalize an angle in degrees into `(-180.0, 180.0]`.
#[inline]
pub fn normalize_deg_180(deg: f64) -> f64 {
    let mut d = deg % 360.0;
    if d > 180.0 {
        d -= 360.0;
    } else if d <= -180.0 {
        d += 360.0;
    }
    if d.abs() < 1e-9 {
        0.0
    } else {
        d
    }
}

/// Compute the congruent rotary angle `cand ≡ target_deg (mod 360°)` strictly inside
/// `[limits_deg[0], limits_deg[1]]` that minimizes angular travel `|cand - prev_deg|`.
///
/// Examples:
/// - `target = 270°`, `prev = 0°`, `limits = [-360°, 360°]` -> `-90°` (`90°` move vs `270°`)
/// - `target = -170°`, `prev = 170°`, `limits = [-360°, 360°]` -> `+190°` (`+20°` move vs `-340°` unwind)
/// - `target = 270°`, `prev = 0°`, `limits = [0°, 360°]` -> `+270°` (strictly respects `[0°, 360°]`!)
pub fn shortest_rotary_angle_in_limits(
    target_deg: f64,
    prev_deg: f64,
    limits_deg: [f64; 2],
) -> f64 {
    let lo = limits_deg[0].min(limits_deg[1]);
    let hi = limits_deg[0].max(limits_deg[1]);
    let base = normalize_deg_180(target_deg);
    let mut best: Option<f64> = None;
    let mut best_dist = f64::INFINITY;

    for k in -4..=4 {
        let cand = base + (k as f64) * 360.0;
        if cand >= lo - 1e-4 && cand <= hi + 1e-4 {
            let d = (cand - prev_deg).abs();
            let better = match best {
                None => true,
                Some(prev_best) => {
                    d < best_dist - 1e-6
                        || ((d - best_dist).abs() <= 1e-6 && cand.abs() < prev_best.abs() - 1e-6)
                        || ((d - best_dist).abs() <= 1e-6
                            && (cand.abs() - prev_best.abs()).abs() <= 1e-6
                            && cand > prev_best)
                }
            };
            if better {
                best = Some(cand);
                best_dist = d;
            }
        }
    }

    let chosen = best.unwrap_or_else(|| base.clamp(lo, hi));
    if chosen.abs() < 1e-9 {
        0.0
    } else {
        chosen
    }
}

/// Intersect two inclusive rotary limit ranges `[a_lo, a_hi]` and `[b_lo, b_hi]`.
/// Falls back to the first range if the intersection would be empty.
#[inline]
pub fn intersect_rotary_limits(a: [f64; 2], b: [f64; 2]) -> [f64; 2] {
    let lo = a[0].min(a[1]).max(b[0].min(b[1]));
    let hi = a[0].max(a[1]).min(b[0].max(b[1]));
    if lo <= hi + 1e-4 {
        [lo, hi]
    } else {
        a
    }
}

/// Check whether two 5-axis `WorkPlaneSpec` frames represent the **exact same geometric plane**
/// (identical 3D origin within `1e-4 mm` AND identical orthonormal basis `(u, v, w)` within `1e-5`,
/// regardless of user step label or modulo-360° angle representation).
pub fn work_planes_geometrically_same(
    a: Option<&WorkPlaneSpec>,
    b: Option<&WorkPlaneSpec>,
) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => {
            if (x.origin_mm[0] - y.origin_mm[0]).abs() >= 1e-4
                || (x.origin_mm[1] - y.origin_mm[1]).abs() >= 1e-4
                || (x.origin_mm[2] - y.origin_mm[2]).abs() >= 1e-4
            {
                return false;
            }
            let (ux, vx, wx) =
                crate::compiler_mill5::work_plane_basis(x.tilt_a_deg, x.tilt_b_deg, x.rotate_c_deg);
            let (uy, vy, wy) =
                crate::compiler_mill5::work_plane_basis(y.tilt_a_deg, y.tilt_b_deg, y.rotate_c_deg);
            let vec_eq = |p: [f64; 3], q: [f64; 3]| {
                (p[0] - q[0]).abs() < 1e-5
                    && (p[1] - q[1]).abs() < 1e-5
                    && (p[2] - q[2]).abs() < 1e-5
            };
            vec_eq(ux, uy) && vec_eq(vx, vy) && vec_eq(wx, wy)
        }
        _ => false,
    }
}

/// Axis-aligned 3D bounding box (workpiece global coordinates, mm) used for stock & keep-out
/// clearance tests during 5-axis in-plane short linking.
#[derive(Debug, Clone, Copy)]
pub struct Aabb3D {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl Aabb3D {
    /// Project all 8 corners of this 3D AABB into the local work-plane frame `(origin, u, v, w)`
    /// returning `(u_min, u_max, v_min, v_max, w_min, w_max)`.
    pub fn local_extents(
        &self,
        origin: [f64; 3],
        u: [f64; 3],
        v: [f64; 3],
        w: [f64; 3],
    ) -> (f64, f64, f64, f64, f64, f64) {
        let mut u_min = f64::INFINITY;
        let mut u_max = f64::NEG_INFINITY;
        let mut v_min = f64::INFINITY;
        let mut v_max = f64::NEG_INFINITY;
        let mut w_min = f64::INFINITY;
        let mut w_max = f64::NEG_INFINITY;

        for &gx in &[self.min[0], self.max[0]] {
            for &gy in &[self.min[1], self.max[1]] {
                for &gz in &[self.min[2], self.max[2]] {
                    let rx = gx - origin[0];
                    let ry = gy - origin[1];
                    let rz = gz - origin[2];
                    let lu = rx * u[0] + ry * u[1] + rz * u[2];
                    let lv = rx * v[0] + ry * v[1] + rz * v[2];
                    let lw = rx * w[0] + ry * w[1] + rz * w[2];
                    u_min = u_min.min(lu);
                    u_max = u_max.max(lu);
                    v_min = v_min.min(lv);
                    v_max = v_max.max(lv);
                    w_min = w_min.min(lw);
                    w_max = w_max.max(lw);
                }
            }
        }
        (u_min, u_max, v_min, v_max, w_min, w_max)
    }
}

/// 2D segment-vs-AABB intersection test (Liang-Barsky / slab method).
fn segment_intersects_rect_2d(
    p0: (f64, f64),
    p1: (f64, f64),
    x_min: f64,
    x_max: f64,
    y_min: f64,
    y_max: f64,
) -> bool {
    let mut t0 = 0.0f64;
    let mut t1 = 1.0f64;
    let dx = p1.0 - p0.0;
    let dy = p1.1 - p0.1;

    for (d, p, lo, hi) in [(dx, p0.0, x_min, x_max), (dy, p0.1, y_min, y_max)] {
        if d.abs() < 1e-12 {
            if p < lo || p > hi {
                return false;
            }
        } else {
            let inv = 1.0 / d;
            let mut ta = (lo - p) * inv;
            let mut tb = (hi - p) * inv;
            if ta > tb {
                std::mem::swap(&mut ta, &mut tb);
            }
            t0 = t0.max(ta);
            t1 = t1.min(tb);
            if t0 > t1 {
                return false;
            }
        }
    }
    true
}

/// Compute a safe local clearance height `link_z` (in local work-plane Z along `+w`) for
/// **5-axis in-plane short linking** between two consecutive same-plane, same-tool operations.
///
/// Safety guarantees:
/// 1. `link_z >= clearance_z` and `link_z >= max(0, op_prev_z_top, op_next_z_top) + clearance_z`.
/// 2. Accounts for Haas NGC DWO baked Z shift `dot(origin, w)` so posted Z is ALWAYS `>= clearance_z`.
/// 3. Projects the 3D stock AABB and all keep-out/clamp boxes into the active plane frame `(u, v, w)`
///    and lifts `link_z` above any protruding stock corner or clamp intersecting the 2D link corridor
///    (expanded by `tool_radius + 1.0 mm`).
/// 4. Returns `Some(link_z)` only when strictly below `retract_z - 0.5 mm`; otherwise returns `None`
///    (caller falls back to normal full `retract_z`).
#[allow(clippy::too_many_arguments)]
pub fn compute_safe_in_plane_link_z(
    origin: [f64; 3],
    u: [f64; 3],
    v: [f64; 3],
    w: [f64; 3],
    prev_lxy: (f64, f64),
    next_lxy: (f64, f64),
    op_prev_z_top: f64,
    op_next_z_top: f64,
    clearance_z: f64,
    retract_z: f64,
    tool_radius: f64,
    stock_aabb: Option<&Aabb3D>,
    keep_outs: &[Aabb3D],
) -> Option<f64> {
    let base_z_top = op_prev_z_top.max(op_next_z_top).max(0.0);
    let mut link_z = (base_z_top + clearance_z).max(clearance_z);

    // Ensure Haas DWO baked Z (`local_z + dot(origin, w)`) also stays `>= clearance_z`.
    let dwo_dz = origin[0] * w[0] + origin[1] * w[1] + origin[2] * w[2];
    if dwo_dz < 0.0 {
        link_z = link_z.max(clearance_z - dwo_dz);
    }

    let radial_margin = tool_radius.max(0.5) + 1.5;

    // Check stock AABB: lift above any protruding stock corner along the link path.
    if let Some(stock) = stock_aabb {
        let (u_min, u_max, v_min, v_max, _w_min, w_max) = stock.local_extents(origin, u, v, w);
        if link_z <= w_max + 0.75
            && segment_intersects_rect_2d(
                prev_lxy,
                next_lxy,
                u_min - radial_margin,
                u_max + radial_margin,
                v_min - radial_margin,
                v_max + radial_margin,
            )
        {
            link_z = link_z.max(w_max + clearance_z.max(2.0));
        }
    }

    // Check all 3D keep-out / clamp boxes: NEVER short-link through a clamp/fixture!
    for ko in keep_outs {
        let (u_min, u_max, v_min, v_max, _w_min, w_max) = ko.local_extents(origin, u, v, w);
        if link_z <= w_max + 1.0
            && segment_intersects_rect_2d(
                prev_lxy,
                next_lxy,
                u_min - radial_margin,
                u_max + radial_margin,
                v_min - radial_margin,
                v_max + radial_margin,
            )
        {
            // Obstacle sits directly between endpoints: refuse low short link if lifting
            // would reach or exceed retract_z.
            link_z = link_z.max(w_max + clearance_z.max(3.0));
        }
    }

    if link_z < retract_z - 0.5 {
        Some(((link_z * 1000.0).round()) / 1000.0)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adaptive_z_slices_insert_intermediates_only_on_shallow_zones() {
        // 1. Vertical wall: zero adaptive intermediates
        let v_slices = plan_adaptive_z_slices(0.0, -8.0, 2.0, 4.0, &SurfaceModel3D::VerticalWall, 1.5);
        assert_eq!(v_slices.len(), 4);
        assert!(v_slices.iter().all(|s| !s.is_adaptive_intermediate));

        // 2. Shallow 20-deg tapered wall: horizontal gap per 2mm step_down is 2 / tan(20°) = 5.49mm > 1.5 * 2.0mm = 3.0mm
        let shallow_model = SurfaceModel3D::TaperedWall {
            z_top: 0.0,
            z_bottom: -6.0,
            wall_slope_deg: 20.0,
        };
        let s_slices = plan_adaptive_z_slices(0.0, -6.0, 2.0, 2.0, &shallow_model, 1.5);
        let adaptive_cnt = s_slices.iter().filter(|s| s.is_adaptive_intermediate).count();
        assert!(
            adaptive_cnt >= 3,
            "expected adaptive intermediate Z slices on 20deg shallow slope, got {adaptive_cnt}"
        );
        assert!(
            s_slices.iter().all(|s| s.horizontal_gap_mm <= 3.0 + 1e-3),
            "all horizontal terrace gaps must be <= 1.5 * step_over"
        );

        // 3. Steep 75-deg wall: horizontal gap per 2mm is 2 / tan(75°) = 0.536mm <= 3.0mm -> zero intermediates
        let steep_model = SurfaceModel3D::TaperedWall {
            z_top: 0.0,
            z_bottom: -6.0,
            wall_slope_deg: 75.0,
        };
        let st_slices = plan_adaptive_z_slices(0.0, -6.0, 2.0, 2.0, &steep_model, 1.5);
        assert_eq!(st_slices.len(), 3);
        assert!(st_slices.iter().all(|s| !s.is_adaptive_intermediate));
    }

    #[test]
    fn shortest_rotary_angle_prevents_360_unwinds_within_limits() {
        // From 0° to 270° within [-360, 360] -> -90° (saves 180°)
        assert!((shortest_rotary_angle_in_limits(270.0, 0.0, [-360.0, 360.0]) - (-90.0)).abs() < 1e-6);
        // From 170° to -170° within [-360, 360] -> +190° (+20° delta instead of -340° unwind)
        assert!((shortest_rotary_angle_in_limits(-170.0, 170.0, [-360.0, 360.0]) - 190.0).abs() < 1e-6);
        // From 0° to 270° with unidirectional [0, 360] limits -> must stay at +270°!
        assert!((shortest_rotary_angle_in_limits(270.0, 0.0, [0.0, 360.0]) - 270.0).abs() < 1e-6);
        // From 330° to 360° within [-360, 360] -> stays at 360° (+30° delta, no -330° jump!)
        assert!((shortest_rotary_angle_in_limits(360.0, 330.0, [-360.0, 360.0]) - 360.0).abs() < 1e-6);
    }

    #[test]
    fn in_plane_short_link_respects_keepout_clamp() {
        let origin = [0.0, -38.0, -24.0];
        let (u, v, w) = crate::compiler_mill5::work_plane_basis(90.0, 0.0, 0.0);
        let stock = Aabb3D {
            min: [-45.0, -38.0, -62.0],
            max: [45.0, 38.0, 0.0],
        };
        // Clear path on front face -> low short link at clearance_z = 2.0mm
        let z_clear = compute_safe_in_plane_link_z(
            origin, u, v, w, (-20.0, 0.0), (20.0, 0.0), 0.0, 0.0, 2.0, 30.0, 4.0, Some(&stock), &[],
        );
        assert_eq!(z_clear, Some(2.0));

        // Clamp sticking out 12mm in front of front face (y = -50..-38) between (-20,0) and (20,0)
        let clamp = Aabb3D {
            min: [-5.0, -50.0, -34.0],
            max: [5.0, -38.0, -14.0],
        };
        let z_over_clamp = compute_safe_in_plane_link_z(
            origin, u, v, w, (-20.0, 0.0), (20.0, 0.0), 0.0, 0.0, 2.0, 30.0, 4.0, Some(&stock), &[clamp],
        );
        assert!(z_over_clamp.unwrap() >= 15.0, "must lift above 12mm protruding clamp, got {:?}", z_over_clamp);
    }
}
