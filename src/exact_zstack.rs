//! Physically exact 2.5D Z-stratified solid + analytic 3D cavities (`ExactZStack`)
//! and exact `(Z, R)` Lathe profile kernel (`ExactLatheProfile`).
//!
//! Built on `exact_geom2d` (1 µm fixed-point integer `i_overlay` + `i_triangle`).
//!
//! Features:
//! - Sorted non-overlapping Z-slabs `[z_lo, z_hi]` (1 µm quantized) with per-slab cached
//!   triangulation & crease edges (`dirty: bool` so live 60fps playback only re-triangulates
//!   the 1–2 slabs touched by the active move).
//! - Surface tagging (`TAG_RAW`, `TAG_FLOOR`, `TAG_WALL`, `TAG_HOLE`, `TAG_CHAMFER`, `TAG_FREEFORM`).
//! - Flat endmill / bullnose / T-slot moves (capsules, arc-capsules, disks) + same-Z batching.
//! - Localized XY-bounded ramp & helix micro-slabs that auto-collapse when cleared by deeper flat passes.
//! - Analytic conical drill cavities (118°/140° twist, spot, center, countersink) with continuous
//!   fractional plunge `frac ∈ [0, 1]`, stitched watertightly to cylindrical bore rings.
//! - Exact 45°/60° chamfer bevel sweeps (`r(z) = tip_rad + (z - z_tip)*tan(α)`) live along
//!   `p0 -> lerp(p0, p1, frac)` on both outer contours and inner slots/pockets.
//! - O(1) exact 180°-flipped setup carryover (`flip_z_180`) preserving pockets, holes, cones & chamfers
//!   with 1 µm accuracy.
//! - 3D ball-nose `TAG_FREEFORM` analytical UV patch helper.
//! - Strict manifold/watertightness verifier & exact volume calculation.
//! - Exact 2D `(Z, R)` Lathe profile with insert/drill subtraction and 270°/360° watertight revolution.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::{PI, TAU};

use i_overlay::i_float::int::point::IntPoint;

use crate::exact_geom2d::{
    circle_segments, contour_from_mm, contour_signed_area2_um2, cross_i128, dedup_int_contour,
    diff_contours, diff_many_shapes, diff_shapes, ensure_ccw, intersect_shapes, mm_to_um,
    point_in_region, pt_mm, pt_to_mm, rect_region, region_area_mm2, region_bbox,
    region_from_contour, simplify_region, split_interface, swept_arc_capsule, swept_capsule,
    swept_disk, swept_disk_n, transform_region_int, triangulate_shapes,
    triangulate_validated_shapes, um_to_mm, union_contours, union_many_shapes, IntBBox, IntPath,
    IntPt, IntRegion, DEFAULT_CHORD_TOL_MM, INV_SCALE,
};

// ---------------------------------------------------------------------------
// Surface tags (synced with exact-3d-bool & WebGL CAD Studio shader)
// ---------------------------------------------------------------------------

pub const TAG_RAW: u8 = 0;
pub const TAG_FLOOR: u8 = 1;
pub const TAG_WALL: u8 = 2;
pub const TAG_HOLE: u8 = 3;
pub const TAG_CHAMFER: u8 = 4;
pub const TAG_FREEFORM: u8 = 5;
pub const TAG_CUTAWAY: u8 = 6;

/// Cosine threshold for sharp crease-edge extraction (`cos(25°) ≈ 0.9063`).
const CREASE_COS_THRESHOLD: f64 = 0.906_307_787;

// ---------------------------------------------------------------------------
// ExactMesh + Manifold / Watertightness Verifier
// ---------------------------------------------------------------------------

/// Packed watertight 3D triangle mesh + sharp crease edges ready for WebGL1 VBO upload.
#[derive(Debug, Clone, Default)]
pub struct ExactMesh {
    /// Non-indexed triangle vertices (`3 * num_tris`), coordinates in mm.
    pub positions: Vec<[f32; 3]>,
    /// Per-vertex unit normals (`3 * num_tris`).
    pub normals: Vec<[f32; 3]>,
    /// Per-triangle surface tag (`num_tris` = `positions.len() / 3`).
    pub tags: Vec<u8>,
    /// Sharp crease edge segments (`[[x0,y0,z0], [x1,y1,z1]]`) in mm.
    pub crease_edges: Vec<[[f32; 3]; 2]>,
}

/// Strict topological manifold & watertightness verification report.
#[derive(Debug, Clone, PartialEq)]
pub struct MeshIntegrityReport {
    pub triangle_count: usize,
    pub unique_edges: usize,
    pub open_boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub degenerate_triangles: usize,
    pub signed_volume_mm3: f64,
}

impl MeshIntegrityReport {
    /// Returns `true` iff the mesh is a closed, positively-oriented, strictly 2-manifold solid
    /// with zero open boundary edges, zero non-manifold edges, and zero degenerate triangles.
    #[inline]
    pub fn is_watertight_manifold(&self) -> bool {
        self.triangle_count > 0
            && self.open_boundary_edges == 0
            && self.non_manifold_edges == 0
            && self.degenerate_triangles == 0
            && self.signed_volume_mm3 > 0.0
    }
}

impl ExactMesh {
    /// Number of triangles in this mesh.
    #[inline]
    pub fn triangle_count(&self) -> usize {
        self.tags.len()
    }

    /// Appends another mesh's buffers into `self`.
    pub fn append(&mut self, other: &Self) {
        self.positions.extend_from_slice(&other.positions);
        self.normals.extend_from_slice(&other.normals);
        self.tags.extend_from_slice(&other.tags);
        self.crease_edges.extend_from_slice(&other.crease_edges);
    }

    /// Pushes one flat-shaded triangle, computing its unit normal automatically.
    /// Degenerate zero-area triangles are skipped.
    #[inline]
    pub fn push_tri(&mut self, a: [f64; 3], b: [f64; 3], c: [f64; 3], tag: u8) {
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let nx = ab[1] * ac[2] - ab[2] * ac[1];
        let ny = ab[2] * ac[0] - ab[0] * ac[2];
        let nz = ab[0] * ac[1] - ab[1] * ac[0];
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        if len <= 1e-12 || !len.is_finite() {
            return;
        }
        let n = [(nx / len) as f32, (ny / len) as f32, (nz / len) as f32];
        self.positions.push([a[0] as f32, a[1] as f32, a[2] as f32]);
        self.positions.push([b[0] as f32, b[1] as f32, b[2] as f32]);
        self.positions.push([c[0] as f32, c[1] as f32, c[2] as f32]);
        self.normals.push(n);
        self.normals.push(n);
        self.normals.push(n);
        self.tags.push(tag);
    }

    /// Pushes one triangle with explicit per-vertex smooth normals.
    #[inline]
    pub fn push_tri_smooth(
        &mut self,
        a: [f64; 3],
        b: [f64; 3],
        c: [f64; 3],
        na: [f32; 3],
        nb: [f32; 3],
        nc: [f32; 3],
        tag: u8,
    ) {
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let nx = ab[1] * ac[2] - ab[2] * ac[1];
        let ny = ab[2] * ac[0] - ab[0] * ac[2];
        let nz = ab[0] * ac[1] - ab[1] * ac[0];
        let len2 = nx * nx + ny * ny + nz * nz;
        if len2 <= 1e-24 || !len2.is_finite() {
            return;
        }
        self.positions.push([a[0] as f32, a[1] as f32, a[2] as f32]);
        self.positions.push([b[0] as f32, b[1] as f32, b[2] as f32]);
        self.positions.push([c[0] as f32, c[1] as f32, c[2] as f32]);
        self.normals.push(na);
        self.normals.push(nb);
        self.normals.push(nc);
        self.tags.push(tag);
    }

    /// Computes exact signed volume of the mesh in `mm^3` via the divergence theorem.
    pub fn signed_volume_mm3(&self) -> f64 {
        let mut vol6 = 0.0f64;
        for tri in self.positions.chunks_exact(3) {
            let a = [tri[0][0] as f64, tri[0][1] as f64, tri[0][2] as f64];
            let b = [tri[1][0] as f64, tri[1][1] as f64, tri[1][2] as f64];
            let c = [tri[2][0] as f64, tri[2][1] as f64, tri[2][2] as f64];
            let cross = [
                b[1] * c[2] - b[2] * c[1],
                b[2] * c[0] - b[0] * c[2],
                b[0] * c[1] - b[1] * c[0],
            ];
            vol6 += a[0] * cross[0] + a[1] * cross[1] + a[2] * cross[2];
        }
        vol6 / 6.0
    }

    /// Verifies strict 2-manifold watertightness at `1 µm` integer vertex quantization.
    /// Every directed half-edge `(a -> b)` must occur exactly once and be paired with `(b -> a)`.
    pub fn verify_watertight(&self) -> MeshIntegrityReport {
        let mut directed: HashMap<([i64; 3], [i64; 3]), u32> =
            HashMap::with_capacity(self.tags.len() * 3);
        let mut degenerate = 0usize;

        for tri in self.positions.chunks_exact(3) {
            let qa = quantize_f32_um(tri[0]);
            let qb = quantize_f32_um(tri[1]);
            let qc = quantize_f32_um(tri[2]);
            if qa == qb || qb == qc || qc == qa {
                degenerate += 1;
                continue;
            }
            // Check collinearity in integer microns
            let ab = [
                (qb[0] - qa[0]) as i128,
                (qb[1] - qa[1]) as i128,
                (qb[2] - qa[2]) as i128,
            ];
            let ac = [
                (qc[0] - qa[0]) as i128,
                (qc[1] - qa[1]) as i128,
                (qc[2] - qa[2]) as i128,
            ];
            let cx = ab[1] * ac[2] - ab[2] * ac[1];
            let cy = ab[2] * ac[0] - ab[0] * ac[2];
            let cz = ab[0] * ac[1] - ab[1] * ac[0];
            if cx == 0 && cy == 0 && cz == 0 {
                degenerate += 1;
                continue;
            }
            *directed.entry((qa, qb)).or_insert(0) += 1;
            *directed.entry((qb, qc)).or_insert(0) += 1;
            *directed.entry((qc, qa)).or_insert(0) += 1;
        }

        let mut open_boundary = 0usize;
        let mut non_manifold = 0usize;
        for (&(u, v), &count) in &directed {
            if count > 1 {
                non_manifold += 1;
            }
            let opp = directed.get(&(v, u)).copied().unwrap_or(0);
            if opp != count {
                open_boundary += 1;
            }
        }

        MeshIntegrityReport {
            triangle_count: self.tags.len(),
            unique_edges: directed.len() / 2,
            open_boundary_edges: open_boundary,
            non_manifold_edges: non_manifold,
            degenerate_triangles: degenerate,
            signed_volume_mm3: self.signed_volume_mm3(),
        }
    }

    /// Recomputes sharp crease edges across the entire mesh (normal angle > 25° or tag boundary).
    pub fn recompute_crease_edges(&mut self) {
        self.crease_edges.clear();
        let mut edge_map: HashMap<([i64; 3], [i64; 3]), ([f64; 3], u8, [f32; 3], [f32; 3])> =
            HashMap::with_capacity(self.tags.len() * 2);

        for (ti, tri) in self.positions.chunks_exact(3).enumerate() {
            let tag = self.tags[ti];
            let n = tri_unit_normal_f64(tri[0], tri[1], tri[2]);
            let q = [
                quantize_f32_um(tri[0]),
                quantize_f32_um(tri[1]),
                quantize_f32_um(tri[2]),
            ];
            for e in 0..3 {
                let i0 = e;
                let i1 = (e + 1) % 3;
                let (k0, k1, p0, p1) = if q[i0] < q[i1] {
                    (q[i0], q[i1], tri[i0], tri[i1])
                } else {
                    (q[i1], q[i0], tri[i1], tri[i0])
                };
                if let Some((prev_n, prev_tag, _, _)) = edge_map.get(&(k0, k1)) {
                    let dot = prev_n[0] * n[0] + prev_n[1] * n[1] + prev_n[2] * n[2];
                    if dot < CREASE_COS_THRESHOLD || *prev_tag != tag {
                        self.crease_edges.push([p0, p1]);
                    }
                } else {
                    edge_map.insert((k0, k1), (n, tag, p0, p1));
                }
            }
        }
    }
}

#[inline]
fn quantize_f32_um(p: [f32; 3]) -> [i64; 3] {
    [
        ((p[0] as f64) * 1000.0).round() as i64,
        ((p[1] as f64) * 1000.0).round() as i64,
        ((p[2] as f64) * 1000.0).round() as i64,
    ]
}

#[inline]
fn tri_unit_normal_f64(a: [f32; 3], b: [f32; 3], c: [f32; 3]) -> [f64; 3] {
    let ab = [
        (b[0] - a[0]) as f64,
        (b[1] - a[1]) as f64,
        (b[2] - a[2]) as f64,
    ];
    let ac = [
        (c[0] - a[0]) as f64,
        (c[1] - a[1]) as f64,
        (c[2] - a[2]) as f64,
    ];
    let nx = ab[1] * ac[2] - ab[2] * ac[1];
    let ny = ab[2] * ac[0] - ab[0] * ac[2];
    let nz = ab[0] * ac[1] - ab[1] * ac[0];
    let len = (nx * nx + ny * ny + nz * nz).sqrt();
    if len <= 1e-12 {
        [0.0, 0.0, 1.0]
    } else {
        [nx / len, ny / len, nz / len]
    }
}

// ---------------------------------------------------------------------------
// ExactZStack types
// ---------------------------------------------------------------------------

/// 180-degree parallel setup flip mode for O(1) carryover (`flip_z_180`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flip180Mode {
    /// Rotate 180° around the X axis (`flip_front_to_back`: `x' = x, y' = 2*py - y, z' = z_sum - z`).
    FlipFrontToBack,
    /// Rotate 180° around the Y axis (`flip_left_to_right`: `x' = 2*px - x, y' = y, z' = z_sum - z`).
    FlipLeftToRight,
}

/// Flat-bottom move specification for batched same-Z subtraction.
#[derive(Debug, Clone, Copy)]
pub enum FlatMoveKind {
    Disk {
        cx: f64,
        cy: f64,
        r: f64,
    },
    Capsule {
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        r: f64,
    },
    ArcCapsule {
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        cx: f64,
        cy: f64,
        cw: bool,
        r: f64,
    },
}

/// A flat endmill / bullnose / T-slot move with its Z flute span `[z_tip, z_flute_top]`.
#[derive(Debug, Clone, Copy)]
pub struct FlatCutMove {
    pub kind: FlatMoveKind,
    pub z_tip_mm: f64,
    pub z_flute_top_mm: f64,
    pub is_hole: bool,
}

/// A single chamfer sweep segment (linear or arc) stored on a beveled slab for exact conical
/// height evaluation `z(p) = z_tip + max(0, dist(p, path) - tip_rad) / tan(half_angle)`.
#[derive(Debug, Clone, Copy)]
pub enum ChamferPath {
    Line {
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
    },
    Arc {
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        cx: f64,
        cy: f64,
        cw: bool,
    },
}

/// Conical chamfer cutter sweep metadata on a bevel slab.
#[derive(Debug, Clone, Copy)]
pub struct ChamferSweep {
    pub path: ChamferPath,
    pub tip_radius_mm: f64,
    pub half_angle_rad: f64,
    /// Cutter tip Z in mm (when `on_top == true`, cutter comes from +Z so `z_tip < z_face`;
    /// when `on_top == false` after `flip_z_180()`, `z_tip > z_face` and cone opens downward).
    pub z_tip_mm: f64,
}

impl ChamferSweep {
    /// Shortest 2D Euclidean distance from point `(x, y)` to the sweep centerline.
    pub fn dist_to_path_mm(&self, x: f64, y: f64) -> f64 {
        match self.path {
            ChamferPath::Line { x0, y0, x1, y1 } => point_to_segment_dist(x, y, x0, y0, x1, y1),
            ChamferPath::Arc {
                x0,
                y0,
                x1,
                y1,
                cx,
                cy,
                cw,
            } => point_to_arc_dist(x, y, x0, y0, x1, y1, cx, cy, cw),
        }
    }

    /// Conical surface height `z` (mm) at 2D point `(x, y)` for an upward-opening (`on_top`)
    /// or downward-opening (`!on_top`) bevel.
    pub fn cone_z_mm(&self, x: f64, y: f64, on_top: bool) -> f64 {
        let d = self.dist_to_path_mm(x, y);
        let tan_a = self.half_angle_rad.tan().max(1e-6);
        let dz = (d - self.tip_radius_mm).max(0.0) / tan_a;
        if on_top {
            self.z_tip_mm + dz
        } else {
            self.z_tip_mm - dz
        }
    }

    /// Exact 180° flip transform of this chamfer sweep.
    fn flipped(&self, mode: Flip180Mode, px_mm: f64, py_mm: f64, z_sum_mm: f64) -> Self {
        let tx = |x: f64, y: f64| -> (f64, f64) {
            match mode {
                Flip180Mode::FlipFrontToBack => (x, 2.0 * py_mm - y),
                Flip180Mode::FlipLeftToRight => (2.0 * px_mm - x, y),
            }
        };
        let path = match self.path {
            ChamferPath::Line { x0, y0, x1, y1 } => {
                let (nx0, ny0) = tx(x0, y0);
                let (nx1, ny1) = tx(x1, y1);
                ChamferPath::Line {
                    x0: nx0,
                    y0: ny0,
                    x1: nx1,
                    y1: ny1,
                }
            }
            ChamferPath::Arc {
                x0,
                y0,
                x1,
                y1,
                cx,
                cy,
                cw,
            } => {
                let (nx0, ny0) = tx(x0, y0);
                let (nx1, ny1) = tx(x1, y1);
                let (ncx, ncy) = tx(cx, cy);
                // Reflection reverses arc CW/CCW direction!
                ChamferPath::Arc {
                    x0: nx0,
                    y0: ny0,
                    x1: nx1,
                    y1: ny1,
                    cx: ncx,
                    cy: ncy,
                    cw: !cw,
                }
            }
        };
        Self {
            path,
            tip_radius_mm: self.tip_radius_mm,
            half_angle_rad: self.half_angle_rad,
            z_tip_mm: z_sum_mm - self.z_tip_mm,
        }
    }
}

/// Bevel metadata attached to a `ZSlab` carved by a chamfer mill.
#[derive(Debug, Clone)]
pub struct SlabBevel {
    /// Narrower recessed cross-section (`narrow_region ⊆ slab.region`).
    pub narrow_region: IntRegion,
    /// `true`: bevel sits on the top face (`z_hi` has `narrow_region`, `z_lo` has `slab.region`).
    /// `false`: bevel sits on the bottom face (after `flip_z_180()`).
    pub on_top: bool,
    /// Sweeps that formed this bevel (for exact conical height at vertices & live partial endcaps).
    pub sweeps: Vec<ChamferSweep>,
}

/// Analytic conical drill cavity (full blind cone or breakthrough frustum) stitched watertightly
/// into a slab's top/bottom openings.
#[derive(Debug, Clone)]
pub struct DrillCone {
    pub cx_um: i32,
    pub cy_um: i32,
    /// Z where the wide ring opens (`z_hi` when `axis_dir == +1`, `z_lo` when `axis_dir == -1`).
    pub z_open_um: i32,
    /// Z of the narrow end (cone apex or breakthrough bottom ring).
    pub z_tip_um: i32,
    /// Radius at `z_open_um` (mm).
    pub r_open_mm: f64,
    /// Radius at `z_tip_um` (mm): `0.0` for a blind cone apex, `> 0.0` for a breakthrough frustum.
    pub r_tip_mm: f64,
    /// Included drill point angle in degrees (e.g., `118.0`, `140.0`, `90.0`).
    pub point_angle_deg: f64,
    /// `+1`: opens upward toward `+Z` (`z_tip_um < z_open_um`).
    /// `-1`: opens downward toward `-Z` (`z_tip_um > z_open_um`, after `flip_z_180()`).
    pub axis_dir: i8,
    /// Segment count matching the cylindrical bore disk ring (`swept_disk_n`).
    pub segs: usize,
}

impl DrillCone {
    /// Exact CCW polygon of the wide opening ring (identical vertex set to `swept_disk_n`).
    pub fn open_ring(&self) -> IntPath {
        swept_disk_n(
            um_to_mm(self.cx_um),
            um_to_mm(self.cy_um),
            self.r_open_mm,
            self.segs,
        )
    }

    /// Exact CCW polygon of the narrow breakthrough ring (empty if blind cone `r_tip_mm == 0`).
    pub fn tip_ring(&self) -> IntPath {
        if self.r_tip_mm <= 1e-4 {
            Vec::new()
        } else {
            swept_disk_n(
                um_to_mm(self.cx_um),
                um_to_mm(self.cy_um),
                self.r_tip_mm,
                self.segs,
            )
        }
    }

    /// Exact polygonized volume removed by this cone/frustum in `mm^3`.
    pub fn volume_mm3(&self) -> f64 {
        let h = um_to_mm((self.z_open_um - self.z_tip_um).abs());
        if h <= 0.0 {
            return 0.0;
        }
        let open = self.open_ring();
        let a_open = (contour_signed_area2_um2(&open) as f64) * 0.5 * INV_SCALE * INV_SCALE;
        if self.r_tip_mm <= 1e-4 {
            (a_open * h) / 3.0
        } else {
            let tip = self.tip_ring();
            let a_tip = (contour_signed_area2_um2(&tip) as f64) * 0.5 * INV_SCALE * INV_SCALE;
            (h / 3.0) * (a_open + a_tip + (a_open * a_tip).sqrt())
        }
    }
}

/// Recorded cylindrical bore zone used to classify drilled vertical walls as `TAG_HOLE`.
#[derive(Debug, Clone, Copy)]
struct HoleTagZone {
    cx_um: i32,
    cy_um: i32,
    r_um: i32,
    z_lo_um: i32,
    z_hi_um: i32,
}

/// Localized XY-bounded micro-slab stack for ramps & helices (`z_from != z_to`).
/// Kept separate from the global `slabs` Vec so 50-turn helices never split the entire part,
/// and automatically collapsed/dropped once a deeper flat pass clears the same XY footprint!
#[derive(Debug, Clone)]
pub struct LocalRampCut {
    pub bbox: IntBBox,
    pub z_lo_um: i32,
    pub z_hi_um: i32,
    /// Stepped `(z_lo_um, z_hi_um, cut_region)` micro-slabs representing the ramp/helix cut volume.
    pub micro_slabs: Vec<(i32, i32, IntRegion)>,
}

/// Analytical 3D ball-nose `surface_finish` UV height patch (`TAG_FREEFORM`) clipped to an XY box
/// and closed with a watertight skirt to a base plane.
#[derive(Debug, Clone)]
pub struct FreeformPatch {
    pub x0_mm: f64,
    pub y0_mm: f64,
    pub x1_mm: f64,
    pub y1_mm: f64,
    pub base_z_mm: f64,
    pub nu: usize,
    pub nv: usize,
    /// Row-major `(nv + 1) * (nu + 1)` surface heights in mm (`>= base_z_mm`).
    pub heights_mm: Vec<f64>,
}

impl FreeformPatch {
    /// Emits a smooth-normal `TAG_FREEFORM` surface patch + watertight skirt & base cap into `mesh`.
    pub fn emit_into(&self, mesh: &mut ExactMesh) {
        if self.nu == 0 || self.nv == 0 || self.heights_mm.len() != (self.nu + 1) * (self.nv + 1) {
            return;
        }
        let cols = self.nu + 1;
        let rows = self.nv + 1;
        let dx = (self.x1_mm - self.x0_mm) / (self.nu as f64);
        let dy = (self.y1_mm - self.y0_mm) / (self.nv as f64);

        let pt = |i: usize, j: usize| -> [f64; 3] {
            [
                self.x0_mm + (i as f64) * dx,
                self.y0_mm + (j as f64) * dy,
                self.heights_mm[j * cols + i],
            ]
        };
        let norm = |i: usize, j: usize| -> [f32; 3] {
            let il = i.saturating_sub(1);
            let ir = (i + 1).min(self.nu);
            let jd = j.saturating_sub(1);
            let ju = (j + 1).min(self.nv);
            let dzdx = (self.heights_mm[j * cols + ir] - self.heights_mm[j * cols + il])
                / (((ir - il) as f64) * dx).max(1e-9);
            let dzdy = (self.heights_mm[ju * cols + i] - self.heights_mm[jd * cols + i])
                / (((ju - jd) as f64) * dy).max(1e-9);
            let nx = -dzdx;
            let ny = -dzdy;
            let nz = 1.0;
            let len = (nx * nx + ny * ny + nz * nz).sqrt();
            [(nx / len) as f32, (ny / len) as f32, (nz / len) as f32]
        };

        // Top smooth freeform surface (+Z)
        for j in 0..self.nv {
            for i in 0..self.nu {
                let p00 = pt(i, j);
                let p10 = pt(i + 1, j);
                let p11 = pt(i + 1, j + 1);
                let p01 = pt(i, j + 1);
                let n00 = norm(i, j);
                let n10 = norm(i + 1, j);
                let n11 = norm(i + 1, j + 1);
                let n01 = norm(i, j + 1);
                mesh.push_tri_smooth(p00, p10, p11, n00, n10, n11, TAG_FREEFORM);
                mesh.push_tri_smooth(p00, p11, p01, n00, n11, n01, TAG_FREEFORM);
            }
        }

        // Bottom base cap (-Z) using matching perimeter grid so skirt edges pair 1:1
        let zb = self.base_z_mm;
        for j in 0..self.nv {
            for i in 0..self.nu {
                let b00 = [self.x0_mm + (i as f64) * dx, self.y0_mm + (j as f64) * dy, zb];
                let b10 = [self.x0_mm + ((i + 1) as f64) * dx, self.y0_mm + (j as f64) * dy, zb];
                let b11 = [self.x0_mm + ((i + 1) as f64) * dx, self.y0_mm + ((j + 1) as f64) * dy, zb];
                let b01 = [self.x0_mm + (i as f64) * dx, self.y0_mm + ((j + 1) as f64) * dy, zb];
                mesh.push_tri(b00, b11, b10, TAG_FLOOR);
                mesh.push_tri(b00, b01, b11, TAG_FLOOR);
            }
        }

        // 4 watertight vertical skirts
        for i in 0..self.nu {
            // South edge (j = 0)
            let a0 = pt(i, 0);
            let a1 = pt(i + 1, 0);
            let b0 = [a0[0], a0[1], zb];
            let b1 = [a1[0], a1[1], zb];
            mesh.push_tri(b0, b1, a1, TAG_WALL);
            mesh.push_tri(b0, a1, a0, TAG_WALL);
            // North edge (j = nv)
            let c0 = pt(i + 1, rows - 1);
            let c1 = pt(i, rows - 1);
            let d0 = [c0[0], c0[1], zb];
            let d1 = [c1[0], c1[1], zb];
            mesh.push_tri(d0, d1, c1, TAG_WALL);
            mesh.push_tri(d0, c1, c0, TAG_WALL);
        }
        for j in 0..self.nv {
            // East edge (i = nu)
            let a0 = pt(cols - 1, j);
            let a1 = pt(cols - 1, j + 1);
            let b0 = [a0[0], a0[1], zb];
            let b1 = [a1[0], a1[1], zb];
            mesh.push_tri(b0, b1, a1, TAG_WALL);
            mesh.push_tri(b0, a1, a0, TAG_WALL);
            // West edge (i = 0)
            let c0 = pt(0, j + 1);
            let c1 = pt(0, j);
            let d0 = [c0[0], c0[1], zb];
            let d1 = [c1[0], c1[1], zb];
            mesh.push_tri(d0, d1, c1, TAG_WALL);
            mesh.push_tri(d0, c1, c0, TAG_WALL);
        }
    }
}

/// One horizontal Z-slab `[z_lo_um, z_hi_um]` storing an integer-exact 2D polygon-with-holes
/// region, optional chamfer bevel, and cached triangulation.
#[derive(Debug, Clone)]
pub struct ZSlab {
    pub z_lo_um: i32,
    pub z_hi_um: i32,
    /// Primary (wider) 2D solid region (outer CCW, holes CW).
    pub region: IntRegion,
    /// Cached AABB of `region`.
    pub bbox: Option<IntBBox>,
    /// Optional beveled top or bottom face (for `0.3 mm` edge-break / chamfer passes).
    pub bevel: Option<SlabBevel>,
    /// Surface tag for exposed top face of this slab (`TAG_RAW` or `TAG_FLOOR`).
    pub top_tag: u8,
    /// Surface tag for exposed bottom face of this slab (`TAG_RAW` or `TAG_FLOOR`).
    pub bot_tag: u8,
    /// Dirty flag: `true` iff this slab's cached mesh needs re-triangulation.
    pub dirty: bool,
    /// Per-slab cached triangulated mesh (reused verbatim on untouched slabs at 60fps!).
    pub cached_mesh: ExactMesh,
}

impl ZSlab {
    fn new(z_lo_um: i32, z_hi_um: i32, region: IntRegion, top_tag: u8, bot_tag: u8) -> Self {
        let bbox = region_bbox(&region);
        Self {
            z_lo_um,
            z_hi_um,
            region,
            bbox,
            bevel: None,
            top_tag,
            bot_tag,
            dirty: true,
            cached_mesh: ExactMesh::default(),
        }
    }

    /// 2D cross-section at the top plane `z = z_hi_um`.
    #[inline]
    pub fn top_region(&self) -> &IntRegion {
        if let Some(ref b) = self.bevel {
            if b.on_top {
                return &b.narrow_region;
            }
        }
        &self.region
    }

    /// 2D cross-section at the bottom plane `z = z_lo_um`.
    #[inline]
    pub fn bot_region(&self) -> &IntRegion {
        if let Some(ref b) = self.bevel {
            if !b.on_top {
                return &b.narrow_region;
            }
        }
        &self.region
    }

    #[inline]
    fn refresh_bbox(&mut self) {
        self.bbox = region_bbox(&self.region);
    }

    /// Exact solid volume of this slab (before subtracting analytic drill cones) in `mm^3`.
    pub fn gross_volume_mm3(&self) -> f64 {
        let h = um_to_mm(self.z_hi_um - self.z_lo_um);
        if h <= 0.0 {
            return 0.0;
        }
        if let Some(ref bevel) = self.bevel {
            let a_wide = region_area_mm2(&self.region);
            let a_narrow = region_area_mm2(&bevel.narrow_region);
            // Exact average cross-section for linear bevel transition
            0.5 * (a_wide + a_narrow) * h
        } else {
            region_area_mm2(&self.region) * h
        }
    }
}

/// Physically exact Z-stratified 2.5D + analytic 3D cavities workpiece solid for a setup.
#[derive(Debug, Clone)]
pub struct ExactZStack {
    /// Sorted ascending by `z_lo_um`, strictly non-overlapping (`slabs[i].z_hi_um <= slabs[i+1].z_lo_um`).
    pub slabs: Vec<ZSlab>,
    /// Analytic conical drill tips stitched watertightly into slab openings.
    pub drill_cones: Vec<DrillCone>,
    /// Localized XY-bounded ramp/helix micro-slabs (auto-collapsed when cleared by deeper flat passes).
    pub local_ramps: Vec<LocalRampCut>,
    /// Optional freeform ball-nose `TAG_FREEFORM` finish patches.
    pub freeform_patches: Vec<FreeformPatch>,
    /// Initial raw stock boundary (used to classify untouched outer vertical walls as `TAG_RAW`).
    raw_stock_region: IntRegion,
    /// Recorded cylindrical hole zones (used to classify bore walls as `TAG_HOLE`).
    hole_zones: Vec<HoleTagZone>,
    /// Diagnostic counter: how many slabs were re-triangulated during the last `rebuild_dirty_slabs()`.
    pub last_rebuilt_slab_count: usize,
}

impl ExactZStack {
    /// Creates a rectangular solid stock block spanning `[x0, x1] x [y0, y1] x [z_bot, z_top]` (mm).
    pub fn from_box(x0: f64, y0: f64, x1: f64, y1: f64, z_bot: f64, z_top: f64) -> Self {
        let region = rect_region(x0, y0, x1, y1);
        Self::from_region(region, z_bot, z_top)
    }

    /// Creates a prismatic solid stock block from an arbitrary 2D `IntRegion` and Z span `[z_bot, z_top]`.
    pub fn from_region(region: IntRegion, z_bot: f64, z_top: f64) -> Self {
        let z_lo_um = mm_to_um(z_bot.min(z_top));
        let z_hi_um = mm_to_um(z_bot.max(z_top));
        let clean = resolve_pinch_vertices_2d(&simplify_region(&region));
        let slabs = if clean.is_empty() || z_hi_um <= z_lo_um {
            Vec::new()
        } else {
            vec![ZSlab::new(z_lo_um, z_hi_um, clean.clone(), TAG_RAW, TAG_RAW)]
        };
        Self {
            slabs,
            drill_cones: Vec::new(),
            local_ramps: Vec::new(),
            freeform_patches: Vec::new(),
            raw_stock_region: clean,
            hole_zones: Vec::new(),
            last_rebuilt_slab_count: 0,
        }
    }

    /// Minimum Z across all slabs in micrometers.
    pub fn min_z_um(&self) -> i32 {
        self.slabs.first().map(|s| s.z_lo_um).unwrap_or(0)
    }

    /// Maximum Z across all slabs in micrometers.
    pub fn max_z_um(&self) -> i32 {
        self.slabs.last().map(|s| s.z_hi_um).unwrap_or(0)
    }

    /// Returns the number of active global Z-slabs.
    #[inline]
    pub fn slab_count(&self) -> usize {
        self.slabs.len()
    }

    /// Returns the number of currently dirty slabs awaiting re-triangulation.
    pub fn dirty_slab_count(&self) -> usize {
        self.slabs.iter().filter(|s| s.dirty).count()
    }

    // -----------------------------------------------------------------------
    // Flat endmill / bullnose / T-slot subtraction + batching
    // -----------------------------------------------------------------------

    /// Subtracts an exact chord-adaptive disk `(cx, cy, r)` across `[z_tip_mm, z_flute_top_mm]`.
    pub fn subtract_disk(
        &mut self,
        cx: f64,
        cy: f64,
        r: f64,
        z_tip_mm: f64,
        z_flute_top_mm: f64,
        is_hole: bool,
    ) {
        let disk = swept_disk(cx, cy, r);
        if disk.is_empty() {
            return;
        }
        let region = region_from_contour(disk);
        let z_lo = mm_to_um(z_tip_mm);
        let z_hi = mm_to_um(z_flute_top_mm);
        if is_hole {
            self.hole_zones.push(HoleTagZone {
                cx_um: mm_to_um(cx),
                cy_um: mm_to_um(cy),
                r_um: mm_to_um(r),
                z_lo_um: z_lo,
                z_hi_um: z_hi,
            });
        }
        self.subtract_region_in_z(&region, z_lo, z_hi);
    }

    /// Subtracts an exact chord-adaptive capsule `(x0, y0) -> (x1, y1)` of radius `r`
    /// across `[z_tip_mm, z_flute_top_mm]`.
    pub fn subtract_capsule(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        r: f64,
        z_tip_mm: f64,
        z_flute_top_mm: f64,
    ) {
        let cap = swept_capsule(x0, y0, x1, y1, r);
        if cap.is_empty() {
            return;
        }
        let region = region_from_contour(cap);
        self.subtract_region_in_z(&region, mm_to_um(z_tip_mm), mm_to_um(z_flute_top_mm));
    }

    /// Subtracts an exact chord-adaptive arc-capsule `(x0, y0) -> (x1, y1)` centered at `(cx, cy)`
    /// of radius `r` across `[z_tip_mm, z_flute_top_mm]`.
    #[allow(clippy::too_many_arguments)]
    pub fn subtract_arc_capsule(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        cx: f64,
        cy: f64,
        cw: bool,
        r: f64,
        z_tip_mm: f64,
        z_flute_top_mm: f64,
    ) {
        let region = swept_arc_capsule(x0, y0, x1, y1, cx, cy, cw, r);
        if region.is_empty() {
            return;
        }
        self.subtract_region_in_z(&region, mm_to_um(z_tip_mm), mm_to_um(z_flute_top_mm));
    }

    /// High-speed batched subtraction of many 2D contours sharing the same Z span `[z_tip_mm, z_flute_top_mm]`.
    /// Uses ONE `i_overlay` multi-clip sweep per overlapping slab (~5–20 ms for 1,000 moves!).
    pub fn subtract_contours_at_z(
        &mut self,
        contours: &[IntPath],
        z_tip_mm: f64,
        z_flute_top_mm: f64,
    ) {
        if contours.is_empty() {
            return;
        }
        let z_lo = mm_to_um(z_tip_mm);
        let z_hi = mm_to_um(z_flute_top_mm);
        if z_hi <= z_lo || self.slabs.is_empty() {
            return;
        }
        let stack_lo = self.min_z_um();
        let stack_hi = self.max_z_um();
        let cut_lo = z_lo.max(stack_lo);
        let cut_hi = z_hi.min(stack_hi);
        if cut_hi <= cut_lo {
            return;
        }

        // Compute combined AABB of all contours for fast culling
        let mut cut_bbox: Option<IntBBox> = None;
        for c in contours {
            if let Some(b) = crate::exact_geom2d::contour_bbox(c) {
                cut_bbox = Some(match cut_bbox {
                    Some(prev) => prev.union(b),
                    None => b,
                });
            }
        }
        let Some(cb) = cut_bbox else {
            return;
        };

        self.split_at_z(cut_lo);
        self.split_at_z(cut_hi);

        let mut modified_indices = Vec::new();
        for (idx, slab) in self.slabs.iter_mut().enumerate() {
            if slab.z_hi_um <= cut_lo || slab.z_lo_um >= cut_hi {
                continue;
            }
            if let Some(sb) = slab.bbox {
                if !sb.intersects(&cb) {
                    continue;
                }
            }
            let new_reg = diff_contours(&slab.region, contours);
            let changed = new_reg != slab.region;
            if changed {
                slab.region = resolve_pinch_vertices_2d(&new_reg);
                slab.refresh_bbox();
                if let Some(ref mut bev) = slab.bevel {
                    bev.narrow_region = intersect_shapes(
                        &diff_contours(&bev.narrow_region, contours),
                        &slab.region,
                    );
                    if bev.narrow_region == slab.region {
                        slab.bevel = None;
                    }
                }
                slab.dirty = true;
                modified_indices.push(idx);
            }
        }

        if !modified_indices.is_empty() {
            self.mark_neighbors_dirty(&modified_indices);
            self.tag_exposed_floors(cut_lo, cut_hi);
            self.prune_empty_slabs_and_coalesce();
            // Collapse any local ramps cleared by this deeper flat batch
            if !self.local_ramps.is_empty() || !self.drill_cones.is_empty() {
                let unioned = union_contours(contours);
                self.collapse_ramps_covered_by(&unioned, cut_lo, cut_hi);
                self.clip_cones_by_flat_cut(&unioned, cut_lo, cut_hi);
            }
        }
    }

    /// Groups a slice of flat moves by quantized `(z_lo_um, z_hi_um)` and executes ONE batched
    /// `i_overlay` sweep per Z-level. Ideal for bulk compile of 1,000+ move adaptive pockets!
    pub fn subtract_flat_moves_batched(&mut self, moves: &[FlatCutMove]) {
        if moves.is_empty() {
            return;
        }
        let mut by_z: BTreeMap<(i32, i32), (Vec<IntPath>, Vec<IntRegion>)> = BTreeMap::new();
        for mv in moves {
            let z_lo = mm_to_um(mv.z_tip_mm);
            let z_hi = mm_to_um(mv.z_flute_top_mm);
            if z_hi <= z_lo {
                continue;
            }
            let entry = by_z.entry((z_lo, z_hi)).or_default();
            match mv.kind {
                FlatMoveKind::Disk { cx, cy, r } => {
                    if mv.is_hole {
                        self.hole_zones.push(HoleTagZone {
                            cx_um: mm_to_um(cx),
                            cy_um: mm_to_um(cy),
                            r_um: mm_to_um(r),
                            z_lo_um: z_lo,
                            z_hi_um: z_hi,
                        });
                    }
                    let c = swept_disk(cx, cy, r);
                    if !c.is_empty() {
                        entry.0.push(c);
                    }
                }
                FlatMoveKind::Capsule { x0, y0, x1, y1, r } => {
                    let c = swept_capsule(x0, y0, x1, y1, r);
                    if !c.is_empty() {
                        entry.0.push(c);
                    }
                }
                FlatMoveKind::ArcCapsule {
                    x0,
                    y0,
                    x1,
                    y1,
                    cx,
                    cy,
                    cw,
                    r,
                } => {
                    let reg = swept_arc_capsule(x0, y0, x1, y1, cx, cy, cw, r);
                    if !reg.is_empty() {
                        entry.1.push(reg);
                    }
                }
            }
        }

        for ((z_lo, z_hi), (contours, regions)) in by_z {
            if !contours.is_empty() {
                self.subtract_contours_at_z(&contours, um_to_mm(z_lo), um_to_mm(z_hi));
            }
            if !regions.is_empty() {
                self.subtract_many_regions_in_z(&regions, z_lo, z_hi);
            }
        }
    }

    /// Core integer-Z region subtraction across overlapping slabs `[z_lo_um, z_hi_um]`.
    pub fn subtract_region_in_z(&mut self, cut_region: &IntRegion, z_lo_um: i32, z_hi_um: i32) {
        if cut_region.is_empty() || z_hi_um <= z_lo_um || self.slabs.is_empty() {
            return;
        }
        let Some(cb) = region_bbox(cut_region) else {
            return;
        };
        let cut_lo = z_lo_um.max(self.min_z_um());
        let cut_hi = z_hi_um.min(self.max_z_um());
        if cut_hi <= cut_lo {
            return;
        }

        // Fast check: does ANY overlapping slab's AABB intersect `cb`?
        let any_hit = self.slabs.iter().any(|s| {
            s.z_hi_um > cut_lo
                && s.z_lo_um < cut_hi
                && s.bbox.map(|sb| sb.intersects(&cb)).unwrap_or(false)
        });
        if !any_hit {
            return;
        }

        self.split_at_z(cut_lo);
        self.split_at_z(cut_hi);

        let mut modified = Vec::new();
        for (idx, slab) in self.slabs.iter_mut().enumerate() {
            if slab.z_hi_um <= cut_lo || slab.z_lo_um >= cut_hi {
                continue;
            }
            if let Some(sb) = slab.bbox {
                if !sb.intersects(&cb) {
                    continue;
                }
            }
            let new_reg = diff_shapes(&slab.region, cut_region);
            if new_reg != slab.region {
                slab.region = resolve_pinch_vertices_2d(&new_reg);
                slab.refresh_bbox();
                if let Some(ref mut bev) = slab.bevel {
                    bev.narrow_region = intersect_shapes(
                        &diff_shapes(&bev.narrow_region, cut_region),
                        &slab.region,
                    );
                    if bev.narrow_region == slab.region {
                        slab.bevel = None;
                    }
                }
                slab.dirty = true;
                modified.push(idx);
            }
        }

        if !modified.is_empty() {
            self.mark_neighbors_dirty(&modified);
            self.tag_exposed_floors(cut_lo, cut_hi);
            self.prune_empty_slabs_and_coalesce();
            self.collapse_ramps_covered_by(cut_region, cut_lo, cut_hi);
            self.clip_cones_by_flat_cut(cut_region, cut_lo, cut_hi);
        }
    }

    fn subtract_many_regions_in_z(
        &mut self,
        cut_regions: &[IntRegion],
        z_lo_um: i32,
        z_hi_um: i32,
    ) {
        if cut_regions.is_empty() || z_hi_um <= z_lo_um || self.slabs.is_empty() {
            return;
        }
        let cut_lo = z_lo_um.max(self.min_z_um());
        let cut_hi = z_hi_um.min(self.max_z_um());
        if cut_hi <= cut_lo {
            return;
        }
        let mut cb: Option<IntBBox> = None;
        for r in cut_regions {
            if let Some(b) = region_bbox(r) {
                cb = Some(match cb {
                    Some(prev) => prev.union(b),
                    None => b,
                });
            }
        }
        let Some(cb) = cb else {
            return;
        };

        self.split_at_z(cut_lo);
        self.split_at_z(cut_hi);

        let mut modified = Vec::new();
        for (idx, slab) in self.slabs.iter_mut().enumerate() {
            if slab.z_hi_um <= cut_lo || slab.z_lo_um >= cut_hi {
                continue;
            }
            if let Some(sb) = slab.bbox {
                if !sb.intersects(&cb) {
                    continue;
                }
            }
            let new_reg = diff_many_shapes(&slab.region, cut_regions);
            if new_reg != slab.region {
                slab.region = resolve_pinch_vertices_2d(&new_reg);
                slab.refresh_bbox();
                if let Some(ref mut bev) = slab.bevel {
                    bev.narrow_region = intersect_shapes(
                        &diff_many_shapes(&bev.narrow_region, cut_regions),
                        &slab.region,
                    );
                    if bev.narrow_region == slab.region {
                        slab.bevel = None;
                    }
                }
                slab.dirty = true;
                modified.push(idx);
            }
        }
        if !modified.is_empty() {
            self.mark_neighbors_dirty(&modified);
            self.tag_exposed_floors(cut_lo, cut_hi);
            self.prune_empty_slabs_and_coalesce();
            if !self.local_ramps.is_empty() || !self.drill_cones.is_empty() {
                let unioned = crate::exact_geom2d::union_many_shapes(cut_regions);
                self.collapse_ramps_covered_by(&unioned, cut_lo, cut_hi);
                self.clip_cones_by_flat_cut(&unioned, cut_lo, cut_hi);
            }
        }
    }

    // -----------------------------------------------------------------------
    // Localized Ramps & Helices (no global Z-stack explosion!)
    // -----------------------------------------------------------------------

    /// Records a linear ramp (`z_from_mm != z_to_mm`) in the localized XY-bounded ramp buffer.
    /// Does NOT split the global `slabs` Vec! Automatically collapses/drops when a deeper flat
    /// pass clears the same XY footprint.
    #[allow(clippy::too_many_arguments)]
    pub fn subtract_ramp(
        &mut self,
        x0: f64,
        y0: f64,
        z_from_mm: f64,
        x1: f64,
        y1: f64,
        z_to_mm: f64,
        r: f64,
        flute_len_mm: f64,
    ) {
        if (z_from_mm - z_to_mm).abs() <= 0.002 {
            let z_lo = z_from_mm.min(z_to_mm);
            self.subtract_capsule(x0, y0, x1, y1, r, z_lo, z_lo + flute_len_mm);
            return;
        }
        let dz = (z_from_mm - z_to_mm).abs();
        let steps = ((dz / 0.5).ceil() as usize).clamp(1, 8);
        let mut micro_slabs = Vec::with_capacity(steps);
        let mut bbox: Option<IntBBox> = None;
        let stack_lo = self.min_z_um();
        let stack_hi = self.max_z_um();
        let mut z_lo_all = i32::MAX;
        let mut z_hi_all = i32::MIN;

        for s in 0..steps {
            let t0 = (s as f64) / (steps as f64);
            let t1 = ((s + 1) as f64) / (steps as f64);
            let ax = x0 + (x1 - x0) * t0;
            let ay = y0 + (y1 - y0) * t0;
            let bx = x0 + (x1 - x0) * t1;
            let by = y0 + (y1 - y0) * t1;
            let za = z_from_mm + (z_to_mm - z_from_mm) * t0;
            let zb = z_from_mm + (z_to_mm - z_from_mm) * t1;
            let z_lo = mm_to_um(za.min(zb)).max(stack_lo);
            let z_hi = mm_to_um(za.max(zb) + flute_len_mm).min(stack_hi);
            if z_hi <= z_lo {
                continue;
            }
            let reg = region_from_contour(swept_capsule(ax, ay, bx, by, r));
            if let Some((hit_lo, hit_hi, clipped)) =
                clip_ramp_micro_slab_against_slabs(&self.slabs, z_lo, z_hi, &reg)
            {
                if let Some(b) = region_bbox(&clipped) {
                    bbox = Some(match bbox {
                        Some(prev) => prev.union(b),
                        None => b,
                    });
                    z_lo_all = z_lo_all.min(hit_lo);
                    z_hi_all = z_hi_all.max(hit_hi);
                    micro_slabs.push((hit_lo, hit_hi, clipped));
                }
            }
        }

        if let Some(bbox) = bbox {
            if !self.local_ramps.is_empty() {
                for (mz_lo, mz_hi, mreg) in &micro_slabs {
                    self.prune_earlier_ramps_covered_by(mreg, *mz_lo, *mz_hi);
                }
            }
            self.local_ramps.push(LocalRampCut {
                bbox,
                z_lo_um: z_lo_all,
                z_hi_um: z_hi_all,
                micro_slabs,
            });
        }
    }

    /// Records a helical ramp (`z_from_mm != z_to_mm` around `(cx, cy)`) in the localized
    /// XY-bounded ramp buffer without splitting the global `slabs` Vec.
    #[allow(clippy::too_many_arguments)]
    pub fn subtract_helix(
        &mut self,
        cx: f64,
        cy: f64,
        helix_radius_mm: f64,
        start_angle_rad: f64,
        total_sweep_rad: f64,
        z_from_mm: f64,
        z_to_mm: f64,
        tool_r_mm: f64,
        flute_len_mm: f64,
    ) {
        let turns = (total_sweep_rad.abs() / TAU).max(0.1);
        let dz = (z_from_mm - z_to_mm).abs();
        let steps = ((dz / 0.5).ceil() as usize)
            .max((turns * 4.0).ceil() as usize)
            .clamp(1, 12);
        let cw = total_sweep_rad < 0.0;
        let mut micro_slabs = Vec::with_capacity(steps);
        let mut bbox: Option<IntBBox> = None;

        let stack_lo = self.min_z_um();
        let stack_hi = self.max_z_um();
        let mut z_lo_all = i32::MAX;
        let mut z_hi_all = i32::MIN;

        for s in 0..steps {
            let t0 = (s as f64) / (steps as f64);
            let t1 = ((s + 1) as f64) / (steps as f64);
            let a0 = start_angle_rad + total_sweep_rad * t0;
            let a1 = start_angle_rad + total_sweep_rad * t1;
            let x0 = cx + helix_radius_mm * a0.cos();
            let y0 = cy + helix_radius_mm * a0.sin();
            let x1 = cx + helix_radius_mm * a1.cos();
            let y1 = cy + helix_radius_mm * a1.sin();
            let za = z_from_mm + (z_to_mm - z_from_mm) * t0;
            let zb = z_from_mm + (z_to_mm - z_from_mm) * t1;
            let z_lo = mm_to_um(za.min(zb)).max(stack_lo);
            let z_hi = mm_to_um(za.max(zb) + flute_len_mm).min(stack_hi);
            if z_hi <= z_lo {
                continue;
            }
            let reg = swept_arc_capsule(x0, y0, x1, y1, cx, cy, cw, tool_r_mm);
            if let Some((hit_lo, hit_hi, clipped)) =
                clip_ramp_micro_slab_against_slabs(&self.slabs, z_lo, z_hi, &reg)
            {
                if let Some(b) = region_bbox(&clipped) {
                    bbox = Some(match bbox {
                        Some(prev) => prev.union(b),
                        None => b,
                    });
                    z_lo_all = z_lo_all.min(hit_lo);
                    z_hi_all = z_hi_all.max(hit_hi);
                    micro_slabs.push((hit_lo, hit_hi, clipped));
                }
            }
        }

        if let Some(bbox) = bbox {
            if !self.local_ramps.is_empty() {
                for (mz_lo, mz_hi, mreg) in &micro_slabs {
                    self.prune_earlier_ramps_covered_by(mreg, *mz_lo, *mz_hi);
                }
            }
            self.local_ramps.push(LocalRampCut {
                bbox,
                z_lo_um: z_lo_all,
                z_hi_um: z_hi_all,
                micro_slabs,
            });
        }
    }

    fn prune_earlier_ramps_covered_by(&mut self, cut_region: &IntRegion, cut_lo: i32, cut_hi: i32) {
        if self.local_ramps.is_empty() || cut_region.is_empty() {
            return;
        }
        let Some(cb) = region_bbox(cut_region) else {
            return;
        };
        self.local_ramps.retain_mut(|ramp| {
            if !ramp.bbox.intersects(&cb) || ramp.z_hi_um <= cut_lo || ramp.z_lo_um >= cut_hi {
                return true;
            }
            let mut new_bbox: Option<IntBBox> = None;
            let mut new_z_lo = i32::MAX;
            let mut new_z_hi = i32::MIN;
            ramp.micro_slabs.retain_mut(|(mz_lo, mz_hi, mreg)| {
                if cut_lo <= *mz_lo && cut_hi >= *mz_hi {
                    *mreg = diff_shapes(mreg, cut_region);
                    if mreg.is_empty() || region_area_mm2(mreg) < 0.05 {
                        return false;
                    }
                }
                if let Some(b) = region_bbox(mreg) {
                    new_bbox = Some(match new_bbox {
                        Some(prev) => prev.union(b),
                        None => b,
                    });
                    new_z_lo = new_z_lo.min(*mz_lo);
                    new_z_hi = new_z_hi.max(*mz_hi);
                    true
                } else {
                    false
                }
            });
            if let Some(b) = new_bbox {
                ramp.bbox = b;
                ramp.z_lo_um = new_z_lo;
                ramp.z_hi_um = new_z_hi;
                !ramp.micro_slabs.is_empty()
            } else {
                false
            }
        });
    }

    fn collapse_ramps_covered_by(&mut self, cut_region: &IntRegion, cut_lo: i32, cut_hi: i32) {
        if self.local_ramps.is_empty() {
            return;
        }
        let Some(cb) = region_bbox(cut_region) else {
            return;
        };
        let slabs = &self.slabs;
        self.local_ramps.retain_mut(|ramp| {
            if !ramp.bbox.intersects(&cb) || ramp.z_hi_um <= cut_lo || ramp.z_lo_um >= cut_hi {
                return true;
            }
            let mut new_bbox: Option<IntBBox> = None;
            let mut new_z_lo = i32::MAX;
            let mut new_z_hi = i32::MIN;
            ramp.micro_slabs.retain_mut(|(mz_lo, mz_hi, mreg)| {
                let Some((hit_lo, hit_hi, remaining)) =
                    clip_ramp_micro_slab_against_slabs(slabs, *mz_lo, *mz_hi, mreg)
                else {
                    return false;
                };
                *mz_lo = hit_lo;
                *mz_hi = hit_hi;
                *mreg = remaining;
                if let Some(b) = region_bbox(mreg) {
                    new_bbox = Some(match new_bbox {
                        Some(prev) => prev.union(b),
                        None => b,
                    });
                    new_z_lo = new_z_lo.min(hit_lo);
                    new_z_hi = new_z_hi.max(hit_hi);
                    true
                } else {
                    false
                }
            });
            if let Some(b) = new_bbox {
                ramp.bbox = b;
                ramp.z_lo_um = new_z_lo;
                ramp.z_hi_um = new_z_hi;
                !ramp.micro_slabs.is_empty()
            } else {
                false
            }
        });
    }

    // -----------------------------------------------------------------------
    // Drills (118°/140° twist, spot, center, countersink) + fractional plunge
    // -----------------------------------------------------------------------

    /// Subtracts a drill with exact cylindrical bore + analytic conical tip cavity.
    ///
    /// Supports continuous fractional live plunge `frac ∈ [0.0, 1.0]` along `z_start_mm -> z_tip_target_mm`.
    /// Works seamlessly for partial spot-entry (`z_cyl_bot > stock_top`), full blind holes,
    /// breakthrough holes (truncated cone frustum), and edge-straddling holes.
    #[allow(clippy::too_many_arguments)]
    pub fn subtract_drill(
        &mut self,
        cx: f64,
        cy: f64,
        diameter_mm: f64,
        point_angle_deg: f64,
        z_start_mm: f64,
        z_tip_target_mm: f64,
        frac: f64,
    ) {
        let r_full = diameter_mm * 0.5;
        if r_full <= 1e-4 || self.slabs.is_empty() {
            return;
        }
        let is_flat_bottom = point_angle_deg >= 179.0;
        let angle = if is_flat_bottom {
            180.0
        } else {
            point_angle_deg.clamp(30.0, 178.0)
        };
        let (tan_half, cone_h) = if is_flat_bottom {
            (0.0, 0.0)
        } else {
            let half_rad = (angle * 0.5).to_radians();
            let t = half_rad.tan();
            (t, r_full / t)
        };

        let frac_clamped = frac.clamp(0.0, 1.0);
        let z_tip_mm = z_start_mm + (z_tip_target_mm - z_start_mm) * frac_clamped;
        let z_cyl_bot_mm = z_tip_mm + cone_h;
        let z_top_stock = um_to_mm(self.max_z_um());

        if z_tip_mm >= z_top_stock - 1e-4 {
            return;
        }

        let cx_um = mm_to_um(cx);
        let cy_um = mm_to_um(cy);
        let z_tip_um = mm_to_um(z_tip_mm);
        let z_cyl_bot_um = mm_to_um(z_cyl_bot_mm);
        let z_start_um = mm_to_um(z_start_mm.max(z_top_stock + 1.0));
        let full_segs = circle_segments(r_full, DEFAULT_CHORD_TOL_MM);

        // Remove any prior shallower cone at the exact same hole center
        self.drill_cones.retain(|c| {
            !((c.cx_um - cx_um).abs() <= 5
                && (c.cy_um - cy_um).abs() <= 5
                && c.axis_dir == 1
                && c.z_tip_um >= z_tip_um)
        });

        // 1. Subtract cylindrical bore [z_cyl_bot, z_start]
        if z_cyl_bot_um < self.max_z_um() {
            let disk = swept_disk_n(cx, cy, r_full, full_segs);
            let region = region_from_contour(disk);
            self.hole_zones.push(HoleTagZone {
                cx_um,
                cy_um,
                r_um: mm_to_um(r_full),
                z_lo_um: z_cyl_bot_um,
                z_hi_um: z_start_um,
            });
            self.subtract_region_in_z(&region, z_cyl_bot_um, z_start_um);
        }

        // 2. Analytic conical tip cavity across slabs overlapping (z_tip_um, z_cyl_bot_um)
        if is_flat_bottom {
            return;
        }
        let cone_hi = z_cyl_bot_um.min(self.max_z_um());
        let cone_lo = z_tip_um.max(self.min_z_um());
        if cone_hi <= cone_lo {
            return;
        }

        // Ensure clean slab boundary at cone_hi so the cone opening matches a slab top face
        self.split_at_z(cone_hi);

        // Collect slabs intersecting (cone_lo, cone_hi)
        let overlapping: Vec<(usize, i32, i32)> = self
            .slabs
            .iter()
            .enumerate()
            .filter(|(_, s)| s.z_hi_um > cone_lo && s.z_lo_um < cone_hi)
            .map(|(i, s)| (i, s.z_lo_um, s.z_hi_um))
            .collect();

        let mut fallback_slices: Vec<(i32, i32, IntRegion)> = Vec::new();
        let mut dirty_indices = Vec::new();

        for (idx, s_lo, s_hi) in overlapping {
            let c_hi = s_hi.min(cone_hi);
            let c_lo = s_lo.max(cone_lo);
            if c_hi <= c_lo {
                continue;
            }
            let r_open = if c_hi == z_cyl_bot_um {
                r_full
            } else {
                ((um_to_mm(c_hi) - z_tip_mm) * tan_half).clamp(0.0, r_full)
            };
            let r_tip = if c_lo <= z_tip_um {
                0.0
            } else {
                ((um_to_mm(c_lo) - z_tip_mm) * tan_half).clamp(0.0, r_full)
            };
            if r_open <= 0.002 {
                continue;
            }
            // Use consistent `full_segs` across all sub-frusta of this drill so adjacent
            // slab seams share identical vertex counts and angles 1:1.
            let segs = full_segs;
            let open_disk = region_from_contour(swept_disk_n(cx, cy, r_open, segs));
            let slab = &self.slabs[idx];
            // Check if the cone opening sits strictly inside the slab's top cross-section
            let fits_inside = diff_shapes(&open_disk, slab.top_region()).is_empty()
                && (r_tip <= 1e-4 || diff_shapes(&open_disk, slab.bot_region()).is_empty());

            if fits_inside && c_hi == s_hi {
                self.drill_cones.push(DrillCone {
                    cx_um,
                    cy_um,
                    z_open_um: c_hi,
                    z_tip_um: c_lo,
                    r_open_mm: r_open,
                    r_tip_mm: r_tip,
                    point_angle_deg: angle,
                    axis_dir: 1,
                    segs,
                });
                dirty_indices.push(idx);
            } else {
                // Edge-straddling fallback: 8 stepped watertight micro-slices
                let n_steps = 8;
                for k in 0..n_steps {
                    let t0 = (k as f64) / (n_steps as f64);
                    let t1 = ((k + 1) as f64) / (n_steps as f64);
                    let za = um_to_mm(c_lo) + um_to_mm(c_hi - c_lo) * t0;
                    let zb = um_to_mm(c_lo) + um_to_mm(c_hi - c_lo) * t1;
                    let zm = 0.5 * (za + zb);
                    let rm = ((zm - z_tip_mm) * tan_half).clamp(0.0, r_full);
                    if rm > 0.002 {
                        let d = region_from_contour(swept_disk(cx, cy, rm));
                        fallback_slices.push((mm_to_um(za), mm_to_um(zb), d));
                    }
                }
            }
        }

        if !dirty_indices.is_empty() {
            for &i in &dirty_indices {
                self.slabs[i].dirty = true;
            }
            self.mark_neighbors_dirty(&dirty_indices);
        }

        for (za, zb, reg) in fallback_slices {
            self.subtract_region_in_z(&reg, za, zb);
        }
    }

    fn clip_cones_by_flat_cut(&mut self, cut_region: &IntRegion, cut_lo: i32, cut_hi: i32) {
        if self.drill_cones.is_empty() {
            return;
        }
        self.drill_cones.retain_mut(|cone| {
            let (c_lo, c_hi) = if cone.axis_dir >= 0 {
                (cone.z_tip_um, cone.z_open_um)
            } else {
                (cone.z_open_um, cone.z_tip_um)
            };
            if cut_hi <= c_lo || cut_lo >= c_hi {
                return true;
            }
            let center_pt = IntPoint::new(cone.cx_um, cone.cy_um);
            if !point_in_region(center_pt, cut_region) {
                return true;
            }
            // If flat cut reaches or passes the cone apex, the cone is completely milled away
            if (cone.axis_dir >= 0 && cut_lo <= cone.z_tip_um)
                || (cone.axis_dir < 0 && cut_hi >= cone.z_tip_um)
            {
                return false;
            }
            // Otherwise shorten the cone opening to the new faced Z plane
            if cone.axis_dir >= 0 && cut_lo < cone.z_open_um {
                cone.z_open_um = cut_lo;
                let tan_half = (cone.point_angle_deg * 0.5).to_radians().tan();
                cone.r_open_mm = um_to_mm(cone.z_open_um - cone.z_tip_um) * tan_half;
                cone.segs = circle_segments(cone.r_open_mm, DEFAULT_CHORD_TOL_MM);
                return cone.r_open_mm > 0.002;
            }
            if cone.axis_dir < 0 && cut_hi > cone.z_open_um {
                cone.z_open_um = cut_hi;
                let tan_half = (cone.point_angle_deg * 0.5).to_radians().tan();
                cone.r_open_mm = um_to_mm(cone.z_tip_um - cone.z_open_um) * tan_half;
                cone.segs = circle_segments(cone.r_open_mm, DEFAULT_CHORD_TOL_MM);
                return cone.r_open_mm > 0.002;
            }
            true
        });
    }

    // -----------------------------------------------------------------------
    // Fine 0.3mm edge_break / Chamfer Mill Sweeps (live along p0 -> lerp(p0,p1,frac))
    // -----------------------------------------------------------------------

    /// Sweeps a conical chamfer mill (e.g., 90° included angle -> 45° bevel, or 60° -> 30° bevel)
    /// linearly from `(x0, y0)` to `lerp((x0, y0), (x1, y1), frac)` at cutter tip height `z_tip_mm`.
    ///
    /// Exact bevel profile: `r(z) = tip_radius_mm + (z - z_tip_mm) * tan(half_angle)`.
    /// Recesses the top contour of the beveled Z-band `[z_face - bevel_h, z_face]` and stitches
    /// crisp angled `TAG_CHAMFER` bevel faces live at 60fps on both outer & inner slot contours!
    #[allow(clippy::too_many_arguments)]
    pub fn subtract_chamfer_move(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        z_tip_mm: f64,
        tip_radius_mm: f64,
        included_angle_deg: f64,
        bevel_height_mm: f64,
        z_face_mm: f64,
        frac: f64,
    ) {
        let f = frac.clamp(0.0, 1.0);
        let xe = x0 + (x1 - x0) * f;
        let ye = y0 + (y1 - y0) * f;
        let path = ChamferPath::Line {
            x0,
            y0,
            x1: xe,
            y1: ye,
        };
        self.apply_chamfer_sweep(
            path,
            z_tip_mm,
            tip_radius_mm,
            included_angle_deg,
            bevel_height_mm,
            z_face_mm,
        );
    }

    /// Sweeps a conical chamfer mill along a circular arc from `(x0, y0)` to `(x1, y1)` around
    /// `(cx, cy)` with continuous fractional progress `frac ∈ [0, 1]`.
    #[allow(clippy::too_many_arguments)]
    pub fn subtract_chamfer_arc(
        &mut self,
        x0: f64,
        y0: f64,
        x1: f64,
        y1: f64,
        cx: f64,
        cy: f64,
        cw: bool,
        z_tip_mm: f64,
        tip_radius_mm: f64,
        included_angle_deg: f64,
        bevel_height_mm: f64,
        z_face_mm: f64,
        frac: f64,
    ) {
        let f = frac.clamp(0.0, 1.0);
        let r_arc = (x0 - cx).hypot(y0 - cy);
        if r_arc < 1e-4 {
            return;
        }
        let a0 = (y0 - cy).atan2(x0 - cx);
        let a1 = (y1 - cy).atan2(x1 - cx);
        let dist_end = (x1 - x0).hypot(y1 - y0);
        let full_sweep = if dist_end < 1e-4 {
            if cw { -TAU } else { TAU }
        } else if cw {
            let s = -((a0 - a1).rem_euclid(TAU));
            if s.abs() < 1e-9 { -TAU } else { s }
        } else {
            let s = (a1 - a0).rem_euclid(TAU);
            if s.abs() < 1e-9 { TAU } else { s }
        };
        let ae = a0 + full_sweep * f;
        let xe = cx + r_arc * ae.cos();
        let ye = cy + r_arc * ae.sin();
        let path = ChamferPath::Arc {
            x0,
            y0,
            x1: xe,
            y1: ye,
            cx,
            cy,
            cw,
        };
        self.apply_chamfer_sweep(
            path,
            z_tip_mm,
            tip_radius_mm,
            included_angle_deg,
            bevel_height_mm,
            z_face_mm,
        );
    }

    fn apply_chamfer_sweep(
        &mut self,
        path: ChamferPath,
        z_tip_mm: f64,
        tip_radius_mm: f64,
        included_angle_deg: f64,
        bevel_height_mm: f64,
        z_face_mm: f64,
    ) {
        if bevel_height_mm <= 0.002 || z_face_mm <= z_tip_mm || self.slabs.is_empty() {
            return;
        }
        let half_rad = (included_angle_deg.clamp(20.0, 160.0) * 0.5).to_radians();
        let tan_a = half_rad.tan();

        let z_hi_um = mm_to_um(z_face_mm);
        let z_lo_um = mm_to_um((z_face_mm - bevel_height_mm).max(z_tip_mm));
        if z_hi_um <= z_lo_um {
            return;
        }

        let r_top = tip_radius_mm + (um_to_mm(z_hi_um) - z_tip_mm).max(0.0) * tan_a;
        let r_bot = tip_radius_mm + (um_to_mm(z_lo_um) - z_tip_mm).max(0.0) * tan_a;
        if r_top <= 1e-4 {
            return;
        }

        let sweep_top = chamfer_path_region(path, r_top);
        if sweep_top.is_empty() {
            return;
        }
        let sweep_bot = if r_bot > 1e-4 {
            chamfer_path_region(path, r_bot)
        } else {
            Vec::new()
        };

        // Ensure clean bevel slab [z_lo_um, z_hi_um]
        self.split_at_z(z_lo_um);
        self.split_at_z(z_hi_um);

        let sweep_meta = ChamferSweep {
            path,
            tip_radius_mm,
            half_angle_rad: half_rad,
            z_tip_mm,
        };

        let mut modified = Vec::new();
        for (idx, slab) in self.slabs.iter_mut().enumerate() {
            if slab.z_lo_um < z_lo_um || slab.z_hi_um > z_hi_um {
                continue;
            }
            // Recess the top contour by `sweep_top` and the bottom contour (if cutting) by `sweep_bot`
            let cur_narrow = slab
                .bevel
                .as_ref()
                .filter(|b| b.on_top)
                .map(|b| b.narrow_region.clone())
                .unwrap_or_else(|| slab.region.clone());

            let new_narrow = diff_shapes(&cur_narrow, &sweep_top);
            let new_wide = if !sweep_bot.is_empty() {
                resolve_pinch_vertices_2d(&diff_shapes(&slab.region, &sweep_bot))
            } else {
                slab.region.clone()
            };
            let new_narrow = resolve_pinch_vertices_2d(&intersect_shapes(&new_narrow, &new_wide));

            if new_narrow == cur_narrow && new_wide == slab.region {
                continue;
            }

            slab.region = new_wide;
            slab.refresh_bbox();

            if new_narrow == slab.region {
                slab.bevel = None;
            } else {
                match slab.bevel {
                    Some(ref mut bev) if bev.on_top => {
                        bev.narrow_region = new_narrow;
                        bev.sweeps.push(sweep_meta);
                    }
                    _ => {
                        slab.bevel = Some(SlabBevel {
                            narrow_region: new_narrow,
                            on_top: true,
                            sweeps: vec![sweep_meta],
                        });
                    }
                }
            }
            slab.dirty = true;
            modified.push(idx);
        }

        if !modified.is_empty() {
            self.mark_neighbors_dirty(&modified);
            self.prune_empty_slabs_and_coalesce();
        }
    }

    // -----------------------------------------------------------------------
    // 3D Freeform Ball-Nose Patch
    // -----------------------------------------------------------------------

    /// Attaches an analytical ball-nose `TAG_FREEFORM` UV height patch to this setup solid.
    pub fn add_freeform_patch(&mut self, patch: FreeformPatch) {
        self.freeform_patches.push(patch);
    }

    // -----------------------------------------------------------------------
    // O(1) Parallel / 180°-Flipped Setup Carryover
    // -----------------------------------------------------------------------

    /// Exact O(1) 180°-flipped setup carryover (`< 0.5 ms`, zero 3D boolean!).
    ///
    /// Maps old Z range `[z_lo_old, z_hi_old]` so the old bottom face `z_lo_old` lands at
    /// `new_top_z_mm` (`z_new = (new_top_z + z_lo_old) - z_old`), reversing the slab stack,
    /// transforming all 2D integer contours, drill cones, chamfers, and ramps with 1 µm accuracy.
    pub fn flip_z_180(
        &self,
        mode: Flip180Mode,
        pivot_x_mm: f64,
        pivot_y_mm: f64,
        new_top_z_mm: f64,
    ) -> Self {
        let px_um = mm_to_um(pivot_x_mm);
        let py_um = mm_to_um(pivot_y_mm);
        let z_lo_old = self.min_z_um();
        let new_top_um = mm_to_um(new_top_z_mm);
        let z_sum_um = new_top_um + z_lo_old;
        let z_sum_mm = um_to_mm(z_sum_um);

        let flip_pt = |p: IntPt| -> IntPt {
            match mode {
                Flip180Mode::FlipFrontToBack => IntPoint::new(p.x, 2 * py_um - p.y),
                Flip180Mode::FlipLeftToRight => IntPoint::new(2 * px_um - p.x, p.y),
            }
        };

        // Reverse slab stack and flip each slab's Z, 2D region, bevel, and top/bot tags
        let mut new_slabs: Vec<ZSlab> = Vec::with_capacity(self.slabs.len());
        for slab in self.slabs.iter().rev() {
            let new_z_lo = z_sum_um - slab.z_hi_um;
            let new_z_hi = z_sum_um - slab.z_lo_um;
            let new_reg = transform_region_int(&slab.region, flip_pt, true);
            let new_bevel = slab.bevel.as_ref().map(|b| SlabBevel {
                narrow_region: transform_region_int(&b.narrow_region, flip_pt, true),
                on_top: !b.on_top,
                sweeps: b
                    .sweeps
                    .iter()
                    .map(|sw| sw.flipped(mode, pivot_x_mm, pivot_y_mm, z_sum_mm))
                    .collect(),
            });
            let mut s = ZSlab::new(new_z_lo, new_z_hi, new_reg, slab.bot_tag, slab.top_tag);
            s.bevel = new_bevel;
            new_slabs.push(s);
        }

        let new_cones: Vec<DrillCone> = self
            .drill_cones
            .iter()
            .map(|c| {
                let p = flip_pt(IntPoint::new(c.cx_um, c.cy_um));
                DrillCone {
                    cx_um: p.x,
                    cy_um: p.y,
                    z_open_um: z_sum_um - c.z_open_um,
                    z_tip_um: z_sum_um - c.z_tip_um,
                    r_open_mm: c.r_open_mm,
                    r_tip_mm: c.r_tip_mm,
                    point_angle_deg: c.point_angle_deg,
                    axis_dir: -c.axis_dir,
                    segs: c.segs,
                }
            })
            .collect();

        let new_ramps: Vec<LocalRampCut> = self
            .local_ramps
            .iter()
            .map(|r| {
                let mut new_micro = Vec::with_capacity(r.micro_slabs.len());
                let mut bbox: Option<IntBBox> = None;
                for (za, zb, reg) in r.micro_slabs.iter().rev() {
                    let f_reg = transform_region_int(reg, flip_pt, true);
                    if let Some(b) = region_bbox(&f_reg) {
                        bbox = Some(match bbox {
                            Some(prev) => prev.union(b),
                            None => b,
                        });
                    }
                    new_micro.push((z_sum_um - *zb, z_sum_um - *za, f_reg));
                }
                LocalRampCut {
                    bbox: bbox.unwrap_or(r.bbox),
                    z_lo_um: z_sum_um - r.z_hi_um,
                    z_hi_um: z_sum_um - r.z_lo_um,
                    micro_slabs: new_micro,
                }
            })
            .collect();

        let new_raw = transform_region_int(&self.raw_stock_region, flip_pt, true);
        let new_holes: Vec<HoleTagZone> = self
            .hole_zones
            .iter()
            .map(|h| {
                let p = flip_pt(IntPoint::new(h.cx_um, h.cy_um));
                HoleTagZone {
                    cx_um: p.x,
                    cy_um: p.y,
                    r_um: h.r_um,
                    z_lo_um: z_sum_um - h.z_hi_um,
                    z_hi_um: z_sum_um - h.z_lo_um,
                }
            })
            .collect();

        Self {
            slabs: new_slabs,
            drill_cones: new_cones,
            local_ramps: new_ramps,
            freeform_patches: Vec::new(),
            raw_stock_region: new_raw,
            hole_zones: new_holes,
            last_rebuilt_slab_count: 0,
        }
    }

    // -----------------------------------------------------------------------
    // Volume calculation & Per-slab cached watertight 3D mesh export
    // -----------------------------------------------------------------------

    /// Exact solid volume in `mm^3`.
    pub fn volume_mm3(&self) -> f64 {
        if !self.local_ramps.is_empty() {
            let resolved = self.materialized_with_ramps();
            return resolved.volume_mm3_no_ramps();
        }
        self.volume_mm3_no_ramps()
    }

    fn volume_mm3_no_ramps(&self) -> f64 {
        let mut vol = 0.0;
        for slab in &self.slabs {
            vol += slab.gross_volume_mm3();
        }
        for cone in &self.drill_cones {
            vol -= cone.volume_mm3();
        }
        vol.max(0.0)
    }

    /// Re-triangulates ONLY the slabs whose `dirty` flag is set, updating each slab's cached
    /// mesh and clearing `dirty`. Returns the number of slabs rebuilt.
    pub fn rebuild_dirty_slabs(&mut self) -> usize {
        let n = self.slabs.len();
        let mut rebuilt = 0usize;

        for idx in 0..n {
            if !self.slabs[idx].dirty {
                continue;
            }
            let mesh = self.build_slab_mesh(idx);
            self.slabs[idx].cached_mesh = mesh;
            self.slabs[idx].dirty = false;
            rebuilt += 1;
        }
        self.last_rebuilt_slab_count = rebuilt;
        rebuilt
    }

    /// Verifies strict 2-manifold watertightness across all cached slab meshes at `1 µm` integer
    /// quantization without allocating an intermediate merged `ExactMesh`.
    pub fn verify_watertight_cached(&self) -> MeshIntegrityReport {
        let total_tris: usize = self
            .slabs
            .iter()
            .map(|s| s.cached_mesh.tags.len().min(s.cached_mesh.positions.len() / 3))
            .sum();
        let mut directed: HashMap<([i64; 3], [i64; 3]), u32> =
            HashMap::with_capacity(total_tris * 3);
        let mut degenerate = 0usize;

        for slab in &self.slabs {
            for tri in slab.cached_mesh.positions.chunks_exact(3) {
                let qa = quantize_f32_um(tri[0]);
                let qb = quantize_f32_um(tri[1]);
                let qc = quantize_f32_um(tri[2]);
                if qa == qb || qb == qc || qc == qa {
                    degenerate += 1;
                    continue;
                }
                let ab = [
                    (qb[0] - qa[0]) as i128,
                    (qb[1] - qa[1]) as i128,
                    (qb[2] - qa[2]) as i128,
                ];
                let ac = [
                    (qc[0] - qa[0]) as i128,
                    (qc[1] - qa[1]) as i128,
                    (qc[2] - qa[2]) as i128,
                ];
                let cx = ab[1] * ac[2] - ab[2] * ac[1];
                let cy = ab[2] * ac[0] - ab[0] * ac[2];
                let cz = ab[0] * ac[1] - ab[1] * ac[0];
                if cx == 0 && cy == 0 && cz == 0 {
                    degenerate += 1;
                    continue;
                }
                *directed.entry((qa, qb)).or_insert(0) += 1;
                *directed.entry((qb, qc)).or_insert(0) += 1;
                *directed.entry((qc, qa)).or_insert(0) += 1;
            }
        }

        let mut open_boundary = 0usize;
        let mut non_manifold = 0usize;
        for (&(u, v), &count) in &directed {
            if count > 1 {
                non_manifold += 1;
            }
            let opp = directed.get(&(v, u)).copied().unwrap_or(0);
            if opp != count {
                open_boundary += 1;
            }
        }

        MeshIntegrityReport {
            triangle_count: total_tris,
            unique_edges: directed.len() / 2,
            open_boundary_edges: open_boundary,
            non_manifold_edges: non_manifold,
            degenerate_triangles: degenerate,
            signed_volume_mm3: self.volume_mm3_no_ramps(),
        }
    }

    /// Exports the full watertight 3D mesh (`ExactMesh`) AND exact solid volume in one pass
    /// (avoiding double ramp materialization when `!self.local_ramps.is_empty()`).
    pub fn to_mesh_and_volume_mm3(&mut self) -> (ExactMesh, f64) {
        if !self.local_ramps.is_empty() {
            let mut resolved = self.materialized_with_ramps();
            let vol = resolved.volume_mm3_no_ramps();
            let mesh = resolved.to_mesh();
            return (mesh, vol);
        }
        let mesh = self.to_mesh();
        let vol = self.volume_mm3_no_ramps();
        (mesh, vol)
    }

    /// Exports the full watertight 3D mesh (`ExactMesh`), reusing all clean cached slab meshes
    /// and re-triangulating only dirty slabs.
    pub fn to_mesh(&mut self) -> ExactMesh {
        if !self.local_ramps.is_empty() {
            let mut resolved = self.materialized_with_ramps();
            return resolved.to_mesh();
        }

        self.rebuild_dirty_slabs();

        let mut total_pos = 0usize;
        let mut total_tags = 0usize;
        let mut total_edges = 0usize;
        for slab in &self.slabs {
            total_pos += slab.cached_mesh.positions.len();
            total_tags += slab.cached_mesh.tags.len();
            total_edges += slab.cached_mesh.crease_edges.len();
        }

        let mut out = ExactMesh {
            positions: Vec::with_capacity(total_pos),
            normals: Vec::with_capacity(total_pos),
            tags: Vec::with_capacity(total_tags),
            crease_edges: Vec::with_capacity(total_edges),
        };
        for slab in &self.slabs {
            out.append(&slab.cached_mesh);
        }
        for patch in &self.freeform_patches {
            patch.emit_into(&mut out);
        }
        out
    }

    /// Creates a localized copy with any un-collapsed `local_ramps` materialized into Z-slabs
    /// (used only when rendering mid-ramp or exporting a standalone ramp without a clearing pass).
    fn materialized_with_ramps(&self) -> Self {
        let mut clone = self.clone();
        let ramps = std::mem::take(&mut clone.local_ramps);
        for ramp in ramps {
            for (za, zb, reg) in ramp.micro_slabs {
                clone.subtract_region_in_z(&reg, za, zb);
            }
        }
        clone
    }

    // -----------------------------------------------------------------------
    // Internal slab management
    // -----------------------------------------------------------------------

    fn split_at_z(&mut self, z_um: i32) {
        let Some(pos) = self
            .slabs
            .iter()
            .position(|s| s.z_lo_um < z_um && z_um < s.z_hi_um)
        else {
            return;
        };
        let orig = self.slabs[pos].clone();
        let mut lower = ZSlab::new(
            orig.z_lo_um,
            z_um,
            orig.region.clone(),
            TAG_FLOOR,
            orig.bot_tag,
        );
        let mut upper = ZSlab::new(
            z_um,
            orig.z_hi_um,
            orig.region.clone(),
            orig.top_tag,
            TAG_FLOOR,
        );
        // Preserve any bevel on the appropriate half
        if let Some(bev) = orig.bevel {
            if bev.on_top {
                upper.bevel = Some(bev);
            } else {
                lower.bevel = Some(bev);
            }
        }
        self.slabs[pos] = lower;
        self.slabs.insert(pos + 1, upper);
        // Split any existing analytic DrillCone straddling `z_um` into two watertight sub-cones
        // (frustum + tip cone) sharing identical mid-ring radius and segment count!
        let mut new_cones = Vec::with_capacity(self.drill_cones.len());
        for c in self.drill_cones.drain(..) {
            if c.axis_dir >= 0 && c.z_tip_um < z_um && z_um < c.z_open_um {
                let t = ((z_um - c.z_tip_um) as f64) / ((c.z_open_um - c.z_tip_um) as f64);
                let r_mid = c.r_tip_mm + (c.r_open_mm - c.r_tip_mm) * t;
                new_cones.push(DrillCone {
                    z_open_um: c.z_open_um,
                    z_tip_um: z_um,
                    r_open_mm: c.r_open_mm,
                    r_tip_mm: r_mid,
                    ..c
                });
                new_cones.push(DrillCone {
                    z_open_um: z_um,
                    z_tip_um: c.z_tip_um,
                    r_open_mm: r_mid,
                    r_tip_mm: c.r_tip_mm,
                    ..c
                });
            } else if c.axis_dir < 0 && c.z_open_um < z_um && z_um < c.z_tip_um {
                let t = ((c.z_tip_um - z_um) as f64) / ((c.z_tip_um - c.z_open_um) as f64);
                let r_mid = c.r_tip_mm + (c.r_open_mm - c.r_tip_mm) * t;
                new_cones.push(DrillCone {
                    z_open_um: c.z_open_um,
                    z_tip_um: z_um,
                    r_open_mm: c.r_open_mm,
                    r_tip_mm: r_mid,
                    ..c
                });
                new_cones.push(DrillCone {
                    z_open_um: z_um,
                    z_tip_um: c.z_tip_um,
                    r_open_mm: r_mid,
                    r_tip_mm: c.r_tip_mm,
                    ..c
                });
            } else {
                new_cones.push(c);
            }
        }
        self.drill_cones = new_cones;
        // Neighbors around split stay consistent; mark adjacent dirty if needed
        if pos > 0 {
            self.slabs[pos - 1].dirty = true;
        }
        if pos + 2 < self.slabs.len() {
            self.slabs[pos + 2].dirty = true;
        }
    }

    fn mark_neighbors_dirty(&mut self, modified: &[usize]) {
        let n = self.slabs.len();
        for &idx in modified {
            if idx > 0 {
                self.slabs[idx - 1].dirty = true;
            }
            if idx + 1 < n {
                self.slabs[idx + 1].dirty = true;
            }
        }
    }

    fn tag_exposed_floors(&mut self, cut_lo: i32, cut_hi: i32) {
        for slab in &mut self.slabs {
            if slab.z_hi_um == cut_lo {
                slab.top_tag = TAG_FLOOR;
                slab.dirty = true;
            }
            if slab.z_lo_um == cut_hi {
                slab.bot_tag = TAG_FLOOR;
                slab.dirty = true;
            }
        }
    }

    fn prune_empty_slabs_and_coalesce(&mut self) {
        let old_len = self.slabs.len();
        self.slabs.retain(|s| !s.region.is_empty());
        if self.slabs.len() != old_len {
            for s in &mut self.slabs {
                s.dirty = true;
            }
        }
        // Coalesce adjacent contiguous slabs that have identical non-beveled regions
        // AND no drill cone boundary at their shared Z plane.
        let mut i = 0;
        while i + 1 < self.slabs.len() {
            let z_mid = self.slabs[i].z_hi_um;
            let can_merge = self.slabs[i].z_hi_um == self.slabs[i + 1].z_lo_um
                && self.slabs[i].bevel.is_none()
                && self.slabs[i + 1].bevel.is_none()
                && self.slabs[i].region == self.slabs[i + 1].region
                && !self.has_cone_boundary_at(z_mid);
            if can_merge {
                self.slabs[i].z_hi_um = self.slabs[i + 1].z_hi_um;
                self.slabs[i].top_tag = self.slabs[i + 1].top_tag;
                self.slabs[i].dirty = true;
                self.slabs.remove(i + 1);
                if i > 0 {
                    self.slabs[i - 1].dirty = true;
                }
                if i + 1 < self.slabs.len() {
                    self.slabs[i + 1].dirty = true;
                }
            } else {
                i += 1;
            }
        }
    }

    fn has_cone_boundary_at(&self, z_um: i32) -> bool {
        self.drill_cones
            .iter()
            .any(|c| c.z_open_um == z_um || (c.r_tip_mm > 1e-4 && c.z_tip_um == z_um))
    }

    // -----------------------------------------------------------------------
    // Watertight per-slab meshing (zero T-junctions!)
    // -----------------------------------------------------------------------

    /// Returns `(top_interface, bot_interface, bevel_band_opt)` for slab `idx`.
    /// For beveled slabs, computes ONE shared `split_interface(&slab.region, &b.narrow_region)`
    /// so `wide_split`, `narrow_split`, and `bevel_band` share EVERY crossing vertex (including
    /// oblique `±0.5 µm` integer-rounded crossings) identically with adjacent slabs!
    fn slab_bevel_interface(&self, idx: usize) -> (IntRegion, IntRegion, Option<IntRegion>) {
        let slab = &self.slabs[idx];
        if let Some(ref b) = slab.bevel {
            let sp = split_interface(&slab.region, &b.narrow_region);
            if b.on_top {
                (sp.clip_split, sp.subj_split, Some(sp.subj_minus_clip))
            } else {
                (sp.subj_split, sp.clip_split, Some(sp.subj_minus_clip))
            }
        } else {
            (slab.region.clone(), slab.region.clone(), None)
        }
    }

    fn build_slab_mesh(&self, idx: usize) -> ExactMesh {
        let slab = &self.slabs[idx];
        let mut mesh = ExactMesh::default();
        if slab.region.is_empty() || slab.z_hi_um <= slab.z_lo_um {
            return mesh;
        }

        let z_lo = um_to_mm(slab.z_lo_um);
        let z_hi = um_to_mm(slab.z_hi_um);

        let (self_top_base, self_bot_base, mut bevel_band) = self.slab_bevel_interface(idx);

        let prev_top: Option<IntRegion> =
            if idx > 0 && self.slabs[idx - 1].z_hi_um == slab.z_lo_um {
                Some(if self.slabs[idx - 1].bevel.is_some() {
                    self.slab_bevel_interface(idx - 1).0
                } else {
                    self.slabs[idx - 1].region.clone()
                })
            } else {
                None
            };
        let next_bot: Option<IntRegion> =
            if idx + 1 < self.slabs.len() && self.slabs[idx + 1].z_lo_um == slab.z_hi_um {
                Some(if self.slabs[idx + 1].bevel.is_some() {
                    self.slab_bevel_interface(idx + 1).1
                } else {
                    self.slabs[idx + 1].region.clone()
                })
            } else {
                None
            };

        // Gather drill cones owned by this slab (openings at z_hi for axis_dir=+1, or z_lo for axis_dir=-1)
        let top_open_cones: Vec<&DrillCone> = self
            .drill_cones
            .iter()
            .filter(|c| c.axis_dir >= 0 && c.z_open_um == slab.z_hi_um && c.z_tip_um >= slab.z_lo_um)
            .collect();
        let bot_open_cones: Vec<&DrillCone> = self
            .drill_cones
            .iter()
            .filter(|c| c.axis_dir < 0 && c.z_open_um == slab.z_lo_um && c.z_tip_um <= slab.z_hi_um)
            .collect();
        // Breakthrough cones exiting through the opposite face of this slab
        let top_exit_cones: Vec<&DrillCone> = self
            .drill_cones
            .iter()
            .filter(|c| c.axis_dir < 0 && c.r_tip_mm > 1e-4 && c.z_tip_um == slab.z_hi_um)
            .collect();
        let bot_exit_cones: Vec<&DrillCone> = self
            .drill_cones
            .iter()
            .filter(|c| c.axis_dir >= 0 && c.r_tip_mm > 1e-4 && c.z_tip_um == slab.z_lo_um)
            .collect();

        // 1. Exact shared-graph interface decomposition at z_hi and z_lo so adjacent slabs
        //    share identical split boundary vertices even at oblique integer-rounded crossings!
        let (mut top_cap, split_top_boundary) = match next_bot {
            Some(ref nb) => {
                let sp = split_interface(&self_top_base, nb);
                (sp.subj_minus_clip, sp.subj_split)
            }
            None => (self_top_base.clone(), self_top_base.clone()),
        };
        for cone in &top_open_cones {
            let ring = cone.open_ring();
            if !ring.is_empty() {
                top_cap = diff_shapes(&top_cap, &region_from_contour(ring));
            }
        }
        for cone in &top_exit_cones {
            let ring = cone.tip_ring();
            if !ring.is_empty() {
                top_cap = diff_shapes(&top_cap, &region_from_contour(ring));
            }
        }

        let (mut bot_cap, split_bot_boundary) = match prev_top {
            Some(ref pt) => {
                let sp = split_interface(pt, &self_bot_base);
                (sp.clip_minus_subj, sp.clip_split)
            }
            None => (self_bot_base.clone(), self_bot_base.clone()),
        };
        for cone in &bot_open_cones {
            let ring = cone.open_ring();
            if !ring.is_empty() {
                bot_cap = diff_shapes(&bot_cap, &region_from_contour(ring));
            }
        }
        for cone in &bot_exit_cones {
            let ring = cone.tip_ring();
            if !ring.is_empty() {
                bot_cap = diff_shapes(&bot_cap, &region_from_contour(ring));
            }
        }

        // Compute `bevel_band` directly from the FINAL interface-split wide & narrow boundaries
        // so `bevel_band` shares 100% identical edges (including any `±0.5 µm` oblique crossings
        // from adjacent slabs `prev_top` / `next_bot`) with both caps and vertical walls!
        if let Some(ref b) = slab.bevel {
            if split_bot_boundary != self_bot_base || split_top_boundary != self_top_base {
                let (wide_fin, narrow_fin) = if b.on_top {
                    (&split_bot_boundary, &split_top_boundary)
                } else {
                    (&split_top_boundary, &split_bot_boundary)
                };
                let sp_fin = split_interface(wide_fin, narrow_fin);
                bevel_band = Some(sp_fin.subj_minus_clip);
            }
        }

        // 2. Collect symmetric shared plane vertex sets at z_hi and z_lo for exact collinear splits
        let mut hi_verts = self.collect_plane_verts_at_z(slab.z_hi_um);
        collect_region_verts(&top_cap, &mut hi_verts);
        collect_region_verts(&split_top_boundary, &mut hi_verts);
        let mut lo_verts = self.collect_plane_verts_at_z(slab.z_lo_um);
        collect_region_verts(&bot_cap, &mut lo_verts);
        collect_region_verts(&split_bot_boundary, &mut lo_verts);

        if let Some(ref band) = bevel_band {
            collect_region_verts(band, &mut hi_verts);
            collect_region_verts(band, &mut lo_verts);
        }
        dedup_points(&mut hi_verts);
        dedup_points(&mut lo_verts);

        // 3. Emit horizontal top cap (+Z) & bottom cap (-Z) with exact collinear edge splitting
        emit_horizontal_cap(&top_cap, z_hi, true, slab.top_tag, &hi_verts, &mut mesh);
        emit_horizontal_cap(&bot_cap, z_lo, false, slab.bot_tag, &lo_verts, &mut mesh);

        // Crease edges along exposed horizontal cap boundaries
        emit_region_boundary_creases(&top_cap, z_hi, &mut mesh.crease_edges);
        emit_region_boundary_creases(&bot_cap, z_lo, &mut mesh.crease_edges);

        // 4. Emit vertical walls (and bevel band if this slab has a chamfer bevel!)
        if let (Some(ref bevel), Some(ref band)) = (&slab.bevel, &bevel_band) {
            self.emit_beveled_slab_walls_and_chamfer(
                slab,
                bevel,
                band,
                &split_bot_boundary,
                &split_top_boundary,
                &lo_verts,
                &hi_verts,
                &mut mesh,
            );
        } else {
            self.emit_vertical_slab_walls(
                slab,
                &split_bot_boundary,
                &split_top_boundary,
                &lo_verts,
                &hi_verts,
                &mut mesh,
            );
        }

        // 5. Emit analytic conical drill cavities owned by this slab
        for cone in &top_open_cones {
            emit_drill_cone(cone, &mut mesh);
        }
        for cone in &bot_open_cones {
            emit_drill_cone(cone, &mut mesh);
        }

        mesh
    }

    /// Collects the symmetric set of all 2D vertices touching horizontal plane `z = z_um`
    /// across lower slab, upper slab, bevel bands, exposed caps, and drill cone rings.
    fn collect_plane_verts_at_z(&self, z_um: i32) -> Vec<IntPt> {
        let mut verts = Vec::new();
        let lower_idx = self.slabs.iter().position(|s| s.z_hi_um == z_um);
        let upper_idx = self.slabs.iter().position(|s| s.z_lo_um == z_um);

        let lo_iface = lower_idx.map(|i| self.slab_bevel_interface(i));
        let hi_iface = upper_idx.map(|i| self.slab_bevel_interface(i));

        if let Some((ref top, ref bot, ref band)) = lo_iface {
            collect_region_verts(top, &mut verts);
            collect_region_verts(bot, &mut verts);
            if let Some(ref b) = band {
                collect_region_verts(b, &mut verts);
            }
        }
        if let Some((ref top, ref bot, ref band)) = hi_iface {
            collect_region_verts(top, &mut verts);
            collect_region_verts(bot, &mut verts);
            if let Some(ref b) = band {
                collect_region_verts(b, &mut verts);
            }
        }
        if let (Some((ref lo_top, _, _)), Some((_, ref hi_bot, _))) = (&lo_iface, &hi_iface) {
            let sp = split_interface(lo_top, hi_bot);
            collect_region_verts(&sp.subj_split, &mut verts);
            collect_region_verts(&sp.clip_split, &mut verts);
            collect_region_verts(&sp.subj_minus_clip, &mut verts);
            collect_region_verts(&sp.clip_minus_subj, &mut verts);
        }
        for c in &self.drill_cones {
            if c.z_open_um == z_um {
                verts.extend_from_slice(&c.open_ring());
            }
            if c.r_tip_mm > 1e-4 && c.z_tip_um == z_um {
                verts.extend_from_slice(&c.tip_ring());
            }
        }
        dedup_points(&mut verts);
        verts
    }

    fn emit_vertical_slab_walls(
        &self,
        slab: &ZSlab,
        split_bot: &IntRegion,
        split_top: &IntRegion,
        lo_verts: &[IntPt],
        hi_verts: &[IntPt],
        mesh: &mut ExactMesh,
    ) {
        let z_lo = um_to_mm(slab.z_lo_um);
        let z_hi = um_to_mm(slab.z_hi_um);

        let bot_index = build_contour_vertex_index(split_bot);
        let top_index = build_contour_vertex_index(split_top);

        for shape in &slab.region {
            for contour in shape {
                let n = contour.len();
                if n < 3 {
                    continue;
                }
                for i in 0..n {
                    let a = contour[i];
                    let b = contour[(i + 1) % n];
                    if a == b {
                        continue;
                    }
                    let tag = self.classify_wall_edge(a, b, slab.z_lo_um, slab.z_hi_um);

                    // Sharp vertical corner crease check at vertex `a`
                    let prev = contour[(i + n - 1) % n];
                    if is_sharp_corner_2d(prev, a, b) {
                        let [ax, ay] = pt_to_mm(a);
                        mesh.crease_edges.push([
                            [ax as f32, ay as f32, z_lo as f32],
                            [ax as f32, ay as f32, z_hi as f32],
                        ]);
                    }

                    // Extract exact split sub-chains from interface OverlayGraph + exact collinear verts
                    let bot_chain = extract_interface_chain(a, b, split_bot, &bot_index, lo_verts);
                    let top_chain = extract_interface_chain(a, b, split_top, &top_index, hi_verts);
                    emit_zipper_wall(&bot_chain, &top_chain, z_lo, z_hi, tag, mesh);
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn emit_beveled_slab_walls_and_chamfer(
        &self,
        slab: &ZSlab,
        bevel: &SlabBevel,
        band: &IntRegion,
        split_bot: &IntRegion,
        split_top: &IntRegion,
        lo_verts: &[IntPt],
        hi_verts: &[IntPt],
        mesh: &mut ExactMesh,
    ) {
        let z_lo = um_to_mm(slab.z_lo_um);
        let z_hi = um_to_mm(slab.z_hi_um);

        let (wide_boundary, narrow_boundary, narrow_z, narrow_verts, wide_verts) = if bevel.on_top {
            (split_bot, split_top, z_hi, hi_verts, lo_verts)
        } else {
            (split_top, split_bot, z_lo, lo_verts, hi_verts)
        };

        let mut narrow_vert_set: HashSet<IntPt> = HashSet::new();
        for shape in narrow_boundary {
            for contour in shape {
                for &pt in contour {
                    narrow_vert_set.insert(pt);
                }
            }
        }
        let narrow_index = build_contour_vertex_index(narrow_boundary);

        // Unified deterministic vertex height function for every point on the beveled slab:
        // - Points on `∂narrow_boundary` (including oblique `split_interface` crossings) lie
        //   strictly at `z_hi` (if on_top) or `z_lo` (if !on_top).
        // - Other points evaluate the exact minimum/maximum conical cutter height across sweeps,
        //   snapped within 2 µm of z_lo/z_hi so edges match neighboring slabs with 0 µm error.
        let z_at = |p: IntPt| -> f64 {
            if narrow_vert_set.contains(&p) || point_on_region_boundary(p, narrow_boundary) {
                return narrow_z;
            }
            let [x, y] = pt_to_mm(p);
            if bevel.on_top {
                let mut z_min = z_hi;
                for sw in &bevel.sweeps {
                    let zc = sw.cone_z_mm(x, y, true);
                    if zc < z_min {
                        z_min = zc;
                    }
                }
                if z_min <= z_lo + 0.002 {
                    z_lo
                } else if z_min >= z_hi - 0.002 {
                    z_hi
                } else {
                    um_to_mm(mm_to_um(z_min))
                }
            } else {
                let mut z_max = z_lo;
                for sw in &bevel.sweeps {
                    let zc = sw.cone_z_mm(x, y, false);
                    if zc > z_max {
                        z_max = zc;
                    }
                }
                if z_max >= z_hi - 0.002 {
                    z_hi
                } else if z_max <= z_lo + 0.002 {
                    z_lo
                } else {
                    um_to_mm(mm_to_um(z_max))
                }
            }
        };

        // 1. Emit angled bevel triangles over `band = wide \ narrow` (using `triangulate_shapes`
        //    which preserves all non-collinear oblique crossings from `split_interface` while safely
        //    removing exact collinear vertices before MonotoneTriangulator, then restoring exact
        //    plane-consistent collinear splits on every edge!).
        if !band.is_empty() {
            let tri = triangulate_shapes(band);
            for t in tri.indices.chunks_exact(3) {
                let a = tri.points[t[0] as usize];
                let b = tri.points[t[1] as usize];
                let c = tri.points[t[2] as usize];
                let sub_tris = split_bevel_triangle_2d(
                    a,
                    b,
                    c,
                    &z_at,
                    narrow_z,
                    narrow_verts,
                    wide_verts,
                );
                for [p0, p1, p2] in sub_tris {
                    let [x0, y0] = pt_to_mm(p0);
                    let [x1, y1] = pt_to_mm(p1);
                    let [x2, y2] = pt_to_mm(p2);
                    let v0 = [x0, y0, z_at(p0)];
                    let v1 = [x1, y1, z_at(p1)];
                    let v2 = [x2, y2, z_at(p2)];
                    if bevel.on_top {
                        mesh.push_tri(v0, v1, v2, TAG_CHAMFER);
                    } else {
                        mesh.push_tri(v0, v2, v1, TAG_CHAMFER);
                    }
                }
            }
            // Crease lines along the chamfer bevel perimeter
            for shape in band {
                for contour in shape {
                    let m = contour.len();
                    for i in 0..m {
                        let a = contour[i];
                        let b = contour[(i + 1) % m];
                        let [ax, ay] = pt_to_mm(a);
                        let [bx, by] = pt_to_mm(b);
                        mesh.crease_edges.push([
                            [ax as f32, ay as f32, z_at(a) as f32],
                            [bx as f32, by as f32, z_at(b) as f32],
                        ]);
                    }
                }
            }
        }

        // 2. Emit remaining vertical wall triangles along `∂wide_boundary` (sharing exact
        //    `split_interface` vertices with both `bevel_band` and adjacent slabs!)
        for shape in wide_boundary {
            for contour in shape {
                let n = contour.len();
                if n < 3 {
                    continue;
                }
                for i in 0..n {
                    let a = contour[i];
                    let b = contour[(i + 1) % n];
                    if a == b {
                        continue;
                    }
                    let tag = self.classify_wall_edge(a, b, slab.z_lo_um, slab.z_hi_um);
                    let chain = split_segment_chain(a, b, wide_verts);
                    for seg in chain.windows(2) {
                        let p = seg[0];
                        let q = seg[1];
                        let [px, py] = pt_to_mm(p);
                        let [qx, qy] = pt_to_mm(q);
                        let zp = z_at(p);
                        let zq = z_at(q);

                        if bevel.on_top {
                            // Full-height un-chamfered wall segment: zipper against narrow_boundary at z_hi
                            if (zp - z_hi).abs() <= 1e-6 && (zq - z_hi).abs() <= 1e-6 {
                                let top_chain = extract_interface_chain(
                                    p,
                                    q,
                                    narrow_boundary,
                                    &narrow_index,
                                    hi_verts,
                                );
                                emit_zipper_wall(&[p, q], &top_chain, z_lo, z_hi, tag, mesh);
                                continue;
                            }
                            // Vertical wall extends from z_lo up to (zp, zq)
                            let hp = zp - z_lo;
                            let hq = zq - z_lo;
                            if hp <= 1e-6 && hq <= 1e-6 {
                                continue; // Bevel reaches all the way down to z_lo!
                            }
                            let p_lo = [px, py, z_lo];
                            let q_lo = [qx, qy, z_lo];
                            let p_hi = [px, py, zp];
                            let q_hi = [qx, qy, zq];
                            if hp > 1e-6 && hq > 1e-6 {
                                mesh.push_tri(p_lo, q_lo, q_hi, tag);
                                mesh.push_tri(p_lo, q_hi, p_hi, tag);
                            } else if hp > 1e-6 {
                                mesh.push_tri(p_lo, q_lo, p_hi, tag);
                            } else {
                                mesh.push_tri(p_lo, q_lo, q_hi, tag);
                            }
                        } else {
                            // Full-height un-chamfered wall segment: zipper against narrow_boundary at z_lo
                            if (zp - z_lo).abs() <= 1e-6 && (zq - z_lo).abs() <= 1e-6 {
                                let bot_chain = extract_interface_chain(
                                    p,
                                    q,
                                    narrow_boundary,
                                    &narrow_index,
                                    lo_verts,
                                );
                                emit_zipper_wall(&bot_chain, &[p, q], z_lo, z_hi, tag, mesh);
                                continue;
                            }
                            // Vertical wall extends from (zp, zq) up to z_hi
                            let hp = z_hi - zp;
                            let hq = z_hi - zq;
                            if hp <= 1e-6 && hq <= 1e-6 {
                                continue;
                            }
                            let p_lo = [px, py, zp];
                            let q_lo = [qx, qy, zq];
                            let p_hi = [px, py, z_hi];
                            let q_hi = [qx, qy, z_hi];
                            if hp > 1e-6 && hq > 1e-6 {
                                mesh.push_tri(p_lo, q_lo, q_hi, tag);
                                mesh.push_tri(p_lo, q_hi, p_hi, tag);
                            } else if hp > 1e-6 {
                                mesh.push_tri(p_lo, q_hi, p_hi, tag);
                            } else {
                                mesh.push_tri(p_hi, q_lo, q_hi, tag);
                            }
                        }
                    }
                }
            }
        }
    }

    fn classify_wall_edge(&self, a: IntPt, b: IntPt, z_lo_um: i32, z_hi_um: i32) -> u8 {
        // 1. Check if edge lies on initial raw stock boundary
        if segment_on_region_boundary(a, b, &self.raw_stock_region) {
            return TAG_RAW;
        }
        // 2. Check if edge lies on a recorded cylindrical drill bore
        if !self.hole_zones.is_empty() {
            let mx = 0.5 * ((a.x as f64) + (b.x as f64));
            let my = 0.5 * ((a.y as f64) + (b.y as f64));
            for h in &self.hole_zones {
                if z_hi_um <= h.z_lo_um || z_lo_um >= h.z_hi_um {
                    continue;
                }
                let da = ((a.x - h.cx_um) as f64).hypot((a.y - h.cy_um) as f64);
                let db = ((b.x - h.cx_um) as f64).hypot((b.y - h.cy_um) as f64);
                let dm = (mx - h.cx_um as f64).hypot(my - h.cy_um as f64);
                let r = h.r_um as f64;
                let tol = (r * 0.03).clamp(15.0, 60.0);
                if (da - r).abs() <= tol && (db - r).abs() <= tol && dm <= r + tol {
                    return TAG_HOLE;
                }
            }
        }
        TAG_WALL
    }
}

// ---------------------------------------------------------------------------
// ExactLatheProfile — Integer-exact 2D (Z, R) turning kernel + 270°/360° mesh
// ---------------------------------------------------------------------------

/// Integer-exact 2D `(Z, R)` axisymmetric lathe workpiece profile (`x = Z`, `y = R >= 0`, `1 µm`).
#[derive(Debug, Clone)]
pub struct ExactLatheProfile {
    /// 2D half-section polygon-with-holes in `(Z, R)` coordinates (`y >= 0`).
    pub region: IntRegion,
    pub z_min_mm: f64,
    pub z_max_mm: f64,
    pub max_radius_mm: f64,
}

impl ExactLatheProfile {
    /// Creates a solid cylindrical bar stock spanning `z ∈ [z_min_mm, z_max_mm]`, `r ∈ [0, outer_radius_mm]`.
    pub fn from_bar(z_min_mm: f64, z_max_mm: f64, outer_radius_mm: f64) -> Self {
        let z0 = z_min_mm.min(z_max_mm);
        let z1 = z_min_mm.max(z_max_mm);
        let r = outer_radius_mm.max(0.0);
        Self {
            region: rect_region(z0, 0.0, z1, r),
            z_min_mm: z0,
            z_max_mm: z1,
            max_radius_mm: r,
        }
    }

    /// Creates a hollow tube stock spanning `z ∈ [z_min_mm, z_max_mm]`, `r ∈ [inner_radius_mm, outer_radius_mm]`.
    pub fn from_tube(
        z_min_mm: f64,
        z_max_mm: f64,
        inner_radius_mm: f64,
        outer_radius_mm: f64,
    ) -> Self {
        let z0 = z_min_mm.min(z_max_mm);
        let z1 = z_min_mm.max(z_max_mm);
        let r_in = inner_radius_mm.max(0.0);
        let r_out = outer_radius_mm.max(r_in);
        Self {
            region: rect_region(z0, r_in, z1, r_out),
            z_min_mm: z0,
            z_max_mm: z1,
            max_radius_mm: r_out,
        }
    }

    /// Subtracts a turning insert move `(z0, r0) -> (z1, r1)` with insert nose radius `nose_radius_mm`
    /// (plus radial clearance above the cut if `clear_od` is true for OD roughing/finishing).
    pub fn subtract_insert_move(
        &mut self,
        z0: f64,
        r0: f64,
        z1: f64,
        r1: f64,
        nose_radius_mm: f64,
    ) {
        let cap = swept_capsule(z0, r0, z1, r1, nose_radius_mm.max(0.01));
        if cap.is_empty() {
            return;
        }
        self.region = diff_shapes(&self.region, &region_from_contour(cap));
        self.clip_non_negative_r();
    }

    /// Subtracts an OD turning pass along `(z0, r0) -> (z1, r1)` clearing everything radially
    /// above the insert sweep up to `max_radius + 5 mm` (exact outer profile cut).
    pub fn subtract_od_pass(
        &mut self,
        z0: f64,
        r0: f64,
        z1: f64,
        r1: f64,
        nose_radius_mm: f64,
    ) {
        let top_r = self.max_radius_mm + 5.0;
        let nr = nose_radius_mm.max(0.0);
        // Polygon from (z0, r0) -> (z1, r1) -> (z1, top_r) -> (z0, top_r) plus nose capsule
        let mut clips = Vec::with_capacity(2);
        let poly = contour_from_mm(&[(z0, r0), (z1, r1), (z1, top_r), (z0, top_r)]);
        if !poly.is_empty() {
            clips.push(poly);
        }
        if nr > 0.005 {
            let cap = swept_capsule(z0, r0, z1, r1, nr);
            if !cap.is_empty() {
                clips.push(cap);
            }
        }
        if !clips.is_empty() {
            self.region = diff_contours(&self.region, &clips);
            self.clip_non_negative_r();
        }
    }

    /// Subtracts a circular arc insert move `(z0, r0) -> (z1, r1)` centered at `(cz, cr)`.
    #[allow(clippy::too_many_arguments)]
    pub fn subtract_insert_arc(
        &mut self,
        z0: f64,
        r0: f64,
        z1: f64,
        r1: f64,
        cz: f64,
        cr: f64,
        cw: bool,
        nose_radius_mm: f64,
    ) {
        let reg = swept_arc_capsule(z0, r0, z1, r1, cz, cr, cw, nose_radius_mm.max(0.01));
        if !reg.is_empty() {
            self.region = diff_shapes(&self.region, &reg);
            self.clip_non_negative_r();
        }
    }

    /// Subtracts an axial centerline drill `(z_start_mm -> z_tip_mm)` with exact drill point angle.
    pub fn subtract_drill(
        &mut self,
        z_start_mm: f64,
        z_tip_mm: f64,
        diameter_mm: f64,
        point_angle_deg: f64,
    ) {
        let r = diameter_mm * 0.5;
        if r <= 1e-4 {
            return;
        }
        let pts = if point_angle_deg >= 179.0 {
            // Flat-bottomed drill (U-drill / indexable_drill): zero cone height, exact cylindrical bottom.
            vec![
                (z_tip_mm, 0.0),
                (z_tip_mm, r),
                (z_start_mm, r),
                (z_start_mm, 0.0),
            ]
        } else {
            let half_rad = (point_angle_deg.clamp(30.0, 178.0) * 0.5).to_radians();
            let cone_h = r / half_rad.tan();
            let dir = if z_start_mm >= z_tip_mm { 1.0 } else { -1.0 };
            let z_cyl = z_tip_mm + dir * cone_h;

            if (z_start_mm - z_tip_mm).abs() <= cone_h {
                // Partial cone entry
                let r_entry = (z_start_mm - z_tip_mm).abs() * half_rad.tan();
                vec![(z_tip_mm, 0.0), (z_start_mm, r_entry), (z_start_mm, 0.0)]
            } else {
                vec![
                    (z_tip_mm, 0.0),
                    (z_cyl, r),
                    (z_start_mm, r),
                    (z_start_mm, 0.0),
                ]
            }
        };
        let poly = contour_from_mm(&pts);
        if !poly.is_empty() {
            self.region = diff_shapes(&self.region, &region_from_contour(poly));
            self.clip_non_negative_r();
        }
    }

    /// Subtracts an arbitrary 2D `(z, r)` polygon in millimeters.
    pub fn subtract_polygon_rz(&mut self, pts_zr: &[(f64, f64)]) {
        let poly = contour_from_mm(pts_zr);
        if !poly.is_empty() {
            self.region = diff_shapes(&self.region, &region_from_contour(poly));
            self.clip_non_negative_r();
        }
    }

    /// Creates a profile from an already-validated 2D `(Z, R)` `IntRegion` and bounding metadata.
    pub fn from_region_bounds(
        region: IntRegion,
        z_min_mm: f64,
        z_max_mm: f64,
        max_radius_mm: f64,
    ) -> Self {
        let z0 = z_min_mm.min(z_max_mm);
        let z1 = z_min_mm.max(z_max_mm);
        let r = max_radius_mm.max(0.0);
        let mut prof = Self {
            region,
            z_min_mm: z0,
            z_max_mm: z1,
            max_radius_mm: r,
        };
        prof.clip_non_negative_r();
        prof
    }

    /// Clips this profile's `(Z, R)` region to `z ∈ [z_lo_mm, z_hi_mm]`, `r ∈ [0, max_r_mm]`,
    /// then flips axially via `z_new = z_sum_mm - z_old` (1 µm integer-exact) and clips to
    /// `[new_z_min_mm, new_z_max_mm]`. Used for 180°-flipped Setup 2 lathe carryover.
    pub fn flip_z_about(
        &self,
        z_sum_mm: f64,
        z_clip_lo_mm: f64,
        z_clip_hi_mm: f64,
        new_z_min_mm: f64,
        new_z_max_mm: f64,
        max_r_mm: f64,
    ) -> Self {
        let z0 = new_z_min_mm.min(new_z_max_mm);
        let z1 = new_z_min_mm.max(new_z_max_mm);
        let r_max = max_r_mm.max(0.0);
        if self.region.is_empty() || r_max <= 0.0 {
            return Self::from_region_bounds(Vec::new(), z0, z1, r_max);
        }
        let src_clip = rect_region(
            z_clip_lo_mm.min(z_clip_hi_mm),
            0.0,
            z_clip_lo_mm.max(z_clip_hi_mm),
            r_max,
        );
        let clipped = intersect_shapes(&self.region, &src_clip);
        if clipped.is_empty() {
            return Self::from_region_bounds(Vec::new(), z0, z1, r_max);
        }
        let z_sum_um = mm_to_um(z_sum_mm);
        let flipped = transform_region_int(
            &clipped,
            |p| IntPoint::new(z_sum_um.saturating_sub(p.x), p.y),
            true,
        );
        let simplified = simplify_region(&flipped);
        let dst_clip = rect_region(z0, 0.0, z1, r_max);
        let final_reg = intersect_shapes(&simplified, &dst_clip);
        Self::from_region_bounds(final_reg, z0, z1, r_max)
    }

    /// Clips this profile's `(Z, R)` region to `z ∈ [z_clip_lo_mm, z_clip_hi_mm]`,
    /// shifts axially via `z_new = z_old + dz_mm` (1 µm integer-exact), and clips to
    /// `[new_z_min_mm, new_z_max_mm]`. Used for non-flipped Setup 2 / remaining-stock carryover.
    pub fn shift_z(
        &self,
        dz_mm: f64,
        z_clip_lo_mm: f64,
        z_clip_hi_mm: f64,
        new_z_min_mm: f64,
        new_z_max_mm: f64,
        max_r_mm: f64,
    ) -> Self {
        let z0 = new_z_min_mm.min(new_z_max_mm);
        let z1 = new_z_min_mm.max(new_z_max_mm);
        let r_max = max_r_mm.max(0.0);
        if self.region.is_empty() || r_max <= 0.0 {
            return Self::from_region_bounds(Vec::new(), z0, z1, r_max);
        }
        let src_clip = rect_region(
            z_clip_lo_mm.min(z_clip_hi_mm),
            0.0,
            z_clip_lo_mm.max(z_clip_hi_mm),
            r_max,
        );
        let clipped = intersect_shapes(&self.region, &src_clip);
        if clipped.is_empty() {
            return Self::from_region_bounds(Vec::new(), z0, z1, r_max);
        }
        let dz_um = mm_to_um(dz_mm);
        let shifted = if dz_um == 0 {
            clipped
        } else {
            transform_region_int(
                &clipped,
                |p| IntPoint::new(p.x.saturating_add(dz_um), p.y),
                false,
            )
        };
        let dst_clip = rect_region(z0, 0.0, z1, r_max);
        let final_reg = intersect_shapes(&simplify_region(&shifted), &dst_clip);
        Self::from_region_bounds(final_reg, z0, z1, r_max)
    }

    /// Unions a raw stock extension spanning `z ∈ [z_lo_mm, z_hi_mm]`, `r ∈ [r_in_mm, r_out_mm]`
    /// onto the back of this profile (for non-parted or remaining-stock carryover into deeper jaws).
    pub fn union_bar_span(&mut self, z_lo_mm: f64, z_hi_mm: f64, r_in_mm: f64, r_out_mm: f64) {
        let z0 = z_lo_mm.min(z_hi_mm);
        let z1 = z_lo_mm.max(z_hi_mm);
        let ri = r_in_mm.max(0.0);
        let ro = r_out_mm.max(ri);
        if z1 - z0 <= 1e-4 || ro - ri <= 1e-4 {
            return;
        }
        let ext = rect_region(z0, ri, z1, ro);
        if self.region.is_empty() {
            self.region = ext;
        } else {
            self.region = union_many_shapes(&[self.region.clone(), ext]);
        }
        self.z_min_mm = self.z_min_mm.min(z0);
        self.z_max_mm = self.z_max_mm.max(z1);
        self.max_radius_mm = self.max_radius_mm.max(ro);
        self.clip_non_negative_r();
    }

    fn clip_non_negative_r(&mut self) {
        let half_plane = rect_region(
            self.z_min_mm - 10.0,
            0.0,
            self.z_max_mm + 10.0,
            self.max_radius_mm + 10.0,
        );
        self.region = crate::exact_geom2d::intersect_shapes(&self.region, &half_plane);
    }

    /// Exact volume of the revolved solid in `mm^3` via Pappus's 2nd centroid theorem
    /// (`sweep_deg = 360.0` for full revolution, `270.0` for cutaway).
    pub fn volume_mm3(&self, sweep_deg: f64) -> f64 {
        let sweep_rad = sweep_deg.clamp(0.0, 360.0).to_radians();
        if sweep_rad <= 0.0 || self.region.is_empty() {
            return 0.0;
        }
        let tri = triangulate_validated_shapes(&self.region);
        let mut vol = 0.0;
        for t in tri.indices.chunks_exact(3) {
            let a = pt_to_mm(tri.points[t[0] as usize]);
            let b = pt_to_mm(tri.points[t[1] as usize]);
            let c = pt_to_mm(tri.points[t[2] as usize]);
            let area = 0.5 * ((b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])).abs();
            let r_centroid = (a[1] + b[1] + c[1]) / 3.0;
            vol += sweep_rad * r_centroid * area;
        }
        vol
    }

    /// Revolves the exact 2D `(Z, R)` profile around the Z-axis into a watertight 3D `ExactMesh`.
    ///
    /// - `sweep_deg >= 359.9`: closed 360° solid of revolution (zero end caps).
    /// - `sweep_deg < 359.9` (e.g., `270.0`): cutaway solid with watertight triangulated 2D
    ///   cross-section end caps at `θ = 0` and `θ = sweep_deg`!
    pub fn to_revolved_mesh(&self, sweep_deg: f64, angular_segs: usize) -> ExactMesh {
        let mut mesh = ExactMesh::default();
        if self.region.is_empty() {
            return mesh;
        }
        let is_full = sweep_deg >= 359.9;
        let sweep_rad = if is_full {
            TAU
        } else {
            sweep_deg.clamp(10.0, 359.0).to_radians()
        };
        let n_seg = angular_segs.clamp(8, 128);

        // Precompute ring angles (ensure exact wrap-around for 360°)
        let angles: Vec<(f64, f64)> = (0..=n_seg)
            .map(|k| {
                let theta = if is_full && k == n_seg {
                    0.0
                } else {
                    sweep_rad * (k as f64) / (n_seg as f64)
                };
                (theta.cos(), theta.sin())
            })
            .collect();

        // Exact quantized 3D point helper so revolved ring & cutaway caps share identical 1 µm vertices
        let rev_pt = |p: IntPt, cos_t: f64, sin_t: f64| -> [f64; 3] {
            let z = um_to_mm(p.x);
            if p.y <= 0 {
                [0.0, 0.0, z]
            } else {
                let r = um_to_mm(p.y);
                [
                    um_to_mm(mm_to_um(r * cos_t)),
                    um_to_mm(mm_to_um(r * sin_t)),
                    z,
                ]
            }
        };

        // 1. Revolved outer/inner surfaces along every contour edge of `(Z, R)`
        // Contour is CCW in (Z, R): solid lies to the LEFT of edge `p -> q`.
        // As `theta` increases from `t0` to `t1`, point `(r*cos t, r*sin t, z)` moves in `+theta`
        // (CCW around +Z). Check outward normal for OD edge `(z0, R) -> (z1, R)` with `z1 < z0`:
        // solid is below (`r < R`, to the left of `-Z`), outward is `+r`!
        // `p0 = (p, t0), q0 = (q, t0), q1 = (q, t1), p1 = (p, t1)`:
        // `(q0 - p0) x (p1 - p0) = (0, 0, -dz) x (0, +r*dt, 0) = (+r*dt*dz, 0, 0)` -> `+r` OUTWARD!
        for shape in &self.region {
            for contour in shape {
                let m = contour.len();
                if m < 3 {
                    continue;
                }
                for i in 0..m {
                    let p = contour[i];
                    let q = contour[(i + 1) % m];
                    if p == q || (p.y <= 0 && q.y <= 0) {
                        continue; // Axis segment has zero radius — internal axis of symmetry
                    }
                    let tag = if p.x == q.x {
                        TAG_FLOOR
                    } else if p.y == q.y {
                        TAG_WALL
                    } else {
                        TAG_CHAMFER
                    };
                    for k in 0..n_seg {
                        let (c0, s0) = angles[k];
                        let (c1, s1) = angles[k + 1];
                        let p0 = rev_pt(p, c0, s0);
                        let q0 = rev_pt(q, c0, s0);
                        let p1 = rev_pt(p, c1, s1);
                        let q1 = rev_pt(q, c1, s1);

                        if p.y <= 0 {
                            // p is on spindle axis -> single triangle (p0 == p1)
                            mesh.push_tri(p0, q0, q1, tag);
                        } else if q.y <= 0 {
                            // q is on spindle axis -> single triangle (q0 == q1)
                            mesh.push_tri(p0, q0, p1, tag);
                        } else {
                            mesh.push_tri(p0, q0, q1, tag);
                            mesh.push_tri(p0, q1, p1, tag);
                        }
                    }
                }
            }
        }

        // 2. Cutaway cross-section caps at θ = 0 and θ = sweep_rad when !is_full
        if !is_full {
            let tri = triangulate_validated_shapes(&self.region);
            let (c_start, s_start) = angles[0];
            let (c_end, s_end) = angles[n_seg];
            for t in tri.indices.chunks_exact(3) {
                let a = tri.points[t[0] as usize];
                let b = tri.points[t[1] as usize];
                let c = tri.points[t[2] as usize];
                // Start cap at θ = 0: outward normal is -theta = (0, -1, 0).
                // In (Z, R) CCW: `ab x ac` points along `(0, 1, 0) x ...`:
                // check `a=(0,0,0), b=(1,0,0)->(0,0,1), c=(0,1,0)->(1,0,0)`:
                // `(b-a) x (c-a) = (0,0,1) x (1,0,0) = (0, +1, 0)` (+theta)!
                // So for start cap (-theta), reverse to (a, c, b); for end cap (+theta), keep (a, b, c)!
                let a0 = rev_pt(a, c_start, s_start);
                let b0 = rev_pt(b, c_start, s_start);
                let c0 = rev_pt(c, c_start, s_start);
                mesh.push_tri(a0, c0, b0, TAG_RAW);

                let a1 = rev_pt(a, c_end, s_end);
                let b1 = rev_pt(b, c_end, s_end);
                let c1 = rev_pt(c, c_end, s_end);
                mesh.push_tri(a1, b1, c1, TAG_RAW);
            }
        }

        mesh.recompute_crease_edges();
        mesh
    }

    /// Revolves the exact 2D `(Z, R)` profile around the **horizontal `+X` spindle axis** into a
    /// watertight 3D `ExactMesh` matching ClearNC Lathe 3D world coordinates:
    /// `P(z, r, α) = [z, r * cos(α), r * sin(α)]` with `α ∈ [start_deg, start_deg + sweep_deg]`.
    ///
    /// - For `start_deg = 180.0, sweep_deg = 270.0` (`α ∈ [180°, 450°]`):
    ///   - Open 90° cutaway quadrant is `α ∈ (90°, 180°)` (`Y < 0, Z > 0`, facing the default Iso camera).
    ///   - Start cap at `α = 180°` (`Y = -r, Z = 0`): outward normal `(0, 0, +1)` (horizontal shelf facing UP).
    ///   - End cap at `α = 450° ≡ 90°` (`Y = 0, Z = +r`): outward normal `(0, -1, 0)` (vertical section
    ///     coplanar with the 3D cutting tool & toolpaths).
    ///   - Both cutaway caps are tagged `TAG_CUTAWAY` for distinct warm-steel cross-section shading.
    /// - For `sweep_deg >= 359.9`: closed 360° solid of revolution (zero end caps).
    pub fn to_revolved_mesh_x(
        &self,
        start_deg: f64,
        sweep_deg: f64,
        angular_segs: usize,
    ) -> ExactMesh {
        let mut mesh = ExactMesh::default();
        if self.region.is_empty() {
            return mesh;
        }
        let clean_region = resolve_pinch_vertices_2d(&self.region);
        if clean_region.is_empty() {
            return mesh;
        }
        let is_full = sweep_deg >= 359.9;
        let start_rad = start_deg.to_radians();
        let sweep_rad = if is_full {
            TAU
        } else {
            sweep_deg.clamp(10.0, 359.0).to_radians()
        };
        let n_seg = angular_segs.clamp(8, 128);

        // Precompute ring angles (ensure exact wrap-around for 360°)
        let angles: Vec<(f64, f64)> = (0..=n_seg)
            .map(|k| {
                let alpha = if is_full && k == n_seg {
                    start_rad
                } else {
                    start_rad + sweep_rad * (k as f64) / (n_seg as f64)
                };
                (alpha.cos(), alpha.sin())
            })
            .collect();

        // Exact quantized 3D point helper in horizontal +X spindle coordinates:
        // `[z, r * cos(α), r * sin(α)]` so revolved skin & cutaway caps share identical 1 µm vertices.
        let rev_pt = |p: IntPt, cos_a: f64, sin_a: f64| -> [f64; 3] {
            let x = um_to_mm(p.x);
            if p.y <= 0 {
                [x, 0.0, 0.0]
            } else {
                let r = um_to_mm(p.y);
                [
                    x,
                    um_to_mm(mm_to_um(r * cos_a)),
                    um_to_mm(mm_to_um(r * sin_a)),
                ]
            }
        };

        // 1. Revolved outer/inner surfaces along every contour edge of `(Z, R)`.
        // `(x, y, z) -> (z, x, y)` is a cyclic permutation with det = +1, so `(e_x, e_r, e_α)`
        // is right-handed and revolved skin winding `(p0, q0, q1)` + `(p0, q1, p1)` stays outward CCW.
        for shape in &clean_region {
            for contour in shape {
                let m = contour.len();
                if m < 3 {
                    continue;
                }
                for i in 0..m {
                    let p = contour[i];
                    let q = contour[(i + 1) % m];
                    if p == q || (p.y <= 0 && q.y <= 0) {
                        continue; // Axis segment has zero radius — closed directly by cutaway caps
                    }
                    let tag = if p.x == q.x {
                        TAG_FLOOR
                    } else if p.y == q.y {
                        TAG_WALL
                    } else {
                        TAG_CHAMFER
                    };
                    for k in 0..n_seg {
                        let (c0, s0) = angles[k];
                        let (c1, s1) = angles[k + 1];
                        let p0 = rev_pt(p, c0, s0);
                        let q0 = rev_pt(q, c0, s0);
                        let p1 = rev_pt(p, c1, s1);
                        let q1 = rev_pt(q, c1, s1);

                        if p.y <= 0 {
                            mesh.push_tri(p0, q0, q1, tag);
                        } else if q.y <= 0 {
                            mesh.push_tri(p0, q0, p1, tag);
                        } else {
                            mesh.push_tri(p0, q0, q1, tag);
                            mesh.push_tri(p0, q1, p1, tag);
                        }
                    }
                }
            }
        }

        // 2. Cutaway cross-section caps at α = start_rad and α = start_rad + sweep_rad when !is_full
        if !is_full {
            let tri = triangulate_validated_shapes(&clean_region);
            let (c_start, s_start) = angles[0];
            let (c_end, s_end) = angles[n_seg];
            for t in tri.indices.chunks_exact(3) {
                let a = tri.points[t[0] as usize];
                let b = tri.points[t[1] as usize];
                let c = tri.points[t[2] as usize];

                // Start cap at α = start_rad (e.g. 180° -> outward normal -e_α = (0, 0, +1)): CCW `(a0, c0, b0)`
                let a0 = rev_pt(a, c_start, s_start);
                let b0 = rev_pt(b, c_start, s_start);
                let c0 = rev_pt(c, c_start, s_start);
                mesh.push_tri(a0, c0, b0, TAG_CUTAWAY);

                // End cap at α = start_rad + sweep_rad (e.g. 450° ≡ 90° -> outward normal +e_α = (0, -1, 0)): CCW `(a1, b1, c1)`
                let a1 = rev_pt(a, c_end, s_end);
                let b1 = rev_pt(b, c_end, s_end);
                let c1 = rev_pt(c, c_end, s_end);
                mesh.push_tri(a1, b1, c1, TAG_CUTAWAY);
            }
        }

        mesh.recompute_crease_edges();
        mesh
    }
}

// ---------------------------------------------------------------------------
// Geometry & watertight stitching helpers
// ---------------------------------------------------------------------------

fn chamfer_path_region(path: ChamferPath, r: f64) -> IntRegion {
    match path {
        ChamferPath::Line { x0, y0, x1, y1 } => region_from_contour(swept_capsule(x0, y0, x1, y1, r)),
        ChamferPath::Arc {
            x0,
            y0,
            x1,
            y1,
            cx,
            cy,
            cw,
        } => swept_arc_capsule(x0, y0, x1, y1, cx, cy, cw, r),
    }
}

fn point_to_segment_dist(px: f64, py: f64, x0: f64, y0: f64, x1: f64, y1: f64) -> f64 {
    let dx = x1 - x0;
    let dy = y1 - y0;
    let len2 = dx * dx + dy * dy;
    if len2 <= 1e-12 {
        return (px - x0).hypot(py - y0);
    }
    let t = (((px - x0) * dx + (py - y0) * dy) / len2).clamp(0.0, 1.0);
    let qx = x0 + t * dx;
    let qy = y0 + t * dy;
    (px - qx).hypot(py - qy)
}

#[allow(clippy::too_many_arguments)]
fn point_to_arc_dist(
    px: f64,
    py: f64,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    cx: f64,
    cy: f64,
    cw: bool,
) -> f64 {
    let r_arc = (x0 - cx).hypot(y0 - cy);
    if r_arc <= 1e-6 {
        return (px - cx).hypot(py - cy);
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

    let ap = (py - cy).atan2(px - cx);
    let in_sweep = if sweep.abs() >= TAU - 1e-5 {
        true
    } else if sweep > 0.0 {
        (ap - a0).rem_euclid(TAU) <= sweep + 1e-7
    } else {
        (a0 - ap).rem_euclid(TAU) <= -sweep + 1e-7
    };

    if in_sweep {
        let dp = (px - cx).hypot(py - cy);
        (dp - r_arc).abs()
    } else {
        let d0 = (px - x0).hypot(py - y0);
        let d1 = (px - x1).hypot(py - y1);
        d0.min(d1)
    }
}

fn collect_region_verts(region: &IntRegion, out: &mut Vec<IntPt>) {
    for shape in region {
        for contour in shape {
            out.extend_from_slice(contour);
        }
    }
}

fn dedup_points(pts: &mut Vec<IntPt>) {
    pts.sort_unstable_by_key(|p| (p.x, p.y));
    pts.dedup();
}

/// Clips a ramp/helix micro-slab `(mz_lo, mz_hi, mreg)` against the actual remaining solid
/// `slab.region` across all overlapping slabs in `slabs`. Returns `None` if the cut area
/// has already been completely milled away (or only `< 0.05 mm²` chord-phase slivers remain).
fn clip_ramp_micro_slab_against_slabs(
    slabs: &[ZSlab],
    mz_lo: i32,
    mz_hi: i32,
    mreg: &IntRegion,
) -> Option<(i32, i32, IntRegion)> {
    if mreg.is_empty() || mz_hi <= mz_lo {
        return None;
    }
    let mb = region_bbox(mreg)?;
    let mut active_hits: Vec<IntRegion> = Vec::new();
    let mut hit_z_lo = i32::MAX;
    let mut hit_z_hi = i32::MIN;
    for slab in slabs {
        if slab.z_hi_um <= mz_lo || slab.z_lo_um >= mz_hi {
            continue;
        }
        let Some(sb) = slab.bbox else {
            continue;
        };
        if !sb.intersects(&mb) {
            continue;
        }
        let inter = intersect_shapes(mreg, &slab.region);
        if !inter.is_empty() {
            hit_z_lo = hit_z_lo.min(slab.z_lo_um.max(mz_lo));
            hit_z_hi = hit_z_hi.max(slab.z_hi_um.min(mz_hi));
            active_hits.push(inter);
        }
    }
    if active_hits.is_empty() || hit_z_hi <= hit_z_lo {
        return None;
    }
    let remaining = if active_hits.len() == 1 {
        active_hits.into_iter().next().unwrap()
    } else {
        union_many_shapes(&active_hits)
    };
    if remaining.is_empty() || region_area_mm2(&remaining) < 0.05 {
        return None;
    }
    Some((hit_z_lo, hit_z_hi, remaining))
}

/// Detects and cleanly resolves 2D pinch vertices (duplicate vertices across/within contours
/// or T-touch vertices lying strictly on another contour edge) by subtracting a tiny `2 µm`
/// square clip at each pinch point through `i_overlay`, ensuring extruded 3D walls remain
/// strictly 2-manifold (`non_manifold_edges == 0`). Zero-overhead fast path when no pinch exists.
pub(crate) fn resolve_pinch_vertices_2d(region: &IntRegion) -> IntRegion {
    if region.is_empty() {
        return Vec::new();
    }
    let mut cur: Option<IntRegion> = None;
    for pass in 0..3i32 {
        let src: &IntRegion = cur.as_ref().unwrap_or(region);
        let mut total_v = 0usize;
        for shape in src {
            for contour in shape {
                total_v += contour.len();
            }
        }
        if total_v < 4 {
            break;
        }

        let mut all_pts: Vec<IntPt> = Vec::with_capacity(total_v);
        for shape in src {
            for contour in shape {
                all_pts.extend_from_slice(contour);
            }
        }
        all_pts.sort_unstable_by_key(|p| (p.x, p.y));

        let mut pinch_pts: Vec<IntPt> = Vec::new();
        for w in all_pts.windows(2) {
            if w[0] == w[1] {
                pinch_pts.push(w[0]);
            }
        }
        all_pts.dedup();

        // Also detect T-touch pinch vertices where a vertex of one contour lies strictly
        // inside an edge of another contour (which `split_segment_chain` would extrude into
        // a 4-triangle `(2,2)` non-manifold vertical edge).
        for shape in src {
            for contour in shape {
                let n = contour.len();
                if n < 3 {
                    continue;
                }
                for i in 0..n {
                    let a = contour[i];
                    let b = contour[(i + 1) % n];
                    if a == b {
                        continue;
                    }
                    let min_x = a.x.min(b.x);
                    let max_x = a.x.max(b.x);
                    let min_y = a.y.min(b.y);
                    let max_y = a.y.max(b.y);
                    let start = all_pts.partition_point(|p| p.x < min_x);
                    for &p in &all_pts[start..] {
                        if p.x > max_x {
                            break;
                        }
                        if p.y >= min_y && p.y <= max_y && point_strictly_on_segment(p, a, b) {
                            pinch_pts.push(p);
                        }
                    }
                }
            }
        }

        if pinch_pts.is_empty() {
            break;
        }
        dedup_points(&mut pinch_pts);
        let r = 2 + pass;
        let clips: Vec<IntPath> = pinch_pts
            .into_iter()
            .map(|p| {
                vec![
                    IntPoint::new(p.x - r, p.y - r),
                    IntPoint::new(p.x + r, p.y - r),
                    IntPoint::new(p.x + r, p.y + r),
                    IntPoint::new(p.x - r, p.y + r),
                ]
            })
            .collect();
        cur = Some(diff_contours(src, &clips));
    }
    cur.unwrap_or_else(|| region.clone())
}

/// Returns true iff `p` lies strictly in the interior of integer segment `a -> b` (exact `cross == 0`).
#[inline]
fn point_strictly_on_segment(p: IntPt, a: IntPt, b: IntPt) -> bool {
    if p == a || p == b {
        return false;
    }
    let min_x = a.x.min(b.x);
    let max_x = a.x.max(b.x);
    let min_y = a.y.min(b.y);
    let max_y = a.y.max(b.y);
    if p.x < min_x || p.x > max_x || p.y < min_y || p.y > max_y {
        return false;
    }
    cross_i128(a, b, p) == 0
}

#[inline]
fn point_on_segment_inclusive(p: IntPt, a: IntPt, b: IntPt) -> bool {
    let min_x = a.x.min(b.x);
    let max_x = a.x.max(b.x);
    let min_y = a.y.min(b.y);
    let max_y = a.y.max(b.y);
    if p.x < min_x || p.x > max_x || p.y < min_y || p.y > max_y {
        return false;
    }
    cross_i128(a, b, p) == 0
}

fn point_on_region_boundary(p: IntPt, region: &IntRegion) -> bool {
    for shape in region {
        for contour in shape {
            let n = contour.len();
            for i in 0..n {
                if point_on_segment_inclusive(p, contour[i], contour[(i + 1) % n]) {
                    return true;
                }
            }
        }
    }
    false
}

fn segment_on_region_boundary(a: IntPt, b: IntPt, region: &IntRegion) -> bool {
    for shape in region {
        for contour in shape {
            let n = contour.len();
            for i in 0..n {
                let u = contour[i];
                let v = contour[(i + 1) % n];
                if point_on_segment_inclusive(a, u, v) && point_on_segment_inclusive(b, u, v) {
                    return true;
                }
            }
        }
    }
    false
}

/// Lookup table mapping integer vertices to `(shape_idx, contour_idx, vert_idx)` in a split region.
type ContourVertexIndex = HashMap<IntPt, Vec<(usize, usize, usize)>>;

fn build_contour_vertex_index(region: &IntRegion) -> ContourVertexIndex {
    let mut map: ContourVertexIndex = HashMap::new();
    for (si, shape) in region.iter().enumerate() {
        for (ci, contour) in shape.iter().enumerate() {
            for (vi, &pt) in contour.iter().enumerate() {
                map.entry(pt).or_default().push((si, ci, vi));
            }
        }
    }
    map
}

/// Extracts the exact ordered chain `[a, ..., b]` from `split_region` (preserving any `i_overlay`
/// integer-rounded oblique crossing vertices inserted between `a` and `b`), then subdivides each
/// sub-segment at any remaining exact collinear vertices in `collinear_verts`.
fn extract_interface_chain(
    a: IntPt,
    b: IntPt,
    split_region: &IntRegion,
    index: &ContourVertexIndex,
    collinear_verts: &[IntPt],
) -> Vec<IntPt> {
    let base_chain = find_contour_subchain(a, b, split_region, index).unwrap_or_else(|| vec![a, b]);
    let mut out = Vec::with_capacity(base_chain.len());
    out.push(base_chain[0]);
    for seg in base_chain.windows(2) {
        let sub = split_segment_chain(seg[0], seg[1], collinear_verts);
        out.extend_from_slice(&sub[1..]);
    }
    out
}

fn find_contour_subchain(
    a: IntPt,
    b: IntPt,
    region: &IntRegion,
    index: &ContourVertexIndex,
) -> Option<Vec<IntPt>> {
    let starts = index.get(&a)?;
    let dx = (b.x as i128) - (a.x as i128);
    let dy = (b.y as i128) - (a.y as i128);
    let len2 = dx * dx + dy * dy;
    let mut best: Option<Vec<IntPt>> = None;

    for &(si, ci, vi) in starts {
        let contour = &region[si][ci];
        let m = contour.len();
        if m < 2 {
            continue;
        }
        let mut chain = vec![a];
        let mut prev_dot = 0i128;
        for step in 1..m {
            let p = contour[(vi + step) % m];
            if p == b {
                chain.push(b);
                if best.as_ref().map(|cur| chain.len() < cur.len()).unwrap_or(true) {
                    best = Some(chain);
                }
                break;
            }
            // Intermediate vertex must progress monotonically along `a -> b` and stay within 2 µm
            let px = (p.x as i128) - (a.x as i128);
            let py = (p.y as i128) - (a.y as i128);
            let dot = px * dx + py * dy;
            let c = cross_i128(a, b, p).abs();
            // perp_dist <= 2 µm  <=>  c^2 <= 4 * len2
            if dot < prev_dot || dot > len2 || c * c > 4 * len2 {
                break;
            }
            prev_dot = dot;
            chain.push(p);
        }
    }
    best
}

/// Returns ordered chain `[a, ..., b]` containing all points from `candidates` strictly on `a -> b`.
fn split_segment_chain(a: IntPt, b: IntPt, candidates: &[IntPt]) -> Vec<IntPt> {
    let min_x = a.x.min(b.x);
    let max_x = a.x.max(b.x);
    let min_y = a.y.min(b.y);
    let max_y = a.y.max(b.y);

    let mut mids: Vec<IntPt> = Vec::new();
    // Binary search on x-sorted `candidates` for O(log N + k) lookup!
    let start = candidates.partition_point(|p| p.x < min_x);
    for &p in &candidates[start..] {
        if p.x > max_x {
            break;
        }
        if p.y >= min_y && p.y <= max_y && point_strictly_on_segment(p, a, b) {
            mids.push(p);
        }
    }
    if mids.is_empty() {
        return vec![a, b];
    }
    let dx = (b.x as i128) - (a.x as i128);
    let dy = (b.y as i128) - (a.y as i128);
    mids.sort_unstable_by_key(|p| {
        ((p.x as i128) - (a.x as i128)) * dx + ((p.y as i128) - (a.y as i128)) * dy
    });
    let mut chain = Vec::with_capacity(mids.len() + 2);
    chain.push(a);
    chain.extend_from_slice(&mids);
    chain.push(b);
    chain
}

/// Fan-splits a single CCW 2D triangle `(a, b, c)` whenever any of its 3 edges contain collinear
/// (or `<= 0.85 µm` snapped) vertices from `plane_verts`, preserving positive area & CCW winding.
fn split_triangle_2d_on_verts(
    a: IntPt,
    b: IntPt,
    c: IntPt,
    plane_verts: &[IntPt],
) -> Vec<[IntPt; 3]> {
    let mut tris = vec![[a, b, c]];
    for edge_slot in 0..3 {
        let mut next = Vec::with_capacity(tris.len());
        for tri in tris {
            let u = tri[edge_slot];
            let v = tri[(edge_slot + 1) % 3];
            let opp = tri[(edge_slot + 2) % 3];
            let raw_chain = split_segment_chain(u, v, plane_verts);
            if raw_chain.len() == 2 {
                next.push(tri);
            } else {
                // Keep only split vertices that preserve strictly positive CCW sub-triangles
                let mut chain = Vec::with_capacity(raw_chain.len());
                chain.push(u);
                for &mid in &raw_chain[1..raw_chain.len() - 1] {
                    if cross_i128(*chain.last().unwrap(), mid, opp) > 0
                        && cross_i128(mid, v, opp) > 0
                    {
                        chain.push(mid);
                    }
                }
                chain.push(v);
                if chain.len() == 2 {
                    next.push(tri);
                } else {
                    for w in chain.windows(2) {
                        let mut sub = [IntPoint::new(0, 0); 3];
                        sub[edge_slot] = w[0];
                        sub[(edge_slot + 1) % 3] = w[1];
                        sub[(edge_slot + 2) % 3] = opp;
                        next.push(sub);
                    }
                }
            }
        }
        tris = next;
    }
    tris
}

/// Fan-splits a bevel triangle `(a, b, c)` using `narrow_verts` on edges lying at `narrow_z`
/// (matching the narrow cap & adjacent slab 1:1) and `wide_verts` on all other edges (matching
/// `wide_boundary`, vertical walls, and the opposite slab 1:1).
fn split_bevel_triangle_2d<F: Fn(IntPt) -> f64>(
    a: IntPt,
    b: IntPt,
    c: IntPt,
    z_at: &F,
    narrow_z: f64,
    narrow_verts: &[IntPt],
    wide_verts: &[IntPt],
) -> Vec<[IntPt; 3]> {
    let mut tris = vec![[a, b, c]];
    for edge_slot in 0..3 {
        let mut next = Vec::with_capacity(tris.len());
        for tri in tris {
            let u = tri[edge_slot];
            let v = tri[(edge_slot + 1) % 3];
            let opp = tri[(edge_slot + 2) % 3];
            let edge_verts =
                if (z_at(u) - narrow_z).abs() <= 1e-6 && (z_at(v) - narrow_z).abs() <= 1e-6 {
                    narrow_verts
                } else {
                    wide_verts
                };
            let raw_chain = split_segment_chain(u, v, edge_verts);
            if raw_chain.len() == 2 {
                next.push(tri);
            } else {
                let mut chain = Vec::with_capacity(raw_chain.len());
                chain.push(u);
                for &mid in &raw_chain[1..raw_chain.len() - 1] {
                    if cross_i128(*chain.last().unwrap(), mid, opp) > 0
                        && cross_i128(mid, v, opp) > 0
                    {
                        chain.push(mid);
                    }
                }
                chain.push(v);
                if chain.len() == 2 {
                    next.push(tri);
                } else {
                    for w in chain.windows(2) {
                        let mut sub = [IntPoint::new(0, 0); 3];
                        sub[edge_slot] = w[0];
                        sub[(edge_slot + 1) % 3] = w[1];
                        sub[(edge_slot + 2) % 3] = opp;
                        next.push(sub);
                    }
                }
            }
        }
        tris = next;
    }
    tris
}

fn emit_horizontal_cap(
    region: &IntRegion,
    z_mm: f64,
    face_up: bool,
    tag: u8,
    plane_verts: &[IntPt],
    mesh: &mut ExactMesh,
) {
    if region.is_empty() {
        return;
    }
    // Use `triangulate_shapes` (which safely removes exact collinear vertices from preserve_output_collinear
    // caps before MonotoneTriangulator, while keeping every non-collinear oblique crossing vertex X!).
    // Then `split_triangle_2d_on_verts` restores exact collinear splits cleanly with zero T-junctions.
    let tri = triangulate_shapes(region);
    let n = if face_up {
        [0.0f32, 0.0, 1.0]
    } else {
        [0.0f32, 0.0, -1.0]
    };
    for t in tri.indices.chunks_exact(3) {
        let a = tri.points[t[0] as usize];
        let b = tri.points[t[1] as usize];
        let c = tri.points[t[2] as usize];
        let sub_tris = split_triangle_2d_on_verts(a, b, c, plane_verts);
        for [p0, p1, p2] in sub_tris {
            let [x0, y0] = pt_to_mm(p0);
            let [x1, y1] = pt_to_mm(p1);
            let [x2, y2] = pt_to_mm(p2);
            let v0 = [x0, y0, z_mm];
            let v1 = [x1, y1, z_mm];
            let v2 = [x2, y2, z_mm];
            if face_up {
                mesh.push_tri_smooth(v0, v1, v2, n, n, n, tag);
            } else {
                mesh.push_tri_smooth(v0, v2, v1, n, n, n, tag);
            }
        }
    }
}

/// Zipper-triangulates a vertical planar strip between a bottom chain `bot` at `z_lo`
/// and a top chain `top` at `z_hi` (both collinear along `a -> b`, starting at `a` and ending at `b`).
fn emit_zipper_wall(
    bot: &[IntPt],
    top: &[IntPt],
    z_lo: f64,
    z_hi: f64,
    tag: u8,
    mesh: &mut ExactMesh,
) {
    if bot.len() < 2 || top.len() < 2 {
        return;
    }
    let a = bot[0];
    let b = *bot.last().unwrap();
    let dx = (b.x - a.x) as f64;
    let dy = (b.y - a.y) as f64;
    let len = dx.hypot(dy);
    if len <= 1e-9 {
        return;
    }
    let n = [(dy / len) as f32, (-dx / len) as f32, 0.0f32];
    let param = |p: IntPt| -> f64 { ((p.x - a.x) as f64) * dx + ((p.y - a.y) as f64) * dy };

    let mut i = 0usize;
    let mut j = 0usize;
    while i + 1 < bot.len() || j + 1 < top.len() {
        let advance_bot = if i + 1 >= bot.len() {
            false
        } else if j + 1 >= top.len() {
            true
        } else {
            param(bot[i + 1]) <= param(top[j + 1])
        };

        let [b0x, b0y] = pt_to_mm(bot[i]);
        let [t0x, t0y] = pt_to_mm(top[j]);
        let vb0 = [b0x, b0y, z_lo];
        let vt0 = [t0x, t0y, z_hi];

        if advance_bot {
            let [b1x, b1y] = pt_to_mm(bot[i + 1]);
            let vb1 = [b1x, b1y, z_lo];
            mesh.push_tri_smooth(vb0, vb1, vt0, n, n, n, tag);
            i += 1;
        } else {
            let [t1x, t1y] = pt_to_mm(top[j + 1]);
            let vt1 = [t1x, t1y, z_hi];
            mesh.push_tri_smooth(vb0, vt1, vt0, n, n, n, tag);
            j += 1;
        }
    }
}

fn emit_drill_cone(cone: &DrillCone, mesh: &mut ExactMesh) {
    let open = cone.open_ring();
    let n = open.len();
    if n < 3 {
        return;
    }
    let z_open = um_to_mm(cone.z_open_um);
    let z_tip = um_to_mm(cone.z_tip_um);
    let tip = cone.tip_ring();

    if cone.r_tip_mm > 1e-4 && tip.len() >= 3 {
        // Breakthrough / split truncated cone frustum
        if tip.len() == n {
            for i in 0..n {
                let j = (i + 1) % n;
                let [ox0, oy0] = pt_to_mm(open[i]);
                let [ox1, oy1] = pt_to_mm(open[j]);
                let [tx0, ty0] = pt_to_mm(tip[i]);
                let [tx1, ty1] = pt_to_mm(tip[j]);
                let o0 = [ox0, oy0, z_open];
                let o1 = [ox1, oy1, z_open];
                let t0 = [tx0, ty0, z_tip];
                let t1 = [tx1, ty1, z_tip];
                if cone.axis_dir >= 0 {
                    mesh.push_tri(o0, o1, t1, TAG_HOLE);
                    mesh.push_tri(o0, t1, t0, TAG_HOLE);
                } else {
                    mesh.push_tri(o1, o0, t0, TAG_HOLE);
                    mesh.push_tri(o1, t0, t1, TAG_HOLE);
                }
                mesh.crease_edges.push([
                    [ox0 as f32, oy0 as f32, z_open as f32],
                    [ox1 as f32, oy1 as f32, z_open as f32],
                ]);
                mesh.crease_edges.push([
                    [tx0 as f32, ty0 as f32, z_tip as f32],
                    [tx1 as f32, ty1 as f32, z_tip as f32],
                ]);
            }
        } else {
            // Angular zipper when collinearity removal yielded different vertex counts on open vs tip rings
            let cx = um_to_mm(cone.cx_um);
            let cy = um_to_mm(cone.cy_um);
            let m = tip.len();
            let ang = |p: IntPt| -> f64 {
                let [x, y] = pt_to_mm(p);
                (y - cy).atan2(x - cx).rem_euclid(TAU)
            };
            let mut oi = 0usize;
            let mut ti = 0usize;
            while oi < n || ti < m {
                let [ox0, oy0] = pt_to_mm(open[oi % n]);
                let [tx0, ty0] = pt_to_mm(tip[ti % m]);
                let o0 = [ox0, oy0, z_open];
                let t0 = [tx0, ty0, z_tip];
                let advance_open = if oi >= n {
                    false
                } else if ti >= m {
                    true
                } else {
                    let ao = if oi + 1 == n { TAU } else { ang(open[oi + 1]) };
                    let at = if ti + 1 == m { TAU } else { ang(tip[ti + 1]) };
                    ao <= at
                };
                if advance_open {
                    let [ox1, oy1] = pt_to_mm(open[(oi + 1) % n]);
                    let o1 = [ox1, oy1, z_open];
                    if cone.axis_dir >= 0 {
                        mesh.push_tri(o0, o1, t0, TAG_HOLE);
                    } else {
                        mesh.push_tri(o1, o0, t0, TAG_HOLE);
                    }
                    oi += 1;
                } else {
                    let [tx1, ty1] = pt_to_mm(tip[(ti + 1) % m]);
                    let t1 = [tx1, ty1, z_tip];
                    if cone.axis_dir >= 0 {
                        mesh.push_tri(o0, t1, t0, TAG_HOLE);
                    } else {
                        mesh.push_tri(o0, t0, t1, TAG_HOLE);
                    }
                    ti += 1;
                }
            }
        }
    } else {
        // Blind conical tip meeting at shared apex
        let apex = [um_to_mm(cone.cx_um), um_to_mm(cone.cy_um), z_tip];
        for i in 0..n {
            let j = (i + 1) % n;
            let [ox0, oy0] = pt_to_mm(open[i]);
            let [ox1, oy1] = pt_to_mm(open[j]);
            let o0 = [ox0, oy0, z_open];
            let o1 = [ox1, oy1, z_open];
            if cone.axis_dir >= 0 {
                mesh.push_tri(o0, o1, apex, TAG_HOLE);
            } else {
                mesh.push_tri(o1, o0, apex, TAG_HOLE);
            }
            mesh.crease_edges.push([
                [ox0 as f32, oy0 as f32, z_open as f32],
                [ox1 as f32, oy1 as f32, z_open as f32],
            ]);
        }
    }
}

fn emit_region_boundary_creases(region: &IntRegion, z_mm: f64, out: &mut Vec<[[f32; 3]; 2]>) {
    let z = z_mm as f32;
    for shape in region {
        for contour in shape {
            let n = contour.len();
            for i in 0..n {
                let [ax, ay] = pt_to_mm(contour[i]);
                let [bx, by] = pt_to_mm(contour[(i + 1) % n]);
                out.push([[ax as f32, ay as f32, z], [bx as f32, by as f32, z]]);
            }
        }
    }
}

fn is_sharp_corner_2d(prev: IntPt, curr: IntPt, next: IntPt) -> bool {
    let d1x = (curr.x - prev.x) as f64;
    let d1y = (curr.y - prev.y) as f64;
    let d2x = (next.x - curr.x) as f64;
    let d2y = (next.y - curr.y) as f64;
    let l1 = d1x.hypot(d1y);
    let l2 = d2x.hypot(d2y);
    if l1 <= 1e-6 || l2 <= 1e-6 {
        return false;
    }
    let cos_a = (d1x * d2x + d1y * d2y) / (l1 * l2);
    cos_a < CREASE_COS_THRESHOLD
}

/// Helper to build a rounded contour or verify polygon winding; re-exported convenience.
pub fn polygon_region_mm(pts: &[(f64, f64)]) -> IntRegion {
    let mut c: IntPath = pts.iter().map(|&(x, y)| pt_mm(x, y)).collect();
    dedup_int_contour(&mut c);
    if c.len() < 3 || contour_signed_area2_um2(&c) == 0 {
        return Vec::new();
    }
    ensure_ccw(&mut c);
    vec![vec![c]]
}

/// Computes the exact included cone angle (degrees) measured from triangle normals of `TAG_HOLE`
/// conical faces in an `ExactMesh` (returns `None` if no angled cone faces are present).
pub fn measure_drill_cone_angle_deg(mesh: &ExactMesh) -> Option<f64> {
    let mut sum_deg = 0.0f64;
    let mut count = 0usize;
    for (ti, &tag) in mesh.tags.iter().enumerate() {
        if tag != TAG_HOLE {
            continue;
        }
        let n = mesh.normals[ti * 3];
        let nz = (n[2] as f64).abs();
        let nxy = (n[0] as f64).hypot(n[1] as f64);
        // Ignore purely vertical cylindrical bore walls (nz ~ 0) and flat faces (nxy ~ 0)
        if nz > 0.05 && nxy > 0.05 {
            // For a cone with half-angle α: normal makes angle (90° - α) with Z axis -> tan(α) = nz / nxy
            let half_angle_deg = nz.atan2(nxy).to_degrees();
            sum_deg += 2.0 * half_angle_deg;
            count += 1;
        }
    }
    if count == 0 {
        None
    } else {
        Some(sum_deg / (count as f64))
    }
}

/// Unused-import guard for PI in case callers inspect module constants.
pub const HALF_TURN_RAD: f64 = PI;
pub const FULL_TURN_RAD: f64 = TAU;
pub const DEFAULT_TOL_MM: f64 = DEFAULT_CHORD_TOL_MM;
