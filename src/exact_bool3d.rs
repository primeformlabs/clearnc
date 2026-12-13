//! Pure-Rust BVH-Localized Exact 3D Mesh Boolean Engine for ClearNC `v0.25.0`.
//!
//! Provides exact multi-setup 90°/3+2/5-axis carryover & live cross-axis cutting:
//! - Quantized `1 µm` integer vertex grid (`[i64; 3]`, `1 unit = 0.001 mm`) with
//!   strictly oriented CCW outward manifold triangles and per-face surface tags
//!   (`TAG_RAW..=TAG_FREEFORM`).
//! - Flat AABB BVH culling so triangles whose AABB does not intersect the cutting tool
//!   pass through 100% untouched & unfragmented.
//! - Exact triangle-triangle intersection using Shewchuk adaptive predicates
//!   (`robust::orient3d` / `robust::orient2d`) + exact reduced rational (`i128` fast path
//!   with arbitrary-precision `BigInt` fallback) canonical 3D arrangement vertices.
//! - Exact coplanar face handling via canonical exact integer plane keys + `i_overlay` /
//!   `i_triangle` 2D normalization and triangulation.
//! - Exact generalized winding-number inside/outside classification using Simulation of
//!   Simplicity (SoS) symbolic perturbation so ray-edge/ray-vertex degeneracies never fail.
//! - Topology-preserving `1 µm` grid quantization (Link-Condition safe edge collapse,
//!   anti-pinch manifold resolution, and degenerate cap diagonal flip) guaranteeing
//!   watertight 2-manifold output across 100+ chained sequential booleans.
//! - Exact integer orthogonal (`Mat3i`) and arbitrary 3+2/5-axis `SetupTransform`,
//!   swept-tool 3D primitive builders, sharp crease-edge extraction, and analytical
//!   `ExactFeatureIndex` (planar faces, cylindrical bores/bosses, chamfer bevels, creases).

use std::cmp::Ordering;
use std::collections::{HashMap, HashSet, VecDeque};
use std::f64::consts::TAU;

use i_overlay::core::fill_rule::FillRule;
use i_overlay::core::overlay::Overlay;
use i_overlay::core::overlay_rule::OverlayRule;
use i_overlay::i_float::int::point::IntPoint;
use i_overlay::i_shape::int::shape::{IntContour, IntShape, IntShapes};
use i_triangle::int::triangulatable::IntTriangulatable;
use robust::{orient2d as robust_orient2d, orient3d as robust_orient3d, Coord, Coord3D};
use serde::{Deserialize, Serialize};

use crate::motion::{
    flip_rotation_matrix, mat3i_mul, mat3i_transpose, Mat3i, MAT3I_IDENTITY,
};

// ============================================================================
// 1. CONSTANTS & SHARED CONVENTIONS
// ============================================================================

/// Fixed-point coordinate scale: `1 unit = 0.001 mm = 1 µm`.
pub const MICRON_SCALE: f64 = 1000.0;
/// Inverse scale: `0.001 mm` per integer unit.
pub const INV_MICRON_SCALE: f64 = 1.0 / 1000.0;

/// Surface material tags (aligned with `exact_geom2d` / `exact_zstack`).
pub const TAG_RAW: u8 = 0;
pub const TAG_FLOOR: u8 = 1;
pub const TAG_WALL: u8 = 2;
pub const TAG_HOLE: u8 = 3;
pub const TAG_CHAMFER: u8 = 4;
pub const TAG_FREEFORM: u8 = 5;

/// Default cosine dihedral threshold for sharp CAD crease-edge extraction (`~23°`).
pub const DEFAULT_CREASE_COS_THRESHOLD: f64 = 0.92;

#[inline]
pub fn mm_to_um(mm: f64) -> i64 {
    (mm * MICRON_SCALE).round() as i64
}

#[inline]
pub fn um_to_mm(um: i64) -> f64 {
    (um as f64) * INV_MICRON_SCALE
}

#[inline]
pub fn pt_mm_to_um(p: [f64; 3]) -> [i64; 3] {
    [mm_to_um(p[0]), mm_to_um(p[1]), mm_to_um(p[2])]
}

#[inline]
pub fn pt_um_to_mm(p: [i64; 3]) -> [f64; 3] {
    [um_to_mm(p[0]), um_to_mm(p[1]), um_to_mm(p[2])]
}

// ============================================================================
// 2. PUBLIC DATA STRUCTURES
// ============================================================================

/// Closed integer axis-aligned bounding box in `1 µm` units.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Aabb3i {
    pub min: [i64; 3],
    pub max: [i64; 3],
}

impl Aabb3i {
    #[inline]
    pub fn empty() -> Self {
        Self {
            min: [i64::MAX; 3],
            max: [i64::MIN; 3],
        }
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.min[0] > self.max[0] || self.min[1] > self.max[1] || self.min[2] > self.max[2]
    }

    #[inline]
    pub fn from_point(p: [i64; 3]) -> Self {
        Self { min: p, max: p }
    }

    #[inline]
    pub fn from_tri(a: [i64; 3], b: [i64; 3], c: [i64; 3]) -> Self {
        Self {
            min: [
                a[0].min(b[0]).min(c[0]),
                a[1].min(b[1]).min(c[1]),
                a[2].min(b[2]).min(c[2]),
            ],
            max: [
                a[0].max(b[0]).max(c[0]),
                a[1].max(b[1]).max(c[1]),
                a[2].max(b[2]).max(c[2]),
            ],
        }
    }

    #[inline]
    pub fn expand_point(&mut self, p: [i64; 3]) {
        for i in 0..3 {
            if p[i] < self.min[i] {
                self.min[i] = p[i];
            }
            if p[i] > self.max[i] {
                self.max[i] = p[i];
            }
        }
    }

    #[inline]
    pub fn union(&self, other: &Self) -> Self {
        if self.is_empty() {
            return *other;
        }
        if other.is_empty() {
            return *self;
        }
        Self {
            min: [
                self.min[0].min(other.min[0]),
                self.min[1].min(other.min[1]),
                self.min[2].min(other.min[2]),
            ],
            max: [
                self.max[0].max(other.max[0]),
                self.max[1].max(other.max[1]),
                self.max[2].max(other.max[2]),
            ],
        }
    }

    /// Closed interval overlap test (`<=`): guarantees touching & coplanar triangles are included.
    #[inline]
    pub fn intersects_closed(&self, other: &Self) -> bool {
        self.min[0] <= other.max[0]
            && other.min[0] <= self.max[0]
            && self.min[1] <= other.max[1]
            && other.min[1] <= self.max[1]
            && self.min[2] <= other.max[2]
            && other.min[2] <= self.max[2]
    }

    /// Check if vertical ray `(qx, qy, z >= qz)` can intersect this AABB (with small pad).
    #[inline]
    pub fn intersects_ray_pos_z(&self, qx: f64, qy: f64, qz: f64) -> bool {
        const PAD: f64 = 1.0; // 1 µm conservative pad for exact SoS points on boundaries
        (self.min[0] as f64) - PAD <= qx
            && qx <= (self.max[0] as f64) + PAD
            && (self.min[1] as f64) - PAD <= qy
            && qy <= (self.max[1] as f64) + PAD
            && (self.max[2] as f64) + PAD >= qz
    }

    #[inline]
    pub fn longest_axis(&self) -> usize {
        let dx = (self.max[0] as i128) - (self.min[0] as i128);
        let dy = (self.max[1] as i128) - (self.min[1] as i128);
        let dz = (self.max[2] as i128) - (self.min[2] as i128);
        if dx >= dy && dx >= dz {
            0
        } else if dy >= dz {
            1
        } else {
            2
        }
    }
}

/// Oriented CCW outward triangle referencing quantized vertices in `ExactSolid3D`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Tri3D {
    pub v: [u32; 3],
    pub tag: u8,
}

/// Supported 3D Boolean operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoolOp {
    Subtract,
    Union,
    Intersect,
}

/// Diagnostics from a BVH-localized boolean operation.
#[derive(Debug, Clone, Default)]
pub struct BoolStats {
    pub untouched_a: usize,
    pub active_a: usize,
    pub untouched_b: usize,
    pub active_b: usize,
    pub candidate_pairs: usize,
    pub coplanar_pairs: usize,
    pub output_tris: usize,
}

/// Detailed topological & geometric validity report for an `ExactSolid3D`.
#[derive(Debug, Clone, Default)]
pub struct ManifoldReport {
    pub vertex_count: usize,
    pub tri_count: usize,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub inconsistent_winding_edges: usize,
    pub degenerate_tris: usize,
    pub duplicate_vertices: usize,
    pub volume_mm3: f64,
    pub is_watertight_manifold: bool,
}

/// Exact integer/orthogonal or arbitrary 3+2/5-axis rigid frame transform (`det = +1`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum SetupTransform {
    /// Exact right-handed signed-permutation integer rotation (`det = +1`) + `1 µm` offset.
    /// Maps points between orthogonal setup frames with ZERO rounding error.
    Ortho {
        rot: Mat3i,
        offset_um: [i64; 3],
    },
    /// Arbitrary 3+2 / 5-axis orthonormal rotation (`det = +1`) + `mm` offset.
    Affine {
        rot: [[f64; 3]; 3],
        offset_mm: [f64; 3],
    },
}

impl SetupTransform {
    #[inline]
    pub fn identity() -> Self {
        Self::Ortho {
            rot: MAT3I_IDENTITY,
            offset_um: [0, 0, 0],
        }
    }

    /// Construct exact 90°/180° orthogonal setup transform from ClearNC flip name
    /// (`"stand_left_up"`, `"stand_right_up"`, `"stand_back_up"`, `"stand_front_up"`,
    /// `"flip_front_to_back"`, `"flip_left_to_right"`, `"flip_180"`, `"turn_90_cw"`, etc.).
    pub fn from_flip(flip_mode: &str) -> Self {
        Self::from_flip_with_offset_mm(flip_mode, [0.0, 0.0, 0.0])
    }

    pub fn from_flip_with_offset_mm(flip_mode: &str, offset_mm: [f64; 3]) -> Self {
        let key = flip_mode.trim().to_ascii_lowercase();
        let rot = match key.as_str() {
            "flip_180" => flip_rotation_matrix("flip_front_to_back"),
            _ => flip_rotation_matrix(&key),
        };
        Self::Ortho {
            rot,
            offset_um: pt_mm_to_um(offset_mm),
        }
    }

    /// Construct directly from ClearNC `Mat3i` rotation + `mm` translation.
    pub fn from_mat3i(rot: Mat3i, offset_mm: [f64; 3]) -> Self {
        Self::Ortho {
            rot,
            offset_um: pt_mm_to_um(offset_mm),
        }
    }

    /// Construct an arbitrary 3+2 / 5-axis transform from intrinsic XYZ Euler angles (degrees)
    /// `R = Rz(c) * Ry(b) * Rx(a)` + `mm` translation.
    pub fn from_euler_deg(a_deg: f64, b_deg: f64, c_deg: f64, offset_mm: [f64; 3]) -> Self {
        let (sa, ca) = a_deg.to_radians().sin_cos();
        let (sb, cb) = b_deg.to_radians().sin_cos();
        let (sc, cc) = c_deg.to_radians().sin_cos();
        let rx = [[1.0, 0.0, 0.0], [0.0, ca, -sa], [0.0, sa, ca]];
        let ry = [[cb, 0.0, sb], [0.0, 1.0, 0.0], [-sb, 0.0, cb]];
        let rz = [[cc, -sc, 0.0], [sc, cc, 0.0], [0.0, 0.0, 1.0]];
        let rot = mat3f_mul(mat3f_mul(rz, ry), rx);
        Self::Affine { rot, offset_mm }
    }

    /// Construct from arbitrary unit axis & angle (radians) via Rodrigues' formula.
    pub fn from_axis_angle(axis: [f64; 3], angle_rad: f64, offset_mm: [f64; 3]) -> Self {
        let len = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
        if len < 1e-12 {
            return Self::Affine {
                rot: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
                offset_mm,
            };
        }
        let (x, y, z) = (axis[0] / len, axis[1] / len, axis[2] / len);
        let (s, c) = angle_rad.sin_cos();
        let t = 1.0 - c;
        let rot = [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ];
        Self::Affine { rot, offset_mm }
    }

    /// Construct from an arbitrary 3x3 right-handed rotation matrix (`det = +1`) + `mm` offset.
    pub fn from_matrix(rot: [[f64; 3]; 3], offset_mm: [f64; 3]) -> Self {
        Self::Affine { rot, offset_mm }
    }

    /// Exact inverse rigid transform.
    pub fn inverse(&self) -> Self {
        match *self {
            Self::Ortho { rot, offset_um } => {
                let rt = mat3i_transpose(rot);
                let inv_off = mat3i_apply_i64(rt, [-offset_um[0], -offset_um[1], -offset_um[2]]);
                Self::Ortho {
                    rot: rt,
                    offset_um: inv_off,
                }
            }
            Self::Affine { rot, offset_mm } => {
                let rt = mat3f_transpose(rot);
                let inv_off = mat3f_apply(rt, [-offset_mm[0], -offset_mm[1], -offset_mm[2]]);
                Self::Affine {
                    rot: rt,
                    offset_mm: inv_off,
                }
            }
        }
    }

    /// Compose `next(self(p))`.
    pub fn compose(&self, next: &Self) -> Self {
        match (*self, *next) {
            (
                Self::Ortho {
                    rot: r1,
                    offset_um: t1,
                },
                Self::Ortho {
                    rot: r2,
                    offset_um: t2,
                },
            ) => {
                let r = mat3i_mul(r2, r1);
                let rt1 = mat3i_apply_i64(r2, t1);
                Self::Ortho {
                    rot: r,
                    offset_um: [rt1[0] + t2[0], rt1[1] + t2[1], rt1[2] + t2[2]],
                }
            }
            _ => {
                let (r1, t1) = self.to_affine();
                let (r2, t2) = next.to_affine();
                let r = mat3f_mul(r2, r1);
                let rt1 = mat3f_apply(r2, t1);
                Self::Affine {
                    rot: r,
                    offset_mm: [rt1[0] + t2[0], rt1[1] + t2[1], rt1[2] + t2[2]],
                }
            }
        }
    }

    #[inline]
    pub fn to_affine(&self) -> ([[f64; 3]; 3], [f64; 3]) {
        match *self {
            Self::Ortho { rot, offset_um } => (
                [
                    [rot[0][0] as f64, rot[0][1] as f64, rot[0][2] as f64],
                    [rot[1][0] as f64, rot[1][1] as f64, rot[1][2] as f64],
                    [rot[2][0] as f64, rot[2][1] as f64, rot[2][2] as f64],
                ],
                pt_um_to_mm(offset_um),
            ),
            Self::Affine { rot, offset_mm } => (rot, offset_mm),
        }
    }

    #[inline]
    pub fn apply_um(&self, p: [i64; 3]) -> [i64; 3] {
        match *self {
            Self::Ortho { rot, offset_um } => {
                let r = mat3i_apply_i64(rot, p);
                [r[0] + offset_um[0], r[1] + offset_um[1], r[2] + offset_um[2]]
            }
            Self::Affine { rot, offset_mm } => {
                let pm = pt_um_to_mm(p);
                let rm = mat3f_apply(rot, pm);
                pt_mm_to_um([
                    rm[0] + offset_mm[0],
                    rm[1] + offset_mm[1],
                    rm[2] + offset_mm[2],
                ])
            }
        }
    }

    #[inline]
    pub fn apply_mm(&self, p: [f64; 3]) -> [f64; 3] {
        let (rot, off) = self.to_affine();
        let rm = mat3f_apply(rot, p);
        [rm[0] + off[0], rm[1] + off[1], rm[2] + off[2]]
    }
}

#[inline]
fn mat3i_apply_i64(m: Mat3i, v: [i64; 3]) -> [i64; 3] {
    [
        (m[0][0] as i64) * v[0] + (m[0][1] as i64) * v[1] + (m[0][2] as i64) * v[2],
        (m[1][0] as i64) * v[0] + (m[1][1] as i64) * v[1] + (m[1][2] as i64) * v[2],
        (m[2][0] as i64) * v[0] + (m[2][1] as i64) * v[1] + (m[2][2] as i64) * v[2],
    ]
}

#[inline]
fn mat3f_mul(a: [[f64; 3]; 3], b: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    let mut out = [[0.0; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

#[inline]
fn mat3f_transpose(m: [[f64; 3]; 3]) -> [[f64; 3]; 3] {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

#[inline]
fn mat3f_apply(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// Extracted planar face feature for Measure Tool & STEP deviation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PlanarFaceFeature {
    pub normal: [f64; 3],
    pub origin_mm: [f64; 3],
    pub area_mm2: f64,
    pub tag: u8,
    pub tri_count: usize,
}

/// Extracted cylindrical bore or boss feature (exact axis, center, radius).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CylinderFeature {
    pub axis: [f64; 3],
    pub center_mm: [f64; 3],
    pub radius_mm: f64,
    pub axial_min_mm: f64,
    pub axial_max_mm: f64,
    pub is_bore: bool,
    pub tag: u8,
}

/// Extracted chamfer / bevel face feature.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChamferBevelFeature {
    pub normal: [f64; 3],
    pub origin_mm: [f64; 3],
    pub bevel_angle_deg: f64,
    pub area_mm2: f64,
}

/// Extracted sharp CAD crease edge.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CreaseEdgeFeature {
    pub a_mm: [f64; 3],
    pub b_mm: [f64; 3],
    pub dihedral_deg: f64,
}

/// Analytical geometric features extracted from an `ExactSolid3D`.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ExactFeatureIndex {
    pub planar_faces: Vec<PlanarFaceFeature>,
    pub cylinders: Vec<CylinderFeature>,
    pub chamfers: Vec<ChamferBevelFeature>,
    pub crease_edges: Vec<CreaseEdgeFeature>,
}

/// Packed WebGL-ready render buffers (flat shaded per-triangle vertex arrays + crease edges).
#[derive(Debug, Clone, Default)]
pub struct ExactRenderMesh {
    pub tri_count: usize,
    pub edge_count: usize,
    /// `9 * tri_count` floats (`[x0,y0,z0, x1,y1,z1, x2,y2,z2]` in mm).
    pub positions: Vec<f32>,
    /// `9 * tri_count` floats (outward unit normal per triangle vertex).
    pub normals: Vec<f32>,
    /// `tri_count` bytes (`TAG_RAW..=TAG_FREEFORM`).
    pub tags: Vec<u8>,
    /// `6 * edge_count` floats (`[x0,y0,z0, x1,y1,z1]` in mm).
    pub crease_edges: Vec<f32>,
}

// ============================================================================
// 3. FLAT AABB BVH FOR FAST LOCALIZED BOOLEAN & RAY QUERIES
// ============================================================================

#[derive(Debug, Clone)]
struct BvhNode {
    aabb: Aabb3i,
    /// If `count > 0`, index into `tri_indices`; otherwise index of left child node.
    first: u32,
    /// If `count > 0`, leaf triangle count; otherwise index of right child node.
    second: u32,
    is_leaf: bool,
}

/// Cache-friendly flat median-split AABB BVH over triangle indices.
#[derive(Debug, Clone, Default)]
pub struct TriBvh {
    nodes: Vec<BvhNode>,
    tri_indices: Vec<u32>,
}

impl TriBvh {
    const LEAF_MAX: usize = 12;

    pub fn build(tri_aabbs: &[Aabb3i]) -> Self {
        let n = tri_aabbs.len();
        if n == 0 {
            return Self::default();
        }
        let mut tri_indices: Vec<u32> = (0..n as u32).collect();
        let centers: Vec<[i64; 3]> = tri_aabbs
            .iter()
            .map(|b| [
                b.min[0].midpoint(b.max[0]),
                b.min[1].midpoint(b.max[1]),
                b.min[2].midpoint(b.max[2]),
            ])
            .collect();
        let mut nodes = Vec::with_capacity(n / 4 + 8);
        Self::build_recursive(tri_aabbs, &centers, &mut tri_indices, 0, n, &mut nodes);
        Self { nodes, tri_indices }
    }

    fn build_recursive(
        tri_aabbs: &[Aabb3i],
        centers: &[[i64; 3]],
        tri_indices: &mut [u32],
        start: usize,
        end: usize,
        nodes: &mut Vec<BvhNode>,
    ) -> u32 {
        let mut bmin = [i64::MAX; 3];
        let mut bmax = [i64::MIN; 3];
        let mut cmin = [i64::MAX; 3];
        let mut cmax = [i64::MIN; 3];
        for &ti in &tri_indices[start..end] {
            let b = &tri_aabbs[ti as usize];
            let c = &centers[ti as usize];
            for k in 0..3 {
                if b.min[k] < bmin[k] { bmin[k] = b.min[k]; }
                if b.max[k] > bmax[k] { bmax[k] = b.max[k]; }
                if c[k] < cmin[k] { cmin[k] = c[k]; }
                if c[k] > cmax[k] { cmax[k] = c[k]; }
            }
        }
        let bounds = Aabb3i { min: bmin, max: bmax };

        let count = end - start;
        let node_idx = nodes.len() as u32;
        if count <= Self::LEAF_MAX {
            nodes.push(BvhNode {
                aabb: bounds,
                first: start as u32,
                second: count as u32,
                is_leaf: true,
            });
            return node_idx;
        }

        let dx = (cmax[0] as i128) - (cmin[0] as i128);
        let dy = (cmax[1] as i128) - (cmin[1] as i128);
        let dz = (cmax[2] as i128) - (cmin[2] as i128);
        let axis = if dx >= dy && dx >= dz { 0 } else if dy >= dz { 1 } else { 2 };
        let pivot = cmin[axis].midpoint(cmax[axis]);

        // O(n) spatial midpoint partition (4x faster than quickselect!)
        let mut i = start;
        let mut j = end;
        while i < j {
            if centers[tri_indices[i] as usize][axis] < pivot {
                i += 1;
            } else {
                j -= 1;
                tri_indices.swap(i, j);
            }
        }
        let mid = if i == start || i == end {
            start + count / 2
        } else {
            i
        };

        nodes.push(BvhNode {
            aabb: bounds,
            first: 0,
            second: 0,
            is_leaf: false,
        });
        let left = Self::build_recursive(tri_aabbs, centers, tri_indices, start, mid, nodes);
        let right = Self::build_recursive(tri_aabbs, centers, tri_indices, mid, end, nodes);
        nodes[node_idx as usize].first = left;
        nodes[node_idx as usize].second = right;
        node_idx
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    /// Dual-tree BVH traversal: collect all `(ti_a, ti_b)` with closed AABB overlap.
    pub fn collect_overlapping_pairs(
        &self,
        aabbs_a: &[Aabb3i],
        other: &Self,
        aabbs_b: &[Aabb3i],
        out: &mut Vec<(usize, usize)>,
    ) {
        if self.nodes.is_empty() || other.nodes.is_empty() {
            return;
        }
        let mut stack: Vec<(u32, u32)> = Vec::with_capacity(64);
        stack.push((0, 0));

        while let Some((ia, ib)) = stack.pop() {
            let na = &self.nodes[ia as usize];
            let nb = &other.nodes[ib as usize];
            if !na.aabb.intersects_closed(&nb.aabb) {
                continue;
            }
            match (na.is_leaf, nb.is_leaf) {
                (true, true) => {
                    let a_slice =
                        &self.tri_indices[na.first as usize..(na.first + na.second) as usize];
                    let b_slice =
                        &other.tri_indices[nb.first as usize..(nb.first + nb.second) as usize];
                    for &ta in a_slice {
                        let ba = &aabbs_a[ta as usize];
                        for &tb in b_slice {
                            if ba.intersects_closed(&aabbs_b[tb as usize]) {
                                out.push((ta as usize, tb as usize));
                            }
                        }
                    }
                }
                (true, false) => {
                    stack.push((ia, nb.first));
                    stack.push((ia, nb.second));
                }
                (false, true) => {
                    stack.push((na.first, ib));
                    stack.push((na.second, ib));
                }
                (false, false) => {
                    // Split whichever node has the larger AABB span
                    let span_a = aabb_max_span(&na.aabb);
                    let span_b = aabb_max_span(&nb.aabb);
                    if span_a >= span_b {
                        stack.push((na.first, ib));
                        stack.push((na.second, ib));
                    } else {
                        stack.push((ia, nb.first));
                        stack.push((ia, nb.second));
                    }
                }
            }
        }
    }

    /// Collect all triangle indices whose AABB intersects the `+Z` ray from `(qx, qy, qz)`.
    pub fn query_ray_pos_z(
        &self,
        tri_aabbs: &[Aabb3i],
        qx: f64,
        qy: f64,
        qz: f64,
        out: &mut Vec<usize>,
    ) {
        out.clear();
        if self.nodes.is_empty() {
            return;
        }
        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;
        while sp > 0 {
            sp -= 1;
            let ni = stack[sp];
            let n = &self.nodes[ni as usize];
            if !n.aabb.intersects_ray_pos_z(qx, qy, qz) {
                continue;
            }
            if n.is_leaf {
                for &ti in &self.tri_indices[n.first as usize..(n.first + n.second) as usize] {
                    if tri_aabbs[ti as usize].intersects_ray_pos_z(qx, qy, qz) {
                        out.push(ti as usize);
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = n.first;
                stack[sp + 1] = n.second;
                sp += 2;
            }
        }
    }
}

#[inline]
fn aabb_max_span(b: &Aabb3i) -> i128 {
    let dx = (b.max[0] as i128) - (b.min[0] as i128);
    let dy = (b.max[1] as i128) - (b.min[1] as i128);
    let dz = (b.max[2] as i128) - (b.min[2] as i128);
    dx.max(dy).max(dz)
}

/// Watertight quantized 3D polyhedral solid (`1 µm` integer grid) with cached BVH.
#[derive(Debug, Clone)]
pub struct ExactSolid3D {
    pub vertices: Vec<[i64; 3]>,
    pub triangles: Vec<Tri3D>,
    tri_aabbs: Vec<Aabb3i>,
    bvh: TriBvh,
    pub aabb: Aabb3i,
}

impl ExactSolid3D {
    pub fn empty() -> Self {
        Self {
            vertices: Vec::new(),
            triangles: Vec::new(),
            tri_aabbs: Vec::new(),
            bvh: TriBvh::default(),
            aabb: Aabb3i::empty(),
        }
    }

    pub fn is_empty(&self) -> bool {
        self.triangles.is_empty()
    }

    /// Build an `ExactSolid3D` from quantized `1 µm` vertices and oriented CCW triangles,
    /// computing per-triangle AABBs and the flat BVH.
    pub fn from_indexed(vertices: Vec<[i64; 3]>, triangles: Vec<Tri3D>) -> Self {
        let mut tri_aabbs = Vec::with_capacity(triangles.len());
        let mut amin = [i64::MAX; 3];
        let mut amax = [i64::MIN; 3];
        for t in &triangles {
            let b = Aabb3i::from_tri(
                vertices[t.v[0] as usize],
                vertices[t.v[1] as usize],
                vertices[t.v[2] as usize],
            );
            for k in 0..3 {
                if b.min[k] < amin[k] { amin[k] = b.min[k]; }
                if b.max[k] > amax[k] { amax[k] = b.max[k]; }
            }
            tri_aabbs.push(b);
        }
        let aabb = Aabb3i { min: amin, max: amax };
        let bvh = TriBvh::build(&tri_aabbs);
        Self {
            vertices,
            triangles,
            tri_aabbs,
            bvh,
            aabb,
        }
    }

    /// Build from millimeter vertices and `(indices, tag)` triangles (quantizing to `1 µm` and deduplicating).
    pub fn from_mm_mesh(vertices_mm: &[[f64; 3]], triangles: &[([u32; 3], u8)]) -> Self {
        let mut vert_map: HashMap<[i64; 3], u32> = HashMap::with_capacity(vertices_mm.len());
        let mut verts: Vec<[i64; 3]> = Vec::with_capacity(vertices_mm.len());
        let mut remap: Vec<u32> = Vec::with_capacity(vertices_mm.len());
        for &p in vertices_mm {
            let q = pt_mm_to_um(p);
            let id = *vert_map.entry(q).or_insert_with(|| {
                let idx = verts.len() as u32;
                verts.push(q);
                idx
            });
            remap.push(id);
        }
        let mut tris = Vec::with_capacity(triangles.len());
        for &(tri, tag) in triangles {
            let a = remap[tri[0] as usize];
            let b = remap[tri[1] as usize];
            let c = remap[tri[2] as usize];
            if a != b && b != c && c != a {
                tris.push(Tri3D { v: [a, b, c], tag });
            }
        }
        Self::from_indexed(verts, tris)
    }

    /// Apply a `SetupTransform` (exact integer permutation for 90°/180° flips, or affine 3+2/5-axis).
    pub fn transformed(&self, xform: &SetupTransform) -> Self {
        match xform {
            SetupTransform::Ortho { .. } => {
                // det = +1 exact permutation -> bijection on integer grid, zero rounding!
                let vertices: Vec<[i64; 3]> =
                    self.vertices.iter().map(|&p| xform.apply_um(p)).collect();
                Self::from_indexed(vertices, self.triangles.clone())
            }
            SetupTransform::Affine { .. } => {
                // Arbitrary rotation quantized to 1 µm: run safe topology-preserving cleanup
                let exact_pts: Vec<[f64; 3]> = self
                    .vertices
                    .iter()
                    .map(|&p| {
                        let mm = xform.apply_mm(pt_um_to_mm(p));
                        [
                            mm[0] * MICRON_SCALE,
                            mm[1] * MICRON_SCALE,
                            mm[2] * MICRON_SCALE,
                        ]
                    })
                    .collect();
                let raw_tris: Vec<([usize; 3], u8)> = self
                    .triangles
                    .iter()
                    .map(|t| ([t.v[0] as usize, t.v[1] as usize, t.v[2] as usize], t.tag))
                    .collect();
                quantize_manifold_to_solid(&exact_pts, &raw_tris)
            }
        }
    }

    /// Exact signed volume in `mm³` computed in `i128` (zero floating-point cancellation).
    pub fn volume_mm3(&self) -> f64 {
        let mut sum6: i128 = 0;
        for t in &self.triangles {
            let a = self.vertices[t.v[0] as usize];
            let b = self.vertices[t.v[1] as usize];
            let c = self.vertices[t.v[2] as usize];
            let (ax, ay, az) = (a[0] as i128, a[1] as i128, a[2] as i128);
            let (bx, by, bz) = (b[0] as i128, b[1] as i128, b[2] as i128);
            let (cx, cy, cz) = (c[0] as i128, c[1] as i128, c[2] as i128);
            let cross_x = by * cz - bz * cy;
            let cross_y = bz * cx - bx * cz;
            let cross_z = bx * cy - by * cx;
            sum6 += ax * cross_x + ay * cross_y + az * cross_z;
        }
        // 1 mm³ = 10^9 µm³, and sum6 = 6 * volume_um3
        (sum6 as f64) / 6.0e9
    }

    /// Detailed watertightness & strict 2-manifoldness check.
    pub fn manifold_report(&self) -> ManifoldReport {
        let mut report = ManifoldReport {
            vertex_count: self.vertices.len(),
            tri_count: self.triangles.len(),
            volume_mm3: self.volume_mm3(),
            ..Default::default()
        };

        // Check unique quantized vertex coordinates
        let mut unique_v: HashSet<[i64; 3]> = HashSet::with_capacity(self.vertices.len());
        for &v in &self.vertices {
            if !unique_v.insert(v) {
                report.duplicate_vertices += 1;
            }
        }

        // Count directed half-edges `(min, max) -> (fwd_count, rev_count)`
        let mut edge_counts: HashMap<(u32, u32), (u32, u32)> =
            HashMap::with_capacity(self.triangles.len() * 3 / 2);
        for t in &self.triangles {
            let [a, b, c] = t.v;
            if a == b || b == c || c == a {
                report.degenerate_tris += 1;
                continue;
            }
            for (u, v) in [(a, b), (b, c), (c, a)] {
                if u < v {
                    edge_counts.entry((u, v)).or_insert((0, 0)).0 += 1;
                } else {
                    edge_counts.entry((v, u)).or_insert((0, 0)).1 += 1;
                }
            }
        }

        for &(fwd, rev) in edge_counts.values() {
            if fwd == 1 && rev == 1 {
                continue;
            }
            if fwd + rev == 1 {
                report.boundary_edges += 1;
            } else if fwd + rev == 2 {
                // Both same direction (2,0) or (0,2)
                report.inconsistent_winding_edges += 1;
            } else {
                report.non_manifold_edges += 1;
            }
        }

        report.is_watertight_manifold = report.degenerate_tris == 0
            && report.boundary_edges == 0
            && report.non_manifold_edges == 0
            && report.inconsistent_winding_edges == 0
            && report.duplicate_vertices == 0
            && (self.triangles.is_empty() || report.volume_mm3 > 0.0);

        report
    }

    /// Returns `true` iff every edge is strictly 2-manifold (`1:1` opposite half-edges),
    /// zero degenerate triangles, unique quantized vertices, and positive volume (or empty).
    pub fn is_watertight_manifold(&self) -> bool {
        self.manifold_report().is_watertight_manifold
    }

    /// Exact point-in-solid query in millimeters using BVH + SoS exact winding number.
    pub fn contains_point_mm(&self, p_mm: [f64; 3]) -> bool {
        if self.is_empty() {
            return false;
        }
        let [qx, qy, qz] = [
            ExactRat::from_f64_scaled(p_mm[0] * MICRON_SCALE),
            ExactRat::from_f64_scaled(p_mm[1] * MICRON_SCALE),
            ExactRat::from_f64_scaled(p_mm[2] * MICRON_SCALE),
        ];
        let pt = ExactPoint3D::from_rats(qx, qy, qz);
        let mut cands = Vec::new();
        point_in_solid_winding(self, &pt, &mut cands) > 0
    }

    /// Subtract `tool` from `self` (`self \ tool`).
    pub fn subtract(&self, tool: &ExactSolid3D) -> ExactSolid3D {
        self.boolean_with_stats(tool, BoolOp::Subtract).0
    }

    /// Union `self` and `other` (`self ∪ other`).
    pub fn union(&self, other: &ExactSolid3D) -> ExactSolid3D {
        self.boolean_with_stats(other, BoolOp::Union).0
    }

    /// Intersect `self` and `other` (`self ∩ other`).
    pub fn intersect(&self, other: &ExactSolid3D) -> ExactSolid3D {
        self.boolean_with_stats(other, BoolOp::Intersect).0
    }

    /// Run BVH-localized exact 3D mesh boolean with full performance/culling statistics.
    pub fn boolean_with_stats(&self, other: &ExactSolid3D, op: BoolOp) -> (ExactSolid3D, BoolStats) {
        exact_boolean_3d(self, other, op)
    }
}

// ============================================================================
// 4. EXACT ARITHMETIC (BigInt, ExactRat, ExactPoint3D, PlaneKey, SoS Predicates)
// ============================================================================

/// Pure-Rust arbitrary-precision signed integer (`u32` little-endian limbs).
/// Used only as exact fallback for triple-plane intersections and degenerate predicates.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
struct BigInt {
    neg: bool,
    limbs: Vec<u32>,
}

impl BigInt {
    #[inline]
    fn zero() -> Self {
        Self {
            neg: false,
            limbs: Vec::new(),
        }
    }

    #[inline]
    fn is_zero(&self) -> bool {
        self.limbs.is_empty()
    }

    #[inline]
    fn signum(&self) -> i8 {
        if self.limbs.is_empty() {
            0
        } else if self.neg {
            -1
        } else {
            1
        }
    }

    fn normalize(&mut self) {
        while self.limbs.last() == Some(&0) {
            self.limbs.pop();
        }
        if self.limbs.is_empty() {
            self.neg = false;
        }
    }

    fn from_u128(mut v: u128) -> Self {
        let mut limbs = Vec::with_capacity(4);
        while v > 0 {
            limbs.push((v & 0xFFFF_FFFF) as u32);
            v >>= 32;
        }
        Self { neg: false, limbs }
    }

    fn from_i128(v: i128) -> Self {
        if v == 0 {
            return Self::zero();
        }
        let neg = v < 0;
        let mag = v.unsigned_abs();
        let mut res = Self::from_u128(mag);
        res.neg = neg;
        res
    }

    fn to_i128(&self) -> Option<i128> {
        if self.limbs.len() > 4 {
            return None;
        }
        let mut mag: u128 = 0;
        for &l in self.limbs.iter().rev() {
            mag = (mag << 32) | (l as u128);
        }
        if self.neg {
            if mag == (i128::MAX as u128) + 1 {
                Some(i128::MIN)
            } else if mag <= i128::MAX as u128 {
                Some(-(mag as i128))
            } else {
                None
            }
        } else if mag <= i128::MAX as u128 {
            Some(mag as i128)
        } else {
            None
        }
    }

    fn to_f64(&self) -> f64 {
        if self.limbs.is_empty() {
            return 0.0;
        }
        let mut acc = 0.0f64;
        for &l in self.limbs.iter().rev() {
            acc = acc * 4294967296.0 + (l as f64);
        }
        if self.neg {
            -acc
        } else {
            acc
        }
    }

    fn cmp_mag(a: &[u32], b: &[u32]) -> Ordering {
        if a.len() != b.len() {
            return a.len().cmp(&b.len());
        }
        for i in (0..a.len()).rev() {
            if a[i] != b[i] {
                return a[i].cmp(&b[i]);
            }
        }
        Ordering::Equal
    }

    fn add_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
        let n = a.len().max(b.len());
        let mut out = Vec::with_capacity(n + 1);
        let mut carry: u64 = 0;
        for i in 0..n {
            let av = *a.get(i).unwrap_or(&0) as u64;
            let bv = *b.get(i).unwrap_or(&0) as u64;
            let s = av + bv + carry;
            out.push((s & 0xFFFF_FFFF) as u32);
            carry = s >> 32;
        }
        if carry > 0 {
            out.push(carry as u32);
        }
        out
    }

    /// Requires `cmp_mag(a, b) != Less`.
    fn sub_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
        let mut out = Vec::with_capacity(a.len());
        let mut borrow: i64 = 0;
        for i in 0..a.len() {
            let av = a[i] as i64;
            let bv = *b.get(i).unwrap_or(&0) as i64;
            let mut d = av - bv - borrow;
            if d < 0 {
                d += 1i64 << 32;
                borrow = 1;
            } else {
                borrow = 0;
            }
            out.push(d as u32);
        }
        while out.last() == Some(&0) {
            out.pop();
        }
        out
    }

    fn add(&self, other: &Self) -> Self {
        if self.neg == other.neg {
            let mut res = Self {
                neg: self.neg,
                limbs: Self::add_mag(&self.limbs, &other.limbs),
            };
            res.normalize();
            res
        } else {
            match Self::cmp_mag(&self.limbs, &other.limbs) {
                Ordering::Equal => Self::zero(),
                Ordering::Greater => {
                    let mut res = Self {
                        neg: self.neg,
                        limbs: Self::sub_mag(&self.limbs, &other.limbs),
                    };
                    res.normalize();
                    res
                }
                Ordering::Less => {
                    let mut res = Self {
                        neg: other.neg,
                        limbs: Self::sub_mag(&other.limbs, &self.limbs),
                    };
                    res.normalize();
                    res
                }
            }
        }
    }

    fn sub(&self, other: &Self) -> Self {
        if other.is_zero() {
            return self.clone();
        }
        let neg_other = Self {
            neg: !other.neg,
            limbs: other.limbs.clone(),
        };
        self.add(&neg_other)
    }

    fn mul(&self, other: &Self) -> Self {
        if self.is_zero() || other.is_zero() {
            return Self::zero();
        }
        let mut out = vec![0u32; self.limbs.len() + other.limbs.len()];
        for (i, &a) in self.limbs.iter().enumerate() {
            let mut carry: u64 = 0;
            let au = a as u64;
            for (j, &b) in other.limbs.iter().enumerate() {
                let prod = au * (b as u64) + (out[i + j] as u64) + carry;
                out[i + j] = (prod & 0xFFFF_FFFF) as u32;
                carry = prod >> 32;
            }
            if carry > 0 {
                out[i + other.limbs.len()] = carry as u32;
            }
        }
        let mut res = Self {
            neg: self.neg != other.neg,
            limbs: out,
        };
        res.normalize();
        res
    }

    fn bit_len(a: &[u32]) -> usize {
        if a.is_empty() {
            return 0;
        }
        let top = *a.last().unwrap();
        (a.len() - 1) * 32 + (32 - top.leading_zeros() as usize)
    }

    fn get_bit(a: &[u32], bit: usize) -> bool {
        let limb = bit / 32;
        if limb >= a.len() {
            return false;
        }
        ((a[limb] >> (bit % 32)) & 1) != 0
    }

    fn set_bit(a: &mut Vec<u32>, bit: usize) {
        let limb = bit / 32;
        if limb >= a.len() {
            a.resize(limb + 1, 0);
        }
        a[limb] |= 1u32 << (bit % 32);
    }

    fn shl1_add_bit(a: &mut Vec<u32>, bit: bool) {
        let mut carry = u32::from(bit);
        for x in a.iter_mut() {
            let next_carry = *x >> 31;
            *x = (*x << 1) | carry;
            carry = next_carry;
        }
        if carry != 0 {
            a.push(carry);
        }
    }

    /// Unsigned division `(quotient, remainder)`. Requires `!b.is_empty()`.
    fn div_rem_mag(a: &[u32], b: &[u32]) -> (Vec<u32>, Vec<u32>) {
        debug_assert!(!b.is_empty());
        match Self::cmp_mag(a, b) {
            Ordering::Less => return (Vec::new(), a.to_vec()),
            Ordering::Equal => return (vec![1], Vec::new()),
            Ordering::Greater => {}
        }
        let nbits = Self::bit_len(a);
        let mut q: Vec<u32> = Vec::new();
        let mut r: Vec<u32> = Vec::new();
        for bit in (0..nbits).rev() {
            Self::shl1_add_bit(&mut r, Self::get_bit(a, bit));
            if Self::cmp_mag(&r, b) != Ordering::Less {
                r = Self::sub_mag(&r, b);
                Self::set_bit(&mut q, bit);
            }
        }
        while q.last() == Some(&0) {
            q.pop();
        }
        while r.last() == Some(&0) {
            r.pop();
        }
        (q, r)
    }

    fn div_exact_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
        let (q, _r) = Self::div_rem_mag(a, b);
        q
    }

    fn gcd_mag(a: &[u32], b: &[u32]) -> Vec<u32> {
        if a.is_empty() {
            return b.to_vec();
        }
        if b.is_empty() {
            return a.to_vec();
        }
        let mut x = a.to_vec();
        let mut y = b.to_vec();
        while !y.is_empty() {
            let (_, r) = Self::div_rem_mag(&x, &y);
            x = y;
            y = r;
        }
        x
    }
}

impl Ord for BigInt {
    fn cmp(&self, other: &Self) -> Ordering {
        match (self.neg, other.neg) {
            (true, false) => Ordering::Less,
            (false, true) => Ordering::Greater,
            (false, false) => Self::cmp_mag(&self.limbs, &other.limbs),
            (true, true) => Self::cmp_mag(&other.limbs, &self.limbs),
        }
    }
}

impl PartialOrd for BigInt {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

#[inline]
fn gcd_u128(mut a: u128, mut b: u128) -> u128 {
    if (a | b) <= u64::MAX as u128 {
        let mut x = a as u64;
        let mut y = b as u64;
        while y != 0 {
            let r = x % y;
            x = y;
            y = r;
        }
        return x as u128;
    }
    while b != 0 {
        let r = a % b;
        a = b;
        b = r;
    }
    a
}

/// Exact canonical rational number (`num / den`, `den > 0`, `gcd(|num|, den) == 1`).
/// Always stored as `Small(i128, i128)` when representable so `Eq` and `Hash` are canonical.
#[derive(Clone, Debug, PartialEq, Eq, Hash)]
enum ExactRat {
    Small(i128, i128),
    Big(BigInt, BigInt),
}

impl ExactRat {
    #[inline]
    fn from_i64(v: i64) -> Self {
        Self::Small(v as i128, 1)
    }

    #[inline]
    fn from_i128_ratio(mut num: i128, mut den: i128) -> Self {
        debug_assert!(den != 0);
        if num == 0 {
            return Self::Small(0, 1);
        }
        if den < 0 {
            if num == i128::MIN || den == i128::MIN {
                return Self::from_big_ratio(BigInt::from_i128(num), BigInt::from_i128(den));
            }
            num = -num;
            den = -den;
        }
        let g = gcd_u128(num.unsigned_abs(), den as u128);
        if g > 1 {
            let n = if num < 0 {
                -((num.unsigned_abs() / g) as i128)
            } else {
                (num.unsigned_abs() / g) as i128
            };
            let d = ((den as u128) / g) as i128;
            Self::Small(n, d)
        } else {
            Self::Small(num, den)
        }
    }

    fn from_big_ratio(mut num: BigInt, mut den: BigInt) -> Self {
        debug_assert!(!den.is_zero());
        if num.is_zero() {
            return Self::Small(0, 1);
        }
        if den.neg {
            num.neg = !num.neg;
            den.neg = false;
        }
        let g = BigInt::gcd_mag(&num.limbs, &den.limbs);
        if g.len() > 1 || (g.len() == 1 && g[0] > 1) {
            num.limbs = BigInt::div_exact_mag(&num.limbs, &g);
            den.limbs = BigInt::div_exact_mag(&den.limbs, &g);
            num.normalize();
            den.normalize();
        }
        if let (Some(n128), Some(d128)) = (num.to_i128(), den.to_i128()) {
            Self::Small(n128, d128)
        } else {
            Self::Big(num, den)
        }
    }

    /// Convert a scaled `f64` value (used only for external `contains_point_mm` queries) to exact rational.
    fn from_f64_scaled(x: f64) -> Self {
        // Snap to 1/1024 micron (exact power-of-2 dyadic fraction -> exact in IEEE-754)
        let scaled = (x * 1024.0).round() as i128;
        Self::from_i128_ratio(scaled, 1024)
    }

    #[inline]
    fn is_zero(&self) -> bool {
        matches!(self, Self::Small(0, _))
    }

    #[inline]
    fn signum(&self) -> i8 {
        match self {
            Self::Small(n, _) => {
                if *n > 0 {
                    1
                } else if *n < 0 {
                    -1
                } else {
                    0
                }
            }
            Self::Big(n, _) => n.signum(),
        }
    }

    fn to_big(&self) -> (BigInt, BigInt) {
        match self {
            Self::Small(n, d) => (BigInt::from_i128(*n), BigInt::from_i128(*d)),
            Self::Big(n, d) => (n.clone(), d.clone()),
        }
    }

    fn to_f64(&self) -> f64 {
        match self {
            Self::Small(n, d) => (*n as f64) / (*d as f64),
            Self::Big(n, d) => {
                // Scale both by common shift if huge so f64 never overflows to Inf
                let nb = BigInt::bit_len(&n.limbs);
                let db = BigInt::bit_len(&d.limbs);
                if nb <= 900 && db <= 900 {
                    n.to_f64() / d.to_f64()
                } else {
                    let shift = nb.max(db) - 500;
                    let drop_limbs = shift / 32;
                    let ns = BigInt {
                        neg: n.neg,
                        limbs: if drop_limbs < n.limbs.len() {
                            n.limbs[drop_limbs..].to_vec()
                        } else {
                            Vec::new()
                        },
                    };
                    let ds = BigInt {
                        neg: false,
                        limbs: if drop_limbs < d.limbs.len() {
                            d.limbs[drop_limbs..].to_vec()
                        } else {
                            vec![1]
                        },
                    };
                    ns.to_f64() / ds.to_f64()
                }
            }
        }
    }

    fn add(&self, other: &Self) -> Self {
        if let (Self::Small(n1, d1), Self::Small(n2, d2)) = (self, other) {
            if let (Some(a), Some(b), Some(d)) =
                (n1.checked_mul(*d2), n2.checked_mul(*d1), d1.checked_mul(*d2))
            {
                if let Some(num) = a.checked_add(b) {
                    return Self::from_i128_ratio(num, d);
                }
            }
        }
        let (n1, d1) = self.to_big();
        let (n2, d2) = other.to_big();
        let num = n1.mul(&d2).add(&n2.mul(&d1));
        let den = d1.mul(&d2);
        Self::from_big_ratio(num, den)
    }

    fn sub(&self, other: &Self) -> Self {
        if let (Self::Small(n1, d1), Self::Small(n2, d2)) = (self, other) {
            if let (Some(a), Some(b), Some(d)) =
                (n1.checked_mul(*d2), n2.checked_mul(*d1), d1.checked_mul(*d2))
            {
                if let Some(num) = a.checked_sub(b) {
                    return Self::from_i128_ratio(num, d);
                }
            }
        }
        let (n1, d1) = self.to_big();
        let (n2, d2) = other.to_big();
        let num = n1.mul(&d2).sub(&n2.mul(&d1));
        let den = d1.mul(&d2);
        Self::from_big_ratio(num, den)
    }

    fn mul(&self, other: &Self) -> Self {
        if self.is_zero() || other.is_zero() {
            return Self::Small(0, 1);
        }
        if let (Self::Small(n1, d1), Self::Small(n2, d2)) = (self, other) {
            if let (Some(num), Some(den)) = (n1.checked_mul(*n2), d1.checked_mul(*d2)) {
                return Self::from_i128_ratio(num, den);
            }
        }
        let (n1, d1) = self.to_big();
        let (n2, d2) = other.to_big();
        Self::from_big_ratio(n1.mul(&n2), d1.mul(&d2))
    }

    fn div(&self, other: &Self) -> Self {
        debug_assert!(!other.is_zero());
        if self.is_zero() {
            return Self::Small(0, 1);
        }
        if let (Self::Small(n1, d1), Self::Small(n2, d2)) = (self, other) {
            if let (Some(num), Some(den)) = (n1.checked_mul(*d2), d1.checked_mul(*n2)) {
                return Self::from_i128_ratio(num, den);
            }
        }
        let (n1, d1) = self.to_big();
        let (n2, d2) = other.to_big();
        Self::from_big_ratio(n1.mul(&d2), d1.mul(&n2))
    }

    fn cmp_exact(&self, other: &Self) -> Ordering {
        if let (Self::Small(n1, d1), Self::Small(n2, d2)) = (self, other) {
            if let (Some(lhs), Some(rhs)) = (n1.checked_mul(*d2), n2.checked_mul(*d1)) {
                return lhs.cmp(&rhs);
            }
        }
        let (n1, d1) = self.to_big();
        let (n2, d2) = other.to_big();
        n1.mul(&d2).cmp(&n2.mul(&d1))
    }
}

/// Exact 3D point in micron rational space $\mathbb{Q}^3$ with cached `f64` fast-filter approximation.
#[derive(Clone, Debug)]
struct ExactPoint3D {
    coords: [ExactRat; 3],
    approx: [f64; 3],
    is_int: bool,
    int_coords: [i64; 3],
}

impl ExactPoint3D {
    #[inline]
    fn from_int(p: [i64; 3]) -> Self {
        Self {
            coords: [
                ExactRat::from_i64(p[0]),
                ExactRat::from_i64(p[1]),
                ExactRat::from_i64(p[2]),
            ],
            approx: [p[0] as f64, p[1] as f64, p[2] as f64],
            is_int: true,
            int_coords: p,
        }
    }

    fn from_rats(x: ExactRat, y: ExactRat, z: ExactRat) -> Self {
        let approx = [x.to_f64(), y.to_f64(), z.to_f64()];
        let (is_int, int_coords) = match (&x, &y, &z) {
            (ExactRat::Small(nx, 1), ExactRat::Small(ny, 1), ExactRat::Small(nz, 1))
                if *nx >= i64::MIN as i128
                    && *nx <= i64::MAX as i128
                    && *ny >= i64::MIN as i128
                    && *ny <= i64::MAX as i128
                    && *nz >= i64::MIN as i128
                    && *nz <= i64::MAX as i128 =>
            {
                (true, [*nx as i64, *ny as i64, *nz as i64])
            }
            _ => (false, [0, 0, 0]),
        };
        Self {
            coords: [x, y, z],
            approx,
            is_int,
            int_coords,
        }
    }

    #[inline]
    fn key(&self) -> [ExactRat; 3] {
        self.coords.clone()
    }
}

/// Canonical exact integer plane equation `nx*x + ny*y + nz*z = d` (reduced by GCD, sign-canonicalized).
/// Two input triangles are coplanar **if and only if** they share the exact same `PlaneKey`!
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
struct PlaneKey {
    n: [i128; 3],
    d: i128,
}

#[derive(Clone, Copy, Debug)]
struct TriPlane {
    key: PlaneKey,
    /// `+1` if triangle's CCW normal aligns with `key.n`, `-1` if opposite.
    orient: i8,
    /// Dominant normal axis dropped for 2D projection (`0 = X`, `1 = Y`, `2 = Z`).
    drop_axis: usize,
    /// 2D projection axes `(u, v)` chosen so the triangle is strictly CCW in `(u, v)`.
    u_axis: usize,
    v_axis: usize,
}

impl TriPlane {
    fn from_int_tri(a: [i64; 3], b: [i64; 3], c: [i64; 3]) -> Option<Self> {
        let ux = b[0] as i128 - a[0] as i128;
        let uy = b[1] as i128 - a[1] as i128;
        let uz = b[2] as i128 - a[2] as i128;
        let vx = c[0] as i128 - a[0] as i128;
        let vy = c[1] as i128 - a[1] as i128;
        let vz = c[2] as i128 - a[2] as i128;

        let nx = uy * vz - uz * vy;
        let ny = uz * vx - ux * vz;
        let nz = ux * vy - uy * vx;
        if nx == 0 && ny == 0 && nz == 0 {
            return None;
        }
        let d = nx * (a[0] as i128) + ny * (a[1] as i128) + nz * (a[2] as i128);

        let g = gcd_u128(
            gcd_u128(nx.unsigned_abs(), ny.unsigned_abs()),
            gcd_u128(nz.unsigned_abs(), d.unsigned_abs()),
        ) as i128;
        let (rnx, rny, rnz, rd) = (nx / g, ny / g, nz / g, d / g);

        // Canonicalize sign: first non-zero component of (nx, ny, nz) is positive
        let orient = if rnx > 0 || (rnx == 0 && rny > 0) || (rnx == 0 && rny == 0 && rnz > 0) {
            1i8
        } else {
            -1i8
        };
        let key = PlaneKey {
            n: [
                rnx * orient as i128,
                rny * orient as i128,
                rnz * orient as i128,
            ],
            d: rd * orient as i128,
        };

        // Choose dominant axis to drop for 2D projection
        let ax = nx.unsigned_abs();
        let ay = ny.unsigned_abs();
        let az = nz.unsigned_abs();
        let drop_axis = if az >= ax && az >= ay {
            2
        } else if ay >= ax {
            1
        } else {
            0
        };

        // Pick (u, v) so that projected triangle (a, b, c) is strictly CCW (positive 2D area).
        // Right-handed cyclic pairs: drop Z -> (X, Y) has area = +nz; drop Y -> (Z, X) has area = +ny; drop X -> (Y, Z) has area = +nx.
        let (mut u_axis, mut v_axis, n_drop) = match drop_axis {
            0 => (1, 2, nx),
            1 => (2, 0, ny),
            _ => (0, 1, nz),
        };
        if n_drop < 0 {
            std::mem::swap(&mut u_axis, &mut v_axis);
        }

        Some(Self {
            key,
            orient,
            drop_axis,
            u_axis,
            v_axis,
        })
    }

    /// Lift exact 2D `(u, v)` coordinates back onto this exact 3D plane:
    /// `n[drop] * w = d - n[u]*u - n[v]*v`.
    fn lift_2d_to_3d(&self, u: ExactRat, v: ExactRat) -> ExactPoint3D {
        let n = self.key.n;
        let nu = ExactRat::from_i128_ratio(n[self.u_axis], 1);
        let nv = ExactRat::from_i128_ratio(n[self.v_axis], 1);
        let nd = ExactRat::from_i128_ratio(n[self.drop_axis], 1);
        let d = ExactRat::from_i128_ratio(self.key.d, 1);

        let rhs = d.sub(&nu.mul(&u)).sub(&nv.mul(&v));
        let w = rhs.div(&nd);

        let mut coords = [ExactRat::from_i64(0), ExactRat::from_i64(0), ExactRat::from_i64(0)];
        coords[self.u_axis] = u;
        coords[self.v_axis] = v;
        coords[self.drop_axis] = w;
        let [x, y, z] = coords;
        ExactPoint3D::from_rats(x, y, z)
    }
}

/// Exact 2D orientation sign (`-1`, `0`, `+1`) of `(a, b, c)` projected onto `(u_axis, v_axis)`.
/// Uses `robust::orient2d` on integer points, `f64` fast filter on rational points, and `ExactRat` fallback.
#[inline]
fn orient2d_sign(
    a: &ExactPoint3D,
    b: &ExactPoint3D,
    c: &ExactPoint3D,
    u: usize,
    v: usize,
) -> i8 {
    if a.is_int && b.is_int && c.is_int {
        let d = robust_orient2d(
            Coord {
                x: a.approx[u],
                y: a.approx[v],
            },
            Coord {
                x: b.approx[u],
                y: b.approx[v],
            },
            Coord {
                x: c.approx[u],
                y: c.approx[v],
            },
        );
        return if d > 0.0 {
            1
        } else if d < 0.0 {
            -1
        } else {
            0
        };
    }
    let bax = b.approx[u] - a.approx[u];
    let bay = b.approx[v] - a.approx[v];
    let cax = c.approx[u] - a.approx[u];
    let cay = c.approx[v] - a.approx[v];
    let det = bax * cay - bay * cax;
    let mag = (bax.abs() + cax.abs()) * (bay.abs() + cay.abs()) + 1.0;
    if det.abs() > 1e-10 * mag {
        return if det > 0.0 { 1 } else { -1 };
    }
    // Exact rational fallback
    let r_bax = b.coords[u].sub(&a.coords[u]);
    let r_bay = b.coords[v].sub(&a.coords[v]);
    let r_cax = c.coords[u].sub(&a.coords[u]);
    let r_cay = c.coords[v].sub(&a.coords[v]);
    r_bax.mul(&r_cay).sub(&r_bay.mul(&r_cax)).signum()
}

/// Exact 3D orientation sign of `d` relative to integer triangle `(a, b, c)` using Shewchuk `robust::orient3d`.
/// Positive iff `d` lies on the `-normal` (below/inside) side of CCW `(a, b, c)`.
#[inline]
fn orient3d_int_sign(a: [i64; 3], b: [i64; 3], c: [i64; 3], d: [i64; 3]) -> i8 {
    let val = robust_orient3d(
        Coord3D {
            x: a[0] as f64,
            y: a[1] as f64,
            z: a[2] as f64,
        },
        Coord3D {
            x: b[0] as f64,
            y: b[1] as f64,
            z: b[2] as f64,
        },
        Coord3D {
            x: c[0] as f64,
            y: c[1] as f64,
            z: c[2] as f64,
        },
        Coord3D {
            x: d[0] as f64,
            y: d[1] as f64,
            z: d[2] as f64,
        },
    );
    if val > 0.0 {
        1
    } else if val < 0.0 {
        -1
    } else {
        0
    }
}

/// Exact 3D orientation sign of rational point `q` relative to integer triangle `(a, b, c)`.
/// Positive iff `(N · (a - q)) > 0`, matching `robust::orient3d(a, b, c, q)` convention!
#[inline]
fn orient3d_tri_pt_sign(a: [i64; 3], b: [i64; 3], c: [i64; 3], q: &ExactPoint3D) -> i8 {
    if q.is_int {
        return orient3d_int_sign(a, b, c, q.int_coords);
    }
    let val = robust_orient3d(
        Coord3D {
            x: a[0] as f64,
            y: a[1] as f64,
            z: a[2] as f64,
        },
        Coord3D {
            x: b[0] as f64,
            y: b[1] as f64,
            z: b[2] as f64,
        },
        Coord3D {
            x: c[0] as f64,
            y: c[1] as f64,
            z: c[2] as f64,
        },
        Coord3D {
            x: q.approx[0],
            y: q.approx[1],
            z: q.approx[2],
        },
    );
    let sx = (b[0] - a[0]).abs().max((c[0] - a[0]).abs()) as f64 + 1.0;
    let sy = (b[1] - a[1]).abs().max((c[1] - a[1]).abs()) as f64 + 1.0;
    let sz = (b[2] - a[2]).abs().max((c[2] - a[2]).abs()) as f64 + 1.0;
    let qmag = q.approx[0]
        .abs()
        .max(q.approx[1].abs())
        .max(q.approx[2].abs())
        + 1.0;
    let err = 1e-10 * (sx * sy * sz + sx * sy * qmag + sy * sz * qmag + sx * sz * qmag);
    if val.abs() > err {
        return if val > 0.0 { 1 } else { -1 };
    }
    // Exact rational fallback: N = (b - a) × (c - a); orient3d(a,b,c,q) has same sign as N · (a - q) = D - N · q
    let ux = b[0] as i128 - a[0] as i128;
    let uy = b[1] as i128 - a[1] as i128;
    let uz = b[2] as i128 - a[2] as i128;
    let vx = c[0] as i128 - a[0] as i128;
    let vy = c[1] as i128 - a[1] as i128;
    let vz = c[2] as i128 - a[2] as i128;
    let nx = uy * vz - uz * vy;
    let ny = uz * vx - ux * vz;
    let nz = ux * vy - uy * vx;
    let d = nx * (a[0] as i128) + ny * (a[1] as i128) + nz * (a[2] as i128);
    let dot = ExactRat::from_i128_ratio(nx, 1)
        .mul(&q.coords[0])
        .add(&ExactRat::from_i128_ratio(ny, 1).mul(&q.coords[1]))
        .add(&ExactRat::from_i128_ratio(nz, 1).mul(&q.coords[2]));
    ExactRat::from_i128_ratio(d, 1).sub(&dot).signum()
}

/// Exact SoS 2D orientation of `q + (ε, ε²)` relative to directed XY edge `u -> v` (NEVER zero for `u != v`).
#[inline]
fn orient2d_xy_sos(u: [i64; 3], v: [i64; 3], q: &ExactPoint3D) -> i8 {
    let s = if q.is_int {
        let d = robust_orient2d(
            Coord { x: u[0] as f64, y: u[1] as f64 },
            Coord { x: v[0] as f64, y: v[1] as f64 },
            Coord { x: q.approx[0], y: q.approx[1] },
        );
        if d > 0.0 { 1 } else if d < 0.0 { -1 } else { 0 }
    } else {
        let bax = (v[0] - u[0]) as f64;
        let bay = (v[1] - u[1]) as f64;
        let cax = q.approx[0] - (u[0] as f64);
        let cay = q.approx[1] - (u[1] as f64);
        let det = bax * cay - bay * cax;
        let mag = (bax.abs() + cax.abs()) * (bay.abs() + cay.abs()) + 1.0;
        if det.abs() > 1e-10 * mag {
            if det > 0.0 { 1 } else { -1 }
        } else {
            let r_bax = ExactRat::from_i128_ratio(v[0] as i128 - u[0] as i128, 1);
            let r_bay = ExactRat::from_i128_ratio(v[1] as i128 - u[1] as i128, 1);
            let r_cax = q.coords[0].sub(&ExactRat::from_i64(u[0]));
            let r_cay = q.coords[1].sub(&ExactRat::from_i64(u[1]));
            r_bax.mul(&r_cay).sub(&r_bay.mul(&r_cax)).signum()
        }
    };
    if s != 0 {
        return s;
    }
    // Exact symbolic expansion: orient2d(u, v, q + (ε, ε²)) = (u.y - v.y)*ε + (v.x - u.x)*ε²
    let dy = u[1] - v[1];
    if dy != 0 {
        return if dy > 0 { 1 } else { -1 };
    }
    let dx = v[0] - u[0];
    if dx > 0 {
        1
    } else if dx < 0 {
        -1
    } else {
        0
    }
}

/// Exact generalized winding number of rational point `q` inside `solid` via BVH + `+Z` ray + SoS.
/// Returns `> 0` (typically `1`) if strictly inside, `0` if outside.
fn point_in_solid_winding(solid: &ExactSolid3D, q: &ExactPoint3D, cands: &mut Vec<usize>) -> i32 {
    if solid.is_empty() || !solid.aabb.intersects_ray_pos_z(q.approx[0], q.approx[1], q.approx[2]) {
        return 0;
    }
    solid
        .bvh
        .query_ray_pos_z(&solid.tri_aabbs, q.approx[0], q.approx[1], q.approx[2], cands);

    let mut winding: i32 = 0;
    for &ti in cands.iter() {
        let tri = solid.triangles[ti];
        let a = solid.vertices[tri.v[0] as usize];
        let b = solid.vertices[tri.v[1] as usize];
        let c = solid.vertices[tri.v[2] as usize];

        // Exact XY orientation of triangle (skip vertical triangles!)
        let area2 = (b[0] as i128 - a[0] as i128) * (c[1] as i128 - a[1] as i128)
            - (b[1] as i128 - a[1] as i128) * (c[0] as i128 - a[0] as i128);
        if area2 == 0 {
            continue;
        }
        let tri_sign: i8 = if area2 > 0 { 1 } else { -1 };

        // Exact SoS point-in-XY-triangle test for `q + (ε, ε²)`
        if orient2d_xy_sos(a, b, q) != tri_sign {
            continue;
        }
        if orient2d_xy_sos(b, c, q) != tri_sign {
            continue;
        }
        if orient2d_xy_sos(c, a, q) != tri_sign {
            continue;
        }

        // Now test if `q + (ε, ε², ε³)` lies strictly BELOW the plane of `(a, b, c)` (so +Z ray hits it!).
        let mut o3 = orient3d_tri_pt_sign(a, b, c, q);
        if o3 == 0 {
            // Symbolic perturbation of `N · (a - (q + (ε, ε², ε³))) = -N.x*ε - N.y*ε² - N.z*ε³`
            let ux = b[0] as i128 - a[0] as i128;
            let uy = b[1] as i128 - a[1] as i128;
            let uz = b[2] as i128 - a[2] as i128;
            let vx = c[0] as i128 - a[0] as i128;
            let vy = c[1] as i128 - a[1] as i128;
            let vz = c[2] as i128 - a[2] as i128;
            let nx = uy * vz - uz * vy;
            let ny = uz * vx - ux * vz;
            let nz = ux * vy - uy * vx; // nz == area2 != 0
            o3 = if nx != 0 {
                if -nx > 0 { 1 } else { -1 }
            } else if ny != 0 {
                if -ny > 0 { 1 } else { -1 }
            } else if -nz > 0 {
                1
            } else {
                -1
            };
        }

        // Ray hits triangle iff `q` is below triangle:
        // when `tri_sign > 0` (upward-facing, +Z normal), below means `o3 > 0`, contributing +1!
        // when `tri_sign < 0` (downward-facing, -Z normal), below means `o3 < 0`, contributing -1!
        if tri_sign * o3 > 0 {
            winding += tri_sign as i32;
        }
    }
    winding
}

// ============================================================================
// 5. BVH-LOCALIZED EXACT 3D MESH ARRANGEMENT BOOLEAN ENGINE
// ============================================================================

struct ArrArena {
    pts: Vec<ExactPoint3D>,
    int_map: HashMap<[i64; 3], usize>,
    rat_map: HashMap<[ExactRat; 3], usize>,
    lpi_cache: HashMap<(usize, usize, PlaneKey), usize>,
}

impl ArrArena {
    fn with_capacity(cap: usize) -> Self {
        Self {
            pts: Vec::with_capacity(cap),
            int_map: HashMap::with_capacity(cap),
            rat_map: HashMap::with_capacity(cap / 2 + 8),
            lpi_cache: HashMap::with_capacity(cap),
        }
    }

    fn intern(&mut self, pt: ExactPoint3D) -> usize {
        if pt.is_int {
            if let Some(&id) = self.int_map.get(&pt.int_coords) {
                return id;
            }
            let id = self.pts.len();
            self.int_map.insert(pt.int_coords, id);
            self.pts.push(pt);
            return id;
        }
        let key = pt.key();
        if let Some(&id) = self.rat_map.get(&key) {
            return id;
        }
        let id = self.pts.len();
        self.pts.push(pt);
        self.rat_map.insert(key, id);
        id
    }

    fn intern_int(&mut self, p: [i64; 3]) -> usize {
        if let Some(&id) = self.int_map.get(&p) {
            return id;
        }
        let id = self.pts.len();
        self.int_map.insert(p, id);
        self.pts.push(ExactPoint3D::from_int(p));
        id
    }

    /// Exact Line-Plane Intersection (LPI) of original integer edge `(u, v)` with `plane`.
    /// Cached by `(min(u,v), max(u,v), plane.key)` and globally deduplicated by exact rational 3D coords.
    fn intersect_int_edge_plane(&mut self, u: usize, v: usize, plane: &TriPlane) -> usize {
        let key = (u.min(v), u.max(v), plane.key);
        if let Some(&id) = self.lpi_cache.get(&key) {
            return id;
        }
        let pu = self.pts[u].int_coords;
        let pv = self.pts[v].int_coords;
        let n = plane.key.n;
        let d = plane.key.d;

        let du = d - (n[0] * (pu[0] as i128) + n[1] * (pu[1] as i128) + n[2] * (pu[2] as i128));
        let dv_u = n[0] * (pv[0] as i128 - pu[0] as i128)
            + n[1] * (pv[1] as i128 - pu[1] as i128)
            + n[2] * (pv[2] as i128 - pu[2] as i128);
        debug_assert!(dv_u != 0);

        let t = ExactRat::from_i128_ratio(du, dv_u);
        let x = ExactRat::from_i64(pu[0]).add(&t.mul(&ExactRat::from_i128_ratio(
            pv[0] as i128 - pu[0] as i128,
            1,
        )));
        let y = ExactRat::from_i64(pu[1]).add(&t.mul(&ExactRat::from_i128_ratio(
            pv[1] as i128 - pu[1] as i128,
            1,
        )));
        let z = ExactRat::from_i64(pu[2]).add(&t.mul(&ExactRat::from_i128_ratio(
            pv[2] as i128 - pu[2] as i128,
            1,
        )));

        let id = self.intern(ExactPoint3D::from_rats(x, y, z));
        self.lpi_cache.insert(key, id);
        id
    }

    /// Exact 2D intersection of segments `(a, b)` and `(c, d)` on `plane`'s `(u, v)` projection,
    /// lifted back onto `plane`'s exact 3D plane equation and globally interned!
    fn intersect_segs_on_plane(
        &mut self,
        a: usize,
        b: usize,
        c: usize,
        d: usize,
        plane: &TriPlane,
    ) -> Option<usize> {
        let u = plane.u_axis;
        let v = plane.v_axis;
        let (ax, ay) = (self.pts[a].coords[u].clone(), self.pts[a].coords[v].clone());
        let (bx, by) = (self.pts[b].coords[u].clone(), self.pts[b].coords[v].clone());
        let (cx, cy) = (self.pts[c].coords[u].clone(), self.pts[c].coords[v].clone());
        let (dx, dy) = (self.pts[d].coords[u].clone(), self.pts[d].coords[v].clone());

        let r_x = bx.sub(&ax);
        let r_y = by.sub(&ay);
        let s_x = dx.sub(&cx);
        let s_y = dy.sub(&cy);

        let denom = r_x.mul(&s_y).sub(&r_y.mul(&s_x));
        if denom.is_zero() {
            return None;
        }
        let ca_x = cx.sub(&ax);
        let ca_y = cy.sub(&ay);
        let t_num = ca_x.mul(&s_y).sub(&ca_y.mul(&s_x));
        let t = t_num.div(&denom);

        let ix = ax.add(&t.mul(&r_x));
        let iy = ay.add(&t.mul(&r_y));
        let pt3 = plane.lift_2d_to_3d(ix, iy);
        Some(self.intern(pt3))
    }

    /// Exact centroid `(a + b + c) / 3` in $\mathbb{Q}^3$.
    fn tri_centroid(&self, a: usize, b: usize, c: usize) -> ExactPoint3D {
        let pa = &self.pts[a];
        let pb = &self.pts[b];
        let pc = &self.pts[c];
        if pa.is_int && pb.is_int && pc.is_int {
            return ExactPoint3D::from_rats(
                ExactRat::from_i128_ratio(
                    pa.int_coords[0] as i128 + pb.int_coords[0] as i128 + pc.int_coords[0] as i128,
                    3,
                ),
                ExactRat::from_i128_ratio(
                    pa.int_coords[1] as i128 + pb.int_coords[1] as i128 + pc.int_coords[1] as i128,
                    3,
                ),
                ExactRat::from_i128_ratio(
                    pa.int_coords[2] as i128 + pb.int_coords[2] as i128 + pc.int_coords[2] as i128,
                    3,
                ),
            );
        }
        let three = ExactRat::from_i64(3);
        let x = pa.coords[0].add(&pb.coords[0]).add(&pc.coords[0]).div(&three);
        let y = pa.coords[1].add(&pb.coords[1]).add(&pc.coords[1]).div(&three);
        let z = pa.coords[2].add(&pb.coords[2]).add(&pc.coords[2]).div(&three);
        ExactPoint3D::from_rats(x, y, z)
    }
}

/// Active triangle being subdivided during a 3D boolean.
struct ActiveFace {
    mesh_id: u8, // 0 = A, 1 = B
    tri_idx: usize,
    v: [usize; 3],
    tag: u8,
    plane: TriPlane,
    segs: Vec<(usize, usize)>,
    pts: Vec<usize>,
    /// Indices of coplanar candidate triangles in the OTHER mesh (by original `tri_idx`).
    coplanar_other: Vec<usize>,
}

/// Compare two points `a`, `b` along coordinate axis `axis` using exact `ExactRat` comparison.
#[inline]
fn cmp_pts_axis(arena: &ArrArena, a: usize, b: usize, axis: usize) -> Ordering {
    if a == b {
        return Ordering::Equal;
    }
    let da = arena.pts[a].approx[axis];
    let db = arena.pts[b].approx[axis];
    let diff = da - db;
    let mag = da.abs() + db.abs() + 1.0;
    if diff.abs() > 1e-10 * mag {
        return if diff < 0.0 {
            Ordering::Less
        } else {
            Ordering::Greater
        };
    }
    arena.pts[a].coords[axis].cmp_exact(&arena.pts[b].coords[axis])
}

/// Check if point `p` (already known collinear with `a` and `b`) lies strictly between `a` and `b` in 2D `(u, v)`.
#[inline]
fn point_strictly_between_2d(
    arena: &ArrArena,
    a: usize,
    b: usize,
    p: usize,
    u: usize,
    v: usize,
) -> bool {
    if p == a || p == b {
        return false;
    }
    let du = (arena.pts[b].approx[u] - arena.pts[a].approx[u]).abs();
    let dv = (arena.pts[b].approx[v] - arena.pts[a].approx[v]).abs();
    let axis = if du >= dv { u } else { v };
    let c_ab = cmp_pts_axis(arena, a, b, axis);
    match c_ab {
        Ordering::Less => {
            cmp_pts_axis(arena, a, p, axis) == Ordering::Less
                && cmp_pts_axis(arena, p, b, axis) == Ordering::Less
        }
        Ordering::Greater => {
            cmp_pts_axis(arena, b, p, axis) == Ordering::Less
                && cmp_pts_axis(arena, p, a, axis) == Ordering::Less
        }
        Ordering::Equal => false,
    }
}

/// Check if 2D point `p` lies inside or on boundary of CCW triangle `(t0, t1, t2)` on `(u, v)`.
#[inline]
fn point_in_or_on_tri_2d(
    arena: &ArrArena,
    t0: usize,
    t1: usize,
    t2: usize,
    p: usize,
    u: usize,
    v: usize,
) -> bool {
    orient2d_sign(&arena.pts[t0], &arena.pts[t1], &arena.pts[p], u, v) >= 0
        && orient2d_sign(&arena.pts[t1], &arena.pts[t2], &arena.pts[p], u, v) >= 0
        && orient2d_sign(&arena.pts[t2], &arena.pts[t0], &arena.pts[p], u, v) >= 0
}

/// Check if 2D point `q` lies strictly inside triangle `(a, b, c)` (any orientation) on `(u, v)`.
fn point_strictly_in_tri_2d_pt(
    a: &ExactPoint3D,
    b: &ExactPoint3D,
    c: &ExactPoint3D,
    q: &ExactPoint3D,
    u: usize,
    v: usize,
) -> bool {
    let s = orient2d_sign(a, b, c, u, v);
    if s == 0 {
        return false;
    }
    orient2d_sign(a, b, q, u, v) == s
        && orient2d_sign(b, c, q, u, v) == s
        && orient2d_sign(c, a, q, u, v) == s
}

/// Clip segment `[p0, p1]` to CCW triangle `(t0, t1, t2)` on `plane`'s `(u, v)` projection.
/// Returns `None` if disjoint, `Some((q, q))` for single-point touch, `Some((q0, q1))` for segment.
fn clip_seg_to_ccw_tri_2d(
    arena: &mut ArrArena,
    mut p0: usize,
    mut p1: usize,
    tri: [usize; 3],
    plane: &TriPlane,
) -> Option<(usize, usize)> {
    let u = plane.u_axis;
    let v = plane.v_axis;
    let edges = [(tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])];

    for (ea, eb) in edges {
        let s0 = orient2d_sign(&arena.pts[ea], &arena.pts[eb], &arena.pts[p0], u, v);
        let s1 = orient2d_sign(&arena.pts[ea], &arena.pts[eb], &arena.pts[p1], u, v);
        if s0 < 0 && s1 < 0 {
            return None;
        }
        if s0 >= 0 && s1 >= 0 {
            continue;
        }
        // Segment crosses edge line (ea, eb)
        let ix = arena.intersect_segs_on_plane(p0, p1, ea, eb, plane)?;
        if s0 < 0 {
            p0 = ix;
        } else {
            p1 = ix;
        }
    }
    Some((p0, p1))
}

/// Compute exact triangle-triangle intersection between `fa` (in A) and `fb` (in B),
/// populating constraint segments and points on both faces. Returns `true` if coplanar.
fn intersect_active_pair(
    arena: &mut ArrArena,
    fa: &mut ActiveFace,
    fb: &mut ActiveFace,
) -> bool {
    // 1. Exact coplanarity check via canonical integer PlaneKey!
    if fa.plane.key == fb.plane.key {
        // Clip each edge of B against A, and each edge of A against B
        let pa = fa.plane;
        let pb = fb.plane;
        let va = fa.v;
        let vb = fb.v;

        let mut any_overlap = false;
        for &(e0, e1) in &[(vb[0], vb[1]), (vb[1], vb[2]), (vb[2], vb[0])] {
            if let Some((q0, q1)) = clip_seg_to_ccw_tri_2d(arena, e0, e1, va, &pa) {
                any_overlap = true;
                if q0 == q1 {
                    fa.pts.push(q0);
                } else {
                    fa.segs.push((q0, q1));
                }
            }
        }
        for &v_b in &vb {
            if point_in_or_on_tri_2d(arena, va[0], va[1], va[2], v_b, pa.u_axis, pa.v_axis) {
                any_overlap = true;
                fa.pts.push(v_b);
            }
        }

        for &(e0, e1) in &[(va[0], va[1]), (va[1], va[2]), (va[2], va[0])] {
            if let Some((q0, q1)) = clip_seg_to_ccw_tri_2d(arena, e0, e1, vb, &pb) {
                any_overlap = true;
                if q0 == q1 {
                    fb.pts.push(q0);
                } else {
                    fb.segs.push((q0, q1));
                }
            }
        }
        for &v_a in &va {
            if point_in_or_on_tri_2d(arena, vb[0], vb[1], vb[2], v_a, pb.u_axis, pb.v_axis) {
                any_overlap = true;
                fb.pts.push(v_a);
            }
        }

        if any_overlap {
            fa.coplanar_other.push(fb.tri_idx);
            fb.coplanar_other.push(fa.tri_idx);
        }
        return true;
    }

    // 2. Non-coplanar: exact Shewchuk orient3d tests on original integer vertices!
    let a0 = arena.pts[fa.v[0]].int_coords;
    let a1 = arena.pts[fa.v[1]].int_coords;
    let a2 = arena.pts[fa.v[2]].int_coords;
    let b0 = arena.pts[fb.v[0]].int_coords;
    let b1 = arena.pts[fb.v[1]].int_coords;
    let b2 = arena.pts[fb.v[2]].int_coords;

    let sb = [
        orient3d_int_sign(a0, a1, a2, b0),
        orient3d_int_sign(a0, a1, a2, b1),
        orient3d_int_sign(a0, a1, a2, b2),
    ];
    if (sb[0] > 0 && sb[1] > 0 && sb[2] > 0) || (sb[0] < 0 && sb[1] < 0 && sb[2] < 0) {
        return false;
    }

    let sa = [
        orient3d_int_sign(b0, b1, b2, a0),
        orient3d_int_sign(b0, b1, b2, a1),
        orient3d_int_sign(b0, b1, b2, a2),
    ];
    if (sa[0] > 0 && sa[1] > 0 && sa[2] > 0) || (sa[0] < 0 && sa[1] < 0 && sa[2] < 0) {
        return false;
    }

    // Compute exact intersection intervals A ∩ Plane(B) and B ∩ Plane(A) on line L = Plane(A) ∩ Plane(B)
    let mut pts_a = [0usize; 3];
    let mut na = 0usize;
    for i in 0..3 {
        if sa[i] == 0 {
            let vid = fa.v[i];
            if !pts_a[..na].contains(&vid) {
                pts_a[na] = vid;
                na += 1;
            }
        }
        let j = (i + 1) % 3;
        if sa[i] * sa[j] < 0 {
            let vid = arena.intersect_int_edge_plane(fa.v[i], fa.v[j], &fb.plane);
            if !pts_a[..na].contains(&vid) {
                pts_a[na] = vid;
                na += 1;
            }
        }
    }
    if na == 0 {
        return false;
    }

    let mut pts_b = [0usize; 3];
    let mut nb = 0usize;
    for i in 0..3 {
        if sb[i] == 0 {
            let vid = fb.v[i];
            if !pts_b[..nb].contains(&vid) {
                pts_b[nb] = vid;
                nb += 1;
            }
        }
        let j = (i + 1) % 3;
        if sb[i] * sb[j] < 0 {
            let vid = arena.intersect_int_edge_plane(fb.v[i], fb.v[j], &fa.plane);
            if !pts_b[..nb].contains(&vid) {
                pts_b[nb] = vid;
                nb += 1;
            }
        }
    }
    if nb == 0 {
        return false;
    }

    // Direction of line L = N_A × N_B -> pick dominant axis for exact total order along L
    let na_v = fa.plane.key.n;
    let nb_v = fb.plane.key.n;
    // Use f64 only to pick which coordinate axis is largest (always safe since planes aren't parallel!)
    let dx = ((na_v[1] as f64) * (nb_v[2] as f64) - (na_v[2] as f64) * (nb_v[1] as f64)).abs();
    let dy = ((na_v[2] as f64) * (nb_v[0] as f64) - (na_v[0] as f64) * (nb_v[2] as f64)).abs();
    let dz = ((na_v[0] as f64) * (nb_v[1] as f64) - (na_v[1] as f64) * (nb_v[0] as f64)).abs();
    let axis = if dx >= dy && dx >= dz {
        0
    } else if dy >= dz {
        1
    } else {
        2
    };

    let (a_lo, a_hi) = if na == 1 {
        (pts_a[0], pts_a[0])
    } else if cmp_pts_axis(arena, pts_a[0], pts_a[1], axis) != Ordering::Greater {
        (pts_a[0], pts_a[1])
    } else {
        (pts_a[1], pts_a[0])
    };

    let (b_lo, b_hi) = if nb == 1 {
        (pts_b[0], pts_b[0])
    } else if cmp_pts_axis(arena, pts_b[0], pts_b[1], axis) != Ordering::Greater {
        (pts_b[0], pts_b[1])
    } else {
        (pts_b[1], pts_b[0])
    };

    let lo = if cmp_pts_axis(arena, a_lo, b_lo, axis) != Ordering::Less {
        a_lo
    } else {
        b_lo
    };
    let hi = if cmp_pts_axis(arena, a_hi, b_hi, axis) != Ordering::Greater {
        a_hi
    } else {
        b_hi
    };

    match cmp_pts_axis(arena, lo, hi, axis) {
        Ordering::Greater => {}
        Ordering::Equal => {
            // Exact single-point intersection (vertex/edge/face touch)
            fa.pts.push(lo);
            fb.pts.push(lo);
        }
        Ordering::Less => {
            // Exact non-degenerate intersection segment
            fa.segs.push((lo, hi));
            fb.segs.push((lo, hi));
        }
    }

    false
}

/// Normalize unordered segment key `(min, max)`.
#[inline]
fn seg_key(a: usize, b: usize) -> (usize, usize) {
    if a < b {
        (a, b)
    } else {
        (b, a)
    }
}

/// Split all crossing/overlapping segments on each active face, synchronize split points
/// globally across shared edges & shared intersection segments, and return elementary
/// non-crossing constraint edges and vertex list per active face.
fn resolve_face_constraints(
    arena: &mut ArrArena,
    faces: &mut [ActiveFace],
) -> Vec<(Vec<usize>, Vec<(usize, usize)>)> {
    // Initialize every active face's segments with its 3 boundary edges + deduplicated constraints,
    // and map every original shared segment `(min, max)` -> all face indices that contain it!
    let mut seg_to_faces: HashMap<(usize, usize), Vec<usize>> = HashMap::new();
    let mut face_orig_segs: Vec<Vec<(usize, usize)>> = Vec::with_capacity(faces.len());

    for (fi, f) in faces.iter_mut().enumerate() {
        let mut uniq: HashSet<(usize, usize)> = HashSet::with_capacity(f.segs.len() + 3);
        let mut clean = Vec::with_capacity(f.segs.len() + 3);
        for &(a, b) in &[
            (f.v[0], f.v[1]),
            (f.v[1], f.v[2]),
            (f.v[2], f.v[0]),
        ] {
            if a != b && uniq.insert(seg_key(a, b)) {
                clean.push(seg_key(a, b));
            }
        }
        for &(a, b) in &f.segs {
            if a != b && uniq.insert(seg_key(a, b)) {
                clean.push(seg_key(a, b));
            }
        }
        for &s in &clean {
            seg_to_faces.entry(s).or_default().push(fi);
        }
        face_orig_segs.push(clean.clone());
        f.segs = clean;
    }

    // Track which vertices are already in `f.pts` for fast dedup
    let mut face_pt_sets: Vec<HashSet<usize>> = faces
        .iter()
        .map(|f| {
            let mut s: HashSet<usize> = f.pts.iter().copied().collect();
            for &v in &f.v {
                s.insert(v);
            }
            for &(a, b) in &f.segs {
                s.insert(a);
                s.insert(b);
            }
            s
        })
        .collect();

    // Collect ONLY real intersection / constraint vertices (NOT unused temporary LPI points
    // left in `arena.pts`, and NOT unrelated original corners outside `A ∩ B`!).
    let mut real_isect_set: HashSet<usize> = HashSet::new();
    for f in faces.iter() {
        for &p in &f.pts {
            real_isect_set.insert(p);
        }
        // `f.segs` currently holds the 3 boundary edges followed by intersection segments
        for &(a, b) in &f.segs {
            let is_orig_tri_edge = (a == f.v[0] || a == f.v[1] || a == f.v[2])
                && (b == f.v[0] || b == f.v[1] || b == f.v[2]);
            if !is_orig_tri_edge {
                real_isect_set.insert(a);
                real_isect_set.insert(b);
            }
        }
    }

    // Precompute face 3D AABBs (with 1e-3 pad) for fast spatial filtering of `real_isect_pts`
    let face_aabbs: Vec<([f64; 3], [f64; 3])> = faces
        .iter()
        .map(|f| {
            let p0 = arena.pts[f.v[0]].approx;
            let p1 = arena.pts[f.v[1]].approx;
            let p2 = arena.pts[f.v[2]].approx;
            (
                [
                    p0[0].min(p1[0]).min(p2[0]) - 1e-3,
                    p0[1].min(p1[1]).min(p2[1]) - 1e-3,
                    p0[2].min(p1[2]).min(p2[2]) - 1e-3,
                ],
                [
                    p0[0].max(p1[0]).max(p2[0]) + 1e-3,
                    p0[1].max(p1[1]).max(p2[1]) + 1e-3,
                    p0[2].max(p1[2]).max(p2[2]) + 1e-3,
                ],
            )
        })
        .collect();

    // Fixed-point synchronization across all active faces (guarantees 100% identical
    // edge chains on every shared mesh edge and every shared intersection segment!)
    let mut face_pts_cand: Vec<usize> = Vec::with_capacity(64);
    for _pass in 0..8 {
        let mut added_any = false;
        let mut pending_pts: Vec<(usize, usize)> = Vec::new(); // (target_face, vertex_id)
        let real_isect_pts: Vec<usize> = real_isect_set.iter().copied().collect();

        for fi in 0..faces.len() {
            let u = faces[fi].plane.u_axis;
            let v = faces[fi].plane.v_axis;
            let plane = faces[fi].plane;

            let m = faces[fi].segs.len();
            let mut local_splits: Vec<Vec<usize>> = vec![Vec::new(); m];

            // Pairwise segment-segment intersection on face `fi`
            // (Skip when m <= 3: a triangle's 3 boundary edges never cross in their interiors!)
            if m > 3 {
            for i in 0..m {
                let (a, b) = faces[fi].segs[i];
                let a_min_u = arena.pts[a].approx[u].min(arena.pts[b].approx[u]) - 1e-4;
                let a_max_u = arena.pts[a].approx[u].max(arena.pts[b].approx[u]) + 1e-4;
                let a_min_v = arena.pts[a].approx[v].min(arena.pts[b].approx[v]) - 1e-4;
                let a_max_v = arena.pts[a].approx[v].max(arena.pts[b].approx[v]) + 1e-4;

                for j in (i + 1)..m {
                    let (c, d) = faces[fi].segs[j];
                    let c_min_u = arena.pts[c].approx[u].min(arena.pts[d].approx[u]);
                    let c_max_u = arena.pts[c].approx[u].max(arena.pts[d].approx[u]);
                    if c_max_u < a_min_u || c_min_u > a_max_u {
                        continue;
                    }
                    let c_min_v = arena.pts[c].approx[v].min(arena.pts[d].approx[v]);
                    let c_max_v = arena.pts[c].approx[v].max(arena.pts[d].approx[v]);
                    if c_max_v < a_min_v || c_min_v > a_max_v {
                        continue;
                    }

                    let shares_end = a == c || a == d || b == c || b == d;
                    let o1 = orient2d_sign(&arena.pts[a], &arena.pts[b], &arena.pts[c], u, v);
                    let o2 = orient2d_sign(&arena.pts[a], &arena.pts[b], &arena.pts[d], u, v);
                    let o3 = orient2d_sign(&arena.pts[c], &arena.pts[d], &arena.pts[a], u, v);
                    let o4 = orient2d_sign(&arena.pts[c], &arena.pts[d], &arena.pts[b], u, v);

                    if !shares_end && o1 * o2 < 0 && o3 * o4 < 0 {
                        if let Some(x_id) = arena.intersect_segs_on_plane(a, b, c, d, &plane) {
                            if x_id != a && x_id != b && !local_splits[i].contains(&x_id) {
                                local_splits[i].push(x_id);
                                added_any = true;
                            }
                            if x_id != c && x_id != d && !local_splits[j].contains(&x_id) {
                                local_splits[j].push(x_id);
                                added_any = true;
                            }
                            real_isect_set.insert(x_id);
                            if face_pt_sets[fi].insert(x_id) {
                                faces[fi].pts.push(x_id);
                            }
                        }
                        continue;
                    }

                    if o1 == 0 && point_strictly_between_2d(arena, a, b, c, u, v) {
                        if !local_splits[i].contains(&c) {
                            local_splits[i].push(c);
                            real_isect_set.insert(c);
                            added_any = true;
                        }
                    }
                    if o2 == 0 && point_strictly_between_2d(arena, a, b, d, u, v) {
                        if !local_splits[i].contains(&d) {
                            local_splits[i].push(d);
                            real_isect_set.insert(d);
                            added_any = true;
                        }
                    }
                    if o3 == 0 && point_strictly_between_2d(arena, c, d, a, u, v) {
                        if !local_splits[j].contains(&a) {
                            local_splits[j].push(a);
                            real_isect_set.insert(a);
                            added_any = true;
                        }
                    }
                    if o4 == 0 && point_strictly_between_2d(arena, c, d, b, u, v) {
                        if !local_splits[j].contains(&b) {
                            local_splits[j].push(b);
                            real_isect_set.insert(b);
                            added_any = true;
                        }
                    }
                }
            }
            }

            // Filter `real_isect_pts` once against face `fi`'s 3D AABB before testing segments!
            let (fmin, fmax) = face_aabbs[fi];
            face_pts_cand.clear();
            for &p in &real_isect_pts {
                let pp = arena.pts[p].approx;
                if pp[0] >= fmin[0]
                    && pp[0] <= fmax[0]
                    && pp[1] >= fmin[1]
                    && pp[1] <= fmax[1]
                    && pp[2] >= fmin[2]
                    && pp[2] <= fmax[2]
                {
                    face_pts_cand.push(p);
                }
            }
            if !face_pts_cand.is_empty() {
                let d_axis = plane.drop_axis;
                for (si, &(a, b)) in faces[fi].segs.iter().enumerate() {
                    let pa = arena.pts[a].approx;
                    let pb = arena.pts[b].approx;
                    let min_x = pa[0].min(pb[0]) - 1e-3;
                    let max_x = pa[0].max(pb[0]) + 1e-3;
                    let min_y = pa[1].min(pb[1]) - 1e-3;
                    let max_y = pa[1].max(pb[1]) + 1e-3;
                    let min_z = pa[2].min(pb[2]) - 1e-3;
                    let max_z = pa[2].max(pb[2]) + 1e-3;
                    for &p in &face_pts_cand {
                        if p == a || p == b {
                            continue;
                        }
                        let pp = arena.pts[p].approx;
                        if pp[0] < min_x
                            || pp[0] > max_x
                            || pp[1] < min_y
                            || pp[1] > max_y
                            || pp[2] < min_z
                            || pp[2] > max_z
                        {
                            continue;
                        }
                        if orient2d_sign(&arena.pts[a], &arena.pts[b], &arena.pts[p], u, v) == 0
                            && orient2d_sign(&arena.pts[a], &arena.pts[b], &arena.pts[p], u, d_axis) == 0
                            && orient2d_sign(&arena.pts[a], &arena.pts[b], &arena.pts[p], v, d_axis) == 0
                            && point_strictly_between_2d(arena, a, b, p, u, v)
                            && !local_splits[si].contains(&p)
                        {
                            local_splits[si].push(p);
                            if face_pt_sets[fi].insert(p) {
                                faces[fi].pts.push(p);
                            }
                            added_any = true;
                        }
                    }
                }
            }

            // Subdivide current segments of `fi` at all discovered split points
            let mut new_segs: Vec<(usize, usize)> = Vec::with_capacity(faces[fi].segs.len());
            let mut new_uniq: HashSet<(usize, usize)> = HashSet::with_capacity(faces[fi].segs.len());
            let mut newly_created_splits: Vec<usize> = Vec::new();

            for (si, &(a, b)) in faces[fi].segs.iter().enumerate() {
                if local_splits[si].is_empty() {
                    if new_uniq.insert((a, b)) {
                        new_segs.push((a, b));
                    }
                    continue;
                }
                for &sp in &local_splits[si] {
                    newly_created_splits.push(sp);
                }
                let du = (arena.pts[b].approx[u] - arena.pts[a].approx[u]).abs();
                let dv = (arena.pts[b].approx[v] - arena.pts[a].approx[v]).abs();
                let sort_axis = if du >= dv { u } else { v };
                let asc = cmp_pts_axis(arena, a, b, sort_axis) != Ordering::Greater;
                local_splits[si].sort_by(|&p, &q| {
                    let c = cmp_pts_axis(arena, p, q, sort_axis);
                    if asc { c } else { c.reverse() }
                });
                local_splits[si].dedup();

                let mut prev = a;
                for &sp in &local_splits[si] {
                    if prev != sp {
                        let k = seg_key(prev, sp);
                        if new_uniq.insert(k) {
                            new_segs.push(k);
                        }
                    }
                    prev = sp;
                }
                if prev != b {
                    let k = seg_key(prev, b);
                    if new_uniq.insert(k) {
                        new_segs.push(k);
                    }
                }
            }
            faces[fi].segs = new_segs;

            // Propagate any split point lying on an original shared segment of `fi`
            // to EVERY OTHER face that shares that original segment!
            if !newly_created_splits.is_empty() {
                newly_created_splits.sort_unstable();
                newly_created_splits.dedup();
                for &sp in &newly_created_splits {
                    for &orig in &face_orig_segs[fi] {
                        let (oa, ob) = orig;
                        if sp != oa
                            && sp != ob
                            && orient2d_sign(&arena.pts[oa], &arena.pts[ob], &arena.pts[sp], u, v) == 0
                            && point_strictly_between_2d(arena, oa, ob, sp, u, v)
                        {
                            if let Some(sharers) = seg_to_faces.get(&orig) {
                                for &other_fi in sharers {
                                    if other_fi != fi && !face_pt_sets[other_fi].contains(&sp) {
                                        pending_pts.push((other_fi, sp));
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // Apply propagated split points to neighbor faces
        for (target_fi, sp) in pending_pts {
            if face_pt_sets[target_fi].insert(sp) {
                faces[target_fi].pts.push(sp);
                added_any = true;
            }
        }

        if !added_any {
            break;
        }
    }

    // Build final (unique vertices, unique elementary constraint edges) per active face
    let mut out = Vec::with_capacity(faces.len());
    for (fi, f) in faces.iter().enumerate() {
        let mut verts: Vec<usize> = face_pt_sets[fi].iter().copied().collect();
        verts.sort_unstable();
        out.push((verts, f.segs.clone()));
    }
    out
}

/// Exact constrained triangulation of a single triangle `(v0, v1, v2)` (CCW in `(u, v)`)
/// respecting every vertex in `verts` and every non-crossing elementary edge in `edges`.
fn triangulate_face_exact(
    arena: &ArrArena,
    tri: [usize; 3],
    plane: &TriPlane,
    verts: &[usize],
    edges: &[(usize, usize)],
) -> Vec<[usize; 3]> {
    let u = plane.u_axis;
    let v = plane.v_axis;

    // Fast path: untouched single triangle (no internal vertices or split edges)
    if verts.len() <= 3 && edges.len() <= 3 {
        return vec![tri];
    }

    let mut tris: Vec<[usize; 3]> = Vec::with_capacity(verts.len() * 2);
    tris.push(tri);

    // Step 1: Insert every vertex (other than the 3 original triangle corners)
    for &p in verts {
        if p == tri[0] || p == tri[1] || p == tri[2] {
            continue;
        }
        // Check if already inserted
        if tris.iter().any(|t| t[0] == p || t[1] == p || t[2] == p) {
            continue;
        }

        // Locate containing triangle or edge
        let mut found_edge: Option<(usize, usize)> = None;
        let mut found_inside: Option<usize> = None;

        for (ti, &[a, b, c]) in tris.iter().enumerate() {
            let s0 = orient2d_sign(&arena.pts[a], &arena.pts[b], &arena.pts[p], u, v);
            if s0 < 0 {
                continue;
            }
            let s1 = orient2d_sign(&arena.pts[b], &arena.pts[c], &arena.pts[p], u, v);
            if s1 < 0 {
                continue;
            }
            let s2 = orient2d_sign(&arena.pts[c], &arena.pts[a], &arena.pts[p], u, v);
            if s2 < 0 {
                continue;
            }
            if s0 == 0 {
                found_edge = Some((a, b));
                break;
            } else if s1 == 0 {
                found_edge = Some((b, c));
                break;
            } else if s2 == 0 {
                found_edge = Some((c, a));
                break;
            } else {
                found_inside = Some(ti);
                break;
            }
        }

        if let Some((ea, eb)) = found_edge {
            // Split ALL triangles containing undirected edge {ea, eb} (1 on boundary, 2 in interior)
            let k = seg_key(ea, eb);
            let mut next_tris = Vec::with_capacity(tris.len() + 2);
            for t in tris.drain(..) {
                let [a, b, c] = t;
                if seg_key(a, b) == k {
                    next_tris.push([a, p, c]);
                    next_tris.push([p, b, c]);
                } else if seg_key(b, c) == k {
                    next_tris.push([b, p, a]);
                    next_tris.push([p, c, a]);
                } else if seg_key(c, a) == k {
                    next_tris.push([c, p, b]);
                    next_tris.push([p, a, b]);
                } else {
                    next_tris.push(t);
                }
            }
            tris = next_tris;
        } else if let Some(ti) = found_inside {
            let [a, b, c] = tris.swap_remove(ti);
            tris.push([a, b, p]);
            tris.push([b, c, p]);
            tris.push([c, a, p]);
        }
    }

    // Step 2: Recover every constraint edge `(p, q)` via Sloan (1993) exact convex-quad edge flipping.
    // Every flip preserves exact vertex set, strict CCW orientation, and zero overlaps/holes!
    for &(p, q) in edges {
        if p == q {
            continue;
        }
        let target = seg_key(p, q);
        let already_exists = tris.iter().any(|&[a, b, c]| {
            seg_key(a, b) == target || seg_key(b, c) == target || seg_key(c, a) == target
        });
        if already_exists {
            continue;
        }

        // Collect all interior edges of `tris` properly crossed by open segment `(p, q)`
        let mut crossing_queue: VecDeque<(usize, usize)> = VecDeque::new();
        let mut in_queue: HashSet<(usize, usize)> = HashSet::new();
        for &[a, b, c] in &tris {
            for &(e0, e1) in &[(a, b), (b, c), (c, a)] {
                if e0 == p || e0 == q || e1 == p || e1 == q {
                    continue;
                }
                let ek = seg_key(e0, e1);
                if in_queue.contains(&ek) {
                    continue;
                }
                let o1 = orient2d_sign(&arena.pts[p], &arena.pts[q], &arena.pts[e0], u, v);
                let o2 = orient2d_sign(&arena.pts[p], &arena.pts[q], &arena.pts[e1], u, v);
                if o1 * o2 >= 0 {
                    continue;
                }
                let o3 = orient2d_sign(&arena.pts[e0], &arena.pts[e1], &arena.pts[p], u, v);
                let o4 = orient2d_sign(&arena.pts[e0], &arena.pts[e1], &arena.pts[q], u, v);
                if o3 * o4 < 0 {
                    in_queue.insert(ek);
                    crossing_queue.push_back(ek);
                }
            }
        }

        let max_iters = crossing_queue.len() * crossing_queue.len() * 4 + 64;
        let mut iters = 0usize;
        while let Some(ek) = crossing_queue.pop_front() {
            in_queue.remove(&ek);
            iters += 1;
            if iters > max_iters {
                break;
            }
            let (ea, eb) = ek;

            // Find the two CCW triangles sharing undirected edge `{ea, eb}`:
            // `t_pos` has directed edge `ea -> eb` with opposite vertex `c` (LEFT of `ea -> eb`)
            // `t_neg` has directed edge `eb -> ea` with opposite vertex `d` (RIGHT of `ea -> eb`)
            let mut idx_pos: Option<(usize, usize)> = None;
            let mut idx_neg: Option<(usize, usize)> = None;
            for (ti, &[x, y, z]) in tris.iter().enumerate() {
                if x == ea && y == eb {
                    idx_pos = Some((ti, z));
                } else if y == ea && z == eb {
                    idx_pos = Some((ti, x));
                } else if z == ea && x == eb {
                    idx_pos = Some((ti, y));
                } else if x == eb && y == ea {
                    idx_neg = Some((ti, z));
                } else if y == eb && z == ea {
                    idx_neg = Some((ti, x));
                } else if z == eb && x == ea {
                    idx_neg = Some((ti, y));
                }
                if idx_pos.is_some() && idx_neg.is_some() {
                    break;
                }
            }

            let (Some((t_pos, c)), Some((t_neg, d))) = (idx_pos, idx_neg) else {
                continue;
            };

            // Quad `ea -> d -> eb -> c` is strictly convex iff both new triangles `[c, ea, d]` and `[d, eb, c]` are strictly CCW!
            let convex = orient2d_sign(&arena.pts[c], &arena.pts[ea], &arena.pts[d], u, v) > 0
                && orient2d_sign(&arena.pts[d], &arena.pts[eb], &arena.pts[c], u, v) > 0;
            if !convex {
                if in_queue.insert(ek) {
                    crossing_queue.push_back(ek);
                }
                continue;
            }

            // Perform exact convex quad flip `(ea, eb) -> (c, d)`!
            tris[t_pos] = [c, ea, d];
            tris[t_neg] = [d, eb, c];

            // If new diagonal `(c, d)` still properly crosses `(p, q)`, re-queue it!
            if c != p && c != q && d != p && d != q {
                let o1 = orient2d_sign(&arena.pts[p], &arena.pts[q], &arena.pts[c], u, v);
                let o2 = orient2d_sign(&arena.pts[p], &arena.pts[q], &arena.pts[d], u, v);
                if o1 * o2 < 0 {
                    let o3 = orient2d_sign(&arena.pts[c], &arena.pts[d], &arena.pts[p], u, v);
                    let o4 = orient2d_sign(&arena.pts[c], &arena.pts[d], &arena.pts[q], u, v);
                    if o3 * o4 < 0 {
                        let new_k = seg_key(c, d);
                        if in_queue.insert(new_k) {
                            crossing_queue.push_back(new_k);
                        }
                    }
                }
            }
        }
    }

    tris
}

/// Group untouched triangles of a solid into edge-connected components using flat sorted edges
/// (zero HashMap, zero ExactRat!) for O(components) winding-number classification.
fn classify_untouched_components(
    solid: &ExactSolid3D,
    other: &ExactSolid3D,
    is_active: &[bool],
    is_solid_a: bool,
    op: BoolOp,
    kept_out: &mut Vec<(usize, bool)>,
) {
    let n = solid.triangles.len();
    // Fast-path AABB rejection: any untouched triangle strictly outside `other.aabb` is
    // 100% GUARANTEED outside `other` (zero edge sorting, zero union-find, zero ray queries!).
    let keep_if_outside = match (is_solid_a, op) {
        (true, BoolOp::Subtract) | (true, BoolOp::Union) | (false, BoolOp::Union) => true,
        _ => false,
    };
    let mut untouched_ids: Vec<usize> = Vec::new();
    for i in 0..n {
        if is_active[i] {
            continue;
        }
        if !solid.tri_aabbs[i].intersects_closed(&other.aabb) {
            if keep_if_outside {
                kept_out.push((i, false));
            }
            continue;
        }
        untouched_ids.push(i);
    }
    let m = untouched_ids.len();
    if m == 0 {
        return;
    }

    // Build flat sorted list of `(undirected_edge_u64, local_tri_idx)` -> O(m log m) with zero heap churn
    let mut edge_list: Vec<(u64, u32)> = Vec::with_capacity(m * 3);
    for (local_idx, &ti) in untouched_ids.iter().enumerate() {
        let [a, b, c] = solid.triangles[ti].v;
        for (u, v) in [(a, b), (b, c), (c, a)] {
            let k = if u < v {
                ((u as u64) << 32) | (v as u64)
            } else {
                ((v as u64) << 32) | (u as u64)
            };
            edge_list.push((k, local_idx as u32));
        }
    }
    edge_list.sort_unstable_by_key(|&(k, _)| k);

    // Union-Find over untouched triangles sharing an edge
    let mut parent: Vec<u32> = (0..m as u32).collect();
    #[inline]
    fn uf_find(parent: &mut [u32], mut x: u32) -> u32 {
        while parent[x as usize] != x {
            parent[x as usize] = parent[parent[x as usize] as usize];
            x = parent[x as usize];
        }
        x
    }
    let mut i = 0usize;
    while i + 1 < edge_list.len() {
        if edge_list[i].0 == edge_list[i + 1].0 {
            let r0 = uf_find(&mut parent, edge_list[i].1);
            let r1 = uf_find(&mut parent, edge_list[i + 1].1);
            if r0 != r1 {
                parent[r1 as usize] = r0;
            }
        }
        i += 1;
    }

    // Classify ONE representative triangle per connected component
    let mut comp_decision: Vec<Option<(bool, bool)>> = vec![None; m];
    let mut cands = Vec::new();

    for local_idx in 0..m {
        let root = uf_find(&mut parent, local_idx as u32) as usize;
        let (keep, flip) = match comp_decision[root] {
            Some(d) => d,
            None => {
                let rep_tri = solid.triangles[untouched_ids[root]];
                let pa = solid.vertices[rep_tri.v[0] as usize];
                let pb = solid.vertices[rep_tri.v[1] as usize];
                let pc = solid.vertices[rep_tri.v[2] as usize];
                let q = ExactPoint3D::from_rats(
                    ExactRat::from_i128_ratio(pa[0] as i128 + pb[0] as i128 + pc[0] as i128, 3),
                    ExactRat::from_i128_ratio(pa[1] as i128 + pb[1] as i128 + pc[1] as i128, 3),
                    ExactRat::from_i128_ratio(pa[2] as i128 + pb[2] as i128 + pc[2] as i128, 3),
                );
                let inside_other = point_in_solid_winding(other, &q, &mut cands) > 0;
                let d = match (is_solid_a, op) {
                    (true, BoolOp::Subtract) => (!inside_other, false),
                    (true, BoolOp::Union) => (!inside_other, false),
                    (true, BoolOp::Intersect) => (inside_other, false),
                    (false, BoolOp::Subtract) => (inside_other, true),
                    (false, BoolOp::Union) => (!inside_other, false),
                    (false, BoolOp::Intersect) => (inside_other, false),
                };
                comp_decision[root] = Some(d);
                d
            }
        };
        if keep {
            kept_out.push((untouched_ids[local_idx], flip));
        }
    }
}

/// Core BVH-localized exact 3D mesh boolean engine.
fn exact_boolean_3d(a: &ExactSolid3D, b: &ExactSolid3D, op: BoolOp) -> (ExactSolid3D, BoolStats) {
    let mut stats = BoolStats::default();

    // Trivial empty / disjoint AABB fast-paths!
    if a.is_empty() {
        return match op {
            BoolOp::Subtract | BoolOp::Intersect => (ExactSolid3D::empty(), stats),
            BoolOp::Union => {
                stats.untouched_b = b.triangles.len();
                stats.output_tris = b.triangles.len();
                (b.clone(), stats)
            }
        };
    }
    if b.is_empty() {
        return match op {
            BoolOp::Subtract | BoolOp::Union => {
                stats.untouched_a = a.triangles.len();
                stats.output_tris = a.triangles.len();
                (a.clone(), stats)
            }
            BoolOp::Intersect => (ExactSolid3D::empty(), stats),
        };
    }
    if !a.aabb.intersects_closed(&b.aabb) {
        return match op {
            BoolOp::Subtract => {
                stats.untouched_a = a.triangles.len();
                stats.output_tris = a.triangles.len();
                (a.clone(), stats)
            }
            BoolOp::Intersect => (ExactSolid3D::empty(), stats),
            BoolOp::Union => {
                stats.untouched_a = a.triangles.len();
                stats.untouched_b = b.triangles.len();
                let mut verts = a.vertices.clone();
                let offset = verts.len() as u32;
                verts.extend_from_slice(&b.vertices);
                let mut tris = a.triangles.clone();
                for t in &b.triangles {
                    tris.push(Tri3D {
                        v: [t.v[0] + offset, t.v[1] + offset, t.v[2] + offset],
                        tag: t.tag,
                    });
                }
                stats.output_tris = tris.len();
                (ExactSolid3D::from_indexed(verts, tris), stats)
            }
        };
    }

    // 1. Dual-tree BVH culling: collect all candidate triangle pairs with closed AABB overlap
    let mut pairs: Vec<(usize, usize)> = Vec::with_capacity(128);
    a.bvh
        .collect_overlapping_pairs(&a.tri_aabbs, &b.bvh, &b.tri_aabbs, &mut pairs);
    stats.candidate_pairs = pairs.len();

    let mut active_a = vec![false; a.triangles.len()];
    let mut active_b = vec![false; b.triangles.len()];
    for &(ta, tb) in &pairs {
        active_a[ta] = true;
        active_b[tb] = true;
    }

    // Build active face indices (sized ONLY to active triangles, NOT full untouched meshes!)
    let mut a_to_face: Vec<Option<usize>> = vec![None; a.triangles.len()];
    let mut b_to_face: Vec<Option<usize>> = vec![None; b.triangles.len()];
    let active_a_est = active_a.iter().filter(|&&x| x).count();
    let active_b_est = active_b.iter().filter(|&&x| x).count();
    let mut arena = ArrArena::with_capacity((active_a_est + active_b_est) * 4 + 16);
    let mut faces: Vec<ActiveFace> = Vec::with_capacity(active_a_est + active_b_est);

    for (ti, t) in a.triangles.iter().enumerate() {
        if !active_a[ti] {
            continue;
        }
        let p0 = a.vertices[t.v[0] as usize];
        let p1 = a.vertices[t.v[1] as usize];
        let p2 = a.vertices[t.v[2] as usize];
        let Some(plane) = TriPlane::from_int_tri(p0, p1, p2) else {
            active_a[ti] = false;
            continue;
        };
        let v0 = arena.intern_int(p0);
        let v1 = arena.intern_int(p1);
        let v2 = arena.intern_int(p2);
        let fid = faces.len();
        a_to_face[ti] = Some(fid);
        faces.push(ActiveFace {
            mesh_id: 0,
            tri_idx: ti,
            v: [v0, v1, v2],
            tag: t.tag,
            plane,
            segs: Vec::new(),
            pts: Vec::new(),
            coplanar_other: Vec::new(),
        });
    }
    stats.active_a = faces.len();
    stats.untouched_a = a.triangles.len() - stats.active_a;

    let b_face_start = faces.len();
    for (ti, t) in b.triangles.iter().enumerate() {
        if !active_b[ti] {
            continue;
        }
        let p0 = b.vertices[t.v[0] as usize];
        let p1 = b.vertices[t.v[1] as usize];
        let p2 = b.vertices[t.v[2] as usize];
        let Some(plane) = TriPlane::from_int_tri(p0, p1, p2) else {
            active_b[ti] = false;
            continue;
        };
        let v0 = arena.intern_int(p0);
        let v1 = arena.intern_int(p1);
        let v2 = arena.intern_int(p2);
        let fid = faces.len();
        b_to_face[ti] = Some(fid);
        faces.push(ActiveFace {
            mesh_id: 1,
            tri_idx: ti,
            v: [v0, v1, v2],
            tag: t.tag,
            plane,
            segs: Vec::new(),
            pts: Vec::new(),
            coplanar_other: Vec::new(),
        });
    }
    stats.active_b = faces.len() - b_face_start;
    stats.untouched_b = b.triangles.len() - stats.active_b;

    // 2. Exact triangle-triangle intersections on candidate BVH pairs
    for &(ta, tb) in &pairs {
        let (Some(fa_idx), Some(fb_idx)) = (a_to_face[ta], b_to_face[tb]) else {
            continue;
        };
        debug_assert!(fa_idx < b_face_start && fb_idx >= b_face_start);
        let (left, right) = faces.split_at_mut(b_face_start);
        let fa = &mut left[fa_idx];
        let fb = &mut right[fb_idx - b_face_start];
        if intersect_active_pair(&mut arena, fa, fb) {
            stats.coplanar_pairs += 1;
        }
    }

    // 3. Per-face 2D segment splitting + global shared-edge split synchronization
    let face_constraints = resolve_face_constraints(&mut arena, &mut faces);

    // 4. Constrained triangulation + exact inside/outside & coplanar classification
    let mut kept_untouched_a: Vec<(usize, bool)> = Vec::with_capacity(stats.untouched_a);
    let mut kept_untouched_b: Vec<(usize, bool)> = Vec::with_capacity(stats.untouched_b);
    classify_untouched_components(a, b, &active_a, true, op, &mut kept_untouched_a);
    classify_untouched_components(b, a, &active_b, false, op, &mut kept_untouched_b);

    let mut active_out_tris: Vec<([usize; 3], u8)> =
        Vec::with_capacity((stats.active_a + stats.active_b) * 4 + 16);

    let mut cands = Vec::new();
    for (fid, f) in faces.iter().enumerate() {
        let (ref verts, ref edges) = face_constraints[fid];
        let sub_tris = triangulate_face_exact(&arena, f.v, &f.plane, verts, edges);
        let is_a = f.mesh_id == 0;
        let other = if is_a { b } else { a };

        for st in sub_tris {
            let centroid = arena.tri_centroid(st[0], st[1], st[2]);

            // Check exact coplanar overlap with any coplanar triangle in `other`
            let mut coplanar_hit: Option<bool> = None; // Some(same_normal)
            for &other_ti in &f.coplanar_other {
                let ot = other.triangles[other_ti];
                let oa = ExactPoint3D::from_int(other.vertices[ot.v[0] as usize]);
                let ob = ExactPoint3D::from_int(other.vertices[ot.v[1] as usize]);
                let oc = ExactPoint3D::from_int(other.vertices[ot.v[2] as usize]);
                if point_strictly_in_tri_2d_pt(
                    &oa,
                    &ob,
                    &oc,
                    &centroid,
                    f.plane.u_axis,
                    f.plane.v_axis,
                ) {
                    if let Some(op_plane) = TriPlane::from_int_tri(
                        other.vertices[ot.v[0] as usize],
                        other.vertices[ot.v[1] as usize],
                        other.vertices[ot.v[2] as usize],
                    ) {
                        coplanar_hit = Some(op_plane.orient == f.plane.orient);
                        break;
                    }
                }
            }

            let (keep, flip) = if let Some(same_normal) = coplanar_hit {
                if !is_a {
                    // In all 6 cases of (Subtract/Union/Intersect) x (Same/Opposite), B's coplanar overlap is dropped!
                    (false, false)
                } else {
                    match op {
                        BoolOp::Subtract => (!same_normal, false),
                        BoolOp::Union => (same_normal, false),
                        BoolOp::Intersect => (same_normal, false),
                    }
                }
            } else {
                let inside_other = point_in_solid_winding(other, &centroid, &mut cands) > 0;
                match (is_a, op) {
                    (true, BoolOp::Subtract) => (!inside_other, false),
                    (true, BoolOp::Union) => (!inside_other, false),
                    (true, BoolOp::Intersect) => (inside_other, false),
                    (false, BoolOp::Subtract) => (inside_other, true),
                    (false, BoolOp::Union) => (!inside_other, false),
                    (false, BoolOp::Intersect) => (inside_other, false),
                }
            };

            if keep {
                if flip {
                    active_out_tris.push(([st[0], st[2], st[1]], f.tag));
                } else {
                    active_out_tris.push((st, f.tag));
                }
            }
        }
    }

    if active_out_tris.is_empty() && kept_untouched_a.is_empty() && kept_untouched_b.is_empty() {
        return (ExactSolid3D::empty(), stats);
    }

    // 5. Fast Localized Quantization: quantize ONLY the active sub-triangles (preserving original
    //    integer boundary vertices untouched), then stitch untouched triangles in O(N) without hashing!
    let approx_pts: Vec<[f64; 3]> = arena.pts.iter().map(|p| p.approx).collect();
    let pinned: Vec<bool> = arena.pts.iter().map(|p| p.is_int).collect();
    let (act_verts, act_tris) =
        quantize_manifold_parts(&approx_pts, &active_out_tris, Some(&pinned));

    // Mark original vertices of A & B that touch any active triangle (only these can share coords with act_verts!)
    let mut is_bnd_a = vec![false; a.vertices.len()];
    for (ti, &act) in active_a.iter().enumerate() {
        if act {
            let t = a.triangles[ti];
            is_bnd_a[t.v[0] as usize] = true;
            is_bnd_a[t.v[1] as usize] = true;
            is_bnd_a[t.v[2] as usize] = true;
        }
    }
    let mut is_bnd_b = vec![false; b.vertices.len()];
    for (ti, &act) in active_b.iter().enumerate() {
        if act {
            let t = b.triangles[ti];
            is_bnd_b[t.v[0] as usize] = true;
            is_bnd_b[t.v[1] as usize] = true;
            is_bnd_b[t.v[2] as usize] = true;
        }
    }

    let mut final_verts: Vec<[i64; 3]> =
        Vec::with_capacity(a.vertices.len() + act_verts.len());
    let mut final_tris: Vec<Tri3D> =
        Vec::with_capacity(kept_untouched_a.len() + kept_untouched_b.len() + act_tris.len());
    let mut active_v_map: HashMap<[i64; 3], u32> = HashMap::with_capacity(act_verts.len() * 2 + 16);

    let mut active_aabb = Aabb3i::empty();
    // Emit quantized active vertices & triangles first
    for &p in &act_verts {
        let id = final_verts.len() as u32;
        final_verts.push(p);
        active_v_map.insert(p, id);
        active_aabb.expand_point(p);
    }
    final_tris.extend_from_slice(&act_tris);

    // Emit untouched triangles of A in O(N) (ZERO HashMap lookups for interior untouched vertices!)
    if !kept_untouched_a.is_empty() {
        let mut map_a: Vec<Option<u32>> = vec![None; a.vertices.len()];
        for &(ti, flip) in &kept_untouched_a {
            let t = a.triangles[ti];
            let mut nv = [0u32; 3];
            for k in 0..3 {
                let vi = t.v[k] as usize;
                nv[k] = match map_a[vi] {
                    Some(id) => id,
                    None => {
                        let p = a.vertices[vi];
                        let id = if is_bnd_a[vi] {
                            *active_v_map.entry(p).or_insert_with(|| {
                                let idx = final_verts.len() as u32;
                                final_verts.push(p);
                                idx
                            })
                        } else if p[0] >= active_aabb.min[0]
                            && p[0] <= active_aabb.max[0]
                            && p[1] >= active_aabb.min[1]
                            && p[1] <= active_aabb.max[1]
                            && p[2] >= active_aabb.min[2]
                            && p[2] <= active_aabb.max[2]
                        {
                            if let Some(&existing) = active_v_map.get(&p) {
                                existing
                            } else {
                                let idx = final_verts.len() as u32;
                                final_verts.push(p);
                                idx
                            }
                        } else {
                            let idx = final_verts.len() as u32;
                            final_verts.push(p);
                            idx
                        };
                        map_a[vi] = Some(id);
                        id
                    }
                };
            }
            if flip {
                final_tris.push(Tri3D {
                    v: [nv[0], nv[2], nv[1]],
                    tag: t.tag,
                });
            } else {
                final_tris.push(Tri3D { v: nv, tag: t.tag });
            }
        }
    }

    // Emit untouched triangles of B in O(N)
    if !kept_untouched_b.is_empty() {
        let mut map_b: Vec<Option<u32>> = vec![None; b.vertices.len()];
        for &(ti, flip) in &kept_untouched_b {
            let t = b.triangles[ti];
            let mut nv = [0u32; 3];
            for k in 0..3 {
                let vi = t.v[k] as usize;
                nv[k] = match map_b[vi] {
                    Some(id) => id,
                    None => {
                        let p = b.vertices[vi];
                        let id = if is_bnd_b[vi] {
                            *active_v_map.entry(p).or_insert_with(|| {
                                let idx = final_verts.len() as u32;
                                final_verts.push(p);
                                idx
                            })
                        } else if let Some(&existing) = active_v_map.get(&p) {
                            existing
                        } else {
                            let idx = final_verts.len() as u32;
                            final_verts.push(p);
                            idx
                        };
                        map_b[vi] = Some(id);
                        id
                    }
                };
            }
            if flip {
                final_tris.push(Tri3D {
                    v: [nv[0], nv[2], nv[1]],
                    tag: t.tag,
                });
            } else {
                final_tris.push(Tri3D { v: nv, tag: t.tag });
            }
        }
    }

    // If any quantized active triangle became collinear on the active/untouched boundary,
    // flip it cleanly across its untouched neighbor so zero-area caps never accumulate across chained cuts!
    let has_collinear_act = act_tris.iter().any(|t| {
        is_collinear_int(
            act_verts[t.v[0] as usize],
            act_verts[t.v[1] as usize],
            act_verts[t.v[2] as usize],
        )
    });
    if has_collinear_act {
        flip_zero_area_caps_u32(&final_verts, &mut final_tris);
    }

    let solid = ExactSolid3D::from_indexed(final_verts, final_tris);
    stats.output_tris = solid.triangles.len();
    (solid, stats)
}

/// Cancel exact opposite triangle pairs `(a, b, c)` and `(a, c, b)` (cyclic permutations).
fn cancel_opposite_tris(tris: &mut Vec<([usize; 3], u8)>) {
    #[inline]
    fn canonical_tri(t: [usize; 3]) -> ([usize; 3], bool) {
        // Rotate smallest index to front; return (canonical_min_first_tri, is_flipped)
        let [a, b, c] = t;
        let rot = if a <= b && a <= c {
            [a, b, c]
        } else if b <= a && b <= c {
            [b, c, a]
        } else {
            [c, a, b]
        };
        if rot[1] < rot[2] {
            (rot, false)
        } else {
            ([rot[0], rot[2], rot[1]], true)
        }
    }

    let mut map: HashMap<[usize; 3], Vec<(usize, bool)>> = HashMap::with_capacity(tris.len());
    let mut alive = vec![true; tris.len()];
    for (i, &(t, _)) in tris.iter().enumerate() {
        if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
            alive[i] = false;
            continue;
        }
        let (key, flipped) = canonical_tri(t);
        let list = map.entry(key).or_default();
        if let Some(pos) = list.iter().position(|&(_, f)| f != flipped) {
            let (j, _) = list.swap_remove(pos);
            alive[i] = false;
            alive[j] = false;
        } else {
            list.push((i, flipped));
        }
    }
    let mut write = 0usize;
    for read in 0..tris.len() {
        if alive[read] {
            tris[write] = tris[read];
            write += 1;
        }
    }
    tris.truncate(write);
}

/// Topology-preserving quantization from exact floating/rational manifold vertices onto the `1 µm` `[i64; 3]` grid.
/// Guarantees unique `[i64; 3]` coordinates and strict 2-manifoldness (`1:1` opposite half-edges).
fn quantize_manifold_to_solid(
    exact_pts: &[[f64; 3]],
    raw_tris: &[([usize; 3], u8)],
) -> ExactSolid3D {
    let (verts, tris) = quantize_manifold_parts(exact_pts, raw_tris, None);
    ExactSolid3D::from_indexed(verts, tris)
}

/// Core localized manifold quantization returning compact `(vertices, triangles)`.
/// When `pinned_in` is provided, pinned vertices (original integer vertices on the active/untouched
/// boundary) keep their exact `[i64; 3]` coordinates so untouched triangles stitch seamlessly!
fn quantize_manifold_parts(
    exact_pts: &[[f64; 3]],
    raw_tris: &[([usize; 3], u8)],
    pinned_in: Option<&[bool]>,
) -> (Vec<[i64; 3]>, Vec<Tri3D>) {
    if raw_tris.is_empty() {
        return (Vec::new(), Vec::new());
    }

    // Compact to only referenced vertices first
    let mut old_to_new: HashMap<usize, usize> = HashMap::with_capacity(raw_tris.len());
    let mut pts_f: Vec<[f64; 3]> = Vec::new();
    let mut pts_q: Vec<[i64; 3]> = Vec::new();
    let mut is_pinned: Vec<bool> = Vec::new();
    let mut tris: Vec<([usize; 3], u8)> = Vec::with_capacity(raw_tris.len());

    for &(t, tag) in raw_tris {
        if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
            continue;
        }
        let mut nt = [0usize; 3];
        for k in 0..3 {
            let id = *old_to_new.entry(t[k]).or_insert_with(|| {
                let idx = pts_f.len();
                let p = exact_pts[t[k]];
                pts_f.push(p);
                pts_q.push([p[0].round() as i64, p[1].round() as i64, p[2].round() as i64]);
                is_pinned.push(pinned_in.map(|pm| pm[t[k]]).unwrap_or(false));
                idx
            });
            nt[k] = id;
        }
        tris.push((nt, tag));
    }

    cancel_opposite_tris(&mut tris);

    // 1. Link-Condition safe edge collapse for micro-edges whose endpoints round to the same `1 µm` grid point!
    // Fast-path skip (zero HashSet allocations!) when no edge collapses on the 1 µm grid.
    loop {
        let has_zero_edge = tris.iter().any(|&(t, _)| {
            pts_q[t[0]] == pts_q[t[1]] || pts_q[t[1]] == pts_q[t[2]] || pts_q[t[2]] == pts_q[t[0]]
        });
        if !has_zero_edge {
            break;
        }
        let mut vert_nbrs: Vec<HashSet<usize>> = vec![HashSet::new(); pts_q.len()];
        let mut candidate_edges: Vec<(usize, usize)> = Vec::new();
        let mut seen_edges: HashSet<(usize, usize)> = HashSet::new();

        for &(t, _) in &tris {
            for &(u, v) in &[(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
                vert_nbrs[u].insert(v);
                vert_nbrs[v].insert(u);
                if pts_q[u] == pts_q[v] {
                    let ek = seg_key(u, v);
                    if seen_edges.insert(ek) {
                        candidate_edges.push(ek);
                    }
                }
            }
        }
        if candidate_edges.is_empty() {
            break;
        }

        let mut collapsed_any = false;
        let mut merged_into: Vec<usize> = (0..pts_q.len()).collect();

        fn find_root(parent: &mut [usize], mut x: usize) -> usize {
            while parent[x] != x {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            x
        }

        for (u0, v0) in candidate_edges {
            let mut u = find_root(&mut merged_into, u0);
            let mut v = find_root(&mut merged_into, v0);
            if u == v || pts_q[u] != pts_q[v] {
                continue;
            }
            // Never collapse a pinned original integer vertex into an unpinned one!
            if is_pinned[u] && is_pinned[v] {
                continue;
            }
            if !is_pinned[u] && is_pinned[v] {
                std::mem::swap(&mut u, &mut v);
            }
            // Check Link Condition: |N(u) ∩ N(v)| == 2 (exact condition to preserve strict 2-manifoldness!)
            let common = vert_nbrs[u].intersection(&vert_nbrs[v]).count();
            if common == 2 {
                // Safe to collapse v -> u!
                merged_into[v] = u;
                let v_nb: Vec<usize> = vert_nbrs[v].iter().copied().collect();
                for w in v_nb {
                    vert_nbrs[w].remove(&v);
                    if w != u {
                        vert_nbrs[w].insert(u);
                        vert_nbrs[u].insert(w);
                    }
                }
                vert_nbrs[u].remove(&v);
                vert_nbrs[v].clear();
                collapsed_any = true;
            }
        }

        if !collapsed_any {
            break;
        }

        for (t, _) in tris.iter_mut() {
            t[0] = find_root(&mut merged_into, t[0]);
            t[1] = find_root(&mut merged_into, t[1]);
            t[2] = find_root(&mut merged_into, t[2]);
        }
        tris.retain(|(t, _)| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]);
        cancel_opposite_tris(&mut tris);
    }

    // 2. Resolve any geometric non-manifold pinch edges (`count(u->v) >= 2 && count(v->u) >= 2`,
    //    e.g., exact-zero tangent circular bores kissing a curved wall along a line!) by splitting
    //    the pinch cleanly into distinct 1:1 manifold edges nudged by 1 µm into each solid wedge.
    resolve_pinch_edges(&mut pts_f, &mut pts_q, &mut tris);
    is_pinned.resize(pts_q.len(), false);

    // 3. Eliminate zero-area collinear cap triangles by safe diagonal flip when possible
    flip_zero_area_caps(&pts_q, &mut tris);

    // 4. Guarantee EVERY used vertex has a UNIQUE `[i64; 3]` coordinate (anti-pinch 1 µm nudge if
    //    two topologically distinct vertices still land on the same micron grid cell).
    let mut used = vec![false; pts_q.len()];
    for &(t, _) in &tris {
        used[t[0]] = true;
        used[t[1]] = true;
        used[t[2]] = true;
    }

    // Compute approximate outward vertex normals for directional tie-breaking nudge
    let mut v_normals: Vec<[f64; 3]> = vec![[0.0; 3]; pts_q.len()];
    for &(t, _) in &tris {
        let a = pts_f[t[0]];
        let b = pts_f[t[1]];
        let c = pts_f[t[2]];
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let n = [
            ab[1] * ac[2] - ab[2] * ac[1],
            ab[2] * ac[0] - ab[0] * ac[2],
            ab[0] * ac[1] - ab[1] * ac[0],
        ];
        for &vi in &t {
            v_normals[vi][0] += n[0];
            v_normals[vi][1] += n[1];
            v_normals[vi][2] += n[2];
        }
    }

    let mut occupied: HashSet<[i64; 3]> = HashSet::with_capacity(pts_q.len());
    // Reserve pinned vertices first so they NEVER move off their exact integer coordinates!
    for vi in 0..pts_q.len() {
        if used[vi] && is_pinned[vi] {
            occupied.insert(pts_q[vi]);
        }
    }
    for vi in 0..pts_q.len() {
        if !used[vi] || is_pinned[vi] {
            continue;
        }
        if occupied.insert(pts_q[vi]) {
            continue;
        }
        // Collision with another topologically distinct vertex: pick closest free 1-µm neighbor
        // biased along the vertex's sub-micron residual + outward normal.
        let base = pts_q[vi];
        let pf = pts_f[vi];
        let vn = v_normals[vi];
        let vlen = (vn[0] * vn[0] + vn[1] * vn[1] + vn[2] * vn[2]).sqrt();
        let dir = if vlen > 1e-12 {
            [vn[0] / vlen, vn[1] / vlen, vn[2] / vlen]
        } else {
            [1.0, 0.0, 0.0]
        };

        let mut best = None;
        let mut best_score = f64::INFINITY;
        for radius in 1i64..=3 {
            for dx in -radius..=radius {
                for dy in -radius..=radius {
                    for dz in -radius..=radius {
                        if dx == 0 && dy == 0 && dz == 0 {
                            continue;
                        }
                        let cand = [base[0] + dx, base[1] + dy, base[2] + dz];
                        if occupied.contains(&cand) {
                            continue;
                        }
                        let ex = cand[0] as f64 - pf[0];
                        let ey = cand[1] as f64 - pf[1];
                        let ez = cand[2] as f64 - pf[2];
                        let dist2 = ex * ex + ey * ey + ez * ez;
                        let align =
                            (dx as f64) * dir[0] + (dy as f64) * dir[1] + (dz as f64) * dir[2];
                        let score = dist2 - 0.1 * align;
                        if score < best_score {
                            best_score = score;
                            best = Some(cand);
                        }
                    }
                }
            }
            if best.is_some() {
                break;
            }
        }
        if let Some(c) = best {
            pts_q[vi] = c;
            occupied.insert(c);
        }
    }

    // 5. Final vertex compaction
    let mut final_map: Vec<Option<u32>> = vec![None; pts_q.len()];
    let mut final_verts: Vec<[i64; 3]> = Vec::with_capacity(pts_q.len());
    let mut final_tris: Vec<Tri3D> = Vec::with_capacity(tris.len());

    for &(t, tag) in &tris {
        if t[0] == t[1] || t[1] == t[2] || t[2] == t[0] {
            continue;
        }
        let mut fv = [0u32; 3];
        for k in 0..3 {
            fv[k] = match final_map[t[k]] {
                Some(id) => id,
                None => {
                    let id = final_verts.len() as u32;
                    final_verts.push(pts_q[t[k]]);
                    final_map[t[k]] = Some(id);
                    id
                }
            };
        }
        final_tris.push(Tri3D { v: fv, tag });
    }

    (final_verts, final_tris)
}

/// Separate any `2:2` (or `k:k`) non-manifold pinch edges (such as two circular bores kissing
/// tangentially along a shared line) into clean `1:1` manifold edges by splitting the secondary
/// solid wedge along its angular cyclic order.
fn resolve_pinch_edges(
    pts_f: &mut Vec<[f64; 3]>,
    pts_q: &mut Vec<[i64; 3]>,
    tris: &mut Vec<([usize; 3], u8)>,
) {
    // Fast-path count check (zero Vec allocations per edge when no pinch edge exists!)
    let mut edge_cnt: HashMap<(usize, usize), u8> = HashMap::with_capacity(tris.len() * 3 / 2);
    let mut has_pinch = false;
    for &(t, _) in tris.iter() {
        for &(a, b) in &[(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            let ek = seg_key(a, b);
            let c = edge_cnt.entry(ek).or_insert(0);
            *c = c.saturating_add(1);
            if *c > 2 {
                has_pinch = true;
            }
        }
    }
    if !has_pinch {
        return;
    }

    let mut edge_inc: HashMap<(usize, usize), Vec<(usize, bool)>> =
        HashMap::with_capacity(edge_cnt.len());
    for (ti, &(t, _)) in tris.iter().enumerate() {
        for &(a, b) in &[(t[0], t[1]), (t[1], t[2]), (t[2], t[0])] {
            if a < b {
                edge_inc.entry((a, b)).or_default().push((ti, true));
            } else {
                edge_inc.entry((b, a)).or_default().push((ti, false));
            }
        }
    }

    let pinch_edges: Vec<(usize, usize)> = edge_inc
        .iter()
        .filter(|(_, inc)| inc.len() > 2)
        .map(|(&ek, _)| ek)
        .collect();
    if pinch_edges.is_empty() {
        return;
    }

    // Group pinch edges into connected pinch chains, and for each pinch edge pair incident
    // triangles in cyclic dihedral angle order around the edge axis so each forward/backward pair
    // bounds a valid solid wedge.
    let mut pinch_verts: HashSet<usize> = HashSet::new();
    for &(u, v) in &pinch_edges {
        pinch_verts.insert(u);
        pinch_verts.insert(v);
    }

    // Build half-edge pairing around each pinch edge -> connected sheets touching pinch_verts
    // Assign each triangle incident to any pinch vertex to a local manifold fan sheet
    let mut tri_to_sheet: HashMap<usize, usize> = HashMap::new();
    let mut sheet_count = 0usize;

    // Build manifold adjacency ONLY across non-pinch edges + angularly paired pinch edges!
    let mut paired_tri_adj: HashMap<usize, Vec<usize>> = HashMap::new();
    for (&(u, v), inc) in &edge_inc {
        if inc.len() == 2 && inc[0].1 != inc[1].1 {
            paired_tri_adj.entry(inc[0].0).or_default().push(inc[1].0);
            paired_tri_adj.entry(inc[1].0).or_default().push(inc[0].0);
        } else if inc.len() >= 4 && inc.len() % 2 == 0 {
            // Sort incident triangles around axis u -> v by angle of opposite vertex
            let pu = pts_f[u];
            let pv = pts_f[v];
            let axis = [pv[0] - pu[0], pv[1] - pu[1], pv[2] - pu[2]];
            let alen = (axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]).sqrt();
            if alen < 1e-12 {
                continue;
            }
            let e = [axis[0] / alen, axis[1] / alen, axis[2] / alen];
            let ref_v = if e[0].abs() < 0.9 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            };
            let b1_raw = [
                e[1] * ref_v[2] - e[2] * ref_v[1],
                e[2] * ref_v[0] - e[0] * ref_v[2],
                e[0] * ref_v[1] - e[1] * ref_v[0],
            ];
            let b1_len = (b1_raw[0] * b1_raw[0] + b1_raw[1] * b1_raw[1] + b1_raw[2] * b1_raw[2]).sqrt();
            let b1 = [b1_raw[0] / b1_len, b1_raw[1] / b1_len, b1_raw[2] / b1_len];
            let b2 = [
                e[1] * b1[2] - e[2] * b1[1],
                e[2] * b1[0] - e[0] * b1[2],
                e[0] * b1[1] - e[1] * b1[0],
            ];

            let mut angled: Vec<(f64, usize, bool)> = inc
                .iter()
                .map(|&(ti, fwd)| {
                    let t = tris[ti].0;
                    let w = t.iter().copied().find(|&x| x != u && x != v).unwrap_or(u);
                    let pw = pts_f[w];
                    let d = [pw[0] - pu[0], pw[1] - pu[1], pw[2] - pu[2]];
                    let x = d[0] * b1[0] + d[1] * b1[1] + d[2] * b1[2];
                    let y = d[0] * b2[0] + d[1] * b2[1] + d[2] * b2[2];
                    (y.atan2(x), ti, fwd)
                })
                .collect();
            angled.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(Ordering::Equal));

            // Pair solid wedges: by right-hand rule around u->v, a `fwd == false` (v->u) face has
            // SOLID on its +theta (CCW) side, and the next `fwd == true` (u->v) face has SOLID on
            // its -theta (CW) side — so `(angled[i] with fwd=false, angled[(i+1)%m] with fwd=true)`
            // ALWAYS encloses a true solid wedge!
            let m = angled.len();
            let mut used_slot = vec![false; m];
            for i in 0..m {
                if used_slot[i] || angled[i].2 {
                    continue;
                }
                let j = (i + 1) % m;
                if !used_slot[j] && angled[j].2 {
                    paired_tri_adj
                        .entry(angled[i].1)
                        .or_default()
                        .push(angled[j].1);
                    paired_tri_adj
                        .entry(angled[j].1)
                        .or_default()
                        .push(angled[i].1);
                    used_slot[i] = true;
                    used_slot[j] = true;
                }
            }
        }
    }

    // For each pinch vertex `pv`, BFS its incident triangles via `paired_tri_adj` restricted to
    // triangles containing `pv`! Each connected umbrella around `pv` gets its own vertex ID!
    for &pv in &pinch_verts {
        let incident: Vec<usize> = tris
            .iter()
            .enumerate()
            .filter(|(_, (t, _))| t[0] == pv || t[1] == pv || t[2] == pv)
            .map(|(ti, _)| ti)
            .collect();
        let inc_set: HashSet<usize> = incident.iter().copied().collect();
        let mut seen: HashSet<usize> = HashSet::new();
        let mut umbrellas: Vec<Vec<usize>> = Vec::new();

        for &start in &incident {
            if !seen.insert(start) {
                continue;
            }
            let mut q = VecDeque::new();
            let mut group = Vec::new();
            q.push_back(start);
            while let Some(cur) = q.pop_front() {
                group.push(cur);
                if let Some(nbrs) = paired_tri_adj.get(&cur) {
                    for &nb in nbrs {
                        if inc_set.contains(&nb) && seen.insert(nb) {
                            q.push_back(nb);
                        }
                    }
                }
            }
            umbrellas.push(group);
        }

        // Keep umbrella 0 on original `pv`; duplicate `pv` for umbrellas 1..k!
        for group in umbrellas.into_iter().skip(1) {
            let new_vid = pts_f.len();
            pts_f.push(pts_f[pv]);
            pts_q.push(pts_q[pv]);
            for ti in group {
                for slot in &mut tris[ti].0 {
                    if *slot == pv {
                        *slot = new_vid;
                    }
                }
                tri_to_sheet.insert(ti, sheet_count);
            }
            sheet_count += 1;
        }
    }
}

/// Check if 3 integer vertices are exactly collinear in 3D (zero-area triangle).
#[inline]
fn is_collinear_int(pa: [i64; 3], pb: [i64; 3], pc: [i64; 3]) -> bool {
    let ab = [
        pb[0] as i128 - pa[0] as i128,
        pb[1] as i128 - pa[1] as i128,
        pb[2] as i128 - pa[2] as i128,
    ];
    let ac = [
        pc[0] as i128 - pa[0] as i128,
        pc[1] as i128 - pa[1] as i128,
        pc[2] as i128 - pa[2] as i128,
    ];
    let cx = ab[1] * ac[2] - ab[2] * ac[1];
    let cy = ab[2] * ac[0] - ab[0] * ac[2];
    let cz = ab[0] * ac[1] - ab[1] * ac[0];
    cx == 0 && cy == 0 && cz == 0
}

/// Eliminate zero-area collinear cap triangles `(a, b, c)` by safe diagonal flip with opposite triangle `(b, a, d)`.
fn flip_zero_area_caps(pts_q: &[[i64; 3]], tris: &mut Vec<([usize; 3], u8)>) {
    let any_collinear = tris
        .iter()
        .any(|&(t, _)| is_collinear_int(pts_q[t[0]], pts_q[t[1]], pts_q[t[2]]));
    if !any_collinear {
        return;
    }
    for _pass in 0..24 {
        let mut edge_to_tri: HashMap<(usize, usize), usize> = HashMap::with_capacity(tris.len() * 3);
        for (ti, &(t, _)) in tris.iter().enumerate() {
            edge_to_tri.insert((t[0], t[1]), ti);
            edge_to_tri.insert((t[1], t[2]), ti);
            edge_to_tri.insert((t[2], t[0]), ti);
        }

        let mut flipped_any = false;
        let mut touched = vec![false; tris.len()];
        for ti in 0..tris.len() {
            if touched[ti] {
                continue;
            }
            let [a, b, c] = tris[ti].0;
            if a == b || b == c || c == a {
                continue;
            }
            let pa = pts_q[a];
            let pb = pts_q[b];
            let pc = pts_q[c];
            if !is_collinear_int(pa, pb, pc) {
                continue;
            }
            let d_ab = dist2_i128(pa, pb);
            let d_bc = dist2_i128(pb, pc);
            let d_ca = dist2_i128(pc, pa);
            let (e0, e1, mid) = if d_ab >= d_bc && d_ab >= d_ca {
                (a, b, c)
            } else if d_bc >= d_ca {
                (b, c, a)
            } else {
                (c, a, b)
            };
            let Some(&nbr) = edge_to_tri.get(&(e1, e0)) else {
                continue;
            };
            if nbr == ti || touched[nbr] {
                continue;
            }
            let nt = tris[nbr].0;
            let Some(opp) = nt.iter().copied().find(|&x| x != e0 && x != e1) else {
                continue;
            };
            if opp == mid {
                continue;
            }
            if edge_to_tri.contains_key(&(mid, opp)) || edge_to_tri.contains_key(&(opp, mid)) {
                continue;
            }
            let tag_nbr = tris[nbr].1;
            tris[ti] = ([e0, opp, mid], tag_nbr);
            tris[nbr] = ([opp, e1, mid], tag_nbr);
            touched[ti] = true;
            touched[nbr] = true;
            flipped_any = true;
        }
        if !flipped_any {
            break;
        }
    }
}

/// Same collinear cap flip on final `Vec<Tri3D>` (invoked ONLY when active quantization produced a boundary cap).
fn flip_zero_area_caps_u32(pts_q: &[[i64; 3]], tris: &mut Vec<Tri3D>) {
    for _pass in 0..24 {
        let mut edge_to_tri: HashMap<(u32, u32), usize> = HashMap::with_capacity(tris.len() * 3);
        for (ti, t) in tris.iter().enumerate() {
            edge_to_tri.insert((t.v[0], t.v[1]), ti);
            edge_to_tri.insert((t.v[1], t.v[2]), ti);
            edge_to_tri.insert((t.v[2], t.v[0]), ti);
        }

        let mut flipped_any = false;
        let mut touched = vec![false; tris.len()];
        for ti in 0..tris.len() {
            if touched[ti] {
                continue;
            }
            let [a, b, c] = tris[ti].v;
            if a == b || b == c || c == a {
                continue;
            }
            let pa = pts_q[a as usize];
            let pb = pts_q[b as usize];
            let pc = pts_q[c as usize];
            if !is_collinear_int(pa, pb, pc) {
                continue;
            }
            let d_ab = dist2_i128(pa, pb);
            let d_bc = dist2_i128(pb, pc);
            let d_ca = dist2_i128(pc, pa);
            let (e0, e1, mid) = if d_ab >= d_bc && d_ab >= d_ca {
                (a, b, c)
            } else if d_bc >= d_ca {
                (b, c, a)
            } else {
                (c, a, b)
            };
            let Some(&nbr) = edge_to_tri.get(&(e1, e0)) else {
                continue;
            };
            if nbr == ti || touched[nbr] {
                continue;
            }
            let nt = tris[nbr].v;
            let Some(opp) = nt.iter().copied().find(|&x| x != e0 && x != e1) else {
                continue;
            };
            if opp == mid {
                continue;
            }
            if edge_to_tri.contains_key(&(mid, opp)) || edge_to_tri.contains_key(&(opp, mid)) {
                continue;
            }
            let tag_nbr = tris[nbr].tag;
            tris[ti] = Tri3D {
                v: [e0, opp, mid],
                tag: tag_nbr,
            };
            tris[nbr] = Tri3D {
                v: [opp, e1, mid],
                tag: tag_nbr,
            };
            touched[ti] = true;
            touched[nbr] = true;
            flipped_any = true;
        }
        if !flipped_any {
            break;
        }
    }
}

#[inline]
fn dist2_i128(a: [i64; 3], b: [i64; 3]) -> i128 {
    let dx = b[0] as i128 - a[0] as i128;
    let dy = b[1] as i128 - a[1] as i128;
    let dz = b[2] as i128 - a[2] as i128;
    dx * dx + dy * dy + dz * dz
}

// ============================================================================
// 6. EXACT SWEPT-TOOL 3D PRIMITIVE BUILDERS
// ============================================================================

impl ExactSolid3D {
    /// Axis-aligned box `[min_mm, max_mm]` with uniform surface tag.
    pub fn from_box(min_mm: [f64; 3], max_mm: [f64; 3], tag: u8) -> Self {
        Self::from_box_tagged(min_mm, max_mm, tag, tag, tag)
    }

    /// Axis-aligned box with separate tags for top (`+Z`), bottom (`-Z`), and vertical walls.
    pub fn from_box_tagged(
        min_mm: [f64; 3],
        max_mm: [f64; 3],
        top_tag: u8,
        bot_tag: u8,
        side_tag: u8,
    ) -> Self {
        let lo = [
            mm_to_um(min_mm[0].min(max_mm[0])),
            mm_to_um(min_mm[1].min(max_mm[1])),
            mm_to_um(min_mm[2].min(max_mm[2])),
        ];
        let hi = [
            mm_to_um(min_mm[0].max(max_mm[0])),
            mm_to_um(min_mm[1].max(max_mm[1])),
            mm_to_um(min_mm[2].max(max_mm[2])),
        ];
        if lo[0] >= hi[0] || lo[1] >= hi[1] || lo[2] >= hi[2] {
            return Self::empty();
        }
        let verts = vec![
            [lo[0], lo[1], lo[2]], // 0: minX, minY, minZ
            [hi[0], lo[1], lo[2]], // 1: maxX, minY, minZ
            [hi[0], hi[1], lo[2]], // 2: maxX, maxY, minZ
            [lo[0], hi[1], lo[2]], // 3: minX, maxY, minZ
            [lo[0], lo[1], hi[2]], // 4: minX, minY, maxZ
            [hi[0], lo[1], hi[2]], // 5: maxX, minY, maxZ
            [hi[0], hi[1], hi[2]], // 6: maxX, maxY, maxZ
            [lo[0], hi[1], hi[2]], // 7: minX, maxY, maxZ
        ];
        let tris = vec![
            // Bottom (-Z)
            Tri3D { v: [0, 2, 1], tag: bot_tag },
            Tri3D { v: [0, 3, 2], tag: bot_tag },
            // Top (+Z)
            Tri3D { v: [4, 5, 6], tag: top_tag },
            Tri3D { v: [4, 6, 7], tag: top_tag },
            // Front (-Y)
            Tri3D { v: [0, 1, 5], tag: side_tag },
            Tri3D { v: [0, 5, 4], tag: side_tag },
            // Back (+Y)
            Tri3D { v: [2, 3, 7], tag: side_tag },
            Tri3D { v: [2, 7, 6], tag: side_tag },
            // Left (-X)
            Tri3D { v: [3, 0, 4], tag: side_tag },
            Tri3D { v: [3, 4, 7], tag: side_tag },
            // Right (+X)
            Tri3D { v: [1, 2, 6], tag: side_tag },
            Tri3D { v: [1, 6, 5], tag: side_tag },
        ];
        Self::from_indexed(verts, tris)
    }

    /// Extruded 2D polygon-with-holes prism `[z_lo_mm, z_hi_mm]` using `i_overlay` normalization
    /// and `i_triangle` hole-aware triangulation.
    pub fn from_polygon_prism(
        outer_mm: &[[f64; 2]],
        holes_mm: &[Vec<[f64; 2]>],
        z_lo_mm: f64,
        z_hi_mm: f64,
        tag: u8,
    ) -> Self {
        Self::from_polygon_prism_tagged(outer_mm, holes_mm, z_lo_mm, z_hi_mm, tag, tag, tag)
    }

    /// Extruded polygon-with-holes prism with distinct top, bottom, and wall tags.
    pub fn from_polygon_prism_tagged(
        outer_mm: &[[f64; 2]],
        holes_mm: &[Vec<[f64; 2]>],
        z_lo_mm: f64,
        z_hi_mm: f64,
        top_tag: u8,
        bot_tag: u8,
        wall_tag: u8,
    ) -> Self {
        let z_lo = mm_to_um(z_lo_mm.min(z_hi_mm));
        let z_hi = mm_to_um(z_lo_mm.max(z_hi_mm));
        if outer_mm.len() < 3 || z_lo >= z_hi {
            return Self::empty();
        }

        let outer_contour: IntContour<i64> = outer_mm
            .iter()
            .map(|&[x, y]| IntPoint::new(mm_to_um(x), mm_to_um(y)))
            .collect();

        let hole_contours: Vec<IntContour<i64>> = holes_mm
            .iter()
            .filter(|h| h.len() >= 3)
            .map(|h| {
                h.iter()
                    .map(|&[x, y]| IntPoint::new(mm_to_um(x), mm_to_um(y)))
                    .collect()
            })
            .collect();

        let shapes: IntShapes<i64> = if hole_contours.is_empty() {
            let mut ov = Overlay::<i64>::from_subj(&outer_contour);
            ov.overlay(OverlayRule::Subject, FillRule::NonZero)
        } else {
            let mut ov = Overlay::<i64>::from_subj_and_clip(&outer_contour, &hole_contours);
            ov.overlay(OverlayRule::Difference, FillRule::NonZero)
        };

        Self::from_int_shapes_prism(&shapes, z_lo, z_hi, top_tag, bot_tag, wall_tag)
    }

    /// Extrude normalized `i_overlay` `IntShapes<i64>` (outer CCW, holes CW) into a watertight `ExactSolid3D`.
    fn from_int_shapes_prism(
        shapes: &IntShapes<i64>,
        z_lo: i64,
        z_hi: i64,
        top_tag: u8,
        bot_tag: u8,
        wall_tag: u8,
    ) -> Self {
        if shapes.is_empty() || z_lo >= z_hi {
            return Self::empty();
        }
        let mut vert_map: HashMap<[i64; 3], u32> = HashMap::new();
        let mut verts: Vec<[i64; 3]> = Vec::new();
        let mut tris: Vec<Tri3D> = Vec::new();

        let mut get_v = |x: i64, y: i64, z: i64| -> u32 {
            let p = [x, y, z];
            *vert_map.entry(p).or_insert_with(|| {
                let id = verts.len() as u32;
                verts.push(p);
                id
            })
        };

        for shape in shapes {
            if shape.is_empty() {
                continue;
            }
            let tri_mesh = shape.triangulate().into_triangulation::<u32>();
            for tri_pts in tri_mesh.triangles() {
                let [p0, p1, p2] = tri_pts;
                let area2 = (p1.x as i128 - p0.x as i128) * (p2.y as i128 - p0.y as i128)
                    - (p1.y as i128 - p0.y as i128) * (p2.x as i128 - p0.x as i128);
                if area2 == 0 {
                    continue;
                }
                let (a, b, c) = if area2 > 0 {
                    (p0, p1, p2)
                } else {
                    (p0, p2, p1)
                };
                // Top cap (+Z CCW)
                let t0 = get_v(a.x, a.y, z_hi);
                let t1 = get_v(b.x, b.y, z_hi);
                let t2 = get_v(c.x, c.y, z_hi);
                if t0 != t1 && t1 != t2 && t2 != t0 {
                    tris.push(Tri3D { v: [t0, t1, t2], tag: top_tag });
                }
                // Bottom cap (-Z outward -> CW in XY)
                let b0 = get_v(a.x, a.y, z_lo);
                let b1 = get_v(b.x, b.y, z_lo);
                let b2 = get_v(c.x, c.y, z_lo);
                if b0 != b1 && b1 != b2 && b2 != b0 {
                    tris.push(Tri3D { v: [b0, b2, b1], tag: bot_tag });
                }
            }

            // Side walls around every contour (outer CCW + holes CW)
            // Verify each contour's actual winding matches i_overlay's contract (outer=CCW, holes=CW)
            for (ci, contour) in shape.iter().enumerate() {
                let n = contour.len();
                if n < 3 {
                    continue;
                }
                let mut area2: i128 = 0;
                for i in 0..n {
                    let p = contour[i];
                    let q = contour[(i + 1) % n];
                    area2 += (p.x as i128) * (q.y as i128) - (q.x as i128) * (p.y as i128);
                }
                let want_ccw = ci == 0;
                let flip_dir = (want_ccw && area2 < 0) || (!want_ccw && area2 > 0);

                for i in 0..n {
                    let (p, q) = if flip_dir {
                        (contour[(i + 1) % n], contour[i])
                    } else {
                        (contour[i], contour[(i + 1) % n])
                    };
                    let pb = get_v(p.x, p.y, z_lo);
                    let qb = get_v(q.x, q.y, z_lo);
                    let qt = get_v(q.x, q.y, z_hi);
                    let pt = get_v(p.x, p.y, z_hi);
                    if pb != qb && qb != qt && pb != qt {
                        tris.push(Tri3D { v: [pb, qb, qt], tag: wall_tag });
                    }
                    if pb != qt && qt != pt && pb != pt {
                        tris.push(Tri3D { v: [pb, qt, pt], tag: wall_tag });
                    }
                }
            }
        }

        Self::from_indexed(verts, tris)
    }

    /// Vertical cylinder centered at `(cx_mm, cy_mm)` with `radius_mm`, `[z_lo_mm, z_hi_mm]`.
    pub fn from_cylinder(
        cx_mm: f64,
        cy_mm: f64,
        radius_mm: f64,
        z_lo_mm: f64,
        z_hi_mm: f64,
        segs: usize,
        tag: u8,
    ) -> Self {
        Self::from_frustum(cx_mm, cy_mm, z_lo_mm, radius_mm, z_hi_mm, radius_mm, segs, tag)
    }

    /// Exact capsule prism (flat endmill swept from `(x0, y0)` to `(x1, y1)` with radius `r`, `[z_lo, z_hi]`).
    pub fn from_capsule_prism(
        x0_mm: f64,
        y0_mm: f64,
        x1_mm: f64,
        y1_mm: f64,
        radius_mm: f64,
        z_lo_mm: f64,
        z_hi_mm: f64,
        segs: usize,
        tag: u8,
    ) -> Self {
        let segs = segs.clamp(8, 128);
        let dx = x1_mm - x0_mm;
        let dy = y1_mm - y0_mm;
        let len = (dx * dx + dy * dy).sqrt();
        if radius_mm <= 1e-4 {
            return Self::empty();
        }
        if len < 1e-4 {
            return Self::from_cylinder(x0_mm, y0_mm, radius_mm, z_lo_mm, z_hi_mm, segs, tag);
        }

        let half_segs = (segs / 2).max(4);
        let base_angle = dy.atan2(dx);
        let mut ring: Vec<[f64; 2]> = Vec::with_capacity(half_segs * 2 + 2);

        // Endcap semicircle around (x1, y1): angles from base - PI/2 to base + PI/2
        for i in 0..=half_segs {
            let a = base_angle - std::f64::consts::FRAC_PI_2
                + std::f64::consts::PI * (i as f64) / (half_segs as f64);
            ring.push([x1_mm + radius_mm * a.cos(), y1_mm + radius_mm * a.sin()]);
        }
        // Startcap semicircle around (x0, y0): angles from base + PI/2 to base + 3*PI/2
        for i in 0..=half_segs {
            let a = base_angle + std::f64::consts::FRAC_PI_2
                + std::f64::consts::PI * (i as f64) / (half_segs as f64);
            ring.push([x0_mm + radius_mm * a.cos(), y0_mm + radius_mm * a.sin()]);
        }

        Self::from_polygon_prism(&ring, &[], z_lo_mm, z_hi_mm, tag)
    }

    /// Truncated cone frustum or cone (drill tip when `r_lo_mm == 0`, 45° chamfer cone when `r_hi > r_lo`).
    pub fn from_frustum(
        cx_mm: f64,
        cy_mm: f64,
        z_lo_mm: f64,
        r_lo_mm: f64,
        z_hi_mm: f64,
        r_hi_mm: f64,
        segs: usize,
        tag: u8,
    ) -> Self {
        let segs = segs.clamp(6, 128);
        let (z_lo, z_hi, r_lo, r_hi) = if z_lo_mm <= z_hi_mm {
            (mm_to_um(z_lo_mm), mm_to_um(z_hi_mm), r_lo_mm.max(0.0), r_hi_mm.max(0.0))
        } else {
            (mm_to_um(z_hi_mm), mm_to_um(z_lo_mm), r_hi_mm.max(0.0), r_lo_mm.max(0.0))
        };
        if z_lo >= z_hi || (r_lo < 1e-4 && r_hi < 1e-4) {
            return Self::empty();
        }

        let mut verts: Vec<[i64; 3]> = Vec::new();
        let mut tris: Vec<Tri3D> = Vec::new();
        let cx = mm_to_um(cx_mm);
        let cy = mm_to_um(cy_mm);

        let build_ring = |r_mm: f64, z_um: i64, verts: &mut Vec<[i64; 3]>| -> Vec<u32> {
            let mut ring = Vec::with_capacity(segs);
            for i in 0..segs {
                let a = TAU * (i as f64) / (segs as f64);
                let p = [
                    mm_to_um(cx_mm + r_mm * a.cos()),
                    mm_to_um(cy_mm + r_mm * a.sin()),
                    z_um,
                ];
                if ring.last().map(|&prev: &u32| verts[prev as usize] == p).unwrap_or(false) {
                    continue;
                }
                let id = verts.len() as u32;
                verts.push(p);
                ring.push(id);
            }
            if ring.len() >= 2 && verts[*ring.first().unwrap() as usize] == verts[*ring.last().unwrap() as usize] {
                ring.pop();
            }
            ring
        };

        if r_lo < 1e-4 {
            // Pointed cone tip at bottom (e.g., 118° twist drill tip!)
            let apex = verts.len() as u32;
            verts.push([cx, cy, z_lo]);
            let top = build_ring(r_hi, z_hi, &mut verts);
            let m = top.len();
            if m < 3 {
                return Self::empty();
            }
            // Top cap (+Z CCW fan from center)
            let top_c = verts.len() as u32;
            verts.push([cx, cy, z_hi]);
            for i in 0..m {
                let a = top[i];
                let b = top[(i + 1) % m];
                tris.push(Tri3D { v: [top_c, a, b], tag });
                // Cone wall (outward normal points outward-and-down)
                tris.push(Tri3D { v: [apex, b, a], tag });
            }
            return Self::from_indexed(verts, tris);
        }

        if r_hi < 1e-4 {
            // Pointed cone tip at top
            let apex = verts.len() as u32;
            verts.push([cx, cy, z_hi]);
            let bot = build_ring(r_lo, z_lo, &mut verts);
            let m = bot.len();
            if m < 3 {
                return Self::empty();
            }
            let bot_c = verts.len() as u32;
            verts.push([cx, cy, z_lo]);
            for i in 0..m {
                let a = bot[i];
                let b = bot[(i + 1) % m];
                tris.push(Tri3D { v: [bot_c, b, a], tag });
                tris.push(Tri3D { v: [a, b, apex], tag });
            }
            return Self::from_indexed(verts, tris);
        }

        // General truncated cone frustum (both r_lo > 0 and r_hi > 0)
        // Generate matching ring vertex count so side quads stitch 1:1 cleanly
        let mut bot = Vec::with_capacity(segs);
        let mut top = Vec::with_capacity(segs);
        for i in 0..segs {
            let a = TAU * (i as f64) / (segs as f64);
            let pb = [
                mm_to_um(cx_mm + r_lo * a.cos()),
                mm_to_um(cy_mm + r_lo * a.sin()),
                z_lo,
            ];
            let pt = [
                mm_to_um(cx_mm + r_hi * a.cos()),
                mm_to_um(cy_mm + r_hi * a.sin()),
                z_hi,
            ];
            let dup = bot
                .last()
                .map(|&bi: &u32| verts[bi as usize] == pb)
                .unwrap_or(false)
                || top
                    .last()
                    .map(|&ti: &u32| verts[ti as usize] == pt)
                    .unwrap_or(false);
            if dup {
                continue;
            }
            let bi = verts.len() as u32;
            verts.push(pb);
            let ti = verts.len() as u32;
            verts.push(pt);
            bot.push(bi);
            top.push(ti);
        }
        let m = bot.len();
        if m < 3 {
            return Self::empty();
        }
        let bot_c = verts.len() as u32;
        verts.push([cx, cy, z_lo]);
        let top_c = verts.len() as u32;
        verts.push([cx, cy, z_hi]);

        for i in 0..m {
            let j = (i + 1) % m;
            // Bottom cap (-Z)
            tris.push(Tri3D { v: [bot_c, bot[j], bot[i]], tag });
            // Top cap (+Z)
            tris.push(Tri3D { v: [top_c, top[i], top[j]], tag });
            // Side wall quad
            tris.push(Tri3D { v: [bot[i], bot[j], top[j]], tag });
            tris.push(Tri3D { v: [bot[i], top[j], top[i]], tag });
        }

        Self::from_indexed(verts, tris)
    }

    /// Exact swept truncated cone frustum along a horizontal line segment `p0_mm -> p1_mm`
    /// (models a 90°/60° chamfer mill sweeping a crisp 45°/30° bevel solid!).
    pub fn from_chamfer_sweep(
        p0_mm: [f64; 2],
        p1_mm: [f64; 2],
        z_lo_mm: f64,
        r_lo_mm: f64,
        z_hi_mm: f64,
        r_hi_mm: f64,
        segs: usize,
        tag: u8,
    ) -> Self {
        let segs = segs.clamp(8, 128);
        let dx = p1_mm[0] - p0_mm[0];
        let dy = p1_mm[1] - p0_mm[1];
        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-4 {
            return Self::from_frustum(
                p0_mm[0], p0_mm[1], z_lo_mm, r_lo_mm, z_hi_mm, r_hi_mm, segs, tag,
            );
        }
        let z_lo = mm_to_um(z_lo_mm.min(z_hi_mm));
        let z_hi = mm_to_um(z_lo_mm.max(z_hi_mm));
        let (r_lo, r_hi) = if z_lo_mm <= z_hi_mm {
            (r_lo_mm.max(0.02), r_hi_mm.max(0.02))
        } else {
            (r_hi_mm.max(0.02), r_lo_mm.max(0.02))
        };
        if z_lo >= z_hi {
            return Self::empty();
        }

        let half_segs = (segs / 2).max(4);
        let base_angle = dy.atan2(dx);

        let mut bot_ring = Vec::with_capacity(half_segs * 2 + 2);
        let mut top_ring = Vec::with_capacity(half_segs * 2 + 2);
        let mut verts: Vec<[i64; 3]> = Vec::new();
        let mut tris: Vec<Tri3D> = Vec::new();

        let mut push_pair = |cx: f64, cy: f64, angle: f64| {
            let (s, c) = angle.sin_cos();
            let pb = [mm_to_um(cx + r_lo * c), mm_to_um(cy + r_lo * s), z_lo];
            let pt = [mm_to_um(cx + r_hi * c), mm_to_um(cy + r_hi * s), z_hi];
            let dup = bot_ring
                .last()
                .map(|&bi: &u32| verts[bi as usize] == pb)
                .unwrap_or(false)
                || top_ring
                    .last()
                    .map(|&ti: &u32| verts[ti as usize] == pt)
                    .unwrap_or(false);
            if dup {
                return;
            }
            let bi = verts.len() as u32;
            verts.push(pb);
            let ti = verts.len() as u32;
            verts.push(pt);
            bot_ring.push(bi);
            top_ring.push(ti);
        };

        for i in 0..=half_segs {
            let a = base_angle - std::f64::consts::FRAC_PI_2
                + std::f64::consts::PI * (i as f64) / (half_segs as f64);
            push_pair(p1_mm[0], p1_mm[1], a);
        }
        for i in 0..=half_segs {
            let a = base_angle + std::f64::consts::FRAC_PI_2
                + std::f64::consts::PI * (i as f64) / (half_segs as f64);
            push_pair(p0_mm[0], p0_mm[1], a);
        }

        if bot_ring.len() >= 2
            && (verts[*bot_ring.first().unwrap() as usize]
                == verts[*bot_ring.last().unwrap() as usize]
                || verts[*top_ring.first().unwrap() as usize]
                    == verts[*top_ring.last().unwrap() as usize])
        {
            bot_ring.pop();
            top_ring.pop();
        }
        let m = bot_ring.len();
        if m < 3 {
            return Self::empty();
        }

        // Convex capsule caps -> simple center-point fan is strictly CCW and watertight!
        let mid_x = mm_to_um(0.5 * (p0_mm[0] + p1_mm[0]));
        let mid_y = mm_to_um(0.5 * (p0_mm[1] + p1_mm[1]));
        let bot_c = verts.len() as u32;
        verts.push([mid_x, mid_y, z_lo]);
        let top_c = verts.len() as u32;
        verts.push([mid_x, mid_y, z_hi]);

        for i in 0..m {
            let j = (i + 1) % m;
            tris.push(Tri3D { v: [bot_c, bot_ring[j], bot_ring[i]], tag });
            tris.push(Tri3D { v: [top_c, top_ring[i], top_ring[j]], tag });
            tris.push(Tri3D { v: [bot_ring[i], bot_ring[j], top_ring[j]], tag });
            tris.push(Tri3D { v: [bot_ring[i], top_ring[j], top_ring[i]], tag });
        }

        Self::from_indexed(verts, tris)
    }
}

// ============================================================================
// 7. CLEAN POST-PASS, CREASE EDGES, FEATURE INDEX & RENDER BUFFER PACKER
// ============================================================================

#[inline]
fn tri_normal_area(a: [i64; 3], b: [i64; 3], c: [i64; 3]) -> ([f64; 3], f64) {
    let ab = [
        (b[0] - a[0]) as f64 * INV_MICRON_SCALE,
        (b[1] - a[1]) as f64 * INV_MICRON_SCALE,
        (b[2] - a[2]) as f64 * INV_MICRON_SCALE,
    ];
    let ac = [
        (c[0] - a[0]) as f64 * INV_MICRON_SCALE,
        (c[1] - a[1]) as f64 * INV_MICRON_SCALE,
        (c[2] - a[2]) as f64 * INV_MICRON_SCALE,
    ];
    let cx = ab[1] * ac[2] - ab[2] * ac[1];
    let cy = ab[2] * ac[0] - ab[0] * ac[2];
    let cz = ab[0] * ac[1] - ab[1] * ac[0];
    let len = (cx * cx + cy * cy + cz * cz).sqrt();
    if len > 1e-12 {
        ([cx / len, cy / len, cz / len], 0.5 * len)
    } else {
        ([0.0, 0.0, 1.0], 0.0)
    }
}

impl ExactSolid3D {
    /// Safe coplanar patch simplification: merges adjacent coplanar triangles with identical
    /// exact `PlaneKey`, orientation, and `tag` via `i_overlay` + `i_triangle` ONLY on patches
    /// whose boundary vertices are strictly preserved (ZERO T-junctions guaranteed!).
    pub fn simplify_coplanar(&self) -> Self {
        if self.triangles.len() <= 12 {
            return self.clone();
        }

        // Group triangles by exact (PlaneKey, orient, tag)
        let mut groups: HashMap<(PlaneKey, i8, u8), Vec<usize>> = HashMap::new();
        let mut kept_tris: Vec<Tri3D> = Vec::with_capacity(self.triangles.len());
        let mut group_planes: HashMap<(PlaneKey, i8, u8), TriPlane> = HashMap::new();

        for (ti, t) in self.triangles.iter().enumerate() {
            let a = self.vertices[t.v[0] as usize];
            let b = self.vertices[t.v[1] as usize];
            let c = self.vertices[t.v[2] as usize];
            if let Some(pl) = TriPlane::from_int_tri(a, b, c) {
                let key = (pl.key, pl.orient, t.tag);
                groups.entry(key).or_default().push(ti);
                group_planes.entry(key).or_insert(pl);
            } else {
                kept_tris.push(*t);
            }
        }

        let mut vert_map: HashMap<[i64; 3], u32> = HashMap::with_capacity(self.vertices.len());
        let mut new_verts: Vec<[i64; 3]> = Vec::with_capacity(self.vertices.len());
        for (i, &p) in self.vertices.iter().enumerate() {
            vert_map.insert(p, i as u32);
            new_verts.push(p);
        }

        for (key, tri_ids) in groups {
            if tri_ids.len() <= 2 {
                for ti in tri_ids {
                    kept_tris.push(self.triangles[ti]);
                }
                continue;
            }

            // Collect boundary directed edges of this coplanar patch (canceling internal shared edges)
            let mut bnd_edges: HashSet<(u32, u32)> = HashSet::with_capacity(tri_ids.len() * 3);
            for &ti in &tri_ids {
                let [a, b, c] = self.triangles[ti].v;
                for &(u, v) in &[(a, b), (b, c), (c, a)] {
                    if !bnd_edges.remove(&(v, u)) {
                        bnd_edges.insert((u, v));
                    }
                }
            }

            // Build directed boundary loops (each vertex must have out-degree == 1 for simple retriangulation)
            let mut next_map: HashMap<u32, Vec<u32>> = HashMap::new();
            for &(u, v) in &bnd_edges {
                next_map.entry(u).or_default().push(v);
            }
            if next_map.values().any(|v| v.len() != 1) {
                // Pinch vertex on patch boundary -> keep original triangles to preserve exact manifoldness
                for ti in tri_ids {
                    kept_tris.push(self.triangles[ti]);
                }
                continue;
            }

            let pl = group_planes[&key];
            let mut visited: HashSet<u32> = HashSet::new();
            let mut loops: Vec<Vec<u32>> = Vec::new();
            let mut ok = true;

            for &start in next_map.keys() {
                if visited.contains(&start) {
                    continue;
                }
                let mut ring = Vec::new();
                let mut cur = start;
                while visited.insert(cur) {
                    ring.push(cur);
                    if let Some(nx) = next_map.get(&cur) {
                        cur = nx[0];
                    } else {
                        ok = false;
                        break;
                    }
                }
                if cur != start || ring.len() < 3 {
                    ok = false;
                    break;
                }
                loops.push(ring);
            }

            // Only retriangulate via `i_triangle` if there is 1 outer loop (plus optional holes)
            // AND `i_triangle` preserves every exact boundary vertex (no T-junctions!).
            if !ok || loops.is_empty() {
                for ti in tri_ids {
                    kept_tris.push(self.triangles[ti]);
                }
                continue;
            }

            // Compute signed 2D area of each loop to separate outer vs holes
            let mut outers: Vec<IntContour<i64>> = Vec::new();
            let mut holes: Vec<IntContour<i64>> = Vec::new();
            let mut pt2_to_vid: HashMap<(i64, i64), u32> = HashMap::new();

            for ring in &loops {
                let mut contour: IntContour<i64> = Vec::with_capacity(ring.len());
                let mut area2: i128 = 0;
                for i in 0..ring.len() {
                    let p = self.vertices[ring[i] as usize];
                    let q = self.vertices[ring[(i + 1) % ring.len()] as usize];
                    let pu = p[pl.u_axis];
                    let pv = p[pl.v_axis];
                    let qu = q[pl.u_axis];
                    let qv = q[pl.v_axis];
                    area2 += (pu as i128) * (qv as i128) - (qu as i128) * (pv as i128);
                    contour.push(IntPoint::new(pu, pv));
                    pt2_to_vid.insert((pu, pv), ring[i]);
                }
                if area2 > 0 {
                    outers.push(contour);
                } else if area2 < 0 {
                    holes.push(contour);
                } else {
                    ok = false;
                }
            }

            if !ok || outers.len() != 1 {
                for ti in tri_ids {
                    kept_tris.push(self.triangles[ti]);
                }
                continue;
            }

            let mut shape: IntShape<i64> = Vec::with_capacity(1 + holes.len());
            shape.push(outers.pop().unwrap());
            shape.extend(holes);

            let tri_mesh = shape.triangulate().into_triangulation::<u32>();
            let mut rebuilt: Vec<Tri3D> = Vec::new();
            let mut rebuilt_edges: HashSet<(u32, u32)> = HashSet::new();
            let mut all_mapped = true;

            for tri_pts in tri_mesh.triangles() {
                let [p0, p1, p2] = tri_pts;
                let area2 = (p1.x as i128 - p0.x as i128) * (p2.y as i128 - p0.y as i128)
                    - (p1.y as i128 - p0.y as i128) * (p2.x as i128 - p0.x as i128);
                if area2 == 0 {
                    continue;
                }
                let (a, b, c) = if area2 > 0 {
                    (p0, p1, p2)
                } else {
                    (p0, p2, p1)
                };
                let (Some(&va), Some(&vb), Some(&vc)) = (
                    pt2_to_vid.get(&(a.x, a.y)),
                    pt2_to_vid.get(&(b.x, b.y)),
                    pt2_to_vid.get(&(c.x, c.y)),
                ) else {
                    all_mapped = false;
                    break;
                };
                rebuilt.push(Tri3D {
                    v: [va, vb, vc],
                    tag: key.2,
                });
                for &(u, v) in &[(va, vb), (vb, vc), (vc, va)] {
                    if !rebuilt_edges.remove(&(v, u)) {
                        rebuilt_edges.insert((u, v));
                    }
                }
            }

            // Accept simplified patch ONLY if strictly fewer triangles AND exact boundary edge match!
            if all_mapped && !rebuilt.is_empty() && rebuilt.len() < tri_ids.len() && rebuilt_edges == bnd_edges {
                kept_tris.extend(rebuilt);
            } else {
                for ti in tri_ids {
                    kept_tris.push(self.triangles[ti]);
                }
            }
        }

        // Compact unused interior vertices removed by simplification
        let mut remap: Vec<Option<u32>> = vec![None; new_verts.len()];
        let mut compact_verts: Vec<[i64; 3]> = Vec::with_capacity(new_verts.len());
        let mut compact_tris: Vec<Tri3D> = Vec::with_capacity(kept_tris.len());
        for t in kept_tris {
            let mut v = [0u32; 3];
            for k in 0..3 {
                v[k] = match remap[t.v[k] as usize] {
                    Some(id) => id,
                    None => {
                        let id = compact_verts.len() as u32;
                        compact_verts.push(new_verts[t.v[k] as usize]);
                        remap[t.v[k] as usize] = Some(id);
                        id
                    }
                };
            }
            compact_tris.push(Tri3D { v, tag: t.tag });
        }

        Self::from_indexed(compact_verts, compact_tris)
    }

    /// Extract sharp CAD crease edges (`cos(dihedral) < cos_threshold` OR `tag1 != tag2` OR boundary).
    pub fn extract_crease_edges(&self, cos_threshold: f64) -> Vec<[[f64; 3]; 2]> {
        self.extract_crease_features(cos_threshold)
            .into_iter()
            .map(|e| [e.a_mm, e.b_mm])
            .collect()
    }

    fn extract_crease_features(&self, cos_threshold: f64) -> Vec<CreaseEdgeFeature> {
        let mut normals: Vec<[f64; 3]> = Vec::with_capacity(self.triangles.len());
        for t in &self.triangles {
            let (n, _) = tri_normal_area(
                self.vertices[t.v[0] as usize],
                self.vertices[t.v[1] as usize],
                self.vertices[t.v[2] as usize],
            );
            normals.push(n);
        }

        let mut edge_tris: HashMap<(u32, u32), Vec<usize>> =
            HashMap::with_capacity(self.triangles.len() * 3 / 2);
        for (ti, t) in self.triangles.iter().enumerate() {
            for &(u, v) in &[(t.v[0], t.v[1]), (t.v[1], t.v[2]), (t.v[2], t.v[0])] {
                let k = if u < v { (u, v) } else { (v, u) };
                edge_tris.entry(k).or_default().push(ti);
            }
        }

        let mut out = Vec::new();
        for ((u, v), inc) in edge_tris {
            let mut is_crease = false;
            let dihedral_deg;
            if inc.len() != 2 {
                is_crease = true;
                dihedral_deg = 180.0;
            } else {
                let t0 = inc[0];
                let t1 = inc[1];
                let n0 = normals[t0];
                let n1 = normals[t1];
                let dot = (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]).clamp(-1.0, 1.0);
                dihedral_deg = dot.acos().to_degrees();
                if dot < cos_threshold || self.triangles[t0].tag != self.triangles[t1].tag {
                    is_crease = true;
                }
            }
            if is_crease {
                out.push(CreaseEdgeFeature {
                    a_mm: pt_um_to_mm(self.vertices[u as usize]),
                    b_mm: pt_um_to_mm(self.vertices[v as usize]),
                    dihedral_deg,
                });
            }
        }
        out
    }

    /// Extract analytical CAD features (planar faces, cylindrical bores/bosses, chamfer bevels, crease edges).
    pub fn extract_feature_index(&self) -> ExactFeatureIndex {
        let mut index = ExactFeatureIndex::default();
        if self.triangles.is_empty() {
            return index;
        }

        let n_tris = self.triangles.len();
        let mut normals = Vec::with_capacity(n_tris);
        let mut areas = Vec::with_capacity(n_tris);
        let mut centroids = Vec::with_capacity(n_tris);
        for t in &self.triangles {
            let a = self.vertices[t.v[0] as usize];
            let b = self.vertices[t.v[1] as usize];
            let c = self.vertices[t.v[2] as usize];
            let (n, area) = tri_normal_area(a, b, c);
            normals.push(n);
            areas.push(area);
            let am = pt_um_to_mm(a);
            let bm = pt_um_to_mm(b);
            let cm = pt_um_to_mm(c);
            centroids.push([
                (am[0] + bm[0] + cm[0]) / 3.0,
                (am[1] + bm[1] + cm[1]) / 3.0,
                (am[2] + bm[2] + cm[2]) / 3.0,
            ]);
        }

        // Build triangle adjacency
        let mut edge_map: HashMap<(u32, u32), Vec<usize>> = HashMap::with_capacity(n_tris * 3 / 2);
        for (ti, t) in self.triangles.iter().enumerate() {
            for &(u, v) in &[(t.v[0], t.v[1]), (t.v[1], t.v[2]), (t.v[2], t.v[0])] {
                let k = if u < v { (u, v) } else { (v, u) };
                edge_map.entry(k).or_default().push(ti);
            }
        }
        let mut adj: Vec<Vec<(usize, (u32, u32))>> = vec![Vec::new(); n_tris];
        for (ek, inc) in &edge_map {
            if inc.len() == 2 {
                adj[inc[0]].push((inc[1], *ek));
                adj[inc[1]].push((inc[0], *ek));
            }
        }

        // 1. Planar faces & chamfer bevels via coplanar connected regions
        let mut visited_plane = vec![false; n_tris];
        for start in 0..n_tris {
            if visited_plane[start] || areas[start] < 1e-8 {
                continue;
            }
            visited_plane[start] = true;
            let base_n = normals[start];
            let base_tag = self.triangles[start].tag;
            let base_d = base_n[0] * centroids[start][0]
                + base_n[1] * centroids[start][1]
                + base_n[2] * centroids[start][2];

            let mut queue = VecDeque::new();
            queue.push_back(start);
            let mut total_area = 0.0;
            let mut weighted_c = [0.0; 3];
            let mut count = 0usize;

            while let Some(cur) = queue.pop_front() {
                let a = areas[cur];
                total_area += a;
                weighted_c[0] += centroids[cur][0] * a;
                weighted_c[1] += centroids[cur][1] * a;
                weighted_c[2] += centroids[cur][2] * a;
                count += 1;

                for &(nb, _) in &adj[cur] {
                    if visited_plane[nb] || self.triangles[nb].tag != base_tag {
                        continue;
                    }
                    let nn = normals[nb];
                    let dot = base_n[0] * nn[0] + base_n[1] * nn[1] + base_n[2] * nn[2];
                    if dot < 0.9995 {
                        continue;
                    }
                    let nd = base_n[0] * centroids[nb][0]
                        + base_n[1] * centroids[nb][1]
                        + base_n[2] * centroids[nb][2];
                    if (nd - base_d).abs() > 0.01 {
                        continue;
                    }
                    visited_plane[nb] = true;
                    queue.push_back(nb);
                }
            }

            if total_area < 1e-5 {
                continue;
            }
            let origin_mm = [
                weighted_c[0] / total_area,
                weighted_c[1] / total_area,
                weighted_c[2] / total_area,
            ];

            // Classify 45° / angled chamfer faces
            let max_axis_cos = base_n[0].abs().max(base_n[1].abs()).max(base_n[2].abs());
            let angle_to_cardinal = max_axis_cos.clamp(-1.0, 1.0).acos().to_degrees();
            if base_tag == TAG_CHAMFER
                || (angle_to_cardinal >= 20.0 && angle_to_cardinal <= 65.0 && base_tag != TAG_RAW)
            {
                index.chamfers.push(ChamferBevelFeature {
                    normal: base_n,
                    origin_mm,
                    bevel_angle_deg: angle_to_cardinal,
                    area_mm2: total_area,
                });
            }

            index.planar_faces.push(PlanarFaceFeature {
                normal: base_n,
                origin_mm,
                area_mm2: total_area,
                tag: base_tag,
                tri_count: count,
            });
        }

        // 2. Cylindrical bores & bosses: smooth curved facet strips perpendicular to a shared axis
        let mut visited_cyl = vec![false; n_tris];
        for start in 0..n_tris {
            if visited_cyl[start] || areas[start] < 1e-7 {
                continue;
            }
            // Look for an adjacent triangle with smooth dihedral angle (3°..45°) to determine candidate axis
            let n0 = normals[start];
            let mut seed_axis: Option<[f64; 3]> = None;
            for &(nb, _) in &adj[start] {
                if self.triangles[nb].tag != self.triangles[start].tag {
                    continue;
                }
                let n1 = normals[nb];
                let dot = (n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2]).clamp(-1.0, 1.0);
                // cos(3°) ≈ 0.9986, cos(48°) ≈ 0.669
                if dot > 0.65 && dot < 0.999 {
                    let cx = n0[1] * n1[2] - n0[2] * n1[1];
                    let cy = n0[2] * n1[0] - n0[0] * n1[2];
                    let cz = n0[0] * n1[1] - n0[1] * n1[0];
                    let clen = (cx * cx + cy * cy + cz * cz).sqrt();
                    if clen > 1e-6 {
                        let mut ax = [cx / clen, cy / clen, cz / clen];
                        // Canonicalize axis direction
                        if ax[2] < -1e-4
                            || (ax[2].abs() <= 1e-4 && ax[1] < -1e-4)
                            || (ax[2].abs() <= 1e-4 && ax[1].abs() <= 1e-4 && ax[0] < 0.0)
                        {
                            ax = [-ax[0], -ax[1], -ax[2]];
                        }
                        seed_axis = Some(ax);
                        break;
                    }
                }
            }
            let Some(axis) = seed_axis else {
                continue;
            };
            // Ensure start normal is perpendicular to axis (cylinder wall, not cone)
            let n0_dot_ax = n0[0] * axis[0] + n0[1] * axis[1] + n0[2] * axis[2];
            if n0_dot_ax.abs() > 0.05 {
                continue;
            }

            // BFS all smoothly connected wall triangles perpendicular to `axis`
            let mut group = Vec::new();
            let mut queue = VecDeque::new();
            visited_cyl[start] = true;
            queue.push_back(start);
            let base_tag = self.triangles[start].tag;

            while let Some(cur) = queue.pop_front() {
                group.push(cur);
                let nc = normals[cur];
                for &(nb, _) in &adj[cur] {
                    if visited_cyl[nb] || self.triangles[nb].tag != base_tag {
                        continue;
                    }
                    let nn = normals[nb];
                    let ax_dot = nn[0] * axis[0] + nn[1] * axis[1] + nn[2] * axis[2];
                    if ax_dot.abs() > 0.05 {
                        continue;
                    }
                    let dot = nc[0] * nn[0] + nc[1] * nn[1] + nc[2] * nn[2];
                    if dot > 0.65 {
                        visited_cyl[nb] = true;
                        queue.push_back(nb);
                    }
                }
            }

            if group.len() < 8 {
                continue;
            }

            // Project unique vertices of `group` onto plane perpendicular to `axis` and fit exact circle (Kåsa least squares)
            let ref_v = if axis[0].abs() < 0.9 {
                [1.0, 0.0, 0.0]
            } else {
                [0.0, 1.0, 0.0]
            };
            let b1_raw = [
                axis[1] * ref_v[2] - axis[2] * ref_v[1],
                axis[2] * ref_v[0] - axis[0] * ref_v[2],
                axis[0] * ref_v[1] - axis[1] * ref_v[0],
            ];
            let b1_len =
                (b1_raw[0] * b1_raw[0] + b1_raw[1] * b1_raw[1] + b1_raw[2] * b1_raw[2]).sqrt();
            let b1 = [b1_raw[0] / b1_len, b1_raw[1] / b1_len, b1_raw[2] / b1_len];
            let b2 = [
                axis[1] * b1[2] - axis[2] * b1[1],
                axis[2] * b1[0] - axis[0] * b1[2],
                axis[0] * b1[1] - axis[1] * b1[0],
            ];

            let mut unique_v: HashSet<u32> = HashSet::new();
            let mut pts2: Vec<[f64; 2]> = Vec::new();
            let mut axial_min = f64::INFINITY;
            let mut axial_max = f64::NEG_INFINITY;

            for &ti in &group {
                for &vi in &self.triangles[ti].v {
                    if unique_v.insert(vi) {
                        let p = pt_um_to_mm(self.vertices[vi as usize]);
                        let u = p[0] * b1[0] + p[1] * b1[1] + p[2] * b1[2];
                        let v = p[0] * b2[0] + p[1] * b2[1] + p[2] * b2[2];
                        let w = p[0] * axis[0] + p[1] * axis[1] + p[2] * axis[2];
                        pts2.push([u, v]);
                        if w < axial_min {
                            axial_min = w;
                        }
                        if w > axial_max {
                            axial_max = w;
                        }
                    }
                }
            }

            if let Some((cu, cv, r, max_err)) = fit_circle_2d(&pts2) {
                if r > 0.05 && max_err < (r * 0.03).max(0.03) {
                    let mid_w = 0.5 * (axial_min + axial_max);
                    let center_mm = [
                        b1[0] * cu + b2[0] * cv + axis[0] * mid_w,
                        b1[1] * cu + b2[1] * cv + axis[1] * mid_w,
                        b1[2] * cu + b2[2] * cv + axis[2] * mid_w,
                    ];
                    // Determine bore (concave: normals point TOWARD axis) vs boss (convex: normals point AWAY)
                    let mut inward_votes = 0i32;
                    for &ti in &group {
                        let c = centroids[ti];
                        let radial = [
                            c[0] - center_mm[0],
                            c[1] - center_mm[1],
                            c[2] - center_mm[2],
                        ];
                        let d = radial[0] * normals[ti][0]
                            + radial[1] * normals[ti][1]
                            + radial[2] * normals[ti][2];
                        if d < 0.0 {
                            inward_votes += 1;
                        } else {
                            inward_votes -= 1;
                        }
                    }
                    index.cylinders.push(CylinderFeature {
                        axis,
                        center_mm,
                        radius_mm: r,
                        axial_min_mm: axial_min,
                        axial_max_mm: axial_max,
                        is_bore: inward_votes > 0,
                        tag: base_tag,
                    });
                }
            }
        }

        // 3. Sharp crease edges
        index.crease_edges = self.extract_crease_features(DEFAULT_CREASE_COS_THRESHOLD);
        index
    }

    /// Pack into flat WebGL-ready `f32` buffers (positions, normals, tags, crease edges).
    pub fn to_render_buffers(&self, crease_cos: f64) -> ExactRenderMesh {
        let tri_count = self.triangles.len();
        let mut positions = Vec::with_capacity(tri_count * 9);
        let mut normals = Vec::with_capacity(tri_count * 9);
        let mut tags = Vec::with_capacity(tri_count);

        for t in &self.triangles {
            let a = self.vertices[t.v[0] as usize];
            let b = self.vertices[t.v[1] as usize];
            let c = self.vertices[t.v[2] as usize];
            let (n, _) = tri_normal_area(a, b, c);
            let am = pt_um_to_mm(a);
            let bm = pt_um_to_mm(b);
            let cm = pt_um_to_mm(c);

            positions.extend_from_slice(&[
                am[0] as f32, am[1] as f32, am[2] as f32,
                bm[0] as f32, bm[1] as f32, bm[2] as f32,
                cm[0] as f32, cm[1] as f32, cm[2] as f32,
            ]);
            let nf = [n[0] as f32, n[1] as f32, n[2] as f32];
            normals.extend_from_slice(&nf);
            normals.extend_from_slice(&nf);
            normals.extend_from_slice(&nf);
            tags.push(t.tag);
        }

        let edges = self.extract_crease_edges(crease_cos);
        let edge_count = edges.len();
        let mut crease_edges = Vec::with_capacity(edge_count * 6);
        for [a, b] in edges {
            crease_edges.extend_from_slice(&[
                a[0] as f32, a[1] as f32, a[2] as f32,
                b[0] as f32, b[1] as f32, b[2] as f32,
            ]);
        }

        ExactRenderMesh {
            tri_count,
            edge_count,
            positions,
            normals,
            tags,
            crease_edges,
        }
    }
}

/// Algebraic Kåsa circle fit in 2D: returns `(cx, cy, radius, max_radial_error)`.
fn fit_circle_2d(pts: &[[f64; 2]]) -> Option<(f64, f64, f64, f64)> {
    let n = pts.len() as f64;
    if pts.len() < 4 {
        return None;
    }
    let (mut mx, mut my) = (0.0, 0.0);
    for &[x, y] in pts {
        mx += x;
        my += y;
    }
    mx /= n;
    my /= n;

    let (mut suu, mut suv, mut svv, mut suuu, mut svvv, mut suvv, mut svuu) =
        (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for &[x, y] in pts {
        let u = x - mx;
        let v = y - my;
        let uu = u * u;
        let vv = v * v;
        suu += uu;
        suv += u * v;
        svv += vv;
        suuu += uu * u;
        svvv += vv * v;
        suvv += u * vv;
        svuu += v * uu;
    }

    let det = suu * svv - suv * suv;
    if det.abs() < 1e-10 {
        return None;
    }
    let rhs1 = 0.5 * (suuu + suvv);
    let rhs2 = 0.5 * (svvv + svuu);
    let uc = (rhs1 * svv - rhs2 * suv) / det;
    let vc = (suu * rhs2 - suv * rhs1) / det;

    let cx = mx + uc;
    let cy = my + vc;
    let r = (uc * uc + vc * vc + (suu + svv) / n).sqrt();
    if !r.is_finite() || r <= 1e-6 {
        return None;
    }
    let mut max_err = 0.0f64;
    for &[x, y] in pts {
        let d = ((x - cx).hypot(y - cy) - r).abs();
        if d > max_err {
            max_err = d;
        }
    }
    Some((cx, cy, r, max_err))
}

// ============================================================================
// 8. UNIT TESTS
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn bigint_and_exact_rat_arithmetic() {
        let a = BigInt::from_i128(1_000_000_000_000_000_000_000_000_i128);
        let b = BigInt::from_i128(-333_333_333_333_333_333_333_333_i128);
        let p = a.mul(&b);
        let r = ExactRat::from_big_ratio(p, a.clone());
        assert_eq!(r, ExactRat::from_i128_ratio(-333_333_333_333_333_333_333_333_i128, 1));

        let x = ExactRat::from_i128_ratio(1, 3);
        let y = ExactRat::from_i128_ratio(1, 6);
        assert_eq!(x.add(&y), ExactRat::from_i128_ratio(1, 2));
        assert_eq!(x.sub(&y), ExactRat::from_i128_ratio(1, 6));
        assert_eq!(x.div(&y), ExactRat::from_i64(2));
    }

    #[test]
    fn primitives_are_watertight_and_exact_volume() {
        let bx = ExactSolid3D::from_box([0.0, 0.0, -20.0], [100.0, 50.0, 0.0], TAG_RAW);
        assert!(bx.is_watertight_manifold());
        assert!((bx.volume_mm3() - 100_000.0).abs() < 1e-6);

        let outer = [[0.0, 0.0], [40.0, 0.0], [40.0, 30.0], [0.0, 30.0]];
        let hole = vec![[10.0, 10.0], [30.0, 10.0], [30.0, 20.0], [10.0, 20.0]];
        let prism = ExactSolid3D::from_polygon_prism(&outer, &[hole], -10.0, 0.0, TAG_FLOOR);
        assert!(prism.is_watertight_manifold(), "{:?}", prism.manifold_report());
        assert!((prism.volume_mm3() - (40.0 * 30.0 - 20.0 * 10.0) * 10.0).abs() < 1e-3);

        let cyl = ExactSolid3D::from_cylinder(0.0, 0.0, 10.0, -20.0, 0.0, 32, TAG_HOLE);
        assert!(cyl.is_watertight_manifold());

        let cap = ExactSolid3D::from_capsule_prism(0.0, 0.0, 20.0, 0.0, 5.0, -10.0, 0.0, 24, TAG_WALL);
        assert!(cap.is_watertight_manifold());

        let cone = ExactSolid3D::from_frustum(0.0, 0.0, -5.0, 0.0, 0.0, 5.0, 24, TAG_HOLE);
        assert!(cone.is_watertight_manifold());

        let chamfer = ExactSolid3D::from_chamfer_sweep(
            [0.0, 0.0],
            [20.0, 0.0],
            -1.0,
            0.5,
            0.0,
            1.5,
            16,
            TAG_CHAMFER,
        );
        assert!(chamfer.is_watertight_manifold());
    }

    #[test]
    fn basic_subtract_union_intersect_and_coplanar_flush() {
        let stock = ExactSolid3D::from_box([0.0, 0.0, -20.0], [50.0, 50.0, 0.0], TAG_RAW);
        // Flush top face-mill at exact Z = 0!
        let face_cut = ExactSolid3D::from_box([-5.0, -5.0, -2.0], [55.0, 55.0, 0.0], TAG_FLOOR);
        let faced = stock.subtract(&face_cut);
        assert!(faced.is_watertight_manifold(), "{:?}", faced.manifold_report());
        assert!((faced.volume_mm3() - 50.0 * 50.0 * 18.0).abs() < 1e-3);

        // Centered through-hole flush with top and bottom
        let bore = ExactSolid3D::from_cylinder(25.0, 25.0, 5.0, -20.0, 0.0, 24, TAG_HOLE);
        let drilled = faced.subtract(&bore);
        assert!(drilled.is_watertight_manifold(), "{:?}", drilled.manifold_report());
        let expected_vol = 50.0 * 50.0 * 18.0 - bore.volume_mm3() * (18.0 / 20.0);
        assert!(
            (drilled.volume_mm3() - expected_vol).abs() < 0.05,
            "got {} expected {}",
            drilled.volume_mm3(),
            expected_vol
        );

        // Union & intersect of overlapping boxes
        let a = ExactSolid3D::from_box([0.0, 0.0, 0.0], [10.0, 10.0, 10.0], TAG_RAW);
        let b = ExactSolid3D::from_box([5.0, 0.0, 0.0], [15.0, 10.0, 10.0], TAG_WALL);
        let u = a.union(&b);
        assert!(u.is_watertight_manifold(), "{:?}", u.manifold_report());
        assert!((u.volume_mm3() - 1500.0).abs() < 1e-3);

        let inter = a.intersect(&b);
        assert!(inter.is_watertight_manifold(), "{:?}", inter.manifold_report());
        assert!((inter.volume_mm3() - 500.0).abs() < 1e-3);
    }

    #[test]
    fn setup_transform_roundtrip_and_feature_index() {
        let stock = ExactSolid3D::from_box([0.0, 0.0, -20.0], [60.0, 40.0, 0.0], TAG_RAW);
        let bore = ExactSolid3D::from_cylinder(30.0, 20.0, 6.0, -25.0, 5.0, 32, TAG_HOLE);
        let part = stock.subtract(&bore);
        assert!(part.is_watertight_manifold());

        let idx = part.extract_feature_index();
        assert!(!idx.planar_faces.is_empty());
        assert!(!idx.crease_edges.is_empty());
        assert!(
            idx.cylinders.iter().any(|c| c.is_bore && (c.radius_mm - 6.0).abs() < 0.05),
            "expected Ø12mm bore in {:?}",
            idx.cylinders
        );

        for flip in &["stand_left_up", "stand_right_up", "stand_back_up", "flip_180"] {
            let xf = SetupTransform::from_flip(flip);
            let rot = part.transformed(&xf);
            assert!(rot.is_watertight_manifold());
            assert!((rot.volume_mm3() - part.volume_mm3()).abs() < 1e-6);
            let back = rot.transformed(&xf.inverse());
            assert!((back.volume_mm3() - part.volume_mm3()).abs() < 1e-6);
        }
    }
}
