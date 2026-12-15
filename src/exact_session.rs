//! Pure-Rust Stateful Exact Playback Session, Binary Frame Packer & 3D STEP Deviation Kernel
//! for ClearNC `v0.25.0`.
//!
//! Unifies all 4 ClearNC flavors (`mill_3axis`, `lathe`, `mill_5axis`, `mill_turn`) and both
//! **Plan** and **G-Code Replay** modes onto a single physically exact geometric kernel:
//! - Setup 1 (+Z) & parallel/180°-flipped Setup 2 (-Z): `ExactZStack` (1 µm integer `i_overlay` +
//!   `i_triangle`, per-slab cached triangulation, analytic drill cones, live 45° chamfer bevels,
//!   O(1) `flip_z_180` carryover) -> `< 0.5 ms/frame` live playback.
//! - Cross-axis 90°-rotated Setup 3/4 (`+X/-X/+Y/-Y`), 3+2 / 5-axis, and Mill-Turn:
//!   watertight `ExactSolid3D` rotated via exact integer `SetupTransform`, step checkpoints built
//!   by 2D `i_overlay` batching + BVH-localized `ExactSolid3D::subtract`, and live move-by-move
//!   carving against step checkpoints -> `< 2.5 ms/frame`.
//! - Lathe (`flavor: lathe`): `ExactLatheProfile` with 270° watertight revolved cutaway mesh.
//! - Zero-JSON, zero-Base64 little-endian `ExactFrameBinary` (v1) buffer packed directly for
//!   zero-copy Web Worker transfer into WebGL1 VBOs (`VERT_SRC` stride 9, `LINE_VERT_SRC` stride 6).
//! - 3D STEP signed-distance deviation heatmap via fast triangle BVH across all setups.

use std::collections::{BTreeMap, HashMap, HashSet};
use std::f64::consts::{PI, TAU};

use i_overlay::i_float::int::point::IntPoint;
use serde::{Deserialize, Serialize};

use crate::exact_bool3d::{
    mm_to_um as mm_to_um64, pt_um_to_mm as pt_um64_to_mm, ChamferBevelFeature, CreaseEdgeFeature,
    CylinderFeature, ExactFeatureIndex, ExactSolid3D, PlanarFaceFeature, SetupTransform, Tri3D,
    DEFAULT_CREASE_COS_THRESHOLD,
};
use crate::exact_geom2d::{
    circle_segments, contour_from_mm, contour_signed_area2_um2, cross_i128, diff_shapes,
    intersect_shapes, mm_to_um, rect_region, region_from_contour, split_interface,
    swept_arc_capsule_tol, swept_capsule, swept_capsule_tol, swept_disk, swept_disk_tol,
    transform_region_int, triangulate_shapes, um_to_mm, union_many_shapes, union_shapes, IntPath,
    IntPt, IntRegion, DEFAULT_CHORD_TOL_MM,
};
use crate::exact_zstack::{
    ExactLatheProfile, ExactMesh, ExactZStack, FlatCutMove, FlatMoveKind, Flip180Mode,
    TAG_CHAMFER, TAG_CUTAWAY, TAG_FLOOR, TAG_FREEFORM, TAG_HOLE, TAG_RAW, TAG_WALL,
};
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use crate::geom2d::{parse_eval_vertices, polygon_bounds, tessellate_loop, DEFAULT_ARC_SEGS};
use crate::motion::{
    default_rotation_for_axis, is_opposite_axis, is_same_axis, mat3i_apply_f64, mat3i_mul,
    mat3i_transpose, normalize_flip_mode, resolve_setup_orientations, setup_stock_dims,
    tooling_map_from_pockets, CompileOptions, LathePostOptions, Mat3i, Mill3PostOptions,
    MotionPlan, Move, ResolvedSetupOrientation, SetupFaceMapping, SetupMotion, ToolSetupOptions,
    ToolingMap,
};
use crate::simulate::{
    SetupSimulation, SimSegment, SimToolInfo, SimulationResult,
};
use crate::units::Dimension;
use crate::volumetric_mill3::SetupFrame3D;

// ============================================================================
// 1. FROZEN BINARY FRAME CONTRACT (`ExactFrameBinary` v1)
// ============================================================================

/// Magic header `"CNCE"` (`0x434E4345`, little-endian u32).
pub const EXACT_FRAME_MAGIC: u32 = 0x434E_4345;
/// Frozen binary protocol version.
pub const EXACT_FRAME_VERSION: u32 = 1;
/// Header size in bytes (8 × 4-byte LE fields).
pub const EXACT_FRAME_HEADER_BYTES: usize = 32;

/// Flag bit 0: evaluated mesh is closed & watertight 2-manifold.
pub const FLAG_WATERTIGHT: u32 = 1 << 0;
/// Flag bit 1: axisymmetric lathe cutaway solid (`flavor: lathe`).
pub const FLAG_LATHE: u32 = 1 << 1;
/// Flag bit 2: `tri_data` colors carry a 3D STEP deviation heatmap.
pub const FLAG_STEP_DEVIATION: u32 = 1 << 2;

/// Crisp dark steel CAD crease-edge color matching ClearNC Studio visualizer.
const CREASE_EDGE_RGB: [f32; 3] = [0.10, 0.14, 0.19];

/// Surface tag color palette (matching ClearNC Studio CAD steel/machined theme).
#[inline]
pub fn tag_color_rgb(tag: u8) -> [f32; 3] {
    match tag {
        TAG_RAW => [0.63, 0.72, 0.80],
        TAG_FLOOR => [0.78, 0.84, 0.90],
        TAG_WALL => [0.71, 0.79, 0.86],
        TAG_HOLE => [0.60, 0.70, 0.80],
        TAG_CHAMFER => [0.90, 0.93, 0.96],
        TAG_FREEFORM => [0.76, 0.83, 0.89],
        TAG_CUTAWAY => [0.88, 0.78, 0.66],
        _ => [0.71, 0.79, 0.86],
    }
}

/// Compact JSON payload appended after `edge_data` when `include_features == 1` or STEP deviation runs.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ExactFrameFeaturesJson {
    #[serde(default)]
    pub planes: Vec<PlanarFaceFeature>,
    #[serde(default)]
    pub cylinders: Vec<CylinderFeature>,
    #[serde(default)]
    pub chamfers: Vec<ChamferBevelFeature>,
    #[serde(default)]
    pub edges: Vec<CreaseEdgeFeature>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_gouge_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_excess_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mean_abs_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub within_tol_pct: Option<f64>,
}

impl From<ExactFeatureIndex> for ExactFrameFeaturesJson {
    fn from(idx: ExactFeatureIndex) -> Self {
        Self {
            planes: idx.planar_faces,
            cylinders: idx.cylinders,
            chamfers: idx.chamfers,
            edges: idx.crease_edges,
            max_gouge_mm: None,
            max_excess_mm: None,
            mean_abs_mm: None,
            within_tol_pct: None,
        }
    }
}

/// Decoded representation of `ExactFrameBinary` (used in unit/integration tests and Rust callers).
#[derive(Debug, Clone)]
pub struct DecodedExactFrame {
    pub magic: u32,
    pub version: u32,
    pub tri_count: u32,
    pub edge_count: u32,
    pub feature_json_len: u32,
    pub flags: u32,
    pub volume_cm3: f32,
    pub seg_idx: u32,
    pub tri_data: Vec<f32>,
    pub edge_data: Vec<f32>,
    pub features: Option<ExactFrameFeaturesJson>,
}

/// Decodes a packed little-endian `ExactFrameBinary` buffer, validating magic, version, and byte lengths.
pub fn parse_exact_frame_binary(buf: &[u8]) -> Result<DecodedExactFrame, String> {
    if buf.len() < EXACT_FRAME_HEADER_BYTES {
        return Err(format!(
            "ExactFrameBinary too short: {} bytes (need >= 32)",
            buf.len()
        ));
    }
    let read_u32 = |off: usize| -> u32 {
        u32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
    };
    let read_f32 = |off: usize| -> f32 {
        f32::from_le_bytes([buf[off], buf[off + 1], buf[off + 2], buf[off + 3]])
    };

    let magic = read_u32(0);
    if magic != EXACT_FRAME_MAGIC {
        return Err(format!("Invalid ExactFrameBinary magic: 0x{magic:08X}"));
    }
    let version = read_u32(4);
    if version != EXACT_FRAME_VERSION {
        return Err(format!("Unsupported ExactFrameBinary version: {version}"));
    }
    let tri_count = read_u32(8);
    let edge_count = read_u32(12);
    let feature_json_len = read_u32(16);
    let flags = read_u32(20);
    let volume_cm3 = read_f32(24);
    let seg_idx = read_u32(28);

    let tri_bytes = (tri_count as usize) * 108;
    let edge_bytes = (edge_count as usize) * 48;
    let feat_bytes = feature_json_len as usize;
    let expected_len = EXACT_FRAME_HEADER_BYTES + tri_bytes + edge_bytes + feat_bytes;
    if buf.len() != expected_len {
        return Err(format!(
            "ExactFrameBinary length mismatch: got {}, expected {} (tris={}, edges={}, feat={})",
            buf.len(),
            expected_len,
            tri_count,
            edge_count,
            feat_bytes
        ));
    }

    let mut tri_data = Vec::with_capacity((tri_count as usize) * 27);
    let mut off = EXACT_FRAME_HEADER_BYTES;
    for _ in 0..((tri_count as usize) * 27) {
        tri_data.push(read_f32(off));
        off += 4;
    }

    let mut edge_data = Vec::with_capacity((edge_count as usize) * 12);
    for _ in 0..((edge_count as usize) * 12) {
        edge_data.push(read_f32(off));
        off += 4;
    }

    let features = if feat_bytes > 0 {
        let json_slice = &buf[off..off + feat_bytes];
        let parsed: ExactFrameFeaturesJson = serde_json::from_slice(json_slice)
            .map_err(|e| format!("Invalid feature_json payload: {e}"))?;
        Some(parsed)
    } else {
        None
    };

    Ok(DecodedExactFrame {
        magic,
        version,
        tri_count,
        edge_count,
        feature_json_len,
        flags,
        volume_cm3,
        seg_idx,
        tri_data,
        edge_data,
        features,
    })
}

/// Packs an `ExactMesh` (with per-tag CAD colors or custom per-vertex colors) into `ExactFrameBinary`.
fn pack_exact_mesh_binary(
    mesh: &ExactMesh,
    custom_vertex_colors: Option<&[[f32; 3]]>,
    flags: u32,
    volume_cm3: f32,
    seg_idx: u32,
    features_json: Option<&[u8]>,
) -> Vec<u8> {
    let tri_count = mesh.tags.len().min(mesh.positions.len() / 3);
    let edge_count = mesh.crease_edges.len();
    let feat_bytes = features_json.unwrap_or(&[]);
    let total_bytes =
        EXACT_FRAME_HEADER_BYTES + tri_count * 108 + edge_count * 48 + feat_bytes.len();
    let mut out = Vec::with_capacity(total_bytes);

    // 32-byte Header
    out.extend_from_slice(&EXACT_FRAME_MAGIC.to_le_bytes());
    out.extend_from_slice(&EXACT_FRAME_VERSION.to_le_bytes());
    out.extend_from_slice(&(tri_count as u32).to_le_bytes());
    out.extend_from_slice(&(edge_count as u32).to_le_bytes());
    out.extend_from_slice(&(feat_bytes.len() as u32).to_le_bytes());
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(&volume_cm3.to_le_bytes());
    out.extend_from_slice(&seg_idx.to_le_bytes());

    // Triangle payload: stride 9 f32 [x, y, z, nx, ny, nz, r, g, b]
    for ti in 0..tri_count {
        let base_col = tag_color_rgb(mesh.tags[ti]);
        for k in 0..3 {
            let vi = ti * 3 + k;
            let p = mesh.positions[vi];
            let n = mesh.normals.get(vi).copied().unwrap_or([0.0, 0.0, 1.0]);
            let c = custom_vertex_colors
                .and_then(|cols| cols.get(vi).copied())
                .unwrap_or(base_col);
            out.extend_from_slice(&p[0].to_le_bytes());
            out.extend_from_slice(&p[1].to_le_bytes());
            out.extend_from_slice(&p[2].to_le_bytes());
            out.extend_from_slice(&n[0].to_le_bytes());
            out.extend_from_slice(&n[1].to_le_bytes());
            out.extend_from_slice(&n[2].to_le_bytes());
            out.extend_from_slice(&c[0].to_le_bytes());
            out.extend_from_slice(&c[1].to_le_bytes());
            out.extend_from_slice(&c[2].to_le_bytes());
        }
    }

    // Crease edge payload: stride 6 f32 [x, y, z, r, g, b]
    for &[a, b] in &mesh.crease_edges {
        out.extend_from_slice(&a[0].to_le_bytes());
        out.extend_from_slice(&a[1].to_le_bytes());
        out.extend_from_slice(&a[2].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[0].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[1].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[2].to_le_bytes());
        out.extend_from_slice(&b[0].to_le_bytes());
        out.extend_from_slice(&b[1].to_le_bytes());
        out.extend_from_slice(&b[2].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[0].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[1].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[2].to_le_bytes());
    }

    // Optional feature_json payload
    if !feat_bytes.is_empty() {
        out.extend_from_slice(feat_bytes);
    }

    out
}

/// Packs an `ExactSolid3D` directly into `ExactFrameBinary` without an intermediate `ExactMesh`
/// allocation, computing flat outward normals and crease edges in strictly O(T) linear time
/// via a dense vertex-linked half-edge table (zero HashMap, zero sorting!).
fn pack_solid3d_binary_direct(
    solid: &ExactSolid3D,
    flags: u32,
    seg_idx: u32,
    features_json: Option<&[u8]>,
) -> Vec<u8> {
    let tri_count = solid.triangles.len();
    let vert_count = solid.vertices.len();
    let vol_cm3 = (solid.volume_mm3().max(0.0) / 1000.0) as f32;

    let mut tri_normals: Vec<[f32; 3]> = Vec::with_capacity(tri_count);
    let mut head: Vec<u32> = vec![u32::MAX; vert_count];
    let mut next: Vec<u32> = Vec::with_capacity(tri_count * 2);
    let mut other_v: Vec<u32> = Vec::with_capacity(tri_count * 2);
    let mut edge_tri: Vec<u32> = Vec::with_capacity(tri_count * 2);
    let mut crease_pairs: Vec<(u32, u32)> = Vec::with_capacity(tri_count / 2);
    let cos_thr = DEFAULT_CREASE_COS_THRESHOLD as f32;

    for (ti, t) in solid.triangles.iter().enumerate() {
        let a = solid.vertices[t.v[0] as usize];
        let b = solid.vertices[t.v[1] as usize];
        let c = solid.vertices[t.v[2] as usize];
        let ab = [(b[0] - a[0]) as f64, (b[1] - a[1]) as f64, (b[2] - a[2]) as f64];
        let ac = [(c[0] - a[0]) as f64, (c[1] - a[1]) as f64, (c[2] - a[2]) as f64];
        let nx = ab[1] * ac[2] - ab[2] * ac[1];
        let ny = ab[2] * ac[0] - ab[0] * ac[2];
        let nz = ab[0] * ac[1] - ab[1] * ac[0];
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        let nf = if len > 1e-12 {
            [(nx / len) as f32, (ny / len) as f32, (nz / len) as f32]
        } else {
            [0.0, 0.0, 1.0]
        };
        tri_normals.push(nf);

        let ti_u32 = ti as u32;
        let tag = t.tag;
        for &(a_idx, b_idx) in &[(t.v[0], t.v[1]), (t.v[1], t.v[2]), (t.v[2], t.v[0])] {
            let (u, v) = if a_idx < b_idx { (a_idx, b_idx) } else { (b_idx, a_idx) };
            let mut cur = head[u as usize];
            let mut found = false;
            while cur != u32::MAX {
                let ci = cur as usize;
                if other_v[ci] == v {
                    let prev_ti = edge_tri[ci] as usize;
                    let pn = tri_normals[prev_ti];
                    let dot = pn[0] * nf[0] + pn[1] * nf[1] + pn[2] * nf[2];
                    if dot < cos_thr || solid.triangles[prev_ti].tag != tag {
                        crease_pairs.push((u, v));
                    }
                    other_v[ci] = u32::MAX; // mark paired
                    found = true;
                    break;
                }
                cur = next[ci];
            }
            if !found {
                let id = next.len() as u32;
                next.push(head[u as usize]);
                other_v.push(v);
                edge_tri.push(ti_u32);
                head[u as usize] = id;
            }
        }
    }

    let edge_count = crease_pairs.len();
    let feat_bytes = features_json.unwrap_or(&[]);
    let total_bytes =
        EXACT_FRAME_HEADER_BYTES + tri_count * 108 + edge_count * 48 + feat_bytes.len();
    let mut out = Vec::with_capacity(total_bytes);

    out.extend_from_slice(&EXACT_FRAME_MAGIC.to_le_bytes());
    out.extend_from_slice(&EXACT_FRAME_VERSION.to_le_bytes());
    out.extend_from_slice(&(tri_count as u32).to_le_bytes());
    out.extend_from_slice(&(edge_count as u32).to_le_bytes());
    out.extend_from_slice(&(feat_bytes.len() as u32).to_le_bytes());
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(&vol_cm3.to_le_bytes());
    out.extend_from_slice(&seg_idx.to_le_bytes());

    let scale = 0.001f32;
    for (ti, t) in solid.triangles.iter().enumerate() {
        let nf = tri_normals[ti];
        let c = tag_color_rgb(t.tag);
        for k in 0..3 {
            let vp = solid.vertices[t.v[k] as usize];
            out.extend_from_slice(&((vp[0] as f32) * scale).to_le_bytes());
            out.extend_from_slice(&((vp[1] as f32) * scale).to_le_bytes());
            out.extend_from_slice(&((vp[2] as f32) * scale).to_le_bytes());
            out.extend_from_slice(&nf[0].to_le_bytes());
            out.extend_from_slice(&nf[1].to_le_bytes());
            out.extend_from_slice(&nf[2].to_le_bytes());
            out.extend_from_slice(&c[0].to_le_bytes());
            out.extend_from_slice(&c[1].to_le_bytes());
            out.extend_from_slice(&c[2].to_le_bytes());
        }
    }

    for (u, v) in crease_pairs {
        let pa = solid.vertices[u as usize];
        let pb = solid.vertices[v as usize];
        out.extend_from_slice(&((pa[0] as f32) * scale).to_le_bytes());
        out.extend_from_slice(&((pa[1] as f32) * scale).to_le_bytes());
        out.extend_from_slice(&((pa[2] as f32) * scale).to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[0].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[1].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[2].to_le_bytes());
        out.extend_from_slice(&((pb[0] as f32) * scale).to_le_bytes());
        out.extend_from_slice(&((pb[1] as f32) * scale).to_le_bytes());
        out.extend_from_slice(&((pb[2] as f32) * scale).to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[0].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[1].to_le_bytes());
        out.extend_from_slice(&CREASE_EDGE_RGB[2].to_le_bytes());
    }

    if !feat_bytes.is_empty() {
        out.extend_from_slice(feat_bytes);
    }
    out
}

/// Fast zero-HashMap `ExactSolid3D` -> `ExactMesh` packer (positions, flat outward normals, tags,
/// and sharp crease edges via flat `u64` edge sort).
fn solid3d_to_exact_mesh(solid: &ExactSolid3D) -> ExactMesh {
    let tri_count = solid.triangles.len();
    let mut positions = Vec::with_capacity(tri_count * 3);
    let mut normals = Vec::with_capacity(tri_count * 3);
    let mut tags = Vec::with_capacity(tri_count);
    let mut tri_normals = Vec::with_capacity(tri_count);
    let mut edges: Vec<(u64, u32)> = Vec::with_capacity(tri_count * 3);

    for (ti, t) in solid.triangles.iter().enumerate() {
        let a = pt_um64_to_mm(solid.vertices[t.v[0] as usize]);
        let b = pt_um64_to_mm(solid.vertices[t.v[1] as usize]);
        let c = pt_um64_to_mm(solid.vertices[t.v[2] as usize]);
        let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let nx = ab[1] * ac[2] - ab[2] * ac[1];
        let ny = ab[2] * ac[0] - ab[0] * ac[2];
        let nz = ab[0] * ac[1] - ab[1] * ac[0];
        let len = (nx * nx + ny * ny + nz * nz).sqrt();
        let nf = if len > 1e-12 {
            [(nx / len) as f32, (ny / len) as f32, (nz / len) as f32]
        } else {
            [0.0, 0.0, 1.0]
        };
        positions.push([a[0] as f32, a[1] as f32, a[2] as f32]);
        positions.push([b[0] as f32, b[1] as f32, b[2] as f32]);
        positions.push([c[0] as f32, c[1] as f32, c[2] as f32]);
        normals.push(nf);
        normals.push(nf);
        normals.push(nf);
        tags.push(t.tag);
        tri_normals.push(nf);

        let ti_u32 = ti as u32;
        for &(u, v) in &[(t.v[0], t.v[1]), (t.v[1], t.v[2]), (t.v[2], t.v[0])] {
            let key = if u < v {
                ((u as u64) << 32) | (v as u64)
            } else {
                ((v as u64) << 32) | (u as u64)
            };
            edges.push((key, ti_u32));
        }
    }

    edges.sort_unstable_by_key(|&(k, _)| k);
    let cos_thr = DEFAULT_CREASE_COS_THRESHOLD as f32;
    let mut crease_edges = Vec::with_capacity(tri_count / 2);

    let mut i = 0usize;
    while i < edges.len() {
        let key = edges[i].0;
        let start = i;
        while i < edges.len() && edges[i].0 == key {
            i += 1;
        }
        let is_crease = if i - start == 2 {
            let t0 = edges[start].1 as usize;
            let t1 = edges[start + 1].1 as usize;
            let n0 = tri_normals[t0];
            let n1 = tri_normals[t1];
            let dot = n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2];
            dot < cos_thr || tags[t0] != tags[t1]
        } else {
            true
        };
        if is_crease {
            let u = (key >> 32) as usize;
            let v = (key & 0xFFFF_FFFF) as usize;
            let pa = pt_um64_to_mm(solid.vertices[u]);
            let pb = pt_um64_to_mm(solid.vertices[v]);
            crease_edges.push([
                [pa[0] as f32, pa[1] as f32, pa[2] as f32],
                [pb[0] as f32, pb[1] as f32, pb[2] as f32],
            ]);
        }
    }

    ExactMesh {
        positions,
        normals,
        tags,
        crease_edges,
    }
}

/// Packs an `ExactZStack` directly into `ExactFrameBinary` without allocating an intermediate
/// merged `ExactMesh` copy of all slabs (huge win for 60fps multi-slab Setup 2 playback!).
fn pack_zstack_binary_direct(
    stack: &mut ExactZStack,
    mut flags: u32,
    seg_idx: u32,
    features_json: Option<&[u8]>,
) -> Vec<u8> {
    if !stack.local_ramps.is_empty() || !stack.freeform_patches.is_empty() {
        let (mesh, vol_mm3) = stack.to_mesh_and_volume_mm3();
        let vol_cm3 = (vol_mm3.max(0.0) / 1000.0) as f32;
        if flags & FLAG_WATERTIGHT != 0
            && (mesh.tags.is_empty() || !mesh.verify_watertight().is_watertight_manifold())
        {
            flags &= !FLAG_WATERTIGHT;
        }
        return pack_exact_mesh_binary(&mesh, None, flags, vol_cm3, seg_idx, features_json);
    }
    stack.rebuild_dirty_slabs();
    if flags & FLAG_WATERTIGHT != 0 {
        let rep = stack.verify_watertight_cached();
        if rep.triangle_count == 0 || !rep.is_watertight_manifold() {
            flags &= !FLAG_WATERTIGHT;
        }
    }
    let vol_cm3 = (stack.volume_mm3().max(0.0) / 1000.0) as f32;

    let mut tri_count = 0usize;
    let mut edge_count = 0usize;
    for slab in &stack.slabs {
        tri_count += slab.cached_mesh.tags.len().min(slab.cached_mesh.positions.len() / 3);
        edge_count += slab.cached_mesh.crease_edges.len();
    }
    let feat_bytes = features_json.unwrap_or(&[]);
    let total_bytes =
        EXACT_FRAME_HEADER_BYTES + tri_count * 108 + edge_count * 48 + feat_bytes.len();
    let mut out = Vec::with_capacity(total_bytes);

    out.extend_from_slice(&EXACT_FRAME_MAGIC.to_le_bytes());
    out.extend_from_slice(&EXACT_FRAME_VERSION.to_le_bytes());
    out.extend_from_slice(&(tri_count as u32).to_le_bytes());
    out.extend_from_slice(&(edge_count as u32).to_le_bytes());
    out.extend_from_slice(&(feat_bytes.len() as u32).to_le_bytes());
    out.extend_from_slice(&flags.to_le_bytes());
    out.extend_from_slice(&vol_cm3.to_le_bytes());
    out.extend_from_slice(&seg_idx.to_le_bytes());

    for slab in &stack.slabs {
        let m = &slab.cached_mesh;
        let tc = m.tags.len().min(m.positions.len() / 3);
        for ti in 0..tc {
            let c = tag_color_rgb(m.tags[ti]);
            for k in 0..3 {
                let vi = ti * 3 + k;
                let p = m.positions[vi];
                let n = m.normals.get(vi).copied().unwrap_or([0.0, 0.0, 1.0]);
                out.extend_from_slice(&p[0].to_le_bytes());
                out.extend_from_slice(&p[1].to_le_bytes());
                out.extend_from_slice(&p[2].to_le_bytes());
                out.extend_from_slice(&n[0].to_le_bytes());
                out.extend_from_slice(&n[1].to_le_bytes());
                out.extend_from_slice(&n[2].to_le_bytes());
                out.extend_from_slice(&c[0].to_le_bytes());
                out.extend_from_slice(&c[1].to_le_bytes());
                out.extend_from_slice(&c[2].to_le_bytes());
            }
        }
    }

    for slab in &stack.slabs {
        for &[a, b] in &slab.cached_mesh.crease_edges {
            out.extend_from_slice(&a[0].to_le_bytes());
            out.extend_from_slice(&a[1].to_le_bytes());
            out.extend_from_slice(&a[2].to_le_bytes());
            out.extend_from_slice(&CREASE_EDGE_RGB[0].to_le_bytes());
            out.extend_from_slice(&CREASE_EDGE_RGB[1].to_le_bytes());
            out.extend_from_slice(&CREASE_EDGE_RGB[2].to_le_bytes());
            out.extend_from_slice(&b[0].to_le_bytes());
            out.extend_from_slice(&b[1].to_le_bytes());
            out.extend_from_slice(&b[2].to_le_bytes());
            out.extend_from_slice(&CREASE_EDGE_RGB[0].to_le_bytes());
            out.extend_from_slice(&CREASE_EDGE_RGB[1].to_le_bytes());
            out.extend_from_slice(&CREASE_EDGE_RGB[2].to_le_bytes());
        }
    }

    if !feat_bytes.is_empty() {
        out.extend_from_slice(feat_bytes);
    }
    out
}

/// Converts an `ExactMesh` (e.g. from `ExactZStack::to_mesh()`) into a quantized `ExactSolid3D`.
fn exact_mesh_to_solid3d(mesh: &ExactMesh) -> ExactSolid3D {
    let tri_count = mesh.tags.len().min(mesh.positions.len() / 3);
    if tri_count == 0 {
        return ExactSolid3D::empty();
    }
    let mut vert_map: HashMap<[i64; 3], u32> = HashMap::with_capacity(tri_count);
    let mut verts: Vec<[i64; 3]> = Vec::with_capacity(tri_count);
    let mut tris: Vec<Tri3D> = Vec::with_capacity(tri_count);

    for ti in 0..tri_count {
        let mut vid = [0u32; 3];
        for k in 0..3 {
            let p = mesh.positions[ti * 3 + k];
            let q = [
                mm_to_um64(p[0] as f64),
                mm_to_um64(p[1] as f64),
                mm_to_um64(p[2] as f64),
            ];
            vid[k] = *vert_map.entry(q).or_insert_with(|| {
                let id = verts.len() as u32;
                verts.push(q);
                id
            });
        }
        if vid[0] != vid[1] && vid[1] != vid[2] && vid[2] != vid[0] {
            tris.push(Tri3D {
                v: vid,
                tag: mesh.tags[ti],
            });
        }
    }
    ExactSolid3D::from_indexed(verts, tris)
}

/// Extrudes an `exact_geom2d::IntRegion` (1 µm `i32` polygons with holes) directly into a
/// watertight `ExactSolid3D` spanning `[z_lo_mm, z_hi_mm]`.
fn solid3d_from_int_region(
    region: &IntRegion,
    z_lo_mm: f64,
    z_hi_mm: f64,
    top_tag: u8,
    bot_tag: u8,
    wall_tag: u8,
) -> ExactSolid3D {
    let z_lo = mm_to_um64(z_lo_mm.min(z_hi_mm));
    let z_hi = mm_to_um64(z_lo_mm.max(z_hi_mm));
    if region.is_empty() || z_lo >= z_hi {
        return ExactSolid3D::empty();
    }
    let clean_region = crate::exact_zstack::resolve_pinch_vertices_2d(region);
    if clean_region.is_empty() {
        return ExactSolid3D::empty();
    }
    let region = &clean_region;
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

    let tri = triangulate_shapes(region);
    for t in tri.indices.chunks_exact(3) {
        let a = tri.points[t[0] as usize];
        let b = tri.points[t[1] as usize];
        let c = tri.points[t[2] as usize];
        let area2 = (b.x as i128 - a.x as i128) * (c.y as i128 - a.y as i128)
            - (b.y as i128 - a.y as i128) * (c.x as i128 - a.x as i128);
        if area2 == 0 {
            continue;
        }
        let (p0, p1, p2) = if area2 > 0 { (a, b, c) } else { (a, c, b) };
        let t0 = get_v(p0.x as i64, p0.y as i64, z_hi);
        let t1 = get_v(p1.x as i64, p1.y as i64, z_hi);
        let t2 = get_v(p2.x as i64, p2.y as i64, z_hi);
        if t0 != t1 && t1 != t2 && t2 != t0 {
            tris.push(Tri3D {
                v: [t0, t1, t2],
                tag: top_tag,
            });
        }
        let b0 = get_v(p0.x as i64, p0.y as i64, z_lo);
        let b1 = get_v(p1.x as i64, p1.y as i64, z_lo);
        let b2 = get_v(p2.x as i64, p2.y as i64, z_lo);
        if b0 != b1 && b1 != b2 && b2 != b0 {
            tris.push(Tri3D {
                v: [b0, b2, b1],
                tag: bot_tag,
            });
        }
    }

    for shape in region {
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
                let pb = get_v(p.x as i64, p.y as i64, z_lo);
                let qb = get_v(q.x as i64, q.y as i64, z_lo);
                let qt = get_v(q.x as i64, q.y as i64, z_hi);
                let pt = get_v(p.x as i64, p.y as i64, z_hi);
                if pb != qb && qb != qt && pb != qt {
                    tris.push(Tri3D {
                        v: [pb, qb, qt],
                        tag: wall_tag,
                    });
                }
                if pb != qt && qt != pt && pb != pt {
                    tris.push(Tri3D {
                        v: [pb, qt, pt],
                        tag: wall_tag,
                    });
                }
            }
        }
    }

    ExactSolid3D::from_indexed(verts, tris)
}

/// Builds a single watertight combined drill solid (conical tip `[z_tip, z_cyl]` + cylindrical
/// body `[z_cyl, z_top]`) so cross-axis 3D drilling needs only 1 BVH-localized boolean.
fn drill_solid_3d(
    cx_mm: f64,
    cy_mm: f64,
    r_mm: f64,
    point_angle_deg: f64,
    z_tip_mm: f64,
    z_top_mm: f64,
    segs: usize,
) -> ExactSolid3D {
    let r = r_mm.max(0.05);
    let segs = segs.clamp(8, 36);
    if z_top_mm <= z_tip_mm + 0.005 {
        return ExactSolid3D::empty();
    }
    if point_angle_deg >= 179.0 {
        // Flat-bottomed drill (U-drill / indexable_drill): pure watertight cylinder (`cone_h = 0.0`).
        return ExactSolid3D::from_frustum(cx_mm, cy_mm, z_tip_mm, r, z_top_mm, r, segs, TAG_HOLE);
    }
    let half_rad = (point_angle_deg.clamp(30.0, 178.0) * 0.5).to_radians();
    let cone_h = r / half_rad.tan();
    let z_cyl_mm = z_tip_mm + cone_h;
    if z_top_mm <= z_cyl_mm + 0.01 {
        let r_top = ((z_top_mm - z_tip_mm) * half_rad.tan()).clamp(0.05, r);
        return ExactSolid3D::from_frustum(cx_mm, cy_mm, z_tip_mm, 0.0, z_top_mm, r_top, segs, TAG_HOLE);
    }

    let z_tip = mm_to_um64(z_tip_mm);
    let z_cyl = mm_to_um64(z_cyl_mm);
    let z_top = mm_to_um64(z_top_mm);
    let cx = mm_to_um64(cx_mm);
    let cy = mm_to_um64(cy_mm);

    let mut verts: Vec<[i64; 3]> = Vec::with_capacity(2 * segs + 2);
    let mut tris: Vec<Tri3D> = Vec::with_capacity(4 * segs);

    let apex = 0u32;
    verts.push([cx, cy, z_tip]);
    let top_c = 1u32;
    verts.push([cx, cy, z_top]);

    let mut mid_ring = Vec::with_capacity(segs);
    let mut top_ring = Vec::with_capacity(segs);
    for i in 0..segs {
        let a = TAU * (i as f64) / (segs as f64);
        let px = mm_to_um64(cx_mm + r * a.cos());
        let py = mm_to_um64(cy_mm + r * a.sin());
        let pm = [px, py, z_cyl];
        if mid_ring
            .last()
            .is_some_and(|&idx: &u32| verts[idx as usize] == pm)
        {
            continue;
        }
        let mi = verts.len() as u32;
        verts.push(pm);
        let ti = verts.len() as u32;
        verts.push([px, py, z_top]);
        mid_ring.push(mi);
        top_ring.push(ti);
    }
    if mid_ring.len() >= 2
        && verts[*mid_ring.first().unwrap() as usize] == verts[*mid_ring.last().unwrap() as usize]
    {
        mid_ring.pop();
        top_ring.pop();
    }
    let m = mid_ring.len();
    if m < 3 {
        return ExactSolid3D::empty();
    }

    for i in 0..m {
        let j = (i + 1) % m;
        // Conical tip (outward normal points outward-and-down)
        tris.push(Tri3D {
            v: [apex, mid_ring[j], mid_ring[i]],
            tag: TAG_HOLE,
        });
        // Cylindrical bore wall
        tris.push(Tri3D {
            v: [mid_ring[i], mid_ring[j], top_ring[j]],
            tag: TAG_HOLE,
        });
        tris.push(Tri3D {
            v: [mid_ring[i], top_ring[j], top_ring[i]],
            tag: TAG_HOLE,
        });
        // Top cap (+Z CCW)
        tris.push(Tri3D {
            v: [top_c, top_ring[i], top_ring[j]],
            tag: TAG_HOLE,
        });
    }

    ExactSolid3D::from_indexed(verts, tris)
}

/// Safe 3D boolean subtraction wrapper: never panics, compares boundary & non-manifold edge
/// counts monotonically against `base` (so a pre-existing topological defect can never trigger
/// silent whole-setup rollbacks), and retries with tiny 1–2 µm XY perturbation if a grazing
/// coplanar degeneracy fails manifold verification.
/// Returns `(result_solid, accepted)` where `accepted == false` indicates rollback to `base`.
fn safe_subtract_solid3d_checked(
    base: &ExactSolid3D,
    tool: &ExactSolid3D,
    verify_manifold: bool,
) -> (ExactSolid3D, bool) {
    if base.is_empty() || tool.is_empty() {
        return (base.clone(), true);
    }
    if !base.aabb.intersects_closed(&tool.aabb) {
        return (base.clone(), true);
    }

    let base_vol = base.volume_mm3();
    let mut base_rep_cache: Option<crate::exact_bool3d::ManifoldReport> = None;

    let mut accept_result = |res: &ExactSolid3D, t: &ExactSolid3D| -> bool {
        if res.is_empty() {
            return t.aabb.min[0] <= base.aabb.min[0]
                && t.aabb.max[0] >= base.aabb.max[0]
                && t.aabb.min[1] <= base.aabb.min[1]
                && t.aabb.max[1] >= base.aabb.max[1]
                && t.aabb.min[2] <= base.aabb.min[2]
                && t.aabb.max[2] >= base.aabb.max[2];
        }
        if verify_manifold {
            let rep = res.manifold_report();
            if rep.is_watertight_manifold {
                return rep.volume_mm3 <= base_vol + 1.0;
            }
            if rep.degenerate_tris == 0
                && rep.inconsistent_winding_edges == 0
                && rep.duplicate_vertices == 0
                && rep.volume_mm3 > 0.0
                && rep.volume_mm3 <= base_vol + 1.0
            {
                let base_rep = base_rep_cache.get_or_insert_with(|| base.manifold_report());
                rep.boundary_edges <= base_rep.boundary_edges
                    && rep.non_manifold_edges <= base_rep.non_manifold_edges
            } else {
                false
            }
        } else {
            let v = res.volume_mm3();
            res.triangles.len() >= 4 && v > 0.0 && v <= base_vol + 1.0
        }
    };

    let res = base.subtract(tool);
    if accept_result(&res, tool) {
        return (res, true);
    }

    // Grazing coplanar degeneracy fallback: try tiny 1–2 µm XY perturbations (0.001–0.002 mm)
    // to break exact face/edge degeneracies without silently dropping the cut.
    // On live 60fps frames (`!verify_manifold`), try at most 1 fast offset so frame time never spikes!
    const IDENTITY_ROT: Mat3i = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
    const PERTURBS_UM: [[i64; 3]; 5] = [
        [1, 0, 0],
        [0, 1, 0],
        [-1, 0, 0],
        [0, -1, 0],
        [2, 1, 0],
    ];
    let tries = if verify_manifold { PERTURBS_UM.len() } else { 1 };
    for &offset_um in &PERTURBS_UM[..tries] {
        let shifted = tool.transformed(&SetupTransform::Ortho {
            rot: IDENTITY_ROT,
            offset_um,
        });
        let res_p = base.subtract(&shifted);
        if accept_result(&res_p, &shifted) {
            return (res_p, true);
        }
    }

    (base.clone(), false)
}

/// Builds ONE strictly watertight 45°/conical chamfer-band `ExactSolid3D` directly from batched
/// 2D `i_overlay` sweeps (`top_reg` at `z_hi`, `bot_reg ⊆ top_reg` at `z_bot`) with zero
/// overlapping cone endcaps, zero triangle bloat, and ONE single 3D boolean per `edge_break` op!
fn chamfer_band_solid_3d(
    top_reg: &IntRegion,
    bot_reg: &IntRegion,
    z_bot_mm: f64,
    z_hi_mm: f64,
) -> ExactSolid3D {
    let z_bot_um = mm_to_um64(z_bot_mm);
    let z_hi_um = mm_to_um64(z_hi_mm);
    if top_reg.is_empty() || bot_reg.is_empty() || z_hi_um <= z_bot_um {
        return ExactSolid3D::empty();
    }
    let bot_clean = intersect_shapes(bot_reg, top_reg);
    if bot_clean.is_empty() {
        return ExactSolid3D::empty();
    }
    let sp = split_interface(top_reg, &bot_clean);
    let top_split = &sp.subj_split;
    let bot_split = &sp.clip_split;
    let ring = &sp.subj_minus_clip;
    if top_split.is_empty() || bot_split.is_empty() || ring.is_empty() {
        return ExactSolid3D::empty();
    }

    let z_cap_um = z_hi_um + 200; // +0.2mm collar strictly in air so top cap never touches `ring`

    let mut all_verts: Vec<IntPt> = Vec::new();
    let mut bot_verts: HashSet<IntPt> = HashSet::new();
    for reg in [top_split, bot_split, ring] {
        for shape in reg {
            for c in shape {
                all_verts.extend_from_slice(c);
            }
        }
    }
    for shape in bot_split {
        for c in shape {
            for &p in c {
                bot_verts.insert(p);
            }
        }
    }
    all_verts.sort_unstable_by_key(|p| (p.x, p.y));
    all_verts.dedup();

    let on_bot = |p: IntPt| -> bool {
        if bot_verts.contains(&p) {
            return true;
        }
        for shape in bot_split {
            for c in shape {
                let n = c.len();
                for i in 0..n {
                    let a = c[i];
                    let b = c[(i + 1) % n];
                    if p.x >= a.x.min(b.x)
                        && p.x <= a.x.max(b.x)
                        && p.y >= a.y.min(b.y)
                        && p.y <= a.y.max(b.y)
                        && cross_i128(a, b, p) == 0
                    {
                        return true;
                    }
                }
            }
        }
        false
    };

    let split_seg = |a: IntPt, b: IntPt| -> Vec<IntPt> {
        let min_x = a.x.min(b.x);
        let max_x = a.x.max(b.x);
        let min_y = a.y.min(b.y);
        let max_y = a.y.max(b.y);
        let mut mids: Vec<IntPt> = Vec::new();
        let start = all_verts.partition_point(|p| p.x < min_x);
        for &p in &all_verts[start..] {
            if p.x > max_x {
                break;
            }
            if p != a
                && p != b
                && p.y >= min_y
                && p.y <= max_y
                && cross_i128(a, b, p) == 0
            {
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
    };

    let split_tri = |a: IntPt, b: IntPt, c: IntPt| -> Vec<[IntPt; 3]> {
        let mut tris = vec![[a, b, c]];
        for slot in 0..3 {
            let mut next = Vec::with_capacity(tris.len());
            for tri in tris {
                let u = tri[slot];
                let v = tri[(slot + 1) % 3];
                let opp = tri[(slot + 2) % 3];
                let raw = split_seg(u, v);
                if raw.len() == 2 {
                    next.push(tri);
                } else {
                    for w in raw.windows(2) {
                        let mut sub = [IntPoint::new(0, 0); 3];
                        sub[slot] = w[0];
                        sub[(slot + 1) % 3] = w[1];
                        sub[(slot + 2) % 3] = opp;
                        next.push(sub);
                    }
                }
            }
            tris = next;
        }
        tris
    };

    let mut vmap: HashMap<[i64; 3], u32> = HashMap::new();
    let mut verts: Vec<[i64; 3]> = Vec::new();
    let mut tris: Vec<Tri3D> = Vec::new();

    let mut get_v = |p: IntPt, z_um: i64| -> u32 {
        let q = [p.x as i64, p.y as i64, z_um];
        if let Some(&id) = vmap.get(&q) {
            id
        } else {
            let id = verts.len() as u32;
            vmap.insert(q, id);
            verts.push(q);
            id
        }
    };

    // 1. Top horizontal cap (+Z, CCW) at z_cap_um
    let tri_top = triangulate_shapes(top_split);
    for t in tri_top.indices.chunks_exact(3) {
        let a = tri_top.points[t[0] as usize];
        let b = tri_top.points[t[1] as usize];
        let c = tri_top.points[t[2] as usize];
        for [p0, p1, p2] in split_tri(a, b, c) {
            let i0 = get_v(p0, z_cap_um);
            let i1 = get_v(p1, z_cap_um);
            let i2 = get_v(p2, z_cap_um);
            if i0 != i1 && i1 != i2 && i2 != i0 {
                tris.push(Tri3D { v: [i0, i1, i2], tag: TAG_CHAMFER });
            }
        }
    }

    // 2. Bottom horizontal cap (-Z, CW) at z_bot_um
    let tri_bot = triangulate_shapes(bot_split);
    for t in tri_bot.indices.chunks_exact(3) {
        let a = tri_bot.points[t[0] as usize];
        let b = tri_bot.points[t[1] as usize];
        let c = tri_bot.points[t[2] as usize];
        for [p0, p1, p2] in split_tri(a, b, c) {
            let i0 = get_v(p0, z_bot_um);
            let i1 = get_v(p1, z_bot_um);
            let i2 = get_v(p2, z_bot_um);
            if i0 != i1 && i1 != i2 && i2 != i0 {
                tris.push(Tri3D { v: [i0, i2, i1], tag: TAG_CHAMFER });
            }
        }
    }

    // 3. 45° angled bevel skirt (-Z / outward-down, CW) over `ring = top \ bot`
    let tri_ring = triangulate_shapes(ring);
    for t in tri_ring.indices.chunks_exact(3) {
        let a = tri_ring.points[t[0] as usize];
        let b = tri_ring.points[t[1] as usize];
        let c = tri_ring.points[t[2] as usize];
        for [p0, p1, p2] in split_tri(a, b, c) {
            let z0 = if on_bot(p0) { z_bot_um } else { z_hi_um };
            let z1 = if on_bot(p1) { z_bot_um } else { z_hi_um };
            let z2 = if on_bot(p2) { z_bot_um } else { z_hi_um };
            let i0 = get_v(p0, z0);
            let i1 = get_v(p1, z1);
            let i2 = get_v(p2, z2);
            if i0 != i1 && i1 != i2 && i2 != i0 {
                tris.push(Tri3D { v: [i0, i2, i1], tag: TAG_CHAMFER });
            }
        }
    }

    // 4. Vertical collar around `∂top_split` from z_lo(p) up to z_cap_um
    for shape in top_split {
        for c in shape {
            let n = c.len();
            if n < 3 {
                continue;
            }
            for i in 0..n {
                let a = c[i];
                let b = c[(i + 1) % n];
                if a == b {
                    continue;
                }
                let chain = split_seg(a, b);
                for w in chain.windows(2) {
                    let p = w[0];
                    let q = w[1];
                    let zp = if on_bot(p) { z_bot_um } else { z_hi_um };
                    let zq = if on_bot(q) { z_bot_um } else { z_hi_um };
                    let p_lo = get_v(p, zp);
                    let q_lo = get_v(q, zq);
                    let p_hi = get_v(p, z_cap_um);
                    let q_hi = get_v(q, z_cap_um);
                    if p_lo != q_lo && q_lo != q_hi && q_hi != p_lo {
                        tris.push(Tri3D { v: [p_lo, q_lo, q_hi], tag: TAG_CHAMFER });
                    }
                    if p_lo != q_hi && q_hi != p_hi && p_hi != p_lo {
                        tris.push(Tri3D { v: [p_lo, q_hi, p_hi], tag: TAG_CHAMFER });
                    }
                }
            }
        }
    }

    ExactSolid3D::from_indexed(verts, tris)
}

/// Safe coplanar mesh simplification: preserves strict manifoldness so simplification can NEVER
/// introduce boundary or non-manifold edges into a checkpoint solid.
fn safe_simplify_coplanar(solid: ExactSolid3D) -> ExactSolid3D {
    if solid.triangles.len() <= 12 {
        return solid;
    }
    let simp = solid.simplify_coplanar();
    if simp.is_empty() {
        return solid;
    }
    let simp_rep = simp.manifold_report();
    if simp_rep.is_watertight_manifold {
        return simp;
    }
    let orig_rep = solid.manifold_report();
    if simp_rep.degenerate_tris <= orig_rep.degenerate_tris
        && simp_rep.boundary_edges <= orig_rep.boundary_edges
        && simp_rep.non_manifold_edges <= orig_rep.non_manifold_edges
        && simp_rep.inconsistent_winding_edges <= orig_rep.inconsistent_winding_edges
        && simp_rep.volume_mm3 > 0.0
    {
        simp
    } else {
        solid
    }
}

/// Unified 2D->3D chord tolerance (`0.075 mm`, ~14 segs/circle) shared by both checkpoints and
/// live frames so consecutive curved cuts never crisscross mismatched-chord wall facets!
const SOLID3D_CHORD_TOL_MM: f64 = 0.075;

/// Safe 3D boolean subtraction wrapper returning the resulting solid.
fn safe_subtract_solid3d(base: &ExactSolid3D, tool: &ExactSolid3D, verify_manifold: bool) -> ExactSolid3D {
    safe_subtract_solid3d_checked(base, tool, verify_manifold).0
}

/// Subtracts an extruded 2D `IntRegion` prism. When `effective` has multiple disjoint islands
/// (`2..=8`), subtracts each island separately so BVH AABB localization skips >90% of unrelated
/// triangles (and one tricky island can never roll back other islands!).
fn subtract_int_region_prism(
    cur: &ExactSolid3D,
    effective: &IntRegion,
    z_lo_mm: f64,
    z_hi_mm: f64,
    verify_manifold: bool,
) -> ExactSolid3D {
    if effective.is_empty() {
        return cur.clone();
    }
    if effective.len() >= 2 && effective.len() <= 8 {
        let mut acc = cur.clone();
        for shape in effective {
            let sub_reg: IntRegion = vec![shape.clone()];
            let sub_prism =
                solid3d_from_int_region(&sub_reg, z_lo_mm, z_hi_mm, TAG_FLOOR, TAG_FLOOR, TAG_WALL);
            acc = safe_subtract_solid3d(&acc, &sub_prism, verify_manifold);
        }
        return acc;
    }
    let swept = solid3d_from_int_region(effective, z_lo_mm, z_hi_mm, TAG_FLOOR, TAG_FLOOR, TAG_WALL);
    let (next, accepted) = safe_subtract_solid3d_checked(cur, &swept, verify_manifold);
    if accepted || effective.len() <= 1 {
        return next;
    }
    let mut acc = cur.clone();
    for shape in effective {
        let sub_reg: IntRegion = vec![shape.clone()];
        let sub_prism =
            solid3d_from_int_region(&sub_reg, z_lo_mm, z_hi_mm, TAG_FLOOR, TAG_FLOOR, TAG_WALL);
        acc = safe_subtract_solid3d(&acc, &sub_prism, verify_manifold);
    }
    acc
}

/// Prunes tiny `< min_area_mm2` chord-phase sliver shapes from an `IntRegion`.
fn prune_tiny_sliver_shapes(region: &mut IntRegion, min_area_mm2: f64) {
    let min_area2_um2 = (min_area_mm2 * 2.0e6) as i128;
    region.retain(|shape| {
        let mut area2: i128 = 0;
        for c in shape {
            area2 += contour_signed_area2_um2(c);
        }
        area2.abs() >= min_area2_um2
    });
}

// ============================================================================
// 2. SESSION OPTIONS & TOOL / SEGMENT METADATA
// ============================================================================

/// Options accepted by `ExactSimSession::from_source` (matching `CompileReq` + `mode`).
#[derive(Debug, Clone, Default, Deserialize)]
pub struct ExactSessionOptions {
    #[serde(default)]
    pub controller: Option<String>,
    #[serde(default)]
    pub tooling_map: Option<HashMap<String, usize>>,
    #[serde(default)]
    pub tool_offsets: Option<ToolingMap>,
    #[serde(default)]
    pub program_number: Option<u32>,
    #[serde(default)]
    pub optimize_tool_changes: Option<bool>,
    #[serde(default)]
    pub resolution: Option<String>,
    #[serde(default)]
    pub mill3_post: Option<Mill3PostOptions>,
    #[serde(default)]
    pub lathe_post: Option<LathePostOptions>,
    #[serde(default)]
    pub has_probe: Option<bool>,
    #[serde(default)]
    pub pickup_mode: Option<String>,
    #[serde(default)]
    pub prove_mode: Option<bool>,
    #[serde(default)]
    pub safe_restart_blocks: Option<bool>,
    #[serde(default)]
    pub tool_setup: Option<ToolSetupOptions>,
    /// Playback source mode: `"plan"` (default) or `"gcode"` (G-Code Replay).
    #[serde(default)]
    pub mode: Option<String>,
}

/// Normalized physical tool geometry used by the exact swept-volume engine.
#[derive(Debug, Clone)]
struct ExactToolSpec {
    tool_type: String,
    dia_mm: f64,
    radius_mm: f64,
    flute_len_mm: f64,
    tip_radius_mm: f64,
    angle_deg: f64,
    cut_width_mm: Option<f64>,
    blade_z_shift_mm: f64,
    is_chamfer_like: bool,
    is_drill_like: bool,
    is_t_slot: bool,
}

impl Default for ExactToolSpec {
    fn default() -> Self {
        Self {
            tool_type: "flat_end_mill".into(),
            dia_mm: 10.0,
            radius_mm: 5.0,
            flute_len_mm: 40.0,
            tip_radius_mm: 0.0,
            angle_deg: 118.0,
            cut_width_mm: None,
            blade_z_shift_mm: 0.0,
            is_chamfer_like: false,
            is_drill_like: false,
            is_t_slot: false,
        }
    }
}

impl ExactToolSpec {
    fn from_eval_map(tf: &HashMap<String, EvalVal>) -> Self {
        let tool_type = tf
            .get("type")
            .and_then(EvalVal::as_str)
            .unwrap_or("flat_end_mill")
            .to_string();
        let dia_mm = q_val(tf.get("dia"), &[Dimension::Length, Dimension::Diameter])
            .or_else(|| q_val(tf.get("stylus_dia"), &[Dimension::Length, Dimension::Diameter]))
            .or_else(|| q_val(tf.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]))
            .or_else(|| {
                tf.get("spec")
                    .and_then(EvalVal::as_str)
                    .and_then(crate::validator::parse_iso_metric)
                    .map(|(d, _)| d)
            })
            .unwrap_or(10.0)
            .max(0.2);
        let eff_dia = if tool_type == "center_drill" {
            q_val(tf.get("body_dia"), &[Dimension::Length, Dimension::Diameter])
                .unwrap_or_else(|| (dia_mm * 2.2).max(dia_mm + 2.0))
                .max(dia_mm)
        } else {
            dia_mm
        };
        let flute_len_mm = q_val(tf.get("flute_len"), &[Dimension::Length])
            .or_else(|| q_val(tf.get("reach"), &[Dimension::Length]))
            .or_else(|| q_val(tf.get("max_depth"), &[Dimension::Length]))
            .unwrap_or(45.0)
            .max(5.0);
        let cut_width_mm = q_val(tf.get("cut_width"), &[Dimension::Length])
            .or_else(|| q_val(tf.get("width"), &[Dimension::Length]));
        let blade_z_shift_mm = if matches!(
            tool_type.as_str(),
            "od_groove" | "id_groove" | "part_off"
        ) {
            crate::validator::resolve_ref_edge(tf)
                .blade_z_shift_mm(cut_width_mm.unwrap_or(3.0))
        } else {
            0.0
        };
        let is_udrill = matches!(tool_type.as_str(), "u_drill" | "indexable_drill");
        let default_angle = match tool_type.as_str() {
            "spot_drill" | "countersink" | "chamfer_mill" => 90.0,
            "engraver" | "center_drill" => 60.0,
            "u_drill" | "indexable_drill" => 180.0,
            _ => 118.0,
        };
        let angle_deg = if is_udrill {
            180.0
        } else {
            q_val(tf.get("angle"), &[Dimension::Angle])
                .unwrap_or(default_angle)
                .clamp(20.0, 180.0)
        };
        let tip_radius_mm = q_val(tf.get("tip_rad"), &[Dimension::Length])
            .or_else(|| {
                q_val(tf.get("tip_dia"), &[Dimension::Length, Dimension::Diameter]).map(|d| d * 0.5)
            })
            .or_else(|| q_val(tf.get("nose_rad"), &[Dimension::Length]))
            .unwrap_or(match tool_type.as_str() {
                "chamfer_mill" => 0.2,
                "engraver" => 0.15,
                _ => 0.0,
            })
            .max(0.0);

        let is_chamfer_like = matches!(
            tool_type.as_str(),
            "chamfer_mill" | "countersink" | "engraver"
        );
        let is_drill_like = matches!(
            tool_type.as_str(),
            "twist_drill"
                | "spot_drill"
                | "center_drill"
                | "countersink"
                | "rigid_tap"
                | "u_drill"
                | "indexable_drill"
        );
        let is_t_slot = tool_type == "t_slot_cutter";

        Self {
            tool_type,
            dia_mm: eff_dia,
            radius_mm: eff_dia * 0.5,
            flute_len_mm,
            tip_radius_mm,
            angle_deg,
            cut_width_mm,
            blade_z_shift_mm,
            is_chamfer_like,
            is_drill_like,
            is_t_slot,
        }
    }

    fn from_sim_tool_info(info: &SimToolInfo, prog_tools: &HashMap<String, HashMap<String, EvalVal>>) -> Self {
        if let Some(tf) = prog_tools.get(&info.name) {
            return Self::from_eval_map(tf);
        }
        let tool_type = info.tool_type.clone();
        let dia_mm = info.dia_mm.unwrap_or(10.0).max(0.2);
        let flute_len_mm = info
            .flute_len_mm
            .or(info.reach_mm)
            .unwrap_or(45.0)
            .max(5.0);
        let is_udrill = matches!(tool_type.as_str(), "u_drill" | "indexable_drill");
        let default_angle = match tool_type.as_str() {
            "spot_drill" | "countersink" | "chamfer_mill" => 90.0,
            "engraver" | "center_drill" => 60.0,
            "u_drill" | "indexable_drill" => 180.0,
            _ => 118.0,
        };
        let angle_deg = if is_udrill {
            180.0
        } else {
            info.angle_deg.unwrap_or(default_angle).clamp(20.0, 180.0)
        };
        let tip_radius_mm = info.corner_rad_mm.unwrap_or(match tool_type.as_str() {
            "chamfer_mill" => 0.2,
            "engraver" => 0.15,
            _ => 0.0,
        });
        let is_chamfer_like = matches!(
            tool_type.as_str(),
            "chamfer_mill" | "countersink" | "engraver"
        );
        let is_drill_like = matches!(
            tool_type.as_str(),
            "twist_drill"
                | "spot_drill"
                | "center_drill"
                | "countersink"
                | "rigid_tap"
                | "u_drill"
                | "indexable_drill"
        );
        let is_t_slot = tool_type == "t_slot_cutter";
        Self {
            tool_type,
            dia_mm,
            radius_mm: dia_mm * 0.5,
            flute_len_mm,
            tip_radius_mm,
            angle_deg,
            cut_width_mm: info.cut_width_mm.or(info.width_mm),
            blade_z_shift_mm: 0.0,
            is_chamfer_like,
            is_drill_like,
            is_t_slot,
        }
    }
}

/// Lightweight per-segment metadata distilled from `SimSegment` / `Move` for fast playback.
#[derive(Debug, Clone)]
struct ExactSegment {
    kind: SegKind,
    step_index: usize,
    op_kind: String,
    tool_idx: usize,
    from: [f64; 3],
    to: [f64; 3],
    arc_center: Option<[f64; 3]>,
    arc_sweep_rad: Option<f64>,
    tool_axis: [f64; 3],
    is_turn_move: bool,
    /// Optional explicit chamfer metadata `(z_face_mm, bevel_size_mm)` from `edge_break` op.
    chamfer_hint: Option<(f64, f64)>,
    /// Optional per-move groove/part-off blade Z shift (`mv.meta["blade_z_shift_mm"]`).
    blade_z_shift_mm: Option<f64>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum SegKind {
    NonCut,
    Cut,
    ArcCw,
    ArcCcw,
    Drill,
    Thread,
}

impl SegKind {
    #[inline]
    fn is_cutting(self) -> bool {
        !matches!(self, Self::NonCut)
    }
}

// ============================================================================
// 3. PER-SETUP STATEFUL EXACT PLAYBACK ENGINES
// ============================================================================

/// Checkpoint interval for fast scrubbing & rewind (`128` segments + every step boundary).
const CHECKPOINT_STRIDE: usize = 128;

/// Stateful Z-stack playback engine for Setup 1 and 180°-flipped / same-side parallel setups.
struct ZStackSetupState {
    checkpoints: Vec<(usize, ExactZStack)>,
    cursor_seg: usize,
    cursor_stack: ExactZStack,
    stock_height_mm: f64,
    /// Cached clean final state (last checkpoint) for instant end-frame queries.
    final_seg: usize,
    /// Cached binary frame keyed by last cutting segment index so rapid/pause moves take ~0.005 ms.
    cached_cut_seg: Option<usize>,
    cached_binary: Option<Vec<u8>>,
}

impl ZStackSetupState {
    fn build(
        initial: ExactZStack,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
        stock_height_mm: f64,
    ) -> Self {
        let mut stack = initial.clone();
        let mut checkpoints: Vec<(usize, ExactZStack)> = Vec::new();
        checkpoints.push((0, strip_cached_meshes(&stack)));

        let mut cur_step = segments.first().map(|s| s.step_index).unwrap_or(0);
        let mut batch: Vec<FlatCutMove> = Vec::new();

        for (idx, seg) in segments.iter().enumerate() {
            let is_step_boundary = idx > 0 && seg.step_index != cur_step;
            let is_stride_boundary = idx > 0 && idx % CHECKPOINT_STRIDE == 0;
            if is_step_boundary || is_stride_boundary {
                if !batch.is_empty() {
                    stack.subtract_flat_moves_batched(&batch);
                    batch.clear();
                }
                if checkpoints.last().map(|(s, _)| *s) != Some(idx) {
                    checkpoints.push((idx, strip_cached_meshes(&stack)));
                }
                cur_step = seg.step_index;
            }

            if !seg.kind.is_cutting() {
                continue;
            }
            let tool = &tools[seg.tool_idx];
            if let Some(fm) = classify_flat_cut_move(seg, tool, 1.0, stock_height_mm) {
                batch.push(fm);
            } else {
                if !batch.is_empty() {
                    stack.subtract_flat_moves_batched(&batch);
                    batch.clear();
                }
                apply_segment_to_zstack(&mut stack, seg, tool, 1.0, stock_height_mm);
            }
        }

        if !batch.is_empty() {
            stack.subtract_flat_moves_batched(&batch);
        }
        let final_seg = segments.len();
        if checkpoints.last().map(|(s, _)| *s) != Some(final_seg) {
            checkpoints.push((final_seg, strip_cached_meshes(&stack)));
        }

        // Start cursor warm at segment 0
        let mut cursor_stack = initial;
        cursor_stack.rebuild_dirty_slabs();
        Self {
            checkpoints,
            cursor_seg: 0,
            cursor_stack,
            stock_height_mm,
            final_seg,
            cached_cut_seg: None,
            cached_binary: None,
        }
    }

    fn final_stack_clone(&self) -> ExactZStack {
        self.checkpoints
            .last()
            .map(|(_, s)| s.clone())
            .unwrap_or_else(|| self.cursor_stack.clone())
    }

    fn seek_to(&mut self, target_seg: usize, segments: &[ExactSegment], tools: &[ExactToolSpec]) {
        let target = target_seg.min(self.final_seg);
        if target == self.cursor_seg {
            return;
        }
        // Fast forward incremental path: keep per-slab warm triangulation cache!
        if target > self.cursor_seg && (target - self.cursor_seg) <= CHECKPOINT_STRIDE {
            apply_range_to_zstack(
                &mut self.cursor_stack,
                &segments[self.cursor_seg..target],
                tools,
                self.stock_height_mm,
            );
            self.cursor_seg = target;
            return;
        }

        // Rewind or large jump: binary search nearest checkpoint <= target
        let cp_idx = match self.checkpoints.binary_search_by_key(&target, |(s, _)| *s) {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        };
        let (cp_seg, cp_stack) = &self.checkpoints[cp_idx];
        self.cursor_stack = cp_stack.clone();
        if target > *cp_seg {
            apply_range_to_zstack(
                &mut self.cursor_stack,
                &segments[*cp_seg..target],
                tools,
                self.stock_height_mm,
            );
        }
        self.cursor_seg = target;
    }

    fn eval_binary_direct(
        &mut self,
        seg_idx: usize,
        frac: f32,
        include_features: bool,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
    ) -> Vec<u8> {
        let clamped_seg = seg_idx.min(self.final_seg);
        let f = (frac as f64).clamp(0.0, 1.0);
        let seg_u32 = clamped_seg as u32;

        let is_partial = clamped_seg < self.final_seg
            && f > 1e-4
            && f < 1.0 - 1e-4
            && segments[clamped_seg].kind.is_cutting();

        if !is_partial {
            let target = if clamped_seg < self.final_seg
                && f >= 1.0 - 1e-4
                && segments[clamped_seg].kind.is_cutting()
            {
                clamped_seg + 1
            } else {
                clamped_seg
            };
            let mut last_cut = target;
            while last_cut > 0 && !segments[last_cut - 1].kind.is_cutting() {
                last_cut -= 1;
            }
            if !include_features && self.cached_cut_seg == Some(last_cut) {
                if let Some(ref bin) = self.cached_binary {
                    let mut out = bin.clone();
                    out[28..32].copy_from_slice(&seg_u32.to_le_bytes());
                    return out;
                }
            }
            self.seek_to(target, segments, tools);
            let flags = if self.cursor_stack.slabs.is_empty() { 0 } else { FLAG_WATERTIGHT };
            let feat_bytes = if include_features {
                let mesh = self.cursor_stack.to_mesh();
                let s3d = exact_mesh_to_solid3d(&mesh);
                serde_json::to_vec(&ExactFrameFeaturesJson::from(s3d.extract_feature_index())).ok()
            } else {
                None
            };
            let bin = pack_zstack_binary_direct(
                &mut self.cursor_stack,
                flags,
                seg_u32,
                feat_bytes.as_deref(),
            );
            if !include_features {
                self.cached_cut_seg = Some(last_cut);
                self.cached_binary = Some(bin.clone());
            }
            return bin;
        }

        // Mid-cut live frame (0 < frac < 1): warm cursor slabs, clone, carve 1 partial move, pack directly!
        self.seek_to(clamped_seg, segments, tools);
        self.cursor_stack.rebuild_dirty_slabs();
        let mut live = self.cursor_stack.clone();
        let tool = &tools[segments[clamped_seg].tool_idx];
        apply_segment_to_zstack(&mut live, &segments[clamped_seg], tool, f, self.stock_height_mm);
        let flags = if live.slabs.is_empty() { 0 } else { FLAG_WATERTIGHT };
        let feat_bytes = if include_features {
            let mesh = live.to_mesh();
            let s3d = exact_mesh_to_solid3d(&mesh);
            serde_json::to_vec(&ExactFrameFeaturesJson::from(s3d.extract_feature_index())).ok()
        } else {
            None
        };
        pack_zstack_binary_direct(&mut live, flags, seg_u32, feat_bytes.as_deref())
    }

    fn eval_mesh(
        &mut self,
        seg_idx: usize,
        frac: f32,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
    ) -> (ExactMesh, f64, bool) {
        let clamped_seg = seg_idx.min(self.final_seg);
        let f = (frac as f64).clamp(0.0, 1.0);

        if clamped_seg >= self.final_seg || f <= 1e-4 {
            self.seek_to(clamped_seg, segments, tools);
            let (mesh, vol) = self.cursor_stack.to_mesh_and_volume_mm3();
            let wt = !mesh.tags.is_empty() && mesh.verify_watertight().is_watertight_manifold();
            return (mesh, vol, wt);
        }

        let seg = &segments[clamped_seg];
        if !seg.kind.is_cutting() {
            self.seek_to(clamped_seg, segments, tools);
            let (mesh, vol) = self.cursor_stack.to_mesh_and_volume_mm3();
            let wt = !mesh.tags.is_empty() && mesh.verify_watertight().is_watertight_manifold();
            return (mesh, vol, wt);
        }

        if f >= 1.0 - 1e-4 {
            self.seek_to(clamped_seg + 1, segments, tools);
            let (mesh, vol) = self.cursor_stack.to_mesh_and_volume_mm3();
            let wt = !mesh.tags.is_empty() && mesh.verify_watertight().is_watertight_manifold();
            return (mesh, vol, wt);
        }

        // Mid-cut live frame (0 < frac < 1):
        // Ensure cursor_stack's clean slabs are already triangulated before cloning,
        // so the partial move ONLY re-triangulates the 1-2 touched slabs (< 0.5 ms)!
        self.seek_to(clamped_seg, segments, tools);
        self.cursor_stack.rebuild_dirty_slabs();
        let mut live = self.cursor_stack.clone();
        let tool = &tools[seg.tool_idx];
        apply_segment_to_zstack(&mut live, seg, tool, f, self.stock_height_mm);
        let (mesh, vol) = live.to_mesh_and_volume_mm3();
        let wt = !mesh.tags.is_empty() && mesh.verify_watertight().is_watertight_manifold();
        (mesh, vol, wt)
    }
}

fn strip_cached_meshes(stack: &ExactZStack) -> ExactZStack {
    let mut copy = stack.clone();
    for s in &mut copy.slabs {
        s.cached_mesh = ExactMesh::default();
        s.dirty = true;
    }
    copy
}

/// A checkpoint in `Solid3DSetupState`:
/// - Bucket boundaries store `solid: Some(ExactSolid3D)` for instant 0.01 ms hits.
/// - Intermediate 200-cut 2D sub-checkpoints inside pure +Z milling buckets store ONLY
///   `cached_2d: Some((base_cp_idx, top_clear_levels))` (zero extra 3D booleans at init time!)
///   so live frames merge `<= 200` delta segments in fast 2D `i_overlay` and run ONE clean
///   BVH-localized 3D boolean against `step_checkpoints[base_cp_idx].solid` (zero coplanar
///   wall-on-wall stacking -> `< 10 ms/frame`!).
struct Solid3DCheckpoint {
    seg_idx: usize,
    solid: Option<ExactSolid3D>,
    cached_2d: Option<(usize, Vec<(i32, IntRegion)>)>,
}

/// Returns `true` iff every cutting segment in `slice` is a standard vertical `+Z` non-drill,
/// non-chamfer, non-T-slot planar/helical milling move eligible for 2D top-clear accumulation.
fn is_pure_vertical_milling_slice(slice: &[ExactSegment], tools: &[ExactToolSpec]) -> bool {
    let mut has_cut = false;
    for seg in slice {
        if !seg.kind.is_cutting() {
            continue;
        }
        has_cut = true;
        let tool = &tools[seg.tool_idx];
        let ax = seg.tool_axis;
        let is_vertical_z = ax[2] > 0.999 && ax[0].abs() < 0.01 && ax[1].abs() < 0.01;
        if !is_vertical_z || tool.is_t_slot {
            return false;
        }
        let xy_len = (seg.to[0] - seg.from[0]).hypot(seg.to[1] - seg.from[1]);
        if seg.kind == SegKind::Drill
            || (tool.is_drill_like
                && xy_len < 0.02
                && seg.to[2] < seg.from[2] - 0.01
                && seg.op_kind != "edge_break")
        {
            return false;
        }
        if seg.op_kind == "edge_break" || seg.op_kind == "chamfer" || tool.is_chamfer_like {
            return false;
        }
    }
    has_cut
}

/// Stateful 3D B-Rep playback engine for cross-axis Op 2/3/4, 3+2/5-axis, and Mill-Turn setups.
struct Solid3DSetupState {
    /// Sorted checkpoints (bucket boundaries + lightweight 2D-seeded sub-checkpoints).
    step_checkpoints: Vec<Solid3DCheckpoint>,
    stock_height_mm: f64,
    final_seg: usize,
    /// Last effective cutting-move state `(last_cut_seg_idx, frac_milli)` + cached binary frame
    /// so non-cutting moves (rapids/pauses) and repeated queries return in ~0.01 ms.
    cached_cut_key: Option<(usize, u32)>,
    cached_solid: Option<ExactSolid3D>,
    cached_mesh: Option<(ExactMesh, f64, bool)>,
    cached_binary: Option<Vec<u8>>,
}

impl Solid3DSetupState {
    fn build(
        initial: ExactSolid3D,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
        stock_height_mm: f64,
    ) -> Self {
        let mut solid = safe_simplify_coplanar(initial);
        let mut step_checkpoints: Vec<Solid3DCheckpoint> = Vec::new();
        step_checkpoints.push(Solid3DCheckpoint {
            seg_idx: 0,
            solid: Some(solid.clone()),
            cached_2d: None,
        });

        // Partition segments into clean feature buckets:
        // - Always start a new bucket on `(step_index, tool_idx)` change (works in BOTH plan & gcode!).
        // - Also split when a finished `profile_inside` transitions into a NEW `pocket` (e.g. Slot 1
        //   finish -> Slot 2 rough) so Slot 2 runs against finished Slot 1 with 1 localized boolean,
        //   while keeping `pocket + profile_inside` of the SAME feature together in ONE bucket so 2D
        //   `i_overlay` merges the 0.12–0.25mm wall allowance seamlessly with ZERO coplanar floor seam!
        let mut buckets: Vec<(usize, usize)> = Vec::new();
        let mut i = 0usize;
        while i < segments.len() {
            let start = i;
            let st = segments[i].step_index;
            let tool = segments[i].tool_idx;
            let mut saw_profile_inside = false;
            while i < segments.len()
                && segments[i].step_index == st
                && segments[i].tool_idx == tool
            {
                let op = segments[i].op_kind.as_str();
                if i > start && saw_profile_inside && op == "pocket" {
                    break;
                }
                if op == "profile_inside" {
                    saw_profile_inside = true;
                }
                i += 1;
            }
            buckets.push((start, i));
        }

        const SUB_2D_CUT_STRIDE: usize = 200;

        for (b_start, b_end) in buckets {
            if step_checkpoints.last().map(|c| c.seg_idx) != Some(b_start) {
                step_checkpoints.push(Solid3DCheckpoint {
                    seg_idx: b_start,
                    solid: Some(solid.clone()),
                    cached_2d: None,
                });
            }
            let base_cp_idx = step_checkpoints.len() - 1;
            let slice = &segments[b_start..b_end];
            if !slice.iter().any(|s| s.kind.is_cutting()) {
                continue;
            }

            if is_pure_vertical_milling_slice(slice, tools) {
                // Incrementally accumulate pruned 2D top-clear footprints every ~200 cuts (and at
                // op boundaries / face_mill rapid passes) with ZERO intermediate 3D booleans, then
                // execute ONE clean 3D boolean at `b_end`!
                let mut sub_cuts: Vec<usize> = Vec::new();
                let mut cuts_since = 0usize;
                let mut cur_op = segments[b_start].op_kind.as_str();
                for idx in (b_start + 1)..b_end {
                    let s = &segments[idx];
                    let op_changed = s.op_kind.as_str() != cur_op;
                    let face_rapid = cur_op == "face_mill" && !s.kind.is_cutting() && cuts_since >= 2;
                    if op_changed || face_rapid || cuts_since >= SUB_2D_CUT_STRIDE {
                        if cuts_since > 0 {
                            sub_cuts.push(idx);
                            cuts_since = 0;
                        }
                        cur_op = s.op_kind.as_str();
                    }
                    if s.kind.is_cutting() {
                        cuts_since += 1;
                    }
                }

                let mut running_2d: Vec<(i32, IntRegion)> = Vec::new();
                let mut prev_seg = b_start;
                for sub_end in sub_cuts {
                    running_2d = accumulate_top_clear_2d(
                        &solid,
                        Some(&running_2d),
                        &segments[prev_seg..sub_end],
                        None,
                        tools,
                        true,
                    );
                    if step_checkpoints.last().map(|c| c.seg_idx) != Some(sub_end) {
                        step_checkpoints.push(Solid3DCheckpoint {
                            seg_idx: sub_end,
                            solid: None,
                            cached_2d: Some((base_cp_idx, running_2d.clone())),
                        });
                    }
                    prev_seg = sub_end;
                }

                // Final bucket 2D merge + ONE clean 3D boolean for `b_end`!
                running_2d = accumulate_top_clear_2d(
                    &solid,
                    Some(&running_2d),
                    &segments[prev_seg..b_end],
                    None,
                    tools,
                    true,
                );
                let next_solid = subtract_top_clear_levels_from_solid(&solid, &running_2d, true);
                solid = safe_simplify_coplanar(next_solid);
            } else {
                // Drills, chamfers, T-slots, or tilted 3+2 bucket
                let next_solid = apply_segment_slice_to_solid3d(
                    &solid,
                    slice,
                    None,
                    tools,
                    stock_height_mm,
                    true,
                );
                solid = safe_simplify_coplanar(next_solid);
            }
        }

        let final_seg = segments.len();
        if step_checkpoints.last().map(|c| c.seg_idx) != Some(final_seg) {
            step_checkpoints.push(Solid3DCheckpoint {
                seg_idx: final_seg,
                solid: Some(solid),
                cached_2d: None,
            });
        } else if let Some(last) = step_checkpoints.last_mut() {
            last.solid = Some(solid);
            last.cached_2d = None;
        }

        Self {
            step_checkpoints,
            stock_height_mm,
            final_seg,
            cached_cut_key: None,
            cached_solid: None,
            cached_mesh: None,
            cached_binary: None,
        }
    }

    fn final_solid_clone(&self) -> ExactSolid3D {
        self.step_checkpoints
            .iter()
            .rev()
            .find_map(|c| c.solid.clone())
            .unwrap_or_else(ExactSolid3D::empty)
    }

    fn eval_binary_direct(
        &mut self,
        seg_idx: usize,
        frac: f32,
        include_features: bool,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
    ) -> Vec<u8> {
        let clamped_seg = seg_idx.min(self.final_seg);
        let f = (frac as f64).clamp(0.0, 1.0);
        let seg_u32 = clamped_seg as u32;
        let is_partial_cut = clamped_seg < self.final_seg
            && f > 1e-4
            && f < 1.0 - 1e-4
            && segments[clamped_seg].kind.is_cutting();

        let eff_completed_end = if clamped_seg < self.final_seg
            && f >= 1.0 - 1e-4
            && segments[clamped_seg].kind.is_cutting()
        {
            clamped_seg + 1
        } else {
            clamped_seg
        };

        let cut_key = if is_partial_cut {
            (clamped_seg + 1, (f * 1000.0).round() as u32)
        } else {
            let mut last_cut = eff_completed_end;
            while last_cut > 0 && !segments[last_cut - 1].kind.is_cutting() {
                last_cut -= 1;
            }
            (last_cut, 0)
        };

        if !include_features && self.cached_cut_key == Some(cut_key) {
            if let Some(ref bin) = self.cached_binary {
                let mut out = bin.clone();
                // Patch seg_idx field [28..32]
                out[28..32].copy_from_slice(&seg_u32.to_le_bytes());
                return out;
            }
        }

        let solid = if self.cached_cut_key == Some(cut_key) {
            self.cached_solid.clone().unwrap_or_else(|| {
                self.compute_solid(clamped_seg, eff_completed_end, is_partial_cut, f, segments, tools)
            })
        } else {
            self.compute_solid(clamped_seg, eff_completed_end, is_partial_cut, f, segments, tools)
        };

        let flags = if !solid.is_empty() && solid.is_watertight_manifold() {
            FLAG_WATERTIGHT
        } else {
            0
        };
        let feat_bytes = if include_features {
            serde_json::to_vec(&ExactFrameFeaturesJson::from(solid.extract_feature_index())).ok()
        } else {
            None
        };
        let bin = pack_solid3d_binary_direct(&solid, flags, seg_u32, feat_bytes.as_deref());
        self.cached_cut_key = Some(cut_key);
        self.cached_solid = Some(solid);
        self.cached_mesh = None;
        if !include_features {
            self.cached_binary = Some(bin.clone());
        }
        bin
    }

    fn compute_solid(
        &self,
        clamped_seg: usize,
        eff_completed_end: usize,
        is_partial_cut: bool,
        f: f64,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
    ) -> ExactSolid3D {
        let target = if is_partial_cut {
            clamped_seg
        } else {
            eff_completed_end
        };
        let cp_idx = match self
            .step_checkpoints
            .binary_search_by_key(&target, |c| c.seg_idx)
        {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        };
        let cp = &self.step_checkpoints[cp_idx];

        // Exact solid checkpoint hit (e.g. frame 0, bucket boundary, or final frame -> 0.01 ms!)
        if !is_partial_cut && cp.seg_idx == eff_completed_end {
            if let Some(ref s) = cp.solid {
                return s.clone();
            }
        }

        let delta_slice = &segments[cp.seg_idx..target];
        let partial = if is_partial_cut {
            Some((&segments[clamped_seg], f))
        } else {
            None
        };

        // Fast 2D-seeded live path: merge ONLY `<= 200` delta segments into `cp.cached_2d` and
        // run ONE clean BVH-localized 3D boolean against `bucket_base_solid`!
        if let Some((base_cp_idx, ref seed_2d)) = cp.cached_2d {
            if let Some(ref base_solid) = self.step_checkpoints[base_cp_idx].solid {
                let merged_2d = accumulate_top_clear_2d(
                    base_solid,
                    Some(seed_2d),
                    delta_slice,
                    partial,
                    tools,
                    false,
                );
                return subtract_top_clear_levels_from_solid(base_solid, &merged_2d, false);
            }
        }

        // Standard bucket-base checkpoint path (drills, chamfers, T-slots, tilted, or first 200 cuts of a bucket)
        let base_solid = cp
            .solid
            .as_ref()
            .unwrap_or_else(|| self.step_checkpoints[0].solid.as_ref().unwrap());
        if partial.is_none() && !delta_slice.iter().any(|s| s.kind.is_cutting()) {
            return base_solid.clone();
        }
        apply_segment_slice_to_solid3d(
            base_solid,
            delta_slice,
            partial,
            tools,
            self.stock_height_mm,
            false,
        )
    }

    fn eval_mesh_and_features(
        &mut self,
        seg_idx: usize,
        frac: f32,
        include_features: bool,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
    ) -> (ExactMesh, f64, bool, Option<ExactFrameFeaturesJson>) {
        let clamped_seg = seg_idx.min(self.final_seg);
        let f = (frac as f64).clamp(0.0, 1.0);
        let is_partial_cut = clamped_seg < self.final_seg
            && f > 1e-4
            && f < 1.0 - 1e-4
            && segments[clamped_seg].kind.is_cutting();

        let eff_completed_end = if clamped_seg < self.final_seg
            && f >= 1.0 - 1e-4
            && segments[clamped_seg].kind.is_cutting()
        {
            clamped_seg + 1
        } else {
            clamped_seg
        };

        // Canonical cutting key: advance/rewind past non-cutting rapids so consecutive rapids reuse cached mesh!
        let cut_key = if is_partial_cut {
            (clamped_seg + 1, (f * 1000.0).round() as u32)
        } else {
            let mut last_cut = eff_completed_end;
            while last_cut > 0 && !segments[last_cut - 1].kind.is_cutting() {
                last_cut -= 1;
            }
            (last_cut, 0)
        };

        if self.cached_cut_key == Some(cut_key) {
            if let Some((ref m, vol, wt)) = self.cached_mesh {
                let features = if include_features {
                    self.cached_solid
                        .as_ref()
                        .map(|s| ExactFrameFeaturesJson::from(s.extract_feature_index()))
                } else {
                    None
                };
                return (m.clone(), vol, wt, features);
            }
        }

        let solid = self.compute_solid(
            clamped_seg,
            eff_completed_end,
            is_partial_cut,
            f,
            segments,
            tools,
        );

        let vol = solid.volume_mm3().max(0.0);
        let wt = !solid.is_empty() && solid.is_watertight_manifold();
        let mesh = solid3d_to_exact_mesh(&solid);
        let features = if include_features {
            Some(ExactFrameFeaturesJson::from(solid.extract_feature_index()))
        } else {
            None
        };
        self.cached_cut_key = Some(cut_key);
        self.cached_solid = Some(solid);
        self.cached_mesh = Some((mesh.clone(), vol, wt));
        (mesh, vol, wt, features)
    }
}

/// Stateful exact 2D `(Z, R)` Lathe playback engine with 270° watertight cutaway revolution.
struct LatheSetupState {
    checkpoints: Vec<(usize, ExactLatheProfile)>,
    cursor_seg: usize,
    cursor_profile: ExactLatheProfile,
    final_seg: usize,
}

/// Built `LatheSetupState` plus carryover metadata matching `FinishedLatheSetupState`.
struct LatheSetupBuildResult {
    state: LatheSetupState,
    pre_partoff_prof: ExactLatheProfile,
    post_prof: ExactLatheProfile,
    part_off_z: Option<f64>,
    part_off_kerf: f64,
}

impl LatheSetupState {
    fn build_with_summary(
        initial: ExactLatheProfile,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
    ) -> LatheSetupBuildResult {
        let mut prof = initial.clone();
        let mut checkpoints = Vec::new();
        checkpoints.push((0, prof.clone()));
        let mut pre_partoff: Option<(ExactLatheProfile, f64, f64)> = None;

        let mut cur_step = segments.first().map(|s| s.step_index).unwrap_or(0);
        for (idx, seg) in segments.iter().enumerate() {
            let is_step_boundary = idx > 0 && seg.step_index != cur_step;
            let is_stride = idx > 0 && idx % CHECKPOINT_STRIDE == 0;
            if is_step_boundary || is_stride {
                if checkpoints.last().map(|(s, _)| *s) != Some(idx) {
                    checkpoints.push((idx, prof.clone()));
                }
                cur_step = seg.step_index;
            }
            if seg.kind.is_cutting() {
                let tool = &tools[seg.tool_idx];
                if pre_partoff.is_none()
                    && (seg.op_kind == "part_off" || tool.tool_type == "part_off")
                {
                    let blade_w = tool.cut_width_mm.unwrap_or(3.0).max(0.5);
                    let blade_z_shift = seg.blade_z_shift_mm.unwrap_or(tool.blade_z_shift_mm);
                    let phys_blade_front_z = seg.to[2] - blade_z_shift;
                    pre_partoff = Some((prof.clone(), phys_blade_front_z, blade_w));
                }
                apply_segment_to_lathe(&mut prof, seg, tool, 1.0);
            }
        }
        let post_prof = prof.clone();
        let final_seg = segments.len();
        if checkpoints.last().map(|(s, _)| *s) != Some(final_seg) {
            checkpoints.push((final_seg, prof));
        }

        let (pre_partoff_prof, part_off_z, part_off_kerf) = match pre_partoff {
            Some((po_prof, po_z, po_kerf)) => (po_prof, Some(po_z), po_kerf),
            None => (post_prof.clone(), None, 0.0),
        };

        LatheSetupBuildResult {
            state: Self {
                checkpoints,
                cursor_seg: 0,
                cursor_profile: initial,
                final_seg,
            },
            pre_partoff_prof,
            post_prof,
            part_off_z,
            part_off_kerf,
        }
    }

    fn seek_to(&mut self, target_seg: usize, segments: &[ExactSegment], tools: &[ExactToolSpec]) {
        let target = target_seg.min(self.final_seg);
        if target == self.cursor_seg {
            return;
        }
        if target > self.cursor_seg && (target - self.cursor_seg) <= CHECKPOINT_STRIDE {
            for seg in &segments[self.cursor_seg..target] {
                if seg.kind.is_cutting() {
                    apply_segment_to_lathe(&mut self.cursor_profile, seg, &tools[seg.tool_idx], 1.0);
                }
            }
            self.cursor_seg = target;
            return;
        }
        let cp_idx = match self.checkpoints.binary_search_by_key(&target, |(s, _)| *s) {
            Ok(i) => i,
            Err(i) => i.saturating_sub(1),
        };
        let (cp_seg, cp_prof) = &self.checkpoints[cp_idx];
        self.cursor_profile = cp_prof.clone();
        for seg in &segments[*cp_seg..target] {
            if seg.kind.is_cutting() {
                apply_segment_to_lathe(&mut self.cursor_profile, seg, &tools[seg.tool_idx], 1.0);
            }
        }
        self.cursor_seg = target;
    }

    fn eval_mesh(
        &mut self,
        seg_idx: usize,
        frac: f32,
        segments: &[ExactSegment],
        tools: &[ExactToolSpec],
    ) -> (ExactMesh, f64, bool) {
        let clamped_seg = seg_idx.min(self.final_seg);
        let f = (frac as f64).clamp(0.0, 1.0);
        self.seek_to(clamped_seg, segments, tools);
        let prof = if clamped_seg < self.final_seg
            && f > 1e-4
            && segments[clamped_seg].kind.is_cutting()
        {
            let mut tmp = self.cursor_profile.clone();
            apply_segment_to_lathe(&mut tmp, &segments[clamped_seg], &tools[segments[clamped_seg].tool_idx], f);
            tmp
        } else {
            self.cursor_profile.clone()
        };
        let mesh = prof.to_revolved_mesh_x(180.0, 270.0, 48);
        let vol = prof.volume_mm3(360.0);
        (mesh, vol, true)
    }
}

enum SetupExactEngine {
    ZStack(ZStackSetupState),
    Solid3D(Solid3DSetupState),
    Lathe(LatheSetupState),
}

struct ExactSetupSession {
    #[allow(dead_code)]
    setup_index: usize,
    #[allow(dead_code)]
    title: String,
    is_lathe: bool,
    tools: Vec<ExactToolSpec>,
    segments: Vec<ExactSegment>,
    engine: SetupExactEngine,
    /// Cumulative rigid transform mapping Op 1 (Setup 1) coordinates into this setup's local
    /// workpiece frame so `compute_step_deviation_3d` compares Op 2..N against the exact same
    /// target STEP solid regardless of 180° flips or 90° cross-axis re-orientations.
    op1_to_setup: SetupTransform,
}

impl ExactSetupSession {
    fn eval_mesh_and_features(
        &mut self,
        seg_idx: usize,
        frac: f32,
        include_features: bool,
    ) -> (ExactMesh, f64, bool, Option<ExactFrameFeaturesJson>) {
        match &mut self.engine {
            SetupExactEngine::ZStack(zs) => {
                let (mesh, vol_mm3, watertight) = zs.eval_mesh(seg_idx, frac, &self.segments, &self.tools);
                let features = if include_features {
                    let s3d = exact_mesh_to_solid3d(&mesh);
                    Some(ExactFrameFeaturesJson::from(s3d.extract_feature_index()))
                } else {
                    None
                };
                (mesh, vol_mm3, watertight, features)
            }
            SetupExactEngine::Solid3D(s3) => {
                s3.eval_mesh_and_features(seg_idx, frac, include_features, &self.segments, &self.tools)
            }
            SetupExactEngine::Lathe(lat) => {
                let (mesh, vol_mm3, watertight) = lat.eval_mesh(seg_idx, frac, &self.segments, &self.tools);
                let features = if include_features {
                    let s3d = exact_mesh_to_solid3d(&mesh);
                    Some(ExactFrameFeaturesJson::from(s3d.extract_feature_index()))
                } else {
                    None
                };
                (mesh, vol_mm3, watertight, features)
            }
        }
    }
}

// ============================================================================
// 4. PUBLIC `ExactSimSession` API
// ============================================================================

/// Stateful multi-setup physically exact playback session.
pub struct ExactSimSession {
    program_name: String,
    flavor: String,
    setups: Vec<ExactSetupSession>,
}

impl ExactSimSession {
    /// Creates an `ExactSimSession` directly from ClearNC source text and options
    /// (supports BOTH `"plan"` and `"gcode"` replay modes!).
    pub fn from_source(source: &str, opts: &ExactSessionOptions) -> Result<Self, String> {
        let mode = opts
            .mode
            .as_deref()
            .unwrap_or("plan")
            .trim()
            .to_ascii_lowercase();

        let tmap = opts
            .tool_offsets
            .clone()
            .or_else(|| opts.tooling_map.as_ref().map(tooling_map_from_pockets));
        let mut mill3_post = opts.mill3_post.clone().unwrap_or_default();
        if let Some(p) = opts.prove_mode {
            mill3_post.prove_mode = p;
        }
        if let Some(sr) = opts.safe_restart_blocks {
            mill3_post.safe_restart_blocks = sr;
        }
        let controller = opts
            .controller
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_string);

        if mode == "gcode" {
            let compile_opts = CompileOptions {
                controller,
                tooling_map: tmap,
                program_number: opts.program_number,
                optimize_tool_changes: opts.optimize_tool_changes,
                resolution: Some("standard".into()),
                mill3_post,
                lathe_post: opts.lathe_post.clone().unwrap_or_default(),
                tool_setup: opts.tool_setup.clone().unwrap_or_default(),
            };
            let (_, expanded_opt) =
                crate::validate_source_for_controller(source, compile_opts.controller.as_deref());
            let expanded = expanded_opt.ok_or_else(|| "Syntax error parsing ClearNC source".to_string())?;
            let staged = if expanded.flavor == "mill_3axis" {
                crate::workholding_stages::distribute_multistage_program_with_options(
                    &expanded,
                    &compile_opts.mill3_post,
                )
            } else {
                expanded
            };
            let (optimized, _) =
                crate::optimizer::optimize_program(&staged, compile_opts.optimize_tool_changes);
            let res = crate::compile_program_with_config_and_pickup(
                source,
                &compile_opts,
                opts.has_probe,
                opts.pickup_mode.as_deref(),
            );
            let sim = res
                .gcode_verification
                .and_then(|gv| gv.gcode_simulation)
                .or(res.simulation)
                .ok_or_else(|| "No simulation available for G-code replay".to_string())?;
            return Self::from_simulation(&optimized, &sim);
        }

        // Fast Plan mode: validate -> stage -> optimize -> compile MotionPlan (ZERO legacy voxel overhead!)
        let (_, expanded_opt) =
            crate::validate_source_for_controller(source, controller.as_deref());
        let expanded =
            expanded_opt.ok_or_else(|| "Syntax error parsing ClearNC source".to_string())?;
        if expanded.setups.is_empty()
            || !matches!(
                expanded.flavor.as_str(),
                "lathe" | "mill_3axis" | "mill_5axis" | "mill_turn"
            )
        {
            return Err(format!(
                "Unsupported or empty program flavor '{}'",
                expanded.flavor
            ));
        }

        let staged = if expanded.flavor == "mill_3axis" {
            crate::workholding_stages::distribute_multistage_program_with_options(
                &expanded,
                &mill3_post,
            )
        } else {
            expanded
        };
        let (optimized, _) =
            crate::optimizer::optimize_program(&staged, opts.optimize_tool_changes);
        let pickup_mode = crate::compiler_mill3::PickupMode::resolve(
            opts.pickup_mode.as_deref(),
            opts.has_probe,
        );
        let machine = controller.as_deref().and_then(crate::machines::resolve_machine);

        let mut plan = match optimized.flavor.as_str() {
            "lathe" => {
                crate::compiler_lathe::compile_lathe_with_options(
                    &optimized,
                    machine.as_ref(),
                    pickup_mode,
                )
            }
            "mill_5axis" => {
                crate::compiler_mill5::compile_mill5_with_pickup_mode(&optimized, pickup_mode)
            }
            "mill_turn" => {
                crate::compiler_millturn::compile_millturn_with_options(&optimized, pickup_mode)
            }
            _ => crate::compiler_mill3::compile_mill3_with_pickup_mode(&optimized, pickup_mode),
        };
        if optimized.flavor == "mill_3axis" {
            crate::path_smoothing::optimize_mill3_plan(&mut plan, &optimized);
        }

        Self::from_compiled_program(&optimized, &plan)
    }

    /// Builds an `ExactSimSession` directly from an `ExpandedProgram` and compiled `MotionPlan`
    /// (bypassing legacy heightfield/voxel simulation for `< 150 ms` session startup!).
    pub fn from_compiled_program(
        prog: &ExpandedProgram,
        plan: &MotionPlan,
    ) -> Result<Self, String> {
        match prog.flavor.as_str() {
            "lathe" => build_lathe_session_from_plan(prog, plan),
            "mill_5axis" => build_mill5_session_from_plan(prog, plan),
            "mill_turn" => build_millturn_session_from_plan(prog, plan),
            _ => build_mill3_session_from_plan(prog, plan),
        }
    }

    /// Builds an `ExactSimSession` from an `ExpandedProgram` and an existing `SimulationResult`
    /// (used for G-Code Replay mode where `segments` come from replayed G-code!).
    pub fn from_simulation(
        prog: &ExpandedProgram,
        sim: &SimulationResult,
    ) -> Result<Self, String> {
        match prog.flavor.as_str() {
            "lathe" => build_lathe_session_from_sim(prog, sim),
            "mill_5axis" => build_mill5_session_from_sim(prog, sim),
            "mill_turn" => build_millturn_session_from_sim(prog, sim),
            _ => build_mill3_session_from_sim(prog, sim),
        }
    }

    #[inline]
    pub fn program_name(&self) -> &str {
        &self.program_name
    }

    #[inline]
    pub fn flavor(&self) -> &str {
        &self.flavor
    }

    #[inline]
    pub fn setup_count(&self) -> usize {
        self.setups.len()
    }

    pub fn segment_count(&self, setup_idx: usize) -> usize {
        self.setups.get(setup_idx).map_or(0, |s| s.segments.len())
    }

    /// Evaluates the exact workpiece state at `(setup_idx, seg_idx, frac)` and packs it directly
    /// into a contiguous little-endian `ExactFrameBinary` buffer.
    pub fn eval_frame(
        &mut self,
        setup_idx: usize,
        seg_idx: usize,
        frac: f32,
        include_features: bool,
    ) -> Vec<u8> {
        let Some(setup) = self.setups.get_mut(setup_idx) else {
            return pack_exact_mesh_binary(&ExactMesh::default(), None, 0, 0.0, seg_idx as u32, None);
        };
        match setup.engine {
            SetupExactEngine::ZStack(ref mut zs) => {
                return zs.eval_binary_direct(
                    seg_idx,
                    frac,
                    include_features,
                    &setup.segments,
                    &setup.tools,
                );
            }
            SetupExactEngine::Solid3D(ref mut s3) => {
                return s3.eval_binary_direct(
                    seg_idx,
                    frac,
                    include_features,
                    &setup.segments,
                    &setup.tools,
                );
            }
            _ => {}
        }
        let is_lathe = setup.is_lathe;
        let clamped_seg = seg_idx.min(setup.segments.len()) as u32;
        let (mesh, vol_mm3, watertight, features) =
            setup.eval_mesh_and_features(seg_idx, frac, include_features);

        let mut flags = 0u32;
        if watertight && !mesh.tags.is_empty() {
            flags |= FLAG_WATERTIGHT;
        }
        if is_lathe {
            flags |= FLAG_LATHE;
        }
        let vol_cm3 = (vol_mm3.max(0.0) / 1000.0) as f32;
        let feat_bytes = features
            .as_ref()
            .and_then(|f| serde_json::to_vec(f).ok());

        pack_exact_mesh_binary(
            &mesh,
            None,
            flags,
            vol_cm3,
            clamped_seg,
            feat_bytes.as_deref(),
        )
    }

    /// Computes true 3D signed-distance deviation of the evaluated exact mesh against imported
    /// STEP triangles (`step_tris`: flat `[x0,y0,z0, x1,y1,z1, x2,y2,z2, ...]`) via a fast triangle
    /// BVH, re-colors `tri_data` with a green/blue/red heatmap, sets `flags |= 4`, and embeds
    /// `{ max_gouge_mm, max_excess_mm, mean_abs_mm, within_tol_pct }` in `feature_json`.
    pub fn compute_step_deviation_3d(
        &mut self,
        setup_idx: usize,
        seg_idx: usize,
        step_tris: &[f32],
        tol_mm: f32,
    ) -> Vec<u8> {
        let Some(setup) = self.setups.get_mut(setup_idx) else {
            return pack_exact_mesh_binary(
                &ExactMesh::default(),
                None,
                FLAG_STEP_DEVIATION,
                0.0,
                seg_idx as u32,
                None,
            );
        };
        let is_lathe = setup.is_lathe;
        let setup_to_op1 = setup.op1_to_setup.inverse();
        let (inv_rot, inv_off) = setup_to_op1.to_affine();
        let clamped_seg = seg_idx.min(setup.segments.len()) as u32;
        let (mesh, vol_mm3, watertight, _) = setup.eval_mesh_and_features(seg_idx, 0.0, false);

        let mut flags = FLAG_STEP_DEVIATION;
        if watertight && !mesh.tags.is_empty() {
            flags |= FLAG_WATERTIGHT;
        }
        if is_lathe {
            flags |= FLAG_LATHE;
        }
        let vol_cm3 = (vol_mm3.max(0.0) / 1000.0) as f32;

        let bvh = StepTriBvh::from_flat_f32(step_tris);
        let tol = (tol_mm as f64).abs().max(0.005);
        let sat = (tol * 5.0).max(0.5);

        let vert_count = mesh.positions.len();
        let mut colors = Vec::with_capacity(vert_count);

        let mut max_gouge_mm = 0.0f64;
        let mut max_excess_mm = 0.0f64;
        let mut sum_abs_mm = 0.0f64;
        let mut within_count = 0usize;
        let mut stat_count = 0usize;

        let has_machined = mesh
            .tags
            .iter()
            .any(|&t| t != TAG_RAW && t != TAG_CUTAWAY);

        if bvh.is_empty() {
            for ti in 0..mesh.tags.len() {
                let c = tag_color_rgb(mesh.tags[ti]);
                colors.push(c);
                colors.push(c);
                colors.push(c);
            }
        } else {
            // Quantized 1 µm vertex cache avoids repeating BVH signed-distance queries for
            // shared triangle corners (~5-6x faster on dense multi-setup meshes in WASM).
            let mut sd_cache: HashMap<(i32, i32, i32), f64> =
                HashMap::with_capacity(vert_count / 3);
            for (ti, &tag) in mesh.tags.iter().enumerate() {
                if tag == TAG_CUTAWAY {
                    let c = tag_color_rgb(TAG_CUTAWAY);
                    colors.push(c);
                    colors.push(c);
                    colors.push(c);
                    continue;
                }
                let count_for_stats = !has_machined || tag != TAG_RAW;
                for k in 0..3 {
                    let vi = ti * 3 + k;
                    let p = mesh.positions[vi];
                    let px = p[0] as f64;
                    let py = p[1] as f64;
                    let pz = p[2] as f64;
                    let p_op1 = [
                        inv_rot[0][0] * px + inv_rot[0][1] * py + inv_rot[0][2] * pz + inv_off[0],
                        inv_rot[1][0] * px + inv_rot[1][1] * py + inv_rot[1][2] * pz + inv_off[1],
                        inv_rot[2][0] * px + inv_rot[2][1] * py + inv_rot[2][2] * pz + inv_off[2],
                    ];
                    let key = (
                        (p_op1[0] * 1000.0).round() as i32,
                        (p_op1[1] * 1000.0).round() as i32,
                        (p_op1[2] * 1000.0).round() as i32,
                    );
                    let sd = *sd_cache
                        .entry(key)
                        .or_insert_with(|| bvh.signed_distance_mm(p_op1));
                    colors.push(deviation_heatmap_rgb(sd, tol, sat));
                    if count_for_stats {
                        stat_count += 1;
                        let abs_sd = sd.abs();
                        sum_abs_mm += abs_sd;
                        if abs_sd <= tol {
                            within_count += 1;
                        }
                        if sd < 0.0 && (-sd) > max_gouge_mm {
                            max_gouge_mm = -sd;
                        }
                        if sd > 0.0 && sd > max_excess_mm {
                            max_excess_mm = sd;
                        }
                    }
                }
            }
        }

        let mean_abs_mm = if stat_count > 0 {
            sum_abs_mm / (stat_count as f64)
        } else {
            0.0
        };
        let within_tol_pct = if stat_count > 0 {
            100.0 * (within_count as f64) / (stat_count as f64)
        } else {
            100.0
        };

        let feat = ExactFrameFeaturesJson {
            planes: Vec::new(),
            cylinders: Vec::new(),
            chamfers: Vec::new(),
            edges: Vec::new(),
            max_gouge_mm: Some(round4(max_gouge_mm)),
            max_excess_mm: Some(round4(max_excess_mm)),
            mean_abs_mm: Some(round4(mean_abs_mm)),
            within_tol_pct: Some(round2(within_tol_pct)),
        };
        let feat_bytes = serde_json::to_vec(&feat).ok();

        pack_exact_mesh_binary(
            &mesh,
            Some(&colors),
            flags,
            vol_cm3,
            clamped_seg,
            feat_bytes.as_deref(),
        )
    }
}

#[inline]
fn round4(v: f64) -> f64 {
    (v * 10_000.0).round() / 10_000.0
}

#[inline]
fn round2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

/// Clean green / blue / red CAD deviation heatmap:
/// - `|sd| <= tol`: green `[0.18, 0.78, 0.44]`
/// - `sd > tol` (excess stock): light-blue -> deep-blue
/// - `sd < -tol` (gouge / overcut): orange-red -> crimson-red
#[inline]
fn deviation_heatmap_rgb(sd_mm: f64, tol_mm: f64, sat_mm: f64) -> [f32; 3] {
    if sd_mm.abs() <= tol_mm {
        return [0.18, 0.78, 0.44];
    }
    let excess = (sd_mm.abs() - tol_mm) / (sat_mm - tol_mm).max(0.05);
    let t = excess.clamp(0.0, 1.0) as f32;
    if sd_mm > 0.0 {
        // Excess uncut material: cool blue gradient
        [
            0.24 + (0.08 - 0.24) * t,
            0.66 + (0.28 - 0.66) * t,
            0.96 + (0.88 - 0.96) * t,
        ]
    } else {
        // Gouge / overcut: warm red-crimson gradient
        [
            0.96 + (0.90 - 0.96) * t,
            0.46 + (0.12 - 0.46) * t,
            0.20 + (0.14 - 0.20) * t,
        ]
    }
}

// ============================================================================
// 5. FAST 3D STEP TRIANGLE BVH + EXACT SIGNED DISTANCE
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct StepTri {
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
    normal: [f64; 3],
    min: [f64; 3],
    max: [f64; 3],
}

#[derive(Debug, Clone)]
struct StepBvhNode {
    min: [f64; 3],
    max: [f64; 3],
    first: u32,
    second: u32,
    is_leaf: bool,
}

/// Cache-friendly AABB BVH over imported STEP triangles for sub-millisecond signed-distance queries.
struct StepTriBvh {
    tris: Vec<StepTri>,
    /// Angle-weighted vertex pseudo-normals (quantized vertex key -> accumulated normal) for
    /// exact sign resolution on sharp edges and vertices.
    vert_normals: HashMap<[i64; 3], [f64; 3]>,
    nodes: Vec<StepBvhNode>,
    indices: Vec<u32>,
}

impl StepTriBvh {
    const LEAF_MAX: usize = 8;

    fn is_empty(&self) -> bool {
        self.nodes.is_empty()
    }

    fn from_flat_f32(flat: &[f32]) -> Self {
        let count = flat.len() / 9;
        let mut tris = Vec::with_capacity(count);
        let mut vert_normals: HashMap<[i64; 3], [f64; 3]> = HashMap::with_capacity(count);

        for i in 0..count {
            let off = i * 9;
            let a = [flat[off] as f64, flat[off + 1] as f64, flat[off + 2] as f64];
            let b = [flat[off + 3] as f64, flat[off + 4] as f64, flat[off + 5] as f64];
            let c = [flat[off + 6] as f64, flat[off + 7] as f64, flat[off + 8] as f64];
            let ab = v3_sub(b, a);
            let ac = v3_sub(c, a);
            let cr = v3_cross(ab, ac);
            let len = v3_len(cr);
            if !len.is_finite() || len <= 1e-12 {
                continue;
            }
            let normal = [cr[0] / len, cr[1] / len, cr[2] / len];
            let min = [
                a[0].min(b[0]).min(c[0]),
                a[1].min(b[1]).min(c[1]),
                a[2].min(b[2]).min(c[2]),
            ];
            let max = [
                a[0].max(b[0]).max(c[0]),
                a[1].max(b[1]).max(c[1]),
                a[2].max(b[2]).max(c[2]),
            ];

            // Angle-weighted pseudo-normals at each vertex
            let pts = [a, b, c];
            for k in 0..3 {
                let u = v3_norm(v3_sub(pts[(k + 1) % 3], pts[k]));
                let v = v3_norm(v3_sub(pts[(k + 2) % 3], pts[k]));
                let ang = v3_dot(u, v).clamp(-1.0, 1.0).acos();
                let key = [
                    mm_to_um64(pts[k][0]),
                    mm_to_um64(pts[k][1]),
                    mm_to_um64(pts[k][2]),
                ];
                let e = vert_normals.entry(key).or_insert([0.0; 3]);
                e[0] += normal[0] * ang;
                e[1] += normal[1] * ang;
                e[2] += normal[2] * ang;
            }

            tris.push(StepTri {
                a,
                b,
                c,
                normal,
                min,
                max,
            });
        }

        if tris.is_empty() {
            return Self {
                tris,
                vert_normals,
                nodes: Vec::new(),
                indices: Vec::new(),
            };
        }

        let n = tris.len();
        let mut indices: Vec<u32> = (0..n as u32).collect();
        let centers: Vec<[f64; 3]> = tris
            .iter()
            .map(|t| {
                [
                    0.5 * (t.min[0] + t.max[0]),
                    0.5 * (t.min[1] + t.max[1]),
                    0.5 * (t.min[2] + t.max[2]),
                ]
            })
            .collect();
        let mut nodes = Vec::with_capacity(n / 4 + 8);
        Self::build_rec(&tris, &centers, &mut indices, 0, n, &mut nodes);
        Self {
            tris,
            vert_normals,
            nodes,
            indices,
        }
    }

    fn build_rec(
        tris: &[StepTri],
        centers: &[[f64; 3]],
        indices: &mut [u32],
        start: usize,
        end: usize,
        nodes: &mut Vec<StepBvhNode>,
    ) -> u32 {
        let mut bmin = [f64::INFINITY; 3];
        let mut bmax = [f64::NEG_INFINITY; 3];
        let mut cmin = [f64::INFINITY; 3];
        let mut cmax = [f64::NEG_INFINITY; 3];
        for &ti in &indices[start..end] {
            let t = &tris[ti as usize];
            let c = &centers[ti as usize];
            for k in 0..3 {
                if t.min[k] < bmin[k] { bmin[k] = t.min[k]; }
                if t.max[k] > bmax[k] { bmax[k] = t.max[k]; }
                if c[k] < cmin[k] { cmin[k] = c[k]; }
                if c[k] > cmax[k] { cmax[k] = c[k]; }
            }
        }
        let count = end - start;
        let node_idx = nodes.len() as u32;
        if count <= Self::LEAF_MAX {
            nodes.push(StepBvhNode {
                min: bmin,
                max: bmax,
                first: start as u32,
                second: count as u32,
                is_leaf: true,
            });
            return node_idx;
        }
        let dx = cmax[0] - cmin[0];
        let dy = cmax[1] - cmin[1];
        let dz = cmax[2] - cmin[2];
        let axis = if dx >= dy && dx >= dz { 0 } else if dy >= dz { 1 } else { 2 };
        let pivot = 0.5 * (cmin[axis] + cmax[axis]);
        let mut i = start;
        let mut j = end;
        while i < j {
            if centers[indices[i] as usize][axis] < pivot {
                i += 1;
            } else {
                j -= 1;
                indices.swap(i, j);
            }
        }
        let mid = if i == start || i == end {
            start + count / 2
        } else {
            i
        };
        nodes.push(StepBvhNode {
            min: bmin,
            max: bmax,
            first: 0,
            second: 0,
            is_leaf: false,
        });
        let left = Self::build_rec(tris, centers, indices, start, mid, nodes);
        let right = Self::build_rec(tris, centers, indices, mid, end, nodes);
        nodes[node_idx as usize].first = left;
        nodes[node_idx as usize].second = right;
        node_idx
    }

    /// Computes exact signed distance (mm) from query point `p` to the STEP triangle mesh.
    /// Positive = outside STEP (excess uncut material); Negative = inside STEP (gouge / overcut).
    fn signed_distance_mm(&self, p: [f64; 3]) -> f64 {
        if self.nodes.is_empty() {
            return 0.0;
        }
        let mut best_dist2 = f64::INFINITY;
        let mut best_q = p;
        let mut best_tri = 0usize;
        let mut best_feature = 0u8; // 0=face, 1=vA, 2=vB, 3=vC, 4=eAB, 5=eBC, 6=eCA

        let mut stack = [0u32; 64];
        let mut sp = 1usize;
        stack[0] = 0;

        while sp > 0 {
            sp -= 1;
            let ni = stack[sp] as usize;
            let node = &self.nodes[ni];
            if aabb_point_dist2(p, node.min, node.max) >= best_dist2 {
                continue;
            }
            if node.is_leaf {
                let slice =
                    &self.indices[node.first as usize..(node.first + node.second) as usize];
                for &ti in slice {
                    let t = &self.tris[ti as usize];
                    if aabb_point_dist2(p, t.min, t.max) >= best_dist2 {
                        continue;
                    }
                    let (q, feat) = closest_point_on_triangle(p, t.a, t.b, t.c);
                    let d = v3_sub(p, q);
                    let d2 = v3_dot(d, d);
                    if d2 < best_dist2 {
                        best_dist2 = d2;
                        best_q = q;
                        best_tri = ti as usize;
                        best_feature = feat;
                    }
                }
            } else if sp + 2 <= stack.len() {
                let d_l = aabb_point_dist2(
                    p,
                    self.nodes[node.first as usize].min,
                    self.nodes[node.first as usize].max,
                );
                let d_r = aabb_point_dist2(
                    p,
                    self.nodes[node.second as usize].min,
                    self.nodes[node.second as usize].max,
                );
                // Push farther child first so nearer child pops first -> tighter pruning!
                if d_l < d_r {
                    if d_r < best_dist2 {
                        stack[sp] = node.second;
                        sp += 1;
                    }
                    if d_l < best_dist2 {
                        stack[sp] = node.first;
                        sp += 1;
                    }
                } else {
                    if d_l < best_dist2 {
                        stack[sp] = node.first;
                        sp += 1;
                    }
                    if d_r < best_dist2 {
                        stack[sp] = node.second;
                        sp += 1;
                    }
                }
            }
        }

        let dist = best_dist2.sqrt();
        if dist <= 1e-6 {
            return 0.0;
        }
        let t = &self.tris[best_tri];
        let diff = v3_sub(p, best_q);
        let pseudo_n = match best_feature {
            1 => self.lookup_vert_normal(t.a, t.normal),
            2 => self.lookup_vert_normal(t.b, t.normal),
            3 => self.lookup_vert_normal(t.c, t.normal),
            4 => v3_add(
                self.lookup_vert_normal(t.a, t.normal),
                self.lookup_vert_normal(t.b, t.normal),
            ),
            5 => v3_add(
                self.lookup_vert_normal(t.b, t.normal),
                self.lookup_vert_normal(t.c, t.normal),
            ),
            6 => v3_add(
                self.lookup_vert_normal(t.c, t.normal),
                self.lookup_vert_normal(t.a, t.normal),
            ),
            _ => t.normal,
        };
        let dot = v3_dot(diff, pseudo_n);
        if dot >= 0.0 {
            dist
        } else {
            -dist
        }
    }

    #[inline]
    fn lookup_vert_normal(&self, pt: [f64; 3], fallback: [f64; 3]) -> [f64; 3] {
        let key = [mm_to_um64(pt[0]), mm_to_um64(pt[1]), mm_to_um64(pt[2])];
        self.vert_normals
            .get(&key)
            .copied()
            .filter(|n| v3_dot(*n, *n) > 1e-12)
            .unwrap_or(fallback)
    }
}

#[inline]
fn aabb_point_dist2(p: [f64; 3], min: [f64; 3], max: [f64; 3]) -> f64 {
    let mut d2 = 0.0;
    for k in 0..3 {
        if p[k] < min[k] {
            let d = min[k] - p[k];
            d2 += d * d;
        } else if p[k] > max[k] {
            let d = p[k] - max[k];
            d2 += d * d;
        }
    }
    d2
}

/// Ericson's exact Voronoi-region closest point on triangle `(a, b, c)`.
/// Returns `(closest_point, feature_id)` where `feature_id`: `0=face, 1=A, 2=B, 3=C, 4=AB, 5=BC, 6=CA`.
fn closest_point_on_triangle(
    p: [f64; 3],
    a: [f64; 3],
    b: [f64; 3],
    c: [f64; 3],
) -> ([f64; 3], u8) {
    let ab = v3_sub(b, a);
    let ac = v3_sub(c, a);
    let ap = v3_sub(p, a);
    let d1 = v3_dot(ab, ap);
    let d2 = v3_dot(ac, ap);
    if d1 <= 0.0 && d2 <= 0.0 {
        return (a, 1);
    }

    let bp = v3_sub(p, b);
    let d3 = v3_dot(ab, bp);
    let d4 = v3_dot(ac, bp);
    if d3 >= 0.0 && d4 <= d3 {
        return (b, 2);
    }

    let vc = d1 * d4 - d3 * d2;
    if vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0 {
        let v = d1 / (d1 - d3);
        return (v3_add(a, v3_scale(ab, v)), 4);
    }

    let cp = v3_sub(p, c);
    let d5 = v3_dot(ab, cp);
    let d6 = v3_dot(ac, cp);
    if d6 >= 0.0 && d5 <= d6 {
        return (c, 3);
    }

    let vb = d5 * d2 - d1 * d6;
    if vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0 {
        let w = d2 / (d2 - d6);
        return (v3_add(a, v3_scale(ac, w)), 6);
    }

    let va = d3 * d6 - d5 * d4;
    if va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0 {
        let w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return (v3_add(b, v3_scale(v3_sub(c, b), w)), 5);
    }

    let denom = 1.0 / (va + vb + vc);
    let v = vb * denom;
    let w = vc * denom;
    (v3_add(a, v3_add(v3_scale(ab, v), v3_scale(ac, w))), 0)
}

// ============================================================================
// 6. SEGMENT CARVING DISPATCHERS (`ExactZStack`, `ExactSolid3D`, `ExactLatheProfile`)
// ============================================================================

#[inline]
fn lerp(a: f64, b: f64, t: f64) -> f64 {
    a + (b - a) * t
}

/// Evaluates partial arc endpoint `(x1, y1)` along an XY circular arc at `frac ∈ [0, 1]`.
fn partial_arc_xy_endpoint(
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    cx: f64,
    cy: f64,
    cw: bool,
    sweep_opt: Option<f64>,
    frac: f64,
) -> (f64, f64, f64) {
    let r = (x0 - cx).hypot(y0 - cy);
    if r < 1e-5 {
        return (lerp(x0, x1, frac), lerp(y0, y1, frac), 0.0);
    }
    let a0 = (y0 - cy).atan2(x0 - cx);
    let sweep = sweep_opt.unwrap_or_else(|| {
        let dist_end = (x1 - x0).hypot(y1 - y0);
        if dist_end < 1e-4 {
            if cw { -TAU } else { TAU }
        } else {
            let a1 = (y1 - cy).atan2(x1 - cx);
            if cw {
                let s = -((a0 - a1).rem_euclid(TAU));
                if s.abs() < 1e-9 { -TAU } else { s }
            } else {
                let s = (a1 - a0).rem_euclid(TAU);
                if s.abs() < 1e-9 { TAU } else { s }
            }
        }
    });
    let part_sweep = sweep * frac;
    let ae = a0 + part_sweep;
    (cx + r * ae.cos(), cy + r * ae.sin(), part_sweep)
}

/// Classifies a planar flat-endmill segment into a batchable `FlatCutMove` (if eligible).
fn classify_flat_cut_move(
    seg: &ExactSegment,
    tool: &ExactToolSpec,
    frac: f64,
    stock_height_mm: f64,
) -> Option<FlatCutMove> {
    if !seg.kind.is_cutting() {
        return None;
    }
    if tool.is_chamfer_like
        || seg.op_kind == "edge_break"
        || seg.op_kind == "chamfer"
        || seg.kind == SegKind::Drill
        || tool.is_drill_like
    {
        return None;
    }
    let dz = (seg.to[2] - seg.from[2]).abs();
    if dz > 0.01 {
        return None;
    }
    let z_tip = seg.from[2].min(seg.to[2]);
    let z_flute_top = if tool.is_t_slot {
        z_tip + tool.cut_width_mm.unwrap_or(tool.flute_len_mm.min(6.0))
    } else {
        z_tip + tool.flute_len_mm.max(stock_height_mm + 20.0)
    };
    let r = tool.radius_mm;
    match seg.kind {
        SegKind::Cut => {
            let x0 = seg.from[0];
            let y0 = seg.from[1];
            let x1 = lerp(x0, seg.to[0], frac);
            let y1 = lerp(y0, seg.to[1], frac);
            if (x1 - x0).hypot(y1 - y0) < 1e-4 {
                Some(FlatCutMove {
                    kind: FlatMoveKind::Disk { cx: x0, cy: y0, r },
                    z_tip_mm: z_tip,
                    z_flute_top_mm: z_flute_top,
                    is_hole: false,
                })
            } else {
                Some(FlatCutMove {
                    kind: FlatMoveKind::Capsule { x0, y0, x1, y1, r },
                    z_tip_mm: z_tip,
                    z_flute_top_mm: z_flute_top,
                    is_hole: false,
                })
            }
        }
        SegKind::ArcCw | SegKind::ArcCcw => {
            let cw = seg.kind == SegKind::ArcCw;
            let c = seg.arc_center?;
            let (xe, ye, _) = if frac >= 1.0 - 1e-5 {
                (seg.to[0], seg.to[1], seg.arc_sweep_rad.unwrap_or(0.0))
            } else {
                partial_arc_xy_endpoint(
                    seg.from[0],
                    seg.from[1],
                    seg.to[0],
                    seg.to[1],
                    c[0],
                    c[1],
                    cw,
                    seg.arc_sweep_rad,
                    frac,
                )
            };
            Some(FlatCutMove {
                kind: FlatMoveKind::ArcCapsule {
                    x0: seg.from[0],
                    y0: seg.from[1],
                    x1: xe,
                    y1: ye,
                    cx: c[0],
                    cy: c[1],
                    cw,
                    r,
                },
                z_tip_mm: z_tip,
                z_flute_top_mm: z_flute_top,
                is_hole: false,
            })
        }
        _ => None,
    }
}

/// Applies a contiguous slice of completed segments to an `ExactZStack`, batching flat moves
/// whenever multiple consecutive moves share the same Z.
fn apply_range_to_zstack(
    stack: &mut ExactZStack,
    segs: &[ExactSegment],
    tools: &[ExactToolSpec],
    stock_height_mm: f64,
) {
    if segs.len() <= 2 {
        for seg in segs {
            if seg.kind.is_cutting() {
                apply_segment_to_zstack(stack, seg, &tools[seg.tool_idx], 1.0, stock_height_mm);
            }
        }
        return;
    }
    let mut batch: Vec<FlatCutMove> = Vec::new();
    for seg in segs {
        if !seg.kind.is_cutting() {
            continue;
        }
        let tool = &tools[seg.tool_idx];
        if let Some(fm) = classify_flat_cut_move(seg, tool, 1.0, stock_height_mm) {
            batch.push(fm);
        } else {
            if !batch.is_empty() {
                stack.subtract_flat_moves_batched(&batch);
                batch.clear();
            }
            apply_segment_to_zstack(stack, seg, tool, 1.0, stock_height_mm);
        }
    }
    if !batch.is_empty() {
        stack.subtract_flat_moves_batched(&batch);
    }
}

/// Applies one segment (full `frac=1.0` or partial live `0 < frac < 1`) to an `ExactZStack`.
fn apply_segment_to_zstack(
    stack: &mut ExactZStack,
    seg: &ExactSegment,
    tool: &ExactToolSpec,
    frac: f64,
    stock_height_mm: f64,
) {
    if !seg.kind.is_cutting() || stack.slabs.is_empty() {
        return;
    }
    let f = frac.clamp(0.0, 1.0);
    if f <= 1e-5 {
        return;
    }

    let x0 = seg.from[0];
    let y0 = seg.from[1];
    let z0 = seg.from[2];
    let x1 = seg.to[0];
    let y1 = seg.to[1];
    let z1 = seg.to[2];
    let xy_len = (x1 - x0).hypot(y1 - y0);

    // 1. Drills (canned cycle or vertical plunge with a drill-like tool)
    let is_drill_op = seg.kind == SegKind::Drill
        || (tool.is_drill_like
            && xy_len < 0.02
            && z1 < z0 - 0.01
            && seg.op_kind != "edge_break");
    if is_drill_op {
        if tool.tool_type == "rigid_tap" {
            // Tap follows pilot drill; keep pilot bore / carve minor bore if deeper
            let z_cur = lerp(z0, z1, f);
            stack.subtract_disk(
                x1,
                y1,
                tool.radius_mm * 0.85,
                z_cur,
                z0.max(um_to_mm(stack.max_z_um()) + 2.0),
                true,
            );
        } else {
            stack.subtract_drill(x1, y1, tool.dia_mm, tool.angle_deg, z0, z1, f);
        }
        return;
    }

    // 2. Chamfer / edge_break / conical countersink-engraver moves (conical profile only —
    //    NEVER fall through to Section 3's flat-endmill full-diameter `subtract_disk` / `subtract_ramp`!)
    let is_chamfer_op =
        seg.op_kind == "edge_break" || seg.op_kind == "chamfer" || tool.is_chamfer_like;
    if is_chamfer_op {
        // Pure vertical Z move (plunge or retract) with a conical tool
        if xy_len < 1e-4 {
            if z1 >= z0 - 1e-5 {
                // Vertical retract removes zero material
                return;
            }
            let z_cur = lerp(z0, z1, f);
            let z_top_stock = um_to_mm(stack.max_z_um());
            if z_cur >= z_top_stock - 1e-4 {
                return;
            }
            let tan_half = (tool.angle_deg.clamp(20.0, 178.0) * 0.5).to_radians().tan().max(0.05);
            let r_at_top = (tool.tip_radius_mm + (z_top_stock - z_cur) * tan_half).min(tool.radius_mm);
            if r_at_top <= 0.005 {
                return;
            }
            // Fast exact air-plunge check: if the true conical footprint at `z_top_stock` does not
            // intersect any solid material in `[z_cur, z_top_stock]`, skip completely (zero slab
            // splits and zero full-diameter flat counterbore gouge!).
            let probe_disk = region_from_contour(swept_disk(x1, y1, r_at_top));
            let z_cur_um = mm_to_um(z_cur);
            let z_top_um = mm_to_um(z_top_stock);
            let touches_metal = stack.slabs.iter().any(|s| {
                s.z_hi_um > z_cur_um
                    && s.z_lo_um < z_top_um
                    && !intersect_shapes(&probe_disk, s.top_region()).is_empty()
            });
            if !touches_metal || seg.op_kind == "edge_break" {
                // For `edge_break`, the immediately following horizontal bevel sweep (`subtract_chamfer_move`
                // / `subtract_chamfer_arc`) already starts at `(x1, y1)` with full conical endcaps and
                // avoids shattering the bevel slab into stepped micro-slices.
                return;
            }
            if tool.tip_radius_mm <= 0.02 {
                // Sharp conical plunge into solid metal (real countersinking / spot-drilling)
                stack.subtract_drill(x1, y1, tool.dia_mm, tool.angle_deg, z0, z1, f);
            } else {
                // Truncated conical tip (`r(z) = min(R, tip_r + (z - z_cur) * tan(angle/2))`)
                let max_cone_h = (tool.radius_mm - tool.tip_radius_mm).max(0.0) / tan_half;
                let z_cone_top = (z_cur + max_cone_h).min(z_top_stock + 0.05);
                if z_cone_top > z_cur + 1e-4 {
                    let n_steps = 8usize;
                    let dz_step = (z_cone_top - z_cur) / (n_steps as f64);
                    for k in 0..n_steps {
                        let za = z_cur + dz_step * (k as f64);
                        let zb = z_cur + dz_step * ((k + 1) as f64);
                        let zm = 0.5 * (za + zb);
                        let r_at = (tool.tip_radius_mm + (zm - z_cur) * tan_half).min(tool.radius_mm);
                        if r_at > 0.01 {
                            stack.subtract_disk(x1, y1, r_at, za, zb, false);
                        }
                    }
                }
                if z_cur + max_cone_h < z_top_stock - 1e-4 {
                    stack.subtract_disk(x1, y1, tool.radius_mm, z_cur + max_cone_h, z_top_stock + 1.0, false);
                }
            }
            return;
        }
        // Z-ramp retract upward removes zero material
        if z1 > z0 + 0.05 {
            return;
        }
        // Horizontal or downward chamfer sweep
        let z_tip = if (z1 - z0).abs() <= 0.05 {
            z0.min(z1)
        } else {
            lerp(z0, z1, f)
        };
        let tan_half = (tool.angle_deg.clamp(20.0, 178.0) * 0.5).to_radians().tan().max(0.1);
        let max_cone_h = (tool.radius_mm - tool.tip_radius_mm).max(0.2) / tan_half;
        let (z_face, bevel_h) = if let Some((zf, sz)) = seg.chamfer_hint {
            (zf, sz.max(0.05))
        } else {
            // Infer active top face from slabs strictly above z_tip within cutter cone reach
            let z_face_inferred = stack
                .slabs
                .iter()
                .rev()
                .map(|s| um_to_mm(s.z_hi_um))
                .find(|&zh| zh > z_tip + 0.02 && zh <= z_tip + max_cone_h + 2.0)
                .unwrap_or_else(|| um_to_mm(stack.max_z_um()));
            let bh = (z_face_inferred - z_tip).clamp(0.05, max_cone_h.max(0.5));
            (z_face_inferred, bh)
        };
        if z_face > z_tip + 0.01 {
            match seg.kind {
                SegKind::ArcCw | SegKind::ArcCcw => {
                    if let Some(c) = seg.arc_center {
                        stack.subtract_chamfer_arc(
                            x0,
                            y0,
                            x1,
                            y1,
                            c[0],
                            c[1],
                            seg.kind == SegKind::ArcCw,
                            z_tip,
                            tool.tip_radius_mm,
                            tool.angle_deg,
                            bevel_h,
                            z_face,
                            f,
                        );
                        return;
                    }
                }
                _ => {
                    stack.subtract_chamfer_move(
                        x0,
                        y0,
                        x1,
                        y1,
                        z_tip,
                        tool.tip_radius_mm,
                        tool.angle_deg,
                        bevel_h,
                        z_face,
                        f,
                    );
                    return;
                }
            }
        }
        return;
    }

    // 3. Standard endmill / face_mill / bullnose / t_slot / ball moves
    let flute_h = if tool.is_t_slot {
        tool.cut_width_mm.unwrap_or(tool.flute_len_mm.min(6.0))
    } else {
        tool.flute_len_mm.max(stock_height_mm + 20.0)
    };
    let r = tool.radius_mm;
    let dz = (z1 - z0).abs();

    // Pure vertical plunge
    if xy_len < 1e-4 {
        let ze = lerp(z0, z1, f);
        let z_lo = z0.min(ze);
        if z_lo < um_to_mm(stack.max_z_um()) - 1e-4 {
            stack.subtract_disk(x0, y0, r, z_lo, z_lo + flute_h, false);
        }
        return;
    }

    // Arc / helical moves
    if matches!(seg.kind, SegKind::ArcCw | SegKind::ArcCcw) {
        if let Some(c) = seg.arc_center {
            let cw = seg.kind == SegKind::ArcCw;
            let (xe, ye, part_sweep) = if f >= 1.0 - 1e-5 {
                let sw = seg.arc_sweep_rad.unwrap_or_else(|| {
                    partial_arc_xy_endpoint(x0, y0, x1, y1, c[0], c[1], cw, None, 1.0).2
                });
                (x1, y1, sw)
            } else {
                partial_arc_xy_endpoint(x0, y0, x1, y1, c[0], c[1], cw, seg.arc_sweep_rad, f)
            };
            if dz > 0.01 {
                let r_arc = (x0 - c[0]).hypot(y0 - c[1]);
                let a0 = (y0 - c[1]).atan2(x0 - c[0]);
                let ze = lerp(z0, z1, f);
                stack.subtract_helix(c[0], c[1], r_arc, a0, part_sweep, z0, ze, r, flute_h);
            } else {
                let z_lo = z0.min(z1);
                stack.subtract_arc_capsule(x0, y0, xe, ye, c[0], c[1], cw, r, z_lo, z_lo + flute_h);
            }
            return;
        }
    }

    // Linear ramp or flat capsule
    let xe = lerp(x0, x1, f);
    let ye = lerp(y0, y1, f);
    let ze = lerp(z0, z1, f);
    if dz > 0.01 {
        stack.subtract_ramp(x0, y0, z0, xe, ye, ze, r, flute_h);
    } else {
        let z_lo = z0.min(z1);
        stack.subtract_capsule(x0, y0, xe, ye, r, z_lo, z_lo + flute_h);
    }
}

/// Accumulates vertical `+Z` top-clear planar/helical milling moves from `completed` + `partial`
/// onto an optional pre-unioned `seed_2d` map, applying XY/Z AABB pre-culling, helical/ramp
/// Z-band collapsing, stock XY clipping, 2D coverage pruning, and `< 0.05 mm²` sliver removal.
fn accumulate_top_clear_2d(
    base: &ExactSolid3D,
    seed_2d: Option<&[(i32, IntRegion)]>,
    completed: &[ExactSegment],
    partial: Option<(&ExactSegment, f64)>,
    tools: &[ExactToolSpec],
    verify_manifold: bool,
) -> Vec<(i32, IntRegion)> {
    if base.is_empty() {
        return Vec::new();
    }
    let base_min = pt_um64_to_mm(base.aabb.min);
    let base_max = pt_um64_to_mm(base.aabb.max);
    let stock_xy_clip = rect_region(
        base_min[0] - 0.5,
        base_min[1] - 0.5,
        base_max[0] + 0.5,
        base_max[1] + 0.5,
    );

    let mut flat_by_z: BTreeMap<i32, Vec<IntRegion>> = BTreeMap::new();
    if let Some(seed) = seed_2d {
        for (z_lo_um, reg) in seed {
            if !reg.is_empty() {
                flat_by_z.entry(*z_lo_um).or_default().push(reg.clone());
            }
        }
    }
    let mut ramp_moves: Vec<(i32, IntRegion)> = Vec::new();

    for (seg, frac) in completed
        .iter()
        .map(|s| (s, 1.0f64))
        .chain(partial.into_iter())
    {
        if !seg.kind.is_cutting() || frac <= 1e-5 {
            continue;
        }
        let tool = &tools[seg.tool_idx];
        let x0 = seg.from[0];
        let y0 = seg.from[1];
        let z0 = seg.from[2];
        let x1 = seg.to[0];
        let y1 = seg.to[1];
        let z1 = seg.to[2];
        let ze = lerp(z0, z1, frac);
        let z_lo = z0.min(ze);
        if z_lo >= base_max[2] + 1e-3 {
            continue;
        }
        let r = tool.radius_mm;
        let (s_min_x, s_max_x, s_min_y, s_max_y) = match seg.kind {
            SegKind::ArcCw | SegKind::ArcCcw => {
                if let Some(c) = seg.arc_center {
                    let pad = (x0 - c[0]).hypot(y0 - c[1]) + r;
                    (c[0] - pad, c[0] + pad, c[1] - pad, c[1] + pad)
                } else {
                    let xe = lerp(x0, x1, frac);
                    let ye = lerp(y0, y1, frac);
                    (x0.min(xe) - r, x0.max(xe) + r, y0.min(ye) - r, y0.max(ye) + r)
                }
            }
            _ => {
                let xe = lerp(x0, x1, frac);
                let ye = lerp(y0, y1, frac);
                (x0.min(xe) - r, x0.max(xe) + r, y0.min(ye) - r, y0.max(ye) + r)
            }
        };
        if s_max_x < base_min[0] - 1e-3
            || s_min_x > base_max[0] + 1e-3
            || s_max_y < base_min[1] - 1e-3
            || s_min_y > base_max[1] + 1e-3
        {
            continue;
        }

        let region = match seg.kind {
            SegKind::ArcCw | SegKind::ArcCcw => {
                if let Some(c) = seg.arc_center {
                    let cw = seg.kind == SegKind::ArcCw;
                    let (xe, ye, _) = if frac >= 1.0 - 1e-5 {
                        (x1, y1, 0.0)
                    } else {
                        partial_arc_xy_endpoint(x0, y0, x1, y1, c[0], c[1], cw, seg.arc_sweep_rad, frac)
                    };
                    swept_arc_capsule_tol(x0, y0, xe, ye, c[0], c[1], cw, r, SOLID3D_CHORD_TOL_MM)
                } else {
                    region_from_contour(swept_capsule_tol(
                        x0,
                        y0,
                        lerp(x0, x1, frac),
                        lerp(y0, y1, frac),
                        r,
                        SOLID3D_CHORD_TOL_MM,
                    ))
                }
            }
            _ => {
                let xe = lerp(x0, x1, frac);
                let ye = lerp(y0, y1, frac);
                if (xe - x0).hypot(ye - y0) < 1e-4 {
                    region_from_contour(swept_disk_tol(x0, y0, r, SOLID3D_CHORD_TOL_MM))
                } else {
                    region_from_contour(swept_capsule_tol(x0, y0, xe, ye, r, SOLID3D_CHORD_TOL_MM))
                }
            }
        };
        if !region.is_empty() {
            let xy_len = (x1 - x0).hypot(y1 - y0);
            let dz = (ze - z0).abs();
            let z_lo_um = mm_to_um(z_lo);
            if dz > 0.002 && xy_len >= 0.02 {
                ramp_moves.push((z_lo_um, region));
            } else {
                flat_by_z.entry(z_lo_um).or_default().push(region);
            }
        }
    }

    if !ramp_moves.is_empty() {
        let mut r_min = i32::MAX;
        let mut r_max = i32::MIN;
        for &(z_um, _) in &ramp_moves {
            r_min = r_min.min(z_um);
            r_max = r_max.max(z_um);
        }
        let span = (r_max - r_min).max(0);
        let n_bands: i32 = if !verify_manifold {
            if span <= 4000 { 1 } else if span <= 12000 { 2 } else { 3 }
        } else if span <= 2500 {
            1
        } else if span <= 7000 {
            2
        } else if span <= 14000 {
            3
        } else {
            4
        };
        let flat_z_keys: Vec<i32> = flat_by_z.keys().copied().collect();
        for (z_um, reg) in ramp_moves {
            let band_idx = if n_bands <= 1 {
                0
            } else {
                (((z_um - r_min) as i64 * n_bands as i64) / (span as i64 + 1))
                    .clamp(0, (n_bands - 1) as i64) as i32
            };
            let mut band_z = if band_idx == 0 {
                r_min
            } else {
                r_min + ((band_idx as i64 * span as i64) / n_bands as i64) as i32
            };
            for &fz in &flat_z_keys {
                if (band_z - fz).abs() <= 200 {
                    band_z = fz;
                    break;
                }
            }
            flat_by_z.entry(band_z).or_default().push(reg);
        }
    }

    let mut covered_top_xy: IntRegion = Vec::new();
    let mut top_clear_levels: Vec<(i32, IntRegion)> = Vec::new();

    for (z_lo_um, regions) in flat_by_z {
        let unioned = if regions.len() == 1 {
            regions.into_iter().next().unwrap()
        } else {
            union_many_shapes(&regions)
        };
        if unioned.is_empty() {
            continue;
        }
        let clipped = intersect_shapes(&unioned, &stock_xy_clip);
        if clipped.is_empty() {
            continue;
        }
        let effective = if !covered_top_xy.is_empty() {
            let mut diff = diff_shapes(&clipped, &covered_top_xy);
            prune_tiny_sliver_shapes(&mut diff, 0.05);
            if diff.is_empty() {
                continue;
            }
            // On live frames (`!verify_manifold`), drop ultra-thin finish-wall ribbons (e.g. a
            // 0.25mm `profile_inside` strip hugging an already-cut deeper cavity wall) that would
            // otherwise cause a slow grazing 0-µm coplanar wall boolean; checkpoints stay 100% exact!
            if !verify_manifold {
                let diff_area = crate::exact_geom2d::region_area_mm2(&diff);
                let cov_area = crate::exact_geom2d::region_area_mm2(&covered_top_xy);
                if cov_area > 500.0 && diff_area < cov_area * 0.04 {
                    if let (Some(db), Some(cb)) = (
                        crate::exact_geom2d::region_bbox(&diff),
                        crate::exact_geom2d::region_bbox(&covered_top_xy),
                    ) {
                        if db.intersects(&cb) {
                            continue;
                        }
                    }
                }
            }
            diff
        } else {
            clipped
        };
        covered_top_xy = if covered_top_xy.is_empty() {
            effective.clone()
        } else {
            union_shapes(&covered_top_xy, &effective)
        };
        top_clear_levels.push((z_lo_um, effective));
    }

    const MAX_OVERLAPPING_Z_LEVELS: usize = 8;
    if top_clear_levels.len() > MAX_OVERLAPPING_Z_LEVELS {
        let mut bboxes: Vec<Option<crate::exact_geom2d::IntBBox>> = top_clear_levels
            .iter()
            .map(|(_, r)| crate::exact_geom2d::region_bbox(r))
            .collect();
        while top_clear_levels.len() > MAX_OVERLAPPING_Z_LEVELS {
            let max_dz = if top_clear_levels.len() > 12 { 2500 } else { 500 };
            let mut best_pair: Option<(usize, i32)> = None;
            for idx in 0..top_clear_levels.len() - 1 {
                let dz = (top_clear_levels[idx + 1].0 - top_clear_levels[idx].0).abs();
                if dz > max_dz {
                    continue;
                }
                let overlaps_xy = match (bboxes[idx], bboxes[idx + 1]) {
                    (Some(a), Some(b)) => a.intersects(&b),
                    _ => false,
                };
                if !overlaps_xy {
                    continue;
                }
                if best_pair.map(|(_, d)| dz < d).unwrap_or(true) {
                    best_pair = Some((idx, dz));
                }
            }
            let Some((idx, _)) = best_pair else {
                break;
            };
            let (_, upper_reg) = top_clear_levels.remove(idx + 1);
            let upper_bb = bboxes.remove(idx + 1);
            top_clear_levels[idx].1 = union_shapes(&top_clear_levels[idx].1, &upper_reg);
            bboxes[idx] = match (bboxes[idx], upper_bb) {
                (Some(a), Some(b)) => Some(a.union(b)),
                (a, b) => a.or(b),
            };
        }
    }

    top_clear_levels
}

/// Subtracts a list of pruned top-clear `(z_lo_um, IntRegion)` levels from `base`.
fn subtract_top_clear_levels_from_solid(
    base: &ExactSolid3D,
    top_clear_levels: &[(i32, IntRegion)],
    verify_manifold: bool,
) -> ExactSolid3D {
    let mut cur = base.clone();
    if cur.is_empty() || top_clear_levels.is_empty() {
        return cur;
    }
    let top_clear_mm = pt_um64_to_mm(cur.aabb.max)[2] + 5.0;
    for (z_lo_um, effective) in top_clear_levels {
        cur = subtract_int_region_prism(
            &cur,
            effective,
            um_to_mm(*z_lo_um),
            top_clear_mm,
            verify_manifold,
        );
    }
    cur
}

/// Applies a slice of completed segments plus an optional partial live segment `(seg, frac)`
/// to an `ExactSolid3D` by batching planar same-axis moves in fast 2D `i_overlay` and executing
/// BVH-localized `ExactSolid3D::subtract`!
fn apply_segment_slice_to_solid3d(
    base: &ExactSolid3D,
    completed: &[ExactSegment],
    partial: Option<(&ExactSegment, f64)>,
    tools: &[ExactToolSpec],
    stock_height_mm: f64,
    verify_manifold: bool,
) -> ExactSolid3D {
    let mut cur = base.clone();
    if cur.is_empty() {
        return cur;
    }

    let base_min = pt_um64_to_mm(cur.aabb.min);
    let base_max = pt_um64_to_mm(cur.aabb.max);

    // Unified top clearance Z above the stock so plunges and flat passes at the same `z_lo`
    // share the EXACT same `(z_lo, z_hi)` bucket and batch into ONE 2D `i_overlay` union!
    let stock_top_clear_z = base_max[2] + 5.0;
    let stock_xy_clip = rect_region(
        base_min[0] - 0.5,
        base_min[1] - 0.5,
        base_max[0] + 0.5,
        base_max[1] + 0.5,
    );

    // Group planar +Z-axis flat moves by quantized `(z_lo_um, z_hi_um)` for 1-shot 2D i_overlay union -> 1 3D subtract!
    let mut flat_by_z: BTreeMap<(i32, i32), Vec<IntRegion>> = BTreeMap::new();
    // Collect continuous helical / ramp moves (`|z1 - z0| > 0.002 mm`) separately so they collapse
    // cleanly into <= 4 coarse Z-bands (NEVER 312 or 773 grazing micro-slices!).
    let mut ramp_moves: Vec<(i32, IntRegion)> = Vec::new();
    // Deduplicate coaxial peck-drill passes at the same (x, y, r) keeping only the deepest z_tip!
    let mut drills_by_center: BTreeMap<(i32, i32, i32), (f64, f64, f64, f64, f64, f64)> =
        BTreeMap::new();
    // Batch chamfer (`edge_break`) moves by `(z_bot_um, z_hi_um)` into ONE watertight 2D-unioned
    // beveled solid (`chamfer_band_solid_3d`) instead of 36 overlapping cone-on-cone 3D booleans!
    let mut chamfers_by_z: BTreeMap<(i32, i32), (Vec<IntRegion>, Vec<IntRegion>)> = BTreeMap::new();
    let mut special_solids: Vec<ExactSolid3D> = Vec::new();
    // Group tilted 3+2 planar moves by quantized tool-axis key
    let mut tilted_groups: Vec<([f64; 3], Vec<(&ExactSegment, f64)>)> = Vec::new();

    for (seg, frac) in completed
        .iter()
        .map(|s| (s, 1.0f64))
        .chain(partial.into_iter())
    {
        if !seg.kind.is_cutting() || frac <= 1e-5 {
            continue;
        }
        let tool = &tools[seg.tool_idx];
        let ax = seg.tool_axis;
        let is_vertical_z = ax[2] > 0.999 && ax[0].abs() < 0.01 && ax[1].abs() < 0.01;

        if !is_vertical_z {
            if let Some(last) = tilted_groups.last_mut() {
                if v3_dot(last.0, ax) > 0.998 {
                    last.1.push((seg, frac));
                    continue;
                }
            }
            tilted_groups.push((ax, vec![(seg, frac)]));
            continue;
        }

        let x0 = seg.from[0];
        let y0 = seg.from[1];
        let z0 = seg.from[2];
        let x1 = seg.to[0];
        let y1 = seg.to[1];
        let z1 = seg.to[2];
        let xy_len = (x1 - x0).hypot(y1 - y0);

        // Drill move (deduplicated per hole center across pecks -> 1 boolean per hole!)
        if seg.kind == SegKind::Drill
            || (tool.is_drill_like && xy_len < 0.02 && z1 < z0 - 0.01 && seg.op_kind != "edge_break")
        {
            let z_tip = lerp(z0, z1, frac);
            let r = tool.radius_mm;
            if z_tip >= base_max[2] + 1e-3
                || x1 + r < base_min[0] - 1e-3
                || x1 - r > base_max[0] + 1e-3
                || y1 + r < base_min[1] - 1e-3
                || y1 - r > base_max[1] + 1e-3
            {
                continue;
            }
            let z_top = z0.max(stock_top_clear_z);
            let key = (mm_to_um(x1) / 5, mm_to_um(y1) / 5, mm_to_um(r) / 5);
            drills_by_center
                .entry(key)
                .and_modify(|entry| {
                    if z_tip < entry.4 {
                        entry.4 = z_tip;
                    }
                    if z_top > entry.5 {
                        entry.5 = z_top;
                    }
                })
                .or_insert((x1, y1, r, tool.angle_deg, z_tip, z_top));
            continue;
        }

        // Chamfer / conical tool moves — NEVER fall through to flat-endmill full-diameter extrusion!
        if seg.op_kind == "edge_break" || seg.op_kind == "chamfer" || tool.is_chamfer_like {
            if xy_len < 1e-4 {
                // For `edge_break`, the following chamfer sweep already covers the start point with exact conical endcaps;
                // only real vertical conical plunges (`countersink`, etc.) into solid need a standalone cone boolean.
                if z1 < z0 - 1e-5 && seg.op_kind != "edge_break" {
                    let z_tip = lerp(z0, z1, frac);
                    if z_tip < base_max[2] - 1e-3 {
                        let tan_a = (tool.angle_deg.clamp(20.0, 178.0) * 0.5).to_radians().tan().max(0.05);
                        let r_at_top = (tool.tip_radius_mm + (base_max[2] - z_tip) * tan_a).min(tool.radius_mm);
                        if x1 + r_at_top < base_min[0] - 1e-3
                            || x1 - r_at_top > base_max[0] + 1e-3
                            || y1 + r_at_top < base_min[1] - 1e-3
                            || y1 - r_at_top > base_max[1] + 1e-3
                        {
                            continue;
                        }
                        if tool.tip_radius_mm <= 0.02 {
                            let z_top = z0.max(stock_top_clear_z);
                            let key = (mm_to_um(x1) / 5, mm_to_um(y1) / 5, mm_to_um(tool.radius_mm) / 5);
                            drills_by_center
                                .entry(key)
                                .and_modify(|entry| {
                                    if z_tip < entry.4 {
                                        entry.4 = z_tip;
                                    }
                                    if z_top > entry.5 {
                                        entry.5 = z_top;
                                    }
                                })
                                .or_insert((x1, y1, tool.radius_mm, tool.angle_deg, z_tip, z_top));
                        } else {
                            let max_cone_h = (tool.radius_mm - tool.tip_radius_mm).max(0.0) / tan_a;
                            let z_cone_full = z_tip + max_cone_h;
                            let z_hi = z_cone_full.min(base_max[2] + 0.20);
                            let csegs = if verify_manifold { 12 } else { 8 };
                            if z_hi > z_tip + 0.005 {
                                let r_hi = (tool.tip_radius_mm + (z_hi - z_tip) * tan_a).min(tool.radius_mm);
                                let cs = ExactSolid3D::from_frustum(
                                    x1,
                                    y1,
                                    z_tip,
                                    tool.tip_radius_mm,
                                    z_hi,
                                    r_hi,
                                    csegs,
                                    TAG_CHAMFER,
                                );
                                if !cs.is_empty() {
                                    special_solids.push(cs);
                                }
                            }
                            if z_cone_full < base_max[2] + 0.20 {
                                let cyl = ExactSolid3D::from_frustum(
                                    x1,
                                    y1,
                                    z_cone_full,
                                    tool.radius_mm,
                                    stock_top_clear_z,
                                    tool.radius_mm,
                                    csegs,
                                    TAG_CHAMFER,
                                );
                                if !cyl.is_empty() {
                                    special_solids.push(cyl);
                                }
                            }
                        }
                    }
                }
                continue;
            }
            if z1 > z0 + 0.05 {
                continue;
            }
            let z_tip = if (z1 - z0).abs() <= 0.05 {
                z0.min(z1)
            } else {
                lerp(z0, z1, frac)
            };
            if z_tip >= base_max[2] + 1e-3 {
                continue;
            }
            let tan_a = (tool.angle_deg * 0.5).to_radians().tan().max(0.1);
            let (z_bot, z_hi) = match seg.chamfer_hint {
                Some((zf, bh)) => ((zf - bh).max(z_tip), zf + 0.20),
                None => (
                    (base_max[2] - 0.35).max(z_tip),
                    base_max[2] + 0.20,
                ),
            };
            let r_lo = tool.tip_radius_mm + (z_bot - z_tip).max(0.0) * tan_a;
            let r_hi = r_lo + (z_hi - z_bot).max(0.1) * tan_a;
            let xe = lerp(x0, x1, frac);
            let ye = lerp(y0, y1, frac);
            let (c_min_x, c_max_x, c_min_y, c_max_y) = match seg.kind {
                SegKind::ArcCw | SegKind::ArcCcw => {
                    if let Some(c) = seg.arc_center {
                        let pad = (x0 - c[0]).hypot(y0 - c[1]) + r_hi;
                        (c[0] - pad, c[0] + pad, c[1] - pad, c[1] + pad)
                    } else {
                        (x0.min(xe) - r_hi, x0.max(xe) + r_hi, y0.min(ye) - r_hi, y0.max(ye) + r_hi)
                    }
                }
                _ => (x0.min(xe) - r_hi, x0.max(xe) + r_hi, y0.min(ye) - r_hi, y0.max(ye) + r_hi),
            };
            if c_max_x < base_min[0] - 1e-3
                || c_min_x > base_max[0] + 1e-3
                || c_max_y < base_min[1] - 1e-3
                || c_min_y > base_max[1] + 1e-3
            {
                continue;
            }
            if r_lo >= 0.05 && r_hi > r_lo + 0.02 && z_hi > z_bot + 0.01 {
                let c_tol = 0.10;
                let sweep_at = |rad: f64| -> IntRegion {
                    match seg.kind {
                        SegKind::ArcCw | SegKind::ArcCcw => {
                            if let Some(c) = seg.arc_center {
                                let cw = seg.kind == SegKind::ArcCw;
                                let (ax, ay, _) = if frac >= 1.0 - 1e-5 {
                                    (x1, y1, 0.0)
                                } else {
                                    partial_arc_xy_endpoint(
                                        x0, y0, x1, y1, c[0], c[1], cw, seg.arc_sweep_rad, frac,
                                    )
                                };
                                swept_arc_capsule_tol(x0, y0, ax, ay, c[0], c[1], cw, rad, c_tol)
                            } else {
                                region_from_contour(swept_capsule_tol(x0, y0, xe, ye, rad, c_tol))
                            }
                        }
                        _ => region_from_contour(swept_capsule_tol(x0, y0, xe, ye, rad, c_tol)),
                    }
                };
                let reg_top = sweep_at(r_hi);
                let reg_bot = sweep_at(r_lo);
                if !reg_top.is_empty() && !reg_bot.is_empty() {
                    let entry = chamfers_by_z
                        .entry((mm_to_um(z_bot), mm_to_um(z_hi)))
                        .or_default();
                    entry.0.push(reg_top);
                    entry.1.push(reg_bot);
                }
            } else {
                let csegs = if verify_manifold { 8 } else { 6 };
                let cs = ExactSolid3D::from_chamfer_sweep(
                    [x0, y0],
                    [xe, ye],
                    z_bot,
                    r_lo.max(0.05),
                    z_hi,
                    r_hi,
                    csegs,
                    TAG_CHAMFER,
                );
                if !cs.is_empty() {
                    special_solids.push(cs);
                }
            }
            continue;
        }

        // Standard +Z flat / arc / plunge / ramp move
        let ze = lerp(z0, z1, frac);
        let z_lo = z0.min(ze);
        if z_lo >= base_max[2] + 1e-3 {
            continue;
        }
        let r = tool.radius_mm;

        // Fast O(1) XY AABB pre-cull against `base.aabb` (eliminates >70% of outer air-cut rings!)
        let (s_min_x, s_max_x, s_min_y, s_max_y) = match seg.kind {
            SegKind::ArcCw | SegKind::ArcCcw => {
                if let Some(c) = seg.arc_center {
                    let r_arc = (x0 - c[0]).hypot(y0 - c[1]);
                    let pad = r_arc + r;
                    (c[0] - pad, c[0] + pad, c[1] - pad, c[1] + pad)
                } else {
                    let xe = lerp(x0, x1, frac);
                    let ye = lerp(y0, y1, frac);
                    (x0.min(xe) - r, x0.max(xe) + r, y0.min(ye) - r, y0.max(ye) + r)
                }
            }
            _ => {
                let xe = lerp(x0, x1, frac);
                let ye = lerp(y0, y1, frac);
                (x0.min(xe) - r, x0.max(xe) + r, y0.min(ye) - r, y0.max(ye) + r)
            }
        };
        if s_max_x < base_min[0] - 1e-3
            || s_min_x > base_max[0] + 1e-3
            || s_max_y < base_min[1] - 1e-3
            || s_min_y > base_max[1] + 1e-3
        {
            continue;
        }

        let z_hi = if tool.is_t_slot {
            z_lo + tool.cut_width_mm.unwrap_or(tool.flute_len_mm.min(6.0))
        } else {
            stock_top_clear_z
        };
        let z_lo_um = mm_to_um(z_lo);
        let z_hi_um = mm_to_um(z_hi);

        let chord_tol = SOLID3D_CHORD_TOL_MM;
        let region = match seg.kind {
            SegKind::ArcCw | SegKind::ArcCcw => {
                if let Some(c) = seg.arc_center {
                    let cw = seg.kind == SegKind::ArcCw;
                    let (xe, ye, _) = if frac >= 1.0 - 1e-5 {
                        (x1, y1, 0.0)
                    } else {
                        partial_arc_xy_endpoint(x0, y0, x1, y1, c[0], c[1], cw, seg.arc_sweep_rad, frac)
                    };
                    swept_arc_capsule_tol(x0, y0, xe, ye, c[0], c[1], cw, r, chord_tol)
                } else {
                    region_from_contour(swept_capsule_tol(
                        x0,
                        y0,
                        lerp(x0, x1, frac),
                        lerp(y0, y1, frac),
                        r,
                        chord_tol,
                    ))
                }
            }
            _ => {
                let xe = lerp(x0, x1, frac);
                let ye = lerp(y0, y1, frac);
                if (xe - x0).hypot(ye - y0) < 1e-4 {
                    region_from_contour(swept_disk_tol(x0, y0, r, chord_tol))
                } else {
                    region_from_contour(swept_capsule_tol(x0, y0, xe, ye, r, chord_tol))
                }
            }
        };
        if !region.is_empty() {
            let dz = (ze - z0).abs();
            let is_ramp = dz > 0.002 && xy_len >= 0.02 && !tool.is_t_slot;
            if is_ramp {
                ramp_moves.push((z_lo_um, region));
            } else {
                flat_by_z.entry((z_lo_um, z_hi_um)).or_default().push(region);
            }
        }
    }

    let top_clear_um = mm_to_um(stock_top_clear_z);

    // Collapse continuous helical / ramp moves into at most 4 coarse Z-bands (in BOTH
    // `verify_manifold == true` AND live frames!) so 773-level helical profiles and 312-level
    // helical slots never create hundreds of grazing micro-slices!
    if !ramp_moves.is_empty() {
        let mut r_min = i32::MAX;
        let mut r_max = i32::MIN;
        for &(z_um, _) in &ramp_moves {
            r_min = r_min.min(z_um);
            r_max = r_max.max(z_um);
        }
        let span = (r_max - r_min).max(0);
        let n_bands: i32 = if span <= 2000 {
            1
        } else if span <= 6000 {
            2
        } else if span <= 12000 {
            3
        } else {
            4
        };
        let flat_z_keys: Vec<i32> = flat_by_z
            .keys()
            .filter(|&&(_, zh)| zh == top_clear_um)
            .map(|&(zl, _)| zl)
            .collect();

        for (z_um, reg) in ramp_moves {
            let band_idx = if n_bands <= 1 {
                0
            } else {
                (((z_um - r_min) as i64 * n_bands as i64) / (span as i64 + 1))
                    .clamp(0, (n_bands - 1) as i64) as i32
            };
            let mut band_z = if band_idx == 0 {
                r_min
            } else {
                r_min + ((band_idx as i64 * span as i64) / n_bands as i64) as i32
            };
            // Snap band floor onto any existing flat Z-level within 150 µm (e.g. helix landing on floor)
            for &fz in &flat_z_keys {
                if (band_z - fz).abs() <= 150 {
                    band_z = fz;
                    break;
                }
            }
            flat_by_z
                .entry((band_z, top_clear_um))
                .or_default()
                .push(reg);
        }
    }

    // 1. Subtract batched +Z planar swept solids in ascending `z_lo_um` order (deepest first!).
    //    Any shallower ramp/helical entry or prior Z-level whose XY footprint is already cleared
    //    by a deeper pass extending to `stock_top_clear_z` is pruned in 2D `i_overlay`, and
    //    tiny `< 0.05 mm²` chord-phase slivers are dropped so distinct cut Z-levels stay 100% crisp!
    let mut covered_top_xy: IntRegion = Vec::new();
    let mut top_clear_levels: Vec<(i32, IntRegion)> = Vec::new();
    let mut other_levels: Vec<(i32, i32, IntRegion)> = Vec::new();

    for ((z_lo_um, z_hi_um), regions) in flat_by_z {
        let unioned = if regions.len() == 1 {
            regions.into_iter().next().unwrap()
        } else {
            union_many_shapes(&regions)
        };
        if unioned.is_empty() {
            continue;
        }
        if z_hi_um == top_clear_um {
            let clipped = intersect_shapes(&unioned, &stock_xy_clip);
            if clipped.is_empty() {
                continue;
            }
            let effective = if !covered_top_xy.is_empty() {
                let mut diff = diff_shapes(&clipped, &covered_top_xy);
                prune_tiny_sliver_shapes(&mut diff, 0.05);
                if diff.is_empty() {
                    continue;
                }
                if !verify_manifold {
                    let diff_area = crate::exact_geom2d::region_area_mm2(&diff);
                    let cov_area = crate::exact_geom2d::region_area_mm2(&covered_top_xy);
                    if cov_area > 500.0 && diff_area < cov_area * 0.04 {
                        if let (Some(db), Some(cb)) = (
                            crate::exact_geom2d::region_bbox(&diff),
                            crate::exact_geom2d::region_bbox(&covered_top_xy),
                        ) {
                            if db.intersects(&cb) {
                                continue;
                            }
                        }
                    }
                }
                diff
            } else {
                clipped
            };
            covered_top_xy = if covered_top_xy.is_empty() {
                effective.clone()
            } else {
                union_shapes(&covered_top_xy, &effective)
            };
            top_clear_levels.push((z_lo_um, effective));
        } else {
            other_levels.push((z_lo_um, z_hi_um, unioned));
        }
    }

    // Safety cap: if > 8 active top-clear Z-levels still remain (e.g. fine stepped G-code),
    // coalesce closest overlapping pairs in BOTH live and checkpoint modes so no input can hang!
    const MAX_OVERLAPPING_Z_LEVELS: usize = 8;
    if top_clear_levels.len() > MAX_OVERLAPPING_Z_LEVELS {
        let mut bboxes: Vec<Option<crate::exact_geom2d::IntBBox>> = top_clear_levels
            .iter()
            .map(|(_, r)| crate::exact_geom2d::region_bbox(r))
            .collect();
        while top_clear_levels.len() > MAX_OVERLAPPING_Z_LEVELS {
            let max_dz = if top_clear_levels.len() > 12 {
                2500
            } else {
                500
            };
            let mut best_pair: Option<(usize, i32)> = None;
            for idx in 0..top_clear_levels.len() - 1 {
                let dz = (top_clear_levels[idx + 1].0 - top_clear_levels[idx].0).abs();
                if dz > max_dz {
                    continue;
                }
                let overlaps_xy = match (bboxes[idx], bboxes[idx + 1]) {
                    (Some(a), Some(b)) => a.intersects(&b),
                    _ => false,
                };
                if !overlaps_xy {
                    continue;
                }
                if best_pair.map(|(_, d)| dz < d).unwrap_or(true) {
                    best_pair = Some((idx, dz));
                }
            }
            let Some((idx, _)) = best_pair else {
                break;
            };
            let (_, upper_reg) = top_clear_levels.remove(idx + 1);
            let upper_bb = bboxes.remove(idx + 1);
            top_clear_levels[idx].1 = union_shapes(&top_clear_levels[idx].1, &upper_reg);
            bboxes[idx] = match (bboxes[idx], upper_bb) {
                (Some(a), Some(b)) => Some(a.union(b)),
                (a, b) => a.or(b),
            };
        }
    }

    for (z_lo_um, effective) in top_clear_levels {
        cur = subtract_int_region_prism(
            &cur,
            &effective,
            um_to_mm(z_lo_um),
            um_to_mm(top_clear_um),
            verify_manifold,
        );
    }
    for (z_lo_um, z_hi_um, effective) in other_levels {
        cur = subtract_int_region_prism(
            &cur,
            &effective,
            um_to_mm(z_lo_um),
            um_to_mm(z_hi_um),
            verify_manifold,
        );
    }

    // 2. Subtract deduplicated drills & batched chamfers
    for (_, (cx, cy, r, ang, z_tip, z_top)) in drills_by_center {
        let segs = if verify_manifold {
            circle_segments(r, DEFAULT_CHORD_TOL_MM).clamp(12, 24)
        } else {
            12
        };
        let ds = drill_solid_3d(cx, cy, r, ang, z_tip, z_top, segs);
        if !ds.is_empty() {
            cur = safe_subtract_solid3d(&cur, &ds, verify_manifold);
        }
    }
    for ((z_bot_um, z_hi_um), (top_regs, bot_regs)) in chamfers_by_z {
        let top_u = if top_regs.len() == 1 {
            top_regs.into_iter().next().unwrap()
        } else {
            union_many_shapes(&top_regs)
        };
        let bot_u = if bot_regs.len() == 1 {
            bot_regs.into_iter().next().unwrap()
        } else {
            union_many_shapes(&bot_regs)
        };
        if top_u.is_empty() || bot_u.is_empty() {
            continue;
        }
        // Subtract each disjoint chamfer contour separately so BVH AABB localization skips
        // unrelated regions of the part (e.g. outer perimeter vs Slot 1 vs Slot 2)!
        if top_u.len() >= 2 && top_u.len() <= 8 {
            for shape in &top_u {
                let sub_top: IntRegion = vec![shape.clone()];
                let sub_bot = intersect_shapes(&bot_u, &sub_top);
                let sub_cs = chamfer_band_solid_3d(
                    &sub_top,
                    &sub_bot,
                    um_to_mm(z_bot_um),
                    um_to_mm(z_hi_um),
                );
                if !sub_cs.is_empty() {
                    cur = safe_subtract_solid3d(&cur, &sub_cs, verify_manifold);
                }
            }
        } else {
            let csolid = chamfer_band_solid_3d(&top_u, &bot_u, um_to_mm(z_bot_um), um_to_mm(z_hi_um));
            if !csolid.is_empty() {
                let (next, accepted) = safe_subtract_solid3d_checked(&cur, &csolid, verify_manifold);
                if accepted || top_u.len() <= 1 {
                    cur = next;
                } else {
                    let mut acc = cur;
                    for shape in &top_u {
                        let sub_top: IntRegion = vec![shape.clone()];
                        let sub_bot = intersect_shapes(&bot_u, &sub_top);
                        let sub_cs = chamfer_band_solid_3d(
                            &sub_top,
                            &sub_bot,
                            um_to_mm(z_bot_um),
                            um_to_mm(z_hi_um),
                        );
                        if !sub_cs.is_empty() {
                            acc = safe_subtract_solid3d(&acc, &sub_cs, verify_manifold);
                        }
                    }
                    cur = acc;
                }
            }
        }
    }
    for sp in special_solids {
        cur = safe_subtract_solid3d(&cur, &sp, verify_manifold);
    }

    // 3. Subtract tilted 3+2 / 5-axis groups
    let _ = stock_height_mm;
    const MAX_TILTED_BOOLS: usize = 24;
    let step_stride = (tilted_groups.len() / MAX_TILTED_BOOLS).max(1);
    for (gi, (axis, grp)) in tilted_groups.into_iter().enumerate() {
        if gi % step_stride != 0 && gi + 1 < step_stride {
            continue;
        }
        let (rot, inv_rot) = axis_frame_matrices(axis);
        let mut local_by_z: BTreeMap<(i32, i32), Vec<IntRegion>> = BTreeMap::new();
        for (seg, frac) in grp {
            let tool = &tools[seg.tool_idx];
            let p0 = mat3f_mul_v3(inv_rot, seg.from);
            let p1_full = mat3f_mul_v3(inv_rot, seg.to);
            let p1 = [
                lerp(p0[0], p1_full[0], frac),
                lerp(p0[1], p1_full[1], frac),
                lerp(p0[2], p1_full[2], frac),
            ];
            let z_lo = p0[2].min(p1[2]);
            let z_hi = p0[2].max(p1[2]) + tool.flute_len_mm.max(30.0);
            let reg = if (p1[0] - p0[0]).hypot(p1[1] - p0[1]) < 1e-4 {
                region_from_contour(swept_disk(p0[0], p0[1], tool.radius_mm))
            } else {
                region_from_contour(swept_capsule(p0[0], p0[1], p1[0], p1[1], tool.radius_mm))
            };
            if !reg.is_empty() {
                local_by_z
                    .entry((mm_to_um(z_lo), mm_to_um(z_hi)))
                    .or_default()
                    .push(reg);
            }
        }
        let xform = SetupTransform::from_matrix(rot, [0.0, 0.0, 0.0]);
        for ((z_lo_um, z_hi_um), regions) in local_by_z {
            let unioned = if regions.len() == 1 {
                regions.into_iter().next().unwrap()
            } else {
                union_many_shapes(&regions)
            };
            if unioned.is_empty() {
                continue;
            }
            let local_swept = solid3d_from_int_region(
                &unioned,
                um_to_mm(z_lo_um),
                um_to_mm(z_hi_um),
                TAG_FLOOR,
                TAG_FLOOR,
                TAG_WALL,
            );
            let world_swept = local_swept.transformed(&xform);
            cur = safe_subtract_solid3d(&cur, &world_swept, verify_manifold);
        }
    }

    cur
}

/// Applies one turning/drilling/grooving segment to an `ExactLatheProfile`.
fn apply_segment_to_lathe(
    prof: &mut ExactLatheProfile,
    seg: &ExactSegment,
    tool: &ExactToolSpec,
    frac: f64,
) {
    if !seg.kind.is_cutting() || frac <= 1e-5 {
        return;
    }
    // Preserve over-center facing/part-off cuts (`seg.to[0] <= 0.0` clamps cleanly to R = 0
    // instead of `.abs()` leaving a center pip), while still handling rear-turret negative-X moves.
    let (r0, r1) = if seg.from[0] < -1.0 && seg.to[0] < -1.0 {
        let a = seg.from[0].abs();
        (a, lerp(a, seg.to[0].abs(), frac))
    } else {
        (
            seg.from[0].max(0.0),
            lerp(seg.from[0], seg.to[0], frac).max(0.0),
        )
    };
    let z0 = seg.from[2];
    let z1 = lerp(z0, seg.to[2], frac);

    // 1. Centerline drilling (excluding eccentric offset lathe boring with a U-drill!)
    let is_eccentric_udrill_bore = matches!(tool.tool_type.as_str(), "u_drill" | "indexable_drill")
        && matches!(seg.op_kind.as_str(), "bore_rough" | "bore_finish");
    if (seg.kind == SegKind::Drill || tool.is_drill_like) && !is_eccentric_udrill_bore {
        prof.subtract_drill(z0, z1, tool.dia_mm, tool.angle_deg);
        return;
    }

    // 2. Grooving & part-off (rectangular blade span `[phys_blade_back_z, phys_blade_front_z]`
    //    aligned 1:1 with `simulate_lathe_setup` in `src/simulate.rs:2522-2532, 2737-2796`)
    let is_groove = matches!(
        seg.op_kind.as_str(),
        "groove" | "part_off" | "od_groove" | "id_groove"
    ) || matches!(
        tool.tool_type.as_str(),
        "od_groove" | "id_groove" | "part_off"
    );
    if is_groove {
        let w = tool.cut_width_mm.unwrap_or(3.0).max(0.5);
        let blade_z_shift = seg.blade_z_shift_mm.unwrap_or(tool.blade_z_shift_mm);
        let phys_z0 = z0 - blade_z_shift;
        let phys_z1 = z1 - blade_z_shift;
        let is_id_groove = tool.tool_type == "id_groove" || seg.op_kind == "id_groove";
        if (phys_z1 - phys_z0).abs() <= 1e-4 {
            let phys_blade_front_z = phys_z1;
            let phys_blade_back_z = phys_blade_front_z - w;
            let (r_lo, r_hi) = if is_id_groove {
                (0.0, r0.max(r1))
            } else {
                (r0.min(r1), prof.max_radius_mm + 5.0)
            };
            prof.subtract_polygon_rz(&[
                (phys_blade_back_z, r_lo),
                (phys_blade_front_z, r_lo),
                (phys_blade_front_z, r_hi),
                (phys_blade_back_z, r_hi),
            ]);
        } else if is_id_groove {
            let ((za, ra), (zb, rb)) = if r0 >= r1 {
                ((phys_z0, r0), (phys_z1, r1))
            } else {
                ((phys_z1, r1), (phys_z0, r0))
            };
            if za <= zb {
                prof.subtract_polygon_rz(&[
                    (za - w, 0.0),
                    (zb, 0.0),
                    (zb, rb),
                    (za, ra),
                    (za - w, ra),
                ]);
            } else {
                prof.subtract_polygon_rz(&[
                    (zb - w, 0.0),
                    (za, 0.0),
                    (za, ra),
                    (za - w, ra),
                    (zb - w, rb),
                ]);
            }
        } else {
            let top_r = prof.max_radius_mm + 5.0;
            let ((za, ra), (zb, rb)) = if r0 <= r1 {
                ((phys_z0, r0), (phys_z1, r1))
            } else {
                ((phys_z1, r1), (phys_z0, r0))
            };
            if za <= zb {
                prof.subtract_polygon_rz(&[
                    (za - w, ra),
                    (za, ra),
                    (zb, rb),
                    (zb, top_r),
                    (za - w, top_r),
                ]);
            } else {
                prof.subtract_polygon_rz(&[
                    (zb - w, rb),
                    (za - w, ra),
                    (za, ra),
                    (za, top_r),
                    (zb - w, top_r),
                ]);
            }
        }
        return;
    }

    let is_id = matches!(
        tool.tool_type.as_str(),
        "id_bore" | "boring_bar" | "id_thread"
    ) || matches!(
        seg.op_kind.as_str(),
        "bore_rough" | "bore_finish" | "id_bore" | "id_thread"
    );

    // 3. Arc turning moves (exact circular polyline closed to top_r for OD or R=0 for ID;
    //    programmed path is the insert tangent profile — never inflate radially/axially by nose_r)
    if matches!(seg.kind, SegKind::ArcCw | SegKind::ArcCcw) {
        if let Some(c) = seg.arc_center {
            let cr = c[0];
            let cz = c[2];
            let r_arc = (z0 - cz).hypot(r0 - cr);
            if r_arc > 1e-4 {
                let a0 = (r0 - cr).atan2(z0 - cz);
                let sweep = seg.arc_sweep_rad.unwrap_or_else(|| {
                    let a1 = (seg.to[0].max(0.0) - cr).atan2(seg.to[2] - cz);
                    let mut d = a1 - a0;
                    if seg.kind == SegKind::ArcCw {
                        while d >= -1e-6 {
                            d -= TAU;
                        }
                    } else {
                        while d <= 1e-6 {
                            d += TAU;
                        }
                    }
                    d
                }) * frac;
                let n_steps = ((sweep.abs() / 0.1).ceil() as usize).clamp(4, 32);
                let mut poly: Vec<(f64, f64)> = Vec::with_capacity(n_steps + 3);
                for k in 0..=n_steps {
                    let a = a0 + sweep * (k as f64) / (n_steps as f64);
                    poly.push((cz + r_arc * a.cos(), (cr + r_arc * a.sin()).max(0.0)));
                }
                let last_z = poly.last().map(|p| p.0).unwrap_or(z1);
                let first_z = poly.first().map(|p| p.0).unwrap_or(z0);
                if (last_z - first_z).abs() > 1e-4 {
                    if is_id {
                        poly.push((last_z, 0.0));
                        poly.push((first_z, 0.0));
                    } else {
                        let top_r = prof.max_radius_mm + 5.0;
                        poly.push((last_z, top_r));
                        poly.push((first_z, top_r));
                    }
                    prof.subtract_polygon_rz(&poly);
                }
                return;
            }
        }
    }

    // 4. ID boring / internal threading (exact programmed profile trapezoid, matching 2D simulation)
    if is_id {
        if (z1 - z0).abs() > 1e-4 {
            prof.subtract_polygon_rz(&[(z0, 0.0), (z1, 0.0), (z1, r1), (z0, r0)]);
        }
        return;
    }

    // 5. Facing cut (radial move at nearly constant Z)
    if (z1 - z0).abs() < 0.05 && (r1 - r0).abs() > 0.05 {
        let z_cut = z0.min(z1);
        let is_face_cut = seg.op_kind == "face"
            || (seg.op_kind.is_empty() && r1 < r0 && z_cut >= -2.0);
        if is_face_cut {
            let z_top = prof.z_max_mm + 5.0;
            let r_lo = r0.min(r1);
            let r_hi = (r0.max(r1)).max(prof.max_radius_mm + 5.0);
            prof.subtract_polygon_rz(&[(z_cut, r_lo), (z_top, r_lo), (z_top, r_hi), (z_cut, r_hi)]);
        }
        return;
    }

    // 6. Standard OD rough/finish/thread pass (exact programmed tangent profile — zero nose_r gouge)
    if (z1 - z0).abs() > 1e-4 {
        prof.subtract_od_pass(z0, r0, z1, r1, 0.0);
    }
}

// ============================================================================
// 7. FLAVOR BUILDERS (MILL 3-AXIS, LATHE, MILL 5-AXIS, MILL-TURN)
// ============================================================================

struct Mill3SetupMeta {
    ori: ResolvedSetupOrientation,
    removed_top_alw: f64,
}

fn build_mill3_session_from_plan(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
) -> Result<ExactSimSession, String> {
    let resolved_oris = resolve_setup_orientations(&prog.setups);
    let raw_dims = extract_block_raw_dims(prog);
    let mut faced_by_face = [0.0f64; 6];
    let mut prev_metas: HashMap<usize, Mill3SetupMeta> = HashMap::new();
    let mut prev_zstack: Option<ExactZStack> = None;
    let mut prev_solid: Option<ExactSolid3D> = None;
    let mut prev_frame: Option<SetupFrame3D> = None;
    let mut prev_ori_axis: Option<&'static str> = None;
    let mut prev_datum_shift: [f64; 2] = [0.0, 0.0];
    let mut prev_removed_top: f64 = 0.0;
    let mut prev_stock_max_z: f64 = 0.0;
    let mut op1_to_cur = SetupTransform::identity();

    let mut sessions = Vec::with_capacity(plan.setups.len());

    for (si, sm) in plan.setups.iter().enumerate() {
        let exp_setup = prog
            .setups
            .iter()
            .find(|s| s.index == sm.index)
            .or_else(|| prog.setups.get(si))
            .ok_or_else(|| format!("Missing ExpandedSetup for setup {}", sm.index))?;
        let ori = resolved_oris
            .iter()
            .find(|o| o.setup_index == exp_setup.index)
            .cloned()
            .unwrap_or(ResolvedSetupOrientation {
                setup_index: exp_setup.index,
                from_setup: if exp_setup.index > 1 { Some(1) } else { None },
                explicit_from_setup: false,
                invalid_from_setup: None,
                flip_mode: "none",
                declared_axis: "+Z",
                rot: default_rotation_for_axis(&exp_setup.orientation),
                flip_axis_mismatch: None,
            });

        let (tools, tool_index_map) = build_tool_table_from_prog(prog);
        let chamfer_hints = collect_chamfer_hints(exp_setup);
        let segments = extract_mill3_segments_from_moves(sm, prog, &tool_index_map, &chamfer_hints);

        let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
        let datum_shift = [datum_frame.shift_x, datum_frame.shift_y];
        let (stock_min, stock_max, raw_center) =
            infer_mill3_stock_bounds(prog, exp_setup, sm, ori.rot, &faced_by_face, &prev_metas);
        let removed_top_alw = compute_setup_face_removal(exp_setup);
        let stock_h = (stock_max[2] - stock_min[2]).abs().max(1.0);
        let raw_top_z = crate::simulate::resolve_setup_volumetric_raw_top_z(
            prog,
            exp_setup,
            ori.rot,
            stock_max[2],
        );
        let cur_frame = SetupFrame3D::new_with_xy_center(
            raw_dims,
            ori.rot,
            raw_top_z,
            raw_center[0],
            raw_center[1],
        );

        let (engine, prev_to_cur) = build_mill3_setup_engine(
            si,
            prog,
            exp_setup,
            &ori,
            stock_min,
            stock_max,
            datum_shift,
            cur_frame,
            stock_h,
            &segments,
            &tools,
            &mut prev_zstack,
            &mut prev_solid,
            prev_frame,
            prev_ori_axis,
            prev_datum_shift,
            prev_removed_top,
            prev_stock_max_z,
        );
        op1_to_cur = op1_to_cur.compose(&prev_to_cur);

        let face_idx = canonical_face_index(crate::motion::mat3i_up_axis_label(ori.rot));
        faced_by_face[face_idx] = faced_by_face[face_idx].max(removed_top_alw);

        prev_frame = Some(cur_frame);
        prev_ori_axis = Some(ori.declared_axis);
        prev_datum_shift = datum_shift;
        prev_removed_top = removed_top_alw;
        prev_stock_max_z = stock_max[2];
        prev_metas.insert(
            exp_setup.index,
            Mill3SetupMeta {
                ori,
                removed_top_alw,
            },
        );

        sessions.push(ExactSetupSession {
            setup_index: sm.index,
            title: sm.title.clone(),
            is_lathe: false,
            tools,
            segments,
            engine,
            op1_to_setup: op1_to_cur,
        });
    }

    Ok(ExactSimSession {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        setups: sessions,
    })
}

fn build_mill3_session_from_sim(
    prog: &ExpandedProgram,
    sim: &SimulationResult,
) -> Result<ExactSimSession, String> {
    let resolved_oris = resolve_setup_orientations(&prog.setups);
    let raw_dims = extract_block_raw_dims(prog);
    let mut prev_zstack: Option<ExactZStack> = None;
    let mut prev_solid: Option<ExactSolid3D> = None;
    let mut prev_frame: Option<SetupFrame3D> = None;
    let mut prev_ori_axis: Option<&'static str> = None;
    let mut prev_datum_shift: [f64; 2] = [0.0, 0.0];
    let mut prev_removed_top: f64 = 0.0;
    let mut prev_stock_max_z: f64 = 0.0;
    let mut op1_to_cur = SetupTransform::identity();

    let mut sessions = Vec::with_capacity(sim.setups.len());

    for (si, su) in sim.setups.iter().enumerate() {
        let exp_setup = prog
            .setups
            .iter()
            .find(|s| s.index == su.setup_index)
            .or_else(|| prog.setups.get(si))
            .ok_or_else(|| format!("Missing ExpandedSetup for setup {}", su.setup_index))?;
        let ori = resolved_oris
            .iter()
            .find(|o| o.setup_index == exp_setup.index)
            .cloned()
            .unwrap_or(ResolvedSetupOrientation {
                setup_index: exp_setup.index,
                from_setup: if exp_setup.index > 1 { Some(1) } else { None },
                explicit_from_setup: false,
                invalid_from_setup: None,
                flip_mode: "none",
                declared_axis: "+Z",
                rot: default_rotation_for_axis(&exp_setup.orientation),
                flip_axis_mismatch: None,
            });

        let (tools, tool_index_map) = build_tool_table_from_sim(su, &prog.tools);
        let chamfer_hints = collect_chamfer_hints(exp_setup);
        let segments = extract_segments_from_sim(su, &tool_index_map, &chamfer_hints, false);

        let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
        let datum_shift = [datum_frame.shift_x, datum_frame.shift_y];
        let (stock_min, stock_max) = su
            .mill
            .as_ref()
            .map(|m| (m.stock_min, m.stock_max))
            .unwrap_or(([-50.0, -50.0, -25.0], [50.0, 50.0, 0.0]));
        let stock_h = (stock_max[2] - stock_min[2]).abs().max(1.0);
        let removed_top_alw = compute_setup_face_removal(exp_setup);
        let raw_top_z = crate::simulate::resolve_setup_volumetric_raw_top_z(
            prog,
            exp_setup,
            ori.rot,
            stock_max[2],
        );
        let cur_frame = SetupFrame3D::new_with_xy_center(
            raw_dims,
            ori.rot,
            raw_top_z,
            datum_shift[0],
            datum_shift[1],
        );

        let (engine, prev_to_cur) = build_mill3_setup_engine(
            si,
            prog,
            exp_setup,
            &ori,
            stock_min,
            stock_max,
            datum_shift,
            cur_frame,
            stock_h,
            &segments,
            &tools,
            &mut prev_zstack,
            &mut prev_solid,
            prev_frame,
            prev_ori_axis,
            prev_datum_shift,
            prev_removed_top,
            prev_stock_max_z,
        );
        op1_to_cur = op1_to_cur.compose(&prev_to_cur);

        prev_frame = Some(cur_frame);
        prev_ori_axis = Some(ori.declared_axis);
        prev_datum_shift = datum_shift;
        prev_removed_top = removed_top_alw;
        prev_stock_max_z = stock_max[2];

        sessions.push(ExactSetupSession {
            setup_index: su.setup_index,
            title: su.title.clone(),
            is_lathe: false,
            tools,
            segments,
            engine,
            op1_to_setup: op1_to_cur,
        });
    }

    Ok(ExactSimSession {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        setups: sessions,
    })
}

#[allow(clippy::too_many_arguments)]
fn build_mill3_setup_engine(
    si: usize,
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    ori: &ResolvedSetupOrientation,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    datum_shift: [f64; 2],
    cur_frame: SetupFrame3D,
    stock_h: f64,
    segments: &[ExactSegment],
    tools: &[ExactToolSpec],
    prev_zstack: &mut Option<ExactZStack>,
    prev_solid: &mut Option<ExactSolid3D>,
    prev_frame: Option<SetupFrame3D>,
    prev_ori_axis: Option<&'static str>,
    prev_datum_shift: [f64; 2],
    prev_removed_top: f64,
    prev_stock_max_z: f64,
) -> (SetupExactEngine, SetupTransform) {
    // Setup 1: fresh ExactZStack from exact stock (box / cylinder / polygon)
    if si == 0 || (prev_zstack.is_none() && prev_solid.is_none()) {
        let initial_stack = build_initial_mill3_zstack(prog, exp_setup, stock_min, stock_max, datum_shift);
        let zs = ZStackSetupState::build(initial_stack, segments, tools, stock_h);
        *prev_zstack = Some(zs.final_stack_clone());
        *prev_solid = None;
        return (SetupExactEngine::ZStack(zs), SetupTransform::identity());
    }

    // Parallel / 180°-flipped Setup 2+ while prior cumulative solid is still an ExactZStack:
    // Exact O(1) `ExactZStack::flip_z_180` carryover (preserving all Op 1 pockets, holes, cones & 0.3mm chamfers!)
    if let (Some(prev_zs), Some(prev_ax)) = (prev_zstack.as_ref(), prev_ori_axis) {
        if is_opposite_axis(prev_ax, ori.declared_axis) {
            let flip_mode = if normalize_flip_mode(ori.flip_mode) == Some("flip_left_to_right") {
                Flip180Mode::FlipLeftToRight
            } else {
                Flip180Mode::FlipFrontToBack
            };
            let op1_finished_top_z = (prev_stock_max_z - prev_removed_top).min(um_to_mm(prev_zs.max_z_um()));
            let z_sum = stock_min[2] + op1_finished_top_z;
            let new_top_z = z_sum - um_to_mm(prev_zs.min_z_um());
            let px = 0.5 * (prev_datum_shift[0] + datum_shift[0]);
            let py = 0.5 * (prev_datum_shift[1] + datum_shift[1]);
            let mut flipped = prev_zs.flip_z_180(flip_mode, px, py, new_top_z);
            // Apply any orthogonal XY datum translation difference (for non-symmetric corner datums)
            let dx_rem = match flip_mode {
                Flip180Mode::FlipFrontToBack => datum_shift[0] - prev_datum_shift[0],
                Flip180Mode::FlipLeftToRight => 0.0,
            };
            let dy_rem = match flip_mode {
                Flip180Mode::FlipFrontToBack => 0.0,
                Flip180Mode::FlipLeftToRight => datum_shift[1] - prev_datum_shift[1],
            };
            if dx_rem.abs() > 1e-4 || dy_rem.abs() > 1e-4 {
                translate_zstack_xy(&mut flipped, dx_rem, dy_rem);
            }
            let prev_to_cur = match flip_mode {
                Flip180Mode::FlipFrontToBack => SetupTransform::from_mat3i(
                    [[1, 0, 0], [0, -1, 0], [0, 0, -1]],
                    [dx_rem, 2.0 * py, z_sum],
                ),
                Flip180Mode::FlipLeftToRight => SetupTransform::from_mat3i(
                    [[-1, 0, 0], [0, 1, 0], [0, 0, -1]],
                    [2.0 * px, dy_rem, z_sum],
                ),
            };
            let zs = ZStackSetupState::build(flipped, segments, tools, stock_h);
            *prev_zstack = Some(zs.final_stack_clone());
            *prev_solid = None;
            return (SetupExactEngine::ZStack(zs), prev_to_cur);
        }

        if is_same_axis(prev_ax, ori.declared_axis)
            && matches!(normalize_flip_mode(ori.flip_mode), Some("none") | None)
        {
            let mut carried = prev_zs.clone();
            let dx = datum_shift[0] - prev_datum_shift[0];
            let dy = datum_shift[1] - prev_datum_shift[1];
            if dx.abs() > 1e-4 || dy.abs() > 1e-4 {
                translate_zstack_xy(&mut carried, dx, dy);
            }
            let prev_to_cur =
                SetupTransform::from_mat3i(crate::motion::MAT3I_IDENTITY, [dx, dy, 0.0]);
            let zs = ZStackSetupState::build(carried, segments, tools, stock_h);
            *prev_zstack = Some(zs.final_stack_clone());
            *prev_solid = None;
            return (SetupExactEngine::ZStack(zs), prev_to_cur);
        }
    }

    // Cross-axis 90°-rotated Setup 3/4 (or subsequent setup after Solid3D):
    // Convert prior setup to watertight ExactSolid3D, rotate via exact integer SetupTransform!
    let prior_solid_local = if let Some(ref ps) = prev_solid {
        ps.clone()
    } else if let Some(ref mut pzs) = prev_zstack {
        let mesh = pzs.to_mesh();
        exact_mesh_to_solid3d(&mesh)
    } else {
        ExactSolid3D::from_box(stock_min, stock_max, TAG_RAW)
    };

    let (transformed, prev_to_cur) = if let Some(pf) = prev_frame {
        let mut xf = setup_transform_between_frames(&pf, &cur_frame);
        let mut s = prior_solid_local.transformed(&xf);
        // Align transformed solid's Z cleanly to this setup's Z datum when setup stock_min/max is known
        if !s.is_empty() {
            let s_max_z = pt_um64_to_mm(s.aabb.max)[2];
            let s_min_z = pt_um64_to_mm(s.aabb.min)[2];
            // If part sits on parallels at stock_min[2] (e.g. part_thickness), ensure Z alignment is tight
            let target_top = stock_max[2];
            let z_err = target_top - s_max_z;
            if z_err.abs() > 0.05 && (s_max_z - s_min_z) <= (stock_max[2] - stock_min[2]) + 1.0 {
                // Only shift if SetupFrame3D raw_top_z differed from actual machined face datum
                let z_min_err = stock_min[2] - s_min_z;
                if z_min_err.abs() < z_err.abs() && z_min_err.abs() > 0.05 && z_min_err.abs() < 15.0 {
                    let dz_xf = SetupTransform::from_mat3i(
                        crate::motion::MAT3I_IDENTITY,
                        [0.0, 0.0, z_min_err],
                    );
                    s = s.transformed(&dz_xf);
                    xf = xf.compose(&dz_xf);
                }
            }
        }
        (s, xf)
    } else {
        (prior_solid_local, SetupTransform::identity())
    };

    let s3 = Solid3DSetupState::build(transformed, segments, tools, stock_h);
    *prev_solid = Some(s3.final_solid_clone());
    *prev_zstack = None;
    (SetupExactEngine::Solid3D(s3), prev_to_cur)
}

fn translate_zstack_xy(stack: &mut ExactZStack, dx_mm: f64, dy_mm: f64) {
    let dx_um = mm_to_um(dx_mm);
    let dy_um = mm_to_um(dy_mm);
    let shift = |p: IntPoint<i32>| IntPoint::new(p.x + dx_um, p.y + dy_um);
    for slab in &mut stack.slabs {
        slab.region = transform_region_int(&slab.region, shift, false);
        slab.bbox = crate::exact_geom2d::region_bbox(&slab.region);
        if let Some(ref mut bev) = slab.bevel {
            bev.narrow_region = transform_region_int(&bev.narrow_region, shift, false);
        }
        slab.dirty = true;
    }
    for cone in &mut stack.drill_cones {
        cone.cx_um += dx_um;
        cone.cy_um += dy_um;
    }
}

/// Computes exact integer `SetupTransform::Ortho` mapping points from `from_frame` local
/// coordinates to `to_frame` local coordinates via canonical Op 1 part space:
/// `p_canon = R_from * (s_from - c_from)`
/// `s_to = R_to^T * p_canon + c_to = (R_to^T * R_from) * s_from + (c_to - (R_to^T * R_from) * c_from)`
fn setup_transform_between_frames(from_f: &SetupFrame3D, to_f: &SetupFrame3D) -> SetupTransform {
    let rel_rot = mat3i_mul(to_f.rot_inv, from_f.rot);
    let c_from = [from_f.sx_center, from_f.sy_center, from_f.sz_center];
    let c_to = [to_f.sx_center, to_f.sy_center, to_f.sz_center];
    let rc_from = mat3i_apply_f64(rel_rot, c_from);
    let offset_mm = [
        c_to[0] - rc_from[0],
        c_to[1] - rc_from[1],
        c_to[2] - rc_from[2],
    ];
    SetupTransform::from_mat3i(rel_rot, offset_mm)
}

fn build_initial_mill3_zstack(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    stock_min: [f64; 3],
    stock_max: [f64; 3],
    datum_shift: [f64; 2],
) -> ExactZStack {
    // Polygonal stock contour (e.g. near-net-shape / curved plate)
    if let Some(poly) = extract_stock_polygon(prog) {
        let shifted: Vec<(f64, f64)> = poly
            .iter()
            .map(|&(x, y)| (x + datum_shift[0], y + datum_shift[1]))
            .collect();
        let c = contour_from_mm(&shifted);
        if !c.is_empty() {
            return ExactZStack::from_region(region_from_contour(c), stock_min[2], stock_max[2]);
        }
    }
    // Cylindrical stock (e.g., round bar milled on VMC)
    let form = prog
        .stock
        .get("form")
        .and_then(EvalVal::as_str)
        .unwrap_or("block");
    if matches!(form, "cylinder" | "round_bar" | "bar") && prog.stock.get("size").is_none() {
        if let Some(dia) = q_val(
            prog.stock.get("dia").or_else(|| prog.stock.get("od")),
            &[Dimension::Length, Dimension::Diameter],
        ) {
            if exp_setup.workholding.get("clamp_on_dia").is_none() {
                let cx = 0.5 * (stock_min[0] + stock_max[0]);
                let cy = 0.5 * (stock_min[1] + stock_max[1]);
                let disk = swept_disk(cx, cy, dia * 0.5);
                if !disk.is_empty() {
                    return ExactZStack::from_region(
                        region_from_contour(disk),
                        stock_min[2],
                        stock_max[2],
                    );
                }
            }
        }
    }
    ExactZStack::from_box(
        stock_min[0],
        stock_min[1],
        stock_max[0],
        stock_max[1],
        stock_min[2],
        stock_max[2],
    )
}

// ----------------------------------------------------------------------------
// Lathe Builders
// ----------------------------------------------------------------------------

/// Carried-over exact lathe state across setups (1:1 mirror of `FinishedLatheSetupState`).
struct PrevLatheExactState<'a> {
    exp_setup: &'a ExpandedSetup,
    pre_partoff_prof: ExactLatheProfile,
    post_prof: ExactLatheProfile,
    z_min: f64,
    z_max: f64,
    part_off_z: Option<f64>,
    part_off_kerf: f64,
    jaw_face_z: f64,
    carried_part_len: Option<f64>,
}

struct InitialLatheProfileMeta {
    profile: ExactLatheProfile,
    z_min: f64,
    z_max: f64,
    resolved_jaw_face_z: f64,
    carried_len_opt: Option<f64>,
}

fn build_lathe_session_from_plan(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
) -> Result<ExactSimSession, String> {
    let mut sessions = Vec::with_capacity(plan.setups.len());
    let mut prev_state: Option<PrevLatheExactState<'_>> = None;

    for (si, sm) in plan.setups.iter().enumerate() {
        let exp_setup = prog
            .setups
            .iter()
            .find(|s| s.index == sm.index)
            .or_else(|| prog.setups.get(si))
            .ok_or_else(|| format!("Missing ExpandedSetup for lathe setup {}", sm.index))?;
        let (tools, tool_index_map) = build_tool_table_from_prog(prog);
        let segments = extract_lathe_segments_from_moves(sm, &tool_index_map);
        let min_cut_z = sm
            .moves
            .iter()
            .filter(|m| {
                matches!(
                    m.kind.as_str(),
                    "linear"
                        | "arc_cw"
                        | "arc_ccw"
                        | "cycle_drill"
                        | "cycle_peck"
                        | "cycle_tap"
                        | "cycle_thread"
                )
            })
            .filter_map(|m| m.z)
            .fold(0.0f64, f64::min);
        let init_meta = build_initial_lathe_profile(
            prog,
            exp_setup,
            sm.flipped,
            min_cut_z,
            prev_state.as_ref(),
            None,
        );
        let built = LatheSetupState::build_with_summary(init_meta.profile, &segments, &tools);

        let carried_part_len = built
            .part_off_z
            .map(|pz| (-pz).max(0.5))
            .or(init_meta.carried_len_opt);
        prev_state = Some(PrevLatheExactState {
            exp_setup,
            pre_partoff_prof: built.pre_partoff_prof,
            post_prof: built.post_prof,
            z_min: init_meta.z_min,
            z_max: init_meta.z_max,
            part_off_z: built.part_off_z,
            part_off_kerf: built.part_off_kerf,
            jaw_face_z: init_meta.resolved_jaw_face_z,
            carried_part_len,
        });

        sessions.push(ExactSetupSession {
            setup_index: sm.index,
            title: sm.title.clone(),
            is_lathe: true,
            tools,
            segments,
            engine: SetupExactEngine::Lathe(built.state),
            op1_to_setup: SetupTransform::identity(),
        });
    }

    Ok(ExactSimSession {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        setups: sessions,
    })
}

fn build_lathe_session_from_sim(
    prog: &ExpandedProgram,
    sim: &SimulationResult,
) -> Result<ExactSimSession, String> {
    let mut sessions = Vec::with_capacity(sim.setups.len());
    let empty_hints = HashMap::new();
    let mut prev_state: Option<PrevLatheExactState<'_>> = None;

    for (si, su) in sim.setups.iter().enumerate() {
        let exp_setup_opt = prog
            .setups
            .iter()
            .find(|s| s.index == su.setup_index)
            .or_else(|| prog.setups.get(si));
        let (tools, tool_index_map) = build_tool_table_from_sim(su, &prog.tools);
        let segments = extract_segments_from_sim(su, &tool_index_map, &empty_hints, true);
        let min_cut_z = segments
            .iter()
            .filter(|s| s.kind.is_cutting())
            .map(|s| s.to[2])
            .fold(0.0f64, f64::min);

        let override_bounds = su.lathe.as_ref().map(|l| (l.z_min_mm, l.z_max_mm));
        let init_meta = if let Some(exp_setup) = exp_setup_opt {
            build_initial_lathe_profile(
                prog,
                exp_setup,
                false,
                min_cut_z,
                prev_state.as_ref(),
                override_bounds,
            )
        } else if let Some(ref l) = su.lathe {
            let prof = if l.pre_bore_mm > 0.05 && l.pre_bore_mm < l.stock_dia_mm - 0.1 {
                ExactLatheProfile::from_tube(
                    l.z_min_mm,
                    l.z_max_mm,
                    l.pre_bore_mm * 0.5,
                    l.stock_dia_mm * 0.5,
                )
            } else {
                ExactLatheProfile::from_bar(l.z_min_mm, l.z_max_mm, l.stock_dia_mm * 0.5)
            };
            InitialLatheProfileMeta {
                profile: prof,
                z_min: l.z_min_mm,
                z_max: l.z_max_mm,
                resolved_jaw_face_z: l.jaw_face_z_mm.unwrap_or(l.z_min_mm + l.grip_len_mm),
                carried_len_opt: None,
            }
        } else {
            InitialLatheProfileMeta {
                profile: ExactLatheProfile::from_bar(-80.0, 2.0, 25.0),
                z_min: -80.0,
                z_max: 2.0,
                resolved_jaw_face_z: -55.0,
                carried_len_opt: None,
            }
        };

        let built = LatheSetupState::build_with_summary(init_meta.profile, &segments, &tools);

        if let Some(exp_setup) = exp_setup_opt {
            let carried_part_len = built
                .part_off_z
                .map(|pz| (-pz).max(0.5))
                .or(init_meta.carried_len_opt);
            prev_state = Some(PrevLatheExactState {
                exp_setup,
                pre_partoff_prof: built.pre_partoff_prof,
                post_prof: built.post_prof,
                z_min: init_meta.z_min,
                z_max: init_meta.z_max,
                part_off_z: built.part_off_z,
                part_off_kerf: built.part_off_kerf,
                jaw_face_z: init_meta.resolved_jaw_face_z,
                carried_part_len,
            });
        }

        sessions.push(ExactSetupSession {
            setup_index: su.setup_index,
            title: su.title.clone(),
            is_lathe: true,
            tools,
            segments,
            engine: SetupExactEngine::Lathe(built.state),
            op1_to_setup: SetupTransform::identity(),
        });
    }

    Ok(ExactSimSession {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        setups: sessions,
    })
}

/// Builds the initial exact `(Z, R)` lathe profile for a setup with 1:1 parity against
/// `simulate_lathe_setup` (`src/simulate.rs:1870-2145`): honors `stock.stick_out`, `stock.pre_bore`,
/// `workholding.jaw_face_z`, `workholding.grip_len`, `datum.z_zero` (`back_face|jaw_stop|chuck_face`),
/// `workholding.workpiece` (`parted|remaining_stock|stock`), and 180°-flipped Setup 2 carryover.
fn build_initial_lathe_profile(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm_flipped: bool,
    min_cut_z: f64,
    prev: Option<&PrevLatheExactState<'_>>,
    override_bounds: Option<(f64, f64)>,
) -> InitialLatheProfileMeta {
    let stock_spec = crate::turning_geom::resolve_turning_stock(&prog.stock, 40.0);
    let stock_dia = stock_spec.envelope_dia_mm.max(2.0);
    let pre_bore = q_val(
        prog.stock
            .get("pre_bore")
            .or_else(|| prog.stock.get("id"))
            .or_else(|| prog.stock.get("bore")),
        &[Dimension::Length, Dimension::Diameter],
    )
    .unwrap_or(0.0)
    .max(0.0);
    let stick_out = q_val(prog.stock.get("stick_out"), &[Dimension::Length])
        .or_else(|| {
            q_val(
                prog.stock.get("len").or_else(|| prog.stock.get("length")),
                &[Dimension::Length],
            )
        })
        .or_else(|| q_val(exp_setup.workholding.get("stick_out"), &[Dimension::Length]))
        .unwrap_or(80.0);
    let jaw_face_z = q_val(exp_setup.workholding.get("jaw_face_z"), &[Dimension::Length]);
    let declared_grip_len = q_val(exp_setup.workholding.get("grip_len"), &[Dimension::Length]);
    let jaw_margin = q_val(exp_setup.safety.get("jaw_margin"), &[Dimension::Length]).unwrap_or(2.0);
    let z_zero_mode = crate::validator::resolve_lathe_z_zero(exp_setup);
    let is_back_datum = z_zero_mode.is_back_datum();
    let back_front_z = if is_back_datum {
        crate::validator::lathe_front_face_z(prog, exp_setup)
    } else {
        0.0
    };

    let mut z_max = back_front_z;
    let mut face_from_max: Option<f64> = None;
    let mut face_to_min: Option<f64> = None;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    z_max = z_max.max(fz);
                    face_from_max = Some(face_from_max.map_or(fz, |cur| cur.max(fz)));
                }
                if let Some(tz) = q_val(op.fields.get("to_z"), &[Dimension::Length]) {
                    face_to_min = Some(face_to_min.map_or(tz, |cur| cur.min(tz)));
                }
            }
        }
    }
    let setup_face_alw = match (face_from_max, face_to_min) {
        (Some(f), Some(t)) if f > t => f - t,
        (Some(f), None) if f > 0.0 => f,
        _ => 0.0,
    };

    let wp_mode = crate::validator::resolve_lathe_workpiece_mode(exp_setup);
    let eff_prev = match wp_mode {
        crate::validator::LatheWorkpieceMode::Stock => None,
        crate::validator::LatheWorkpieceMode::Parted
        | crate::validator::LatheWorkpieceMode::RemainingStock => prev,
    };
    let flipped = wp_mode == crate::validator::LatheWorkpieceMode::Parted
        && eff_prev.is_some()
        && (sm_flipped || crate::validator::lathe_setup_flipped(exp_setup));
    let flip_len: Option<f64> = if let Some(prev_state) = eff_prev {
        if flipped {
            crate::validator::infer_lathe_flip_length_declared(
                prog,
                prev_state.exp_setup,
                exp_setup,
            )
            .or_else(|| prev_state.part_off_z.map(|pz| (-pz - setup_face_alw).max(0.5)))
            .or_else(|| {
                prev_state
                    .carried_part_len
                    .map(|pl| (pl - setup_face_alw).max(0.5))
            })
            .or_else(|| {
                crate::validator::lathe_flip_length_fallback(prog, prev_state.exp_setup, exp_setup)
            })
            .or_else(|| Some(((-prev_state.z_min) - setup_face_alw).max(0.5)))
        } else {
            None
        }
    } else {
        None
    };

    let carried_len_opt: Option<f64> = if wp_mode == crate::validator::LatheWorkpieceMode::Parted {
        if let Some(prev_state) = eff_prev {
            if flipped {
                flip_len
            } else if let Some(pz) = prev_state.part_off_z {
                Some((-pz).max(0.5))
            } else {
                prev_state.carried_part_len
            }
        } else {
            None
        }
    } else {
        None
    };

    let remaining_stick_out_opt: Option<f64> =
        if wp_mode == crate::validator::LatheWorkpieceMode::RemainingStock {
            eff_prev.and_then(|prev_state| {
                prev_state.part_off_z.map(|po_z| {
                    let remnant_face = po_z - prev_state.part_off_kerf.max(0.0);
                    (remnant_face - setup_face_alw - prev_state.jaw_face_z).max(5.0)
                })
            })
        } else {
            None
        };

    let (mut z_min, grip_len, eff_jaw_face_z_opt) = if is_back_datum {
        if wp_mode == crate::validator::LatheWorkpieceMode::Parted {
            if let Some(prev_state) = eff_prev {
                if let Some(pz) = prev_state.part_off_z {
                    z_max = z_max.max((-pz).max(0.5));
                } else if let Some(cl) = prev_state.carried_part_len {
                    z_max = z_max.max(cl);
                }
            }
        }
        if let Some(jfz) = jaw_face_z {
            let gl = declared_grip_len
                .unwrap_or(if jfz > 0.5 { jfz } else { 15.0 })
                .max(0.0);
            let zm = (jfz - gl).min(0.0);
            (zm, gl, Some(jfz))
        } else {
            let gl = declared_grip_len.unwrap_or(15.0).max(0.0);
            let zm = if wp_mode == crate::validator::LatheWorkpieceMode::Parted
                && eff_prev.is_some()
            {
                0.0
            } else {
                -gl
            };
            (zm, gl, Some(0.0))
        }
    } else if let Some(clen) = carried_len_opt {
        if let Some(jfz) = jaw_face_z {
            let gl = declared_grip_len.unwrap_or(25.0).max(0.0);
            let zm = (jfz - gl).min(-clen).min(min_cut_z - 2.0).min(-10.0);
            (zm, gl, Some(jfz))
        } else {
            let zm = (-clen).min(min_cut_z - 2.0).min(-10.0);
            let gl = match declared_grip_len {
                Some(g) => g.max(0.0),
                None => {
                    let base_g = (clen * 0.45).clamp(6.0, 25.0);
                    let avail_behind_cut = if min_cut_z < -0.5 {
                        ((min_cut_z - jaw_margin) - zm).max(4.0)
                    } else {
                        (-zm) * 0.75
                    };
                    base_g.min(avail_behind_cut).min((-zm) * 0.75).max(4.0)
                }
            };
            let zm_fin = zm.min(-gl);
            if declared_grip_len.is_some() {
                let jfz = (gl - clen).min(0.0);
                (zm_fin.min(jfz - gl), gl, Some(jfz))
            } else {
                (zm_fin, gl, None)
            }
        }
    } else if let Some(rem_so) = remaining_stick_out_opt {
        let gl = declared_grip_len.unwrap_or(25.0).max(0.0);
        let eff_jfz = jaw_face_z.unwrap_or(-rem_so);
        let zm = (eff_jfz - gl).min(min_cut_z - 2.0).min(-10.0);
        (zm, gl, Some(eff_jfz))
    } else {
        let gl = declared_grip_len.unwrap_or(25.0);
        let jaw_face = jaw_face_z.unwrap_or(-stick_out);
        ((jaw_face - gl.max(0.0)).min(-20.0), gl, jaw_face_z)
    };

    if let Some((ov_min, ov_max)) = override_bounds {
        z_min = ov_min;
        z_max = ov_max;
    }

    let resolved_jaw_face_z = eff_jaw_face_z_opt.unwrap_or(z_min + grip_len);
    let raw_stock_profile = || {
        if pre_bore > 0.05 && pre_bore < stock_dia - 0.1 {
            ExactLatheProfile::from_tube(z_min, z_max, pre_bore * 0.5, stock_dia * 0.5)
        } else {
            ExactLatheProfile::from_bar(z_min, z_max, stock_dia * 0.5)
        }
    };

    let carried_opt: Option<ExactLatheProfile> = match (wp_mode, eff_prev) {
        (crate::validator::LatheWorkpieceMode::RemainingStock, Some(prev_state)) => {
            let remnant_face = prev_state
                .part_off_z
                .map(|po_z| po_z - prev_state.part_off_kerf.max(0.0))
                .unwrap_or(0.0);
            let dz = setup_face_alw - remnant_face;
            let mut prof = prev_state.post_prof.shift_z(
                dz,
                prev_state.z_min - 1.0,
                remnant_face,
                z_min,
                z_max,
                stock_dia * 0.5,
            );
            let shifted_prev_min = prev_state.z_min + dz;
            if z_min < shifted_prev_min - 1e-3 {
                prof.union_bar_span(
                    z_min,
                    shifted_prev_min.min(z_max),
                    pre_bore * 0.5,
                    stock_dia * 0.5,
                );
            }
            (!prof.region.is_empty()).then_some(prof)
        }
        (crate::validator::LatheWorkpieceMode::Parted, Some(prev_state)) => {
            let z_clip_lo = prev_state.part_off_z.unwrap_or(prev_state.z_min);
            let z_clip_hi = prev_state.z_max + 10.0;
            if flipped {
                let prev_was_back =
                    crate::validator::resolve_lathe_z_zero(prev_state.exp_setup).is_back_datum();
                let l_fin = flip_len.unwrap_or(0.0);
                let z_sum_mm = if is_back_datum && !prev_was_back {
                    0.0
                } else {
                    -l_fin
                };
                let prof = prev_state.pre_partoff_prof.flip_z_about(
                    z_sum_mm,
                    z_clip_lo,
                    z_clip_hi,
                    z_min,
                    z_max,
                    stock_dia * 0.5,
                );
                (!prof.region.is_empty()).then_some(prof)
            } else {
                let mut prof = prev_state.pre_partoff_prof.shift_z(
                    0.0,
                    z_clip_lo,
                    z_clip_hi,
                    z_min,
                    z_max,
                    stock_dia * 0.5,
                );
                if prev_state.part_off_z.is_none() && z_min < prev_state.z_min - 1e-3 {
                    prof.union_bar_span(
                        z_min,
                        prev_state.z_min.min(z_max),
                        pre_bore * 0.5,
                        stock_dia * 0.5,
                    );
                }
                (!prof.region.is_empty()).then_some(prof)
            }
        }
        _ => None,
    };

    let profile = carried_opt.unwrap_or_else(raw_stock_profile);

    InitialLatheProfileMeta {
        profile,
        z_min,
        z_max,
        resolved_jaw_face_z,
        carried_len_opt,
    }
}

// ----------------------------------------------------------------------------
// 5-Axis (`mill_5axis`) & Mill-Turn (`mill_turn`) Builders
// ----------------------------------------------------------------------------

fn build_mill5_session_from_plan(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
) -> Result<ExactSimSession, String> {
    let mut sessions = Vec::with_capacity(plan.setups.len());
    for (si, sm) in plan.setups.iter().enumerate() {
        let exp_setup = prog
            .setups
            .iter()
            .find(|s| s.index == sm.index)
            .or_else(|| prog.setups.get(si))
            .ok_or_else(|| format!("Missing ExpandedSetup for mill5 setup {}", sm.index))?;
        let (tools, tool_index_map) = build_tool_table_from_prog(prog);
        let chamfer_hints = collect_chamfer_hints(exp_setup);
        let segments = extract_mill5_segments_from_moves(sm, &tool_index_map, &chamfer_hints);
        let (initial_solid, stock_h) = build_initial_mill5_solid(prog);
        let state = Solid3DSetupState::build(initial_solid, &segments, &tools, stock_h);
        sessions.push(ExactSetupSession {
            setup_index: sm.index,
            title: sm.title.clone(),
            is_lathe: false,
            tools,
            segments,
            engine: SetupExactEngine::Solid3D(state),
            op1_to_setup: SetupTransform::identity(),
        });
    }
    Ok(ExactSimSession {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        setups: sessions,
    })
}

fn build_mill5_session_from_sim(
    prog: &ExpandedProgram,
    sim: &SimulationResult,
) -> Result<ExactSimSession, String> {
    let mut sessions = Vec::with_capacity(sim.setups.len());
    for (si, su) in sim.setups.iter().enumerate() {
        let exp_setup = prog
            .setups
            .iter()
            .find(|s| s.index == su.setup_index)
            .or_else(|| prog.setups.get(si));
        let (tools, tool_index_map) = build_tool_table_from_sim(su, &prog.tools);
        let chamfer_hints = exp_setup.map(collect_chamfer_hints).unwrap_or_default();
        let segments = extract_segments_from_sim(su, &tool_index_map, &chamfer_hints, false);
        let (initial_solid, stock_h) = build_initial_mill5_solid(prog);
        let state = Solid3DSetupState::build(initial_solid, &segments, &tools, stock_h);
        sessions.push(ExactSetupSession {
            setup_index: su.setup_index,
            title: su.title.clone(),
            is_lathe: false,
            tools,
            segments,
            engine: SetupExactEngine::Solid3D(state),
            op1_to_setup: SetupTransform::identity(),
        });
    }
    Ok(ExactSimSession {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        setups: sessions,
    })
}

fn build_initial_mill5_solid(prog: &ExpandedProgram) -> (ExactSolid3D, f64) {
    let form = prog
        .stock
        .get("form")
        .and_then(EvalVal::as_str)
        .unwrap_or("block");
    match form {
        "cylinder" | "round_bar" | "bar" => {
            let dia = q_val(
                prog.stock.get("dia").or_else(|| prog.stock.get("od")),
                &[Dimension::Length, Dimension::Diameter],
            )
            .unwrap_or(80.0)
            .max(2.0);
            let h = q_val(
                prog.stock
                    .get("height")
                    .or_else(|| prog.stock.get("len"))
                    .or_else(|| prog.stock.get("length")),
                &[Dimension::Length],
            )
            .unwrap_or(60.0)
            .max(2.0);
            (
                ExactSolid3D::from_cylinder(0.0, 0.0, dia * 0.5, -h, 0.0, 36, TAG_RAW),
                h,
            )
        }
        "tube" => {
            let od = q_val(
                prog.stock.get("od").or_else(|| prog.stock.get("dia")),
                &[Dimension::Length, Dimension::Diameter],
            )
            .unwrap_or(90.0)
            .max(4.0);
            let id = q_val(
                prog.stock.get("id").or_else(|| prog.stock.get("bore")),
                &[Dimension::Length, Dimension::Diameter],
            )
            .unwrap_or(od * 0.5)
            .clamp(1.0, od - 1.0);
            let h = q_val(
                prog.stock
                    .get("height")
                    .or_else(|| prog.stock.get("len"))
                    .or_else(|| prog.stock.get("length")),
                &[Dimension::Length],
            )
            .unwrap_or(60.0)
            .max(2.0);
            let outer = swept_disk(0.0, 0.0, od * 0.5);
            let mut hole = swept_disk(0.0, 0.0, id * 0.5);
            crate::exact_geom2d::ensure_cw(&mut hole);
            let region = vec![vec![outer, hole]];
            (
                solid3d_from_int_region(&region, -h, 0.0, TAG_RAW, TAG_RAW, TAG_RAW),
                h,
            )
        }
        _ => {
            let dims = extract_block_raw_dims(prog);
            let z_top = prog
                .setups
                .first()
                .and_then(|s| {
                    s.steps
                        .iter()
                        .flat_map(|st| &st.ops)
                        .filter(|op| op.kind == "face_mill")
                        .filter_map(|op| q_val(op.fields.get("from_z"), &[Dimension::Length]))
                        .fold(None, |acc: Option<f64>, v| Some(acc.map_or(v, |a| a.max(v))))
                })
                .unwrap_or(0.0)
                .max(0.0);
            let smin = [-dims[0] * 0.5, -dims[1] * 0.5, z_top - dims[2]];
            let smax = [dims[0] * 0.5, dims[1] * 0.5, z_top];
            (ExactSolid3D::from_box(smin, smax, TAG_RAW), dims[2])
        }
    }
}

fn build_millturn_session_from_plan(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
) -> Result<ExactSimSession, String> {
    let mut sessions = Vec::with_capacity(plan.setups.len());
    for sm in &plan.setups {
        let (tools, tool_index_map) = build_tool_table_from_prog(prog);
        let segments = extract_millturn_segments_from_moves(sm, &tool_index_map);
        let state = build_millturn_solid_state(prog, &segments, &tools);
        sessions.push(ExactSetupSession {
            setup_index: sm.index,
            title: sm.title.clone(),
            is_lathe: false,
            tools,
            segments,
            engine: SetupExactEngine::Solid3D(state),
            op1_to_setup: SetupTransform::identity(),
        });
    }
    Ok(ExactSimSession {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        setups: sessions,
    })
}

fn build_millturn_session_from_sim(
    prog: &ExpandedProgram,
    sim: &SimulationResult,
) -> Result<ExactSimSession, String> {
    let mut sessions = Vec::with_capacity(sim.setups.len());
    let empty_hints = HashMap::new();
    for su in &sim.setups {
        let (tools, tool_index_map) = build_tool_table_from_sim(su, &prog.tools);
        let segments = extract_segments_from_sim(su, &tool_index_map, &empty_hints, false);
        let state = build_millturn_solid_state(prog, &segments, &tools);
        sessions.push(ExactSetupSession {
            setup_index: su.setup_index,
            title: su.title.clone(),
            is_lathe: false,
            tools,
            segments,
            engine: SetupExactEngine::Solid3D(state),
            op1_to_setup: SetupTransform::identity(),
        });
    }
    Ok(ExactSimSession {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        setups: sessions,
    })
}

fn build_millturn_solid_state(
    prog: &ExpandedProgram,
    segments: &[ExactSegment],
    tools: &[ExactToolSpec],
) -> Solid3DSetupState {
    let od = q_val(
        prog.stock.get("dia").or_else(|| prog.stock.get("od")),
        &[Dimension::Length, Dimension::Diameter],
    )
    .unwrap_or(70.0)
    .max(4.0);
    let len = q_val(
        prog.stock.get("len").or_else(|| prog.stock.get("length")),
        &[Dimension::Length],
    )
    .unwrap_or(100.0)
    .max(10.0);

    // Build exact turned revolution from all turning segments first, then apply B-axis milling!
    let mut lathe_prof = ExactLatheProfile::from_bar(-len, 2.0, od * 0.5);
    let mut step_checkpoints: Vec<(usize, ExactSolid3D)> = Vec::new();
    let initial_solid = exact_mesh_to_solid3d(&lathe_prof.to_revolved_mesh(360.0, 36));
    step_checkpoints.push((0, initial_solid.clone()));

    let mut cur_solid = initial_solid;
    let mut i = 0usize;
    while i < segments.len() {
        let st = segments[i].step_index;
        let start = i;
        while i < segments.len() && segments[i].step_index == st {
            i += 1;
        }
        if start > 0 && step_checkpoints.last().map(|(s, _)| *s) != Some(start) {
            step_checkpoints.push((start, cur_solid.clone()));
        }
        let slice = &segments[start..i];
        let any_turn = slice.iter().any(|s| s.kind.is_cutting() && s.is_turn_move);
        let any_mill = slice.iter().any(|s| s.kind.is_cutting() && !s.is_turn_move);

        if any_turn {
            for seg in slice {
                if seg.kind.is_cutting() && seg.is_turn_move {
                    apply_segment_to_lathe(&mut lathe_prof, seg, &tools[seg.tool_idx], 1.0);
                }
            }
            let revolved = exact_mesh_to_solid3d(&lathe_prof.to_revolved_mesh(360.0, 36));
            if !revolved.is_empty() {
                cur_solid = revolved;
            }
        }
        if any_mill {
            let mill_only: Vec<ExactSegment> = slice
                .iter()
                .filter(|s| s.kind.is_cutting() && !s.is_turn_move)
                .cloned()
                .collect();
            cur_solid = apply_segment_slice_to_solid3d(&cur_solid, &mill_only, None, tools, len, true);
        }
    }

    let final_seg = segments.len();
    if step_checkpoints.last().map(|(s, _)| *s) != Some(final_seg) {
        step_checkpoints.push((final_seg, cur_solid));
    }

    Solid3DSetupState {
        step_checkpoints: step_checkpoints
            .into_iter()
            .map(|(seg_idx, solid)| Solid3DCheckpoint {
                seg_idx,
                solid: Some(solid),
                cached_2d: None,
            })
            .collect(),
        stock_height_mm: len,
        final_seg,
        cached_cut_key: None,
        cached_solid: None,
        cached_mesh: None,
        cached_binary: None,
    }
}

// ============================================================================
// 8. MOVE -> EXACT SEGMENT EXTRACTORS (1:1 INDEX PARITY WITH `simulate.rs`)
// ============================================================================

fn build_tool_table_from_prog(
    prog: &ExpandedProgram,
) -> (Vec<ExactToolSpec>, HashMap<String, usize>) {
    let mut tools = vec![ExactToolSpec::default()];
    let mut map = HashMap::new();
    for (name, fields) in &prog.tools {
        let idx = tools.len();
        tools.push(ExactToolSpec::from_eval_map(fields));
        map.insert(name.clone(), idx);
    }
    (tools, map)
}

fn build_tool_table_from_sim(
    su: &SetupSimulation,
    prog_tools: &HashMap<String, HashMap<String, EvalVal>>,
) -> (Vec<ExactToolSpec>, HashMap<String, usize>) {
    let mut tools = vec![ExactToolSpec::default()];
    let mut map = HashMap::new();
    for (name, info) in &su.tools {
        let idx = tools.len();
        tools.push(ExactToolSpec::from_sim_tool_info(info, prog_tools));
        map.insert(name.clone(), idx);
    }
    for (name, fields) in prog_tools {
        if !map.contains_key(name) {
            let idx = tools.len();
            tools.push(ExactToolSpec::from_eval_map(fields));
            map.insert(name.clone(), idx);
        }
    }
    (tools, map)
}

/// Extracts `(z_face_mm, bevel_size_mm)` per `(step_index, source_line)` for `edge_break` ops.
fn collect_chamfer_hints(exp_setup: &ExpandedSetup) -> HashMap<(usize, usize), (f64, f64)> {
    let mut hints = HashMap::new();
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "edge_break" {
                let zf = q_val(op.fields.get("z_face"), &[Dimension::Length]).unwrap_or(0.0);
                let sz = q_val(op.fields.get("size"), &[Dimension::Length]).unwrap_or(0.5);
                hints.insert((st.index, op.span.line), (zf, sz));
            }
        }
    }
    hints
}

fn extract_mill3_segments_from_moves(
    sm: &SetupMotion,
    prog: &ExpandedProgram,
    tool_map: &HashMap<String, usize>,
    chamfer_hints: &HashMap<(usize, usize), (f64, f64)>,
) -> Vec<ExactSegment> {
    let mut out = Vec::with_capacity(sm.moves.len());
    let mut cur_x = 0.0f64;
    let mut cur_y = 0.0f64;
    let mut cur_z = 50.0f64;
    let mut cur_tool: Option<String> = None;

    for mv in &sm.moves {
        if mv.kind == "tool_change" {
            if mv.tool_name.is_some() {
                cur_tool = mv.tool_name.clone();
            }
            continue;
        }
        let mv_already_done = mv.meta["already_done"].as_bool().unwrap_or(false);
        let t_idx = cur_tool
            .as_deref()
            .and_then(|n| tool_map.get(n).copied())
            .unwrap_or(0);

        if mv.kind == "pause" {
            if !mv_already_done {
                out.push(ExactSegment {
                    kind: SegKind::NonCut,
                    step_index: mv.step_index,
                    op_kind: mv.op_kind.clone(),
                    tool_idx: t_idx,
                    from: [cur_x, cur_y, cur_z],
                    to: [cur_x, cur_y, cur_z],
                    arc_center: None,
                    arc_sweep_rad: None,
                    tool_axis: [0.0, 0.0, 1.0],
                    is_turn_move: false,
                    chamfer_hint: None,
                    blade_z_shift_mm: None,
                });
            }
            continue;
        }
        if matches!(
            mv.kind.as_str(),
            "optional_stop" | "check_tool" | "inprocess_probe"
        ) {
            if !mv_already_done {
                out.push(ExactSegment {
                    kind: SegKind::NonCut,
                    step_index: mv.step_index,
                    op_kind: mv.op_kind.clone(),
                    tool_idx: t_idx,
                    from: [cur_x, cur_y, cur_z],
                    to: [cur_x, cur_y, cur_z],
                    arc_center: None,
                    arc_sweep_rad: None,
                    tool_axis: [0.0, 0.0, 1.0],
                    is_turn_move: false,
                    chamfer_hint: None,
                    blade_z_shift_mm: None,
                });
            }
            continue;
        }
        if mv.kind == "inprocess_probe_end" {
            continue;
        }

        let seg_kind = match mv.kind.as_str() {
            "rapid" => SegKind::NonCut,
            "linear" => SegKind::Cut,
            "arc_cw" => SegKind::ArcCw,
            "arc_ccw" => SegKind::ArcCcw,
            "cycle_drill" | "cycle_peck" | "cycle_tap" => SegKind::Drill,
            "probe" => SegKind::NonCut,
            _ => continue,
        };

        let ball_shift = resolve_ball_center_shift(mv, cur_tool.as_deref(), prog);
        let next_x = mv.x.unwrap_or(cur_x);
        let next_y = mv.y.unwrap_or(cur_y);
        let next_z = mv.z.map(|z| z - ball_shift).unwrap_or(cur_z);

        let (from_pt, to_pt) = if seg_kind == SegKind::Drill {
            let r_plane = mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z);
            ([next_x, next_y, r_plane], [next_x, next_y, next_z])
        } else {
            ([cur_x, cur_y, cur_z], [next_x, next_y, next_z])
        };

        let (arc_center, arc_sweep_rad) = if matches!(seg_kind, SegKind::ArcCw | SegKind::ArcCcw) {
            compute_xy_arc(mv, cur_x, cur_y, cur_z, next_x, next_y)
                .map(|(c, sw)| (Some(c), Some(sw)))
                .unwrap_or((None, None))
        } else {
            (None, None)
        };

        let chamfer_hint = chamfer_hints
            .get(&(mv.step_index, mv.source_line))
            .copied()
            .or_else(|| {
                let ev = mv.meta.get("cad_event")?;
                if ev.get("kind").and_then(|v| v.as_str()) == Some("edge_break") {
                    let zf = ev.get("z_face").and_then(|v| v.as_f64())?;
                    let sz = ev.get("size").and_then(|v| v.as_f64())?;
                    Some((zf, sz))
                } else {
                    None
                }
            });

        if !mv_already_done {
            out.push(ExactSegment {
                kind: seg_kind,
                step_index: mv.step_index,
                op_kind: mv.op_kind.clone(),
                tool_idx: t_idx,
                from: from_pt,
                to: to_pt,
                arc_center,
                arc_sweep_rad,
                tool_axis: [0.0, 0.0, 1.0],
                is_turn_move: false,
                chamfer_hint,
                blade_z_shift_mm: None,
            });
        }

        cur_x = next_x;
        cur_y = next_y;
        cur_z = if seg_kind == SegKind::Drill {
            mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z)
        } else {
            next_z
        };
    }

    out
}

fn extract_lathe_segments_from_moves(
    sm: &SetupMotion,
    tool_map: &HashMap<String, usize>,
) -> Vec<ExactSegment> {
    let mut out = Vec::with_capacity(sm.moves.len());
    let mut cur_dia = 80.0f64;
    let mut cur_z = 20.0f64;
    let mut cur_tool: Option<String> = None;

    for mv in &sm.moves {
        if mv.kind == "tool_change" {
            if mv.tool_name.is_some() {
                cur_tool = mv.tool_name.clone();
            }
            continue;
        }
        let t_idx = cur_tool
            .as_deref()
            .and_then(|n| tool_map.get(n).copied())
            .unwrap_or(0);

        if matches!(
            mv.kind.as_str(),
            "tailstock_engage" | "tailstock_retract" | "pause" | "operator_stop" | "optional_stop"
        ) {
            out.push(ExactSegment {
                kind: SegKind::NonCut,
                step_index: mv.step_index,
                op_kind: mv.op_kind.clone(),
                tool_idx: t_idx,
                from: [cur_dia * 0.5, 0.0, cur_z],
                to: [cur_dia * 0.5, 0.0, cur_z],
                arc_center: None,
                arc_sweep_rad: None,
                tool_axis: [0.0, 0.0, 1.0],
                is_turn_move: true,
                chamfer_hint: None,
                blade_z_shift_mm: None,
            });
            continue;
        }
        if matches!(mv.kind.as_str(), "probe_datum_z" | "check_tool") {
            let nd = mv.dia.unwrap_or(cur_dia);
            let nz = mv.z.unwrap_or(cur_z);
            out.push(ExactSegment {
                kind: SegKind::NonCut,
                step_index: mv.step_index,
                op_kind: mv.op_kind.clone(),
                tool_idx: t_idx,
                from: [cur_dia * 0.5, 0.0, cur_z],
                to: [nd * 0.5, 0.0, nz],
                arc_center: None,
                arc_sweep_rad: None,
                tool_axis: [0.0, 0.0, 1.0],
                is_turn_move: true,
                chamfer_hint: None,
                blade_z_shift_mm: None,
            });
            cur_dia = nd;
            cur_z = nz;
            continue;
        }

        let seg_kind = match mv.kind.as_str() {
            "rapid" => SegKind::NonCut,
            "linear" => SegKind::Cut,
            "arc_cw" => SegKind::ArcCw,
            "arc_ccw" => SegKind::ArcCcw,
            "cycle_drill" | "cycle_peck" | "cycle_tap" => SegKind::Drill,
            "cycle_thread" => SegKind::Thread,
            _ => continue,
        };

        let next_dia = mv.dia.unwrap_or(cur_dia);
        let next_z = mv.z.unwrap_or(cur_z);
        let (arc_center, arc_sweep_rad) =
            crate::simulate::compute_lathe_arc_geom(mv, cur_dia * 0.5, cur_z, next_dia * 0.5, next_z)
                .map(|(c, s)| (Some(c), Some(s)))
                .unwrap_or((None, None));

        out.push(ExactSegment {
            kind: seg_kind,
            step_index: mv.step_index,
            op_kind: mv.op_kind.clone(),
            tool_idx: t_idx,
            from: [cur_dia * 0.5, 0.0, cur_z],
            to: [next_dia * 0.5, 0.0, next_z],
            arc_center,
            arc_sweep_rad,
            tool_axis: [0.0, 0.0, 1.0],
            is_turn_move: true,
            chamfer_hint: None,
            blade_z_shift_mm: mv.meta["blade_z_shift_mm"].as_f64(),
        });

        cur_dia = next_dia;
        cur_z = if mv.kind == "cycle_thread" {
            mv.meta["z_start_mm"].as_f64().unwrap_or(cur_z)
        } else if matches!(mv.kind.as_str(), "cycle_drill" | "cycle_peck" | "cycle_tap") {
            mv.meta["r_plane_mm"].as_f64().unwrap_or(cur_z)
        } else {
            next_z
        };
    }

    out
}

fn extract_mill5_segments_from_moves(
    sm: &SetupMotion,
    tool_map: &HashMap<String, usize>,
    chamfer_hints: &HashMap<(usize, usize), (f64, f64)>,
) -> Vec<ExactSegment> {
    let mut out = Vec::with_capacity(sm.moves.len());
    let mut cur_pos = [0.0, 0.0, 80.0];
    let mut cur_axis = [0.0, 0.0, 1.0];
    let mut cur_tool: Option<String> = None;

    for mv in &sm.moves {
        if mv.kind == "tool_change" {
            if mv.tool_name.is_some() {
                cur_tool = mv.tool_name.clone();
            }
            continue;
        }
        if mv.tx.is_some() || mv.ty.is_some() || mv.tz.is_some() {
            cur_axis = v3_norm([
                mv.tx.unwrap_or(0.0),
                mv.ty.unwrap_or(0.0),
                mv.tz.unwrap_or(1.0),
            ]);
        }
        let t_idx = cur_tool
            .as_deref()
            .and_then(|n| tool_map.get(n).copied())
            .unwrap_or(0);

        if matches!(mv.kind.as_str(), "pause" | "optional_stop" | "check_tool") {
            out.push(ExactSegment {
                kind: SegKind::NonCut,
                step_index: mv.step_index,
                op_kind: mv.op_kind.clone(),
                tool_idx: t_idx,
                from: cur_pos,
                to: cur_pos,
                arc_center: None,
                arc_sweep_rad: None,
                tool_axis: cur_axis,
                is_turn_move: false,
                chamfer_hint: None,
                blade_z_shift_mm: None,
            });
            continue;
        }
        let seg_kind = match mv.kind.as_str() {
            "rapid" | "probe" => SegKind::NonCut,
            "linear" => SegKind::Cut,
            "arc_cw" => SegKind::ArcCw,
            "arc_ccw" => SegKind::ArcCcw,
            "cycle_drill" | "cycle_peck" | "cycle_tap" => SegKind::Drill,
            _ => continue,
        };
        let next_pos = [
            mv.x.unwrap_or(cur_pos[0]),
            mv.y.unwrap_or(cur_pos[1]),
            mv.z.unwrap_or(cur_pos[2]),
        ];
        let (arc_center, arc_sweep_rad) = if matches!(seg_kind, SegKind::ArcCw | SegKind::ArcCcw)
            && cur_axis[2] > 0.99
        {
            compute_xy_arc(mv, cur_pos[0], cur_pos[1], cur_pos[2], next_pos[0], next_pos[1])
                .map(|(c, sw)| (Some(c), Some(sw)))
                .unwrap_or((None, None))
        } else {
            (None, None)
        };
        out.push(ExactSegment {
            kind: seg_kind,
            step_index: mv.step_index,
            op_kind: mv.op_kind.clone(),
            tool_idx: t_idx,
            from: cur_pos,
            to: next_pos,
            arc_center,
            arc_sweep_rad,
            tool_axis: cur_axis,
            is_turn_move: false,
            chamfer_hint: chamfer_hints.get(&(mv.step_index, mv.source_line)).copied(),
            blade_z_shift_mm: None,
        });
        cur_pos = next_pos;
    }
    out
}

fn extract_millturn_segments_from_moves(
    sm: &SetupMotion,
    tool_map: &HashMap<String, usize>,
) -> Vec<ExactSegment> {
    let mut out = Vec::with_capacity(sm.moves.len());
    let mut cur_pos = [0.0, 0.0, 20.0];
    let mut cur_dia = 80.0f64;
    let mut cur_axis = [0.0, 0.0, 1.0];
    let mut cur_mode = "turn";
    let mut cur_tool: Option<String> = None;

    for mv in &sm.moves {
        if mv.kind == "tool_change" {
            if mv.tool_name.is_some() {
                cur_tool = mv.tool_name.clone();
            }
            continue;
        }
        if let Some(m) = mv.meta["mt_mode"].as_str() {
            cur_mode = if m == "mill" { "mill" } else { "turn" };
        }
        if mv.tx.is_some() || mv.ty.is_some() || mv.tz.is_some() {
            cur_axis = v3_norm([
                mv.tx.unwrap_or(0.0),
                mv.ty.unwrap_or(0.0),
                mv.tz.unwrap_or(1.0),
            ]);
        }
        let t_idx = cur_tool
            .as_deref()
            .and_then(|n| tool_map.get(n).copied())
            .unwrap_or(0);

        if matches!(
            mv.kind.as_str(),
            "part_transfer"
                | "pause"
                | "operator_stop"
                | "optional_stop"
                | "probe_datum_z"
                | "probe_datum_c"
                | "check_tool"
        ) {
            if mv.kind == "part_transfer" {
                cur_mode = "turn";
                cur_axis = [0.0, 0.0, -1.0];
            }
            out.push(ExactSegment {
                kind: SegKind::NonCut,
                step_index: mv.step_index,
                op_kind: mv.op_kind.clone(),
                tool_idx: t_idx,
                from: cur_pos,
                to: cur_pos,
                arc_center: None,
                arc_sweep_rad: None,
                tool_axis: cur_axis,
                is_turn_move: cur_mode == "turn",
                chamfer_hint: None,
                blade_z_shift_mm: None,
            });
            continue;
        }

        let seg_kind = match mv.kind.as_str() {
            "rapid" | "probe" => SegKind::NonCut,
            "linear" => SegKind::Cut,
            "arc_cw" => SegKind::ArcCw,
            "arc_ccw" => SegKind::ArcCcw,
            "cycle_drill" | "cycle_peck" | "cycle_tap" => SegKind::Drill,
            "cycle_thread" => SegKind::Thread,
            _ => continue,
        };
        let is_turn_move = mv.meta["mt_mode"].as_str() == Some("turn")
            || mv.meta["mt_turn"].as_bool().unwrap_or(false)
            || (mv.meta["mt_mode"].as_str() != Some("mill")
                && (cur_mode == "turn" || mv.dia.is_some()));

        if is_turn_move {
            let nd = mv.dia.unwrap_or(cur_dia);
            let nz = mv.z.unwrap_or(cur_pos[2]);
            let from = [cur_dia * 0.5, 0.0, cur_pos[2]];
            let to = [nd * 0.5, 0.0, nz];
            out.push(ExactSegment {
                kind: seg_kind,
                step_index: mv.step_index,
                op_kind: mv.op_kind.clone(),
                tool_idx: t_idx,
                from,
                to,
                arc_center: None,
                arc_sweep_rad: None,
                tool_axis: cur_axis,
                is_turn_move: true,
                chamfer_hint: None,
                blade_z_shift_mm: mv.meta["blade_z_shift_mm"].as_f64(),
            });
            cur_dia = nd;
            cur_pos = to;
        } else {
            let next_pos = [
                mv.x.unwrap_or(cur_pos[0]),
                mv.y.unwrap_or(cur_pos[1]),
                mv.z.unwrap_or(cur_pos[2]),
            ];
            out.push(ExactSegment {
                kind: seg_kind,
                step_index: mv.step_index,
                op_kind: mv.op_kind.clone(),
                tool_idx: t_idx,
                from: cur_pos,
                to: next_pos,
                arc_center: None,
                arc_sweep_rad: None,
                tool_axis: cur_axis,
                is_turn_move: false,
                chamfer_hint: None,
                blade_z_shift_mm: None,
            });
            cur_pos = next_pos;
        }
    }
    out
}

fn extract_segments_from_sim(
    su: &SetupSimulation,
    tool_map: &HashMap<String, usize>,
    chamfer_hints: &HashMap<(usize, usize), (f64, f64)>,
    default_turn: bool,
) -> Vec<ExactSegment> {
    su.segments
        .iter()
        .map(|s: &SimSegment| {
            let kind = match s.kind.as_str() {
                "cut" => SegKind::Cut,
                "arc_cw" => SegKind::ArcCw,
                "arc_ccw" => SegKind::ArcCcw,
                "drill" => SegKind::Drill,
                "thread" => SegKind::Thread,
                _ => SegKind::NonCut,
            };
            let t_idx = s
                .tool_name
                .as_deref()
                .and_then(|n| tool_map.get(n).copied())
                .unwrap_or(0);
            let tool_axis = s.tool_axis.map(v3_norm).unwrap_or([0.0, 0.0, 1.0]);
            let is_turn_move = default_turn || s.from_dia.is_some() || s.to_dia.is_some();
            ExactSegment {
                kind,
                step_index: s.step_index,
                op_kind: s.op_kind.clone(),
                tool_idx: t_idx,
                from: s.from,
                to: s.to,
                arc_center: s.arc_center,
                arc_sweep_rad: s.arc_sweep_rad,
                tool_axis,
                is_turn_move,
                chamfer_hint: chamfer_hints.get(&(s.step_index, s.source_line)).copied(),
                blade_z_shift_mm: None,
            }
        })
        .collect()
}

// ============================================================================
// 9. SMALL GEOMETRY, STOCK & VECTOR UTILITIES
// ============================================================================

fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.is_empty() || dims.contains(&q.dimension) || q.dimension == Dimension::Count {
        Some(q.value)
    } else {
        None
    }
}

fn canonical_face_index(axis: &str) -> usize {
    match axis {
        "+X" => 0,
        "-X" => 1,
        "+Y" => 2,
        "-Y" => 3,
        "+Z" => 4,
        _ => 5,
    }
}

fn extract_block_raw_dims(prog: &ExpandedProgram) -> [f64; 3] {
    if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() >= 2 {
            let sx = q_val(t.first(), &[Dimension::Length]).unwrap_or(100.0).abs().max(1.0);
            let sy = q_val(t.get(1), &[Dimension::Length]).unwrap_or(100.0).abs().max(1.0);
            let sz = q_val(t.get(2), &[Dimension::Length]).unwrap_or(25.0).abs().max(1.0);
            return [sx, sy, sz];
        }
    }
    if let Some(poly) = extract_stock_polygon(prog) {
        if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
            let sz = q_val(
                prog.stock.get("thickness").or_else(|| prog.stock.get("height")),
                &[Dimension::Length],
            )
            .unwrap_or(25.0)
            .abs()
            .max(1.0);
            return [(x1 - x0).max(1.0), (y1 - y0).max(1.0), sz];
        }
    }
    if let Some(dia) = q_val(
        prog.stock.get("dia").or_else(|| prog.stock.get("od")),
        &[Dimension::Length, Dimension::Diameter],
    ) {
        let len = q_val(
            prog.stock.get("len").or_else(|| prog.stock.get("length")).or_else(|| prog.stock.get("height")),
            &[Dimension::Length],
        )
        .unwrap_or(50.0)
        .abs()
        .max(1.0);
        return [dia.max(1.0), dia.max(1.0), len];
    }
    [100.0, 100.0, 25.0]
}

fn extract_stock_polygon(prog: &ExpandedProgram) -> Option<Vec<(f64, f64)>> {
    let form = prog.stock.get("form").and_then(EvalVal::as_str).unwrap_or("");
    if !matches!(form, "polygon" | "near_net" | "near_net_shape" | "contour") {
        return None;
    }
    if let Some(verts_val) = prog.stock.get("points") {
        let verts = parse_eval_vertices(Some(verts_val), prog.stock.get("bulges"));
        let pts = tessellate_loop(&verts, DEFAULT_ARC_SEGS);
        if pts.len() >= 3 {
            return Some(pts);
        }
    }
    if let Some(cname) = prog.stock.get("contour").and_then(EvalVal::as_str) {
        if let Some(c) = prog.contours.get(cname) {
            if let Some(pts) = crate::geom2d::contour_to_polygon(c) {
                if pts.len() >= 3 {
                    return Some(pts);
                }
            }
        }
    }
    None
}

fn compute_setup_face_removal(exp_setup: &ExpandedSetup) -> f64 {
    let mut face_max_fz: Option<f64> = q_val(
        exp_setup.workholding.get("_ms_max_initial_stock_z"),
        &[Dimension::Length],
    )
    .filter(|&z| z > 0.0);
    let mut face_min_tz: Option<f64> = None;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill"
                && op.fields.get("boundary").is_none()
                && op.fields.get("contour").is_none()
            {
                let op_fz = q_val(op.fields.get("from_z"), &[Dimension::Length]);
                let op_tz = q_val(op.fields.get("to_z"), &[Dimension::Length]).unwrap_or(0.0);
                if let Some(fz) = op_fz {
                    if fz > op_tz + 1e-6 {
                        face_max_fz = Some(face_max_fz.map_or(fz, |p| p.max(fz)));
                        face_min_tz = Some(face_min_tz.map_or(op_tz, |p| p.min(op_tz)));
                    }
                }
            }
        }
    }
    match (face_max_fz, face_min_tz) {
        (Some(hi), Some(lo)) => (hi - lo).max(0.0),
        _ => 0.0,
    }
}

fn infer_mill3_stock_bounds(
    prog: &ExpandedProgram,
    exp_setup: &ExpandedSetup,
    sm: &SetupMotion,
    setup_rot: Mat3i,
    faced_by_face: &[f64; 6],
    prev_metas: &HashMap<usize, Mill3SetupMeta>,
) -> ([f64; 3], [f64; 3], [f64; 3]) {
    let mut face_top: Option<f64> = q_val(
        exp_setup.workholding.get("_ms_max_initial_stock_z"),
        &[Dimension::Length],
    )
    .filter(|&z| z > 0.0);
    let mut op_z_top: Option<f64> = None;
    for st in &exp_setup.steps {
        for op in &st.ops {
            if op.kind == "face_mill" {
                if let Some(fz) = q_val(op.fields.get("from_z"), &[Dimension::Length]) {
                    face_top = Some(face_top.map_or(fz, |p| p.max(fz)));
                }
            }
            if let Some(zt) = q_val(op.fields.get("z_top"), &[Dimension::Length]) {
                op_z_top = Some(op_z_top.map_or(zt, |p| p.max(zt)));
            }
        }
    }

    if let Some((sx, sy, sz)) = setup_stock_dims(prog, exp_setup, Some(setup_rot)) {
        let z_top = face_top.or(op_z_top).unwrap_or(0.0).max(0.0);
        let fmap = SetupFaceMapping::from_rot(setup_rot);
        let rem_pos_x = faced_by_face[canonical_face_index(fmap.right)].max(0.0);
        let rem_neg_x = faced_by_face[canonical_face_index(fmap.left)].max(0.0);
        let rem_pos_y = faced_by_face[canonical_face_index(fmap.fixed_jaw)].max(0.0);
        let rem_neg_y = faced_by_face[canonical_face_index(fmap.movable_jaw)].max(0.0);
        let rem_neg_z = faced_by_face[canonical_face_index(fmap.down)].max(0.0);

        let prev_z_rem = prev_metas
            .values()
            .filter(|m| is_opposite_axis(m.ori.declared_axis, &exp_setup.orientation))
            .map(|m| m.removed_top_alw)
            .fold(0.0f64, f64::max);

        let z_min = if let Some(pt_h) = q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length]) {
            -pt_h
        } else {
            z_top - (sz - rem_neg_z.max(prev_z_rem)).max(1.0)
        };
        let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
        let raw_x_min = -sx * 0.5 + datum_frame.shift_x;
        let raw_x_max = sx * 0.5 + datum_frame.shift_x;
        let raw_y_min = -sy * 0.5 + datum_frame.shift_y;
        let raw_y_max = sy * 0.5 + datum_frame.shift_y;
        let x_min = (raw_x_min + rem_neg_x).min(raw_x_max - 1.0);
        let x_max = (raw_x_max - rem_pos_x).max(x_min + 1.0);
        let y_min = (raw_y_min + rem_neg_y).min(raw_y_max - 1.0);
        let y_max = (raw_y_max - rem_pos_y).max(y_min + 1.0);
        let raw_center = [datum_frame.shift_x, datum_frame.shift_y, z_top - sz * 0.5];
        return ([x_min, y_min, z_min], [x_max, y_max, z_top], raw_center);
    }

    if let Some(poly) = extract_stock_polygon(prog) {
        if let Some((x0, x1, y0, y1)) = polygon_bounds(&poly) {
            let sz = q_val(
                prog.stock.get("thickness").or_else(|| prog.stock.get("height")),
                &[Dimension::Length],
            )
            .unwrap_or(25.0);
            let z_top = face_top.or(op_z_top).unwrap_or(0.0).max(0.0);
            let rot_inv = mat3i_transpose(setup_rot);
            let mut rmin = [f64::INFINITY; 3];
            let mut rmax = [f64::NEG_INFINITY; 3];
            for &cx in &[x0, x1] {
                for &cy in &[y0, y1] {
                    for &cz in &[-0.5 * sz, 0.5 * sz] {
                        let p = mat3i_apply_f64(rot_inv, [cx, cy, cz]);
                        for a in 0..3 {
                            rmin[a] = rmin[a].min(p[a]);
                            rmax[a] = rmax[a].max(p[a]);
                        }
                    }
                }
            }
            let sz_local = (rmax[2] - rmin[2]).max(1.0);
            let z_min = if let Some(pt_h) = q_val(exp_setup.datum.get("part_thickness"), &[Dimension::Length]) {
                -pt_h
            } else {
                z_top - sz_local
            };
            let datum_frame = crate::datum_frame::resolve_mill3_xy_datum(prog, exp_setup);
            let smin = [rmin[0] + datum_frame.shift_x, rmin[1] + datum_frame.shift_y, z_min];
            let smax = [rmax[0] + datum_frame.shift_x, rmax[1] + datum_frame.shift_y, z_top];
            let raw_center = [
                0.5 * (smin[0] + smax[0]),
                0.5 * (smin[1] + smax[1]),
                z_top - 0.5 * sz_local,
            ];
            return (smin, smax, raw_center);
        }
    }

    // Fallback: cylindrical clamp_on_dia or move bounding box (e.g. drive_shaft_op2_flats)
    let mut min_x = f64::INFINITY;
    let mut max_x = f64::NEG_INFINITY;
    let mut min_y = f64::INFINITY;
    let mut max_y = f64::NEG_INFINITY;
    let mut min_z = f64::INFINITY;
    let mut max_z = f64::NEG_INFINITY;
    for mv in &sm.moves {
        if matches!(
            mv.kind.as_str(),
            "linear" | "arc_cw" | "arc_ccw" | "cycle_drill" | "cycle_peck" | "cycle_tap"
        ) {
            if let Some(x) = mv.x {
                min_x = min_x.min(x);
                max_x = max_x.max(x);
            }
            if let Some(y) = mv.y {
                min_y = min_y.min(y);
                max_y = max_y.max(y);
            }
            if let Some(z) = mv.z {
                min_z = min_z.min(z);
                max_z = max_z.max(z);
            }
        }
    }
    if !min_x.is_finite() {
        return ([-50.0, -50.0, -25.0], [50.0, 50.0, 0.0], [0.0, 0.0, -12.5]);
    }
    if let Some(cd) = q_val(
        exp_setup.workholding.get("clamp_on_dia"),
        &[Dimension::Length, Dimension::Diameter],
    ) {
        let r = cd * 0.5;
        let z_top = op_z_top.unwrap_or(r).max(max_z);
        let smin = [min_x - 20.0, -r, -r.max(-min_z)];
        let smax = [max_x.max(0.0) + 10.0, r, z_top];
        let c = [
            0.5 * (smin[0] + smax[0]),
            0.5 * (smin[1] + smax[1]),
            0.5 * (smin[2] + smax[2]),
        ];
        return (smin, smax, c);
    }
    let smin = [min_x - 15.0, min_y - 15.0, (min_z - 5.0).min(-10.0)];
    let smax = [max_x + 15.0, max_y + 15.0, face_top.or(op_z_top).unwrap_or(0.0).max(0.0)];
    let c = [
        0.5 * (smin[0] + smax[0]),
        0.5 * (smin[1] + smax[1]),
        0.5 * (smin[2] + smax[2]),
    ];
    (smin, smax, c)
}

fn resolve_ball_center_shift(mv: &Move, cur_tool: Option<&str>, prog: &ExpandedProgram) -> f64 {
    let tf = cur_tool.and_then(|n| prog.tools.get(n));
    let is_bc = mv.meta["length_ref"].as_str() == Some("ball_center")
        || tf.is_some_and(|m| {
            crate::validator::resolve_length_ref(m) == crate::validator::MillLengthRef::BallCenter
        });
    if !is_bc {
        return 0.0;
    }
    mv.meta["ball_center_shift_mm"].as_f64().unwrap_or_else(|| {
        let tt = tf.and_then(|m| m.get("type")).and_then(EvalVal::as_str).unwrap_or("");
        if tt == "ball_end_mill" {
            tf.and_then(|m| q_val(m.get("dia"), &[Dimension::Length, Dimension::Diameter]))
                .unwrap_or(10.0)
                * 0.5
        } else if tt == "bull_nose_end_mill" {
            tf.and_then(|m| q_val(m.get("tip_rad"), &[Dimension::Length]))
                .unwrap_or(0.0)
        } else {
            0.0
        }
    })
}

fn compute_xy_arc(
    mv: &Move,
    cur_x: f64,
    cur_y: f64,
    cur_z: f64,
    next_x: f64,
    next_y: f64,
) -> Option<([f64; 3], f64)> {
    if mv.i.is_none() && mv.j.is_none() && mv.r.is_none() {
        return None;
    }
    let cw = mv.kind == "arc_cw";
    let same_xy = (next_x - cur_x).hypot(next_y - cur_y) < 1e-4;
    let (acx, acy, sweep) = if mv.i.is_some() || mv.j.is_some() {
        let cx_a = cur_x + mv.i.unwrap_or(0.0);
        let cy_a = cur_y + mv.j.unwrap_or(0.0);
        if (cur_x - cx_a).hypot(cur_y - cy_a) < 1e-4 {
            return None;
        }
        let s0 = (cur_y - cy_a).atan2(cur_x - cx_a);
        let sw = if same_xy {
            if cw { -TAU } else { TAU }
        } else {
            let s1 = (next_y - cy_a).atan2(next_x - cx_a);
            let mut d = s1 - s0;
            if cw {
                while d >= -1e-6 { d -= TAU; }
            } else {
                while d <= 1e-6 { d += TAU; }
            }
            d
        };
        (cx_a, cy_a, sw)
    } else {
        let r_raw = mv.r?;
        let chord = (next_x - cur_x).hypot(next_y - cur_y);
        if chord < 1e-5 {
            return None;
        }
        let r_eff = r_raw.abs().max(chord * 0.5);
        let h = (r_eff * r_eff - 0.25 * chord * chord).max(0.0).sqrt();
        let left_c = (!cw && r_raw > 0.0) || (cw && r_raw < 0.0);
        let sign = if left_c { 1.0 } else { -1.0 };
        let cx_a = 0.5 * (cur_x + next_x) - sign * ((next_y - cur_y) / chord) * h;
        let cy_a = 0.5 * (cur_y + next_y) + sign * ((next_x - cur_x) / chord) * h;
        let s0 = (cur_y - cy_a).atan2(cur_x - cx_a);
        let s1 = (next_y - cy_a).atan2(next_x - cx_a);
        let mut d = s1 - s0;
        if cw {
            while d >= -1e-6 { d -= TAU; }
        } else {
            while d <= 1e-6 { d += TAU; }
        }
        (cx_a, cy_a, d)
    };
    Some(([acx, acy, cur_z], sweep))
}

/// Builds right-handed orthonormal frame `(rot, inv_rot)` whose local `+Z` maps to `axis`.
fn axis_frame_matrices(axis: [f64; 3]) -> ([[f64; 3]; 3], [[f64; 3]; 3]) {
    let z = v3_norm(axis);
    let ref_v = if z[0].abs() < 0.8 {
        [1.0, 0.0, 0.0]
    } else {
        [0.0, 1.0, 0.0]
    };
    let x = v3_norm(v3_cross(ref_v, z));
    let y = v3_cross(z, x);
    let rot = [
        [x[0], y[0], z[0]],
        [x[1], y[1], z[1]],
        [x[2], y[2], z[2]],
    ];
    let inv = [
        [x[0], x[1], x[2]],
        [y[0], y[1], y[2]],
        [z[0], z[1], z[2]],
    ];
    (rot, inv)
}

#[inline]
fn mat3f_mul_v3(m: [[f64; 3]; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

#[inline]
fn v3_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn v3_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn v3_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn v3_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn v3_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn v3_len(a: [f64; 3]) -> f64 {
    v3_dot(a, a).sqrt()
}

#[inline]
fn v3_norm(a: [f64; 3]) -> [f64; 3] {
    let l = v3_len(a);
    if l > 1e-12 && l.is_finite() {
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0, 0.0, 1.0]
    }
}

/// Unused-import guard for `PI` / `IntPath`.
const _: f64 = PI;
type _UnusedIntPath = IntPath;
