//! Pure-Rust Zero-Dependency 3D BSP/CSG Boolean Engine & Feature-Edge Extractor for 5-Axis CAD Solid Mode.
//!
//! - Exact watertight polyhedral 3D solids (`Vec<CsgPoly>`) with per-face material tags:
//!   - `0` = raw stock exterior
//!   - `1` = machined cut surface (face, pocket, profile, slot, simultaneous 5-axis)
//!   - `2` = drilled hole / bore surface
//!   - `3` = chamfer / edge-break surface
//! - Balanced BSP partitioning + AABB disjoint-face preservation so localized 5-axis cuts
//!   keep untouched stock faces completely unfragmented and run in milliseconds in WASM.
//! - Exact stock primitive builders (`block`, `cylinder`, `tube`, `dovetail_block`, `near_net_shape`)
//!   and 3+2 / simultaneous 5-axis feature subtraction builders with `+2.5mm` air-extension
//!   coplanar elimination.
//! - Sharp CAD crease-edge extraction (dihedral `dot(n1, n2) < 0.92` or `tag1 != tag2`, with
//!   T-junction filtering) and compact Base64 little-endian binary mesh encoding (`Mill5CadMesh`).

use std::collections::HashMap;
use std::f64::consts::TAU;

use serde::{Deserialize, Serialize};

use crate::compiler_mill5::work_plane_basis;
use crate::simulate::CadContour2D;
use crate::simulate_mill5::encode_voxels_bitpacked_b64;

const PLANE_EPS: f64 = 1e-5;
const MAX_BSP_DEPTH: usize = 96;
const MAX_SOLID_POLYS: usize = 18_000;
const CREASE_COS_THRESHOLD: f64 = 0.92;

pub const TAG_STOCK: u8 = 0;
pub const TAG_MACHINED: u8 = 1;
pub const TAG_HOLE: u8 = 2;
pub const TAG_CHAMFER: u8 = 3;

// ============================================================================
// SERIALIZABLE 5-AXIS CAD SOLID MESH STRUCTS
// ============================================================================

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5CadMesh {
    pub tri_count: usize,
    pub edge_count: usize,
    /// Little-endian f32 triples: 9 * tri_count floats (3 vertices * XYZ, CCW outward winding).
    pub pos_f32_b64: String,
    /// Little-endian f32 triples matching pos_f32_b64 (outward unit normal per vertex).
    pub norm_f32_b64: String,
    /// 1 byte per triangle (`tri_count` bytes): 0=stock, 1=machined, 2=bore/hole, 3=chamfer.
    pub tag_u8_b64: String,
    /// Little-endian f32 endpoint pairs: 6 * edge_count floats ([x0,y0,z0, x1,y1,z1]).
    pub edges_f32_b64: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5CadStepMesh {
    pub step_index: usize,
    pub step_title: String,
    pub after_segment: usize,
    pub mesh: Mill5CadMesh,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5CadModel {
    pub initial_mesh: Mill5CadMesh,
    pub step_meshes: Vec<Mill5CadStepMesh>,
    pub final_mesh: Mill5CadMesh,
}

// ============================================================================
// 3D VECTOR & AABB MATH
// ============================================================================

#[inline]
fn v_add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

#[inline]
fn v_sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

#[inline]
fn v_scale(a: [f64; 3], s: f64) -> [f64; 3] {
    [a[0] * s, a[1] * s, a[2] * s]
}

#[inline]
fn v_dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

#[inline]
fn v_cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

#[inline]
fn v_len2(a: [f64; 3]) -> f64 {
    v_dot(a, a)
}

#[inline]
fn v_len(a: [f64; 3]) -> f64 {
    v_len2(a).sqrt()
}

#[inline]
fn v_norm(a: [f64; 3]) -> [f64; 3] {
    let l = v_len(a);
    if l > 1e-12 {
        [a[0] / l, a[1] / l, a[2] / l]
    } else {
        [0.0, 0.0, 1.0]
    }
}

#[inline]
fn v_lerp(a: [f64; 3], b: [f64; 3], t: f64) -> [f64; 3] {
    [
        a[0] + (b[0] - a[0]) * t,
        a[1] + (b[1] - a[1]) * t,
        a[2] + (b[2] - a[2]) * t,
    ]
}

#[derive(Debug, Clone, Copy)]
pub struct BBox3 {
    pub min: [f64; 3],
    pub max: [f64; 3],
}

impl BBox3 {
    pub fn empty() -> Self {
        Self {
            min: [f64::INFINITY; 3],
            max: [f64::NEG_INFINITY; 3],
        }
    }

    #[inline]
    pub fn expand_pt(&mut self, p: [f64; 3]) {
        self.min[0] = self.min[0].min(p[0]);
        self.min[1] = self.min[1].min(p[1]);
        self.min[2] = self.min[2].min(p[2]);
        self.max[0] = self.max[0].max(p[0]);
        self.max[1] = self.max[1].max(p[1]);
        self.max[2] = self.max[2].max(p[2]);
    }

    #[inline]
    pub fn expand_box(&mut self, other: &BBox3) {
        if other.min[0].is_finite() {
            self.expand_pt(other.min);
            self.expand_pt(other.max);
        }
    }

    #[inline]
    pub fn expanded(&self, pad: f64) -> Self {
        Self {
            min: [self.min[0] - pad, self.min[1] - pad, self.min[2] - pad],
            max: [self.max[0] + pad, self.max[1] + pad, self.max[2] + pad],
        }
    }

    #[inline]
    pub fn overlaps(&self, other: &BBox3) -> bool {
        self.min[0] <= other.max[0]
            && self.max[0] >= other.min[0]
            && self.min[1] <= other.max[1]
            && self.max[1] >= other.min[1]
            && self.min[2] <= other.max[2]
            && self.max[2] >= other.min[2]
    }
}

// ============================================================================
// CORE BSP / CSG SOLID
// ============================================================================

#[derive(Debug, Clone, Copy)]
struct CsgPlane {
    normal: [f64; 3],
    w: f64,
}

#[derive(Debug, Clone)]
pub struct CsgPoly {
    pub vertices: Vec<[f64; 3]>,
    pub normal: [f64; 3],
    pub tag: u8,
}

impl CsgPoly {
    pub fn new(vertices: Vec<[f64; 3]>, tag: u8) -> Option<Self> {
        let cleaned = clean_poly_verts(vertices);
        if cleaned.len() < 3 {
            return None;
        }
        // Compute robust Newell normal
        let mut n = [0.0; 3];
        let len = cleaned.len();
        for i in 0..len {
            let a = cleaned[i];
            let b = cleaned[(i + 1) % len];
            n[0] += (a[1] - b[1]) * (a[2] + b[2]);
            n[1] += (a[2] - b[2]) * (a[0] + b[0]);
            n[2] += (a[0] - b[0]) * (a[1] + b[1]);
        }
        let mag = v_len(n);
        if mag < 1e-8 {
            return None;
        }
        Some(Self {
            vertices: cleaned,
            normal: [n[0] / mag, n[1] / mag, n[2] / mag],
            tag,
        })
    }

    #[inline]
    fn from_parts(vertices: Vec<[f64; 3]>, normal: [f64; 3], tag: u8) -> Option<Self> {
        let cleaned = clean_poly_verts(vertices);
        if cleaned.len() < 3 {
            return None;
        }
        let mut area2 = 0.0;
        let v0 = cleaned[0];
        for i in 1..(cleaned.len() - 1) {
            let c = v_cross(v_sub(cleaned[i], v0), v_sub(cleaned[i + 1], v0));
            area2 += v_dot(c, normal);
        }
        if area2.abs() < 1e-8 {
            return None;
        }
        Some(Self {
            vertices: cleaned,
            normal,
            tag,
        })
    }

    #[inline]
    fn plane(&self) -> CsgPlane {
        CsgPlane {
            normal: self.normal,
            w: v_dot(self.normal, self.vertices[0]),
        }
    }

    #[inline]
    pub fn flip(&mut self) {
        self.vertices.reverse();
        self.normal = [-self.normal[0], -self.normal[1], -self.normal[2]];
    }

    #[inline]
    fn bbox(&self) -> BBox3 {
        let mut b = BBox3::empty();
        for &v in &self.vertices {
            b.expand_pt(v);
        }
        b
    }
}

fn clean_poly_verts(verts: Vec<[f64; 3]>) -> Vec<[f64; 3]> {
    let mut out: Vec<[f64; 3]> = Vec::with_capacity(verts.len());
    for v in verts {
        if let Some(&prev) = out.last() {
            if v_len2(v_sub(v, prev)) < 1e-10 {
                continue;
            }
        }
        out.push(v);
    }
    while out.len() >= 2 && v_len2(v_sub(out[0], *out.last().unwrap())) < 1e-10 {
        out.pop();
    }
    out
}

const COPLANAR: u8 = 0;
const FRONT: u8 = 1;
const BACK: u8 = 2;
const SPANNING: u8 = 3;

#[inline]
fn classify_poly(plane: &CsgPlane, poly: &CsgPoly) -> u8 {
    let mut ptype = 0u8;
    for &v in &poly.vertices {
        let t = v_dot(plane.normal, v) - plane.w;
        if t < -PLANE_EPS {
            ptype |= BACK;
        } else if t > PLANE_EPS {
            ptype |= FRONT;
        }
        if ptype == SPANNING {
            return SPANNING;
        }
    }
    ptype
}

fn split_polygon(
    plane: &CsgPlane,
    poly: CsgPoly,
    coplanar_front: &mut Vec<CsgPoly>,
    coplanar_back: &mut Vec<CsgPoly>,
    front: &mut Vec<CsgPoly>,
    back: &mut Vec<CsgPoly>,
) {
    let n = poly.vertices.len();
    let mut ptype = 0u8;
    let mut types: [u8; 32] = [0; 32];
    let mut heap_types: Vec<u8> = Vec::new();
    let use_heap = n > 32;
    if use_heap {
        heap_types.resize(n, 0);
    }

    for (i, &v) in poly.vertices.iter().enumerate() {
        let t = v_dot(plane.normal, v) - plane.w;
        let vt = if t < -PLANE_EPS {
            BACK
        } else if t > PLANE_EPS {
            FRONT
        } else {
            COPLANAR
        };
        ptype |= vt;
        if use_heap {
            heap_types[i] = vt;
        } else {
            types[i] = vt;
        }
    }

    match ptype {
        COPLANAR => {
            if v_dot(plane.normal, poly.normal) > 0.0 {
                coplanar_front.push(poly);
            } else {
                coplanar_back.push(poly);
            }
        }
        FRONT => front.push(poly),
        BACK => back.push(poly),
        _ => {
            let mut f = Vec::with_capacity(n + 1);
            let mut b = Vec::with_capacity(n + 1);
            for i in 0..n {
                let j = (i + 1) % n;
                let ti = if use_heap { heap_types[i] } else { types[i] };
                let tj = if use_heap { heap_types[j] } else { types[j] };
                let vi = poly.vertices[i];
                let vj = poly.vertices[j];
                if ti != BACK {
                    f.push(vi);
                }
                if ti != FRONT {
                    b.push(vi);
                }
                if (ti | tj) == SPANNING {
                    let denom = v_dot(plane.normal, v_sub(vj, vi));
                    let t = if denom.abs() > 1e-12 {
                        ((plane.w - v_dot(plane.normal, vi)) / denom).clamp(0.0, 1.0)
                    } else {
                        0.5
                    };
                    let v_mid = v_lerp(vi, vj, t);
                    f.push(v_mid);
                    b.push(v_mid);
                }
            }
            if let Some(fp) = CsgPoly::from_parts(f, poly.normal, poly.tag) {
                front.push(fp);
            }
            if let Some(bp) = CsgPoly::from_parts(b, poly.normal, poly.tag) {
                back.push(bp);
            }
        }
    }
}

struct BspNode {
    plane: CsgPlane,
    front: Option<Box<BspNode>>,
    back: Option<Box<BspNode>>,
}

impl BspNode {
    fn build(polys: &[CsgPoly], depth: usize) -> Option<Box<Self>> {
        if polys.is_empty() {
            return None;
        }
        let pivot_idx = choose_pivot(polys);
        let plane = polys[pivot_idx].plane();
        if depth >= MAX_BSP_DEPTH {
            return Some(Box::new(Self {
                plane,
                front: None,
                back: None,
            }));
        }

        let mut front_list = Vec::new();
        let mut back_list = Vec::new();
        let mut coplanar_discard_f = Vec::new();
        let mut coplanar_discard_b = Vec::new();

        for (i, p) in polys.iter().enumerate() {
            if i == pivot_idx {
                continue;
            }
            split_polygon(
                &plane,
                p.clone(),
                &mut coplanar_discard_f,
                &mut coplanar_discard_b,
                &mut front_list,
                &mut back_list,
            );
            coplanar_discard_f.clear();
            coplanar_discard_b.clear();
        }

        let front = Self::build(&front_list, depth + 1);
        let back = Self::build(&back_list, depth + 1);
        Some(Box::new(Self { plane, front, back }))
    }

    fn invert(&mut self) {
        self.plane.normal = [
            -self.plane.normal[0],
            -self.plane.normal[1],
            -self.plane.normal[2],
        ];
        self.plane.w = -self.plane.w;
        if let Some(ref mut f) = self.front {
            f.invert();
        }
        if let Some(ref mut b) = self.back {
            b.invert();
        }
        std::mem::swap(&mut self.front, &mut self.back);
    }

    /// Keep parts of `polys` strictly outside (front of) this BSP solid.
    fn clip_polygons(&self, polys: Vec<CsgPoly>) -> Vec<CsgPoly> {
        if polys.is_empty() {
            return polys;
        }
        let mut front = Vec::new();
        let mut back = Vec::new();
        for p in polys {
            let mut cf = Vec::new();
            let mut cb = Vec::new();
            split_polygon(&self.plane, p, &mut cf, &mut cb, &mut front, &mut back);
            front.extend(cf);
            back.extend(cb);
        }
        if let Some(ref f) = self.front {
            front = f.clip_polygons(front);
        }
        if let Some(ref b) = self.back {
            back = b.clip_polygons(back);
        } else {
            back.clear();
        }
        front.extend(back);
        front
    }
}

fn choose_pivot(polys: &[CsgPoly]) -> usize {
    let n = polys.len();
    if n <= 8 {
        return 0;
    }
    let samples = 7usize.min(n);
    let mut best_idx = 0usize;
    let mut best_score = usize::MAX;
    let step = (n / samples).max(1);
    let check_step = (n / 24).max(1);

    for s in 0..samples {
        let idx = (s * step) % n;
        let plane = polys[idx].plane();
        let mut f = 0isize;
        let mut b = 0isize;
        let mut sp = 0usize;
        let mut k = 0usize;
        while k < n {
            match classify_poly(&plane, &polys[k]) {
                FRONT => f += 1,
                BACK => b += 1,
                SPANNING => sp += 1,
                _ => {}
            }
            k += check_step;
        }
        let score = (f - b).unsigned_abs() + 3 * sp;
        if score < best_score {
            best_score = score;
            best_idx = idx;
            if score == 0 {
                break;
            }
        }
    }
    best_idx
}

#[derive(Debug, Clone)]
pub struct CsgSolid {
    pub polys: Vec<CsgPoly>,
    pub bbox: BBox3,
}

impl CsgSolid {
    pub fn from_polys(polys: Vec<CsgPoly>) -> Self {
        let mut bbox = BBox3::empty();
        for p in &polys {
            bbox.expand_box(&p.bbox());
        }
        Self { polys, bbox }
    }

    pub fn is_empty(&self) -> bool {
        self.polys.is_empty()
    }

    pub fn transform(&mut self, origin: [f64; 3], u: [f64; 3], v: [f64; 3], w: [f64; 3]) {
        let mut bbox = BBox3::empty();
        for p in &mut self.polys {
            for pt in &mut p.vertices {
                let [lx, ly, lz] = *pt;
                let gx = origin[0] + lx * u[0] + ly * v[0] + lz * w[0];
                let gy = origin[1] + lx * u[1] + ly * v[1] + lz * w[1];
                let gz = origin[2] + lx * u[2] + ly * v[2] + lz * w[2];
                *pt = [gx, gy, gz];
                bbox.expand_pt(*pt);
            }
            let [nx, ny, nz] = p.normal;
            p.normal = v_norm([
                nx * u[0] + ny * v[0] + nz * w[0],
                nx * u[1] + ny * v[1] + nz * w[1],
                nx * u[2] + ny * v[2] + nz * w[2],
            ]);
        }
        self.bbox = bbox;
    }

    /// Boolean subtraction `self - other`, preserving untouched faces outside `other.bbox`.
    pub fn subtract(&self, other: &CsgSolid) -> CsgSolid {
        if self.polys.is_empty() || other.polys.is_empty() {
            return self.clone();
        }
        let other_bbox_eps = other.bbox.expanded(1e-3);
        if !self.bbox.overlaps(&other_bbox_eps) {
            return self.clone();
        }
        if self.polys.len() > MAX_SOLID_POLYS {
            return self.clone();
        }

        let mut untouched = Vec::with_capacity(self.polys.len());
        let mut a_affected_inv = Vec::new();

        for p in &self.polys {
            if p.bbox().overlaps(&other_bbox_eps) {
                let mut inv = p.clone();
                inv.flip();
                a_affected_inv.push(inv);
            } else {
                untouched.push(p.clone());
            }
        }

        let Some(bsp_b) = BspNode::build(&other.polys, 0) else {
            return self.clone();
        };
        let Some(mut bsp_a_inv) = BspNode::build(&self.polys, 0) else {
            return self.clone();
        };
        bsp_a_inv.invert();

        let mut a_kept = bsp_b.clip_polygons(a_affected_inv);
        for p in &mut a_kept {
            p.flip();
        }

        let mut b_kept = bsp_a_inv.clip_polygons(other.polys.clone());
        for p in &mut b_kept {
            p.flip();
        }
        b_kept = bsp_a_inv.clip_polygons(b_kept);

        let mut out = untouched;
        out.extend(a_kept);
        out.extend(b_kept);
        if out.is_empty() {
            return self.clone();
        }
        CsgSolid::from_polys(out)
    }

    /// Boolean union `self ∪ other`.
    pub fn union(&self, other: &CsgSolid) -> CsgSolid {
        if self.polys.is_empty() {
            return other.clone();
        }
        if other.polys.is_empty() {
            return self.clone();
        }
        if !self.bbox.overlaps(&other.bbox.expanded(1e-3)) {
            let mut out = self.polys.clone();
            out.extend(other.polys.iter().cloned());
            return CsgSolid::from_polys(out);
        }
        let Some(bsp_a) = BspNode::build(&self.polys, 0) else {
            return other.clone();
        };
        let Some(bsp_b) = BspNode::build(&other.polys, 0) else {
            return self.clone();
        };
        let a_out = bsp_b.clip_polygons(self.polys.clone());
        let mut b_out = bsp_a.clip_polygons(other.polys.clone());
        for p in &mut b_out {
            p.flip();
        }
        b_out = bsp_a.clip_polygons(b_out);
        for p in &mut b_out {
            p.flip();
        }
        let mut out = a_out;
        out.extend(b_out);
        CsgSolid::from_polys(out)
    }

    /// Triangulate, extract sharp CAD crease edges, and encode to compact Base64 binary `Mill5CadMesh`.
    pub fn to_cad_mesh(&self) -> Mill5CadMesh {
        self.to_cad_mesh_inner(false)
    }

    /// Triangulate with crease-preserving smooth vertex normals (averaging incident normals where
    /// `tag` matches and `dot(n1, n2) >= CREASE_COS_THRESHOLD`), so curved revolved cylinders,
    /// cones, and bores shade smoothly while 90° shoulders and milled keyway walls stay razor crisp.
    pub fn to_cad_mesh_smooth(&self) -> Mill5CadMesh {
        self.to_cad_mesh_inner(true)
    }

    /// Transform canonical centered Op 1 solid into setup-local coordinates and encode smoothly.
    pub fn to_setup_cad_mesh(&self, frame: &crate::volumetric_mill3::SetupFrame3D) -> Mill5CadMesh {
        let origin = frame.canon_to_local([0.0, 0.0, 0.0]);
        let u = v_sub(frame.canon_to_local([1.0, 0.0, 0.0]), origin);
        let v = v_sub(frame.canon_to_local([0.0, 1.0, 0.0]), origin);
        let w = v_sub(frame.canon_to_local([0.0, 0.0, 1.0]), origin);
        let mut local = self.clone();
        local.transform(origin, u, v, w);
        local.to_cad_mesh_smooth()
    }

    fn to_cad_mesh_inner(&self, smooth_normals: bool) -> Mill5CadMesh {
        let mut pos_bytes: Vec<u8> = Vec::with_capacity(self.polys.len() * 48);
        let mut norm_bytes: Vec<u8> = Vec::with_capacity(self.polys.len() * 48);
        let mut tag_bytes: Vec<u8> = Vec::with_capacity(self.polys.len() * 2);

        // Optional crease-preserving vertex normal map: VertKey -> Vec<(normal, tag)>
        let mut vert_normals: HashMap<VertKey, Vec<([f64; 3], u8)>> = if smooth_normals {
            let mut vn: HashMap<VertKey, Vec<([f64; 3], u8)>> = HashMap::with_capacity(self.polys.len() * 2);
            for poly in &self.polys {
                if poly.vertices.len() < 3 {
                    continue;
                }
                for &pt in &poly.vertices {
                    vn.entry(vert_key(pt)).or_default().push((poly.normal, poly.tag));
                }
            }
            vn
        } else {
            HashMap::new()
        };

        let mut edge_map: HashMap<(VertKey, VertKey), Vec<EdgeIncident>> = HashMap::new();
        let mut tri_count = 0usize;

        for poly in &self.polys {
            if poly.vertices.len() < 3 {
                continue;
            }
            let n = poly.normal;
            let nf = [n[0] as f32, n[1] as f32, n[2] as f32];
            let v0 = poly.vertices[0];

            // Record polygon boundary edges (NOT internal fan diagonals!) for sharp crease extraction.
            let plen = poly.vertices.len();
            for i in 0..plen {
                let pa = poly.vertices[i];
                let pb = poly.vertices[(i + 1) % plen];
                if v_len2(v_sub(pb, pa)) < 1e-8 {
                    continue;
                }
                let ka = vert_key(pa);
                let kb = vert_key(pb);
                if ka == kb {
                    continue;
                }
                let key = if ka < kb { (ka, kb) } else { (kb, ka) };
                edge_map.entry(key).or_default().push(EdgeIncident {
                    p0: pa,
                    p1: pb,
                    normal: n,
                    tag: poly.tag,
                });
            }

            // Fan-triangulate the convex polygon
            for i in 1..(plen - 1) {
                let v1 = poly.vertices[i];
                let v2 = poly.vertices[i + 1];
                let cr = v_cross(v_sub(v1, v0), v_sub(v2, v0));
                if v_len2(cr) < 1e-10 {
                    continue;
                }
                // Ensure triangle winding matches polygon outward normal
                let (a, b, c) = if v_dot(cr, n) >= 0.0 {
                    (v0, v1, v2)
                } else {
                    (v0, v2, v1)
                };
                for pt in [a, b, c] {
                    pos_bytes.extend_from_slice(&(pt[0] as f32).to_le_bytes());
                    pos_bytes.extend_from_slice(&(pt[1] as f32).to_le_bytes());
                    pos_bytes.extend_from_slice(&(pt[2] as f32).to_le_bytes());
                    let vnf = if smooth_normals {
                        if let Some(list) = vert_normals.get(&vert_key(pt)) {
                            let mut sum = [0.0f64; 3];
                            for &(mn, mtag) in list {
                                if mtag == poly.tag && v_dot(n, mn) >= CREASE_COS_THRESHOLD {
                                    sum[0] += mn[0];
                                    sum[1] += mn[1];
                                    sum[2] += mn[2];
                                }
                            }
                            let len = v_len(sum);
                            if len > 1e-9 {
                                [(sum[0] / len) as f32, (sum[1] / len) as f32, (sum[2] / len) as f32]
                            } else {
                                nf
                            }
                        } else {
                            nf
                        }
                    } else {
                        nf
                    };
                    norm_bytes.extend_from_slice(&vnf[0].to_le_bytes());
                    norm_bytes.extend_from_slice(&vnf[1].to_le_bytes());
                    norm_bytes.extend_from_slice(&vnf[2].to_le_bytes());
                }
                tag_bytes.push(poly.tag);
                tri_count += 1;
            }
        }
        let _ = &mut vert_normals;

        // Extract sharp CAD crease edges (dihedral < 0.92 OR tag boundary) + T-junction handling
        let mut crease_edges: Vec<([f64; 3], [f64; 3])> = Vec::new();
        let mut unmatched: Vec<EdgeIncident> = Vec::new();

        for (_key, incs) in edge_map {
            if incs.len() >= 2 {
                let mut is_crease = false;
                'pair: for i in 0..incs.len() {
                    for j in (i + 1)..incs.len() {
                        if incs[i].tag != incs[j].tag
                            || v_dot(incs[i].normal, incs[j].normal) < CREASE_COS_THRESHOLD
                        {
                            is_crease = true;
                            break 'pair;
                        }
                    }
                }
                if is_crease {
                    crease_edges.push((incs[0].p0, incs[0].p1));
                }
            } else if let Some(single) = incs.into_iter().next() {
                unmatched.push(single);
            }
        }

        // Resolve T-junction unmatched edges:
        // Skip any unmatched edge that is collinear and covered by a coplanar same-tag unmatched edge
        // (an internal flat-face BSP T-split), and keep genuine dihedral/tag boundary edges!
        if !unmatched.is_empty() {
            let u_len = unmatched.len();
            let mut dirs: Vec<([f64; 3], f64, BBox3)> = Vec::with_capacity(u_len);
            for e in &unmatched {
                let d = v_sub(e.p1, e.p0);
                let l = v_len(d).max(1e-9);
                let mut bb = BBox3::empty();
                bb.expand_pt(e.p0);
                bb.expand_pt(e.p1);
                dirs.push(([d[0] / l, d[1] / l, d[2] / l], l, bb.expanded(0.02)));
            }

            for i in 0..u_len {
                let ei = &unmatched[i];
                let (di, li, bbi) = dirs[i];
                let mut coplanar_flat_t = false;
                let mut shorter_crease_cover = 0.0f64;

                for j in 0..u_len {
                    if i == j {
                        continue;
                    }
                    let (dj, lj, bbj) = dirs[j];
                    if !bbi.overlaps(&bbj) {
                        continue;
                    }
                    if v_dot(di, dj).abs() < 0.998 {
                        continue;
                    }
                    let ej = &unmatched[j];
                    // Check collinearity: distance from ei.p0 to line (ej.p0, dj)
                    let diff = v_sub(ei.p0, ej.p0);
                    let proj = v_dot(diff, dj);
                    let perp = v_sub(diff, v_scale(dj, proj));
                    if v_len2(perp) > 1e-3 {
                        continue;
                    }
                    // Check 1D overlap along di
                    let s0 = v_dot(v_sub(ej.p0, ei.p0), di);
                    let s1 = v_dot(v_sub(ej.p1, ei.p0), di);
                    let ov = s0.max(s1).min(li) - s0.min(s1).max(0.0);
                    if ov <= 0.01 {
                        continue;
                    }
                    let same_side = ei.tag == ej.tag
                        && v_dot(ei.normal, ej.normal) >= CREASE_COS_THRESHOLD;
                    if same_side {
                        // Flat-face T-junction split (never emit interior flat BSP cuts)
                        coplanar_flat_t = true;
                        break;
                    } else if lj < li - 0.02 {
                        // Accumulate coverage by shorter atomic crease sub-segments on the opposite face
                        shorter_crease_cover += ov;
                    }
                }

                if !coplanar_flat_t && shorter_crease_cover < li - 0.05 {
                    crease_edges.push((ei.p0, ei.p1));
                }
            }
        }

        let edge_count = crease_edges.len();
        let mut edge_bytes: Vec<u8> = Vec::with_capacity(edge_count * 24);
        for (p0, p1) in crease_edges {
            edge_bytes.extend_from_slice(&(p0[0] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(p0[1] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(p0[2] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(p1[0] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(p1[1] as f32).to_le_bytes());
            edge_bytes.extend_from_slice(&(p1[2] as f32).to_le_bytes());
        }

        Mill5CadMesh {
            tri_count,
            edge_count,
            pos_f32_b64: encode_voxels_bitpacked_b64(&pos_bytes),
            norm_f32_b64: encode_voxels_bitpacked_b64(&norm_bytes),
            tag_u8_b64: encode_voxels_bitpacked_b64(&tag_bytes),
            edges_f32_b64: encode_voxels_bitpacked_b64(&edge_bytes),
        }
    }
}

type VertKey = (i64, i64, i64);

#[inline]
fn vert_key(p: [f64; 3]) -> VertKey {
    (
        (p[0] * 200.0).round() as i64,
        (p[1] * 200.0).round() as i64,
        (p[2] * 200.0).round() as i64,
    )
}

struct EdgeIncident {
    p0: [f64; 3],
    p1: [f64; 3],
    normal: [f64; 3],
    tag: u8,
}

// ============================================================================
// EXACT 3D STOCK PRIMITIVE BUILDERS
// ============================================================================

/// Simplify a dense uniform axial profile `(u_bins, r_bins)` into a minimal watertight 2D
/// `(u, r)` polyline that preserves crisp vertical shoulders, grooves, and tapers while
/// collapsing flat cylindrical runs so BSP CSG stays ultra-fast and artifact-free.
fn simplify_revolved_profile(u_bins: &[f64], r_bins: &[f64], length_mm: f64) -> Vec<(f64, f64)> {
    let n = u_bins.len().min(r_bins.len());
    if n == 0 || !length_mm.is_finite() || length_mm <= 1e-3 {
        return Vec::new();
    }
    if n == 1 {
        let r = r_bins[0].max(0.0);
        return vec![(0.0, r), (length_mm, r)];
    }

    // Step 1: Convert bin samples into exact polyline vertices, snapping sharp single-bin jumps
    // (`|dr| > 0.04 mm` across one bin) into crisp vertical shoulders at the bin midpoint.
    let mut raw: Vec<(f64, f64)> = Vec::with_capacity(n + 16);
    raw.push((0.0, r_bins[0].max(0.0)));
    for i in 0..(n - 1) {
        let u0 = u_bins[i].clamp(0.0, length_mm);
        let u1 = u_bins[i + 1].clamp(0.0, length_mm);
        let r0 = r_bins[i].max(0.0);
        let r1 = r_bins[i + 1].max(0.0);
        let dr = (r1 - r0).abs();
        let du = (u1 - u0).abs();
        // A steep jump (> 65° slope or step > 0.12 mm across one bin) represents a lathe shoulder
        // or groove wall; split vertically at the bin midpoint so shoulders are crisp 90° faces.
        if dr > 0.08 && (du <= 1e-6 || dr / du > 2.2) {
            let um = 0.5 * (u0 + u1);
            raw.push((um, r0));
            raw.push((um, r1));
        } else {
            raw.push((u1, r1));
        }
    }
    let last_r = r_bins[n - 1].max(0.0);
    if raw.last().map(|p| (length_mm - p.0).abs()).unwrap_or(0.0) > 1e-4 {
        raw.push((length_mm, last_r));
    }

    // Step 2: Collapse collinear / flat-run runs (tolerance 0.02 mm perpendicular deviation)
    // while keeping every vertical shoulder corner exact.
    fn dp_simplify(pts: &[(f64, f64)], tol: f64, out: &mut Vec<(f64, f64)>) {
        if pts.len() <= 2 {
            out.extend_from_slice(pts);
            return;
        }
        let a = pts[0];
        let b = pts[pts.len() - 1];
        let du = b.0 - a.0;
        let dr = b.1 - a.1;
        let len = du.hypot(dr);
        let mut max_d = -1.0f64;
        let mut max_i = 0usize;
        for (i, &p) in pts.iter().enumerate().take(pts.len() - 1).skip(1) {
            let d = if len > 1e-9 {
                ((p.0 - a.0) * dr - (p.1 - a.1) * du).abs() / len
            } else {
                (p.0 - a.0).hypot(p.1 - a.1)
            };
            if d > max_d {
                max_d = d;
                max_i = i;
            }
        }
        if max_d > tol {
            let mut left = Vec::new();
            let mut right = Vec::new();
            dp_simplify(&pts[..=max_i], tol, &mut left);
            dp_simplify(&pts[max_i..], tol, &mut right);
            out.extend_from_slice(&left);
            out.extend_from_slice(&right[1..]);
        } else {
            out.push(a);
            out.push(b);
        }
    }

    // Split around exact vertical shoulders so DP never rounds off a 90° step corner.
    let mut simplified: Vec<(f64, f64)> = Vec::with_capacity(32);
    let mut seg_start = 0usize;
    for i in 1..raw.len() {
        let is_vert = (raw[i].0 - raw[i - 1].0).abs() <= 1e-5 && (raw[i].1 - raw[i - 1].1).abs() > 0.02;
        if is_vert {
            let mut chunk = Vec::new();
            dp_simplify(&raw[seg_start..i], 0.02, &mut chunk);
            for p in chunk {
                if simplified.last().map_or(true, |q| (q.0 - p.0).abs() > 1e-5 || (q.1 - p.1).abs() > 1e-5) {
                    simplified.push(p);
                }
            }
            simplified.push(raw[i]);
            seg_start = i;
        }
    }
    let mut tail = Vec::new();
    dp_simplify(&raw[seg_start..], 0.02, &mut tail);
    for p in tail {
        if simplified.last().map_or(true, |q| (q.0 - p.0).abs() > 1e-5 || (q.1 - p.1).abs() > 1e-5) {
            simplified.push(p);
        }
    }
    simplified
}

/// Build an exact watertight smooth revolved 3D `CsgSolid` from a `RevolvedBlankSpec` (stepped
/// cylinders, tapers, grooves, chamfers, and optional inner through/blind bores) in canonical
/// centered Op 1 coordinates (`[-length_mm/2 .. +length_mm/2]` along `spec.axis`).
pub fn revolved_blank_solid(
    spec: &crate::turning_geom::RevolvedBlankSpec,
    segs: usize,
    tag: u8,
) -> CsgSolid {
    let n_seg = segs.clamp(16, 72);
    let len = spec.length_mm;
    if !len.is_finite() || len <= 1e-3 || spec.u_bins.is_empty() || spec.od_r.is_empty() {
        return CsgSolid::from_polys(Vec::new());
    }
    let od_pts = simplify_revolved_profile(&spec.u_bins, &spec.od_r, len);
    if od_pts.len() < 2 {
        return CsgSolid::from_polys(Vec::new());
    }

    // Right-handed orthonormal basis (e1, e2, eu) with e1 × e2 = eu matching `VolumetricBlock3D::new_revolved`.
    let (e1, e2, eu) = match spec.axis {
        'y' => ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        'z' => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
        _ => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
    };
    let half_l = len * 0.5;
    let cos_sin: Vec<(f64, f64)> = (0..n_seg)
        .map(|k| {
            let a = TAU * (k as f64) / (n_seg as f64);
            (a.cos(), a.sin())
        })
        .collect();
    let pt = |u: f64, r: f64, k: usize| -> [f64; 3] {
        let (c, s) = cos_sin[k % n_seg];
        let ax = u - half_l;
        [
            ax * eu[0] + r * (c * e1[0] + s * e2[0]),
            ax * eu[1] + r * (c * e1[1] + s * e2[1]),
            ax * eu[2] + r * (c * e1[2] + s * e2[2]),
        ]
    };

    // Trim leading/trailing zero-radius air bins if any
    let first_nz = od_pts.iter().position(|p| p.1 > 0.05).unwrap_or(0);
    let last_nz = od_pts.iter().rposition(|p| p.1 > 0.05).unwrap_or(od_pts.len() - 1);
    if last_nz <= first_nz {
        return CsgSolid::from_polys(Vec::new());
    }
    let od = &od_pts[first_nz..=last_nz];
    let u_start = od[0].0;
    let u_end = od[od.len() - 1].0;
    if u_end <= u_start + 1e-4 {
        return CsgSolid::from_polys(Vec::new());
    }

    let mut polys: Vec<CsgPoly> = Vec::with_capacity(od.len() * n_seg + 4);

    // Outer revolved surface (cylindrical, conical, and vertical shoulder annuli)
    for w in od.windows(2) {
        let (u0, r0) = w[0];
        let (u1, r1) = w[1];
        let du = (u1 - u0).abs();
        let dr = (r1 - r0).abs();
        if du < 1e-5 && dr < 1e-4 {
            continue;
        }
        if r0 <= 1e-4 && r1 <= 1e-4 {
            continue;
        }
        for k in 0..n_seg {
            let kn = (k + 1) % n_seg;
            if r0 <= 1e-4 {
                if let Some(p) = CsgPoly::new(vec![pt(u0, 0.0, k), pt(u1, r1, kn), pt(u1, r1, k)], tag) {
                    polys.push(p);
                }
            } else if r1 <= 1e-4 {
                if let Some(p) = CsgPoly::new(vec![pt(u0, r0, k), pt(u0, r0, kn), pt(u1, 0.0, k)], tag) {
                    polys.push(p);
                }
            } else if let Some(p) = CsgPoly::new(
                vec![pt(u0, r0, k), pt(u0, r0, kn), pt(u1, r1, kn), pt(u1, r1, k)],
                tag,
            ) {
                polys.push(p);
            }
        }
    }

    // Start cap at u_start (normal -eu) and end cap at u_end (normal +eu)
    let r_start = od[0].1;
    if r_start > 1e-4 {
        let cap: Vec<[f64; 3]> = (0..n_seg).rev().map(|k| pt(u_start, r_start, k)).collect();
        if let Some(p) = CsgPoly::new(cap, tag) {
            polys.push(p);
        }
    }
    let r_end = od[od.len() - 1].1;
    if r_end > 1e-4 {
        let cap: Vec<[f64; 3]> = (0..n_seg).map(|k| pt(u_end, r_end, k)).collect();
        if let Some(p) = CsgPoly::new(cap, tag) {
            polys.push(p);
        }
    }

    let mut solid = CsgSolid::from_polys(polys);

    // Optional inner bore subtraction (through-bores, stepped bores, and blind centre bores).
    let max_id = spec.id_r.iter().copied().fold(0.0f64, f64::max);
    if max_id > 0.1 && spec.id_r.len() == spec.u_bins.len() {
        let id_pts = simplify_revolved_profile(&spec.u_bins, &spec.id_r, len);
        // Extract contiguous positive-radius bore intervals and subtract each cleanly via CSG.
        let mut idx = 0usize;
        while idx < id_pts.len() {
            if id_pts[idx].1 <= 0.05 {
                idx += 1;
                continue;
            }
            let start = idx;
            while idx < id_pts.len() && id_pts[idx].1 > 0.05 {
                idx += 1;
            }
            let seg = &id_pts[start..idx];
            if seg.len() >= 2 {
                let b_u0 = if seg[0].0 <= u_start + 0.25 { seg[0].0 - 1.5 } else { seg[0].0 };
                let b_u1 = if seg[seg.len() - 1].0 >= u_end - 0.25 {
                    seg[seg.len() - 1].0 + 1.5
                } else {
                    seg[seg.len() - 1].0
                };
                if b_u1 > b_u0 + 0.05 {
                    let mut b_pts = seg.to_vec();
                    b_pts[0].0 = b_u0;
                    let last = b_pts.len() - 1;
                    b_pts[last].0 = b_u1;
                    let mut b_polys: Vec<CsgPoly> = Vec::with_capacity(b_pts.len() * n_seg + 4);
                    for w in b_pts.windows(2) {
                        let (bu0, br0) = w[0];
                        let (bu1, br1) = w[1];
                        if (bu1 - bu0).abs() < 1e-5 && (br1 - br0).abs() < 1e-4 {
                            continue;
                        }
                        for k in 0..n_seg {
                            let kn = (k + 1) % n_seg;
                            if let Some(p) = CsgPoly::new(
                                vec![pt(bu0, br0, k), pt(bu0, br0, kn), pt(bu1, br1, kn), pt(bu1, br1, k)],
                                tag,
                            ) {
                                b_polys.push(p);
                            }
                        }
                    }
                    let cap0: Vec<[f64; 3]> = (0..n_seg).rev().map(|k| pt(b_u0, b_pts[0].1, k)).collect();
                    if let Some(p) = CsgPoly::new(cap0, tag) {
                        b_polys.push(p);
                    }
                    let cap1: Vec<[f64; 3]> = (0..n_seg).map(|k| pt(b_u1, b_pts[last].1, k)).collect();
                    if let Some(p) = CsgPoly::new(cap1, tag) {
                        b_polys.push(p);
                    }
                    let bore_solid = CsgSolid::from_polys(b_polys);
                    if !bore_solid.is_empty() {
                        solid = solid.subtract(&bore_solid);
                    }
                }
            }
        }
    }

    solid
}

/// Coalesce progressive Z-level CAD events within a single 3-axis milling step so repeated
/// identical contours (`Pocket`, `FlatCut`, `Face`) are subtracted once at their deepest Z-level,
/// preventing coplanar BSP wall seams and keeping CSG blazing fast in WASM.
pub fn coalesce_mill3_step_cad_events(
    events: &[crate::simulate::CadMillEvent],
) -> Vec<crate::simulate::CadMillEvent> {
    use crate::simulate::CadMillEvent;
    let mut out: Vec<CadMillEvent> = Vec::with_capacity(events.len());
    for ev in events {
        match ev {
            CadMillEvent::Face { z_new, .. } => {
                if let Some(CadMillEvent::Face { z_new: prev_z, .. }) = out.last_mut() {
                    *prev_z = prev_z.min(*z_new);
                    continue;
                }
                out.push(ev.clone());
            }
            CadMillEvent::Pocket {
                boundary,
                islands,
                z_top,
                z_bottom,
                wall_alw,
                floor_alw,
                ..
            } => {
                if let Some(CadMillEvent::Pocket {
                    boundary: pb,
                    islands: pi,
                    z_top: ptop,
                    z_bottom: pbot,
                    wall_alw: pwa,
                    floor_alw: pfa,
                    ..
                }) = out.iter_mut().rev().find(|e| matches!(e, CadMillEvent::Pocket { .. }))
                {
                    if pb == boundary
                        && pi == islands
                        && (*pwa - *wall_alw).abs() < 1e-4
                        && (*pfa - *floor_alw).abs() < 1e-4
                    {
                        *ptop = ptop.max(*z_top);
                        *pbot = pbot.min(*z_bottom);
                        continue;
                    }
                }
                out.push(ev.clone());
            }
            CadMillEvent::FlatCut {
                x_min,
                x_max,
                y_plane,
                z_top,
                z_bottom,
                ..
            } => {
                if let Some(CadMillEvent::FlatCut {
                    x_min: px0,
                    x_max: px1,
                    y_plane: py,
                    z_top: ptop,
                    z_bottom: pbot,
                    ..
                }) = out.iter_mut().rev().find(|e| matches!(e, CadMillEvent::FlatCut { .. }))
                {
                    if (*px0 - *x_min).abs() < 0.05
                        && (*px1 - *x_max).abs() < 0.05
                        && (*py - *y_plane).abs() < 0.05
                    {
                        *ptop = ptop.max(*z_top);
                        *pbot = pbot.min(*z_bottom);
                        continue;
                    }
                }
                out.push(ev.clone());
            }
            _ => out.push(ev.clone()),
        }
    }
    out
}

/// Subtract a 3-axis milling `CadMillEvent` (in setup-local coordinates) from a canonical centered
/// Op 1 `CsgSolid` using `SetupFrame3D`, extending air clearance above `local_stock_top_z` so
/// vertical milling cuts cleanly break through curved cylindrical tops with zero roof slivers.
pub fn apply_mill3_cad_event(
    solid: &CsgSolid,
    frame: &crate::volumetric_mill3::SetupFrame3D,
    ev: &crate::simulate::CadMillEvent,
    local_stock_top_z: f64,
) -> CsgSolid {
    use crate::simulate::CadMillEvent;
    let origin = frame.local_to_canon([0.0, 0.0, 0.0]);
    let plane_u = v_sub(frame.local_to_canon([1.0, 0.0, 0.0]), origin);
    let plane_v = v_sub(frame.local_to_canon([0.0, 1.0, 0.0]), origin);
    let plane_w = v_sub(frame.local_to_canon([0.0, 0.0, 1.0]), origin);

    let event = match ev {
        CadMillEvent::Face { z_new, .. } => Cad5FeatureEvent::Face { z_new: *z_new },
        CadMillEvent::Pocket {
            boundary,
            islands,
            z_top,
            z_bottom,
            wall_alw,
            floor_alw,
            ..
        } => Cad5FeatureEvent::Pocket {
            boundary: boundary.clone(),
            islands: islands.clone(),
            z_top: z_top.max(local_stock_top_z),
            z_bottom: *z_bottom,
            wall_alw: *wall_alw,
            floor_alw: *floor_alw,
        },
        CadMillEvent::OuterProfile {
            contour,
            z_top,
            z_bottom,
            wall_alw,
            ..
        } => Cad5FeatureEvent::OuterProfile {
            contour: contour.clone(),
            z_top: z_top.max(local_stock_top_z),
            z_bottom: *z_bottom,
            wall_alw: *wall_alw,
        },
        CadMillEvent::Hole {
            x,
            y,
            z_top,
            depth,
            dia,
            hole_kind,
            tip_angle_deg,
            ..
        } => {
            let lifted_top = z_top.max(local_stock_top_z);
            let extra = (lifted_top - *z_top).max(0.0);
            Cad5FeatureEvent::Hole {
                x: *x,
                y: *y,
                z_top: lifted_top,
                depth: *depth + extra,
                dia: *dia,
                hole_kind: hole_kind.clone(),
                tip_angle_deg: *tip_angle_deg,
            }
        }
        CadMillEvent::EdgeBreak {
            contour,
            side,
            z_face,
            size,
            ..
        } => Cad5FeatureEvent::EdgeBreak {
            contour: contour.clone(),
            side: side.clone(),
            z_face: *z_face,
            size: *size,
        },
        CadMillEvent::FlatCut {
            x_min,
            x_max,
            y_plane,
            z_top,
            z_bottom,
            ..
        } => Cad5FeatureEvent::FlatCut {
            x_min: *x_min,
            x_max: *x_max,
            y_plane: *y_plane,
            z_top: z_top.max(local_stock_top_z),
            z_bottom: *z_bottom,
        },
    };

    let cad5 = Cad5Event {
        origin,
        plane_u,
        plane_v,
        plane_w,
        event,
    };
    apply_cad5_event(solid, &cad5)
}

/// Swept 3-axis cutting pass recorded when a milling step carves into a revolved blank
/// without emitting an analytical `CadMillEvent` (e.g. `raw_toolpath`, `sampled_surface`,
/// `level_rough`, `t_slot`, or partial-side profiles).
#[derive(Debug, Clone, Copy)]
pub struct Mill3SweptCut {
    pub from_xy: [f64; 2],
    pub to_xy: [f64; 2],
    pub z_bottom: f64,
    pub tool_r: f64,
    pub tag: u8,
}

fn dist_pt_to_seg_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2]) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len_sq = dx * dx + dy * dy;
    if len_sq < 1e-10 {
        return (p[0] - a[0]).hypot(p[1] - a[1]);
    }
    let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len_sq).clamp(0.0, 1.0);
    let qx = a[0] + dx * t;
    let qy = a[1] + dy * t;
    (p[0] - qx).hypot(p[1] - qy)
}

fn obround_capsule_ccw_pts(a: [f64; 2], b: [f64; 2], r: f64, half_segs: usize) -> Vec<[f64; 2]> {
    let r = r.max(0.15);
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let len = dx.hypot(dy);
    if len < 0.05 {
        let segs = (half_segs * 2).max(12);
        return (0..segs)
            .map(|i| {
                let ang = TAU * (i as f64) / (segs as f64);
                [a[0] + r * ang.cos(), a[1] + r * ang.sin()]
            })
            .collect();
    }
    let ang = dy.atan2(dx);
    let half_segs = half_segs.max(4);
    let mut pts: Vec<[f64; 2]> = Vec::with_capacity(2 * (half_segs + 1));
    let mut push_pt = |x: f64, y: f64| {
        if let Some(&prev) = pts.last() {
            if (prev[0] - x).hypot(prev[1] - y) < 1e-4 {
                return;
            }
        }
        pts.push([x, y]);
    };
    for k in 0..=half_segs {
        let theta = (ang - std::f64::consts::FRAC_PI_2)
            + std::f64::consts::PI * (k as f64) / (half_segs as f64);
        push_pt(b[0] + r * theta.cos(), b[1] + r * theta.sin());
    }
    for k in 0..=half_segs {
        let theta = (ang + std::f64::consts::FRAC_PI_2)
            + std::f64::consts::PI * (k as f64) / (half_segs as f64);
        push_pt(a[0] + r * theta.cos(), a[1] + r * theta.sin());
    }
    if pts.len() >= 2 {
        let first = pts[0];
        let last = *pts.last().unwrap();
        if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-4 {
            pts.pop();
        }
    }
    pts
}

/// Coalesce repeated Z-stepdown, bidirectional zigzag, collinear, and redundant plunge cuts
/// into a minimal list of full-depth swept XY capsules.
pub fn coalesce_mill3_swept_cuts(cuts: &[Mill3SweptCut]) -> Vec<Mill3SweptCut> {
    let q = |v: f64| -> i64 { (v * 50.0).round() as i64 };
    let mut map: HashMap<(i64, i64, i64, i64, i64, u8), Mill3SweptCut> = HashMap::new();
    let mut order: Vec<(i64, i64, i64, i64, i64, u8)> = Vec::new();

    for &c in cuts {
        if !c.z_bottom.is_finite() || !c.tool_r.is_finite() || c.tool_r < 0.05 {
            continue;
        }
        let qa = (q(c.from_xy[0]), q(c.from_xy[1]));
        let qb = (q(c.to_xy[0]), q(c.to_xy[1]));
        let (p0, p1, k0, k1) = if qa <= qb {
            (c.from_xy, c.to_xy, qa, qb)
        } else {
            (c.to_xy, c.from_xy, qb, qa)
        };
        let key = (k0.0, k0.1, k1.0, k1.1, q(c.tool_r), c.tag);
        if let Some(existing) = map.get_mut(&key) {
            existing.z_bottom = existing.z_bottom.min(c.z_bottom);
        } else {
            order.push(key);
            map.insert(
                key,
                Mill3SweptCut {
                    from_xy: p0,
                    to_xy: p1,
                    z_bottom: c.z_bottom,
                    tool_r: c.tool_r,
                    tag: c.tag,
                },
            );
        }
    }

    let mut segs: Vec<Mill3SweptCut> = Vec::new();
    let mut disks: Vec<Mill3SweptCut> = Vec::new();
    for key in order {
        if let Some(c) = map.remove(&key) {
            let len = (c.to_xy[0] - c.from_xy[0]).hypot(c.to_xy[1] - c.from_xy[1]);
            if len < 0.05 {
                disks.push(c);
            } else {
                segs.push(c);
            }
        }
    }

    // Merge collinear touching or overlapping segments sharing tool radius, tag, and depth.
    let mut merged = true;
    while merged {
        merged = false;
        'outer: for i in 0..segs.len() {
            let a = segs[i];
            let dx1 = a.to_xy[0] - a.from_xy[0];
            let dy1 = a.to_xy[1] - a.from_xy[1];
            let len1 = dx1.hypot(dy1);
            if len1 < 1e-4 {
                continue;
            }
            let ux = dx1 / len1;
            let uy = dy1 / len1;
            for j in (i + 1)..segs.len() {
                let b = segs[j];
                if a.tag != b.tag
                    || (a.tool_r - b.tool_r).abs() > 0.02
                    || (a.z_bottom - b.z_bottom).abs() > 0.05
                {
                    continue;
                }
                let dx2 = b.to_xy[0] - b.from_xy[0];
                let dy2 = b.to_xy[1] - b.from_xy[1];
                let len2 = dx2.hypot(dy2);
                if len2 < 1e-4 {
                    continue;
                }
                let cross_dir = ((dx1 * dy2 - dy1 * dx2) / (len1 * len2)).abs();
                if cross_dir > 1e-3 {
                    continue;
                }
                let perp_b0 = ((b.from_xy[0] - a.from_xy[0]) * uy
                    - (b.from_xy[1] - a.from_xy[1]) * ux)
                    .abs();
                let perp_b1 = ((b.to_xy[0] - a.from_xy[0]) * uy
                    - (b.to_xy[1] - a.from_xy[1]) * ux)
                    .abs();
                if perp_b0 > 0.03 || perp_b1 > 0.03 {
                    continue;
                }
                let t0 = (b.from_xy[0] - a.from_xy[0]) * ux + (b.from_xy[1] - a.from_xy[1]) * uy;
                let t1 = (b.to_xy[0] - a.from_xy[0]) * ux + (b.to_xy[1] - a.from_xy[1]) * uy;
                let b_lo = t0.min(t1);
                let b_hi = t0.max(t1);
                if b_lo <= len1 + 0.05 && b_hi >= -0.05 {
                    let lo = 0.0_f64.min(b_lo);
                    let hi = len1.max(b_hi);
                    segs[i].from_xy = [a.from_xy[0] + ux * lo, a.from_xy[1] + uy * lo];
                    segs[i].to_xy = [a.from_xy[0] + ux * hi, a.from_xy[1] + uy * hi];
                    segs[i].z_bottom = a.z_bottom.min(b.z_bottom);
                    segs.remove(j);
                    merged = true;
                    break 'outer;
                }
            }
        }
    }

    // Drop plunge disks already fully contained inside a swept line capsule at equal or deeper Z.
    let mut out = segs;
    for d in disks {
        let covered = out.iter().any(|s| {
            s.z_bottom <= d.z_bottom + 0.05
                && s.tool_r >= d.tool_r - 0.05
                && dist_pt_to_seg_2d(d.from_xy, s.from_xy, s.to_xy)
                    <= (s.tool_r - d.tool_r).max(0.0) + 0.05
        });
        if !covered {
            out.push(d);
        }
    }
    out
}

/// Subtract coalesced swept 3-axis cutting passes from a revolved `CsgSolid` so operations
/// without analytical `CadMillEvent`s (such as `raw_toolpath`, `sampled_surface`, `level_rough`,
/// or partial-side profiles) preserve smooth turned cylinders instead of falling back to voxels.
pub fn apply_mill3_swept_cuts(
    solid: &CsgSolid,
    frame: &crate::volumetric_mill3::SetupFrame3D,
    cuts: &[Mill3SweptCut],
    local_stock_top_z: f64,
) -> Option<CsgSolid> {
    const MAX_SWEPT_PRISMS_PER_STEP: usize = 64;
    let coalesced = coalesce_mill3_swept_cuts(cuts);
    if coalesced.is_empty() || coalesced.len() > MAX_SWEPT_PRISMS_PER_STEP {
        return None;
    }

    let origin = frame.local_to_canon([0.0, 0.0, 0.0]);
    let plane_u = v_sub(frame.local_to_canon([1.0, 0.0, 0.0]), origin);
    let plane_v = v_sub(frame.local_to_canon([0.0, 1.0, 0.0]), origin);
    let plane_w = v_sub(frame.local_to_canon([0.0, 0.0, 1.0]), origin);
    let z_air = local_stock_top_z + 2.5;

    let mut cur = solid.clone();
    for c in &coalesced {
        if z_air <= c.z_bottom + 1e-3 {
            continue;
        }
        let pts = obround_capsule_ccw_pts(c.from_xy, c.to_xy, c.tool_r, 8);
        let mut prism = extrude_ccw_prism(&pts, c.z_bottom, z_air, c.tag);
        if prism.is_empty() {
            continue;
        }
        prism.transform(origin, plane_u, plane_v, plane_w);
        cur = cur.subtract(&prism);
        if cur.is_empty() {
            return None;
        }
    }
    Some(cur)
}

pub fn box_solid(min: [f64; 3], max: [f64; 3], tag: u8) -> CsgSolid {
    let [x0, y0, z0] = min;
    let [x1, y1, z1] = max;
    let faces = [
        // -Z
        vec![[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]],
        // +Z
        vec![[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
        // -Y
        vec![[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
        // +Y
        vec![[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]],
        // -X
        vec![[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]],
        // +X
        vec![[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
    ];
    let polys = faces
        .into_iter()
        .filter_map(|v| CsgPoly::new(v, tag))
        .collect();
    CsgSolid::from_polys(polys)
}

fn axis_basis(axis: char) -> ([f64; 3], [f64; 3], [f64; 3]) {
    match axis {
        'x' => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]),
        'y' => ([0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        _ => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
    }
}

pub fn cylinder_solid(
    center: [f64; 3],
    axis: char,
    radius: f64,
    len: f64,
    segs: usize,
    tag: u8,
) -> CsgSolid {
    let segs = segs.max(8);
    let r = radius.max(0.2);
    let half_l = (len * 0.5).max(0.2);
    let (u, v, w) = axis_basis(axis);

    let mut bot_ring = Vec::with_capacity(segs);
    let mut top_ring = Vec::with_capacity(segs);
    for i in 0..segs {
        let ang = TAU * (i as f64) / (segs as f64);
        let (sa, ca) = ang.sin_cos();
        let rad_v = v_add(v_scale(u, r * ca), v_scale(v, r * sa));
        bot_ring.push(v_add(center, v_sub(rad_v, v_scale(w, half_l))));
        top_ring.push(v_add(center, v_add(rad_v, v_scale(w, half_l))));
    }

    let mut polys = Vec::with_capacity(segs + 2);
    // Top cap (+w)
    if let Some(p) = CsgPoly::new(top_ring.clone(), tag) {
        polys.push(p);
    }
    // Bottom cap (-w)
    let mut bot_rev = bot_ring.clone();
    bot_rev.reverse();
    if let Some(p) = CsgPoly::new(bot_rev, tag) {
        polys.push(p);
    }
    // Side quads
    for i in 0..segs {
        let j = (i + 1) % segs;
        if let Some(p) = CsgPoly::new(vec![bot_ring[i], bot_ring[j], top_ring[j], top_ring[i]], tag) {
            polys.push(p);
        }
    }
    CsgSolid::from_polys(polys)
}

/// Direct watertight annular hollow-tube mesh (zero internal BSP split overhead).
pub fn tube_solid(
    center: [f64; 3],
    axis: char,
    r_out: f64,
    r_in: f64,
    len: f64,
    segs: usize,
    tag: u8,
) -> CsgSolid {
    if r_in <= 0.1 || r_in >= r_out - 0.1 {
        return cylinder_solid(center, axis, r_out, len, segs, tag);
    }
    let segs = segs.max(12);
    let half_l = (len * 0.5).max(0.2);
    let (u, v, w) = axis_basis(axis);

    let mut bot_out = Vec::with_capacity(segs);
    let mut top_out = Vec::with_capacity(segs);
    let mut bot_in = Vec::with_capacity(segs);
    let mut top_in = Vec::with_capacity(segs);

    for i in 0..segs {
        let ang = TAU * (i as f64) / (segs as f64);
        let (sa, ca) = ang.sin_cos();
        let dir = v_add(v_scale(u, ca), v_scale(v, sa));
        let ro = v_scale(dir, r_out);
        let ri = v_scale(dir, r_in);
        bot_out.push(v_add(center, v_sub(ro, v_scale(w, half_l))));
        top_out.push(v_add(center, v_add(ro, v_scale(w, half_l))));
        bot_in.push(v_add(center, v_sub(ri, v_scale(w, half_l))));
        top_in.push(v_add(center, v_add(ri, v_scale(w, half_l))));
    }

    let mut polys = Vec::with_capacity(segs * 4);
    for i in 0..segs {
        let j = (i + 1) % segs;
        // Outer wall (+radial)
        if let Some(p) = CsgPoly::new(vec![bot_out[i], bot_out[j], top_out[j], top_out[i]], tag) {
            polys.push(p);
        }
        // Inner bore wall (-radial)
        if let Some(p) = CsgPoly::new(vec![bot_in[j], bot_in[i], top_in[i], top_in[j]], tag) {
            polys.push(p);
        }
        // Top annular ring (+w)
        if let Some(p) = CsgPoly::new(vec![top_in[i], top_out[i], top_out[j], top_in[j]], tag) {
            polys.push(p);
        }
        // Bottom annular ring (-w)
        if let Some(p) = CsgPoly::new(vec![bot_out[i], bot_in[i], bot_in[j], bot_out[j]], tag) {
            polys.push(p);
        }
    }
    CsgSolid::from_polys(polys)
}

/// Exact watertight 12-face dovetail block solid (upper rectangular block + tapered bottom dovetail tongue).
pub fn dovetail_block_solid(
    min: [f64; 3],
    max: [f64; 3],
    dovetail_height: f64,
    dovetail_angle_deg: f64,
    dovetail_neck_half_y: f64,
    tag: u8,
) -> CsgSolid {
    let [x0, y0, z0] = min;
    let [x1, y1, z1] = max;
    let sz = z1 - z0;
    let dt_h = dovetail_height.clamp(1.0, (sz * 0.45).max(1.0));
    let hy = 0.5 * (y1 - y0);
    let y_mid = 0.5 * (y0 + y1);
    let z_neck = z0 + dt_h;
    let tan_a = dovetail_angle_deg.clamp(25.0, 75.0).to_radians().tan();
    let y_neck = dovetail_neck_half_y.clamp(hy * 0.25, (hy - 1.0).max(hy * 0.25));
    let y_bot = (y_neck + dt_h / tan_a).min((hy - 0.8).max(y_neck + 0.5));

    // YZ profile vertices (CCW when viewed from +X)
    let prof: [(f64, f64); 8] = [
        (y_mid - y_bot, z0),
        (y_mid + y_bot, z0),
        (y_mid + y_neck, z_neck),
        (y_mid + hy, z_neck),
        (y_mid + hy, z1),
        (y_mid - hy, z1),
        (y_mid - hy, z_neck),
        (y_mid - y_neck, z_neck),
    ];

    let mut polys = Vec::with_capacity(12);

    // 8 extruded side quads around perimeter (outward normal)
    for i in 0..8 {
        let (ya, za) = prof[i];
        let (yb, zb) = prof[(i + 1) % 8];
        if (yb - ya).hypot(zb - za) < 1e-6 {
            continue;
        }
        if let Some(p) = CsgPoly::new(
            vec![[x0, ya, za], [x0, yb, zb], [x1, yb, zb], [x1, ya, za]],
            tag,
        ) {
            polys.push(p);
        }
    }

    // +X end cap (split into 2 exact convex quads: upper rectangle + lower dovetail trapezoid)
    let px_top = vec![
        [x1, y_mid - hy, z_neck],
        [x1, y_mid + hy, z_neck],
        [x1, y_mid + hy, z1],
        [x1, y_mid - hy, z1],
    ];
    let px_bot = vec![
        [x1, y_mid - y_bot, z0],
        [x1, y_mid + y_bot, z0],
        [x1, y_mid + y_neck, z_neck],
        [x1, y_mid - y_neck, z_neck],
    ];
    // -X end cap (reversed winding -> normal -X)
    let mx_top = vec![
        [x0, y_mid - hy, z1],
        [x0, y_mid + hy, z1],
        [x0, y_mid + hy, z_neck],
        [x0, y_mid - hy, z_neck],
    ];
    let mx_bot = vec![
        [x0, y_mid - y_neck, z_neck],
        [x0, y_mid + y_neck, z_neck],
        [x0, y_mid + y_bot, z0],
        [x0, y_mid - y_bot, z0],
    ];

    for q in [px_top, px_bot, mx_top, mx_bot] {
        if let Some(p) = CsgPoly::new(q, tag) {
            polys.push(p);
        }
    }

    CsgSolid::from_polys(polys)
}

// ============================================================================
// 2D CONTOUR POLYGONIZATION, EAR-CLIPPING & EXTRUSION
// ============================================================================

fn contour_to_ccw_pts(c: &CadContour2D, offset_out: f64) -> Vec<[f64; 2]> {
    let mut pts = match c {
        CadContour2D::Rect {
            cx,
            cy,
            w,
            h,
            corner_rad,
        } => {
            let ww = (*w + 2.0 * offset_out).max(0.4);
            let hh = (*h + 2.0 * offset_out).max(0.4);
            let hw = ww * 0.5;
            let hh2 = hh * 0.5;
            let cr = (*corner_rad + offset_out).clamp(0.0, hw.min(hh2) - 0.05);
            if cr < 0.08 {
                vec![
                    [cx - hw, cy - hh2],
                    [cx + hw, cy - hh2],
                    [cx + hw, cy + hh2],
                    [cx - hw, cy + hh2],
                ]
            } else {
                let mut out = Vec::with_capacity(20);
                let arc_segs = 4usize;
                let corners = [
                    (cx + hw - cr, cy - hh2 + cr, -std::f64::consts::FRAC_PI_2, 0.0),
                    (cx + hw - cr, cy + hh2 - cr, 0.0, std::f64::consts::FRAC_PI_2),
                    (cx - hw + cr, cy + hh2 - cr, std::f64::consts::FRAC_PI_2, std::f64::consts::PI),
                    (cx - hw + cr, cy - hh2 + cr, std::f64::consts::PI, 1.5 * std::f64::consts::PI),
                ];
                for &(acx, acy, a0, a1) in &corners {
                    for k in 0..=arc_segs {
                        let a = a0 + (a1 - a0) * (k as f64) / (arc_segs as f64);
                        out.push([acx + cr * a.cos(), acy + cr * a.sin()]);
                    }
                }
                out
            }
        }
        CadContour2D::Circle { cx, cy, dia } => {
            let r = (*dia * 0.5 + offset_out).max(0.2);
            let segs = 24usize;
            (0..segs)
                .map(|i| {
                    let a = TAU * (i as f64) / (segs as f64);
                    [cx + r * a.cos(), cy + r * a.sin()]
                })
                .collect()
        }
        CadContour2D::Polygon { pts } => {
            let mut clean = clean_pts_2d(pts);
            if signed_area_2d(&clean) < 0.0 {
                clean.reverse();
            }
            if offset_out.abs() > 1e-4 && clean.len() >= 3 {
                offset_polygon_ccw(&clean, offset_out)
            } else {
                clean
            }
        }
    };

    pts = clean_pts_2d(&pts);
    if signed_area_2d(&pts) < 0.0 {
        pts.reverse();
    }
    pts
}

fn clean_pts_2d(pts: &[[f64; 2]]) -> Vec<[f64; 2]> {
    let mut out: Vec<[f64; 2]> = Vec::with_capacity(pts.len());
    for &p in pts {
        if let Some(&prev) = out.last() {
            if (p[0] - prev[0]).hypot(p[1] - prev[1]) < 1e-4 {
                continue;
            }
        }
        out.push(p);
    }
    while out.len() >= 2 {
        let first = out[0];
        let last = *out.last().unwrap();
        if (first[0] - last[0]).hypot(first[1] - last[1]) < 1e-4 {
            out.pop();
        } else {
            break;
        }
    }
    out
}

fn signed_area_2d(pts: &[[f64; 2]]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut s = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        s += a[0] * b[1] - b[0] * a[1];
    }
    0.5 * s
}

fn offset_polygon_ccw(pts: &[[f64; 2]], d: f64) -> Vec<[f64; 2]> {
    let n = pts.len();
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let cur = pts[i];
        let next = pts[(i + 1) % n];
        let e1 = [cur[0] - prev[0], cur[1] - prev[1]];
        let e2 = [next[0] - cur[0], next[1] - cur[1]];
        let l1 = e1[0].hypot(e1[1]).max(1e-9);
        let l2 = e2[0].hypot(e2[1]).max(1e-9);
        // Outward normals for CCW polygon: (ey, -ex)
        let n1 = [e1[1] / l1, -e1[0] / l1];
        let n2 = [e2[1] / l2, -e2[0] / l2];
        let bx = n1[0] + n2[0];
        let by = n1[1] + n2[1];
        let bl = bx.hypot(by);
        if bl < 1e-6 {
            out.push([cur[0] + n1[0] * d, cur[1] + n1[1] * d]);
        } else {
            let bn = [bx / bl, by / bl];
            let cos_half = (bn[0] * n1[0] + bn[1] * n1[1]).max(0.35);
            let dist = (d / cos_half).clamp(-d.abs() * 2.5, d.abs() * 2.5);
            out.push([cur[0] + bn[0] * dist, cur[1] + bn[1] * dist]);
        }
    }
    out
}

fn is_convex_ccw_2d(pts: &[[f64; 2]]) -> bool {
    let n = pts.len();
    if n < 3 {
        return false;
    }
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        let c = pts[(i + 2) % n];
        let cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0]);
        if cross < -1e-6 {
            return false;
        }
    }
    true
}

fn point_in_tri_2d(p: [f64; 2], a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> bool {
    let c1 = (b[0] - a[0]) * (p[1] - a[1]) - (b[1] - a[1]) * (p[0] - a[0]);
    let c2 = (c[0] - b[0]) * (p[1] - b[1]) - (c[1] - b[1]) * (p[0] - b[0]);
    let c3 = (a[0] - c[0]) * (p[1] - c[1]) - (a[1] - c[1]) * (p[0] - c[0]);
    c1 >= -1e-7 && c2 >= -1e-7 && c3 >= -1e-7
}

fn ear_clip_ccw_2d(pts: &[[f64; 2]]) -> Vec<([f64; 2], [f64; 2], [f64; 2])> {
    let mut rem: Vec<usize> = (0..pts.len()).collect();
    let mut tris = Vec::with_capacity(pts.len().saturating_sub(2));
    let mut guard = 0usize;

    while rem.len() > 3 && guard < pts.len() * pts.len() + 16 {
        guard += 1;
        let m = rem.len();
        let mut clipped = false;
        for i in 0..m {
            let ia = rem[(i + m - 1) % m];
            let ib = rem[i];
            let ic = rem[(i + 1) % m];
            let (a, b, c) = (pts[ia], pts[ib], pts[ic]);
            let cross = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
            if cross <= 1e-8 {
                continue;
            }
            let mut has_inside = false;
            for &id in &rem {
                if id == ia || id == ib || id == ic {
                    continue;
                }
                if point_in_tri_2d(pts[id], a, b, c) {
                    has_inside = true;
                    break;
                }
            }
            if !has_inside {
                tris.push((a, b, c));
                rem.remove(i);
                clipped = true;
                break;
            }
        }
        if !clipped {
            break;
        }
    }
    if rem.len() == 3 {
        tris.push((pts[rem[0]], pts[rem[1]], pts[rem[2]]));
    }
    tris
}

fn extrude_ccw_prism(pts: &[[f64; 2]], z_bot: f64, z_top: f64, tag: u8) -> CsgSolid {
    if pts.len() < 3 || z_top <= z_bot + 1e-4 {
        return CsgSolid::from_polys(Vec::new());
    }
    let n = pts.len();
    let mut polys = Vec::with_capacity(n + 2);

    // Side quads (CCW in XY -> outward normal)
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        if let Some(p) = CsgPoly::new(
            vec![
                [a[0], a[1], z_bot],
                [b[0], b[1], z_bot],
                [b[0], b[1], z_top],
                [a[0], a[1], z_top],
            ],
            tag,
        ) {
            polys.push(p);
        }
    }

    // Top & bottom caps
    if is_convex_ccw_2d(pts) {
        let top_v: Vec<[f64; 3]> = pts.iter().map(|p| [p[0], p[1], z_top]).collect();
        let bot_v: Vec<[f64; 3]> = pts.iter().rev().map(|p| [p[0], p[1], z_bot]).collect();
        if let Some(p) = CsgPoly::new(top_v, tag) {
            polys.push(p);
        }
        if let Some(p) = CsgPoly::new(bot_v, tag) {
            polys.push(p);
        }
    } else {
        for (a, b, c) in ear_clip_ccw_2d(pts) {
            if let Some(p) = CsgPoly::new(
                vec![[a[0], a[1], z_top], [b[0], b[1], z_top], [c[0], c[1], z_top]],
                tag,
            ) {
                polys.push(p);
            }
            if let Some(p) = CsgPoly::new(
                vec![[a[0], a[1], z_bot], [c[0], c[1], z_bot], [b[0], b[1], z_bot]],
                tag,
            ) {
                polys.push(p);
            }
        }
    }

    CsgSolid::from_polys(polys)
}

/// Build a 45° beveled frustum solid from `pts_bot` at `z_bot` to `pts_top` at `z_top` (plus air cap to `z_air`).
fn beveled_frustum(
    pts_bot: &[[f64; 2]],
    pts_top: &[[f64; 2]],
    z_bot: f64,
    z_top: f64,
    z_air: f64,
    tag: u8,
) -> CsgSolid {
    let n = pts_bot.len();
    if n < 3 || pts_top.len() != n || z_top <= z_bot + 1e-4 {
        return CsgSolid::from_polys(Vec::new());
    }
    let mut polys = Vec::with_capacity(n * 2 + 4);

    for i in 0..n {
        let j = (i + 1) % n;
        let b0 = pts_bot[i];
        let b1 = pts_bot[j];
        let t0 = pts_top[i];
        let t1 = pts_top[j];
        // Bevel quad from z_bot to z_top
        if let Some(p) = CsgPoly::new(
            vec![
                [b0[0], b0[1], z_bot],
                [b1[0], b1[1], z_bot],
                [t1[0], t1[1], z_top],
                [t0[0], t0[1], z_top],
            ],
            tag,
        ) {
            polys.push(p);
        }
        // Vertical air extension from z_top to z_air
        if z_air > z_top + 1e-4 {
            if let Some(p) = CsgPoly::new(
                vec![
                    [t0[0], t0[1], z_top],
                    [t1[0], t1[1], z_top],
                    [t1[0], t1[1], z_air],
                    [t0[0], t0[1], z_air],
                ],
                tag,
            ) {
                polys.push(p);
            }
        }
    }

    // Bottom cap at z_bot and top cap at z_air
    let z_cap = z_air.max(z_top);
    if is_convex_ccw_2d(pts_top) && is_convex_ccw_2d(pts_bot) {
        let top_v: Vec<[f64; 3]> = pts_top.iter().map(|p| [p[0], p[1], z_cap]).collect();
        let bot_v: Vec<[f64; 3]> = pts_bot.iter().rev().map(|p| [p[0], p[1], z_bot]).collect();
        if let Some(p) = CsgPoly::new(top_v, tag) {
            polys.push(p);
        }
        if let Some(p) = CsgPoly::new(bot_v, tag) {
            polys.push(p);
        }
    } else {
        for (a, b, c) in ear_clip_ccw_2d(pts_top) {
            if let Some(p) = CsgPoly::new(
                vec![[a[0], a[1], z_cap], [b[0], b[1], z_cap], [c[0], c[1], z_cap]],
                tag,
            ) {
                polys.push(p);
            }
        }
        for (a, b, c) in ear_clip_ccw_2d(pts_bot) {
            if let Some(p) = CsgPoly::new(
                vec![[a[0], a[1], z_bot], [c[0], c[1], z_bot], [b[0], b[1], z_bot]],
                tag,
            ) {
                polys.push(p);
            }
        }
    }
    CsgSolid::from_polys(polys)
}

/// Exact watertight drilled hole solid (cylinder + conical tip) in local work-plane coordinates.
fn hole_solid_local(
    x: f64,
    y: f64,
    z_top: f64,
    depth: f64,
    dia: f64,
    tip_angle_deg: f64,
    tag: u8,
) -> CsgSolid {
    let segs = 20usize;
    let r = (dia * 0.5).max(0.25);
    let d = depth.abs().max(0.2);
    let z_tip = z_top - d;
    let z_air = z_top + 2.5;

    let cone_h = if tip_angle_deg > 10.0 && tip_angle_deg < 175.0 {
        let half = (tip_angle_deg * 0.5).to_radians();
        (r / half.tan()).min(d * 0.92)
    } else {
        0.0
    };
    let z_cyl_bot = z_tip + cone_h;

    let mut ring_top = Vec::with_capacity(segs);
    let mut ring_bot = Vec::with_capacity(segs);
    for i in 0..segs {
        let a = TAU * (i as f64) / (segs as f64);
        let px = x + r * a.cos();
        let py = y + r * a.sin();
        ring_top.push([px, py, z_air]);
        ring_bot.push([px, py, z_cyl_bot]);
    }

    let mut polys = Vec::with_capacity(segs * 2 + 2);
    // Top cap (+Z_local)
    if let Some(p) = CsgPoly::new(ring_top.clone(), tag) {
        polys.push(p);
    }
    // Cylindrical bore walls
    for i in 0..segs {
        let j = (i + 1) % segs;
        if let Some(p) = CsgPoly::new(
            vec![ring_bot[i], ring_bot[j], ring_top[j], ring_top[i]],
            tag,
        ) {
            polys.push(p);
        }
    }
    // Conical drill tip or flat bottom
    if cone_h > 0.05 {
        let apex = [x, y, z_tip];
        for i in 0..segs {
            let j = (i + 1) % segs;
            // Winding for outward-downward cone face: [apex, ring_bot[j], ring_bot[i]]
            if let Some(p) = CsgPoly::new(vec![apex, ring_bot[j], ring_bot[i]], tag) {
                polys.push(p);
            }
        }
    } else {
        let mut bot_rev = ring_bot;
        bot_rev.reverse();
        if let Some(p) = CsgPoly::new(bot_rev, tag) {
            polys.push(p);
        }
    }

    CsgSolid::from_polys(polys)
}

/// Build a light, clean oriented stadium prism along a simultaneous 5-axis cutting chord.
fn sampled_5axis_chord_solid(
    p0: [f64; 3],
    p1: [f64; 3],
    axis: [f64; 3],
    radius: f64,
    flute_len: f64,
    tag: u8,
) -> CsgSolid {
    let w = v_norm(axis);
    let chord = v_sub(p1, p0);
    let ax_dz = v_dot(chord, w);
    let perp = v_sub(chord, v_scale(w, ax_dz));
    let perp_len = v_len(perp);
    let r = radius.max(0.5);
    let h_top = flute_len.clamp(4.0, 22.0) + ax_dz.abs();
    let base_pt = if ax_dz < 0.0 { p1 } else { p0 };

    if perp_len < 0.2 {
        let mut cyl = cylinder_solid([0.0, 0.0, h_top * 0.5], 'z', r, h_top, 12, tag);
        let ref_v = if w[2].abs() < 0.9 { [0.0, 0.0, 1.0] } else { [1.0, 0.0, 0.0] };
        let u = v_norm(v_cross(ref_v, w));
        let v = v_cross(w, u);
        cyl.transform(base_pt, u, v, w);
        return cyl;
    }

    let u = v_scale(perp, 1.0 / perp_len);
    let v = v_cross(w, u);
    // Project both endpoints into (u, v) plane anchored at base_pt
    let d_other = v_sub(if ax_dz < 0.0 { p0 } else { p1 }, base_pt);
    let u1 = v_dot(d_other, u);
    let (ua, ub) = if u1 >= 0.0 { (0.0, u1) } else { (u1, 0.0) };

    // 10-vertex convex stadium footprint in (u, v)
    let mut pts = Vec::with_capacity(12);
    let half_segs = 4usize;
    for k in 0..=half_segs {
        let ang = -std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * (k as f64) / (half_segs as f64);
        pts.push([ub + r * ang.cos(), r * ang.sin()]);
    }
    for k in 0..=half_segs {
        let ang = std::f64::consts::FRAC_PI_2 + std::f64::consts::PI * (k as f64) / (half_segs as f64);
        pts.push([ua + r * ang.cos(), r * ang.sin()]);
    }
    let clean = clean_pts_2d(&pts);
    let mut prism = extrude_ccw_prism(&clean, -0.05, h_top, tag);
    prism.transform(base_pt, u, v, w);
    prism
}

// ============================================================================
// CAD5 EVENT DECODER & APPLICATION PIPELINE
// ============================================================================

#[derive(Debug, Clone)]
pub struct Sampled5Seg {
    pub from: [f64; 3],
    pub to: [f64; 3],
    pub axis: [f64; 3],
}

#[derive(Debug, Clone)]
pub enum Cad5FeatureEvent {
    Face {
        z_new: f64,
    },
    Pocket {
        boundary: CadContour2D,
        islands: Vec<CadContour2D>,
        z_top: f64,
        z_bottom: f64,
        wall_alw: f64,
        floor_alw: f64,
    },
    OuterProfile {
        contour: CadContour2D,
        z_top: f64,
        z_bottom: f64,
        wall_alw: f64,
    },
    Hole {
        x: f64,
        y: f64,
        z_top: f64,
        depth: f64,
        dia: f64,
        hole_kind: String,
        tip_angle_deg: f64,
    },
    EdgeBreak {
        contour: CadContour2D,
        side: String,
        z_face: f64,
        size: f64,
    },
    FlatCut {
        x_min: f64,
        x_max: f64,
        y_plane: f64,
        z_top: f64,
        z_bottom: f64,
    },
    Sampled5Axis {
        tool_dia: f64,
        flute_len: f64,
        segments: Vec<Sampled5Seg>,
    },
}

#[derive(Debug, Clone)]
pub struct Cad5Event {
    pub origin: [f64; 3],
    pub plane_u: [f64; 3],
    pub plane_v: [f64; 3],
    pub plane_w: [f64; 3],
    pub event: Cad5FeatureEvent,
}

fn json_vec3(v: Option<&serde_json::Value>) -> Option<[f64; 3]> {
    let arr = v?.as_array()?;
    if arr.len() != 3 {
        return None;
    }
    Some([arr[0].as_f64()?, arr[1].as_f64()?, arr[2].as_f64()?])
}

pub fn decode_cad5_event(meta: &serde_json::Value) -> Option<Cad5Event> {
    let raw = meta.get("cad5_event")?;
    let origin = json_vec3(raw.get("origin")).unwrap_or([0.0, 0.0, 0.0]);
    let (plane_u, plane_v, plane_w) = match (
        json_vec3(raw.get("plane_u")),
        json_vec3(raw.get("plane_v")),
        json_vec3(raw.get("plane_w")),
    ) {
        (Some(u), Some(v), Some(w)) => (v_norm(u), v_norm(v), v_norm(w)),
        _ => {
            let a = raw.get("tilt_a_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let b = raw.get("tilt_b_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let c = raw.get("rotate_c_deg").and_then(|v| v.as_f64()).unwrap_or(0.0);
            work_plane_basis(a, b, c)
        }
    };

    let ev_val = raw.get("event")?;
    let kind = ev_val.get("kind").and_then(|v| v.as_str())?;

    let event = match kind {
        "face" => Cad5FeatureEvent::Face {
            z_new: ev_val.get("z_new").and_then(|v| v.as_f64())?,
        },
        "pocket" => {
            let boundary: CadContour2D =
                serde_json::from_value(ev_val.get("boundary")?.clone()).ok()?;
            let islands: Vec<CadContour2D> = ev_val
                .get("islands")
                .and_then(|v| serde_json::from_value(v.clone()).ok())
                .unwrap_or_default();
            Cad5FeatureEvent::Pocket {
                boundary,
                islands,
                z_top: ev_val.get("z_top").and_then(|v| v.as_f64()).unwrap_or(0.0),
                z_bottom: ev_val.get("z_bottom").and_then(|v| v.as_f64())?,
                wall_alw: ev_val.get("wall_alw").and_then(|v| v.as_f64()).unwrap_or(0.0),
                floor_alw: ev_val.get("floor_alw").and_then(|v| v.as_f64()).unwrap_or(0.0),
            }
        }
        "outer_profile" => {
            let contour: CadContour2D =
                serde_json::from_value(ev_val.get("contour")?.clone()).ok()?;
            Cad5FeatureEvent::OuterProfile {
                contour,
                z_top: ev_val.get("z_top").and_then(|v| v.as_f64()).unwrap_or(0.0),
                z_bottom: ev_val.get("z_bottom").and_then(|v| v.as_f64())?,
                wall_alw: ev_val.get("wall_alw").and_then(|v| v.as_f64()).unwrap_or(0.0),
            }
        }
        "hole" => Cad5FeatureEvent::Hole {
            x: ev_val.get("x").and_then(|v| v.as_f64())?,
            y: ev_val.get("y").and_then(|v| v.as_f64())?,
            z_top: ev_val.get("z_top").and_then(|v| v.as_f64()).unwrap_or(0.0),
            depth: ev_val.get("depth").and_then(|v| v.as_f64())?,
            dia: ev_val.get("dia").and_then(|v| v.as_f64())?,
            hole_kind: ev_val
                .get("hole_kind")
                .and_then(|v| v.as_str())
                .unwrap_or("drill")
                .to_string(),
            tip_angle_deg: ev_val
                .get("tip_angle_deg")
                .and_then(|v| v.as_f64())
                .unwrap_or(118.0),
        },
        "edge_break" => {
            let contour: CadContour2D =
                serde_json::from_value(ev_val.get("contour")?.clone()).ok()?;
            Cad5FeatureEvent::EdgeBreak {
                contour,
                side: ev_val
                    .get("side")
                    .and_then(|v| v.as_str())
                    .unwrap_or("inside")
                    .to_string(),
                z_face: ev_val.get("z_face").and_then(|v| v.as_f64()).unwrap_or(0.0),
                size: ev_val.get("size").and_then(|v| v.as_f64()).unwrap_or(0.5),
            }
        }
        "flat_cut" => Cad5FeatureEvent::FlatCut {
            x_min: ev_val.get("x_min").and_then(|v| v.as_f64())?,
            x_max: ev_val.get("x_max").and_then(|v| v.as_f64())?,
            y_plane: ev_val.get("y_plane").and_then(|v| v.as_f64())?,
            z_top: ev_val.get("z_top").and_then(|v| v.as_f64()).unwrap_or(0.0),
            z_bottom: ev_val.get("z_bottom").and_then(|v| v.as_f64())?,
        },
        "sampled_5axis" => {
            let tool_dia = ev_val.get("tool_dia").and_then(|v| v.as_f64()).unwrap_or(8.0);
            let flute_len = ev_val.get("flute_len").and_then(|v| v.as_f64()).unwrap_or(16.0);
            let mut segs = Vec::new();
            if let Some(arr) = ev_val.get("segments").and_then(|v| v.as_array()) {
                for s in arr {
                    let Some(from) = json_vec3(s.get("from")) else { continue; };
                    let Some(to) = json_vec3(s.get("to")) else { continue; };
                    let axis = json_vec3(s.get("axis"))
                        .or_else(|| json_vec3(s.get("to_axis")))
                        .or_else(|| json_vec3(s.get("from_axis")))
                        .map(v_norm)
                        .unwrap_or([0.0, 0.0, 1.0]);
                    segs.push(Sampled5Seg { from, to, axis });
                }
            }
            Cad5FeatureEvent::Sampled5Axis {
                tool_dia,
                flute_len,
                segments: segs,
            }
        }
        _ => return None,
    };

    Some(Cad5Event {
        origin,
        plane_u,
        plane_v,
        plane_w,
        event,
    })
}

/// Apply a single decoded 5-axis CAD feature event to the 3D `CsgSolid`.
pub fn apply_cad5_event(solid: &CsgSolid, ev: &Cad5Event) -> CsgSolid {
    let span = (solid.bbox.max[0] - solid.bbox.min[0])
        .max(solid.bbox.max[1] - solid.bbox.min[1])
        .max(solid.bbox.max[2] - solid.bbox.min[2])
        .max(40.0);
    let big = span * 2.0 + 40.0;

    match &ev.event {
        Cad5FeatureEvent::Face { z_new } => {
            let mut slab = box_solid([-big, -big, *z_new], [big, big, *z_new + big], TAG_MACHINED);
            slab.transform(ev.origin, ev.plane_u, ev.plane_v, ev.plane_w);
            solid.subtract(&slab)
        }
        Cad5FeatureEvent::Pocket {
            boundary,
            islands,
            z_top,
            z_bottom,
            wall_alw,
            floor_alw,
        } => {
            let z_bot = *z_bottom + *floor_alw;
            let z_air = z_top.max(z_bot) + 2.5;
            if z_air <= z_bot + 1e-3 {
                return solid.clone();
            }
            let pts = contour_to_ccw_pts(boundary, -(*wall_alw));
            let mut pocket = extrude_ccw_prism(&pts, z_bot, z_air, TAG_MACHINED);
            if pocket.is_empty() {
                return solid.clone();
            }
            for isl in islands {
                let ipts = contour_to_ccw_pts(isl, *wall_alw);
                let island_solid = extrude_ccw_prism(&ipts, z_bot - 1.0, z_air + 1.0, TAG_MACHINED);
                if !island_solid.is_empty() {
                    pocket = pocket.subtract(&island_solid);
                }
            }
            pocket.transform(ev.origin, ev.plane_u, ev.plane_v, ev.plane_w);
            solid.subtract(&pocket)
        }
        Cad5FeatureEvent::OuterProfile {
            contour,
            z_top,
            z_bottom,
            wall_alw,
        } => {
            let z_air = z_top.max(*z_bottom) + 2.5;
            let z_bot = *z_bottom - 0.05;
            let pts = contour_to_ccw_pts(contour, *wall_alw);
            let keep = extrude_ccw_prism(&pts, z_bot - 2.0, z_air + 2.0, TAG_MACHINED);
            if keep.is_empty() {
                return solid.clone();
            }
            let outer_box = box_solid([-big, -big, z_bot], [big, big, z_air], TAG_MACHINED);
            let mut cut_shell = outer_box.subtract(&keep);
            cut_shell.transform(ev.origin, ev.plane_u, ev.plane_v, ev.plane_w);
            solid.subtract(&cut_shell)
        }
        Cad5FeatureEvent::Hole {
            x,
            y,
            z_top,
            depth,
            dia,
            hole_kind,
            tip_angle_deg,
        } => {
            // Skip redundant tap cylinder (pilot drill already cut the exact hole bore!)
            if matches!(hole_kind.as_str(), "tap" | "thread_mill") {
                return solid.clone();
            }
            let tag = if matches!(hole_kind.as_str(), "spot" | "countersink") {
                TAG_CHAMFER
            } else {
                TAG_HOLE
            };
            let mut hole = hole_solid_local(*x, *y, *z_top, *depth, *dia, *tip_angle_deg, tag);
            hole.transform(ev.origin, ev.plane_u, ev.plane_v, ev.plane_w);
            solid.subtract(&hole)
        }
        Cad5FeatureEvent::EdgeBreak {
            contour,
            side,
            z_face,
            size,
        } => {
            let sz = size.abs().clamp(0.15, 6.0);
            if side == "inside" {
                let pts_bot = contour_to_ccw_pts(contour, 0.0);
                let pts_top = contour_to_ccw_pts(contour, sz);
                if pts_bot.len() != pts_top.len() || pts_bot.len() < 3 {
                    return solid.clone();
                }
                let mut bevel =
                    beveled_frustum(&pts_bot, &pts_top, *z_face - sz, *z_face, *z_face + 2.5, TAG_CHAMFER);
                bevel.transform(ev.origin, ev.plane_u, ev.plane_v, ev.plane_w);
                solid.subtract(&bevel)
            } else {
                let pts_bot = contour_to_ccw_pts(contour, 0.0);
                let pts_top = contour_to_ccw_pts(contour, -sz);
                if pts_bot.len() != pts_top.len() || pts_bot.len() < 3 {
                    return solid.clone();
                }
                let keep = beveled_frustum(
                    &pts_bot,
                    &pts_top,
                    *z_face - sz - 0.5,
                    *z_face,
                    *z_face + 3.0,
                    TAG_CHAMFER,
                );
                let outer_box = box_solid([-big, -big, *z_face - sz], [big, big, *z_face + 2.5], TAG_CHAMFER);
                let mut bevel_cut = outer_box.subtract(&keep);
                bevel_cut.transform(ev.origin, ev.plane_u, ev.plane_v, ev.plane_w);
                solid.subtract(&bevel_cut)
            }
        }
        Cad5FeatureEvent::FlatCut {
            x_min,
            x_max,
            y_plane,
            z_top,
            z_bottom,
        } => {
            let (y0, y1) = if *y_plane >= 0.0 {
                (*y_plane, *y_plane + big)
            } else {
                (*y_plane - big, *y_plane)
            };
            let mut slab = box_solid(
                [x_min.min(*x_max), y0, *z_bottom],
                [x_min.max(*x_max), y1, z_top.max(*z_bottom) + 2.5],
                TAG_MACHINED,
            );
            slab.transform(ev.origin, ev.plane_u, ev.plane_v, ev.plane_w);
            solid.subtract(&slab)
        }
        Cad5FeatureEvent::Sampled5Axis {
            tool_dia,
            flute_len,
            segments,
        } => {
            if segments.is_empty() {
                return solid.clone();
            }
            // Subsample if > 16 segments so simultaneous 5-axis stays blazing fast in WASM
            let stride = (segments.len() / 16).max(1);
            let rad = (*tool_dia * 0.5).max(0.5);
            let mut cur = solid.clone();
            let mut idx = 0usize;
            while idx < segments.len() {
                let end_idx = (idx + stride - 1).min(segments.len() - 1);
                let p0 = segments[idx].from;
                let p1 = segments[end_idx].to;
                let ax = segments[end_idx].axis;
                let cut = sampled_5axis_chord_solid(p0, p1, ax, rad, *flute_len, TAG_MACHINED);
                cur = cur.subtract(&cut);
                idx += stride;
            }
            cur
        }
    }
}

// ============================================================================
// UNIT TESTS
// ============================================================================

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulate_mill5::decode_voxels_bitpacked_b64;

    #[test]
    fn hollow_tube_csg_and_direct_builder_valid() {
        // Direct hollow tube
        let tube = tube_solid([0.0, 0.0, -32.0], 'z', 46.0, 23.0, 64.0, 32, TAG_STOCK);
        let m = tube.to_cad_mesh();
        assert_eq!(m.tri_count, 32 * 4 * 2);
        // Sharp circular rims (top outer, top inner, bottom outer, bottom inner = 4 * 32 = 128)
        assert_eq!(m.edge_count, 128);

        // Boolean subtraction outer - inner cylinder
        let outer = cylinder_solid([0.0, 0.0, -32.0], 'z', 46.0, 64.0, 24, TAG_STOCK);
        let inner = cylinder_solid([0.0, 0.0, -32.0], 'z', 23.0, 70.0, 24, TAG_HOLE);
        let sub = outer.subtract(&inner);
        let ms = sub.to_cad_mesh();
        assert!(ms.tri_count >= 96 && ms.tri_count < 600, "tri_count={}", ms.tri_count);
        assert!(ms.edge_count >= 96, "edge_count={}", ms.edge_count);
        let tags = decode_voxels_bitpacked_b64(&ms.tag_u8_b64);
        assert_eq!(tags.len(), ms.tri_count);
        assert!(tags.contains(&TAG_STOCK));
        assert!(tags.contains(&TAG_HOLE));
    }

    #[test]
    fn dovetail_block_plus_5sided_and_35deg_angled_cuts() {
        let mut solid = dovetail_block_solid([-45.0, -38.0, -62.0], [45.0, 38.0, 0.0], 10.0, 45.0, 28.0, TAG_STOCK);
        let init = solid.to_cad_mesh();
        assert_eq!(init.tri_count, 24);
        assert!(init.edge_count >= 16);

        // Top pocket
        let (u0, v0, w0) = work_plane_basis(0.0, 0.0, 0.0);
        solid = apply_cad5_event(
            &solid,
            &Cad5Event {
                origin: [0.0, 0.0, 0.0],
                plane_u: u0,
                plane_v: v0,
                plane_w: w0,
                event: Cad5FeatureEvent::Pocket {
                    boundary: CadContour2D::Rect {
                        cx: 0.0,
                        cy: 0.0,
                        w: 54.0,
                        h: 42.0,
                        corner_rad: 8.0,
                    },
                    islands: Vec::new(),
                    z_top: 0.0,
                    z_bottom: -8.0,
                    wall_alw: 0.0,
                    floor_alw: 0.0,
                },
            },
        );

        // 35-deg tilted back relief pocket + hole
        let (u35, v35, w35) = work_plane_basis(-35.0, 0.0, 0.0);
        solid = apply_cad5_event(
            &solid,
            &Cad5Event {
                origin: [0.0, 38.0, 0.0],
                plane_u: u35,
                plane_v: v35,
                plane_w: w35,
                event: Cad5FeatureEvent::Pocket {
                    boundary: CadContour2D::Circle {
                        cx: 0.0,
                        cy: 0.0,
                        dia: 20.0,
                    },
                    islands: Vec::new(),
                    z_top: 0.0,
                    z_bottom: -10.0,
                    wall_alw: 0.0,
                    floor_alw: 0.0,
                },
            },
        );
        solid = apply_cad5_event(
            &solid,
            &Cad5Event {
                origin: [0.0, 38.0, 0.0],
                plane_u: u35,
                plane_v: v35,
                plane_w: w35,
                event: Cad5FeatureEvent::Hole {
                    x: 0.0,
                    y: 0.0,
                    z_top: 0.0,
                    depth: 22.0,
                    dia: 6.8,
                    hole_kind: "drill".into(),
                    tip_angle_deg: 118.0,
                },
            },
        );

        let m = solid.to_cad_mesh();
        assert!(m.tri_count > 120 && m.tri_count < 4000, "tri_count={}", m.tri_count);
        assert!(m.edge_count > 50, "edge_count={}", m.edge_count);
        let pos_bytes = decode_voxels_bitpacked_b64(&m.pos_f32_b64);
        let norm_bytes = decode_voxels_bitpacked_b64(&m.norm_f32_b64);
        let tag_bytes = decode_voxels_bitpacked_b64(&m.tag_u8_b64);
        let edge_bytes = decode_voxels_bitpacked_b64(&m.edges_f32_b64);
        assert_eq!(pos_bytes.len(), m.tri_count * 36);
        assert_eq!(norm_bytes.len(), m.tri_count * 36);
        assert_eq!(tag_bytes.len(), m.tri_count);
        assert_eq!(edge_bytes.len(), m.edge_count * 24);
        assert!(tag_bytes.contains(&TAG_STOCK));
        assert!(tag_bytes.contains(&TAG_MACHINED));
        assert!(tag_bytes.contains(&TAG_HOLE));
    }

    #[test]
    fn aerospace_rib_head_table_angled_pockets_and_holes() {
        let mut solid = box_solid([-58.0, -42.0, -54.0], [58.0, 42.0, 0.0], TAG_STOCK);
        let (u0, v0, w0) = work_plane_basis(0.0, 0.0, 0.0);
        // Top web lightening pockets
        for cx in [-26.0, 26.0] {
            solid = apply_cad5_event(
                &solid,
                &Cad5Event {
                    origin: [0.0, 0.0, 0.0],
                    plane_u: u0,
                    plane_v: v0,
                    plane_w: w0,
                    event: Cad5FeatureEvent::Pocket {
                        boundary: CadContour2D::Rect {
                            cx,
                            cy: 0.0,
                            w: 40.0,
                            h: 56.0,
                            corner_rad: 6.0,
                        },
                        islands: Vec::new(),
                        z_top: 0.0,
                        z_bottom: -10.0,
                        wall_alw: 0.0,
                        floor_alw: 0.0,
                    },
                },
            );
        }
        // Right & Left 45-deg B-tilt wing flanges + holes
        for (ox, c_deg) in [(58.0, 0.0), (-58.0, 180.0)] {
            let (ub, vb, wb) = work_plane_basis(0.0, 45.0, c_deg);
            solid = apply_cad5_event(
                &solid,
                &Cad5Event {
                    origin: [ox, 0.0, 0.0],
                    plane_u: ub,
                    plane_v: vb,
                    plane_w: wb,
                    event: Cad5FeatureEvent::Pocket {
                        boundary: CadContour2D::Rect {
                            cx: 0.0,
                            cy: 0.0,
                            w: 18.0,
                            h: 48.0,
                            corner_rad: 5.0,
                        },
                        islands: Vec::new(),
                        z_top: 0.0,
                        z_bottom: -8.0,
                        wall_alw: 0.0,
                        floor_alw: 0.0,
                    },
                },
            );
            for hy in [-15.0, 15.0] {
                solid = apply_cad5_event(
                    &solid,
                    &Cad5Event {
                        origin: [ox, 0.0, 0.0],
                        plane_u: ub,
                        plane_v: vb,
                        plane_w: wb,
                        event: Cad5FeatureEvent::Hole {
                            x: 0.0,
                            y: hy,
                            z_top: 0.0,
                            depth: 18.0,
                            dia: 5.0,
                            hole_kind: "drill".into(),
                            tip_angle_deg: 118.0,
                        },
                    },
                );
            }
        }
        let m = solid.to_cad_mesh();
        assert!(m.tri_count > 200 && m.tri_count < 8000, "tri_count={}", m.tri_count);
        assert!(m.edge_count > 80, "edge_count={}", m.edge_count);
        let tags = decode_voxels_bitpacked_b64(&m.tag_u8_b64);
        assert!(tags.contains(&TAG_STOCK));
        assert!(tags.contains(&TAG_MACHINED));
        assert!(tags.contains(&TAG_HOLE));
    }
}
