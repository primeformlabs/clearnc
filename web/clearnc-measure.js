/**
 * ClearNC Studio — Interactive 3D & 2D Measure Tool (Zero-Dependency ES Module)
 *
 * Supports:
 * - 3-Axis Mill 3D (CAD B-Rep, Voxel Height-Map, G-Code Replay, Op 2+ Volumetric Mesh)
 * - Lathe 2D Axisymmetric Section (exact inverse mapping + OD/ID/shoulder + chuck/tailstock snapping)
 * - Lathe 3D Revolved 270° Cutaway (analytic cutaway-plane + revolved solid + chuck/tailstock raycasting)
 * - 5-Axis & INTEGREX Mill-Turn 3D (CAD triangle mesh + 3D voxel DDA + fixture picking + Machine/Part rotation)
 * - Full Workholding Fixture Picking & Snapping (vise jaws, parallels, strap clamps & studs, soft jaws,
 *   toe clamps, subplate & locating pins, angle plates, vise stops, lathe chuck jaws & tailstock)
 * - Line Angle readout on every 2-point measurement + dedicated Angle Mode (3-point vertex & 2-line edge angle)
 */

import {
  resolveUnderSupports,
  filterActiveUnderSupports,
  buildUnderSupportsCacheKey,
} from './clearnc-cad.js?v=0.29.50';

const EPS = 1e-7;
const TRI_CHUNK_SIZE = 64;
const RAD2DEG = 180 / Math.PI;

// WeakMap cache of chunked AABBs for fast triangle-mesh raycasting
const _triAccelCache = new WeakMap();

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function fmtNum(v, decimals = 2) {
  if (!Number.isFinite(v)) return '0.00';
  const clean = Math.abs(v) < 0.0005 ? 0 : v;
  return clean.toFixed(decimals);
}

function fmtSigned(v, decimals = 2) {
  if (!Number.isFinite(v)) return '0.00';
  const clean = Math.abs(v) < 0.0005 ? 0 : v;
  const s = clean.toFixed(decimals);
  return clean > 0 ? `+${s}` : s;
}

/**
 * Forward orthographic projection matching ClearNCVisualizer's 3D camera exactly.
 * Returns [sx, sy, depth] where smaller depth is closer to the camera.
 */
export function project3D(cam, x, y, z) {
  const rx = x - cam.cx;
  const ry = y - cam.cy;
  const rz = z - cam.cz;
  const x1 = rx * cam.cosY - ry * cam.sinY;
  const y1 = rx * cam.sinY + ry * cam.cosY;
  const y2 = y1 * cam.sinP + rz * cam.cosP;
  const depth = y1 * cam.cosP - rz * cam.sinP;
  return [cam.centerX + x1 * cam.scale, cam.centerY - y2 * cam.scale, depth];
}

/**
 * Exact orthographic inverse projection from screen pixel (mx, my) into a world-space 3D ray.
 * Any point P(t) = origin + t * dir projects back to (mx, my) with depth === t.
 * Ray travels from camera into scene as t increases (smaller t is closer to camera).
 */
export function screenToRay3D(cam, mx, my) {
  const invScale = cam.scale > 1e-9 ? 1 / cam.scale : 1;
  const x1 = (mx - cam.centerX) * invScale;
  const y2 = (cam.centerY - my) * invScale;

  const { cx, cy, cz, cosY, sinY, cosP, sinP } = cam;
  const y1Base = y2 * sinP;

  return {
    origin: [
      cx + x1 * cosY + y1Base * sinY,
      cy - x1 * sinY + y1Base * cosY,
      cz + y2 * cosP,
    ],
    dir: [
      cosP * sinY,
      cosP * cosY,
      -sinP,
    ],
  };
}

/**
 * Transform a machine-space ray into workpiece-local space using the inverse (transpose)
 * of the orthogonal 3x3 column-major table rotation matrix `partRot` around `partPivot`.
 */
export function rayToPartSpace(ray, partRot, partPivot) {
  if (!partRot) return ray;
  const px = partPivot ? partPivot[0] : 0;
  const py = partPivot ? partPivot[1] : 0;
  const pz = partPivot ? partPivot[2] : 0;

  const ox = ray.origin[0] - px;
  const oy = ray.origin[1] - py;
  const oz = ray.origin[2] - pz;

  const dx = ray.dir[0];
  const dy = ray.dir[1];
  const dz = ray.dir[2];

  // Column-major mat3 transpose: row k of M^T is column k of M
  return {
    origin: [
      px + partRot[0] * ox + partRot[1] * oy + partRot[2] * oz,
      py + partRot[3] * ox + partRot[4] * oy + partRot[5] * oz,
      pz + partRot[6] * ox + partRot[7] * oy + partRot[8] * oz,
    ],
    dir: [
      partRot[0] * dx + partRot[1] * dy + partRot[2] * dz,
      partRot[3] * dx + partRot[4] * dy + partRot[5] * dz,
      partRot[6] * dx + partRot[7] * dy + partRot[8] * dz,
    ],
  };
}

/**
 * Slab ray-AABB intersection. Returns [tEnter, tExit] or null if missed.
 */
export function intersectRayAABB(origin, dir, boxMin, boxMax) {
  let tMin = -Infinity;
  let tMax = Infinity;
  for (let a = 0; a < 3; a++) {
    const o = origin[a];
    const d = dir[a];
    const lo = boxMin[a];
    const hi = boxMax[a];
    if (Math.abs(d) < 1e-12) {
      if (o < lo - 1e-6 || o > hi + 1e-6) return null;
    } else {
      const inv = 1 / d;
      let t0 = (lo - o) * inv;
      let t1 = (hi - o) * inv;
      if (t0 > t1) {
        const tmp = t0;
        t0 = t1;
        t1 = tmp;
      }
      if (t0 > tMin) tMin = t0;
      if (t1 < tMax) tMax = t1;
      if (tMin > tMax) return null;
    }
  }
  return [tMin, tMax];
}

/**
 * Raycast against a 3-Axis Mill heightfield (heights = Float32Array of nx * ny).
 * Marches cleanly across [stock_min, stock_max] with step-aware bilinear/nearest sampling
 * and refines the exact surface crossing with 16 iterations of binary search (< 0.01 mm).
 */
export function raycastMillHeightfield(ray, M, heights, bottomHeights = null) {
  if (!M || !heights || !M.stock_min || !M.stock_max) return null;
  const nx = M.nx | 0;
  const ny = M.ny | 0;
  if (nx <= 0 || ny <= 0 || heights.length < nx * ny) return null;

  const [xMin, yMin, zMin] = M.stock_min;
  const [xMax, yMax, zMax] = M.stock_max;
  const xSpan = xMax - xMin;
  const ySpan = yMax - yMin;
  if (xSpan <= 0 || ySpan <= 0) return null;

  const pad = 0.02;
  const hitBox = intersectRayAABB(
    ray.origin,
    ray.dir,
    [xMin - pad, yMin - pad, zMin - pad],
    [xMax + pad, yMax + pad, zMax + pad]
  );
  if (!hitBox) return null;

  const [tEnter, tExit] = hitBox;
  const dx = xSpan / nx;
  const dy = ySpan / ny;
  const stepJumpThresh = Math.max(dx, dy) * 2.5 + 0.25;
  const voidEps = 0.025;

  const sampleBounds = (x, y) => {
    if (x < xMin - 1e-4 || x > xMax + 1e-4 || y < yMin - 1e-4 || y > yMax + 1e-4) {
      return null;
    }
    const cx = clamp(x, xMin, xMax);
    const cy = clamp(y, yMin, yMax);
    const ixNear = clamp(Math.floor((cx - xMin) / dx), 0, nx - 1);
    const iyNear = clamp(Math.floor((cy - yMin) / dy), 0, ny - 1);
    const nearIdx = iyNear * nx + ixNear;
    const hNear = heights[nearIdx];
    const bNear = bottomHeights ? bottomHeights[nearIdx] : zMin;
    if (!Number.isFinite(hNear) || hNear <= bNear + voidEps) {
      return null;
    }

    // Step-aware bilinear interpolation: smooth on flat/sloped surfaces, sharp on vertical pocket walls
    const fx = (cx - xMin) / dx - 0.5;
    const fy = (cy - yMin) / dy - 0.5;
    const i0 = clamp(Math.floor(fx), 0, nx - 1);
    const j0 = clamp(Math.floor(fy), 0, ny - 1);
    const i1 = Math.min(nx - 1, i0 + 1);
    const j1 = Math.min(ny - 1, j0 + 1);

    const k00 = j0 * nx + i0;
    const k10 = j0 * nx + i1;
    const k01 = j1 * nx + i0;
    const k11 = j1 * nx + i1;

    const h00 = heights[k00];
    const h10 = heights[k10];
    const h01 = heights[k01];
    const h11 = heights[k11];
    const b00 = bottomHeights ? bottomHeights[k00] : zMin;
    const b10 = bottomHeights ? bottomHeights[k10] : zMin;
    const b01 = bottomHeights ? bottomHeights[k01] : zMin;
    const b11 = bottomHeights ? bottomHeights[k11] : zMin;

    const allSolid =
      h00 > b00 + voidEps &&
      h10 > b10 + voidEps &&
      h01 > b01 + voidEps &&
      h11 > b11 + voidEps;

    let zTop = hNear;
    let zBot = bNear;
    if (allSolid) {
      const hLo = Math.min(h00, h10, h01, h11);
      const hHi = Math.max(h00, h10, h01, h11);
      if (hHi - hLo <= stepJumpThresh) {
        const tx = clamp(fx - i0, 0, 1);
        const ty = clamp(fy - j0, 0, 1);
        zTop = (1 - ty) * ((1 - tx) * h00 + tx * h10) + ty * ((1 - tx) * h01 + tx * h11);
        if (bottomHeights) {
          const bLo = Math.min(b00, b10, b01, b11);
          const bHi = Math.max(b00, b10, b01, b11);
          if (bHi - bLo <= stepJumpThresh) {
            zBot = (1 - ty) * ((1 - tx) * b00 + tx * b10) + ty * ((1 - tx) * b01 + tx * b11);
          }
        }
      }
    }
    return { zTop, zBot };
  };

  const isInside = (t) => {
    const px = ray.origin[0] + ray.dir[0] * t;
    const py = ray.origin[1] + ray.dir[1] * t;
    const pz = ray.origin[2] + ray.dir[2] * t;
    const b = sampleBounds(px, py);
    if (!b) return false;
    return pz <= b.zTop + 1e-4 && pz >= b.zBot - 1e-4;
  };

  const makeHit = (t) => {
    const px = clamp(ray.origin[0] + ray.dir[0] * t, xMin, xMax);
    const py = clamp(ray.origin[1] + ray.dir[1] * t, yMin, yMax);
    let pz = clamp(ray.origin[2] + ray.dir[2] * t, zMin, zMax);
    const b = sampleBounds(px, py);
    if (b) {
      if (Math.abs(pz - b.zTop) < 0.03) pz = b.zTop;
      else if (Math.abs(pz - b.zBot) < 0.03) pz = b.zBot;
      else pz = clamp(pz, b.zBot, b.zTop);
    }
    return {
      kind: 'mill3',
      x: px,
      y: py,
      z: pz,
      world: [px, py, pz],
      t,
    };
  };

  const spanT = Math.max(1e-4, tExit - tEnter);
  const dtRaw = Math.min(dx, dy, 0.5) * 0.45;
  const maxSteps = 900;
  const steps = Math.max(32, Math.min(maxSteps, Math.ceil(spanT / Math.max(dtRaw, 0.02))));
  const dt = spanT / steps;

  // Immediate entry hit (e.g. top stock surface or outer side wall)
  if (isInside(tEnter + Math.min(1e-4, dt * 0.25))) {
    return makeHit(tEnter);
  }

  let tPrev = tEnter;
  for (let i = 1; i <= steps; i++) {
    const tCurr = i === steps ? tExit : tEnter + i * dt;
    if (isInside(tCurr)) {
      let lo = tPrev;
      let hi = tCurr;
      for (let it = 0; it < 16; it++) {
        const mid = 0.5 * (lo + hi);
        if (isInside(mid)) hi = mid;
        else lo = mid;
      }
      return makeHit(hi);
    }
    tPrev = tCurr;
  }

  return null;
}

/**
 * Build or fetch cached chunk-AABB acceleration structure for a triangle mesh buffer.
 */
function getTriAccel(triData, triVertCount, stride, cacheKeyObj) {
  if (cacheKeyObj && _triAccelCache.has(cacheKeyObj)) {
    const cached = _triAccelCache.get(cacheKeyObj);
    if (cached.triData === triData && cached.triVertCount === triVertCount) {
      return cached;
    }
  }
  const numTris = Math.floor(triVertCount / 3);
  const numChunks = Math.ceil(numTris / TRI_CHUNK_SIZE);
  const chunkBounds = new Float32Array(numChunks * 6);
  let gMinX = Infinity, gMinY = Infinity, gMinZ = Infinity;
  let gMaxX = -Infinity, gMaxY = -Infinity, gMaxZ = -Infinity;

  for (let c = 0; c < numChunks; c++) {
    const tStart = c * TRI_CHUNK_SIZE;
    const tEnd = Math.min(numTris, tStart + TRI_CHUNK_SIZE);
    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    for (let t = tStart; t < tEnd; t++) {
      const base = t * 3 * stride;
      for (let k = 0; k < 3; k++) {
        const o = base + k * stride;
        const x = triData[o];
        const y = triData[o + 1];
        const z = triData[o + 2];
        if (x < minX) minX = x;
        if (y < minY) minY = y;
        if (z < minZ) minZ = z;
        if (x > maxX) maxX = x;
        if (y > maxY) maxY = y;
        if (z > maxZ) maxZ = z;
      }
    }
    const co = c * 6;
    chunkBounds[co] = minX;
    chunkBounds[co + 1] = minY;
    chunkBounds[co + 2] = minZ;
    chunkBounds[co + 3] = maxX;
    chunkBounds[co + 4] = maxY;
    chunkBounds[co + 5] = maxZ;
    if (minX < gMinX) gMinX = minX;
    if (minY < gMinY) gMinY = minY;
    if (minZ < gMinZ) gMinZ = minZ;
    if (maxX > gMaxX) gMaxX = maxX;
    if (maxY > gMaxY) gMaxY = maxY;
    if (maxZ > gMaxZ) gMaxZ = maxZ;
  }

  const accel = {
    triData,
    triVertCount,
    numTris,
    numChunks,
    chunkBounds,
    globalMin: [gMinX, gMinY, gMinZ],
    globalMax: [gMaxX, gMaxY, gMaxZ],
  };
  if (cacheKeyObj) _triAccelCache.set(cacheKeyObj, accel);
  return accel;
}

/**
 * Fast Moller-Trumbore raycast against an interleaved WebGL triangle buffer
 * (stride=9: x,y,z, nx,ny,nz, r,g,b). Returns closest hit in mesh local coordinates.
 */
export function raycastTriangleMesh(ray, triData, triVertCount, stride = 9, cacheKeyObj = null) {
  if (!triData || triVertCount < 3) return null;
  const accel = getTriAccel(triData, triVertCount, stride, cacheKeyObj);
  if (accel.numTris <= 0) return null;

  const ox = ray.origin[0], oy = ray.origin[1], oz = ray.origin[2];
  const dx = ray.dir[0], dy = ray.dir[1], dz = ray.dir[2];

  if (!intersectRayAABB(ray.origin, ray.dir, accel.globalMin, accel.globalMax)) {
    return null;
  }

  const invDx = Math.abs(dx) > 1e-12 ? 1 / dx : Infinity;
  const invDy = Math.abs(dy) > 1e-12 ? 1 / dy : Infinity;
  const invDz = Math.abs(dz) > 1e-12 ? 1 / dz : Infinity;

  let bestT = Infinity;
  const cb = accel.chunkBounds;

  for (let c = 0; c < accel.numChunks; c++) {
    const co = c * 6;
    // Inline slab test against chunk AABB + early prune against bestT
    let tMin = -Infinity;
    let tMax = bestT;

    if (invDx === Infinity) {
      if (ox < cb[co] - 1e-5 || ox > cb[co + 3] + 1e-5) continue;
    } else {
      let a = (cb[co] - ox) * invDx;
      let b = (cb[co + 3] - ox) * invDx;
      if (a > b) { const s = a; a = b; b = s; }
      if (a > tMin) tMin = a;
      if (b < tMax) tMax = b;
      if (tMin > tMax) continue;
    }
    if (invDy === Infinity) {
      if (oy < cb[co + 1] - 1e-5 || oy > cb[co + 4] + 1e-5) continue;
    } else {
      let a = (cb[co + 1] - oy) * invDy;
      let b = (cb[co + 4] - oy) * invDy;
      if (a > b) { const s = a; a = b; b = s; }
      if (a > tMin) tMin = a;
      if (b < tMax) tMax = b;
      if (tMin > tMax) continue;
    }
    if (invDz === Infinity) {
      if (oz < cb[co + 2] - 1e-5 || oz > cb[co + 5] + 1e-5) continue;
    } else {
      let a = (cb[co + 2] - oz) * invDz;
      let b = (cb[co + 5] - oz) * invDz;
      if (a > b) { const s = a; a = b; b = s; }
      if (a > tMin) tMin = a;
      if (b < tMax) tMax = b;
      if (tMin > tMax) continue;
    }

    const tStart = c * TRI_CHUNK_SIZE;
    const tEnd = Math.min(accel.numTris, tStart + TRI_CHUNK_SIZE);
    for (let t = tStart; t < tEnd; t++) {
      const o0 = t * 3 * stride;
      const o1 = o0 + stride;
      const o2 = o1 + stride;

      const v0x = triData[o0], v0y = triData[o0 + 1], v0z = triData[o0 + 2];
      const e1x = triData[o1] - v0x, e1y = triData[o1 + 1] - v0y, e1z = triData[o1 + 2] - v0z;
      const e2x = triData[o2] - v0x, e2y = triData[o2 + 1] - v0y, e2z = triData[o2 + 2] - v0z;

      const px = dy * e2z - dz * e2y;
      const py = dz * e2x - dx * e2z;
      const pz = dx * e2y - dy * e2x;
      const det = e1x * px + e1y * py + e1z * pz;
      if (Math.abs(det) < 1e-9) continue;

      const invDet = 1 / det;
      const tx = ox - v0x, ty = oy - v0y, tz = oz - v0z;
      const u = (tx * px + ty * py + tz * pz) * invDet;
      if (u < -1e-5 || u > 1 + 1e-5) continue;

      const qx = ty * e1z - tz * e1y;
      const qy = tz * e1x - tx * e1z;
      const qz = tx * e1y - ty * e1x;
      const v = (dx * qx + dy * qy + dz * qz) * invDet;
      if (v < -1e-5 || u + v > 1 + 1e-5) continue;

      const hitT = (e2x * qx + e2y * qy + e2z * qz) * invDet;
      if (hitT < bestT) {
        bestT = hitT;
      }
    }
  }

  if (!Number.isFinite(bestT)) return null;
  const hx = ox + dx * bestT;
  const hy = oy + dy * bestT;
  const hz = oz + dz * bestT;
  return {
    kind: 'mill5',
    x: hx,
    y: hy,
    z: hz,
    world: [hx, hy, hz],
    t: bestT,
  };
}

/* ===== EXACT TRIANGLE-BVH RAYCASTER & ANALYTICAL FEATURE SNAPPING (v0.25.0) ===== */

const _exactBvhCache = new WeakMap();
const EXACT_BVH_LEAF_SIZE = 8;

function _intersectRayNodeAABB(ox, oy, oz, invDx, invDy, invDz, bounds, bOff, bestT) {
  let tMin = -Infinity;
  let tMax = bestT;

  if (invDx === Infinity) {
    if (ox < bounds[bOff] - 1e-5 || ox > bounds[bOff + 3] + 1e-5) return Infinity;
  } else {
    let a = (bounds[bOff] - ox) * invDx;
    let b = (bounds[bOff + 3] - ox) * invDx;
    if (a > b) { const s = a; a = b; b = s; }
    if (a > tMin) tMin = a;
    if (b < tMax) tMax = b;
    if (tMin > tMax) return Infinity;
  }

  if (invDy === Infinity) {
    if (oy < bounds[bOff + 1] - 1e-5 || oy > bounds[bOff + 4] + 1e-5) return Infinity;
  } else {
    let a = (bounds[bOff + 1] - oy) * invDy;
    let b = (bounds[bOff + 4] - oy) * invDy;
    if (a > b) { const s = a; a = b; b = s; }
    if (a > tMin) tMin = a;
    if (b < tMax) tMax = b;
    if (tMin > tMax) return Infinity;
  }

  if (invDz === Infinity) {
    if (oz < bounds[bOff + 2] - 1e-5 || oz > bounds[bOff + 5] + 1e-5) return Infinity;
  } else {
    let a = (bounds[bOff + 2] - oz) * invDz;
    let b = (bounds[bOff + 5] - oz) * invDz;
    if (a > b) { const s = a; a = b; b = s; }
    if (a > tMin) tMin = a;
    if (b < tMax) tMax = b;
    if (tMin > tMax) return Infinity;
  }

  return tMin;
}

/**
 * Build a flat binary AABB BVH directly over an interleaved `ExactFrameBinary`
 * triangle buffer (stride 9: x,y,z, nx,ny,nz, r,g,b).
 */
export function buildExactTriangleBvh(triData, triVertCount, stride = 9) {
  const numTris = triData && triVertCount >= 3 ? Math.floor(Math.min(triVertCount, Math.floor(triData.length / stride)) / 3) : 0;
  if (numTris <= 0) {
    return {
      triData,
      triVertCount: 0,
      numTris: 0,
      nodeCount: 0,
      bounds: new Float32Array(0),
      leftFirst: new Int32Array(0),
      triCount: new Int32Array(0),
      triIndices: new Int32Array(0),
    };
  }

  const triIndices = new Int32Array(numTris);
  const triBounds = new Float32Array(numTris * 6);
  const centroids = new Float32Array(numTris * 3);

  for (let t = 0; t < numTris; t++) {
    triIndices[t] = t;
    const o0 = t * 3 * stride;
    const o1 = o0 + stride;
    const o2 = o1 + stride;
    const x0 = triData[o0], y0 = triData[o0 + 1], z0 = triData[o0 + 2];
    const x1 = triData[o1], y1 = triData[o1 + 1], z1 = triData[o1 + 2];
    const x2 = triData[o2], y2 = triData[o2 + 1], z2 = triData[o2 + 2];
    const bo = t * 6;
    triBounds[bo] = Math.min(x0, x1, x2);
    triBounds[bo + 1] = Math.min(y0, y1, y2);
    triBounds[bo + 2] = Math.min(z0, z1, z2);
    triBounds[bo + 3] = Math.max(x0, x1, x2);
    triBounds[bo + 4] = Math.max(y0, y1, y2);
    triBounds[bo + 5] = Math.max(z0, z1, z2);
    const co = t * 3;
    centroids[co] = (x0 + x1 + x2) / 3;
    centroids[co + 1] = (y0 + y1 + y2) / 3;
    centroids[co + 2] = (z0 + z1 + z2) / 3;
  }

  const maxNodes = Math.max(1, numTris * 2);
  const bounds = new Float32Array(maxNodes * 6);
  const leftFirst = new Int32Array(maxNodes);
  const triCount = new Int32Array(maxNodes);
  let nodeCount = 1;

  const updateNodeBounds = (nodeIdx, first, count) => {
    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    for (let i = 0; i < count; i++) {
      const bo = triIndices[first + i] * 6;
      if (triBounds[bo] < minX) minX = triBounds[bo];
      if (triBounds[bo + 1] < minY) minY = triBounds[bo + 1];
      if (triBounds[bo + 2] < minZ) minZ = triBounds[bo + 2];
      if (triBounds[bo + 3] > maxX) maxX = triBounds[bo + 3];
      if (triBounds[bo + 4] > maxY) maxY = triBounds[bo + 4];
      if (triBounds[bo + 5] > maxZ) maxZ = triBounds[bo + 5];
    }
    const no = nodeIdx * 6;
    bounds[no] = minX;
    bounds[no + 1] = minY;
    bounds[no + 2] = minZ;
    bounds[no + 3] = maxX;
    bounds[no + 4] = maxY;
    bounds[no + 5] = maxZ;
  };

  leftFirst[0] = 0;
  triCount[0] = numTris;
  updateNodeBounds(0, 0, numTris);

  // Iterative stack-based top-down midpoint BVH construction
  const buildStack = [0];
  while (buildStack.length > 0) {
    const nodeIdx = buildStack.pop();
    const first = leftFirst[nodeIdx];
    const count = triCount[nodeIdx];
    if (count <= EXACT_BVH_LEAF_SIZE || nodeCount + 2 > maxNodes) continue;

    let cMinX = Infinity, cMinY = Infinity, cMinZ = Infinity;
    let cMaxX = -Infinity, cMaxY = -Infinity, cMaxZ = -Infinity;
    for (let i = 0; i < count; i++) {
      const co = triIndices[first + i] * 3;
      const cx = centroids[co], cy = centroids[co + 1], cz = centroids[co + 2];
      if (cx < cMinX) cMinX = cx;
      if (cy < cMinY) cMinY = cy;
      if (cz < cMinZ) cMinZ = cz;
      if (cx > cMaxX) cMaxX = cx;
      if (cy > cMaxY) cMaxY = cy;
      if (cz > cMaxZ) cMaxZ = cz;
    }

    const ex = cMaxX - cMinX;
    const ey = cMaxY - cMinY;
    const ez = cMaxZ - cMinZ;
    let axis = 0;
    let extent = ex;
    if (ey > extent) { axis = 1; extent = ey; }
    if (ez > extent) { axis = 2; extent = ez; }
    if (extent < 1e-7) continue;

    const splitPos = (axis === 0 ? (cMinX + cMaxX) : axis === 1 ? (cMinY + cMaxY) : (cMinZ + cMaxZ)) * 0.5;
    let i = first;
    let j = first + count - 1;
    while (i <= j) {
      if (centroids[triIndices[i] * 3 + axis] < splitPos) {
        i++;
      } else {
        const tmp = triIndices[i];
        triIndices[i] = triIndices[j];
        triIndices[j] = tmp;
        j--;
      }
    }

    let leftCount = i - first;
    if (leftCount === 0 || leftCount === count) {
      leftCount = count >> 1;
    }
    const rightCount = count - leftCount;

    const leftIdx = nodeCount++;
    const rightIdx = nodeCount++;
    leftFirst[leftIdx] = first;
    triCount[leftIdx] = leftCount;
    leftFirst[rightIdx] = first + leftCount;
    triCount[rightIdx] = rightCount;
    updateNodeBounds(leftIdx, first, leftCount);
    updateNodeBounds(rightIdx, first + leftCount, rightCount);

    leftFirst[nodeIdx] = leftIdx;
    triCount[nodeIdx] = 0; // internal node (right child is leftIdx + 1)

    buildStack.push(rightIdx, leftIdx);
  }

  return {
    triData,
    triVertCount,
    numTris,
    nodeCount,
    bounds: bounds.subarray(0, nodeCount * 6),
    leftFirst: leftFirst.subarray(0, nodeCount),
    triCount: triCount.subarray(0, nodeCount),
    triIndices,
  };
}

function getExactTriangleBvh(triData, triVertCount, stride = 9, cacheKeyObj = null) {
  const key = cacheKeyObj && typeof cacheKeyObj === 'object' ? cacheKeyObj : triData;
  if (key && typeof key === 'object') {
    const cached = _exactBvhCache.get(key);
    if (cached && cached.triData === triData && cached.triVertCount === triVertCount) {
      return cached;
    }
  }
  const bvh = buildExactTriangleBvh(triData, triVertCount, stride);
  if (key && typeof key === 'object') {
    _exactBvhCache.set(key, bvh);
  }
  return bvh;
}

/**
 * Exact triangle-BVH raycaster operating directly on `ExactFrameBinary`'s `triData`
 * (`Float32Array`, stride 9: x,y,z, nx,ny,nz, r,g,b).
 * Returns closest hit `{ kind, x, y, z, world, normal, t, triIndex }` or null.
 */
export function raycastExactTriangleBvh(
  ray,
  triData,
  triVertCount,
  stride = 9,
  cacheKeyObj = null,
  kind = 'mill3'
) {
  if (!ray || !triData || triVertCount < 3) return null;
  const bvh = getExactTriangleBvh(triData, triVertCount, stride, cacheKeyObj);
  if (!bvh || bvh.nodeCount <= 0) return null;

  const ox = ray.origin[0], oy = ray.origin[1], oz = ray.origin[2];
  const dx = ray.dir[0], dy = ray.dir[1], dz = ray.dir[2];
  const invDx = Math.abs(dx) > 1e-12 ? 1 / dx : Infinity;
  const invDy = Math.abs(dy) > 1e-12 ? 1 / dy : Infinity;
  const invDz = Math.abs(dz) > 1e-12 ? 1 / dz : Infinity;

  const { bounds, leftFirst, triCount, triIndices } = bvh;
  if (_intersectRayNodeAABB(ox, oy, oz, invDx, invDy, invDz, bounds, 0, Infinity) === Infinity) {
    return null;
  }

  let bestT = Infinity;
  let bestTri = -1;
  let bestNx = 0, bestNy = 0, bestNz = 1;

  const stack = new Int32Array(64);
  let sp = 0;
  stack[sp++] = 0;

  while (sp > 0) {
    const nodeIdx = stack[--sp];
    const count = triCount[nodeIdx];
    const lf = leftFirst[nodeIdx];
    if (count > 0) {
      for (let i = 0; i < count; i++) {
        const tIdx = triIndices[lf + i];
        const o0 = tIdx * 3 * stride;
        const o1 = o0 + stride;
        const o2 = o1 + stride;

        const v0x = triData[o0], v0y = triData[o0 + 1], v0z = triData[o0 + 2];
        const e1x = triData[o1] - v0x, e1y = triData[o1 + 1] - v0y, e1z = triData[o1 + 2] - v0z;
        const e2x = triData[o2] - v0x, e2y = triData[o2 + 1] - v0y, e2z = triData[o2 + 2] - v0z;

        const px = dy * e2z - dz * e2y;
        const py = dz * e2x - dx * e2z;
        const pz = dx * e2y - dy * e2x;
        const det = e1x * px + e1y * py + e1z * pz;
        if (Math.abs(det) < 1e-9) continue;

        const invDet = 1 / det;
        const tx = ox - v0x, ty = oy - v0y, tz = oz - v0z;
        const u = (tx * px + ty * py + tz * pz) * invDet;
        if (u < -1e-5 || u > 1 + 1e-5) continue;

        const qx = ty * e1z - tz * e1y;
        const qy = tz * e1x - tx * e1z;
        const qz = tx * e1y - ty * e1x;
        const v = (dx * qx + dy * qy + dz * qz) * invDet;
        if (v < -1e-5 || u + v > 1 + 1e-5) continue;

        const hitT = (e2x * qx + e2y * qy + e2z * qz) * invDet;
        if (hitT < bestT) {
          bestT = hitT;
          bestTri = tIdx;
          if (stride >= 6) {
            const nx = triData[o0 + 3], ny = triData[o0 + 4], nz = triData[o0 + 5];
            const nl = Math.hypot(nx, ny, nz);
            if (nl > 1e-6) {
              bestNx = nx / nl;
              bestNy = ny / nl;
              bestNz = nz / nl;
              continue;
            }
          }
          const cx = e1y * e2z - e1z * e2y;
          const cy = e1z * e2x - e1x * e2z;
          const cz = e1x * e2y - e1y * e2x;
          const cl = Math.hypot(cx, cy, cz) || 1;
          bestNx = cx / cl;
          bestNy = cy / cl;
          bestNz = cz / cl;
        }
      }
    } else {
      const leftIdx = lf;
      const rightIdx = lf + 1;
      const tL = _intersectRayNodeAABB(ox, oy, oz, invDx, invDy, invDz, bounds, leftIdx * 6, bestT);
      const tR = _intersectRayNodeAABB(ox, oy, oz, invDx, invDy, invDz, bounds, rightIdx * 6, bestT);
      if (tL <= tR) {
        if (tR < bestT && sp < stack.length) stack[sp++] = rightIdx;
        if (tL < bestT && sp < stack.length) stack[sp++] = leftIdx;
      } else {
        if (tL < bestT && sp < stack.length) stack[sp++] = leftIdx;
        if (tR < bestT && sp < stack.length) stack[sp++] = rightIdx;
      }
    }
  }

  if (!Number.isFinite(bestT) || bestTri < 0) return null;
  const hx = ox + dx * bestT;
  const hy = oy + dy * bestT;
  const hz = oz + dz * bestT;
  return {
    kind,
    x: hx,
    y: hy,
    z: hz,
    world: [hx, hy, hz],
    normal: [bestNx, bestNy, bestNz],
    t: bestT,
    triIndex: bestTri,
    source: 'part',
    targetLabel: 'Part Surface',
  };
}

/**
 * Normalize `ExactFeatureIndex` JSON emitted by WASM (supports both Rust serde names
 * `planar_faces`/`crease_edges` and compact aliases `planes`/`edges`).
 */
export function normalizeExactFeatureIndex(raw) {
  if (!raw || typeof raw !== 'object') {
    return { planes: [], cylinders: [], chamfers: [], edges: [] };
  }
  const rawPlanes = Array.isArray(raw.planar_faces)
    ? raw.planar_faces
    : Array.isArray(raw.planes)
      ? raw.planes
      : [];
  const rawCyls = Array.isArray(raw.cylinders) ? raw.cylinders : [];
  const rawChamfers = Array.isArray(raw.chamfers) ? raw.chamfers : [];
  const rawEdges = Array.isArray(raw.crease_edges)
    ? raw.crease_edges
    : Array.isArray(raw.edges)
      ? raw.edges
      : [];

  const vec3 = (v, fallback = [0, 0, 0]) =>
    Array.isArray(v) && v.length >= 3
      ? [Number(v[0]) || 0, Number(v[1]) || 0, Number(v[2]) || 0]
      : fallback;

  const normVec3 = (v, fallback = [0, 0, 1]) => {
    const a = vec3(v, fallback);
    const l = Math.hypot(a[0], a[1], a[2]);
    return l > 1e-9 ? [a[0] / l, a[1] / l, a[2] / l] : fallback;
  };

  const planes = rawPlanes.map((p) => ({
    normal: normVec3(p?.normal, [0, 0, 1]),
    origin: vec3(p?.origin_mm ?? p?.origin ?? p?.point, [0, 0, 0]),
    areaMm2: Number(p?.area_mm2 ?? p?.area ?? 0) || 0,
    tag: Number(p?.tag ?? 0) || 0,
  }));

  const cylinders = rawCyls
    .map((c) => {
      const radius = Number(c?.radius_mm ?? c?.radius ?? (c?.diameter_mm != null ? c.diameter_mm * 0.5 : 0)) || 0;
      const axialMin = Number(c?.axial_min_mm ?? c?.axial_min ?? 0) || 0;
      const axialMax = Number(c?.axial_max_mm ?? c?.axial_max ?? axialMin) || 0;
      return {
        axis: normVec3(c?.axis, [0, 0, 1]),
        center: vec3(c?.center_mm ?? c?.center, [0, 0, 0]),
        radiusMm: radius,
        diameterMm: radius * 2,
        axialMinMm: Math.min(axialMin, axialMax),
        axialMaxMm: Math.max(axialMin, axialMax),
        isBore: c?.is_bore !== undefined ? Boolean(c.is_bore) : true,
        tag: Number(c?.tag ?? 3) || 3,
      };
    })
    .filter((c) => c.radiusMm > 1e-4);

  const chamfers = rawChamfers.map((ch) => {
    const normal = normVec3(ch?.normal, [0, 0.70710678, 0.70710678]);
    let bevelDeg = Number(ch?.bevel_angle_deg ?? ch?.angle_deg);
    if (!Number.isFinite(bevelDeg) || bevelDeg <= 0) {
      // Angle of bevel relative to vertical Z axis
      bevelDeg = (Math.acos(clamp(Math.abs(normal[2]), 0, 1)) * 180) / Math.PI;
    }
    return {
      normal,
      origin: vec3(ch?.origin_mm ?? ch?.origin ?? ch?.point, [0, 0, 0]),
      bevelAngleDeg: bevelDeg,
      areaMm2: Number(ch?.area_mm2 ?? ch?.area ?? 0) || 0,
    };
  });

  const edges = rawEdges
    .map((e) => ({
      a: vec3(e?.a_mm ?? e?.a, null),
      b: vec3(e?.b_mm ?? e?.b, null),
      dihedralDeg: Number(e?.dihedral_deg ?? 90) || 90,
    }))
    .filter((e) => e.a && e.b);

  return { planes, cylinders, chamfers, edges };
}

function _buildSteepestSlopeEdge(point, normal, refAxis = [0, 0, 1], halfLen = 4.0) {
  const nx = normal[0], ny = normal[1], nz = normal[2];
  const dot = refAxis[0] * nx + refAxis[1] * ny + refAxis[2] * nz;
  let tx = refAxis[0] - dot * nx;
  let ty = refAxis[1] - dot * ny;
  let tz = refAxis[2] - dot * nz;
  let tl = Math.hypot(tx, ty, tz);
  if (tl < 1e-4) {
    // Normal is parallel to refAxis -> pick perpendicular horizontal tangent
    const alt = Math.abs(nx) < 0.8 ? [1, 0, 0] : [0, 1, 0];
    const ad = alt[0] * nx + alt[1] * ny + alt[2] * nz;
    tx = alt[0] - ad * nx;
    ty = alt[1] - ad * ny;
    tz = alt[2] - ad * nz;
    tl = Math.hypot(tx, ty, tz) || 1;
  }
  tx /= tl; ty /= tl; tz /= tl;
  return {
    a: [point[0] - tx * halfLen, point[1] - ty * halfLen, point[2] - tz * halfLen],
    b: [point[0] + tx * halfLen, point[1] + ty * halfLen, point[2] + tz * halfLen],
  };
}

function _formatExactHit(pt, { kind, depth, label, source, snapped, snapEdge = null, extra = null }) {
  const [x, y, z] = pt;
  if (kind === 'lathe3d') {
    const r = Math.hypot(y, z);
    return {
      kind: 'lathe3d',
      z: x,
      r,
      dia: r * 2,
      rSigned: z >= 0 ? r : -r,
      world: [x, y, z],
      t: depth,
      source,
      targetLabel: label,
      snapped,
      snapEdge,
      ...(extra || {}),
    };
  }
  return {
    kind,
    x,
    y,
    z,
    world: [x, y, z],
    t: depth,
    source,
    targetLabel: label,
    snapped,
    snapEdge,
    ...(extra || {}),
  };
}

/**
 * Snap a cursor/ray to analytical `ExactFeatureIndex` features:
 * - Bore/boss cylinder centerlines & exact diameters (`Ø9.100 mm`)
 * - Exact 45° chamfer bevel planes (with steepest-slope `snapEdge` & `planeNormal` for Angle mode)
 * - Exact planar faces (projected onto analytical plane)
 * - Exact crisp crease edges & endpoints
 */
export function snapToExactFeatures({
  mx,
  my,
  projectFn,
  exactFeatures,
  surfaceHit = null,
  snapPx = 10,
  kind = 'mill3',
  preferEdges = false,
}) {
  if (typeof projectFn !== 'function' || !exactFeatures) return null;
  const idx = normalizeExactFeatureIndex(exactFeatures);
  const surfT = surfaceHit && Number.isFinite(surfaceHit.t) ? surfaceHit.t : Infinity;
  const occTol = 2.0;

  // 1. Cylinder Bore / Boss Centerline & Diameter Snap (highest priority when near centerline or hitting bore wall)
  let bestCyl = null;
  let bestCylDist = Math.max(snapPx, 11);
  for (let i = 0; i < idx.cylinders.length; i++) {
    const cyl = idx.cylinders[i];
    const [cx, cy, cz] = cyl.center;
    const [ax, ay, az] = cyl.axis;
    const pMin = [cx + ax * cyl.axialMinMm, cy + ay * cyl.axialMinMm, cz + az * cyl.axialMinMm];
    const pMax = [cx + ax * cyl.axialMaxMm, cy + ay * cyl.axialMaxMm, cz + az * cyl.axialMaxMm];
    const pMid = [
      (pMin[0] + pMax[0]) * 0.5,
      (pMin[1] + pMax[1]) * 0.5,
      (pMin[2] + pMax[2]) * 0.5,
    ];
    const diaStr = `Ø${cyl.diameterMm.toFixed(3)} mm`;
    const label = `${cyl.isBore ? 'Bore' : 'Boss'} ${diaStr}`;
    const snapped = cyl.isBore ? 'bore_center' : 'boss_center';
    const axisEdge = Math.hypot(pMax[0] - pMin[0], pMax[1] - pMin[1], pMax[2] - pMin[2]) > 0.2
      ? { a: pMin, b: pMax, label: `${label} Axis`, source: 'part' }
      : {
          a: [cx - ax * 5, cy - ay * 5, cz - az * 5],
          b: [cx + ax * 5, cy + ay * 5, cz + az * 5],
          label: `${label} Axis`,
          source: 'part',
        };

    // Check top/bottom/mid centerline points in screen space
    for (const cPt of [pMax, pMin, pMid]) {
      const sp = projectFn(cPt[0], cPt[1], cPt[2]);
      if (!sp) continue;
      const d = Math.hypot(mx - sp[0], my - sp[1]);
      if (d <= bestCylDist && sp[2] <= surfT + Math.max(occTol, cyl.radiusMm * 2.2)) {
        bestCylDist = d;
        bestCyl = { pt: cPt, depth: sp[2], label, snapped, cyl, axisEdge };
      }
    }

    // Also check if surfaceHit directly struck this cylinder's barrel wall -> offer centerline snap with diameter readout
    if (surfaceHit && surfaceHit.source === 'part' && surfaceHit.world) {
      const [hx, hy, hz] = surfaceHit.world;
      const rx = hx - cx, ry = hy - cy, rz = hz - cz;
      const s = rx * ax + ry * ay + rz * az;
      if (s >= cyl.axialMinMm - 0.15 && s <= cyl.axialMaxMm + 0.15) {
        const px = cx + ax * s, py = cy + ay * s, pz = cz + az * s;
        const radialDist = Math.hypot(hx - px, hy - py, hz - pz);
        const radTol = Math.max(0.12, cyl.radiusMm * 0.04);
        if (Math.abs(radialDist - cyl.radiusMm) <= radTol) {
          const spAxis = projectFn(px, py, pz);
          if (spAxis) {
            const dAxis = Math.hypot(mx - spAxis[0], my - spAxis[1]);
            // Snap to bore/boss axis when cursor is within 1.35x snapPx of axis or on a small bore
            if (dAxis <= Math.max(bestCylDist, snapPx * 1.35) || cyl.radiusMm <= 6.0) {
              const effectiveD = Math.min(dAxis, snapPx * 0.65);
              if (effectiveD < bestCylDist) {
                bestCylDist = effectiveD;
                bestCyl = { pt: [px, py, pz], depth: surfaceHit.t, label, snapped, cyl, axisEdge };
              }
            }
          }
        }
      }
    }
  }

  if (bestCyl) {
    return _formatExactHit(bestCyl.pt, {
      kind,
      depth: bestCyl.depth,
      label: bestCyl.label,
      source: 'part',
      snapped: bestCyl.snapped,
      snapEdge: bestCyl.axisEdge,
      extra: {
        diameterMm: bestCyl.cyl.diameterMm,
        radiusMm: bestCyl.cyl.radiusMm,
        feature: {
          kind: 'cylinder',
          isBore: bestCyl.cyl.isBore,
          diameterMm: bestCyl.cyl.diameterMm,
          radiusMm: bestCyl.cyl.radiusMm,
          axis: bestCyl.cyl.axis,
          center: bestCyl.cyl.center,
        },
      },
    });
  }

  // 2. Exact Chamfer Bevel Plane Snap (crucial for 0.3mm 45° chamfers & Angle mode!)
  if (surfaceHit && surfaceHit.source === 'part' && surfaceHit.world && idx.chamfers.length > 0) {
    const [hx, hy, hz] = surfaceHit.world;
    const sn = surfaceHit.normal;
    let matchedChamfer = null;
    let bestChamferErr = 0.18;
    for (let i = 0; i < idx.chamfers.length; i++) {
      const ch = idx.chamfers[i];
      const [nx, ny, nz] = ch.normal;
      const [ox, oy, oz] = ch.origin;
      const planeDist = Math.abs((hx - ox) * nx + (hy - oy) * ny + (hz - oz) * nz);
      if (planeDist > bestChamferErr) continue;
      if (sn) {
        const ndot = Math.abs(sn[0] * nx + sn[1] * ny + sn[2] * nz);
        if (ndot < 0.90) continue;
      }
      bestChamferErr = planeDist;
      matchedChamfer = ch;
    }
    if (matchedChamfer) {
      const [nx, ny, nz] = matchedChamfer.normal;
      const [ox, oy, oz] = matchedChamfer.origin;
      const signedDist = (hx - ox) * nx + (hy - oy) * ny + (hz - oz) * nz;
      const projPt = [hx - signedDist * nx, hy - signedDist * ny, hz - signedDist * nz];
      const slopeSeg = _buildSteepestSlopeEdge(projPt, matchedChamfer.normal, [0, 0, 1], 4.0);
      const label = `Chamfer ${matchedChamfer.bevelAngleDeg.toFixed(1)}°`;
      return _formatExactHit(projPt, {
        kind,
        depth: surfaceHit.t,
        label,
        source: 'part',
        snapped: 'chamfer',
        snapEdge: { a: slopeSeg.a, b: slopeSeg.b, label, source: 'part', planeNormal: matchedChamfer.normal },
        extra: {
          bevelAngleDeg: matchedChamfer.bevelAngleDeg,
          planeNormal: matchedChamfer.normal,
          feature: {
            kind: 'chamfer',
            bevelAngleDeg: matchedChamfer.bevelAngleDeg,
            normal: matchedChamfer.normal,
            origin: matchedChamfer.origin,
          },
        },
      });
    }
  }

  // 3. Exact Crisp Crease Edges & Corner Endpoints
  if (idx.edges.length > 0) {
    let bestCorner = null;
    let bestCornerDist = Math.min(snapPx, preferEdges ? 7.5 : 9.5);
    let bestEdge = null;
    let bestEdgeDist = snapPx;

    for (let i = 0; i < idx.edges.length; i++) {
      const e = idx.edges[i];
      const segLen = Math.hypot(e.b[0] - e.a[0], e.b[1] - e.a[1], e.b[2] - e.a[2]);
      if (segLen < 0.05) continue;
      const spA = projectFn(e.a[0], e.a[1], e.a[2]);
      const spB = projectFn(e.b[0], e.b[1], e.b[2]);
      if (!spA || !spB) continue;

      const res = closestPointOnSeg2D(mx, my, spA[0], spA[1], spB[0], spB[1]);
      if (res.dist <= bestEdgeDist) {
        const depth = spA[2] + (spB[2] - spA[2]) * res.t;
        if (depth <= surfT + occTol) {
          bestEdgeDist = res.dist;
          const pt = [
            e.a[0] + (e.b[0] - e.a[0]) * res.t,
            e.a[1] + (e.b[1] - e.a[1]) * res.t,
            e.a[2] + (e.b[2] - e.a[2]) * res.t,
          ];
          bestEdge = {
            pt,
            depth,
            label: 'Exact Edge',
            snapped: 'edge',
            snapEdge: segLen >= 0.3 ? { a: e.a, b: e.b, label: 'Exact Edge', source: 'part' } : null,
          };
        }
      }

      if (segLen >= 1.5) {
        for (const endPt of [e.a, e.b]) {
          const sp = endPt === e.a ? spA : spB;
          const d = Math.hypot(mx - sp[0], my - sp[1]);
          if (d <= bestCornerDist && sp[2] <= surfT + occTol) {
            bestCornerDist = d;
            bestCorner = { pt: endPt, depth: sp[2], label: 'Exact Corner', snapped: 'corner', snapEdge: null };
          }
        }
      }
    }

    const chosen = (preferEdges && bestEdge && bestEdge.snapEdge && (!bestCorner || bestCornerDist > 5.5))
      ? bestEdge
      : (bestCorner || bestEdge);
    if (chosen) {
      return _formatExactHit(chosen.pt, {
        kind,
        depth: chosen.depth,
        label: chosen.label,
        source: 'part',
        snapped: chosen.snapped,
        snapEdge: chosen.snapEdge,
      });
    }
  }

  // 4. Exact Planar Face Projection (gives exact analytical Z/X/Y + planeNormal for Angle mode!)
  if (surfaceHit && surfaceHit.source === 'part' && surfaceHit.world && idx.planes.length > 0) {
    const [hx, hy, hz] = surfaceHit.world;
    const sn = surfaceHit.normal;
    let matchedPlane = null;
    let bestPlaneErr = 0.10;
    for (let i = 0; i < idx.planes.length; i++) {
      const pl = idx.planes[i];
      const [nx, ny, nz] = pl.normal;
      const [ox, oy, oz] = pl.origin;
      const planeDist = Math.abs((hx - ox) * nx + (hy - oy) * ny + (hz - oz) * nz);
      if (planeDist > bestPlaneErr) continue;
      if (sn) {
        const ndot = Math.abs(sn[0] * nx + sn[1] * ny + sn[2] * nz);
        if (ndot < 0.94) continue;
      }
      bestPlaneErr = planeDist;
      matchedPlane = pl;
    }
    if (matchedPlane) {
      const [nx, ny, nz] = matchedPlane.normal;
      const [ox, oy, oz] = matchedPlane.origin;
      const signedDist = (hx - ox) * nx + (hy - oy) * ny + (hz - oz) * nz;
      const projPt = [hx - signedDist * nx, hy - signedDist * ny, hz - signedDist * nz];
      const slopeSeg = _buildSteepestSlopeEdge(projPt, matchedPlane.normal, [0, 0, 1], 4.0);
      const label = Math.abs(nz) > 0.98 ? 'Planar Face (XY)' : 'Planar Wall';
      return _formatExactHit(projPt, {
        kind,
        depth: surfaceHit.t,
        label,
        source: 'part',
        snapped: 'plane',
        snapEdge: { a: slopeSeg.a, b: slopeSeg.b, label, source: 'part', planeNormal: matchedPlane.normal },
        extra: {
          planeNormal: matchedPlane.normal,
          feature: {
            kind: 'plane',
            normal: matchedPlane.normal,
            origin: matchedPlane.origin,
            tag: matchedPlane.tag,
          },
        },
      });
    }
  }

  return null;
}

/**
 * Exact 3D Amanatides-Woo DDA voxel raycaster for 5-Axis / Mill-Turn volumetric voxel mode.
 */
export function raycastVoxelGrid(ray, M5, voxelsBytes) {
  if (!M5 || !voxelsBytes || !M5.stock_min || !M5.stock_max) return null;
  const nx = M5.nx | 0;
  const ny = M5.ny | 0;
  const nz = M5.nz | 0;
  if (nx <= 0 || ny <= 0 || nz <= 0) return null;

  const [xMin, yMin, zMin] = M5.stock_min;
  const [xMax, yMax, zMax] = M5.stock_max;
  const hitBox = intersectRayAABB(ray.origin, ray.dir, M5.stock_min, M5.stock_max);
  if (!hitBox) return null;

  const dx = (xMax - xMin) / nx;
  const dy = (yMax - yMin) / ny;
  const dz = (zMax - zMin) / nz;
  const strideZ = nx * ny;
  const maxBytes = voxelsBytes.length;

  const isOccupied = (ix, iy, iz) => {
    if (ix < 0 || ix >= nx || iy < 0 || iy >= ny || iz < 0 || iz >= nz) return false;
    const idx = iz * strideZ + iy * nx + ix;
    const bIdx = idx >> 3;
    if (bIdx >= maxBytes) return false;
    return ((voxelsBytes[bIdx] >> (idx & 7)) & 1) === 1;
  };

  let tCurr = hitBox[0] + 1e-5;
  const tEnd = hitBox[1];
  const sx = ray.origin[0] + ray.dir[0] * tCurr;
  const sy = ray.origin[1] + ray.dir[1] * tCurr;
  const sz = ray.origin[2] + ray.dir[2] * tCurr;

  let ix = clamp(Math.floor((sx - xMin) / dx), 0, nx - 1);
  let iy = clamp(Math.floor((sy - yMin) / dy), 0, ny - 1);
  let iz = clamp(Math.floor((sz - zMin) / dz), 0, nz - 1);

  const stepX = ray.dir[0] > 0 ? 1 : ray.dir[0] < 0 ? -1 : 0;
  const stepY = ray.dir[1] > 0 ? 1 : ray.dir[1] < 0 ? -1 : 0;
  const stepZ = ray.dir[2] > 0 ? 1 : ray.dir[2] < 0 ? -1 : 0;

  const tDeltaX = stepX !== 0 ? Math.abs(dx / ray.dir[0]) : Infinity;
  const tDeltaY = stepY !== 0 ? Math.abs(dy / ray.dir[1]) : Infinity;
  const tDeltaZ = stepZ !== 0 ? Math.abs(dz / ray.dir[2]) : Infinity;

  let tMaxX = stepX > 0
    ? tCurr + (xMin + (ix + 1) * dx - sx) / ray.dir[0]
    : stepX < 0
      ? tCurr + (xMin + ix * dx - sx) / ray.dir[0]
      : Infinity;
  let tMaxY = stepY > 0
    ? tCurr + (yMin + (iy + 1) * dy - sy) / ray.dir[1]
    : stepY < 0
      ? tCurr + (yMin + iy * dy - sy) / ray.dir[1]
      : Infinity;
  let tMaxZ = stepZ > 0
    ? tCurr + (zMin + (iz + 1) * dz - sz) / ray.dir[2]
    : stepZ < 0
      ? tCurr + (zMin + iz * dz - sz) / ray.dir[2]
      : Infinity;

  const maxIter = nx + ny + nz + 8;
  for (let iter = 0; iter < maxIter; iter++) {
    if (isOccupied(ix, iy, iz)) {
      const hitT = iter === 0 ? hitBox[0] : tCurr;
      const hx = clamp(ray.origin[0] + ray.dir[0] * hitT, xMin, xMax);
      const hy = clamp(ray.origin[1] + ray.dir[1] * hitT, yMin, yMax);
      const hz = clamp(ray.origin[2] + ray.dir[2] * hitT, zMin, zMax);
      return {
        kind: 'mill5',
        x: hx,
        y: hy,
        z: hz,
        world: [hx, hy, hz],
        t: hitT,
      };
    }
    if (tMaxX <= tMaxY && tMaxX <= tMaxZ) {
      tCurr = tMaxX;
      tMaxX += tDeltaX;
      ix += stepX;
    } else if (tMaxY <= tMaxZ) {
      tCurr = tMaxY;
      tMaxY += tDeltaY;
      iy += stepY;
    } else {
      tCurr = tMaxZ;
      tMaxZ += tDeltaZ;
      iz += stepZ;
    }
    if (tCurr > tEnd + 1e-4 || ix < 0 || ix >= nx || iy < 0 || iy >= ny || iz < 0 || iz >= nz) {
      break;
    }
  }
  return null;
}

/**
 * Fallback raycast against a 5-Axis / Mill-Turn stock bounding cylinder or box.
 */
export function raycastStockFallback(ray, M5) {
  if (!M5 || !M5.stock_min || !M5.stock_max) return null;
  const [xMin, yMin, zMin] = M5.stock_min;
  const [xMax, yMax, zMax] = M5.stock_max;
  const hit = intersectRayAABB(ray.origin, ray.dir, M5.stock_min, M5.stock_max);
  if (!hit) return null;

  const isCyl =
    M5.stock_form === 'cylinder' ||
    M5.stock_form === 'tube' ||
    M5.stock_form === 'mill_turn_bar' ||
    M5.stock_form === 'mill_turn_tube' ||
    M5.stock_form === 'mill_turn_hex_bar';

  if (isCyl) {
    const scx = (xMin + xMax) * 0.5;
    const scy = (yMin + yMax) * 0.5;
    const rad = Math.max(xMax - xMin, yMax - yMin) * 0.5;
    const ox = ray.origin[0] - scx;
    const oy = ray.origin[1] - scy;
    const dx = ray.dir[0];
    const dy = ray.dir[1];
    let bestT = Infinity;

    // Cylinder side
    const a = dx * dx + dy * dy;
    if (a > 1e-10) {
      const b = 2 * (ox * dx + oy * dy);
      const c = ox * ox + oy * oy - rad * rad;
      const disc = b * b - 4 * a * c;
      if (disc >= 0) {
        const s = Math.sqrt(disc);
        for (const t of [(-b - s) / (2 * a), (-b + s) / (2 * a)]) {
          const z = ray.origin[2] + ray.dir[2] * t;
          if (z >= zMin - 1e-4 && z <= zMax + 1e-4 && t < bestT) bestT = t;
        }
      }
    }
    // End caps
    if (Math.abs(ray.dir[2]) > 1e-9) {
      for (const zCap of [zMin, zMax]) {
        const t = (zCap - ray.origin[2]) / ray.dir[2];
        const px = ray.origin[0] + ray.dir[0] * t - scx;
        const py = ray.origin[1] + ray.dir[1] * t - scy;
        if (px * px + py * py <= rad * rad + 1e-4 && t < bestT) bestT = t;
      }
    }
    if (!Number.isFinite(bestT)) return null;
    const hx = ray.origin[0] + ray.dir[0] * bestT;
    const hy = ray.origin[1] + ray.dir[1] * bestT;
    const hz = ray.origin[2] + ray.dir[2] * bestT;
    return { kind: 'mill5', x: hx, y: hy, z: hz, world: [hx, hy, hz], t: bestT };
  }

  const t = hit[0];
  const hx = clamp(ray.origin[0] + ray.dir[0] * t, xMin, xMax);
  const hy = clamp(ray.origin[1] + ray.dir[1] * t, yMin, yMax);
  const hz = clamp(ray.origin[2] + ray.dir[2] * t, zMin, zMax);
  return { kind: 'mill5', x: hx, y: hy, z: hz, world: [hx, hy, hz], t };
}

/**
 * Sample lathe OD/ID profile radii at axial coordinate z with step-aware interpolation.
 */
function sampleLatheProfile(zBins, od, id, z) {
  const n = zBins.length;
  if (n < 2) return null;
  const z0 = zBins[0];
  const zN = zBins[n - 1];
  if (z < z0 - 1e-4 || z > zN + 1e-4) return null;

  // Binary search bracket
  const zc = clamp(z, z0, zN);
  let lo = 0;
  let hi = n - 1;
  while (hi - lo > 1) {
    const mid = (lo + hi) >> 1;
    if (zBins[mid] <= zc) lo = mid;
    else hi = mid;
  }
  const dz = zBins[hi] - zBins[lo];
  const frac = dz > 1e-9 ? clamp((zc - zBins[lo]) / dz, 0, 1) : 0;

  const od0 = od[lo] || 0;
  const od1 = od[hi] || 0;
  const id0 = id ? (id[lo] || 0) : 0;
  const id1 = id ? (id[hi] || 0) : 0;

  const stepThresh = Math.max(0.25, dz * 1.5);
  const rOd = Math.abs(od1 - od0) <= stepThresh ? od0 + (od1 - od0) * frac : (frac < 0.5 ? od0 : od1);
  const rId = Math.abs(id1 - id0) <= stepThresh ? id0 + (id1 - id0) * frac : (frac < 0.5 ? id0 : id1);
  return { rOd, rId };
}

/**
 * Raycast against the 3D Lathe 270° Revolved Cutaway solid (X_world = Z_lathe,
 * Y_world = r*cos(a), Z_world = r*sin(a), open cutaway wedge is y < 0 && z > 0).
 * Tests exact analytic intersections with both cutaway planes plus ray-marching +
 * 16-step binary search against the revolved OD/ID solid, returning the closest hit.
 */
export function raycastLathe3DCutaway(ray, L, od, id) {
  if (!L || !od || !L.z_bins || L.z_bins.length < 2) return null;
  const zBins = L.z_bins;
  const n = zBins.length;
  const zMin = zBins[0];
  const zMax = zBins[n - 1];

  const isHex = L.stock_form === 'hex_bar' && Number.isFinite(L.stock_across_flats_mm) && L.stock_across_flats_mm > 0;
  const hexFlatR = isHex ? L.stock_across_flats_mm * 0.5 : Infinity;
  const hexRadiusAt = (theta) => {
    if (!isHex) return Infinity;
    const sector = Math.PI / 3;
    const mod = ((theta % sector) + sector) % sector;
    const delta = mod - Math.PI / 6;
    return hexFlatR / Math.max(Math.cos(delta), 1e-6);
  };

  let maxR = (L.stock_dia_mm || 40) * 0.5;
  for (let i = 0; i < n; i++) {
    if (od[i] > maxR) maxR = od[i];
  }
  maxR += 0.2;

  const hitBox = intersectRayAABB(
    ray.origin,
    ray.dir,
    [zMin - 0.05, -maxR, -maxR],
    [zMax + 0.05, maxR, maxR]
  );
  if (!hitBox) return null;

  let bestT = Infinity;
  let bestSurface = 'od';

  // 1. Exact analytic cutaway plane 1: y = 0, z >= 0 (upper vertical cutaway face)
  if (Math.abs(ray.dir[1]) > 1e-8) {
    const t = -ray.origin[1] / ray.dir[1];
    const px = ray.origin[0] + ray.dir[0] * t;
    const pz = ray.origin[2] + ray.dir[2] * t;
    if (pz >= -1e-4 && px >= zMin - 1e-4 && px <= zMax + 1e-4) {
      const prof = sampleLatheProfile(zBins, od, id, px);
      if (prof && prof.rOd - prof.rId > 0.04) {
        const effOd = isHex ? Math.min(prof.rOd, hexRadiusAt(Math.PI * 0.5)) : prof.rOd;
        if (pz >= prof.rId - 0.02 && pz <= effOd + 0.02 && t < bestT) {
          bestT = t;
          bestSurface = 'cutaway';
        }
      }
    }
  }

  // 2. Exact analytic cutaway plane 2: z = 0, y <= 0 (front horizontal cutaway face)
  if (Math.abs(ray.dir[2]) > 1e-8) {
    const t = -ray.origin[2] / ray.dir[2];
    const px = ray.origin[0] + ray.dir[0] * t;
    const py = ray.origin[1] + ray.dir[1] * t;
    if (py <= 1e-4 && px >= zMin - 1e-4 && px <= zMax + 1e-4) {
      const prof = sampleLatheProfile(zBins, od, id, px);
      if (prof && prof.rOd - prof.rId > 0.04) {
        const r = -py;
        const effOd = isHex ? Math.min(prof.rOd, hexRadiusAt(Math.PI)) : prof.rOd;
        if (r >= prof.rId - 0.02 && r <= effOd + 0.02 && t < bestT) {
          bestT = t;
          bestSurface = 'cutaway';
        }
      }
    }
  }

  // 3. Revolved 270° solid ray-march + 16-step binary search
  const isInsideSolid = (t) => {
    const px = ray.origin[0] + ray.dir[0] * t;
    const py = ray.origin[1] + ray.dir[1] * t;
    const pz = ray.origin[2] + ray.dir[2] * t;
    if (px < zMin - 1e-4 || px > zMax + 1e-4) return false;
    // Open 90° cutaway wedge: y < 0 && z > 0
    if (py < -1e-4 && pz > 1e-4) return false;
    const prof = sampleLatheProfile(zBins, od, id, px);
    if (!prof || prof.rOd - prof.rId <= 0.04) return false;
    const r = Math.hypot(py, pz);
    const effOd = isHex ? Math.min(prof.rOd, hexRadiusAt(Math.atan2(pz, py))) : prof.rOd;
    return r >= prof.rId - 1e-4 && r <= effOd + 1e-4;
  };

  const tEnter = hitBox[0];
  const tExit = Math.min(hitBox[1], bestT);
  if (tExit >= tEnter) {
    const spanT = Math.max(1e-4, tExit - tEnter);
    const binSize = L.bin_size_mm || 0.15;
    const dtRaw = Math.min(binSize, 0.35) * 0.75;
    const steps = Math.max(40, Math.min(800, Math.ceil(spanT / Math.max(dtRaw, 0.03))));
    const dt = spanT / steps;

    if (isInsideSolid(tEnter + Math.min(1e-4, dt * 0.25))) {
      if (tEnter < bestT) {
        bestT = tEnter;
        bestSurface = 'revolved';
      }
    } else {
      let tPrev = tEnter;
      for (let i = 1; i <= steps; i++) {
        const tCurr = i === steps ? tExit : tEnter + i * dt;
        if (isInsideSolid(tCurr)) {
          let lo = tPrev;
          let hi = tCurr;
          for (let it = 0; it < 16; it++) {
            const mid = 0.5 * (lo + hi);
            if (isInsideSolid(mid)) hi = mid;
            else lo = mid;
          }
          if (hi < bestT) {
            bestT = hi;
            bestSurface = 'revolved';
          }
          break;
        }
        tPrev = tCurr;
      }
    }
  }

  if (!Number.isFinite(bestT)) return null;
  const hx = clamp(ray.origin[0] + ray.dir[0] * bestT, zMin, zMax);
  const hy = ray.origin[1] + ray.dir[1] * bestT;
  const hz = ray.origin[2] + ray.dir[2] * bestT;
  const r = Math.hypot(hy, hz);
  return {
    kind: 'lathe3d',
    z: hx,
    r,
    dia: r * 2,
    rSigned: hz >= 0 ? r : -r,
    world: [hx, hy, hz],
    surface: bestSurface,
    t: bestT,
  };
}

/**
 * Closest point on a 2D segment (ax, ay)-(bx, by) to (px, py).
 */
function closestPointOnSeg2D(px, py, ax, ay, bx, by) {
  const vx = bx - ax;
  const vy = by - ay;
  const len2 = vx * vx + vy * vy;
  const t = len2 > 1e-9 ? clamp(((px - ax) * vx + (py - ay) * vy) / len2, 0, 1) : 0;
  const cx = ax + t * vx;
  const cy = ay + t * vy;
  return { x: cx, y: cy, t, dist: Math.hypot(px - cx, py - cy) };
}

/* ============================================================================
 * WORKHOLDING FIXTURE GEOMETRY, RAYCASTING & FEATURE SNAPPING
 * Exact coordinate parity with web/clearnc-cad.js & web/clearnc-visualizer.js
 * ============================================================================ */

function contourBounds2D(c) {
  if (!c) return null;
  if (c.shape === 'rect') {
    const cx = c.cx || 0, cy = c.cy || 0, hw = (c.w || 20) * 0.5, hh = (c.h || 20) * 0.5;
    return { xMin: cx - hw, xMax: cx + hw, yMin: cy - hh, yMax: cy + hh };
  }
  if (c.shape === 'circle') {
    const cx = c.cx || 0, cy = c.cy || 0, r = (c.dia || 20) * 0.5;
    return { xMin: cx - r, xMax: cx + r, yMin: cy - r, yMax: cy + r };
  }
  if (c.shape === 'slot') {
    const x1 = Array.isArray(c.from) ? c.from[0] : (c.x1 ?? 0);
    const y1 = Array.isArray(c.from) ? c.from[1] : (c.y1 ?? 0);
    const x2 = Array.isArray(c.to) ? c.to[0] : (c.x2 ?? x1);
    const y2 = Array.isArray(c.to) ? c.to[1] : (c.y2 ?? y1);
    const r = (c.width || 8) * 0.5;
    return {
      xMin: Math.min(x1, x2) - r,
      xMax: Math.max(x1, x2) + r,
      yMin: Math.min(y1, y2) - r,
      yMax: Math.max(y1, y2) + r,
    };
  }
  if (c.shape === 'polygon' && Array.isArray(c.pts) && c.pts.length >= 3) {
    let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
    for (const p of c.pts) {
      if (p[0] < xMin) xMin = p[0];
      if (p[0] > xMax) xMax = p[0];
      if (p[1] < yMin) yMin = p[1];
      if (p[1] > yMax) yMax = p[1];
    }
    return { xMin, xMax, yMin, yMax };
  }
  return null;
}

function makeBoxPrim(x0, x1, y0, y1, z0, z1, label, category, faceLabels = {}) {
  const minX = Math.min(x0, x1), maxX = Math.max(x0, x1);
  const minY = Math.min(y0, y1), maxY = Math.max(y0, y1);
  const minZ = Math.min(z0, z1), maxZ = Math.max(z0, z1);
  if (maxX - minX <= 1e-4 || maxY - minY <= 1e-4 || maxZ - minZ <= 1e-4) return null;
  return {
    type: 'box',
    min: [minX, minY, minZ],
    max: [maxX, maxY, maxZ],
    label,
    category,
    faceLabels,
  };
}

function makeCylinderPrim(axis, c0, c1, u0, u1, r, label, category, faceLabels = {}) {
  const lo = Math.min(u0, u1);
  const hi = Math.max(u0, u1);
  if (!(r > 1e-4) || hi - lo <= 1e-4) return null;
  return {
    type: 'cylinder',
    axis, // 'z' (center=(c0,c1), z in [lo,hi]) or 'x' (center=(c0,c1)=(cy,cz), x in [lo,hi])
    c0,
    c1,
    lo,
    hi,
    r,
    label,
    category,
    faceLabels,
  };
}

function makeConeXPrim(x0, x1, r0, r1, label, category, faceLabels = {}) {
  if (x1 <= x0 + 1e-4 || (r0 <= 1e-4 && r1 <= 1e-4)) return null;
  return {
    type: 'cone_x',
    x0,
    x1,
    r0: Math.max(0, r0),
    r1: Math.max(0, r1),
    label,
    category,
    faceLabels,
  };
}

/**
 * Build an oriented 3D box for a radially-aligned chuck jaw.
 * When `axialAxis === 'x'` (Lathe 3D / INTEGREX machine base):
 *   axial = [1,0,0], radial = [0, cos(a), sin(a)], tangent = [0, -sin(a), cos(a)]
 * When `axialAxis === 'z'` (INTEGREX part-space main chuck):
 *   axial = [0,0,1], radial = [cos(a), sin(a), 0], tangent = [-sin(a), cos(a), 0]
 */
function makeRotatedJawPrim(axialAxis, angleRad, rIn, rOut, halfThick, aLo, aHi, label, category, faceLabels = {}, space = 'part') {
  const ca = Math.cos(angleRad);
  const sa = Math.sin(angleRad);
  const rMid = (rIn + rOut) * 0.5;
  const rHalf = Math.abs(rOut - rIn) * 0.5;
  const aMid = (aLo + aHi) * 0.5;
  const aHalf = Math.abs(aHi - aLo) * 0.5;
  if (rHalf <= 1e-4 || aHalf <= 1e-4 || halfThick <= 1e-4) return null;

  if (axialAxis === 'x') {
    const ux = [1, 0, 0];
    const uy = [0, ca, sa];
    const uz = [0, -sa, ca];
    const center = [aMid, ca * rMid, sa * rMid];
    return {
      type: 'obb',
      center,
      axes: [ux, uy, uz],
      half: [aHalf, rHalf, halfThick],
      label,
      category,
      faceLabels,
      space,
    };
  }
  const ux = [ca, sa, 0];
  const uy = [-sa, ca, 0];
  const uz = [0, 0, 1];
  const center = [ca * rMid, sa * rMid, aMid];
  return {
    type: 'obb',
    center,
    axes: [ux, uy, uz],
    half: [rHalf, halfThick, aHalf],
    label,
    category,
    faceLabels,
    space,
  };
}

/**
 * Build exact analytical 3D fixture primitives for 3-Axis Mill setups:
 * - Hard vise jaws (+Y fixed & -Y movable) honoring front_jaw_y_mm / rear_jaw_y_mm / jaw_top_z_mm & reseat
 * - Steel parallels
 * - Reusable vise work stop
 * - Stepped 3D soft jaws
 * - Angle plates
 * - Low-profile end toe clamps
 * - Machined subplate & cylindrical dowel locating pins
 * - Strap clamps (nose, outboard bar, heel riser) & protruding threaded studs (is_stud or stud_z_top/stud_dia)
 */
export function buildMill3FixturePrimitives(M, fullCount = 0, opts = null) {
  const out = [];
  if (!M || !Array.isArray(M.stock_min) || !Array.isArray(M.stock_max)) return out;
  const [xMin, yMin, zMin] = M.stock_min;
  const [xMax, yMax, zMax] = M.stock_max;
  const count = Number.isFinite(fullCount) ? fullCount : 0;

  const reseated = M.reseat_at_segment != null && count >= M.reseat_at_segment;
  const inhBounds = contourBounds2D(M.cad?.inherited_outer);

  const closedYMax = typeof M.rear_jaw_y_mm === 'number' ? M.rear_jaw_y_mm : yMax;
  const closedYMin = typeof M.front_jaw_y_mm === 'number' ? M.front_jaw_y_mm : yMin;
  const push = (p) => { if (p) out.push(p); };

  // 0. Explicit Under-Part Risers, Parallels & Stage Support Blocks
  const rawUnderSupports = opts?.underSupports ?? resolveUnderSupports(M, opts?.setup ?? null, opts?.sim ?? null);
  const activeUnderSupports = filterActiveUnderSupports(rawUnderSupports, {
    fxCount: count,
    activeStageName: opts?.activeStageName ?? null,
    setup: opts?.setup ?? null,
  });
  for (const sup of activeUnderSupports) {
    const supLabel = sup.name && sup.name !== 'Riser/Support' ? `Riser (${sup.name})` : 'Riser/Support';
    push(makeBoxPrim(sup.x_min, sup.x_max, sup.y_min, sup.y_max, sup.z_bottom, sup.z_top, supLabel, 'under_support', {
      zMax: `${supLabel} Top`,
      zMin: `${supLabel} Base`,
      xMin: `${supLabel} Face`,
      xMax: `${supLabel} Face`,
      yMin: `${supLabel} Face`,
      yMax: `${supLabel} Face`,
    }));
  }

  // 1. Steel Parallels underneath part (synthetic placeholder when no explicit under_supports declared)
  const parallelsTop = typeof M.parallels_top_z_mm === 'number'
    ? M.parallels_top_z_mm
    : (typeof M.parallels_top_z === 'number' ? M.parallels_top_z : null);
  if (rawUnderSupports.length === 0 && parallelsTop != null) {
    const pzTop = parallelsTop;
    const pzBot = pzTop - 12.0;
    const parClosedYMax = typeof M.rear_parallel_y_mm === 'number' ? M.rear_parallel_y_mm : closedYMax;
    const parClosedYMin = typeof M.front_parallel_y_mm === 'number' ? M.front_parallel_y_mm : closedYMin;
    const pYMax = (reseated && inhBounds) ? inhBounds.yMax : parClosedYMax;
    const pYMin = (reseated && inhBounds) ? inhBounds.yMin : parClosedYMin;
    const pXMin = (reseated && inhBounds) ? inhBounds.xMin + 2 : xMin + 2;
    const pXMax = (reseated && inhBounds) ? inhBounds.xMax - 2 : xMax - 2;
    const barW = Math.min(8.0, Math.max(4.0, (pYMax - pYMin) * 0.14));
    push(makeBoxPrim(pXMin, pXMax, pYMax - barW - 2, pYMax - 2, pzBot, pzTop, 'Parallel (+Y)', 'parallel', {
      zMax: 'Parallel (+Y) Top',
      yMin: 'Parallel (+Y) Edge',
      yMax: 'Parallel (+Y) Edge',
    }));
    push(makeBoxPrim(pXMin, pXMax, pYMin + 2, pYMin + barW + 2, pzBot, pzTop, 'Parallel (-Y)', 'parallel', {
      zMax: 'Parallel (-Y) Top',
      yMin: 'Parallel (-Y) Edge',
      yMax: 'Parallel (-Y) Edge',
    }));
  }

  // 2. Hard Vise Jaws (+Y fixed & -Y movable) + Reusable Vise Work Stop
  const rawJawTopZ = M.jaw_top_z_mm != null ? M.jaw_top_z_mm : M.jaw_top_z;
  const isVise = M.workholding_type === 'vise' || M.workholding_type === 'vise_v_block';
  if (isVise && (rawJawTopZ != null || reseated)) {
    const jawYMax = (reseated && inhBounds) ? inhBounds.yMax : closedYMax;
    const jawYMin = (reseated && inhBounds) ? inhBounds.yMin : closedYMin;
    const jawXMin = ((reseated && inhBounds) ? inhBounds.xMin : xMin) - 5;
    const jawXMax = ((reseated && inhBounds) ? inhBounds.xMax : xMax) + 5;
    const baseJz = rawJawTopZ != null ? rawJawTopZ : (zMin + 12);
    const jz = reseated ? Math.min(-0.5, Math.max(baseJz, zMin + Math.min(14, (zMax - zMin) * 0.65))) : baseJz;
    const jawBot = parallelsTop != null ? Math.min(zMin - 6, parallelsTop - 12) : (zMin - 6);
    const pad = 11.0;

    if (jz > jawBot + 0.5) {
      // Fixed +Y jaw (inner gripping face at y = jawYMax)
      push(makeBoxPrim(jawXMin, jawXMax, jawYMax, jawYMax + pad, jawBot, jz, 'Vise Jaw (+Y)', 'vise_jaw', {
        zMax: 'Vise Jaw (+Y) Top',
        yMin: 'Vise Jaw (+Y) Face',
        yMax: 'Vise Jaw (+Y) Outer',
        zMin: 'Vise Jaw (+Y)',
      }));
      // Movable -Y jaw (inner gripping face at y = jawYMin)
      push(makeBoxPrim(jawXMin, jawXMax, jawYMin - pad, jawYMin, jawBot, jz, 'Vise Jaw (-Y)', 'vise_jaw', {
        zMax: 'Vise Jaw (-Y) Top',
        yMax: 'Vise Jaw (-Y) Face',
        yMin: 'Vise Jaw (-Y) Outer',
        zMin: 'Vise Jaw (-Y)',
      }));
    }

    // Reusable Vise Work Stop seated against x = M.vise_stop_x_mm
    const showStop = typeof M.vise_stop_x_mm === 'number' && (M.reseat_at_segment == null || reseated);
    if (showStop) {
      const sx = M.vise_stop_x_mm;
      const armZBot = Math.max(jawBot + 2, zMin + 2);
      const armZTop = Math.min(-0.8, Math.max(armZBot + 8, jz - 0.5));
      push(makeBoxPrim(sx - 14, sx - 2, jawYMax + 2, jawYMax + pad + 4, armZBot, armZTop + 4, 'Vise Stop', 'vise_stop', {
        zMax: 'Vise Stop Top',
      }));
      push(makeBoxPrim(sx - 10, sx - 2.5, jawYMax - 18, jawYMax + 2, armZBot + 1, armZTop, 'Vise Stop', 'vise_stop', {
        zMax: 'Vise Stop Top',
      }));
      push(makeBoxPrim(sx - 2.5, sx, jawYMax - 16, jawYMax - 4, armZBot + 2, armZTop - 1, 'Vise Stop', 'vise_stop', {
        xMax: 'Vise Stop Face',
        zMax: 'Vise Stop Top',
      }));
    }
  }

  // 3. Stepped 3D Soft Jaws
  if (M.workholding_type === 'soft_jaws' && (M.soft_jaw_contour || M.soft_jaw_depth_mm != null)) {
    const sb = contourBounds2D(M.soft_jaw_contour) || { xMin, xMax, yMin, yMax };
    const pDepth = Math.max(4.0, M.soft_jaw_depth_mm || 10.0);
    const zSplit = typeof M.cad?.inherited_z_split === 'number' ? M.cad.inherited_z_split : 0.0;
    const zJawTop = Math.min(zSplit - 0.25, zMin + pDepth);
    const zShelfBot = zMin - 8.0;
    const jawPadY = 13.0;
    const jawPadX = 9.0;

    push(makeBoxPrim(sb.xMin - jawPadX, sb.xMax + jawPadX, sb.yMax - 10, sb.yMax + jawPadY, zShelfBot, zMin, 'Soft Jaw (+Y) Shelf', 'soft_jaw', {
      zMax: 'Soft Jaw (+Y) Shelf',
    }));
    if (zJawTop > zMin + 0.5) {
      push(makeBoxPrim(sb.xMin - jawPadX, sb.xMax + jawPadX, sb.yMax, sb.yMax + jawPadY, zMin, zJawTop, 'Soft Jaw (+Y)', 'soft_jaw', {
        zMax: 'Soft Jaw (+Y) Top',
        yMin: 'Soft Jaw (+Y) Face',
      }));
      push(makeBoxPrim(sb.xMin - jawPadX, sb.xMin, sb.yMax - 10, sb.yMax, zMin, zJawTop, 'Soft Jaw (+Y)', 'soft_jaw', {
        zMax: 'Soft Jaw (+Y) Top',
        xMax: 'Soft Jaw (+Y) Pocket',
      }));
      push(makeBoxPrim(sb.xMax, sb.xMax + jawPadX, sb.yMax - 10, sb.yMax, zMin, zJawTop, 'Soft Jaw (+Y)', 'soft_jaw', {
        zMax: 'Soft Jaw (+Y) Top',
        xMin: 'Soft Jaw (+Y) Pocket',
      }));
    }

    push(makeBoxPrim(sb.xMin - jawPadX, sb.xMax + jawPadX, sb.yMin - jawPadY, sb.yMin + 10, zShelfBot, zMin, 'Soft Jaw (-Y) Shelf', 'soft_jaw', {
      zMax: 'Soft Jaw (-Y) Shelf',
    }));
    if (zJawTop > zMin + 0.5) {
      push(makeBoxPrim(sb.xMin - jawPadX, sb.xMax + jawPadX, sb.yMin - jawPadY, sb.yMin, zMin, zJawTop, 'Soft Jaw (-Y)', 'soft_jaw', {
        zMax: 'Soft Jaw (-Y) Top',
        yMax: 'Soft Jaw (-Y) Face',
      }));
      push(makeBoxPrim(sb.xMin - jawPadX, sb.xMin, sb.yMin, sb.yMin + 10, zMin, zJawTop, 'Soft Jaw (-Y)', 'soft_jaw', {
        zMax: 'Soft Jaw (-Y) Top',
        xMax: 'Soft Jaw (-Y) Pocket',
      }));
      push(makeBoxPrim(sb.xMax, sb.xMax + jawPadX, sb.yMin, sb.yMin + 10, zMin, zJawTop, 'Soft Jaw (-Y)', 'soft_jaw', {
        zMax: 'Soft Jaw (-Y) Top',
        xMin: 'Soft Jaw (-Y) Pocket',
      }));
    }
  }

  // 4. Angle Plate (vertical backing face +Y and horizontal base)
  if (M.workholding_type === 'angle_plate') {
    const ap = M.angle_plate || {};
    const apYFace = typeof ap.face_y_mm === 'number' ? ap.face_y_mm : closedYMax;
    const apThick = ap.thickness_mm || 18.0;
    const apBaseZ = typeof ap.base_z_mm === 'number' ? ap.base_z_mm : (zMin - 12.0);
    const apTopZ = typeof ap.top_z_mm === 'number' ? ap.top_z_mm : (zMax + 8.0);
    push(makeBoxPrim(xMin - 8, xMax + 8, apYFace, apYFace + apThick, apBaseZ, apTopZ, 'Angle Plate', 'angle_plate', {
      yMin: 'Angle Plate Face',
      zMax: 'Angle Plate Top',
    }));
    push(makeBoxPrim(xMin - 8, xMax + 8, closedYMin - 8, apYFace + apThick, apBaseZ, zMin, 'Angle Plate Base', 'angle_plate', {
      zMax: 'Angle Plate Base',
    }));
  }

  // 5. Low-Profile End Toe Clamps
  if (Array.isArray(M.toe_clamps)) {
    for (const tc of M.toe_clamps) {
      const notYetInstalled = tc.installed_at_segment != null && count < tc.installed_at_segment;
      const released = tc.released_at_segment != null && count >= tc.released_at_segment;
      if (notYetInstalled || released) continue;
      const zBot = zMin - 3.0;
      const zTop = Math.max(zBot + 4.0, tc.z_top ?? (zMin + 8));
      const zMid = zBot + (zTop - zBot) * 0.55;
      push(makeBoxPrim(tc.x_min, tc.x_max, tc.y_min, tc.y_max, zBot, zMid, 'Toe Clamp Base', 'toe_clamp', {
        zMax: 'Toe Clamp Base',
      }));
      push(makeBoxPrim(tc.x_min + 1.0, tc.x_max - 1.0, tc.y_min + 1.5, tc.y_max - 1.5, zMid, zTop, 'Toe Clamp', 'toe_clamp', {
        zMax: 'Toe Clamp Top',
      }));
    }
  }

  // 6. Machined Aluminum Subplate + Ground Cylindrical Dowel Locating Pins
  if (M.subplate) {
    const sub = M.subplate;
    const subZTop = sub.z_top;
    push(makeBoxPrim(sub.x_min, sub.x_max, sub.y_min, sub.y_max, sub.z_bottom, subZTop, 'Subplate', 'subplate', {
      zMax: 'Subplate Top',
    }));
    for (const pin of sub.pins || []) {
      const r = Math.max(1.0, (pin.dia || 8) * 0.5);
      const pBot = pin.z_bottom ?? subZTop;
      const pTop = pin.z_top ?? (pBot + 12);
      if (pTop <= pBot + 0.5) continue;
      push(makeCylinderPrim('z', pin.x, pin.y, pBot, pTop, r, 'Locating Pin', 'locating_pin', {
        zMax: 'Locating Pin Top',
        side: 'Locating Pin',
      }));
    }
  }

  // 7. Active Strap Clamps (Nose, Outboard Strap Bar, Heel Riser) + Protruding Studs
  if (Array.isArray(M.clamps)) {
    for (const cl of M.clamps) {
      const notYetInstalled = cl.installed_at_segment != null && count < cl.installed_at_segment;
      const released = cl.released_at_segment != null && count >= cl.released_at_segment;
      if (notYetInstalled || released) continue;

      // Protruding threaded stud emitted as its own SimClampBox (`is_stud: true`)
      if (cl.is_stud || /_stud$/i.test(cl.name || '')) {
        const scx = (cl.x_min + cl.x_max) * 0.5;
        const scy = (cl.y_min + cl.y_max) * 0.5;
        const sr = Math.max(1.5, Math.min(Math.abs(cl.x_max - cl.x_min), Math.abs(cl.y_max - cl.y_min)) * 0.5);
        const sBot = Math.min(zMax, cl.z_top - 2);
        const sTop = Math.max(sBot + 0.5, cl.z_top);
        push(makeCylinderPrim('z', scx, scy, sBot, sTop, sr, 'Clamp Stud', 'clamp_stud', {
          zMax: 'Clamp Stud Top',
          side: 'Clamp Stud',
        }));
        continue;
      }

      const zBot = cl.z_top > zMax + 0.25 ? zMax : zMax - 1.0;
      const zTop = Math.max(zBot + 0.5, cl.z_top);
      const isThroughHole = typeof cl.mount === 'string' && cl.mount.toLowerCase() === 'through_hole';
      const wb = Array.isArray(cl.workpiece_bounds) && cl.workpiece_bounds.length === 4
        ? cl.workpiece_bounds
        : [xMin, xMax, yMin, yMax];
      const [wx0, wx1, wy0, wy1] = wb;
      const outPY = Math.max(0, cl.y_max - wy1);
      const outMY = Math.max(0, wy0 - cl.y_min);
      const outPX = Math.max(0, cl.x_max - wx1);
      const outMX = Math.max(0, wx0 - cl.x_min);
      const maxOut = Math.max(outPY, outMY, outPX, outMX);
      const straddlesOutside = !isThroughHole && maxOut > 0.5;

      if (!straddlesOutside) {
        push(makeBoxPrim(cl.x_min, cl.x_max, cl.y_min, cl.y_max, zBot, zTop, 'Clamp', 'clamp', {
          zMax: 'Clamp Top',
        }));
      } else {
        const ix0 = Math.max(cl.x_min, wx0);
        const ix1 = Math.min(cl.x_max, wx1);
        const iy0 = Math.max(cl.y_min, wy0);
        const iy1 = Math.min(cl.y_max, wy1);
        const hasInboard = (ix1 - ix0) > 0.25 && (iy1 - iy0) > 0.25;

        if (hasInboard) {
          push(makeBoxPrim(ix0, ix1, iy0, iy1, zBot, zTop, 'Clamp', 'clamp', {
            zMax: 'Clamp Top',
            xMin: 'Clamp Nose',
            xMax: 'Clamp Nose',
            yMin: 'Clamp Nose',
            yMax: 'Clamp Nose',
          }));
        }

        const strips = [];
        if (!hasInboard) {
          strips.push({ x0: cl.x_min, x1: cl.x_max, y0: cl.y_min, y1: cl.y_max, dir: 'none' });
        } else {
          if (cl.y_max - iy1 > 0.25) strips.push({ x0: cl.x_min, x1: cl.x_max, y0: iy1, y1: cl.y_max, dir: '+y' });
          if (iy0 - cl.y_min > 0.25) strips.push({ x0: cl.x_min, x1: cl.x_max, y0: cl.y_min, y1: iy0, dir: '-y' });
          if (cl.x_max - ix1 > 0.25) strips.push({ x0: ix1, x1: cl.x_max, y0: iy0, y1: iy1, dir: '+x' });
          if (ix0 - cl.x_min > 0.25) strips.push({ x0: cl.x_min, x1: ix0, y0: iy0, y1: iy1, dir: '-x' });
        }

        for (const s of strips) {
          push(makeBoxPrim(s.x0, s.x1, s.y0, s.y1, zBot, zTop, 'Clamp Bar', 'clamp', {
            zMax: 'Clamp Bar Top',
          }));
          if (zBot > zMin + 0.5) {
            let hx0 = s.x0, hx1 = s.x1, hy0 = s.y0, hy1 = s.y1;
            const dxS = hx1 - hx0;
            const dyS = hy1 - hy0;
            if (s.dir === '+y') {
              hy0 += Math.min(3.5, dyS * 0.22);
              const ins = Math.min(0.6, dxS * 0.04);
              hx0 += ins; hx1 -= ins;
            } else if (s.dir === '-y') {
              hy1 -= Math.min(3.5, dyS * 0.22);
              const ins = Math.min(0.6, dxS * 0.04);
              hx0 += ins; hx1 -= ins;
            } else if (s.dir === '+x') {
              hx0 += Math.min(3.5, dxS * 0.22);
              const ins = Math.min(0.6, dyS * 0.04);
              hy0 += ins; hy1 -= ins;
            } else if (s.dir === '-x') {
              hx1 -= Math.min(3.5, dxS * 0.22);
              const ins = Math.min(0.6, dyS * 0.04);
              hy0 += ins; hy1 -= ins;
            }
            if (hx1 - hx0 > 0.5 && hy1 - hy0 > 0.5) {
              push(makeBoxPrim(hx0, hx1, hy0, hy1, zMin, zBot, 'Clamp Riser', 'clamp', {
                zMax: 'Clamp Riser',
              }));
            }
          }
        }
      }

      // Inline protruding stud metadata (`stud_z_top` / `stud_dia` / optional `stud_x`/`stud_y`/`stud_offset`)
      const inlineStudZ = typeof cl.stud_z_top === 'number'
        ? cl.stud_z_top
        : (typeof cl.stud_z_top_mm === 'number' ? cl.stud_z_top_mm : null);
      if (inlineStudZ != null && inlineStudZ > zTop + 0.2) {
        const sr = Math.max(2.0, (cl.stud_dia || cl.stud_dia_mm || 22.0) * 0.5);
        let scx = typeof cl.stud_x === 'number' ? cl.stud_x : (cl.x_min + cl.x_max) * 0.5;
        let scy = typeof cl.stud_y === 'number' ? cl.stud_y : (cl.y_min + cl.y_max) * 0.5;
        if (typeof cl.stud_x !== 'number' && typeof cl.stud_y !== 'number' && straddlesOutside) {
          const offset = typeof cl.stud_offset === 'number' ? cl.stud_offset : null;
          if (outPY === maxOut) {
            const depth = cl.y_max - cl.y_min;
            scy = offset != null ? (cl.y_min + clamp(offset, 0, depth)) : (cl.y_min + depth * 0.6);
          } else if (outMY === maxOut) {
            const depth = cl.y_max - cl.y_min;
            scy = offset != null ? (cl.y_max - clamp(offset, 0, depth)) : (cl.y_max - depth * 0.6);
          } else if (outPX === maxOut) {
            const depth = cl.x_max - cl.x_min;
            scx = offset != null ? (cl.x_min + clamp(offset, 0, depth)) : (cl.x_min + depth * 0.6);
          } else if (outMX === maxOut) {
            const depth = cl.x_max - cl.x_min;
            scx = offset != null ? (cl.x_max - clamp(offset, 0, depth)) : (cl.x_max - depth * 0.6);
          }
        }
        push(makeCylinderPrim('z', scx, scy, zTop, inlineStudZ, sr, 'Clamp Stud', 'clamp_stud', {
          zMax: 'Clamp Stud Top',
          side: 'Clamp Stud',
        }));
      }
    }
  }

  return out;
}

/**
 * Build exact analytical 3D fixture primitives for 5-Axis & INTEGREX Mill-Turn setups,
 * matching `buildMill5FixtureMesh` in web/clearnc-visualizer.js.
 */
export function buildMill5FixturePrimitives(M5, { includeMachineBase = false } = {}) {
  const out = [];
  if (!M5 || !Array.isArray(M5.stock_min) || !Array.isArray(M5.stock_max)) return out;
  const [xMin, yMin, zMin] = M5.stock_min;
  const [xMax, yMax] = M5.stock_max;
  const cx = (xMin + xMax) * 0.5;
  const cy = (yMin + yMax) * 0.5;
  const stockW = Math.max(10, xMax - xMin);
  const stockD = Math.max(10, yMax - yMin);
  const fx = M5.fixture || {};
  const fType = fx.fixture_type || 'five_axis_vise';
  const kin = M5.kinematics || 'trunnion_ac';
  const push = (p) => { if (p) out.push(p); };

  if (kin === 'integrex_mill_turn_bc' || fType === 'mill_turn_chucks') {
    const jawFaceZ = fx.base_z_mm != null ? fx.base_z_mm : zMin;
    const isHexBar = M5.stock_form === 'mill_turn_hex_bar' && Number.isFinite(M5.stock_across_flats_mm) && M5.stock_across_flats_mm > 0;
    const stockDia = fx.size_xy?.[0] || Math.max(stockW, stockD, 45);
    const gripLen = fx.size_xy?.[1] || 25;
    const stockR = stockDia * 0.5;
    const jawSeatR = isHexBar ? M5.stock_across_flats_mm * 0.5 : stockR;
    const chuckR = Math.max((fx.trunnion_dia_mm || Math.max(stockDia * 2.3, 150)) * 0.5, stockR * 1.75);
    const chuckBodyTopZ = jawFaceZ - gripLen;
    const chuckBodyBotZ = chuckBodyTopZ - 28;

    push(makeCylinderPrim('z', 0, 0, chuckBodyBotZ, chuckBodyTopZ, chuckR, 'Chuck Body', 'chuck', {
      zMax: 'Chuck Face',
      side: 'Chuck Body',
    }));

    const jawHalfW = isHexBar
      ? Math.min(Math.max(6, jawSeatR * 0.36), jawSeatR * 0.52)
      : Math.max(8, stockR * 0.36);
    const jawAngOffset = isHexBar ? Math.PI / 6 : 0;
    for (let k = 0; k < 3; k++) {
      const ang = (k * 2 * Math.PI) / 3 + jawAngOffset;
      push(makeRotatedJawPrim('z', ang, jawSeatR, chuckR * 0.92, jawHalfW, chuckBodyTopZ, jawFaceZ, 'Chuck Jaw', 'chuck_jaw', {
        zMax: 'Chuck Jaw Face',
        xMin: 'Chuck Jaw Seat',
      }, 'part'));
    }

    // Opposing Sub-Spindle Chuck Jaws (stationary in Machine View world coords)
    const subJawFaceZ = fx.top_z_mm != null ? fx.top_z_mm : (M5.stock_max[2] + 95);
    if (includeMachineBase && subJawFaceZ > M5.stock_max[2] + 4) {
      const subChuckR = chuckR * 0.86;
      const subJawLen = 18;
      const subChuckX0 = subJawFaceZ + subJawLen;
      const subChuckX1 = subChuckX0 + 24;
      const subGripR = Math.max(stockDia * 0.42, 16);
      const subHalfW = Math.max(7, subGripR * 0.34);
      const subBody = makeCylinderPrim('x', 0, 0, subChuckX0, subChuckX1, subChuckR, 'Sub-Chuck', 'chuck', {
        xMin: 'Sub-Chuck Face',
        side: 'Sub-Chuck',
      });
      if (subBody) { subBody.space = 'world'; out.push(subBody); }
      for (let k = 0; k < 3; k++) {
        push(makeRotatedJawPrim('x', (k * 2 * Math.PI) / 3, subGripR, subChuckR * 0.90, subHalfW, subJawFaceZ, subChuckX0, 'Sub-Chuck Jaw', 'chuck_jaw', {
          xMin: 'Sub-Chuck Jaw Face',
          yMin: 'Sub-Chuck Jaw Seat',
        }, 'world'));
      }
    }
    return out;
  }

  const fw = fx.size_xy?.[0] || Math.max(60, stockW * 1.12);
  const fd = fx.size_xy?.[1] || Math.max(54, stockD * 1.12);
  const topZ = fx.top_z_mm != null ? fx.top_z_mm : (zMin + 6);
  const baseZ = fx.base_z_mm != null ? fx.base_z_mm : (zMin - 32);
  const trunDia = fx.trunnion_dia_mm || Math.max(fw, fd) * 1.65;
  const trunR = Math.max(trunDia * 0.5, Math.max(fw, fd) * 0.68);

  // Rotary platter
  push(makeCylinderPrim('z', cx, cy, baseZ - 14.0, baseZ, trunR, 'Rotary Platter', 'platter', {
    zMax: 'Rotary Platter Top',
    side: 'Rotary Platter',
  }));

  const bodyTopZ = Math.min(zMin - 0.15, Math.max(baseZ + 6, topZ - 6));
  const hw = fw * 0.5;
  const hd = fd * 0.5;

  if (fType === 'zero_point_chuck') {
    const chR = Math.min(trunR * 0.56, Math.max(hw, hd) * 0.92);
    push(makeCylinderPrim('z', cx, cy, baseZ, Math.max(baseZ + 6, bodyTopZ), chR, 'Zero-Point Chuck', 'chuck', {
      zMax: 'Zero-Point Chuck Top',
    }));
    if (topZ > bodyTopZ + 0.5) {
      push(makeCylinderPrim('z', cx, cy, bodyTopZ, topZ, chR * 0.84, 'Zero-Point Chuck', 'chuck', {
        zMax: 'Zero-Point Chuck Top',
      }));
    }
  } else if (fType === 'riser' || fType === 'pyramid') {
    const topZSafe = Math.min(zMin, Math.max(baseZ + 8, topZ));
    push(makeBoxPrim(cx - hw * 0.82, cx + hw * 0.82, cy - hd * 0.82, cy + hd * 0.82, topZSafe - 4, topZSafe, 'Riser', 'riser', {
      zMax: 'Riser Top',
    }));
    push(makeBoxPrim(cx - hw, cx + hw, cy - hd, cy + hd, baseZ, topZSafe - 4, 'Riser Base', 'riser', {
      zMax: 'Riser Base',
    }));
  } else {
    if (bodyTopZ > baseZ + 0.5) {
      push(makeBoxPrim(cx - hw, cx + hw, cy - hd, cy + hd, baseZ, bodyTopZ, 'Vise Base', 'vise_base', {
        zMax: 'Vise Base Top',
      }));
    }
    const jawZ0 = Math.max(baseZ, bodyTopZ - 1.5);
    const jawZ1 = Math.max(jawZ0 + 4.0, topZ);
    const jawThick = Math.max(9.0, fd * 0.22);
    const jawHalfX = Math.max(hw * 0.92, stockW * 0.5 + 2.0);
    const gripHalfY = fType === 'dovetail_vise'
      ? Math.max(stockD * 0.36, 12.0)
      : (stockD * 0.5);
    push(makeBoxPrim(cx - jawHalfX, cx + jawHalfX, cy + gripHalfY, cy + gripHalfY + jawThick, jawZ0, jawZ1, 'Vise Jaw (+Y)', 'vise_jaw', {
      zMax: 'Vise Jaw (+Y) Top',
      yMin: 'Vise Jaw (+Y) Face',
      yMax: 'Vise Jaw (+Y) Outer',
    }));
    push(makeBoxPrim(cx - jawHalfX, cx + jawHalfX, cy - gripHalfY - jawThick, cy - gripHalfY, jawZ0, jawZ1, 'Vise Jaw (-Y)', 'vise_jaw', {
      zMax: 'Vise Jaw (-Y) Top',
      yMax: 'Vise Jaw (-Y) Face',
      yMin: 'Vise Jaw (-Y) Outer',
    }));
  }

  return out;
}

/**
 * Exact Lathe Chuck Jaw geometry matching clearnc-visualizer.js (2D) & clearnc-cad.js (3D).
 */
export function computeLatheChuckJawMetrics(L) {
  if (!L) return null;
  const gripLen = Math.max(0, L.grip_len_mm || 0);
  if (!(gripLen > 0)) return null;
  const zMin = Number.isFinite(L.z_min_mm) ? L.z_min_mm : (L.z_bins?.[0] ?? -50);
  const jawZ1 = L.jaw_face_z_mm != null ? L.jaw_face_z_mm : (zMin + gripLen);
  const jawZ0 = jawZ1 - gripLen;
  const stockR = (L.stock_dia_mm || 40) * 0.5;
  const isHex = L.stock_form === 'hex_bar' && Number.isFinite(L.stock_across_flats_mm) && L.stock_across_flats_mm > 0;
  const hexFlatR = isHex ? L.stock_across_flats_mm * 0.5 : stockR;

  let jawBlankR = 0;
  const zBins = L.z_bins || [];
  const initOdArr = Array.isArray(L.initial_od_r) ? L.initial_od_r : null;
  if (initOdArr && zBins.length === initOdArr.length) {
    const inset = jawZ1 - jawZ0 > 1.2 ? 0.35 : 0;
    for (let i = 0; i < zBins.length; i++) {
      if (zBins[i] >= jawZ0 + inset && zBins[i] <= jawZ1 - inset && initOdArr[i] > jawBlankR) {
        jawBlankR = initOdArr[i];
      }
    }
  }
  const baseSeatR = jawBlankR > 0.05 ? jawBlankR : stockR;
  const jawSeatR = isHex ? Math.min(baseSeatR, hexFlatR) : baseSeatR;
  const jawOuterR = Math.max(stockR, jawSeatR) + Math.max(15, jawSeatR * 0.65);
  const halfThick = isHex
    ? Math.min(Math.max(5, jawSeatR * 0.34), jawSeatR * 0.52)
    : Math.max(6, jawSeatR * 0.34);
  const jawAngles = isHex ? [30, 210, 330] : [15, 225, 315];

  return { gripLen, jawZ0, jawZ1, jawSeatR, jawOuterR, halfThick, isHex, jawAngles };
}

/**
 * Build 2D Lathe fixture snap corners, edges & hit rects for Chuck Jaws and Tailstock.
 */
export function buildLathe2DFixtureSegments(L, ts = null) {
  const corners = [];
  const edges = [];
  const rects = [];

  const chuck = computeLatheChuckJawMetrics(L);
  if (chuck) {
    const { jawZ0, jawZ1, jawSeatR, jawOuterR } = chuck;
    for (const sign of [1, -1]) {
      const rIn = sign * jawSeatR;
      const rOut = sign * jawOuterR;
      corners.push(
        { z: jawZ1, rSigned: rIn, label: 'Chuck Jaw Face', tag: 'fixture_corner' },
        { z: jawZ1, rSigned: rOut, label: 'Chuck Jaw Face', tag: 'fixture_corner' },
        { z: jawZ0, rSigned: rIn, label: 'Chuck Jaw', tag: 'fixture_corner' },
        { z: jawZ0, rSigned: rOut, label: 'Chuck Jaw', tag: 'fixture_corner' }
      );
      edges.push(
        { zA: jawZ1, rA: rIn, zB: jawZ1, rB: rOut, label: 'Chuck Jaw Face', tag: 'fixture_edge' },
        { zA: jawZ0, rA: rIn, zB: jawZ1, rB: rIn, label: 'Chuck Jaw Seat', tag: 'fixture_edge' },
        { zA: jawZ0, rA: rOut, zB: jawZ1, rB: rOut, label: 'Chuck Jaw', tag: 'fixture_edge' },
        { zA: jawZ0, rA: rIn, zB: jawZ0, rB: rOut, label: 'Chuck Jaw', tag: 'fixture_edge' }
      );
      rects.push({
        zMin: jawZ0,
        zMax: jawZ1,
        rMin: Math.min(rIn, rOut),
        rMax: Math.max(rIn, rOut),
        label: 'Chuck Jaw',
      });
    }
  }

  if (ts && Number.isFinite(ts.tipZ)) {
    const xTip = ts.tipZ;
    const stockR = Math.max(8, ts.stockRad || 20);
    const coneLen = clamp(ts.coneLen || Math.max(10, stockR * 0.55), 8, 22);
    const rCone = coneLen * Math.tan(Math.PI / 6);
    const rNose = clamp(ts.noseRad || stockR * 0.68, Math.max(rCone + 2.5, 10), 22);
    const rQuill = clamp(ts.quillRad || stockR * 0.82, Math.max(rNose + 1.5, 13), 26);
    const xConeEnd = xTip + coneLen;
    const xCollarFront = xConeEnd + 5.5;
    const xCollarBack = xCollarFront + 15.0;
    const xQuillStart = xCollarBack + 3.0;
    const xBodyFront = Math.max(xQuillStart + 10.0, Number.isFinite(ts.bodyFrontZ) ? ts.bodyFrontZ : xQuillStart + 26.0);
    const bodyLen = clamp(ts.bodyLen || Math.max(38, stockR * 1.9), 34, 64);
    const xBodyBack = xBodyFront + bodyLen;
    const rBarrel = rQuill + 6.5;

    corners.push({ z: xTip, rSigned: 0, label: 'Tailstock Tip', tag: 'fixture_corner' });
    for (const sign of [1, -1]) {
      corners.push(
        { z: xConeEnd, rSigned: sign * rCone, label: 'Tailstock Center', tag: 'fixture_corner' },
        { z: xCollarFront, rSigned: sign * rNose, label: 'Tailstock Collar', tag: 'fixture_corner' },
        { z: xQuillStart, rSigned: sign * rQuill, label: 'Tailstock Quill', tag: 'fixture_corner' },
        { z: xBodyFront, rSigned: sign * rQuill, label: 'Tailstock Body', tag: 'fixture_corner' }
      );
      edges.push(
        { zA: xTip, rA: 0, zB: xConeEnd, rB: sign * rCone, label: 'Tailstock Center', tag: 'fixture_edge' },
        { zA: xConeEnd, rA: sign * rCone, zB: xCollarFront, rB: sign * rNose, label: 'Tailstock Nose', tag: 'fixture_edge' },
        { zA: xCollarFront, rA: sign * rNose, zB: xCollarBack, rB: sign * rNose, label: 'Tailstock Collar', tag: 'fixture_edge' },
        { zA: xQuillStart, rA: sign * rQuill, zB: xBodyFront, rB: sign * rQuill, label: 'Tailstock Quill', tag: 'fixture_edge' },
        { zA: xBodyFront, rA: sign * rBarrel, zB: xBodyBack, rB: sign * rBarrel, label: 'Tailstock Body', tag: 'fixture_edge' }
      );
    }
    rects.push(
      { zMin: xQuillStart, zMax: xBodyFront, rMin: -rQuill, rMax: rQuill, label: 'Tailstock Quill' },
      { zMin: xBodyFront, zMax: xBodyBack, rMin: -rBarrel, rMax: rBarrel, label: 'Tailstock' }
    );
  }

  return { corners, edges, rects };
}

/**
 * Build 3D Lathe fixture primitives (3 oriented solid chuck jaws + 3D tailstock).
 */
export function buildLathe3DFixturePrimitives(L, ts = null) {
  const out = [];
  const push = (p) => { if (p) out.push(p); };

  const chuck = computeLatheChuckJawMetrics(L);
  if (chuck) {
    const { jawZ0, jawZ1, jawSeatR, jawOuterR, halfThick, jawAngles } = chuck;
    for (const deg of jawAngles) {
      push(makeRotatedJawPrim(
        'x',
        (deg * Math.PI) / 180,
        jawSeatR,
        jawOuterR,
        halfThick,
        jawZ0,
        jawZ1,
        'Chuck Jaw',
        'chuck_jaw',
        { xMax: 'Chuck Jaw Face', yMin: 'Chuck Jaw Seat' },
        'part'
      ));
    }
  }

  if (ts && Number.isFinite(ts.tipZ)) {
    const xTip = ts.tipZ;
    const stockR = Math.max(8, ts.stockRad || 20);
    const coneLen = clamp(ts.coneLen || Math.max(10, stockR * 0.55), 8, 22);
    const rCone = coneLen * Math.tan(Math.PI / 6);
    const rNose = clamp(ts.noseRad || stockR * 0.68, Math.max(rCone + 2.5, 10), 22);
    const rQuill = clamp(ts.quillRad || stockR * 0.82, Math.max(rNose + 1.5, 13), 26);
    const xConeEnd = xTip + coneLen;
    const xCollarFront = xConeEnd + 5.5;
    const xCollarBack = xCollarFront + 15.0;
    const xQuillStart = xCollarBack + 3.0;
    const xBodyFront = Math.max(xQuillStart + 10.0, Number.isFinite(ts.bodyFrontZ) ? ts.bodyFrontZ : xQuillStart + 26.0);
    const bodyLen = clamp(ts.bodyLen || Math.max(38, stockR * 1.9), 34, 64);
    const xBodyBack = xBodyFront + bodyLen;
    const rBarrel = rQuill + 6.5;

    push(makeConeXPrim(xTip, xConeEnd, 0, rCone, 'Tailstock Center', 'tailstock', { side: 'Tailstock Center' }));
    push(makeConeXPrim(xConeEnd, xCollarFront, rCone, rNose, 'Tailstock Nose', 'tailstock', { side: 'Tailstock Nose' }));
    push(makeCylinderPrim('x', 0, 0, xCollarFront, xCollarBack, rNose, 'Tailstock Collar', 'tailstock', { side: 'Tailstock Collar' }));
    push(makeCylinderPrim('x', 0, 0, xQuillStart, xBodyFront, rQuill, 'Tailstock Quill', 'tailstock', { side: 'Tailstock Quill' }));
    push(makeCylinderPrim('x', 0, 0, xBodyFront, xBodyBack, rBarrel, 'Tailstock', 'tailstock', { xMin: 'Tailstock Face', side: 'Tailstock' }));
  }

  return out;
}

function raycastBoxPrim(ray, p) {
  let tMin = -Infinity;
  let tMax = Infinity;
  let hitFace = 'zMax';
  const facesLo = ['xMin', 'yMin', 'zMin'];
  const facesHi = ['xMax', 'yMax', 'zMax'];

  for (let a = 0; a < 3; a++) {
    const o = ray.origin[a];
    const d = ray.dir[a];
    const lo = p.min[a];
    const hi = p.max[a];
    if (Math.abs(d) < 1e-12) {
      if (o < lo - 1e-5 || o > hi + 1e-5) return null;
    } else {
      const inv = 1 / d;
      let t0 = (lo - o) * inv;
      let t1 = (hi - o) * inv;
      let f0 = facesLo[a];
      if (t0 > t1) {
        const tmp = t0; t0 = t1; t1 = tmp;
        f0 = facesHi[a];
      }
      if (t0 > tMin) {
        tMin = t0;
        hitFace = f0;
      }
      if (t1 < tMax) tMax = t1;
      if (tMin > tMax) return null;
    }
  }
  const hx = clamp(ray.origin[0] + ray.dir[0] * tMin, p.min[0], p.max[0]);
  const hy = clamp(ray.origin[1] + ray.dir[1] * tMin, p.min[1], p.max[1]);
  const hz = clamp(ray.origin[2] + ray.dir[2] * tMin, p.min[2], p.max[2]);
  return {
    t: tMin,
    x: hx,
    y: hy,
    z: hz,
    world: [hx, hy, hz],
    source: 'fixture',
    fixtureCategory: p.category,
    targetLabel: (p.faceLabels && p.faceLabels[hitFace]) || p.label,
    faceKey: hitFace,
  };
}

function raycastObbPrim(ray, p) {
  const [ux, uy, uz] = p.axes;
  const cx = ray.origin[0] - p.center[0];
  const cy = ray.origin[1] - p.center[1];
  const cz = ray.origin[2] - p.center[2];
  const oL = [
    cx * ux[0] + cy * ux[1] + cz * ux[2],
    cx * uy[0] + cy * uy[1] + cz * uy[2],
    cx * uz[0] + cy * uz[1] + cz * uz[2],
  ];
  const dL = [
    ray.dir[0] * ux[0] + ray.dir[1] * ux[1] + ray.dir[2] * ux[2],
    ray.dir[0] * uy[0] + ray.dir[1] * uy[1] + ray.dir[2] * uy[2],
    ray.dir[0] * uz[0] + ray.dir[1] * uz[1] + ray.dir[2] * uz[2],
  ];
  let tMin = -Infinity;
  let tMax = Infinity;
  let hitFace = 'xMax';
  const facesLo = ['xMin', 'yMin', 'zMin'];
  const facesHi = ['xMax', 'yMax', 'zMax'];

  for (let a = 0; a < 3; a++) {
    const o = oL[a];
    const d = dL[a];
    const h = p.half[a];
    if (Math.abs(d) < 1e-12) {
      if (o < -h - 1e-5 || o > h + 1e-5) return null;
    } else {
      const inv = 1 / d;
      let t0 = (-h - o) * inv;
      let t1 = (h - o) * inv;
      let f0 = facesLo[a];
      if (t0 > t1) {
        const tmp = t0; t0 = t1; t1 = tmp;
        f0 = facesHi[a];
      }
      if (t0 > tMin) {
        tMin = t0;
        hitFace = f0;
      }
      if (t1 < tMax) tMax = t1;
      if (tMin > tMax) return null;
    }
  }
  const hx = ray.origin[0] + ray.dir[0] * tMin;
  const hy = ray.origin[1] + ray.dir[1] * tMin;
  const hz = ray.origin[2] + ray.dir[2] * tMin;
  return {
    t: tMin,
    x: hx,
    y: hy,
    z: hz,
    world: [hx, hy, hz],
    source: 'fixture',
    fixtureCategory: p.category,
    targetLabel: (p.faceLabels && p.faceLabels[hitFace]) || p.label,
    faceKey: hitFace,
  };
}

function raycastCylinderPrim(ray, p) {
  const isX = p.axis === 'x';
  const oAx = isX ? ray.origin[0] : ray.origin[2];
  const dAx = isX ? ray.dir[0] : ray.dir[2];
  const oU = (isX ? ray.origin[1] : ray.origin[0]) - p.c0;
  const oV = (isX ? ray.origin[2] : ray.origin[1]) - p.c1;
  const dU = isX ? ray.dir[1] : ray.dir[0];
  const dV = isX ? ray.dir[2] : ray.dir[1];
  const r2 = p.r * p.r;

  let bestT = Infinity;
  let bestFace = 'side';

  // Side cylinder wall
  const a = dU * dU + dV * dV;
  if (a > 1e-10) {
    const b = 2 * (oU * dU + oV * dV);
    const c = oU * oU + oV * oV - r2;
    const disc = b * b - 4 * a * c;
    if (disc >= 0) {
      const s = Math.sqrt(disc);
      for (const t of [(-b - s) / (2 * a), (-b + s) / (2 * a)]) {
        const ax = oAx + dAx * t;
        if (ax >= p.lo - 1e-4 && ax <= p.hi + 1e-4 && t < bestT) {
          bestT = t;
          bestFace = 'side';
        }
      }
    }
  }

  // End caps
  if (Math.abs(dAx) > 1e-9) {
    const caps = isX
      ? [[p.lo, 'xMin'], [p.hi, 'xMax']]
      : [[p.lo, 'zMin'], [p.hi, 'zMax']];
    for (const [capVal, fKey] of caps) {
      const t = (capVal - oAx) / dAx;
      const u = oU + dU * t;
      const v = oV + dV * t;
      if (u * u + v * v <= r2 + 1e-4 && t < bestT) {
        bestT = t;
        bestFace = fKey;
      }
    }
  }

  if (!Number.isFinite(bestT)) return null;
  const hx = ray.origin[0] + ray.dir[0] * bestT;
  const hy = ray.origin[1] + ray.dir[1] * bestT;
  const hz = ray.origin[2] + ray.dir[2] * bestT;
  return {
    t: bestT,
    x: hx,
    y: hy,
    z: hz,
    world: [hx, hy, hz],
    source: 'fixture',
    fixtureCategory: p.category,
    targetLabel: (p.faceLabels && p.faceLabels[bestFace]) || p.label,
    faceKey: bestFace,
  };
}

function raycastConeXPrim(ray, p) {
  const ox = ray.origin[0], oy = ray.origin[1], oz = ray.origin[2];
  const dx = ray.dir[0], dy = ray.dir[1], dz = ray.dir[2];
  const len = p.x1 - p.x0;
  const k = (p.r1 - p.r0) / len;
  const rBase = p.r0 + k * (ox - p.x0);
  const kdx = k * dx;

  let bestT = Infinity;
  let bestFace = 'side';

  const a = dy * dy + dz * dz - kdx * kdx;
  const b = 2 * (oy * dy + oz * dz - rBase * kdx);
  const c = oy * oy + oz * oz - rBase * rBase;
  if (Math.abs(a) > 1e-10) {
    const disc = b * b - 4 * a * c;
    if (disc >= 0) {
      const s = Math.sqrt(disc);
      for (const t of [(-b - s) / (2 * a), (-b + s) / (2 * a)]) {
        const x = ox + dx * t;
        if (x >= p.x0 - 1e-4 && x <= p.x1 + 1e-4 && t < bestT) {
          bestT = t;
          bestFace = 'side';
        }
      }
    }
  } else if (Math.abs(b) > 1e-10) {
    const t = -c / b;
    const x = ox + dx * t;
    if (x >= p.x0 - 1e-4 && x <= p.x1 + 1e-4 && t < bestT) {
      bestT = t;
      bestFace = 'side';
    }
  }

  if (Math.abs(dx) > 1e-9) {
    for (const [cxVal, cr, fKey] of [[p.x0, p.r0, 'xMin'], [p.x1, p.r1, 'xMax']]) {
      if (cr <= 1e-4) continue;
      const t = (cxVal - ox) / dx;
      const y = oy + dy * t;
      const z = oz + dz * t;
      if (y * y + z * z <= cr * cr + 1e-4 && t < bestT) {
        bestT = t;
        bestFace = fKey;
      }
    }
  }

  if (!Number.isFinite(bestT)) return null;
  const hx = ox + dx * bestT;
  const hy = oy + dy * bestT;
  const hz = oz + dz * bestT;
  return {
    t: bestT,
    x: hx,
    y: hy,
    z: hz,
    world: [hx, hy, hz],
    source: 'fixture',
    fixtureCategory: p.category,
    targetLabel: (p.faceLabels && p.faceLabels[bestFace]) || p.label,
    faceKey: bestFace,
  };
}

/**
 * Raycast against an array of analytical fixture primitives, returning the closest hit.
 */
export function raycastFixturePrimitives(ray, primitives, spaceFilter = null) {
  if (!ray || !Array.isArray(primitives) || primitives.length === 0) return null;
  let best = null;
  for (let i = 0; i < primitives.length; i++) {
    const p = primitives[i];
    if (!p) continue;
    if (spaceFilter && (p.space || 'part') !== spaceFilter) continue;
    let hit = null;
    if (p.type === 'box') hit = raycastBoxPrim(ray, p);
    else if (p.type === 'obb') hit = raycastObbPrim(ray, p);
    else if (p.type === 'cylinder') hit = raycastCylinderPrim(ray, p);
    else if (p.type === 'cone_x') hit = raycastConeXPrim(ray, p);
    if (hit && (!best || hit.t < best.t)) {
      best = hit;
    }
  }
  return best;
}

/**
 * Extract 3D snap corners, centers & straight edge segments from fixture primitives.
 */
export function extractFixtureSnapFeatures(primitives, spaceFilter = null) {
  const corners = [];
  const edges = [];
  if (!Array.isArray(primitives)) return { corners, edges };

  for (let i = 0; i < primitives.length; i++) {
    const p = primitives[i];
    if (!p) continue;
    if (spaceFilter && (p.space || 'part') !== spaceFilter) continue;

    if (p.type === 'box') {
      const [x0, y0, z0] = p.min;
      const [x1, y1, z1] = p.max;
      const topLbl = p.faceLabels?.zMax || p.label;
      const c = [
        [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
        [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
      ];
      for (let k = 0; k < 8; k++) {
        corners.push({
          pt: c[k],
          label: k >= 4 ? topLbl : p.label,
          source: 'fixture',
          snapped: 'fixture_corner',
        });
      }
      const pairs = [
        [0, 1, p.label], [1, 2, p.label], [2, 3, p.label], [3, 0, p.label],
        [4, 5, topLbl], [5, 6, topLbl], [6, 7, topLbl], [7, 4, topLbl],
        [0, 4, p.label], [1, 5, p.label], [2, 6, p.label], [3, 7, p.label],
      ];
      // Tag inner/outer jaw face edges cleanly when faceLabels specifies yMin/yMax
      for (const [ia, ib, defLbl] of pairs) {
        let lbl = defLbl;
        if (ia >= 4 && ib >= 4) {
          if (c[ia][1] === y0 && c[ib][1] === y0 && p.faceLabels?.yMin) lbl = p.faceLabels.yMin;
          else if (c[ia][1] === y1 && c[ib][1] === y1 && p.faceLabels?.yMax) lbl = p.faceLabels.yMax;
        }
        edges.push({ a: c[ia], b: c[ib], label: lbl, source: 'fixture' });
      }
    } else if (p.type === 'obb') {
      const [ux, uy, uz] = p.axes;
      const [hx, hy, hz] = p.half;
      const [cx, cy, cz] = p.center;
      const corner = (sx, sy, sz) => [
        cx + sx * hx * ux[0] + sy * hy * uy[0] + sz * hz * uz[0],
        cy + sx * hx * ux[1] + sy * hy * uy[1] + sz * hz * uz[1],
        cz + sx * hx * ux[2] + sy * hy * uy[2] + sz * hz * uz[2],
      ];
      const c = [
        corner(-1, -1, -1), corner(1, -1, -1), corner(1, 1, -1), corner(-1, 1, -1),
        corner(-1, -1, 1), corner(1, -1, 1), corner(1, 1, 1), corner(-1, 1, 1),
      ];
      for (let k = 0; k < 8; k++) {
        corners.push({ pt: c[k], label: p.label, source: 'fixture', snapped: 'fixture_corner' });
      }
      const pairs = [
        [0, 1], [1, 2], [2, 3], [3, 0],
        [4, 5], [5, 6], [6, 7], [7, 4],
        [0, 4], [1, 5], [2, 6], [3, 7],
      ];
      for (const [ia, ib] of pairs) {
        edges.push({ a: c[ia], b: c[ib], label: p.label, source: 'fixture' });
      }
    } else if (p.type === 'cylinder') {
      const topLbl = p.faceLabels?.zMax || p.faceLabels?.xMin || p.label;
      if (p.axis === 'z') {
        corners.push(
          { pt: [p.c0, p.c1, p.hi], label: topLbl, source: 'fixture', snapped: 'fixture_center' },
          { pt: [p.c0, p.c1, p.lo], label: p.label, source: 'fixture', snapped: 'fixture_center' }
        );
        const segs = 16;
        for (let s = 0; s < segs; s++) {
          const a0 = (s / segs) * Math.PI * 2;
          const a1 = ((s + 1) / segs) * Math.PI * 2;
          const p0 = [p.c0 + Math.cos(a0) * p.r, p.c1 + Math.sin(a0) * p.r, p.hi];
          const p1 = [p.c0 + Math.cos(a1) * p.r, p.c1 + Math.sin(a1) * p.r, p.hi];
          edges.push({ a: p0, b: p1, label: topLbl, source: 'fixture', isCurved: true });
          if (s % 4 === 0) {
            corners.push({ pt: p0, label: topLbl, source: 'fixture', snapped: 'fixture_corner' });
          }
        }
      } else {
        corners.push(
          { pt: [p.lo, p.c0, p.c1], label: topLbl, source: 'fixture', snapped: 'fixture_center' },
          { pt: [p.hi, p.c0, p.c1], label: p.label, source: 'fixture', snapped: 'fixture_center' }
        );
      }
    } else if (p.type === 'cone_x') {
      if (p.r0 <= 1e-4) {
        corners.push({ pt: [p.x0, 0, 0], label: 'Tailstock Tip', source: 'fixture', snapped: 'fixture_corner' });
      }
    }
  }

  return { corners, edges };
}

/**
 * Depth-aware screen-space snapping to 3D fixture & part corners/edges.
 * Returns upgraded hit or null if no feature within `snapPx`.
 */
export function snapTo3DFeatures({
  mx,
  my,
  projectFn,
  fixtureFeatures,
  partEdgeData = null,
  partEdgeCount = 0,
  stockMin = null,
  stockMax = null,
  surfaceHit = null,
  snapPx = 9,
  kind = 'mill3',
  preferEdges = false,
}) {
  if (typeof projectFn !== 'function') return null;

  const surfT = surfaceHit && Number.isFinite(surfaceHit.t) ? surfaceHit.t : Infinity;
  const occTol = 1.8;

  let bestCorner = null;
  let bestCornerDist = Math.min(snapPx, preferEdges ? 7.5 : 9.5);
  let bestCornerDepth = Infinity;

  let bestEdge = null;
  let bestEdgeDist = snapPx;
  let bestEdgeDepth = Infinity;

  const considerCorner = (pt, label, source, snapped) => {
    const sp = projectFn(pt[0], pt[1], pt[2]);
    if (!sp) return;
    const d = Math.hypot(mx - sp[0], my - sp[1]);
    if (d > bestCornerDist + 2.5) return;
    const depth = sp[2];
    if (depth > surfT + occTol) return;

    const better = !bestCorner
      ? (d <= bestCornerDist)
      : (Math.abs(d - bestCornerDist) <= 2.5 ? depth < bestCornerDepth - 0.15 : d < bestCornerDist);
    if (better) {
      bestCornerDist = d;
      bestCornerDepth = depth;
      bestCorner = { pt, label, source, snapped, depth };
    }
  };

  const considerEdge = (a, b, label, source, isCurved = false) => {
    const segLen = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    if (segLen < 0.05) return;
    const spA = projectFn(a[0], a[1], a[2]);
    const spB = projectFn(b[0], b[1], b[2]);
    if (!spA || !spB) return;

    // Quick screen-space bounding-box reject
    const pad = bestEdgeDist + 3;
    if (
      mx < Math.min(spA[0], spB[0]) - pad ||
      mx > Math.max(spA[0], spB[0]) + pad ||
      my < Math.min(spA[1], spB[1]) - pad ||
      my > Math.max(spA[1], spB[1]) + pad
    ) {
      return;
    }

    const res = closestPointOnSeg2D(mx, my, spA[0], spA[1], spB[0], spB[1]);
    if (res.dist > bestEdgeDist + 2.5) return;
    const depth = spA[2] + (spB[2] - spA[2]) * res.t;
    if (depth > surfT + occTol) return;

    const better = !bestEdge
      ? (res.dist <= bestEdgeDist)
      : (Math.abs(res.dist - bestEdgeDist) <= 2.5 ? depth < bestEdgeDepth - 0.15 : res.dist < bestEdgeDist);
    if (better) {
      bestEdgeDist = res.dist;
      bestEdgeDepth = depth;
      const pt = [
        a[0] + (b[0] - a[0]) * res.t,
        a[1] + (b[1] - a[1]) * res.t,
        a[2] + (b[2] - a[2]) * res.t,
      ];
      bestEdge = {
        pt,
        label,
        source,
        snapped: source === 'fixture' ? 'fixture_edge' : 'edge',
        depth,
        snapEdge: (!isCurved && segLen >= 0.4) ? { a, b, label, source } : null,
      };
    }
  };

  // 1. Fixture corners & edges
  if (fixtureFeatures) {
    for (let i = 0; i < fixtureFeatures.corners.length; i++) {
      const c = fixtureFeatures.corners[i];
      considerCorner(c.pt, c.label, c.source, c.snapped);
    }
    for (let i = 0; i < fixtureFeatures.edges.length; i++) {
      const e = fixtureFeatures.edges[i];
      considerEdge(e.a, e.b, e.label, e.source, Boolean(e.isCurved));
    }
  }

  // 2. Part CAD edges (stride 6: x,y,z,r,g,b; 2 vertices per segment)
  if (partEdgeData && partEdgeCount >= 2) {
    const numSegs = Math.min(Math.floor(partEdgeCount / 2), 6000);
    for (let s = 0; s < numSegs; s++) {
      const o0 = s * 12;
      const a = [partEdgeData[o0], partEdgeData[o0 + 1], partEdgeData[o0 + 2]];
      const b = [partEdgeData[o0 + 6], partEdgeData[o0 + 7], partEdgeData[o0 + 8]];
      const segLen = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
      if (segLen < 0.05) continue;
      considerEdge(a, b, 'Part Edge', 'part', segLen < 1.2);
      // Only treat endpoints of significant straight edges as crisp snap corners
      if (segLen >= 2.0) {
        considerCorner(a, 'Part Corner', 'part', 'corner');
        considerCorner(b, 'Part Corner', 'part', 'corner');
      }
    }
  } else if (stockMin && stockMax) {
    // Fallback stock box corners & edges when CAD edge buffer is unavailable
    const [x0, y0, z0] = stockMin;
    const [x1, y1, z1] = stockMax;
    const c = [
      [x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0],
      [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1],
    ];
    for (let k = 0; k < 8; k++) considerCorner(c[k], 'Part Corner', 'part', 'corner');
    const pairs = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
    for (const [ia, ib] of pairs) considerEdge(c[ia], c[ib], 'Part Edge', 'part', false);
  }

  // In Angle mode, prefer straight edges when cursor is clearly along an edge (not dead-on a corner)
  const chosen = (preferEdges && bestEdge && bestEdge.snapEdge && (!bestCorner || bestCornerDist > 5.5))
    ? bestEdge
    : (bestCorner || bestEdge);
  if (!chosen) return null;

  const [x, y, z] = chosen.pt;
  if (kind === 'lathe3d') {
    const r = Math.hypot(y, z);
    return {
      kind: 'lathe3d',
      z: x,
      r,
      dia: r * 2,
      rSigned: z >= 0 ? r : -r,
      world: [x, y, z],
      t: chosen.depth,
      source: chosen.source,
      targetLabel: chosen.label,
      snapped: chosen.snapped,
      snapEdge: chosen.snapEdge || null,
    };
  }
  return {
    kind,
    x,
    y,
    z,
    world: [x, y, z],
    t: chosen.depth,
    source: chosen.source,
    targetLabel: chosen.label,
    snapped: chosen.snapped,
    snapEdge: chosen.snapEdge || null,
  };
}

/**
 * Walk collinear adjacent bins in a Lathe 2D profile to recover a full straight/tapered edge segment.
 */
function extendLathe2DProfileRun(zBins, arr, idx, sign) {
  const n = zBins.length;
  if (idx < 0 || idx + 1 >= n) return null;
  const dz0 = zBins[idx + 1] - zBins[idx];
  if (Math.abs(dz0) < 1e-6) return null;
  const slope0 = ((arr[idx + 1] || 0) - (arr[idx] || 0)) / dz0;
  let lo = idx;
  let hi = idx + 1;
  while (lo > 0) {
    const dz = zBins[lo] - zBins[lo - 1];
    if (Math.abs(dz) < 1e-6) break;
    const s = ((arr[lo] || 0) - (arr[lo - 1] || 0)) / dz;
    if (Math.abs(s - slope0) > 0.03) break;
    lo--;
  }
  while (hi + 1 < n) {
    const dz = zBins[hi + 1] - zBins[hi];
    if (Math.abs(dz) < 1e-6) break;
    const s = ((arr[hi + 1] || 0) - (arr[hi] || 0)) / dz;
    if (Math.abs(s - slope0) > 0.03) break;
    hi++;
  }
  return {
    a: [zBins[lo], sign * (arr[lo] || 0), 0],
    b: [zBins[hi], sign * (arr[hi] || 0), 0],
  };
}

/**
 * Direct inverse mapping of screen (mx, my) -> Lathe 2D Section (Z, R, Ø)
 * with smooth snapping to active shaft OD/ID/shoulder profile AND visible fixtures
 * (Chuck Jaws & Tailstock) when within `snapPx` (~12px).
 */
export function pickLathe2D(mx, my, cam2d, L, od, id, snapPx = 12, opts = null) {
  if (!cam2d || !(cam2d.scale > 1e-9)) return null;
  const { originX, originY, scale } = cam2d;
  const toX = (z) => originX + z * scale;
  const toY = (rSigned) => originY - rSigned * scale;

  const rawZ = (mx - originX) / scale;
  const rawRSigned = (originY - my) / scale;

  let bestCorner = null;
  let bestCornerDist = Math.min(snapPx, 9);
  let bestEdge = null;
  let bestEdgeDist = snapPx;

  const testCorner = (z, rSigned, tag, label, source) => {
    const d = Math.hypot(mx - toX(z), my - toY(rSigned));
    if (d < bestCornerDist) {
      bestCornerDist = d;
      bestCorner = { z, rSigned, tag, label, source };
    }
  };

  const testSeg = (zA, rA, zB, rB, tag, label, source, fullEdge = null) => {
    const ax = toX(zA), ay = toY(rA);
    const bx = toX(zB), by = toY(rB);
    const res = closestPointOnSeg2D(mx, my, ax, ay, bx, by);
    if (res.dist < bestEdgeDist) {
      bestEdgeDist = res.dist;
      const edgeA = fullEdge ? fullEdge.a : [zA, rA, 0];
      const edgeB = fullEdge ? fullEdge.b : [zB, rB, 0];
      bestEdge = {
        z: zA + (zB - zA) * res.t,
        rSigned: rA + (rB - rA) * res.t,
        tag,
        label,
        source,
        snapEdge: { a: edgeA, b: edgeB, label, source },
      };
    }
  };

  // 1. Part OD / ID / Face / Shoulder profile snapping
  const zBins = L?.z_bins;
  if (zBins && zBins.length > 1 && od && od.length >= zBins.length) {
    const n = zBins.length;
    const binSize = L.bin_size_mm || Math.abs(zBins[1] - zBins[0]) || 0.2;
    const zMargin = (snapPx + 4) / scale + binSize * 2;
    const zQueryLo = rawZ - zMargin;
    const zQueryHi = rawZ + zMargin;

    for (let i = 0; i < n; i++) {
      const zi = zBins[i];
      if (zi < zQueryLo || zi > zQueryHi) continue;
      const odI = od[i] || 0;
      const idI = id ? (id[i] || 0) : 0;
      const solidI = odI - idI > 0.04;

      const prevSolid = i > 0 && ((od[i - 1] || 0) - (id ? (id[i - 1] || 0) : 0) > 0.04);
      const nextSolid = i + 1 < n && ((od[i + 1] || 0) - (id ? (id[i + 1] || 0) : 0) > 0.04);

      if (solidI) {
        for (const sign of [1, -1]) {
          if (!prevSolid || !nextSolid) {
            testCorner(zi, sign * odI, 'shoulder', 'Part Shoulder', 'part');
            if (idI > 0.04) testCorner(zi, sign * idI, 'shoulder', 'Part Bore Corner', 'part');
            else testCorner(zi, 0, 'face', 'Part Face Center', 'part');
            testSeg(zi, sign * idI, zi, sign * odI, 'face', 'Part Face', 'part');
          }

          if (i + 1 < n && nextSolid) {
            const zNext = zBins[i + 1];
            const odNext = od[i + 1] || 0;
            const idNext = id ? (id[i + 1] || 0) : 0;

            if (Math.abs(odNext - odI) > 0.08) {
              testCorner(zi, sign * odI, 'shoulder', 'Part Shoulder', 'part');
              testCorner(zNext, sign * odNext, 'shoulder', 'Part Shoulder', 'part');
              testSeg(zi, sign * odI, zNext, sign * odNext, 'shoulder', 'Part Shoulder', 'part');
            } else {
              const fullOd = extendLathe2DProfileRun(zBins, od, i, sign);
              testSeg(zi, sign * odI, zNext, sign * odNext, 'od', 'Part OD', 'part', fullOd);
            }

            if (idI > 0.04 || idNext > 0.04) {
              if (Math.abs(idNext - idI) > 0.08) {
                testCorner(zi, sign * idI, 'shoulder', 'Part Bore Step', 'part');
                testCorner(zNext, sign * idNext, 'shoulder', 'Part Bore Step', 'part');
                testSeg(zi, sign * idI, zNext, sign * idNext, 'shoulder', 'Part Bore Step', 'part');
              } else {
                const fullId = id ? extendLathe2DProfileRun(zBins, id, i, sign) : null;
                testSeg(zi, sign * idI, zNext, sign * idNext, 'id', 'Part ID', 'part', fullId);
              }
            }
          }
        }
      }
    }
  }

  // 2. Visible Fixtures (Chuck Jaws & Tailstock) snapping & interior picking
  let interiorFixture = null;
  if (opts && opts.showFixtures) {
    const fx2d = buildLathe2DFixtureSegments(L, opts.ts || null);
    for (const c of fx2d.corners) {
      testCorner(c.z, c.rSigned, c.tag, c.label, 'fixture');
    }
    for (const e of fx2d.edges) {
      testSeg(e.zA, e.rA, e.zB, e.rB, e.tag, e.label, 'fixture');
    }
    for (const rect of fx2d.rects) {
      if (rawZ >= rect.zMin && rawZ <= rect.zMax && rawRSigned >= rect.rMin && rawRSigned <= rect.rMax) {
        interiorFixture = rect;
        break;
      }
    }
  }

  const preferEdges = Boolean(opts?.preferEdges);
  const picked = (preferEdges && bestEdge && (!bestCorner || bestCornerDist > 5.5))
    ? bestEdge
    : (bestCorner || bestEdge);
  const finalZ = picked ? picked.z : rawZ;
  const finalRSigned = picked ? picked.rSigned : rawRSigned;
  const finalR = Math.abs(finalRSigned);

  return {
    kind: 'lathe2d',
    z: finalZ,
    r: finalR,
    dia: finalR * 2,
    rSigned: finalRSigned,
    world: [finalZ, 0, finalR],
    snapped: picked ? picked.tag : null,
    source: picked ? picked.source : (interiorFixture ? 'fixture' : 'part'),
    targetLabel: picked ? picked.label : (interiorFixture ? interiorFixture.label : null),
    snapEdge: picked?.snapEdge || null,
  };
}

/* ============================================================================
 * LINE ANGLE & BETWEEN-LINES / 3-POINT ANGLE MATH
 * ============================================================================ */

function cleanDeg(deg) {
  if (!Number.isFinite(deg)) return 0;
  let d = deg;
  if (Math.abs(d) < 1e-7) d = 0;
  if (Math.abs(d - 360) < 1e-7) d = 0;
  return d;
}

/**
 * Compute line angle metrics for any 2-point segment P1 -> P2.
 * - Mill (mill3/mill5):
 *   - `angleXYDeg`: azimuth in XY plane [0, 360) from +X axis (CCW)
 *   - `angleXYSignedDeg`: signed angle in (-180, 180]
 *   - `angleFromXDeg`: acute angle to X-axis [0, 90]
 *   - `angleFromYDeg`: acute angle to Y-axis [0, 90]
 *   - `elevationDeg`: 3D pitch/elevation angle [-90, 90] from XY plane
 *   - `hasElevation`: true when |ΔZ| > 0.01 mm and XY > 0.01 mm
 * - Lathe (lathe2d/lathe3d):
 *   - `taperHalfAngleDeg`: taper half-angle from Z-axis [0, 90] (per side)
 *   - `taperIncludedAngleDeg`: full included taper angle [0, 180] (2× half-angle)
 *   - `angleXZDeg`: directed angle in section XZ plane [0, 360)
 */
export function computeLineAngles(p1, p2, kind = null) {
  if (!p1 || !p2) return null;
  const effKind = kind || p1.kind || p2.kind || 'mill3';

  if (effKind === 'lathe2d' || effKind === 'lathe3d') {
    const dz = (p2.z || 0) - (p1.z || 0);
    const dr = (p2.r || 0) - (p1.r || 0);
    const r1s = p1.rSigned != null ? p1.rSigned : (p1.r || 0);
    const r2s = p2.rSigned != null ? p2.rSigned : (p2.r || 0);
    const drSigned = r2s - r1s;
    const len = Math.hypot(dz, dr);
    const lenSigned = Math.hypot(dz, drSigned);
    if (len < 1e-9 && lenSigned < 1e-9) {
      return {
        valid: false,
        taperHalfAngleDeg: null,
        taperIncludedAngleDeg: null,
        angleXZDeg: null,
      };
    }
    const taperHalfAngleDeg = cleanDeg(Math.atan2(Math.abs(dr), Math.abs(dz)) * RAD2DEG);
    const taperIncludedAngleDeg = cleanDeg(taperHalfAngleDeg * 2);
    const rawXZ = Math.atan2(drSigned, dz) * RAD2DEG;
    const angleXZDeg = cleanDeg((rawXZ + 360) % 360);
    return {
      valid: true,
      taperHalfAngleDeg,
      taperIncludedAngleDeg,
      angleXZDeg,
    };
  }

  const dx = (p2.x || 0) - (p1.x || 0);
  const dy = (p2.y || 0) - (p1.y || 0);
  const dz = (p2.z || 0) - (p1.z || 0);
  const distXY = Math.hypot(dx, dy);
  const dist3d = Math.hypot(dx, dy, dz);
  if (dist3d < 1e-9) {
    return {
      valid: false,
      angleXYDeg: null,
      angleXYSignedDeg: null,
      angleFromXDeg: null,
      angleFromYDeg: null,
      elevationDeg: null,
      hasElevation: false,
    };
  }

  let angleXYDeg = null;
  let angleXYSignedDeg = null;
  let angleFromXDeg = null;
  let angleFromYDeg = null;
  if (distXY > 1e-6) {
    const signed = Math.atan2(dy, dx) * RAD2DEG;
    angleXYSignedDeg = Math.abs(signed) < 1e-7 ? 0 : signed;
    angleXYDeg = cleanDeg((signed + 360) % 360);
    angleFromXDeg = cleanDeg(Math.atan2(Math.abs(dy), Math.abs(dx)) * RAD2DEG);
    angleFromYDeg = cleanDeg(90 - angleFromXDeg);
  }
  const elevationDeg = cleanDeg(Math.atan2(dz, distXY) * RAD2DEG);
  const hasElevation = Math.abs(dz) > 0.01 && distXY > 0.01;

  return {
    valid: true,
    angleXYDeg,
    angleXYSignedDeg,
    angleFromXDeg,
    angleFromYDeg,
    elevationDeg,
    hasElevation,
  };
}

function pointToVec3(pt, kind) {
  if (!pt) return null;
  if (Array.isArray(pt)) {
    return [Number(pt[0]) || 0, Number(pt[1]) || 0, Number(pt[2]) || 0];
  }
  const k = kind || pt.kind || 'mill3';
  if (k === 'lathe2d') {
    const rS = pt.rSigned != null ? pt.rSigned : (pt.r || 0);
    return [Number(pt.z) || 0, Number(rS) || 0, 0];
  }
  if (k === 'lathe3d') {
    if (Array.isArray(pt.world) && pt.world.length >= 3) {
      return [Number(pt.world[0]) || 0, Number(pt.world[1]) || 0, Number(pt.world[2]) || 0];
    }
    return [Number(pt.z) || 0, 0, Number(pt.r) || 0];
  }
  return [Number(pt.x) || 0, Number(pt.y) || 0, Number(pt.z) || 0];
}

/**
 * Compute exact interior angle ∠P1-Vertex-P2 for 3-point vertex angle measurement.
 * Safely guards zero-length degenerate legs.
 */
export function computeThreePointAngle(p1, vertex, p2, kind = null) {
  const a = pointToVec3(p1, kind);
  const v = pointToVec3(vertex, kind);
  const b = pointToVec3(p2, kind);
  if (!a || !v || !b) {
    return { valid: false, reason: 'missing_point', angleDeg: null, supplementDeg: null };
  }

  const v1 = [a[0] - v[0], a[1] - v[1], a[2] - v[2]];
  const v2 = [b[0] - v[0], b[1] - v[1], b[2] - v[2]];
  const len1 = Math.hypot(v1[0], v1[1], v1[2]);
  const len2 = Math.hypot(v2[0], v2[1], v2[2]);
  if (len1 < 1e-7 || len2 < 1e-7) {
    return {
      valid: false,
      reason: 'zero_length',
      angleDeg: null,
      supplementDeg: null,
      reflexDeg: null,
      leg1Len: len1,
      leg2Len: len2,
    };
  }

  const u1 = [v1[0] / len1, v1[1] / len1, v1[2] / len1];
  const u2 = [v2[0] / len2, v2[1] / len2, v2[2] / len2];
  const dot = clamp(u1[0] * u2[0] + u1[1] * u2[1] + u1[2] * u2[2], -1, 1);
  const angleDeg = cleanDeg(Math.acos(dot) * RAD2DEG);
  const supplementDeg = cleanDeg(180 - angleDeg);
  const reflexDeg = cleanDeg(360 - angleDeg);

  // Also compute XY-plane projected angle for 3D Mill setups
  let angleXYDeg = null;
  const effKind = kind || p1?.kind || vertex?.kind || 'mill3';
  if (effKind !== 'lathe2d' && effKind !== 'lathe3d') {
    const l1xy = Math.hypot(v1[0], v1[1]);
    const l2xy = Math.hypot(v2[0], v2[1]);
    if (l1xy > 1e-6 && l2xy > 1e-6) {
      const dotXY = clamp((v1[0] * v2[0] + v1[1] * v2[1]) / (l1xy * l2xy), -1, 1);
      angleXYDeg = cleanDeg(Math.acos(dotXY) * RAD2DEG);
    }
  }

  return {
    valid: true,
    mode: '3point',
    vertex: v,
    u1,
    u2,
    a,
    b,
    leg1Len: len1,
    leg2Len: len2,
    angleDeg,
    acuteDeg: Math.min(angleDeg, supplementDeg),
    supplementDeg,
    reflexDeg,
    angleXYDeg,
    parallel: angleDeg < 0.01 || Math.abs(angleDeg - 180) < 0.01,
  };
}

/**
 * Compute exact angle between two 3D/2D line segments `line1 = { a, b }` and `line2 = { a, b }`.
 * Handles shared-vertex corners (preserving exact obtuse/acute interior angle), intersecting lines,
 * skew 3D lines (closest-approach midpoint), parallel lines (0°), and zero-length degeneracy.
 */
export function computeTwoLineAngle(line1, line2, kind = null) {
  if (!line1 || !line2) {
    return { valid: false, reason: 'missing_line', angleDeg: null, supplementDeg: null };
  }
  const a1 = pointToVec3(line1.a, kind);
  const b1 = pointToVec3(line1.b, kind);
  const a2 = pointToVec3(line2.a, kind);
  const b2 = pointToVec3(line2.b, kind);
  if (!a1 || !b1 || !a2 || !b2) {
    return { valid: false, reason: 'missing_point', angleDeg: null, supplementDeg: null };
  }

  const d1 = [b1[0] - a1[0], b1[1] - a1[1], b1[2] - a1[2]];
  const d2 = [b2[0] - a2[0], b2[1] - a2[1], b2[2] - a2[2]];
  const len1 = Math.hypot(d1[0], d1[1], d1[2]);
  const len2 = Math.hypot(d2[0], d2[1], d2[2]);
  if (len1 < 1e-7 || len2 < 1e-7) {
    return {
      valid: false,
      reason: 'zero_length',
      angleDeg: null,
      supplementDeg: null,
      acuteDeg: null,
      parallel: false,
    };
  }

  const n1 = [d1[0] / len1, d1[1] / len1, d1[2] / len1];
  const n2 = [d2[0] / len2, d2[1] / len2, d2[2] / len2];

  // Check if the two segments share an endpoint vertex (within 1e-3 mm)
  const dist3 = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
  const sharedPairs = [
    [a1, b1, a2, b2],
    [a1, b1, b2, a2],
    [b1, a1, a2, b2],
    [b1, a1, b2, a2],
  ];
  for (const [v1, far1, v2, far2] of sharedPairs) {
    if (dist3(v1, v2) < 1e-3) {
      const res = computeThreePointAngle(far1, v1, far2, kind);
      return {
        ...res,
        mode: '2line',
        sharedVertex: true,
        line1Label: line1.label || null,
        line2Label: line2.label || null,
      };
    }
  }

  // Parallel check via cross product magnitude
  const cx = n1[1] * n2[2] - n1[2] * n2[1];
  const cy = n1[2] * n2[0] - n1[0] * n2[2];
  const cz = n1[0] * n2[1] - n1[1] * n2[0];
  const crossLen = Math.hypot(cx, cy, cz);

  const mid1 = [(a1[0] + b1[0]) * 0.5, (a1[1] + b1[1]) * 0.5, (a1[2] + b1[2]) * 0.5];
  const mid2 = [(a2[0] + b2[0]) * 0.5, (a2[1] + b2[1]) * 0.5, (a2[2] + b2[2]) * 0.5];

  if (crossLen < 1e-6) {
    return {
      valid: true,
      mode: '2line',
      sharedVertex: false,
      parallel: true,
      angleDeg: 0,
      acuteDeg: 0,
      supplementDeg: 180,
      reflexDeg: 360,
      angleXYDeg: 0,
      vertex: [(mid1[0] + mid2[0]) * 0.5, (mid1[1] + mid2[1]) * 0.5, (mid1[2] + mid2[2]) * 0.5],
      u1: n1,
      u2: n1,
      leg1Len: len1,
      leg2Len: len2,
      line1Label: line1.label || null,
      line2Label: line2.label || null,
    };
  }

  // Closest-approach points on infinite lines L1(s) = a1 + s*n1 and L2(t) = a2 + t*n2
  const w0 = [a1[0] - a2[0], a1[1] - a2[1], a1[2] - a2[2]];
  const bDot = n1[0] * n2[0] + n1[1] * n2[1] + n1[2] * n2[2];
  const dDot = n1[0] * w0[0] + n1[1] * w0[1] + n1[2] * w0[2];
  const eDot = n2[0] * w0[0] + n2[1] * w0[1] + n2[2] * w0[2];
  const denom = Math.max(1e-12, 1 - bDot * bDot);
  const s = (bDot * eDot - dDot) / denom;
  const t = (eDot - bDot * dDot) / denom;
  const pClose1 = [a1[0] + s * n1[0], a1[1] + s * n1[1], a1[2] + s * n1[2]];
  const pClose2 = [a2[0] + t * n2[0], a2[1] + t * n2[1], a2[2] + t * n2[2]];
  const vertex = [
    (pClose1[0] + pClose2[0]) * 0.5,
    (pClose1[1] + pClose2[1]) * 0.5,
    (pClose1[2] + pClose2[2]) * 0.5,
  ];
  const skewDist = dist3(pClose1, pClose2);

  // Orient u1, u2 so dot(u1, u2) >= 0 (acute angle in [0, 90] between infinite lines)
  // while preferring directions pointing toward segment midpoints
  let u1 = n1.slice();
  const toMid1 = [mid1[0] - vertex[0], mid1[1] - vertex[1], mid1[2] - vertex[2]];
  if (toMid1[0] * u1[0] + toMid1[1] * u1[1] + toMid1[2] * u1[2] < 0) {
    u1 = [-u1[0], -u1[1], -u1[2]];
  }
  let u2 = n2.slice();
  if (u1[0] * u2[0] + u1[1] * u2[1] + u1[2] * u2[2] < 0) {
    u2 = [-u2[0], -u2[1], -u2[2]];
  }

  const absDot = clamp(Math.abs(n1[0] * n2[0] + n1[1] * n2[1] + n1[2] * n2[2]), 0, 1);
  const acuteDeg = cleanDeg(Math.acos(absDot) * RAD2DEG);
  const supplementDeg = cleanDeg(180 - acuteDeg);

  let angleXYDeg = null;
  if (kind !== 'lathe2d' && kind !== 'lathe3d') {
    const l1xy = Math.hypot(d1[0], d1[1]);
    const l2xy = Math.hypot(d2[0], d2[1]);
    if (l1xy > 1e-6 && l2xy > 1e-6) {
      const dotXY = clamp(Math.abs((d1[0] * d2[0] + d1[1] * d2[1]) / (l1xy * l2xy)), 0, 1);
      angleXYDeg = cleanDeg(Math.acos(dotXY) * RAD2DEG);
    }
  }

  return {
    valid: true,
    mode: '2line',
    sharedVertex: false,
    parallel: false,
    skewDist,
    vertex,
    u1,
    u2,
    leg1Len: len1,
    leg2Len: len2,
    angleDeg: acuteDeg,
    acuteDeg,
    supplementDeg,
    reflexDeg: cleanDeg(360 - acuteDeg),
    angleXYDeg,
    line1Label: line1.label || null,
    line2Label: line2.label || null,
  };
}

/**
 * Compute all machinist distance, delta & line-angle metrics between two picked points.
 */
export function computeMeasurementMetrics(p1, p2, kind = null) {
  if (!p1 || !p2) return null;
  const effKind = kind || p1.kind || p2.kind || 'mill3';
  const angles = computeLineAngles(p1, p2, effKind);

  if (effKind === 'lathe2d' || effKind === 'lathe3d') {
    const dz = (p2.z || 0) - (p1.z || 0);
    const dr = (p2.r || 0) - (p1.r || 0);
    const ddia = (p2.dia ?? (p2.r || 0) * 2) - (p1.dia ?? (p1.r || 0) * 2);
    let dist;
    if (effKind === 'lathe3d' && Array.isArray(p1.world) && Array.isArray(p2.world)) {
      dist = Math.hypot(
        p2.world[0] - p1.world[0],
        p2.world[1] - p1.world[1],
        p2.world[2] - p1.world[2]
      );
    } else {
      const r1s = p1.rSigned != null ? p1.rSigned : (p1.r || 0);
      const r2s = p2.rSigned != null ? p2.rSigned : (p2.r || 0);
      dist = Math.hypot(dz, r2s - r1s);
    }
    return {
      kind: effKind,
      dz,
      dr,
      ddia,
      dist,
      absDz: Math.abs(dz),
      absDr: Math.abs(dr),
      absDdia: Math.abs(ddia),
      taperHalfAngleDeg: angles?.taperHalfAngleDeg ?? null,
      taperIncludedAngleDeg: angles?.taperIncludedAngleDeg ?? null,
      angleXZDeg: angles?.angleXZDeg ?? null,
    };
  }

  const dx = (p2.x || 0) - (p1.x || 0);
  const dy = (p2.y || 0) - (p1.y || 0);
  const dz = (p2.z || 0) - (p1.z || 0);
  const distXY = Math.hypot(dx, dy);
  const dist3d = Math.hypot(dx, dy, dz);
  return {
    kind: effKind,
    dx,
    dy,
    dz,
    distXY,
    dist3d,
    absDx: Math.abs(dx),
    absDy: Math.abs(dy),
    absDz: Math.abs(dz),
    angleXYDeg: angles?.angleXYDeg ?? null,
    angleXYSignedDeg: angles?.angleXYSignedDeg ?? null,
    angleFromXDeg: angles?.angleFromXDeg ?? null,
    angleFromYDeg: angles?.angleFromYDeg ?? null,
    elevationDeg: angles?.elevationDeg ?? null,
    hasElevation: Boolean(angles?.hasElevation),
  };
}

/**
 * Normalize programmatic point input from dev-API `viz.measure({ from, to })`.
 */
function normalizeApiPoint(pt, kind) {
  if (!pt) return null;
  if (kind === 'lathe2d' || kind === 'lathe3d') {
    let z = 0;
    let r = 0;
    let rSigned = 0;
    let world = null;
    if (Array.isArray(pt)) {
      if (pt.length >= 3) {
        // Accept [z, y, r] or [r, 0, z] — wait: for Lathe 3D world [x=z, y, z=r] or 2D [z, r]
        // Standard convention: 2-element [z, r] or 3-element world [z, y, r]
        z = Number(pt[0]) || 0;
        const wy = Number(pt[1]) || 0;
        const wz = Number(pt[2]) || 0;
        r = Math.hypot(wy, wz);
        rSigned = wz >= 0 ? r : -r;
        world = [z, wy, wz];
      } else {
        z = Number(pt[0]) || 0;
        rSigned = Number(pt[1]) || 0;
        r = Math.abs(rSigned);
        world = [z, 0, r];
      }
    } else if (typeof pt === 'object') {
      z = Number(pt.z ?? pt.Z ?? 0) || 0;
      if (pt.dia != null || pt.diameter != null) {
        const d = Number(pt.dia ?? pt.diameter) || 0;
        rSigned = d * 0.5;
        r = Math.abs(rSigned);
      } else if (pt.r != null || pt.radius != null || pt.x != null) {
        rSigned = Number(pt.r ?? pt.radius ?? pt.x) || 0;
        r = Math.abs(rSigned);
      }
      world = Array.isArray(pt.world) ? pt.world.slice(0, 3).map(Number) : [z, 0, r];
    }
    return {
      kind,
      z,
      r,
      dia: r * 2,
      rSigned,
      world,
      snapped: null,
    };
  }

  let x = 0, y = 0, z = 0;
  if (Array.isArray(pt)) {
    x = Number(pt[0]) || 0;
    y = Number(pt[1]) || 0;
    z = Number(pt[2]) || 0;
  } else if (typeof pt === 'object') {
    x = Number(pt.x ?? pt.X ?? 0) || 0;
    y = Number(pt.y ?? pt.Y ?? 0) || 0;
    z = Number(pt.z ?? pt.Z ?? 0) || 0;
  }
  return {
    kind,
    x,
    y,
    z,
    world: [x, y, z],
  };
}

/**
 * Draw a crisp rounded pill with text, clamped cleanly inside viewport [W, H].
 */
function drawClampedPill(ctx, x, y, text, isDark, opts = {}) {
  const {
    W = 800,
    H = 600,
    align = 'center',
    font = '600 11px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace',
    padX = 8,
    height = 22,
    borderColor = isDark ? 'rgba(34, 211, 238, 0.85)' : 'rgba(8, 145, 178, 0.90)',
    bgColor = isDark ? 'rgba(9, 14, 22, 0.92)' : 'rgba(255, 255, 255, 0.95)',
    textColor = isDark ? '#e0f2fe' : '#0f172a',
  } = opts;

  ctx.save();
  ctx.font = font;
  const tw = ctx.measureText(text).width;
  const bw = Math.ceil(tw + padX * 2);
  const bh = height;

  let bx = align === 'left' ? x : align === 'right' ? x - bw : x - bw * 0.5;
  let by = y - bh * 0.5;
  bx = clamp(bx, 8, Math.max(8, W - bw - 8));
  by = clamp(by, 8, Math.max(8, H - bh - 8));

  const r = 5;
  ctx.beginPath();
  ctx.moveTo(bx + r, by);
  ctx.lineTo(bx + bw - r, by);
  ctx.quadraticCurveTo(bx + bw, by, bx + bw, by + r);
  ctx.lineTo(bx + bw, by + bh - r);
  ctx.quadraticCurveTo(bx + bw, by + bh, bx + bw - r, by + bh);
  ctx.lineTo(bx + r, by + bh);
  ctx.quadraticCurveTo(bx, by + bh, bx, by + bh - r);
  ctx.lineTo(bx, by + r);
  ctx.quadraticCurveTo(bx, by, bx + r, by);
  ctx.closePath();

  ctx.fillStyle = bgColor;
  ctx.fill();
  ctx.lineWidth = 1.2;
  ctx.strokeStyle = borderColor;
  ctx.stroke();

  ctx.fillStyle = textColor;
  ctx.textBaseline = 'middle';
  ctx.textAlign = 'left';
  ctx.fillText(text, bx + padX, by + bh * 0.5 + 0.5);
  ctx.restore();
}

function escHtml(str) {
  return String(str ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;');
}

function sameEdgeSeg(e1, e2) {
  if (!e1 || !e2 || !e1.a || !e1.b || !e2.a || !e2.b) return false;
  const d = (p, q) => Math.hypot(p[0] - q[0], p[1] - q[1], p[2] - q[2]);
  return (d(e1.a, e2.a) < 1e-3 && d(e1.b, e2.b) < 1e-3) ||
         (d(e1.a, e2.b) < 1e-3 && d(e1.b, e2.a) < 1e-3);
}

/**
 * Transform a world-space point into workpiece-local space using transpose of partRot around partPivot.
 */
function pointWorldToPart(pt, partRot, partPivot) {
  if (!partRot) return pt;
  const px = partPivot ? partPivot[0] : 0;
  const py = partPivot ? partPivot[1] : 0;
  const pz = partPivot ? partPivot[2] : 0;
  const ox = pt[0] - px;
  const oy = pt[1] - py;
  const oz = pt[2] - pz;
  return [
    px + partRot[0] * ox + partRot[1] * oy + partRot[2] * oz,
    py + partRot[3] * ox + partRot[4] * oy + partRot[5] * oz,
    pz + partRot[6] * ox + partRot[7] * oy + partRot[8] * oz,
  ];
}

/**
 * Interactive Measure Controller owned by ClearNCVisualizer.
 */
export class MeasureController {
  constructor(visualizer) {
    this.viz = visualizer;
    this.active = false;
    this.mode = 'distance'; // 'distance' | 'angle'
    this.hover = null;
    this.p1 = null;
    this.p2 = null;
    this.anglePts = [];   // Up to 3 points [A, V, B] for 3-point vertex angle
    this.angleLines = []; // Up to 2 snapped edge segments [L1, L2] for 2-line angle
    this._scene = null;
    this._fxCacheKey = '';
    this._fxCache = null;
    this.cardEl = null;
    this._onKeyDown = (e) => {
      if (e.key !== 'Escape') return;
      const orig = (typeof e.composedPath === 'function' && e.composedPath()[0]) || e.target;
      const tag = orig?.tagName;
      if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || orig?.isContentEditable) {
        return;
      }
      if (this.handleEscape()) {
        e.preventDefault();
      }
    };
    if (typeof window !== 'undefined') {
      window.addEventListener('keydown', this._onKeyDown);
    }
  }

  mount(stageEl) {
    if (!stageEl || this.cardEl) return;
    const card = document.createElement('div');
    card.className = 'viz-measure-card';
    card.dataset.el = 'measure-card';
    card.style.display = 'none';
    card.addEventListener('click', (e) => {
      e.stopPropagation();
      const modeBtn = e.target.closest('[data-measure-mode]');
      if (modeBtn) {
        this.setMode(modeBtn.dataset.measureMode);
        return;
      }
      const act = e.target.closest('[data-measure-act]')?.dataset.measureAct;
      if (act === 'clear') {
        this.clear();
      } else if (act === 'close') {
        this.setActive(false);
      }
    });
    stageEl.appendChild(card);
    this.cardEl = card;
  }

  destroy() {
    if (typeof window !== 'undefined') {
      window.removeEventListener('keydown', this._onKeyDown);
    }
  }

  setMode(mode, { render = true } = {}) {
    const next = mode === 'angle' ? 'angle' : 'distance';
    if (this.mode === next) return;
    this.mode = next;
    this.p1 = null;
    this.p2 = null;
    this.anglePts = [];
    this.angleLines = [];
    this._syncCard();
    if (render) this.viz.render();
  }

  setActive(enabled) {
    const next = Boolean(enabled);
    this.active = next;
    this.viz.showMeasure = next;
    const btn = this.viz.hostEl?.querySelector('[data-toggle="measure"]');
    if (btn) btn.classList.toggle('active', next);
    if (!next) {
      this.hover = null;
      if (this.viz.canvas) this.viz.canvas.style.cursor = '';
    }
    this._syncCard();
    this.viz._updateChrome?.();
    this.viz.render();
  }

  clear({ render = true } = {}) {
    this.p1 = null;
    this.p2 = null;
    this.anglePts = [];
    this.angleLines = [];
    this._syncCard();
    if (render) this.viz.render();
  }

  _hasAnySelection() {
    return Boolean(this.p1 || this.p2 || this.anglePts.length > 0 || this.angleLines.length > 0);
  }

  handleContextChange({ preserveLatheSwitch = false } = {}) {
    this._fxCacheKey = '';
    this._fxCache = null;
    if (preserveLatheSwitch && (this.p1?.kind === 'lathe2d' || this.p1?.kind === 'lathe3d')) {
      this.hover = null;
      this._syncCard();
      return;
    }
    this.hover = null;
    this.p1 = null;
    this.p2 = null;
    this.anglePts = [];
    this.angleLines = [];
    this._syncCard();
  }

  handleEscape() {
    if (!this.active) return false;
    if (this._hasAnySelection()) {
      this.clear();
      return true;
    }
    this.setActive(false);
    return true;
  }

  /**
   * Snapshot active frame scene for zero-overhead picking & overlay projection.
   */
  updateScene(scene) {
    this._scene = scene;
  }

  _activeKind() {
    if (this._scene?.kind) return this._scene.kind;
    const sim = this.viz.simulation;
    if (sim?.flavor === 'lathe') {
      return this.viz.latheView === '3d' ? 'lathe3d' : 'lathe2d';
    }
    const setup = this.viz._activeSetup?.();
    if (setup?.mill5) return 'mill5';
    return 'mill3';
  }

  _getSceneFixtures(s) {
    if (!s || s.showFixtures === false) return null;

    if (s.kind === 'mill3' && s.M) {
      const M = s.M;
      const fxCount = Number.isFinite(s.fxCount) ? s.fxCount : 0;
      const underSupports = s.underSupports ?? resolveUnderSupports(M, s.setup ?? null, s.sim ?? null);
      const usKey = buildUnderSupportsCacheKey(underSupports, fxCount, s.activeStageName ?? null, s.setup ?? null);
      const key = `m3:${M.workholding_type || ''}:${M.jaw_top_z_mm ?? M.jaw_top_z ?? ''}:${M.front_jaw_y_mm ?? ''}:${M.rear_jaw_y_mm ?? ''}:${M.parallels_top_z_mm ?? ''}:${M.vise_stop_x_mm ?? ''}:${fxCount}:${M.clamps?.length || 0}:${M.toe_clamps?.length || 0}:${M.subplate ? 1 : 0}:${M.soft_jaw_contour ? 1 : 0}:${usKey}:${M.stock_min?.join(',')}`;
      if (this._fxCacheKey === key && this._fxCache) return this._fxCache;
      const primitives = buildMill3FixturePrimitives(M, fxCount, {
        underSupports,
        activeStageName: s.activeStageName ?? null,
        setup: s.setup ?? null,
        sim: s.sim ?? null,
      });
      const features = extractFixtureSnapFeatures(primitives);
      this._fxCacheKey = key;
      this._fxCache = { primitives, features };
      return this._fxCache;
    }

    if (s.kind === 'mill5' && s.M5) {
      const M5 = s.M5;
      const includeBase = Boolean(s.isMachineView && s.isIntegrex);
      const fx = M5.fixture || {};
      const key = `m5:${M5.kinematics || ''}:${fx.fixture_type || ''}:${fx.base_z_mm ?? ''}:${fx.top_z_mm ?? ''}:${includeBase ? 1 : 0}:${M5.stock_min?.join(',')}`;
      if (this._fxCacheKey === key && this._fxCache) return this._fxCache;
      const primitives = buildMill5FixturePrimitives(M5, { includeMachineBase: includeBase });
      const partFeatures = extractFixtureSnapFeatures(primitives, 'part');
      this._fxCacheKey = key;
      this._fxCache = { primitives, features: partFeatures };
      return this._fxCache;
    }

    if (s.kind === 'lathe3d' && s.L) {
      const L = s.L;
      const ts = s.ts || null;
      const key = `l3:${L.jaw_face_z_mm ?? ''}:${L.grip_len_mm ?? ''}:${L.stock_dia_mm ?? ''}:${ts ? `${ts.tipZ.toFixed(2)}:${ts.bodyFrontZ?.toFixed(1)}` : 'nots'}`;
      if (this._fxCacheKey === key && this._fxCache) return this._fxCache;
      const primitives = buildLathe3DFixturePrimitives(L, ts);
      const features = extractFixtureSnapFeatures(primitives);
      this._fxCacheKey = key;
      this._fxCache = { primitives, features };
      return this._fxCache;
    }

    return null;
  }

  pickAt(mx, my) {
    const s = this._scene;
    if (!s) return null;
    const preferEdges = this.mode === 'angle';
    const showFx = s.showFixtures !== false;

    if (s.kind === 'lathe2d') {
      const hit = pickLathe2D(mx, my, s.cam2d, s.L, s.od, s.id, 12, {
        showFixtures: showFx,
        ts: s.ts || null,
        preferEdges,
      });
      return hit ? { ...hit, mx, my } : null;
    }

    if (s.kind === 'lathe3d') {
      const ray = screenToRay3D(s.cam, mx, my);
      let partHit = null;
      if (s.exactTriData && s.exactTriVertCount >= 3) {
        const bvhHit = raycastExactTriangleBvh(ray, s.exactTriData, s.exactTriVertCount, 9, s.exactFrameKeyObj, 'lathe3d');
        if (bvhHit) {
          const r = Math.hypot(bvhHit.y, bvhHit.z);
          partHit = {
            kind: 'lathe3d',
            z: bvhHit.x,
            r,
            dia: r * 2,
            rSigned: bvhHit.z >= 0 ? r : -r,
            world: bvhHit.world,
            normal: bvhHit.normal,
            t: bvhHit.t,
            source: 'part',
            targetLabel: 'Part Surface',
          };
        }
      }
      if (!partHit) {
        partHit = raycastLathe3DCutaway(ray, s.L, s.od, s.id);
        if (partHit) {
          partHit.source = 'part';
          partHit.targetLabel = partHit.surface === 'cutaway' ? 'Part Section' : 'Part Surface';
        }
      }

      const fxData = showFx ? this._getSceneFixtures(s) : null;
      let fxHit = null;
      if (fxData && fxData.primitives.length > 0) {
        const rawFx = raycastFixturePrimitives(ray, fxData.primitives);
        if (rawFx) {
          const r = Math.hypot(rawFx.y, rawFx.z);
          fxHit = {
            kind: 'lathe3d',
            z: rawFx.x,
            r,
            dia: r * 2,
            rSigned: rawFx.z >= 0 ? r : -r,
            world: rawFx.world,
            t: rawFx.t,
            source: 'fixture',
            targetLabel: rawFx.targetLabel,
            fixtureCategory: rawFx.fixtureCategory,
          };
        }
      }

      const surfHit = (fxHit && (!partHit || fxHit.t < partHit.t - 1e-3)) ? fxHit : partHit;
      const projFn = typeof s.project === 'function' ? s.project : (x, y, z) => project3D(s.cam, x, y, z);
      const exactSnap = s.exactFeatures && (!surfHit || surfHit.source !== 'fixture')
        ? snapToExactFeatures({
            mx,
            my,
            projectFn: projFn,
            exactFeatures: s.exactFeatures,
            surfaceHit: surfHit,
            snapPx: 10,
            kind: 'lathe3d',
            preferEdges,
          })
        : null;
      const snapHit = fxData
        ? snapTo3DFeatures({
            mx,
            my,
            projectFn: projFn,
            fixtureFeatures: fxData.features,
            partEdgeData: s.exactEdgeData || null,
            partEdgeCount: s.exactEdgeCount || 0,
            surfaceHit: surfHit,
            snapPx: 9,
            kind: 'lathe3d',
            preferEdges,
          })
        : null;
      const finalHit =
        (snapHit && snapHit.source === 'fixture' && (!exactSnap || snapHit.t <= exactSnap.t + 0.5))
          ? snapHit
          : (exactSnap || snapHit || surfHit);
      return finalHit ? { ...finalHit, mx, my } : null;
    }

    if (s.kind === 'mill3') {
      const ray = screenToRay3D(s.cam, mx, my);
      let partHit = null;
      if (s.exactTriData && s.exactTriVertCount >= 3) {
        partHit = raycastExactTriangleBvh(ray, s.exactTriData, s.exactTriVertCount, 9, s.exactFrameKeyObj, 'mill3');
      } else if (s.volTriData && s.volTriVertCount > 0) {
        partHit = raycastTriangleMesh(ray, s.volTriData, s.volTriVertCount, 9, s.volMeshKeyObj);
      } else if (s.cadTriData && s.cadTriVertCount > 0) {
        partHit = raycastTriangleMesh(ray, s.cadTriData, s.cadTriVertCount, 9, s.cadMeshKeyObj);
      }
      if (!partHit) {
        const heights = typeof s.getHeights === 'function' ? s.getHeights() : s.heights;
        const bottom = typeof s.getBottom === 'function' ? s.getBottom() : s.bottom;
        partHit = raycastMillHeightfield(ray, s.M, heights, bottom);
      }
      if (partHit) {
        partHit = { ...partHit, kind: 'mill3', source: 'part', targetLabel: partHit.targetLabel || 'Part Surface' };
      }

      const fxData = showFx ? this._getSceneFixtures(s) : null;
      const fxHit = fxData && fxData.primitives.length > 0
        ? raycastFixturePrimitives(ray, fxData.primitives)
        : null;

      const surfHit = (fxHit && (!partHit || fxHit.t < partHit.t - 1e-3))
        ? { ...fxHit, kind: 'mill3' }
        : partHit;

      const projFn = typeof s.project === 'function' ? s.project : (x, y, z) => project3D(s.cam, x, y, z);
      const exactSnap = s.exactFeatures && (!surfHit || surfHit.source !== 'fixture')
        ? snapToExactFeatures({
            mx,
            my,
            projectFn: projFn,
            exactFeatures: s.exactFeatures,
            surfaceHit: surfHit,
            snapPx: 10,
            kind: 'mill3',
            preferEdges,
          })
        : null;
      const snapHit = snapTo3DFeatures({
        mx,
        my,
        projectFn: projFn,
        fixtureFeatures: fxData ? fxData.features : null,
        partEdgeData: s.exactEdgeData || s.partEdgeData || null,
        partEdgeCount: s.exactEdgeCount || s.partEdgeCount || 0,
        stockMin: s.M?.stock_min || null,
        stockMax: s.M?.stock_max || null,
        surfaceHit: surfHit,
        snapPx: 9,
        kind: 'mill3',
        preferEdges,
      });

      const finalHit =
        (snapHit && snapHit.source === 'fixture' && (!exactSnap || snapHit.t <= exactSnap.t + 0.5))
          ? snapHit
          : (exactSnap || snapHit || surfHit);
      return finalHit ? { ...finalHit, mx, my } : null;
    }

    if (s.kind === 'mill5') {
      const worldRay = screenToRay3D(s.cam, mx, my);
      const usePartTransform = Boolean(s.isMachineView || s.isIntegrex);
      const partRay = usePartTransform
        ? rayToPartSpace(worldRay, s.partRot, s.partPivot)
        : worldRay;

      let partHit = null;
      if (s.exactTriData && s.exactTriVertCount >= 3) {
        partHit = raycastExactTriangleBvh(partRay, s.exactTriData, s.exactTriVertCount, 9, s.exactFrameKeyObj, 'mill5');
      } else if (s.cadTriData && s.cadTriVertCount > 0) {
        partHit = raycastTriangleMesh(partRay, s.cadTriData, s.cadTriVertCount, 9, s.cadMeshObj);
      } else if (s.curVoxels) {
        partHit = raycastVoxelGrid(partRay, s.M5, s.curVoxels);
      }
      if (!partHit) {
        partHit = raycastStockFallback(partRay, s.M5);
      }
      if (partHit) {
        partHit = { ...partHit, kind: 'mill5', source: 'part', targetLabel: partHit.targetLabel || 'Part Surface' };
      }

      const fxData = showFx ? this._getSceneFixtures(s) : null;
      let fxHit = null;
      if (fxData && fxData.primitives.length > 0) {
        fxHit = raycastFixturePrimitives(partRay, fxData.primitives, 'part');
        if (s.isMachineView && s.isIntegrex) {
          const worldFxHit = raycastFixturePrimitives(worldRay, fxData.primitives, 'world');
          if (worldFxHit && (!fxHit || worldFxHit.t < fxHit.t)) {
            const pLocal = pointWorldToPart(worldFxHit.world, s.partRot, s.partPivot);
            fxHit = {
              ...worldFxHit,
              x: pLocal[0],
              y: pLocal[1],
              z: pLocal[2],
              world: pLocal,
            };
          }
        }
      }

      const surfHit = (fxHit && (!partHit || fxHit.t < partHit.t - 1e-3))
        ? { ...fxHit, kind: 'mill5' }
        : partHit;

      const projPartFn = typeof s.projectPart === 'function'
        ? s.projectPart
        : (x, y, z) => project3D(s.cam, x, y, z);
      const exactSnap = s.exactFeatures && (!surfHit || surfHit.source !== 'fixture')
        ? snapToExactFeatures({
            mx,
            my,
            projectFn: projPartFn,
            exactFeatures: s.exactFeatures,
            surfaceHit: surfHit,
            snapPx: 10,
            kind: 'mill5',
            preferEdges,
          })
        : null;
      const snapHit = snapTo3DFeatures({
        mx,
        my,
        projectFn: projPartFn,
        fixtureFeatures: fxData ? fxData.features : null,
        partEdgeData: s.exactEdgeData || s.cadEdgeData || null,
        partEdgeCount: s.exactEdgeCount || s.cadEdgeCount || 0,
        stockMin: s.M5?.stock_min || null,
        stockMax: s.M5?.stock_max || null,
        surfaceHit: surfHit,
        snapPx: 9,
        kind: 'mill5',
        preferEdges,
      });

      const finalHit =
        (snapHit && snapHit.source === 'fixture' && (!exactSnap || snapHit.t <= exactSnap.t + 0.5))
          ? snapHit
          : (exactSnap || snapHit || surfHit);
      return finalHit ? { ...finalHit, isIntegrex: Boolean(s.isIntegrex), mx, my } : null;
    }

    return null;
  }

  handleMouseMove(mx, my) {
    if (!this.active) return false;
    if (this.viz.canvas) this.viz.canvas.style.cursor = 'crosshair';
    const hit = this.pickAt(mx, my);
    const hadHover = Boolean(this.hover);
    this.hover = hit;
    if (hit || hadHover) {
      this._syncCard();
      this.viz.render();
    }
    return true;
  }

  handleMouseLeave() {
    if (!this.hover) return;
    this.hover = null;
    this._syncCard();
    this.viz.render();
  }

  handleClick(mx, my, button = 0) {
    if (!this.active) return false;
    if (button === 2) {
      if (this._hasAnySelection()) {
        this.clear();
      }
      return true;
    }
    if (button !== 0) return false;

    const hit = this.pickAt(mx, my);
    if (!hit) return true;

    if (this.mode === 'angle') {
      const isEdgePick = Boolean(
        hit.snapEdge &&
        (
          hit.snapped === 'edge' ||
          hit.snapped === 'fixture_edge' ||
          hit.snapped === 'od' ||
          hit.snapped === 'id' ||
          hit.snapped === 'face' ||
          hit.snapped === 'shoulder' ||
          hit.snapped === 'chamfer' ||
          hit.snapped === 'plane' ||
          hit.snapped === 'bore_center' ||
          hit.snapped === 'boss_center'
        )
      );
      const completed = this.anglePts.length >= 3 || this.angleLines.length >= 2;
      if (completed || (this.anglePts.length === 0 && this.angleLines.length === 0)) {
        // Start a fresh angle measurement
        this.anglePts = [hit];
        this.angleLines = isEdgePick ? [hit.snapEdge] : [];
      } else if (this.angleLines.length === 1 && this.anglePts.length === 1 && isEdgePick && !sameEdgeSeg(this.angleLines[0], hit.snapEdge)) {
        // 2-line (or 2-plane dihedral, e.g., top face vs 45° chamfer bevel) angle completed!
        const l0 = this.angleLines[0];
        const l1 = hit.snapEdge;
        if (l0.planeNormal && l1.planeNormal) {
          // Construct two exact perpendicular-to-ridge tangent segments in the plane of both normals
          // so `computeTwoLineAngle` reports the exact dihedral angle between the two faces (e.g. 45.00°)!
          const n0 = l0.planeNormal;
          const n1 = l1.planeNormal;
          const mid = hit.world || this.anglePts[0]?.world || [0, 0, 0];
          const ridge = [
            n0[1] * n1[2] - n0[2] * n1[1],
            n0[2] * n1[0] - n0[0] * n1[2],
            n0[0] * n1[1] - n0[1] * n1[0],
          ];
          const rLen = Math.hypot(ridge[0], ridge[1], ridge[2]);
          if (rLen > 1e-5) {
            const rx = ridge[0] / rLen, ry = ridge[1] / rLen, rz = ridge[2] / rLen;
            const d0 = [
              n0[1] * rz - n0[2] * ry,
              n0[2] * rx - n0[0] * rz,
              n0[0] * ry - n0[1] * rx,
            ];
            const d1 = [
              n1[1] * rz - n1[2] * ry,
              n1[2] * rx - n1[0] * rz,
              n1[0] * ry - n1[1] * rx,
            ];
            const half = 5.0;
            this.angleLines = [
              { a: [mid[0] - d0[0] * half, mid[1] - d0[1] * half, mid[2] - d0[2] * half], b: [mid[0] + d0[0] * half, mid[1] + d0[1] * half, mid[2] + d0[2] * half], label: l0.label, source: l0.source },
              { a: [mid[0] - d1[0] * half, mid[1] - d1[1] * half, mid[2] - d1[2] * half], b: [mid[0] + d1[0] * half, mid[1] + d1[1] * half, mid[2] + d1[2] * half], label: l1.label, source: l1.source },
            ];
          } else {
            this.angleLines = [l0, l1];
          }
        } else {
          this.angleLines = [l0, l1];
        }
        this.anglePts = [];
      } else if (this.anglePts.length === 1) {
        // Vertex point (2/3)
        this.angleLines = [];
        this.anglePts.push(hit);
      } else if (this.anglePts.length === 2) {
        // Second leg endpoint (3/3)
        this.angleLines = [];
        this.anglePts.push(hit);
      }
      this.hover = hit;
      this._syncCard();
      this.viz.render();
      return true;
    }

    // Distance mode: P1 -> P2 -> fresh P1
    if (!this.p1 || (this.p1 && this.p2)) {
      this.p1 = hit;
      this.p2 = null;
    } else {
      this.p2 = hit;
    }
    this.hover = hit;
    this._syncCard();
    this.viz.render();
    return true;
  }

  setPoints({ from, to } = {}) {
    const kind = this._activeKind();
    if (!this.active) {
      this.active = true;
      this.viz.showMeasure = true;
      const btn = this.viz.hostEl?.querySelector('[data-toggle="measure"]');
      if (btn) btn.classList.toggle('active', true);
      this.viz._updateChrome?.();
    }
    this.mode = 'distance';
    this.anglePts = [];
    this.angleLines = [];
    this.p1 = from != null ? normalizeApiPoint(from, kind) : null;
    this.p2 = to != null ? normalizeApiPoint(to, kind) : null;
    this.hover = null;
    this._syncCard();
    this.viz.render();
    return this.getState();
  }

  setAnglePoints({ p1, vertex, p2 } = {}) {
    const kind = this._activeKind();
    if (!this.active) {
      this.active = true;
      this.viz.showMeasure = true;
      const btn = this.viz.hostEl?.querySelector('[data-toggle="measure"]');
      if (btn) btn.classList.toggle('active', true);
      this.viz._updateChrome?.();
    }
    this.mode = 'angle';
    this.p1 = null;
    this.p2 = null;
    this.angleLines = [];
    const pts = [];
    if (p1 != null) pts.push(normalizeApiPoint(p1, kind));
    if (vertex != null) pts.push(normalizeApiPoint(vertex, kind));
    if (p2 != null) pts.push(normalizeApiPoint(p2, kind));
    this.anglePts = pts;
    this.hover = null;
    this._syncCard();
    this.viz.render();
    return this.getState();
  }

  setAngleLines({ line1, line2 } = {}) {
    if (!this.active) {
      this.active = true;
      this.viz.showMeasure = true;
      const btn = this.viz.hostEl?.querySelector('[data-toggle="measure"]');
      if (btn) btn.classList.toggle('active', true);
      this.viz._updateChrome?.();
    }
    this.mode = 'angle';
    this.p1 = null;
    this.p2 = null;
    this.anglePts = [];
    this.angleLines = [line1, line2].filter(Boolean);
    this.hover = null;
    this._syncCard();
    this.viz.render();
    return this.getState();
  }

  _getActiveAngleResult(kind, { includePreview = false } = {}) {
    if (this.mode !== 'angle') return null;
    if (this.angleLines.length === 2) {
      return { res: computeTwoLineAngle(this.angleLines[0], this.angleLines[1], kind), preview: false };
    }
    if (this.anglePts.length === 3) {
      return { res: computeThreePointAngle(this.anglePts[0], this.anglePts[1], this.anglePts[2], kind), preview: false };
    }
    if (includePreview && this.hover) {
      if (this.angleLines.length === 1 && this.hover.snapEdge && !sameEdgeSeg(this.angleLines[0], this.hover.snapEdge)) {
        return { res: computeTwoLineAngle(this.angleLines[0], this.hover.snapEdge, kind), preview: true };
      }
      if (this.anglePts.length === 2) {
        return { res: computeThreePointAngle(this.anglePts[0], this.anglePts[1], this.hover, kind), preview: true };
      }
    }
    return null;
  }

  getState() {
    const kind = this._activeKind();
    const isLathe = kind === 'lathe2d' || kind === 'lathe3d';
    const serPt = (p) => {
      if (!p) return null;
      if (isLathe) {
        return {
          z: Number(fmtNum(p.z, 4)),
          r: Number(fmtNum(p.r, 4)),
          dia: Number(fmtNum(p.dia, 4)),
          snapped: p.snapped || null,
          source: p.source || 'part',
          targetLabel: p.targetLabel || null,
        };
      }
      return {
        x: Number(fmtNum(p.x, 4)),
        y: Number(fmtNum(p.y, 4)),
        z: Number(fmtNum(p.z, 4)),
        snapped: p.snapped || null,
        source: p.source || 'part',
        targetLabel: p.targetLabel || null,
      };
    };
    const m = computeMeasurementMetrics(this.p1, this.p2, kind);
    const metrics = m
      ? (isLathe
          ? {
              dz: Number(fmtNum(m.dz, 4)),
              ddia: Number(fmtNum(m.ddia, 4)),
              dr: Number(fmtNum(m.dr, 4)),
              dist: Number(fmtNum(m.dist, 4)),
              taperHalfAngleDeg: m.taperHalfAngleDeg != null ? Number(fmtNum(m.taperHalfAngleDeg, 4)) : null,
              taperIncludedAngleDeg: m.taperIncludedAngleDeg != null ? Number(fmtNum(m.taperIncludedAngleDeg, 4)) : null,
            }
          : {
              dist3d: Number(fmtNum(m.dist3d, 4)),
              distXY: Number(fmtNum(m.distXY, 4)),
              dx: Number(fmtNum(m.dx, 4)),
              dy: Number(fmtNum(m.dy, 4)),
              dz: Number(fmtNum(m.dz, 4)),
              angleXYDeg: m.angleXYDeg != null ? Number(fmtNum(m.angleXYDeg, 4)) : null,
              angleFromXDeg: m.angleFromXDeg != null ? Number(fmtNum(m.angleFromXDeg, 4)) : null,
              angleFromYDeg: m.angleFromYDeg != null ? Number(fmtNum(m.angleFromYDeg, 4)) : null,
              elevationDeg: m.elevationDeg != null ? Number(fmtNum(m.elevationDeg, 4)) : null,
              hasElevation: Boolean(m.hasElevation),
            })
      : null;

    const angWrap = this._getActiveAngleResult(kind, { includePreview: false });
    const angle = angWrap?.res?.valid
      ? {
          mode: angWrap.res.mode,
          angleDeg: Number(fmtNum(angWrap.res.angleDeg, 4)),
          supplementDeg: Number(fmtNum(angWrap.res.supplementDeg, 4)),
          angleXYDeg: angWrap.res.angleXYDeg != null ? Number(fmtNum(angWrap.res.angleXYDeg, 4)) : null,
          parallel: Boolean(angWrap.res.parallel),
        }
      : null;

    return {
      active: this.active,
      mode: this.mode,
      kind,
      from: serPt(this.p1),
      to: serPt(this.p2),
      metrics,
      angle,
    };
  }

  _projectPoint(pt, scene) {
    if (!pt || !scene) return null;
    if (scene.kind === 'lathe2d') {
      const rS = pt.rSigned != null ? pt.rSigned : (pt.r || 0);
      return [scene.cam2d.originX + (pt.z || 0) * scene.cam2d.scale, scene.cam2d.originY - rS * scene.cam2d.scale];
    }
    if (scene.kind === 'lathe3d') {
      const w = pt.world || [pt.z || 0, 0, Math.abs(pt.r || 0)];
      return scene.project(w[0], w[1], w[2]);
    }
    if (scene.kind === 'mill5') {
      return scene.projectPart(pt.x || 0, pt.y || 0, pt.z || 0);
    }
    return scene.project(pt.x || 0, pt.y || 0, pt.z || 0);
  }

  _projectVec3(v, scene) {
    if (!v || !scene) return null;
    if (scene.kind === 'lathe2d') {
      return [scene.cam2d.originX + v[0] * scene.cam2d.scale, scene.cam2d.originY - v[1] * scene.cam2d.scale];
    }
    if (scene.kind === 'mill5') {
      return scene.projectPart(v[0], v[1], v[2]);
    }
    return scene.project(v[0], v[1], v[2]);
  }

  _formatHoverText(pt, kind) {
    const lbl = pt.targetLabel ? `${pt.targetLabel} · ` : '';
    if (kind === 'lathe2d' || kind === 'lathe3d') {
      const snapTag = !pt.targetLabel && pt.snapped ? ` · ${pt.snapped.toUpperCase()}` : '';
      return `${lbl}Ø ${fmtNum(pt.dia)} · Z ${fmtNum(pt.z)} mm${snapTag}`;
    }
    return `${lbl}X ${fmtNum(pt.x)} · Y ${fmtNum(pt.y)} · Z ${fmtNum(pt.z)} mm`;
  }

  _drawEdgeHighlight(ctx, edge, scene, strokeColor, lineWidth = 2.6, dashed = false) {
    if (!edge || !edge.a || !edge.b) return;
    const spA = this._projectVec3(edge.a, scene);
    const spB = this._projectVec3(edge.b, scene);
    if (!spA || !spB) return;
    const casing = scene.isDark ? 'rgba(8, 12, 20, 0.85)' : 'rgba(255, 255, 255, 0.90)';
    ctx.save();
    ctx.lineCap = 'round';
    if (dashed) ctx.setLineDash([5, 4]);
    ctx.strokeStyle = casing;
    ctx.lineWidth = lineWidth + 2.4;
    ctx.beginPath();
    ctx.moveTo(spA[0], spA[1]);
    ctx.lineTo(spB[0], spB[1]);
    ctx.stroke();

    ctx.strokeStyle = strokeColor;
    ctx.lineWidth = lineWidth;
    ctx.beginPath();
    ctx.moveTo(spA[0], spA[1]);
    ctx.lineTo(spB[0], spB[1]);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();
  }

  _drawAngleArcOverlay(ctx, ang, scene, isPreview = false) {
    if (!ang || !ang.valid) return;
    const { W, H, isDark } = scene;
    const amber = isDark ? '#fbbf24' : '#d97706';
    const amberSoft = isDark ? 'rgba(251, 191, 36, 0.20)' : 'rgba(217, 119, 6, 0.16)';
    const casing = isDark ? 'rgba(8, 12, 20, 0.88)' : 'rgba(255, 255, 255, 0.92)';

    const V = ang.vertex;
    const sV = this._projectVec3(V, scene);
    if (!sV) return;

    if (ang.parallel) {
      drawClampedPill(ctx, sV[0], sV[1] - 16, '∥ 0.00° (Parallel)', isDark, {
        W, H, align: 'center', borderColor: amber,
      });
      return;
    }

    const u1 = ang.u1;
    const u2 = ang.u2;
    const pxScale = scene.kind === 'lathe2d' ? (scene.cam2d?.scale || 4) : (scene.cam?.scale || 4);
    const maxLeg = Math.min(ang.leg1Len || 20, ang.leg2Len || 20);
    const targetWorldR = 38 / Math.max(pxScale, 0.2);
    const arcR = clamp(targetWorldR, Math.min(3, maxLeg * 0.35), Math.max(4, maxLeg * 0.62));
    const thetaRad = (ang.angleDeg * Math.PI) / 180;

    // Build orthonormal basis (e1 = u1, e2 perpendicular to u1 in the plane of u1 & u2)
    const dot = clamp(u1[0] * u2[0] + u1[1] * u2[1] + u1[2] * u2[2], -1, 1);
    const px = u2[0] - dot * u1[0];
    const py = u2[1] - dot * u1[1];
    const pz = u2[2] - dot * u1[2];
    const pLen = Math.hypot(px, py, pz);
    if (pLen < 1e-6) return;
    const e2 = [px / pLen, py / pLen, pz / pLen];

    // If 2-line mode and vertex is outside the segments, draw subtle dashed extension guides to vertex
    if (ang.mode === '2line' && !ang.sharedVertex) {
      const pExt1 = [V[0] + u1[0] * arcR * 1.25, V[1] + u1[1] * arcR * 1.25, V[2] + u1[2] * arcR * 1.25];
      const pExt2 = [V[0] + u2[0] * arcR * 1.25, V[1] + u2[1] * arcR * 1.25, V[2] + u2[2] * arcR * 1.25];
      const sExt1 = this._projectVec3(pExt1, scene);
      const sExt2 = this._projectVec3(pExt2, scene);
      if (sExt1 && sExt2) {
        ctx.save();
        ctx.strokeStyle = isDark ? 'rgba(251, 191, 36, 0.55)' : 'rgba(217, 119, 6, 0.55)';
        ctx.lineWidth = 1.4;
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.moveTo(sV[0], sV[1]); ctx.lineTo(sExt1[0], sExt1[1]);
        ctx.moveTo(sV[0], sV[1]); ctx.lineTo(sExt2[0], sExt2[1]);
        ctx.stroke();
        ctx.restore();
      }
    }

    const isRightAngle = Math.abs(ang.angleDeg - 90) < 0.08;
    ctx.save();
    if (isPreview) ctx.globalAlpha = 0.78;

    if (isRightAngle) {
      // Crisp CAD right-angle square ∟
      const sqR = arcR * 0.55;
      const p1 = [V[0] + u1[0] * sqR, V[1] + u1[1] * sqR, V[2] + u1[2] * sqR];
      const pc = [V[0] + (u1[0] + e2[0]) * sqR, V[1] + (u1[1] + e2[1]) * sqR, V[2] + (u1[2] + e2[2]) * sqR];
      const p2 = [V[0] + e2[0] * sqR, V[1] + e2[1] * sqR, V[2] + e2[2] * sqR];
      const sp1 = this._projectVec3(p1, scene);
      const spc = this._projectVec3(pc, scene);
      const sp2 = this._projectVec3(p2, scene);
      if (sp1 && spc && sp2) {
        ctx.beginPath();
        ctx.moveTo(sV[0], sV[1]);
        ctx.lineTo(sp1[0], sp1[1]);
        ctx.lineTo(spc[0], spc[1]);
        ctx.lineTo(sp2[0], sp2[1]);
        ctx.closePath();
        ctx.fillStyle = amberSoft;
        ctx.fill();

        ctx.beginPath();
        ctx.moveTo(sp1[0], sp1[1]);
        ctx.lineTo(spc[0], spc[1]);
        ctx.lineTo(sp2[0], sp2[1]);
        ctx.strokeStyle = casing;
        ctx.lineWidth = 4;
        ctx.stroke();
        ctx.strokeStyle = amber;
        ctx.lineWidth = 2;
        ctx.stroke();
      }
    } else {
      const steps = 24;
      const arcPts = [];
      for (let i = 0; i <= steps; i++) {
        const a = (i / steps) * thetaRad;
        const ca = Math.cos(a), sa = Math.sin(a);
        const pw = [
          V[0] + (u1[0] * ca + e2[0] * sa) * arcR,
          V[1] + (u1[1] * ca + e2[1] * sa) * arcR,
          V[2] + (u1[2] * ca + e2[2] * sa) * arcR,
        ];
        const sp = this._projectVec3(pw, scene);
        if (sp) arcPts.push(sp);
      }
      if (arcPts.length >= 2) {
        ctx.beginPath();
        ctx.moveTo(sV[0], sV[1]);
        for (const sp of arcPts) ctx.lineTo(sp[0], sp[1]);
        ctx.closePath();
        ctx.fillStyle = amberSoft;
        ctx.fill();

        ctx.beginPath();
        ctx.moveTo(arcPts[0][0], arcPts[0][1]);
        for (let i = 1; i < arcPts.length; i++) ctx.lineTo(arcPts[i][0], arcPts[i][1]);
        ctx.strokeStyle = casing;
        ctx.lineWidth = 4.0;
        ctx.stroke();
        ctx.strokeStyle = amber;
        ctx.lineWidth = 2.0;
        ctx.stroke();
      }
    }
    ctx.restore();

    // Angle degree pill positioned cleanly along bisector outside arc
    const halfA = thetaRad * 0.5;
    const ch = Math.cos(halfA), sh = Math.sin(halfA);
    const lblR = arcR * 1.28;
    const pLbl = [
      V[0] + (u1[0] * ch + e2[0] * sh) * lblR,
      V[1] + (u1[1] * ch + e2[1] * sh) * lblR,
      V[2] + (u1[2] * ch + e2[2] * sh) * lblR,
    ];
    const sLbl = this._projectVec3(pLbl, scene) || [sV[0], sV[1] - 20];
    const lblText = `∠ ${fmtNum(ang.angleDeg)}°`;
    drawClampedPill(ctx, sLbl[0], sLbl[1], lblText, isDark, {
      W,
      H,
      align: 'center',
      borderColor: amber,
      textColor: isDark ? '#fef3c7' : '#78350f',
    });
  }

  drawOverlay(ctx, scene) {
    this._scene = scene;
    if (!this.active || !scene) return;

    const { W, H, isDark, kind } = scene;
    const isLathe = kind === 'lathe2d' || kind === 'lathe3d';
    const cyan = isDark ? '#22d3ee' : '#0891b2';
    const cyanGlow = isDark ? 'rgba(34, 211, 238, 0.28)' : 'rgba(8, 145, 178, 0.22)';
    const amber = isDark ? '#fb923c' : '#ea580c';
    const amberGlow = isDark ? 'rgba(251, 146, 60, 0.30)' : 'rgba(234, 88, 12, 0.24)';
    const gold = isDark ? '#fbbf24' : '#d97706';
    const casing = isDark ? 'rgba(8, 12, 20, 0.88)' : 'rgba(255, 255, 255, 0.92)';

    const sHover = this.hover && !this.viz._dragging ? this._projectPoint(this.hover, scene) : null;

    const drawPin = (sp, tag, isFixture = false) => {
      if (!sp) return;
      const col = isFixture ? amber : cyan;
      const glow = isFixture ? amberGlow : cyanGlow;
      const txtCol = isFixture ? (isDark ? '#fdba74' : '#c2410c') : (isDark ? '#67e8f9' : '#0e7490');
      ctx.save();
      ctx.beginPath();
      ctx.arc(sp[0], sp[1], 10, 0, Math.PI * 2);
      ctx.fillStyle = glow;
      ctx.fill();

      ctx.beginPath();
      ctx.arc(sp[0], sp[1], 5.5, 0, Math.PI * 2);
      ctx.fillStyle = casing;
      ctx.fill();

      ctx.beginPath();
      ctx.arc(sp[0], sp[1], 3.8, 0, Math.PI * 2);
      ctx.fillStyle = col;
      ctx.fill();

      ctx.font = '700 10px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      const lx = sp[0] + 9;
      const ly = sp[1] - 9;
      ctx.lineWidth = 3;
      ctx.strokeStyle = casing;
      ctx.strokeText(tag, lx, ly);
      ctx.fillStyle = txtCol;
      ctx.fillText(tag, lx, ly);
      ctx.restore();
    };

    if (this.mode === 'angle') {
      // Highlight hovered straight edge softly so 2-line edge picking is effortless
      if (this.hover?.snapEdge && !this.viz._dragging) {
        this._drawEdgeHighlight(ctx, this.hover.snapEdge, scene, isDark ? 'rgba(251, 191, 36, 0.72)' : 'rgba(217, 119, 6, 0.78)', 2.4, true);
      }

      // Draw picked edge lines (2-line mode)
      if (this.angleLines.length >= 1) {
        this._drawEdgeHighlight(ctx, this.angleLines[0], scene, cyan, 2.8, false);
      }
      if (this.angleLines.length >= 2) {
        this._drawEdgeHighlight(ctx, this.angleLines[1], scene, gold, 2.8, false);
      }

      // Draw 3-point legs & pins
      const spA = this.anglePts[0] ? this._projectPoint(this.anglePts[0], scene) : null;
      const spV = this.anglePts[1] ? this._projectPoint(this.anglePts[1], scene) : null;
      const spB = this.anglePts[2] ? this._projectPoint(this.anglePts[2], scene) : null;

      const drawLeg = (pStart, pEnd, col, dashed = false) => {
        if (!pStart || !pEnd) return;
        ctx.save();
        ctx.lineCap = 'round';
        if (dashed) ctx.setLineDash([5, 4]);
        ctx.strokeStyle = casing;
        ctx.lineWidth = 4.2;
        ctx.beginPath();
        ctx.moveTo(pStart[0], pStart[1]);
        ctx.lineTo(pEnd[0], pEnd[1]);
        ctx.stroke();

        ctx.strokeStyle = col;
        ctx.lineWidth = 2.1;
        ctx.beginPath();
        ctx.moveTo(pStart[0], pStart[1]);
        ctx.lineTo(pEnd[0], pEnd[1]);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.restore();
      };

      if (spA && spV) drawLeg(spA, spV, cyan, false);
      else if (spA && !spV && sHover && this.angleLines.length === 0) drawLeg(spA, sHover, cyan, true);
      if (spV && spB) drawLeg(spV, spB, gold, false);
      else if (spV && !spB && sHover) drawLeg(spV, sHover, gold, true);

      // Draw active or preview angle arc + degree label
      const angWrap = this._getActiveAngleResult(kind, { includePreview: !this.viz._dragging });
      if (angWrap?.res?.valid) {
        this._drawAngleArcOverlay(ctx, angWrap.res, scene, angWrap.preview);
      }

      if (this.angleLines.length < 2) {
        drawPin(spA, 'P1', this.anglePts[0]?.source === 'fixture');
        drawPin(spV, 'V', this.anglePts[1]?.source === 'fixture');
        drawPin(spB, 'P2', this.anglePts[2]?.source === 'fixture');
      }
    } else {
      // DISTANCE MODE
      const s1 = this.p1 ? this._projectPoint(this.p1, scene) : null;
      const s2 = this.p2 ? this._projectPoint(this.p2, scene) : null;

      // 1. Live rubber-band preview line from P1 -> hover when waiting for P2
      if (s1 && !s2 && sHover) {
        ctx.save();
        ctx.strokeStyle = isDark ? 'rgba(34, 211, 238, 0.45)' : 'rgba(8, 145, 178, 0.48)';
        ctx.lineWidth = 1.4;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        ctx.moveTo(s1[0], s1[1]);
        ctx.lineTo(sHover[0], sHover[1]);
        ctx.stroke();
        ctx.restore();
      }

      // 2. Active 2-point measurement callout line + midpoint distance & angle pill
      if (s1 && s2) {
        const m = computeMeasurementMetrics(this.p1, this.p2, kind);
        ctx.save();

        if (kind === 'lathe2d' && m && m.absDz > 0.05 && Math.abs(s2[1] - s1[1]) > 4) {
          const cornerX = s2[0];
          const cornerY = s1[1];
          ctx.strokeStyle = isDark ? 'rgba(34, 211, 238, 0.32)' : 'rgba(8, 145, 178, 0.35)';
          ctx.lineWidth = 1.1;
          ctx.setLineDash([3, 3]);
          ctx.beginPath();
          ctx.moveTo(s1[0], s1[1]);
          ctx.lineTo(cornerX, cornerY);
          ctx.lineTo(s2[0], s2[1]);
          ctx.stroke();
        }

        ctx.lineCap = 'round';
        ctx.setLineDash([6, 4]);
        ctx.strokeStyle = casing;
        ctx.lineWidth = 4.2;
        ctx.beginPath();
        ctx.moveTo(s1[0], s1[1]);
        ctx.lineTo(s2[0], s2[1]);
        ctx.stroke();

        ctx.strokeStyle = cyan;
        ctx.lineWidth = 2.1;
        ctx.beginPath();
        ctx.moveTo(s1[0], s1[1]);
        ctx.lineTo(s2[0], s2[1]);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.restore();

        if (m) {
          const midX = (s1[0] + s2[0]) * 0.5;
          const midY = (s1[1] + s2[1]) * 0.5;
          let label;
          if (isLathe) {
            const taperTag = m.taperHalfAngleDeg != null && m.taperHalfAngleDeg > 0.05 && m.taperHalfAngleDeg < 89.95
              ? ` · ∠${fmtNum(m.taperHalfAngleDeg)}°`
              : '';
            label = `ΔZ ${fmtNum(m.absDz)} · ΔØ ${fmtNum(m.absDdia)} · Dist ${fmtNum(m.dist)} mm${taperTag}`;
          } else {
            const angTag = m.angleXYDeg != null
              ? ` · ∠${fmtNum(m.angleXYDeg)}°`
              : (m.elevationDeg != null && Math.abs(m.elevationDeg) > 0.05 ? ` · ∠Z ${fmtSigned(m.elevationDeg)}°` : '');
            label = `Dist ${fmtNum(m.dist3d)} mm${angTag}`;
          }
          drawClampedPill(ctx, midX, midY - 16, label, isDark, { W, H, align: 'center' });
        }
      }

      drawPin(s1, 'P1', this.p1?.source === 'fixture');
      drawPin(s2, 'P2', this.p2?.source === 'fixture');
    }

    // 4. Hover crosshair + snap indicator + floating live readout pill
    if (sHover && this.hover) {
      const hx = sHover[0];
      const hy = sHover[1];
      const isFxHover = this.hover.source === 'fixture';
      const hoverCol = isFxHover ? amber : cyan;

      ctx.save();
      ctx.strokeStyle = casing;
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(hx - 10, hy); ctx.lineTo(hx - 3, hy);
      ctx.moveTo(hx + 3, hy); ctx.lineTo(hx + 10, hy);
      ctx.moveTo(hx, hy - 10); ctx.lineTo(hx, hy - 3);
      ctx.moveTo(hx, hy + 3); ctx.lineTo(hx, hy + 10);
      ctx.stroke();

      ctx.strokeStyle = hoverCol;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(hx - 10, hy); ctx.lineTo(hx - 3, hy);
      ctx.moveTo(hx + 3, hy); ctx.lineTo(hx + 10, hy);
      ctx.moveTo(hx, hy - 10); ctx.lineTo(hx, hy - 3);
      ctx.moveTo(hx, hy + 3); ctx.lineTo(hx, hy + 10);
      ctx.stroke();

      if (this.hover.snapped) {
        ctx.beginPath();
        ctx.moveTo(hx, hy - 6.5);
        ctx.lineTo(hx + 6.5, hy);
        ctx.lineTo(hx, hy + 6.5);
        ctx.lineTo(hx - 6.5, hy);
        ctx.closePath();
        ctx.strokeStyle = isFxHover ? '#fb923c' : '#facc15';
        ctx.lineWidth = 1.7;
        ctx.stroke();
      } else {
        ctx.beginPath();
        ctx.arc(hx, hy, 2.2, 0, Math.PI * 2);
        ctx.fillStyle = hoverCol;
        ctx.fill();
      }
      ctx.restore();

      const pillText = this._formatHoverText(this.hover, kind);
      const preferRight = hx < W - 280;
      const preferAbove = hy > 44;
      drawClampedPill(
        ctx,
        preferRight ? hx + 14 : hx - 14,
        preferAbove ? hy - 22 : hy + 24,
        pillText,
        isDark,
        {
          W,
          H,
          align: preferRight ? 'left' : 'right',
          borderColor: isFxHover
            ? (isDark ? 'rgba(251, 146, 60, 0.90)' : 'rgba(234, 88, 12, 0.90)')
            : undefined,
        }
      );
    }
  }

  _syncCard() {
    const el = this.cardEl;
    if (!el) return;
    if (!this.active) {
      el.style.display = 'none';
      return;
    }

    el.style.display = 'block';
    const kind = this._activeKind();
    const isLathe = kind === 'lathe2d' || kind === 'lathe3d';
    const hasPins = this._hasAnySelection();

    const fmtPtRow = (label, p) => {
      if (!p) return '';
      const isFx = p.source === 'fixture';
      const tagCls = isFx ? 'viz-mc-tag is-fixture' : 'viz-mc-tag';
      const srcBadge = p.targetLabel
        ? `<span class="viz-mc-src${isFx ? ' is-fixture' : ''}">${escHtml(p.targetLabel)}</span>`
        : '';
      const coords = isLathe
        ? `&Oslash; ${fmtNum(p.dia)} &middot; Z ${fmtNum(p.z)} mm`
        : `X ${fmtNum(p.x)} &middot; Y ${fmtNum(p.y)} &middot; Z ${fmtNum(p.z)}`;
      return `<div class="viz-mc-pt"><span class="viz-mc-pt-l"><span class="${tagCls}">${label}</span>${srcBadge}</span><span class="viz-mc-val">${coords}</span></div>`;
    };

    const modePillHtml = `
      <div class="viz-mc-modes" role="tablist" aria-label="Measure mode">
        <button type="button" class="viz-mc-mode${this.mode === 'distance' ? ' active' : ''}" data-measure-mode="distance" role="tab" aria-selected="${this.mode === 'distance'}">Distance</button>
        <button type="button" class="viz-mc-mode${this.mode === 'angle' ? ' active' : ''}" data-measure-mode="angle" role="tab" aria-selected="${this.mode === 'angle'}">Angle</button>
      </div>
    `;

    let bodyHtml = '';
    if (this.mode === 'angle') {
      const angWrap = this._getActiveAngleResult(kind, { includePreview: true });
      const ang = angWrap?.res;
      if (ang && ang.valid && !angWrap.preview) {
        const xyNote = ang.angleXYDeg != null && Math.abs(ang.angleXYDeg - ang.angleDeg) > 0.05
          ? `<span><b>&ang;XY</b> ${fmtNum(ang.angleXYDeg)}&deg;</span>`
          : '';
        const metaRows = ang.mode === '2line'
          ? `
            <div class="viz-mc-pts">
              <div class="viz-mc-pt"><span class="viz-mc-tag">L1</span><span class="viz-mc-val">${escHtml(ang.line1Label || 'Edge 1')} (${fmtNum(ang.leg1Len)} mm)</span></div>
              <div class="viz-mc-pt"><span class="viz-mc-tag is-angle">L2</span><span class="viz-mc-val">${escHtml(ang.line2Label || 'Edge 2')} (${fmtNum(ang.leg2Len)} mm)</span></div>
            </div>
          `
          : `
            <div class="viz-mc-pts">
              ${fmtPtRow('P1', this.anglePts[0])}
              ${fmtPtRow('V', this.anglePts[1])}
              ${fmtPtRow('P2', this.anglePts[2])}
            </div>
          `;
        bodyHtml = `
          ${metaRows}
          <div class="viz-mc-primary">
            <div class="viz-mc-stat">
              <span class="viz-mc-lbl">${ang.parallel ? 'Lines (Parallel)' : 'Angle'}</span>
              <strong class="viz-mc-num is-angle">${fmtNum(ang.angleDeg)}&deg;</strong>
            </div>
            <div class="viz-mc-stat">
              <span class="viz-mc-lbl">Supplement</span>
              <strong class="viz-mc-num">${fmtNum(ang.supplementDeg)}&deg;</strong>
            </div>
          </div>
          ${xyNote ? `<div class="viz-mc-deltas">${xyNote}<span><b>Reflex</b> ${fmtNum(ang.reflexDeg)}&deg;</span></div>` : ''}
        `;
      } else if (this.angleLines.length === 1 || this.anglePts.length === 1 || this.anglePts.length === 2) {
        const liveAng = ang && ang.valid
          ? `<div class="viz-mc-live is-angle">&ang; ${fmtNum(ang.angleDeg)}&deg; &middot; Suppl. ${fmtNum(ang.supplementDeg)}&deg;</div>`
          : '';
        let ptsHtml = '';
        let hint = '';
        if (this.angleLines.length === 1) {
          ptsHtml = `<div class="viz-mc-pts"><div class="viz-mc-pt"><span class="viz-mc-tag">L1</span><span class="viz-mc-val">${escHtml(this.angleLines[0].label || 'Edge 1')}</span></div></div>`;
          hint = 'Click 2nd edge for line angle, or click Vertex then P2';
        } else if (this.anglePts.length === 1) {
          ptsHtml = `<div class="viz-mc-pts">${fmtPtRow('P1', this.anglePts[0])}</div>`;
          hint = 'Click Vertex point (2/3) &middot; Right-click or Esc to clear';
        } else {
          ptsHtml = `<div class="viz-mc-pts">${fmtPtRow('P1', this.anglePts[0])}${fmtPtRow('V', this.anglePts[1])}</div>`;
          hint = 'Click 2nd leg point (3/3) &middot; Right-click or Esc to clear';
        }
        bodyHtml = `${ptsHtml}${liveAng}<div class="viz-mc-hint">${hint}</div>`;
      } else {
        const liveLine = this.hover
          ? `<div class="viz-mc-live">${escHtml(this._formatHoverText(this.hover, kind))}</div>`
          : '';
        bodyHtml = `
          ${liveLine}
          <div class="viz-mc-hint">Click 2 edges (lines) or 3 points (P1 &rarr; Vertex &rarr; P2) &middot; Esc to exit</div>
        `;
      }
    } else if (this.p1 && this.p2) {
      const m = computeMeasurementMetrics(this.p1, this.p2, kind);
      if (isLathe) {
        const angleRow = m.taperHalfAngleDeg != null
          ? `<div class="viz-mc-angles"><span><b>&ang; Taper</b> ${fmtNum(m.taperHalfAngleDeg)}&deg;</span><span><b>Incl.</b> ${fmtNum(m.taperIncludedAngleDeg)}&deg;</span></div>`
          : '';
        bodyHtml = `
          <div class="viz-mc-pts">
            ${fmtPtRow('P1', this.p1)}
            ${fmtPtRow('P2', this.p2)}
          </div>
          <div class="viz-mc-primary">
            <div class="viz-mc-stat">
              <span class="viz-mc-lbl">&Delta;Z (Length)</span>
              <strong class="viz-mc-num">${fmtNum(m.absDz)} mm</strong>
            </div>
            <div class="viz-mc-stat">
              <span class="viz-mc-lbl">&Delta;&Oslash; (Dia &Delta;)</span>
              <strong class="viz-mc-num">${fmtSigned(m.ddia)} mm</strong>
            </div>
          </div>
          <div class="viz-mc-deltas">
            <span><b>&Delta;R</b> ${fmtSigned(m.dr)}</span>
            <span><b>Dist</b> ${fmtNum(m.dist)} mm</span>
          </div>
          ${angleRow}
        `;
      } else {
        const angleParts = [];
        if (m.angleXYDeg != null) {
          angleParts.push(`<span><b>&ang;XY</b> ${fmtNum(m.angleXYDeg)}&deg;</span>`);
          if (m.angleFromYDeg != null && m.angleFromXDeg > 0.05 && m.angleFromXDeg < 89.95) {
            angleParts.push(`<span><b>&ang;Y</b> ${fmtNum(m.angleFromYDeg)}&deg;</span>`);
          }
        }
        if (m.hasElevation && m.elevationDeg != null) {
          angleParts.push(`<span><b>&ang;Z</b> ${fmtSigned(m.elevationDeg)}&deg;</span>`);
        } else if (m.angleXYDeg == null && m.elevationDeg != null && Math.abs(m.dz) > 0.01) {
          angleParts.push(`<span><b>&ang;Z</b> ${fmtSigned(m.elevationDeg)}&deg;</span>`);
        }
        const angleRow = angleParts.length > 0
          ? `<div class="viz-mc-angles">${angleParts.join('')}</div>`
          : '';

        bodyHtml = `
          <div class="viz-mc-pts">
            ${fmtPtRow('P1', this.p1)}
            ${fmtPtRow('P2', this.p2)}
          </div>
          <div class="viz-mc-primary">
            <div class="viz-mc-stat">
              <span class="viz-mc-lbl">Dist (3D)</span>
              <strong class="viz-mc-num">${fmtNum(m.dist3d)} mm</strong>
            </div>
            <div class="viz-mc-stat">
              <span class="viz-mc-lbl">XY Dist</span>
              <strong class="viz-mc-num">${fmtNum(m.distXY)} mm</strong>
            </div>
          </div>
          <div class="viz-mc-deltas">
            <span><b>&Delta;X</b> ${fmtSigned(m.dx)}</span>
            <span><b>&Delta;Y</b> ${fmtSigned(m.dy)}</span>
            <span><b>&Delta;Z</b> ${fmtSigned(m.dz)} mm</span>
          </div>
          ${angleRow}
        `;
      }
    } else if (this.p1) {
      const preview = this.hover ? computeMeasurementMetrics(this.p1, this.hover, kind) : null;
      const previewLine = preview
        ? (isLathe
            ? `<div class="viz-mc-live">&Delta;Z ${fmtNum(preview.absDz)} &middot; &Delta;&Oslash; ${fmtSigned(preview.ddia)} &middot; Dist ${fmtNum(preview.dist)} mm${preview.taperHalfAngleDeg != null ? ` &middot; &ang;${fmtNum(preview.taperHalfAngleDeg)}&deg;` : ''}</div>`
            : `<div class="viz-mc-live">Dist ${fmtNum(preview.dist3d)} &middot; XY ${fmtNum(preview.distXY)} &middot; &Delta;Z ${fmtSigned(preview.dz)} mm${preview.angleXYDeg != null ? ` &middot; &ang;${fmtNum(preview.angleXYDeg)}&deg;` : ''}</div>`)
        : '';
      bodyHtml = `
        <div class="viz-mc-pts">${fmtPtRow('P1', this.p1)}</div>
        ${previewLine}
        <div class="viz-mc-hint">Click 2nd point (part or fixture) &middot; Right-click or Esc to clear</div>
      `;
    } else {
      const liveLine = this.hover
        ? `<div class="viz-mc-live">${escHtml(this._formatHoverText(this.hover, kind))}</div>`
        : '';
      bodyHtml = `
        ${liveLine}
        <div class="viz-mc-hint">Hover part or fixture for live coords &middot; Click 2 points &middot; Esc to exit</div>
      `;
    }

    el.innerHTML = `
      <div class="viz-mc-hdr">
        <span class="viz-mc-title">&#x2316; MEASURE</span>
        ${modePillHtml}
        <span class="viz-mc-actions">
          ${hasPins ? '<button type="button" class="viz-mc-btn" data-measure-act="clear" title="Clear measurement (Esc or Right-click)">Clear</button>' : ''}
          <button type="button" class="viz-mc-close" data-measure-act="close" title="Exit Measure mode">&times;</button>
        </span>
      </div>
      <div class="viz-mc-body">${bodyHtml}</div>
    `;
  }
}
