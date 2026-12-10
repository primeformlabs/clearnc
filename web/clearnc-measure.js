/**
 * ClearNC Studio — Interactive 3D & 2D Measure Tool (Zero-Dependency ES Module)
 *
 * Supports:
 * - 3-Axis Mill 3D (CAD B-Rep, Voxel Height-Map, G-Code Replay, Op 2+ Volumetric Mesh)
 * - Lathe 2D Axisymmetric Section (exact inverse mapping + OD/ID/shoulder profile snapping)
 * - Lathe 3D Revolved 270° Cutaway (analytic cutaway-plane + revolved solid raycasting)
 * - 5-Axis & INTEGREX Mill-Turn 3D (CAD triangle mesh + 3D voxel DDA + Machine/Part rotation)
 */

const EPS = 1e-7;
const TRI_CHUNK_SIZE = 64;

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

/**
 * Direct inverse mapping of screen (mx, my) -> Lathe 2D Section (Z, R, Ø)
 * with smooth snapping to active shaft OD/ID/shoulder profile when within `snapPx` (~12px).
 */
export function pickLathe2D(mx, my, cam2d, L, od, id, snapPx = 12) {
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

  const zBins = L?.z_bins;
  if (zBins && zBins.length > 1 && od && od.length >= zBins.length) {
    const n = zBins.length;
    const binSize = L.bin_size_mm || Math.abs(zBins[1] - zBins[0]) || 0.2;
    const zMargin = (snapPx + 4) / scale + binSize * 2;
    const zQueryLo = rawZ - zMargin;
    const zQueryHi = rawZ + zMargin;

    const testCorner = (z, rSigned, tag) => {
      const d = Math.hypot(mx - toX(z), my - toY(rSigned));
      if (d < bestCornerDist) {
        bestCornerDist = d;
        bestCorner = { z, rSigned, tag };
      }
    };

    const testSeg = (zA, rA, zB, rB, tag) => {
      const ax = toX(zA), ay = toY(rA);
      const bx = toX(zB), by = toY(rB);
      const res = closestPointOnSeg2D(mx, my, ax, ay, bx, by);
      if (res.dist < bestEdgeDist) {
        bestEdgeDist = res.dist;
        bestEdge = {
          z: zA + (zB - zA) * res.t,
          rSigned: rA + (rB - rA) * res.t,
          tag,
        };
      }
    };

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
          // End face corners of a solid run
          if (!prevSolid || !nextSolid) {
            testCorner(zi, sign * odI, 'shoulder');
            if (idI > 0.04) testCorner(zi, sign * idI, 'shoulder');
            else testCorner(zi, 0, 'face');
            testSeg(zi, sign * idI, zi, sign * odI, 'face');
          }

          if (i + 1 < n && nextSolid) {
            const zNext = zBins[i + 1];
            const odNext = od[i + 1] || 0;
            const idNext = id ? (id[i + 1] || 0) : 0;

            // OD edge & shoulder step detection
            if (Math.abs(odNext - odI) > 0.08) {
              testCorner(zi, sign * odI, 'shoulder');
              testCorner(zNext, sign * odNext, 'shoulder');
            }
            testSeg(zi, sign * odI, zNext, sign * odNext, 'od');

            // ID bore edge & internal step detection
            if (idI > 0.04 || idNext > 0.04) {
              if (Math.abs(idNext - idI) > 0.08) {
                testCorner(zi, sign * idI, 'shoulder');
                testCorner(zNext, sign * idNext, 'shoulder');
              }
              testSeg(zi, sign * idI, zNext, sign * idNext, 'id');
            }
          }
        }
      }
    }
  }

  const picked = bestCorner || bestEdge;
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
  };
}

/**
 * Compute all machinist distance & delta metrics between two picked points.
 */
export function computeMeasurementMetrics(p1, p2, kind = null) {
  if (!p1 || !p2) return null;
  const effKind = kind || p1.kind || p2.kind || 'mill3';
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

/**
 * Interactive Measure Controller owned by ClearNCVisualizer.
 */
export class MeasureController {
  constructor(visualizer) {
    this.viz = visualizer;
    this.active = false;
    this.hover = null;
    this.p1 = null;
    this.p2 = null;
    this._scene = null;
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
    this._syncCard();
    if (render) this.viz.render();
  }

  handleContextChange({ preserveLatheSwitch = false } = {}) {
    if (preserveLatheSwitch && (this.p1?.kind === 'lathe2d' || this.p1?.kind === 'lathe3d')) {
      this.hover = null;
      this._syncCard();
      return;
    }
    this.hover = null;
    this.p1 = null;
    this.p2 = null;
    this._syncCard();
  }

  handleEscape() {
    if (!this.active) return false;
    if (this.p1 || this.p2) {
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

  pickAt(mx, my) {
    const s = this._scene;
    if (!s) return null;

    if (s.kind === 'lathe2d') {
      const hit = pickLathe2D(mx, my, s.cam2d, s.L, s.od, s.id, 12);
      return hit ? { ...hit, mx, my } : null;
    }

    if (s.kind === 'lathe3d') {
      const ray = screenToRay3D(s.cam, mx, my);
      const hit = raycastLathe3DCutaway(ray, s.L, s.od, s.id);
      return hit ? { ...hit, mx, my } : null;
    }

    if (s.kind === 'mill3') {
      const ray = screenToRay3D(s.cam, mx, my);
      if (s.volTriData && s.volTriVertCount > 0) {
        const triHit = raycastTriangleMesh(ray, s.volTriData, s.volTriVertCount, 9, s.volMeshKeyObj);
        if (triHit) return { ...triHit, kind: 'mill3', mx, my };
      }
      const heights = typeof s.getHeights === 'function' ? s.getHeights() : s.heights;
      const bottom = typeof s.getBottom === 'function' ? s.getBottom() : s.bottom;
      const hit = raycastMillHeightfield(ray, s.M, heights, bottom);
      return hit ? { ...hit, mx, my } : null;
    }

    if (s.kind === 'mill5') {
      const worldRay = screenToRay3D(s.cam, mx, my);
      const partRay = (s.isMachineView || s.isIntegrex)
        ? rayToPartSpace(worldRay, s.partRot, s.partPivot)
        : worldRay;

      let hit = null;
      if (s.cadTriData && s.cadTriVertCount > 0) {
        hit = raycastTriangleMesh(partRay, s.cadTriData, s.cadTriVertCount, 9, s.cadMeshObj);
      } else if (s.curVoxels) {
        hit = raycastVoxelGrid(partRay, s.M5, s.curVoxels);
      }
      if (!hit) {
        hit = raycastStockFallback(partRay, s.M5);
      }
      return hit ? { ...hit, isIntegrex: Boolean(s.isIntegrex), mx, my } : null;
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
      if (this.p1 || this.p2) {
        this.clear();
      }
      return true;
    }
    if (button !== 0) return false;

    const hit = this.pickAt(mx, my);
    if (!hit) return true;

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
    this.p1 = from != null ? normalizeApiPoint(from, kind) : null;
    this.p2 = to != null ? normalizeApiPoint(to, kind) : null;
    this.hover = null;
    this._syncCard();
    this.viz.render();
    return this.getState();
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
        };
      }
      return {
        x: Number(fmtNum(p.x, 4)),
        y: Number(fmtNum(p.y, 4)),
        z: Number(fmtNum(p.z, 4)),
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
            }
          : {
              dist3d: Number(fmtNum(m.dist3d, 4)),
              distXY: Number(fmtNum(m.distXY, 4)),
              dx: Number(fmtNum(m.dx, 4)),
              dy: Number(fmtNum(m.dy, 4)),
              dz: Number(fmtNum(m.dz, 4)),
            })
      : null;

    return {
      active: this.active,
      kind,
      from: serPt(this.p1),
      to: serPt(this.p2),
      metrics,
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

  _formatHoverText(pt, kind) {
    if (kind === 'lathe2d' || kind === 'lathe3d') {
      const snapTag = pt.snapped ? ` · ${pt.snapped.toUpperCase()}` : '';
      return `Ø ${fmtNum(pt.dia)} · Z ${fmtNum(pt.z)} mm${snapTag}`;
    }
    return `X: ${fmtNum(pt.x)} · Y: ${fmtNum(pt.y)} · Z: ${fmtNum(pt.z)} mm`;
  }

  drawOverlay(ctx, scene) {
    this._scene = scene;
    if (!this.active || !scene) return;

    const { W, H, isDark, kind } = scene;
    const isLathe = kind === 'lathe2d' || kind === 'lathe3d';
    const cyan = isDark ? '#22d3ee' : '#0891b2';
    const cyanGlow = isDark ? 'rgba(34, 211, 238, 0.28)' : 'rgba(8, 145, 178, 0.22)';
    const casing = isDark ? 'rgba(8, 12, 20, 0.88)' : 'rgba(255, 255, 255, 0.92)';

    const s1 = this.p1 ? this._projectPoint(this.p1, scene) : null;
    const s2 = this.p2 ? this._projectPoint(this.p2, scene) : null;
    const sHover = this.hover && !this.viz._dragging ? this._projectPoint(this.hover, scene) : null;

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

    // 2. Active 2-point measurement callout line + midpoint distance pill
    if (s1 && s2) {
      const m = computeMeasurementMetrics(this.p1, this.p2, kind);
      ctx.save();

      // Subtle ΔZ / ΔØ orthogonal dimension guides in Lathe 2D Section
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

      // Dark/light casing under dashed line for maximum contrast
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
        const label = isLathe
          ? `ΔZ ${fmtNum(m.absDz)} · ΔØ ${fmtNum(m.absDdia)} · Dist ${fmtNum(m.dist)} mm`
          : `Dist ${fmtNum(m.dist3d)} mm`;
        drawClampedPill(ctx, midX, midY - 16, label, isDark, { W, H, align: 'center' });
      }
    }

    // 3. Draw P1 and P2 endpoint pins
    const drawPin = (sp, tag) => {
      if (!sp) return;
      ctx.save();
      ctx.beginPath();
      ctx.arc(sp[0], sp[1], 10, 0, Math.PI * 2);
      ctx.fillStyle = cyanGlow;
      ctx.fill();

      ctx.beginPath();
      ctx.arc(sp[0], sp[1], 5.5, 0, Math.PI * 2);
      ctx.fillStyle = casing;
      ctx.fill();

      ctx.beginPath();
      ctx.arc(sp[0], sp[1], 3.8, 0, Math.PI * 2);
      ctx.fillStyle = cyan;
      ctx.fill();

      ctx.font = '700 10px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace';
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      const lx = sp[0] + 9;
      const ly = sp[1] - 9;
      ctx.lineWidth = 3;
      ctx.strokeStyle = casing;
      ctx.strokeText(tag, lx, ly);
      ctx.fillStyle = isDark ? '#67e8f9' : '#0e7490';
      ctx.fillText(tag, lx, ly);
      ctx.restore();
    };
    drawPin(s1, 'P1');
    drawPin(s2, 'P2');

    // 4. Hover crosshair + floating live readout pill
    if (sHover && this.hover) {
      const hx = sHover[0];
      const hy = sHover[1];
      ctx.save();
      ctx.strokeStyle = casing;
      ctx.lineWidth = 3;
      ctx.beginPath();
      ctx.moveTo(hx - 10, hy); ctx.lineTo(hx - 3, hy);
      ctx.moveTo(hx + 3, hy); ctx.lineTo(hx + 10, hy);
      ctx.moveTo(hx, hy - 10); ctx.lineTo(hx, hy - 3);
      ctx.moveTo(hx, hy + 3); ctx.lineTo(hx, hy + 10);
      ctx.stroke();

      ctx.strokeStyle = cyan;
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(hx - 10, hy); ctx.lineTo(hx - 3, hy);
      ctx.moveTo(hx + 3, hy); ctx.lineTo(hx + 10, hy);
      ctx.moveTo(hx, hy - 10); ctx.lineTo(hx, hy - 3);
      ctx.moveTo(hx, hy + 3); ctx.lineTo(hx, hy + 10);
      ctx.stroke();

      // Snap diamond indicator when snapped to Lathe OD/ID/shoulder
      if (this.hover.snapped) {
        ctx.beginPath();
        ctx.moveTo(hx, hy - 6.5);
        ctx.lineTo(hx + 6.5, hy);
        ctx.lineTo(hx, hy + 6.5);
        ctx.lineTo(hx - 6.5, hy);
        ctx.closePath();
        ctx.strokeStyle = '#facc15';
        ctx.lineWidth = 1.6;
        ctx.stroke();
      } else {
        ctx.beginPath();
        ctx.arc(hx, hy, 2.2, 0, Math.PI * 2);
        ctx.fillStyle = cyan;
        ctx.fill();
      }
      ctx.restore();

      const pillText = this._formatHoverText(this.hover, kind);
      const preferRight = hx < W - 260;
      const preferAbove = hy > 44;
      drawClampedPill(
        ctx,
        preferRight ? hx + 14 : hx - 14,
        preferAbove ? hy - 22 : hy + 24,
        pillText,
        isDark,
        { W, H, align: preferRight ? 'left' : 'right' }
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
    const hasPins = Boolean(this.p1 || this.p2);

    const fmtPtRow = (label, p) => {
      if (!p) return '';
      if (isLathe) {
        return `<div class="viz-mc-pt"><span class="viz-mc-tag">${label}</span><span class="viz-mc-val">Ø ${fmtNum(p.dia)} &middot; Z ${fmtNum(p.z)} mm</span></div>`;
      }
      return `<div class="viz-mc-pt"><span class="viz-mc-tag">${label}</span><span class="viz-mc-val">X ${fmtNum(p.x)} &middot; Y ${fmtNum(p.y)} &middot; Z ${fmtNum(p.z)}</span></div>`;
    };

    let bodyHtml = '';
    if (this.p1 && this.p2) {
      const m = computeMeasurementMetrics(this.p1, this.p2, kind);
      if (isLathe) {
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
        `;
      } else {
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
        `;
      }
    } else if (this.p1) {
      const preview = this.hover ? computeMeasurementMetrics(this.p1, this.hover, kind) : null;
      const previewLine = preview
        ? (isLathe
            ? `<div class="viz-mc-live">&Delta;Z ${fmtNum(preview.absDz)} &middot; &Delta;&Oslash; ${fmtSigned(preview.ddia)} &middot; Dist ${fmtNum(preview.dist)} mm</div>`
            : `<div class="viz-mc-live">Dist ${fmtNum(preview.dist3d)} &middot; XY ${fmtNum(preview.distXY)} &middot; &Delta;Z ${fmtSigned(preview.dz)} mm</div>`)
        : '';
      bodyHtml = `
        <div class="viz-mc-pts">${fmtPtRow('P1', this.p1)}</div>
        ${previewLine}
        <div class="viz-mc-hint">Click 2nd point to measure &middot; Right-click or Esc to clear</div>
      `;
    } else {
      const liveLine = this.hover
        ? `<div class="viz-mc-live">${this._formatHoverText(this.hover, kind)}</div>`
        : '';
      bodyHtml = `
        ${liveLine}
        <div class="viz-mc-hint">Hover for live coords &middot; Click 2 points to measure &middot; Esc to exit</div>
      `;
    }

    el.innerHTML = `
      <div class="viz-mc-hdr">
        <span class="viz-mc-title">&#x2316; MEASURE</span>
        <span class="viz-mc-actions">
          ${hasPins ? '<button type="button" class="viz-mc-btn" data-measure-act="clear" title="Clear measurement pins (Esc or Right-click)">Clear</button>' : ''}
          <button type="button" class="viz-mc-close" data-measure-act="close" title="Exit Measure mode">&times;</button>
        </span>
      </div>
      <div class="viz-mc-body">${bodyHtml}</div>
    `;
  }
}
