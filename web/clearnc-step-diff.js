/**
 * ClearNC Studio Pure-Client Target STEP Parser, Auto-Aligner & 3D Signed-Distance Diff Engine
 *
 * Zero external dependencies. Works completely offline in browsers and Node.js:
 * - Parses ISO 10303-21 (AP203/AP214/AP242) `.step`/`.stp` files client-side into triangles,
 *   crease/boundary edges, bounding boxes, and signed volume (cm³).
 * - Also accepts pre-tessellated `cad_mesh` / `{ triData }` objects directly.
 * - Auto-aligns target STEP onto the active ClearNC Exact 3D machined solid by testing all 6
 *   signed cardinal axis mappings (±X, ±Y, ±Z -> Z) + 360° coarse (3°) & fine (0.5°) yaw search.
 * - Computes fast spatial-grid signed-distance diffs returning a per-vertex color heatmap
 *   (Green = in-tol, Red/Orange = gouge/over-cut, Blue/Cyan = leftover/uncut stock) plus
 *   Match@0.5/1.0/2.0 mm, RMS, Max Gouge, Max Leftover, and Target vs Machined Volume %.
 */

const textDecoder = new TextDecoder('utf-8');

/* ============================================================================
 * 1. Geometry & Math Helpers
 * ========================================================================== */

function v3Sub(a, b) { return [a[0] - b[0], a[1] - b[1], a[2] - b[2]]; }
function v3Add(a, b) { return [a[0] + b[0], a[1] + b[1], a[2] + b[2]]; }
function v3Scale(a, s) { return [a[0] * s, a[1] * s, a[2] * s]; }
function v3Dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
function v3Cross(a, b) {
  return [
    a[1] * b[2] - a[2] * b[1],
    a[2] * b[0] - a[0] * b[2],
    a[0] * b[1] - a[1] * b[0],
  ];
}
function v3Len(a) { return Math.hypot(a[0], a[1], a[2]); }
function v3Norm(a) {
  const l = Math.hypot(a[0], a[1], a[2]);
  return l > 1e-12 ? [a[0] / l, a[1] / l, a[2] / l] : [0, 0, 1];
}

function clamp(x, lo, hi) { return x < lo ? lo : x > hi ? hi : x; }

/**
 * Signed volume (mm³) of an interleaved [x,y,z, nx,ny,nz, r,g,b] triangle buffer (stride 9).
 */
export function computeTriBufferVolumeCm3(triData) {
  if (!triData || triData.length < 27) return 0;
  let vol6 = 0;
  for (let i = 0; i + 26 < triData.length; i += 27) {
    const x0 = triData[i], y0 = triData[i + 1], z0 = triData[i + 2];
    const x1 = triData[i + 9], y1 = triData[i + 10], z1 = triData[i + 11];
    const x2 = triData[i + 18], y2 = triData[i + 19], z2 = triData[i + 20];
    vol6 += x0 * (y1 * z2 - z1 * y2)
      + y0 * (z1 * x2 - x1 * z2)
      + z0 * (x1 * y2 - y1 * x2);
  }
  return Math.abs(vol6 / 6.0) / 1000.0;
}

/**
 * Compute bounding box of an interleaved [x,y,z, nx,ny,nz, r,g,b] triangle buffer.
 */
export function computeTriBufferBounds(triData) {
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  for (let i = 0; i + 8 < triData.length; i += 9) {
    const x = triData[i], y = triData[i + 1], z = triData[i + 2];
    if (x < minX) minX = x; if (x > maxX) maxX = x;
    if (y < minY) minY = y; if (y > maxY) maxY = y;
    if (z < minZ) minZ = z; if (z > maxZ) maxZ = z;
  }
  if (!Number.isFinite(minX)) {
    return { min: [0, 0, 0], max: [0, 0, 0], size: [0, 0, 0], center: [0, 0, 0] };
  }
  return {
    min: [minX, minY, minZ],
    max: [maxX, maxY, maxZ],
    size: [maxX - minX, maxY - minY, maxZ - minZ],
    center: [(minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5],
  };
}

/**
 * Exact unsigned squared distance + closest point from point P to triangle (A, B, C)
 * (Ericson, Real-Time Collision Detection §5.1.5).
 */
export function closestPointOnTriangle(px, py, pz, ax, ay, az, bx, by, bz, cx, cy, cz) {
  const abx = bx - ax, aby = by - ay, abz = bz - az;
  const acx = cx - ax, acy = cy - ay, acz = cz - az;
  const apx = px - ax, apy = py - ay, apz = pz - az;
  const d1 = abx * apx + aby * apy + abz * apz;
  const d2 = acx * apx + acy * apy + acz * apz;
  if (d1 <= 0 && d2 <= 0) {
    const dx = px - ax, dy = py - ay, dz = pz - az;
    return [dx * dx + dy * dy + dz * dz, ax, ay, az];
  }
  const bpx = px - bx, bpy = py - by, bpz = pz - bz;
  const d3 = abx * bpx + aby * bpy + abz * bpz;
  const d4 = acx * bpx + acy * bpy + acz * bpz;
  if (d3 >= 0 && d4 <= d3) {
    const dx = px - bx, dy = py - by, dz = pz - bz;
    return [dx * dx + dy * dy + dz * dz, bx, by, bz];
  }
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) {
    const v = d1 / (d1 - d3);
    const qx = ax + v * abx, qy = ay + v * aby, qz = az + v * abz;
    const dx = px - qx, dy = py - qy, dz = pz - qz;
    return [dx * dx + dy * dy + dz * dz, qx, qy, qz];
  }
  const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
  const d5 = abx * cpx + aby * cpy + abz * cpz;
  const d6 = acx * cpx + acy * cpy + acz * cpz;
  if (d6 >= 0 && d5 <= d6) {
    const dx = px - cx, dy = py - cy, dz = pz - cz;
    return [dx * dx + dy * dy + dz * dz, cx, cy, cz];
  }
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) {
    const w = d2 / (d2 - d6);
    const qx = ax + w * acx, qy = ay + w * acy, qz = az + w * acz;
    const dx = px - qx, dy = py - qy, dz = pz - qz;
    return [dx * dx + dy * dy + dz * dz, qx, qy, qz];
  }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
    const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    const qx = bx + w * (cx - bx), qy = by + w * (cy - by), qz = bz + w * (cz - bz);
    const dx = px - qx, dy = py - qy, dz = pz - qz;
    return [dx * dx + dy * dy + dz * dz, qx, qy, qz];
  }
  const denom = 1.0 / (va + vb + vc || 1e-30);
  const v = vb * denom;
  const w = vc * denom;
  const qx = ax + abx * v + acx * w;
  const qy = ay + aby * v + acy * w;
  const qz = az + abz * v + acz * w;
  const dx = px - qx, dy = py - qy, dz = pz - qz;
  return [dx * dx + dy * dy + dz * dz, qx, qy, qz];
}

/* ============================================================================
 * 2. Pure-JS ISO 10303-21 (AP203/AP214/AP242) STEP Parser & Tessellator
 * ========================================================================== */

function parseStepRefs(argStr) {
  const refs = [];
  const re = /#(\d+)/g;
  let m;
  while ((m = re.exec(argStr)) !== null) refs.push(Number(m[1]));
  return refs;
}

function parseStepTuple(argStr) {
  const nums = [];
  const re = /[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?/g;
  let m;
  while ((m = re.exec(argStr)) !== null) nums.push(Number(m[0]));
  return nums;
}

function splitTopArgs(s) {
  const out = [];
  let depth = 0;
  let inStr = false;
  let start = 0;
  for (let i = 0; i < s.length; i++) {
    const ch = s[i];
    if (inStr) {
      if (ch === "'" && s[i + 1] === "'") { i++; continue; }
      if (ch === "'") inStr = false;
      continue;
    }
    if (ch === "'") { inStr = true; continue; }
    if (ch === '(') depth++;
    else if (ch === ')') depth--;
    else if (ch === ',' && depth === 0) {
      out.push(s.slice(start, i).trim());
      start = i + 1;
    }
  }
  out.push(s.slice(start).trim());
  return out;
}

function unwrapParens(s) {
  const t = String(s || '').trim();
  if (t.startsWith('(') && t.endsWith(')')) return t.slice(1, -1).trim();
  return t;
}

function parseStepEntities(stepText) {
  const entities = new Map();
  const dataIdx = stepText.indexOf('DATA;');
  const endIdx = dataIdx >= 0 ? stepText.indexOf('ENDSEC;', dataIdx) : -1;
  const body = dataIdx >= 0 ? stepText.slice(dataIdx + 5, endIdx > 0 ? endIdx : stepText.length) : stepText;

  // Match top-level #id = TYPE(...); statements cleanly even with multi-line whitespace
  const n = body.length;
  let i = 0;
  while (i < n) {
    const hash = body.indexOf('#', i);
    if (hash < 0) break;
    let p = hash + 1;
    while (p < n && body.charCodeAt(p) >= 48 && body.charCodeAt(p) <= 57) p++;
    if (p === hash + 1) { i = hash + 1; continue; }
    const id = Number(body.slice(hash + 1, p));
    while (p < n && body.charCodeAt(p) <= 32) p++;
    if (body.charCodeAt(p) !== 61) { i = p; continue; } // '='
    p++;
    while (p < n && body.charCodeAt(p) <= 32) p++;
    // Scan to terminating ';' respecting single-quoted strings
    let inStr = false;
    let semi = p;
    while (semi < n) {
      const ch = body.charCodeAt(semi);
      if (inStr) {
        if (ch === 39) {
          if (body.charCodeAt(semi + 1) === 39) { semi += 2; continue; }
          inStr = false;
        }
      } else {
        if (ch === 39) inStr = true;
        else if (ch === 59) break; // ';'
      }
      semi++;
    }
    if (semi >= n) break;
    const rhs = body.slice(p, semi).trim();
    const lp = rhs.indexOf('(');
    if (lp > 0) {
      const type = rhs.slice(0, lp).trim();
      const args = rhs.slice(lp + 1, rhs.lastIndexOf(')'));
      entities.set(id, { type, args });
    }
    i = semi + 1;
  }
  return entities;
}

function polygonSignedArea2D(pts2d) {
  let a = 0;
  for (let i = 0; i < pts2d.length; i++) {
    const j = (i + 1) % pts2d.length;
    a += pts2d[i][0] * pts2d[j][1] - pts2d[j][0] * pts2d[i][1];
  }
  return a * 0.5;
}

function pointInPolygon2D(px, py, poly) {
  let inside = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const xi = poly[i][0], yi = poly[i][1];
    const xj = poly[j][0], yj = poly[j][1];
    const intersect = ((yi > py) !== (yj > py)) &&
      (px < ((xj - xi) * (py - yi)) / ((yj - yi) || 1e-30) + xi);
    if (intersect) inside = !inside;
  }
  return inside;
}

function ensureWinding2D(pts2d, pts3d, ccw = true) {
  const area = polygonSignedArea2D(pts2d);
  if ((ccw && area < 0) || (!ccw && area > 0)) {
    return { pts2d: pts2d.slice().reverse(), pts3d: pts3d.slice().reverse() };
  }
  return { pts2d, pts3d };
}

function same2D(a, b, eps2 = 1e-10) {
  const dx = a[0] - b[0];
  const dy = a[1] - b[1];
  return dx * dx + dy * dy <= eps2;
}

function dedupLoop2D3D(pts2d, pts3d, eps2 = 1e-10) {
  const out2 = [];
  const out3 = [];
  for (let i = 0; i < pts2d.length; i++) {
    const p2 = pts2d[i];
    if (out2.length === 0 || !same2D(p2, out2[out2.length - 1], eps2)) {
      out2.push(p2);
      out3.push(pts3d[i]);
    }
  }
  while (out2.length > 2 && same2D(out2[0], out2[out2.length - 1], eps2)) {
    out2.pop();
    out3.pop();
  }
  return { pts2d: out2, pts3d: out3 };
}

/**
 * Merge inner holes into an outer 2D polygon using Eberly's horizontal-ray bridge algorithm.
 * Returns `{ pts2d, pts3d }` as a single simple polygon ready for ear clipping.
 */
function bridgeHolesEberly(outer2d, outer3d, holes) {
  const od = dedupLoop2D3D(outer2d, outer3d);
  if (od.pts2d.length < 3 || !holes || holes.length === 0) return od;
  const ow = ensureWinding2D(od.pts2d, od.pts3d, true);
  let poly2 = ow.pts2d.slice();
  let poly3 = ow.pts3d.slice();

  // Orient every hole CW and sort descending by rightmost X so bridges never cross
  const sortedHoles = holes
    .filter((h) => h && h.pts2d && h.pts2d.length >= 3)
    .map((h) => {
      const hd = dedupLoop2D3D(h.pts2d, h.pts3d);
      if (hd.pts2d.length < 3) return null;
      const hw = ensureWinding2D(hd.pts2d, hd.pts3d, false);
      let maxIdx = 0;
      let maxX = -Infinity;
      for (let i = 0; i < hw.pts2d.length; i++) {
        if (hw.pts2d[i][0] > maxX) {
          maxX = hw.pts2d[i][0];
          maxIdx = i;
        }
      }
      return { pts2d: hw.pts2d, pts3d: hw.pts3d, maxIdx, maxX };
    })
    .filter(Boolean)
    .sort((a, b) => b.maxX - a.maxX);

  const cross2 = (u, v, w) => (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0]);

  for (let hi = 0; hi < sortedHoles.length; hi++) {
    const hole = sortedHoles[hi];
    const mIdx = hole.maxIdx;
    const M = hole.pts2d[mIdx];
    // Cast +X ray from M to find closest intersection with outer edges
    let bestT = Infinity;
    let bestEdgeIdx = -1;
    let bestP = null;
    let exactVtxIdx = -1;
    for (let i = 0; i < poly2.length; i++) {
      const j = (i + 1) % poly2.length;
      const a = poly2[i];
      const b = poly2[j];
      if (same2D(a, M, 1e-10) || same2D(b, M, 1e-10)) continue;
      // Direct vertex hit on horizontal ray
      if (Math.abs(a[1] - M[1]) < 1e-9 && a[0] >= M[0] - 1e-9) {
        const dx = a[0] - M[0];
        if (dx < bestT - 1e-12) {
          bestT = dx;
          bestEdgeIdx = i;
          bestP = a;
          exactVtxIdx = i;
        }
        continue;
      }
      const minY = Math.min(a[1], b[1]);
      const maxY = Math.max(a[1], b[1]);
      if (M[1] < minY - 1e-9 || M[1] > maxY + 1e-9) continue;
      if (Math.max(a[0], b[0]) < M[0] - 1e-9) continue;
      const dy = b[1] - a[1];
      if (Math.abs(dy) < 1e-12) continue;
      // Only consider edges facing toward M (going upward on a CCW outer boundary)
      const s = (M[1] - a[1]) / dy;
      if (s < -1e-9 || s > 1 + 1e-9) continue;
      const ix = a[0] + s * (b[0] - a[0]);
      if (ix >= M[0] - 1e-9 && ix - M[0] < bestT - 1e-12) {
        bestT = ix - M[0];
        bestEdgeIdx = i;
        bestP = [ix, M[1]];
        exactVtxIdx = -1;
      }
    }
    if (bestEdgeIdx < 0) continue;

    let pIdx;
    if (exactVtxIdx >= 0) {
      pIdx = exactVtxIdx;
    } else {
      const aIdx = bestEdgeIdx;
      const bIdx = (bestEdgeIdx + 1) % poly2.length;
      pIdx = poly2[aIdx][0] >= poly2[bIdx][0] ? aIdx : bIdx;
      const P = poly2[pIdx];
      if (bestP && !same2D(bestP, P, 1e-10)) {
        const triMinX = Math.min(M[0], bestP[0], P[0]) - 1e-9;
        const triMaxX = Math.max(M[0], bestP[0], P[0]) + 1e-9;
        const triMinY = Math.min(M[1], bestP[1], P[1]) - 1e-9;
        const triMaxY = Math.max(M[1], bestP[1], P[1]) + 1e-9;
        const ccwTri = cross2(M, bestP, P) >= 0;
        let bestAngle = Infinity;
        let bestDist2 = Infinity;
        for (let i = 0; i < poly2.length; i++) {
          if (i === pIdx) continue;
          const q = poly2[i];
          if (same2D(q, M, 1e-10) || same2D(q, bestP, 1e-10) || same2D(q, P, 1e-10)) continue;
          if (q[0] < triMinX || q[0] > triMaxX || q[1] < triMinY || q[1] > triMaxY) continue;
          const c1 = cross2(M, bestP, q);
          const c2 = cross2(bestP, P, q);
          const c3 = cross2(P, M, q);
          const inside = ccwTri
            ? (c1 >= -1e-9 && c2 >= -1e-9 && c3 >= -1e-9)
            : (c1 <= 1e-9 && c2 <= 1e-9 && c3 <= 1e-9);
          if (!inside) continue;
          const ang = Math.atan2(Math.abs(q[1] - M[1]), Math.max(q[0] - M[0], 1e-12));
          const d2 = (q[0] - M[0]) ** 2 + (q[1] - M[1]) ** 2;
          if (ang < bestAngle - 1e-9 || (Math.abs(ang - bestAngle) <= 1e-9 && d2 < bestDist2)) {
            bestAngle = ang;
            bestDist2 = d2;
            pIdx = i;
          }
        }
      }
    }

    // Splice hole loop into outer polygon at pIdx <-> mIdx
    const next2 = [];
    const next3 = [];
    for (let i = 0; i <= pIdx; i++) {
      next2.push(poly2[i]);
      next3.push(poly3[i]);
    }
    for (let k = 0; k <= hole.pts2d.length; k++) {
      const idx = (mIdx + k) % hole.pts2d.length;
      next2.push(hole.pts2d[idx]);
      next3.push(hole.pts3d[idx]);
    }
    next2.push(poly2[pIdx]);
    next3.push(poly3[pIdx]);
    for (let i = pIdx + 1; i < poly2.length; i++) {
      next2.push(poly2[i]);
      next3.push(poly3[i]);
    }
    poly2 = next2;
    poly3 = next3;
  }
  return { pts2d: poly2, pts3d: poly3 };
}

function earClipPolygon2D(pts2d, { allowFanFallback = true } = {}) {
  const n = pts2d.length;
  if (n < 3) return [];
  let area2 = 0;
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    area2 += pts2d[i][0] * pts2d[j][1] - pts2d[j][0] * pts2d[i][1];
  }
  const idx = [];
  if (area2 >= 0) {
    for (let i = 0; i < n; i++) idx.push(i);
  } else {
    for (let i = n - 1; i >= 0; i--) idx.push(i);
  }
  const tris = [];
  const cross2 = (a, b, c) =>
    (pts2d[b][0] - pts2d[a][0]) * (pts2d[c][1] - pts2d[a][1]) -
    (pts2d[b][1] - pts2d[a][1]) * (pts2d[c][0] - pts2d[a][0]);
  const sameIdxCoord = (u, v) => same2D(pts2d[u], pts2d[v], 1e-11);
  // Coordinate-safe point-in-triangle test: MUST ignore duplicate bridge vertices
  // sharing exact (x, y) with a, b, or c so Eberly hole-bridging seams never stall!
  const ptInTri = (p, a, b, c, tol = -1e-9) => {
    if (sameIdxCoord(p, a) || sameIdxCoord(p, b) || sameIdxCoord(p, c)) return false;
    const c1 = cross2(a, b, p);
    const c2 = cross2(b, c, p);
    const c3 = cross2(c, a, p);
    return c1 >= tol && c2 >= tol && c3 >= tol;
  };
  let guard = Math.min(n * 4 + 64, 60000);
  while (idx.length > 3 && guard-- > 0) {
    const m = idx.length;
    let clipped = false;

    // Pass 1: clean strictly convex ear with no distinct-coord vertex inside/on edge
    for (let i = 0; i < m; i++) {
      const a = idx[(i + m - 1) % m];
      const b = idx[i];
      const c = idx[(i + 1) % m];
      if (sameIdxCoord(a, b) || sameIdxCoord(b, c) || sameIdxCoord(a, c)) {
        idx.splice(i, 1);
        clipped = true;
        break;
      }
      if (cross2(a, b, c) <= 1e-10) continue;
      let hasInside = false;
      for (let k = 0; k < m; k++) {
        const p = idx[k];
        if (p === a || p === b || p === c) continue;
        if (ptInTri(p, a, b, c, -1e-9)) { hasInside = true; break; }
      }
      if (!hasInside) {
        tris.push([a, b, c]);
        idx.splice(i, 1);
        clipped = true;
        break;
      }
    }
    if (clipped) continue;

    // Pass 2: tolerant ear allowing collinear boundary/bridge touches (strictly inside only)
    for (let i = 0; i < m; i++) {
      const a = idx[(i + m - 1) % m];
      const b = idx[i];
      const c = idx[(i + 1) % m];
      if (cross2(a, b, c) < -1e-10) continue;
      let hasInside = false;
      for (let k = 0; k < m; k++) {
        const p = idx[k];
        if (p === a || p === b || p === c) continue;
        if (ptInTri(p, a, b, c, 1e-7)) { hasInside = true; break; }
      }
      if (!hasInside) {
        if (cross2(a, b, c) > 1e-12) tris.push([a, b, c]);
        idx.splice(i, 1);
        clipped = true;
        break;
      }
    }
    if (clipped) continue;

    // Pass 3: degenerate fold/sliver recovery — pick convex vertex with fewest strictly-inside pts
    let bestI = -1;
    let bestInside = Infinity;
    let bestArea = -Infinity;
    for (let i = 0; i < m; i++) {
      const a = idx[(i + m - 1) % m];
      const b = idx[i];
      const c = idx[(i + 1) % m];
      const cr = cross2(a, b, c);
      if (cr <= 0) continue;
      let cnt = 0;
      for (let k = 0; k < m; k++) {
        const p = idx[k];
        if (p === a || p === b || p === c) continue;
        if (ptInTri(p, a, b, c, 1e-6)) cnt++;
      }
      if (cnt < bestInside || (cnt === bestInside && cr > bestArea)) {
        bestInside = cnt;
        bestArea = cr;
        bestI = i;
      }
    }
    if (bestI >= 0) {
      const a = idx[(bestI + m - 1) % m];
      const b = idx[bestI];
      const c = idx[(bestI + 1) % m];
      tris.push([a, b, c]);
      idx.splice(bestI, 1);
      continue;
    }
    break;
  }
  if (idx.length === 3) tris.push([idx[0], idx[1], idx[2]]);
  if (tris.length === 0 && allowFanFallback) {
    for (let i = 1; i + 1 < n; i++) tris.push([0, i, i + 1]);
  }
  return tris;
}

/**
 * Parse an ISO 10303-21 `.step`/`.stp` string or byte array into a renderable,
 * diff-ready mesh `{ triData, triCount, edgeData, edgeCount, bbox, volCm3, faceCount }`.
 */
export function parseStepToMesh(input, { curveSegs = 12 } = {}) {
  let stepText;
  if (typeof input === 'string') {
    stepText = input;
  } else if (input instanceof ArrayBuffer) {
    stepText = textDecoder.decode(new Uint8Array(input));
  } else if (ArrayBuffer.isView(input)) {
    stepText = textDecoder.decode(new Uint8Array(input.buffer, input.byteOffset, input.byteLength));
  } else {
    throw new Error('parseStepToMesh expects STEP text, ArrayBuffer, or TypedArray');
  }

  const entities = parseStepEntities(stepText);
  const angleIsDegrees = /CONVERSION_BASED_UNIT\s*\(\s*'DEGREE'/i.test(stepText);
  const ptCache = new Map();
  const dirCache = new Map();
  const placeCache = new Map();
  const vtxCache = new Map();
  const edgeCache = new Map();

  function getPoint(id) {
    if (ptCache.has(id)) return ptCache.get(id);
    const e = entities.get(id);
    if (!e || e.type !== 'CARTESIAN_POINT') return [0, 0, 0];
    const m = e.args.match(/\(([^)]+)\)/);
    const nums = m ? parseStepTuple(m[1]) : [0, 0, 0];
    const pt = [nums[0] || 0, nums[1] || 0, nums[2] || 0];
    ptCache.set(id, pt);
    return pt;
  }

  function getDir(id) {
    if (dirCache.has(id)) return dirCache.get(id);
    const e = entities.get(id);
    if (!e || e.type !== 'DIRECTION') return [0, 0, 1];
    const m = e.args.match(/\(([^)]+)\)/);
    const nums = m ? parseStepTuple(m[1]) : [0, 0, 1];
    const d = v3Norm([nums[0] || 0, nums[1] || 0, nums[2] || 0]);
    dirCache.set(id, d);
    return d;
  }

  function getPlacement(id) {
    if (placeCache.has(id)) return placeCache.get(id);
    const e = entities.get(id);
    if (!e || e.type !== 'AXIS2_PLACEMENT_3D') {
      return { o: [0, 0, 0], x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
    }
    const parts = splitTopArgs(e.args);
    const oRef = parseStepRefs(parts[1] || '')[0];
    const zRef = parseStepRefs(parts[2] || '')[0];
    const xRef = parseStepRefs(parts[3] || '')[0];
    const o = oRef ? getPoint(oRef) : [0, 0, 0];
    const z = zRef ? getDir(zRef) : [0, 0, 1];
    let x = xRef ? getDir(xRef) : (Math.abs(z[2]) < 0.9 ? v3Norm(v3Cross([0, 0, 1], z)) : v3Norm(v3Cross([1, 0, 0], z)));
    const y = v3Norm(v3Cross(z, x));
    x = v3Norm(v3Cross(y, z));
    const pl = { o, x, y, z };
    placeCache.set(id, pl);
    return pl;
  }

  function getVertexPoint(id) {
    if (vtxCache.has(id)) return vtxCache.get(id);
    const e = entities.get(id);
    if (!e) return [0, 0, 0];
    const refs = parseStepRefs(e.args);
    const pt = refs.length > 0 ? getPoint(refs[0]) : [0, 0, 0];
    vtxCache.set(id, pt);
    return pt;
  }

  function sampleEdgeCurve(ecId) {
    if (edgeCache.has(ecId)) return edgeCache.get(ecId);
    const ec = entities.get(ecId);
    if (!ec || ec.type !== 'EDGE_CURVE') return [];
    const parts = splitTopArgs(ec.args);
    const v0Ref = parseStepRefs(parts[1] || '')[0];
    const v1Ref = parseStepRefs(parts[2] || '')[0];
    const cRef = parseStepRefs(parts[3] || '')[0];
    const p0 = getVertexPoint(v0Ref);
    const p1 = getVertexPoint(v1Ref);
    let cEnt = cRef ? entities.get(cRef) : null;
    // Unwrap OpenCASCADE / FreeCAD AP214 SURFACE_CURVE / SEAM_CURVE wrappers to the underlying 3D curve
    if (cEnt && (cEnt.type === 'SURFACE_CURVE' || cEnt.type === 'SEAM_CURVE')) {
      const scParts = splitTopArgs(cEnt.args);
      const innerRef = parseStepRefs(scParts[1] || '')[0];
      if (innerRef) cEnt = entities.get(innerRef) || cEnt;
    }
    let pts = [p0, p1];

    if (cEnt) {
      if (cEnt.type === 'CIRCLE' || cEnt.type === 'ELLIPSE') {
        const cParts = splitTopArgs(cEnt.args);
        const plRef = parseStepRefs(cParts[1] || '')[0];
        const pl = getPlacement(plRef);
        const r1 = Number(cParts[2]) || 0;
        const r2 = cEnt.type === 'ELLIPSE' ? (Number(cParts[3]) || r1) : r1;
        if (r1 > 1e-6) {
          const sameStartEnd = v3Len(v3Sub(p0, p1)) < 1e-4;
          const projAngle = (pt) => {
            const d = v3Sub(pt, pl.o);
            const u = v3Dot(d, pl.x) / r1;
            const v = v3Dot(d, pl.y) / (r2 || r1);
            return Math.atan2(v, u);
          };
          const a0 = projAngle(p0);
          let da = sameStartEnd ? Math.PI * 2 : projAngle(p1) - a0;
          const edgeSameSense = (parts[4] || '.T.').includes('.T.');
          if (!sameStartEnd) {
            if (edgeSameSense) {
              while (da <= 1e-6) da += Math.PI * 2;
              while (da > Math.PI * 2 + 1e-6) da -= Math.PI * 2;
            } else {
              while (da >= -1e-6) da -= Math.PI * 2;
              while (da < -Math.PI * 2 - 1e-6) da += Math.PI * 2;
            }
          }
          const nSeg = sameStartEnd
            ? Math.max(16, Math.min(48, Math.round(curveSegs * 2)))
            : Math.max(2, Math.min(24, Math.ceil((Math.abs(da) / (Math.PI * 2)) * Math.max(16, curveSegs * 2))));
          pts = [];
          for (let k = 0; k <= nSeg; k++) {
            const t = a0 + (k / nSeg) * da;
            const ct = Math.cos(t), st = Math.sin(t);
            pts.push([
              pl.o[0] + pl.x[0] * (r1 * ct) + pl.y[0] * (r2 * st),
              pl.o[1] + pl.x[1] * (r1 * ct) + pl.y[1] * (r2 * st),
              pl.o[2] + pl.x[2] * (r1 * ct) + pl.y[2] * (r2 * st),
            ]);
          }
          pts[0] = p0;
          pts[pts.length - 1] = p1;
        }
      } else if (cEnt.type.includes('B_SPLINE_CURVE')) {
        const refIds = parseStepRefs(cEnt.args);
        if (refIds.length >= 2) {
          const ctrl = refIds.map(getPoint);
          // Fix reversed control-point arrays (prevents bowtie edges on 32 curves in @emm0sh.step)
          if (v3Len(v3Sub(ctrl[0], p0)) > v3Len(v3Sub(ctrl[ctrl.length - 1], p0)) + 1e-3) {
            ctrl.reverse();
          }
          const nCtrl = ctrl.length;
          // Subsample control polygon cleanly along the curve
          const maxPts = Math.min(nCtrl, 12);
          pts = [p0];
          for (let k = 1; k < maxPts - 1; k++) {
            const idx = Math.round((k / (maxPts - 1)) * (nCtrl - 1));
            pts.push(ctrl[idx]);
          }
          pts.push(p1);
        }
      }
    }
    edgeCache.set(ecId, pts);
    return pts;
  }

  function extractLoop(loopId) {
    const loop = entities.get(loopId);
    if (!loop || loop.type !== 'EDGE_LOOP') return [];
    const oeIds = parseStepRefs(loop.args);
    const out = [];
    for (let i = 0; i < oeIds.length; i++) {
      const oe = entities.get(oeIds[i]);
      if (!oe || oe.type !== 'ORIENTED_EDGE') continue;
      const parts = splitTopArgs(oe.args);
      const ecId = parseStepRefs(parts[3] || '')[0];
      const orient = (parts[4] || '.T.').includes('.T.');
      if (!ecId) continue;
      const raw = sampleEdgeCurve(ecId);
      if (raw.length < 2) continue;
      const seq = orient ? raw : raw.slice().reverse();
      for (let k = 0; k < seq.length - 1; k++) {
        const pt = seq[k];
        const prev = out.length > 0 ? out[out.length - 1] : null;
        if (!prev || v3Len(v3Sub(pt, prev)) > 1e-5) out.push(pt);
      }
    }
    if (out.length > 2 && v3Len(v3Sub(out[0], out[out.length - 1])) <= 1e-5) {
      out.pop();
    }
    return out;
  }

  function parseNumList(s) {
    return parseStepTuple(s);
  }

  function expandKnots(mults, knots) {
    const out = [];
    const n = Math.min(mults.length, knots.length);
    for (let i = 0; i < n; i++) {
      const m = Math.max(0, Math.round(mults[i]));
      const k = knots[i];
      for (let j = 0; j < m; j++) out.push(k);
    }
    return out;
  }

  function findKnotSpan(nCtrl, deg, t, U) {
    const n = nCtrl - 1;
    if (t >= U[n + 1]) return n;
    if (t <= U[deg]) return deg;
    let lo = deg;
    let hi = n + 1;
    let mid = (lo + hi) >> 1;
    while (t < U[mid] || t >= U[mid + 1]) {
      if (t < U[mid]) hi = mid;
      else lo = mid;
      mid = (lo + hi) >> 1;
      if (hi - lo <= 1) break;
    }
    return mid;
  }

  function bsplineBasisFuns(span, t, deg, U) {
    const N = new Array(deg + 1);
    const left = new Array(deg + 1);
    const right = new Array(deg + 1);
    N[0] = 1.0;
    for (let j = 1; j <= deg; j++) {
      left[j] = t - U[span + 1 - j];
      right[j] = U[span + j] - t;
      let saved = 0.0;
      for (let r = 0; r < j; r++) {
        const denom = right[r + 1] + left[j - r];
        const temp = denom !== 0 ? N[r] / denom : 0;
        N[r] = saved + right[r + 1] * temp;
        saved = left[j - r] * temp;
      }
      N[j] = saved;
    }
    return N;
  }

  function parseBSplineSurface(ent) {
    const parts = splitTopArgs(ent.args);
    // (name, u_deg, v_deg, ctrl_rows, form, u_closed, v_closed, self_int, u_mults, v_mults, u_knots, v_knots, knot_spec)
    if (parts.length < 12) return null;
    const degU = Math.max(1, Math.round(Number(parts[1]) || 0));
    const degV = Math.max(1, Math.round(Number(parts[2]) || 0));
    const rowsStr = unwrapParens(parts[3]);
    const rowTokens = splitTopArgs(rowsStr);
    const ctrl = [];
    for (let i = 0; i < rowTokens.length; i++) {
      const refs = parseStepRefs(rowTokens[i]);
      if (refs.length === 0) continue;
      ctrl.push(refs.map(getPoint));
    }
    const nu = ctrl.length;
    const nv = nu > 0 ? ctrl[0].length : 0;
    if (nu <= degU || nv <= degV) return null;
    const uMults = parseNumList(parts[8]);
    const vMults = parseNumList(parts[9]);
    const uKnotsRaw = parseNumList(parts[10]);
    const vKnotsRaw = parseNumList(parts[11]);
    const U = expandKnots(uMults, uKnotsRaw);
    const V = expandKnots(vMults, vKnotsRaw);
    if (U.length < nu + degU + 1 || V.length < nv + degV + 1) return null;
    const uMin = U[degU];
    const uMax = U[nu];
    const vMin = V[degV];
    const vMax = V[nv];
    if (!(uMax > uMin) || !(vMax > vMin)) return null;
    return { degU, degV, ctrl, nu, nv, U, V, uMin, uMax, vMin, vMax };
  }

  function evalBSplineSurface(bs, u, v) {
    const cu = clamp(u, bs.uMin, bs.uMax);
    const cv = clamp(v, bs.vMin, bs.vMax);
    const su = findKnotSpan(bs.nu, bs.degU, cu, bs.U);
    const sv = findKnotSpan(bs.nv, bs.degV, cv, bs.V);
    const Nu = bsplineBasisFuns(su, cu, bs.degU, bs.U);
    const Nv = bsplineBasisFuns(sv, cv, bs.degV, bs.V);
    let x = 0, y = 0, z = 0;
    for (let i = 0; i <= bs.degU; i++) {
      const wi = Nu[i];
      const row = bs.ctrl[su - bs.degU + i];
      if (!row) continue;
      for (let j = 0; j <= bs.degV; j++) {
        const p = row[sv - bs.degV + j];
        if (!p) continue;
        const w = wi * Nv[j];
        x += p[0] * w;
        y += p[1] * w;
        z += p[2] * w;
      }
    }
    return [x, y, z];
  }

  function evalBSplineSurfaceNormal(bs, u, v, fallbackN) {
    const du = Math.max((bs.uMax - bs.uMin) * 1e-3, 1e-5);
    const dv = Math.max((bs.vMax - bs.vMin) * 1e-3, 1e-5);
    const u0 = Math.max(bs.uMin, u - du);
    const u1 = Math.min(bs.uMax, u + du);
    const v0 = Math.max(bs.vMin, v - dv);
    const v1 = Math.min(bs.vMax, v + dv);
    const pu = v3Sub(evalBSplineSurface(bs, u1, v), evalBSplineSurface(bs, u0, v));
    const pv = v3Sub(evalBSplineSurface(bs, u, v1), evalBSplineSurface(bs, u, v0));
    const cr = v3Cross(pu, pv);
    return v3Len(cr) > 1e-9 ? v3Norm(cr) : fallbackN;
  }

  function projectPointToBSplineUV(bs, pt, grid) {
    let bestI = 0, bestJ = 0, bestD2 = Infinity;
    const gNu = grid.gNu, gNv = grid.gNv;
    for (let i = 0; i < gNu; i++) {
      for (let j = 0; j < gNv; j++) {
        const gp = grid.pts[i * gNv + j];
        const dx = pt[0] - gp[0], dy = pt[1] - gp[1], dz = pt[2] - gp[2];
        const d2 = dx * dx + dy * dy + dz * dz;
        if (d2 < bestD2) { bestD2 = d2; bestI = i; bestJ = j; }
      }
    }
    let u = grid.us[bestI];
    let v = grid.vs[bestJ];
    // 2 local Gauss-Newton steps for exact UV projection on twisted helical splines
    for (let iter = 0; iter < 3; iter++) {
      const p0 = evalBSplineSurface(bs, u, v);
      const r = v3Sub(pt, p0);
      if (v3Len(r) < 1e-4) break;
      const du = Math.max((bs.uMax - bs.uMin) * 1e-3, 1e-5);
      const dv = Math.max((bs.vMax - bs.vMin) * 1e-3, 1e-5);
      const pu = v3Scale(v3Sub(evalBSplineSurface(bs, Math.min(bs.uMax, u + du), v), evalBSplineSurface(bs, Math.max(bs.uMin, u - du), v)), 1 / (Math.min(bs.uMax, u + du) - Math.max(bs.uMin, u - du) || 1));
      const pv = v3Scale(v3Sub(evalBSplineSurface(bs, u, Math.min(bs.vMax, v + dv)), evalBSplineSurface(bs, u, Math.max(bs.vMin, v - dv))), 1 / (Math.min(bs.vMax, v + dv) - Math.max(bs.vMin, v - dv) || 1));
      const a = v3Dot(pu, pu), b = v3Dot(pu, pv), c = v3Dot(pv, pv);
      const det = a * c - b * b;
      if (Math.abs(det) < 1e-12) break;
      const rhs0 = v3Dot(r, pu), rhs1 = v3Dot(r, pv);
      const stepU = (c * rhs0 - b * rhs1) / det;
      const stepV = (-b * rhs0 + a * rhs1) / det;
      const nu = clamp(u + stepU, bs.uMin, bs.uMax);
      const nv = clamp(v + stepV, bs.vMin, bs.vMax);
      const np = evalBSplineSurface(bs, nu, nv);
      if (v3Len(v3Sub(pt, np)) <= v3Len(r) + 1e-6) {
        u = nu; v = nv;
      } else {
        break;
      }
    }
    return [u, v];
  }

  function emitMeridianScanlineBand(pl, loops, evalSurfPt, surf, sameSense, nTh = 128) {
    // Collect modulo-2π half-open edge segments from every boundary loop
    const segs = [];
    for (const lp of loops) {
      const pts = lp.pts;
      if (pts.length < 2) continue;
      for (let i = 0; i < pts.length; i++) {
        const c0 = toCylUV(pl, pts[i]);
        const c1 = toCylUV(pl, pts[(i + 1) % pts.length]);
        let t0 = c0.theta;
        let t1 = c1.theta;
        let dt = t1 - t0;
        while (dt > Math.PI) dt -= Math.PI * 2;
        while (dt < -Math.PI) dt += Math.PI * 2;
        if (Math.abs(dt) < 1e-7) continue;
        t1 = t0 + dt;
        segs.push([t0, c0.z, t1, c1.z]);
      }
    }
    if (segs.length === 0) return 0;

    let emitted = 0;
    const dTh = (Math.PI * 2) / nTh;
    for (let it = 0; it < nTh; it++) {
      const th0 = -Math.PI + it * dTh;
      const th1 = th0 + dTh;
      const thm = th0 + dTh * 0.5;
      const zs = [];
      for (let si = 0; si < segs.length; si++) {
        const [a, za, b, zb] = segs[si];
        const lo = a < b ? a : b;
        const hi = a < b ? b : a;
        // Check shifts by 0, +2π, -2π so thm hits half-open [lo, hi)
        for (const shift of [0, Math.PI * 2, -Math.PI * 2]) {
          const ts = thm + shift;
          if (ts >= lo && ts < hi) {
            const frac = (ts - a) / (b - a);
            zs.push(za + frac * (zb - za));
            break;
          }
        }
      }
      if (zs.length < 2) continue;
      zs.sort((u, v) => u - v);
      for (let m = 0; m + 1 < zs.length; m += 2) {
        const zA = zs[m];
        const zB = zs[m + 1];
        if (zB - zA < 1e-3) continue;
        const nZ = Math.min(20, Math.max(1, Math.ceil((zB - zA) / 4.5)));
        for (let iz = 0; iz < nZ; iz++) {
          const za = zA + (iz / nZ) * (zB - zA);
          const zb = zA + ((iz + 1) / nZ) * (zB - zA);
          const p00 = evalSurfPt(th0, za);
          const p10 = evalSurfPt(th1, za);
          const p11 = evalSurfPt(th1, zb);
          const p01 = evalSurfPt(th0, zb);
          pushOrientedTri(p00, p10, p11, surf, pl.z, sameSense);
          pushOrientedTri(p00, p11, p01, surf, pl.z, sameSense);
          emitted += 2;
        }
      }
    }
    return emitted;
  }

  function getSurfaceInfo(surfId) {
    const s = entities.get(surfId);
    if (!s) return { type: 'UNKNOWN', pl: null, radius: 0, minorRadius: 0, semiAngleRad: 0, bspline: null };
    if (s.type === 'B_SPLINE_SURFACE_WITH_KNOTS') {
      return {
        type: s.type,
        pl: null,
        radius: 0,
        minorRadius: 0,
        semiAngleRad: 0,
        bspline: parseBSplineSurface(s),
      };
    }
    const refs = parseStepRefs(s.args);
    const pl = refs.length > 0 ? getPlacement(refs[0]) : null;
    const nums = parseStepTuple(s.args);
    if (s.type === 'TOROIDAL_SURFACE' || s.type === 'DEGENERATE_TOROIDAL_SURFACE') {
      return {
        type: s.type,
        pl,
        radius: nums[nums.length - 2] || 0,
        minorRadius: nums[nums.length - 1] || 0,
        semiAngleRad: 0,
        bspline: null,
      };
    }
    if (s.type === 'CONICAL_SURFACE') {
      const r0 = nums[nums.length - 2] || 0;
      const rawAng = nums[nums.length - 1] || 0;
      const semiAngleRad = angleIsDegrees || Math.abs(rawAng) > Math.PI * 0.5
        ? (rawAng * Math.PI) / 180
        : rawAng;
      return {
        type: s.type,
        pl,
        radius: r0,
        minorRadius: 0,
        semiAngleRad,
        bspline: null,
      };
    }
    return {
      type: s.type,
      pl,
      radius: nums[nums.length - 1] || 0,
      minorRadius: 0,
      semiAngleRad: 0,
      bspline: null,
    };
  }

  function surfaceNormalAt(surf, p, fallbackN, sameSense) {
    if (!surf || !surf.pl) return fallbackN;
    let n = fallbackN;
    if (surf.type === 'PLANE') {
      n = surf.pl.z;
    } else if (surf.type === 'CYLINDRICAL_SURFACE') {
      const d = v3Sub(p, surf.pl.o);
      const ax = v3Dot(d, surf.pl.z);
      const rad = v3Sub(d, v3Scale(surf.pl.z, ax));
      if (v3Len(rad) > 1e-6) n = v3Norm(rad);
    } else if (surf.type === 'CONICAL_SURFACE') {
      const d = v3Sub(p, surf.pl.o);
      const ax = v3Dot(d, surf.pl.z);
      const rad = v3Sub(d, v3Scale(surf.pl.z, ax));
      const rLen = v3Len(rad);
      if (rLen > 1e-6) {
        const rDir = v3Scale(rad, 1 / rLen);
        const slope = surf.coneSlope !== undefined ? surf.coneSlope : Math.tan(surf.semiAngleRad || 0);
        n = v3Norm(v3Sub(rDir, v3Scale(surf.pl.z, slope)));
      }
    } else if (surf.type === 'TOROIDAL_SURFACE' || surf.type === 'DEGENERATE_TOROIDAL_SURFACE') {
      const d = v3Sub(p, surf.pl.o);
      const ax = v3Dot(d, surf.pl.z);
      const rad = v3Sub(d, v3Scale(surf.pl.z, ax));
      const rLen = v3Len(rad);
      if (rLen > 1e-6) {
        const ringPt = v3Add(surf.pl.o, v3Scale(rad, surf.radius / rLen));
        const tn = v3Sub(p, ringPt);
        if (v3Len(tn) > 1e-6) n = v3Norm(tn);
      }
    } else if (surf.type === 'SPHERICAL_SURFACE') {
      const d = v3Sub(p, surf.pl.o);
      if (v3Len(d) > 1e-6) n = v3Norm(d);
    }
    return sameSense ? n : [-n[0], -n[1], -n[2]];
  }

  function computeNewellNormal(pts) {
    let fn = [0, 0, 0];
    for (let k = 0; k < pts.length; k++) {
      const a = pts[k];
      const b = pts[(k + 1) % pts.length];
      fn[0] += (a[1] - b[1]) * (a[2] + b[2]);
      fn[1] += (a[2] - b[2]) * (a[0] + b[0]);
      fn[2] += (a[0] - b[0]) * (a[1] + b[1]);
    }
    return v3Len(fn) > 1e-8 ? v3Norm(fn) : null;
  }

  function pushOrientedTri(pa, pb, pc, surf, fallbackN, sameSense) {
    let na = surfaceNormalAt(surf, pa, fallbackN, sameSense);
    let nb = surfaceNormalAt(surf, pb, fallbackN, sameSense);
    let nc = surfaceNormalAt(surf, pc, fallbackN, sameSense);
    const gx = (pb[1] - pa[1]) * (pc[2] - pa[2]) - (pb[2] - pa[2]) * (pc[1] - pa[1]);
    const gy = (pb[2] - pa[2]) * (pc[0] - pa[0]) - (pb[0] - pa[0]) * (pc[2] - pa[2]);
    const gz = (pb[0] - pa[0]) * (pc[1] - pa[1]) - (pb[1] - pa[1]) * (pc[0] - pa[0]);
    if (gx * gx + gy * gy + gz * gz < 1e-14) return;
    if (gx * na[0] + gy * na[1] + gz * na[2] < 0) {
      const tp = pb; pb = pc; pc = tp;
      const tn = nb; nb = nc; nc = tn;
    }
    triVerts.push(
      pa[0], pa[1], pa[2], na[0], na[1], na[2], 0.66, 0.72, 0.79,
      pb[0], pb[1], pb[2], nb[0], nb[1], nb[2], 0.66, 0.72, 0.79,
      pc[0], pc[1], pc[2], nc[0], nc[1], nc[2], 0.66, 0.72, 0.79
    );
  }

  function toCylUV(pl, p) {
    const d = v3Sub(p, pl.o);
    const z = v3Dot(d, pl.z);
    const x = v3Dot(d, pl.x);
    const y = v3Dot(d, pl.y);
    return { theta: Math.atan2(y, x), r: Math.hypot(x, y), z };
  }

  function unwrapThetaLoop(pl, pts) {
    const out = [];
    let prevT = null;
    let tMin = Infinity, tMax = -Infinity, zMin = Infinity, zMax = -Infinity, rSum = 0;
    let signedSum = 0;
    for (let i = 0; i < pts.length; i++) {
      const c = toCylUV(pl, pts[i]);
      let t = c.theta;
      if (prevT !== null) {
        let dt = t - prevT;
        while (dt > Math.PI) dt -= Math.PI * 2;
        while (dt < -Math.PI) dt += Math.PI * 2;
        t = prevT + dt;
        signedSum += dt;
      }
      prevT = t;
      if (t < tMin) tMin = t;
      if (t > tMax) tMax = t;
      if (c.z < zMin) zMin = c.z;
      if (c.z > zMax) zMax = c.z;
      rSum += c.r;
      out.push({ theta: t, r: c.r, z: c.z });
    }
    return {
      uv: out,
      tMin, tMax,
      tSpan: tMax - tMin,
      zMin, zMax,
      rMean: pts.length > 0 ? rSum / pts.length : 1,
      signedSum,
    };
  }

  function stitchTwoRings(ringA, ringB, surf, fallbackN, sameSense) {
    const nSeg = Math.max(24, Math.min(48, Math.max(ringA.length, ringB.length)));
    const resample = (pts, pl) => {
      // Sample evenly by angle around pl.z when available
      if (pl) {
        const mapped = pts.map((p) => {
          const c = toCylUV(pl, p);
          return { p, a: c.theta, r: c.r, z: c.z };
        }).sort((u, v) => u.a - v.a);
        if (mapped.length < 3) return pts;
        const rAvg = mapped.reduce((s, x) => s + x.r, 0) / mapped.length;
        const zAvg = mapped.reduce((s, x) => s + x.z, 0) / mapped.length;
        const out = [];
        for (let k = 0; k < nSeg; k++) {
          const ang = -Math.PI + (k / nSeg) * Math.PI * 2;
          const ca = Math.cos(ang), sa = Math.sin(ang);
          out.push([
            pl.o[0] + pl.z[0] * zAvg + (pl.x[0] * ca + pl.y[0] * sa) * rAvg,
            pl.o[1] + pl.z[1] * zAvg + (pl.x[1] * ca + pl.y[1] * sa) * rAvg,
            pl.o[2] + pl.z[2] * zAvg + (pl.x[2] * ca + pl.y[2] * sa) * rAvg,
          ]);
        }
        return out;
      }
      return pts;
    };
    const A = resample(ringA, surf?.pl);
    const B = resample(ringB, surf?.pl);
    const m = Math.min(A.length, B.length);
    for (let k = 0; k < m; k++) {
      const k1 = (k + 1) % m;
      pushOrientedTri(A[k], A[k1], B[k1], surf, fallbackN, sameSense);
      pushOrientedTri(A[k], B[k1], B[k], surf, fallbackN, sameSense);
    }
  }

  function isPointInAnyWrappedHole(th, z, holePolys) {
    for (let h = 0; h < holePolys.length; h++) {
      const hp = holePolys[h];
      if (z < hp.zMin - 0.05 || z > hp.zMax + 0.05) continue;
      for (const shift of [0, Math.PI * 2, -Math.PI * 2]) {
        const tx = th + shift;
        if (tx < hp.tMin - 0.05 || tx > hp.tMax + 0.05) continue;
        if (pointInPolygon2D(tx, z, hp.poly)) return true;
      }
    }
    return false;
  }

  const triVerts = [];
  const edgeVerts = [];
  let faceCount = 0;
  let facesRendered = 0;
  let facesWithHoles = 0;
  let skippedFaces = 0;

  for (const [, ent] of entities) {
    if (ent.type !== 'ADVANCED_FACE') continue;
    faceCount++;
    const parts = splitTopArgs(ent.args);
    const boundRefs = parseStepRefs(parts[1] || '');
    const surfRef = parseStepRefs(parts[2] || '')[0];
    const sameSense = (parts[3] || '.T.').includes('.T.');
    if (boundRefs.length === 0) { skippedFaces++; continue; }

    const surf = surfRef ? getSurfaceInfo(surfRef) : null;
    const loops = [];
    for (let bi = 0; bi < boundRefs.length; bi++) {
      const b = entities.get(boundRefs[bi]);
      if (!b) continue;
      const bRefs = parseStepRefs(b.args);
      const loopId = bRefs[0];
      if (!loopId) continue;
      const pts = extractLoop(loopId);
      if (pts.length < 3) continue;
      // Add boundary edges for crisp CAD outline
      for (let k = 0; k < pts.length; k++) {
        const a = pts[k];
        const c = pts[(k + 1) % pts.length];
        edgeVerts.push(a[0], a[1], a[2], 0.22, 0.95, 0.98, c[0], c[1], c[2], 0.22, 0.95, 0.98);
      }
      loops.push({ isOuter: b.type === 'FACE_OUTER_BOUND', pts });
    }
    if (loops.length === 0) { skippedFaces++; continue; }
    if (loops.length > 1) facesWithHoles++;

    const beforeTris = triVerts.length;
    const isRevolved = surf && surf.pl && (
      surf.type === 'CYLINDRICAL_SURFACE' ||
      surf.type === 'CONICAL_SURFACE' ||
      surf.type === 'TOROIDAL_SURFACE' ||
      surf.type === 'DEGENERATE_TOROIDAL_SURFACE' ||
      surf.type === 'SPHERICAL_SURFACE'
    );

    if (isRevolved) {
      const pl = surf.pl;
      const cylLoops = loops.map((lp) => ({ ...lp, info: unwrapThetaLoop(pl, lp.pts) }));

      // Compute exact analytical cone slope r(z) = r0 + slope * z by checking +tan vs -tan residual
      let activeConeR = null;
      if (surf.type === 'CONICAL_SURFACE') {
        const tMag = Math.tan(surf.semiAngleRad || 0);
        let errPos = 0, errNeg = 0;
        let sumZ = 0, sumR = 0, sumZZ = 0, sumZR = 0, cnt = 0;
        for (const cl of cylLoops) {
          for (const u of cl.info.uv) {
            errPos += Math.abs(u.r - (surf.radius + u.z * tMag));
            errNeg += Math.abs(u.r - (surf.radius - u.z * tMag));
            sumZ += u.z; sumR += u.r; sumZZ += u.z * u.z; sumZR += u.z * u.r; cnt++;
          }
        }
        const denom = cnt * sumZZ - sumZ * sumZ;
        if (cnt > 2 && Math.abs(denom) > 1e-4) {
          const slopeFit = (cnt * sumZR - sumZ * sumR) / denom;
          const r0Fit = (sumR - slopeFit * sumZ) / cnt;
          const useAnalyticPos = errPos / cnt < 0.25;
          const useAnalyticNeg = errNeg / cnt < 0.25;
          if (useAnalyticPos && errPos <= errNeg) {
            surf.coneSlope = tMag;
            activeConeR = (z) => Math.max(0.01, surf.radius + z * tMag);
          } else if (useAnalyticNeg) {
            surf.coneSlope = -tMag;
            activeConeR = (z) => Math.max(0.01, surf.radius - z * tMag);
          } else {
            surf.coneSlope = slopeFit;
            activeConeR = (z) => Math.max(0.01, r0Fit + z * slopeFit);
          }
        } else {
          surf.coneSlope = errPos <= errNeg ? tMag : -tMag;
          activeConeR = (z) => Math.max(0.01, surf.radius + z * surf.coneSlope);
        }
      }

      // Check for clean 2-ring band (e.g. cylinder, cone, torus, sphere belt between 2 full circles)
      if (cylLoops.length === 2) {
        const zSpan0 = cylLoops[0].info.zMax - cylLoops[0].info.zMin;
        const zSpan1 = cylLoops[1].info.zMax - cylLoops[1].info.zMin;
        const isRing0 = cylLoops[0].info.tSpan > Math.PI * 1.4 && zSpan0 < 0.5;
        const isRing1 = cylLoops[1].info.tSpan > Math.PI * 1.4 && zSpan1 < 0.5;
        if (isRing0 && isRing1) {
          stitchTwoRings(cylLoops[0].pts, cylLoops[1].pts, surf, pl.z, sameSense);
        }
      }

      // Full-360° cylinder/cone with holes (e.g. #9170 63 bounds, #125761 22 bounds, #23807 18 bounds, #123093 8 bounds!)
      if (
        triVerts.length === beforeTris &&
        (surf.type === 'CYLINDRICAL_SURFACE' || surf.type === 'CONICAL_SURFACE') &&
        cylLoops.length >= 2
      ) {
        let zMinAll = Infinity, zMaxAll = -Infinity;
        let maxTSpan = 0;
        let maxR = 0;
        let outerLoopCandidate = null;
        let outerLoopArea = 0;
        for (const cl of cylLoops) {
          if (cl.info.zMin < zMinAll) zMinAll = cl.info.zMin;
          if (cl.info.zMax > zMaxAll) zMaxAll = cl.info.zMax;
          if (cl.info.tSpan > maxTSpan) maxTSpan = cl.info.tSpan;
          if (cl.info.rMean > maxR) maxR = cl.info.rMean;
          const a = Math.abs(polygonSignedArea2D(cl.info.uv.map((u) => [u.theta * Math.max(cl.info.rMean, 1), u.z])));
          if (a > outerLoopArea) {
            outerLoopArea = a;
            outerLoopCandidate = cl;
          }
        }
        const dzAll = zMaxAll - zMinAll;
        const rScale = Math.max(surf.radius > 1e-4 ? surf.radius : maxR, 1.0);
        const evalSurfPt = (th, z) => {
          const r = surf.type === 'CYLINDRICAL_SURFACE'
            ? (surf.radius > 1e-4 ? surf.radius : maxR)
            : activeConeR(z);
          const ct = Math.cos(th), st = Math.sin(th);
          return [
            pl.o[0] + pl.z[0] * z + (pl.x[0] * ct + pl.y[0] * st) * r,
            pl.o[1] + pl.z[1] * z + (pl.x[1] * ct + pl.y[1] * st) * r,
            pl.o[2] + pl.z[2] * z + (pl.x[2] * ct + pl.y[2] * st) * r,
          ];
        };

        // Strategy 1: If there is NO spanning full-360° ring loop, NO loop contains another loop
        // (i.e. all bounds are disjoint cutouts punched out of a closed 360° cylinder like #123093 & #125761!),
        // look for an empty meridian angle θ_seam not crossed by any hole loop. When found, unwrap into
        // a clean [θ_seam, θ_seam + 2π] × [zMin, zMax] rectangle and do EXACT UV Eberly hole bridging!
        const hasFullRing = cylLoops.some((cl) => cl.info.tSpan > Math.PI * 1.45 && (cl.info.zMax - cl.info.zMin) < 0.5);
        const hasBigOuter = outerLoopCandidate && outerLoopCandidate.info.tSpan > Math.PI * 1.35 && (outerLoopCandidate.info.zMax - outerLoopCandidate.info.zMin) > dzAll * 0.5;
        let hasContainingLoop = false;
        if (outerLoopCandidate && cylLoops.length >= 2) {
          const oPoly = outerLoopCandidate.info.uv.map((u) => [u.theta, u.z]);
          const oMid = (outerLoopCandidate.info.tMin + outerLoopCandidate.info.tMax) * 0.5;
          for (const cl of cylLoops) {
            if (cl === outerLoopCandidate || cl.info.uv.length === 0) continue;
            const p0 = cl.info.uv[0];
            const cMid = (cl.info.tMin + cl.info.tMax) * 0.5;
            let shift = 0;
            while (cMid + shift < oMid - Math.PI) shift += Math.PI * 2;
            while (cMid + shift > oMid + Math.PI) shift -= Math.PI * 2;
            if (pointInPolygon2D(p0.theta + shift, p0.z, oPoly)) {
              hasContainingLoop = true;
              break;
            }
          }
        }
        let usedExactUvCylinder = false;

        if (dzAll > 0.1 && !hasFullRing && !hasBigOuter && !hasContainingLoop && cylLoops.length >= 3) {
          // Collect occupied [tMin, tMax] intervals modulo 2π across all hole loops
          const intervals = [];
          for (const cl of cylLoops) {
            if (cl.info.tSpan >= Math.PI * 1.95) { intervals.length = 0; break; }
            let a = ((cl.info.tMin % (Math.PI * 2)) + Math.PI * 2) % (Math.PI * 2);
            let b = a + cl.info.tSpan;
            if (b <= Math.PI * 2) {
              intervals.push([a, b]);
            } else {
              intervals.push([a, Math.PI * 2]);
              intervals.push([0, b - Math.PI * 2]);
            }
          }
          if (intervals.length > 0) {
            intervals.sort((u, v) => u[0] - v[0]);
            const merged = [intervals[0].slice()];
            for (let i = 1; i < intervals.length; i++) {
              const last = merged[merged.length - 1];
              if (intervals[i][0] <= last[1]) last[1] = Math.max(last[1], intervals[i][1]);
              else merged.push(intervals[i].slice());
            }
            let bestGap = 0;
            let seamTheta = null;
            for (let i = 0; i < merged.length; i++) {
              const curEnd = merged[i][1];
              const nextStart = i + 1 < merged.length ? merged[i + 1][0] : merged[0][0] + Math.PI * 2;
              const gap = nextStart - curEnd;
              if (gap > bestGap) {
                bestGap = gap;
                seamTheta = curEnd + gap * 0.5;
              }
            }
            if (seamTheta !== null && bestGap > 0.01) {
              const tStart = seamTheta;
              const tEnd = seamTheta + Math.PI * 2;
              const nEdge = 36;
              const outer2d = [];
              const outer3d = [];
              for (let k = 0; k < nEdge; k++) {
                const th = tStart + (k / nEdge) * Math.PI * 2;
                outer2d.push([th * rScale, zMinAll]);
                outer3d.push(evalSurfPt(th, zMinAll));
              }
              outer2d.push([tEnd * rScale, zMinAll]);
              outer3d.push(evalSurfPt(tEnd, zMinAll));
              for (let k = 1; k < 4; k++) {
                const z = zMinAll + (k / 4) * dzAll;
                outer2d.push([tEnd * rScale, z]);
                outer3d.push(evalSurfPt(tEnd, z));
              }
              for (let k = 0; k < nEdge; k++) {
                const th = tEnd - (k / nEdge) * Math.PI * 2;
                outer2d.push([th * rScale, zMaxAll]);
                outer3d.push(evalSurfPt(th, zMaxAll));
              }
              outer2d.push([tStart * rScale, zMaxAll]);
              outer3d.push(evalSurfPt(tStart, zMaxAll));
              for (let k = 1; k < 4; k++) {
                const z = zMaxAll - (k / 4) * dzAll;
                outer2d.push([tStart * rScale, z]);
                outer3d.push(evalSurfPt(tStart, z));
              }
              const holes = [];
              for (const cl of cylLoops) {
                const tMean = (cl.info.tMin + cl.info.tMax) * 0.5;
                let shift = 0;
                while (tMean + shift < tStart) shift += Math.PI * 2;
                while (tMean + shift > tEnd) shift -= Math.PI * 2;
                const h2d = cl.info.uv.map((u) => [(u.theta + shift) * rScale, u.z]);
                const h3d = cl.info.uv.map((u) => evalSurfPt(u.theta + shift, u.z));
                holes.push({ pts2d: h2d, pts3d: h3d });
              }
              const mergedPoly = bridgeHolesEberly(outer2d, outer3d, holes);
              const tris = earClipPolygon2D(mergedPoly.pts2d, { allowFanFallback: false });
              if (tris.length > 0) {
                // Subdivide long circumferential triangle edges onto exact cylinder/cone radius
                const emitCurvedTri = (a2, b2, c2, depth) => {
                  const da = Math.abs(a2[0] - b2[0]) / rScale;
                  const db = Math.abs(b2[0] - c2[0]) / rScale;
                  const dc = Math.abs(c2[0] - a2[0]) / rScale;
                  const mx = Math.max(da, db, dc);
                  if (depth < 3 && mx > 0.35) {
                    if (da >= db && da >= dc) {
                      const m2 = [(a2[0] + b2[0]) * 0.5, (a2[1] + b2[1]) * 0.5];
                      emitCurvedTri(a2, m2, c2, depth + 1);
                      emitCurvedTri(m2, b2, c2, depth + 1);
                    } else if (db >= dc) {
                      const m2 = [(b2[0] + c2[0]) * 0.5, (b2[1] + c2[1]) * 0.5];
                      emitCurvedTri(a2, b2, m2, depth + 1);
                      emitCurvedTri(a2, m2, c2, depth + 1);
                    } else {
                      const m2 = [(c2[0] + a2[0]) * 0.5, (c2[1] + a2[1]) * 0.5];
                      emitCurvedTri(a2, b2, m2, depth + 1);
                      emitCurvedTri(m2, b2, c2, depth + 1);
                    }
                    return;
                  }
                  const pa = evalSurfPt(a2[0] / rScale, a2[1]);
                  const pb = evalSurfPt(b2[0] / rScale, b2[1]);
                  const pc = evalSurfPt(c2[0] / rScale, c2[1]);
                  pushOrientedTri(pa, pb, pc, surf, pl.z, sameSense);
                };
                for (let t = 0; t < tris.length; t++) {
                  const [ia, ib, ic] = tris[t];
                  emitCurvedTri(mergedPoly.pts2d[ia], mergedPoly.pts2d[ib], mergedPoly.pts2d[ic], 0);
                }
                usedExactUvCylinder = true;
              }
            }
          }
        }

        // Strategy 2: Fine adaptive trimmed UV grid for full rings / big spanning cones (#9170, #23807)
        // Trims against BOTH inner hole loops AND the spanning outer loop's modulo-2π vertical scanline intervals
        // so cutouts carved directly into the outer seam loop (e.g. bay 90° top/bottom X-truss!) stay 100% OPEN!
        if (!usedExactUvCylinder && dzAll > 0.1 && (maxTSpan > Math.PI * 1.35 || cylLoops.length >= 4)) {
          const holePolys = [];
          const outerTrimSegs = [];
          for (const cl of cylLoops) {
            if (cl.info.tSpan < Math.PI * 1.35 && cl.info.uv.length >= 3) {
              holePolys.push({
                poly: cl.info.uv.map((u) => [u.theta, u.z]),
                tMin: cl.info.tMin,
                tMax: cl.info.tMax,
                zMin: cl.info.zMin,
                zMax: cl.info.zMax,
              });
            } else if (cl.info.uv.length >= 4 && (cl.info.zMax - cl.info.zMin) > dzAll * 0.5) {
              // Build half-open modulo-2π segments from spanning outer boundary loop
              const pts = cl.pts;
              for (let i = 0; i < pts.length; i++) {
                const c0 = toCylUV(pl, pts[i]);
                const c1 = toCylUV(pl, pts[(i + 1) % pts.length]);
                let dt = c1.theta - c0.theta;
                while (dt > Math.PI) dt -= Math.PI * 2;
                while (dt < -Math.PI) dt += Math.PI * 2;
                if (Math.abs(dt) < 1e-7) continue;
                outerTrimSegs.push([c0.theta, c0.z, c0.theta + dt, c1.z]);
              }
            }
          }
          const isInsideOuterScanline = (tm, zm) => {
            if (outerTrimSegs.length === 0) return true;
            const zs = [];
            for (let si = 0; si < outerTrimSegs.length; si++) {
              const [a, za, b, zb] = outerTrimSegs[si];
              const lo = a < b ? a : b;
              const hi = a < b ? b : a;
              for (const shift of [0, Math.PI * 2, -Math.PI * 2]) {
                const ts = tm + shift;
                if (ts >= lo && ts < hi) {
                  zs.push(za + ((ts - a) / (b - a)) * (zb - za));
                  break;
                }
              }
            }
            if (zs.length < 2) return false;
            zs.sort((u, v) => u - v);
            for (let m = 0; m + 1 < zs.length; m += 2) {
              if (zm >= zs[m] && zm <= zs[m + 1]) return true;
            }
            return false;
          };
          const nTh = Math.min(192, Math.max(48, holePolys.length > 20 ? 192 : (holePolys.length > 0 ? 128 : 48)));
          const nZ = Math.min(72, Math.max(6, holePolys.length > 20 ? 72 : (holePolys.length > 0 ? Math.ceil(dzAll / 2.0) : 8)));
          for (let iz = 0; iz < nZ; iz++) {
            const z0 = zMinAll + (iz / nZ) * dzAll;
            const z1 = zMinAll + ((iz + 1) / nZ) * dzAll;
            const zm = (z0 + z1) * 0.5;
            for (let it = 0; it < nTh; it++) {
              const t0 = -Math.PI + (it / nTh) * Math.PI * 2;
              const t1 = -Math.PI + ((it + 1) / nTh) * Math.PI * 2;
              const tm = (t0 + t1) * 0.5;
              if (outerTrimSegs.length > 0 && !isInsideOuterScanline(tm, zm)) continue;
              if (holePolys.length > 0 && isPointInAnyWrappedHole(tm, zm, holePolys)) continue;
              const p00 = evalSurfPt(t0, z0);
              const p10 = evalSurfPt(t1, z0);
              const p11 = evalSurfPt(t1, z1);
              const p01 = evalSurfPt(t0, z1);
              pushOrientedTri(p00, p10, p11, surf, pl.z, sameSense);
              pushOrientedTri(p00, p11, p01, surf, pl.z, sameSense);
            }
          }
        }
      }

      // Single-loop OR multi-loop cylinder / cone:
      // 1) If outer loop spans >= ~350° (e.g. slit 360° band like #115746 r=85, #122007 r=62.5, #26791 45° cone!),
      //    NEVER fall through to flat planar fallback (which spans giant bore-capping discs with radial normals!).
      //    Use our exact modulo-2π meridian scanline strip emitter instead!
      // 2) Otherwise unwrap in (R*theta, z) with hole bridging and subdivide long curved edges onto evalSurfPt!
      if (triVerts.length === beforeTris && (surf.type === 'CYLINDRICAL_SURFACE' || surf.type === 'CONICAL_SURFACE')) {
        const evalSurfPtAny = (th, z) => {
          const r = surf.type === 'CYLINDRICAL_SURFACE'
            ? (surf.radius > 1e-4 ? surf.radius : cylLoops[0].info.rMean)
            : activeConeR(z);
          const ct = Math.cos(th), st = Math.sin(th);
          return [
            pl.o[0] + pl.z[0] * z + (pl.x[0] * ct + pl.y[0] * st) * r,
            pl.o[1] + pl.z[1] * z + (pl.x[1] * ct + pl.y[1] * st) * r,
            pl.o[2] + pl.z[2] * z + (pl.x[2] * ct + pl.y[2] * st) * r,
          ];
        };
        const mapped = cylLoops.map((cl) => {
          const rScale = Math.max(cl.info.rMean, 1.0);
          const pts2d = cl.info.uv.map((u) => [u.theta * rScale, u.z]);
          const area = Math.abs(polygonSignedArea2D(pts2d));
          return { isOuter: cl.isOuter, pts2d, pts3d: cl.pts, area, tSpan: cl.info.tSpan, tMin: cl.info.tMin, tMax: cl.info.tMax, rScale, uv: cl.info.uv };
        }).sort((a, b) => (b.area - a.area));
        const outer = mapped[0];
        const maxLoopSpan = Math.max(...mapped.map((m) => m.tSpan));
        if (maxLoopSpan >= Math.PI * 1.92) {
          emitMeridianScanlineBand(pl, loops, evalSurfPtAny, surf, sameSense, 128);
        } else if (outer.area > 1e-4) {
          const oMid = (outer.tMin + outer.tMax) * 0.5;
          const shiftedHoles = mapped.slice(1).map((h) => {
            const hMid = (h.tMin + h.tMax) * 0.5;
            let shift = 0;
            while (hMid + shift < oMid - Math.PI) shift += Math.PI * 2;
            while (hMid + shift > oMid + Math.PI) shift -= Math.PI * 2;
            return {
              pts2d: h.uv.map((u) => [(u.theta + shift) * outer.rScale, u.z]),
              pts3d: h.pts3d,
            };
          });
          const merged = bridgeHolesEberly(outer.pts2d, outer.pts3d, shiftedHoles);
          const tris = earClipPolygon2D(merged.pts2d, { allowFanFallback: mapped.length === 1 });
          const emitCylSubTri = (a2, b2, c2, depth) => {
            const da = Math.abs(a2[0] - b2[0]) / outer.rScale;
            const db = Math.abs(b2[0] - c2[0]) / outer.rScale;
            const dc = Math.abs(c2[0] - a2[0]) / outer.rScale;
            if (depth < 2 && Math.max(da, db, dc) > 0.35) {
              if (da >= db && da >= dc) {
                const m2 = [(a2[0] + b2[0]) * 0.5, (a2[1] + b2[1]) * 0.5];
                emitCylSubTri(a2, m2, c2, depth + 1);
                emitCylSubTri(m2, b2, c2, depth + 1);
              } else if (db >= dc) {
                const m2 = [(b2[0] + c2[0]) * 0.5, (b2[1] + c2[1]) * 0.5];
                emitCylSubTri(a2, b2, m2, depth + 1);
                emitCylSubTri(a2, m2, c2, depth + 1);
              } else {
                const m2 = [(c2[0] + a2[0]) * 0.5, (c2[1] + a2[1]) * 0.5];
                emitCylSubTri(a2, b2, m2, depth + 1);
                emitCylSubTri(m2, b2, c2, depth + 1);
              }
              return;
            }
            pushOrientedTri(
              evalSurfPtAny(a2[0] / outer.rScale, a2[1]),
              evalSurfPtAny(b2[0] / outer.rScale, b2[1]),
              evalSurfPtAny(c2[0] / outer.rScale, c2[1]),
              surf,
              pl.z,
              sameSense
            );
          };
          for (let t = 0; t < tris.length; t++) {
            const [ia, ib, ic] = tris[t];
            emitCylSubTri(merged.pts2d[ia], merged.pts2d[ib], merged.pts2d[ic], 0);
          }
        }
        // Final safety net: never let a full-360° cylinder/cone fall through to planar disc ear-clipping!
        if (triVerts.length === beforeTris && maxLoopSpan >= Math.PI * 1.45) {
          emitMeridianScanlineBand(pl, loops, evalSurfPtAny, surf, sameSense, 96);
        }
      }

      // TOROIDAL_SURFACE / DEGENERATE_TOROIDAL_SURFACE: true (R*theta, r*phi) UV unwrapping!
      if (
        triVerts.length === beforeTris &&
        (surf.type === 'TOROIDAL_SURFACE' || surf.type === 'DEGENERATE_TOROIDAL_SURFACE') &&
        surf.radius > 1e-4 && surf.minorRadius > 1e-4
      ) {
        const majorR = surf.radius;
        const minorR = surf.minorRadius;
        const unwrapTorusLoop = (pts) => {
          const uv = [];
          let prevT = null, prevP = null;
          let tMin = Infinity, tMax = -Infinity, pMin = Infinity, pMax = -Infinity;
          for (let i = 0; i < pts.length; i++) {
            const c = toCylUV(pl, pts[i]);
            let t = c.theta;
            let phi = Math.atan2(c.z, c.r - majorR);
            if (prevT !== null) {
              let dt = t - prevT;
              while (dt > Math.PI) dt -= Math.PI * 2;
              while (dt < -Math.PI) dt += Math.PI * 2;
              t = prevT + dt;
              let dp = phi - prevP;
              while (dp > Math.PI) dp -= Math.PI * 2;
              while (dp < -Math.PI) dp += Math.PI * 2;
              phi = prevP + dp;
            }
            prevT = t; prevP = phi;
            if (t < tMin) tMin = t; if (t > tMax) tMax = t;
            if (phi < pMin) pMin = phi; if (phi > pMax) pMax = phi;
            uv.push([t * majorR, phi * minorR]);
          }
          return { uv, tSpan: tMax - tMin, pSpan: pMax - pMin };
        };
        const tLoops = loops.map((lp) => {
          const u = unwrapTorusLoop(lp.pts);
          return { isOuter: lp.isOuter, pts2d: u.uv, pts3d: lp.pts, area: Math.abs(polygonSignedArea2D(u.uv)), tSpan: u.tSpan, pSpan: u.pSpan };
        }).sort((a, b) => b.area - a.area);
        const outer = tLoops[0];
        if (outer && outer.tSpan >= Math.PI * 1.92 && outer.pSpan < Math.PI * 1.98) {
          // Full-360° torus slit ring (e.g. #114812): pick inner vs outer branch accurately from loop radii!
          let rSum = 0, rCnt = 0;
          for (const lp of loops) for (const p of lp.pts) {
            rSum += toCylUV(pl, p).r;
            rCnt++;
          }
          const isInnerTorus = rCnt > 0 && (rSum / rCnt) < majorR;
          const evalTorusPt = (th, z) => {
            const dz = clamp(z, -minorR, minorR);
            const phi = Math.asin(clamp(dz / minorR, -1, 1));
            const r = isInnerTorus ? (majorR - minorR * Math.cos(phi)) : (majorR + minorR * Math.cos(phi));
            const ct = Math.cos(th), st = Math.sin(th);
            return [
              pl.o[0] + pl.z[0] * z + (pl.x[0] * ct + pl.y[0] * st) * r,
              pl.o[1] + pl.z[1] * z + (pl.x[1] * ct + pl.y[1] * st) * r,
              pl.o[2] + pl.z[2] * z + (pl.x[2] * ct + pl.y[2] * st) * r,
            ];
          };
          emitMeridianScanlineBand(pl, loops, evalTorusPt, surf, sameSense, 96);
        } else if (outer && outer.tSpan < Math.PI * 1.98 && outer.pSpan < Math.PI * 1.98 && outer.area > 1e-5) {
          const merged = bridgeHolesEberly(outer.pts2d, outer.pts3d, tLoops.slice(1));
          const tris = earClipPolygon2D(merged.pts2d, { allowFanFallback: tLoops.length === 1 });
          const baseN = computeNewellNormal(outer.pts3d) || pl.z;
          for (let t = 0; t < tris.length; t++) {
            const [ia, ib, ic] = tris[t];
            pushOrientedTri(merged.pts3d[ia], merged.pts3d[ib], merged.pts3d[ic], surf, baseN, sameSense);
          }
        }
      }

      // SPHERICAL_SURFACE: azimuthal equidistant tangent projection centered on loop centroid direction!
      if (triVerts.length === beforeTris && surf.type === 'SPHERICAL_SURFACE') {
        let avgDir = [0, 0, 0];
        for (const p of loops[0].pts) {
          const d = v3Sub(p, pl.o);
          avgDir = v3Add(avgDir, d);
        }
        const nCenter = v3Len(avgDir) > 1e-6 ? v3Norm(avgDir) : pl.z;
        const ref = Math.abs(nCenter[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
        const su = v3Norm(v3Cross(ref, nCenter));
        const sv = v3Cross(nCenter, su);
        const projSphere = (pts) => pts.map((p) => {
          const dir = v3Norm(v3Sub(p, pl.o));
          const cosA = clamp(v3Dot(dir, nCenter), -1, 1);
          const ang = Math.acos(cosA);
          const denom = Math.sqrt(Math.max(1 - cosA * cosA, 1e-12));
          const k = ang < 1e-5 ? 1 : (ang / denom);
          return [v3Dot(dir, su) * k, v3Dot(dir, sv) * k];
        });
        const sLoops = loops.map((lp) => {
          const pts2d = projSphere(lp.pts);
          return { isOuter: lp.isOuter, pts2d, pts3d: lp.pts, area: Math.abs(polygonSignedArea2D(pts2d)) };
        }).sort((a, b) => b.area - a.area);
        const outer = sLoops[0];
        if (outer && outer.area > 1e-8) {
          const merged = bridgeHolesEberly(outer.pts2d, outer.pts3d, sLoops.slice(1));
          const tris = earClipPolygon2D(merged.pts2d, { allowFanFallback: sLoops.length === 1 });
          for (let t = 0; t < tris.length; t++) {
            const [ia, ib, ic] = tris[t];
            pushOrientedTri(merged.pts3d[ia], merged.pts3d[ib], merged.pts3d[ic], surf, nCenter, sameSense);
          }
        }
      }
    }

    // Exact parametric UV tessellation for B_SPLINE_SURFACE_WITH_KNOTS (fixes all 26 internal helical
    // spline tooth flanks AND all 776 freeform/swept B-spline faces with exact dP/du × dP/dv normals!)
    if (triVerts.length === beforeTris && surf?.type === 'B_SPLINE_SURFACE_WITH_KNOTS' && surf.bspline) {
      const bs = surf.bspline;
      const gNu = Math.min(16, Math.max(6, bs.nu));
      const gNv = Math.min(8, Math.max(4, bs.nv));
      const us = new Array(gNu);
      const vs = new Array(gNv);
      const ptsGrid = new Array(gNu * gNv);
      for (let i = 0; i < gNu; i++) us[i] = bs.uMin + (i / (gNu - 1)) * (bs.uMax - bs.uMin);
      for (let j = 0; j < gNv; j++) vs[j] = bs.vMin + (j / (gNv - 1)) * (bs.vMax - bs.vMin);
      for (let i = 0; i < gNu; i++) {
        for (let j = 0; j < gNv; j++) {
          ptsGrid[i * gNv + j] = evalBSplineSurface(bs, us[i], vs[j]);
        }
      }
      const grid = { gNu, gNv, us, vs, pts: ptsGrid };
      const uSpanAll = bs.uMax - bs.uMin;
      const vSpanAll = bs.vMax - bs.vMin;
      const uvLoops = loops.map((lp) => {
        const uvPts = lp.pts.map((p) => projectPointToBSplineUV(bs, p, grid));
        const norm2d = uvPts.map((q) => [(q[0] - bs.uMin) / uSpanAll, (q[1] - bs.vMin) / vSpanAll]);
        const area = Math.abs(polygonSignedArea2D(norm2d));
        return { isOuter: lp.isOuter, uvPts, pts2d: norm2d, pts3d: lp.pts, area };
      }).sort((a, b) => b.area - a.area);
      const outer = uvLoops[0];
      if (outer && outer.area > 1e-6) {
        const holes = uvLoops.slice(1).filter((h) => h.area > 1e-7);
        const merged = holes.length > 0
          ? bridgeHolesEberly(outer.pts2d, outer.pts3d, holes)
          : { pts2d: outer.pts2d, pts3d: outer.pts3d };
        const tris = earClipPolygon2D(merged.pts2d, { allowFanFallback: holes.length === 0 });
        const pushBSplineTri = (ua, va, ub, vb, uc, vc) => {
          const pa = evalBSplineSurface(bs, ua, va);
          const pb = evalBSplineSurface(bs, ub, vb);
          const pc = evalBSplineSurface(bs, uc, vc);
          const gx = (pb[1] - pa[1]) * (pc[2] - pa[2]) - (pb[2] - pa[2]) * (pc[1] - pa[1]);
          const gy = (pb[2] - pa[2]) * (pc[0] - pa[0]) - (pb[0] - pa[0]) * (pc[2] - pa[2]);
          const gz = (pb[0] - pa[0]) * (pc[1] - pa[1]) - (pb[1] - pa[1]) * (pc[0] - pa[0]);
          const gl2 = gx * gx + gy * gy + gz * gz;
          if (gl2 < 1e-14) return;
          const fbN = v3Norm([gx, gy, gz]);
          let na = evalBSplineSurfaceNormal(bs, ua, va, fbN);
          let nb = evalBSplineSurfaceNormal(bs, ub, vb, fbN);
          let nc = evalBSplineSurfaceNormal(bs, uc, vc, fbN);
          if (!sameSense) {
            na = [-na[0], -na[1], -na[2]];
            nb = [-nb[0], -nb[1], -nb[2]];
            nc = [-nc[0], -nc[1], -nc[2]];
          }
          let p1 = pb, p2 = pc, n1 = nb, n2 = nc;
          if (gx * na[0] + gy * na[1] + gz * na[2] < 0) {
            p1 = pc; p2 = pb; n1 = nc; n2 = nb;
          }
          triVerts.push(
            pa[0], pa[1], pa[2], na[0], na[1], na[2], 0.66, 0.72, 0.79,
            p1[0], p1[1], p1[2], n1[0], n1[1], n1[2], 0.66, 0.72, 0.79,
            p2[0], p2[1], p2[2], n2[0], n2[1], n2[2], 0.66, 0.72, 0.79
          );
        };
        const emitBSplineSubTri = (a2, b2, c2, depth) => {
          const ua = bs.uMin + a2[0] * uSpanAll, va = bs.vMin + a2[1] * vSpanAll;
          const ub = bs.uMin + b2[0] * uSpanAll, vb = bs.vMin + b2[1] * vSpanAll;
          const uc = bs.uMin + c2[0] * uSpanAll, vc = bs.vMin + c2[1] * vSpanAll;
          const e01 = Math.hypot(a2[0] - b2[0], a2[1] - b2[1]);
          const e12 = Math.hypot(b2[0] - c2[0], b2[1] - c2[1]);
          const e20 = Math.hypot(c2[0] - a2[0], c2[1] - a2[1]);
          const mx = Math.max(e01, e12, e20);
          if (depth < 2 && mx > 0.30) {
            if (e01 >= e12 && e01 >= e20) {
              const m2 = [(a2[0] + b2[0]) * 0.5, (a2[1] + b2[1]) * 0.5];
              emitBSplineSubTri(a2, m2, c2, depth + 1);
              emitBSplineSubTri(m2, b2, c2, depth + 1);
            } else if (e12 >= e20) {
              const m2 = [(b2[0] + c2[0]) * 0.5, (b2[1] + c2[1]) * 0.5];
              emitBSplineSubTri(a2, b2, m2, depth + 1);
              emitBSplineSubTri(a2, m2, c2, depth + 1);
            } else {
              const m2 = [(c2[0] + a2[0]) * 0.5, (c2[1] + a2[1]) * 0.5];
              emitBSplineSubTri(a2, b2, m2, depth + 1);
              emitBSplineSubTri(m2, b2, c2, depth + 1);
            }
            return;
          }
          pushBSplineTri(ua, va, ub, vb, uc, vc);
        };
        for (let t = 0; t < tris.length; t++) {
          const [ia, ib, ic] = tris[t];
          emitBSplineSubTri(merged.pts2d[ia], merged.pts2d[ib], merged.pts2d[ic], 0);
        }
      }
    }

    // General path: PLANE, fallback patches
    if (triVerts.length === beforeTris) {
      // Measure every loop area on best-fit plane so we ALWAYS pick the true outer boundary
      let refBaseN = null;
      if (surf?.type === 'PLANE' && surf.pl) {
        refBaseN = sameSense ? surf.pl.z : [-surf.pl.z[0], -surf.pl.z[1], -surf.pl.z[2]];
      } else {
        // Use loop with largest 3D bounding diagonal to estimate plane normal
        let bestDiag = -1;
        let bestPts = loops[0].pts;
        for (const lp of loops) {
          let x0 = Infinity, y0 = Infinity, z0 = Infinity, x1 = -Infinity, y1 = -Infinity, z1 = -Infinity;
          for (const p of lp.pts) {
            if (p[0] < x0) x0 = p[0]; if (p[0] > x1) x1 = p[0];
            if (p[1] < y0) y0 = p[1]; if (p[1] > y1) y1 = p[1];
            if (p[2] < z0) z0 = p[2]; if (p[2] > z1) z1 = p[2];
          }
          const d = Math.hypot(x1 - x0, y1 - y0, z1 - z0);
          if (d > bestDiag) { bestDiag = d; bestPts = lp.pts; }
        }
        refBaseN = computeNewellNormal(bestPts) || [0, 0, 1];
      }

      const ref = Math.abs(refBaseN[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0];
      const u = v3Norm(v3Cross(ref, refBaseN));
      const v = v3Cross(refBaseN, u);
      const o = loops[0].pts[0];
      const projected = loops.map((lp) => {
        const pts2d = lp.pts.map((p) => {
          const d = v3Sub(p, o);
          return [v3Dot(d, u), v3Dot(d, v)];
        });
        const area = Math.abs(polygonSignedArea2D(pts2d));
        return { isOuter: lp.isOuter, pts2d, pts3d: lp.pts, area };
      }).sort((a, b) => {
        if (a.isOuter !== b.isOuter && Math.abs(b.area - a.area) < a.area * 0.25) {
          return a.isOuter ? -1 : 1;
        }
        return b.area - a.area;
      });

      const outer = projected[0];
      const holes = projected.slice(1).filter((h) => h.area > 1e-6);
      const merged = holes.length > 0
        ? bridgeHolesEberly(outer.pts2d, outer.pts3d, holes)
        : { pts2d: outer.pts2d, pts3d: outer.pts3d };
      const tris = earClipPolygon2D(merged.pts2d);
      for (let t = 0; t < tris.length; t++) {
        const [ia, ib, ic] = tris[t];
        pushOrientedTri(merged.pts3d[ia], merged.pts3d[ib], merged.pts3d[ic], surf, refBaseN, sameSense);
      }
    }

    if (triVerts.length > beforeTris) facesRendered++;
    else skippedFaces++;
  }

  const triData = new Float32Array(triVerts);
  const edgeData = new Float32Array(edgeVerts);
  return {
    triData,
    triCount: Math.floor(triData.length / 27),
    edgeData,
    edgeCount: Math.floor(edgeData.length / 12),
    bbox: computeTriBufferBounds(triData),
    volCm3: computeTriBufferVolumeCm3(triData),
    faceCount,
    facesRendered,
    facesWithHoles,
    skippedFaces,
    engine: 'js-fallback',
  };
}

/* ============================================================================
 * 2b. Zero-Import Pure-Blood SolidCore WASM STEP Tessellator (DTES v1 ABI)
 * ========================================================================== */

export const DTES_MAGIC = 0x53455444; // "DTES" little-endian u32
export const DTES_VERSION = 1;
export const DTES_HEADER_BYTES = 32;
export const DTES_TRAILER_BYTES = 36;

/** @type {{ module: WebAssembly.Module | null, instance: WebAssembly.Instance | null, url: string | null }} */
const _solidcoreWasmState = { module: null, instance: null, url: null };
let _solidcoreTextEncoder = null;

function _ensureSolidcoreEncoder() {
  if (!_solidcoreTextEncoder) _solidcoreTextEncoder = new TextEncoder();
  return _solidcoreTextEncoder;
}

/**
 * Decode a zero-copy little-endian `DTES` v1 binary buffer returned by
 * `d2cnc_solidcore_step.wasm::tessellate_step_bin` into ClearNC Studio's
 * renderable mesh format (plus `faceRanges` & `triFaceIds` for Target STEP -> Code linking).
 */
export function parseDtesV1Binary(
  buffer,
  {
    faceColor = [0.66, 0.72, 0.79],
    edgeColor = [0.06, 0.09, 0.14],
  } = {}
) {
  const bytes = buffer instanceof Uint8Array
    ? buffer
    : buffer instanceof ArrayBuffer
      ? new Uint8Array(buffer)
      : ArrayBuffer.isView(buffer)
        ? new Uint8Array(buffer.buffer, buffer.byteOffset, buffer.byteLength)
        : null;
  if (!bytes || bytes.byteLength < DTES_HEADER_BYTES + DTES_TRAILER_BYTES) {
    throw new Error('DTES v1 buffer too short');
  }
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const magic = view.getUint32(0, true);
  if (magic !== DTES_MAGIC) {
    throw new Error(`Invalid DTES magic 0x${magic.toString(16)}`);
  }
  const version = view.getUint32(4, true);
  if (version !== DTES_VERSION) {
    throw new Error(`Unsupported DTES version ${version}`);
  }
  const flags = view.getUint32(8, true);
  const bodyCount = view.getUint32(12, true);
  const vertCount = view.getUint32(16, true);
  const triCount = view.getUint32(20, true);
  const edgeVertCount = view.getUint32(24, true);
  const faceRangeCount = view.getUint32(28, true);

  let off = DTES_HEADER_BYTES;
  const posLen = vertCount * 3;
  const idxLen = triCount * 3;
  const edgeLen = edgeVertCount * 3;
  const rangeLen = faceRangeCount * 3;
  const expectedBytes = off + (posLen + posLen + idxLen + edgeLen + rangeLen) * 4 + DTES_TRAILER_BYTES;
  if (bytes.byteLength < expectedBytes) {
    throw new Error(`DTES v1 buffer truncated: got ${bytes.byteLength} bytes, expected ${expectedBytes}`);
  }

  // Copy into aligned typed views when byteOffset isn't 4-byte aligned
  const readF32 = (count) => {
    const byteLen = count * 4;
    if (((bytes.byteOffset + off) & 3) === 0) {
      const arr = new Float32Array(bytes.buffer, bytes.byteOffset + off, count);
      off += byteLen;
      return arr;
    }
    const copy = bytes.slice(off, off + byteLen);
    off += byteLen;
    return new Float32Array(copy.buffer);
  };
  const readU32 = (count) => {
    const byteLen = count * 4;
    if (((bytes.byteOffset + off) & 3) === 0) {
      const arr = new Uint32Array(bytes.buffer, bytes.byteOffset + off, count);
      off += byteLen;
      return arr;
    }
    const copy = bytes.slice(off, off + byteLen);
    off += byteLen;
    return new Uint32Array(copy.buffer);
  };

  const pos = readF32(posLen);
  const norm = readF32(posLen);
  const idx = readU32(idxLen);
  const edgePos = readF32(edgeLen);
  const faceRangesRaw = readU32(rangeLen);

  const bboxMin = [view.getFloat32(off, true), view.getFloat32(off + 4, true), view.getFloat32(off + 8, true)];
  const bboxMax = [view.getFloat32(off + 12, true), view.getFloat32(off + 16, true), view.getFloat32(off + 20, true)];
  const volCm3 = view.getFloat32(off + 24, true);
  const openEdges = view.getUint32(off + 28, true);
  const invertedTris = view.getUint32(off + 32, true);

  // Build interleaved [x,y,z, nx,ny,nz, r,g,b] triangle buffer (stride 9) matching ClearNC WebGL shaders.
  // Use crisp flat geometric face normals so Target CAD shares the exact matte machined look of ClearNC's solid.
  const [fr, fg, fb] = faceColor;
  const triData = new Float32Array(triCount * 27);
  for (let t = 0; t < triCount; t++) {
    const i0 = idx[t * 3] * 3;
    const i1 = idx[t * 3 + 1] * 3;
    const i2 = idx[t * 3 + 2] * 3;
    const x0 = pos[i0], y0 = pos[i0 + 1], z0 = pos[i0 + 2];
    const x1 = pos[i1], y1 = pos[i1 + 1], z1 = pos[i1 + 2];
    const x2 = pos[i2], y2 = pos[i2 + 1], z2 = pos[i2 + 2];
    const ax = x1 - x0, ay = y1 - y0, az = z1 - z0;
    const bx = x2 - x0, by = y2 - y0, bz = z2 - z0;
    const cx = ay * bz - az * by, cy = az * bx - ax * bz, cz = ax * by - ay * bx;
    const cl = Math.hypot(cx, cy, cz) || 1;
    const nx = cx / cl, ny = cy / cl, nz = cz / cl;
    const b = t * 27;
    triData[b] = x0; triData[b + 1] = y0; triData[b + 2] = z0;
    triData[b + 3] = nx; triData[b + 4] = ny; triData[b + 5] = nz;
    triData[b + 6] = fr; triData[b + 7] = fg; triData[b + 8] = fb;
    triData[b + 9] = x1; triData[b + 10] = y1; triData[b + 11] = z1;
    triData[b + 12] = nx; triData[b + 13] = ny; triData[b + 14] = nz;
    triData[b + 15] = fr; triData[b + 16] = fg; triData[b + 17] = fb;
    triData[b + 18] = x2; triData[b + 19] = y2; triData[b + 20] = z2;
    triData[b + 21] = nx; triData[b + 22] = ny; triData[b + 23] = nz;
    triData[b + 24] = fr; triData[b + 25] = fg; triData[b + 26] = fb;
  }

  // Build interleaved [x,y,z, r,g,b] edge line buffer (stride 6)
  const [er, eg, eb] = edgeColor;
  const validEdgeVerts = (edgeVertCount >> 1) << 1;
  const edgeData = new Float32Array(validEdgeVerts * 6);
  for (let v = 0; v < validEdgeVerts; v++) {
    const sb = v * 3;
    const db = v * 6;
    edgeData[db] = edgePos[sb]; edgeData[db + 1] = edgePos[sb + 1]; edgeData[db + 2] = edgePos[sb + 2];
    edgeData[db + 3] = er; edgeData[db + 4] = eg; edgeData[db + 5] = eb;
  }

  // Preserve per-face triangle ranges (`[face_id, tri_start, tri_count]`) for Target STEP -> Code linking
  const faceRanges = new Array(faceRangeCount);
  const triFaceIds = new Uint32Array(triCount);
  let nonEmptyFaces = 0;
  for (let i = 0; i < faceRangeCount; i++) {
    const faceId = faceRangesRaw[i * 3];
    const triStart = faceRangesRaw[i * 3 + 1];
    const rTriCount = faceRangesRaw[i * 3 + 2];
    faceRanges[i] = { faceId, triStart, triCount: rTriCount };
    if (rTriCount > 0) {
      nonEmptyFaces++;
      const end = Math.min(triCount, triStart + rTriCount);
      for (let t = triStart; t < end; t++) triFaceIds[t] = faceId;
    }
  }

  const size = [
    Math.max(0, bboxMax[0] - bboxMin[0]),
    Math.max(0, bboxMax[1] - bboxMin[1]),
    Math.max(0, bboxMax[2] - bboxMin[2]),
  ];
  const center = [
    (bboxMin[0] + bboxMax[0]) * 0.5,
    (bboxMin[1] + bboxMax[1]) * 0.5,
    (bboxMin[2] + bboxMax[2]) * 0.5,
  ];

  return {
    triData,
    triCount,
    edgeData,
    edgeCount: validEdgeVerts >> 1,
    faceRanges,
    triFaceIds,
    bbox: { min: bboxMin, max: bboxMax, size, center },
    volCm3: Number.isFinite(volCm3) && volCm3 >= 0 ? volCm3 : computeTriBufferVolumeCm3(triData),
    bodyCount,
    flags,
    faceCount: faceRangeCount,
    facesRendered: nonEmptyFaces,
    facesWithHoles: 0,
    skippedFaces: Math.max(0, faceRangeCount - nonEmptyFaces),
    openEdges,
    invertedTris,
    engine: 'solidcore-wasm',
  };
}

async function _ensureSolidcoreInstance({ wasmBytes = null, wasmUrl = null } = {}) {
  if (wasmBytes) {
    const bytes = wasmBytes instanceof Uint8Array ? wasmBytes : new Uint8Array(wasmBytes);
    const mod = await WebAssembly.compile(bytes);
    const inst = await WebAssembly.instantiate(mod, {});
    return { module: mod, instance: inst };
  }
  const resolvedUrl = wasmUrl || (typeof import.meta !== 'undefined' && import.meta.url
    ? new URL('./d2cnc_solidcore_step.wasm', import.meta.url).href
    : './d2cnc_solidcore_step.wasm');
  if (_solidcoreWasmState.module && _solidcoreWasmState.url === resolvedUrl) {
    if (!_solidcoreWasmState.instance) {
      _solidcoreWasmState.instance = await WebAssembly.instantiate(_solidcoreWasmState.module, {});
    }
    return _solidcoreWasmState;
  }
  const resp = await fetch(resolvedUrl);
  if (!resp.ok) throw new Error(`Failed to fetch SolidCore WASM (${resp.status})`);
  const bytes = new Uint8Array(await resp.arrayBuffer());
  const mod = await WebAssembly.compile(bytes);
  const inst = await WebAssembly.instantiate(mod, {});
  _solidcoreWasmState.module = mod;
  _solidcoreWasmState.instance = inst;
  _solidcoreWasmState.url = resolvedUrl;
  return _solidcoreWasmState;
}

/**
 * Tessellate a STEP file using our zero-import Pure-Blood `d2cnc_solidcore_step.wasm`
 * (`DTES` v1 zero-copy binary ABI), automatically choosing `0.50 mm` deflection for
 * files > 5 MB and `0.25 mm` for smaller files. Transparently falls back to pure-JS
 * `parseStepToMesh` if WASM fails to load or returns a non-zero status.
 */
export async function tessellateStepWithSolidcoreWasm(
  input,
  {
    deflectionMm = null,
    wasmBytes = null,
    wasmUrl = null,
    allowJsFallback = true,
  } = {}
) {
  let stepU8;
  if (typeof input === 'string') {
    stepU8 = _ensureSolidcoreEncoder().encode(input);
  } else if (input instanceof Uint8Array) {
    stepU8 = input;
  } else if (input instanceof ArrayBuffer) {
    stepU8 = new Uint8Array(input);
  } else if (ArrayBuffer.isView(input)) {
    stepU8 = new Uint8Array(input.buffer, input.byteOffset, input.byteLength);
  } else {
    throw new Error('tessellateStepWithSolidcoreWasm expects STEP text, ArrayBuffer, or TypedArray');
  }

  const defl = deflectionMm != null && deflectionMm > 0
    ? Number(deflectionMm)
    : (stepU8.byteLength > 5 * 1024 * 1024 ? 0.50 : 0.25);

  try {
    const state = await _ensureSolidcoreInstance({ wasmBytes, wasmUrl });
    const ex = state.instance.exports;
    if (
      !ex ||
      !(ex.memory instanceof WebAssembly.Memory) ||
      typeof ex.alloc !== 'function' ||
      typeof ex.free !== 'function' ||
      typeof ex.result_ptr !== 'function' ||
      typeof ex.result_len !== 'function' ||
      typeof ex.tessellate_step_bin !== 'function'
    ) {
      throw new Error('SolidCore WASM missing required DTES v1 exports');
    }

    let stepPtr = 0;
    let trapped = false;
    try {
      stepPtr = ex.alloc(stepU8.byteLength) >>> 0;
      if (!stepPtr) throw new Error('SolidCore WASM alloc() returned null');
      new Uint8Array(ex.memory.buffer, stepPtr, stepU8.byteLength).set(stepU8);

      const status = ex.tessellate_step_bin(stepPtr, stepU8.byteLength, defl) | 0;
      if (status !== 0) {
        throw new Error(`SolidCore tessellate_step_bin returned status ${status}`);
      }
      const outPtr = ex.result_ptr() >>> 0;
      const outLen = ex.result_len() >>> 0;
      if (!outPtr || outLen < DTES_HEADER_BYTES + DTES_TRAILER_BYTES) {
        throw new Error(`SolidCore returned empty DTES buffer (${outLen} B)`);
      }
      const dtesBytes = new Uint8Array(ex.memory.buffer, outPtr, outLen);
      const mesh = parseDtesV1Binary(dtesBytes);
      mesh.deflectionMm = defl;
      return mesh;
    } catch (err) {
      if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
        trapped = true;
        if (state === _solidcoreWasmState) _solidcoreWasmState.instance = null;
      }
      throw err;
    } finally {
      if (!trapped && stepPtr) {
        try { ex.free(stepPtr, stepU8.byteLength); } catch (_e) {
          if (state === _solidcoreWasmState) _solidcoreWasmState.instance = null;
        }
      }
    }
  } catch (wasmErr) {
    if (!allowJsFallback) throw wasmErr;
    const fallback = parseStepToMesh(stepU8);
    fallback.wasmFallbackReason = wasmErr?.message || String(wasmErr);
    return fallback;
  }
}

function uint8ToBase64(bytes) {
  let bin = '';
  const chunk = 0x8000;
  for (let i = 0; i < bytes.length; i += chunk) {
    bin += String.fromCharCode.apply(null, bytes.subarray(i, i + chunk));
  }
  return typeof btoa === 'function' ? btoa(bin) : Buffer.from(bytes).toString('base64');
}

/**
 * Convert a parsed `parseStepToMesh` object into the `cad_mesh` contract expected
 * by `StepPreviewCanvas` inside the Import STEP modal (pure-client fallback!).
 */
export function meshToPreviewCadMesh(mesh) {
  if (!mesh || !mesh.triData || mesh.triCount === 0) return null;
  const vCount = mesh.triCount * 3;
  const pos = new Float32Array(vCount * 3);
  const norm = new Float32Array(vCount * 3);
  const src = mesh.triData;
  for (let i = 0; i < vCount; i++) {
    const sb = i * 9;
    const db = i * 3;
    pos[db] = src[sb]; pos[db + 1] = src[sb + 1]; pos[db + 2] = src[sb + 2];
    norm[db] = src[sb + 3]; norm[db + 1] = src[sb + 4]; norm[db + 2] = src[sb + 5];
  }
  const sz = mesh.bbox?.size || [0, 0, 0];
  let edgesB64 = '';
  if (mesh.edgeData && mesh.edgeCount > 0) {
    const eVerts = mesh.edgeCount * 2;
    const ePos = new Float32Array(eVerts * 3);
    const eSrc = mesh.edgeData;
    for (let i = 0; i < eVerts; i++) {
      const sb = i * 6;
      const db = i * 3;
      ePos[db] = eSrc[sb]; ePos[db + 1] = eSrc[sb + 1]; ePos[db + 2] = eSrc[sb + 2];
    }
    edgesB64 = uint8ToBase64(new Uint8Array(ePos.buffer));
  }
  return {
    pos_f32_b64: uint8ToBase64(new Uint8Array(pos.buffer)),
    norm_f32_b64: uint8ToBase64(new Uint8Array(norm.buffer)),
    edges_f32_b64: edgesB64 || undefined,
    triangle_count: mesh.triCount,
    edge_count: mesh.edgeCount || 0,
    dimensions_mm: { x: sz[0], y: sz[1], z: sz[2] },
    volume_cm3: mesh.volCm3 || 0,
    face_count: mesh.faceCount || 0,
    faces_rendered: mesh.facesRendered || 0,
  };
}

/* ============================================================================
 * 3. Automatic Axis + 360° Yaw Alignment & Transformed Buffer Builder
 * ========================================================================== */

const AXIS_MAPS = [
  { id: '+Z', fn: (x, y, z) => [x, y, z] },
  { id: '-Z', fn: (x, y, z) => [x, -y, -z] },
  { id: '+Y', fn: (x, y, z) => [x, -z, y] },
  { id: '-Y', fn: (x, y, z) => [x, z, -y] },
  { id: '+X', fn: (x, y, z) => [-z, y, x] },
  { id: '-X', fn: (x, y, z) => [z, y, -x] },
];

export const ALIGN_AXIS_IDS = AXIS_MAPS.map((a) => a.id);

function getAxisMapFn(axisId) {
  return (AXIS_MAPS.find((a) => a.id === axisId) || AXIS_MAPS[0]).fn;
}

function makeRotationFn({ axisMap = '+Z', flip = false, rotXDeg = 0, rotYDeg = 0, yawDeg = 0 } = {}) {
  const mapA = getAxisMapFn(axisMap);
  const rx = (Number(rotXDeg) || 0) * Math.PI / 180;
  const ry = (Number(rotYDeg) || 0) * Math.PI / 180;
  const rz = (Number(yawDeg) || 0) * Math.PI / 180;
  const cx = Math.cos(rx), sx = Math.sin(rx);
  const cy = Math.cos(ry), sy = Math.sin(ry);
  const cz = Math.cos(rz), sz = Math.sin(rz);
  const hasRx = Math.abs(rx) > 1e-9;
  const hasRy = Math.abs(ry) > 1e-9;
  const hasRz = Math.abs(rz) > 1e-9;
  return (x, y, z) => {
    const p = mapA(x, y, z);
    let px = p[0], py = p[1], pz = p[2];
    if (flip) { py = -py; pz = -pz; } // Proper 180° rotation about X (det = +1)
    if (hasRx) {
      const ny = py * cx - pz * sx;
      const nz = py * sx + pz * cx;
      py = ny; pz = nz;
    }
    if (hasRy) {
      const nx = px * cy + pz * sy;
      const nz = -px * sy + pz * cy;
      px = nx; pz = nz;
    }
    if (hasRz) {
      const nx = px * cz - py * sz;
      const ny = px * sz + py * cz;
      px = nx; py = ny;
    }
    return [px, py, pz];
  };
}

function makeTransformFn(align = {}) {
  const rot = makeRotationFn(align);
  const dxMm = Number(align.dxMm) || 0;
  const dyMm = Number(align.dyMm) || 0;
  const dzMm = Number(align.dzMm) || 0;
  return (x, y, z) => {
    const p = rot(x, y, z);
    return [p[0] + dxMm, p[1] + dyMm, p[2] + dzMm];
  };
}

function makeNormalTransformFn(align = {}) {
  return makeRotationFn(align);
}

function computeRotatedBoundsSampled(tTris, rotFn, maxSamples = 6000) {
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;
  const totalVerts = Math.floor(tTris.length / 9);
  const strideVerts = Math.max(1, Math.floor(totalVerts / maxSamples));
  const step = strideVerts * 9;
  for (let i = 0; i + 8 < tTris.length; i += step) {
    const p = rotFn(tTris[i], tTris[i + 1], tTris[i + 2]);
    if (p[0] < minX) minX = p[0]; if (p[0] > maxX) maxX = p[0];
    if (p[1] < minY) minY = p[1]; if (p[1] > maxY) maxY = p[1];
    if (p[2] < minZ) minZ = p[2]; if (p[2] > maxZ) maxZ = p[2];
  }
  if (!Number.isFinite(minX)) {
    return { min: [0, 0, 0], max: [0, 0, 0], size: [0, 0, 0], center: [0, 0, 0] };
  }
  return {
    min: [minX, minY, minZ],
    max: [maxX, maxY, maxZ],
    size: [maxX - minX, maxY - minY, maxZ - minZ],
    center: [(minX + maxX) * 0.5, (minY + maxY) * 0.5, (minZ + maxZ) * 0.5],
  };
}

/**
 * Compute clean `(dxMm, dyMm, dzMm)` translation offsets placing rotated `targetMesh`
 * onto `machinedTriData` without shifting front-to-back or flipping off-screen.
 * `zMode`: `'front'` (match zMax), `'rear'` (match zMin), `'center'` (match zCenter),
 * or `'auto'` (match zMax when bar stock extends past target, else match zCenter).
 */
export function computeAlignedSnapOffsets(targetMesh, machinedTriData, align = {}, zMode = 'auto') {
  const tTris = targetMesh?.triData;
  if (!tTris || tTris.length < 27 || !machinedTriData || machinedTriData.length < 27) {
    return { dxMm: 0, dyMm: 0, dzMm: 0 };
  }
  const mBnd = computeTriBufferBounds(machinedTriData);
  const tBnd = computeRotatedBoundsSampled(tTris, makeRotationFn(align), 8000);
  const dxMm = mBnd.center[0] - tBnd.center[0];
  const dyMm = mBnd.center[1] - tBnd.center[1];
  let mode = zMode;
  if (mode === 'auto') {
    mode = Math.abs(mBnd.size[2] - tBnd.size[2]) > 3.0 ? 'front' : 'center';
  }
  let dzMm;
  if (mode === 'front' || mode === 'max') {
    dzMm = mBnd.max[2] - tBnd.max[2];
  } else if (mode === 'rear' || mode === 'min') {
    dzMm = mBnd.min[2] - tBnd.min[2];
  } else {
    dzMm = mBnd.center[2] - tBnd.center[2];
  }
  return { dxMm, dyMm, dzMm };
}

/**
 * Rotate alignment 180° around X (swapping front <-> rear while staying strictly
 * right-handed) and re-center in place against `machinedTriData`.
 */
export function flipAlignInPlace(targetMesh, machinedTriData, align = {}, zMode = 'auto') {
  const next = {
    axisMap: align.axisMap || '+Z',
    flip: !align.flip,
    rotXDeg: Number(align.rotXDeg) || 0,
    rotYDeg: Number(align.rotYDeg) || 0,
    yawDeg: Number(align.yawDeg) || 0,
    dxMm: Number(align.dxMm) || 0,
    dyMm: Number(align.dyMm) || 0,
    dzMm: Number(align.dzMm) || 0,
  };
  if (targetMesh?.triData?.length >= 27 && machinedTriData?.length >= 27) {
    const off = computeAlignedSnapOffsets(targetMesh, machinedTriData, next, zMode);
    next.dxMm = off.dxMm;
    next.dyMm = off.dyMm;
    next.dzMm = off.dzMm;
  }
  return next;
}

/**
 * Build a 16-bin axial radial profile `[R_max(z), R_mean(z)]` over `[zWinMin..zWinMax]`
 * (anchored at `zMax` so longer bar stock in the chuck never skews the front-face bins).
 */
function buildAxialRadialProfile(triData, mapPt, cx, cy, zWinMin, zWinMax, nBins = 16, maxSamples = 9000) {
  const maxR = new Float32Array(nBins);
  const sumR = new Float32Array(nBins);
  const cnt = new Uint32Array(nBins);
  const invSpan = nBins / Math.max(zWinMax - zWinMin, 1e-6);
  const totalVerts = Math.floor(triData.length / 9);
  const stride = Math.max(1, Math.floor(totalVerts / maxSamples)) * 9;
  for (let i = 0; i + 8 < triData.length; i += stride) {
    const p = mapPt ? mapPt(triData[i], triData[i + 1], triData[i + 2]) : [triData[i], triData[i + 1], triData[i + 2]];
    const z = p[2];
    if (z < zWinMin - 0.5 || z > zWinMax + 0.5) continue;
    const bi = Math.min(nBins - 1, Math.max(0, Math.floor((z - zWinMin) * invSpan)));
    const r = Math.hypot(p[0] - cx, p[1] - cy);
    if (r > maxR[bi]) maxR[bi] = r;
    sumR[bi] += r;
    cnt[bi]++;
  }
  const meanR = new Float32Array(nBins);
  for (let b = 0; b < nBins; b++) {
    meanR[b] = cnt[b] > 0 ? sumR[b] / cnt[b] : 0;
  }
  return { maxR, meanR, cnt };
}

/**
 * Sample evenly distributed vertex positions from a triangle buffer.
 */
function samplePointsFromTriData(triData, maxPts = 256) {
  const totalVerts = Math.floor(triData.length / 9);
  if (totalVerts === 0) return new Float32Array(0);
  const n = Math.min(totalVerts, maxPts);
  const step = totalVerts / n;
  const out = new Float32Array(n * 3);
  for (let i = 0; i < n; i++) {
    const b = Math.min(totalVerts - 1, Math.floor(i * step)) * 9;
    out[i * 3] = triData[b];
    out[i * 3 + 1] = triData[b + 1];
    out[i * 3 + 2] = triData[b + 2];
  }
  return out;
}

/**
 * Fast integer-keyed 3D point cloud spatial hash for coarse/fine yaw alignment scoring.
 */
function buildMachinedPointHash(machinedTriData, cellSize, maxPts = 8000) {
  const pts = samplePointsFromTriData(machinedTriData, maxPts);
  const n = Math.floor(pts.length / 3);
  const inv = 1.0 / cellSize;
  const buckets = new Map();
  for (let i = 0; i < n; i++) {
    const x = pts[i * 3], y = pts[i * 3 + 1], z = pts[i * 3 + 2];
    const ix = Math.floor(x * inv) + 512;
    const iy = Math.floor(y * inv) + 512;
    const iz = Math.floor(z * inv) + 512;
    const key = ((ix & 1023) << 20) | ((iy & 1023) << 10) | (iz & 1023);
    let arr = buckets.get(key);
    if (!arr) { arr = []; buckets.set(key, arr); }
    arr.push(i);
  }
  return { pts, buckets, inv, cellSize };
}

function meanPointCloudDist(hash, samplePts, cosY, sinY, cx, cy, dzMm, dxMm, dyMm) {
  const n = Math.floor(samplePts.length / 3);
  if (n === 0) return 1e9;
  const { pts, buckets, inv } = hash;
  const fallbackD2 = hash.cellSize * hash.cellSize * 4.5;
  let totalDist = 0;
  for (let i = 0; i < n; i++) {
    const sx = samplePts[i * 3];
    const sy = samplePts[i * 3 + 1];
    const sz = samplePts[i * 3 + 2];
    const wx = (sx * cosY - sy * sinY) + dxMm;
    const wy = (sx * sinY + sy * cosY) + dyMm;
    const wz = sz + dzMm;
    const gx = Math.floor(wx * inv) + 512;
    const gy = Math.floor(wy * inv) + 512;
    const gz = Math.floor(wz * inv) + 512;
    let bestD2 = Infinity;
    for (let ix = gx - 1; ix <= gx + 1; ix++) {
      for (let iy = gy - 1; iy <= gy + 1; iy++) {
        for (let iz = gz - 1; iz <= gz + 1; iz++) {
          const key = ((ix & 1023) << 20) | ((iy & 1023) << 10) | (iz & 1023);
          const arr = buckets.get(key);
          if (!arr) continue;
          for (let k = 0; k < arr.length; k++) {
            const pIdx = arr[k] * 3;
            const ddx = wx - pts[pIdx];
            const ddy = wy - pts[pIdx + 1];
            const ddz = wz - pts[pIdx + 2];
            const d2 = ddx * ddx + ddy * ddy + ddz * ddz;
            if (d2 < bestD2) bestD2 = d2;
          }
        }
      }
    }
    totalDist += Math.sqrt(bestD2 < fallbackD2 ? bestD2 : fallbackD2);
  }
  return totalDist / n;
}

/**
 * Automatically align a target STEP mesh onto the active Exact 3D machined solid:
 * 1) Scores all 6 unique proper right-handed principal-axis alignments (±X, ±Y, ±Z -> +Z)
 *    using a 16-bin axial radial profile (`R_max` + `R_mean`) anchored at the front face
 *    (`zMax`) so wide-rear vs narrow-front parts never flip top-to-bottom.
 * 2) Runs fast 3D surface-distance yaw search on the top 2 axis candidates (24 coarse
 *    angles at 15°, then ±15° at 1°, then ±1.5° at 0.25°).
 * 3) Matches `(cx, cy)` and `zMax` (front face datum) when bar stock is longer, else
 *    `(cx, cy, zCenter)`. Strictly deterministic and idempotent!
 */
export function autoAlignStepMesh(targetMesh, machinedTriData) {
  const tTris = targetMesh?.triData;
  if (!tTris || tTris.length < 27 || !machinedTriData || machinedTriData.length < 27) {
    return { axisMap: '+Z', flip: false, rotXDeg: 0, rotYDeg: 0, yawDeg: 0, dxMm: 0, dyMm: 0, dzMm: 0, score: 0, rawStock: false };
  }

  const mBnd = computeTriBufferBounds(machinedTriData);
  const nBins = 16;
  const maxDim = Math.max(mBnd.size[0], mBnd.size[1], mBnd.size[2], 10);

  // Check axial radial variation of machined mesh to detect featureless raw stock cylinders
  const mFullProf = buildAxialRadialProfile(
    machinedTriData, null, mBnd.center[0], mBnd.center[1], mBnd.min[2], mBnd.max[2], nBins, 9000
  );
  let rMin = Infinity, rMax = -Infinity;
  for (let b = 0; b < nBins; b++) {
    if (mFullProf.cnt[b] === 0) continue;
    if (mFullProf.maxR[b] < rMin) rMin = mFullProf.maxR[b];
    if (mFullProf.maxR[b] > rMax) rMax = mFullProf.maxR[b];
  }
  const isUniformRawStock = Number.isFinite(rMin) && (rMax - rMin) < 1.5;

  // Stage 1: score all 6 unique proper right-handed principal-axis alignments
  const candidates = [];
  for (const ax of AXIS_MAPS) {
    const rotFn = makeRotationFn({ axisMap: ax.id, flip: false });
    const tBnd = computeRotatedBoundsSampled(tTris, rotFn, 6000);
    const zMode = Math.abs(mBnd.size[2] - tBnd.size[2]) > 3.0 ? 'front' : 'center';
    const dxMm = mBnd.center[0] - tBnd.center[0];
    const dyMm = mBnd.center[1] - tBnd.center[1];
    const dzMm = (zMode === 'front' ? mBnd.max[2] - tBnd.max[2] : mBnd.center[2] - tBnd.center[2]);

    const tZMax = tBnd.max[2] + dzMm;
    const tZMin = tBnd.min[2] + dzMm;
    const winMax = Math.min(mBnd.max[2], tZMax);
    const winMin = Math.max(mBnd.min[2], tZMin);

    const mProf = buildAxialRadialProfile(
      machinedTriData, null, mBnd.center[0], mBnd.center[1], winMin, winMax, nBins, 9000
    );
    const tProf = buildAxialRadialProfile(
      tTris, (x, y, z) => {
        const p = rotFn(x, y, z);
        return [p[0] + dxMm, p[1] + dyMm, p[2] + dzMm];
      }, mBnd.center[0], mBnd.center[1], winMin, winMax, nBins, 9000
    );

    let maxErrSum = 0, meanErrSum = 0, validBins = 0;
    for (let b = 0; b < nBins; b++) {
      if (mProf.cnt[b] === 0 && tProf.cnt[b] === 0) continue;
      maxErrSum += Math.abs(mProf.maxR[b] - tProf.maxR[b]);
      meanErrSum += Math.abs(mProf.meanR[b] - tProf.meanR[b]);
      validBins++;
    }
    const profErr = validBins > 0
      ? (maxErrSum / validBins) * 0.65 + (meanErrSum / validBins) * 0.35
      : 1e6;
    const boxErr = (
      Math.abs(tBnd.size[0] - mBnd.size[0]) +
      Math.abs(tBnd.size[1] - mBnd.size[1]) +
      Math.abs(tBnd.size[2] - mBnd.size[2])
    ) / 3.0;
    // Prefer positive cardinal axes (+Z, +Y, +X) over negated ones on exact ties (e.g. raw stock!)
    const posTieBias = ax.id.startsWith('+') ? 0.0 : 0.05;
    // Strongly prioritize matching the part's Z span when raw bar stock is absent or axial ratio matches
    const zSpanErr = Math.abs(tBnd.size[2] - mBnd.size[2]);
    const coarseErr = isUniformRawStock
      ? (Math.abs(tBnd.size[0] - mBnd.size[0]) + Math.abs(tBnd.size[1] - mBnd.size[1]) + 0.15 * zSpanErr + posTieBias)
      : (profErr + 0.35 * boxErr + posTieBias);

    candidates.push({
      axisMap: ax.id,
      flip: false,
      rotXDeg: 0,
      rotYDeg: 0,
      dxMm,
      dyMm,
      dzMm,
      profErr,
      boxErr,
      coarseErr,
      zMode,
    });
  }
  candidates.sort((a, b) => a.coarseErr - b.coarseErr);

  // On pure featureless raw stock, never run noisy yaw search or flip upside-down!
  if (isUniformRawStock) {
    const pick = candidates[0];
    return {
      axisMap: pick.axisMap,
      flip: false,
      rotXDeg: 0,
      rotYDeg: 0,
      yawDeg: 0,
      dxMm: pick.dxMm,
      dyMm: pick.dyMm,
      dzMm: pick.dzMm,
      score: 0,
      profErrMm: +pick.profErr.toFixed(2),
      rawStock: true,
    };
  }

  // Stage 2: fast 3D surface-distance yaw search on the top 2 axis candidates
  const cellSize = clamp(maxDim / 20, 4.0, 14.0);
  const hash = buildMachinedPointHash(machinedTriData, cellSize, 8000);
  const baseCoarsePts = samplePointsFromTriData(tTris, 256);
  const baseFinePts = samplePointsFromTriData(tTris, 512);
  const topK = candidates.slice(0, 2);

  let best = null;
  for (const cand of topK) {
    const rotFn = makeRotationFn({ axisMap: cand.axisMap, flip: false });
    const cPts = new Float32Array(baseCoarsePts.length);
    for (let i = 0; i + 2 < baseCoarsePts.length; i += 3) {
      const p = rotFn(baseCoarsePts[i], baseCoarsePts[i + 1], baseCoarsePts[i + 2]);
      cPts[i] = p[0]; cPts[i + 1] = p[1]; cPts[i + 2] = p[2];
    }
    // Coarse: 24 yaw angles (0..345° step 15°)
    let bestYaw = 0;
    let bestDist = Infinity;
    for (let a = 0; a < 360; a += 15) {
      const rad = a * Math.PI / 180;
      const d = meanPointCloudDist(hash, cPts, Math.cos(rad), Math.sin(rad), mBnd.center[0], mBnd.center[1], cand.dzMm, cand.dxMm, cand.dyMm);
      if (d < bestDist) {
        bestDist = d;
        bestYaw = a;
      }
    }

    const fPts = new Float32Array(baseFinePts.length);
    for (let i = 0; i + 2 < baseFinePts.length; i += 3) {
      const p = rotFn(baseFinePts[i], baseFinePts[i + 1], baseFinePts[i + 2]);
      fPts[i] = p[0]; fPts[i + 1] = p[1]; fPts[i + 2] = p[2];
    }
    // Medium: ±15° step 1°
    const midCenter = bestYaw;
    bestDist = Infinity;
    for (let off = -15; off <= 15; off += 1) {
      const a = (midCenter + off + 360) % 360;
      const rad = a * Math.PI / 180;
      const d = meanPointCloudDist(hash, fPts, Math.cos(rad), Math.sin(rad), mBnd.center[0], mBnd.center[1], cand.dzMm, cand.dxMm, cand.dyMm);
      if (d < bestDist) {
        bestDist = d;
        bestYaw = a;
      }
    }
    // Fine: ±1.5° step 0.25°
    const fineCenter = bestYaw;
    for (let off = -1.5; off <= 1.5001; off += 0.25) {
      const a = (fineCenter + off + 360) % 360;
      const rad = a * Math.PI / 180;
      const d = meanPointCloudDist(hash, fPts, Math.cos(rad), Math.sin(rad), mBnd.center[0], mBnd.center[1], cand.dzMm, cand.dxMm, cand.dyMm);
      if (d < bestDist) {
        bestDist = d;
        bestYaw = a;
      }
    }

    const normYaw = Math.round(((bestYaw % 360) + 360) % 360 * 100) / 100;
    const alignObj = {
      axisMap: cand.axisMap,
      flip: false,
      rotXDeg: 0,
      rotYDeg: 0,
      yawDeg: normYaw,
    };
    const snapped = computeAlignedSnapOffsets(targetMesh, machinedTriData, alignObj, cand.zMode);
    const combinedErr = bestDist + 0.5 * cand.profErr;
    if (!best || combinedErr < best.combinedErr) {
      best = {
        ...alignObj,
        dxMm: snapped.dxMm,
        dyMm: snapped.dyMm,
        dzMm: snapped.dzMm,
        score: +(1 / (1 + combinedErr)).toFixed(4),
        meanDistMm: +bestDist.toFixed(2),
        profErrMm: +cand.profErr.toFixed(2),
        combinedErr,
        rawStock: false,
      };
    }
  }
  return best;
}

/**
 * Build aligned target STEP WebGL buffers (`triData`, `edgeData`) in ClearNC's coordinate frame.
 */
export function buildAlignedTargetBuffers(targetMesh, align = {}, { faceColor = [0.16, 0.80, 0.94], edgeColor = [0.22, 0.95, 0.98] } = {}) {
  const srcTri = targetMesh?.triData;
  if (!srcTri || srcTri.length < 27) {
    return {
      triData: new Float32Array(0),
      triCount: 0,
      edgeData: new Float32Array(0),
      edgeCount: 0,
      bbox: computeTriBufferBounds(new Float32Array(0)),
      volCm3: 0,
    };
  }
  const mapP = makeTransformFn(align);
  const mapN = makeNormalTransformFn(align);
  const outTri = new Float32Array(srcTri.length);
  const [fr, fg, fb] = faceColor;
  for (let i = 0; i + 8 < srcTri.length; i += 9) {
    const p = mapP(srcTri[i], srcTri[i + 1], srcTri[i + 2]);
    const n = mapN(srcTri[i + 3], srcTri[i + 4], srcTri[i + 5]);
    outTri[i] = p[0]; outTri[i + 1] = p[1]; outTri[i + 2] = p[2];
    outTri[i + 3] = n[0]; outTri[i + 4] = n[1]; outTri[i + 5] = n[2];
    outTri[i + 6] = fr; outTri[i + 7] = fg; outTri[i + 8] = fb;
  }

  const srcEdge = targetMesh?.edgeData || new Float32Array(0);
  const outEdge = new Float32Array(srcEdge.length);
  const [er, eg, eb] = edgeColor;
  for (let i = 0; i + 5 < srcEdge.length; i += 6) {
    const p = mapP(srcEdge[i], srcEdge[i + 1], srcEdge[i + 2]);
    outEdge[i] = p[0]; outEdge[i + 1] = p[1]; outEdge[i + 2] = p[2];
    outEdge[i + 3] = er; outEdge[i + 4] = eg; outEdge[i + 5] = eb;
  }

  return {
    triData: outTri,
    triCount: Math.floor(outTri.length / 27),
    edgeData: outEdge,
    edgeCount: Math.floor(outEdge.length / 12),
    bbox: computeTriBufferBounds(outTri),
    volCm3: computeTriBufferVolumeCm3(outTri),
  };
}

/* ============================================================================
 * 4. Spatial-Grid Signed-Distance Diff & Per-Vertex Heatmap Colorizer
 * ========================================================================== */

function buildTriSpatialGrid(triData, cellSize) {
  const buckets = new Map();
  const inv = 1.0 / cellSize;
  const triCount = Math.floor(triData.length / 27);
  for (let ti = 0; ti < triCount; ti++) {
    const b = ti * 27;
    const ax = triData[b], ay = triData[b + 1], az = triData[b + 2];
    const bx = triData[b + 9], by = triData[b + 10], bz = triData[b + 11];
    const cx = triData[b + 18], cy = triData[b + 19], cz = triData[b + 20];
    const x0 = Math.floor(Math.min(ax, bx, cx) * inv);
    const x1 = Math.floor(Math.max(ax, bx, cx) * inv);
    const y0 = Math.floor(Math.min(ay, by, cy) * inv);
    const y1 = Math.floor(Math.max(ay, by, cy) * inv);
    const z0 = Math.floor(Math.min(az, bz, cz) * inv);
    const z1 = Math.floor(Math.max(az, bz, cz) * inv);
    for (let ix = x0; ix <= x1; ix++) {
      for (let iy = y0; iy <= y1; iy++) {
        for (let iz = z0; iz <= z1; iz++) {
          const key = `${ix},${iy},${iz}`;
          let arr = buckets.get(key);
          if (!arr) { arr = []; buckets.set(key, arr); }
          arr.push(ti);
        }
      }
    }
  }
  return { buckets, cellSize, inv };
}

function querySignedDist(grid, targetTri, px, py, pz, pnx, pny, pnz, maxShell = 3) {
  const inv = grid.inv;
  const cx = Math.floor(px * inv), cy = Math.floor(py * inv), cz = Math.floor(pz * inv);
  let bestD2 = Infinity;
  let bestQx = px, bestQy = py, bestQz = pz;
  let bestNx = 0, bestNy = 0, bestNz = 1;
  const seen = new Set();

  for (let shell = 0; shell <= maxShell; shell++) {
    for (let ix = cx - shell; ix <= cx + shell; ix++) {
      for (let iy = cy - shell; iy <= cy + shell; iy++) {
        for (let iz = cz - shell; iz <= cz + shell; iz++) {
          if (shell > 0 && Math.abs(ix - cx) < shell && Math.abs(iy - cy) < shell && Math.abs(iz - cz) < shell) continue;
          const arr = grid.buckets.get(`${ix},${iy},${iz}`);
          if (!arr) continue;
          for (let k = 0; k < arr.length; k++) {
            const ti = arr[k];
            if (seen.has(ti)) continue;
            seen.add(ti);
            const b = ti * 27;
            const res = closestPointOnTriangle(
              px, py, pz,
              targetTri[b], targetTri[b + 1], targetTri[b + 2],
              targetTri[b + 9], targetTri[b + 10], targetTri[b + 11],
              targetTri[b + 18], targetTri[b + 19], targetTri[b + 20]
            );
            if (res[0] < bestD2) {
              bestD2 = res[0];
              bestQx = res[1]; bestQy = res[2]; bestQz = res[3];
              bestNx = targetTri[b + 3] + targetTri[b + 12] + targetTri[b + 21];
              bestNy = targetTri[b + 4] + targetTri[b + 13] + targetTri[b + 22];
              bestNz = targetTri[b + 5] + targetTri[b + 14] + targetTri[b + 23];
            }
          }
        }
      }
    }
    if (bestD2 < (shell + 0.5) * (shell + 0.5) * grid.cellSize * grid.cellSize) break;
  }

  if (!Number.isFinite(bestD2)) return 0;
  const dist = Math.sqrt(bestD2);
  if (dist < 1e-5) return 0;
  // Sign convention: + = leftover (machined outside target), - = gouge (machined inside target)
  const dx = px - bestQx, dy = py - bestQy, dz = pz - bestQz;
  const tDot = dx * bestNx + dy * bestNy + dz * bestNz;
  const s = Math.abs(tDot) > 1e-6 ? (tDot >= 0 ? 1 : -1) : ((dx * pnx + dy * pny + dz * pnz) >= 0 ? 1 : -1);
  return s * dist;
}

/**
 * Signed-distance -> CAD heatmap RGB:
 *   |d| <= tol      -> Green (in-tol)
 *   d < -tol        -> Amber -> Red (gouge / over-cut)
 *   d > +tol        -> Cyan -> Blue (leftover / uncut stock)
 */
export function signedDistToHeatmapRgb(d, tolMm = 1.0) {
  const ad = Math.abs(d);
  if (ad <= tolMm) {
    return [0.16, 0.80, 0.48]; // Crisp CAD in-tol green
  }
  const t = clamp((ad - tolMm) / Math.max(tolMm * 2.5, 2.0), 0, 1);
  if (d < 0) {
    // Gouge: orange -> vivid red
    return [
      0.96,
      0.52 * (1 - t) + 0.14 * t,
      0.16 * (1 - t) + 0.18 * t,
    ];
  }
  // Leftover: cyan -> cobalt blue
  return [
    0.20 * (1 - t) + 0.12 * t,
    0.78 * (1 - t) + 0.36 * t,
    0.96,
  ];
}

/**
 * Compute per-vertex signed distance diff heatmap between aligned target STEP triangles
 * and the active Exact 3D machined solid triangle buffer.
 * When `triOpIds` + `provenance` are supplied (`CNCE` v2), also builds a worst-first
 * Per-Operation Granular Diff Scorecard and computes `uncoveredTargetPct` (> 2.0 mm).
 */
export function computeStepDiff(
  alignedTargetTriData,
  machinedTriData,
  { tolMm = 1.0, triOpIds = null, provenance = null } = {}
) {
  const t0 = typeof performance !== 'undefined' ? performance.now() : Date.now();
  const out = new Float32Array(machinedTriData.length);
  out.set(machinedTriData);
  const vCount = Math.floor(machinedTriData.length / 9);
  if (vCount === 0 || !alignedTargetTriData || alignedTargetTriData.length < 27) {
    return {
      heatmapTriData: out,
      triCount: Math.floor(out.length / 27),
      match05Pct: 0,
      match10Pct: 0,
      match20Pct: 0,
      rmsMm: 0,
      meanGougeMm: 0,
      maxGougeMm: 0,
      meanLeftoverMm: 0,
      maxLeftoverMm: 0,
      targetVolCm3: 0,
      machinedVolCm3: 0,
      volPct: 0,
      uncoveredTargetPct: 0,
      perOp: [],
      tolMm,
      elapsedMs: 0,
    };
  }

  const mBounds = computeTriBufferBounds(machinedTriData);
  const maxDim = Math.max(mBounds.size[0], mBounds.size[1], mBounds.size[2], 10);
  const cellSize = clamp(maxDim / 26, 2.0, 12.0);
  const grid = buildTriSpatialGrid(alignedTargetTriData, cellSize);

  const provById = new Map();
  if (Array.isArray(provenance)) {
    for (let i = 0; i < provenance.length; i++) {
      const e = provenance[i];
      if (e) provById.set(e.id >>> 0, e);
    }
  }
  const hasPerOp = Boolean(triOpIds && triOpIds.length > 0);
  const opAccum = new Map();

  let sumSq = 0;
  let m05 = 0, m10 = 0, m20 = 0;
  let gougeSum = 0, gougeCnt = 0, maxGouge = 0;
  let leftSum = 0, leftCnt = 0, maxLeft = 0;

  const triCount = Math.floor(out.length / 27);
  for (let ti = 0; ti < triCount; ti++) {
    const b = ti * 27;
    const opId = hasPerOp && ti < triOpIds.length ? (triOpIds[ti] >>> 0) : 0;
    let acc = null;
    if (hasPerOp) {
      acc = opAccum.get(opId);
      if (!acc) {
        acc = {
          id: opId,
          triCount: 0,
          vertCount: 0,
          areaMm2: 0,
          sumSq: 0,
          m05: 0,
          m10: 0,
          m20: 0,
          maxGougeMm: 0,
          maxLeftoverMm: 0,
        };
        opAccum.set(opId, acc);
      }
      acc.triCount++;
      const ux = machinedTriData[b + 9] - machinedTriData[b];
      const uy = machinedTriData[b + 10] - machinedTriData[b + 1];
      const uz = machinedTriData[b + 11] - machinedTriData[b + 2];
      const wx = machinedTriData[b + 18] - machinedTriData[b];
      const wy = machinedTriData[b + 19] - machinedTriData[b + 1];
      const wz = machinedTriData[b + 20] - machinedTriData[b + 2];
      const cx = uy * wz - uz * wy;
      const cy = uz * wx - ux * wz;
      const cz = ux * wy - uy * wx;
      acc.areaMm2 += 0.5 * Math.hypot(cx, cy, cz);
    }

    for (let v = 0; v < 3; v++) {
      const i = b + v * 9;
      const d = querySignedDist(
        grid, alignedTargetTriData,
        machinedTriData[i], machinedTriData[i + 1], machinedTriData[i + 2],
        machinedTriData[i + 3], machinedTriData[i + 4], machinedTriData[i + 5]
      );
      const ad = Math.abs(d);
      sumSq += d * d;
      if (ad <= 0.5) m05++;
      if (ad <= 1.0) m10++;
      if (ad <= 2.0) m20++;
      if (d < -0.05) {
        gougeSum += ad; gougeCnt++;
        if (ad > maxGouge) maxGouge = ad;
      } else if (d > 0.05) {
        leftSum += ad; leftCnt++;
        if (ad > maxLeft) maxLeft = ad;
      }
      if (acc) {
        acc.vertCount++;
        acc.sumSq += d * d;
        if (ad <= 0.5) acc.m05++;
        if (ad <= 1.0) acc.m10++;
        if (ad <= 2.0) acc.m20++;
        if (d < -0.05 && ad > acc.maxGougeMm) acc.maxGougeMm = ad;
        if (d > 0.05 && ad > acc.maxLeftoverMm) acc.maxLeftoverMm = ad;
      }
      const rgb = signedDistToHeatmapRgb(d, tolMm);
      out[i + 6] = rgb[0];
      out[i + 7] = rgb[1];
      out[i + 8] = rgb[2];
    }
  }

  // Build worst-first Per-Operation Granular Diff Scorecard
  const perOp = [];
  for (const acc of opAccum.values()) {
    const entry = provById.get(acc.id) || null;
    const matchPct05 = acc.vertCount > 0 ? (acc.m05 / acc.vertCount) * 100 : 0;
    const matchPct10 = acc.vertCount > 0 ? (acc.m10 / acc.vertCount) * 100 : 0;
    const rmsMm = acc.vertCount > 0 ? Math.sqrt(acc.sumSq / acc.vertCount) : 0;
    const maxErr = Math.max(acc.maxGougeMm, acc.maxLeftoverMm);
    const status = (matchPct10 >= 90 && maxErr <= 1.0)
      ? 'PASS'
      : (matchPct10 >= 65 && maxErr <= 2.5)
        ? 'WARN'
        : 'ISSUE';
    perOp.push({
      id: acc.id,
      line: entry?.line || 0,
      end_line: entry?.end_line || entry?.line || 0,
      step: entry?.step || (acc.id === 0 ? 'Raw Stock' : `Op #${acc.id}`),
      kind: entry?.kind || '',
      tool: entry?.tool || '',
      label: entry?.label || entry?.step || (acc.id === 0 ? 'Raw Stock' : `Op #${acc.id}`),
      triCount: acc.triCount,
      areaMm2: acc.areaMm2,
      matchPct05,
      matchPct10,
      rmsMm,
      maxGougeMm: acc.maxGougeMm,
      maxLeftoverMm: acc.maxLeftoverMm,
      maxErrMm: maxErr,
      status,
    });
  }
  perOp.sort((a, b) => (b.maxErrMm - a.maxErrMm) || (a.matchPct10 - b.matchPct10));

  // Reverse coverage check: sample up to 1,000 Target STEP triangle centroids -> nearest machined surface
  const tTriCount = Math.floor(alignedTargetTriData.length / 27);
  let uncoveredTargetPct = 0;
  if (tTriCount > 0 && triCount > 0) {
    const machGrid = buildTriSpatialGrid(machinedTriData, cellSize);
    const stride = Math.max(1, Math.floor(tTriCount / 1000));
    let sampled = 0;
    let uncovered = 0;
    for (let ti = 0; ti < tTriCount; ti += stride) {
      const b = ti * 27;
      const cx = (alignedTargetTriData[b] + alignedTargetTriData[b + 9] + alignedTargetTriData[b + 18]) / 3;
      const cy = (alignedTargetTriData[b + 1] + alignedTargetTriData[b + 10] + alignedTargetTriData[b + 19]) / 3;
      const cz = (alignedTargetTriData[b + 2] + alignedTargetTriData[b + 11] + alignedTargetTriData[b + 20]) / 3;
      const d = Math.abs(querySignedDist(machGrid, machinedTriData, cx, cy, cz, 0, 0, 1, 2));
      sampled++;
      if (d > 2.0) uncovered++;
    }
    uncoveredTargetPct = sampled > 0 ? (uncovered / sampled) * 100 : 0;
  }

  const targetVolCm3 = computeTriBufferVolumeCm3(alignedTargetTriData);
  const machinedVolCm3 = computeTriBufferVolumeCm3(machinedTriData);
  const elapsedMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - t0;

  return {
    heatmapTriData: out,
    triCount,
    match05Pct: (m05 / vCount) * 100,
    match10Pct: (m10 / vCount) * 100,
    match20Pct: (m20 / vCount) * 100,
    rmsMm: Math.sqrt(sumSq / vCount),
    meanGougeMm: gougeCnt > 0 ? gougeSum / gougeCnt : 0,
    maxGougeMm: maxGouge,
    meanLeftoverMm: leftCnt > 0 ? leftSum / leftCnt : 0,
    maxLeftoverMm: maxLeft,
    targetVolCm3,
    machinedVolCm3,
    volPct: targetVolCm3 > 1e-4 ? (machinedVolCm3 / targetVolCm3) * 100 : 0,
    uncoveredTargetPct,
    perOp,
    tolMm,
    elapsedMs,
  };
}

/**
 * Find the nearest machined triangle index to a 3D hit point on an uploaded Target STEP
 * (strictly gated to Design2CNC-generated programs!). Returns `{ triIdx, distMm }` or `null`.
 */
export function findNearestMachinedTri(machinedTriData, pt, maxDistMm = 2.0) {
  if (!machinedTriData || machinedTriData.length < 27 || !pt) return null;
  const px = pt[0], py = pt[1], pz = pt[2];
  const maxD2 = maxDistMm * maxDistMm;
  let bestD2 = maxD2;
  let bestTri = -1;
  const triCount = Math.floor(machinedTriData.length / 27);
  for (let ti = 0; ti < triCount; ti++) {
    const b = ti * 27;
    const ax = machinedTriData[b], ay = machinedTriData[b + 1], az = machinedTriData[b + 2];
    const bx = machinedTriData[b + 9], by = machinedTriData[b + 10], bz = machinedTriData[b + 11];
    const cx = machinedTriData[b + 18], cy = machinedTriData[b + 19], cz = machinedTriData[b + 20];
    // Fast AABB rejection before exact point-to-triangle distance
    if (
      px < Math.min(ax, bx, cx) - maxDistMm || px > Math.max(ax, bx, cx) + maxDistMm ||
      py < Math.min(ay, by, cy) - maxDistMm || py > Math.max(ay, by, cy) + maxDistMm ||
      pz < Math.min(az, bz, cz) - maxDistMm || pz > Math.max(az, bz, cz) + maxDistMm
    ) continue;
    const res = closestPointOnTriangle(px, py, pz, ax, ay, az, bx, by, bz, cx, cy, cz);
    if (res[0] <= bestD2) {
      bestD2 = res[0];
      bestTri = ti;
    }
  }
  return bestTri >= 0 ? { triIdx: bestTri, distMm: Math.sqrt(bestD2) } : null;
}
