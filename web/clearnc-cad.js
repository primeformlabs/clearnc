/**
 * ClearNC Exact Progressive CAD B-Rep Mesh & Edge Engine (Zero External Dependencies)
 * - Exact 2D analytical contour tessellation (rounded rects, circles, polygons)
 * - Multi-hole 2D ear-clipping triangulator with rightmost-vertex visibility bridging
 * - Exact progressive 3-Axis Mill CAD solid + crisp dark B-Rep edges (face, pocket+islands,
 *   outer_profile+carrier tab, composite spot/drill/tap/bore holes, 45-deg edge_break chamfers,
 *   and horizontal cylinder_x flat_cuts)
 * - Depth-buffered 3D vise jaws & strap clamps with crisp CAD wireframe edges
 * - Lathe 270-degree 3D Revolved Cutaway solid + 3 solid 3D chuck jaws
 */

const EPS = 1e-6;

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

/* ===== 2D ANALYTICAL GEOMETRY & EAR-CLIPPING WITH HOLES ===== */

export function polygonSignedArea(pts) {
  let a = 0;
  const n = pts.length;
  for (let i = 0; i < n; i++) {
    const p = pts[i];
    const q = pts[(i + 1) % n];
    a += p[0] * q[1] - q[0] * p[1];
  }
  return a * 0.5;
}

function ensureCCW(pts) {
  return polygonSignedArea(pts) < 0 ? pts.slice().reverse() : pts.slice();
}

function ensureCW(pts) {
  return polygonSignedArea(pts) > 0 ? pts.slice().reverse() : pts.slice();
}

function dedupeLoop(pts, tol = 1e-4) {
  const out = [];
  for (const p of pts) {
    if (out.length === 0) {
      out.push(p);
    } else {
      const prev = out[out.length - 1];
      if (Math.hypot(p[0] - prev[0], p[1] - prev[1]) > tol) {
        out.push(p);
      }
    }
  }
  while (
    out.length > 2 &&
    Math.hypot(out[0][0] - out[out.length - 1][0], out[0][1] - out[out.length - 1][1]) <= tol
  ) {
    out.pop();
  }
  return out;
}

export function pointInPolygon2D(px, py, poly) {
  let inside = false;
  const n = poly.length;
  for (let i = 0, j = n - 1; i < n; j = i++) {
    const xi = poly[i][0], yi = poly[i][1];
    const xj = poly[j][0], yj = poly[j][1];
    const intersect = (yi > py) !== (yj > py) && px < ((xj - xi) * (py - yi)) / (yj - yi + 1e-18) + xi;
    if (intersect) inside = !inside;
  }
  return inside;
}

function polygonBounds2D(pts) {
  let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
  for (const p of pts) {
    if (p[0] < xMin) xMin = p[0];
    if (p[0] > xMax) xMax = p[0];
    if (p[1] < yMin) yMin = p[1];
    if (p[1] > yMax) yMax = p[1];
  }
  return { xMin, xMax, yMin, yMax };
}

function boxesOverlap2D(a, b, pad = 1e-4) {
  return a.xMax >= b.xMin - pad && b.xMax >= a.xMin - pad && a.yMax >= b.yMin - pad && b.yMax >= a.yMin - pad;
}

function isConvexCCW(pts) {
  const n = pts.length;
  if (n < 3) return false;
  for (let i = 0; i < n; i++) {
    const a = pts[i];
    const b = pts[(i + 1) % n];
    const c = pts[(i + 2) % n];
    if (cross2D(a[0], a[1], b[0], b[1], c[0], c[1]) < -1e-5) return false;
  }
  return true;
}

function pointToSegmentDistSq2D(px, py, ax, ay, bx, by) {
  const dx = bx - ax;
  const dy = by - ay;
  const lenSq = dx * dx + dy * dy;
  if (lenSq < 1e-14) {
    const ex = px - ax, ey = py - ay;
    return ex * ex + ey * ey;
  }
  const t = clamp(((px - ax) * dx + (py - ay) * dy) / lenSq, 0, 1);
  const qx = ax + t * dx;
  const qy = ay + t * dy;
  const ex = px - qx, ey = py - qy;
  return ex * ex + ey * ey;
}

function pointInPolygonOrOnEdge2D(px, py, poly, eps = 1e-4) {
  const epsSq = eps * eps;
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const a = poly[i];
    const b = poly[(i + 1) % n];
    if (pointToSegmentDistSq2D(px, py, a[0], a[1], b[0], b[1]) <= epsSq) return true;
  }
  return pointInPolygon2D(px, py, poly);
}

function pointStrictlyInPolygon2D(px, py, poly, margin = 1e-3) {
  if (!pointInPolygon2D(px, py, poly)) return false;
  const mSq = margin * margin;
  const n = poly.length;
  for (let i = 0; i < n; i++) {
    const a = poly[i];
    const b = poly[(i + 1) % n];
    if (pointToSegmentDistSq2D(px, py, a[0], a[1], b[0], b[1]) <= mSq) return false;
  }
  return true;
}

function segmentsIntersect2D(a, b, c, d, eps = 1e-7) {
  const o1 = cross2D(a[0], a[1], b[0], b[1], c[0], c[1]);
  const o2 = cross2D(a[0], a[1], b[0], b[1], d[0], d[1]);
  const o3 = cross2D(c[0], c[1], d[0], d[1], a[0], a[1]);
  const o4 = cross2D(c[0], c[1], d[0], d[1], b[0], b[1]);
  if (((o1 > eps && o2 < -eps) || (o1 < -eps && o2 > eps)) &&
      ((o3 > eps && o4 < -eps) || (o3 < -eps && o4 > eps))) {
    return true;
  }
  const onSeg = (p, q, r) =>
    Math.min(p[0], q[0]) - eps <= r[0] && r[0] <= Math.max(p[0], q[0]) + eps &&
    Math.min(p[1], q[1]) - eps <= r[1] && r[1] <= Math.max(p[1], q[1]) + eps;
  if (Math.abs(o1) <= eps && onSeg(a, b, c)) return true;
  if (Math.abs(o2) <= eps && onSeg(a, b, d)) return true;
  if (Math.abs(o3) <= eps && onSeg(c, d, a)) return true;
  if (Math.abs(o4) <= eps && onSeg(c, d, b)) return true;
  return false;
}

function isStrictlyInside2D(inner, outer, margin = 1e-3) {
  if (inner.length < 3 || outer.length < 3) return false;
  const ib = polygonBounds2D(inner);
  const ob = polygonBounds2D(outer);
  if (ib.xMin <= ob.xMin + margin || ib.xMax >= ob.xMax - margin ||
      ib.yMin <= ob.yMin + margin || ib.yMax >= ob.yMax - margin) {
    return false;
  }
  for (const v of inner) {
    if (!pointStrictlyInPolygon2D(v[0], v[1], outer, margin)) return false;
  }
  // If outer is convex, all vertices of inner lying strictly inside outer guarantees
  // the entire inner polygon is strictly inside outer with zero edge intersections.
  if (isConvexCCW(outer)) return true;
  for (const v of outer) {
    if (pointInPolygonOrOnEdge2D(v[0], v[1], inner, margin)) return false;
  }
  const ni = inner.length;
  const no = outer.length;
  for (let i = 0; i < ni; i++) {
    const a = inner[i];
    const b = inner[(i + 1) % ni];
    const ax0 = Math.min(a[0], b[0]), ax1 = Math.max(a[0], b[0]);
    const ay0 = Math.min(a[1], b[1]), ay1 = Math.max(a[1], b[1]);
    for (let j = 0; j < no; j++) {
      const c = outer[j];
      const d = outer[(j + 1) % no];
      if (Math.max(c[0], d[0]) < ax0 - 1e-5 || Math.min(c[0], d[0]) > ax1 + 1e-5 ||
          Math.max(c[1], d[1]) < ay0 - 1e-5 || Math.min(c[1], d[1]) > ay1 + 1e-5) {
        continue;
      }
      if (segmentsIntersect2D(a, b, c, d)) return false;
    }
  }
  return true;
}

function clipPolygonByHalfPlane2D(poly, ax, ay, bx, by, keepLeft = true) {
  const n = poly.length;
  if (n < 3) return [];
  const dx = bx - ax;
  const dy = by - ay;
  const len = Math.hypot(dx, dy);
  if (len < 1e-9) return poly.slice();
  const invLen = 1 / len;
  const sign = keepLeft ? 1 : -1;
  const signedDist = (p) => sign * ((dx * (p[1] - ay) - dy * (p[0] - ax)) * invLen);

  const out = [];
  let prev = poly[n - 1];
  let prevD = signedDist(prev);
  let prevIn = prevD >= -1e-7;

  for (let i = 0; i < n; i++) {
    const cur = poly[i];
    const curD = signedDist(cur);
    const curIn = curD >= -1e-7;

    if (curIn) {
      if (!prevIn) {
        const denom = prevD - curD;
        const t = Math.abs(denom) > 1e-12 ? clamp(prevD / denom, 0, 1) : 0.5;
        out.push([prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1])]);
      }
      out.push(cur);
    } else if (prevIn) {
      const denom = prevD - curD;
      const t = Math.abs(denom) > 1e-12 ? clamp(prevD / denom, 0, 1) : 0.5;
      out.push([prev[0] + t * (cur[0] - prev[0]), prev[1] + t * (cur[1] - prev[1])]);
    }
    prev = cur;
    prevD = curD;
    prevIn = curIn;
  }

  const clean = dedupeLoop(out, 1e-5);
  if (clean.length < 3 || Math.abs(polygonSignedArea(clean)) < 1e-5) return [];
  return clean;
}

function loopsApproxEqual2D(a, b, tol = 1e-2) {
  if (a === b) return true;
  if (!a || !b || a.length < 3 || b.length < 3) return false;
  const areaA = Math.abs(polygonSignedArea(a));
  const areaB = Math.abs(polygonSignedArea(b));
  if (Math.abs(areaA - areaB) > Math.max(0.05, Math.max(areaA, areaB) * 1e-3)) return false;
  const ba = polygonBounds2D(a);
  const bb = polygonBounds2D(b);
  if (Math.abs(ba.xMin - bb.xMin) > tol || Math.abs(ba.xMax - bb.xMax) > tol ||
      Math.abs(ba.yMin - bb.yMin) > tol || Math.abs(ba.yMax - bb.yMax) > tol) {
    return false;
  }
  for (const p of a) {
    if (!pointInPolygonOrOnEdge2D(p[0], p[1], b, tol)) return false;
  }
  for (const p of b) {
    if (!pointInPolygonOrOnEdge2D(p[0], p[1], a, tol)) return false;
  }
  return true;
}

function stitchTrianglesBoundaryCCW(convexPolys) {
  const quantKey = (p) => `${Math.round(p[0] * 1000)},${Math.round(p[1] * 1000)}`;
  const edgeMap = new Map();
  const ptMap = new Map();
  for (const poly of convexPolys) {
    const ccw = ensureCCW(poly);
    for (let i = 0; i < ccw.length; i++) {
      const a = ccw[i];
      const b = ccw[(i + 1) % ccw.length];
      if (Math.hypot(b[0] - a[0], b[1] - a[1]) < 1e-4) continue;
      const ka = quantKey(a);
      const kb = quantKey(b);
      if (ka === kb) continue;
      ptMap.set(ka, a);
      ptMap.set(kb, b);
      const revKey = `${kb}|${ka}`;
      const fwdKey = `${ka}|${kb}`;
      if (edgeMap.has(revKey)) {
        edgeMap.delete(revKey);
      } else {
        edgeMap.set(fwdKey, [ka, kb]);
      }
    }
  }
  if (edgeMap.size < 3) return [];
  const adj = new Map();
  for (const [ka, kb] of edgeMap.values()) {
    if (!adj.has(ka)) adj.set(ka, []);
    adj.get(ka).push(kb);
  }
  let bestLoop = [];
  let bestArea = 0;
  const visited = new Set();
  for (const start of adj.keys()) {
    if (visited.has(start)) continue;
    const loop = [];
    let cur = start;
    let guard = edgeMap.size + 4;
    while (guard-- > 0) {
      visited.add(cur);
      loop.push(ptMap.get(cur));
      const nexts = adj.get(cur);
      if (!nexts || nexts.length === 0) break;
      const nxt = nexts.shift();
      if (nxt === start) break;
      cur = nxt;
    }
    if (loop.length >= 3) {
      const area = Math.abs(polygonSignedArea(loop));
      if (area > bestArea) {
        bestArea = area;
        bestLoop = ensureCCW(dedupeLoop(loop, 1e-4));
      }
    }
  }
  return bestLoop;
}

/**
 * Exact 2D polygon intersection (`polyA ∩ polyB`) returning a clean CCW loop.
 * Uses fast containment & Sutherland-Hodgman whenever either polygon is convex,
 * and falls back to exact simplicial triangle-pair clipping for concave ∩ concave.
 */
export function intersectPolygons2D(polyA, polyB) {
  const a = ensureCCW(dedupeLoop(polyA || [], 1e-4));
  const b = ensureCCW(dedupeLoop(polyB || [], 1e-4));
  if (a.length < 3 || b.length < 3) return [];
  if (!boxesOverlap2D(polygonBounds2D(a), polygonBounds2D(b), 1e-4)) return [];

  const aConvex = isConvexCCW(a);
  const bConvex = isConvexCCW(b);

  if (bConvex && a.every((p) => pointInPolygonOrOnEdge2D(p[0], p[1], b, 1e-3))) return a;
  if (aConvex && b.every((p) => pointInPolygonOrOnEdge2D(p[0], p[1], a, 1e-3))) return b;

  if (bConvex) {
    let res = a;
    for (let i = 0; i < b.length; i++) {
      res = clipPolygonByHalfPlane2D(res, b[i][0], b[i][1], b[(i + 1) % b.length][0], b[(i + 1) % b.length][1], true);
      if (res.length < 3) return [];
    }
    return ensureCCW(dedupeLoop(res, 1e-4));
  }
  if (aConvex) {
    let res = b;
    for (let i = 0; i < a.length; i++) {
      res = clipPolygonByHalfPlane2D(res, a[i][0], a[i][1], a[(i + 1) % a.length][0], a[(i + 1) % a.length][1], true);
      if (res.length < 3) return [];
    }
    return ensureCCW(dedupeLoop(res, 1e-4));
  }

  // Both non-convex: check exact containment before simplicial intersection
  const noCross = () => {
    for (let i = 0; i < a.length; i++) {
      const a0 = a[i], a1 = a[(i + 1) % a.length];
      for (let j = 0; j < b.length; j++) {
        const b0 = b[j], b1 = b[(j + 1) % b.length];
        const o1 = cross2D(a0[0], a0[1], a1[0], a1[1], b0[0], b0[1]);
        const o2 = cross2D(a0[0], a0[1], a1[0], a1[1], b1[0], b1[1]);
        const o3 = cross2D(b0[0], b0[1], b1[0], b1[1], a0[0], a0[1]);
        const o4 = cross2D(b0[0], b0[1], b1[0], b1[1], a1[0], a1[1]);
        if (((o1 > 1e-6 && o2 < -1e-6) || (o1 < -1e-6 && o2 > 1e-6)) &&
            ((o3 > 1e-6 && o4 < -1e-6) || (o3 < -1e-6 && o4 > 1e-6))) {
          return false;
        }
      }
    }
    return true;
  };
  if (noCross()) {
    if (a.every((p) => pointInPolygonOrOnEdge2D(p[0], p[1], b, 1e-3)) &&
        !b.some((p) => pointStrictlyInPolygon2D(p[0], p[1], a, 1e-3))) {
      return a;
    }
    if (b.every((p) => pointInPolygonOrOnEdge2D(p[0], p[1], a, 1e-3)) &&
        !a.some((p) => pointStrictlyInPolygon2D(p[0], p[1], b, 1e-3))) {
      return b;
    }
  }

  // General non-convex ∩ non-convex via triangle-pair clipping + boundary stitching
  const trisA = triangulatePolygon2D(a);
  const trisB = triangulatePolygon2D(b);
  const pieces = [];
  for (let i = 0; i < trisA.length; i += 3) {
    const tA = [trisA[i], trisA[i + 1], trisA[i + 2]];
    const bA = polygonBounds2D(tA);
    for (let j = 0; j < trisB.length; j += 3) {
      const tB = [trisB[j], trisB[j + 1], trisB[j + 2]];
      if (!boxesOverlap2D(bA, polygonBounds2D(tB), 1e-5)) continue;
      let poly = tA;
      for (let e = 0; e < 3; e++) {
        poly = clipPolygonByHalfPlane2D(poly, tB[e][0], tB[e][1], tB[(e + 1) % 3][0], tB[(e + 1) % 3][1], true);
        if (poly.length < 3) break;
      }
      if (poly.length >= 3) pieces.push(poly);
    }
  }
  if (pieces.length === 0) return [];
  const stitched = stitchTrianglesBoundaryCCW(pieces);
  if (stitched.length >= 3) return stitched;
  return Math.abs(polygonSignedArea(a)) <= Math.abs(polygonSignedArea(b)) ? a : b;
}

/**
 * Exact 2D polygon subtraction `basePoly \ (∪ cutPolys)` returning an array of
 * disjoint convex CCW polygons suitable for direct fan-triangulation (handles
 * shared/touching edges and partial overlaps cleanly without bridge degeneracy).
 */
function subtractPolygonsToConvex2D(basePoly, cutPolys) {
  const base = ensureCCW(dedupeLoop(basePoly || [], 1e-4));
  if (base.length < 3) return [];
  let pieces;
  if (isConvexCCW(base)) {
    pieces = [base];
  } else {
    const tris = triangulatePolygon2D(base);
    pieces = [];
    for (let i = 0; i < tris.length; i += 3) {
      const tri = ensureCCW([tris[i], tris[i + 1], tris[i + 2]]);
      if (Math.abs(polygonSignedArea(tri)) > 1e-5) pieces.push(tri);
    }
  }
  if (pieces.length === 0) return [];

  for (const rawCut of cutPolys) {
    const cut = ensureCCW(dedupeLoop(rawCut || [], 1e-4));
    if (cut.length < 3) continue;
    let cutters;
    if (isConvexCCW(cut)) {
      cutters = [cut];
    } else {
      const cTris = triangulatePolygon2D(cut);
      cutters = [];
      for (let i = 0; i < cTris.length; i += 3) {
        const tri = ensureCCW([cTris[i], cTris[i + 1], cTris[i + 2]]);
        if (Math.abs(polygonSignedArea(tri)) > 1e-5) cutters.push(tri);
      }
    }

    for (const cPoly of cutters) {
      const cBox = polygonBounds2D(cPoly);
      const nextPieces = [];
      for (const p of pieces) {
        if (!boxesOverlap2D(polygonBounds2D(p), cBox, 1e-5)) {
          nextPieces.push(p);
          continue;
        }
        let rem = p;
        for (let i = 0; i < cPoly.length; i++) {
          if (!rem || rem.length < 3) break;
          const a = cPoly[i];
          const b = cPoly[(i + 1) % cPoly.length];
          const outPart = clipPolygonByHalfPlane2D(rem, a[0], a[1], b[0], b[1], false);
          if (outPart.length >= 3) nextPieces.push(outPart);
          rem = clipPolygonByHalfPlane2D(rem, a[0], a[1], b[0], b[1], true);
        }
      }
      pieces = nextPieces;
      if (pieces.length === 0) return [];
    }
  }
  return pieces;
}

/**
 * Tessellate a CadContour2D into a clean CCW 2D loop, optionally offset outward by `offsetMm`
 * (positive = larger / outward, negative = smaller / inset).
 */
export function tessellateContour2D(contour, offsetMm = 0, opts = {}) {
  if (!contour) return [];
  const arcSegs = opts.arcSegs || 14;
  const circleSegs = opts.circleSegs || 56;

  if (contour.shape === 'circle') {
    const r = Math.max(0.05, (contour.dia || 10) * 0.5 + offsetMm);
    const cx = contour.cx || 0;
    const cy = contour.cy || 0;
    const pts = [];
    for (let i = 0; i < circleSegs; i++) {
      const a = (i / circleSegs) * Math.PI * 2;
      pts.push([cx + Math.cos(a) * r, cy + Math.sin(a) * r]);
    }
    return pts;
  }

  if (contour.shape === 'rect') {
    const hw = Math.max(0.05, (contour.w || 20) * 0.5 + offsetMm);
    const hh = Math.max(0.05, (contour.h || 20) * 0.5 + offsetMm);
    const cx = contour.cx || 0;
    const cy = contour.cy || 0;
    const rawR = (contour.corner_rad || 0) > 0 ? Math.max(0, (contour.corner_rad || 0) + offsetMm) : 0;
    const r = Math.min(rawR, hw - 0.01, hh - 0.01);

    if (r <= 0.02) {
      return [
        [cx - hw, cy - hh],
        [cx + hw, cy - hh],
        [cx + hw, cy + hh],
        [cx - hw, cy + hh],
      ];
    }

    const corners = [
      { ox: cx + hw - r, oy: cy - hh + r, a0: -Math.PI * 0.5, a1: 0 },             // BR
      { ox: cx + hw - r, oy: cy + hh - r, a0: 0, a1: Math.PI * 0.5 },              // TR
      { ox: cx - hw + r, oy: cy + hh - r, a0: Math.PI * 0.5, a1: Math.PI },        // TL
      { ox: cx - hw + r, oy: cy - hh + r, a0: Math.PI, a1: Math.PI * 1.5 },        // BL
    ];
    const pts = [];
    for (const c of corners) {
      for (let i = 0; i <= arcSegs; i++) {
        const a = lerp(c.a0, c.a1, i / arcSegs);
        pts.push([c.ox + Math.cos(a) * r, c.oy + Math.sin(a) * r]);
      }
    }
    return dedupeLoop(pts);
  }

  if (contour.shape === 'slot') {
    const x1 = Array.isArray(contour.from) ? contour.from[0] : (contour.x1 ?? 0);
    const y1 = Array.isArray(contour.from) ? contour.from[1] : (contour.y1 ?? 0);
    const x2 = Array.isArray(contour.to) ? contour.to[0] : (contour.x2 ?? x1);
    const y2 = Array.isArray(contour.to) ? contour.to[1] : (contour.y2 ?? y1);
    const r = Math.max(0.05, (contour.width || 8) * 0.5 + offsetMm);
    const dx = x2 - x1;
    const dy = y2 - y1;
    const len = Math.hypot(dx, dy);
    if (len < 1e-4) {
      const pts = [];
      for (let i = 0; i < circleSegs; i++) {
        const a = (i / circleSegs) * Math.PI * 2;
        pts.push([x1 + Math.cos(a) * r, y1 + Math.sin(a) * r]);
      }
      return pts;
    }
    const ang = Math.atan2(dy, dx);
    const capSegs = Math.max(8, arcSegs);
    const pts = [];
    // Semicircle around end (x2, y2): ang - PI/2 -> ang + PI/2 (CCW)
    for (let i = 0; i <= capSegs; i++) {
      const a = ang - Math.PI * 0.5 + (i / capSegs) * Math.PI;
      pts.push([x2 + Math.cos(a) * r, y2 + Math.sin(a) * r]);
    }
    // Semicircle around start (x1, y1): ang + PI/2 -> ang + 3*PI/2 (CCW)
    for (let i = 0; i <= capSegs; i++) {
      const a = ang + Math.PI * 0.5 + (i / capSegs) * Math.PI;
      pts.push([x1 + Math.cos(a) * r, y1 + Math.sin(a) * r]);
    }
    return dedupeLoop(pts);
  }

  if (contour.shape === 'polygon' && Array.isArray(contour.pts) && contour.pts.length >= 3) {
    const base = ensureCCW(dedupeLoop(contour.pts));
    if (Math.abs(offsetMm) < 1e-5) return base;
    // Outward offset along average edge normals (clamped miter)
    const n = base.length;
    const out = [];
    for (let i = 0; i < n; i++) {
      const prev = base[(i + n - 1) % n];
      const cur = base[i];
      const next = base[(i + 1) % n];
      const e1x = cur[0] - prev[0], e1y = cur[1] - prev[1];
      const e2x = next[0] - cur[0], e2y = next[1] - cur[1];
      const l1 = Math.hypot(e1x, e1y) || 1;
      const l2 = Math.hypot(e2x, e2y) || 1;
      // Outward normal for CCW edge (dx, dy) is (dy, -dx)
      const n1x = e1y / l1, n1y = -e1x / l1;
      const n2x = e2y / l2, n2y = -e2x / l2;
      let bx = n1x + n2x, by = n1y + n2y;
      const bl = Math.hypot(bx, by);
      if (bl < 1e-4) {
        bx = n1x; by = n1y;
      } else {
        bx /= bl; by /= bl;
      }
      const dot = clamp(bx * n1x + by * n1y, 0.35, 1.0);
      const dist = offsetMm / dot;
      out.push([cur[0] + bx * dist, cur[1] + by * dist]);
    }
    return dedupeLoop(out);
  }

  return [];
}

function cross2D(ax, ay, bx, by, cx, cy) {
  return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax);
}

function pointInTri2D(px, py, ax, ay, bx, by, cx, cy) {
  const c1 = cross2D(ax, ay, bx, by, px, py);
  const c2 = cross2D(bx, by, cx, cy, px, py);
  const c3 = cross2D(cx, cy, ax, ay, px, py);
  return c1 >= -1e-9 && c2 >= -1e-9 && c3 >= -1e-9;
}

/**
 * Bridge a single CW hole loop into a CCW outer loop using Eberly's rightmost-vertex method.
 */
function bridgeHoleIntoOuter(outer, holeCW) {
  const hn = holeCW.length;
  // 1. Find rightmost vertex M of hole
  let mIdx = 0;
  for (let i = 1; i < hn; i++) {
    if (holeCW[i][0] > holeCW[mIdx][0] || (holeCW[i][0] === holeCW[mIdx][0] && holeCW[i][1] < holeCW[mIdx][1])) {
      mIdx = i;
    }
  }
  const mx = holeCW[mIdx][0];
  const my = holeCW[mIdx][1];

  // 2. Cast ray (+X) from M to find closest intersection with outer edges
  const on = outer.length;
  let bestT = Infinity;
  let bestEdgeIdx = -1;
  let ix = mx;

  for (let i = 0; i < on; i++) {
    const a = outer[i];
    const b = outer[(i + 1) % on];
    // Edge must straddle y = my (with one strictly > or >= to avoid double-hit)
    if ((a[1] <= my && b[1] > my) || (b[1] <= my && a[1] > my)) {
      const t = (my - a[1]) / (b[1] - a[1]);
      const xHit = a[0] + t * (b[0] - a[0]);
      if (xHit >= mx - 1e-7 && xHit - mx < bestT) {
        bestT = xHit - mx;
        bestEdgeIdx = i;
        ix = xHit;
      }
    } else if (Math.abs(a[1] - my) < 1e-7 && a[0] >= mx - 1e-7) {
      if (a[0] - mx < bestT) {
        bestT = a[0] - mx;
        bestEdgeIdx = i;
        ix = a[0];
      }
    }
  }

  if (bestEdgeIdx === -1) {
    // Fallback: connect to closest outer vertex
    let bestD = Infinity;
    let bestV = 0;
    for (let i = 0; i < on; i++) {
      const d = Math.hypot(outer[i][0] - mx, outer[i][1] - my);
      if (d < bestD) { bestD = d; bestV = i; }
    }
    return spliceBridge(outer, bestV, holeCW, mIdx);
  }

  // 3. Pick endpoint P of hit edge with larger X (mutually visible candidate)
  const a = outer[bestEdgeIdx];
  const b = outer[(bestEdgeIdx + 1) % on];
  let pIdx = a[0] >= b[0] ? bestEdgeIdx : (bestEdgeIdx + 1) % on;

  // If intersection hits exact vertex A
  if (Math.hypot(a[0] - ix, a[1] - my) < 1e-6) {
    pIdx = bestEdgeIdx;
  } else {
    // Check if any reflex vertex R of outer lies strictly inside triangle (M, I, P)
    const px = outer[pIdx][0], py = outer[pIdx][1];
    // Ensure triangle winding for pointInTri2D is CCW
    const triArea = cross2D(mx, my, ix, my, px, py);
    const tAx = mx, tAy = my;
    const tBx = triArea >= 0 ? ix : px, tBy = triArea >= 0 ? my : py;
    const tCx = triArea >= 0 ? px : ix, tCy = triArea >= 0 ? py : my;

    let bestAngle = Infinity;
    let bestDist = Infinity;
    let chosen = pIdx;

    for (let i = 0; i < on; i++) {
      if (i === pIdx) continue;
      const v = outer[i];
      if (v[0] < mx - 1e-7) continue;
      const prev = outer[(i + on - 1) % on];
      const next = outer[(i + 1) % on];
      // Check reflex vertex in CCW polygon (cross < 0)
      if (cross2D(prev[0], prev[1], v[0], v[1], next[0], next[1]) >= 1e-7) continue;
      if (Math.abs(triArea) > 1e-9 && pointInTri2D(v[0], v[1], tAx, tAy, tBx, tBy, tCx, tCy)) {
        const ang = Math.abs(Math.atan2(v[1] - my, v[0] - mx));
        const dist = Math.hypot(v[0] - mx, v[1] - my);
        if (ang < bestAngle - 1e-6 || (Math.abs(ang - bestAngle) <= 1e-6 && dist < bestDist)) {
          bestAngle = ang;
          bestDist = dist;
          chosen = i;
        }
      }
    }
    pIdx = chosen;
  }

  return spliceBridge(outer, pIdx, holeCW, mIdx);
}

function spliceBridge(outer, pIdx, holeCW, mIdx) {
  const hn = holeCW.length;
  const merged = [];
  for (let i = 0; i <= pIdx; i++) merged.push(outer[i]);
  for (let k = 0; k < hn; k++) merged.push(holeCW[(mIdx + k) % hn]);
  merged.push(holeCW[mIdx]);
  merged.push(outer[pIdx]);
  for (let i = pIdx + 1; i < outer.length; i++) merged.push(outer[i]);
  return merged;
}

/**
 * Triangulate a 2D polygon with optional interior holes into flat triangle vertex list
 * `[[x0,y0], [x1,y1], [x2,y2], ...]` (every triple is CCW).
 */
export function triangulatePolygon2D(outerPts, holeLoops = []) {
  let poly = ensureCCW(dedupeLoop(outerPts));
  if (poly.length < 3) return [];

  // Filter & sort holes by descending rightmost X so bridges never intersect subsequent holes
  const validHoles = [];
  for (const h of holeLoops) {
    const clean = ensureCW(dedupeLoop(h));
    if (clean.length < 3) continue;
    let maxX = -Infinity;
    for (const p of clean) if (p[0] > maxX) maxX = p[0];
    validHoles.push({ pts: clean, maxX });
  }
  validHoles.sort((a, b) => b.maxX - a.maxX);

  for (const h of validHoles) {
    poly = bridgeHoleIntoOuter(poly, h.pts);
  }

  // Ear-clipping on merged simple polygon (index list into `poly`)
  const indices = poly.map((_, i) => i);
  const tris = [];
  let guard = indices.length * indices.length + 100;

  while (indices.length > 3 && guard-- > 0) {
    const m = indices.length;
    let earFound = false;

    for (let i = 0; i < m; i++) {
      const iPrev = indices[(i + m - 1) % m];
      const iCur = indices[i];
      const iNext = indices[(i + 1) % m];
      const a = poly[iPrev];
      const b = poly[iCur];
      const c = poly[iNext];

      const area = cross2D(a[0], a[1], b[0], b[1], c[0], c[1]);
      if (area <= 1e-9) {
        // Collinear or reflex; remove zero-area spike if collinear with identical endpoints
        if (Math.abs(area) <= 1e-9 && Math.hypot(a[0] - c[0], a[1] - c[1]) < 1e-7) {
          indices.splice(i, 1);
          earFound = true;
          break;
        }
        continue;
      }

      let containsAny = false;
      for (let j = 0; j < m; j++) {
        const idx = indices[j];
        if (idx === iPrev || idx === iCur || idx === iNext) continue;
        const p = poly[idx];
        // Ignore bridge duplicate vertices coinciding with ear corners
        if (
          (Math.abs(p[0] - a[0]) < 1e-7 && Math.abs(p[1] - a[1]) < 1e-7) ||
          (Math.abs(p[0] - b[0]) < 1e-7 && Math.abs(p[1] - b[1]) < 1e-7) ||
          (Math.abs(p[0] - c[0]) < 1e-7 && Math.abs(p[1] - c[1]) < 1e-7)
        ) {
          continue;
        }
        if (pointInTri2D(p[0], p[1], a[0], a[1], b[0], b[1], c[0], c[1])) {
          containsAny = true;
          break;
        }
      }

      if (!containsAny) {
        tris.push(a, b, c);
        indices.splice(i, 1);
        earFound = true;
        break;
      }
    }

    if (!earFound) {
      // Relaxed collinear pruning pass to recover from tight tangential bridges
      let pruned = false;
      for (let i = 0; i < indices.length; i++) {
        const a = poly[indices[(i + indices.length - 1) % indices.length]];
        const b = poly[indices[i]];
        const c = poly[indices[(i + 1) % indices.length]];
        if (Math.abs(cross2D(a[0], a[1], b[0], b[1], c[0], c[1])) < 1e-5) {
          indices.splice(i, 1);
          pruned = true;
          break;
        }
      }
      if (!pruned) {
        // Clip shallowest convex ear to guarantee termination
        let bestI = 0, bestArea = -Infinity;
        for (let i = 0; i < indices.length; i++) {
          const a = poly[indices[(i + indices.length - 1) % indices.length]];
          const b = poly[indices[i]];
          const c = poly[indices[(i + 1) % indices.length]];
          const ar = cross2D(a[0], a[1], b[0], b[1], c[0], c[1]);
          if (ar > bestArea) { bestArea = ar; bestI = i; }
        }
        const m2 = indices.length;
        tris.push(
          poly[indices[(bestI + m2 - 1) % m2]],
          poly[indices[bestI]],
          poly[indices[(bestI + 1) % m2]]
        );
        indices.splice(bestI, 1);
      }
    }
  }

  if (indices.length === 3) {
    const a = poly[indices[0]], b = poly[indices[1]], c = poly[indices[2]];
    if (cross2D(a[0], a[1], b[0], b[1], c[0], c[1]) > 1e-9) {
      tris.push(a, b, c);
    }
  }
  return tris;
}

/* ===== MESH ACCUMULATOR HELPER ===== */

class MeshBuilder {
  constructor(edgeColor) {
    this.tris = [];
    this.edges = [];
    this.ec = edgeColor;
  }

  addTri(ax, ay, az, nax, nay, naz, bx, by, bz, nbx, nby, nbz, cx, cy, cz, ncx, ncy, ncz, col) {
    const [r, g, b] = col;
    this.tris.push(
      ax, ay, az, nax, nay, naz, r, g, b,
      bx, by, bz, nbx, nby, nbz, r, g, b,
      cx, cy, cz, ncx, ncy, ncz, r, g, b
    );
  }

  addFlatTri(ax, ay, az, bx, by, bz, cx, cy, cz, nx, ny, nz, col) {
    this.addTri(ax, ay, az, nx, ny, nz, bx, by, bz, nx, ny, nz, cx, cy, cz, nx, ny, nz, col);
  }

  addFlatQuad(ax, ay, az, bx, by, bz, cx, cy, cz, dx, dy, dz, nx, ny, nz, col) {
    this.addFlatTri(ax, ay, az, bx, by, bz, cx, cy, cz, nx, ny, nz, col);
    this.addFlatTri(ax, ay, az, cx, cy, cz, dx, dy, dz, nx, ny, nz, col);
  }

  addEdge(ax, ay, az, bx, by, bz, col = this.ec) {
    const [r, g, b] = col;
    this.edges.push(ax, ay, az, r, g, b, bx, by, bz, r, g, b);
  }

  addEdgeLoop2D(pts, z, col = this.ec) {
    const n = pts.length;
    for (let i = 0; i < n; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      this.addEdge(a[0], a[1], z, b[0], b[1], z, col);
    }
  }

  /**
   * Add a horizontal triangulated face at elevation `z`.
   * `up = true` -> +Z normal (CCW); `up = false` -> -Z normal (reversed winding).
   */
  addHorizontalFace(outerCCW, holesCCW, z, up, col) {
    const tris = triangulatePolygon2D(outerCCW, holesCCW);
    const nz = up ? 1 : -1;
    for (let i = 0; i < tris.length; i += 3) {
      const a = tris[i], b = tris[i + 1], c = tris[i + 2];
      if (up) {
        this.addFlatTri(a[0], a[1], z, b[0], b[1], z, c[0], c[1], z, 0, 0, nz, col);
      } else {
        this.addFlatTri(a[0], a[1], z, c[0], c[1], z, b[0], b[1], z, 0, 0, nz, col);
      }
    }
  }

  /**
   * Fan-triangulate a convex CCW 2D polygon at elevation `z`.
   */
  addConvexFace(polyCCW, z, up, col) {
    if (!polyCCW || polyCCW.length < 3) return;
    const nz = up ? 1 : -1;
    const a = polyCCW[0];
    for (let i = 1; i + 1 < polyCCW.length; i++) {
      const b = polyCCW[i];
      const c = polyCCW[i + 1];
      if (up) {
        this.addFlatTri(a[0], a[1], z, b[0], b[1], z, c[0], c[1], z, 0, 0, nz, col);
      } else {
        this.addFlatTri(a[0], a[1], z, c[0], c[1], z, b[0], b[1], z, 0, 0, nz, col);
      }
    }
  }

  /**
   * Emit a horizontal face for `outerCCW \ (∪ cutouts)` at elevation `z`.
   * Uses fast hole-bridging when cutouts are strictly interior and pairwise disjoint,
   * and falls back to exact convex half-plane subtraction when edges touch or overlap
   * (e.g. partial-side outer trims, flush steps, or overlapping multi-tier outer profiles).
   */
  addHorizontalDifferenceFace(outerCCW, cutouts, z, up, col) {
    const outer = ensureCCW(dedupeLoop(outerCCW || [], 1e-4));
    if (outer.length < 3) return;
    const oBox = polygonBounds2D(outer);
    const activeCutouts = [];
    for (const c of cutouts || []) {
      const clean = ensureCCW(dedupeLoop(c || [], 1e-4));
      if (clean.length < 3) continue;
      if (!boxesOverlap2D(oBox, polygonBounds2D(clean), 1e-4)) continue;
      activeCutouts.push(clean);
    }
    if (activeCutouts.length === 0) {
      this.addHorizontalFace(outer, [], z, up, col);
      return;
    }

    let allStrictAndDisjoint = true;
    for (let i = 0; i < activeCutouts.length; i++) {
      if (!isStrictlyInside2D(activeCutouts[i], outer, 1e-3)) {
        allStrictAndDisjoint = false;
        break;
      }
      const bi = polygonBounds2D(activeCutouts[i]);
      for (let j = i + 1; j < activeCutouts.length; j++) {
        if (boxesOverlap2D(bi, polygonBounds2D(activeCutouts[j]), 1e-3)) {
          allStrictAndDisjoint = false;
          break;
        }
      }
      if (!allStrictAndDisjoint) break;
    }

    if (allStrictAndDisjoint) {
      this.addHorizontalFace(outer, activeCutouts, z, up, col);
      return;
    }

    const pieces = subtractPolygonsToConvex2D(outer, activeCutouts);
    for (const p of pieces) {
      this.addConvexFace(p, z, up, col);
    }
  }

  /**
   * Extrude a CCW 2D loop vertically between `zBot` and `zTop`.
   * - `outward = true`: exterior wall (normal points outward from CCW loop, e.g. outer part / boss).
   * - `outward = false`: interior cavity wall (normal points inward, e.g. pocket / hole).
   * Automatically uses smooth vertex normals across shallow curved arcs (< 35 deg corner)
   * and crisp faceted normals across sharp 90-deg corners!
   */
  addExtrudedWall(loopCCW, zBot, zTop, outward, col, emitVerticalCreases = false) {
    if (zTop <= zBot + 1e-4) return;
    const pts = ensureCCW(loopCCW);
    const n = pts.length;
    if (n < 3) return;
    const sign = outward ? 1 : -1;

    // Precompute edge normals
    const edgeN = new Array(n);
    for (let i = 0; i < n; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const dx = b[0] - a[0];
      const dy = b[1] - a[1];
      const len = Math.hypot(dx, dy) || 1;
      // For CCW loop, outward normal is (+dy/len, -dx/len)
      edgeN[i] = [(dy / len) * sign, (-dx / len) * sign];
    }

    for (let i = 0; i < n; i++) {
      const a = pts[i];
      const b = pts[(i + 1) % n];
      const nCur = edgeN[i];
      const nPrev = edgeN[(i + n - 1) % n];
      const nNext = edgeN[(i + 1) % n];

      // Smooth normal at vertex A if angle to prev edge is smooth (dot > 0.80, i.e. < ~37 deg)
      let nax = nCur[0], nay = nCur[1];
      const sharpA = nCur[0] * nPrev[0] + nCur[1] * nPrev[1] < 0.80;
      if (!sharpA) {
        nax = nCur[0] + nPrev[0];
        nay = nCur[1] + nPrev[1];
        const l = Math.hypot(nax, nay) || 1;
        nax /= l; nay /= l;
      } else if (emitVerticalCreases) {
        this.addEdge(a[0], a[1], zBot, a[0], a[1], zTop);
      }

      let nbx = nCur[0], nby = nCur[1];
      const sharpB = nCur[0] * nNext[0] + nCur[1] * nNext[1] < 0.80;
      if (!sharpB) {
        nbx = nCur[0] + nNext[0];
        nby = nCur[1] + nNext[1];
        const l = Math.hypot(nbx, nby) || 1;
        nbx /= l; nby /= l;
      }

      if (outward) {
        // CCW outward winding: (a, zBot) -> (b, zBot) -> (b, zTop) -> (a, zTop)
        this.addTri(a[0], a[1], zBot, nax, nay, 0, b[0], b[1], zBot, nbx, nby, 0, b[0], b[1], zTop, nbx, nby, 0, col);
        this.addTri(a[0], a[1], zBot, nax, nay, 0, b[0], b[1], zTop, nbx, nby, 0, a[0], a[1], zTop, nax, nay, 0, col);
      } else {
        // CCW inward winding: (b, zBot) -> (a, zBot) -> (a, zTop) -> (b, zTop)
        this.addTri(b[0], b[1], zBot, nbx, nby, 0, a[0], a[1], zBot, nax, nay, 0, a[0], a[1], zTop, nax, nay, 0, col);
        this.addTri(b[0], b[1], zBot, nbx, nby, 0, a[0], a[1], zTop, nax, nay, 0, b[0], b[1], zTop, nbx, nby, 0, col);
      }
    }
  }

  /**
   * Add a 45-degree beveled chamfer ribbon between two matching-length CCW loops
   * (`lowerPts` at `zLower` and `upperPts` at `zUpper`).
   * `outward = true` for outer perimeter bevels (upper is inset); `outward = false` for inner pocket bevels (upper is outset).
   */
  addChamferRibbon(lowerPts, zLower, upperPts, zUpper, outward, col) {
    const n = Math.min(lowerPts.length, upperPts.length);
    if (n < 3) return;
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      const la = lowerPts[i], lb = lowerPts[j];
      const ua = upperPts[i], ub = upperPts[j];
      // Outward/inward bevel normal computed from cross product of quad edges
      const ux = lb[0] - la[0], uy = lb[1] - la[1], uz = 0;
      const vx = ua[0] - la[0], vy = ua[1] - la[1], vz = zUpper - zLower;
      let nx = uy * vz - uz * vy;
      let ny = uz * vx - ux * vz;
      let nz = ux * vy - uy * vx;
      if (!outward) { nx = -nx; ny = -ny; nz = -nz; }
      const len = Math.hypot(nx, ny, nz) || 1;
      nx /= len; ny /= len; nz /= len;
      if (nz < 0) { nx = -nx; ny = -ny; nz = -nz; }

      if (outward) {
        this.addFlatQuad(la[0], la[1], zLower, lb[0], lb[1], zLower, ub[0], ub[1], zUpper, ua[0], ua[1], zUpper, nx, ny, nz, col);
      } else {
        this.addFlatQuad(lb[0], lb[1], zLower, la[0], la[1], zLower, ua[0], ua[1], zUpper, ub[0], ub[1], zUpper, nx, ny, nz, col);
      }
    }
  }

  addSolidBox(x0, x1, y0, y1, z0, z1, col, emitEdges = true) {
    // +Z top
    this.addFlatQuad(x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1, 0, 0, 1, col);
    // -Z bottom
    this.addFlatQuad(x0, y1, z0, x1, y1, z0, x1, y0, z0, x0, y0, z0, 0, 0, -1, col);
    // +X east
    this.addFlatQuad(x1, y0, z0, x1, y1, z0, x1, y1, z1, x1, y0, z1, 1, 0, 0, col);
    // -X west
    this.addFlatQuad(x0, y1, z0, x0, y0, z0, x0, y0, z1, x0, y1, z1, -1, 0, 0, col);
    // +Y north
    this.addFlatQuad(x1, y1, z0, x0, y1, z0, x0, y1, z1, x1, y1, z1, 0, 1, 0, col);
    // -Y south
    this.addFlatQuad(x0, y0, z0, x1, y0, z0, x1, y0, z1, x0, y0, z1, 0, -1, 0, col);

    if (emitEdges) {
      const e = [
        [x0, y0, z0, x1, y0, z0], [x1, y0, z0, x1, y1, z0], [x1, y1, z0, x0, y1, z0], [x0, y1, z0, x0, y0, z0],
        [x0, y0, z1, x1, y0, z1], [x1, y0, z1, x1, y1, z1], [x1, y1, z1, x0, y1, z1], [x0, y1, z1, x0, y0, z1],
        [x0, y0, z0, x0, y0, z1], [x1, y0, z0, x1, y0, z1], [x1, y1, z0, x1, y1, z1], [x0, y1, z0, x0, y1, z1],
      ];
      for (const s of e) this.addEdge(s[0], s[1], s[2], s[3], s[4], s[5]);
    }
  }

  finish() {
    return {
      triData: new Float32Array(this.tris),
      triCount: this.tris.length / 9,
      edgeData: new Float32Array(this.edges),
      edgeCount: this.edges.length / 6,
    };
  }
}

/* ===== 3-AXIS MILL PROGRESSIVE CAD SOLID BUILDER ===== */

function contourSignature(c) {
  if (!c) return '';
  if (c.shape === 'rect') return `r:${(c.cx || 0).toFixed(2)},${(c.cy || 0).toFixed(2)},${(c.w || 0).toFixed(2)},${(c.h || 0).toFixed(2)},${(c.corner_rad || 0).toFixed(2)}`;
  if (c.shape === 'circle') return `c:${(c.cx || 0).toFixed(2)},${(c.cy || 0).toFixed(2)},${(c.dia || 0).toFixed(2)}`;
  if (c.shape === 'slot') {
    const x1 = Array.isArray(c.from) ? c.from[0] : (c.x1 ?? 0);
    const y1 = Array.isArray(c.from) ? c.from[1] : (c.y1 ?? 0);
    const x2 = Array.isArray(c.to) ? c.to[0] : (c.x2 ?? x1);
    const y2 = Array.isArray(c.to) ? c.to[1] : (c.y2 ?? y1);
    return `s:${Number(x1).toFixed(2)},${Number(y1).toFixed(2)},${Number(x2).toFixed(2)},${Number(y2).toFixed(2)},${Number(c.width || 0).toFixed(2)}`;
  }
  if (Array.isArray(c.pts) && c.pts.length > 0) {
    // Include actual coordinates so distinct polygons/slots with the same vertex count never collide in pocketsMap
    const coords = c.pts.map((p) => `${Number(p[0]).toFixed(2)},${Number(p[1]).toFixed(2)}`).join(';');
    return `p:${c.pts.length}:${coords}`;
  }
  return 'p:0';
}

function getEdgeColor(theme) {
  return theme === 'light' ? [0.12, 0.17, 0.24] : [0.10, 0.15, 0.22];
}

function isAllFourSidesOpen(openSides) {
  if (!Array.isArray(openSides) || openSides.length < 4) return false;
  const s = new Set(openSides.map((x) => String(x).toLowerCase()));
  return s.has('-x') && s.has('+x') && s.has('-y') && s.has('+y');
}

function loopCoveredByLoop2D(innerLoop, outerLoop, tol = 0.05) {
  if (!Array.isArray(innerLoop) || innerLoop.length < 3) return false;
  if (!Array.isArray(outerLoop) || outerLoop.length < 3) return false;
  return innerLoop.every((pt) => pointInPolygonOrOnEdge2D(pt[0], pt[1], outerLoop, tol));
}

function withEffectivePocketCornerRad(boundary, toolRad, openSides) {
  if (!boundary || boundary.shape !== 'rect') return boundary;
  if (isAllFourSidesOpen(openSides)) return boundary;
  const tr = Math.max(0, Number(toolRad) || 0);
  const rawCr = Math.max(0, Number(boundary.corner_rad) || 0);
  const maxR = Math.max(0, Math.min(boundary.w || 0, boundary.h || 0) * 0.5 - 0.01);
  const effR = Math.min(Math.max(rawCr, tr), maxR);
  if (effR <= rawCr + 1e-6) return boundary;
  return { ...boundary, corner_rad: effR };
}

/**
 * Evaluate active CAD events up to `fullCount` into clean analytical 2D/3D B-Rep state.
 * Shared by both the WebGL 3D solid builder (`buildCadMillMesh`) and the analytical 2D Canvas
 * fallback renderer so holes, slots, pockets, end-mill corner fillets, and countersinks match
 * identically whether WebGL is active or unavailable.
 */
export function evaluateCadMillState(cad, M, fullCount) {
  const [xMin, yMin, zMin] = cad.stock_min || M.stock_min;
  const [xMax, yMax, zMax] = cad.stock_max || M.stock_max;

  const events = Array.isArray(cad.events) ? cad.events : [];
  const activeEvents = events.filter((ev) => (ev.at_segment ?? 0) <= fullCount);

  if (cad.stock_form === 'cylinder_x') {
    return {
      stockForm: 'cylinder_x',
      xMin, yMin, zMin, xMax, yMax, zMax,
      activeEvents,
    };
  }

  // 1. Reduce active events into clean geometric state at `fullCount`
  let zTop = zMax;
  let wasFaced = false;
  const isSameSide = Boolean(cad.inherited_same_side);
  const outerProfilesMap = new Map(); // sig -> { contour, zBottom, wallAlw, edgeBreak }
  const pocketsMap = new Map(); // sig -> { boundary, wallAlw, zFloor, toolRad, islands: Map<sig, {contour, wallAlw}>, edgeBreak: 0 }
  let unmatchedOuterEdgeBreak = 0;
  const holesMap = new Map(); // "x,y" -> composite hole

  const seedTopDownInheritedPocket = (ip) => {
    if (!ip || !ip.boundary) return;
    const sig = contourSignature(ip.boundary);
    const zFloor = typeof ip.z_bottom === 'number' ? ip.z_bottom : zMin;
    const openSides = Array.isArray(ip.open_sides) ? ip.open_sides : [];
    let pkt = pocketsMap.get(sig);
    if (!pkt) {
      pkt = {
        boundary: ip.boundary,
        wallAlw: 0,
        zFloor,
        toolRad: 0,
        openSides,
        islands: new Map(),
        edgeBreak: 0,
      };
      pocketsMap.set(sig, pkt);
    } else {
      pkt.zFloor = Math.min(pkt.zFloor, zFloor);
      pkt.wallAlw = 0;
      if (openSides.length > pkt.openSides.length) pkt.openSides = openSides;
    }
    if (Array.isArray(ip.islands)) {
      for (const isl of ip.islands) {
        const isig = contourSignature(isl);
        if (!pkt.islands.has(isig)) {
          pkt.islands.set(isig, { contour: isl, wallAlw: 0 });
        }
      }
    }
  };

  // Seed same-side top-down inherited pockets (and optional explicit inherited_top_pockets)
  if (Array.isArray(cad.inherited_top_pockets)) {
    for (const tp of cad.inherited_top_pockets) seedTopDownInheritedPocket(tp);
  }
  if (isSameSide && Array.isArray(cad.inherited_bottom_pockets)) {
    for (const bp of cad.inherited_bottom_pockets) seedTopDownInheritedPocket(bp);
  }

  // Seed same-side inherited blind holes (top-down from z_top by depth).
  // Flipped underside blind holes (!isSameSide) are classified separately onto the underside.
  if (isSameSide && Array.isArray(cad.inherited_blind_holes)) {
    for (const ih of cad.inherited_blind_holes) {
      if (!ih || !(ih.dia > 0.2) || !(ih.depth > 0.05)) continue;
      const hx = ih.x || 0;
      const hy = ih.y || 0;
      const key = `${Math.round(hx * 20) / 20},${Math.round(hy * 20) / 20}`;
      const fixedBotZ = typeof ih.z_top === 'number' ? ih.z_top - ih.depth : null;
      const tipAng = ih.tip_angle_deg || 118;
      const stepRec = {
        dia: ih.dia,
        depth: ih.depth,
        zTop: typeof ih.z_top === 'number' ? ih.z_top : null,
        tipAngle: tipAng,
        isTapped: Boolean(ih.is_tapped),
        fixedBotZ,
      };
      const existing = holesMap.get(key);
      if (!existing) {
        holesMap.set(key, {
          x: hx,
          y: hy,
          zTop: typeof ih.z_top === 'number' ? ih.z_top : zTop,
          spotDia: 0,
          spotDepth: 0,
          spotAngle: 90,
          cylDia: ih.dia,
          cylDepth: ih.depth,
          tipAngle: tipAng,
          isTapped: Boolean(ih.is_tapped),
          fixedBotZ,
          cylSteps: [stepRec],
        });
      } else {
        existing.cylSteps.push(stepRec);
        if (ih.dia > existing.cylDia) existing.cylDia = ih.dia;
        if (ih.depth > existing.cylDepth) existing.cylDepth = ih.depth;
        if (fixedBotZ != null) {
          existing.fixedBotZ = existing.fixedBotZ != null ? Math.min(existing.fixedBotZ, fixedBotZ) : fixedBotZ;
        }
      }
    }
  }

  for (const ev of activeEvents) {
    if (ev.kind === 'face') {
      if (typeof ev.z_new === 'number' && ev.z_new < zTop) {
        zTop = ev.z_new;
        wasFaced = true;
      }
    } else if (ev.kind === 'outer_profile' && ev.contour) {
      const sig = contourSignature(ev.contour);
      const alw = Math.max(0, ev.wall_alw || 0);
      const zb = typeof ev.z_bottom === 'number' ? ev.z_bottom : zMin;
      const existing = outerProfilesMap.get(sig);
      if (!existing) {
        outerProfilesMap.set(sig, { contour: ev.contour, zBottom: zb, wallAlw: alw, edgeBreak: 0 });
      } else {
        existing.zBottom = Math.min(existing.zBottom, zb);
        existing.wallAlw = Math.min(existing.wallAlw, alw);
      }
    } else if (ev.kind === 'pocket' && ev.boundary) {
      const sig = contourSignature(ev.boundary);
      const wallAlw = Math.max(0, ev.wall_alw || 0);
      const floorAlw = Math.max(0, ev.floor_alw || 0);
      const toolRad = Math.max(0, Number(ev.tool_rad) || 0);
      const openSides = Array.isArray(ev.open_sides) ? ev.open_sides : [];
      const effFloor = (typeof ev.z_bottom === 'number' ? ev.z_bottom : zTop - 5) + floorAlw;
      let pkt = pocketsMap.get(sig);
      if (!pkt) {
        pkt = {
          boundary: ev.boundary,
          wallAlw,
          zFloor: effFloor,
          toolRad,
          openSides,
          islands: new Map(),
          edgeBreak: 0,
        };
        pocketsMap.set(sig, pkt);
      } else {
        pkt.zFloor = Math.min(pkt.zFloor, effFloor);
        pkt.wallAlw = Math.min(pkt.wallAlw, wallAlw);
        if (toolRad > 0) {
          pkt.toolRad = pkt.toolRad > 0 ? Math.min(pkt.toolRad, toolRad) : toolRad;
        }
        if (openSides.length > pkt.openSides.length) {
          pkt.openSides = openSides;
        }
      }
      if (Array.isArray(ev.islands)) {
        for (const isl of ev.islands) {
          const isig = contourSignature(isl);
          const curIsl = pkt.islands.get(isig);
          if (!curIsl) {
            pkt.islands.set(isig, { contour: isl, wallAlw });
          } else {
            curIsl.wallAlw = Math.min(curIsl.wallAlw, wallAlw);
          }
        }
      }
    } else if (ev.kind === 'edge_break' && ev.contour) {
      const sz = Math.max(0, ev.size || 0);
      if (sz <= 0.01) continue;
      if (ev.side === 'inside') {
        const sig = contourSignature(ev.contour);
        const pkt = pocketsMap.get(sig);
        if (pkt) {
          pkt.edgeBreak = Math.max(pkt.edgeBreak, sz);
        } else if (ev.contour.shape === 'circle') {
          // Orbital countersink on a drilled hole (e.g. Group A orbital CSK):
          // match against holesMap so the 90-deg bevel ring visibly renders in CAD Solid!
          const cxE = ev.contour.cx || 0;
          const cyE = ev.contour.cy || 0;
          const hKey = `${Math.round(cxE * 20) / 20},${Math.round(cyE * 20) / 20}`;
          let h = holesMap.get(hKey);
          if (!h) {
            for (const cand of holesMap.values()) {
              if (Math.hypot(cand.x - cxE, cand.y - cyE) <= 0.15) {
                h = cand;
                break;
              }
            }
          }
          if (h) {
            const baseDia = Math.max(h.cylDia || 0, ev.contour.dia || 0);
            const cskTopDia = baseDia + 2 * sz;
            if (cskTopDia > h.spotDia) {
              h.spotDia = cskTopDia;
              h.spotDepth = Math.max(h.spotDepth, sz);
              h.spotAngle = 90;
            }
          }
        }
      } else {
        const sig = contourSignature(ev.contour);
        const op = outerProfilesMap.get(sig);
        if (op) {
          op.edgeBreak = Math.max(op.edgeBreak, sz);
        } else {
          unmatchedOuterEdgeBreak = Math.max(unmatchedOuterEdgeBreak, sz);
        }
      }
    } else if (ev.kind === 'hole') {
      const hx = ev.x || 0;
      const hy = ev.y || 0;
      const key = `${Math.round(hx * 20) / 20},${Math.round(hy * 20) / 20}`;
      let h = holesMap.get(key);
      if (!h) {
        h = {
          x: hx,
          y: hy,
          zTop: typeof ev.z_top === 'number' ? ev.z_top : zTop,
          spotDia: 0,
          spotDepth: 0,
          spotAngle: 90,
          cylDia: 0,
          cylDepth: 0,
          tipAngle: 118,
          isTapped: false,
          fixedBotZ: null,
          cylSteps: [],
        };
        holesMap.set(key, h);
      }
      const d = ev.dia || 5;
      const dep = Math.max(0.1, ev.depth || 5);
      const kind = ev.hole_kind || 'drill';
      if (kind === 'spot' || kind === 'countersink') {
        // Effective top bevel diameter at zTop for 90 deg cone is min(toolDia, 2*depth)
        const ang = ev.tip_angle_deg || 90;
        const coneTopDia = Math.min(d, 2 * dep * Math.tan(((ang * 0.5) * Math.PI) / 180));
        if (coneTopDia > h.spotDia) {
          h.spotDia = coneTopDia;
          h.spotDepth = dep;
          h.spotAngle = ang;
        }
      } else {
        const stepTipAngle = ev.tip_angle_deg || (kind === 'drill' ? 118 : 180);
        const stepTapped = kind === 'tap';
        h.cylSteps.push({
          dia: d,
          depth: dep,
          zTop: typeof ev.z_top === 'number' ? ev.z_top : null,
          tipAngle: stepTipAngle,
          isTapped: stepTapped,
          fixedBotZ: null,
        });
        if (d > h.cylDia) h.cylDia = d;
        if (dep > h.cylDepth) {
          h.cylDepth = dep;
          h.tipAngle = stepTipAngle;
          h.fixedBotZ = null;
        }
        if (stepTapped) h.isTapped = true;
      }
    }
  }

  // Clamp zTop cleanly
  zTop = clamp(zTop, zMin + 0.5, zMax);

  // Stock rectangular loop (CCW)
  const stockRect = [
    [xMin, yMin],
    [xMax, yMin],
    [xMax, yMax],
    [xMin, yMax],
  ];

  // Collect ALL outer silhouette constraints (current setup multi-tier outer_profiles + inherited_outers / inherited_outer)
  const inheritedSplitZ =
    typeof cad.inherited_z_split === 'number'
      ? clamp(cad.inherited_z_split, zMin, zMax)
      : (isSameSide ? zMin : 0.0);

  const outerConstraints = [];
  for (const op of outerProfilesMap.values()) {
    const loop = tessellateContour2D(op.contour, op.wallAlw, { arcSegs: 14, circleSegs: 56 });
    if (loop.length < 3) continue;
    const zb = clamp(op.zBottom, zMin, zTop);
    if (zTop - zb <= 0.05) continue;
    outerConstraints.push({
      loop: ensureCCW(loop),
      contour: op.contour,
      wallAlw: op.wallAlw,
      zBot: zb,
      zTop,
      edgeBreak: op.edgeBreak,
      source: 'current',
    });
  }

  const rawInheritedOuters =
    Array.isArray(cad.inherited_outers) && cad.inherited_outers.length > 0
      ? cad.inherited_outers
      : cad.inherited_outer
        ? [{ contour: cad.inherited_outer }]
        : [];

  for (const item of rawInheritedOuters) {
    if (!item) continue;
    const contour = item.contour || (item.shape ? item : null);
    if (!contour) continue;
    const alw = Math.max(0, item.wall_alw || 0);
    const loop = tessellateContour2D(contour, alw, { arcSegs: 14, circleSegs: 56 });
    if (loop.length < 3) continue;
    let zb, zt;
    if (typeof item.z_bottom === 'number' && typeof item.z_top === 'number') {
      zb = clamp(item.z_bottom, zMin, zTop);
      zt = clamp(item.z_top, zMin, zTop);
    } else if (typeof item.z_split === 'number') {
      if (isSameSide) {
        zb = clamp(item.z_split, zMin, zTop);
        zt = zTop;
      } else {
        zb = zMin;
        zt = clamp(item.z_split, zMin, zTop);
      }
    } else if (isSameSide) {
      zb = typeof item.z_bottom === 'number'
        ? clamp(item.z_bottom, zMin, zTop)
        : (typeof cad.inherited_z_split === 'number' && cad.inherited_z_split < zTop - 0.05
            ? clamp(cad.inherited_z_split, zMin, zTop)
            : zMin);
      zt = typeof item.z_top === 'number' ? clamp(item.z_top, zMin, zTop) : zTop;
    } else {
      zb = typeof item.z_bottom === 'number' ? clamp(item.z_bottom, zMin, zTop) : zMin;
      zt = typeof item.z_top === 'number'
        ? clamp(item.z_top, zMin, zTop)
        : clamp(inheritedSplitZ, zMin, zTop);
    }
    if (zt - zb <= 0.05) continue;
    outerConstraints.push({
      loop: ensureCCW(loop),
      contour,
      wallAlw: alw,
      zBot: zb,
      zTop: zt,
      edgeBreak: 0,
      source: 'inherited',
    });
  }

  // Partition [zMin, zTop] into stacked Z-bands by intersecting all active outer constraints per band
  const rawZBreaks = [zMin, zTop];
  for (const c of outerConstraints) {
    rawZBreaks.push(c.zBot, c.zTop);
  }
  rawZBreaks.sort((a, b) => a - b);
  const zBreaks = [];
  for (const zv of rawZBreaks) {
    if (zBreaks.length === 0 || zv - zBreaks[zBreaks.length - 1] > 0.05) {
      zBreaks.push(zv);
    }
  }
  if (zBreaks.length > 0) {
    zBreaks[0] = zMin;
    zBreaks[zBreaks.length - 1] = zTop;
  }

  const outerBands = [];
  for (let i = 0; i < zBreaks.length - 1; i++) {
    const z0 = zBreaks[i];
    const z1 = zBreaks[i + 1];
    if (z1 - z0 <= 0.05) continue;
    const zMid = (z0 + z1) * 0.5;
    let bandLoop = stockRect;
    let isMachined = false;
    let primaryContour = null;
    let primaryWallAlw = 0;
    let bandEdgeBreak = 0;

    for (const c of outerConstraints) {
      if (c.zBot > zMid || c.zTop < zMid) continue;
      const clipped = intersectPolygons2D(bandLoop, c.loop);
      if (clipped.length < 3 || Math.abs(polygonSignedArea(clipped)) < 1e-3) continue;
      const replacedByC = clipped === c.loop || loopsApproxEqual2D(clipped, c.loop, 1e-2);
      const unchanged = clipped === bandLoop || loopsApproxEqual2D(clipped, bandLoop, 1e-2);
      if (replacedByC && unchanged) {
        if (!primaryContour) {
          primaryContour = c.contour;
          primaryWallAlw = c.wallAlw;
        }
        bandEdgeBreak = Math.max(bandEdgeBreak, c.edgeBreak);
      } else if (replacedByC) {
        primaryContour = c.contour;
        primaryWallAlw = c.wallAlw;
        bandEdgeBreak = c.edgeBreak;
      } else if (!unchanged) {
        primaryContour = null;
        primaryWallAlw = 0;
        bandEdgeBreak = Math.max(bandEdgeBreak, c.edgeBreak);
      }
      bandLoop = clipped;
      isMachined = true;
    }

    const prev = outerBands[outerBands.length - 1];
    if (prev && prev.isMachined === isMachined && loopsApproxEqual2D(prev.loop, bandLoop, 1e-2)) {
      prev.zTop = z1;
      prev.edgeBreak = Math.max(prev.edgeBreak, bandEdgeBreak);
      if (primaryContour) {
        prev.primaryContour = primaryContour;
        prev.primaryWallAlw = primaryWallAlw;
      }
    } else {
      outerBands.push({
        zBot: z0,
        zTop: z1,
        loop: bandLoop,
        topRimLoop: bandLoop,
        effCh: 0,
        isMachined,
        primaryContour,
        primaryWallAlw,
        edgeBreak: bandEdgeBreak,
        shoulderHoles: [],
        overhangHoles: [],
      });
    }
  }

  if (outerBands.length === 0) {
    outerBands.push({
      zBot: zMin,
      zTop,
      loop: stockRect,
      topRimLoop: stockRect,
      effCh: 0,
      isMachined: false,
      primaryContour: null,
      primaryWallAlw: 0,
      edgeBreak: 0,
      shoulderHoles: [],
      overhangHoles: [],
    });
  }

  // Apply outer chamfer ribbon on topmost machined band (and any lower machined tier with matching edge_break)
  const topBand = outerBands[outerBands.length - 1];
  const bottomBand = outerBands[0];
  for (let bIdx = 0; bIdx < outerBands.length; bIdx++) {
    const b = outerBands[bIdx];
    const isTopBand = bIdx === outerBands.length - 1;
    const rawCh = b.edgeBreak > 0.02
      ? b.edgeBreak
      : (isTopBand && b.isMachined ? unmatchedOuterEdgeBreak : 0);
    if (!b.isMachined || rawCh <= 0.02) continue;
    const effCh = Math.min(rawCh, (b.zTop - b.zBot) * 0.45);
    if (effCh <= 0.02) continue;
    const rimLoop = b.primaryContour
      ? tessellateContour2D(b.primaryContour, b.primaryWallAlw - effCh, { arcSegs: 14, circleSegs: 56 })
      : tessellateContour2D({ shape: 'polygon', pts: b.loop }, -effCh);
    if (rimLoop.length >= 3 && (isTopBand || isStrictlyInside2D(outerBands[bIdx + 1].loop, rimLoop, 1e-3))) {
      b.effCh = effCh;
      b.topRimLoop = ensureCCW(rimLoop);
    }
  }

  // Backward-compatible summary properties consumed by _renderMillCad2DFallback & legacy callers
  const hasOuter = outerBands.some((b) => b.isMachined);
  const outerLoop = topBand.loop;
  const outerTopRimLoop = topBand.topRimLoop;
  const effOuterCh = topBand.effCh;
  const zOuterBot = topBand.zBot;
  const hasCarrierTab = outerBands.length > 1 && !bottomBand.isMachined;
  const hasUnfacedCapOverInherited =
    !isSameSide && outerBands.length > 1 && !topBand.isMachined && bottomBand.isMachined;
  const inheritedLowerLoop = hasUnfacedCapOverInherited ? bottomBand.loop : null;

  const findOuterBandTopAt = (px, py) => {
    for (let k = outerBands.length - 1; k >= 0; k--) {
      if (pointInPolygonOrOnEdge2D(px, py, outerBands[k].loop, 1e-3)) {
        return { bandIdx: k, band: outerBands[k] };
      }
    }
    return null;
  };

  const findOuterBandBottomAt = (px, py) => {
    for (let k = 0; k < outerBands.length; k++) {
      if (pointInPolygonOrOnEdge2D(px, py, outerBands[k].loop, 1e-3)) {
        return { bandIdx: k, band: outerBands[k] };
      }
    }
    return null;
  };

  // Build pocket entries (supporting through-pockets, nested/concentric pockets, stepped shoulders,
  // all-sides-open boss pockets, and physical end-mill corner radii!)
  const pocketEntries = [];
  for (const pkt of pocketsMap.values()) {
    const isAllOpen = isAllFourSidesOpen(pkt.openSides);
    const effBoundary = withEffectivePocketCornerRad(pkt.boundary, pkt.toolRad, pkt.openSides);
    let pktLoop = tessellateContour2D(effBoundary, -pkt.wallAlw, { arcSegs: 14, circleSegs: 56 });
    if (pktLoop.length < 3) continue;

    let sx0 = 0, sy0 = 0;
    for (const pt of pktLoop) { sx0 += pt[0]; sy0 += pt[1]; }
    const cPt = [sx0 / pktLoop.length, sy0 / pktLoop.length];
    const probe = pointInPolygon2D(cPt[0], cPt[1], pktLoop) ? cPt : pktLoop[0];

    // Find highest outer band covering this pocket (skips exterior waste-clearing pockets outside ALL bands)
    let hostBandIdx = -1;
    for (let k = outerBands.length - 1; k >= 0; k--) {
      const bLoop = k === outerBands.length - 1 ? outerTopRimLoop : outerBands[k].loop;
      if (
        pointInPolygon2D(probe[0], probe[1], bLoop) ||
        pktLoop.some((pt) => pointInPolygon2D(pt[0], pt[1], bLoop))
      ) {
        hostBandIdx = k;
        break;
      }
    }
    if (hostBandIdx === -1) continue;

    const hostBand = outerBands[hostBandIdx];
    const hostZ = hostBand.zTop;
    if (pkt.zFloor >= hostZ - 0.05) continue;

    const botHit = findOuterBandBottomAt(probe[0], probe[1]);
    const exitBandIdx = botHit ? botHit.bandIdx : 0;
    const exitZ = botHit ? botHit.band.zBot : zMin;
    const isThroughPkt = pkt.zFloor <= exitZ + 0.05;
    const zFloor = isThroughPkt ? exitZ : clamp(pkt.zFloor, exitZ + 0.05, hostZ - 0.05);

    const isFullOpenTop =
      !isThroughPkt &&
      hostBandIdx === outerBands.length - 1 &&
      (isAllOpen || loopCoveredByLoop2D(hostBand.loop, pktLoop, 0.05));
    if (isFullOpenTop) {
      pktLoop = hostBand.loop;
    }

    const area = Math.abs(polygonSignedArea(pktLoop));
    const effInCh = !isFullOpenTop && pkt.edgeBreak > 0.02 ? Math.min(pkt.edgeBreak, (hostZ - zFloor) * 0.45) : 0;
    const pktTopRimLoop = effInCh > 0
      ? tessellateContour2D(effBoundary, -pkt.wallAlw + effInCh, { arcSegs: 14, circleSegs: 56 })
      : pktLoop;

    const islands = [];
    for (const isl of pkt.islands.values()) {
      const islLoop = tessellateContour2D(isl.contour, isl.wallAlw, { arcSegs: 14, circleSegs: 56 });
      islands.push({ loop: islLoop, contour: isl.contour, holes: [], childPockets: [] });
    }
    pocketEntries.push({
      sig: contourSignature(pkt.boundary),
      zFloor,
      isThrough: isThroughPkt,
      isFullOpenTop,
      hostZ,
      hostBandIdx,
      exitBandIdx,
      area,
      loop: pktLoop,
      topRimLoop: pktTopRimLoop,
      effInCh,
      islands,
      floorHoles: [],
      floorPockets: [],
      isTopLevel: true,
    });
  }

  // Classify nested/concentric pockets (e.g., Ø48 bearing seat inside Ø52 island of Ø60 O-ring groove!)
  pocketEntries.sort((a, b) => b.area - a.area);
  for (let i = 0; i < pocketEntries.length; i++) {
    const child = pocketEntries[i];
    if (!child.loop.length) continue;
    let sx = 0, sy = 0;
    for (const pt of child.loop) { sx += pt[0]; sy += pt[1]; }
    const cxP = sx / child.loop.length;
    const cyP = sy / child.loop.length;
    const samplePt = pointInPolygon2D(cxP, cyP, child.loop) ? [cxP, cyP] : child.loop[0];

    for (let j = i - 1; j >= 0; j--) {
      const parent = pocketEntries[j];
      if (!pointInPolygon2D(samplePt[0], samplePt[1], parent.loop)) continue;
      const hitIsl = parent.islands.find((isl) => pointInPolygon2D(samplePt[0], samplePt[1], isl.loop));
      if (hitIsl) {
        child.isTopLevel = false;
        child.hostZ = parent.hostZ;
        hitIsl.childPockets.push(child);
      } else if (!parent.isThrough && child.zFloor < parent.zFloor - 0.05) {
        child.isTopLevel = false;
        child.hostZ = parent.zFloor;
        parent.floorPockets.push(child);
      } else {
        child.isTopLevel = false;
      }
      break;
    }
  }

  const topLevelPockets = [];
  let fullOpenTopPocket = null;
  for (const pe of pocketEntries) {
    if (!pe.isTopLevel) continue;
    if (pe.isFullOpenTop) {
      if (!fullOpenTopPocket || pe.zFloor < fullOpenTopPocket.zFloor) {
        fullOpenTopPocket = pe;
      }
      continue;
    }
    if (pe.hostBandIdx === outerBands.length - 1) {
      topLevelPockets.push(pe);
    } else {
      outerBands[pe.hostBandIdx].shoulderHoles.push(pe.topRimLoop);
    }
  }

  // Classify each composite hole onto its host horizontal surface
  const topFaceHoles = [];
  const bottomCutouts = [];
  const holeMeshList = [];

  // Classify Op 1 inherited bottom pockets FIRST (flipped onto underside zMin when NOT same-side!)
  // so bottom-opening heights and full-open underside pockets are known before holes are classified.
  const inheritedBottomPockets = [];
  let fullOpenBottomPocket = null;
  const rawBottomPkts =
    !isSameSide && Array.isArray(cad.inherited_bottom_pockets) ? cad.inherited_bottom_pockets : [];
  for (const bp of rawBottomPkts) {
    if (!bp || !bp.boundary) continue;
    let bpLoop = tessellateContour2D(bp.boundary, 0, { arcSegs: 14, circleSegs: 48 });
    if (bpLoop.length < 3) continue;
    let sx = 0, sy = 0;
    for (const pt of bpLoop) { sx += pt[0]; sy += pt[1]; }
    const cPt = [sx / bpLoop.length, sy / bpLoop.length];
    const probe = pointInPolygon2D(cPt[0], cPt[1], bpLoop) ? cPt : bpLoop[0];
    const botHit = findOuterBandBottomAt(probe[0], probe[1]);
    const bpZBot = botHit ? botHit.band.zBot : zMin;
    const zCeil = clamp(typeof bp.z_top === 'number' ? bp.z_top : bpZBot + 5, bpZBot + 0.1, zTop - 0.1);
    const bpIslands = (Array.isArray(bp.islands) ? bp.islands : [])
      .map((ic) => tessellateContour2D(ic, 0, { arcSegs: 14, circleSegs: 48 }))
      .filter((l) => l.length >= 3)
      .map((loop) => ({ loop, bottomHoles: [] }));

    const isAllOpenBot = isAllFourSidesOpen(bp.open_sides);
    const isFullOpenBottom =
      (!botHit || botHit.bandIdx === 0) &&
      zCeil < outerBands[0].zTop - 0.05 &&
      (isAllOpenBot || loopCoveredByLoop2D(outerBands[0].loop, bpLoop, 0.05));
    if (isFullOpenBottom) {
      bpLoop = outerBands[0].loop;
    } else if (!botHit || botHit.bandIdx === 0) {
      bottomCutouts.push(bpLoop);
    } else {
      botHit.band.overhangHoles.push(bpLoop);
    }
    const bpEntry = {
      loop: bpLoop,
      zBot: bpZBot,
      zCeil,
      isFullOpenBottom,
      islands: bpIslands,
      ceilHoles: [],
    };
    inheritedBottomPockets.push(bpEntry);
    if (isFullOpenBottom && (!fullOpenBottomPocket || zCeil > fullOpenBottomPocket.zCeil)) {
      fullOpenBottomPocket = bpEntry;
    }
  }

  // Helper to locate the deepest horizontal surface covering (px, py)
  const findTopHostAt = (px, py) => {
    for (let i = pocketEntries.length - 1; i >= 0; i--) {
      const pe = pocketEntries[i];
      if (!pointInPolygon2D(px, py, pe.loop)) continue;
      const hitIsl = pe.islands.find((isl) => pointInPolygon2D(px, py, isl.loop));
      if (hitIsl) {
        return { hostZ: pe.hostZ, targetHoleList: hitIsl.holes, insideThrough: false };
      }
      if (pe.isThrough) {
        return { hostZ: pe.hostZ, targetHoleList: null, insideThrough: true };
      }
      return { hostZ: pe.zFloor, targetHoleList: pe.floorHoles, insideThrough: false };
    }
    const bandHit = findOuterBandTopAt(px, py);
    if (!bandHit) {
      return { hostZ: zTop, targetHoleList: null, insideThrough: true };
    }
    if (bandHit.bandIdx === outerBands.length - 1) {
      return { hostZ: zTop, targetHoleList: topFaceHoles, insideThrough: false };
    }
    return { hostZ: bandHit.band.zTop, targetHoleList: bandHit.band.shoulderHoles, insideThrough: false };
  };

  // Helper to locate the bottom opening surface covering (px, py)
  const findBottomHostAt = (px, py) => {
    for (const bp of inheritedBottomPockets) {
      if (!pointInPolygonOrOnEdge2D(px, py, bp.loop, 1e-3)) continue;
      const hitIsl = bp.islands.find((isl) => pointInPolygon2D(px, py, isl.loop));
      if (hitIsl) {
        return { zOpen: bp.zBot, targetHoleList: hitIsl.bottomHoles };
      }
      return { zOpen: bp.zCeil, targetHoleList: bp.ceilHoles };
    }
    const botHit = findOuterBandBottomAt(px, py);
    if (!botHit) return null;
    return {
      zOpen: botHit.band.zBot,
      targetHoleList: botHit.bandIdx === 0 ? bottomCutouts : botHit.band.overhangHoles,
    };
  };

  for (const pe of pocketEntries) {
    if (pe.isThrough) {
      if (pe.exitBandIdx === 0) {
        bottomCutouts.push(pe.loop);
      } else {
        outerBands[pe.exitBandIdx].overhangHoles.push(pe.loop);
      }
    }
  }

  for (const h of holesMap.values()) {
    const { hostZ, targetHoleList, insideThrough } = findTopHostAt(h.x, h.y);
    if (insideThrough || !targetHoleList) continue;

    const botSurface = findBottomHostAt(h.x, h.y);
    const exitZ = botSurface ? botSurface.zOpen : zMin;

    // Build stepped coaxial tiers from hostZ downward (e.g. Ø86 counterbore + Ø49.5 deeper bore)
    const rawSteps = Array.isArray(h.cylSteps) && h.cylSteps.length > 0
      ? h.cylSteps
      : h.cylDia > 0
        ? [{ dia: h.cylDia, depth: h.cylDepth, zTop: null, tipAngle: h.tipAngle, isTapped: h.isTapped, fixedBotZ: h.fixedBotZ }]
        : [];
    const resolvedSteps = [];
    for (const st of rawSteps) {
      if (!(st.dia > 0.1)) continue;
      let stepBotZ;
      if (st.fixedBotZ != null) {
        stepBotZ = st.fixedBotZ;
      } else if (typeof st.zTop === 'number' && st.zTop > hostZ + 0.05) {
        stepBotZ = st.zTop - st.depth;
      } else {
        stepBotZ = hostZ - st.depth;
      }
      if (hostZ <= stepBotZ + 0.05) continue; // Faced away
      resolvedSteps.push({
        r: st.dia * 0.5,
        zBot: stepBotZ,
        tipAngle: st.tipAngle || 180,
        isTapped: Boolean(st.isTapped),
      });
    }
    resolvedSteps.sort((a, b) => (b.r - a.r) || (a.zBot - b.zBot));

    const tiers = [];
    let curZ = hostZ;
    for (const st of resolvedSteps) {
      if (st.zBot >= curZ - 0.05) continue; // Enveloped by wider deeper tier
      const clampedBot = Math.max(exitZ, st.zBot);
      const isTierThrough = st.zBot <= exitZ + 0.05;
      tiers.push({
        r: st.r,
        zTop: curZ,
        zBot: isTierThrough ? exitZ : clampedBot,
        tipAngle: st.tipAngle,
        isTapped: st.isTapped,
        openBottom: isTierThrough,
        floorCutouts: [],
        loop: tessellateContour2D({ shape: 'circle', cx: h.x, cy: h.y, dia: st.r * 2 }, 0, { circleSegs: 36 }),
      });
      curZ = isTierThrough ? exitZ : clampedBot;
      if (isTierThrough) break;
    }

    const rCyl = tiers.length > 0 ? tiers[0].r : 0;
    const rSpot = h.spotDia > 0 ? h.spotDia * 0.5 : 0;
    const rRim = Math.max(rCyl, rSpot, 0);
    if (rRim <= 0.1) continue;

    const rimLoop = tessellateContour2D(
      { shape: 'circle', cx: h.x, cy: h.y, dia: rRim * 2 },
      0,
      { circleSegs: 36 }
    );
    targetHoleList.push(rimLoop);

    const lastTier = tiers.length > 0 ? tiers[tiers.length - 1] : null;
    const isThrough = Boolean(lastTier && lastTier.openBottom);
    if (isThrough && botSurface && botSurface.targetHoleList) {
      botSurface.targetHoleList.push(lastTier.loop);
    }

    holeMeshList.push({
      x: h.x,
      y: h.y,
      hostZ,
      zBot: exitZ,
      rRim,
      rCyl,
      rSpot,
      spotDepth: h.spotDepth,
      spotAngle: h.spotAngle,
      cylDepth: lastTier ? Math.max(0.1, hostZ - lastTier.zBot) : h.cylDepth,
      tipAngle: lastTier ? lastTier.tipAngle : h.tipAngle,
      isTapped: lastTier ? lastTier.isTapped : h.isTapped,
      isThrough,
      rimLoop,
      tiers,
    });
  }

  // Classify Op 1 inherited through-pockets (non-circular flipped/same-side through slots, rects, polygons!)
  const inheritedThroughPockets = [];
  const rawInheritedThroughPkts = Array.isArray(cad.inherited_through_pockets)
    ? cad.inherited_through_pockets
    : [];
  const seenThroughSigs = new Set();
  for (const pe of pocketEntries) {
    if (pe.isThrough) seenThroughSigs.add(pe.sig || '');
  }
  for (const tp of rawInheritedThroughPkts) {
    if (!tp) continue;
    const boundary = tp.boundary || (tp.shape ? tp : null);
    if (!boundary) continue;
    const sig = contourSignature(boundary);
    if (sig && seenThroughSigs.has(sig)) continue;
    seenThroughSigs.add(sig);

    const tpLoop = tessellateContour2D(boundary, 0, { arcSegs: 14, circleSegs: 48 });
    if (tpLoop.length < 3) continue;

    let sx = 0, sy = 0;
    for (const pt of tpLoop) { sx += pt[0]; sy += pt[1]; }
    const cxP = sx / tpLoop.length;
    const cyP = sy / tpLoop.length;
    const probe = pointInPolygon2D(cxP, cyP, tpLoop) ? [cxP, cyP] : tpLoop[0];

    // Bottom opening: either through an inherited bottom pocket (island or ceiling) or lowest outer band at probe
    const botHost = findBottomHostAt(probe[0], probe[1]);
    if (!botHost) continue;
    const zBotStart = botHost.zOpen;
    botHost.targetHoleList.push(tpLoop);

    const tpIslands = (Array.isArray(tp.islands) ? tp.islands : [])
      .map((ic) => tessellateContour2D(ic, 0, { arcSegs: 14, circleSegs: 48 }))
      .filter((l) => l.length >= 3);

    // On Z-flip with an un-faced carrier tab cap above tp.z_top (typically 0.0), cap the through-slot cleanly
    // so the face mill breaks it open on screen; once faced (or same-side reclamp), punch all the way through!
    const tpCapZ = typeof tp.z_top === 'number' ? tp.z_top : inheritedSplitZ;
    const capCoversThrough = !isSameSide && !tp.punch_cap && !topBand.isMachined && zTop > tpCapZ + 0.05;
    if (capCoversThrough) {
      const zCeil = clamp(tpCapZ, zBotStart + 0.1, zTop - 0.05);
      inheritedThroughPockets.push({
        loop: tpLoop,
        zBot: zBotStart,
        zTop: zCeil,
        capped: true,
        islands: tpIslands,
      });
    } else {
      const { hostZ, targetHoleList, insideThrough } = findTopHostAt(probe[0], probe[1]);
      if (insideThrough) continue;
      if (targetHoleList) targetHoleList.push(tpLoop);
      inheritedThroughPockets.push({
        loop: tpLoop,
        zBot: zBotStart,
        zTop: hostZ,
        capped: false,
        islands: tpIslands,
      });
    }
  }

  // Classify Op 1 inherited through-holes (punched through bottom, pocket floors, step shoulders, and faced top!)
  const inheritedThroughMeshList = [];
  const rawInheritedHoles = Array.isArray(cad.inherited_through_holes) ? cad.inherited_through_holes : [];
  for (const th of rawInheritedHoles) {
    if (!th || !(th.dia > 0.2)) continue;
    const tx = th.x || 0;
    const ty = th.y || 0;
    const r = th.dia * 0.5;
    const dupHole = holeMeshList.some(
      (hm) => Math.hypot(hm.x - tx, hm.y - ty) < 0.2 && hm.rCyl >= r - 0.05
    );
    if (dupHole) continue;
    const inThroughPkt = inheritedThroughPockets.some(
      (itp) => !itp.capped && pointInPolygon2D(tx, ty, itp.loop)
    );
    if (inThroughPkt) continue;

    const thLoop = tessellateContour2D({ shape: 'circle', cx: tx, cy: ty, dia: th.dia }, 0, { circleSegs: 44 });

    const botHost = findBottomHostAt(tx, ty);
    if (!botHost) continue;
    const zBotStart = botHost.zOpen;
    botHost.targetHoleList.push(thLoop);

    const { hostZ, targetHoleList, insideThrough } = findTopHostAt(tx, ty);
    if (insideThrough) continue;

    if (targetHoleList) targetHoleList.push(thLoop);
    inheritedThroughMeshList.push({ loop: thLoop, zBot: zBotStart, zTop: hostZ, capped: false });
  }

  // Classify Op 1 flipped underside blind holes (!isSameSide && cad.inherited_blind_holes)
  // including cutouts on bottom-pocket islands, bottom-pocket ceilings, and clean junctions
  // where opposing Op 2 top-down bores/drills meet or break through!
  const inheritedBottomHoles = [];
  if (!isSameSide && Array.isArray(cad.inherited_blind_holes) && cad.inherited_blind_holes.length > 0) {
    const botHoleGroups = new Map();
    for (const ih of cad.inherited_blind_holes) {
      if (!ih || !(ih.dia > 0.2) || !(ih.depth > 0.05)) continue;
      const hx = ih.x || 0;
      const hy = ih.y || 0;
      const gKey = `${Math.round(hx * 10) / 10},${Math.round(hy * 10) / 10}`;
      let grp = botHoleGroups.get(gKey);
      if (!grp) {
        grp = { x: hx, y: hy, steps: [] };
        botHoleGroups.set(gKey, grp);
      }
      grp.steps.push(ih);
    }

    for (const grp of botHoleGroups.values()) {
      const { x: hx, y: hy } = grp;
      const maxDia = grp.steps.reduce((m, s) => Math.max(m, s.dia || 0), 0);
      const dupThrough = inheritedThroughMeshList.some(
        (ith) => ith.loop.length > 0 && pointInPolygon2D(hx, hy, ith.loop)
      );
      if (dupThrough) continue;
      const inThroughPkt = inheritedThroughPockets.some(
        (itp) => !itp.capped && pointInPolygon2D(hx, hy, itp.loop)
      );
      if (inThroughPkt) continue;

      const botHost = findBottomHostAt(hx, hy);
      if (!botHost) continue;
      const zOpen = botHost.zOpen;

      const sortedSteps = [...grp.steps].sort((a, b) => (b.dia - a.dia) || ((b.z_top || 0) - (a.z_top || 0)));
      const tiers = [];
      let curZ = zOpen;
      for (const st of sortedSteps) {
        const stTop = clamp(typeof st.z_top === 'number' ? st.z_top : zOpen + st.depth, zMin, zTop);
        if (stTop <= curZ + 0.05) continue;
        tiers.push({
          r: st.dia * 0.5,
          zBot: curZ,
          zTop: stTop,
          tipAngle: st.tip_angle_deg || 180,
          capped: true,
          ceilCutouts: [],
          loop: tessellateContour2D({ shape: 'circle', cx: hx, cy: hy, dia: st.dia }, 0, { circleSegs: 40 }),
        });
        curZ = stTop;
      }
      if (tiers.length === 0) continue;

      // Punch the widest opening tier into the underside host face (island bottom, bottom-pocket ceiling, or zMin)
      botHost.targetHoleList.push(tiers[0].loop);

      // Check breakthrough with opposing coaxial Op 2 top-down hole/bore or faced top surface
      const lastTier = tiers[tiers.length - 1];
      const oppHole = holeMeshList.find(
        (hm) => Math.hypot(hm.x - hx, hm.y - hy) <= 0.25 && Array.isArray(hm.tiers) && hm.tiers.length > 0
      );
      if (oppHole) {
        const topLast = oppHole.tiers[oppHole.tiers.length - 1];
        if (!topLast.openBottom && topLast.zBot <= lastTier.zTop + 0.15) {
          if (topLast.r > lastTier.r + 0.05) {
            // Wider Op 2 bore (e.g. Ø49.5) meets narrower Op 1 underside bore (e.g. Ø47)
            const zMeet = clamp(topLast.zBot, lastTier.zBot + 0.05, lastTier.zTop);
            lastTier.zTop = zMeet;
            lastTier.capped = false;
            topLast.floorCutouts.push(lastTier.loop);
          } else if (lastTier.r > topLast.r + 0.05) {
            // Narrower Op 2 drill (e.g. Ø5.5) breaks into wider Op 1 underside counterbore (e.g. Ø9.5)
            const zMeet = clamp(lastTier.zTop, topLast.zBot, topLast.zTop - 0.05);
            topLast.zBot = zMeet;
            topLast.openBottom = true;
            lastTier.ceilCutouts.push(topLast.loop);
          } else {
            // Equal diameter meeting head-on
            const zMeet = clamp(Math.min(topLast.zTop - 0.05, lastTier.zTop), lastTier.zBot + 0.05, topLast.zTop - 0.05);
            topLast.zBot = zMeet;
            topLast.openBottom = true;
            lastTier.zTop = zMeet;
            lastTier.capped = false;
          }
        }
      } else {
        const { hostZ, targetHoleList, insideThrough } = findTopHostAt(hx, hy);
        if (!insideThrough && lastTier.zTop >= hostZ - 0.05) {
          lastTier.zTop = hostZ;
          lastTier.capped = false;
          if (targetHoleList) targetHoleList.push(lastTier.loop);
        }
      }

      inheritedBottomHoles.push({ x: hx, y: hy, maxDia, zOpen, tiers });
    }
  }

  return {
    stockForm: cad.stock_form || 'block',
    xMin, yMin, zMin, xMax, yMax, zMax,
    zTop,
    wasFaced,
    isSameSide,
    stockRect,
    outerBands,
    hasOuter,
    hasCarrierTab,
    hasUnfacedCapOverInherited,
    inheritedSplitZ,
    inheritedLowerLoop,
    zOuterBot,
    effOuterCh,
    outerLoop,
    outerTopRimLoop,
    pocketEntries,
    topLevelPockets,
    fullOpenTopPocket,
    fullOpenBottomPocket,
    topFaceHoles,
    bottomCutouts,
    holeMeshList,
    inheritedBottomPockets,
    inheritedBottomHoles,
    inheritedThroughPockets,
    inheritedThroughMeshList,
  };
}

/**
 * Evaluate active CAD events up to `fullCount` and generate a smooth, watertight B-Rep
 * triangle mesh + crisp dark CAD feature edges.
 */
export function buildCadMillMesh(cad, M, fullCount, theme = 'dark') {
  const ec = getEdgeColor(theme);
  const mb = new MeshBuilder(ec);
  const state = evaluateCadMillState(cad, M, fullCount);

  // Special case: Horizontal cylindrical shaft stock along X (e.g. Drive_Shaft_Op2_Flats)
  if (state.stockForm === 'cylinder_x') {
    return buildCadCylinderXMesh(cad, state.activeEvents, state.xMin, state.xMax, theme);
  }

  const {
    zMin,
    zTop,
    wasFaced,
    outerBands,
    outerTopRimLoop,
    pocketEntries,
    topLevelPockets,
    fullOpenTopPocket,
    fullOpenBottomPocket,
    topFaceHoles,
    bottomCutouts,
    holeMeshList,
    inheritedBottomPockets,
    inheritedBottomHoles,
    inheritedThroughPockets,
    inheritedThroughMeshList,
  } = state;

  // Material palette (clean CAD machined aluminum/steel look)
  const COL_RAW_TOP = [0.71, 0.75, 0.80];
  const COL_FACED_TOP = [0.83, 0.87, 0.91];
  const COL_POCKET_FLOOR = [0.68, 0.78, 0.86];
  const COL_TAB_TOP = [0.62, 0.72, 0.81];
  const COL_WALL = [0.60, 0.70, 0.79];
  const COL_BOSS_WALL = [0.72, 0.80, 0.87];
  const COL_CHAMFER = [0.88, 0.93, 0.97];
  const COL_HOLE_WALL = [0.46, 0.56, 0.66];
  const COL_TAP_WALL = [0.38, 0.49, 0.62];
  const COL_SKIRT = [0.46, 0.52, 0.59];
  const COL_BOTTOM = [0.34, 0.39, 0.46];
  const topColor = wasFaced ? COL_FACED_TOP : COL_RAW_TOP;

  // 2. Emit Top Face (z = zTop) minus top-level pockets & top-face holes
  //    (skipped when an all-sides-open pocket removed the full outer top face down to its floor!)
  if (!fullOpenTopPocket) {
    const topHoles = [...topLevelPockets.map((pe) => pe.topRimLoop), ...topFaceHoles];
    mb.addHorizontalDifferenceFace(outerTopRimLoop, topHoles, zTop, true, topColor);
    mb.addEdgeLoop2D(outerTopRimLoop, zTop);
  }

  // 3. Multi-Tier Outer Chamfer Ribbons, Exterior Vertical Walls & Step/Overhang Shoulders
  for (let bIdx = 0; bIdx < outerBands.length; bIdx++) {
    const b = outerBands[bIdx];
    const isBottomBand = bIdx === 0;
    const isTopBand = bIdx === outerBands.length - 1;
    const effBotZ = isBottomBand && fullOpenBottomPocket ? fullOpenBottomPocket.zCeil : b.zBot;
    const effTopZ = isTopBand && fullOpenTopPocket ? fullOpenTopPocket.zFloor : b.zTop;
    if (effTopZ <= effBotZ + 0.02) continue;
    const wallTopZ = effTopZ - b.effCh;
    if (b.effCh > 0 && wallTopZ > effBotZ + 0.02) {
      mb.addChamferRibbon(b.loop, wallTopZ, b.topRimLoop, effTopZ, true, COL_CHAMFER);
      mb.addEdgeLoop2D(b.loop, wallTopZ);
    }
    mb.addExtrudedWall(b.loop, effBotZ, wallTopZ, true, b.isMachined ? COL_WALL : COL_SKIRT, !b.isMachined);
    mb.addEdgeLoop2D(b.loop, effBotZ);
    if (bIdx < outerBands.length - 1) {
      mb.addEdgeLoop2D(b.effCh > 0 ? b.topRimLoop : b.loop, effTopZ);
    }
  }

  for (let bIdx = 0; bIdx < outerBands.length - 1; bIdx++) {
    const lo = outerBands[bIdx];
    const hi = outerBands[bIdx + 1];
    const zStep = lo.zTop;
    const loTopLoop = lo.effCh > 0 ? lo.topRimLoop : lo.loop;
    // Upward-facing step / carrier-tab shoulder: (lo \ hi) minus holes/pockets on this shelf
    mb.addHorizontalDifferenceFace(loTopLoop, [hi.loop, ...lo.shoulderHoles], zStep, true, COL_TAB_TOP);
    // Downward-facing overhang shoulder (e.g. unfaced cap or wider upper band over narrower lower band): (hi \ lo)
    mb.addHorizontalDifferenceFace(hi.loop, [loTopLoop, ...hi.overhangHoles], zStep, false, COL_TAB_TOP);
  }

  // 4. Bottom Face at z = zMin (bottommost band minus bottom cutouts; skipped when fullOpenBottomPocket emits zCeil)
  if (!fullOpenBottomPocket) {
    const bottomOuterLoop = outerBands[0].loop;
    mb.addHorizontalDifferenceFace(bottomOuterLoop, bottomCutouts, zMin, false, COL_BOTTOM);
    mb.addEdgeLoop2D(bottomOuterLoop, zMin);
  }

  // 5. Top & Nested Pockets, Inner Chamfer Ribbons, Floors, and Islands
  for (const pe of pocketEntries) {
    const pTopZ = pe.hostZ;
    if (!pe.isFullOpenTop) {
      mb.addEdgeLoop2D(pe.topRimLoop, pTopZ);
      if (pe.effInCh > 0) {
        mb.addChamferRibbon(pe.loop, pTopZ - pe.effInCh, pe.topRimLoop, pTopZ, false, COL_CHAMFER);
        mb.addEdgeLoop2D(pe.loop, pTopZ - pe.effInCh);
      }
      mb.addExtrudedWall(pe.loop, pe.zFloor, pTopZ - pe.effInCh, false, COL_WALL, false);
    }
    mb.addEdgeLoop2D(pe.loop, pe.zFloor);

    // Emit pocket floor only if NOT a through-pocket
    if (!pe.isThrough) {
      const floorCutouts = [
        ...pe.islands.map((isl) => isl.loop),
        ...pe.floorPockets.map((fp) => fp.topRimLoop),
        ...pe.floorHoles,
      ];
      mb.addHorizontalFace(pe.loop, floorCutouts, pe.zFloor, true, COL_POCKET_FLOOR);
    }

    // Islands standing cleanly up to pTopZ (punching any holes OR nested child pockets like Ø48 bearing seat!)
    for (const isl of pe.islands) {
      mb.addExtrudedWall(isl.loop, pe.zFloor, pTopZ, true, COL_BOSS_WALL, false);
      const islCutouts = [...isl.childPockets.map((cp) => cp.topRimLoop), ...isl.holes];
      mb.addHorizontalFace(isl.loop, islCutouts, pTopZ, true, topColor);
      mb.addEdgeLoop2D(isl.loop, pTopZ);
      mb.addEdgeLoop2D(isl.loop, pe.zFloor);
    }
  }

  // 5b. Inherited Bottom Pockets (Op 1 flipped pockets visible on underside of Op 2!)
  for (const bp of inheritedBottomPockets) {
    const bpZBot = typeof bp.zBot === 'number' ? bp.zBot : zMin;
    if (!bp.isFullOpenBottom) {
      mb.addEdgeLoop2D(bp.loop, bpZBot);
      mb.addExtrudedWall(bp.loop, bpZBot, bp.zCeil, false, COL_WALL, false);
    }
    mb.addEdgeLoop2D(bp.loop, bp.zCeil);
    const ceilCutouts = [...bp.islands.map((isl) => isl.loop), ...bp.ceilHoles];
    // Underside pocket ceiling faces DOWNWARD (-Z)
    mb.addHorizontalFace(
      bp.loop,
      ceilCutouts,
      bp.zCeil,
      false,
      bp.isFullOpenBottom ? COL_BOTTOM : COL_POCKET_FLOOR
    );
    for (const isl of bp.islands) {
      mb.addExtrudedWall(isl.loop, bpZBot, bp.zCeil, true, COL_BOSS_WALL, false);
      mb.addHorizontalFace(isl.loop, isl.bottomHoles, bpZBot, false, COL_BOTTOM);
      mb.addEdgeLoop2D(isl.loop, bpZBot);
      mb.addEdgeLoop2D(isl.loop, bp.zCeil);
    }
  }

  // 5c. Inherited Through-Holes / Through-Bores (Op 1 Ø32 bore carried into Op 2!)
  for (const ith of inheritedThroughMeshList) {
    if (ith.zTop > ith.zBot + 0.02) {
      mb.addExtrudedWall(ith.loop, ith.zBot, ith.zTop, false, COL_HOLE_WALL, false);
      mb.addEdgeLoop2D(ith.loop, ith.zBot);
      mb.addEdgeLoop2D(ith.loop, ith.zTop);
      if (ith.capped) {
        // Blind from underside until Op 2 faces away the allowance cap
        mb.addHorizontalFace(ith.loop, [], ith.zTop, false, COL_HOLE_WALL);
      }
    }
  }

  // 5d. Inherited Through-Pockets (Op 1 flipped non-circular through slots, rects, polygons!)
  for (const itp of inheritedThroughPockets) {
    if (itp.zTop > itp.zBot + 0.02) {
      mb.addExtrudedWall(itp.loop, itp.zBot, itp.zTop, false, COL_WALL, false);
      mb.addEdgeLoop2D(itp.loop, itp.zBot);
      mb.addEdgeLoop2D(itp.loop, itp.zTop);
      if (itp.capped) {
        // Underside ceiling beneath unfaced carrier tab faces downward (-Z)
        mb.addHorizontalFace(itp.loop, itp.islands, itp.zTop, false, COL_POCKET_FLOOR);
      }
      for (const islLoop of itp.islands) {
        mb.addExtrudedWall(islLoop, itp.zBot, itp.zTop, true, COL_BOSS_WALL, false);
        mb.addHorizontalFace(islLoop, [], itp.zBot, false, COL_BOTTOM);
        if (!itp.capped) {
          mb.addHorizontalFace(islLoop, [], itp.zTop, true, topColor);
        }
        mb.addEdgeLoop2D(islLoop, itp.zBot);
        mb.addEdgeLoop2D(islLoop, itp.zTop);
      }
    }
  }

  // 5e. Inherited Underside Blind Holes (Op 1 flipped blind holes/counterbores/stepped bores on Op 2 underside!)
  for (const ibh of inheritedBottomHoles) {
    const segs = 40;
    for (let tIdx = 0; tIdx < ibh.tiers.length; tIdx++) {
      const t = ibh.tiers[tIdx];
      const isLast = tIdx === ibh.tiers.length - 1;
      if (t.zTop <= t.zBot + 0.02) continue;

      mb.addEdgeLoop2D(t.loop, t.zBot);
      if (isLast && t.capped && t.ceilCutouts.length === 0 && t.tipAngle < 175) {
        const tipH = t.r / Math.tan(((t.tipAngle * 0.5) * Math.PI) / 180);
        const wallTopZ = clamp(t.zTop - tipH, t.zBot + 0.02, t.zTop);
        if (wallTopZ > t.zBot + 0.02) {
          mb.addExtrudedWall(t.loop, t.zBot, wallTopZ, false, COL_HOLE_WALL, false);
        }
        addUpsideDownConicalHoleCeiling(mb, ibh.x, ibh.y, t.r, wallTopZ, t.zTop, segs, COL_HOLE_WALL);
      } else {
        mb.addExtrudedWall(t.loop, t.zBot, t.zTop, false, COL_HOLE_WALL, false);
        mb.addEdgeLoop2D(t.loop, t.zTop);
        if (!isLast) {
          const nextT = ibh.tiers[tIdx + 1];
          mb.addHorizontalFace(t.loop, [nextT.loop], t.zTop, false, COL_HOLE_WALL);
        } else if (t.capped) {
          mb.addHorizontalFace(t.loop, t.ceilCutouts, t.zTop, false, COL_HOLE_WALL);
        }
      }
    }
  }

  // 6. Composite Holes (optional 90-deg spot/countersink cone + stepped coaxial bore walls + 118-deg tip / through)
  for (const hm of holeMeshList) {
    const segs = 36;
    const wallCol = hm.isTapped ? COL_TAP_WALL : COL_HOLE_WALL;
    mb.addEdgeLoop2D(hm.rimLoop, hm.hostZ);

    let cylTopZ = hm.hostZ;

    // Countersink / spot-drill conical entrance bevel
    if (hm.rSpot > hm.rCyl + 0.05) {
      const tanHalf = Math.tan(((hm.spotAngle * 0.5) * Math.PI) / 180);
      const bevelH = hm.rCyl > 0.05
        ? (hm.rSpot - hm.rCyl) / Math.max(0.2, tanHalf)
        : hm.spotDepth;
      const zStep = Math.max(zMin + 0.02, hm.hostZ - bevelH);
      const rInner = hm.rCyl > 0.05 ? hm.rCyl : 0;

      if (rInner > 0.05) {
        const innerLoop = tessellateContour2D({ shape: 'circle', cx: hm.x, cy: hm.y, dia: rInner * 2 }, 0, { circleSegs: segs });
        mb.addChamferRibbon(innerLoop, zStep, hm.rimLoop, hm.hostZ, false, COL_CHAMFER);
        mb.addEdgeLoop2D(innerLoop, zStep);
        cylTopZ = zStep;
      } else {
        // Pure spot-drill cone (no drill yet)
        addConicalHoleBottom(mb, hm.x, hm.y, hm.rSpot, hm.hostZ, zStep, segs, COL_CHAMFER);
        continue;
      }
    }

    // Smooth cylindrical bore wall(s) — supports stepped coaxial bores (e.g. Ø86 -> Ø49.5)
    if (Array.isArray(hm.tiers) && hm.tiers.length > 0) {
      const holeExitZ = typeof hm.zBot === 'number' ? hm.zBot : zMin;
      for (let tIdx = 0; tIdx < hm.tiers.length; tIdx++) {
        const t = hm.tiers[tIdx];
        const isLast = tIdx === hm.tiers.length - 1;
        const tWallCol = t.isTapped ? COL_TAP_WALL : wallCol;
        const tTopZ = tIdx === 0 ? cylTopZ : t.zTop;
        if (tTopZ <= t.zBot + 0.02) continue;

        if (!isLast) {
          const nextT = hm.tiers[tIdx + 1];
          mb.addExtrudedWall(t.loop, t.zBot, tTopZ, false, tWallCol, false);
          mb.addEdgeLoop2D(t.loop, t.zBot);
          mb.addHorizontalFace(t.loop, [nextT.loop, ...t.floorCutouts], t.zBot, true, tWallCol);
          mb.addEdgeLoop2D(nextT.loop, t.zBot);
        } else if (t.openBottom) {
          mb.addExtrudedWall(t.loop, t.zBot, tTopZ, false, tWallCol, false);
          mb.addEdgeLoop2D(t.loop, t.zBot);
        } else {
          const hasConeTip = t.tipAngle < 175 && t.floorCutouts.length === 0;
          const tipH = hasConeTip
            ? t.r / Math.tan(((t.tipAngle * 0.5) * Math.PI) / 180)
            : 0;
          const wallBotZ = clamp(t.zBot + tipH, holeExitZ + 0.05, tTopZ);
          if (tTopZ > wallBotZ + 0.02) {
            mb.addExtrudedWall(t.loop, wallBotZ, tTopZ, false, tWallCol, false);
          }
          if (hasConeTip) {
            const tipZ = clamp(t.zBot, holeExitZ + 0.02, wallBotZ);
            addConicalHoleBottom(mb, hm.x, hm.y, t.r, wallBotZ, tipZ, segs, tWallCol);
          } else {
            mb.addHorizontalFace(t.loop, t.floorCutouts, wallBotZ, true, tWallCol);
            mb.addEdgeLoop2D(t.loop, wallBotZ);
          }
        }
      }
    }
  }

  return mb.finish();
}

function addUpsideDownConicalHoleCeiling(mb, cx, cy, rad, zWallTop, zTip, segs, col) {
  const dz = Math.max(0.05, zTip - zWallTop);
  const slant = Math.hypot(rad, dz);
  const nr = dz / slant;
  const nz = -rad / slant;

  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2;
    const a1 = ((i + 1) / segs) * Math.PI * 2;
    const c0 = Math.cos(a0), s0 = Math.sin(a0);
    const c1 = Math.cos(a1), s1 = Math.sin(a1);
    const am = (a0 + a1) * 0.5;
    const cm = Math.cos(am), sm = Math.sin(am);

    // Inward-facing upside-down conical triangle (normal points downward & inward)
    mb.addTri(
      cx + c1 * rad, cy + s1 * rad, zWallTop, -c1 * nr, -s1 * nr, nz,
      cx + c0 * rad, cy + s0 * rad, zWallTop, -c0 * nr, -s0 * nr, nz,
      cx, cy, zTip, -cm * nr, -sm * nr, nz,
      col
    );
  }
}

function addConicalHoleBottom(mb, cx, cy, rad, zTop, zTip, segs, col) {
  const dz = Math.max(0.05, zTop - zTip);
  const slant = Math.hypot(rad, dz);
  const nr = dz / slant;
  const nz = rad / slant;

  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2;
    const a1 = ((i + 1) / segs) * Math.PI * 2;
    const c0 = Math.cos(a0), s0 = Math.sin(a0);
    const c1 = Math.cos(a1), s1 = Math.sin(a1);
    const am = (a0 + a1) * 0.5;
    const cm = Math.cos(am), sm = Math.sin(am);

    // Inward-facing conical triangle (CCW looking down into hole -> normal points upward & inward)
    mb.addTri(
      cx + c0 * rad, cy + s0 * rad, zTop, -c0 * nr, -s0 * nr, nz,
      cx + c1 * rad, cy + s1 * rad, zTop, -c1 * nr, -s1 * nr, nz,
      cx, cy, zTip, -cm * nr, -sm * nr, nz,
      col
    );
  }
}

/**
 * Exact analytical horizontal cylindrical bar along X with symmetric/asymmetric milled wrench flats
 * (e.g. Drive_Shaft_Op2_Flats).
 */
function buildCadCylinderXMesh(cad, activeEvents, xMin, xMax, theme) {
  const ec = getEdgeColor(theme);
  const mb = new MeshBuilder(ec);
  const R = (cad.stock_dia_mm || 42) * 0.5;
  const COL_CYL = [0.76, 0.81, 0.86];
  const COL_FLAT = [0.85, 0.90, 0.94];
  const COL_STEP = [0.64, 0.72, 0.80];

  // Collect active flat cuts
  const flats = activeEvents.filter((e) => e.kind === 'flat_cut');

  // Collect X breakpoints so the cylinder splits cleanly at flat boundaries
  const xSet = new Set([xMin, xMax]);
  for (const f of flats) {
    xSet.add(clamp(f.x_min, xMin, xMax));
    xSet.add(clamp(f.x_max, xMin, xMax));
  }
  const xs = Array.from(xSet).sort((a, b) => a - b);

  // Helper to build exact 2D YZ cross-section loop (CCW in Y-Z plane) at an X interval mid-point
  const buildSectionYZ = (xMid) => {
    let yPosCut = R + 1;
    let yNegCut = -(R + 1);
    let zCutBotPos = R + 1;
    let zCutBotNeg = R + 1;

    for (const f of flats) {
      if (xMid >= f.x_min - 0.01 && xMid <= f.x_max + 0.01) {
        if (f.y_plane > 0) {
          yPosCut = Math.min(yPosCut, f.y_plane);
          zCutBotPos = Math.min(zCutBotPos, f.z_bottom ?? -R);
        } else if (f.y_plane < 0) {
          yNegCut = Math.max(yNegCut, f.y_plane);
          zCutBotNeg = Math.min(zCutBotNeg, f.z_bottom ?? -R);
        }
      }
    }

    // Build angle list with exact analytical chord intersections ±acos(yCut / R)
    const segs = 64;
    const rawAngles = [];
    for (let i = 0; i < segs; i++) rawAngles.push((i / segs) * Math.PI * 2);
    const pushChordAngles = (yVal) => {
      if (Math.abs(yVal) < R - 1e-4) {
        const a = Math.acos(clamp(yVal / R, -1, 1));
        rawAngles.push(a, Math.PI * 2 - a);
      }
    };
    if (yPosCut < R) pushChordAngles(yPosCut);
    if (yNegCut > -R) pushChordAngles(yNegCut);
    rawAngles.sort((a, b) => a - b);

    const angles = [];
    for (const a of rawAngles) {
      if (angles.length === 0 || a - angles[angles.length - 1] > 1e-5) {
        if (Math.PI * 2 - a > 1e-5 || angles.length === 0) angles.push(a);
      }
    }

    const pts = [];
    for (const a of angles) {
      let y = Math.cos(a) * R;
      let z = Math.sin(a) * R;
      let onFlat = 0;
      if (y >= yPosCut - 1e-4 && z >= zCutBotPos - 0.05) { y = yPosCut; onFlat = 1; }
      if (y <= yNegCut + 1e-4 && z >= zCutBotNeg - 0.05) { y = yNegCut; onFlat = -1; }
      pts.push([y, z, onFlat]);
    }
    return pts;
  };

  // Emit each axial band [xs[k], xs[k+1]]
  let prevSec = null;
  for (let k = 0; k < xs.length - 1; k++) {
    const xa = xs[k], xb = xs[k + 1];
    if (xb - xa < 0.02) continue;
    const sec = buildSectionYZ((xa + xb) * 0.5);
    const n = sec.length;

    // Longitudinal skin
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      const p0 = sec[i], p1 = sec[j];
      if (Math.hypot(p1[0] - p0[0], p1[1] - p0[1]) < 1e-5) continue;
      const isFlat = p0[2] !== 0 && p0[2] === p1[2];
      const col = isFlat ? COL_FLAT : COL_CYL;

      let n0y, n0z, n1y, n1z;
      if (isFlat) {
        n0y = p0[2]; n0z = 0;
        n1y = p0[2]; n1z = 0;
      } else {
        const l0 = Math.hypot(p0[0], p0[1]) || 1;
        const l1 = Math.hypot(p1[0], p1[1]) || 1;
        n0y = p0[0] / l0; n0z = p0[1] / l0;
        n1y = p1[0] / l1; n1z = p1[1] / l1;
      }

      // Outward CCW winding: (+T) x (+X) = +R outward normal
      mb.addTri(xa, p0[0], p0[1], 0, n0y, n0z, xb, p1[0], p1[1], 0, n1y, n1z, xb, p0[0], p0[1], 0, n0y, n0z, col);
      mb.addTri(xa, p0[0], p0[1], 0, n0y, n0z, xa, p1[0], p1[1], 0, n1y, n1z, xb, p1[0], p1[1], 0, n1y, n1z, col);

      // Longitudinal crisp crease edges where flat meets cylinder
      if (p0[2] !== p1[2]) {
        const creasePt = p0[2] !== 0 ? p0 : p1;
        mb.addEdge(xa, creasePt[0], creasePt[1], xb, creasePt[0], creasePt[1]);
      }
    }

    // End cap or step shoulder at xa
    const cap2D = sec.map((p) => [p[0], p[1]]);
    if (k === 0) {
      const tris = triangulatePolygon2D(cap2D);
      for (let t = 0; t < tris.length; t += 3) {
        const a = tris[t], b = tris[t + 1], c = tris[t + 2];
        mb.addFlatTri(xa, a[0], a[1], xa, c[0], c[1], xa, b[0], b[1], -1, 0, 0, COL_STEP);
      }
      for (let i = 0; i < n; i++) {
        const a = cap2D[i], b = cap2D[(i + 1) % n];
        mb.addEdge(xa, a[0], a[1], xa, b[0], b[1]);
      }
    } else if (prevSec) {
      // Shoulder step between prevSec and sec at xa
      const trisA = triangulatePolygon2D(prevSec.map((p) => [p[0], p[1]]));
      for (let t = 0; t < trisA.length; t += 3) {
        const a = trisA[t], b = trisA[t + 1], c = trisA[t + 2];
        mb.addFlatTri(xa, a[0], a[1], xa, b[0], b[1], xa, c[0], c[1], 1, 0, 0, COL_STEP);
      }
      const trisB = triangulatePolygon2D(cap2D);
      for (let t = 0; t < trisB.length; t += 3) {
        const a = trisB[t], b = trisB[t + 1], c = trisB[t + 2];
        mb.addFlatTri(xa, a[0], a[1], xa, c[0], c[1], xa, b[0], b[1], -1, 0, 0, COL_STEP);
      }
      for (let i = 0; i < n; i++) {
        const a = cap2D[i], b = cap2D[(i + 1) % n];
        mb.addEdge(xa, a[0], a[1], xa, b[0], b[1]);
      }
    }

    // Final end cap at xb
    if (k === xs.length - 2) {
      const tris = triangulatePolygon2D(cap2D);
      for (let t = 0; t < tris.length; t += 3) {
        const a = tris[t], b = tris[t + 1], c = tris[t + 2];
        mb.addFlatTri(xb, a[0], a[1], xb, b[0], b[1], xb, c[0], c[1], 1, 0, 0, COL_STEP);
      }
      for (let i = 0; i < n; i++) {
        const a = cap2D[i], b = cap2D[(i + 1) % n];
        mb.addEdge(xb, a[0], a[1], xb, b[0], b[1]);
      }
    }

    prevSec = sec;
  }

  return mb.finish();
}

/* ===== 3D WORKHOLDING SOLIDS + CRISP EDGES (ALL 5 MULTI-SETUP PLANS) ===== */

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

function normalizeStageToken(s) {
  return String(s || '').trim().replace(/^stage\s+/i, '').toLowerCase();
}

export function underSupportStageMatches(supStage, activeStage) {
  const a = normalizeStageToken(supStage);
  const b = normalizeStageToken(activeStage);
  if (!a || !b) return false;
  if (a === b) return true;
  if (b.startsWith(a) && /^[\s\-_:(]/.test(b.slice(a.length))) return true;
  if (a.startsWith(b) && /^[\s\-_:(]/.test(a.slice(b.length))) return true;
  return false;
}

function extractStageNameFromSegment(seg) {
  if (!seg || typeof seg !== 'object') return null;
  const explicit = String(seg.stage_name ?? seg.stage ?? '').trim();
  if (explicit) return explicit;
  const rawTitle = String(seg.step_title ?? seg.title ?? '').trim();
  const m = rawTitle.match(/^\[([^\]]+)\]/);
  if (!m) return null;
  const inside = m[1].trim();
  const dash = inside.match(/^(.+?)\s*-\s*(partial|remainder|remaining|finish|rough|\d+\s*\/\s*\d+.*)$/i);
  const candidate = (dash ? dash[1] : inside).trim();
  if (/^(?:stage\s+)?\d+[a-z]\b/i.test(candidate) || /^stage\s+\S+/i.test(candidate)) {
    return candidate;
  }
  return null;
}

/**
 * Infer active multi-stage clamping name at fixture segment index `fxCount`
 * from `setup.segments` (falls back gracefully when single-stage or empty).
 */
export function inferActiveStageName(setup, fxCount = 0) {
  const segs = Array.isArray(setup?.segments) ? setup.segments : [];
  if (segs.length === 0) return null;
  const count = Number.isFinite(fxCount) ? Math.max(0, Math.floor(fxCount)) : 0;
  const clamped = Math.min(segs.length - 1, count);

  // Check current / most recent non-pause segment at or before `fxCount`
  for (let i = clamped; i >= 0; i--) {
    const s = segs[i];
    if (!s) continue;
    if (s.kind === 'pause' && (s.op_kind === 'clamp_swap' || s.checkpoint?.kind === 'clamp_swap')) {
      // If fxCount is strictly past this clamp_swap pause, look forward for the new stage
      if (count > i) break;
      continue;
    }
    const stg = extractStageNameFromSegment(s);
    if (stg) return stg;
  }

  // Look forward from `clamped` (e.g. right after a clamp_swap pause or at segment 0)
  for (let i = clamped; i < segs.length; i++) {
    const s = segs[i];
    if (!s || s.kind === 'pause') continue;
    const stg = extractStageNameFromSegment(s);
    if (stg) return stg;
  }
  return null;
}

/**
 * Normalize a single exported `SimUnderSupportBox` entry into validated 3D bounds.
 * Returns `null` for invalid or degenerate boxes.
 */
export function normalizeUnderSupportBox(sup) {
  if (!sup || typeof sup !== 'object') return null;
  const xMinRaw = Number(sup.x_min);
  const xMaxRaw = Number(sup.x_max);
  const yMinRaw = Number(sup.y_min);
  const yMaxRaw = Number(sup.y_max);
  const zTopRaw = Number(sup.z_top);
  const zBotRaw = Number(sup.z_bottom);
  if (
    !Number.isFinite(xMinRaw) || !Number.isFinite(xMaxRaw) ||
    !Number.isFinite(yMinRaw) || !Number.isFinite(yMaxRaw) ||
    !Number.isFinite(zTopRaw) || !Number.isFinite(zBotRaw)
  ) {
    return null;
  }
  const x_min = Math.min(xMinRaw, xMaxRaw);
  const x_max = Math.max(xMinRaw, xMaxRaw);
  const y_min = Math.min(yMinRaw, yMaxRaw);
  const y_max = Math.max(yMinRaw, yMaxRaw);
  const z_bottom = Math.min(zBotRaw, zTopRaw);
  const z_top = Math.max(zBotRaw, zTopRaw);
  if (x_max - x_min <= 1e-4 || y_max - y_min <= 1e-4 || z_top - z_bottom <= 1e-4) {
    return null;
  }
  const rawStage = sup.stage_name != null ? String(sup.stage_name).trim() : '';
  return {
    name: String(sup.name || 'Riser/Support').trim() || 'Riser/Support',
    x_min,
    x_max,
    y_min,
    y_max,
    z_bottom,
    z_top,
    stage_name: rawStage || null,
    installed_at_segment: Number.isFinite(Number(sup.installed_at_segment)) && sup.installed_at_segment !== null
      ? Number(sup.installed_at_segment)
      : null,
    released_at_segment: Number.isFinite(Number(sup.released_at_segment)) && sup.released_at_segment !== null
      ? Number(sup.released_at_segment)
      : null,
  };
}

/**
 * Resolve declared `under_supports` for the active setup from:
 *   1. `M.under_supports` (`setup.mill.under_supports`)
 *   2. `setup.under_supports`
 *   3. Top-level `sim.under_supports` (without leaking another setup's supports in multi-setup jobs)
 */
export function resolveUnderSupports(M, setup = null, sim = null) {
  if (Array.isArray(M?.under_supports) && M.under_supports.length > 0) return M.under_supports;
  if (Array.isArray(setup?.under_supports) && setup.under_supports.length > 0) return setup.under_supports;
  if (Array.isArray(M?.under_supports) || Array.isArray(setup?.under_supports)) return [];
  if (Array.isArray(sim?.setups) && sim.setups.length > 1) {
    const anySetupHasOwn = sim.setups.some(
      (s) => (Array.isArray(s?.under_supports) && s.under_supports.length > 0) ||
             (Array.isArray(s?.mill?.under_supports) && s.mill.under_supports.length > 0)
    );
    if (anySetupHasOwn) return [];
  }
  if (Array.isArray(sim?.under_supports) && sim.under_supports.length > 0) return sim.under_supports;
  return [];
}

/**
 * Filter normalized under-supports for the active stage / playback segment `fxCount`.
 * - Setup-wide supports (`stage_name == null`) remain active across all stages of the setup.
 * - Stage-scoped supports (`stage_name` set) are visible only when their stage/segment window is active.
 */
export function filterActiveUnderSupports(supports, { fxCount = 0, activeStageName = null, setup = null } = {}) {
  if (!Array.isArray(supports) || supports.length === 0) return [];
  const count = Number.isFinite(fxCount) ? fxCount : 0;
  const explicitStage = activeStageName != null && String(activeStageName).trim() !== ''
    ? String(activeStageName).trim()
    : null;
  let inferredStage = undefined;
  const getInferredStage = () => {
    if (inferredStage === undefined) {
      inferredStage = setup ? inferActiveStageName(setup, count) : null;
    }
    return inferredStage;
  };

  const active = [];
  for (const raw of supports) {
    const sup = normalizeUnderSupportBox(raw);
    if (!sup) continue;

    // Setup-wide support (always visible unless explicit segment window excludes it)
    if (!sup.stage_name) {
      const notYet = sup.installed_at_segment != null && count < sup.installed_at_segment;
      const done = sup.released_at_segment != null && count >= sup.released_at_segment;
      if (!notYet && !done) active.push(sup);
      continue;
    }

    // Stage-scoped support: explicit stage selection takes priority
    if (explicitStage) {
      if (underSupportStageMatches(sup.stage_name, explicitStage)) active.push(sup);
      continue;
    }

    // Next honor Rust-exported segment bounds (exact parity with M.clamps)
    if (sup.installed_at_segment != null || sup.released_at_segment != null) {
      const notYet = sup.installed_at_segment != null && count < sup.installed_at_segment;
      const done = sup.released_at_segment != null && count >= sup.released_at_segment;
      if (!notYet && !done) active.push(sup);
      continue;
    }

    // Fallback: infer active stage name from setup.segments at fxCount
    const segStage = getInferredStage();
    if (segStage) {
      if (underSupportStageMatches(sup.stage_name, segStage)) active.push(sup);
      continue;
    }

    active.push(sup);
  }
  return active;
}

/**
 * Deterministic cache key signature for active under-supports so live edits to
 * `risers: [...]` / `parallels: [...]` immediately trigger WebGL & Measure rebuilds.
 */
export function buildUnderSupportsCacheKey(supports, fxCount = 0, activeStageName = null, setup = null) {
  const active = filterActiveUnderSupports(supports, { fxCount, activeStageName, setup });
  if (active.length === 0) return '';
  return active
    .map(
      (s) =>
        `${s.name}:${s.x_min.toFixed(3)},${s.x_max.toFixed(3)},${s.y_min.toFixed(3)},${s.y_max.toFixed(3)},${s.z_bottom.toFixed(3)},${s.z_top.toFixed(3)}:${s.stage_name || ''}`
    )
    .join(';');
}

export function buildFixtureSolidAndEdgeMesh(M, fullCount, theme = 'dark', opts = null) {
  const ec = getEdgeColor(theme);
  const mb = new MeshBuilder(ec);
  const [xMin, yMin, zMin] = M.stock_min;
  const [xMax, yMax, zMax] = M.stock_max;
  const gap = 0.05;

  const reseated = M.reseat_at_segment != null && fullCount >= M.reseat_at_segment;
  const inhBounds = contourBounds2D(M.cad?.inherited_outer || M.cad?.inherited_outers?.[0]?.contour);

  const closedYMax = typeof M.rear_jaw_y_mm === 'number' ? M.rear_jaw_y_mm : yMax;
  const closedYMin = typeof M.front_jaw_y_mm === 'number' ? M.front_jaw_y_mm : yMin;

  // 0. Explicit Under-Part Risers, Parallels & Stage Support Blocks (machined steel-slate #64748b / #475569)
  const rawUnderSupports = opts?.underSupports ?? resolveUnderSupports(M, opts?.setup ?? null, opts?.sim ?? null);
  const activeUnderSupports = filterActiveUnderSupports(rawUnderSupports, {
    fxCount: fullCount,
    activeStageName: opts?.activeStageName ?? null,
    setup: opts?.setup ?? null,
  });
  if (activeUnderSupports.length > 0) {
    const topCol = [0.392, 0.455, 0.545];  // #64748b machined steel-slate top seating face
    const sideCol = [0.278, 0.333, 0.412]; // #475569 deep anodized slate sidewalls & base
    for (const sup of activeUnderSupports) {
      const { x_min: x0, x_max: x1, y_min: y0, y_max: y1, z_bottom: z0, z_top: z1 } = sup;
      // +Z top seating face (lighter steel-slate metallic sheen)
      mb.addFlatQuad(x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1, 0, 0, 1, topCol);
      // -Z bottom & 4 vertical walls (deep steel-slate)
      mb.addFlatQuad(x0, y1, z0, x1, y1, z0, x1, y0, z0, x0, y0, z0, 0, 0, -1, sideCol);
      mb.addFlatQuad(x1, y0, z0, x1, y1, z0, x1, y1, z1, x1, y0, z1, 1, 0, 0, sideCol);
      mb.addFlatQuad(x0, y1, z0, x0, y0, z0, x0, y0, z1, x0, y1, z1, -1, 0, 0, sideCol);
      mb.addFlatQuad(x1, y1, z0, x0, y1, z0, x0, y1, z1, x1, y1, z1, 0, 1, 0, sideCol);
      mb.addFlatQuad(x0, y0, z0, x1, y0, z0, x1, y0, z1, x0, y0, z1, 0, -1, 0, sideCol);
      // Crisp dark CAD edge outline on all 12 edges
      const edges = [
        [x0, y0, z0, x1, y0, z0], [x1, y0, z0, x1, y1, z0], [x1, y1, z0, x0, y1, z0], [x0, y1, z0, x0, y0, z0],
        [x0, y0, z1, x1, y0, z1], [x1, y0, z1, x1, y1, z1], [x1, y1, z1, x0, y1, z1], [x0, y1, z1, x0, y0, z1],
        [x0, y0, z0, x0, y0, z1], [x1, y0, z0, x1, y0, z1], [x1, y1, z0, x1, y1, z1], [x0, y1, z0, x0, y1, z1],
      ];
      for (const s of edges) mb.addEdge(s[0], s[1], s[2], s[3], s[4], s[5]);
    }
  }

  // 1. Steel Parallels underneath part (Plan 1 / Plan 2 vise setups when no explicit under_supports declared)
  if (rawUnderSupports.length === 0 && typeof M.parallels_top_z_mm === 'number') {
    const pzTop = M.parallels_top_z_mm - 0.05;
    const pzBot = pzTop - 12.0;
    const parCol = [0.42, 0.47, 0.54];
    const parClosedYMax = typeof M.rear_parallel_y_mm === 'number' ? M.rear_parallel_y_mm : closedYMax;
    const parClosedYMin = typeof M.front_parallel_y_mm === 'number' ? M.front_parallel_y_mm : closedYMin;
    const pYMax = (reseated && inhBounds) ? inhBounds.yMax : parClosedYMax;
    const pYMin = (reseated && inhBounds) ? inhBounds.yMin : parClosedYMin;
    const pXMin = (reseated && inhBounds) ? inhBounds.xMin + 2 : xMin + 2;
    const pXMax = (reseated && inhBounds) ? inhBounds.xMax - 2 : xMax - 2;
    const barW = Math.min(8.0, Math.max(4.0, (pYMax - pYMin) * 0.14));
    mb.addSolidBox(pXMin, pXMax, pYMax - barW - 2, pYMax - 2, pzBot, pzTop, parCol, true);
    mb.addSolidBox(pXMin, pXMax, pYMin + 2, pYMin + barW + 2, pzBot, pzTop, parCol, true);
  }

  // 2. Plan 1 & Plan 2: Hard Vise Jaws (dynamically closing inward on reseat!) + Reusable Vise Work Stop
  if (M.workholding_type === 'vise' && (M.jaw_top_z_mm != null || reseated)) {
    const jawYMax = (reseated && inhBounds) ? inhBounds.yMax : closedYMax;
    const jawYMin = (reseated && inhBounds) ? inhBounds.yMin : closedYMin;
    const jawXMin = ((reseated && inhBounds) ? inhBounds.xMin : xMin) - 5;
    const jawXMax = ((reseated && inhBounds) ? inhBounds.xMax : xMax) + 5;
    const baseJz = M.jaw_top_z_mm != null ? M.jaw_top_z_mm : (zMin + 12);
    // After reseat onto exposed finished walls, jaws grip cleanly up the finished sidewall (below Z0)
    const jz = reseated ? Math.min(-0.5, Math.max(baseJz, zMin + Math.min(14, (zMax - zMin) * 0.65))) : baseJz;
    const jawBot = typeof M.parallels_top_z_mm === 'number' ? Math.min(zMin - 6, M.parallels_top_z_mm - 12) : (zMin - 6);
    const pad = 11.0;
    const col = [0.76, 0.42, 0.16];
    if (jz > jawBot + 0.5) {
      mb.addSolidBox(jawXMin, jawXMax, jawYMax + gap, jawYMax + gap + pad, jawBot, jz, col, true);
      mb.addSolidBox(jawXMin, jawXMax, jawYMin - gap - pad, jawYMin - gap, jawBot, jz, col, true);
    }

    // Solid 3D Reusable Vise Work Stop seated cleanly against left finished edge at M.vise_stop_x_mm
    const showStop = typeof M.vise_stop_x_mm === 'number' && (M.reseat_at_segment == null || reseated);
    if (showStop) {
      const sx = M.vise_stop_x_mm - gap;
      const stopBodyCol = [0.22, 0.54, 0.80]; // anodized steel-blue L-bracket
      const stopPadCol = [0.92, 0.62, 0.18];  // hardened amber contact pad
      const armZBot = Math.max(jawBot + 2, zMin + 2);
      const armZTop = Math.min(-0.8, Math.max(armZBot + 8, jz - 0.5));
      // Rear clamp mount on fixed jaw (+Y)
      mb.addSolidBox(sx - 14, sx - 2, jawYMax + gap + 2, jawYMax + gap + pad + 4, armZBot, armZTop + 4, stopBodyCol, true);
      // Forward L-arm reaching down along left edge
      mb.addSolidBox(sx - 10, sx - 2.5, jawYMax - 18, jawYMax + gap + 2, armZBot + 1, armZTop, stopBodyCol, true);
      // Hardened contact pad touching x = vise_stop_x_mm
      mb.addSolidBox(sx - 2.5, sx, jawYMax - 16, jawYMax - 4, armZBot + 2, armZTop - 1, stopPadCol, true);
    }
  }

  // 3. Plan 5: Stepped 3D Soft Jaws cradling Op 1's finished contour below inherited_z_split
  if (M.workholding_type === 'soft_jaws' && M.soft_jaw_contour) {
    const sb = contourBounds2D(M.soft_jaw_contour) || { xMin, xMax, yMin, yMax };
    const pDepth = Math.max(4.0, M.soft_jaw_depth_mm || 10.0);
    const zSplit = typeof M.cad?.inherited_z_split === 'number' ? M.cad.inherited_z_split : 0.0;
    const zJawTop = Math.min(zSplit - 0.25, zMin + pDepth);
    const zShelfBot = zMin - 8.0;
    const jawPadY = 13.0;
    const jawPadX = 9.0;
    const softCol = [0.68, 0.44, 0.22];
    const shelfCol = [0.56, 0.36, 0.19];

    // Rear (+Y) soft jaw: lower floor shelf supporting part + stepped upper wall behind sb.yMax + end cheeks
    mb.addSolidBox(sb.xMin - jawPadX, sb.xMax + jawPadX, sb.yMax - 10, sb.yMax + jawPadY, zShelfBot, zMin - gap, shelfCol, true);
    if (zJawTop > zMin + 0.5) {
      mb.addSolidBox(sb.xMin - jawPadX, sb.xMax + jawPadX, sb.yMax + gap, sb.yMax + jawPadY, zMin - gap, zJawTop, softCol, true);
      mb.addSolidBox(sb.xMin - jawPadX, sb.xMin - gap, sb.yMax - 10, sb.yMax + gap, zMin - gap, zJawTop, softCol, true);
      mb.addSolidBox(sb.xMax + gap, sb.xMax + jawPadX, sb.yMax - 10, sb.yMax + gap, zMin - gap, zJawTop, softCol, true);
    }

    // Front (-Y) soft jaw: lower floor shelf supporting part + stepped upper wall in front of sb.yMin + end cheeks
    mb.addSolidBox(sb.xMin - jawPadX, sb.xMax + jawPadX, sb.yMin - jawPadY, sb.yMin + 10, zShelfBot, zMin - gap, shelfCol, true);
    if (zJawTop > zMin + 0.5) {
      mb.addSolidBox(sb.xMin - jawPadX, sb.xMax + jawPadX, sb.yMin - jawPadY, sb.yMin - gap, zMin - gap, zJawTop, softCol, true);
      mb.addSolidBox(sb.xMin - jawPadX, sb.xMin - gap, sb.yMin - gap, sb.yMin + 10, zMin - gap, zJawTop, softCol, true);
      mb.addSolidBox(sb.xMax + gap, sb.xMax + jawPadX, sb.yMin - gap, sb.yMin + 10, zMin - gap, zJawTop, softCol, true);
    }
  }

  // 4. Plan 2: Low-Profile End Toe Clamps (dark gunmetal base + bronze clamping jaw)
  if (Array.isArray(M.toe_clamps)) {
    const baseCol = [0.30, 0.35, 0.42];
    const jawCol = [0.82, 0.48, 0.16];
    for (const tc of M.toe_clamps) {
      const notYetInstalled = tc.installed_at_segment != null && fullCount < tc.installed_at_segment;
      const released = tc.released_at_segment != null && fullCount >= tc.released_at_segment;
      if (notYetInstalled || released) continue;
      const zBot = zMin - 3.0;
      const zTop = Math.max(zBot + 4.0, tc.z_top ?? (zMin + 8));
      const zMid = zBot + (zTop - zBot) * 0.55;
      mb.addSolidBox(tc.x_min, tc.x_max, tc.y_min, tc.y_max, zBot, zMid, baseCol, true);
      mb.addSolidBox(tc.x_min + 1.0, tc.x_max - 1.0, tc.y_min + 1.5, tc.y_max - 1.5, zMid, zTop, jawCol, true);
    }
  }

  // 5. Plan 4: Machined Aluminum Grid Fixture Subplate + Ground Steel Cylindrical Dowel Pins
  if (M.subplate) {
    const sub = M.subplate;
    const subCol = [0.43, 0.49, 0.57];
    const subZTop = sub.z_top - 0.04;
    mb.addSolidBox(sub.x_min, sub.x_max, sub.y_min, sub.y_max, sub.z_bottom, subZTop, subCol, true);

    // Subtle precision tooling grid lines etched on subplate top surface
    const gridCol = theme === 'light' ? [0.28, 0.34, 0.42] : [0.22, 0.28, 0.36];
    const gStep = 20;
    const gz = subZTop + 0.01;
    for (let gx = Math.ceil(sub.x_min / gStep) * gStep; gx < sub.x_max; gx += gStep) {
      mb.addEdge(gx, sub.y_min, gz, gx, sub.y_max, gz, gridCol);
    }
    for (let gy = Math.ceil(sub.y_min / gStep) * gStep; gy < sub.y_max; gy += gStep) {
      mb.addEdge(sub.x_min, gy, gz, sub.x_max, gy, gz, gridCol);
    }

    // Polished ground steel cylindrical dowel pins rising through Op 1 flipped holes
    const pinCol = [0.88, 0.91, 0.96];
    const pinTopCol = [0.94, 0.96, 0.99];
    for (const pin of sub.pins || []) {
      const r = Math.max(1.0, (pin.dia || 8) * 0.5 - 0.03);
      const ch = Math.min(0.45, r * 0.25);
      const pBot = pin.z_bottom ?? subZTop;
      const pTop = pin.z_top ?? (pBot + 12);
      if (pTop <= pBot + 0.5) continue;
      const outerLoop = tessellateContour2D({ shape: 'circle', cx: pin.x, cy: pin.y, dia: r * 2 }, 0, { circleSegs: 32 });
      const topLoop = tessellateContour2D({ shape: 'circle', cx: pin.x, cy: pin.y, dia: Math.max(0.4, (r - ch) * 2) }, 0, { circleSegs: 32 });
      mb.addExtrudedWall(outerLoop, pBot, pTop - ch, true, pinCol, false);
      mb.addChamferRibbon(outerLoop, pTop - ch, topLoop, pTop, true, pinTopCol);
      mb.addHorizontalFace(topLoop, [], pTop, true, pinTopCol);
      mb.addEdgeLoop2D(outerLoop, pBot);
      mb.addEdgeLoop2D(outerLoop, pTop - ch);
      mb.addEdgeLoop2D(topLoop, pTop);
    }
  }

  // 6. Active Strap Clamps (Plan 3 / Clamp Swap — Two-Part Clamping Toe + Outboard Strap & Heel Block)
  if (Array.isArray(M.clamps)) {
    const fallbackCol = [0.84, 0.46, 0.14];
    const toeCol = [0.86, 0.48, 0.14];   // warm bronze/copper clamping nose on workpiece
    const strapCol = [0.52, 0.56, 0.62]; // brushed steel strap bar outboard of workpiece edge
    const heelCol = [0.32, 0.37, 0.44];  // dark gunmetal heel/step block dropping to table zMin
    for (const cl of M.clamps) {
      const notYetInstalled = cl.installed_at_segment != null && fullCount < cl.installed_at_segment;
      const released = cl.released_at_segment != null && fullCount >= cl.released_at_segment;
      if (notYetInstalled || released) continue;
      const zBot = cl.z_top > zMax + 0.25 ? zMax + 0.05 : zMax - 1.0;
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
      const straddlesOutside = !isThroughHole && Math.max(outPY, outMY, outPX, outMX) > 0.5;

      if (!straddlesOutside) {
        mb.addSolidBox(cl.x_min, cl.x_max, cl.y_min, cl.y_max, zBot, zTop, fallbackCol, true);
        continue;
      }

      const ix0 = Math.max(cl.x_min, wx0);
      const ix1 = Math.min(cl.x_max, wx1);
      const iy0 = Math.max(cl.y_min, wy0);
      const iy1 = Math.min(cl.y_max, wy1);
      const hasInboard = (ix1 - ix0) > 0.25 && (iy1 - iy0) > 0.25;

      if (hasInboard) {
        // Clamping Toe sitting squarely on the workpiece (visualizes exact bite overlap)
        mb.addSolidBox(ix0, ix1, iy0, iy1, zBot, zTop, toeCol, true);
      }

      // Exact non-overlapping outboard strips (steel strap bar + gunmetal heel block)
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
        // Steel strap bar bridging cleanly from the bronze clamping toe outward over the edge
        mb.addSolidBox(s.x0, s.x1, s.y0, s.y1, zBot, zTop, strapCol, true);
        // Dark gunmetal heel/step block dropping down to zMin under the outboard strap arm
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
            mb.addSolidBox(hx0, hx1, hy0, hy1, zMin, zBot, heelCol, true);
          }
        }
      }
    }
  }

  return mb.finish();
}

/* ===== LATHE 270-DEGREE 3D REVOLVED CUTAWAY CAD SOLID + 3 CHUCK JAWS ===== */

/**
 * Build a smooth 270° revolved 3D metallic shaft from Lathe `(z_bins, od, id)` with:
 * - Smooth cylindrical & conical normals around world X axis (`x = z_mm`, `y = r*cos(a)`, `z = r*sin(a)`)
 * - 90° cutaway window facing the front-upper camera quadrant (`[-90°..0°]` open; solid `[0°..270°]`)
 * - Two flat cutaway cross-section planes shaded in warm bright machined steel
 * - Crisp dark CAD edge loops on steps, grooves, bores, and cutaway boundaries
 * - 3 solid shaded 3D chuck jaws spaced 120° apart gripping the raw bar OD inside `[jawZ0..jawZ1]`
 */
const MAX_3D_GEOMETRIC_THREAD_PITCHES = 60;

function sampleLatheArrayAtZ(zBins, arr, z) {
  const n = zBins.length;
  if (n === 0) return 0;
  if (z <= zBins[0]) return arr[0];
  if (z >= zBins[n - 1]) return arr[n - 1];
  const span = zBins[n - 1] - zBins[0];
  if (span <= 1e-9) return arr[0];
  const f = ((z - zBins[0]) / span) * (n - 1);
  const i0 = Math.max(0, Math.min(n - 2, Math.floor(f)));
  const t = f - i0;
  return arr[i0] + (arr[i0 + 1] - arr[i0]) * t;
}

function nearestLatheBin(zBins, z) {
  const n = zBins.length;
  if (n <= 1) return 0;
  const span = zBins[n - 1] - zBins[0];
  if (span <= 1e-9) return 0;
  return Math.max(0, Math.min(n - 1, Math.round(((z - zBins[0]) / span) * (n - 1))));
}

/**
 * Evaluate exact ISO 60° sawtooth groove factor in [0..1] (0 = crest, 1 = root) at axial position `z`
 * inside a thread zone `th`, honoring pull-out chamfer at `z_end_mm` and progressive `depthFraction`.
 */
export function evalLatheThreadGrooveFactor(th, z) {
  const zLo = Math.min(th.z_start_mm, th.z_end_mm);
  const zHi = Math.max(th.z_start_mm, th.z_end_mm);
  if (z < zLo - 1e-4 || z > zHi + 1e-4) return 0;
  const pitch = Math.max(0.2, th.pitch_mm || 1.5);
  const progress = th.depthFraction != null ? Math.max(0, Math.min(1, th.depthFraction)) : 1;
  if (progress <= 0.01) return 0;

  const u = (((z - zLo) % pitch) + pitch) % pitch;
  const phase = u / pitch;
  let groove = 0;
  if (phase <= 0.125 || phase >= 0.875) {
    groove = 0;
  } else if (phase < 0.4375) {
    groove = (phase - 0.125) / 0.3125;
  } else if (phase <= 0.5625) {
    groove = 1;
  } else {
    groove = (0.875 - phase) / 0.3125;
  }

  const chamferLen = ((th.chamfer_tenths || 0) / 10) * pitch;
  let env = 1;
  if (chamferLen > 0.05) {
    const distFromEnd = Math.abs(z - th.z_end_mm);
    if (distFromEnd < chamferLen) {
      env = Math.max(0, distFromEnd / chamferLen);
    }
  }
  return groove * env * progress;
}

export function buildLathe3DCutawayMesh(L, od, id, theme = 'dark', stepDiff = null, activeThreads = [], showFixtures = true, activeKnurls = []) {
  const ec = getEdgeColor(theme);
  const mb = new MeshBuilder(ec);
  const zBins = L.z_bins || [];
  const nBins = zBins.length;
  if (nBins < 2) return mb.finish();

  const COL_OD = [0.78, 0.83, 0.88];
  const COL_THREAD_OD = [0.64, 0.72, 0.82];
  const COL_KNURL_A = [0.68, 0.72, 0.78];
  const COL_KNURL_B = [0.50, 0.56, 0.64];
  const COL_ID = [0.54, 0.64, 0.74];
  const COL_THREAD_ID = [0.46, 0.57, 0.70];
  const COL_END = [0.70, 0.76, 0.82];
  const COL_CUTAWAY = [0.88, 0.78, 0.66]; // warm machined cross-section steel so internal bore pops!
  const COL_UNCUT = [0.98, 0.34, 0.22];
  const COL_UNCUT_CUT = [0.98, 0.30, 0.18];
  const COL_OVERCUT = [0.96, 0.14, 0.22];

  const validKnurls = (Array.isArray(activeKnurls) ? activeKnurls : []).filter(
    (kn) => kn && kn.side !== 'face' && Math.abs((kn.z_start_mm ?? 0) - (kn.z_end_mm ?? 0)) > 0.2
  );

  const validThreads = (Array.isArray(activeThreads) ? activeThreads : []).filter(
    (th) => th && (th.pitch_mm || 0) >= 0.2 && Math.abs((th.z_start_mm ?? 0) - (th.z_end_mm ?? 0)) > 0.2
  );
  const geomThreads = [];
  const cosmeticThreads = [];
  for (const th of validThreads) {
    const pitches = Math.abs(th.z_start_mm - th.z_end_mm) / Math.max(0.2, th.pitch_mm);
    if (pitches <= MAX_3D_GEOMETRIC_THREAD_PITCHES) {
      geomThreads.push(th);
    } else {
      cosmeticThreads.push(th);
    }
  }

  const spanStatus = (arr, i0, i1) => {
    if (!arr) return 0;
    if (i1 - i0 <= 1) return arr[i0] === arr[i1] ? arr[i0] : 0;
    return arr[(i0 + i1) >> 1];
  };

  // Downsample adjacent identical-radius bins so we get razor-sharp steps with compact triangles!
  const runs = [];
  let runStart = -1;
  for (let i = 0; i < nBins; i++) {
    const solid = od[i] - id[i] > 0.04;
    if (solid && runStart === -1) runStart = i;
    if (!solid && runStart !== -1) {
      runs.push([runStart, i - 1]);
      runStart = -1;
    }
  }
  if (runStart !== -1) runs.push([runStart, nBins - 1]);

  // 270-degree solid sweep: aStart = 0 (pointing +Y), aEnd = 1.5*PI (pointing -Z) -> opens front-lower/upper quadrant nicely
  // Actually in our default Iso camera (yaw=-38°, pitch=+33°, camera looks from -Y/+Z toward origin):
  // The front-upper quadrant facing the camera is y < 0, z > 0, i.e. angle in [90°..180°] (PI/2 .. PI)!
  // So sweeping the SOLID from a0 = PI (180°) around to a1 = 2.5*PI (450° = 90°) leaves [90°..180°] open right toward the camera!!
  const isHex = L.stock_form === 'hex_bar' && Number.isFinite(L.stock_across_flats_mm) && L.stock_across_flats_mm > 0;
  const hexFlatR = isHex ? L.stock_across_flats_mm * 0.5 : Infinity;
  const hexRadiusAt = (theta) => {
    if (!isHex) return Infinity;
    const sector = Math.PI / 3;
    const mod = ((theta % sector) + sector) % sector;
    const delta = mod - Math.PI / 6;
    return hexFlatR / Math.max(Math.cos(delta), 1e-6);
  };

  const aStart = Math.PI;
  const aSpan = Math.PI * 1.5; // 270 degrees
  // For hex_bar: 54 slices = 5° per slice -> exact vertices at every 60° corner (s%12===0) and 30° flat midpoint (s%12===6)!
  const slices = isHex ? 54 : 48;
  const angles = [];
  const hexR = [];
  for (let s = 0; s <= slices; s++) {
    const a = aStart + (s / slices) * aSpan;
    angles.push([a, Math.cos(a), Math.sin(a)]);
    hexR.push(hexRadiusAt(a));
  }
  const clampOd = (r, s) => (isHex ? Math.min(r, hexR[s]) : r);
  const addFlatTri = (ax, ay, az, bx, by, bz, cx, cy, cz, col) => {
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const fnx = uy * vz - uz * vy;
    const fny = uz * vx - ux * vz;
    const fnz = ux * vy - uy * vx;
    const flen = Math.hypot(fnx, fny, fnz);
    if (flen < 1e-9) return;
    const inv = 1 / flen;
    mb.addTri(
      ax, ay, az, fnx * inv, fny * inv, fnz * inv,
      bx, by, bz, fnx * inv, fny * inv, fnz * inv,
      cx, cy, cz, fnx * inv, fny * inv, fnz * inv,
      col
    );
  };

  for (const [rStart, rEnd] of runs) {
    // Keep only key Z stations where radius changes or every ~2mm for clean fast mesh
    const stations = [rStart];
    for (let i = rStart + 1; i < rEnd; i++) {
      const prev = stations[stations.length - 1];
      const dOd = Math.abs(od[i] - od[i - 1]) + Math.abs(od[i + 1] - od[i]);
      const dId = Math.abs(id[i] - id[i - 1]) + Math.abs(id[i + 1] - id[i]);
      let keepDiff = false;
      if (stepDiff) {
        const odStArr = stepDiff.odStatus;
        const idStArr = stepDiff.idStatus;
        const tOdArr = stepDiff.targetOd;
        const tIdArr = stepDiff.targetId;
        if (
          odStArr[i] !== odStArr[i - 1] ||
          odStArr[i] !== odStArr[i + 1] ||
          idStArr[i] !== idStArr[i - 1] ||
          idStArr[i] !== idStArr[i + 1] ||
          (tOdArr[i] >= 0 && tOdArr[i - 1] >= 0 && Math.abs(tOdArr[i] - tOdArr[i - 1]) > 0.05) ||
          (tIdArr[i] > 0.05 && tIdArr[i - 1] > 0.05 && Math.abs(tIdArr[i] - tIdArr[i - 1]) > 0.05) ||
          ((odStArr[i] || idStArr[i]) && zBins[i] - zBins[prev] >= 0.6)
        ) {
          keepDiff = true;
        }
      }
      if (keepDiff || dOd > 0.015 || dId > 0.015 || zBins[i] - zBins[prev] >= 2.5) {
        stations.push(i);
      }
    }
    if (stations[stations.length - 1] !== rEnd) stations.push(rEnd);

    // Sharpen single-bin vertical shoulders / groove walls into crisp 90° annular risers at zMid
    // while keeping genuine tapers, chamfers, and fillets smooth.
    const isSharpBinStep = (arr, i0, i1) => {
      if (i1 !== i0 + 1) return false;
      const dz = Math.abs(zBins[i1] - zBins[i0]);
      if (dz < 1e-6) return false;
      const dr = Math.abs(arr[i1] - arr[i0]);
      if (dr <= dz * 2.5) return false;
      const leftFlat = i0 <= rStart || Math.abs(arr[i0] - arr[i0 - 1]) < dz * 0.45;
      const rightFlat = i1 >= rEnd || Math.abs(arr[i1 + 1] - arr[i1]) < dz * 0.45;
      return leftFlat || rightFlat;
    };
    const nodes = [];
    for (let k = 0; k < stations.length; k++) {
      const idx = stations[k];
      nodes.push({ z: zBins[idx], od: od[idx], id: id[idx], binIdx: idx, isOdTh: false, isIdTh: false });
      if (k + 1 < stations.length) {
        const nxt = stations[k + 1];
        const sharpOd = isSharpBinStep(od, idx, nxt);
        const sharpId = isSharpBinStep(id, idx, nxt);
        if (sharpOd || sharpId) {
          const zMid = 0.5 * (zBins[idx] + zBins[nxt]);
          const midOd0 = sharpOd ? od[idx] : 0.5 * (od[idx] + od[nxt]);
          const midOd1 = sharpOd ? od[nxt] : 0.5 * (od[idx] + od[nxt]);
          const midId0 = sharpId ? id[idx] : 0.5 * (id[idx] + id[nxt]);
          const midId1 = sharpId ? id[nxt] : 0.5 * (id[idx] + id[nxt]);
          nodes.push({ z: zMid, od: midOd0, id: midId0, binIdx: idx, isOdTh: false, isIdTh: false });
          nodes.push({ z: zMid, od: midOd1, id: midId1, binIdx: nxt, isOdTh: false, isIdTh: false });
        }
      }
    }

    // Splice exact V-groove tooth nodes inside geometric thread zones (up to 60 pitches) and knurl bands
    const runZMin = zBins[rStart];
    const runZMax = zBins[rEnd];
    const extraZ = [];
    if (geomThreads.length > 0) {
      for (const th of geomThreads) {
        const zLo = Math.max(runZMin, Math.min(th.z_start_mm, th.z_end_mm));
        const zHi = Math.min(runZMax, Math.max(th.z_start_mm, th.z_end_mm));
        if (zHi <= zLo + 0.1) continue;
        const pitch = Math.max(0.2, th.pitch_mm);
        extraZ.push(zLo, zHi);
        const nP = Math.ceil((zHi - zLo) / pitch);
        for (let p = 0; p < nP; p++) {
          const zBase = zLo + p * pitch;
          for (const frac of [0.125, 0.5, 0.875]) {
            const zt = zBase + frac * pitch;
            if (zt > zLo + 0.01 && zt < zHi - 0.01) extraZ.push(zt);
          }
        }
      }
    }
    if (validKnurls.length > 0) {
      for (const kn of validKnurls) {
        const zLo = Math.max(runZMin, Math.min(kn.z_start_mm, kn.z_end_mm));
        const zHi = Math.min(runZMax, Math.max(kn.z_start_mm, kn.z_end_mm));
        if (zHi <= zLo + 0.1) continue;
        const kStep = Math.max(0.8, Math.min(2.0, (kn.pitch_mm || 0.8) * 1.5));
        extraZ.push(zLo, zHi);
        for (let zk = zLo + kStep; zk < zHi - 0.1; zk += kStep) {
          extraZ.push(zk);
        }
      }
    }
    if (extraZ.length > 0) {
      for (const zt of extraZ) {
        nodes.push({
          z: zt,
          od: sampleLatheArrayAtZ(zBins, od, zt),
          id: sampleLatheArrayAtZ(zBins, id, zt),
          binIdx: nearestLatheBin(zBins, zt),
          isOdTh: false,
          isIdTh: false,
          knurlPattern: null,
        });
      }
      nodes.sort((a, b) => a.z - b.z);
    }
    if (geomThreads.length > 0) {
      for (const nd of nodes) {
        for (const th of geomThreads) {
          const zLo = Math.min(th.z_start_mm, th.z_end_mm);
          const zHi = Math.max(th.z_start_mm, th.z_end_mm);
          if (nd.z < zLo - 1e-4 || nd.z > zHi + 1e-4) continue;
          const g = evalLatheThreadGrooveFactor(th, nd.z);
          const taperFrac = zHi > zLo ? (nd.z - zLo) / (zHi - zLo) : 0;
          const rTaper = (th.taper_mm || 0) * taperFrac;
          const majorR = Math.max(0.5, (th.major_dia_mm || 20) * 0.5 + rTaper);
          const minorR = Math.max(0.2, (th.minor_dia_mm || (majorR * 2 - 1.5)) * 0.5 + rTaper);
          if (th.side === 'id') {
            if (nd.id > 0.05 && nd.id <= majorR + 0.1) {
              nd.isIdTh = true;
              const crestR = Math.max(nd.id, minorR);
              nd.id = Math.min(nd.od - 0.05, Math.max(nd.id, crestR + g * Math.max(0, majorR - crestR)));
            }
          } else if (nd.od > minorR + 0.03) {
            nd.isOdTh = true;
            const crestR = Math.min(nd.od, majorR);
            nd.od = Math.max(nd.id + 0.05, Math.min(nd.od, crestR - g * Math.max(0, crestR - minorR)));
          }
        }
      }
    }
    if (validKnurls.length > 0) {
      for (const nd of nodes) {
        for (const kn of validKnurls) {
          const zLo = Math.min(kn.z_start_mm, kn.z_end_mm);
          const zHi = Math.max(kn.z_start_mm, kn.z_end_mm);
          if (nd.z >= zLo - 1e-3 && nd.z <= zHi + 1e-3) {
            nd.knurlPattern = kn.pattern || 'diamond';
          }
        }
      }
    }

    // 1. Revolved OD & ID skins + step edge rings
    for (let k = 0; k < nodes.length - 1; k++) {
      const n0 = nodes[k];
      const n1 = nodes[k + 1];
      const i0 = n0.binIdx;
      const i1 = n1.binIdx;
      const x0 = n0.z, x1 = n1.z;
      const r0 = n0.od, r1 = n1.od;
      const ir0 = n0.id, ir1 = n1.id;
      const segOdThread = n0.isOdTh && n1.isOdTh;
      const segIdThread = n0.isIdTh && n1.isIdTh;
      const segKnurlPat = n0.knurlPattern && n1.knurlPattern ? n0.knurlPattern : null;

      const odSt = stepDiff ? spanStatus(stepDiff.odStatus, i0, i1) : 0;
      const idSt = stepDiff ? spanStatus(stepDiff.idStatus, i0, i1) : 0;
      const odSkinCol = odSt === 1 ? COL_UNCUT : odSt === 2 ? COL_OVERCUT : (segOdThread ? COL_THREAD_OD : COL_OD);
      const idSkinCol = idSt === 1 ? COL_UNCUT : idSt === 2 ? COL_OVERCUT : (segIdThread ? COL_THREAD_ID : COL_ID);

      // OD skin normal slope
      const dx = x1 - x0;
      const dr = r1 - r0;
      const len = Math.hypot(dx, dr) || 1;
      const nx = -dr / len;
      const nr = dx / len;

      const useHexOd = isHex && (r0 > hexFlatR + 1e-4 || r1 > hexFlatR + 1e-4);

      for (let s = 0; s < slices; s++) {
        const [, c0, s0] = angles[s];
        const [, c1, s1] = angles[s + 1];
        const quadOdCol = (odSt === 0 && segKnurlPat)
          ? (segKnurlPat === 'straight'
            ? (s % 2 === 0 ? COL_KNURL_A : COL_KNURL_B)
            : ((k + s) % 2 === 0 ? COL_KNURL_A : COL_KNURL_B))
          : odSkinCol;
        if (useHexOd) {
          const r00 = clampOd(r0, s);
          const r01 = clampOd(r0, s + 1);
          const r10 = clampOd(r1, s);
          const r11 = clampOd(r1, s + 1);
          // Flat-shaded exact geometric normals so hex flats & partially turned corners shade crisply!
          addFlatTri(
            x0, c0 * r00, s0 * r00,
            x1, c1 * r11, s1 * r11,
            x1, c0 * r10, s0 * r10,
            quadOdCol
          );
          addFlatTri(
            x0, c0 * r00, s0 * r00,
            x0, c1 * r01, s1 * r01,
            x1, c1 * r11, s1 * r11,
            quadOdCol
          );
        } else {
          // Outward CCW around +X: (+T) x (+X) = +R
          mb.addTri(
            x0, c0 * r0, s0 * r0, nx, c0 * nr, s0 * nr,
            x1, c1 * r1, s1 * r1, nx, c1 * nr, s1 * nr,
            x1, c0 * r1, s0 * r1, nx, c0 * nr, s0 * nr,
            quadOdCol
          );
          mb.addTri(
            x0, c0 * r0, s0 * r0, nx, c0 * nr, s0 * nr,
            x0, c1 * r0, s1 * r0, nx, c1 * nr, s1 * nr,
            x1, c1 * r1, s1 * r1, nx, c1 * nr, s1 * nr,
            quadOdCol
          );
        }

        // ID bore skin (inward facing: (+X) x (+T) = -R)
        if (ir0 > 0.05 || ir1 > 0.05) {
          const idr = ir1 - ir0;
          const ilen = Math.hypot(dx, idr) || 1;
          const inx = idr / ilen;
          const inr = -dx / ilen;
          mb.addTri(
            x0, c0 * ir0, s0 * ir0, inx, c0 * inr, s0 * inr,
            x1, c0 * ir1, s0 * ir1, inx, c0 * inr, s0 * inr,
            x1, c1 * ir1, s1 * ir1, inx, c1 * inr, s1 * inr,
            idSkinCol
          );
          mb.addTri(
            x0, c0 * ir0, s0 * ir0, inx, c0 * inr, s0 * inr,
            x1, c1 * ir1, s1 * ir1, inx, c1 * inr, s1 * inr,
            x0, c1 * ir0, s1 * ir0, inx, c1 * inr, s1 * inr,
            idSkinCol
          );
        }
      }

      // Crisp longitudinal hex corner ridges on unturned hex sections (corners at s % 12 === 0)
      if (isHex && Math.abs(dx) > 1e-4 && (r0 > hexFlatR + 0.05 || r1 > hexFlatR + 0.05)) {
        for (let s = 0; s <= slices; s += 12) {
          if (r0 >= hexR[s] - 0.05 && r1 >= hexR[s] - 0.05) {
            const [, cs, ss] = angles[s];
            const rs0 = clampOd(r0, s);
            const rs1 = clampOd(r1, s);
            mb.addEdge(x0, cs * rs0, ss * rs0, x1, cs * rs1, ss * rs1);
          }
        }
      }

      // Crisp CAD circular/hexagonal arc edges whenever OD or ID steps noticeably (skip per-tooth flood)
      if (!segOdThread && Math.abs(dr) > 0.25) {
        for (let s = 0; s < slices; s++) {
          const [, c0, s0] = angles[s];
          const [, c1, s1] = angles[s + 1];
          const r00 = clampOd(r0, s), r01 = clampOd(r0, s + 1);
          const r10 = clampOd(r1, s), r11 = clampOd(r1, s + 1);
          mb.addEdge(x0, c0 * r00, s0 * r00, x0, c1 * r01, s1 * r01);
          mb.addEdge(x1, c0 * r10, s0 * r10, x1, c1 * r11, s1 * r11);
        }
      }

      // Two flat 90° cutaway cross-section planes at angle[0] (180°, normal +Z) & angle[slices] (90°, normal -Y)
      const tOd0 = stepDiff ? stepDiff.targetOd[i0] : -1;
      const tOd1 = stepDiff ? stepDiff.targetOd[i1] : -1;
      const tId0 = stepDiff ? stepDiff.targetId[i0] : -1;
      const tId1 = stepDiff ? stepDiff.targetId[i1] : -1;
      const hasUncutOd = Boolean(stepDiff && odSt === 1 && tOd0 >= 0 && tOd1 >= 0);
      const hasUncutId = Boolean(stepDiff && idSt === 1 && tId0 > 0.05 && tId1 > 0.05);

      const addCutawayPlane = (sliceIdx, cnx, cny, cnz, invertOrder) => {
        const [, ca, sa] = angles[sliceIdx];
        const cr0 = clampOd(r0, sliceIdx);
        const cr1 = clampOd(r1, sliceIdx);
        const splitOd0 = hasUncutOd ? clamp(tOd0, ir0, cr0) : cr0;
        const splitOd1 = hasUncutOd ? clamp(tOd1, ir1, cr1) : cr1;
        const splitId0 = hasUncutId ? clamp(tId0, ir0, splitOd0) : ir0;
        const splitId1 = hasUncutId ? clamp(tId1, ir1, splitOd1) : ir1;
        if (Math.abs(x1 - x0) > 1e-6) {
          const pushBand = (ra0, rb0, ra1, rb1, col) => {
            if (rb0 - ra0 <= 1e-4 && rb1 - ra1 <= 1e-4) return;
            if (invertOrder) {
              mb.addFlatQuad(
                x0, ca * rb0, sa * rb0,
                x1, ca * rb1, sa * rb1,
                x1, ca * ra1, sa * ra1,
                x0, ca * ra0, sa * ra0,
                cnx, cny, cnz,
                col
              );
            } else {
              mb.addFlatQuad(
                x0, ca * ra0, sa * ra0,
                x1, ca * ra1, sa * ra1,
                x1, ca * rb1, sa * rb1,
                x0, ca * rb0, sa * rb0,
                cnx, cny, cnz,
                col
              );
            }
          };

          if (hasUncutId) {
            pushBand(ir0, splitId0, ir1, splitId1, COL_UNCUT_CUT);
            mb.addEdge(x0, ca * splitId0, sa * splitId0, x1, ca * splitId1, sa * splitId1);
          }
          pushBand(splitId0, splitOd0, splitId1, splitOd1, COL_CUTAWAY);
          if (hasUncutOd) {
            pushBand(splitOd0, cr0, splitOd1, cr1, COL_UNCUT_CUT);
            mb.addEdge(x0, ca * splitOd0, sa * splitOd0, x1, ca * splitOd1, sa * splitOd1);
          }
        }
        mb.addEdge(x0, ca * cr0, sa * cr0, x1, ca * cr1, sa * cr1);
        if (ir0 > 0.05 || ir1 > 0.05) mb.addEdge(x0, ca * ir0, sa * ir0, x1, ca * ir1, sa * ir1);
      };

      addCutawayPlane(0, 0, 0, 1, true); // (-1, 0) -> plane z = 0, y <= 0, outward normal (0, 0, +1)
      addCutawayPlane(slices, 0, -1, 0, false); // (0, +1) -> plane y = 0, z >= 0, outward normal (0, -1, 0)
    }

    // 1b. Cosmetic helical-ring fallback for very long/fine-pitch threads (> 60 pitches)
    for (const th of cosmeticThreads) {
      const zLo = Math.max(runZMin, Math.min(th.z_start_mm, th.z_end_mm));
      const zHi = Math.min(runZMax, Math.max(th.z_start_mm, th.z_end_mm));
      if (zHi <= zLo + 0.2) continue;
      const ringCount = 36;
      const stepZ = (zHi - zLo) / ringCount;
      const pitch = Math.max(0.2, th.pitch_mm || 1.0);
      for (let r = 0; r <= ringCount; r++) {
        const zr = zLo + r * stepZ;
        const rSurf = th.side === 'id'
          ? sampleLatheArrayAtZ(zBins, id, zr)
          : sampleLatheArrayAtZ(zBins, od, zr) + 0.03;
        if (rSurf <= 0.1) continue;
        for (let s = 0; s < slices; s++) {
          const [, c0, s0] = angles[s];
          const [, c1, s1] = angles[s + 1];
          const zx0 = Math.min(zHi, Math.max(zLo, zr + (s / slices) * pitch * 0.75));
          const zx1 = Math.min(zHi, Math.max(zLo, zr + ((s + 1) / slices) * pitch * 0.75));
          mb.addEdge(zx0, c0 * rSurf, s0 * rSurf, zx1, c1 * rSurf, s1 * rSurf);
        }
      }
    }

    // 2. Annular end caps at rStart (normal -X) and rEnd (normal +X)
    const addEndCap = (idx, isRight) => {
      const x = zBins[idx];
      const rOut = od[idx];
      const rIn = id[idx];
      const nx = isRight ? 1 : -1;
      const rightSt = isRight && stepDiff ? stepDiff.odStatus[idx] : 0;
      const rightTargetOd = isRight && stepDiff ? stepDiff.targetOd[idx] : -1;
      const splitRight =
        rightSt === 1 && rightTargetOd >= 0
          ? clamp(rightTargetOd, rIn, rOut)
          : rightSt === 1
            ? rIn
            : rOut;
      const addAnnularRing = (raFn, rbFn, col) => {
        for (let s = 0; s < slices; s++) {
          const [, c0, s0] = angles[s];
          const [, c1, s1] = angles[s + 1];
          const ra0 = raFn(s), ra1 = raFn(s + 1);
          const rb0 = rbFn(s), rb1 = rbFn(s + 1);
          if (rb0 - ra0 <= 1e-4 && rb1 - ra1 <= 1e-4) continue;
          if (isRight) {
            mb.addFlatQuad(
              x, c0 * ra0, s0 * ra0,
              x, c0 * rb0, s0 * rb0,
              x, c1 * rb1, s1 * rb1,
              x, c1 * ra1, s1 * ra1,
              nx, 0, 0,
              col
            );
          } else {
            mb.addFlatQuad(
              x, c0 * rb0, s0 * rb0,
              x, c0 * ra0, s0 * ra0,
              x, c1 * ra1, s1 * ra1,
              x, c1 * rb1, s1 * rb1,
              nx, 0, 0,
              col
            );
          }
        }
      };

      if (rightSt === 1) {
        addAnnularRing(() => rIn, (s) => clampOd(splitRight, s), COL_END);
        addAnnularRing((s) => clampOd(splitRight, s), (s) => clampOd(rOut, s), COL_UNCUT);
        if (splitRight - rIn > 0.05 && rOut - splitRight > 0.05) {
          for (let s = 0; s < slices; s++) {
            const [, c0, s0] = angles[s];
            const [, c1, s1] = angles[s + 1];
            const sp0 = clampOd(splitRight, s);
            const sp1 = clampOd(splitRight, s + 1);
            mb.addEdge(x, c0 * sp0, s0 * sp0, x, c1 * sp1, s1 * sp1);
          }
        }
      } else {
        addAnnularRing(() => rIn, (s) => clampOd(rOut, s), rightSt === 2 ? COL_OVERCUT : COL_END);
      }

      for (let s = 0; s < slices; s++) {
        const [, c0, s0] = angles[s];
        const [, c1, s1] = angles[s + 1];
        const ro0 = clampOd(rOut, s);
        const ro1 = clampOd(rOut, s + 1);
        mb.addEdge(x, c0 * ro0, s0 * ro0, x, c1 * ro1, s1 * ro1);
        if (rIn > 0.05) mb.addEdge(x, c0 * rIn, s0 * rIn, x, c1 * rIn, s1 * rIn);
      }
      // Cutaway end-cap radial borders
      const [, ca0, sa0] = angles[0];
      const [, ca1, sa1] = angles[slices];
      const roStart = clampOd(rOut, 0);
      const roEnd = clampOd(rOut, slices);
      mb.addEdge(x, ca0 * rIn, sa0 * rIn, x, ca0 * roStart, sa0 * roStart);
      mb.addEdge(x, ca1 * rIn, sa1 * rIn, x, ca1 * roEnd, sa1 * roEnd);
    };
    addEndCap(rStart, false);
    addEndCap(rEnd, true);
  }

  // 3. Three solid shaded 3D chuck jaws gripping the bar/carried blank OD (seated cleanly on hex flats at AF/2 for hex_bar!)
  if (showFixtures) {
    appendLathe3DChuckJaws(mb, L);
  }

  return mb.finish();
}

/**
 * Append three solid shaded 3D chuck jaws gripping the bar/carried blank OD
 * (seated cleanly on hex flats at AF/2 for hex_bar, matching 2D Section jaw_face_z / grip_len).
 */
function appendLathe3DChuckJaws(mb, L) {
  if (!L) return;
  const gripLen = Math.max(0, L.grip_len_mm || 0);
  if (gripLen <= 0) return;

  const COL_JAW = [0.78, 0.43, 0.16];
  const zBins = Array.isArray(L.z_bins) ? L.z_bins : [];
  const nBins = zBins.length;
  const isHex = L.stock_form === 'hex_bar' && Number.isFinite(L.stock_across_flats_mm) && L.stock_across_flats_mm > 0;
  const hexFlatR = isHex ? L.stock_across_flats_mm * 0.5 : Infinity;

  const jawZ1 = L.jaw_face_z_mm != null ? L.jaw_face_z_mm : ((L.z_min_mm ?? 0) + gripLen);
  const jawZ0 = jawZ1 - gripLen;
  let jawBlankR = 0;
  const initOdArr = Array.isArray(L.initial_od_r) ? L.initial_od_r : null;
  if (initOdArr && initOdArr.length === nBins && nBins > 0) {
    const inset = jawZ1 - jawZ0 > 1.2 ? 0.35 : 0;
    for (let i = 0; i < nBins; i++) {
      if (zBins[i] >= jawZ0 + inset && zBins[i] <= jawZ1 - inset && initOdArr[i] > jawBlankR) {
        jawBlankR = initOdArr[i];
      }
    }
  }
  const baseSeatR = jawBlankR > 0.05 ? jawBlankR : (L.stock_dia_mm || 40) * 0.5;
  const jawSeatR = (isHex ? Math.min(baseSeatR, hexFlatR) : baseSeatR) + 0.08;
  const jawOuterR = jawSeatR + Math.max(15, jawSeatR * 0.65);
  const halfThick = isHex
    ? Math.min(Math.max(5, jawSeatR * 0.34), jawSeatR * 0.52)
    : Math.max(6, jawSeatR * 0.34);

  // For hex_bar, align all 3 jaws flush with hex flats (30°, 210°, 330°) while keeping the 90°..180° cutaway open!
  const jawAngles = isHex ? [30, 210, 330] : [15, 225, 315];
  for (const deg of jawAngles) {
    const a = (deg * Math.PI) / 180;
    const ca = Math.cos(a), sa = Math.sin(a);
    const ty = -sa, tz = ca; // tangent perpendicular to radial direction

    // 8 corners of oriented 3D jaw block along radial (ca, sa) and tangential (ty, tz)
    const pt = (x, r, t) => [x, ca * r + ty * t, sa * r + tz * t];
    const v0 = pt(jawZ0, jawSeatR, -halfThick);
    const v1 = pt(jawZ1, jawSeatR, -halfThick);
    const v2 = pt(jawZ1, jawOuterR, -halfThick);
    const v3 = pt(jawZ0, jawOuterR, -halfThick);
    const v4 = pt(jawZ0, jawSeatR, halfThick);
    const v5 = pt(jawZ1, jawSeatR, halfThick);
    const v6 = pt(jawZ1, jawOuterR, halfThick);
    const v7 = pt(jawZ0, jawOuterR, halfThick);

    const addOrientedFace = (a, b, c, d, nx, ny, nz) => {
      mb.addFlatQuad(a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], d[0], d[1], d[2], nx, ny, nz, COL_JAW);
    };
    // +tangent (v4,v5,v6,v7)
    addOrientedFace(v4, v5, v6, v7, 0, ty, tz);
    // -tangent (v0,v3,v2,v1)
    addOrientedFace(v0, v3, v2, v1, 0, -ty, -tz);
    // +radial outer (v3,v7,v6,v2)
    addOrientedFace(v3, v7, v6, v2, 0, ca, sa);
    // -radial inner contact (v0,v1,v5,v4)
    addOrientedFace(v0, v1, v5, v4, 0, -ca, -sa);
    // +X front jaw face (v1,v2,v6,v5)
    addOrientedFace(v1, v2, v6, v5, 1, 0, 0);
    // -X back jaw face (v0,v4,v7,v3)
    addOrientedFace(v0, v4, v7, v3, -1, 0, 0);

    // Crisp dark jaw edges
    const pairs = [
      [v0, v1], [v1, v2], [v2, v3], [v3, v0],
      [v4, v5], [v5, v6], [v6, v7], [v7, v4],
      [v0, v4], [v1, v5], [v2, v6], [v3, v7],
    ];
    for (const [p, q] of pairs) mb.addEdge(p[0], p[1], p[2], q[0], q[1], q[2]);
  }
}

/**
 * Build standalone 3D solid + crisp edge mesh for the 3 lathe chuck jaws
 * gripping along horizontal spindle +X at [jaw_face_z - grip_len, jaw_face_z].
 */
export function buildLathe3DChuckJawsMesh(L, theme = 'dark') {
  const ec = getEdgeColor(theme);
  const mb = new MeshBuilder(ec);
  appendLathe3DChuckJaws(mb, L);
  return mb.finish();
}

/* ===== LATHE 3D ANIMATED TAILSTOCK LIVE CENTER, QUILL & BODY ===== */

/**
 * Build a realistic hardware-accelerated 3D machined-steel lathe tailstock assembly along +X (= lathe +Z):
 * - 60° hardened live-center cone (with animated rotation flutes/stripes when engaged & spindle running)
 * - Tapered bearing nose & cylindrical bearing collar
 * - Ground cylindrical steel quill with 10mm graduation rings (telescoping in/out of the body)
 * - Cast-iron tailstock body housing, saddle base, quill lock handle, and rear handwheel
 * - Vivid red danger highlight on collision frames
 */
export function buildLathe3DTailstockMesh(ts, theme = 'dark') {
  const isColl = Boolean(ts && ts.isColliding);
  const ec = isColl ? [0.96, 0.18, 0.18] : getEdgeColor(theme);
  const mb = new MeshBuilder(ec);
  if (!ts || !Number.isFinite(ts.tipZ)) return mb.finish();

  const xTip = ts.tipZ;
  const stockR = Math.max(8, ts.stockRad || 20);
  const coneLen = clamp(ts.coneLen || Math.max(10, stockR * 0.55), 8, 22);
  const rCone = coneLen * Math.tan(Math.PI / 6); // exact 60° included angle (30° half-angle)
  const rNose = clamp(ts.noseRad || stockR * 0.68, Math.max(rCone + 2.5, 10), 22);
  const rQuill = clamp(ts.quillRad || stockR * 0.82, Math.max(rNose + 1.5, 13), 26);
  const noseTaperLen = 5.5;
  const collarLen = 15.0;
  const quillShoulderLen = 3.0;

  const xConeEnd = xTip + coneLen;
  const xCollarFront = xConeEnd + noseTaperLen;
  const xCollarBack = xCollarFront + collarLen;
  const xQuillStart = xCollarBack + quillShoulderLen;
  // Tailstock body stays anchored behind the retracted quill so the quill visually telescopes out!
  const minBodyFront = xQuillStart + 10.0;
  const xBodyFront = Math.max(minBodyFront, Number.isFinite(ts.bodyFrontZ) ? ts.bodyFrontZ : xQuillStart + 26.0);
  const bodyLen = clamp(ts.bodyLen || Math.max(38, stockR * 1.9), 34, 64);
  const xBodyBack = xBodyFront + bodyLen;

  const spinAngle = Number.isFinite(ts.spinAngle) ? ts.spinAngle : 0;
  const slices = 36;

  // Color palette (machined steel + dark cast iron, or collision-red highlight)
  const COL_CONE = isColl ? [0.95, 0.30, 0.30] : [0.88, 0.92, 0.96];
  const COL_SEAL = isColl ? [0.78, 0.18, 0.18] : [0.30, 0.36, 0.44];
  const COL_COLLAR = isColl ? [0.90, 0.28, 0.28] : [0.68, 0.74, 0.81];
  const COL_QUILL = isColl ? [0.84, 0.34, 0.34] : [0.78, 0.82, 0.88];
  const COL_BODY = isColl ? [0.62, 0.22, 0.24] : [0.28, 0.34, 0.42];
  const COL_BODY_DARK = isColl ? [0.50, 0.16, 0.18] : [0.21, 0.26, 0.33];
  const COL_ACCENT = isColl ? [0.98, 0.38, 0.24] : [0.84, 0.48, 0.18]; // lock lever / active collar accent
  const COL_SPIN_MARK = isColl ? [1.0, 0.85, 0.85] : (ts.engaged ? [0.16, 0.62, 0.94] : [0.20, 0.26, 0.34]);

  const angles = [];
  for (let s = 0; s <= slices; s++) {
    const a = (s / slices) * Math.PI * 2;
    angles.push([a, Math.cos(a), Math.sin(a)]);
  }

  const addRevolvedFrustum = (xa, xb, ra, rb, col, ringA = false, ringB = false) => {
    if (xb <= xa + 1e-4) return;
    const dx = xb - xa;
    const dr = rb - ra;
    const len = Math.hypot(dx, dr) || 1;
    const nx = -dr / len;
    const nr = dx / len;
    for (let s = 0; s < slices; s++) {
      const [, c0, s0] = angles[s];
      const [, c1, s1] = angles[s + 1];
      if (ra <= 1e-4) {
        // Pointed cone apex at xa
        const am = (angles[s][0] + angles[s + 1][0]) * 0.5;
        const cm = Math.cos(am), sm = Math.sin(am);
        mb.addTri(
          xa, 0, 0, nx, cm * nr, sm * nr,
          xb, c1 * rb, s1 * rb, nx, c1 * nr, s1 * nr,
          xb, c0 * rb, s0 * rb, nx, c0 * nr, s0 * nr,
          col
        );
      } else {
        mb.addTri(
          xa, c0 * ra, s0 * ra, nx, c0 * nr, s0 * nr,
          xb, c1 * rb, s1 * rb, nx, c1 * nr, s1 * nr,
          xb, c0 * rb, s0 * rb, nx, c0 * nr, s0 * nr,
          col
        );
        mb.addTri(
          xa, c0 * ra, s0 * ra, nx, c0 * nr, s0 * nr,
          xa, c1 * ra, s1 * ra, nx, c1 * nr, s1 * nr,
          xb, c1 * rb, s1 * rb, nx, c1 * nr, s1 * nr,
          col
        );
      }
      if (ringA && ra > 0.2) mb.addEdge(xa, c0 * ra, s0 * ra, xa, c1 * ra, s1 * ra);
      if (ringB && rb > 0.2) mb.addEdge(xb, c0 * rb, s0 * rb, xb, c1 * rb, s1 * rb);
    }
  };

  const addAnnularCapX = (x, rIn, rOut, isRight, col) => {
    if (rOut <= rIn + 0.05) return;
    const nx = isRight ? 1 : -1;
    for (let s = 0; s < slices; s++) {
      const [, c0, s0] = angles[s];
      const [, c1, s1] = angles[s + 1];
      if (isRight) {
        mb.addFlatQuad(
          x, c0 * rIn, s0 * rIn,
          x, c0 * rOut, s0 * rOut,
          x, c1 * rOut, s1 * rOut,
          x, c1 * rIn, s1 * rIn,
          nx, 0, 0, col
        );
      } else {
        mb.addFlatQuad(
          x, c0 * rOut, s0 * rOut,
          x, c0 * rIn, s0 * rIn,
          x, c1 * rIn, s1 * rIn,
          x, c1 * rOut, s1 * rOut,
          nx, 0, 0, col
        );
      }
    }
  };

  // 1. 60° Hardened Live-Center Cone
  addRevolvedFrustum(xTip, xConeEnd, 0, rCone, COL_CONE, false, true);

  // Rotating live-center visual cues (4 axial flutes along the cone + front nose bevel rotating at spinAngle)
  for (let k = 0; k < 4; k++) {
    const a = spinAngle + (k * Math.PI) / 2;
    const ca = Math.cos(a), sa = Math.sin(a);
    const xStart = xTip + coneLen * 0.22;
    const rStart = (xStart - xTip) * Math.tan(Math.PI / 6) + 0.06;
    const rEnd = rCone + 0.06;
    mb.addEdge(xStart, ca * rStart, sa * rStart, xConeEnd, ca * rEnd, sa * rEnd, COL_SPIN_MARK);
    mb.addEdge(xConeEnd, ca * rEnd, sa * rEnd, xCollarFront, ca * (rNose + 0.08), sa * (rNose + 0.08), COL_SPIN_MARK);
  }

  // 2. Tapered Bearing Nose Seal + Bearing Collar Housing
  addRevolvedFrustum(xConeEnd, xCollarFront, rCone, rNose, COL_SEAL, false, true);
  addRevolvedFrustum(xCollarFront, xCollarBack, rNose, rNose, COL_COLLAR, false, true);
  // Subtle accent ring band on front of bearing housing
  addRevolvedFrustum(xCollarFront + 2.0, xCollarFront + 4.2, rNose + 0.15, rNose + 0.15, COL_ACCENT, false, false);
  // Step shoulder from bearing collar up to quill
  addRevolvedFrustum(xCollarBack, xQuillStart, rNose, rQuill, COL_SEAL, false, true);

  // 3. Cylindrical Ground-Steel Tailstock Quill
  addRevolvedFrustum(xQuillStart, xBodyFront, rQuill, rQuill, COL_QUILL, false, true);
  // 10mm graduation rings along the exposed quill so telescoping motion is unmistakable
  for (let gx = xQuillStart + 8; gx < xBodyFront - 3; gx += 10) {
    for (let s = 0; s < slices; s += 2) {
      const [, c0, s0] = angles[s];
      const [, c1, s1] = angles[s + 1];
      mb.addEdge(gx, c0 * (rQuill + 0.05), s0 * (rQuill + 0.05), gx, c1 * (rQuill + 0.05), s1 * (rQuill + 0.05));
    }
  }

  // 4. Cast-Iron Tailstock Body Housing (front boss + cylindrical barrel + cast saddle base + lock lever + handwheel)
  const rBoss = rQuill + 4.5;
  const rBarrel = rQuill + 6.5;
  const xBossEnd = xBodyFront + 7.0;
  addAnnularCapX(xBodyFront, rQuill, rBoss, false, COL_BODY_DARK);
  addRevolvedFrustum(xBodyFront, xBossEnd, rBoss, rBoss, COL_BODY, true, true);
  addAnnularCapX(xBossEnd, rBoss, rBarrel, false, COL_BODY_DARK);
  addRevolvedFrustum(xBossEnd, xBodyBack, rBarrel, rBarrel, COL_BODY, true, true);
  addAnnularCapX(xBodyBack, 0, rBarrel, true, COL_BODY_DARK);

  // Lower cast saddle & base foot resting beneath the barrel down toward the bedways (-Z)
  const saddleHalfY = rBarrel * 0.88;
  const saddleBotZ = -Math.max(stockR * 1.55, rBarrel + 14);
  const saddleTopZ = -rBarrel * 0.25;
  mb.addSolidBox(xBossEnd + 1, xBodyBack - 2, -saddleHalfY, saddleHalfY, saddleBotZ, saddleTopZ, COL_BODY_DARK, true);
  // Wider bedway foot plate at the bottom
  mb.addSolidBox(xBossEnd - 3, xBodyBack + 2, -saddleHalfY * 1.25, saddleHalfY * 1.25, saddleBotZ - 6, saddleBotZ, COL_BODY, true);

  // Top quill-lock clamp lever on +Z
  const lockX = xBossEnd + 10;
  mb.addSolidBox(lockX - 3.5, lockX + 3.5, -3.5, 3.5, rBarrel - 1, rBarrel + 10, COL_ACCENT, true);
  mb.addSolidBox(lockX - 2.5, lockX + 12, -2.2, 2.2, rBarrel + 7.5, rBarrel + 11.5, COL_ACCENT, true);

  // Rear handwheel shaft & rim on +X
  const hwShaftEnd = xBodyBack + 10;
  const hwRimR = rBarrel * 0.78;
  addRevolvedFrustum(xBodyBack, hwShaftEnd, 4.5, 4.5, COL_QUILL, false, true);
  addRevolvedFrustum(hwShaftEnd, hwShaftEnd + 4.5, hwRimR, hwRimR, COL_BODY_DARK, true, true);
  addAnnularCapX(hwShaftEnd, 4.5, hwRimR, false, COL_BODY);
  addAnnularCapX(hwShaftEnd + 4.5, 0, hwRimR, true, COL_BODY);

  return mb.finish();
}
