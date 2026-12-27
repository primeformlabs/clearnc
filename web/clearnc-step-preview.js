/**
 * ClearNC Studio Lightweight 3D STEP CAD Mesh Decoder & Interactive WebGL Preview
 *
 * Decodes `cad_mesh` payloads from external STEP providers (v0.2.0 `indexed_f32_le_b64`
 * and non-indexed `tri_f32_le_b64` fallback) into interleaved WebGL1 buffers, and
 * provides a self-contained interactive 3D orbit/zoom preview widget for the Import STEP modal.
 *
 * Zero external dependencies. Self-contained ES module.
 */

function decodeBase64ToBytes(b64) {
  if (!b64 || typeof b64 !== 'string') return new Uint8Array(0);
  if (typeof atob === 'function') {
    const bin = atob(b64);
    const out = new Uint8Array(bin.length);
    for (let i = 0; i < bin.length; i++) out[i] = bin.charCodeAt(i);
    return out;
  }
  if (typeof Buffer !== 'undefined') {
    return new Uint8Array(Buffer.from(b64, 'base64'));
  }
  return new Uint8Array(0);
}

export function decodeFloat32LE(b64) {
  const bytes = decodeBase64ToBytes(b64);
  const count = bytes.byteLength >> 2;
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const out = new Float32Array(count);
  for (let i = 0; i < count; i++) out[i] = view.getFloat32(i * 4, true);
  return out;
}

export function decodeUint32LE(b64) {
  const bytes = decodeBase64ToBytes(b64);
  const count = bytes.byteLength >> 2;
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const out = new Uint32Array(count);
  for (let i = 0; i < count; i++) out[i] = view.getUint32(i * 4, true);
  return out;
}

export function encodeFloat32LEBase64(arr) {
  const f32 = arr instanceof Float32Array ? arr : Float32Array.from(arr);
  const bytes = new Uint8Array(f32.byteLength);
  const view = new DataView(bytes.buffer);
  for (let i = 0; i < f32.length; i++) view.setFloat32(i * 4, f32[i], true);
  return encodeBytesToBase64(bytes);
}

export function encodeUint32LEBase64(arr) {
  const u32 = arr instanceof Uint32Array ? arr : Uint32Array.from(arr);
  const bytes = new Uint8Array(u32.byteLength);
  const view = new DataView(bytes.buffer);
  for (let i = 0; i < u32.length; i++) view.setUint32(i * 4, u32[i], true);
  return encodeBytesToBase64(bytes);
}

function encodeBytesToBase64(bytes) {
  if (typeof btoa === 'function') {
    let bin = '';
    const chunk = 0x8000;
    for (let i = 0; i < bytes.length; i += chunk) {
      bin += String.fromCharCode(...bytes.subarray(i, i + chunk));
    }
    return btoa(bin);
  }
  if (typeof Buffer !== 'undefined') {
    return Buffer.from(bytes).toString('base64');
  }
  return '';
}

/**
 * Decode a `cad_mesh` object (v0.2.0 `indexed_f32_le_b64` or non-indexed `pos_f32_b64`)
 * into interleaved WebGL1 arrays matching ClearNC Studio's shaders:
 * - `triData`: Float32Array [x,y,z, nx,ny,nz, r,g,b] × triVertexCount
 * - `edgeData`: Float32Array [x,y,z, r,g,b] × edgeVertexCount
 *
 * @param {object} cadMesh
 * @param {object} [options]
 * @param {[number,number,number]} [options.faceColor=[0.28, 0.72, 0.88]]
 * @param {[number,number,number]} [options.edgeColor=[0.12, 0.92, 0.96]]
 * @param {'identity'|'lathe_z_to_x'} [options.axisMap='identity']
 */
export function decodeStepCadMesh(
  cadMesh,
  {
    faceColor = [0.28, 0.72, 0.88],
    edgeColor = [0.16, 0.92, 0.96],
    axisMap = 'identity',
  } = {}
) {
  if (!cadMesh || typeof cadMesh !== 'object') {
    return {
      triData: new Float32Array(0),
      triVertexCount: 0,
      triangleCount: 0,
      edgeData: new Float32Array(0),
      edgeVertexCount: 0,
      bbox: { min: [0, 0, 0], max: [0, 0, 0] },
      dimensions: { x: 0, y: 0, z: 0 },
      frame: 'raw_step',
      coordinateConvention: 'raw_step_mm',
    };
  }

  const mapPt =
    axisMap === 'lathe_z_to_x'
      ? (x, y, z) => [z, x, y]
      : (x, y, z) => [x, y, z];

  const [fr, fg, fb] = faceColor;
  const [er, eg, eb] = edgeColor;

  let triData = new Float32Array(0);
  let triVertexCount = 0;

  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
  const trackBbox = (x, y, z) => {
    if (x < minX) minX = x;
    if (y < minY) minY = y;
    if (z < minZ) minZ = z;
    if (x > maxX) maxX = x;
    if (y > maxY) maxY = y;
    if (z > maxZ) maxZ = z;
  };

  if (cadMesh.positions_f32_b64 && cadMesh.indices_u32_b64) {
    // Indexed v0.2.0 format: positions_f32_b64, normals_f32_b64, indices_u32_b64
    const pos = decodeFloat32LE(cadMesh.positions_f32_b64);
    const norm = cadMesh.normals_f32_b64 ? decodeFloat32LE(cadMesh.normals_f32_b64) : new Float32Array(0);
    const idx = decodeUint32LE(cadMesh.indices_u32_b64);
    const triCount = Math.floor(idx.length / 3);
    triVertexCount = triCount * 3;
    triData = new Float32Array(triVertexCount * 9);
    const hasNorms = norm.length >= pos.length && norm.length > 0;

    for (let t = 0; t < triCount; t++) {
      const i0 = idx[t * 3] * 3;
      const i1 = idx[t * 3 + 1] * 3;
      const i2 = idx[t * 3 + 2] * 3;
      if (i0 + 2 >= pos.length || i1 + 2 >= pos.length || i2 + 2 >= pos.length) continue;

      const p0 = mapPt(pos[i0], pos[i0 + 1], pos[i0 + 2]);
      const p1 = mapPt(pos[i1], pos[i1 + 1], pos[i1 + 2]);
      const p2 = mapPt(pos[i2], pos[i2 + 1], pos[i2 + 2]);

      // Flat fallback normal if normals buffer is missing
      let fnx = 0, fny = 0, fnz = 1;
      if (!hasNorms) {
        const ax = p1[0] - p0[0], ay = p1[1] - p0[1], az = p1[2] - p0[2];
        const bx = p2[0] - p0[0], by = p2[1] - p0[1], bz = p2[2] - p0[2];
        const cx = ay * bz - az * by;
        const cy = az * bx - ax * bz;
        const cz = ax * by - ay * bx;
        const cl = Math.hypot(cx, cy, cz) || 1;
        fnx = cx / cl; fny = cy / cl; fnz = cz / cl;
      }

      const pts = [p0, p1, p2];
      const vIdx = [i0, i1, i2];
      for (let k = 0; k < 3; k++) {
        const [px, py, pz] = pts[k];
        trackBbox(px, py, pz);
        let nx = fnx, ny = fny, nz = fnz;
        if (hasNorms) {
          const vi = vIdx[k];
          const mn = mapPt(norm[vi], norm[vi + 1], norm[vi + 2]);
          nx = mn[0]; ny = mn[1]; nz = mn[2];
        }
        const o = (t * 3 + k) * 9;
        triData[o] = px; triData[o + 1] = py; triData[o + 2] = pz;
        triData[o + 3] = nx; triData[o + 4] = ny; triData[o + 5] = nz;
        triData[o + 6] = fr; triData[o + 7] = fg; triData[o + 8] = fb;
      }
    }
  } else if (cadMesh.pos_f32_b64) {
    // Non-indexed fallback: pos_f32_b64, norm_f32_b64
    const pos = decodeFloat32LE(cadMesh.pos_f32_b64);
    const norm = cadMesh.norm_f32_b64 ? decodeFloat32LE(cadMesh.norm_f32_b64) : new Float32Array(0);
    const vCount = Math.floor(pos.length / 9) * 3;
    triVertexCount = vCount;
    triData = new Float32Array(vCount * 9);
    const hasNorms = norm.length >= vCount * 3;
    for (let v = 0; v < vCount; v++) {
      const pOff = v * 3;
      const [px, py, pz] = mapPt(pos[pOff], pos[pOff + 1], pos[pOff + 2]);
      trackBbox(px, py, pz);
      const [nx, ny, nz] = hasNorms ? mapPt(norm[pOff], norm[pOff + 1], norm[pOff + 2]) : [0, 0, 1];
      const o = v * 9;
      triData[o] = px; triData[o + 1] = py; triData[o + 2] = pz;
      triData[o + 3] = nx; triData[o + 4] = ny; triData[o + 5] = nz;
      triData[o + 6] = fr; triData[o + 7] = fg; triData[o + 8] = fb;
    }
  }

  let edgeData = new Float32Array(0);
  let edgeVertexCount = 0;
  if (cadMesh.edges_f32_b64) {
    const edges = decodeFloat32LE(cadMesh.edges_f32_b64);
    edgeVertexCount = Math.floor(edges.length / 6) * 2;
    edgeData = new Float32Array(edgeVertexCount * 6);
    for (let v = 0; v < edgeVertexCount; v++) {
      const eOff = v * 3;
      const [px, py, pz] = mapPt(edges[eOff], edges[eOff + 1], edges[eOff + 2]);
      const o = v * 6;
      edgeData[o] = px; edgeData[o + 1] = py; edgeData[o + 2] = pz;
      edgeData[o + 3] = er; edgeData[o + 4] = eg; edgeData[o + 5] = eb;
    }
  }

  const bbox =
    Number.isFinite(minX)
      ? { min: [minX, minY, minZ], max: [maxX, maxY, maxZ] }
      : cadMesh.bbox_mm && Array.isArray(cadMesh.bbox_mm.min) && Array.isArray(cadMesh.bbox_mm.max)
        ? { min: [...cadMesh.bbox_mm.min], max: [...cadMesh.bbox_mm.max] }
        : { min: [0, 0, 0], max: [0, 0, 0] };

  const dimensions =
    cadMesh.dimensions_mm && typeof cadMesh.dimensions_mm === 'object'
      ? {
          x: Number(cadMesh.dimensions_mm.x) || 0,
          y: Number(cadMesh.dimensions_mm.y) || 0,
          z: Number(cadMesh.dimensions_mm.z) || 0,
        }
      : {
          x: Math.max(0, bbox.max[0] - bbox.min[0]),
          y: Math.max(0, bbox.max[1] - bbox.min[1]),
          z: Math.max(0, bbox.max[2] - bbox.min[2]),
        };

  return {
    triData,
    triVertexCount,
    triangleCount: Math.floor(triVertexCount / 3),
    edgeData,
    edgeVertexCount,
    bbox,
    dimensions,
    frame: cadMesh.frame || 'raw_step',
    coordinateConvention: cadMesh.coordinate_convention || 'raw_step_mm',
  };
}

/**
 * Extract flat triangle positions `[x0,y0,z0, x1,y1,z1, x2,y2,z2, ...]` (`Float32Array`)
 * from an imported STEP `cad_mesh` payload for Rust/WASM 3D exact signed-distance comparison
 * (`clearnc_exact_step_deviation` across Op 1, Op 2, Op 3, Op 4, 5-axis & lathe).
 */
export function extractStepTrianglesFloat32(cadMesh, { axisMap = 'identity' } = {}) {
  if (!cadMesh || typeof cadMesh !== 'object') {
    return new Float32Array(0);
  }
  const mapPt =
    axisMap === 'lathe_z_to_x'
      ? (x, y, z) => [z, x, y]
      : (x, y, z) => [x, y, z];

  if (cadMesh.triangles instanceof Float32Array && cadMesh.triangles.length >= 9) {
    const triCount = Math.floor(cadMesh.triangles.length / 9);
    if (axisMap === 'identity') {
      return cadMesh.triangles.subarray(0, triCount * 9);
    }
    const out = new Float32Array(triCount * 9);
    for (let v = 0; v < triCount * 3; v++) {
      const o = v * 3;
      const [px, py, pz] = mapPt(cadMesh.triangles[o], cadMesh.triangles[o + 1], cadMesh.triangles[o + 2]);
      out[o] = px;
      out[o + 1] = py;
      out[o + 2] = pz;
    }
    return out;
  }

  if (cadMesh.positions_f32_b64 && cadMesh.indices_u32_b64) {
    const pos = decodeFloat32LE(cadMesh.positions_f32_b64);
    const idx = decodeUint32LE(cadMesh.indices_u32_b64);
    const triCount = Math.floor(idx.length / 3);
    const out = new Float32Array(triCount * 9);
    let w = 0;
    for (let t = 0; t < triCount; t++) {
      const i0 = idx[t * 3] * 3;
      const i1 = idx[t * 3 + 1] * 3;
      const i2 = idx[t * 3 + 2] * 3;
      if (i0 + 2 >= pos.length || i1 + 2 >= pos.length || i2 + 2 >= pos.length) continue;
      const p0 = mapPt(pos[i0], pos[i0 + 1], pos[i0 + 2]);
      const p1 = mapPt(pos[i1], pos[i1 + 1], pos[i1 + 2]);
      const p2 = mapPt(pos[i2], pos[i2 + 1], pos[i2 + 2]);
      out[w++] = p0[0]; out[w++] = p0[1]; out[w++] = p0[2];
      out[w++] = p1[0]; out[w++] = p1[1]; out[w++] = p1[2];
      out[w++] = p2[0]; out[w++] = p2[1]; out[w++] = p2[2];
    }
    return w === out.length ? out : out.subarray(0, w);
  }

  if (cadMesh.pos_f32_b64) {
    const pos = decodeFloat32LE(cadMesh.pos_f32_b64);
    const triCount = Math.floor(pos.length / 9);
    const out = new Float32Array(triCount * 9);
    for (let v = 0; v < triCount * 3; v++) {
      const o = v * 3;
      const [px, py, pz] = mapPt(pos[o], pos[o + 1], pos[o + 2]);
      out[o] = px;
      out[o + 1] = py;
      out[o + 2] = pz;
    }
    return out;
  }

  return new Float32Array(0);
}

/**
 * Parse 3D STEP signed-distance deviation summary from an evaluated `ExactFrameBinary`
 * returned by `computeExactStepDeviation`. Supports both top-level feature JSON stats
 * (`{ max_gouge_mm, max_excess_mm, mean_abs_mm, within_tol_pct }`) and nested
 * `{ step_deviation: { ... } }` envelopes.
 */
export function parseExactStepDeviationSummary(
  parsedFrame,
  { toleranceMm = 0.15, setupIdx = 0, flavor = 'mill_3axis' } = {}
) {
  if (!parsedFrame || typeof parsedFrame !== 'object') return null;
  const hasFlag = Boolean((parsedFrame.flags >>> 0) & 4);
  const feat = parsedFrame.features && typeof parsedFrame.features === 'object' ? parsedFrame.features : null;
  const raw =
    (feat?.step_deviation && typeof feat.step_deviation === 'object' ? feat.step_deviation : null) ||
    (feat?.deviation && typeof feat.deviation === 'object' ? feat.deviation : null) ||
    (feat &&
    (feat.within_tol_pct != null ||
      feat.max_gouge_mm != null ||
      feat.max_excess_mm != null ||
      feat.mean_abs_mm != null)
      ? feat
      : null);

  if (!hasFlag && !raw) return null;

  const withinTolPct = Math.max(
    0,
    Math.min(100, Number(raw?.within_tol_pct ?? raw?.match_pct ?? (hasFlag ? 100 : 0)) || 0)
  );
  const maxGougeMm = Math.max(0, Number(raw?.max_gouge_mm ?? raw?.max_overcut_mm ?? 0) || 0);
  const maxExcessMm = Math.max(0, Number(raw?.max_excess_mm ?? raw?.max_uncut_mm ?? 0) || 0);
  const meanAbsMm = Math.max(0, Number(raw?.mean_abs_mm ?? 0) || 0);
  const tolMm = Math.max(0.001, Number(raw?.tol_mm ?? raw?.tolerance_mm ?? toleranceMm) || 0.15);

  const remPct = Math.max(0, 100 - withinTolPct);
  let overcutPct = Number(raw?.gouge_pct ?? raw?.overcut_pct);
  let uncutPct = Number(raw?.excess_pct ?? raw?.uncut_pct);
  if (!Number.isFinite(overcutPct) || !Number.isFinite(uncutPct)) {
    const gWeight = maxGougeMm > tolMm ? maxGougeMm : 0;
    const eWeight = maxExcessMm > tolMm ? maxExcessMm : 0;
    const tot = gWeight + eWeight;
    if (tot > 1e-9 && remPct > 0) {
      overcutPct = (remPct * gWeight) / tot;
      uncutPct = (remPct * eWeight) / tot;
    } else if (maxGougeMm > tolMm && remPct > 0) {
      overcutPct = remPct;
      uncutPct = 0;
    } else {
      overcutPct = 0;
      uncutPct = remPct;
    }
  }

  const findings = [];
  if (maxGougeMm > tolMm) {
    findings.push(`Max 3D gouge: ${maxGougeMm.toFixed(3)} mm (exceeds ±${tolMm.toFixed(2)} mm tolerance)`);
  }
  if (maxExcessMm > tolMm) {
    findings.push(`Max uncut excess stock: ${maxExcessMm.toFixed(3)} mm`);
  }
  if (findings.length === 0) {
    findings.push(`All evaluated 3D surfaces within ±${tolMm.toFixed(2)} mm (mean |dev| ${meanAbsMm.toFixed(3)} mm)`);
  }

  return {
    available: true,
    is3DExact: true,
    setupIdx,
    flavor,
    toleranceMm: tolMm,
    withinTolPct,
    matchPct: withinTolPct,
    maxGougeMm,
    maxExcessMm,
    meanAbsMm,
    maxOvercutMm: maxGougeMm,
    maxUncutMm: maxExcessMm,
    overcutPct: Math.max(0, Math.min(100, overcutPct || 0)),
    uncutPct: Math.max(0, Math.min(100, uncutPct || 0)),
    op2UnreachablePct: 0,
    matchedAreaMm2: 0,
    uncutAreaMm2: 0,
    overcutAreaMm2: 0,
    op2AreaMm2: 0,
    reachableAreaMm2: 0,
    worstOvercutPos: null,
    worstUncutPos: null,
    findings,
    latheDiff: null,
    millCellStatus: null,
    heatmapTriData: parsedFrame.triData || new Float32Array(0),
    heatmapTriVertexCount: (parsedFrame.triCount || 0) * 3,
    heatmapEdgeData: parsedFrame.edgeData || new Float32Array(0),
    heatmapEdgeVertexCount: (parsedFrame.edgeCount || 0) * 2,
  };
}

function decodeInt16HeightGrid(b64, scale, fallbackArr) {
  if (b64 && typeof b64 === 'string') {
    const bytes = decodeBase64ToBytes(b64);
    const count = bytes.byteLength >> 1;
    const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
    const out = new Float32Array(count);
    const s = scale || 0.01;
    for (let i = 0; i < count; i++) out[i] = view.getInt16(i * 2, true) * s;
    return out;
  }
  if (fallbackArr && fallbackArr.length) return Float32Array.from(fallbackArr);
  return null;
}

const MAT3_IDENTITY = [
  [1, 0, 0],
  [0, 1, 0],
  [0, 0, 1],
];

function mat3Mul(a, b) {
  const out = [
    [0, 0, 0],
    [0, 0, 0],
    [0, 0, 0],
  ];
  for (let i = 0; i < 3; i++) {
    for (let j = 0; j < 3; j++) {
      out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
    }
  }
  return out;
}

function mat3Transpose(m) {
  return [
    [m[0][0], m[1][0], m[2][0]],
    [m[0][1], m[1][1], m[2][1]],
    [m[0][2], m[1][2], m[2][2]],
  ];
}

function flipRotationMatrix(rawFlip) {
  switch (String(rawFlip || '').trim().toLowerCase()) {
    case 'flip_front_to_back':
      return [[1, 0, 0], [0, -1, 0], [0, 0, -1]];
    case 'flip_left_to_right':
      return [[-1, 0, 0], [0, 1, 0], [0, 0, -1]];
    case 'stand_right_up':
      return [[0, 0, 1], [0, 1, 0], [-1, 0, 0]];
    case 'stand_left_up':
      return [[0, 0, -1], [0, 1, 0], [1, 0, 0]];
    case 'stand_front_up':
      return [[1, 0, 0], [0, 0, -1], [0, 1, 0]];
    case 'stand_back_up':
      return [[1, 0, 0], [0, 0, 1], [0, -1, 0]];
    case 'turn_90_cw':
      return [[0, -1, 0], [1, 0, 0], [0, 0, 1]];
    case 'turn_90_ccw':
      return [[0, 1, 0], [-1, 0, 0], [0, 0, 1]];
    case 'turn_180':
      return [[-1, 0, 0], [0, -1, 0], [0, 0, 1]];
    default:
      return MAT3_IDENTITY;
  }
}

function defaultRotationForAxis(rawAxis) {
  switch (String(rawAxis || '+Z').trim().toUpperCase()) {
    case '-Z':
      return flipRotationMatrix('flip_front_to_back');
    case '+X':
      return flipRotationMatrix('stand_right_up');
    case '-X':
      return flipRotationMatrix('stand_left_up');
    case '-Y':
      return flipRotationMatrix('stand_front_up');
    case '+Y':
      return flipRotationMatrix('stand_back_up');
    case '+Z':
    default:
      return MAT3_IDENTITY;
  }
}

function rotateBoxExtents(R, minPt, maxPt) {
  const mn = [Infinity, Infinity, Infinity];
  const mx = [-Infinity, -Infinity, -Infinity];
  for (let ix = 0; ix < 2; ix++) {
    const x = ix === 0 ? minPt[0] : maxPt[0];
    for (let iy = 0; iy < 2; iy++) {
      const y = iy === 0 ? minPt[1] : maxPt[1];
      for (let iz = 0; iz < 2; iz++) {
        const z = iz === 0 ? minPt[2] : maxPt[2];
        const rx = R[0][0] * x + R[0][1] * y + R[0][2] * z;
        const ry = R[1][0] * x + R[1][1] * y + R[1][2] * z;
        const rz = R[2][0] * x + R[2][1] * y + R[2][2] * z;
        if (rx < mn[0]) mn[0] = rx;
        if (rx > mx[0]) mx[0] = rx;
        if (ry < mn[1]) mn[1] = ry;
        if (ry > mx[1]) mx[1] = ry;
        if (rz < mn[2]) mn[2] = rz;
        if (rz > mx[2]) mx[2] = rz;
      }
    }
  }
  return { min: mn, max: mx };
}

/**
 * Resolve per-setup `setup-local -> Op 1` 3x3 rotation matrices matching
 * `clearnc::motion::resolve_setup_orientations`.
 */
function resolveSetupRotationMatrices(simulation) {
  const setups = simulation?.setups;
  if (!Array.isArray(setups) || setups.length === 0) return [];
  const rotByIndex = new Map();
  const rot0 = defaultRotationForAxis(setups[0]?.orientation || '+Z');
  rotByIndex.set(setups[0]?.setup_index ?? 1, rot0);
  const out = [rot0];
  for (let i = 1; i < setups.length; i++) {
    const su = setups[i];
    const flip = su?.mill?.flip;
    let r;
    if (flip && String(flip).trim().toLowerCase() !== 'none') {
      const baseIdx = su.mill.from_setup ?? 1;
      const baseRot = rotByIndex.get(baseIdx) || rot0;
      r = mat3Mul(baseRot, flipRotationMatrix(flip));
    } else {
      r = defaultRotationForAxis(su?.orientation || '+Z');
    }
    rotByIndex.set(su?.setup_index ?? (i + 1), r);
    out.push(r);
  }
  return out;
}

/**
 * Transform an Op 1 datum-aligned Target STEP `cad_mesh` into `setupIdx`'s local
 * workpiece coordinate frame using ClearNC's multi-setup flip / orientation chain
 * and stock bounding boxes. Preserves triangle winding (proper rotation, det(R) = +1).
 */
export function transformCadMeshForSetup(cadMesh, simulation, setupIdx = 0) {
  if (!cadMesh || !simulation || !Array.isArray(simulation.setups)) return cadMesh;
  if (setupIdx <= 0 || setupIdx >= simulation.setups.length) return cadMesh;
  if (simulation.flavor !== 'mill_3axis') return cadMesh;
  if (cadMesh.frame && cadMesh.frame !== 'op1_datum') return cadMesh;

  const s0 = simulation.setups[0];
  const sK = simulation.setups[setupIdx];
  if (!s0?.mill?.stock_min || !s0?.mill?.stock_max || !sK?.mill?.stock_min || !sK?.mill?.stock_max) {
    return cadMesh;
  }

  const rots = resolveSetupRotationMatrices(simulation);
  const rot0 = rots[0];
  const rotK = rots[setupIdx] || rot0;

  // R maps Op 1 coordinates -> Setup k local coordinates
  const R = mat3Mul(mat3Transpose(rotK), rot0);

  const s0R = rotateBoxExtents(R, s0.mill.stock_min, s0.mill.stock_max);
  const sKMin = sK.mill.stock_min;
  const sKMax = sK.mill.stock_max;

  const partBbox =
    cadMesh.bbox_mm && Array.isArray(cadMesh.bbox_mm.min) && Array.isArray(cadMesh.bbox_mm.max)
      ? cadMesh.bbox_mm
      : null;
  const pR = partBbox ? rotateBoxExtents(R, partBbox.min, partBbox.max) : null;

  const dx = 0.5 * (sKMin[0] + sKMax[0]) - 0.5 * (s0R.min[0] + s0R.max[0]);
  const dy = 0.5 * (sKMin[1] + sKMax[1]) - 0.5 * (s0R.min[1] + s0R.max[1]);
  let dz = sKMax[2] - s0R.max[2];
  if (pR && pR.min[2] + dz < sKMin[2] - 1e-4) {
    dz = sKMin[2] - pR.min[2];
  }

  const transformVec3Buffer = (b64, applyTranslate) => {
    const src = decodeFloat32LE(b64);
    const dst = new Float32Array(src.length);
    const tx = applyTranslate ? dx : 0;
    const ty = applyTranslate ? dy : 0;
    const tz = applyTranslate ? dz : 0;
    let mnX = Infinity, mnY = Infinity, mnZ = Infinity;
    let mxX = -Infinity, mxY = -Infinity, mxZ = -Infinity;
    for (let i = 0; i + 2 < src.length; i += 3) {
      const x = src[i], y = src[i + 1], z = src[i + 2];
      const ox = R[0][0] * x + R[0][1] * y + R[0][2] * z + tx;
      const oy = R[1][0] * x + R[1][1] * y + R[1][2] * z + ty;
      const oz = R[2][0] * x + R[2][1] * y + R[2][2] * z + tz;
      dst[i] = ox;
      dst[i + 1] = oy;
      dst[i + 2] = oz;
      if (ox < mnX) mnX = ox;
      if (ox > mxX) mxX = ox;
      if (oy < mnY) mnY = oy;
      if (oy > mxY) mxY = oy;
      if (oz < mnZ) mnZ = oz;
      if (oz > mxZ) mxZ = oz;
    }
    return {
      b64: encodeFloat32LEBase64(dst),
      bbox: Number.isFinite(mnX) ? { min: [mnX, mnY, mnZ], max: [mxX, mxY, mxZ] } : null,
    };
  };

  const out = { ...cadMesh, frame: 'setup_datum', setup_idx: setupIdx };
  let newBbox = null;
  if (cadMesh.positions_f32_b64) {
    const tPos = transformVec3Buffer(cadMesh.positions_f32_b64, true);
    out.positions_f32_b64 = tPos.b64;
    newBbox = tPos.bbox;
  }
  if (cadMesh.pos_f32_b64) {
    const tPos = transformVec3Buffer(cadMesh.pos_f32_b64, true);
    out.pos_f32_b64 = tPos.b64;
    if (!newBbox) newBbox = tPos.bbox;
  }
  if (cadMesh.normals_f32_b64) {
    out.normals_f32_b64 = transformVec3Buffer(cadMesh.normals_f32_b64, false).b64;
  }
  if (cadMesh.norm_f32_b64) {
    out.norm_f32_b64 = transformVec3Buffer(cadMesh.norm_f32_b64, false).b64;
  }
  if (cadMesh.edges_f32_b64) {
    out.edges_f32_b64 = transformVec3Buffer(cadMesh.edges_f32_b64, true).b64;
  }
  if (newBbox) {
    out.bbox_mm = newBbox;
    out.dimensions_mm = {
      x: Math.max(0, newBbox.max[0] - newBbox.min[0]),
      y: Math.max(0, newBbox.max[1] - newBbox.min[1]),
      z: Math.max(0, newBbox.max[2] - newBbox.min[2]),
    };
  }
  return out;
}

/**
 * Compare a Target STEP `cad_mesh` against ClearNC's compiled simulation
 * (3-Axis Milling height grid across Op 1..N or CNC Lathe revolved OD/ID profile).
 *
 * Returns area-weighted Match %, Overcut %, Uncut Stock %, underside/other-op %,
 * maximum overcut & uncut distances in mm, human-readable location findings, and
 * a pre-colored WebGL1 deviation heatmap mesh.
 */
export function computeStepDeviationAnalysis(
  cadMesh,
  simulation,
  { toleranceMm = 0.15, setupIdx = 0 } = {}
) {
  const empty = {
    available: false,
    reason: 'No STEP mesh or simulation available',
    flavor: simulation?.flavor || 'mill_3axis',
    setupIdx,
    toleranceMm,
    matchPct: 0,
    overcutPct: 0,
    uncutPct: 0,
    op2UnreachablePct: 0,
    matchedAreaMm2: 0,
    uncutAreaMm2: 0,
    overcutAreaMm2: 0,
    op2AreaMm2: 0,
    reachableAreaMm2: 0,
    maxOvercutMm: 0,
    maxUncutMm: 0,
    worstOvercutPos: null,
    worstUncutPos: null,
    findings: [],
    latheDiff: null,
    millCellStatus: null,
    heatmapTriData: new Float32Array(0),
    heatmapTriVertexCount: 0,
    heatmapEdgeData: new Float32Array(0),
    heatmapEdgeVertexCount: 0,
  };

  if (!cadMesh || !simulation || !Array.isArray(simulation.setups)) return empty;
  if (setupIdx < 0 || setupIdx >= simulation.setups.length) {
    return { ...empty, reason: `Setup ${setupIdx + 1} is not available in simulation` };
  }
  const setup = simulation.setups[setupIdx];
  if (!setup) return empty;
  if (simulation.flavor === 'lathe' && setupIdx !== 0) {
    return { ...empty, reason: 'Lathe 2.5D STEP deviation comparison is aligned to Op 1 datum' };
  }

  // Automatically orient Op 1 datum meshes into Setup 2..N local coordinates when needed
  const activeMesh =
    setupIdx > 0 && simulation.flavor === 'mill_3axis' && cadMesh.frame === 'op1_datum'
      ? transformCadMeshForSetup(cadMesh, simulation, setupIdx)
      : cadMesh;
  cadMesh = activeMesh;

  const isLathe = simulation.flavor === 'lathe' && Boolean(setup.lathe);
  const isMill = simulation.flavor === 'mill_3axis' && Boolean(setup.mill);
  if (!isLathe && !isMill) {
    return { ...empty, reason: 'STEP comparison currently supports 3-axis milling and CNC lathe Op 1' };
  }

  // Decode raw STEP vertices & normals in Op 1 datum coordinates (BEFORE any viewer axis swap)
  let pos = null;
  let norm = null;
  let idx = null;
  let triCount = 0;

  if (cadMesh.positions_f32_b64 && cadMesh.indices_u32_b64) {
    pos = decodeFloat32LE(cadMesh.positions_f32_b64);
    norm = cadMesh.normals_f32_b64 ? decodeFloat32LE(cadMesh.normals_f32_b64) : new Float32Array(0);
    idx = decodeUint32LE(cadMesh.indices_u32_b64);
    triCount = Math.floor(idx.length / 3);
  } else if (cadMesh.pos_f32_b64) {
    pos = decodeFloat32LE(cadMesh.pos_f32_b64);
    norm = cadMesh.norm_f32_b64 ? decodeFloat32LE(cadMesh.norm_f32_b64) : new Float32Array(0);
    triCount = Math.floor(pos.length / 9);
  }
  if (!pos || triCount === 0) return empty;

  const hasNorms = norm && norm.length >= pos.length && norm.length > 0;
  const useLatheAxisMap = isLathe && cadMesh.coordinate_convention === 'lathe_op1_spindle_z';
  const mapView = useLatheAxisMap ? (x, y, z) => [z, x, y] : (x, y, z) => [x, y, z];

  // Prepare evaluator closure + direct-on-solid target rasterizer per flavor
  let evalTriangle;
  let rasterizeRawTri = () => {};
  let finalizeDirectDiff = () => ({ latheDiff: null, millCellStatus: null, pinOverrideUncut: null, pinOverrideOvercut: null });
  let effectiveTol = Number(toleranceMm) || 0.15;

  const hasLaterSetups = setupIdx < simulation.setups.length - 1;
  let useVolumetric3D = false;

  if (isLathe) {
    const L = setup.lathe;
    const zBins = L.z_bins || [];
    const odR = L.final_od_r || [];
    const idR = L.final_id_r || [];
    const nBins = Math.min(zBins.length, odR.length);
    if (nBins < 2) return empty;

    const z0 = zBins[0];
    const dz = zBins[1] - zBins[0];
    const binSize = Math.abs(dz) || L.bin_size_mm || 0.25;
    effectiveTol = Math.max(effectiveTol, Math.round(binSize * 0.9 * 100) / 100);
    const zMinPart = cadMesh.bbox_mm?.min?.[2] ?? -Infinity;
    const zMaxPart = cadMesh.bbox_mm?.max?.[2] ?? Infinity;

    const targetOd = new Float32Array(nBins).fill(-1);
    const targetId = new Float32Array(nBins).fill(-1);

    rasterizeRawTri = (x0, y0, tz0, x1, y1, tz1, x2, y2, tz2, fnx, fny) => {
      const cx = (x0 + x1 + x2) / 3;
      const cy = (y0 + y1 + y2) / 3;
      const cr = Math.hypot(cx, cy);
      if (cr < 1e-4) return;
      const nr = (fnx * cx + fny * cy) / cr;
      if (nr <= 0.25 && nr >= -0.25) return;

      const tZMin = Math.min(tz0, tz1, tz2);
      const tZMax = Math.max(tz0, tz1, tz2);
      if (tZMax - tZMin < 1e-4) return;

      const r0 = Math.hypot(x0, y0);
      const r1 = Math.hypot(x1, y1);
      const r2 = Math.hypot(x2, y2);

      const ka = Math.floor((tZMin - z0) / dz);
      const kb = Math.ceil((tZMax - z0) / dz);
      const kLo = Math.max(0, Math.min(nBins - 1, Math.min(ka, kb)));
      const kHi = Math.max(0, Math.min(nBins - 1, Math.max(ka, kb)));
      const isOd = nr > 0.25;

      for (let k = kLo; k <= kHi; k++) {
        const z = zBins[k];
        if (z < tZMin - 1e-5 || z > tZMax + 1e-5) continue;
        let rSum = 0;
        let rCnt = 0;
        // Slice triangle edges with plane Z = z for exact analytical cone/cylinder radius
        if ((tz0 <= z && tz1 >= z) || (tz1 <= z && tz0 >= z)) {
          const d = tz1 - tz0;
          rSum += Math.abs(d) > 1e-6 ? r0 + ((z - tz0) / d) * (r1 - r0) : (r0 + r1) * 0.5;
          rCnt++;
        }
        if ((tz1 <= z && tz2 >= z) || (tz2 <= z && tz1 >= z)) {
          const d = tz2 - tz1;
          rSum += Math.abs(d) > 1e-6 ? r1 + ((z - tz1) / d) * (r2 - r1) : (r1 + r2) * 0.5;
          rCnt++;
        }
        if ((tz2 <= z && tz0 >= z) || (tz0 <= z && tz2 >= z)) {
          const d = tz0 - tz2;
          rSum += Math.abs(d) > 1e-6 ? r2 + ((z - tz2) / d) * (r0 - r2) : (r2 + r0) * 0.5;
          rCnt++;
        }
        if (rCnt === 0) continue;
        const rVal = rSum / rCnt;
        if (isOd) {
          if (targetOd[k] < 0 || rVal > targetOd[k]) targetOd[k] = rVal;
        } else {
          if (targetId[k] < 0 || rVal > targetId[k]) targetId[k] = rVal;
        }
      }
    };

    finalizeDirectDiff = () => {
      const odStatus = new Uint8Array(nBins);
      const idStatus = new Uint8Array(nBins);
      const rawTargetOd = targetOd.slice();
      const rawTargetId = targetId.slice();
      let pinUncutMag = 0;
      let pinUncutPos = null;
      let pinOverMag = 0;
      let pinOverPos = null;

      for (let k = 0; k < nBins; k++) {
        const z = zBins[k];
        const ro = odR[k] ?? 0;
        const ri = idR[k] ?? 0;
        const isSolidBin = ro - ri > 0.04;

        // Ignore chuck-side bar stub behind the Op 1 part back face
        if (z < zMinPart + effectiveTol * 0.5) continue;

        // Un-faced front stock protruding past Z_max of target STEP
        if (z > zMaxPart + effectiveTol && isSolidBin) {
          odStatus[k] = 1;
          targetOd[k] = ri;
          const mag = z - zMaxPart;
          if (mag > pinUncutMag) {
            pinUncutMag = mag;
            pinUncutPos = [z, 0, (ro + ri) * 0.5];
          }
          continue;
        }

        // OD comparison with 1-bin axial neighborhood tolerance to avoid false stripes on sharp shoulders
        if (rawTargetOd[k] >= 0 && isSolidBin) {
          let bestDelta = Infinity;
          let bestTarget = rawTargetOd[k];
          for (let dk = -1; dk <= 1; dk++) {
            const nk = k + dk;
            if (nk < 0 || nk >= nBins || rawTargetOd[nk] < 0) continue;
            const d = ro - rawTargetOd[nk];
            if (Math.abs(d) < Math.abs(bestDelta)) {
              bestDelta = d;
              bestTarget = rawTargetOd[nk];
            }
          }
          if (bestDelta > effectiveTol) {
            odStatus[k] = 1;
            if (bestDelta > pinUncutMag) {
              pinUncutMag = bestDelta;
              // Place pin dead-center on the front vertical cutaway wedge (y=0, z=+rMid)
              pinUncutPos = [z, 0, (ro + bestTarget) * 0.5];
            }
          } else if (bestDelta < -effectiveTol) {
            odStatus[k] = 2;
            if (-bestDelta > pinOverMag) {
              pinOverMag = -bestDelta;
              pinOverPos = [z, 0, ro];
            }
          }
        }

        // ID bore comparison with 1-bin axial neighborhood tolerance
        if (rawTargetId[k] > 0.05 && isSolidBin) {
          let bestDelta = Infinity;
          let bestTarget = rawTargetId[k];
          for (let dk = -1; dk <= 1; dk++) {
            const nk = k + dk;
            if (nk < 0 || nk >= nBins || rawTargetId[nk] <= 0.05) continue;
            const d = rawTargetId[nk] - ri;
            if (Math.abs(d) < Math.abs(bestDelta)) {
              bestDelta = d;
              bestTarget = rawTargetId[nk];
            }
          }
          if (bestDelta > effectiveTol) {
            idStatus[k] = 1;
            if (bestDelta > pinUncutMag) {
              pinUncutMag = bestDelta;
              pinUncutPos = [z, 0, (ri + bestTarget) * 0.5];
            }
          } else if (bestDelta < -effectiveTol) {
            idStatus[k] = 2;
            if (-bestDelta > pinOverMag) {
              pinOverMag = -bestDelta;
              pinOverPos = [z, 0, ri];
            }
          }
        }
      }

      return {
        latheDiff: {
          targetOd,
          targetId,
          odStatus,
          idStatus,
          toleranceMm: effectiveTol,
          zMinPart,
          zMaxPart,
        },
        millCellStatus: null,
        pinOverrideUncut: pinUncutPos,
        pinOverrideOvercut: pinOverPos,
      };
    };

    const binIdxForZ = (z) => {
      const k = Math.round((z - z0) / dz);
      return Math.max(0, Math.min(nBins - 1, k));
    };
    const isSolidAt = (r, k) => {
      const ro = odR[k] ?? 0;
      const ri = idR[k] ?? 0;
      return ro > 1e-4 && r <= ro + effectiveTol && r >= ri - effectiveTol;
    };

    evalTriangle = (cx, cy, cz, nx, ny, nz, avgR) => {
      const r = avgR;
      const nr = Math.hypot(cx, cy) > 1e-4 ? (nx * cx + ny * cy) / Math.hypot(cx, cy) : 0;
      const k0 = binIdxForZ(cz);

      // 1. External OD cylinder / taper / chamfer
      if (nr > 0.25) {
        let bestDelta = Infinity;
        for (let dk = -1; dk <= 1; dk++) {
          const k = Math.max(0, Math.min(nBins - 1, k0 + dk));
          const d = (odR[k] ?? 0) - r;
          if (Math.abs(d) < Math.abs(bestDelta)) bestDelta = d;
        }
        if (bestDelta < -effectiveTol) return { status: 'overcut', delta: bestDelta, zone: `OD near Z=${cz.toFixed(1)}mm` };
        if (bestDelta > effectiveTol) return { status: 'uncut', delta: bestDelta, zone: `OD near Z=${cz.toFixed(1)}mm` };
        return { status: 'match', delta: bestDelta, zone: 'OD' };
      }

      // 2. Internal ID bore / counterbore
      if (nr < -0.25) {
        let bestDelta = Infinity;
        for (let dk = -1; dk <= 1; dk++) {
          const k = Math.max(0, Math.min(nBins - 1, k0 + dk));
          const rm = idR[k] ?? 0;
          const d = rm <= 1e-4 ? r : r - rm;
          if (Math.abs(d) < Math.abs(bestDelta)) bestDelta = d;
        }
        if (bestDelta < -effectiveTol) return { status: 'overcut', delta: bestDelta, zone: `ID bore near Z=${cz.toFixed(1)}mm` };
        if (bestDelta > effectiveTol) return { status: 'uncut', delta: bestDelta, zone: `ID bore near Z=${cz.toFixed(1)}mm` };
        return { status: 'match', delta: bestDelta, zone: 'ID bore' };
      }

      // 3. Planar radial face / shoulder (front +Z or back/shoulder -Z)
      const stepBins = Math.max(1, Math.ceil((effectiveTol * 1.5) / binSize));
      const dirSign = dz > 0 ? 1 : -1; // index step along +Z
      if (nz > 0.5) {
        // +Z facing shoulder or front face: should have material behind (Z - eps) and air in front (Z + eps)
        const kBehind = Math.max(0, Math.min(nBins - 1, k0 - stepBins * dirSign));
        const kFront = Math.max(0, Math.min(nBins - 1, k0 + stepBins * dirSign));
        const solidBehind = isSolidAt(r, kBehind);
        const solidFront = isSolidAt(r, kFront);
        if (solidBehind && !solidFront) return { status: 'match', delta: 0, zone: 'Front/shoulder face' };
        if (!solidBehind) return { status: 'overcut', delta: -binSize * 2, zone: `Face at Z=${cz.toFixed(1)}mm` };
        return { status: 'uncut', delta: binSize * 2, zone: `Face at Z=${cz.toFixed(1)}mm` };
      }

      // -Z facing shoulder or back parting face
      const isBackFace = Math.abs(cz - zMinPart) <= effectiveTol * 3;
      const kFront = Math.max(0, Math.min(nBins - 1, k0 + stepBins * dirSign));
      const kBehind = Math.max(0, Math.min(nBins - 1, k0 - stepBins * dirSign));
      const solidFront = isSolidAt(r, kFront);
      const solidBehind = isSolidAt(r, kBehind);
      if (solidFront && !solidBehind) return { status: 'match', delta: 0, zone: 'Back/groove wall' };
      if (isBackFace && solidFront && solidBehind) {
        // Rear face still attached to chuck bar stub (not parted off / Op 2)
        return { status: 'op2', delta: 0, zone: 'Chuck-side back face' };
      }
      if (!solidFront) return { status: 'overcut', delta: -binSize * 2, zone: `Wall at Z=${cz.toFixed(1)}mm` };
      return { status: 'uncut', delta: binSize * 2, zone: `Wall at Z=${cz.toFixed(1)}mm` };
    };
  } else {
    const M = setup.mill;
    const vm = M.volumetric_mesh;
    const hasVolMesh = Boolean(
      vm?.final_mesh?.pos_f32_b64 &&
      vm?.final_mesh?.norm_f32_b64 &&
      (vm.final_mesh.tri_count > 0 || vm.final_mesh.pos_f32_b64.length > 0) &&
      M.stock_min &&
      M.stock_max
    );
    const jawTopZ = Number.isFinite(M.jaw_top_z_mm) ? Number(M.jaw_top_z_mm) : -Infinity;

    if (hasVolMesh) {
      // Multi-axis 3D volumetric comparison against ClearNC's cumulative 3D voxel solid
      // (`volumetric_mesh.final_mesh`) using a spatial hash + exact +Z ray point-in-solid parity.
      useVolumetric3D = true;
      const vpos = decodeFloat32LE(vm.final_mesh.pos_f32_b64);
      const vnorm = decodeFloat32LE(vm.final_mesh.norm_f32_b64);
      const vTris = Math.floor(vpos.length / 9);
      const [sxMin, syMin, szMin] = M.stock_min;
      const [sxMax, syMax, szMax] = M.stock_max;
      const voxelSize = Math.max(
        (sxMax - sxMin) / (vm.nx || 96),
        (syMax - syMin) / (vm.ny || 96),
        (szMax - szMin) / (vm.nz || 96)
      );
      effectiveTol = Math.max(effectiveTol, Math.round(voxelSize * 1.15 * 100) / 100);

      const cell = Math.max(6.0, voxelSize * 5.0);
      const invCell = 1 / cell;
      const grid = new Map();
      const hGrid = new Map();
      for (let t = 0; t < vTris; t++) {
        const o = t * 9;
        const x0 = Math.min(vpos[o], vpos[o + 3], vpos[o + 6]);
        const x1 = Math.max(vpos[o], vpos[o + 3], vpos[o + 6]);
        const y0 = Math.min(vpos[o + 1], vpos[o + 4], vpos[o + 7]);
        const y1 = Math.max(vpos[o + 1], vpos[o + 4], vpos[o + 7]);
        const z0 = Math.min(vpos[o + 2], vpos[o + 5], vpos[o + 8]);
        const z1 = Math.max(vpos[o + 2], vpos[o + 5], vpos[o + 8]);
        const ix0 = Math.floor(x0 * invCell);
        const ix1 = Math.floor(x1 * invCell);
        const iy0 = Math.floor(y0 * invCell);
        const iy1 = Math.floor(y1 * invCell);
        const iz0 = Math.floor(z0 * invCell);
        const iz1 = Math.floor(z1 * invCell);
        for (let iz = iz0; iz <= iz1; iz++) {
          for (let iy = iy0; iy <= iy1; iy++) {
            for (let ix = ix0; ix <= ix1; ix++) {
              const k = `${ix},${iy},${iz}`;
              let arr = grid.get(k);
              if (!arr) { arr = []; grid.set(k, arr); }
              arr.push(t);
            }
          }
        }
        if (Math.abs(vnorm[o + 2]) > 0.5) {
          for (let iy = iy0; iy <= iy1; iy++) {
            for (let ix = ix0; ix <= ix1; ix++) {
              const k = `${ix},${iy}`;
              let arr = hGrid.get(k);
              if (!arr) { arr = []; hGrid.set(k, arr); }
              arr.push(t);
            }
          }
        }
      }

      const ptTriDistSq = (px, py, pz, ax, ay, az, bx, by, bz, cx, cy, cz) => {
        const abx = bx - ax, aby = by - ay, abz = bz - az;
        const acx = cx - ax, acy = cy - ay, acz = cz - az;
        const apx = px - ax, apy = py - ay, apz = pz - az;
        const d1 = abx * apx + aby * apy + abz * apz;
        const d2 = acx * apx + acy * apy + acz * apz;
        if (d1 <= 0 && d2 <= 0) return apx * apx + apy * apy + apz * apz;
        const bpx = px - bx, bpy = py - by, bpz = pz - bz;
        const d3 = abx * bpx + aby * bpy + abz * bpz;
        const d4 = acx * bpx + acy * bpy + acz * bpz;
        if (d3 >= 0 && d4 <= d3) return bpx * bpx + bpy * bpy + bpz * bpz;
        const vc = d1 * d4 - d3 * d2;
        if (vc <= 0 && d1 >= 0 && d3 <= 0) {
          const v = d1 / (d1 - d3);
          const dx = apx - v * abx, dy = apy - v * aby, dz = apz - v * abz;
          return dx * dx + dy * dy + dz * dz;
        }
        const cpx = px - cx, cpy = py - cy, cpz = pz - cz;
        const d5 = abx * cpx + aby * cpy + abz * cpz;
        const d6 = acx * cpx + acy * cpy + acz * cpz;
        if (d6 >= 0 && d5 <= d6) return cpx * cpx + cpy * cpy + cpz * cpz;
        const vb = d5 * d2 - d1 * d6;
        if (vb <= 0 && d2 >= 0 && d6 <= 0) {
          const w = d2 / (d2 - d6);
          const dx = apx - w * acx, dy = apy - w * acy, dz = apz - w * acz;
          return dx * dx + dy * dy + dz * dz;
        }
        const va = d3 * d6 - d5 * d4;
        if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
          const w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
          const dx = bpx - w * (cx - bx), dy = bpy - w * (cy - by), dz = bpz - w * (cz - bz);
          return dx * dx + dy * dy + dz * dz;
        }
        const denom = 1 / (va + vb + vc);
        const v = vb * denom, w = vc * denom;
        const dx = apx - abx * v - acx * w;
        const dy = apy - aby * v - acy * w;
        const dz = apz - abz * v - acz * w;
        return dx * dx + dy * dy + dz * dz;
      };

      const rayCrossesHorizTri = (px, py, pz, ax, ay, az, bx, by, bz, cx, cy, cz) => {
        if ((az + bz + cz) / 3 <= pz) return false;
        const jx = px + 1.37e-4;
        const jy = py + 2.19e-4;
        const d1 = (jx - bx) * (ay - by) - (ax - bx) * (jy - by);
        const d2 = (jx - cx) * (by - cy) - (bx - cx) * (jy - cy);
        const d3 = (jx - ax) * (cy - ay) - (cx - ax) * (jy - ay);
        const hasNeg = d1 < 0 || d2 < 0 || d3 < 0;
        const hasPos = d1 > 0 || d2 > 0 || d3 > 0;
        return !(hasNeg && hasPos);
      };

      // Approach axes (unit +Z of each setup transformed into current setupIdx local frame)
      const completedAxes = [];
      const futureAxes = [];
      if (hasLaterSetups) {
        const rots = resolveSetupRotationMatrices(simulation);
        const rotK = rots[setupIdx] || rots[0];
        const rotKT = mat3Transpose(rotK);
        for (let s = 0; s < rots.length; s++) {
          const rs = rots[s];
          const canonZ = [rs[0][2], rs[1][2], rs[2][2]];
          const localAxis = [
            rotKT[0][0] * canonZ[0] + rotKT[0][1] * canonZ[1] + rotKT[0][2] * canonZ[2],
            rotKT[1][0] * canonZ[0] + rotKT[1][1] * canonZ[1] + rotKT[1][2] * canonZ[2],
            rotKT[2][0] * canonZ[0] + rotKT[2][1] * canonZ[1] + rotKT[2][2] * canonZ[2],
          ];
          if (s <= setupIdx) completedAxes.push(localAxis);
          else futureAxes.push(localAxis);
        }
      }

      const seen = new Int32Array(vTris);
      const seen2 = new Int32Array(vTris);
      let stamp = 0;
      let stamp2 = 0;

      evalTriangle = (cx, cy, cz, nx, ny, nz) => {
        const ix = Math.floor(cx * invCell);
        const iy = Math.floor(cy * invCell);
        const iz = Math.floor(cz * invCell);
        let bestD2 = Infinity;
        stamp++;
        for (let rad = 1; rad <= 4; rad++) {
          for (let dz = -rad; dz <= rad; dz++) {
            for (let dy = -rad; dy <= rad; dy++) {
              for (let dx = -rad; dx <= rad; dx++) {
                const arr = grid.get(`${ix + dx},${iy + dy},${iz + dz}`);
                if (!arr) continue;
                for (let k = 0; k < arr.length; k++) {
                  const vt = arr[k];
                  if (seen[vt] === stamp) continue;
                  seen[vt] = stamp;
                  const o = vt * 9;
                  const d2 = ptTriDistSq(
                    cx, cy, cz,
                    vpos[o], vpos[o + 1], vpos[o + 2],
                    vpos[o + 3], vpos[o + 4], vpos[o + 5],
                    vpos[o + 6], vpos[o + 7], vpos[o + 8]
                  );
                  if (d2 < bestD2) bestD2 = d2;
                }
              }
            }
          }
          if (bestD2 <= (rad * cell) * (rad * cell)) break;
        }
        if (!Number.isFinite(bestD2)) {
          for (let vt = 0; vt < vTris; vt++) {
            const o = vt * 9;
            const d2 = ptTriDistSq(
              cx, cy, cz,
              vpos[o], vpos[o + 1], vpos[o + 2],
              vpos[o + 3], vpos[o + 4], vpos[o + 5],
              vpos[o + 6], vpos[o + 7], vpos[o + 8]
            );
            if (d2 < bestD2) bestD2 = d2;
          }
        }
        const dist = Number.isFinite(bestD2) ? Math.sqrt(bestD2) : 0;
        if (dist <= effectiveTol) {
          return { status: 'match', delta: 0, zone: '3D surface' };
        }

        // Exact +Z ray parity on horizontal faces of the closed axis-aligned volumetric solid
        let crossings = 0;
        const hArr = hGrid.get(`${ix},${iy}`);
        if (hArr) {
          stamp2++;
          for (let k = 0; k < hArr.length; k++) {
            const vt = hArr[k];
            if (seen2[vt] === stamp2) continue;
            seen2[vt] = stamp2;
            const o = vt * 9;
            if (rayCrossesHorizTri(
              cx, cy, cz,
              vpos[o], vpos[o + 1], vpos[o + 2],
              vpos[o + 3], vpos[o + 4], vpos[o + 5],
              vpos[o + 6], vpos[o + 7], vpos[o + 8]
            )) {
              crossings++;
            }
          }
        }
        const insideMachined = (crossings & 1) === 1;
        if (!insideMachined) {
          return {
            status: 'overcut',
            delta: -dist,
            zone: `3D surface near (${cx.toFixed(1)}, ${cy.toFixed(1)}, Z=${cz.toFixed(1)})mm`,
          };
        }
        if (hasLaterSetups) {
          if (cz < jawTopZ + effectiveTol) {
            return { status: 'op2', delta: 0, zone: 'Vise jaw / later setup' };
          }
          const facesFuture = futureAxes.some((a) => nx * a[0] + ny * a[1] + nz * a[2] > 0.35);
          const facesCompleted = completedAxes.some((a) => nx * a[0] + ny * a[1] + nz * a[2] > 0.35);
          if (facesFuture || !facesCompleted) {
            return { status: 'op2', delta: 0, zone: 'Pending later setup' };
          }
        }
        return {
          status: 'uncut',
          delta: dist,
          zone: `3D surface near (${cx.toFixed(1)}, ${cy.toFixed(1)}, Z=${cz.toFixed(1)})mm`,
        };
      };
    } else {
    const heights = decodeInt16HeightGrid(M.final_z_b64, M.height_scale || 0.01, M.final_z);
    if (!heights || !M.nx || !M.ny || !M.stock_min || !M.stock_max) return empty;
    const bottomHeights = (M.bottom_z_b64 || M.bottom_z)
      ? decodeInt16HeightGrid(M.bottom_z_b64, M.height_scale || 0.01, M.bottom_z)
      : null;

    const [xMin, yMin, zMin] = M.stock_min;
    const [xMax, yMax] = M.stock_max;
    const nxG = M.nx;
    const nyG = M.ny;
    const dx = (xMax - xMin) / nxG;
    const dy = (yMax - yMin) / nyG;
    const cellSpan = Math.max(dx, dy);
    effectiveTol = Math.max(effectiveTol, Math.round(cellSpan * 0.6 * 100) / 100);
    const partXMin = cadMesh.bbox_mm?.min?.[0] ?? xMin;
    const partYMin = cadMesh.bbox_mm?.min?.[1] ?? yMin;
    const partXMax = cadMesh.bbox_mm?.max?.[0] ?? xMax;
    const partYMax = cadMesh.bbox_mm?.max?.[1] ?? yMax;

    const targetTopZ = new Float32Array(nxG * nyG).fill(-Infinity);

    rasterizeRawTri = (x0, y0, tz0, x1, y1, tz1, x2, y2, tz2, _fnx, _fny, fnz) => {
      if (fnz <= 0.15) return;
      const denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2);
      if (Math.abs(denom) < 1e-10) return;
      const invDenom = 1 / denom;

      const minX = Math.min(x0, x1, x2);
      const maxX = Math.max(x0, x1, x2);
      const minY = Math.min(y0, y1, y2);
      const maxY = Math.max(y0, y1, y2);
      const ixLo = Math.max(0, Math.floor((minX - xMin) / dx));
      const ixHi = Math.min(nxG - 1, Math.floor((maxX - xMin) / dx));
      const iyLo = Math.max(0, Math.floor((minY - yMin) / dy));
      const iyHi = Math.min(nyG - 1, Math.floor((maxY - yMin) / dy));

      for (let iy = iyLo; iy <= iyHi; iy++) {
        const py = yMin + (iy + 0.5) * dy;
        const row = iy * nxG;
        for (let ix = ixLo; ix <= ixHi; ix++) {
          const px = xMin + (ix + 0.5) * dx;
          const w0 = ((y1 - y2) * (px - x2) + (x2 - x1) * (py - y2)) * invDenom;
          const w1 = ((y2 - y0) * (px - x2) + (x0 - x2) * (py - y2)) * invDenom;
          const w2 = 1 - w0 - w1;
          if (w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4) {
            const tz = w0 * tz0 + w1 * tz1 + w2 * tz2;
            const cellIdx = row + ix;
            if (tz > targetTopZ[cellIdx]) targetTopZ[cellIdx] = tz;
          }
        }
      }
    };

    finalizeDirectDiff = (_matchPct, uncutPct, overcutPct) => {
      const millCellStatus = new Uint8Array(nxG * nyG);
      if (uncutPct === 0 && overcutPct === 0) {
        return {
          latheDiff: null,
          millCellStatus,
          pinOverrideUncut: null,
          pinOverrideOvercut: null,
        };
      }
      const voidThresh = zMin + 0.04;
      for (let iy = 0; iy < nyG; iy++) {
        const py = yMin + (iy + 0.5) * dy;
        const row = iy * nxG;
        for (let ix = 0; ix < nxG; ix++) {
          const cellIdx = row + ix;
          const hz = heights[cellIdx];
          if (hz <= voidThresh) continue;

          let hasTarget = false;
          let bestDelta = Infinity;
          for (let oy = -1; oy <= 1; oy++) {
            const nyi = iy + oy;
            if (nyi < 0 || nyi >= nyG) continue;
            const nrow = nyi * nxG;
            for (let ox = -1; ox <= 1; ox++) {
              const nxi = ix + ox;
              if (nxi < 0 || nxi >= nxG) continue;
              const tz = targetTopZ[nrow + nxi];
              if (tz === -Infinity) continue;
              hasTarget = true;
              const d = hz - tz;
              if (Math.abs(d) < Math.abs(bestDelta)) bestDelta = d;
            }
          }

          if (hasTarget) {
            if (bestDelta > effectiveTol) {
              millCellStatus[cellIdx] = 1;
            } else if (bestDelta < -effectiveTol) {
              millCellStatus[cellIdx] = 2;
            }
          } else if (uncutPct > 0) {
            const px = xMin + (ix + 0.5) * dx;
            if (px >= partXMin - dx && px <= partXMax + dx && py >= partYMin - dy && py <= partYMax + dy) {
              millCellStatus[cellIdx] = 1;
            }
          }
        }
      }
      return {
        latheDiff: null,
        millCellStatus,
        pinOverrideUncut: null,
        pinOverrideOvercut: null,
      };
    };

    const sampleCell = (x, y) => {
      const ix = Math.floor((x - xMin) / dx);
      const iy = Math.floor((y - yMin) / dy);
      if (ix < 0 || ix >= nxG || iy < 0 || iy >= nyG) return zMin;
      return heights[iy * nxG + ix];
    };

    const sampleBottomCell = (x, y) => {
      if (!bottomHeights) return zMin;
      const ix = Math.floor((x - xMin) / dx);
      const iy = Math.floor((y - yMin) / dy);
      if (ix < 0 || ix >= nxG || iy < 0 || iy >= nyG) return zMin;
      return bottomHeights[iy * nxG + ix];
    };

    const sampleBestNear = (x, y, targetZ) => {
      const ix0 = Math.floor((x - xMin) / dx);
      const iy0 = Math.floor((y - yMin) / dy);
      let bestDelta = Infinity;
      for (let oy = -1; oy <= 1; oy++) {
        const iy = iy0 + oy;
        if (iy < 0 || iy >= nyG) continue;
        for (let ox = -1; ox <= 1; ox++) {
          const ix = ix0 + ox;
          if (ix < 0 || ix >= nxG) continue;
          const d = heights[iy * nxG + ix] - targetZ;
          if (Math.abs(d) < Math.abs(bestDelta)) bestDelta = d;
        }
      }
      return Number.isFinite(bestDelta) ? bestDelta : zMin - targetZ;
    };

    evalTriangle = (cx, cy, cz, nx, ny, nz) => {
      // Bottom / underside faces cannot be reached from +Z in this setup
      if (nz < -0.45) {
        return { status: 'op2', delta: 0, zone: 'Underside (Op 2)' };
      }

      // Top / sloped upward faces
      if (nz >= 0.35) {
        let delta = sampleBestNear(cx, cy, cz);
        // On steep bevels/chamfers right along an outer cliff or countersink rim (0.35 <= nz < 0.85),
        // cell quantization can land just past the drop-off; check half a cell inward along (-nx, -ny)
        // before declaring a cliff drop-off as a gouge.
        if (nz < 0.85 && Math.abs(delta) > effectiveTol) {
          const nxy = Math.hypot(nx, ny);
          if (nxy > 1e-4) {
            const ux = nx / nxy;
            const uy = ny / nxy;
            const inwardDelta = sampleBestNear(cx - ux * cellSpan * 0.75, cy - uy * cellSpan * 0.75, cz);
            if (Math.abs(inwardDelta) < Math.abs(delta)) delta = inwardDelta;
          }
        }
        if (delta < -effectiveTol) return { status: 'overcut', delta, zone: `Top/floor near (${cx.toFixed(1)}, ${cy.toFixed(1)})mm` };
        if (delta > effectiveTol) {
          if (hasLaterSetups && cz < jawTopZ + effectiveTol) {
            return { status: 'op2', delta: 0, zone: 'Vise jaw / later setup' };
          }
          return { status: 'uncut', delta, zone: `Top/floor near (${cx.toFixed(1)}, ${cy.toFixed(1)})mm` };
        }
        return { status: 'match', delta, zone: 'Top/floor' };
      }

      // Vertical / steep side wall: probe a 3-point inward/outward band so sharp outer corners
      // and small countersink/hole rims do not false-alarm on a single heightmap cell drop-off.
      const nxy = Math.hypot(nx, ny) || 1;
      const ux = nx / nxy;
      const uy = ny / nxy;
      const eps = cellSpan * 1.15;
      const zIn = Math.max(
        sampleCell(cx - ux * eps * 0.5, cy - uy * eps * 0.5),
        sampleCell(cx - ux * eps, cy - uy * eps),
        sampleCell(cx - ux * eps * 1.5, cy - uy * eps * 1.5)
      );
      const zOut = Math.min(
        sampleCell(cx + ux * eps * 0.65, cy + uy * eps * 0.65),
        sampleCell(cx + ux * eps * 1.25, cy + uy * eps * 1.25)
      );
      const zInBot = bottomHeights
        ? Math.min(
            sampleBottomCell(cx - ux * eps * 0.5, cy - uy * eps * 0.5),
            sampleBottomCell(cx - ux * eps, cy - uy * eps),
            sampleBottomCell(cx - ux * eps * 1.5, cy - uy * eps * 1.5)
          )
        : zMin;
      const zOutBot = bottomHeights
        ? Math.max(
            sampleBottomCell(cx + ux * eps * 0.65, cy + uy * eps * 0.65),
            sampleBottomCell(cx + ux * eps * 1.25, cy + uy * eps * 1.25)
          )
        : zMin;

      if (zIn < cz - effectiveTol) {
        return { status: 'overcut', delta: zIn - cz, zone: `Wall near (${cx.toFixed(1)}, ${cy.toFixed(1)}, Z=${cz.toFixed(1)})mm` };
      }
      if (bottomHeights && zInBot > cz + effectiveTol) {
        return { status: 'overcut', delta: cz - zInBot, zone: `Underside wall near (${cx.toFixed(1)}, ${cy.toFixed(1)}, Z=${cz.toFixed(1)})mm` };
      }
      if (zOut > cz + effectiveTol && zOutBot < cz - effectiveTol) {
        if (hasLaterSetups) {
          if (cz < jawTopZ + effectiveTol) {
            return { status: 'op2', delta: 0, zone: 'Vise jaw grip (next setup)' };
          }
          // True underside/overhang cavity shadowed by a solid STEP roof directly above (cx, cy, cz)
          const rix = Math.floor((cx + ux * eps * 0.75 - xMin) / dx);
          const riy = Math.floor((cy + uy * eps * 0.75 - yMin) / dy);
          if (rix >= 0 && rix < nxG && riy >= 0 && riy < nyG && targetTopZ[riy * nxG + rix] > cz + effectiveTol) {
            return { status: 'op2', delta: 0, zone: 'Op 2 underside cavity (next setup)' };
          }
        }
        return { status: 'uncut', delta: zOut - cz, zone: `Wall near (${cx.toFixed(1)}, ${cy.toFixed(1)}, Z=${cz.toFixed(1)})mm` };
      }
      return { status: 'match', delta: 0, zone: 'Wall' };
    };
    }
  }

  const COLOR_OVERCUT = [0.96, 0.14, 0.22]; // Deep crimson red: overcut / gouge
  const COLOR_UNCUT = [0.98, 0.34, 0.22];   // Vivid coral-red: uncut rest stock / missing cut
  const EDGE_OVERCUT = [1.0, 0.28, 0.34];
  const EDGE_UNCUT = [1.0, 0.48, 0.34];

  const mismatchTriVerts = [];
  const mismatchEdgeVerts = [];
  let areaMatch = 0;
  let areaOvercut = 0;
  let areaUncut = 0;
  let areaOp2 = 0;
  let maxOvercutMm = 0;
  let maxUncutMm = 0;
  let worstOvercutPos = null;
  let worstOvercutZone = '';
  let worstUncutPos = null;
  let worstUncutZone = '';

  // Adaptive longest-edge subdivision keeps mismatch boundaries sharp (~2.5mm patches)
  // instead of lighting up an entire coarse CAD cylinder or wall triangle.
  const MAX_EDGE_MM = isLathe ? 2.5 : useVolumetric3D ? 6.0 : 3.0;
  const MAX_SUBDIV_DEPTH = useVolumetric3D ? 2 : 4;
  const MAX_TOTAL_PATCHES = useVolumetric3D ? 12000 : 24000;
  let patchBudget = MAX_TOTAL_PATCHES;

  const evalSubTriangle = (
    p0x, p0y, p0z, n0x, n0y, n0z,
    p1x, p1y, p1z, n1x, n1y, n1z,
    p2x, p2y, p2z, n2x, n2y, n2z,
    depth
  ) => {
    const e01 = Math.hypot(p1x - p0x, p1y - p0y, p1z - p0z);
    const e12 = Math.hypot(p2x - p1x, p2y - p1y, p2z - p1z);
    const e20 = Math.hypot(p0x - p2x, p0y - p2y, p0z - p2z);
    const maxEdge = Math.max(e01, e12, e20);

    if (depth < MAX_SUBDIV_DEPTH && maxEdge > MAX_EDGE_MM && patchBudget > 2) {
      patchBudget -= 1;
      const normMid = (ax, ay, az, bx, by, bz) => {
        const mx = ax + bx, my = ay + by, mz = az + bz;
        const ml = Math.hypot(mx, my, mz) || 1;
        return [mx / ml, my / ml, mz / ml];
      };
      const interpMid = (ax, ay, az, bx, by, bz) => {
        let mx = (ax + bx) * 0.5;
        let my = (ay + by) * 0.5;
        const mz = (az + bz) * 0.5;
        // On revolved lathe surfaces, preserve exact cylindrical radius on circumferential chords (zero sagitta!)
        const hasLaterSetups = setupIdx < simulation.setups.length - 1;
  let useVolumetric3D = false;

  if (isLathe) {
          const rA = Math.hypot(ax, ay);
          const rB = Math.hypot(bx, by);
          const rCur = Math.hypot(mx, my);
          const rTarget = (rA + rB) * 0.5;
          if (rCur > 1e-4 && rTarget > 1e-4) {
            const sc = rTarget / rCur;
            mx *= sc;
            my *= sc;
          }
        }
        return [mx, my, mz];
      };
      if (e01 >= e12 && e01 >= e20) {
        const [mx, my, mz] = interpMid(p0x, p0y, p0z, p1x, p1y, p1z);
        const [mnx, mny, mnz] = normMid(n0x, n0y, n0z, n1x, n1y, n1z);
        evalSubTriangle(p0x, p0y, p0z, n0x, n0y, n0z, mx, my, mz, mnx, mny, mnz, p2x, p2y, p2z, n2x, n2y, n2z, depth + 1);
        evalSubTriangle(mx, my, mz, mnx, mny, mnz, p1x, p1y, p1z, n1x, n1y, n1z, p2x, p2y, p2z, n2x, n2y, n2z, depth + 1);
        return;
      }
      if (e12 >= e20) {
        const [mx, my, mz] = interpMid(p1x, p1y, p1z, p2x, p2y, p2z);
        const [mnx, mny, mnz] = normMid(n1x, n1y, n1z, n2x, n2y, n2z);
        evalSubTriangle(p0x, p0y, p0z, n0x, n0y, n0z, p1x, p1y, p1z, n1x, n1y, n1z, mx, my, mz, mnx, mny, mnz, depth + 1);
        evalSubTriangle(p0x, p0y, p0z, n0x, n0y, n0z, mx, my, mz, mnx, mny, mnz, p2x, p2y, p2z, n2x, n2y, n2z, depth + 1);
        return;
      }
      const [mx, my, mz] = interpMid(p2x, p2y, p2z, p0x, p0y, p0z);
      const [mnx, mny, mnz] = normMid(n2x, n2y, n2z, n0x, n0y, n0z);
      evalSubTriangle(p0x, p0y, p0z, n0x, n0y, n0z, p1x, p1y, p1z, n1x, n1y, n1z, mx, my, mz, mnx, mny, mnz, depth + 1);
      evalSubTriangle(mx, my, mz, mnx, mny, mnz, p1x, p1y, p1z, n1x, n1y, n1z, p2x, p2y, p2z, n2x, n2y, n2z, depth + 1);
      return;
    }

    const ax = p1x - p0x, ay = p1y - p0y, az = p1z - p0z;
    const bx = p2x - p0x, by = p2y - p0y, bz = p2z - p0z;
    const crx = ay * bz - az * by;
    const cry = az * bx - ax * bz;
    const crz = ax * by - ay * bx;
    const crLen = Math.hypot(crx, cry, crz);
    const area = 0.5 * crLen;
    if (area < 1e-8) return;

    const anx = n0x + n1x + n2x;
    const any = n0y + n1y + n2y;
    const anz = n0z + n1z + n2z;
    const al = Math.hypot(anx, any, anz);
    const fnx = al > 1e-6 ? anx / al : crx / crLen;
    const fny = al > 1e-6 ? any / al : cry / crLen;
    const fnz = al > 1e-6 ? anz / al : crz / crLen;

    const cx = (p0x + p1x + p2x) / 3;
    const cy = (p0y + p1y + p2y) / 3;
    const cz = (p0z + p1z + p2z) / 3;
    const avgR = (Math.hypot(p0x, p0y) + Math.hypot(p1x, p1y) + Math.hypot(p2x, p2y)) / 3;
    const ev = evalTriangle(cx, cy, cz, fnx, fny, fnz, avgR);

    if (ev.status === 'overcut' || ev.status === 'uncut') {
      const isOver = ev.status === 'overcut';
      const col = isOver ? COLOR_OVERCUT : COLOR_UNCUT;
      const eCol = isOver ? EDGE_OVERCUT : EDGE_UNCUT;
      const mag = Math.abs(ev.delta);
      if (isOver) {
        areaOvercut += area;
        if (mag > maxOvercutMm) {
          maxOvercutMm = mag;
          worstOvercutPos = [cx, cy, cz];
          worstOvercutZone = ev.zone;
        }
      } else {
        areaUncut += area;
        if (mag > maxUncutMm) {
          maxUncutMm = mag;
          worstUncutPos = [cx, cy, cz];
          worstUncutZone = ev.zone;
        }
      }

      // Emit ONLY mismatched patches in bold red so matched surfaces show ClearNC's clean machined metal!
      const v0 = mapView(p0x, p0y, p0z);
      const v1 = mapView(p1x, p1y, p1z);
      const v2 = mapView(p2x, p2y, p2z);
      const mn0 = mapView(n0x, n0y, n0z);
      const mn1 = mapView(n1x, n1y, n1z);
      const mn2 = mapView(n2x, n2y, n2z);

      // Slight outward normal bias (0.14mm) prevents any z-fighting on top of the machined solid
      const bias = 0.14;
      mismatchTriVerts.push(
        v0[0] + mn0[0] * bias, v0[1] + mn0[1] * bias, v0[2] + mn0[2] * bias, mn0[0], mn0[1], mn0[2], col[0], col[1], col[2],
        v1[0] + mn1[0] * bias, v1[1] + mn1[1] * bias, v1[2] + mn1[2] * bias, mn1[0], mn1[1], mn1[2], col[0], col[1], col[2],
        v2[0] + mn2[0] * bias, v2[1] + mn2[1] * bias, v2[2] + mn2[2] * bias, mn2[0], mn2[1], mn2[2], col[0], col[1], col[2]
      );
      if (depth === 0) {
        mismatchEdgeVerts.push(
          v0[0], v0[1], v0[2], eCol[0], eCol[1], eCol[2], v1[0], v1[1], v1[2], eCol[0], eCol[1], eCol[2],
          v1[0], v1[1], v1[2], eCol[0], eCol[1], eCol[2], v2[0], v2[1], v2[2], eCol[0], eCol[1], eCol[2],
          v2[0], v2[1], v2[2], eCol[0], eCol[1], eCol[2], v0[0], v0[1], v0[2], eCol[0], eCol[1], eCol[2]
        );
      }
    } else if (ev.status === 'op2') {
      areaOp2 += area;
    } else {
      areaMatch += area;
    }
  };

  // Pass 1: rasterize CAD target top surfaces so overhang/underside checks and direct-diff maps see the full solid.
  for (let t = 0; t < triCount; t++) {
    const i0 = idx ? idx[t * 3] * 3 : t * 9;
    const i1 = idx ? idx[t * 3 + 1] * 3 : t * 9 + 3;
    const i2 = idx ? idx[t * 3 + 2] * 3 : t * 9 + 6;
    if (i0 + 2 >= pos.length || i1 + 2 >= pos.length || i2 + 2 >= pos.length) continue;

    const x0 = pos[i0], y0 = pos[i0 + 1], z0 = pos[i0 + 2];
    const x1 = pos[i1], y1 = pos[i1 + 1], z1 = pos[i1 + 2];
    const x2 = pos[i2], y2 = pos[i2 + 1], z2 = pos[i2 + 2];

    const ax = x1 - x0, ay = y1 - y0, az = z1 - z0;
    const bx = x2 - x0, by = y2 - y0, bz = z2 - z0;
    const crx = ay * bz - az * by;
    const cry = az * bx - ax * bz;
    const crz = ax * by - ay * bx;
    const crLen = Math.hypot(crx, cry, crz) || 1;
    const gx = crx / crLen, gy = cry / crLen, gz = crz / crLen;

    const n0x = hasNorms ? norm[i0] : gx, n0y = hasNorms ? norm[i0 + 1] : gy, n0z = hasNorms ? norm[i0 + 2] : gz;
    const n1x = hasNorms ? norm[i1] : gx, n1y = hasNorms ? norm[i1 + 1] : gy, n1z = hasNorms ? norm[i1 + 2] : gz;
    const n2x = hasNorms ? norm[i2] : gx, n2y = hasNorms ? norm[i2 + 1] : gy, n2z = hasNorms ? norm[i2 + 2] : gz;

    const anx = n0x + n1x + n2x;
    const any = n0y + n1y + n2y;
    const anz = n0z + n1z + n2z;
    const al = Math.hypot(anx, any, anz);
    const fnx = al > 1e-6 ? anx / al : gx;
    const fny = al > 1e-6 ? any / al : gy;
    const fnz = al > 1e-6 ? anz / al : gz;

    rasterizeRawTri(x0, y0, z0, x1, y1, z1, x2, y2, z2, fnx, fny, fnz);
  }

  // Pass 2: evaluate subdivided surface patches against the machined solid / heightfield.
  for (let t = 0; t < triCount; t++) {
    const i0 = idx ? idx[t * 3] * 3 : t * 9;
    const i1 = idx ? idx[t * 3 + 1] * 3 : t * 9 + 3;
    const i2 = idx ? idx[t * 3 + 2] * 3 : t * 9 + 6;
    if (i0 + 2 >= pos.length || i1 + 2 >= pos.length || i2 + 2 >= pos.length) continue;

    const x0 = pos[i0], y0 = pos[i0 + 1], z0 = pos[i0 + 2];
    const x1 = pos[i1], y1 = pos[i1 + 1], z1 = pos[i1 + 2];
    const x2 = pos[i2], y2 = pos[i2 + 1], z2 = pos[i2 + 2];

    const ax = x1 - x0, ay = y1 - y0, az = z1 - z0;
    const bx = x2 - x0, by = y2 - y0, bz = z2 - z0;
    const crx = ay * bz - az * by;
    const cry = az * bx - ax * bz;
    const crz = ax * by - ay * bx;
    const crLen = Math.hypot(crx, cry, crz) || 1;
    const gx = crx / crLen, gy = cry / crLen, gz = crz / crLen;

    const n0x = hasNorms ? norm[i0] : gx, n0y = hasNorms ? norm[i0 + 1] : gy, n0z = hasNorms ? norm[i0 + 2] : gz;
    const n1x = hasNorms ? norm[i1] : gx, n1y = hasNorms ? norm[i1 + 1] : gy, n1z = hasNorms ? norm[i1 + 2] : gz;
    const n2x = hasNorms ? norm[i2] : gx, n2y = hasNorms ? norm[i2 + 1] : gy, n2z = hasNorms ? norm[i2 + 2] : gz;

    evalSubTriangle(x0, y0, z0, n0x, n0y, n0z, x1, y1, z1, n1x, n1y, n1z, x2, y2, z2, n2x, n2y, n2z, 0);
  }

  const heatmapTriData = new Float32Array(mismatchTriVerts);
  const heatmapEdgeData = new Float32Array(mismatchEdgeVerts);

  const reachableArea = areaMatch + areaOvercut + areaUncut;
  const totalArea = reachableArea + areaOp2;
  const matchPct = reachableArea > 1e-6 ? Math.round((areaMatch / reachableArea) * 1000) / 10 : 0;
  const overcutPct = reachableArea > 1e-6 ? Math.round((areaOvercut / reachableArea) * 1000) / 10 : 0;
  const uncutPct = reachableArea > 1e-6 ? Math.max(0, Math.round((100 - matchPct - overcutPct) * 10) / 10) : 0;
  const op2UnreachablePct = totalArea > 1e-6 ? Math.round((areaOp2 / totalArea) * 1000) / 10 : 0;

  const { latheDiff, millCellStatus, pinOverrideUncut, pinOverrideOvercut } = finalizeDirectDiff(
    matchPct,
    uncutPct,
    overcutPct
  );

  const opLabel = `Op ${(setup.setup_index ?? (setupIdx + 1))}`;
  const findings = [];
  if (overcutPct > 0) {
    findings.push(`Overcut detected on ${overcutPct.toFixed(1)}% of ${opLabel} surface (max ${maxOvercutMm.toFixed(2)}mm at ${worstOvercutZone})`);
  } else {
    findings.push(`No overcuts detected vs. STEP target (±${effectiveTol.toFixed(2)}mm tolerance)`);
  }
  if (uncutPct > 0) {
    findings.push(`Uncut rest stock on ${uncutPct.toFixed(1)}% of ${opLabel} surface (max ${maxUncutMm.toFixed(2)}mm at ${worstUncutZone})`);
  }
  if (op2UnreachablePct > 0.5) {
    const undersideDesc = setupIdx === 0 ? 'the Op 2 / workholding side' : 'the underside / workholding side';
    findings.push(`${op2UnreachablePct.toFixed(1)}% of total CAD area is on ${undersideDesc} (excluded from ${opLabel} score)`);
  }

  return {
    available: true,
    reason: null,
    flavor: simulation.flavor,
    setupIdx,
    toleranceMm: effectiveTol,
    matchPct,
    overcutPct,
    uncutPct,
    op2UnreachablePct,
    matchedAreaMm2: Math.round(areaMatch * 10) / 10,
    uncutAreaMm2: Math.round(areaUncut * 10) / 10,
    overcutAreaMm2: Math.round(areaOvercut * 10) / 10,
    op2AreaMm2: Math.round(areaOp2 * 10) / 10,
    reachableAreaMm2: Math.round(reachableArea * 10) / 10,
    maxOvercutMm: Math.round(maxOvercutMm * 1000) / 1000,
    maxUncutMm: Math.round(maxUncutMm * 1000) / 1000,
    worstOvercutPos: pinOverrideOvercut || (worstOvercutPos ? mapView(...worstOvercutPos) : null),
    worstUncutPos: pinOverrideUncut || (worstUncutPos ? mapView(...worstUncutPos) : null),
    worstOvercutZone,
    worstUncutZone,
    findings,
    latheDiff,
    millCellStatus,
    heatmapTriData,
    heatmapTriVertexCount: Math.floor(heatmapTriData.length / 9),
    heatmapEdgeData,
    heatmapEdgeVertexCount: Math.floor(heatmapEdgeData.length / 6),
  };
}

/* ============================================================================
 * Interactive WebGL1 3D Preview Widget for the Import STEP Modal
 * ========================================================================== */

const PREVIEW_VERT = `
attribute vec3 aPos;
attribute vec3 aNorm;
attribute vec3 aColor;
uniform vec3 uCenter;
uniform vec2 uYaw;
uniform vec2 uPitch;
uniform vec4 uViewport;
uniform vec2 uScaleSpan;
varying vec3 vNorm;
varying vec3 vColor;
void main() {
  vec3 r = aPos - uCenter;
  float x1 = r.x * uYaw.x - r.y * uYaw.y;
  float y1 = r.x * uYaw.y + r.y * uYaw.x;
  float y2 = y1 * uPitch.y + r.z * uPitch.x;
  float zEye = y1 * uPitch.x - r.z * uPitch.y;
  float ndcX = (2.0 * (uViewport.z + x1 * uScaleSpan.x)) / uViewport.x - 1.0;
  float ndcY = 1.0 - (2.0 * (uViewport.w - y2 * uScaleSpan.x)) / uViewport.y;
  float ndcZ = clamp(zEye / (uScaleSpan.y * 2.8), -0.98, 0.98);
  gl_Position = vec4(ndcX, ndcY, ndcZ, 1.0);
  float nx1 = aNorm.x * uYaw.x - aNorm.y * uYaw.y;
  float ny1 = aNorm.x * uYaw.y + aNorm.y * uYaw.x;
  float ny2 = ny1 * uPitch.y + aNorm.z * uPitch.x;
  float nzEye = -(ny1 * uPitch.x - aNorm.z * uPitch.y);
  vNorm = normalize(vec3(nx1, ny2, nzEye));
  vColor = aColor;
}
`;

const PREVIEW_FRAG = `
precision mediump float;
varying vec3 vNorm;
varying vec3 vColor;
void main() {
  vec3 N = normalize(vNorm);
  if (!gl_FrontFacing) N = -N;
  vec3 L1 = normalize(vec3(0.45, 0.60, 0.78));
  vec3 L2 = normalize(vec3(-0.60, -0.25, 0.55));
  vec3 V  = vec3(0.0, 0.0, 1.0);
  float d1 = max(dot(N, L1), 0.0);
  float d2 = max(dot(N, L2), 0.0);
  float spec = pow(max(dot(N, normalize(L1 + V)), 0.0), 18.0) * 0.09;
  float hemi = 0.40 + 0.08 * N.y;
  vec3 lit = vColor * (hemi + d1 * 0.48 + d2 * 0.22) + vec3(spec);
  gl_FragColor = vec4(clamp(lit, 0.0, 1.0), 1.0);
}
`;

const PREVIEW_LINE_VERT = `
attribute vec3 aPos;
attribute vec3 aColor;
uniform vec3 uCenter;
uniform vec2 uYaw;
uniform vec2 uPitch;
uniform vec4 uViewport;
uniform vec2 uScaleSpan;
varying vec3 vColor;
void main() {
  vec3 r = aPos - uCenter;
  float x1 = r.x * uYaw.x - r.y * uYaw.y;
  float y1 = r.x * uYaw.y + r.y * uYaw.x;
  float y2 = y1 * uPitch.y + r.z * uPitch.x;
  float zEye = y1 * uPitch.x - r.z * uPitch.y;
  float ndcX = (2.0 * (uViewport.z + x1 * uScaleSpan.x)) / uViewport.x - 1.0;
  float ndcY = 1.0 - (2.0 * (uViewport.w - y2 * uScaleSpan.x)) / uViewport.y;
  float ndcZ = clamp(zEye / (uScaleSpan.y * 2.8), -0.98, 0.98) - 0.0004;
  gl_Position = vec4(ndcX, ndcY, ndcZ, 1.0);
  vColor = aColor;
}
`;

const PREVIEW_LINE_FRAG = `
precision mediump float;
varying vec3 vColor;
void main() {
  gl_FragColor = vec4(vColor, 0.92);
}
`;

export class StepPreviewCanvas {
  constructor(canvas, { theme = 'dark' } = {}) {
    this.canvas = canvas;
    this.theme = theme;
    this.yaw = -0.68;
    this.pitch = 0.52;
    this.zoom = 1.0;
    this.mesh = null;
    this._dragging = false;
    this._lastX = 0;
    this._lastY = 0;
    this._gl = null;
    this._prog = null;
    this._lineProg = null;
    this._triVbo = null;
    this._edgeVbo = null;
    this._destroyed = false;

    this._initGL();
    this._bindPointer();
  }

  _initGL() {
    if (!this.canvas) return;
    try {
      const attrs = { antialias: true, alpha: true, depth: true, preserveDrawingBuffer: true };
      const gl = this.canvas.getContext('webgl', attrs) || this.canvas.getContext('experimental-webgl', attrs);
      if (!gl) return;
      const compile = (type, src) => {
        const s = gl.createShader(type);
        gl.shaderSource(s, src);
        gl.compileShader(s);
        if (!gl.getShaderParameter(s, gl.COMPILE_STATUS)) {
          gl.deleteShader(s);
          return null;
        }
        return s;
      };
      const link = (vsSrc, fsSrc) => {
        const vs = compile(gl.VERTEX_SHADER, vsSrc);
        const fs = compile(gl.FRAGMENT_SHADER, fsSrc);
        if (!vs || !fs) return null;
        const p = gl.createProgram();
        gl.attachShader(p, vs);
        gl.attachShader(p, fs);
        gl.linkProgram(p);
        if (!gl.getProgramParameter(p, gl.LINK_STATUS)) {
          gl.deleteProgram(p);
          return null;
        }
        return p;
      };
      this._prog = link(PREVIEW_VERT, PREVIEW_FRAG);
      this._lineProg = link(PREVIEW_LINE_VERT, PREVIEW_LINE_FRAG);
      if (!this._prog) return;
      this._gl = gl;
      this._triVbo = gl.createBuffer();
      this._edgeVbo = gl.createBuffer();
      this._loc = {
        aPos: gl.getAttribLocation(this._prog, 'aPos'),
        aNorm: gl.getAttribLocation(this._prog, 'aNorm'),
        aColor: gl.getAttribLocation(this._prog, 'aColor'),
        uCenter: gl.getUniformLocation(this._prog, 'uCenter'),
        uYaw: gl.getUniformLocation(this._prog, 'uYaw'),
        uPitch: gl.getUniformLocation(this._prog, 'uPitch'),
        uViewport: gl.getUniformLocation(this._prog, 'uViewport'),
        uScaleSpan: gl.getUniformLocation(this._prog, 'uScaleSpan'),
      };
      if (this._lineProg) {
        this._lineLoc = {
          aPos: gl.getAttribLocation(this._lineProg, 'aPos'),
          aColor: gl.getAttribLocation(this._lineProg, 'aColor'),
          uCenter: gl.getUniformLocation(this._lineProg, 'uCenter'),
          uYaw: gl.getUniformLocation(this._lineProg, 'uYaw'),
          uPitch: gl.getUniformLocation(this._lineProg, 'uPitch'),
          uViewport: gl.getUniformLocation(this._lineProg, 'uViewport'),
          uScaleSpan: gl.getUniformLocation(this._lineProg, 'uScaleSpan'),
        };
      }
    } catch (_e) {
      this._gl = null;
    }
  }

  _bindPointer() {
    if (!this.canvas) return;
    this._onDown = (e) => {
      this._dragging = true;
      this._lastX = e.clientX;
      this._lastY = e.clientY;
      this.canvas.setPointerCapture?.(e.pointerId);
    };
    this._onMove = (e) => {
      if (!this._dragging) return;
      const dx = e.clientX - this._lastX;
      const dy = e.clientY - this._lastY;
      this._lastX = e.clientX;
      this._lastY = e.clientY;
      this.yaw -= dx * 0.011;
      this.pitch = Math.max(-1.45, Math.min(1.45, this.pitch + dy * 0.011));
      this.render();
    };
    this._onUp = () => {
      this._dragging = false;
    };
    this._onWheel = (e) => {
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.1 : 0.91;
      this.zoom = Math.max(0.35, Math.min(4.0, this.zoom * factor));
      this.render();
    };
    this.canvas.addEventListener('pointerdown', this._onDown);
    this.canvas.addEventListener('pointermove', this._onMove);
    this.canvas.addEventListener('pointerup', this._onUp);
    this.canvas.addEventListener('pointercancel', this._onUp);
    this.canvas.addEventListener('wheel', this._onWheel, { passive: false });
  }

  setCameraPreset(preset) {
    if (preset === 'top') {
      this.yaw = 0;
      this.pitch = 1.56;
    } else if (preset === 'front') {
      this.yaw = 0;
      this.pitch = 0.02;
    } else if (preset === 'side') {
      this.yaw = -Math.PI / 2;
      this.pitch = 0.02;
    } else {
      this.yaw = -0.68;
      this.pitch = 0.52;
      this.zoom = 1.0;
    }
    this.render();
  }

  setCadMesh(cadMesh) {
    const isLight = this.theme === 'light';
    const decoded = decodeStepCadMesh(cadMesh, {
      faceColor: isLight ? [0.64, 0.67, 0.71] : [0.75, 0.78, 0.82],
      edgeColor: isLight ? [0.08, 0.10, 0.13] : [0.06, 0.07, 0.10],
    });
    this.mesh = decoded;
    if (this._gl && decoded.triVertexCount > 0) {
      const gl = this._gl;
      gl.bindBuffer(gl.ARRAY_BUFFER, this._triVbo);
      gl.bufferData(gl.ARRAY_BUFFER, decoded.triData, gl.STATIC_DRAW);
      gl.bindBuffer(gl.ARRAY_BUFFER, this._edgeVbo);
      gl.bufferData(gl.ARRAY_BUFFER, decoded.edgeData, gl.STATIC_DRAW);
    }
    this.render();
    return decoded;
  }

  render() {
    if (this._destroyed || !this.canvas || !this.mesh || this.mesh.triVertexCount === 0) return;
    const rect = this.canvas.getBoundingClientRect();
    const cssW = Math.max(180, Math.round(rect.width || this.canvas.clientWidth || 280));
    const cssH = Math.max(160, Math.round(rect.height || this.canvas.clientHeight || 220));
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const pxW = Math.round(cssW * dpr);
    const pxH = Math.round(cssH * dpr);
    if (this.canvas.width !== pxW || this.canvas.height !== pxH) {
      this.canvas.width = pxW;
      this.canvas.height = pxH;
    }

    const gl = this._gl;
    if (!gl) return;

    const { min, max } = this.mesh.bbox;
    const cx = (min[0] + max[0]) * 0.5;
    const cy = (min[1] + max[1]) * 0.5;
    const cz = (min[2] + max[2]) * 0.5;
    const span = Math.max(1e-3, Math.hypot(max[0] - min[0], max[1] - min[1], max[2] - min[2]));
    const scale = (Math.min(cssW, cssH) * 0.68 / span) * this.zoom;
    const cosY = Math.cos(this.yaw);
    const sinY = Math.sin(this.yaw);
    const cosP = Math.cos(this.pitch);
    const sinP = Math.sin(this.pitch);

    gl.viewport(0, 0, pxW, pxH);
    gl.clearColor(0, 0, 0, 0);
    gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    gl.disable(gl.CULL_FACE);
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1.0, 1.0);

    gl.useProgram(this._prog);
    gl.uniform3f(this._loc.uCenter, cx, cy, cz);
    gl.uniform2f(this._loc.uYaw, cosY, sinY);
    gl.uniform2f(this._loc.uPitch, cosP, sinP);
    gl.uniform4f(this._loc.uViewport, cssW, cssH, cssW * 0.5, cssH * 0.5);
    gl.uniform2f(this._loc.uScaleSpan, scale, span);

    gl.bindBuffer(gl.ARRAY_BUFFER, this._triVbo);
    const triStride = 9 * 4;
    gl.enableVertexAttribArray(this._loc.aPos);
    gl.enableVertexAttribArray(this._loc.aNorm);
    gl.enableVertexAttribArray(this._loc.aColor);
    gl.vertexAttribPointer(this._loc.aPos, 3, gl.FLOAT, false, triStride, 0);
    gl.vertexAttribPointer(this._loc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
    gl.vertexAttribPointer(this._loc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
    gl.drawArrays(gl.TRIANGLES, 0, this.mesh.triVertexCount);

    gl.disable(gl.POLYGON_OFFSET_FILL);

    if (this._lineProg && this.mesh.edgeVertexCount > 0) {
      gl.disableVertexAttribArray(this._loc.aNorm);
      gl.useProgram(this._lineProg);
      gl.uniform3f(this._lineLoc.uCenter, cx, cy, cz);
      gl.uniform2f(this._lineLoc.uYaw, cosY, sinY);
      gl.uniform2f(this._lineLoc.uPitch, cosP, sinP);
      gl.uniform4f(this._lineLoc.uViewport, cssW, cssH, cssW * 0.5, cssH * 0.5);
      gl.uniform2f(this._lineLoc.uScaleSpan, scale, span);
      gl.bindBuffer(gl.ARRAY_BUFFER, this._edgeVbo);
      const lineStride = 6 * 4;
      gl.enableVertexAttribArray(this._lineLoc.aPos);
      gl.enableVertexAttribArray(this._lineLoc.aColor);
      gl.vertexAttribPointer(this._lineLoc.aPos, 3, gl.FLOAT, false, lineStride, 0);
      gl.vertexAttribPointer(this._lineLoc.aColor, 3, gl.FLOAT, false, lineStride, 3 * 4);
      gl.drawArrays(gl.LINES, 0, this.mesh.edgeVertexCount);
    }
  }

  destroy() {
    this._destroyed = true;
    if (this.canvas) {
      this.canvas.removeEventListener('pointerdown', this._onDown);
      this.canvas.removeEventListener('pointermove', this._onMove);
      this.canvas.removeEventListener('pointerup', this._onUp);
      this.canvas.removeEventListener('pointercancel', this._onUp);
      this.canvas.removeEventListener('wheel', this._onWheel);
    }
    if (this._gl) {
      try {
        if (this._triVbo) this._gl.deleteBuffer(this._triVbo);
        if (this._edgeVbo) this._gl.deleteBuffer(this._edgeVbo);
      } catch (_e) { /* ignore */ }
    }
  }
}
