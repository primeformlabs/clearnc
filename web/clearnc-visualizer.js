/**
 * ClearNC Live 2D/3D Lathe & Hardware-Accelerated Exact CAD Solid WebGL Visualizer
 * - Exact Progressive CAD B-Rep Solid + Crisp Dark Feature Edges (SolidCraft-grade WebGL1)
 * - Voxel High/Ultra height-map cross-check modes (Base64 LE Int16 height grids)
 * - Lathe 2D Axisymmetric Cross-Section + 270-degree 3D Revolved Cutaway Solid + 3 Chuck Jaws
 * - Depth-buffered solid 3D vise jaws & active strap clamps with crisp edges
 * - Transparent 2D overlay canvas for wireframes, toggleable toolpaths, cutter & 3D crash markers
 */

import {
  buildCadMillMesh,
  buildFixtureSolidAndEdgeMesh,
  buildLathe3DCutawayMesh,
} from './clearnc-cad.js?v=20261128-14';

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

/**
 * Decode Base64 little-endian Int16 height grid -> Float32Array in mm.
 * Falls back cleanly to plain numeric arrays if provided.
 */
export function decodeHeightGrid(b64, scale, fallbackArr) {
  if (b64 && typeof b64 === 'string') {
    const bin = atob(b64);
    const len = bin.length;
    const bytes = new Uint8Array(len);
    for (let i = 0; i < len; i++) bytes[i] = bin.charCodeAt(i);
    const count = len >> 1;
    const view = new DataView(bytes.buffer, bytes.byteOffset, len);
    const out = new Float32Array(count);
    const s = scale || 0.01;
    for (let i = 0; i < count; i++) {
      out[i] = view.getInt16(i * 2, true) * s;
    }
    return out;
  }
  if (fallbackArr && fallbackArr.length) {
    return Float32Array.from(fallbackArr);
  }
  return null;
}

/* ===== WEBGL1 SHADERS (EXACT MATCH WITH 2D OVERLAY PROJECTION) ===== */

const VERT_SRC = `
attribute vec3 aPos;
attribute vec3 aNorm;
attribute vec3 aColor;

uniform vec3 uCenter;
uniform vec2 uYaw;      // (cosY, sinY)
uniform vec2 uPitch;    // (cosP, sinP)
uniform vec4 uViewport; // (W, H, centerX, centerY)
uniform vec2 uScaleSpan;// (scale, span)

varying vec3 vNorm;
varying vec3 vColor;

void main() {
  vec3 r = aPos - uCenter;
  float x1 = r.x * uYaw.x - r.y * uYaw.y;
  float y1 = r.x * uYaw.y + r.y * uYaw.x;
  float y2 = y1 * uPitch.y + r.z * uPitch.x;
  float zEye = y1 * uPitch.x - r.z * uPitch.y;

  float W = uViewport.x;
  float H = uViewport.y;
  float cx = uViewport.z;
  float cy = uViewport.w;
  float sc = uScaleSpan.x;
  float sp = uScaleSpan.y;

  float ndcX = (2.0 * (cx + x1 * sc)) / W - 1.0;
  float ndcY = 1.0 - (2.0 * (cy - y2 * sc)) / H;
  float ndcZ = clamp(zEye / (sp * 2.6), -0.98, 0.98);

  gl_Position = vec4(ndcX, ndcY, ndcZ, 1.0);

  // Transform normal into view space so lighting follows the camera nicely
  float nx1 = aNorm.x * uYaw.x - aNorm.y * uYaw.y;
  float ny1 = aNorm.x * uYaw.y + aNorm.y * uYaw.x;
  float ny2 = ny1 * uPitch.y + aNorm.z * uPitch.x;
  float nzEye = -(ny1 * uPitch.x - aNorm.z * uPitch.y);
  vNorm = normalize(vec3(nx1, ny2, nzEye));
  vColor = aColor;
}
`;

const FRAG_SRC = `
precision mediump float;

varying vec3 vNorm;
varying vec3 vColor;

void main() {
  vec3 N = normalize(vNorm);
  if (!gl_FrontFacing) N = -N;

  // 3-point CAD studio lighting in view space (+Z points toward viewer, +Y up, +X right)
  vec3 L1 = normalize(vec3(0.42, 0.58, 0.78));   // key light upper-right-front
  vec3 L2 = normalize(vec3(-0.65, -0.25, 0.55)); // cool fill light left-front
  vec3 V  = vec3(0.0, 0.0, 1.0);

  float diff1 = max(dot(N, L1), 0.0);
  float diff2 = max(dot(N, L2), 0.0);

  vec3 H = normalize(L1 + V);
  float spec = pow(max(dot(N, H), 0.0), 34.0) * 0.26;

  // Gentle hemisphere ambient + diffuse + crisp metallic specular
  float hemi = 0.36 + 0.10 * N.y;
  vec3 lit = vColor * (hemi + diff1 * 0.58 + diff2 * 0.24) + vec3(spec);

  gl_FragColor = vec4(clamp(lit, 0.0, 1.0), 1.0);
}
`;

const LINE_VERT_SRC = `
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

  float W = uViewport.x;
  float H = uViewport.y;
  float cx = uViewport.z;
  float cy = uViewport.w;
  float sc = uScaleSpan.x;
  float sp = uScaleSpan.y;

  float ndcX = (2.0 * (cx + x1 * sc)) / W - 1.0;
  float ndcY = 1.0 - (2.0 * (cy - y2 * sc)) / H;
  float ndcZ = clamp(zEye / (sp * 2.6), -0.98, 0.98) - 0.00025;

  gl_Position = vec4(ndcX, ndcY, ndcZ, 1.0);
  vColor = aColor;
}
`;

const LINE_FRAG_SRC = `
precision mediump float;
varying vec3 vColor;
void main() {
  gl_FragColor = vec4(vColor, 1.0);
}
`;

/**
 * Build an interleaved Float32Array [x,y,z, nx,ny,nz, r,g,b] solid triangle mesh
 * from a height field with crisp flat top faces, smooth chamfer/cone normals,
 * vertical step-wall quads wherever |dz| > 0.02mm, and solid outer perimeter skirts.
 */
function buildSolidHeightMesh(heights, M) {
  const nx = M.nx;
  const ny = M.ny;
  const [xMin, yMin, zMin] = M.stock_min;
  const [xMax, yMax, zMax] = M.stock_max;
  const dx = (xMax - xMin) / nx;
  const dy = (yMax - yMin) / ny;
  const zSpan = Math.max(1.0, zMax - zMin);
  const wallThresh = 0.02;
  const slopeClamp = Math.max(dx, dy) * 2.1; // > ~64 deg treated as vertical cliff, not slope

  // Pass 1: count quads so we allocate one exact Float32Array with zero GC churn
  let quadCount = nx * ny + 1; // top faces + bottom base
  quadCount += 2 * nx + 2 * ny; // outer perimeter skirts
  for (let iy = 0; iy < ny; iy++) {
    const row = iy * nx;
    for (let ix = 0; ix < nx; ix++) {
      const z = heights[row + ix];
      if (ix + 1 < nx && Math.abs(z - heights[row + ix + 1]) > wallThresh) quadCount++;
      if (iy + 1 < ny && Math.abs(z - heights[row + nx + ix]) > wallThresh) quadCount++;
    }
  }

  // 6 vertices per quad, 9 floats per vertex
  const buf = new Float32Array(quadCount * 6 * 9);
  let ptr = 0;

  const pushTri = (ax, ay, az, bx, by, bz, cx, cy, cz, nmx, nmy, nmz, r, g, b) => {
    buf[ptr++] = ax; buf[ptr++] = ay; buf[ptr++] = az;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;

    buf[ptr++] = bx; buf[ptr++] = by; buf[ptr++] = bz;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;

    buf[ptr++] = cx; buf[ptr++] = cy; buf[ptr++] = cz;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;
  };

  const pushQuad = (ax, ay, az, bx, by, bz, cx, cy, cz, dxp, dyp, dzp, nmx, nmy, nmz, r, g, b) => {
    pushTri(ax, ay, az, bx, by, bz, cx, cy, cz, nmx, nmy, nmz, r, g, b);
    pushTri(ax, ay, az, cx, cy, cz, dxp, dyp, dzp, nmx, nmy, nmz, r, g, b);
  };

  // Brushed CNC-machined aluminum/steel color palette
  const topColor = (z, nZ) => {
    const normZ = clamp((z - zMin) / zSpan, 0, 1);
    if (z <= zMin + 0.04) {
      // Through-hole / base bottom: dark steel shadow
      return [0.23, 0.30, 0.38];
    }
    if (nZ < 0.94 && nZ > 0.30) {
      // 45° chamfer / 118° drill cone / sloped bevel: crisp bright specular silver-ice
      return [0.80, 0.89, 0.96];
    }
    if (z >= zMax - 0.08) {
      // Uncut raw stock top
      return [0.70, 0.74, 0.79];
    }
    // Machined horizontal surfaces: cool brushed aluminum subtly tinted by cut depth
    const r = lerp(0.46, 0.84, normZ);
    const g = lerp(0.66, 0.88, normZ);
    const b = lerp(0.80, 0.92, normZ);
    return [r, g, b];
  };

  const wallColor = (zMid) => {
    const normZ = clamp((zMid - zMin) / zSpan, 0, 1);
    return [
      lerp(0.36, 0.56, normZ),
      lerp(0.50, 0.67, normZ),
      lerp(0.62, 0.76, normZ),
    ];
  };

  const skirtR = 0.38, skirtG = 0.44, skirtB = 0.51;

  // Pass 2: emit cell tops + interior vertical walls
  for (let iy = 0; iy < ny; iy++) {
    const row = iy * nx;
    const y0 = yMin + iy * dy;
    const y1 = y0 + dy;

    for (let ix = 0; ix < nx; ix++) {
      const z = heights[row + ix];
      const x0 = xMin + ix * dx;
      const x1 = x0 + dx;

      // Compute smooth bevel/cone normal while ignoring steep vertical cliff edges
      const zL = ix > 0 ? heights[row + ix - 1] : z;
      const zR = ix + 1 < nx ? heights[row + ix + 1] : z;
      const zD = iy > 0 ? heights[row - nx + ix] : z;
      const zU = iy + 1 < ny ? heights[row + nx + ix] : z;

      let gx = 0;
      const dL = z - zL;
      const dR = zR - z;
      if (Math.abs(dL) <= slopeClamp && Math.abs(dR) <= slopeClamp) gx = (dL + dR) / (2 * dx);
      else if (Math.abs(dL) <= slopeClamp) gx = dL / dx;
      else if (Math.abs(dR) <= slopeClamp) gx = dR / dx;

      let gy = 0;
      const dD = z - zD;
      const dU = zU - z;
      if (Math.abs(dD) <= slopeClamp && Math.abs(dU) <= slopeClamp) gy = (dD + dU) / (2 * dy);
      else if (Math.abs(dD) <= slopeClamp) gy = dD / dy;
      else if (Math.abs(dU) <= slopeClamp) gy = dU / dy;

      const invLen = 1.0 / Math.hypot(-gx, -gy, 1.0);
      const nmx = -gx * invLen;
      const nmy = -gy * invLen;
      const nmz = invLen;

      const [tr, tg, tb] = topColor(z, nmz);
      // Cell top quad (+Z winding)
      pushQuad(x0, y0, z, x1, y0, z, x1, y1, z, x0, y1, z, nmx, nmy, nmz, tr, tg, tb);

      // Vertical step wall along +X boundary
      if (ix + 1 < nx) {
        const zn = heights[row + ix + 1];
        const dz = z - zn;
        if (Math.abs(dz) > wallThresh) {
          const zLo = dz > 0 ? zn : z;
          const zHi = dz > 0 ? z : zn;
          const [wr, wg, wb] = wallColor((zLo + zHi) * 0.5);
          if (dz > 0) {
            // Faces +X
            pushQuad(x1, y0, zLo, x1, y1, zLo, x1, y1, zHi, x1, y0, zHi, 1, 0, 0, wr, wg, wb);
          } else {
            // Faces -X
            pushQuad(x1, y1, zLo, x1, y0, zLo, x1, y0, zHi, x1, y1, zHi, -1, 0, 0, wr, wg, wb);
          }
        }
      }

      // Vertical step wall along +Y boundary
      if (iy + 1 < ny) {
        const zn = heights[row + nx + ix];
        const dz = z - zn;
        if (Math.abs(dz) > wallThresh) {
          const zLo = dz > 0 ? zn : z;
          const zHi = dz > 0 ? z : zn;
          const [wr, wg, wb] = wallColor((zLo + zHi) * 0.5);
          if (dz > 0) {
            // Faces +Y
            pushQuad(x1, y1, zLo, x0, y1, zLo, x0, y1, zHi, x1, y1, zHi, 0, 1, 0, wr, wg, wb);
          } else {
            // Faces -Y
            pushQuad(x0, y1, zLo, x1, y1, zLo, x1, y1, zHi, x0, y1, zHi, 0, -1, 0, wr, wg, wb);
          }
        }
      }
    }
  }

  // Pass 3: solid outer billet perimeter skirts
  for (let ix = 0; ix < nx; ix++) {
    const x0 = xMin + ix * dx;
    const x1 = x0 + dx;
    // South edge (y = yMin, normal -Y)
    const zS = heights[ix];
    pushQuad(x0, yMin, zMin, x1, yMin, zMin, x1, yMin, zS, x0, yMin, zS, 0, -1, 0, skirtR, skirtG, skirtB);
    // North edge (y = yMax, normal +Y)
    const zN = heights[(ny - 1) * nx + ix];
    pushQuad(x1, yMax, zMin, x0, yMax, zMin, x0, yMax, zN, x1, yMax, zN, 0, 1, 0, skirtR, skirtG, skirtB);
  }
  for (let iy = 0; iy < ny; iy++) {
    const y0 = yMin + iy * dy;
    const y1 = y0 + dy;
    // West edge (x = xMin, normal -X)
    const zW = heights[iy * nx];
    pushQuad(xMin, y1, zMin, xMin, y0, zMin, xMin, y0, zW, xMin, y1, zW, -1, 0, 0, skirtR, skirtG, skirtB);
    // East edge (x = xMax, normal +X)
    const zE = heights[iy * nx + (nx - 1)];
    pushQuad(xMax, y0, zMin, xMax, y1, zMin, xMax, y1, zE, xMax, y0, zE, 1, 0, 0, skirtR, skirtG, skirtB);
  }

  // Bottom base face (z = zMin, normal -Z)
  pushQuad(x0Safe(xMin), yMax, zMin, xMax, yMax, zMin, xMax, yMin, zMin, xMin, yMin, zMin, 0, 0, -1, 0.25, 0.30, 0.36);

  return {
    data: ptr === buf.length ? buf : buf.subarray(0, ptr),
    vertexCount: ptr / 9,
  };
}

function x0Safe(v) { return v; }

/**
 * Append a watertight solid 3D box (6 outward-facing CCW quads, 36 verts × 9 floats)
 * into `verts` for hardware depth-buffered WebGL rendering of vise jaws & strap clamps.
 */
function appendSolidBox3D(verts, x0, x1, y0, y1, z0, z1, r, g, b) {
  const pushTri = (ax, ay, az, bx, by, bz, cx, cy, cz, nx, ny, nz) => {
    verts.push(
      ax, ay, az, nx, ny, nz, r, g, b,
      bx, by, bz, nx, ny, nz, r, g, b,
      cx, cy, cz, nx, ny, nz, r, g, b
    );
  };
  const pushQuad = (ax, ay, az, bx, by, bz, cx, cy, cz, dx, dy, dz, nx, ny, nz) => {
    pushTri(ax, ay, az, bx, by, bz, cx, cy, cz, nx, ny, nz);
    pushTri(ax, ay, az, cx, cy, cz, dx, dy, dz, nx, ny, nz);
  };
  // +Z top
  pushQuad(x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1, 0, 0, 1);
  // -Z bottom
  pushQuad(x0, y1, z0, x1, y1, z0, x1, y0, z0, x0, y0, z0, 0, 0, -1);
  // +X east
  pushQuad(x1, y0, z0, x1, y1, z0, x1, y1, z1, x1, y0, z1, 1, 0, 0);
  // -X west
  pushQuad(x0, y1, z0, x0, y0, z0, x0, y0, z1, x0, y1, z1, -1, 0, 0);
  // +Y north
  pushQuad(x1, y1, z0, x0, y1, z0, x0, y1, z1, x1, y1, z1, 0, 1, 0);
  // -Y south
  pushQuad(x0, y0, z0, x1, y0, z0, x1, y0, z1, x0, y0, z1, 0, -1, 0);
}

/**
 * Build WebGL vertex buffer for opaque depth-buffered 3D workholding solids:
 * vise jaws (offset 0.05mm outward from stock skirt to prevent Z-fighting) and
 * active (non-released) strap clamps.
 */
function buildFixtureSolidMesh(M, fullCount) {
  const verts = [];
  const [xMin, yMin, zMin] = M.stock_min;
  const [xMax, yMax, zMax] = M.stock_max;

  // Vise jaws (matte dark-bronze / anodized industrial orange-steel)
  if (M.jaw_top_z_mm != null && M.workholding_type === 'vise') {
    const jz = M.jaw_top_z_mm;
    const pad = 10.0;
    const gap = 0.05; // eliminates Z-fighting against the stock perimeter skirt
    const vr = 0.76, vg = 0.42, vb = 0.16;
    if (jz > zMin - 5.9) {
      // Rear (+Y) vise jaw
      appendSolidBox3D(verts, xMin - 4, xMax + 4, yMax + gap, yMax + gap + pad, zMin - 6, jz, vr, vg, vb);
      // Front (-Y) vise jaw
      appendSolidBox3D(verts, xMin - 4, xMax + 4, yMin - gap - pad, yMin - gap, zMin - 6, jz, vr, vg, vb);
    }
  }

  // Active strap clamps (omitted once released at clamp_swap M00)
  if (Array.isArray(M.clamps)) {
    const cr = 0.84, cg = 0.46, cb = 0.14;
    for (const cl of M.clamps) {
      const released = cl.released_at_segment != null && fullCount >= cl.released_at_segment;
      if (released) continue;
      const zBot = cl.z_top > zMax + 0.25 ? zMax + 0.05 : zMax - 1.0;
      const zTop = Math.max(zBot + 0.5, cl.z_top);
      appendSolidBox3D(verts, cl.x_min, cl.x_max, cl.y_min, cl.y_max, zBot, zTop, cr, cg, cb);
    }
  }

  return {
    data: new Float32Array(verts),
    vertexCount: verts.length / 9,
  };
}

export class ClearNCVisualizer {
  constructor(hostEl, options = {}) {
    this.hostEl = hostEl;
    this.onStepActive = options.onStepActive || (() => {});
    this.onCollisionClick = options.onCollisionClick || (() => {});
    this.onResolutionChange = options.onResolutionChange || (() => {});

    this.simulation = null;
    this.theme = options.theme || 'dark';
    this.resolution = options.resolution || 'high';
    this.renderMode = 'cad'; // 'cad' | 'voxel_high' | 'voxel_ultra'
    this.latheView = '2d';   // '2d' | '3d'
    this.setupIdx = 0;

    // Playback state
    this.playing = false;
    this.speed = 1;
    this.playPos = 0;
    this._rafId = null;
    this._lastTs = 0;
    this._pulsePhase = 0;
    this._lastNotifiedStepKey = null;

    // Display toggles
    this.showToolpaths = true;
    this.showRapids = true;
    this.showStockGhost = true;
    this.autoPause = true;
    this.focusedCollision = null;
    this._confirmedCheckpoints = new Set();
    this._activeCheckpointSegIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._pendingNextSetupIdx = -1;

    // Camera state (3D Mill)
    this.yaw = -0.66;
    this.pitch = 0.58;
    this.millZoom = 1.0;
    this.millPanX = 0;
    this.millPanY = 0;

    // Camera state (2D Lathe)
    this.latheZoom = 1.0;
    this.lathePanX = 0;
    this.lathePanY = 0;

    // Pointer state
    this._dragging = false;
    this._dragMode = 'orbit';
    this._dragLastX = 0;
    this._dragLastY = 0;
    this._hitCrashBoxes = [];

    // Decoded height-grid cache per simulation & progressive carve cache
    this._decodedMillCache = new WeakMap();
    this._carveCacheKey = '';
    this._carveCacheData = null;

    // WebGL state
    this.gl = null;
    this._glProg = null;
    this._glLineProg = null;
    this._glVbo = null;
    this._glEdgeVbo = null;
    this._glFixtureVbo = null;
    this._glFixtureEdgeVbo = null;
    this._glLoc = null;
    this._glLineLoc = null;
    this._glVertexCount = 0;
    this._glEdgeCount = 0;
    this._glMeshKey = '';
    this._glFixtureVertexCount = 0;
    this._glFixtureEdgeCount = 0;
    this._glFixtureKey = '';

    this._buildDom();
    this._initWebGL();
    this._bindEvents();
    this._startPulseLoop();
  }

  _buildDom() {
    this.hostEl.innerHTML = `
      <div class="viz-root">
        <div class="viz-topbar">
          <div class="viz-topbar-group" data-el="viz-setups"></div>
          <div class="viz-topbar-group" data-el="viz-cameras">
            <button type="button" class="viz-btn" data-cam="iso" title="Isometric 3D view">Iso</button>
            <button type="button" class="viz-btn" data-cam="top" title="Top-down XY view">Top</button>
            <button type="button" class="viz-btn" data-cam="front" title="Front XZ view">Front</button>
            <button type="button" class="viz-btn" data-cam="fit" title="Reset camera">Reset</button>
          </div>
          <div class="viz-topbar-group">
            <select class="viz-select" data-el="render-mode" aria-label="3-Axis Render Mode" title="CAD B-Rep Solid or Voxel Height-Map">
              <option value="cad" selected>CAD Solid</option>
              <option value="voxel_high">Voxel: High</option>
              <option value="voxel_ultra">Voxel: Ultra</option>
            </select>
            <div class="viz-seg" data-el="lathe-view" role="group" aria-label="Lathe View Mode" style="display:none;">
              <button type="button" class="viz-btn active" data-lview="2d">2D Section</button>
              <button type="button" class="viz-btn" data-lview="3d">3D Cutaway</button>
            </div>
            <button type="button" class="viz-btn active" data-toggle="toolpaths" title="Show or hide toolpath lines to inspect the pure machined solid">Toolpaths</button>
            <button type="button" class="viz-btn active" data-toggle="rapids" title="Toggle amber rapid moves">Rapids</button>
            <button type="button" class="viz-btn active" data-toggle="stock" title="Toggle raw stock wireframe">Stock</button>
            <button type="button" class="viz-btn active" data-toggle="autopause" title="Automatically pause playback at M00 operator checkpoints">Auto-Pause</button>
          </div>
        </div>

        <div class="viz-stage">
          <canvas class="viz-webgl"></canvas>
          <canvas class="viz-canvas"></canvas>

          <div class="viz-hud viz-hud-tl" data-el="hud-tl">
            <div class="viz-hud-step" data-el="hud-step">No simulation loaded</div>
            <div class="viz-hud-sub" data-el="hud-sub">Compile a ClearNC program to preview stock &amp; toolpath</div>
            <div class="viz-hud-coords" data-el="hud-coords"></div>
          </div>

          <button type="button" class="viz-crash-pill" data-el="crash-pill" style="display:none;"></button>

          <div class="viz-handoff-card" data-el="handoff-card" style="display:none;">
            <button type="button" class="viz-handoff-hdr" data-el="handoff-hdr">
              <span data-el="handoff-title">DATUM PICKUP</span>
              <span data-el="handoff-caret">&#9662;</span>
            </button>
            <div class="viz-handoff-body" data-el="handoff-body"></div>
          </div>

          <div class="viz-cp-panel" data-el="cp-panel" style="display:none;">
            <div class="viz-cp-hdr">
              <span class="viz-cp-badge" data-el="cp-badge">M00 · CHECKPOINT</span>
              <button type="button" class="viz-cp-dismiss" data-el="cp-dismiss" title="Hide panel">✕</button>
            </div>
            <div class="viz-cp-title" data-el="cp-title"></div>
            <ul class="viz-cp-list" data-el="cp-list"></ul>
            <div class="viz-cp-footer">
              <span class="viz-hud-sub" data-el="cp-status">Operator action required</span>
              <button type="button" class="viz-cp-confirm-btn" data-el="cp-confirm">&#10003; Confirm &amp; Resume Play</button>
            </div>
          </div>

          <div class="viz-hud viz-hud-bl">
            <span class="viz-leg"><i style="background:#22c55e"></i>Cut</span>
            <span class="viz-leg"><i style="background:#f59e0b"></i>Rapid</span>
            <span class="viz-leg"><i style="background:#38bdf8"></i>Cycle</span>
            <span class="viz-leg"><i style="background:#e879f9"></i>Probe</span>
            <span class="viz-leg"><i style="background:#fb923c"></i>Clamp/Jaw</span>
            <span class="viz-leg"><i style="background:#ef4444"></i>Crash</span>
          </div>

          <div class="viz-hud viz-hud-br" data-el="hud-hint">Drag to orbit &middot; Scroll to zoom</div>
        </div>

        <div class="viz-controls">
          <div class="viz-ctrl-row">
            <button type="button" class="viz-btn viz-play-btn" data-action="play" title="Play / Pause simulation">&#9654; Play</button>
            <button type="button" class="viz-btn" data-action="prev-step" title="Previous step">&laquo; Step</button>
            <button type="button" class="viz-btn" data-action="next-step" title="Next step">Step &raquo;</button>
            <select class="viz-select" data-el="speed" title="Playback speed">
              <option value="0.5">0.5x</option>
              <option value="1" selected>1x</option>
              <option value="2">2x</option>
              <option value="4">4x</option>
            </select>
            <div class="viz-scrubber-wrap">
              <input type="range" class="viz-scrubber" data-el="scrubber" min="0" max="100" step="1" value="100" aria-label="Toolpath playback position" />
              <div class="viz-scrubber-marks" data-el="scrubber-marks"></div>
            </div>
            <span class="viz-move-counter" data-el="move-counter">0 / 0</span>
          </div>
        </div>
      </div>
    `;

    const q = (s) => this.hostEl.querySelector(s);
    this.setupsEl = q('[data-el="viz-setups"]');
    this.camerasEl = q('[data-el="viz-cameras"]');
    this.renderModeEl = q('[data-el="render-mode"]');
    this.latheViewEl = q('[data-el="lathe-view"]');
    this.stageEl = q('.viz-stage');
    this.glCanvas = q('.viz-webgl');
    this.canvas = q('.viz-canvas');
    this.ctx = this.canvas.getContext('2d');
    this.hudStepEl = q('[data-el="hud-step"]');
    this.hudSubEl = q('[data-el="hud-sub"]');
    this.hudCoordsEl = q('[data-el="hud-coords"]');
    this.hudHintEl = q('[data-el="hud-hint"]');
    this.crashPillEl = q('[data-el="crash-pill"]');
    this.handoffCardEl = q('[data-el="handoff-card"]');
    this.handoffHdrEl = q('[data-el="handoff-hdr"]');
    this.handoffTitleEl = q('[data-el="handoff-title"]');
    this.handoffCaretEl = q('[data-el="handoff-caret"]');
    this.handoffBodyEl = q('[data-el="handoff-body"]');
    this.cpPanelEl = q('[data-el="cp-panel"]');
    this.cpBadgeEl = q('[data-el="cp-badge"]');
    this.cpTitleEl = q('[data-el="cp-title"]');
    this.cpListEl = q('[data-el="cp-list"]');
    this.cpStatusEl = q('[data-el="cp-status"]');
    this.cpConfirmBtnEl = q('[data-el="cp-confirm"]');
    this.cpDismissBtnEl = q('[data-el="cp-dismiss"]');
    this.playBtnEl = q('[data-action="play"]');
    this.speedEl = q('[data-el="speed"]');
    this.scrubberEl = q('[data-el="scrubber"]');
    this.scrubberMarksEl = q('[data-el="scrubber-marks"]');
    this.moveCounterEl = q('[data-el="move-counter"]');

    this._resizeObserver = new ResizeObserver(() => this.resize());
    this._resizeObserver.observe(this.stageEl);
  }

  _initWebGL() {
    try {
      const attrs = { antialias: true, alpha: true, depth: true, preserveDrawingBuffer: true };
      const gl =
        this.glCanvas.getContext('webgl', attrs) ||
        this.glCanvas.getContext('experimental-webgl', attrs);
      if (!gl) return;

      const compileShader = (type, src) => {
        const sh = gl.createShader(type);
        gl.shaderSource(sh, src);
        gl.compileShader(sh);
        if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
          gl.deleteShader(sh);
          return null;
        }
        return sh;
      };

      const vs = compileShader(gl.VERTEX_SHADER, VERT_SRC);
      const fs = compileShader(gl.FRAGMENT_SHADER, FRAG_SRC);
      if (!vs || !fs) return;

      const prog = gl.createProgram();
      gl.attachShader(prog, vs);
      gl.attachShader(prog, fs);
      gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
        gl.deleteProgram(prog);
        return;
      }

      const lvs = compileShader(gl.VERTEX_SHADER, LINE_VERT_SRC);
      const lfs = compileShader(gl.FRAGMENT_SHADER, LINE_FRAG_SRC);
      let lineProg = null;
      if (lvs && lfs) {
        lineProg = gl.createProgram();
        gl.attachShader(lineProg, lvs);
        gl.attachShader(lineProg, lfs);
        gl.linkProgram(lineProg);
        if (!gl.getProgramParameter(lineProg, gl.LINK_STATUS)) {
          gl.deleteProgram(lineProg);
          lineProg = null;
        }
      }

      this.gl = gl;
      this._glProg = prog;
      this._glLineProg = lineProg;
      this._glVbo = gl.createBuffer();
      this._glEdgeVbo = gl.createBuffer();
      this._glFixtureVbo = gl.createBuffer();
      this._glFixtureEdgeVbo = gl.createBuffer();
      this._glLoc = {
        aPos: gl.getAttribLocation(prog, 'aPos'),
        aNorm: gl.getAttribLocation(prog, 'aNorm'),
        aColor: gl.getAttribLocation(prog, 'aColor'),
        uCenter: gl.getUniformLocation(prog, 'uCenter'),
        uYaw: gl.getUniformLocation(prog, 'uYaw'),
        uPitch: gl.getUniformLocation(prog, 'uPitch'),
        uViewport: gl.getUniformLocation(prog, 'uViewport'),
        uScaleSpan: gl.getUniformLocation(prog, 'uScaleSpan'),
      };
      if (lineProg) {
        this._glLineLoc = {
          aPos: gl.getAttribLocation(lineProg, 'aPos'),
          aColor: gl.getAttribLocation(lineProg, 'aColor'),
          uCenter: gl.getUniformLocation(lineProg, 'uCenter'),
          uYaw: gl.getUniformLocation(lineProg, 'uYaw'),
          uPitch: gl.getUniformLocation(lineProg, 'uPitch'),
          uViewport: gl.getUniformLocation(lineProg, 'uViewport'),
          uScaleSpan: gl.getUniformLocation(lineProg, 'uScaleSpan'),
        };
      }
    } catch (_e) {
      this.gl = null;
    }
  }

  _bindEvents() {
    this.playBtnEl.addEventListener('click', () => this.togglePlay());
    this.hostEl.querySelector('[data-action="prev-step"]').addEventListener('click', () => this.stepBy(-1));
    this.hostEl.querySelector('[data-action="next-step"]').addEventListener('click', () => this.stepBy(1));

    this.speedEl.addEventListener('change', () => {
      this.speed = Number(this.speedEl.value) || 1;
    });

    this.renderModeEl.addEventListener('change', () => {
      const mode = this.renderModeEl.value || 'cad';
      this.renderMode = mode;
      this._glMeshKey = '';
      if (mode === 'voxel_ultra' && this.resolution !== 'ultra') {
        this.resolution = 'ultra';
        this.onResolutionChange('ultra');
      } else if (mode === 'voxel_high' && this.resolution !== 'high') {
        this.resolution = 'high';
        this.onResolutionChange('high');
      } else {
        this._updateChrome();
        this.render();
      }
    });

    this.latheViewEl.querySelectorAll('[data-lview]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const next = btn.dataset.lview === '3d' ? '3d' : '2d';
        if (next === this.latheView) return;
        this.latheView = next;
        this._glMeshKey = '';
        this.latheViewEl.querySelectorAll('[data-lview]').forEach((b) => {
          b.classList.toggle('active', b.dataset.lview === this.latheView);
        });
        if (next === '3d') {
          this.setCameraPreset('iso', { silent: true });
        }
        this._updateChrome();
        this.render();
      });
    });

    this.scrubberEl.addEventListener('input', () => {
      this.pause();
      this.playPos = Number(this.scrubberEl.value) || 0;
      if (this.playPos <= 0.01) {
        this._confirmedCheckpoints.clear();
      }
      this._pendingNextSetupIdx = -1;
      this._dismissedCheckpointSegIdx = -1;
      this._syncCheckpointPanel();
      this._notifyCurrentStep();
      this.render();
    });

    this.camerasEl.querySelectorAll('[data-cam]').forEach((btn) => {
      btn.addEventListener('click', () => this.setCameraPreset(btn.dataset.cam));
    });

    this.hostEl.querySelectorAll('[data-toggle]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.toggle;
        if (key === 'toolpaths') {
          this.showToolpaths = !this.showToolpaths;
          btn.classList.toggle('active', this.showToolpaths);
        } else if (key === 'rapids') {
          this.showRapids = !this.showRapids;
          btn.classList.toggle('active', this.showRapids);
        } else if (key === 'stock') {
          this.showStockGhost = !this.showStockGhost;
          btn.classList.toggle('active', this.showStockGhost);
        } else if (key === 'autopause') {
          this.autoPause = !this.autoPause;
          btn.classList.toggle('active', this.autoPause);
        }
        this.render();
      });
    });

    this.cpConfirmBtnEl?.addEventListener('click', () => this._confirmActiveCheckpoint());
    this.cpDismissBtnEl?.addEventListener('click', () => {
      this._pendingNextSetupIdx = -1;
      this._dismissedCheckpointSegIdx = this._activeCheckpointSegIdx;
      if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';
    });

    this.crashPillEl.addEventListener('click', () => {
      const colls = this.simulation?.collisions || [];
      if (colls.length === 0) return;
      const curIdx = this.focusedCollision
        ? colls.findIndex((c) => c === this.focusedCollision)
        : -1;
      const next = colls[(curIdx + 1) % colls.length];
      this.jumpToCollision(next);
      this.onCollisionClick(next);
    });

    this.handoffHdrEl.addEventListener('click', () => {
      const collapsed = this.handoffCardEl.classList.toggle('collapsed');
      this.handoffCaretEl.innerHTML = collapsed ? '&#9656;' : '&#9662;';
    });

    // Pointer interaction on top overlay canvas
    this.canvas.addEventListener('mousedown', (e) => {
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      for (const hit of this._hitCrashBoxes) {
        if (Math.hypot(mx - hit.x, my - hit.y) <= hit.r + 6) {
          this.jumpToCollision(hit.collision);
          this.onCollisionClick(hit.collision);
          return;
        }
      }
      this._dragging = true;
      const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
      this._dragMode = (e.button === 2 || e.shiftKey || is2DLathe) ? 'pan' : 'orbit';
      this._dragLastX = e.clientX;
      this._dragLastY = e.clientY;
    });

    this.canvas.addEventListener('contextmenu', (e) => e.preventDefault());

    window.addEventListener('mousemove', (e) => {
      if (!this._dragging) return;
      const dx = e.clientX - this._dragLastX;
      const dy = e.clientY - this._dragLastY;
      this._dragLastX = e.clientX;
      this._dragLastY = e.clientY;

      const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
      if (is2DLathe) {
        this.lathePanX += dx;
        this.lathePanY += dy;
      } else if (this._dragMode === 'pan') {
        this.millPanX += dx;
        this.millPanY += dy;
      } else {
        this.yaw += dx * 0.008;
        this.pitch = clamp(this.pitch + dy * 0.008, -1.54, 1.54);
      }
      this.render();
    });

    window.addEventListener('mouseup', () => {
      this._dragging = false;
    });

    this.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      const factor = e.deltaY < 0 ? 1.12 : 0.89;
      const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
      if (is2DLathe) {
        this.latheZoom = clamp(this.latheZoom * factor, 0.35, 8.0);
      } else {
        this.millZoom = clamp(this.millZoom * factor, 0.35, 6.0);
      }
      this.render();
    }, { passive: false });
  }

  setTheme(theme) {
    this.theme = theme === 'light' ? 'light' : 'dark';
    this._glMeshKey = '';
    this._glFixtureKey = '';
    this.render();
  }

  setResolution(res) {
    if (res && ['standard', 'high', 'ultra'].includes(res)) {
      this.resolution = res;
    }
  }

  setSimulation(sim, { preservePosition = false } = {}) {
    const prevFlavor = this.simulation?.flavor;
    this.simulation = sim || null;
    this._carveCacheKey = '';
    this._carveCacheData = null;
    this._glMeshKey = '';
    this._glFixtureKey = '';
    this.focusedCollision = null;
    if (!preservePosition) {
      this._confirmedCheckpoints.clear();
      this._activeCheckpointSegIdx = -1;
      this._dismissedCheckpointSegIdx = -1;
      this._pendingNextSetupIdx = -1;
    }

    if (!this.simulation || !Array.isArray(this.simulation.setups) || this.simulation.setups.length === 0) {
      this.pause();
      this.setupIdx = 0;
      this.playPos = 0;
      this._updateChrome();
      this.render();
      return;
    }

    if (this.setupIdx >= this.simulation.setups.length) {
      this.setupIdx = 0;
    }
    if (prevFlavor !== this.simulation.flavor) {
      this.setCameraPreset('iso', { silent: true });
    }

    const setup = this._activeSetup();
    const total = setup?.segments?.length || 0;
    const activeRes = setup?.mill?.resolution || setup?.lathe?.resolution;
    if (activeRes) this.setResolution(activeRes);

    const colls = this.simulation.collisions || [];
    if (colls.length > 0 && !preservePosition) {
      this.pause();
      this.jumpToCollision(colls[0], { silent: true });
    } else if (!preservePosition) {
      this.pause();
      this.playPos = total;
    } else {
      this.playPos = clamp(this.playPos, 0, total);
    }

    this._updateChrome();
    this.resize();
  }

  setCameraPreset(preset, { silent = false } = {}) {
    const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
    if (is2DLathe) {
      this.latheZoom = 1.0;
      this.lathePanX = 0;
      this.lathePanY = 0;
    } else {
      if (preset === 'top') {
        this.yaw = 0;
        this.pitch = 1.54;
      } else if (preset === 'front') {
        this.yaw = 0;
        this.pitch = 0.06;
      } else {
        this.yaw = -0.66;
        this.pitch = 0.58;
      }
      this.millZoom = 1.0;
      this.millPanX = 0;
      this.millPanY = 0;
    }
    if (!silent) this.render();
  }

  selectSetup(setupNumber) {
    if (!this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === setupNumber);
    if (idx === -1) return;
    this.setupIdx = idx;
    this._carveCacheKey = '';
    this._glMeshKey = '';
    this._glFixtureKey = '';
    this._confirmedCheckpoints.clear();
    this._activeCheckpointSegIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._pendingNextSetupIdx = -1;
    const total = this._activeSetup()?.segments?.length || 0;
    this.playPos = total;
    this._updateChrome();
    this.render();
  }

  jumpToStep(setupNumber, stepNumber) {
    if (!this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === setupNumber);
    if (idx !== -1 && idx !== this.setupIdx) {
      this.setupIdx = idx;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
      this._confirmedCheckpoints.clear();
    }
    const setup = this._activeSetup();
    if (!setup) return;

    this.pause();
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    const segs = setup.segments || [];
    let lastSegIdx = -1;
    for (let i = 0; i < segs.length; i++) {
      if (segs[i].step_index === stepNumber) lastSegIdx = i;
    }
    this.playPos = lastSegIdx >= 0 ? lastSegIdx + 1 : segs.length;
    this._updateChrome();
    this.render();
  }

  jumpToCollision(collision, { silent = false } = {}) {
    if (!collision || !this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === collision.setup_index);
    if (idx !== -1) {
      this.setupIdx = idx;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
    }
    this.pause();
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this.focusedCollision = collision;
    const total = this._activeSetup()?.segments?.length || 0;
    const target = typeof collision.move_index === 'number' ? collision.move_index + 1 : total;
    this.playPos = clamp(target, 0, total);
    this._updateChrome();
    this.render();
    if (!silent) this._notifyCurrentStep();
  }

  togglePlay() {
    if (this.playing) {
      this.pause();
    } else {
      const setups = this.simulation?.setups || [];
      if (setups.length === 0) return;

      // Pressing Play while stopped on an inter-setup Cycle Start or segment checkpoint confirms & resumes
      if (this._pendingNextSetupIdx >= 0 || this._activeCheckpointSegIdx >= 0) {
        this._confirmActiveCheckpoint();
        return;
      }

      const total = this._activeSetup()?.segments?.length || 0;
      if (total === 0) return;
      if (this.playPos >= total - 0.01) {
        const atLastSetup = this.setupIdx >= setups.length - 1;
        if (atLastSetup && setups.length > 1) {
          this.setupIdx = 0;
          this._carveCacheKey = '';
          this._glMeshKey = '';
          this._glFixtureKey = '';
        }
        this.playPos = 0;
        this._confirmedCheckpoints.clear();
        this._activeCheckpointSegIdx = -1;
        this._dismissedCheckpointSegIdx = -1;
        this._pendingNextSetupIdx = -1;
        this._updateChrome();
      }
      if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';
      this.playing = true;
      this._lastTs = performance.now();
      this.playBtnEl.innerHTML = '&#10074;&#10074; Pause';
      this.playBtnEl.classList.add('active');
    }
  }

  _confirmActiveCheckpoint() {
    // 1. Inter-setup transition confirmation (Op N complete -> Cycle Start Op N+1)
    if (this._pendingNextSetupIdx >= 0 && this.simulation?.setups?.[this._pendingNextSetupIdx]) {
      this.setupIdx = this._pendingNextSetupIdx;
      this._pendingNextSetupIdx = -1;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
      this._confirmedCheckpoints.clear();
      this._activeCheckpointSegIdx = -1;
      this._dismissedCheckpointSegIdx = -1;
      this.playPos = 0;
      if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';
      this._updateChrome();
      const nextTotal = this._activeSetup()?.segments?.length || 0;
      if (nextTotal > 0) {
        this.playing = true;
        this._lastTs = performance.now();
        this.playBtnEl.innerHTML = '&#10074;&#10074; Pause';
        this.playBtnEl.classList.add('active');
      }
      this._notifyCurrentStep();
      this.render();
      return;
    }

    // 2. Intra-setup checkpoint confirmation (reclamp / locate_datum / guided_capture / clamp_swap)
    const setup = this._activeSetup();
    const segs = setup?.segments || [];
    const total = segs.length;
    if (total === 0) return;

    const idx = this._activeCheckpointSegIdx >= 0
      ? this._activeCheckpointSegIdx
      : clamp(Math.ceil(this.playPos) - 1, 0, total - 1);
    if (segs[idx]?.checkpoint) {
      this._confirmedCheckpoints.add(`${this.setupIdx}:${idx}`);
    }
    this._activeCheckpointSegIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';

    // Advance past this checkpoint segment so fixture/datum changes apply RIGHT on click!
    if (this.playPos < idx + 1) {
      this.playPos = Math.min(total, idx + 1);
    }

    // Force immediate 3D fixture & solid refresh (jaws snap closed, clamps vanish, datum markers light up)
    this._glFixtureKey = '';
    this._glMeshKey = '';

    if (this.playPos < total - 0.01) {
      this.playing = true;
      this._lastTs = performance.now();
      this.playBtnEl.innerHTML = '&#10074;&#10074; Pause';
      this.playBtnEl.classList.add('active');
    }
    this.scrubberEl.value = String(Math.floor(this.playPos));
    this._notifyCurrentStep();
    this.render();
  }

  _effectiveFixtureCount(setup, fullCount) {
    const segs = setup?.segments || [];
    const idx = Math.floor(this.playPos);
    if (
      idx >= 0 &&
      idx < segs.length &&
      fullCount === idx &&
      segs[idx]?.checkpoint &&
      !this._confirmedCheckpoints.has(`${this.setupIdx}:${idx}`)
    ) {
      return idx - 1;
    }
    return fullCount;
  }

  _syncCheckpointPanel() {
    if (!this.cpPanelEl) return;
    const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');

    // 1. Setup Transition / Cycle Start Panel between consecutive setups
    if (this._pendingNextSetupIdx >= 0) {
      const setups = this.simulation?.setups || [];
      const curSetup = this._activeSetup();
      const nextSetup = setups[this._pendingNextSetupIdx];
      if (curSetup && nextSetup) {
        const curWO = curSetup.mill?.work_offset || curSetup.mill?.handoff?.work_offset || `G5${3 + curSetup.setup_index}`;
        const nextWO = nextSetup.mill?.work_offset || nextSetup.mill?.handoff?.work_offset || `G5${3 + nextSetup.setup_index}`;
        const woSuffix = curWO && nextWO ? ` · ${curWO} → ${nextWO}` : '';

        const whType = nextSetup.mill?.workholding_type || '';
        const whNames = {
          vise: 'hard vise jaws & parallels',
          soft_jaws: 'milled stepped soft jaws',
          strap_clamps: 'table strap clamps',
          toe_clamps: 'low-profile end toe clamps',
          dowel_subplate: 'dowel-pin grid fixture subplate',
        };
        const whLabel = whNames[whType] || (whType ? whType.replace(/_/g, ' ') : `Op ${nextSetup.setup_index} workholding`);
        const flipInstruction = nextSetup.mill?.handoff?.flip_note
          || `Flip and seat workpiece in ${whLabel} for Op ${nextSetup.setup_index}`;

        const items = [
          `Unclamp finished Op ${curSetup.setup_index} part and clear chips`,
          flipInstruction,
          `Confirm work offset (${nextWO}) and clear work zone`,
          `Press Cycle Start to begin Op ${nextSetup.setup_index}`,
        ];

        this._activeCheckpointSegIdx = -1;
        this.cpBadgeEl.textContent = `OP ${curSetup.setup_index} COMPLETE → OP ${nextSetup.setup_index} CYCLE START${woSuffix}`;
        this.cpTitleEl.textContent = `Setup ${nextSetup.setup_index}: ${nextSetup.title || `Op ${nextSetup.setup_index}`}`;
        this.cpListEl.innerHTML = items
          .map((line) => (
            `<li><label class="viz-cp-item"><input type="checkbox" checked /><span>${esc(String(line).replace(/^\d+\.\s*/, ''))}</span></label></li>`
          ))
          .join('');
        this.cpPanelEl.classList.add('is-confirmed');
        this.cpPanelEl.classList.remove('is-guided-capture');
        this.cpPanelEl.classList.remove('is-operator-seed');
        this.cpStatusEl.textContent = `Ready for Op ${nextSetup.setup_index} Cycle Start`;
        this.cpConfirmBtnEl.innerHTML = `&#9654; Confirm Flip &amp; Cycle Start (Op ${nextSetup.setup_index})`;
        this.cpPanelEl.style.display = 'flex';
        return;
      }
      this._pendingNextSetupIdx = -1;
    }

    // 2. Segment M00 / #3006 Checkpoint Panel
    const setup = this._activeSetup();
    const segs = setup?.segments || [];
    if (!setup || segs.length === 0 || this.playPos <= 0) {
      this.cpPanelEl.style.display = 'none';
      this._activeCheckpointSegIdx = -1;
      return;
    }

    const idx = clamp(Math.ceil(this.playPos) - 1, 0, segs.length - 1);
    const seg = segs[idx];
    const cp = seg?.checkpoint || null;
    if (!cp || idx === this._dismissedCheckpointSegIdx) {
      this.cpPanelEl.style.display = 'none';
      this._activeCheckpointSegIdx = -1;
      return;
    }

    this._activeCheckpointSegIdx = idx;
    const key = `${this.setupIdx}:${idx}`;
    const isConfirmed = this._confirmedCheckpoints.has(key);
    const isGuidedCapture = cp.kind === 'guided_capture';
    const isOperatorSeed = cp.kind === 'operator_seed';
    const kindLabel = String(cp.kind || 'checkpoint').replace(/_/g, ' ').toUpperCase();
    const woLabel = cp.work_offset ? ` · ${cp.work_offset}` : '';

    this.cpBadgeEl.textContent = isOperatorSeed
      ? `SEED · JOG OVER FIRST FEATURE${woLabel}`
      : isGuidedCapture
        ? `#3006 · GUIDED MACRO CAPTURE${cp.work_offset ? ` → ${cp.work_offset}` : ''}`
        : `M00 · ${kindLabel}${woLabel}`;
    this.cpTitleEl.textContent = cp.title || seg.step_title || (
      isOperatorSeed
        ? 'Seed Probe Over First Feature'
        : isGuidedCapture
          ? 'Guided Position Capture'
          : 'Operator Checkpoint'
    );

    const items = Array.isArray(cp.checklist) && cp.checklist.length > 0
      ? cp.checklist
      : [cp.action || (
        isOperatorSeed
          ? 'Jog touch probe roughly over the first reference feature (±2mm) and press Cycle Start.'
          : isGuidedCapture
            ? 'Jog spindle/indicator to reference feature and press Cycle Start to capture #5021-#5023 -> G10 L2.'
            : 'Verify workholding and part datum before resuming.'
      )];
    this.cpListEl.innerHTML = items
      .map((line) => (
        `<li><label class="viz-cp-item"><input type="checkbox" checked /><span>${esc(String(line).replace(/^\d+\.\s*/, ''))}</span></label></li>`
      ))
      .join('');

    this.cpPanelEl.classList.toggle('is-confirmed', isConfirmed);
    this.cpPanelEl.classList.toggle('is-guided-capture', isGuidedCapture);
    this.cpPanelEl.classList.toggle('is-operator-seed', isOperatorSeed);
    this.cpStatusEl.textContent = isConfirmed
      ? 'Confirmed — ready to continue'
      : isOperatorSeed
        ? 'Paused at SEED · Position probe over first feature'
        : isGuidedCapture
          ? 'Paused at #3006 · Jog & capture machine position'
          : 'Paused at M00 · Operator action required';
    const defaultLabel = isOperatorSeed
      ? 'Seed Positioned & Run Probe'
      : isGuidedCapture
        ? (cp.work_offset ? `Capture Position & Store ${cp.work_offset}` : 'Capture Position & Resume')
        : 'Confirm & Resume Play';
    const btnText = isConfirmed ? 'Resume Play' : (cp.confirm_label || defaultLabel);
    this.cpConfirmBtnEl.innerHTML = isConfirmed
      ? `&#9654; ${esc(btnText)}`
      : `&#10003; ${esc(btnText)}`;
    this.cpPanelEl.style.display = 'flex';
  }

  pause() {
    this.playing = false;
    this.playBtnEl.innerHTML = '&#9654; Play';
    this.playBtnEl.classList.remove('active');
  }

  stepBy(delta) {
    const setup = this._activeSetup();
    if (!setup || !setup.segments?.length) return;
    this.pause();
    const segs = setup.segments;
    const stepEnds = [0];
    let curStep = segs[0].step_index;
    for (let i = 0; i < segs.length; i++) {
      if (segs[i].step_index !== curStep) {
        stepEnds.push(i);
        curStep = segs[i].step_index;
      }
    }
    stepEnds.push(segs.length);

    const cur = Math.round(this.playPos);
    if (delta > 0) {
      const nxt = stepEnds.find((p) => p > cur);
      this.playPos = nxt !== undefined ? nxt : segs.length;
    } else {
      const prevs = stepEnds.filter((p) => p < cur);
      this.playPos = prevs.length > 0 ? prevs[prevs.length - 1] : 0;
    }
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._updateChrome();
    this._notifyCurrentStep();
    this.render();
  }

  resize() {
    const rect = this.stageEl.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const pw = Math.round(rect.width * dpr);
    const ph = Math.round(rect.height * dpr);

    this.canvas.width = pw;
    this.canvas.height = ph;
    this.canvas.style.width = `${rect.width}px`;
    this.canvas.style.height = `${rect.height}px`;
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    this.glCanvas.width = pw;
    this.glCanvas.height = ph;
    this.glCanvas.style.width = `${rect.width}px`;
    this.glCanvas.style.height = `${rect.height}px`;
    if (this.gl) {
      this.gl.viewport(0, 0, pw, ph);
    }

    this.render();
  }

  _startPulseLoop() {
    const tick = (ts) => {
      const dt = this._lastTs ? Math.min(0.1, (ts - this._lastTs) / 1000) : 0.016;
      this._lastTs = ts;
      this._pulsePhase = (this._pulsePhase + dt * 4.5) % (Math.PI * 2);

      let needsDraw = false;
      if (this.playing) {
        const setup = this._activeSetup();
        const segs = setup?.segments || [];
        const total = segs.length;
        if (total > 0) {
          const prevPos = this.playPos;
          const baseRate = Math.max(6, Math.min(36, total / 8));
          const nextPos = prevPos + dt * baseRate * this.speed;

          let hitCheckpointIdx = -1;
          if (this.autoPause) {
            const startIdx = Math.max(0, Math.floor(prevPos));
            const endIdx = Math.min(total - 1, Math.floor(nextPos));
            for (let i = startIdx; i <= endIdx; i++) {
              if (segs[i]?.checkpoint && !this._confirmedCheckpoints.has(`${this.setupIdx}:${i}`)) {
                hitCheckpointIdx = i;
                break;
              }
            }
          }

          if (hitCheckpointIdx >= 0) {
            // Pause AT hitCheckpointIdx + 0.01 (floor === hitCheckpointIdx) so fixture changes stay BEFORE until confirmed!
            this.playPos = hitCheckpointIdx + 0.01;
            this.pause();
            this._dismissedCheckpointSegIdx = -1;
            this._glFixtureKey = '';
            this._syncCheckpointPanel();
          } else if (nextPos >= total) {
            const setups = this.simulation?.setups || [];
            const hasNextSetup = this.setupIdx + 1 < setups.length;
            if (hasNextSetup) {
              if (this.autoPause) {
                this.playPos = total;
                this.pause();
                this._pendingNextSetupIdx = this.setupIdx + 1;
                this._activeCheckpointSegIdx = -1;
                this._dismissedCheckpointSegIdx = -1;
                this._syncCheckpointPanel();
              } else {
                // Auto-Pause OFF: seamlessly advance to next setup and continue playing
                this.setupIdx += 1;
                this._carveCacheKey = '';
                this._glMeshKey = '';
                this._glFixtureKey = '';
                this._confirmedCheckpoints.clear();
                this._activeCheckpointSegIdx = -1;
                this._dismissedCheckpointSegIdx = -1;
                this._pendingNextSetupIdx = -1;
                this.playPos = 0;
                this._updateChrome();
              }
            } else {
              this.playPos = total;
              this.pause();
              this._pendingNextSetupIdx = -1;
              this._syncCheckpointPanel();
            }
          } else {
            this.playPos = nextPos;
            if (this._activeCheckpointSegIdx >= 0) {
              this._syncCheckpointPanel();
            }
          }
          this.scrubberEl.value = String(Math.floor(this.playPos));
          this._notifyCurrentStep();
          needsDraw = true;
        } else {
          this.pause();
        }
      }

      if (!needsDraw && this.simulation?.collision_count > 0 && this.hostEl.offsetParent !== null) {
        needsDraw = true;
      }

      if (needsDraw) this.render();
      this._rafId = requestAnimationFrame(tick);
    };
    this._rafId = requestAnimationFrame(tick);
  }

  _activeSetup() {
    return this.simulation?.setups?.[this.setupIdx] || null;
  }

  _updateChrome() {
    const sim = this.simulation;
    const setup = this._activeSetup();
    const isLathe = sim?.flavor === 'lathe';
    const is3D = !isLathe || this.latheView === '3d';

    this.camerasEl.querySelector('[data-cam="iso"]').style.display = is3D ? '' : 'none';
    this.camerasEl.querySelector('[data-cam="top"]').style.display = is3D ? '' : 'none';
    this.camerasEl.querySelector('[data-cam="front"]').style.display = is3D ? '' : 'none';
    this.renderModeEl.style.display = isLathe ? 'none' : '';
    this.latheViewEl.style.display = isLathe ? 'inline-flex' : 'none';

    const usingCad = !isLathe && this.renderMode === 'cad' && Boolean(setup?.mill?.cad);
    const glTag = is3D && this.gl ? (usingCad ? 'CAD Solid · ' : isLathe ? '3D Cutaway · ' : 'Voxel WebGL · ') : '';
    const gridTag =
      usingCad
        ? 'Exact B-Rep · '
        : !isLathe && setup?.mill
          ? `${setup.mill.nx}×${setup.mill.ny} · `
          : isLathe && setup?.lathe?.bin_size_mm
            ? `${setup.lathe.bin_size_mm}mm bins · `
            : '';
    this.hudHintEl.textContent = is3D
      ? `${glTag}${gridTag}Drag orbit · Shift+Drag pan · Scroll zoom`
      : `${gridTag}Drag pan · Scroll zoom`;

    if (sim && sim.setups && sim.setups.length > 0) {
      this.setupsEl.innerHTML = sim.setups
        .map((s, idx) => {
          const active = idx === this.setupIdx ? 'active' : '';
          return `<button type="button" class="viz-btn ${active}" data-viz-setup="${idx}">Op ${s.setup_index}</button>`;
        })
        .join('');
      this.setupsEl.querySelectorAll('[data-viz-setup]').forEach((btn) => {
        btn.addEventListener('click', () => {
          this.setupIdx = Number(btn.dataset.vizSetup);
          this._carveCacheKey = '';
          this._glMeshKey = '';
          this._glFixtureKey = '';
          this._confirmedCheckpoints.clear();
          this._activeCheckpointSegIdx = -1;
          this._dismissedCheckpointSegIdx = -1;
          this._pendingNextSetupIdx = -1;
          this.playPos = this._activeSetup()?.segments?.length || 0;
          this._updateChrome();
          this.render();
        });
      });
    } else {
      this.setupsEl.innerHTML = '';
    }

    const total = setup?.segments?.length || 0;
    this.scrubberEl.max = String(total);
    this.scrubberEl.value = String(Math.min(total, Math.floor(this.playPos)));

    if (total > 0 && setup) {
      const marks = [];
      let prevStep = null;
      for (let i = 0; i < setup.segments.length; i++) {
        const seg = setup.segments[i];
        const pct = ((i + 1) / total) * 100;
        if (seg.collision) {
          marks.push(`<span class="viz-mark crash" style="left:${pct.toFixed(2)}%" title="Collision at move ${i + 1}"></span>`);
        } else if (seg.checkpoint) {
          const isGuided = seg.checkpoint.kind === 'guided_capture';
          const isSeed = seg.checkpoint.kind === 'operator_seed';
          const cpTitle = String(seg.checkpoint.title || 'Operator Checkpoint').replace(/"/g, '&quot;');
          const prefix = isSeed ? 'SEED' : isGuided ? '#3006' : 'M00';
          const cls = isSeed ? ' seed' : isGuided ? ' guided' : '';
          marks.push(`<span class="viz-mark checkpoint${cls}" style="left:${pct.toFixed(2)}%" title="${prefix}: ${cpTitle}"></span>`);
        } else if (prevStep !== null && seg.step_index !== prevStep) {
          marks.push(`<span class="viz-mark step" style="left:${((i / total) * 100).toFixed(2)}%"></span>`);
        }
        prevStep = seg.step_index;
      }
      this.scrubberMarksEl.innerHTML = marks.join('');
    } else {
      this.scrubberMarksEl.innerHTML = '';
    }

    const colls = sim?.collisions || [];
    if (colls.length > 0) {
      this.crashPillEl.style.display = 'inline-flex';
      this.crashPillEl.textContent = `⚠ ${colls.length} CRASH${colls.length === 1 ? '' : 'ES'} DETECTED — Jump`;
    } else {
      this.crashPillEl.style.display = 'none';
    }

    // Datum Pickup Handoff Card (shown on multi-setup ops with M.handoff)
    const handoff = setup?.mill?.handoff || null;
    if (handoff && this.handoffCardEl) {
      const isProbe = handoff.mode === 'probe';
      const isGuided = handoff.mode === 'guided_macro';
      const wo = handoff.work_offset || 'G55';
      const tag = handoff.from_datum ? ` · ${handoff.from_datum}` : '';
      this.handoffCardEl.style.display = 'block';
      this.handoffCardEl.classList.toggle('mode-probe', isProbe);
      this.handoffCardEl.classList.toggle('mode-guided', isGuided);
      this.handoffCardEl.classList.toggle('mode-manual', !isProbe && !isGuided);
      this.handoffCardEl.classList.toggle('has-crash', colls.length > 0);
      this.handoffTitleEl.textContent = isProbe
        ? `AUTO PROBE · ${wo}${tag}`
        : isGuided
          ? `GUIDED MACRO · ${wo} · #5021-#5023 → G10 L2`
          : `MANUAL PICKUP · ${wo}${tag}`;

      const lines = Array.isArray(handoff.checklist) && handoff.checklist.length > 0
        ? handoff.checklist
        : [handoff.flip_note, handoff.manual_note].filter(Boolean);
      const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
      this.handoffBodyEl.innerHTML = lines.length > 0
        ? `<ol class="viz-handoff-list">${lines.map((l) => `<li>${esc(l.replace(/^\d+\.\s*/, ''))}</li>`).join('')}</ol>`
        : `<div>${esc(handoff.manual_method || 'Confirm work offset before cutting.')}</div>`;
    } else if (this.handoffCardEl) {
      this.handoffCardEl.style.display = 'none';
    }

    this._syncCheckpointPanel();
  }

  _notifyCurrentStep() {
    const setup = this._activeSetup();
    if (!setup || !setup.segments?.length) return;
    const idx = clamp(Math.ceil(this.playPos) - 1, 0, setup.segments.length - 1);
    const seg = setup.segments[idx];
    if (!seg) return;
    const key = `${seg.setup_index}:${seg.step_index}`;
    if (key !== this._lastNotifiedStepKey) {
      this._lastNotifiedStepKey = key;
      this.onStepActive({
        setup_index: seg.setup_index,
        step_index: seg.step_index,
        step_title: seg.step_title,
        source_line: seg.source_line,
      });
    }
  }

  _updateHud(setup, seg, pos, total) {
    this.moveCounterEl.textContent = `${Math.floor(this.playPos)} / ${total}`;
    this.scrubberEl.value = String(Math.floor(this.playPos));

    if (!setup) {
      this.hudStepEl.textContent = 'No simulation available';
      this.hudSubEl.textContent = 'Fix syntax errors or compile to visualize stock removal';
      this.hudCoordsEl.textContent = '';
      return;
    }

    const setupCount = this.simulation?.setups?.length || 0;
    const opPrefix = setupCount > 1 ? `Op ${setup.setup_index}/${setupCount} · ` : '';

    if (!seg) {
      this.hudStepEl.textContent = `${opPrefix}${setup.title} — Raw Stock`;
      this.hudSubEl.textContent = 'Press Play or drag scrubber to simulate cutting';
      this.hudCoordsEl.textContent = '';
      return;
    }

    const toolInfo = setup.tools?.[seg.tool_name];
    const toolMeta = toolInfo
      ? `${seg.tool_name} (${toolInfo.dia_mm ? `Ø${toolInfo.dia_mm}mm` : toolInfo.tool_type})`
      : (seg.tool_name || seg.op_kind);

    this.hudStepEl.textContent = `${opPrefix}S${seg.setup_index}.${seg.step_index} · ${seg.step_title}`;
    this.hudSubEl.textContent = `${seg.op_kind.toUpperCase()} · Tool: ${toolMeta} · ${seg.kind.toUpperCase()}`;

    if (this.simulation.flavor === 'lathe') {
      const dia = Math.abs(pos[0] * 2);
      this.hudCoordsEl.textContent = `Ø ${dia.toFixed(2)} mm   Z ${pos[2].toFixed(2)} mm`;
    } else {
      this.hudCoordsEl.textContent = `X ${pos[0].toFixed(2)}   Y ${pos[1].toFixed(2)}   Z ${pos[2].toFixed(2)} mm`;
    }
  }

  /* ===== MASTER RENDER ===== */

  render() {
    const ctx = this.ctx;
    const rect = this.stageEl.getBoundingClientRect();
    const W = rect.width;
    const H = rect.height;
    if (W < 10 || H < 10) return;

    const isDark = this.theme === 'dark';
    ctx.clearRect(0, 0, W, H);

    this._hitCrashBoxes = [];
    const setup = this._activeSetup();
    const isLathe3D = Boolean(setup && this.simulation?.flavor === 'lathe' && this.latheView === '3d' && setup.lathe && this.gl);
    const isMillWebGL = Boolean(setup && this.simulation?.flavor !== 'lathe' && setup.mill && this.gl);
    const useWebGLNow = isMillWebGL || isLathe3D;

    this.glCanvas.style.display = useWebGLNow ? 'block' : 'none';
    if (!useWebGLNow) {
      ctx.fillStyle = isDark ? '#0a0f16' : '#f1f5f9';
      ctx.fillRect(0, 0, W, H);
      this._drawBackdropGrid(ctx, W, H, isDark);
    } else if (this.gl) {
      this.gl.clearColor(0, 0, 0, 0);
      this.gl.clear(this.gl.COLOR_BUFFER_BIT | this.gl.DEPTH_BUFFER_BIT);
    }

    if (!setup) {
      this._updateHud(null, null, [0, 0, 0], 0);
      return;
    }

    if (this.simulation.flavor === 'lathe' && setup.lathe) {
      if (isLathe3D) {
        this._renderLathe3D(ctx, W, H, setup, isDark);
      } else {
        this._renderLathe(ctx, W, H, setup, isDark);
      }
    } else if (setup.mill) {
      this._renderMill3D(ctx, W, H, setup, isDark, isMillWebGL);
    }
  }

  _drawBackdropGrid(ctx, W, H, isDark) {
    ctx.save();
    ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.06)' : 'rgba(15, 23, 42, 0.05)';
    ctx.lineWidth = 1;
    const step = 32;
    ctx.beginPath();
    for (let x = 0; x < W; x += step) {
      ctx.moveTo(x + 0.5, 0);
      ctx.lineTo(x + 0.5, H);
    }
    for (let y = 0; y < H; y += step) {
      ctx.moveTo(0, y + 0.5);
      ctx.lineTo(W, y + 0.5);
    }
    ctx.stroke();
    ctx.restore();
  }

  /* ===== LATHE 2D AXISYMMETRIC CROSS-SECTION (HIGH-RES 0.10-0.25mm BINS) ===== */

  _getLatheProfileAt(setup, segCount, fracPos) {
    const L = setup.lathe;
    const segs = setup.segments || [];
    if (segCount <= 0) {
      return { od: L.initial_od_r, id: L.initial_id_r };
    }
    if (segCount >= segs.length && (!fracPos || fracPos >= segs.length)) {
      return { od: L.final_od_r, id: L.final_id_r };
    }

    const cacheKey = `lathe:${this.setupIdx}:${segCount}`;
    if (this._carveCacheKey === cacheKey && this._carveCacheData) {
      return this._carveCacheData;
    }

    let baseIdx = 0;
    let od = Float64Array.from(L.initial_od_r);
    let id = Float64Array.from(L.initial_id_r);
    if (Array.isArray(L.step_snapshots)) {
      for (const snap of L.step_snapshots) {
        if (snap.after_segment <= segCount && snap.after_segment > baseIdx) {
          baseIdx = snap.after_segment;
          od = Float64Array.from(snap.od_r);
          id = Float64Array.from(snap.id_r);
        }
      }
    }

    const zBins = L.z_bins;
    const binSize = L.bin_size_mm || 0.15;
    const z0Bin = zBins[0] ?? L.z_min_mm;
    const nBins = zBins.length;

    for (let i = baseIdx; i < Math.min(segCount, segs.length); i++) {
      const s = segs[i];
      if (s.kind === 'rapid' || s.kind === 'pause') continue;
      const r0 = Math.abs(s.from[0]);
      const z0 = s.from[2];
      const r1 = Math.abs(s.to[0]);
      const z1 = s.to[2];
      const toolInfo = setup.tools?.[s.tool_name];
      const halfW = (toolInfo?.width_mm || 0.4) * 0.5;
      const isInternal = s.op_kind.startsWith('bore') || s.op_kind === 'drill' || s.op_kind === 'center_drill' || s.op_kind === 'ream' || s.op_kind === 'tap';

      const zLo = Math.min(z0, z1) - halfW;
      const zHi = Math.max(z0, z1) + halfW;
      const iLo = clamp(Math.floor((zLo - z0Bin) / binSize), 0, nBins - 1);
      const iHi = clamp(Math.ceil((zHi - z0Bin) / binSize), 0, nBins - 1);

      for (let b = iLo; b <= iHi; b++) {
        const zb = zBins[b];
        const t = Math.abs(z1 - z0) > 1e-6 ? clamp((zb - z0) / (z1 - z0), 0, 1) : 1;
        const rAt = lerp(r0, r1, t);
        if (s.op_kind === 'drill' || s.op_kind === 'center_drill' || s.op_kind === 'ream' || s.op_kind === 'tap') {
          const drillR = (toolInfo?.dia_mm || 10) * 0.5;
          if (drillR > id[b]) id[b] = Math.min(od[b], drillR);
        } else if (isInternal) {
          if (rAt > id[b]) id[b] = Math.min(od[b], rAt);
        } else if (s.op_kind === 'face') {
          if (zb >= Math.min(z0, z1)) od[b] = Math.min(od[b], Math.min(r0, r1));
        } else {
          if (rAt < od[b]) od[b] = Math.max(id[b], rAt);
        }
      }
    }

    const res = { od, id };
    this._carveCacheKey = cacheKey;
    this._carveCacheData = res;
    return res;
  }

  _renderLathe(ctx, W, H, setup, isDark) {
    const L = setup.lathe;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const fxCount = this._effectiveFixtureCount(setup, fullCount);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    let toolPos = [L.stock_dia_mm * 0.5 + 15, 0, L.z_max_mm + 10];
    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = [
        lerp(activeSeg.from[0], activeSeg.to[0], t),
        0,
        lerp(activeSeg.from[2], activeSeg.to[2], t),
      ];
    }

    this._updateHud(setup, activeSeg, toolPos, total);

    const gripLen = Math.max(0, L.grip_len_mm || 0);
    const jawZ1 = L.jaw_face_z_mm != null ? L.jaw_face_z_mm : (L.z_min_mm + gripLen);
    const jawZ0 = jawZ1 - gripLen;
    const stockR = L.stock_dia_mm * 0.5;
    const jawOuterR = stockR + Math.max(16, stockR * 0.65);

    const zLeft = Math.min(jawZ0 - 8, L.z_min_mm - 8);
    const zRight = Math.max(L.z_max_mm + 18, 20);
    const maxR = Math.max(jawOuterR + 8, 36);

    const spanZ = Math.max(20, zRight - zLeft);
    const spanR = maxR * 2.15;
    const baseScale = Math.min((W - 90) / spanZ, (H - 120) / spanR);
    const scale = baseScale * this.latheZoom;

    const midZ = (zLeft + zRight) * 0.5;
    const originX = W * 0.52 + this.lathePanX - midZ * scale;
    const originY = H * 0.52 + this.lathePanY;

    const toX = (z) => originX + z * scale;
    const toY = (r) => originY - r * scale;

    // 1. Centerline & Z0 datum
    ctx.save();
    ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.35)' : 'rgba(71, 85, 105, 0.35)';
    ctx.setLineDash([8, 4, 2, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(20, originY);
    ctx.lineTo(W - 20, originY);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.strokeStyle = isDark ? 'rgba(56, 189, 248, 0.38)' : 'rgba(2, 132, 199, 0.38)';
    ctx.beginPath();
    ctx.moveTo(toX(0), 50);
    ctx.lineTo(toX(0), H - 30);
    ctx.stroke();
    ctx.fillStyle = isDark ? '#7dd3fc' : '#0369a1';
    ctx.font = '600 11px monospace';
    ctx.fillText('Z0', toX(0) + 4, 62);
    ctx.restore();

    // 2. Raw bar stock ghost (drawn behind machined solid & chuck jaws)
    if (this.showStockGhost) {
      ctx.save();
      ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.42)' : 'rgba(71, 85, 105, 0.42)';
      ctx.fillStyle = isDark ? 'rgba(148, 163, 184, 0.05)' : 'rgba(71, 85, 105, 0.05)';
      ctx.setLineDash([5, 4]);
      ctx.lineWidth = 1.2;
      const sx = toX(L.z_min_mm);
      const sw = toX(L.z_max_mm) - sx;
      const sy = toY(stockR);
      const sh = toY(-stockR) - sy;
      ctx.fillRect(sx, sy, sw, sh);
      ctx.strokeRect(sx, sy, sw, sh);
      ctx.setLineDash([]);
      ctx.fillStyle = isDark ? '#94a3b8' : '#475569';
      ctx.font = '10.5px monospace';
      // Position cleanly to the right of the jaw face so it never overlaps CHUCK JAWS
      ctx.fillText(`Raw Ø${L.stock_dia_mm.toFixed(1)}mm`, toX(jawZ1) + 6, sy - 6);
      ctx.restore();
    }

    // 3. Crisp machined turned steel cross-section (extends cleanly inside the chuck jaws!)
    const { od, id } = this._getLatheProfileAt(setup, fullCount, this.playPos);
    const zBins = L.z_bins;
    if (zBins && zBins.length > 1) {
      const drawHalf = (sign) => {
        ctx.save();
        const grad = ctx.createLinearGradient(0, toY(sign * stockR), 0, originY);
        if (isDark) {
          grad.addColorStop(0, '#475569');
          grad.addColorStop(0.28, '#cbd5e1');
          grad.addColorStop(0.62, '#7b93ab');
          grad.addColorStop(1, '#334155');
        } else {
          grad.addColorStop(0, '#64748b');
          grad.addColorStop(0.28, '#e2e8f0');
          grad.addColorStop(0.65, '#94a3b8');
          grad.addColorStop(1, '#475569');
        }
        ctx.fillStyle = grad;
        ctx.strokeStyle = isDark ? '#f1f5f9' : '#0f172a';
        ctx.lineWidth = 1.6;
        ctx.lineJoin = 'round';

        let runStart = -1;
        const flushRun = (a, b) => {
          if (b < a) return;
          ctx.beginPath();
          ctx.moveTo(toX(zBins[a]), toY(sign * od[a]));
          for (let i = a + 1; i <= b; i++) {
            ctx.lineTo(toX(zBins[i]), toY(sign * od[i]));
          }
          for (let i = b; i >= a; i--) {
            ctx.lineTo(toX(zBins[i]), toY(sign * id[i]));
          }
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
        };

        for (let i = 0; i < zBins.length; i++) {
          const solid = od[i] - id[i] > 0.04;
          if (solid && runStart === -1) runStart = i;
          if (!solid && runStart !== -1) {
            flushRun(runStart, i - 1);
            runStart = -1;
          }
        }
        if (runStart !== -1) flushRun(runStart, zBins.length - 1);
        ctx.restore();
      };
      drawHalf(1);
      drawHalf(-1);
    }

    // 4. Chuck jaws gripping the solid bar OD (drawn over bar edge with clamping teeth & step lines)
    if (gripLen > 0) {
      const drawJaw = (sign) => {
        const x1 = toX(jawZ0);
        const x2 = toX(jawZ1);
        const yInner = toY(sign * stockR);
        const yOuter = toY(sign * jawOuterR);
        const topY = Math.min(yInner, yOuter);
        const h = Math.abs(yOuter - yInner);
        const w = Math.max(2, x2 - x1);

        ctx.save();
        ctx.fillStyle = isDark ? 'rgba(251, 146, 60, 0.24)' : 'rgba(234, 88, 12, 0.20)';
        ctx.strokeStyle = '#fb923c';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.rect(x1, topY, w, h);
        ctx.fill();
        ctx.stroke();

        // Subtle stepped jaw face & diagonal section hatching
        ctx.save();
        ctx.beginPath();
        ctx.rect(x1, topY, w, h);
        ctx.clip();
        ctx.strokeStyle = isDark ? 'rgba(251, 146, 60, 0.22)' : 'rgba(234, 88, 12, 0.22)';
        ctx.lineWidth = 1;
        const hatchStep = 7;
        ctx.beginPath();
        for (let hx = x1 - h; hx < x2 + h; hx += hatchStep) {
          ctx.moveTo(hx, topY);
          ctx.lineTo(hx + h, topY + h);
        }
        ctx.stroke();
        ctx.restore();

        // Clamping serration teeth along the bar OD contact line (y = ±stockR)
        const toothStep = Math.max(4, Math.min(7, w / 5));
        const toothDir = sign > 0 ? -1 : 1; // points into jaw body away from bar center
        ctx.strokeStyle = '#fb923c';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(x1, yInner);
        ctx.lineTo(x2, yInner);
        ctx.stroke();

        ctx.lineWidth = 1.1;
        ctx.beginPath();
        for (let tx = x1 + toothStep * 0.5; tx < x2 - 2; tx += toothStep) {
          ctx.moveTo(tx, yInner);
          ctx.lineTo(tx + toothStep * 0.45, yInner + toothDir * 3.5);
          ctx.lineTo(tx + toothStep * 0.9, yInner);
        }
        ctx.stroke();
        ctx.restore();
      };
      drawJaw(1);
      drawJaw(-1);

      ctx.save();
      ctx.fillStyle = '#fb923c';
      ctx.font = '600 10.5px monospace';
      ctx.fillText('CHUCK JAWS', toX(jawZ0) + 2, toY(jawOuterR) - 5);
      ctx.restore();
    }

    if (L.tailstock_active && L.tailstock_center_z_mm != null) {
      const tz = L.tailstock_center_z_mm;
      ctx.save();
      ctx.fillStyle = 'rgba(251, 146, 60, 0.25)';
      ctx.strokeStyle = '#fb923c';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      ctx.moveTo(toX(tz), originY);
      ctx.lineTo(toX(tz + 18), toY(10));
      ctx.lineTo(toX(tz + 18), toY(-10));
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    }

    // 5. Toolpaths (toggleable via Toolpaths & Rapids buttons)
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    ctx.save();
    for (let i = 0; i < drawLimit; i++) {
      const s = segs[i];
      if (s.kind === 'pause') continue;
      if (!s.collision && !this.showToolpaths) continue;
      if (s.kind === 'rapid' && !this.showRapids && !s.collision) continue;

      const isCurrent = i === fullCount && fullCount < total;
      const tEnd = isCurrent ? frac : 1;
      const r0 = Math.abs(s.from[0]);
      const z0 = s.from[2];
      const r1 = lerp(r0, Math.abs(s.to[0]), tEnd);
      const z1 = lerp(z0, s.to[2], tEnd);

      ctx.beginPath();
      if (s.collision) {
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
      } else if (s.kind === 'rapid') {
        ctx.strokeStyle = 'rgba(245, 158, 11, 0.72)';
        ctx.lineWidth = 1.2;
        ctx.setLineDash([4, 4]);
      } else if (s.kind === 'drill' || s.kind === 'thread') {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.9;
        ctx.setLineDash([]);
      } else {
        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 1.8;
        ctx.setLineDash([]);
      }
      ctx.moveTo(toX(z0), toY(r0));
      ctx.lineTo(toX(z1), toY(r1));
      ctx.stroke();
    }
    ctx.restore();

    // 6. Animated Lathe Tool Insert + Holder
    if (activeSeg) {
      const tx = toX(toolPos[2]);
      const ty = toY(Math.abs(toolPos[0]));
      const toolType = setup.tools?.[activeSeg.tool_name]?.tool_type || 'od_turn';
      ctx.save();
      if (toolType === 'twist_drill' || toolType === 'center_drill') {
        const dr = Math.max(4, ((setup.tools?.[activeSeg.tool_name]?.dia_mm || 10) * 0.5) * scale);
        ctx.fillStyle = '#e2e8f0';
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.moveTo(tx, originY);
        ctx.lineTo(tx + 8, originY - dr);
        ctx.lineTo(tx + 54, originY - dr);
        ctx.lineTo(tx + 54, originY + dr);
        ctx.lineTo(tx + 8, originY + dr);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      } else if (toolType === 'id_bore') {
        ctx.fillStyle = '#94a3b8';
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.4;
        ctx.fillRect(tx, ty + 2, 56, 8);
        ctx.strokeRect(tx, ty + 2, 56, 8);
        ctx.fillStyle = '#fbbf24';
        ctx.beginPath();
        ctx.moveTo(tx, ty);
        ctx.lineTo(tx + 7, ty + 3);
        ctx.lineTo(tx + 2, ty + 8);
        ctx.closePath();
        ctx.fill();
      } else {
        ctx.fillStyle = '#64748b';
        ctx.strokeStyle = '#cbd5e1';
        ctx.lineWidth = 1.2;
        ctx.fillRect(tx - 5, ty - 42, 14, 34);
        ctx.strokeRect(tx - 5, ty - 42, 14, 34);
        ctx.fillStyle = '#fbbf24';
        ctx.strokeStyle = '#92400e';
        ctx.beginPath();
        ctx.moveTo(tx, ty);
        ctx.lineTo(tx - 6, ty - 11);
        ctx.lineTo(tx + 6, ty - 11);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
    }

    // 7. Pulsing Red Crash Callouts
    const setupColls = (this.simulation.collisions || []).filter(
      (c) => c.setup_index === setup.setup_index
    );
    for (const c of setupColls) {
      const cr = c.dia != null ? Math.abs(c.dia * 0.5) : Math.abs(c.x || 0);
      const cz = c.z || 0;
      this._drawCrashMarker(ctx, W, H, toX(cz), toY(cr), c, isDark);
    }
  }

  /* ===== 3-AXIS MILLING: DECODING & PROGRESSIVE CARVE ===== */

  _getDecodedMillGrids(M) {
    let cached = this._decodedMillCache.get(M);
    if (cached) return cached;
    const s = M.height_scale || 0.01;
    const initial = decodeHeightGrid(M.initial_z_b64, s, M.initial_z);
    const final = decodeHeightGrid(M.final_z_b64, s, M.final_z);
    const snapshots = (M.step_snapshots || []).map((sn) => ({
      step_index: sn.step_index,
      step_title: sn.step_title,
      after_segment: sn.after_segment,
      heights: decodeHeightGrid(sn.heights_z_b64, s, sn.heights_z),
    }));
    cached = { initial, final, snapshots };
    this._decodedMillCache.set(M, cached);
    return cached;
  }

  _getMillHeightsAt(setup, segCount) {
    const M = setup.mill;
    const decoded = this._getDecodedMillGrids(M);
    const segs = setup.segments || [];
    if (segCount <= 0) return decoded.initial;
    if (segCount >= segs.length) return decoded.final;

    const cacheKey = `mill:${this.setupIdx}:${M.nx}x${M.ny}:${segCount}`;
    if (this._carveCacheKey === cacheKey && this._carveCacheData) {
      return this._carveCacheData;
    }

    let baseIdx = 0;
    let heights = new Float32Array(decoded.initial);
    for (const snap of decoded.snapshots) {
      if (snap.after_segment <= segCount && snap.after_segment > baseIdx && snap.heights) {
        baseIdx = snap.after_segment;
        heights = new Float32Array(snap.heights);
      }
    }

    // Progressively sweep cutting segments from baseIdx up to segCount with tool-tip profile
    const [xMin, yMin] = M.stock_min;
    const [xMax, yMax] = M.stock_max;
    const nx = M.nx;
    const ny = M.ny;
    const dx = (xMax - xMin) / nx;
    const dy = (yMax - yMin) / ny;

    for (let i = baseIdx; i < Math.min(segCount, segs.length); i++) {
      const s = segs[i];
      if (s.kind === 'rapid' || s.kind === 'pause') continue;
      const tInfo = setup.tools?.[s.tool_name];
      const dia = tInfo?.dia_mm || 8;
      const tType = tInfo?.tool_type || 'flat_end_mill';
      const r = dia * 0.5;
      const r2 = r * r;
      const [x0, y0, z0] = s.from;
      const [x1, y1, z1] = s.to;
      const cutZ = Math.min(z0, z1);

      const ix0 = clamp(Math.floor((Math.min(x0, x1) - r - xMin) / dx), 0, nx - 1);
      const ix1 = clamp(Math.ceil((Math.max(x0, x1) + r - xMin) / dx), 0, nx - 1);
      const iy0 = clamp(Math.floor((Math.min(y0, y1) - r - yMin) / dy), 0, ny - 1);
      const iy1 = clamp(Math.ceil((Math.max(y0, y1) + r - yMin) / dy), 0, ny - 1);

      const vx = x1 - x0;
      const vy = y1 - y0;
      const len2 = vx * vx + vy * vy;

      for (let iy = iy0; iy <= iy1; iy++) {
        const cy = yMin + (iy + 0.5) * dy;
        const rowOff = iy * nx;
        for (let ix = ix0; ix <= ix1; ix++) {
          const cx = xMin + (ix + 0.5) * dx;
          let t = 0;
          if (len2 > 1e-8) t = clamp(((cx - x0) * vx + (cy - y0) * vy) / len2, 0, 1);
          const px = x0 + t * vx;
          const py = y0 + t * vy;
          const d2 = (cx - px) * (cx - px) + (cy - py) * (cy - py);
          if (d2 <= r2) {
            const baseZ = len2 > 1e-8 ? lerp(z0, z1, t) : cutZ;
            let zOff = 0;
            if (tType === 'chamfer_mill' || tType === 'spot_drill' || tType === 'countersink') {
              zOff = Math.sqrt(d2); // 90 deg cone = 45 deg bevel
            } else if (tType === 'twist_drill') {
              zOff = Math.sqrt(d2) * 0.6009; // 118 deg drill point
            } else if (tType === 'ball_end_mill') {
              zOff = r - Math.sqrt(Math.max(0, r2 - d2));
            }
            const zAt = baseZ + zOff;
            const idx = rowOff + ix;
            if (zAt < heights[idx]) heights[idx] = zAt;
          }
        }
      }
    }

    this._carveCacheKey = cacheKey;
    this._carveCacheData = heights;
    return heights;
  }

  /* ===== SHARED WEBGL SOLID + CRISP CAD EDGES PASS ===== */

  _drawGlScene(cam, triVbo, triCount, edgeVbo, edgeCount, fxTriVbo, fxTriCount, fxEdgeVbo, fxEdgeCount) {
    const gl = this.gl;
    if (!gl) return;
    const { cx, cy, cz, cosY, sinY, cosP, sinP, W, H, centerX, centerY, scale, span } = cam;

    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    gl.enable(gl.CULL_FACE);
    gl.cullFace(gl.BACK);
    // Slight depth offset on solid faces so crisp CAD B-Rep edges render cleanly without z-fighting
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1.0, 1.0);

    gl.useProgram(this._glProg);
    gl.uniform3f(this._glLoc.uCenter, cx, cy, cz);
    gl.uniform2f(this._glLoc.uYaw, cosY, sinY);
    gl.uniform2f(this._glLoc.uPitch, cosP, sinP);
    gl.uniform4f(this._glLoc.uViewport, W, H, centerX, centerY);
    gl.uniform2f(this._glLoc.uScaleSpan, scale, span);

    const triStride = 9 * 4;
    gl.enableVertexAttribArray(this._glLoc.aPos);
    gl.enableVertexAttribArray(this._glLoc.aNorm);
    gl.enableVertexAttribArray(this._glLoc.aColor);

    if (triVbo && triCount > 0) {
      gl.bindBuffer(gl.ARRAY_BUFFER, triVbo);
      gl.vertexAttribPointer(this._glLoc.aPos, 3, gl.FLOAT, false, triStride, 0);
      gl.vertexAttribPointer(this._glLoc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
      gl.vertexAttribPointer(this._glLoc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
      gl.drawArrays(gl.TRIANGLES, 0, triCount);
    }

    if (fxTriVbo && fxTriCount > 0) {
      gl.bindBuffer(gl.ARRAY_BUFFER, fxTriVbo);
      gl.vertexAttribPointer(this._glLoc.aPos, 3, gl.FLOAT, false, triStride, 0);
      gl.vertexAttribPointer(this._glLoc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
      gl.vertexAttribPointer(this._glLoc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
      gl.drawArrays(gl.TRIANGLES, 0, fxTriCount);
    }

    gl.disable(gl.POLYGON_OFFSET_FILL);

    // Crisp Dark CAD B-Rep Feature Edges in the SAME hardware depth buffer!
    if (this._glLineProg && this._glLineLoc && ((edgeVbo && edgeCount > 0) || (fxEdgeVbo && fxEdgeCount > 0))) {
      gl.disableVertexAttribArray(this._glLoc.aNorm);
      gl.useProgram(this._glLineProg);
      gl.uniform3f(this._glLineLoc.uCenter, cx, cy, cz);
      gl.uniform2f(this._glLineLoc.uYaw, cosY, sinY);
      gl.uniform2f(this._glLineLoc.uPitch, cosP, sinP);
      gl.uniform4f(this._glLineLoc.uViewport, W, H, centerX, centerY);
      gl.uniform2f(this._glLineLoc.uScaleSpan, scale, span);

      const lineStride = 6 * 4;
      gl.enableVertexAttribArray(this._glLineLoc.aPos);
      gl.enableVertexAttribArray(this._glLineLoc.aColor);

      if (edgeVbo && edgeCount > 0) {
        gl.bindBuffer(gl.ARRAY_BUFFER, edgeVbo);
        gl.vertexAttribPointer(this._glLineLoc.aPos, 3, gl.FLOAT, false, lineStride, 0);
        gl.vertexAttribPointer(this._glLineLoc.aColor, 3, gl.FLOAT, false, lineStride, 3 * 4);
        gl.drawArrays(gl.LINES, 0, edgeCount);
      }

      if (fxEdgeVbo && fxEdgeCount > 0) {
        gl.bindBuffer(gl.ARRAY_BUFFER, fxEdgeVbo);
        gl.vertexAttribPointer(this._glLineLoc.aPos, 3, gl.FLOAT, false, lineStride, 0);
        gl.vertexAttribPointer(this._glLineLoc.aColor, 3, gl.FLOAT, false, lineStride, 3 * 4);
        gl.drawArrays(gl.LINES, 0, fxEdgeCount);
      }
    }
  }

  /* ===== LATHE 3D 270-DEGREE REVOLVED CUTAWAY SOLID ===== */

  _renderLathe3D(ctx, W, H, setup, isDark) {
    const L = setup.lathe;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const fxCount = this._effectiveFixtureCount(setup, fullCount);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    let toolPos = [L.stock_dia_mm * 0.5 + 15, 0, L.z_max_mm + 10];
    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = [
        lerp(activeSeg.from[0], activeSeg.to[0], t),
        0,
        lerp(activeSeg.from[2], activeSeg.to[2], t),
      ];
    }
    this._updateHud(setup, activeSeg, toolPos, total);

    const gripLen = Math.max(0, L.grip_len_mm || 0);
    const jawZ1 = L.jaw_face_z_mm != null ? L.jaw_face_z_mm : (L.z_min_mm + gripLen);
    const jawZ0 = jawZ1 - gripLen;
    const xMin = Math.min(jawZ0, L.z_min_mm);
    const xMax = L.z_max_mm;
    const stockR = (L.stock_dia_mm || 40) * 0.5;
    const cx = (xMin + xMax) * 0.5;
    const cy = 0;
    const cz = 0;
    const span = Math.max(xMax - xMin, stockR * 3.2, 40);

    const cosY = Math.cos(this.yaw);
    const sinY = Math.sin(this.yaw);
    const cosP = Math.cos(this.pitch);
    const sinP = Math.sin(this.pitch);
    const scale = (Math.min(W, H) * 0.66 / span) * this.millZoom;
    const centerX = W * 0.5 + this.millPanX;
    const centerY = H * 0.53 + this.millPanY;

    const project = (x, y, z) => {
      const rx = x - cx;
      const ry = y - cy;
      const rz = z - cz;
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      const y2 = y1 * sinP + rz * cosP;
      const depth = y1 * cosP - rz * sinP;
      return [centerX + x1 * scale, centerY - y2 * scale, depth];
    };

    const { od, id } = this._getLatheProfileAt(setup, fullCount, this.playPos);
    const meshKey = `lathe3d:${this.setupIdx}:${fullCount}:${this.theme}:${L.z_bins?.length || 0}`;
    if (this._glMeshKey !== meshKey) {
      const built = buildLathe3DCutawayMesh(L, od, id, this.theme);
      const gl = this.gl;
      gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
      gl.bufferData(gl.ARRAY_BUFFER, built.triData, gl.STATIC_DRAW);
      this._glVertexCount = built.triCount;
      gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
      gl.bufferData(gl.ARRAY_BUFFER, built.edgeData, gl.STATIC_DRAW);
      this._glEdgeCount = built.edgeCount;
      this._glMeshKey = meshKey;
    }

    this._drawGlScene(
      { cx, cy, cz, cosY, sinY, cosP, sinP, W, H, centerX, centerY, scale, span },
      this._glVbo, this._glVertexCount,
      this._glEdgeVbo, this._glEdgeCount,
      null, 0, null, 0
    );

    // 3D Lathe Toolpath overlay in the cutaway plane (y = 0, z = +r -> upper cutaway edge!)
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    ctx.save();
    for (let i = 0; i < drawLimit; i++) {
      const s = segs[i];
      if (s.kind === 'pause') continue;
      if (!s.collision && !this.showToolpaths) continue;
      if (s.kind === 'rapid' && !this.showRapids && !s.collision) continue;

      const isCurrent = i === fullCount && fullCount < total;
      const tEnd = isCurrent ? frac : 1;
      const r0 = Math.abs(s.from[0]);
      const z0 = s.from[2];
      const r1 = lerp(r0, Math.abs(s.to[0]), tEnd);
      const z1 = lerp(z0, s.to[2], tEnd);

      const p0 = project(z0, 0, r0);
      const p1 = project(z1, 0, r1);
      ctx.beginPath();
      if (s.collision) {
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
      } else if (s.kind === 'rapid') {
        ctx.strokeStyle = 'rgba(245, 158, 11, 0.65)';
        ctx.lineWidth = 1.1;
        ctx.setLineDash([4, 4]);
      } else if (s.kind === 'drill' || s.kind === 'thread') {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.8;
        ctx.setLineDash([]);
      } else {
        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 1.7;
        ctx.setLineDash([]);
      }
      ctx.moveTo(p0[0], p0[1]);
      ctx.lineTo(p1[0], p1[1]);
      ctx.stroke();
    }
    ctx.restore();

    // Pulsing red 3D crash markers
    const setupColls = (this.simulation.collisions || []).filter(
      (c) => c.setup_index === setup.setup_index
    );
    for (const c of setupColls) {
      const cr = c.dia != null ? Math.abs(c.dia * 0.5) : Math.abs(c.x || 0);
      const czCoord = c.z || 0;
      const p = project(czCoord, 0, cr);
      this._drawCrashMarker(ctx, W, H, p[0], p[1], c, isDark);
    }

    // Mini XYZ triad (showing spindle Z axis along horizontal X)
    this._drawAxesTriad(ctx, 42, H - 62, cosY, sinY, cosP, sinP);
  }

  /* ===== 3-AXIS MILLING: HARDWARE WEBGL EXACT CAD / VOXEL SOLID + 2D OVERLAY ===== */

  _renderMill3D(ctx, W, H, setup, isDark, useWebGL) {
    const M = setup.mill;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const fxCount = this._effectiveFixtureCount(setup, fullCount);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    const [xMin, yMin, zMin] = M.stock_min;
    const [xMax, yMax, zMax] = M.stock_max;
    const cx = (xMin + xMax) * 0.5;
    const cy = (yMin + yMax) * 0.5;
    const cz = (zMin + zMax) * 0.5;
    const span = Math.max(xMax - xMin, yMax - yMin, zMax - zMin, 40);

    let toolPos = [cx, cy, zMax + 25];
    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = [
        lerp(activeSeg.from[0], activeSeg.to[0], t),
        lerp(activeSeg.from[1], activeSeg.to[1], t),
        lerp(activeSeg.from[2], activeSeg.to[2], t),
      ];
    }

    this._updateHud(setup, activeSeg, toolPos, total);

    const cosY = Math.cos(this.yaw);
    const sinY = Math.sin(this.yaw);
    const cosP = Math.cos(this.pitch);
    const sinP = Math.sin(this.pitch);
    const scale = (Math.min(W, H) * 0.64 / span) * this.millZoom;
    const centerX = W * 0.5 + this.millPanX;
    const centerY = H * 0.54 + this.millPanY;

    const project = (x, y, z) => {
      const rx = x - cx;
      const ry = y - cy;
      const rz = z - cz;
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      const y2 = y1 * sinP + rz * cosP;
      const depth = y1 * cosP - rz * sinP;
      return [centerX + x1 * scale, centerY - y2 * scale, depth];
    };

    const useCadSolid = useWebGL && this.renderMode === 'cad' && Boolean(M.cad);
    const heights = useCadSolid ? null : this._getMillHeightsAt(setup, fullCount);

    // 1. Hardware-Accelerated WebGL Solid Mesh + Crisp Dark CAD Edges
    if (useWebGL && this.gl && (useCadSolid || heights)) {
      const gl = this.gl;
      if (useCadSolid) {
        const activeEvCount = (M.cad.events || []).filter((e) => (e.at_segment ?? 0) <= fullCount).length;
        const inhKey = `${M.cad.inherited_outer ? 1 : 0}:${M.cad.inherited_bottom_pockets?.length || 0}:${M.cad.inherited_through_holes?.length || 0}`;
        const meshKey = `cad:${this.setupIdx}:${activeEvCount}:${M.cad.events?.length || 0}:${inhKey}:${this.theme}:${M.stock_min.join(',')}`;
        if (this._glMeshKey !== meshKey) {
          const built = buildCadMillMesh(M.cad, M, fullCount, this.theme);
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.triData, gl.STATIC_DRAW);
          this._glVertexCount = built.triCount;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = built.edgeCount;
          this._glMeshKey = meshKey;
        }
      } else {
        const meshKey = `vox:${this.setupIdx}:${M.nx}x${M.ny}:${fullCount}:${M.final_z_b64 ? M.final_z_b64.slice(0, 16) : ''}`;
        if (this._glMeshKey !== meshKey) {
          const built = buildSolidHeightMesh(heights, M);
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.data, gl.STATIC_DRAW);
          this._glVertexCount = built.vertexCount;
          this._glEdgeCount = 0;
          this._glMeshKey = meshKey;
        }
      }

      // 1b. Hardware Depth-Buffered Workholding Solids + Crisp Dark Edges (all 5 multi-setup plans)
      // Uses fxCount so unconfirmed checkpoint transitions stay in their BEFORE state until confirmed!
      const activeClampMask = Array.isArray(M.clamps)
        ? M.clamps.map((cl) => (cl.released_at_segment != null && fxCount >= cl.released_at_segment ? '0' : '1')).join('')
        : '';
      const activeToeMask = Array.isArray(M.toe_clamps)
        ? M.toe_clamps.map((cl) => (cl.released_at_segment != null && fxCount >= cl.released_at_segment ? '0' : '1')).join('')
        : '';
      const reseatedFlag = M.reseat_at_segment != null && fxCount >= M.reseat_at_segment ? '1' : '0';
      const subplateTag = M.subplate ? `sp:${M.subplate.pins?.length || 0}:${M.subplate.z_top ?? ''}` : '';
      const softJawTag = M.soft_jaw_contour ? `sj:${M.soft_jaw_depth_mm ?? ''}` : '';
      const fixtureKey = [
        this.setupIdx,
        this.theme,
        M.workholding_type || '',
        M.jaw_top_z_mm ?? '',
        M.parallels_top_z_mm ?? '',
        M.vise_stop_x_mm ?? '',
        reseatedFlag,
        activeClampMask,
        activeToeMask,
        subplateTag,
        softJawTag,
        M.stock_min.join(','),
        M.stock_max.join(','),
      ].join('|');
      if (this._glFixtureKey !== fixtureKey) {
        const fxBuilt = buildFixtureSolidAndEdgeMesh(M, fxCount, this.theme);
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glFixtureVbo);
        gl.bufferData(gl.ARRAY_BUFFER, fxBuilt.triData, gl.STATIC_DRAW);
        this._glFixtureVertexCount = fxBuilt.triCount;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glFixtureEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, fxBuilt.edgeData, gl.STATIC_DRAW);
        this._glFixtureEdgeCount = fxBuilt.edgeCount;
        this._glFixtureKey = fixtureKey;
      }

      this._drawGlScene(
        { cx, cy, cz, cosY, sinY, cosP, sinP, W, H, centerX, centerY, scale, span },
        this._glVbo, this._glVertexCount,
        this._glEdgeVbo, this._glEdgeCount,
        this._glFixtureVbo, this._glFixtureVertexCount,
        this._glFixtureEdgeVbo, this._glFixtureEdgeCount
      );
    } else if (heights) {
      // Graceful 2D Canvas fallback if WebGL is unavailable
      this._renderMill2DFallback(ctx, project, heights, M, cosY, sinY, isDark);

      if (M.jaw_top_z_mm != null && M.workholding_type === 'vise') {
        const jz = M.jaw_top_z_mm;
        const pad = 10;
        this._drawBox3D(ctx, project, xMin - 4, xMax + 4, yMax + 0.05, yMax + 0.05 + pad, zMin - 6, jz,
          isDark ? 'rgba(251, 146, 60, 0.22)' : 'rgba(234, 88, 12, 0.18)',
          'rgba(251, 146, 60, 0.65)');
        this._drawBox3D(ctx, project, xMin - 4, xMax + 4, yMin - 0.05 - pad, yMin - 0.05, zMin - 6, jz,
          isDark ? 'rgba(251, 146, 60, 0.22)' : 'rgba(234, 88, 12, 0.18)',
          'rgba(251, 146, 60, 0.65)');
      }
    }

    // 2. Raw Stock Bounding Wireframe
    if (this.showStockGhost) {
      this._drawWireBox3D(
        ctx,
        project,
        xMin, xMax, yMin, yMax, zMin, zMax,
        isDark ? 'rgba(148, 163, 184, 0.34)' : 'rgba(71, 85, 105, 0.36)'
      );
    }

    // 3. Strap Clamp & Toe Clamp labels (and 2D boxes ONLY in non-WebGL fallback)
    if (Array.isArray(M.clamps)) {
      for (const cl of M.clamps) {
        const released = cl.released_at_segment != null && fxCount >= cl.released_at_segment;
        if (!useWebGL && !released) {
          this._drawBox3D(
            ctx,
            project,
            cl.x_min, cl.x_max, cl.y_min, cl.y_max,
            zMax + 0.05, cl.z_top,
            'rgba(251, 146, 60, 0.28)',
            '#fb923c'
          );
        }
        if (!released) {
          const lblPt = project((cl.x_min + cl.x_max) * 0.5, (cl.y_min + cl.y_max) * 0.5, cl.z_top + 2);
          ctx.save();
          ctx.fillStyle = '#fb923c';
          ctx.font = '600 10px monospace';
          ctx.fillText(cl.name, lblPt[0] - 24, lblPt[1] - 4);
          ctx.restore();
        }
      }
    }

    if (Array.isArray(M.toe_clamps)) {
      for (const tc of M.toe_clamps) {
        const released = tc.released_at_segment != null && fxCount >= tc.released_at_segment;
        if (released) continue;
        if (!useWebGL) {
          this._drawBox3D(
            ctx,
            project,
            tc.x_min, tc.x_max, tc.y_min, tc.y_max,
            zMin, tc.z_top,
            'rgba(217, 119, 6, 0.28)',
            '#f59e0b'
          );
        }
        const lblPt = project((tc.x_min + tc.x_max) * 0.5, (tc.y_min + tc.y_max) * 0.5, tc.z_top + 2);
        ctx.save();
        ctx.fillStyle = '#f59e0b';
        ctx.font = '600 10px monospace';
        ctx.fillText(tc.name || 'Toe Clamp', lblPt[0] - 26, lblPt[1] - 4);
        ctx.restore();
      }
    }

    // 5. 3D Toolpath Segments (toggleable via Toolpaths & Rapids buttons!)
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    ctx.save();
    for (let i = 0; i < drawLimit; i++) {
      const s = segs[i];
      if (s.kind === 'pause') continue;
      if (!s.collision && !this.showToolpaths) continue;
      if (s.kind === 'rapid' && !this.showRapids && !s.collision) continue;

      const isCurrent = i === fullCount && fullCount < total;
      const tEnd = isCurrent ? frac : 1;
      const p0 = project(s.from[0], s.from[1], s.from[2]);
      const p1 = project(
        lerp(s.from[0], s.to[0], tEnd),
        lerp(s.from[1], s.to[1], tEnd),
        lerp(s.from[2], s.to[2], tEnd)
      );

      ctx.beginPath();
      if (s.collision) {
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
      } else if (s.kind === 'probe') {
        ctx.strokeStyle = '#e879f9';
        ctx.lineWidth = 2.0;
        ctx.setLineDash([6, 3]);
      } else if (s.kind === 'rapid') {
        ctx.strokeStyle = 'rgba(245, 158, 11, 0.62)';
        ctx.lineWidth = 1.05;
        ctx.setLineDash([4, 4]);
      } else if (s.kind === 'drill') {
        ctx.strokeStyle = '#38bdf8';
        ctx.lineWidth = 1.7;
        ctx.setLineDash([]);
      } else {
        ctx.strokeStyle = '#22c55e';
        ctx.lineWidth = 1.5;
        ctx.setLineDash([]);
      }
      ctx.moveTo(p0[0], p0[1]);
      ctx.lineTo(p1[0], p1[1]);
      ctx.stroke();

      if (s.kind === 'probe') {
        ctx.fillStyle = '#22d3ee';
        ctx.beginPath();
        ctx.arc(p1[0], p1[1], 3.0, 0, Math.PI * 2);
        ctx.fill();
      }
    }
    ctx.restore();

    // 6. Animated Cylindrical Cutter OR 3D Ruby-Tip Touch Probe (hidden during M00/#3006 operator pause)
    if (activeSeg && activeSeg.kind !== 'pause' && (this.showToolpaths || this.playing || activeSeg.collision || activeSeg.kind === 'probe' || fullCount < total)) {
      const tInfo = setup.tools?.[activeSeg.tool_name];
      const isProbeSeg = activeSeg.kind === 'probe' || tInfo?.tool_type === 'touch_probe';

      if (isProbeSeg) {
        // Realistic 3D Touch Probe (dark Renishaw body + slim ceramic stylus + glowing ruby-red ball tip)
        const tipDia = Math.min(tInfo?.dia_mm || 6, 10);
        const ballR = Math.max(4.5, (tipDia * 0.5) * scale);
        const stylusLen = 34;
        const bodyLen = 28;
        const pTip = project(toolPos[0], toolPos[1], toolPos[2]);
        const pStylusTop = project(toolPos[0], toolPos[1], toolPos[2] + stylusLen);
        const pBodyTop = project(toolPos[0], toolPos[1], toolPos[2] + stylusLen + bodyLen);

        ctx.save();
        // Slim ceramic/steel probe stem
        ctx.strokeStyle = isDark ? '#e2e8f0' : '#475569';
        ctx.lineWidth = 2.6;
        ctx.lineCap = 'round';
        ctx.beginPath();
        ctx.moveTo(pTip[0], pTip[1]);
        ctx.lineTo(pStylusTop[0], pStylusTop[1]);
        ctx.stroke();

        // Cylindrical Renishaw-style probe head body
        ctx.strokeStyle = '#1e293b';
        ctx.lineWidth = Math.max(14, ballR * 3.0);
        ctx.lineCap = 'butt';
        ctx.beginPath();
        ctx.moveTo(pStylusTop[0], pStylusTop[1]);
        ctx.lineTo(pBodyTop[0], pBodyTop[1]);
        ctx.stroke();

        // Magenta/cyan status ring on probe head
        const pRingA = project(toolPos[0], toolPos[1], toolPos[2] + stylusLen + 5);
        const pRingB = project(toolPos[0], toolPos[1], toolPos[2] + stylusLen + 9);
        ctx.strokeStyle = '#e879f9';
        ctx.lineWidth = Math.max(15, ballR * 3.1);
        ctx.beginPath();
        ctx.moveTo(pRingA[0], pRingA[1]);
        ctx.lineTo(pRingB[0], pRingB[1]);
        ctx.stroke();

        // Ruby-red sphere stylus tip with specular highlight
        ctx.fillStyle = '#f43f5e';
        ctx.strokeStyle = '#fda4af';
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.arc(pTip[0], pTip[1], ballR, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        ctx.fillStyle = '#ffffff';
        ctx.beginPath();
        ctx.arc(pTip[0] - ballR * 0.3, pTip[1] - ballR * 0.3, Math.max(1.2, ballR * 0.28), 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      } else {
        const dia = tInfo?.dia_mm || 10;
        const fluteLen = tInfo?.flute_len_mm || Math.min(24, dia * 2.5);
        const reach = tInfo?.reach_mm || Math.max(fluteLen + 14, 35);
        const rPx = Math.max(3, (dia * 0.5) * scale);

        const pTip = project(toolPos[0], toolPos[1], toolPos[2]);
        const pFluteTop = project(toolPos[0], toolPos[1], toolPos[2] + fluteLen);
        const pShankTop = project(toolPos[0], toolPos[1], toolPos[2] + reach);
        const pHolderTop = project(toolPos[0], toolPos[1], toolPos[2] + reach + 16);

        ctx.save();
        ctx.strokeStyle = '#fbbf24';
        ctx.lineWidth = Math.max(3, rPx * 1.8);
        ctx.lineCap = 'butt';
        ctx.beginPath();
        ctx.moveTo(pTip[0], pTip[1]);
        ctx.lineTo(pFluteTop[0], pFluteTop[1]);
        ctx.stroke();

        ctx.strokeStyle = isDark ? '#94a3b8' : '#475569';
        ctx.lineWidth = Math.max(3, rPx * 1.7);
        ctx.beginPath();
        ctx.moveTo(pFluteTop[0], pFluteTop[1]);
        ctx.lineTo(pShankTop[0], pShankTop[1]);
        ctx.stroke();

        ctx.strokeStyle = isDark ? '#334155' : '#1e293b';
        ctx.lineWidth = Math.max(10, rPx * 2.8);
        ctx.beginPath();
        ctx.moveTo(pShankTop[0], pShankTop[1]);
        ctx.lineTo(pHolderTop[0], pHolderTop[1]);
        ctx.stroke();

        ctx.fillStyle = activeSeg.collision ? '#ef4444' : '#38bdf8';
        ctx.beginPath();
        ctx.arc(pTip[0], pTip[1], 3.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();
      }
    }

    // 6b. 3D Work Offset Origin & Multi-Setup Datum Reference Markers (Bore, Edge/G68, Dowel Pin, Vise Stop, Soft Jaw)
    this._drawMillDatumOverlays(ctx, project, M, fxCount, isDark);

    // 7. Pulsing Red 3D Crash Markers
    const setupColls = (this.simulation.collisions || []).filter(
      (c) => c.setup_index === setup.setup_index
    );
    for (const c of setupColls) {
      const p = project(c.x || 0, c.y || 0, c.z || 0);
      this._drawCrashMarker(ctx, W, H, p[0], p[1], c, isDark);
    }

    // 8. Mini XYZ Triad
    this._drawAxesTriad(ctx, 42, H - 62, cosY, sinY, cosP, sinP);
  }

  _drawDatumPill(ctx, x, y, text, accentColor, isDark) {
    if (!text) return;
    ctx.save();
    ctx.font = '700 10px monospace';
    const w = ctx.measureText(text).width + 12;
    const h = 17;
    const rx = x + 8;
    const ry = y - h - 4;
    ctx.fillStyle = isDark ? 'rgba(9, 14, 24, 0.90)' : 'rgba(255, 255, 255, 0.94)';
    ctx.strokeStyle = accentColor;
    ctx.lineWidth = 1.1;
    ctx.beginPath();
    ctx.roundRect(rx, ry, w, h, 4);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = accentColor;
    ctx.fillText(text, rx + 6, ry + 12);
    ctx.restore();
  }

  _drawMillDatumOverlays(ctx, project, M, fullCount, isDark) {
    // 1. Work Offset Origin Crosshairs + Badge (G54 / G55 / G56 at 0,0,0)
    const wo = M.work_offset || M.handoff?.work_offset;
    if (wo) {
      const p0 = project(0, 0, 0);
      const px = project(7, 0, 0);
      const py = project(0, 7, 0);
      const pz = project(0, 0, 7);
      ctx.save();
      ctx.lineWidth = 1.7;
      ctx.strokeStyle = '#f87171';
      ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(px[0], px[1]); ctx.stroke();
      ctx.strokeStyle = '#4ade80';
      ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(py[0], py[1]); ctx.stroke();
      ctx.strokeStyle = '#38bdf8';
      ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(pz[0], pz[1]); ctx.stroke();

      ctx.fillStyle = '#22d3ee';
      ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      ctx.arc(p0[0], p0[1], 3.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();

      this._drawDatumPill(ctx, p0[0], p0[1], `${wo} (0,0,0)`, isDark ? '#38bdf8' : '#0284c7', isDark);
    }

    // 2. Active 3D Universal Datum Reference Markers
    if (!Array.isArray(M.datum_markers) || M.datum_markers.length === 0) return;

    const drawRing3D = (cxR, cyR, czR, radius, accent, glow, segsN = 32) => {
      ctx.save();
      ctx.beginPath();
      for (let k = 0; k <= segsN; k++) {
        const ang = (k / segsN) * Math.PI * 2;
        const pt = project(cxR + Math.cos(ang) * radius, cyR + Math.sin(ang) * radius, czR);
        if (k === 0) ctx.moveTo(pt[0], pt[1]);
        else ctx.lineTo(pt[0], pt[1]);
      }
      ctx.strokeStyle = glow;
      ctx.lineWidth = 5.0;
      ctx.stroke();
      ctx.strokeStyle = accent;
      ctx.lineWidth = 1.9;
      ctx.stroke();

      const pc = project(cxR, cyR, czR);
      ctx.strokeStyle = accent;
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(pc[0] - 5, pc[1]); ctx.lineTo(pc[0] + 5, pc[1]);
      ctx.moveTo(pc[0], pc[1] - 5); ctx.lineTo(pc[0], pc[1] + 5);
      ctx.stroke();
      ctx.restore();
    };

    for (const dm of M.datum_markers) {
      if (dm.active_from_segment != null && fullCount < dm.active_from_segment) continue;
      const x = Number(dm.x) || 0;
      const y = Number(dm.y) || 0;
      const z = Number(dm.z) || 0;
      const kind = dm.kind || 'corner';

      if (kind === 'two_hole_angle') {
        const x2 = dm.x2 != null ? Number(dm.x2) : x + 40;
        const y2 = dm.y2 != null ? Number(dm.y2) : y;
        const rA = Math.max(2.0, (Number(dm.dia) || 16) * 0.5);
        const rB = Math.max(2.0, (Number(dm.dia2 ?? dm.dia) || 16) * 0.5);

        // Glowing cyan/emerald rings around BOTH Feature A and Feature B
        drawRing3D(x, y, z + 0.18, rA, '#22d3ee', 'rgba(34, 211, 238, 0.34)');
        drawRing3D(x2, y2, z + 0.18, rB, '#34d399', 'rgba(52, 211, 153, 0.34)');

        // Connecting dashed magenta Hole A -> Hole B angular rotation axis
        const pA = project(x, y, z + 0.22);
        const pB = project(x2, y2, z + 0.22);
        ctx.save();
        ctx.strokeStyle = 'rgba(232, 121, 249, 0.32)';
        ctx.lineWidth = 5.0;
        ctx.beginPath(); ctx.moveTo(pA[0], pA[1]); ctx.lineTo(pB[0], pB[1]); ctx.stroke();

        ctx.strokeStyle = '#e879f9';
        ctx.lineWidth = 2.0;
        ctx.setLineDash([7, 4]);
        ctx.beginPath(); ctx.moveTo(pA[0], pA[1]); ctx.lineTo(pB[0], pB[1]); ctx.stroke();
        ctx.setLineDash([]);

        // Midpoint highlight dot
        const midX = (x + x2) * 0.5;
        const midY = (y + y2) * 0.5;
        const pMid = project(midX, midY, z + 0.24);
        ctx.fillStyle = '#e879f9';
        ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.arc(pMid[0], pMid[1], 4.0, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.restore();

        const lbl = dm.g68_active
          ? `${dm.label || 'Hole A → Hole B'} · G68 ROTATION`
          : (dm.label || 'Hole A → Hole B');
        this._drawDatumPill(ctx, pMid[0], pMid[1] + 22, lbl, '#e879f9', isDark);
      } else if (kind === 'bore' || kind === 'dowel_pin' || kind === 'boss') {
        const defaultDia = kind === 'dowel_pin' ? 8 : kind === 'boss' ? 20 : 12;
        const radius = Math.max(1.5, ((Number(dm.dia) || defaultDia) * 0.5) + (kind === 'dowel_pin' ? 0.5 : 0));
        const accent = (kind === 'dowel_pin' || kind === 'boss') ? '#34d399' : '#22d3ee';
        const glow = (kind === 'dowel_pin' || kind === 'boss') ? 'rgba(52, 211, 153, 0.32)' : 'rgba(34, 211, 238, 0.32)';
        drawRing3D(x, y, z + 0.15, radius, accent, glow);

        const edgePt = project(x + radius, y, z + 0.15);
        const fallback = kind === 'dowel_pin' ? 'Dowel Pin' : kind === 'boss' ? 'Datum Boss' : 'Datum Bore';
        this._drawDatumPill(ctx, edgePt[0], edgePt[1], dm.label || fallback, accent, isDark);
      } else if (kind === 'rect_web' || kind === 'rect_pocket') {
        const hw = Math.max(2.0, (Number(dm.w) || 40) * 0.5);
        const hh = Math.max(2.0, (Number(dm.h) || 30) * 0.5);
        const accent = kind === 'rect_web' ? '#34d399' : '#22d3ee';
        const glow = kind === 'rect_web' ? 'rgba(52, 211, 153, 0.30)' : 'rgba(34, 211, 238, 0.30)';
        const c0 = project(x - hw, y - hh, z + 0.2);
        const c1 = project(x + hw, y - hh, z + 0.2);
        const c2 = project(x + hw, y + hh, z + 0.2);
        const c3 = project(x - hw, y + hh, z + 0.2);

        ctx.save();
        ctx.beginPath();
        ctx.moveTo(c0[0], c0[1]);
        ctx.lineTo(c1[0], c1[1]);
        ctx.lineTo(c2[0], c2[1]);
        ctx.lineTo(c3[0], c3[1]);
        ctx.closePath();
        ctx.strokeStyle = glow;
        ctx.lineWidth = 5.0;
        ctx.stroke();
        ctx.strokeStyle = accent;
        ctx.lineWidth = 1.9;
        ctx.stroke();

        // 4 cardinal touch dots on web/pocket walls
        const touches = [
          project(x - hw, y, z + 0.2),
          project(x + hw, y, z + 0.2),
          project(x, y - hh, z + 0.2),
          project(x, y + hh, z + 0.2),
        ];
        for (const tp of touches) {
          ctx.fillStyle = '#e879f9';
          ctx.beginPath(); ctx.arc(tp[0], tp[1], 3.2, 0, Math.PI * 2); ctx.fill();
        }
        ctx.restore();

        this._drawDatumPill(ctx, c2[0], c2[1], dm.label || (kind === 'rect_web' ? 'Web Datum' : 'Pocket Datum'), accent, isDark);
      } else if (kind === 'arc_three_point') {
        const radius = Math.max(3.0, (Number(dm.dia) || 30) * 0.5);
        const a0 = -Math.PI / 3;
        const aSpan = (2 * Math.PI) / 3;
        const stepsN = 20;

        ctx.save();
        ctx.beginPath();
        for (let k = 0; k <= stepsN; k++) {
          const ang = a0 + (k / stepsN) * aSpan;
          const pt = project(x + Math.cos(ang) * radius, y + Math.sin(ang) * radius, z + 0.2);
          if (k === 0) ctx.moveTo(pt[0], pt[1]);
          else ctx.lineTo(pt[0], pt[1]);
        }
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.34)';
        ctx.lineWidth = 5.0;
        ctx.stroke();
        ctx.strokeStyle = '#22d3ee';
        ctx.lineWidth = 2.0;
        ctx.stroke();

        // 3 glowing touch-point dots along arc
        for (const frac of [0, 0.5, 1]) {
          const ang = a0 + frac * aSpan;
          const pt = project(x + Math.cos(ang) * radius, y + Math.sin(ang) * radius, z + 0.2);
          ctx.fillStyle = '#e879f9';
          ctx.strokeStyle = '#22d3ee';
          ctx.lineWidth = 1.5;
          ctx.beginPath(); ctx.arc(pt[0], pt[1], 3.8, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        }
        ctx.restore();

        const pLbl = project(x + radius, y, z + 0.2);
        this._drawDatumPill(ctx, pLbl[0], pLbl[1], dm.label || '3-Pt Arc Datum', '#22d3ee', isDark);
      } else if (kind === 'slot_center') {
        const sw = Number(dm.w) || 24;
        const sh = Number(dm.h) || 10;
        const horiz = sw >= sh;
        const halfLen = Math.max(sw, sh) * 0.5;
        const halfWid = Math.min(sw, sh) * 0.5;
        const pL0 = horiz ? project(x - halfLen, y, z + 0.2) : project(x, y - halfLen, z + 0.2);
        const pL1 = horiz ? project(x + halfLen, y, z + 0.2) : project(x, y + halfLen, z + 0.2);
        const pW0 = horiz ? project(x, y - halfWid, z + 0.2) : project(x - halfWid, y, z + 0.2);
        const pW1 = horiz ? project(x, y + halfWid, z + 0.2) : project(x + halfWid, y, z + 0.2);

        ctx.save();
        ctx.strokeStyle = '#22d3ee';
        ctx.lineWidth = 2.0;
        ctx.setLineDash([6, 3]);
        ctx.beginPath(); ctx.moveTo(pL0[0], pL0[1]); ctx.lineTo(pL1[0], pL1[1]); ctx.stroke();
        ctx.setLineDash([]);

        ctx.strokeStyle = '#e879f9';
        ctx.lineWidth = 1.8;
        ctx.beginPath(); ctx.moveTo(pW0[0], pW0[1]); ctx.lineTo(pW1[0], pW1[1]); ctx.stroke();
        for (const tp of [pW0, pW1]) {
          ctx.fillStyle = '#e879f9';
          ctx.beginPath(); ctx.arc(tp[0], tp[1], 3.4, 0, Math.PI * 2); ctx.fill();
        }
        ctx.restore();

        const lbl = dm.g68_active
          ? `${dm.label || 'Slot Center'} · G68 ROTATION`
          : (dm.label || 'Slot Center');
        this._drawDatumPill(ctx, pL1[0], pL1[1], lbl, '#22d3ee', isDark);
      } else if (kind === 'edge_angle') {
        const x2 = dm.x2 != null ? Number(dm.x2) : x + 20;
        const y2 = dm.y2 != null ? Number(dm.y2) : y;
        const pA = project(x, y, z + 0.2);
        const pB = project(x2, y2, z + 0.2);

        ctx.save();
        // Outer glow line
        ctx.strokeStyle = 'rgba(232, 121, 249, 0.34)';
        ctx.lineWidth = 5.5;
        ctx.beginPath(); ctx.moveTo(pA[0], pA[1]); ctx.lineTo(pB[0], pB[1]); ctx.stroke();

        // Core probed-edge vector
        ctx.strokeStyle = '#e879f9';
        ctx.lineWidth = 2.0;
        ctx.setLineDash([6, 3]);
        ctx.beginPath(); ctx.moveTo(pA[0], pA[1]); ctx.lineTo(pB[0], pB[1]); ctx.stroke();
        ctx.setLineDash([]);

        // Two probed touch-point dots
        for (const pt of [pA, pB]) {
          ctx.fillStyle = '#22d3ee';
          ctx.strokeStyle = '#e879f9';
          ctx.lineWidth = 1.6;
          ctx.beginPath();
          ctx.arc(pt[0], pt[1], 4.0, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
        }
        ctx.restore();

        const mx = (pA[0] + pB[0]) * 0.5;
        const my = (pA[1] + pB[1]) * 0.5;
        const lbl = dm.g68_active
          ? `${dm.label || 'Probed Edge'} · G68 ROTATION`
          : (dm.label || 'Probed Edge');
        this._drawDatumPill(ctx, mx, my, lbl, '#e879f9', isDark);
      } else {
        // vise_stop, corner, soft_jaw
        const p = project(x, y, z + 0.2);
        const accent = kind === 'vise_stop' ? '#f59e0b' : kind === 'soft_jaw' ? '#38bdf8' : '#22d3ee';

        ctx.save();
        ctx.strokeStyle = accent;
        ctx.fillStyle = accent;
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.moveTo(p[0], p[1] - 6);
        ctx.lineTo(p[0] + 6, p[1]);
        ctx.lineTo(p[0], p[1] + 6);
        ctx.lineTo(p[0] - 6, p[1]);
        ctx.closePath();
        ctx.stroke();

        ctx.beginPath();
        ctx.arc(p[0], p[1], 2.2, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();

        this._drawDatumPill(ctx, p[0], p[1], dm.label || kind.replace(/_/g, ' '), accent, isDark);
      }
    }
  }

  _renderMill2DFallback(ctx, project, heights, M, cosY, sinY, isDark) {
    const [xMin, yMin, zMin] = M.stock_min;
    const [xMax, yMax, zMax] = M.stock_max;
    const nx = M.nx;
    const ny = M.ny;
    const step = Math.max(1, Math.floor(Math.max(nx, ny) / 48));
    const dx = (xMax - xMin) / nx;
    const dy = (yMax - yMin) / ny;
    const zSpan = Math.max(1, zMax - zMin);

    const xInc = sinY >= 0 ? step : -step;
    const yInc = cosY >= 0 ? step : -step;
    const ixStart = xInc > 0 ? 0 : nx - step;
    const iyStart = yInc > 0 ? 0 : ny - step;

    ctx.save();
    for (let iy = iyStart; yInc > 0 ? iy < ny : iy >= 0; iy += yInc) {
      const y0 = yMin + iy * dy;
      const y1 = yMin + Math.min(ny, iy + step) * dy;
      for (let ix = ixStart; xInc > 0 ? ix < nx : ix >= 0; ix += xInc) {
        const x0 = xMin + ix * dx;
        const x1 = xMin + Math.min(nx, ix + step) * dx;
        const z = heights[iy * nx + ix];
        const norm = clamp((z - zMin) / zSpan, 0, 1);
        const r = Math.round(lerp(60, 195, norm));
        const g = Math.round(lerp(110, 215, norm));
        const b = Math.round(lerp(155, 232, norm));
        const p00 = project(x0, y0, z);
        const p10 = project(x1, y0, z);
        const p11 = project(x1, y1, z);
        const p01 = project(x0, y1, z);
        ctx.fillStyle = `rgb(${r},${g},${b})`;
        ctx.beginPath();
        ctx.moveTo(p00[0], p00[1]);
        ctx.lineTo(p10[0], p10[1]);
        ctx.lineTo(p11[0], p11[1]);
        ctx.lineTo(p01[0], p01[1]);
        ctx.closePath();
        ctx.fill();
      }
    }
    ctx.restore();
  }

  _drawBox3D(ctx, project, x0, x1, y0, y1, z0, z1, fill, stroke) {
    const v = [
      project(x0, y0, z0), project(x1, y0, z0), project(x1, y1, z0), project(x0, y1, z0),
      project(x0, y0, z1), project(x1, y0, z1), project(x1, y1, z1), project(x0, y1, z1),
    ];
    const faces = [
      [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7],
    ];
    ctx.save();
    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 1;
    for (const f of faces) {
      ctx.beginPath();
      ctx.moveTo(v[f[0]][0], v[f[0]][1]);
      ctx.lineTo(v[f[1]][0], v[f[1]][1]);
      ctx.lineTo(v[f[2]][0], v[f[2]][1]);
      ctx.lineTo(v[f[3]][0], v[f[3]][1]);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    ctx.restore();
  }

  _drawWireBox3D(ctx, project, x0, x1, y0, y1, z0, z1, stroke) {
    const v = [
      project(x0, y0, z0), project(x1, y0, z0), project(x1, y1, z0), project(x0, y1, z0),
      project(x0, y0, z1), project(x1, y0, z1), project(x1, y1, z1), project(x0, y1, z1),
    ];
    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
    ctx.save();
    ctx.strokeStyle = stroke;
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (const [a, b] of edges) {
      ctx.moveTo(v[a][0], v[a][1]);
      ctx.lineTo(v[b][0], v[b][1]);
    }
    ctx.stroke();
    ctx.restore();
  }

  _drawAxesTriad(ctx, ox, oy, cosY, sinY, cosP, sinP) {
    const len = 22;
    const axes = [
      { vec: [1, 0, 0], color: '#f87171', label: 'X' },
      { vec: [0, 1, 0], color: '#4ade80', label: 'Y' },
      { vec: [0, 0, 1], color: '#38bdf8', label: 'Z' },
    ];
    ctx.save();
    ctx.font = '700 10px monospace';
    for (const a of axes) {
      const [rx, ry, rz] = a.vec;
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      const y2 = y1 * sinP + rz * cosP;
      const ex = ox + x1 * len;
      const ey = oy - y2 * len;
      ctx.strokeStyle = a.color;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(ex, ey);
      ctx.stroke();
      ctx.fillStyle = a.color;
      ctx.fillText(a.label, ex + 2, ey + 3);
    }
    ctx.restore();
  }

  _drawCrashMarker(ctx, W, H, x, y, collision, isDark) {
    const pulse = 0.5 + 0.5 * Math.sin(this._pulsePhase);
    const outerR = 11 + pulse * 10;

    this._hitCrashBoxes.push({ x, y, r: 16, collision });

    ctx.save();
    ctx.strokeStyle = `rgba(239, 68, 68, ${(0.85 - pulse * 0.5).toFixed(2)})`;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(x, y, outerR, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    ctx.arc(x, y, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    ctx.stroke();

    const coordTxt =
      collision.dia != null
        ? `Ø${collision.dia.toFixed(1)} Z${(collision.z || 0).toFixed(1)}`
        : `X${(collision.x || 0).toFixed(1)} Y${(collision.y || 0).toFixed(1)} Z${(collision.z || 0).toFixed(1)}`;
    const title = `${collision.code} · ${collision.kind.replace(/_/g, ' ')}`;
    const sub = `L${collision.source_line} @ ${coordTxt}`;

    ctx.font = '700 11px monospace';
    const w1 = ctx.measureText(title).width;
    ctx.font = '10.5px monospace';
    const w2 = ctx.measureText(sub).width;
    const boxW = Math.max(w1, w2) + 16;
    const boxH = 34;

    let bx = x + 16;
    let by = y - boxH - 10;
    if (bx + boxW > W - 10) bx = x - boxW - 16;
    if (by < 48) by = y + 14;
    bx = clamp(bx, 10, W - boxW - 10);
    by = clamp(by, 48, H - boxH - 36);

    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(bx + (bx > x ? 0 : boxW), by + boxH * 0.5);
    ctx.stroke();

    ctx.fillStyle = isDark ? 'rgba(30, 10, 14, 0.94)' : 'rgba(254, 242, 242, 0.96)';
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(bx, by, boxW, boxH, 5);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = isDark ? '#fca5a5' : '#b91c1c';
    ctx.font = '700 11px monospace';
    ctx.fillText(title, bx + 8, by + 14);
    ctx.fillStyle = isDark ? '#e2e8f0' : '#450a0a';
    ctx.font = '10.5px monospace';
    ctx.fillText(sub, bx + 8, by + 27);
    ctx.restore();
  }
}
