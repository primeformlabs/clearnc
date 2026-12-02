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
  float spec = pow(max(dot(N, normalize(L1 + V)), 0.0), 32.0) * 0.28;
  float hemi = 0.36 + 0.10 * N.y;
  vec3 lit = vColor * (hemi + d1 * 0.56 + d2 * 0.24) + vec3(spec);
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
      faceColor: isLight ? [0.58, 0.72, 0.85] : [0.54, 0.72, 0.88],
      edgeColor: isLight ? [0.12, 0.18, 0.24] : [0.10, 0.14, 0.18],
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
