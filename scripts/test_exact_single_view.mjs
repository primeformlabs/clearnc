#!/usr/bin/env node
/**
 * ClearNC v0.25.0 — Unified Physically Exact Single-View UI, Binary Frame Streaming,
 * Exact Measure Tool (Triangle-BVH + ExactFeatureIndex), and 3D STEP Deviation Tests.
 *
 * Zero external dependencies — runnable via `node scripts/test_exact_single_view.mjs`.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  ClearNCVisualizer,
  EXACT_FRAME_MAGIC,
  EXACT_FRAME_VERSION,
  EXACT_FRAME_FLAG_WATERTIGHT,
  EXACT_FRAME_FLAG_LATHE,
  EXACT_FRAME_FLAG_STEP_DEVIATION,
  parseExactFrameBinary,
} from '../web/clearnc-visualizer.js';

import {
  project3D,
  screenToRay3D,
  buildExactTriangleBvh,
  raycastExactTriangleBvh,
  normalizeExactFeatureIndex,
  snapToExactFeatures,
  MeasureController,
} from '../web/clearnc-measure.js';

import {
  encodeFloat32LEBase64,
  encodeUint32LEBase64,
  extractStepTrianglesFloat32,
  parseExactStepDeviationSummary,
} from '../web/clearnc-step-preview.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');
const webDir = path.join(repoRoot, 'web');

let passed = 0;
let failed = 0;

async function runTest(name, fn) {
  try {
    await fn();
    passed++;
    console.log(`  PASS  ${name}`);
  } catch (err) {
    failed++;
    console.error(`  FAIL  ${name}`);
    console.error(err);
  }
}

/**
 * Pack a valid frozen `ExactFrameBinary` (v1) buffer matching board #225 contract 1:1.
 */
function packExactFrameBinary({
  triFloats = [],
  edgeFloats = [],
  features = null,
  flags = EXACT_FRAME_FLAG_WATERTIGHT,
  volumeCm3 = 42.5,
  segIdx = 12,
  magic = EXACT_FRAME_MAGIC,
  version = EXACT_FRAME_VERSION,
} = {}) {
  const triData = triFloats instanceof Float32Array ? triFloats : new Float32Array(triFloats);
  const edgeData = edgeFloats instanceof Float32Array ? edgeFloats : new Float32Array(edgeFloats);
  const triCount = Math.floor(triData.length / 27);
  const edgeCount = Math.floor(edgeData.length / 12);
  const featBytes = features ? new TextEncoder().encode(JSON.stringify(features)) : new Uint8Array(0);

  const triBytes = triCount * 27 * 4;
  const edgeBytes = edgeCount * 12 * 4;
  const totalBytes = 32 + triBytes + edgeBytes + featBytes.length;
  const buf = new ArrayBuffer(totalBytes);
  const dv = new DataView(buf);
  dv.setUint32(0, magic, true);
  dv.setUint32(4, version, true);
  dv.setUint32(8, triCount, true);
  dv.setUint32(12, edgeCount, true);
  dv.setUint32(16, featBytes.length, true);
  dv.setUint32(20, flags, true);
  dv.setFloat32(24, volumeCm3, true);
  dv.setUint32(28, segIdx, true);

  if (triCount > 0) {
    new Float32Array(buf, 32, triCount * 27).set(triData.subarray(0, triCount * 27));
  }
  if (edgeCount > 0) {
    new Float32Array(buf, 32 + triBytes, edgeCount * 12).set(edgeData.subarray(0, edgeCount * 12));
  }
  if (featBytes.length > 0) {
    new Uint8Array(buf, 32 + triBytes + edgeBytes, featBytes.length).set(featBytes);
  }
  return buf;
}

/**
 * Helper to append a triangle (stride 9: x,y,z, nx,ny,nz, r,g,b) to an array.
 */
function pushTri(out, p0, p1, p2, normal, color = [0.78, 0.84, 0.90]) {
  for (const p of [p0, p1, p2]) {
    out.push(p[0], p[1], p[2], normal[0], normal[1], normal[2], color[0], color[1], color[2]);
  }
}

function makeCam({
  cx = 0, cy = 0, cz = 0,
  yaw = -0.66, pitch = 0.58,
  W = 1000, H = 700, span = 120, zoom = 1.0, panX = 0, panY = 0,
} = {}) {
  return {
    cx, cy, cz,
    cosY: Math.cos(yaw),
    sinY: Math.sin(yaw),
    cosP: Math.cos(pitch),
    sinP: Math.sin(pitch),
    scale: (Math.min(W, H) * 0.64 / span) * zoom,
    centerX: W * 0.5 + panX,
    centerY: H * 0.54 + panY,
  };
}

function createHarnessVisualizer() {
  let renderCount = 0;
  let chipSyncCount = 0;
  const hudHintEl = { textContent: '' };
  const mEngineTxtEl = { textContent: '' };
  const mEngineChipEl = {
    classList: {
      _set: new Set(),
      remove(c) { this._set.delete(c); },
      toggle(c, on) { if (on) this._set.add(c); else this._set.delete(c); },
    },
  };
  const stepMatchPill = { className: '', textContent: '' };
  const stepMatchCard = { style: { display: 'none' }, innerHTML: '' };
  const stepMatchWrap = { style: { display: 'none' } };
  const hostEl = {
    querySelector(sel) {
      if (sel === '[data-el="step-match-wrap"]') return stepMatchWrap;
      if (sel === '[data-el="step-match-pill"]') return stepMatchPill;
      if (sel === '[data-el="step-match-card"]') return stepMatchCard;
      return null;
    },
  };

  const viz = Object.create(ClearNCVisualizer.prototype);
  Object.assign(viz, {
    hostEl,
    hudHintEl,
    mEngineChipEl,
    mEngineTxtEl,
    scrubberEl: { value: '0' },
    gl: null,
    _glVbo: null,
    _glEdgeVbo: null,
    _glVertexCount: 0,
    _glEdgeCount: 0,
    _glMeshKey: '',
    _glFixtureKey: '',
    _glOverlayKey: '',
    _mobileMode: false,
    showMeasure: false,
    showTargetCad: false,
    showStepDiff: false,
    _stepDiffCardOpen: false,
    targetCadMesh: null,
    stepDeviation: null,
    theme: 'dark',
    simSource: 'plan',
    mill5View: 'machine',
    latheView: '3d',
    setupIdx: 0,
    playing: false,
    speed: 1,
    playPos: 0,
    _confirmedCheckpoints: new Set(),
    _activeCheckpointSegIdx: -1,
    _dismissedCheckpointSegIdx: -1,
    _pendingNextSetupIdx: -1,
    _exactClient: null,
    _exactSessionId: 0,
    _exactGen: 0,
    _exactFrame: null,
    _exactFrameSetupIdx: -1,
    _exactFrameKey: '',
    _exactAppliedKey: '',
    _exactInflight: false,
    _exactInflightKey: '',
    _exactPendingReq: null,
    _exactStepDevFrame: null,
    _exactStepDevSetupIdx: -1,
    _exactStepDevKey: '',
    _exactStepDevAppliedKey: '',
    _exactStepDevInflight: false,
    _exactStepDevPendingReq: null,
    _stepTrisCache: new WeakMap(),
    onStepDeviationChange: () => {},
    onSimSourceChange: () => {},
    simulation: {
      flavor: 'mill_3axis',
      setups: [
        { setup_index: 1, segments: new Array(20).fill({ kind: 'cut' }), mill: { nx: 64, ny: 64 } },
        { setup_index: 2, segments: new Array(15).fill({ kind: 'cut' }), mill: { nx: 64, ny: 64 } },
        { setup_index: 3, segments: new Array(10).fill({ kind: 'cut' }), mill: { nx: 64, ny: 64 } },
        { setup_index: 4, segments: new Array(8).fill({ kind: 'cut' }), mill: { nx: 64, ny: 64 } },
      ],
    },
    _syncPlayBtnLabel() {},
    _syncLegend() {},
    _syncMobileLayersBadge() {},
    _syncCheckpointPanel() {},
    _notifyCurrentStep() {},
    _syncMobileEngineChip() {
      chipSyncCount++;
      ClearNCVisualizer.prototype._syncMobileEngineChip.call(this);
    },
    render() {
      renderCount++;
      this._syncExactFrameIfNeeded();
    },
  });

  return {
    viz,
    getRenderCount: () => renderCount,
    getChipSyncCount: () => chipSyncCount,
    hudHintEl,
    mEngineTxtEl,
    stepMatchPill,
    stepMatchCard,
  };
}

console.log('Running ClearNC v0.25.0 Single Exact Physical View tests...');

// 1. UI Cleanup Contract: CAD Solid / Voxel Standard / High / Ultra completely removed
await runTest('CAD Solid / Voxel Standard / High / Ultra dropdowns & mobile quality pills are completely removed', () => {
  const vizJs = fs.readFileSync(path.join(webDir, 'clearnc-visualizer.js'), 'utf8');
  const studioJs = fs.readFileSync(path.join(webDir, 'clearnc-studio.js'), 'utf8');

  const forbiddenViz = [
    'data-el="render-mode"',
    'data-el="mill5-mode"',
    'Voxel: Standard',
    'Voxel: High',
    'Voxel: Ultra',
    'Volumetric: Standard',
    'Volumetric: High',
    'Volumetric: Ultra',
    'data-m-a-engine="cad"',
    'data-m-a-engine="voxel"',
    'data-m-a-res="standard"',
    'data-m-a-res="high"',
    'data-m-a-res="ultra"',
  ];
  for (const token of forbiddenViz) {
    assert.equal(vizJs.includes(token), false, `clearnc-visualizer.js must NOT contain removed UI control '${token}'`);
  }

  const forbiddenStudio = [
    'data-m-res="standard"',
    'data-m-res="high"',
    'data-m-res="ultra"',
    'Simulation Quality',
  ];
  for (const token of forbiddenStudio) {
    assert.equal(studioJs.includes(token), false, `clearnc-studio.js must NOT contain removed mobile quality pill '${token}'`);
  }

  // Calm physical readout & preserved essential controls
  assert.ok(vizJs.includes('Exact 3D'), 'visualizer must show calm Exact 3D physical readout');
  for (const keep of [
    'data-toggle="toolpaths"',
    'data-toggle="rapids"',
    'data-toggle="fixtures"',
    'data-toggle="stock"',
    'data-toggle="datums"',
    'data-toggle="measure"',
    'data-toggle="profiles"',
    'data-toggle="autopause"',
    'data-el="orient-part-btn"',
    'data-el="step-diff-btn"',
    'data-sim-source="plan"',
    'data-sim-source="gcode"',
    'data-sim-source="compare"',
  ]) {
    assert.ok(vizJs.includes(keep), `visualizer must preserve essential control '${keep}'`);
  }
});

// 2. Binary ExactFrameBinary zero-copy parsing & edge-case resilience
await runTest('parseExactFrameBinary parses frozen CNCE v1 header, zero-copy triData/edgeData, flags & feature_json', () => {
  const tris = [];
  pushTri(tris, [0, 0, 0], [10, 0, 0], [10, 10, 0], [0, 0, 1], [0.78, 0.84, 0.90]);
  pushTri(tris, [0, 0, 0], [10, 10, 0], [0, 10, 0], [0, 0, 1], [0.78, 0.84, 0.90]);
  const edges = [
    0, 0, 0, 0.1, 0.1, 0.1,
    10, 0, 0, 0.1, 0.1, 0.1,
  ];
  const feat = {
    planar_faces: [{ normal: [0, 0, 1], origin_mm: [0, 0, 0], area_mm2: 100, tag: 1 }],
    cylinders: [{ axis: [0, 0, 1], center_mm: [5, 5, 0], radius_mm: 4.55, axial_min_mm: -10, axial_max_mm: 0, is_bore: true, tag: 3 }],
    chamfers: [{ normal: [0, 0.70710678, 0.70710678], origin_mm: [5, 10, 0], bevel_angle_deg: 45, area_mm2: 4.2 }],
    crease_edges: [{ a_mm: [0, 0, 0], b_mm: [10, 0, 0], dihedral_deg: 90 }],
  };

  const buf = packExactFrameBinary({
    triFloats: tris,
    edgeFloats: edges,
    features: feat,
    flags: EXACT_FRAME_FLAG_WATERTIGHT,
    volumeCm3: 18.75,
    segIdx: 42,
  });

  const parsed = parseExactFrameBinary(buf);
  assert.ok(parsed, 'parsed frame must not be null');
  assert.equal(parsed.magic, 0x434e4345);
  assert.equal(parsed.version, 1);
  assert.equal(parsed.triCount, 2);
  assert.equal(parsed.edgeCount, 1);
  assert.equal(parsed.isWatertight, true);
  assert.equal(parsed.isLathe, false);
  assert.equal(parsed.hasStepDeviation, false);
  assert.ok(Math.abs(parsed.volumeCm3 - 18.75) < 1e-4);
  assert.equal(parsed.segIdx, 42);
  assert.equal(parsed.triData.length, 54);
  assert.equal(parsed.edgeData.length, 12);
  // Zero-copy check: Float32Array views directly alias the transferred ArrayBuffer!
  assert.equal(parsed.triData.buffer, buf);
  assert.equal(parsed.edgeData.buffer, buf);
  assert.equal(parsed.features.cylinders[0].radius_mm, 4.55);

  // Invalid magic & truncated buffers return null safely (never throw)
  const badMagic = packExactFrameBinary({ triFloats: tris, magic: 0xdeadbeef });
  assert.equal(parseExactFrameBinary(badMagic), null);
  assert.equal(parseExactFrameBinary(buf.slice(0, 16)), null);
  assert.equal(parseExactFrameBinary(buf.slice(0, 40)), null);
  assert.equal(parseExactFrameBinary(null), null);

  // Playback mode (featureJsonLen = 0)
  const fastBuf = packExactFrameBinary({ triFloats: tris, edgeFloats: edges, features: null, flags: EXACT_FRAME_FLAG_LATHE });
  const fastParsed = parseExactFrameBinary(fastBuf);
  assert.equal(fastParsed.features, null);
  assert.equal(fastParsed.isLathe, true);
});

// 3. Single-flight latest-frame coalescing, live playback, Pause/Stop immediate redraw & fallback
await runTest('Single-flight latest-frame coalescing drops stale scrub requests, Pause/Stop redraw immediately, and fallback works', async () => {
  const { viz, getRenderCount, getChipSyncCount, hudHintEl, mEngineTxtEl } = createHarnessVisualizer();

  // Graceful fallback when no exact session is bound
  assert.equal(viz._getActiveExactRenderFrame(0), null);

  const calls = [];
  const resolvers = [];
  let freedIds = [];

  const mockWasmClient = {
    evalExactFrame(sessionId, setupIdx, segIdx, frac, includeFeatures) {
      calls.push({ sessionId, setupIdx, segIdx, frac, includeFeatures });
      return new Promise((resolve) => {
        resolvers.push((vol) => {
          const tris = [];
          pushTri(tris, [0, 0, 0], [10, 0, 0], [0, 10, 0], [0, 0, 1]);
          resolve(packExactFrameBinary({
            triFloats: tris,
            volumeCm3: vol,
            segIdx,
            features: includeFeatures ? { planar_faces: [], cylinders: [], chamfers: [], crease_edges: [] } : null,
          }));
        });
      });
    },
    freeExactSession(id) {
      freedIds.push(id);
    },
  };

  // Start playing -> includeFeatures must be 0 during active playback
  viz.playing = true;
  viz.playPos = 1;
  viz.setExactSession(mockWasmClient, 77);
  assert.equal(calls.length, 1);
  assert.equal(calls[0].segIdx, 1);
  assert.equal(calls[0].includeFeatures, 0, 'active playback without Measure must request includeFeatures=0');

  // Fire 8 rapid scrubs while frame #1 is still in-flight -> single-flight coalescer must keep ONLY the latest (segIdx=9)!
  for (let s = 2; s <= 9; s++) {
    viz.playPos = s;
    viz._requestExactFrame();
  }
  assert.equal(calls.length, 1, 'in-flight guard must NOT dispatch overlapping requests');

  // Resolve frame #1 -> immediately dispatches ONLY segIdx=9 (frames 2..8 dropped!)
  resolvers.shift()(50.0);
  await new Promise((r) => setTimeout(r, 0));
  assert.equal(calls.length, 2, 'single-flight coalescer must dispatch only the latest pending request');
  assert.equal(calls[1].segIdx, 9);
  assert.ok(hudHintEl.textContent.includes('Exact 3D · 50.00 cm³'), `unexpected readout: ${hudHintEl.textContent}`);
  assert.ok(mEngineTxtEl.textContent.includes('Exact 3D · 50.0 cm³'), `unexpected mobile chip: ${mEngineTxtEl.textContent}`);

  // Resolve frame #2 (segIdx=9)
  resolvers.shift()(33.25);
  await new Promise((r) => setTimeout(r, 0));
  assert.equal(viz._exactFrame.segIdx, 9);
  assert.ok(hudHintEl.textContent.includes('Exact 3D · 33.25 cm³'));

  // Pause while playing -> immediate redraw AND includeFeatures=1 request!
  const rendersBeforePause = getRenderCount();
  const chipsBeforePause = getChipSyncCount();
  viz.pause();
  assert.equal(viz.playing, false);
  assert.ok(getRenderCount() > rendersBeforePause, 'pause() must immediately trigger redraw');
  assert.ok(getChipSyncCount() > chipsBeforePause, 'pause() must immediately sync mobile chip');
  assert.equal(calls.length, 3, 'pause() must fetch exact features (includeFeatures=1) for Measure precision');
  assert.equal(calls[2].includeFeatures, 1);
  resolvers.shift()(33.25);
  await new Promise((r) => setTimeout(r, 0));
  assert.ok(viz._exactFrame.features !== null);

  // Stop -> resets to playPos=0 and fetches segIdx=0 with includeFeatures=1
  viz.stop();
  assert.equal(viz.playPos, 0);
  assert.equal(calls.length, 4);
  assert.equal(calls[3].segIdx, 0);
  assert.equal(calls[3].includeFeatures, 1);
  resolvers.shift()(64.0);
  await new Promise((r) => setTimeout(r, 0));

  // Teardown frees WASM session and clears cached frames
  viz.clearExactSession();
  assert.deepEqual(freedIds, [77]);
  assert.equal(viz._exactSessionId, 0);
  assert.equal(viz._getActiveExactRenderFrame(0), null);
});

// 4. Exact Measure Tool: Triangle-BVH raycaster + ExactFeatureIndex bore/chamfer/plane/edge/fixture snapping
await runTest('Exact Measure Tool BVH raycast + bore Ø9.100mm snap + 45° chamfer Angle mode + fixture snap', () => {
  // Build a synthetic exact mesh:
  // - Top planar face at Z=0 on X:[0..40], Y:[0..40]
  // - Camera-facing 45° front chamfer bevel along Y:[0..-2], Z:[0..-2] (normal [0, -1/sqrt(2), 1/sqrt(2)])
  // - Cylindrical bore wall centered at (20, 20), R=4.55 (Ø9.100mm), Z:[-15..0]
  const tris = [];
  pushTri(tris, [0, 0, 0], [40, 0, 0], [40, 40, 0], [0, 0, 1]);
  pushTri(tris, [0, 0, 0], [40, 40, 0], [0, 40, 0], [0, 0, 1]);

  const invSqrt2 = Math.SQRT1_2;
  pushTri(tris, [0, 0, 0], [0, -2, -2], [40, -2, -2], [0, -invSqrt2, invSqrt2]);
  pushTri(tris, [0, 0, 0], [40, -2, -2], [40, 0, 0], [0, -invSqrt2, invSqrt2]);

  // 24-segment bore barrel around (20, 20), R=4.55, Z in [-15, 0]
  const boreCx = 20, boreCy = 20, boreR = 4.55;
  const segs = 24;
  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2;
    const a1 = ((i + 1) / segs) * Math.PI * 2;
    const x0 = boreCx + Math.cos(a0) * boreR;
    const y0 = boreCy + Math.sin(a0) * boreR;
    const x1 = boreCx + Math.cos(a1) * boreR;
    const y1 = boreCy + Math.sin(a1) * boreR;
    const am = (a0 + a1) * 0.5;
    const n = [-Math.cos(am), -Math.sin(am), 0];
    pushTri(tris, [x0, y0, 0], [x1, y1, 0], [x1, y1, -15], n);
    pushTri(tris, [x0, y0, 0], [x1, y1, -15], [x0, y0, -15], n);
  }

  const triData = new Float32Array(tris);
  const triVertCount = triData.length / 9;
  const bvh = buildExactTriangleBvh(triData, triVertCount, 9);
  assert.ok(bvh.numTris === 4 + segs * 2);
  assert.ok(bvh.nodeCount >= 3, 'BVH must split into hierarchical nodes');

  const cam = makeCam({ cx: 20, cy: 20, cz: -5, yaw: -0.5, pitch: 0.72, span: 90 });
  const proj = (x, y, z) => project3D(cam, x, y, z);

  // Direct BVH raycast onto top face (10, 10, 0)
  const spTop = proj(10, 10, 0);
  const rayTop = screenToRay3D(cam, spTop[0], spTop[1]);
  const hitTop = raycastExactTriangleBvh(rayTop, triData, triVertCount, 9, null, 'mill3');
  assert.ok(hitTop, 'BVH must hit top planar face');
  assert.ok(Math.hypot(hitTop.x - 10, hitTop.y - 10, hitTop.z - 0) < 1e-3, `BVH hit accuracy error: ${hitTop.x},${hitTop.y},${hitTop.z}`);
  assert.ok(Math.abs(hitTop.normal[2] - 1) < 1e-4);

  // ExactFeatureIndex (Rust serde naming)
  const exactFeatures = {
    planar_faces: [
      { normal: [0, 0, 1], origin_mm: [20, 20, 0], area_mm2: 1600, tag: 1 },
    ],
    cylinders: [
      { axis: [0, 0, 1], center_mm: [20, 20, 0], radius_mm: 4.55, axial_min_mm: -15, axial_max_mm: 0, is_bore: true, tag: 3 },
    ],
    chamfers: [
      { normal: [0, -invSqrt2, invSqrt2], origin_mm: [20, -1, -1], bevel_angle_deg: 45.0, area_mm2: 113.1 },
    ],
    crease_edges: [
      { a_mm: [0, 0, 0], b_mm: [40, 0, 0], dihedral_deg: 135 },
      { a_mm: [0, 40, 0], b_mm: [40, 40, 0], dihedral_deg: 90 },
    ],
  };

  // Alias normalization check (`planes`/`edges` compatibility)
  const normAlias = normalizeExactFeatureIndex({
    planes: [{ normal: [0, 0, 1], origin: [0, 0, 0] }],
    edges: [{ a: [0, 0, 0], b: [10, 0, 0] }],
  });
  assert.equal(normAlias.planes.length, 1);
  assert.equal(normAlias.edges.length, 1);

  // Bore centerline & diameter Ø9.100mm snap
  const spBore = proj(20, 20, 0);
  const boreSnap = snapToExactFeatures({
    mx: spBore[0] + 2,
    my: spBore[1] - 1,
    projectFn: proj,
    exactFeatures,
    surfaceHit: hitTop,
    snapPx: 10,
    kind: 'mill3',
  });
  assert.ok(boreSnap, 'must snap to exact bore centerline');
  assert.equal(boreSnap.snapped, 'bore_center');
  assert.ok(boreSnap.targetLabel.includes('Ø9.100 mm'), `expected Ø9.100 mm in label, got '${boreSnap.targetLabel}'`);
  assert.ok(Math.hypot(boreSnap.x - 20, boreSnap.y - 20, boreSnap.z - 0) < 1e-4);

  // Chamfer 45° snap + Angle mode dihedral measurement via MeasureController!
  const mockViz = {
    canvas: { style: {} },
    hostEl: null,
    showMeasure: true,
    render() {},
    _updateChrome() {},
  };
  const mc = new MeasureController(mockViz);
  mc.active = true;
  mc.mode = 'angle';
  mc._scene = {
    kind: 'mill3',
    W: 1000,
    H: 700,
    isDark: true,
    cam,
    project: proj,
    M: {
      stock_min: [0, -2, -20],
      stock_max: [40, 40, 0],
      workholding_type: 'vise',
      jaw_top_z_mm: -4,
      front_jaw_y_mm: -2,
      rear_jaw_y_mm: 40,
      parallels_top_z_mm: -20,
    },
    fxCount: 10,
    showFixtures: true,
    exactTriData: triData,
    exactTriVertCount: triVertCount,
    exactFeatures,
    exactFrameKeyObj: { id: 1 },
  };

  // Click 1: Planar top face at (15, 10, 0)
  const spTopPick = proj(15, 10, 0);
  mc.handleClick(spTopPick[0], spTopPick[1], 0);
  assert.equal(mc.angleLines.length, 1, 'planar top face must register as 1st angle plane/line');

  // Click 2: 45° front chamfer bevel at (20, -1, -1)
  const spChamf = proj(20, -1, -1);
  const chamfHit = mc.pickAt(spChamf[0], spChamf[1]);
  assert.ok(chamfHit, 'must hit 45° chamfer bevel');
  assert.equal(chamfHit.snapped, 'chamfer');
  assert.ok(chamfHit.targetLabel.includes('45.0°'), `expected Chamfer 45.0° label, got '${chamfHit.targetLabel}'`);

  mc.handleClick(spChamf[0], spChamf[1], 0);
  const st = mc.getState();
  assert.equal(mc.angleLines.length, 2, '2-plane click (top face + 45° chamfer) must complete angle measurement');
  assert.ok(st.angle, 'state.angle must be populated');
  assert.ok(
    Math.abs(st.angle.angleDeg - 45.0) < 0.05,
    `expected exact 45.0° chamfer angle, got ${st.angle.angleDeg}°`
  );

  // Fixture preservation check: clicking directly on front vise jaw picks fixture cleanly!
  mc.mode = 'distance';
  const spJaw = proj(20, -8, -4);
  const jawHit = mc.pickAt(spJaw[0], spJaw[1]);
  assert.ok(jawHit, 'must still raycast/snap to vise jaw fixture');
  assert.equal(jawHit.source, 'fixture', `expected fixture pick on vise jaw, got ${jawHit.source}`);
});

// 5. True 3D STEP Deviation Heatmap Across ALL Setups (Op 1..Op 4)
await runTest('3D STEP deviation extracts flat triangles, evaluates across Op 1..Op 4 & populates summary badge', async () => {
  const stepPositions = new Float32Array([
    0, 0, 0,
    50, 0, 0,
    50, 30, 0,
    0, 30, 0,
  ]);
  const stepIndices = new Uint32Array([0, 1, 2, 0, 2, 3]);
  const cadMesh = {
    frame: 'op1_datum',
    coordinate_convention: 'mill_op1_datum',
    positions_f32_b64: encodeFloat32LEBase64(stepPositions),
    indices_u32_b64: encodeUint32LEBase64(stepIndices),
  };

  const flatTris = extractStepTrianglesFloat32(cadMesh);
  assert.equal(flatTris.length, 18, '2 triangles = 18 floats');
  assert.equal(flatTris[0], 0);
  assert.equal(flatTris[3], 50);
  assert.equal(flatTris[7], 30);

  // Lathe axis mapping check (Z -> X)
  const latheTris = extractStepTrianglesFloat32(
    {
      pos_f32_b64: encodeFloat32LEBase64(new Float32Array([10, 0, -25, 10, 5, -25, 10, 0, 0])),
    },
    { axisMap: 'lathe_z_to_x' }
  );
  assert.equal(latheTris[0], -25);
  assert.equal(latheTris[1], 10);

  // Summary parser check (top-level & nested)
  const devTris = [];
  pushTri(devTris, [0, 0, 0], [50, 0, 0], [50, 30, 0], [0, 0, 1], [0.16, 0.80, 0.48]);
  const devBuf = packExactFrameBinary({
    triFloats: devTris,
    flags: EXACT_FRAME_FLAG_WATERTIGHT | EXACT_FRAME_FLAG_STEP_DEVIATION,
    volumeCm3: 24.1,
    segIdx: 10,
    features: {
      max_gouge_mm: 0.02,
      max_excess_mm: 0.08,
      mean_abs_mm: 0.014,
      within_tol_pct: 98.6,
    },
  });
  const parsedDev = parseExactFrameBinary(devBuf);
  assert.equal(parsedDev.hasStepDeviation, true);
  const summary = parseExactStepDeviationSummary(parsedDev, { toleranceMm: 0.15, setupIdx: 2 });
  assert.equal(summary.available, true);
  assert.equal(summary.is3DExact, true);
  assert.equal(summary.setupIdx, 2);
  assert.ok(Math.abs(summary.withinTolPct - 98.6) < 1e-4);
  assert.ok(Math.abs(summary.maxGougeMm - 0.02) < 1e-4);
  assert.ok(Math.abs(summary.maxExcessMm - 0.08) < 1e-4);

  // End-to-end visualizer multi-setup 3D STEP deviation test across Op 1, Op 2, Op 3, Op 4
  const { viz, stepMatchPill } = createHarnessVisualizer();
  const devCalls = [];
  const mockClient = {
    evalExactFrame(_sid, _setup, seg) {
      return Promise.resolve(packExactFrameBinary({ triFloats: devTris, segIdx: seg }));
    },
    computeExactStepDeviation(sessionId, setupIdx, segIdx, stepTrisFloat32, tolMm) {
      devCalls.push({ sessionId, setupIdx, segIdx, triFloatsLen: stepTrisFloat32.length, tolMm });
      return Promise.resolve(packExactFrameBinary({
        triFloats: devTris,
        flags: EXACT_FRAME_FLAG_WATERTIGHT | EXACT_FRAME_FLAG_STEP_DEVIATION,
        volumeCm3: 24.1,
        segIdx,
        features: {
          step_deviation: {
            max_gouge_mm: setupIdx === 2 ? 0.02 : 0.0,
            max_excess_mm: 0.05 + setupIdx * 0.02,
            mean_abs_mm: 0.012,
            within_tol_pct: 99.1 - setupIdx * 0.4,
          },
        },
      }));
    },
    freeExactSession() {},
  };

  viz.targetCadMesh = cadMesh;
  viz.showStepDiff = true;
  viz.setExactSession(mockClient, 88);
  await new Promise((r) => setTimeout(r, 0));

  // Verify Op 1, Op 2, Op 3, Op 4 all invoke 3D STEP deviation and select the heatmap frame!
  for (const opIdx of [0, 1, 2, 3]) {
    viz.setupIdx = opIdx;
    viz.playPos = 5;
    viz._requestExactStepDeviation({ force: true });
    await new Promise((r) => setTimeout(r, 0));
    const active = viz._getActiveExactRenderFrame(opIdx);
    assert.ok(active && active.isDeviation, `Op ${opIdx + 1} must render 3D STEP deviation heatmap frame`);
    assert.ok(
      stepMatchPill.textContent.includes(`3D STEP (Op ${opIdx + 1})`),
      `HUD badge must display Op ${opIdx + 1} 3D STEP summary, got '${stepMatchPill.textContent}'`
    );
    assert.ok(stepMatchPill.textContent.includes('Gouge'), 'HUD badge must display max gouge');
    assert.ok(stepMatchPill.textContent.includes('Excess'), 'HUD badge must display max excess');
  }
  assert.ok(devCalls.some((c) => c.setupIdx === 2 && c.triFloatsLen === 18), 'Op 3 cross-axis setup must pass STEP triangles to WASM');
});

console.log(`Single Exact View tests: ${passed} passed, ${failed} failed`);
if (failed > 0) {
  process.exit(1);
}
