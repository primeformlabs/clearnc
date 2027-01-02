#!/usr/bin/env node
/**
 * ClearNC v0.27.0 â€” Unified Physically Exact Single-View UI, Binary Frame Streaming,
 * Exact Measure Tool (Triangle-BVH + ExactFeatureIndex), and 3D STEP Deviation Tests.
 *
 * Zero external dependencies â€” runnable via `node scripts/test_exact_single_view.mjs`.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  buildLathe3DChuckJawsMesh,
} from '../web/clearnc-cad.js';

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
    _exactSessionLoading: false,
    _exactGen: 0,
    _exactFrame: null,
    _exactFrameSetupIdx: -1,
    _exactFrameKey: '',
    _exactAppliedKey: '',
    _exactInflight: false,
    _exactInflightKey: '',
    _exactPendingReq: null,
    _exactFailState: null,
    _exactStepDevFrame: null,
    _exactStepDevSetupIdx: -1,
    _exactStepDevKey: '',
    _exactStepDevAppliedKey: '',
    _exactStepDevInflight: false,
    _exactStepDevPendingReq: null,
    _stepTrisCache: new WeakMap(),
    _ncModalsCache: new Map(),
    _segModalsCache: new WeakMap(),
    _compareHeatmapCache: new WeakMap(),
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
    _syncDiagnosticToggle() {},
    _hideDiagTooltip() {},
    _resetMillCarveState() {},
    _disposeGlTileVbos() {},
    _setGcodeTextSource() {},
    _recomputeStepDeviation() {},
    _updateChrome() {
      this._syncExactReadoutBadge();
      this._syncMobileEngineChip();
    },
    _notifyCurrentStep() {},
    setCameraPreset() {},
    setResolution() {},
    resize() {},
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

console.log('Running ClearNC v0.27.0 Single Exact Physical View tests...');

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
  assert.ok(hudHintEl.textContent.includes('Exact 3D Â· 50.00 cmÂ³'), `unexpected readout: ${hudHintEl.textContent}`);
  assert.ok(mEngineTxtEl.textContent.includes('Exact 3D Â· 50.0 cmÂ³'), `unexpected mobile chip: ${mEngineTxtEl.textContent}`);

  // Resolve frame #2 (segIdx=9)
  resolvers.shift()(33.25);
  await new Promise((r) => setTimeout(r, 0));
  assert.equal(viz._exactFrame.segIdx, 9);
  assert.ok(hudHintEl.textContent.includes('Exact 3D Â· 33.25 cmÂ³'));

  // Pause while playing with Measure OFF -> immediate redraw AND ZERO redundant includeFeatures=1 tax!
  const rendersBeforePause = getRenderCount();
  const chipsBeforePause = getChipSyncCount();
  viz.pause();
  assert.equal(viz.playing, false);
  assert.ok(getRenderCount() > rendersBeforePause, 'pause() must immediately trigger redraw');
  assert.ok(getChipSyncCount() > chipsBeforePause, 'pause() must immediately sync mobile chip');
  assert.equal(calls.length, 2, 'pause() with showMeasure=false must NOT pay +1.9s includeFeatures=1 tax');
  assert.equal(viz._exactFrame.features, null, 'paused frame with Measure OFF must not extract features');

  // Stop while Measure OFF -> resets to playPos=0 and fetches segIdx=0 with includeFeatures=0
  viz.stop();
  assert.equal(viz.playPos, 0);
  assert.equal(calls.length, 3);
  assert.equal(calls[2].segIdx, 0);
  assert.equal(calls[2].includeFeatures, 0, 'stop() with showMeasure=false must request includeFeatures=0');
  resolvers.shift()(64.0);
  await new Promise((r) => setTimeout(r, 0));
  assert.equal(viz._exactFrame.features, null);

  // Toggle Measure Tool ON (false -> true) -> IMMEDIATELY triggers one exact frame refresh with includeFeatures=1!
  viz.setMeasureActive(true);
  assert.equal(viz.showMeasure, true);
  assert.equal(calls.length, 4, 'toggling Measure ON must immediately request exact features');
  assert.equal(calls[3].segIdx, 0);
  assert.equal(calls[3].includeFeatures, 1, 'Measure ON must request includeFeatures=1');
  resolvers.shift()(64.0);
  await new Promise((r) => setTimeout(r, 0));
  assert.ok(viz._exactFrame.features !== null, 'exact features must populate once Measure ON refresh completes');

  // Toggle Measure Tool back OFF -> subsequent scrubs go back to fast includeFeatures=0
  viz.setMeasureActive(false);
  assert.equal(viz.showMeasure, false);
  viz.playPos = 4;
  viz._requestExactFrame();
  assert.equal(calls.length, 5);
  assert.equal(calls[4].includeFeatures, 0, 'paused scrub after Measure OFF must request includeFeatures=0');
  resolvers.shift()(58.0);
  await new Promise((r) => setTimeout(r, 0));

  // Teardown frees WASM session and clears cached frames
  viz.clearExactSession();
  assert.deepEqual(freedIds, [77]);
  assert.equal(viz._exactSessionId, 0);
  assert.equal(viz._getActiveExactRenderFrame(0), null);
});

// 4. Exact Measure Tool: Triangle-BVH raycaster + ExactFeatureIndex bore/chamfer/plane/edge/fixture snapping
await runTest('Exact Measure Tool BVH raycast + bore Ã˜9.100mm snap + 45Â° chamfer Angle mode + fixture snap', () => {
  // Build a synthetic exact mesh:
  // - Top planar face at Z=0 on X:[0..40], Y:[0..40]
  // - Camera-facing 45Â° front chamfer bevel along Y:[0..-2], Z:[0..-2] (normal [0, -1/sqrt(2), 1/sqrt(2)])
  // - Cylindrical bore wall centered at (20, 20), R=4.55 (Ã˜9.100mm), Z:[-15..0]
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

  // Bore centerline & diameter Ã˜9.100mm snap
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
  assert.ok(boreSnap.targetLabel.includes('Ã˜9.100 mm'), `expected Ã˜9.100 mm in label, got '${boreSnap.targetLabel}'`);
  assert.ok(Math.hypot(boreSnap.x - 20, boreSnap.y - 20, boreSnap.z - 0) < 1e-4);

  // Chamfer 45Â° snap + Angle mode dihedral measurement via MeasureController!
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

  // Click 2: 45Â° front chamfer bevel at (20, -1, -1)
  const spChamf = proj(20, -1, -1);
  const chamfHit = mc.pickAt(spChamf[0], spChamf[1]);
  assert.ok(chamfHit, 'must hit 45Â° chamfer bevel');
  assert.equal(chamfHit.snapped, 'chamfer');
  assert.ok(chamfHit.targetLabel.includes('45.0Â°'), `expected Chamfer 45.0Â° label, got '${chamfHit.targetLabel}'`);

  mc.handleClick(spChamf[0], spChamf[1], 0);
  const st = mc.getState();
  assert.equal(mc.angleLines.length, 2, '2-plane click (top face + 45Â° chamfer) must complete angle measurement');
  assert.ok(st.angle, 'state.angle must be populated');
  assert.ok(
    Math.abs(st.angle.angleDeg - 45.0) < 0.05,
    `expected exact 45.0Â° chamfer angle, got ${st.angle.angleDeg}Â°`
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

// 6. v0.25.1 A1: Dedicated exactWorker isolation â€” certify/compile NEVER starves Exact 3D RPCs
await runTest('Dedicated exactWorker isolates exact session/frame/deviation/free RPCs from blocked certify/compile worker', async () => {
  const prevWorker = globalThis.Worker;
  const createdWorkers = [];
  let releaseBlockedCertify = null;

  class MockWorker {
    constructor(url, opts) {
      this.url = String(url);
      this.opts = opts;
      this.listeners = new Map();
      this.messages = [];
      this.terminated = false;
      this.index = createdWorkers.length;
      createdWorkers.push(this);
    }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    }
    _emit(type, data) {
      for (const fn of this.listeners.get(type) || []) {
        fn({ data });
      }
    }
    postMessage(msg) {
      this.messages.push(msg);
      if (msg.type === 'init') {
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, ok: true }));
        return;
      }
      if (msg.type === 'certify') {
        // Intentionally hold certify blocked to simulate 10-second heavy certification on compilerWorker!
        releaseBlockedCertify = () => {
          const enc = new TextEncoder().encode(JSON.stringify({ ok: true, grade: 'A' }));
          this._emit('message', { type: 'result', id: msg.id, rawBuffer: enc.buffer });
        };
        return;
      }
      if (msg.type === 'exact_session_create') {
        queueMicrotask(() => this._emit('message', {
          type: 'result',
          id: msg.id,
          unsupported: false,
          sessionId: 42,
          setupCount: 4,
        }));
        return;
      }
      if (msg.type === 'exact_eval_frame') {
        const tris = [];
        pushTri(tris, [0, 0, 0], [10, 0, 0], [0, 10, 0], [0, 0, 1]);
        const buf = packExactFrameBinary({ triFloats: tris, volumeCm3: 91.5, segIdx: msg.payload.segIdx });
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, buffer: buf }));
        return;
      }
      if (msg.type === 'exact_step_deviation') {
        const tris = [];
        pushTri(tris, [0, 0, 0], [10, 0, 0], [0, 10, 0], [0, 0, 1]);
        const buf = packExactFrameBinary({
          triFloats: tris,
          flags: EXACT_FRAME_FLAG_WATERTIGHT | EXACT_FRAME_FLAG_STEP_DEVIATION,
          volumeCm3: 91.5,
          segIdx: msg.payload.segIdx,
        });
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, buffer: buf }));
        return;
      }
      if (msg.type === 'exact_session_free') {
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, ok: true }));
        return;
      }
    }
    terminate() {
      this.terminated = true;
    }
  }

  globalThis.Worker = MockWorker;
  const wasmMod = await import('../web/clearnc-wasm.js?v=0.30.3');
  try {
    wasmMod.terminateWorker();
    await wasmMod.initWasm();
    assert.equal(wasmMod.isUsingWorker(), true, 'compilerWorker must initialize');
    assert.equal(createdWorkers.length, 1, 'exactWorker must be lazily initialized only on first exact call');
    assert.equal(wasmMod.isUsingExactWorker(), false, 'exactWorker must not spawn before first exact RPC');

    // Block compilerWorker with a long-running certify RPC
    let certifyDone = false;
    const certifyPromise = wasmMod.certify({ source: 'program "p" {}' }).then((r) => {
      certifyDone = true;
      return r;
    });
    await new Promise((r) => setTimeout(r, 0));
    assert.equal(certifyDone, false, 'certify must still be blocked on compilerWorker');

    // Run full exact lifecycle WHILE certify is blocked on compilerWorker!
    const created = await wasmMod.createExactSession({ source: 'program "p" {}', mode: 'plan' });
    assert.equal(created.sessionId, 42);
    assert.equal(created.setupCount, 4);
    assert.equal(createdWorkers.length, 2, 'exactWorker must be a separate second Worker instance');
    assert.equal(wasmMod.isUsingExactWorker(), true);
    assert.ok(
      createdWorkers[1].url.includes('clearnc-compiler-worker.js'),
      `exactWorker must reuse clearnc-compiler-worker.js, got ${createdWorkers[1].url}`
    );

    const frameBuf = await wasmMod.evalExactFrame(42, 0, 5, 0, 0);
    const parsed = parseExactFrameBinary(frameBuf);
    assert.ok(parsed && Math.abs(parsed.volumeCm3 - 91.5) < 1e-4);

    const devBuf = await wasmMod.computeExactStepDeviation(42, 1, 5, new Float32Array([0, 0, 0, 1, 0, 0, 0, 1, 0]), 0.05);
    assert.ok(parseExactFrameBinary(devBuf)?.hasStepDeviation);

    await wasmMod.freeExactSession(42);

    // Certify is STILL blocked on compilerWorker â€” proving ZERO head-of-line starvation!
    assert.equal(certifyDone, false, 'exact RPCs must complete while certify is still blocked on compilerWorker');
    assert.deepEqual(
      createdWorkers[0].messages.map((m) => m.type),
      ['init', 'certify'],
      'compilerWorker must ONLY receive init & certify'
    );
    assert.deepEqual(
      createdWorkers[1].messages.map((m) => m.type),
      ['init', 'exact_session_create', 'exact_eval_frame', 'exact_step_deviation', 'exact_session_free'],
      'exactWorker must receive all exact 3D RPCs exclusively'
    );

    // Release certify and verify clean shutdown terminates BOTH workers
    releaseBlockedCertify();
    const certRes = await certifyPromise;
    assert.equal(certRes?.ok, true);

    wasmMod.terminateWorker();
    assert.equal(createdWorkers[0].terminated, true, 'terminateWorker must terminate compilerWorker');
    assert.equal(createdWorkers[1].terminated, true, 'terminateWorker must terminate exactWorker');
    assert.equal(wasmMod.isUsingExactWorker(), false);
  } finally {
    wasmMod.terminateWorker();
    if (prevWorker === undefined) {
      delete globalThis.Worker;
    } else {
      globalThis.Worker = prevWorker;
    }
  }
});

// 7. v0.25.1 A2 + A5: Honest HUD loading/fallback/volume readout, instant setup switch, and stale session clear on setSimulation
await runTest('HUD shows loadingâ€¦ before first exact frame, setup switch clears stale frame immediately, and setSimulation clears stale session', async () => {
  const { viz, hudHintEl, mEngineTxtEl } = createHarnessVisualizer();

  // Before exact session is started/loading, HUD must NOT misleadingly say "Exact 3D Â· 1 Âµm"
  viz._syncExactReadoutBadge();
  viz._syncMobileEngineChip();
  assert.equal(hudHintEl.textContent.includes('Exact 3D Â· 1 Âµm'), false, `fallback HUD must not claim Exact 3D Â· 1 Âµm: ${hudHintEl.textContent}`);
  assert.ok(hudHintEl.textContent.includes('Preview 3D'), `expected honest fallback label, got: ${hudHintEl.textContent}`);
  assert.equal(mEngineTxtEl.textContent, 'Preview 3D');

  // When exact session starts initializing -> HUD shows "Exact 3D Â· loadingâ€¦"
  viz.setExactSessionLoading(true);
  assert.ok(hudHintEl.textContent.includes('Exact 3D Â· loadingâ€¦'), `expected loading HUD, got: ${hudHintEl.textContent}`);
  assert.equal(mEngineTxtEl.textContent, 'Exact 3D Â· loadingâ€¦');

  const calls = [];
  const resolvers = [];
  const freed = [];
  const mockClient = {
    evalExactFrame(sessionId, setupIdx, segIdx, frac, includeFeatures) {
      calls.push({ sessionId, setupIdx, segIdx, frac, includeFeatures });
      return new Promise((resolve) => {
        resolvers.push((vol) => {
          const tris = [];
          pushTri(tris, [0, 0, 0], [10, 0, 0], [0, 10, 0], [0, 0, 1]);
          resolve(packExactFrameBinary({ triFloats: tris, volumeCm3: vol, segIdx }));
        });
      });
    },
    freeExactSession(id) {
      freed.push(id);
    },
  };

  // Bind session -> first frame in-flight -> HUD stays "Exact 3D Â· loadingâ€¦" until frame arrives
  viz.setExactSession(mockClient, 101);
  assert.equal(calls.length, 1);
  assert.equal(calls[0].setupIdx, 0);
  assert.equal(calls[0].includeFeatures, 0, 'initial paused frame with Measure OFF must pass includeFeatures=0');
  assert.ok(hudHintEl.textContent.includes('Exact 3D Â· loadingâ€¦'), `in-flight initial frame must show loadingâ€¦, got: ${hudHintEl.textContent}`);

  // Setup 1 exact frame arrives -> HUD updates to Exact 3D Â· 84.25 cmÂ³
  resolvers.shift()(84.25);
  await new Promise((r) => setTimeout(r, 0));
  assert.ok(hudHintEl.textContent.includes('Exact 3D Â· 84.25 cmÂ³'), `expected volume HUD, got: ${hudHintEl.textContent}`);
  assert.equal(mEngineTxtEl.textContent, 'Exact 3D Â· 84.3 cmÂ³');
  assert.ok(viz._getActiveExactRenderFrame(0), 'Setup 1 exact frame must be active');

  // Switch Setup 1 -> Setup 2 -> prior Setup 1 exact frame MUST clear immediately & fetch Setup 2 frame!
  viz.selectSetup(2);
  assert.equal(viz.setupIdx, 1);
  assert.equal(viz._exactFrame, null, 'switching to Setup 2 must immediately clear stale Setup 1 exact frame');
  assert.equal(viz._getActiveExactRenderFrame(0), null);
  assert.equal(viz._getActiveExactRenderFrame(1), null);
  assert.equal(calls.length, 2, 'switching to Setup 2 must immediately request Setup 2 exact frame');
  assert.equal(calls[1].setupIdx, 1);
  assert.equal(calls[1].segIdx, 15);
  assert.equal(calls[1].includeFeatures, 0);
  assert.ok(hudHintEl.textContent.includes('Exact 3D Â· loadingâ€¦'), `while Setup 2 frame is in-flight HUD must show loadingâ€¦, got: ${hudHintEl.textContent}`);

  // Setup 2 exact frame arrives -> renders Setup 2 exact mesh & HUD shows Setup 2 volume
  resolvers.shift()(61.5);
  await new Promise((r) => setTimeout(r, 0));
  assert.ok(viz._getActiveExactRenderFrame(1), 'Setup 2 exact frame must be active once loaded');
  assert.ok(hudHintEl.textContent.includes('Exact 3D Â· 61.50 cmÂ³'), `expected Setup 2 volume, got: ${hudHintEl.textContent}`);

  // Loading a different program via setSimulation() MUST immediately clear stale exact frame & free old session!
  const newProgramSim = {
    flavor: 'mill_3axis',
    setups: [
      { setup_index: 1, segments: new Array(6).fill({ kind: 'cut' }), mill: { nx: 32, ny: 32 } },
    ],
  };
  viz.setSimulation(newProgramSim);
  assert.deepEqual(freed, [101], 'setSimulation for a new program must immediately free prior exact session');
  assert.equal(viz._exactSessionId, 0, 'setSimulation must clear stale _exactSessionId');
  assert.equal(viz._exactFrame, null, 'setSimulation must clear stale _exactFrame');
  assert.equal(viz._getActiveExactRenderFrame(0), null, 'previous program exact mesh must NEVER render on new program');
});

// 8. v0.25.1 A2 + A3 + A5: Studio Tier-1 exact session start, exactReq forwarding & console.warn on unsupported/error
await runTest('Studio starts exact session on Tier-1 interactive compile, forwards tool_setup/prove_mode/safe_restart_blocks & warns on unsupported/error', async () => {
  const prevHTMLElement = globalThis.HTMLElement;
  const prevCustomElements = globalThis.customElements;
  const prevCustomEvent = globalThis.CustomEvent;
  const prevWorker = globalThis.Worker;
  const prevWarn = console.warn;

  if (typeof globalThis.HTMLElement === 'undefined') {
    globalThis.HTMLElement = class {};
  }
  if (typeof globalThis.customElements === 'undefined') {
    const reg = new Map();
    globalThis.customElements = {
      get: (k) => reg.get(k),
      define: (k, v) => reg.set(k, v),
    };
  }
  if (typeof globalThis.CustomEvent === 'undefined') {
    globalThis.CustomEvent = class CustomEvent {
      constructor(type, init = {}) {
        this.type = type;
        this.detail = init.detail;
      }
    };
  }

  let exactCreateBehavior = 'ok';
  const receivedCreatePayloads = [];
  const freedSessionIds = [];
  let nextMockSid = 300;
  const warnings = [];
  console.warn = (...args) => {
    warnings.push(args.join(' '));
  };

  class StudioMockWorker {
    constructor() {
      this.listeners = new Map();
    }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    }
    _emit(type, data) {
      for (const fn of this.listeners.get(type) || []) fn({ data });
    }
    postMessage(msg) {
      if (msg.type === 'init') {
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, ok: true }));
        return;
      }
      if (msg.type === 'exact_session_create') {
        receivedCreatePayloads.push(msg.payload);
        if (exactCreateBehavior === 'unsupported') {
          queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, unsupported: true, sessionId: 0, setupCount: 0 }));
        } else if (exactCreateBehavior === 'error') {
          queueMicrotask(() => this._emit('message', { type: 'error', id: msg.id, error: 'simulated exact trap' }));
        } else {
          const sid = ++nextMockSid;
          queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, unsupported: false, sessionId: sid, setupCount: 2 }));
        }
        return;
      }
      if (msg.type === 'exact_session_free') {
        freedSessionIds.push(msg.payload.sessionId);
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, ok: true }));
        return;
      }
    }
    terminate() {}
  }

  globalThis.Worker = StudioMockWorker;
  const wasmMod = await import('../web/clearnc-wasm.js?v=0.30.3');
  const { ClearNCStudioElement } = await import('../web/clearnc-studio.js');
  try {
    wasmMod.terminateWorker();

    const loadingStates = [];
    const boundSessions = [];
    let clearedCount = 0;
    const studio = Object.create(ClearNCStudioElement.prototype);
    Object.assign(studio, {
      _compileSeq: 1,
      _reqSeq: 1,
      _exactSessionSeq: 0,
      _exactSessionId: 0,
      _exactSessionMode: 'plan',
      _exactSessionCompileSeq: 0,
      _exactSessionStartedSeq: 0,
      _exactSessionStartedMode: 'plan',
      _exactSessionFailed: false,
      _lastAppliedCompileSeq: 0,
      _lastExactSessionReq: null,
      _optimizeToolChanges: true,
      _pickupMode: 'probe',
      _resolution: 'high',
      _proveMode: true,
      _safeRestartBlocks: null,
      _selectedGcodeSetup: null,
      _preserveVizPosOnNextFlush: false,
      _preserveVizResOnNextFlush: false,
      editor: { setDiagnostics() {}, setAutoDefaultsAudit() {} },
      visualizer: {
        simSource: 'plan',
        playing: false,
        setExactSessionLoading(on) { loadingStates.push(Boolean(on)); },
        setExactSession(_client, sid) { boundSessions.push(sid); },
        clearExactSession() { clearedCount++; },
        pause() {},
      },
      _buildToolSetupOptions() {
        return { include_all_tools: true, tool_referenced_overrides: { fm: true } };
      },
      _setCompileState() {},
      _setStatus() {},
      _getCompiledUsedTools() { return []; },
      _updateProgramHeader() {},
      _renderOptimizationBanner() {},
      _updateAllTabBadges() {},
      _updateCertificationBadge() {},
      _markAllPanelsDirty() {},
      _isRightPaneVisible() { return false; },
      _flushActivePanel() {},
      _runCertification() {},
      dispatchEvent() {},
    });

    // 1. Verify _buildExactSessionRequest forwards tool_setup, prove_mode, safe_restart_blocks
    const builtReq = studio._buildExactSessionRequest({
      source: 'program "bracket" {}',
      controller: 'haas_ngc',
      toolOffsets: null,
      toolSetup: { include_all_tools: true, tool_referenced_overrides: { t1: false } },
      mill3Post: { optional_stop_on_tool_change: true },
      compJson: { setup_card: { prove_mode: true } },
    });
    assert.deepEqual(builtReq.tool_setup, { include_all_tools: true, tool_referenced_overrides: { t1: false } });
    assert.equal(builtReq.prove_mode, true, 'exactReq must forward prove_mode');
    assert.equal(builtReq.safe_restart_blocks, true, 'prove_mode=true must default safe_restart_blocks=true when unset');

    // Explicit safe_restart_blocks=false overrides prove_mode default
    studio._safeRestartBlocks = false;
    const builtReq2 = studio._buildExactSessionRequest({ source: 'program "bracket" {}' });
    assert.equal(builtReq2.prove_mode, true);
    assert.equal(builtReq2.safe_restart_blocks, false);

    // 2. Verify Tier-1 interactive preview compile (isPreviewTier: true) DOES start exact session!
    const sim = { flavor: 'mill_3axis', setups: [{ setup_index: 1, segments: [] }] };
    studio._applyCompileResult(1, 'program "tier1" {}', { validation: { diagnostics: [] } }, { ok: true, simulation: sim }, sim, null, {
      isPreviewTier: true,
      preservePosition: false,
      controller: 'haas_ngc',
      toolSetup: { include_all_tools: false, tool_referenced_overrides: { fm: true } },
    });
    await new Promise((r) => setTimeout(r, 20));
    assert.equal(receivedCreatePayloads.length, 1, 'Tier-1 preview compile must start exact session immediately');
    assert.equal(studio._exactSessionId, 301);
    assert.deepEqual(boundSessions, [301]);
    assert.deepEqual(receivedCreatePayloads[0].tool_setup, {
      include_all_tools: false,
      tool_referenced_overrides: { fm: true },
    });
    assert.equal(receivedCreatePayloads[0].prove_mode, true);
    assert.equal(receivedCreatePayloads[0].safe_restart_blocks, false);

    // Tier-2 upgrade for the SAME seq=1 must NOT tear down or redundantly recreate exact session!
    studio._applyCompileResult(1, 'program "tier1" {}', { validation: { diagnostics: [] } }, { ok: true, simulation: sim }, sim, null, {
      isPreviewTier: false,
      preservePosition: true,
      controller: 'haas_ngc',
    });
    await new Promise((r) => setTimeout(r, 10));
    assert.equal(receivedCreatePayloads.length, 1, 'Tier-2 upgrade for same compileSeq must reuse live exact session');

    // 3. _teardownExactSession clears visualizer immediately & invalidates seq
    const seqBeforeTeardown = studio._exactSessionSeq;
    studio._teardownExactSession();
    assert.equal(studio._exactSessionId, 0);
    assert.ok(studio._exactSessionSeq > seqBeforeTeardown);
    assert.equal(clearedCount, 1);

    // 4. Unsupported WASM & runtime error must log console.warn('[ClearNC Exact3D] ...') and clear loading state
    exactCreateBehavior = 'unsupported';
    await studio._startExactSession(1, { source: 'program "u" {}' }, 'plan');
    assert.ok(
      warnings.some((w) => w.includes('[ClearNC Exact3D]') && w.includes('unsupported')),
      `expected unsupported console.warn, got: ${JSON.stringify(warnings)}`
    );
    assert.equal(loadingStates[loadingStates.length - 1], false, 'loading state must clear on unsupported');

    exactCreateBehavior = 'error';
    await studio._startExactSession(1, { source: 'program "e" {}' }, 'plan');
    assert.ok(
      warnings.some((w) => w.includes('[ClearNC Exact3D]') && w.includes('simulated exact trap')),
      `expected error console.warn, got: ${JSON.stringify(warnings)}`
    );
    assert.equal(loadingStates[loadingStates.length - 1], false, 'loading state must clear on error');
  } finally {
    console.warn = prevWarn;
    wasmMod.terminateWorker();
    if (prevWorker === undefined) delete globalThis.Worker;
    else globalThis.Worker = prevWorker;
    if (prevHTMLElement === undefined) delete globalThis.HTMLElement;
    else globalThis.HTMLElement = prevHTMLElement;
    if (prevCustomElements === undefined) delete globalThis.customElements;
    else globalThis.customElements = prevCustomElements;
    if (prevCustomEvent === undefined) delete globalThis.CustomEvent;
    else globalThis.CustomEvent = prevCustomEvent;
  }
});

// 9. v0.27.0 RC4: exactWorker watchdog timeout, auto-respawn, session rehydration & coalescing
await runTest('exactWorker watchdog timeout rejects cleanly, terminates/respawns worker, logs single warning & recovers next setup', async () => {
  const prevWorker = globalThis.Worker;
  const prevWarn = console.warn;
  const createdWorkers = [];
  const warnings = [];
  console.warn = (...args) => {
    warnings.push(args.join(' '));
  };

  let hangNextCreate = false;
  let hangSetupIdx = 1;
  let nextWorkerSessionId = 50;
  let holdEvalResolvers = null;

  class WatchdogMockWorker {
    constructor(url, opts) {
      this.url = String(url);
      this.opts = opts;
      this.listeners = new Map();
      this.messages = [];
      this.terminated = false;
      this.index = createdWorkers.length;
      createdWorkers.push(this);
    }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    }
    _emit(type, data) {
      if (this.terminated) return;
      for (const fn of this.listeners.get(type) || []) {
        fn({ data });
      }
    }
    postMessage(msg) {
      this.messages.push(msg);
      if (msg.type === 'init') {
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, ok: true }));
        return;
      }
      if (msg.type === 'exact_session_create') {
        if (hangNextCreate) {
          hangNextCreate = false;
          // Intentionally never respond to simulate wedged session create
          return;
        }
        const sid = nextWorkerSessionId++;
        queueMicrotask(() => this._emit('message', {
          type: 'result',
          id: msg.id,
          unsupported: false,
          sessionId: sid,
          setupCount: 4,
        }));
        return;
      }
      if (msg.type === 'exact_eval_frame') {
        if (msg.payload.setupIdx === hangSetupIdx) {
          // Intentionally never respond to simulate wedged WASM boolean on Setup 2
          return;
        }
        const reply = () => {
          const tris = [];
          pushTri(tris, [0, 0, 0], [10, 0, 0], [0, 10, 0], [0, 0, 1]);
          const vol = msg.payload.setupIdx === 0 ? 1727.28 : (msg.payload.setupIdx === 2 ? 1510.4 : 1320.0);
          const buf = packExactFrameBinary({ triFloats: tris, volumeCm3: vol, segIdx: msg.payload.segIdx });
          this._emit('message', { type: 'result', id: msg.id, buffer: buf });
        };
        if (holdEvalResolvers) {
          holdEvalResolvers.push(reply);
        } else {
          queueMicrotask(reply);
        }
        return;
      }
      if (msg.type === 'exact_session_free') {
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, ok: true }));
      }
    }
    terminate() {
      this.terminated = true;
    }
  }

  globalThis.Worker = WatchdogMockWorker;
  const wasmMod = await import('../web/clearnc-wasm.js?v=0.30.3');
  try {
    wasmMod.terminateWorker();
    wasmMod.setExactWorkerTimeouts(null);

    // Check default watchdog timeouts
    const defaults = wasmMod.getExactWorkerTimeouts();
    assert.equal(defaults.exact_eval_frame, 10000);
    assert.equal(defaults.exact_session_create, 30000);

    // Configure fast watchdog timeouts for unit test
    wasmMod.setExactWorkerTimeouts({ evalExactFrame: 35, createExactSession: 35 });

    await wasmMod.initWasm();
    const created = await wasmMod.createExactSession({ source: 'program "mocha03" {}', mode: 'plan' });
    assert.equal(created.sessionId, 50);
    assert.equal(createdWorkers.length, 2, 'compilerWorker + exactWorker #1');
    const exactWorker1 = createdWorkers[1];

    // Setup 1 works normally
    const s1Buf = await wasmMod.evalExactFrame(50, 0, 10, 0, 0);
    assert.ok(Math.abs(parseExactFrameBinary(s1Buf).volumeCm3 - 1727.28) < 1e-2);

    // Setup 2 hangs -> watchdog rejects cleanly, terminates exactWorker #1, respawns exactWorker #2, logs 1 warning
    warnings.length = 0;
    await assert.rejects(
      () => wasmMod.evalExactFrame(50, 1, 3380, 0, 0),
      (err) => {
        assert.equal(err.code, 'EXACT_WORKER_TIMEOUT');
        assert.equal(err.workerRespawned, true);
        assert.ok(err.message.includes('timed out'));
        return true;
      }
    );
    assert.equal(exactWorker1.terminated, true, 'wedged exactWorker #1 must be terminated');
    assert.equal(createdWorkers.length, 3, 'fresh exactWorker #2 must be proactively respawned');
    const exactWorker2 = createdWorkers[2];
    assert.equal(exactWorker2.terminated, false);
    assert.equal(wasmMod.isUsingExactWorker(), true);
    assert.equal(
      warnings.filter((w) => w.includes('[ClearNC Exact3D]')).length,
      1,
      `expected exactly 1 [ClearNC Exact3D] warning, got: ${JSON.stringify(warnings)}`
    );

    // Subsequent evalExactFrame on Setup 3 transparently rehydrates session on exactWorker #2 & succeeds!
    const s3Buf = await wasmMod.evalExactFrame(50, 2, 5, 0, 0);
    const s3Parsed = parseExactFrameBinary(s3Buf);
    assert.ok(s3Parsed && Math.abs(s3Parsed.volumeCm3 - 1510.4) < 1e-2);
    assert.deepEqual(
      exactWorker2.messages.map((m) => m.type),
      ['init', 'exact_session_create', 'exact_eval_frame'],
      'respawned worker must init, rehydrate session, and evaluate Setup 3 frame cleanly'
    );
    assert.equal(
      exactWorker2.messages[2].payload.sessionId,
      51,
      'evalExactFrame must use the rehydrated worker sessionId'
    );

    // Verify single-flight latest-frame coalescing stays rock-solid on the respawned worker
    holdEvalResolvers = [];
    const p1 = wasmMod.evalExactFrame(50, 2, 1, 0, 0);
    const p2 = wasmMod.evalExactFrame(50, 2, 2, 0, 0);
    const p3 = wasmMod.evalExactFrame(50, 2, 3, 0, 0);
    const p4 = wasmMod.evalExactFrame(50, 2, 4, 0, 0);
    await new Promise((r) => setTimeout(r, 5));
    assert.equal(holdEvalResolvers.length, 1, 'only 1 evalExactFrame may be in-flight at a time');
    holdEvalResolvers.shift()();
    await new Promise((r) => setTimeout(r, 5));
    assert.equal(holdEvalResolvers.length, 1, 'only latest pending segIdx=4 should dispatch');
    holdEvalResolvers.shift()();
    const [r1, r2, r3, r4] = await Promise.all([p1, p2, p3, p4]);
    assert.equal(parseExactFrameBinary(r1).segIdx, 1);
    assert.equal(r2, null, 'superseded frame 2 must resolve null');
    assert.equal(r3, null, 'superseded frame 3 must resolve null');
    assert.equal(parseExactFrameBinary(r4).segIdx, 4);
    holdEvalResolvers = null;

    // createExactSession watchdog timeout also terminates & respawns cleanly, then next create succeeds
    warnings.length = 0;
    hangNextCreate = true;
    await assert.rejects(
      () => wasmMod.createExactSession({ source: 'program "stuck" {}', mode: 'plan' }),
      (err) => err.code === 'EXACT_WORKER_TIMEOUT' && err.workerRespawned === true
    );
    assert.equal(exactWorker2.terminated, true, 'exactWorker #2 must be terminated on createExactSession timeout');
    assert.equal(createdWorkers.length, 4, 'fresh exactWorker #3 must be respawned');
    assert.equal(warnings.filter((w) => w.includes('[ClearNC Exact3D]')).length, 1);

    const createdAfterRespawn = await wasmMod.createExactSession({ source: 'program "ok" {}', mode: 'plan' });
    assert.ok(createdAfterRespawn.sessionId > 0);
    assert.equal(createdWorkers[3].terminated, false);
  } finally {
    console.warn = prevWarn;
    wasmMod.setExactWorkerTimeouts(null);
    wasmMod.terminateWorker();
    if (prevWorker === undefined) delete globalThis.Worker;
    else globalThis.Worker = prevWorker;
  }
});

// 10. v0.27.0 RC4: Visualizer auto-recovery after watchdog timeout & wrong-setup mesh prevention
await runTest('Visualizer clears _exactInflight and loading HUD on watchdog timeout, recovers on setup switch/render & never shows wrong setup mesh', async () => {
  const prevWorker = globalThis.Worker;
  const prevWarn = console.warn;
  const warnings = [];
  console.warn = (...args) => {
    warnings.push(args.join(' '));
  };

  let hangSetup1 = true;
  let hangSetup3Once = true;
  let nextSid = 70;

  class VizRecoveryMockWorker {
    constructor() {
      this.listeners = new Map();
      this.terminated = false;
    }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, []);
      this.listeners.get(type).push(fn);
    }
    _emit(type, data) {
      if (this.terminated) return;
      for (const fn of this.listeners.get(type) || []) fn({ data });
    }
    postMessage(msg) {
      if (msg.type === 'init') {
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, ok: true }));
        return;
      }
      if (msg.type === 'exact_session_create') {
        const sid = nextSid++;
        queueMicrotask(() => this._emit('message', {
          type: 'result',
          id: msg.id,
          unsupported: false,
          sessionId: sid,
          setupCount: 4,
        }));
        return;
      }
      if (msg.type === 'exact_eval_frame') {
        if (msg.payload.setupIdx === 1 && hangSetup1) {
          return; // Hang Setup 2
        }
        if (msg.payload.setupIdx === 3 && hangSetup3Once) {
          hangSetup3Once = false;
          return; // Transient hang on first Setup 4 attempt
        }
        const vols = [1727.28, 1600.0, 1490.5, 1320.0];
        const tris = [];
        pushTri(tris, [0, 0, 0], [10, 0, 0], [0, 10, 0], [0, 0, 1]);
        const buf = packExactFrameBinary({
          triFloats: tris,
          volumeCm3: vols[msg.payload.setupIdx] || 1000,
          segIdx: msg.payload.segIdx,
        });
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, buffer: buf }));
        return;
      }
      if (msg.type === 'exact_session_free') {
        queueMicrotask(() => this._emit('message', { type: 'result', id: msg.id, ok: true }));
      }
    }
    terminate() {
      this.terminated = true;
    }
  }

  globalThis.Worker = VizRecoveryMockWorker;
  const wasmMod = await import('../web/clearnc-wasm.js?v=0.30.3');
  try {
    wasmMod.terminateWorker();
    wasmMod.setExactWorkerTimeouts({ evalExactFrame: 35, createExactSession: 100 });
    await wasmMod.initWasm();

    const { viz, hudHintEl, mEngineTxtEl } = createHarnessVisualizer();
    const created = await wasmMod.createExactSession({ source: 'program "mocha03" {}', mode: 'plan' });
    viz.setExactSession(wasmMod.ClearNCWasmClient, created.sessionId);
    await new Promise((r) => setTimeout(r, 20));

    // Setup 1 active
    assert.equal(viz._exactFrameSetupIdx, 0);
    assert.ok(hudHintEl.textContent.includes('Exact 3D Â· 1727.28 cmÂ³'));

    // Switch to Setup 2 (which hangs) -> clears Setup 1 frame immediately, then watchdog times out
    warnings.length = 0;
    viz.selectSetup(2);
    assert.equal(viz._exactFrame, null, 'Setup 1 frame must be cleared immediately on switch to Setup 2');
    assert.equal(viz._exactInflight, true);
    assert.ok(hudHintEl.textContent.includes('Exact 3D Â· loadingâ€¦'));

    await new Promise((r) => setTimeout(r, 75));
    assert.equal(viz._exactInflight, false, '_exactInflight must clear after watchdog timeout');
    assert.equal(viz._exactPendingReq, null);
    assert.equal(hudHintEl.textContent.includes('loadingâ€¦'), false, `HUD must not stay stuck on loadingâ€¦: ${hudHintEl.textContent}`);
    assert.equal(mEngineTxtEl.textContent.includes('loadingâ€¦'), false, `Mobile chip must not stay stuck on loadingâ€¦: ${mEngineTxtEl.textContent}`);
    assert.equal(
      warnings.filter((w) => w.includes('[ClearNC Exact3D]')).length,
      1,
      `watchdog timeout through visualizer must log a single [ClearNC Exact3D] warning, got: ${JSON.stringify(warnings)}`
    );

    // Switch to Setup 3 -> immediately recovers on respawned exactWorker and displays Setup 3 exact mesh!
    viz.selectSetup(3);
    assert.equal(viz._getActiveExactRenderFrame(0), null);
    assert.equal(viz._getActiveExactRenderFrame(1), null);
    await new Promise((r) => setTimeout(r, 30));
    assert.equal(viz._exactInflight, false);
    assert.equal(viz._exactFrameSetupIdx, 2);
    assert.ok(viz._getActiveExactRenderFrame(2), 'Setup 3 exact mesh must display immediately once ready');
    assert.ok(hudHintEl.textContent.includes('Exact 3D Â· 1490.50 cmÂ³'), `unexpected Setup 3 HUD: ${hudHintEl.textContent}`);

    // Switch to Setup 4 -> 1st attempt times out transiently -> next render() recovers Setup 4 cleanly!
    viz.selectSetup(4);
    assert.equal(viz._exactFrame, null, 'Setup 3 frame must clear on switch to Setup 4');
    await new Promise((r) => setTimeout(r, 75));
    assert.equal(viz._exactInflight, false);
    assert.equal(hudHintEl.textContent.includes('loadingâ€¦'), false);

    viz.render();
    await new Promise((r) => setTimeout(r, 30));
    assert.equal(viz._exactFrameSetupIdx, 3, 'next render() must recover Setup 4 exact mesh cleanly');
    assert.ok(hudHintEl.textContent.includes('Exact 3D Â· 1320.00 cmÂ³'), `unexpected Setup 4 HUD: ${hudHintEl.textContent}`);

    // Rapid setup switch while an earlier setup's frame resolves late must NEVER display wrong setup's mesh
    const { viz: viz2 } = createHarnessVisualizer();
    const pendingBySetup = new Map();
    const manualClient = {
      evalExactFrame(_sid, setupIdx, segIdx) {
        return new Promise((resolve) => {
          pendingBySetup.set(setupIdx, () => {
            const tris = [];
            pushTri(tris, [0, 0, 0], [10, 0, 0], [0, 10, 0], [0, 0, 1]);
            resolve(packExactFrameBinary({ triFloats: tris, volumeCm3: 100 + setupIdx * 10, segIdx }));
          });
        });
      },
      freeExactSession() {},
    };
    viz2.setExactSession(manualClient, 99);
    assert.ok(pendingBySetup.has(0));
    // Switch to Setup 2 while Setup 1 frame is still in-flight
    viz2.selectSetup(2);
    assert.equal(viz2.setupIdx, 1);
    assert.equal(viz2._exactFrame, null);
    // Setup 1's late response arrives -> MUST NOT apply to Setup 2, and MUST dispatch Setup 2 immediately
    pendingBySetup.get(0)();
    await new Promise((r) => setTimeout(r, 0));
    assert.equal(viz2._exactFrame, null, 'late Setup 1 frame must NEVER apply while viewing Setup 2');
    assert.equal(viz2._getActiveExactRenderFrame(1), null);
    assert.ok(pendingBySetup.has(1), 'Setup 2 frame must dispatch right after stale Setup 1 frame settles');
    // Setup 2's response arrives -> immediately displays Setup 2 exact mesh
    pendingBySetup.get(1)();
    await new Promise((r) => setTimeout(r, 0));
    assert.equal(viz2._exactFrameSetupIdx, 1);
    assert.ok(Math.abs(viz2._getActiveExactRenderFrame(1).frame.volumeCm3 - 110) < 1e-3);
  } finally {
    console.warn = prevWarn;
    wasmMod.setExactWorkerTimeouts(null);
    wasmMod.terminateWorker();
    if (prevWorker === undefined) delete globalThis.Worker;
    else globalThis.Worker = prevWorker;
  }
});

await runTest('Lathe 3D chuck jaws mesh, Exact 3D base VBO rendering, lathe axes triad (true), lToolKey & centerline drill snap', () => {
  // 1. buildLathe3DChuckJawsMesh: round bar gripping at [jaw_face_z - grip_len, jaw_face_z]
  const latheData = {
    z_min_mm: -120,
    z_max_mm: 1.5,
    jaw_face_z_mm: -95,
    grip_len_mm: 25,
    stock_dia_mm: 50,
    z_bins: [-120, -108, -95, -50, 0, 1.5],
    initial_od_r: [25, 25, 25, 25, 25, 25],
  };
  const jawsMesh = buildLathe3DChuckJawsMesh(latheData, 'dark');
  assert.equal(jawsMesh.triCount, 108, '3 chuck jaws x 6 faces x 2 tris x 3 verts = 108 vertices');
  assert.equal(jawsMesh.edgeCount, 72, '3 chuck jaws x 12 edges x 2 verts = 72 vertices');
  assert.equal(jawsMesh.triData.length, jawsMesh.triCount * 9);
  assert.equal(jawsMesh.edgeData.length, jawsMesh.edgeCount * 6);

  let minX = Infinity;
  let maxX = -Infinity;
  let minR = Infinity;
  for (let i = 0; i < jawsMesh.triData.length; i += 9) {
    const x = jawsMesh.triData[i];
    const y = jawsMesh.triData[i + 1];
    const z = jawsMesh.triData[i + 2];
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    const r = Math.hypot(y, z);
    if (r < minR) minR = r;
  }
  assert.ok(minX >= -120.001 && minX <= -119.999, `jaw back face must be at jawZ0=-120, got ${minX}`);
  assert.ok(maxX <= latheData.jaw_face_z_mm + 1e-4, `all chuck jaw vertices must satisfy x <= jaw_face_z (-95), got ${maxX}`);
  assert.ok(minR >= 25.0, `chuck jaws must seat on or outside bar OD radius 25mm, got ${minR}`);

  for (let i = 0; i < jawsMesh.edgeData.length; i += 6) {
    const ex = jawsMesh.edgeData[i];
    assert.ok(ex >= -120.001 && ex <= latheData.jaw_face_z_mm + 1e-4, `edge x=${ex} must lie in [-120, -95]`);
  }

  // Hex bar seats cleanly on AF/2 flats and zero grip_len produces empty mesh
  const hexJaws = buildLathe3DChuckJawsMesh({
    ...latheData,
    stock_form: 'hex_bar',
    stock_across_flats_mm: 36,
    stock_dia_mm: 41.57,
  }, 'light');
  assert.equal(hexJaws.triCount, 108);
  assert.equal(hexJaws.edgeCount, 72);
  let hexMinR = Infinity;
  for (let i = 0; i < hexJaws.triData.length; i += 9) {
    hexMinR = Math.min(hexMinR, Math.hypot(hexJaws.triData[i + 1], hexJaws.triData[i + 2]));
  }
  assert.ok(hexMinR >= 18.0 && hexMinR < 20.0, `hex chuck jaws should seat on AF/2=18mm flat, got ${hexMinR}`);

  const emptyJaws = buildLathe3DChuckJawsMesh({ ...latheData, grip_len_mm: 0 }, 'dark');
  assert.equal(emptyJaws.triCount, 0);
  assert.equal(emptyJaws.edgeCount, 0);

  // 2. _renderLathe3D integration: Exact 3D chuck jaws via base VBO, axes triad=true, lToolKey & drill snap
  const makeLathe3DHarness = () => {
    const { viz } = createHarnessVisualizer();
    const glBuffers = [];
    const gl = {
      ARRAY_BUFFER: 0x8892,
      STATIC_DRAW: 0x88e4,
      _bound: null,
      bindBuffer(_target, buf) { this._bound = buf; },
      bufferData(_target, data) { glBuffers.push({ buf: this._bound, length: data?.length || 0 }); },
    };
    const drawSceneCalls = [];
    const triadCalls = [];
    const toolMeshCalls = [];

    const exactTris = [];
    pushTri(exactTris, [-120, 25, 0], [0, 25, 0], [0, 0, 25], [0, 0.7, 0.7]);
    const exactFrame = parseExactFrameBinary(
      packExactFrameBinary({
        triFloats: exactTris,
        flags: EXACT_FRAME_FLAG_WATERTIGHT | EXACT_FRAME_FLAG_LATHE,
        volumeCm3: 235.6,
        segIdx: 0,
      })
    );

    Object.assign(viz, {
      gl,
      _glVbo: { id: 'partVbo' },
      _glEdgeVbo: { id: 'partEdgeVbo' },
      _glFixtureVbo: { id: 'fxVbo' },
      _glFixtureEdgeVbo: { id: 'fxEdgeVbo' },
      _glBaseVbo: { id: 'baseVbo' },
      _glBaseEdgeVbo: { id: 'baseEdgeVbo' },
      _glBaseVertexCount: 0,
      _glBaseEdgeCount: 0,
      _glBaseKey: '',
      _glFixtureVertexCount: 0,
      _glFixtureEdgeCount: 0,
      _glFixtureKey: '',
      yaw: -0.66,
      pitch: 0.58,
      millZoom: 1,
      millPanX: 0,
      millPanY: 0,
      showFixtures: true,
      showToolpaths: false,
      showRapids: false,
      showProfiles: false,
      playPos: 0,
      gouges: [],
      _measure: null,
      simulation: {
        flavor: 'lathe',
        collisions: [],
        setups: [],
      },
      _effectiveFixtureCount() { return 0; },
      _getLatheProfileAt() { return { od: latheData.initial_od_r, id: [0, 0, 0, 0, 0, 0] }; },
      _getLatheTailstockState() { return null; },
      _updateHud() {},
      _getActiveExactRenderFrame() { return { frame: exactFrame, key: 'lathe_exact_0' }; },
      _prepareTargetCadOverlay() { return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.24 }; },
      _effectiveShowDatums() { return false; },
      _drawStepMismatchPins() {},
      _drawLathe3DProfiles() {},
      _drawLathe3DDiagnosticOverlays() {},
      _uploadGlToolMesh(key, builder) {
        toolMeshCalls.push({ key, built: builder() });
        return { triVbo: { id: 'toolVbo' }, triCount: 12, edgeVbo: null, edgeCount: 0 };
      },
      _drawGlScene(...args) { drawSceneCalls.push(args); },
      _drawAxesTriad(...args) { triadCalls.push(args); },
    });

    const mockCtx = {
      save() {}, restore() {}, beginPath() {}, stroke() {}, fill() {},
      moveTo() {}, lineTo() {}, arc() {}, setLineDash() {}, fillText() {},
    };
    return { viz, mockCtx, drawSceneCalls, triadCalls, toolMeshCalls };
  };

  const makeSetup = ({ setupIndex = 1, toolName = 'T1', toolInfo, segX = 0.25, segZ = -10, segKind = 'drill' }) => ({
    setup_index: setupIndex,
    lathe: latheData,
    tools: { [toolName]: toolInfo },
    segments: [{
      kind: segKind,
      tool_name: toolName,
      from: [segX, 0, 5],
      to: [segX, 0, segZ],
      collision: false,
    }],
  });

  const { viz, mockCtx, drawSceneCalls, triadCalls, toolMeshCalls } = makeLathe3DHarness();

  // Render Exact 3D Lathe with showFixtures = true and centerline twist_drill at r = 0.25 (< 0.5)
  const drillSetup0 = makeSetup({
    setupIndex: 1,
    toolName: 'T01',
    toolInfo: { tool_type: 'twist_drill', dia_mm: 10, width_mm: 0, nose_rad_mm: 0 },
    segX: 0.25,
    segZ: -20,
    segKind: 'drill',
  });
  viz.setupIdx = 0;
  viz._renderLathe3D(mockCtx, 900, 600, drillSetup0, true);

  assert.equal(drawSceneCalls.length, 1);
  const callWithFx = drawSceneCalls[0];
  // _drawGlScene args: (cam, triVbo, triCount, edgeVbo, edgeCount, fxTri, fxTriC, fxEdge, fxEdgeC, baseTri, baseTriC, baseEdge, baseEdgeC, ...)
  assert.equal(callWithFx[9], viz._glBaseVbo, 'Exact 3D Lathe must pass chuck jaws via baseTriVbo when showFixtures=true');
  assert.equal(callWithFx[10], 108, 'Exact 3D Lathe baseTriCount must match 108 chuck jaw vertices');
  assert.equal(callWithFx[11], viz._glBaseEdgeVbo, 'Exact 3D Lathe must pass chuck jaw edges via baseEdgeVbo');
  assert.equal(callWithFx[12], 72, 'Exact 3D Lathe baseEdgeCount must match 72 chuck jaw edge vertices');
  assert.ok(viz._glBaseKey.startsWith('lathe3d_jaws:'), `expected lathe3d_jaws base key, got ${viz._glBaseKey}`);

  // Axes triad must pass `true` for lathe Z-horizontal / X-vertical labels
  assert.equal(triadCalls.length, 1);
  assert.equal(triadCalls[0][7], true, '_renderLathe3D must pass true to _drawAxesTriad for lathe Z-horizontal / X-vertical labels');

  // Centerline drill at r=0.25 (<0.5) must snap radial coordinate to 0.000, and lToolKey must include setupIdx & dimensions
  const drillKey0 = toolMeshCalls[0].key;
  assert.ok(drillKey0.startsWith('l3d:0:'), `lToolKey must include setupIdx=0, got ${drillKey0}`);
  assert.ok(drillKey0.includes(':10:'), `lToolKey must include dia_mm=10, got ${drillKey0}`);
  assert.ok(drillKey0.endsWith(',0.000'), `centerline twist_drill at r=0.25 must snap tip3D[2] to 0.000, got ${drillKey0}`);

  // All 5 centerline drill kinds snap r < 0.5 to 0; r >= 0.5 is NOT snapped
  for (const kind of ['center_drill', 'spot_drill', 'tap', 'reamer']) {
    toolMeshCalls.length = 0;
    const s = makeSetup({ toolName: 'T01', toolInfo: { tool_type: kind, dia_mm: 8 }, segX: 0.35, segZ: -5 });
    viz._renderLathe3D(mockCtx, 900, 600, s, true);
    assert.ok(toolMeshCalls[0].key.endsWith(',0.000'), `${kind} at r=0.35 must snap to 0.000, got ${toolMeshCalls[0].key}`);
  }
  toolMeshCalls.length = 0;
  viz._renderLathe3D(
    mockCtx, 900, 600,
    makeSetup({ toolName: 'T01', toolInfo: { tool_type: 'twist_drill', dia_mm: 8 }, segX: 1.25, segZ: -5 }),
    true
  );
  assert.ok(toolMeshCalls[0].key.endsWith(',1.250'), `twist_drill at r=1.25 must NOT snap to 0, got ${toolMeshCalls[0].key}`);

  // Non-centerline OD turn tool at r=0.25 must NOT snap; setupIdx & tool dimensions (width_mm, nose_rad_mm) must alter lToolKey
  toolMeshCalls.length = 0;
  viz.setupIdx = 0;
  viz._renderLathe3D(
    mockCtx, 900, 600,
    makeSetup({ setupIndex: 1, toolName: 'T01', toolInfo: { tool_type: 'od_turn', dia_mm: 0, width_mm: 3.0, nose_rad_mm: 0.4 }, segX: 0.25, segZ: -5, segKind: 'cut' }),
    true
  );
  const turnKeyA = toolMeshCalls[0].key;
  assert.ok(turnKeyA.endsWith(',0.250'), `od_turn at r=0.25 must NOT snap to 0, got ${turnKeyA}`);

  viz.setupIdx = 1;
  viz._renderLathe3D(
    mockCtx, 900, 600,
    makeSetup({ setupIndex: 2, toolName: 'T01', toolInfo: { tool_type: 'od_turn', dia_mm: 0, width_mm: 3.0, nose_rad_mm: 0.4 }, segX: 0.25, segZ: -5, segKind: 'cut' }),
    true
  );
  const turnKeySetup1 = toolMeshCalls[1].key;
  assert.notEqual(turnKeyA, turnKeySetup1, 'lToolKey must differ across setups even with identical tool_name');

  viz._renderLathe3D(
    mockCtx, 900, 600,
    makeSetup({ setupIndex: 2, toolName: 'T01', toolInfo: { tool_type: 'od_turn', dia_mm: 0, width_mm: 4.0, nose_rad_mm: 0.8 }, segX: 0.25, segZ: -5, segKind: 'cut' }),
    true
  );
  const turnKeyDimChanged = toolMeshCalls[2].key;
  assert.notEqual(turnKeySetup1, turnKeyDimChanged, 'lToolKey must differ when width_mm / nose_rad_mm change');

  // Toggling showFixtures = false hides chuck jaws in Exact 3D Lathe View
  viz.showFixtures = false;
  drawSceneCalls.length = 0;
  viz._renderLathe3D(mockCtx, 900, 600, drillSetup0, true);
  assert.equal(drawSceneCalls[0][9], null, 'showFixtures=false must pass null baseTriVbo');
  assert.equal(drawSceneCalls[0][10], 0, 'showFixtures=false must pass 0 baseTriCount');
});

console.log(`Single Exact View tests: ${passed} passed, ${failed} failed`);
if (failed > 0) {
  process.exit(1);
}
