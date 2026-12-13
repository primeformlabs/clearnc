#!/usr/bin/env node
/**
 * Targeted unit & WASM integration tests for:
 *   1. Live Playback 3D Volumetric Carryover Preservation (`selectMill3RenderEngine`)
 *      - Multi-setup carryover (Op 2+ or `from_setup`) keeps `useVolumetric3D = true`
 *        during live playback, scrubbing, and paused states in BOTH CAD Solid and Voxel modes.
 *      - Works with both multi-step (`step_meshes.length > 0`) and single-step (`step_meshes.length === 0`)
 *        carryover setups, while preserving Setup 1 analytical CAD / live carving and heatmap overlays.
 *   2. Immediate canvas redraw on `pause()` / `togglePlay()` stop (zero stale frame)
 *      - Clicking Pause/Stop or calling `viz.pause()` while playing immediately invokes `render()`
 *        without waiting for a camera drag/rotate.
 *   3. Real WASM 4-setup L-bracket & 3-setup chain step mesh progression (`_selectMill5CadMesh`).
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  ClearNCVisualizer,
  selectMill3RenderEngine,
} from '../web/clearnc-visualizer.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');

let passed = 0;
function test(name, fn) {
  fn();
  passed++;
  console.log(`  PASS  ${name}`);
}

function makeMillWithVolumetric({ stepMeshes = [{ step_index: 1, after_segment: 4, mesh: { tri_count: 84 } }], fromSetup = null } = {}) {
  return {
    nx: 120,
    ny: 80,
    initial_z_b64: 'AAAA',
    from_setup: fromSetup,
    cad: { events: [{ kind: 'pocket', at_segment: 4 }] },
    volumetric_mesh: {
      nx: 96,
      ny: 64,
      nz: 32,
      initial_mesh: { tri_count: 48 },
      step_meshes: stepMeshes,
      final_mesh: { tri_count: 140 },
    },
  };
}

function makeMillWithoutVolumetric() {
  return {
    nx: 120,
    ny: 80,
    initial_z_b64: 'AAAA',
    cad: {
      inherited_outer: { kind: 'rect' },
      inherited_outers: [{ kind: 'rect' }],
      events: [{ kind: 'face', at_segment: 8 }],
    },
    volumetric_mesh: null,
  };
}

console.log('Running live volumetric carryover & pause redraw tests...');

// 1. Live playback on Op 2+ with volumetric_mesh keeps useVolumetric3D = true (CAD Solid mode)
test('Op 2+ volumetric carryover stays useVolumetric3D=true during mid-operation live playback (CAD mode)', () => {
  const M = makeMillWithVolumetric();
  const res = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: true,
    setupIndex: 2,
    M,
    fullCount: 2,
    frac: 0.45,
    total: 10,
  });
  assert.equal(res.useVolumetric3D, true);
  assert.equal(res.wantsLiveCarving, false);
  assert.equal(res.useCadSolid, false);
  assert.equal(res.actualMillEngine, 'volumetric_3d');
});

// 2. Single-step carryover setup (step_meshes = []) still preserves volumetric carryover during Play
test('Op 2+ volumetric carryover with empty step_meshes (single-step Op 2/3) stays useVolumetric3D=true during playback', () => {
  const M = makeMillWithVolumetric({ stepMeshes: [] });
  const res = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: true,
    setupIndex: 3,
    M,
    fullCount: 1,
    frac: 0.6,
    total: 5,
  });
  assert.equal(res.hasVolumetricMesh, true);
  assert.equal(res.useVolumetric3D, true);
  assert.equal(res.wantsLiveCarving, false);
  assert.equal(res.actualMillEngine, 'volumetric_3d');
});

// 3. Voxel render modes also preserve 3D volumetric carryover during both playing & paused
test('Op 2+ volumetric carryover stays useVolumetric3D=true in Voxel modes (playing & paused)', () => {
  const M = makeMillWithVolumetric();
  for (const renderMode of ['voxel', 'voxel_standard', 'voxel_high', 'voxel_ultra']) {
    for (const playing of [true, false]) {
      const res = selectMill3RenderEngine({
        useWebGL: true,
        renderMode,
        playing,
        setupIndex: 2,
        M,
        fullCount: 3,
        frac: 0.5,
        total: 10,
      });
      assert.equal(res.useVolumetric3D, true, `mode=${renderMode}, playing=${playing}`);
      assert.equal(res.actualMillEngine, 'volumetric_3d', `mode=${renderMode}, playing=${playing}`);
    }
  }
});

// 4. Explicit from_setup flag triggers carryover protection even if setupIndex is omitted/1
test('Explicit M.from_setup activates volumetric carryover protection during Play', () => {
  const M = makeMillWithVolumetric({ fromSetup: 1 });
  const res = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: true,
    setupIndex: 1,
    M,
    fullCount: 2,
    frac: 0.35,
    total: 10,
  });
  assert.equal(res.isCarryoverSetup, true);
  assert.equal(res.useVolumetric3D, true);
});

// 5. Heatmap & STEP deviation overlays still override useVolumetric3D cleanly
test('Compare heatmap and STEP deviation overlays cleanly defer to heightfield overlay', () => {
  const M = makeMillWithVolumetric();
  const cmpRes = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: false,
    setupIndex: 2,
    M,
    fullCount: 10,
    frac: 0,
    total: 10,
    activeCompareHeatmap: { gcodeHeights: new Float32Array(1) },
  });
  assert.equal(cmpRes.useVolumetric3D, false);

  const diffRes = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: false,
    setupIndex: 2,
    M,
    fullCount: 10,
    frac: 0,
    total: 10,
    activeMillDiff: new Uint8Array(1),
  });
  assert.equal(diffRes.useVolumetric3D, false);
});

// 6. Setup 1 preserves crisp exact B-Rep when paused and smooth live heightfield carving when playing
test('Setup 1 without carryover uses CAD Solid when paused and live carving while playing', () => {
  const M = makeMillWithVolumetric();
  const paused = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: false,
    setupIndex: 1,
    M,
    fullCount: 2,
    frac: 0.5,
    total: 10,
  });
  assert.equal(paused.useVolumetric3D, false);
  assert.equal(paused.useCadSolid, true);
  assert.equal(paused.actualMillEngine, 'cad_solid');

  const playing = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: true,
    setupIndex: 1,
    M,
    fullCount: 2,
    frac: 0.5,
    total: 10,
  });
  assert.equal(playing.useVolumetric3D, false);
  assert.equal(playing.wantsLiveCarving, true);
  assert.equal(playing.useCadSolid, false);
  assert.equal(playing.actualMillEngine, 'live_carving');
});

// 7. Pure 2-setup +Z <-> -Z (no volumetric_mesh) keeps existing CAD/live carving contract
test('Pure 2-setup Op 2 without volumetric_mesh uses CAD Solid when paused and live carving mid-cut', () => {
  const M = makeMillWithoutVolumetric();
  const paused = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: false,
    setupIndex: 2,
    M,
    fullCount: 3,
    frac: 0.4,
    total: 10,
  });
  assert.equal(paused.useVolumetric3D, false);
  assert.equal(paused.useCadSolid, true);

  const playing = selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: true,
    setupIndex: 2,
    M,
    fullCount: 3,
    frac: 0.4,
    total: 10,
  });
  assert.equal(playing.useVolumetric3D, false);
  assert.equal(playing.wantsLiveCarving, true);
  assert.equal(playing.useCadSolid, false);
});

// 8. WebGL unavailable falls back cleanly to 2D analytical / 2D fallback
test('Without WebGL, useVolumetric3D is false and 2D fallback works cleanly', () => {
  const M = makeMillWithVolumetric();
  const res = selectMill3RenderEngine({
    useWebGL: false,
    renderMode: 'cad',
    playing: false,
    setupIndex: 2,
    M,
    fullCount: 2,
    frac: 0,
    total: 10,
  });
  assert.equal(res.useVolumetric3D, false);
  assert.equal(res.useAnalytical2D, true);
  assert.equal(res.actualMillEngine, 'cad_2d');
});

// 9. pause() and togglePlay() immediately re-render when stopping active playback (zero stale frame)
test('pause() immediately calls render() & _syncMobileEngineChip() when transitioning playing -> paused', () => {
  let renderCalls = 0;
  let syncBtnCalls = 0;
  let syncChipCalls = 0;
  let playingDuringRender = null;
  const mockViz = {
    playing: true,
    _syncPlayBtnLabel() { syncBtnCalls++; },
    _syncMobileEngineChip() { syncChipCalls++; },
    render() {
      renderCalls++;
      playingDuringRender = this.playing;
    },
    pause: ClearNCVisualizer.prototype.pause,
    togglePlay: ClearNCVisualizer.prototype.togglePlay,
  };

  mockViz.pause();
  assert.equal(mockViz.playing, false);
  assert.equal(syncBtnCalls, 1);
  assert.equal(renderCalls, 1, 'pause() must immediately flush a redraw to prevent stale playback frame');
  assert.equal(syncChipCalls, 1);
  assert.equal(playingDuringRender, false, 'render() must observe playing=false during pause redraw');

  // Calling pause() when already paused must not redundantly re-render
  mockViz.pause();
  assert.equal(renderCalls, 1);
  assert.equal(syncChipCalls, 1);
});

test('togglePlay() while playing immediately triggers redraw without waiting for camera rotation', () => {
  let renderCalls = 0;
  const mockViz = {
    playing: true,
    _syncPlayBtnLabel() {},
    _syncMobileEngineChip() {},
    render() { renderCalls++; },
    pause: ClearNCVisualizer.prototype.pause,
    togglePlay: ClearNCVisualizer.prototype.togglePlay,
  };

  mockViz.togglePlay();
  assert.equal(mockViz.playing, false);
  assert.equal(renderCalls, 1);
});

test('pause({ silent: true }) suppresses duplicate redraw for internal callers that render immediately after', () => {
  let renderCalls = 0;
  const mockViz = {
    playing: true,
    _syncPlayBtnLabel() {},
    _syncMobileEngineChip() {},
    render() { renderCalls++; },
    pause: ClearNCVisualizer.prototype.pause,
  };

  mockViz.pause({ silent: true });
  assert.equal(mockViz.playing, false);
  assert.equal(renderCalls, 0);
});

// 10. Real WASM integration check on the 4-setup L-bracket carryover program
const wasmPath = path.join(repoRoot, 'web', 'clearnc.wasm');
const rsTestPath = path.join(repoRoot, 'tests', 'carryover_multisetup_profiles.rs');
if (fs.existsSync(wasmPath) && fs.existsSync(rsTestPath)) {
  const wasmBytes = fs.readFileSync(wasmPath);
  const { instance } = await WebAssembly.instantiate(wasmBytes, {});
  const e = instance.exports;
  const enc = new TextEncoder();
  const dec = new TextDecoder();
  const callJson = (fn, payload) => {
    const d = enc.encode(JSON.stringify(payload));
    const p = e.clearnc_alloc(d.length);
    try {
      new Uint8Array(e.memory.buffer, p, d.length).set(d);
      e[fn](p, d.length);
      return JSON.parse(dec.decode(new Uint8Array(e.memory.buffer, e.clearnc_result_ptr(), e.clearnc_result_len())));
    } finally {
      e.clearnc_free(p, d.length);
    }
  };

  const rs = fs.readFileSync(rsTestPath, 'utf8');
  const start = rs.indexOf('let src = r#"') + 13;
  const end = rs.indexOf('"#;', start);
  const src = rs.slice(start, end);
  const compiled = callJson('clearnc_compile', {
    source: src,
    optimize_tool_changes: true,
    resolution: 'standard',
  });
  assert.equal(compiled.ok, true, '4-setup L-bracket must compile cleanly in WASM');

  test('WASM 4-setup L-bracket Op 2/3/4 preserves 3D volumetric mesh from frame 0 through final frame during live Play', () => {
    const selector = ClearNCVisualizer.prototype._selectMill5CadMesh;
    for (const setup of compiled.simulation.setups) {
      if (setup.setup_index < 2) continue;
      const M = setup.mill;
      const total = setup.segments.length;
      for (const frac of [0, 0.35, 0.75]) {
        for (let fullCount = 0; fullCount <= total; fullCount++) {
          const eng = selectMill3RenderEngine({
            useWebGL: true,
            renderMode: 'cad',
            playing: true,
            setupIndex: setup.setup_index,
            M,
            fullCount,
            frac,
            total,
          });
          assert.equal(eng.useVolumetric3D, true, `Op ${setup.setup_index} seg=${fullCount} frac=${frac} must stay volumetric 3D`);
          const picked = selector.call({}, M.volumetric_mesh, fullCount, total);
          assert.ok(picked.mesh && picked.mesh.tri_count > 0, `Op ${setup.setup_index} seg=${fullCount} must pick a non-empty 3D mesh`);
        }
      }
    }
  });
}

console.log(`\nAll ${passed} live volumetric carryover & pause redraw tests passed!`);
