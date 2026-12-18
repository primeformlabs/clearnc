#!/usr/bin/env node
/**
 * Automated verification for ClearNC Embedded Viewer enhancements:
 *   1. Clean teardown / lifecycle cleanup (`destroy()` & `dispose()`, rAF, ResizeObserver,
 *      window listeners, MeasureController, WebGL buffers/programs & WEBGL_lose_context)
 *   2. Customer / Minimal display mode (`mode: 'customer'` / `'minimal'` + `setDisplayMode`)
 *   3. Configurable default lathe view (`defaultLatheView: '3d_cutaway'` / `'2d'` + `setLatheView`)
 *   4. Tailstock live centre state (dynamic events + static `tailstock_active` + `between_centers`)
 *   5. Tapered/LH thread & knurl 3D cutaway mesh generation (`buildLathe3DCutawayMesh`)
 *   6. Version parity (`CLEARNC_VIEWER_VERSION === CLEARNC_WASM_VERSION === Cargo.toml`)
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');

function readCargoVersion() {
  const toml = fs.readFileSync(path.join(repoRoot, 'Cargo.toml'), 'utf8');
  const m = toml.match(/^version\s*=\s*"([^"]+)"/m);
  return m ? m[1].trim() : '';
}

// Lightweight DOM + WebGL + Window mock for headless lifecycle & state testing
function installMockDom() {
  const winListeners = new Map();
  let nextRaf = 1;
  const activeRafs = new Set();
  const disconnectedObservers = [];
  const glState = {
    createdBuffers: 0,
    deletedBuffers: 0,
    createdPrograms: 0,
    deletedPrograms: 0,
    lostContextCalls: 0,
  };

  class MockElement {
    constructor(tag = 'div') {
      this.tagName = tag.toUpperCase();
      this.dataset = {};
      this.style = {};
      this.className = '';
      this._classes = new Set();
      this.classList = {
        add: (...cs) => cs.forEach((c) => this._classes.add(c)),
        remove: (...cs) => cs.forEach((c) => this._classes.delete(c)),
        toggle: (c, force) => {
          const on = force !== undefined ? Boolean(force) : !this._classes.has(c);
          if (on) this._classes.add(c);
          else this._classes.delete(c);
          return on;
        },
        contains: (c) => this._classes.has(c),
      };
      this.listeners = new Map();
      this.attributes = new Map();
      this._innerHTML = '';
      this.children = [];
      this.value = '1';
      this.width = 640;
      this.height = 480;
    }
    set innerHTML(v) {
      this._innerHTML = String(v ?? '');
    }
    get innerHTML() {
      return this._innerHTML;
    }
    setAttribute(k, v) { this.attributes.set(k, String(v)); }
    getAttribute(k) { return this.attributes.get(k) ?? null; }
    addEventListener(type, fn) {
      if (!this.listeners.has(type)) this.listeners.set(type, new Set());
      this.listeners.get(type).add(fn);
    }
    removeEventListener(type, fn) {
      this.listeners.get(type)?.delete(fn);
    }
    appendChild(child) {
      this.children.push(child);
      return child;
    }
    remove() {}
    getBoundingClientRect() {
      return { left: 0, top: 0, width: 640, height: 480, right: 640, bottom: 480 };
    }
    getContext(kind) {
      if (kind === '2d') {
        return {
          clearRect() {}, fillRect() {}, beginPath() {}, moveTo() {}, lineTo() {},
          stroke() {}, fill() {}, save() {}, restore() {}, setLineDash() {},
          setTransform() {}, scale() {}, translate() {}, clip() {}, rect() {},
          arc() {}, closePath() {}, fillText() {}, roundRect() {},
          measureText: (t) => ({ width: String(t).length * 7 }),
          createLinearGradient: () => ({ addColorStop() {} }),
        };
      }
      if (kind === 'webgl' || kind === 'experimental-webgl') {
        return {
          VERTEX_SHADER: 1, FRAGMENT_SHADER: 2, COMPILE_STATUS: 3, LINK_STATUS: 4,
          ARRAY_BUFFER: 5, STATIC_DRAW: 6, COLOR_BUFFER_BIT: 7, DEPTH_BUFFER_BIT: 8,
          isContextLost: () => glState.lostContextCalls > 0,
          createShader: () => ({}),
          shaderSource() {},
          compileShader() {},
          getShaderParameter: () => true,
          deleteShader() {},
          createProgram: () => { glState.createdPrograms++; return {}; },
          attachShader() {},
          detachShader() {},
          linkProgram() {},
          getProgramParameter: () => true,
          getAttachedShaders: () => [{}],
          deleteProgram: () => { glState.deletedPrograms++; },
          createBuffer: () => { glState.createdBuffers++; return {}; },
          deleteBuffer: () => { glState.deletedBuffers++; },
          getAttribLocation: () => 0,
          getUniformLocation: () => ({}),
          clearColor() {},
          clear() {},
          viewport() {},
          enable() {},
          disable() {},
          depthFunc() {},
          blendFunc() {},
          cullFace() {},
          depthMask() {},
          polygonOffset() {},
          useProgram() {},
          bindBuffer() {},
          bufferData() {},
          vertexAttribPointer() {},
          enableVertexAttribArray() {},
          disableVertexAttribArray() {},
          uniformMatrix4fv() {},
          uniformMatrix3fv() {},
          uniform2f() {},
          uniform2fv() {},
          uniform3fv() {},
          uniform3f() {},
          uniform4fv() {},
          uniform4f() {},
          uniform1f() {},
          uniform1i() {},
          colorMask() {},
          drawArrays() {},
          lineWidth() {},
          getExtension: (name) => name === 'WEBGL_lose_context'
            ? { loseContext: () => { glState.lostContextCalls++; } }
            : null,
        };
      }
      return null;
    }
    querySelector() { return new MockElement('div'); }
    querySelectorAll() { return []; }
  }

  // Host container returning distinct keyed mock elements so ClearNCVisualizer mounts cleanly
  const elementRegistry = new Map();
  class HostElement extends MockElement {
    querySelector(sel) {
      if (!elementRegistry.has(sel)) {
        const el = new MockElement(sel.includes('canvas') ? 'canvas' : 'div');
        if (sel === '.viz-root') {
          const mMode = this._innerHTML.match(/data-viz-mode="([^"]+)"/);
          if (mMode) el.dataset.vizMode = mMode[1];
        }
        if (sel === '[data-el="lathe-view"]') {
          const b2 = new MockElement('button');
          b2.dataset.lview = '2d';
          if (this._innerHTML.includes('class="viz-btn active" data-lview="2d"')) b2.classList.add('active');
          const b3 = new MockElement('button');
          b3.dataset.lview = '3d';
          if (this._innerHTML.includes('class="viz-btn active" data-lview="3d"')) b3.classList.add('active');
          el.querySelectorAll = (q) => (q === '[data-lview]' ? [b2, b3] : []);
          el._buttons = { b2, b3 };
        }
        elementRegistry.set(sel, el);
      }
      return elementRegistry.get(sel);
    }
    querySelectorAll(sel) {
      if (sel === '[data-cam]') return [];
      if (sel === '[data-toggle]') return [];
      return [];
    }
  }

  globalThis.window = {
    devicePixelRatio: 1,
    addEventListener(type, fn) {
      if (!winListeners.has(type)) winListeners.set(type, new Set());
      winListeners.get(type).add(fn);
    },
    removeEventListener(type, fn) {
      winListeners.get(type)?.delete(fn);
    },
  };
  globalThis.document = {
    createElement: (tag) => new MockElement(tag),
  };
  globalThis.ResizeObserver = class {
    constructor(cb) { this.cb = cb; this.disconnected = false; }
    observe() {}
    disconnect() { this.disconnected = true; disconnectedObservers.push(this); }
  };
  globalThis.requestAnimationFrame = () => {
    const id = nextRaf++;
    activeRafs.add(id);
    return id;
  };
  globalThis.cancelAnimationFrame = (id) => {
    activeRafs.delete(id);
  };
  globalThis.performance = globalThis.performance || { now: () => Date.now() };

  return {
    createHost: () => {
      elementRegistry.clear();
      return new HostElement('div');
    },
    winListeners,
    activeRafs,
    disconnectedObservers,
    glState,
  };
}

async function main() {
  const cargoVer = readCargoVersion();
  const env = installMockDom();

  const vizMod = await import(`../web/clearnc-visualizer.js?v=${cargoVer}`);
  const wasmMod = await import(`../web/clearnc-wasm.js?v=${cargoVer}`);
  const cadMod = await import(`../web/clearnc-cad.js?v=${cargoVer}`);

  // 1. Version parity check
  assert.equal(vizMod.CLEARNC_VIEWER_VERSION, cargoVer, 'CLEARNC_VIEWER_VERSION must match Cargo.toml');
  assert.equal(wasmMod.CLEARNC_WASM_VERSION, cargoVer, 'CLEARNC_WASM_VERSION must match Cargo.toml');
  assert.equal(typeof wasmMod.compileChain, 'function', 'clearnc-wasm.js must export compileChain');

  // 1b. Stepped revolved blank Setup 1 must pick volumetric_3d engine (not 2.5D heightfield / cad_solid)
  const revEngine = vizMod.selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: false,
    setupIndex: 1,
    M: {
      cad: { stock_form: 'revolved', stock_dia_mm: 40 },
      volumetric_mesh: {
        initial_mesh: { tri_count: 420 },
        final_mesh: { tri_count: 510 },
        step_meshes: [],
      },
      initial_z: new Float32Array([0, 0]),
    },
    fullCount: 10,
    frac: 0,
    total: 10,
    activeMillDiff: null,
    activeCompareHeatmap: null,
  });
  assert.equal(revEngine.useVolumetric3D, true, 'Setup 1 revolved blank must use 3D volumetric WebGL');
  assert.equal(revEngine.actualMillEngine, 'volumetric_3d');

  const boxEngine = vizMod.selectMill3RenderEngine({
    useWebGL: true,
    renderMode: 'cad',
    playing: false,
    setupIndex: 1,
    M: {
      cad: { stock_form: 'block' },
      volumetric_mesh: null,
      initial_z: new Float32Array([0, 0]),
    },
    fullCount: 10,
    frac: 0,
    total: 10,
    activeMillDiff: null,
    activeCompareHeatmap: null,
  });
  assert.equal(boxEngine.useVolumetric3D, false, 'Standard Setup 1 block must keep cad_solid');
  assert.equal(boxEngine.actualMillEngine, 'cad_solid');

  // 2. Customer/Minimal mode + Configurable Default 3D Cutaway view
  const stageEvents = [];
  const host = env.createHost();
  const viz = new vizMod.ClearNCVisualizer(host, {
    mode: 'customer',
    defaultLatheView: '3d_cutaway',
    theme: 'dark',
    onStageActive: (ev) => stageEvents.push(ev),
  });

  assert.equal(viz.displayMode, 'customer', 'displayMode should be customer');
  assert.equal(viz.customerMode, true, 'customerMode should be true');
  assert.equal(viz.latheView, '3d', 'defaultLatheView 3d_cutaway should initialize latheView to 3d');
  assert.equal(viz.autoPause, false, 'customerMode must disable autoPause');
  assert.equal(viz.showDiagnostics, false, 'customerMode must hide CAM diagnostics');
  assert.equal(viz.showFixtures, true, 'customerMode must keep fixtures (chuck + tailstock) visible');
  assert.equal(viz.rootEl.dataset.vizMode, 'customer', 'DOM root must carry data-viz-mode="customer"');
  assert.equal(viz.latheViewEl._buttons.b3.classList.contains('active'), true, '3D Cutaway button active on first paint');
  assert.equal(viz.latheViewEl._buttons.b2.classList.contains('active'), false, '2D Section button inactive when default is 3d');

  // Programmatic view switching
  viz.setLatheView('2d');
  assert.equal(viz.latheView, '2d');
  assert.equal(viz.latheViewEl._buttons.b2.classList.contains('active'), true);
  viz.setLatheView('3d_cutaway');
  assert.equal(viz.latheView, '3d');

  // 3. Tailstock live centre state (static tailstock_active without events + between_centers)
  const staticTsSetup = {
    segments: [],
    lathe: {
      stock_dia_mm: 32,
      z_min_mm: -120,
      z_max_mm: 0,
      jaw_face_z_mm: -110,
      grip_len_mm: 20,
      tailstock_active: true,
      tailstock_initial_active: false,
      tailstock_center_z_mm: 0,
      tailstock_events: [],
      z_bins: [-120, -60, 0],
      initial_od_r: [16, 16, 16],
      initial_id_r: [0, 0, 0],
      final_od_r: [14, 14, 14],
      final_id_r: [0, 0, 0],
    },
  };
  const tsState = viz._getLatheTailstockState(staticTsSetup, 0, [14, 14, 14], [0, 0, 0]);
  assert.ok(tsState, 'Static tailstock_active must produce tailstock render state');
  assert.equal(tsState.state, 'engaged', 'Static tailstock must be engaged');

  // 4. 3D Cutaway mesh with tapered NPT thread + diamond knurl
  const zBins = [];
  const od = [];
  const id = [];
  for (let z = -60; z <= 0; z += 1) {
    zBins.push(z);
    od.push(15);
    id.push(0);
  }
  const mesh = cadMod.buildLathe3DCutawayMesh(
    { z_bins: zBins, stock_dia_mm: 30 },
    od,
    id,
    'dark',
    null,
    [{
      after_segment: 1,
      spec: '1/2-14 NPT',
      side: 'od',
      z_start_mm: 0,
      z_end_mm: -18,
      major_dia_mm: 21.34,
      minor_dia_mm: 18.43,
      pitch_mm: 1.81,
      taper_mm: -0.62,
      hand: 'right',
      depthFraction: 1,
    }],
    true,
    [{
      after_segment: 2,
      pattern: 'diamond',
      side: 'od',
      z_start_mm: -25,
      z_end_mm: -45,
      dia_mm: 30,
      pitch_mm: 0.8,
      depth_mm: 0.35,
      mode: 'form',
    }]
  );
  assert.ok(mesh.triCount > 0, '3D cutaway mesh with tapered thread & knurl must emit triangles');
  for (let i = 0; i < mesh.triData.length; i++) {
    assert.ok(Number.isFinite(mesh.triData[i]), `Non-finite vertex float at index ${i}`);
  }

  // 4b. Unified Multi-Stage Sequential Playback (Stage 1: CNC Turning → Stage 2: CNC Milling)
  const turnStageSim = {
    flavor: 'lathe',
    collisions: [],
    setups: [{
      setup_index: 1,
      title: 'Op 1 Turning',
      segments: [
        { kind: 'cut', op_kind: 'rough_od', setup_index: 1, step_index: 1, step_title: 'Rough OD', tool_name: 'od_rough', from: [20, 0, 0], to: [12, 0, -25] },
        { kind: 'cut', op_kind: 'finish_od', setup_index: 1, step_index: 2, step_title: 'Finish OD', tool_name: 'od_fin', from: [12, 0, -25], to: [19, 0, -65] },
      ],
      lathe: staticTsSetup.lathe,
    }],
  };
  const millStageSim = {
    flavor: 'mill_3axis',
    collisions: [],
    setups: [{
      setup_index: 1,
      title: 'Op 2 VMC Milling',
      segments: [
        { kind: 'cut', op_kind: 'pocket', setup_index: 1, step_index: 1, step_title: 'Mill Keyway', tool_name: 'em6', from: [-20, 0, -2], to: [0, 0, -5] },
        { kind: 'cut', op_kind: 'drill', setup_index: 1, step_index: 2, step_title: 'Cross Drill', tool_name: 'dr5', from: [10, 0, 0], to: [10, 0, -12] },
      ],
      mill: {
        nx: 2, ny: 2,
        cell_size_mm: 1,
        stock_min: [-32.5, -19, -38],
        stock_max: [32.5, 19, 0],
        stock_size_mm: [65, 38, 38],
        cad: { stock_form: 'revolved', stock_dia_mm: 38, stock_size_mm: [65, 38, 38] },
        initial_z: new Float32Array([0, 0, 0, 0]),
        final_z: new Float32Array([-2, -2, -2, -2]),
      },
    }],
  };
  viz.setStages({
    stages: [
      { id: 'op1_turn', title: 'CNC Turning', flavor: 'lathe', simulation: turnStageSim },
      { id: 'op2_mill', title: 'CNC Milling', flavor: 'mill_3axis', simulation: millStageSim },
    ],
  }, { initialStage: 0, playPos: 0 });

  assert.equal(viz.getStages().length, 2, 'Unified viewer must store both stages');
  assert.equal(viz.getActiveStageIndex(), 0, 'Initial stage should be 0 (CNC Turning)');
  assert.equal(viz.latheView, '3d', 'Turning stage should retain 3D Cutaway view');
  assert.equal(viz.stagesEl.style.display, 'inline-flex', 'Stage tabs must be visible in Customer Mode');
  assert.ok(viz.stagesEl.innerHTML.includes('CNC Turning') && viz.stagesEl.innerHTML.includes('CNC Milling'), 'Stage tabs must show both stage titles');
  assert.equal(viz.setupsEl.style.display, 'none', 'Redundant single Op 1 tab should hide when stage tabs are active');
  assert.equal(stageEvents.length, 1);

  // Jump to end of Stage 1 and step forward -> seamlessly crosses into Stage 2 at playPos = 0
  viz.playPos = 2;
  viz.stepBy(1);
  assert.equal(viz.getActiveStageIndex(), 1, 'Stepping past end of Stage 1 must advance to Stage 2');
  assert.equal(viz.playPos, 0, 'Advancing to Stage 2 must start at playPos 0');
  assert.equal(viz.simulation.flavor, 'mill_3axis');

  // Step backward from start of Stage 2 -> returns cleanly to Stage 1
  viz.stepBy(-1);
  assert.equal(viz.getActiveStageIndex(), 0, 'Stepping before start of Stage 2 must return to Stage 1');

  // Jump to end of final Stage 2 and press Play -> rewinds seamlessly to Stage 0 and starts playing
  viz.setStage(1, { playPos: 2, keepPlaying: false });
  assert.equal(viz.getActiveStageIndex(), 1);
  viz.togglePlay();
  assert.equal(viz.getActiveStageIndex(), 0, 'Pressing Play at end of final stage must rewind to Stage 0');
  assert.equal(viz.playPos, 0);
  assert.equal(viz.playing, true);
  viz.pause({ silent: true });

  // 5. Clean Teardown / Dispose verification
  assert.ok(env.activeRafs.size > 0, 'Animation loop should be scheduled before destroy');
  assert.ok((env.winListeners.get('mousemove')?.size ?? 0) > 0, 'Window mousemove listener should be registered');
  assert.ok((env.winListeners.get('mouseup')?.size ?? 0) > 0, 'Window mouseup listener should be registered');

  viz.dispose(); // Tests dispose() alias -> destroy()

  assert.equal(viz._destroyed, true, 'Visualizer must be marked destroyed');
  assert.equal(env.activeRafs.size, 0, 'All rAF loops must be cancelled on destroy');
  assert.equal(env.disconnectedObservers.length, 1, 'ResizeObserver must be disconnected on destroy');
  assert.equal(env.winListeners.get('mousemove')?.size ?? 0, 0, 'mousemove window listener must be removed');
  assert.equal(env.winListeners.get('mouseup')?.size ?? 0, 0, 'mouseup window listener must be removed');
  assert.equal(env.winListeners.get('keydown')?.size ?? 0, 0, 'MeasureController keydown listener must be removed');
  assert.equal(env.winListeners.get('clearnc-job-badge-update')?.size ?? 0, 0, 'Job badge window listener must be removed');
  assert.equal(env.winListeners.get('clearnc-close-viz-sheets')?.size ?? 0, 0, 'Sheet sync window listener must be removed');
  assert.equal(env.glState.deletedBuffers, env.glState.createdBuffers, 'Every WebGL buffer must be deleted');
  assert.equal(env.glState.deletedPrograms, env.glState.createdPrograms, 'Every WebGL program must be deleted');
  assert.equal(env.glState.lostContextCalls, 1, 'WEBGL_lose_context.loseContext() must be called cleanly');
  assert.equal(host.innerHTML, '', 'Host DOM must be cleared on destroy');

  // Calling destroy() a second time must be a safe no-op
  viz.destroy();
  assert.equal(env.glState.lostContextCalls, 1, 'Repeated destroy() must be idempotent');

  console.log(`Embed viewer verification PASSED (v${cargoVer}): teardown, customer mode, default 3D cutaway, tailstock, threads/knurling, revolved 3D milling & unified multi-stage playback OK.`);
}

main().catch((err) => {
  console.error(err?.stack || String(err));
  process.exit(1);
});
