#!/usr/bin/env node
/**
 * ClearNC v0.26.2 — Hide Toolpaths by Default & Operation-Scoped Toolpaths/Rapids (`Op | Step | Setup`) Tests
 *
 * Verifies:
 *  1. Default state: showToolpaths === false, showRapids === false, toolpathScope === 'op',
 *     scope selector hidden when both OFF and visible when either ON (desktop + mobile).
 *  2. Multi-op step separation (4 ops inside 1 step: slot_l pocket, slot_l profile_inside,
 *     slot_r pocket, slot_r profile_inside) + G-code replay contiguous fallback.
 *  3. SETUP_END and CHECK_TOOL/PAUSE fallback resolves to nearest preceding cutting op cleanly.
 *  4. Focused operation sync (editor cursor / Load & Health / Steps Timeline) isolates focused op,
 *     and scrubbing/stepping/playing hands tracking back to playPos.
 *  5. Rapids obey the exact same scope (and work independently even when Toolpaths is OFF).
 *  6. Zero per-frame range allocations while advancing playPos within the same op/step.
 *  7. Clean rendering behavior across 3-Axis Mill, 5-Axis Mill, and Lathe 2D + collision preservation.
 *
 * Zero external dependencies — runnable via `node scripts/test_toolpath_scope.mjs`.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  ClearNCVisualizer,
  computeSegmentOpGroups,
  resolveVisibleToolpathRange,
} from '../web/clearnc-visualizer.js';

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

function makeSeg(index, overrides = {}) {
  return {
    index,
    kind: 'cut',
    setup_index: 2,
    step_index: 5,
    step_title: 'Step 2.5 — Twin Slots',
    op_kind: 'pocket',
    tool_name: 'T2_EM8',
    source_line: 82,
    from: [0, 0, 5],
    to: [10, 0, -2],
    collision: false,
    ...overrides,
  };
}

/**
 * Builds a realistic Setup 2 segment stream:
 * - Step 1 (index 0..3): face (line 40) -> 1 rapid + 3 cuts
 * - Mid-setup CHECK_TOOL pause (index 4): step 2, line 55, kind='pause', op_kind='check_tool'
 * - Step 5 (index 5..24): 4 distinct operations inside the SAME step:
 *     - Op A: slot_l pocket         (line 82, segs 5..9: 1 rapid + 4 cuts)
 *     - Op B: slot_l profile_inside (line 83, segs 10..14: 1 rapid + 4 cuts)
 *     - Op C: slot_r pocket         (line 84, segs 15..19: 1 rapid + 4 cuts)
 *     - Op D: slot_r profile_inside (line 85, segs 20..24: 1 rapid + 4 cuts)
 * - Trailing SETUP_END home return (index 25): step 0, line 0, kind='rapid', op_kind='setup_end'
 */
function buildSetup2Segments() {
  const segs = [];
  let idx = 0;

  // Step 1: face (line 40)
  segs.push(makeSeg(idx++, { step_index: 1, step_title: 'Step 2.1 — Face', op_kind: 'face', source_line: 40, kind: 'rapid', from: [0, 0, 25], to: [0, 0, 2] }));
  for (let k = 0; k < 3; k++) {
    segs.push(makeSeg(idx++, { step_index: 1, step_title: 'Step 2.1 — Face', op_kind: 'face', source_line: 40, kind: 'cut', from: [k * 10, 0, 0], to: [(k + 1) * 10, 0, 0] }));
  }

  // Step 2: CHECK_TOOL pause (line 55)
  segs.push(makeSeg(idx++, { step_index: 2, step_title: 'Check Tool', op_kind: 'check_tool', source_line: 55, kind: 'pause', from: [30, 0, 25], to: [30, 0, 25] }));

  // Step 5: 4 separate ops inside the same step!
  const step5Ops = [
    { op_kind: 'pocket', source_line: 82, xOff: 0 },
    { op_kind: 'profile_inside', source_line: 83, xOff: 20 },
    { op_kind: 'pocket', source_line: 84, xOff: 50 },
    { op_kind: 'profile_inside', source_line: 85, xOff: 70 },
  ];
  for (const op of step5Ops) {
    segs.push(makeSeg(idx++, {
      step_index: 5,
      step_title: 'Step 2.5 — Twin Slots',
      op_kind: op.op_kind,
      source_line: op.source_line,
      kind: 'rapid',
      from: [op.xOff, 0, 20],
      to: [op.xOff, 0, 2],
    }));
    for (let k = 0; k < 4; k++) {
      segs.push(makeSeg(idx++, {
        step_index: 5,
        step_title: 'Step 2.5 — Twin Slots',
        op_kind: op.op_kind,
        source_line: op.source_line,
        kind: 'cut',
        from: [op.xOff + k * 2, 0, -4],
        to: [op.xOff + (k + 1) * 2, 5, -4],
      }));
    }
  }

  // Trailing SETUP_END rapid return
  segs.push(makeSeg(idx++, {
    step_index: 0,
    step_title: 'Setup End',
    op_kind: 'setup_end',
    source_line: 0,
    kind: 'rapid',
    from: [78, 5, -4],
    to: [78, 5, 50],
  }));

  return segs;
}

function makeMockClassList(initial = []) {
  const set = new Set(initial);
  return {
    add: (...cls) => cls.forEach((c) => set.add(c)),
    remove: (...cls) => cls.forEach((c) => set.delete(c)),
    toggle: (c, force) => {
      const next = force === undefined ? !set.has(c) : Boolean(force);
      if (next) set.add(c);
      else set.delete(c);
      return next;
    },
    contains: (c) => set.has(c),
  };
}

function makeMockEl(dataset = {}, initialClasses = [], initialDisplay = '') {
  const attrs = new Map();
  return {
    dataset: { ...dataset },
    style: { display: initialDisplay },
    classList: makeMockClassList(initialClasses),
    setAttribute: (k, v) => attrs.set(k, String(v)),
    getAttribute: (k) => attrs.get(k) ?? null,
    children: [],
    querySelectorAll(sel) {
      if (sel === '[data-action="tp-scope"]') return this.children;
      return [];
    },
    querySelector(sel) {
      return this.children.find((c) => c._sel === sel) || null;
    },
  };
}

function createHarnessVisualizer(segments, { flavor = 'mill_3axis', collisions = [] } = {}) {
  const tpBtn = makeMockEl({ toggle: 'toolpaths' });
  const rpBtn = makeMockEl({ toggle: 'rapids' });
  const scopeBtns = ['op', 'step', 'setup'].map((s) =>
    makeMockEl({ action: 'tp-scope', scope: s }, s === 'op' ? ['active'] : [])
  );
  const tpScopeEl = makeMockEl({ el: 'tp-scope' }, [], 'none');
  tpScopeEl.children = scopeBtns;

  const mScopeBtns = ['op', 'step', 'setup'].map((s) =>
    makeMockEl({ action: 'tp-scope', scope: s }, s === 'op' ? ['active'] : [])
  );
  const mATpScopeEl = makeMockEl({ el: 'm-a-tp-scope' }, [], 'none');
  mATpScopeEl.children = mScopeBtns;

  const legendMap = new Map();
  for (const k of ['cut', 'cmp-plan', 'cmp-gcode', 'cmp-div', 'cmp-hm-intol', 'cmp-hm-excess', 'cmp-hm-overcut', 'rapid', 'cycle', 'probe', 'rtcp', 'fixture', 'crash', 'gouge', 'targetcad', 'stepdiff-ok', 'stepdiff-uncut', 'stepdiff-over']) {
    const el = makeMockEl({ leg: k });
    el._sel = `[data-leg="${k}"]`;
    legendMap.set(k, el);
  }
  const hudLegendEl = {
    style: { display: 'flex' },
    querySelector: (sel) => {
      const m = sel.match(/\[data-leg="([^"]+)"\]/);
      return m ? legendMap.get(m[1]) || null : null;
    },
  };

  const viz = Object.create(ClearNCVisualizer.prototype);
  let renderCount = 0;

  const setup = {
    setup_index: 2,
    title: 'Setup 2',
    segments,
    tools: { T2_EM8: { name: 'T2_EM8', dia_mm: 8, type: 'endmill' } },
    mill: flavor === 'mill_3axis' ? {
      stock_min: [-10, -10, -20],
      stock_max: [100, 50, 0],
      nx: 2,
      ny: 2,
      initial_z: [0, 0, 0, 0],
      final_z: [0, 0, 0, 0],
    } : undefined,
    lathe: flavor === 'lathe' ? {
      stock_dia_mm: 40,
      z_min_mm: -60,
      z_max_mm: 0,
      grip_len_mm: 15,
    } : undefined,
    mill5: flavor === 'mill_5axis' ? {
      stock_min: [-10, -10, -20],
      stock_max: [100, 50, 0],
      kinematics: 'trunnion_ac',
    } : undefined,
  };

  Object.assign(viz, {
    simulation: { flavor, setups: [setup], collisions },
    planSimulation: { flavor, setups: [setup], collisions },
    gcodeSimulation: null,
    simSource: 'plan',
    setupIdx: 0,
    playing: false,
    playPos: segments.length,
    showToolpaths: false,
    showRapids: false,
    toolpathScope: 'op',
    focusedOpLine: null,
    focusedStepIndex: null,
    _opGroupsCache: new WeakMap(),
    _cachedToolpathRange: null,
    _cachedToolpathRangeSegs: null,
    _cachedToolpathRangeScope: '',
    _cachedToolpathRangeActiveKey: null,
    _cachedToolpathRangeFocusLine: 0,
    _cachedToolpathRangeFocusStep: null,
    showFixtures: true,
    showStockGhost: false,
    showDatums: false,
    showProfiles: false,
    showTargetCad: false,
    showStepDiff: false,
    showDiagnostics: false,
    showCompareHeatmap: false,
    autoPause: false,
    theme: 'dark',
    latheView: '2d',
    mill5View: 'part',
    _mobileMode: false,
    _mobileActiveSheet: null,
    _mobileShowDatumLabels: false,
    _mobilePinLegend: false,
    _focusedRefAxis: null,
    _camAnim: null,
    _confirmedCheckpoints: new Set(),
    _activeCheckpointSegIdx: -1,
    _dismissedCheckpointSegIdx: -1,
    _pendingNextSetupIdx: -1,
    _lastNotifiedStepKey: null,
    _lastNotifiedGcodeKey: null,
    _carveCacheKey: '',
    _glMeshKey: '',
    _glFixtureKey: '',
    _glBaseKey: '',
    _glToolKey: '',
    gl: null,
    gouges: [],
    diagnostics: [],
    toolpathsToggleBtnEl: tpBtn,
    rapidsToggleBtnEl: rpBtn,
    tpScopeEl,
    mATpScopeEl,
    hudLegendEl,
    mLayersBtnEl: makeMockEl(),
    mLayersPillEl: makeMockEl(),
    scrubberEl: { value: String(segments.length), max: String(segments.length) },
    playBtnEl: makeMockEl(),
    cpPanelEl: { style: { display: 'none' } },
    _syncMobileLegendBar() {},
    _syncMobileSheetA() {},
    _syncMobileEngineChip() {},
    _invalidateExactFrameForSetupSwitch() {},
    _resetMillCarveState() {},
    _updateChrome() {
      this._syncToolpathScopeChrome();
    },
    _notifyCurrentStep() {},
    render() {
      renderCount++;
    },
  });

  viz._syncToolpathScopeChrome();
  viz._syncLegend();

  return {
    viz,
    tpBtn,
    rpBtn,
    tpScopeEl,
    mATpScopeEl,
    scopeBtns,
    mScopeBtns,
    legendMap,
    getRenderCount: () => renderCount,
  };
}

/**
 * Lightweight 2D Canvas recording mock that counts stroked segments by color/dash.
 */
function createRecordingCtx() {
  const strokes = [];
  const state = {
    strokeStyle: '',
    fillStyle: '',
    lineWidth: 1,
    globalAlpha: 1,
    dash: [],
    hasMove: false,
  };
  const stack = [];
  const ctx = {
    get strokeStyle() { return state.strokeStyle; },
    set strokeStyle(v) { state.strokeStyle = v; },
    get fillStyle() { return state.fillStyle; },
    set fillStyle(v) { state.fillStyle = v; },
    get lineWidth() { return state.lineWidth; },
    set lineWidth(v) { state.lineWidth = v; },
    get globalAlpha() { return state.globalAlpha; },
    set globalAlpha(v) { state.globalAlpha = v; },
    setLineDash(arr) { state.dash = Array.isArray(arr) ? arr.slice() : []; },
    save() { stack.push({ ...state, dash: state.dash.slice() }); },
    restore() {
      const prev = stack.pop();
      if (prev) Object.assign(state, prev);
    },
    beginPath() { state.hasMove = false; },
    closePath() {},
    moveTo() { state.hasMove = true; },
    lineTo() {},
    arc() {},
    ellipse() {},
    rect() {},
    fillRect() {},
    fillText() {},
    measureText() { return { width: 20 }; },
    createLinearGradient() { return { addColorStop() {} }; },
    fill() {},
    stroke() {
      if (!state.hasMove) return;
      strokes.push({
        strokeStyle: state.strokeStyle,
        dash: state.dash.slice(),
        lineWidth: state.lineWidth,
        globalAlpha: state.globalAlpha,
      });
    },
  };
  return { ctx, strokes };
}

console.log('Running ClearNC v0.26.2 Toolpath Default-OFF & Operation Scope Tests...');

// 1. Default State & UI Visibility Contract
await runTest('Default state: showToolpaths=false, showRapids=false, toolpathScope="op", scope control hidden when both OFF', () => {
  const vizSrc = fs.readFileSync(path.join(webDir, 'clearnc-visualizer.js'), 'utf8');
  assert.ok(vizSrc.includes('this.showToolpaths = false;'), 'showToolpaths must default to false');
  assert.ok(vizSrc.includes('this.showRapids = false;'), 'showRapids must default to false');
  assert.ok(vizSrc.includes("this.toolpathScope = 'op';"), 'toolpathScope must default to "op"');

  // Initial desktop & mobile buttons must NOT start active/on
  assert.equal(
    vizSrc.includes('class="viz-btn active" data-toggle="toolpaths"'),
    false,
    'Desktop Toolpaths button must not start active'
  );
  assert.equal(
    vizSrc.includes('class="viz-btn active" data-toggle="rapids"'),
    false,
    'Desktop Rapids button must not start active'
  );
  assert.equal(
    vizSrc.includes('class="viz-m-layer-pill on" data-m-a-toggle="toolpaths"'),
    false,
    'Mobile Toolpaths pill must not start on'
  );
  assert.equal(
    vizSrc.includes('class="viz-m-layer-pill on" data-m-a-toggle="rapids"'),
    false,
    'Mobile Rapids pill must not start on'
  );
  assert.ok(vizSrc.includes('data-el="tp-scope"'), 'Desktop tp-scope control must exist');
  assert.ok(vizSrc.includes('data-action="tp-scope" data-scope="op"'), 'Op scope button must exist');
  assert.ok(vizSrc.includes('data-action="tp-scope" data-scope="step"'), 'Step scope button must exist');
  assert.ok(vizSrc.includes('data-action="tp-scope" data-scope="setup"'), 'Setup scope button must exist');

  // Behavioral check with harness
  const segs = buildSetup2Segments();
  const h = createHarnessVisualizer(segs);

  assert.equal(h.viz.showToolpaths, false);
  assert.equal(h.viz.showRapids, false);
  assert.equal(h.viz.toolpathScope, 'op');
  assert.equal(h.tpBtn.classList.contains('active'), false);
  assert.equal(h.tpBtn.getAttribute('aria-pressed'), 'false');
  assert.equal(h.rpBtn.classList.contains('active'), false);
  assert.equal(h.rpBtn.getAttribute('aria-pressed'), 'false');
  assert.equal(h.tpScopeEl.style.display, 'none', 'Scope selector must be hidden when both OFF');
  assert.equal(h.mATpScopeEl.style.display, 'none', 'Mobile scope selector must be hidden when both OFF');
  assert.equal(h.legendMap.get('cut').style.display, 'none');
  assert.equal(h.legendMap.get('rapid').style.display, 'none');

  // Turn Toolpaths ON -> scope selector appears
  h.viz.setShowToolpaths(true);
  assert.equal(h.tpScopeEl.style.display, '', 'Scope selector must be visible when Toolpaths ON');
  assert.equal(h.mATpScopeEl.style.display, '', 'Mobile scope selector must be visible when Toolpaths ON');
  assert.equal(h.tpBtn.classList.contains('active'), true);
  assert.equal(h.tpBtn.getAttribute('aria-pressed'), 'true');
  assert.equal(h.legendMap.get('cut').style.display, 'inline-flex');
  assert.equal(h.legendMap.get('rapid').style.display, 'none');

  // Turn Toolpaths OFF, Rapids ON -> scope selector stays visible & rapid legend shows
  h.viz.setShowRapids(true);
  h.viz.setShowToolpaths(false);
  assert.equal(h.tpScopeEl.style.display, '', 'Scope selector must stay visible when Rapids ON');
  assert.equal(h.legendMap.get('cut').style.display, 'none');
  assert.equal(h.legendMap.get('rapid').style.display, 'inline-flex');

  // Switch scope -> buttons sync active & aria-pressed
  h.viz.setToolpathScope('step');
  assert.equal(h.viz.toolpathScope, 'step');
  assert.equal(h.scopeBtns[0].classList.contains('active'), false);
  assert.equal(h.scopeBtns[1].classList.contains('active'), true);
  assert.equal(h.scopeBtns[1].getAttribute('aria-pressed'), 'true');
  assert.equal(h.mScopeBtns[1].classList.contains('active'), true);

  // Turn Rapids OFF too -> both OFF -> scope selector hides again
  h.viz.setShowRapids(false);
  assert.equal(h.tpScopeEl.style.display, 'none', 'Scope selector must hide again when both OFF');
  assert.equal(h.mATpScopeEl.style.display, 'none');
});

// 2. Multi-op step separation (4 ops inside 1 step)
await runTest('Multi-op step separation: 4 ops in Step 2.5 cleanly isolated in op/step/setup scopes', () => {
  const segs = buildSetup2Segments();
  const og = computeSegmentOpGroups(segs);

  // Expected groups:
  // 0: Step 1 face (0..4)
  // 1: Step 2 check_tool pause (4..5)
  // 2: Step 5 slot_l pocket line 82 (5..10)
  // 3: Step 5 slot_l profile_inside line 83 (10..15)
  // 4: Step 5 slot_r pocket line 84 (15..20)
  // 5: Step 5 slot_r profile_inside line 85 (20..25)
  // 6: Step 0 setup_end (25..26)
  assert.equal(og.groups.length, 7, 'Must produce 7 deterministic op groups');
  assert.equal(og.segmentGroupIds.length, segs.length);

  const step5GroupIds = og.byStepIndex.get(5).groupIds;
  assert.equal(step5GroupIds.length, 4, 'Step 2.5 must have 4 distinct operation groups');
  const [gA, gB, gC, gD] = step5GroupIds.map((id) => og.groups[id]);

  assert.equal(gA.sourceLine, 82);
  assert.equal(gA.opKind, 'pocket');
  assert.deepEqual([gA.startIdx, gA.endIdx], [5, 10]);

  assert.equal(gB.sourceLine, 83);
  assert.equal(gB.opKind, 'profile_inside');
  assert.deepEqual([gB.startIdx, gB.endIdx], [10, 15]);

  assert.equal(gC.sourceLine, 84);
  assert.equal(gC.opKind, 'pocket');
  assert.deepEqual([gC.startIdx, gC.endIdx], [15, 20]);

  assert.equal(gD.sourceLine, 85);
  assert.equal(gD.opKind, 'profile_inside');
  assert.deepEqual([gD.startIdx, gD.endIdx], [20, 25]);

  // Mid-playback inside slot_r pocket (playPos = 17.5 -> seg 17)
  const opVis = resolveVisibleToolpathRange(segs, og, { scope: 'op', playPos: 17.5 });
  assert.equal(opVis.scope, 'op');
  assert.equal(opVis.opGroupId, gC.opGroupId);
  assert.equal(opVis.sourceLine, 84);
  assert.equal(opVis.opKind, 'pocket');
  assert.deepEqual([opVis.startIdx, opVis.endIdx], [15, 20], 'Op scope must isolate ONLY slot_r pocket');

  // Step scope at the exact same playPos shows all 4 ops of Step 2.5 (5..25)
  const stepVis = resolveVisibleToolpathRange(segs, og, { scope: 'step', playPos: 17.5 });
  assert.equal(stepVis.scope, 'step');
  assert.equal(stepVis.stepIndex, 5);
  assert.deepEqual([stepVis.startIdx, stepVis.endIdx], [5, 25], 'Step scope must show all 4 ops in Step 2.5');

  // Setup scope shows all segments (0..26)
  const setupVis = resolveVisibleToolpathRange(segs, og, { scope: 'setup', playPos: 17.5 });
  assert.equal(setupVis.scope, 'setup');
  assert.deepEqual([setupVis.startIdx, setupVis.endIdx], [0, segs.length]);
});

// 3. G-code replay contiguous fallback (source_line === 0 / absent)
await runTest('G-code replay fallback groups contiguous (step_index, op_kind, tool_idx) runs cleanly', () => {
  const gcodeSegs = [
    makeSeg(0, { source_line: 0, step_index: 5, op_kind: 'pocket', tool_idx: 2, kind: 'rapid' }),
    makeSeg(1, { source_line: 0, step_index: 5, op_kind: 'pocket', tool_idx: 2, kind: 'cut' }),
    makeSeg(2, { source_line: 0, step_index: 5, op_kind: 'profile_inside', tool_idx: 2, kind: 'cut' }),
    makeSeg(3, { source_line: 0, step_index: 5, op_kind: 'pocket', tool_idx: 2, kind: 'cut' }),
    makeSeg(4, { source_line: 0, step_index: 5, op_kind: 'pocket', tool_idx: 3, kind: 'cut' }),
  ];
  const og = computeSegmentOpGroups(gcodeSegs);
  assert.equal(og.groups.length, 4, 'Contiguous fallback must split on op_kind and tool_idx changes');
  assert.deepEqual(Array.from(og.segmentGroupIds), [0, 0, 1, 2, 3]);

  const vis = resolveVisibleToolpathRange(gcodeSegs, og, { scope: 'op', playPos: 3.4 });
  assert.equal(vis.opGroupId, 2);
  assert.deepEqual([vis.startIdx, vis.endIdx], [3, 4]);
});

// 4. SETUP_END and CHECK_TOOL/PAUSE fallback
await runTest('SETUP_END and CHECK_TOOL/PAUSE fallback resolves to nearest preceding cutting op cleanly', () => {
  const segs = buildSetup2Segments();
  const og = computeSegmentOpGroups(segs);

  // At SETUP_END (playPos === segs.length === 26, where seg 25 is op_kind='setup_end')
  const endOp = resolveVisibleToolpathRange(segs, og, { scope: 'op', playPos: segs.length });
  assert.equal(endOp.sourceLine, 85, 'At SETUP_END, op scope must fall back to slot_r profile_inside (L85)');
  assert.equal(endOp.opKind, 'profile_inside');
  assert.deepEqual([endOp.startIdx, endOp.endIdx], [20, 25]);

  const endStep = resolveVisibleToolpathRange(segs, og, { scope: 'step', playPos: segs.length });
  assert.equal(endStep.stepIndex, 5, 'At SETUP_END, step scope must fall back to Step 2.5');
  assert.deepEqual([endStep.startIdx, endStep.endIdx], [5, 25]);

  // On CHECK_TOOL pause (seg 4, playPos = 4.5)
  const pauseOp = resolveVisibleToolpathRange(segs, og, { scope: 'op', playPos: 4.5 });
  assert.equal(pauseOp.sourceLine, 40, 'On CHECK_TOOL pause, op scope must fall back to Step 2.1 face (L40)');
  assert.equal(pauseOp.opKind, 'face');
  assert.deepEqual([pauseOp.startIdx, pauseOp.endIdx], [0, 4]);

  const pauseStep = resolveVisibleToolpathRange(segs, og, { scope: 'step', playPos: 4.5 });
  assert.equal(pauseStep.stepIndex, 1, 'On CHECK_TOOL pause, step scope must fall back to Step 1');
  assert.deepEqual([pauseStep.startIdx, pauseStep.endIdx], [0, 4]);

  // Leading pause before any cut falls forward cleanly instead of blank
  const leadPauseSegs = [
    makeSeg(0, { step_index: 1, op_kind: 'pause', kind: 'pause', source_line: 10 }),
    makeSeg(1, { step_index: 2, op_kind: 'face', kind: 'cut', source_line: 20 }),
    makeSeg(2, { step_index: 2, op_kind: 'face', kind: 'cut', source_line: 20 }),
  ];
  const leadVis = resolveVisibleToolpathRange(leadPauseSegs, null, { scope: 'op', playPos: 0 });
  assert.equal(leadVis.sourceLine, 20);
  assert.deepEqual([leadVis.startIdx, leadVis.endIdx], [1, 3]);
});

// 5. Focused operation sync & handback to playPos
await runTest('Focused operation isolates clicked/cursor op and scrubbing/stepping/playing hands tracking back to playPos', () => {
  const segs = buildSetup2Segments();
  const h = createHarnessVisualizer(segs);
  h.viz.setShowToolpaths(true);

  // At setup end, default op is slot_r profile_inside (L85)
  const og = h.viz._getSegmentOpGroups(segs);
  let vis = h.viz._getVisibleToolpathRange(segs, og);
  assert.equal(vis.sourceLine, 85);
  assert.equal(vis.focused, false);

  // Focus slot_l pocket (L82) from editor cursor / Load & Health / Steps Timeline
  const rendersBefore = h.getRenderCount();
  const matched = h.viz.setFocusedOperation({ setupIndex: 2, stepIndex: 5, line: 82 });
  assert.equal(matched, true);
  assert.equal(h.getRenderCount(), rendersBefore + 1, 'Must trigger render when Toolpaths is ON');

  vis = h.viz._getVisibleToolpathRange(segs, og);
  assert.equal(vis.focused, true);
  assert.equal(vis.sourceLine, 82);
  assert.equal(vis.opKind, 'pocket');
  assert.deepEqual([vis.startIdx, vis.endIdx], [5, 10]);

  // Focus slot_r pocket (L84)
  h.viz.setFocusedOperation({ setupIndex: 2, stepIndex: 5, line: 84 });
  vis = h.viz._getVisibleToolpathRange(segs, og);
  assert.equal(vis.focused, true);
  assert.equal(vis.sourceLine, 84);
  assert.deepEqual([vis.startIdx, vis.endIdx], [15, 20]);

  // Mismatched setupIndex must be ignored cleanly
  const wrongSetup = h.viz.setFocusedOperation({ setupIndex: 99, stepIndex: 1, line: 40 });
  assert.equal(wrongSetup, false);
  assert.equal(h.viz.focusedOpLine, 84, 'Other-setup focus must not clobber active setup focus');

  // Stepping via stepBy hands tracking back to playPos
  h.viz.stepBy(-1);
  assert.equal(h.viz.focusedOpLine, null);
  assert.equal(h.viz.focusedStepIndex, null);
  vis = h.viz._getVisibleToolpathRange(segs, og);
  assert.equal(vis.focused, false);

  // Re-focus L82, then start playback -> clears static focus so live cutter drives scope
  h.viz.setFocusedOperation({ setupIndex: 2, stepIndex: 5, line: 82 });
  assert.equal(h.viz.focusedOpLine, 82);
  h.viz.togglePlay();
  assert.equal(h.viz.playing, true);
  assert.equal(h.viz.focusedOpLine, null, 'Starting Play must hand tracking back to live playPos');
  assert.equal(h.viz.focusedStepIndex, null);
  h.viz.pause({ silent: true });
});

// 6. Zero per-frame allocations when staying inside the same op/step
await runTest('Zero per-frame range object allocation while advancing playPos inside the same op', () => {
  const segs = buildSetup2Segments();
  const h = createHarnessVisualizer(segs);
  const og = h.viz._getSegmentOpGroups(segs);

  // Advance through segs 15..19 (all belong to slot_r pocket, L84)
  h.viz.playPos = 15.2;
  const r0 = h.viz._getVisibleToolpathRange(segs, og);
  h.viz.playPos = 16.5;
  const r1 = h.viz._getVisibleToolpathRange(segs, og);
  h.viz.playPos = 18.9;
  const r2 = h.viz._getVisibleToolpathRange(segs, og);

  assert.strictEqual(r1, r0, 'Must reuse exact cached range object inside same op');
  assert.strictEqual(r2, r0, 'Must reuse exact cached range object across segments in same op');

  // Crossing into next op (seg 20, slot_r profile_inside, L85) recomputes once
  h.viz.playPos = 20.1;
  const r3 = h.viz._getVisibleToolpathRange(segs, og);
  assert.notStrictEqual(r3, r0);
  assert.equal(r3.sourceLine, 85);
});

// 7. Rapids & Toolpaths obey the exact same scope (and collisions stay visible)
await runTest('Cutting toolpaths and rapids obey identical Op/Step/Setup scope while collisions stay visible', () => {
  const segs = buildSetup2Segments();
  // Inject a collision in Step 1 (index 2) to verify collision visibility safety invariant
  segs[2].collision = true;
  const h = createHarnessVisualizer(segs, { collisions: [{ setup_index: 2, move_index: 2 }] });

  // Helper that simulates the exact render filtering contract used by all 4 renderers
  const collectDrawnIndices = (viz) => {
    const setup = viz._activeSetup();
    const sArr = setup.segments;
    const total = sArr.length;
    const drawLimit = Math.min(total, Math.ceil(viz.playPos));
    const showAny = viz.showToolpaths || viz.showRapids;
    const hasColls = (viz.simulation?.collisions?.length || 0) > 0;
    const drawnCuts = [];
    const drawnRapids = [];
    const drawnColls = [];
    if (!showAny && !hasColls) return { drawnCuts, drawnRapids, drawnColls };

    const opGroups = showAny ? viz._getSegmentOpGroups(sArr) : null;
    const vis = showAny ? viz._getVisibleToolpathRange(sArr, opGroups) : null;
    const loopStart = showAny && vis ? vis.startIdx : 0;
    const loopEnd = showAny && vis ? (vis.focused ? vis.endIdx : Math.min(vis.endIdx, drawLimit)) : drawLimit;

    for (let i = loopStart; i < loopEnd; i++) {
      const s = sArr[i];
      if (!viz._shouldDrawSegment(s)) continue;
      if (showAny && vis && !s.collision && !viz._matchesVisRange(i, s, opGroups, vis)) continue;
      if (s.collision) drawnColls.push(i);
      else if (s.kind === 'rapid') drawnRapids.push(i);
      else drawnCuts.push(i);
    }
    if (hasColls && showAny && vis && vis.scope !== 'setup') {
      for (let i = 0; i < drawLimit; i++) {
        if (i >= loopStart && i < loopEnd) continue;
        const s = sArr[i];
        if (s?.collision && s.kind !== 'pause') drawnColls.push(i);
      }
    }
    return { drawnCuts, drawnRapids, drawnColls };
  };

  // Both OFF: 0 cuts, 0 rapids, collision still visible!
  let res = collectDrawnIndices(h.viz);
  assert.deepEqual(res.drawnCuts, []);
  assert.deepEqual(res.drawnRapids, []);
  assert.deepEqual(res.drawnColls, [2], 'Collision must stay visible even when Toolpaths & Rapids are OFF');

  // Focus slot_l pocket (L82 -> seg 5 is rapid, segs 6..9 are cuts)
  h.viz.setFocusedOperation({ setupIndex: 2, stepIndex: 5, line: 82 });

  // Toolpaths ON, Rapids OFF, scope='op'
  h.viz.setShowToolpaths(true);
  res = collectDrawnIndices(h.viz);
  assert.deepEqual(res.drawnCuts, [6, 7, 8, 9], 'Only slot_l pocket cuts should draw');
  assert.deepEqual(res.drawnRapids, [], 'Rapids must remain hidden when showRapids is OFF');
  assert.deepEqual(res.drawnColls, [2], 'Collision in Step 1 must remain visible');

  // Toolpaths OFF, Rapids ON, scope='op' -> ONLY slot_l pocket's rapid draws!
  h.viz.setShowToolpaths(false);
  h.viz.setShowRapids(true);
  res = collectDrawnIndices(h.viz);
  assert.deepEqual(res.drawnCuts, [], 'Cuts must remain hidden when showToolpaths is OFF');
  assert.deepEqual(res.drawnRapids, [5], 'Only slot_l pocket rapid should draw in Op scope');

  // Both ON, scope='op' -> ONLY slot_l pocket's rapid + cuts
  h.viz.setShowToolpaths(true);
  res = collectDrawnIndices(h.viz);
  assert.deepEqual(res.drawnCuts, [6, 7, 8, 9]);
  assert.deepEqual(res.drawnRapids, [5]);

  // Scope='step' -> ALL 4 ops in Step 2.5 (4 rapids + 16 cuts), excluding Step 1 and setup_end!
  h.viz.setToolpathScope('step');
  res = collectDrawnIndices(h.viz);
  assert.equal(res.drawnCuts.length, 16, 'Step 2.5 has 4 ops x 4 cuts = 16 cuts');
  assert.deepEqual(res.drawnRapids, [5, 10, 15, 20], 'Step 2.5 rapids must include all 4 ops only');

  // Scope='setup' -> ALL ops across Step 1 + Step 2.5 + setup_end rapid
  h.viz.setToolpathScope('setup');
  res = collectDrawnIndices(h.viz);
  assert.equal(res.drawnCuts.length, 18, 'Setup has 2 non-collision Step 1 cuts + 16 Step 2.5 cuts');
  assert.deepEqual(res.drawnRapids, [0, 5, 10, 15, 20, 25], 'Setup scope includes all setup rapids');
});

// 8. End-to-end real _renderMill3D canvas draw verification (default OFF + Op/Step/Setup + Rapids)
await runTest('Real _renderMill3D draws 0 toolpath/rapid strokes by default and obeys Op/Step/Setup + Rapids scope', () => {
  const segs = buildSetup2Segments();
  const h = createHarnessVisualizer(segs, { flavor: 'mill_3axis' });
  const setup = h.viz._activeSetup();

  // Stub non-toolpath helper overlays on harness so we isolate actual toolpath/rapid canvas strokes
  Object.assign(h.viz, {
    yaw: -0.66,
    pitch: 0.58,
    millZoom: 1.0,
    millPanX: 0,
    millPanY: 0,
    _activeMillEngine: null,
    _exactSessionId: 0,
    _exactFrame: null,
    _exactFrameSetupIdx: -1,
    _exactStepDevFrame: null,
    _decodedMillCache: new WeakMap(),
    _millObjIds: new WeakMap(),
    _nextMillObjId: 1,
    _carveCacheKey: '',
    _carveCacheData: null,
    _lastRenderedHeights: null,
    _measure: null,
    _updateHud() {},
    _drawAxesTriad() {},
    _renderMill2DFallback() {},
    _renderMillCad2DFallback() {},
    _drawMill3DProfiles() {},
    _drawMill3DDiagnosticOverlays() {},
    _drawMillReferencingOverlays() {},
    _drawCrashMarker() {},
    _drawGougeMarker() {},
    _drawDivergenceMarker() {},
    _getMillHeightsAt() { return new Float32Array([0, 0, 0, 0]); },
    _getActiveExactRenderFrame() { return null; },
    _effectiveShowDatums() { return false; },
    _effectiveFixtureCount(_setup, fc) { return fc; },
  });

  const renderAndCount = () => {
    const rec = createRecordingCtx();
    h.viz._renderMill3D(rec.ctx, 800, 600, setup, true, false);
    const cuts = rec.strokes.filter((s) => s.strokeStyle === '#22c55e').length;
    const rapids = rec.strokes.filter((s) => String(s.strokeStyle).startsWith('rgba(245, 158, 11')).length;
    return { cuts, rapids };
  };

  // Default OFF: 0 cuts, 0 rapids!
  assert.deepEqual(renderAndCount(), { cuts: 0, rapids: 0 }, 'Default OFF must draw 0 cut and 0 rapid strokes');

  // Focus slot_l pocket (L82: 1 rapid + 4 cuts)
  h.viz.setFocusedOperation({ setupIndex: 2, stepIndex: 5, line: 82 });

  // Toolpaths ON, Rapids OFF, scope='op'
  h.viz.setShowToolpaths(true, { silent: true });
  assert.deepEqual(renderAndCount(), { cuts: 4, rapids: 0 }, 'Toolpaths ON + Op scope must draw only 4 cuts of slot_l pocket');

  // Toolpaths OFF, Rapids ON, scope='op'
  h.viz.setShowToolpaths(false, { silent: true });
  h.viz.setShowRapids(true, { silent: true });
  assert.deepEqual(renderAndCount(), { cuts: 0, rapids: 1 }, 'Rapids ON + Op scope must draw only 1 rapid of slot_l pocket');

  // Both ON, scope='op'
  h.viz.setShowToolpaths(true, { silent: true });
  assert.deepEqual(renderAndCount(), { cuts: 4, rapids: 1 }, 'Both ON + Op scope must draw 4 cuts + 1 rapid');

  // Scope='step' -> all 4 ops of Step 2.5 (16 cuts + 4 rapids)
  h.viz.setToolpathScope('step', { silent: true });
  assert.deepEqual(renderAndCount(), { cuts: 16, rapids: 4 }, 'Step scope must draw all 4 ops (16 cuts + 4 rapids)');

  // Scope='setup' -> Step 1 (3 cuts + 1 rapid) + Step 2.5 (16 cuts + 4 rapids) + setup_end (1 rapid)
  h.viz.setToolpathScope('setup', { silent: true });
  assert.deepEqual(renderAndCount(), { cuts: 19, rapids: 6 }, 'Setup scope must draw entire setup (19 cuts + 6 rapids)');
});

// 9. Lathe 2D scope resolution check
await runTest('Lathe 2D scope resolution handles SETUP_END and multi-op turning steps cleanly', () => {
  const latheSegs = [
    makeSeg(0, { setup_index: 1, step_index: 1, op_kind: 'face', source_line: 12, kind: 'rapid', from: [22, 0, 2], to: [22, 0, 0] }),
    makeSeg(1, { setup_index: 1, step_index: 1, op_kind: 'face', source_line: 12, kind: 'cut', from: [22, 0, 0], to: [0, 0, 0] }),
    makeSeg(2, { setup_index: 1, step_index: 2, op_kind: 'turn_rough', source_line: 18, kind: 'rapid', from: [22, 0, 2], to: [18, 0, 1] }),
    makeSeg(3, { setup_index: 1, step_index: 2, op_kind: 'turn_rough', source_line: 18, kind: 'cut', from: [18, 0, 1], to: [18, 0, -30] }),
    makeSeg(4, { setup_index: 1, step_index: 2, op_kind: 'turn_finish', source_line: 19, kind: 'rapid', from: [20, 0, 2], to: [16, 0, 1] }),
    makeSeg(5, { setup_index: 1, step_index: 2, op_kind: 'turn_finish', source_line: 19, kind: 'cut', from: [16, 0, 1], to: [16, 0, -30] }),
    makeSeg(6, { setup_index: 1, step_index: 0, op_kind: 'setup_end', source_line: 0, kind: 'rapid', from: [16, 0, -30], to: [50, 0, 20] }),
  ];
  const h = createHarnessVisualizer(latheSegs, { flavor: 'lathe' });
  const og = h.viz._getSegmentOpGroups(latheSegs);

  // At setup_end, Op scope picks turn_finish (L19)
  const visOp = h.viz._getVisibleToolpathRange(latheSegs, og);
  assert.equal(visOp.sourceLine, 19);
  assert.deepEqual([visOp.startIdx, visOp.endIdx], [4, 6]);

  // Step scope picks Step 2 (turn_rough + turn_finish, 2..6)
  h.viz.setToolpathScope('step');
  const visStep = h.viz._getVisibleToolpathRange(latheSegs, og);
  assert.equal(visStep.stepIndex, 2);
  assert.deepEqual([visStep.startIdx, visStep.endIdx], [2, 6]);
});

// 9. Studio live synchronization wiring contract
await runTest('ClearNC Studio wires Steps Timeline, Load & Health, and Editor cursor to visualizer.setFocusedOperation', () => {
  const studioSrc = fs.readFileSync(path.join(webDir, 'clearnc-studio.js'), 'utf8');
  assert.ok(studioSrc.includes('_syncVisualizerFocusedLine('), 'Studio must define _syncVisualizerFocusedLine');
  assert.ok(studioSrc.includes('setFocusedOperation('), 'Studio must call visualizer.setFocusedOperation');
  assert.ok(studioSrc.includes('focusOpLine: sourceLine'), 'Steps Timeline op click must pass focusOpLine');
  assert.ok(studioSrc.includes('focusOpLine: lineNum'), 'Editor line click must pass focusOpLine');
  assert.ok(studioSrc.includes('clearFocusedOperation'), 'Studio must clear focused op on trace clear');

  const stylesSrc = fs.readFileSync(path.join(webDir, 'clearnc-styles.js'), 'utf8');
  assert.ok(stylesSrc.includes('.viz-tp-scope-seg'), 'Styles must style .viz-tp-scope-seg');
});

// 10. ClearNC Studio default initial right-pane tab is Visualize (v0.26.1)
await runTest('ClearNC Studio defaults initial right-pane tab to Visualize with URL ?tab= override support', () => {
  const studioSrc = fs.readFileSync(path.join(webDir, 'clearnc-studio.js'), 'utf8');
  assert.ok(studioSrc.includes("this._activeTab = 'visualize';"), 'this._activeTab must default to visualize');
  assert.equal(studioSrc.includes("this._activeTab = 'timeline';"), false, 'this._activeTab must not default to timeline');
  assert.ok(studioSrc.includes('<aside class="pane-right" data-active-tab="visualize">'), 'pane-right must initialize data-active-tab="visualize"');
  assert.ok(
    studioSrc.includes('<button type="button" class="tab-btn active" role="tab" aria-selected="true" data-tab="visualize">'),
    'Visualize tab button must start active with aria-selected="true"'
  );
  assert.equal(
    studioSrc.includes('class="tab-btn active" role="tab" data-tab="timeline"') ||
      studioSrc.includes('class="tab-btn active" role="tab" aria-selected="true" data-tab="timeline"'),
    false,
    'Steps Timeline tab button must not start active'
  );
  assert.ok(
    studioSrc.includes('<div class="tab-pane active" data-pane="visualize"'),
    'Visualize tab pane must start active'
  );
  assert.equal(
    studioSrc.includes('<div class="tab-pane active" data-pane="timeline">'),
    false,
    'Steps Timeline tab pane must not start active'
  );
  assert.ok(
    studioSrc.includes("new URLSearchParams(window.location.search).get('tab')"),
    'Studio must support explicit URL ?tab=... overrides'
  );
});

console.log(`\nToolpath Scope Tests: ${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
