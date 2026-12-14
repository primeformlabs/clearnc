#!/usr/bin/env node
/**
 * Comprehensive unit & WASM integration tests for ClearNC Studio v0.24.11:
 *  - Resolved Operation Recipe (full `resolved_recipe` + graceful fallback)
 *  - Operation-level "Use Auto" (`stripCuttingOverridesFromOp`, editor hover + drawer)
 *  - Program-level "Auto All…" with Live Impact Preview & "Keep finishing overrides" safeguard
 *  - Single-transaction Undo (`Ctrl+Z`) verification on `ClearNCEditor`
 *  - Real `web/clearnc.wasm` compile verification (0 syntax errors after every source rewrite)
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  ClearNCHealthPanel,
  AUTO_STRIPPABLE_CUTTING_KEYS,
  isOpFinishing,
  getRemovableCuttingKeysForOp,
  stripCuttingOverridesFromOp,
  stripCuttingOverridesInSource,
  applyOperationParamEditsInSource,
  getOperationTunerParamSpecs,
  normalizeRecipeOrigin,
  formatEffectiveParamValue,
  resolveOperationRecipe,
  renderResolvedRecipeHtml,
  computeAutoAllImpactSummary,
  computeOpWhatIfComparison,
  buildAutoDefaultsEditorIndex,
} from '../web/clearnc-health.js';
import { ClearNCEditor } from '../web/clearnc-editor.js';
import { FoldManager } from '../web/clearnc-folding.js';
import { extractProgramContext } from '../web/clearnc-highlighter.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');
const wasmPath = path.join(repoRoot, 'web', 'clearnc.wasm');

let passed = 0;
function test(name, fn) {
  fn();
  passed++;
  console.log(`  ok  ${name}`);
}

async function testAsync(name, fn) {
  await fn();
  passed++;
  console.log(`  ok  ${name}`);
}

/* ===== WASM HELPER ===== */

let wasmExports = null;
async function getWasmExports() {
  if (wasmExports) return wasmExports;
  assert.ok(fs.existsSync(wasmPath), `Expected WASM at ${wasmPath}`);
  const bytes = fs.readFileSync(wasmPath);
  const { instance } = await WebAssembly.instantiate(bytes, {});
  wasmExports = instance.exports;
  return wasmExports;
}

async function compileWithWasm(source) {
  const e = await getWasmExports();
  const enc = new TextEncoder();
  const dec = new TextDecoder('utf-8');
  const payload = enc.encode(
    JSON.stringify({
      source,
      optimize_tool_changes: true,
      resolution: 'fast',
    })
  );
  const ptr = e.clearnc_alloc(payload.length);
  try {
    new Uint8Array(e.memory.buffer, ptr, payload.length).set(payload);
    e.clearnc_compile(ptr, payload.length);
    return JSON.parse(
      dec.decode(new Uint8Array(e.memory.buffer, e.clearnc_result_ptr(), e.clearnc_result_len()))
    );
  } finally {
    e.clearnc_free(ptr, payload.length);
  }
}

function findLine(source, needle) {
  const idx = source.split('\n').findIndex((l) => l.includes(needle));
  assert.ok(idx >= 0, `Could not locate line containing: ${needle}`);
  return idx + 1;
}

/* ===== REALISTIC 2-SETUP SUS304 FIXTURE (single-line, multi-line, comments, defaults, finishing) ===== */

const MULTI_SETUP_SUS304 = `clearnc v1

program "SUS304_AutoAll_Test" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}

stock {
  form: block
  size: (120mm, 80mm, 22mm)
}

tools {
  tool fm_50 { type: face_mill, dia: 50mm, flutes: 4, flute_len: 10mm, reach: 35mm }
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 32mm, center_cutting: true }
  tool em_6  { type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 18mm, reach: 24mm, center_cutting: true }
  tool dr_5  { type: twist_drill, dia: 5mm, flutes: 2, flute_len: 30mm, reach: 42mm }
}

contour pocket_main { rect center: (0mm, 0mm), size: (60mm, 34mm), corner_rad: 6mm }
contour back_slot   { rect center: (0mm, 0mm), size: (40mm, 14mm), corner_rad: 4mm }

setup "Op 1 - Top" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -17mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Rough & Finish Top" {
    defaults { speed: 1800 rpm, coolant: flood }
    face_mill { tool: fm_50, from_z: 2mm, to_z: 0mm, step_down: 1.0mm, step_over: 65%, feed: 320 mm/min, } // top face
    pocket {
      tool: em_10,
      boundary: pocket_main,
      z_top: 0mm,
      z_bottom: -10mm,
      leave_wall: 0.25mm,
      leave_floor: 0.1mm,
      step_down: 2.0mm, // manual axial
      step_over: 45%,
      entry: helix(dia: 6mm, ramp: 2deg),
      feed: 430 mm/min,
      comp_mode: cam
    }
    profile_inside { tool: em_6, contour: pocket_main, z_top: 0mm, z_bottom: -10mm, step_down: 10mm, lead_in: arc(rad: 1.5mm), speed: 4600 rpm, feed: 520 mm/min, comp_mode: wear }
    drill { tool: dr_5, at: [(-42mm, 0mm)], z_top: 0mm, depth: 12mm, peck: 3mm, speed: 1900 rpm, feed: 140 mm/min }
  }
}

setup "Op 2 - Back" (axis: -Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -17mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Back Slot" {
    pocket { tool: em_6, boundary: back_slot, z_top: 0mm, z_bottom: -6mm, leave_wall: 0.2mm, step_down: 1.5mm, step_over: 40%, speed: 3200 rpm, feed: 360 mm/min }
    profile_inside { tool: em_6, contour: back_slot, z_top: 0mm, z_bottom: -6mm, lead_in: arc(rad: 1.2mm), speed: 4200 rpm, feed: 480 mm/min, comp_mode: wear }
  }
}
`;

function buildMockMultiSetupAudit(src) {
  const faceLine = findLine(src, 'face_mill { tool: fm_50');
  const pocket1Line = findLine(src, '    pocket {');
  const prof1Line = findLine(src, 'profile_inside { tool: em_6, contour: pocket_main');
  const drillLine = findLine(src, 'drill { tool: dr_5');
  const pocket2Line = findLine(src, 'pocket { tool: em_6, boundary: back_slot');
  const prof2Line = findLine(src, 'profile_inside { tool: em_6, contour: back_slot');

  return {
    total_ops: 6,
    redundant_count: 2,
    conservative_count: 6,
    aggressive_count: 2,
    custom_count: 2,
    auto_applied_count: 8,
    ops: [
      {
        setup_index: 1,
        setup_title: 'Op 1 - Top',
        step_index: 1,
        step_title: 'Rough & Finish Top',
        op_index: 1,
        op_kind: 'face_mill',
        source_line: faceLine,
        tool_name: 'fm_50',
        is_finishing: false,
        auto_applied: [],
        explicit_diffs: [
          { key: 'speed', user_value: '1800 rpm', auto_value: '955 rpm', delta_pct: 88, verdict: 'aggressive', source_origin: 'step_default', inline_removable: false },
          { key: 'step_down', user_value: '1.0mm', auto_value: '1.5mm', delta_pct: -33, verdict: 'conservative', source_origin: 'op', inline_removable: true },
          { key: 'step_over', user_value: '65%', auto_value: '65%', delta_pct: 0, verdict: 'same', source_origin: 'op', inline_removable: true },
          { key: 'feed', user_value: '320 mm/min', auto_value: '460 mm/min', delta_pct: -30, verdict: 'conservative', source_origin: 'op', inline_removable: true },
        ],
        resolved_recipe: {
          strategy: 'Face Mill',
          rct_active: false,
          z_levels: 2,
          params: [
            { key: 'speed', label: 'Speed', value: '1800 rpm', origin: 'step_default' },
            { key: 'feed', label: 'Feed', value: '320 mm/min', origin: 'manual' },
            { key: 'step_over', label: 'Step-over', value: '65%', origin: 'manual' },
            { key: 'step_down', label: 'Step-down', value: '1.0 mm', origin: 'manual' },
          ],
        },
      },
      {
        setup_index: 1,
        setup_title: 'Op 1 - Top',
        step_index: 1,
        step_title: 'Rough & Finish Top',
        op_index: 2,
        op_kind: 'pocket',
        source_line: pocket1Line,
        tool_name: 'em_10',
        is_finishing: false,
        auto_applied: [],
        explicit_diffs: [
          { key: 'speed', user_value: '1800 rpm', auto_value: '2200 rpm', delta_pct: -18, verdict: 'conservative', source_origin: 'step_default', inline_removable: false },
          { key: 'step_down', user_value: '2.0mm', auto_value: '7.4mm', delta_pct: -73, verdict: 'conservative', source_origin: 'op', inline_removable: true },
          { key: 'step_over', user_value: '45%', auto_value: '15%', delta_pct: 200, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
          { key: 'entry', user_value: 'helix(dia: 6mm, ramp: 2deg)', auto_value: 'helix(dia: 6mm, ramp: 2deg)', delta_pct: 0, verdict: 'same', source_origin: 'op', inline_removable: true },
          { key: 'feed', user_value: '430 mm/min', auto_value: '602 mm/min', delta_pct: -29, verdict: 'conservative', source_origin: 'op', inline_removable: true },
          // Non-cutting params audited on op line MUST NOT be stripped by Use Auto / Auto All!
          { key: 'leave_wall', user_value: '0.25mm', auto_value: '0.2mm', delta_pct: 25, verdict: 'custom', source_origin: 'op', inline_removable: true },
          { key: 'comp_mode', user_value: 'cam', auto_value: 'cam', delta_pct: 0, verdict: 'same', source_origin: 'op', inline_removable: true },
        ],
        resolved_recipe: {
          strategy: 'Conventional Pocket',
          rct_active: false,
          z_levels: 5,
          params: [
            { key: 'speed', label: 'Speed', value: '1800 rpm', origin: 'step_default' },
            { key: 'feed', label: 'Feed', value: '430 mm/min', origin: 'manual' },
            { key: 'step_over', label: 'Step-over', value: '45% (4.5 mm)', origin: 'manual' },
            { key: 'step_down', label: 'Step-down', value: '2.0 mm', origin: 'manual' },
          ],
        },
      },
      {
        setup_index: 1,
        setup_title: 'Op 1 - Top',
        step_index: 1,
        step_title: 'Rough & Finish Top',
        op_index: 3,
        op_kind: 'profile_inside',
        source_line: prof1Line,
        tool_name: 'em_6',
        is_finishing: true,
        auto_applied: [{ key: 'leave_wall', value: '0mm' }],
        explicit_diffs: [
          { key: 'step_down', user_value: '10mm', auto_value: '10mm', delta_pct: 0, verdict: 'same', source_origin: 'op', inline_removable: true },
          { key: 'lead_in', user_value: 'arc(rad: 1.5mm)', auto_value: 'arc(rad: 1.5mm)', delta_pct: 0, verdict: 'same', source_origin: 'op', inline_removable: true },
          { key: 'speed', user_value: '4600 rpm', auto_value: '3800 rpm', delta_pct: 21, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
          { key: 'feed', user_value: '520 mm/min', auto_value: '445 mm/min', delta_pct: 17, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
          { key: 'comp_mode', user_value: 'wear', auto_value: 'cam', delta_pct: null, verdict: 'custom', source_origin: 'op', inline_removable: true },
        ],
        resolved_recipe: {
          strategy: 'Profile Finish',
          rct_active: false,
          z_levels: 1,
          params: [
            { key: 'speed', label: 'Speed', value: '4600 rpm', origin: 'manual' },
            { key: 'feed', label: 'Feed', value: '520 mm/min', origin: 'manual' },
            { key: 'step_down', label: 'Step-down', value: '10.0 mm', origin: 'manual' },
          ],
        },
      },
      {
        setup_index: 1,
        setup_title: 'Op 1 - Top',
        step_index: 1,
        step_title: 'Rough & Finish Top',
        op_index: 4,
        op_kind: 'drill',
        source_line: drillLine,
        tool_name: 'dr_5',
        is_finishing: false,
        auto_applied: [],
        explicit_diffs: [
          { key: 'peck', user_value: '3mm', auto_value: '2.5mm', delta_pct: 20, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
          { key: 'speed', user_value: '1900 rpm', auto_value: '1600 rpm', delta_pct: 19, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
          { key: 'feed', user_value: '140 mm/min', auto_value: '120 mm/min', delta_pct: 17, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
          // depth MUST NEVER be stripped even if listed!
          { key: 'depth', user_value: '12mm', auto_value: '12mm', delta_pct: 0, verdict: 'same', source_origin: 'op', inline_removable: true },
        ],
        resolved_recipe: {
          strategy: 'Peck Drill',
          rct_active: false,
          params: [
            { key: 'speed', label: 'Speed', value: '1900 rpm', origin: 'manual' },
            { key: 'feed', label: 'Feed', value: '140 mm/min', origin: 'manual' },
            { key: 'peck', label: 'Peck', value: '3.0 mm', origin: 'manual' },
          ],
        },
      },
      {
        setup_index: 2,
        setup_title: 'Op 2 - Back',
        step_index: 1,
        step_title: 'Back Slot',
        op_index: 1,
        op_kind: 'pocket',
        source_line: pocket2Line,
        tool_name: 'em_6',
        is_finishing: false,
        auto_applied: [],
        explicit_diffs: [
          { key: 'step_down', user_value: '1.5mm', auto_value: '5.5mm', delta_pct: -73, verdict: 'conservative', source_origin: 'op', inline_removable: true },
          { key: 'step_over', user_value: '40%', auto_value: '15%', delta_pct: 167, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
          { key: 'speed', user_value: '3200 rpm', auto_value: '3400 rpm', delta_pct: -6, verdict: 'conservative', source_origin: 'op', inline_removable: true },
          { key: 'feed', user_value: '360 mm/min', auto_value: '510 mm/min', delta_pct: -29, verdict: 'conservative', source_origin: 'op', inline_removable: true },
        ],
        resolved_recipe: {
          strategy: 'Conventional Pocket',
          rct_active: false,
          z_levels: 4,
          params: [
            { key: 'speed', label: 'Speed', value: '3200 rpm', origin: 'manual' },
            { key: 'feed', label: 'Feed', value: '360 mm/min', origin: 'manual' },
            { key: 'step_over', label: 'Step-over', value: '40%', origin: 'manual' },
            { key: 'step_down', label: 'Step-down', value: '1.5 mm', origin: 'manual' },
          ],
        },
      },
      {
        setup_index: 2,
        setup_title: 'Op 2 - Back',
        step_index: 1,
        step_title: 'Back Slot',
        op_index: 2,
        op_kind: 'profile_inside',
        source_line: prof2Line,
        tool_name: 'em_6',
        is_finishing: true,
        auto_applied: [],
        explicit_diffs: [
          { key: 'lead_in', user_value: 'arc(rad: 1.2mm)', auto_value: 'arc(rad: 1.2mm)', delta_pct: 0, verdict: 'same', source_origin: 'op', inline_removable: true },
          { key: 'speed', user_value: '4200 rpm', auto_value: '3800 rpm', delta_pct: 11, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
          { key: 'feed', user_value: '480 mm/min', auto_value: '445 mm/min', delta_pct: 8, verdict: 'aggressive', source_origin: 'op', inline_removable: true },
        ],
        resolved_recipe: {
          strategy: 'Profile Finish',
          rct_active: false,
          z_levels: 1,
          params: [
            { key: 'speed', label: 'Speed', value: '4200 rpm', origin: 'manual' },
            { key: 'feed', label: 'Feed', value: '480 mm/min', origin: 'manual' },
          ],
        },
      },
    ],
    step_suggestions: [],
  };
}

console.log('Running ClearNC v0.24.11 Resolved Recipe, Use Auto & Auto All tests...');

/* ===== 1. STRICT SAFETY INVARIANT & PURE SOURCE-STRIPPING HELPER ===== */

test('AUTO_STRIPPABLE_CUTTING_KEYS strictly excludes geometry, tool, depth, allowances, comp_mode', () => {
  for (const allowed of ['speed', 'feed', 'step_down', 'step_over', 'peck', 'entry', 'lead_in', 'lead_out', 'strategy']) {
    assert.equal(AUTO_STRIPPABLE_CUTTING_KEYS.has(allowed), true, `${allowed} should be allowed`);
  }
  for (const forbidden of [
    'tool', 'boundary', 'contour', 'profile', 'z_top', 'z_bottom', 'depth',
    'leave_wall', 'leave_floor', 'comp_mode', 'coolant', 'cut_direction', 'x', 'y',
  ]) {
    assert.equal(AUTO_STRIPPABLE_CUTTING_KEYS.has(forbidden), false, `${forbidden} MUST NEVER be strippable`);
  }
});

test('stripCuttingOverridesFromOp strips multi-line pocket cutting keys while preserving allowances, comp_mode, comments, and defaults {}', () => {
  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);
  const pocketOp = audit.ops[1];
  const removable = getRemovableCuttingKeysForOp(pocketOp, MULTI_SETUP_SUS304);
  assert.deepEqual(removable, ['step_down', 'step_over', 'entry', 'feed']);

  const res = stripCuttingOverridesFromOp(MULTI_SETUP_SUS304, pocketOp);
  assert.equal(res.changed, true);
  assert.equal(res.removedCount, 4);
  assert.deepEqual(res.removedKeys, ['step_down', 'step_over', 'entry', 'feed']);

  // Protected fields & defaults {} MUST remain intact
  assert.ok(res.source.includes('defaults { speed: 1800 rpm, coolant: flood }'));
  assert.ok(res.source.includes('tool: em_10'));
  assert.ok(res.source.includes('boundary: pocket_main'));
  assert.ok(res.source.includes('z_top: 0mm'));
  assert.ok(res.source.includes('z_bottom: -10mm'));
  assert.ok(res.source.includes('leave_wall: 0.25mm'));
  assert.ok(res.source.includes('leave_floor: 0.1mm'));
  assert.ok(res.source.includes('comp_mode: cam'));
  assert.ok(res.source.includes('// manual axial'));

  // Stripped cutting overrides gone from Op 1 pocket
  assert.ok(!res.source.includes('step_down: 2.0mm'));
  assert.ok(!res.source.includes('step_over: 45%'));
  assert.ok(!res.source.includes('entry: helix('));
  assert.ok(!res.source.includes('feed: 430 mm/min'));

  // Other ops untouched
  assert.ok(res.source.includes('feed: 520 mm/min'));
  assert.ok(res.source.includes('step_down: 1.5mm'));
});

test('stripCuttingOverridesFromOp handles trailing comma + inline comment on face_mill and protects drill depth', () => {
  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);

  const faceRes = stripCuttingOverridesFromOp(MULTI_SETUP_SUS304, audit.ops[0]);
  assert.equal(faceRes.changed, true);
  assert.deepEqual(faceRes.removedKeys, ['step_down', 'step_over', 'feed']);
  assert.ok(faceRes.source.includes('face_mill { tool: fm_50, from_z: 2mm, to_z: 0mm } // top face'));
  assert.ok(faceRes.source.includes('defaults { speed: 1800 rpm, coolant: flood }'));

  const drillRes = stripCuttingOverridesFromOp(MULTI_SETUP_SUS304, audit.ops[3]);
  assert.equal(drillRes.changed, true);
  assert.deepEqual(drillRes.removedKeys, ['peck', 'speed', 'feed']);
  assert.ok(drillRes.source.includes('drill { tool: dr_5, at: [(-42mm, 0mm)], z_top: 0mm, depth: 12mm }'));
});

test('getRemovableCuttingKeysForOp & stripCuttingOverridesFromOp detect explicit inline strategy: <non-auto> even when absent from explicit_diffs', () => {
  const srcHemOnly = '    pocket { tool: em_10, boundary: b1, z_top: 0mm, z_bottom: -10mm, strategy: hem }';
  const opAllAutoExceptStrategy = {
    source_line: 1,
    op_kind: 'pocket',
    explicit_diffs: [],
    auto_applied: [
      { key: 'speed', value: '2200 rpm' },
      { key: 'feed', value: '500 mm/min' },
      { key: 'step_over', value: '15%' },
      { key: 'step_down', value: '7.4mm' },
    ],
  };

  // Explicit `strategy: hem` detected directly from inline source even with empty explicit_diffs!
  assert.deepEqual(getRemovableCuttingKeysForOp(opAllAutoExceptStrategy, srcHemOnly), ['strategy']);
  const rHem = stripCuttingOverridesFromOp(srcHemOnly, opAllAutoExceptStrategy);
  assert.equal(rHem.changed, true);
  assert.deepEqual(rHem.removedKeys, ['strategy']);
  assert.equal(rHem.source, '    pocket { tool: em_10, boundary: b1, z_top: 0mm, z_bottom: -10mm }');

  // `strategy: auto` inline is NOT treated as a manual non-auto override
  const srcStrategyAuto = '    pocket { tool: em_10, boundary: b1, z_top: 0mm, z_bottom: -10mm, strategy: auto }';
  assert.deepEqual(getRemovableCuttingKeysForOp(opAllAutoExceptStrategy, srcStrategyAuto), []);

  // Explicit `inline_removable: false` still protects `strategy` from stripping
  const opBlockedStrategy = {
    source_line: 1,
    op_kind: 'pocket',
    explicit_diffs: [
      { key: 'strategy', source_origin: 'step_default', inline_removable: false },
    ],
  };
  assert.deepEqual(getRemovableCuttingKeysForOp(opBlockedStrategy, srcHemOnly), []);

  // Without source, resolved_recipe marking strategy as manual is also detected
  const opRecipeManualStrategy = {
    source_line: 1,
    op_kind: 'pocket',
    explicit_diffs: [],
    resolved_recipe: {
      strategy: 'HEM Adaptive',
      params: [{ key: 'strategy', label: 'Strategy', value: 'hem', origin: 'manual' }],
    },
  };
  assert.deepEqual(getRemovableCuttingKeysForOp(opRecipeManualStrategy), ['strategy']);

  // Combined with other audited cutting overrides
  const srcBoth = '    pocket { tool: em_10, boundary: b1, z_top: 0mm, z_bottom: -5mm, strategy: conventional, feed: 400 mm/min }';
  const opWithFeedAndStrategy = {
    source_line: 1,
    op_kind: 'pocket',
    explicit_diffs: [{ key: 'feed', source_origin: 'op', inline_removable: true }],
  };
  const rBoth = stripCuttingOverridesFromOp(srcBoth, opWithFeedAndStrategy);
  assert.equal(rBoth.changed, true);
  assert.deepEqual(rBoth.removedKeys, ['feed', 'strategy']);
  assert.equal(rBoth.source, '    pocket { tool: em_10, boundary: b1, z_top: 0mm, z_bottom: -5mm }');
});

let autoAllKeepFinSrc = '';
let autoAllIncludeFinSrc = '';
let autoAllSetup2Src = '';

test('stripCuttingOverridesInSource respects keepFinishing=true (default), keepFinishing=false, and setupIndex scoping', () => {
  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);

  // Default keepFinishing: true -> skips both profile_inside finishing ops
  const rKeep = stripCuttingOverridesInSource(MULTI_SETUP_SUS304, audit, { keepFinishing: true });
  assert.equal(rKeep.changed, true);
  assert.equal(rKeep.opCount, 4); // face_mill, pocket1, drill, pocket2
  assert.equal(rKeep.removedCount, 3 + 4 + 3 + 4);
  assert.equal(rKeep.skippedFinishingOpCount, 2);
  assert.equal(rKeep.skippedFinishingParamCount, 4 + 3);
  autoAllKeepFinSrc = rKeep.source;

  // Finishing ops preserved intact!
  assert.ok(rKeep.source.includes('speed: 4600 rpm, feed: 520 mm/min, comp_mode: wear'));
  assert.ok(rKeep.source.includes('speed: 4200 rpm, feed: 480 mm/min, comp_mode: wear'));
  // Shared defaults {} block preserved intact!
  assert.ok(rKeep.source.includes('defaults { speed: 1800 rpm, coolant: flood }'));
  // No syntax-breaking comma artifacts
  assert.ok(!rKeep.source.includes(', ,'));
  assert.ok(!rKeep.source.includes(',,'));
  assert.ok(!rKeep.source.includes('{ ,'));

  // keepFinishing: false -> strips finishing ops too, still preserving comp_mode: wear & allowances
  const rAll = stripCuttingOverridesInSource(MULTI_SETUP_SUS304, audit, { keepFinishing: false });
  assert.equal(rAll.opCount, 6);
  assert.equal(rAll.skippedFinishingOpCount, 0);
  assert.equal(rAll.removedCount, 3 + 4 + 4 + 3 + 4 + 3);
  assert.ok(!rAll.source.includes('speed: 4600 rpm'));
  assert.ok(!rAll.source.includes('speed: 4200 rpm'));
  assert.equal((rAll.source.match(/comp_mode: wear/g) || []).length, 2, 'comp_mode: wear must stay intact');
  assert.ok(rAll.source.includes('defaults { speed: 1800 rpm, coolant: flood }'));
  autoAllIncludeFinSrc = rAll.source;

  // setupIndex: 2 + keepFinishing: true -> only Setup 2 pocket stripped, Setup 1 untouched!
  const rSetup2 = stripCuttingOverridesInSource(MULTI_SETUP_SUS304, audit, {
    keepFinishing: true,
    setupIndex: 2,
  });
  assert.equal(rSetup2.opCount, 1);
  assert.equal(rSetup2.removedCount, 4);
  assert.equal(rSetup2.skippedFinishingOpCount, 1);
  assert.ok(rSetup2.source.includes('step_down: 2.0mm'), 'Setup 1 pocket must stay untouched');
  assert.ok(!rSetup2.source.includes('step_down: 1.5mm'), 'Setup 2 pocket must be stripped');
  assert.ok(rSetup2.source.includes('speed: 4200 rpm'), 'Setup 2 finishing profile preserved');
  autoAllSetup2Src = rSetup2.source;
});

await testAsync('ALL stripped source variants compile cleanly through web/clearnc.wasm with 0 errors', async () => {
  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);
  const singleOpMultiLine = stripCuttingOverridesFromOp(MULTI_SETUP_SUS304, audit.ops[1]).source;

  for (const [label, src] of [
    ['original', MULTI_SETUP_SUS304],
    ['single-op multi-line pocket', singleOpMultiLine],
    ['auto-all keepFinishing=true', autoAllKeepFinSrc],
    ['auto-all keepFinishing=false', autoAllIncludeFinSrc],
    ['auto-all setupIndex=2', autoAllSetup2Src],
  ]) {
    const res = await compileWithWasm(src);
    const errors = (res.validation?.diagnostics || []).filter((d) => d.severity === 'error');
    assert.equal(res.ok, true, `${label} failed WASM compile: ${JSON.stringify(errors)}`);
    assert.equal(errors.length, 0, `${label} produced validation errors: ${JSON.stringify(errors)}`);
  }
});

/* ===== 2. RESOLVED RECIPE RENDERING (FULL BACKEND CONTRACT + GRACEFUL FALLBACK) ===== */

test('resolveOperationRecipe & renderResolvedRecipeHtml render full HEM Adaptive + RCT recipe with effective feed & origin tags', () => {
  const auditOp = {
    source_line: 32,
    op_kind: 'pocket',
    is_finishing: false,
    resolved_recipe: {
      strategy: 'HEM Adaptive + RCT',
      rct_active: true,
      rct_factor: 1.4,
      z_levels: 5,
      params: [
        { key: 'speed', label: 'Speed', value: '1800 rpm', origin: 'step_default' },
        { key: 'feed', label: 'Feed', value: '430 mm/min', effective_value: '602 mm/min', origin: 'manual' },
        { key: 'step_over', label: 'Step-over', value: '15% (1.8 mm)', origin: 'auto' },
        { key: 'step_down', label: 'Step-down', value: '7.40 mm', origin: 'auto' },
      ],
    },
  };

  assert.equal(formatEffectiveParamValue('430 mm/min', '602 mm/min'), '430 → 602 mm/min');
  assert.deepEqual(normalizeRecipeOrigin('step_default'), { code: 'default', label: 'Default' });
  assert.deepEqual(normalizeRecipeOrigin('program_default'), { code: 'default', label: 'Default' });
  assert.deepEqual(normalizeRecipeOrigin('manual'), { code: 'manual', label: 'Manual' });
  assert.deepEqual(normalizeRecipeOrigin('auto'), { code: 'auto', label: 'Auto' });

  const recipe = resolveOperationRecipe(null, auditOp);
  assert.equal(recipe.isFallback, false);
  assert.equal(recipe.strategy, 'HEM Adaptive + RCT');
  assert.equal(recipe.rctActive, true);
  assert.equal(recipe.rctFactor, 1.4);
  assert.equal(recipe.zLevels, 5);
  assert.equal(recipe.params.length, 4);

  const html = renderResolvedRecipeHtml(recipe, { compact: true });
  assert.ok(html.includes('HEM Adaptive + RCT'));
  assert.ok(html.includes('ph-recipe-strategy is-rct'));
  assert.ok(html.includes('5 Z-levels'));
  assert.ok(html.includes('430 → 602 mm/min'));
  assert.ok(html.includes('>Default<'));
  assert.ok(html.includes('>Manual<'));
  assert.ok(html.includes('>Auto<'));
});

test('resolveOperationRecipe gracefully synthesizes fallback recipe when resolved_recipe is absent (older WASM)', () => {
  const legacyAuditOp = {
    source_line: 25,
    op_kind: 'profile_inside',
    auto_applied: [
      { key: 'speed', value: '3800 rpm' },
      { key: 'step_down', value: '8.0mm' },
    ],
    explicit_diffs: [
      { key: 'feed', user_value: '520 mm/min', auto_value: '445 mm/min', verdict: 'aggressive', source_origin: 'op' },
    ],
  };
  const healthOp = {
    op_kind: 'profile_inside',
    is_milling: true,
    speed: { prog_value: 3800, prog_unit: 'rpm' },
    feed: { prog_value: 520, prog_unit: 'mm/min' },
    doc: { prog_value: 8, prog_unit: 'mm' },
  };

  assert.equal(isOpFinishing(legacyAuditOp, healthOp), true, 'profile_inside without leave_wall > 0 infers finishing');
  const recipe = resolveOperationRecipe(healthOp, legacyAuditOp);
  assert.equal(recipe.isFallback, true);
  assert.equal(recipe.strategy, 'Profile Finish');
  assert.deepEqual(
    recipe.params.map((p) => [p.key, p.value, p.origin.label]),
    [
      ['speed', '3800 rpm', 'Auto'],
      ['feed', '520 mm/min', 'Manual'],
      ['step_down', '8.0mm', 'Auto'],
    ]
  );

  const html = renderResolvedRecipeHtml(recipe);
  assert.ok(html.includes('Profile Finish'));
  assert.ok(html.includes('3800 rpm'));
  assert.ok(html.includes('520 mm/min'));
});

/* ===== 3. LIVE IMPACT PREVIEW CALCULATION & UI PANEL RENDERING ===== */

test('computeAutoAllImpactSummary calculates cycle delta, Opt/Warn/Risk delta, regression highlight, and strategy upgrades', () => {
  const beforeCompile = {
    ok: true,
    estimated_cycle_seconds: 180,
    validation: { diagnostics: [] },
    process_health: {
      total_cycle_s: 180,
      optimal_count: 3,
      caution_count: 2,
      risk_count: 1,
      ops: [],
    },
    auto_defaults_audit: {
      ops: [
        {
          setup_index: 1, step_index: 1, op_index: 1, op_kind: 'pocket', source_line: 30,
          resolved_recipe: { strategy: 'Conventional Pocket', rct_active: false, params: [] },
        },
        {
          setup_index: 2, step_index: 1, op_index: 1, op_kind: 'pocket', source_line: 48,
          resolved_recipe: { strategy: 'Conventional Pocket', rct_active: false, params: [] },
        },
      ],
    },
  };

  const afterBetterCompile = {
    ok: true,
    estimated_cycle_seconds: 135,
    validation: { diagnostics: [] },
    process_health: {
      total_cycle_s: 135,
      optimal_count: 5,
      caution_count: 1,
      risk_count: 0,
      ops: [],
    },
    auto_defaults_audit: {
      ops: [
        {
          setup_index: 1, step_index: 1, op_index: 1, op_kind: 'pocket', source_line: 30,
          resolved_recipe: { strategy: 'HEM Adaptive + RCT', rct_active: true, params: [] },
        },
        {
          setup_index: 2, step_index: 1, op_index: 1, op_kind: 'pocket', source_line: 48,
          resolved_recipe: { strategy: 'HEM Adaptive + RCT', rct_active: true, params: [] },
        },
      ],
    },
  };

  const stripRes = { removedCount: 8, opCount: 2, skippedFinishingOpCount: 2, skippedFinishingParamCount: 5, changed: true };
  const better = computeAutoAllImpactSummary(beforeCompile, afterBetterCompile, stripRes);
  assert.equal(better.cycleBeforeS, 180);
  assert.equal(better.cycleAfterS, 135);
  assert.equal(Math.round(better.cycleDeltaPct), -25);
  assert.deepEqual(better.healthBefore, { opt: 3, warn: 2, risk: 1 });
  assert.deepEqual(better.healthAfter, { opt: 5, warn: 1, risk: 0 });
  assert.equal(better.hasHealthRegression, false);
  assert.deepEqual(better.strategyUpgrades, [{ to: 'HEM Adaptive + RCT', count: 2, label: '2 ops → HEM Adaptive + RCT' }]);

  // Regression case: new Warn appears -> must flag amber regression!
  const afterWarnCompile = {
    ...afterBetterCompile,
    process_health: { total_cycle_s: 150, optimal_count: 2, caution_count: 3, risk_count: 1, ops: [] },
  };
  const regressed = computeAutoAllImpactSummary(beforeCompile, afterWarnCompile, stripRes);
  assert.equal(regressed.hasHealthRegression, true);
  assert.equal(regressed.warnDelta, 1);
  assert.equal(regressed.riskDelta, 0);
});

await testAsync('ClearNCHealthPanel renders Resolved Recipe, Op Use Auto (N), Auto All… preview, scope selector & finishing toggle', async () => {
  const stubMount = {
    innerHTML: '',
    querySelector: () => null,
    querySelectorAll: () => [],
  };

  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);
  const previewCalls = [];
  const report = {
    material_family: 'Stainless Steel',
    material_input: 'SUS304',
    machine_name: 'Haas VF-2',
    machine_power_kw: 15,
    peak_load_pct: 48,
    peak_deflection_um: 14,
    total_cycle_s: 180,
    optimal_count: 4,
    caution_count: 2,
    risk_count: 0,
    ops: audit.ops.map((a) => ({
      setup_index: a.setup_index,
      setup_title: a.setup_title,
      step_index: a.step_index,
      step_title: a.step_title,
      op_index: a.op_index,
      op_kind: a.op_kind,
      source_line: a.source_line,
      tool_summary: a.tool_name,
      overall_status: 'optimal',
      spindle_load_pct: 32,
      deflection_um: 10,
      est_cycle_s: 30,
      speed: { label: 'Speed', prog_value: 2000, prog_unit: 'rpm', opt_min: 1500, opt_max: 2500, scale_min: 500, scale_max: 4000, status: 'optimal' },
      feed: { label: 'Feed', prog_value: 430, prog_unit: 'mm/min', opt_min: 350, opt_max: 650, scale_min: 100, scale_max: 900, status: 'optimal' },
      doc: { label: 'Axial Stepdown', prog_value: 2, prog_unit: 'mm', opt_min: 1.5, opt_max: 8, scale_min: 0.5, scale_max: 10, status: 'optimal' },
    })),
  };

  const panel = new ClearNCHealthPanel(stubMount, {
    onPreviewAutoAll: async ({ keepFinishing, setupIndex }) => {
      previewCalls.push({ keepFinishing, setupIndex });
      const stripResult = stripCuttingOverridesInSource(MULTI_SETUP_SUS304, audit, { keepFinishing, setupIndex });
      const impact = {
        removedCount: stripResult.removedCount,
        opCount: stripResult.opCount,
        skippedFinishingOpCount: stripResult.skippedFinishingOpCount,
        skippedFinishingParamCount: stripResult.skippedFinishingParamCount,
        cycleBeforeS: 180,
        cycleAfterS: keepFinishing ? 144 : 132,
        cycleDeltaS: keepFinishing ? -36 : -48,
        cycleDeltaPct: keepFinishing ? -20 : -26.7,
        healthBefore: { opt: 4, warn: 2, risk: 0 },
        healthAfter: keepFinishing ? { opt: 6, warn: 0, risk: 0 } : { opt: 3, warn: 3, risk: 0 },
        optDelta: keepFinishing ? 2 : -1,
        warnDelta: keepFinishing ? -2 : 1,
        riskDelta: 0,
        newErrorCount: 0,
        hasHealthRegression: !keepFinishing,
        strategyUpgrades: [{ to: 'HEM Adaptive + RCT', count: 2, label: '2 ops → HEM Adaptive + RCT' }],
      };
      return { candidateSource: stripResult.source, stripResult, impact };
    },
  });

  panel.setReport(report, audit);

  // Header shows both Clean Redundant and Auto All…
  assert.ok(stubMount.innerHTML.includes('Clean Redundant'));
  assert.ok(stubMount.innerHTML.includes('Auto All…'));
  // Op cards render Resolved Recipe + op-level Use Auto (N)
  assert.ok(stubMount.innerHTML.includes('ph-recipe-row'));
  assert.ok(stubMount.innerHTML.includes('Conventional Pocket'));
  assert.ok(stubMount.innerHTML.includes('5 Z-levels'));
  assert.ok(stubMount.innerHTML.includes('Use Auto (4)'));

  // Expanded drawer renders per-op group row with Use Auto (N) + Finish tag
  panel.autoDefaultsExpanded = true;
  panel.render();
  assert.ok(stubMount.innerHTML.includes('ad-op-group-row'));
  assert.ok(stubMount.innerHTML.includes('ad-finish-tag'));

  // Open Auto All… preview (keepFinishing defaults to true; 2 setups -> scope selector rendered!)
  await panel.openAutoAllPreview();
  assert.equal(previewCalls.length, 1);
  assert.deepEqual(previewCalls[0], { keepFinishing: true, setupIndex: null });
  assert.ok(stubMount.innerHTML.includes('Auto All — Live Impact Preview'));
  assert.ok(stubMount.innerHTML.includes('Keep finishing overrides'));
  assert.ok(stubMount.innerHTML.includes('All Setups (2)'));
  assert.ok(stubMount.innerHTML.includes('Switching 14 parameters across 4 operations to Auto'));
  assert.ok(stubMount.innerHTML.includes('2 finishing ops preserved'));
  assert.ok(stubMount.innerHTML.includes('2 ops → HEM Adaptive + RCT'));
  assert.ok(stubMount.innerHTML.includes('Apply Auto All'));
  assert.ok(!stubMount.innerHTML.includes('is-regression-warn'));

  // Uncheck Keep finishing overrides -> immediately recomputes & highlights new Warn in amber!
  await panel.setAutoAllKeepFinishing(false);
  assert.equal(previewCalls.length, 2);
  assert.deepEqual(previewCalls[1], { keepFinishing: false, setupIndex: null });
  assert.ok(stubMount.innerHTML.includes('Switching 21 parameters across 6 operations to Auto'));
  assert.ok(stubMount.innerHTML.includes('is-regression-warn'));
  assert.ok(stubMount.innerHTML.includes('+1 Warn'));
});

/* ===== 4. LIVE WASM END-TO-END IMPACT PREVIEW ===== */

await testAsync('Live web/clearnc.wasm before/after compile produces valid Auto All impact preview', async () => {
  const beforeCompile = await compileWithWasm(MULTI_SETUP_SUS304);
  assert.equal(beforeCompile.ok, true);
  assert.ok(beforeCompile.auto_defaults_audit, 'Expected auto_defaults_audit from WASM');

  const stripRes = stripCuttingOverridesInSource(MULTI_SETUP_SUS304, beforeCompile.auto_defaults_audit, {
    keepFinishing: true,
  });
  assert.equal(stripRes.changed, true, 'Expected live WASM audit to detect removable cutting overrides');

  const afterCompile = await compileWithWasm(stripRes.source);
  assert.equal(afterCompile.ok, true, 'Expected live stripped source to compile cleanly in WASM');

  const impact = computeAutoAllImpactSummary(beforeCompile, afterCompile, stripRes);
  assert.ok(impact.removedCount > 0);
  assert.ok(impact.opCount > 0);
  assert.ok(impact.cycleBeforeS !== null && impact.cycleAfterS !== null);
  assert.equal(impact.newErrorCount, 0);
});

/* ===== 5. EDITOR HOVER RECIPE & SINGLE-TRANSACTION UNDO (Ctrl+Z) ===== */

test('ClearNCEditor renders operation hover Resolved Recipe + Use Auto (N) and supports single-transaction undo for both Op Use Auto and Auto All', () => {
  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);
  // Upgrade op 1's recipe to HEM Adaptive + RCT for tooltip verification
  audit.ops[1].resolved_recipe = {
    strategy: 'HEM Adaptive + RCT',
    rct_active: true,
    rct_factor: 1.4,
    z_levels: 5,
    params: [
      { key: 'speed', label: 'Speed', value: '1800 rpm', origin: 'step_default' },
      { key: 'feed', label: 'Feed', value: '430 mm/min', effective_value: '602 mm/min', origin: 'manual' },
      { key: 'step_over', label: 'Step-over', value: '15% (1.8 mm)', origin: 'auto' },
      { key: 'step_down', label: 'Step-down', value: '7.40 mm', origin: 'auto' },
    ],
  };

  // Minimal harness bound to real ClearNCEditor prototype methods (setValue, undo, redo, _applyOpUseAuto, _renderOpRecipeHoverHtml)
  const opUseAutoEvents = [];
  const ed = Object.create(ClearNCEditor.prototype);
  ed.mode = 'edit';
  ed.value = '';
  ed.lastValue = '';
  ed.activeLine = 1;
  ed.activeCol = 1;
  ed._undoStack = [];
  ed._redoStack = [];
  ed._maxHistory = 200;
  ed._lastTypingSnapTs = 0;
  ed._lastTypingDir = 0;
  ed._lastSelStart = 0;
  ed._lastSelEnd = 0;
  ed._navBackStack = [];
  ed._navForwardStack = [];
  ed._ctxTimer = null;
  ed.findVisible = false;
  ed.gotoVisible = false;
  ed.folding = new FoldManager('');
  ed.programCtx = extractProgramContext('');
  ed.textareaEl = { value: '', selectionStart: 0, selectionEnd: 0, scrollTop: 0, scrollLeft: 0, focus() {}, setSelectionRange() {} };
  ed.highlightEl = { scrollTop: 0, scrollLeft: 0 };
  ed.onChange = () => {};
  ed.onOpUseAuto = (ln, kind, res) => opUseAutoEvents.push({ ln, kind, removedCount: res.removedCount });
  ed._clearHoverTooltip = () => {};
  ed._hideAutocomplete = () => {};
  ed._exitTabSession = () => {};
  ed._updateCursorMetrics = () => {};
  ed._ensureLineVisible = () => {};
  ed._syncScroll = () => {};
  ed._syncTextareaDisplay = (s0, s1) => {
    ed.textareaEl.value = ed.folding.projection.displayText;
    ed.textareaEl.selectionStart = s0;
    ed.textareaEl.selectionEnd = s1;
  };
  ed._syncAutoDefaultsToggleBtn = () => {};
  ed.render = () => {};

  // Load initial document (clean history)
  ed.setValue(MULTI_SETUP_SUS304, { silent: true, keepHistory: false });
  ed.setAutoDefaultsAudit(audit, MULTI_SETUP_SUS304, null);
  assert.equal(ed._undoStack.length, 0);

  // Verify buildAutoDefaultsEditorIndex populates allOpsByLine & removableKeysByLine
  const idx = buildAutoDefaultsEditorIndex(MULTI_SETUP_SUS304, audit);
  const pocketLine = audit.ops[1].source_line;
  assert.equal(idx.allOpsByLine.get(pocketLine)?.op_kind, 'pocket');
  assert.deepEqual(idx.removableKeysByLine.get(pocketLine), ['step_down', 'step_over', 'entry', 'feed']);

  // Verify hover card HTML in Edit mode vs View mode
  const hoverEdit = ed._renderOpRecipeHoverHtml(audit.ops[1], false);
  assert.equal(hoverEdit.interactive, true);
  assert.ok(hoverEdit.html.includes('Resolved Recipe'));
  assert.ok(hoverEdit.html.includes('HEM Adaptive + RCT'));
  assert.ok(hoverEdit.html.includes('430 → 602 mm/min'));
  assert.ok(hoverEdit.html.includes('Use Auto (4)'));

  ed.mode = 'view';
  const hoverView = ed._renderOpRecipeHoverHtml(audit.ops[1], false);
  assert.equal(hoverView.interactive, false);
  assert.ok(!hoverView.html.includes('Use Auto (4)'));
  ed.mode = 'edit';

  // 1) Operation-level Use Auto -> ONE single undoable transaction!
  const applied = ed._applyOpUseAuto(pocketLine, 'pocket');
  assert.equal(applied, true);
  assert.equal(opUseAutoEvents.length, 1);
  assert.equal(opUseAutoEvents[0].removedCount, 4);
  assert.equal(ed._undoStack.length, 1, 'Op Use Auto must push exactly ONE undo snapshot');
  assert.ok(!ed.value.includes('step_down: 2.0mm'));

  // Single Ctrl+Z restores exact previous source byte-for-byte
  assert.equal(ed.undo(), true);
  assert.equal(ed.value, MULTI_SETUP_SUS304);
  assert.equal(ed._undoStack.length, 0);

  // 2) Program-level Auto All -> ONE single undoable transaction!
  ed.setValue(autoAllKeepFinSrc, { silent: false, keepHistory: true });
  assert.equal(ed._undoStack.length, 1, 'Auto All must push exactly ONE undo snapshot');
  assert.notEqual(ed.value, MULTI_SETUP_SUS304);

  // Single Ctrl+Z restores exact original source byte-for-byte!
  assert.equal(ed.undo(), true);
  assert.equal(ed.value, MULTI_SETUP_SUS304);
  assert.equal(ed._undoStack.length, 0);

  // Redo reapplies Auto All cleanly
  assert.equal(ed.redo(), true);
  assert.equal(ed.value, autoAllKeepFinSrc);
});

/* ===== 6. UPGRADED INTERACTIVE HEALTH CARDS (#158): FULL PARAMS, BENCHMARK, WHAT-IF & AUTO-SCROLL ===== */

test('applyOperationParamEditsInSource omits, updates, and inserts cutting params cleanly without touching defaults {} or geometry', () => {
  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);
  const pocketLine = audit.ops[1].source_line;
  const faceLine = audit.ops[0].source_line;
  const defaultsLine = findLine(MULTI_SETUP_SUS304, 'defaults { speed: 1800 rpm');

  // 1) Refuses to touch `defaults { ... }` line directly
  const defAttempt = applyOperationParamEditsInSource(MULTI_SETUP_SUS304, defaultsLine, {
    speed: '2400 rpm',
  });
  assert.equal(defAttempt.changed, false);
  assert.equal(defAttempt.source, MULTI_SETUP_SUS304);

  // 2) Multi-line pocket: omit step_down & entry, update step_over, INSERT strategy & speed (overriding step default!)
  const rPocket = applyOperationParamEditsInSource(
    MULTI_SETUP_SUS304,
    pocketLine,
    {
      step_down: null,
      entry: 'auto',
      step_over: { value: 15, unit: '%' },
      strategy: 'adaptive',
      speed: { value: 2200, unit: 'rpm' },
      // Non-cutting keys MUST be ignored
      leave_wall: null,
      tool: 'em_6',
      comp_mode: null,
    },
    { opKind: 'pocket' }
  );
  assert.equal(rPocket.changed, true);
  assert.deepEqual(rPocket.omittedKeys, ['step_down', 'entry']);
  assert.deepEqual(rPocket.appliedKeys, ['step_over', 'strategy', 'speed']);
  assert.ok(rPocket.source.includes('defaults { speed: 1800 rpm, coolant: flood }'), 'defaults {} MUST remain untouched');
  assert.ok(rPocket.source.includes('leave_wall: 0.25mm'));
  assert.ok(rPocket.source.includes('comp_mode: cam'));
  assert.ok(rPocket.source.includes('step_over: 15%'));
  assert.ok(rPocket.source.includes('strategy: adaptive'));
  assert.ok(rPocket.source.includes('speed: 2200 rpm'));
  assert.ok(!rPocket.source.includes('step_down: 2.0mm'));
  assert.ok(!rPocket.source.includes('entry: helix('));
  assert.ok(rPocket.source.includes('// manual axial'), 'inline comment preserved');

  // 3) Single-line face_mill (with trailing comma + comment): omit feed, insert speed inline
  const rFace = applyOperationParamEditsInSource(
    MULTI_SETUP_SUS304,
    faceLine,
    { feed: null, step_over: '70%', speed: '1100 rpm' },
    { opKind: 'face_mill' }
  );
  assert.equal(rFace.changed, true);
  assert.ok(rFace.source.includes('step_over: 70%'));
  assert.ok(rFace.source.includes('speed: 1100 rpm'));
  assert.ok(!rFace.source.includes('feed: 320 mm/min'));
  assert.ok(rFace.source.includes('// top face'));
  assert.ok(rFace.source.includes('defaults { speed: 1800 rpm, coolant: flood }'));
});

await testAsync('applyOperationParamEditsInSource rewritten multi-line & single-line ops compile with 0 errors in live WASM', async () => {
  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);
  const pocketLine = audit.ops[1].source_line;
  const faceLine = audit.ops[0].source_line;
  const drillLine = audit.ops[3].source_line;

  const r1 = applyOperationParamEditsInSource(
    MULTI_SETUP_SUS304,
    pocketLine,
    { strategy: 'hem', step_over: '15%', step_down: null, speed: '2200 rpm', entry: 'ramp' },
    { opKind: 'pocket' }
  );
  const r2 = applyOperationParamEditsInSource(
    r1.source,
    faceLine,
    { step_over: '70%', step_down: '1.2mm', speed: '1100 rpm', feed: null },
    { opKind: 'face_mill' }
  );
  const r3 = applyOperationParamEditsInSource(
    r2.source,
    drillLine,
    { peck: null, speed: '1750 rpm', feed: '130 mm/min' },
    { opKind: 'drill' }
  );

  for (const [name, src] of [
    ['pocket edited', r1.source],
    ['pocket + face_mill edited', r2.source],
    ['pocket + face_mill + drill edited', r3.source],
  ]) {
    const res = await compileWithWasm(src);
    const errors = (res.validation?.diagnostics || []).filter((d) => d.severity === 'error');
    assert.equal(res.ok, true, `${name} failed WASM compile: ${JSON.stringify(errors)}`);
    assert.equal(errors.length, 0, `${name} had validation errors: ${JSON.stringify(errors)}`);
  }
});

test('getOperationTunerParamSpecs returns full operation-aware parameter controls across pocket, face_mill, drill & turning', () => {
  const audit = buildMockMultiSetupAudit(MULTI_SETUP_SUS304);
  const mkGauge = (label, val, unit) => ({
    label,
    prog_value: val,
    prog_unit: unit,
    opt_min: val * 0.8,
    opt_max: val * 1.2,
    scale_min: val * 0.4,
    scale_max: val * 2,
    status: 'optimal',
  });

  const pocketSpecs = getOperationTunerParamSpecs(
    {
      op_kind: 'pocket',
      source_line: audit.ops[1].source_line,
      is_milling: true,
      speed: mkGauge('Speed', 1800, 'rpm'),
      feed: mkGauge('Feed', 430, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 2.0, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    audit.ops[1],
    MULTI_SETUP_SUS304
  );
  assert.deepEqual(
    pocketSpecs.map((s) => s.key),
    ['strategy', 'step_over', 'step_down', 'speed', 'feed', 'entry']
  );
  assert.equal(pocketSpecs.find((s) => s.key === 'speed').origin.label, 'Default');
  assert.equal(pocketSpecs.find((s) => s.key === 'step_over').origin.label, 'Manual');
  assert.equal(pocketSpecs.find((s) => s.key === 'strategy').origin.label, 'Auto');

  const faceSpecs = getOperationTunerParamSpecs(
    {
      op_kind: 'face_mill',
      source_line: audit.ops[0].source_line,
      is_milling: true,
      speed: mkGauge('Speed', 1800, 'rpm'),
      feed: mkGauge('Feed', 320, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 1.0, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    audit.ops[0],
    MULTI_SETUP_SUS304
  );
  assert.deepEqual(faceSpecs.map((s) => s.key), ['strategy', 'step_over', 'step_down', 'speed', 'feed']);
  assert.deepEqual(
    faceSpecs.find((s) => s.key === 'strategy').options.map((o) => o.value),
    ['auto', 'conventional', 'hem']
  );

  const drillSpecs = getOperationTunerParamSpecs(
    {
      op_kind: 'drill',
      source_line: audit.ops[3].source_line,
      is_milling: true,
      speed: mkGauge('Speed', 1900, 'rpm'),
      feed: mkGauge('Feed', 140, 'mm/min'),
      doc: null,
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: null },
    },
    audit.ops[3],
    MULTI_SETUP_SUS304
  );
  assert.deepEqual(drillSpecs.map((s) => s.key), ['speed', 'feed', 'peck']);

  const turnSpecs = getOperationTunerParamSpecs(
    {
      op_kind: 'turn_rough',
      source_line: 10,
      is_milling: false,
      speed: mkGauge('Surface Speed', 180, 'm/min'),
      feed: mkGauge('Feed', 0.25, 'mm/rev'),
      doc: mkGauge('Depth of Cut', 2.0, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'doc' },
    },
    null,
    null
  );
  assert.deepEqual(turnSpecs.map((s) => s.key), ['doc', 'speed', 'feed']);
});

await testAsync('Expanded Health Card: removes Jump button, auto-scrolls on expand only, caches All-Auto benchmark & runs live What-If sandbox', async () => {
  const beforeCompile = await compileWithWasm(MULTI_SETUP_SUS304);
  assert.equal(beforeCompile.ok, true);
  assert.ok(beforeCompile.process_health?.ops?.length > 0);

  const stubMount = {
    innerHTML: '',
    querySelector: () => null,
    querySelectorAll: () => [],
  };

  const selectStepCalls = [];
  const previewCalls = [];
  const applyCalls = [];

  const panel = new ClearNCHealthPanel(stubMount, {
    getCurrentSource: () => MULTI_SETUP_SUS304,
    onSelectStep: (setupIdx, stepIdx, line, opts) => {
      selectStepCalls.push({ setupIdx, stepIdx, line, opts });
    },
    onPreviewOpEdit: async ({ sourceLine, opKind, editsMap, allAuto, op }) => {
      previewCalls.push({ sourceLine, opKind, editsMap, allAuto });
      const editResult = applyOperationParamEditsInSource(MULTI_SETUP_SUS304, sourceLine, editsMap, { opKind });
      const afterCompile = editResult.changed ? await compileWithWasm(editResult.source) : beforeCompile;
      const comparison = computeOpWhatIfComparison(beforeCompile, afterCompile, op);
      return { candidateSource: editResult.source, editResult, afterCompile, comparison };
    },
    onApplySourceEdit: (payload) => {
      applyCalls.push(payload);
    },
  });

  panel.setReport(beforeCompile.process_health, beforeCompile.auto_defaults_audit);
  const pocketIdx = beforeCompile.process_health.ops.findIndex((o) => o.op_kind === 'pocket');
  assert.ok(pocketIdx >= 0, 'Expected pocket op in live process_health');
  const pocketOp = beforeCompile.process_health.ops[pocketIdx];

  // Expand card -> auto-scroll + highlight callback invoked, NO Jump to line button!
  panel.toggleOpCard(pocketIdx);
  assert.equal(selectStepCalls.length, 1);
  assert.equal(selectStepCalls[0].line, pocketOp.source_line);
  assert.equal(selectStepCalls[0].opts?.expand, true);
  assert.equal(selectStepCalls[0].opts?.scrollToLine, true);
  assert.ok(!stubMount.innerHTML.includes('data-action="jump-line"'), 'Jump to line button MUST be removed');
  assert.ok(!stubMount.innerHTML.includes('Jump to L'), 'Jump to L button text MUST be removed');
  assert.ok(stubMount.innerHTML.includes('All Auto'), 'All Auto button must render in tuner');
  assert.ok(stubMount.innerHTML.includes('data-param-select="strategy"'), 'Pocket strategy selector must render');
  assert.ok(stubMount.innerHTML.includes('data-param-num="step_over"'), 'Pocket step_over input must render');
  assert.ok(stubMount.innerHTML.includes('data-param-select="entry"'), 'Pocket entry selector must render');

  // Wait for instant All-Auto benchmark to finish & verify benchmark caching
  await panel._ensureOpAutoBenchmark(pocketOp);
  const benchCountAfterFirst = previewCalls.length;
  assert.ok(benchCountAfterFirst >= 1, 'Expected All-Auto benchmark preview call');
  panel.render();
  assert.ok(stubMount.innerHTML.includes('vs. All Auto:'), 'Expected All-Auto benchmark line');

  // Collapse card -> MUST NOT call onSelectStep / scroll!
  panel.toggleOpCard(pocketIdx);
  assert.equal(selectStepCalls.length, 1, 'Collapse MUST NOT trigger editor scroll');

  // Re-expand same card -> benchmark hits cache (no extra preview call!)
  panel.toggleOpCard(pocketIdx);
  assert.equal(selectStepCalls.length, 2, 'Re-expand triggers scroll+highlight');
  await panel._ensureOpAutoBenchmark(pocketOp);
  assert.equal(previewCalls.length, benchCountAfterFirst, 'Benchmark must be cached per (sourceHash, opLine)');

  // Live What-If Sandbox: toggle step_down to Auto -> runs live WASM preview & renders Before -> After strip
  await panel.setSandboxParamAuto(pocketOp, 'step_down', true);
  panel.render();
  assert.ok(stubMount.innerHTML.includes('ph-whatif-strip'), 'Expected live What-If comparison strip');
  assert.ok(stubMount.innerHTML.includes('Op Cycle Time'));
  assert.ok(stubMount.innerHTML.includes('Strategy &amp; Levels'));
  assert.equal(applyCalls.length, 0, 'What-If sandbox MUST NOT mutate editor before Apply');

  // Apply commits candidate source in one undoable edit
  panel._applyOpSandbox(pocketOp);
  assert.equal(applyCalls.length, 1);
  assert.ok(!applyCalls[0].candidateSource.includes('step_down: 2.0mm'));
  assert.ok(applyCalls[0].candidateSource.includes('defaults { speed: 1800 rpm, coolant: flood }'));

  // Reset discards sandbox cleanly
  panel._resetSandbox(pocketOp);
  const sbAfterReset = panel._getSandbox(pocketOp);
  assert.equal(sbAfterReset.dirty, false);
});

await testAsync('Explicit strategy: hem on an otherwise all-Auto pocket triggers vs. All Auto benchmark & Auto-Defaults Use Auto (1)', async () => {
  const hemOnlyProgram = `clearnc v1

program "SUS304_HemOnly_Pocket" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}

stock {
  form: block
  size: (120mm, 80mm, 22mm)
}

tools {
  tool em_10 { type: flat_end_mill, dia: 10mm, flutes: 4, flute_len: 25mm, reach: 32mm, center_cutting: true }
}

contour pocket_main { rect center: (0mm, 0mm), size: (60mm, 34mm), corner_rad: 6mm }

setup "Op 1 - Top" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -17mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Pocket" {
    pocket { tool: em_10, boundary: pocket_main, z_top: 0mm, z_bottom: -10mm, leave_wall: 0.25mm, leave_floor: 0.1mm, strategy: hem }
  }
}
`;

  const pocketLine = findLine(hemOnlyProgram, 'strategy: hem');
  const beforeCompile = await compileWithWasm(hemOnlyProgram);
  assert.equal(beforeCompile.ok, true);

  // Simulate an audit where `strategy` was NOT emitted in `explicit_diffs` (all other params on Auto!)
  const auditWithoutStrategyDiff = {
    ...(beforeCompile.auto_defaults_audit || {}),
    redundant_count: 0,
    conservative_count: 0,
    aggressive_count: 0,
    custom_count: 0,
    step_suggestions: [],
    ops: (beforeCompile.auto_defaults_audit?.ops || []).map((op) => ({
      ...op,
      explicit_diffs: (op.explicit_diffs || []).filter((d) => d.key !== 'strategy'),
    })),
  };

  const pocketAuditOp = auditWithoutStrategyDiff.ops.find((o) => o.source_line === pocketLine);
  assert.ok(pocketAuditOp, 'Expected pocket op in audit');
  assert.deepEqual(getRemovableCuttingKeysForOp(pocketAuditOp, hemOnlyProgram), ['strategy']);

  const stubMount = {
    innerHTML: '',
    querySelector: () => null,
    querySelectorAll: () => [],
  };
  const benchCalls = [];
  const panel = new ClearNCHealthPanel(stubMount, {
    getCurrentSource: () => hemOnlyProgram,
    onPreviewOpEdit: async ({ sourceLine, opKind, editsMap, allAuto, op }) => {
      benchCalls.push({ sourceLine, opKind, editsMap, allAuto });
      const editResult = applyOperationParamEditsInSource(hemOnlyProgram, sourceLine, editsMap, { opKind });
      const afterCompile = editResult.changed ? await compileWithWasm(editResult.source) : beforeCompile;
      const comparison = computeOpWhatIfComparison(beforeCompile, afterCompile, op);
      return { candidateSource: editResult.source, editResult, afterCompile, comparison };
    },
  });

  panel.setReport(beforeCompile.process_health, auditWithoutStrategyDiff);
  // Both Auto-Defaults header and op card recognize `strategy: hem` as a removable cutting override!
  assert.ok(stubMount.innerHTML.includes('Auto All…'), 'Auto All… should appear for explicit strategy: hem');
  assert.ok(stubMount.innerHTML.includes('Use Auto (1)'), 'Op card should show Use Auto (1) for explicit strategy: hem');
  assert.ok(!stubMount.innerHTML.includes('ad-all-auto-pill'), 'Should NOT claim all-Auto while strategy: hem is explicit');

  const pocketHealthIdx = beforeCompile.process_health.ops.findIndex((o) => o.source_line === pocketLine);
  assert.ok(pocketHealthIdx >= 0);
  const pocketHealthOp = beforeCompile.process_health.ops[pocketHealthIdx];

  panel.toggleOpCard(pocketHealthIdx);
  await panel._ensureOpAutoBenchmark(pocketHealthOp);
  assert.equal(benchCalls.length, 1, 'Expected vs. All Auto benchmark to run for strategy: hem');
  assert.deepEqual(benchCalls[0].editsMap, { strategy: null });
  assert.equal(benchCalls[0].allAuto, true);

  panel.render();
  assert.ok(stubMount.innerHTML.includes('vs. All Auto:'), 'Expanded card must render vs. All Auto benchmark line');
});

console.log(`All ${passed} Auto All & Resolved Recipe tests passed!`);
