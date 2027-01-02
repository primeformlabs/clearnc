#!/usr/bin/env node
/**
 * Unit & Studio UI regression tests for ClearNC v0.27.0:
 * `face_mill` Deep-Flute HEM Side-Facing (`strategy: auto | conventional | hem`).
 *
 * Covers:
 *  1. Schema & `normalizeSchema`: `face_mill.strategy` choices (`auto`, `conventional`, `hem`)
 *  2. Editor Autocomplete & Context Help (`web/clearnc-context.js`, `web/clearnc-editor.js`):
 *     - `face_mill { from_z: 10mm, to_z: 0.8mm, str|` + Ctrl+Space -> `strategy: `
 *     - `face_mill { from_z: 10mm, to_z: 0.8mm, strategy: | }` -> `auto`, `conventional`, `hem` with shop-floor descriptions
 *     - `face_mill { from_z: 10mm, to_z: 0.8mm, strategy: he|` -> `hem`
 *     - `face_mill { from_z: 10mm, to_z: 0.8mm, strategy: co|` -> `conventional`
 *     - Multi-line `face_mill` completions & hover documentation (`resolveHoverInfo`)
 *  3. Load & Health Interactive Tuner (`web/clearnc-health.js`):
 *     - `getOperationTunerParamSpecs` exposes `strategy` (`Auto`, `Conventional`, `HEM Side-Facing`) alongside `step_over`, `step_down`, `speed`, `feed`
 *     - Preserves `conventional` (never collapsed to `concentric`) and `hem` inline values
 *     - `AUTO_STRIPPABLE_CUTTING_KEYS` & `getRemovableCuttingKeysForOp` handle `face_mill` `strategy`
 *     - `applyOperationParamEditsInSource` toggles `step_over` to Auto and `strategy` to `hem` / `conventional` / Auto cleanly
 *     - `ClearNCHealthPanel` renders `face_mill` strategy `<select>` and sandbox What-If edits
 */

import assert from 'node:assert/strict';

import {
  FALLBACK_SCHEMA,
  normalizeSchema,
  findOperationSchema,
} from '../web/clearnc-schema.js';
import { extractProgramContext } from '../web/clearnc-highlighter.js';
import {
  getCompletionsAtCaret,
  resolveHoverInfo,
} from '../web/clearnc-context.js';
import { computeAutocompleteEdit } from '../web/clearnc-editor.js';
import {
  ClearNCHealthPanel,
  AUTO_STRIPPABLE_CUTTING_KEYS,
  getRemovableCuttingKeysForOp,
  getOperationTunerParamSpecs,
  applyOperationParamEditsInSource,
} from '../web/clearnc-health.js';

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

function withCaret(marked) {
  const idx = marked.indexOf('|');
  assert.notEqual(idx, -1, 'Test fixture must contain a | caret marker');
  assert.equal(marked.indexOf('|', idx + 1), -1, 'Test fixture must contain only one | marker');
  return {
    source: marked.slice(0, idx) + marked.slice(idx + 1),
    caret: idx,
  };
}

function completeAt(marked, pickName, { schema = FALLBACK_SCHEMA, forceAll = true } = {}) {
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, schema, ctx, { forceAll });
  const item = pickName
    ? res.items.find((it) => it.name === pickName || it.rawValue === pickName)
    : res.items[0];
  assert.ok(
    item,
    `Expected completion "${pickName || '(first)'}" at caret; got [${res.items.map((i) => i.name).join(', ')}] (mode=${res.scope?.mode}, prefix=${JSON.stringify(res.scope?.prefix)})`
  );
  const edit = computeAutocompleteEdit(source, item, {
    replaceStart: res.replaceStart,
    replaceEnd: res.replaceEnd,
    scope: res.scope,
  });
  return { res, item, edit };
}

const BASE_PROGRAM = [
  'clearnc v1',
  'program "Deep_Facing_Plate" {',
  '  flavor: mill_3axis',
  '  units: metric',
  '  material: "6061-T6" (95 HB)',
  '}',
  'stock {',
  '  form: block',
  '  size: (120mm, 80mm, 25mm)',
  '}',
  'tools {',
  '  tool em_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 26mm, reach: 36mm }',
  '  tool face_50 { type: face_mill, dia: 50mm, flutes: 5, flute_len: 10mm, reach: 40mm }',
  '}',
  'contour top_zone {',
  '  rect center: (0mm, 0mm), size: (100mm, 60mm)',
  '}',
].join('\n');

function inStep(body) {
  return `${BASE_PROGRAM}\nsetup "Op 1" (axis: +Z) {\n  step "Top Facing" {\n    ${body}\n  }\n}`;
}

function findLine(source, needle) {
  const idx = source.split('\n').findIndex((l) => l.includes(needle));
  assert.ok(idx >= 0, `Could not locate line containing: ${needle}`);
  return idx + 1;
}

console.log('Running ClearNC HEM Side-Facing UI & Schema tests...');

/* =========================================================================
 * 1. SCHEMA & NORMALIZATION
 * ========================================================================= */

test('FALLBACK_SCHEMA exposes face_mill.strategy with auto, conventional, hem choices', () => {
  const op = findOperationSchema(FALLBACK_SCHEMA, 'face_mill', 'mill_3axis');
  assert.ok(op, 'face_mill operation must exist in FALLBACK_SCHEMA');
  const stratParam = op.params.find((p) => p.name === 'strategy');
  assert.ok(stratParam, 'face_mill must declare strategy parameter');
  assert.equal(stratParam.unit_type, 'enum');
  assert.equal(stratParam.required, false);
  assert.equal(stratParam.default_value, 'auto');
  assert.deepEqual(stratParam.choices, ['auto', 'conventional', 'hem']);
  assert.match(stratParam.description, /side-facing/i);
});

test('normalizeSchema preserves face_mill.strategy even when remote schema omits it', () => {
  const olderRemote = {
    version: 'v1',
    engine_version: '0.30.3',
    operations: [
      {
        name: 'face_mill',
        flavor: 'mill_3axis',
        category: 'facing',
        summary: 'Face-mill top stock surface',
        params: [
          { name: 'tool', unit_type: 'tool_ref', required: true },
          { name: 'from_z', unit_type: 'mm', required: true },
          { name: 'to_z', unit_type: 'mm', required: true },
        ],
      },
    ],
  };
  const merged = normalizeSchema(olderRemote);
  const op = findOperationSchema(merged, 'face_mill', 'mill_3axis');
  const stratParam = op?.params?.find((p) => p.name === 'strategy');
  assert.ok(stratParam, 'normalizeSchema must merge face_mill.strategy from fallback');
  assert.deepEqual(stratParam.choices, ['auto', 'conventional', 'hem']);
});

/* =========================================================================
 * 2. EDITOR AUTOCOMPLETE & CONTEXT HELP
 * ========================================================================= */

test('face_mill { from_z: 10mm, to_z: 0.8mm, str| } + Ctrl+Space completes strategy: cleanly', () => {
  const marked = inStep('face_mill { from_z: 10mm, to_z: 0.8mm, str| }');
  const { res, edit } = completeAt(marked, 'strategy', { forceAll: true });
  assert.equal(res.scope.mode, 'key');
  assert.equal(res.scope.prefix, 'str');
  assert.ok(edit.newValue.includes('face_mill { from_z: 10mm, to_z: 0.8mm, strategy:  }'));
  assert.ok(!edit.newValue.includes('strstrategy'), 'must not leave str prefix');
  assert.equal(edit.triggerValues, true);
  assert.equal(edit.newValue.slice(edit.selStart - 10, edit.selStart), 'strategy: ');
  assert.equal(edit.newValue.slice(edit.selStart, edit.selStart + 2), ' }');
});

test('face_mill { from_z: 10mm, to_z: 0.8mm, strategy: | } lists auto, conventional, hem with shop-floor descriptions', () => {
  const marked = inStep('face_mill { from_z: 10mm, to_z: 0.8mm, strategy: | }');
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });

  assert.equal(res.scope.mode, 'value');
  assert.equal(res.scope.activeKey, 'strategy');
  assert.deepEqual(
    res.items.map((it) => it.name),
    ['auto', 'conventional', 'hem']
  );

  const hemItem = res.items.find((it) => it.name === 'hem');
  assert.ok(hemItem, 'hem value completion must be present');
  assert.equal(
    hemItem.description,
    'Deep-flute side-facing for solid endmills: light 12â€“15% radial step-over Ã— deep axial depth + chip thinning to spread flute wear'
  );

  const convItem = res.items.find((it) => it.name === 'conventional');
  assert.ok(convItem && /65â€“75%/.test(convItem.description), 'conventional description should explain wide shallow passes');
});

test('face_mill { from_z: 10mm, to_z: 0.8mm, strategy: he| } completes hem cleanly', () => {
  const marked = inStep('face_mill { from_z: 10mm, to_z: 0.8mm, strategy: he| }');
  const { res, edit } = completeAt(marked, 'hem', { forceAll: true });
  assert.equal(res.scope.mode, 'value');
  assert.equal(res.scope.activeKey, 'strategy');
  assert.equal(res.scope.prefix, 'he');
  assert.ok(edit.newValue.includes('face_mill { from_z: 10mm, to_z: 0.8mm, strategy: hem }'));
  assert.ok(!edit.newValue.includes('hehem'));
});

test('face_mill { from_z: 10mm, to_z: 0.8mm, strategy: co| } completes conventional cleanly', () => {
  const marked = inStep('face_mill { from_z: 10mm, to_z: 0.8mm, strategy: co| }');
  const { edit } = completeAt(marked, 'conventional', { forceAll: true });
  assert.ok(edit.newValue.includes('face_mill { from_z: 10mm, to_z: 0.8mm, strategy: conventional }'));
});

test('multi-line face_mill key/value completions and hover docs for strategy and hem', () => {
  const mlKey = inStep('face_mill {\n      tool: em_12\n      from_z: 10mm\n      to_z: 0.8mm\n      str|\n    }');
  const rKey = completeAt(mlKey, 'strategy');
  assert.ok(rKey.edit.newValue.includes('\n      strategy: \n'));

  const mlVal = inStep('face_mill {\n      tool: em_12\n      from_z: 10mm\n      to_z: 0.8mm\n      strategy: he|\n    }');
  const rVal = completeAt(mlVal, 'hem');
  assert.ok(rVal.edit.newValue.includes('\n      strategy: hem\n'));

  const src = rVal.edit.newValue;
  const stratOffset = src.indexOf('strategy:') + 2;
  const stratHover = resolveHoverInfo(src, stratOffset, FALLBACK_SCHEMA);
  assert.ok(stratHover, 'Hover on face_mill.strategy key should return docs');
  assert.equal(stratHover.title, 'face_mill.strategy');
  assert.match(stratHover.detail, /side-facing/i);

  const hemOffset = src.indexOf('strategy: hem') + 'strategy: '.length + 1;
  const hemHover = resolveHoverInfo(src, hemOffset, FALLBACK_SCHEMA);
  assert.ok(hemHover, 'Hover on hem value should return docs');
  assert.equal(hemHover.title, 'hem');
  assert.match(hemHover.detail, /12â€“15%/);
});

/* =========================================================================
 * 3. LOAD & HEALTH INTERACTIVE TUNER + SOURCE PATCHER
 * ========================================================================= */

const mkGauge = (label, val, unit) => ({
  label,
  prog_value: val,
  prog_unit: unit,
  opt_min: val * 0.8,
  opt_max: val * 1.2,
  scale_min: val * 0.4,
  scale_max: val * 2.0,
  status: 'optimal',
});

test('getOperationTunerParamSpecs exposes strategy (Auto, Conventional, HEM Side-Facing) for face_mill', () => {
  const srcAuto = inStep(
    'face_mill { tool: em_12, from_z: 10mm, to_z: 0.8mm, step_over: 75%, step_down: 1.5mm, speed: 6000 rpm, feed: 1200 mm/min }'
  );
  const lineAuto = findLine(srcAuto, 'face_mill {');
  const specsAuto = getOperationTunerParamSpecs(
    {
      op_kind: 'face_mill',
      source_line: lineAuto,
      is_milling: true,
      speed: mkGauge('Speed', 6000, 'rpm'),
      feed: mkGauge('Feed', 1200, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 1.5, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    {
      op_kind: 'face_mill',
      source_line: lineAuto,
      resolved_recipe: { strategy: 'Conventional Facing', params: [] },
    },
    srcAuto
  );

  assert.deepEqual(
    specsAuto.map((s) => s.key),
    ['strategy', 'step_over', 'step_down', 'speed', 'feed']
  );

  const stratAuto = specsAuto.find((s) => s.key === 'strategy');
  assert.equal(stratAuto.controlType, 'enum');
  assert.equal(stratAuto.label, 'Strategy');
  assert.deepEqual(stratAuto.options, [
    { value: 'auto', label: 'Auto' },
    { value: 'conventional', label: 'Conventional' },
    { value: 'hem', label: 'HEM Side-Facing' },
  ]);
  assert.equal(stratAuto.value, 'auto');
  assert.equal(stratAuto.mode, 'auto');
  assert.equal(stratAuto.inlinePresent, false);

  // Explicit `strategy: conventional` must stay `'conventional'` (NOT `'concentric'`)
  const srcConv = inStep(
    'face_mill { tool: em_12, from_z: 10mm, to_z: 0.8mm, strategy: conventional, step_over: 70%, step_down: 1.5mm }'
  );
  const lineConv = findLine(srcConv, 'face_mill {');
  const specsConv = getOperationTunerParamSpecs(
    {
      op_kind: 'face_mill',
      source_line: lineConv,
      is_milling: true,
      speed: mkGauge('Speed', 6000, 'rpm'),
      feed: mkGauge('Feed', 1200, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 1.5, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    null,
    srcConv
  );
  const stratConv = specsConv.find((s) => s.key === 'strategy');
  assert.equal(stratConv.value, 'conventional');
  assert.equal(stratConv.mode, 'manual');
  assert.equal(stratConv.inlinePresent, true);

  // Explicit `strategy: hem` resolves to `'hem'`
  const srcHem = inStep(
    'face_mill { tool: em_12, from_z: 10mm, to_z: 0.8mm, strategy: hem }'
  );
  const lineHem = findLine(srcHem, 'face_mill {');
  const specsHem = getOperationTunerParamSpecs(
    {
      op_kind: 'face_mill',
      source_line: lineHem,
      is_milling: true,
      speed: mkGauge('Speed', 6000, 'rpm'),
      feed: mkGauge('Feed', 1800, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 9.2, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    null,
    srcHem
  );
  const stratHem = specsHem.find((s) => s.key === 'strategy');
  assert.equal(stratHem.value, 'hem');
  assert.equal(stratHem.mode, 'manual');
  assert.equal(stratHem.inlinePresent, true);

  // Pocket still keeps pocket-specific options (`auto`, `hem`, `adaptive`, `trochoidal`, `concentric`)
  const pocketSpecs = getOperationTunerParamSpecs(
    {
      op_kind: 'pocket',
      source_line: 1,
      is_milling: true,
      speed: mkGauge('Speed', 6000, 'rpm'),
      feed: mkGauge('Feed', 1200, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 3.0, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    null,
    null
  );
  assert.deepEqual(
    pocketSpecs.find((s) => s.key === 'strategy').options.map((o) => o.value),
    ['auto', 'hem', 'adaptive', 'trochoidal', 'concentric']
  );
});

test('applyOperationParamEditsInSource & AUTO_STRIPPABLE_CUTTING_KEYS toggle face_mill step_over to Auto and strategy to hem / conventional / Auto', () => {
  assert.equal(AUTO_STRIPPABLE_CUTTING_KEYS.has('strategy'), true);
  assert.equal(AUTO_STRIPPABLE_CUTTING_KEYS.has('step_over'), true);

  // Single-line face_mill: toggle step_over -> Auto (omit) and strategy -> hem (insert)
  const singleSrc = inStep(
    'face_mill { tool: em_12, from_z: 10mm, to_z: 0.8mm, step_over: 75%, step_down: 1.5mm } // deep stock'
  );
  const singleLine = findLine(singleSrc, 'face_mill {');

  const rHem = applyOperationParamEditsInSource(
    singleSrc,
    singleLine,
    { step_over: null, strategy: 'hem' },
    { opKind: 'face_mill' }
  );
  assert.equal(rHem.changed, true);
  assert.deepEqual(rHem.omittedKeys, ['step_over']);
  assert.deepEqual(rHem.appliedKeys, ['strategy']);
  assert.ok(!rHem.source.includes('step_over: 75%'), 'step_over should be stripped to Auto');
  assert.ok(rHem.source.includes('strategy: hem'), 'strategy: hem should be inserted');
  assert.ok(rHem.source.includes('from_z: 10mm, to_z: 0.8mm'), 'geometry extents must be preserved');
  assert.ok(rHem.source.includes('// deep stock'), 'trailing comment must be preserved');

  // Verify getRemovableCuttingKeysForOp detects strategy: hem on face_mill
  const removableHem = getRemovableCuttingKeysForOp(
    { op_kind: 'face_mill', source_line: singleLine, explicit_diffs: [] },
    rHem.source
  );
  assert.deepEqual(removableHem, ['strategy']);

  // Update strategy: hem -> conventional in place
  const rConv = applyOperationParamEditsInSource(
    rHem.source,
    singleLine,
    { strategy: 'conventional' },
    { opKind: 'face_mill' }
  );
  assert.equal(rConv.changed, true);
  assert.deepEqual(rConv.appliedKeys, ['strategy']);
  assert.ok(rConv.source.includes('strategy: conventional'));
  assert.ok(!rConv.source.includes('strategy: hem'));

  // Strip strategy back to Auto via `'auto'` or `null`
  const rAuto = applyOperationParamEditsInSource(
    rConv.source,
    singleLine,
    { strategy: 'auto' },
    { opKind: 'face_mill' }
  );
  assert.equal(rAuto.changed, true);
  assert.deepEqual(rAuto.omittedKeys, ['strategy']);
  assert.ok(!rAuto.source.includes('strategy:'));
  assert.ok(rAuto.source.includes('from_z: 10mm, to_z: 0.8mm'));

  // Multi-line face_mill: toggle step_over -> Auto and strategy -> hem
  const multiSrc = inStep([
    'face_mill {',
    '      tool: em_12',
    '      boundary: top_zone',
    '      from_z: 10mm',
    '      to_z: 0.8mm',
    '      step_over: 75%',
    '      step_down: 1.5mm',
    '    }',
  ].join('\n'));
  const multiLine = findLine(multiSrc, 'face_mill {');
  const rMulti = applyOperationParamEditsInSource(
    multiSrc,
    multiLine,
    { step_over: null, step_down: null, strategy: 'hem' },
    { opKind: 'face_mill' }
  );
  assert.equal(rMulti.changed, true);
  assert.deepEqual(rMulti.omittedKeys, ['step_over', 'step_down']);
  assert.deepEqual(rMulti.appliedKeys, ['strategy']);
  assert.ok(!rMulti.source.includes('step_over: 75%'));
  assert.ok(!rMulti.source.includes('step_down: 1.5mm'));
  assert.ok(rMulti.source.includes('strategy: hem'));
  assert.ok(rMulti.source.includes('boundary: top_zone'));
});

await testAsync('ClearNCHealthPanel renders face_mill strategy dropdown & runs sandbox toggle to HEM + Step-over Auto', async () => {
  const src = inStep(
    'face_mill { tool: em_12, from_z: 10mm, to_z: 0.8mm, step_over: 75%, step_down: 1.5mm, speed: 6000 rpm, feed: 1200 mm/min }'
  );
  const faceLine = findLine(src, 'face_mill {');
  const faceHealthOp = {
    setup_index: 1,
    setup_title: 'Op 1',
    step_index: 1,
    step_title: 'Top Facing',
    op_index: 1,
    op_kind: 'face_mill',
    source_line: faceLine,
    tool_name: 'em_12',
    is_milling: true,
    est_cycle_s: 42.0,
    overall_status: 'optimal',
    spindle_load_pct: 22,
    deflection_um: 6,
    speed: mkGauge('Speed', 6000, 'rpm'),
    feed: mkGauge('Feed', 1200, 'mm/min'),
    doc: mkGauge('Axial Stepdown', 1.5, 'mm'),
    editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
  };
  const report = {
    material_family: 'Aluminum (6061-T6)',
    material_input: '"6061-T6" (95 HB)',
    machine_name: 'Mitsubishi M80 VMC',
    machine_power_kw: 7.5,
    peak_load_pct: 22,
    peak_deflection_um: 6,
    total_cycle_s: 42.0,
    optimal_count: 1,
    caution_count: 0,
    risk_count: 0,
    ops: [faceHealthOp],
  };
  const audit = {
    total_ops: 1,
    ops: [
      {
        setup_index: 1,
        step_index: 1,
        op_index: 1,
        op_kind: 'face_mill',
        source_line: faceLine,
        tool_name: 'em_12',
        auto_applied: [],
        explicit_diffs: [
          { key: 'step_over', user_value: '75%', auto_value: '14%', verdict: 'aggressive', source_origin: 'op', inline_removable: true },
        ],
        resolved_recipe: { strategy: 'Conventional Facing', rct_active: false, z_levels: 7, params: [] },
      },
    ],
  };

  const stubMount = {
    innerHTML: '',
    querySelector: () => null,
    querySelectorAll: () => [],
  };
  const previewCalls = [];

  const panel = new ClearNCHealthPanel(stubMount, {
    getCurrentSource: () => src,
    onPreviewOpEdit: async ({ sourceLine, opKind, editsMap }) => {
      previewCalls.push({ sourceLine, opKind, editsMap: { ...editsMap } });
      const editResult = applyOperationParamEditsInSource(src, sourceLine, editsMap, { opKind });
      return { candidateSource: editResult.source, editResult, afterCompile: null, comparison: null };
    },
  });

  panel.setReport(report, audit);
  panel.toggleOpCard(0);

  assert.ok(stubMount.innerHTML.includes('data-param-select="strategy"'), 'Expanded face_mill card must render Strategy select');
  assert.ok(stubMount.innerHTML.includes('>Auto<'), 'Strategy select must include Auto option');
  assert.ok(stubMount.innerHTML.includes('>Conventional<'), 'Strategy select must include Conventional option');
  assert.ok(stubMount.innerHTML.includes('>HEM Side-Facing<'), 'Strategy select must include HEM Side-Facing option');

  await panel.setSandboxParamValue(faceHealthOp, 'strategy', 'hem', null, { immediate: true, rerender: true });
  await panel.setSandboxParamAuto(faceHealthOp, 'step_over', true);

  const lastPreview = previewCalls[previewCalls.length - 1];
  assert.ok(lastPreview, 'Expected sandbox preview call');
  assert.equal(lastPreview.opKind, 'face_mill');
  assert.equal(lastPreview.editsMap.strategy, 'hem');
  assert.equal(lastPreview.editsMap.step_over, null);

  const candidate = applyOperationParamEditsInSource(src, faceLine, lastPreview.editsMap, { opKind: 'face_mill' });
  assert.ok(candidate.source.includes('strategy: hem'));
  assert.ok(!candidate.source.includes('step_over: 75%'));
});

console.log(`All ${passed} HEM Side-Facing UI & Schema tests passed!`);
