#!/usr/bin/env node
/**
 * Unit & Studio UI regression tests for ClearNC v0.27.1:
 * Deep-Flute HEM & Multi-Tool Outside Profiling (`profile_outside` / `profile_inside`).
 *
 * Covers:
 *  1. Schema & `normalizeSchema` (`web/clearnc-schema.js`):
 *     - `profile_outside`: `strategy`, `chip_thinning`, `tools`, `optimize`, `finish`
 *     - `profile_inside`: `strategy`, `chip_thinning`
 *  2. Editor Autocomplete & Hover Docs (`web/clearnc-context.js`, `web/clearnc-editor.js`):
 *     - Key completions + `triggerValues` for `strategy`, `chip_thinning`, `tools`, `optimize`, `finish`
 *     - `profile_outside` `strategy` value descriptions (`auto`, `hem`, `conventional`)
 *     - `tools`, `tools: [...]` list items, `optimize`, `finish`, `chip_thinning` completions inside `profile_outside`
 *     - `resolveHoverInfo` on `profile_outside` / `profile_inside` keys and values
 *  3. Load & Health Interactive Strategy Tuner (`web/clearnc-health.js`):
 *     - `PROFILE_STRATEGY_OPTIONS` (`Auto`, `Conventional`, `HEM Outside Peel`)
 *     - `normalizeStrategyEnumValue` for `"HEM Outside Peel + RCT"`, `"hem"`, `"conventional"`, `"auto"`
 *     - `getOperationTunerParamSpecs` exposes `'strategy'` at the front for `profile_outside`
 *     - `applyOperationParamEditsInSource`, `getRemovableCuttingKeysForOp`, and `ClearNCHealthPanel` live What-If toggle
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
  PROFILE_STRATEGY_OPTIONS,
  AUTO_STRIPPABLE_CUTTING_KEYS,
  normalizeStrategyEnumValue,
  getRemovableCuttingKeysForOp,
  getOperationTunerParamSpecs,
  applyOperationParamEditsInSource,
  isOpFinishing,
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
  'program "Profile_HEM_Part" {',
  '  flavor: mill_3axis',
  '  units: metric',
  '  material: "6061-T6" (95 HB)',
  '}',
  'stock {',
  '  form: block',
  '  size: (140mm, 100mm, 25mm)',
  '}',
  'tools {',
  '  tool face_63  { type: face_mill, dia: 63mm, flutes: 5, flute_len: 10mm, reach: 40mm }',
  '  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, flute_len: 28mm, reach: 38mm, center_cutting: true }',
  '  tool finish_6 { type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 18mm, reach: 26mm, center_cutting: true }',
  '  tool drill_8  { type: twist_drill, dia: 8mm }',
  '  tool probe_3d { type: touch_probe, stylus_dia: 6mm }',
  '}',
  'contour outer_profile {',
  '  rect center: (0mm, 0mm), size: (100mm, 64mm), corner_rad: 6mm',
  '}',
  'contour inner_cutout {',
  '  rect center: (0mm, 0mm), size: (44mm, 24mm), corner_rad: 5mm',
  '}',
].join('\n');

function inStep(body) {
  return `${BASE_PROGRAM}\nsetup "Op 1" (axis: +Z) {\n  step "Outside Profile" {\n    ${body}\n  }\n}`;
}

function findLine(source, needle) {
  const idx = source.split('\n').findIndex((l) => l.includes(needle));
  assert.ok(idx >= 0, `Could not locate line containing: ${needle}`);
  return idx + 1;
}

console.log('Running ClearNC v0.27.1 Profile HEM & Multi-Tool UI tests...');

/* =========================================================================
 * 1. SCHEMA & NORMALIZATION
 * ========================================================================= */

test('FALLBACK_SCHEMA defines strategy, chip_thinning, tools, optimize, finish on profile_outside and strategy, chip_thinning on profile_inside', () => {
  const outOp = findOperationSchema(FALLBACK_SCHEMA, 'profile_outside', 'mill_3axis');
  assert.ok(outOp, 'profile_outside must exist in FALLBACK_SCHEMA');
  const outByName = new Map(outOp.params.map((pr) => [pr.name, pr]));

  assert.ok(outByName.has('strategy'), 'profile_outside must define strategy');
  assert.equal(outByName.get('strategy').unit_type, 'enum');
  assert.equal(outByName.get('strategy').required, false);
  assert.equal(outByName.get('strategy').default_value, 'auto');
  assert.deepEqual(outByName.get('strategy').choices, ['auto', 'conventional', 'hem']);

  assert.ok(outByName.has('chip_thinning'), 'profile_outside must define chip_thinning');
  assert.equal(outByName.get('chip_thinning').unit_type, 'bool');
  assert.equal(outByName.get('chip_thinning').required, false);
  assert.deepEqual(outByName.get('chip_thinning').choices, ['true', 'false']);

  assert.ok(outByName.has('tools'), 'profile_outside must define tools');
  assert.equal(outByName.get('tools').required, false);
  assert.ok(outByName.get('tools').choices?.includes('auto'));

  assert.ok(outByName.has('optimize'), 'profile_outside must define optimize');
  assert.equal(outByName.get('optimize').required, false);
  assert.deepEqual(outByName.get('optimize').choices, ['balanced', 'fastest', 'tool_life']);

  assert.ok(outByName.has('finish'), 'profile_outside must define finish');
  assert.equal(outByName.get('finish').required, false);
  assert.deepEqual(outByName.get('finish').choices, ['true', 'false']);

  const inOp = findOperationSchema(FALLBACK_SCHEMA, 'profile_inside', 'mill_3axis');
  assert.ok(inOp, 'profile_inside must exist in FALLBACK_SCHEMA');
  const inByName = new Map(inOp.params.map((pr) => [pr.name, pr]));

  assert.ok(inByName.has('strategy'), 'profile_inside must define strategy');
  assert.deepEqual(inByName.get('strategy').choices, ['auto', 'conventional', 'hem']);
  assert.ok(inByName.has('chip_thinning'), 'profile_inside must define chip_thinning');
  assert.deepEqual(inByName.get('chip_thinning').choices, ['true', 'false']);
});

test('normalizeSchema merges missing HEM & multi-tool params onto older remote profile_outside / profile_inside schemas', () => {
  const olderRemote = {
    version: 'v1',
    engine_version: '0.30.3',
    operations: [
      {
        name: 'profile_outside',
        flavor: 'mill_3axis',
        category: 'milling',
        summary: 'Outside contour profile',
        params: [
          { name: 'tool', unit_type: 'tool', required: true },
          { name: 'contour', unit_type: 'contour', required: true },
        ],
      },
      {
        name: 'profile_inside',
        flavor: 'mill_3axis',
        category: 'milling',
        summary: 'Inside contour profile',
        params: [
          { name: 'tool', unit_type: 'tool', required: true },
          { name: 'contour', unit_type: 'contour', required: true },
        ],
      },
    ],
  };

  const merged = normalizeSchema(olderRemote);
  const outOp = findOperationSchema(merged, 'profile_outside', 'mill_3axis');
  const outNames = new Set(outOp.params.map((p) => p.name));
  for (const key of ['strategy', 'chip_thinning', 'tools', 'optimize', 'finish']) {
    assert.ok(outNames.has(key), `normalizeSchema must merge missing ${key} into profile_outside`);
  }
  assert.deepEqual(outOp.params.find((p) => p.name === 'strategy').choices, ['auto', 'conventional', 'hem']);
  assert.deepEqual(outOp.params.find((p) => p.name === 'optimize').choices, ['balanced', 'fastest', 'tool_life']);

  const inOp = findOperationSchema(merged, 'profile_inside', 'mill_3axis');
  const inNames = new Set(inOp.params.map((p) => p.name));
  assert.ok(inNames.has('strategy'), 'normalizeSchema must merge missing strategy into profile_inside');
  assert.ok(inNames.has('chip_thinning'), 'normalizeSchema must merge missing chip_thinning into profile_inside');
});

/* =========================================================================
 * 2. EDITOR AUTOCOMPLETE: KEYS, VALUES, LIST ITEMS & HOVER DOCS
 * ========================================================================= */

test('profile_outside key autocomplete offers strategy, chip_thinning, tools, optimize, finish with triggerValues', () => {
  const cases = [
    ['str|', 'strategy'],
    ['chip_|', 'chip_thinning'],
    ['too|', 'tools'],
    ['opt|', 'optimize'],
    ['fin|', 'finish'],
  ];
  for (const [typed, expectedKey] of cases) {
    const { edit } = completeAt(inStep(`profile_outside { contour: outer_profile, ${typed} }`), expectedKey);
    assert.ok(
      edit.newValue.includes(`profile_outside { contour: outer_profile, ${expectedKey}:  }`),
      `Expected clean insertion of ${expectedKey}: in ${edit.newValue}`
    );
    assert.equal(edit.triggerValues, true, `${expectedKey} must auto-trigger value completions`);
  }
});

test('profile_outside strategy value completions return auto, hem, conventional with exact shop-floor descriptions', () => {
  const marked = inStep('profile_outside { contour: outer_profile, strategy: | }');
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });

  assert.equal(res.scope.mode, 'value');
  assert.equal(res.scope.activeKey, 'strategy');
  assert.deepEqual(
    res.items.map((it) => it.name),
    ['auto', 'hem', 'conventional']
  );

  const byName = new Map(res.items.map((it) => [it.name, it]));
  assert.equal(
    byName.get('auto').description,
    'Automatically choose deep-flute HEM outside peel on thick radial stock, or clean contour finish on light skims'
  );
  assert.equal(
    byName.get('hem').description,
    'Deep-flute HEM outside-in peeling: light 10â€“14% radial step-over Ã— deep axial depth + radial chip thinning to spread flute wear'
  );
  assert.equal(
    byName.get('conventional').description,
    'Traditional contour profiling with wider radial step-over and shallower axial passes'
  );

  // Prefix completion checks
  const rHem = completeAt(inStep('profile_outside { contour: outer_profile, strategy: he| }'), 'hem');
  assert.ok(rHem.edit.newValue.includes('strategy: hem }'));
  const rConv = completeAt(inStep('profile_outside { contour: outer_profile, strategy: co| }'), 'conventional');
  assert.ok(rConv.edit.newValue.includes('strategy: conventional }'));
});

test('profile_outside tools, optimize, finish, and chip_thinning value completions work cleanly just like pocket', () => {
  // tools: | -> auto + filtered milling tools list snippet
  {
    const { source, caret } = withCaret(inStep('profile_outside { contour: outer_profile, tools: | }'));
    const ctx = extractProgramContext(source);
    const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });

    assert.ok(res.items.some((i) => i.name === 'auto'), 'profile_outside.tools must offer auto');
    const listItem = res.items.find((i) => i.name.startsWith('[') && i.name.endsWith(']'));
    assert.ok(listItem, 'profile_outside.tools must offer [...] milling tool list snippet');
    assert.equal(listItem.name, '[face_63, rough_12, finish_6]');
    assert.ok(!listItem.name.includes('drill_8'), 'must exclude twist_drill');
    assert.ok(!listItem.name.includes('probe_3d'), 'must exclude touch_probe');
  }

  // Inside tools: [...] list brackets
  {
    const { res, edit } = completeAt(inStep('profile_outside { contour: outer_profile, tools: [face_63, rou|] }'), 'rough_12');
    assert.equal(res.scope.mode, 'list_item');
    assert.ok(edit.newValue.includes('tools: [face_63, rough_12]'));
  }

  // optimize: | -> balanced, fastest, tool_life
  {
    const { source, caret } = withCaret(inStep('profile_outside { contour: outer_profile, tools: auto, optimize: | }'));
    const ctx = extractProgramContext(source);
    const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
    assert.deepEqual(res.items.map((i) => i.name), ['balanced', 'fastest', 'tool_life']);
    const { edit } = completeAt(inStep('profile_outside { optimize: too| }'), 'tool_life');
    assert.ok(edit.newValue.includes('optimize: tool_life }'));
  }

  // finish: | -> true, false
  {
    const { source, caret } = withCaret(inStep('profile_outside { contour: outer_profile, tools: auto, finish: | }'));
    const ctx = extractProgramContext(source);
    const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
    assert.deepEqual(res.items.map((i) => i.name), ['true', 'false']);
    const { edit } = completeAt(inStep('profile_outside { finish: tr| }'), 'true');
    assert.ok(edit.newValue.includes('finish: true }'));
  }

  // chip_thinning: | -> true, false (both profile_outside and profile_inside)
  for (const opName of ['profile_outside', 'profile_inside']) {
    const { source, caret } = withCaret(inStep(`${opName} { contour: outer_profile, chip_thinning: | }`));
    const ctx = extractProgramContext(source);
    const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
    assert.deepEqual(res.items.map((i) => i.name), ['true', 'false']);
    const { edit } = completeAt(inStep(`${opName} { chip_thinning: fa| }`), 'false');
    assert.ok(edit.newValue.includes('chip_thinning: false }'));
  }
});

test('resolveHoverInfo provides crisp docs for profile_outside & profile_inside HEM and multi-tool params & values', () => {
  const src = inStep([
    'profile_outside {',
    '      contour: outer_profile',
    '      tools: auto',
    '      optimize: balanced',
    '      finish: true',
    '      strategy: hem',
    '      chip_thinning: true',
    '    }',
    '    profile_inside {',
    '      contour: inner_cutout',
    '      strategy: conventional',
    '      chip_thinning: false',
    '    }',
  ].join('\n'));

  // profile_outside parameter keys (with schema & fallback schema=null)
  for (const [needle, expectedTitle, pattern] of [
    ['tools: auto', 'profile_outside.tools', /multi-tool/i],
    ['optimize: balanced', 'profile_outside.optimize', /balanced/i],
    ['finish: true', 'profile_outside.finish', /finish pass/i],
    ['strategy: hem', 'profile_outside.strategy', /HEM outside-in peeling/i],
    ['chip_thinning: true', 'profile_outside.chip_thinning', /chip-thinning/i],
  ]) {
    const off = src.indexOf(needle) + 2;
    const hover = resolveHoverInfo(src, off, FALLBACK_SCHEMA);
    assert.ok(hover, `Expected hover info for ${expectedTitle}`);
    assert.equal(hover.title, expectedTitle);
    assert.match(hover.detail, pattern);

    const hoverNull = resolveHoverInfo(src, off, null);
    assert.equal(hoverNull?.title, expectedTitle, `Hover for ${expectedTitle} should work with schema=null`);
  }

  // profile_inside parameter keys
  const inStratOff = src.indexOf('strategy: conventional') + 2;
  assert.equal(resolveHoverInfo(src, inStratOff, FALLBACK_SCHEMA)?.title, 'profile_inside.strategy');

  const inRctOff = src.indexOf('chip_thinning: false') + 2;
  assert.equal(resolveHoverInfo(src, inRctOff, FALLBACK_SCHEMA)?.title, 'profile_inside.chip_thinning');

  // Option values
  const hemValOff = src.indexOf('strategy: hem') + 'strategy: '.length + 1;
  assert.equal(resolveHoverInfo(src, hemValOff, FALLBACK_SCHEMA)?.title, 'hem');

  const convValOff = src.indexOf('strategy: conventional') + 'strategy: '.length + 2;
  assert.equal(resolveHoverInfo(src, convValOff, FALLBACK_SCHEMA)?.title, 'conventional');

  const balValOff = src.indexOf('optimize: balanced') + 'optimize: '.length + 2;
  assert.equal(resolveHoverInfo(src, balValOff, FALLBACK_SCHEMA)?.title, 'balanced');
});

/* =========================================================================
 * 3. LOAD & HEALTH STRATEGY TUNER (`web/clearnc-health.js`)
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

test('PROFILE_STRATEGY_OPTIONS and normalizeStrategyEnumValue handle profile_outside / profile_inside cleanly', () => {
  assert.deepEqual(PROFILE_STRATEGY_OPTIONS, [
    { value: 'auto', label: 'Auto' },
    { value: 'conventional', label: 'Conventional' },
    { value: 'hem', label: 'HEM Outside Peel' },
  ]);

  for (const opKind of ['profile_outside', 'profile_inside']) {
    assert.equal(normalizeStrategyEnumValue('HEM Outside Peel + RCT', opKind), 'hem');
    assert.equal(normalizeStrategyEnumValue('HEM Outside Peel', opKind), 'hem');
    assert.equal(normalizeStrategyEnumValue('hem', opKind), 'hem');
    assert.equal(normalizeStrategyEnumValue('HEM', opKind), 'hem');
    assert.equal(normalizeStrategyEnumValue('Outside Peel', opKind), 'hem');
    assert.equal(normalizeStrategyEnumValue('conventional', opKind), 'conventional');
    assert.equal(normalizeStrategyEnumValue('Conventional Contour', opKind), 'conventional');
    assert.equal(normalizeStrategyEnumValue('Profile Finish', opKind), 'conventional');
    assert.equal(normalizeStrategyEnumValue('auto', opKind), 'auto');
    assert.equal(normalizeStrategyEnumValue('', opKind), 'auto');
    assert.equal(normalizeStrategyEnumValue(null, opKind), 'auto');
  }

  // Existing pocket & face_mill normalization preserved
  assert.equal(normalizeStrategyEnumValue('HEM Side-Facing + RCT', 'face_mill'), 'hem');
  assert.equal(normalizeStrategyEnumValue('conventional', 'face_mill'), 'conventional');
  assert.equal(normalizeStrategyEnumValue('conventional', 'pocket'), 'concentric');
  assert.equal(normalizeStrategyEnumValue('HEM Adaptive + RCT', 'pocket'), 'hem');

  // HEM Outside Peel is classified as roughing (not finishing) when is_finishing is absent
  assert.equal(
    isOpFinishing({
      op_kind: 'profile_outside',
      resolved_recipe: { strategy: 'HEM Outside Peel + RCT', params: [] },
    }),
    false
  );
});

test('getOperationTunerParamSpecs exposes strategy at front for profile_outside with Auto / Conventional / HEM Outside Peel options', () => {
  const srcAuto = inStep(
    'profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -20mm, step_down: 5mm, leave_wall: 0.25mm, speed: 7000 rpm, feed: 1400 mm/min }'
  );
  const lineAuto = findLine(srcAuto, 'profile_outside {');
  const specsAuto = getOperationTunerParamSpecs(
    {
      op_kind: 'profile_outside',
      source_line: lineAuto,
      is_milling: true,
      speed: mkGauge('Speed', 7000, 'rpm'),
      feed: mkGauge('Feed', 1400, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 5.0, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    {
      op_kind: 'profile_outside',
      source_line: lineAuto,
      resolved_recipe: { strategy: 'HEM Outside Peel + RCT', rct_active: true, z_levels: 1, params: [] },
    },
    srcAuto
  );

  assert.deepEqual(
    specsAuto.map((s) => s.key),
    ['strategy', 'step_over', 'step_down', 'speed', 'feed', 'entry']
  );

  const stratAuto = specsAuto[0];
  assert.equal(stratAuto.key, 'strategy');
  assert.equal(stratAuto.label, 'Strategy');
  assert.equal(stratAuto.controlType, 'enum');
  assert.deepEqual(stratAuto.options, [
    { value: 'auto', label: 'Auto' },
    { value: 'conventional', label: 'Conventional' },
    { value: 'hem', label: 'HEM Outside Peel' },
  ]);
  assert.equal(stratAuto.value, 'auto');
  assert.equal(stratAuto.mode, 'auto');
  assert.equal(stratAuto.inlinePresent, false);
  assert.equal(stratAuto.resolvedHint, 'HEM Outside Peel + RCT');

  // Explicit `strategy: hem` -> manual 'hem'
  const srcHem = inStep(
    'profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -20mm, strategy: hem }'
  );
  const lineHem = findLine(srcHem, 'profile_outside {');
  const specsHem = getOperationTunerParamSpecs(
    {
      op_kind: 'profile_outside',
      source_line: lineHem,
      is_milling: true,
      speed: mkGauge('Speed', 7000, 'rpm'),
      feed: mkGauge('Feed', 2200, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 20.0, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    null,
    srcHem
  );
  assert.equal(specsHem[0].value, 'hem');
  assert.equal(specsHem[0].mode, 'manual');
  assert.equal(specsHem[0].inlinePresent, true);

  // Explicit `strategy: conventional` -> manual 'conventional' (never collapsed to 'concentric')
  const srcConv = inStep(
    'profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -20mm, strategy: conventional }'
  );
  const lineConv = findLine(srcConv, 'profile_outside {');
  const specsConv = getOperationTunerParamSpecs(
    {
      op_kind: 'profile_outside',
      source_line: lineConv,
      is_milling: true,
      speed: mkGauge('Speed', 7000, 'rpm'),
      feed: mkGauge('Feed', 1400, 'mm/min'),
      doc: mkGauge('Axial Stepdown', 5.0, 'mm'),
      editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    },
    null,
    srcConv
  );
  assert.equal(specsConv[0].value, 'conventional');
  assert.equal(specsConv[0].mode, 'manual');
  assert.equal(specsConv[0].inlinePresent, true);
});

test('applyOperationParamEditsInSource & getRemovableCuttingKeysForOp toggle profile_outside strategy cleanly', () => {
  assert.equal(AUTO_STRIPPABLE_CUTTING_KEYS.has('strategy'), true);

  const src = inStep(
    'profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -20mm, leave_wall: 0.25mm, comp_mode: wear } // outer wall'
  );
  const line = findLine(src, 'profile_outside {');

  const rHem = applyOperationParamEditsInSource(src, line, { strategy: 'hem' }, { opKind: 'profile_outside' });
  assert.equal(rHem.changed, true);
  assert.deepEqual(rHem.appliedKeys, ['strategy']);
  assert.ok(rHem.source.includes('strategy: hem'));
  assert.ok(rHem.source.includes('leave_wall: 0.25mm'));
  assert.ok(rHem.source.includes('comp_mode: wear'));
  assert.ok(rHem.source.includes('// outer wall'));

  assert.deepEqual(
    getRemovableCuttingKeysForOp({ op_kind: 'profile_outside', source_line: line, explicit_diffs: [] }, rHem.source),
    ['strategy']
  );

  const rConv = applyOperationParamEditsInSource(rHem.source, line, { strategy: 'conventional' }, { opKind: 'profile_outside' });
  assert.equal(rConv.changed, true);
  assert.ok(rConv.source.includes('strategy: conventional'));
  assert.ok(!rConv.source.includes('strategy: hem'));

  const rAuto = applyOperationParamEditsInSource(rConv.source, line, { strategy: 'auto' }, { opKind: 'profile_outside' });
  assert.equal(rAuto.changed, true);
  assert.deepEqual(rAuto.omittedKeys, ['strategy']);
  assert.ok(!rAuto.source.includes('strategy:'));
  assert.ok(rAuto.source.includes('leave_wall: 0.25mm'));
  assert.ok(rAuto.source.includes('comp_mode: wear'));
});

await testAsync('ClearNCHealthPanel renders profile_outside strategy selector & live What-If toggle', async () => {
  const src = inStep(
    'profile_outside { tool: rough_12, contour: outer_profile, z_top: 0mm, z_bottom: -20mm, step_down: 5mm, leave_wall: 0.25mm, speed: 7000 rpm, feed: 1400 mm/min }'
  );
  const profLine = findLine(src, 'profile_outside {');
  const profHealthOp = {
    setup_index: 1,
    setup_title: 'Op 1',
    step_index: 1,
    step_title: 'Outside Profile',
    op_index: 1,
    op_kind: 'profile_outside',
    source_line: profLine,
    tool_name: 'rough_12',
    is_milling: true,
    est_cycle_s: 36.0,
    overall_status: 'optimal',
    spindle_load_pct: 28,
    deflection_um: 9,
    speed: mkGauge('Speed', 7000, 'rpm'),
    feed: mkGauge('Feed', 1400, 'mm/min'),
    doc: mkGauge('Axial Stepdown', 5.0, 'mm'),
    editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
  };
  const report = {
    material_family: 'Aluminum (6061-T6)',
    material_input: '"6061-T6" (95 HB)',
    machine_name: 'Mitsubishi M80 VMC',
    machine_power_kw: 7.5,
    peak_load_pct: 28,
    peak_deflection_um: 9,
    total_cycle_s: 36.0,
    optimal_count: 1,
    caution_count: 0,
    risk_count: 0,
    ops: [profHealthOp],
  };
  const audit = {
    total_ops: 1,
    ops: [
      {
        setup_index: 1,
        step_index: 1,
        op_index: 1,
        op_kind: 'profile_outside',
        source_line: profLine,
        tool_name: 'rough_12',
        is_finishing: false,
        auto_applied: [],
        explicit_diffs: [
          { key: 'step_down', user_value: '5mm', auto_value: '20mm', verdict: 'conservative', source_origin: 'op', inline_removable: true },
        ],
        resolved_recipe: { strategy: 'HEM Outside Peel + RCT', rct_active: true, rct_factor: 1.45, z_levels: 1, params: [] },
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

  assert.ok(stubMount.innerHTML.includes('HEM Outside Peel + RCT'), 'Expanded card must render resolved HEM Outside Peel + RCT recipe');
  assert.ok(stubMount.innerHTML.includes('ph-recipe-strategy is-rct'), 'RCT badge class must be applied');
  assert.ok(stubMount.innerHTML.includes('data-param-select="strategy"'), 'Expanded profile_outside card must render Strategy select');
  assert.ok(stubMount.innerHTML.includes('>Auto<'));
  assert.ok(stubMount.innerHTML.includes('>Conventional<'));
  assert.ok(stubMount.innerHTML.includes('>HEM Outside Peel<'));

  await panel.setSandboxParamValue(profHealthOp, 'strategy', 'hem', null, { immediate: true, rerender: true });
  await panel.setSandboxParamAuto(profHealthOp, 'step_down', true);

  const lastPreview = previewCalls[previewCalls.length - 1];
  assert.ok(lastPreview, 'Expected sandbox preview call');
  assert.equal(lastPreview.opKind, 'profile_outside');
  assert.equal(lastPreview.editsMap.strategy, 'hem');
  assert.equal(lastPreview.editsMap.step_down, null);

  const candidate = applyOperationParamEditsInSource(src, profLine, lastPreview.editsMap, { opKind: 'profile_outside' });
  assert.ok(candidate.source.includes('strategy: hem'));
  assert.ok(!candidate.source.includes('step_down: 5mm'));
});

console.log(`\nAll ${passed} Profile HEM & Multi-Tool UI tests passed!`);
