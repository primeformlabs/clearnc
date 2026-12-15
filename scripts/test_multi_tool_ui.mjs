#!/usr/bin/env node
/**
 * Comprehensive UI & Autocomplete regression tests for ClearNC v0.27.0
 * Multi-Tool Intent Material Removal (`tools: [...]` / `tools: auto`).
 *
 * Zero external dependencies — runnable directly via `node scripts/test_multi_tool_ui.mjs`.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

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
  extractMultiToolPlans,
  formatMultiToolPolicy,
  formatMultiToolRole,
  formatMultiToolTimeSaved,
  renderMultiToolPlansCardHtml,
  matchMultiToolPlansForStep,
  renderTimelineMultiToolChipHtml,
} from '../web/clearnc-health.js';
import { STUDIO_CSS } from '../web/clearnc-styles.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');

let passed = 0;
let failed = 0;

function test(name, fn) {
  try {
    fn();
    passed++;
    console.log(`  ok  ${name}`);
  } catch (err) {
    failed++;
    console.error(`  FAIL  ${name}`);
    console.error(err);
  }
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

function completeAt(marked, pickName, { forceAll = true, schema = FALLBACK_SCHEMA } = {}) {
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, schema, ctx, { forceAll });
  const item = pickName
    ? res.items.find((it) => it.name === pickName || it.rawValue === pickName)
    : res.items[0];
  assert.ok(
    item,
    `Expected completion "${pickName || '(first)'}"; got [${res.items.map((i) => i.name).join(', ')}] (mode=${res.scope?.mode}, key=${res.scope?.activeKey})`
  );
  const edit = computeAutocompleteEdit(source, item, {
    replaceStart: res.replaceStart,
    replaceEnd: res.replaceEnd,
    scope: res.scope,
  });
  return { res, item, edit };
}

const MULTI_TOOL_HEADER = [
  'clearnc v1',
  'program "MultiToolBlock" {',
  '  flavor: mill_3axis',
  '  units: mm',
  '  material: "6061-T6" (95 HB)',
  '}',
  'tools {',
  '  tool face_63  { type: face_mill, dia: 63mm, flutes: 5 }',
  '  tool rough_12 { type: flat_end_mill, dia: 12mm, flutes: 3, center_cutting: true }',
  '  tool finish_6 { type: flat_end_mill, dia: 6mm, flutes: 4, center_cutting: true }',
  '  tool drill_8  { type: twist_drill, dia: 8mm }',
  '  tool probe_3d { type: touch_probe, stylus_dia: 6mm }',
  '}',
  'contour main_cavity {',
  '  rect center: (0mm, 0mm), size: (180mm, 120mm), corner_rad: 5mm',
  '}',
].join('\n');

function inStep(body, header = MULTI_TOOL_HEADER) {
  return `${header}\nsetup "Op 1 - Roughing" (axis: +Z) {\n  step "Clear cavity" {\n    ${body}\n  }\n}`;
}

const SAMPLE_PLAN = {
  source_line: 42,
  setup_name: 'Op 1 - Roughing',
  step_title: 'Clear cavity',
  boundary: 'main_cavity',
  policy: 'balanced',
  depth_mm: 20.0,
  total_volume_cm3: 185.4,
  dispatched: [
    {
      tool: 'face_63',
      tool_type: 'face_mill',
      dia_mm: 63.0,
      role: 'bulk_face',
      volume_pct: 62.5,
      est_time_s: 145.0,
      reason: 'Open slab spans 180mm — indexable face mill removes bulk volume fastest with minimal tool wear',
    },
    {
      tool: 'rough_12',
      tool_type: 'flat_end_mill',
      dia_mm: 12.0,
      role: 'hem_rough',
      volume_pct: 32.0,
      est_time_s: 120.0,
      reason: 'High-efficiency side milling clears remaining pocket walls and corner relief',
    },
    {
      tool: 'finish_6',
      tool_type: 'flat_end_mill',
      dia_mm: 6.0,
      role: 'rest_rough',
      volume_pct: 5.5,
      est_time_s: 45.0,
      reason: 'Rest-machines 5mm internal corner fillets left by Ø12 cutter',
    },
  ],
  skipped: [
    {
      tool: 'slot_8',
      tool_type: 'flat_end_mill',
      dia_mm: 8.0,
      reason: 'Cycle time gain (<4s) does not justify an extra ATC tool change',
    },
    {
      tool: 'face_100',
      tool_type: 'face_mill',
      dia_mm: 100.0,
      reason: 'Skipped face_100: enclosed pocket has no open-air entry',
    },
  ],
  est_total_time_s: 310.0,
  est_single_tool_time_s: 540.0,
  time_saved_s: 230.0,
};

console.log('Running ClearNC v0.27.0 Multi-Tool UI & Autocomplete tests...');

/* =========================================================================
 * 1. SCHEMA & normalizeSchema MERGING
 * ========================================================================= */

test('FALLBACK_SCHEMA adds tools, optimize, and finish to pocket and level_rough', () => {
  for (const opName of ['pocket', 'level_rough']) {
    const op = findOperationSchema(FALLBACK_SCHEMA, opName, 'mill_3axis');
    assert.ok(op, `Expected ${opName} in FALLBACK_SCHEMA`);
    const byName = new Map(op.params.map((pr) => [pr.name, pr]));

    assert.ok(byName.has('tools'), `${opName} must define tools param`);
    assert.equal(byName.get('tools').required, false);
    assert.ok(byName.get('tools').choices?.includes('auto'));

    assert.ok(byName.has('optimize'), `${opName} must define optimize param`);
    assert.deepEqual(byName.get('optimize').choices, ['balanced', 'fastest', 'tool_life']);

    assert.ok(byName.has('finish'), `${opName} must define finish param`);
    assert.deepEqual(byName.get('finish').choices, ['true', 'false']);
  }
});

test('normalizeSchema merges missing tools/optimize/finish from FALLBACK_SCHEMA onto older remote schemas', () => {
  const remoteOlder = {
    version: 'v1',
    operations: [
      {
        name: 'pocket',
        flavor: 'mill_3axis',
        category: 'milling',
        summary: 'Pocket op',
        params: [
          { name: 'tool', unit_type: 'tool', required: true },
          { name: 'boundary', unit_type: 'contour', required: true },
        ],
      },
      {
        name: 'level_rough',
        flavor: 'mill_3axis',
        category: 'milling',
        summary: 'Level rough op',
        params: [
          { name: 'tool', unit_type: 'tool', required: true },
          { name: 'boundary', unit_type: 'contour', required: true },
        ],
      },
    ],
  };

  const merged = normalizeSchema(remoteOlder);
  for (const opName of ['pocket', 'level_rough']) {
    const op = findOperationSchema(merged, opName, 'mill_3axis');
    const names = new Set(op.params.map((p) => p.name));
    assert.ok(names.has('tools'), `normalizeSchema must merge missing tools into ${opName}`);
    assert.ok(names.has('optimize'), `normalizeSchema must merge missing optimize into ${opName}`);
    assert.ok(names.has('finish'), `normalizeSchema must merge missing finish into ${opName}`);
    const optParam = op.params.find((p) => p.name === 'optimize');
    assert.deepEqual(optParam.choices, ['balanced', 'fastest', 'tool_life']);
  }
});

/* =========================================================================
 * 2. AUTOCOMPLETE: KEYS, VALUES & LIST ITEMS ON pocket & level_rough
 * ========================================================================= */

test('pocket & level_rough key autocomplete offers tools, optimize, finish with triggerValues', () => {
  for (const opName of ['pocket', 'level_rough']) {
    const { edit: eTools } = completeAt(inStep(`${opName} { boundary: main_cavity, too| }`), 'tools');
    assert.ok(eTools.newValue.includes(`${opName} { boundary: main_cavity, tools:  }`));
    assert.equal(eTools.triggerValues, true);

    const { edit: eOpt } = completeAt(inStep(`${opName} { boundary: main_cavity, opt| }`), 'optimize');
    assert.ok(eOpt.newValue.includes(`${opName} { boundary: main_cavity, optimize:  }`));
    assert.equal(eOpt.triggerValues, true);

    const { edit: eFin } = completeAt(inStep(`${opName} { boundary: main_cavity, fin| }`), 'finish');
    assert.ok(eFin.newValue.includes(`${opName} { boundary: main_cavity, finish:  }`));
    assert.equal(eFin.triggerValues, true);
  }
});

test('tools value autocomplete offers auto + populated milling tool list snippet (excluding drills & probes)', () => {
  for (const opName of ['pocket', 'level_rough']) {
    const marked = inStep(`${opName} { boundary: main_cavity, tools: | }`);
    const { source, caret } = withCaret(marked);
    const ctx = extractProgramContext(source);
    const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });

    const autoItem = res.items.find((i) => i.name === 'auto');
    assert.ok(autoItem, `${opName}.tools must suggest auto`);
    assert.match(autoItem.description, /fastest safe combination/i);

    const listItem = res.items.find((i) => i.name.startsWith('[') && i.name.endsWith(']'));
    assert.ok(listItem, `${opName}.tools must suggest a [...] tool list snippet`);
    assert.equal(listItem.name, '[face_63, rough_12, finish_6]');
    assert.ok(!listItem.name.includes('drill_8'), 'must exclude twist_drill from milling tool list');
    assert.ok(!listItem.name.includes('probe_3d'), 'must exclude touch_probe from milling tool list');

    const editAuto = computeAutocompleteEdit(source, autoItem, {
      replaceStart: res.replaceStart,
      replaceEnd: res.replaceEnd,
      scope: res.scope,
    });
    assert.ok(editAuto.newValue.includes('tools: auto }'));

    const editList = computeAutocompleteEdit(source, listItem, {
      replaceStart: res.replaceStart,
      replaceEnd: res.replaceEnd,
      scope: res.scope,
    });
    assert.ok(editList.newValue.includes('tools: [face_63, rough_12, finish_6] }'));
  }
});

test('tools value autocomplete provides fallback list snippet when no milling tools are declared', () => {
  const bareHeader = [
    'clearnc v1',
    'program "Bare" { flavor: mill_3axis }',
    'contour main_cavity { rect center: (0mm, 0mm), size: (80mm, 60mm) }',
  ].join('\n');
  const marked = inStep('pocket { boundary: main_cavity, tools: | }', bareHeader);
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
  assert.ok(res.items.some((i) => i.name === 'auto'));
  assert.ok(res.items.some((i) => i.name.startsWith('[') && i.name.endsWith(']')));
});

test('inside tools: [...] list brackets, autocomplete suggests declared milling tools', () => {
  const marked = inStep('pocket { boundary: main_cavity, tools: [face_63, rou|] }');
  const { res, edit } = completeAt(marked, 'rough_12');
  assert.equal(res.scope.mode, 'list_item');
  assert.ok(edit.newValue.includes('tools: [face_63, rough_12]'));
});

test('optimize value autocomplete offers balanced, fastest, and tool_life on pocket and level_rough', () => {
  for (const opName of ['pocket', 'level_rough']) {
    const marked = inStep(`${opName} { boundary: main_cavity, tools: auto, optimize: | }`);
    const { source, caret } = withCaret(marked);
    const ctx = extractProgramContext(source);
    const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });

    const names = res.items.map((i) => i.name);
    assert.deepEqual(names, ['balanced', 'fastest', 'tool_life']);
    assert.match(res.items[0].description, /indexable face mills/i);
    assert.match(res.items[1].description, /tool changes/i);
    assert.match(res.items[2].description, /endmill wear/i);

    const { edit } = completeAt(inStep(`${opName} { optimize: too| }`), 'tool_life');
    assert.ok(edit.newValue.includes('optimize: tool_life }'));
  }
});

test('finish value autocomplete offers true and false on pocket and level_rough', () => {
  for (const opName of ['pocket', 'level_rough']) {
    const marked = inStep(`${opName} { boundary: main_cavity, tools: auto, finish: | }`);
    const { source, caret } = withCaret(marked);
    const ctx = extractProgramContext(source);
    const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
    assert.deepEqual(res.items.map((i) => i.name), ['true', 'false']);

    const { edit } = completeAt(inStep(`${opName} { finish: tr| }`), 'true');
    assert.ok(edit.newValue.includes('finish: true }'));
  }
});

/* =========================================================================
 * 3. HOVER DOCUMENTATION
 * ========================================================================= */

test('resolveHoverInfo provides crisp docs for tools, optimize, finish, balanced, fastest, tool_life', () => {
  const src = inStep([
    'pocket {',
    '      boundary: main_cavity',
    '      tools: auto',
    '      optimize: balanced',
    '      finish: true',
    '    }',
    '    level_rough {',
    '      boundary: main_cavity',
    '      tools: [face_63, rough_12]',
    '      optimize: fastest',
    '      finish: false',
    '    }',
    '    pocket {',
    '      boundary: main_cavity',
    '      tools: auto',
    '      optimize: tool_life',
    '    }',
  ].join('\n'));

  // Pocket param keys (with and without explicit schema)
  const pocketToolsOff = src.indexOf('tools: auto') + 2;
  const hPocketTools = resolveHoverInfo(src, pocketToolsOff, FALLBACK_SCHEMA);
  assert.equal(hPocketTools?.title, 'pocket.tools');
  assert.match(hPocketTools.detail, /multi-tool/i);

  const hPocketToolsNoSchema = resolveHoverInfo(src, pocketToolsOff, null);
  assert.equal(hPocketToolsNoSchema?.title, 'pocket.tools');

  const pocketOptOff = src.indexOf('optimize: balanced') + 2;
  const hPocketOpt = resolveHoverInfo(src, pocketOptOff, FALLBACK_SCHEMA);
  assert.equal(hPocketOpt?.title, 'pocket.optimize');
  assert.match(hPocketOpt.detail, /balanced/i);

  const pocketFinOff = src.indexOf('finish: true') + 2;
  const hPocketFin = resolveHoverInfo(src, pocketFinOff, FALLBACK_SCHEMA);
  assert.equal(hPocketFin?.title, 'pocket.finish');
  assert.match(hPocketFin.detail, /finish pass/i);

  // level_rough param keys
  const lrToolsOff = src.indexOf('tools: [face_63') + 2;
  assert.equal(resolveHoverInfo(src, lrToolsOff, FALLBACK_SCHEMA)?.title, 'level_rough.tools');

  const lrOptOff = src.indexOf('optimize: fastest') + 2;
  assert.equal(resolveHoverInfo(src, lrOptOff, FALLBACK_SCHEMA)?.title, 'level_rough.optimize');

  const lrFinOff = src.indexOf('finish: false') + 2;
  assert.equal(resolveHoverInfo(src, lrFinOff, FALLBACK_SCHEMA)?.title, 'level_rough.finish');

  // Policy enum values
  const balOff = src.indexOf('balanced') + 2;
  const hBal = resolveHoverInfo(src, balOff, FALLBACK_SCHEMA);
  assert.equal(hBal?.title, 'balanced');
  assert.match(hBal.detail, /face mills/i);

  const fastOff = src.indexOf('fastest') + 2;
  const hFast = resolveHoverInfo(src, fastOff, FALLBACK_SCHEMA);
  assert.equal(hFast?.title, 'fastest');
  assert.match(hFast.detail, /cycle time/i);

  const lifeOff = src.indexOf('tool_life') + 2;
  const hLife = resolveHoverInfo(src, lifeOff, FALLBACK_SCHEMA);
  assert.equal(hLife?.title, 'tool_life');
  assert.match(hLife.detail, /endmill wear/i);

  // Top-level `tools {` block still keeps its structural keyword doc
  const topToolsOff = src.indexOf('tools {') + 2;
  const hTopTools = resolveHoverInfo(src, topToolsOff, FALLBACK_SCHEMA);
  assert.equal(hTopTools?.kind, 'keyword');
  assert.equal(hTopTools?.title, 'tools');
});

/* =========================================================================
 * 4. MULTI-TOOL PLAN CARD: CALMNESS RULE & RICH RENDERING
 * ========================================================================= */

test('CALMNESS RULE: extractMultiToolPlans and renderMultiToolPlansCardHtml render NOTHING when empty', () => {
  assert.deepEqual(extractMultiToolPlans(null, null), []);
  assert.deepEqual(extractMultiToolPlans({}, {}), []);
  assert.deepEqual(extractMultiToolPlans({ multi_tool_plans: [] }, { multi_tool_plans: [] }), []);

  assert.equal(renderMultiToolPlansCardHtml([]), '');
  assert.equal(renderMultiToolPlansCardHtml(null), '');
  assert.equal(renderMultiToolPlansCardHtml(undefined), '');
});

test('extractMultiToolPlans reads defensively from compileResult first, then simResult fallback', () => {
  const fromCompile = extractMultiToolPlans({ multi_tool_plans: [SAMPLE_PLAN] }, { multi_tool_plans: [] });
  assert.equal(fromCompile.length, 1);
  assert.equal(fromCompile[0].boundary, 'main_cavity');

  const fromSim = extractMultiToolPlans({}, { multi_tool_plans: [SAMPLE_PLAN] });
  assert.equal(fromSim.length, 1);
  assert.equal(fromSim[0].boundary, 'main_cavity');
});

test('policy, role, and time-saved formatters match contract & >5s threshold', () => {
  assert.equal(formatMultiToolPolicy('balanced'), 'Balanced');
  assert.equal(formatMultiToolPolicy('fastest'), 'Fastest');
  assert.equal(formatMultiToolPolicy('tool_life'), 'Tool Life');

  assert.equal(formatMultiToolRole('bulk_face'), 'Bulk Face');
  assert.equal(formatMultiToolRole('hem_rough'), 'HEM Rough');
  assert.equal(formatMultiToolRole('rest_rough'), 'Rest Rough');
  assert.equal(formatMultiToolRole('finish_wall'), 'Finish Wall');

  assert.equal(formatMultiToolTimeSaved(230), 'Saves 3m 50s vs single tool');
  assert.equal(formatMultiToolTimeSaved(45), 'Saves 45s vs single tool');
  assert.equal(formatMultiToolTimeSaved(5), '');
  assert.equal(formatMultiToolTimeSaved(4.9), '');
  assert.equal(formatMultiToolTimeSaved(0), '');
  assert.equal(formatMultiToolTimeSaved(-12), '');
});

test('renderMultiToolPlansCardHtml renders boundary, policy, volume, savings, bar, chain, details & skipped tools', () => {
  // Collapsed details (default)
  const htmlCompact = renderMultiToolPlansCardHtml([SAMPLE_PLAN]);
  assert.ok(htmlCompact.includes('mtp-panel'));
  assert.ok(htmlCompact.includes('Multi-Tool Plan'));
  assert.ok(htmlCompact.includes('main_cavity'));
  assert.ok(htmlCompact.includes('Balanced'));
  assert.ok(htmlCompact.includes('185.4 cm³'));
  assert.ok(htmlCompact.includes('Saves 3m 50s vs single tool'));
  assert.ok(htmlCompact.includes('mtp-vol-bar'));
  assert.ok(htmlCompact.includes('Ø63 face_63'));
  assert.ok(htmlCompact.includes('(63% · Bulk Face)'));
  assert.ok(htmlCompact.includes('Ø12 rough_12'));
  assert.ok(htmlCompact.includes('(32% · HEM Rough)'));
  assert.ok(htmlCompact.includes('Ø6 finish_6'));
  assert.ok(htmlCompact.includes('(6% · Rest Rough)'));
  assert.ok(htmlCompact.includes('data-line="42"'));
  assert.ok(htmlCompact.includes('2 skipped'));
  assert.ok(!htmlCompact.includes('<div class="mtp-details">'), 'details drawer starts collapsed by default');

  // Expanded details
  const htmlExpanded = renderMultiToolPlansCardHtml([SAMPLE_PLAN], {
    expandedPlanIndices: new Set([0]),
  });
  assert.ok(htmlExpanded.includes('<div class="mtp-details">'));
  assert.ok(htmlExpanded.includes('Open slab spans 180mm'));
  assert.ok(htmlExpanded.includes('Skipped tools (2)'));
  assert.ok(htmlExpanded.includes('<code>slot_8</code>'));
  assert.ok(htmlExpanded.includes('extra ATC tool change'));
  assert.ok(htmlExpanded.includes('<code>face_100</code>'));
  assert.ok(htmlExpanded.includes('enclosed pocket has no open-air entry'));
  assert.ok(!htmlExpanded.includes('Skipped face_100: Skipped face_100:'), 'must not double-prefix skipped reason');

  // Time saved <= 5s hides time-saved badge cleanly
  const tinySavingsPlan = { ...SAMPLE_PLAN, policy: 'tool_life', time_saved_s: 3.5 };
  const htmlNoSave = renderMultiToolPlansCardHtml([tinySavingsPlan]);
  assert.ok(htmlNoSave.includes('Tool Life'));
  assert.ok(!htmlNoSave.includes('Saves '), 'time-saved badge must be hidden when time_saved_s <= 5');

  // Card collapsed hides body while keeping quiet header
  const htmlCollapsed = renderMultiToolPlansCardHtml([SAMPLE_PLAN], { cardCollapsed: true });
  assert.ok(htmlCollapsed.includes('mtp-panel is-collapsed'));
  assert.ok(!htmlCollapsed.includes('mtp-panel-body'));
});

/* =========================================================================
 * 5. ClearNCHealthPanel INTERACTION (CLICK-TO-LINE, EXPAND DETAILS, COLLAPSE)
 * ========================================================================= */

function createMockMount() {
  const listeners = new Map();
  let html = '';

  const makeBtn = (selector, dataset = {}) => {
    const btnListeners = new Map();
    return {
      selector,
      dataset,
      addEventListener(ev, fn) {
        if (!btnListeners.has(ev)) btnListeners.set(ev, []);
        btnListeners.get(ev).push(fn);
        if (!listeners.has(selector)) listeners.set(selector, []);
        listeners.get(selector).push({ ev, fn, dataset });
      },
      trigger(ev, eventObj = {}) {
        for (const fn of btnListeners.get(ev) || []) {
          fn({
            stopPropagation() {},
            preventDefault() {},
            target: { closest: () => null },
            currentTarget: this,
            ...eventObj,
          });
        }
      },
    };
  };

  const mount = {
    get innerHTML() {
      return html;
    },
    set innerHTML(v) {
      html = String(v);
      listeners.clear();
    },
    querySelector(sel) {
      if (sel === '[data-action="mtp-toggle-card"]' && html.includes('data-action="mtp-toggle-card"')) {
        return makeBtn(sel);
      }
      return null;
    },
    querySelectorAll(sel) {
      if (sel === '[data-action="mtp-toggle-details"]') {
        const matches = [...html.matchAll(/data-action="mtp-toggle-details"\s+data-plan-idx="(\d+)"/g)];
        return matches.map((m) => makeBtn(sel, { planIdx: m[1] }));
      }
      if (sel === '[data-action="mtp-jump-line"]') {
        const matches = [...html.matchAll(/data-action="mtp-jump-line"\s+data-line="(\d+)"/g)];
        return matches.map((m) => makeBtn(sel, { line: m[1] }));
      }
      return [];
    },
    _fire(sel, ev, eventObj = {}) {
      const entries = (listeners.get(sel) || []).filter((x) => x.ev === ev);
      assert.ok(entries.length > 0, `Expected listener for ${sel} (${ev})`);
      entries[0].fn({
        stopPropagation() {},
        preventDefault() {},
        target: { closest: () => null },
        currentTarget: { dataset: entries[0].dataset },
        ...eventObj,
      });
    },
  };
  return mount;
}

const MINIMAL_HEALTH_REPORT = {
  material_family: 'Aluminum',
  material_input: '6061-T6',
  machine_name: 'VMC',
  machine_power_kw: 11.0,
  peak_load_pct: 42.0,
  peak_deflection_um: 8.5,
  total_cycle_s: 310.0,
  optimal_count: 1,
  caution_count: 0,
  risk_count: 0,
  ops: [
    {
      setup_index: 1,
      step_index: 1,
      op_index: 1,
      setup_title: 'Op 1 - Roughing',
      step_title: 'Clear cavity',
      op_kind: 'pocket',
      tool_name: 'face_63',
      source_line: 42,
      overall_status: 'optimal',
      spindle_load_pct: 42.0,
      deflection_um: 8.5,
      deflection_status: 'optimal',
      cycle_time_s: 310.0,
      is_milling: true,
      speed: { prog_value: 4000, prog_unit: 'rpm', opt_min: 3000, opt_max: 5000, scale_min: 1000, scale_max: 8000, status: 'optimal' },
      feed: { prog_value: 1600, prog_unit: 'mm/min', opt_min: 1200, opt_max: 2000, scale_min: 400, scale_max: 3000, status: 'optimal' },
      doc: null,
    },
  ],
};

test('ClearNCHealthPanel hides Multi-Tool card when empty, renders & handles jump/expand/collapse when populated', () => {
  const mount = createMockMount();
  const jumpedLines = [];
  const panel = new ClearNCHealthPanel(mount, {
    onJumpToLine: (ln) => jumpedLines.push(ln),
  });

  // 1. Empty multiToolPlans -> renders NOTHING
  panel.setReport(MINIMAL_HEALTH_REPORT, null, null, []);
  assert.ok(!mount.innerHTML.includes('mtp-panel'), 'Normal single-tool program must not render Multi-Tool card');

  // 2. Populated multiToolPlans -> renders card
  panel.setReport(MINIMAL_HEALTH_REPORT, null, null, [SAMPLE_PLAN]);
  assert.ok(mount.innerHTML.includes('mtp-panel'));
  assert.ok(!mount.innerHTML.includes('<div class="mtp-details">'));

  // 3. Click card -> highlights/scrolls to source_line 42
  mount._fire('[data-action="mtp-jump-line"]', 'click');
  assert.deepEqual(jumpedLines, [42]);

  // 4. Click details button -> expands details drawer without extra jump
  mount._fire('[data-action="mtp-toggle-details"]', 'click');
  assert.ok(mount.innerHTML.includes('<div class="mtp-details">'));
  assert.ok(mount.innerHTML.includes('Skipped tools (2)'));
  assert.deepEqual(jumpedLines, [42]);

  // 5. Click card header -> collapses whole card
  mount._fire('[data-action="mtp-toggle-card"]', 'click');
  assert.ok(mount.innerHTML.includes('mtp-panel is-collapsed'));
  assert.ok(!mount.innerHTML.includes('mtp-panel-body'));
});

/* =========================================================================
 * 6. STEPS TIMELINE INLINE CHIP, STUDIO WIRING & THEME STYLES
 * ========================================================================= */

test('matchMultiToolPlansForStep and renderTimelineMultiToolChipHtml stay silent on normal steps and render compact chip on multi-tool steps', () => {
  const normalStep = {
    srcLine: 18,
    cleanTitle: 'Face top',
    ops: [{ line: 19, kind: 'face_mill', tool: 'face_63' }],
  };
  const multiStep = {
    srcLine: 40,
    cleanTitle: 'Clear cavity',
    ops: [{ line: 42, kind: 'pocket', tool: 'face_63' }],
  };

  assert.deepEqual(matchMultiToolPlansForStep([], multiStep), []);
  assert.deepEqual(matchMultiToolPlansForStep([SAMPLE_PLAN], normalStep), []);

  const matched = matchMultiToolPlansForStep([SAMPLE_PLAN], multiStep);
  assert.equal(matched.length, 1);

  assert.equal(renderTimelineMultiToolChipHtml(null), '');
  const chipHtml = renderTimelineMultiToolChipHtml(matched[0]);
  assert.ok(chipHtml.includes('tl-mtp-chip'));
  assert.ok(chipHtml.includes('data-line="42"'));
  assert.ok(chipHtml.includes('Balanced'));
  assert.ok(chipHtml.includes('Ø63 face_63'));
  assert.ok(chipHtml.includes('(63%)'));
  assert.ok(chipHtml.includes('Saves 3m 50s'));

  const noSaveChip = renderTimelineMultiToolChipHtml({ ...SAMPLE_PLAN, time_saved_s: 2 });
  assert.ok(!noSaveChip.includes('tl-mtp-saved'));
});

test('clearnc-styles.js defines theme-variable styles for Multi-Tool Plan card & timeline chip (Dark & Light)', () => {
  for (const sel of ['.mtp-panel', '.mtp-vol-bar', '.mtp-chain', '.mtp-skipped-section', '.tl-mtp-chip']) {
    assert.ok(STUDIO_CSS.includes(sel), `STUDIO_CSS must style ${sel}`);
  }
  assert.ok(STUDIO_CSS.includes('.studio-root[data-theme="light"] .mtp-plan-card'));
});

test('clearnc-studio.js wires multi_tool_plans defensively to Load & Health and Steps Timeline', () => {
  const studioSrc = fs.readFileSync(path.join(repoRoot, 'web', 'clearnc-studio.js'), 'utf8');
  assert.ok(studioSrc.includes('extractMultiToolPlans(this.lastCompile, this.lastSimulation)'));
  assert.ok(studioSrc.includes('this._getMultiToolPlans()'));
  assert.ok(studioSrc.includes('matchMultiToolPlansForStep'));
  assert.ok(studioSrc.includes('renderTimelineMultiToolChipHtml'));
  assert.ok(studioSrc.includes('[data-action="tl-mtp-jump"]'));
});

console.log(`\nMulti-Tool UI tests: ${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
