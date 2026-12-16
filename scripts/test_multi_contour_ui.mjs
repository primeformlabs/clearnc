#!/usr/bin/env node
/**
 * Comprehensive UI & Autocomplete regression tests for ClearNC Native Multi-Contour Lists
 * (`contour: [c1, c2]` / `contours: [c1, c2]` / `boundary: [b1, b2]` / `boundaries: [b1, b2]`).
 *
 * Zero external dependencies — runnable directly via `node scripts/test_multi_contour_ui.mjs`.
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
  resolveDefinitionAtOffset,
} from '../web/clearnc-context.js';
import { computeAutocompleteEdit } from '../web/clearnc-editor.js';
import {
  ClearNCHealthPanel,
  getHealthOpContourName,
  applyOperationParamEditsInSource,
  patchClearncSourceOps,
  stripCuttingOverridesFromOp,
  stripCuttingOverridesInSource,
} from '../web/clearnc-health.js';
import { STUDIO_CSS } from '../web/clearnc-styles.js';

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

function completionsAt(marked, { forceAll = true, schema = FALLBACK_SCHEMA } = {}) {
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, schema, ctx, { forceAll });
  return { source, caret, ctx, res };
}

function completeAt(marked, pickName, { forceAll = true, schema = FALLBACK_SCHEMA } = {}) {
  const { source, res } = completionsAt(marked, { forceAll, schema });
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

const CONTOUR_OPS = ['profile_outside', 'profile_inside', 'edge_break', 'engrave'];
const BOUNDARY_OPS = ['pocket', 'rest_pocket', 'level_rough', 'face_mill', 'surface_finish'];

const MULTI_CONTOUR_HEADER = [
  'clearnc v1',
  'program "MultiContourPlate" {',
  '  flavor: mill_3axis',
  '  units: mm',
  '  material: "6061-T6" (95 HB)',
  '}',
  'tools {',
  '  tool face_50    { type: face_mill, dia: 50mm, flutes: 5 }',
  '  tool rough_12   { type: flat_end_mill, dia: 12mm, flutes: 3, center_cutting: true }',
  '  tool finish_6   { type: flat_end_mill, dia: 6mm, flutes: 4, center_cutting: true }',
  '  tool chamfer_10 { type: chamfer_mill, dia: 10mm, angle: 90deg }',
  '}',
  'contour boss_l {',
  '  circle center: (-35mm, 0mm), dia: 24mm',
  '}',
  'contour boss_r {',
  '  circle center: (35mm, 0mm), dia: 24mm',
  '}',
  'contour p1 {',
  '  rect center: (-20mm, 20mm), size: (28mm, 18mm), corner_rad: 4mm',
  '}',
  'contour p2 {',
  '  rect center: (20mm, 20mm), size: (28mm, 18mm), corner_rad: 4mm',
  '}',
].join('\n');

function inStep(body, header = MULTI_CONTOUR_HEADER) {
  return `${header}\nsetup "Op 1 - Top" (axis: +Z) {\n  step "Machine features" {\n    ${body}\n  }\n}`;
}

console.log('Running ClearNC Native Multi-Contour UI & Autocomplete tests...');

/* =========================================================================
 * 1. SCHEMA & normalizeSchema MERGING
 * ========================================================================= */

test('FALLBACK_SCHEMA documents multi-contour lists and adds contours/boundaries on all 9 target ops', () => {
  for (const opName of CONTOUR_OPS) {
    const op = findOperationSchema(FALLBACK_SCHEMA, opName, 'mill_3axis');
    assert.ok(op, `Expected ${opName} in FALLBACK_SCHEMA`);
    const byName = new Map(op.params.map((pr) => [pr.name, pr]));

    const single = byName.get('contour');
    assert.ok(single, `${opName} must define contour param`);
    assert.equal(single.unit_type, 'contour | contour[]');
    assert.match(single.description, /\[c1,\s*c2/i, `${opName}.contour must document list syntax`);

    const plural = byName.get('contours');
    assert.ok(plural, `${opName} must define contours plural alias`);
    assert.equal(plural.unit_type, 'contour[]');
    assert.equal(plural.required, false);
    assert.ok(plural.default_value.startsWith('[') && plural.default_value.endsWith(']'), `${opName}.contours needs list snippet default`);
    assert.match(plural.description, /alias|list/i);
  }

  for (const opName of BOUNDARY_OPS) {
    const op = findOperationSchema(FALLBACK_SCHEMA, opName, 'mill_3axis');
    assert.ok(op, `Expected ${opName} in FALLBACK_SCHEMA`);
    const byName = new Map(op.params.map((pr) => [pr.name, pr]));

    const single = byName.get('boundary');
    assert.ok(single, `${opName} must define boundary param`);
    assert.equal(single.unit_type, 'contour | contour[]');
    assert.match(single.description, /\[c1,\s*c2/i, `${opName}.boundary must document list syntax`);

    const plural = byName.get('boundaries');
    assert.ok(plural, `${opName} must define boundaries plural alias`);
    assert.equal(plural.unit_type, 'contour[]');
    assert.equal(plural.required, false);
    assert.ok(plural.default_value.startsWith('[') && plural.default_value.endsWith(']'), `${opName}.boundaries needs list snippet default`);
    assert.match(plural.description, /alias|list/i);
  }
});

test('normalizeSchema merges contours/boundaries and upgrades contour/boundary unit_type onto older remote schemas', () => {
  const olderRemote = {
    version: 'v1',
    operations: [
      {
        name: 'profile_outside',
        flavor: 'mill_3axis',
        category: 'milling',
        summary: 'Outside profile',
        params: [
          { name: 'tool', unit_type: 'tool', required: true },
          { name: 'contour', unit_type: 'contour', required: true, description: 'Single contour' },
        ],
      },
      {
        name: 'pocket',
        flavor: 'mill_3axis',
        category: 'milling',
        summary: 'Pocket op',
        params: [
          { name: 'tool', unit_type: 'tool', required: true },
          { name: 'boundary', unit_type: 'contour', required: true, description: 'Single boundary' },
        ],
      },
      {
        name: 'engrave',
        flavor: 'mill_3axis',
        category: 'finishing',
        summary: 'Engrave op',
        params: [
          { name: 'tool', unit_type: 'tool_ref', required: true },
          { name: 'text', unit_type: 'string', required: true },
        ],
      },
    ],
  };

  const merged = normalizeSchema(olderRemote);

  const po = findOperationSchema(merged, 'profile_outside', 'mill_3axis');
  assert.equal(po.params.find((p) => p.name === 'contour')?.unit_type, 'contour | contour[]');
  assert.ok(po.params.some((p) => p.name === 'contours'), 'profile_outside must get merged contours alias');

  const pk = findOperationSchema(merged, 'pocket', 'mill_3axis');
  assert.equal(pk.params.find((p) => p.name === 'boundary')?.unit_type, 'contour | contour[]');
  assert.ok(pk.params.some((p) => p.name === 'boundaries'), 'pocket must get merged boundaries alias');

  const eg = findOperationSchema(merged, 'engrave', 'mill_3axis');
  assert.ok(eg.params.some((p) => p.name === 'contour'), 'engrave must get merged contour param');
  assert.ok(eg.params.some((p) => p.name === 'contours'), 'engrave must get merged contours alias');
});

/* =========================================================================
 * 2. HOVER DOCS & GO-TO-DEFINITION INSIDE MULTI-CONTOUR LISTS
 * ========================================================================= */

test('resolveHoverInfo exposes multi-contour docs for contour/contours/boundary/boundaries and resolves list symbols', () => {
  const src = inStep([
    'profile_outside {',
    '      tool: rough_12',
    '      contours: [boss_l, boss_r]',
    '      z_top: 0mm',
    '      z_bottom: -10mm',
    '    }',
    '    pocket {',
    '      tool: rough_12',
    '      boundaries: [p1, p2]',
    '      z_top: 0mm',
    '      z_bottom: -8mm',
    '    }',
    '    edge_break {',
    '      tool: chamfer_10',
    '      contour: [boss_l, p1]',
    '      z_face: 0mm',
    '      size: 0.5mm',
    '    }',
    '    engrave {',
    '      tool: chamfer_10',
    '      contours: [p1, p2]',
    '      depth: 0.2mm',
    '    }',
  ].join('\n'));

  const hContours = resolveHoverInfo(src, src.indexOf('contours: [boss_l') + 2, FALLBACK_SCHEMA);
  assert.equal(hContours?.title, 'profile_outside.contours');
  assert.match(hContours.detail, /\[c1,\s*c2/i);
  assert.match(hContours.meta, /contour\[\]/);

  const hBoundaries = resolveHoverInfo(src, src.indexOf('boundaries: [p1') + 2, FALLBACK_SCHEMA);
  assert.equal(hBoundaries?.title, 'pocket.boundaries');
  assert.match(hBoundaries.detail, /\[c1,\s*c2/i);

  const hEdgeContour = resolveHoverInfo(src, src.indexOf('contour: [boss_l') + 2, FALLBACK_SCHEMA);
  assert.equal(hEdgeContour?.title, 'edge_break.contour');
  assert.match(hEdgeContour.meta, /contour \| contour\[\]/);

  const hEngraveContours = resolveHoverInfo(src, src.indexOf('contours: [p1') + 2, FALLBACK_SCHEMA);
  assert.equal(hEngraveContours?.title, 'engrave.contours');

  // Symbol go-to-definition inside `[boss_l, boss_r]`
  const bossROff = src.indexOf('boss_r]') + 2;
  const defHit = resolveDefinitionAtOffset(src, bossROff);
  assert.equal(defHit?.def?.kind, 'contour');
  assert.equal(defHit?.def?.name, 'boss_r');
  assert.equal(defHit?.isSelf, false);
});

/* =========================================================================
 * 3. AUTOCOMPLETE: KEYS, SINGLE VALUES, LIST SNIPPETS & INSIDE-[...] DEDUP
 * ========================================================================= */

test('key autocomplete offers contours/boundaries with triggerValues across target ops', () => {
  for (const opName of CONTOUR_OPS) {
    const { edit } = completeAt(inStep(`${opName} { tool: rough_12, cont| }`), 'contours');
    assert.ok(edit.newValue.includes(`${opName} { tool: rough_12, contours:  }`), `${opName} contours key insert`);
    assert.equal(edit.triggerValues, true);
  }
  for (const opName of BOUNDARY_OPS) {
    const { edit } = completeAt(inStep(`${opName} { tool: rough_12, boun| }`), 'boundaries');
    assert.ok(edit.newValue.includes(`${opName} { tool: rough_12, boundaries:  }`), `${opName} boundaries key insert`);
    assert.equal(edit.triggerValues, true);
  }
});

test('single-contour completion (contour: / boundary:) suggests individual contours AND a [...] list option', () => {
  const { res: rContour } = completionsAt(inStep('profile_outside { tool: rough_12, contour: | }'));
  const namesC = rContour.items.map((i) => i.name);
  assert.deepEqual(namesC.slice(0, 4), ['boss_l', 'boss_r', 'p1', 'p2']);
  assert.equal(namesC[4], '[boss_l, boss_r, p1, p2]');

  // Typing a single-contour prefix still completes cleanly
  const { edit: eSingle } = completeAt(inStep('pocket { tool: rough_12, boundary: bos| }'), 'boss_l');
  assert.ok(eSingle.newValue.includes('boundary: boss_l }'));

  // Plural key puts populated [...] list snippet first
  const { res: rPlural, edit: ePlural } = completeAt(
    inStep('profile_outside { tool: rough_12, contours: | }'),
    '[boss_l, boss_r, p1, p2]'
  );
  assert.equal(rPlural.items[0].name, '[boss_l, boss_r, p1, p2]');
  assert.ok(ePlural.newValue.includes('contours: [boss_l, boss_r, p1, p2] }'));

  const { res: rBoundPlural } = completionsAt(inStep('pocket { tool: rough_12, boundaries: | }'));
  assert.equal(rBoundPlural.items[0].name, '[boss_l, boss_r, p1, p2]');
});

test('inside-brackets autocomplete suggests all declared contours on contour: [, contours: [, boundary: [, boundaries: [', () => {
  for (const [opName, key] of [
    ['profile_outside', 'contour'],
    ['profile_inside', 'contours'],
    ['edge_break', 'contour'],
    ['engrave', 'contours'],
    ['pocket', 'boundary'],
    ['rest_pocket', 'boundaries'],
    ['level_rough', 'boundary'],
    ['face_mill', 'boundaries'],
    ['surface_finish', 'boundary'],
  ]) {
    const { res } = completionsAt(inStep(`${opName} { ${key}: [|] }`), { forceAll: false });
    assert.equal(res.scope.mode, 'list_item', `${opName}.${key} inside [ must enter list_item mode`);
    assert.deepEqual(
      res.items.map((i) => i.name),
      ['boss_l', 'boss_r', 'p1', 'p2'],
      `${opName}.${key}: [ must suggest all declared contours immediately even without forceAll`
    );
  }
});

test('inside-brackets autocomplete automatically excludes contour names already present in the same [...] list', () => {
  // 1. After comma in contours: [boss_l, |
  const { res: r1, edit: e1 } = completeAt(
    inStep('profile_outside { contours: [boss_l, |] }'),
    'boss_r',
    { forceAll: false }
  );
  assert.equal(r1.scope.mode, 'list_item');
  assert.deepEqual(r1.items.map((i) => i.name), ['boss_r', 'p1', 'p2']);
  assert.ok(!r1.items.some((i) => i.name === 'boss_l'), 'must exclude boss_l already in list');
  assert.ok(e1.newValue.includes('contours: [boss_l, boss_r]'));

  // 2. After comma in boundary: [p1, | (unclosed bracket followed by sibling param)
  const { res: r2 } = completionsAt(
    inStep('pocket {\n      boundary: [p1, |\n      z_top: 0mm\n    }'),
    { forceAll: false }
  );
  assert.deepEqual(r2.items.map((i) => i.name), ['boss_l', 'boss_r', 'p2']);
  assert.ok(!r2.items.some((i) => i.name === 'p1'), 'must exclude p1 already in unclosed list');

  // 3. Typing prefix after comma excludes already-selected items while completing current token cleanly
  const { res: r3, edit: e3 } = completeAt(
    inStep('profile_outside { contour: [boss_l, bos|] }'),
    'boss_r',
    { forceAll: false }
  );
  assert.deepEqual(r3.items.map((i) => i.name), ['boss_r']);
  assert.ok(e3.newValue.includes('contour: [boss_l, boss_r]'));

  // 4. Mid-list cursor excludes items BOTH before AND after caret
  const { res: r4 } = completionsAt(
    inStep('pocket { boundaries: [boss_l, |, p2] }'),
    { forceAll: false }
  );
  assert.deepEqual(r4.items.map((i) => i.name), ['boss_r', 'p1']);

  // 5. Multi-line list excludes items from earlier lines
  const { res: r5 } = completionsAt(
    inStep('pocket {\n      boundaries: [\n        p1,\n        boss_l,\n        |\n      ]\n    }'),
    { forceAll: false }
  );
  assert.deepEqual(r5.items.map((i) => i.name), ['boss_r', 'p2']);

  // 6. All contours already present -> empty suggestion list
  const { res: r6 } = completionsAt(
    inStep('profile_outside { contours: [boss_l, boss_r, p1, p2, |] }'),
    { forceAll: false }
  );
  assert.deepEqual(r6.items, []);

  // 7. islands: [...] also excludes already-selected islands cleanly
  const { res: r7 } = completionsAt(
    inStep('pocket { boundary: p1, islands: [boss_l, |] }'),
    { forceAll: false }
  );
  assert.deepEqual(r7.items.map((i) => i.name), ['boss_r', 'p1', 'p2']);
});

/* =========================================================================
 * 4. LOAD & HEALTH CARD TARGET CONTOUR BADGE & SHARED SOURCE LINE ACTIONS
 * ========================================================================= */

function createMockHealthMount() {
  const listeners = new Map();
  let html = '';

  const makeEl = (selector, dataset = {}) => ({
    selector,
    dataset,
    addEventListener(ev, fn) {
      if (!listeners.has(selector)) listeners.set(selector, []);
      listeners.get(selector).push({ ev, fn, dataset });
    },
  });

  const mount = {
    get innerHTML() {
      return html;
    },
    set innerHTML(v) {
      html = String(v);
      listeners.clear();
    },
    querySelector(sel) {
      if (sel === '.ph-tuner' && html.includes('class="ph-tuner"')) {
        return {
          querySelector(sub) {
            if (sub === '[data-action="apply-op"]') return makeEl(sub);
            if (sub === '[data-action="reset-draft"]') return makeEl(sub);
            return null;
          },
          querySelectorAll() {
            return [];
          },
        };
      }
      return null;
    },
    querySelectorAll(sel) {
      if (sel === '[data-action="toggle-op"]') {
        const matches = [...html.matchAll(/class="ph-op-header"\s+data-action="toggle-op"\s+data-op-idx="(\d+)"/g)];
        return matches.map((m) => makeEl(sel, { opIdx: m[1] }));
      }
      if (sel === '[data-action="ad-op-use-auto"]') {
        const matches = [...html.matchAll(/data-action="ad-op-use-auto"\s+data-line="(\d+)"\s+data-op-kind="([^"]*)"/g)];
        return matches.map((m) => makeEl(sel, { line: m[1], opKind: m[2] }));
      }
      return [];
    },
    _fire(sel, ev, index = 0) {
      const entries = (listeners.get(sel) || []).filter((x) => x.ev === ev);
      assert.ok(entries[index], `Expected listener #${index} for ${sel} (${ev})`);
      entries[index].fn({
        stopPropagation() {},
        preventDefault() {},
        target: { closest: () => null },
        currentTarget: { dataset: entries[index].dataset },
      });
    },
  };
  return mount;
}

function makeHealthOp(overrides = {}) {
  return {
    setup_index: 1,
    step_index: 1,
    op_index: 1,
    setup_title: 'Op 1 - Top',
    step_title: 'Profile twin bosses',
    op_kind: 'profile_outside',
    tool_name: 'rough_12',
    tool_summary: 'Ø12 rough_12',
    source_line: 25,
    overall_status: 'optimal',
    spindle_load_pct: 34.0,
    deflection_um: 6.2,
    deflection_status: 'optimal',
    est_cycle_s: 28.0,
    is_milling: true,
    editable_fields: { speed_key: 'speed', feed_key: 'feed', doc_key: 'step_down' },
    speed: { prog_value: 8000, prog_unit: 'rpm', opt_min: 6000, opt_max: 10000, scale_min: 2000, scale_max: 14000, status: 'optimal' },
    feed: { prog_value: 1400, prog_unit: 'mm/min', opt_min: 1000, opt_max: 2000, scale_min: 400, scale_max: 3000, status: 'optimal' },
    doc: { label: 'Axial Stepdown', prog_value: 4.0, prog_unit: 'mm', opt_min: 2.0, opt_max: 6.0, scale_min: 0.5, scale_max: 10.0, status: 'optimal' },
    presets: {
      safe: { speed: 7000, speed_unit: 'rpm', feed: 1100, feed_unit: 'mm/min', doc: 3.0, doc_unit: 'mm' },
      balanced: { speed: 8500, speed_unit: 'rpm', feed: 1600, feed_unit: 'mm/min', doc: 4.5, doc_unit: 'mm' },
      fast: { speed: 10000, speed_unit: 'rpm', feed: 2100, feed_unit: 'mm/min', doc: 6.0, doc_unit: 'mm' },
    },
    ...overrides,
  };
}

test('getHealthOpContourName extracts contour / boundary / contour_name defensively', () => {
  assert.equal(getHealthOpContourName({ contour: 'boss_l' }), 'boss_l');
  assert.equal(getHealthOpContourName({ boundary: 'p1' }), 'p1');
  assert.equal(getHealthOpContourName({ contour_name: 'slot_r' }), 'slot_r');
  assert.equal(getHealthOpContourName({ contour: '', boundary: '  p2  ' }), 'p2');
  assert.equal(getHealthOpContourName({ contour: null, boundary: undefined }), '');
  assert.equal(getHealthOpContourName({}), '');
  assert.equal(getHealthOpContourName(null), '');
});

test('Load & Health card renders compact contour badge when present and degrades cleanly when absent', () => {
  const mount = createMockHealthMount();
  const panel = new ClearNCHealthPanel(mount);

  // 1. Multi-contour report: two expanded health cards sharing source_line 25
  const multiReport = {
    material_family: 'Aluminum',
    material_input: '6061-T6',
    machine_name: 'VMC',
    machine_power_kw: 11.0,
    peak_load_pct: 36.0,
    peak_deflection_um: 6.5,
    total_cycle_s: 56.0,
    optimal_count: 2,
    caution_count: 0,
    risk_count: 0,
    ops: [
      makeHealthOp({ op_index: 1, contour: 'boss_l', est_cycle_s: 28.0 }),
      makeHealthOp({ op_index: 2, contour_name: 'slot_r', est_cycle_s: 28.0 }),
    ],
  };
  panel.setReport(multiReport, null);

  assert.ok(mount.innerHTML.includes('<span class="ph-op-contour" title="Target contour: boss_l">boss_l</span>'));
  assert.ok(mount.innerHTML.includes('<span class="ph-op-contour" title="Target contour: slot_r">slot_r</span>'));
  // Cycle Time Breakdown labels distinguish both contours too
  assert.ok(mount.innerHTML.includes('profile outside · boss_l'));
  assert.ok(mount.innerHTML.includes('profile outside · slot_r'));

  // Also test boundary property
  panel.setReport({
    ...multiReport,
    ops: [makeHealthOp({ op_kind: 'pocket', boundary: 'pocket_east' })],
  }, null);
  assert.ok(mount.innerHTML.includes('<span class="ph-op-contour" title="Target contour: pocket_east">pocket_east</span>'));

  // 2. Legacy / single-op report without contour metadata -> renders NO contour pill
  panel.setReport({
    ...multiReport,
    ops: [makeHealthOp({ op_index: 1 })],
  }, null);
  assert.ok(!mount.innerHTML.includes('ph-op-contour'), 'Must omit contour badge cleanly when metadata is absent');
});

test('expanding multi-contour health cards highlights shared line cleanly and keeps independent sandbox state', () => {
  const src = inStep([
    'profile_outside {',
    '      tool: rough_12',
    '      contours: [boss_l, boss_r]',
    '      z_top: 0mm',
    '      z_bottom: -12mm',
    '      step_down: 4mm',
    '      speed: 8000 rpm',
    '      feed: 1400 mm/min',
    '    }',
  ].join('\n'));
  const opLine = src.split('\n').findIndex((l) => l.includes('profile_outside {')) + 1;
  assert.ok(opLine > 1);

  const selectedCalls = [];
  const appliedEdits = [];
  const mount = createMockHealthMount();
  const panel = new ClearNCHealthPanel(mount, {
    getCurrentSource: () => src,
    onSelectStep: (setupIdx, stepIdx, sourceLine, opts) => {
      selectedCalls.push({ setupIdx, stepIdx, sourceLine, opts });
    },
    onApplySourceEdit: (payload) => {
      appliedEdits.push(payload);
    },
  });

  const opL = makeHealthOp({ op_index: 1, source_line: opLine, contour: 'boss_l' });
  const opR = makeHealthOp({ op_index: 2, source_line: opLine, contour: 'boss_r' });
  panel.setReport({
    material_family: 'Aluminum',
    material_input: '6061-T6',
    machine_name: 'VMC',
    machine_power_kw: 11.0,
    peak_load_pct: 36.0,
    peak_deflection_um: 6.5,
    total_cycle_s: 56.0,
    optimal_count: 2,
    caution_count: 0,
    risk_count: 0,
    ops: [opL, opR],
  }, null);

  // Distinct op keys prevent sandbox/draft state collision between expanded multi-contour cards
  assert.notEqual(panel._opKey(opL), panel._opKey(opR));

  // Click card 0 (boss_l) -> highlights exact multi-contour line
  mount._fire('[data-action="toggle-op"]', 'click', 0);
  assert.equal(panel.selectedOpIdx, 0);
  assert.equal(selectedCalls.length, 1);
  assert.equal(selectedCalls[0].sourceLine, opLine);
  assert.equal(selectedCalls[0].opts.scrollToLine, true);

  // Click card 1 (boss_r) -> expands card 1 and highlights exact same shared multi-contour line
  mount._fire('[data-action="toggle-op"]', 'click', 1);
  assert.equal(panel.selectedOpIdx, 1);
  assert.equal(selectedCalls.length, 2);
  assert.equal(selectedCalls[1].sourceLine, opLine);

  // Edit speed in boss_r sandbox and click Apply -> updates shared line cleanly without duplicating params
  panel.setSandboxParamValue(opR, 'speed', 9500, 'rpm', { immediate: false, rerender: true });
  mount._fire('[data-action="apply-op"]', 'click', 0);
  assert.equal(appliedEdits.length, 1);
  const nextSrc = appliedEdits[0].candidateSource;
  assert.ok(nextSrc.includes('contours: [boss_l, boss_r]'), 'must preserve contours list intact');
  assert.ok(nextSrc.includes('speed: 9500 rpm'), 'must update speed in-place');
  assert.equal((nextSrc.match(/\bspeed\s*:/g) || []).length, 1, 'must NOT duplicate speed parameter');
});

test('Apply, Auto-Tune patcher, and Use Auto update shared multi-contour lines cleanly without duplicating parameters', () => {
  const multiLineSrc = [
    'setup "Op 1" (axis: +Z) {',
    '  step "Twin pockets" {',
    '    pocket { tool: rough_12, boundaries: [p1, p2], z_top: 0mm, z_bottom: -10mm, step_down: 3mm, speed: 8000 rpm, feed: 1600 mm/min }',
    '  }',
    '}',
  ].join('\n');

  // 1. applyOperationParamEditsInSource updates existing + inserts new param once without touching boundaries: [p1, p2]
  const applied = applyOperationParamEditsInSource(
    multiLineSrc,
    3,
    { speed: { value: 9200, unit: 'rpm' }, strategy: 'adaptive' },
    { opKind: 'pocket' }
  );
  assert.equal(applied.changed, true);
  assert.ok(applied.source.includes('boundaries: [p1, p2]'));
  assert.ok(applied.source.includes('speed: 9200 rpm'));
  assert.ok(applied.source.includes('strategy: adaptive'));
  assert.equal((applied.source.match(/\bspeed\s*:/g) || []).length, 1);
  assert.equal((applied.source.match(/\bstrategy\s*:/g) || []).length, 1);

  // 2. patchClearncSourceOps deduplicates two Auto-Tune patches targeting the same shared multi-contour source_line
  const patched = patchClearncSourceOps(multiLineSrc, [
    { source_line: 3, op_kind: 'pocket', updates: [{ key: 'speed', value: 9000, unit: 'rpm' }, { key: 'feed', value: 1900, unit: 'mm/min' }] },
    { source_line: 3, op_kind: 'pocket', updates: [{ key: 'speed', value: 9000, unit: 'rpm' }, { key: 'feed', value: 1900, unit: 'mm/min' }] },
  ]);
  assert.equal(patched.changedCount, 1);
  assert.ok(patched.source.includes('boundaries: [p1, p2]'));
  assert.ok(patched.source.includes('speed: 9000 rpm'));
  assert.ok(patched.source.includes('feed: 1900 mm/min'));
  assert.equal((patched.source.match(/\bspeed\s*:/g) || []).length, 1);
  assert.equal((patched.source.match(/\bfeed\s*:/g) || []).length, 1);

  // 3. Operation-level Use Auto strips cutting overrides while keeping boundaries: [p1, p2] intact
  const auditOp1 = {
    setup_index: 1,
    step_index: 1,
    op_index: 1,
    source_line: 3,
    op_kind: 'pocket',
    boundary: 'p1',
    explicit_diffs: [
      { key: 'speed', user_value: '8000 rpm', auto_value: '9500 rpm', verdict: 'conservative', source_origin: 'op', inline_removable: true },
      { key: 'feed', user_value: '1600 mm/min', auto_value: '2100 mm/min', verdict: 'conservative', source_origin: 'op', inline_removable: true },
      { key: 'step_down', user_value: '3mm', auto_value: '4mm', verdict: 'conservative', source_origin: 'op', inline_removable: true },
    ],
  };
  const auditOp2 = { ...auditOp1, op_index: 2, boundary: 'p2' };

  const singleStrip = stripCuttingOverridesFromOp(multiLineSrc, auditOp1);
  assert.equal(singleStrip.changed, true);
  assert.ok(singleStrip.source.includes('boundaries: [p1, p2]'));
  assert.ok(singleStrip.source.includes('z_top: 0mm'));
  assert.ok(singleStrip.source.includes('z_bottom: -10mm'));
  assert.ok(!singleStrip.source.includes('speed:'));
  assert.ok(!singleStrip.source.includes('feed:'));
  assert.ok(!singleStrip.source.includes('step_down:'));
  assert.ok(!singleStrip.source.includes(', ,'), 'must leave clean comma spacing');

  // 4. Program-level Auto All with two expanded auditOps on same shared source_line deduplicates cleanly
  const progStrip = stripCuttingOverridesInSource(multiLineSrc, { ops: [auditOp1, auditOp2] });
  assert.equal(progStrip.changed, true);
  assert.equal(progStrip.opCount, 1);
  assert.ok(progStrip.source.includes('boundaries: [p1, p2]'));
  assert.ok(!progStrip.source.includes('speed:'));
});

test('STUDIO_CSS defines theme-aware styles for .ph-op-contour badge', () => {
  assert.ok(STUDIO_CSS.includes('.ph-op-contour'), 'STUDIO_CSS must style .ph-op-contour');
  assert.ok(STUDIO_CSS.includes('--indigo'), 'STUDIO_CSS must use theme-aware variables for .ph-op-contour');
});

console.log(`\nMulti-Contour UI tests: ${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
