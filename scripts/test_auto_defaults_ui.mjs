#!/usr/bin/env node
/**
 * Unit tests for ClearNC Studio Auto-Defaults Transparency & Diff UI utilities.
 *
 * Verifies:
 *  - `removeParamFromOpLine` across simple, spaced-unit, nested-paren (`helix(...)`, `arc(...)`),
 *    first/middle/last/only param, multi-line ops, comments, strings, and `defaults { ... }` guards.
 *  - `cleanRedundantParamsInSource` on a realistic 4-slot SUS304 program (single-line + multi-line),
 *    confirming ONLY `verdict === "same" && source_origin === "op"` params are stripped and the
 *    resulting `.cnc` program compiles cleanly via `web/clearnc.wasm`.
 *  - `formatAutoAppliedGhost`, `formatAutoDefaultDelta`, `buildAutoDefaultsEditorIndex`,
 *    and `ClearNCHealthPanel` collapsible Auto-Defaults accordion rendering.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  ClearNCHealthPanel,
  findOpBlockForLine,
  scanTopLevelBlockParams,
  removeParamFromOpLine,
  cleanRedundantParamsInSource,
  formatAutoAppliedGhost,
  formatAutoDefaultDelta,
  buildAutoDefaultsEditorIndex,
} from '../web/clearnc-health.js';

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

console.log('Running ClearNC Auto-Defaults UI unit tests...');

/* ===== 1. removeParamFromOpLine: single-line ops & positions ===== */

test('removes first param from single-line op cleanly', () => {
  const src = '      pocket { step_over: 25%, boundary: slot1, feed: 500 mm/min }';
  const res = removeParamFromOpLine(src, 1, 'step_over');
  assert.equal(res.changed, true);
  assert.equal(res.source, '      pocket { boundary: slot1, feed: 500 mm/min }');
});

test('removes middle param (unit value with space) cleanly', () => {
  const src = '      pocket { boundary: slot1, feed: 500 mm/min, speed: 3450 rpm }';
  const res = removeParamFromOpLine(src, 1, 'feed');
  assert.equal(res.changed, true);
  assert.equal(res.source, '      pocket { boundary: slot1, speed: 3450 rpm }');
});

test('removes last param (unit value with space) and cleans leading comma', () => {
  const src = '      pocket { boundary: slot1, step_over: 25%, feed: 500 mm/min }';
  const res = removeParamFromOpLine(src, 1, 'feed');
  assert.equal(res.changed, true);
  assert.equal(res.source, '      pocket { boundary: slot1, step_over: 25% }');
});

test('removes last param that also has a trailing comma before }', () => {
  const src = '      pocket { boundary: slot1, comp_mode: cam, }';
  const res = removeParamFromOpLine(src, 1, 'comp_mode');
  assert.equal(res.changed, true);
  assert.equal(res.source, '      pocket { boundary: slot1 }');
});

test('removes only param in op block cleanly', () => {
  const src = '      face_mill { step_over: 65% }';
  const res = removeParamFromOpLine(src, 1, 'step_over');
  assert.equal(res.changed, true);
  assert.equal(res.source, '      face_mill { }');
});

test('removes nested paren values helix(...) and arc(...) atomically', () => {
  const src =
    '      pocket { boundary: slot1, entry: helix(dia: 0.7mm, ramp: 2deg), lead_in: arc(rad: 0.45mm), leave_wall: 0.2mm }';

  // Inner keys inside parens MUST NOT be matched as top-level params
  const innerTry = removeParamFromOpLine(src, 1, 'dia');
  assert.equal(innerTry.changed, false);
  assert.equal(innerTry.source, src);

  const rampTry = removeParamFromOpLine(src, 1, 'ramp');
  assert.equal(rampTry.changed, false);
  assert.equal(rampTry.source, src);

  const r1 = removeParamFromOpLine(src, 1, 'entry');
  assert.equal(r1.changed, true);
  assert.equal(
    r1.source,
    '      pocket { boundary: slot1, lead_in: arc(rad: 0.45mm), leave_wall: 0.2mm }'
  );

  const r2 = removeParamFromOpLine(r1.source, 1, 'lead_in');
  assert.equal(r2.changed, true);
  assert.equal(r2.source, '      pocket { boundary: slot1, leave_wall: 0.2mm }');
});

test('removes nested paren value when it is the last parameter', () => {
  const src = '      profile_inside { boundary: slot1, lead_in: arc(rad: 0.45mm) }';
  const res = removeParamFromOpLine(src, 1, 'lead_in');
  assert.equal(res.changed, true);
  assert.equal(res.source, '      profile_inside { boundary: slot1 }');
});

/* ===== 2. Multi-line ops, comments, strings, and defaults {} guards ===== */

test('removes standalone parameter line from multi-line op while preserving comments', () => {
  const src = [
    '      pocket {',
    '        boundary: slot1',
    '        // step_over: 25%  <-- commented out, untouched',
    '        step_over: 25%',
    '        entry: helix(dia: 0.7mm, ramp: 2deg)',
    '        comp_mode: cam // keep this inline comment',
    '        feed: 460 mm/min',
    '      }',
  ].join('\n');

  const r1 = removeParamFromOpLine(src, 1, 'step_over');
  assert.equal(r1.changed, true);
  assert.ok(r1.source.includes('// step_over: 25%  <-- commented out, untouched'));
  assert.ok(!r1.source.includes('\n        step_over: 25%\n'));

  const r2 = removeParamFromOpLine(r1.source, 1, 'entry');
  assert.equal(r2.changed, true);
  assert.ok(!r2.source.includes('helix('));

  // Inline comment on the same line as a removed param MUST survive untouched
  const r3 = removeParamFromOpLine(r2.source, 1, 'comp_mode');
  assert.equal(r3.changed, true);
  assert.ok(r3.source.includes('// keep this inline comment'));
  assert.ok(!r3.source.includes('comp_mode: cam'));
});

test('never modifies comments, string literals, or defaults {} blocks by default', () => {
  const src = [
    '  step "Slots" {',
    '    defaults { step_over: 25%, speed: 3450 rpm }',
    '    // pocket { step_over: 25%, feed: 460 mm/min }',
    '    pocket { boundary: slot1, note: "step_over: 25%", feed: 460 mm/min }',
    '  }',
  ].join('\n');

  // Line 2 is `defaults { ... }` -> blocked unless allowDefaults: true
  const defRes = removeParamFromOpLine(src, 2, 'step_over');
  assert.equal(defRes.changed, false);
  assert.equal(defRes.source, src);

  // Explicit allowDefaults: true works when explicitly targeted
  const defAllowed = removeParamFromOpLine(src, 2, 'step_over', { allowDefaults: true });
  assert.equal(defAllowed.changed, true);
  assert.ok(defAllowed.source.includes('defaults { speed: 3450 rpm }'));

  // Line 3 is a comment -> untouched
  const commentRes = removeParamFromOpLine(src, 3, 'step_over');
  assert.equal(commentRes.changed, false);
  assert.equal(commentRes.source, src);

  // Line 4 has "step_over: 25%" ONLY inside a string literal -> untouched
  const strRes = removeParamFromOpLine(src, 4, 'step_over');
  assert.equal(strRes.changed, false);
  assert.equal(strRes.source, src);

  // Line 1 is a `step` block -> untouched
  const stepRes = removeParamFromOpLine(src, 1, 'step_over');
  assert.equal(stepRes.changed, false);
  assert.equal(stepRes.source, src);
});

/* ===== 3. Rajesh's 4-slot SUS304 multi-op cleanup + WASM compile validation ===== */

const FOUR_SLOT_SUS304_CNC = `clearnc v1

program "SUS304_Four_Slot_Plate" {
  flavor:   mill_3axis
  units:    metric
  material: "SUS304" (170 HB)
}

stock {
  form: block
  size: (120mm, 80mm, 20mm)
}

tools {
  tool em_8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 22mm, reach: 28mm, center_cutting: true }
  tool em_6 { type: flat_end_mill, dia: 6mm, flutes: 4, flute_len: 18mm, reach: 24mm, center_cutting: true }
}

contour slot_1 { rect center: (-30mm, 18mm), size: (32mm, 14mm), corner_rad: 4.5mm }
contour slot_2 { rect center: (30mm, 18mm), size: (32mm, 14mm), corner_rad: 4.5mm }
contour slot_3 { rect center: (-30mm, -18mm), size: (32mm, 14mm), corner_rad: 4.5mm }
contour slot_4 { rect center: (30mm, -18mm), size: (32mm, 14mm), corner_rad: 4.5mm }

setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 5mm, jaw_top_z: -15mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }

  step "Rough & Finish 4 Slots" {
    defaults { coolant: flood }
    pocket { tool: em_8, boundary: slot_1, z_top: 0mm, z_bottom: -8mm, step_down: 2.0mm, step_over: 25%, leave_wall: 0.25mm, leave_floor: 0.1mm, entry: helix(dia: 4mm, ramp: 2deg), speed: 3450 rpm, feed: 460 mm/min, comp_mode: cam }
    pocket { tool: em_8, boundary: slot_2, z_top: 0mm, z_bottom: -8mm, step_down: 2.0mm, step_over: 25%, leave_wall: 0.25mm, leave_floor: 0.1mm, entry: helix(dia: 4mm, ramp: 2deg), speed: 3450 rpm, feed: 460 mm/min, comp_mode: cam }
    pocket { tool: em_8, boundary: slot_3, z_top: 0mm, z_bottom: -8mm, step_down: 2.0mm, step_over: 25%, leave_wall: 0.25mm, leave_floor: 0.1mm, entry: helix(dia: 4mm, ramp: 2deg), speed: 3450 rpm, feed: 460 mm/min, comp_mode: cam }
    pocket { tool: em_8, boundary: slot_4, z_top: 0mm, z_bottom: -8mm, step_down: 2.0mm, step_over: 25%, leave_wall: 0.25mm, leave_floor: 0.1mm, entry: helix(dia: 4mm, ramp: 2deg), speed: 3450 rpm, feed: 460 mm/min, comp_mode: cam }
    profile_inside { tool: em_6, contour: slot_1, z_top: 0mm, z_bottom: -8mm, step_down: 8mm, lead_in: arc(rad: 1.5mm), speed: 4600 rpm, feed: 520 mm/min, comp_mode: wear }
    profile_inside { tool: em_6, contour: slot_2, z_top: 0mm, z_bottom: -8mm, step_down: 8mm, lead_in: arc(rad: 1.5mm), speed: 4600 rpm, feed: 520 mm/min, comp_mode: wear }
    profile_inside { tool: em_6, contour: slot_3, z_top: 0mm, z_bottom: -8mm, step_down: 8mm, lead_in: arc(rad: 1.5mm), speed: 4600 rpm, feed: 520 mm/min, comp_mode: wear }
    profile_inside { tool: em_6, contour: slot_4, z_top: 0mm, z_bottom: -8mm, step_down: 8mm, lead_in: arc(rad: 1.5mm), speed: 4600 rpm, feed: 520 mm/min, comp_mode: wear }
  }
}
`;

function findLineNumber(source, needle) {
  const lines = source.split('\n');
  const idx = lines.findIndex((l) => l.includes(needle));
  assert.ok(idx >= 0, `Could not find line containing: ${needle}`);
  return idx + 1;
}

function buildFourSlotMockAudit(source) {
  const pocketLines = [1, 2, 3, 4].map((n) => findLineNumber(source, `pocket { tool: em_8, boundary: slot_${n}`));
  const profLines = [1, 2, 3, 4].map((n) => findLineNumber(source, `profile_inside { tool: em_6, contour: slot_${n}`));

  const ops = [
    ...pocketLines.map((ln, idx) => ({
      setup_index: 1,
      setup_title: 'Op 1',
      step_index: 1,
      step_title: 'Rough & Finish 4 Slots',
      op_index: idx + 1,
      op_kind: 'pocket',
      source_line: ln,
      tool_name: 'em_8',
      auto_applied: [],
      explicit_diffs: [
        {
          key: 'step_down',
          user_value: '2.0mm',
          auto_value: '3.2mm',
          delta_pct: -37.5,
          verdict: 'conservative',
          source_origin: 'op',
          reason: 'SUS304 170 HB · Ø8 3F carbide · 25% ae',
        },
        {
          key: 'step_over',
          user_value: '25%',
          auto_value: '25%',
          delta_pct: 0,
          verdict: 'same',
          source_origin: 'op',
          reason: 'SUS304 HEM radial engagement baseline',
        },
        {
          key: 'entry',
          user_value: 'helix(dia: 4mm, ramp: 2deg)',
          auto_value: 'helix(dia: 4mm, ramp: 2deg)',
          delta_pct: null,
          verdict: 'same',
          source_origin: 'op',
          reason: 'Default helical pocket entry',
        },
        {
          key: 'comp_mode',
          user_value: 'cam',
          auto_value: 'cam',
          delta_pct: null,
          verdict: 'same',
          source_origin: 'op',
          reason: 'Default CAM center-line compensation',
        },
        {
          key: 'coolant',
          user_value: 'flood',
          auto_value: 'flood',
          delta_pct: null,
          verdict: 'same',
          source_origin: 'step_default',
          reason: 'Inherited from step defaults — must NOT be stripped from op line',
        },
      ],
    })),
    ...profLines.map((ln, idx) => ({
      setup_index: 1,
      setup_title: 'Op 1',
      step_index: 1,
      step_title: 'Rough & Finish 4 Slots',
      op_index: idx + 5,
      op_kind: 'profile_inside',
      source_line: ln,
      tool_name: 'em_6',
      auto_applied: [{ key: 'leave_wall', value: '0mm', reason: 'Finishing wall pass' }],
      explicit_diffs: [
        {
          key: 'lead_in',
          user_value: 'arc(rad: 1.5mm)',
          auto_value: 'arc(rad: 1.5mm)',
          delta_pct: null,
          verdict: 'same',
          source_origin: 'op',
          reason: 'Default tangent arc lead-in',
        },
        {
          key: 'comp_mode',
          user_value: 'wear',
          auto_value: 'cam',
          delta_pct: null,
          verdict: 'custom',
          source_origin: 'op',
          reason: 'Intentional G41 wear compensation',
        },
        {
          key: 'feed',
          user_value: '520 mm/min',
          auto_value: '445 mm/min',
          delta_pct: 16.9,
          verdict: 'aggressive',
          source_origin: 'op',
          reason: 'Higher finishing chip load in SUS304',
        },
      ],
    })),
  ];

  return {
    total_ops: ops.length,
    redundant_count: 16, // 4 pockets * 3 same + 4 profiles * 1 same
    conservative_count: 4,
    aggressive_count: 4,
    custom_count: 4,
    auto_applied_count: 4,
    ops,
    step_suggestions: [
      {
        setup_title: 'Op 1',
        step_title: 'Rough & Finish 4 Slots',
        op_kind: 'pocket',
        repeat_count: 4,
        keys: ['step_down', 'step_over', 'entry', 'comp_mode'],
        source_lines: pocketLines,
        message: '4 pocket ops repeat step_down, step_over, entry, comp_mode — can move to step defaults or omit matching Auto defaults',
      },
    ],
  };
}

let cleanedFourSlotSource = '';

test('cleanRedundantParamsInSource strips ONLY same/op params on Rajesh 4-slot SUS304 snippet', () => {
  const audit = buildFourSlotMockAudit(FOUR_SLOT_SUS304_CNC);
  const res = cleanRedundantParamsInSource(FOUR_SLOT_SUS304_CNC, audit);

  assert.equal(res.opCount, 8);
  assert.equal(res.removedCount, 16);
  cleanedFourSlotSource = res.source;

  // All redundant op-level params stripped
  assert.ok(!res.source.includes('step_over: 25%'));
  assert.ok(!res.source.includes('entry: helix('));
  assert.ok(!res.source.includes('comp_mode: cam'));
  assert.ok(!res.source.includes('lead_in: arc('));

  // Conservative, aggressive, custom overrides & step defaults preserved untouched!
  assert.equal((res.source.match(/step_down: 2\.0mm/g) || []).length, 4);
  assert.equal((res.source.match(/comp_mode: wear/g) || []).length, 4);
  assert.equal((res.source.match(/feed: 520 mm\/min/g) || []).length, 4);
  assert.ok(res.source.includes('defaults { coolant: flood }'));

  // No malformed comma / spacing artifacts
  assert.ok(!res.source.includes(', ,'));
  assert.ok(!res.source.includes(',,'));
  assert.ok(!res.source.includes('{ ,'));
  assert.ok(!res.source.includes(', }'));
});

await testAsync('cleaned 4-slot SUS304 program compiles with 0 errors in web/clearnc.wasm', async () => {
  assert.ok(fs.existsSync(wasmPath), `Expected WASM at ${wasmPath}`);
  const wasmBytes = fs.readFileSync(wasmPath);
  const { instance } = await WebAssembly.instantiate(wasmBytes, {});
  const e = instance.exports;
  const enc = new TextEncoder();
  const dec = new TextDecoder('utf-8');

  const payload = enc.encode(
    JSON.stringify({
      source: cleanedFourSlotSource,
      optimize_tool_changes: true,
      resolution: 'standard',
    })
  );
  const ptr = e.clearnc_alloc(payload.length);
  let compileRes;
  try {
    new Uint8Array(e.memory.buffer, ptr, payload.length).set(payload);
    e.clearnc_compile(ptr, payload.length);
    compileRes = JSON.parse(
      dec.decode(new Uint8Array(e.memory.buffer, e.clearnc_result_ptr(), e.clearnc_result_len()))
    );
  } finally {
    e.clearnc_free(ptr, payload.length);
  }

  assert.equal(compileRes.ok, true, `Expected cleaned .cnc to compile cleanly: ${JSON.stringify(compileRes.validation)}`);
});

/* ===== 4. Ghost preview, delta copy & editor span index ===== */

test('formatAutoAppliedGhost formats concise active-line summary in machining order', () => {
  const ghost = formatAutoAppliedGhost([
    { key: 'feed', value: '460 mm/min', reason: 'chip load' },
    { key: 'speed', value: '3450 rpm', reason: 'Vc' },
    { key: 'step_over', value: '25%', reason: 'HEM' },
    { key: 'step_down', value: '3.2mm', reason: 'axial' },
  ]);
  assert.equal(ghost, 'auto: ap 3.2mm · ae 25% · S3450 · F460');

  const capped = formatAutoAppliedGhost(
    [
      { key: 'step_down', value: '3.2mm' },
      { key: 'step_over', value: '25%' },
      { key: 'speed', value: '3450 rpm' },
      { key: 'feed', value: '460 mm/min' },
      { key: 'leave_wall', value: '0.2mm' },
      { key: 'entry', value: 'helix(2deg)' },
      { key: 'coolant', value: 'flood' },
    ],
    { maxItems: 5 }
  );
  assert.equal(capped, 'auto: ap 3.2mm · ae 25% · S3450 · F460 · wall 0.2mm · +2');
});

test('formatAutoDefaultDelta renders calm, clear verdicts', () => {
  assert.equal(
    formatAutoDefaultDelta({ verdict: 'conservative', delta_pct: -37.5 }),
    '-38% · Conservative'
  );
  assert.equal(
    formatAutoDefaultDelta({ verdict: 'same', delta_pct: 0 }),
    'Matches Auto · safe to omit'
  );
  assert.equal(
    formatAutoDefaultDelta({ verdict: 'aggressive', delta_pct: 17.2 }),
    '+17% · Aggressive'
  );
  assert.equal(
    formatAutoDefaultDelta({ verdict: 'custom', delta_pct: null }),
    'Custom override'
  );
});

test('buildAutoDefaultsEditorIndex locates exact column spans for hover & redundant dimming', () => {
  const audit = buildFourSlotMockAudit(FOUR_SLOT_SUS304_CNC);
  const idx = buildAutoDefaultsEditorIndex(FOUR_SLOT_SUS304_CNC, audit);

  assert.equal(idx.redundantCount, 16);
  const firstPocketLine = audit.ops[0].source_line;
  const lineText = FOUR_SLOT_SUS304_CNC.split('\n')[firstPocketLine - 1];
  const spans = idx.diffSpansByLine.get(firstPocketLine);
  assert.ok(Array.isArray(spans) && spans.length === 4);

  const entrySpan = spans.find((s) => s.diff.key === 'entry');
  assert.ok(entrySpan);
  assert.equal(lineText.slice(entrySpan.startCol, entrySpan.endCol), 'entry: helix(dia: 4mm, ramp: 2deg)');

  const sdSpan = spans.find((s) => s.diff.key === 'step_down');
  assert.ok(sdSpan);
  assert.equal(lineText.slice(sdSpan.startCol, sdSpan.endCol), 'step_down: 2.0mm');

  // Active-line ghost index contains profile_inside ops (which have auto_applied)
  const firstProfLine = audit.ops[4].source_line;
  assert.equal(idx.opByLine.get(firstProfLine)?.op_kind, 'profile_inside');
  // Pocket ops had empty auto_applied -> not in opByLine
  assert.equal(idx.opByLine.has(firstPocketLine), false);
});

test('ClearNCHealthPanel renders Auto-Defaults accordion only when actionable and expands cleanly', () => {
  const stubMount = {
    innerHTML: '',
    querySelector: () => null,
    querySelectorAll: () => [],
  };
  const minimalReport = {
    material_family: 'Stainless Steel',
    material_input: 'SUS304',
    machine_name: 'Haas VF-2',
    machine_power_kw: 15,
    peak_load_pct: 32,
    peak_deflection_um: 8,
    total_cycle_s: 45,
    optimal_count: 1,
    caution_count: 0,
    risk_count: 0,
    ops: [
      {
        setup_index: 1,
        step_index: 1,
        step_title: 'Rough & Finish 4 Slots',
        op_kind: 'pocket',
        source_line: 27,
        tool_summary: 'Ø8 3F',
        overall_status: 'optimal',
        spindle_load_pct: 32,
        deflection_um: 8,
        est_cycle_s: 45,
        speed: { label: 'Speed', prog_value: 3450, prog_unit: 'rpm', opt_min: 3000, opt_max: 4000, scale_min: 1000, scale_max: 6000, status: 'optimal' },
        feed: { label: 'Feed', prog_value: 460, prog_unit: 'mm/min', opt_min: 400, opt_max: 550, scale_min: 100, scale_max: 800, status: 'optimal' },
        doc: { label: 'Axial Stepdown', prog_value: 2, prog_unit: 'mm', opt_min: 1.5, opt_max: 3.5, scale_min: 0.5, scale_max: 5, status: 'optimal' },
      },
    ],
  };

  const panel = new ClearNCHealthPanel(stubMount);

  // Clean zero-diff audit -> card is NOT rendered (zero clutter)
  panel.setReport(minimalReport, {
    total_ops: 1,
    redundant_count: 0,
    conservative_count: 0,
    aggressive_count: 0,
    custom_count: 0,
    auto_applied_count: 4,
    ops: [],
    step_suggestions: [],
  });
  assert.ok(!stubMount.innerHTML.includes('ad-panel'));

  // Actionable audit -> collapsed summary + Clean Redundant button
  const audit = buildFourSlotMockAudit(FOUR_SLOT_SUS304_CNC);
  panel.setReport(minimalReport, audit);
  assert.ok(stubMount.innerHTML.includes('ad-panel'));
  assert.ok(stubMount.innerHTML.includes('16 match Auto · 12 tuned overrides'));
  assert.ok(stubMount.innerHTML.includes('Clean Redundant'));
  assert.ok(!stubMount.innerHTML.includes('ad-table')); // collapsed by default!

  // Expanded -> compact table + per-row Use Auto + step_suggestions note
  panel.autoDefaultsExpanded = true;
  panel.render();
  assert.ok(stubMount.innerHTML.includes('ad-table'));
  assert.ok(stubMount.innerHTML.includes('Use Auto'));
  assert.ok(stubMount.innerHTML.includes('step default'));
  assert.ok(stubMount.innerHTML.includes('4 pocket ops repeat'));
});

test('findOpBlockForLine & scanTopLevelBlockParams handle CRLF sources', () => {
  const crlf = '  step "A" {\r\n    pocket { boundary: b1, step_over: 25%, feed: 400 mm/min }\r\n  }\r\n';
  const blk = findOpBlockForLine(crlf, 2);
  assert.ok(blk && blk.opKind === 'pocket');
  const params = scanTopLevelBlockParams(crlf, blk.openIdx, blk.closeIdx);
  assert.deepEqual(params.map((p) => p.key), ['boundary', 'step_over', 'feed']);

  const r = removeParamFromOpLine(crlf, 2, 'step_over');
  assert.equal(r.changed, true);
  assert.equal(r.source, '  step "A" {\r\n    pocket { boundary: b1, feed: 400 mm/min }\r\n  }\r\n');
});

console.log(`All ${passed} Auto-Defaults UI tests passed!`);
