#!/usr/bin/env node
/**
 * Comprehensive regression test suite for ClearNC Studio Autocomplete, Ctrl+Space,
 * Context Scope Analysis, and Suggestion Acceptance (v0.24.11).
 * Zero external dependencies — runs directly under Node.js.
 */

import assert from 'node:assert/strict';

import { FALLBACK_SCHEMA } from '../web/clearnc-schema.js';
import { extractProgramContext } from '../web/clearnc-highlighter.js';
import {
  analyzeCursorScope,
  getCompletionsAtCaret,
} from '../web/clearnc-context.js';
import {
  ClearNCEditor,
  computeAutocompleteEdit,
} from '../web/clearnc-editor.js';

let passed = 0;
function test(name, fn) {
  fn();
  passed++;
  console.log(`  ok  ${name}`);
}

/**
 * Helper: parse a snippet containing a single `|` caret marker into `{ source, caret }`.
 */
function withCaret(marked) {
  const idx = marked.indexOf('|');
  assert.notEqual(idx, -1, 'Test fixture must contain a | caret marker');
  assert.equal(marked.indexOf('|', idx + 1), -1, 'Test fixture must contain only one | marker');
  return {
    source: marked.slice(0, idx) + marked.slice(idx + 1),
    caret: idx,
  };
}

/**
 * Helper: run `getCompletionsAtCaret` + `computeAutocompleteEdit` for a named item.
 */
function completeAt(marked, pickName, { forceAll = true, forceOpsOnly = false } = {}) {
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll, forceOpsOnly });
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

const BASE_HEADER = [
  'clearnc v1',
  'program "Bracket" {',
  '  flavor: mill_3axis',
  '  units: mm',
  '  material: "6061-T6" (95 HB)',
  '}',
  'params {',
  '  slot_d = 12mm',
  '  part_h = 25mm',
  '}',
  'tools {',
  '  tool rough_12 { type: flat_end_mill, dia: 12mm }',
  '  tool finish_6 { type: flat_end_mill, dia: 6mm }',
  '  tool drill_8 { type: twist_drill, dia: 8mm }',
  '  tool probe_3d { type: touch_probe, dia: 6mm }',
  '}',
  'contour base_slot_rl {',
  '  rect center: (0mm, 0mm), size: (40mm, 18mm)',
  '}',
  'contour boss_a {',
  '  circle center: (0mm, 0mm), dia: 10mm',
  '}',
].join('\n');

function inStep(body) {
  return `${BASE_HEADER}\nsetup "Op 1" (axis: +Z) {\n  step "Machining" {\n    ${body}\n  }\n}`;
}

console.log('Running ClearNC Autocomplete & Prefix-Replacement tests...');

/* =========================================================================
 * 1. OPERATION PARAMETER KEYS (INLINE & MULTI-LINE)
 * ========================================================================= */

test('reported bug: inline pocket { boundary: b, str| } replaces str with strategy: ', () => {
  const marked = inStep('pocket { boundary: base_slot_rl, str| }');
  const { res, edit } = completeAt(marked, 'strategy');
  assert.equal(res.scope.mode, 'key');
  assert.equal(res.scope.prefix, 'str');
  assert.ok(edit.newValue.includes('pocket { boundary: base_slot_rl, strategy:  }'));
  assert.ok(!edit.newValue.includes('strstrategy'), 'must not leave str prefix');
  assert.equal(edit.triggerValues, true);
  // Cursor right after `strategy: ` (before ` }`)
  assert.equal(edit.newValue.slice(edit.selStart - 10, edit.selStart), 'strategy: ');
  assert.equal(edit.newValue.slice(edit.selStart, edit.selStart + 2), ' }');
});

test('inline pocket { str| } right after { replaces str cleanly', () => {
  const marked = inStep('pocket { str| }');
  const { edit } = completeAt(marked, 'strategy');
  assert.ok(edit.newValue.includes('pocket { strategy:  }'));
  assert.ok(!edit.newValue.includes('strstrategy'));
});

test('inline pocket { boundary: b, | } after comma offers keys without eating comma', () => {
  const marked = inStep('pocket { boundary: base_slot_rl, | }');
  const { res, edit } = completeAt(marked, 'step_down');
  assert.equal(res.scope.mode, 'key');
  assert.equal(res.scope.prefix, '');
  assert.ok(edit.newValue.includes('pocket { boundary: base_slot_rl, step_down: 3.0mm }'));
  assert.equal(edit.newValue.slice(edit.selStart, edit.selEnd), '3.0mm');
});

test('inline pocket missing comma: { boundary: b str| } inserts comma and replaces str', () => {
  const marked = inStep('pocket { boundary: base_slot_rl str| }');
  const { res, edit } = completeAt(marked, 'strategy');
  assert.equal(res.scope.mode, 'key');
  assert.equal(res.scope.prefix, 'str');
  assert.equal(res.scope.needsLeadingComma, true);
  assert.ok(edit.newValue.includes('pocket { boundary: base_slot_rl, strategy:  }'));
});

test('inline pocket missing comma after number: { a: 1 str| } inserts comma and replaces str', () => {
  const marked = inStep('pocket { a: 1 str| }');
  const { res, edit } = completeAt(marked, 'strategy');
  assert.equal(res.scope.mode, 'key');
  assert.equal(res.scope.prefix, 'str');
  assert.equal(res.scope.needsLeadingComma, true);
  assert.ok(edit.newValue.includes('pocket { a: 1, strategy:  }'));
});

test('inline pocket missing comma after unit/call: { z_top: 0mm str| } & { entry: helix(...) str| }', () => {
  const m1 = inStep('pocket { z_top: 0mm str| }');
  const r1 = completeAt(m1, 'strategy');
  assert.ok(r1.edit.newValue.includes('pocket { z_top: 0mm, strategy:  }'));

  const m2 = inStep('pocket { entry: helix(dia: 10mm, ramp: 3deg) str| }');
  const r2 = completeAt(m2, 'strategy');
  assert.ok(r2.edit.newValue.includes('pocket { entry: helix(dia: 10mm, ramp: 3deg), strategy:  }'));
});

test('inline pocket mid-line before another field (with & without comma)', () => {
  const withComma = inStep('pocket { str|, boundary: base_slot_rl }');
  const r1 = completeAt(withComma, 'strategy');
  assert.ok(r1.edit.newValue.includes('pocket { strategy: , boundary: base_slot_rl }'));
  assert.ok(!r1.edit.newValue.includes(',,'));

  const withoutComma = inStep('pocket { str| boundary: base_slot_rl }');
  const r2 = completeAt(withoutComma, 'strategy');
  assert.ok(r2.edit.newValue.includes('pocket { strategy: , boundary: base_slot_rl }'));
  // Cursor stays before `,` so next value completion inserts cleanly before `,`
  assert.equal(r2.edit.newValue[r2.edit.selStart], ',');
});

test('multi-line pocket / profile_outside / face_mill / drill key prefixes replace cleanly without commas', () => {
  const mlPocket = inStep('pocket {\n      boundary: base_slot_rl\n      str|\n    }');
  const r1 = completeAt(mlPocket, 'strategy');
  assert.equal(r1.res.scope.needsLeadingComma, false);
  assert.ok(r1.edit.newValue.includes('\n      strategy: \n'));

  const mlProfile = inStep('profile_outside {\n      contour: base_slot_rl\n      comp_|\n    }');
  const r2 = completeAt(mlProfile, 'comp_mode');
  assert.ok(r2.edit.newValue.includes('\n      comp_mode: \n'));

  const mlFace = inStep('face_mill {\n      tool: rough_12\n      pat|\n    }');
  const r3 = completeAt(mlFace, 'pattern');
  assert.ok(r3.edit.newValue.includes('\n      pattern: \n'));

  const mlDrill = inStep('drill {\n      tool: drill_8\n      pec|\n    }');
  const r4 = completeAt(mlDrill, 'peck');
  assert.ok(r4.edit.newValue.includes('\n      peck: '));
});

test('structural blocks (defaults, datum, workholding, tool, safety) inline & multi-line key prefixes', () => {
  const defInline = `${BASE_HEADER}\nsetup "Op 1" {\n  defaults { coolant: flood, str| }\n}`;
  const rDef = completeAt(defInline, 'strategy');
  assert.ok(rDef.edit.newValue.includes('defaults { coolant: flood, strategy:  }'));

  const datInline = `${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G54", x_| }\n}`;
  const rDat = completeAt(datInline, 'x_zero');
  assert.ok(rDat.edit.newValue.includes('datum { work_offset: "G54", x_zero:  }'));

  const datMissingComma = `${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G54" z_z| }\n}`;
  const rDat2 = completeAt(datMissingComma, 'z_zero');
  assert.ok(rDat2.edit.newValue.includes('datum { work_offset: "G54", z_zero:  }'));

  const whInline = `${BASE_HEADER}\nsetup "Op 1" {\n  workholding { type: vise, jaw_| }\n}`;
  const rWh = completeAt(whInline, 'jaw_top_z');
  assert.ok(rWh.edit.newValue.includes('workholding { type: vise, jaw_top_z: -12mm }'));

  const toolInline = `${BASE_HEADER}\ntools {\n  tool em10 { type: flat_end_mill, flu| }\n}`;
  const rTool = completeAt(toolInline, 'flutes');
  assert.ok(rTool.edit.newValue.includes('tool em10 { type: flat_end_mill, flutes: 3 }'));
});

/* =========================================================================
 * 2. PARAMETER VALUES AFTER `:` (ENUMS, CALLS, SYMBOLS, QUOTED, NEGATIVE, UNITS)
 * ========================================================================= */

test('inline & multi-line value prefixes: strategy: ad|, comp_mode: we|, coolant: fl|', () => {
  const m1 = inStep('pocket { boundary: base_slot_rl, strategy: ad| }');
  const r1 = completeAt(m1, 'adaptive');
  assert.equal(r1.res.scope.mode, 'value');
  assert.equal(r1.res.scope.activeKey, 'strategy');
  assert.equal(r1.res.scope.prefix, 'ad');
  assert.ok(r1.edit.newValue.includes('pocket { boundary: base_slot_rl, strategy: adaptive }'));

  const m2 = inStep('pocket { boundary: base_slot_rl, comp_mode: we| }');
  const r2 = completeAt(m2, 'wear');
  assert.ok(r2.edit.newValue.includes('pocket { boundary: base_slot_rl, comp_mode: wear }'));

  const m3 = `${BASE_HEADER}\nsetup "Op 1" {\n  defaults { coolant: fl| }\n}`;
  const r3 = completeAt(m3, 'flood');
  assert.ok(r3.edit.newValue.includes('defaults { coolant: flood }'));
});

test('function-style value prefixes: entry: he|, entry: ra|, lead_in: ar|', () => {
  const m1 = inStep('pocket { boundary: base_slot_rl, entry: he| }');
  const r1 = completeAt(m1, 'helix');
  assert.ok(r1.edit.newValue.includes('entry: helix(dia: 10mm, ramp: 3deg) }'));
  assert.equal(r1.edit.newValue.slice(r1.edit.selStart, r1.edit.selEnd), '10mm');

  const m2 = inStep('pocket { entry: ra| }');
  const r2 = completeAt(m2, 'ramp');
  assert.ok(r2.edit.newValue.includes('entry: ramp(angle: 3deg) }'));
  assert.equal(r2.edit.newValue.slice(r2.edit.selStart, r2.edit.selEnd), '3deg');

  const m3 = inStep('profile_outside { lead_in: ar| }');
  const r3 = completeAt(m3, 'arc');
  assert.ok(r3.edit.newValue.includes('lead_in: arc(rad: 4mm) }'));
  assert.equal(r3.edit.newValue.slice(r3.edit.selStart, r3.edit.selEnd), '4mm');
});

test('symbol value prefixes with underscores & digits: tool: rou|, boundary: base_|', () => {
  const m1 = inStep('pocket { tool: rou| }');
  const r1 = completeAt(m1, 'rough_12');
  assert.ok(r1.edit.newValue.includes('pocket { tool: rough_12 }'));

  const m2 = inStep('pocket { tool: rough_12, boundary: base_| }');
  const r2 = completeAt(m2, 'base_slot_rl');
  assert.ok(r2.edit.newValue.includes('pocket { tool: rough_12, boundary: base_slot_rl }'));
});

test('quoted string value prefixes: unclosed, closed, mid-word, and unquoted', () => {
  // Unclosed quote -> closes quote cleanly
  const m1 = `${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G5| }\n}`;
  const r1 = completeAt(m1, 'G54');
  assert.ok(r1.edit.newValue.includes('datum { work_offset: "G54" }'));
  assert.equal(r1.edit.newValue.slice(r1.edit.selStart - 5, r1.edit.selStart), '"G54"');

  // Already-closed quote -> replaces content & steps past closing quote
  const m2 = `${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G5|" }\n}`;
  const r2 = completeAt(m2, 'G54');
  assert.ok(r2.edit.newValue.includes('datum { work_offset: "G54" }'));
  assert.equal(r2.edit.newValue.slice(r2.edit.selStart - 5, r2.edit.selStart), '"G54"');

  // Mid-word inside closed quotes -> replaces full content without leftover `4`
  const m3 = `${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G5|5" }\n}`;
  const r3 = completeAt(m3, 'G54');
  assert.ok(r3.edit.newValue.includes('datum { work_offset: "G54" }'));
  assert.ok(!r3.edit.newValue.includes('G545'));

  // Unclosed quote before another quoted string on same line -> MUST NOT eat `, note: "`!
  const m4 = `${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G5|, note: "abc" }\n}`;
  const r4 = completeAt(m4, 'G54');
  assert.ok(r4.edit.newValue.includes('datum { work_offset: "G54", note: "abc" }'));

  // Unquoted prefix -> wraps in quotes
  const m5 = `${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: G5| }\n}`;
  const r5 = completeAt(m5, '"G54"');
  assert.ok(r5.edit.newValue.includes('datum { work_offset: "G54" }'));
});

test('negative param refs, negative numbers + units, and spaced units', () => {
  // Negative param preserves leading `-`
  const m1 = inStep('pocket { z_bottom: -slo| }');
  const r1 = completeAt(m1, 'slot_d');
  assert.ok(r1.edit.newValue.includes('pocket { z_bottom: -slot_d }'));

  // Negative number + attached unit
  const m2 = inStep('pocket { boundary: base_slot_rl, z_bottom: -10m| }');
  const r2 = completeAt(m2, 'mm');
  assert.ok(r2.edit.newValue.includes('z_bottom: -10mm }'));

  // Spaced unit prefix
  const m3 = inStep('pocket { boundary: base_slot_rl, speed: 8000 rp| }');
  const r3 = completeAt(m3, 'rpm');
  assert.ok(r3.edit.newValue.includes('speed: 8000 rpm }'));

  // Spaced unit directly after digit inserts clean space
  const m4 = inStep('pocket { speed: 8000| }');
  const r4 = completeAt(m4, 'rpm');
  assert.ok(r4.edit.newValue.includes('speed: 8000 rpm }'));

  // Compound unit mid-word
  const m5 = inStep('pocket { feed: 1800 mm|/min }');
  const r5 = completeAt(m5, 'mm/min');
  assert.ok(r5.edit.newValue.includes('feed: 1800 mm/min }'));
  assert.ok(!r5.edit.newValue.includes('mm/min/min'));
});

test('value without space after colon inserts clean space: strategy:ad| -> strategy: adaptive', () => {
  const m1 = inStep('pocket { strategy:ad| }');
  const r1 = completeAt(m1, 'adaptive');
  assert.ok(r1.edit.newValue.includes('pocket { strategy: adaptive }'));
});

test('call arguments & list items replace prefixes cleanly', () => {
  const m1 = inStep('pocket { entry: helix(dia: 10mm, ra|) }');
  const r1 = completeAt(m1, 'ramp');
  assert.ok(r1.edit.newValue.includes('helix(dia: 10mm, ramp: 3deg)'));

  const m2 = inStep('pocket { entry: helix(dia: 10mm ra|) }');
  const r2 = completeAt(m2, 'ramp');
  assert.ok(r2.edit.newValue.includes('helix(dia: 10mm, ramp: 3deg)'));

  const m3 = inStep('pocket { islands: [boss_a, base_|] }');
  const r3 = completeAt(m3, 'base_slot_rl');
  assert.ok(r3.edit.newValue.includes('islands: [boss_a, base_slot_rl]'));

  const m4 = `${BASE_HEADER}\ntools {\n  referenced: fa|\n}`;
  const r4 = completeAt(m4, 'false');
  assert.ok(r4.edit.newValue.includes('referenced: false'));
});

/* =========================================================================
 * 3. TOP-LEVEL, SETUP-LEVEL, STEP-LEVEL, & DEFAULTS-LEVEL KEYWORDS/SNIPPETS
 * ========================================================================= */

test('top-level, setup-level, and step-level keyword prefixes replace cleanly', () => {
  // Root: set| -> setup
  const rSet = completeAt(`${BASE_HEADER}\nset|`, 'setup');
  assert.ok(rSet.edit.newValue.includes('\nsetup "Op 1'));
  assert.ok(!rSet.edit.newValue.includes('setsetup'));

  // Root: def| -> defaults
  const rDefRoot = completeAt(`${BASE_HEADER}\ndef|`, 'defaults');
  assert.ok(rDefRoot.edit.newValue.includes('\ndefaults {\n'));
  assert.ok(!rDefRoot.edit.newValue.includes('defdefaults'));

  // Setup: work| -> workholding, dat| -> datum, def| -> defaults
  const rWork = completeAt(`${BASE_HEADER}\nsetup "Op 1" {\n  work|\n}`, 'workholding');
  assert.ok(rWork.edit.newValue.includes('\n  workholding {\n'));
  assert.ok(!rWork.edit.newValue.includes('workworkholding'));

  const rDat = completeAt(`${BASE_HEADER}\nsetup "Op 1" {\n  dat|\n}`, 'datum');
  assert.ok(rDat.edit.newValue.includes('\n  datum {\n'));
  assert.ok(!rDat.edit.newValue.includes('datdatum'));

  const rDefSetup = completeAt(`${BASE_HEADER}\nsetup "Op 1" {\n  def|\n}`, 'defaults');
  assert.ok(rDefSetup.edit.newValue.includes('\n  defaults {\n'));
  assert.ok(!rDefSetup.edit.newValue.includes('defdefaults'));

  // Step: def| -> defaults, apply bo| -> apply bolt_circle (no `apply apply`)
  const rDefStep = completeAt(inStep('def|'), 'defaults');
  assert.ok(rDefStep.edit.newValue.includes('    defaults {\n'));

  const rApply = completeAt(inStep('apply bo|'), 'apply bolt_circle');
  assert.ok(rApply.edit.newValue.includes('    apply bolt_circle('));
  assert.ok(!rApply.edit.newValue.includes('apply apply'));

  // Step: poc| -> pocket op item with exact replaceStart/replaceEnd
  const { source, caret } = withCaret(inStep('poc|'));
  const ctx = extractProgramContext(source);
  const resPoc = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
  assert.equal(resPoc.items[0].name, 'pocket');
  assert.equal(resPoc.items[0].kind, 'op');
  assert.equal(source.slice(resPoc.replaceStart, resPoc.replaceEnd), 'poc');

  // Step: prof| -> profile_outside op item
  const { source: srcProf, caret: cProf } = withCaret(inStep('prof|'));
  const resProf = getCompletionsAtCaret(srcProf, cProf, FALLBACK_SCHEMA, extractProgramContext(srcProf), { forceAll: true });
  assert.ok(resProf.items.some((i) => i.name === 'profile_outside'));
  assert.equal(srcProf.slice(resProf.replaceStart, resProf.replaceEnd), 'prof');
});

/* =========================================================================
 * 4. MID-WORD CURSOR & DUPLICATE-COLON PREVENTION
 * ========================================================================= */

test('mid-word cursor replaces entire token without leftover suffix characters', () => {
  // Mid-word key
  const m1 = inStep('pocket { boundary: base_slot_rl, st|r }');
  const r1 = completeAt(m1, 'strategy');
  assert.ok(r1.edit.newValue.includes('pocket { boundary: base_slot_rl, strategy:  }'));
  assert.ok(!r1.edit.newValue.includes('strategy: r'));

  // Mid-word value
  const m2 = inStep('pocket { strategy: ad|aptive }');
  const r2 = completeAt(m2, 'adaptive');
  assert.ok(r2.edit.newValue.includes('pocket { strategy: adaptive }'));
  assert.ok(!r2.edit.newValue.includes('adaptiveaptive'));

  // Mid-word op
  const { source, caret } = withCaret(inStep('po|cket'));
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, extractProgramContext(source), { forceAll: true });
  assert.equal(source.slice(res.replaceStart, res.replaceEnd), 'pocket');

  // Mid-word call name before existing `(...)` does not duplicate parens
  const m4 = inStep('pocket { entry: he|lix(dia: 8mm, ramp: 2deg) }');
  const r4 = completeAt(m4, 'helix');
  assert.ok(r4.edit.newValue.includes('entry: helix(dia: 8mm, ramp: 2deg)'));
  assert.ok(!r4.edit.newValue.includes('))'));

  // Cursor at start of existing key does NOT eat following key
  const { source: s5, caret: c5 } = withCaret(inStep('pocket { |boundary: base_slot_rl }'));
  const r5 = getCompletionsAtCaret(s5, c5, FALLBACK_SCHEMA, extractProgramContext(s5), { forceAll: true });
  assert.equal(r5.replaceStart, c5);
  assert.equal(r5.replaceEnd, c5);
});

test('duplicate colon prevention: str|:, strategy|:, str|: adaptive, str:|', () => {
  // 1. str|: (empty colon before })
  const m1 = inStep('pocket { str|: }');
  const r1 = completeAt(m1, 'strategy');
  assert.ok(r1.edit.newValue.includes('pocket { strategy:  }'));
  assert.ok(!r1.edit.newValue.includes('::'));

  // 2. strategy|: (empty colon)
  const m2 = inStep('pocket { strategy|: }');
  const r2 = completeAt(m2, 'strategy');
  assert.ok(r2.edit.newValue.includes('pocket { strategy:  }'));
  assert.ok(!r2.edit.newValue.includes('::'));

  // 3. st|r: adaptive (colon WITH existing value -> renames key only, preserves value)
  const m3 = inStep('pocket { st|r: adaptive }');
  const r3 = completeAt(m3, 'strategy');
  assert.ok(r3.edit.newValue.includes('pocket { strategy: adaptive }'));
  assert.ok(!r3.edit.newValue.includes('::'));
  assert.equal(r3.edit.triggerValues, false);

  // 4. str:| (caret right AFTER colon on incomplete key)
  const m4 = inStep('pocket { str:| }');
  const r4 = completeAt(m4, 'strategy');
  assert.ok(r4.edit.newValue.includes('pocket { strategy:  }'));
  assert.ok(!r4.edit.newValue.includes('::'));
  assert.ok(!r4.edit.newValue.includes('str:'));
});

/* =========================================================================
 * 5. FULL ClearNCEditor INTEGRATION (KEYBOARD, CLICK, BUTTONS, TAB-STOP, UNDO)
 * ========================================================================= */

/**
 * Minimal DOM harness for ClearNCEditor in pure Node.js (zero external deps).
 */
function createMockEditor(initialSource) {
  function makeClassList() {
    const set = new Set();
    return {
      add(...cs) { cs.forEach((c) => set.add(c)); },
      remove(...cs) { cs.forEach((c) => set.delete(c)); },
      toggle(c, force) {
        if (force === undefined) {
          if (set.has(c)) { set.delete(c); return false; }
          set.add(c); return true;
        }
        if (force) set.add(c); else set.delete(c);
        return Boolean(force);
      },
      contains(c) { return set.has(c); },
    };
  }

  function makeEl(tag = 'div') {
    const listeners = new Map();
    const attrs = new Map();
    const el = {
      tagName: tag.toUpperCase(),
      style: {},
      dataset: {},
      classList: makeClassList(),
      children: [],
      _innerHTML: '',
      textContent: '',
      value: '',
      scrollTop: 0,
      scrollLeft: 0,
      clientWidth: 800,
      clientHeight: 500,
      offsetWidth: 320,
      offsetHeight: 200,
      offsetParent: {},
      selectionStart: 0,
      selectionEnd: 0,
      focused: false,
      hidden: false,
      disabled: false,
      get innerHTML() { return this._innerHTML; },
      set innerHTML(v) { this._innerHTML = String(v ?? ''); },
      setAttribute(k, v) { attrs.set(k, String(v)); },
      getAttribute(k) { return attrs.get(k) ?? null; },
      addEventListener(type, fn) {
        if (!listeners.has(type)) listeners.set(type, []);
        listeners.get(type).push(fn);
      },
      dispatch(type, evt = {}) {
        const event = {
          type,
          preventDefault() { this.defaultPrevented = true; },
          stopPropagation() { this.propagationStopped = true; },
          defaultPrevented: false,
          propagationStopped: false,
          target: evt.target || el,
          ...evt,
        };
        for (const fn of listeners.get(type) || []) fn(event);
        return event;
      },
      focus() { this.focused = true; },
      select() { this.selectionStart = 0; this.selectionEnd = this.value.length; },
      setSelectionRange(s, e) { this.selectionStart = s; this.selectionEnd = e; },
      appendChild(child) { this.children.push(child); return child; },
      remove() {},
      getBoundingClientRect() { return { left: 0, top: 0, width: 162, height: 21 }; },
      closest() { return null; },
      querySelector() { return null; },
      scrollIntoView() {},
    };
    return el;
  }

  const els = {
    '.editor-find-bar': makeEl('div'),
    '.ef-toggle-replace': makeEl('button'),
    '.ef-find-input': makeEl('input'),
    '.ef-case-btn': makeEl('button'),
    '.ef-count': makeEl('span'),
    '.ef-prev-btn': makeEl('button'),
    '.ef-next-btn': makeEl('button'),
    '.ef-close-btn': makeEl('button'),
    '.ef-replace-input': makeEl('input'),
    '.ef-replace-btn': makeEl('button'),
    '.ef-replace-all-btn': makeEl('button'),
    '.editor-goto-bar': makeEl('div'),
    '.eg-input': makeEl('input'),
    '.eg-hint': makeEl('span'),
    '.eg-go-btn': makeEl('button'),
    '.eg-close-btn': makeEl('button'),
    '.editor-gutter': makeEl('div'),
    '.editor-viewport': makeEl('div'),
    '.editor-highlight': makeEl('div'),
    '.editor-find-layer': makeEl('div'),
    '.editor-fold-layer': makeEl('div'),
    '.editor-textarea': makeEl('textarea'),
    '.def-hover-underline': makeEl('div'),
    '.def-peek-tooltip': makeEl('div'),
    '.ac-popup': makeEl('div'),
    '.ac-header-title': makeEl('span'),
    '.ac-list': makeEl('div'),
    '.param-hint-bar': makeEl('div'),
    '.ph-step': makeEl('span'),
    '.ph-op': makeEl('span'),
    '.ph-name': makeEl('span'),
    '.ph-unit': makeEl('span'),
    '.ph-req': makeEl('span'),
    '.ph-desc': makeEl('div'),
    '.ph-chips': makeEl('div'),
    '.sb-cursor': makeEl('span'),
    '.sb-lines': makeEl('span'),
    '.sb-scope': makeEl('span'),
    '.sb-defaults-toggle': makeEl('button'),
    '.sb-tabmode': makeEl('span'),
    '.sb-tip': makeEl('span'),
    '.fold-all-btn': makeEl('button'),
    '.ctx-help-btn': makeEl('button'),
    '.insert-op-btn': makeEl('button'),
  };

  const hostEl = makeEl('div');
  hostEl.querySelector = (sel) => els[sel] || null;

  globalThis.document = {
    createElement: (tag) => makeEl(tag),
  };
  globalThis.window = {
    addEventListener() {},
  };
  globalThis.requestAnimationFrame = (fn) => fn();

  const editor = new ClearNCEditor(hostEl, { schema: FALLBACK_SCHEMA });
  if (initialSource !== undefined) {
    editor.setValue(initialSource, { silent: true });
  }
  return { editor, els };
}

function setMarkedValue(editor, marked) {
  const { source, caret } = withCaret(marked);
  editor.setValue(source, { silent: true });
  editor.textareaEl.setSelectionRange(caret, caret);
  editor._updateCursorMetrics();
  return { source, caret };
}

test('ClearNCEditor keyboard Ctrl+Space + Enter chains key -> value without prefix duplication, and Ctrl+Z undoes cleanly', () => {
  const { editor } = createMockEditor();
  const initial = inStep('pocket { boundary: base_slot_rl, str| }');
  const { source: origSrc, caret: origCaret } = setMarkedValue(editor, initial);

  // Press Ctrl+Space
  editor.textareaEl.dispatch('keydown', { ctrlKey: true, code: 'Space', key: ' ' });
  assert.equal(editor.acVisible, true, 'autocomplete popup should open');
  assert.equal(editor.acItems[0].name, 'strategy');

  // Press Enter to accept `strategy`
  editor.textareaEl.dispatch('keydown', { key: 'Enter' });
  assert.ok(editor.getValue().includes('pocket { boundary: base_slot_rl, strategy:  }'));
  assert.ok(!editor.getValue().includes('strstrategy'));
  // Value menu auto-opened because strategy has triggerValues=true!
  assert.equal(editor.acVisible, true, 'value popup should auto-open after strategy: ');
  const adIdx = editor.acItems.findIndex((it) => it.name === 'adaptive');
  assert.ok(adIdx >= 0, 'adaptive should be listed in strategy choices');

  // Select adaptive via ArrowDown + Tab
  for (let k = 0; k < adIdx; k++) {
    editor.textareaEl.dispatch('keydown', { key: 'ArrowDown' });
  }
  editor.textareaEl.dispatch('keydown', { key: 'Tab' });
  assert.ok(editor.getValue().includes('pocket { boundary: base_slot_rl, strategy: adaptive }'));
  assert.equal(editor.acVisible, false);

  // Undo twice -> restores `strategy: `, then restores original `str` and cursor!
  editor.textareaEl.dispatch('keydown', { ctrlKey: true, key: 'z' });
  assert.ok(editor.getValue().includes('pocket { boundary: base_slot_rl, strategy:  }'));

  editor.textareaEl.dispatch('keydown', { ctrlKey: true, key: 'z' });
  assert.equal(editor.getValue(), origSrc);
  assert.equal(editor.textareaEl.selectionStart, origCaret);

  // Redo restores `strategy: `
  editor.textareaEl.dispatch('keydown', { ctrlKey: true, key: 'y' });
  assert.ok(editor.getValue().includes('pocket { boundary: base_slot_rl, strategy:  }'));
});

test('ClearNCEditor mouse click acceptance replaces prefix and never double-accepts when triggerValues re-opens popup', () => {
  const { editor } = createMockEditor();
  setMarkedValue(editor, inStep('pocket { boundary: base_slot_rl, str| }'));

  editor.textareaEl.dispatch('keydown', { ctrlKey: true, code: 'Space', key: ' ' });
  assert.equal(editor.acVisible, true);
  assert.equal(editor.acItems[0].name, 'strategy');

  // Simulate real mouse interaction: mousedown followed immediately by click on item 0
  const fakeItemTarget = {
    closest: (sel) => (sel === '.ac-item' ? { dataset: { index: '0' } } : null),
  };
  const mdEvt = editor.acListEl.dispatch('mousedown', { target: fakeItemTarget });
  assert.equal(mdEvt.defaultPrevented, true, 'mousedown must preventDefault to keep textarea focus');
  assert.ok(editor.getValue().includes('pocket { boundary: base_slot_rl, strategy:  }'));
  assert.equal(editor.acVisible, true, 'value popup reopened for strategy');

  // Subsequent click from the same mouse gesture must NOT accidentally accept the first value item (`auto`)!
  editor.acListEl.dispatch('click', { target: fakeItemTarget });
  assert.ok(
    editor.getValue().includes('pocket { boundary: base_slot_rl, strategy:  }'),
    'click right after mousedown must not double-accept'
  );
  assert.ok(!editor.getValue().includes('strategy: auto'));
});

test('ClearNCEditor Context Help button & + Insert Op button respect already-typed prefixes', () => {
  const { editor } = createMockEditor();

  // Context Help button on inline `str`
  setMarkedValue(editor, inStep('pocket { boundary: base_slot_rl, str| }'));
  editor.ctxHelpBtn.dispatch('mousedown');
  assert.equal(editor.acVisible, true);
  assert.equal(editor.acItems[0].name, 'strategy');
  editor.textareaEl.dispatch('keydown', { key: 'Enter' });
  assert.ok(editor.getValue().includes('pocket { boundary: base_slot_rl, strategy:  }'));

  // + Insert Op button on partial op `poc|`
  setMarkedValue(editor, inStep('poc|'));
  editor.insertOpBtn.dispatch('mousedown');
  assert.equal(editor.acVisible, true);
  assert.equal(editor.acItems[0].name, 'pocket');
  editor.textareaEl.dispatch('keydown', { key: 'Enter' });
  assert.ok(editor.getValue().includes('    pocket {\n'));
  assert.ok(!editor.getValue().includes('pocpocket'), 'must replace poc prefix when expanding op');
});

test('ClearNCEditor active Tab-Stop selection + Ctrl+Space replaces selected value cleanly', () => {
  const { editor } = createMockEditor();
  setMarkedValue(editor, inStep('poc|'));

  // Expand pocket -> enters tabSession with `tool` default (`rough_12`) selected!
  editor.textareaEl.dispatch('keydown', { ctrlKey: true, code: 'Space', key: ' ' });
  editor.textareaEl.dispatch('keydown', { key: 'Enter' });
  assert.ok(editor.tabSession, 'tabSession should be active after op expansion');
  const stop0 = editor.tabSession.stops[0];
  assert.equal(editor.getValue().slice(stop0.start, stop0.end), 'rough_12');
  assert.equal(editor.textareaEl.selectionStart, stop0.start);
  assert.equal(editor.textareaEl.selectionEnd, stop0.end);

  // Press Ctrl+Space while `rough_12` is selected -> pick `finish_6`
  editor.textareaEl.dispatch('keydown', { ctrlKey: true, code: 'Space', key: ' ' });
  assert.equal(editor.acVisible, true);
  const finIdx = editor.acItems.findIndex((it) => it.name === 'finish_6');
  assert.ok(finIdx >= 0, 'finish_6 should be offered');
  editor.acIndex = finIdx;
  editor.textareaEl.dispatch('keydown', { key: 'Enter' });

  assert.ok(editor.getValue().includes('tool:'), 'tool line preserved');
  assert.ok(editor.getValue().includes('finish_6'), 'finish_6 inserted');
  assert.ok(!editor.getValue().includes('finish_6rough_12'), 'must replace selected rough_12, not prepend!');
  assert.ok(editor.tabSession, 'tabSession remains active with updated offsets');
});

test('ClearNCEditor auto-triggered popup during typing replaces prefix cleanly', () => {
  const { editor } = createMockEditor();
  const { source: baseSrc, caret } = withCaret(inStep('pocket { boundary: base_slot_rl, | }'));
  editor.setValue(baseSrc, { silent: true });
  editor.textareaEl.setSelectionRange(caret, caret);

  // Simulate user typing "str"
  const typed = baseSrc.slice(0, caret) + 'str' + baseSrc.slice(caret);
  editor.textareaEl.value = typed;
  editor.textareaEl.setSelectionRange(caret + 3, caret + 3);
  editor.textareaEl.dispatch('input');

  assert.equal(editor.acVisible, true, 'auto-trigger should open on 3-char prefix `str`');
  assert.equal(editor.acItems[0].name, 'strategy');
  editor.textareaEl.dispatch('keydown', { key: 'Enter' });
  assert.ok(editor.getValue().includes('pocket { boundary: base_slot_rl, strategy:  }'));
  assert.ok(!editor.getValue().includes('strstrategy'));
});

test('ClearNCEditor ArrowLeft hides open popup to prevent stale replacement offsets', () => {
  const { editor } = createMockEditor();
  setMarkedValue(editor, inStep('pocket { boundary: base_slot_rl, str| }'));

  editor.textareaEl.dispatch('keydown', { ctrlKey: true, code: 'Space', key: ' ' });
  assert.equal(editor.acVisible, true);

  editor.textareaEl.setSelectionRange(editor.textareaEl.selectionStart - 1, editor.textareaEl.selectionStart - 1);
  editor.textareaEl.dispatch('keyup', { key: 'ArrowLeft' });
  assert.equal(editor.acVisible, false, 'ArrowLeft must dismiss popup so offsets cannot go stale');
});

test('ClearNCEditor folded earlier block + inline autocomplete later in file uses canonical offsets', () => {
  const { editor } = createMockEditor();
  setMarkedValue(editor, inStep('pocket { boundary: base_slot_rl, str| }'));

  // Fold the `tools { ... }` block (line 11)
  const toolsLine = editor.getValue().split('\n').findIndex((l) => l.startsWith('tools {')) + 1;
  assert.equal(editor.foldLine(toolsLine), true, 'should fold tools block');
  assert.equal(editor.folding.hasFolds(), true);

  // Trigger Ctrl+Space + Enter on `str` inside the unfolded pocket line
  editor.textareaEl.dispatch('keydown', { ctrlKey: true, code: 'Space', key: ' ' });
  assert.equal(editor.acVisible, true);
  assert.equal(editor.acItems[0].name, 'strategy');
  editor.textareaEl.dispatch('keydown', { key: 'Enter' });

  assert.ok(editor.getValue().includes('pocket { boundary: base_slot_rl, strategy:  }'));
  assert.ok(!editor.getValue().includes('strstrategy'));
  assert.ok(editor.getValue().includes('tool rough_12'), 'folded tools block intact');
});

/* =========================================================================
 * DATUM X_ZERO / Y_ZERO / CORNER / PRE_MACHINED AUTOCOMPLETE (v0.27.4)
 * ========================================================================= */

test('datum x_zero suggests stock_left/stock_right/part_left/part_right and excludes Y edges', () => {
  const marked = `${BASE_HEADER}\nsetup "Op 1" (axis: +Z) {\n  datum { work_offset: "G54", x_zero: | }\n}`;
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
  const names = res.items.map((it) => it.name);
  for (const expected of ['stock_center', 'stock_left', 'stock_right', 'part_left', 'part_right', 'part_center', 'center', 'datum_bore']) {
    assert.ok(names.includes(expected), `x_zero should suggest ${expected}, got [${names.join(', ')}]`);
  }
  assert.ok(!names.includes('part_front'), 'x_zero must not suggest Y-axis part_front');
  assert.ok(!names.includes('stock_rear'), 'x_zero must not suggest Y-axis stock_rear');

  const rPartLeft = completeAt(`${BASE_HEADER}\nsetup "Op 1" (axis: +Z) {\n  datum { work_offset: "G54", x_zero: part_l| }\n}`, 'part_left');
  assert.ok(rPartLeft.edit.newValue.includes('x_zero: part_left }'));
});

test('datum y_zero suggests stock_front/stock_rear/part_front/part_rear and excludes X edges', () => {
  const marked = `${BASE_HEADER}\nsetup "Op 1" (axis: +Z) {\n  datum { work_offset: "G54", y_zero: | }\n}`;
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
  const names = res.items.map((it) => it.name);
  for (const expected of ['stock_center', 'stock_front', 'stock_rear', 'part_front', 'part_rear', 'part_center', 'center', 'datum_bore']) {
    assert.ok(names.includes(expected), `y_zero should suggest ${expected}, got [${names.join(', ')}]`);
  }
  assert.ok(!names.includes('part_left'), 'y_zero must not suggest X-axis part_left');
  assert.ok(!names.includes('stock_right'), 'y_zero must not suggest X-axis stock_right');

  const rPartFront = completeAt(`${BASE_HEADER}\nsetup "Op 1" (axis: +Z) {\n  datum { work_offset: "G54", y_zero: part_f| }\n}`, 'part_front');
  assert.ok(rPartFront.edit.newValue.includes('y_zero: part_front }'));
});

test('mill_turn x_zero includes op1_front_face and y_zero includes shaft_centerline', () => {
  const mtBase = 'clearnc v1\nprogram "MT" {\n  flavor: mill_turn\n  units: mm\n  material: "4140"\n}\n';
  const rx = withCaret(`${mtBase}setup "Op 1" {\n  datum { work_offset: "G54", x_zero: | }\n}`);
  const xNames = getCompletionsAtCaret(rx.source, rx.caret, FALLBACK_SCHEMA, extractProgramContext(rx.source), { forceAll: true }).items.map((i) => i.name);
  assert.ok(xNames.includes('op1_front_face'), `mill_turn x_zero should include op1_front_face, got [${xNames.join(', ')}]`);

  const ry = withCaret(`${mtBase}setup "Op 1" {\n  datum { work_offset: "G54", y_zero: | }\n}`);
  const yNames = getCompletionsAtCaret(ry.source, ry.caret, FALLBACK_SCHEMA, extractProgramContext(ry.source), { forceAll: true }).items.map((i) => i.name);
  assert.ok(yNames.includes('shaft_centerline'), `mill_turn y_zero should include shaft_centerline, got [${yNames.join(', ')}]`);
});

test('datum corner key + value completions and stock/datum pre_machined list face completions', () => {
  // Key completions in datum and stock
  const rCornerKey = completeAt(`${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G54", cor| }\n}`, 'corner');
  assert.ok(rCornerKey.edit.newValue.includes('corner:  }'));

  const rCornerVal = completeAt(`${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G54", corner: fr| }\n}`, 'front_left');
  assert.ok(rCornerVal.edit.newValue.includes('corner: front_left }'));

  const rStockPmKey = completeAt(`${BASE_HEADER}\nstock { form: block, size: (120mm, 80mm, 25mm), pre_| }`, 'pre_machined');
  assert.ok(rStockPmKey.edit.newValue.includes('pre_machined:  }'));

  const rDatumPmKey = completeAt(`${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G54", pre_| }\n}`, 'pre_machined');
  assert.ok(rDatumPmKey.edit.newValue.includes('pre_machined:  }'));

  // Value completions for stock.pre_machined
  const pmVal = withCaret(`${BASE_HEADER}\nstock { form: block, pre_machined: | }`);
  const pmNames = getCompletionsAtCaret(pmVal.source, pmVal.caret, FALLBACK_SCHEMA, extractProgramContext(pmVal.source), { forceAll: true }).items.map((i) => i.name);
  assert.ok(pmNames.includes('all'), 'pre_machined should suggest all');
  assert.ok(pmNames.includes('[left, front]'), 'pre_machined should suggest [left, front]');

  // Inside list brackets: pre_machined: [|] suggests all 6 faces
  const listEmpty = withCaret(`${BASE_HEADER}\nstock { form: block, pre_machined: [|] }`);
  const listEmptyNames = getCompletionsAtCaret(listEmpty.source, listEmpty.caret, FALLBACK_SCHEMA, extractProgramContext(listEmpty.source), { forceAll: true }).items.map((i) => i.name);
  assert.deepEqual(listEmptyNames, ['left', 'right', 'front', 'rear', 'top', 'bottom']);

  // Inside list brackets with already-entered faces excluded: pre_machined: [left, front, |]
  const listPartial = withCaret(`${BASE_HEADER}\nstock { form: block, pre_machined: [left, front, |] }`);
  const listPartialNames = getCompletionsAtCaret(listPartial.source, listPartial.caret, FALLBACK_SCHEMA, extractProgramContext(listPartial.source), { forceAll: true }).items.map((i) => i.name);
  assert.deepEqual(listPartialNames, ['right', 'rear', 'top', 'bottom']);

  // Datum-level pre_machined list also excludes entered faces
  const datumList = withCaret(`${BASE_HEADER}\nsetup "Op 1" {\n  datum { work_offset: "G54", pre_machined: [back, |] }\n}`);
  const datumListNames = getCompletionsAtCaret(datumList.source, datumList.caret, FALLBACK_SCHEMA, extractProgramContext(datumList.source), { forceAll: true }).items.map((i) => i.name);
  assert.ok(!datumListNames.includes('rear'), 'back alias should exclude rear');
  assert.ok(datumListNames.includes('left') && datumListNames.includes('front'));
});

console.log(`\nAll ${passed} autocomplete & prefix-replacement tests passed!`);
