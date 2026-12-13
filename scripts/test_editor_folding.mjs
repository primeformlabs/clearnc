#!/usr/bin/env node
/**
 * Unit tests for ClearNC Studio Code-Block Folding (web/clearnc-folding.js).
 * Zero external dependencies — runs directly under Node.js.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  FoldManager,
  findFoldableRanges,
  buildFoldProjection,
  applyDisplayEdit,
  filterHighlightedHtmlLines,
  formatFoldPlaceholder,
} from '../web/clearnc-folding.js';
import { renderHighlightedClearNC } from '../web/clearnc-highlighter.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');

let passed = 0;
function test(name, fn) {
  fn();
  passed++;
  console.log(`  ok  ${name}`);
}

const SAMPLE_MULTI_SETUP_CNC = [
  'clearnc v1',                                                           // 1
  '// Fake brace in line comment { not a block [',                        // 2
  '/* Multi-line block comment {',                                        // 3
  '   nested { fake [ braces ] }',                                        // 4
  '*/',                                                                   // 5
  'program "SUS304_Valve_Body {Rev A}" {',                                // 6
  '  flavor: mill_3axis',                                                 // 7
  '  material: "SUS304 [170 HB] \\"Annealed\\""',                         // 8
  '}',                                                                    // 9
  '',                                                                     // 10
  'params {',                                                             // 11
  '  slot_w = 12mm',                                                      // 12
  '  slot_d = 8mm',                                                       // 13
  '}',                                                                    // 14
  '',                                                                     // 15
  'tools {',                                                              // 16
  '  tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3 }',              // 17 (single-line)
  '  tool dr5 { type: twist_drill, dia: 5mm }',                           // 18 (single-line)
  '}',                                                                    // 19
  '',                                                                     // 20
  'contour slot_a {',                                                     // 21
  '  rect center: (0mm, 0mm), size: (30mm, slot_w)',                      // 22
  '}',                                                                    // 23
  '',                                                                     // 24
  'setup "Op 1 - Top Slots" (axis: +Z) {',                                // 25
  '  workholding {',                                                      // 26
  '    type: vise',                                                       // 27
  '    grip_z: 6mm',                                                      // 28
  '    stages: [',                                                        // 29
  '      stage_rough,',                                                   // 30
  '      stage_finish',                                                   // 31
  '    ]',                                                                // 32
  '  }',                                                                  // 33
  '  defaults {',                                                         // 34
  '    step_down: 2.0mm',                                                 // 35
  '    step_over: 25%',                                                   // 36
  '  }',                                                                  // 37
  '  step "Rough & Finish 4 Slots" {',                                    // 38
  '    pocket {',                                                         // 39
  '      tool: em8',                                                      // 40
  '      boundary: slot_a',                                               // 41
  '      islands: [boss_a]',                                              // 42 (single-line)
  '      z_top: 0mm',                                                     // 43
  '      z_bottom: -slot_d',                                              // 44
  '    }',                                                                // 45
  '  }',                                                                  // 46
  '}',                                                                    // 47
  '',                                                                     // 48
  'setup "Op 2 - Back Face" (axis: -Z) {',                                // 49
  '  step "Face Back" {',                                                 // 50
  '    face_mill {',                                                      // 51
  '      tool: em8',                                                      // 52
  '    }',                                                                // 53
  '  }',                                                                  // 54
  '}',                                                                    // 55
].join('\n');

console.log('Running ClearNC Editor Folding tests...');

test('findFoldableRanges detects nested {} and [] while ignoring comments, strings & single-line blocks', () => {
  const ranges = findFoldableRanges(SAMPLE_MULTI_SETUP_CNC);
  const byStart = new Map(ranges.map((r) => [r.startLine, r]));

  // Comments & strings must NOT produce ranges
  assert.equal(byStart.has(2), false, 'line comment brace ignored');
  assert.equal(byStart.has(3), false, 'block comment brace ignored');
  assert.equal(byStart.has(4), false, 'block comment nested brace ignored');
  assert.equal(byStart.has(8), false, 'string bracket/escaped quote ignored');

  // Single-line blocks must NOT be foldable
  assert.equal(byStart.has(17), false, 'single-line tool {} not foldable');
  assert.equal(byStart.has(18), false, 'single-line tool {} not foldable');
  assert.equal(byStart.has(42), false, 'single-line islands: [...] not foldable');

  // Exact multi-line blocks & nesting depths
  assert.deepEqual(
    { start: byStart.get(6).startLine, end: byStart.get(6).endLine, kind: byStart.get(6).kind, depth: byStart.get(6).depth },
    { start: 6, end: 9, kind: 'brace', depth: 0 }
  );
  assert.deepEqual(
    { start: byStart.get(11).startLine, end: byStart.get(11).endLine, depth: byStart.get(11).depth },
    { start: 11, end: 14, depth: 0 }
  );
  assert.deepEqual(
    { start: byStart.get(16).startLine, end: byStart.get(16).endLine, depth: byStart.get(16).depth },
    { start: 16, end: 19, depth: 0 }
  );
  assert.deepEqual(
    { start: byStart.get(21).startLine, end: byStart.get(21).endLine, depth: byStart.get(21).depth },
    { start: 21, end: 23, depth: 0 }
  );
  assert.deepEqual(
    { start: byStart.get(25).startLine, end: byStart.get(25).endLine, depth: byStart.get(25).depth },
    { start: 25, end: 47, depth: 0 }
  );
  assert.deepEqual(
    { start: byStart.get(26).startLine, end: byStart.get(26).endLine, depth: byStart.get(26).depth },
    { start: 26, end: 33, depth: 1 }
  );
  assert.deepEqual(
    { start: byStart.get(29).startLine, end: byStart.get(29).endLine, kind: byStart.get(29).kind, depth: byStart.get(29).depth },
    { start: 29, end: 32, kind: 'bracket', depth: 2 }
  );
  assert.deepEqual(
    { start: byStart.get(34).startLine, end: byStart.get(34).endLine, depth: byStart.get(34).depth },
    { start: 34, end: 37, depth: 1 }
  );
  assert.deepEqual(
    { start: byStart.get(38).startLine, end: byStart.get(38).endLine, depth: byStart.get(38).depth },
    { start: 38, end: 46, depth: 1 }
  );
  assert.deepEqual(
    { start: byStart.get(39).startLine, end: byStart.get(39).endLine, depth: byStart.get(39).depth },
    { start: 39, end: 45, depth: 2 }
  );
  assert.deepEqual(
    { start: byStart.get(49).startLine, end: byStart.get(49).endLine, depth: byStart.get(49).depth },
    { start: 49, end: 55, depth: 0 }
  );
});

test('findFoldableRanges handles CRLF and same-line continuation after closing brace', () => {
  const src = 'a {\r\n  x: 1\r\n} b {\r\n  y: 2\r\n}\r\n';
  const ranges = findFoldableRanges(src);
  assert.equal(ranges.length, 2);
  // First block closes on line 3 which also opens `b {` -> must NOT hide line 3!
  assert.equal(ranges[0].startLine, 1);
  assert.equal(ranges[0].endLine, 2);
  assert.equal(ranges[0].includesClose, false);
  assert.equal(formatFoldPlaceholder({ hiddenCount: 1, includesClose: false, closeChar: '}' }), '… 1 line');
  // Second block closes cleanly on line 5
  assert.equal(ranges[1].startLine, 3);
  assert.equal(ranges[1].endLine, 5);
  assert.equal(ranges[1].includesClose, true);
  assert.equal(formatFoldPlaceholder({ hiddenCount: 2, includesClose: true, closeChar: '}' }), '… 2 lines }');
});

test('FoldManager fold/unfold/toggle preserves accurate canonical 1-based line numbers', () => {
  const fm = new FoldManager(SAMPLE_MULTI_SETUP_CNC);
  assert.equal(fm.hasFolds(), false);
  assert.equal(fm.projection.totalLines, 55);
  assert.equal(fm.projection.visibleLines.length, 55);

  // Fold tools { ... } (lines 16..19 -> hides 17, 18, 19)
  assert.equal(fm.fold(16), true);
  assert.equal(fm.hasFolds(), true);
  assert.equal(fm.projection.visibleLines.length, 52);
  assert.equal(fm.projection.isLineHidden(16), false);
  assert.equal(fm.projection.isLineHidden(17), true);
  assert.equal(fm.projection.isLineHidden(19), true);
  assert.equal(fm.projection.isLineHidden(20), false);

  // Canonical line 20 immediately follows line 16 visually!
  const v16 = fm.projection.sourceLineToVisualIndex(16);
  const v20 = fm.projection.sourceLineToVisualIndex(20);
  assert.equal(v16, 15);
  assert.equal(v20, 16);
  assert.equal(fm.projection.visualIndexToSourceLine(v20), 20);
  assert.equal(fm.projection.activeFolds.get(16).hiddenCount, 3);
  assert.equal(formatFoldPlaceholder(fm.projection.activeFolds.get(16)), '… 3 lines }');

  // Fold stages: [ ... ] (lines 29..32 -> hides 30, 31, 32)
  assert.equal(fm.fold(29), true);
  assert.equal(formatFoldPlaceholder(fm.projection.activeFolds.get(29)), '… 3 lines ]');
  assert.equal(fm.projection.visibleLines.length, 49);

  // Canonical offset <-> display offset round-trip on line 43 (after 2 folded blocks)
  const canonOff43 = fm.projection.sourceLineColToOffset(43, 7);
  const dispOff43 = fm.projection.sourceOffsetToDisplayOffset(canonOff43);
  assert.equal(fm.projection.displayOffsetToSourceOffset(dispOff43), canonOff43);

  // Toggle unfolds line 16 cleanly
  assert.equal(fm.toggle(16), true);
  assert.equal(fm.isFolded(16), false);
  assert.equal(fm.isFolded(29), true);
});

test('foldAtLine / unfoldAtLine (Ctrl+Shift+[ / ]) targets innermost block', () => {
  const fm = new FoldManager(SAMPLE_MULTI_SETUP_CNC);

  // Cursor on line 43 (inside pocket L39..45, inside step L38..46, inside setup L25..47)
  const r1 = fm.foldAtLine(43);
  assert.deepEqual(r1, { changed: true, targetLine: 39 });
  assert.equal(fm.isFolded(39), true);
  assert.equal(fm.isFolded(38), false);

  // Pressing fold again on line 39 folds enclosing step (L38)
  const r2 = fm.foldAtLine(39);
  assert.deepEqual(r2, { changed: true, targetLine: 38 });
  assert.equal(fm.isFolded(38), true);

  // Pressing unfold on line 38 unfolds step (L38) while keeping inner pocket (L39) folded!
  const u1 = fm.unfoldAtLine(38);
  assert.deepEqual(u1, { changed: true, targetLine: 38 });
  assert.equal(fm.isFolded(38), false);
  assert.equal(fm.isFolded(39), true);
});

test('foldAll, revealLine (error/G-code/search auto-unfold), and unfoldAll', () => {
  const fm = new FoldManager(SAMPLE_MULTI_SETUP_CNC);
  assert.equal(fm.foldAll(), true);
  assert.equal(fm.projection.isLineHidden(43), true);
  assert.equal(fm.projection.isLineHidden(52), true);

  // Jump to diagnostic/source-map line 43 inside nested setup(25) -> step(38) -> pocket(39)
  assert.equal(fm.revealLine(43), true);
  assert.equal(fm.projection.isLineHidden(43), false);
  assert.ok(fm.projection.sourceLineToVisualIndex(43) >= 0);
  // Enclosing chain unfolded, while unrelated blocks (tools L16, Op 2 L49) remain neatly folded!
  assert.equal(fm.isFolded(25), false);
  assert.equal(fm.isFolded(38), false);
  assert.equal(fm.isFolded(39), false);
  assert.equal(fm.isFolded(16), true);
  assert.equal(fm.isFolded(49), true);

  // Calling revealLine on a folded header line (49) does not unnecessarily unfold it
  assert.equal(fm.revealLine(49), false);
  assert.equal(fm.isFolded(49), true);

  // Calling revealLine on line 52 inside Op 2 unfolds Op 2 (49) -> step (50) -> face_mill (51)
  assert.equal(fm.revealLine(52), true);
  assert.equal(fm.projection.isLineHidden(52), false);

  assert.equal(fm.unfoldAll(), true);
  assert.equal(fm.hasFolds(), false);
  assert.equal(fm.projection.visibleLines.length, 55);
});

test('applyDisplayEdit keeps hidden folded blocks 100% lossless when editing above, on, or below folds', () => {
  const fm = new FoldManager(SAMPLE_MULTI_SETUP_CNC);
  fm.fold(16); // tools 16..19
  fm.fold(25); // setup Op 1 25..47

  // 1. Insert 2 new lines at line 10 (ABOVE both folds)
  const dOff10 = fm.projection.sourceOffsetToDisplayOffset(fm.projection.sourceLineColToOffset(10, 1));
  const d1 =
    fm.projection.displayText.slice(0, dOff10) +
    '// added header note 1\n// added header note 2\n' +
    fm.projection.displayText.slice(dOff10);
  const res1 = fm.applyDisplayEdit(d1, dOff10 + 46, dOff10 + 46);

  // Folded lines shifted cleanly by +2 (16->18, 25->27) and hidden bodies are 100% preserved!
  assert.equal(fm.isFolded(18), true);
  assert.equal(fm.isFolded(27), true);
  assert.ok(res1.source.includes('tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3 }'));
  assert.ok(res1.source.includes('boundary: slot_a'));
  assert.equal(res1.displayChanged, false);

  // 2. Edit a folded header line itself (rename Op 1 -> Op 1A) without losing body or fold
  const headerIdx = fm.projection.displayText.indexOf('Op 1 - Top Slots');
  assert.ok(headerIdx > 0);
  const d2 =
    fm.projection.displayText.slice(0, headerIdx) +
    'Op 1A - Top Slots' +
    fm.projection.displayText.slice(headerIdx + 'Op 1 - Top Slots'.length);
  const res2 = fm.applyDisplayEdit(d2, headerIdx + 17, headerIdx + 17);
  assert.equal(fm.isFolded(27), true);
  assert.ok(res2.source.includes('setup "Op 1A - Top Slots"'));
  assert.ok(res2.source.includes('step "Rough & Finish 4 Slots"'));

  // 3. Delete '{' on folded header line 18 (tools {) -> auto-unfolds without losing lines 19..21!
  const toolsIdx = fm.projection.displayText.indexOf('tools {');
  const d3 =
    fm.projection.displayText.slice(0, toolsIdx + 6) +
    fm.projection.displayText.slice(toolsIdx + 7);
  const res3 = fm.applyDisplayEdit(d3, toolsIdx + 6, toolsIdx + 6);
  assert.equal(fm.isFolded(18), false);
  assert.equal(res3.displayChanged, true);
  assert.ok(res3.source.includes('tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3 }'));
  assert.ok(res3.source.includes('tool dr5 { type: twist_drill, dia: 5mm }'));
});

test('applyDisplayEdit protects folded block when deleting newline right after fold anchor & handles EOF fold Ctrl+A replace', () => {
  const small = [
    'a',        // 1
    'foo {',    // 2
    '  x: 1',   // 3
    '  y: 2',   // 4
    '}',        // 5
    'b',        // 6
  ].join('\n');

  const fm = new FoldManager(small);
  fm.fold(2);
  const fold = fm.projection.activeFolds.get(2);
  const anchor = fold.anchorDisplayOffset;
  assert.equal(fm.projection.displayText, 'a\nfoo {\nb');

  // Delete ONLY the '\n' right at anchor (display offset 7..8) -> joins '}' + 'b', NEVER deletes x:1 / y:2!
  const nextDisp =
    fm.projection.displayText.slice(0, anchor) + fm.projection.displayText.slice(anchor + 1);
  const res = fm.applyDisplayEdit(nextDisp, anchor, anchor);
  assert.ok(res.source.includes('  x: 1'), 'hidden line x:1 preserved');
  assert.ok(res.source.includes('  y: 2'), 'hidden line y:2 preserved');
  assert.ok(res.source.includes('}b'), 'closing brace joined with b');

  // EOF fold: deleting just '{' on the EOF folded header preserves hidden body & auto-unfolds
  const eofSrc = ['clearnc v1', 'setup "Last" {', '  x: 1', '}'].join('\n');
  const fmEofBrace = new FoldManager(eofSrc);
  fmEofBrace.fold(2);
  const braceDel = fmEofBrace.applyDisplayEdit('clearnc v1\nsetup "Last" ', 24, 24);
  assert.equal(fmEofBrace.hasFolds(), false);
  assert.ok(braceDel.source.includes('  x: 1'), 'deleting trailing { on EOF fold keeps hidden body intact');

  // EOF fold + whole-document replace (Ctrl+A + paste sharing `clearnc v1\n` prefix)
  const fm2 = new FoldManager(eofSrc);
  fm2.fold(2);
  assert.equal(fm2.projection.displayText, 'clearnc v1\nsetup "Last" {');
  const rep = fm2.applyDisplayEdit('clearnc v1\n// replaced', 22, 22);
  assert.equal(rep.source, 'clearnc v1\n// replaced');
  assert.equal(fm2.hasFolds(), false);
});

test('filterHighlightedHtmlLines matches visibleLines with true canonical data-line numbers', () => {
  const fm = new FoldManager(SAMPLE_MULTI_SETUP_CNC);
  fm.fold(6);  // program 6..9
  fm.fold(25); // setup Op 1 25..47

  const fullHtml = renderHighlightedClearNC(fm.source, { activeLine: 49 });
  const filteredHtml = filterHighlightedHtmlLines(fullHtml, fm.projection);

  const lineNums = [...filteredHtml.matchAll(/data-line="(\d+)"/g)].map((m) => Number(m[1]));
  assert.deepEqual(lineNums, fm.projection.visibleLines);
  assert.equal(lineNums.includes(7), false, 'folded line 7 omitted from backdrop');
  assert.equal(lineNums.includes(40), false, 'folded line 40 omitted from backdrop');
  assert.equal(lineNums.includes(49), true, 'active line 49 retained in backdrop');
  assert.ok(filteredHtml.includes('class="cnc-line is-active" data-line="49"'));
});

test('Smoke test on real example examples/sensor_bracket_mill3.cnc', () => {
  const realSrc = fs.readFileSync(path.join(repoRoot, 'examples', 'sensor_bracket_mill3.cnc'), 'utf8');
  const fm = new FoldManager(realSrc);
  const ranges = fm.getRanges();
  assert.ok(ranges.length >= 15, `expected >= 15 foldable blocks in sensor_bracket_mill3.cnc, got ${ranges.length}`);

  fm.foldAll();
  assert.ok(fm.projection.visibleLines.length < fm.projection.totalLines / 2);

  // Reveal a deep operation line inside setup 1
  const targetLine = 122;
  assert.equal(fm.projection.isLineHidden(targetLine), true);
  assert.equal(fm.revealLine(targetLine), true);
  assert.equal(fm.projection.isLineHidden(targetLine), false);
  assert.equal(fm.source, realSrc.replace(/\r\n/g, '\n'));

  fm.unfoldAll();
  assert.equal(fm.projection.displayText, fm.source);
});

console.log(`All ${passed} editor folding tests passed!`);
