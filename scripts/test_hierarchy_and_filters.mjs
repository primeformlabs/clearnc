#!/usr/bin/env node
/**
 * Unit tests for ClearNC Studio v0.24.10 Issues #68 & #69:
 * - 4-level collapsible hierarchy builder (`Setup -> [Stage] -> Step -> Operation`)
 * - Single-stage Stage omission vs. multi-stage Stage rendering
 * - Clickable Process Health `Opt`/`Warn`/`Risk` filter toggle & empty-group hiding
 * - Diagnostics Setup ordering, Risk Tier separation (`error`/`high`/`advisory`) & empty-Setup hiding
 * - Stray prior-step tool-badge leak prevention on transition moves
 * - `Inspect Grip ↗` CTA selection on `CNC-SIM06` / `location.kind === 'vise_grip'`
 * - Visualize Setup Switcher & HUD canonical `Setup N` / `Step N.M` formatting
 */

import assert from 'node:assert/strict';
import {
  stripRedundantSetupPrefix,
  formatSetupHeaderTitle,
  formatSetupBadge,
  formatStageLabel,
  formatStepCode,
  formatOpCode,
  extractStageInfo,
  normalizeHealthStatus,
  toggleFilterSet,
  getOperationStatusReason,
  groupByMachiningHierarchy,
  filterHierarchyAndPruneEmpty,
  collectStepTools,
  classifyDiagnosticTier,
  isViseGripDiagnostic,
  getDiagnosticActionLabel,
  sortDiagnosticsBySetup,
  normalizeVizHudStepText,
  formatVizSetupButton,
} from '../web/clearnc-hierarchy.js';

let passed = 0;
function test(name, fn) {
  try {
    fn();
    passed++;
    console.log(`  PASS  ${name}`);
  } catch (err) {
    console.error(`  FAIL  ${name}`);
    console.error(err);
    process.exitCode = 1;
  }
}

console.log('Running ClearNC Hierarchy, Filters & Diagnostics Unit Tests (#68, #69)...');

test('1. Single-stage 4-level hierarchy omits Stage level & fixes colliding S2 labels', () => {
  const ops = [
    {
      setup_index: 2,
      setup_title: 'Op 2 - Flipped Back Face',
      step_index: 2,
      step_title: 'Break bottom outer edge',
      op_index: 1,
      op_kind: 'edge_break',
      tool_name: 'chamfer_10',
      est_cycle_s: 14,
      overall_status: 'optimal',
      summary_note: 'All parameters inside optimal window',
    },
    {
      setup_index: 1,
      setup_title: 'Op 1 - Datum A Top',
      step_index: 2,
      step_title: 'Mill 4x Base A thru-slots',
      op_index: 2,
      op_kind: 'profile_inside',
      tool_name: 'slot_8',
      est_cycle_s: 28,
      overall_status: 'caution',
      status_reason: 'High chip load 0.14mm/tooth in SUS304',
      summary_note: 'Feed above optimal window',
    },
    {
      setup_index: 1,
      setup_title: 'Op 1 - Datum A Top',
      step_index: 2,
      step_title: 'Mill 4x Base A thru-slots',
      op_index: 1,
      op_kind: 'pocket',
      tool_name: 'slot_8',
      est_cycle_s: 42,
      overall_status: 'optimal',
      summary_note: 'All parameters inside optimal window',
    },
  ];

  const meta = new Map([
    [1, { index: 1, title: 'Op 1 - Datum A Top', workOffset: 'G54', orientation: '+Z' }],
    [2, { index: 2, title: 'Op 2 - Flipped Back Face', workOffset: 'G55', orientation: '-Z' }],
  ]);

  const tree = groupByMachiningHierarchy(ops, { setupMetaByIndex: meta });
  assert.equal(tree.setups.length, 2);
  assert.equal(tree.setups[0].setupIndex, 1);
  assert.equal(tree.setups[0].hasStages, false, 'Single-stage Setup 1 must omit Stage level');
  assert.equal(tree.setups[0].headerLabel, 'Setup 1 · Datum A Top');
  assert.equal(tree.setups[0].workOffset, 'G54');
  assert.equal(tree.setups[0].orientation, '+Z');

  const su1Steps = tree.setups[0].stages[0].steps;
  assert.equal(su1Steps.length, 1);
  assert.equal(su1Steps[0].stepCode, 'Step 1.2');
  assert.deepEqual(
    su1Steps[0].ops.map((o) => o.opCode),
    ['1.2.1', '1.2.2']
  );
  assert.equal(su1Steps[0].ops[0]._statusReason, '');
  assert.equal(su1Steps[0].ops[1]._statusReason, 'High chip load 0.14mm/tooth in SUS304');
  assert.equal(su1Steps[0].stats.cycleS, 70);
  assert.equal(su1Steps[0].stats.optimalCount, 1);
  assert.equal(su1Steps[0].stats.cautionCount, 1);

  assert.equal(tree.setups[1].setupIndex, 2);
  assert.equal(tree.setups[1].hasStages, false, 'Single-stage Setup 2 must omit Stage level');
  assert.equal(tree.setups[1].stages[0].steps[0].stepCode, 'Step 2.2');
  assert.equal(tree.setups[1].stages[0].steps[0].ops[0].opCode, '2.2.1');
});

test('2. Multi-stage hierarchy renders Stage 1A / Stage 1B (explicit stage_name & bracketed titles)', () => {
  const ops = [
    {
      setup_index: 1,
      setup_title: 'Op 1 - 2-Stage Strap Clamps',
      stage_name: '1A',
      step_index: 1,
      step_title: 'Face Datum A',
      op_index: 1,
      op_kind: 'face_mill',
      tool_name: 'face_63',
      est_cycle_s: 120,
      overall_status: 'optimal',
    },
    {
      setup_index: 1,
      setup_title: 'Op 1 - 2-Stage Strap Clamps',
      stage_name: '1B',
      step_index: 9,
      step_title: '[1B - remainder] Face Datum A',
      op_index: 1,
      op_kind: 'face_mill',
      tool_name: 'face_63',
      est_cycle_s: 60,
      overall_status: 'caution',
      status_reason: 'Shallow skim 0.05mm in SUS304',
    },
    {
      setup_index: 2,
      setup_title: 'Op 2 - Opposite Face',
      step_index: 1,
      step_title: '[2A End Clamps 50mm - partial] Deck off 2.5mm',
      op_index: 1,
      op_kind: 'face_mill',
      tool_name: 'face_63',
      est_cycle_s: 90,
      overall_status: 'optimal',
    },
    {
      setup_index: 3,
      setup_title: 'Op 3 - Single Stage Vise',
      step_index: 1,
      step_title: 'Drill cross holes',
      op_index: 1,
      op_kind: 'drill',
      tool_name: 'drill_65',
      est_cycle_s: 25,
      overall_status: 'optimal',
    },
  ];

  const tree = groupByMachiningHierarchy(ops);
  assert.equal(tree.setups[0].hasStages, true);
  assert.deepEqual(
    tree.setups[0].stages.map((s) => s.label),
    ['Stage 1A', 'Stage 1B']
  );
  assert.equal(tree.setups[0].stages[1].steps[0].title, 'Face Datum A');
  assert.equal(tree.setups[0].stages[1].steps[0].stageQualifier, 'remainder');

  assert.equal(tree.setups[1].hasStages, true);
  assert.equal(tree.setups[1].stages[0].label, 'Stage 2A End Clamps 50mm');
  assert.equal(tree.setups[1].stages[0].steps[0].title, 'Deck off 2.5mm');
  assert.equal(tree.setups[1].stages[0].steps[0].stageQualifier, 'partial');

  assert.equal(tree.setups[2].hasStages, false, 'Single-stage Setup 3 must omit Stage level');
  assert.equal(tree.setups[2].stages[0].label, null);
});

test('3. Clickable Opt/Warn/Risk toggle filtering hides all empty Setups, Stages, and Steps', () => {
  const ops = [
    { setup_index: 1, stage_name: '1A', step_index: 1, step_title: 'Face', op_index: 1, op_kind: 'face_mill', tool_name: 'face_63', est_cycle_s: 30, overall_status: 'optimal' },
    { setup_index: 1, stage_name: '1B', step_index: 2, step_title: 'Slot', op_index: 1, op_kind: 'pocket', tool_name: 'slot_8', est_cycle_s: 50, overall_status: 'caution', status_reason: 'Deflection 29µm' },
    { setup_index: 2, step_index: 1, step_title: 'Drill', op_index: 1, op_kind: 'drill', tool_name: 'drill_5', est_cycle_s: 20, overall_status: 'optimal' },
    { setup_index: 3, step_index: 4, step_title: 'Deep pocket', op_index: 1, op_kind: 'pocket', tool_name: 'em_6', est_cycle_s: 45, overall_status: 'risk', status_reason: 'Spindle load 96%' },
  ];

  const fullTree = groupByMachiningHierarchy(ops);

  // Toggle Warn ON
  let active = toggleFilterSet(new Set(), 'caution');
  assert.deepEqual(Array.from(active), ['caution']);

  const warnTree = filterHierarchyAndPruneEmpty(fullTree, (op) =>
    active.has(normalizeHealthStatus(op.overall_status))
  );
  // Setup 2 (only optimal) and Setup 3 (only risk) must be hidden; Stage 1A (only optimal) must be hidden!
  assert.equal(warnTree.setups.length, 1);
  assert.equal(warnTree.setups[0].setupIndex, 1);
  assert.equal(warnTree.setups[0].stages.length, 1);
  assert.equal(warnTree.setups[0].stages[0].label, 'Stage 1B');
  assert.equal(warnTree.setups[0].stages[0].steps.length, 1);
  assert.equal(warnTree.setups[0].stages[0].steps[0].stepCode, 'Step 1.2');
  assert.equal(warnTree.stats.totalOps, 1);
  assert.equal(warnTree.stats.cycleS, 50);

  // Multi-select: Warn + Risk
  active = toggleFilterSet(active, 'risk');
  assert.deepEqual(Array.from(active).sort(), ['caution', 'risk']);
  const warnRiskTree = filterHierarchyAndPruneEmpty(fullTree, (op) =>
    active.has(normalizeHealthStatus(op.overall_status))
  );
  assert.deepEqual(
    warnRiskTree.setups.map((s) => s.setupIndex),
    [1, 3],
    'Setup 2 with 0 Warn/Risk ops must be hidden'
  );
  assert.equal(warnRiskTree.stats.totalOps, 2);

  // Toggle off Risk, then toggle off Warn -> resets to All
  active = toggleFilterSet(active, 'risk');
  active = toggleFilterSet(active, 'caution');
  assert.equal(active.size, 0);
});

test('4. Diagnostics Setup ordering (Global -> Setup 1..4), Risk Tiers & empty-Setup filtering', () => {
  const setupsMeta = [
    { index: 1, title: 'Op 1 - Base A', workOffset: 'G54', orientation: '+Z' },
    { index: 2, title: 'Op 2 - Side B', workOffset: 'G55', orientation: '+X' },
    { index: 3, title: 'Op 3 - Back C', workOffset: 'G56', orientation: '-Z' },
    { index: 4, title: 'Op 4 - Final D', workOffset: 'G57', orientation: '-X' },
  ];

  // Deliberately out of order (Setup 3 -> Setup 1 -> Global -> Setup 4 -> Setup 2)
  const diags = [
    {
      code: 'CNC-M15',
      severity: 'warning',
      risk_tier: 'advisory',
      setup_index: 3,
      step_index: 2,
      setup: 'Op 3 - Back C',
      step: 'Finish pocket',
      message: 'Tight stock allowance',
      span: { line: 210, column: 1 },
    },
    {
      code: 'CNC-SIM06',
      severity: 'warning',
      risk_tier: 'high',
      setup_index: 2,
      setup: 'Op 2 - Side B',
      message: 'Front (-Y) vise jaw only touches ~4.2mm of the 27.2mm jaw height on solid stock (15% grip)',
      location: { kind: 'vise_grip', setup_index: 2, x: 0, y: -25, z: -12 },
      span: { line: 120, column: 1 },
    },
    {
      code: 'CNC-M01',
      severity: 'error',
      setup_index: 4,
      step_index: 1,
      setup: 'Op 4 - Final D',
      message: 'Tool missing',
      span: { line: 300, column: 1 },
    },
    {
      code: 'CNC-M14',
      severity: 'warning',
      setup: 'Op 1 - Base A',
      step: 'Face top',
      message: 'Shallow facing skim',
      span: { line: 45, column: 1 },
    },
    {
      code: 'CNC-G01',
      severity: 'warning',
      risk_tier: 'advisory',
      message: 'Global material advisory',
      span: { line: 3, column: 1 },
    },
  ];

  const allGrouped = sortDiagnosticsBySetup(diags, { setupsMeta });
  assert.deepEqual(
    allGrouped.groups.map((g) => g.setupIndex),
    [0, 1, 2, 3, 4],
    'Diagnostics must be ordered Global -> Setup 1 -> Setup 2 -> Setup 3 -> Setup 4'
  );
  assert.equal(allGrouped.groups[0].label, 'Program / Global');
  assert.equal(allGrouped.groups[2].label, 'Setup 2 · Side B');
  assert.deepEqual(allGrouped.totalCounts, { error: 1, high: 1, advisory: 3 });

  // Filter strictly to High-Risk -> hides Global, Setup 1, Setup 3, Setup 4!
  const highOnly = sortDiagnosticsBySetup(diags, { setupsMeta, activeFilters: new Set(['high']) });
  assert.deepEqual(
    highOnly.groups.map((g) => g.setupIndex),
    [2]
  );
  assert.equal(highOnly.visibleCount, 1);
  assert.equal(highOnly.groups[0].items[0].actionLabel, 'Inspect Grip ↗');

  // Filter Errors + High-Risk -> keeps ONLY Setup 2 and Setup 4
  const errAndHigh = sortDiagnosticsBySetup(diags, {
    setupsMeta,
    activeFilters: new Set(['error', 'high']),
  });
  assert.deepEqual(
    errAndHigh.groups.map((g) => g.setupIndex),
    [2, 4]
  );
});

test('5. Stray prior-step tool-badge leak excluded from retract/transition moves', () => {
  // Step 1.3 starts with coolant off / rapid retract / spindle stop carrying `face_63` from Step 1.2
  const stepMoves = [
    { kind: 'coolant', tool_name: 'face_63', step_index: 3 },
    { kind: 'rapid', z: 50, tool_name: 'face_63', step_index: 3 },
    { kind: 'spindle', spindle_dir: 'stop', tool_name: 'face_63', step_index: 3 },
    { kind: 'tool_change', tool_name: 'rough_12', step_index: 3 },
    { kind: 'rapid', x: 10, y: 10, z: 5, tool_name: 'rough_12', step_index: 3 },
    { kind: 'linear', x: 10, y: 10, z: -3, tool_name: 'rough_12', step_index: 3 },
    { kind: 'arc_ccw', x: 20, y: 10, z: -3, tool_name: 'rough_12', step_index: 3 },
  ];
  const leakyTraceTools = ['face_63', 'rough_12'];

  const tools = collectStepTools(stepMoves, [{ kind: 'pocket', tool: 'rough_12' }], leakyTraceTools);
  assert.deepEqual(tools, ['rough_12'], 'Must NOT leak prior step tool face_63 onto Step 1.3');

  // Check-only / uncompiled step falls back cleanly to declared ops
  const checkOnlyTools = collectStepTools(
    [{ kind: 'rapid', z: 50, tool_name: 'face_63' }],
    [{ kind: 'check_tool', tool: 'slot_8' }],
    ['face_63', 'slot_8']
  );
  assert.deepEqual(checkOnlyTools, ['slot_8']);
});

test('6. Inspect Grip ↗ label selected on CNC-SIM06 and location.kind === vise_grip', () => {
  const sim06 = {
    code: 'CNC-SIM06',
    severity: 'warning',
    risk_tier: 'high',
    location: { kind: 'vise_grip', setup_index: 2, x: 0, y: -25, z: -10 },
  };
  assert.equal(isViseGripDiagnostic(sim06), true);
  assert.equal(getDiagnosticActionLabel(sim06), 'Inspect Grip ↗');
  assert.equal(classifyDiagnosticTier(sim06), 'high');

  const gripByLocationOnly = {
    code: 'CNC-SIM99',
    severity: 'warning',
    location: { kind: 'vise_grip', setup_index: 3, x: 0, y: 0, z: 0 },
  };
  assert.equal(isViseGripDiagnostic(gripByLocationOnly), true);
  assert.equal(getDiagnosticActionLabel(gripByLocationOnly), 'Inspect Grip ↗');

  const actualCrash = {
    code: 'CNC-SIM02',
    severity: 'error',
    location: { kind: 'holder_ring', setup_index: 1, x: 5, y: 5, z: -2 },
  };
  assert.equal(isViseGripDiagnostic(actualCrash), false);
  assert.equal(getDiagnosticActionLabel(actualCrash), 'View Crash ↗');
  assert.equal(classifyDiagnosticTier(actualCrash), 'error');

  const shallowAdvisory = {
    code: 'CNC-M14',
    severity: 'warning',
    location: { kind: 'pin', setup_index: 1, x: 0, y: 0, z: 0 },
  };
  assert.equal(classifyDiagnosticTier(shallowAdvisory), 'advisory');
  assert.equal(getDiagnosticActionLabel(shallowAdvisory), 'View in 2D/3D ↗');
});

test('7. Visualize Setup Switcher & HUD canonical Setup N / Step N.M labels', () => {
  assert.equal(
    normalizeVizHudStepText('Op 3/4 · S3.4 · Mill 4x Base A thru-slots'),
    'Setup 3/4 · Step 3.4 · Mill 4x Base A thru-slots'
  );
  assert.equal(
    normalizeVizHudStepText('Op 2/4 · Op 2 - Flipped Back — Raw Stock'),
    'Setup 2/4 · Flipped Back — Raw Stock'
  );
  assert.equal(stripRedundantSetupPrefix('Op 1', 1), '');
  assert.equal(stripRedundantSetupPrefix('Op 1 - Datum A (+Z)', 1), 'Datum A (+Z)');
  assert.equal(formatSetupHeaderTitle(1, 'Op 1 - Datum A (+Z)'), 'Setup 1 · Datum A (+Z)');
  assert.equal(formatSetupBadge(1, { workOffset: 'G54', orientation: '+Z' }), 'Setup 1 · G54 (+Z)');
  assert.equal(formatStageLabel('1A'), 'Stage 1A');
  assert.equal(formatStageLabel('Stage 1B'), 'Stage 1B');
  assert.equal(formatStepCode(3, 4), 'Step 3.4');
  assert.equal(formatOpCode(1, 4, 2), '1.4.2');

  const btn = formatVizSetupButton({
    setup_index: 2,
    title: 'Op 2 - Flipped',
    work_offset: 'G55',
    orientation: '-Z',
  });
  assert.deepEqual(btn, {
    label: 'Setup 2',
    subLabel: 'G55',
    tooltip: 'Setup 2 · G55 (-Z) — Flipped',
  });

  // Fallback status_reason extraction when backend omits status_reason
  assert.equal(
    getOperationStatusReason({
      overall_status: 'caution',
      summary_note: 'Feed rate 15% above window',
    }),
    'Feed rate 15% above window'
  );
  assert.equal(
    getOperationStatusReason({
      overall_status: 'optimal',
      status_reason: 'should be ignored',
    }),
    ''
  );
  // Extract stage info does NOT invent a stage on ordinary bracketed text
  assert.equal(extractStageInfo({ step_title: 'Mill [4x] slots' }).stageName, null);
});

if (process.exitCode) {
  console.error(`\nTests failed (${passed} passed).`);
} else {
  console.log(`\nAll ${passed} hierarchy/filter/diagnostics tests passed!`);
}
