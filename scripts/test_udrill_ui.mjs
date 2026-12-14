#!/usr/bin/env node
/**
 * ClearNC v0.25.5 U-Drill (u_drill / indexable_drill) Studio UI, Autocomplete,
 * Tool Crib Presets, 2D/3D Visuals & Lathe Eccentric Boring Regression Tests.
 *
 * Zero external dependencies — runs directly under Node.js.
 */

import assert from 'node:assert/strict';

import { FALLBACK_SCHEMA } from '../web/clearnc-schema.js';
import { extractProgramContext } from '../web/clearnc-highlighter.js';
import { getCompletionsAtCaret } from '../web/clearnc-context.js';
import { computeAutocompleteEdit } from '../web/clearnc-editor.js';
import {
  MILL_TOOL_CATEGORIES,
  LATHE_TOOL_TYPES,
  UDRILL_METRIC_PRESETS,
  createDefaultToolCribs,
  createUDrillFromPreset,
  sanitizeTool,
  validateTool,
  exportToolCribJson,
  importToolCribJson,
} from '../web/clearnc-tooling.js';
import {
  isCenterlineLatheTool,
  buildMillingToolWebGLMesh,
  buildLatheToolWebGLMesh,
  drawLatheTool2D,
  drawMillingTool3D,
  drawLatheTool3D,
} from '../web/clearnc-tools-viz.js';
import { ClearNCVisualizer } from '../web/clearnc-visualizer.js';

let passed = 0;
function test(name, fn) {
  fn();
  passed++;
  console.log(`  PASS  ${name}`);
}

function withCaret(marked) {
  const idx = marked.indexOf('|');
  assert.notEqual(idx, -1, 'Fixture must contain | caret');
  assert.equal(marked.indexOf('|', idx + 1), -1, 'Fixture must contain single | caret');
  return { source: marked.slice(0, idx) + marked.slice(idx + 1), caret: idx };
}

function completeAt(marked, pickName) {
  const { source, caret } = withCaret(marked);
  const ctx = extractProgramContext(source);
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, ctx, { forceAll: true });
  const item = res.items.find((it) => it.name === pickName || it.rawValue === pickName);
  assert.ok(
    item,
    `Expected completion "${pickName}", got [${res.items.map((i) => i.name).join(', ')}]`
  );
  const edit = computeAutocompleteEdit(source, item, {
    replaceStart: res.replaceStart,
    replaceEnd: res.replaceEnd,
    scope: res.scope,
  });
  return { res, item, edit };
}

function makeMockCanvas2D() {
  const calls = [];
  const gradients = [];
  return {
    calls,
    gradients,
    save() { calls.push({ op: 'save' }); },
    restore() { calls.push({ op: 'restore' }); },
    beginPath() { calls.push({ op: 'beginPath' }); },
    closePath() { calls.push({ op: 'closePath' }); },
    clip() { calls.push({ op: 'clip' }); },
    setLineDash(d) { calls.push({ op: 'setLineDash', d }); },
    moveTo(x, y) { calls.push({ op: 'moveTo', x, y }); },
    lineTo(x, y) { calls.push({ op: 'lineTo', x, y }); },
    arc(x, y, r, a0, a1) { calls.push({ op: 'arc', x, y, r, a0, a1 }); },
    fillRect(x, y, w, h) { calls.push({ op: 'fillRect', x, y, w, h, fill: this.fillStyle }); },
    strokeRect(x, y, w, h) { calls.push({ op: 'strokeRect', x, y, w, h, stroke: this.strokeStyle }); },
    fill() { calls.push({ op: 'fill', fill: this.fillStyle }); },
    stroke() { calls.push({ op: 'stroke', stroke: this.strokeStyle }); },
    fillText() {},
    strokeText() {},
    measureText(s) { return { width: String(s).length * 7 }; },
    roundRect(x, y, w, h) { calls.push({ op: 'roundRect', x, y, w, h }); },
    quadraticCurveTo(cx, cy, x, y) { calls.push({ op: 'quadraticCurveTo', cx, cy, x, y }); },
    createLinearGradient(x0, y0, x1, y1) {
      const stops = [];
      const g = {
        kind: 'linear',
        x0, y0, x1, y1,
        stops,
        addColorStop(offset, color) { stops.push({ offset, color }); },
      };
      gradients.push(g);
      return g;
    },
    createRadialGradient(x0, y0, r0, x1, y1, r1) {
      const stops = [];
      const g = {
        kind: 'radial',
        x0, y0, r0, x1, y1, r1,
        stops,
        addColorStop(offset, color) { stops.push({ offset, color }); },
      };
      gradients.push(g);
      return g;
    },
    fillStyle: '',
    strokeStyle: '',
    lineWidth: 1,
    lineCap: 'butt',
    lineJoin: 'miter',
    font: '11px sans-serif',
    textAlign: 'left',
    textBaseline: 'alphabetic',
    globalAlpha: 1,
  };
}

console.log('Running ClearNC v0.25.5 U-Drill Studio UI, Tool Crib & 2D/3D Visuals tests...');

/* =========================================================================
 * 1. SCHEMA & AUTOCOMPLETE (MILLING + LATHE)
 * ========================================================================= */

test('FALLBACK_SCHEMA exposes u_drill and indexable_drill in tools block & drill/bore docs', () => {
  const toolsBlock = FALLBACK_SCHEMA.blocks.find((b) => b.name === 'tools');
  assert.ok(toolsBlock, 'Expected tools block in FALLBACK_SCHEMA');
  const typeParam = toolsBlock.params.find((p) => p.name === 'type');
  assert.ok(typeParam && Array.isArray(typeParam.choices), 'tools.type choices must exist');
  assert.ok(typeParam.choices.includes('u_drill'), 'tools.type must include u_drill');
  assert.ok(typeParam.choices.includes('indexable_drill'), 'tools.type must include indexable_drill');

  const drillOp = FALLBACK_SCHEMA.operations.find((o) => o.name === 'drill');
  assert.ok(/u_drill/i.test(drillOp.summary) || /u-drill/i.test(drillOp.summary));
  const boreRough = FALLBACK_SCHEMA.operations.find((o) => o.name === 'bore_rough');
  assert.ok(/u-drill/i.test(boreRough.summary));
});

test('Autocomplete type: u_| -> u_drill and type: ind| -> indexable_drill in both Mill and Lathe', () => {
  for (const flavor of ['mill_3axis', 'lathe']) {
    const millU = `clearnc v1\nprogram "P" {\n  flavor: ${flavor}\n}\ntools {\n  tool ud20 { type: u_| }\n}`;
    const { item: itemU, edit: editU } = completeAt(millU, 'u_drill');
    assert.ok(editU.newValue.includes('type: u_drill'), `${flavor}: expected clean replacement for u_`);
    assert.ok(!editU.newValue.includes('u_u_drill'), `${flavor}: must not duplicate u_ prefix`);
    assert.match(itemU.description, /flat-bottom/i, `${flavor}: description must mention flat-bottom`);
    assert.match(itemU.description, /through-coolant/i, `${flavor}: description must mention through-coolant`);
    assert.match(itemU.description, /eccentric boring/i, `${flavor}: description must mention eccentric boring`);

    const millInd = `clearnc v1\nprogram "P" {\n  flavor: ${flavor}\n}\ntools {\n  tool ud20 { type: ind| }\n}`;
    const { item: itemInd, edit: editInd } = completeAt(millInd, 'indexable_drill');
    assert.ok(editInd.newValue.includes('type: indexable_drill'), `${flavor}: expected clean replacement for ind`);
    assert.ok(!editInd.newValue.includes('indindexable_drill'), `${flavor}: must not duplicate ind prefix`);
    assert.match(itemInd.description, /flat-bottom/i);
  }
});

test('Tool field completions & snippets for u_drill / indexable_drill include dia, reach, flutes: 2 & tsc', () => {
  for (const flavor of ['mill_3axis', 'lathe']) {
    for (const toolType of ['u_drill', 'indexable_drill']) {
      const marked = `clearnc v1\nprogram "P" {\n  flavor: ${flavor}\n}\ntools {\n  tool ud20 { type: ${toolType}, | }\n}`;
      const { source, caret } = withCaret(marked);
      const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, extractProgramContext(source), { forceAll: true });
      const names = res.items.map((i) => i.name);
      assert.ok(names.includes('dia'), `${flavor}/${toolType} must suggest dia`);
      assert.ok(names.includes('reach'), `${flavor}/${toolType} must suggest reach`);
      assert.ok(names.includes('flutes'), `${flavor}/${toolType} must suggest flutes`);
      const flutesItem = res.items.find((i) => i.name === 'flutes');
      assert.equal(flutesItem.defaultVal, '2', `${flavor}/${toolType} flutes default must be 2`);
    }

    // tools { | } snippet includes tool u_drill with dia, reach, flutes: 2
    const toolsMarked = `clearnc v1\nprogram "P" {\n  flavor: ${flavor}\n}\ntools {\n  |\n}`;
    const { source: tSrc, caret: tCaret } = withCaret(toolsMarked);
    const tRes = getCompletionsAtCaret(tSrc, tCaret, FALLBACK_SCHEMA, extractProgramContext(tSrc), { forceAll: true });
    const udSnip = tRes.items.find((i) => i.name === 'tool u_drill');
    assert.ok(udSnip, `${flavor}: tools block must offer tool u_drill snippet`);
    assert.match(udSnip.insertText, /type:\s*u_drill/);
    assert.match(udSnip.insertText, /dia:\s*20mm/);
    assert.match(udSnip.insertText, /flutes:\s*2/);
    assert.match(udSnip.insertText, /reach:\s*72mm/);
  }
});

/* =========================================================================
 * 2. TOOL CRIB & STANDARD METRIC U-DRILL PRESETS
 * ========================================================================= */

test('Tool Crib exposes u_drill type, 4 metric presets (Ø16/Ø20/Ø25/Ø32) & flat/2-insert/TSC metadata', () => {
  assert.ok(
    MILL_TOOL_CATEGORIES.some((c) => c.id === 'u_drill' && /U-Drill/i.test(c.label)),
    'MILL_TOOL_CATEGORIES must include Indexable U-Drill (u_drill)'
  );
  assert.ok(
    LATHE_TOOL_TYPES.some((c) => c.id === 'u_drill' && /U-Drill/i.test(c.label)),
    'LATHE_TOOL_TYPES must include Indexable U-Drill (u_drill)'
  );

  const expectedDias = [16, 20, 25, 32];
  assert.equal(UDRILL_METRIC_PRESETS.length, 4, 'Expected 4 metric U-drill presets');
  for (const dia of expectedDias) {
    const preset = UDRILL_METRIC_PRESETS.find((p) => p.diameter_mm === dia);
    assert.ok(preset, `Missing Ø${dia} U-drill preset`);
    assert.equal(preset.nose_geometry, 'flat');
    assert.equal(preset.angle_deg, 180);
    assert.equal(preset.flutes, 2);
    assert.equal(preset.insert_count, 2);
    assert.equal(preset.through_coolant, true);
    assert.equal(preset.coolant_type, 'through_spindle');

    for (const flavor of ['mill_3axis', 'lathe']) {
      const tool = createUDrillFromPreset(preset.id, flavor, 12);
      const check = validateTool(tool, flavor);
      assert.equal(check.valid, true, `${flavor} preset ${preset.id} invalid: ${check.errors.join('; ')}`);
      assert.equal(flavor === 'lathe' ? tool.type : tool.category, 'u_drill');
      assert.equal(tool.diameter_mm, dia);
      assert.equal(tool.angle_deg, 180);
      assert.equal(tool.nose_geometry, 'flat');
      assert.equal(tool.insert_count, 2);
      assert.equal(tool.through_coolant, true);
    }
  }

  // indexable_drill alias normalizes cleanly to u_drill in sanitizeTool
  const millAlias = sanitizeTool({ category: 'indexable_drill', diameter_mm: 25, tool_number: 7 }, 'mill_3axis', 7);
  assert.equal(millAlias.category, 'u_drill');
  assert.equal(millAlias.angle_deg, 180);
  assert.equal(validateTool(millAlias, 'mill_3axis').valid, true);

  const latheAlias = sanitizeTool({ type: 'indexable_drill', diameter_mm: 25, tool_number: 7 }, 'lathe', 7);
  assert.equal(latheAlias.type, 'u_drill');
  assert.equal(latheAlias.angle_deg, 180);
  assert.equal(validateTool(latheAlias, 'lathe').valid, true);

  // Starter cribs include valid u_drill tools & survive JSON round-trip
  const starters = createDefaultToolCribs();
  const millCrib = starters.find((c) => c.flavor === 'mill_3axis');
  const latheCrib = starters.find((c) => c.flavor === 'lathe');
  assert.ok(millCrib.tools.some((t) => t.category === 'u_drill'), 'Mill starter crib must include a U-drill');
  assert.ok(latheCrib.tools.some((t) => t.type === 'u_drill'), 'Lathe starter crib must include a U-drill');

  const roundTrip = importToolCribJson(exportToolCribJson(latheCrib), 'lathe');
  const rtUDrill = roundTrip.tools.find((t) => t.type === 'u_drill');
  assert.ok(rtUDrill && rtUDrill.nose_geometry === 'flat' && rtUDrill.through_coolant === true);
});

/* =========================================================================
 * 3. 3D MILL & 3D LATHE U-DRILL WEBGL MESH (FLAT NOSE Z=0 + DUAL GOLD INSERTS)
 * ========================================================================= */

function analyzeGlMesh(mesh) {
  assert.ok(mesh.triCount > 0, 'Mesh must have non-zero triangles');
  assert.ok(mesh.edgeCount > 0, 'Mesh must have non-zero edges');
  assert.equal(mesh.triData.length, mesh.triCount * 9);
  assert.equal(mesh.edgeData.length, mesh.edgeCount * 6);

  for (let i = 0; i < mesh.triData.length; i++) {
    assert.ok(Number.isFinite(mesh.triData[i]), `Non-finite triData at index ${i}`);
  }
  for (let i = 0; i < mesh.edgeData.length; i++) {
    assert.ok(Number.isFinite(mesh.edgeData[i]), `Non-finite edgeData at index ${i}`);
  }

  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;
  let goldTriCount = 0;
  const goldVerts = [];
  const tipVertsZ0 = [];
  const tipVertsX0 = [];

  for (let t = 0; t < mesh.triCount; t += 3) {
    const base0 = t * 9;
    const r = mesh.triData[base0 + 6];
    const g = mesh.triData[base0 + 7];
    const b = mesh.triData[base0 + 8];
    const isGold = r > 0.85 && g > 0.55 && b < 0.30;
    if (isGold) goldTriCount++;

    for (let k = 0; k < 3; k++) {
      const o = (t + k) * 9;
      const x = mesh.triData[o];
      const y = mesh.triData[o + 1];
      const z = mesh.triData[o + 2];
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
      if (z < minZ) minZ = z;
      if (z > maxZ) maxZ = z;
      if (isGold) goldVerts.push([x, y, z]);
      if (Math.abs(z) < 1e-4) tipVertsZ0.push([x, y, z]);
      if (Math.abs(x) < 1e-4) tipVertsX0.push([x, y, z]);
    }
  }

  return { minX, maxX, minY, maxY, minZ, maxZ, goldTriCount, goldVerts, tipVertsZ0, tipVertsX0 };
}

test('3D Mill U-drill WebGL mesh has flat 180° nose at Z=0, dual gold carbide inserts & flanged collar', () => {
  for (const toolType of ['u_drill', 'indexable_drill']) {
    const tInfo = { tool_type: toolType, dia_mm: 20, flutes: 2, flute_len_mm: 60, reach_mm: 76, shank_dia_mm: 25 };
    const mesh = buildMillingToolWebGLMesh([0, 0, 0], [0, 0, 1], tInfo, { kind: 'cut' }, { isDark: true });
    const st = analyzeGlMesh(mesh);

    // Exact flat nose at tip Z=0 (nothing extends below Z=0)
    assert.ok(Math.abs(st.minZ) < 1e-5, `${toolType}: tip must start cleanly at Z=0, got minZ=${st.minZ}`);
    // Flat face at Z=0 must span wide radially (unlike a 118° pointed twist drill where only r=0 touches Z=0!)
    const maxTipR = st.tipVertsZ0.reduce((m, v) => Math.max(m, Math.hypot(v[0], v[1])), 0);
    assert.ok(maxTipR >= 9.5, `${toolType}: flat 180° nose at Z=0 must reach outer radius (~10mm), got ${maxTipR}`);

    // Dual gold carbide inserts present (central inner insert + outer peripheral insert across opposite sides!)
    assert.ok(st.goldTriCount >= 24, `${toolType}: expected >= 24 gold insert triangles (2 closed 3D prisms), got ${st.goldTriCount}`);
    const goldMinZ = st.goldVerts.reduce((m, v) => Math.min(m, v[2]), Infinity);
    assert.ok(Math.abs(goldMinZ) < 1e-5, `${toolType}: gold inserts must sit flush at tip Z=0`);
    const goldSpanX = st.goldVerts.reduce((m, v) => Math.max(m, v[0]), -Infinity) - st.goldVerts.reduce((m, v) => Math.min(m, v[0]), Infinity);
    const goldSpanY = st.goldVerts.reduce((m, v) => Math.max(m, v[1]), -Infinity) - st.goldVerts.reduce((m, v) => Math.min(m, v[1]), Infinity);
    const axisIdx = goldSpanY >= goldSpanX ? 1 : 0;
    const goldMinAx = st.goldVerts.reduce((m, v) => Math.min(m, v[axisIdx]), Infinity);
    const goldMaxAx = st.goldVerts.reduce((m, v) => Math.max(m, v[axisIdx]), -Infinity);
    const farSide = Math.max(Math.abs(goldMinAx), Math.abs(goldMaxAx));
    const nearSide = Math.min(Math.abs(goldMinAx), Math.abs(goldMaxAx));
    assert.ok(
      goldMinAx < -4.0 && goldMaxAx > 4.0 && farSide > 9.8 && nearSide > 5.0,
      `${toolType}: expected dual opposed inserts spanning both sides (inner ~5.8mm + outer ~10.0mm), got [${goldMinAx.toFixed(2)}..${goldMaxAx.toFixed(2)}]`
    );

    // Distinct wider steel flange collar above fluted body (max radial extent > 1.25 * R)
    const maxBodyR = Math.max(Math.abs(st.minX), Math.abs(st.maxX), Math.abs(st.minY), Math.abs(st.maxY));
    assert.ok(maxBodyR >= 12.5, `${toolType}: expected wider steel flange collar / holder (R >= 12.5mm), got ${maxBodyR.toFixed(2)}`);

    // Contrast against pointed twist_drill: twist_drill has 0 gold triangles and pointed tip (maxTipR === 0 at Z=0)
    const twistMesh = buildMillingToolWebGLMesh([0, 0, 0], [0, 0, 1], { tool_type: 'twist_drill', dia_mm: 20 }, { kind: 'cut' });
    const twistSt = analyzeGlMesh(twistMesh);
    assert.equal(twistSt.goldTriCount, 0, 'twist_drill must have 0 gold insert triangles');
    const twistTipR = twistSt.tipVertsZ0.reduce((m, v) => Math.max(m, Math.hypot(v[0], v[1])), 0);
    assert.ok(twistTipR < 0.1, `twist_drill must have pointed apex at Z=0, got r=${twistTipR}`);
  }
});

test('3D Lathe U-drill WebGL mesh & Canvas 3D fallback render horizontal flat-nose dual-insert U-drill', () => {
  const tInfo = { tool_type: 'u_drill', dia_mm: 20, flutes: 2, flute_len_mm: 60, reach_mm: 76 };
  const mesh = buildLatheToolWebGLMesh([0, 0, 0], tInfo, { op_kind: 'drill', kind: 'cut' }, {
    isDark: true,
    spindleDir: [1, 0, 0],
    radialDir: [0, 0, 1],
    tangentialDir: [0, 1, 0],
  });
  const st = analyzeGlMesh(mesh);
  assert.ok(Math.abs(st.minX) < 1e-5, `3D lathe U-drill nose must sit at X=0, got minX=${st.minX}`);
  assert.ok(st.maxX > 70, '3D lathe U-drill body + flange + holder must extend along +X');
  assert.ok(st.goldTriCount >= 24, `3D lathe U-drill must contain dual gold carbide inserts, got ${st.goldTriCount}`);
  const maxNoseR = st.tipVertsX0.reduce((m, v) => Math.max(m, Math.hypot(v[1], v[2])), 0);
  assert.ok(maxNoseR >= 9.5, `3D lathe U-drill flat nose at X=0 must span outer radius, got ${maxNoseR}`);

  // Also smoke-test 2D-canvas 3D fallback paths (drawMillingTool3D & drawLatheTool3D)
  const ctx3d = makeMockCanvas2D();
  const proj = (x, y, z) => [400 + x * 2 + y * 0.5, 300 - z * 2 + y * 0.3, y];
  drawMillingTool3D(ctx3d, proj, [0, 0, 0], [0, 0, 1], tInfo, { kind: 'cut' }, { scale: 2.0, isDark: true });
  drawLatheTool3D(ctx3d, proj, 2.0, [0, 0, 0], tInfo, { kind: 'cut', op_kind: 'drill' }, { isDark: true });
  const hasGoldGrad = ctx3d.gradients.some((g) => g.stops.some((s) => s.color === '#f59e0b'));
  assert.ok(hasGoldGrad, '3D canvas fallback must draw gold carbide U-drill inserts');
});

/* =========================================================================
 * 4. 2D LATHE U-DRILL DRAW PATH & CENTERLINE VS. ECCENTRIC BORING
 * ========================================================================= */

test('2D Lathe U-drill draw path renders flat nose, dual gold carbide inserts, flange collar & eccentric offset', () => {
  const toX = (z) => 400 + z * 3;
  const toY = (r) => 300 - r * 3;
  const originY = 300;
  const scale = 3;
  const tInfo = { tool_type: 'u_drill', dia_mm: 20, flutes: 2, flute_len_mm: 60, reach_mm: 76 };

  // A) Axial drill move with tiny r=0.2 < 0.5 -> snaps to originY (300)
  const ctxDrill = makeMockCanvas2D();
  drawLatheTool2D(ctxDrill, toX, toY, originY, scale, [0.2, 0, -10], tInfo, { op_kind: 'drill', kind: 'cut' }, true);
  const goldGrads = ctxDrill.gradients.filter((g) => g.stops.some((s) => s.color === '#f59e0b'));
  assert.equal(goldGrads.length, 2, `Expected 2 gold carbide insert gradients in 2D U-drill, got ${goldGrads.length}`);
  const insertStrokes = ctxDrill.calls.filter((c) => c.op === 'stroke' && c.stroke === '#78350f');
  assert.equal(insertStrokes.length, 2, 'Expected 2 stroked gold carbide inserts');
  const screwArcs = ctxDrill.calls.filter((c) => c.op === 'arc');
  assert.equal(screwArcs.length, 2, 'Expected 2 Torx clamp screw dots on the dual inserts');
  // Nose starts flat at tx = toX(-10) = 370 (no pointed moveTo(370, 300) triangle!)
  const pointedApex = ctxDrill.calls.some((c) => c.op === 'moveTo' && Math.abs(c.x - 370) < 1e-6 && Math.abs(c.y - 300) < 1e-6);
  assert.equal(pointedApex, false, '2D U-drill must have a flat 180° nose, NOT a pointed twist-drill apex at (tx, cy)');

  // B) Eccentric bore_rough / bore_finish for Ø20mm U-drill (toolR=10) boring Ø21.5mm (toolPos[0]=10.75)
  //    -> true axis centerline sits at axisR = 10.75 - 10.0 = 0.75mm, outer peripheral insert touches exact toY(10.75)!
  const drillAvgY = (screwArcs[0].y + screwArcs[1].y) * 0.5;
  for (const opKind of ['bore_rough', 'bore_finish']) {
    const ctxBoreWall = makeMockCanvas2D();
    drawLatheTool2D(ctxBoreWall, toX, toY, originY, scale, [10.75, 0, -10], tInfo, { op_kind: opKind, kind: 'cut' }, true);
    const boreWallArcs = ctxBoreWall.calls.filter((c) => c.op === 'arc');
    const boreWallAvgY = (boreWallArcs[0].y + boreWallArcs[1].y) * 0.5;
    assert.ok(
      Math.abs((drillAvgY - boreWallAvgY) - 0.75 * scale) < 1e-4,
      `${opKind} Ø20 U-drill boring Ø21.5 (r=10.75) must center at axisR=0.75mm (+${(0.75 * scale).toFixed(2)}px), got ${(drillAvgY - boreWallAvgY).toFixed(2)}px`
    );
    // Outer peripheral insert top edge (first gold gradient y0) must align with bore wall toY(10.75) = 267.75px!
    const boreGoldGrads = ctxBoreWall.gradients.filter((g) => g.stops.some((s) => s.color === '#f59e0b'));
    const outerInsertTopY = Math.min(...boreGoldGrads.map((g) => g.y0));
    assert.ok(
      Math.abs(outerInsertTopY - toY(10.75)) < 1e-4,
      `${opKind} outer peripheral insert top edge must touch exact bore wall toY(10.75)=${toY(10.75)}, got ${outerInsertTopY}`
    );

    // Lead-in / retract at nominal U-drill radius r = 10.0mm -> centers cleanly at axisR = 0.0mm (originY)
    const ctxLeadIn = makeMockCanvas2D();
    drawLatheTool2D(ctxLeadIn, toX, toY, originY, scale, [10.0, 0, 2], tInfo, { op_kind: opKind, kind: 'rapid' }, true);
    const leadArcs = ctxLeadIn.calls.filter((c) => c.op === 'arc');
    const leadAvgY = (leadArcs[0].y + leadArcs[1].y) * 0.5;
    assert.ok(
      Math.abs(drillAvgY - leadAvgY) < 1e-4,
      `${opKind} lead-in/retract at r=10.0mm must center at axisR=0.0mm, got delta ${(drillAvgY - leadAvgY).toFixed(3)}px`
    );
  }

  // C) Direct centerline offset r = 0.75 (< toolR) -> preserved at axisR = 0.75mm
  const ctxBore = makeMockCanvas2D();
  drawLatheTool2D(ctxBore, toX, toY, originY, scale, [0.75, 0, -10], tInfo, { op_kind: 'bore_rough', kind: 'cut' }, true);
  const boreArcs = ctxBore.calls.filter((c) => c.op === 'arc');
  const boreAvgY = (boreArcs[0].y + boreArcs[1].y) * 0.5;
  assert.ok(
    Math.abs((drillAvgY - boreAvgY) - 0.75 * scale) < 1e-4,
    `Eccentric bore_rough direct offset r=0.75 must shift 2D U-drill radially by +r*scale (${(0.75 * scale).toFixed(2)}px), got ${(drillAvgY - boreAvgY).toFixed(2)}px`
  );
});

test('ClearNCVisualizer._renderLathe3D snaps u_drill r < 0.5 on drill moves, preserves eccentric r on bore_rough/bore_finish', () => {
  assert.equal(isCenterlineLatheTool('u_drill'), true);
  assert.equal(isCenterlineLatheTool('indexable_drill'), true);

  const toolMeshCalls = [];
  const viz = Object.create(ClearNCVisualizer.prototype);
  viz.theme = 'dark';
  viz.setupIdx = 0;
  viz.playPos = 0.5;
  viz.showStock = false;
  viz.showFixtures = false;
  viz.showToolpaths = false;
  viz.showRapids = false;
  viz.viewMode = '3d';
  viz.yaw = 0.6;
  viz.pitch = 0.35;
  viz.zoom = 1.0;
  viz.panX = 0;
  viz.panY = 0;
  viz.gl = {
    TRIANGLES: 4,
    LINES: 1,
    ARRAY_BUFFER: 0x8892,
    STATIC_DRAW: 0x88e4,
    DYNAMIC_DRAW: 0x88e8,
    createBuffer: () => ({}),
    bindBuffer: () => {},
    bufferData: () => {},
  };
  viz.glCanvas = { width: 900, height: 600, style: {} };
  viz.simulation = { flavor: 'lathe', collisions: [] };
  viz._lathe3dCacheKey = 'preset';
  viz._lathe3dCache = { zBins: [-40, 0], od: [20, 20], id: [0, 0], step: 1 };
  viz._latheExactKey = '';
  viz._exactState = { frame: null, setupIndex: 0 };
  viz._exactMeshKey = '';
  viz._glBaseKey = '';
  viz._glFixtureKey = '';
  viz._glVbo = {};
  viz._glVertexCount = 3;
  viz._glEdgeVbo = null;
  viz._glEdgeCount = 0;
  viz._glBaseVbo = null;
  viz._glBaseVertexCount = 0;
  viz._glBaseEdgeVbo = null;
  viz._glBaseEdgeCount = 0;
  viz._glFixtureVbo = null;
  viz._glFixtureVertexCount = 0;
  viz._glFixtureEdgeVbo = null;
  viz._glFixtureEdgeCount = 0;
  viz._ensureLatheWebGLMesh = () => {};
  viz._updateHud = () => {};
  viz._prepareTargetCadOverlay = () => ({ triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0 });
  viz._drawGlScene = () => {};
  viz._drawAxesTriad = () => {};
  viz._effectiveShowDatums = () => false;
  viz._resolveToolpathRange = () => ({ start: 0, end: 0 });
  viz._uploadGlToolMesh = (key, buildFn) => {
    const mesh = buildFn();
    toolMeshCalls.push({ key, mesh });
    return { triVbo: {}, triCount: mesh.triCount, edgeVbo: {}, edgeCount: mesh.edgeCount };
  };

  const makeSetup = ({ toolType, opKind, segX, segZ = -15 }) => ({
    setup_index: 1,
    lathe: {
      z_min_mm: -80,
      z_max_mm: 2,
      stock_dia_mm: 40,
      jaw_face_z_mm: -65,
      grip_len_mm: 20,
      z_bins: [-80, 0, 2],
      initial_od_r: [20, 20, 20],
      initial_id_r: [0, 0, 0],
      final_od_r: [20, 20, 20],
      final_id_r: [0, 0, 0],
      bin_size_mm: 1,
    },
    tools: {
      ud20: { tool_type: toolType, dia_mm: 20, flutes: 2, flute_len_mm: 60, reach_mm: 76 },
    },
    segments: [
      {
        kind: 'cut',
        op_kind: opKind,
        tool_name: 'ud20',
        from: [segX, 0, segZ],
        to: [segX, 0, segZ - 10],
        collision: false,
      },
    ],
  });

  const mockCtx = makeMockCanvas2D();

  // 1. Axial drill with tiny r = 0.25 < 0.5 -> snaps to 0.000 for both u_drill & indexable_drill
  for (const toolType of ['u_drill', 'indexable_drill']) {
    toolMeshCalls.length = 0;
    viz._renderLathe3D(mockCtx, 900, 600, makeSetup({ toolType, opKind: 'drill', segX: 0.25 }), true);
    assert.equal(toolMeshCalls.length, 1);
    assert.ok(toolMeshCalls[0].key.endsWith(',0.000'), `${toolType} drill at r=0.25 must snap to 0.000, got ${toolMeshCalls[0].key}`);
    assert.ok(toolMeshCalls[0].mesh.triCount > 0);
  }

  // 2. Eccentric bore_rough / bore_finish:
  //    - Ø20mm U-drill (toolR=10) boring Ø21.5mm (toolPos[0]=10.75) -> axis centerline at 0.750mm,
  //      outer peripheral gold insert sits at exact +Z = 0.75 + 10.0 = 10.75mm touching the bore wall!
  //    - Lead-in / retract at r = 10.0mm -> centers at 0.000mm
  //    - Direct centerline offsets < toolR (0.35, 0.75) -> preserved without snapping to 0!
  for (const toolType of ['u_drill', 'indexable_drill']) {
    for (const opKind of ['bore_rough', 'bore_finish']) {
      // Cutting-edge radius r = 10.75mm (Ø21.5mm bore with Ø20mm U-drill) -> axisR = 0.750mm
      toolMeshCalls.length = 0;
      viz._renderLathe3D(mockCtx, 900, 600, makeSetup({ toolType, opKind, segX: 10.75 }), true);
      assert.equal(toolMeshCalls.length, 1);
      assert.ok(
        toolMeshCalls[0].key.endsWith(',0.750'),
        `${toolType} ${opKind} Ø20 U-drill at r=10.75 must center at 0.750, got ${toolMeshCalls[0].key}`
      );
      const st = analyzeGlMesh(toolMeshCalls[0].mesh);
      const maxGoldZ = st.goldVerts.reduce((m, v) => Math.max(m, v[2]), -Infinity);
      const minGoldZ = st.goldVerts.reduce((m, v) => Math.min(m, v[2]), Infinity);
      assert.ok(
        Math.abs(maxGoldZ - 10.75) < 1e-4,
        `${toolType} ${opKind} outer peripheral insert must sit at exact Z=10.75mm (axisR 0.75 + toolR 10.0), got maxGoldZ=${maxGoldZ}`
      );
      assert.ok(
        minGoldZ > -10.75 && minGoldZ < 0,
        `${toolType} ${opKind} inner insert must stay inside opposite bore wall (-10.75mm), got minGoldZ=${minGoldZ}`
      );

      // Lead-in / retract at nominal U-drill radius r = 10.0mm -> axisR = 0.000mm
      toolMeshCalls.length = 0;
      viz._renderLathe3D(mockCtx, 900, 600, makeSetup({ toolType, opKind, segX: 10.0 }), true);
      assert.equal(toolMeshCalls.length, 1);
      assert.ok(
        toolMeshCalls[0].key.endsWith(',0.000'),
        `${toolType} ${opKind} lead-in at r=10.0 must center at 0.000, got ${toolMeshCalls[0].key}`
      );

      // Direct centerline offsets < toolR (0.35, 0.75) -> preserved as-is, never snapped to 0
      for (const rOff of [0.35, 0.75]) {
        toolMeshCalls.length = 0;
        viz._renderLathe3D(mockCtx, 900, 600, makeSetup({ toolType, opKind, segX: rOff }), true);
        assert.equal(toolMeshCalls.length, 1);
        assert.ok(
          toolMeshCalls[0].key.endsWith(`,${rOff.toFixed(3)}`),
          `${toolType} ${opKind} at direct offset r=${rOff} must stay ${rOff.toFixed(3)}, got ${toolMeshCalls[0].key}`
        );
      }
    }
  }
});

console.log(`\nAll ${passed} U-drill Studio UI, Tool Crib & 2D/3D Visuals tests passed!`);
