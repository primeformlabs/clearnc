#!/usr/bin/env node
/**
 * Unit & Integration tests for ClearNC v0.27.0:
 * Live 3D Under-Support Riser/Parallel Visualization, Measure Tool Integration,
 * and Editor Autocomplete / Schema / Hover Docs.
 */

import assert from 'node:assert/strict';

import {
  FALLBACK_SCHEMA,
  normalizeSchema,
} from '../web/clearnc-schema.js';
import { extractProgramContext } from '../web/clearnc-highlighter.js';
import {
  getCompletionsAtCaret,
  resolveHoverInfo,
} from '../web/clearnc-context.js';
import { computeAutocompleteEdit } from '../web/clearnc-editor.js';
import {
  ClearNCVisualizer,
  buildFixtureSolidAndEdgeMesh,
  buildMill3FixtureCacheKey,
  resolveUnderSupports,
  filterActiveUnderSupports,
  buildUnderSupportsCacheKey,
  inferActiveStageName,
} from '../web/clearnc-visualizer.js';
import {
  project3D,
  screenToRay3D,
  buildMill3FixturePrimitives,
  raycastFixturePrimitives,
  extractFixtureSnapFeatures,
  computeMeasurementMetrics,
  MeasureController,
} from '../web/clearnc-measure.js';

let passed = 0;
function test(name, fn) {
  fn();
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

const BASE_MILL_PROGRAM = [
  'clearnc v1',
  'program "Mocha01_Op2_Face" {',
  '  flavor: mill_3axis',
  '  units: metric',
  '  material: "SUS304"',
  '}',
  'stock {',
  '  form: block',
  '  size: (650mm, 145mm, 20mm)',
  '}',
  'tools {',
  '  tool face_63 { type: face_mill, dia: 63mm, flutes: 5, flute_len: 10mm, reach: 45mm }',
  '}',
].join('\n');

function inWorkholding(body) {
  return `${BASE_MILL_PROGRAM}\nsetup "Op 2" (axis: +Z) {\n  workholding {\n    ${body}\n  }\n}`;
}

function meshBoundsFromTriData(triData, triCount) {
  let minX = Infinity, maxX = -Infinity;
  let minY = Infinity, maxY = -Infinity;
  let minZ = Infinity, maxZ = -Infinity;
  for (let i = 0; i < triCount; i++) {
    const off = i * 9;
    const x = triData[off];
    const y = triData[off + 1];
    const z = triData[off + 2];
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    if (y < minY) minY = y;
    if (y > maxY) maxY = y;
    if (z < minZ) minZ = z;
    if (z > maxZ) maxZ = z;
  }
  return { minX, maxX, minY, maxY, minZ, maxZ };
}

console.log('Running ClearNC v0.27.0 Plate Under-Support UI & Autocomplete tests...');

/* =========================================================================
 * 1. SCHEMA & NORMALIZATION
 * ========================================================================= */

test('FALLBACK_SCHEMA exposes workholding.risers, workholding.parallels, and workholding.stages', () => {
  const wh = FALLBACK_SCHEMA.blocks.find((b) => b.name === 'workholding');
  assert.ok(wh, 'workholding block must exist in FALLBACK_SCHEMA');
  const risers = wh.params.find((p) => p.name === 'risers');
  const parallels = wh.params.find((p) => p.name === 'parallels');
  const stages = wh.params.find((p) => p.name === 'stages');
  assert.ok(risers, 'workholding must declare risers param');
  assert.ok(parallels, 'workholding must declare parallels param');
  assert.ok(stages, 'workholding must declare stages param');
  assert.match(risers.default_value, /riser\(name:\s*"center_base",\s*center:\s*\(0mm,\s*0mm\),\s*size:\s*\(265mm,\s*250mm\),\s*z_top:\s*-20mm,\s*height:\s*25mm\)/);
  assert.match(parallels.default_value, /parallel\(/);
});

test('normalizeSchema merges workholding.risers and workholding.parallels when remote schema omits them', () => {
  const olderRemote = {
    version: 'v1',
    engine_version: '0.30.3',
    blocks: [
      {
        name: 'workholding',
        flavor: 'core',
        category: 'safety',
        summary: 'Workholding',
        params: [{ name: 'type', unit_type: 'enum', required: false }],
      },
    ],
    operations: [],
  };
  const merged = normalizeSchema(olderRemote);
  const wh = merged.blocks.find((b) => b.name === 'workholding');
  assert.ok(wh?.params?.some((p) => p.name === 'risers'), 'normalized workholding must include risers');
  assert.ok(wh?.params?.some((p) => p.name === 'parallels'), 'normalized workholding must include parallels');
  assert.ok(wh?.params?.some((p) => p.name === 'stages'), 'normalized workholding must include stages');
});

/* =========================================================================
 * 2. EDITOR AUTOCOMPLETE & HOVER DOCS
 * ========================================================================= */

test('workholding { ... } suggests risers and parallels with clean machinist snippets', () => {
  const rRisers = completeAt(inWorkholding('type: strap_clamps\n    ris|'), 'risers');
  assert.equal(rRisers.res.scope.mode, 'key');
  assert.ok(
    rRisers.edit.newValue.includes('risers: [riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)]'),
    `Expected riser snippet in edit, got:\n${rRisers.edit.newValue}`
  );

  const rPar = completeAt(inWorkholding('type: strap_clamps\n    par|'), 'parallels');
  assert.equal(rPar.res.scope.mode, 'key');
  assert.ok(rPar.edit.newValue.includes('parallels: [parallel('));
});

test('risers: [ | ] and parallels: [ | ] suggest riser(...), support(...), parallel(...) snippets', () => {
  const { source: srcR, caret: caretR } = withCaret(inWorkholding('type: strap_clamps\n    risers: [ | ]'));
  const resR = getCompletionsAtCaret(srcR, caretR, FALLBACK_SCHEMA, extractProgramContext(srcR), { forceAll: true });
  assert.deepEqual(resR.items.map((i) => i.name), ['riser', 'support', 'parallel']);
  const riserItem = resR.items.find((i) => i.name === 'riser');
  assert.equal(
    riserItem.insertText,
    'riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)'
  );

  const { source: srcP, caret: caretP } = withCaret(inWorkholding('type: strap_clamps\n    parallels: [ | ]'));
  const resP = getCompletionsAtCaret(srcP, caretP, FALLBACK_SCHEMA, extractProgramContext(srcP), { forceAll: true });
  assert.deepEqual(resP.items.map((i) => i.name), ['parallel', 'riser', 'support']);
});

test('stage(...) completions suggest risers, parallels, supports keys AND nested riser/support snippets', () => {
  const stageKeySrc = inWorkholding('type: strap_clamps\n    stages: [stage(name: "2A", |)]');
  const { source, caret } = withCaret(stageKeySrc);
  const res = getCompletionsAtCaret(source, caret, FALLBACK_SCHEMA, extractProgramContext(source), { forceAll: true });
  const names = res.items.map((i) => i.name);
  assert.ok(names.includes('risers'), `stage(...) must suggest risers; got ${names.join(', ')}`);
  assert.ok(names.includes('parallels'), `stage(...) must suggest parallels; got ${names.join(', ')}`);
  assert.ok(names.includes('supports'), `stage(...) must suggest supports; got ${names.join(', ')}`);
  assert.ok(names.includes('keep_out'), `stage(...) must suggest keep_out; got ${names.join(', ')}`);

  // Inside stage(..., risers: [ | ])
  const nestedRisers = completeAt(
    inWorkholding('type: strap_clamps\n    stages: [stage(name: "2A", risers: [ ri| ])]'),
    'riser'
  );
  assert.ok(nestedRisers.edit.newValue.includes('riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)'));

  // Inside stage(..., supports: [ | ])
  const nestedSupports = completeAt(
    inWorkholding('type: strap_clamps\n    stages: [stage(name: "2A", supports: [ su| ])]'),
    'support'
  );
  assert.ok(nestedSupports.edit.newValue.includes('support(name: "wing_jack"'));

  // Inside riser(...) arguments
  const riserArgs = completeAt(
    inWorkholding('type: strap_clamps\n    risers: [riser(name: "center_base", cen|)]'),
    'center'
  );
  assert.ok(riserArgs.edit.newValue.includes('center: (0mm, 0mm)'));
});

test('resolveHoverInfo provides machinist docs for risers, parallels, riser, parallel, and support', () => {
  const src = inWorkholding([
    'type: strap_clamps',
    '    risers: [riser(name: "center_base", center: (0mm, 0mm), size: (265mm, 250mm), z_top: -20mm, height: 25mm)]',
    '    parallels: [parallel(name: "par_1", center: (0mm, 40mm), size: (120mm, 12mm), z_top: -20mm, height: 25mm)]',
    '    stages: [stage(name: "2A", supports: [support(name: "wing_jack", center: (-180mm, 0mm), size: (40mm, 40mm), z_top: -20mm, height: 25mm)])]',
  ].join('\n'));

  for (const token of ['risers', 'parallels', 'riser', 'parallel', 'support']) {
    const idx = src.indexOf(token);
    assert.ok(idx >= 0, `source must contain ${token}`);
    const hover = resolveHoverInfo(src, idx + 1, FALLBACK_SCHEMA, null, 'mill_3axis');
    assert.ok(hover, `hover info must resolve for "${token}"`);
    assert.ok(hover.detail && hover.detail.length > 20, `hover detail for "${token}" must be descriptive`);
  }
});

/* =========================================================================
 * 3. 3D VISUALIZER UNDER-SUPPORT GEOMETRY, STAGE FILTERING & CACHE KEY
 * ========================================================================= */

const MOCHA_CENTER_RISER = {
  name: 'center_base',
  x_min: 192.5,
  x_max: 457.5,
  y_min: -52.5,
  y_max: 197.5,
  z_top: -20.0,
  z_bottom: -45.0,
  stage_name: null,
};

const MOCHA_STAGE_2A_JACK = {
  name: 'wing_jack_left',
  x_min: 30.0,
  x_max: 70.0,
  y_min: 52.5,
  y_max: 92.5,
  z_top: -20.0,
  z_bottom: -45.0,
  stage_name: '2A',
  installed_at_segment: 0,
  released_at_segment: 40,
};

const MOCHA_STAGE_2B_BLOCK = {
  name: 'center_shim_2b',
  x_min: 580.0,
  x_max: 620.0,
  y_min: 52.5,
  y_max: 92.5,
  z_top: -20.0,
  z_bottom: -45.0,
  stage_name: '2B',
  installed_at_segment: 40,
  released_at_segment: null,
};

const MOCHA_MILL_M = {
  stock_min: [0, 0, -20],
  stock_max: [650, 145, 0],
  workholding_type: 'strap_clamps',
  clamps: [],
  under_supports: [MOCHA_CENTER_RISER, MOCHA_STAGE_2A_JACK, MOCHA_STAGE_2B_BLOCK],
};

test('resolveUnderSupports reads setup.mill, setup, and top-level sim without cross-setup bleed', () => {
  // 1. From M.under_supports
  assert.equal(resolveUnderSupports(MOCHA_MILL_M, null, null).length, 3);

  // 2. Fallback to setup.under_supports
  const setupOnly = { setup_index: 1, under_supports: [MOCHA_CENTER_RISER], mill: { stock_min: [0, 0, -20], stock_max: [650, 145, 0] } };
  assert.equal(resolveUnderSupports(setupOnly.mill, setupOnly, null).length, 1);

  // 3. Fallback to top-level sim.under_supports on single-setup payload
  const simOnly = { under_supports: [MOCHA_CENTER_RISER], setups: [{ setup_index: 1, mill: { stock_min: [0, 0, -20], stock_max: [650, 145, 0] } }] };
  assert.equal(resolveUnderSupports(simOnly.setups[0].mill, simOnly.setups[0], simOnly).length, 1);

  // 4. Multi-setup payload: Setup 1 has NO risers, Setup 2 HAS risers, sim.under_supports mirrors Setup 2
  const multiSim = {
    under_supports: [MOCHA_CENTER_RISER],
    setups: [
      { setup_index: 1, mill: { stock_min: [0, 0, -20], stock_max: [650, 145, 0] } },
      { setup_index: 2, under_supports: [MOCHA_CENTER_RISER], mill: { stock_min: [0, 0, -20], stock_max: [650, 145, 0] } },
    ],
  };
  assert.equal(resolveUnderSupports(multiSim.setups[0].mill, multiSim.setups[0], multiSim).length, 0, 'Setup 1 must not inherit Setup 2 risers');
  assert.equal(resolveUnderSupports(multiSim.setups[1].mill, multiSim.setups[1], multiSim).length, 1, 'Setup 2 must see its own riser');
});

test('buildFixtureSolidAndEdgeMesh constructs exact 265x250x25mm bounds, steel-slate shading, and 12 CAD edges', () => {
  const Msingle = {
    stock_min: [0, 0, -20],
    stock_max: [650, 145, 0],
    workholding_type: 'strap_clamps',
    clamps: [],
    under_supports: [MOCHA_CENTER_RISER],
  };
  const built = buildFixtureSolidAndEdgeMesh(Msingle, 0, 'dark');
  assert.equal(built.triCount, 36, 'Single riser box must emit 12 triangles = 36 vertices');
  assert.equal(built.edgeCount, 24, 'Single riser box must emit 12 edges = 24 edge vertices');

  const b = meshBoundsFromTriData(built.triData, built.triCount);
  assert.equal(b.minX, 192.5);
  assert.equal(b.maxX, 457.5);
  assert.equal(b.minY, -52.5);
  assert.equal(b.maxY, 197.5);
  assert.equal(b.minZ, -45.0);
  assert.equal(b.maxZ, -20.0);

  // Top face (+Z normal) should be steel-slate #64748b (~0.392, 0.455, 0.545) â€” clearly distinct from orange clamps
  const topR = built.triData[6];
  const topG = built.triData[7];
  const topB = built.triData[8];
  assert.ok(Math.abs(topR - 0.392) < 0.01 && Math.abs(topG - 0.455) < 0.01 && Math.abs(topB - 0.545) < 0.01,
    `Expected steel-slate top color #64748b, got rgb(${topR.toFixed(3)}, ${topG.toFixed(3)}, ${topB.toFixed(3)})`);
});

test('filterActiveUnderSupports & buildFixtureSolidAndEdgeMesh honor setup-wide vs stage-scoped supports', () => {
  // Segment-bounded stage filtering (matching M.clamps):
  // Stage 2A at fxCount=10 -> center_base + wing_jack_left (2 boxes = 72 verts)
  const stage2A = filterActiveUnderSupports(MOCHA_MILL_M.under_supports, { fxCount: 10 });
  assert.deepEqual(stage2A.map((s) => s.name), ['center_base', 'wing_jack_left']);
  const mesh2A = buildFixtureSolidAndEdgeMesh(MOCHA_MILL_M, 10, 'dark');
  assert.equal(mesh2A.triCount, 72);

  // Stage 2B at fxCount=50 -> center_base + center_shim_2b (wing_jack_left hidden!)
  const stage2B = filterActiveUnderSupports(MOCHA_MILL_M.under_supports, { fxCount: 50 });
  assert.deepEqual(stage2B.map((s) => s.name), ['center_base', 'center_shim_2b']);
  const mesh2B = buildFixtureSolidAndEdgeMesh(MOCHA_MILL_M, 50, 'dark');
  assert.equal(mesh2B.triCount, 72);

  // Pure stage_name filtering without segment bounds (using activeStageName OR inferred from setup.segments):
  const noSegSupports = [
    MOCHA_CENTER_RISER,
    { ...MOCHA_STAGE_2A_JACK, installed_at_segment: undefined, released_at_segment: undefined },
    { ...MOCHA_STAGE_2B_BLOCK, installed_at_segment: undefined, released_at_segment: undefined },
  ];
  assert.deepEqual(
    filterActiveUnderSupports(noSegSupports, { activeStageName: '2A' }).map((s) => s.name),
    ['center_base', 'wing_jack_left']
  );
  assert.deepEqual(
    filterActiveUnderSupports(noSegSupports, { activeStageName: 'Stage 2B' }).map((s) => s.name),
    ['center_base', 'center_shim_2b']
  );

  // Infer stage name directly from setup.segments step_title prefixes
  const stagedSetup = {
    segments: [
      { kind: 'cut', step_title: '[2A End Clamps - partial] Face top' },
      { kind: 'pause', op_kind: 'clamp_swap', step_title: 'Clamp Swap: 2A -> 2B' },
      { kind: 'cut', step_title: '[2B Middle Clamp - remainder] Face top' },
    ],
  };
  assert.equal(inferActiveStageName(stagedSetup, 0), '2A End Clamps');
  assert.equal(inferActiveStageName(stagedSetup, 2), '2B Middle Clamp');
  assert.deepEqual(
    filterActiveUnderSupports(noSegSupports, { fxCount: 0, setup: stagedSetup }).map((s) => s.name),
    ['center_base', 'wing_jack_left']
  );
  assert.deepEqual(
    filterActiveUnderSupports(noSegSupports, { fxCount: 2, setup: stagedSetup }).map((s) => s.name),
    ['center_base', 'center_shim_2b']
  );
});

test('buildMill3FixtureCacheKey invalidates immediately on live under_supports edits & stage transitions', () => {
  const k2A = buildMill3FixtureCacheKey(MOCHA_MILL_M, 10, { simSource: 'plan', setupIdx: 0, theme: 'dark' });
  const k2B = buildMill3FixtureCacheKey(MOCHA_MILL_M, 50, { simSource: 'plan', setupIdx: 0, theme: 'dark' });
  assert.notEqual(k2A, k2B, 'Cache key must change across Stage 2A -> Stage 2B support swap');

  // Simulate user live-editing riser width from 265mm to 300mm
  const editedM = {
    ...MOCHA_MILL_M,
    under_supports: [
      { ...MOCHA_CENTER_RISER, x_min: 175.0, x_max: 475.0 },
      MOCHA_STAGE_2A_JACK,
      MOCHA_STAGE_2B_BLOCK,
    ],
  };
  const kEdited = buildMill3FixtureCacheKey(editedM, 10, { simSource: 'plan', setupIdx: 0, theme: 'dark' });
  assert.notEqual(k2A, kEdited, 'Cache key must change immediately when riser dimensions are edited');

  // Empty under_supports vs populated
  const noRiserM = { ...MOCHA_MILL_M, under_supports: [] };
  const kNone = buildMill3FixtureCacheKey(noRiserM, 10, { simSource: 'plan', setupIdx: 0, theme: 'dark' });
  assert.notEqual(k2A, kNone, 'Cache key must change when under_supports are added/removed');
  assert.equal(buildUnderSupportsCacheKey([], 0), '');
});

test('Legend chip Riser/Support shows ONLY when active setup has under_supports AND showFixtures is ON', () => {
  function makeMockLegendHost() {
    const els = new Map();
    const keys = [
      'cut', 'cmp-plan', 'cmp-gcode', 'cmp-div', 'cmp-hm-intol', 'cmp-hm-excess', 'cmp-hm-overcut',
      'rapid', 'cycle', 'probe', 'rtcp', 'fixture', 'under-support', 'crash', 'gouge',
      'targetcad', 'stepdiff-ok', 'stepdiff-uncut', 'stepdiff-over',
    ];
    for (const k of keys) els.set(k, { style: { display: 'none' } });
    return {
      els,
      hudLegendEl: {
        style: { display: 'none' },
        querySelector: (sel) => {
          const m = sel.match(/data-leg="([^"]+)"/);
          return m ? els.get(m[1]) || null : null;
        },
      },
    };
  }

  const { els, hudLegendEl } = makeMockLegendHost();
  const fakeViz = {
    hudLegendEl,
    showToolpaths: true,
    showRapids: true,
    showFixtures: true,
    showCompareHeatmap: false,
    showTargetCad: false,
    showStepDiff: false,
    simSource: 'plan',
    gcodeSimulation: null,
    gouges: [],
    targetCadMesh: null,
    stepDeviation: null,
    _mobileActiveSheet: null,
    _syncMobileLegendBar() {},
    _syncMobileSheetA() {},
    _getSetupDivergences() { return []; },
    _getCompareHeatmapData() { return null; },
    simulation: {
      flavor: 'mill_3axis',
      collisions: [],
      setups: [
        { setup_index: 1, mill: { stock_min: [0, 0, -20], stock_max: [650, 145, 0], clamps: [] } },
        { setup_index: 2, under_supports: [MOCHA_CENTER_RISER], mill: { stock_min: [0, 0, -20], stock_max: [650, 145, 0], clamps: [] } },
      ],
    },
    setupIdx: 0,
    _activeSetup() { return this.simulation.setups[this.setupIdx]; },
  };

  // Setup 1 (no under_supports): Riser/Support legend chip stays hidden
  ClearNCVisualizer.prototype._syncLegend.call(fakeViz);
  assert.equal(els.get('under-support').style.display, 'none', 'Legend chip must be hidden when setup has no under_supports');
  assert.equal(els.get('fixture').style.display, 'inline-flex');

  // Setup 2 (has under_supports, showFixtures=true): Riser/Support legend chip appears
  fakeViz.setupIdx = 1;
  ClearNCVisualizer.prototype._syncLegend.call(fakeViz);
  assert.equal(els.get('under-support').style.display, 'inline-flex', 'Legend chip must appear when active setup has under_supports');

  // Toggle showFixtures=false: Riser/Support legend chip hides
  fakeViz.showFixtures = false;
  ClearNCVisualizer.prototype._syncLegend.call(fakeViz);
  assert.equal(els.get('under-support').style.display, 'none', 'Legend chip must hide when Fixtures toggle is OFF');
});

/* =========================================================================
 * 4. MEASURE TOOL RAYCASTING & OVERHANG MEASUREMENT ON UNDER-SUPPORTS
 * ========================================================================= */

test('Measure Tool includes active under_supports in raycast/snap targets and measures exact 192.5mm overhang', () => {
  // Stage 2A primitives: center_base + wing_jack_left
  const prims2A = buildMill3FixturePrimitives(MOCHA_MILL_M, 10);
  const supportPrims2A = prims2A.filter((p) => p.category === 'under_support');
  assert.equal(supportPrims2A.length, 2, 'Stage 2A must expose 2 under_support Measure primitives');

  // Stage 2B primitives: center_base + center_shim_2b (wing_jack_left removed)
  const prims2B = buildMill3FixturePrimitives(MOCHA_MILL_M, 50);
  const supportPrims2B = prims2B.filter((p) => p.category === 'under_support');
  assert.equal(supportPrims2B.length, 2);
  assert.ok(supportPrims2B.some((p) => p.label.includes('center_base')));
  assert.ok(supportPrims2B.some((p) => p.label.includes('center_shim_2b')));
  assert.ok(!supportPrims2B.some((p) => p.label.includes('wing_jack_left')));

  // Raycast directly onto the exposed +Y ledge of the 265x250mm center riser (x=325, y=170, z=-20)
  const cam = {
    cx: 325, cy: 72.5, cz: -10,
    cosY: Math.cos(-0.65), sinY: Math.sin(-0.65),
    cosP: Math.cos(0.58), sinP: Math.sin(0.58),
    scale: 1.0,
    centerX: 500, centerY: 350,
  };
  const [sx, sy] = project3D(cam, 325, 175, -20);
  const ray = screenToRay3D(cam, sx, sy);
  const hit = raycastFixturePrimitives(ray, prims2A);
  assert.ok(hit, 'Raycast must hit the exposed top ledge of the 265x250mm center riser');
  assert.equal(hit.source, 'fixture');
  assert.equal(hit.fixtureCategory, 'under_support');
  assert.ok(hit.targetLabel.includes('center_base'), `Expected targetLabel to name center_base, got "${hit.targetLabel}"`);
  assert.ok(Math.abs(hit.z - (-20.0)) < 0.05, `Expected Z=-20.0mm on riser top, got ${hit.z}`);

  // Snap features must include the riser's left edge at X=192.5mm -> exact 192.5mm overhang from plate left edge X=0mm
  const features = extractFixtureSnapFeatures(supportPrims2A);
  assert.ok(features.edges.length >= 12, 'Under-support primitives must yield snap edges');
  assert.ok(features.corners.length >= 8, 'Under-support primitives must yield corner snap points');
  const leftTopEdge = features.edges.find(
    (e) =>
      Math.abs(e.a[0] - 192.5) < 1e-4 &&
      Math.abs(e.b[0] - 192.5) < 1e-4 &&
      Math.abs(e.a[2] - (-20.0)) < 1e-4
  );
  assert.ok(leftTopEdge, 'Must expose snap edge at center_base left edge X=192.5, Z=-20');

  const overhang = computeMeasurementMetrics(
    { x: 0, y: 72.5, z: -20 },
    { x: 192.5, y: 72.5, z: -20 },
    'mill3'
  );
  assert.ok(Math.abs(overhang.dist3d - 192.5) < 1e-4, `Expected 192.5mm overhang, got ${overhang.dist3d}`);
  assert.ok(Math.abs(overhang.dx - 192.5) < 1e-4);

  // MeasureController._getSceneFixtures invalidates cache when under_supports edits occur
  const mc = new MeasureController({});
  const fx1 = mc._getSceneFixtures({ kind: 'mill3', showFixtures: true, M: MOCHA_MILL_M, fxCount: 10 });
  const fx2 = mc._getSceneFixtures({
    kind: 'mill3',
    showFixtures: true,
    M: { ...MOCHA_MILL_M, under_supports: [{ ...MOCHA_CENTER_RISER, x_min: 175, x_max: 475 }] },
    fxCount: 10,
  });
  assert.notEqual(fx1, fx2, 'MeasureController fixture cache must rebuild when under_supports changes');
  assert.equal(fx2.primitives.filter((p) => p.category === 'under_support').length, 1);
});

test('3D fixture labels stay hidden by default and only appear on hover', () => {
  const proto = ClearNCVisualizer.prototype;
  const mock = Object.create(proto);
  mock.showFixtures = true;
  mock._hitFixtureBoxes = [];
  mock.stageEl = { clientWidth: 900, clientHeight: 600 };
  mock.diagTooltipEl = {
    className: '',
    style: {},
    innerHTML: '',
    offsetWidth: 220,
    offsetHeight: 56,
  };
  const proj = (x, y, z) => [400 + x, 300 - y, -z];
  mock._pushFixtureHitBox(proj, [-100, -60, -10, 10, 0, 15], {
    id: 'clamp:0:s1_clamp_1_mx',
    name: 's1_clamp_1_mx',
    kindLabel: 'STRAP CLAMP',
    color: '#fb923c',
    boundsStr: '40.0 Ã— 20.0mm Â· Top Z 15.0mm',
  });
  mock._pushFixtureHitBox(proj, [-85, -75, -5, 5, 15, 25], {
    id: 'clamp:1:s1_clamp_1_mx_stud',
    name: 's1_clamp_1_mx_stud',
    kindLabel: 'CLAMP STUD',
    color: '#fb923c',
    boundsStr: '10.0 Ã— 10.0mm Â· Top Z 25.0mm',
  });
  mock._pushFixtureHitBox(proj, [-20, 20, -25, -15, -25, -20], {
    id: 'sup:0:parallel_2_my',
    name: 'parallel_2_my',
    kindLabel: 'UNDER-SUPPORT',
    color: '#94a3b8',
    boundsStr: '40.0 Ã— 10.0mm Â· Z -25.0 to -20.0mm',
  });

  // Hovering empty canvas returns null
  assert.equal(mock._hitTestFixture(10, 10), null);
  // Hovering over the stud wins over the wider strap clamp underneath
  const studHit = mock._hitTestFixture(320, 300);
  assert.ok(studHit && studHit.name === 's1_clamp_1_mx_stud', `Expected stud hit, got ${studHit?.name}`);
  // Hovering over the strap body outside the stud hits the strap clamp
  const strapHit = mock._hitTestFixture(305, 300);
  assert.ok(strapHit && strapHit.name === 's1_clamp_1_mx', `Expected strap hit, got ${strapHit?.name}`);
  // Hovering over parallel hits parallel_2_my
  const supHit = mock._hitTestFixture(400, 320);
  assert.ok(supHit && supHit.name === 'parallel_2_my', `Expected parallel hit, got ${supHit?.name}`);

  mock._showFixtureTooltip(supHit, 400, 320);
  assert.equal(mock.diagTooltipEl.style.display, 'block');
  assert.ok(mock.diagTooltipEl.innerHTML.includes('parallel_2_my'));
  assert.ok(mock.diagTooltipEl.innerHTML.includes('UNDER-SUPPORT'));

  // Toggling fixtures OFF disables fixture hover picking
  mock.showFixtures = false;
  assert.equal(mock._hitTestFixture(400, 320), null);
});

console.log(`\nPASS: ${passed} plate-support UI & autocomplete tests passed.`);
