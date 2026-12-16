#!/usr/bin/env node
/**
 * Automated Contract & Integration Tests for ClearNC Studio Issue #23:
 *  - Tool Crib schemas, validation, curated metric starters, JSON import/export
 *  - Decoupled T/H/D `tool_offsets` generation & live verification against `web/clearnc.wasm`
 *  - Local workspace persistence for tool_cribs, setup_presets, stepProviderConfig & blobs
 *  - Zero-import WebAssembly C-ABI (`alloc`, `free`, `result_ptr`, `result_len`, `step_to_nc_eval`)
 *    tested with a real hand-assembled minimal valid `.wasm` binary (success + error envelopes)
 *  - Built-in Mock STEP Provider -> ClearNC `.cnc` -> `clearnc.wasm` compile/verify (0 errors, 0 crashes, 0 gouges)
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');
const webDir = path.join(repoRoot, 'web');

import {
  TOOL_MATERIALS,
  normalizeToolMaterial,
  sanitizeMillTool,
  createInternalShopM80MillCrib,
  createDefaultToolCribs,
  createDefaultSetupPresets,
  validateTool,
  buildToolOffsetsMap,
  buildProviderMachineProfile,
  exportToolCribJson,
  importToolCribJson,
} from '../web/clearnc-tooling.js';
import { ClearNCWorkspace } from '../web/clearnc-workspace.js';
import {
  buildStepEvalRequest,
  createMockStepProvider,
  evaluateZeroImportWasmStep,
  computeSha256Hex,
} from '../web/clearnc-step-provider.js';
import {
  decodeStepCadMesh,
  computeStepDeviationAnalysis,
  transformCadMeshForSetup,
} from '../web/clearnc-step-preview.js';

/* ---------- Helper: Build a real zero-import .wasm fixture implementing the exact C-ABI ---------- */
function encodeU32Leb(val) {
  const out = [];
  let v = val >>> 0;
  do {
    let b = v & 0x7f;
    v >>>= 7;
    if (v !== 0) b |= 0x80;
    out.push(b);
  } while (v !== 0);
  return out;
}

function encodeI32Leb(val) {
  const out = [];
  let v = val | 0;
  let more = true;
  while (more) {
    let b = v & 0x7f;
    v >>= 7;
    if ((v === 0 && (b & 0x40) === 0) || (v === -1 && (b & 0x40) !== 0)) {
      more = false;
    } else {
      b |= 0x80;
    }
    out.push(b);
  }
  return out;
}

function encodeSection(id, bytes) {
  return [id, ...encodeU32Leb(bytes.length), ...bytes];
}

function encodeStr(str) {
  const b = Array.from(new TextEncoder().encode(str));
  return [...encodeU32Leb(b.length), ...b];
}

/**
 * Assemble a real, spec-valid WebAssembly module (zero host imports) that exports:
 *   memory, alloc(len)->ptr, free(ptr,len), result_ptr()->ptr, result_len()->len,
 *   step_to_nc_eval(step_ptr, step_len, req_ptr, req_len)->status
 * Embeds `responseJson` in a passive/active data segment at offset 1024 and uses a bump allocator at 4096.
 */
function buildFixtureProviderWasm(responseJson, returnStatus = 0) {
  const payload = Array.from(new TextEncoder().encode(responseJson));
  const resOffset = 1024;
  const resLen = payload.length;

  // Type section:
  // 0: (i32) -> (i32)           alloc
  // 1: (i32, i32) -> ()         free
  // 2: () -> (i32)              result_ptr, result_len
  // 3: (i32, i32, i32, i32)->i32 step_to_nc_eval
  const typeSection = encodeSection(1, [
    4,
    0x60, 1, 0x7f, 1, 0x7f,
    0x60, 2, 0x7f, 0x7f, 0,
    0x60, 0, 1, 0x7f,
    0x60, 4, 0x7f, 0x7f, 0x7f, 0x7f, 1, 0x7f,
  ]);

  // Function section: 5 functions (alloc=0, free=1, result_ptr=2, result_len=2, step_to_nc_eval=3)
  const funcSection = encodeSection(3, [5, 0, 1, 2, 2, 3]);

  // Memory section: 1 memory (min 2 pages = 128 KB)
  const memSection = encodeSection(5, [1, 0x00, 2]);

  // Global section: 1 mutable i32 global (bump pointer = 4096)
  const globalSection = encodeSection(6, [
    1,
    0x7f, 0x01, // mut i32
    0x41, ...encodeI32Leb(4096), 0x0b,
  ]);

  // Export section: memory + 5 functions
  const exportSection = encodeSection(7, [
    6,
    ...encodeStr('memory'), 0x02, 0,
    ...encodeStr('alloc'), 0x00, 0,
    ...encodeStr('free'), 0x00, 1,
    ...encodeStr('result_ptr'), 0x00, 2,
    ...encodeStr('result_len'), 0x00, 3,
    ...encodeStr('step_to_nc_eval'), 0x00, 4,
  ]);

  function encodeBody(locals, instrs) {
    const body = [...locals, ...instrs, 0x0b];
    return [...encodeU32Leb(body.length), ...body];
  }

  // alloc(len): local 1 = global.get 0; global.set 0 (local 1 + local 0); return local 1
  const bodyAlloc = encodeBody([1, 1, 0x7f], [
    0x23, 0x00, // global.get 0
    0x22, 0x01, // local.tee 1
    0x20, 0x00, // local.get 0
    0x6a,       // i32.add
    0x24, 0x00, // global.set 0
    0x20, 0x01, // local.get 1
  ]);
  // free(ptr, len): no-op
  const bodyFree = encodeBody([0], []);
  // result_ptr(): i32.const resOffset
  const bodyResPtr = encodeBody([0], [0x41, ...encodeI32Leb(resOffset)]);
  // result_len(): i32.const resLen
  const bodyResLen = encodeBody([0], [0x41, ...encodeI32Leb(resLen)]);
  // step_to_nc_eval(sp, sl, rp, rl): i32.const returnStatus
  const bodyEval = encodeBody([0], [0x41, ...encodeI32Leb(returnStatus)]);

  const codeSection = encodeSection(10, [
    5,
    ...bodyAlloc,
    ...bodyFree,
    ...bodyResPtr,
    ...bodyResLen,
    ...bodyEval,
  ]);

  // Data section: 1 active segment at memory 0, offset resOffset
  const dataSection = encodeSection(11, [
    1,
    0x00, 0x41, ...encodeI32Leb(resOffset), 0x0b,
    ...encodeU32Leb(payload.length),
    ...payload,
  ]);

  return new Uint8Array([
    0x00, 0x61, 0x73, 0x6d, // \0asm
    0x01, 0x00, 0x00, 0x00, // version 1
    ...typeSection,
    ...funcSection,
    ...memSection,
    ...globalSection,
    ...exportSection,
    ...codeSection,
    ...dataSection,
  ]);
}

/* ---------- Helper: Load real web/clearnc.wasm for live compile & offset checks ---------- */
async function loadClearNCWasm() {
  const wasmBytes = fs.readFileSync(path.join(webDir, 'clearnc.wasm'));
  const { instance } = await WebAssembly.instantiate(wasmBytes, {});
  const e = instance.exports;
  const enc = new TextEncoder();
  const dec = new TextDecoder('utf-8');

  function callJson(fnName, payload) {
    const data = enc.encode(JSON.stringify(payload ?? {}));
    const ptr = e.clearnc_alloc(data.length);
    try {
      new Uint8Array(e.memory.buffer, ptr, data.length).set(data);
      e[fnName](ptr, data.length);
      const outPtr = e.clearnc_result_ptr();
      const outLen = e.clearnc_result_len();
      return JSON.parse(dec.decode(new Uint8Array(e.memory.buffer, outPtr, outLen)));
    } finally {
      e.clearnc_free(ptr, data.length);
    }
  }

  e.clearnc_schema();
  const schema = JSON.parse(
    dec.decode(new Uint8Array(e.memory.buffer, e.clearnc_result_ptr(), e.clearnc_result_len()))
  );
  return { callJson, schema };
}

async function runTests() {
  // 1. Starter toolkits & validation
  const starters = createDefaultToolCribs();
  const millCrib = starters.find((c) => c.flavor === 'mill_3axis');
  const latheCrib = starters.find((c) => c.flavor === 'lathe');
  assert.ok(millCrib && millCrib.tools.length >= 10, 'Mill starter crib should have >= 10 metric tools');
  assert.ok(latheCrib && latheCrib.tools.length >= 8, 'Lathe starter crib should have >= 8 turret stations');

  for (const t of millCrib.tools) {
    const v = validateTool(t, 'mill_3axis');
    assert.equal(v.valid, true, `Starter mill tool ${t.assembly_id} invalid: ${v.errors.join('; ')}`);
  }
  for (const t of latheCrib.tools) {
    const v = validateTool(t, 'lathe');
    assert.equal(v.valid, true, `Starter lathe tool ${t.assembly_id} invalid: ${v.errors.join('; ')}`);
  }
  const starterCenterDrill = latheCrib.tools.find((t) => t.type === 'center_drill');
  assert.ok(starterCenterDrill, 'Lathe starter crib should include a center_drill');
  assert.equal(starterCenterDrill.angle_deg, 60, 'Starter ISO center drill should default to 60°');
  assert.equal(starterCenterDrill.body_dia_mm, 8, 'Starter Ø3.15mm ISO center drill should have Ø8mm body');
  const badCenterDrill = validateTool(
    { ...starterCenterDrill, angle_deg: 210, body_dia_mm: 2.0 },
    'lathe'
  );
  assert.equal(badCenterDrill.valid, false, 'Invalid center_drill angle and body_dia <= dia must fail validation');
  assert.ok(badCenterDrill.errors.length >= 2, 'Expected both angle and body_dia validation errors');

  // Invalid tool detection
  const badMill = validateTool({ assembly_id: '', name: '', category: 'end_mill', diameter_mm: -5, flute_length_mm: 20, reach_mm: 10, tool_number: 0, length_offset_number: 1, diameter_offset_number: 1 }, 'mill_3axis');
  assert.equal(badMill.valid, false, 'Invalid mill tool must fail validation');
  const badLathe = validateTool({ assembly_id: 'L1', name: 'Bad', type: 'od_turn', tool_number: 1, length_offset_number: 1, hand: 'center', tip_direction: 9 }, 'lathe');
  assert.equal(badLathe.valid, false, 'Invalid lathe tip/hand must fail validation');

  // 2. Export / Import Tool Crib JSON round-trip
  const exportedJson = exportToolCribJson(millCrib);
  const reimported = importToolCribJson(exportedJson, 'mill_3axis');
  assert.equal(reimported.tools.length, millCrib.tools.length);
  assert.equal(reimported.flavor, 'mill_3axis');
  assert.equal(reimported.tools[2].assembly_id, millCrib.tools[2].assembly_id);

  // 3. Workspace persistence (memory adapter)
  const ws = new ClearNCWorkspace({ forceBackend: 'memory' });
  await ws.init();
  assert.ok(ws.getActiveToolCrib('mill_3axis'), 'Workspace seeds active mill_3axis crib');
  assert.ok(ws.getActiveToolCrib('lathe'), 'Workspace seeds active lathe crib');
  const customPresets = await ws.saveSetupPresets({
    ...createDefaultSetupPresets(),
    material: { family: 'stainless', grade: 'SS304', customGrade: '' },
    stock: { mode: 'explicit', autoAllowanceMm: 3, millBlock: { x_mm: 110, y_mm: 75, z_mm: 25 }, latheBar: { dia_mm: 45, length_mm: 100, stickout_mm: 70 } },
  });
  assert.equal(customPresets.material.grade, 'SS304');
  assert.equal(ws.getSetupPresets().stock.mode, 'explicit');

  await ws.saveStepProviderConfig({ mode: 'url', url: 'https://example.com/provider.wasm' });
  assert.equal(ws.getStepProviderConfig().url, 'https://example.com/provider.wasm');

  const blobBytes = new Uint8Array([0x00, 0x61, 0x73, 0x6d, 1, 0, 0, 0]);
  const sha = await computeSha256Hex(blobBytes);
  await ws.saveProviderWasmBlob('test_blob', { name: 'test.wasm', bytes: blobBytes, sha256: sha });
  const loadedBlob = await ws.getProviderWasmBlob('test_blob');
  assert.equal(loadedBlob.sha256, sha);

  // 4. Zero-import WASM C-ABI fixture test (success + error envelopes)
  const okPayload = JSON.stringify({
    ok: true,
    process_family: 'mill_3axis',
    part_name: 'bracket',
    clearnc_source: 'clearnc v1\nprogram "bracket" {}',
    estimated_cycle_seconds: 42.5,
    warnings: [],
    errors: [],
  });
  const okWasm = buildFixtureProviderWasm(okPayload, 0);
  const okEval = await evaluateZeroImportWasmStep({
    wasmBytes: okWasm,
    stepBytes: new TextEncoder().encode('ISO-10303-21;\nHEADER;\nENDSEC;\nEND-ISO-10303-21;\n'),
    request: { part_name: 'bracket', controller: 'mitsubishi_m80' },
  });
  assert.equal(okEval.status, 0);
  assert.equal(okEval.ok, true);
  assert.equal(okEval.result.part_name, 'bracket');
  assert.equal(okEval.result.estimated_cycle_seconds, 42.5);

  const errPayload = JSON.stringify({
    ok: false,
    error: 'Undercut pocket requires 5-axis indexing',
  });
  const errWasm = buildFixtureProviderWasm(errPayload, 1);
  const errEval = await evaluateZeroImportWasmStep({
    wasmBytes: errWasm,
    stepBytes: new Uint8Array([1, 2, 3, 4]),
    request: { part_name: 'undercut_part' },
  });
  assert.equal(errEval.status, 1);
  assert.equal(errEval.ok, false);
  assert.match(errEval.result.error, /Undercut pocket/);

  // 5. Mock STEP Provider + Decoupled T/H/D `tool_offsets` -> Live `web/clearnc.wasm` compilation!
  const { callJson, schema } = await loadClearNCWasm();
  const mock = createMockStepProvider({ delayMs: 0 });
  const m80 = schema.machines.find((m) => m.id === 'mitsubishi_m80');
  const lynx = schema.machines.find((m) => m.flavor === 'lathe');
  assert.ok(m80 && lynx, 'Expected built-in mill & lathe machines in WASM schema');

  // Customize decoupled T/H/D on EM-10 in mill crib (T14, H24, D34) to prove offsets wire all the way to G-code!
  const customMillCrib = JSON.parse(JSON.stringify(millCrib));
  const em10 = customMillCrib.tools.find((t) => t.assembly_id === 'EM-10');
  em10.tool_number = 14;
  em10.pocket = 14;
  em10.length_offset_number = 24;
  em10.diameter_offset_number = 34;

  const millReq = buildStepEvalRequest({
    partName: 'sensor_mount.step',
    processOverride: 'auto',
    materialFamily: 'aluminum',
    materialGrade: 'AL6061-T6',
    controller: m80.id,
    machine: m80,
    tools: customMillCrib.tools,
    stock: { mode: 'auto', autoAllowanceMm: 2 },
    workholding: createDefaultSetupPresets().workholding,
  });
  assert.equal(millReq.machine_profile.controller, m80.id);
  assert.ok(millReq.machine_profile.travels.x > 0);

  const millStepResp = await mock.evaluate(
    new TextEncoder().encode('ISO-10303-21;\nFILE_NAME("sensor_mount.step");\nPLANE();\nEND-ISO-10303-21;\n'),
    millReq
  );
  assert.equal(millStepResp.ok, true);
  assert.equal(millStepResp.process_family, 'mill_3axis');

  const millOffsets = buildToolOffsetsMap(customMillCrib, millStepResp.clearnc_source);
  assert.equal(millOffsets['EM-10'].tool_number, 14);
  assert.equal(millOffsets['EM-10'].length_offset_number, 24);
  assert.equal(millOffsets['EM-10'].diameter_offset_number, 34);

  const millCompiled = callJson('clearnc_compile', {
    source: millStepResp.clearnc_source,
    controller: m80.id,
    tool_offsets: millOffsets,
    optimize_tool_changes: true,
    resolution: 'standard',
  });
  assert.equal(millCompiled.ok, true, 'Mock 3-axis STEP program must compile cleanly in clearnc.wasm');
  assert.equal(millCompiled.gcode_verification?.ok, true, 'Mock 3-axis STEP G-code must pass verifier');
  assert.equal(millCompiled.simulation?.collision_count, 0, 'Mock 3-axis STEP program must have 0 collisions');
  assert.equal(millCompiled.gcode_verification?.part_gouges_total, 0, 'Mock 3-axis STEP program must have 0 gouges');
  const extractNc = (g) => (typeof g === 'string' ? g : Object.values(g || {}).join('\n'));
  const millNc = extractNc(millCompiled.gcode);
  assert.match(millNc, /T14\b/, 'Compiled mill G-code must emit decoupled T14 from Tool Crib');
  assert.match(millNc, /H24\b/, 'Compiled mill G-code must emit decoupled H24 from Tool Crib');

  // Lathe STEP round-trip with decoupled T0717 turret station/offset
  const customLatheCrib = JSON.parse(JSON.stringify(latheCrib));
  const odCnmg = customLatheCrib.tools.find((t) => t.assembly_id === 'OD-CNMG');
  odCnmg.tool_number = 7;
  odCnmg.length_offset_number = 17;

  const latheReq = buildStepEvalRequest({
    partName: 'drive_shaft.stp',
    processOverride: 'auto',
    materialFamily: 'steel',
    materialGrade: 'EN8',
    controller: lynx.id,
    machine: lynx,
    tools: customLatheCrib.tools,
    stock: { mode: 'explicit', latheBar: { dia_mm: 42, length_mm: 95, stickout_mm: 65 } },
    workholding: createDefaultSetupPresets().workholding,
  });
  assert.equal(latheReq.stock_override.shape, 'round_bar');

  const latheStepResp = await mock.evaluate(
    new TextEncoder().encode('ISO-10303-21;\nFILE_NAME("drive_shaft.stp");\nCONICAL_SURFACE();\nEND-ISO-10303-21;\n'),
    latheReq
  );
  assert.equal(latheStepResp.ok, true);
  assert.equal(latheStepResp.process_family, 'lathe');

  const latheOffsets = buildToolOffsetsMap(customLatheCrib, latheStepResp.clearnc_source);
  const latheCompiled = callJson('clearnc_compile', {
    source: latheStepResp.clearnc_source,
    controller: lynx.id,
    tool_offsets: latheOffsets,
    optimize_tool_changes: true,
    resolution: 'standard',
  });
  assert.equal(latheCompiled.ok, true, 'Mock lathe STEP program must compile cleanly in clearnc.wasm');
  assert.equal(latheCompiled.gcode_verification?.ok, true, 'Mock lathe STEP G-code must pass verifier');
  assert.equal(latheCompiled.simulation?.collision_count, 0, 'Mock lathe STEP program must have 0 collisions');
  assert.equal(latheCompiled.gcode_verification?.part_gouges_total, 0, 'Mock lathe STEP program must have 0 gouges');
  const latheNc = extractNc(latheCompiled.gcode);
  assert.match(latheNc, /T0717\b/, 'Compiled lathe G-code must emit decoupled T0717 from Tool Crib');

  // 6. v0.2.0 Preview & Target CAD Overlay mesh decoding (both mill & lathe axisMap)
  const prevResp = await mock.evaluate(
    new TextEncoder().encode('ISO-10303-21;\nFILE_NAME("sensor_mount.step");\nPLANE();\nEND-ISO-10303-21;\n'),
    { part_name: 'sensor_mount', preview_only: true }
  );
  assert.equal(prevResp.ok, true);
  assert.equal(prevResp.clearnc_source, '');
  assert.equal(prevResp.cad_mesh?.format, 'indexed_f32_le_b64');
  assert.equal(prevResp.cad_mesh?.frame, 'raw_step');
  const decodedMill = decodeStepCadMesh(prevResp.cad_mesh);
  assert.equal(decodedMill.triangleCount, 12);
  assert.equal(decodedMill.edgeVertexCount, 24);
  assert.ok(decodedMill.dimensions.x > 0 && decodedMill.dimensions.y > 0 && decodedMill.dimensions.z > 0);

  const latheMeshResp = await mock.evaluate(
    new TextEncoder().encode('ISO-10303-21;\nFILE_NAME("drive_shaft.stp");\nCONICAL_SURFACE();\nEND-ISO-10303-21;\n'),
    buildStepEvalRequest({
      partName: 'drive_shaft.stp',
      processOverride: 'lathe',
      controller: lynx.id,
      machine: lynx,
      tools: customLatheCrib.tools,
      includeCadMesh: true,
    })
  );
  assert.equal(latheMeshResp.cad_mesh?.frame, 'op1_datum');
  assert.equal(latheMeshResp.cad_mesh?.coordinate_convention, 'lathe_op1_spindle_z');
  const decodedLathe = decodeStepCadMesh(latheMeshResp.cad_mesh, { axisMap: 'lathe_z_to_x' });
  assert.equal(decodedLathe.triangleCount, 12);
  assert.ok(decodedLathe.bbox.min[0] < 0 && decodedLathe.bbox.max[0] <= 0.01, 'Lathe Z->X axis mapping puts part along -X');

  // 7. STEP-vs-Machined Deviation Analysis (Match %, Overcut, Uncut, Direct-on-Solid latheDiff & millCellStatus)
  const latheDev = computeStepDeviationAnalysis(latheMeshResp.cad_mesh, latheCompiled.simulation);
  assert.equal(latheDev.available, true, 'Lathe STEP deviation analysis should be available');
  assert.ok(latheDev.matchPct >= 0 && latheDev.matchPct <= 100, 'Match % must be in [0, 100]');
  assert.ok(latheDev.reachableAreaMm2 > 0, 'Lathe deviation must compute positive reachable surface area (mm²)');
  assert.ok(latheDev.matchedAreaMm2 >= 0 && latheDev.uncutAreaMm2 >= 0 && latheDev.overcutAreaMm2 >= 0);
  assert.ok(latheDev.heatmapTriVertexCount >= 0 && latheDev.heatmapTriVertexCount % 3 === 0, 'Mismatch-only heatmap must contain valid triangles');
  assert.ok(Array.isArray(latheDev.findings) && latheDev.findings.length > 0, 'Deviation analysis must emit human-readable findings');
  assert.ok(latheDev.latheDiff, 'Lathe deviation analysis must produce latheDiff for direct-on-solid coloring');
  assert.ok(latheDev.latheDiff.targetOd instanceof Float32Array, 'latheDiff.targetOd must be Float32Array');
  assert.ok(latheDev.latheDiff.odStatus instanceof Uint8Array, 'latheDiff.odStatus must be Uint8Array');
  assert.equal(latheDev.millCellStatus, null, 'Lathe deviation analysis should not set millCellStatus');

  // Synthetic lathe cone-vs-cylinder test verifying matched + uncut areas, uncut odStatus bins, and cutaway pin
  const makeMeshB64 = (positions, indices) => {
    const posArr = new Float32Array(positions);
    const idxArr = new Uint32Array(indices);
    let minX = Infinity, minY = Infinity, minZ = Infinity;
    let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;
    for (let i = 0; i < posArr.length; i += 3) {
      minX = Math.min(minX, posArr[i]); maxX = Math.max(maxX, posArr[i]);
      minY = Math.min(minY, posArr[i + 1]); maxY = Math.max(maxY, posArr[i + 1]);
      minZ = Math.min(minZ, posArr[i + 2]); maxZ = Math.max(maxZ, posArr[i + 2]);
    }
    return {
      format: 'indexed_f32_le_b64',
      frame: 'op1_datum',
      positions_f32_b64: Buffer.from(posArr.buffer).toString('base64'),
      indices_u32_b64: Buffer.from(idxArr.buffer).toString('base64'),
      bbox_mm: { min: [minX, minY, minZ], max: [maxX, maxY, maxZ] },
    };
  };

  // Build revolved 2-step target cylinder: Z in [-40..-20] at R=20 (matched), Z in [-20..0] at R=15 (uncut on R=20 bar)
  const lathePos = [];
  const latheIdx = [];
  const segs = 24;
  const pushRing = (z, r) => {
    const base = lathePos.length / 3;
    for (let s = 0; s < segs; s++) {
      const a = (s / segs) * Math.PI * 2;
      lathePos.push(Math.cos(a) * r, Math.sin(a) * r, z);
    }
    return base;
  };
  const connectRings = (b0, b1) => {
    for (let s = 0; s < segs; s++) {
      const n = (s + 1) % segs;
      latheIdx.push(b0 + s, b0 + n, b1 + n, b0 + s, b1 + n, b1 + s);
    }
  };
  const rA = pushRing(-40, 20);
  const rB = pushRing(-20, 20);
  const rC = pushRing(-20, 15);
  const rD = pushRing(0, 15);
  connectRings(rA, rB);
  connectRings(rC, rD);
  const synLatheMesh = { ...makeMeshB64(lathePos, latheIdx), coordinate_convention: 'lathe_op1_spindle_z' };
  const nBinsSyn = 81;
  const zBinsSyn = Array.from({ length: nBinsSyn }, (_, i) => -40 + i * 0.5);
  const odSyn = Array.from({ length: nBinsSyn }, () => 20.0);
  const idSyn = Array.from({ length: nBinsSyn }, () => 0.0);
  const synLatheDev = computeStepDeviationAnalysis(synLatheMesh, {
    flavor: 'lathe',
    setups: [{ lathe: { z_bins: zBinsSyn, final_od_r: odSyn, final_id_r: idSyn, bin_size_mm: 0.5 } }],
  });
  assert.equal(synLatheDev.available, true);
  assert.ok(synLatheDev.matchedAreaMm2 > 0, 'Synthetic lathe diff must report matchedAreaMm2 > 0');
  assert.ok(synLatheDev.uncutAreaMm2 > 0, 'Synthetic lathe diff must report uncutAreaMm2 > 0');
  assert.ok(synLatheDev.latheDiff.odStatus.some((v) => v === 1), 'latheDiff.odStatus must flag uncut bins (=1)');
  assert.ok(synLatheDev.latheDiff.odStatus.some((v) => v === 0), 'latheDiff.odStatus must keep matched bins (=0)');
  assert.ok(
    Array.isArray(synLatheDev.worstUncutPos) && Math.abs(synLatheDev.worstUncutPos[1]) < 1e-6 && synLatheDev.worstUncutPos[2] > 15,
    'Lathe uncut callout pin should sit on the front vertical cutaway plane [z, 0, rMid]'
  );

  // Synthetic 3-axis mill grid tests: 100% matched -> all-zero millCellStatus; mismatched -> uncut (=1) & overcut (=2)
  const millQuadMesh = makeMeshB64(
    [
      0, 0, 10, 20, 0, 10, 20, 20, 10, 0, 20, 10, // top face at Z=10
    ],
    [0, 1, 2, 0, 2, 3]
  );
  const nxM = 20, nyM = 20;
  const makeMillSim = (zFn) => {
    const grid = new Array(nxM * nyM);
    for (let iy = 0; iy < nyM; iy++) {
      for (let ix = 0; ix < nxM; ix++) {
        grid[iy * nxM + ix] = zFn(ix + 0.5, iy + 0.5);
      }
    }
    return {
      flavor: 'mill_3axis',
      setups: [{
        mill: {
          nx: nxM,
          ny: nyM,
          stock_min: [0, 0, 0],
          stock_max: [20, 20, 15],
          final_z: grid,
        },
      }],
    };
  };
  const millMatchDev = computeStepDeviationAnalysis(millQuadMesh, makeMillSim(() => 10.0));
  assert.equal(millMatchDev.available, true);
  assert.equal(millMatchDev.matchPct, 100, '100% matched mill grid should score 100%');
  assert.ok(millMatchDev.millCellStatus instanceof Uint8Array, 'Mill diff must produce Uint8Array millCellStatus');
  assert.equal(millMatchDev.millCellStatus.length, nxM * nyM);
  assert.ok(millMatchDev.millCellStatus.every((v) => v === 0), '100% matched mill grid must have all-zero millCellStatus');

  const millMismatchDev = computeStepDeviationAnalysis(
    millQuadMesh,
    makeMillSim((x) => (x < 6 ? 13.0 : x > 14 ? 7.0 : 10.0))
  );
  assert.equal(millMismatchDev.available, true);
  assert.ok(millMismatchDev.uncutPct > 0 && millMismatchDev.overcutPct > 0, 'Mismatched mill grid must detect both uncut and overcut');
  assert.ok(millMismatchDev.uncutAreaMm2 > 0 && millMismatchDev.overcutAreaMm2 > 0 && millMismatchDev.matchedAreaMm2 > 0);
  assert.ok(millMismatchDev.millCellStatus.some((v) => v === 1), 'Mismatched millCellStatus must contain uncut (=1) cells');
  assert.ok(millMismatchDev.millCellStatus.some((v) => v === 2), 'Mismatched millCellStatus must contain overcut (=2) cells');
  assert.ok(millMismatchDev.millCellStatus.some((v) => v === 0), 'Mismatched millCellStatus must keep matched (=0) cells');

  // 7b. Multi-setup Op 2 (180-deg flip_front_to_back) CAD mesh transform + STEP deviation
  const op2BoxVerts = new Float32Array([
    // Bottom face in Op 1 (Z=-14, normal -Z) -> becomes Op 2 TOP face at Z=-2, normal +Z!
    -10, -10, -14,  10, -10, -14,  10, 10, -14,
    -10, -10, -14,  10,  10, -14, -10, 10, -14,
    // Top face in Op 1 (Z=-2, normal +Z) -> becomes Op 2 BOTTOM face at Z=-14, normal -Z!
    -10, -10, -2,   10,  10, -2,   10, -10, -2,
    -10, -10, -2,  -10,  10, -2,   10,  10, -2,
  ]);
  const op2BoxNorms = new Float32Array([
    0, 0, -1,  0, 0, -1,  0, 0, -1,
    0, 0, -1,  0, 0, -1,  0, 0, -1,
    0, 0,  1,  0, 0,  1,  0, 0,  1,
    0, 0,  1,  0, 0,  1,  0, 0,  1,
  ]);
  const op2CadMesh = {
    frame: 'op1_datum',
    pos_f32_b64: Buffer.from(op2BoxVerts.buffer).toString('base64'),
    norm_f32_b64: Buffer.from(op2BoxNorms.buffer).toString('base64'),
    bbox_mm: { min: [-10, -10, -14], max: [10, 10, -2] },
  };
  const op2Grid = new Float32Array(nxM * nyM).fill(-2.0);
  const multiSetupSim = {
    flavor: 'mill_3axis',
    setups: [
      {
        setup_index: 1,
        orientation: '+Z',
        mill: { nx: nxM, ny: nyM, stock_min: [-12, -12, -16], stock_max: [12, 12, 0], final_z: op2Grid },
      },
      {
        setup_index: 2,
        orientation: '-Z',
        mill: {
          nx: nxM,
          ny: nyM,
          flip: 'flip_front_to_back',
          from_setup: 1,
          stock_min: [-12, -12, -14],
          stock_max: [12, 12, 0],
          final_z: op2Grid,
        },
      },
    ],
  };
  const flippedMesh = transformCadMeshForSetup(op2CadMesh, multiSetupSim, 1);
  assert.equal(flippedMesh.frame, 'setup_datum');
  assert.equal(flippedMesh.setup_idx, 1);
  assert.ok(Math.abs(flippedMesh.bbox_mm.min[2] - (-14)) < 1e-4, `Op 2 min Z should sit on parallels (-14), got ${flippedMesh.bbox_mm.min[2]}`);
  assert.ok(Math.abs(flippedMesh.bbox_mm.max[2] - (-2)) < 1e-4, `Op 2 max Z should be finished top (-2), got ${flippedMesh.bbox_mm.max[2]}`);
  const op2Dev = computeStepDeviationAnalysis(op2CadMesh, multiSetupSim, { setupIdx: 1 });
  assert.equal(op2Dev.available, true);
  assert.equal(op2Dev.setupIdx, 1);
  assert.equal(op2Dev.matchPct, 100, `Op 2 matched face should score 100%, got ${op2Dev.matchPct}%`);
  assert.equal(op2Dev.overcutPct, 0);

  // Op 2 underside pocket wall matching via `bottom_z`: vertical wall at x=0 (inward x<0 solid,
  // outward x>0 cut from underside in Op 1 so bottom_z = -6 while final_z = -2).
  const op2BottomGrid = new Float32Array(nxM * nyM);
  for (let iy = 0; iy < nyM; iy++) {
    for (let ix = 0; ix < nxM; ix++) {
      const px = -12 + (ix + 0.5) * (24 / nxM);
      op2BottomGrid[iy * nxM + ix] = px > 0 ? -6 : -14;
    }
  }
  // Vertical wall triangle at x = 0, y in [-4, 4], z in [-13, -7], outward normal (+1, 0, 0)
  const wallPos = new Float32Array([
    0, -4, -13,  0, 4, -13,  0, 4, -7,
    0, -4, -13,  0, 4, -7,   0, -4, -7,
  ]);
  const wallNorm = new Float32Array([
    1, 0, 0,  1, 0, 0,  1, 0, 0,
    1, 0, 0,  1, 0, 0,  1, 0, 0,
  ]);
  const wallCadMesh = {
    frame: 'setup_datum',
    setup_idx: 1,
    bbox_mm: { min: [-10, -10, -14], max: [10, 10, -2] },
    pos_f32_b64: Buffer.from(wallPos.buffer).toString('base64'),
    norm_f32_b64: Buffer.from(wallNorm.buffer).toString('base64'),
  };
  const op2WithBottomSim = {
    ...multiSetupSim,
    setups: [
      multiSetupSim.setups[0],
      {
        ...multiSetupSim.setups[1],
        mill: { ...multiSetupSim.setups[1].mill, bottom_z: op2BottomGrid },
      },
    ],
  };
  const op2BottomWallDev = computeStepDeviationAnalysis(wallCadMesh, op2WithBottomSim, { setupIdx: 1 });
  assert.equal(op2BottomWallDev.matchPct, 100, `Op 2 underside pocket wall cut in Op 1 should match 100%, got ${op2BottomWallDev.matchPct}%`);
  assert.equal(op2BottomWallDev.uncutPct, 0);
  assert.equal(op2BottomWallDev.overcutPct, 0);

  // 8. Tool substrate separation (Plain M2 HSS vs Cobalt HSS vs Coated Carbide vs Indexable) & M80 Shop Crib
  const matIds = TOOL_MATERIALS.map((m) => m.id);
  assert.ok(matIds.includes('hss') && matIds.includes('hss_co') && matIds.includes('coated_carbide') && matIds.includes('indexable'));
  assert.equal(normalizeToolMaterial('hss_co'), 'hss_co');
  assert.equal(normalizeToolMaterial('cobalt'), 'hss_co');
  assert.equal(normalizeToolMaterial('coated_carbide'), 'coated_carbide');
  assert.equal(normalizeToolMaterial('hss'), 'hss');

  const hssCoDrill = sanitizeMillTool({
    assembly_id: 'DR-CO-8',
    category: 'drill_bit',
    diameter_mm: 8,
    tool_material: 'hss_co',
    depth_ref: 'full_dia',
    comp_mode: 'wear',
  });
  assert.equal(hssCoDrill.tool_material, 'hss_co', 'Cobalt HSS must NOT be coerced to carbide');
  assert.equal(hssCoDrill.depth_ref, 'full_dia');
  assert.equal(hssCoDrill.comp_mode, 'wear');

  const m80Crib = createInternalShopM80MillCrib();
  assert.equal(m80Crib.machineId, 'mitsubishi_m80');
  assert.equal(m80Crib.tools.length, 11);
  for (const t of m80Crib.tools) {
    const v = validateTool(t, 'mill_3axis');
    assert.equal(v.valid, true, `M80 shop tool ${t.assembly_id} invalid: ${v.errors.join('; ')}`);
  }
  const drill65 = m80Crib.tools.find((t) => t.assembly_id === 'drill_65');
  assert.ok(drill65 && drill65.tool_material === 'hss' && drill65.depth_ref === 'full_dia' && drill65.angle_deg === 118);
  const face63 = m80Crib.tools.find((t) => t.assembly_id === 'face_63');
  assert.ok(face63 && face63.tool_material === 'indexable' && face63.max_step_over_pct === 60 && face63.center_cutting === false);
  const strictReq = buildStepEvalRequest({
    partName: 'mocha_plate.step',
    materialFamily: 'stainless',
    materialGrade: 'SS304',
    controller: 'mitsubishi_m80',
    tools: m80Crib.tools,
    strictOwnedTools: true,
    optionalStop: true,
  });
  assert.equal(strictReq.strict_owned_tools, true);
  assert.equal(strictReq.optional_stop, true);

  // Phase 4: Verify static GitHub Pages host skips `/api/team/config` probe (zero 404 console spam)
  const { TeamWorkspaceClient } = await import(new URL('../web/clearnc-team.js', import.meta.url));
  let probeCalled = false;
  const ghPagesTeam = new TeamWorkspaceClient({
    location: { protocol: 'https:', hostname: 'primeformlabs.github.io', origin: 'https://primeformlabs.github.io' },
    fetch: async () => {
      probeCalled = true;
      return { ok: false, status: 404 };
    },
  });
  const ghCfg = await ghPagesTeam.probeConfig();
  assert.equal(ghCfg.enabled, false);
  assert.equal(probeCalled, false, 'Static *.github.io host without explicit apiBase must NOT issue 404 /api/team/config probe');

  // Phase 4: Verify Visualizer ownerKey guard prevents cross-part stale STEP deviation in Code-only mode
  const vizSrc = fs.readFileSync(new URL('../web/clearnc-visualizer.js', import.meta.url), 'utf8');
  assert.ok(vizSrc.includes('_targetCadMeshOwnerKey') && vizSrc.includes('_simulationOwnerKey'), 'Visualizer must track mesh/simulation ownerKey to prevent cross-part stale STEP Match');
  const studioSrc = fs.readFileSync(new URL('../web/clearnc-studio.js', import.meta.url), 'utf8');
  assert.ok(studioSrc.includes('deferDeviation: Boolean(compile)') && studioSrc.includes('ownerKey: this._activeFileOwnerKey'), 'Studio must pass ownerKey and deferDeviation on file switch');

  console.log(
    'STEP Provider & Tooling Infrastructure tests OK: starters, JSON round-trip, workspace persistence, zero-import WASM C-ABI fixture (ok + err), v0.2.0 cad_mesh preview/overlay/deviation analysis (latheDiff + millCellStatus), and live clearnc.wasm decoupled T/H/D (T14/H24 & T0717) verified (0 errors, 0 crashes, 0 gouges).'
  );
}

runTests().catch((err) => {
  console.error(err);
  process.exit(1);
});
