#!/usr/bin/env node
/**
 * ClearNC CI Web & WebAssembly Verification Helper (zero external dependencies).
 *
 * Usage:
 *   node scripts/ci_web_verify.mjs                   # Verify JS syntax + WASM schema + all examples
 *   node scripts/ci_web_verify.mjs --bundle-examples # Regenerate web/examples.json from examples/*.cnc first
 */

import fs from 'node:fs';
import path from 'node:path';
import { execFileSync } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');
const webDir = path.join(repoRoot, 'web');
const examplesDir = path.join(repoRoot, 'examples');
const examplesJsonPath = path.join(webDir, 'examples.json');
const wasmPath = path.join(webDir, 'clearnc.wasm');

const shouldBundle = process.argv.includes('--bundle-examples');

function parseExampleMeta(filename, source) {
  const id = filename.replace(/\.cnc$/i, '');
  const nameMatch = source.match(/program\s+"([^"]+)"/);
  const flavorMatch = source.match(/flavor\s*:\s*([a-zA-Z0-9_]+)/);
  return {
    id,
    name: nameMatch ? nameMatch[1] : id,
    flavor: flavorMatch ? flavorMatch[1] : 'mill_3axis',
    filename,
    source,
  };
}

function bundleExamples() {
  const files = fs
    .readdirSync(examplesDir)
    .filter((f) => f.endsWith('.cnc'))
    .sort((a, b) => a.localeCompare(b));
  const items = files.map((filename) => {
    const src = fs.readFileSync(path.join(examplesDir, filename), 'utf8');
    return parseExampleMeta(filename, src);
  });
  fs.writeFileSync(examplesJsonPath, JSON.stringify(items, null, 2) + '\n', 'utf8');
  console.log(`Bundled ${items.length} examples -> web/examples.json`);
}

function checkJsSyntax() {
  const jsFiles = fs
    .readdirSync(webDir)
    .filter((f) => f.endsWith('.js'))
    .sort((a, b) => a.localeCompare(b));
  for (const f of jsFiles) {
    execFileSync(process.execPath, ['--check', path.join(webDir, f)], { stdio: 'inherit' });
  }
  console.log(`JS syntax OK (${jsFiles.length} files checked)`);
}

async function verifyWasm() {
  if (!fs.existsSync(wasmPath)) {
    throw new Error(`Missing WebAssembly binary at ${wasmPath}`);
  }
  const wasmBytes = fs.readFileSync(wasmPath);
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
  if (!schema.engine_version || !Array.isArray(schema.machines) || schema.machines.length < 55) {
    throw new Error(
      `Invalid WASM schema: engine_version=${schema.engine_version}, machines=${schema.machines?.length} (expected >= 55)`
    );
  }

  const raw = JSON.parse(fs.readFileSync(examplesJsonPath, 'utf8'));
  const examples = Array.isArray(raw) ? raw : raw.examples;
  if (!Array.isArray(examples) || examples.length === 0) {
    throw new Error('web/examples.json is empty or malformed');
  }

  const diskCount = fs.readdirSync(examplesDir).filter((f) => f.endsWith('.cnc')).length;
  if (examples.length !== diskCount) {
    throw new Error(
      `web/examples.json count (${examples.length}) does not match examples/*.cnc (${diskCount})`
    );
  }

  let passed = 0;
  for (const item of examples) {
    const res = callJson('clearnc_compile', {
      source: item.source,
      optimize_tool_changes: true,
      resolution: 'standard',
    });
    const gcOk = Boolean(res.gcode_verification?.ok);
    const cols = res.simulation?.collision_count ?? -1;
    const gouges = res.gcode_verification?.part_gouges_total ?? -1;
    if (!res.ok || !gcOk || cols !== 0 || gouges !== 0) {
      throw new Error(
        `WASM verification failed for example '${item.id}': ok=${res.ok}, gcode_verify=${gcOk}, collisions=${cols}, gouges=${gouges}`
      );
    }
    passed++;
  }

  const canonicalByFlavor = {
    mill_3axis: examples.find((ex) => ex.id === 'sensor_bracket_mill3')?.source,
    mill_5axis: examples.find((ex) => ex.id === 'manifold_5sided_mill5')?.source,
    lathe: examples.find((ex) => ex.id === 'drive_shaft_lathe')?.source,
    mill_turn: examples.find((ex) => ex.id === 'drive_hub_integrex_i200st')?.source,
  };
  let machinesVerified = 0;
  for (const m of schema.machines) {
    const src = canonicalByFlavor[m.flavor];
    if (!src) {
      throw new Error(`No canonical example found for machine '${m.id}' (flavor=${m.flavor})`);
    }
    const res = callJson('clearnc_compile', {
      source: src,
      controller: m.id,
      optimize_tool_changes: true,
      resolution: 'standard',
    });
    const gcOk = Boolean(res.gcode_verification?.ok);
    const cols = res.simulation?.collision_count ?? -1;
    const gouges = res.gcode_verification?.part_gouges_total ?? -1;
    if (!res.ok || !gcOk || cols !== 0 || gouges !== 0) {
      throw new Error(
        `WASM verification failed for machine '${m.id}' (${m.flavor}): ok=${res.ok}, gcode_verify=${gcOk}, collisions=${cols}, gouges=${gouges}`
      );
    }
    machinesVerified++;
  }

  console.log(
    `WASM v${schema.engine_version} verified: ${machinesVerified}/${schema.machines.length} machines, ${passed}/${examples.length} examples (0 errors, 0 crashes, 0 gouges, ${(wasmBytes.length / 1024 / 1024).toFixed(2)} MB)`
  );
}

if (shouldBundle) {
  bundleExamples();
}
checkJsSyntax();
await verifyWasm();
execFileSync(process.execPath, [path.join(__dirname, 'test_step_tooling.mjs')], { stdio: 'inherit' });
execFileSync(process.execPath, [path.join(__dirname, 'test_team_client.mjs')], { stdio: 'inherit' });
execFileSync(process.execPath, [path.join(__dirname, 'test_mobile_ui.mjs')], { stdio: 'inherit' });
