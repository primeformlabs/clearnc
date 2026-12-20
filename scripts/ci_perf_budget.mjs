#!/usr/bin/env node
/**
 * ClearNC CI Performance & Size Budget Gate (zero external dependencies).
 *
 * Checks:
 *   (a) web/clearnc.wasm raw size <= --max-mb (default 6.0 MB); also prints gzip-9 size.
 *   (b) Median WASM `clearnc_compile` latency over every examples/*.cnc:
 *         - MOCHA-01 (mocha01_bedplate_multistage_mill3.cnc) <= --max-mocha-ms (default 6500)
 *         - sum of per-example medians                       <= --max-total-ms (default 16000)
 *
 * Usage:
 *   node scripts/ci_perf_budget.mjs [--wasm PATH] [--max-mb 6.0] [--max-mocha-ms 6500]
 *                                   [--max-total-ms 16000] [--runs 5] [--warmup 1]
 */

import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';
import { fileURLToPath } from 'node:url';

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(__dirname, '..');
const examplesDir = path.join(repoRoot, 'examples');
const MOCHA_FILE = 'mocha01_bedplate_multistage_mill3.cnc';

function parseArgs(argv) {
  const opts = {
    wasm: path.join(repoRoot, 'web', 'clearnc.wasm'),
    maxMb: 6.0,
    maxMochaMs: 6500,
    maxTotalMs: 16000,
    runs: 5,
    warmup: 1,
  };
  const num = (name, v) => {
    const n = Number(v);
    if (!Number.isFinite(n) || n <= 0) {
      console.error(`Invalid value for ${name}: ${v}`);
      process.exit(2);
    }
    return n;
  };
  for (let i = 0; i < argv.length; i++) {
    const a = argv[i];
    const [flag, inline] = a.includes('=') ? [a.slice(0, a.indexOf('=')), a.slice(a.indexOf('=') + 1)] : [a, undefined];
    const val = () => (inline !== undefined ? inline : argv[++i]);
    switch (flag) {
      case '--wasm': opts.wasm = path.resolve(val()); break;
      case '--max-mb': opts.maxMb = num(flag, val()); break;
      case '--max-mocha-ms': opts.maxMochaMs = num(flag, val()); break;
      case '--max-total-ms': opts.maxTotalMs = num(flag, val()); break;
      case '--runs': opts.runs = Math.floor(num(flag, val())); break;
      case '--warmup': opts.warmup = Math.floor(Number(val())) || 0; break;
      case '--help':
      case '-h':
        console.log(fs.readFileSync(fileURLToPath(import.meta.url), 'utf8').split('*/')[0].replace(/^#!.*\n/, ''));
        process.exit(0);
      default:
        console.error(`Unknown argument: ${a}`);
        process.exit(2);
    }
  }
  return opts;
}

function median(xs) {
  const s = [...xs].sort((a, b) => a - b);
  const m = s.length >> 1;
  return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2;
}

const opts = parseArgs(process.argv.slice(2));
const failures = [];

if (!fs.existsSync(opts.wasm)) {
  console.error(`Missing WebAssembly binary at ${opts.wasm}`);
  process.exit(1);
}
const wasmBytes = fs.readFileSync(opts.wasm);

// ---- (a) size budget ----
const rawMb = wasmBytes.length / 1024 / 1024;
const gz = zlib.gzipSync(wasmBytes, { level: 9 });
console.log(
  `WASM size: raw ${wasmBytes.length} bytes (${rawMb.toFixed(2)} MB), gzip-9 ${gz.length} bytes (${(gz.length / 1024 / 1024).toFixed(2)} MB); ceiling ${opts.maxMb.toFixed(2)} MB`
);
if (rawMb > opts.maxMb) {
  failures.push(`WASM raw size ${rawMb.toFixed(2)} MB exceeds ceiling ${opts.maxMb.toFixed(2)} MB`);
}

// ---- (b) latency budget ----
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

const files = fs
  .readdirSync(examplesDir)
  .filter((f) => f.endsWith('.cnc'))
  .sort((a, b) => a.localeCompare(b));
if (!files.includes(MOCHA_FILE)) {
  failures.push(`Missing MOCHA-01 example examples/${MOCHA_FILE}`);
}

let total = 0;
let mocha = null;
console.log(`\nMedian clearnc_compile latency (${opts.runs} runs, ${opts.warmup} warmup) over ${files.length} examples:`);
for (const f of files) {
  const source = fs.readFileSync(path.join(examplesDir, f), 'utf8');
  const req = { source, optimize_tool_changes: true, resolution: 'standard' };
  let ok = true;
  for (let i = 0; i < opts.warmup; i++) callJson('clearnc_compile', req);
  const times = [];
  for (let i = 0; i < opts.runs; i++) {
    const t0 = performance.now();
    const res = callJson('clearnc_compile', req);
    times.push(performance.now() - t0);
    if (!res.ok) ok = false;
  }
  const med = median(times);
  total += med;
  if (f === MOCHA_FILE) mocha = med;
  console.log(`  ${ok ? 'ok  ' : 'FAIL'} ${f.padEnd(48)} ${med.toFixed(1).padStart(8)} ms`);
  if (!ok) failures.push(`Example ${f} failed to compile in WASM`);
}

console.log(`\nTotal (sum of medians): ${total.toFixed(1)} ms (budget ${opts.maxTotalMs} ms)`);
if (mocha !== null) {
  console.log(`MOCHA-01: ${mocha.toFixed(1)} ms (budget ${opts.maxMochaMs} ms)`);
  if (mocha > opts.maxMochaMs) {
    failures.push(`MOCHA-01 median ${mocha.toFixed(1)} ms exceeds ${opts.maxMochaMs} ms`);
  }
}
if (total > opts.maxTotalMs) {
  failures.push(`Total median latency ${total.toFixed(1)} ms exceeds ${opts.maxTotalMs} ms`);
}

if (failures.length) {
  console.error('\nPERF BUDGET FAILED:');
  for (const m of failures) console.error(`  - ${m}`);
  process.exit(1);
}
console.log('\nPerf/size budget OK.');
