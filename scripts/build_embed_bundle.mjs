#!/usr/bin/env node
/**
 * ClearNC Synced Browser Embed Bundle Packager (zero external dependencies).
 *
 * Packages the exact minimal browser assets required to embed ClearNC's 2D/3D visualizer
 * and WebAssembly compiler inside external host apps (e.g. D2O), with:
 *   - Strict version parity verification against Cargo.toml and clearnc.wasm (`engine_version`)
 *   - Immutable versioned output folder (`dist/embed/v<version>/` by default, or `--out <dir>`)
 *   - Deterministic SHA-256 content manifest (`manifest.json`) for immutable CDN/browser caching
 *
 * Usage:
 *   node scripts/build_embed_bundle.mjs
 *   node scripts/build_embed_bundle.mjs --out path/to/output
 *   node scripts/build_embed_bundle.mjs --check   # Verify version sync without writing dist/
 */

import crypto from 'node:crypto';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');
const webDir = path.join(repoRoot, 'web');

const EMBED_FILES = [
  'clearnc.wasm',
  'clearnc-wasm.js',
  'clearnc-compiler-worker.js',
  'clearnc-visualizer.js',
  'clearnc-cad.js',
  'clearnc-tools-viz.js',
  'clearnc-step-preview.js',
  'clearnc-measure.js',
  'clearnc-styles.js',
];

function readCargoVersion() {
  const toml = fs.readFileSync(path.join(repoRoot, 'Cargo.toml'), 'utf8');
  const m = toml.match(/^version\s*=\s*"([^"]+)"/m);
  if (!m) throw new Error('Could not parse package version from Cargo.toml');
  return m[1].trim();
}

async function readWasmEngineVersion(wasmPath) {
  const bytes = fs.readFileSync(wasmPath);
  const { instance } = await WebAssembly.instantiate(bytes, {});
  const e = instance.exports;
  if (typeof e.clearnc_compile_chain !== 'function') {
    throw new Error(`clearnc.wasm at ${wasmPath} is missing export clearnc_compile_chain. Rebuild clearnc.wasm before packaging.`);
  }
  e.clearnc_schema();
  const ptr = e.clearnc_result_ptr();
  const len = e.clearnc_result_len();
  const schema = JSON.parse(new TextDecoder('utf-8').decode(new Uint8Array(e.memory.buffer, ptr, len)));
  return schema.engine_version;
}

function sha256Hex(buf) {
  return crypto.createHash('sha256').update(buf).digest('hex');
}

function parseArgs(argv) {
  let outDir = null;
  let checkOnly = false;
  for (let i = 0; i < argv.length; i++) {
    if (argv[i] === '--out' && argv[i + 1]) {
      outDir = path.resolve(argv[++i]);
    } else if (argv[i] === '--check') {
      checkOnly = true;
    }
  }
  return { outDir, checkOnly };
}

async function main() {
  const { outDir, checkOnly } = parseArgs(process.argv.slice(2));
  const cargoVersion = readCargoVersion();
  const wasmPath = path.join(webDir, 'clearnc.wasm');
  if (!fs.existsSync(wasmPath)) {
    throw new Error(`Missing ${wasmPath}. Build WASM first with: cargo build --target wasm32-unknown-unknown --release --lib`);
  }

  const wasmVersion = await readWasmEngineVersion(wasmPath);
  if (wasmVersion !== cargoVersion) {
    throw new Error(
      `Version mismatch: Cargo.toml is ${cargoVersion} but web/clearnc.wasm reports engine_version=${wasmVersion}. Rebuild clearnc.wasm before packaging.`
    );
  }

  // Verify JS asset exports and relative query version tags match cargoVersion
  const vizSrc = fs.readFileSync(path.join(webDir, 'clearnc-visualizer.js'), 'utf8');
  const wasmJsSrc = fs.readFileSync(path.join(webDir, 'clearnc-wasm.js'), 'utf8');
  const vizVerMatch = vizSrc.match(/export const CLEARNC_VIEWER_VERSION\s*=\s*'([^']+)'/);
  const wasmJsVerMatch = wasmJsSrc.match(/export const CLEARNC_WASM_VERSION\s*=\s*'([^']+)'/);
  if (!vizVerMatch || vizVerMatch[1] !== cargoVersion) {
    throw new Error(
      `CLEARNC_VIEWER_VERSION mismatch in web/clearnc-visualizer.js (expected ${cargoVersion}, got ${vizVerMatch?.[1] ?? 'missing'})`
    );
  }
  if (!wasmJsVerMatch || wasmJsVerMatch[1] !== cargoVersion) {
    throw new Error(
      `CLEARNC_WASM_VERSION mismatch in web/clearnc-wasm.js (expected ${cargoVersion}, got ${wasmJsVerMatch?.[1] ?? 'missing'})`
    );
  }

  const filesMeta = {};
  for (const fname of EMBED_FILES) {
    const srcPath = path.join(webDir, fname);
    if (!fs.existsSync(srcPath)) {
      throw new Error(`Missing embed asset: ${srcPath}`);
    }
    const buf = fs.readFileSync(srcPath);
    filesMeta[fname] = {
      bytes: buf.length,
      sha256: sha256Hex(buf),
    };
  }

  const manifest = {
    name: 'clearnc-embed-viewer',
    version: cargoVersion,
    tag: `v${cargoVersion}`,
    engine_version: wasmVersion,
    wasm_sha256: filesMeta['clearnc.wasm'].sha256,
    cache_control: 'public, max-age=31536000, immutable',
    entry: {
      visualizer: `./clearnc-visualizer.js?v=${cargoVersion}`,
      wasm: `./clearnc-wasm.js?v=${cargoVersion}`,
      worker: `./clearnc-compiler-worker.js?v=${cargoVersion}`,
      styles: `./clearnc-styles.js?v=${cargoVersion}`,
    },
    files: filesMeta,
  };

  if (checkOnly) {
    console.log(
      `ClearNC embed bundle version sync OK: v${cargoVersion} (wasm sha256=${manifest.wasm_sha256.slice(0, 12)})`
    );
    return;
  }

  const targetDir = outDir || path.join(repoRoot, 'dist', 'embed', `v${cargoVersion}`);
  fs.mkdirSync(targetDir, { recursive: true });
  for (const fname of EMBED_FILES) {
    fs.copyFileSync(path.join(webDir, fname), path.join(targetDir, fname));
  }
  fs.writeFileSync(
    path.join(targetDir, 'manifest.json'),
    JSON.stringify(manifest, null, 2) + '\n',
    'utf8'
  );
  // Also emit web/embed-manifest.json so static hosts serving web/ directly have the same manifest
  fs.writeFileSync(
    path.join(webDir, 'embed-manifest.json'),
    JSON.stringify(manifest, null, 2) + '\n',
    'utf8'
  );

  console.log(
    `Packaged ClearNC embed bundle v${cargoVersion} (${EMBED_FILES.length} files, wasm sha256=${manifest.wasm_sha256.slice(0, 12)}) -> ${targetDir}`
  );
}

main().catch((err) => {
  console.error(err?.stack || String(err));
  process.exit(1);
});
