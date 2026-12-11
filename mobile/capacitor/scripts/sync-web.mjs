#!/usr/bin/env node
/**
 * Sync the self-contained ClearNC Studio web bundle (`../../web/`) into `mobile/capacitor/www/`.
 *
 * Copies only the Studio runtime files (HTML shell, ES modules, WebAssembly engine,
 * bundled CNC examples, manifest, and icons) while excluding marketing landing pages,
 * tutorial/changelog docs, screenshots, and Service Worker (`sw.js`, skipped natively).
 */

import fs from 'node:fs';
import path from 'node:path';
import zlib from 'node:zlib';
import { fileURLToPath } from 'node:url';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const capacitorRoot = path.resolve(__dirname, '..');
const repoRoot = path.resolve(capacitorRoot, '..', '..');
const webDir = path.join(repoRoot, 'web');
const wwwDir = path.join(capacitorRoot, 'www');

const EXCLUDED_TOP_LEVEL_FILES = new Set([
  'index.html',
  'tutorial.html',
  'changelog.html',
  'landing.css',
  'landing.js',
  'landing-part.js',
  'sw.js',
  '.nojekyll',
]);

function copyFileTracking(src, dest, stats) {
  fs.mkdirSync(path.dirname(dest), { recursive: true });
  const data = fs.readFileSync(src);
  fs.writeFileSync(dest, data);
  const deflated = zlib.deflateRawSync(data, { level: 6 });
  stats.files += 1;
  stats.rawBytes += data.length;
  stats.compressedBytes += deflated.length;
}

function main() {
  if (!fs.existsSync(webDir)) {
    throw new Error(`Expected ClearNC web directory at ${webDir}`);
  }

  const studioHtmlPath = path.join(webDir, 'studio.html');
  const wasmPath = path.join(webDir, 'clearnc.wasm');
  if (!fs.existsSync(studioHtmlPath)) {
    throw new Error(`Missing ${studioHtmlPath}`);
  }
  if (!fs.existsSync(wasmPath)) {
    throw new Error(`Missing ${wasmPath} — build WebAssembly bundle first.`);
  }

  // Clean destination cleanly so stale files never linger inside the APK
  fs.rmSync(wwwDir, { recursive: true, force: true });
  fs.mkdirSync(wwwDir, { recursive: true });

  const stats = { files: 0, rawBytes: 0, compressedBytes: 0 };

  // 1. Copy studio.html -> www/index.html (Capacitor entry) AND www/studio.html (relative links)
  copyFileTracking(studioHtmlPath, path.join(wwwDir, 'index.html'), stats);
  copyFileTracking(studioHtmlPath, path.join(wwwDir, 'studio.html'), stats);

  // 2. Copy all Studio JS modules, CSS (non-landing), WASM, examples.json, icon SVG, manifest
  const topEntries = fs.readdirSync(webDir, { withFileTypes: true });
  for (const entry of topEntries) {
    if (!entry.isFile()) continue;
    const name = entry.name;
    if (EXCLUDED_TOP_LEVEL_FILES.has(name) || name === 'studio.html') continue;

    const isStudioAsset =
      name.endsWith('.js') ||
      name.endsWith('.css') ||
      name === 'clearnc.wasm' ||
      name === 'examples.json' ||
      name === 'clearnc-icon.svg' ||
      name === 'manifest.webmanifest';

    if (!isStudioAsset) continue;
    copyFileTracking(path.join(webDir, name), path.join(wwwDir, name), stats);
  }

  // 3. Copy web/icons/*
  const iconsSrcDir = path.join(webDir, 'icons');
  if (fs.existsSync(iconsSrcDir)) {
    const iconFiles = fs.readdirSync(iconsSrcDir, { withFileTypes: true });
    for (const entry of iconFiles) {
      if (!entry.isFile()) continue;
      copyFileTracking(
        path.join(iconsSrcDir, entry.name),
        path.join(wwwDir, 'icons', entry.name),
        stats
      );
    }
  }

  const rawMb = (stats.rawBytes / (1024 * 1024)).toFixed(2);
  const compMb = (stats.compressedBytes / (1024 * 1024)).toFixed(2);
  console.log(
    `Synced ${stats.files} ClearNC Studio files -> ${path.relative(repoRoot, wwwDir)} ` +
      `(${rawMb} MB uncompressed, ~${compMb} MB DEFLATE-compressed)`
  );
}

main();
