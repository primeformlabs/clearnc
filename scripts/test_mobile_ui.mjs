#!/usr/bin/env node
/**
 * Unit & contract tests for ClearNC Studio Mobile Shell, UI Mode Detection & PWA assets.
 * Zero external dependencies — runnable via `node scripts/test_mobile_ui.mjs`.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  STUDIO_UI_MODE_STORAGE_KEY,
  MOBILE_TABS,
  MOBILE_SUBSHEETS,
  CNC_QUICK_SYMBOLS,
  readQueryUiParam,
  resolveStudioUiMode,
  shouldShowReturnToMobilePill,
  readStoredUiOverride,
  setStudioUiOverride,
  detectCurrentStudioUiMode,
  normalizeMobileTab,
  normalizeMobileSubsheet,
  insertQuickSymbolAtSelection,
  resolveDefaultSimulationResolution,
} from '../web/clearnc-mobile.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');
const webDir = path.join(repoRoot, 'web');

let passed = 0;
let failed = 0;

async function runTest(name, fn) {
  try {
    await fn();
    passed++;
    console.log(`  PASS  ${name}`);
  } catch (err) {
    failed++;
    console.error(`  FAIL  ${name}`);
    console.error(err);
  }
}

function createMemoryStorage() {
  const map = new Map();
  return {
    getItem(k) {
      return map.has(k) ? map.get(k) : null;
    },
    setItem(k, v) {
      map.set(k, String(v));
    },
    removeItem(k) {
      map.delete(k);
    },
    _map: map,
  };
}

console.log('Running ClearNC Mobile Shell & PWA tests...');

await runTest('resolveStudioUiMode: queryParam wins over storedOverride and viewport', () => {
  assert.equal(
    resolveStudioUiMode({ width: 1440, coarsePointer: false, storedOverride: 'desktop', queryParam: 'mobile' }),
    'mobile'
  );
  assert.equal(
    resolveStudioUiMode({ width: 375, coarsePointer: true, storedOverride: 'mobile', queryParam: 'desktop' }),
    'desktop'
  );
  assert.equal(readQueryUiParam('?ui=mobile'), 'mobile');
  assert.equal(readQueryUiParam('?ui=desktop'), 'desktop');
  assert.equal(readQueryUiParam('?view=mobile'), 'mobile');
  assert.equal(readQueryUiParam('?view=desktop'), 'desktop');
  assert.equal(readQueryUiParam('?ui=desktop&view=mobile'), 'desktop');
  assert.equal(readQueryUiParam('?example=bracket'), null);
});

await runTest('resolveStudioUiMode: storedOverride wins over auto detection', () => {
  assert.equal(
    resolveStudioUiMode({ width: 1440, coarsePointer: false, storedOverride: 'mobile', queryParam: null }),
    'mobile'
  );
  assert.equal(
    resolveStudioUiMode({ width: 390, coarsePointer: true, storedOverride: 'desktop', queryParam: null }),
    'desktop'
  );
  // Invalid stored values fall back cleanly to auto
  assert.equal(
    resolveStudioUiMode({ width: 390, coarsePointer: true, storedOverride: 'auto', queryParam: null }),
    'mobile'
  );
});

await runTest('resolveStudioUiMode: auto-detects phone, touch tablet, and wide desktop', () => {
  // Phone widths
  assert.equal(resolveStudioUiMode({ width: 375, coarsePointer: true }), 'mobile');
  assert.equal(resolveStudioUiMode({ width: 390, coarsePointer: false }), 'mobile');
  assert.equal(resolveStudioUiMode({ width: 860, coarsePointer: false }), 'mobile');

  // Coarse-pointer tablets up to 920px
  assert.equal(resolveStudioUiMode({ width: 900, coarsePointer: true }), 'mobile');
  assert.equal(resolveStudioUiMode({ width: 920, coarsePointer: true }), 'mobile');
  assert.equal(resolveStudioUiMode({ width: 921, coarsePointer: true }), 'desktop');

  // Fine-pointer desktop > 860px
  assert.equal(resolveStudioUiMode({ width: 861, coarsePointer: false }), 'desktop');
  assert.equal(resolveStudioUiMode({ width: 1280, coarsePointer: false }), 'desktop');
  assert.equal(resolveStudioUiMode({ width: 1920, coarsePointer: false }), 'desktop');
});

await runTest('setStudioUiOverride & shouldShowReturnToMobilePill work cleanly', () => {
  const storage = createMemoryStorage();
  assert.equal(STUDIO_UI_MODE_STORAGE_KEY, 'clearnc-studio-ui-mode');
  assert.equal(readStoredUiOverride(storage), null);

  assert.equal(setStudioUiOverride('desktop', storage), 'desktop');
  assert.equal(readStoredUiOverride(storage), 'desktop');

  assert.equal(setStudioUiOverride('mobile', storage), 'mobile');
  assert.equal(readStoredUiOverride(storage), 'mobile');

  assert.equal(setStudioUiOverride('auto', storage), 'auto');
  assert.equal(readStoredUiOverride(storage), null);

  // Floating "Mobile View" pill appears ONLY when desktop mode is active on a mobile-sized/touch viewport
  assert.equal(shouldShowReturnToMobilePill({ uiMode: 'desktop', width: 390, coarsePointer: true }), true);
  assert.equal(shouldShowReturnToMobilePill({ uiMode: 'desktop', width: 900, coarsePointer: true }), true);
  assert.equal(shouldShowReturnToMobilePill({ uiMode: 'mobile', width: 390, coarsePointer: true }), false);
  assert.equal(shouldShowReturnToMobilePill({ uiMode: 'desktop', width: 1440, coarsePointer: false }), false);

  // detectCurrentStudioUiMode integration check with mock window & storage
  setStudioUiOverride('desktop', storage);
  const det = detectCurrentStudioUiMode({
    win: {
      innerWidth: 390,
      location: { search: '' },
      matchMedia: () => ({ matches: true }),
    },
    storage,
  });
  assert.equal(det.mode, 'desktop');
  assert.equal(det.autoMode, 'mobile');
  assert.equal(det.showReturnToMobilePill, true);
});

await runTest('normalizeMobileTab & normalizeMobileSubsheet validate all 5 tabs and 3 subsheets', () => {
  assert.deepEqual([...MOBILE_TABS], ['files', '3d', 'code', 'gcode', 'more']);
  assert.deepEqual([...MOBILE_SUBSHEETS], ['timeline', 'health', 'diagnostics']);

  for (const tab of MOBILE_TABS) {
    assert.equal(normalizeMobileTab(tab), tab);
    assert.equal(normalizeMobileTab(tab.toUpperCase()), tab);
  }
  assert.equal(normalizeMobileTab('unknown_tab'), '3d');
  assert.equal(normalizeMobileTab('unknown_tab', 'files'), 'files');

  for (const sheet of MOBILE_SUBSHEETS) {
    assert.equal(normalizeMobileSubsheet(sheet), sheet);
    assert.equal(normalizeMobileSubsheet(sheet.toUpperCase()), sheet);
  }
  assert.equal(normalizeMobileSubsheet('invalid'), null);
  assert.equal(normalizeMobileSubsheet(null), null);
});

await runTest('CNC quick-symbol strip & insertQuickSymbolAtSelection handle all cursor cases', () => {
  const labels = CNC_QUICK_SYMBOLS.map((s) => s.label);
  for (const req of ['{', '}', ':', 'mm', 'rpm', 'mm/min', 'deg', 'z_top:', 'z_bottom:', 'step_down:', 'feed:']) {
    assert.ok(labels.includes(req), `Missing quick symbol '${req}'`);
  }

  // Insert in middle
  const r1 = insertQuickSymbolAtSelection('pocket {\n  \n}', 11, 11, 'z_bottom: ');
  assert.equal(r1.value, 'pocket {\n  z_bottom: \n}');
  assert.equal(r1.selectionStart, 21);
  assert.equal(r1.selectionEnd, 21);

  // Replace selection
  const r2 = insertQuickSymbolAtSelection('depth: 5in', 8, 10, 'mm');
  assert.equal(r2.value, 'depth: 5mm');
  assert.equal(r2.selectionStart, 10);

  // Out-of-bounds clamping
  const r3 = insertQuickSymbolAtSelection('abc', -10, 999, 'feed: ');
  assert.equal(r3.value, 'feed: ');
  assert.equal(r3.selectionStart, 6);
});

await runTest('resolveDefaultSimulationResolution defaults mobile to standard safely', () => {
  assert.equal(resolveDefaultSimulationResolution('mobile', null), 'standard');
  assert.equal(resolveDefaultSimulationResolution('desktop', null), 'high');
  assert.equal(resolveDefaultSimulationResolution('mobile', 'high'), 'high');
  assert.equal(resolveDefaultSimulationResolution('mobile', 'fast'), 'fast');
});

await runTest('PWA manifest.webmanifest, clearnc-icon.svg, and studio.html are valid', () => {
  const manifestPath = path.join(webDir, 'manifest.webmanifest');
  const iconPath = path.join(webDir, 'clearnc-icon.svg');
  const studioHtmlPath = path.join(webDir, 'studio.html');

  assert.ok(fs.existsSync(manifestPath), 'web/manifest.webmanifest must exist');
  assert.ok(fs.existsSync(iconPath), 'web/clearnc-icon.svg must exist');

  const manifest = JSON.parse(fs.readFileSync(manifestPath, 'utf8'));
  assert.equal(manifest.name, 'ClearNC Studio');
  assert.equal(manifest.short_name, 'ClearNC');
  assert.equal(manifest.display, 'standalone');
  assert.equal(manifest.start_url, './studio.html');
  assert.ok(Array.isArray(manifest.icons) && manifest.icons.length > 0, 'manifest must define icons');
  assert.ok(
    manifest.icons.some((ic) => ic.src === './clearnc-icon.svg' && ic.type === 'image/svg+xml'),
    'manifest must reference ./clearnc-icon.svg'
  );

  const svg = fs.readFileSync(iconPath, 'utf8');
  assert.ok(svg.includes('<svg') && svg.includes('</svg>'), 'clearnc-icon.svg must be valid SVG');

  const cargoToml = fs.readFileSync(path.join(webDir, '..', 'Cargo.toml'), 'utf8');
  const pkgVer = (cargoToml.match(/^version\s*=\s*"([^"]+)"/m) || [])[1];
  assert.ok(pkgVer, 'Cargo.toml must declare package version');

  const html = fs.readFileSync(studioHtmlPath, 'utf8');
  assert.ok(html.includes('viewport-fit=cover'), 'studio.html must set viewport-fit=cover');
  assert.ok(html.includes('apple-mobile-web-app-capable'), 'studio.html must include apple-mobile-web-app-capable');
  assert.ok(html.includes('manifest.webmanifest'), 'studio.html must link manifest.webmanifest');
  assert.ok(html.includes('100dvh'), 'studio.html must include 100dvh height fallback');
  assert.ok(
    html.includes(`./clearnc-studio.js?v=${pkgVer}`),
    `studio.html must keep ?v=${pkgVer} cache busting`
  );
});

await runTest('Desktop zero-regression contract & optional visualizer mobile hook', () => {
  const cargoToml = fs.readFileSync(path.join(webDir, '..', 'Cargo.toml'), 'utf8');
  const pkgVer = (cargoToml.match(/^version\s*=\s*"([^"]+)"/m) || [])[1];
  const studioJs = fs.readFileSync(path.join(webDir, 'clearnc-studio.js'), 'utf8');
  const stylesJs = fs.readFileSync(path.join(webDir, 'clearnc-styles.js'), 'utf8');

  assert.ok(
    studioJs.includes(`from './clearnc-mobile.js?v=${pkgVer}'`),
    `clearnc-studio.js must import clearnc-mobile.js with ?v=${pkgVer}`
  );
  assert.ok(
    studioJs.includes('setMobileMode?.('),
    'clearnc-studio.js must invoke visualizer.setMobileMode safely via optional chaining'
  );
  assert.ok(
    stylesJs.includes('.studio-root[data-ui="mobile"]'),
    'clearnc-styles.js must scope mobile layout rules under .studio-root[data-ui="mobile"]'
  );
  assert.ok(
    stylesJs.includes('.studio-root[data-ui="desktop"] .m-return-pill.visible'),
    'clearnc-styles.js must scope floating Mobile View pill cleanly under desktop override'
  );
});

console.log(`Mobile Shell & PWA tests: ${passed} passed, ${failed} failed`);
if (failed > 0) {
  process.exit(1);
}
