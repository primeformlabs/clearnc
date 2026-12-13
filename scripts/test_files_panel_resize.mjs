#!/usr/bin/env node
/**
 * Unit, interaction & contract tests for ClearNC Studio Horizontally Resizable Files Panel.
 * Zero external dependencies — runnable via `node scripts/test_files_panel_resize.mjs`.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';
import {
  FILES_PANEL_WIDTH_STORAGE_KEY,
  FILES_PANEL_MIN_WIDTH,
  FILES_PANEL_MAX_WIDTH,
  FILES_PANEL_MAX_VIEWPORT_RATIO,
  FILES_PANEL_DESKTOP_MIN_VIEWPORT,
  FILES_PANEL_DEFAULT_WIDTH,
  FILES_PANEL_DEFAULT_TEAM_WIDTH,
  getDefaultFilesPanelWidth,
  getFilesPanelMaxWidth,
  clampFilesPanelWidth,
  isFilesPanelResizable,
  readSavedFilesPanelWidth,
  saveFilesPanelWidth,
  clearSavedFilesPanelWidth,
  resolveEffectiveFilesPanelWidth,
} from '../web/clearnc-workspace.js';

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

function createThrowingStorage() {
  return {
    getItem() {
      throw new Error('SecurityError: storage blocked');
    },
    setItem() {
      throw new Error('QuotaExceededError: storage blocked');
    },
    removeItem() {
      throw new Error('SecurityError: storage blocked');
    },
  };
}

function createMockElement({ width = 248 } = {}) {
  const listeners = new Map();
  const classes = new Set();
  const attrs = new Map();
  const styleProps = new Map();
  let capturedPointer = null;

  return {
    _listeners: listeners,
    _classes: classes,
    _attrs: attrs,
    _styleProps: styleProps,
    _width: width,
    get capturedPointer() {
      return capturedPointer;
    },
    classList: {
      add(...names) {
        for (const n of names) classes.add(n);
      },
      remove(...names) {
        for (const n of names) classes.delete(n);
      },
      toggle(name, force) {
        const next = force === undefined ? !classes.has(name) : Boolean(force);
        if (next) classes.add(name);
        else classes.delete(name);
        return next;
      },
      contains(name) {
        return classes.has(name);
      },
    },
    style: {
      setProperty(k, v) {
        styleProps.set(k, String(v));
      },
      getPropertyValue(k) {
        return styleProps.get(k) || '';
      },
      removeProperty(k) {
        styleProps.delete(k);
      },
    },
    setAttribute(k, v) {
      attrs.set(k, String(v));
    },
    getAttribute(k) {
      return attrs.has(k) ? attrs.get(k) : null;
    },
    getBoundingClientRect() {
      const custom = styleProps.get('--ws-sidebar-width');
      const w = custom ? parseFloat(custom) : this._width;
      return { left: 0, top: 0, width: w, height: 700, right: w, bottom: 700 };
    },
    setPointerCapture(id) {
      capturedPointer = id;
    },
    releasePointerCapture(id) {
      if (capturedPointer === id) capturedPointer = null;
    },
    addEventListener(type, fn) {
      if (!listeners.has(type)) listeners.set(type, new Set());
      listeners.get(type).add(fn);
    },
    removeEventListener(type, fn) {
      listeners.get(type)?.delete(fn);
    },
    dispatch(type, event = {}) {
      let prevented = false;
      const ev = {
        type,
        preventDefault() {
          prevented = true;
        },
        get defaultPrevented() {
          return prevented;
        },
        ...event,
      };
      for (const fn of [...(listeners.get(type) || [])]) {
        fn(ev);
      }
      return ev;
    },
  };
}

console.log('Running ClearNC Horizontally Resizable Files Panel tests...');

await runTest('constants and mode-specific default widths are well-defined', () => {
  assert.equal(FILES_PANEL_WIDTH_STORAGE_KEY, 'clearnc_files_panel_width');
  assert.equal(FILES_PANEL_MIN_WIDTH, 200);
  assert.equal(FILES_PANEL_MAX_WIDTH, 520);
  assert.equal(FILES_PANEL_MAX_VIEWPORT_RATIO, 0.45);
  assert.equal(FILES_PANEL_DESKTOP_MIN_VIEWPORT, 861);
  assert.equal(FILES_PANEL_DEFAULT_WIDTH, 248);
  assert.equal(FILES_PANEL_DEFAULT_TEAM_WIDTH, 284);
  assert.equal(getDefaultFilesPanelWidth(false), 248);
  assert.equal(getDefaultFilesPanelWidth(true), 284);
});

await runTest('clampFilesPanelWidth enforces min (200px), max (520px), and <=45% viewport cap', () => {
  // Wide desktop (1440px -> 45% is 648px -> capped at 520px)
  assert.equal(getFilesPanelMaxWidth(1440), 520);
  assert.equal(clampFilesPanelWidth(120, 1440), 200);
  assert.equal(clampFilesPanelWidth(0, 1440), 200);
  assert.equal(clampFilesPanelWidth(-80, 1440), 200);
  assert.equal(clampFilesPanelWidth(320, 1440), 320);
  assert.equal(clampFilesPanelWidth(345.6, 1440), 346);
  assert.equal(clampFilesPanelWidth(520, 1440), 520);
  assert.equal(clampFilesPanelWidth(700, 1440), 520);

  // Medium desktop (1000px -> 45% is 450px < 520px)
  assert.equal(getFilesPanelMaxWidth(1000), 450);
  assert.equal(clampFilesPanelWidth(500, 1000), 450);
  assert.equal(clampFilesPanelWidth(420, 1000), 420);
  assert.equal(clampFilesPanelWidth(180, 1000), 200);

  // Just above mobile breakpoint (861px -> 45% is 387px)
  assert.equal(getFilesPanelMaxWidth(861), 387);
  assert.equal(clampFilesPanelWidth(450, 861), 387);
  assert.equal(clampFilesPanelWidth(200, 861), 200);

  // Very narrow fallback viewport never inverts min > max
  assert.equal(getFilesPanelMaxWidth(360), 200);
  assert.equal(clampFilesPanelWidth(300, 360), 200);

  // Null/empty/invalid values return null cleanly
  assert.equal(clampFilesPanelWidth(null, 1440), null);
  assert.equal(clampFilesPanelWidth(undefined, 1440), null);
  assert.equal(clampFilesPanelWidth('', 1440), null);
  assert.equal(clampFilesPanelWidth('not-a-number', 1440), null);
  assert.equal(clampFilesPanelWidth(Number.NaN, 1440), null);
  assert.equal(clampFilesPanelWidth(Number.POSITIVE_INFINITY, 1440), null);
});

await runTest('isFilesPanelResizable & resolveEffectiveFilesPanelWidth leave mobile/<=860px intact', () => {
  assert.equal(isFilesPanelResizable({ viewportWidth: 1440, uiMode: 'desktop', sidebarOpen: true }), true);
  assert.equal(isFilesPanelResizable({ viewportWidth: 861, uiMode: 'desktop', sidebarOpen: true }), true);
  assert.equal(isFilesPanelResizable({ viewportWidth: 860, uiMode: 'desktop', sidebarOpen: true }), false);
  assert.equal(isFilesPanelResizable({ viewportWidth: 768, uiMode: 'desktop', sidebarOpen: true }), false);
  assert.equal(isFilesPanelResizable({ viewportWidth: 1200, uiMode: 'mobile', sidebarOpen: true }), false);
  assert.equal(isFilesPanelResizable({ viewportWidth: 1440, uiMode: 'desktop', sidebarOpen: false }), false);

  // Saved 480px re-clamps dynamically to 45% when viewport shrinks, and restores when widened
  assert.equal(resolveEffectiveFilesPanelWidth({ savedWidth: 480, viewportWidth: 1440, uiMode: 'desktop' }), 480);
  assert.equal(resolveEffectiveFilesPanelWidth({ savedWidth: 480, viewportWidth: 1000, uiMode: 'desktop' }), 450);
  assert.equal(resolveEffectiveFilesPanelWidth({ savedWidth: 480, viewportWidth: 900, uiMode: 'desktop' }), 405);
  assert.equal(resolveEffectiveFilesPanelWidth({ savedWidth: 480, viewportWidth: 860, uiMode: 'desktop' }), null);
  assert.equal(resolveEffectiveFilesPanelWidth({ savedWidth: 480, viewportWidth: 1200, uiMode: 'mobile' }), null);
  assert.equal(resolveEffectiveFilesPanelWidth({ savedWidth: null, viewportWidth: 1440, uiMode: 'desktop' }), null);
});

await runTest('localStorage persistence, restore, sanitization, reset, and blocked-storage safety', () => {
  const storage = createMemoryStorage();

  // Empty initially
  assert.equal(readSavedFilesPanelWidth(storage), null);

  // Save & restore valid value
  assert.equal(saveFilesPanelWidth(336, storage), 336);
  assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), '336');
  assert.equal(readSavedFilesPanelWidth(storage), 336);

  // Save clamps out-of-range values before persisting
  assert.equal(saveFilesPanelWidth(90, storage), 200);
  assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), '200');
  assert.equal(saveFilesPanelWidth(820, storage), 520);
  assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), '520');

  // Corrupt or manually edited storage values are safely sanitized/ignored
  storage.setItem(FILES_PANEL_WIDTH_STORAGE_KEY, '9999');
  assert.equal(readSavedFilesPanelWidth(storage), 520);
  storage.setItem(FILES_PANEL_WIDTH_STORAGE_KEY, '50');
  assert.equal(readSavedFilesPanelWidth(storage), 200);
  storage.setItem(FILES_PANEL_WIDTH_STORAGE_KEY, '0');
  assert.equal(readSavedFilesPanelWidth(storage), null);
  storage.setItem(FILES_PANEL_WIDTH_STORAGE_KEY, '-120');
  assert.equal(readSavedFilesPanelWidth(storage), null);
  storage.setItem(FILES_PANEL_WIDTH_STORAGE_KEY, 'abc');
  assert.equal(readSavedFilesPanelWidth(storage), null);

  // Reset clears storage cleanly
  saveFilesPanelWidth(360, storage);
  clearSavedFilesPanelWidth(storage);
  assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), null);
  assert.equal(readSavedFilesPanelWidth(storage), null);

  // Passing null to saveFilesPanelWidth clears storage
  saveFilesPanelWidth(380, storage);
  assert.equal(saveFilesPanelWidth(null, storage), null);
  assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), null);

  // Blocked storage never throws
  const blocked = createThrowingStorage();
  assert.equal(readSavedFilesPanelWidth(blocked), null);
  assert.equal(saveFilesPanelWidth(310, blocked), 310);
  assert.doesNotThrow(() => clearSavedFilesPanelWidth(blocked));
});

await runTest('DOM drag, double-click reset, keyboard resize, mobile guard & relayout work end-to-end', async () => {
  // Set up minimal globals so web/clearnc-studio.js module can be imported in Node
  const storage = createMemoryStorage();
  const winListeners = new Map();
  let rafQueue = [];
  let rafSeq = 0;
  const mockWindow = {
    innerWidth: 1400,
    addEventListener(type, fn) {
      if (!winListeners.has(type)) winListeners.set(type, new Set());
      winListeners.get(type).add(fn);
    },
    removeEventListener(type, fn) {
      winListeners.get(type)?.delete(fn);
    },
    dispatch(type, event = {}) {
      for (const fn of [...(winListeners.get(type) || [])]) {
        fn({ type, preventDefault() {}, ...event });
      }
    },
  };

  const prevGlobals = {
    HTMLElement: globalThis.HTMLElement,
    customElements: globalThis.customElements,
    window: globalThis.window,
    localStorage: globalThis.localStorage,
    requestAnimationFrame: globalThis.requestAnimationFrame,
    cancelAnimationFrame: globalThis.cancelAnimationFrame,
  };

  globalThis.HTMLElement = class MockHTMLElement {};
  globalThis.customElements = {
    _map: new Map(),
    get(name) {
      return this._map.get(name);
    },
    define(name, cls) {
      this._map.set(name, cls);
    },
  };
  globalThis.window = mockWindow;
  globalThis.localStorage = storage;
  globalThis.requestAnimationFrame = (cb) => {
    const id = ++rafSeq;
    rafQueue.push({ id, cb });
    return id;
  };
  globalThis.cancelAnimationFrame = (id) => {
    rafQueue = rafQueue.filter((item) => item.id !== id);
  };

  const flushRaf = () => {
    const batch = rafQueue.slice();
    rafQueue = [];
    for (const item of batch) item.cb();
  };

  try {
    const { ClearNCStudioElement } = await import('../web/clearnc-studio.js');
    const proto = ClearNCStudioElement.prototype;

    let vizResizeCalls = 0;
    let editorSyncCalls = 0;

    const studio = Object.create(proto);
    studio.rootEl = createMockElement();
    studio.wsSidebarEl = createMockElement({ width: 248 });
    studio.wsSidebarResizerEl = createMockElement({ width: 5 });
    studio.toggleSidebarBtnEl = createMockElement();
    studio.editor = { _syncScroll() { editorSyncCalls++; } };
    studio.visualizer = { resize() { vizResizeCalls++; } };
    studio._uiMode = 'desktop';
    studio._teamMode = false;
    studio._sidebarOpen = true;
    studio._filesPanelWidth = null;
    studio._filesPanelRelayoutRaf = null;
    studio._cleanupFilesPanelResizer = null;

    studio._applyFilesPanelWidth({ relayout: false });
    studio._initFilesPanelResizer();

    assert.equal(studio.wsSidebarEl.classList.contains('has-custom-width'), false);
    assert.equal(studio.wsSidebarResizerEl.getAttribute('aria-valuenow'), '248');

    // 1. Pointer drag from 248px by +100px -> 348px
    studio.wsSidebarResizerEl.dispatch('pointerdown', { button: 0, clientX: 250, pointerId: 1 });
    // Redundant synthetic mousedown right after pointerdown must be ignored
    studio.wsSidebarResizerEl.dispatch('mousedown', { button: 0, clientX: 250 });
    assert.equal(studio.wsSidebarResizerEl.classList.contains('dragging'), true);
    assert.equal(studio.rootEl.classList.contains('is-resizing-sidebar'), true);
    assert.equal(studio.wsSidebarResizerEl.capturedPointer, 1);

    mockWindow.dispatch('pointermove', { clientX: 350, pointerId: 1 });
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '348px');
    assert.equal(studio.wsSidebarEl.classList.contains('has-custom-width'), true);
    assert.equal(studio.wsSidebarResizerEl.getAttribute('aria-valuenow'), '348');
    // Not persisted to storage until pointerup
    assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), null);

    // Clamp at max (520px on 1400px viewport)
    mockWindow.dispatch('pointermove', { clientX: 900, pointerId: 1 });
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '520px');

    // Move to 370px and release
    mockWindow.dispatch('pointermove', { clientX: 372, pointerId: 1 });
    mockWindow.dispatch('pointerup', { clientX: 372, pointerId: 1 });
    assert.equal(studio.wsSidebarResizerEl.classList.contains('dragging'), false);
    assert.equal(studio.rootEl.classList.contains('is-resizing-sidebar'), false);
    assert.equal(studio.wsSidebarResizerEl.capturedPointer, null);
    assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), '370');

    flushRaf();
    assert.ok(vizResizeCalls >= 1, 'Expected visualizer.resize() relayout call');
    assert.ok(editorSyncCalls >= 1, 'Expected editor._syncScroll() relayout call');

    // 2. Viewport shrinks to 900px (45% = 405px), then to 800px (<= 860px overlay drawer)
    studio._setFilesPanelWidth(460, { save: true, relayout: false });
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '460px');

    mockWindow.innerWidth = 900;
    studio._applyFilesPanelWidth({ relayout: false });
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '405px');
    assert.equal(studio.wsSidebarResizerEl.getAttribute('aria-valuemax'), '405');

    mockWindow.innerWidth = 800;
    studio._applyFilesPanelWidth({ relayout: false });
    assert.equal(studio.wsSidebarEl.classList.contains('has-custom-width'), false);
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '');

    // Drag is ignored on <= 860px viewport
    studio.wsSidebarResizerEl.dispatch('mousedown', { button: 0, clientX: 250 });
    assert.equal(studio.wsSidebarResizerEl.classList.contains('dragging'), false);

    // Widen back to 1400px -> original 460px preference is restored!
    mockWindow.innerWidth = 1400;
    studio._applyFilesPanelWidth({ relayout: false });
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '460px');

    // 3. Mouse-only fallback drag (460px - 100px = 360px)
    studio.wsSidebarResizerEl.dispatch('mousedown', { button: 0, clientX: 460 });
    assert.equal(studio.wsSidebarResizerEl.classList.contains('dragging'), true);
    mockWindow.dispatch('mousemove', { clientX: 360 });
    mockWindow.dispatch('mouseup', { clientX: 360 });
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '360px');
    assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), '360');

    // 4. Keyboard resize + Shift step
    studio.wsSidebarResizerEl.dispatch('keydown', { key: 'ArrowRight', shiftKey: false });
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '376px');
    studio.wsSidebarResizerEl.dispatch('keydown', { key: 'ArrowLeft', shiftKey: true });
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '344px');
    assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), '344');

    // 5. Double-click on handle resets width to default & clears localStorage
    const prevVizCalls = vizResizeCalls;
    studio.wsSidebarResizerEl.dispatch('dblclick', {});
    flushRaf();
    assert.equal(studio._filesPanelWidth, null);
    assert.equal(storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY), null);
    assert.equal(studio.wsSidebarEl.classList.contains('has-custom-width'), false);
    assert.equal(studio.wsSidebarEl.style.getPropertyValue('--ws-sidebar-width'), '');
    assert.equal(studio.wsSidebarResizerEl.getAttribute('aria-valuenow'), '248');
    assert.ok(vizResizeCalls > prevVizCalls, 'Double-click reset triggers visualizer relayout');

    // 6. Collapsing sidebar hides resizer cleanly
    studio._sidebarOpen = false;
    studio._syncSidebarVisibility();
    assert.equal(studio.wsSidebarEl.classList.contains('is-collapsed'), true);
    assert.equal(studio.wsSidebarResizerEl.classList.contains('is-hidden'), true);

    // 7. Mobile mode never allows custom width or drag
    studio._sidebarOpen = true;
    studio._uiMode = 'mobile';
    studio._filesPanelWidth = 360;
    studio._applyFilesPanelWidth({ relayout: false });
    assert.equal(studio.wsSidebarEl.classList.contains('has-custom-width'), false);
    studio.wsSidebarResizerEl.dispatch('pointerdown', { button: 0, clientX: 250, pointerId: 2 });
    assert.equal(studio.wsSidebarResizerEl.classList.contains('dragging'), false);

    // 8. Cleanup removes all window listeners cleanly
    studio._cleanupFilesPanelResizer();
    for (const [evName, set] of winListeners.entries()) {
      assert.equal(set.size, 0, `Expected no leaked window listener for '${evName}'`);
    }
  } finally {
    for (const [k, v] of Object.entries(prevGlobals)) {
      if (v === undefined) delete globalThis[k];
      else globalThis[k] = v;
    }
  }
});

await runTest('Studio HTML & CSS contracts: resizer handle present, desktop-only, mobile untouched', () => {
  const studioSrc = fs.readFileSync(path.join(webDir, 'clearnc-studio.js'), 'utf8');
  const stylesSrc = fs.readFileSync(path.join(webDir, 'clearnc-styles.js'), 'utf8');

  // DOM splitter handle exists right beside ws-sidebar
  assert.ok(studioSrc.includes('class="ws-sidebar-resizer"'), 'Missing .ws-sidebar-resizer element');
  assert.ok(studioSrc.includes('data-el="ws-sidebar-resizer"'), 'Missing data-el="ws-sidebar-resizer"');
  assert.ok(studioSrc.includes('role="separator"'), 'Missing separator ARIA role');
  assert.ok(studioSrc.includes('_initFilesPanelResizer()'), 'Missing _initFilesPanelResizer init call');
  assert.ok(studioSrc.includes('readSavedFilesPanelWidth()'), 'Missing persisted width restore on load');

  // CSS rules for resizer & custom width are desktop-scoped & mobile-safe
  assert.ok(stylesSrc.includes('.ws-sidebar-resizer'), 'Missing .ws-sidebar-resizer CSS');
  assert.ok(stylesSrc.includes('cursor: col-resize;'), 'Missing col-resize cursor');
  assert.ok(stylesSrc.includes('var(--ws-sidebar-width)'), 'Missing --ws-sidebar-width custom property');
  assert.ok(stylesSrc.includes('@media (min-width: 861px)'), 'Missing desktop-only @media guard');
  assert.ok(
    stylesSrc.includes('.studio-root[data-ui="mobile"] .ws-sidebar-resizer'),
    'Missing mobile hide rule for .ws-sidebar-resizer'
  );
  // Existing <= 860px mobile overlay drawer rule remains untouched
  assert.ok(stylesSrc.includes('width: min(270px, 85vw);'), 'Existing <= 860px drawer width rule altered');
});

console.log(`\nFiles panel resize tests: ${passed} passed, ${failed} failed`);
if (failed > 0) {
  process.exit(1);
}
