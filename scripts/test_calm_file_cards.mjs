#!/usr/bin/env node
/**
 * Regression tests for ClearNC v0.25.9 Calm, Fixed-Height Files Sidebar Cards
 * and Floating `⋯` / Right-Click Context Menu.
 *
 * Zero external dependencies — runnable via `node scripts/test_calm_file_cards.mjs`.
 */

import assert from 'node:assert/strict';
import { STUDIO_CSS } from '../web/clearnc-styles.js';

// Stub minimal browser globals so web/clearnc-studio.js can be imported directly in Node
if (typeof globalThis.HTMLElement === 'undefined') {
  globalThis.HTMLElement = class HTMLElement {};
}
if (typeof globalThis.customElements === 'undefined') {
  globalThis.customElements = {
    get: () => null,
    define: () => {},
  };
}

const {
  ClearNCStudioElement,
  buildFileCardContextMenuItems,
  clampContextMenuPosition,
} = await import('../web/clearnc-studio.js');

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

function makeMockStudioCtx({
  role = 'member',
  activeTeamId = 'team-1',
  teamName = 'Acme Shop',
  viewersByFile = {},
  userId = 'u-me',
  activeTeamFile = null,
  teamRenamingKey = null,
  fileContextMenu = null,
} = {}) {
  const proto = ClearNCStudioElement.prototype;
  return {
    _teamMode: true,
    _cloudMultiTenant: true,
    _teamUser: { id: userId, name: 'Rajesh Akkineni' },
    _activeTeamFile: activeTeamFile,
    _teamJustMovedId: null,
    _teamRenamingKey: teamRenamingKey,
    _fileContextMenu: fileContextMenu,
    teamClient: {
      activeTeamId,
      getActiveTeam: () => (activeTeamId ? { id: activeTeamId, name: teamName, role } : null),
      getOtherViewers: (fileId) => viewersByFile[fileId] || [],
    },
    _isActiveTeamViewer: proto._isActiveTeamViewer,
    _renderTeamFileRowHtml: proto._renderTeamFileRowHtml,
    _renderLocalFileRowHtml: proto._renderLocalFileRowHtml,
    _renderExampleRowHtml: proto._renderExampleRowHtml,
  };
}

function countButtons(html) {
  return (html.match(/<button\b/g) || []).length;
}

console.log('Running ClearNC Calm Fixed-Height File Cards & Floating Context Menu tests...');

/* =========================================================================
 * 1. RENDERED FILE CARD HTML (ZERO INLINE MULTI-BUTTON BARS)
 * ========================================================================= */

await runTest('Shared Team file card (editor) renders calm 2-row fixed layout with single ⋯ trigger and NO inline action bar', () => {
  const ctx = makeMockStudioCtx({ role: 'member' });
  const html = ctx._renderTeamFileRowHtml('shared', {
    id: 'f-mocha',
    name: 'mocha01_op2_face.cnc',
    flavor: 'mill_3axis',
    version: 5,
    updatedAt: new Date(Date.now() - 3600 * 1000).toISOString(),
    updatedBy: { name: 'Rajesh Akkineni' },
    folder: '',
  });

  // Must NOT contain any legacy hover-expanding inline action bars or multi-button chips
  assert.ok(!html.includes('ws-item-actions'), 'Shared card must NOT contain .ws-item-actions');
  assert.ok(!html.includes('ws-team-item-actions'), 'Shared card must NOT contain .ws-team-item-actions');
  assert.ok(!html.includes('ws-team-act-chip'), 'Shared card must NOT contain .ws-team-act-chip');
  assert.ok(!html.includes('data-team-act'), 'Shared card must NOT contain inline data-team-act buttons');
  assert.ok(!html.includes('data-ws-act'), 'Shared card must NOT contain inline data-ws-act buttons');
  assert.equal(countButtons(html), 1, 'Shared card must contain ONLY 1 button (the compact ⋯ trigger)');

  // Row 1: drag grip, filename, flavor pill, compact ⋯ trigger
  assert.ok(html.includes('draggable="true"'), 'Editable shared card must remain draggable');
  assert.ok(html.includes('ws-file-row-top'), 'Shared card must render Row 1 (.ws-file-row-top)');
  assert.ok(html.includes('ws-file-drag-grip'), 'Draggable shared card must render compact drag grip');
  assert.ok(html.includes('mocha01_op2_face.cnc'), 'Shared card must display filename');
  assert.ok(html.includes('3-Axis'), 'Shared card must display compact flavor pill');
  assert.ok(html.includes('data-file-menu-trigger'), 'Shared card must render data-file-menu-trigger');
  assert.ok(html.includes('aria-haspopup="menu"'), 'Trigger must set aria-haspopup="menu"');
  assert.ok(html.includes('aria-expanded="false"'), 'Closed trigger must set aria-expanded="false"');

  // Row 2: quiet single-line metadata with editor + relative time + version
  assert.ok(html.includes('ws-file-row-sub'), 'Shared card must render Row 2 (.ws-file-row-sub)');
  assert.ok(html.includes('ws-file-meta'), 'Shared card must render .ws-file-meta');
  assert.ok(html.includes('Edited by Rajesh Akkineni'), 'Shared metadata must include author');
  assert.ok(html.includes('1h ago'), 'Shared metadata must include relative time');
  assert.ok(html.includes('v5'), 'Shared metadata must include version badge v5');
});

await runTest('Shared Team file card includes compact presence/lock pills ONLY when actively locked or viewed', () => {
  const ctx = makeMockStudioCtx({
    role: 'owner',
    viewersByFile: {
      'f-busy': [{ id: 'u-2', name: 'Asha Patel', editing: true, line: 42 }],
    },
  });
  const htmlBusy = ctx._renderTeamFileRowHtml('shared', {
    id: 'f-busy',
    name: 'housing_op1.cnc',
    flavor: 'mill_5axis',
    version: 3,
    updatedAt: new Date().toISOString(),
    updatedBy: { name: 'Asha Patel' },
    lockedBy: 'u-2',
    lockedByName: 'Asha Patel',
  });

  assert.ok(htmlBusy.includes('ws-team-lock-pill'), 'Locked shared file must show compact lock pill');
  assert.ok(htmlBusy.includes('ws-team-viewer-pill is-editing'), 'Actively edited shared file must show presence pill');
  assert.equal(countButtons(htmlBusy), 1, 'Locked/viewed card must still contain only the ⋯ trigger button');

  const htmlIdle = ctx._renderTeamFileRowHtml('shared', {
    id: 'f-idle',
    name: 'plate_idle.cnc',
    flavor: 'lathe',
    version: 1,
    updatedAt: new Date().toISOString(),
  });
  assert.ok(!htmlIdle.includes('ws-team-lock-pill'), 'Unlocked file must not render lock pill');
  assert.ok(!htmlIdle.includes('ws-team-viewer-pill'), 'Unviewed file must not render viewer pill');
});

await runTest('Shared Team file card (read-only viewer) disables drag grip while keeping calm layout & ⋯ trigger', () => {
  const ctx = makeMockStudioCtx({ role: 'viewer' });
  const html = ctx._renderTeamFileRowHtml('shared', {
    id: 'f-ro',
    name: 'prod_flange.cnc',
    flavor: 'lathe',
    version: 7,
    updatedAt: new Date().toISOString(),
    updatedBy: { name: 'Shop Lead' },
  });

  assert.ok(html.includes('draggable="false"'), 'Viewer shared card must not be draggable');
  assert.ok(!html.includes('ws-file-drag-grip'), 'Viewer shared card must omit drag grip');
  assert.ok(!html.includes('ws-item-actions'), 'Viewer shared card must NOT contain .ws-item-actions');
  assert.ok(!html.includes('ws-team-item-actions'), 'Viewer shared card must NOT contain .ws-team-item-actions');
  assert.ok(html.includes('data-file-menu-trigger'), 'Viewer shared card must still offer ⋯ trigger');
  assert.ok(html.includes('v7'), 'Viewer shared card must show version in metadata');
  assert.equal(countButtons(html), 1, 'Viewer shared card must contain only the ⋯ trigger button');
});

await runTest('Personal Cloud file card renders calm 2-row fixed layout with drag grip, ⋯ trigger, and NO inline actions', () => {
  const ctx = makeMockStudioCtx({ role: 'viewer' }); // Personal files stay writable even if viewer in shared team
  const html = ctx._renderTeamFileRowHtml('personal', {
    id: 'f-pers',
    name: 'test_bracket.cnc',
    flavor: 'mill_turn',
    version: 4,
    updatedAt: new Date(Date.now() - 120 * 1000).toISOString(),
  });

  assert.ok(html.includes('draggable="true"'), 'Personal card must be draggable');
  assert.ok(html.includes('ws-file-drag-grip'), 'Personal card must render drag grip');
  assert.ok(html.includes('Mill-Turn'), 'Personal card must display flavor pill');
  assert.ok(html.includes('data-file-menu-trigger'), 'Personal card must render ⋯ trigger');
  assert.ok(html.includes('v4'), 'Personal card metadata must show version v4');
  assert.ok(!html.includes('ws-item-actions'), 'Personal card must NOT contain .ws-item-actions');
  assert.ok(!html.includes('ws-team-item-actions'), 'Personal card must NOT contain .ws-team-item-actions');
  assert.equal(countButtons(html), 1, 'Personal card must contain ONLY 1 button (⋯ trigger)');
});

await runTest('Local MY PROGRAMS file card renders calm 2-row fixed layout with ⋯ trigger, timestamp, and NO inline action bar', () => {
  const ctx = makeMockStudioCtx();
  const html = ctx._renderLocalFileRowHtml(
    {
      id: 'loc-1',
      name: 'fixture_plate.cnc',
      flavor: 'mill_3axis',
      updatedAt: Date.now() - 5 * 60 * 1000,
    },
    { isActive: true, isRenaming: false }
  );

  assert.ok(html.includes('ws-file-item ws-local-file-item active'), 'Active local card must have active class');
  assert.ok(html.includes('ws-file-row-top'), 'Local card must render Row 1');
  assert.ok(html.includes('ws-file-row-sub'), 'Local card must render Row 2');
  assert.ok(html.includes('fixture_plate.cnc'), 'Local card must display filename');
  assert.ok(html.includes('3-Axis'), 'Local card must display flavor pill');
  assert.ok(html.includes('data-file-menu-trigger'), 'Local card must render ⋯ trigger');
  assert.ok(html.includes('data-file-menu-kind="local"'), 'Local card trigger must specify kind="local"');
  assert.ok(html.includes('aria-haspopup="menu"'), 'Local trigger must set aria-haspopup="menu"');
  assert.ok(html.includes('ws-file-meta'), 'Local card must render timestamp metadata line');
  assert.ok(!html.includes('ws-item-actions'), 'Local card must NOT contain .ws-item-actions');
  assert.ok(!html.includes('data-ws-act'), 'Local card must NOT contain inline data-ws-act buttons');
  assert.equal(countButtons(html), 1, 'Local card must contain ONLY 1 button (⋯ trigger)');
});

await runTest('Built-in Example card renders calm single-row layout with ⋯ trigger and NO hover action bar', () => {
  const ctx = makeMockStudioCtx();
  const html = ctx._renderExampleRowHtml(
    { id: 'sensor_bracket_mill3', name: 'Sensor Bracket (3-Axis)', flavor: 'mill_3axis' },
    { isActive: false }
  );

  assert.ok(html.includes('ws-file-row-top'), 'Example card must use calm .ws-file-row-top');
  assert.ok(html.includes('data-file-menu-trigger'), 'Example card must render ⋯ trigger');
  assert.ok(html.includes('data-file-menu-kind="example"'), 'Example card trigger must specify kind="example"');
  assert.ok(!html.includes('ws-item-actions'), 'Example card must NOT contain .ws-item-actions');
  assert.equal(countButtons(html), 1, 'Example card must contain ONLY 1 button (⋯ trigger)');
});

/* =========================================================================
 * 2. CSS FIXED-HEIGHT & ZERO HOVER REFLOW INVARIANTS
 * ========================================================================= */

await runTest('CSS removes all .ws-item-actions / .ws-team-item-actions hover-expanding rules and prevents hover layout shift', () => {
  assert.ok(!STUDIO_CSS.includes('.ws-item-actions'), 'STUDIO_CSS must not define .ws-item-actions');
  assert.ok(!STUDIO_CSS.includes('.ws-team-item-actions'), 'STUDIO_CSS must not define .ws-team-item-actions');

  // Inspect every CSS rule whose selector touches .ws-file-item:hover or .ws-team-file-item:hover
  const ruleRe = /([^{}]+)\{([^{}]+)\}/g;
  const hoverRules = [];
  let match;
  while ((match = ruleRe.exec(STUDIO_CSS)) !== null) {
    const selector = match[1].trim();
    const body = match[2].trim();
    if (/\.ws-(?:team-)?file-item(?:\.active)?:hover\b/.test(selector)) {
      hoverRules.push({ selector, body });
    }
  }
  assert.ok(hoverRules.length > 0, 'Expected at least one .ws-file-item:hover highlight rule');

  const forbiddenHoverProps = /\b(display|height|min-height|max-height|padding|margin|border-width|flex-wrap|font-size)\s*:/i;
  for (const r of hoverRules) {
    assert.ok(
      !forbiddenHoverProps.test(r.body),
      `Hover rule "${r.selector}" must NOT change layout/height/display; found: ${r.body}`
    );
  }

  // Verify fixed-size 24x24px reserved slot for ⋯ trigger & fixed-height rows
  const triggerRuleMatch = STUDIO_CSS.match(/\.ws-file-menu-trigger\s*\{([^}]+)\}/);
  assert.ok(triggerRuleMatch, 'STUDIO_CSS must define .ws-file-menu-trigger');
  assert.ok(triggerRuleMatch[1].includes('width: 24px'), '.ws-file-menu-trigger must reserve fixed 24px width');
  assert.ok(triggerRuleMatch[1].includes('height: 24px'), '.ws-file-menu-trigger must reserve fixed 24px height');
  assert.ok(!/display\s*:\s*none/i.test(triggerRuleMatch[1]), '.ws-file-menu-trigger must never be display:none at rest');

  const rowSubMatch = STUDIO_CSS.match(/\.ws-file-row-sub\s*\{([^}]+)\}/);
  assert.ok(rowSubMatch, 'STUDIO_CSS must define .ws-file-row-sub');
  assert.ok(rowSubMatch[1].includes('flex-wrap: nowrap'), '.ws-file-row-sub must enforce single-line nowrap');

  // Verify floating context menu styling uses fixed positioning & theme tokens
  const menuRuleMatch = STUDIO_CSS.match(/\.ws-file-context-menu\s*\{([^}]+)\}/);
  assert.ok(menuRuleMatch, 'STUDIO_CSS must define .ws-file-context-menu');
  assert.ok(menuRuleMatch[1].includes('position: fixed'), '.ws-file-context-menu must use position: fixed');
  assert.ok(menuRuleMatch[1].includes('var(--bg-surface)'), '.ws-file-context-menu must use Studio theme surface variable');
  assert.ok(menuRuleMatch[1].includes('var(--border-strong)'), '.ws-file-context-menu must use Studio theme border variable');
  assert.ok(STUDIO_CSS.includes('.ws-ctx-menu-item.is-danger'), 'STUDIO_CSS must style danger menu items');
});

/* =========================================================================
 * 3. CONTEXT MENU ITEM BUILDER (ALL CARD KINDS & PERMISSION GUARDS)
 * ========================================================================= */

await runTest('buildFileCardContextMenuItems: Shared Team (editor) returns all grouped actions with divider before Trash', () => {
  const items = buildFileCardContextMenuItems({
    kind: 'team',
    scope: 'shared',
    version: 5,
    supportsVersionHistory: true,
    role: 'member',
    hasActiveTeam: true,
    sharedScopeLabel: 'Mocha Manufacturing',
  });

  assert.deepEqual(
    items.map((x) => (x.type === 'divider' ? '---' : x.id)),
    ['history', 'rename', 'move-modal', 'move', 'copy', 'download', '---', 'delete']
  );
  assert.equal(items[0].label, 'Version History (v5)');
  assert.equal(items[3].label, 'Move to Personal');
  assert.equal(items[4].label, 'Copy to Personal');
  assert.equal(items[5].label, 'Download .cnc');
  assert.equal(items[7].label, 'Move to Trash');
  assert.equal(items[7].danger, true);
});

await runTest('buildFileCardContextMenuItems: Shared Team (read-only viewer) hides all mutating actions and dangling divider', () => {
  const items = buildFileCardContextMenuItems({
    kind: 'team',
    scope: 'shared',
    version: 5,
    supportsVersionHistory: true,
    role: 'viewer',
    hasActiveTeam: true,
    sharedScopeLabel: 'Mocha Manufacturing',
  });

  assert.deepEqual(
    items.map((x) => (x.type === 'divider' ? '---' : x.id)),
    ['history', 'copy', 'download']
  );
  assert.equal(items[0].label, 'Version History (v5)');
  assert.equal(items[1].label, 'Copy to Personal');
  assert.equal(items[2].label, 'Download .cnc');
  assert.ok(!items.some((x) => x.type === 'divider'), 'Read-only viewer menu must not end with an orphan divider');
  assert.ok(!items.some((x) => x.danger), 'Read-only viewer menu must not show danger delete action');
});

await runTest('buildFileCardContextMenuItems: Personal Cloud (with active team vs without active team vs viewer team role)', () => {
  // With active team (editor)
  const withTeam = buildFileCardContextMenuItems({
    kind: 'team',
    scope: 'personal',
    version: 2,
    supportsVersionHistory: true,
    role: 'admin',
    hasActiveTeam: true,
    sharedScopeLabel: 'Mocha CNC',
  });
  assert.deepEqual(
    withTeam.map((x) => (x.type === 'divider' ? '---' : x.id)),
    ['history', 'rename', 'move-modal', 'move', 'copy', 'download', '---', 'delete']
  );
  assert.equal(withTeam[0].label, 'Version History (v2)');
  assert.equal(withTeam[3].label, 'Move to Mocha CNC');
  assert.equal(withTeam[4].label, 'Copy to Mocha CNC');
  assert.equal(withTeam[7].danger, true);

  // Without active team
  const noTeam = buildFileCardContextMenuItems({
    kind: 'team',
    scope: 'personal',
    version: 1,
    supportsVersionHistory: true,
    role: '',
    hasActiveTeam: false,
    sharedScopeLabel: 'Shared Team',
  });
  assert.deepEqual(
    noTeam.map((x) => (x.type === 'divider' ? '---' : x.id)),
    ['history', 'rename', 'move-modal', 'download', '---', 'delete']
  );

  // Active team where user is read-only viewer (cannot push personal files into shared team, but owns personal file)
  const viewerTeam = buildFileCardContextMenuItems({
    kind: 'team',
    scope: 'personal',
    version: 3,
    supportsVersionHistory: true,
    readOnlyViewer: true,
    hasActiveTeam: true,
    sharedScopeLabel: 'ReadOnly Shop',
  });
  assert.deepEqual(
    viewerTeam.map((x) => (x.type === 'divider' ? '---' : x.id)),
    ['history', 'rename', 'move-modal', 'download', '---', 'delete']
  );

  // When version history is unsupported
  const noHist = buildFileCardContextMenuItems({
    kind: 'team',
    scope: 'personal',
    version: 1,
    supportsVersionHistory: false,
    hasActiveTeam: false,
  });
  assert.ok(!noHist.some((x) => x.id === 'history'), 'Must omit Version History when supportsVersionHistory=false');
});

await runTest('buildFileCardContextMenuItems: Local MY PROGRAMS and Built-in Examples return exact expected actions', () => {
  const localItems = buildFileCardContextMenuItems({ kind: 'local' });
  assert.deepEqual(
    localItems.map((x) => (x.type === 'divider' ? '---' : x.id)),
    ['rename', 'duplicate', 'download', '---', 'delete']
  );
  assert.equal(localItems[0].label, 'Rename');
  assert.equal(localItems[2].label, 'Download .cnc');
  assert.equal(localItems[4].label, 'Delete');
  assert.equal(localItems[4].danger, true);

  const exLocal = buildFileCardContextMenuItems({ kind: 'example', teamMode: false });
  assert.deepEqual(exLocal.map((x) => x.id), ['fork']);

  const exTeamEditor = buildFileCardContextMenuItems({
    kind: 'example',
    teamMode: true,
    hasActiveTeam: true,
    role: 'member',
    sharedScopeLabel: 'Shop Floor',
  });
  assert.deepEqual(exTeamEditor.map((x) => x.id), ['fork-personal', 'fork-shared']);
  assert.equal(exTeamEditor[1].label, 'Save Copy to Shop Floor');

  const exTeamViewer = buildFileCardContextMenuItems({
    kind: 'example',
    teamMode: true,
    hasActiveTeam: true,
    role: 'viewer',
    sharedScopeLabel: 'Shop Floor',
  });
  assert.deepEqual(exTeamViewer.map((x) => x.id), ['fork-personal']);
});

/* =========================================================================
 * 4. VIEWPORT CLAMPING & SMART FLIPPING
 * ========================================================================= */

await runTest('clampContextMenuPosition keeps button-anchored menu inside bounds and flips up for bottom sidebar cards', () => {
  // Normal card near top of sidebar
  const topPos = clampContextMenuPosition({
    anchorRect: { left: 210, right: 234, top: 120, bottom: 144 },
    menuWidth: 210,
    menuHeight: 240,
    viewportWidth: 1280,
    viewportHeight: 800,
    margin: 8,
    gap: 4,
  });
  assert.equal(topPos.flippedY, false);
  assert.equal(topPos.top, 148);
  assert.ok(topPos.left >= 8 && topPos.left + 210 <= 1272);
  assert.ok(topPos.top >= 8 && topPos.top + 240 <= 792);

  // Card near bottom of sidebar (must flip above trigger instead of clipping below screen)
  const bottomPos = clampContextMenuPosition({
    anchorRect: { left: 210, right: 234, top: 752, bottom: 776 },
    menuWidth: 210,
    menuHeight: 260,
    viewportWidth: 1280,
    viewportHeight: 800,
    margin: 8,
    gap: 4,
  });
  assert.equal(bottomPos.flippedY, true, 'Bottom-edge card menu must flip above trigger');
  assert.equal(bottomPos.top, 752 - 260 - 4);
  assert.ok(bottomPos.top >= 8 && bottomPos.top + 260 <= 792);

  // Narrow sidebar card near left edge (right-aligned menu would go < 8, must flip to anchorRect.left)
  const leftEdgePos = clampContextMenuPosition({
    anchorRect: { left: 140, right: 164, top: 200, bottom: 224 },
    menuWidth: 220,
    menuHeight: 180,
    viewportWidth: 1280,
    viewportHeight: 800,
    margin: 8,
    gap: 4,
  });
  assert.equal(leftEdgePos.flippedX, true);
  assert.equal(leftEdgePos.left, 140);
  assert.ok(leftEdgePos.left >= 8 && leftEdgePos.left + 220 <= 1272);
});

await runTest('clampContextMenuPosition clamps right-click pointer menus near viewport edges and tiny screens', () => {
  // Right-click near bottom-right corner
  const cornerPos = clampContextMenuPosition({
    anchorX: 1265,
    anchorY: 790,
    menuWidth: 220,
    menuHeight: 250,
    viewportWidth: 1280,
    viewportHeight: 800,
    margin: 8,
  });
  assert.equal(cornerPos.flippedX, true);
  assert.equal(cornerPos.flippedY, true);
  assert.ok(cornerPos.left >= 8 && cornerPos.left + 220 <= 1272);
  assert.ok(cornerPos.top >= 8 && cornerPos.top + 250 <= 792);

  // Very short viewport (menu height exceeds viewport height; must stay clamped with scrollable maxHeight)
  const tinyPos = clampContextMenuPosition({
    anchorX: 180,
    anchorY: 260,
    menuWidth: 220,
    menuHeight: 340,
    viewportWidth: 360,
    viewportHeight: 300,
    margin: 8,
  });
  assert.ok(tinyPos.left >= 8 && tinyPos.left + 220 <= 352);
  assert.ok(tinyPos.top >= 8);
  assert.equal(tinyPos.maxHeight, 284);
});

/* =========================================================================
 * 5. INTERACTIVE MENU OPEN / CLOSE / ESCAPE FOCUS RESTORE / SCROLL CLOSE
 * ========================================================================= */

await runTest('Floating context menu opens, toggles closed, restores focus on Escape, and closes on sidebar scroll', () => {
  const docListeners = new Map();
  const winListeners = new Map();
  const sidebarListeners = new Map();

  const origDoc = globalThis.document;
  const origWin = globalThis.window;

  globalThis.document = {
    addEventListener(type, fn) {
      if (!docListeners.has(type)) docListeners.set(type, new Set());
      docListeners.get(type).add(fn);
    },
    removeEventListener(type, fn) {
      docListeners.get(type)?.delete(fn);
    },
  };
  globalThis.window = {
    innerWidth: 1280,
    innerHeight: 800,
    addEventListener(type, fn) {
      if (!winListeners.has(type)) winListeners.set(type, new Set());
      winListeners.get(type).add(fn);
    },
    removeEventListener(type, fn) {
      winListeners.get(type)?.delete(fn);
    },
  };

  try {
    let focusedTarget = null;
    const makeClasses = () => {
      const s = new Set();
      return {
        add: (...a) => a.forEach((x) => s.add(x)),
        remove: (...a) => a.forEach((x) => s.delete(x)),
        contains: (x) => s.has(x),
      };
    };

    const rowEl = { classList: makeClasses() };
    const triggerAttrs = new Map([['aria-expanded', 'false']]);
    const triggerEl = {
      isConnected: true,
      dataset: {
        fileMenuKind: 'team',
        scope: 'shared',
        fileId: 'f-1',
        fileName: 'mocha01_op2_face.cnc',
      },
      classList: makeClasses(),
      setAttribute: (k, v) => triggerAttrs.set(k, String(v)),
      getAttribute: (k) => triggerAttrs.get(k),
      closest: (sel) => (sel === '.ws-file-item' ? rowEl : null),
      getBoundingClientRect: () => ({ left: 210, right: 234, top: 740, bottom: 764 }),
      focus: () => {
        focusedTarget = triggerEl;
      },
    };

    const menuAttrs = new Map([['aria-hidden', 'true']]);
    const menuEl = {
      hidden: true,
      innerHTML: '',
      style: {},
      setAttribute: (k, v) => menuAttrs.set(k, String(v)),
      getAttribute: (k) => menuAttrs.get(k),
      getBoundingClientRect: () => ({ width: 210, height: 240 }),
      focus: () => {
        focusedTarget = menuEl;
      },
    };

    const sidebarEl = {
      addEventListener(type, fn) {
        if (!sidebarListeners.has(type)) sidebarListeners.set(type, new Set());
        sidebarListeners.get(type).add(fn);
      },
      removeEventListener(type, fn) {
        sidebarListeners.get(type)?.delete(fn);
      },
      querySelectorAll: () => [],
    };

    const proto = ClearNCStudioElement.prototype;
    const ctx = {
      ...makeMockStudioCtx({ role: 'member' }),
      wsSidebarEl: sidebarEl,
      wsFileContextMenuEl: menuEl,
      _getSharedScopeLabel: () => 'Mocha Shop',
      _hasActiveTeamForSharedActions: proto._hasActiveTeamForSharedActions,
      _buildContextMenuItemsForTarget: proto._buildContextMenuItemsForTarget,
      _toggleFileContextMenuFromTrigger: proto._toggleFileContextMenuFromTrigger,
      _openFileContextMenu: proto._openFileContextMenu,
      _closeFileContextMenu: proto._closeFileContextMenu,
    };
    ctx.teamClient.getCachedFileMeta = () => ({ id: 'f-1', version: 5 });

    // 1. Open via trigger
    ctx._toggleFileContextMenuFromTrigger(triggerEl);
    assert.equal(menuEl.hidden, false, 'Menu must become visible');
    assert.equal(menuAttrs.get('aria-hidden'), 'false');
    assert.equal(triggerAttrs.get('aria-expanded'), 'true');
    assert.equal(rowEl.classList.contains('is-menu-open'), true);
    assert.ok(menuEl.innerHTML.includes('Version History (v5)'), 'Menu HTML must include Version History (v5)');
    assert.ok(menuEl.innerHTML.includes('Move to Trash'), 'Menu HTML must include Move to Trash');
    // Trigger was near bottom (740..764 on 800px screen), so top must be flipped above 740
    assert.ok(parseInt(menuEl.style.top, 10) < 740, `Expected flipped top < 740, got ${menuEl.style.top}`);

    // 2. Escape closes menu and restores focus to trigger
    let escapePrevented = false;
    for (const fn of [...(docListeners.get('keydown') || [])]) {
      fn({
        key: 'Escape',
        preventDefault: () => { escapePrevented = true; },
        stopPropagation: () => {},
      });
    }
    assert.equal(escapePrevented, true, 'Escape must call preventDefault');
    assert.equal(menuEl.hidden, true, 'Escape must hide menu');
    assert.equal(triggerAttrs.get('aria-expanded'), 'false', 'Escape must reset aria-expanded');
    assert.equal(focusedTarget, triggerEl, 'Escape must restore focus to trigger button');

    // 3. Re-open, then sidebar scroll must close it cleanly
    ctx._toggleFileContextMenuFromTrigger(triggerEl);
    assert.equal(menuEl.hidden, false);
    for (const fn of [...(sidebarListeners.get('scroll') || [])]) {
      fn({});
    }
    assert.equal(menuEl.hidden, true, 'Scrolling sidebar must close open menu');
    assert.equal(ctx._fileContextMenu, null);

    // 4. Re-open, then clicking same trigger toggles it closed
    ctx._toggleFileContextMenuFromTrigger(triggerEl);
    assert.equal(menuEl.hidden, false);
    ctx._toggleFileContextMenuFromTrigger(triggerEl);
    assert.equal(menuEl.hidden, true, 'Clicking active trigger again must close menu');
  } finally {
    globalThis.document = origDoc;
    globalThis.window = origWin;
  }
});

console.log(`Calm File Cards tests: ${passed} passed, ${failed} failed`);
if (failed > 0) {
  process.exit(1);
}
