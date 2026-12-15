#!/usr/bin/env node
/**
 * Comprehensive UI & contract regression tests for ClearNC v0.26.0 Studio Header Declutter,
 * Compact Top-Right Account/Company Dropdown, Machine Picker Checkmark, Sidebar Cleanup,
 * Single Live Sync Dot, Quiet Editor Save Pill, Inline Tab Lock, Plain-English Auto-Pause,
 * Tool Crib touch_probe specs, Setup datumPickupFallback, and Autocomplete/Hover docs.
 *
 * Zero external dependencies — runnable via `node scripts/test_studio_header_declutter.mjs`.
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import { STUDIO_CSS } from '../web/clearnc-styles.js';
import {
  PROBE_PROTOCOLS,
  sanitizeTool,
  validateTool,
  createDefaultToolCribs,
  createDefaultSetupPresets,
  sanitizeSetupPresets,
} from '../web/clearnc-tooling.js';
import { FALLBACK_SCHEMA } from '../web/clearnc-schema.js';
import { extractProgramContext } from '../web/clearnc-highlighter.js';
import { getCompletionsAtCaret, resolveHoverInfo } from '../web/clearnc-context.js';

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
  formatMachineCertTooltip,
  buildAccountMenuModel,
} = await import('../web/clearnc-studio.js');

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');

const studioSource = fs.readFileSync(path.join(repoRoot, 'web', 'clearnc-studio.js'), 'utf8');
const vizSource = fs.readFileSync(path.join(repoRoot, 'web', 'clearnc-visualizer.js'), 'utf8');
const toolingUiSource = fs.readFileSync(path.join(repoRoot, 'web', 'clearnc-tooling-ui.js'), 'utf8');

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

/** Extract the desktop <header class="toolbar">...</header> template from clearnc-studio.js */
function extractDesktopToolbarHtml() {
  const m = studioSource.match(/<header class="toolbar">([\s\S]*?)<\/header>/);
  assert.ok(m, 'Must find <header class="toolbar"> in web/clearnc-studio.js');
  return m[0];
}

/** Extract the mobile Sheet B <section class="m-job-sheet">...</section> template */
function extractMobileJobSheetHtml() {
  const m = studioSource.match(/<section class="m-job-sheet"[\s\S]*?<\/section>/);
  assert.ok(m, 'Must find <section class="m-job-sheet"> in web/clearnc-studio.js');
  return m[0];
}

/** Extract the mobile sidebar drawer <aside class="m-sidebar-drawer">...</aside> template */
function extractMobileDrawerHtml() {
  const m = studioSource.match(/<aside class="m-sidebar-drawer"[\s\S]*?<\/aside>/);
  assert.ok(m, 'Must find <aside class="m-sidebar-drawer"> in web/clearnc-studio.js');
  return m[0];
}

function makeFakeElement(tag = 'div') {
  const attrs = new Map();
  const classes = new Set();
  const listeners = new Map();
  return {
    tagName: tag.toUpperCase(),
    innerHTML: '',
    textContent: '',
    hidden: false,
    dataset: {},
    title: '',
    style: {},
    focused: false,
    classList: {
      add: (...cs) => cs.forEach((c) => classes.add(c)),
      remove: (...cs) => cs.forEach((c) => classes.delete(c)),
      toggle: (c, force) => {
        const next = force === undefined ? !classes.has(c) : Boolean(force);
        if (next) classes.add(c);
        else classes.delete(c);
        return next;
      },
      contains: (c) => classes.has(c),
    },
    setAttribute: (k, v) => attrs.set(k, String(v)),
    getAttribute: (k) => (attrs.has(k) ? attrs.get(k) : null),
    addEventListener: (ev, fn) => {
      if (!listeners.has(ev)) listeners.set(ev, []);
      listeners.get(ev).push(fn);
    },
    getBoundingClientRect: () => ({ left: 1200, right: 1230, top: 10, bottom: 40, width: 248, height: 240 }),
    focus() {
      this.focused = true;
    },
    _classes: classes,
    _attrs: attrs,
  };
}

console.log('Running ClearNC v0.26.0 Studio Header Declutter & Probe Integration tests...');

/* =========================================================================
 * 1. TOP HEADER: MACHINE PICKER BESIDE MACHINE TYPE + COMPACT CHECKMARK
 * ========================================================================= */

await runTest('Top header places .machine-picker directly beside .flavor-badge with compact checkmark icon (no CTRL-VERIFIED pill)', () => {
  const toolbar = extractDesktopToolbarHtml();
  const firstGroupMatch = toolbar.match(/<div class="toolbar-group toolbar-group-left">([\s\S]*?)<\/div>\s*<div class="toolbar-group/);
  assert.ok(firstGroupMatch, 'Must find first .toolbar-group in desktop header');
  const firstGroup = firstGroupMatch[1];

  const flavorIdx = firstGroup.indexOf('class="flavor-badge"');
  const pickerIdx = firstGroup.indexOf('class="machine-picker"');
  const findIdx = firstGroup.indexOf('data-action="ide-find"');
  assert.ok(flavorIdx >= 0, 'First toolbar-group must contain .flavor-badge');
  assert.ok(pickerIdx > flavorIdx, '.machine-picker must appear right after .flavor-badge in first toolbar-group');
  assert.ok(pickerIdx < findIdx, '.machine-picker must appear directly beside .flavor-badge (before Find)');

  // Button inside .machine-picker-btn must NOT contain loud text badge like CTRL-VERIFIED / Controller-Verified
  const pickerBtnMatch = firstGroup.match(/<button[^>]*class="machine-picker-btn"[^>]*>([\s\S]*?)<\/button>/);
  assert.ok(pickerBtnMatch, 'Must find .machine-picker-btn');
  const pickerBtnHtml = pickerBtnMatch[1];
  assert.ok(pickerBtnHtml.includes('machine-cert-icon'), '.machine-picker-btn must render compact .machine-cert-icon');
  assert.ok(pickerBtnHtml.includes('<svg'), '.machine-picker-btn must render SVG checkmark icon');
  assert.ok(!/CTRL-VERIFIED|Controller-Verified|Spec-Verified|Shop-Proven/i.test(pickerBtnHtml.replace(/title="[^"]*"/g, '').replace(/aria-label="[^"]*"/g, '')),
    '.machine-picker-btn visible text must NOT contain CTRL-VERIFIED / Controller-Verified text pill');

  // Verify _renderMachinePickerButton() dynamically sets compact icon + hover tooltip and keeps popover full cert-pill
  const certEl = makeFakeElement('span');
  const labelEl = makeFakeElement('span');
  const btnEl = makeFakeElement('button');
  const ctx = {
    machinePickerLabelEl: labelEl,
    machinePickerCertEl: certEl,
    machinePickerBtnEl: btnEl,
    _getActiveMachineProfile: () => ({
      id: 'mitsubishi_m80',
      name: 'Mitsubishi M80',
      manufacturer: 'Mitsubishi Electric',
      model: 'M80',
      controller_display: 'M80',
      certification: 'controller_verified',
    }),
    _syncDownloadGcodeButton: () => {},
    _syncMobileChrome: () => {},
  };
  ClearNCStudioElement.prototype._renderMachinePickerButton.call(ctx);
  assert.equal(labelEl.textContent, 'Mitsubishi M80');
  assert.equal(certEl.dataset.tier, 'controller_verified');
  assert.ok(certEl.innerHTML.includes('<svg'), 'Dynamic render must keep SVG checkmark icon');
  assert.ok(!certEl.textContent, 'Dynamic render must NOT inject text pill into machinePickerCertEl');
  assert.ok(certEl.title.includes('Controller-Verified') && certEl.title.includes('Mitsubishi M80'), 'Hover tooltip must explain verification for Mitsubishi M80');
  assert.equal(certEl.getAttribute('aria-label'), certEl.title);

  // Also test formatMachineCertTooltip across all tiers
  const specMeta = formatMachineCertTooltip({ id: 'generic_mill', name: 'Generic Mill', certification: 'spec_verified' });
  assert.equal(specMeta.tier, 'spec_verified');
  assert.equal(specMeta.isVerified, false);
  assert.ok(specMeta.tooltip.includes('Spec-Verified'));

  const shopMeta = formatMachineCertTooltip({ id: 'haas_vf2', name: 'Haas VF-2', certification: 'shop_floor_proven' });
  assert.equal(shopMeta.tier, 'shop_floor_proven');
  assert.equal(shopMeta.isVerified, true);
  assert.ok(shopMeta.tooltip.includes('Shop-Floor Proven'));

  // Popover list must still keep full .cert-pill badge
  assert.ok(studioSource.includes('<span class="cert-pill" data-tier="${escapeHtml(tier)}">${escapeHtml(certLabel)}</span>'),
    'Machine picker popover list must retain full .cert-pill tier label');
});

/* =========================================================================
 * 2. REMOVED TOOLBAR & MOBILE CLUTTER (.cnc, probe-toggle, Batch/Strict, M01, Auto-Pause)
 * ========================================================================= */

await runTest('Desktop toolbar & mobile drawer have NO .cnc button, NO probe-toggle, NO Batch/Strict toggle, and NO M01 button', () => {
  const toolbar = extractDesktopToolbarHtml();
  const jobSheet = extractMobileJobSheetHtml();
  const drawer = extractMobileDrawerHtml();

  // Desktop toolbar removals
  assert.ok(!toolbar.includes('data-action="download-cnc"'), 'Desktop toolbar must NOT have [data-action="download-cnc"] button');
  assert.ok(!toolbar.includes('data-el="probe-toggle"'), 'Desktop toolbar must NOT have [data-el="probe-toggle"]');
  assert.ok(!toolbar.includes('data-probe-btn'), 'Desktop toolbar must NOT have [data-probe-btn] controls');
  assert.ok(!toolbar.includes('data-opt-btn'), 'Desktop toolbar must NOT have [data-opt-btn] (Batch Tools | Strict Order)');
  assert.ok(!toolbar.includes('Batch Tools') && !toolbar.includes('Strict Order'), 'Desktop toolbar must NOT render Batch Tools / Strict Order');
  assert.ok(!toolbar.includes('data-action="toggle-opt-stop"'), 'Desktop toolbar must NOT have M01 [data-action="toggle-opt-stop"] button');
  assert.ok(!/>M01</.test(toolbar), 'Desktop toolbar must NOT render M01 button text');

  // Guard check for download-cnc listener
  assert.ok(studioSource.includes("sr.querySelector('[data-action=\"download-cnc\"]')?.addEventListener"),
    'download-cnc click listener must be safely guarded with ?.');

  // Mobile drawer & Sheet B removals
  assert.ok(!jobSheet.includes('data-probe-btn'), 'Mobile Sheet B must NOT contain [data-probe-btn] controls');
  assert.ok(!jobSheet.includes('data-el="probe-toggle"'), 'Mobile Sheet B must NOT contain probe-toggle');
  assert.ok(!jobSheet.includes('data-opt-btn'), 'Mobile Sheet B must NOT contain [data-opt-btn] (Batch Tools | Strict Order)');
  assert.ok(!jobSheet.includes('job-m01-row') && !jobSheet.includes('M01'), 'Mobile Sheet B must NOT contain raw M01 jargon/switch');
  assert.ok(!drawer.includes('data-probe-btn') && !drawer.includes('data-opt-btn'), 'Mobile drawer must NOT contain probe or Batch/Strict toggles');
  assert.ok(!drawer.includes('Job, M01'), 'Mobile drawer must NOT show raw M01 jargon in Job menu item');
});

await runTest('Visualizer places plain-English Auto-Pause toggle right next to Play / Step playback controls (not top 3D toolbar)', () => {
  const vizTopToolbar = vizSource.match(/<div class="viz-topbar">([\s\S]*?)<div class="viz-stage">/);
  assert.ok(vizTopToolbar, 'Must locate top .viz-topbar in clearnc-visualizer.js');
  assert.ok(!vizTopToolbar[1].includes('data-toggle="autopause"'), 'Auto-Pause must NOT remain in top .viz-topbar');

  const vizControls = vizSource.match(/<div class="viz-controls">([\s\S]*?)<\/div>\s*<\/div>/);
  assert.ok(vizControls, 'Must locate bottom .viz-controls in clearnc-visualizer.js');
  const ctrlHtml = vizControls[1];
  const playIdx = ctrlHtml.indexOf('data-action="play"');
  const nextStepIdx = ctrlHtml.indexOf('data-action="next-step"');
  const autoPauseIdx = ctrlHtml.indexOf('data-toggle="autopause"');
  const speedIdx = ctrlHtml.indexOf('data-el="speed"');
  assert.ok(playIdx >= 0 && nextStepIdx > playIdx, 'Play & Step controls must exist in .viz-controls');
  assert.ok(autoPauseIdx > nextStepIdx && autoPauseIdx < speedIdx, 'Auto-Pause toggle must sit right beside Play / Step playback controls');
  assert.ok(ctrlHtml.includes('>Auto-Pause<'), 'Auto-Pause button must use plain-English label');
  const autoPauseTag = ctrlHtml.match(/<button[^>]*data-toggle="autopause"[^>]*>/)?.[0] || '';
  assert.ok(!/\bM00\b|\bM01\b/.test(autoPauseTag), 'Auto-Pause button tooltip must use plain English (no M00/M01 jargon)');
});

/* =========================================================================
 * 3. COMPACT TOP-RIGHT ACCOUNT AVATAR DROPDOWN & SIDEBAR CLEANUP
 * ========================================================================= */

await runTest('Top-right account control renders compact initials avatar (RA) without inline name or inline Sign out button', () => {
  const toolbar = extractDesktopToolbarHtml();
  assert.ok(!toolbar.includes('team-user-name'), 'Top header must NOT render inline .team-user-name text');
  assert.ok(!toolbar.includes('team-signout-btn'), 'Top header must NOT render inline .team-signout-btn');
  assert.ok(!toolbar.includes('Sign out</button>'), 'Top header must NOT contain inline Sign out button');

  // Account button must be at the far right of toolbar (after status pill and cloud-signin-btn)
  const statusIdx = toolbar.indexOf('data-el="status"');
  const signInIdx = toolbar.indexOf('data-el="cloud-signin-btn"');
  const accountIdx = toolbar.indexOf('data-el="team-user-chip"');
  assert.ok(accountIdx > signInIdx && signInIdx > statusIdx, 'Account avatar button must sit at the far right of the top header bar');
  assert.ok(toolbar.includes('class="team-account-btn"'), 'Top-right avatar must use compact circular .team-account-btn');
  assert.ok(toolbar.includes('aria-haspopup="menu"'), 'Top-right avatar button must declare aria-haspopup="menu"');

  // Verify dedicated .toolbar-account-group pins RA avatar to far top-right on both wide and <=1520px wrapped headers
  const accountGroupMatch = toolbar.match(/<div class="toolbar-group toolbar-account-group">([\s\S]*?)<\/div>/);
  assert.ok(accountGroupMatch, 'Desktop header must wrap account controls in dedicated .toolbar-account-group');
  assert.ok(accountGroupMatch[1].includes('data-el="cloud-signin-btn"') && accountGroupMatch[1].includes('data-el="team-user-chip"'),
    '.toolbar-account-group must contain cloud-signin-btn and team-user-chip');
  assert.ok(STUDIO_CSS.includes('.toolbar-account-group') && STUDIO_CSS.includes('@media (max-width: 1520px)'),
    'CSS must pin .toolbar-account-group to top-right on <=1520px wrapped headers');

  // Verify CSS sizes avatar button to compact ~30px circle
  assert.ok(STUDIO_CSS.includes('.team-account-btn') && STUDIO_CSS.includes('border-radius: 50%'), 'CSS must style .team-account-btn as a circular button');
  assert.ok(STUDIO_CSS.includes('.team-account-menu'), 'CSS must style floating .team-account-menu');
});

await runTest('Account & Company dropdown menu renders user info, company list with checkmark, Invite/Members, Create New Company/Team, and Sign Out, and handles actions & Escape/outside close', async () => {
  // Pure model test
  const model = buildAccountMenuModel({
    user: { id: 'u1', name: 'Rajesh Akkineni', email: 'rajesh@primeform.io' },
    teams: [
      { id: 't1', name: 'Primeform Labs', memberCount: 4, role: 'owner' },
      { id: 't2', name: 'Apex Machining', memberCount: 2, role: 'member' },
    ],
    activeTeamId: 't1',
    multiTenant: true,
    wsState: 'connected',
  });
  assert.equal(model.initials, 'RA');
  assert.equal(model.userName, 'Rajesh Akkineni');
  assert.equal(model.userEmail, 'rajesh@primeform.io');
  assert.equal(model.showCompanySection, true);
  assert.equal(model.teams.length, 2);
  assert.equal(model.teams[0].active, true);
  assert.equal(model.teams[1].active, false);
  assert.equal(model.canManageMembers, true);

  // Full open/action/Escape lifecycle test on mock Studio context
  const docListeners = new Map();
  const winListeners = new Map();
  const prevDoc = globalThis.document;
  const prevWin = globalThis.window;
  globalThis.document = {
    addEventListener: (ev, fn) => docListeners.set(ev, fn),
    removeEventListener: (ev, fn) => {
      if (docListeners.get(ev) === fn) docListeners.delete(ev);
    },
  };
  globalThis.window = {
    innerWidth: 1280,
    innerHeight: 800,
    addEventListener: (ev, fn) => winListeners.set(ev, fn),
    removeEventListener: (ev, fn) => {
      if (winListeners.get(ev) === fn) winListeners.delete(ev);
    },
  };

  try {
    const triggerEl = makeFakeElement('button');
    const menuEl = makeFakeElement('div');
    menuEl.hidden = true;

    const calls = [];
    const ctx = {
      _teamMode: true,
      _cloudMultiTenant: true,
      _teamUser: { id: 'u1', name: 'Rajesh Akkineni', email: 'rajesh@primeform.io' },
      _accountMenuOpen: false,
      _onAccountMenuDocPointerDown: null,
      _onAccountMenuDocKeyDown: null,
      _onAccountMenuResize: null,
      teamUserChipEl: triggerEl,
      teamAccountMenuEl: menuEl,
      teamClient: {
        wsState: 'connected',
        activeTeamId: 't1',
        teams: [
          { id: 't1', name: 'Primeform Labs', memberCount: 4, role: 'owner' },
          { id: 't2', name: 'Apex Machining', memberCount: 2, role: 'member' },
        ],
        getActiveTeam: () => ({ id: 't1', name: 'Primeform Labs', memberCount: 4, role: 'owner' }),
      },
      _closeFileContextMenu: () => {},
      _closeAllTeamNewMenus: () => {},
      _setMachinePickerOpen: () => {},
      _switchActiveTeam: async (id) => calls.push(['switch-team', id]),
      _openTeamMembersModal: async () => calls.push(['team-members']),
      _openCreateTeamModal: () => calls.push(['team-create']),
      _handleTeamSignOut: async () => calls.push(['signout']),
      _buildAccountMenuModel: ClearNCStudioElement.prototype._buildAccountMenuModel,
      _renderAccountMenuContents: ClearNCStudioElement.prototype._renderAccountMenuContents,
      _openAccountMenu: ClearNCStudioElement.prototype._openAccountMenu,
      _closeAccountMenu: ClearNCStudioElement.prototype._closeAccountMenu,
      _toggleAccountMenu: ClearNCStudioElement.prototype._toggleAccountMenu,
      _handleAccountMenuAction: ClearNCStudioElement.prototype._handleAccountMenuAction,
    };

    ctx._toggleAccountMenu();
    assert.equal(ctx._accountMenuOpen, true);
    assert.equal(menuEl.hidden, false);
    assert.equal(triggerEl.getAttribute('aria-expanded'), 'true');
    assert.ok(menuEl.innerHTML.includes('Rajesh Akkineni'), 'Menu header must show full name');
    assert.ok(menuEl.innerHTML.includes('rajesh@primeform.io'), 'Menu header must show email');
    assert.ok(menuEl.innerHTML.includes('Primeform Labs') && menuEl.innerHTML.includes('Apex Machining'), 'Menu must list user companies');
    assert.ok(menuEl.innerHTML.includes('aria-checked="true"'), 'Active company must have active checkmark');
    assert.ok(menuEl.innerHTML.includes('Invite / Manage Members'), 'Menu must include Invite / Manage Members action');
    assert.ok(menuEl.innerHTML.includes('Create New Company / Team'), 'Menu must include Create New Company / Team action');
    assert.ok(menuEl.innerHTML.includes('Sign Out'), 'Menu must include Sign Out action');

    // Escape closes menu & restores focus
    const onKey = docListeners.get('keydown');
    assert.ok(onKey, 'Escape listener must be registered when open');
    onKey({ key: 'Escape', preventDefault: () => {}, stopPropagation: () => {} });
    assert.equal(ctx._accountMenuOpen, false);
    assert.equal(menuEl.hidden, true);
    assert.equal(triggerEl.focused, true);

    // Reopen & test actions
    ctx._openAccountMenu();
    await ctx._handleAccountMenuAction('switch-team', 't2');
    assert.equal(ctx._accountMenuOpen, false);
    ctx._openAccountMenu();
    await ctx._handleAccountMenuAction('team-members');
    ctx._openAccountMenu();
    await ctx._handleAccountMenuAction('team-create');
    ctx._openAccountMenu();
    await ctx._handleAccountMenuAction('signout');
    assert.deepEqual(calls, [
      ['switch-team', 't2'],
      ['team-members'],
      ['team-create'],
      ['signout'],
    ]);
  } finally {
    globalThis.document = prevDoc;
    globalThis.window = prevWin;
  }
});

await runTest('Left Files sidebar removes bulky team-switcher select & Invite/+ New Team buttons and keeps clean Shared header', () => {
  const wrapEl = makeFakeElement('div');
  const titleEl = makeFakeElement('span');
  const newSharedEl = makeFakeElement('div');
  const newFolderEl = makeFakeElement('button');

  const ctx = {
    _teamMode: true,
    _cloudMultiTenant: true,
    _accountMenuOpen: false,
    wsTeamSwitcherWrapEl: wrapEl,
    wsTeamSharedTitleEl: titleEl,
    wsTeamNewSharedEl: newSharedEl,
    wsTeamNewFolderSharedEl: newFolderEl,
    teamClient: {
      activeTeamId: 't1',
      teams: [{ id: 't1', name: 'Primeform Labs', memberCount: 3 }],
      getActiveTeam: () => ({ id: 't1', name: 'Primeform Labs', memberCount: 3 }),
    },
  };

  ClearNCStudioElement.prototype._renderTeamSwitcher.call(ctx);
  assert.equal(titleEl.textContent, 'Primeform Labs', 'Shared section header must show active company name');
  assert.equal(wrapEl.innerHTML, '', 'Sidebar switcher wrap must be empty when user has a company/team');
  assert.equal(wrapEl.style.display, 'none', 'Sidebar switcher wrap must be hidden when user has a company/team');
  assert.ok(!wrapEl.innerHTML.includes('ws-team-switcher-select'), 'Must NOT render bulky team-switcher <select>');
  assert.ok(!wrapEl.innerHTML.includes('Invite / Members'), 'Must NOT render Invite / Members button in sidebar');
  assert.ok(!wrapEl.innerHTML.includes('+ New Team'), 'Must NOT render + New Team button in sidebar');

  // Zero teams case: compact single-line link only
  ctx.teamClient.teams = [];
  ctx.teamClient.activeTeamId = null;
  ctx.teamClient.getActiveTeam = () => null;
  ClearNCStudioElement.prototype._renderTeamSwitcher.call(ctx);
  assert.ok(wrapEl.innerHTML.includes('ws-team-zero-link') && wrapEl.innerHTML.includes('team-create-open'),
    'Zero-team state must render compact single-line Create Company/Team link');
  assert.ok(!wrapEl.innerHTML.includes('ws-team-zero-card'), 'Must NOT render bulky zero-team card');
});

/* =========================================================================
 * 4. SINGLE LIVE/SYNC DOT, QUIET EDITOR SAVE PILL & INLINE TAB LOCK (#395, #396, #397)
 * ========================================================================= */

await runTest('Single consolidated Live Sync indicator: NO sidebar ● LIVE pill and NO persistent bottom-left Live Sync Active banner when connected', () => {
  assert.ok(!studioSource.includes('data-el="ws-team-live-badge"'), 'Sidebar must NOT contain duplicate ● LIVE badge');

  const syncDotEl = makeFakeElement('span');
  const chipEl = makeFakeElement('button');
  const privacyEl = makeFakeElement('div');
  const ctx = {
    _teamMode: true,
    _teamUser: { id: 'u1', name: 'Rajesh Akkineni', email: 'rajesh@primeform.io' },
    _accountMenuOpen: false,
    teamSyncDotEl: syncDotEl,
    teamUserChipEl: chipEl,
    wsPrivacyPillEl: privacyEl,
    teamClient: { wsState: 'connected', orgName: 'Primeform Labs' },
    _syncMobileChrome: () => {},
  };

  ClearNCStudioElement.prototype._updateTeamSyncChrome.call(ctx);
  assert.equal(syncDotEl.dataset.state, 'connected');
  assert.ok(syncDotEl.title.includes('Live Sync Active'));
  assert.equal(privacyEl.style.display, 'none', 'Bottom-left privacy/sync card must be hidden when live-connected');

  // When reconnecting/offline, show compact warning cleanly
  ctx.teamClient.wsState = 'reconnecting';
  ClearNCStudioElement.prototype._updateTeamSyncChrome.call(ctx);
  assert.equal(syncDotEl.dataset.state, 'reconnecting');
  assert.equal(privacyEl.style.display, '', 'Bottom-left card should appear as compact warning when reconnecting');
  assert.ok(privacyEl.innerHTML.includes('Reconnecting'), 'Warning should clearly indicate Reconnecting state');
});

await runTest('Quiet editor save pill: hidden when cleanly synced/saved; visible only for Unsaved, Saving, Conflict, or Save failed', () => {
  const pill = makeFakeElement('span');
  const ctx = {
    _teamMode: true,
    _activeTeamFile: { id: 'f1', scope: 'shared', name: 'part.cnc', version: 5 },
    _teamConflict: null,
    _teamSaving: false,
    _teamDirty: false,
    _teamSaveError: false,
    _activeExampleId: null,
    _exampleDirty: false,
    editorTabsBarEl: { querySelector: (sel) => (sel === '[data-el="editor-save-pill"]' ? pill : null) },
  };

  // Cleanly synced -> hidden, zero "Synced · Shared v5" text
  ClearNCStudioElement.prototype._renderTeamSaveIndicator.call(ctx);
  assert.equal(pill.hidden, true, 'Save pill must be hidden when file is cleanly synced');
  assert.equal(pill.innerHTML, '', 'Save pill must NOT render "Synced · Shared v5" noise');

  // Dirty -> visible "Unsaved"
  ctx._teamDirty = true;
  ClearNCStudioElement.prototype._renderTeamSaveIndicator.call(ctx);
  assert.equal(pill.hidden, false);
  assert.ok(pill.innerHTML.includes('Unsaved'));

  // Saving -> visible "Saving…"
  ctx._teamSaving = true;
  ClearNCStudioElement.prototype._renderTeamSaveIndicator.call(ctx);
  assert.equal(pill.hidden, false);
  assert.ok(pill.innerHTML.includes('Saving'));

  // Save failed -> visible "Save failed"
  ctx._teamSaving = false;
  ctx._teamSaveError = true;
  ClearNCStudioElement.prototype._renderTeamSaveIndicator.call(ctx);
  assert.equal(pill.hidden, false);
  assert.ok(pill.innerHTML.includes('Save failed'));

  // Conflict -> visible "Sync conflict"
  ctx._teamSaveError = false;
  ctx._teamConflict = { reason: 'conflict' };
  ClearNCStudioElement.prototype._renderTeamSaveIndicator.call(ctx);
  assert.equal(pill.hidden, false);
  assert.ok(pill.innerHTML.includes('Sync conflict'));

  // Local mode clean -> hidden (no "Saved locally" noise)
  const localPill = makeFakeElement('span');
  const localCtx = {
    _teamMode: false,
    _saveState: 'saved',
    _activeExampleId: null,
    _exampleDirty: false,
    workspace: { getActiveTabId: () => 'local-1' },
    editorTabsBarEl: { querySelector: () => localPill },
  };
  ClearNCStudioElement.prototype._renderSaveIndicator.call(localCtx);
  assert.equal(localPill.hidden, true, 'Local save pill must be hidden when cleanly saved');
  assert.ok(!localPill.innerHTML.includes('Saved locally'));
});

await runTest('Shared file editor tab embeds compact inline Lock icon and removes standalone right-side [🔓 Lock] button', () => {
  const tabsBarEl = makeFakeElement('div');
  const pill = makeFakeElement('span');
  tabsBarEl.querySelector = (sel) => (sel === '[data-el="editor-save-pill"]' ? pill : null);

  const makeCtx = ({ lockedBy = null, lockedByName = null, role = 'member' } = {}) => ({
    _teamMode: true,
    _teamUser: { id: 'u1', name: 'Rajesh Akkineni' },
    _teamOpenTabs: [
      { scope: 'shared', id: 'f-shared' },
      { scope: 'personal', id: 'f-pers' },
    ],
    _activeTeamFile: { id: 'f-shared', scope: 'shared', name: 'bracket.cnc', version: 3, lockedBy, lockedByName },
    _teamDirty: false,
    _teamSaving: false,
    _teamSaveError: false,
    _teamConflict: null,
    editorTabsBarEl: tabsBarEl,
    teamClient: {
      getCachedFileMeta: (scope, id) =>
        scope === 'shared'
          ? { id, name: 'bracket.cnc', flavor: 'mill_3axis', lockedBy, lockedByName }
          : { id, name: 'draft.cnc', flavor: 'mill_3axis' },
      getOtherViewers: () => [],
      getActiveTeam: () => ({ id: 't1', name: 'Primeform Labs', role }),
    },
    _isActiveTeamViewer: ClearNCStudioElement.prototype._isActiveTeamViewer,
    _renderTeamSaveIndicator: ClearNCStudioElement.prototype._renderTeamSaveIndicator,
  });

  // 1. Unlocked shared tab for editor
  ClearNCStudioElement.prototype._renderTeamEditorTabs.call(makeCtx({ role: 'member' }));
  assert.ok(!tabsBarEl.innerHTML.includes('editor-lock-btn'), 'Must NOT render standalone right-side .editor-lock-btn');
  assert.ok(tabsBarEl.innerHTML.includes('editor-tab-lock is-unlocked'), 'Unlocked shared tab must contain inline .editor-tab-lock');
  assert.ok(tabsBarEl.innerHTML.includes('Lock file for exclusive editing'), 'Unlocked tab lock must include clear tooltip');
  // Personal tab must NOT have lock icon
  const personalTabHtml = tabsBarEl.innerHTML.match(/data-tab-team-scope="personal"[\s\S]*?<\/button>/)?.[0] || '';
  assert.ok(!personalTabHtml.includes('editor-tab-lock'), 'Personal tab must NOT render shared lock button');

  // 2. Locked by me -> solid accent lock icon
  ClearNCStudioElement.prototype._renderTeamEditorTabs.call(makeCtx({ lockedBy: 'u1', lockedByName: 'Rajesh Akkineni' }));
  assert.ok(tabsBarEl.innerHTML.includes('editor-tab-lock is-locked-mine'));
  assert.ok(tabsBarEl.innerHTML.includes('Locked by you — click to unlock'));

  // 3. Locked by teammate (admin can force unlock)
  ClearNCStudioElement.prototype._renderTeamEditorTabs.call(makeCtx({ lockedBy: 'u2', lockedByName: 'Alex Chen', role: 'admin' }));
  assert.ok(tabsBarEl.innerHTML.includes('editor-tab-lock is-locked-other'));
  assert.ok(tabsBarEl.innerHTML.includes('Locked by Alex Chen — click to unlock'));

  // 4. Viewer (read-only) unlocked -> no lock trigger rendered
  ClearNCStudioElement.prototype._renderTeamEditorTabs.call(makeCtx({ lockedBy: null, role: 'viewer' }));
  assert.ok(!tabsBarEl.innerHTML.includes('editor-tab-lock is-unlocked'), 'Read-only viewer must NOT see interactive lock button on unlocked file');
});

/* =========================================================================
 * 5. STUDIO COMPILE DEFAULTS (pickup_mode: 'auto', optimize_tool_changes: null)
 * ========================================================================= */

await runTest('Studio defaults pickup_mode to auto (honoring Setup datumPickupFallback) and optimize_tool_changes to null', () => {
  assert.ok(studioSource.includes("this._pickupMode = 'auto';"), 'Constructor must default _pickupMode to auto');
  assert.ok(studioSource.includes('this._optimizeToolChanges = null;'), 'Constructor must default _optimizeToolChanges to null');

  const ctx = {
    _pickupMode: 'auto',
    workspace: {
      getSetupPresets: () => ({ datumPickupFallback: 'auto' }),
    },
  };
  assert.equal(ClearNCStudioElement.prototype._getEffectivePickupMode.call(ctx, 'program p {}'), 'auto');

  // Setup preset set to 'manual' without declared probe -> passes 'manual'
  ctx.workspace.getSetupPresets = () => ({ datumPickupFallback: 'manual' });
  assert.equal(ClearNCStudioElement.prototype._getEffectivePickupMode.call(ctx, 'program p {}'), 'manual');

  // Setup preset set to 'manual' WITH a declared touch_probe -> stays 'auto' so declared probe is used automatically
  assert.equal(
    ClearNCStudioElement.prototype._getEffectivePickupMode.call(ctx, 'tools { tool p1 { type: touch_probe, stylus_dia: 6mm } }'),
    'auto'
  );
});

/* =========================================================================
 * 6. TOOL CRIB touch_probe SPECS + SETUP PRESET + AUTOCOMPLETE / HOVER DOCS
 * ========================================================================= */

await runTest('Tool Crib supports touch_probe specifications & Setup presets support datumPickupFallback', () => {
  assert.deepEqual(
    PROBE_PROTOCOLS.map((p) => p.id),
    ['auto', 'renishaw', 'mitsubishi', 'fanuc', 'haas', 'heidenhain', 'siemens']
  );

  // Mill touch_probe sanitize & validate
  const millProbe = sanitizeTool(
    {
      assembly_id: 'PROBE-20',
      name: 'Renishaw OMP40-2',
      category: 'touch_probe',
      pocket: 20,
      stylus_dia: 6,
      stylus_len: 50,
      probe_protocol: 'renishaw',
      approach_feed: 1500,
      measure_feed: 150,
      overtravel: 3,
    },
    'mill_3axis',
    20
  );
  assert.equal(millProbe.category, 'touch_probe');
  assert.equal(millProbe.pocket, 20);
  assert.equal(millProbe.tool_number, 20);
  assert.equal(millProbe.stylus_dia, 6);
  assert.equal(millProbe.diameter_mm, 6);
  assert.equal(millProbe.stylus_len, 50);
  assert.equal(millProbe.reach_mm, 50);
  assert.equal(millProbe.probe_protocol, 'renishaw');
  assert.equal(millProbe.approach_feed, 1500);
  assert.equal(millProbe.measure_feed, 150);
  assert.equal(millProbe.overtravel, 3);
  assert.equal(validateTool(millProbe, 'mill_3axis').valid, true);

  // Invalid probe specs rejected cleanly
  const badProbe = { ...millProbe, stylus_dia: 0, overtravel: -1, probe_protocol: 'unknown_proto' };
  const badCheck = validateTool(badProbe, 'mill_3axis');
  assert.equal(badCheck.valid, false);
  assert.ok(badCheck.errors.some((e) => /stylus diameter/i.test(e)));
  assert.ok(badCheck.errors.some((e) => /protocol/i.test(e)));
  assert.ok(badCheck.errors.some((e) => /overtravel/i.test(e)));

  // Lathe touch_probe sanitize & validate
  const latheProbe = sanitizeTool(
    {
      assembly_id: 'Z-PROBE',
      name: 'Turret Touch Probe',
      type: 'touch_probe',
      tool_number: 12,
      stylus_dia: 4,
      stylus_len: 35,
      probe_protocol: 'fanuc',
      approach_feed: 1200,
      measure_feed: 100,
      overtravel: 2.5,
    },
    'lathe',
    12
  );
  assert.equal(latheProbe.type, 'touch_probe');
  assert.equal(latheProbe.stylus_dia, 4);
  assert.equal(latheProbe.probe_protocol, 'fanuc');
  assert.equal(validateTool(latheProbe, 'lathe').valid, true);

  // Starter mill crib has PROBE-1 with populated probe fields
  const starters = createDefaultToolCribs();
  const millCrib = starters.find((c) => c.flavor === 'mill_3axis');
  const starterProbe = millCrib?.tools?.find((t) => t.category === 'touch_probe');
  assert.ok(starterProbe, 'Starter 3-axis crib must include a touch_probe');
  assert.equal(starterProbe.stylus_dia, 6);
  assert.equal(starterProbe.probe_protocol, 'auto');
  assert.equal(starterProbe.approach_feed, 1500);
  assert.equal(starterProbe.measure_feed, 150);
  assert.equal(starterProbe.overtravel, 3);

  // Setup presets datumPickupFallback
  const defPresets = createDefaultSetupPresets();
  assert.equal(defPresets.datumPickupFallback, 'auto');
  assert.equal(sanitizeSetupPresets({ datumPickupFallback: 'manual' }).datumPickupFallback, 'manual');
  assert.equal(sanitizeSetupPresets({ datumPickupFallback: 'invalid' }).datumPickupFallback, 'auto');

  // Tooling UI renders touch_probe form inputs & setup datum_pickup_fallback control
  for (const field of ['name="stylus_dia"', 'name="stylus_len"', 'name="probe_protocol"', 'name="approach_feed"', 'name="measure_feed"', 'name="overtravel"', 'data-el="setup-datum-pickup-fallback"']) {
    assert.ok(toolingUiSource.includes(field), `clearnc-tooling-ui.js must render ${field}`);
  }
});

await runTest('Autocomplete & hover docs cover touch_probe specs, safety.datum_pickup, safety/program tool_order, and locate_datum/datum_pickup.method', () => {
  const completeAt = (src, caret) =>
    getCompletionsAtCaret(src, caret, FALLBACK_SCHEMA, extractProgramContext(src), { forceAll: true });

  // 1. touch_probe tool spec keys
  const probeKeySrc = 'program demo { flavor: mill_3axis }\ntools {\n  tool p1 {\n    type: touch_probe\n    \n  }\n}';
  const probeKeyOff = probeKeySrc.indexOf('    \n  }') + 4;
  const probeKeys = completeAt(probeKeySrc, probeKeyOff);
  const probeKeyNames = probeKeys.items.map((i) => i.name);
  for (const k of ['stylus_dia', 'stylus_len', 'probe_protocol', 'approach_feed', 'measure_feed', 'overtravel']) {
    assert.ok(probeKeyNames.includes(k), `touch_probe autocomplete must suggest key "${k}"`);
  }

  // 2. probe_protocol enum choices
  const protoSrc = 'program demo { flavor: mill_3axis }\ntools {\n  tool p1 {\n    type: touch_probe\n    probe_protocol: \n  }\n}';
  const protoOff = protoSrc.indexOf('probe_protocol: ') + 'probe_protocol: '.length;
  const protoItems = completeAt(protoSrc, protoOff);
  const protoRaw = protoItems.items.map((i) => i.rawValue || i.name.replace(/"/g, ''));
  for (const pr of ['auto', 'renishaw', 'mitsubishi', 'fanuc', 'haas', 'heidenhain', 'siemens']) {
    assert.ok(protoRaw.includes(pr), `probe_protocol autocomplete must suggest "${pr}"`);
  }

  // 3. safety.datum_pickup & safety.tool_order keys + values
  const safetySrc = 'program demo { flavor: mill_3axis }\nsetup "Op 1" {\n  safety {\n    \n  }\n}';
  const safetyOff = safetySrc.indexOf('    \n  }') + 4;
  const safetyKeys = completeAt(safetySrc, safetyOff).items.map((i) => i.name);
  assert.ok(safetyKeys.includes('datum_pickup'), 'safety autocomplete must suggest datum_pickup');
  assert.ok(safetyKeys.includes('tool_order'), 'safety autocomplete must suggest tool_order');

  const safetyDpSrc = 'program demo { flavor: mill_3axis }\nsetup "Op 1" {\n  safety {\n    datum_pickup: \n  }\n}';
  const safetyDpOff = safetyDpSrc.indexOf('datum_pickup: ') + 'datum_pickup: '.length;
  const safetyDpVals = completeAt(safetyDpSrc, safetyDpOff).items.map((i) => i.name);
  for (const v of ['auto', 'guided_macro', 'manual', 'probe']) {
    assert.ok(safetyDpVals.includes(v), `safety.datum_pickup autocomplete must suggest "${v}"`);
  }

  // 4. program.tool_order key + values
  const progToSrc = 'program demo {\n  flavor: mill_3axis\n  tool_order: \n}';
  const progToOff = progToSrc.indexOf('tool_order: ') + 'tool_order: '.length;
  const progToVals = completeAt(progToSrc, progToOff).items.map((i) => i.name);
  assert.ok(progToVals.includes('batched') && progToVals.includes('strict'), 'program.tool_order must suggest batched and strict');

  // 5. locate_datum.method & datum_pickup.method values
  const locSrc = 'program demo { flavor: mill_3axis }\nsetup "Op 2" {\n  step "Datum" {\n    locate_datum {\n      method: \n    }\n  }\n}';
  const locOff = locSrc.indexOf('method: ') + 'method: '.length;
  const locVals = completeAt(locSrc, locOff).items.map((i) => i.name);
  for (const v of ['auto', 'guided_macro', 'manual', 'probe']) {
    assert.ok(locVals.includes(v), `locate_datum.method autocomplete must suggest "${v}"`);
  }

  const dpOpSrc = 'program demo { flavor: mill_3axis }\nsetup "Op 2" {\n  step "Datum" {\n    datum_pickup {\n      method: \n    }\n  }\n}';
  const dpOpOff = dpOpSrc.indexOf('method: ') + 'method: '.length;
  const dpOpVals = completeAt(dpOpSrc, dpOpOff).items.map((i) => i.name);
  for (const v of ['auto', 'guided_macro', 'manual', 'probe']) {
    assert.ok(dpOpVals.includes(v), `datum_pickup.method autocomplete must suggest "${v}"`);
  }

  // 6. Hover docs for probe spec key, safety.datum_pickup, and touch_probe value
  const hoverSrc = 'program demo { flavor: mill_3axis }\ntools {\n  tool p1 {\n    type: touch_probe\n    stylus_dia: 6mm\n  }\n}\nsetup "Op 1" {\n  safety {\n    datum_pickup: guided_macro\n    tool_order: strict\n  }\n}';
  const stylusHover = resolveHoverInfo(hoverSrc, hoverSrc.indexOf('stylus_dia') + 2, FALLBACK_SCHEMA, null, 'mill_3axis');
  assert.ok(stylusHover && stylusHover.title === 'tool.stylus_dia', 'Hover on stylus_dia must show tool.stylus_dia docs');

  const dpHover = resolveHoverInfo(hoverSrc, hoverSrc.indexOf('datum_pickup') + 2, FALLBACK_SCHEMA, null, 'mill_3axis');
  assert.ok(dpHover && dpHover.title === 'safety.datum_pickup', 'Hover on datum_pickup must show safety.datum_pickup docs');

  const toHover = resolveHoverInfo(hoverSrc, hoverSrc.indexOf('tool_order') + 2, FALLBACK_SCHEMA, null, 'mill_3axis');
  assert.ok(toHover && toHover.title === 'safety.tool_order', 'Hover on tool_order must show safety.tool_order docs');

  const tpValHover = resolveHoverInfo(hoverSrc, hoverSrc.indexOf('touch_probe') + 2, FALLBACK_SCHEMA, null, 'mill_3axis');
  assert.ok(tpValHover && tpValHover.title === 'touch_probe', 'Hover on touch_probe must show touch_probe docs');
});

console.log(`Studio Header Declutter tests: ${passed} passed, ${failed} failed`);
if (failed > 0) {
  process.exit(1);
}
