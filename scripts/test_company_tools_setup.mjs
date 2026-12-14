#!/usr/bin/env node
/**
 * Comprehensive Unit & Integration Tests for Per-Company Shared Tools & Setup Sync:
 *  - ClearNCWorkspace company-scope isolation (local IndexedDB/localStorage never polluted)
 *  - Multi-company switching (Company A -> Company B with zero bleed, uninitialized company seeding)
 *  - Viewer read-only enforcement across all 6 mutation methods + syncCurrentToCompany()
 *  - Sign-out restoration of personal local Tool Cribs & Setup Presets
 *  - Legacy single-crib payload backward compatibility
 *  - TeamWorkspaceClient.canEditActiveTeam() & crib.updated WS event filtering/fields
 *  - Live end-to-end sync against real Node SQLite Team Server (HTTP + WebSocket)
 *  - Tools & Setup Modal dynamic footer states, Viewer disabled controls, and live refresh()
 */

import assert from 'node:assert/strict';
import net from 'node:net';
import { randomBytes, createHash } from 'node:crypto';
import { ClearNCWorkspace } from '../web/clearnc-workspace.js';
import { TeamWorkspaceClient } from '../web/clearnc-team.js';
import { createDefaultSetupPresets } from '../web/clearnc-tooling.js';
import { createTeamServer } from '../deploy/node-team/src/server.mjs';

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

const RFC6455_GUID = '258EAFA5-E914-47DA-95CA-C5AB0DC85B11';

function connectRealWs(port, cookie, query = '') {
  return new Promise((resolve, reject) => {
    const key = randomBytes(16).toString('base64');
    const socket = net.connect(port, '127.0.0.1', () => {
      socket.write(
        [
          `GET /api/team/ws${query} HTTP/1.1`,
          `Host: 127.0.0.1:${port}`,
          'Upgrade: websocket',
          'Connection: Upgrade',
          `Sec-WebSocket-Key: ${key}`,
          'Sec-WebSocket-Version: 13',
          `Cookie: ${cookie}`,
          '',
          '',
        ].join('\r\n')
      );
    });
    let upgraded = false;
    let buf = Buffer.alloc(0);
    const messages = [];
    const waiters = [];

    const push = (m) => {
      if (waiters.length > 0) waiters.shift()(m);
      else messages.push(m);
    };

    socket.on('data', (chunk) => {
      buf = Buffer.concat([buf, chunk]);
      if (!upgraded) {
        const idx = buf.indexOf('\r\n\r\n');
        if (idx === -1) return;
        const head = buf.subarray(0, idx).toString('utf8');
        if (!head.startsWith('HTTP/1.1 101')) {
          socket.destroy();
          return reject(new Error(`WS handshake failed: ${head.split('\r\n')[0]}`));
        }
        const expected = createHash('sha1').update(key + RFC6455_GUID).digest('base64');
        const actual = head
          .split('\r\n')
          .find((l) => l.toLowerCase().startsWith('sec-websocket-accept:'))
          ?.split(':')
          .slice(1)
          .join(':')
          .trim();
        if (actual !== expected) {
          socket.destroy();
          return reject(new Error('WS accept key mismatch'));
        }
        upgraded = true;
        buf = buf.subarray(idx + 4);
        resolve({
          nextJson: (timeoutMs = 2000) =>
            new Promise((res, rej) => {
              if (messages.length > 0) return res(messages.shift());
              const t = setTimeout(() => rej(new Error('Timed out waiting for WS message')), timeoutMs);
              waiters.push((m) => {
                clearTimeout(t);
                res(m);
              });
            }),
          expectNoMessage: (waitMs = 150) =>
            new Promise((res, rej) => {
              if (messages.length > 0) return rej(new Error(`Unexpected WS msg: ${JSON.stringify(messages[0])}`));
              const w = (m) => {
                clearTimeout(t);
                rej(new Error(`Unexpected WS msg: ${JSON.stringify(m)}`));
              };
              const t = setTimeout(() => {
                const i = waiters.indexOf(w);
                if (i !== -1) waiters.splice(i, 1);
                res();
              }, waitMs);
              waiters.push(w);
            }),
          close: () => socket.destroy(),
        });
      }
      while (upgraded && buf.length >= 2) {
        let len = buf[1] & 0x7f;
        let off = 2;
        if (len === 126) {
          if (buf.length < 4) break;
          len = buf.readUInt16BE(2);
          off = 4;
        } else if (len === 127) {
          if (buf.length < 10) break;
          len = Number(buf.readBigUInt64BE(2));
          off = 10;
        }
        if (buf.length < off + len) break;
        const payload = buf.subarray(off, off + len).toString('utf8');
        buf = buf.subarray(off + len);
        try {
          push(JSON.parse(payload));
        } catch {
          // ignore
        }
      }
    });
    socket.on('error', reject);
  });
}

console.log('Running ClearNC Company Shared Tools & Setup Sync tests...');

/* -------------------------------------------------------------------------- */
/* 1. ClearNCWorkspace company isolation, multi-company switch & sign-out     */
/* -------------------------------------------------------------------------- */

await runTest('ClearNCWorkspace: company mode isolates local storage, prevents cross-company bleed, and restores local on sign-out', async () => {
  const ws = new ClearNCWorkspace({ forceBackend: 'memory' });
  await ws.init();

  // Seed user's personal local crib & setup preset
  const localCrib = await ws.saveToolCrib({
    id: 'crib_personal_local',
    name: 'My Personal Garage Mill',
    flavor: 'mill_3axis',
    tools: [
      { assembly_id: 'LOCAL-EM8', name: 'Personal 8mm End Mill', category: 'end_mill', diameter_mm: 8, tool_number: 4 },
    ],
  });
  await ws.setActiveToolCribId('mill_3axis', localCrib.id);
  await ws.saveSetupPresets({
    ...createDefaultSetupPresets(),
    material: { family: 'brass', grade: 'C36000', customGrade: 'Personal-Brass' },
    workholding: {
      ...createDefaultSetupPresets().workholding,
      mill: { type: 'toe_clamps', parallels_height_mm: 15, jaw_grip_height_mm: 5, jaw_width_mm: 100, clamp_clearance_z_mm: 20 },
    },
  });

  // Status starts in local mode
  assert.equal(ws.getCompanyToolsStatus().isCompanyMode, false);

  // Enter Company A mode with a server-synced bundle
  const syncSavesA = [];
  ws.setCompanyToolsContext({
    teamId: 'comp-a',
    teamName: 'Acme Precision',
    readOnly: false,
    onSyncSave: async (bundle) => {
      syncSavesA.push(bundle);
      return { ok: true, updatedBy: 'u-1', updatedByName: 'Rajesh', updatedAt: '2026-05-01T10:00:00Z' };
    },
  });

  const appliedA = ws.applyCompanyToolsAndSetup(
    'comp-a',
    {
      version: 1,
      toolCribs: [
        {
          id: 'crib_acme_haas',
          name: 'Acme Haas VF-2',
          flavor: 'mill_3axis',
          tools: [
            { assembly_id: 'ACME-FM50', name: 'Acme 50mm Face Mill', category: 'face_mill', diameter_mm: 50, tool_number: 1 },
          ],
        },
      ],
      activeToolCribIds: { mill_3axis: 'crib_acme_haas' },
      setupPresets: {
        material: { family: 'stainless', grade: 'SS316L', customGrade: 'Acme-316L' },
        workholding: { mill: { type: 'soft_jaws', parallels_height_mm: 25, jaw_grip_height_mm: 9, jaw_width_mm: 150, clamp_clearance_z_mm: 12 } },
      },
    },
    { updatedBy: 'u-2', updatedByName: 'Priya', updatedAt: '2026-05-01T09:00:00Z' }
  );
  assert.equal(appliedA, true);

  // Active memory reflects Company A + missing flavor starters filled automatically
  assert.equal(ws.getActiveToolCrib('mill_3axis').id, 'crib_acme_haas');
  assert.equal(ws.getActiveToolCrib('mill_3axis').tools[0].assembly_id, 'ACME-FM50');
  assert.ok(ws.getActiveToolCrib('lathe'), 'Missing lathe starter should be auto-filled in memory');
  assert.equal(ws.getSetupPresets().material.grade, 'SS316L');
  assert.equal(ws.getSetupPresets().workholding.mill.type, 'soft_jaws');

  const stA = ws.getCompanyToolsStatus();
  assert.equal(stA.isCompanyMode, true);
  assert.equal(stA.teamId, 'comp-a');
  assert.equal(stA.teamName, 'Acme Precision');
  assert.equal(stA.synced, true);
  assert.equal(stA.updatedByName, 'Priya');

  // Verify ALL 6 mutation methods sync to Company A and NEVER overwrite local adapter
  const extraCrib = await ws.saveToolCrib({
    id: 'crib_acme_vf4',
    name: 'Acme Haas VF-4',
    flavor: 'mill_3axis',
    tools: [{ assembly_id: 'ACME-EM10', name: '10mm Carbide', category: 'end_mill', diameter_mm: 10, tool_number: 2 }],
  });
  assert.equal(syncSavesA.length, 1);
  assert.equal(ws.getCompanyToolsStatus().updatedByName, 'Rajesh');

  await ws.setActiveToolCribId('mill_3axis', extraCrib.id);
  assert.equal(syncSavesA.length, 2);
  assert.equal(syncSavesA.at(-1).activeToolCribIds.mill_3axis, extraCrib.id);

  await ws.deleteToolCrib(extraCrib.id);
  assert.equal(syncSavesA.length, 3);
  assert.equal(ws.getToolCrib(extraCrib.id), null);

  await ws.resetStarterToolCrib('lathe');
  assert.equal(syncSavesA.length, 4);

  const m80Loaded = await ws.loadShopPresetCrib('crib_shop_m80_mill_3axis');
  assert.equal(m80Loaded.tools.length, 11);
  assert.equal(m80Loaded.tools.find((t) => t.assembly_id === 'drill_65')?.tool_material, 'hss');
  assert.equal(m80Loaded.tools.find((t) => t.assembly_id === 'face_63')?.max_step_over_pct, 60);
  assert.equal(syncSavesA.length, 5);
  assert.equal(syncSavesA.at(-1).activeToolCribIds.mill_3axis, 'crib_shop_m80_mill_3axis');

  await ws.saveSetupPresets({
    ...ws.getSetupPresets(),
    material: { family: 'titanium', grade: 'Ti-6Al-4V', customGrade: 'Acme-Ti' },
  });
  assert.equal(syncSavesA.length, 6);
  assert.equal(syncSavesA.at(-1).setupPresets.material.grade, 'Ti-6Al-4V');

  await ws.resetSetupPresets();
  assert.equal(syncSavesA.length, 7);
  assert.equal(syncSavesA.at(-1).setupPresets.material.grade, 'AL6061-T6');

  // Confirm underlying local adapter STILL has ONLY the user's personal local crib & presets!
  const adapterCribs = await ws._adapter.getAllToolCribs();
  assert.ok(adapterCribs.some((c) => c.id === 'crib_personal_local'), 'Personal crib preserved in local adapter');
  assert.ok(!adapterCribs.some((c) => c.id === 'crib_acme_haas'), 'Company A crib must NEVER pollute local adapter');
  const adapterPresets = await ws._adapter.getState('setupPresets');
  assert.equal(adapterPresets.material.customGrade, 'Personal-Brass');

  // Switch to Company B which has payload === null (not yet initialized on server)
  const syncSavesB = [];
  ws.setCompanyToolsContext({
    teamId: 'comp-b',
    teamName: 'Beta Aerospace',
    readOnly: false,
    onSyncSave: async (bundle) => {
      syncSavesB.push(bundle);
      return { ok: true, updatedBy: 'u-1', updatedByName: 'Rajesh', updatedAt: '2026-05-01T11:00:00Z' };
    },
  });
  ws.applyCompanyToolsAndSetup('comp-b', null);

  // CRITICAL: Company A's cribs must NOT bleed into Company B!
  assert.equal(ws.getToolCrib('crib_acme_haas'), null, 'Company A crib must NOT bleed into uninitialized Company B');
  assert.equal(ws.getActiveToolCrib('mill_3axis').id, 'crib_personal_local', 'Uninitialized Company B falls back to user local snapshot for seeding');
  assert.equal(ws.getSetupPresets().material.customGrade, 'Personal-Brass');
  assert.equal(ws.getCompanyToolsStatus().synced, false);
  assert.equal(syncSavesB.length, 0, 'Entering uninitialized company must NOT auto-overwrite server');

  // Stale Company A payload arriving while Company B is active MUST be ignored!
  const staleIgnored = ws.applyCompanyToolsAndSetup('comp-a', {
    version: 1,
    toolCribs: [{ id: 'crib_stale_a', name: 'Stale A', flavor: 'mill_3axis', tools: [] }],
  });
  assert.equal(staleIgnored, false);
  assert.equal(ws.getToolCrib('crib_stale_a'), null);

  // Explicit one-click syncCurrentToCompany() seeds Company B
  const seedRes = await ws.syncCurrentToCompany();
  assert.equal(seedRes.ok, true);
  assert.equal(syncSavesB.length, 1);
  assert.equal(syncSavesB[0].version, 1);
  assert.equal(syncSavesB[0].setupPresets.material.customGrade, 'Personal-Brass');
  assert.equal(ws.getCompanyToolsStatus().synced, true);

  // Sign out -> clearCompanyToolsContext() restores personal local tools & setup cleanly
  const clearedStatus = ws.clearCompanyToolsContext();
  assert.equal(clearedStatus.isCompanyMode, false);
  assert.equal(ws.getActiveToolCrib('mill_3axis').id, 'crib_personal_local');
  assert.equal(ws.getSetupPresets().material.customGrade, 'Personal-Brass');
});

/* -------------------------------------------------------------------------- */
/* 2. Viewer read-only enforcement & legacy single-crib payload compatibility */
/* -------------------------------------------------------------------------- */

await runTest('ClearNCWorkspace: Viewer readOnly refuses all mutations cleanly & legacy single-crib payload loads', async () => {
  const ws = new ClearNCWorkspace({ forceBackend: 'memory' });
  await ws.init();

  let syncCalled = false;
  ws.setCompanyToolsContext({
    teamId: 'comp-ro',
    teamName: 'Read-Only Corp',
    readOnly: true,
    onSyncSave: async () => {
      syncCalled = true;
    },
  });

  // Backward-compatible legacy single-crib payload (no `toolCribs` array, only `tools`)
  ws.applyCompanyToolsAndSetup(
    'comp-ro',
    {
      id: 'legacy_crib_1',
      name: 'Legacy Mill Crib',
      flavor: 'mill_3axis',
      tools: [{ assembly_id: 'LEG-1', name: 'Legacy 6mm End Mill', category: 'end_mill', diameter_mm: 6, tool_number: 5 }],
    },
    { updatedByName: 'Legacy Admin' }
  );

  assert.equal(ws.getActiveToolCrib('mill_3axis').id, 'legacy_crib_1');
  assert.equal(ws.getActiveToolCrib('mill_3axis').tools[0].assembly_id, 'LEG-1');
  assert.equal(ws.getCompanyToolsStatus().readOnly, true);
  assert.equal(ws.getCompanyToolsStatus().synced, true);

  await assert.rejects(() => ws.saveToolCrib({ name: 'Hack', flavor: 'mill_3axis', tools: [] }), { code: 'viewer_read_only' });
  await assert.rejects(() => ws.deleteToolCrib('legacy_crib_1'), { code: 'viewer_read_only' });
  await assert.rejects(() => ws.resetStarterToolCrib('mill_3axis'), { code: 'viewer_read_only' });
  await assert.rejects(() => ws.setActiveToolCribId('mill_3axis', 'legacy_crib_1'), { code: 'viewer_read_only' });
  await assert.rejects(() => ws.saveSetupPresets(createDefaultSetupPresets()), { code: 'viewer_read_only' });
  await assert.rejects(() => ws.resetSetupPresets(), { code: 'viewer_read_only' });
  await assert.rejects(() => ws.syncCurrentToCompany(), { code: 'viewer_read_only' });
  assert.equal(syncCalled, false, 'Read-only Viewer must never invoke onSyncSave');
});

/* -------------------------------------------------------------------------- */
/* 3. TeamWorkspaceClient.canEditActiveTeam & crib.updated WS handling        */
/* -------------------------------------------------------------------------- */

await runTest('TeamWorkspaceClient: canEditActiveTeam() RBAC & crib.updated payload/filtering', async () => {
  const client = new TeamWorkspaceClient({ fetchImpl: async () => ({ ok: false, status: 404, headers: { get: () => null } }) });

  // Unauthenticated -> false
  assert.equal(client.canEditActiveTeam(), false);

  // Single-tenant authenticated -> true
  client.config = { enabled: true, mode: 'single_tenant' };
  client.user = { id: 'u-1', email: 'a@b.com', name: 'Alice' };
  assert.equal(client.canEditActiveTeam(), true);

  // Multi-tenant roles
  client.config = { enabled: true, mode: 'multi_tenant' };
  client.teams = [
    { id: 't-own', name: 'Own Co', role: 'owner' },
    { id: 't-adm', name: 'Adm Co', role: 'admin' },
    { id: 't-mem', name: 'Mem Co', role: 'member' },
    { id: 't-ed', name: 'Ed Co', role: 'editor' },
    { id: 't-view', name: 'View Co', role: 'viewer' },
  ];

  client.setActiveTeam('t-own');
  assert.equal(client.canEditActiveTeam(), true);
  client.setActiveTeam('t-adm');
  assert.equal(client.canEditActiveTeam(), true);
  client.setActiveTeam('t-mem');
  assert.equal(client.canEditActiveTeam(), true);
  client.setActiveTeam('t-ed');
  assert.equal(client.canEditActiveTeam(), true);
  client.setActiveTeam('t-view');
  assert.equal(client.canEditActiveTeam(), false);

  // crib.updated WS filtering & payload normalization
  const events = [];
  client.on('crib.updated', (ev) => events.push(ev));

  // Cross-team event (for t-own while activeTeamId is t-view) must be ignored
  client._handleWsMessage(
    JSON.stringify({
      type: 'crib.updated',
      teamId: 't-own',
      crib: { version: 1, toolCribs: [] },
      updatedBy: 'u-9',
      updatedByName: 'Other',
    })
  );
  assert.equal(events.length, 0);

  // Matching team event passes crib, payload, updatedBy, updatedByName, updatedAt, by
  client._handleWsMessage(
    JSON.stringify({
      type: 'crib.updated',
      teamId: 't-view',
      payload: { version: 1, toolCribs: [], setupPresets: { material: { family: 'steel', grade: '4140' } } },
      updatedAt: '2026-05-01T12:00:00Z',
      by: { id: 'u-2', email: 'bob@co.com', name: 'Bob' },
    })
  );
  assert.equal(events.length, 1);
  assert.equal(events[0].teamId, 't-view');
  assert.equal(events[0].crib.setupPresets.material.grade, '4140');
  assert.equal(events[0].payload.setupPresets.material.grade, '4140');
  assert.equal(events[0].updatedBy, 'u-2');
  assert.equal(events[0].updatedByName, 'Bob');
  assert.equal(events[0].by.name, 'Bob');
});

/* -------------------------------------------------------------------------- */
/* 4. Live End-to-End Integration against real Node SQLite Team Server        */
/* -------------------------------------------------------------------------- */

await runTest('End-to-end live sync: User 1 edit -> Node SQLite /api/team/cribs -> live WS crib.updated -> User 2 workspace (isolated from Company B)', async () => {
  const srv = createTeamServer({
    dbPath: ':memory:',
    disableRateLimit: true,
    env: {
      ORG_NAME: 'ClearNC Cloud E2E',
      PUBLIC_ORIGIN: 'https://clearnc.design2order.in',
      SESSION_SECRET: '0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef',
    },
  });
  await new Promise((r) => srv.server.listen(0, '127.0.0.1', r));
  const port = srv.server.address().port;
  const baseUrl = `http://127.0.0.1:${port}`;

  const postJson = async (pathname, body, cookie = null) => {
    const headers = { 'Content-Type': 'application/json' };
    if (cookie) headers.Cookie = cookie;
    const res = await fetch(`${baseUrl}${pathname}`, { method: 'POST', headers, body: JSON.stringify(body) });
    const data = await res.json();
    const sc = res.headers.get('set-cookie');
    return { status: res.status, data, cookie: sc ? sc.split(';')[0] : null };
  };

  try {
    const u1 = await postJson('/auth/signup', { name: 'Rajesh', email: 'rajesh@shopa.in', password: 'Password123!' });
    const u2 = await postJson('/auth/signup', { name: 'Dinesh', email: 'dinesh@shopa.in', password: 'Password123!' });
    const u3 = await postJson('/auth/signup', { name: 'OtherCo', email: 'other@shopb.in', password: 'Password123!' });

    const compA = (await postJson('/api/team/teams', { name: 'Design2Order Shop A' }, u1.cookie)).data.team;
    const compB = (await postJson('/api/team/teams', { name: 'Other Shop B' }, u3.cookie)).data.team;
    const inv = (await postJson(`/api/team/teams/${compA.id}/invites`, { role: 'member' }, u1.cookie)).data.invite;
    await postJson(`/api/team/invites/${inv.token}/accept`, {}, u2.cookie);

    const makeAuthedFetch = (cookie) => (url, init = {}) => {
      const headers = { ...(init.headers || {}), Cookie: cookie };
      return fetch(url, { ...init, headers });
    };

    const client1 = new TeamWorkspaceClient({ apiBase: baseUrl, fetchImpl: makeAuthedFetch(u1.cookie) });
    const client2 = new TeamWorkspaceClient({ apiBase: baseUrl, fetchImpl: makeAuthedFetch(u2.cookie) });
    await client1.probeConfig();
    await client1.getMe();
    await client2.probeConfig();
    await client2.getMe();

    const ws1 = new ClearNCWorkspace({ forceBackend: 'memory' });
    const ws2 = new ClearNCWorkspace({ forceBackend: 'memory' });
    await ws1.init();
    await ws2.init();

    ws1.setCompanyToolsContext({
      teamId: compA.id,
      teamName: compA.name,
      readOnly: !client1.canEditActiveTeam(),
      onSyncSave: (bundle) => client1.saveTeamCrib(compA.id, bundle),
    });
    ws2.setCompanyToolsContext({
      teamId: compA.id,
      teamName: compA.name,
      readOnly: !client2.canEditActiveTeam(),
      onSyncSave: (bundle) => client2.saveTeamCrib(compA.id, bundle),
    });

    const sock2 = await connectRealWs(port, u2.cookie, `?teamId=${compA.id}`);
    const sock3 = await connectRealWs(port, u3.cookie, `?teamId=${compB.id}`);
    try {
      await sock2.nextJson(); // initial presence.state
      await sock3.nextJson();

      // User 1 adds a company tool & updates Material/Workholding presets
      const crib1 = ws1.getActiveToolCrib('mill_3axis');
      crib1.tools.push({
        assembly_id: 'D2O-EM12',
        name: 'D2O 12mm 5F Variable Helix',
        category: 'end_mill',
        diameter_mm: 12,
        flutes: 5,
        flute_length_mm: 30,
        reach_mm: 52,
        shank_diameter_mm: 12,
        holder_diameter_mm: 40,
        tool_material: 'carbide',
        pocket: 19,
        tool_number: 19,
        length_offset_number: 19,
        diameter_offset_number: 19,
      });
      await ws1.saveToolCrib(crib1);
      const ev1 = await sock2.nextJson();
      assert.equal(ev1.type, 'crib.updated');
      assert.equal(ev1.teamId, compA.id);

      await ws1.saveSetupPresets({
        ...ws1.getSetupPresets(),
        material: { family: 'steel', grade: '4140', customGrade: 'EN24-T' },
        workholding: {
          ...ws1.getSetupPresets().workholding,
          mill: { type: 'soft_jaws', parallels_height_mm: 24, jaw_grip_height_mm: 7, jaw_width_mm: 140, clamp_clearance_z_mm: 15 },
        },
      });
      const ev2 = await sock2.nextJson();
      assert.equal(ev2.type, 'crib.updated');
      assert.equal(ev2.teamId, compA.id);

      // Apply live WS event into User 2's workspace
      ws2.applyCompanyToolsAndSetup(ev2.teamId, ev2.crib ?? ev2.payload, {
        updatedBy: ev2.updatedBy,
        updatedByName: ev2.updatedByName,
        updatedAt: ev2.updatedAt,
      });

      const u2Crib = ws2.getActiveToolCrib('mill_3axis');
      assert.ok(u2Crib.tools.some((t) => t.assembly_id === 'D2O-EM12' && t.tool_number === 19));
      assert.equal(ws2.getSetupPresets().material.customGrade, 'EN24-T');
      assert.equal(ws2.getSetupPresets().workholding.mill.type, 'soft_jaws');
      assert.equal(ws2.getCompanyToolsStatus().updatedByName, 'Rajesh');

      // Company B socket MUST receive zero broadcasts from Company A!
      await sock3.expectNoMessage(150);
    } finally {
      sock2.close();
      sock3.close();
    }
  } finally {
    await srv.close();
  }
});

/* -------------------------------------------------------------------------- */
/* 5. Tools & Setup Modal UI footer states, Viewer read-only & live refresh() */
/* -------------------------------------------------------------------------- */

await runTest('Tools & Setup Modal UI: dynamic company footer states, Sync button, Viewer read-only, and live refresh()', async () => {
  // Minimal DOM harness for openToolsAndSetupModal in Node
  const docListeners = new Map();
  class FakeElement {
    constructor(tag = 'div') {
      this.tagName = tag.toUpperCase();
      this.className = '';
      this.attributes = new Map();
      this.children = [];
      this.parentNode = null;
      this._innerHTML = '';
      this._listeners = new Map();
      this.dataset = {};
      this.value = '';
      this.checked = false;
    }
    get isConnected() {
      return Boolean(this.parentNode);
    }
    setAttribute(k, v) {
      this.attributes.set(k, String(v));
    }
    appendChild(child) {
      child.parentNode = this;
      this.children.push(child);
      return child;
    }
    remove() {
      if (this.parentNode) {
        const idx = this.parentNode.children.indexOf(this);
        if (idx !== -1) this.parentNode.children.splice(idx, 1);
        this.parentNode = null;
      }
    }
    set innerHTML(val) {
      this._innerHTML = String(val);
    }
    get innerHTML() {
      return this._innerHTML;
    }
    addEventListener(type, fn) {
      if (!this._listeners.has(type)) this._listeners.set(type, []);
      this._listeners.get(type).push(fn);
    }
    removeEventListener(type, fn) {
      const list = this._listeners.get(type);
      if (list) {
        const i = list.indexOf(fn);
        if (i !== -1) list.splice(i, 1);
      }
    }
    querySelector(sel) {
      if (sel === '.studio-root') return this;
      if (sel === '.cnc-setup-backdrop') return this.children.find((c) => c.className.includes('cnc-setup-backdrop')) || null;
      if (sel === '[data-tc-action="sync-company"]' && this._innerHTML.includes('data-tc-action="sync-company"')) {
        if (!this._syncBtn) this._syncBtn = new FakeElement('button');
        return this._syncBtn;
      }
      return null;
    }
    querySelectorAll() {
      return [];
    }
  }

  const prevDoc = globalThis.document;
  globalThis.document = {
    createElement: (tag) => new FakeElement(tag),
    addEventListener: (t, fn) => {
      if (!docListeners.has(t)) docListeners.set(t, []);
      docListeners.get(t).push(fn);
    },
    removeEventListener: (t, fn) => {
      const list = docListeners.get(t);
      if (list) {
        const i = list.indexOf(fn);
        if (i !== -1) list.splice(i, 1);
      }
    },
  };

  try {
    const { openToolsAndSetupModal } = await import('../web/clearnc-tooling-ui.js');
    const ws = new ClearNCWorkspace({ forceBackend: 'memory' });
    await ws.init();
    const fakeProvider = {
      getStatusSummary: () => ({ configured: false, label: 'Not configured', detail: '', mode: 'none' }),
      refreshProviderMetadata: async () => null,
    };
    const root = new FakeElement('div');
    const toasts = [];

    // 1. Offline / Local mode
    const handle = openToolsAndSetupModal(root, {
      workspace: ws,
      providerClient: fakeProvider,
      initialTab: 'setup',
      onToast: (m) => toasts.push(m),
    });
    const backdrop = root.children[0];
    assert.ok(backdrop.innerHTML.includes('Stored locally in your browser (IndexedDB / localStorage)'));
    assert.ok(backdrop.innerHTML.includes('data-main-tab="setup"'), 'Setup tab active');

    // 2. Uninitialized Company mode -> shows "Not yet synced" + Sync button
    let syncedPayload = null;
    ws.setCompanyToolsContext({
      teamId: 'comp-ui',
      teamName: 'Design2Order CNC',
      readOnly: false,
      onSyncSave: async (p) => {
        syncedPayload = p;
        return { ok: true, updatedBy: 'u-1', updatedByName: 'Rajesh', updatedAt: '2026-05-01T10:00:00Z' };
      },
    });
    ws.applyCompanyToolsAndSetup('comp-ui', null);
    handle.refresh();
    assert.ok(backdrop.innerHTML.includes('Not yet synced to Design2Order CNC'));
    assert.ok(backdrop.innerHTML.includes('data-tc-action="sync-company"'));
    assert.ok(backdrop.innerHTML.includes('Sync to Design2Order CNC'));
    assert.ok(backdrop.innerHTML.includes('data-main-tab="setup"') && backdrop.innerHTML.includes('tc-setup-form'), 'refresh() preserves active setup tab');

    // Click "Sync to Design2Order CNC" -> syncs & transitions to "Shared with Design2Order CNC · Synced live"
    const clickHandlers = backdrop._syncBtn._listeners.get('click') || [];
    assert.equal(clickHandlers.length, 1);
    await clickHandlers[0]();
    assert.ok(syncedPayload && syncedPayload.version === 1);
    assert.ok(backdrop.innerHTML.includes('Shared with Design2Order CNC &middot; Synced live'));
    assert.ok(backdrop.innerHTML.includes('Updated by Rajesh'));

    // 3. Viewer mode -> shows "Shared by <Company> · View-only" & disables editing controls
    ws.setCompanyToolsContext({
      teamId: 'comp-ui',
      teamName: 'Design2Order CNC',
      readOnly: true,
    });
    handle.refresh();
    assert.ok(backdrop.innerHTML.includes('Shared by Design2Order CNC &middot; View-only'));
    assert.ok(backdrop.innerHTML.includes('Save Setup Presets') && backdrop.innerHTML.includes('disabled title="View-only access"'));

    handle.close();
    assert.equal(handle.isOpen(), false);
  } finally {
    globalThis.document = prevDoc;
  }
});

console.log(`\nSummary: ${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
