#!/usr/bin/env node
/**
 * Unit tests for ClearNC Team Workspace Client (`web/clearnc-team.js`).
 * Zero external dependencies — runnable directly via `node scripts/test_team_client.mjs`
 * or `node --test scripts/test_team_client.mjs`.
 */

import assert from 'node:assert/strict';
import {
  TeamWorkspaceClient,
  TeamConflictError,
  TeamLockedError,
  TeamAuthError,
  normalizeFolderPath,
  getUserInitials,
  formatTeamRelativeTime,
  formatByteSize,
  buildWebSocketUrl,
  groupFilesByFolder,
  buildFolderTree,
  resolveTeamDropTarget,
  computeLineDiff,
  decideRemoteFileUpdateAction,
} from '../web/clearnc-team.js';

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

function makeJsonResponse(status, body, contentType = 'application/json') {
  return {
    status,
    ok: status >= 200 && status < 300,
    headers: {
      get(key) {
        return key.toLowerCase() === 'content-type' ? contentType : null;
      },
    },
    async json() {
      if (typeof body === 'string') return JSON.parse(body);
      return body;
    },
  };
}

class MockWebSocket {
  static instances = [];
  constructor(url) {
    this.url = url;
    this.readyState = 0; // CONNECTING
    this.sent = [];
    this._listeners = new Map();
    MockWebSocket.instances.push(this);
  }
  addEventListener(type, fn) {
    if (!this._listeners.has(type)) this._listeners.set(type, new Set());
    this._listeners.get(type).add(fn);
  }
  send(data) {
    this.sent.push(JSON.parse(data));
  }
  close() {
    if (this.readyState === 3) return;
    this.readyState = 3;
    this._dispatch('close', {});
  }
  _open() {
    this.readyState = 1; // OPEN
    this._dispatch('open', {});
  }
  _receive(obj) {
    this._dispatch('message', { data: JSON.stringify(obj) });
  }
  _drop() {
    this.readyState = 3;
    this._dispatch('close', {});
  }
  _dispatch(type, ev) {
    for (const fn of this._listeners.get(type) || []) {
      fn(ev);
    }
  }
}

console.log('Running ClearNC Team Workspace Client tests...');

await runTest('probeConfig: silently falls back to disabled on 404 (GitHub Pages / offline)', async () => {
  const calls = [];
  const client = new TeamWorkspaceClient({
    fetchImpl: async (url, init) => {
      calls.push({ url, init });
      return makeJsonResponse(404, { error: 'not found' });
    },
    locationObj: { protocol: 'https:', host: 'primeformlabs.github.io' },
  });
  const cfg = await client.probeConfig();
  assert.deepEqual(cfg, { enabled: false });
  assert.equal(client.enabled, false);
  assert.equal(calls.length, 1);
  assert.equal(calls[0].url, '/api/team/config');
  assert.equal(calls[0].init.credentials, 'same-origin');
});

await runTest('probeConfig: silently falls back on network error, HTML 200, and timeout abort', async () => {
  // Network error
  const c1 = new TeamWorkspaceClient({
    fetchImpl: async () => {
      throw new TypeError('Failed to fetch');
    },
    locationObj: { protocol: 'https:', host: 'example.com' },
  });
  assert.equal((await c1.probeConfig()).enabled, false);

  // HTML 200 (SPA fallback page)
  const c2 = new TeamWorkspaceClient({
    fetchImpl: async () => makeJsonResponse(200, '<html>not json</html>', 'text/html'),
    locationObj: { protocol: 'https:', host: 'example.com' },
  });
  assert.equal((await c2.probeConfig()).enabled, false);

  // Timeout abort
  const c3 = new TeamWorkspaceClient({
    probeTimeoutMs: 25,
    fetchImpl: async (_url, init) =>
      new Promise((_resolve, reject) => {
        init.signal?.addEventListener('abort', () => reject(new Error('Aborted')));
      }),
    locationObj: { protocol: 'https:', host: 'example.com' },
  });
  assert.equal((await c3.probeConfig()).enabled, false);

  // file:// skips probe completely
  let calledOnFile = false;
  const c4 = new TeamWorkspaceClient({
    fetchImpl: async () => {
      calledOnFile = true;
      return makeJsonResponse(200, { enabled: true });
    },
    locationObj: { protocol: 'file:', host: '' },
  });
  assert.equal((await c4.probeConfig()).enabled, false);
  assert.equal(calledOnFile, false);
});

await runTest('probeConfig + getMe (401 -> 200) + logout contract', async () => {
  let signedIn = false;
  const requests = [];
  const client = new TeamWorkspaceClient({
    fetchImpl: async (url, init) => {
      requests.push({ method: init.method, url, credentials: init.credentials });
      if (url === '/api/team/config') {
        return makeJsonResponse(200, {
          enabled: true,
          provider: 'microsoft',
          orgName: 'Acme Precision',
          loginUrl: '/auth/login',
          logoutUrl: '/auth/logout',
          devAuth: true,
        });
      }
      if (url === '/api/team/me') {
        if (!signedIn) return makeJsonResponse(401, { error: 'unauthorized' });
        return makeJsonResponse(200, {
          user: { id: 'u-alice', email: 'alice@acme.com', name: 'Alice Chen' },
          orgName: 'Acme Precision',
        });
      }
      if (url === '/auth/logout' && init.method === 'POST') {
        signedIn = false;
        return makeJsonResponse(200, { ok: true });
      }
      return makeJsonResponse(404, { error: 'not found' });
    },
    locationObj: { protocol: 'https:', host: 'studio.acme.com' },
  });

  const cfg = await client.probeConfig();
  assert.equal(cfg.enabled, true);
  assert.equal(cfg.orgName, 'Acme Precision');
  assert.equal(cfg.devAuth, true);

  assert.equal(await client.getMe(), null);
  assert.equal(client.isAuthenticated, false);

  signedIn = true;
  const me = await client.getMe();
  assert.equal(me.user.id, 'u-alice');
  assert.equal(me.user.email, 'alice@acme.com');
  assert.equal(client.isAuthenticated, true);

  const out = await client.logout();
  assert.deepEqual(out, { ok: true });
  assert.equal(client.isAuthenticated, false);
  assert.ok(requests.every((r) => r.credentials === 'same-origin'));
});

await runTest('CRUD + Move + Copy + Cache consistency', async () => {
  const calls = [];
  const client = new TeamWorkspaceClient({
    fetchImpl: async (url, init) => {
      const body = init.body ? JSON.parse(init.body) : null;
      calls.push({ method: init.method, url, body });
      if (init.method === 'GET' && url === '/api/team/files') {
        return makeJsonResponse(200, {
          personal: [
            {
              id: 'p1',
              scope: 'personal',
              folder: 'Drafts',
              name: 'bracket.cnc',
              flavor: 'mill_3axis',
              version: 1,
              updatedAt: '2026-12-09T10:00:00Z',
            },
          ],
          shared: [],
        });
      }
      if (init.method === 'POST' && url === '/api/team/files') {
        return makeJsonResponse(201, {
          file: {
            id: 'p2',
            scope: body.scope,
            folder: body.folder,
            name: body.name,
            source: body.source,
            flavor: body.flavor,
            version: 1,
            updatedAt: '2026-12-09T10:05:00Z',
          },
        });
      }
      if (init.method === 'GET' && url === '/api/team/files/personal/p2') {
        return makeJsonResponse(200, {
          file: {
            id: 'p2',
            scope: 'personal',
            folder: 'Fixtures',
            name: 'fixture.cnc',
            source: 'program "Fixture" {}',
            flavor: 'mill_3axis',
            version: 1,
            updatedAt: '2026-12-09T10:05:00Z',
          },
        });
      }
      if (init.method === 'PUT' && url === '/api/team/files/personal/p2') {
        return makeJsonResponse(200, {
          file: {
            id: 'p2',
            scope: 'personal',
            folder: 'Fixtures',
            name: 'fixture.cnc',
            source: body.source,
            flavor: 'mill_3axis',
            version: 2,
            updatedAt: '2026-12-09T10:06:00Z',
          },
        });
      }
      if (init.method === 'POST' && url === '/api/team/files/personal/p2/move') {
        return makeJsonResponse(200, {
          file: {
            id: 'p2',
            scope: body.targetScope,
            folder: body.targetFolder,
            name: 'fixture.cnc',
            source: 'program "Fixture v2" {}',
            flavor: 'mill_3axis',
            version: 3,
            updatedAt: '2026-12-09T10:07:00Z',
          },
        });
      }
      if (init.method === 'POST' && url === '/api/team/files/shared/p2/copy') {
        return makeJsonResponse(201, {
          file: {
            id: 'p3',
            scope: body.targetScope,
            folder: body.targetFolder,
            name: 'fixture.cnc',
            source: 'program "Fixture v2" {}',
            flavor: 'mill_3axis',
            version: 1,
            updatedAt: '2026-12-09T10:08:00Z',
          },
        });
      }
      if (init.method === 'DELETE' && url === '/api/team/files/personal/p3') {
        return makeJsonResponse(200, { ok: true, id: 'p3', scope: 'personal' });
      }
      return makeJsonResponse(404, { error: 'unhandled' });
    },
    locationObj: { protocol: 'https:', host: 'studio.acme.com' },
  });

  const listed = await client.listFiles();
  assert.equal(listed.personal.length, 1);
  assert.equal(listed.shared.length, 0);

  const created = await client.createFile({
    scope: 'personal',
    name: 'fixture.cnc',
    folder: '/Fixtures//',
    source: 'program "Fixture" {}',
    flavor: 'mill_3axis',
  });
  assert.equal(created.id, 'p2');
  assert.equal(created.folder, 'Fixtures');
  assert.equal(client.files.personal.length, 2);

  const fetched = await client.getFile('personal', 'p2');
  assert.equal(fetched.source, 'program "Fixture" {}');

  const updated = await client.updateFile('personal', 'p2', {
    source: 'program "Fixture v2" {}',
    expectedVersion: 1,
  });
  assert.equal(updated.version, 2);
  assert.equal(calls.at(-1).body.expectedVersion, 1);

  const moved = await client.moveFile('personal', 'p2', {
    targetScope: 'shared',
    targetFolder: 'ShopFloor',
  });
  assert.equal(moved.scope, 'shared');
  assert.equal(moved.folder, 'ShopFloor');
  assert.equal(client.files.personal.some((f) => f.id === 'p2'), false);
  assert.equal(client.files.shared.some((f) => f.id === 'p2'), true);

  const copied = await client.copyFile('shared', 'p2', {
    targetScope: 'personal',
    targetFolder: '',
  });
  assert.equal(copied.id, 'p3');
  assert.equal(copied.scope, 'personal');
  assert.equal(client.files.personal.some((f) => f.id === 'p3'), true);
  assert.equal(client.files.shared.some((f) => f.id === 'p2'), true);

  await client.deleteFile('personal', 'p3');
  assert.equal(client.files.personal.some((f) => f.id === 'p3'), false);
});

await runTest('409 Conflict throws TeamConflictError with latest server file and supports force overwrite', async () => {
  let receivedForce = false;
  const client = new TeamWorkspaceClient({
    fetchImpl: async (_url, init) => {
      const body = JSON.parse(init.body);
      if (!body.force && body.expectedVersion === 2) {
        return makeJsonResponse(409, {
          error: 'conflict',
          current: {
            id: 's1',
            scope: 'shared',
            name: 'manifold.cnc',
            source: '// Bob latest edit',
            version: 3,
            updatedBy: { id: 'u-bob', name: 'Bob Miller', email: 'bob@acme.com' },
            updatedAt: '2026-12-09T11:00:00Z',
          },
        });
      }
      receivedForce = Boolean(body.force);
      return makeJsonResponse(200, {
        file: {
          id: 's1',
          scope: 'shared',
          name: 'manifold.cnc',
          source: body.source,
          version: 4,
          updatedAt: '2026-12-09T11:01:00Z',
        },
      });
    },
    locationObj: { protocol: 'https:', host: 'studio.acme.com' },
  });

  let caught = null;
  try {
    await client.updateFile('shared', 's1', {
      source: '// Alice local edit',
      expectedVersion: 2,
    });
  } catch (err) {
    caught = err;
  }
  assert.ok(caught instanceof TeamConflictError);
  assert.equal(caught.status, 409);
  assert.equal(caught.current.version, 3);
  assert.equal(caught.current.source, '// Bob latest edit');
  assert.equal(caught.current.updatedBy.name, 'Bob Miller');
  assert.equal(client.getCachedFileMeta('shared', 's1').version, 3);

  const forced = await client.updateFile('shared', 's1', {
    source: '// Alice forced overwrite',
    force: true,
  });
  assert.equal(receivedForce, true);
  assert.equal(forced.version, 4);
});

await runTest('401 on protected API emits auth-required and throws TeamAuthError', async () => {
  let authEvent = null;
  const client = new TeamWorkspaceClient({
    fetchImpl: async () => makeJsonResponse(401, { error: 'unauthorized' }),
    locationObj: { protocol: 'https:', host: 'studio.acme.com' },
  });
  client.on('auth-required', (ev) => {
    authEvent = ev;
  });
  await assert.rejects(() => client.listFiles(), TeamAuthError);
  assert.ok(authEvent);
  assert.equal(authEvent.reason, 'unauthorized');
});

await runTest('WebSocket real-time events, presence filtering, ping, and exponential backoff reconnect', async () => {
  MockWebSocket.instances = [];
  const scheduledTimeouts = [];
  const scheduledIntervals = [];
  let listFilesCalls = 0;

  const client = new TeamWorkspaceClient({
    fetchImpl: async (url) => {
      if (url === '/api/team/files') {
        listFilesCalls++;
        return makeJsonResponse(200, { personal: [], shared: [] });
      }
      return makeJsonResponse(404, {});
    },
    WebSocketImpl: MockWebSocket,
    locationObj: { protocol: 'https:', host: 'studio.acme.com' },
    setTimeoutImpl: (fn, ms) => {
      const handle = { fn, ms, cleared: false };
      scheduledTimeouts.push(handle);
      return handle;
    },
    clearTimeoutImpl: (handle) => {
      if (handle) handle.cleared = true;
    },
    setIntervalImpl: (fn, ms) => {
      const handle = { fn, ms, cleared: false };
      scheduledIntervals.push(handle);
      return handle;
    },
    clearIntervalImpl: (handle) => {
      if (handle) handle.cleared = true;
    },
  });
  client.user = { id: 'u-alice', name: 'Alice Chen', email: 'alice@acme.com' };

  const events = [];
  client.on('ws-state', (e) => events.push(['ws-state', e.state]));
  client.on('file.created', (e) => events.push(['file.created', e.scope, e.file.id]));
  client.on('file.updated', (e) => events.push(['file.updated', e.scope, e.file.id, e.source]));
  client.on('file.deleted', (e) => events.push(['file.deleted', e.scope, e.id]));
  client.on('presence.state', () => events.push(['presence.state']));

  client.sendPresenceOpen('shared-1');
  client.connectWs();
  assert.equal(MockWebSocket.instances.length, 1);
  const ws1 = MockWebSocket.instances[0];
  assert.equal(ws1.url, 'wss://studio.acme.com/api/team/ws');

  ws1._open();
  assert.equal(client.wsState, 'connected');
  // Re-announced open shared file on connect
  assert.deepEqual(ws1.sent[0], { type: 'presence.open', scope: 'shared', fileId: 'shared-1' });
  // 25s ping timer registered and fires `{ type: 'ping' }`
  assert.equal(scheduledIntervals.length, 1);
  assert.equal(scheduledIntervals[0].ms, 25000);
  scheduledIntervals[0].fn();
  assert.deepEqual(ws1.sent[1], { type: 'ping' });

  // Server events
  ws1._receive({ type: 'pong' });
  ws1._receive({
    type: 'file.created',
    scope: 'shared',
    file: { id: 'shared-1', scope: 'shared', name: 'part.cnc', version: 1 },
    by: { id: 'u-bob', name: 'Bob', email: 'bob@acme.com' },
  });
  assert.equal(client.files.shared.length, 1);

  ws1._receive({
    type: 'file.updated',
    scope: 'shared',
    file: { id: 'shared-1', scope: 'shared', name: 'part.cnc', version: 2 },
    source: '// updated by bob',
    by: { id: 'u-bob', name: 'Bob', email: 'bob@acme.com' },
  });
  assert.equal(client.getCachedFileMeta('shared', 'shared-1').version, 2);

  ws1._receive({
    type: 'presence.state',
    viewers: {
      'shared-1': [
        { id: 'u-alice', name: 'Alice Chen', email: 'alice@acme.com' },
        { id: 'u-bob', name: 'Bob Miller', email: 'bob@acme.com' },
      ],
    },
  });
  const others = client.getOtherViewers('shared-1');
  assert.equal(others.length, 1);
  assert.equal(others[0].name, 'Bob Miller');

  ws1._receive({
    type: 'file.deleted',
    scope: 'shared',
    id: 'shared-1',
    by: { id: 'u-bob', name: 'Bob', email: 'bob@acme.com' },
  });
  assert.equal(client.files.shared.length, 0);

  // Drop connection -> exponential backoff 1s -> 2s -> 4s -> 8s -> 15s cap
  ws1._drop();
  assert.equal(client.wsState, 'reconnecting');
  assert.equal(scheduledTimeouts.at(-1).ms, 1000);

  scheduledTimeouts.at(-1).fn();
  MockWebSocket.instances.at(-1)._drop();
  assert.equal(scheduledTimeouts.at(-1).ms, 2000);

  scheduledTimeouts.at(-1).fn();
  MockWebSocket.instances.at(-1)._drop();
  assert.equal(scheduledTimeouts.at(-1).ms, 4000);

  scheduledTimeouts.at(-1).fn();
  MockWebSocket.instances.at(-1)._drop();
  assert.equal(scheduledTimeouts.at(-1).ms, 8000);

  scheduledTimeouts.at(-1).fn();
  MockWebSocket.instances.at(-1)._drop();
  assert.equal(scheduledTimeouts.at(-1).ms, 15000);

  // Reconnect succeeds -> resets backoff & triggers GET /api/team/files resync!
  scheduledTimeouts.at(-1).fn();
  const wsFinal = MockWebSocket.instances.at(-1);
  wsFinal._open();
  assert.equal(client.wsState, 'connected');
  assert.equal(listFilesCalls, 1);

  client.disconnectWs();
  assert.equal(client.wsState, 'disconnected');

  assert.ok(events.some((e) => e[0] === 'file.created' && e[2] === 'shared-1'));
  assert.ok(events.some((e) => e[0] === 'file.updated' && e[3] === '// updated by bob'));
  assert.ok(events.some((e) => e[0] === 'file.deleted' && e[2] === 'shared-1'));
  assert.ok(events.some((e) => e[0] === 'presence.state'));
});

await runTest('Pure helpers: folder normalization, initials, relative time, WS URL, subfolder grouping', async () => {
  assert.equal(normalizeFolderPath('/Production//Brackets/../Rev2/'), 'Production/Brackets/Rev2');
  assert.equal(normalizeFolderPath('   /  '), '');

  assert.equal(getUserInitials({ name: 'Alice Chen' }), 'AC');
  assert.equal(getUserInitials({ name: 'Rajesh' }), 'RA');
  assert.equal(getUserInitials({ email: 'bob@acme.com' }), 'BO');

  const now = Date.parse('2026-12-09T12:00:00Z');
  assert.equal(formatTeamRelativeTime('2026-12-09T11:59:55Z', now), 'just now');
  assert.equal(formatTeamRelativeTime('2026-12-09T11:55:00Z', now), '5m ago');
  assert.equal(formatTeamRelativeTime('2026-12-09T09:00:00Z', now), '3h ago');

  assert.equal(buildWebSocketUrl('', { protocol: 'https:', host: 'cnc.corp.com' }), 'wss://cnc.corp.com/api/team/ws');
  assert.equal(buildWebSocketUrl('', { protocol: 'http:', host: 'localhost:8787' }), 'ws://localhost:8787/api/team/ws');
  assert.equal(buildWebSocketUrl('https://team.acme.io/'), 'wss://team.acme.io/api/team/ws');

  const grouped = groupFilesByFolder([
    { id: '1', folder: '', name: 'root.cnc' },
    { id: '2', folder: 'Turned', name: 'shaft.cnc' },
    { id: '3', folder: 'Brackets/Rev1', name: 'b1.cnc' },
    { id: '4', folder: 'Turned', name: 'sleeve.cnc' },
  ]);
  assert.equal(grouped.root.length, 1);
  assert.deepEqual(
    grouped.folders.map((g) => [g.path, g.files.length]),
    [
      ['Brackets/Rev1', 1],
      ['Turned', 2],
    ]
  );

  assert.equal(formatByteSize(512), '512 B');
  assert.equal(formatByteSize(2048), '2.0 KB');
  assert.equal(formatByteSize(1572864), '1.50 MB');
});

await runTest('Multi-tenant v2: config, signup/login, wrong-password 401 does not emit auth-required', async () => {
  const calls = [];
  let authRequiredEvents = 0;
  const client = new TeamWorkspaceClient({
    fetchImpl: async (url, init) => {
      const body = init.body ? JSON.parse(init.body) : null;
      calls.push({ method: init.method, url, body });
      if (url === '/api/team/config') {
        return makeJsonResponse(200, {
          enabled: true,
          mode: 'multi_tenant',
          provider: 'cloud',
          orgName: 'ClearNC Cloud',
          brandName: 'Design2Order',
          brandUrl: 'https://design2order.in',
          auth: { password: true, microsoft: false, signupEnabled: true },
          loginUrl: '/auth/login',
          logoutUrl: '/auth/logout',
          devAuth: false,
        });
      }
      if (url === '/auth/signup' && init.method === 'POST') {
        return makeJsonResponse(201, {
          user: { id: 'u-rajesh', name: 'Rajesh', email: 'rajesh@design2order.in' },
          teams: [{ id: 't-1', name: 'Design2Order Shop', slug: 'd2o-shop', role: 'member', memberCount: 3 }],
          joinedTeam: { id: 't-1', name: 'Design2Order Shop', slug: 'd2o-shop', role: 'member', memberCount: 3 },
        });
      }
      if (url === '/auth/login' && init.method === 'POST') {
        if (body.password === 'wrong') {
          return makeJsonResponse(401, { error: 'Invalid email or password' });
        }
        return makeJsonResponse(200, {
          user: { id: 'u-rajesh', name: 'Rajesh', email: 'rajesh@design2order.in' },
          teams: [{ id: 't-1', name: 'Design2Order Shop', slug: 'd2o-shop', role: 'owner', memberCount: 3 }],
        });
      }
      if (url === '/auth/logout' && init.method === 'POST') {
        return makeJsonResponse(200, { ok: true });
      }
      return makeJsonResponse(404, { error: 'not found' });
    },
    locationObj: { protocol: 'https:', host: 'clearnc.design2order.in' },
  });
  client.on('auth-required', () => {
    authRequiredEvents++;
  });

  const cfg = await client.probeConfig();
  assert.equal(cfg.enabled, true);
  assert.equal(cfg.mode, 'multi_tenant');
  assert.equal(client.isMultiTenant, true);
  assert.equal(cfg.brandName, 'Design2Order');
  assert.equal(cfg.brandUrl, 'https://design2order.in');
  assert.equal(cfg.auth.password, true);
  assert.equal(cfg.auth.microsoft, false);
  assert.equal(cfg.auth.signupEnabled, true);

  // Wrong password on login should reject without triggering auth-required
  await assert.rejects(
    () => client.login({ email: 'rajesh@design2order.in', password: 'wrong' }),
    /Invalid email or password/
  );
  assert.equal(authRequiredEvents, 0);

  // Signup with inviteToken joins team and activates it
  const signedUp = await client.signup({
    name: 'Rajesh',
    email: 'rajesh@design2order.in',
    password: 'supersecretpassword',
    inviteToken: 'inv-abc',
  });
  assert.equal(calls.at(-1).body.inviteToken, 'inv-abc');
  assert.equal(signedUp.user.id, 'u-rajesh');
  assert.equal(signedUp.joinedTeam.id, 't-1');
  assert.equal(client.activeTeamId, 't-1');
  assert.equal(client.teams.length, 1);

  await client.logout();
  assert.equal(client.user, null);
  assert.equal(client.teams.length, 0);
  assert.equal(client.activeTeamId, null);

  const loggedIn = await client.login({
    email: 'rajesh@design2order.in',
    password: 'supersecretpassword',
  });
  assert.equal(loggedIn.user.id, 'u-rajesh');
  assert.equal(client.activeTeamId, 't-1');
});

await runTest('Multi-tenant v2: teams, invites, members, team-scoped files & version history restore', async () => {
  const calls = [];
  const client = new TeamWorkspaceClient({
    fetchImpl: async (url, init) => {
      const body = init.body ? JSON.parse(init.body) : null;
      calls.push({ method: init.method, url, body });

      if (url === '/api/team/config') {
        return makeJsonResponse(200, { enabled: true, mode: 'multi_tenant', orgName: 'ClearNC Cloud' });
      }
      if (init.method === 'POST' && url === '/api/team/teams') {
        return makeJsonResponse(201, {
          team: { id: 't-alpha', name: body.name, slug: 'alpha', role: 'owner', memberCount: 1 },
        });
      }
      if (init.method === 'GET' && url === '/api/team/teams/t-alpha/members') {
        return makeJsonResponse(200, {
          team: { id: 't-alpha', name: 'Alpha Shop', role: 'owner', memberCount: 2 },
          members: [
            { id: 'u-1', name: 'Alice', email: 'alice@shop.com', role: 'owner' },
            { id: 'u-2', name: 'Bob', email: 'bob@shop.com', role: 'member' },
          ],
          invites: [],
        });
      }
      if (init.method === 'POST' && url === '/api/team/teams/t-alpha/invites') {
        return makeJsonResponse(201, {
          invite: {
            token: 'tok-99',
            url: 'https://clearnc.design2order.in/studio.html?invite=tok-99',
            email: body.email || null,
            role: body.role || 'member',
            expiresAt: '2026-12-20T00:00:00Z',
          },
        });
      }
      if (init.method === 'GET' && url === '/api/team/invites/tok-99') {
        return makeJsonResponse(200, {
          valid: true,
          teamId: 't-alpha',
          teamName: 'Alpha Shop',
          invitedBy: 'Alice',
          email: 'carol@shop.com',
        });
      }
      if (init.method === 'POST' && url === '/api/team/invites/tok-99/accept') {
        return makeJsonResponse(200, {
          team: { id: 't-beta', name: 'Beta Cell', slug: 'beta', role: 'member', memberCount: 4 },
        });
      }
      if (init.method === 'DELETE' && url === '/api/team/teams/t-alpha/invites/tok-99') {
        return makeJsonResponse(200, { ok: true });
      }
      if (init.method === 'DELETE' && url === '/api/team/teams/t-alpha/members/u-2') {
        return makeJsonResponse(200, { ok: true });
      }
      if (init.method === 'GET' && url === '/api/team/files?teamId=t-beta') {
        return makeJsonResponse(200, {
          teamId: 't-beta',
          personal: [{ id: 'p-1', scope: 'personal', name: 'draft.cnc', version: 1 }],
          shared: [{ id: 's-1', scope: 'shared', teamId: 't-beta', name: 'hub.cnc', version: 3 }],
        });
      }
      if (init.method === 'POST' && url === '/api/team/files') {
        return makeJsonResponse(201, {
          file: {
            id: 's-2',
            scope: body.scope,
            teamId: body.teamId,
            name: body.name,
            folder: body.folder,
            source: body.source,
            version: 1,
          },
        });
      }
      if (init.method === 'POST' && url === '/api/team/files/personal/p-1/move') {
        return makeJsonResponse(200, {
          file: {
            id: 'p-1',
            scope: body.targetScope,
            teamId: body.targetTeamId,
            name: 'draft.cnc',
            folder: body.targetFolder || '',
            version: 2,
          },
        });
      }
      if (init.method === 'POST' && url === '/api/team/files/shared/p-1/copy') {
        return makeJsonResponse(201, {
          file: {
            id: 'p-copy',
            scope: body.targetScope,
            name: 'draft.cnc',
            folder: '',
            version: 1,
          },
        });
      }
      if (init.method === 'GET' && url === '/api/team/files/shared/s-1/versions') {
        return makeJsonResponse(200, {
          versions: [
            { version: 1, name: 'hub.cnc', folder: '', note: 'Initial', updatedBy: { id: 'u-1', name: 'Alice' }, createdAt: '2026-12-09T09:00:00Z', sizeBytes: 120 },
            { version: 3, name: 'hub.cnc', folder: '', note: 'Added chamfer', updatedBy: { id: 'u-2', name: 'Bob' }, createdAt: '2026-12-09T10:00:00Z', sizeBytes: 240 },
            { version: 2, name: 'hub.cnc', folder: '', note: 'Roughing fix', updatedBy: { id: 'u-1', name: 'Alice' }, createdAt: '2026-12-09T09:30:00Z', sizeBytes: 180 },
          ],
        });
      }
      if (init.method === 'GET' && url === '/api/team/files/shared/s-1/versions/2') {
        return makeJsonResponse(200, {
          version: {
            version: 2,
            name: 'hub.cnc',
            folder: '',
            source: 'program "Hub v2" {}',
            note: 'Roughing fix',
            updatedBy: { id: 'u-1', name: 'Alice' },
            createdAt: '2026-12-09T09:30:00Z',
          },
        });
      }
      if (init.method === 'POST' && url === '/api/team/files/shared/s-1/versions/2/restore') {
        return makeJsonResponse(200, {
          file: {
            id: 's-1',
            scope: 'shared',
            teamId: 't-beta',
            name: 'hub.cnc',
            source: 'program "Hub v2" {}',
            version: 4,
          },
        });
      }
      return makeJsonResponse(404, { error: `unhandled ${init.method} ${url}` });
    },
    locationObj: { protocol: 'https:', host: 'clearnc.design2order.in' },
  });

  await client.probeConfig();
  client.user = { id: 'u-1', name: 'Alice', email: 'alice@shop.com' };

  const team = await client.createTeam('Alpha Shop');
  assert.equal(team.id, 't-alpha');
  assert.equal(client.activeTeamId, 't-alpha');

  const details = await client.getTeamMembers('t-alpha');
  assert.equal(details.members.length, 2);

  const inv = await client.createInvite('t-alpha', { email: 'carol@shop.com', role: 'member' });
  assert.equal(inv.token, 'tok-99');
  const invInfo = await client.getInviteInfo('tok-99');
  assert.equal(invInfo.valid, true);
  assert.equal(invInfo.teamName, 'Alpha Shop');

  await client.revokeInvite('t-alpha', 'tok-99');
  await client.removeTeamMember('t-alpha', 'u-2');

  const joined = await client.acceptInvite('tok-99');
  assert.equal(joined.id, 't-beta');
  assert.equal(client.activeTeamId, 't-beta');

  // Team-scoped files list, create, move, copy
  const listed = await client.listFiles();
  assert.equal(listed.teamId, 't-beta');
  assert.equal(listed.shared.length, 1);

  const created = await client.createFile({
    scope: 'shared',
    name: 'housing.cnc',
    source: 'program "Housing" {}',
  });
  assert.equal(calls.at(-1).body.teamId, 't-beta');
  assert.equal(created.teamId, 't-beta');

  await client.moveFile('personal', 'p-1', { targetScope: 'shared', targetFolder: 'Prod' });
  assert.equal(calls.at(-1).body.targetTeamId, 't-beta');
  assert.equal(client.files.shared.some((f) => f.id === 'p-1'), true);

  await client.copyFile('shared', 'p-1', { targetScope: 'personal' });
  assert.equal(client.files.personal.some((f) => f.id === 'p-copy'), true);

  // Version history list (sorted desc), get, restore
  const versions = await client.listFileVersions('shared', 's-1');
  assert.deepEqual(
    versions.map((v) => v.version),
    [3, 2, 1]
  );

  const v2 = await client.getFileVersion('shared', 's-1', 2);
  assert.equal(v2.source, 'program "Hub v2" {}');

  const restored = await client.restoreFileVersion('shared', 's-1', 2);
  assert.equal(restored.version, 4);
  assert.equal(client.getCachedFileMeta('shared', 's-1').version, 4);
});

await runTest('Multi-tenant v2 WebSocket: team.subscribe on connect/switch/reconnect & cross-team event filtering', async () => {
  MockWebSocket.instances = [];
  const scheduledTimeouts = [];
  const listUrls = [];

  const client = new TeamWorkspaceClient({
    fetchImpl: async (url) => {
      if (url === '/api/team/config') {
        return makeJsonResponse(200, { enabled: true, mode: 'multi_tenant', orgName: 'ClearNC Cloud' });
      }
      if (url.startsWith('/api/team/files')) {
        listUrls.push(url);
        return makeJsonResponse(200, { personal: [], shared: [], teamId: client.activeTeamId });
      }
      return makeJsonResponse(404, {});
    },
    WebSocketImpl: MockWebSocket,
    locationObj: { protocol: 'https:', host: 'clearnc.design2order.in' },
    setTimeoutImpl: (fn, ms) => {
      const h = { fn, ms, cleared: false };
      scheduledTimeouts.push(h);
      return h;
    },
    clearTimeoutImpl: (h) => {
      if (h) h.cleared = true;
    },
    setIntervalImpl: () => ({ cleared: false }),
    clearIntervalImpl: () => {},
  });

  await client.probeConfig();
  client.user = { id: 'u-alice', name: 'Alice' };
  client.teams = [
    { id: 't-1', name: 'Team One', slug: 't1', role: 'owner', memberCount: 2, createdAt: null },
    { id: 't-2', name: 'Team Two', slug: 't2', role: 'member', memberCount: 3, createdAt: null },
  ];
  client.activeTeamId = 't-1';

  client.sendPresenceOpen('shared-1');
  client.connectWs();
  const ws1 = MockWebSocket.instances[0];
  ws1._open();

  // First sends team.subscribe, then presence.open with teamId
  assert.deepEqual(ws1.sent[0], { type: 'team.subscribe', teamId: 't-1' });
  assert.deepEqual(ws1.sent[1], {
    type: 'presence.open',
    scope: 'shared',
    fileId: 'shared-1',
    teamId: 't-1',
  });

  // Cross-team event for t-2 must be ignored while activeTeamId is t-1
  ws1._receive({
    type: 'file.created',
    scope: 'shared',
    teamId: 't-2',
    file: { id: 'other-team-file', scope: 'shared', teamId: 't-2', name: 'secret.cnc', version: 1 },
  });
  assert.equal(client.files.shared.length, 0);

  // Event for active team t-1 is accepted
  ws1._receive({
    type: 'file.created',
    scope: 'shared',
    teamId: 't-1',
    file: { id: 'active-team-file', scope: 'shared', teamId: 't-1', name: 'part.cnc', version: 1 },
  });
  assert.equal(client.files.shared.length, 1);

  // Switching team sends team.subscribe immediately
  client.setActiveTeam('t-2');
  assert.deepEqual(ws1.sent.at(-1), { type: 'team.subscribe', teamId: 't-2' });

  // Reconnect re-sends team.subscribe for t-2 and re-fetches /api/team/files?teamId=t-2
  ws1._drop();
  scheduledTimeouts.at(-1).fn();
  const ws2 = MockWebSocket.instances.at(-1);
  ws2._open();
  assert.deepEqual(ws2.sent[0], { type: 'team.subscribe', teamId: 't-2' });
  assert.equal(listUrls.at(-1), '/api/team/files?teamId=t-2');

  client.disconnectWs();
});

await runTest('buildFolderTree: merges explicit empty folders + nested implicit file paths recursively', () => {
  const files = [
    { id: 'f1', folder: '', name: 'root.cnc' },
    { id: 'f2', folder: 'CustomerA/Brackets/Rev2', name: 'b2.cnc' },
    { id: 'f3', folder: 'CustomerA/Brackets/Rev1', name: 'b1.cnc' },
    { id: 'f4', folder: 'CustomerA', name: 'overview.cnc' },
  ];
  const explicitFolders = [
    { id: 'dir-1', scope: 'shared', path: 'EmptyFolder' },
    { id: 'dir-2', scope: 'shared', path: 'CustomerA/Fixtures/SubEmpty' },
  ];
  const tree = buildFolderTree(files, explicitFolders);

  assert.equal(tree.root.length, 1);
  assert.equal(tree.root[0].id, 'f1');
  assert.deepEqual(
    tree.folders.map((n) => [n.name, n.depth, n.totalFileCount]),
    [
      ['CustomerA', 0, 3],
      ['EmptyFolder', 0, 0],
    ]
  );

  const custA = tree.folders[0];
  assert.equal(custA.files.length, 1);
  assert.deepEqual(
    custA.children.map((c) => [c.name, c.path, c.depth, c.totalFileCount]),
    [
      ['Brackets', 'CustomerA/Brackets', 1, 2],
      ['Fixtures', 'CustomerA/Fixtures', 1, 0],
    ]
  );
  assert.deepEqual(
    custA.children[0].children.map((c) => [c.name, c.path, c.depth, c.totalFileCount]),
    [
      ['Rev1', 'CustomerA/Brackets/Rev1', 2, 1],
      ['Rev2', 'CustomerA/Brackets/Rev2', 2, 1],
    ]
  );
  assert.equal(custA.children[1].children[0].path, 'CustomerA/Fixtures/SubEmpty');
  assert.equal(custA.children[1].children[0].explicit, true);
  assert.ok(tree.allFolderPaths.includes('EmptyFolder'));
  assert.ok(tree.allFolderPaths.includes('CustomerA/Brackets/Rev2'));
});

await runTest('resolveTeamDropTarget: fixes drag-to-root, cross-scope drops & folder descendant guard', () => {
  // 1. Subfolder file dropped onto SAME scope root -> lands at '' (NEVER reuses drag.folder!)
  const toRoot = resolveTeamDropTarget({
    drag: { kind: 'file', scope: 'personal', id: 'p1', folder: 'Prototypes/Rev1' },
    targetScope: 'personal',
    dropFolderPath: null,
  });
  assert.equal(toRoot.valid, true);
  assert.equal(toRoot.targetScope, 'personal');
  assert.equal(toRoot.targetFolder, '');

  // 2. Subfolder file dropped onto OTHER scope root -> lands at '' in target scope
  const crossRoot = resolveTeamDropTarget({
    drag: { kind: 'file', scope: 'personal', id: 'p1', folder: 'Prototypes' },
    targetScope: 'shared',
    dropFolderPath: null,
    isMultiTenant: true,
    hasActiveTeam: true,
  });
  assert.equal(crossRoot.valid, true);
  assert.equal(crossRoot.targetScope, 'shared');
  assert.equal(crossRoot.targetFolder, '');

  // 3. Cross-scope drop directly onto a specific folder
  const crossFolder = resolveTeamDropTarget({
    drag: { kind: 'file', scope: 'personal', id: 'p1', folder: '' },
    targetScope: 'shared',
    dropFolderPath: 'Production/Brackets',
    isMultiTenant: true,
    hasActiveTeam: true,
  });
  assert.equal(crossFolder.valid, true);
  assert.equal(crossFolder.targetScope, 'shared');
  assert.equal(crossFolder.targetFolder, 'Production/Brackets');

  // 4. Same location is rejected cleanly
  const sameLoc = resolveTeamDropTarget({
    drag: { kind: 'file', scope: 'shared', id: 's1', folder: 'Production' },
    targetScope: 'shared',
    dropFolderPath: 'Production',
  });
  assert.equal(sameLoc.valid, false);
  assert.equal(sameLoc.reason, 'same_location');

  // 5. Shared drop blocked if multi-tenant and no active team
  const noTeam = resolveTeamDropTarget({
    drag: { kind: 'file', scope: 'personal', id: 'p1', folder: '' },
    targetScope: 'shared',
    dropFolderPath: null,
    isMultiTenant: true,
    hasActiveTeam: false,
  });
  assert.equal(noTeam.valid, false);
  assert.equal(noTeam.reason, 'no_active_team');

  // 6. Folder drag into another folder, to root, cross-scope, and descendant guard
  const folderIntoOther = resolveTeamDropTarget({
    drag: { kind: 'folder', scope: 'personal', path: 'Rev1' },
    targetScope: 'shared',
    dropFolderPath: 'Production',
  });
  assert.equal(folderIntoOther.valid, true);
  assert.equal(folderIntoOther.kind, 'folder');
  assert.equal(folderIntoOther.oldPath, 'Rev1');
  assert.equal(folderIntoOther.newPath, 'Production/Rev1');

  const folderToRoot = resolveTeamDropTarget({
    drag: { kind: 'folder', scope: 'shared', path: 'Production/Rev1' },
    targetScope: 'shared',
    dropFolderPath: null,
  });
  assert.equal(folderToRoot.valid, true);
  assert.equal(folderToRoot.newPath, 'Rev1');

  const folderIntoDescendant = resolveTeamDropTarget({
    drag: { kind: 'folder', scope: 'shared', path: 'Production' },
    targetScope: 'shared',
    dropFolderPath: 'Production/Sub',
  });
  assert.equal(folderIntoDescendant.valid, false);
  assert.equal(folderIntoDescendant.reason, 'descendant');
});

await runTest('computeLineDiff: produces accurate unified line-by-line diffs & stats', () => {
  const eq = computeLineDiff('a\nb\nc', 'a\nb\nc');
  assert.equal(eq.same, true);
  assert.equal(eq.added, 0);
  assert.equal(eq.removed, 0);
  assert.equal(eq.unchanged, 3);

  const oldSrc = [
    'program "Bracket" {',
    '  stock { width: 100mm, length: 60mm, height: 20mm }',
    '  pocket "Main" {',
    '    depth: 10mm',
    '    step_down: 2mm',
    '  }',
    '}',
  ].join('\n');
  const newSrc = [
    'program "Bracket" {',
    '  stock { width: 100mm, length: 60mm, height: 20mm }',
    '  pocket "Main" {',
    '    depth: 12mm',
    '    step_down: 1.5mm',
    '    finish_pass: 0.2mm',
    '  }',
    '}',
  ].join('\n');

  const diff = computeLineDiff(oldSrc, newSrc);
  assert.equal(diff.same, false);
  assert.equal(diff.removed, 2);
  assert.equal(diff.added, 3);
  assert.equal(diff.unchanged, 5);
  assert.ok(diff.lines.some((l) => l.type === 'remove' && l.oldLine === 4 && l.text.includes('depth: 10mm')));
  assert.ok(diff.lines.some((l) => l.type === 'add' && l.newLine === 4 && l.text.includes('depth: 12mm')));
  assert.ok(diff.lines.some((l) => l.type === 'add' && l.newLine === 6 && l.text.includes('finish_pass: 0.2mm')));
});

await runTest('decideRemoteFileUpdateAction: live-applies when clean, flags conflict when dirty or saving', () => {
  const active = { scope: 'shared', id: 's1', version: 2 };
  assert.equal(
    decideRemoteFileUpdateAction({ activeFile: active, incomingFile: { scope: 'shared', id: 's2', version: 3 }, isDirty: false, isSaving: false }),
    'ignore'
  );
  assert.equal(
    decideRemoteFileUpdateAction({ activeFile: active, incomingFile: { scope: 'shared', id: 's1', version: 2 }, isDirty: false, isSaving: false }),
    'ignore'
  );
  assert.equal(
    decideRemoteFileUpdateAction({ activeFile: active, incomingFile: { scope: 'shared', id: 's1', version: 3 }, isDirty: false, isSaving: false }),
    'apply_live'
  );
  assert.equal(
    decideRemoteFileUpdateAction({ activeFile: active, incomingFile: { scope: 'shared', id: 's1', version: 3 }, isDirty: true, isSaving: false }),
    'conflict'
  );
  assert.equal(
    decideRemoteFileUpdateAction({ activeFile: active, incomingFile: { scope: 'shared', id: 's1', version: 3 }, isDirty: false, isSaving: true }),
    'conflict'
  );
});

await runTest('WebSocket resilience: pong watchdog, fallback HTTP polling, visibilitychange & online resync', async () => {
  MockWebSocket.instances = [];
  const intervals = [];
  const timeouts = [];
  const docListeners = new Map();
  const winListeners = new Map();
  let nowMs = 100000;
  let listCalls = 0;

  const mockDoc = {
    visibilityState: 'visible',
    addEventListener(type, fn) {
      docListeners.set(type, fn);
    },
    removeEventListener(type) {
      docListeners.delete(type);
    },
  };
  const mockWin = {
    location: { protocol: 'https:', host: 'clearnc.design2order.in' },
    addEventListener(type, fn) {
      winListeners.set(type, fn);
    },
    removeEventListener(type) {
      winListeners.delete(type);
    },
  };

  const client = new TeamWorkspaceClient({
    fetchImpl: async (url) => {
      if (url.startsWith('/api/team/files')) {
        listCalls++;
        return makeJsonResponse(200, { personal: [], shared: [], folders: [] });
      }
      return makeJsonResponse(404, {});
    },
    WebSocketImpl: MockWebSocket,
    windowObj: mockWin,
    documentObj: mockDoc,
    nowImpl: () => nowMs,
    pingIntervalMs: 10000,
    fallbackPollIntervalMs: 12000,
    setTimeoutImpl: (fn, ms) => {
      const h = { fn, ms, cleared: false };
      timeouts.push(h);
      return h;
    },
    clearTimeoutImpl: (h) => {
      if (h) h.cleared = true;
    },
    setIntervalImpl: (fn, ms) => {
      const h = { fn, ms, cleared: false };
      intervals.push(h);
      return h;
    },
    clearIntervalImpl: (h) => {
      if (h) h.cleared = true;
    },
  });
  client.user = { id: 'u-alice', name: 'Alice' };

  client.connectWs();
  const ws1 = MockWebSocket.instances[0];
  ws1._open();
  assert.equal(client.wsState, 'connected');
  const pingInterval = intervals[0];
  assert.equal(pingInterval.ms, 10000);

  // Within 2x ping interval -> sends ping normally
  nowMs += 10000;
  pingInterval.fn();
  assert.deepEqual(ws1.sent.at(-1), { type: 'ping' });
  assert.equal(client.wsState, 'connected');

  // Advance beyond 2x ping interval (no pong received) -> pong watchdog force-closes & schedules reconnect + starts fallback poll
  nowMs += 25000;
  pingInterval.fn();
  assert.equal(ws1.readyState, 3);
  assert.equal(client.wsState, 'reconnecting');

  // Fallback HTTP poll timer (12000ms) should now be active
  const pollInterval = intervals.find((h) => h.ms === 12000 && !h.cleared);
  assert.ok(pollInterval, 'Fallback 12s HTTP polling must start while WS is disconnected');
  pollInterval.fn();
  await new Promise((r) => setTimeout(r, 0));
  assert.equal(listCalls, 1);

  // visibilitychange returning to 'visible' triggers immediate refreshFiles() + WS reconnect
  mockDoc.visibilityState = 'visible';
  docListeners.get('visibilitychange')();
  await new Promise((r) => setTimeout(r, 0));
  assert.ok(listCalls >= 2, 'visibilitychange must trigger immediate resync');
  assert.equal(MockWebSocket.instances.length, 2, 'visibilitychange must reconnect WS immediately');

  // Opening the new socket stops fallback polling cleanly
  const ws2 = MockWebSocket.instances[1];
  ws2._open();
  await new Promise((r) => setTimeout(r, 0));
  assert.equal(client.wsState, 'connected');
  assert.equal(pollInterval.cleared, true, 'Fallback polling must stop immediately when WS connects');

  // Drop & trigger window 'online' event -> immediate resync & reconnect
  ws2._drop();
  const callsBeforeOnline = listCalls;
  winListeners.get('online')();
  await new Promise((r) => setTimeout(r, 0));
  assert.ok(listCalls > callsBeforeOnline, 'online event must trigger immediate resync');
  assert.equal(MockWebSocket.instances.length, 3, 'online event must reconnect WS immediately');

  client.disconnectWs();
});

await runTest('WS events & REST APIs: folders, trash, edit locks (423), presence.editing, RBAC role & cribs', async () => {
  MockWebSocket.instances = [];
  const calls = [];
  const client = new TeamWorkspaceClient({
    fetchImpl: async (url, init) => {
      const body = init.body ? JSON.parse(init.body) : null;
      calls.push({ method: init.method, url, body });

      if (url === '/api/team/config') {
        return makeJsonResponse(200, { enabled: true, mode: 'multi_tenant', orgName: 'ClearNC Cloud' });
      }
      if (init.method === 'GET' && url.startsWith('/api/team/files')) {
        return makeJsonResponse(200, {
          teamId: 't-1',
          personal: [],
          shared: [
            { id: 's1', scope: 'shared', teamId: 't-1', folder: 'Prod', name: 'housing.cnc', version: 2 },
          ],
          folders: [
            { id: 'd1', scope: 'shared', teamId: 't-1', path: 'Prod' },
            { id: 'd2', scope: 'personal', path: 'Scratch' },
          ],
        });
      }
      if (init.method === 'POST' && url === '/api/team/folders') {
        return makeJsonResponse(201, {
          folder: { id: 'd3', scope: body.scope, teamId: body.teamId || null, path: body.path },
        });
      }
      if (init.method === 'POST' && url === '/api/team/folders/rename') {
        return makeJsonResponse(200, { ok: true, movedFileCount: 1, files: [] });
      }
      if (init.method === 'DELETE' && url === '/api/team/folders') {
        return makeJsonResponse(200, { ok: true, path: body.path, mode: body.mode, affectedFileIds: [] });
      }
      if (init.method === 'GET' && url.startsWith('/api/team/trash')) {
        return makeJsonResponse(200, {
          teamId: 't-1',
          personal: [],
          shared: [
            {
              id: 's-old',
              scope: 'shared',
              teamId: 't-1',
              folder: 'Archive',
              name: 'old.cnc',
              version: 4,
              deletedAt: '2026-12-12T10:00:00Z',
              deletedByName: 'Bob',
            },
          ],
        });
      }
      if (init.method === 'POST' && url === '/api/team/trash/shared/s-old/restore') {
        return makeJsonResponse(200, {
          file: { id: 's-old', scope: 'shared', teamId: 't-1', folder: 'Archive', name: 'old.cnc', version: 4 },
        });
      }
      if (init.method === 'DELETE' && url === '/api/team/trash/shared/s-old') {
        return makeJsonResponse(200, { ok: true, permanent: true });
      }
      if (init.method === 'POST' && url === '/api/team/files/shared/s1/lock') {
        return makeJsonResponse(200, {
          file: {
            id: 's1',
            scope: 'shared',
            teamId: 't-1',
            folder: 'Prod',
            name: 'housing.cnc',
            version: 2,
            lockedBy: 'u-alice',
            lockedByName: 'Alice',
            lockedAt: '2026-12-12T12:00:00Z',
          },
        });
      }
      if (init.method === 'PUT' && url === '/api/team/files/shared/s1') {
        return makeJsonResponse(423, {
          error: 'file_locked',
          lockedBy: 'u-bob',
          lockedByName: 'Bob Miller',
          lockedAt: '2026-12-12T12:05:00Z',
        });
      }
      if (init.method === 'POST' && url === '/api/team/files/shared/s1/unlock') {
        return makeJsonResponse(200, {
          file: {
            id: 's1',
            scope: 'shared',
            teamId: 't-1',
            folder: 'Prod',
            name: 'housing.cnc',
            version: 2,
            lockedBy: null,
            lockedByName: null,
            lockedAt: null,
          },
        });
      }
      if (init.method === 'PATCH' && url === '/api/team/teams/t-1/members/u-bob/role') {
        return makeJsonResponse(200, {
          ok: true,
          teamId: 't-1',
          member: { id: 'u-bob', name: 'Bob', email: 'bob@shop.com', role: body.role },
        });
      }
      if (init.method === 'PUT' && url === '/api/team/cribs') {
        return makeJsonResponse(200, { teamId: 't-1', crib: body.crib, updatedByName: 'Alice' });
      }
      return makeJsonResponse(404, {});
    },
    WebSocketImpl: MockWebSocket,
    locationObj: { protocol: 'https:', host: 'clearnc.design2order.in' },
    setIntervalImpl: () => ({ cleared: false }),
    clearIntervalImpl: () => {},
  });

  await client.probeConfig();
  client.user = { id: 'u-alice', name: 'Alice', email: 'alice@shop.com' };
  client.teams = [{ id: 't-1', name: 'Shop A', slug: 'shop-a', role: 'owner', memberCount: 2, createdAt: null }];
  client.activeTeamId = 't-1';

  const listed = await client.listFiles();
  assert.equal(listed.folders.shared.length, 1);
  assert.equal(listed.folders.personal.length, 1);

  await client.createFolder({ scope: 'shared', path: 'Prod/Rev2' });
  assert.ok(client.folders.shared.some((f) => f.path === 'Prod/Rev2'));

  await client.renameFolder({ scope: 'shared', oldPath: 'Prod/Rev2', newPath: 'Prod/Rev3' });
  await client.deleteFolder({ scope: 'shared', path: 'Prod/Rev3', mode: 'move_to_parent' });

  const trash = await client.listTrash();
  assert.equal(trash.all.length, 1);
  assert.equal(trash.all[0].deletedByName, 'Bob');
  const restored = await client.restoreTrashedFile('shared', 's-old');
  assert.equal(restored.id, 's-old');
  assert.ok(client.files.shared.some((f) => f.id === 's-old'));
  await client.purgeTrashedFile('shared', 's-old');

  const lockRes = await client.lockFile('s1');
  assert.equal(lockRes.file.lockedBy, 'u-alice');
  await assert.rejects(
    () => client.updateFile('shared', 's1', { source: 'x', expectedVersion: 2 }),
    (err) => err instanceof TeamLockedError && err.status === 423 && err.lockedByName === 'Bob Miller'
  );
  const unlockRes = await client.unlockFile('s1', { force: true });
  assert.equal(unlockRes.file.lockedBy, null);

  const roleRes = await client.updateMemberRole('t-1', 'u-bob', 'viewer');
  assert.equal(roleRes.member.role, 'viewer');

  const cribRes = await client.saveTeamCrib('t-1', { tools: [{ id: 'T1' }] });
  assert.deepEqual(cribRes.crib, { tools: [{ id: 'T1' }] });

  // WebSocket live event handling for folder.*, file.lock, presence.editing, crib.updated, file.updated(content)
  const received = [];
  client.on('folder.created', (e) => received.push(['folder.created', e.folder.path]));
  client.on('folder.updated', (e) => received.push(['folder.updated', e.oldPath, e.newPath]));
  client.on('folder.deleted', (e) => received.push(['folder.deleted', e.path]));
  client.on('file.lock', (e) => received.push(['file.lock', e.fileId, e.lockedBy]));
  client.on('crib.updated', (e) => received.push(['crib.updated', e.teamId]));
  client.on('file.updated', (e) => received.push(['file.updated', e.file.id, e.source]));

  client.connectWs();
  const ws = MockWebSocket.instances[0];
  ws._open();

  client.sendPresenceEditing('s1', { editing: true, line: 42 });
  assert.deepEqual(ws.sent.at(-1), {
    type: 'presence.editing',
    scope: 'shared',
    fileId: 's1',
    editing: true,
    line: 42,
    teamId: 't-1',
  });

  ws._receive({
    type: 'presence.state',
    teamId: 't-1',
    viewers: {
      s1: [
        { id: 'u-alice', name: 'Alice', editing: false, line: null },
        { id: 'u-bob', name: 'Bob Miller', editing: true, line: 17 },
      ],
    },
  });
  const others = client.getOtherViewers('s1');
  assert.equal(others.length, 1);
  assert.equal(others[0].editing, true);
  assert.equal(others[0].line, 17);

  ws._receive({
    type: 'folder.created',
    scope: 'shared',
    teamId: 't-1',
    folder: { id: 'd9', scope: 'shared', teamId: 't-1', path: 'Jobs/2026' },
  });
  assert.ok(client.folders.shared.some((f) => f.path === 'Jobs/2026'));

  ws._receive({
    type: 'folder.updated',
    scope: 'shared',
    targetScope: 'shared',
    teamId: 't-1',
    oldPath: 'Prod',
    newPath: 'ShopFloor',
  });
  assert.equal(client.getCachedFileMeta('shared', 's1').folder, 'ShopFloor');

  ws._receive({
    type: 'folder.deleted',
    scope: 'shared',
    teamId: 't-1',
    path: 'ShopFloor',
    parentPath: '',
    mode: 'move_to_parent',
  });
  assert.equal(client.getCachedFileMeta('shared', 's1').folder, '');

  ws._receive({
    type: 'file.lock',
    scope: 'shared',
    teamId: 't-1',
    fileId: 's1',
    lockedBy: 'u-bob',
    lockedByName: 'Bob Miller',
    lockedAt: '2026-12-12T12:10:00Z',
  });
  assert.equal(client.getCachedFileMeta('shared', 's1').lockedBy, 'u-bob');

  ws._receive({
    type: 'file.updated',
    scope: 'shared',
    teamId: 't-1',
    file: { id: 's1', scope: 'shared', teamId: 't-1', name: 'housing.cnc', version: 3 },
    content: '// live inline content payload',
  });

  ws._receive({
    type: 'crib.updated',
    teamId: 't-1',
    crib: { tools: [{ id: 'T2' }] },
  });

  assert.ok(received.some((r) => r[0] === 'folder.created' && r[1] === 'Jobs/2026'));
  assert.ok(received.some((r) => r[0] === 'folder.updated' && r[1] === 'Prod' && r[2] === 'ShopFloor'));
  assert.ok(received.some((r) => r[0] === 'folder.deleted' && r[1] === 'ShopFloor'));
  assert.ok(received.some((r) => r[0] === 'file.lock' && r[1] === 's1' && r[2] === 'u-bob'));
  assert.ok(received.some((r) => r[0] === 'file.updated' && r[1] === 's1' && r[2] === '// live inline content payload'));
  assert.ok(received.some((r) => r[0] === 'crib.updated' && r[1] === 't-1'));

  client.disconnectWs();
});

console.log(`\nTeam Workspace Client tests: ${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
