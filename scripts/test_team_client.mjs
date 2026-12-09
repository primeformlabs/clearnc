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
  TeamAuthError,
  normalizeFolderPath,
  getUserInitials,
  formatTeamRelativeTime,
  buildWebSocketUrl,
  groupFilesByFolder,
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
});

console.log(`\nTeam Workspace Client tests: ${passed} passed, ${failed} failed`);
if (failed > 0) process.exit(1);
