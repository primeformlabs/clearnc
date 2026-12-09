/**
 * ClearNC Studio Team Workspace Client & Real-Time Sync Engine
 *
 * Pure zero-dependency ES module implementing ClearNC Team Workspace API v1:
 *  - Startup probe (`GET /api/team/config` with fast timeout & silent fallback)
 *  - Microsoft Entra ID / devAuth session status & sign-out (`/api/team/me`, `/auth/logout`)
 *  - Personal & Shared folder CRUD, atomic Move, Copy, and optimistic-concurrency `409 Conflict`
 *  - Real-time WebSocket live sync (`/api/team/ws`) with presence tracking, 25s ping,
 *    and exponential backoff auto-reconnect (1s -> 2s -> 4s -> max 15s) + full file re-sync.
 *
 * When `/api/team/config` is absent or returns `enabled !== true`, Studio remains in
 * 100% identical offline local-browser mode with zero extra network traffic or console errors.
 */

const DEFAULT_PROBE_TIMEOUT_MS = 2500;
const DEFAULT_PING_INTERVAL_MS = 25000;
const DEFAULT_RECONNECT_BASE_MS = 1000;
const DEFAULT_RECONNECT_MAX_MS = 15000;

export class TeamConflictError extends Error {
  /**
   * @param {object|null} current - Latest server FileFull object
   * @param {string} [message]
   */
  constructor(current = null, message = 'File was modified by another user') {
    super(message);
    this.name = 'TeamConflictError';
    this.code = 'conflict';
    this.status = 409;
    this.current = current;
  }
}

export class TeamAuthError extends Error {
  constructor(message = 'Authentication required') {
    super(message);
    this.name = 'TeamAuthError';
    this.code = 'unauthorized';
    this.status = 401;
  }
}

/**
 * Normalize a workspace scope string to `'personal'` or `'shared'`.
 * @param {string} scope
 * @returns {'personal'|'shared'}
 */
export function normalizeScope(scope) {
  return String(scope || '').toLowerCase() === 'shared' ? 'shared' : 'personal';
}

/**
 * Sanitize an optional subfolder path (strip leading/trailing slashes, reject `..`, collapse slashes).
 * @param {string} folder
 * @returns {string}
 */
export function normalizeFolderPath(folder) {
  const raw = String(folder || '').trim().replace(/\\/g, '/');
  if (!raw) return '';
  const parts = raw
    .split('/')
    .map((p) => p.trim())
    .filter((p) => p && p !== '.' && p !== '..');
  return parts.join('/');
}

/**
 * Normalize a user descriptor from API or WebSocket payloads.
 * @param {any} raw
 * @returns {{ id: string, email: string, name: string } | null}
 */
export function normalizeUser(raw) {
  if (!raw || typeof raw !== 'object') return null;
  const id = String(raw.id || raw.oid || raw.sub || '').trim();
  const email = String(raw.email || raw.preferred_username || '').trim();
  const name = String(raw.name || email || id || 'Teammate').trim();
  if (!id && !email && !name) return null;
  return { id, email, name };
}

/**
 * Normalize a FileMeta or FileFull object returned by the Team Workspace backend.
 * Accepts both camelCase and snake_case field names defensively.
 * @param {any} raw
 * @returns {object|null}
 */
export function normalizeFileRecord(raw) {
  if (!raw || typeof raw !== 'object') return null;
  const id = String(raw.id || '').trim();
  if (!id) return null;
  const scope = normalizeScope(raw.scope);
  const versionNum = Number(raw.version);
  const record = {
    id,
    scope,
    ownerId: raw.ownerId ?? raw.owner_id ?? null,
    folder: normalizeFolderPath(raw.folder ?? ''),
    name: String(raw.name || 'untitled.cnc').trim(),
    flavor: raw.flavor || 'mill_3axis',
    material: raw.material ?? null,
    version: Number.isFinite(versionNum) && versionNum >= 1 ? versionNum : 1,
    createdBy: normalizeUser(raw.createdBy ?? raw.created_by),
    updatedBy: normalizeUser(raw.updatedBy ?? raw.updated_by),
    createdAt: raw.createdAt ?? raw.created_at ?? null,
    updatedAt: raw.updatedAt ?? raw.updated_at ?? null,
  };
  if (typeof raw.source === 'string') {
    record.source = raw.source;
  }
  return record;
}

/**
 * Compute crisp 1-2 character initials for a user avatar chip.
 * @param {{ name?: string, email?: string } | null} user
 * @returns {string}
 */
export function getUserInitials(user) {
  const name = String(user?.name || '').trim();
  if (name) {
    const tokens = name.split(/[\s._-]+/).filter(Boolean);
    if (tokens.length >= 2) {
      return (tokens[0][0] + tokens[tokens.length - 1][0]).toUpperCase();
    }
    return name.slice(0, 2).toUpperCase();
  }
  const email = String(user?.email || '').trim();
  if (email) return email.slice(0, 2).toUpperCase();
  return 'TM';
}

/**
 * Format an ISO-8601 timestamp or epoch millisecond number as compact relative time.
 * @param {string|number|Date|null|undefined} ts
 * @param {number} [nowMs=Date.now()]
 * @returns {string}
 */
export function formatTeamRelativeTime(ts, nowMs = Date.now()) {
  if (ts === null || ts === undefined || ts === '') return '';
  let ms;
  if (typeof ts === 'number') {
    ms = ts;
  } else if (ts instanceof Date) {
    ms = ts.getTime();
  } else {
    const parsed = Date.parse(String(ts));
    ms = Number.isFinite(parsed) ? parsed : Number(ts);
  }
  if (!Number.isFinite(ms)) return '';
  const diffSec = Math.max(0, Math.round((nowMs - ms) / 1000));
  if (diffSec < 15) return 'just now';
  if (diffSec < 60) return `${diffSec}s ago`;
  const m = Math.floor(diffSec / 60);
  if (m < 60) return `${m}m ago`;
  const h = Math.floor(m / 60);
  if (h < 24) return `${h}h ago`;
  const d = Math.floor(h / 24);
  if (d < 30) return `${d}d ago`;
  return new Date(ms).toLocaleDateString();
}

/**
 * Build the WebSocket endpoint URL (`wss://<host>/api/team/ws` or `ws://` on HTTP).
 * @param {string} [apiBase='']
 * @param {{ protocol?: string, host?: string, origin?: string } | null} [locationObj]
 * @returns {string}
 */
export function buildWebSocketUrl(apiBase = '', locationObj = null) {
  const base = String(apiBase || '').trim().replace(/\/+$/, '');
  if (/^https?:\/\//i.test(base)) {
    return `${base.replace(/^http/i, 'ws')}/api/team/ws`;
  }
  const loc = locationObj || (typeof window !== 'undefined' ? window.location : null);
  const proto = loc?.protocol === 'https:' ? 'wss:' : 'ws:';
  const host = loc?.host || 'localhost';
  return `${proto}//${host}${base}/api/team/ws`;
}

/**
 * Group a list of team files into root files (`folder === ''`) and sorted subfolder buckets.
 * Preserves each bucket's existing sort order (newest updated first).
 * @param {Array<object>} files
 * @returns {{ root: Array<object>, folders: Array<{ path: string, files: Array<object> }> }}
 */
export function groupFilesByFolder(files = []) {
  const root = [];
  const folderMap = new Map();
  for (const f of files || []) {
    if (!f) continue;
    const folder = normalizeFolderPath(f.folder || '');
    if (!folder) {
      root.push(f);
    } else {
      if (!folderMap.has(folder)) folderMap.set(folder, []);
      folderMap.get(folder).push(f);
    }
  }
  const folders = Array.from(folderMap.entries())
    .sort((a, b) => a[0].localeCompare(b[0]))
    .map(([path, items]) => ({ path, files: items }));
  return { root, folders };
}

function sortFilesDesc(list) {
  return list.slice().sort((a, b) => {
    const ta = Date.parse(a?.updatedAt || '') || Number(a?.updatedAt) || 0;
    const tb = Date.parse(b?.updatedAt || '') || Number(b?.updatedAt) || 0;
    if (tb !== ta) return tb - ta;
    return String(a?.name || '').localeCompare(String(b?.name || ''));
  });
}

function upsertFileInList(list, file) {
  const clean = { ...file };
  delete clean.source; // keep file index lightweight
  const next = list.filter((item) => item.id !== clean.id);
  next.unshift(clean);
  return sortFilesDesc(next);
}

export class TeamWorkspaceClient {
  /**
   * @param {object} [options]
   * @param {string} [options.apiBase='']
   * @param {typeof fetch} [options.fetchImpl]
   * @param {typeof WebSocket} [options.WebSocketImpl]
   * @param {Location|{ protocol: string, host: string }} [options.locationObj]
   * @param {number} [options.probeTimeoutMs=2500]
   * @param {number} [options.pingIntervalMs=25000]
   * @param {number} [options.reconnectBaseMs=1000]
   * @param {number} [options.reconnectMaxMs=15000]
   * @param {typeof setTimeout} [options.setTimeoutImpl]
   * @param {typeof clearTimeout} [options.clearTimeoutImpl]
   * @param {typeof setInterval} [options.setIntervalImpl]
   * @param {typeof clearInterval} [options.clearIntervalImpl]
   */
  constructor({
    apiBase = '',
    fetchImpl = null,
    WebSocketImpl = null,
    locationObj = null,
    probeTimeoutMs = DEFAULT_PROBE_TIMEOUT_MS,
    pingIntervalMs = DEFAULT_PING_INTERVAL_MS,
    reconnectBaseMs = DEFAULT_RECONNECT_BASE_MS,
    reconnectMaxMs = DEFAULT_RECONNECT_MAX_MS,
    setTimeoutImpl = null,
    clearTimeoutImpl = null,
    setIntervalImpl = null,
    clearIntervalImpl = null,
  } = {}) {
    this._apiBase = String(apiBase || '').replace(/\/+$/, '');
    this._fetch = fetchImpl || (typeof fetch === 'function' ? fetch.bind(globalThis) : null);
    this._WebSocket = WebSocketImpl || (typeof WebSocket === 'function' ? WebSocket : null);
    this._location = locationObj || (typeof window !== 'undefined' ? window.location : null);

    this._probeTimeoutMs = probeTimeoutMs;
    this._pingIntervalMs = pingIntervalMs;
    this._reconnectBaseMs = reconnectBaseMs;
    this._reconnectMaxMs = reconnectMaxMs;

    this._setTimeout = setTimeoutImpl || globalThis.setTimeout.bind(globalThis);
    this._clearTimeout = clearTimeoutImpl || globalThis.clearTimeout.bind(globalThis);
    this._setInterval = setIntervalImpl || globalThis.setInterval.bind(globalThis);
    this._clearInterval = clearIntervalImpl || globalThis.clearInterval.bind(globalThis);

    this.config = { enabled: false };
    this.user = null;
    this.orgName = '';
    this.files = { personal: [], shared: [] };
    this.viewers = {};
    this.wsState = 'disconnected'; // 'disconnected' | 'connecting' | 'connected' | 'reconnecting'

    this._ws = null;
    this._wsEverConnected = false;
    this._manualClose = false;
    this._reconnectAttempt = 0;
    this._reconnectTimer = null;
    this._pingTimer = null;
    this._openPresenceFileId = null;
    this._lastPongAt = 0;
    this._listeners = new Map();
  }

  get enabled() {
    return Boolean(this.config?.enabled);
  }

  get isAuthenticated() {
    return Boolean(this.user?.id);
  }

  /**
   * Subscribe to client events. Returns an unsubscribe callback.
   * Events: 'ws-state', 'auth-required', 'files-synced', 'file.created',
   *         'file.updated', 'file.deleted', 'presence.state'
   */
  on(eventName, handler) {
    if (!this._listeners.has(eventName)) {
      this._listeners.set(eventName, new Set());
    }
    this._listeners.get(eventName).add(handler);
    return () => this.off(eventName, handler);
  }

  off(eventName, handler) {
    this._listeners.get(eventName)?.delete(handler);
  }

  _emit(eventName, detail) {
    const handlers = this._listeners.get(eventName);
    if (!handlers || handlers.size === 0) return;
    for (const fn of Array.from(handlers)) {
      try {
        fn(detail);
      } catch (_err) {
        /* isolate subscriber errors */
      }
    }
  }

  _url(path) {
    return `${this._apiBase}${path}`;
  }

  /**
   * Probe `GET /api/team/config` with a fast 2.5s timeout.
   * Silently swallows 404, network errors, timeouts, and non-JSON responses so
   * public offline Studio never logs errors or alters behavior.
   * @returns {Promise<{ enabled: boolean, provider?: string, orgName?: string, loginUrl?: string, logoutUrl?: string, devAuth?: boolean }>}
   */
  async probeConfig() {
    const disabled = { enabled: false };
    if (!this._fetch) {
      this.config = disabled;
      return this.config;
    }
    // Skip probe on file:// pages without explicit apiBase
    if (!this._apiBase && this._location?.protocol === 'file:') {
      this.config = disabled;
      return this.config;
    }

    const controller = typeof AbortController === 'function' ? new AbortController() : null;
    const timer = this._setTimeout(() => {
      try {
        controller?.abort();
      } catch (_e) { /* ignore */ }
    }, this._probeTimeoutMs);

    try {
      const res = await this._fetch(this._url('/api/team/config'), {
        method: 'GET',
        credentials: 'same-origin',
        headers: { Accept: 'application/json' },
        ...(controller ? { signal: controller.signal } : {}),
      });
      if (!res || !res.ok) {
        this.config = disabled;
        return this.config;
      }
      const ct = String(res.headers?.get?.('content-type') || '').toLowerCase();
      if (ct && !ct.includes('json')) {
        this.config = disabled;
        return this.config;
      }
      const data = await res.json().catch(() => null);
      if (!data || data.enabled !== true) {
        this.config = disabled;
        return this.config;
      }
      this.config = {
        enabled: true,
        provider: String(data.provider || 'microsoft'),
        orgName: String(data.orgName || 'Team Workspace'),
        loginUrl: String(data.loginUrl || '/auth/login'),
        logoutUrl: String(data.logoutUrl || '/auth/logout'),
        devAuth: Boolean(data.devAuth),
      };
      this.orgName = this.config.orgName;
      return this.config;
    } catch (_err) {
      this.config = disabled;
      return this.config;
    } finally {
      this._clearTimeout(timer);
    }
  }

  async _requestJson(path, { method = 'GET', body = undefined, allow401 = false } = {}) {
    if (!this._fetch) {
      throw new Error('fetch is unavailable');
    }
    const headers = { Accept: 'application/json' };
    const init = {
      method,
      credentials: 'same-origin',
      headers,
    };
    if (body !== undefined) {
      headers['Content-Type'] = 'application/json';
      init.body = JSON.stringify(body);
    }
    const res = await this._fetch(this._url(path), init);
    const data = await res.json().catch(() => null);

    if (res.status === 401) {
      this.user = null;
      if (!allow401) {
        this._emit('auth-required', { reason: 'unauthorized', path });
        throw new TeamAuthError(data?.error || 'Session expired. Please sign in again.');
      }
      return { status: 401, ok: false, data };
    }

    if (res.status === 409) {
      const current = data?.current ? normalizeFileRecord(data.current) : null;
      throw new TeamConflictError(current, data?.message || 'Version conflict');
    }

    if (!res.ok) {
      const err = new Error(data?.error || data?.message || `HTTP ${res.status}`);
      err.status = res.status;
      err.data = data;
      throw err;
    }

    return { status: res.status, ok: true, data };
  }

  /**
   * Fetch currently signed-in user (`GET /api/team/me`).
   * Returns `null` on `401` (not signed in).
   */
  async getMe() {
    const res = await this._requestJson('/api/team/me', { method: 'GET', allow401: true });
    if (res.status === 401 || !res.data?.user) {
      this.user = null;
      return null;
    }
    this.user = normalizeUser(res.data.user);
    if (res.data.orgName) {
      this.orgName = String(res.data.orgName);
    }
    return {
      user: this.user,
      orgName: this.orgName || this.config?.orgName || 'Team Workspace',
    };
  }

  /**
   * Sign out (`POST /auth/logout`), disconnect WebSocket, and clear cached state.
   */
  async logout() {
    this.disconnectWs();
    const logoutPath = this.config?.logoutUrl || '/auth/logout';
    try {
      await this._fetch(this._url(logoutPath), {
        method: 'POST',
        credentials: 'same-origin',
        headers: { Accept: 'application/json' },
      });
    } catch (_err) {
      /* clear local state even if network fails */
    }
    this.user = null;
    this.files = { personal: [], shared: [] };
    this.viewers = {};
    this._openPresenceFileId = null;
    return { ok: true };
  }

  /**
   * Fetch Personal and Shared file metadata (`GET /api/team/files`).
   */
  async listFiles() {
    const { data } = await this._requestJson('/api/team/files', { method: 'GET' });
    const personal = sortFilesDesc(
      (Array.isArray(data?.personal) ? data.personal : [])
        .map((r) => normalizeFileRecord({ ...r, scope: 'personal' }))
        .filter(Boolean)
    );
    const shared = sortFilesDesc(
      (Array.isArray(data?.shared) ? data.shared : [])
        .map((r) => normalizeFileRecord({ ...r, scope: 'shared' }))
        .filter(Boolean)
    );
    this.files = { personal, shared };
    this._emit('files-synced', { personal, shared });
    return this.files;
  }

  /**
   * Fetch a single file with full `.cnc` source (`GET /api/team/files/:scope/:id`).
   */
  async getFile(scope, id) {
    const sc = normalizeScope(scope);
    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}`,
      { method: 'GET' }
    );
    const file = normalizeFileRecord(data?.file ?? data);
    if (!file) throw new Error('File payload missing');
    this.files[sc] = upsertFileInList(this.files[sc], file);
    return file;
  }

  /**
   * Create a new `.cnc` file (`POST /api/team/files`).
   */
  async createFile({ scope, name, folder = '', source, flavor, material }) {
    const sc = normalizeScope(scope);
    const payload = {
      scope: sc,
      name,
      folder: normalizeFolderPath(folder),
      source: String(source ?? ''),
    };
    if (flavor) payload.flavor = flavor;
    if (material) payload.material = material;

    const { data } = await this._requestJson('/api/team/files', {
      method: 'POST',
      body: payload,
    });
    const file = normalizeFileRecord(data?.file ?? data);
    if (!file) throw new Error('Created file missing from response');
    this.files[file.scope] = upsertFileInList(this.files[file.scope], file);
    return file;
  }

  /**
   * Update a file (`PUT /api/team/files/:scope/:id`).
   * Throws `TeamConflictError` on `409 Conflict` with `err.current`.
   */
  async updateFile(scope, id, patch = {}) {
    const sc = normalizeScope(scope);
    const body = {};
    if (patch.name !== undefined) body.name = patch.name;
    if (patch.folder !== undefined) body.folder = normalizeFolderPath(patch.folder);
    if (patch.source !== undefined) body.source = String(patch.source);
    if (patch.flavor !== undefined) body.flavor = patch.flavor;
    if (patch.material !== undefined) body.material = patch.material;
    if (patch.expectedVersion !== undefined && patch.expectedVersion !== null) {
      body.expectedVersion = Number(patch.expectedVersion);
    }
    if (patch.force === true) body.force = true;

    try {
      const { data } = await this._requestJson(
        `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}`,
        { method: 'PUT', body }
      );
      const file = normalizeFileRecord(data?.file ?? data);
      if (!file) throw new Error('Updated file missing from response');
      this.files[file.scope] = upsertFileInList(this.files[file.scope], file);
      return file;
    } catch (err) {
      if (err instanceof TeamConflictError && err.current) {
        this.files[err.current.scope] = upsertFileInList(this.files[err.current.scope], err.current);
      }
      throw err;
    }
  }

  /**
   * Delete a file (`DELETE /api/team/files/:scope/:id`).
   */
  async deleteFile(scope, id) {
    const sc = normalizeScope(scope);
    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}`,
      { method: 'DELETE' }
    );
    this.files[sc] = this.files[sc].filter((f) => f.id !== id);
    return { ok: true, id: data?.id || id, scope: data?.scope || sc };
  }

  /**
   * Atomically move a file across scopes and/or subfolders (`POST /api/team/files/:scope/:id/move`).
   */
  async moveFile(scope, id, { targetScope, targetFolder, targetName } = {}) {
    const sc = normalizeScope(scope);
    const dstScope = normalizeScope(targetScope || sc);
    const body = { targetScope: dstScope };
    if (targetFolder !== undefined) body.targetFolder = normalizeFolderPath(targetFolder);
    if (targetName !== undefined) body.targetName = targetName;

    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}/move`,
      { method: 'POST', body }
    );
    const file = normalizeFileRecord(data?.file ?? data);
    if (!file) throw new Error('Moved file missing from response');
    this.files[sc] = this.files[sc].filter((f) => f.id !== id);
    this.files[file.scope] = upsertFileInList(this.files[file.scope], file);
    return file;
  }

  /**
   * Copy a file to another scope/folder (`POST /api/team/files/:scope/:id/copy`).
   */
  async copyFile(scope, id, { targetScope, targetFolder, targetName } = {}) {
    const sc = normalizeScope(scope);
    const dstScope = normalizeScope(targetScope || sc);
    const body = { targetScope: dstScope };
    if (targetFolder !== undefined) body.targetFolder = normalizeFolderPath(targetFolder);
    if (targetName !== undefined) body.targetName = targetName;

    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}/copy`,
      { method: 'POST', body }
    );
    const file = normalizeFileRecord(data?.file ?? data);
    if (!file) throw new Error('Copied file missing from response');
    this.files[file.scope] = upsertFileInList(this.files[file.scope], file);
    return file;
  }

  /* ===== CACHE & PRESENCE HELPERS ===== */

  getCachedFileMeta(scope, id) {
    const sc = normalizeScope(scope);
    return this.files[sc].find((f) => f.id === id) || null;
  }

  findCachedFileMeta(id) {
    return (
      this.files.shared.find((f) => f.id === id) ||
      this.files.personal.find((f) => f.id === id) ||
      null
    );
  }

  /**
   * Return teammates currently viewing `fileId` (excluding the signed-in user).
   * @param {string} fileId
   * @returns {Array<{ id: string, email: string, name: string }>}
   */
  getOtherViewers(fileId) {
    if (!fileId) return [];
    const list = Array.isArray(this.viewers[fileId]) ? this.viewers[fileId] : [];
    const myId = this.user?.id || '';
    const seen = new Set();
    const others = [];
    for (const u of list) {
      const norm = normalizeUser(u);
      if (!norm) continue;
      if (myId && norm.id === myId) continue;
      const key = norm.id || norm.email || norm.name;
      if (seen.has(key)) continue;
      seen.add(key);
      others.push(norm);
    }
    return others;
  }

  /* ===== REAL-TIME WEBSOCKET SYNC ===== */

  _setWsState(state) {
    if (this.wsState === state) return;
    this.wsState = state;
    this._emit('ws-state', { state, attempt: this._reconnectAttempt });
  }

  /**
   * Open the real-time WebSocket connection (`/api/team/ws`) with auto-reconnect.
   */
  connectWs() {
    if (!this._WebSocket) return;
    this._manualClose = false;
    if (this._reconnectTimer) {
      this._clearTimeout(this._reconnectTimer);
      this._reconnectTimer = null;
    }
    if (this._ws && (this._ws.readyState === 0 || this._ws.readyState === 1)) {
      return;
    }

    const url = buildWebSocketUrl(this._apiBase, this._location);
    this._setWsState(this._wsEverConnected ? 'reconnecting' : 'connecting');

    let ws;
    try {
      ws = new this._WebSocket(url);
    } catch (_err) {
      this._scheduleReconnect();
      return;
    }
    this._ws = ws;

    ws.addEventListener('open', () => {
      if (this._ws !== ws) return;
      const isReconnect = this._wsEverConnected;
      this._wsEverConnected = true;
      this._reconnectAttempt = 0;
      this._setWsState('connected');
      this._startPingLoop();

      if (this._openPresenceFileId) {
        this._sendRaw({
          type: 'presence.open',
          scope: 'shared',
          fileId: this._openPresenceFileId,
        });
      }

      if (isReconnect) {
        // Re-fetch file list on reconnect so zero edits/deletes are ever missed
        this.listFiles().catch(() => {});
      }
    });

    ws.addEventListener('message', (ev) => {
      if (this._ws !== ws) return;
      this._handleWsMessage(ev?.data);
    });

    ws.addEventListener('close', () => {
      if (this._ws !== ws) return;
      this._stopPingLoop();
      this._ws = null;
      if (this._manualClose) {
        this._setWsState('disconnected');
      } else {
        this._scheduleReconnect();
      }
    });

    ws.addEventListener('error', () => {
      // Browser always fires `close` after `error`; ensure clean fallback if custom mock doesn't
      if (this._ws === ws && ws.readyState > 1) {
        this._stopPingLoop();
        this._ws = null;
        if (!this._manualClose) this._scheduleReconnect();
      }
    });
  }

  disconnectWs() {
    this._manualClose = true;
    this._stopPingLoop();
    if (this._reconnectTimer) {
      this._clearTimeout(this._reconnectTimer);
      this._reconnectTimer = null;
    }
    const ws = this._ws;
    this._ws = null;
    if (ws) {
      try {
        ws.close();
      } catch (_e) { /* ignore */ }
    }
    this._setWsState('disconnected');
  }

  /**
   * Announce which Shared file the user currently has open (or `null` when viewing Personal / Example).
   * @param {string|null} fileId
   */
  sendPresenceOpen(fileId) {
    this._openPresenceFileId = fileId ? String(fileId) : null;
    this._sendRaw({
      type: 'presence.open',
      scope: 'shared',
      fileId: this._openPresenceFileId,
    });
  }

  _sendRaw(payload) {
    if (!this._ws || this._ws.readyState !== 1) return false;
    try {
      this._ws.send(JSON.stringify(payload));
      return true;
    } catch (_err) {
      return false;
    }
  }

  _startPingLoop() {
    this._stopPingLoop();
    this._pingTimer = this._setInterval(() => {
      this._sendRaw({ type: 'ping' });
    }, this._pingIntervalMs);
  }

  _stopPingLoop() {
    if (this._pingTimer) {
      this._clearInterval(this._pingTimer);
      this._pingTimer = null;
    }
  }

  _scheduleReconnect() {
    if (this._manualClose || this._reconnectTimer) return;
    const delayMs = Math.min(
      this._reconnectMaxMs,
      this._reconnectBaseMs * Math.pow(2, this._reconnectAttempt)
    );
    this._reconnectAttempt += 1;
    this._setWsState('reconnecting');
    this._reconnectTimer = this._setTimeout(() => {
      this._reconnectTimer = null;
      if (!this._manualClose) {
        this.connectWs();
      }
    }, delayMs);
  }

  _handleWsMessage(rawData) {
    if (typeof rawData !== 'string' || !rawData.trim()) return;
    let msg;
    try {
      msg = JSON.parse(rawData);
    } catch (_err) {
      return;
    }
    if (!msg || typeof msg !== 'object') return;

    switch (msg.type) {
      case 'pong':
        this._lastPongAt = Date.now();
        return;

      case 'file.created': {
        const scope = normalizeScope(msg.scope ?? msg.file?.scope);
        const file = normalizeFileRecord({ ...(msg.file || {}), scope });
        if (!file) return;
        this.files[scope] = upsertFileInList(this.files[scope], file);
        this._emit('file.created', {
          scope,
          file,
          by: normalizeUser(msg.by) || file.createdBy || file.updatedBy,
        });
        return;
      }

      case 'file.updated': {
        const scope = normalizeScope(msg.scope ?? msg.file?.scope);
        const file = normalizeFileRecord({ ...(msg.file || {}), scope });
        if (!file) return;
        const source = typeof msg.source === 'string'
          ? msg.source
          : typeof file.source === 'string'
            ? file.source
            : null;
        this.files[scope] = upsertFileInList(this.files[scope], file);
        this._emit('file.updated', {
          scope,
          file,
          source,
          by: normalizeUser(msg.by) || file.updatedBy,
        });
        return;
      }

      case 'file.deleted': {
        const scope = normalizeScope(msg.scope);
        const id = String(msg.id || '').trim();
        if (!id) return;
        this.files[scope] = this.files[scope].filter((f) => f.id !== id);
        this._emit('file.deleted', {
          scope,
          id,
          by: normalizeUser(msg.by),
        });
        return;
      }

      case 'presence.state': {
        const rawViewers = msg.viewers && typeof msg.viewers === 'object' ? msg.viewers : {};
        const nextViewers = {};
        for (const [fileId, arr] of Object.entries(rawViewers)) {
          if (!Array.isArray(arr)) continue;
          const cleaned = arr.map(normalizeUser).filter(Boolean);
          if (cleaned.length > 0) nextViewers[fileId] = cleaned;
        }
        this.viewers = nextViewers;
        this._emit('presence.state', { viewers: this.viewers });
        return;
      }

      default:
        return;
    }
  }
}
