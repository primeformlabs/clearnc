/**
 * ClearNC Studio Team Workspace & Cloud Client + Real-Time Sync Engine
 *
 * Pure zero-dependency ES module implementing ClearNC Team Workspace API v1 (single-tenant)
 * and ClearNC Cloud API v2 (multi-tenant):
 *  - Startup probe (`GET /api/team/config` with fast timeout & silent fallback)
 *  - Multi-tenant Email + Password auth (`/auth/signup`, `/auth/login`, `/auth/logout`)
 *    and single-tenant / optional Microsoft Entra ID SSO (`/api/team/me`, `/auth/logout`)
 *  - Multi-tenant Teams, Members & One-Click Invite Links (`/api/team/teams`, `/api/team/invites`)
 *  - Personal & Team-scoped Shared folder CRUD, atomic Move, Copy, and `409 Conflict`
 *  - File Version History list, preview, and 1-click restore (`/versions`, `/versions/:ver/restore`)
 *  - Real-time WebSocket live sync (`/api/team/ws`) with `team.subscribe`, presence tracking,
 *    25s ping, and exponential backoff auto-reconnect (1s -> 2s -> 4s -> max 15s) + re-sync.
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
  if (!raw) return null;
  if (typeof raw === 'string') {
    const trimmed = raw.trim();
    if (!trimmed) return null;
    const isEmail = trimmed.includes('@');
    return { id: '', email: isEmail ? trimmed : '', name: trimmed };
  }
  if (typeof raw !== 'object') return null;
  const id = String(raw.id || raw.userId || raw.user_id || raw.oid || raw.sub || '').trim();
  const email = String(raw.email || raw.preferred_username || '').trim();
  const name = String(raw.name || email || id || 'Teammate').trim();
  if (!id && !email && !name) return null;
  return { id, email, name };
}

/**
 * Normalize a Team descriptor returned by ClearNC Cloud v2 endpoints.
 * @param {any} raw
 * @returns {{ id: string, name: string, slug: string, role: string, memberCount: number, createdAt: any } | null}
 */
export function normalizeTeam(raw) {
  if (!raw || typeof raw !== 'object') return null;
  const id = String(raw.id || raw.teamId || raw.team_id || '').trim();
  if (!id) return null;
  const countNum = Number(raw.memberCount ?? raw.member_count ?? 1);
  return {
    id,
    name: String(raw.name || 'Team').trim(),
    slug: String(raw.slug || '').trim(),
    role: String(raw.role || 'member').toLowerCase(),
    memberCount: Number.isFinite(countNum) && countNum >= 0 ? countNum : 1,
    createdAt: raw.createdAt ?? raw.created_at ?? null,
  };
}

/**
 * Normalize a Team Member descriptor.
 * @param {any} raw
 */
export function normalizeTeamMember(raw) {
  if (!raw || typeof raw !== 'object') return null;
  const id = String(raw.id || raw.userId || raw.user_id || '').trim();
  const email = String(raw.email || '').trim();
  const name = String(raw.name || email || id || 'Member').trim();
  if (!id && !email) return null;
  return {
    id,
    email,
    name,
    role: String(raw.role || 'member').toLowerCase(),
    joinedAt: raw.joinedAt ?? raw.joined_at ?? raw.createdAt ?? raw.created_at ?? null,
  };
}

/**
 * Normalize a Team Invite descriptor.
 * @param {any} raw
 */
export function normalizeInvite(raw) {
  if (!raw || typeof raw !== 'object') return null;
  const token = String(raw.token || '').trim();
  return {
    token,
    url: String(raw.url || '').trim(),
    email: raw.email ? String(raw.email).trim() : null,
    role: String(raw.role || 'member').toLowerCase(),
    expiresAt: raw.expiresAt ?? raw.expires_at ?? null,
    createdAt: raw.createdAt ?? raw.created_at ?? null,
    createdBy: normalizeUser(raw.createdBy ?? raw.created_by),
  };
}

/**
 * Normalize a File Version record from `/versions` or `/versions/:ver`.
 * @param {any} raw
 */
export function normalizeVersionRecord(raw) {
  if (!raw || typeof raw !== 'object') return null;
  const versionNum = Number(raw.version);
  if (!Number.isFinite(versionNum) || versionNum < 1) return null;
  const sizeNum = Number(raw.sizeBytes ?? raw.size_bytes);
  const rec = {
    version: versionNum,
    name: String(raw.name || 'untitled.cnc').trim(),
    folder: normalizeFolderPath(raw.folder ?? ''),
    note: raw.note ? String(raw.note) : '',
    updatedBy: normalizeUser(raw.updatedBy ?? raw.updated_by),
    createdAt: raw.createdAt ?? raw.created_at ?? null,
    sizeBytes: Number.isFinite(sizeNum) && sizeNum >= 0 ? sizeNum : null,
  };
  if (typeof raw.source === 'string') {
    rec.source = raw.source;
    if (rec.sizeBytes === null) {
      rec.sizeBytes = raw.source.length;
    }
  }
  return rec;
}

/**
 * Format a byte count into compact human-readable size (e.g. `840 B`, `2.4 KB`).
 * @param {number|null|undefined} bytes
 * @returns {string}
 */
export function formatByteSize(bytes) {
  const n = Number(bytes);
  if (!Number.isFinite(n) || n < 0) return '';
  if (n < 1024) return `${Math.round(n)} B`;
  if (n < 1024 * 1024) return `${(n / 1024).toFixed(1)} KB`;
  return `${(n / (1024 * 1024)).toFixed(2)} MB`;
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
    teamId: raw.teamId ?? raw.team_id ?? null,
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
    this.teams = [];
    this.activeTeamId = null;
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

  get isMultiTenant() {
    return this.config?.mode === 'multi_tenant';
  }

  get isAuthenticated() {
    return Boolean(this.user?.id);
  }

  getActiveTeam() {
    if (!this.activeTeamId) return null;
    return this.teams.find((t) => t.id === this.activeTeamId) || null;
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
      const mode = data.mode === 'multi_tenant' ? 'multi_tenant' : String(data.mode || 'single_tenant');
      const isMulti = mode === 'multi_tenant';
      const rawAuth = data.auth && typeof data.auth === 'object' ? data.auth : {};
      this.config = {
        enabled: true,
        mode,
        provider: String(data.provider || (isMulti ? 'cloud' : 'microsoft')),
        orgName: String(data.orgName || (isMulti ? 'ClearNC Cloud' : 'Team Workspace')),
        brandName: data.brandName ? String(data.brandName) : '',
        brandUrl: data.brandUrl ? String(data.brandUrl) : '',
        auth: {
          password: rawAuth.password !== undefined ? Boolean(rawAuth.password) : isMulti,
          microsoft: rawAuth.microsoft !== undefined ? Boolean(rawAuth.microsoft) : !isMulti,
          signupEnabled: rawAuth.signupEnabled !== undefined ? Boolean(rawAuth.signupEnabled) : isMulti,
        },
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

  async _requestJson(
    path,
    { method = 'GET', body = undefined, allow401 = false, emitAuthRequired = true } = {}
  ) {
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
      if (emitAuthRequired) {
        this.user = null;
      }
      if (!allow401) {
        if (emitAuthRequired) {
          this._emit('auth-required', { reason: 'unauthorized', path });
          throw new TeamAuthError(data?.error || 'Session expired. Please sign in again.');
        }
        const err = new Error(data?.error || data?.message || 'Invalid credentials');
        err.status = 401;
        err.data = data;
        throw err;
      }
      return { status: 401, ok: false, data };
    }

    if (res.status === 409) {
      const current = data?.current ? normalizeFileRecord(data.current) : null;
      if (data?.error === 'conflict' || current) {
        throw new TeamConflictError(current, data?.message || 'Version conflict');
      }
      const err = new Error(data?.error || data?.message || 'Conflict');
      err.status = 409;
      err.data = data;
      throw err;
    }

    if (!res.ok) {
      const err = new Error(data?.error || data?.message || `HTTP ${res.status}`);
      err.status = res.status;
      err.data = data;
      throw err;
    }

    return { status: res.status, ok: true, data };
  }

  _reconcileTeams(rawTeams, preferredTeamId = null) {
    const normalized = (Array.isArray(rawTeams) ? rawTeams : []).map(normalizeTeam).filter(Boolean);
    this.teams = normalized;
    if (preferredTeamId && normalized.some((t) => t.id === preferredTeamId)) {
      this.activeTeamId = preferredTeamId;
    } else if (!this.activeTeamId || !normalized.some((t) => t.id === this.activeTeamId)) {
      this.activeTeamId = normalized[0]?.id || null;
    }
    this._emit('teams-changed', { teams: this.teams, activeTeamId: this.activeTeamId });
    return this.teams;
  }

  /**
   * Create a new ClearNC Cloud account (`POST /auth/signup`).
   * @param {{ name: string, email: string, password: string, inviteToken?: string }} params
   */
  async signup({ name, email, password, inviteToken } = {}) {
    const body = {
      name: String(name || '').trim(),
      email: String(email || '').trim(),
      password: String(password || ''),
    };
    if (inviteToken) body.inviteToken = String(inviteToken).trim();

    const { data } = await this._requestJson('/auth/signup', {
      method: 'POST',
      body,
      emitAuthRequired: false,
    });
    this.user = normalizeUser(data?.user);
    const joinedTeam = data?.joinedTeam ? normalizeTeam(data.joinedTeam) : null;
    if (Array.isArray(data?.teams)) {
      this._reconcileTeams(data.teams, joinedTeam?.id || null);
    } else if (joinedTeam) {
      this._reconcileTeams([joinedTeam], joinedTeam.id);
    }
    return { user: this.user, teams: this.teams, joinedTeam };
  }

  /**
   * Sign in with Email + Password (`POST /auth/login`).
   * @param {{ email: string, password: string, inviteToken?: string }} params
   */
  async login({ email, password, inviteToken } = {}) {
    const body = {
      email: String(email || '').trim(),
      password: String(password || ''),
    };
    if (inviteToken) body.inviteToken = String(inviteToken).trim();

    const { data } = await this._requestJson('/auth/login', {
      method: 'POST',
      body,
      emitAuthRequired: false,
    });
    this.user = normalizeUser(data?.user);
    const joinedTeam = data?.joinedTeam ? normalizeTeam(data.joinedTeam) : null;
    if (Array.isArray(data?.teams)) {
      this._reconcileTeams(data.teams, joinedTeam?.id || null);
    } else if (joinedTeam) {
      this._reconcileTeams([...this.teams, joinedTeam], joinedTeam.id);
    }
    return { user: this.user, teams: this.teams, joinedTeam };
  }

  /**
   * Fetch currently signed-in user (`GET /api/team/me`).
   * Returns `null` on `401` (not signed in).
   */
  async getMe() {
    const res = await this._requestJson('/api/team/me', { method: 'GET', allow401: true });
    if (res.status === 401 || !res.data?.user) {
      this.user = null;
      this.teams = [];
      this.activeTeamId = null;
      return null;
    }
    this.user = normalizeUser(res.data.user);
    if (res.data.orgName) {
      this.orgName = String(res.data.orgName);
    }
    if (Array.isArray(res.data.teams)) {
      this._reconcileTeams(res.data.teams);
    }
    return {
      user: this.user,
      orgName: this.orgName || this.config?.orgName || 'Team Workspace',
      teams: this.teams,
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
    this.teams = [];
    this.activeTeamId = null;
    this.files = { personal: [], shared: [] };
    this.viewers = {};
    this._openPresenceFileId = null;
    return { ok: true };
  }

  /* ===== MULTI-TENANT TEAMS & INVITES ===== */

  /**
   * Fetch the user's teams (`GET /api/team/teams`).
   */
  async listTeams() {
    const { data } = await this._requestJson('/api/team/teams', { method: 'GET' });
    return this._reconcileTeams(data?.teams || []);
  }

  /**
   * Create a new team (`POST /api/team/teams`) and make it the active team.
   * @param {string} name
   */
  async createTeam(name) {
    const { data } = await this._requestJson('/api/team/teams', {
      method: 'POST',
      body: { name: String(name || '').trim() },
    });
    const team = normalizeTeam(data?.team ?? data);
    if (!team) throw new Error('Created team missing from response');
    const merged = [...this.teams.filter((t) => t.id !== team.id), team];
    this._reconcileTeams(merged, team.id);
    this.viewers = {};
    if (this._ws && this._ws.readyState === 1) {
      this.sendTeamSubscribe(team.id);
    }
    return team;
  }

  /**
   * Switch active team and immediately re-subscribe the live WebSocket channel.
   * @param {string|null} teamId
   */
  setActiveTeam(teamId) {
    const nextId = teamId ? String(teamId) : null;
    if (nextId && this.teams.length > 0 && !this.teams.some((t) => t.id === nextId)) {
      return this.activeTeamId;
    }
    if (this.activeTeamId === nextId) return this.activeTeamId;
    this.activeTeamId = nextId;
    this.viewers = {};
    if (this._ws && this._ws.readyState === 1) {
      this.sendTeamSubscribe(nextId);
    }
    this._emit('active-team-changed', { teamId: nextId, team: this.getActiveTeam() });
    return nextId;
  }

  /**
   * Fetch team members and active invites (`GET /api/team/teams/:teamId/members`).
   * @param {string} [teamId]
   */
  async getTeamMembers(teamId = this.activeTeamId) {
    if (!teamId) throw new Error('Team ID is required');
    const { data } = await this._requestJson(
      `/api/team/teams/${encodeURIComponent(teamId)}/members`,
      { method: 'GET' }
    );
    const team = data?.team ? normalizeTeam(data.team) : this.teams.find((t) => t.id === teamId) || null;
    const members = (Array.isArray(data?.members) ? data.members : []).map(normalizeTeamMember).filter(Boolean);
    const invites = (Array.isArray(data?.invites) ? data.invites : []).map(normalizeInvite).filter(Boolean);
    return { team, members, invites };
  }

  /**
   * Create a one-click team invite link (`POST /api/team/teams/:teamId/invites`).
   * @param {string} teamId
   * @param {{ email?: string, role?: string }} [options]
   */
  async createInvite(teamId = this.activeTeamId, { email, role } = {}) {
    if (!teamId) throw new Error('Team ID is required');
    const body = {};
    if (email && String(email).trim()) body.email = String(email).trim();
    if (role && String(role).trim()) body.role = String(role).trim();
    const { data } = await this._requestJson(
      `/api/team/teams/${encodeURIComponent(teamId)}/invites`,
      { method: 'POST', body }
    );
    return normalizeInvite(data?.invite ?? data);
  }

  /**
   * Revoke an active team invite (`DELETE /api/team/teams/:teamId/invites/:token`).
   */
  async revokeInvite(teamId = this.activeTeamId, token) {
    if (!teamId || !token) throw new Error('Team ID and invite token are required');
    await this._requestJson(
      `/api/team/teams/${encodeURIComponent(teamId)}/invites/${encodeURIComponent(token)}`,
      { method: 'DELETE' }
    );
    return { ok: true, token };
  }

  /**
   * Inspect a public invite link (`GET /api/team/invites/:token`).
   * Works whether signed in or guest.
   */
  async getInviteInfo(token) {
    const clean = String(token || '').trim();
    if (!clean) return { valid: false };
    try {
      const { data } = await this._requestJson(`/api/team/invites/${encodeURIComponent(clean)}`, {
        method: 'GET',
        allow401: true,
        emitAuthRequired: false,
      });
      if (!data || data.valid === false) {
        return { valid: false, error: data?.error || 'Invite is invalid or expired' };
      }
      const inviterObj = normalizeUser(data.invitedBy ?? data.invited_by);
      return {
        valid: data.valid !== false,
        token: clean,
        teamId: String(data.teamId ?? data.team_id ?? ''),
        teamName: String(data.teamName ?? data.team_name ?? 'Team'),
        invitedBy: inviterObj?.name || (typeof data.invitedBy === 'string' ? data.invitedBy : 'A teammate'),
        email: data.email ? String(data.email) : null,
      };
    } catch (err) {
      return { valid: false, error: err?.message || 'Invite is invalid or expired' };
    }
  }

  /**
   * Accept a team invite as the signed-in user (`POST /api/team/invites/:token/accept`).
   */
  async acceptInvite(token) {
    const clean = String(token || '').trim();
    if (!clean) throw new Error('Invite token is required');
    const { data } = await this._requestJson(
      `/api/team/invites/${encodeURIComponent(clean)}/accept`,
      { method: 'POST', body: {} }
    );
    const team = normalizeTeam(data?.team ?? data);
    if (team) {
      const merged = [...this.teams.filter((t) => t.id !== team.id), team];
      this._reconcileTeams(merged, team.id);
      this.viewers = {};
      if (this._ws && this._ws.readyState === 1) {
        this.sendTeamSubscribe(team.id);
      }
    }
    return team;
  }

  /**
   * Remove a member from a team or leave a team (`DELETE /api/team/teams/:teamId/members/:memberId`).
   */
  async removeTeamMember(teamId = this.activeTeamId, memberId) {
    if (!teamId || !memberId) throw new Error('Team ID and member ID are required');
    await this._requestJson(
      `/api/team/teams/${encodeURIComponent(teamId)}/members/${encodeURIComponent(memberId)}`,
      { method: 'DELETE' }
    );
    if (this.user?.id && memberId === this.user.id) {
      const remaining = this.teams.filter((t) => t.id !== teamId);
      this._reconcileTeams(remaining, remaining[0]?.id || null);
      if (this._ws && this._ws.readyState === 1) {
        this.sendTeamSubscribe(this.activeTeamId);
      }
    } else {
      this.teams = this.teams.map((t) =>
        t.id === teamId ? { ...t, memberCount: Math.max(1, (t.memberCount || 1) - 1) } : t
      );
      this._emit('teams-changed', { teams: this.teams, activeTeamId: this.activeTeamId });
    }
    return { ok: true, teamId, memberId };
  }

  /**
   * Fetch Personal and Shared file metadata (`GET /api/team/files` or `?teamId=<id>`).
   */
  async listFiles(teamId = undefined) {
    const effectiveTeamId =
      teamId !== undefined ? teamId : this.isMultiTenant ? this.activeTeamId : null;
    const path = effectiveTeamId
      ? `/api/team/files?teamId=${encodeURIComponent(effectiveTeamId)}`
      : '/api/team/files';
    const { data } = await this._requestJson(path, { method: 'GET' });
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
    const resolvedTeamId = data?.teamId ?? effectiveTeamId ?? null;
    this.files = { personal, shared };
    this._emit('files-synced', { personal, shared, teamId: resolvedTeamId });
    return { personal, shared, teamId: resolvedTeamId };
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
  async createFile({ scope, teamId, name, folder = '', source, flavor, material }) {
    const sc = normalizeScope(scope);
    const payload = {
      scope: sc,
      name,
      folder: normalizeFolderPath(folder),
      source: String(source ?? ''),
    };
    const effectiveTeamId =
      teamId !== undefined
        ? teamId
        : sc === 'shared' && this.isMultiTenant
          ? this.activeTeamId
          : null;
    if (effectiveTeamId) payload.teamId = effectiveTeamId;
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
    if (patch.note !== undefined) body.note = String(patch.note);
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
   * Atomically move a file across scopes/teams and/or subfolders (`POST /api/team/files/:scope/:id/move`).
   */
  async moveFile(scope, id, { targetScope, targetTeamId, targetFolder, targetName } = {}) {
    const sc = normalizeScope(scope);
    const dstScope = normalizeScope(targetScope || sc);
    const body = { targetScope: dstScope };
    const effectiveTargetTeamId =
      targetTeamId !== undefined
        ? targetTeamId
        : dstScope === 'shared' && this.isMultiTenant
          ? this.activeTeamId
          : null;
    if (effectiveTargetTeamId) body.targetTeamId = effectiveTargetTeamId;
    if (targetFolder !== undefined) body.targetFolder = normalizeFolderPath(targetFolder);
    if (targetName !== undefined) body.targetName = targetName;

    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}/move`,
      { method: 'POST', body }
    );
    const file = normalizeFileRecord(data?.file ?? data);
    if (!file) throw new Error('Moved file missing from response');
    this.files[sc] = this.files[sc].filter((f) => f.id !== id);
    if (
      file.scope !== 'shared' ||
      !this.isMultiTenant ||
      !file.teamId ||
      file.teamId === this.activeTeamId
    ) {
      this.files[file.scope] = upsertFileInList(this.files[file.scope], file);
    }
    return file;
  }

  /**
   * Copy a file to another scope/team/folder (`POST /api/team/files/:scope/:id/copy`).
   */
  async copyFile(scope, id, { targetScope, targetTeamId, targetFolder, targetName } = {}) {
    const sc = normalizeScope(scope);
    const dstScope = normalizeScope(targetScope || sc);
    const body = { targetScope: dstScope };
    const effectiveTargetTeamId =
      targetTeamId !== undefined
        ? targetTeamId
        : dstScope === 'shared' && this.isMultiTenant
          ? this.activeTeamId
          : null;
    if (effectiveTargetTeamId) body.targetTeamId = effectiveTargetTeamId;
    if (targetFolder !== undefined) body.targetFolder = normalizeFolderPath(targetFolder);
    if (targetName !== undefined) body.targetName = targetName;

    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}/copy`,
      { method: 'POST', body }
    );
    const file = normalizeFileRecord(data?.file ?? data);
    if (!file) throw new Error('Copied file missing from response');
    if (
      file.scope !== 'shared' ||
      !this.isMultiTenant ||
      !file.teamId ||
      file.teamId === this.activeTeamId
    ) {
      this.files[file.scope] = upsertFileInList(this.files[file.scope], file);
    }
    return file;
  }

  /* ===== FILE VERSION HISTORY ===== */

  /**
   * List all saved versions of a file (`GET /api/team/files/:scope/:id/versions`).
   */
  async listFileVersions(scope, id) {
    const sc = normalizeScope(scope);
    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}/versions`,
      { method: 'GET' }
    );
    const list = (Array.isArray(data?.versions) ? data.versions : [])
      .map(normalizeVersionRecord)
      .filter(Boolean)
      .sort((a, b) => b.version - a.version);
    return list;
  }

  /**
   * Fetch a specific saved version including full `.cnc` source (`GET /api/team/files/:scope/:id/versions/:ver`).
   */
  async getFileVersion(scope, id, ver) {
    const sc = normalizeScope(scope);
    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}/versions/${encodeURIComponent(ver)}`,
      { method: 'GET' }
    );
    const rec = normalizeVersionRecord(data?.version ?? data);
    if (!rec) throw new Error('Version payload missing');
    return rec;
  }

  /**
   * Restore a historical version as a new incremented version (`POST /api/team/files/:scope/:id/versions/:ver/restore`).
   */
  async restoreFileVersion(scope, id, ver) {
    const sc = normalizeScope(scope);
    const { data } = await this._requestJson(
      `/api/team/files/${encodeURIComponent(sc)}/${encodeURIComponent(id)}/versions/${encodeURIComponent(ver)}/restore`,
      { method: 'POST', body: {} }
    );
    const file = normalizeFileRecord(data?.file ?? data);
    if (!file) throw new Error('Restored file missing from response');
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

      if (this.isMultiTenant && this.activeTeamId) {
        this._sendRaw({
          type: 'team.subscribe',
          teamId: this.activeTeamId,
        });
      }

      if (this._openPresenceFileId) {
        const presenceMsg = {
          type: 'presence.open',
          scope: 'shared',
          fileId: this._openPresenceFileId,
        };
        if (this.isMultiTenant && this.activeTeamId) {
          presenceMsg.teamId = this.activeTeamId;
        }
        this._sendRaw(presenceMsg);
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
   * Subscribe the WebSocket connection to a specific team room (`team.subscribe`).
   * @param {string|null} [teamId]
   */
  sendTeamSubscribe(teamId = this.activeTeamId) {
    return this._sendRaw({
      type: 'team.subscribe',
      teamId: teamId ? String(teamId) : null,
    });
  }

  /**
   * Announce which Shared file the user currently has open (or `null` when viewing Personal / Example).
   * @param {string|null} fileId
   * @param {string|null} [teamId]
   */
  sendPresenceOpen(fileId, teamId = undefined) {
    this._openPresenceFileId = fileId ? String(fileId) : null;
    const tid = teamId !== undefined ? teamId : this.isMultiTenant ? this.activeTeamId : null;
    const payload = {
      type: 'presence.open',
      scope: 'shared',
      fileId: this._openPresenceFileId,
    };
    if (tid) payload.teamId = String(tid);
    this._sendRaw(payload);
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
        const teamId = msg.teamId ?? msg.file?.teamId ?? msg.file?.team_id ?? null;
        if (this.isMultiTenant && scope === 'shared' && teamId && this.activeTeamId && teamId !== this.activeTeamId) {
          return;
        }
        const file = normalizeFileRecord({ ...(msg.file || {}), scope, ...(teamId ? { teamId } : {}) });
        if (!file) return;
        this.files[scope] = upsertFileInList(this.files[scope], file);
        this._emit('file.created', {
          scope,
          teamId,
          file,
          by: normalizeUser(msg.by) || file.createdBy || file.updatedBy,
        });
        return;
      }

      case 'file.updated': {
        const scope = normalizeScope(msg.scope ?? msg.file?.scope);
        const teamId = msg.teamId ?? msg.file?.teamId ?? msg.file?.team_id ?? null;
        if (this.isMultiTenant && scope === 'shared' && teamId && this.activeTeamId && teamId !== this.activeTeamId) {
          return;
        }
        const file = normalizeFileRecord({ ...(msg.file || {}), scope, ...(teamId ? { teamId } : {}) });
        if (!file) return;
        const source = typeof msg.source === 'string'
          ? msg.source
          : typeof file.source === 'string'
            ? file.source
            : null;
        this.files[scope] = upsertFileInList(this.files[scope], file);
        this._emit('file.updated', {
          scope,
          teamId,
          file,
          source,
          by: normalizeUser(msg.by) || file.updatedBy,
        });
        return;
      }

      case 'file.deleted': {
        const scope = normalizeScope(msg.scope);
        const teamId = msg.teamId ?? null;
        if (this.isMultiTenant && scope === 'shared' && teamId && this.activeTeamId && teamId !== this.activeTeamId) {
          return;
        }
        const id = String(msg.id || '').trim();
        if (!id) return;
        this.files[scope] = this.files[scope].filter((f) => f.id !== id);
        this._emit('file.deleted', {
          scope,
          teamId,
          id,
          by: normalizeUser(msg.by),
        });
        return;
      }

      case 'presence.state': {
        const teamId = msg.teamId ?? null;
        if (this.isMultiTenant && teamId && this.activeTeamId && teamId !== this.activeTeamId) {
          return;
        }
        const rawViewers = msg.viewers && typeof msg.viewers === 'object' ? msg.viewers : {};
        const nextViewers = {};
        for (const [fileId, arr] of Object.entries(rawViewers)) {
          if (!Array.isArray(arr)) continue;
          const cleaned = arr.map(normalizeUser).filter(Boolean);
          if (cleaned.length > 0) nextViewers[fileId] = cleaned;
        }
        this.viewers = nextViewers;
        this._emit('presence.state', { teamId, viewers: this.viewers });
        return;
      }

      default:
        return;
    }
  }
}
