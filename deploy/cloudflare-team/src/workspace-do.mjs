/**
 * TeamWorkspaceDO — Cloudflare Durable Object (embedded SQLite + WebSocket Hibernation API).
 *
 * v0.24.5 feature parity with `deploy/node-team/src/server.mjs` (ClearNC Cloud & Team Workspace
 * HTTP + WebSocket API Contract v2):
 *
 *   - Multi-tenant accounts (email/password signup/login), teams, invite links (incl. email-locked),
 *     member management with 4-tier RBAC (owner / admin / member(editor) / viewer)
 *   - Personal + Team-shared `.cnc` files, hierarchical persistent folders (create/rename/move/delete)
 *   - Personal <-> Shared (and team <-> team) move/copy, collision-safe copy names
 *   - Soft-delete Trash (restore / permanent purge), version history snapshots + non-destructive restore
 *   - Optimistic 409 Conflict + `force` overwrite, advisory edit locks (acquire / heartbeat / release /
 *     optional TTL expiry), shared team tool cribs
 *   - Scoped real-time WebSocket broadcasting (per team / per personal owner, zero cross-tenant
 *     leakage), presence, ping/pong zombie eviction (alarm driven) and a clean v1 -> v2 migration
 *
 * Uses plain ES class syntax and zero runtime dependencies so it deploys to Cloudflare Workers AND is
 * unit-testable in Node.js with a tiny in-memory harness (`ctx.storage.sql`, `ctx.acceptWebSocket`...).
 *
 * The Worker (`index.mjs`) verifies the signed session cookie and forwards the authenticated user in
 * the internal `x-clearnc-user` header; the DO is never reachable from the public internet.
 */

import {
  base64UrlDecodeToString,
  hashPassword,
  isEmailAllowed,
  parseAllowedDomains,
  randomBase64Url,
  verifyPassword,
} from "./auth.mjs";
import {
  DEFAULT_QUOTAS,
  DEFAULT_RATE_LIMIT,
  DEFAULT_WS_HEARTBEAT_MS,
  INLINE_WS_SOURCE_MAX,
  INVITE_TTL_MS,
  MAX_PASSWORD_LENGTH,
  MIN_PASSWORD_LENGTH,
  ROLE_MEMBER,
  ROLE_OWNER,
  VALID_ROLES,
  VALID_SCOPES,
  WS_CLIENT_MESSAGES,
  WS_EVENTS,
  buildCollisionSafeCopyName,
  canCreateInvites,
  canForceUnlock,
  canLock,
  canManageMembers,
  canWrite,
  checkMemberRemoval,
  checkRoleChange,
  expandFolderPrefixes,
  getParentFolder,
  normalizeEmail,
  normalizeFolderPath,
  normalizeRole,
  parsePositiveInt,
  rebaseFolderPath,
  slugifyTeamName,
  subfolderLikePattern,
  utf8ByteLength,
  validateFileName,
} from "../../shared/team-protocol.mjs";

export const MAX_WS_SOURCE_BYTES = INLINE_WS_SOURCE_MAX;
export const USER_HEADER = "x-clearnc-user";
/** Set by the Worker (never by clients) on requests to the `/internal/*` DO routes. */
export const INTERNAL_HEADER = "x-clearnc-internal";
export const CLIENT_IP_HEADER = "x-clearnc-client-ip";
export const SCHEMA_VERSION = 2;

// Back-compat names for helpers that used to live in this file.
export const sanitizeFolder = normalizeFolderPath;
export const sanitizeFileName = validateFileName;
export const validateScope = (scope) => {
  if (VALID_SCOPES.has(scope)) return scope;
  throw new ApiError(400, { error: "invalid_scope" });
};

const textDecoder = new TextDecoder();

export class ApiError extends Error {
  /**
   * @param {number} status
   * @param {Record<string, unknown>} body
   */
  constructor(status, body) {
    super(String(body?.message || body?.error || "error"));
    this.status = status;
    this.body = body;
  }
}

/** @returns {ApiError} */
function fail(status, error, message, extra) {
  return new ApiError(status, { error, ...(message ? { message } : {}), ...(extra || {}) });
}

const viewerReadOnly = (message) =>
  fail(403, "viewer_read_only", message || "Viewers have read-only access to team workspaces.");

function jsonResponse(data, status = 200, extraHeaders) {
  const headers = new Headers({
    "Content-Type": "application/json; charset=utf-8",
    "Cache-Control": "no-store",
  });
  if (extraHeaders) for (const [k, v] of Object.entries(extraHeaders)) headers.set(k, v);
  return new Response(JSON.stringify(data), { status, headers });
}

function parseUserJson(raw, fallback = { id: "", name: "Unknown", email: "" }) {
  try {
    const parsed = JSON.parse(raw);
    if (parsed && typeof parsed === "object") return parsed;
  } catch {
    // ignore
  }
  return fallback;
}

function rowToFile(row, includeSource) {
  const createdBy = parseUserJson(row.created_by_json);
  const updatedBy = parseUserJson(row.updated_by_json, createdBy);
  const out = {
    id: row.id,
    scope: row.scope,
    teamId: row.team_id || null,
    folder: row.folder || "",
    name: row.name,
    flavor: row.flavor || null,
    material: row.material || null,
    version: Number(row.version) || 1,
    createdBy,
    updatedBy,
    createdAt: row.created_at,
    updatedAt: row.updated_at,
    lockedBy: row.locked_by || null,
    lockedByName: row.locked_by_name || null,
    lockedAt: row.locked_at || null,
  };
  if (row.deleted_at) {
    out.deletedAt = row.deleted_at;
    out.deletedBy = row.deleted_by ? { id: row.deleted_by, name: row.deleted_by_name || "Unknown" } : null;
    out.deletedByName = row.deleted_by_name || null;
  }
  if (includeSource) out.source = row.source;
  return out;
}

function folderRowToDto(row) {
  return {
    id: row.id,
    scope: row.scope,
    teamId: row.scope === "shared" ? row.team_id || null : null,
    path: row.path,
    createdAt: row.created_at,
    updatedAt: row.updated_at,
  };
}

/**
 * Parse authenticated user from the internal Worker-to-DO header.
 * @param {Request} request
 */
function extractUserFromHeader(request) {
  const encoded = request.headers.get(USER_HEADER);
  if (!encoded) return null;
  const decoded = base64UrlDecodeToString(encoded);
  if (!decoded) return null;
  try {
    const parsed = JSON.parse(decoded);
    if (
      parsed &&
      typeof parsed === "object" &&
      typeof parsed.id === "string" &&
      parsed.id &&
      typeof parsed.email === "string" &&
      parsed.email
    ) {
      return {
        id: parsed.id,
        email: parsed.email,
        name: typeof parsed.name === "string" && parsed.name ? parsed.name : parsed.email,
      };
    }
  } catch {
    // invalid header
  }
  return null;
}

/**
 * Read a JSON object body (413 on oversize, 400 on malformed).
 * @param {Request} request
 * @param {number} maxBytes
 */
async function readJsonBody(request, maxBytes) {
  let text;
  try {
    text = await request.text();
  } catch {
    throw new ApiError(400, { error: "Invalid JSON body" });
  }
  text = text.trim();
  if (!text) return {};
  if (utf8ByteLength(text) > maxBytes) throw new ApiError(413, { error: "Payload too large" });
  let parsed;
  try {
    parsed = JSON.parse(text);
  } catch {
    throw new ApiError(400, { error: "Invalid JSON body" });
  }
  if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
    throw new ApiError(400, { error: "JSON body must be an object" });
  }
  return parsed;
}

function safeDecode(seg) {
  try {
    return decodeURIComponent(seg);
  } catch {
    throw new ApiError(400, { error: "Invalid URL encoding" });
  }
}

function cleanFolder(raw) {
  try {
    return normalizeFolderPath(raw);
  } catch (e) {
    throw new ApiError(400, { error: e.message });
  }
}

function cleanName(raw) {
  try {
    return validateFileName(raw);
  } catch (e) {
    throw new ApiError(400, { error: e.message });
  }
}

/** Wrap a DO `ctx.storage.sql` handle in a tiny `prepare().get/all/run` API. */
function createDb(sql) {
  return {
    exec(text) {
      sql.exec(text).toArray();
    },
    prepare(text) {
      return {
        get: (...p) => sql.exec(text, ...p).toArray()[0],
        all: (...p) => sql.exec(text, ...p).toArray(),
        run: (...p) => {
          sql.exec(text, ...p).toArray();
        },
      };
    },
  };
}

export class TeamWorkspaceDO {
  /**
   * @param {any} ctx Durable Object state/context (`ctx.storage.sql`, `ctx.acceptWebSocket`, etc.)
   * @param {Record<string, any>} env Worker bindings
   */
  constructor(ctx, env) {
    this.ctx = ctx;
    this.env = env || {};
    this.sql = ctx.storage.sql;
    this.db = createDb(this.sql);
    const e = this.env;

    this.quotas = {
      maxFileBytes: parsePositiveInt(e.MAX_FILE_BYTES, DEFAULT_QUOTAS.maxFileBytes),
      maxPersonalFiles: parsePositiveInt(e.MAX_PERSONAL_FILES, DEFAULT_QUOTAS.maxPersonalFiles),
      maxSharedFilesPerTeam: parsePositiveInt(e.MAX_SHARED_FILES_PER_TEAM, DEFAULT_QUOTAS.maxSharedFilesPerTeam),
      maxOwnedTeams: parsePositiveInt(e.MAX_OWNED_TEAMS, DEFAULT_QUOTAS.maxOwnedTeams),
      maxFileVersions: parsePositiveInt(e.MAX_FILE_VERSIONS, DEFAULT_QUOTAS.maxFileVersions),
    };
    this.maxJsonBodyBytes = Math.max(this.quotas.maxFileBytes + 131072, 256 * 1024);
    this.wsHeartbeatMs = parsePositiveInt(e.WS_HEARTBEAT_INTERVAL_MS, DEFAULT_WS_HEARTBEAT_MS);
    /** Advisory edit-lock TTL; `0` (default) disables expiry (matches the Node backend). */
    this.lockTtlMs = parsePositiveInt(e.LOCK_TTL_MS, 0);
    this.rateLimit = {
      maxAttempts: parsePositiveInt(e.AUTH_RATE_LIMIT_MAX, DEFAULT_RATE_LIMIT.maxAttempts),
      windowMs: parsePositiveInt(e.AUTH_RATE_LIMIT_WINDOW_MS, DEFAULT_RATE_LIMIT.windowMs),
      disabled: e.AUTH_RATE_LIMIT_DISABLED === "true",
    };
    /** @type {Map<string, number[]>} */
    this.rateBuckets = new Map();
    /** Legacy (v1) organisation team that non-password Entra users auto-join. */
    this.legacyTeamId = null;

    ctx.blockConcurrencyWhile(async () => {
      this.migrate();
    });
  }

  // -------------------------------------------------------------------------
  // Schema + v1 -> v2 migration
  // -------------------------------------------------------------------------

  tx(fn) {
    const storage = this.ctx.storage;
    if (storage && typeof storage.transactionSync === "function") return storage.transactionSync(fn);
    return fn();
  }

  migrate() {
    const db = this.db;
    const existing = db
      .prepare("SELECT name FROM sqlite_master WHERE type = 'table' AND name = 'team_files'")
      .get();
    let isV1 = false;
    if (existing) {
      // A v1 `team_files` table has no `team_id` column (portable probe; no PRAGMA needed).
      try {
        db.prepare("SELECT team_id FROM team_files LIMIT 1").get();
      } catch {
        isV1 = true;
      }
    }

    db.exec(`CREATE TABLE IF NOT EXISTS meta (key TEXT PRIMARY KEY, value TEXT NOT NULL)`);
    db.exec(`CREATE TABLE IF NOT EXISTS users (
      id TEXT PRIMARY KEY,
      email TEXT UNIQUE NOT NULL,
      name TEXT NOT NULL,
      password_hash TEXT,
      auth_provider TEXT NOT NULL DEFAULT 'password',
      created_at TEXT NOT NULL
    )`);
    db.exec(`CREATE TABLE IF NOT EXISTS teams (
      id TEXT PRIMARY KEY,
      name TEXT NOT NULL,
      slug TEXT NOT NULL,
      created_by TEXT NOT NULL,
      created_at TEXT NOT NULL
    )`);
    db.exec(`CREATE TABLE IF NOT EXISTS team_members (
      team_id TEXT NOT NULL,
      user_id TEXT NOT NULL,
      role TEXT NOT NULL CHECK (role IN ('owner', 'admin', 'member', 'viewer')),
      joined_at TEXT NOT NULL,
      PRIMARY KEY (team_id, user_id)
    )`);
    db.exec(`CREATE INDEX IF NOT EXISTS idx_team_members_user_id ON team_members (user_id)`);
    db.exec(`CREATE TABLE IF NOT EXISTS team_invites (
      token TEXT PRIMARY KEY,
      team_id TEXT NOT NULL,
      email TEXT,
      role TEXT NOT NULL DEFAULT 'member',
      created_by TEXT NOT NULL,
      created_at TEXT NOT NULL,
      expires_at TEXT NOT NULL,
      used_count INTEGER NOT NULL DEFAULT 0
    )`);
    db.exec(`CREATE INDEX IF NOT EXISTS idx_team_invites_team_id ON team_invites (team_id)`);
    db.exec(`CREATE TABLE IF NOT EXISTS team_files (
      id TEXT PRIMARY KEY,
      scope TEXT NOT NULL,
      owner_id TEXT,
      team_id TEXT,
      folder TEXT NOT NULL DEFAULT '',
      name TEXT NOT NULL,
      source TEXT NOT NULL,
      flavor TEXT,
      material TEXT,
      version INTEGER NOT NULL DEFAULT 1,
      created_by_json TEXT NOT NULL,
      updated_by_json TEXT NOT NULL,
      created_at TEXT NOT NULL,
      updated_at TEXT NOT NULL,
      deleted_at TEXT,
      deleted_by TEXT,
      deleted_by_name TEXT,
      locked_by TEXT,
      locked_by_name TEXT,
      locked_at TEXT
    )`);
    db.exec(`CREATE TABLE IF NOT EXISTS team_folders (
      id TEXT PRIMARY KEY,
      scope TEXT NOT NULL,
      owner_id TEXT NOT NULL DEFAULT '',
      team_id TEXT NOT NULL DEFAULT '',
      path TEXT NOT NULL,
      created_by TEXT NOT NULL,
      created_at TEXT NOT NULL,
      updated_at TEXT NOT NULL,
      UNIQUE(scope, owner_id, team_id, path)
    )`);
    db.exec(
      `CREATE INDEX IF NOT EXISTS idx_team_folders_scope_owner ON team_folders (scope, owner_id, path)`,
    );
    db.exec(
      `CREATE INDEX IF NOT EXISTS idx_team_folders_scope_team ON team_folders (scope, team_id, path)`,
    );
    db.exec(`CREATE TABLE IF NOT EXISTS team_cribs (
      team_id TEXT PRIMARY KEY,
      payload_json TEXT NOT NULL,
      updated_by TEXT NOT NULL,
      updated_by_name TEXT NOT NULL,
      updated_at TEXT NOT NULL
    )`);
    db.exec(`CREATE TABLE IF NOT EXISTS file_versions (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      file_id TEXT NOT NULL,
      version INTEGER NOT NULL,
      name TEXT NOT NULL,
      folder TEXT NOT NULL DEFAULT '',
      source TEXT NOT NULL,
      note TEXT,
      updated_by_json TEXT NOT NULL,
      created_at TEXT NOT NULL
    )`);
    db.exec(
      `CREATE INDEX IF NOT EXISTS idx_file_versions_file_ver ON file_versions (file_id, version DESC)`,
    );

    // Add v2 columns to a pre-existing v1 `team_files` table.
    for (const [colName, colType] of !isV1 ? [] : [
      ["team_id", "TEXT"],
      ["deleted_at", "TEXT"],
      ["deleted_by", "TEXT"],
      ["deleted_by_name", "TEXT"],
      ["locked_by", "TEXT"],
      ["locked_by_name", "TEXT"],
      ["locked_at", "TEXT"],
    ]) {
      try {
        db.exec(`ALTER TABLE team_files ADD COLUMN ${colName} ${colType}`);
      } catch (err) {
        if (!/duplicate column/i.test(String(err?.message || err))) throw err;
      }
    }
    db.exec(
      `CREATE INDEX IF NOT EXISTS idx_team_files_scope_owner_updated ON team_files (scope, owner_id, updated_at)`,
    );
    db.exec(
      `CREATE INDEX IF NOT EXISTS idx_team_files_scope_team_updated ON team_files (scope, team_id, updated_at)`,
    );
    db.exec(`CREATE INDEX IF NOT EXISTS idx_team_files_deleted_at ON team_files (deleted_at)`);

    if (isV1) this.tx(() => this.migrateV1Data());

    const ver = db.prepare("SELECT value FROM meta WHERE key = 'schema_version'").get();
    if (!ver || Number(ver.value) !== SCHEMA_VERSION) {
      db.prepare(
        "INSERT INTO meta (key, value) VALUES ('schema_version', ?) ON CONFLICT(key) DO UPDATE SET value = excluded.value",
      ).run(String(SCHEMA_VERSION));
    }

    const legacy = db.prepare("SELECT value FROM meta WHERE key = 'legacy_team_id'").get();
    this.legacyTeamId =
      legacy && legacy.value && this.env.LEGACY_AUTO_JOIN !== "false" ? String(legacy.value) : null;
  }

  /**
   * v1 (single-org: `scope = 'shared'` visible to everyone) -> v2 (multi-tenant) data migration.
   *  - every distinct author/owner becomes a `users` row (provider microsoft/dev)
   *  - legacy shared files are adopted by one "organisation" team (earliest author = owner, other
   *    authors = member); later Entra/dev sign-ins auto-join it so nobody loses access
   *  - every existing file gets a "Migrated from v1" version snapshot (history starts at its version)
   */
  migrateV1Data() {
    const db = this.db;
    const rows = db
      .prepare(
        `SELECT id, scope, owner_id, created_by_json, updated_by_json, created_at
         FROM team_files ORDER BY created_at ASC, id ASC`,
      )
      .all();
    const now = new Date().toISOString();
    /** @type {Map<string, { id: string, email: string, name: string }>} */
    const users = new Map();
    const addUser = (u) => {
      if (!u || typeof u.id !== "string" || !u.id || typeof u.email !== "string" || !u.email) return;
      if (!users.has(u.id)) users.set(u.id, { id: u.id, email: u.email.toLowerCase(), name: u.name || u.email });
    };
    const sharedAuthors = [];
    for (const r of rows) {
      const created = parseUserJson(r.created_by_json, null);
      const updated = parseUserJson(r.updated_by_json, null);
      addUser(created);
      addUser(updated);
      if (r.scope === "shared") {
        for (const u of [created, updated]) {
          if (u && typeof u.id === "string" && u.id && !sharedAuthors.includes(u.id)) sharedAuthors.push(u.id);
        }
      }
    }
    for (const u of users.values()) {
      db.prepare(
        "INSERT OR IGNORE INTO users (id, email, name, password_hash, auth_provider, created_at) VALUES (?, ?, ?, NULL, ?, ?)",
      ).run(u.id, u.email, u.name, u.id.startsWith("dev:") ? "dev" : "microsoft", now);
    }

    const legacyShared = rows.filter((r) => r.scope === "shared");
    if (legacyShared.length > 0) {
      const teamId = crypto.randomUUID();
      const name = String(this.env.ORG_NAME || "Organization").trim() || "Organization";
      const ownerId = sharedAuthors.find((id) => users.has(id)) || null;
      db.prepare("INSERT INTO teams (id, name, slug, created_by, created_at) VALUES (?, ?, ?, ?, ?)").run(
        teamId,
        name,
        slugifyTeamName(name),
        ownerId || "system",
        now,
      );
      for (const uid of sharedAuthors) {
        if (!users.has(uid)) continue;
        db.prepare(
          "INSERT OR IGNORE INTO team_members (team_id, user_id, role, joined_at) VALUES (?, ?, ?, ?)",
        ).run(teamId, uid, uid === ownerId ? ROLE_OWNER : ROLE_MEMBER, now);
      }
      db.prepare(
        "UPDATE team_files SET team_id = ? WHERE scope = 'shared' AND (team_id IS NULL OR team_id = '')",
      ).run(teamId);
      db.prepare(
        "INSERT INTO meta (key, value) VALUES ('legacy_team_id', ?) ON CONFLICT(key) DO UPDATE SET value = excluded.value",
      ).run(teamId);
    }

    db.prepare(
      `INSERT INTO file_versions (file_id, version, name, folder, source, note, updated_by_json, created_at)
       SELECT id, version, name, folder, source, 'Migrated from v1', updated_by_json, updated_at
       FROM team_files`,
    ).run();
  }

  // -------------------------------------------------------------------------
  // Users / teams / membership
  // -------------------------------------------------------------------------

  isTeamMember(teamId, userId) {
    if (!teamId || !userId) return null;
    return (
      this.db
        .prepare("SELECT team_id, user_id, role, joined_at FROM team_members WHERE team_id = ? AND user_id = ?")
        .get(teamId, userId) || null
    );
  }

  getUserTeams(userId) {
    const rows = this.db
      .prepare(
        `SELECT t.id, t.name, t.slug, t.created_at, tm.role,
                (SELECT COUNT(*) FROM team_members tm2 WHERE tm2.team_id = t.id) AS member_count
         FROM team_members tm
         JOIN teams t ON t.id = tm.team_id
         WHERE tm.user_id = ?
         ORDER BY t.created_at ASC`,
      )
      .all(userId);
    return rows.map((r) => ({
      id: r.id,
      name: r.name,
      slug: r.slug,
      role: r.role,
      memberCount: Number(r.member_count) || 0,
      createdAt: r.created_at,
    }));
  }

  getTeamForUser(teamId, userId) {
    const r = this.db
      .prepare(
        `SELECT t.id, t.name, t.slug, t.created_at, tm.role,
                (SELECT COUNT(*) FROM team_members tm2 WHERE tm2.team_id = t.id) AS member_count
         FROM team_members tm
         JOIN teams t ON t.id = tm.team_id
         WHERE tm.team_id = ? AND tm.user_id = ?`,
      )
      .get(teamId, userId);
    if (!r) return null;
    return {
      id: r.id,
      name: r.name,
      slug: r.slug,
      role: r.role,
      memberCount: Number(r.member_count) || 0,
      createdAt: r.created_at,
    };
  }

  /** Insert/refresh an externally authenticated (Entra / dev) user; email is the canonical key. */
  ensureExternalUserRecord(user, provider) {
    const db = this.db;
    const email = String(user.email).trim().toLowerCase();
    const byEmail = db.prepare("SELECT id, email, name FROM users WHERE email = ?").get(email);
    let out;
    if (byEmail) {
      if (user.name && user.name !== byEmail.name) {
        db.prepare("UPDATE users SET name = ? WHERE id = ?").run(user.name, byEmail.id);
      }
      out = { id: byEmail.id, email: byEmail.email, name: user.name || byEmail.name };
    } else {
      const byId = db.prepare("SELECT id, email, name FROM users WHERE id = ?").get(user.id);
      if (byId) {
        out = { id: byId.id, email: byId.email, name: byId.name };
      } else {
        db.prepare(
          "INSERT INTO users (id, email, name, password_hash, auth_provider, created_at) VALUES (?, ?, ?, NULL, ?, ?)",
        ).run(user.id, email, user.name || email, provider, new Date().toISOString());
        out = { id: user.id, email, name: user.name || email };
      }
    }
    this.maybeJoinLegacyTeam(out.id);
    return out;
  }

  /** Per-request: make sure the cookie user has a row (and auto-join the migrated v1 org team). */
  ensureSessionUserExists(user) {
    const db = this.db;
    const existing = db.prepare("SELECT id FROM users WHERE id = ?").get(user.id);
    if (!existing) {
      const byEmail = db.prepare("SELECT id FROM users WHERE email = ?").get(user.email.toLowerCase());
      if (!byEmail) {
        db.prepare(
          "INSERT INTO users (id, email, name, password_hash, auth_provider, created_at) VALUES (?, ?, ?, NULL, 'session', ?)",
        ).run(user.id, user.email.toLowerCase(), user.name || user.email, new Date().toISOString());
      }
    }
    if (this.legacyTeamId) this.maybeJoinLegacyTeam(user.id);
  }

  maybeJoinLegacyTeam(userId) {
    if (!this.legacyTeamId) return;
    const row = this.db.prepare("SELECT auth_provider FROM users WHERE id = ?").get(userId);
    if (!row || row.auth_provider === "password") return;
    if (this.isTeamMember(this.legacyTeamId, userId)) return;
    this.db
      .prepare("INSERT OR IGNORE INTO team_members (team_id, user_id, role, joined_at) VALUES (?, ?, ?, ?)")
      .run(this.legacyTeamId, userId, ROLE_MEMBER, new Date().toISOString());
  }

  acceptInviteForUser(token, user) {
    const cleanToken = String(token || "").trim();
    if (!cleanToken) return { ok: false, status: 404, error: "invite_not_found", message: "Invite not found." };
    const invite = this.db
      .prepare(
        `SELECT i.token, i.team_id, i.email, i.role, i.expires_at, t.id AS team_exists
         FROM team_invites i
         LEFT JOIN teams t ON t.id = i.team_id
         WHERE i.token = ?`,
      )
      .get(cleanToken);
    if (!invite || !invite.team_exists) {
      return { ok: false, status: 404, error: "invite_not_found", message: "Invite link is invalid or revoked." };
    }
    if (new Date(invite.expires_at).getTime() <= Date.now()) {
      return { ok: false, status: 410, error: "invite_expired", message: "Invite link has expired." };
    }
    if (invite.email && invite.email.toLowerCase() !== user.email.toLowerCase()) {
      return {
        ok: false,
        status: 403,
        error: "invite_email_mismatch",
        message: "This invite was issued for a different email address.",
      };
    }
    this.tx(() => {
      this.ensureSessionUserExists(user);
      if (!this.isTeamMember(invite.team_id, user.id)) {
        const role = VALID_ROLES.has(invite.role) ? invite.role : ROLE_MEMBER;
        this.db
          .prepare("INSERT INTO team_members (team_id, user_id, role, joined_at) VALUES (?, ?, ?, ?)")
          .run(invite.team_id, user.id, role, new Date().toISOString());
        this.db.prepare("UPDATE team_invites SET used_count = used_count + 1 WHERE token = ?").run(cleanToken);
      }
    });
    return { ok: true, team: this.getTeamForUser(invite.team_id, user.id) };
  }

  hasWrite(membership) {
    return Boolean(membership && canWrite(membership.role));
  }

  hasAdmin(membership) {
    return Boolean(membership && canManageMembers(membership.role));
  }

  /** Membership (403 `forbidden` for outsiders) — the tenant isolation gate. */
  requireMember(teamId, userId) {
    const m = this.isTeamMember(teamId, userId);
    if (!m) throw fail(403, "forbidden");
    return m;
  }

  requireWriter(teamId, userId, message) {
    const m = this.requireMember(teamId, userId);
    if (!this.hasWrite(m)) throw viewerReadOnly(message);
    return m;
  }

  requireAdmin(teamId, userId, message) {
    const m = this.requireMember(teamId, userId);
    if (!this.hasAdmin(m)) throw fail(403, "admin_required", message);
    return m;
  }

  countOwners(teamId) {
    return Number(
      this.db.prepare("SELECT COUNT(*) AS cnt FROM team_members WHERE team_id = ? AND role = 'owner'").get(teamId)
        ?.cnt || 0,
    );
  }

  countSharedFiles(teamId) {
    return Number(
      this.db
        .prepare("SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL")
        .get(teamId)?.cnt || 0,
    );
  }

  countPersonalFiles(userId) {
    return Number(
      this.db
        .prepare(
          "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL",
        )
        .get(userId)?.cnt || 0,
    );
  }

  assertSharedQuota(teamId, adding = 1) {
    const count = this.countSharedFiles(teamId);
    if (count + adding > this.quotas.maxSharedFilesPerTeam) {
      throw fail(
        403,
        "quota_exceeded",
        adding === 1
          ? `Team shared file quota (${this.quotas.maxSharedFilesPerTeam}) reached.`
          : `Team shared file quota (${this.quotas.maxSharedFilesPerTeam}) would be exceeded.`,
      );
    }
  }

  assertPersonalQuota(userId, adding = 1) {
    const count = this.countPersonalFiles(userId);
    if (count + adding > this.quotas.maxPersonalFiles) {
      throw fail(
        403,
        "quota_exceeded",
        adding === 1
          ? `Personal file quota (${this.quotas.maxPersonalFiles}) reached.`
          : `Personal file quota (${this.quotas.maxPersonalFiles}) would be exceeded.`,
      );
    }
  }

  // -------------------------------------------------------------------------
  // Files / folders helpers
  // -------------------------------------------------------------------------

  loadAccessibleFile(scope, id, userId, { includeDeleted = false, onlyDeleted = false } = {}) {
    const delClause = onlyDeleted ? "AND deleted_at IS NOT NULL" : includeDeleted ? "" : "AND deleted_at IS NULL";
    if (scope === "personal") {
      const row = this.db
        .prepare(`SELECT * FROM team_files WHERE id = ? AND scope = 'personal' AND owner_id = ? ${delClause}`)
        .get(id, userId);
      if (!row) throw fail(404, "not_found");
      return { row, membership: null };
    }
    let row = this.db.prepare(`SELECT * FROM team_files WHERE id = ? AND scope = 'shared' ${delClause}`).get(id);
    if (!row) throw fail(404, "not_found");
    const membership = row.team_id ? this.isTeamMember(row.team_id, userId) : null;
    if (!membership) throw fail(403, "forbidden");
    row = this.expireStaleLock(row);
    return { row, membership };
  }

  ensureFolderHierarchy(scope, ownerId, teamId, folderPath, createdBy, nowIso) {
    const prefixes = expandFolderPrefixes(folderPath);
    if (prefixes.length === 0) return [];
    const dbOwner = scope === "personal" ? String(ownerId || "") : "";
    const dbTeam = scope === "shared" ? String(teamId || "") : "";
    const results = [];
    for (const p of prefixes) {
      this.db
        .prepare(
          `INSERT OR IGNORE INTO team_folders (id, scope, owner_id, team_id, path, created_by, created_at, updated_at)
           VALUES (?, ?, ?, ?, ?, ?, ?, ?)`,
        )
        .run(crypto.randomUUID(), scope, dbOwner, dbTeam, p, createdBy, nowIso, nowIso);
      const row = this.db
        .prepare("SELECT * FROM team_folders WHERE scope = ? AND owner_id = ? AND team_id = ? AND path = ?")
        .get(scope, dbOwner, dbTeam, p);
      if (row) results.push(folderRowToDto(row));
    }
    return results;
  }

  listMergedFolders(userId, teamId, personalFileRows, sharedFileRows) {
    const map = new Map();
    for (const r of this.db
      .prepare("SELECT * FROM team_folders WHERE scope = 'personal' AND owner_id = ? ORDER BY path ASC")
      .all(userId)) {
      map.set(`personal::${r.path}`, folderRowToDto(r));
    }
    if (teamId) {
      for (const r of this.db
        .prepare("SELECT * FROM team_folders WHERE scope = 'shared' AND team_id = ? ORDER BY path ASC")
        .all(teamId)) {
        map.set(`shared:${teamId}:${r.path}`, folderRowToDto(r));
      }
    }
    for (const r of personalFileRows) {
      if (!r.folder) continue;
      for (const prefix of expandFolderPrefixes(r.folder)) {
        const key = `personal::${prefix}`;
        if (!map.has(key)) {
          map.set(key, {
            id: `implicit:personal:${prefix}`,
            scope: "personal",
            teamId: null,
            path: prefix,
            createdAt: r.created_at,
            updatedAt: r.updated_at,
          });
        }
      }
    }
    if (teamId) {
      for (const r of sharedFileRows) {
        if (!r.folder) continue;
        for (const prefix of expandFolderPrefixes(r.folder)) {
          const key = `shared:${teamId}:${prefix}`;
          if (!map.has(key)) {
            map.set(key, {
              id: `implicit:shared:${teamId}:${prefix}`,
              scope: "shared",
              teamId,
              path: prefix,
              createdAt: r.created_at,
              updatedAt: r.updated_at,
            });
          }
        }
      }
    }
    return Array.from(map.values()).sort((a, b) => {
      if (a.scope !== b.scope) return a.scope === "personal" ? -1 : 1;
      return a.path.localeCompare(b.path);
    });
  }

  getActiveFileNamesInFolder(scope, ownerId, teamId, folder) {
    const rows =
      scope === "personal"
        ? this.db
            .prepare(
              "SELECT name FROM team_files WHERE scope = 'personal' AND owner_id = ? AND folder = ? AND deleted_at IS NULL",
            )
            .all(ownerId, folder)
        : this.db
            .prepare(
              "SELECT name FROM team_files WHERE scope = 'shared' AND team_id = ? AND folder = ? AND deleted_at IS NULL",
            )
            .all(teamId, folder);
    return new Set(rows.map((r) => String(r.name || "").toLowerCase()));
  }

  recordFileVersion(fileId, version, name, folder, source, note, userJson, createdAt) {
    this.db
      .prepare(
        `INSERT INTO file_versions (file_id, version, name, folder, source, note, updated_by_json, created_at)
         VALUES (?, ?, ?, ?, ?, ?, ?, ?)`,
      )
      .run(fileId, version, name, folder, source, note || null, userJson, createdAt);
    this.db
      .prepare(
        `DELETE FROM file_versions
         WHERE file_id = ?
           AND id NOT IN (
             SELECT id FROM file_versions WHERE file_id = ? ORDER BY version DESC, id DESC LIMIT ?
           )`,
      )
      .run(fileId, fileId, this.quotas.maxFileVersions);
  }

  // -------------------------------------------------------------------------
  // Advisory edit locks (acquire / heartbeat / release / TTL expiry)
  // -------------------------------------------------------------------------

  isLockExpired(row) {
    if (!row.locked_by || this.lockTtlMs <= 0) return false;
    const at = Date.parse(row.locked_at || "");
    return Number.isFinite(at) && Date.now() - at >= this.lockTtlMs;
  }

  /** Clear (and broadcast) an expired lock lazily; returns the up-to-date row. */
  expireStaleLock(row) {
    if (row.scope !== "shared" || !this.isLockExpired(row)) return row;
    this.db
      .prepare("UPDATE team_files SET locked_by = NULL, locked_by_name = NULL, locked_at = NULL WHERE id = ?")
      .run(row.id);
    this.broadcastFileLock(row.team_id, row.id, null, null, null, { id: "system", name: "Lock expired", email: "" });
    return { ...row, locked_by: null, locked_by_name: null, locked_at: null };
  }

  sweepExpiredLocks() {
    if (this.lockTtlMs <= 0) return 0;
    const cutoff = new Date(Date.now() - this.lockTtlMs).toISOString();
    const rows = this.db
      .prepare(
        "SELECT * FROM team_files WHERE scope = 'shared' AND locked_by IS NOT NULL AND locked_at <= ? AND deleted_at IS NULL",
      )
      .all(cutoff);
    for (const r of rows) this.expireStaleLock(r);
    return rows.length;
  }

  hasActiveLocks() {
    return Boolean(
      this.db.prepare("SELECT 1 AS x FROM team_files WHERE locked_by IS NOT NULL AND deleted_at IS NULL LIMIT 1").get(),
    );
  }

  checkEditLock(row, user, membership, forceUnlock) {
    if (row.scope === "shared" && row.locked_by && row.locked_by !== user.id) {
      if (forceUnlock === true && canForceUnlock(membership?.role)) {
        return { ok: true, clearedLock: true };
      }
      throw new ApiError(423, {
        error: "file_locked",
        message: `File is locked for editing by ${row.locked_by_name || "another user"}.`,
        lockedBy: row.locked_by,
        lockedByName: row.locked_by_name || null,
        lockedAt: row.locked_at || null,
      });
    }
    return { ok: true, clearedLock: false };
  }

  releaseUserLocksInTeam(teamId, userId, byUser) {
    const lockedRows = this.db
      .prepare("SELECT id FROM team_files WHERE scope = 'shared' AND team_id = ? AND locked_by = ? AND deleted_at IS NULL")
      .all(teamId, userId);
    if (lockedRows.length === 0) return;
    this.db
      .prepare(
        "UPDATE team_files SET locked_by = NULL, locked_by_name = NULL, locked_at = NULL WHERE scope = 'shared' AND team_id = ? AND locked_by = ?",
      )
      .run(teamId, userId);
    for (const r of lockedRows) this.broadcastFileLock(teamId, r.id, null, null, null, byUser);
  }

  // -------------------------------------------------------------------------
  // Auth rate limiting (sliding window per client IP — in DO memory)
  // -------------------------------------------------------------------------

  checkAuthRateLimit(ip) {
    if (this.rateLimit.disabled) return { allowed: true, retryAfterSec: 0 };
    const { maxAttempts, windowMs } = this.rateLimit;
    const now = Date.now();
    const cutoff = now - windowMs;
    let stamps = (this.rateBuckets.get(ip) || []).filter((t) => t > cutoff);
    if (stamps.length >= maxAttempts) {
      this.rateBuckets.set(ip, stamps);
      return { allowed: false, retryAfterSec: Math.max(1, Math.ceil((stamps[0] + windowMs - now) / 1000)) };
    }
    stamps.push(now);
    this.rateBuckets.set(ip, stamps);
    if (this.rateBuckets.size > 500) {
      for (const [k, v] of this.rateBuckets) {
        const fresh = v.filter((t) => t > cutoff);
        if (fresh.length === 0) this.rateBuckets.delete(k);
        else this.rateBuckets.set(k, fresh);
      }
    }
    return { allowed: true, retryAfterSec: 0 };
  }

  // -------------------------------------------------------------------------
  // HTTP entrypoint
  // -------------------------------------------------------------------------

  /**
   * @param {Request} request
   * @returns {Promise<Response>}
   */
  async fetch(request) {
    const url = new URL(request.url);
    const pathname = url.pathname;
    const method = request.method.toUpperCase();
    const internal = request.headers.get(INTERNAL_HEADER) === "1";

    try {
      // ---- Worker-only internal routes (signup / login / external-user upsert) ----
      if (pathname.startsWith("/internal/")) {
        if (!internal) throw fail(404, "not_found");
        return await this.handleInternal(request, url, method, pathname);
      }

      // ---- Public invite preview ----
      const previewMatch = pathname.match(/^\/api\/team\/invites\/([^/]+)$/);
      if (previewMatch && method === "GET") {
        return this.handleInvitePreview(safeDecode(previewMatch[1]).trim());
      }

      const user = extractUserFromHeader(request);
      if (!user) return jsonResponse({ error: "unauthorized" }, 401);
      this.ensureSessionUserExists(user);

      if (pathname === "/api/team/ws") {
        if (method !== "GET") return jsonResponse({ error: "method_not_allowed" }, 405);
        return this.handleWebSocketUpgrade(request, user, url);
      }

      const res = await this.routeApi(request, url, method, pathname, user);
      if (res) return res;
      return jsonResponse({ error: "not_found" }, 404);
    } catch (err) {
      if (err instanceof ApiError) {
        const headers = err.status === 429 && err.body?.retryAfterSec ? { "Retry-After": String(err.body.retryAfterSec) } : undefined;
        if (headers) {
          const { retryAfterSec: _omit, ...rest } = err.body;
          return jsonResponse(rest, err.status, headers);
        }
        return jsonResponse(err.body, err.status);
      }
      return jsonResponse({ error: "internal_error" }, 500);
    }
  }

  // -------------------------------------------------------------------------
  // Internal (Worker-only) auth routes
  // -------------------------------------------------------------------------

  async handleInternal(request, url, method, pathname) {
    const env = this.env;
    if (method !== "POST") throw fail(405, "method_not_allowed");

    if (pathname === "/internal/users/ensure") {
      const body = await readJsonBody(request, 65536);
      const email = normalizeEmail(body.email) || String(body.email || "").trim().toLowerCase();
      if (!body.id || !email) throw fail(400, "invalid_user");
      const provider = ["microsoft", "dev", "session"].includes(body.provider) ? body.provider : "microsoft";
      const user = this.tx(() =>
        this.ensureExternalUserRecord({ id: String(body.id), email, name: String(body.name || "") }, provider),
      );
      return jsonResponse({ user, teams: this.getUserTeams(user.id) });
    }

    const allowPassword = env.ALLOW_PASSWORD_AUTH !== "false";
    const allowSignup = env.ALLOW_SIGNUP !== "false";
    const ip = request.headers.get(CLIENT_IP_HEADER) || "unknown";

    if (pathname === "/internal/auth/signup") {
      if (!allowPassword || !allowSignup) {
        throw fail(403, "signup_disabled", "Sign up is disabled on this server.");
      }
      this.enforceAuthRateLimit(ip);
      const body = await readJsonBody(request, 65536);
      const name = String(body.name || "").trim();
      const email = normalizeEmail(body.email);
      const password = typeof body.password === "string" ? body.password : "";
      const inviteToken = typeof body.inviteToken === "string" ? body.inviteToken.trim() : "";
      if (!name || name.length > 100) throw fail(400, "invalid_name", "Please enter your name (1-100 characters).");
      if (!email) throw fail(400, "invalid_email", "Please enter a valid email address.");
      if (password.length < MIN_PASSWORD_LENGTH || password.length > MAX_PASSWORD_LENGTH) {
        throw fail(400, "weak_password", "Password must be at least 8 characters long.");
      }
      if (!isEmailAllowed(email, parseAllowedDomains(env.ALLOWED_EMAIL_DOMAINS || ""))) {
        throw fail(403, "email_domain_not_allowed", "Your email domain is not permitted on this server.");
      }
      if (this.db.prepare("SELECT id FROM users WHERE email = ?").get(email)) {
        throw fail(409, "email_exists", "An account with this email already exists.");
      }
      const user = { id: crypto.randomUUID(), email, name };
      const passwordHash = await hashPassword(password);
      try {
        this.db
          .prepare(
            "INSERT INTO users (id, email, name, password_hash, auth_provider, created_at) VALUES (?, ?, ?, ?, 'password', ?)",
          )
          .run(user.id, user.email, user.name, passwordHash, new Date().toISOString());
      } catch (err) {
        if (String(err?.message || "").includes("UNIQUE")) {
          throw fail(409, "email_exists", "An account with this email already exists.");
        }
        throw err;
      }
      let joinedTeam = null;
      if (inviteToken) {
        const accepted = this.acceptInviteForUser(inviteToken, user);
        if (accepted.ok) joinedTeam = accepted.team;
      }
      const resp = { user, teams: this.getUserTeams(user.id) };
      if (joinedTeam) resp.joinedTeam = joinedTeam;
      return jsonResponse(resp, 201);
    }

    if (pathname === "/internal/auth/login") {
      if (!allowPassword) throw fail(403, "password_auth_disabled", "Password sign-in is disabled.");
      this.enforceAuthRateLimit(ip);
      const body = await readJsonBody(request, 65536);
      const email = normalizeEmail(body.email);
      const password = typeof body.password === "string" ? body.password : "";
      const inviteToken = typeof body.inviteToken === "string" ? body.inviteToken.trim() : "";
      if (!email || !password) throw fail(401, "invalid_credentials", "Invalid email or password.");
      const row = this.db.prepare("SELECT id, email, name, password_hash FROM users WHERE email = ?").get(email);
      if (!row || !row.password_hash || !(await verifyPassword(password, row.password_hash))) {
        throw fail(401, "invalid_credentials", "Invalid email or password.");
      }
      const user = { id: row.id, email: row.email, name: row.name };
      let joinedTeam = null;
      if (inviteToken) {
        const accepted = this.acceptInviteForUser(inviteToken, user);
        if (accepted.ok) joinedTeam = accepted.team;
      }
      const resp = { user, teams: this.getUserTeams(user.id) };
      if (joinedTeam) resp.joinedTeam = joinedTeam;
      return jsonResponse(resp, 200);
    }

    throw fail(404, "not_found");
  }

  enforceAuthRateLimit(ip) {
    const rl = this.checkAuthRateLimit(ip);
    if (!rl.allowed) {
      throw new ApiError(429, {
        error: "rate_limited",
        message: "Too many authentication attempts. Please try again later.",
        retryAfterSec: rl.retryAfterSec,
      });
    }
  }

  handleInvitePreview(token) {
    const row = this.db
      .prepare(
        `SELECT i.token, i.team_id, i.email, i.role, i.expires_at,
                t.name AS team_name,
                u.name AS inviter_name, u.email AS inviter_email
         FROM team_invites i
         JOIN teams t ON t.id = i.team_id
         LEFT JOIN users u ON u.id = i.created_by
         WHERE i.token = ?`,
      )
      .get(token);
    if (!row) return jsonResponse({ valid: false, error: "Invite not found" }, 404);
    if (new Date(row.expires_at).getTime() <= Date.now()) {
      return jsonResponse({ valid: false, error: "Invite has expired" }, 404);
    }
    return jsonResponse({
      valid: true,
      teamId: row.team_id,
      teamName: row.team_name,
      invitedBy: row.inviter_name || row.inviter_email || "A teammate",
      email: row.email || null,
      role: row.role,
      expiresAt: row.expires_at,
    });
  }

  // -------------------------------------------------------------------------
  // Authenticated API router
  // -------------------------------------------------------------------------

  async routeApi(request, url, method, pathname, user) {
    const origin = (this.env.PUBLIC_ORIGIN && String(this.env.PUBLIC_ORIGIN).trim().replace(/\/+$/, "")) || url.origin;
    const body = (max = 65536) => readJsonBody(request, max);
    const flag = (name) => ["1", "true"].includes(url.searchParams.get(name) || "");

    if (pathname === "/api/team/me" && method === "GET") {
      return jsonResponse({
        user,
        orgName: this.env.ORG_NAME || "ClearNC Cloud",
        teams: this.getUserTeams(user.id),
      });
    }

    // ---- Teams & invites ----
    if (pathname === "/api/team/teams" && method === "GET") {
      return jsonResponse({ teams: this.getUserTeams(user.id) });
    }

    if (pathname === "/api/team/teams" && method === "POST") {
      const b = await body();
      const name = String(b.name || "").trim();
      if (!name || name.length > 80) {
        throw fail(400, "invalid_team_name", "Team name must be between 1 and 80 characters.");
      }
      const ownedCount = Number(
        this.db.prepare("SELECT COUNT(*) AS cnt FROM team_members WHERE user_id = ? AND role = 'owner'").get(user.id)
          ?.cnt || 0,
      );
      if (ownedCount >= this.quotas.maxOwnedTeams) {
        throw fail(403, "quota_exceeded", `Maximum owned teams quota (${this.quotas.maxOwnedTeams}) reached.`);
      }
      const teamId = crypto.randomUUID();
      const slug = slugifyTeamName(name);
      const now = new Date().toISOString();
      this.tx(() => {
        this.db
          .prepare("INSERT INTO teams (id, name, slug, created_by, created_at) VALUES (?, ?, ?, ?, ?)")
          .run(teamId, name, slug, user.id, now);
        this.db
          .prepare("INSERT INTO team_members (team_id, user_id, role, joined_at) VALUES (?, ?, 'owner', ?)")
          .run(teamId, user.id, now);
      });
      return jsonResponse({ team: { id: teamId, name, slug, role: "owner", memberCount: 1, createdAt: now } }, 201);
    }

    const teamMembersMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/members$/);
    if (teamMembersMatch && method === "GET") {
      const teamId = safeDecode(teamMembersMatch[1]);
      this.requireMember(teamId, user.id);
      const team = this.getTeamForUser(teamId, user.id);
      const memberRows = this.db
        .prepare(
          `SELECT tm.user_id AS id, u.name, u.email, tm.role, tm.joined_at AS joinedAt
           FROM team_members tm
           LEFT JOIN users u ON u.id = tm.user_id
           WHERE tm.team_id = ?
           ORDER BY CASE tm.role WHEN 'owner' THEN 0 WHEN 'admin' THEN 1 WHEN 'member' THEN 2 ELSE 3 END, tm.joined_at ASC`,
        )
        .all(teamId);
      const members = memberRows.map((r) => ({
        id: r.id,
        name: r.name || r.id,
        email: r.email || "",
        role: r.role,
        joinedAt: r.joinedAt,
      }));
      const inviteRows = this.db
        .prepare(
          `SELECT token, email, role, created_at, expires_at, used_count
           FROM team_invites WHERE team_id = ? AND expires_at > ? ORDER BY created_at DESC`,
        )
        .all(teamId, new Date().toISOString());
      const invites = inviteRows.map((r) => ({
        token: r.token,
        email: r.email || null,
        role: r.role,
        createdAt: r.created_at,
        expiresAt: r.expires_at,
        usedCount: Number(r.used_count || 0),
        url: `${origin}/studio.html?invite=${encodeURIComponent(r.token)}`,
      }));
      return jsonResponse({ team, members, invites });
    }

    const roleNested = pathname.match(/^\/api\/team\/teams\/([^/]+)\/members\/([^/]+)\/role$/);
    const roleShort = pathname.match(/^\/api\/team\/members\/([^/]+)\/role$/);
    if ((roleNested || roleShort) && method === "PATCH") {
      const b = await body();
      const teamId = roleNested
        ? safeDecode(roleNested[1])
        : String(b.teamId || url.searchParams.get("teamId") || "").trim();
      const memberId = safeDecode(roleNested ? roleNested[2] : roleShort[1]);
      if (!teamId) throw fail(400, "team_id_required", "teamId is required.");
      const caller = this.requireMember(teamId, user.id);
      if (!this.hasAdmin(caller)) {
        throw fail(403, "admin_required", "Only team owners and admins can change member roles.");
      }
      const target = this.isTeamMember(teamId, memberId);
      if (!target) throw fail(404, "member_not_found");
      const newRole = normalizeRole(b.role) || "";
      if (!VALID_ROLES.has(newRole)) {
        throw fail(400, "invalid_role", "Role must be 'owner', 'admin', 'member', or 'viewer'.");
      }
      const rc = checkRoleChange(caller.role, target.role, newRole);
      if (!rc.ok) throw fail(rc.status, rc.error, rc.message);
      if (target.role === "owner" && newRole !== "owner" && this.countOwners(teamId) <= 1) {
        throw fail(400, "cannot_demote_last_owner", "Cannot demote the last owner of a team.");
      }
      this.db
        .prepare("UPDATE team_members SET role = ? WHERE team_id = ? AND user_id = ?")
        .run(newRole, teamId, memberId);
      if (newRole === "viewer") this.releaseUserLocksInTeam(teamId, memberId, user);
      const updated = this.db
        .prepare(
          `SELECT tm.user_id AS id, u.name, u.email, tm.role, tm.joined_at AS joinedAt
           FROM team_members tm LEFT JOIN users u ON u.id = tm.user_id
           WHERE tm.team_id = ? AND tm.user_id = ?`,
        )
        .get(teamId, memberId);
      return jsonResponse({
        ok: true,
        teamId,
        member: {
          id: updated.id,
          name: updated.name || updated.id,
          email: updated.email || "",
          role: updated.role,
          joinedAt: updated.joinedAt,
        },
      });
    }

    const removeMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/members\/([^/]+)$/);
    if (removeMatch && method === "DELETE") {
      const teamId = safeDecode(removeMatch[1]);
      const memberId = safeDecode(removeMatch[2]);
      const caller = this.requireMember(teamId, user.id);
      const target = this.isTeamMember(teamId, memberId);
      if (!target) throw fail(404, "member_not_found");
      const rm = checkMemberRemoval(caller.role, user.id, target.role, memberId);
      if (!rm.ok) throw fail(rm.status, rm.error, rm.message);
      if (target.role === "owner" && this.countOwners(teamId) <= 1) {
        throw fail(400, "cannot_remove_last_owner", "Cannot remove the last owner of a team.");
      }
      this.db.prepare("DELETE FROM team_members WHERE team_id = ? AND user_id = ?").run(teamId, memberId);
      this.releaseUserLocksInTeam(teamId, memberId, user);
      this.evictUserFromTeamSockets(teamId, memberId);
      return jsonResponse({ ok: true, teamId, memberId });
    }

    const createInviteMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/invites$/);
    if (createInviteMatch && method === "POST") {
      const teamId = safeDecode(createInviteMatch[1]);
      const caller = this.requireMember(teamId, user.id);
      if (!canCreateInvites(caller.role)) {
        throw fail(403, "admin_required", "Only team owners and admins can create invites.");
      }
      const b = await body();
      let email = null;
      if (b.email !== undefined && b.email !== null && String(b.email).trim() !== "") {
        email = normalizeEmail(b.email);
        if (!email) throw fail(400, "invalid_email", "Please provide a valid email address.");
      }
      const requestedRole = b.role !== undefined ? normalizeRole(b.role) || "" : "member";
      if (!VALID_ROLES.has(requestedRole)) {
        throw fail(400, "invalid_role", "Role must be 'owner', 'admin', 'member', or 'viewer'.");
      }
      if (requestedRole === "owner" && caller.role !== "owner") {
        throw fail(403, "owner_required", "Only team owners can create owner invites.");
      }
      const token = randomBase64Url(24);
      const now = new Date();
      const createdAt = now.toISOString();
      const expiresAt = new Date(now.getTime() + INVITE_TTL_MS).toISOString();
      this.db
        .prepare(
          `INSERT INTO team_invites (token, team_id, email, role, created_by, created_at, expires_at, used_count)
           VALUES (?, ?, ?, ?, ?, ?, ?, 0)`,
        )
        .run(token, teamId, email, requestedRole, user.id, createdAt, expiresAt);
      return jsonResponse(
        {
          invite: {
            token,
            url: `${origin}/studio.html?invite=${encodeURIComponent(token)}`,
            email,
            role: requestedRole,
            createdAt,
            expiresAt,
          },
        },
        201,
      );
    }

    const revokeMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/invites\/([^/]+)$/);
    if (revokeMatch && method === "DELETE") {
      const teamId = safeDecode(revokeMatch[1]);
      const token = safeDecode(revokeMatch[2]);
      this.requireAdmin(teamId, user.id, "Only team owners and admins can revoke invites.");
      const found = this.db.prepare("SELECT token FROM team_invites WHERE token = ? AND team_id = ?").get(token, teamId);
      if (!found) throw fail(404, "not_found");
      this.db.prepare("DELETE FROM team_invites WHERE token = ? AND team_id = ?").run(token, teamId);
      return jsonResponse({ ok: true, token });
    }

    const acceptMatch = pathname.match(/^\/api\/team\/invites\/([^/]+)\/accept$/);
    if (acceptMatch && method === "POST") {
      const accepted = this.acceptInviteForUser(safeDecode(acceptMatch[1]), user);
      if (!accepted.ok) throw fail(accepted.status, accepted.error, accepted.message);
      return jsonResponse({ team: accepted.team });
    }

    // ---- Persistent folders ----
    if (pathname === "/api/team/folders" && method === "POST") {
      return this.handleFolderCreate(user, await body());
    }
    if (pathname === "/api/team/folders/rename" && method === "POST") {
      return this.handleFolderRename(user, await body());
    }
    if (pathname === "/api/team/folders" && method === "DELETE") {
      return this.handleFolderDelete(user, await body(), url);
    }

    // ---- Trash ----
    if (pathname === "/api/team/trash" && method === "GET") {
      return this.handleTrashList(user, url);
    }
    const trashItem = pathname.match(/^\/api\/team\/trash\/(personal|shared)\/([^/]+?)(?:\/(restore))?$/);
    if (trashItem) {
      const scope = trashItem[1];
      const id = safeDecode(trashItem[2]);
      const action = trashItem[3] || null;
      if (action === "restore" && method === "POST") return this.handleTrashRestore(user, scope, id);
      if (!action && method === "DELETE") return this.handleTrashPurge(user, scope, id);
    }

    // ---- Cribs ----
    if (pathname === "/api/team/cribs" && method === "GET") {
      const teamId = (url.searchParams.get("teamId") || "").trim();
      if (!teamId) throw fail(400, "team_id_required", "teamId is required.");
      this.requireMember(teamId, user.id);
      const row = this.db.prepare("SELECT * FROM team_cribs WHERE team_id = ?").get(teamId);
      let crib = null;
      if (row) {
        try {
          crib = JSON.parse(row.payload_json);
        } catch {
          crib = null;
        }
      }
      return jsonResponse({
        teamId,
        crib,
        payload: crib,
        updatedBy: row?.updated_by || null,
        updatedByName: row?.updated_by_name || null,
        updatedAt: row?.updated_at || null,
      });
    }
    if (pathname === "/api/team/cribs" && method === "PUT") {
      return this.handleCribPut(user, await body(this.maxJsonBodyBytes), url);
    }

    // ---- Files ----
    if (pathname === "/api/team/files" && method === "GET") return this.handleListFiles(user, url);
    if (pathname === "/api/team/files" && method === "POST") {
      return this.handleCreateFile(user, await body(this.maxJsonBodyBytes));
    }

    const verMatch = pathname.match(
      /^\/api\/team\/files\/(personal|shared)\/([^/]+)\/versions(?:\/(\d+)(?:\/(restore))?)?$/,
    );
    if (verMatch) {
      return this.handleVersions(user, method, verMatch, body);
    }

    const m = pathname.match(/^\/api\/team\/files\/(personal|shared)\/([^/]+?)(?:\/(move|copy|lock|unlock))?$/);
    if (m) {
      const scope = m[1];
      const id = safeDecode(m[2]);
      const action = m[3] || null;
      if (!action && method === "GET") {
        const { row } = this.loadAccessibleFile(scope, id, user.id);
        return jsonResponse({ file: rowToFile(row, true) });
      }
      if (!action && method === "PUT") {
        return this.handleUpdateFile(user, scope, id, body);
      }
      if (!action && method === "DELETE") return this.handleDeleteFile(user, scope, id, flag);
      if (action === "lock" && method === "POST") return this.handleLock(user, scope, id, await body());
      if (action === "unlock" && method === "POST") return this.handleUnlock(user, scope, id, await body());
      if (action === "move" && method === "POST") return this.handleMoveFile(user, scope, id, await body());
      if (action === "copy" && method === "POST") return this.handleCopyFile(user, scope, id, await body());
    }

    return null;
  }

  // -------------------------------------------------------------------------
  // Folders
  // -------------------------------------------------------------------------

  folderScopeArgs(b, user) {
    const scope = String(b.scope || "personal");
    if (!VALID_SCOPES.has(scope)) throw fail(400, "invalid_scope");
    let teamId = null;
    if (scope === "shared") {
      teamId = typeof b.teamId === "string" ? b.teamId.trim() : "";
      if (!teamId) throw fail(400, "team_id_required", "teamId is required for shared folders.");
      this.requireWriter(teamId, user.id);
    }
    return { scope, teamId };
  }

  handleFolderCreate(user, b) {
    const { scope, teamId } = this.folderScopeArgs(b, user);
    const folderPath = cleanFolder(b.path);
    if (!folderPath) throw fail(400, "invalid_folder_path", "Folder path cannot be empty.");
    const now = new Date().toISOString();
    const ownerId = scope === "personal" ? user.id : null;
    const ensured = this.tx(() => this.ensureFolderHierarchy(scope, ownerId, teamId, folderPath, user.id, now));
    const targetFolder = ensured[ensured.length - 1] || null;
    this.broadcastScoped(scope, ownerId, teamId, {
      type: WS_EVENTS.FOLDER_CREATED,
      scope,
      teamId: scope === "shared" ? teamId : null,
      folder: targetFolder,
      folders: ensured,
      by: user,
    });
    return jsonResponse({ folder: targetFolder, folders: ensured }, 201);
  }

  handleFolderRename(user, b) {
    const scope = String(b.scope || "personal");
    const targetScope = String(b.targetScope || scope);
    if (!VALID_SCOPES.has(scope) || !VALID_SCOPES.has(targetScope)) throw fail(400, "invalid_scope");
    let teamId = null;
    let srcMembership = null;
    if (scope === "shared") {
      teamId = typeof b.teamId === "string" ? b.teamId.trim() : "";
      if (!teamId) throw fail(400, "team_id_required", "teamId is required for shared folders.");
      srcMembership = this.requireWriter(teamId, user.id);
    }
    let targetTeamId = null;
    if (targetScope === "shared") {
      targetTeamId =
        (typeof b.targetTeamId === "string" && b.targetTeamId.trim()) || (scope === "shared" ? teamId : null) || null;
      if (!targetTeamId) {
        throw fail(400, "team_id_required", "targetTeamId is required when moving folder to shared scope.");
      }
      this.requireWriter(targetTeamId, user.id);
    }
    const oldPath = cleanFolder(b.oldPath);
    const newPath = cleanFolder(b.newPath);
    if (!oldPath || !newPath) {
      throw fail(400, "invalid_folder_path", "Both oldPath and newPath must be non-empty folder paths.");
    }
    const scopeOrTeamChanged = scope !== targetScope || (teamId || null) !== (targetTeamId || null);
    if (!scopeOrTeamChanged && (newPath === oldPath || newPath.startsWith(`${oldPath}/`))) {
      throw fail(400, "invalid_folder_move", "Cannot rename or move a folder into itself.");
    }

    const srcDbOwner = scope === "personal" ? user.id : "";
    const srcDbTeam = scope === "shared" ? teamId : "";
    const dstFileOwner = targetScope === "personal" ? user.id : null;
    const likePattern = subfolderLikePattern(oldPath);

    const affectedFiles =
      scope === "personal"
        ? this.db
            .prepare(
              `SELECT * FROM team_files
               WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL
                 AND (folder = ? OR folder LIKE ? ESCAPE '\\')`,
            )
            .all(user.id, oldPath, likePattern)
        : this.db
            .prepare(
              `SELECT * FROM team_files
               WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL
                 AND (folder = ? OR folder LIKE ? ESCAPE '\\')`,
            )
            .all(teamId, oldPath, likePattern);

    if (scope === "shared" && scopeOrTeamChanged) {
      for (const fileRow of affectedFiles) {
        this.checkEditLock(this.expireStaleLock(fileRow), user, srcMembership, b.forceUnlock === true);
      }
    }
    if (scopeOrTeamChanged && affectedFiles.length > 0) {
      if (targetScope === "shared") this.assertSharedQuota(targetTeamId, affectedFiles.length);
      else this.assertPersonalQuota(user.id, affectedFiles.length);
    }

    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);
    const { updatedFolders, updatedFileIds } = this.tx(() => {
      const existingFolders = this.db
        .prepare(
          `SELECT * FROM team_folders
           WHERE scope = ? AND owner_id = ? AND team_id = ?
             AND (path = ? OR path LIKE ? ESCAPE '\\')
           ORDER BY path ASC`,
        )
        .all(scope, srcDbOwner, srcDbTeam, oldPath, likePattern);
      const ensuredTarget = this.ensureFolderHierarchy(targetScope, dstFileOwner, targetTeamId, newPath, user.id, now);
      const folderDtos = new Map();
      for (const f of ensuredTarget) folderDtos.set(f.path, f);
      for (const fRow of existingFolders) {
        const nextPath = rebaseFolderPath(fRow.path, oldPath, newPath);
        this.db.prepare("DELETE FROM team_folders WHERE id = ?").run(fRow.id);
        for (const dto of this.ensureFolderHierarchy(targetScope, dstFileOwner, targetTeamId, nextPath, user.id, now)) {
          folderDtos.set(dto.path, dto);
        }
      }
      const movedIds = [];
      for (const fileRow of affectedFiles) {
        const nextFolder = rebaseFolderPath(fileRow.folder, oldPath, newPath);
        if (scopeOrTeamChanged) {
          this.db
            .prepare(
              `UPDATE team_files
               SET scope = ?, owner_id = ?, team_id = ?, folder = ?, updated_by_json = ?, updated_at = ?,
                   locked_by = NULL, locked_by_name = NULL, locked_at = NULL
               WHERE id = ?`,
            )
            .run(targetScope, dstFileOwner, targetTeamId, nextFolder, userJson, now, fileRow.id);
        } else {
          this.db
            .prepare(
              `UPDATE team_files SET scope = ?, owner_id = ?, team_id = ?, folder = ?, updated_by_json = ?, updated_at = ?
               WHERE id = ?`,
            )
            .run(targetScope, dstFileOwner, targetTeamId, nextFolder, userJson, now, fileRow.id);
        }
        for (const dto of this.ensureFolderHierarchy(targetScope, dstFileOwner, targetTeamId, nextFolder, user.id, now)) {
          folderDtos.set(dto.path, dto);
        }
        movedIds.push(fileRow.id);
      }
      return {
        updatedFolders: Array.from(folderDtos.values()).sort((a, c) => a.path.localeCompare(c.path)),
        updatedFileIds: movedIds,
      };
    });

    const updatedFileMetas = updatedFileIds
      .map((fid) => this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(fid))
      .filter(Boolean)
      .map((r) => rowToFile(r, false));
    const targetFolderDto = updatedFolders.find((f) => f.path === newPath) || null;

    if (scopeOrTeamChanged) {
      this.broadcastScoped(scope, scope === "personal" ? user.id : null, teamId, {
        type: WS_EVENTS.FOLDER_DELETED,
        scope,
        teamId: scope === "shared" ? teamId : null,
        path: oldPath,
        mode: "move",
        affectedFileIds: updatedFileIds,
        movedTo: { scope: targetScope, teamId: targetTeamId, path: newPath },
        by: user,
      });
      if (scope === "shared" && teamId) this.clearFilePresence(teamId, updatedFileIds);
      this.broadcastScoped(targetScope, dstFileOwner, targetTeamId, {
        type: WS_EVENTS.FOLDER_UPDATED,
        scope: targetScope,
        teamId: targetScope === "shared" ? targetTeamId : null,
        sourceScope: scope,
        sourceTeamId: scope === "shared" ? teamId : null,
        targetScope,
        targetTeamId: targetScope === "shared" ? targetTeamId : null,
        oldPath,
        newPath,
        folder: targetFolderDto,
        folders: updatedFolders,
        movedFileCount: updatedFileMetas.length,
        files: updatedFileMetas,
        by: user,
      });
    } else {
      this.broadcastScoped(scope, scope === "personal" ? user.id : null, teamId, {
        type: WS_EVENTS.FOLDER_UPDATED,
        scope,
        teamId: scope === "shared" ? teamId : null,
        targetScope,
        targetTeamId: targetScope === "shared" ? targetTeamId : null,
        oldPath,
        newPath,
        folder: targetFolderDto,
        folders: updatedFolders,
        movedFileCount: updatedFileMetas.length,
        files: updatedFileMetas,
        by: user,
      });
    }

    return jsonResponse({
      ok: true,
      scope: targetScope,
      teamId: targetScope === "shared" ? targetTeamId : null,
      oldPath,
      newPath,
      folder: targetFolderDto,
      folders: updatedFolders,
      movedFileCount: updatedFileMetas.length,
      files: updatedFileMetas,
    });
  }

  handleFolderDelete(user, b, url) {
    const scope = String(b.scope || url.searchParams.get("scope") || "personal");
    if (!VALID_SCOPES.has(scope)) throw fail(400, "invalid_scope");
    let teamId = null;
    let membership = null;
    if (scope === "shared") {
      teamId = String(b.teamId || url.searchParams.get("teamId") || "").trim();
      if (!teamId) throw fail(400, "team_id_required", "teamId is required for shared folders.");
      membership = this.requireWriter(teamId, user.id);
    }
    const folderPath = cleanFolder(b.path ?? url.searchParams.get("path") ?? "");
    if (!folderPath) throw fail(400, "invalid_folder_path", "Folder path cannot be empty.");
    const modeRaw = String(b.mode || url.searchParams.get("mode") || "move_to_parent").trim().toLowerCase();
    if (modeRaw !== "move_to_parent" && modeRaw !== "trash") {
      throw fail(400, "invalid_mode", "mode must be 'move_to_parent' or 'trash'.");
    }
    const parentPath = getParentFolder(folderPath);
    const dbOwner = scope === "personal" ? user.id : "";
    const dbTeam = scope === "shared" ? teamId : "";
    const ownerId = scope === "personal" ? user.id : null;
    const likePattern = subfolderLikePattern(folderPath);
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);

    if (scope === "shared" && modeRaw === "trash") {
      const lockedInFolder = this.db
        .prepare(
          `SELECT * FROM team_files
           WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL
             AND locked_by IS NOT NULL AND locked_by != ?
             AND (folder = ? OR folder LIKE ? ESCAPE '\\')
           LIMIT 1`,
        )
        .get(teamId, user.id, folderPath, likePattern);
      if (lockedInFolder) {
        const forceUnlock =
          b.forceUnlock === true ||
          url.searchParams.get("forceUnlock") === "1" ||
          url.searchParams.get("forceUnlock") === "true";
        this.checkEditLock(this.expireStaleLock(lockedInFolder), user, membership, forceUnlock);
      }
    }

    const affectedFileIds = this.tx(() => {
      this.db
        .prepare(
          `DELETE FROM team_folders
           WHERE scope = ? AND owner_id = ? AND team_id = ?
             AND (path = ? OR path LIKE ? ESCAPE '\\')`,
        )
        .run(scope, dbOwner, dbTeam, folderPath, likePattern);
      const fileRows =
        scope === "personal"
          ? this.db
              .prepare(
                `SELECT id FROM team_files
                 WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL
                   AND (folder = ? OR folder LIKE ? ESCAPE '\\')`,
              )
              .all(user.id, folderPath, likePattern)
          : this.db
              .prepare(
                `SELECT id FROM team_files
                 WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL
                   AND (folder = ? OR folder LIKE ? ESCAPE '\\')`,
              )
              .all(teamId, folderPath, likePattern);
      const ids = fileRows.map((r) => r.id);
      if (ids.length > 0) {
        if (modeRaw === "trash") {
          for (const fid of ids) {
            this.db
              .prepare(
                `UPDATE team_files
                 SET deleted_at = ?, deleted_by = ?, deleted_by_name = ?,
                     locked_by = NULL, locked_by_name = NULL, locked_at = NULL
                 WHERE id = ?`,
              )
              .run(now, user.id, user.name, fid);
          }
        } else {
          if (parentPath) this.ensureFolderHierarchy(scope, ownerId, teamId, parentPath, user.id, now);
          for (const fid of ids) {
            this.db
              .prepare("UPDATE team_files SET folder = ?, updated_by_json = ?, updated_at = ? WHERE id = ?")
              .run(parentPath, userJson, now, fid);
          }
        }
      }
      return ids;
    });

    this.broadcastScoped(scope, ownerId, teamId, {
      type: WS_EVENTS.FOLDER_DELETED,
      scope,
      teamId: scope === "shared" ? teamId : null,
      path: folderPath,
      parentPath,
      mode: modeRaw,
      affectedFileIds,
      by: user,
    });
    if (modeRaw === "trash" && scope === "shared" && teamId) this.clearFilePresence(teamId, affectedFileIds);

    return jsonResponse({
      ok: true,
      scope,
      teamId: scope === "shared" ? teamId : null,
      path: folderPath,
      parentPath,
      mode: modeRaw,
      affectedFileIds,
    });
  }

  // -------------------------------------------------------------------------
  // Trash
  // -------------------------------------------------------------------------

  handleTrashList(user, url) {
    const teamId = (url.searchParams.get("teamId") || "").trim() || null;
    let sharedRows = [];
    if (teamId) {
      this.requireMember(teamId, user.id);
      sharedRows = this.db
        .prepare(
          "SELECT * FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NOT NULL ORDER BY deleted_at DESC",
        )
        .all(teamId);
    } else {
      sharedRows = this.db
        .prepare(
          `SELECT tf.* FROM team_files tf
           JOIN team_members tm ON tm.team_id = tf.team_id AND tm.user_id = ?
           WHERE tf.scope = 'shared' AND tf.deleted_at IS NOT NULL
           ORDER BY tf.deleted_at DESC`,
        )
        .all(user.id);
    }
    const personalRows = this.db
      .prepare(
        "SELECT * FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NOT NULL ORDER BY deleted_at DESC",
      )
      .all(user.id);
    const personal = personalRows.map((r) => rowToFile(r, false));
    const shared = sharedRows.map((r) => rowToFile(r, false));
    const files = [...personal, ...shared].sort((a, b) => String(b.deletedAt || "").localeCompare(String(a.deletedAt || "")));
    return jsonResponse({ personal, shared, files, teamId });
  }

  handleTrashRestore(user, scope, id) {
    const { row, membership } = this.loadAccessibleFile(scope, id, user.id, { onlyDeleted: true });
    if (scope === "shared" && !this.hasWrite(membership)) throw viewerReadOnly();
    if (scope === "shared") this.assertSharedQuota(row.team_id);
    else this.assertPersonalQuota(user.id);
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);
    this.tx(() => {
      this.db
        .prepare(
          `UPDATE team_files
           SET deleted_at = NULL, deleted_by = NULL, deleted_by_name = NULL, updated_by_json = ?, updated_at = ?
           WHERE id = ?`,
        )
        .run(userJson, now, id);
      if (row.folder) this.ensureFolderHierarchy(scope, row.owner_id, row.team_id, row.folder, user.id, now);
    });
    const restored = rowToFile(this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
    this.broadcastFileEvent(WS_EVENTS.FILE_CREATED, scope, row.owner_id, row.team_id, restored, user, "Restored from Trash");
    return jsonResponse({ file: restored });
  }

  handleTrashPurge(user, scope, id) {
    const { row, membership } = this.loadAccessibleFile(scope, id, user.id, { onlyDeleted: true });
    if (scope === "shared" && !this.hasWrite(membership)) throw viewerReadOnly();
    this.tx(() => {
      this.db.prepare("DELETE FROM file_versions WHERE file_id = ?").run(id);
      this.db.prepare("DELETE FROM team_files WHERE id = ?").run(id);
    });
    return jsonResponse({ ok: true, id, scope, teamId: row.team_id || null, permanent: true });
  }

  // -------------------------------------------------------------------------
  // Cribs
  // -------------------------------------------------------------------------

  handleCribPut(user, b, url) {
    const teamId = String(b.teamId || url.searchParams.get("teamId") || "").trim();
    if (!teamId) throw fail(400, "team_id_required", "teamId is required.");
    this.requireWriter(teamId, user.id, "Viewers have read-only access to team tool cribs.");
    const cribPayload = b.crib !== undefined ? b.crib : b.payload;
    if (
      cribPayload === undefined ||
      cribPayload === null ||
      typeof cribPayload !== "object" ||
      Array.isArray(cribPayload)
    ) {
      throw fail(400, "invalid_crib", "crib payload must be a JSON object.");
    }
    const payloadJson = JSON.stringify(cribPayload);
    if (utf8ByteLength(payloadJson) > this.quotas.maxFileBytes) {
      throw fail(413, "crib_too_large", `Tool crib exceeds maximum size of ${this.quotas.maxFileBytes} bytes.`);
    }
    const now = new Date().toISOString();
    this.db
      .prepare(
        `INSERT INTO team_cribs (team_id, payload_json, updated_by, updated_by_name, updated_at)
         VALUES (?, ?, ?, ?, ?)
         ON CONFLICT(team_id) DO UPDATE SET
           payload_json = excluded.payload_json,
           updated_by = excluded.updated_by,
           updated_by_name = excluded.updated_by_name,
           updated_at = excluded.updated_at`,
      )
      .run(teamId, payloadJson, user.id, user.name, now);
    this.broadcastScoped("shared", null, teamId, {
      type: WS_EVENTS.CRIB_UPDATED,
      teamId,
      crib: cribPayload,
      payload: cribPayload,
      updatedBy: user.id,
      updatedByName: user.name,
      updatedAt: now,
      by: user,
    });
    return jsonResponse({
      teamId,
      crib: cribPayload,
      payload: cribPayload,
      updatedBy: user.id,
      updatedByName: user.name,
      updatedAt: now,
    });
  }

  // -------------------------------------------------------------------------
  // Files
  // -------------------------------------------------------------------------

  handleListFiles(user, url) {
    const teamId = (url.searchParams.get("teamId") || "").trim() || null;
    this.sweepExpiredLocks();
    let sharedRows = [];
    if (teamId) {
      this.requireMember(teamId, user.id);
      sharedRows = this.db
        .prepare(
          "SELECT * FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL ORDER BY updated_at DESC",
        )
        .all(teamId);
    }
    const personalRows = this.db
      .prepare(
        "SELECT * FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL ORDER BY updated_at DESC",
      )
      .all(user.id);
    return jsonResponse({
      personal: personalRows.map((r) => rowToFile(r, false)),
      shared: sharedRows.map((r) => rowToFile(r, false)),
      folders: this.listMergedFolders(user.id, teamId, personalRows, sharedRows),
      teamId,
    });
  }

  handleCreateFile(user, b) {
    const scope = String(b.scope || "personal");
    if (!VALID_SCOPES.has(scope)) throw fail(400, "invalid_scope");
    let teamId = null;
    if (scope === "shared") {
      teamId = typeof b.teamId === "string" ? b.teamId.trim() : "";
      if (!teamId) throw fail(400, "team_id_required", "teamId is required for shared files.");
      this.requireWriter(teamId, user.id);
      this.assertSharedQuota(teamId);
    } else {
      this.assertPersonalQuota(user.id);
    }
    const name = cleanName(b.name);
    const folder = cleanFolder(b.folder || "");
    const source = typeof b.source === "string" ? b.source : "";
    if (utf8ByteLength(source) > this.quotas.maxFileBytes) {
      throw fail(413, "source_too_large", `File exceeds maximum size of ${this.quotas.maxFileBytes} bytes.`);
    }
    const id = crypto.randomUUID();
    const now = new Date().toISOString();
    const ownerId = scope === "personal" ? user.id : null;
    const userJson = JSON.stringify(user);
    const note = typeof b.note === "string" && b.note.trim() ? b.note.trim().slice(0, 200) : "Initial version";
    this.tx(() => {
      this.db
        .prepare(
          `INSERT INTO team_files (id, scope, owner_id, team_id, folder, name, source, flavor, material, version, created_by_json, updated_by_json, created_at, updated_at)
           VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, 1, ?, ?, ?, ?)`,
        )
        .run(id, scope, ownerId, teamId, folder, name, source, b.flavor || null, b.material || null, userJson, userJson, now, now);
      if (folder) this.ensureFolderHierarchy(scope, ownerId, teamId, folder, user.id, now);
      this.recordFileVersion(id, 1, name, folder, source, note, userJson, now);
    });
    const created = rowToFile(this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
    this.broadcastFileEvent(WS_EVENTS.FILE_CREATED, scope, ownerId, teamId, created, user, note);
    return jsonResponse({ file: created }, 201);
  }

  async handleUpdateFile(user, scope, id, body) {
    const { row, membership } = this.loadAccessibleFile(scope, id, user.id);
    if (scope === "shared" && !this.hasWrite(membership)) throw viewerReadOnly();
    const b = await body(this.maxJsonBodyBytes);
    const lockCheck = this.checkEditLock(row, user, membership, b.forceUnlock === true);
    const expectedVersion = b.expectedVersion != null ? Number(b.expectedVersion) : null;
    if (expectedVersion !== null && b.force !== true && Number(row.version) !== expectedVersion) {
      return jsonResponse({ error: "conflict", current: rowToFile(row, true) }, 409);
    }
    let name = row.name;
    let folder = row.folder || "";
    if (b.name !== undefined) name = cleanName(b.name);
    if (b.folder !== undefined) folder = cleanFolder(b.folder);
    const source = typeof b.source === "string" ? b.source : row.source;
    if (utf8ByteLength(source) > this.quotas.maxFileBytes) {
      throw fail(413, "source_too_large", `File exceeds maximum size of ${this.quotas.maxFileBytes} bytes.`);
    }
    const flavor = b.flavor !== undefined ? b.flavor : row.flavor;
    const material = b.material !== undefined ? b.material : row.material;
    const note = typeof b.note === "string" && b.note.trim() ? b.note.trim().slice(0, 200) : null;
    const nextVersion = Number(row.version) + 1;
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);
    this.tx(() => {
      this.db
        .prepare(
          `UPDATE team_files
           SET name = ?, folder = ?, source = ?, flavor = ?, material = ?, version = ?, updated_by_json = ?, updated_at = ?
               ${lockCheck.clearedLock ? ", locked_by = NULL, locked_by_name = NULL, locked_at = NULL" : ""}
           WHERE id = ?`,
        )
        .run(name, folder, source, flavor, material, nextVersion, userJson, now, id);
      if (folder) this.ensureFolderHierarchy(scope, row.owner_id, row.team_id, folder, user.id, now);
      this.recordFileVersion(id, nextVersion, name, folder, source, note, userJson, now);
    });
    const updated = rowToFile(this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
    if (lockCheck.clearedLock) this.broadcastFileLock(row.team_id, id, null, null, null, user);
    this.broadcastFileEvent(WS_EVENTS.FILE_UPDATED, scope, row.owner_id, row.team_id, updated, user, note);
    return jsonResponse({ file: updated });
  }

  handleDeleteFile(user, scope, id, flag) {
    const { row, membership } = this.loadAccessibleFile(scope, id, user.id);
    if (scope === "shared" && !this.hasWrite(membership)) throw viewerReadOnly();
    this.checkEditLock(row, user, membership, flag("forceUnlock"));
    const permanent = flag("permanent");
    const now = new Date().toISOString();
    if (permanent) {
      this.tx(() => {
        this.db.prepare("DELETE FROM file_versions WHERE file_id = ?").run(id);
        this.db.prepare("DELETE FROM team_files WHERE id = ?").run(id);
      });
    } else {
      this.db
        .prepare(
          `UPDATE team_files
           SET deleted_at = ?, deleted_by = ?, deleted_by_name = ?,
               locked_by = NULL, locked_by_name = NULL, locked_at = NULL
           WHERE id = ?`,
        )
        .run(now, user.id, user.name, id);
    }
    this.broadcastScoped(scope, row.owner_id, row.team_id, {
      type: WS_EVENTS.FILE_DELETED,
      scope,
      teamId: scope === "shared" ? row.team_id || null : null,
      id,
      trashed: !permanent,
      by: user,
    });
    if (scope === "shared" && row.team_id) this.clearFilePresence(row.team_id, id);
    return jsonResponse({
      ok: true,
      id,
      scope,
      teamId: row.team_id || null,
      trashed: !permanent,
      deletedAt: permanent ? null : now,
    });
  }

  async handleVersions(user, method, verMatch, body) {
    const scope = verMatch[1];
    const id = safeDecode(verMatch[2]);
    const verStr = verMatch[3] || null;
    const verAction = verMatch[4] || null;
    const { row, membership } = this.loadAccessibleFile(scope, id, user.id);

    if (!verStr && method === "GET") {
      const rows = this.db
        .prepare(
          `SELECT version, name, folder, source, note, updated_by_json, created_at
           FROM file_versions WHERE file_id = ? ORDER BY version DESC, id DESC`,
        )
        .all(id);
      return jsonResponse({
        versions: rows.map((r) => ({
          version: Number(r.version),
          name: r.name,
          folder: r.folder || "",
          note: r.note || null,
          updatedBy: parseUserJson(r.updated_by_json),
          createdAt: r.created_at,
          sizeBytes: utf8ByteLength(r.source || ""),
        })),
      });
    }

    if (verStr && !verAction && method === "GET") {
      const verNum = Number(verStr);
      if (!Number.isInteger(verNum) || verNum < 1) throw fail(400, "invalid_version");
      const snap = this.db
        .prepare(
          `SELECT version, name, folder, source, note, updated_by_json, created_at
           FROM file_versions WHERE file_id = ? AND version = ? ORDER BY id DESC LIMIT 1`,
        )
        .get(id, verNum);
      if (!snap) throw fail(404, "version_not_found");
      return jsonResponse({
        version: {
          version: Number(snap.version),
          name: snap.name,
          folder: snap.folder || "",
          source: snap.source,
          note: snap.note || null,
          updatedBy: parseUserJson(snap.updated_by_json),
          createdAt: snap.created_at,
        },
      });
    }

    if (verStr && verAction === "restore" && method === "POST") {
      if (scope === "shared" && !this.hasWrite(membership)) throw viewerReadOnly();
      const b = await body();
      const lockCheck = this.checkEditLock(row, user, membership, b.forceUnlock === true);
      const verNum = Number(verStr);
      if (!Number.isInteger(verNum) || verNum < 1) throw fail(400, "invalid_version");
      const snap = this.db
        .prepare(
          `SELECT version, name, folder, source FROM file_versions
           WHERE file_id = ? AND version = ? ORDER BY id DESC LIMIT 1`,
        )
        .get(id, verNum);
      if (!snap) throw fail(404, "version_not_found");
      const nextVersion = Number(row.version) + 1;
      const now = new Date().toISOString();
      const userJson = JSON.stringify(user);
      const restoreNote = `Restored from v${verNum}`;
      this.tx(() => {
        this.db
          .prepare(
            `UPDATE team_files
             SET name = ?, folder = ?, source = ?, version = ?, updated_by_json = ?, updated_at = ?
                 ${lockCheck.clearedLock ? ", locked_by = NULL, locked_by_name = NULL, locked_at = NULL" : ""}
             WHERE id = ?`,
          )
          .run(snap.name, snap.folder || "", snap.source, nextVersion, userJson, now, id);
        if (snap.folder) this.ensureFolderHierarchy(scope, row.owner_id, row.team_id, snap.folder, user.id, now);
        this.recordFileVersion(id, nextVersion, snap.name, snap.folder || "", snap.source, restoreNote, userJson, now);
      });
      const restored = rowToFile(this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
      if (lockCheck.clearedLock) this.broadcastFileLock(row.team_id, id, null, null, null, user);
      this.broadcastFileEvent(WS_EVENTS.FILE_UPDATED, scope, row.owner_id, row.team_id, restored, user, restoreNote);
      return jsonResponse({ file: restored });
    }
    return null;
  }

  handleLock(user, scope, id, b) {
    if (scope !== "shared") {
      throw fail(400, "shared_scope_required", "Edit locks are only supported on shared team files.");
    }
    const { row, membership } = this.loadAccessibleFile(scope, id, user.id);
    if (!canLock(membership.role)) throw viewerReadOnly("Viewers cannot lock files for editing.");
    if (row.locked_by && row.locked_by !== user.id) {
      if (!(b.force === true && canForceUnlock(membership.role))) {
        throw new ApiError(423, {
          error: "file_locked",
          message: `File is already locked by ${row.locked_by_name || "another user"}.`,
          lockedBy: row.locked_by,
          lockedByName: row.locked_by_name || null,
          lockedAt: row.locked_at || null,
        });
      }
    }
    // Re-acquiring your own lock doubles as a heartbeat (refreshes `lockedAt` for TTL expiry).
    const now = new Date().toISOString();
    this.db
      .prepare("UPDATE team_files SET locked_by = ?, locked_by_name = ?, locked_at = ? WHERE id = ?")
      .run(user.id, user.name, now, id);
    const updated = rowToFile(this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), false);
    this.broadcastFileLock(row.team_id, id, user.id, user.name, now, user);
    this.scheduleAlarm();
    return jsonResponse({
      ok: true,
      file: updated,
      lock: {
        userId: user.id,
        lockedBy: user.id,
        name: user.name,
        lockedByName: user.name,
        lockedAt: now,
        ...(this.lockTtlMs > 0 ? { expiresAt: new Date(Date.parse(now) + this.lockTtlMs).toISOString() } : {}),
      },
    });
  }

  handleUnlock(user, scope, id, b) {
    if (scope !== "shared") {
      throw fail(400, "shared_scope_required", "Edit locks are only supported on shared team files.");
    }
    const { row, membership } = this.loadAccessibleFile(scope, id, user.id);
    if (!canLock(membership.role)) throw viewerReadOnly("Viewers cannot unlock files.");
    if (row.locked_by && row.locked_by !== user.id) {
      if (!(b.force === true && canForceUnlock(membership.role))) {
        throw fail(403, "lock_owner_required", "Only the lock holder or a team owner/admin can unlock this file.");
      }
    }
    this.db
      .prepare("UPDATE team_files SET locked_by = NULL, locked_by_name = NULL, locked_at = NULL WHERE id = ?")
      .run(id);
    const updated = rowToFile(this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), false);
    this.broadcastFileLock(row.team_id, id, null, null, null, user);
    return jsonResponse({ ok: true, file: updated, lock: null });
  }

  /** Resolve + authorise the destination for move/copy. */
  resolveTarget(user, scope, row, b, verb) {
    const targetScope = String(b.targetScope || scope);
    if (!VALID_SCOPES.has(targetScope)) throw fail(400, "invalid_target_scope");
    let targetTeamId = null;
    if (targetScope === "shared") {
      targetTeamId =
        (typeof b.targetTeamId === "string" && b.targetTeamId.trim()) || (scope === "shared" ? row.team_id : null) || null;
      if (!targetTeamId) {
        throw fail(400, "team_id_required", `targetTeamId is required when ${verb} to shared scope.`);
      }
      this.requireWriter(targetTeamId, user.id);
    }
    return { targetScope, targetTeamId };
  }

  handleMoveFile(user, scope, id, b) {
    const { row, membership } = this.loadAccessibleFile(scope, id, user.id);
    if (scope === "shared" && !this.hasWrite(membership)) throw viewerReadOnly();
    const lockCheck = this.checkEditLock(row, user, membership, b.forceUnlock === true);
    const { targetScope, targetTeamId } = this.resolveTarget(user, scope, row, b, "moving");
    if (targetScope === "shared") {
      if (scope !== "shared" || row.team_id !== targetTeamId) this.assertSharedQuota(targetTeamId);
    } else if (scope !== "personal") {
      this.assertPersonalQuota(user.id);
    }
    let targetName = row.name;
    let targetFolder = row.folder || "";
    if (b.targetName !== undefined) targetName = cleanName(b.targetName);
    if (b.targetFolder !== undefined) targetFolder = cleanFolder(b.targetFolder);
    const newOwnerId = targetScope === "personal" ? user.id : null;
    const nextVersion = Number(row.version) + 1;
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);
    const scopeOrTeamChanged = scope !== targetScope || (row.team_id || null) !== targetTeamId;
    const moveNote =
      scope !== targetScope
        ? `Moved from ${scope} to ${targetScope}`
        : targetTeamId !== row.team_id
          ? "Moved between teams"
          : "Moved";
    this.tx(() => {
      this.db
        .prepare(
          `UPDATE team_files
           SET scope = ?, owner_id = ?, team_id = ?, folder = ?, name = ?, version = ?, updated_by_json = ?, updated_at = ?
               ${scopeOrTeamChanged || lockCheck.clearedLock ? ", locked_by = NULL, locked_by_name = NULL, locked_at = NULL" : ""}
           WHERE id = ?`,
        )
        .run(targetScope, newOwnerId, targetTeamId, targetFolder, targetName, nextVersion, userJson, now, id);
      if (targetFolder) this.ensureFolderHierarchy(targetScope, newOwnerId, targetTeamId, targetFolder, user.id, now);
      this.recordFileVersion(id, nextVersion, targetName, targetFolder, row.source, moveNote, userJson, now);
    });
    const moved = rowToFile(this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
    if (scopeOrTeamChanged) {
      this.broadcastScoped(scope, row.owner_id, row.team_id, {
        type: WS_EVENTS.FILE_DELETED,
        scope,
        teamId: scope === "shared" ? row.team_id || null : null,
        id,
        by: user,
      });
      if (scope === "shared" && row.team_id) this.clearFilePresence(row.team_id, id);
      this.broadcastFileEvent(WS_EVENTS.FILE_CREATED, targetScope, newOwnerId, targetTeamId, moved, user, moveNote);
    } else {
      if (lockCheck.clearedLock) this.broadcastFileLock(row.team_id, id, null, null, null, user);
      this.broadcastFileEvent(WS_EVENTS.FILE_UPDATED, targetScope, newOwnerId, targetTeamId, moved, user, moveNote);
    }
    return jsonResponse({ file: moved });
  }

  handleCopyFile(user, scope, id, b) {
    const { row } = this.loadAccessibleFile(scope, id, user.id);
    const { targetScope, targetTeamId } = this.resolveTarget(user, scope, row, b, "copying");
    if (targetScope === "shared") this.assertSharedQuota(targetTeamId);
    else this.assertPersonalQuota(user.id);
    let targetName = row.name;
    let targetFolder = row.folder || "";
    const hasExplicitName = b.targetName !== undefined && String(b.targetName).trim() !== "";
    if (hasExplicitName) targetName = cleanName(b.targetName);
    if (b.targetFolder !== undefined) targetFolder = cleanFolder(b.targetFolder);
    const newOwnerId = targetScope === "personal" ? user.id : null;
    if (!hasExplicitName) {
      targetName = buildCollisionSafeCopyName(
        targetName,
        this.getActiveFileNamesInFolder(targetScope, newOwnerId, targetTeamId, targetFolder),
      );
    }
    const newId = crypto.randomUUID();
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);
    const copyNote = `Copied from ${row.name}`;
    this.tx(() => {
      this.db
        .prepare(
          `INSERT INTO team_files (id, scope, owner_id, team_id, folder, name, source, flavor, material, version, created_by_json, updated_by_json, created_at, updated_at)
           VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, 1, ?, ?, ?, ?)`,
        )
        .run(newId, targetScope, newOwnerId, targetTeamId, targetFolder, targetName, row.source, row.flavor, row.material, userJson, userJson, now, now);
      if (targetFolder) this.ensureFolderHierarchy(targetScope, newOwnerId, targetTeamId, targetFolder, user.id, now);
      this.recordFileVersion(newId, 1, targetName, targetFolder, row.source, copyNote, userJson, now);
    });
    const copied = rowToFile(this.db.prepare("SELECT * FROM team_files WHERE id = ?").get(newId), true);
    this.broadcastFileEvent(WS_EVENTS.FILE_CREATED, targetScope, newOwnerId, targetTeamId, copied, user, copyNote);
    return jsonResponse({ file: copied }, 201);
  }

  // -------------------------------------------------------------------------
  // WebSocket (Hibernation API)
  // -------------------------------------------------------------------------

  /**
   * Upgrade `GET /api/team/ws[?teamId=...]`.
   * @param {Request} request
   * @param {{ id: string, email: string, name: string }} user
   * @param {URL} url
   */
  handleWebSocketUpgrade(request, user, url) {
    if ((request.headers.get("upgrade") || "").toLowerCase() !== "websocket") {
      return jsonResponse({ error: "upgrade_required" }, 426);
    }
    const queryTeamId = (url.searchParams.get("teamId") || "").trim();
    const initialTeamId = queryTeamId && this.isTeamMember(queryTeamId, user.id) ? queryTeamId : null;

    const pair =
      typeof this.env?.__createWebSocketPair === "function" ? this.env.__createWebSocketPair() : new WebSocketPair();
    const client = pair[0];
    const server = pair[1];
    this.ctx.acceptWebSocket(server);
    server.serializeAttachment({
      user: { id: user.id, email: user.email, name: user.name },
      activeTeamId: initialTeamId,
      openFileId: null,
      editing: false,
      editingLine: null,
      lastSeenAt: Date.now(),
      heartbeat: false,
    });
    this.safeSend(server, this.buildPresencePayload(initialTeamId));
    this.scheduleAlarm();

    if (typeof this.env?.__createWsUpgradeResponse === "function") return this.env.__createWsUpgradeResponse(client);
    return new Response(null, { status: 101, webSocket: client });
  }

  readAttachment(ws) {
    try {
      const att = ws.deserializeAttachment();
      if (att && typeof att === "object" && att.user && typeof att.user.id === "string") return att;
    } catch {
      // ignore
    }
    return null;
  }

  writeAttachment(ws, att) {
    try {
      ws.serializeAttachment(att);
    } catch {
      // socket may already be closed
    }
  }

  safeSend(ws, payload) {
    try {
      ws.send(typeof payload === "string" ? payload : JSON.stringify(payload));
      return true;
    } catch {
      return false;
    }
  }

  /** @returns {Array<{ ws: any, att: any }>} live sockets with a valid attachment */
  liveSockets() {
    const out = [];
    for (const ws of this.ctx.getWebSockets()) {
      const att = this.readAttachment(ws);
      if (att) out.push({ ws, att });
    }
    return out;
  }

  /**
   * @param {any} ws
   * @param {string | ArrayBuffer | Uint8Array} message
   */
  async webSocketMessage(ws, message) {
    const raw =
      typeof message === "string"
        ? message
        : textDecoder.decode(message instanceof Uint8Array ? message : new Uint8Array(message));
    let msg;
    try {
      msg = JSON.parse(raw);
    } catch {
      return;
    }
    if (!msg || typeof msg !== "object") return;
    const att = this.readAttachment(ws);
    if (!att) return;
    att.lastSeenAt = Date.now();

    if (msg.type === WS_CLIENT_MESSAGES.PING || msg.type === WS_CLIENT_MESSAGES.PONG) {
      att.heartbeat = true; // client speaks the app-level heartbeat -> eligible for zombie eviction
      this.writeAttachment(ws, att);
      if (msg.type === WS_CLIENT_MESSAGES.PING) this.safeSend(ws, { type: WS_EVENTS.PONG });
      return;
    }

    if (msg.type === WS_CLIENT_MESSAGES.TEAM_SUBSCRIBE) {
      const prevTeamId = att.activeTeamId;
      const nextTeamId = typeof msg.teamId === "string" && msg.teamId.trim() ? msg.teamId.trim() : null;
      if (!nextTeamId) {
        att.activeTeamId = null;
        att.openFileId = null;
        att.editing = false;
        att.editingLine = null;
        this.writeAttachment(ws, att);
        if (prevTeamId) this.broadcastPresence(prevTeamId);
        this.safeSend(ws, this.buildPresencePayload(null));
        return;
      }
      if (!this.isTeamMember(nextTeamId, att.user.id)) {
        this.writeAttachment(ws, att);
        this.safeSend(ws, { type: WS_EVENTS.ERROR, error: "forbidden", teamId: nextTeamId });
        return;
      }
      const changed = Boolean(prevTeamId && prevTeamId !== nextTeamId);
      if (changed) {
        att.openFileId = null;
        att.editing = false;
        att.editingLine = null;
      }
      att.activeTeamId = nextTeamId;
      this.writeAttachment(ws, att);
      if (changed) this.broadcastPresence(prevTeamId);
      this.safeSend(ws, this.buildPresencePayload(nextTeamId));
      return;
    }

    if (msg.type === WS_CLIENT_MESSAGES.PRESENCE_OPEN || msg.type === WS_CLIENT_MESSAGES.PRESENCE_EDITING) {
      this.writeAttachment(ws, att);
      const activeTeamId = att.activeTeamId;
      if (!activeTeamId || !this.isTeamMember(activeTeamId, att.user.id)) return;
      const msgTeamId = typeof msg.teamId === "string" && msg.teamId.trim() ? msg.teamId.trim() : activeTeamId;
      if (msgTeamId !== activeTeamId) return;
      const isShared = msg.scope === undefined || msg.scope === "shared";
      const nextFileId =
        isShared && typeof msg.fileId === "string" && msg.fileId.length > 0
          ? msg.fileId
          : msg.type === WS_CLIENT_MESSAGES.PRESENCE_EDITING && msg.fileId === undefined
            ? att.openFileId
            : null;
      att.openFileId = nextFileId;
      att.editing = Boolean(nextFileId && msg.editing);
      const lineNum = Number(msg.line);
      att.editingLine =
        nextFileId && msg.line != null && Number.isFinite(lineNum) && lineNum >= 1 ? Math.floor(lineNum) : null;
      this.writeAttachment(ws, att);
      this.broadcastPresence(activeTeamId);
      return;
    }

    if (msg.type === WS_CLIENT_MESSAGES.LOCK_HEARTBEAT) {
      // Lock holder keeps an advisory lock alive without an HTTP round-trip.
      if (typeof msg.fileId === "string" && att.activeTeamId) {
        const row = this.db
          .prepare("SELECT id, team_id, locked_by FROM team_files WHERE id = ? AND scope = 'shared' AND deleted_at IS NULL")
          .get(msg.fileId);
        if (row && row.team_id === att.activeTeamId && row.locked_by === att.user.id) {
          this.db.prepare("UPDATE team_files SET locked_at = ? WHERE id = ?").run(new Date().toISOString(), row.id);
        }
      }
      this.writeAttachment(ws, att);
      return;
    }

    this.writeAttachment(ws, att);
  }

  async webSocketClose(ws, code, reason) {
    const att = this.readAttachment(ws);
    try {
      ws.close(code >= 1000 && code < 5000 && ![1005, 1006, 1015].includes(code) ? code : 1000, reason);
    } catch {
      // ignore if already closed
    }
    if (att?.activeTeamId) this.broadcastPresence(att.activeTeamId, ws);
  }

  async webSocketError(ws) {
    const att = this.readAttachment(ws);
    try {
      ws.close(1011, "error");
    } catch {
      // ignore
    }
    if (att?.activeTeamId) this.broadcastPresence(att.activeTeamId, ws);
  }

  // ---- heartbeat / zombie eviction / lock expiry (Durable Object alarm) ----

  async scheduleAlarm() {
    const storage = this.ctx.storage;
    if (!storage || typeof storage.setAlarm !== "function") return;
    try {
      const existing = typeof storage.getAlarm === "function" ? await storage.getAlarm() : null;
      if (!existing) await storage.setAlarm(Date.now() + this.wsHeartbeatMs);
    } catch {
      // alarms are best-effort
    }
  }

  /**
   * Alarm tick: ping every socket, evict zombies and sweep expired locks.
   * Sockets that speak the heartbeat protocol (`{type:"ping"}`/`{type:"pong"}`) and stay silent for
   * two intervals are closed; sockets whose `send` throws are always closed.
   */
  async alarm() {
    const now = Date.now();
    const evicted = [];
    for (const { ws, att } of this.liveSockets()) {
      const silentFor = now - Number(att.lastSeenAt || 0);
      const dead = att.heartbeat && silentFor >= this.wsHeartbeatMs * 2;
      if (dead || !this.safeSend(ws, { type: WS_CLIENT_MESSAGES.PING, ts: now })) {
        evicted.push({ ws, att });
      }
    }
    const touchedTeams = new Set();
    for (const { ws, att } of evicted) {
      if (att.activeTeamId) touchedTeams.add(att.activeTeamId);
      try {
        ws.close(1001, "Heartbeat timeout");
      } catch {
        // ignore
      }
    }
    for (const teamId of touchedTeams) {
      this.broadcastPresence(teamId, new Set(evicted.map((e) => e.ws)));
    }
    this.sweepExpiredLocks();
    if (this.liveSockets().some(({ ws }) => !evicted.some((e) => e.ws === ws)) || (this.lockTtlMs > 0 && this.hasActiveLocks())) {
      try {
        await this.ctx.storage.setAlarm(Date.now() + this.wsHeartbeatMs);
      } catch {
        // ignore
      }
    }
  }

  // ---- presence / broadcast ----

  buildPresencePayload(teamId, exclude) {
    if (!teamId) return { type: WS_EVENTS.PRESENCE_STATE, teamId: null, viewers: {} };
    const excluded = exclude instanceof Set ? exclude : exclude ? new Set([exclude]) : null;
    const byFile = {};
    for (const { ws, att } of this.liveSockets()) {
      if (excluded && excluded.has(ws)) continue;
      if (att.activeTeamId === teamId && att.openFileId && att.user?.id) {
        const map = (byFile[att.openFileId] ||= new Map());
        const prev = map.get(att.user.id);
        const isEditing = Boolean(att.editing);
        const line = typeof att.editingLine === "number" ? att.editingLine : null;
        map.set(att.user.id, {
          id: att.user.id,
          name: att.user.name,
          email: att.user.email,
          editing: prev ? prev.editing || isEditing : isEditing,
          line: prev ? (isEditing && line !== null ? line : prev.line ?? line) : line,
        });
      }
    }
    const viewers = {};
    for (const [fid, map] of Object.entries(byFile)) viewers[fid] = Array.from(map.values());
    return { type: WS_EVENTS.PRESENCE_STATE, teamId, viewers };
  }

  broadcastPresence(teamId, exclude) {
    if (!teamId) return;
    const excluded = exclude instanceof Set ? exclude : exclude ? new Set([exclude]) : null;
    const msg = JSON.stringify(this.buildPresencePayload(teamId, excluded));
    const members = new Map();
    for (const { ws, att } of this.liveSockets()) {
      if (excluded && excluded.has(ws)) continue;
      if (att.activeTeamId !== teamId || !att.user?.id) continue;
      if (!members.has(att.user.id)) members.set(att.user.id, Boolean(this.isTeamMember(teamId, att.user.id)));
      if (members.get(att.user.id)) this.safeSend(ws, msg);
    }
  }

  clearFilePresence(teamId, fileIds) {
    if (!teamId) return;
    const idSet = fileIds instanceof Set ? fileIds : new Set(Array.isArray(fileIds) ? fileIds : [fileIds]);
    if (idSet.size === 0) return;
    let changed = false;
    for (const { ws, att } of this.liveSockets()) {
      if (att.activeTeamId === teamId && att.openFileId && idSet.has(att.openFileId)) {
        att.openFileId = null;
        att.editing = false;
        att.editingLine = null;
        this.writeAttachment(ws, att);
        changed = true;
      }
    }
    if (changed) this.broadcastPresence(teamId);
  }

  evictUserFromTeamSockets(teamId, userId) {
    let changed = false;
    for (const { ws, att } of this.liveSockets()) {
      if (att.user?.id === userId && att.activeTeamId === teamId) {
        att.activeTeamId = null;
        att.openFileId = null;
        att.editing = false;
        att.editingLine = null;
        this.writeAttachment(ws, att);
        changed = true;
        this.safeSend(ws, this.buildPresencePayload(null));
      }
    }
    if (changed) this.broadcastPresence(teamId);
  }

  /** Strict tenant scoping: shared -> sockets subscribed to + still members of `teamId`; personal -> owner only. */
  broadcastScoped(scope, ownerId, teamId, payloadObj) {
    const msg = JSON.stringify(payloadObj);
    const members = new Map();
    for (const { ws, att } of this.liveSockets()) {
      if (!att.user?.id) continue;
      if (scope === "shared") {
        if (!teamId || att.activeTeamId !== teamId) continue;
        const key = att.user.id;
        if (!members.has(key)) members.set(key, Boolean(this.isTeamMember(teamId, key)));
        if (members.get(key)) this.safeSend(ws, msg);
      } else if (ownerId && att.user.id === ownerId) {
        this.safeSend(ws, msg);
      }
    }
  }

  broadcastFileLock(teamId, fileId, lockedBy, lockedByName, lockedAt, byUser) {
    if (!teamId || !fileId) return;
    this.broadcastScoped("shared", null, teamId, {
      type: WS_EVENTS.FILE_LOCK,
      scope: "shared",
      teamId,
      id: fileId,
      fileId,
      lockedBy: lockedBy || null,
      lockedByName: lockedByName || null,
      lockedAt: lockedAt || null,
      lock: lockedBy
        ? {
            userId: lockedBy,
            lockedBy,
            name: lockedByName || "",
            lockedByName: lockedByName || "",
            lockedAt: lockedAt || null,
          }
        : null,
      by: byUser,
    });
  }

  broadcastFileEvent(eventType, scope, ownerId, teamId, fileFull, byUser, note = null) {
    const meta = { ...fileFull };
    const source = meta.source;
    delete meta.source;
    const payload = {
      type: eventType,
      scope,
      teamId: scope === "shared" ? teamId || null : null,
      id: meta.id,
      name: meta.name,
      folder: meta.folder,
      version: meta.version,
      updatedAt: meta.updatedAt,
      updatedBy: meta.updatedBy,
      updatedByName: meta.updatedBy?.name || byUser?.name || "Unknown",
      note: note || null,
      file: meta,
      by: byUser,
    };
    if (eventType === WS_EVENTS.FILE_UPDATED && typeof source === "string" && utf8ByteLength(source) <= INLINE_WS_SOURCE_MAX) {
      payload.source = source;
      payload.content = source;
    }
    this.broadcastScoped(scope, ownerId, teamId, payload);
  }
}
