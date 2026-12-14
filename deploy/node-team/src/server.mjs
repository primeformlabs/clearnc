/**
 * ClearNC Multi-Tenant Cloud & Team Workspace Server (Node.js 22+ Built-ins Only)
 *
 * Zero external runtime dependencies:
 * - Uses Node 22 built-in `node:sqlite` (WAL mode) for durable users, teams, invites,
 *   Personal & Team Shared `.cnc` storage, and file version history
 * - Uses Node `node:crypto` (`scryptSync` + per-user random salt + `timingSafeEqual`)
 *   for email/password auth, plus optional Microsoft Entra ID OIDC + PKCE S256
 * - Uses pure RFC 6455 WebSocket handler (`ws-lite.mjs`) with strict per-team
 *   room isolation for real-time sync & teammate presence
 * - Serves ClearNC Studio static assets (`web/`) directly or behind Nginx / Caddy TLS
 *
 * Implements the ClearNC Cloud & Team Workspace HTTP & WebSocket API Contract v2.
 */

import http from "node:http";
import fs from "node:fs";
import path from "node:path";
import { randomBytes, randomUUID, scryptSync, timingSafeEqual } from "node:crypto";
import { DatabaseSync } from "node:sqlite";
import { fileURLToPath } from "node:url";

import {
  COOKIE_OAUTH,
  COOKIE_SESSION,
  buildClearCookie,
  buildMicrosoftAuthorizeUrl,
  createOAuthStateCookie,
  createSessionCookie,
  decodeJwtPayload,
  exchangeMicrosoftCode,
  generatePkcePair,
  getEffectiveSessionSecret,
  isEmailAllowed,
  parseAllowedDomains,
  parseCookies,
  randomBase64Url,
  sanitizeReturnTo,
  validateMicrosoftIdTokenClaims,
  verifyPayload,
} from "../../cloudflare-team/src/auth.mjs";

import { acceptNodeWebSocket } from "./ws-lite.mjs";

const __dirname = path.dirname(fileURLToPath(import.meta.url));
const INLINE_WS_SOURCE_MAX = 512 * 1024;
const VALID_SCOPES = new Set(["personal", "shared"]);
const VALID_ROLES = new Set(["owner", "admin", "member", "viewer"]);
const WRITE_ROLES = new Set(["owner", "admin", "member"]);
const ADMIN_ROLES = new Set(["owner", "admin"]);
const DEFAULT_WS_HEARTBEAT_MS = 30000;
const INVITE_TTL_MS = 7 * 24 * 60 * 60 * 1000; // 7 days
const EMAIL_RE = /^[^\s@]+@[^\s@]+\.[^\s@]{2,}$/;

const DEFAULT_QUOTAS = {
  maxFileBytes: 512 * 1024, // 512 KB per .cnc file
  maxPersonalFiles: 200,
  maxSharedFilesPerTeam: 500,
  maxOwnedTeams: 10,
  maxFileVersions: 50,
};

const DEFAULT_RATE_LIMIT = {
  maxAttempts: 20,
  windowMs: 15 * 60 * 1000, // 15 minutes
};

const MIME_TYPES = {
  ".html": "text/html; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".mjs": "application/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".webmanifest": "application/manifest+json; charset=utf-8",
  ".wasm": "application/wasm",
  ".svg": "image/svg+xml",
  ".png": "image/png",
  ".jpg": "image/jpeg",
  ".jpeg": "image/jpeg",
  ".webp": "image/webp",
  ".ico": "image/x-icon",
  ".txt": "text/plain; charset=utf-8",
  ".cnc": "text/plain; charset=utf-8",
  ".md": "text/markdown; charset=utf-8",
};

function parsePositiveInt(val, fallback) {
  if (val === undefined || val === null || val === "") return fallback;
  const n = Number(val);
  return Number.isInteger(n) && n > 0 ? n : fallback;
}

export function hashPassword(password) {
  const saltHex = randomBytes(16).toString("hex");
  const derivedHex = scryptSync(String(password), saltHex, 64).toString("hex");
  return `scrypt:${saltHex}:${derivedHex}`;
}

export function verifyPassword(password, storedHash) {
  if (typeof password !== "string" || typeof storedHash !== "string") return false;
  const parts = storedHash.split(":");
  if (parts.length !== 3 || parts[0] !== "scrypt") return false;
  const [, saltHex, expectedHex] = parts;
  if (!saltHex || !expectedHex || expectedHex.length !== 128) return false;
  try {
    const expectedBuf = Buffer.from(expectedHex, "hex");
    const actualBuf = scryptSync(password, saltHex, 64);
    if (expectedBuf.length !== actualBuf.length) return false;
    return timingSafeEqual(expectedBuf, actualBuf);
  } catch {
    return false;
  }
}

export function normalizeEmail(raw) {
  if (typeof raw !== "string") return null;
  const email = raw.trim().toLowerCase();
  if (!email || email.length > 254 || !EMAIL_RE.test(email)) return null;
  return email;
}

export function slugifyTeamName(name) {
  const slug = String(name || "")
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, "-")
    .replace(/^-+|-+$/g, "")
    .slice(0, 60);
  return slug || "team";
}

export function sanitizeFolder(raw) {
  if (typeof raw !== "string") return "";
  const cleaned = raw.replace(/\\/g, "/").trim();
  if (!cleaned) return "";
  const parts = cleaned
    .split("/")
    .map((p) => p.trim())
    .filter((p) => p.length > 0 && p !== ".");
  for (const p of parts) {
    if (p === ".." || /[\x00-\x1f<>:"|?*]/.test(p)) {
      throw new Error("Invalid folder path");
    }
  }
  return parts.join("/");
}

export function sanitizeFileName(raw) {
  const base = String(raw || "")
    .trim()
    .replace(/^.*[\\/]/, "")
    .replace(/[<>:"/\\|?*\x00-\x1f]/g, "_")
    .replace(/\s+/g, " ")
    .replace(/[. ]+$/, "")
    .trim();
  if (!base) throw new Error("Filename cannot be empty");
  if (/\.cnc$/i.test(base)) {
    const stem = base.slice(0, -4).trim();
    if (!stem) throw new Error("Filename cannot be empty");
    return `${stem}.cnc`;
  }
  return `${base}.cnc`;
}

function safeDecodeURIComponent(seg) {
  try {
    return decodeURIComponent(seg);
  } catch {
    const err = new Error("Invalid URL encoding");
    err.status = 400;
    throw err;
  }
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

export function getParentFolder(folderPath) {
  const clean = sanitizeFolder(folderPath || "");
  if (!clean) return "";
  const idx = clean.lastIndexOf("/");
  return idx === -1 ? "" : clean.slice(0, idx);
}

export function expandFolderPrefixes(folderPath) {
  const clean = sanitizeFolder(folderPath || "");
  if (!clean) return [];
  const parts = clean.split("/");
  const prefixes = [];
  for (let i = 1; i <= parts.length; i++) {
    prefixes.push(parts.slice(0, i).join("/"));
  }
  return prefixes;
}

function escapeSqlLike(str) {
  return String(str).replace(/[\\%_]/g, "\\$&");
}

export function buildCollisionSafeCopyName(baseName, existingLowerNames) {
  const sanitized = sanitizeFileName(baseName);
  if (!existingLowerNames.has(sanitized.toLowerCase())) {
    return sanitized;
  }
  const stemRaw = sanitized.slice(0, -4); // remove .cnc
  const cleanStem = stemRaw.replace(/\s+\(copy(?:\s+\d+)?\)$/i, "").trim() || stemRaw;
  const firstCandidate = `${cleanStem} (copy).cnc`;
  if (!existingLowerNames.has(firstCandidate.toLowerCase())) {
    return firstCandidate;
  }
  for (let n = 2; n < 10000; n++) {
    const candidate = `${cleanStem} (copy ${n}).cnc`;
    if (!existingLowerNames.has(candidate.toLowerCase())) {
      return candidate;
    }
  }
  return `${cleanStem} (${Date.now()}).cnc`;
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
    out.deletedBy = row.deleted_by
      ? { id: row.deleted_by, name: row.deleted_by_name || "Unknown" }
      : null;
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

function getRequestOrigin(req, env) {
  if (env.PUBLIC_ORIGIN && env.PUBLIC_ORIGIN.trim()) {
    return env.PUBLIC_ORIGIN.trim().replace(/\/+$/, "");
  }
  const xfProto = String(req.headers["x-forwarded-proto"] || "").split(",")[0].trim().toLowerCase();
  const proto = xfProto === "https" || xfProto === "http" ? xfProto : "http";
  const xfHost = String(req.headers["x-forwarded-host"] || "").split(",")[0].trim();
  const host = xfHost || req.headers.host || "localhost";
  return `${proto}://${host}`;
}

function isSecureNodeRequest(req, env) {
  return getRequestOrigin(req, env).startsWith("https://");
}

function getClientIp(req) {
  const xff = req.headers["x-forwarded-for"];
  if (typeof xff === "string" && xff.trim()) {
    return xff.split(",")[0].trim();
  }
  return req.socket?.remoteAddress || "unknown";
}

function sendJson(res, status, data, extraHeaders = {}) {
  const body = JSON.stringify(data);
  res.writeHead(status, {
    "Content-Type": "application/json; charset=utf-8",
    "Cache-Control": "no-store",
    "Content-Length": Buffer.byteLength(body),
    ...extraHeaders,
  });
  res.end(body);
}

function sendHtml(res, status, html, extraHeaders = {}) {
  res.writeHead(status, {
    "Content-Type": "text/html; charset=utf-8",
    "Cache-Control": "no-store",
    "Content-Length": Buffer.byteLength(html),
    ...extraHeaders,
  });
  res.end(html);
}

function sendRedirect(res, location, cookies = []) {
  const headers = { Location: location, "Cache-Control": "no-store" };
  if (cookies.length > 0) headers["Set-Cookie"] = cookies;
  res.writeHead(302, headers);
  res.end();
}

async function readJsonBody(req, maxBytes) {
  const chunks = [];
  let total = 0;
  for await (const chunk of req) {
    total += chunk.length;
    if (total > maxBytes) {
      const err = new Error("Payload too large");
      err.status = 413;
      throw err;
    }
    chunks.push(chunk);
  }
  const text = Buffer.concat(chunks).toString("utf8").trim();
  if (!text) return {};
  try {
    const parsed = JSON.parse(text);
    if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
      const err = new Error("JSON body must be an object");
      err.status = 400;
      throw err;
    }
    return parsed;
  } catch (err) {
    if (err && err.status) throw err;
    const e = new Error("Invalid JSON body");
    e.status = 400;
    throw e;
  }
}

async function getSessionUserFromNodeReq(req, env) {
  const cookies = parseCookies(req.headers.cookie || "");
  const token = cookies[COOKIE_SESSION];
  if (!token) return null;
  const secret = getEffectiveSessionSecret(env);
  if (!secret) return null;
  const payload = await verifyPayload(token, secret);
  const user = payload?.user;
  if (!user || !user.id || !user.email) return null;
  return {
    id: String(user.id),
    email: String(user.email),
    name: String(user.name || user.email),
  };
}

function createRateLimiter({ maxAttempts, windowMs, disabled }) {
  /** @type {Map<string, number[]>} */
  const buckets = new Map();
  let calls = 0;

  return function check(ip) {
    if (disabled) return { allowed: true, retryAfterSec: 0 };
    const now = Date.now();
    const cutoff = now - windowMs;
    let stamps = buckets.get(ip);
    if (stamps) {
      stamps = stamps.filter((t) => t > cutoff);
    } else {
      stamps = [];
    }
    if (stamps.length >= maxAttempts) {
      buckets.set(ip, stamps);
      const oldest = stamps[0];
      const retryAfterSec = Math.max(1, Math.ceil((oldest + windowMs - now) / 1000));
      return { allowed: false, retryAfterSec };
    }
    stamps.push(now);
    buckets.set(ip, stamps);

    calls += 1;
    if (calls % 200 === 0 && buckets.size > 500) {
      for (const [k, v] of buckets.entries()) {
        const fresh = v.filter((t) => t > cutoff);
        if (fresh.length === 0) buckets.delete(k);
        else buckets.set(k, fresh);
      }
    }
    return { allowed: true, retryAfterSec: 0 };
  };
}

function withTransaction(db, fn) {
  db.exec("BEGIN IMMEDIATE");
  try {
    const result = fn();
    db.exec("COMMIT");
    return result;
  } catch (err) {
    try {
      db.exec("ROLLBACK");
    } catch {
      // ignore rollback errors
    }
    throw err;
  }
}

function initializeDatabase(db) {
  db.exec("PRAGMA journal_mode = WAL;");
  db.exec("PRAGMA busy_timeout = 5000;");
  db.exec(`
    CREATE TABLE IF NOT EXISTS users (
      id TEXT PRIMARY KEY,
      email TEXT UNIQUE NOT NULL,
      name TEXT NOT NULL,
      password_hash TEXT,
      auth_provider TEXT NOT NULL DEFAULT 'password',
      created_at TEXT NOT NULL
    );

    CREATE TABLE IF NOT EXISTS teams (
      id TEXT PRIMARY KEY,
      name TEXT NOT NULL,
      slug TEXT NOT NULL,
      created_by TEXT NOT NULL,
      created_at TEXT NOT NULL
    );

    CREATE TABLE IF NOT EXISTS team_members (
      team_id TEXT NOT NULL,
      user_id TEXT NOT NULL,
      role TEXT NOT NULL CHECK (role IN ('owner', 'admin', 'member', 'viewer')),
      joined_at TEXT NOT NULL,
      PRIMARY KEY (team_id, user_id)
    );
    CREATE INDEX IF NOT EXISTS idx_team_members_user_id
      ON team_members (user_id);

    CREATE TABLE IF NOT EXISTS team_invites (
      token TEXT PRIMARY KEY,
      team_id TEXT NOT NULL,
      email TEXT,
      role TEXT NOT NULL DEFAULT 'member',
      created_by TEXT NOT NULL,
      created_at TEXT NOT NULL,
      expires_at TEXT NOT NULL,
      used_count INTEGER NOT NULL DEFAULT 0
    );
    CREATE INDEX IF NOT EXISTS idx_team_invites_team_id
      ON team_invites (team_id);

    CREATE TABLE IF NOT EXISTS team_files (
      id TEXT PRIMARY KEY,
      scope TEXT NOT NULL CHECK (scope IN ('personal', 'shared')),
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
    );

    CREATE TABLE IF NOT EXISTS team_folders (
      id TEXT PRIMARY KEY,
      scope TEXT NOT NULL CHECK (scope IN ('personal', 'shared')),
      owner_id TEXT NOT NULL DEFAULT '',
      team_id TEXT NOT NULL DEFAULT '',
      path TEXT NOT NULL,
      created_by TEXT NOT NULL,
      created_at TEXT NOT NULL,
      updated_at TEXT NOT NULL,
      UNIQUE(scope, owner_id, team_id, path)
    );
    CREATE INDEX IF NOT EXISTS idx_team_folders_scope_owner
      ON team_folders (scope, owner_id, path);
    CREATE INDEX IF NOT EXISTS idx_team_folders_scope_team
      ON team_folders (scope, team_id, path);

    CREATE TABLE IF NOT EXISTS team_cribs (
      team_id TEXT PRIMARY KEY,
      payload_json TEXT NOT NULL,
      updated_by TEXT NOT NULL,
      updated_by_name TEXT NOT NULL,
      updated_at TEXT NOT NULL
    );

    CREATE TABLE IF NOT EXISTS file_versions (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      file_id TEXT NOT NULL,
      version INTEGER NOT NULL,
      name TEXT NOT NULL,
      folder TEXT NOT NULL DEFAULT '',
      source TEXT NOT NULL,
      note TEXT,
      updated_by_json TEXT NOT NULL,
      created_at TEXT NOT NULL
    );
    CREATE INDEX IF NOT EXISTS idx_file_versions_file_ver
      ON file_versions (file_id, version DESC);
  `);

  // Clean schema migrations for pre-existing SQLite databases
  const memberTableSql =
    db.prepare("SELECT sql FROM sqlite_master WHERE type = 'table' AND name = 'team_members'").get()?.sql || "";
  if (memberTableSql && (!memberTableSql.includes("'admin'") || !memberTableSql.includes("'viewer'"))) {
    withTransaction(db, () => {
      db.exec(`
        CREATE TABLE team_members_new (
          team_id TEXT NOT NULL,
          user_id TEXT NOT NULL,
          role TEXT NOT NULL CHECK (role IN ('owner', 'admin', 'member', 'viewer')),
          joined_at TEXT NOT NULL,
          PRIMARY KEY (team_id, user_id)
        );
        INSERT INTO team_members_new (team_id, user_id, role, joined_at)
          SELECT team_id, user_id, role, joined_at FROM team_members;
        DROP TABLE team_members;
        ALTER TABLE team_members_new RENAME TO team_members;
        CREATE INDEX IF NOT EXISTS idx_team_members_user_id
          ON team_members (user_id);
      `);
    });
  }

  const cols = db.prepare("PRAGMA table_info(team_files)").all();
  const colNames = new Set(cols.map((c) => c.name));
  const optionalCols = [
    ["team_id", "TEXT"],
    ["deleted_at", "TEXT"],
    ["deleted_by", "TEXT"],
    ["deleted_by_name", "TEXT"],
    ["locked_by", "TEXT"],
    ["locked_by_name", "TEXT"],
    ["locked_at", "TEXT"],
  ];
  for (const [colName, colType] of optionalCols) {
    if (!colNames.has(colName)) {
      db.exec(`ALTER TABLE team_files ADD COLUMN ${colName} ${colType};`);
    }
  }

  db.exec(`
    CREATE INDEX IF NOT EXISTS idx_team_files_scope_owner_updated
      ON team_files (scope, owner_id, updated_at DESC);
    CREATE INDEX IF NOT EXISTS idx_team_files_scope_team_updated
      ON team_files (scope, team_id, updated_at DESC);
    CREATE INDEX IF NOT EXISTS idx_team_files_deleted_at
      ON team_files (deleted_at);
  `);
}

/**
 * Create a self-contained Node.js ClearNC Multi-Tenant Cloud & Team Workspace HTTP + WebSocket server.
 * @param {object} [options]
 * @param {Record<string, string | undefined>} [options.env]
 * @param {string} [options.dbPath]
 * @param {string} [options.webDir]
 * @param {typeof fetch} [options.fetchImpl]
 * @param {boolean} [options.disableRateLimit]
 * @param {Partial<typeof DEFAULT_QUOTAS>} [options.quotas]
 * @param {Partial<typeof DEFAULT_RATE_LIMIT>} [options.rateLimit]
 */
export function createTeamServer(options = {}) {
  const env = options.env || process.env;
  const dbPath = options.dbPath || env.CLEARNC_DB_PATH || path.resolve(__dirname, "../data/workspace.db");
  const webDir = path.resolve(options.webDir || env.CLEARNC_WEB_DIR || path.resolve(__dirname, "../../../web"));
  const fetchImpl = options.fetchImpl || globalThis.fetch;
  const redirectRootToStudio = env.REDIRECT_ROOT_TO_STUDIO !== "false";

  const quotas = {
    maxFileBytes: parsePositiveInt(options.quotas?.maxFileBytes ?? env.MAX_FILE_BYTES, DEFAULT_QUOTAS.maxFileBytes),
    maxPersonalFiles: parsePositiveInt(
      options.quotas?.maxPersonalFiles ?? env.MAX_PERSONAL_FILES,
      DEFAULT_QUOTAS.maxPersonalFiles
    ),
    maxSharedFilesPerTeam: parsePositiveInt(
      options.quotas?.maxSharedFilesPerTeam ?? env.MAX_SHARED_FILES_PER_TEAM,
      DEFAULT_QUOTAS.maxSharedFilesPerTeam
    ),
    maxOwnedTeams: parsePositiveInt(options.quotas?.maxOwnedTeams ?? env.MAX_OWNED_TEAMS, DEFAULT_QUOTAS.maxOwnedTeams),
    maxFileVersions: parsePositiveInt(
      options.quotas?.maxFileVersions ?? env.MAX_FILE_VERSIONS,
      DEFAULT_QUOTAS.maxFileVersions
    ),
  };

  const maxJsonBodyBytes = Math.max(quotas.maxFileBytes + 131072, 256 * 1024);

  const checkAuthRateLimit = createRateLimiter({
    maxAttempts: parsePositiveInt(
      options.rateLimit?.maxAttempts ?? env.AUTH_RATE_LIMIT_MAX,
      DEFAULT_RATE_LIMIT.maxAttempts
    ),
    windowMs: parsePositiveInt(
      options.rateLimit?.windowMs ?? env.AUTH_RATE_LIMIT_WINDOW_MS,
      DEFAULT_RATE_LIMIT.windowMs
    ),
    disabled: options.disableRateLimit === true,
  });

  if (dbPath !== ":memory:") {
    fs.mkdirSync(path.dirname(dbPath), { recursive: true });
  }
  const db = new DatabaseSync(dbPath);
  initializeDatabase(db);

  // ---- Prepared DB Helpers ----

  function ensureExternalUserRecord(user, provider) {
    const email = String(user.email).trim().toLowerCase();
    const existingByEmail = db.prepare("SELECT id, email, name FROM users WHERE email = ?").get(email);
    if (existingByEmail) {
      if (user.name && user.name !== existingByEmail.name) {
        db.prepare("UPDATE users SET name = ? WHERE id = ?").run(user.name, existingByEmail.id);
      }
      return { id: existingByEmail.id, email: existingByEmail.email, name: user.name || existingByEmail.name };
    }
    const existingById = db.prepare("SELECT id, email, name FROM users WHERE id = ?").get(user.id);
    if (existingById) {
      return { id: existingById.id, email: existingById.email, name: existingById.name };
    }
    const now = new Date().toISOString();
    db.prepare(
      "INSERT INTO users (id, email, name, password_hash, auth_provider, created_at) VALUES (?, ?, ?, NULL, ?, ?)"
    ).run(user.id, email, user.name || email, provider, now);
    return { id: user.id, email, name: user.name || email };
  }

  function ensureSessionUserExists(user) {
    const existing = db.prepare("SELECT id FROM users WHERE id = ?").get(user.id);
    if (existing) return;
    const byEmail = db.prepare("SELECT id FROM users WHERE email = ?").get(user.email.toLowerCase());
    if (byEmail) return;
    const now = new Date().toISOString();
    db.prepare(
      "INSERT INTO users (id, email, name, password_hash, auth_provider, created_at) VALUES (?, ?, ?, NULL, 'session', ?)"
    ).run(user.id, user.email.toLowerCase(), user.name || user.email, now);
  }

  function isTeamMember(teamId, userId) {
    if (!teamId || !userId) return null;
    return (
      db
        .prepare("SELECT team_id, user_id, role, joined_at FROM team_members WHERE team_id = ? AND user_id = ?")
        .get(teamId, userId) || null
    );
  }

  function getUserTeams(userId) {
    const rows = db
      .prepare(
        `
        SELECT t.id, t.name, t.slug, t.created_at, tm.role,
               (SELECT COUNT(*) FROM team_members tm2 WHERE tm2.team_id = t.id) AS member_count
        FROM team_members tm
        JOIN teams t ON t.id = tm.team_id
        WHERE tm.user_id = ?
        ORDER BY t.created_at ASC
      `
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

  function getTeamForUser(teamId, userId) {
    const r = db
      .prepare(
        `
        SELECT t.id, t.name, t.slug, t.created_at, tm.role,
               (SELECT COUNT(*) FROM team_members tm2 WHERE tm2.team_id = t.id) AS member_count
        FROM team_members tm
        JOIN teams t ON t.id = tm.team_id
        WHERE tm.team_id = ? AND tm.user_id = ?
      `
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

  function acceptInviteForUser(token, user) {
    const cleanToken = String(token || "").trim();
    if (!cleanToken) return { ok: false, status: 404, error: "invite_not_found", message: "Invite not found." };
    const invite = db
      .prepare(
        `
        SELECT i.token, i.team_id, i.email, i.role, i.expires_at, t.id AS team_exists
        FROM team_invites i
        LEFT JOIN teams t ON t.id = i.team_id
        WHERE i.token = ?
      `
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

    withTransaction(db, () => {
      ensureSessionUserExists(user);
      const existing = isTeamMember(invite.team_id, user.id);
      if (!existing) {
        const now = new Date().toISOString();
        const role = VALID_ROLES.has(invite.role) ? invite.role : "member";
        db.prepare("INSERT INTO team_members (team_id, user_id, role, joined_at) VALUES (?, ?, ?, ?)").run(
          invite.team_id,
          user.id,
          role,
          now
        );
        db.prepare("UPDATE team_invites SET used_count = used_count + 1 WHERE token = ?").run(cleanToken);
      }
    });

    const team = getTeamForUser(invite.team_id, user.id);
    return { ok: true, team };
  }

  function hasTeamWriteAccess(membership) {
    return Boolean(membership && WRITE_ROLES.has(membership.role));
  }

  function hasTeamAdminAccess(membership) {
    return Boolean(membership && ADMIN_ROLES.has(membership.role));
  }

  function loadAccessibleFile(scope, id, userId, { includeDeleted = false, onlyDeleted = false } = {}) {
    const delClause = onlyDeleted
      ? "AND deleted_at IS NOT NULL"
      : includeDeleted
        ? ""
        : "AND deleted_at IS NULL";
    if (scope === "personal") {
      const row = db
        .prepare(`SELECT * FROM team_files WHERE id = ? AND scope = 'personal' AND owner_id = ? ${delClause}`)
        .get(id, userId);
      if (!row) return { ok: false, status: 404, error: "not_found" };
      return { ok: true, row, membership: null };
    }
    const row = db
      .prepare(`SELECT * FROM team_files WHERE id = ? AND scope = 'shared' ${delClause}`)
      .get(id);
    if (!row) return { ok: false, status: 404, error: "not_found" };
    const membership = row.team_id ? isTeamMember(row.team_id, userId) : null;
    if (!membership) {
      return { ok: false, status: 403, error: "forbidden" };
    }
    return { ok: true, row, membership };
  }

  function ensureFolderHierarchy(scope, ownerId, teamId, folderPath, createdBy, nowIso) {
    const prefixes = expandFolderPrefixes(folderPath);
    if (prefixes.length === 0) return [];
    const dbOwner = scope === "personal" ? String(ownerId || "") : "";
    const dbTeam = scope === "shared" ? String(teamId || "") : "";
    const insertStmt = db.prepare(
      `
      INSERT OR IGNORE INTO team_folders (id, scope, owner_id, team_id, path, created_by, created_at, updated_at)
      VALUES (?, ?, ?, ?, ?, ?, ?, ?)
    `
    );
    const selectStmt = db.prepare(
      "SELECT * FROM team_folders WHERE scope = ? AND owner_id = ? AND team_id = ? AND path = ?"
    );
    const results = [];
    for (const p of prefixes) {
      insertStmt.run(randomUUID(), scope, dbOwner, dbTeam, p, createdBy, nowIso, nowIso);
      const row = selectStmt.get(scope, dbOwner, dbTeam, p);
      if (row) results.push(folderRowToDto(row));
    }
    return results;
  }

  function listMergedFolders(userId, teamId, personalFileRows, sharedFileRows) {
    /** @type {Map<string, { id: string, scope: string, teamId: string | null, path: string, createdAt: string, updatedAt: string }>} */
    const map = new Map();
    const personalFolders = db
      .prepare("SELECT * FROM team_folders WHERE scope = 'personal' AND owner_id = ? ORDER BY path ASC")
      .all(userId);
    for (const r of personalFolders) {
      map.set(`personal::${r.path}`, folderRowToDto(r));
    }
    if (teamId) {
      const sharedFolders = db
        .prepare("SELECT * FROM team_folders WHERE scope = 'shared' AND team_id = ? ORDER BY path ASC")
        .all(teamId);
      for (const r of sharedFolders) {
        map.set(`shared:${teamId}:${r.path}`, folderRowToDto(r));
      }
    }
    // Merge implicit parent prefixes from existing files for 100% backward compatibility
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

  function getActiveFileNamesInFolder(scope, ownerId, teamId, folder) {
    const rows =
      scope === "personal"
        ? db
            .prepare(
              "SELECT name FROM team_files WHERE scope = 'personal' AND owner_id = ? AND folder = ? AND deleted_at IS NULL"
            )
            .all(ownerId, folder)
        : db
            .prepare(
              "SELECT name FROM team_files WHERE scope = 'shared' AND team_id = ? AND folder = ? AND deleted_at IS NULL"
            )
            .all(teamId, folder);
    return new Set(rows.map((r) => String(r.name || "").toLowerCase()));
  }

  function checkEditLock(row, user, membership, forceUnlock) {
    if (row.scope === "shared" && row.locked_by && row.locked_by !== user.id) {
      if (forceUnlock === true && hasTeamAdminAccess(membership)) {
        return { ok: true, clearedLock: true };
      }
      return {
        ok: false,
        status: 423,
        body: {
          error: "file_locked",
          message: `File is locked for editing by ${row.locked_by_name || "another user"}.`,
          lockedBy: row.locked_by,
          lockedByName: row.locked_by_name || null,
          lockedAt: row.locked_at || null,
        },
      };
    }
    return { ok: true, clearedLock: false };
  }

  function recordFileVersion(fileId, version, name, folder, source, note, userJson, createdAt) {
    db.prepare(
      `
      INSERT INTO file_versions (file_id, version, name, folder, source, note, updated_by_json, created_at)
      VALUES (?, ?, ?, ?, ?, ?, ?, ?)
    `
    ).run(fileId, version, name, folder, source, note || null, userJson, createdAt);

    db.prepare(
      `
      DELETE FROM file_versions
      WHERE file_id = ?
        AND id NOT IN (
          SELECT id FROM file_versions
          WHERE file_id = ?
          ORDER BY version DESC, id DESC
          LIMIT ?
        )
    `
    ).run(fileId, fileId, quotas.maxFileVersions);
  }

  // ---- Scoped WebSocket Hub ----

  /** @type {Set<import('./ws-lite.mjs').LiteWebSocket>} */
  const sockets = new Set();
  const wsHeartbeatMs = parsePositiveInt(
    options.wsHeartbeatIntervalMs ?? env.WS_HEARTBEAT_INTERVAL_MS,
    DEFAULT_WS_HEARTBEAT_MS
  );
  const wsHeartbeatTimer = setInterval(() => {
    const now = Date.now();
    for (const ws of Array.from(sockets)) {
      if (ws.closed || ws.socket.destroyed) {
        sockets.delete(ws);
        continue;
      }
      if (ws.awaitingPong && now - ws.lastActivityAt >= wsHeartbeatMs) {
        ws.terminate();
      } else {
        ws.sendPing();
      }
    }
  }, wsHeartbeatMs);
  wsHeartbeatTimer.unref?.();

  function buildPresencePayload(teamId) {
    if (!teamId) {
      return JSON.stringify({ type: "presence.state", teamId: null, viewers: {} });
    }
    /** @type {Record<string, Map<string, { id: string, name: string, email: string, editing: boolean, line: number | null }>>} */
    const byFile = {};
    for (const ws of sockets) {
      if (ws.closed) continue;
      const att = ws.attachment;
      if (att && att.activeTeamId === teamId && att.openFileId && att.user && att.user.id) {
        if (!byFile[att.openFileId]) byFile[att.openFileId] = new Map();
        const prev = byFile[att.openFileId].get(att.user.id);
        const isEditing = Boolean(att.editing);
        const line = typeof att.editingLine === "number" ? att.editingLine : null;
        if (prev) {
          byFile[att.openFileId].set(att.user.id, {
            id: att.user.id,
            name: att.user.name,
            email: att.user.email,
            editing: prev.editing || isEditing,
            line: isEditing && line !== null ? line : prev.line ?? line,
          });
        } else {
          byFile[att.openFileId].set(att.user.id, {
            id: att.user.id,
            name: att.user.name,
            email: att.user.email,
            editing: isEditing,
            line,
          });
        }
      }
    }
    const viewers = {};
    for (const [fid, map] of Object.entries(byFile)) {
      viewers[fid] = Array.from(map.values());
    }
    return JSON.stringify({ type: "presence.state", teamId, viewers });
  }

  function broadcastPresence(teamId) {
    if (!teamId) return;
    const msg = buildPresencePayload(teamId);
    for (const ws of sockets) {
      if (ws.closed) continue;
      const att = ws.attachment;
      if (att && att.activeTeamId === teamId && att.user?.id && isTeamMember(teamId, att.user.id)) {
        ws.send(msg);
      }
    }
  }

  function clearFilePresence(teamId, fileIds) {
    if (!teamId) return;
    const idSet = fileIds instanceof Set ? fileIds : new Set(Array.isArray(fileIds) ? fileIds : [fileIds]);
    if (idSet.size === 0) return;
    let changed = false;
    for (const ws of sockets) {
      if (ws.closed) continue;
      const att = ws.attachment;
      if (att && att.activeTeamId === teamId && att.openFileId && idSet.has(att.openFileId)) {
        att.openFileId = null;
        att.editing = false;
        att.editingLine = null;
        changed = true;
      }
    }
    if (changed) broadcastPresence(teamId);
  }

  function evictUserFromTeamSockets(teamId, userId) {
    let changed = false;
    for (const ws of sockets) {
      if (ws.closed) continue;
      const att = ws.attachment;
      if (att && att.user?.id === userId && att.activeTeamId === teamId) {
        att.activeTeamId = null;
        att.openFileId = null;
        att.editing = false;
        att.editingLine = null;
        changed = true;
        ws.send(JSON.stringify({ type: "presence.state", teamId: null, viewers: {} }));
      }
    }
    if (changed) broadcastPresence(teamId);
  }

  function broadcastScoped(scope, ownerId, teamId, payloadObj) {
    const msg = JSON.stringify(payloadObj);
    for (const ws of sockets) {
      if (ws.closed) continue;
      const att = ws.attachment;
      if (!att || !att.user?.id) continue;
      if (scope === "shared") {
        if (teamId && att.activeTeamId === teamId && isTeamMember(teamId, att.user.id)) {
          ws.send(msg);
        }
      } else if (ownerId && att.user.id === ownerId) {
        ws.send(msg);
      }
    }
  }

  function broadcastFileLock(teamId, fileId, lockedBy, lockedByName, lockedAt, byUser) {
    if (!teamId || !fileId) return;
    broadcastScoped("shared", null, teamId, {
      type: "file.lock",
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

  function releaseUserLocksInTeam(teamId, userId, byUser) {
    const lockedRows = db
      .prepare(
        "SELECT id FROM team_files WHERE scope = 'shared' AND team_id = ? AND locked_by = ? AND deleted_at IS NULL"
      )
      .all(teamId, userId);
    if (lockedRows.length === 0) return;
    db.prepare(
      "UPDATE team_files SET locked_by = NULL, locked_by_name = NULL, locked_at = NULL WHERE scope = 'shared' AND team_id = ? AND locked_by = ?"
    ).run(teamId, userId);
    for (const r of lockedRows) {
      broadcastFileLock(teamId, r.id, null, null, null, byUser);
    }
  }

  function broadcastFileEvent(eventType, scope, ownerId, teamId, fileFull, byUser, note = null) {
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
    if (
      eventType === "file.updated" &&
      typeof source === "string" &&
      Buffer.byteLength(source, "utf8") <= INLINE_WS_SOURCE_MAX
    ) {
      payload.source = source;
      payload.content = source;
    }
    broadcastScoped(scope, ownerId, teamId, payload);
  }

  // ---- Static Asset Server ----

  function serveStatic(req, res, pathname, url) {
    let relPath = pathname;
    if (relPath === "/" || relPath === "") {
      if (redirectRootToStudio) {
        sendRedirect(res, "/studio.html");
        return;
      }
      relPath = "/index.html";
    }
    const decoded = safeDecodeURIComponent(relPath);
    const resolved = path.resolve(webDir, "." + decoded);
    if (!resolved.startsWith(webDir + path.sep) && resolved !== webDir) {
      res.writeHead(403);
      res.end("Forbidden");
      return;
    }
    let target = resolved;
    try {
      const st = fs.statSync(target);
      if (st.isDirectory()) {
        target = path.join(target, "index.html");
      }
    } catch {
      res.writeHead(404);
      res.end("Not Found");
      return;
    }
    if (!fs.existsSync(target)) {
      res.writeHead(404);
      res.end("Not Found");
      return;
    }
    const ext = path.extname(target).toLowerCase();
    const mime = MIME_TYPES[ext] || "application/octet-stream";
    const baseName = path.basename(target).toLowerCase();
    const hasVersionQuery = Boolean(url && url.searchParams && url.searchParams.get("v"));
    // Never allow Cloudflare/proxy/browser caches to pin HTML entrypoints, sw.js,
    // manifest.webmanifest, or unversioned examples.json (Cloudflare's default 4h Browser
    // Cache TTL would otherwise override `public, max-age=300` on sw.js to 14400s!).
    const isNoCacheEntrypoint =
      ext === ".html" ||
      baseName === "sw.js" ||
      baseName === "manifest.webmanifest" ||
      (baseName === "examples.json" && !hasVersionQuery);
    const cacheControl = isNoCacheEntrypoint
      ? "private, no-cache, must-revalidate"
      : hasVersionQuery
        ? "public, max-age=31536000, immutable"
        : "public, max-age=300";
    const data = fs.readFileSync(target);
    res.writeHead(200, {
      "Content-Type": mime,
      "Content-Length": data.length,
      "X-Robots-Tag": "noindex, nofollow",
      "Cache-Control": cacheControl,
    });
    if (req.method === "HEAD") {
      res.end();
    } else {
      res.end(data);
    }
  }

  // ---- HTTP Request Handler ----

  const server = http.createServer(async (req, res) => {
    try {
      const origin = getRequestOrigin(req, env);
      const url = new URL(req.url || "/", origin);
      const pathname = url.pathname;
      const method = (req.method || "GET").toUpperCase();
      const secure = isSecureNodeRequest(req, env);

      const devAuth = env.DEV_AUTH === "true";
      const allowPassword = env.ALLOW_PASSWORD_AUTH !== "false";
      const allowSignup = env.ALLOW_SIGNUP !== "false";
      const msTenantId = (env.MS_TENANT_ID || "").trim();
      const msClientId = (env.MS_CLIENT_ID || "").trim();
      const msClientSecret = (env.MS_CLIENT_SECRET || "").trim();
      const hasMs = Boolean(msTenantId && msClientId && msClientSecret);

      const orgName = (env.ORG_NAME || "ClearNC Cloud").trim();
      const brandName = (env.BRAND_NAME || "").trim() || null;
      const brandUrl = (env.BRAND_URL || "").trim() || null;

      if (pathname === "/healthz" && method === "GET") {
        return sendJson(res, 200, { ok: true, service: "clearnc-cloud-node", mode: "multi_tenant" });
      }

      // 1. Discovery config (unauthenticated)
      if (pathname === "/api/team/config" && method === "GET") {
        return sendJson(res, 200, {
          enabled: true,
          mode: "multi_tenant",
          provider: hasMs ? "microsoft" : "password",
          orgName,
          brandName,
          brandUrl,
          auth: {
            password: allowPassword,
            microsoft: hasMs,
            signupEnabled: allowSignup,
          },
          loginUrl: "/auth/login",
          logoutUrl: "/auth/logout",
          devAuth,
        });
      }

      // 1b. Public invite preview (unauthenticated OK!)
      const invitePreviewMatch = pathname.match(/^\/api\/team\/invites\/([^/]+)$/);
      if (invitePreviewMatch && method === "GET") {
        const token = safeDecodeURIComponent(invitePreviewMatch[1]).trim();
        const row = db
          .prepare(
            `
            SELECT i.token, i.team_id, i.email, i.role, i.expires_at,
                   t.name AS team_name,
                   u.name AS inviter_name, u.email AS inviter_email
            FROM team_invites i
            JOIN teams t ON t.id = i.team_id
            LEFT JOIN users u ON u.id = i.created_by
            WHERE i.token = ?
          `
          )
          .get(token);
        if (!row) {
          return sendJson(res, 404, { valid: false, error: "Invite not found" });
        }
        if (new Date(row.expires_at).getTime() <= Date.now()) {
          return sendJson(res, 404, { valid: false, error: "Invite has expired" });
        }
        return sendJson(res, 200, {
          valid: true,
          teamId: row.team_id,
          teamName: row.team_name,
          invitedBy: row.inviter_name || row.inviter_email || "A teammate",
          email: row.email || null,
          role: row.role,
          expiresAt: row.expires_at,
        });
      }

      // 2. Auth endpoints
      if (pathname === "/auth/signup" && method === "POST") {
        if (!allowPassword || !allowSignup) {
          return sendJson(res, 403, { error: "signup_disabled", message: "Sign up is disabled on this server." });
        }
        const rl = checkAuthRateLimit(getClientIp(req));
        if (!rl.allowed) {
          return sendJson(
            res,
            429,
            { error: "rate_limited", message: "Too many authentication attempts. Please try again later." },
            { "Retry-After": String(rl.retryAfterSec) }
          );
        }
        const secret = getEffectiveSessionSecret(env);
        if (!secret) {
          return sendJson(res, 500, { error: "SESSION_SECRET is not configured" });
        }
        const body = await readJsonBody(req, 65536);
        const name = String(body.name || "").trim();
        const email = normalizeEmail(body.email);
        const password = typeof body.password === "string" ? body.password : "";
        const inviteToken = typeof body.inviteToken === "string" ? body.inviteToken.trim() : "";

        if (!name || name.length > 100) {
          return sendJson(res, 400, { error: "invalid_name", message: "Please enter your name (1-100 characters)." });
        }
        if (!email) {
          return sendJson(res, 400, { error: "invalid_email", message: "Please enter a valid email address." });
        }
        if (password.length < 8 || password.length > 256) {
          return sendJson(res, 400, {
            error: "weak_password",
            message: "Password must be at least 8 characters long.",
          });
        }
        const allowedDomains = parseAllowedDomains(env.ALLOWED_EMAIL_DOMAINS || "");
        if (!isEmailAllowed(email, allowedDomains)) {
          return sendJson(res, 403, {
            error: "email_domain_not_allowed",
            message: "Your email domain is not permitted on this server.",
          });
        }

        const existing = db.prepare("SELECT id FROM users WHERE email = ?").get(email);
        if (existing) {
          return sendJson(res, 409, {
            error: "email_exists",
            message: "An account with this email already exists.",
          });
        }

        const user = { id: randomUUID(), email, name };
        const passwordHash = hashPassword(password);
        const now = new Date().toISOString();
        try {
          db.prepare(
            "INSERT INTO users (id, email, name, password_hash, auth_provider, created_at) VALUES (?, ?, ?, ?, 'password', ?)"
          ).run(user.id, user.email, user.name, passwordHash, now);
        } catch (err) {
          if (String(err?.message || "").includes("UNIQUE")) {
            return sendJson(res, 409, {
              error: "email_exists",
              message: "An account with this email already exists.",
            });
          }
          throw err;
        }

        let joinedTeam = null;
        if (inviteToken) {
          const accepted = acceptInviteForUser(inviteToken, user);
          if (accepted.ok) {
            joinedTeam = accepted.team;
          }
        }

        const sessionCookie = await createSessionCookie(user, secret, secure);
        const teams = getUserTeams(user.id);
        const resp = { user, teams };
        if (joinedTeam) resp.joinedTeam = joinedTeam;
        return sendJson(res, 201, resp, { "Set-Cookie": sessionCookie });
      }

      if (pathname === "/auth/login" && method === "POST") {
        if (!allowPassword) {
          return sendJson(res, 403, { error: "password_auth_disabled", message: "Password sign-in is disabled." });
        }
        const rl = checkAuthRateLimit(getClientIp(req));
        if (!rl.allowed) {
          return sendJson(
            res,
            429,
            { error: "rate_limited", message: "Too many authentication attempts. Please try again later." },
            { "Retry-After": String(rl.retryAfterSec) }
          );
        }
        const secret = getEffectiveSessionSecret(env);
        if (!secret) {
          return sendJson(res, 500, { error: "SESSION_SECRET is not configured" });
        }
        const body = await readJsonBody(req, 65536);
        const email = normalizeEmail(body.email);
        const password = typeof body.password === "string" ? body.password : "";
        const inviteToken = typeof body.inviteToken === "string" ? body.inviteToken.trim() : "";

        if (!email || !password) {
          return sendJson(res, 401, { error: "invalid_credentials", message: "Invalid email or password." });
        }

        const row = db
          .prepare("SELECT id, email, name, password_hash FROM users WHERE email = ?")
          .get(email);
        if (!row || !row.password_hash || !verifyPassword(password, row.password_hash)) {
          return sendJson(res, 401, { error: "invalid_credentials", message: "Invalid email or password." });
        }

        const user = { id: row.id, email: row.email, name: row.name };
        let joinedTeam = null;
        if (inviteToken) {
          const accepted = acceptInviteForUser(inviteToken, user);
          if (accepted.ok) {
            joinedTeam = accepted.team;
          }
        }

        const sessionCookie = await createSessionCookie(user, secret, secure);
        const teams = getUserTeams(user.id);
        const resp = { user, teams };
        if (joinedTeam) resp.joinedTeam = joinedTeam;
        return sendJson(res, 200, resp, { "Set-Cookie": sessionCookie });
      }

      if (pathname === "/auth/login" && method === "GET") {
        const returnTo = sanitizeReturnTo(url.searchParams.get("returnTo") || "/studio.html");
        if (devAuth && (!msTenantId || !msClientId)) {
          return sendRedirect(res, `/auth/dev-login?returnTo=${encodeURIComponent(returnTo)}`);
        }
        if (!msTenantId || !msClientId) {
          return sendHtml(
            res,
            503,
            "<h2>Microsoft SSO is not configured</h2><p>Use Email &amp; Password sign-in in Studio, or set <code>MS_TENANT_ID</code>, <code>MS_CLIENT_ID</code>, <code>MS_CLIENT_SECRET</code>, and <code>SESSION_SECRET</code>.</p>"
          );
        }
        const secret = getEffectiveSessionSecret(env);
        if (!secret) {
          return sendJson(res, 500, { error: "SESSION_SECRET is not configured" });
        }
        const state = randomBase64Url(24);
        const pkce = await generatePkcePair();
        const oauthCookie = await createOAuthStateCookie(
          { state, codeVerifier: pkce.codeVerifier, returnTo },
          secret,
          secure
        );
        const redirectUri = `${origin}/auth/callback`;
        const authorizeUrl = buildMicrosoftAuthorizeUrl({
          tenantId: msTenantId,
          clientId: msClientId,
          redirectUri,
          state,
          codeChallenge: pkce.codeChallenge,
        });
        return sendRedirect(res, authorizeUrl, [oauthCookie]);
      }

      if (pathname === "/auth/callback" && method === "GET") {
        const errorParam = url.searchParams.get("error");
        if (errorParam) {
          const desc = url.searchParams.get("error_description") || errorParam;
          return sendHtml(
            res,
            403,
            `<h2>Microsoft Sign-In Failed</h2><p>${String(desc).replace(/</g, "&lt;")}</p><p><a href="/studio.html">Return to Studio</a></p>`
          );
        }
        const code = url.searchParams.get("code") || "";
        const state = url.searchParams.get("state") || "";
        const cookies = parseCookies(req.headers.cookie || "");
        const secret = getEffectiveSessionSecret(env);
        const oauthData = cookies[COOKIE_OAUTH] && secret ? await verifyPayload(cookies[COOKIE_OAUTH], secret) : null;
        if (!oauthData || !code || !state || oauthData.state !== state) {
          return sendHtml(
            res,
            400,
            '<h2>Invalid or expired sign-in session</h2><p><a href="/auth/login">Try signing in again</a></p>'
          );
        }
        const redirectUri = `${origin}/auth/callback`;
        const tokenRes = await exchangeMicrosoftCode({
          tenantId: msTenantId,
          clientId: msClientId,
          clientSecret: msClientSecret,
          code,
          redirectUri,
          codeVerifier: oauthData.codeVerifier,
          fetchImpl,
        });
        if (!tokenRes.ok || !tokenRes.idToken) {
          return sendHtml(
            res,
            401,
            `<h2>Sign-in token exchange failed</h2><p>${String(tokenRes.message || "Authentication failed").replace(/</g, "&lt;")}</p><p><a href="/auth/login">Retry</a></p>`
          );
        }
        const claims = decodeJwtPayload(tokenRes.idToken);
        const allowedDomains = parseAllowedDomains(env.ALLOWED_EMAIL_DOMAINS || "");
        const validated = validateMicrosoftIdTokenClaims(claims, {
          tenantId: msTenantId,
          clientId: msClientId,
          allowedEmailDomains: allowedDomains,
        });
        if (!validated.ok) {
          return sendHtml(
            res,
            validated.status || 403,
            `<h2>Access Denied</h2><p>${String(validated.message).replace(/</g, "&lt;")}</p>`
          );
        }
        const dbUser = ensureExternalUserRecord(validated.user, "microsoft");
        const sessionCookie = await createSessionCookie(dbUser, secret, secure);
        const clearOAuth = buildClearCookie(COOKIE_OAUTH, secure);
        return sendRedirect(res, sanitizeReturnTo(oauthData.returnTo || "/studio.html"), [sessionCookie, clearOAuth]);
      }

      if (pathname === "/auth/dev-login") {
        if (!devAuth) return sendJson(res, 404, { error: "not_found" });
        const secret = getEffectiveSessionSecret(env);
        if (method === "GET" && !url.searchParams.get("email")) {
          const returnTo = sanitizeReturnTo(url.searchParams.get("returnTo") || "/studio.html");
          return sendHtml(
            res,
            200,
            `<!doctype html><html><body style="font-family:sans-serif;max-width:420px;margin:60px auto;background:#0f172a;color:#e2e8f0;padding:24px;border-radius:12px;">
              <h2>ClearNC Local Dev Sign-In</h2>
              <form method="POST" action="/auth/dev-login">
                <input type="hidden" name="returnTo" value="${returnTo}" />
                <label>Name<br><input name="name" value="Dev Engineer" required style="width:100%;padding:8px;margin:6px 0 12px;" /></label><br>
                <label>Email<br><input name="email" type="email" value="dev@example.local" required style="width:100%;padding:8px;margin:6px 0 16px;" /></label><br>
                <button type="submit" style="padding:10px 18px;cursor:pointer;">Sign In (Dev)</button>
              </form>
            </body></html>`
          );
        }
        let email = url.searchParams.get("email") || "";
        let name = url.searchParams.get("name") || "";
        let returnTo = url.searchParams.get("returnTo") || "/studio.html";
        if (method === "POST") {
          const ct = String(req.headers["content-type"] || "");
          if (ct.includes("application/json")) {
            const body = await readJsonBody(req, 65536);
            email = String(body.email || "");
            name = String(body.name || "");
            returnTo = String(body.returnTo || returnTo);
          } else {
            const chunks = [];
            for await (const c of req) chunks.push(c);
            const params = new URLSearchParams(Buffer.concat(chunks).toString("utf8"));
            email = params.get("email") || "";
            name = params.get("name") || "";
            returnTo = params.get("returnTo") || returnTo;
          }
        }
        email = email.trim().toLowerCase();
        name = (name || email.split("@")[0] || "Dev User").trim();
        if (!email || !email.includes("@")) {
          return sendJson(res, 400, { error: "valid email required" });
        }
        const allowedDomains = parseAllowedDomains(env.ALLOWED_EMAIL_DOMAINS || "");
        if (!isEmailAllowed(email, allowedDomains)) {
          return sendJson(res, 403, { error: "email_domain_not_allowed" });
        }
        const user = ensureExternalUserRecord({ id: `dev:${email}`, email, name }, "dev");
        const sessionCookie = await createSessionCookie(user, secret, secure);
        if (String(req.headers.accept || "").includes("application/json")) {
          return sendJson(res, 200, { ok: true, user, teams: getUserTeams(user.id) }, { "Set-Cookie": sessionCookie });
        }
        return sendRedirect(res, sanitizeReturnTo(returnTo), [sessionCookie]);
      }

      if (pathname === "/auth/logout" && (method === "POST" || method === "GET")) {
        const clear = buildClearCookie(COOKIE_SESSION, secure);
        if (method === "POST") {
          return sendJson(res, 200, { ok: true }, { "Set-Cookie": clear });
        }
        return sendRedirect(res, "/studio.html", [clear]);
      }

      // 3. Authenticated Team & Cloud API
      if (pathname.startsWith("/api/team/")) {
        const user = await getSessionUserFromNodeReq(req, env);
        if (!user) {
          return sendJson(res, 401, { error: "unauthorized" });
        }

        if (pathname === "/api/team/me" && method === "GET") {
          return sendJson(res, 200, { user, orgName, teams: getUserTeams(user.id) });
        }

        // ---- Teams & Invites ----

        if (pathname === "/api/team/teams" && method === "GET") {
          return sendJson(res, 200, { teams: getUserTeams(user.id) });
        }

        if (pathname === "/api/team/teams" && method === "POST") {
          const body = await readJsonBody(req, 65536);
          const name = String(body.name || "").trim();
          if (!name || name.length > 80) {
            return sendJson(res, 400, {
              error: "invalid_team_name",
              message: "Team name must be between 1 and 80 characters.",
            });
          }
          const ownedCount = Number(
            db
              .prepare("SELECT COUNT(*) AS cnt FROM team_members WHERE user_id = ? AND role = 'owner'")
              .get(user.id)?.cnt || 0
          );
          if (ownedCount >= quotas.maxOwnedTeams) {
            return sendJson(res, 403, {
              error: "quota_exceeded",
              message: `Maximum owned teams quota (${quotas.maxOwnedTeams}) reached.`,
            });
          }

          const teamId = randomUUID();
          const slug = slugifyTeamName(name);
          const now = new Date().toISOString();
          withTransaction(db, () => {
            ensureSessionUserExists(user);
            db.prepare("INSERT INTO teams (id, name, slug, created_by, created_at) VALUES (?, ?, ?, ?, ?)").run(
              teamId,
              name,
              slug,
              user.id,
              now
            );
            db.prepare("INSERT INTO team_members (team_id, user_id, role, joined_at) VALUES (?, ?, 'owner', ?)").run(
              teamId,
              user.id,
              now
            );
          });

          const team = { id: teamId, name, slug, role: "owner", memberCount: 1, createdAt: now };
          return sendJson(res, 201, { team });
        }

        // GET /api/team/teams/:teamId/members
        const teamMembersMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/members$/);
        if (teamMembersMatch && method === "GET") {
          const teamId = safeDecodeURIComponent(teamMembersMatch[1]);
          if (!isTeamMember(teamId, user.id)) {
            return sendJson(res, 403, { error: "forbidden" });
          }
          const team = getTeamForUser(teamId, user.id);
          const memberRows = db
            .prepare(
              `
              SELECT tm.user_id AS id, u.name, u.email, tm.role, tm.joined_at AS joinedAt
              FROM team_members tm
              LEFT JOIN users u ON u.id = tm.user_id
              WHERE tm.team_id = ?
              ORDER BY CASE tm.role WHEN 'owner' THEN 0 WHEN 'admin' THEN 1 WHEN 'member' THEN 2 ELSE 3 END, tm.joined_at ASC
            `
            )
            .all(teamId);
          const members = memberRows.map((r) => ({
            id: r.id,
            name: r.name || r.id,
            email: r.email || "",
            role: r.role,
            joinedAt: r.joinedAt,
          }));
          const nowIso = new Date().toISOString();
          const inviteRows = db
            .prepare(
              `
              SELECT token, email, role, created_at, expires_at, used_count
              FROM team_invites
              WHERE team_id = ? AND expires_at > ?
              ORDER BY created_at DESC
            `
            )
            .all(teamId, nowIso);
          const invites = inviteRows.map((r) => ({
            token: r.token,
            email: r.email || null,
            role: r.role,
            createdAt: r.created_at,
            expiresAt: r.expires_at,
            usedCount: Number(r.used_count || 0),
            url: `${origin}/studio.html?invite=${encodeURIComponent(r.token)}`,
          }));
          return sendJson(res, 200, { team, members, invites });
        }

        // PATCH /api/team/teams/:teamId/members/:userId/role  OR  PATCH /api/team/members/:userId/role
        const updateRoleNestedMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/members\/([^/]+)\/role$/);
        const updateRoleShortMatch = pathname.match(/^\/api\/team\/members\/([^/]+)\/role$/);
        if ((updateRoleNestedMatch || updateRoleShortMatch) && method === "PATCH") {
          const body = await readJsonBody(req, 65536);
          const teamId = updateRoleNestedMatch
            ? safeDecodeURIComponent(updateRoleNestedMatch[1])
            : String(body.teamId || url.searchParams.get("teamId") || "").trim();
          const memberId = safeDecodeURIComponent(
            updateRoleNestedMatch ? updateRoleNestedMatch[2] : updateRoleShortMatch[1]
          );
          if (!teamId) {
            return sendJson(res, 400, { error: "team_id_required", message: "teamId is required." });
          }
          const caller = isTeamMember(teamId, user.id);
          if (!caller) {
            return sendJson(res, 403, { error: "forbidden" });
          }
          if (!hasTeamAdminAccess(caller)) {
            return sendJson(res, 403, {
              error: "admin_required",
              message: "Only team owners and admins can change member roles.",
            });
          }
          const target = isTeamMember(teamId, memberId);
          if (!target) {
            return sendJson(res, 404, { error: "member_not_found" });
          }
          const newRole = String(body.role || "").trim().toLowerCase();
          if (!VALID_ROLES.has(newRole)) {
            return sendJson(res, 400, {
              error: "invalid_role",
              message: "Role must be 'owner', 'admin', 'member', or 'viewer'.",
            });
          }
          if ((target.role === "owner" || newRole === "owner") && caller.role !== "owner") {
            return sendJson(res, 403, {
              error: "owner_required",
              message: "Only team owners can assign or modify owner roles.",
            });
          }
          if (target.role === "owner" && newRole !== "owner") {
            const ownerCount = Number(
              db
                .prepare("SELECT COUNT(*) AS cnt FROM team_members WHERE team_id = ? AND role = 'owner'")
                .get(teamId)?.cnt || 0
            );
            if (ownerCount <= 1) {
              return sendJson(res, 400, {
                error: "cannot_demote_last_owner",
                message: "Cannot demote the last owner of a team.",
              });
            }
          }
          db.prepare("UPDATE team_members SET role = ? WHERE team_id = ? AND user_id = ?").run(
            newRole,
            teamId,
            memberId
          );
          if (newRole === "viewer") {
            releaseUserLocksInTeam(teamId, memberId, user);
          }
          const updatedRow = db
            .prepare(
              `
              SELECT tm.user_id AS id, u.name, u.email, tm.role, tm.joined_at AS joinedAt
              FROM team_members tm
              LEFT JOIN users u ON u.id = tm.user_id
              WHERE tm.team_id = ? AND tm.user_id = ?
            `
            )
            .get(teamId, memberId);
          return sendJson(res, 200, {
            ok: true,
            teamId,
            member: {
              id: updatedRow.id,
              name: updatedRow.name || updatedRow.id,
              email: updatedRow.email || "",
              role: updatedRow.role,
              joinedAt: updatedRow.joinedAt,
            },
          });
        }

        // DELETE /api/team/teams/:teamId/members/:memberId
        const removeMemberMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/members\/([^/]+)$/);
        if (removeMemberMatch && method === "DELETE") {
          const teamId = safeDecodeURIComponent(removeMemberMatch[1]);
          const memberId = safeDecodeURIComponent(removeMemberMatch[2]);
          const caller = isTeamMember(teamId, user.id);
          if (!caller) {
            return sendJson(res, 403, { error: "forbidden" });
          }
          const target = isTeamMember(teamId, memberId);
          if (!target) {
            return sendJson(res, 404, { error: "member_not_found" });
          }
          if (memberId !== user.id) {
            if (!hasTeamAdminAccess(caller)) {
              return sendJson(res, 403, {
                error: "admin_required",
                message: "Only team owners and admins can remove other members.",
              });
            }
            if (target.role === "owner" && caller.role !== "owner") {
              return sendJson(res, 403, {
                error: "owner_required",
                message: "Only team owners can remove another owner.",
              });
            }
          }
          if (target.role === "owner") {
            const ownerCount = Number(
              db
                .prepare("SELECT COUNT(*) AS cnt FROM team_members WHERE team_id = ? AND role = 'owner'")
                .get(teamId)?.cnt || 0
            );
            if (ownerCount <= 1) {
              return sendJson(res, 400, {
                error: "cannot_remove_last_owner",
                message: "Cannot remove the last owner of a team.",
              });
            }
          }
          db.prepare("DELETE FROM team_members WHERE team_id = ? AND user_id = ?").run(teamId, memberId);
          releaseUserLocksInTeam(teamId, memberId, user);
          evictUserFromTeamSockets(teamId, memberId);
          return sendJson(res, 200, { ok: true, teamId, memberId });
        }

        // POST /api/team/teams/:teamId/invites
        const createInviteMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/invites$/);
        if (createInviteMatch && method === "POST") {
          const teamId = safeDecodeURIComponent(createInviteMatch[1]);
          const caller = isTeamMember(teamId, user.id);
          if (!caller) {
            return sendJson(res, 403, { error: "forbidden" });
          }
          if (!hasTeamAdminAccess(caller)) {
            return sendJson(res, 403, {
              error: "admin_required",
              message: "Only team owners and admins can create invites.",
            });
          }
          const body = await readJsonBody(req, 65536);
          let email = null;
          if (body.email !== undefined && body.email !== null && String(body.email).trim() !== "") {
            email = normalizeEmail(body.email);
            if (!email) {
              return sendJson(res, 400, { error: "invalid_email", message: "Please provide a valid email address." });
            }
          }
          const requestedRole = body.role !== undefined ? String(body.role).trim().toLowerCase() : "member";
          if (!VALID_ROLES.has(requestedRole)) {
            return sendJson(res, 400, {
              error: "invalid_role",
              message: "Role must be 'owner', 'admin', 'member', or 'viewer'.",
            });
          }
          if (requestedRole === "owner" && caller.role !== "owner") {
            return sendJson(res, 403, {
              error: "owner_required",
              message: "Only team owners can create owner invites.",
            });
          }

          const token = randomBase64Url(24);
          const now = new Date();
          const createdAt = now.toISOString();
          const expiresAt = new Date(now.getTime() + INVITE_TTL_MS).toISOString();
          ensureSessionUserExists(user);
          db.prepare(
            `
            INSERT INTO team_invites (token, team_id, email, role, created_by, created_at, expires_at, used_count)
            VALUES (?, ?, ?, ?, ?, ?, ?, 0)
          `
          ).run(token, teamId, email, requestedRole, user.id, createdAt, expiresAt);

          return sendJson(res, 201, {
            invite: {
              token,
              url: `${origin}/studio.html?invite=${encodeURIComponent(token)}`,
              email,
              role: requestedRole,
              createdAt,
              expiresAt,
            },
          });
        }

        // DELETE /api/team/teams/:teamId/invites/:token
        const revokeInviteMatch = pathname.match(/^\/api\/team\/teams\/([^/]+)\/invites\/([^/]+)$/);
        if (revokeInviteMatch && method === "DELETE") {
          const teamId = safeDecodeURIComponent(revokeInviteMatch[1]);
          const token = safeDecodeURIComponent(revokeInviteMatch[2]);
          const caller = isTeamMember(teamId, user.id);
          if (!caller) {
            return sendJson(res, 403, { error: "forbidden" });
          }
          if (!hasTeamAdminAccess(caller)) {
            return sendJson(res, 403, {
              error: "admin_required",
              message: "Only team owners and admins can revoke invites.",
            });
          }
          const info = db.prepare("DELETE FROM team_invites WHERE token = ? AND team_id = ?").run(token, teamId);
          if (info.changes === 0) {
            return sendJson(res, 404, { error: "not_found" });
          }
          return sendJson(res, 200, { ok: true, token });
        }

        // POST /api/team/invites/:token/accept
        const acceptInviteMatch = pathname.match(/^\/api\/team\/invites\/([^/]+)\/accept$/);
        if (acceptInviteMatch && method === "POST") {
          const token = safeDecodeURIComponent(acceptInviteMatch[1]);
          const accepted = acceptInviteForUser(token, user);
          if (!accepted.ok) {
            return sendJson(res, accepted.status, { error: accepted.error, message: accepted.message });
          }
          return sendJson(res, 200, { team: accepted.team });
        }

        // ---- Persistent Folders ----

        if (pathname === "/api/team/folders" && method === "POST") {
          const body = await readJsonBody(req, 65536);
          const scope = String(body.scope || "personal");
          if (!VALID_SCOPES.has(scope)) {
            return sendJson(res, 400, { error: "invalid_scope" });
          }
          let teamId = null;
          if (scope === "shared") {
            teamId = typeof body.teamId === "string" ? body.teamId.trim() : "";
            if (!teamId) {
              return sendJson(res, 400, {
                error: "team_id_required",
                message: "teamId is required for shared folders.",
              });
            }
            const membership = isTeamMember(teamId, user.id);
            if (!membership) return sendJson(res, 403, { error: "forbidden" });
            if (!hasTeamWriteAccess(membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
          }
          let folderPath;
          try {
            folderPath = sanitizeFolder(body.path);
          } catch (e) {
            return sendJson(res, 400, { error: e.message });
          }
          if (!folderPath) {
            return sendJson(res, 400, { error: "invalid_folder_path", message: "Folder path cannot be empty." });
          }
          const now = new Date().toISOString();
          const ownerId = scope === "personal" ? user.id : null;
          const ensured = withTransaction(db, () =>
            ensureFolderHierarchy(scope, ownerId, teamId, folderPath, user.id, now)
          );
          const targetFolder = ensured[ensured.length - 1] || null;
          broadcastScoped(scope, ownerId, teamId, {
            type: "folder.created",
            scope,
            teamId: scope === "shared" ? teamId : null,
            folder: targetFolder,
            folders: ensured,
            by: user,
          });
          return sendJson(res, 201, { folder: targetFolder, folders: ensured });
        }

        if (pathname === "/api/team/folders/rename" && method === "POST") {
          const body = await readJsonBody(req, 65536);
          const scope = String(body.scope || "personal");
          const targetScope = String(body.targetScope || scope);
          if (!VALID_SCOPES.has(scope) || !VALID_SCOPES.has(targetScope)) {
            return sendJson(res, 400, { error: "invalid_scope" });
          }
          let teamId = null;
          if (scope === "shared") {
            teamId = typeof body.teamId === "string" ? body.teamId.trim() : "";
            if (!teamId) {
              return sendJson(res, 400, {
                error: "team_id_required",
                message: "teamId is required for shared folders.",
              });
            }
            const srcMembership = isTeamMember(teamId, user.id);
            if (!srcMembership) return sendJson(res, 403, { error: "forbidden" });
            if (!hasTeamWriteAccess(srcMembership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
          }
          let targetTeamId = null;
          if (targetScope === "shared") {
            targetTeamId =
              (typeof body.targetTeamId === "string" && body.targetTeamId.trim()) ||
              (scope === "shared" ? teamId : null) ||
              null;
            if (!targetTeamId) {
              return sendJson(res, 400, {
                error: "team_id_required",
                message: "targetTeamId is required when moving folder to shared scope.",
              });
            }
            const dstMembership = isTeamMember(targetTeamId, user.id);
            if (!dstMembership) return sendJson(res, 403, { error: "forbidden" });
            if (!hasTeamWriteAccess(dstMembership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
          }

          let oldPath, newPath;
          try {
            oldPath = sanitizeFolder(body.oldPath);
            newPath = sanitizeFolder(body.newPath);
          } catch (e) {
            return sendJson(res, 400, { error: e.message });
          }
          if (!oldPath || !newPath) {
            return sendJson(res, 400, {
              error: "invalid_folder_path",
              message: "Both oldPath and newPath must be non-empty folder paths.",
            });
          }

          const scopeOrTeamChanged = scope !== targetScope || (teamId || null) !== (targetTeamId || null);
          if (!scopeOrTeamChanged && (newPath === oldPath || newPath.startsWith(`${oldPath}/`))) {
            return sendJson(res, 400, {
              error: "invalid_folder_move",
              message: "Cannot rename or move a folder into itself.",
            });
          }

          const srcDbOwner = scope === "personal" ? user.id : "";
          const srcDbTeam = scope === "shared" ? teamId : "";
          const dstDbOwner = targetScope === "personal" ? user.id : "";
          const dstDbTeam = targetScope === "shared" ? targetTeamId : "";
          const dstFileOwner = targetScope === "personal" ? user.id : null;
          const likePattern = `${escapeSqlLike(oldPath)}/%`;

          const affectedFiles =
            scope === "personal"
              ? db
                  .prepare(
                    `SELECT * FROM team_files
                     WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL
                       AND (folder = ? OR folder LIKE ? ESCAPE '\\')`
                  )
                  .all(user.id, oldPath, likePattern)
              : db
                  .prepare(
                    `SELECT * FROM team_files
                     WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL
                       AND (folder = ? OR folder LIKE ? ESCAPE '\\')`
                  )
                  .all(teamId, oldPath, likePattern);

          const srcMembership = scope === "shared" ? isTeamMember(teamId, user.id) : null;
          if (scope === "shared" && scopeOrTeamChanged) {
            for (const fileRow of affectedFiles) {
              const lockCheck = checkEditLock(fileRow, user, srcMembership, body.forceUnlock === true);
              if (!lockCheck.ok) {
                return sendJson(res, lockCheck.status, lockCheck.body);
              }
            }
          }

          // Check destination quotas when moving across scope or team
          if (scopeOrTeamChanged && affectedFiles.length > 0) {
            if (targetScope === "shared") {
              const sharedCount = Number(
                db
                  .prepare(
                    "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL"
                  )
                  .get(targetTeamId)?.cnt || 0
              );
              if (sharedCount + affectedFiles.length > quotas.maxSharedFilesPerTeam) {
                return sendJson(res, 403, {
                  error: "quota_exceeded",
                  message: `Team shared file quota (${quotas.maxSharedFilesPerTeam}) would be exceeded.`,
                });
              }
            } else {
              const personalCount = Number(
                db
                  .prepare(
                    "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL"
                  )
                  .get(user.id)?.cnt || 0
              );
              if (personalCount + affectedFiles.length > quotas.maxPersonalFiles) {
                return sendJson(res, 403, {
                  error: "quota_exceeded",
                  message: `Personal file quota (${quotas.maxPersonalFiles}) would be exceeded.`,
                });
              }
            }
          }

          const now = new Date().toISOString();
          const userJson = JSON.stringify(user);
          const { updatedFolders, updatedFileIds } = withTransaction(db, () => {
            const existingFolders = db
              .prepare(
                `SELECT * FROM team_folders
                 WHERE scope = ? AND owner_id = ? AND team_id = ?
                   AND (path = ? OR path LIKE ? ESCAPE '\\')
                 ORDER BY path ASC`
              )
              .all(scope, srcDbOwner, srcDbTeam, oldPath, likePattern);

            // Ensure newPath and all its parent prefixes exist in destination
            const ensuredTarget = ensureFolderHierarchy(
              targetScope,
              dstFileOwner,
              targetTeamId,
              newPath,
              user.id,
              now
            );

            // Re-parent every child folder under oldPath
            const folderDtos = new Map();
            for (const f of ensuredTarget) folderDtos.set(f.path, f);

            for (const fRow of existingFolders) {
              const nextPath = fRow.path === oldPath ? newPath : newPath + fRow.path.slice(oldPath.length);
              db.prepare("DELETE FROM team_folders WHERE id = ?").run(fRow.id);
              const ensuredChild = ensureFolderHierarchy(
                targetScope,
                dstFileOwner,
                targetTeamId,
                nextPath,
                user.id,
                now
              );
              for (const dto of ensuredChild) folderDtos.set(dto.path, dto);
            }

            const movedIds = [];
            const updateFileStmt = scopeOrTeamChanged
              ? db.prepare(
                  `UPDATE team_files
                   SET scope = ?, owner_id = ?, team_id = ?, folder = ?, updated_by_json = ?, updated_at = ?,
                       locked_by = NULL, locked_by_name = NULL, locked_at = NULL
                   WHERE id = ?`
                )
              : db.prepare(
                  `UPDATE team_files
                   SET scope = ?, owner_id = ?, team_id = ?, folder = ?, updated_by_json = ?, updated_at = ?
                   WHERE id = ?`
                );

            for (const fileRow of affectedFiles) {
              const nextFolder =
                fileRow.folder === oldPath ? newPath : newPath + fileRow.folder.slice(oldPath.length);
              updateFileStmt.run(targetScope, dstFileOwner, targetTeamId, nextFolder, userJson, now, fileRow.id);
              const ensuredFileFolder = ensureFolderHierarchy(
                targetScope,
                dstFileOwner,
                targetTeamId,
                nextFolder,
                user.id,
                now
              );
              for (const dto of ensuredFileFolder) folderDtos.set(dto.path, dto);
              movedIds.push(fileRow.id);
            }

            return {
              updatedFolders: Array.from(folderDtos.values()).sort((a, b) => a.path.localeCompare(b.path)),
              updatedFileIds: movedIds,
            };
          });

          const updatedFileMetas = updatedFileIds
            .map((fid) => db.prepare("SELECT * FROM team_files WHERE id = ?").get(fid))
            .filter(Boolean)
            .map((r) => rowToFile(r, false));

          const targetFolderDto = updatedFolders.find((f) => f.path === newPath) || null;

          if (scopeOrTeamChanged) {
            broadcastScoped(scope, scope === "personal" ? user.id : null, teamId, {
              type: "folder.deleted",
              scope,
              teamId: scope === "shared" ? teamId : null,
              path: oldPath,
              mode: "move",
              affectedFileIds: updatedFileIds,
              movedTo: { scope: targetScope, teamId: targetTeamId, path: newPath },
              by: user,
            });
            if (scope === "shared" && teamId) {
              clearFilePresence(teamId, updatedFileIds);
            }
            broadcastScoped(targetScope, dstFileOwner, targetTeamId, {
              type: "folder.updated",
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
            broadcastScoped(scope, scope === "personal" ? user.id : null, teamId, {
              type: "folder.updated",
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

          return sendJson(res, 200, {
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

        if (pathname === "/api/team/folders" && method === "DELETE") {
          const body = await readJsonBody(req, 65536);
          const scope = String(body.scope || url.searchParams.get("scope") || "personal");
          if (!VALID_SCOPES.has(scope)) {
            return sendJson(res, 400, { error: "invalid_scope" });
          }
          let teamId = null;
          if (scope === "shared") {
            teamId = String(body.teamId || url.searchParams.get("teamId") || "").trim();
            if (!teamId) {
              return sendJson(res, 400, {
                error: "team_id_required",
                message: "teamId is required for shared folders.",
              });
            }
            const membership = isTeamMember(teamId, user.id);
            if (!membership) return sendJson(res, 403, { error: "forbidden" });
            if (!hasTeamWriteAccess(membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
          }
          let folderPath;
          try {
            folderPath = sanitizeFolder(body.path ?? url.searchParams.get("path") ?? "");
          } catch (e) {
            return sendJson(res, 400, { error: e.message });
          }
          if (!folderPath) {
            return sendJson(res, 400, { error: "invalid_folder_path", message: "Folder path cannot be empty." });
          }
          const modeRaw = String(body.mode || url.searchParams.get("mode") || "move_to_parent").trim().toLowerCase();
          if (modeRaw !== "move_to_parent" && modeRaw !== "trash") {
            return sendJson(res, 400, {
              error: "invalid_mode",
              message: "mode must be 'move_to_parent' or 'trash'.",
            });
          }

          const parentPath = getParentFolder(folderPath);
          const dbOwner = scope === "personal" ? user.id : "";
          const dbTeam = scope === "shared" ? teamId : "";
          const ownerId = scope === "personal" ? user.id : null;
          const likePattern = `${escapeSqlLike(folderPath)}/%`;
          const now = new Date().toISOString();
          const userJson = JSON.stringify(user);

          const folderMembership = scope === "shared" ? isTeamMember(teamId, user.id) : null;
          if (scope === "shared" && modeRaw === "trash") {
            const lockedInFolder = db
              .prepare(
                `SELECT * FROM team_files
                 WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL
                   AND locked_by IS NOT NULL AND locked_by != ?
                   AND (folder = ? OR folder LIKE ? ESCAPE '\\')
                 LIMIT 1`
              )
              .get(teamId, user.id, folderPath, likePattern);
            if (lockedInFolder) {
              const forceUnlock =
                body.forceUnlock === true ||
                url.searchParams.get("forceUnlock") === "1" ||
                url.searchParams.get("forceUnlock") === "true";
              const lockCheck = checkEditLock(lockedInFolder, user, folderMembership, forceUnlock);
              if (!lockCheck.ok) {
                return sendJson(res, lockCheck.status, lockCheck.body);
              }
            }
          }

          const affectedFileIds = withTransaction(db, () => {
            db.prepare(
              `DELETE FROM team_folders
               WHERE scope = ? AND owner_id = ? AND team_id = ?
                 AND (path = ? OR path LIKE ? ESCAPE '\\')`
            ).run(scope, dbOwner, dbTeam, folderPath, likePattern);

            const fileRows =
              scope === "personal"
                ? db
                    .prepare(
                      `SELECT id FROM team_files
                       WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL
                         AND (folder = ? OR folder LIKE ? ESCAPE '\\')`
                    )
                    .all(user.id, folderPath, likePattern)
                : db
                    .prepare(
                      `SELECT id FROM team_files
                       WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL
                         AND (folder = ? OR folder LIKE ? ESCAPE '\\')`
                    )
                    .all(teamId, folderPath, likePattern);

            const ids = fileRows.map((r) => r.id);
            if (ids.length > 0) {
              if (modeRaw === "trash") {
                const trashStmt = db.prepare(
                  `UPDATE team_files
                   SET deleted_at = ?, deleted_by = ?, deleted_by_name = ?,
                       locked_by = NULL, locked_by_name = NULL, locked_at = NULL
                   WHERE id = ?`
                );
                for (const fid of ids) {
                  trashStmt.run(now, user.id, user.name, fid);
                }
              } else {
                if (parentPath) {
                  ensureFolderHierarchy(scope, ownerId, teamId, parentPath, user.id, now);
                }
                const moveStmt = db.prepare(
                  "UPDATE team_files SET folder = ?, updated_by_json = ?, updated_at = ? WHERE id = ?"
                );
                for (const fid of ids) {
                  moveStmt.run(parentPath, userJson, now, fid);
                }
              }
            }
            return ids;
          });

          broadcastScoped(scope, ownerId, teamId, {
            type: "folder.deleted",
            scope,
            teamId: scope === "shared" ? teamId : null,
            path: folderPath,
            parentPath,
            mode: modeRaw,
            affectedFileIds,
            by: user,
          });
          if (modeRaw === "trash" && scope === "shared" && teamId) {
            clearFilePresence(teamId, affectedFileIds);
          }

          return sendJson(res, 200, {
            ok: true,
            scope,
            teamId: scope === "shared" ? teamId : null,
            path: folderPath,
            parentPath,
            mode: modeRaw,
            affectedFileIds,
          });
        }

        // ---- Trash / Soft-Delete ----

        if (pathname === "/api/team/trash" && method === "GET") {
          const rawTeamId = (url.searchParams.get("teamId") || "").trim();
          const teamId = rawTeamId || null;
          let sharedRows = [];
          if (teamId) {
            if (!isTeamMember(teamId, user.id)) {
              return sendJson(res, 403, { error: "forbidden" });
            }
            sharedRows = db
              .prepare(
                "SELECT * FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NOT NULL ORDER BY deleted_at DESC"
              )
              .all(teamId);
          } else {
            sharedRows = db
              .prepare(
                `SELECT tf.* FROM team_files tf
                 JOIN team_members tm ON tm.team_id = tf.team_id AND tm.user_id = ?
                 WHERE tf.scope = 'shared' AND tf.deleted_at IS NOT NULL
                 ORDER BY tf.deleted_at DESC`
              )
              .all(user.id);
          }
          const personalRows = db
            .prepare(
              "SELECT * FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NOT NULL ORDER BY deleted_at DESC"
            )
            .all(user.id);
          const personal = personalRows.map((r) => rowToFile(r, false));
          const shared = sharedRows.map((r) => rowToFile(r, false));
          const files = [...personal, ...shared].sort((a, b) =>
            String(b.deletedAt || "").localeCompare(String(a.deletedAt || ""))
          );
          return sendJson(res, 200, { personal, shared, files, teamId });
        }

        const trashItemMatch = pathname.match(/^\/api\/team\/trash\/(personal|shared)\/([^/]+?)(?:\/(restore))?$/);
        if (trashItemMatch) {
          const scope = trashItemMatch[1];
          const id = safeDecodeURIComponent(trashItemMatch[2]);
          const action = trashItemMatch[3] || null;

          if (action === "restore" && method === "POST") {
            const access = loadAccessibleFile(scope, id, user.id, { onlyDeleted: true });
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            const row = access.row;
            if (scope === "shared" && !hasTeamWriteAccess(access.membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
            if (scope === "shared") {
              const sharedCount = Number(
                db
                  .prepare(
                    "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL"
                  )
                  .get(row.team_id)?.cnt || 0
              );
              if (sharedCount >= quotas.maxSharedFilesPerTeam) {
                return sendJson(res, 403, {
                  error: "quota_exceeded",
                  message: `Team shared file quota (${quotas.maxSharedFilesPerTeam}) reached.`,
                });
              }
            } else {
              const personalCount = Number(
                db
                  .prepare(
                    "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL"
                  )
                  .get(user.id)?.cnt || 0
              );
              if (personalCount >= quotas.maxPersonalFiles) {
                return sendJson(res, 403, {
                  error: "quota_exceeded",
                  message: `Personal file quota (${quotas.maxPersonalFiles}) reached.`,
                });
              }
            }

            const now = new Date().toISOString();
            const userJson = JSON.stringify(user);
            withTransaction(db, () => {
              db.prepare(
                `UPDATE team_files
                 SET deleted_at = NULL, deleted_by = NULL, deleted_by_name = NULL, updated_by_json = ?, updated_at = ?
                 WHERE id = ?`
              ).run(userJson, now, id);
              if (row.folder) {
                ensureFolderHierarchy(scope, row.owner_id, row.team_id, row.folder, user.id, now);
              }
            });

            const restored = rowToFile(db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
            broadcastFileEvent("file.created", scope, row.owner_id, row.team_id, restored, user, "Restored from Trash");
            return sendJson(res, 200, { file: restored });
          }

          if (!action && method === "DELETE") {
            const access = loadAccessibleFile(scope, id, user.id, { onlyDeleted: true });
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            const row = access.row;
            if (scope === "shared" && !hasTeamWriteAccess(access.membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
            withTransaction(db, () => {
              db.prepare("DELETE FROM file_versions WHERE file_id = ?").run(id);
              db.prepare("DELETE FROM team_files WHERE id = ?").run(id);
            });
            return sendJson(res, 200, {
              ok: true,
              id,
              scope,
              teamId: row.team_id || null,
              permanent: true,
            });
          }
        }

        // ---- Shared Team Tool Cribs & Setup Presets ----

        if (pathname === "/api/team/cribs" && method === "GET") {
          const teamId = (url.searchParams.get("teamId") || "").trim();
          if (!teamId) {
            return sendJson(res, 400, { error: "team_id_required", message: "teamId is required." });
          }
          if (!isTeamMember(teamId, user.id)) {
            return sendJson(res, 403, { error: "forbidden" });
          }
          const row = db.prepare("SELECT * FROM team_cribs WHERE team_id = ?").get(teamId);
          let crib = null;
          if (row) {
            try {
              crib = JSON.parse(row.payload_json);
            } catch {
              crib = null;
            }
          }
          return sendJson(res, 200, {
            teamId,
            crib,
            payload: crib,
            updatedBy: row?.updated_by || null,
            updatedByName: row?.updated_by_name || null,
            updatedAt: row?.updated_at || null,
          });
        }

        if (pathname === "/api/team/cribs" && method === "PUT") {
          const body = await readJsonBody(req, maxJsonBodyBytes);
          const teamId = String(body.teamId || url.searchParams.get("teamId") || "").trim();
          if (!teamId) {
            return sendJson(res, 400, { error: "team_id_required", message: "teamId is required." });
          }
          const membership = isTeamMember(teamId, user.id);
          if (!membership) {
            return sendJson(res, 403, { error: "forbidden" });
          }
          if (!hasTeamWriteAccess(membership)) {
            return sendJson(res, 403, {
              error: "viewer_read_only",
              message: "Viewers have read-only access to team tool cribs.",
            });
          }
          const cribPayload = body.crib !== undefined ? body.crib : body.payload;
          if (
            cribPayload === undefined ||
            cribPayload === null ||
            typeof cribPayload !== "object" ||
            Array.isArray(cribPayload)
          ) {
            return sendJson(res, 400, {
              error: "invalid_crib",
              message: "crib payload must be a JSON object.",
            });
          }
          const payloadJson = JSON.stringify(cribPayload);
          if (Buffer.byteLength(payloadJson, "utf8") > quotas.maxFileBytes) {
            return sendJson(res, 413, {
              error: "crib_too_large",
              message: `Tool crib exceeds maximum size of ${quotas.maxFileBytes} bytes.`,
            });
          }
          const now = new Date().toISOString();
          db.prepare(
            `
            INSERT INTO team_cribs (team_id, payload_json, updated_by, updated_by_name, updated_at)
            VALUES (?, ?, ?, ?, ?)
            ON CONFLICT(team_id) DO UPDATE SET
              payload_json = excluded.payload_json,
              updated_by = excluded.updated_by,
              updated_by_name = excluded.updated_by_name,
              updated_at = excluded.updated_at
          `
          ).run(teamId, payloadJson, user.id, user.name, now);

          broadcastScoped("shared", null, teamId, {
            type: "crib.updated",
            teamId,
            crib: cribPayload,
            payload: cribPayload,
            updatedBy: user.id,
            updatedByName: user.name,
            updatedAt: now,
            by: user,
          });

          return sendJson(res, 200, {
            teamId,
            crib: cribPayload,
            payload: cribPayload,
            updatedBy: user.id,
            updatedByName: user.name,
            updatedAt: now,
          });
        }

        // ---- Files & Version History ----

        if (pathname === "/api/team/files" && method === "GET") {
          const rawTeamId = (url.searchParams.get("teamId") || "").trim();
          const teamId = rawTeamId || null;
          let sharedRows = [];
          if (teamId) {
            if (!isTeamMember(teamId, user.id)) {
              return sendJson(res, 403, { error: "forbidden" });
            }
            sharedRows = db
              .prepare(
                "SELECT * FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL ORDER BY updated_at DESC"
              )
              .all(teamId);
          }
          const personalRows = db
            .prepare(
              "SELECT * FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL ORDER BY updated_at DESC"
            )
            .all(user.id);
          const folders = listMergedFolders(user.id, teamId, personalRows, sharedRows);
          return sendJson(res, 200, {
            personal: personalRows.map((r) => rowToFile(r, false)),
            shared: sharedRows.map((r) => rowToFile(r, false)),
            folders,
            teamId,
          });
        }

        if (pathname === "/api/team/files" && method === "POST") {
          const body = await readJsonBody(req, maxJsonBodyBytes);
          const scope = String(body.scope || "personal");
          if (!VALID_SCOPES.has(scope)) {
            return sendJson(res, 400, { error: "invalid_scope" });
          }
          let teamId = null;
          if (scope === "shared") {
            teamId = typeof body.teamId === "string" ? body.teamId.trim() : "";
            if (!teamId) {
              return sendJson(res, 400, {
                error: "team_id_required",
                message: "teamId is required for shared files.",
              });
            }
            const membership = isTeamMember(teamId, user.id);
            if (!membership) {
              return sendJson(res, 403, { error: "forbidden" });
            }
            if (!hasTeamWriteAccess(membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
            const sharedCount = Number(
              db
                .prepare(
                  "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL"
                )
                .get(teamId)?.cnt || 0
            );
            if (sharedCount >= quotas.maxSharedFilesPerTeam) {
              return sendJson(res, 403, {
                error: "quota_exceeded",
                message: `Team shared file quota (${quotas.maxSharedFilesPerTeam}) reached.`,
              });
            }
          } else {
            const personalCount = Number(
              db
                .prepare(
                  "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL"
                )
                .get(user.id)?.cnt || 0
            );
            if (personalCount >= quotas.maxPersonalFiles) {
              return sendJson(res, 403, {
                error: "quota_exceeded",
                message: `Personal file quota (${quotas.maxPersonalFiles}) reached.`,
              });
            }
          }

          let name, folder;
          try {
            name = sanitizeFileName(body.name);
            folder = sanitizeFolder(body.folder || "");
          } catch (e) {
            return sendJson(res, 400, { error: e.message });
          }
          const source = typeof body.source === "string" ? body.source : "";
          if (Buffer.byteLength(source, "utf8") > quotas.maxFileBytes) {
            return sendJson(res, 413, {
              error: "source_too_large",
              message: `File exceeds maximum size of ${quotas.maxFileBytes} bytes.`,
            });
          }

          const id = randomUUID();
          const now = new Date().toISOString();
          const ownerId = scope === "personal" ? user.id : null;
          const userJson = JSON.stringify(user);
          const note =
            typeof body.note === "string" && body.note.trim() ? body.note.trim().slice(0, 200) : "Initial version";

          withTransaction(db, () => {
            db.prepare(
              `
              INSERT INTO team_files (id, scope, owner_id, team_id, folder, name, source, flavor, material, version, created_by_json, updated_by_json, created_at, updated_at)
              VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, 1, ?, ?, ?, ?)
            `
            ).run(
              id,
              scope,
              ownerId,
              teamId,
              folder,
              name,
              source,
              body.flavor || null,
              body.material || null,
              userJson,
              userJson,
              now,
              now
            );
            if (folder) {
              ensureFolderHierarchy(scope, ownerId, teamId, folder, user.id, now);
            }
            recordFileVersion(id, 1, name, folder, source, note, userJson, now);
          });

          const created = rowToFile(db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
          broadcastFileEvent("file.created", scope, ownerId, teamId, created, user, note);
          return sendJson(res, 201, { file: created });
        }

        // Version history routes:
        // GET  /api/team/files/:scope/:id/versions
        // GET  /api/team/files/:scope/:id/versions/:ver
        // POST /api/team/files/:scope/:id/versions/:ver/restore
        const verMatch = pathname.match(
          /^\/api\/team\/files\/(personal|shared)\/([^/]+)\/versions(?:\/(\d+)(?:\/(restore))?)?$/
        );
        if (verMatch) {
          const scope = verMatch[1];
          const id = safeDecodeURIComponent(verMatch[2]);
          const verStr = verMatch[3] || null;
          const verAction = verMatch[4] || null;

          const access = loadAccessibleFile(scope, id, user.id);
          if (!access.ok) {
            return sendJson(res, access.status, { error: access.error });
          }
          const row = access.row;

          if (!verStr && method === "GET") {
            const rows = db
              .prepare(
                `
                SELECT version, name, folder, source, note, updated_by_json, created_at
                FROM file_versions
                WHERE file_id = ?
                ORDER BY version DESC, id DESC
              `
              )
              .all(id);
            const versions = rows.map((r) => ({
              version: Number(r.version),
              name: r.name,
              folder: r.folder || "",
              note: r.note || null,
              updatedBy: parseUserJson(r.updated_by_json),
              createdAt: r.created_at,
              sizeBytes: Buffer.byteLength(r.source || "", "utf8"),
            }));
            return sendJson(res, 200, { versions });
          }

          if (verStr && !verAction && method === "GET") {
            const verNum = Number(verStr);
            if (!Number.isInteger(verNum) || verNum < 1) {
              return sendJson(res, 400, { error: "invalid_version" });
            }
            const snap = db
              .prepare(
                `
                SELECT version, name, folder, source, note, updated_by_json, created_at
                FROM file_versions
                WHERE file_id = ? AND version = ?
                ORDER BY id DESC LIMIT 1
              `
              )
              .get(id, verNum);
            if (!snap) {
              return sendJson(res, 404, { error: "version_not_found" });
            }
            return sendJson(res, 200, {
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
            if (scope === "shared" && !hasTeamWriteAccess(access.membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
            const body = await readJsonBody(req, 65536);
            const lockCheck = checkEditLock(row, user, access.membership, body.forceUnlock === true);
            if (!lockCheck.ok) {
              return sendJson(res, lockCheck.status, lockCheck.body);
            }
            const verNum = Number(verStr);
            if (!Number.isInteger(verNum) || verNum < 1) {
              return sendJson(res, 400, { error: "invalid_version" });
            }
            const snap = db
              .prepare(
                `
                SELECT version, name, folder, source
                FROM file_versions
                WHERE file_id = ? AND version = ?
                ORDER BY id DESC LIMIT 1
              `
              )
              .get(id, verNum);
            if (!snap) {
              return sendJson(res, 404, { error: "version_not_found" });
            }

            const nextVersion = Number(row.version) + 1;
            const now = new Date().toISOString();
            const userJson = JSON.stringify(user);
            const restoreNote = `Restored from v${verNum}`;

            withTransaction(db, () => {
              if (lockCheck.clearedLock) {
                db.prepare(
                  `
                  UPDATE team_files
                  SET name = ?, folder = ?, source = ?, version = ?, updated_by_json = ?, updated_at = ?,
                      locked_by = NULL, locked_by_name = NULL, locked_at = NULL
                  WHERE id = ?
                `
                ).run(snap.name, snap.folder || "", snap.source, nextVersion, userJson, now, id);
              } else {
                db.prepare(
                  `
                  UPDATE team_files
                  SET name = ?, folder = ?, source = ?, version = ?, updated_by_json = ?, updated_at = ?
                  WHERE id = ?
                `
                ).run(snap.name, snap.folder || "", snap.source, nextVersion, userJson, now, id);
              }
              if (snap.folder) {
                ensureFolderHierarchy(scope, row.owner_id, row.team_id, snap.folder, user.id, now);
              }
              recordFileVersion(id, nextVersion, snap.name, snap.folder || "", snap.source, restoreNote, userJson, now);
            });

            const restored = rowToFile(db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
            if (lockCheck.clearedLock) {
              broadcastFileLock(row.team_id, id, null, null, null, user);
            }
            broadcastFileEvent("file.updated", scope, row.owner_id, row.team_id, restored, user, restoreNote);
            return sendJson(res, 200, { file: restored });
          }
        }

        // File CRUD + Move / Copy / Lock / Unlock:
        // /api/team/files/:scope/:id(/move|/copy|/lock|/unlock)?
        const m = pathname.match(/^\/api\/team\/files\/(personal|shared)\/([^/]+?)(?:\/(move|copy|lock|unlock))?$/);
        if (m) {
          const scope = m[1];
          const id = safeDecodeURIComponent(m[2]);
          const action = m[3] || null;

          if (!action && method === "GET") {
            const access = loadAccessibleFile(scope, id, user.id);
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            return sendJson(res, 200, { file: rowToFile(access.row, true) });
          }

          if (!action && method === "PUT") {
            const access = loadAccessibleFile(scope, id, user.id);
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            const row = access.row;
            if (scope === "shared" && !hasTeamWriteAccess(access.membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
            const body = await readJsonBody(req, maxJsonBodyBytes);
            const lockCheck = checkEditLock(row, user, access.membership, body.forceUnlock === true);
            if (!lockCheck.ok) {
              return sendJson(res, lockCheck.status, lockCheck.body);
            }
            const expectedVersion = body.expectedVersion != null ? Number(body.expectedVersion) : null;
            const force = body.force === true;
            if (expectedVersion !== null && !force && Number(row.version) !== expectedVersion) {
              return sendJson(res, 409, { error: "conflict", current: rowToFile(row, true) });
            }
            let name = row.name;
            let folder = row.folder || "";
            try {
              if (body.name !== undefined) name = sanitizeFileName(body.name);
              if (body.folder !== undefined) folder = sanitizeFolder(body.folder);
            } catch (e) {
              return sendJson(res, 400, { error: e.message });
            }
            const source = typeof body.source === "string" ? body.source : row.source;
            if (Buffer.byteLength(source, "utf8") > quotas.maxFileBytes) {
              return sendJson(res, 413, {
                error: "source_too_large",
                message: `File exceeds maximum size of ${quotas.maxFileBytes} bytes.`,
              });
            }
            const flavor = body.flavor !== undefined ? body.flavor : row.flavor;
            const material = body.material !== undefined ? body.material : row.material;
            const note = typeof body.note === "string" && body.note.trim() ? body.note.trim().slice(0, 200) : null;
            const nextVersion = Number(row.version) + 1;
            const now = new Date().toISOString();
            const userJson = JSON.stringify(user);

            withTransaction(db, () => {
              if (lockCheck.clearedLock) {
                db.prepare(
                  `
                  UPDATE team_files
                  SET name = ?, folder = ?, source = ?, flavor = ?, material = ?, version = ?, updated_by_json = ?, updated_at = ?,
                      locked_by = NULL, locked_by_name = NULL, locked_at = NULL
                  WHERE id = ?
                `
                ).run(name, folder, source, flavor, material, nextVersion, userJson, now, id);
              } else {
                db.prepare(
                  `
                  UPDATE team_files
                  SET name = ?, folder = ?, source = ?, flavor = ?, material = ?, version = ?, updated_by_json = ?, updated_at = ?
                  WHERE id = ?
                `
                ).run(name, folder, source, flavor, material, nextVersion, userJson, now, id);
              }
              if (folder) {
                ensureFolderHierarchy(scope, row.owner_id, row.team_id, folder, user.id, now);
              }
              recordFileVersion(id, nextVersion, name, folder, source, note, userJson, now);
            });

            const updated = rowToFile(db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
            if (lockCheck.clearedLock) {
              broadcastFileLock(row.team_id, id, null, null, null, user);
            }
            broadcastFileEvent("file.updated", scope, row.owner_id, row.team_id, updated, user, note);
            return sendJson(res, 200, { file: updated });
          }

          if (!action && method === "DELETE") {
            const access = loadAccessibleFile(scope, id, user.id);
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            const row = access.row;
            if (scope === "shared" && !hasTeamWriteAccess(access.membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
            const forceUnlock =
              url.searchParams.get("forceUnlock") === "1" || url.searchParams.get("forceUnlock") === "true";
            const lockCheck = checkEditLock(row, user, access.membership, forceUnlock);
            if (!lockCheck.ok) {
              return sendJson(res, lockCheck.status, lockCheck.body);
            }
            const permanent =
              url.searchParams.get("permanent") === "1" || url.searchParams.get("permanent") === "true";
            const now = new Date().toISOString();
            if (permanent) {
              withTransaction(db, () => {
                db.prepare("DELETE FROM file_versions WHERE file_id = ?").run(id);
                db.prepare("DELETE FROM team_files WHERE id = ?").run(id);
              });
            } else {
              db.prepare(
                `UPDATE team_files
                 SET deleted_at = ?, deleted_by = ?, deleted_by_name = ?,
                     locked_by = NULL, locked_by_name = NULL, locked_at = NULL
                 WHERE id = ?`
              ).run(now, user.id, user.name, id);
            }
            broadcastScoped(scope, row.owner_id, row.team_id, {
              type: "file.deleted",
              scope,
              teamId: scope === "shared" ? row.team_id || null : null,
              id,
              trashed: !permanent,
              by: user,
            });
            if (scope === "shared" && row.team_id) {
              clearFilePresence(row.team_id, id);
            }
            return sendJson(res, 200, {
              ok: true,
              id,
              scope,
              teamId: row.team_id || null,
              trashed: !permanent,
              deletedAt: permanent ? null : now,
            });
          }

          if (action === "lock" && method === "POST") {
            if (scope !== "shared") {
              return sendJson(res, 400, {
                error: "shared_scope_required",
                message: "Edit locks are only supported on shared team files.",
              });
            }
            const access = loadAccessibleFile(scope, id, user.id);
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            const row = access.row;
            if (!hasTeamWriteAccess(access.membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers cannot lock files for editing.",
              });
            }
            const body = await readJsonBody(req, 65536);
            if (row.locked_by && row.locked_by !== user.id) {
              if (!(body.force === true && hasTeamAdminAccess(access.membership))) {
                return sendJson(res, 423, {
                  error: "file_locked",
                  message: `File is already locked by ${row.locked_by_name || "another user"}.`,
                  lockedBy: row.locked_by,
                  lockedByName: row.locked_by_name || null,
                  lockedAt: row.locked_at || null,
                });
              }
            }
            const now = new Date().toISOString();
            db.prepare("UPDATE team_files SET locked_by = ?, locked_by_name = ?, locked_at = ? WHERE id = ?").run(
              user.id,
              user.name,
              now,
              id
            );
            const updated = rowToFile(db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), false);
            broadcastFileLock(row.team_id, id, user.id, user.name, now, user);
            return sendJson(res, 200, {
              ok: true,
              file: updated,
              lock: {
                userId: user.id,
                lockedBy: user.id,
                name: user.name,
                lockedByName: user.name,
                lockedAt: now,
              },
            });
          }

          if (action === "unlock" && method === "POST") {
            if (scope !== "shared") {
              return sendJson(res, 400, {
                error: "shared_scope_required",
                message: "Edit locks are only supported on shared team files.",
              });
            }
            const access = loadAccessibleFile(scope, id, user.id);
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            const row = access.row;
            if (!hasTeamWriteAccess(access.membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers cannot unlock files.",
              });
            }
            const body = await readJsonBody(req, 65536);
            if (row.locked_by && row.locked_by !== user.id) {
              if (!(body.force === true && hasTeamAdminAccess(access.membership))) {
                return sendJson(res, 403, {
                  error: "lock_owner_required",
                  message: "Only the lock holder or a team owner/admin can unlock this file.",
                });
              }
            }
            db.prepare("UPDATE team_files SET locked_by = NULL, locked_by_name = NULL, locked_at = NULL WHERE id = ?").run(
              id
            );
            const updated = rowToFile(db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), false);
            broadcastFileLock(row.team_id, id, null, null, null, user);
            return sendJson(res, 200, {
              ok: true,
              file: updated,
              lock: null,
            });
          }

          if (action === "move" && method === "POST") {
            const access = loadAccessibleFile(scope, id, user.id);
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            const row = access.row;
            if (scope === "shared" && !hasTeamWriteAccess(access.membership)) {
              return sendJson(res, 403, {
                error: "viewer_read_only",
                message: "Viewers have read-only access to team workspaces.",
              });
            }
            const body = await readJsonBody(req, 65536);
            const lockCheck = checkEditLock(row, user, access.membership, body.forceUnlock === true);
            if (!lockCheck.ok) {
              return sendJson(res, lockCheck.status, lockCheck.body);
            }
            const targetScope = String(body.targetScope || scope);
            if (!VALID_SCOPES.has(targetScope)) {
              return sendJson(res, 400, { error: "invalid_target_scope" });
            }

            let targetTeamId = null;
            if (targetScope === "shared") {
              targetTeamId =
                (typeof body.targetTeamId === "string" && body.targetTeamId.trim()) ||
                (scope === "shared" ? row.team_id : null) ||
                null;
              if (!targetTeamId) {
                return sendJson(res, 400, {
                  error: "team_id_required",
                  message: "targetTeamId is required when moving to shared scope.",
                });
              }
              const targetMembership = isTeamMember(targetTeamId, user.id);
              if (!targetMembership) {
                return sendJson(res, 403, { error: "forbidden" });
              }
              if (!hasTeamWriteAccess(targetMembership)) {
                return sendJson(res, 403, {
                  error: "viewer_read_only",
                  message: "Viewers have read-only access to team workspaces.",
                });
              }
              if (scope !== "shared" || row.team_id !== targetTeamId) {
                const sharedCount = Number(
                  db
                    .prepare(
                      "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL"
                    )
                    .get(targetTeamId)?.cnt || 0
                );
                if (sharedCount >= quotas.maxSharedFilesPerTeam) {
                  return sendJson(res, 403, {
                    error: "quota_exceeded",
                    message: `Team shared file quota (${quotas.maxSharedFilesPerTeam}) reached.`,
                  });
                }
              }
            } else if (scope !== "personal") {
              const personalCount = Number(
                db
                  .prepare(
                    "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL"
                  )
                  .get(user.id)?.cnt || 0
              );
              if (personalCount >= quotas.maxPersonalFiles) {
                return sendJson(res, 403, {
                  error: "quota_exceeded",
                  message: `Personal file quota (${quotas.maxPersonalFiles}) reached.`,
                });
              }
            }

            let targetName = row.name;
            let targetFolder = row.folder || "";
            try {
              if (body.targetName !== undefined) targetName = sanitizeFileName(body.targetName);
              if (body.targetFolder !== undefined) targetFolder = sanitizeFolder(body.targetFolder);
            } catch (e) {
              return sendJson(res, 400, { error: e.message });
            }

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

            withTransaction(db, () => {
              if (scopeOrTeamChanged || lockCheck.clearedLock) {
                db.prepare(
                  `
                  UPDATE team_files
                  SET scope = ?, owner_id = ?, team_id = ?, folder = ?, name = ?, version = ?, updated_by_json = ?, updated_at = ?,
                      locked_by = NULL, locked_by_name = NULL, locked_at = NULL
                  WHERE id = ?
                `
                ).run(targetScope, newOwnerId, targetTeamId, targetFolder, targetName, nextVersion, userJson, now, id);
              } else {
                db.prepare(
                  `
                  UPDATE team_files
                  SET scope = ?, owner_id = ?, team_id = ?, folder = ?, name = ?, version = ?, updated_by_json = ?, updated_at = ?
                  WHERE id = ?
                `
                ).run(targetScope, newOwnerId, targetTeamId, targetFolder, targetName, nextVersion, userJson, now, id);
              }
              if (targetFolder) {
                ensureFolderHierarchy(targetScope, newOwnerId, targetTeamId, targetFolder, user.id, now);
              }
              recordFileVersion(id, nextVersion, targetName, targetFolder, row.source, moveNote, userJson, now);
            });

            const moved = rowToFile(db.prepare("SELECT * FROM team_files WHERE id = ?").get(id), true);
            if (scopeOrTeamChanged) {
              broadcastScoped(scope, row.owner_id, row.team_id, {
                type: "file.deleted",
                scope,
                teamId: scope === "shared" ? row.team_id || null : null,
                id,
                by: user,
              });
              if (scope === "shared" && row.team_id) {
                clearFilePresence(row.team_id, id);
              }
              broadcastFileEvent("file.created", targetScope, newOwnerId, targetTeamId, moved, user, moveNote);
            } else {
              if (lockCheck.clearedLock) {
                broadcastFileLock(row.team_id, id, null, null, null, user);
              }
              broadcastFileEvent("file.updated", targetScope, newOwnerId, targetTeamId, moved, user, moveNote);
            }
            return sendJson(res, 200, { file: moved });
          }

          if (action === "copy" && method === "POST") {
            const access = loadAccessibleFile(scope, id, user.id);
            if (!access.ok) return sendJson(res, access.status, { error: access.error });
            const row = access.row;
            const body = await readJsonBody(req, 65536);
            const targetScope = String(body.targetScope || scope);
            if (!VALID_SCOPES.has(targetScope)) {
              return sendJson(res, 400, { error: "invalid_target_scope" });
            }

            let targetTeamId = null;
            if (targetScope === "shared") {
              targetTeamId =
                (typeof body.targetTeamId === "string" && body.targetTeamId.trim()) ||
                (scope === "shared" ? row.team_id : null) ||
                null;
              if (!targetTeamId) {
                return sendJson(res, 400, {
                  error: "team_id_required",
                  message: "targetTeamId is required when copying to shared scope.",
                });
              }
              const targetMembership = isTeamMember(targetTeamId, user.id);
              if (!targetMembership) {
                return sendJson(res, 403, { error: "forbidden" });
              }
              if (!hasTeamWriteAccess(targetMembership)) {
                return sendJson(res, 403, {
                  error: "viewer_read_only",
                  message: "Viewers have read-only access to team workspaces.",
                });
              }
              const sharedCount = Number(
                db
                  .prepare(
                    "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'shared' AND team_id = ? AND deleted_at IS NULL"
                  )
                  .get(targetTeamId)?.cnt || 0
              );
              if (sharedCount >= quotas.maxSharedFilesPerTeam) {
                return sendJson(res, 403, {
                  error: "quota_exceeded",
                  message: `Team shared file quota (${quotas.maxSharedFilesPerTeam}) reached.`,
                });
              }
            } else {
              const personalCount = Number(
                db
                  .prepare(
                    "SELECT COUNT(*) AS cnt FROM team_files WHERE scope = 'personal' AND owner_id = ? AND deleted_at IS NULL"
                  )
                  .get(user.id)?.cnt || 0
              );
              if (personalCount >= quotas.maxPersonalFiles) {
                return sendJson(res, 403, {
                  error: "quota_exceeded",
                  message: `Personal file quota (${quotas.maxPersonalFiles}) reached.`,
                });
              }
            }

            let targetName = row.name;
            let targetFolder = row.folder || "";
            const hasExplicitName = body.targetName !== undefined && String(body.targetName).trim() !== "";
            try {
              if (hasExplicitName) targetName = sanitizeFileName(body.targetName);
              if (body.targetFolder !== undefined) targetFolder = sanitizeFolder(body.targetFolder);
            } catch (e) {
              return sendJson(res, 400, { error: e.message });
            }

            const newOwnerId = targetScope === "personal" ? user.id : null;
            if (!hasExplicitName) {
              const existingNames = getActiveFileNamesInFolder(targetScope, newOwnerId, targetTeamId, targetFolder);
              targetName = buildCollisionSafeCopyName(targetName, existingNames);
            }

            const newId = randomUUID();
            const now = new Date().toISOString();
            const userJson = JSON.stringify(user);
            const copyNote = `Copied from ${row.name}`;

            withTransaction(db, () => {
              db.prepare(
                `
                INSERT INTO team_files (id, scope, owner_id, team_id, folder, name, source, flavor, material, version, created_by_json, updated_by_json, created_at, updated_at)
                VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, 1, ?, ?, ?, ?)
              `
              ).run(
                newId,
                targetScope,
                newOwnerId,
                targetTeamId,
                targetFolder,
                targetName,
                row.source,
                row.flavor,
                row.material,
                userJson,
                userJson,
                now,
                now
              );
              if (targetFolder) {
                ensureFolderHierarchy(targetScope, newOwnerId, targetTeamId, targetFolder, user.id, now);
              }
              recordFileVersion(newId, 1, targetName, targetFolder, row.source, copyNote, userJson, now);
            });

            const copied = rowToFile(db.prepare("SELECT * FROM team_files WHERE id = ?").get(newId), true);
            broadcastFileEvent("file.created", targetScope, newOwnerId, targetTeamId, copied, user, copyNote);
            return sendJson(res, 201, { file: copied });
          }
        }

        return sendJson(res, 404, { error: "not_found" });
      }

      // 4. Static ClearNC Studio assets
      if (method === "GET" || method === "HEAD") {
        return serveStatic(req, res, pathname, url);
      }

      res.writeHead(405);
      res.end("Method Not Allowed");
    } catch (err) {
      const status = err && err.status ? err.status : 500;
      sendJson(res, status, { error: err?.message || "internal_error" });
    }
  });

  // WebSocket Upgrade handler at /api/team/ws (strictly scoped by verified activeTeamId)
  server.on("upgrade", async (req, socket, head) => {
    try {
      const url = new URL(req.url || "/", getRequestOrigin(req, env));
      if (url.pathname !== "/api/team/ws") {
        socket.write("HTTP/1.1 404 Not Found\r\nConnection: close\r\n\r\n");
        socket.destroy();
        return;
      }
      const user = await getSessionUserFromNodeReq(req, env);
      if (!user) {
        socket.write("HTTP/1.1 401 Unauthorized\r\nConnection: close\r\n\r\n");
        socket.destroy();
        return;
      }

      // Optional initial ?teamId= query parameter — strictly verify membership!
      const queryTeamId = (url.searchParams.get("teamId") || "").trim();
      const initialTeamId = queryTeamId && isTeamMember(queryTeamId, user.id) ? queryTeamId : null;

      const ws = acceptNodeWebSocket(
        req,
        socket,
        head,
        { user, activeTeamId: initialTeamId, openFileId: null, editing: false, editingLine: null },
        {
          onMessage: (client, text) => {
            client.markAlive();
            let msg;
            try {
              msg = JSON.parse(text);
            } catch {
              return;
            }
            if (!msg || typeof msg !== "object") return;

            if (msg.type === "ping") {
              client.send(JSON.stringify({ type: "pong" }));
              return;
            }

            if (msg.type === "team.subscribe") {
              const prevTeamId = client.attachment.activeTeamId;
              const nextTeamId = typeof msg.teamId === "string" && msg.teamId.trim() ? msg.teamId.trim() : null;

              if (!nextTeamId) {
                client.attachment.activeTeamId = null;
                client.attachment.openFileId = null;
                client.attachment.editing = false;
                client.attachment.editingLine = null;
                if (prevTeamId) broadcastPresence(prevTeamId);
                client.send(buildPresencePayload(null));
                return;
              }

              // Strictly verify membership in DB before subscribing!
              if (!isTeamMember(nextTeamId, client.attachment.user.id)) {
                client.send(JSON.stringify({ type: "error", error: "forbidden", teamId: nextTeamId }));
                return;
              }

              if (prevTeamId && prevTeamId !== nextTeamId) {
                client.attachment.openFileId = null;
                client.attachment.editing = false;
                client.attachment.editingLine = null;
                client.attachment.activeTeamId = nextTeamId;
                broadcastPresence(prevTeamId);
              } else {
                client.attachment.activeTeamId = nextTeamId;
              }
              client.send(buildPresencePayload(nextTeamId));
              return;
            }

            if (msg.type === "presence.open" || msg.type === "presence.editing") {
              const activeTeamId = client.attachment.activeTeamId;
              if (!activeTeamId || !isTeamMember(activeTeamId, client.attachment.user.id)) {
                return;
              }
              const msgTeamId = typeof msg.teamId === "string" && msg.teamId.trim() ? msg.teamId.trim() : activeTeamId;
              if (msgTeamId !== activeTeamId) {
                return;
              }
              const isShared = msg.scope === undefined || msg.scope === "shared";
              const nextFileId =
                isShared && typeof msg.fileId === "string" && msg.fileId.length > 0
                  ? msg.fileId
                  : msg.type === "presence.editing" && msg.fileId === undefined
                    ? client.attachment.openFileId
                    : null;
              client.attachment.openFileId = nextFileId;
              client.attachment.editing = Boolean(nextFileId && msg.editing);
              const lineNum = Number(msg.line);
              client.attachment.editingLine =
                nextFileId && msg.line != null && Number.isFinite(lineNum) && lineNum >= 1
                  ? Math.floor(lineNum)
                  : null;
              broadcastPresence(activeTeamId);
            }
          },
          onClose: (client) => {
            const prevTeamId = client.attachment?.activeTeamId || null;
            sockets.delete(client);
            if (prevTeamId) {
              broadcastPresence(prevTeamId);
            }
          },
        }
      );
      if (ws) {
        sockets.add(ws);
        ws.send(buildPresencePayload(initialTeamId));
      }
    } catch {
      socket.destroy();
    }
  });

  return {
    server,
    db,
    sockets,
    quotas,
    close: () =>
      new Promise((resolve) => {
        clearInterval(wsHeartbeatTimer);
        for (const ws of Array.from(sockets)) ws.close(1001, "Server shutting down");
        server.close(() => {
          try {
            db.close();
          } catch {
            // ignore
          }
          resolve();
        });
      }),
  };
}

// CLI entrypoint when executed directly (`node src/server.mjs`)
const isMain = process.argv[1] && path.resolve(process.argv[1]) === fileURLToPath(import.meta.url);
if (isMain) {
  const host = process.env.HOST || "127.0.0.1";
  const port = Number(process.env.PORT || 4720);
  const app = createTeamServer();
  app.server.listen(port, host, () => {
    console.log(
      `[clearnc-cloud-node] Listening on http://${host}:${port} (org="${process.env.ORG_NAME || "ClearNC Cloud"}", passwordAuth=${process.env.ALLOW_PASSWORD_AUTH !== "false"}, devAuth=${process.env.DEV_AUTH === "true"})`
    );
  });
  for (const sig of ["SIGINT", "SIGTERM"]) {
    process.on(sig, () => {
      app.close().then(() => process.exit(0));
    });
  }
}
