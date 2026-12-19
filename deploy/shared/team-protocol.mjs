/**
 * ClearNC Team Protocol — shared, runtime-neutral contract (Node.js 22+ AND Cloudflare Workers).
 *
 * Zero dependencies, zero Node built-ins, zero Web-platform globals beyond the JS language itself.
 * Both `deploy/node-team` and `deploy/cloudflare-team` import this file so that the RBAC matrix,
 * folder/file-name validation rules, quota defaults and WebSocket event names can never drift apart
 * again (Issue #60).
 *
 * Contents:
 *   1. Scopes, roles & the 4-tier RBAC permission matrix
 *   2. Folder path normalization / validation / subfolder helpers
 *   3. File-name validation & collision-safe copy names
 *   4. Misc pure helpers (email, slug, SQL LIKE escaping, quotas)
 *   5. WebSocket event / message type constants and the RFC 6455 handshake GUID
 */

// ---------------------------------------------------------------------------
// 1. Scopes, roles and RBAC
// ---------------------------------------------------------------------------

export const SCOPE_PERSONAL = "personal";
export const SCOPE_SHARED = "shared";
export const VALID_SCOPES = Object.freeze(new Set([SCOPE_PERSONAL, SCOPE_SHARED]));

export const ROLE_OWNER = "owner";
export const ROLE_ADMIN = "admin";
/**
 * The "editor" tier is persisted and transmitted on the wire as `member` (the original v2 wire name
 * used by the Studio client and existing databases). `editor` is accepted everywhere as an alias.
 */
export const ROLE_MEMBER = "member";
export const ROLE_EDITOR = ROLE_MEMBER;
export const ROLE_VIEWER = "viewer";

/** Canonical (persisted) roles, highest privilege first. */
export const ROLES = Object.freeze([ROLE_OWNER, ROLE_ADMIN, ROLE_MEMBER, ROLE_VIEWER]);
export const VALID_ROLES = Object.freeze(new Set(ROLES));
export const ROLE_ALIASES = Object.freeze({ editor: ROLE_MEMBER });
export const WRITE_ROLES = Object.freeze(new Set([ROLE_OWNER, ROLE_ADMIN, ROLE_MEMBER]));
export const ADMIN_ROLES = Object.freeze(new Set([ROLE_OWNER, ROLE_ADMIN]));

/** Numeric rank for ordering (higher = more privileged). */
export const ROLE_RANK = Object.freeze({
  [ROLE_OWNER]: 4,
  [ROLE_ADMIN]: 3,
  [ROLE_MEMBER]: 2,
  [ROLE_VIEWER]: 1,
});

/**
 * Normalize user supplied role text to a canonical persisted role (`editor` -> `member`).
 * @param {unknown} raw
 * @returns {"owner" | "admin" | "member" | "viewer" | null}
 */
export function normalizeRole(raw) {
  if (typeof raw !== "string") return null;
  const key = raw.trim().toLowerCase();
  if (!key) return null;
  const canonical = ROLE_ALIASES[key] || key;
  return VALID_ROLES.has(canonical) ? /** @type {any} */ (canonical) : null;
}

export function isValidRole(raw) {
  return normalizeRole(raw) !== null;
}

/** @param {unknown} role */
function roleOf(role) {
  if (role && typeof role === "object") return normalizeRole(/** @type {any} */ (role).role);
  return normalizeRole(role);
}

/** Any team member (including viewers) may read the team's files, folders, trash and cribs. */
export function canRead(role) {
  return roleOf(role) !== null;
}

/** owner / admin / editor(member) may create, edit, move, delete, lock and restore shared content. */
export function canWrite(role) {
  const r = roleOf(role);
  return r !== null && WRITE_ROLES.has(r);
}

/** owner / admin may invite, revoke invites, change roles and remove members. */
export function canManageMembers(role) {
  const r = roleOf(role);
  return r !== null && ADMIN_ROLES.has(r);
}

/** owner / admin may create and revoke invite links. */
export function canCreateInvites(role) {
  return canManageMembers(role);
}

/** Only owners may manage the team itself (assign owner role, remove owners). */
export function canManageTeam(role) {
  return roleOf(role) === ROLE_OWNER;
}

/** owner / admin may override somebody else's advisory edit lock. */
export function canForceUnlock(role) {
  return canManageMembers(role);
}

/** Only writers may take an advisory edit lock. */
export function canLock(role) {
  return canWrite(role);
}

/**
 * Role-change rule: owners/admins may change roles; touching the `owner` tier (either as the
 * current role of the target or as the new role) requires an owner.
 * @returns {{ ok: true } | { ok: false, status: number, error: string, message: string }}
 */
export function checkRoleChange(callerRole, targetCurrentRole, newRole) {
  if (!canManageMembers(callerRole)) {
    return {
      ok: false,
      status: 403,
      error: "admin_required",
      message: "Only team owners and admins can change member roles.",
    };
  }
  if ((targetCurrentRole === ROLE_OWNER || newRole === ROLE_OWNER) && !canManageTeam(callerRole)) {
    return {
      ok: false,
      status: 403,
      error: "owner_required",
      message: "Only team owners can assign or modify owner roles.",
    };
  }
  return { ok: true };
}

/**
 * Member-removal rule: anyone may remove themselves; otherwise owner/admin, and only an owner may
 * remove another owner.
 * @returns {{ ok: true } | { ok: false, status: number, error: string, message: string }}
 */
export function checkMemberRemoval(callerRole, callerId, targetRole, targetId) {
  if (callerId !== targetId) {
    if (!canManageMembers(callerRole)) {
      return {
        ok: false,
        status: 403,
        error: "admin_required",
        message: "Only team owners and admins can remove other members.",
      };
    }
    if (targetRole === ROLE_OWNER && !canManageTeam(callerRole)) {
      return {
        ok: false,
        status: 403,
        error: "owner_required",
        message: "Only team owners can remove another owner.",
      };
    }
  }
  return { ok: true };
}

export const VIEWER_READ_ONLY_ERROR = Object.freeze({
  error: "viewer_read_only",
  message: "Viewers have read-only access to team workspaces.",
});

// ---------------------------------------------------------------------------
// 2. Folder paths
// ---------------------------------------------------------------------------

const FOLDER_SEGMENT_FORBIDDEN_RE = /[\x00-\x1f<>:"|?*]/;

/**
 * Normalize + validate a folder path: `\` -> `/`, trims segments, drops empty and `.` segments,
 * rejects `..` and control / reserved characters. Returns `""` for the root folder.
 * @param {unknown} raw
 * @returns {string}
 * @throws {Error} "Invalid folder path"
 */
export function normalizeFolderPath(raw) {
  if (typeof raw !== "string") return "";
  const cleaned = raw.replace(/\\/g, "/").trim();
  if (!cleaned) return "";
  const parts = cleaned
    .split("/")
    .map((p) => p.trim())
    .filter((p) => p.length > 0 && p !== ".");
  for (const p of parts) {
    if (p === ".." || FOLDER_SEGMENT_FORBIDDEN_RE.test(p)) {
      throw new Error("Invalid folder path");
    }
  }
  return parts.join("/");
}

/** Non-throwing variant. */
export function tryNormalizeFolderPath(raw) {
  try {
    return { ok: true, path: normalizeFolderPath(raw) };
  } catch (err) {
    return { ok: false, error: err instanceof Error ? err.message : "Invalid folder path" };
  }
}

/** Parent folder path ("" for top-level folders). */
export function getParentFolder(folderPath) {
  const clean = normalizeFolderPath(folderPath || "");
  if (!clean) return "";
  const idx = clean.lastIndexOf("/");
  return idx === -1 ? "" : clean.slice(0, idx);
}

/** `a/b/c` -> `["a", "a/b", "a/b/c"]` */
export function expandFolderPrefixes(folderPath) {
  const clean = normalizeFolderPath(folderPath || "");
  if (!clean) return [];
  const parts = clean.split("/");
  const prefixes = [];
  for (let i = 1; i <= parts.length; i++) prefixes.push(parts.slice(0, i).join("/"));
  return prefixes;
}

/** True when `candidate` is `ancestor` itself or lives anywhere beneath it (segment-aware prefix). */
export function isSameOrSubfolder(candidate, ancestor) {
  if (!ancestor) return true;
  return candidate === ancestor || candidate.startsWith(`${ancestor}/`);
}

/** True when `candidate` lives strictly beneath `ancestor`. */
export function isStrictSubfolder(candidate, ancestor) {
  return Boolean(ancestor) && candidate.startsWith(`${ancestor}/`);
}

/** Re-base `path` (which must be same-or-under `oldPrefix`) beneath `newPrefix`. */
export function rebaseFolderPath(path, oldPrefix, newPrefix) {
  if (path === oldPrefix) return newPrefix;
  return newPrefix + path.slice(oldPrefix.length);
}

/** Escape `%`, `_` and `\` for SQL `LIKE ... ESCAPE '\'`. */
export function escapeSqlLike(str) {
  return String(str).replace(/[\\%_]/g, "\\$&");
}

/** SQL LIKE pattern matching every descendant of `folderPath` (use with `ESCAPE '\'`). */
export function subfolderLikePattern(folderPath) {
  return `${escapeSqlLike(folderPath)}/%`;
}

// ---------------------------------------------------------------------------
// 3. File names
// ---------------------------------------------------------------------------

/**
 * Sanitize and validate a file name, always producing a `<stem>.cnc` name.
 * @param {unknown} raw
 * @returns {string}
 * @throws {Error} "Filename cannot be empty"
 */
export function validateFileName(raw) {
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

/** Non-throwing variant. */
export function tryValidateFileName(raw) {
  try {
    return { ok: true, name: validateFileName(raw) };
  } catch (err) {
    return { ok: false, error: err instanceof Error ? err.message : "Invalid filename" };
  }
}

/**
 * `Part.cnc` -> `Part (copy).cnc` -> `Part (copy 2).cnc` ... avoiding every (lower-cased) name in
 * `existingLowerNames`.
 * @param {string} baseName
 * @param {Set<string>} existingLowerNames
 */
export function buildCollisionSafeCopyName(baseName, existingLowerNames) {
  const sanitized = validateFileName(baseName);
  if (!existingLowerNames.has(sanitized.toLowerCase())) return sanitized;
  const stemRaw = sanitized.slice(0, -4);
  const cleanStem = stemRaw.replace(/\s+\(copy(?:\s+\d+)?\)$/i, "").trim() || stemRaw;
  const firstCandidate = `${cleanStem} (copy).cnc`;
  if (!existingLowerNames.has(firstCandidate.toLowerCase())) return firstCandidate;
  for (let n = 2; n < 10000; n++) {
    const candidate = `${cleanStem} (copy ${n}).cnc`;
    if (!existingLowerNames.has(candidate.toLowerCase())) return candidate;
  }
  return `${cleanStem} (${Date.now()}).cnc`;
}

// ---------------------------------------------------------------------------
// 4. Misc pure helpers & defaults
// ---------------------------------------------------------------------------

export const EMAIL_RE = /^[^\s@]+@[^\s@]+\.[^\s@]{2,}$/;
export const INVITE_TTL_MS = 7 * 24 * 60 * 60 * 1000; // 7 days
export const MIN_PASSWORD_LENGTH = 8;
export const MAX_PASSWORD_LENGTH = 256;

export const DEFAULT_QUOTAS = Object.freeze({
  maxFileBytes: 512 * 1024, // 512 KB per .cnc file
  maxPersonalFiles: 200,
  maxSharedFilesPerTeam: 500,
  maxOwnedTeams: 10,
  maxFileVersions: 50,
});

export const DEFAULT_RATE_LIMIT = Object.freeze({
  maxAttempts: 20,
  windowMs: 15 * 60 * 1000, // 15 minutes
});

export const DEFAULT_WS_HEARTBEAT_MS = 30000;
/** Source text at or below this size is inlined into `file.updated` WebSocket events. */
export const INLINE_WS_SOURCE_MAX = 512 * 1024;

export function parsePositiveInt(val, fallback) {
  if (val === undefined || val === null || val === "") return fallback;
  const n = Number(val);
  return Number.isInteger(n) && n > 0 ? n : fallback;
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

/** UTF-8 byte length without `Buffer` (works in Workers and Node). */
export function utf8ByteLength(str) {
  let bytes = 0;
  const s = String(str);
  for (let i = 0; i < s.length; i++) {
    const c = s.charCodeAt(i);
    if (c < 0x80) bytes += 1;
    else if (c < 0x800) bytes += 2;
    else if (c >= 0xd800 && c <= 0xdbff && i + 1 < s.length) {
      const next = s.charCodeAt(i + 1);
      if (next >= 0xdc00 && next <= 0xdfff) {
        bytes += 4;
        i++;
      } else bytes += 3;
    } else bytes += 3;
  }
  return bytes;
}

// ---------------------------------------------------------------------------
// 5. WebSocket protocol
// ---------------------------------------------------------------------------

/** RFC 6455 §1.3 handshake GUID. */
export const WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

/** Server -> client event types (all carry `type`, most carry `scope`/`teamId`/`by`). */
export const WS_EVENTS = Object.freeze({
  FILE_CREATED: "file.created",
  FILE_UPDATED: "file.updated",
  FILE_DELETED: "file.deleted", // `trashed: true` when soft-deleted into Trash; Trash restore re-emits file.created
  FILE_MOVED: "file.moved", // reserved alias: cross-scope/team moves are emitted as file.deleted + file.created
  FILE_LOCK: "file.lock",
  FOLDER_CREATED: "folder.created",
  FOLDER_UPDATED: "folder.updated",
  FOLDER_DELETED: "folder.deleted",
  CRIB_UPDATED: "crib.updated",
  PRESENCE_STATE: "presence.state",
  ERROR: "error",
  PONG: "pong",
});

/** Client -> server message types. */
export const WS_CLIENT_MESSAGES = Object.freeze({
  TEAM_SUBSCRIBE: "team.subscribe",
  PRESENCE_OPEN: "presence.open",
  PRESENCE_EDITING: "presence.editing",
  LOCK_HEARTBEAT: "lock.heartbeat",
  PING: "ping",
  PONG: "pong",
});

/** Convenience flat alias map of every WebSocket message type string. */
export const WS_TYPES = Object.freeze({
  ...WS_EVENTS,
  TEAM_SUBSCRIBE: WS_CLIENT_MESSAGES.TEAM_SUBSCRIBE,
  PRESENCE_OPEN: WS_CLIENT_MESSAGES.PRESENCE_OPEN,
  PRESENCE_EDITING: WS_CLIENT_MESSAGES.PRESENCE_EDITING,
  LOCK_HEARTBEAT: WS_CLIENT_MESSAGES.LOCK_HEARTBEAT,
  PING: WS_CLIENT_MESSAGES.PING,
});

/** Every discoverable event type; handy for contract tests. */
export const ALL_WS_EVENT_TYPES = Object.freeze([
  ...Object.values(WS_EVENTS),
  WS_CLIENT_MESSAGES.TEAM_SUBSCRIBE,
  WS_CLIENT_MESSAGES.PRESENCE_OPEN,
  WS_CLIENT_MESSAGES.PRESENCE_EDITING,
  WS_CLIENT_MESSAGES.LOCK_HEARTBEAT,
  WS_CLIENT_MESSAGES.PING,
]);
