/**
 * TeamWorkspaceDO — Cloudflare Durable Object backed by SQLite + WebSocket Hibernation API.
 *
 * Manages organization-scoped ClearNC files (`personal` and `shared`), optimistic concurrency
 * control (`expectedVersion` / `409 Conflict`), real-time mutation broadcasting, and live
 * shared-file viewer presence.
 *
 * Uses plain ES class syntax with zero external runtime dependencies so it deploys directly
 * to Cloudflare Workers AND can be unit-tested in Node.js without shims.
 */

import { base64UrlDecodeToString } from "./auth.mjs";

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder();

export const MAX_WS_SOURCE_BYTES = 262144; // 256 KiB
export const MAX_FILE_SOURCE_BYTES = 2 * 1024 * 1024; // 2 MiB
export const USER_HEADER = "x-clearnc-user";

class HttpError extends Error {
  /**
   * @param {number} status
   * @param {string} code
   * @param {string} [message]
   */
  constructor(status, code, message) {
    super(message || code);
    this.status = status;
    this.code = code;
  }
}

/**
 * Validate file scope (`"personal"` or `"shared"`).
 * @param {unknown} scope
 * @returns {"personal" | "shared"}
 */
export function validateScope(scope) {
  if (scope === "personal" || scope === "shared") return scope;
  throw new HttpError(400, "invalid_scope", 'Scope must be "personal" or "shared".');
}

/**
 * Sanitize optional folder path:
 * - normalizes `\` to `/`
 * - strips leading/trailing slashes and collapses repeated slashes
 * - rejects `..`, `.`, and control characters
 * @param {unknown} folder
 * @returns {string}
 */
export function sanitizeFolder(folder) {
  if (folder === undefined || folder === null || folder === "") return "";
  if (typeof folder !== "string") {
    throw new HttpError(400, "invalid_folder", "Folder must be a string.");
  }
  if (/[\x00-\x1f\x7f]/.test(folder)) {
    throw new HttpError(400, "invalid_folder", "Folder contains invalid control characters.");
  }

  const normalized = folder.replace(/\\/g, "/");
  const rawSegments = normalized.split("/");
  const cleanSegments = [];
  for (const seg of rawSegments) {
    const trimmed = seg.trim();
    if (!trimmed) continue;
    if (trimmed === ".." || trimmed === ".") {
      throw new HttpError(400, "invalid_folder", 'Folder path must not contain "." or ".." segments.');
    }
    cleanSegments.push(trimmed);
  }

  const result = cleanSegments.join("/");
  if (result.length > 200) {
    throw new HttpError(400, "invalid_folder", "Folder path exceeds maximum length (200 chars).");
  }
  return result;
}

/**
 * Sanitize filename:
 * - strips path separators (`/` and `\`)
 * - rejects control characters and `..`
 * - ensures `.cnc` extension
 * @param {unknown} name
 * @returns {string}
 */
export function sanitizeFileName(name) {
  if (typeof name !== "string") {
    throw new HttpError(400, "invalid_name", "File name must be a non-empty string.");
  }
  if (/[\x00-\x1f\x7f]/.test(name)) {
    throw new HttpError(400, "invalid_name", "File name contains invalid control characters.");
  }
  if (name.includes("..")) {
    throw new HttpError(400, "invalid_name", 'File name must not contain "..".');
  }

  const stripped = name.replace(/[\\/]+/g, "").trim();
  if (!stripped) {
    throw new HttpError(400, "invalid_name", "File name cannot be empty.");
  }

  const withExt = /\.cnc$/i.test(stripped) ? stripped.slice(0, -4) + ".cnc" : `${stripped}.cnc`;
  const stem = withExt.slice(0, -4).trim();
  if (!stem || stem === ".") {
    throw new HttpError(400, "invalid_name", "File name must include characters before .cnc.");
  }
  if (withExt.length > 160) {
    throw new HttpError(400, "invalid_name", "File name exceeds maximum length (160 chars).");
  }
  return withExt;
}

/**
 * Validate CNC source text and size limits.
 * @param {unknown} source
 * @returns {string}
 */
function validateSource(source) {
  if (typeof source !== "string") {
    throw new HttpError(400, "invalid_source", "File source must be a string.");
  }
  const bytes = textEncoder.encode(source).byteLength;
  if (bytes > MAX_FILE_SOURCE_BYTES) {
    throw new HttpError(413, "source_too_large", "File source exceeds maximum size of 2 MiB.");
  }
  return source;
}

/**
 * Normalize optional short metadata strings (`flavor`, `material`).
 * @param {unknown} value
 * @returns {string | null}
 */
function sanitizeOptionalTag(value) {
  if (value === undefined || value === null) return null;
  const str = String(value).trim();
  if (!str) return null;
  return str.slice(0, 64);
}

/**
 * Safely parse JSON metadata stored in SQLite.
 * @param {string} raw
 * @returns {{ id: string, email: string, name: string }}
 */
function parseUserJson(raw) {
  try {
    const parsed = JSON.parse(raw);
    if (parsed && typeof parsed === "object") {
      return {
        id: String(parsed.id || ""),
        email: String(parsed.email || ""),
        name: String(parsed.name || parsed.email || ""),
      };
    }
  } catch {
    // fallback
  }
  return { id: "", email: "", name: "" };
}

/**
 * Convert a SQLite row to `FileMeta` (without `source`).
 * @param {Record<string, any>} row
 */
function rowToFileMeta(row) {
  return {
    id: row.id,
    scope: row.scope,
    ownerId: row.owner_id ?? null,
    folder: row.folder || "",
    name: row.name,
    flavor: row.flavor ?? null,
    material: row.material ?? null,
    version: Number(row.version),
    createdBy: parseUserJson(row.created_by_json),
    updatedBy: parseUserJson(row.updated_by_json),
    createdAt: row.created_at,
    updatedAt: row.updated_at,
  };
}

/**
 * Convert a SQLite row to `FileFull` (including `source`).
 * @param {Record<string, any>} row
 */
function rowToFileFull(row) {
  return {
    ...rowToFileMeta(row),
    source: row.source,
  };
}

/**
 * Build a JSON HTTP response with `Cache-Control: no-store`.
 * @param {unknown} data
 * @param {number} [status=200]
 */
function jsonResponse(data, status = 200) {
  return new Response(JSON.stringify(data), {
    status,
    headers: {
      "Content-Type": "application/json; charset=utf-8",
      "Cache-Control": "no-store",
    },
  });
}

/**
 * Parse authenticated user from internal Worker-to-DO header.
 * @param {Request} request
 * @returns {{ id: string, email: string, name: string } | null}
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
 * Read JSON body from request, throwing 400 on invalid JSON.
 * @param {Request} request
 */
async function readJsonBody(request) {
  let text;
  try {
    text = await request.text();
  } catch {
    throw new HttpError(400, "invalid_body", "Failed to read request body.");
  }
  if (!text) return {};
  try {
    const parsed = JSON.parse(text);
    if (!parsed || typeof parsed !== "object" || Array.isArray(parsed)) {
      throw new HttpError(400, "invalid_json", "Request body must be a JSON object.");
    }
    return parsed;
  } catch (err) {
    if (err instanceof HttpError) throw err;
    throw new HttpError(400, "invalid_json", "Request body is not valid JSON.");
  }
}

export class TeamWorkspaceDO {
  /**
   * @param {any} ctx Durable Object state/context (`ctx.storage.sql`, `ctx.acceptWebSocket`, etc.)
   * @param {Record<string, any>} env Worker bindings
   */
  constructor(ctx, env) {
    this.ctx = ctx;
    this.env = env;
    this.sql = ctx.storage.sql;

    ctx.blockConcurrencyWhile(async () => {
      this.sql.exec(`
        CREATE TABLE IF NOT EXISTS team_files (
          id TEXT PRIMARY KEY,
          scope TEXT NOT NULL,
          owner_id TEXT,
          folder TEXT NOT NULL DEFAULT '',
          name TEXT NOT NULL,
          source TEXT NOT NULL,
          flavor TEXT,
          material TEXT,
          version INTEGER NOT NULL DEFAULT 1,
          created_by_json TEXT NOT NULL,
          updated_by_json TEXT NOT NULL,
          created_at TEXT NOT NULL,
          updated_at TEXT NOT NULL
        )
      `);
      this.sql.exec(`
        CREATE INDEX IF NOT EXISTS idx_team_files_scope_owner_updated
        ON team_files (scope, owner_id, updated_at)
      `);
      this.sql.exec(`
        CREATE TABLE IF NOT EXISTS team_cribs (
          team_id TEXT PRIMARY KEY,
          payload_json TEXT NOT NULL,
          updated_by TEXT NOT NULL,
          updated_by_name TEXT NOT NULL,
          updated_at TEXT NOT NULL
        )
      `);
    });
  }

  /**
   * Main Durable Object HTTP + WebSocket entrypoint.
   * @param {Request} request
   * @returns {Promise<Response>}
   */
  async fetch(request) {
    const user = extractUserFromHeader(request);
    if (!user) {
      return jsonResponse({ error: "unauthorized" }, 401);
    }

    const url = new URL(request.url);
    const pathname = url.pathname;
    const method = request.method.toUpperCase();

    try {
      // WebSocket live-sync upgrade
      if (pathname === "/api/team/ws") {
        if (method !== "GET") {
          return jsonResponse({ error: "method_not_allowed" }, 405);
        }
        return this.handleWebSocketUpgrade(request, user);
      }

      // Shared Team Tool Cribs & Setup Presets: /api/team/cribs
      if (pathname === "/api/team/cribs") {
        if (method === "GET") {
          return this.handleGetCrib(user, url);
        }
        if (method === "PUT") {
          const body = await readJsonBody(request);
          return this.handleSaveCrib(user, url, body);
        }
        return jsonResponse({ error: "method_not_allowed" }, 405);
      }

      // Collection routes: /api/team/files
      if (pathname === "/api/team/files") {
        if (method === "GET") {
          return this.handleListFiles(user);
        }
        if (method === "POST") {
          const body = await readJsonBody(request);
          return this.handleCreateFile(user, body);
        }
        return jsonResponse({ error: "method_not_allowed" }, 405);
      }

      // Item routes: /api/team/files/:scope/:id[/move|/copy]
      const itemMatch = pathname.match(/^\/api\/team\/files\/([^/]+)\/([^/]+)(?:\/(move|copy))?$/);
      if (itemMatch) {
        const scope = validateScope(decodeURIComponent(itemMatch[1]));
        const id = decodeURIComponent(itemMatch[2]);
        const action = itemMatch[3] || null;

        if (!action) {
          if (method === "GET") return this.handleGetFile(user, scope, id);
          if (method === "PUT") {
            const body = await readJsonBody(request);
            return this.handleUpdateFile(user, scope, id, body);
          }
          if (method === "DELETE") return this.handleDeleteFile(user, scope, id);
          return jsonResponse({ error: "method_not_allowed" }, 405);
        }

        if (action === "move" && method === "POST") {
          const body = await readJsonBody(request);
          return this.handleMoveFile(user, scope, id, body);
        }
        if (action === "copy" && method === "POST") {
          const body = await readJsonBody(request);
          return this.handleCopyFile(user, scope, id, body);
        }
        return jsonResponse({ error: "method_not_allowed" }, 405);
      }

      return jsonResponse({ error: "not_found" }, 404);
    } catch (err) {
      if (err instanceof HttpError) {
        return jsonResponse({ error: err.code, message: err.message }, err.status);
      }
      return jsonResponse({ error: "internal_error" }, 500);
    }
  }

  /**
   * Fetch a single file row matching `id` and `scope`, enforcing strict personal ownership.
   * @param {{ id: string, email: string, name: string }} user
   * @param {"personal" | "shared"} scope
   * @param {string} id
   */
  getAuthorizedRow(user, scope, id) {
    const rows = this.sql
      .exec(`SELECT * FROM team_files WHERE id = ? AND scope = ?`, id, scope)
      .toArray();
    if (rows.length === 0) {
      throw new HttpError(404, "not_found", "File not found.");
    }
    const row = rows[0];
    if (scope === "personal" && row.owner_id !== user.id) {
      throw new HttpError(403, "forbidden", "You do not have permission to access this personal file.");
    }
    return row;
  }

  /**
   * GET /api/team/cribs
   * @param {{ id: string, email: string, name: string }} _user
   * @param {URL} url
   */
  handleGetCrib(_user, url) {
    const teamId = (url.searchParams.get("teamId") || "").trim() || "default";
    const rows = this.sql
      .exec(`SELECT * FROM team_cribs WHERE team_id = ?`, teamId)
      .toArray();
    const row = rows[0] || null;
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

  /**
   * PUT /api/team/cribs
   * @param {{ id: string, email: string, name: string }} user
   * @param {URL} url
   * @param {Record<string, any>} body
   */
  handleSaveCrib(user, url, body) {
    const teamId = String(body.teamId || url.searchParams.get("teamId") || "").trim() || "default";
    const cribPayload = body.crib !== undefined ? body.crib : body.payload;
    if (
      cribPayload === undefined ||
      cribPayload === null ||
      typeof cribPayload !== "object" ||
      Array.isArray(cribPayload)
    ) {
      throw new HttpError(400, "invalid_crib", "crib payload must be a JSON object.");
    }
    const payloadJson = JSON.stringify(cribPayload);
    if (textEncoder.encode(payloadJson).byteLength > MAX_FILE_SOURCE_BYTES) {
      throw new HttpError(413, "crib_too_large", "Tool crib payload exceeds maximum size.");
    }

    const now = new Date().toISOString();
    this.sql.exec(
      `INSERT INTO team_cribs (team_id, payload_json, updated_by, updated_by_name, updated_at)
       VALUES (?, ?, ?, ?, ?)
       ON CONFLICT(team_id) DO UPDATE SET
         payload_json = excluded.payload_json,
         updated_by = excluded.updated_by,
         updated_by_name = excluded.updated_by_name,
         updated_at = excluded.updated_at`,
      teamId,
      payloadJson,
      user.id,
      user.name,
      now,
    );

    this.broadcastCribUpdated(teamId, cribPayload, user, now);

    return jsonResponse({
      teamId,
      crib: cribPayload,
      payload: cribPayload,
      updatedBy: user.id,
      updatedByName: user.name,
      updatedAt: now,
    });
  }

  /**
   * Broadcast a `crib.updated` event to all connected org WebSockets.
   * @param {string} teamId
   * @param {Record<string, any>} cribPayload
   * @param {{ id: string, email: string, name: string }} byUser
   * @param {string} updatedAt
   */
  broadcastCribUpdated(teamId, cribPayload, byUser, updatedAt) {
    const event = {
      type: "crib.updated",
      teamId,
      crib: cribPayload,
      payload: cribPayload,
      updatedBy: byUser.id,
      updatedByName: byUser.name,
      updatedAt,
      by: { id: byUser.id, email: byUser.email, name: byUser.name },
    };
    const serialized = JSON.stringify(event);
    for (const ws of this.ctx.getWebSockets()) {
      const att = this.readAttachment(ws);
      if (!att || !att.user) continue;
      try {
        ws.send(serialized);
      } catch {
        // ignore broken socket
      }
    }
  }

  /**
   * GET /api/team/files
   * @param {{ id: string, email: string, name: string }} user
   */
  handleListFiles(user) {
    const personalRows = this.sql
      .exec(
        `SELECT id, scope, owner_id, folder, name, flavor, material, version,
                created_by_json, updated_by_json, created_at, updated_at
         FROM team_files
         WHERE scope = 'personal' AND owner_id = ?
         ORDER BY updated_at DESC, id ASC`,
        user.id,
      )
      .toArray();

    const sharedRows = this.sql
      .exec(
        `SELECT id, scope, owner_id, folder, name, flavor, material, version,
                created_by_json, updated_by_json, created_at, updated_at
         FROM team_files
         WHERE scope = 'shared'
         ORDER BY updated_at DESC, id ASC`,
      )
      .toArray();

    return jsonResponse({
      personal: personalRows.map(rowToFileMeta),
      shared: sharedRows.map(rowToFileMeta),
    });
  }

  /**
   * GET /api/team/files/:scope/:id
   * @param {{ id: string, email: string, name: string }} user
   * @param {"personal" | "shared"} scope
   * @param {string} id
   */
  handleGetFile(user, scope, id) {
    const row = this.getAuthorizedRow(user, scope, id);
    return jsonResponse({ file: rowToFileFull(row) });
  }

  /**
   * POST /api/team/files
   * @param {{ id: string, email: string, name: string }} user
   * @param {Record<string, any>} body
   */
  handleCreateFile(user, body) {
    const scope = validateScope(body.scope);
    const name = sanitizeFileName(body.name);
    const folder = sanitizeFolder(body.folder);
    const source = validateSource(body.source);
    const flavor = sanitizeOptionalTag(body.flavor);
    const material = sanitizeOptionalTag(body.material);

    const id = crypto.randomUUID();
    const ownerId = scope === "personal" ? user.id : null;
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);

    this.sql.exec(
      `INSERT INTO team_files
        (id, scope, owner_id, folder, name, source, flavor, material, version,
         created_by_json, updated_by_json, created_at, updated_at)
       VALUES (?, ?, ?, ?, ?, ?, ?, ?, 1, ?, ?, ?, ?)`,
      id,
      scope,
      ownerId,
      folder,
      name,
      source,
      flavor,
      material,
      userJson,
      userJson,
      now,
      now,
    );

    const row = this.getAuthorizedRow(user, scope, id);
    const full = rowToFileFull(row);
    const meta = rowToFileMeta(row);

    this.broadcastFileEvent("file.created", scope, user, {
      file: meta,
      source,
      ownerId,
    });

    return jsonResponse({ file: full }, 201);
  }

  /**
   * PUT /api/team/files/:scope/:id
   * @param {{ id: string, email: string, name: string }} user
   * @param {"personal" | "shared"} scope
   * @param {string} id
   * @param {Record<string, any>} body
   */
  handleUpdateFile(user, scope, id, body) {
    const row = this.getAuthorizedRow(user, scope, id);

    // Optimistic concurrency control
    if (
      body.expectedVersion !== undefined &&
      body.expectedVersion !== null &&
      !body.force &&
      Number(row.version) !== Number(body.expectedVersion)
    ) {
      return jsonResponse(
        {
          error: "conflict",
          current: rowToFileFull(row),
        },
        409,
      );
    }

    const nextName = body.name !== undefined ? sanitizeFileName(body.name) : row.name;
    const nextFolder = body.folder !== undefined ? sanitizeFolder(body.folder) : row.folder;
    const nextSource = body.source !== undefined ? validateSource(body.source) : row.source;
    const nextFlavor =
      body.flavor !== undefined ? sanitizeOptionalTag(body.flavor) : row.flavor;
    const nextMaterial =
      body.material !== undefined ? sanitizeOptionalTag(body.material) : row.material;
    const nextVersion = Number(row.version) + 1;
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);

    this.sql.exec(
      `UPDATE team_files
       SET name = ?, folder = ?, source = ?, flavor = ?, material = ?,
           version = ?, updated_by_json = ?, updated_at = ?
       WHERE id = ? AND scope = ?`,
      nextName,
      nextFolder,
      nextSource,
      nextFlavor,
      nextMaterial,
      nextVersion,
      userJson,
      now,
      id,
      scope,
    );

    const updatedRow = this.getAuthorizedRow(user, scope, id);
    const full = rowToFileFull(updatedRow);
    const meta = rowToFileMeta(updatedRow);

    this.broadcastFileEvent("file.updated", scope, user, {
      file: meta,
      source: nextSource,
      ownerId: updatedRow.owner_id ?? null,
    });

    return jsonResponse({ file: full }, 200);
  }

  /**
   * DELETE /api/team/files/:scope/:id
   * @param {{ id: string, email: string, name: string }} user
   * @param {"personal" | "shared"} scope
   * @param {string} id
   */
  handleDeleteFile(user, scope, id) {
    const row = this.getAuthorizedRow(user, scope, id);

    this.sql.exec(`DELETE FROM team_files WHERE id = ? AND scope = ?`, id, scope);

    if (scope === "shared") {
      this.clearPresenceForFile(id);
    }

    this.broadcastFileEvent("file.deleted", scope, user, {
      id,
      ownerId: row.owner_id ?? null,
    });

    return jsonResponse({ ok: true, id, scope }, 200);
  }

  /**
   * POST /api/team/files/:scope/:id/move
   * Atomically moves a file across scopes (`personal` <-> `shared`) and/or folder/name.
   * @param {{ id: string, email: string, name: string }} user
   * @param {"personal" | "shared"} scope
   * @param {string} id
   * @param {Record<string, any>} body
   */
  handleMoveFile(user, scope, id, body) {
    const row = this.getAuthorizedRow(user, scope, id);
    const targetScope = validateScope(body.targetScope);
    const targetFolder =
      body.targetFolder !== undefined ? sanitizeFolder(body.targetFolder) : row.folder;
    const targetName =
      body.targetName !== undefined ? sanitizeFileName(body.targetName) : row.name;
    const targetOwnerId = targetScope === "personal" ? user.id : null;
    const nextVersion = Number(row.version) + 1;
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);

    this.sql.exec(
      `UPDATE team_files
       SET scope = ?, owner_id = ?, folder = ?, name = ?,
           version = ?, updated_by_json = ?, updated_at = ?
       WHERE id = ?`,
      targetScope,
      targetOwnerId,
      targetFolder,
      targetName,
      nextVersion,
      userJson,
      now,
      id,
    );

    const movedRow = this.getAuthorizedRow(user, targetScope, id);
    const full = rowToFileFull(movedRow);
    const meta = rowToFileMeta(movedRow);

    if (scope === targetScope) {
      this.broadcastFileEvent("file.updated", targetScope, user, {
        file: meta,
        source: movedRow.source,
        ownerId: targetOwnerId,
      });
    } else if (scope === "personal" && targetScope === "shared") {
      // Removed from owner's personal scope, created in shared scope for whole org
      this.broadcastFileEvent("file.deleted", "personal", user, {
        id,
        ownerId: user.id,
      });
      this.broadcastFileEvent("file.created", "shared", user, {
        file: meta,
        source: movedRow.source,
        ownerId: null,
      });
    } else if (scope === "shared" && targetScope === "personal") {
      // Removed from shared scope for whole org, created in owner's personal scope
      this.clearPresenceForFile(id);
      this.broadcastFileEvent("file.deleted", "shared", user, {
        id,
        ownerId: null,
      });
      this.broadcastFileEvent("file.created", "personal", user, {
        file: meta,
        source: movedRow.source,
        ownerId: user.id,
      });
    }

    return jsonResponse({ file: full }, 200);
  }

  /**
   * POST /api/team/files/:scope/:id/copy
   * Copies a file into the target scope with a new UUID and version = 1.
   * @param {{ id: string, email: string, name: string }} user
   * @param {"personal" | "shared"} scope
   * @param {string} id
   * @param {Record<string, any>} body
   */
  handleCopyFile(user, scope, id, body) {
    const row = this.getAuthorizedRow(user, scope, id);
    const targetScope = validateScope(body.targetScope);
    const targetFolder =
      body.targetFolder !== undefined ? sanitizeFolder(body.targetFolder) : row.folder;
    const targetName =
      body.targetName !== undefined ? sanitizeFileName(body.targetName) : row.name;
    const targetOwnerId = targetScope === "personal" ? user.id : null;

    const newId = crypto.randomUUID();
    const now = new Date().toISOString();
    const userJson = JSON.stringify(user);

    this.sql.exec(
      `INSERT INTO team_files
        (id, scope, owner_id, folder, name, source, flavor, material, version,
         created_by_json, updated_by_json, created_at, updated_at)
       VALUES (?, ?, ?, ?, ?, ?, ?, ?, 1, ?, ?, ?, ?)`,
      newId,
      targetScope,
      targetOwnerId,
      targetFolder,
      targetName,
      row.source,
      row.flavor,
      row.material,
      userJson,
      userJson,
      now,
      now,
    );

    const copiedRow = this.getAuthorizedRow(user, targetScope, newId);
    const full = rowToFileFull(copiedRow);
    const meta = rowToFileMeta(copiedRow);

    this.broadcastFileEvent("file.created", targetScope, user, {
      file: meta,
      source: copiedRow.source,
      ownerId: targetOwnerId,
    });

    return jsonResponse({ file: full }, 201);
  }

  /**
   * Upgrade `GET /api/team/ws` using Cloudflare WebSocket Hibernation API.
   * @param {Request} request
   * @param {{ id: string, email: string, name: string }} user
   */
  handleWebSocketUpgrade(request, user) {
    const upgradeHeader = request.headers.get("upgrade") || "";
    if (upgradeHeader.toLowerCase() !== "websocket") {
      return jsonResponse({ error: "upgrade_required" }, 426);
    }

    const pair =
      typeof this.env?.__createWebSocketPair === "function"
        ? this.env.__createWebSocketPair()
        : new WebSocketPair();
    const client = pair[0];
    const server = pair[1];

    this.ctx.acceptWebSocket(server);
    server.serializeAttachment({
      user: { id: user.id, email: user.email, name: user.name },
      openFileId: null,
    });

    // Send initial presence snapshot to the newly connected socket
    this.safeSend(server, {
      type: "presence.state",
      viewers: this.computePresenceViewers(),
    });

    if (typeof this.env?.__createWsUpgradeResponse === "function") {
      return this.env.__createWsUpgradeResponse(client);
    }
    return new Response(null, { status: 101, webSocket: client });
  }

  /**
   * Cloudflare WebSocket Hibernation message handler.
   * @param {WebSocket} ws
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

    if (msg.type === "ping") {
      this.safeSend(ws, { type: "pong" });
      return;
    }

    if (msg.type === "presence.open") {
      const att = this.readAttachment(ws);
      if (!att || !att.user) return;
      const nextOpenFileId =
        msg.scope === "shared" && typeof msg.fileId === "string" && msg.fileId.length > 0
          ? msg.fileId
          : null;
      ws.serializeAttachment({
        user: att.user,
        openFileId: nextOpenFileId,
      });
      this.broadcastPresence();
    }
  }

  /**
   * Cloudflare WebSocket Hibernation close handler.
   * @param {WebSocket} ws
   * @param {number} code
   * @param {string} reason
   */
  async webSocketClose(ws, code, reason) {
    const att = this.readAttachment(ws);
    if (att && att.openFileId) {
      try {
        ws.serializeAttachment({ user: att.user, openFileId: null });
      } catch {
        // ignore if socket already closed
      }
    }
    try {
      ws.close(code, reason);
    } catch {
      // ignore if already closed
    }
    this.broadcastPresence(ws);
  }

  /**
   * Cloudflare WebSocket Hibernation error handler.
   * @param {WebSocket} ws
   */
  async webSocketError(ws) {
    const att = this.readAttachment(ws);
    if (att && att.openFileId) {
      try {
        ws.serializeAttachment({ user: att.user, openFileId: null });
      } catch {
        // ignore
      }
    }
    this.broadcastPresence(ws);
  }

  /**
   * Read hibernated WebSocket attachment safely.
   * @param {WebSocket} ws
   * @returns {{ user: { id: string, email: string, name: string }, openFileId: string | null } | null}
   */
  readAttachment(ws) {
    try {
      const att = ws.deserializeAttachment();
      if (att && typeof att === "object" && att.user && typeof att.user.id === "string") {
        return att;
      }
    } catch {
      // ignore
    }
    return null;
  }

  /**
   * Safely send a JSON message over a WebSocket, ignoring dead/closing sockets.
   * @param {WebSocket} ws
   * @param {Record<string, unknown>} payload
   */
  safeSend(ws, payload) {
    try {
      ws.send(JSON.stringify(payload));
    } catch {
      // socket may already be closed
    }
  }

  /**
   * Compute `{ [fileId]: User[] }` map of unique users currently viewing shared files.
   * @param {WebSocket | null} [excludeWs=null]
   */
  computePresenceViewers(excludeWs = null) {
    /** @type {Record<string, Map<string, { id: string, name: string, email: string }>>} */
    const byFile = Object.create(null);

    for (const ws of this.ctx.getWebSockets()) {
      if (excludeWs && ws === excludeWs) continue;
      const att = this.readAttachment(ws);
      if (!att || !att.user || !att.openFileId) continue;
      if (!byFile[att.openFileId]) {
        byFile[att.openFileId] = new Map();
      }
      if (!byFile[att.openFileId].has(att.user.id)) {
        byFile[att.openFileId].set(att.user.id, {
          id: att.user.id,
          name: att.user.name,
          email: att.user.email,
        });
      }
    }

    /** @type {Record<string, Array<{ id: string, name: string, email: string }>>} */
    const viewers = {};
    for (const [fileId, userMap] of Object.entries(byFile)) {
      viewers[fileId] = Array.from(userMap.values());
    }
    return viewers;
  }

  /**
   * Broadcast current `presence.state` to all connected org sockets.
   * @param {WebSocket | null} [excludeWs=null]
   */
  broadcastPresence(excludeWs = null) {
    const payload = {
      type: "presence.state",
      viewers: this.computePresenceViewers(excludeWs),
    };
    const serialized = JSON.stringify(payload);
    for (const ws of this.ctx.getWebSockets()) {
      if (excludeWs && ws === excludeWs) continue;
      try {
        ws.send(serialized);
      } catch {
        // ignore broken socket
      }
    }
  }

  /**
   * Remove any viewer presence pointing at a deleted/moved-out shared file.
   * @param {string} fileId
   */
  clearPresenceForFile(fileId) {
    let changed = false;
    for (const ws of this.ctx.getWebSockets()) {
      const att = this.readAttachment(ws);
      if (att && att.openFileId === fileId) {
        try {
          ws.serializeAttachment({ user: att.user, openFileId: null });
          changed = true;
        } catch {
          // ignore
        }
      }
    }
    if (changed) {
      this.broadcastPresence();
    }
  }

  /**
   * Broadcast a file mutation event to all org sockets (shared) or only the owner's sockets (personal).
   * @param {"file.created" | "file.updated" | "file.deleted"} type
   * @param {"personal" | "shared"} scope
   * @param {{ id: string, email: string, name: string }} byUser
   * @param {{ file?: Record<string, any>, id?: string, source?: string, ownerId?: string | null }} details
   */
  broadcastFileEvent(type, scope, byUser, details) {
    /** @type {Record<string, unknown>} */
    const event = {
      type,
      scope,
      by: { id: byUser.id, email: byUser.email, name: byUser.name },
    };

    if (details.file) {
      event.file = details.file;
    }
    if (details.id) {
      event.id = details.id;
    }
    if (
      typeof details.source === "string" &&
      textEncoder.encode(details.source).byteLength <= MAX_WS_SOURCE_BYTES
    ) {
      event.source = details.source;
    }

    const serialized = JSON.stringify(event);
    const targetOwnerId = scope === "personal" ? details.ownerId || byUser.id : null;

    for (const ws of this.ctx.getWebSockets()) {
      const att = this.readAttachment(ws);
      if (!att || !att.user) continue;
      if (scope === "personal" && att.user.id !== targetOwnerId) {
        continue;
      }
      try {
        ws.send(serialized);
      } catch {
        // ignore broken socket
      }
    }
  }
}
