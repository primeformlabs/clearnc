/**
 * ClearNC Self-Hostable Team Workspace Server (Node.js 22+ Built-ins Only)
 *
 * Zero external runtime dependencies:
 * - Uses Node 22 built-in `node:sqlite` (WAL mode) for durable Personal & Shared `.cnc` storage
 * - Uses Web Crypto (`crypto.subtle`) via shared `auth.mjs` for Microsoft Entra ID single-tenant OIDC + PKCE S256
 * - Uses pure RFC 6455 WebSocket handler (`ws-lite.mjs`) for instant Shared live sync & teammate presence
 * - Serves ClearNC Studio static assets (`web/`) directly or behind Nginx / Caddy TLS reverse proxy
 *
 * Implements the exact ClearNC Team Workspace HTTP & WebSocket API Contract v1.
 */

import http from "node:http";
import fs from "node:fs";
import path from "node:path";
import { randomUUID } from "node:crypto";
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
const MAX_SOURCE_BYTES = 2 * 1024 * 1024;
const INLINE_WS_SOURCE_MAX = 262144;
const VALID_SCOPES = new Set(["personal", "shared"]);

const MIME_TYPES = {
  ".html": "text/html; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".mjs": "application/javascript; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".json": "application/json; charset=utf-8",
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

function rowToFile(row, includeSource) {
  let createdBy = null;
  let updatedBy = null;
  try {
    createdBy = JSON.parse(row.created_by_json);
  } catch {
    createdBy = { id: "", name: "Unknown", email: "" };
  }
  try {
    updatedBy = JSON.parse(row.updated_by_json);
  } catch {
    updatedBy = createdBy;
  }
  const out = {
    id: row.id,
    scope: row.scope,
    folder: row.folder || "",
    name: row.name,
    flavor: row.flavor || null,
    material: row.material || null,
    version: Number(row.version) || 1,
    createdBy,
    updatedBy,
    createdAt: row.created_at,
    updatedAt: row.updated_at,
  };
  if (includeSource) out.source = row.source;
  return out;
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

async function readJsonBody(req, maxBytes = MAX_SOURCE_BYTES + 65536) {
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
    return JSON.parse(text);
  } catch {
    const err = new Error("Invalid JSON body");
    err.status = 400;
    throw err;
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

/**
 * Create a self-contained Node.js ClearNC Team Workspace HTTP + WebSocket server.
 * @param {object} [options]
 * @param {Record<string, string | undefined>} [options.env]
 * @param {string} [options.dbPath]
 * @param {string} [options.webDir]
 * @param {typeof fetch} [options.fetchImpl]
 */
export function createTeamServer(options = {}) {
  const env = options.env || process.env;
  const dbPath = options.dbPath || env.CLEARNC_DB_PATH || path.resolve(__dirname, "../data/workspace.db");
  const webDir = path.resolve(options.webDir || env.CLEARNC_WEB_DIR || path.resolve(__dirname, "../../../web"));
  const fetchImpl = options.fetchImpl || globalThis.fetch;
  const redirectRootToStudio = env.REDIRECT_ROOT_TO_STUDIO !== "false";

  if (dbPath !== ":memory:") {
    fs.mkdirSync(path.dirname(dbPath), { recursive: true });
  }
  const db = new DatabaseSync(dbPath);
  db.exec("PRAGMA journal_mode = WAL;");
  db.exec("PRAGMA busy_timeout = 5000;");
  db.exec(`
    CREATE TABLE IF NOT EXISTS team_files (
      id TEXT PRIMARY KEY,
      scope TEXT NOT NULL CHECK (scope IN ('personal', 'shared')),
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
    );
    CREATE INDEX IF NOT EXISTS idx_team_files_scope_owner_updated
      ON team_files (scope, owner_id, updated_at DESC);
  `);

  /** @type {Set<import('./ws-lite.mjs').LiteWebSocket>} */
  const sockets = new Set();

  function buildPresencePayload() {
    /** @type {Record<string, Map<string, { id: string, name: string, email: string }>>} */
    const byFile = {};
    for (const ws of sockets) {
      if (ws.closed) continue;
      const att = ws.attachment;
      if (att && att.openFileId && att.user && att.user.id) {
        if (!byFile[att.openFileId]) byFile[att.openFileId] = new Map();
        byFile[att.openFileId].set(att.user.id, {
          id: att.user.id,
          name: att.user.name,
          email: att.user.email,
        });
      }
    }
    const viewers = {};
    for (const [fid, map] of Object.entries(byFile)) {
      viewers[fid] = Array.from(map.values());
    }
    return JSON.stringify({ type: "presence.state", viewers });
  }

  function broadcastPresence() {
    const msg = buildPresencePayload();
    for (const ws of sockets) {
      if (!ws.closed) ws.send(msg);
    }
  }

  function broadcastScoped(scope, ownerId, payloadObj) {
    const msg = JSON.stringify(payloadObj);
    for (const ws of sockets) {
      if (ws.closed) continue;
      if (scope === "shared") {
        ws.send(msg);
      } else if (ownerId && ws.attachment?.user?.id === ownerId) {
        ws.send(msg);
      }
    }
  }

  function broadcastFileEvent(eventType, scope, ownerId, fileFull, byUser) {
    const meta = { ...fileFull };
    const source = meta.source;
    delete meta.source;
    const payload = {
      type: eventType,
      scope,
      file: meta,
      by: byUser,
    };
    if (eventType === "file.updated" && typeof source === "string" && Buffer.byteLength(source, "utf8") <= INLINE_WS_SOURCE_MAX) {
      payload.source = source;
    }
    broadcastScoped(scope, ownerId, payload);
  }

  function queryRow(scope, id, userId) {
    if (scope === "personal") {
      return db
        .prepare("SELECT * FROM team_files WHERE id = ? AND scope = 'personal' AND owner_id = ?")
        .get(id, userId);
    }
    return db.prepare("SELECT * FROM team_files WHERE id = ? AND scope = 'shared'").get(id);
  }

  function serveStatic(req, res, pathname) {
    let relPath = pathname;
    if (relPath === "/" || relPath === "") {
      if (redirectRootToStudio) {
        sendRedirect(res, "/studio.html");
        return;
      }
      relPath = "/index.html";
    }
    const decoded = decodeURIComponent(relPath);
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
    const isHtml = ext === ".html";
    const data = fs.readFileSync(target);
    res.writeHead(200, {
      "Content-Type": mime,
      "Content-Length": data.length,
      "X-Robots-Tag": "noindex, nofollow",
      "Cache-Control": isHtml ? "private, no-cache, must-revalidate" : "public, max-age=300",
    });
    if (req.method === "HEAD") {
      res.end();
    } else {
      res.end(data);
    }
  }

  const server = http.createServer(async (req, res) => {
    try {
      const origin = getRequestOrigin(req, env);
      const url = new URL(req.url || "/", origin);
      const pathname = url.pathname;
      const method = (req.method || "GET").toUpperCase();
      const secure = isSecureNodeRequest(req, env);
      const devAuth = env.DEV_AUTH === "true";
      const orgName = (env.ORG_NAME || "Team Workspace").trim();

      if (pathname === "/healthz" && method === "GET") {
        return sendJson(res, 200, { ok: true, service: "clearnc-team-node" });
      }

      // 1. Discovery config (unauthenticated)
      if (pathname === "/api/team/config" && method === "GET") {
        return sendJson(res, 200, {
          enabled: true,
          provider: "microsoft",
          orgName,
          loginUrl: "/auth/login",
          logoutUrl: "/auth/logout",
          devAuth,
        });
      }

      // 2. Auth endpoints
      if (pathname === "/auth/login" && method === "GET") {
        const returnTo = sanitizeReturnTo(url.searchParams.get("returnTo") || "/studio.html");
        const tenantId = (env.MS_TENANT_ID || "").trim();
        const clientId = (env.MS_CLIENT_ID || "").trim();
        if (devAuth && (!tenantId || !clientId)) {
          return sendRedirect(res, `/auth/dev-login?returnTo=${encodeURIComponent(returnTo)}`);
        }
        if (!tenantId || !clientId) {
          return sendHtml(
            res,
            503,
            "<h2>ClearNC Team Workspace is not configured yet</h2><p>Set <code>MS_TENANT_ID</code>, <code>MS_CLIENT_ID</code>, <code>MS_CLIENT_SECRET</code>, and <code>SESSION_SECRET</code> in the server environment.</p>"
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
          tenantId,
          clientId,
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
          return sendHtml(res, 403, `<h2>Microsoft Sign-In Failed</h2><p>${String(desc).replace(/</g, "&lt;")}</p><p><a href="/studio.html">Return to Studio</a></p>`);
        }
        const code = url.searchParams.get("code") || "";
        const state = url.searchParams.get("state") || "";
        const cookies = parseCookies(req.headers.cookie || "");
        const secret = getEffectiveSessionSecret(env);
        const oauthData = cookies[COOKIE_OAUTH] && secret ? await verifyPayload(cookies[COOKIE_OAUTH], secret) : null;
        if (!oauthData || !code || !state || oauthData.state !== state) {
          return sendHtml(res, 400, '<h2>Invalid or expired sign-in session</h2><p><a href="/auth/login">Try signing in again</a></p>');
        }
        const tenantId = (env.MS_TENANT_ID || "").trim();
        const clientId = (env.MS_CLIENT_ID || "").trim();
        const clientSecret = (env.MS_CLIENT_SECRET || "").trim();
        const redirectUri = `${origin}/auth/callback`;

        const tokenRes = await exchangeMicrosoftCode({
          tenantId,
          clientId,
          clientSecret,
          code,
          redirectUri,
          codeVerifier: oauthData.codeVerifier,
          fetchImpl,
        });
        if (!tokenRes.ok || !tokenRes.idToken) {
          return sendHtml(res, 401, `<h2>Sign-in token exchange failed</h2><p>${String(tokenRes.message || "Authentication failed").replace(/</g, "&lt;")}</p><p><a href="/auth/login">Retry</a></p>`);
        }
        const claims = decodeJwtPayload(tokenRes.idToken);
        const allowedDomains = parseAllowedDomains(env.ALLOWED_EMAIL_DOMAINS || "");
        const validated = validateMicrosoftIdTokenClaims(claims, {
          tenantId,
          clientId,
          allowedEmailDomains: allowedDomains,
        });
        if (!validated.ok) {
          return sendHtml(res, validated.status || 403, `<h2>Access Denied</h2><p>${String(validated.message).replace(/</g, "&lt;")}</p>`);
        }
        const sessionCookie = await createSessionCookie(validated.user, secret, secure);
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
            const body = await readJsonBody(req);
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
        const user = { id: `dev:${email}`, email, name };
        const sessionCookie = await createSessionCookie(user, secret, secure);
        if (String(req.headers.accept || "").includes("application/json")) {
          return sendJson(res, 200, { ok: true, user }, { "Set-Cookie": sessionCookie });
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

      // 3. Authenticated Team API
      if (pathname.startsWith("/api/team/")) {
        const user = await getSessionUserFromNodeReq(req, env);
        if (!user) {
          return sendJson(res, 401, { error: "unauthorized" });
        }

        if (pathname === "/api/team/me" && method === "GET") {
          return sendJson(res, 200, { user, orgName });
        }

        if (pathname === "/api/team/files" && method === "GET") {
          const personalRows = db
            .prepare("SELECT * FROM team_files WHERE scope = 'personal' AND owner_id = ? ORDER BY updated_at DESC")
            .all(user.id);
          const sharedRows = db
            .prepare("SELECT * FROM team_files WHERE scope = 'shared' ORDER BY updated_at DESC")
            .all();
          return sendJson(res, 200, {
            personal: personalRows.map((r) => rowToFile(r, false)),
            shared: sharedRows.map((r) => rowToFile(r, false)),
          });
        }

        if (pathname === "/api/team/files" && method === "POST") {
          const body = await readJsonBody(req);
          const scope = String(body.scope || "personal");
          if (!VALID_SCOPES.has(scope)) {
            return sendJson(res, 400, { error: "invalid_scope" });
          }
          let name, folder;
          try {
            name = sanitizeFileName(body.name);
            folder = sanitizeFolder(body.folder || "");
          } catch (e) {
            return sendJson(res, 400, { error: e.message });
          }
          const source = typeof body.source === "string" ? body.source : "";
          if (Buffer.byteLength(source, "utf8") > MAX_SOURCE_BYTES) {
            return sendJson(res, 413, { error: "source_too_large" });
          }
          const id = randomUUID();
          const now = new Date().toISOString();
          const ownerId = scope === "personal" ? user.id : null;
          const userJson = JSON.stringify(user);
          db.prepare(`
            INSERT INTO team_files (id, scope, owner_id, folder, name, source, flavor, material, version, created_by_json, updated_by_json, created_at, updated_at)
            VALUES (?, ?, ?, ?, ?, ?, ?, ?, 1, ?, ?, ?, ?)
          `).run(id, scope, ownerId, folder, name, source, body.flavor || null, body.material || null, userJson, userJson, now, now);

          const created = rowToFile(queryRow(scope, id, user.id), true);
          broadcastFileEvent("file.created", scope, ownerId, created, user);
          return sendJson(res, 201, { file: created });
        }

        // /api/team/files/:scope/:id(/move|/copy)?
        const m = pathname.match(/^\/api\/team\/files\/(personal|shared)\/([^/]+?)(?:\/(move|copy))?$/);
        if (m) {
          const scope = m[1];
          const id = decodeURIComponent(m[2]);
          const action = m[3] || null;

          if (!action && method === "GET") {
            const row = queryRow(scope, id, user.id);
            if (!row) return sendJson(res, 404, { error: "not_found" });
            return sendJson(res, 200, { file: rowToFile(row, true) });
          }

          if (!action && method === "PUT") {
            const row = queryRow(scope, id, user.id);
            if (!row) return sendJson(res, 404, { error: "not_found" });
            const body = await readJsonBody(req);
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
            if (Buffer.byteLength(source, "utf8") > MAX_SOURCE_BYTES) {
              return sendJson(res, 413, { error: "source_too_large" });
            }
            const flavor = body.flavor !== undefined ? body.flavor : row.flavor;
            const material = body.material !== undefined ? body.material : row.material;
            const nextVersion = Number(row.version) + 1;
            const now = new Date().toISOString();
            db.prepare(`
              UPDATE team_files
              SET name = ?, folder = ?, source = ?, flavor = ?, material = ?, version = ?, updated_by_json = ?, updated_at = ?
              WHERE id = ?
            `).run(name, folder, source, flavor, material, nextVersion, JSON.stringify(user), now, id);

            const updated = rowToFile(queryRow(scope, id, user.id), true);
            broadcastFileEvent("file.updated", scope, row.owner_id, updated, user);
            return sendJson(res, 200, { file: updated });
          }

          if (!action && method === "DELETE") {
            const row = queryRow(scope, id, user.id);
            if (!row) return sendJson(res, 404, { error: "not_found" });
            db.prepare("DELETE FROM team_files WHERE id = ?").run(id);
            broadcastScoped(scope, row.owner_id, { type: "file.deleted", scope, id, by: user });
            return sendJson(res, 200, { ok: true, id, scope });
          }

          if (action === "move" && method === "POST") {
            const row = queryRow(scope, id, user.id);
            if (!row) return sendJson(res, 404, { error: "not_found" });
            const body = await readJsonBody(req);
            const targetScope = String(body.targetScope || scope);
            if (!VALID_SCOPES.has(targetScope)) {
              return sendJson(res, 400, { error: "invalid_target_scope" });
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
            db.prepare(`
              UPDATE team_files
              SET scope = ?, owner_id = ?, folder = ?, name = ?, version = ?, updated_by_json = ?, updated_at = ?
              WHERE id = ?
            `).run(targetScope, newOwnerId, targetFolder, targetName, nextVersion, JSON.stringify(user), now, id);

            const moved = rowToFile(queryRow(targetScope, id, user.id), true);
            if (scope !== targetScope) {
              broadcastScoped(scope, row.owner_id, { type: "file.deleted", scope, id, by: user });
              broadcastFileEvent("file.created", targetScope, newOwnerId, moved, user);
            } else {
              broadcastFileEvent("file.updated", targetScope, newOwnerId, moved, user);
            }
            return sendJson(res, 200, { file: moved });
          }

          if (action === "copy" && method === "POST") {
            const row = queryRow(scope, id, user.id);
            if (!row) return sendJson(res, 404, { error: "not_found" });
            const body = await readJsonBody(req);
            const targetScope = String(body.targetScope || scope);
            if (!VALID_SCOPES.has(targetScope)) {
              return sendJson(res, 400, { error: "invalid_target_scope" });
            }
            let targetName = row.name;
            let targetFolder = row.folder || "";
            try {
              if (body.targetName !== undefined) targetName = sanitizeFileName(body.targetName);
              if (body.targetFolder !== undefined) targetFolder = sanitizeFolder(body.targetFolder);
            } catch (e) {
              return sendJson(res, 400, { error: e.message });
            }
            const newId = randomUUID();
            const newOwnerId = targetScope === "personal" ? user.id : null;
            const now = new Date().toISOString();
            const userJson = JSON.stringify(user);
            db.prepare(`
              INSERT INTO team_files (id, scope, owner_id, folder, name, source, flavor, material, version, created_by_json, updated_by_json, created_at, updated_at)
              VALUES (?, ?, ?, ?, ?, ?, ?, ?, 1, ?, ?, ?, ?)
            `).run(newId, targetScope, newOwnerId, targetFolder, targetName, row.source, row.flavor, row.material, userJson, userJson, now, now);

            const copied = rowToFile(queryRow(targetScope, newId, user.id), true);
            broadcastFileEvent("file.created", targetScope, newOwnerId, copied, user);
            return sendJson(res, 201, { file: copied });
          }
        }

        return sendJson(res, 404, { error: "not_found" });
      }

      // 4. Static ClearNC Studio assets
      if (method === "GET" || method === "HEAD") {
        return serveStatic(req, res, pathname);
      }

      res.writeHead(405);
      res.end("Method Not Allowed");
    } catch (err) {
      const status = err && err.status ? err.status : 500;
      sendJson(res, status, { error: err?.message || "internal_error" });
    }
  });

  // WebSocket Upgrade handler at /api/team/ws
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
      const ws = acceptNodeWebSocket(
        req,
        socket,
        head,
        { user, openFileId: null },
        {
          onMessage: (client, text) => {
            let msg;
            try {
              msg = JSON.parse(text);
            } catch {
              return;
            }
            if (msg.type === "ping") {
              client.send(JSON.stringify({ type: "pong" }));
              return;
            }
            if (msg.type === "presence.open") {
              client.attachment.openFileId =
                msg.scope === "shared" && typeof msg.fileId === "string" && msg.fileId.length > 0
                  ? msg.fileId
                  : null;
              broadcastPresence();
            }
          },
          onClose: (client) => {
            sockets.delete(client);
            broadcastPresence();
          },
        }
      );
      if (ws) {
        sockets.add(ws);
        ws.send(buildPresencePayload());
      }
    } catch {
      socket.destroy();
    }
  });

  return {
    server,
    db,
    sockets,
    close: () =>
      new Promise((resolve) => {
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
      `[clearnc-team-node] Listening on http://${host}:${port} (org="${process.env.ORG_NAME || "Team Workspace"}", devAuth=${process.env.DEV_AUTH === "true"})`
    );
  });
  for (const sig of ["SIGINT", "SIGTERM"]) {
    process.on(sig, () => {
      app.close().then(() => process.exit(0));
    });
  }
}
