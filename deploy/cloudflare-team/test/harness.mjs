/**
 * Shared in-memory test harness for the Cloudflare team backend.
 *
 * - `createMockDoSql` wraps Node's built-in SQLite (`node:sqlite`) in the Durable Object
 *   `ctx.storage.sql.exec(query, ...bindings)` cursor API (`toArray()` / `one()` / iterable).
 * - `MockWebSocket` mimics the hibernation-API server socket (`serializeAttachment`, `send`, `close`).
 * - `createTestHarness` wires the real Worker (`src/index.mjs`) to a real `TeamWorkspaceDO` instance
 *   through a fake `TEAM_WORKSPACE` namespace so every request flows Worker -> DO exactly like prod.
 */

import { DatabaseSync } from "node:sqlite";

import { createSessionCookie } from "../src/auth.mjs";
import worker from "../src/index.mjs";
import { TeamWorkspaceDO } from "../src/workspace-do.mjs";

export function createMockDoSql(db = new DatabaseSync(":memory:")) {
  return {
    db,
    exec(query, ...bindings) {
      const stmt = db.prepare(query.trim());
      let rows = [];
      if (stmt.columns().length > 0) {
        rows = stmt.all(...bindings).map((r) => ({ ...r }));
      } else {
        stmt.run(...bindings);
      }
      return {
        toArray: () => rows,
        one: () => {
          if (rows.length !== 1) throw new Error(`Expected 1 row, got ${rows.length}`);
          return rows[0];
        },
        [Symbol.iterator]: () => rows[Symbol.iterator](),
      };
    },
  };
}

export class MockWebSocket {
  constructor(label = "") {
    this.label = label;
    this.attachment = null;
    this.sent = [];
    this.closed = false;
    this.closeInfo = null;
    this.peer = null;
  }

  serializeAttachment(value) {
    this.attachment = structuredClone(value);
  }

  deserializeAttachment() {
    return this.attachment === null ? null : structuredClone(this.attachment);
  }

  send(data) {
    if (this.closed) throw new Error("Socket is closed");
    this.sent.push(typeof data === "string" ? JSON.parse(data) : data);
  }

  close(code = 1000, reason = "") {
    this.closed = true;
    this.closeInfo = { code, reason };
  }

  drainMessages() {
    const copy = this.sent.slice();
    this.sent.length = 0;
    return copy;
  }

  /** Drain only messages of a given `type`, leaving the rest queued. */
  drainOfType(type) {
    const hit = this.sent.filter((m) => m.type === type);
    this.sent = this.sent.filter((m) => m.type !== type);
    return hit;
  }
}

export const TEST_PASSWORD = ["unit", "test", "pass", "phrase"].join("-");
const TEST_SESSION_KEY = Buffer.alloc(32, 0x42).toString("hex");

export const BASE_ENV = Object.freeze({
  ORG_NAME: "Test Precision Works",
  SESSION_SECRET: TEST_SESSION_KEY,
  ALLOWED_EMAIL_DOMAINS: "",
  DEV_AUTH: "false",
  AUTH_RATE_LIMIT_DISABLED: "true",
});

/**
 * @param {Record<string, any>} [envOverrides]
 * @param {{ sql?: ReturnType<typeof createMockDoSql> }} [opts]
 */
export function createTestHarness(envOverrides = {}, opts = {}) {
  const sql = opts.sql || createMockDoSql();
  /** @type {Set<MockWebSocket>} */
  const acceptedSockets = new Set();
  let txDepth = 0;
  let alarmAt = null;

  const ctx = {
    storage: {
      sql,
      transactionSync(fn) {
        if (txDepth > 0) return fn();
        txDepth++;
        sql.db.exec("BEGIN");
        try {
          const out = fn();
          sql.db.exec("COMMIT");
          return out;
        } catch (err) {
          sql.db.exec("ROLLBACK");
          throw err;
        } finally {
          txDepth--;
        }
      },
      async getAlarm() {
        return alarmAt;
      },
      async setAlarm(ts) {
        alarmAt = ts;
      },
      async deleteAlarm() {
        alarmAt = null;
      },
    },
    blockConcurrencyWhile(fn) {
      // Run the initializer eagerly (the real runtime blocks all events until it settles).
      return Promise.resolve(fn());
    },
    acceptWebSocket(ws) {
      acceptedSockets.add(ws);
    },
    getWebSockets() {
      return Array.from(acceptedSockets).filter((ws) => !ws.closed);
    },
  };

  const baseEnv = {
    ...BASE_ENV,
    __createWebSocketPair() {
      const client = new MockWebSocket("client");
      const server = new MockWebSocket("server");
      client.peer = server;
      server.peer = client;
      return [client, server];
    },
    __createWsUpgradeResponse(client) {
      const res = new Response(null, { status: 200, headers: { "X-Mock-Ws-Upgrade": "101" } });
      res.webSocket = client;
      return res;
    },
    ASSETS: {
      async fetch(req) {
        const u = new URL(req.url);
        return new Response(`STATIC:${u.pathname}`, { status: 200, headers: { "Content-Type": "text/html" } });
      },
    },
    ...envOverrides,
  };

  const workspaceDo = new TeamWorkspaceDO(ctx, baseEnv);

  const env = {
    ...baseEnv,
    TEAM_WORKSPACE: {
      idFromName(name) {
        return { name };
      },
      get() {
        return { fetch: (req) => workspaceDo.fetch(req) };
      },
    },
  };

  async function authCookieFor(user) {
    const setCookie = await createSessionCookie(user, env.SESSION_SECRET, true);
    return setCookie.split(";")[0];
  }

  async function callWorker(path, { method = "GET", headers = {}, body, cookie } = {}) {
    const hdrs = new Headers(headers);
    if (cookie) hdrs.set("Cookie", cookie);
    if (body !== undefined && !hdrs.has("Content-Type")) hdrs.set("Content-Type", "application/json");
    const req = new Request(`https://studio.example.com${path}`, {
      method,
      headers: hdrs,
      body: body !== undefined ? (typeof body === "string" ? body : JSON.stringify(body)) : undefined,
    });
    return worker.fetch(req, env, {});
  }

  /** JSON convenience wrapper: `{ status, data, headers, cookie }`. */
  async function api(path, { method = "GET", cookie, body, headers } = {}) {
    const res = await callWorker(path, { method, cookie, body, headers });
    const text = await res.text();
    let data = null;
    try {
      data = text ? JSON.parse(text) : null;
    } catch {
      data = text;
    }
    const setCookie = typeof res.headers.getSetCookie === "function" ? res.headers.getSetCookie() : [];
    const session = setCookie.find((c) => c.startsWith("clearnc_session="));
    return {
      status: res.status,
      data,
      headers: res.headers,
      cookie: session ? session.split(";")[0] : null,
      setCookies: setCookie,
    };
  }

  /** Sign up through the real `/auth/signup` route and return `{ user, cookie, res }`. */
  async function signup(name, email, password = TEST_PASSWORD, extra = {}) {
    const res = await api("/auth/signup", { method: "POST", body: { name, email, password, ...extra } });
    return { res, user: res.data?.user, cookie: res.cookie, teams: res.data?.teams };
  }

  async function login(email, password = TEST_PASSWORD, extra = {}) {
    const res = await api("/auth/login", { method: "POST", body: { email, password, ...extra } });
    return { res, user: res.data?.user, cookie: res.cookie };
  }

  /** Open a hibernating WebSocket for a cookie; returns the DO-side server socket. */
  async function connectWs(cookie, query = "") {
    const res = await callWorker(`/api/team/ws${query}`, {
      method: "GET",
      cookie,
      headers: { Upgrade: "websocket" },
    });
    if (res.headers.get("X-Mock-Ws-Upgrade") !== "101") {
      throw new Error(`WS upgrade failed with HTTP ${res.status}`);
    }
    return res.webSocket.peer;
  }

  /** Deliver a client frame to the DO exactly like the runtime would. */
  function wsSend(ws, obj) {
    return workspaceDo.webSocketMessage(ws, JSON.stringify(obj));
  }

  /** Simulate the browser closing a tab. */
  async function disconnectWs(serverWs) {
    await workspaceDo.webSocketClose(serverWs, 1000, "client_closed");
    acceptedSockets.delete(serverWs);
  }

  return {
    env,
    sql,
    ctx,
    workspaceDo,
    acceptedSockets,
    authCookieFor,
    callWorker,
    api,
    signup,
    login,
    connectWs,
    wsSend,
    disconnectWs,
    getAlarm: () => alarmAt,
  };
}

export const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
