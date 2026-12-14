import { describe, it } from "node:test";
import assert from "node:assert/strict";
import { DatabaseSync } from "node:sqlite";

import {
  COOKIE_OAUTH,
  COOKIE_SESSION,
  base64UrlEncode,
  buildMicrosoftAuthorizeUrl,
  createSessionCookie,
  decodeJwtPayload,
  generatePkcePair,
  parseCookies,
  sanitizeReturnTo,
  sha256Base64Url,
  signPayload,
  validateMicrosoftIdTokenClaims,
  verifyPayload,
} from "../src/auth.mjs";
import worker from "../src/index.mjs";
import {
  MAX_WS_SOURCE_BYTES,
  TeamWorkspaceDO,
  sanitizeFileName,
  sanitizeFolder,
} from "../src/workspace-do.mjs";

// ---------------------------------------------------------------------------
// Test Harness: Real SQLite (`node:sqlite`) + Mock WebSocket Hibernation DO
// ---------------------------------------------------------------------------

/**
 * Wrap Node's built-in SQLite `DatabaseSync` to match Cloudflare Durable Objects'
 * `ctx.storage.sql.exec(query, ...bindings)` cursor API.
 */
function createMockDoSql() {
  const db = new DatabaseSync(":memory:");
  return {
    db,
    exec(query, ...bindings) {
      const trimmed = query.trim();
      const stmt = db.prepare(trimmed);
      if (/^SELECT\b/i.test(trimmed)) {
        const rows = stmt.all(...bindings).map((r) => ({ ...r }));
        return {
          toArray: () => rows,
          one: () => {
            if (rows.length !== 1) throw new Error(`Expected 1 row, got ${rows.length}`);
            return rows[0];
          },
          [Symbol.iterator]: () => rows[Symbol.iterator](),
        };
      }
      stmt.run(...bindings);
      return {
        toArray: () => [],
        [Symbol.iterator]: () => [][Symbol.iterator](),
      };
    },
  };
}

class MockWebSocket {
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
    if (this.closed) {
      throw new Error("Socket is closed");
    }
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
}

function createTestHarness(envOverrides = {}) {
  const sql = createMockDoSql();
  /** @type {Set<MockWebSocket>} */
  const acceptedSockets = new Set();

  const ctx = {
    storage: { sql },
    blockConcurrencyWhile(fn) {
      return Promise.resolve().then(fn);
    },
    acceptWebSocket(ws) {
      acceptedSockets.add(ws);
    },
    getWebSockets() {
      return Array.from(acceptedSockets);
    },
  };

  const baseEnv = {
    ORG_NAME: "Test Precision Works",
    MS_TENANT_ID: "11111111-2222-3333-4444-555555555555",
    MS_CLIENT_ID: "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee",
    MS_CLIENT_SECRET: "super-secret-entra-client-secret",
    SESSION_SECRET: "test-hmac-session-secret-32bytes-minimum!!",
    ALLOWED_EMAIL_DOMAINS: "",
    DEV_AUTH: "false",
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
        return new Response(`STATIC:${u.pathname}`, {
          status: 200,
          headers: { "Content-Type": "text/html" },
        });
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
        return {
          fetch: (req) => workspaceDo.fetch(req),
        };
      },
    },
  };

  /**
   * Create a valid `Cookie: clearnc_session=...` header for a user.
   */
  async function authCookieFor(user) {
    const setCookie = await createSessionCookie(user, env.SESSION_SECRET, true);
    return setCookie.split(";")[0];
  }

  /**
   * Perform an HTTP request against the Worker entrypoint.
   */
  async function callWorker(path, { method = "GET", headers = {}, body, cookie } = {}) {
    const hdrs = new Headers(headers);
    if (cookie) hdrs.set("Cookie", cookie);
    if (body !== undefined && !hdrs.has("Content-Type")) {
      hdrs.set("Content-Type", "application/json");
    }
    const req = new Request(`https://studio.example.com${path}`, {
      method,
      headers: hdrs,
      body: body !== undefined ? (typeof body === "string" ? body : JSON.stringify(body)) : undefined,
    });
    return worker.fetch(req, env, {});
  }

  /**
   * Open a WebSocket connection for a user through the Worker -> DO upgrade path.
   * Returns the server-side MockWebSocket (where DO calls `ws.send(...)`).
   */
  async function connectWs(user) {
    const cookie = await authCookieFor(user);
    const res = await callWorker("/api/team/ws", {
      method: "GET",
      cookie,
      headers: { Upgrade: "websocket" },
    });
    assert.equal(res.headers.get("X-Mock-Ws-Upgrade"), "101");
    assert.ok(res.webSocket);
    const serverWs = res.webSocket.peer;
    assert.ok(serverWs);
    return serverWs;
  }

  function disconnectWs(serverWs) {
    acceptedSockets.delete(serverWs);
    return workspaceDo.webSocketClose(serverWs, 1000, "client_closed", true);
  }

  return {
    env,
    workspaceDo,
    acceptedSockets,
    authCookieFor,
    callWorker,
    connectWs,
    disconnectWs,
  };
}

function makeFakeJwt(payloadObj) {
  const header = base64UrlEncode(JSON.stringify({ alg: "RS256", typ: "JWT" }));
  const payload = base64UrlEncode(JSON.stringify(payloadObj));
  const sig = base64UrlEncode("mock-signature-bytes");
  return `${header}.${payload}.${sig}`;
}

function getSetCookies(response) {
  if (typeof response.headers.getSetCookie === "function") {
    return response.headers.getSetCookie();
  }
  const single = response.headers.get("set-cookie");
  return single ? [single] : [];
}

// ---------------------------------------------------------------------------
// 1. Auth Crypto, PKCE S256 & Microsoft Entra ID Single-Tenant Claims Tests
// ---------------------------------------------------------------------------

describe("auth.mjs — HMAC cookies, PKCE S256, and single-tenant OIDC validation", () => {
  const SECRET = "unit-test-hmac-secret-key-0123456789";

  it("signs and verifies HMAC-SHA256 payloads and rejects tampering or expiry", async () => {
    const now = 1_750_000_000_000;
    const token = await signPayload({ user: { id: "u1", email: "a@example.com", name: "Alice" } }, SECRET, 600, now);

    // Valid token succeeds
    const verified = await verifyPayload(token, SECRET, now + 5000);
    assert.equal(verified?.user?.id, "u1");
    assert.equal(verified?.user?.name, "Alice");

    // Wrong secret rejected
    assert.equal(await verifyPayload(token, "wrong-secret", now + 5000), null);

    // Tampered payload rejected
    const [bodyB64, sigB64] = token.split(".");
    const tamperedBody = base64UrlEncode(
      JSON.stringify({ user: { id: "admin", email: "admin@example.com", name: "Admin" }, exp: Math.floor(now / 1000) + 600 }),
    );
    assert.equal(await verifyPayload(`${tamperedBody}.${sigB64}`, SECRET, now + 5000), null);

    // Tampered signature rejected
    const flippedSig = (sigB64[0] === "A" ? "B" : "A") + sigB64.slice(1);
    assert.equal(await verifyPayload(`${bodyB64}.${flippedSig}`, SECRET, now + 5000), null);

    // Expired token rejected
    assert.equal(await verifyPayload(token, SECRET, now + 601_000), null);

    // Malformed strings rejected
    assert.equal(await verifyPayload("not-a-valid-token", SECRET, now), null);
    assert.equal(await verifyPayload("a.b.c", SECRET, now), null);
    assert.equal(await verifyPayload("", SECRET, now), null);
  });

  it("generates RFC 7636 PKCE S256 verifier and matching SHA-256 challenge", async () => {
    const pair1 = await generatePkcePair();
    const pair2 = await generatePkcePair();

    assert.equal(pair1.method, "S256");
    assert.ok(pair1.codeVerifier.length >= 43);
    assert.match(pair1.codeVerifier, /^[A-Za-z0-9_-]+$/);
    assert.notEqual(pair1.codeVerifier, pair2.codeVerifier);

    const recomputed = await sha256Base64Url(pair1.codeVerifier);
    assert.equal(pair1.codeChallenge, recomputed);
  });

  it("enforces strict single-tenant tid, audience, issuer, expiry, and ALLOWED_EMAIL_DOMAINS", () => {
    const tenantId = "11111111-2222-3333-4444-555555555555";
    const clientId = "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee";
    const nowMs = 1_750_000_000_000;
    const nowSec = Math.floor(nowMs / 1000);

    const validClaims = {
      tid: tenantId.toUpperCase(), // GUID case-insensitivity check
      iss: `https://login.microsoftonline.com/${tenantId}/v2.0`,
      aud: clientId,
      oid: "oid-alice-123",
      preferred_username: "Alice.Engineer@Acme.com",
      name: "Alice Engineer",
      exp: nowSec + 3600,
      nbf: nowSec - 10,
    };

    const ok = validateMicrosoftIdTokenClaims(validClaims, {
      tenantId,
      clientId,
      allowedEmailDomains: "acme.com, partner.org",
      nowMs,
    });
    assert.equal(ok.ok, true);
    assert.deepEqual(ok.user, {
      id: "oid-alice-123",
      email: "alice.engineer@acme.com",
      name: "Alice Engineer",
    });

    // Wrong tenant ID must be strictly rejected
    const wrongTenant = validateMicrosoftIdTokenClaims(
      { ...validClaims, tid: "99999999-9999-9999-9999-999999999999" },
      { tenantId, clientId, nowMs },
    );
    assert.equal(wrongTenant.ok, false);
    assert.equal(wrongTenant.error, "tenant_mismatch");
    assert.equal(wrongTenant.status, 403);

    // Missing tid rejected
    const missingTid = validateMicrosoftIdTokenClaims(
      { ...validClaims, tid: undefined },
      { tenantId, clientId, nowMs },
    );
    assert.equal(missingTid.ok, false);
    assert.equal(missingTid.error, "tenant_mismatch");

    // Wrong audience rejected
    const wrongAud = validateMicrosoftIdTokenClaims(
      { ...validClaims, aud: "different-client-id" },
      { tenantId, clientId, nowMs },
    );
    assert.equal(wrongAud.ok, false);
    assert.equal(wrongAud.error, "audience_mismatch");

    // Disallowed email domain rejected
    const wrongDomain = validateMicrosoftIdTokenClaims(
      { ...validClaims, preferred_username: "guest@external-corp.com" },
      { tenantId, clientId, allowedEmailDomains: "acme.com", nowMs },
    );
    assert.equal(wrongDomain.ok, false);
    assert.equal(wrongDomain.error, "email_domain_not_allowed");
    assert.equal(wrongDomain.status, 403);

    // Expired ID token rejected
    const expired = validateMicrosoftIdTokenClaims(
      { ...validClaims, exp: nowSec - 120 },
      { tenantId, clientId, nowMs },
    );
    assert.equal(expired.ok, false);
    assert.equal(expired.error, "token_expired");
    assert.equal(expired.status, 401);
  });

  it("sanitizes returnTo, folders, and filenames safely", () => {
    assert.equal(sanitizeReturnTo("/studio.html?file=1"), "/studio.html?file=1");
    assert.equal(sanitizeReturnTo("https://evil.example/phish"), "/studio.html");
    assert.equal(sanitizeReturnTo("//evil.example"), "/studio.html");
    assert.equal(sanitizeReturnTo("/\\evil.example"), "/studio.html");

    assert.equal(sanitizeFolder("/mill3///brackets/rev-a/"), "mill3/brackets/rev-a");
    assert.equal(sanitizeFolder("\\lathe\\shafts\\"), "lathe/shafts");
    assert.equal(sanitizeFolder(""), "");
    assert.throws(() => sanitizeFolder("mill3/../secrets"), /must not contain/);
    assert.throws(() => sanitizeFolder("./local"), /must not contain/);

    assert.equal(sanitizeFileName("bracket"), "bracket.cnc");
    assert.equal(sanitizeFileName("bracket.CNC"), "bracket.cnc");
    assert.equal(sanitizeFileName("sub/dir/valve.cnc"), "subdirvalve.cnc");
    assert.throws(() => sanitizeFileName("../escape.cnc"), /must not contain/);
    assert.throws(() => sanitizeFileName(".cnc"), /must include characters/);
  });

  it("builds Microsoft authorize URL and decodes JWT payloads accurately", () => {
    const urlStr = buildMicrosoftAuthorizeUrl({
      tenantId: "tenant-123",
      clientId: "client-456",
      redirectUri: "https://studio.example.com/auth/callback",
      state: "st-xyz",
      codeChallenge: "cc-abc",
    });
    const u = new URL(urlStr);
    assert.equal(u.origin, "https://login.microsoftonline.com");
    assert.equal(u.pathname, "/tenant-123/oauth2/v2.0/authorize");
    assert.equal(u.searchParams.get("client_id"), "client-456");
    assert.equal(u.searchParams.get("response_type"), "code");
    assert.equal(u.searchParams.get("code_challenge_method"), "S256");
    assert.equal(u.searchParams.get("scope"), "openid profile email");

    const jwt = makeFakeJwt({ tid: "tenant-123", name: "José Machinist" });
    const decoded = decodeJwtPayload(jwt);
    assert.equal(decoded?.name, "José Machinist");
    assert.equal(decodeJwtPayload("bad.jwt"), null);
  });
});

// ---------------------------------------------------------------------------
// 2. Worker OIDC Flow, Cookies, Dev Auth & Static Assets Fallback
// ---------------------------------------------------------------------------

describe("index.mjs — Config, Microsoft Entra OIDC flow, session cookies, and assets", () => {
  it("serves /api/team/config unauthenticated and gates /api/team/me & files API", async () => {
    const { callWorker } = createTestHarness();

    const cfgRes = await callWorker("/api/team/config");
    assert.equal(cfgRes.status, 200);
    assert.deepEqual(await cfgRes.json(), {
      enabled: true,
      provider: "microsoft",
      orgName: "Test Precision Works",
      loginUrl: "/auth/login",
      logoutUrl: "/auth/logout",
      devAuth: false,
    });

    const meRes = await callWorker("/api/team/me");
    assert.equal(meRes.status, 401);

    // Spoofing internal DO user header without session cookie must still return 401
    const spoofRes = await callWorker("/api/team/files", {
      headers: {
        "x-clearnc-user": base64UrlEncode(JSON.stringify({ id: "hacker", email: "h@x.com", name: "H" })),
      },
    });
    assert.equal(spoofRes.status, 401);

    // Static assets fallback works normally
    const assetRes = await callWorker("/studio.html");
    assert.equal(assetRes.status, 200);
    assert.equal(await assetRes.text(), "STATIC:/studio.html");
  });

  it("completes full Microsoft OIDC + PKCE login -> callback -> /me -> logout flow and rejects foreign tenants", async () => {
    const tenantId = "11111111-2222-3333-4444-555555555555";
    const clientId = "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee";
    const nowSec = Math.floor(Date.now() / 1000);

    let nextIdToken = makeFakeJwt({
      tid: tenantId,
      iss: `https://login.microsoftonline.com/${tenantId}/v2.0`,
      aud: clientId,
      oid: "oid-alice",
      preferred_username: "alice@precision.test",
      name: "Alice Machinist",
      exp: nowSec + 3600,
    });

    let capturedTokenReqBody = null;
    const { callWorker } = createTestHarness({
      ALLOWED_EMAIL_DOMAINS: "precision.test",
      async __fetch(url, init) {
        assert.equal(url, `https://login.microsoftonline.com/${tenantId}/oauth2/v2.0/token`);
        capturedTokenReqBody = new URLSearchParams(init.body);
        return new Response(JSON.stringify({ id_token: nextIdToken, token_type: "Bearer" }), {
          status: 200,
          headers: { "Content-Type": "application/json" },
        });
      },
    });

    // Step 1: GET /auth/login
    const loginRes = await callWorker("/auth/login?returnTo=/studio.html");
    assert.equal(loginRes.status, 302);
    const location = new URL(loginRes.headers.get("location"));
    assert.equal(location.origin, "https://login.microsoftonline.com");
    assert.equal(location.pathname, `/${tenantId}/oauth2/v2.0/authorize`);
    assert.equal(location.searchParams.get("code_challenge_method"), "S256");

    const state = location.searchParams.get("state");
    const challenge = location.searchParams.get("code_challenge");
    assert.ok(state && challenge);

    const loginCookies = getSetCookies(loginRes);
    const oauthSetCookie = loginCookies.find((c) => c.startsWith(`${COOKIE_OAUTH}=`));
    assert.ok(oauthSetCookie);
    assert.match(oauthSetCookie, /HttpOnly/);
    assert.match(oauthSetCookie, /SameSite=Lax/);
    assert.match(oauthSetCookie, /Secure/);
    const oauthCookiePair = oauthSetCookie.split(";")[0];

    // Step 2a: Callback with mismatched state fails with 400
    const badStateRes = await callWorker(`/auth/callback?code=abc&state=wrong-state`, {
      cookie: oauthCookiePair,
    });
    assert.equal(badStateRes.status, 400);

    // Step 2b: Callback with foreign tenant ID fails strictly with 403
    nextIdToken = makeFakeJwt({
      tid: "99999999-9999-9999-9999-999999999999",
      aud: clientId,
      oid: "oid-outsider",
      preferred_username: "outsider@precision.test",
      name: "Outsider",
      exp: nowSec + 3600,
    });
    const foreignRes = await callWorker(`/auth/callback?code=abc&state=${encodeURIComponent(state)}`, {
      cookie: oauthCookiePair,
    });
    assert.equal(foreignRes.status, 403);

    // Step 2c: Callback with valid single-tenant ID token succeeds and sets clearnc_session
    nextIdToken = makeFakeJwt({
      tid: tenantId,
      iss: `https://login.microsoftonline.com/${tenantId}/v2.0`,
      aud: clientId,
      oid: "oid-alice",
      preferred_username: "alice@precision.test",
      name: "Alice Machinist",
      exp: nowSec + 3600,
    });
    const cbRes = await callWorker(`/auth/callback?code=valid-code&state=${encodeURIComponent(state)}`, {
      cookie: oauthCookiePair,
    });
    assert.equal(cbRes.status, 302);
    assert.equal(cbRes.headers.get("location"), "/studio.html");

    // Verify PKCE code_verifier sent to Entra token endpoint matches original code_challenge
    assert.equal(capturedTokenReqBody.get("code"), "valid-code");
    assert.equal(
      await sha256Base64Url(capturedTokenReqBody.get("code_verifier")),
      challenge,
    );

    const cbCookies = getSetCookies(cbRes);
    const sessionSetCookie = cbCookies.find((c) => c.startsWith(`${COOKIE_SESSION}=`));
    assert.ok(sessionSetCookie);
    assert.match(sessionSetCookie, /HttpOnly/);
    assert.match(sessionSetCookie, /Max-Age=604800/);
    const sessionCookiePair = sessionSetCookie.split(";")[0];

    // Step 3: /api/team/me succeeds with valid cookie
    const meRes = await callWorker("/api/team/me", { cookie: sessionCookiePair });
    assert.equal(meRes.status, 200);
    assert.deepEqual(await meRes.json(), {
      user: { id: "oid-alice", email: "alice@precision.test", name: "Alice Machinist" },
      orgName: "Test Precision Works",
    });

    // Tampered session cookie is rejected
    const parsed = parseCookies(sessionCookiePair);
    const tamperedCookie = `${COOKIE_SESSION}=${encodeURIComponent(parsed[COOKIE_SESSION] + "x")}`;
    const tamperedMe = await callWorker("/api/team/me", { cookie: tamperedCookie });
    assert.equal(tamperedMe.status, 401);

    // Step 4: Logout clears cookies (POST returns JSON, GET redirects)
    const logoutPost = await callWorker("/auth/logout", { method: "POST", cookie: sessionCookiePair });
    assert.equal(logoutPost.status, 200);
    assert.deepEqual(await logoutPost.json(), { ok: true });
    assert.ok(getSetCookies(logoutPost).some((c) => c.startsWith(`${COOKIE_SESSION}=`) && c.includes("Max-Age=0")));

    const logoutGet = await callWorker("/auth/logout", { method: "GET", cookie: sessionCookiePair });
    assert.equal(logoutGet.status, 302);
    assert.equal(logoutGet.headers.get("location"), "/studio.html");
  });

  it("supports DEV_AUTH=true locally and disables /auth/dev-login when DEV_AUTH=false", async () => {
    const prod = createTestHarness({ DEV_AUTH: "false" });
    const prodDevRes = await prod.callWorker("/auth/dev-login");
    assert.equal(prodDevRes.status, 404);

    const dev = createTestHarness({ DEV_AUTH: "true", MS_TENANT_ID: "", MS_CLIENT_ID: "" });
    const loginRedirect = await dev.callWorker("/auth/login");
    assert.equal(loginRedirect.status, 302);
    assert.equal(loginRedirect.headers.get("location"), "/auth/dev-login?returnTo=%2Fstudio.html");

    const devLoginRes = await dev.callWorker("/auth/login?email=bob@local.test&name=Bob", {
      headers: { Accept: "application/json" },
    });
    assert.equal(devLoginRes.status, 200);
    const devBody = await devLoginRes.json();
    assert.equal(devBody.ok, true);
    assert.equal(devBody.user.email, "bob@local.test");
    const cookie = getSetCookies(devLoginRes)[0].split(";")[0];

    const meRes = await dev.callWorker("/api/team/me", { cookie });
    assert.equal(meRes.status, 200);
    assert.equal((await meRes.json()).user.name, "Bob");
  });
});

// ---------------------------------------------------------------------------
// 3. Files API: Personal Isolation, Shared Visibility, Move, Copy, 409 Conflict
// ---------------------------------------------------------------------------

describe("TeamWorkspaceDO — Personal isolation, Shared collaboration, Move/Copy, and 409 Conflict", () => {
  const ALICE = { id: "user-alice", email: "alice@org.test", name: "Alice" };
  const BOB = { id: "user-bob", email: "bob@org.test", name: "Bob" };

  it("enforces strict Personal isolation between User A and User B while sharing Shared files", async () => {
    const { authCookieFor, callWorker } = createTestHarness();
    const aliceCookie = await authCookieFor(ALICE);
    const bobCookie = await authCookieFor(BOB);

    // Alice creates a personal file and a shared file
    const pCreate = await callWorker("/api/team/files", {
      method: "POST",
      cookie: aliceCookie,
      body: {
        scope: "personal",
        folder: "/drafts//mill3/",
        name: "secret_fixture",
        source: "flavor mill3\nstock 100 100 25",
        flavor: "mill3",
        material: "6061-T6",
      },
    });
    assert.equal(pCreate.status, 201);
    const { file: alicePersonal } = await pCreate.json();
    assert.equal(alicePersonal.scope, "personal");
    assert.equal(alicePersonal.ownerId, ALICE.id);
    assert.equal(alicePersonal.folder, "drafts/mill3");
    assert.equal(alicePersonal.name, "secret_fixture.cnc");
    assert.equal(alicePersonal.version, 1);

    const sCreate = await callWorker("/api/team/files", {
      method: "POST",
      cookie: aliceCookie,
      body: {
        scope: "shared",
        folder: "production/lathe",
        name: "drive_shaft.cnc",
        source: "flavor lathe\nstock od 50 len 120",
        flavor: "lathe",
        material: "4140",
      },
    });
    assert.equal(sCreate.status, 201);
    const { file: sharedFile } = await sCreate.json();
    assert.equal(sharedFile.scope, "shared");
    assert.equal(sharedFile.ownerId, null);

    // Alice lists files: sees 1 personal + 1 shared, neither containing `source`
    const aliceListRes = await callWorker("/api/team/files", { cookie: aliceCookie });
    assert.equal(aliceListRes.status, 200);
    const aliceList = await aliceListRes.json();
    assert.equal(aliceList.personal.length, 1);
    assert.equal(aliceList.shared.length, 1);
    assert.equal("source" in aliceList.personal[0], false);
    assert.equal("source" in aliceList.shared[0], false);

    // Bob lists files: sees 0 personal + 1 shared
    const bobListRes = await callWorker("/api/team/files", { cookie: bobCookie });
    assert.equal(bobListRes.status, 200);
    const bobList = await bobListRes.json();
    assert.equal(bobList.personal.length, 0);
    assert.equal(bobList.shared.length, 1);
    assert.equal(bobList.shared[0].id, sharedFile.id);

    // Bob CANNOT read, update, delete, move, or copy Alice's personal file
    assert.equal(
      (await callWorker(`/api/team/files/personal/${alicePersonal.id}`, { cookie: bobCookie })).status,
      403,
    );
    assert.equal(
      (
        await callWorker(`/api/team/files/personal/${alicePersonal.id}`, {
          method: "PUT",
          cookie: bobCookie,
          body: { source: "pwned" },
        })
      ).status,
      403,
    );
    assert.equal(
      (
        await callWorker(`/api/team/files/personal/${alicePersonal.id}`, {
          method: "DELETE",
          cookie: bobCookie,
        })
      ).status,
      403,
    );
    assert.equal(
      (
        await callWorker(`/api/team/files/personal/${alicePersonal.id}/move`, {
          method: "POST",
          cookie: bobCookie,
          body: { targetScope: "shared" },
        })
      ).status,
      403,
    );
    assert.equal(
      (
        await callWorker(`/api/team/files/personal/${alicePersonal.id}/copy`, {
          method: "POST",
          cookie: bobCookie,
          body: { targetScope: "personal" },
        })
      ).status,
      403,
    );

    // Bob CAN read and edit the shared file
    const bobGetShared = await callWorker(`/api/team/files/shared/${sharedFile.id}`, { cookie: bobCookie });
    assert.equal(bobGetShared.status, 200);
    assert.equal((await bobGetShared.json()).file.source, "flavor lathe\nstock od 50 len 120");
  });

  it("detects concurrent edits via expectedVersion -> 409 Conflict and allows force overwrite", async () => {
    const { authCookieFor, callWorker } = createTestHarness();
    const aliceCookie = await authCookieFor(ALICE);
    const bobCookie = await authCookieFor(BOB);

    const created = await (
      await callWorker("/api/team/files", {
        method: "POST",
        cookie: aliceCookie,
        body: { scope: "shared", name: "manifold.cnc", source: "v1-source" },
      })
    ).json();
    const fileId = created.file.id;
    assert.equal(created.file.version, 1);

    // Alice saves v1 -> v2
    const aliceSave = await callWorker(`/api/team/files/shared/${fileId}`, {
      method: "PUT",
      cookie: aliceCookie,
      body: { source: "v2-alice-edit", expectedVersion: 1 },
    });
    assert.equal(aliceSave.status, 200);
    assert.equal((await aliceSave.json()).file.version, 2);

    // Bob tries saving with stale expectedVersion=1 -> 409 Conflict with latest server copy
    const bobConflict = await callWorker(`/api/team/files/shared/${fileId}`, {
      method: "PUT",
      cookie: bobCookie,
      body: { source: "v2-bob-stale", expectedVersion: 1 },
    });
    assert.equal(bobConflict.status, 409);
    const conflictBody = await bobConflict.json();
    assert.equal(conflictBody.error, "conflict");
    assert.equal(conflictBody.current.version, 2);
    assert.equal(conflictBody.current.source, "v2-alice-edit");
    assert.equal(conflictBody.current.updatedBy.id, ALICE.id);

    // Bob force-overwrites -> 200 and increments version to 3
    const bobForce = await callWorker(`/api/team/files/shared/${fileId}`, {
      method: "PUT",
      cookie: bobCookie,
      body: { source: "v3-bob-forced", expectedVersion: 1, force: true },
    });
    assert.equal(bobForce.status, 200);
    const forced = (await bobForce.json()).file;
    assert.equal(forced.version, 3);
    assert.equal(forced.source, "v3-bob-forced");
    assert.equal(forced.updatedBy.id, BOB.id);
  });

  it("supports atomic Move (Personal <-> Shared) and Copy (Personal <-> Shared)", async () => {
    const { authCookieFor, callWorker } = createTestHarness();
    const aliceCookie = await authCookieFor(ALICE);
    const bobCookie = await authCookieFor(BOB);

    // Create personal file as Alice
    const { file: orig } = await (
      await callWorker("/api/team/files", {
        method: "POST",
        cookie: aliceCookie,
        body: { scope: "personal", folder: "wip", name: "housing.cnc", source: "housing v1", flavor: "mill5" },
      })
    ).json();

    // Copy Personal -> Shared
    const copyToSharedRes = await callWorker(`/api/team/files/personal/${orig.id}/copy`, {
      method: "POST",
      cookie: aliceCookie,
      body: { targetScope: "shared", targetFolder: "released", targetName: "housing_prod" },
    });
    assert.equal(copyToSharedRes.status, 201);
    const { file: sharedCopy } = await copyToSharedRes.json();
    assert.notEqual(sharedCopy.id, orig.id);
    assert.equal(sharedCopy.scope, "shared");
    assert.equal(sharedCopy.ownerId, null);
    assert.equal(sharedCopy.folder, "released");
    assert.equal(sharedCopy.name, "housing_prod.cnc");
    assert.equal(sharedCopy.version, 1);
    assert.equal(sharedCopy.source, "housing v1");

    // Copy Shared -> Personal (as Bob)
    const copyToPersonalRes = await callWorker(`/api/team/files/shared/${sharedCopy.id}/copy`, {
      method: "POST",
      cookie: bobCookie,
      body: { targetScope: "personal", targetFolder: "bobs-scratch" },
    });
    assert.equal(copyToPersonalRes.status, 201);
    const { file: bobCopy } = await copyToPersonalRes.json();
    assert.notEqual(bobCopy.id, sharedCopy.id);
    assert.equal(bobCopy.scope, "personal");
    assert.equal(bobCopy.ownerId, BOB.id);
    assert.equal(bobCopy.version, 1);

    // Move Alice's original Personal -> Shared
    const moveToSharedRes = await callWorker(`/api/team/files/personal/${orig.id}/move`, {
      method: "POST",
      cookie: aliceCookie,
      body: { targetScope: "shared", targetFolder: "team-review" },
    });
    assert.equal(moveToSharedRes.status, 200);
    const { file: movedShared } = await moveToSharedRes.json();
    assert.equal(movedShared.id, orig.id);
    assert.equal(movedShared.scope, "shared");
    assert.equal(movedShared.ownerId, null);
    assert.equal(movedShared.folder, "team-review");
    assert.equal(movedShared.version, 2);

    // Bob can now see and read it in Shared
    assert.equal(
      (await callWorker(`/api/team/files/shared/${orig.id}`, { cookie: bobCookie })).status,
      200,
    );

    // Bob moves it from Shared -> Bob's Personal
    const moveToPersonalRes = await callWorker(`/api/team/files/shared/${orig.id}/move`, {
      method: "POST",
      cookie: bobCookie,
      body: { targetScope: "personal", targetFolder: "private" },
    });
    assert.equal(moveToPersonalRes.status, 200);
    const { file: movedToBob } = await moveToPersonalRes.json();
    assert.equal(movedToBob.scope, "personal");
    assert.equal(movedToBob.ownerId, BOB.id);
    assert.equal(movedToBob.version, 3);

    // Alice can no longer access it in Shared (404) or Bob's Personal (403)
    assert.equal(
      (await callWorker(`/api/team/files/shared/${orig.id}`, { cookie: aliceCookie })).status,
      404,
    );
    assert.equal(
      (await callWorker(`/api/team/files/personal/${orig.id}`, { cookie: aliceCookie })).status,
      403,
    );
  });
});

// ---------------------------------------------------------------------------
// 4. WebSocket Hibernation Live Sync & Viewer Presence
// ---------------------------------------------------------------------------

describe("TeamWorkspaceDO — WebSocket real-time broadcasts and presence", () => {
  const ALICE = { id: "user-alice", email: "alice@org.test", name: "Alice" };
  const BOB = { id: "user-bob", email: "bob@org.test", name: "Bob" };

  it("handles ping/pong, deduplicated presence.open, disconnect cleanup, and scoped mutation broadcasts", async () => {
    const { workspaceDo, authCookieFor, callWorker, connectWs, disconnectWs } = createTestHarness();
    const aliceCookie = await authCookieFor(ALICE);
    const bobCookie = await authCookieFor(BOB);

    const aliceTab1 = await connectWs(ALICE);
    const aliceTab2 = await connectWs(ALICE);
    const bobTab1 = await connectWs(BOB);

    // Initial presence.state sent on connect
    assert.deepEqual(aliceTab1.drainMessages(), [{ type: "presence.state", viewers: {} }]);
    assert.deepEqual(aliceTab2.drainMessages(), [{ type: "presence.state", viewers: {} }]);
    assert.deepEqual(bobTab1.drainMessages(), [{ type: "presence.state", viewers: {} }]);

    // Ping -> Pong
    await workspaceDo.webSocketMessage(aliceTab1, JSON.stringify({ type: "ping" }));
    assert.deepEqual(aliceTab1.drainMessages(), [{ type: "pong" }]);
    assert.deepEqual(bobTab1.drainMessages(), []);

    // Alice creates a PERSONAL file -> broadcast ONLY to Alice's two tabs, NEVER to Bob
    const pRes = await callWorker("/api/team/files", {
      method: "POST",
      cookie: aliceCookie,
      body: { scope: "personal", name: "my_part.cnc", source: "personal-code" },
    });
    const { file: personalFile } = await pRes.json();

    const a1Msgs = aliceTab1.drainMessages();
    const a2Msgs = aliceTab2.drainMessages();
    const b1Msgs = bobTab1.drainMessages();

    assert.equal(a1Msgs.length, 1);
    assert.equal(a1Msgs[0].type, "file.created");
    assert.equal(a1Msgs[0].scope, "personal");
    assert.equal(a1Msgs[0].file.id, personalFile.id);
    assert.equal(a1Msgs[0].source, "personal-code");
    assert.equal(a2Msgs.length, 1);
    assert.equal(a2Msgs[0].file.id, personalFile.id);
    assert.equal(b1Msgs.length, 0);

    // Alice creates a SHARED file -> broadcast to ALL connected org sockets (Alice + Bob)
    const sRes = await callWorker("/api/team/files", {
      method: "POST",
      cookie: aliceCookie,
      body: { scope: "shared", name: "shared_plate.cnc", source: "shared-v1" },
    });
    const { file: sharedFile } = await sRes.json();

    const sharedA1 = aliceTab1.drainMessages();
    const sharedB1 = bobTab1.drainMessages();
    aliceTab2.drainMessages();
    assert.equal(sharedA1[0].type, "file.created");
    assert.equal(sharedA1[0].scope, "shared");
    assert.equal(sharedB1[0].type, "file.created");
    assert.equal(sharedB1[0].file.id, sharedFile.id);
    assert.equal(sharedB1[0].source, "shared-v1");

    // Large source (> 262144 bytes) omits inline `source` in WS broadcast
    const hugeSource = "G01 X10.\n".repeat(35_000);
    assert.ok(Buffer.byteLength(hugeSource, "utf8") > MAX_WS_SOURCE_BYTES);
    await callWorker(`/api/team/files/shared/${sharedFile.id}`, {
      method: "PUT",
      cookie: bobCookie,
      body: { source: hugeSource },
    });
    const largeEvent = aliceTab1.drainMessages()[0];
    aliceTab2.drainMessages();
    bobTab1.drainMessages();
    assert.equal(largeEvent.type, "file.updated");
    assert.equal("source" in largeEvent, false);
    assert.equal(largeEvent.file.version, 2);
    assert.equal(largeEvent.by.id, BOB.id);

    // Presence: Alice opens shared file in BOTH tabs -> deduplicated to 1 Alice entry
    await workspaceDo.webSocketMessage(
      aliceTab1,
      JSON.stringify({ type: "presence.open", scope: "shared", fileId: sharedFile.id }),
    );
    await workspaceDo.webSocketMessage(
      aliceTab2,
      JSON.stringify({ type: "presence.open", scope: "shared", fileId: sharedFile.id }),
    );
    await workspaceDo.webSocketMessage(
      bobTab1,
      JSON.stringify({ type: "presence.open", scope: "shared", fileId: sharedFile.id }),
    );

    const latestPresence = bobTab1.drainMessages().at(-1);
    aliceTab1.drainMessages();
    aliceTab2.drainMessages();
    assert.equal(latestPresence.type, "presence.state");
    assert.equal(latestPresence.viewers[sharedFile.id].length, 2);
    assert.deepEqual(
      latestPresence.viewers[sharedFile.id].map((u) => u.id).sort(),
      [ALICE.id, BOB.id],
    );

    // Bob disconnects -> presence immediately removes Bob and notifies Alice
    await disconnectWs(bobTab1);
    const afterBobLeft = aliceTab1.drainMessages().at(-1);
    aliceTab2.drainMessages();
    assert.equal(afterBobLeft.type, "presence.state");
    assert.deepEqual(
      afterBobLeft.viewers[sharedFile.id].map((u) => u.id),
      [ALICE.id],
    );

    // Move Shared -> Personal clears presence and broadcasts shared delete + personal create
    const bobTab2 = await connectWs(BOB);
    bobTab2.drainMessages();

    await callWorker(`/api/team/files/shared/${sharedFile.id}/move`, {
      method: "POST",
      cookie: aliceCookie,
      body: { targetScope: "personal" },
    });

    const aliceMoveEvents = aliceTab1.drainMessages();
    const bobMoveEvents = bobTab2.drainMessages();
    assert.ok(aliceMoveEvents.some((e) => e.type === "presence.state" && !e.viewers[sharedFile.id]));
    assert.ok(aliceMoveEvents.some((e) => e.type === "file.deleted" && e.scope === "shared" && e.id === sharedFile.id));
    assert.ok(aliceMoveEvents.some((e) => e.type === "file.created" && e.scope === "personal" && e.file.id === sharedFile.id));

    // Bob receives shared file.deleted (and presence update), NEVER Alice's personal file.created
    assert.ok(bobMoveEvents.some((e) => e.type === "file.deleted" && e.scope === "shared" && e.id === sharedFile.id));
    assert.equal(
      bobMoveEvents.some((e) => e.scope === "personal"),
      false,
    );

    // Deleting a shared file removes it, clears presence, and broadcasts file.deleted to all org sockets
    const { file: toDelete } = await (
      await callWorker("/api/team/files", {
        method: "POST",
        cookie: aliceCookie,
        body: { scope: "shared", name: "temp_op.cnc", source: "temp" },
      })
    ).json();
    aliceTab1.drainMessages();
    bobTab2.drainMessages();

    await workspaceDo.webSocketMessage(
      bobTab2,
      JSON.stringify({ type: "presence.open", scope: "shared", fileId: toDelete.id }),
    );
    aliceTab1.drainMessages();
    bobTab2.drainMessages();

    const delRes = await callWorker(`/api/team/files/shared/${toDelete.id}`, {
      method: "DELETE",
      cookie: aliceCookie,
    });
    assert.equal(delRes.status, 200);
    assert.deepEqual(await delRes.json(), { ok: true, id: toDelete.id, scope: "shared" });

    const bobDelMsgs = bobTab2.drainMessages();
    assert.ok(bobDelMsgs.some((e) => e.type === "presence.state" && !e.viewers[toDelete.id]));
    assert.ok(bobDelMsgs.some((e) => e.type === "file.deleted" && e.scope === "shared" && e.id === toDelete.id));

    // Unauthenticated or non-upgrade requests to /api/team/ws are rejected
    assert.equal((await callWorker("/api/team/ws", { headers: { Upgrade: "websocket" } })).status, 401);
    assert.equal((await callWorker("/api/team/ws", { cookie: aliceCookie })).status, 426);
  });
});

// ---------------------------------------------------------------------------
// 5. TeamWorkspaceDO — Shared Tools & Setup Cribs + Live WS Broadcast
// ---------------------------------------------------------------------------

describe("TeamWorkspaceDO — GET/PUT /api/team/cribs & live crib.updated broadcast", () => {
  const ALICE = { id: "oid-alice", email: "alice@example.com", name: "Alice Chen" };
  const BOB = { id: "oid-bob", email: "bob@example.com", name: "Bob Kumar" };

  it("persists Tools & Setup bundles keyed by teamId (defaulting to 'default'), isolates keys, and broadcasts crib.updated over WS", async () => {
    const { authCookieFor, callWorker, connectWs } = createTestHarness();
    const aliceCookie = await authCookieFor(ALICE);
    const bobCookie = await authCookieFor(BOB);

    // Unauthenticated requests are rejected with 401
    assert.equal((await callWorker("/api/team/cribs")).status, 401);
    assert.equal(
      (await callWorker("/api/team/cribs", { method: "PUT", body: { crib: { version: 1 } } })).status,
      401,
    );

    // Initially empty (defaults to teamId = "default")
    const initRes = await callWorker("/api/team/cribs", { cookie: aliceCookie });
    assert.equal(initRes.status, 200);
    const initData = await initRes.json();
    assert.equal(initData.teamId, "default");
    assert.equal(initData.crib, null);
    assert.equal(initData.payload, null);
    assert.equal(initData.updatedBy, null);

    // Reject invalid payloads
    const badRes = await callWorker("/api/team/cribs", {
      method: "PUT",
      cookie: aliceCookie,
      body: { crib: null },
    });
    assert.equal(badRes.status, 400);
    assert.equal((await badRes.json()).error, "invalid_crib");

    // Connect Alice & Bob sockets and drain initial presence
    const aliceWs = await connectWs(ALICE);
    const bobWs = await connectWs(BOB);
    aliceWs.drainMessages();
    bobWs.drainMessages();

    const bundleDefault = {
      version: 1,
      toolCribs: [
        {
          id: "crib_org_mill",
          name: "Org VMC Magazine",
          flavor: "mill_3axis",
          tools: [{ assembly_id: "EM-10", name: "10mm End Mill", tool_number: 3 }],
        },
      ],
      activeToolCribIds: { mill_3axis: "crib_org_mill" },
      setupPresets: {
        material: { family: "steel", grade: "4140", customGrade: "" },
        workholding: { mill: { type: "hard_vise", parallels_height_mm: 30 } },
      },
    };

    // Alice saves default org Tools & Setup
    const putRes = await callWorker("/api/team/cribs", {
      method: "PUT",
      cookie: aliceCookie,
      body: { crib: bundleDefault },
    });
    assert.equal(putRes.status, 200);
    const putData = await putRes.json();
    assert.equal(putData.teamId, "default");
    assert.deepEqual(putData.crib, bundleDefault);
    assert.deepEqual(putData.payload, bundleDefault);
    assert.equal(putData.updatedBy, ALICE.id);
    assert.equal(putData.updatedByName, ALICE.name);
    assert.ok(putData.updatedAt);

    // Bob receives live WS crib.updated event
    const bobMsgs = bobWs.drainMessages();
    const cribEv = bobMsgs.find((m) => m.type === "crib.updated");
    assert.ok(cribEv, "Bob should receive live crib.updated WS event");
    assert.equal(cribEv.teamId, "default");
    assert.deepEqual(cribEv.crib, bundleDefault);
    assert.deepEqual(cribEv.payload, bundleDefault);
    assert.equal(cribEv.updatedBy, ALICE.id);
    assert.equal(cribEv.updatedByName, ALICE.name);
    assert.equal(cribEv.by.id, ALICE.id);

    // Bob reads back persisted Tools & Setup via GET
    const getRes = await callWorker("/api/team/cribs", { cookie: bobCookie });
    assert.equal(getRes.status, 200);
    const getData = await getRes.json();
    assert.deepEqual(getData.crib, bundleDefault);
    assert.equal(getData.updatedByName, ALICE.name);

    // Explicit teamId isolation inside DO storage
    const cellBundle = {
      version: 1,
      toolCribs: [{ id: "crib_cell_b", name: "Lathe Cell B", flavor: "lathe", tools: [] }],
      activeToolCribIds: { lathe: "crib_cell_b" },
      setupPresets: { material: { family: "brass", grade: "C36000", customGrade: "" } },
    };
    const putCellB = await callWorker("/api/team/cribs", {
      method: "PUT",
      cookie: bobCookie,
      body: { teamId: "cell-b", payload: cellBundle },
    });
    assert.equal(putCellB.status, 200);

    const readDefault = await (await callWorker("/api/team/cribs", { cookie: bobCookie })).json();
    const readCellB = await (await callWorker("/api/team/cribs?teamId=cell-b", { cookie: aliceCookie })).json();
    assert.equal(readDefault.crib.setupPresets.material.grade, "4140");
    assert.equal(readCellB.crib.setupPresets.material.grade, "C36000");
    assert.equal(readCellB.updatedByName, BOB.name);
  });
});
