import { describe, it } from "node:test";
import assert from "node:assert/strict";

import {
  COOKIE_OAUTH,
  COOKIE_SESSION,
  base64UrlEncode,
  buildMicrosoftAuthorizeUrl,
  createSessionCookie,
  decodeJwtPayload,
  generatePkcePair,
  hashPassword,
  parseCookies,
  sanitizeReturnTo,
  sha256Base64Url,
  signPayload,
  validateMicrosoftIdTokenClaims,
  verifyPassword,
  verifyPayload,
} from "../src/auth.mjs";
import { sanitizeFileName, sanitizeFolder } from "../src/workspace-do.mjs";
import { createTestHarness as createBaseHarness } from "./harness.mjs";

/** Harness with Microsoft Entra ID configured (this file covers the SSO / cookie / PKCE layer). */
function createTestHarness(overrides = {}) {
  return createBaseHarness({
    MS_TENANT_ID: "11111111-2222-3333-4444-555555555555",
    MS_CLIENT_ID: "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee",
    MS_CLIENT_SECRET: "super-secret-entra-client-secret",
    ...overrides,
  });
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

  it("sanitizes returnTo, folders, and filenames safely (shared protocol rules)", () => {
    assert.equal(sanitizeReturnTo("/studio.html?file=1"), "/studio.html?file=1");
    assert.equal(sanitizeReturnTo("https://evil.example/phish"), "/studio.html");
    assert.equal(sanitizeReturnTo("//evil.example"), "/studio.html");
    assert.equal(sanitizeReturnTo("/\\evil.example"), "/studio.html");

    assert.equal(sanitizeFolder("/mill3///brackets/rev-a/"), "mill3/brackets/rev-a");
    assert.equal(sanitizeFolder("\\lathe\\shafts\\"), "lathe/shafts");
    assert.equal(sanitizeFolder(""), "");
    assert.throws(() => sanitizeFolder("mill3/../secrets"), /Invalid folder path/);

    assert.equal(sanitizeFileName("bracket"), "bracket.cnc");
    assert.equal(sanitizeFileName("bracket.CNC"), "bracket.cnc");
    assert.equal(sanitizeFileName("sub/dir/valve.cnc"), "valve.cnc");
    assert.throws(() => sanitizeFileName(".cnc"), /Filename cannot be empty/);
  });

  it("hashes passwords with salted PBKDF2-SHA256 and verifies in constant time", async () => {
    const h1 = await hashPassword("hunter2-hunter2");
    const h2 = await hashPassword("hunter2-hunter2");
    assert.match(h1, /^pbkdf2:sha256:100000:[0-9a-f]{32}:[0-9a-f]{64}$/);
    assert.notEqual(h1, h2); // random per-user salt
    assert.equal(await verifyPassword("hunter2-hunter2", h1), true);
    assert.equal(await verifyPassword("hunter2-hunter3", h1), false);
    assert.equal(await verifyPassword("hunter2-hunter2", "scrypt:aa:bb"), false);
    assert.equal(await verifyPassword(null, h1), false);
    assert.equal(await verifyPassword("x", "pbkdf2:sha256:100000:zz:zz"), false);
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
      mode: "multi_tenant",
      provider: "microsoft",
      orgName: "Test Precision Works",
      brandName: null,
      brandUrl: null,
      auth: { password: true, microsoft: true, signupEnabled: true },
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
      teams: [],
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

