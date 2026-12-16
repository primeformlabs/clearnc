/**
 * ClearNC Multi-Tenant Cloud & Team Workspace — Cloudflare Worker Entrypoint (v2 / v0.24.5)
 *
 * Responsibilities:
 * - Unauthenticated capability discovery (`GET /api/team/config`, `GET /healthz`)
 * - Public invite link preview (`GET /api/team/invites/:token`)
 * - Email/password auth (`POST /auth/signup`, `POST /auth/login`) backed by `TeamWorkspaceDO`
 * - Microsoft Entra ID Single-Tenant OIDC + PKCE S256 login/callback/logout
 * - Optional local-only Dev Auth (`DEV_AUTH=true`)
 * - HMAC-SHA256 HttpOnly session cookie verification (`clearnc_session`)
 * - Authenticated forwarding of all `/api/team/*` & `/api/team/ws` routes to `TeamWorkspaceDO`
 * - Static ClearNC Studio asset delivery via Workers Static Assets (`env.ASSETS`)
 */

import {
  COOKIE_OAUTH,
  COOKIE_SESSION,
  base64UrlEncode,
  buildClearCookie,
  buildMicrosoftAuthorizeUrl,
  createOAuthStateCookie,
  createSessionCookie,
  decodeJwtPayload,
  exchangeMicrosoftCode,
  generatePkcePair,
  getEffectiveSessionSecret,
  getSessionUser,
  isEmailAllowed,
  isSecureRequest,
  parseCookies,
  randomBase64Url,
  sanitizeReturnTo,
  validateMicrosoftIdTokenClaims,
  verifyPayload,
} from "./auth.mjs";
import { CLIENT_IP_HEADER, INTERNAL_HEADER, TeamWorkspaceDO, USER_HEADER } from "./workspace-do.mjs";

export { TeamWorkspaceDO };

const WORKSPACE_DO_NAME = "org-workspace";
const PLACEHOLDER_GUID = "00000000-0000-0000-0000-000000000000";

function configuredValue(val) {
  if (typeof val !== "string") return "";
  const trimmed = val.trim();
  if (!trimmed || trimmed === PLACEHOLDER_GUID) return "";
  return trimmed;
}

function jsonResponse(data, status = 200, extraHeaders = undefined) {
  const headers = new Headers({
    "Content-Type": "application/json; charset=utf-8",
    "Cache-Control": "no-store",
  });
  if (extraHeaders) {
    for (const [k, v] of new Headers(extraHeaders).entries()) {
      headers.append(k, v);
    }
  }
  return new Response(JSON.stringify(data), { status, headers });
}

function escapeHtml(value) {
  return String(value)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

function htmlErrorResponse(title, detail, status, setCookies = []) {
  const html = `<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>${escapeHtml(title)} — ClearNC Team Workspace</title>
  <style>
    body { margin: 0; font-family: system-ui, -apple-system, sans-serif; background: #0f1216; color: #e6edf3; display: grid; place-items: center; min-height: 100vh; padding: 24px; }
    .card { max-width: 460px; width: 100%; background: #161b22; border: 1px solid #30363d; border-radius: 10px; padding: 24px; box-shadow: 0 12px 32px rgba(0,0,0,0.45); }
    h1 { margin: 0 0 12px; font-size: 18px; color: #f85149; }
    p { margin: 0 0 20px; font-size: 14px; line-height: 1.5; color: #9ea7b3; }
    a { display: inline-block; background: #238636; color: #fff; text-decoration: none; padding: 8px 14px; border-radius: 6px; font-size: 14px; font-weight: 600; }
    a:hover { background: #2ea043; }
  </style>
</head>
<body>
  <div class="card">
    <h1>${escapeHtml(title)}</h1>
    <p>${escapeHtml(detail)}</p>
    <a href="/studio.html">Return to ClearNC Studio</a>
  </div>
</body>
</html>`;

  const headers = new Headers({
    "Content-Type": "text/html; charset=utf-8",
    "Cache-Control": "no-store",
  });
  for (const cookie of setCookies) headers.append("Set-Cookie", cookie);
  return new Response(html, { status, headers });
}

function htmlDevLoginPage(orgName, returnTo, errorMsg = "") {
  const errBlock = errorMsg
    ? `<p style="color:#f85149;margin:0 0 14px;font-size:13px;">${escapeHtml(errorMsg)}</p>`
    : "";
  const html = `<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>Dev Sign-In — ${escapeHtml(orgName)}</title>
  <style>
    body { margin: 0; font-family: system-ui, -apple-system, sans-serif; background: #0f1216; color: #e6edf3; display: grid; place-items: center; min-height: 100vh; padding: 24px; }
    .card { max-width: 400px; width: 100%; background: #161b22; border: 1px solid #30363d; border-radius: 10px; padding: 24px; }
    h1 { margin: 0 0 6px; font-size: 18px; }
    .sub { margin: 0 0 18px; font-size: 13px; color: #9ea7b3; }
    label { display: block; font-size: 12px; color: #9ea7b3; margin-bottom: 4px; }
    input { width: 100%; box-sizing: border-box; padding: 8px 10px; margin-bottom: 14px; border-radius: 6px; border: 1px solid #30363d; background: #0d1117; color: #e6edf3; font-size: 14px; }
    button { width: 100%; padding: 9px 14px; border: 0; border-radius: 6px; background: #1f6feb; color: #fff; font-size: 14px; font-weight: 600; cursor: pointer; }
    button:hover { background: #388bfd; }
  </style>
</head>
<body>
  <div class="card">
    <h1>${escapeHtml(orgName)} (Dev Sign-In)</h1>
    <p class="sub">Local development authentication mode (<code>DEV_AUTH=true</code>).</p>
    ${errBlock}
    <form method="POST" action="/auth/dev-login">
      <input type="hidden" name="returnTo" value="${escapeHtml(returnTo)}" />
      <label for="email">Work Email</label>
      <input id="email" name="email" type="email" required placeholder="engineer@example.com" autofocus />
      <label for="name">Display Name (optional)</label>
      <input id="name" name="name" type="text" placeholder="Jane Engineer" />
      <button type="submit">Sign In Locally</button>
    </form>
  </div>
</body>
</html>`;
  return new Response(html, {
    status: 200,
    headers: { "Content-Type": "text/html; charset=utf-8", "Cache-Control": "no-store" },
  });
}

function prefersJson(request) {
  const accept = (request.headers.get("accept") || "").toLowerCase();
  const contentType = (request.headers.get("content-type") || "").toLowerCase();
  return accept.includes("application/json") || contentType.includes("application/json");
}

function getClientIp(request) {
  const cf = request.headers.get("cf-connecting-ip");
  if (cf && cf.trim()) return cf.trim();
  const xff = request.headers.get("x-forwarded-for");
  if (xff && xff.trim()) return xff.split(",")[0].trim();
  return "unknown";
}

function getWorkspaceStub(env) {
  if (!env.TEAM_WORKSPACE) return null;
  const doId = env.TEAM_WORKSPACE.idFromName(WORKSPACE_DO_NAME);
  return env.TEAM_WORKSPACE.get(doId);
}

/**
 * Call an internal DO route (Worker-authenticated via `INTERNAL_HEADER`).
 */
async function callInternalDo(request, env, internalPath, bodyObj) {
  const stub = getWorkspaceStub(env);
  if (!stub) return jsonResponse({ error: "workspace_binding_missing" }, 500);
  const origin = new URL(request.url).origin;
  const headers = new Headers({
    "Content-Type": "application/json; charset=utf-8",
    [INTERNAL_HEADER]: "1",
    [CLIENT_IP_HEADER]: getClientIp(request),
  });
  return stub.fetch(
    new Request(`${origin}${internalPath}`, {
      method: "POST",
      headers,
      body: JSON.stringify(bodyObj),
    }),
  );
}

/**
 * Forward a request to `TeamWorkspaceDO`, stripping internal/spoofable headers and attaching
 * `USER_HEADER` iff `user` was verified by `getSessionUser`.
 */
async function forwardToWorkspaceDO(request, env, user) {
  const stub = getWorkspaceStub(env);
  if (!stub) return jsonResponse({ error: "workspace_binding_missing" }, 500);

  const headers = new Headers(request.headers);
  headers.delete(INTERNAL_HEADER);
  headers.delete(USER_HEADER);
  if (user) {
    headers.set(USER_HEADER, base64UrlEncode(JSON.stringify(user)));
  }

  return stub.fetch(new Request(request, { headers }));
}

async function handlePasswordAuth(request, env, internalPath) {
  const secret = getEffectiveSessionSecret(env);
  if (!secret) return jsonResponse({ error: "SESSION_SECRET is not configured" }, 500);

  const stub = getWorkspaceStub(env);
  if (!stub) return jsonResponse({ error: "workspace_binding_missing" }, 500);

  const origin = new URL(request.url).origin;
  const headers = new Headers({
    "Content-Type": request.headers.get("content-type") || "application/json; charset=utf-8",
    [INTERNAL_HEADER]: "1",
    [CLIENT_IP_HEADER]: getClientIp(request),
  });
  const rawBody = await request.text();
  const doRes = await stub.fetch(
    new Request(`${origin}${internalPath}`, { method: "POST", headers, body: rawBody }),
  );
  const payload = await doRes.json().catch(() => ({ error: "internal_error" }));
  if (!doRes.ok || !payload?.user) {
    const outHeaders = {};
    const retryAfter = doRes.headers.get("Retry-After");
    if (retryAfter) outHeaders["Retry-After"] = retryAfter;
    return jsonResponse(payload, doRes.status, outHeaders);
  }

  const secure = isSecureRequest(request);
  const sessionCookie = await createSessionCookie(payload.user, secret, secure);
  return jsonResponse(payload, doRes.status, { "Set-Cookie": sessionCookie });
}

async function completeDevSignIn(request, env, input) {
  const email = typeof input.email === "string" ? input.email.trim().toLowerCase() : "";
  const returnTo = sanitizeReturnTo(input.returnTo);
  const orgName = env.ORG_NAME || "ClearNC Cloud";

  if (!email || !email.includes("@")) {
    if (prefersJson(request)) {
      return jsonResponse({ error: "invalid_email", message: "A valid email address is required." }, 400);
    }
    return htmlDevLoginPage(orgName, returnTo, "Please enter a valid email address.");
  }

  if (!isEmailAllowed(email, env.ALLOWED_EMAIL_DOMAINS)) {
    if (prefersJson(request)) {
      return jsonResponse({ error: "email_domain_not_allowed", message: "Email domain is not allowed." }, 403);
    }
    return htmlErrorResponse("Access Denied", "Your email domain is not permitted to access this workspace.", 403);
  }

  const name = typeof input.name === "string" && input.name.trim() ? input.name.trim() : email.split("@")[0];
  let user = { id: `dev:${email}`, email, name };
  let teams = [];
  if (env.TEAM_WORKSPACE) {
    const ensuredRes = await callInternalDo(request, env, "/internal/users/ensure", { ...user, provider: "dev" });
    if (ensuredRes.ok) {
      const ensured = await ensuredRes.json().catch(() => null);
      if (ensured?.user) user = ensured.user;
      if (Array.isArray(ensured?.teams)) teams = ensured.teams;
    }
  }

  const secret = getEffectiveSessionSecret(env);
  if (!secret) return jsonResponse({ error: "misconfigured_session_secret" }, 500);

  const secure = isSecureRequest(request);
  const sessionCookie = await createSessionCookie(user, secret, secure);

  if (prefersJson(request)) {
    return jsonResponse({ ok: true, user, teams }, 200, { "Set-Cookie": sessionCookie });
  }

  const headers = new Headers({ Location: returnTo, "Cache-Control": "no-store" });
  headers.append("Set-Cookie", sessionCookie);
  return new Response(null, { status: 302, headers });
}

async function handleAuthLogin(request, env, url) {
  const returnTo = sanitizeReturnTo(url.searchParams.get("returnTo"));
  const devAuth = env.DEV_AUTH === "true";

  const tenantId = configuredValue(env.MS_TENANT_ID);
  const clientId = configuredValue(env.MS_CLIENT_ID);
  const clientSecret = configuredValue(env.MS_CLIENT_SECRET);
  const sessionSecret = getEffectiveSessionSecret(env);

  if (devAuth) {
    const emailParam = url.searchParams.get("email");
    if (emailParam && emailParam.trim()) {
      return completeDevSignIn(request, env, {
        email: emailParam,
        name: url.searchParams.get("name") || undefined,
        returnTo,
      });
    }
    if (!tenantId || !clientId || !clientSecret) {
      return new Response(null, {
        status: 302,
        headers: {
          Location: `/auth/dev-login?returnTo=${encodeURIComponent(returnTo)}`,
          "Cache-Control": "no-store",
        },
      });
    }
  }

  if (!tenantId || !clientId || !clientSecret) {
    return htmlErrorResponse(
      "Microsoft SSO Is Not Configured",
      "Use Email & Password sign-in in Studio, or configure MS_TENANT_ID, MS_CLIENT_ID, MS_CLIENT_SECRET, and SESSION_SECRET.",
      503,
    );
  }
  if (!sessionSecret) {
    return jsonResponse({ error: "SESSION_SECRET is not configured" }, 500);
  }

  const state = randomBase64Url(32);
  const { codeVerifier, codeChallenge } = await generatePkcePair();
  const redirectUri = `${url.origin}/auth/callback`;
  const authorizeUrl = buildMicrosoftAuthorizeUrl({
    tenantId,
    clientId,
    redirectUri,
    state,
    codeChallenge,
  });

  const secure = isSecureRequest(request);
  const oauthCookie = await createOAuthStateCookie({ state, codeVerifier, returnTo }, sessionSecret, secure);

  const headers = new Headers({ Location: authorizeUrl, "Cache-Control": "no-store" });
  headers.append("Set-Cookie", oauthCookie);
  return new Response(null, { status: 302, headers });
}

async function handleDevLogin(request, env, url) {
  if (env.DEV_AUTH !== "true") return jsonResponse({ error: "not_found" }, 404);
  const orgName = env.ORG_NAME || "ClearNC Cloud";

  if (request.method === "GET") {
    const returnTo = sanitizeReturnTo(url.searchParams.get("returnTo"));
    return htmlDevLoginPage(orgName, returnTo);
  }

  if (request.method === "POST") {
    const contentType = (request.headers.get("content-type") || "").toLowerCase();
    let payload = {};
    if (contentType.includes("application/json")) {
      try {
        payload = await request.json();
      } catch {
        return jsonResponse({ error: "invalid_json" }, 400);
      }
    } else {
      const formData = await request.formData();
      payload = {
        email: String(formData.get("email") || ""),
        name: String(formData.get("name") || ""),
        returnTo: String(formData.get("returnTo") || "/studio.html"),
      };
    }
    return completeDevSignIn(request, env, payload);
  }

  return jsonResponse({ error: "method_not_allowed" }, 405);
}

async function handleAuthCallback(request, env, url) {
  const secure = isSecureRequest(request);
  const clearOAuth = buildClearCookie(COOKIE_OAUTH, secure);

  const oauthError = url.searchParams.get("error");
  if (oauthError) {
    const desc = url.searchParams.get("error_description") || oauthError;
    return htmlErrorResponse("Microsoft Sign-In Declined", desc, 403, [clearOAuth]);
  }

  const code = url.searchParams.get("code") || "";
  const state = url.searchParams.get("state") || "";
  if (!code || !state) {
    return htmlErrorResponse("Invalid Sign-In Callback", "Missing authorization code or state parameter.", 400, [
      clearOAuth,
    ]);
  }

  const sessionSecret = getEffectiveSessionSecret(env);
  const tenantId = typeof env.MS_TENANT_ID === "string" ? env.MS_TENANT_ID.trim() : "";
  const clientId = typeof env.MS_CLIENT_ID === "string" ? env.MS_CLIENT_ID.trim() : "";
  const clientSecret = typeof env.MS_CLIENT_SECRET === "string" ? env.MS_CLIENT_SECRET.trim() : "";

  if (!sessionSecret || !tenantId || !clientId || !clientSecret) {
    return htmlErrorResponse("Authentication Not Configured", "Server OIDC credentials are incomplete.", 500, [
      clearOAuth,
    ]);
  }

  const cookies = parseCookies(request.headers.get("cookie"));
  const oauthPayload = await verifyPayload(cookies[COOKIE_OAUTH], sessionSecret);
  if (
    !oauthPayload ||
    typeof oauthPayload.state !== "string" ||
    oauthPayload.state !== state ||
    typeof oauthPayload.codeVerifier !== "string"
  ) {
    return htmlErrorResponse(
      "Sign-In Session Expired",
      "OAuth state verification failed or expired. Please try signing in again.",
      400,
      [clearOAuth],
    );
  }

  const redirectUri = `${url.origin}/auth/callback`;
  const tokenResult = await exchangeMicrosoftCode({
    tenantId,
    clientId,
    clientSecret,
    code,
    codeVerifier: oauthPayload.codeVerifier,
    redirectUri,
    fetchImpl: typeof env.__fetch === "function" ? env.__fetch : fetch,
  });

  if (!tokenResult.ok) {
    return htmlErrorResponse(
      "Microsoft Sign-In Failed",
      "Could not exchange authorization code with Microsoft Entra ID.",
      tokenResult.status,
      [clearOAuth],
    );
  }

  const claims = decodeJwtPayload(tokenResult.idToken);
  const validation = validateMicrosoftIdTokenClaims(claims, {
    tenantId,
    clientId,
    allowedEmailDomains: env.ALLOWED_EMAIL_DOMAINS,
  });

  if (!validation.ok) {
    return htmlErrorResponse("Access Denied", validation.message, validation.status, [clearOAuth]);
  }

  let sessionUser = validation.user;
  if (env.TEAM_WORKSPACE) {
    const ensuredRes = await callInternalDo(request, env, "/internal/users/ensure", {
      ...sessionUser,
      provider: "microsoft",
    });
    if (ensuredRes.ok) {
      const ensured = await ensuredRes.json().catch(() => null);
      if (ensured?.user) sessionUser = ensured.user;
    }
  }

  const sessionCookie = await createSessionCookie(sessionUser, sessionSecret, secure);
  const returnTo = sanitizeReturnTo(oauthPayload.returnTo);

  const headers = new Headers({ Location: returnTo, "Cache-Control": "no-store" });
  headers.append("Set-Cookie", sessionCookie);
  headers.append("Set-Cookie", clearOAuth);
  return new Response(null, { status: 302, headers });
}

function handleAuthLogout(request) {
  const secure = isSecureRequest(request);
  const clearSession = buildClearCookie(COOKIE_SESSION, secure);
  const clearOAuth = buildClearCookie(COOKIE_OAUTH, secure);

  const headers = new Headers({ "Cache-Control": "no-store" });
  headers.append("Set-Cookie", clearSession);
  headers.append("Set-Cookie", clearOAuth);

  if (request.method === "POST" || prefersJson(request)) {
    headers.set("Content-Type", "application/json; charset=utf-8");
    return new Response(JSON.stringify({ ok: true }), { status: 200, headers });
  }

  headers.set("Location", "/studio.html");
  return new Response(null, { status: 302, headers });
}

export default {
  /**
   * @param {Request} request
   * @param {Record<string, any>} env
   * @param {any} _ctx
   * @returns {Promise<Response>}
   */
  async fetch(request, env, _ctx) {
    const url = new URL(request.url);
    const pathname = url.pathname;
    const method = request.method.toUpperCase();

    const allowPassword = env.ALLOW_PASSWORD_AUTH !== "false";
    const allowSignup = env.ALLOW_SIGNUP !== "false";
    const msTenantId = configuredValue(env.MS_TENANT_ID);
    const msClientId = configuredValue(env.MS_CLIENT_ID);
    const msClientSecret = configuredValue(env.MS_CLIENT_SECRET);
    const hasMs = Boolean(msTenantId && msClientId && msClientSecret);

    const orgName = (env.ORG_NAME || "ClearNC Cloud").trim();
    const brandName = (env.BRAND_NAME || "").trim() || null;
    const brandUrl = (env.BRAND_URL || "").trim() || null;

    if (pathname === "/healthz" && method === "GET") {
      return jsonResponse({ ok: true, service: "clearnc-cloud-cf", mode: "multi_tenant" });
    }

    // 1. Public capability discovery
    if (pathname === "/api/team/config") {
      if (method !== "GET") return jsonResponse({ error: "method_not_allowed" }, 405);
      return jsonResponse({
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
        devAuth: env.DEV_AUTH === "true",
      });
    }

    // 1b. Public invite preview (unauthenticated)
    if (/^\/api\/team\/invites\/[^/]+$/.test(pathname) && method === "GET") {
      return forwardToWorkspaceDO(request, env, null);
    }

    // 2. Authentication routes
    if (pathname === "/auth/signup" && method === "POST") {
      return handlePasswordAuth(request, env, "/internal/auth/signup");
    }

    if (pathname === "/auth/login" && method === "POST") {
      return handlePasswordAuth(request, env, "/internal/auth/login");
    }

    if (pathname === "/auth/login") {
      if (method !== "GET") return jsonResponse({ error: "method_not_allowed" }, 405);
      return handleAuthLogin(request, env, url);
    }

    if (pathname === "/auth/dev-login") {
      return handleDevLogin(request, env, url);
    }

    if (pathname === "/auth/callback") {
      if (method !== "GET") return jsonResponse({ error: "method_not_allowed" }, 405);
      return handleAuthCallback(request, env, url);
    }

    if (pathname === "/auth/logout") {
      if (method !== "POST" && method !== "GET") return jsonResponse({ error: "method_not_allowed" }, 405);
      return handleAuthLogout(request);
    }

    // 3. Authenticated Team Workspace API + WebSocket live sync -> TeamWorkspaceDO
    if (pathname.startsWith("/api/team/")) {
      const user = await getSessionUser(request, env);
      if (!user) return jsonResponse({ error: "unauthorized" }, 401);

      if (pathname === "/api/team/ws") {
        if (method !== "GET") return jsonResponse({ error: "method_not_allowed" }, 405);
        const upgrade = request.headers.get("upgrade") || "";
        if (upgrade.toLowerCase() !== "websocket") return jsonResponse({ error: "upgrade_required" }, 426);
      }

      return forwardToWorkspaceDO(request, env, user);
    }

    // 4. ClearNC Studio static assets
    if (env.ASSETS && typeof env.ASSETS.fetch === "function") {
      const assetRes = await env.ASSETS.fetch(request);
      if ((method === "GET" || method === "HEAD") && assetRes.status === 200) {
        const baseName = pathname.split("/").pop()?.toLowerCase() || "";
        const hasVersionQuery = Boolean(url.searchParams.get("v"));
        const isNoCacheEntrypoint =
          baseName === "" ||
          baseName.endsWith(".html") ||
          baseName === "sw.js" ||
          baseName === "manifest.webmanifest" ||
          (baseName === "examples.json" && !hasVersionQuery);
        const cacheControl = isNoCacheEntrypoint
          ? "private, no-cache, must-revalidate"
          : hasVersionQuery
            ? "public, max-age=31536000, immutable"
            : "public, max-age=300";
        const headers = new Headers(assetRes.headers);
        headers.set("Cache-Control", cacheControl);
        headers.set("X-Robots-Tag", "noindex, nofollow");
        return new Response(assetRes.body, {
          status: assetRes.status,
          statusText: assetRes.statusText,
          headers,
        });
      }
      return assetRes;
    }

    return new Response("Not Found", { status: 404 });
  },
};
