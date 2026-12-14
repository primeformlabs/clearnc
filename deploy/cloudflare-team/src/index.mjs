/**
 * ClearNC Team Workspace — Cloudflare Worker Entrypoint
 *
 * Responsibilities:
 * - Unauthenticated capability discovery (`GET /api/team/config`)
 * - Microsoft Entra ID Single-Tenant OIDC + PKCE S256 login/callback/logout
 * - Optional local-only Dev Auth (`DEV_AUTH=true`)
 * - HMAC-SHA256 HttpOnly session cookie verification (`clearnc_session`)
 * - Authenticated forwarding of `/api/team/files*` & `/api/team/ws` to `TeamWorkspaceDO`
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
import { TeamWorkspaceDO, USER_HEADER } from "./workspace-do.mjs";

export { TeamWorkspaceDO };

const WORKSPACE_DO_NAME = "org-workspace";
const PLACEHOLDER_GUID = "00000000-0000-0000-0000-000000000000";

/**
 * Return trimmed string value if configured and not an example placeholder GUID.
 * @param {unknown} val
 */
function configuredValue(val) {
  if (typeof val !== "string") return "";
  const trimmed = val.trim();
  if (!trimmed || trimmed === PLACEHOLDER_GUID) return "";
  return trimmed;
}

/**
 * @param {unknown} data
 * @param {number} [status=200]
 * @param {HeadersInit} [extraHeaders]
 */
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

/**
 * Escape HTML special characters to prevent reflected XSS in auth pages.
 * @param {string} value
 */
function escapeHtml(value) {
  return String(value)
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;")
    .replace(/'/g, "&#39;");
}

/**
 * Render a clean, dark-themed auth error page matching ClearNC Studio's aesthetic.
 * @param {string} title
 * @param {string} detail
 * @param {number} status
 * @param {string[]} [setCookies]
 */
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
  for (const cookie of setCookies) {
    headers.append("Set-Cookie", cookie);
  }
  return new Response(html, { status, headers });
}

/**
 * Render the local-only Dev Sign-In HTML form (served ONLY when `DEV_AUTH=true`).
 * @param {string} orgName
 * @param {string} returnTo
 * @param {string} [errorMsg]
 */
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
    headers: {
      "Content-Type": "text/html; charset=utf-8",
      "Cache-Control": "no-store",
    },
  });
}

/**
 * Determine whether a request prefers a JSON response over an HTML redirect.
 * @param {Request} request
 */
function prefersJson(request) {
  const accept = (request.headers.get("accept") || "").toLowerCase();
  const contentType = (request.headers.get("content-type") || "").toLowerCase();
  return accept.includes("application/json") || contentType.includes("application/json");
}

/**
 * Complete local dev sign-in (ONLY called when `env.DEV_AUTH === "true"`).
 * @param {Request} request
 * @param {Record<string, any>} env
 * @param {{ email: string, name?: string, returnTo?: string }} input
 */
async function completeDevSignIn(request, env, input) {
  const email = typeof input.email === "string" ? input.email.trim().toLowerCase() : "";
  const returnTo = sanitizeReturnTo(input.returnTo);
  const orgName = env.ORG_NAME || "Team Workspace";

  if (!email || !email.includes("@")) {
    if (prefersJson(request)) {
      return jsonResponse({ error: "invalid_email", message: "A valid email address is required." }, 400);
    }
    return htmlDevLoginPage(orgName, returnTo, "Please enter a valid email address.");
  }

  if (!isEmailAllowed(email, env.ALLOWED_EMAIL_DOMAINS)) {
    if (prefersJson(request)) {
      return jsonResponse(
        { error: "email_domain_not_allowed", message: "Email domain is not allowed." },
        403,
      );
    }
    return htmlErrorResponse(
      "Access Denied",
      "Your email domain is not permitted to access this workspace.",
      403,
    );
  }

  const name =
    typeof input.name === "string" && input.name.trim()
      ? input.name.trim()
      : email.split("@")[0];
  const user = {
    id: `dev:${email}`,
    email,
    name,
  };

  const secret = getEffectiveSessionSecret(env);
  if (!secret) {
    return jsonResponse({ error: "misconfigured_session_secret" }, 500);
  }

  const secure = isSecureRequest(request);
  const sessionCookie = await createSessionCookie(user, secret, secure);

  if (prefersJson(request)) {
    return jsonResponse({ ok: true, user }, 200, { "Set-Cookie": sessionCookie });
  }

  const headers = new Headers({
    Location: returnTo,
    "Cache-Control": "no-store",
  });
  headers.append("Set-Cookie", sessionCookie);
  return new Response(null, { status: 302, headers });
}

/**
 * Handle `GET /auth/login`.
 * @param {Request} request
 * @param {Record<string, any>} env
 * @param {URL} url
 */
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

  if (!tenantId || !clientId || !clientSecret || !sessionSecret) {
    return htmlErrorResponse(
      "Authentication Not Configured",
      "Microsoft Entra ID environment variables (MS_TENANT_ID, MS_CLIENT_ID, MS_CLIENT_SECRET, SESSION_SECRET) must be configured before signing in.",
      500,
    );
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
  const oauthCookie = await createOAuthStateCookie(
    { state, codeVerifier, returnTo },
    sessionSecret,
    secure,
  );

  const headers = new Headers({
    Location: authorizeUrl,
    "Cache-Control": "no-store",
  });
  headers.append("Set-Cookie", oauthCookie);
  return new Response(null, { status: 302, headers });
}

/**
 * Handle `GET /auth/dev-login` and `POST /auth/dev-login` (only when `DEV_AUTH=true`).
 * @param {Request} request
 * @param {Record<string, any>} env
 * @param {URL} url
 */
async function handleDevLogin(request, env, url) {
  if (env.DEV_AUTH !== "true") {
    return jsonResponse({ error: "not_found" }, 404);
  }
  const orgName = env.ORG_NAME || "Team Workspace";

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

/**
 * Handle `GET /auth/callback` for Microsoft Entra ID Single-Tenant OIDC.
 * @param {Request} request
 * @param {Record<string, any>} env
 * @param {URL} url
 */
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
    return htmlErrorResponse(
      "Invalid Sign-In Callback",
      "Missing authorization code or state parameter.",
      400,
      [clearOAuth],
    );
  }

  const sessionSecret = getEffectiveSessionSecret(env);
  const tenantId = typeof env.MS_TENANT_ID === "string" ? env.MS_TENANT_ID.trim() : "";
  const clientId = typeof env.MS_CLIENT_ID === "string" ? env.MS_CLIENT_ID.trim() : "";
  const clientSecret = typeof env.MS_CLIENT_SECRET === "string" ? env.MS_CLIENT_SECRET.trim() : "";

  if (!sessionSecret || !tenantId || !clientId || !clientSecret) {
    return htmlErrorResponse(
      "Authentication Not Configured",
      "Server OIDC credentials are incomplete.",
      500,
      [clearOAuth],
    );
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

  const sessionCookie = await createSessionCookie(validation.user, sessionSecret, secure);
  const returnTo = sanitizeReturnTo(oauthPayload.returnTo);

  const headers = new Headers({
    Location: returnTo,
    "Cache-Control": "no-store",
  });
  headers.append("Set-Cookie", sessionCookie);
  headers.append("Set-Cookie", clearOAuth);
  return new Response(null, { status: 302, headers });
}

/**
 * Handle `POST /auth/logout` and `GET /auth/logout`.
 * @param {Request} request
 */
function handleAuthLogout(request) {
  const secure = isSecureRequest(request);
  const clearSession = buildClearCookie(COOKIE_SESSION, secure);
  const clearOAuth = buildClearCookie(COOKIE_OAUTH, secure);

  const headers = new Headers({
    "Cache-Control": "no-store",
  });
  headers.append("Set-Cookie", clearSession);
  headers.append("Set-Cookie", clearOAuth);

  if (request.method === "POST" || prefersJson(request)) {
    headers.set("Content-Type", "application/json; charset=utf-8");
    return new Response(JSON.stringify({ ok: true }), { status: 200, headers });
  }

  headers.set("Location", "/studio.html");
  return new Response(null, { status: 302, headers });
}

/**
 * Forward an authenticated request to the singleton `TeamWorkspaceDO`.
 * @param {Request} request
 * @param {Record<string, any>} env
 * @param {{ id: string, email: string, name: string }} user
 */
async function forwardToWorkspaceDO(request, env, user) {
  if (!env.TEAM_WORKSPACE) {
    return jsonResponse({ error: "workspace_binding_missing" }, 500);
  }
  const doId = env.TEAM_WORKSPACE.idFromName(WORKSPACE_DO_NAME);
  const stub = env.TEAM_WORKSPACE.get(doId);

  const headers = new Headers(request.headers);
  // Always overwrite internal user header after Worker-side HMAC cookie verification
  headers.set(USER_HEADER, base64UrlEncode(JSON.stringify(user)));

  const forwarded = new Request(request, { headers });
  return stub.fetch(forwarded);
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

    // 1. Public Team Workspace capability discovery
    if (pathname === "/api/team/config") {
      if (method !== "GET") {
        return jsonResponse({ error: "method_not_allowed" }, 405);
      }
      return jsonResponse({
        enabled: true,
        provider: "microsoft",
        orgName: env.ORG_NAME || "Team Workspace",
        loginUrl: "/auth/login",
        logoutUrl: "/auth/logout",
        devAuth: env.DEV_AUTH === "true",
      });
    }

    // 2. Authentication routes
    if (pathname === "/auth/login") {
      if (method !== "GET") {
        return jsonResponse({ error: "method_not_allowed" }, 405);
      }
      return handleAuthLogin(request, env, url);
    }

    if (pathname === "/auth/dev-login") {
      return handleDevLogin(request, env, url);
    }

    if (pathname === "/auth/callback") {
      if (method !== "GET") {
        return jsonResponse({ error: "method_not_allowed" }, 405);
      }
      return handleAuthCallback(request, env, url);
    }

    if (pathname === "/auth/logout") {
      if (method !== "POST" && method !== "GET") {
        return jsonResponse({ error: "method_not_allowed" }, 405);
      }
      return handleAuthLogout(request);
    }

    // 3. Authenticated session introspection
    if (pathname === "/api/team/me") {
      if (method !== "GET") {
        return jsonResponse({ error: "method_not_allowed" }, 405);
      }
      const user = await getSessionUser(request, env);
      if (!user) {
        return jsonResponse({ error: "unauthorized" }, 401);
      }
      return jsonResponse({
        user,
        orgName: env.ORG_NAME || "Team Workspace",
      });
    }

    // 4. Authenticated Files, Cribs & WebSocket live sync -> TeamWorkspaceDO
    if (
      pathname === "/api/team/ws" ||
      pathname === "/api/team/cribs" ||
      pathname === "/api/team/files" ||
      pathname.startsWith("/api/team/files/")
    ) {
      const user = await getSessionUser(request, env);
      if (!user) {
        return jsonResponse({ error: "unauthorized" }, 401);
      }
      if (pathname === "/api/team/ws") {
        const upgrade = request.headers.get("upgrade") || "";
        if (upgrade.toLowerCase() !== "websocket") {
          return jsonResponse({ error: "upgrade_required" }, 426);
        }
      }
      return forwardToWorkspaceDO(request, env, user);
    }

    // 5. ClearNC Studio static assets (index.html, studio.html, clearnc.wasm, etc.)
    if (env.ASSETS && typeof env.ASSETS.fetch === "function") {
      return env.ASSETS.fetch(request);
    }

    return new Response("Not Found", { status: 404 });
  },
};
