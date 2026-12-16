/**
 * Pure Web Crypto authentication, cookie signing, PKCE S256, and
 * Microsoft Entra ID Single-Tenant OIDC helpers.
 *
 * Zero external dependencies — runs identically on Cloudflare Workers and Node.js.
 */

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder();

export const COOKIE_SESSION = "clearnc_session";
export const COOKIE_OAUTH = "clearnc_oauth";
export const SESSION_TTL_SECONDS = 7 * 24 * 60 * 60; // 7 days
export const OAUTH_TTL_SECONDS = 10 * 60; // 10 minutes
const DEV_FALLBACK_SESSION_SECRET = "clearnc-dev-only-insecure-session-secret";
const CLOCK_SKEW_SECONDS = 60;

/**
 * Encode bytes or a UTF-8 string to URL-safe Base64 (no padding).
 * @param {Uint8Array | ArrayBuffer | string} input
 * @returns {string}
 */
export function base64UrlEncode(input) {
  const bytes =
    typeof input === "string"
      ? textEncoder.encode(input)
      : input instanceof Uint8Array
        ? input
        : new Uint8Array(input);

  let binary = "";
  const chunkSize = 0x8000;
  for (let i = 0; i < bytes.length; i += chunkSize) {
    const chunk = bytes.subarray(i, i + chunkSize);
    binary += String.fromCharCode(...chunk);
  }
  return btoa(binary).replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, "");
}

/**
 * Decode URL-safe Base64 string to Uint8Array.
 * Returns null if the input contains invalid characters or invalid length.
 * @param {string} str
 * @returns {Uint8Array | null}
 */
export function base64UrlDecode(str) {
  if (typeof str !== "string" || str.length === 0) return null;
  if (!/^[A-Za-z0-9_-]+$/.test(str)) return null;
  const mod = str.length % 4;
  if (mod === 1) return null;
  const padded = str.replace(/-/g, "+").replace(/_/g, "/") + "=".repeat((4 - mod) % 4);
  try {
    const binary = atob(padded);
    const bytes = new Uint8Array(binary.length);
    for (let i = 0; i < binary.length; i++) {
      bytes[i] = binary.charCodeAt(i);
    }
    return bytes;
  } catch {
    return null;
  }
}

/**
 * Decode URL-safe Base64 string directly to UTF-8 text.
 * @param {string} str
 * @returns {string | null}
 */
export function base64UrlDecodeToString(str) {
  const bytes = base64UrlDecode(str);
  if (!bytes) return null;
  try {
    return textDecoder.decode(bytes);
  } catch {
    return null;
  }
}

/**
 * Generate cryptographically strong random bytes encoded as base64url.
 * @param {number} [byteLength=32]
 * @returns {string}
 */
export function randomBase64Url(byteLength = 32) {
  const bytes = new Uint8Array(byteLength);
  crypto.getRandomValues(bytes);
  return base64UrlEncode(bytes);
}

/**
 * Compute SHA-256 digest of a UTF-8 string and return base64url.
 * @param {string} input
 * @returns {Promise<string>}
 */
export async function sha256Base64Url(input) {
  const digest = await crypto.subtle.digest("SHA-256", textEncoder.encode(input));
  return base64UrlEncode(new Uint8Array(digest));
}

/**
 * Generate a PKCE S256 verifier + challenge pair (RFC 7636).
 * @returns {Promise<{ codeVerifier: string, codeChallenge: string, method: "S256" }>}
 */
export async function generatePkcePair() {
  const codeVerifier = randomBase64Url(32); // 43 chars in [A-Za-z0-9_-]
  const codeChallenge = await sha256Base64Url(codeVerifier);
  return { codeVerifier, codeChallenge, method: "S256" };
}

/**
 * Import an HMAC-SHA256 Web Crypto key from a UTF-8 secret string.
 * @param {string} secret
 * @returns {Promise<CryptoKey>}
 */
async function importHmacKey(secret) {
  if (typeof secret !== "string" || secret.length === 0) {
    throw new Error("HMAC secret must be a non-empty string");
  }
  return crypto.subtle.importKey(
    "raw",
    textEncoder.encode(secret),
    { name: "HMAC", hash: "SHA-256" },
    false,
    ["sign", "verify"],
  );
}

/**
 * Sign a JSON-serializable payload with HMAC-SHA256 and an expiry timestamp.
 * Format: `<base64url(json)>.<base64url(hmac)>`
 * @param {Record<string, unknown>} payload
 * @param {string} secret
 * @param {number} ttlSeconds
 * @param {number} [nowMs=Date.now()]
 * @returns {Promise<string>}
 */
export async function signPayload(payload, secret, ttlSeconds, nowMs = Date.now()) {
  const nowSec = Math.floor(nowMs / 1000);
  const envelope = {
    ...payload,
    iat: nowSec,
    exp: nowSec + ttlSeconds,
  };
  const bodyB64 = base64UrlEncode(JSON.stringify(envelope));
  const key = await importHmacKey(secret);
  const sigBuf = await crypto.subtle.sign("HMAC", key, textEncoder.encode(bodyB64));
  const sigB64 = base64UrlEncode(new Uint8Array(sigBuf));
  return `${bodyB64}.${sigB64}`;
}

/**
 * Verify an HMAC-SHA256 signed token using constant-time Web Crypto verification
 * and enforce its `exp` claim.
 * @param {string | null | undefined} token
 * @param {string | null | undefined} secret
 * @param {number} [nowMs=Date.now()]
 * @returns {Promise<Record<string, any> | null>}
 */
export async function verifyPayload(token, secret, nowMs = Date.now()) {
  if (typeof token !== "string" || typeof secret !== "string" || secret.length === 0) {
    return null;
  }
  const parts = token.split(".");
  if (parts.length !== 2 || !parts[0] || !parts[1]) {
    return null;
  }
  const [bodyB64, sigB64] = parts;
  const sigBytes = base64UrlDecode(sigB64);
  if (!sigBytes || sigBytes.length !== 32) {
    return null;
  }

  try {
    const key = await importHmacKey(secret);
    const valid = await crypto.subtle.verify("HMAC", key, sigBytes, textEncoder.encode(bodyB64));
    if (!valid) return null;

    const jsonStr = base64UrlDecodeToString(bodyB64);
    if (!jsonStr) return null;
    const parsed = JSON.parse(jsonStr);
    if (!parsed || typeof parsed !== "object") return null;

    const nowSec = Math.floor(nowMs / 1000);
    if (typeof parsed.exp !== "number" || nowSec >= parsed.exp) {
      return null;
    }
    return parsed;
  } catch {
    return null;
  }
}

/**
 * Parse a `Cookie` HTTP header into a key/value map.
 * @param {string | null | undefined} cookieHeader
 * @returns {Record<string, string>}
 */
export function parseCookies(cookieHeader) {
  const out = Object.create(null);
  if (typeof cookieHeader !== "string" || cookieHeader.length === 0) {
    return out;
  }
  for (const part of cookieHeader.split(";")) {
    const idx = part.indexOf("=");
    if (idx <= 0) continue;
    const name = part.slice(0, idx).trim();
    const rawVal = part.slice(idx + 1).trim();
    if (!name) continue;
    try {
      out[name] = decodeURIComponent(rawVal);
    } catch {
      out[name] = rawVal;
    }
  }
  return out;
}

/**
 * Serialize a `Set-Cookie` header string.
 * @param {string} name
 * @param {string} value
 * @param {{ maxAge?: number, path?: string, httpOnly?: boolean, sameSite?: string, secure?: boolean }} [options]
 * @returns {string}
 */
export function serializeCookie(name, value, options = {}) {
  const {
    maxAge,
    path = "/",
    httpOnly = true,
    sameSite = "Lax",
    secure = false,
  } = options;

  const segments = [`${name}=${encodeURIComponent(value)}`];
  if (path) segments.push(`Path=${path}`);
  if (typeof maxAge === "number") {
    segments.push(`Max-Age=${Math.max(0, Math.floor(maxAge))}`);
  }
  if (httpOnly) segments.push("HttpOnly");
  if (sameSite) segments.push(`SameSite=${sameSite}`);
  if (secure) segments.push("Secure");
  return segments.join("; ");
}

/**
 * Build a `Set-Cookie` header that clears the named cookie immediately.
 * @param {string} name
 * @param {boolean} secure
 * @returns {string}
 */
export function buildClearCookie(name, secure) {
  return serializeCookie(name, "", {
    maxAge: 0,
    path: "/",
    httpOnly: true,
    sameSite: "Lax",
    secure,
  });
}

/**
 * Determine whether the incoming request arrived over HTTPS.
 * @param {Request} request
 * @returns {boolean}
 */
export function isSecureRequest(request) {
  try {
    const url = new URL(request.url);
    if (url.protocol === "https:") return true;
  } catch {
    // ignore
  }
  const xfProto = request.headers.get("x-forwarded-proto");
  if (xfProto && xfProto.split(",")[0].trim().toLowerCase() === "https") {
    return true;
  }
  return false;
}

/**
 * Ensure post-login redirect targets stay strictly same-origin relative paths.
 * @param {string | null | undefined} value
 * @returns {string}
 */
export function sanitizeReturnTo(value) {
  if (typeof value !== "string") return "/studio.html";
  const trimmed = value.trim();
  if (!trimmed.startsWith("/") || trimmed.startsWith("//") || trimmed.startsWith("/\\")) {
    return "/studio.html";
  }
  if (/[\x00-\x1f\x7f]/.test(trimmed)) {
    return "/studio.html";
  }
  return trimmed;
}

/**
 * Parse optional `ALLOWED_EMAIL_DOMAINS` env var into a normalized Set of lowercase domains.
 * @param {string | string[] | null | undefined} raw
 * @returns {Set<string>}
 */
export function parseAllowedDomains(raw) {
  const set = new Set();
  if (!raw) return set;
  const items = Array.isArray(raw) ? raw : String(raw).split(/[,;\s]+/);
  for (const item of items) {
    const clean = String(item).trim().toLowerCase().replace(/^@+/, "");
    if (clean) set.add(clean);
  }
  return set;
}

/**
 * Check whether an email matches `ALLOWED_EMAIL_DOMAINS` (if configured).
 * @param {string} email
 * @param {string | string[] | Set<string> | null | undefined} allowedDomains
 * @returns {boolean}
 */
export function isEmailAllowed(email, allowedDomains) {
  const set = allowedDomains instanceof Set ? allowedDomains : parseAllowedDomains(allowedDomains);
  if (set.size === 0) return true;
  if (typeof email !== "string") return false;
  const parts = email.trim().toLowerCase().split("@");
  if (parts.length !== 2 || !parts[0] || !parts[1]) return false;
  return set.has(parts[1]);
}

/**
 * Resolve the effective HMAC secret. Fails closed in production if `SESSION_SECRET` is unset.
 * @param {Record<string, any>} env
 * @returns {string | null}
 */
export function getEffectiveSessionSecret(env) {
  const configured = typeof env?.SESSION_SECRET === "string" ? env.SESSION_SECRET.trim() : "";
  if (configured.length > 0) return configured;
  if (env?.DEV_AUTH === "true") return DEV_FALLBACK_SESSION_SECRET;
  return null;
}

/**
 * Sign and serialize the `clearnc_session` cookie for an authenticated user.
 * @param {{ id: string, email: string, name: string }} user
 * @param {string} secret
 * @param {boolean} secure
 * @param {number} [nowMs=Date.now()]
 * @returns {Promise<string>}
 */
export async function createSessionCookie(user, secret, secure, nowMs = Date.now()) {
  const token = await signPayload(
    {
      user: {
        id: String(user.id),
        email: String(user.email),
        name: String(user.name),
      },
    },
    secret,
    SESSION_TTL_SECONDS,
    nowMs,
  );
  return serializeCookie(COOKIE_SESSION, token, {
    maxAge: SESSION_TTL_SECONDS,
    path: "/",
    httpOnly: true,
    sameSite: "Lax",
    secure,
  });
}

/**
 * Sign and serialize the short-lived `clearnc_oauth` state + PKCE cookie.
 * @param {{ state: string, codeVerifier: string, returnTo: string }} payload
 * @param {string} secret
 * @param {boolean} secure
 * @param {number} [nowMs=Date.now()]
 * @returns {Promise<string>}
 */
export async function createOAuthStateCookie(payload, secret, secure, nowMs = Date.now()) {
  const token = await signPayload(payload, secret, OAUTH_TTL_SECONDS, nowMs);
  return serializeCookie(COOKIE_OAUTH, token, {
    maxAge: OAUTH_TTL_SECONDS,
    path: "/",
    httpOnly: true,
    sameSite: "Lax",
    secure,
  });
}

/**
 * Extract and verify the authenticated user from a request's `clearnc_session` cookie.
 * @param {Request} request
 * @param {Record<string, any>} env
 * @param {number} [nowMs=Date.now()]
 * @returns {Promise<{ id: string, email: string, name: string } | null>}
 */
export async function getSessionUser(request, env, nowMs = Date.now()) {
  const secret = getEffectiveSessionSecret(env);
  if (!secret) return null;
  const cookies = parseCookies(request.headers.get("cookie"));
  const token = cookies[COOKIE_SESSION];
  if (!token) return null;

  const payload = await verifyPayload(token, secret, nowMs);
  const user = payload?.user;
  if (
    !user ||
    typeof user !== "object" ||
    typeof user.id !== "string" ||
    !user.id ||
    typeof user.email !== "string" ||
    !user.email ||
    typeof user.name !== "string"
  ) {
    return null;
  }
  return {
    id: user.id,
    email: user.email,
    name: user.name || user.email,
  };
}

/**
 * Build the Microsoft Entra ID Single-Tenant OIDC authorization URL.
 * @param {{ tenantId: string, clientId: string, redirectUri: string, state: string, codeChallenge: string }} params
 * @returns {string}
 */
export function buildMicrosoftAuthorizeUrl({
  tenantId,
  clientId,
  redirectUri,
  state,
  codeChallenge,
}) {
  const url = new URL(
    `https://login.microsoftonline.com/${encodeURIComponent(tenantId)}/oauth2/v2.0/authorize`,
  );
  url.searchParams.set("client_id", clientId);
  url.searchParams.set("response_type", "code");
  url.searchParams.set("redirect_uri", redirectUri);
  url.searchParams.set("response_mode", "query");
  url.searchParams.set("scope", "openid profile email");
  url.searchParams.set("state", state);
  url.searchParams.set("code_challenge", codeChallenge);
  url.searchParams.set("code_challenge_method", "S256");
  return url.toString();
}

/**
 * Exchange an authorization code + PKCE verifier at the Microsoft Entra ID token endpoint.
 * @param {{
 *   tenantId: string,
 *   clientId: string,
 *   clientSecret: string,
 *   code: string,
 *   codeVerifier: string,
 *   redirectUri: string,
 *   fetchImpl?: typeof fetch,
 * }} params
 * @returns {Promise<{ ok: true, idToken: string, raw: Record<string, any> } | { ok: false, error: string, status: number }>}
 */
export async function exchangeMicrosoftCode({
  tenantId,
  clientId,
  clientSecret,
  code,
  codeVerifier,
  redirectUri,
  fetchImpl = fetch,
}) {
  const tokenUrl = `https://login.microsoftonline.com/${encodeURIComponent(tenantId)}/oauth2/v2.0/token`;
  const form = new URLSearchParams();
  form.set("client_id", clientId);
  form.set("client_secret", clientSecret);
  form.set("grant_type", "authorization_code");
  form.set("code", code);
  form.set("redirect_uri", redirectUri);
  form.set("code_verifier", codeVerifier);
  form.set("scope", "openid profile email");

  let response;
  try {
    response = await fetchImpl(tokenUrl, {
      method: "POST",
      headers: {
        "Content-Type": "application/x-www-form-urlencoded",
        Accept: "application/json",
      },
      body: form.toString(),
    });
  } catch {
    return { ok: false, error: "token_exchange_network_error", status: 502 };
  }

  let data = null;
  try {
    data = await response.json();
  } catch {
    data = null;
  }

  if (!response.ok || !data || typeof data.id_token !== "string" || !data.id_token) {
    const errCode = data?.error || `http_${response.status}`;
    return { ok: false, error: `token_exchange_failed:${errCode}`, status: 401 };
  }

  return { ok: true, idToken: data.id_token, raw: data };
}

/**
 * Decode a JWT's JSON payload segment without external libraries.
 * (Used on ID tokens received directly over TLS from Entra ID's token endpoint.)
 * @param {string} jwt
 * @returns {Record<string, any> | null}
 */
export function decodeJwtPayload(jwt) {
  if (typeof jwt !== "string") return null;
  const parts = jwt.split(".");
  if (parts.length !== 3 || !parts[0] || !parts[1]) return null;
  const payloadStr = base64UrlDecodeToString(parts[1]);
  if (!payloadStr) return null;
  try {
    const parsed = JSON.parse(payloadStr);
    return parsed && typeof parsed === "object" ? parsed : null;
  } catch {
    return null;
  }
}

/**
 * Strictly validate Microsoft Entra ID single-tenant ID token claims.
 * Enforces `tid === MS_TENANT_ID`, audience, token expiry, and optional `ALLOWED_EMAIL_DOMAINS`.
 * @param {Record<string, any> | null} claims
 * @param {{
 *   tenantId: string,
 *   clientId?: string,
 *   allowedEmailDomains?: string | string[] | Set<string>,
 *   nowMs?: number,
 * }} options
 * @returns {{ ok: true, user: { id: string, email: string, name: string } } | { ok: false, error: string, message: string, status: number }}
 */
export function validateMicrosoftIdTokenClaims(
  claims,
  { tenantId, clientId, allowedEmailDomains, nowMs = Date.now() },
) {
  if (!claims || typeof claims !== "object") {
    return { ok: false, error: "invalid_id_token", message: "ID token payload is malformed.", status: 401 };
  }

  const expectedTenant = typeof tenantId === "string" ? tenantId.trim().toLowerCase() : "";
  if (!expectedTenant) {
    return {
      ok: false,
      error: "misconfigured_tenant",
      message: "Server tenant ID is not configured.",
      status: 500,
    };
  }

  // Strict single-tenant check
  const tokenTenant = typeof claims.tid === "string" ? claims.tid.trim().toLowerCase() : "";
  if (!tokenTenant || tokenTenant !== expectedTenant) {
    return {
      ok: false,
      error: "tenant_mismatch",
      message: "Your Microsoft account does not belong to the authorized organization tenant.",
      status: 403,
    };
  }

  // If issuer is present, verify it matches Microsoft Entra ID for this tenant
  if (typeof claims.iss === "string" && claims.iss.length > 0) {
    const issLower = claims.iss.toLowerCase();
    const validIssuer =
      issLower === `https://login.microsoftonline.com/${expectedTenant}/v2.0` ||
      issLower === `https://sts.windows.net/${expectedTenant}/`;
    if (!validIssuer) {
      return {
        ok: false,
        error: "issuer_mismatch",
        message: "ID token issuer does not match the configured organization tenant.",
        status: 403,
      };
    }
  }

  // Verify audience if clientId is provided
  if (typeof clientId === "string" && clientId.trim().length > 0) {
    const expectedAud = clientId.trim();
    const aud = claims.aud;
    const audMatches = Array.isArray(aud) ? aud.includes(expectedAud) : aud === expectedAud;
    if (!audMatches) {
      return {
        ok: false,
        error: "audience_mismatch",
        message: "ID token audience does not match this application.",
        status: 403,
      };
    }
  }

  const nowSec = Math.floor(nowMs / 1000);
  if (typeof claims.exp === "number" && nowSec > claims.exp + CLOCK_SKEW_SECONDS) {
    return {
      ok: false,
      error: "token_expired",
      message: "ID token has expired. Please sign in again.",
      status: 401,
    };
  }
  if (typeof claims.nbf === "number" && nowSec + CLOCK_SKEW_SECONDS < claims.nbf) {
    return {
      ok: false,
      error: "token_not_yet_valid",
      message: "ID token is not valid yet.",
      status: 401,
    };
  }

  const rawId = claims.oid || claims.sub;
  const id = typeof rawId === "string" ? rawId.trim() : "";
  const rawEmail = claims.preferred_username || claims.email || claims.upn;
  const email = typeof rawEmail === "string" ? rawEmail.trim().toLowerCase() : "";
  const rawName = claims.name || email || id;
  const name = typeof rawName === "string" ? rawName.trim() : email;

  if (!id || !email || !email.includes("@")) {
    return {
      ok: false,
      error: "missing_identity_claims",
      message: "Microsoft ID token did not include required user identity claims.",
      status: 403,
    };
  }

  if (!isEmailAllowed(email, allowedEmailDomains)) {
    return {
      ok: false,
      error: "email_domain_not_allowed",
      message: "Your email domain is not permitted to access this workspace.",
      status: 403,
    };
  }

  return {
    ok: true,
    user: { id, email, name: name || email },
  };
}

// ---------------------------------------------------------------------------
// v2 email/password hashing (Web Crypto PBKDF2-SHA256 — works in Workers AND Node)
// ---------------------------------------------------------------------------

/** Cloudflare Workers cap PBKDF2 at 100,000 iterations. */
export const PBKDF2_ITERATIONS = 100000;

function bytesToHex(bytes) {
  let out = "";
  for (const b of bytes) out += b.toString(16).padStart(2, "0");
  return out;
}

function hexToBytes(hex) {
  if (typeof hex !== "string" || hex.length === 0 || hex.length % 2 !== 0 || /[^0-9a-f]/i.test(hex)) {
    return null;
  }
  const out = new Uint8Array(hex.length / 2);
  for (let i = 0; i < out.length; i++) out[i] = parseInt(hex.slice(i * 2, i * 2 + 2), 16);
  return out;
}

async function pbkdf2Bits(password, saltBytes, iterations) {
  const key = await crypto.subtle.importKey("raw", textEncoder.encode(password), "PBKDF2", false, [
    "deriveBits",
  ]);
  const bits = await crypto.subtle.deriveBits(
    { name: "PBKDF2", hash: "SHA-256", salt: saltBytes, iterations },
    key,
    256,
  );
  return new Uint8Array(bits);
}

/**
 * Hash a password as `pbkdf2:sha256:<iterations>:<saltHex>:<hashHex>` (random 16-byte salt).
 * @param {string} password
 * @param {number} [iterations]
 * @returns {Promise<string>}
 */
export async function hashPassword(password, iterations = PBKDF2_ITERATIONS) {
  const salt = crypto.getRandomValues(new Uint8Array(16));
  const derived = await pbkdf2Bits(String(password), salt, iterations);
  return `pbkdf2:sha256:${iterations}:${bytesToHex(salt)}:${bytesToHex(derived)}`;
}

/**
 * Constant-time verification of a `pbkdf2:sha256:...` hash.
 * @param {unknown} password
 * @param {unknown} stored
 * @returns {Promise<boolean>}
 */
export async function verifyPassword(password, stored) {
  if (typeof password !== "string" || typeof stored !== "string") return false;
  const parts = stored.split(":");
  if (parts.length !== 5 || parts[0] !== "pbkdf2" || parts[1] !== "sha256") return false;
  const iterations = Number(parts[2]);
  if (!Number.isInteger(iterations) || iterations < 1 || iterations > 1_000_000) return false;
  const salt = hexToBytes(parts[3]);
  const expected = hexToBytes(parts[4]);
  if (!salt || !expected || expected.length !== 32) return false;
  let actual;
  try {
    actual = await pbkdf2Bits(password, salt, iterations);
  } catch {
    return false;
  }
  let diff = 0;
  for (let i = 0; i < expected.length; i++) diff |= expected[i] ^ actual[i];
  return diff === 0;
}
