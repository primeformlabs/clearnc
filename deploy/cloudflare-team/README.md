# ClearNC Team Workspace — Self-Hostable Cloudflare Backend

A zero-dependency, self-hostable Cloudflare Workers + Durable Objects (SQLite + WebSocket Hibernation) backend that turns ClearNC Studio into a private, real-time **Team Workspace** authenticated with your organization's **Microsoft Entra ID (Microsoft 365 / Teams)** single-tenant directory.

## Architecture

- **Cloudflare Workers + Static Assets**: Serves ClearNC Studio (`../../web`) directly at the edge while routing `/api/*` and `/auth/*` through the Worker first.
- **Microsoft Entra ID Single-Tenant OIDC + PKCE (`S256`)**: Enforces `tid === MS_TENANT_ID` on every sign-in (with optional `ALLOWED_EMAIL_DOMAINS` allowlist) and issues HMAC-SHA256 signed `HttpOnly` session cookies (`clearnc_session`, 7-day TTL).
- **Durable Object with Embedded SQLite (`TeamWorkspaceDO`)**: Zero external database to provision. Stores:
  - **Personal** files (`scope = "personal"`): Strictly isolated per `owner_id` — only the owning user can read, edit, move, copy, or delete them.
  - **Shared** files (`scope = "shared"`): Visible and editable by all authenticated members of your organization with optimistic concurrency (`expectedVersion` / `409 Conflict`).
- **WebSocket Hibernation API (`/api/team/ws`)**: Real-time file sync across teammates (and multi-tab personal sync) plus live shared-file viewer presence at minimal cost.

---

## Step 1: Register an App in Microsoft Entra ID (5 Steps)

1. Open the [Microsoft Entra Admin Center](https://entra.microsoft.com/) → **Identity** → **Applications** → **App registrations** → **New registration**.
2. Enter a name (e.g. `ClearNC Team Workspace`) and select **Accounts in this organizational directory only (Single tenant)**.
3. Under **Redirect URI**, select **Web** and enter:
   ```text
   https://<your-worker-or-custom-domain>/auth/callback
   ```
   *(For local `wrangler dev` testing, you can also add `http://localhost:8787/auth/callback`.)*
4. Copy the **Directory (tenant) ID** (`MS_TENANT_ID`) and **Application (client) ID** (`MS_CLIENT_ID`) from the app's **Overview** page.
5. Go to **Certificates & secrets** → **Client secrets** → **New client secret**, set an expiry, and copy the secret **Value** (`MS_CLIENT_SECRET`).
   - *(Optional)* Under **Enterprise applications** → your app → **Properties**, set **Assignment required?** to **Yes** if you want to restrict access to specific Entra ID security groups.

---

## Step 2: Configure `wrangler.jsonc`

From `deploy/cloudflare-team/`, copy the template (never commit `wrangler.jsonc` — it is gitignored):

```bash
cp wrangler.jsonc.example wrangler.jsonc
```

Edit `wrangler.jsonc` and fill in your organization's values:

```jsonc
"vars": {
  "ORG_NAME": "Acme Precision Machining",
  "MS_TENANT_ID": "<your-entra-tenant-guid>",
  "MS_CLIENT_ID": "<your-entra-app-client-guid>",
  "ALLOWED_EMAIL_DOMAINS": "acme.com",
  "DEV_AUTH": "false"
}
```

---

## Step 3: Set Secrets via Wrangler

Generate a strong random `SESSION_SECRET` (at least 32 bytes):

```bash
node -e "console.log(require('crypto').randomBytes(32).toString('hex'))"
```

Store both secrets securely in Cloudflare (never in `wrangler.jsonc`):

```bash
npx wrangler secret put MS_CLIENT_SECRET
npx wrangler secret put SESSION_SECRET
```

---

## Step 4: Deploy (and Optional Custom Domain)

Install Wrangler (or use `npx wrangler`) and deploy:

```bash
npm install
npm run deploy
```

To serve ClearNC Team Workspace on your own domain (e.g., `clearnc.acme.com`), uncomment the `routes` block in `wrangler.jsonc`:

```jsonc
"routes": [
  {
    "pattern": "clearnc.acme.com",
    "custom_domain": true
  }
]
```

Then update your Entra ID **Redirect URI** to `https://clearnc.acme.com/auth/callback` and run `npm run deploy` again.

---

## Step 5: Local Development & Testing

### Running Automated Unit Tests (Zero `npm install` Required)

Requires Node.js 22+ / 24+ (uses built-in `node:test`, Web Crypto, and `node:sqlite`):

```bash
node --test deploy/cloudflare-team/test/team-backend.test.mjs
```

### Local Dev Mode (`DEV_AUTH=true`)

To test locally without Microsoft Entra ID credentials, create a gitignored `.dev.vars` file inside `deploy/cloudflare-team/`:

```dotenv
ORG_NAME=Local CNC Shop
DEV_AUTH=true
SESSION_SECRET=local-dev-secret-change-me
```

Start the local Worker + Studio server:

```bash
npm run dev
```

Visit `http://localhost:8787/studio.html` (or sign in directly at `http://localhost:8787/auth/dev-login` or `http://localhost:8787/auth/login?email=alice@example.com`).

> **Security Warning:** Never set `DEV_AUTH="true"` in production. In production, always leave `DEV_AUTH="false"` and set a cryptographically random `SESSION_SECRET` via `wrangler secret put SESSION_SECRET`.

---

## API Contract (`v1`)

| Method & Path | Auth | Description |
| --- | --- | --- |
| `GET /api/team/config` | Public | Workspace capability discovery (`enabled`, `provider`, `orgName`, `loginUrl`, `logoutUrl`, `devAuth`) |
| `GET /auth/login` | Public | Starts Microsoft Entra ID PKCE OIDC flow (or local dev sign-in when `DEV_AUTH=true`) |
| `GET /auth/callback` | Public | Verifies state, exchanges code + PKCE verifier, enforces `tid === MS_TENANT_ID`, sets session cookie |
| `POST /auth/logout`, `GET /auth/logout` | Public | Clears `clearnc_session` and `clearnc_oauth` cookies |
| `GET /api/team/me` | Session | Returns `{ user: { id, email, name }, orgName }` or `401` |
| `GET /api/team/files` | Session | Lists `{ personal: FileMeta[], shared: FileMeta[] }` (no `source`, sorted by `updatedAt DESC`) |
| `GET /api/team/files/:scope/:id` | Session | Returns `{ file: FileFull }` (with `source`) |
| `POST /api/team/files` | Session | Creates a file (`201 { file }`) |
| `PUT /api/team/files/:scope/:id` | Session | Updates a file (`200 { file }` or `409 { error: "conflict", current }` when `expectedVersion` mismatches) |
| `DELETE /api/team/files/:scope/:id` | Session | Deletes a file (`200 { ok: true, id, scope }`) |
| `POST /api/team/files/:scope/:id/move` | Session | Atomically moves a file across `personal` ↔ `shared` or folder/name (`200 { file }`) |
| `POST /api/team/files/:scope/:id/copy` | Session | Copies a file with a new UUID & `version = 1` (`201 { file }`) |
| `GET /api/team/ws` | Session | WebSocket Hibernation channel for `file.*` live sync and `presence.open` / `presence.state` |
