# ClearNC Cloud & Team Workspace — Self-Hostable Cloudflare Backend (v2 / v0.24.5)

A zero-dependency, self-hostable Cloudflare Workers + Durable Objects (SQLite + WebSocket Hibernation) backend that gives ClearNC Studio the **full ClearNC Cloud & Team Workspace API v2** — feature-for-feature parity with [`deploy/node-team`](../node-team/README.md) (Issue #60): multi-tenant accounts, teams, invite links, 4-tier RBAC, hierarchical folders, Personal ⇄ Shared move/copy, Trash, version history, edit locks, shared tool cribs and live WebSocket sync.

Authentication is **Email + Password** (built in) and, optionally, your organization's **Microsoft Entra ID (Microsoft 365 / Teams)** single-tenant directory.

## Architecture

- **Cloudflare Workers + Static Assets**: Serves ClearNC Studio (`../../web`) at the edge while routing `/api/*` and `/auth/*` through the Worker first.
- **Auth**: HMAC-SHA256 signed `HttpOnly` session cookie (`clearnc_session`, 7-day TTL). Email/password accounts use salted **PBKDF2-SHA256 (100k iterations, Workers' max)** via Web Crypto; Microsoft Entra ID uses single-tenant OIDC + PKCE (`S256`, `tid === MS_TENANT_ID`, optional `ALLOWED_EMAIL_DOMAINS`).
- **Durable Object with embedded SQLite (`TeamWorkspaceDO`)**: zero external database. One DO (`org-workspace`) holds `users`, `teams`, `team_members`, `team_invites`, `team_files` (personal + shared, soft-delete + lock columns), `team_folders`, `team_cribs`, `file_versions` and `meta`.
- **WebSocket Hibernation API (`/api/team/ws`)**: scoped real-time sync (`team.subscribe`), presence, alarm-driven heartbeat / zombie eviction and lock expiry.
- **Shared protocol** (`../shared/team-protocol.mjs`): the 4-tier RBAC matrix, folder/file-name validation, quota defaults and WebSocket event constants are imported by **both** this backend and `node-team`, so the two can no longer drift apart.

### Roles (4-tier RBAC)

| Role (wire name) | Read | Write files / folders / cribs | Lock files | Invite / manage members | Assign or remove owners | Force-unlock others |
| --- | :-: | :-: | :-: | :-: | :-: | :-: |
| `owner` | ✅ | ✅ | ✅ | ✅ | ✅ | ✅ |
| `admin` | ✅ | ✅ | ✅ | ✅ | ❌ | ✅ |
| `member` (a.k.a. *editor*) | ✅ | ✅ | ✅ | ❌ | ❌ | ❌ |
| `viewer` | ✅ | ❌ (`403 viewer_read_only`) | ❌ | ❌ | ❌ | ❌ |

`editor` is accepted as an alias of `member` anywhere a role is accepted. The last owner of a team can never be demoted or removed.

### Tenant isolation

Personal files are only visible to their owner (other users get `404`). Shared files, folders, trash, cribs, members and invites are bound to a `teamId`; every request is checked against `team_members` (`403 forbidden` for outsiders). WebSocket events are routed per `teamId` (shared) or per owner (personal) and re-verified against membership at send time — an outsider (or a removed member) never receives another tenant's events.

---

## Step 1 (optional): Register an App in Microsoft Entra ID (5 Steps)

> Skip this step if you only want Email + Password accounts (`/api/team/config` reports `auth.microsoft: false` and Studio hides the SSO button).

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
  "ALLOW_PASSWORD_AUTH": "true",
  "ALLOW_SIGNUP": "true",
  "DEV_AUTH": "false"
}
```

All settings (all optional unless noted):

| Variable | Default | Purpose |
| --- | --- | --- |
| `SESSION_SECRET` (secret, **required**) | — | HMAC key for session / OAuth cookies |
| `ORG_NAME`, `BRAND_NAME`, `BRAND_URL` | `ClearNC Cloud` | Branding returned by `/api/team/config` |
| `MS_TENANT_ID`, `MS_CLIENT_ID`, `MS_CLIENT_SECRET` (secret) | unset | Enable Microsoft Entra SSO (placeholder all-zero GUIDs count as unset) |
| `ALLOWED_EMAIL_DOMAINS` | all | Comma-separated signup / SSO domain allowlist |
| `ALLOW_PASSWORD_AUTH` / `ALLOW_SIGNUP` | `true` | Set `"false"` to disable password sign-in / self-service sign-up |
| `PUBLIC_ORIGIN` | request origin | Origin used in generated invite URLs |
| `MAX_FILE_BYTES` | `524288` | Max `.cnc` source / crib size |
| `MAX_PERSONAL_FILES` / `MAX_SHARED_FILES_PER_TEAM` / `MAX_OWNED_TEAMS` / `MAX_FILE_VERSIONS` | `200` / `500` / `10` / `50` | Quotas |
| `AUTH_RATE_LIMIT_MAX` / `AUTH_RATE_LIMIT_WINDOW_MS` | `20` / `900000` | Sliding-window limit on `/auth/signup` + `/auth/login` per client IP (in-DO memory) |
| `WS_HEARTBEAT_INTERVAL_MS` | `30000` | Alarm interval for WebSocket ping + zombie eviction |
| `LOCK_TTL_MS` | `0` (never) | Auto-expire advisory edit locks that are not refreshed |
| `LEGACY_AUTO_JOIN` | `true` | v1 migration: auto-join Entra/dev users to the migrated org team (see below) |
| `DEV_AUTH` | `false` | Local development sign-in — **never** enable in production |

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
node --test deploy/cloudflare-team/test/cloudflare-team.test.mjs   # full v2 suite (RBAC matrix, tenant isolation, folders, trash, locks, cribs, versions, WS, v1->v2 migration)
node --test deploy/cloudflare-team/test/team-backend.test.mjs      # auth crypto, PKCE, Entra OIDC + cookie flow
node --test deploy/node-team/test/node-team.test.mjs               # Node backend (shares deploy/shared/team-protocol.mjs)
```

The suites run the **real** Worker + `TeamWorkspaceDO` against a tiny in-memory Durable Object harness (`test/harness.mjs`: `node:sqlite` behind `ctx.storage.sql`, a mock hibernation `WebSocket`, `transactionSync` and alarms) — no `npm install`, no network.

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

## API Contract (`v2`) — identical to `node-team`

All JSON. Errors are `{ "error": "<code>", "message"?: "..." }`. "Session" = valid `clearnc_session` cookie. Team-scoped calls take `teamId` (query or body) and require membership.

### Discovery & auth

| Method & Path | Auth | Description |
| --- | --- | --- |
| `GET /api/team/config` | Public | `{ enabled, mode: "multi_tenant", provider, orgName, brandName, brandUrl, auth: { password, microsoft, signupEnabled }, loginUrl, logoutUrl, devAuth }` |
| `GET /healthz` | Public | Liveness probe |
| `POST /auth/signup` | Public | `{ name, email, password, inviteToken? }` → `201 { user, teams, joinedTeam? }` + session cookie. `400 invalid_name/invalid_email/weak_password`, `403 signup_disabled/email_domain_not_allowed`, `409 email_exists`, `429 rate_limited` |
| `POST /auth/login` | Public | `{ email, password, inviteToken? }` → `200 { user, teams, joinedTeam? }` + cookie; `401 invalid_credentials` |
| `GET /auth/login` | Public | Starts Microsoft Entra ID PKCE OIDC (or dev sign-in when `DEV_AUTH=true`); `503` when SSO is not configured |
| `GET /auth/callback` | Public | Verifies state, exchanges code, enforces `tid === MS_TENANT_ID`, upserts the user (matched by email) and sets the cookie |
| `POST/GET /auth/logout` | Public | Clears `clearnc_session` / `clearnc_oauth` |
| `GET/POST /auth/dev-login` | Public (`DEV_AUTH=true` only) | Local sign-in |
| `GET /api/team/me` | Session | `{ user, orgName, teams }` |

### Teams, members & invites

| Method & Path | Min. role | Description |
| --- | --- | --- |
| `GET /api/team/teams` · `POST /api/team/teams` | Session | List / create (`{ name }` ≤ 80 chars, caller becomes `owner`; `MAX_OWNED_TEAMS`) |
| `GET /api/team/teams/:teamId/members` | any member | `{ team, members, invites }` |
| `PATCH /api/team/teams/:teamId/members/:userId/role` (also `PATCH /api/team/members/:userId/role` + `teamId`) | admin | `{ role }`; touching `owner` needs an owner; last owner protected |
| `DELETE /api/team/teams/:teamId/members/:userId` | self / admin | Leave or remove (releases the member's locks, evicts their sockets) |
| `POST /api/team/teams/:teamId/invites` | admin | `{ email?, role? }` → `201 { invite: { token, url, email, role, createdAt, expiresAt } }` (7-day TTL, `email` locks the invite to one address) |
| `DELETE /api/team/teams/:teamId/invites/:token` | admin | Revoke |
| `GET /api/team/invites/:token` | **Public** | Preview `{ valid, teamName, invitedBy, email, role, expiresAt }` |
| `POST /api/team/invites/:token/accept` | Session | Join; `403 invite_email_mismatch`, `404 invite_not_found`, `410 invite_expired` |

### Files, versions, locks

| Method & Path | Description |
| --- | --- |
| `GET /api/team/files[?teamId=]` | `{ personal, shared, folders, teamId }` (metadata only, no `source`, newest first) |
| `POST /api/team/files` | `{ scope: "personal"\|"shared", teamId?, name, folder?, source, flavor?, material?, note? }` → `201 { file }` |
| `GET /api/team/files/:scope/:id` | `{ file }` with `source` |
| `PUT /api/team/files/:scope/:id` | Update; `expectedVersion` mismatch → `409 { error: "conflict", current }` unless `force: true`; `forceUnlock: true` (admin/owner) overrides a lock; each save snapshots a version |
| `DELETE /api/team/files/:scope/:id[?permanent=1&forceUnlock=1]` | Soft-delete into Trash (default) or purge |
| `POST /api/team/files/:scope/:id/move` | `{ targetScope?, targetTeamId?, targetFolder?, targetName?, forceUnlock? }` — Personal ⇄ Shared, team ⇄ team, rename, relocate |
| `POST /api/team/files/:scope/:id/copy` | Same body; omitted `targetName` yields collision-safe `name (copy).cnc` / `(copy 2)` |
| `GET /api/team/files/:scope/:id/versions` · `GET …/versions/:ver` · `POST …/versions/:ver/restore` | History list / preview / **non-destructive** restore (appends a new version) |
| `POST /api/team/files/shared/:id/lock` · `…/unlock` | Advisory edit lock (`423 file_locked` for others; `{ force: true }` for admin/owner) |

**Edit-lock lifecycle**: *acquire* `POST …/lock` → *heartbeat* re-`POST …/lock` as the holder (or WebSocket `{ "type": "lock.heartbeat", "fileId" }`) → *release* `POST …/unlock` → *expiry* when `LOCK_TTL_MS > 0` and the holder stops refreshing (cleared lazily, by the alarm sweep, and broadcast as `file.lock` with `lock: null`). Locks are also released when the holder is demoted to viewer or removed from the team.

### Folders, Trash, Cribs

| Method & Path | Description |
| --- | --- |
| `POST /api/team/folders` | `{ scope, teamId?, path }` → `201 { folder, folders }` (creates parents; empty folders persist) |
| `POST /api/team/folders/rename` | `{ scope, teamId?, targetScope?, targetTeamId?, oldPath, newPath, forceUnlock? }` — rename / move a subtree (re-parents folders + files, cross-scope and cross-team) |
| `DELETE /api/team/folders` | `{ scope, teamId?, path, mode: "move_to_parent"\|"trash" }` |
| `GET /api/team/trash[?teamId=]` | `{ personal, shared, files, teamId }` |
| `POST /api/team/trash/:scope/:id/restore` · `DELETE /api/team/trash/:scope/:id` | Restore (version history intact) / permanent purge |
| `GET /api/team/cribs?teamId=` · `PUT /api/team/cribs` | Shared team tool crib `{ teamId, crib }` (viewers read-only, `MAX_FILE_BYTES` limit) |

### WebSocket (`GET /api/team/ws[?teamId=]`, `Upgrade: websocket`)

Client → server: `{type:"ping"}`, `{type:"pong"}`, `{type:"team.subscribe", teamId|null}`, `{type:"presence.open", scope, fileId, teamId?}`, `{type:"presence.editing", fileId?, editing, line?}`, `{type:"lock.heartbeat", fileId}`.

Server → client (always scoped to the subscribed `teamId`, or to the owner for personal data): `presence.state`, `file.created`, `file.updated` (inlines `source` ≤ 512 KiB), `file.deleted` (`trashed: true` for Trash), `file.lock`, `folder.created`, `folder.updated`, `folder.deleted`, `crib.updated`, `pong`, `error` (`forbidden` for `team.subscribe` into a foreign team). Trash restore and cross-scope moves re-emit `file.created`. The constants live in [`../shared/team-protocol.mjs`](../shared/team-protocol.mjs) (`WS_EVENTS`, `WS_CLIENT_MESSAGES`).

**Heartbeat / zombie eviction**: a Durable Object alarm fires every `WS_HEARTBEAT_INTERVAL_MS`, sends `{type:"ping"}` to every socket and closes (code `1001`) sockets whose `send` fails, plus any socket that speaks the heartbeat protocol (the Studio client pings every 25 s) but has been silent for two intervals. Closed sockets are removed from presence immediately.

---

## Migrating an existing v1 deployment (single-org → multi-tenant v2)

No manual steps: deploy the new Worker and the Durable Object upgrades its SQLite database **in place, atomically, on first start** (no `wrangler.jsonc` migration entry is needed — the class name and binding are unchanged).

1. v2 tables are created and the v1 `team_files` table gains `team_id`, soft-delete and lock columns. `meta.schema_version = 2` is recorded; later boots skip the migration.
2. Every distinct author/owner found in v1 file metadata becomes a `users` row (`auth_provider = microsoft|dev`), so personal files keep their owner and keep working with existing session cookies.
3. All v1 **shared** files are adopted by one team named after `ORG_NAME`. The earliest shared-file author becomes its `owner`, other shared-file authors become `member`s.
4. Every file receives a `Migrated from v1` version snapshot, so history/restore works immediately.
5. Because v1 shared everything with the whole organization, Entra/dev users who sign in (or present a still-valid cookie) after the upgrade **auto-join the migrated team as `member`** — set `LEGACY_AUTO_JOIN=false` to disable, then invite people explicitly. Password-signup accounts never auto-join.

Notes: the Studio client must send `?teamId=`/`teamId` for shared data (the bundled Studio does). Password hashes use PBKDF2 (Workers have no `scrypt`), so `node-team` (scrypt) password databases are not hash-compatible — export users via invites instead.

---

## Limitations

- One Durable Object (`org-workspace`) serves all tenants: ideal for organizations up to a few hundred concurrent users (SQLite DO storage limit applies). Shard per team if you outgrow it.
- Auth rate-limit buckets live in DO memory (reset when the DO is evicted).
- Password hashing (PBKDF2, 100k iterations) needs a Workers plan with ≥ 50 ms CPU per request for sign-in bursts.
