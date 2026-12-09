# ClearNC Cloud & Team Workspace — Linux / Node.js Self-Hosting Guide

Host a multi-tenant **ClearNC Cloud & Team Workspace** server on any Linux server (`/opt/clearnc` + Nginx + systemd) with **zero external npm dependencies** (pure Node.js 22+ built-ins: `node:sqlite`, `node:http`, `node:crypto`, and RFC 6455 WebSockets).

## Features
- **Email + Password Accounts** (`crypto.scryptSync` + per-user 16-byte random salt + `timingSafeEqual` verification + per-IP sliding-window rate limiting)
- **Optional Microsoft Entra ID (Microsoft 365 / Teams) SSO** alongside or instead of password login
- **Multi-Tenant Teams & One-Click Invite Links** (reusable or email-locked 7-day invites, member management, last-owner protection)
- **Strict Tenant Isolation** across Personal folders, Team Shared folders, file version history, and per-team WebSocket rooms & presence
- **Automatic File Version History** (configurable snapshot retention, version preview, and non-destructive 1-click Restore)
- **Configurable Quotas & Branding** via environment variables (`ORG_NAME`, `BRAND_NAME`, `BRAND_URL`, file/team/version quotas)

## Requirements
- **Node.js 22.12+** (uses built-in `node:sqlite` and `node:crypto`)
- **Nginx** (or Caddy) for HTTPS TLS termination

## Quick Setup (5 Minutes)

1. **Install Files on Your Server**
   ```bash
   sudo mkdir -p /opt/clearnc /var/lib/clearnc
   sudo chown www-data:www-data /var/lib/clearnc
   # Copy ClearNC web/ and deploy/ directories into /opt/clearnc
   ```

2. **Configure Environment (`/etc/clearnc-team.env`, mode `600`)**
   ```bash
   sudo cp /opt/clearnc/deploy/node-team/.env.example /etc/clearnc-team.env
   sudo chmod 600 /etc/clearnc-team.env
   # Generate a strong session secret:
   openssl rand -hex 32
   sudo nano /etc/clearnc-team.env
   ```
   - Set `PUBLIC_ORIGIN`, `ORG_NAME`, and `SESSION_SECRET`.
   - Optionally set `BRAND_NAME` and `BRAND_URL` to display a subtle brand credit in the Studio header.
   - Optionally configure `MS_TENANT_ID`, `MS_CLIENT_ID`, and `MS_CLIENT_SECRET` (with Entra ID redirect URI `${PUBLIC_ORIGIN}/auth/callback`) if you also want Microsoft SSO.

3. **Enable systemd Service & Nginx Vhost**
   ```bash
   sudo cp /opt/clearnc/deploy/node-team/clearnc-team.service.example /etc/systemd/system/clearnc-team.service
   sudo systemctl daemon-reload
   sudo systemctl enable --now clearnc-team

   sudo cp /opt/clearnc/deploy/node-team/nginx-vhost.conf.example /etc/nginx/sites-available/clearnc.example.com
   sudo ln -s /etc/nginx/sites-available/clearnc.example.com /etc/nginx/sites-enabled/
   sudo nginx -t && sudo systemctl reload nginx
   sudo certbot --nginx -d clearnc.example.com
   ```

## Local Development & Testing
```bash
cd deploy/node-team

# Run automated test suite
node --test test/node-team.test.mjs

# Run locally with Email/Password + Dev Auth
DEV_AUTH=true PORT=4720 node src/server.mjs
# Open http://127.0.0.1:4720/studio.html
```

## API Overview (`v2`)
- `GET /api/team/config` — Public workspace capabilities & branding
- `POST /auth/signup`, `POST /auth/login`, `POST /auth/logout` — Password auth + optional `inviteToken`
- `GET /auth/login`, `GET /auth/callback` — Optional Microsoft Entra ID OIDC flow
- `GET /api/team/me` — Current user & team memberships
- `GET|POST /api/team/teams` — List / create teams
- `GET /api/team/teams/:teamId/members`, `DELETE /api/team/teams/:teamId/members/:memberId`
- `POST /api/team/teams/:teamId/invites`, `DELETE /api/team/teams/:teamId/invites/:token`
- `GET /api/team/invites/:token` (unauthenticated preview), `POST /api/team/invites/:token/accept`
- `GET|POST /api/team/files`, `GET|PUT|DELETE /api/team/files/:scope/:id`, `POST /api/team/files/:scope/:id/move|copy`
- `GET /api/team/files/:scope/:id/versions`, `GET /api/team/files/:scope/:id/versions/:ver`, `POST /api/team/files/:scope/:id/versions/:ver/restore`
- `WS /api/team/ws` — Scoped real-time sync (`team.subscribe`, `presence.open`, `presence.state`, `file.created|updated|deleted`)
