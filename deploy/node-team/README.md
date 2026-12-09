# ClearNC Team Workspace — Linux / Node.js Self-Hosting Guide

Host ClearNC Studio on any Linux server (`/opt/clearnc` + Nginx + systemd) with **Microsoft Teams / Microsoft 365 (Entra ID) Single-Tenant Sign-In**, private **Personal** folders, an org-wide **Shared** folder, Move/Copy between folders, overwrite conflict protection, and **real-time WebSocket sync** — with **zero external npm dependencies** (pure Node.js 22+ built-ins + embedded SQLite).

## Requirements
- **Node.js 22.12+** (uses built-in `node:sqlite` and Web Crypto)
- **Nginx** (or Caddy) for HTTPS TLS termination
- A **Microsoft Entra ID** single-tenant app registration

## Quick Setup (5 Minutes)

1. **Register a Microsoft Entra ID App**
   - Open Microsoft Entra Admin Center → **App registrations** → **New registration**
   - Supported account types: **Accounts in this organizational directory only (Single tenant)**
   - Redirect URI (Web): `https://clearnc.example.com/auth/callback`
   - Copy **Directory (tenant) ID**, **Application (client) ID**, and create a **Client secret**.

2. **Install Files on Your Server**
   ```bash
   sudo mkdir -p /opt/clearnc /var/lib/clearnc
   sudo chown www-data:www-data /var/lib/clearnc
   # Copy ClearNC web/ and deploy/ directories into /opt/clearnc
   ```

3. **Configure Secrets (`/etc/clearnc-team.env`, mode `600`)**
   ```bash
   sudo cp /opt/clearnc/deploy/node-team/.env.example /etc/clearnc-team.env
   sudo chmod 600 /etc/clearnc-team.env
   sudo nano /etc/clearnc-team.env
   ```

4. **Enable systemd Service & Nginx Vhost**
   ```bash
   sudo cp /opt/clearnc/deploy/node-team/clearnc-team.service.example /etc/systemd/system/clearnc-team.service
   sudo systemctl daemon-reload
   sudo systemctl enable --now clearnc-team

   sudo cp /opt/clearnc/deploy/node-team/nginx-vhost.conf.example /etc/nginx/sites-available/clearnc.example.com
   sudo ln -s /etc/nginx/sites-available/clearnc.example.com /etc/nginx/sites-enabled/
   sudo nginx -t && sudo systemctl reload nginx
   sudo certbot --nginx -d clearnc.example.com
   ```

## Local Dev Testing (No Azure Required)
```bash
cd deploy/node-team
DEV_AUTH=true PORT=4720 node src/server.mjs
# Open http://127.0.0.1:4720/studio.html and use the Local Dev Sign-In form
```
