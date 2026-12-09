import { describe, it, before, after } from "node:test";
import assert from "node:assert/strict";
import net from "node:net";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { randomBytes } from "node:crypto";
import { DatabaseSync } from "node:sqlite";
import { createTeamServer } from "../src/server.mjs";

function encodeClientTextFrame(text) {
  const payload = Buffer.from(text, "utf8");
  const mask = randomBytes(4);
  const len = payload.length;
  let header;
  if (len < 126) {
    header = Buffer.alloc(2);
    header[0] = 0x81;
    header[1] = 0x80 | len;
  } else {
    header = Buffer.alloc(4);
    header[0] = 0x81;
    header[1] = 0x80 | 126;
    header.writeUInt16BE(len, 2);
  }
  const masked = Buffer.allocUnsafe(len);
  for (let i = 0; i < len; i++) masked[i] = payload[i] ^ mask[i & 3];
  return Buffer.concat([header, mask, masked]);
}

function connectTestWs(port, cookie, query = "") {
  return new Promise((resolve, reject) => {
    const key = randomBytes(16).toString("base64");
    const socket = net.connect(port, "127.0.0.1", () => {
      socket.write(
        [
          `GET /api/team/ws${query} HTTP/1.1`,
          `Host: 127.0.0.1:${port}`,
          "Upgrade: websocket",
          "Connection: Upgrade",
          `Sec-WebSocket-Key: ${key}`,
          "Sec-WebSocket-Version: 13",
          `Cookie: ${cookie}`,
          "",
          "",
        ].join("\r\n")
      );
    });
    let upgraded = false;
    let buf = Buffer.alloc(0);
    const messages = [];
    const waiters = [];

    function pushMsg(m) {
      if (waiters.length > 0) waiters.shift()(m);
      else messages.push(m);
    }

    socket.on("data", (chunk) => {
      buf = Buffer.concat([buf, chunk]);
      if (!upgraded) {
        const idx = buf.indexOf("\r\n\r\n");
        if (idx === -1) return;
        const headStr = buf.subarray(0, idx).toString("utf8");
        if (!headStr.startsWith("HTTP/1.1 101")) {
          reject(new Error(`WS handshake failed: ${headStr.split("\r\n")[0]}`));
          socket.destroy();
          return;
        }
        upgraded = true;
        buf = buf.subarray(idx + 4);
        resolve({
          sendJson: (obj) => socket.write(encodeClientTextFrame(JSON.stringify(obj))),
          nextJson: (timeoutMs = 2000) =>
            new Promise((res, rej) => {
              if (messages.length > 0) return res(messages.shift());
              const t = setTimeout(() => rej(new Error("Timed out waiting for WS message")), timeoutMs);
              waiters.push((m) => {
                clearTimeout(t);
                res(m);
              });
            }),
          expectNoMessage: (waitMs = 180) =>
            new Promise((res, rej) => {
              if (messages.length > 0) {
                return rej(new Error(`Unexpected WS message: ${JSON.stringify(messages[0])}`));
              }
              const waiter = (m) => {
                clearTimeout(t);
                rej(new Error(`Unexpected WS message: ${JSON.stringify(m)}`));
              };
              const t = setTimeout(() => {
                const i = waiters.indexOf(waiter);
                if (i !== -1) waiters.splice(i, 1);
                res();
              }, waitMs);
              waiters.push(waiter);
            }),
          close: () => socket.destroy(),
        });
      }
      while (upgraded && buf.length >= 2) {
        let len = buf[1] & 0x7f;
        let off = 2;
        if (len === 126) {
          if (buf.length < 4) break;
          len = buf.readUInt16BE(2);
          off = 4;
        } else if (len === 127) {
          if (buf.length < 10) break;
          len = Number(buf.readBigUInt64BE(2));
          off = 10;
        }
        if (buf.length < off + len) break;
        const payload = buf.subarray(off, off + len).toString("utf8");
        buf = buf.subarray(off + len);
        try {
          pushMsg(JSON.parse(payload));
        } catch {
          // ignore non-json
        }
      }
    });
    socket.on("error", reject);
  });
}

async function apiJson(baseUrl, pathname, { method = "GET", cookie, body } = {}) {
  const headers = {};
  if (cookie) headers.Cookie = cookie;
  if (body !== undefined) headers["Content-Type"] = "application/json";
  const res = await fetch(`${baseUrl}${pathname}`, {
    method,
    headers,
    body: body !== undefined ? JSON.stringify(body) : undefined,
  });
  const data = await res.json();
  const setCookie = res.headers.get("set-cookie");
  return { status: res.status, data, cookie: setCookie ? setCookie.split(";")[0] : null, headers: res.headers };
}

describe("ClearNC Multi-Tenant Cloud & Team Workspace Server (v2)", () => {
  let app;
  let baseUrl;
  let port;
  let alice;
  let aliceCookie;
  let bob;
  let bobCookie;
  let charlie;
  let charlieCookie;
  let teamA;
  let teamB;

  before(async () => {
    app = createTeamServer({
      dbPath: ":memory:",
      disableRateLimit: true,
      env: {
        ORG_NAME: "ClearNC Cloud Test",
        BRAND_NAME: "Example Corp",
        BRAND_URL: "https://example.com",
        PUBLIC_ORIGIN: "https://cloud.example.com",
        SESSION_SECRET: "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
      },
    });
    await new Promise((resolve) => app.server.listen(0, "127.0.0.1", resolve));
    port = app.server.address().port;
    baseUrl = `http://127.0.0.1:${port}`;
  });

  after(async () => {
    await app.close();
  });

  it("exposes multi-tenant /api/team/config unauthenticated and gates /api/team/me", async () => {
    const cfg = await apiJson(baseUrl, "/api/team/config");
    assert.equal(cfg.status, 200);
    assert.equal(cfg.data.enabled, true);
    assert.equal(cfg.data.mode, "multi_tenant");
    assert.equal(cfg.data.provider, "password");
    assert.equal(cfg.data.orgName, "ClearNC Cloud Test");
    assert.equal(cfg.data.brandName, "Example Corp");
    assert.equal(cfg.data.brandUrl, "https://example.com");
    assert.deepEqual(cfg.data.auth, { password: true, microsoft: false, signupEnabled: true });
    assert.equal(cfg.data.loginUrl, "/auth/login");
    assert.equal(cfg.data.logoutUrl, "/auth/logout");
    assert.equal(cfg.data.devAuth, false);

    const unauth = await apiJson(baseUrl, "/api/team/me");
    assert.equal(unauth.status, 401);
  });

  it("handles email/password signup, validation, duplicate rejection, wrong password, login, and logout", async () => {
    // Reject short password
    const shortPw = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Alice", email: "alice@shop.io", password: "short" },
    });
    assert.equal(shortPw.status, 400);

    // Reject invalid email
    const badEmail = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Alice", email: "not-an-email", password: "Password123!" },
    });
    assert.equal(badEmail.status, 400);

    // Sign up Alice (uppercase email should be normalized to lowercase)
    const signA = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Alice Engineer", email: "  ALICE@Shop.IO ", password: "Password123!" },
    });
    assert.equal(signA.status, 201);
    assert.equal(signA.data.user.email, "alice@shop.io");
    assert.equal(signA.data.user.name, "Alice Engineer");
    assert.deepEqual(signA.data.teams, []);
    assert.ok(signA.cookie && signA.cookie.startsWith("clearnc_session="));
    alice = signA.data.user;
    aliceCookie = signA.cookie;

    // Duplicate email rejected with 409
    const dupA = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Alice Clone", email: "alice@shop.io", password: "AnotherPassword123!" },
    });
    assert.equal(dupA.status, 409);

    // Wrong password rejected with 401
    const badLogin = await apiJson(baseUrl, "/auth/login", {
      method: "POST",
      body: { email: "alice@shop.io", password: "WrongPassword!" },
    });
    assert.equal(badLogin.status, 401);

    // Valid login succeeds
    const goodLogin = await apiJson(baseUrl, "/auth/login", {
      method: "POST",
      body: { email: "ALICE@shop.io", password: "Password123!" },
    });
    assert.equal(goodLogin.status, 200);
    assert.equal(goodLogin.data.user.id, alice.id);
    assert.ok(goodLogin.cookie);

    // /api/team/me returns user + orgName + teams
    const me = await apiJson(baseUrl, "/api/team/me", { cookie: goodLogin.cookie });
    assert.equal(me.status, 200);
    assert.equal(me.data.user.email, "alice@shop.io");
    assert.equal(me.data.orgName, "ClearNC Cloud Test");
    assert.deepEqual(me.data.teams, []);

    // Logout clears session cookie
    const logout = await apiJson(baseUrl, "/auth/logout", { method: "POST", cookie: goodLogin.cookie });
    assert.equal(logout.status, 200);
    assert.equal(logout.data.ok, true);
    assert.ok(logout.headers.get("set-cookie").includes("Max-Age=0"));
  });

  it("supports team creation, invite links, unauthenticated preview, signup-with-invite, email-locked invite, and member management", async () => {
    // Alice creates Team A
    const createA = await apiJson(baseUrl, "/api/team/teams", {
      method: "POST",
      cookie: aliceCookie,
      body: { name: "Precision Mill Shop" },
    });
    assert.equal(createA.status, 201);
    teamA = createA.data.team;
    assert.equal(teamA.name, "Precision Mill Shop");
    assert.equal(teamA.slug, "precision-mill-shop");
    assert.equal(teamA.role, "owner");
    assert.equal(teamA.memberCount, 1);

    // Alice creates an open reusable invite link for Team A
    const invRes = await apiJson(baseUrl, `/api/team/teams/${teamA.id}/invites`, {
      method: "POST",
      cookie: aliceCookie,
      body: {},
    });
    assert.equal(invRes.status, 201);
    const openInvite = invRes.data.invite;
    assert.ok(openInvite.token);
    assert.equal(openInvite.url, `https://cloud.example.com/studio.html?invite=${openInvite.token}`);
    assert.equal(openInvite.email, null);
    assert.equal(openInvite.role, "member");

    // Unauthenticated preview works!
    const preview = await apiJson(baseUrl, `/api/team/invites/${openInvite.token}`);
    assert.equal(preview.status, 200);
    assert.equal(preview.data.valid, true);
    assert.equal(preview.data.teamId, teamA.id);
    assert.equal(preview.data.teamName, "Precision Mill Shop");
    assert.equal(preview.data.invitedBy, "Alice Engineer");
    assert.equal(preview.data.email, null);

    // Invalid token preview returns 404
    const badPreview = await apiJson(baseUrl, "/api/team/invites/nonexistent-token");
    assert.equal(badPreview.status, 404);
    assert.equal(badPreview.data.valid, false);

    // Bob signs up WITH inviteToken -> automatically joins Team A!
    const signB = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Bob Machinist", email: "bob@shop.io", password: "BobPassword123!", inviteToken: openInvite.token },
    });
    assert.equal(signB.status, 201);
    bob = signB.data.user;
    bobCookie = signB.cookie;
    assert.equal(signB.data.joinedTeam.id, teamA.id);
    assert.equal(signB.data.teams.length, 1);
    assert.equal(signB.data.teams[0].memberCount, 2);

    // Re-accepting the invite is idempotent
    const reAccept = await apiJson(baseUrl, `/api/team/invites/${openInvite.token}/accept`, {
      method: "POST",
      cookie: bobCookie,
    });
    assert.equal(reAccept.status, 200);
    assert.equal(reAccept.data.team.id, teamA.id);
    assert.equal(reAccept.data.team.memberCount, 2);

    // Sign up Charlie (separate tenant) and create Team B
    const signC = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Charlie Rival", email: "charlie@other.io", password: "CharliePassword123!" },
    });
    assert.equal(signC.status, 201);
    charlie = signC.data.user;
    charlieCookie = signC.cookie;

    const createB = await apiJson(baseUrl, "/api/team/teams", {
      method: "POST",
      cookie: charlieCookie,
      body: { name: "Rival Aerospace" },
    });
    assert.equal(createB.status, 201);
    teamB = createB.data.team;

    // Email-locked invite for dave@shop.io rejects Charlie (403)
    const lockedInv = await apiJson(baseUrl, `/api/team/teams/${teamA.id}/invites`, {
      method: "POST",
      cookie: aliceCookie,
      body: { email: "dave@shop.io" },
    });
    assert.equal(lockedInv.status, 201);
    assert.equal(lockedInv.data.invite.email, "dave@shop.io");

    const charlieStealInvite = await apiJson(baseUrl, `/api/team/invites/${lockedInv.data.invite.token}/accept`, {
      method: "POST",
      cookie: charlieCookie,
    });
    assert.equal(charlieStealInvite.status, 403);

    // Alice revokes the email-locked invite -> preview now 404
    const revoke = await apiJson(baseUrl, `/api/team/teams/${teamA.id}/invites/${lockedInv.data.invite.token}`, {
      method: "DELETE",
      cookie: aliceCookie,
    });
    assert.equal(revoke.status, 200);
    const afterRevoke = await apiJson(baseUrl, `/api/team/invites/${lockedInv.data.invite.token}`);
    assert.equal(afterRevoke.status, 404);

    // Alice lists Team A members & active invites
    const memList = await apiJson(baseUrl, `/api/team/teams/${teamA.id}/members`, { cookie: aliceCookie });
    assert.equal(memList.status, 200);
    assert.equal(memList.data.members.length, 2);
    assert.equal(memList.data.invites.length, 1);

    // Block removing last owner
    const removeSelf = await apiJson(baseUrl, `/api/team/teams/${teamA.id}/members/${alice.id}`, {
      method: "DELETE",
      cookie: aliceCookie,
    });
    assert.equal(removeSelf.status, 400);
    assert.equal(removeSelf.data.error, "cannot_remove_last_owner");

    // Non-owner Bob cannot remove Alice
    const bobKickAlice = await apiJson(baseUrl, `/api/team/teams/${teamA.id}/members/${alice.id}`, {
      method: "DELETE",
      cookie: bobCookie,
    });
    assert.equal(bobKickAlice.status, 403);
  });

  it("enforces strict cross-tenant isolation across HTTP files, members, versions, Move/Copy, and 409 Conflict + force", async () => {
    // Alice creates Personal file
    const cPersonal = await apiJson(baseUrl, "/api/team/files", {
      method: "POST",
      cookie: aliceCookie,
      body: { scope: "personal", name: "draft_valve", folder: "valves", source: "clearnc v1\n// alice personal v1" },
    });
    assert.equal(cPersonal.status, 201);
    const fileId = cPersonal.data.file.id;
    assert.equal(cPersonal.data.file.name, "draft_valve.cnc");
    assert.equal(cPersonal.data.file.scope, "personal");
    assert.equal(cPersonal.data.file.teamId, null);

    // Bob and Charlie cannot see Alice's Personal file
    const bobList0 = await apiJson(baseUrl, `/api/team/files?teamId=${teamA.id}`, { cookie: bobCookie });
    assert.equal(bobList0.status, 200);
    assert.equal(bobList0.data.personal.length, 0);
    assert.equal((await apiJson(baseUrl, `/api/team/files/personal/${fileId}`, { cookie: bobCookie })).status, 404);
    assert.equal((await apiJson(baseUrl, `/api/team/files/personal/${fileId}`, { cookie: charlieCookie })).status, 404);

    // Without teamId, shared is []
    const noTeamList = await apiJson(baseUrl, "/api/team/files", { cookie: aliceCookie });
    assert.equal(noTeamList.status, 200);
    assert.deepEqual(noTeamList.data.shared, []);
    assert.equal(noTeamList.data.teamId, null);

    // Alice moves Personal file -> Team A Shared
    const moved = await apiJson(baseUrl, `/api/team/files/personal/${fileId}/move`, {
      method: "POST",
      cookie: aliceCookie,
      body: { targetScope: "shared", targetTeamId: teamA.id, targetFolder: "released" },
    });
    assert.equal(moved.status, 200);
    assert.equal(moved.data.file.scope, "shared");
    assert.equal(moved.data.file.teamId, teamA.id);
    assert.equal(moved.data.file.folder, "released");
    assert.equal(moved.data.file.version, 2);

    // Bob (Team A member) sees it and edits it
    const bobList1 = await apiJson(baseUrl, `/api/team/files?teamId=${teamA.id}`, { cookie: bobCookie });
    assert.equal(bobList1.status, 200);
    assert.equal(bobList1.data.shared.length, 1);
    assert.equal(bobList1.data.shared[0].id, fileId);

    const bobEdit = await apiJson(baseUrl, `/api/team/files/shared/${fileId}`, {
      method: "PUT",
      cookie: bobCookie,
      body: { source: "clearnc v1\n// bob edit v3", expectedVersion: 2, note: "Added chamfer" },
    });
    assert.equal(bobEdit.status, 200);
    assert.equal(bobEdit.data.file.version, 3);
    assert.equal(bobEdit.data.file.updatedBy.name, "Bob Machinist");

    // Alice stale save -> 409 Conflict with current file
    const stale = await apiJson(baseUrl, `/api/team/files/shared/${fileId}`, {
      method: "PUT",
      cookie: aliceCookie,
      body: { source: "clearnc v1\n// alice stale", expectedVersion: 2 },
    });
    assert.equal(stale.status, 409);
    assert.equal(stale.data.error, "conflict");
    assert.equal(stale.data.current.version, 3);

    // Alice force save overrides conflict -> version 4
    const forced = await apiJson(baseUrl, `/api/team/files/shared/${fileId}`, {
      method: "PUT",
      cookie: aliceCookie,
      body: { source: "clearnc v1\n// alice forced v4", expectedVersion: 2, force: true, note: "Forced update" },
    });
    assert.equal(forced.status, 200);
    assert.equal(forced.data.file.version, 4);

    // Bob copies Team A Shared file to his Personal folder
    const copied = await apiJson(baseUrl, `/api/team/files/shared/${fileId}/copy`, {
      method: "POST",
      cookie: bobCookie,
      body: { targetScope: "personal", targetName: "bob_trial.cnc" },
    });
    assert.equal(copied.status, 201);
    assert.equal(copied.data.file.scope, "personal");
    assert.equal(copied.data.file.teamId, null);
    assert.equal(copied.data.file.version, 1);
    assert.notEqual(copied.data.file.id, fileId);

    // STRICT TENANT ISOLATION: Charlie (Team B) is BLOCKED (403) from EVERYTHING in Team A!
    assert.equal((await apiJson(baseUrl, `/api/team/files?teamId=${teamA.id}`, { cookie: charlieCookie })).status, 403);
    assert.equal((await apiJson(baseUrl, `/api/team/files/shared/${fileId}`, { cookie: charlieCookie })).status, 403);
    assert.equal(
      (
        await apiJson(baseUrl, `/api/team/files/shared/${fileId}`, {
          method: "PUT",
          cookie: charlieCookie,
          body: { source: "// pwned", force: true },
        })
      ).status,
      403
    );
    assert.equal(
      (await apiJson(baseUrl, `/api/team/files/shared/${fileId}`, { method: "DELETE", cookie: charlieCookie })).status,
      403
    );
    assert.equal(
      (
        await apiJson(baseUrl, `/api/team/files/shared/${fileId}/copy`, {
          method: "POST",
          cookie: charlieCookie,
          body: { targetScope: "personal" },
        })
      ).status,
      403
    );
    assert.equal((await apiJson(baseUrl, `/api/team/teams/${teamA.id}/members`, { cookie: charlieCookie })).status, 403);
    assert.equal(
      (await apiJson(baseUrl, `/api/team/files/shared/${fileId}/versions`, { cookie: charlieCookie })).status,
      403
    );
    assert.equal(
      (await apiJson(baseUrl, `/api/team/files/shared/${fileId}/versions/1`, { cookie: charlieCookie })).status,
      403
    );
    assert.equal(
      (
        await apiJson(baseUrl, `/api/team/files/shared/${fileId}/versions/1/restore`, {
          method: "POST",
          cookie: charlieCookie,
        })
      ).status,
      403
    );
    // Charlie cannot create a file inside Team A either
    assert.equal(
      (
        await apiJson(baseUrl, "/api/team/files", {
          method: "POST",
          cookie: charlieCookie,
          body: { scope: "shared", teamId: teamA.id, name: "intruder.cnc", source: "// no" },
        })
      ).status,
      403
    );
  });

  it("records ordered Version History, previews snapshots, restores non-destructively, and broadcasts scoped WebSocket events with zero cross-tenant leakage", async () => {
    const wsAlice = await connectTestWs(port, aliceCookie);
    const wsBob = await connectTestWs(port, bobCookie);
    const wsCharlie = await connectTestWs(port, charlieCookie);

    try {
      // Drain initial unsubscribed presence.state frames
      assert.equal((await wsAlice.nextJson()).type, "presence.state");
      assert.equal((await wsBob.nextJson()).type, "presence.state");
      assert.equal((await wsCharlie.nextJson()).type, "presence.state");

      // Ping/Pong
      wsAlice.sendJson({ type: "ping" });
      assert.equal((await wsAlice.nextJson()).type, "pong");

      // Charlie tries to subscribe to Team A -> REJECTED!
      wsCharlie.sendJson({ type: "team.subscribe", teamId: teamA.id });
      const charlieErr = await wsCharlie.nextJson();
      assert.equal(charlieErr.type, "error");
      assert.equal(charlieErr.error, "forbidden");

      // Legitimate subscriptions: Alice & Bob -> Team A; Charlie -> Team B
      wsAlice.sendJson({ type: "team.subscribe", teamId: teamA.id });
      const subA = await wsAlice.nextJson();
      assert.equal(subA.type, "presence.state");
      assert.equal(subA.teamId, teamA.id);

      wsBob.sendJson({ type: "team.subscribe", teamId: teamA.id });
      const subB = await wsBob.nextJson();
      assert.equal(subB.type, "presence.state");
      assert.equal(subB.teamId, teamA.id);

      wsCharlie.sendJson({ type: "team.subscribe", teamId: teamB.id });
      const subC = await wsCharlie.nextJson();
      assert.equal(subC.type, "presence.state");
      assert.equal(subC.teamId, teamB.id);

      // Alice creates Shared file in Team A -> Alice & Bob get file.created; Charlie gets NOTHING
      const cRes = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie: aliceCookie,
        body: {
          scope: "shared",
          teamId: teamA.id,
          name: "impeller.cnc",
          folder: "aero",
          source: "clearnc v1\n// v1 original source",
        },
      });
      assert.equal(cRes.status, 201);
      const fid = cRes.data.file.id;

      const evCreateA = await wsAlice.nextJson();
      const evCreateB = await wsBob.nextJson();
      assert.equal(evCreateA.type, "file.created");
      assert.equal(evCreateA.teamId, teamA.id);
      assert.equal(evCreateB.type, "file.created");
      assert.equal(evCreateB.file.name, "impeller.cnc");
      await wsCharlie.expectNoMessage();

      // Bob opens the Shared file -> Alice receives presence.state for Team A; Charlie gets NOTHING
      wsBob.sendJson({ type: "presence.open", scope: "shared", teamId: teamA.id, fileId: fid });
      const presA = await wsAlice.nextJson();
      const presB = await wsBob.nextJson();
      assert.equal(presA.type, "presence.state");
      assert.equal(presA.teamId, teamA.id);
      assert.equal(presA.viewers[fid][0].name, "Bob Machinist");
      assert.equal(presB.type, "presence.state");
      await wsCharlie.expectNoMessage();

      // Multiple saves build version history (v2 and v3)
      const u2 = await apiJson(baseUrl, `/api/team/files/shared/${fid}`, {
        method: "PUT",
        cookie: bobCookie,
        body: { source: "clearnc v1\n// v2 roughing pass", expectedVersion: 1, note: "Roughing pass" },
      });
      assert.equal(u2.status, 200);
      assert.equal(u2.data.file.version, 2);
      assert.equal((await wsAlice.nextJson()).type, "file.updated");
      assert.equal((await wsBob.nextJson()).type, "file.updated");

      const u3 = await apiJson(baseUrl, `/api/team/files/shared/${fid}`, {
        method: "PUT",
        cookie: aliceCookie,
        body: {
          name: "impeller_rev2.cnc",
          source: "clearnc v1\n// v3 finishing pass",
          expectedVersion: 2,
          note: "Finishing pass",
        },
      });
      assert.equal(u3.status, 200);
      assert.equal(u3.data.file.version, 3);
      assert.equal((await wsAlice.nextJson()).type, "file.updated");
      assert.equal((await wsBob.nextJson()).type, "file.updated");
      await wsCharlie.expectNoMessage();

      // List versions -> newest first [3, 2, 1]
      const vList = await apiJson(baseUrl, `/api/team/files/shared/${fid}/versions`, { cookie: bobCookie });
      assert.equal(vList.status, 200);
      assert.deepEqual(
        vList.data.versions.map((v) => v.version),
        [3, 2, 1]
      );
      assert.equal(vList.data.versions[0].note, "Finishing pass");
      assert.equal(vList.data.versions[1].note, "Roughing pass");
      assert.ok(vList.data.versions[0].sizeBytes > 0);

      // Preview v1
      const v1 = await apiJson(baseUrl, `/api/team/files/shared/${fid}/versions/1`, { cookie: bobCookie });
      assert.equal(v1.status, 200);
      assert.equal(v1.data.version.source, "clearnc v1\n// v1 original source");
      assert.equal(v1.data.version.name, "impeller.cnc");

      // 1-click Restore v1 -> creates v4 non-destructively & broadcasts live file.updated to Team A ONLY!
      const restored = await apiJson(baseUrl, `/api/team/files/shared/${fid}/versions/1/restore`, {
        method: "POST",
        cookie: bobCookie,
      });
      assert.equal(restored.status, 200);
      assert.equal(restored.data.file.version, 4);
      assert.equal(restored.data.file.name, "impeller.cnc");
      assert.equal(restored.data.file.source, "clearnc v1\n// v1 original source");

      const evRestoreA = await wsAlice.nextJson();
      const evRestoreB = await wsBob.nextJson();
      assert.equal(evRestoreA.type, "file.updated");
      assert.equal(evRestoreA.file.version, 4);
      assert.equal(evRestoreA.source, "clearnc v1\n// v1 original source");
      assert.equal(evRestoreB.type, "file.updated");
      await wsCharlie.expectNoMessage();

      // Verify version history now has [4, 3, 2, 1] with "Restored from v1"
      const vListAfter = await apiJson(baseUrl, `/api/team/files/shared/${fid}/versions`, { cookie: aliceCookie });
      assert.deepEqual(
        vListAfter.data.versions.map((v) => v.version),
        [4, 3, 2, 1]
      );
      assert.equal(vListAfter.data.versions[0].note, "Restored from v1");

      // Removing Bob from Team A evicts his WS from Team A broadcasts immediately
      const kickBob = await apiJson(baseUrl, `/api/team/teams/${teamA.id}/members/${bob.id}`, {
        method: "DELETE",
        cookie: aliceCookie,
      });
      assert.equal(kickBob.status, 200);
      const bobEvictMsg = await wsBob.nextJson();
      assert.equal(bobEvictMsg.type, "presence.state");
      assert.equal(bobEvictMsg.teamId, null);
      // Drain Alice's updated presence after Bob's eviction
      const alicePresAfterKick = await wsAlice.nextJson();
      assert.equal(alicePresAfterKick.type, "presence.state");

      // Alice deletes the file -> Alice receives file.deleted; evicted Bob and Charlie receive NOTHING
      const delRes = await apiJson(baseUrl, `/api/team/files/shared/${fid}`, {
        method: "DELETE",
        cookie: aliceCookie,
      });
      assert.equal(delRes.status, 200);
      const evDelA = await wsAlice.nextJson();
      assert.equal(evDelA.type, "file.deleted");
      assert.equal(evDelA.teamId, teamA.id);
      await wsBob.expectNoMessage();
      await wsCharlie.expectNoMessage();
    } finally {
      wsAlice.close();
      wsBob.close();
      wsCharlie.close();
    }
  });
});

describe("ClearNC Multi-Tenant Quotas, Rate Limiting & v1->v2 SQLite Migration", () => {
  it("enforces sliding-window rate limiting on /auth/signup and /auth/login", async () => {
    const app = createTeamServer({
      dbPath: ":memory:",
      disableRateLimit: false,
      rateLimit: { maxAttempts: 3, windowMs: 60_000 },
      env: {
        SESSION_SECRET: "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789",
      },
    });
    await new Promise((resolve) => app.server.listen(0, "127.0.0.1", resolve));
    const baseUrl = `http://127.0.0.1:${app.server.address().port}`;
    try {
      for (let i = 0; i < 3; i++) {
        const r = await apiJson(baseUrl, "/auth/login", {
          method: "POST",
          body: { email: "nobody@example.com", password: "wrongpassword" },
        });
        assert.equal(r.status, 401);
      }
      const blocked = await apiJson(baseUrl, "/auth/login", {
        method: "POST",
        body: { email: "nobody@example.com", password: "wrongpassword" },
      });
      assert.equal(blocked.status, 429);
      assert.equal(blocked.data.error, "rate_limited");
      assert.ok(Number(blocked.headers.get("retry-after")) >= 1);
    } finally {
      await app.close();
    }
  });

  it("enforces file size, file count, team count, and version retention quotas", async () => {
    const app = createTeamServer({
      dbPath: ":memory:",
      disableRateLimit: true,
      quotas: {
        maxFileBytes: 128,
        maxPersonalFiles: 2,
        maxSharedFilesPerTeam: 1,
        maxOwnedTeams: 1,
        maxFileVersions: 3,
      },
      env: {
        SESSION_SECRET: "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789",
      },
    });
    await new Promise((resolve) => app.server.listen(0, "127.0.0.1", resolve));
    const baseUrl = `http://127.0.0.1:${app.server.address().port}`;
    try {
      const sign = await apiJson(baseUrl, "/auth/signup", {
        method: "POST",
        body: { name: "Quota User", email: "quota@shop.io", password: "Password123!" },
      });
      const cookie = sign.cookie;

      // File size > 128 bytes -> 413
      const big = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie,
        body: { scope: "personal", name: "big.cnc", source: "x".repeat(200) },
      });
      assert.equal(big.status, 413);

      // Create 2 personal files (ok), 3rd -> 403 quota_exceeded
      const f1 = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie,
        body: { scope: "personal", name: "p1.cnc", source: "// 1" },
      });
      assert.equal(f1.status, 201);
      const f2 = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie,
        body: { scope: "personal", name: "p2.cnc", source: "// 2" },
      });
      assert.equal(f2.status, 201);
      const f3 = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie,
        body: { scope: "personal", name: "p3.cnc", source: "// 3" },
      });
      assert.equal(f3.status, 403);
      assert.equal(f3.data.error, "quota_exceeded");

      // Version retention pruning (maxFileVersions = 3): save 4 updates -> total 5 versions, only [5, 4, 3] retained
      for (let v = 2; v <= 5; v++) {
        const up = await apiJson(baseUrl, `/api/team/files/personal/${f1.data.file.id}`, {
          method: "PUT",
          cookie,
          body: { source: `// v${v}`, expectedVersion: v - 1 },
        });
        assert.equal(up.status, 200);
      }
      const vers = await apiJson(baseUrl, `/api/team/files/personal/${f1.data.file.id}/versions`, { cookie });
      assert.deepEqual(
        vers.data.versions.map((v) => v.version),
        [5, 4, 3]
      );

      // Owned teams quota (maxOwnedTeams = 1)
      const t1 = await apiJson(baseUrl, "/api/team/teams", { method: "POST", cookie, body: { name: "Team 1" } });
      assert.equal(t1.status, 201);
      const t2 = await apiJson(baseUrl, "/api/team/teams", { method: "POST", cookie, body: { name: "Team 2" } });
      assert.equal(t2.status, 403);
      assert.equal(t2.data.error, "quota_exceeded");
    } finally {
      await app.close();
    }
  });

  it("cleanly migrates an existing v1 SQLite database missing team_id without losing existing files", async () => {
    const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), "clearnc-v1-mig-"));
    const dbPath = path.join(tmpDir, "legacy.db");
    try {
      // Seed a legacy v1 schema without team_id
      const legacy = new DatabaseSync(dbPath);
      legacy.exec(`
        CREATE TABLE team_files (
          id TEXT PRIMARY KEY,
          scope TEXT NOT NULL CHECK (scope IN ('personal', 'shared')),
          owner_id TEXT,
          folder TEXT NOT NULL DEFAULT '',
          name TEXT NOT NULL,
          source TEXT NOT NULL,
          flavor TEXT,
          material TEXT,
          version INTEGER NOT NULL DEFAULT 1,
          created_by_json TEXT NOT NULL,
          updated_by_json TEXT NOT NULL,
          created_at TEXT NOT NULL,
          updated_at TEXT NOT NULL
        );
      `);
      legacy
        .prepare(
          `INSERT INTO team_files (id, scope, owner_id, folder, name, source, version, created_by_json, updated_by_json, created_at, updated_at)
           VALUES ('legacy-1', 'personal', 'dev:legacy@shop.local', '', 'old_part.cnc', '// legacy', 1, '{}', '{}', '2026-01-01T00:00:00Z', '2026-01-01T00:00:00Z')`
        )
        .run();
      legacy.close();

      // Open with v2 server -> must migrate cleanly and preserve legacy personal file
      const app = createTeamServer({
        dbPath,
        disableRateLimit: true,
        env: {
          DEV_AUTH: "true",
          SESSION_SECRET: "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789",
        },
      });
      await new Promise((resolve) => app.server.listen(0, "127.0.0.1", resolve));
      const baseUrl = `http://127.0.0.1:${app.server.address().port}`;
      try {
        const cols = app.db.prepare("PRAGMA table_info(team_files)").all();
        assert.ok(cols.some((c) => c.name === "team_id"));

        const devRes = await fetch(`${baseUrl}/auth/dev-login`, {
          method: "POST",
          headers: { "Content-Type": "application/json", Accept: "application/json" },
          body: JSON.stringify({ email: "legacy@shop.local", name: "Legacy Dev" }),
        });
        assert.equal(devRes.status, 200);
        const devCookie = devRes.headers.get("set-cookie").split(";")[0];

        const files = await apiJson(baseUrl, "/api/team/files", { cookie: devCookie });
        assert.equal(files.status, 200);
        assert.equal(files.data.personal.length, 1);
        assert.equal(files.data.personal[0].id, "legacy-1");
        assert.equal(files.data.personal[0].name, "old_part.cnc");
      } finally {
        await app.close();
      }
    } finally {
      fs.rmSync(tmpDir, { recursive: true, force: true });
    }
  });
});
