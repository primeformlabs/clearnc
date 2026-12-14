import { describe, it, before, after } from "node:test";
import assert from "node:assert/strict";
import net from "node:net";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { randomBytes, createHash } from "node:crypto";
import { DatabaseSync } from "node:sqlite";
import { createTeamServer } from "../src/server.mjs";
import { computeAcceptKey, WS_GUID } from "../src/ws-lite.mjs";

const RFC6455_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";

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
        const expectedAccept = createHash("sha1")
          .update(key + RFC6455_GUID)
          .digest("base64");
        const acceptLine = headStr
          .split("\r\n")
          .find((l) => l.toLowerCase().startsWith("sec-websocket-accept:"));
        const actualAccept = acceptLine ? acceptLine.split(":").slice(1).join(":").trim() : "";
        if (actualAccept !== expectedAccept) {
          reject(new Error(`Invalid RFC 6455 Sec-WebSocket-Accept: got "${actualAccept}", expected "${expectedAccept}"`));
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
        assert.ok(cols.some((c) => c.name === "deleted_at"));
        assert.ok(cols.some((c) => c.name === "locked_by"));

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

  it("cleanly migrates legacy v2 team_members CHECK constraint to support admin and viewer roles", async () => {
    const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), "clearnc-v2-rbac-mig-"));
    const dbPath = path.join(tmpDir, "v2.db");
    try {
      const legacy = new DatabaseSync(dbPath);
      legacy.exec(`
        CREATE TABLE team_members (
          team_id TEXT NOT NULL,
          user_id TEXT NOT NULL,
          role TEXT NOT NULL CHECK (role IN ('owner', 'member')),
          joined_at TEXT NOT NULL,
          PRIMARY KEY (team_id, user_id)
        );
        INSERT INTO team_members (team_id, user_id, role, joined_at)
        VALUES ('t1', 'u1', 'owner', '2026-01-01T00:00:00Z');
      `);
      legacy.close();

      const app = createTeamServer({
        dbPath,
        disableRateLimit: true,
        env: { SESSION_SECRET: "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789" },
      });
      try {
        app.db
          .prepare("INSERT INTO team_members (team_id, user_id, role, joined_at) VALUES ('t1', 'u2', 'admin', '2026-01-02T00:00:00Z')")
          .run();
        app.db
          .prepare("INSERT INTO team_members (team_id, user_id, role, joined_at) VALUES ('t1', 'u3', 'viewer', '2026-01-03T00:00:00Z')")
          .run();
        const rows = app.db.prepare("SELECT user_id, role FROM team_members WHERE team_id = 't1' ORDER BY user_id").all();
        assert.deepEqual(
          rows.map((r) => [r.user_id, r.role]),
          [
            ["u1", "owner"],
            ["u2", "admin"],
            ["u3", "viewer"],
          ]
        );
      } finally {
        await app.close();
      }
    } finally {
      fs.rmSync(tmpDir, { recursive: true, force: true });
    }
  });
});

function connectNativeWs(port, cookie, query = "") {
  return new Promise((resolve, reject) => {
    const ws = new WebSocket(`ws://127.0.0.1:${port}/api/team/ws${query}`, {
      headers: { Cookie: cookie },
    });
    const messages = [];
    const waiters = [];
    let opened = false;

    ws.addEventListener("open", () => {
      opened = true;
      resolve({
        ws,
        sendJson: (obj) => ws.send(JSON.stringify(obj)),
        nextJson: (timeoutMs = 2500) =>
          new Promise((res, rej) => {
            if (messages.length > 0) return res(messages.shift());
            const t = setTimeout(() => rej(new Error("Timed out waiting for native WS message")), timeoutMs);
            waiters.push((m) => {
              clearTimeout(t);
              res(m);
            });
          }),
        nextOfType: (type, timeoutMs = 2500) =>
          new Promise((res, rej) => {
            const idx = messages.findIndex((m) => m.type === type);
            if (idx !== -1) return res(messages.splice(idx, 1)[0]);
            const deadline = Date.now() + timeoutMs;
            const check = () => {
              const rem = deadline - Date.now();
              if (rem <= 0) return rej(new Error(`Timed out waiting for WS message type="${type}"`));
              const t = setTimeout(() => rej(new Error(`Timed out waiting for WS message type="${type}"`)), rem);
              waiters.push((m) => {
                clearTimeout(t);
                if (m.type === type) res(m);
                else check();
              });
            };
            check();
          }),
        close: () => {
          try {
            ws.close();
          } catch {
            // ignore
          }
        },
      });
    });

    ws.addEventListener("message", (ev) => {
      try {
        const parsed = JSON.parse(String(ev.data));
        if (waiters.length > 0) waiters.shift()(parsed);
        else messages.push(parsed);
      } catch {
        // ignore
      }
    });

    ws.addEventListener("error", (ev) => {
      if (!opened) reject(new Error(`Native WebSocket failed to connect: ${ev?.message || "handshake error"}`));
    });
  });
}

describe("Issue #60 — RFC 6455 WS Live Sync, Folders, Trash, Edit Locks, RBAC, Collision-Safe Copy & Team Cribs", () => {
  let app;
  let baseUrl;
  let port;
  let owner, ownerCookie;
  let admin, adminCookie;
  let member, memberCookie;
  let viewer, viewerCookie;
  let outsider, outsiderCookie;
  let team;

  before(async () => {
    app = createTeamServer({
      dbPath: ":memory:",
      disableRateLimit: true,
      env: {
        ORG_NAME: "ClearNC Collab Test",
        PUBLIC_ORIGIN: "https://clearnc.test",
        SESSION_SECRET: "fedcba9876543210fedcba9876543210fedcba9876543210fedcba9876543210",
      },
    });
    await new Promise((resolve) => app.server.listen(0, "127.0.0.1", resolve));
    port = app.server.address().port;
    baseUrl = `http://127.0.0.1:${port}`;

    // Create users
    const sOwner = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Owner Uma", email: "owner@collab.io", password: "Password123!" },
    });
    owner = sOwner.data.user;
    ownerCookie = sOwner.cookie;

    const tRes = await apiJson(baseUrl, "/api/team/teams", {
      method: "POST",
      cookie: ownerCookie,
      body: { name: "Shop Floor Alpha" },
    });
    team = tRes.data.team;

    const sOutsider = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Outsider Zoe", email: "outsider@other.io", password: "Password123!" },
    });
    outsider = sOutsider.data.user;
    outsiderCookie = sOutsider.cookie;
  });

  after(async () => {
    await app.close();
  });

  it("matches the RFC 6455 §1.3 Sec-WebSocket-Accept test vector and accepts native Node WebSocket clients", async () => {
    assert.equal(WS_GUID, "258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
    assert.equal(computeAcceptKey("dGhlIHNhbXBsZSBub25jZQ=="), "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");

    // Connect a real WHATWG/Node native WebSocket client (validates strict RFC 6455 handshake)
    const wsOwner = await connectNativeWs(port, ownerCookie, `?teamId=${team.id}`);
    try {
      const initial = await wsOwner.nextJson();
      assert.equal(initial.type, "presence.state");
      assert.equal(initial.teamId, team.id);

      wsOwner.sendJson({ type: "ping" });
      const pong = await wsOwner.nextJson();
      assert.equal(pong.type, "pong");

      // Create shared file & verify native WebSocket receives live file.created + file.updated with full metadata & content
      const created = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie: ownerCookie,
        body: { scope: "shared", teamId: team.id, name: "bracket.cnc", folder: "fixtures", source: "// v1\n" },
      });
      assert.equal(created.status, 201);
      const evCreated = await wsOwner.nextOfType("file.created");
      assert.equal(evCreated.file.name, "bracket.cnc");
      assert.equal(evCreated.teamId, team.id);

      const updated = await apiJson(baseUrl, `/api/team/files/shared/${created.data.file.id}`, {
        method: "PUT",
        cookie: ownerCookie,
        body: { source: "// v2 live sync\n", expectedVersion: 1, note: "Tighten pocket tolerance" },
      });
      assert.equal(updated.status, 200);
      const evUpdated = await wsOwner.nextOfType("file.updated");
      assert.equal(evUpdated.id, created.data.file.id);
      assert.equal(evUpdated.version, 2);
      assert.equal(evUpdated.updatedByName, "Owner Uma");
      assert.equal(evUpdated.note, "Tighten pocket tolerance");
      assert.equal(evUpdated.source, "// v2 live sync\n");
      assert.equal(evUpdated.content, "// v2 live sync\n");
    } finally {
      wsOwner.close();
    }
  });

  it("evicts dead/unresponsive WebSocket sockets via server-side ping/pong heartbeat while keeping live clients open", async () => {
    const hbApp = createTeamServer({
      dbPath: ":memory:",
      disableRateLimit: true,
      wsHeartbeatIntervalMs: 100,
      env: { SESSION_SECRET: "1111222233334444555566667777888811112222333344445555666677778888" },
    });
    await new Promise((resolve) => hbApp.server.listen(0, "127.0.0.1", resolve));
    const hbPort = hbApp.server.address().port;
    const hbBase = `http://127.0.0.1:${hbPort}`;
    try {
      const s = await apiJson(hbBase, "/auth/signup", {
        method: "POST",
        body: { name: "HB User", email: "hb@shop.io", password: "Password123!" },
      });
      const cookie = s.cookie;

      // Live native WebSocket (responds to RFC 6455 pings automatically)
      const liveWs = await connectNativeWs(hbPort, cookie);
      await liveWs.nextJson(); // initial presence.state

      // Zombie raw TCP WS client that never sends pong
      const zombieWs = await connectTestWs(hbPort, cookie);
      await zombieWs.nextJson(); // initial presence.state

      assert.equal(hbApp.sockets.size, 2);

      // Wait ~380ms (> 3 heartbeat intervals): zombie evicted, live stays connected!
      await new Promise((r) => setTimeout(r, 380));
      assert.equal(hbApp.sockets.size, 1);

      liveWs.sendJson({ type: "ping" });
      assert.equal((await liveWs.nextJson()).type, "pong");

      liveWs.close();
      zombieWs.close();
    } finally {
      await hbApp.close();
    }
  });

  it("enforces full RBAC (owner, admin, member, viewer) on invites, role updates, and shared writes", async () => {
    // Owner invites Admin, Member, Viewer
    const invAdmin = await apiJson(baseUrl, `/api/team/teams/${team.id}/invites`, {
      method: "POST",
      cookie: ownerCookie,
      body: { role: "admin" },
    });
    assert.equal(invAdmin.status, 201);
    assert.equal(invAdmin.data.invite.role, "admin");

    const invMember = await apiJson(baseUrl, `/api/team/teams/${team.id}/invites`, {
      method: "POST",
      cookie: ownerCookie,
      body: { role: "member" },
    });
    assert.equal(invMember.status, 201);

    const invViewer = await apiJson(baseUrl, `/api/team/teams/${team.id}/invites`, {
      method: "POST",
      cookie: ownerCookie,
      body: { role: "viewer" },
    });
    assert.equal(invViewer.status, 201);
    assert.equal(invViewer.data.invite.role, "viewer");

    const sAdmin = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Admin Raj", email: "admin@collab.io", password: "Password123!", inviteToken: invAdmin.data.invite.token },
    });
    admin = sAdmin.data.user;
    adminCookie = sAdmin.cookie;
    assert.equal(sAdmin.data.joinedTeam.role, "admin");

    const sMember = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Member Ben", email: "member@collab.io", password: "Password123!", inviteToken: invMember.data.invite.token },
    });
    member = sMember.data.user;
    memberCookie = sMember.cookie;
    assert.equal(sMember.data.joinedTeam.role, "member");

    const sViewer = await apiJson(baseUrl, "/auth/signup", {
      method: "POST",
      body: { name: "Viewer Op", email: "viewer@collab.io", password: "Password123!", inviteToken: invViewer.data.invite.token },
    });
    viewer = sViewer.data.user;
    viewerCookie = sViewer.cookie;
    assert.equal(sViewer.data.joinedTeam.role, "viewer");

    // Admin can create member/viewer/admin invites, but NOT owner invites
    const adminInvViewer = await apiJson(baseUrl, `/api/team/teams/${team.id}/invites`, {
      method: "POST",
      cookie: adminCookie,
      body: { role: "viewer" },
    });
    assert.equal(adminInvViewer.status, 201);
    const adminInvOwner = await apiJson(baseUrl, `/api/team/teams/${team.id}/invites`, {
      method: "POST",
      cookie: adminCookie,
      body: { role: "owner" },
    });
    assert.equal(adminInvOwner.status, 403);

    // Member & Viewer cannot create invites
    assert.equal(
      (await apiJson(baseUrl, `/api/team/teams/${team.id}/invites`, { method: "POST", cookie: memberCookie, body: {} })).status,
      403
    );
    assert.equal(
      (await apiJson(baseUrl, `/api/team/teams/${team.id}/invites`, { method: "POST", cookie: viewerCookie, body: {} })).status,
      403
    );

    // Role update via BOTH nested route and shorthand PATCH /api/team/members/:userId/role
    const promoteToAdmin = await apiJson(baseUrl, `/api/team/members/${member.id}/role`, {
      method: "PATCH",
      cookie: adminCookie,
      body: { teamId: team.id, role: "admin" },
    });
    assert.equal(promoteToAdmin.status, 200);
    assert.equal(promoteToAdmin.data.member.role, "admin");

    const demoteBack = await apiJson(baseUrl, `/api/team/teams/${team.id}/members/${member.id}/role`, {
      method: "PATCH",
      cookie: adminCookie,
      body: { role: "member" },
    });
    assert.equal(demoteBack.status, 200);
    assert.equal(demoteBack.data.member.role, "member");

    // Admin cannot promote anyone to owner or demote owner
    assert.equal(
      (await apiJson(baseUrl, `/api/team/members/${member.id}/role`, {
        method: "PATCH",
        cookie: adminCookie,
        body: { teamId: team.id, role: "owner" },
      })).status,
      403
    );
    assert.equal(
      (await apiJson(baseUrl, `/api/team/members/${owner.id}/role`, {
        method: "PATCH",
        cookie: adminCookie,
        body: { teamId: team.id, role: "admin" },
      })).status,
      403
    );

    // Last-owner guard blocks owner from demoting themselves
    const demoteLastOwner = await apiJson(baseUrl, `/api/team/members/${owner.id}/role`, {
      method: "PATCH",
      cookie: ownerCookie,
      body: { teamId: team.id, role: "admin" },
    });
    assert.equal(demoteLastOwner.status, 400);
    assert.equal(demoteLastOwner.data.error, "cannot_demote_last_owner");

    // Viewer can read shared files & copy shared -> personal, but CANNOT write/delete/folder/lock/crib in shared
    const listAsViewer = await apiJson(baseUrl, `/api/team/files?teamId=${team.id}`, { cookie: viewerCookie });
    assert.equal(listAsViewer.status, 200);
    assert.ok(listAsViewer.data.shared.length >= 1);
    const sharedFileId = listAsViewer.data.shared[0].id;

    const viewerCopyPersonal = await apiJson(baseUrl, `/api/team/files/shared/${sharedFileId}/copy`, {
      method: "POST",
      cookie: viewerCookie,
      body: { targetScope: "personal" },
    });
    assert.equal(viewerCopyPersonal.status, 201);

    assert.equal(
      (await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie: viewerCookie,
        body: { scope: "shared", teamId: team.id, name: "nope.cnc", source: "// no" },
      })).status,
      403
    );
    assert.equal(
      (await apiJson(baseUrl, `/api/team/files/shared/${sharedFileId}`, {
        method: "PUT",
        cookie: viewerCookie,
        body: { source: "// hacked" },
      })).status,
      403
    );
    assert.equal(
      (await apiJson(baseUrl, `/api/team/files/shared/${sharedFileId}`, {
        method: "DELETE",
        cookie: viewerCookie,
      })).status,
      403
    );
    assert.equal(
      (await apiJson(baseUrl, `/api/team/files/shared/${sharedFileId}/lock`, {
        method: "POST",
        cookie: viewerCookie,
        body: {},
      })).status,
      403
    );
    assert.equal(
      (await apiJson(baseUrl, "/api/team/folders", {
        method: "POST",
        cookie: viewerCookie,
        body: { scope: "shared", teamId: team.id, path: "denied" },
      })).status,
      403
    );
  });

  it("generates collision-safe names on copy when targetName is omitted", async () => {
    const f = await apiJson(baseUrl, "/api/team/files", {
      method: "POST",
      cookie: memberCookie,
      body: { scope: "personal", name: "part.cnc", folder: "copies", source: "// base" },
    });
    assert.equal(f.status, 201);

    const c1 = await apiJson(baseUrl, `/api/team/files/personal/${f.data.file.id}/copy`, {
      method: "POST",
      cookie: memberCookie,
      body: { targetScope: "personal", targetFolder: "copies" },
    });
    assert.equal(c1.status, 201);
    assert.equal(c1.data.file.name, "part (copy).cnc");

    const c2 = await apiJson(baseUrl, `/api/team/files/personal/${f.data.file.id}/copy`, {
      method: "POST",
      cookie: memberCookie,
      body: { targetScope: "personal", targetFolder: "copies" },
    });
    assert.equal(c2.status, 201);
    assert.equal(c2.data.file.name, "part (copy 2).cnc");

    const c3 = await apiJson(baseUrl, `/api/team/files/personal/${c1.data.file.id}/copy`, {
      method: "POST",
      cookie: memberCookie,
      body: { targetScope: "personal", targetFolder: "copies" },
    });
    assert.equal(c3.status, 201);
    assert.equal(c3.data.file.name, "part (copy 3).cnc");
  });

  it("supports persistent folders (empty folders, nested rename, cross-scope move, delete modes) with live WS events", async () => {
    const wsOwner = await connectNativeWs(port, ownerCookie, `?teamId=${team.id}`);
    const wsMember = await connectNativeWs(port, memberCookie, `?teamId=${team.id}`);
    try {
      await wsOwner.nextJson();
      await wsMember.nextJson();

      // Create nested empty shared folder aero/blades/op1 -> creates all parent prefixes
      const cf = await apiJson(baseUrl, "/api/team/folders", {
        method: "POST",
        cookie: ownerCookie,
        body: { scope: "shared", teamId: team.id, path: "aero/blades/op1" },
      });
      assert.equal(cf.status, 201);
      assert.equal(cf.data.folder.path, "aero/blades/op1");
      assert.deepEqual(
        cf.data.folders.map((x) => x.path),
        ["aero", "aero/blades", "aero/blades/op1"]
      );
      const evFolderCreated = await wsMember.nextOfType("folder.created");
      assert.equal(evFolderCreated.folder.path, "aero/blades/op1");

      // GET /api/team/files lists empty folders + implicit folders
      const list1 = await apiJson(baseUrl, `/api/team/files?teamId=${team.id}`, { cookie: memberCookie });
      const sharedFolderPaths = list1.data.folders.filter((x) => x.scope === "shared").map((x) => x.path);
      assert.ok(sharedFolderPaths.includes("aero"));
      assert.ok(sharedFolderPaths.includes("aero/blades"));
      assert.ok(sharedFolderPaths.includes("aero/blades/op1"));

      // Put a file inside aero/blades/op1
      const fOp1 = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie: memberCookie,
        body: { scope: "shared", teamId: team.id, name: "blade_op1.cnc", folder: "aero/blades/op1", source: "// op1" },
      });
      assert.equal(fOp1.status, 201);
      await wsOwner.nextOfType("file.created");

      // Rename aero/blades -> aero/impellers (must move nested child folder + file atomically)
      const ren = await apiJson(baseUrl, "/api/team/folders/rename", {
        method: "POST",
        cookie: ownerCookie,
        body: { scope: "shared", teamId: team.id, oldPath: "aero/blades", newPath: "aero/impellers" },
      });
      assert.equal(ren.status, 200);
      assert.equal(ren.data.movedFileCount, 1);
      assert.equal(ren.data.files[0].folder, "aero/impellers/op1");

      const evFolderUpdated = await wsMember.nextOfType("folder.updated");
      assert.equal(evFolderUpdated.oldPath, "aero/blades");
      assert.equal(evFolderUpdated.newPath, "aero/impellers");

      // Cross-scope folder move: Shared aero/impellers -> Owner's Personal imported/impellers
      const xMove = await apiJson(baseUrl, "/api/team/folders/rename", {
        method: "POST",
        cookie: ownerCookie,
        body: {
          scope: "shared",
          teamId: team.id,
          oldPath: "aero/impellers",
          newPath: "imported/impellers",
          targetScope: "personal",
        },
      });
      assert.equal(xMove.status, 200);
      assert.equal(xMove.data.scope, "personal");
      assert.equal(xMove.data.files[0].scope, "personal");
      assert.equal(xMove.data.files[0].folder, "imported/impellers/op1");

      const evMemberDeleted = await wsMember.nextOfType("folder.deleted");
      assert.equal(evMemberDeleted.path, "aero/impellers");
      assert.equal(evMemberDeleted.mode, "move");

      // Delete personal folder with mode='move_to_parent'
      const delMoveUp = await apiJson(baseUrl, "/api/team/folders", {
        method: "DELETE",
        cookie: ownerCookie,
        body: { scope: "personal", path: "imported/impellers", mode: "move_to_parent" },
      });
      assert.equal(delMoveUp.status, 200);
      assert.equal(delMoveUp.data.parentPath, "imported");
      assert.equal(delMoveUp.data.affectedFileIds.length, 1);

      const ownerFilesAfter = await apiJson(baseUrl, `/api/team/files?teamId=${team.id}`, { cookie: ownerCookie });
      const movedUpFile = ownerFilesAfter.data.personal.find((x) => x.id === fOp1.data.file.id);
      assert.equal(movedUpFile.folder, "imported");

      // Delete personal folder 'imported' with mode='trash' -> soft-deletes file to Trash
      const delTrash = await apiJson(baseUrl, "/api/team/folders", {
        method: "DELETE",
        cookie: ownerCookie,
        body: { scope: "personal", path: "imported", mode: "trash" },
      });
      assert.equal(delTrash.status, 200);
      assert.equal(delTrash.data.mode, "trash");

      const trashList = await apiJson(baseUrl, `/api/team/trash?teamId=${team.id}`, { cookie: ownerCookie });
      assert.ok(trashList.data.personal.some((x) => x.id === fOp1.data.file.id));
    } finally {
      wsOwner.close();
      wsMember.close();
    }
  });

  it("supports Trash soft-delete preserving versions, restore, permanent purge, and clears presence on delete/move", async () => {
    const wsOwner = await connectNativeWs(port, ownerCookie, `?teamId=${team.id}`);
    const wsMember = await connectNativeWs(port, memberCookie, `?teamId=${team.id}`);
    try {
      await wsOwner.nextJson();
      await wsMember.nextJson();

      const cf = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie: ownerCookie,
        body: { scope: "shared", teamId: team.id, name: "housing.cnc", folder: "castings", source: "// v1" },
      });
      const fid = cf.data.file.id;
      await wsOwner.nextOfType("file.created");
      await wsMember.nextOfType("file.created");

      // Add v2 so we can verify version history survives soft-delete + restore!
      await apiJson(baseUrl, `/api/team/files/shared/${fid}`, {
        method: "PUT",
        cookie: memberCookie,
        body: { source: "// v2", expectedVersion: 1, note: "Second rev" },
      });
      await wsOwner.nextOfType("file.updated");
      await wsMember.nextOfType("file.updated");

      // Member opens and edits file -> presence.state shows editing: true, line: 12
      wsMember.sendJson({ type: "presence.editing", scope: "shared", teamId: team.id, fileId: fid, editing: true, line: 12 });
      const presEdit = await wsOwner.nextOfType("presence.state");
      assert.equal(presEdit.viewers[fid][0].name, "Member Ben");
      assert.equal(presEdit.viewers[fid][0].editing, true);
      assert.equal(presEdit.viewers[fid][0].line, 12);
      await wsMember.nextOfType("presence.state");

      // Soft-delete shared file -> clears presence & moves to Trash
      const softDel = await apiJson(baseUrl, `/api/team/files/shared/${fid}`, {
        method: "DELETE",
        cookie: ownerCookie,
      });
      assert.equal(softDel.status, 200);
      assert.equal(softDel.data.trashed, true);
      const evDel = await wsOwner.nextOfType("file.deleted");
      assert.equal(evDel.id, fid);
      assert.equal(evDel.trashed, true);
      const presAfterDel = await wsOwner.nextOfType("presence.state");
      assert.equal(presAfterDel.viewers[fid], undefined);

      // File is gone from active list, present in Trash
      assert.equal((await apiJson(baseUrl, `/api/team/files/shared/${fid}`, { cookie: ownerCookie })).status, 404);
      const trash = await apiJson(baseUrl, `/api/team/trash?teamId=${team.id}`, { cookie: memberCookie });
      const trashedItem = trash.data.shared.find((x) => x.id === fid);
      assert.ok(trashedItem);
      assert.equal(trashedItem.deletedByName, "Owner Uma");

      // Restore from Trash -> broadcasts file.created, preserves all 2 versions!
      const restored = await apiJson(baseUrl, `/api/team/trash/shared/${fid}/restore`, {
        method: "POST",
        cookie: memberCookie,
      });
      assert.equal(restored.status, 200);
      assert.equal(restored.data.file.id, fid);
      const evRestored = await wsOwner.nextOfType("file.created");
      assert.equal(evRestored.file.id, fid);

      const vers = await apiJson(baseUrl, `/api/team/files/shared/${fid}/versions`, { cookie: ownerCookie });
      assert.deepEqual(
        vers.data.versions.map((v) => v.version),
        [2, 1]
      );

      // Open again and move OUT of shared -> personal: presence MUST clear!
      wsMember.sendJson({ type: "presence.open", scope: "shared", teamId: team.id, fileId: fid, editing: true, line: 5 });
      const presReopen = await wsOwner.nextOfType("presence.state");
      assert.equal(presReopen.viewers[fid][0].editing, true);

      const movedOut = await apiJson(baseUrl, `/api/team/files/shared/${fid}/move`, {
        method: "POST",
        cookie: ownerCookie,
        body: { targetScope: "personal", targetFolder: "archived" },
      });
      assert.equal(movedOut.status, 200);
      const presAfterMoveOut = await wsOwner.nextOfType("presence.state");
      assert.equal(presAfterMoveOut.viewers[fid], undefined);

      // Soft-delete personal file then permanently purge from Trash
      await apiJson(baseUrl, `/api/team/files/personal/${fid}`, { method: "DELETE", cookie: ownerCookie });
      const purge = await apiJson(baseUrl, `/api/team/trash/personal/${fid}`, { method: "DELETE", cookie: ownerCookie });
      assert.equal(purge.status, 200);
      assert.equal(purge.data.permanent, true);
      const trashAfterPurge = await apiJson(baseUrl, `/api/team/trash?teamId=${team.id}`, { cookie: ownerCookie });
      assert.ok(!trashAfterPurge.data.personal.some((x) => x.id === fid));
    } finally {
      wsOwner.close();
      wsMember.close();
    }
  });

  it("enforces Soft Edit Lock / Check-Out (423 Locked, lock holder write, admin/owner force-unlock) and broadcasts WS file.lock", async () => {
    const wsOwner = await connectNativeWs(port, ownerCookie, `?teamId=${team.id}`);
    const wsAdmin = await connectNativeWs(port, adminCookie, `?teamId=${team.id}`);
    try {
      await wsOwner.nextJson();
      await wsAdmin.nextJson();

      const cf = await apiJson(baseUrl, "/api/team/files", {
        method: "POST",
        cookie: ownerCookie,
        body: { scope: "shared", teamId: team.id, name: "safety_part.cnc", source: "// locked test v1" },
      });
      const fid = cf.data.file.id;
      await wsOwner.nextOfType("file.created");
      await wsAdmin.nextOfType("file.created");

      // Member locks file
      const lockRes = await apiJson(baseUrl, `/api/team/files/shared/${fid}/lock`, {
        method: "POST",
        cookie: memberCookie,
        body: {},
      });
      assert.equal(lockRes.status, 200);
      assert.equal(lockRes.data.file.lockedBy, member.id);
      assert.equal(lockRes.data.file.lockedByName, "Member Ben");

      const evLock = await wsOwner.nextOfType("file.lock");
      assert.equal(evLock.fileId, fid);
      assert.equal(evLock.lockedBy, member.id);
      assert.equal(evLock.lockedByName, "Member Ben");

      // Member (lock holder) CAN edit normally
      const holderPut = await apiJson(baseUrl, `/api/team/files/shared/${fid}`, {
        method: "PUT",
        cookie: memberCookie,
        body: { source: "// member edit v2", expectedVersion: 1 },
      });
      assert.equal(holderPut.status, 200);

      // Owner normal PUT without forceUnlock -> 423 Locked
      const blockedPut = await apiJson(baseUrl, `/api/team/files/shared/${fid}`, {
        method: "PUT",
        cookie: ownerCookie,
        body: { source: "// owner conflict", expectedVersion: 2 },
      });
      assert.equal(blockedPut.status, 423);
      assert.equal(blockedPut.data.error, "file_locked");
      assert.equal(blockedPut.data.lockedBy, member.id);

      // Admin unlocks without force -> 403; WITH force: true -> 200 + WS file.lock null
      const noForceUnlock = await apiJson(baseUrl, `/api/team/files/shared/${fid}/unlock`, {
        method: "POST",
        cookie: adminCookie,
        body: {},
      });
      assert.equal(noForceUnlock.status, 403);

      const forceUnlock = await apiJson(baseUrl, `/api/team/files/shared/${fid}/unlock`, {
        method: "POST",
        cookie: adminCookie,
        body: { force: true },
      });
      assert.equal(forceUnlock.status, 200);
      assert.equal(forceUnlock.data.file.lockedBy, null);
      const evUnlock = await wsOwner.nextOfType("file.lock");
      assert.equal(evUnlock.lockedBy, null);
      assert.equal(evUnlock.lock, null);

      // Lock again by Member, then Owner saves with forceUnlock: true -> succeeds & clears lock
      await apiJson(baseUrl, `/api/team/files/shared/${fid}/lock`, { method: "POST", cookie: memberCookie, body: {} });
      const overridePut = await apiJson(baseUrl, `/api/team/files/shared/${fid}`, {
        method: "PUT",
        cookie: ownerCookie,
        body: { source: "// owner force unlock v3", expectedVersion: 2, forceUnlock: true },
      });
      assert.equal(overridePut.status, 200);
      assert.equal(overridePut.data.file.lockedBy, null);
    } finally {
      wsOwner.close();
      wsAdmin.close();
    }
  });

  it("syncs Shared Team Tool Cribs via GET/PUT /api/team/cribs with RBAC, tenant isolation, and live WS crib.updated", async () => {
    const wsOwner = await connectNativeWs(port, ownerCookie, `?teamId=${team.id}`);
    const wsOutsider = await connectNativeWs(port, outsiderCookie);
    try {
      await wsOwner.nextJson();
      await wsOutsider.nextJson();

      // Initially empty
      const crib0 = await apiJson(baseUrl, `/api/team/cribs?teamId=${team.id}`, { cookie: viewerCookie });
      assert.equal(crib0.status, 200);
      assert.equal(crib0.data.crib, null);

      // Outsider blocked
      assert.equal((await apiJson(baseUrl, `/api/team/cribs?teamId=${team.id}`, { cookie: outsiderCookie })).status, 403);

      // Viewer cannot PUT
      assert.equal(
        (await apiJson(baseUrl, "/api/team/cribs", {
          method: "PUT",
          cookie: viewerCookie,
          body: { teamId: team.id, crib: { tools: [] } },
        })).status,
        403
      );

      // Member updates crib -> persisted & broadcasts WS crib.updated
      const sampleCrib = {
        version: 1,
        tools: [{ pocket: 1, name: "10mm 4FL Carbide Endmill", diameterMm: 10 }],
      };
      const putRes = await apiJson(baseUrl, "/api/team/cribs", {
        method: "PUT",
        cookie: memberCookie,
        body: { teamId: team.id, crib: sampleCrib },
      });
      assert.equal(putRes.status, 200);
      assert.deepEqual(putRes.data.crib, sampleCrib);
      assert.equal(putRes.data.updatedByName, "Member Ben");

      const evCrib = await wsOwner.nextOfType("crib.updated");
      assert.equal(evCrib.teamId, team.id);
      assert.deepEqual(evCrib.crib, sampleCrib);
      assert.equal(evCrib.updatedByName, "Member Ben");

      // Viewer reads updated crib
      const crib1 = await apiJson(baseUrl, `/api/team/cribs?teamId=${team.id}`, { cookie: viewerCookie });
      assert.equal(crib1.status, 200);
      assert.deepEqual(crib1.data.crib, sampleCrib);
    } finally {
      wsOwner.close();
      wsOutsider.close();
    }
  });

  it("isolates Company A vs Company B Tools & Setup bundles (toolCribs + setupPresets), broadcasts scoped WS crib.updated, blocks Viewers, and persists across server restart", async () => {
    const tmpDir = fs.mkdtempSync(path.join(os.tmpdir(), "clearnc-company-tools-"));
    const dbFile = path.join(tmpDir, "company-tools.db");
    const envCfg = {
      ORG_NAME: "ClearNC Cloud Company Tools Test",
      PUBLIC_ORIGIN: "https://clearnc.design2order.in",
      SESSION_SECRET: "fedcba9876543210fedcba9876543210fedcba9876543210fedcba9876543210",
    };

    let srv1 = createTeamServer({ dbPath: dbFile, disableRateLimit: true, env: envCfg });
    let srv2 = null;
    try {
      await new Promise((r) => srv1.server.listen(0, "127.0.0.1", r));
      const port1 = srv1.server.address().port;
      const url1 = `http://127.0.0.1:${port1}`;

      const ownerA = await apiJson(url1, "/auth/signup", {
        method: "POST",
        body: { name: "Owner A", email: "ownera@compa.io", password: "Password123!" },
      });
      const editorA = await apiJson(url1, "/auth/signup", {
        method: "POST",
        body: { name: "Editor A", email: "editora@compa.io", password: "Password123!" },
      });
      const viewerA = await apiJson(url1, "/auth/signup", {
        method: "POST",
        body: { name: "Viewer A", email: "viewera@compa.io", password: "Password123!" },
      });
      const ownerB = await apiJson(url1, "/auth/signup", {
        method: "POST",
        body: { name: "Owner B", email: "ownerb@compb.io", password: "Password123!" },
      });

      const compA = (
        await apiJson(url1, "/api/team/teams", {
          method: "POST",
          cookie: ownerA.cookie,
          body: { name: "Company A Machining" },
        })
      ).data.team;
      const compB = (
        await apiJson(url1, "/api/team/teams", {
          method: "POST",
          cookie: ownerB.cookie,
          body: { name: "Company B Aerospace" },
        })
      ).data.team;

      const invEditorA = (
        await apiJson(url1, `/api/team/teams/${compA.id}/invites`, {
          method: "POST",
          cookie: ownerA.cookie,
          body: { role: "member" },
        })
      ).data.invite;
      await apiJson(url1, `/api/team/invites/${invEditorA.token}/accept`, {
        method: "POST",
        cookie: editorA.cookie,
        body: {},
      });

      const invViewerA = (
        await apiJson(url1, `/api/team/teams/${compA.id}/invites`, {
          method: "POST",
          cookie: ownerA.cookie,
          body: { role: "viewer" },
        })
      ).data.invite;
      await apiJson(url1, `/api/team/invites/${invViewerA.token}/accept`, {
        method: "POST",
        cookie: viewerA.cookie,
        body: {},
      });

      // Invalid payloads rejected cleanly
      const badNull = await apiJson(url1, "/api/team/cribs", {
        method: "PUT",
        cookie: ownerA.cookie,
        body: { teamId: compA.id, crib: null },
      });
      assert.equal(badNull.status, 400);
      assert.equal(badNull.data.error, "invalid_crib");

      const missingTeam = await apiJson(url1, "/api/team/cribs", { cookie: ownerA.cookie });
      assert.equal(missingTeam.status, 400);
      assert.equal(missingTeam.data.error, "team_id_required");

      // Viewer blocked with 403 viewer_read_only
      const viewerPut = await apiJson(url1, "/api/team/cribs", {
        method: "PUT",
        cookie: viewerA.cookie,
        body: { teamId: compA.id, crib: { version: 1, toolCribs: [], activeToolCribIds: {}, setupPresets: {} } },
      });
      assert.equal(viewerPut.status, 403);
      assert.equal(viewerPut.data.error, "viewer_read_only");

      // Connect live WebSockets for Company A (ownerA + viewerA) and Company B (ownerB)
      const wsOwnerA = await connectTestWs(port1, ownerA.cookie, `?teamId=${compA.id}`);
      const wsViewerA = await connectTestWs(port1, viewerA.cookie, `?teamId=${compA.id}`);
      const wsOwnerB = await connectTestWs(port1, ownerB.cookie, `?teamId=${compB.id}`);
      try {
        await wsOwnerA.nextJson(); // initial presence.state
        await wsViewerA.nextJson();
        await wsOwnerB.nextJson();

        const bundleA = {
          version: 1,
          toolCribs: [
            {
              id: "crib_compA_mill",
              name: "Company A Haas VF2",
              flavor: "mill_3axis",
              applyOffsetsToCompile: true,
              tools: [
                { assembly_id: "CA-EM12", name: "12mm 4F AlTiN", category: "end_mill", diameter_mm: 12, tool_number: 7 },
              ],
            },
          ],
          activeToolCribIds: { mill_3axis: "crib_compA_mill" },
          setupPresets: {
            material: { family: "stainless", grade: "SS316L", customGrade: "316L-Medical" },
            stock: { mode: "explicit", autoAllowanceMm: 3, millBlock: { x_mm: 150, y_mm: 95, z_mm: 35 } },
            workholding: { mill: { type: "soft_jaws", parallels_height_mm: 28, jaw_grip_height_mm: 8 } },
          },
        };

        const bundleB = {
          version: 1,
          toolCribs: [
            {
              id: "crib_compB_mill",
              name: "Company B Makino Cell",
              flavor: "mill_3axis",
              applyOffsetsToCompile: true,
              tools: [
                { assembly_id: "CB-FM63", name: "63mm Ti Face Mill", category: "face_mill", diameter_mm: 63, tool_number: 1 },
              ],
            },
          ],
          activeToolCribIds: { mill_3axis: "crib_compB_mill" },
          setupPresets: {
            material: { family: "titanium", grade: "Ti-6Al-4V", customGrade: "" },
            stock: { mode: "auto", autoAllowanceMm: 5 },
          },
        };

        // Editor A saves Company A Tools & Setup bundle
        const saveA = await apiJson(url1, "/api/team/cribs", {
          method: "PUT",
          cookie: editorA.cookie,
          body: { teamId: compA.id, crib: bundleA },
        });
        assert.equal(saveA.status, 200);
        assert.deepEqual(saveA.data.crib, bundleA);
        assert.deepEqual(saveA.data.payload, bundleA);
        assert.equal(saveA.data.updatedBy, editorA.data.user.id);
        assert.equal(saveA.data.updatedByName, "Editor A");

        // Owner A and Viewer A both receive live WS crib.updated with full bundle & actor
        const evOwnerA = await wsOwnerA.nextJson();
        assert.equal(evOwnerA.type, "crib.updated");
        assert.equal(evOwnerA.teamId, compA.id);
        assert.deepEqual(evOwnerA.crib, bundleA);
        assert.deepEqual(evOwnerA.payload, bundleA);
        assert.equal(evOwnerA.updatedByName, "Editor A");
        assert.equal(evOwnerA.by.id, editorA.data.user.id);

        const evViewerA = await wsViewerA.nextJson();
        assert.equal(evViewerA.type, "crib.updated");
        assert.equal(evViewerA.teamId, compA.id);
        assert.deepEqual(evViewerA.crib.setupPresets, bundleA.setupPresets);

        // Company B MUST NOT receive Company A's WS broadcast!
        await wsOwnerB.expectNoMessage(150);

        // Company B saves its own bundle using `{ payload }` backward-compatible key
        const saveB = await apiJson(url1, "/api/team/cribs", {
          method: "PUT",
          cookie: ownerB.cookie,
          body: { teamId: compB.id, payload: bundleB },
        });
        assert.equal(saveB.status, 200);
        assert.deepEqual(saveB.data.crib, bundleB);

        const evOwnerB = await wsOwnerB.nextJson();
        assert.equal(evOwnerB.type, "crib.updated");
        assert.equal(evOwnerB.teamId, compB.id);
        assert.deepEqual(evOwnerB.crib, bundleB);
        await wsOwnerA.expectNoMessage(150);

        // Cross-company HTTP access strictly forbidden
        assert.equal((await apiJson(url1, `/api/team/cribs?teamId=${compA.id}`, { cookie: ownerB.cookie })).status, 403);
        assert.equal(
          (
            await apiJson(url1, "/api/team/cribs", {
              method: "PUT",
              cookie: ownerB.cookie,
              body: { teamId: compA.id, crib: bundleB },
            })
          ).status,
          403
        );
      } finally {
        wsOwnerA.close();
        wsViewerA.close();
        wsOwnerB.close();
      }

      // Close server 1 and restart server 2 on the same SQLite DB file -> full persistence verified!
      await srv1.close();
      srv1 = null;

      srv2 = createTeamServer({ dbPath: dbFile, disableRateLimit: true, env: envCfg });
      await new Promise((r) => srv2.server.listen(0, "127.0.0.1", r));
      const url2 = `http://127.0.0.1:${srv2.server.address().port}`;

      const reloadA = await apiJson(url2, `/api/team/cribs?teamId=${compA.id}`, { cookie: viewerA.cookie });
      assert.equal(reloadA.status, 200);
      assert.equal(reloadA.data.crib.toolCribs[0].name, "Company A Haas VF2");
      assert.equal(reloadA.data.crib.setupPresets.material.grade, "SS316L");
      assert.equal(reloadA.data.crib.setupPresets.workholding.mill.type, "soft_jaws");
      assert.equal(reloadA.data.updatedByName, "Editor A");

      const reloadB = await apiJson(url2, `/api/team/cribs?teamId=${compB.id}`, { cookie: ownerB.cookie });
      assert.equal(reloadB.status, 200);
      assert.equal(reloadB.data.crib.toolCribs[0].name, "Company B Makino Cell");
      assert.equal(reloadB.data.crib.setupPresets.material.grade, "Ti-6Al-4V");
    } finally {
      if (srv1) await srv1.close();
      if (srv2) await srv2.close();
      fs.rmSync(tmpDir, { recursive: true, force: true });
    }
  });

  it("serves studio.html, sw.js, manifest.webmanifest, and unversioned examples.json with no-cache, and ?v= assets as immutable", async () => {
    const htmlRes = await fetch(`${baseUrl}/studio.html`);
    assert.equal(htmlRes.status, 200);
    assert.equal(htmlRes.headers.get("cache-control"), "private, no-cache, must-revalidate");

    const swRes = await fetch(`${baseUrl}/sw.js`);
    assert.equal(swRes.status, 200);
    assert.equal(swRes.headers.get("cache-control"), "private, no-cache, must-revalidate");

    const manifestRes = await fetch(`${baseUrl}/manifest.webmanifest`);
    assert.equal(manifestRes.status, 200);
    assert.equal(manifestRes.headers.get("cache-control"), "private, no-cache, must-revalidate");

    const unversionedExamplesRes = await fetch(`${baseUrl}/examples.json`);
    assert.equal(unversionedExamplesRes.status, 200);
    assert.equal(unversionedExamplesRes.headers.get("cache-control"), "private, no-cache, must-revalidate");

    const versionedJsRes = await fetch(`${baseUrl}/clearnc-pwa.js?v=0.24.5`);
    assert.equal(versionedJsRes.status, 200);
    assert.equal(versionedJsRes.headers.get("cache-control"), "public, max-age=31536000, immutable");
  });
});
