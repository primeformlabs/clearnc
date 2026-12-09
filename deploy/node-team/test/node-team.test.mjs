import { describe, it, before, after } from "node:test";
import assert from "node:assert/strict";
import net from "node:net";
import { randomBytes } from "node:crypto";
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

function connectTestWs(port, cookie) {
  return new Promise((resolve, reject) => {
    const key = randomBytes(16).toString("base64");
    const socket = net.connect(port, "127.0.0.1", () => {
      socket.write(
        [
          "GET /api/team/ws HTTP/1.1",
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

describe("ClearNC Node.js Team Workspace Server", () => {
  let app;
  let baseUrl;
  let port;
  let aliceCookie;
  let bobCookie;

  before(async () => {
    app = createTeamServer({
      dbPath: ":memory:",
      env: {
        ORG_NAME: "Test Shop",
        DEV_AUTH: "true",
        SESSION_SECRET: "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef",
      },
    });
    await new Promise((resolve) => app.server.listen(0, "127.0.0.1", resolve));
    port = app.server.address().port;
    baseUrl = `http://127.0.0.1:${port}`;

    // Sign in Alice & Bob via DEV_AUTH
    const rA = await fetch(`${baseUrl}/auth/dev-login`, {
      method: "POST",
      headers: { "Content-Type": "application/json", Accept: "application/json" },
      body: JSON.stringify({ email: "alice@shop.local", name: "Alice" }),
    });
    assert.equal(rA.status, 200);
    aliceCookie = rA.headers.get("set-cookie").split(";")[0];

    const rB = await fetch(`${baseUrl}/auth/dev-login`, {
      method: "POST",
      headers: { "Content-Type": "application/json", Accept: "application/json" },
      body: JSON.stringify({ email: "bob@shop.local", name: "Bob" }),
    });
    assert.equal(rB.status, 200);
    bobCookie = rB.headers.get("set-cookie").split(";")[0];
  });

  after(async () => {
    await app.close();
  });

  it("exposes /api/team/config unauthenticated and gates /api/team/me", async () => {
    const cfg = await (await fetch(`${baseUrl}/api/team/config`)).json();
    assert.equal(cfg.enabled, true);
    assert.equal(cfg.orgName, "Test Shop");

    const unauth = await fetch(`${baseUrl}/api/team/me`);
    assert.equal(unauth.status, 401);

    const me = await (await fetch(`${baseUrl}/api/team/me`, { headers: { Cookie: aliceCookie } })).json();
    assert.equal(me.user.email, "alice@shop.local");
  });

  it("isolates Personal files, shares Shared files, supports Move/Copy, and detects 409 Conflict", async () => {
    // Alice creates Personal file
    const c1 = await (
      await fetch(`${baseUrl}/api/team/files`, {
        method: "POST",
        headers: { "Content-Type": "application/json", Cookie: aliceCookie },
        body: JSON.stringify({ scope: "personal", name: "draft_valve", folder: "valves", source: "clearnc v1\n// v1" }),
      })
    ).json();
    assert.equal(c1.file.name, "draft_valve.cnc");
    assert.equal(c1.file.folder, "valves");
    assert.equal(c1.file.version, 1);

    // Bob cannot see Alice's Personal file
    const bobList = await (await fetch(`${baseUrl}/api/team/files`, { headers: { Cookie: bobCookie } })).json();
    assert.equal(bobList.personal.length, 0);
    const bobSteal = await fetch(`${baseUrl}/api/team/files/personal/${c1.file.id}`, { headers: { Cookie: bobCookie } });
    assert.equal(bobSteal.status, 404);

    // Alice moves it to Shared
    const moved = await (
      await fetch(`${baseUrl}/api/team/files/personal/${c1.file.id}/move`, {
        method: "POST",
        headers: { "Content-Type": "application/json", Cookie: aliceCookie },
        body: JSON.stringify({ targetScope: "shared", targetFolder: "released" }),
      })
    ).json();
    assert.equal(moved.file.scope, "shared");
    assert.equal(moved.file.folder, "released");
    assert.equal(moved.file.version, 2);

    // Bob sees it immediately in Shared and updates it
    const bobList2 = await (await fetch(`${baseUrl}/api/team/files`, { headers: { Cookie: bobCookie } })).json();
    assert.equal(bobList2.shared.length, 1);
    const bobEdit = await (
      await fetch(`${baseUrl}/api/team/files/shared/${c1.file.id}`, {
        method: "PUT",
        headers: { "Content-Type": "application/json", Cookie: bobCookie },
        body: JSON.stringify({ source: "clearnc v1\n// bob edit", expectedVersion: 2 }),
      })
    ).json();
    assert.equal(bobEdit.file.version, 3);
    assert.equal(bobEdit.file.updatedBy.name, "Bob");

    // Alice tries stale save with expectedVersion: 2 -> 409 Conflict
    const staleRes = await fetch(`${baseUrl}/api/team/files/shared/${c1.file.id}`, {
      method: "PUT",
      headers: { "Content-Type": "application/json", Cookie: aliceCookie },
      body: JSON.stringify({ source: "clearnc v1\n// alice stale", expectedVersion: 2 }),
    });
    assert.equal(staleRes.status, 409);
    const conflictBody = await staleRes.json();
    assert.equal(conflictBody.error, "conflict");
    assert.equal(conflictBody.current.version, 3);

    // Bob copies Shared file to his Personal folder
    const copied = await (
      await fetch(`${baseUrl}/api/team/files/shared/${c1.file.id}/copy`, {
        method: "POST",
        headers: { "Content-Type": "application/json", Cookie: bobCookie },
        body: JSON.stringify({ targetScope: "personal", targetName: "bob_trial.cnc" }),
      })
    ).json();
    assert.equal(copied.file.scope, "personal");
    assert.equal(copied.file.name, "bob_trial.cnc");
    assert.notEqual(copied.file.id, c1.file.id);
  });

  it("broadcasts live Shared updates and teammate presence over real RFC 6455 WebSockets", async () => {
    const wsAlice = await connectTestWs(port, aliceCookie);
    const wsBob = await connectTestWs(port, bobCookie);

    // Drain initial presence.state
    const initA = await wsAlice.nextJson();
    const initB = await wsBob.nextJson();
    assert.equal(initA.type, "presence.state");
    assert.equal(initB.type, "presence.state");

    // Ping/Pong
    wsAlice.sendJson({ type: "ping" });
    const pong = await wsAlice.nextJson();
    assert.equal(pong.type, "pong");

    // Alice creates Shared file -> Bob receives file.created immediately!
    const created = await (
      await fetch(`${baseUrl}/api/team/files`, {
        method: "POST",
        headers: { "Content-Type": "application/json", Cookie: aliceCookie },
        body: JSON.stringify({ scope: "shared", name: "live_part.cnc", source: "clearnc v1\n// live" }),
      })
    ).json();
    const evA = await wsAlice.nextJson();
    const evB = await wsBob.nextJson();
    assert.equal(evA.type, "file.created");
    assert.equal(evB.type, "file.created");
    assert.equal(evB.file.name, "live_part.cnc");

    // Bob opens the Shared file -> Alice receives presence.state showing Bob!
    wsBob.sendJson({ type: "presence.open", scope: "shared", fileId: created.file.id });
    const presA = await wsAlice.nextJson();
    assert.equal(presA.type, "presence.state");
    assert.equal(presA.viewers[created.file.id][0].name, "Bob");

    wsAlice.close();
    wsBob.close();
  });
});
