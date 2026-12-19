import { describe, it } from "node:test";
import assert from "node:assert/strict";

import * as protocol from "../../shared/team-protocol.mjs";
import * as nodeServer from "../../node-team/src/server.mjs";
import { createMockDoSql, createTestHarness, sleep, TEST_PASSWORD } from "./harness.mjs";

const PW = TEST_PASSWORD;
const WRONG_PW = `${TEST_PASSWORD}-mismatch`;
const SHORT_PW = "a".repeat(5);

/** Create owner/admin/editor/viewer teammates in one team + an unrelated outsider tenant. */
async function makeWorld(envOverrides = {}) {
  const h = createTestHarness(envOverrides);
  const owner = await h.signup("Olivia Owner", "olivia@acme.test");
  const teamRes = await h.api("/api/team/teams", { method: "POST", cookie: owner.cookie, body: { name: "Acme Machining" } });
  assert.equal(teamRes.status, 201);
  const teamId = teamRes.data.team.id;

  async function addMember(name, email, role) {
    const inv = await h.api(`/api/team/teams/${teamId}/invites`, {
      method: "POST",
      cookie: owner.cookie,
      body: { role },
    });
    assert.equal(inv.status, 201);
    const s = await h.signup(name, email, PW, { inviteToken: inv.data.invite.token });
    assert.equal(s.res.status, 201);
    assert.equal(s.res.data.joinedTeam.role, role);
    return s;
  }

  const admin = await addMember("Adam Admin", "adam@acme.test", "admin");
  const editor = await addMember("Eve Editor", "eve@acme.test", "member");
  const viewer = await addMember("Victor Viewer", "victor@acme.test", "viewer");
  const outsider = await h.signup("Mallory Outsider", "mallory@evil.test");
  const outsiderTeam = await h.api("/api/team/teams", {
    method: "POST",
    cookie: outsider.cookie,
    body: { name: "Evil Corp" },
  });

  return { h, teamId, owner, admin, editor, viewer, outsider, outsiderTeamId: outsiderTeam.data.team.id };
}

const mkFile = (h, cookie, body) => h.api("/api/team/files", { method: "POST", cookie, body });

// ---------------------------------------------------------------------------
// 1. Shared protocol contract (deploy/shared/team-protocol.mjs)
// ---------------------------------------------------------------------------

describe("shared team-protocol — RBAC, folder/file validation and WS contract", () => {
  it("defines the 4-tier RBAC permission matrix (editor is an alias of member)", () => {
    const { canRead, canWrite, canManageMembers, canManageTeam, canForceUnlock, canLock, canCreateInvites } = protocol;
    const matrix = {
      owner: [true, true, true, true, true, true, true],
      admin: [true, true, true, false, true, true, true],
      member: [true, true, false, false, false, true, false],
      viewer: [true, false, false, false, false, false, false],
    };
    for (const [role, expected] of Object.entries(matrix)) {
      assert.deepEqual(
        [canRead, canWrite, canManageMembers, canManageTeam, canForceUnlock, canLock, canCreateInvites].map((fn) => fn(role)),
        expected,
        role,
      );
    }
    assert.equal(protocol.normalizeRole("EDITOR"), "member");
    assert.equal(protocol.normalizeRole(" Admin "), "admin");
    assert.equal(protocol.normalizeRole("root"), null);
    assert.equal(protocol.canWrite("editor"), true);
    assert.equal(protocol.canRead("nobody"), false);
    assert.equal(protocol.canWrite({ role: "viewer" }), false);
    assert.deepEqual([...protocol.ROLES], ["owner", "admin", "member", "viewer"]);
    assert.equal(protocol.ROLE_EDITOR, protocol.ROLE_MEMBER);
    assert.ok(protocol.ROLE_RANK.owner > protocol.ROLE_RANK.admin);
  });

  it("encodes role-change and member-removal rules", () => {
    assert.equal(protocol.checkRoleChange("member", "viewer", "member").error, "admin_required");
    assert.equal(protocol.checkRoleChange("admin", "member", "owner").error, "owner_required");
    assert.equal(protocol.checkRoleChange("admin", "owner", "admin").error, "owner_required");
    assert.equal(protocol.checkRoleChange("owner", "owner", "admin").ok, true);
    assert.equal(protocol.checkMemberRemoval("viewer", "u1", "viewer", "u1").ok, true); // leave team
    assert.equal(protocol.checkMemberRemoval("member", "u1", "viewer", "u2").error, "admin_required");
    assert.equal(protocol.checkMemberRemoval("admin", "u1", "owner", "u2").error, "owner_required");
    assert.equal(protocol.checkMemberRemoval("owner", "u1", "owner", "u2").ok, true);
  });

  it("normalizes folder paths, prefixes, subfolder matching and LIKE patterns", () => {
    assert.equal(protocol.normalizeFolderPath("/a//b\\c/ ./d/"), "a/b/c/d");
    assert.equal(protocol.normalizeFolderPath(""), "");
    assert.equal(protocol.normalizeFolderPath(undefined), "");
    assert.throws(() => protocol.normalizeFolderPath("a/../b"), /Invalid folder path/);
    assert.throws(() => protocol.normalizeFolderPath("a/b:c"), /Invalid folder path/);
    assert.deepEqual(protocol.tryNormalizeFolderPath("x/../y"), { ok: false, error: "Invalid folder path" });
    assert.equal(protocol.getParentFolder("a/b/c"), "a/b");
    assert.equal(protocol.getParentFolder("a"), "");
    assert.deepEqual(protocol.expandFolderPrefixes("a/b/c"), ["a", "a/b", "a/b/c"]);
    assert.equal(protocol.isSameOrSubfolder("a/b", "a"), true);
    assert.equal(protocol.isSameOrSubfolder("a", "a"), true);
    assert.equal(protocol.isSameOrSubfolder("ab/c", "a"), false);
    assert.equal(protocol.isStrictSubfolder("a", "a"), false);
    assert.equal(protocol.isStrictSubfolder("a/x", "a"), true);
    assert.equal(protocol.rebaseFolderPath("a/b/c", "a/b", "z"), "z/c");
    assert.equal(protocol.rebaseFolderPath("a/b", "a/b", "z"), "z");
    assert.equal(protocol.escapeSqlLike("50%_off\\"), "50\\%\\_off\\\\");
    assert.equal(protocol.subfolderLikePattern("a_b"), "a\\_b/%");
  });

  it("validates file names and builds collision-safe copy names", () => {
    assert.equal(protocol.validateFileName("bracket"), "bracket.cnc");
    assert.equal(protocol.validateFileName("  Bracket.CNC "), "Bracket.cnc");
    assert.equal(protocol.validateFileName("a/b\\c.cnc"), "c.cnc");
    assert.equal(protocol.validateFileName('we<ir>d:na"me'), "we_ir_d_na_me.cnc");
    assert.throws(() => protocol.validateFileName(""), /Filename cannot be empty/);
    assert.throws(() => protocol.validateFileName(".cnc"), /Filename cannot be empty/);
    assert.deepEqual(protocol.tryValidateFileName("  "), { ok: false, error: "Filename cannot be empty" });
    const taken = new Set(["part.cnc", "part (copy).cnc"]);
    assert.equal(protocol.buildCollisionSafeCopyName("Part.cnc", new Set()), "Part.cnc");
    assert.equal(protocol.buildCollisionSafeCopyName("Part.cnc", taken), "Part (copy 2).cnc");
    assert.equal(protocol.buildCollisionSafeCopyName("Part (copy).cnc", taken), "Part (copy 2).cnc");
  });

  it("exposes misc helpers, quotas and the RFC 6455 GUID / WebSocket event constants", () => {
    assert.equal(protocol.WS_GUID, "258EAFA5-E914-47DA-95CA-C5AB0DC85B11");
    assert.equal(protocol.normalizeEmail(" Bob@Example.COM "), "bob@example.com");
    assert.equal(protocol.normalizeEmail("nope"), null);
    assert.equal(protocol.slugifyTeamName("  ACME  Machining!! "), "acme-machining");
    assert.equal(protocol.slugifyTeamName("***"), "team");
    assert.equal(protocol.parsePositiveInt("12", 3), 12);
    assert.equal(protocol.parsePositiveInt("-1", 3), 3);
    assert.equal(protocol.utf8ByteLength("aé€😀"), 1 + 2 + 3 + 4);
    assert.equal(protocol.DEFAULT_QUOTAS.maxFileBytes, 512 * 1024);
    assert.equal(protocol.INVITE_TTL_MS, 7 * 24 * 3600 * 1000);
    const t = protocol.WS_EVENTS;
    assert.deepEqual(
      [t.FILE_CREATED, t.FILE_UPDATED, t.FILE_DELETED, t.FILE_LOCK, t.FOLDER_CREATED, t.FOLDER_UPDATED, t.FOLDER_DELETED, t.CRIB_UPDATED, t.PRESENCE_STATE],
      ["file.created", "file.updated", "file.deleted", "file.lock", "folder.created", "folder.updated", "folder.deleted", "crib.updated", "presence.state"],
    );
    assert.equal(protocol.WS_CLIENT_MESSAGES.TEAM_SUBSCRIBE, "team.subscribe");
    assert.ok(protocol.ALL_WS_EVENT_TYPES.includes("presence.open"));
  });

  it("is consumed by BOTH backends (no drift): node-team re-exports the shared helpers", () => {
    assert.equal(nodeServer.sanitizeFolder, protocol.normalizeFolderPath);
    assert.equal(nodeServer.sanitizeFileName, protocol.validateFileName);
    assert.equal(nodeServer.buildCollisionSafeCopyName, protocol.buildCollisionSafeCopyName);
    assert.equal(nodeServer.slugifyTeamName, protocol.slugifyTeamName);
  });
});

// ---------------------------------------------------------------------------
// 2. Discovery + multi-tenant email/password accounts
// ---------------------------------------------------------------------------

describe("Worker — config discovery and email/password accounts", () => {
  it("serves multi-tenant config, /healthz and public invite preview without a session", async () => {
    const h = createTestHarness();
    const cfg = await h.api("/api/team/config");
    assert.equal(cfg.status, 200);
    assert.equal(cfg.data.enabled, true);
    assert.equal(cfg.data.mode, "multi_tenant");
    assert.equal(cfg.data.provider, "password");
    assert.deepEqual(cfg.data.auth, { password: true, microsoft: false, signupEnabled: true });
    assert.equal(cfg.data.orgName, "Test Precision Works");
    assert.equal(cfg.data.loginUrl, "/auth/login");

    const hz = await h.api("/healthz");
    assert.equal(hz.status, 200);
    assert.equal(hz.data.ok, true);

    assert.equal((await h.api("/api/team/me")).status, 401);
    assert.equal((await h.api("/api/team/files")).status, 401);
    assert.equal((await h.api("/api/team/teams")).status, 401);
    assert.equal((await h.api("/api/team/config", { method: "POST" })).status, 405);
    assert.equal((await h.api("/api/team/invites/nope")).status, 404);
  });

  it("handles signup validation, duplicates, login, wrong password, /me and logout", async () => {
    const h = createTestHarness();

    for (const [body, status, code] of [
      [{ name: "", email: "a@b.test", password: PW }, 400, "invalid_name"],
      [{ name: "A", email: "not-an-email", password: PW }, 400, "invalid_email"],
      [{ name: "A", email: "a@b.test", password: SHORT_PW }, 400, "weak_password"],
    ]) {
      const r = await h.api("/auth/signup", { method: "POST", body });
      assert.equal(r.status, status);
      assert.equal(r.data.error, code);
    }

    const s = await h.signup("Alice Anderson", "Alice@Example.test");
    assert.equal(s.res.status, 201);
    assert.equal(s.user.email, "alice@example.test"); // normalized
    assert.deepEqual(s.res.data.teams, []);
    assert.match(s.res.setCookies.find((c) => c.startsWith("clearnc_session=")), /HttpOnly/);
    assert.equal("password_hash" in s.user, false);

    const dup = await h.signup("Alice Two", "alice@example.test");
    assert.equal(dup.res.status, 409);
    assert.equal(dup.res.data.error, "email_exists");

    const bad = await h.login("alice@example.test", WRONG_PW);
    assert.equal(bad.res.status, 401);
    assert.equal(bad.res.data.error, "invalid_credentials");
    assert.equal(bad.res.cookie, null);
    assert.equal((await h.login("ghost@example.test")).res.status, 401);
    assert.equal((await h.api("/auth/login", { method: "POST", body: {} })).status, 401);

    const ok = await h.login("alice@example.test");
    assert.equal(ok.res.status, 200);
    assert.equal(ok.user.id, s.user.id);

    const me = await h.api("/api/team/me", { cookie: ok.cookie });
    assert.equal(me.status, 200);
    assert.equal(me.data.user.email, "alice@example.test");
    assert.equal(me.data.orgName, "Test Precision Works");
    assert.deepEqual(me.data.teams, []);

    const out = await h.api("/auth/logout", { method: "POST", cookie: ok.cookie });
    assert.equal(out.status, 200);
    assert.ok(out.setCookies.some((c) => c.startsWith("clearnc_session=") && c.includes("Max-Age=0")));
  });

  it("honours ALLOW_SIGNUP / ALLOW_PASSWORD_AUTH / ALLOWED_EMAIL_DOMAINS and sliding-window rate limits", async () => {
    const noSignup = createTestHarness({ ALLOW_SIGNUP: "false" });
    const r1 = await noSignup.signup("A", "a@b.test");
    assert.equal(r1.res.status, 403);
    assert.equal(r1.res.data.error, "signup_disabled");
    assert.equal((await noSignup.api("/api/team/config")).data.auth.signupEnabled, false);

    const noPw = createTestHarness({ ALLOW_PASSWORD_AUTH: "false" });
    assert.equal((await noPw.login("a@b.test")).res.data.error, "password_auth_disabled");
    assert.equal((await noPw.signup("A", "a@b.test")).res.status, 403);

    const domains = createTestHarness({ ALLOWED_EMAIL_DOMAINS: "acme.test" });
    const denied = await domains.signup("X", "x@other.test");
    assert.equal(denied.res.status, 403);
    assert.equal(denied.res.data.error, "email_domain_not_allowed");
    assert.equal((await domains.signup("Y", "y@acme.test")).res.status, 201);

    const rl = createTestHarness({ AUTH_RATE_LIMIT_DISABLED: "false", AUTH_RATE_LIMIT_MAX: "3", AUTH_RATE_LIMIT_WINDOW_MS: "60000" });
    for (let i = 0; i < 3; i++) assert.equal((await rl.login("nobody@x.test", WRONG_PW)).res.status, 401);
    const limited = await rl.login("nobody@x.test", WRONG_PW);
    assert.equal(limited.res.status, 429);
    assert.equal(limited.res.data.error, "rate_limited");
    assert.ok(Number(limited.res.headers.get("retry-after")) >= 1);
    // different client IP gets its own bucket
    const other = await rl.callWorker("/auth/login", {
      method: "POST",
      headers: { "cf-connecting-ip": "203.0.113.9" },
      body: { email: "nobody@x.test", password: WRONG_PW },
    });
    assert.equal(other.status, 401);
  });

  it("blocks header spoofing and never exposes internal DO routes", async () => {
    const h = createTestHarness();
    const spoof = Buffer.from(JSON.stringify({ id: "x", email: "x@x.test", name: "X" })).toString("base64url");
    const r1 = await h.api("/api/team/files", { headers: { "x-clearnc-user": spoof } });
    assert.equal(r1.status, 401);
    // Public worker paths never forward /internal/*
    const r2 = await h.callWorker("/internal/auth/signup", {
      method: "POST",
      headers: { "x-clearnc-internal": "1" },
      body: { name: "H", email: "h@x.test", password: PW },
    });
    assert.equal(r2.status, 200); // falls through to static assets (no DO call)
    assert.equal(await r2.text(), "STATIC:/internal/auth/signup");
    // Direct (non-internal) DO call is a 404
    const direct = await h.workspaceDo.fetch(new Request("https://x.test/internal/users/ensure", { method: "POST", body: "{}" }));
    assert.equal(direct.status, 404);
    // A valid session cookie + forged internal headers cannot impersonate someone else
    const a = await h.signup("Alice", "alice@x.test");
    const b = await h.signup("Bob", "bob@x.test");
    const forged = await h.api("/api/team/me", {
      cookie: a.cookie,
      headers: { "x-clearnc-user": Buffer.from(JSON.stringify(b.user)).toString("base64url") },
    });
    assert.equal(forged.data.user.id, a.user.id);
  });

  it("canonicalizes Microsoft/dev sign-ins onto the existing account by email", async () => {
    const h = createTestHarness({ DEV_AUTH: "true" });
    const pw = await h.signup("Pat Password", "pat@acme.test");
    const dev = await h.api("/auth/login?email=PAT@acme.test&name=Pat+Dev", { headers: { Accept: "application/json" } });
    assert.equal(dev.status, 200);
    assert.equal(dev.data.user.id, pw.user.id); // same canonical id as the password account
    const me = await h.api("/api/team/me", { cookie: dev.cookie });
    assert.equal(me.data.user.id, pw.user.id);

    const fresh = await h.api("/auth/dev-login", { method: "POST", body: { email: "new@acme.test", name: "Newbie" } });
    assert.equal(fresh.data.user.id, "dev:new@acme.test");
    const teamRes = await h.api("/api/team/teams", { method: "POST", cookie: fresh.cookie, body: { name: "Dev Team" } });
    assert.equal(teamRes.status, 201);
  });
});

// ---------------------------------------------------------------------------
// 3. Teams, invites and member management
// ---------------------------------------------------------------------------

describe("Teams, invite links and member management", () => {
  it("creates teams, lists members/invites, previews and accepts invites (open + email-locked)", async () => {
    const h = createTestHarness();
    const owner = await h.signup("Olivia Owner", "olivia@acme.test");
    for (const name of ["", "x".repeat(81)]) {
      const bad = await h.api("/api/team/teams", { method: "POST", cookie: owner.cookie, body: { name } });
      assert.equal(bad.data.error, "invalid_team_name");
    }
    const t = await h.api("/api/team/teams", { method: "POST", cookie: owner.cookie, body: { name: "Acme Precision!" } });
    assert.equal(t.status, 201);
    assert.equal(t.data.team.slug, "acme-precision");
    assert.equal(t.data.team.role, "owner");
    const teamId = t.data.team.id;
    assert.equal((await h.api("/api/team/teams", { cookie: owner.cookie })).data.teams.length, 1);

    // open invite -> public preview -> new-user signup with inviteToken
    const open = await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: owner.cookie, body: {} });
    assert.equal(open.status, 201);
    assert.equal(open.data.invite.role, "member");
    assert.match(open.data.invite.url, /^https:\/\/studio\.example\.com\/studio\.html\?invite=/);
    const preview = await h.api(`/api/team/invites/${open.data.invite.token}`);
    assert.equal(preview.status, 200);
    assert.equal(preview.data.valid, true);
    assert.equal(preview.data.teamName, "Acme Precision!");
    assert.equal(preview.data.invitedBy, "Olivia Owner");
    assert.equal(preview.data.email, null);
    const joiner = await h.signup("Jo Joiner", "jo@acme.test", PW, { inviteToken: open.data.invite.token });
    assert.equal(joiner.res.data.joinedTeam.id, teamId);
    assert.equal(joiner.res.data.joinedTeam.role, "member");
    assert.equal(joiner.res.data.teams.length, 1);

    // email-locked invite: wrong email is rejected, right email accepted (also via login + inviteToken)
    const locked = await h.api(`/api/team/teams/${teamId}/invites`, {
      method: "POST",
      cookie: owner.cookie,
      body: { email: "Locked@Acme.test", role: "viewer" },
    });
    assert.equal(locked.data.invite.email, "locked@acme.test");
    const wrong = await h.api(`/api/team/invites/${locked.data.invite.token}/accept`, { method: "POST", cookie: joiner.cookie });
    assert.equal(wrong.status, 403);
    assert.equal(wrong.data.error, "invite_email_mismatch");
    const lockedUser = await h.signup("Lock Ed", "locked@acme.test");
    assert.equal(lockedUser.res.data.joinedTeam, undefined);
    const relogin = await h.login("locked@acme.test", PW, { inviteToken: locked.data.invite.token });
    assert.equal(relogin.res.data.joinedTeam.role, "viewer");

    // members listing for members only (invite list included)
    const members = await h.api(`/api/team/teams/${teamId}/members`, { cookie: owner.cookie });
    assert.equal(members.status, 200);
    assert.equal(members.data.team.memberCount, 3);
    assert.deepEqual(members.data.members.map((m) => m.role), ["owner", "member", "viewer"]);
    assert.ok(members.data.invites.length >= 2);
    assert.equal((await h.api(`/api/team/teams/${teamId}/members`, { cookie: (await h.signup("Out", "out@x.test")).cookie })).status, 403);

    // accept endpoint: unknown, expired, idempotent
    assert.equal((await h.api("/api/team/invites/unknown-token/accept", { method: "POST", cookie: owner.cookie })).data.error, "invite_not_found");
    const again = await h.api(`/api/team/invites/${open.data.invite.token}/accept`, { method: "POST", cookie: joiner.cookie });
    assert.equal(again.status, 200);
    h.sql.db.prepare("UPDATE team_invites SET expires_at = ? WHERE token = ?").run(new Date(Date.now() - 1000).toISOString(), open.data.invite.token);
    assert.equal((await h.api(`/api/team/invites/${open.data.invite.token}`)).status, 404);
    assert.equal((await h.api(`/api/team/invites/${open.data.invite.token}/accept`, { method: "POST", cookie: owner.cookie })).status, 410);

    // revoke: 404 for unknown, ok for admin+, token then invalid
    assert.equal((await h.api(`/api/team/teams/${teamId}/invites/nope`, { method: "DELETE", cookie: owner.cookie })).status, 404);
    const rev = await h.api(`/api/team/teams/${teamId}/invites/${locked.data.invite.token}`, { method: "DELETE", cookie: owner.cookie });
    assert.equal(rev.status, 200);
    assert.equal((await h.api(`/api/team/invites/${locked.data.invite.token}`)).status, 404);
  });

  it("enforces the owner-team quota, invite validation and the full RBAC matrix on members/invites", async () => {
    const w = await makeWorld({ MAX_OWNED_TEAMS: "2" });
    const { h, teamId, owner, admin, editor, viewer } = w;

    // quota: owner already owns 1; a second works, third is rejected
    assert.equal((await h.api("/api/team/teams", { method: "POST", cookie: owner.cookie, body: { name: "Second" } })).status, 201);
    const third = await h.api("/api/team/teams", { method: "POST", cookie: owner.cookie, body: { name: "Third" } });
    assert.equal(third.status, 403);
    assert.equal(third.data.error, "quota_exceeded");

    // invites: only owner/admin; invalid email/role; only owners mint owner invites; 'editor' alias works
    for (const who of [editor, viewer]) {
      const r = await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: who.cookie, body: {} });
      assert.equal(r.status, 403);
      assert.equal(r.data.error, "admin_required");
    }
    assert.equal((await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: admin.cookie, body: { email: "bad" } })).data.error, "invalid_email");
    assert.equal((await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: admin.cookie, body: { role: "root" } })).data.error, "invalid_role");
    assert.equal((await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: admin.cookie, body: { role: "owner" } })).data.error, "owner_required");
    assert.equal((await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: owner.cookie, body: { role: "owner" } })).status, 201);
    const aliasInv = await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: admin.cookie, body: { role: "editor" } });
    assert.equal(aliasInv.data.invite.role, "member");
    assert.equal((await h.api(`/api/team/teams/${teamId}/invites/x`, { method: "DELETE", cookie: editor.cookie })).data.error, "admin_required");

    // role changes
    const roleUrl = (uid) => `/api/team/teams/${teamId}/members/${uid}/role`;
    const shortRoleUrl = (uid) => `/api/team/members/${uid}/role`;
    assert.equal((await h.api(roleUrl(viewer.user.id), { method: "PATCH", cookie: editor.cookie, body: { role: "member" } })).data.error, "admin_required");
    assert.equal((await h.api(roleUrl(viewer.user.id), { method: "PATCH", cookie: admin.cookie, body: { role: "superuser" } })).data.error, "invalid_role");
    assert.equal((await h.api(roleUrl("ghost"), { method: "PATCH", cookie: admin.cookie, body: { role: "member" } })).status, 404);
    assert.equal((await h.api(roleUrl(viewer.user.id), { method: "PATCH", cookie: admin.cookie, body: { role: "owner" } })).data.error, "owner_required");
    assert.equal((await h.api(roleUrl(owner.user.id), { method: "PATCH", cookie: admin.cookie, body: { role: "viewer" } })).data.error, "owner_required");
    const promote = await h.api(roleUrl(viewer.user.id), { method: "PATCH", cookie: admin.cookie, body: { role: "editor" } });
    assert.equal(promote.status, 200);
    assert.equal(promote.data.member.role, "member");
    // legacy short route needs teamId
    assert.equal((await h.api(shortRoleUrl(viewer.user.id), { method: "PATCH", cookie: admin.cookie, body: { role: "viewer" } })).data.error, "team_id_required");
    const back = await h.api(shortRoleUrl(viewer.user.id), { method: "PATCH", cookie: admin.cookie, body: { role: "viewer", teamId } });
    assert.equal(back.data.member.role, "viewer");
    // last owner protection
    const lastOwner = await h.api(roleUrl(owner.user.id), { method: "PATCH", cookie: owner.cookie, body: { role: "admin" } });
    assert.equal(lastOwner.data.error, "cannot_demote_last_owner");
    // with a second owner, demotion works
    assert.equal((await h.api(roleUrl(admin.user.id), { method: "PATCH", cookie: owner.cookie, body: { role: "owner" } })).status, 200);
    assert.equal((await h.api(roleUrl(owner.user.id), { method: "PATCH", cookie: admin.cookie, body: { role: "admin" } })).status, 200);

    // removal rules
    const memUrl = (uid) => `/api/team/teams/${teamId}/members/${uid}`;
    assert.equal((await h.api(memUrl(viewer.user.id), { method: "DELETE", cookie: editor.cookie })).data.error, "admin_required");
    assert.equal((await h.api(memUrl("ghost"), { method: "DELETE", cookie: admin.cookie })).status, 404);
    assert.equal((await h.api(memUrl(admin.user.id), { method: "DELETE", cookie: owner.cookie })).data.error, "owner_required"); // owner demoted to admin; admin(now owner) is protected
    const selfLeave = await h.api(memUrl(viewer.user.id), { method: "DELETE", cookie: viewer.cookie });
    assert.equal(selfLeave.status, 200);
    assert.equal((await h.api(`/api/team/teams/${teamId}/members`, { cookie: viewer.cookie })).status, 403);
    assert.equal((await h.api(memUrl(admin.user.id), { method: "DELETE", cookie: admin.cookie })).data.error, "cannot_remove_last_owner");
    assert.equal((await h.api(memUrl(editor.user.id), { method: "DELETE", cookie: admin.cookie })).status, 200);
  });
});

// ---------------------------------------------------------------------------
// 4. Files: RBAC matrix, cross-tenant isolation, CRUD, conflicts, quotas
// ---------------------------------------------------------------------------

describe("Files — RBAC matrix, tenant isolation, CRUD, optimistic concurrency and quotas", () => {
  it("applies the 4-tier RBAC matrix to every shared-file mutation", async () => {
    const { h, teamId, owner, admin, editor, viewer } = await makeWorld();
    const f = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "base.cnc", source: "G0 X0", folder: "prod" });
    assert.equal(f.status, 201);
    const id = f.data.file.id;

    // viewers read everything
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { cookie: viewer.cookie })).status, 200);
    assert.equal((await h.api(`/api/team/files?teamId=${teamId}`, { cookie: viewer.cookie })).data.shared.length, 1);
    assert.equal((await h.api(`/api/team/files/shared/${id}/versions`, { cookie: viewer.cookie })).status, 200);
    assert.equal((await h.api(`/api/team/cribs?teamId=${teamId}`, { cookie: viewer.cookie })).status, 200);

    // ...but cannot write anything
    const denied = [
      () => mkFile(h, viewer.cookie, { scope: "shared", teamId, name: "x.cnc" }),
      () => h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: viewer.cookie, body: { source: "evil" } }),
      () => h.api(`/api/team/files/shared/${id}`, { method: "DELETE", cookie: viewer.cookie }),
      () => h.api(`/api/team/files/shared/${id}/move`, { method: "POST", cookie: viewer.cookie, body: { targetFolder: "z" } }),
      () => h.api(`/api/team/files/shared/${id}/lock`, { method: "POST", cookie: viewer.cookie, body: {} }),
      () => h.api(`/api/team/files/shared/${id}/unlock`, { method: "POST", cookie: viewer.cookie, body: {} }),
      () => h.api(`/api/team/files/shared/${id}/versions/1/restore`, { method: "POST", cookie: viewer.cookie, body: {} }),
      () => h.api("/api/team/folders", { method: "POST", cookie: viewer.cookie, body: { scope: "shared", teamId, path: "nope" } }),
      () => h.api("/api/team/folders/rename", { method: "POST", cookie: viewer.cookie, body: { scope: "shared", teamId, oldPath: "prod", newPath: "p2" } }),
      () => h.api("/api/team/folders", { method: "DELETE", cookie: viewer.cookie, body: { scope: "shared", teamId, path: "prod" } }),
      () => h.api(`/api/team/cribs`, { method: "PUT", cookie: viewer.cookie, body: { teamId, crib: { tools: [] } } }),
      () => h.api(`/api/team/files/shared/${id}/copy`, { method: "POST", cookie: viewer.cookie, body: { targetScope: "shared" } }),
    ];
    for (const call of denied) {
      const r = await call();
      assert.equal(r.status, 403, JSON.stringify(r.data));
      assert.equal(r.data.error, "viewer_read_only");
    }
    // viewers MAY copy shared -> personal (read-only action on the source)
    const personalCopy = await h.api(`/api/team/files/shared/${id}/copy`, { method: "POST", cookie: viewer.cookie, body: { targetScope: "personal" } });
    assert.equal(personalCopy.status, 201);
    assert.equal(personalCopy.data.file.scope, "personal");

    // editor, admin and owner can all write
    for (const [who, tag] of [[editor, "editor"], [admin, "admin"], [owner, "owner"]]) {
      const cur = (await h.api(`/api/team/files/shared/${id}`, { cookie: who.cookie })).data.file;
      const r = await h.api(`/api/team/files/shared/${id}`, {
        method: "PUT",
        cookie: who.cookie,
        body: { source: `by ${tag}`, expectedVersion: cur.version },
      });
      assert.equal(r.status, 200, tag);
      assert.equal(r.data.file.updatedBy.id, who.user.id);
    }
  });

  it("isolates tenants: outsiders get 403/404 on every team resource and never see leaked data", async () => {
    const { h, teamId, owner, outsider, outsiderTeamId } = await makeWorld();
    const f = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "secret.cnc", source: "TOP SECRET", folder: "vault" });
    const id = f.data.file.id;
    const personal = await mkFile(h, owner.cookie, { scope: "personal", name: "mine.cnc", source: "private" });
    const pid = personal.data.file.id;
    await h.api(`/api/team/cribs`, { method: "PUT", cookie: owner.cookie, body: { teamId, crib: { tools: ["T1"] } } });
    await h.api(`/api/team/files/shared/${id}/lock`, { method: "POST", cookie: owner.cookie, body: {} });
    const trashed = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "trashed.cnc", source: "TRASHED SECRET" });
    const tid = trashed.data.file.id;
    await h.api(`/api/team/files/shared/${tid}`, { method: "DELETE", cookie: owner.cookie }); // -> trash

    const o = outsider.cookie;
    const expect403 = async (res) => assert.equal(res.status, 403, JSON.stringify(res.data));
    await expect403(await h.api(`/api/team/files/shared/${id}`, { cookie: o }));
    await expect403(await h.api(`/api/team/files?teamId=${teamId}`, { cookie: o }));
    await expect403(await h.api(`/api/team/trash?teamId=${teamId}`, { cookie: o }));
    await expect403(await h.api(`/api/team/cribs?teamId=${teamId}`, { cookie: o }));
    await expect403(await h.api(`/api/team/teams/${teamId}/members`, { cookie: o }));
    await expect403(await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: o, body: {} }));
    await expect403(await h.api(`/api/team/teams/${teamId}/members/${owner.user.id}/role`, { method: "PATCH", cookie: o, body: { role: "viewer" } }));
    await expect403(await h.api(`/api/team/teams/${teamId}/members/${owner.user.id}`, { method: "DELETE", cookie: o }));
    await expect403(await mkFile(h, o, { scope: "shared", teamId, name: "inject.cnc" }));
    await expect403(await h.api("/api/team/folders", { method: "POST", cookie: o, body: { scope: "shared", teamId, path: "x" } }));
    await expect403(await h.api(`/api/team/cribs`, { method: "PUT", cookie: o, body: { teamId, crib: {} } }));
    await expect403(await h.api(`/api/team/trash/shared/${tid}/restore`, { method: "POST", cookie: o }));
    await expect403(await h.api(`/api/team/trash/shared/${tid}`, { method: "DELETE", cookie: o }));
    await expect403(await h.api(`/api/team/files/shared/${id}/lock`, { method: "POST", cookie: o, body: { force: true } }));
    await expect403(await h.api(`/api/team/files/shared/${id}/unlock`, { method: "POST", cookie: o, body: { force: true } }));
    await expect403(await h.api(`/api/team/files/shared/${id}/versions`, { cookie: o }));
    // outsider's own tenant cannot be used to smuggle: moving into foreign team is rejected
    const mine = await mkFile(h, o, { scope: "personal", name: "o.cnc", source: "o" });
    await expect403(await h.api(`/api/team/files/personal/${mine.data.file.id}/move`, { method: "POST", cookie: o, body: { targetScope: "shared", targetTeamId: teamId } }));
    await expect403(await h.api(`/api/team/files/personal/${mine.data.file.id}/copy`, { method: "POST", cookie: o, body: { targetScope: "shared", targetTeamId: teamId } }));
    // personal files are strictly per-owner (404, not even existence leak)
    assert.equal((await h.api(`/api/team/files/personal/${pid}`, { cookie: o })).status, 404);
    assert.equal((await h.api(`/api/team/files/personal/${pid}`, { method: "PUT", cookie: o, body: { source: "x" } })).status, 404);
    assert.equal((await h.api(`/api/team/files/personal/${pid}`, { method: "DELETE", cookie: o })).status, 404);
    assert.equal((await h.api(`/api/team/files/personal/${pid}/move`, { method: "POST", cookie: o, body: { targetScope: "personal" } })).status, 404);
    assert.equal((await h.api(`/api/team/files/personal/${pid}/versions`, { cookie: o })).status, 404);
    // listing the outsider's own team never contains the victim's data
    const own = await h.api(`/api/team/files?teamId=${outsiderTeamId}`, { cookie: o });
    assert.deepEqual([own.data.shared.length, own.data.personal.length], [0, 1]);
    assert.equal(JSON.stringify(own.data).includes("TOP SECRET"), false);
    assert.equal((await h.api("/api/team/trash", { cookie: o })).data.files.length, 0);
    assert.equal(JSON.stringify((await h.api("/api/team/trash", { cookie: o })).data).includes("TRASHED SECRET"), false);
    // cross-tenant move via tampered targetTeamId on a shared file
    await expect403(await h.api(`/api/team/files/shared/${id}/move`, { method: "POST", cookie: o, body: { targetScope: "shared", targetTeamId: outsiderTeamId } }));
  });

  it("supports file CRUD with metadata, optimistic 409 Conflict + force, validation and size limits", async () => {
    const h = createTestHarness({ MAX_FILE_BYTES: "2048" });
    const a = await h.signup("Ann", "ann@x.test");
    const team = (await h.api("/api/team/teams", { method: "POST", cookie: a.cookie, body: { name: "T" } })).data.team;
    const b = await h.signup("Ben", "ben@x.test", PW, {
      inviteToken: (await h.api(`/api/team/teams/${team.id}/invites`, { method: "POST", cookie: a.cookie, body: {} })).data.invite.token,
    });

    assert.equal((await mkFile(h, a.cookie, { scope: "bogus" })).data.error, "invalid_scope");
    assert.equal((await mkFile(h, a.cookie, { scope: "shared", name: "x" })).data.error, "team_id_required");
    assert.equal((await mkFile(h, a.cookie, { name: "" })).data.error, "Filename cannot be empty");
    assert.equal((await mkFile(h, a.cookie, { name: "ok", folder: "a/../b" })).data.error, "Invalid folder path");
    const tooBig = await mkFile(h, a.cookie, { name: "big", source: "x".repeat(3000) });
    assert.equal(tooBig.status, 413);
    assert.equal(tooBig.data.error, "source_too_large");

    const created = await mkFile(h, a.cookie, {
      scope: "shared", teamId: team.id, folder: "/drafts//mill3/", name: "Housing", source: "v1", flavor: "mill3", material: "6061", note: "first",
    });
    assert.equal(created.status, 201);
    const file = created.data.file;
    assert.deepEqual([file.name, file.folder, file.version, file.flavor, file.material, file.teamId, file.scope], ["Housing.cnc", "drafts/mill3", 1, "mill3", "6061", team.id, "shared"]);
    assert.equal(file.createdBy.id, a.user.id);

    const listed = await h.api(`/api/team/files?teamId=${team.id}`, { cookie: b.cookie });
    assert.equal("source" in listed.data.shared[0], false);
    assert.deepEqual(listed.data.folders.map((f) => f.path), ["drafts", "drafts/mill3"]);
    assert.equal((await h.api(`/api/team/files/shared/${file.id}`, { cookie: b.cookie })).data.file.source, "v1");
    assert.equal((await h.api(`/api/team/files/shared/nope`, { cookie: b.cookie })).status, 404);
    assert.equal((await h.api(`/api/team/files/shared/%E0%A4%A`, { cookie: b.cookie })).status, 400);

    // optimistic concurrency
    const save = await h.api(`/api/team/files/shared/${file.id}`, { method: "PUT", cookie: a.cookie, body: { source: "v2-ann", expectedVersion: 1, note: "ann edit" } });
    assert.equal(save.data.file.version, 2);
    const stale = await h.api(`/api/team/files/shared/${file.id}`, { method: "PUT", cookie: b.cookie, body: { source: "v2-ben", expectedVersion: 1 } });
    assert.equal(stale.status, 409);
    assert.equal(stale.data.error, "conflict");
    assert.equal(stale.data.current.source, "v2-ann");
    assert.equal(stale.data.current.updatedBy.id, a.user.id);
    const forced = await h.api(`/api/team/files/shared/${file.id}`, { method: "PUT", cookie: b.cookie, body: { source: "v3-ben", expectedVersion: 1, force: true, name: "Housing-B", folder: "released" } });
    assert.equal(forced.status, 200);
    assert.deepEqual([forced.data.file.version, forced.data.file.name, forced.data.file.folder, forced.data.file.updatedBy.id], [3, "Housing-B.cnc", "released", b.user.id]);
    assert.equal((await h.api(`/api/team/files/shared/${file.id}`, { method: "PUT", cookie: b.cookie, body: { source: "x".repeat(3000) } })).status, 413);
    assert.equal((await h.api(`/api/team/files/shared/${file.id}`, { method: "PUT", cookie: b.cookie, body: { name: "" } })).status, 400);
    // malformed bodies
    const bad = await h.api(`/api/team/files/shared/${file.id}`, { method: "PUT", cookie: b.cookie, body: "{not json" });
    assert.equal(bad.status, 400);
    assert.equal(bad.data.error, "Invalid JSON body");
    assert.equal((await h.api(`/api/team/files/shared/${file.id}`, { method: "PUT", cookie: b.cookie, body: "[1]" })).data.error, "JSON body must be an object");
    assert.equal((await h.api(`/api/team/files/shared/${file.id}`, { method: "PATCH", cookie: b.cookie, body: {} })).status, 404);
    assert.equal((await h.api("/api/team/unknown", { cookie: b.cookie })).status, 404);
  });

  it("enforces file-count quotas for personal and shared scopes (create, copy, move, restore)", async () => {
    const h = createTestHarness({ MAX_PERSONAL_FILES: "2", MAX_SHARED_FILES_PER_TEAM: "2" });
    const u = await h.signup("Quinn", "quinn@x.test");
    const team = (await h.api("/api/team/teams", { method: "POST", cookie: u.cookie, body: { name: "Q" } })).data.team;
    const p1 = await mkFile(h, u.cookie, { name: "p1", source: "1" });
    await mkFile(h, u.cookie, { name: "p2", source: "2" });
    const p3 = await mkFile(h, u.cookie, { name: "p3", source: "3" });
    assert.equal(p3.status, 403);
    assert.equal(p3.data.error, "quota_exceeded");
    await mkFile(h, u.cookie, { scope: "shared", teamId: team.id, name: "s1" });
    await mkFile(h, u.cookie, { scope: "shared", teamId: team.id, name: "s2" });
    assert.equal((await mkFile(h, u.cookie, { scope: "shared", teamId: team.id, name: "s3" })).data.error, "quota_exceeded");
    assert.equal((await h.api(`/api/team/files/personal/${p1.data.file.id}/copy`, { method: "POST", cookie: u.cookie, body: { targetScope: "shared", targetTeamId: team.id } })).data.error, "quota_exceeded");
    assert.equal((await h.api(`/api/team/files/personal/${p1.data.file.id}/move`, { method: "POST", cookie: u.cookie, body: { targetScope: "shared", targetTeamId: team.id } })).data.error, "quota_exceeded");
    assert.equal((await h.api(`/api/team/files/personal/${p1.data.file.id}/copy`, { method: "POST", cookie: u.cookie, body: { targetScope: "personal" } })).data.error, "quota_exceeded");
    // trash frees quota, restore re-checks it
    await h.api(`/api/team/files/personal/${p1.data.file.id}`, { method: "DELETE", cookie: u.cookie });
    assert.equal((await mkFile(h, u.cookie, { name: "p4", source: "4" })).status, 201);
    const blocked = await h.api(`/api/team/trash/personal/${p1.data.file.id}/restore`, { method: "POST", cookie: u.cookie });
    assert.equal(blocked.data.error, "quota_exceeded");
    // team quota on folder move across scopes
    await h.api("/api/team/folders", { method: "POST", cookie: u.cookie, body: { scope: "personal", path: "pf" } });
    const pf = await mkFile(h, u.cookie, { scope: "personal", name: "inpf", folder: "pf" }).catch(() => null);
    assert.ok(pf === null || pf.status === 403); // personal quota is full at this point
  });

  it("moves and copies Personal <-> Shared (and team <-> team) with collision-safe names", async () => {
    const { h, teamId, owner, editor, outsider } = await makeWorld();
    const orig = await mkFile(h, editor.cookie, { scope: "personal", folder: "wip", name: "housing.cnc", source: "src", flavor: "mill5" });
    const pid = orig.data.file.id;

    const copyShared = await h.api(`/api/team/files/personal/${pid}/copy`, { method: "POST", cookie: editor.cookie, body: { targetScope: "shared", targetTeamId: teamId, targetFolder: "released", targetName: "prod" } });
    assert.equal(copyShared.status, 201);
    assert.deepEqual([copyShared.data.file.scope, copyShared.data.file.teamId, copyShared.data.file.name, copyShared.data.file.version], ["shared", teamId, "prod.cnc", 1]);
    assert.notEqual(copyShared.data.file.id, pid);
    assert.equal((await h.api(`/api/team/files/personal/${pid}/copy`, { method: "POST", cookie: editor.cookie, body: { targetScope: "weird" } })).data.error, "invalid_target_scope");
    assert.equal((await h.api(`/api/team/files/personal/${pid}/copy`, { method: "POST", cookie: editor.cookie, body: { targetScope: "shared" } })).data.error, "team_id_required");

    // collision-safe copy naming (same folder): "(copy)" then "(copy 2)"
    const c1 = await h.api(`/api/team/files/personal/${pid}/copy`, { method: "POST", cookie: editor.cookie, body: { targetScope: "personal" } });
    const c2 = await h.api(`/api/team/files/personal/${pid}/copy`, { method: "POST", cookie: editor.cookie, body: { targetScope: "personal" } });
    assert.deepEqual([c1.data.file.name, c2.data.file.name], ["housing (copy).cnc", "housing (copy 2).cnc"]);
    assert.equal(c1.data.file.folder, "wip");
    // explicit target name wins
    const c3 = await h.api(`/api/team/files/personal/${pid}/copy`, { method: "POST", cookie: editor.cookie, body: { targetScope: "personal", targetName: "housing.cnc" } });
    assert.equal(c3.data.file.name, "housing.cnc");

    // move personal -> shared: version bump, same id, history note
    const mv = await h.api(`/api/team/files/personal/${pid}/move`, { method: "POST", cookie: editor.cookie, body: { targetScope: "shared", targetTeamId: teamId, targetFolder: "review" } });
    assert.equal(mv.status, 200);
    assert.deepEqual([mv.data.file.id, mv.data.file.scope, mv.data.file.version, mv.data.file.folder], [pid, "shared", 2, "review"]);
    assert.equal((await h.api(`/api/team/files/personal/${pid}`, { cookie: editor.cookie })).status, 404);
    const hist = await h.api(`/api/team/files/shared/${pid}/versions`, { cookie: owner.cookie });
    assert.equal(hist.data.versions[0].note, "Moved from personal to shared");
    // another member can see it; outsider cannot
    assert.equal((await h.api(`/api/team/files/shared/${pid}`, { cookie: owner.cookie })).status, 200);
    assert.equal((await h.api(`/api/team/files/shared/${pid}`, { cookie: outsider.cookie })).status, 403);
    // move shared -> personal (taking ownership as the mover) + rename
    const back = await h.api(`/api/team/files/shared/${pid}/move`, { method: "POST", cookie: owner.cookie, body: { targetScope: "personal", targetName: "mine", targetFolder: "bin" } });
    assert.deepEqual([back.data.file.scope, back.data.file.teamId, back.data.file.name, back.data.file.version], ["personal", null, "mine.cnc", 3]);
    assert.equal((await h.api(`/api/team/files/shared/${pid}`, { cookie: editor.cookie })).status, 404);
    // same-scope move = rename/relocate
    const rn = await h.api(`/api/team/files/personal/${pid}/move`, { method: "POST", cookie: owner.cookie, body: { targetName: "renamed", targetFolder: "" } });
    assert.deepEqual([rn.data.file.name, rn.data.file.folder, rn.data.file.version], ["renamed.cnc", "", 4]);

    // team <-> team move for a user in both teams
    const second = (await h.api("/api/team/teams", { method: "POST", cookie: owner.cookie, body: { name: "Second Team" } })).data.team;
    const sf = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "hop.cnc", source: "hop" });
    const hop = await h.api(`/api/team/files/shared/${sf.data.file.id}/move`, { method: "POST", cookie: owner.cookie, body: { targetScope: "shared", targetTeamId: second.id } });
    assert.equal(hop.data.file.teamId, second.id);
    assert.equal((await h.api(`/api/team/files/shared/${sf.data.file.id}`, { cookie: editor.cookie })).status, 403);
  });
});

// ---------------------------------------------------------------------------
// 5. Version history
// ---------------------------------------------------------------------------

describe("Version history — snapshots, preview and non-destructive restore", () => {
  it("records ordered snapshots, previews, restores without rewriting history and caps retention", async () => {
    const h = createTestHarness({ MAX_FILE_VERSIONS: "4" });
    const u = await h.signup("Vera", "vera@x.test");
    const created = await mkFile(h, u.cookie, { name: "hist", source: "one", note: "init" });
    const id = created.data.file.id;
    for (const [i, src] of ["two", "three", "four"].entries()) {
      await h.api(`/api/team/files/personal/${id}`, { method: "PUT", cookie: u.cookie, body: { source: src, expectedVersion: i + 1, note: `n${i + 2}` } });
    }
    const list = await h.api(`/api/team/files/personal/${id}/versions`, { cookie: u.cookie });
    assert.deepEqual(list.data.versions.map((v) => v.version), [4, 3, 2, 1]);
    assert.equal(list.data.versions[0].note, "n4");
    assert.equal(list.data.versions[3].note, "init");
    assert.equal(list.data.versions[0].sizeBytes, 4);
    assert.equal(list.data.versions[0].updatedBy.id, u.user.id);
    assert.equal("source" in list.data.versions[0], false);

    const snap = await h.api(`/api/team/files/personal/${id}/versions/2`, { cookie: u.cookie });
    assert.equal(snap.data.version.source, "two");
    assert.equal((await h.api(`/api/team/files/personal/${id}/versions/99`, { cookie: u.cookie })).data.error, "version_not_found");
    assert.equal((await h.api(`/api/team/files/personal/${id}/versions/0`, { cookie: u.cookie })).data.error, "invalid_version");

    const restored = await h.api(`/api/team/files/personal/${id}/versions/2/restore`, { method: "POST", cookie: u.cookie, body: {} });
    assert.equal(restored.status, 200);
    assert.deepEqual([restored.data.file.version, restored.data.file.source], [5, "two"]);
    const after = await h.api(`/api/team/files/personal/${id}/versions`, { cookie: u.cookie });
    assert.equal(after.data.versions[0].note, "Restored from v2");
    assert.deepEqual(after.data.versions.map((v) => v.version), [5, 4, 3, 2]); // retention = 4 -> oldest pruned
    assert.equal((await h.api(`/api/team/files/personal/${id}/versions/1/restore`, { method: "POST", cookie: u.cookie, body: {} })).status, 404);
    assert.equal((await h.api(`/api/team/files/personal/${id}/versions/1`, { method: "POST", cookie: u.cookie })).status, 404);
  });
});

// ---------------------------------------------------------------------------
// 6. Persistent folders
// ---------------------------------------------------------------------------

describe("Persistent folders — create, rename/move, delete modes", () => {
  it("creates empty folders and nested hierarchies, merging implicit parents in listings", async () => {
    const { h, teamId, editor } = await makeWorld();
    const mk = await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "personal", path: "/a//b/c/" } });
    assert.equal(mk.status, 201);
    assert.equal(mk.data.folder.path, "a/b/c");
    assert.deepEqual(mk.data.folders.map((f) => f.path), ["a", "a/b", "a/b/c"]);
    assert.equal((await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "personal", path: "" } })).data.error, "invalid_folder_path");
    assert.equal((await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "personal", path: "a/../b" } })).data.error, "Invalid folder path");
    assert.equal((await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "nope", path: "x" } })).data.error, "invalid_scope");
    assert.equal((await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "shared", path: "x" } })).data.error, "team_id_required");
    const sh = await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "shared", teamId, path: "prod/lathe" } });
    assert.equal(sh.status, 201);
    assert.equal(sh.data.folder.teamId, teamId);
    // idempotent
    assert.equal((await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "shared", teamId, path: "prod" } })).status, 201);
    await mkFile(h, editor.cookie, { scope: "shared", teamId, name: "f.cnc", folder: "implicit/only" });
    // legacy/implicit parents: folder rows removed, derived purely from file locations
    h.sql.db.prepare("DELETE FROM team_folders WHERE path LIKE 'implicit%'").run();
    const list = await h.api(`/api/team/files?teamId=${teamId}`, { cookie: editor.cookie });
    assert.deepEqual(list.data.folders.map((f) => `${f.scope}:${f.path}`), ["personal:a", "personal:a/b", "personal:a/b/c", "shared:implicit", "shared:implicit/only", "shared:prod", "shared:prod/lathe"]);
    assert.ok(list.data.folders.find((f) => f.path === "implicit").id.startsWith("implicit:shared:"));
  });

  it("renames nested folders (re-parenting files), moves them across scopes and rejects invalid moves", async () => {
    const { h, teamId, editor, viewer } = await makeWorld();
    await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "personal", path: "src/deep/empty" } });
    const f1 = await mkFile(h, editor.cookie, { name: "a", folder: "src", source: "a" });
    const f2 = await mkFile(h, editor.cookie, { name: "b", folder: "src/deep", source: "b" });
    const keep = await mkFile(h, editor.cookie, { name: "c", folder: "srcx", source: "c" });
    const ren = await h.api("/api/team/folders/rename", { method: "POST", cookie: editor.cookie, body: { scope: "personal", oldPath: "src", newPath: "dst/renamed" } });
    assert.equal(ren.status, 200);
    assert.equal(ren.data.movedFileCount, 2);
    assert.deepEqual(ren.data.files.map((f) => f.folder).sort(), ["dst/renamed", "dst/renamed/deep"]);
    const paths = ren.data.folders.map((f) => f.path);
    for (const p of ["dst", "dst/renamed", "dst/renamed/deep", "dst/renamed/deep/empty"]) assert.ok(paths.includes(p), p);
    const list = await h.api("/api/team/files", { cookie: editor.cookie });
    assert.equal(list.data.personal.find((f) => f.id === keep.data.file.id).folder, "srcx"); // prefix-safe matching
    assert.equal(list.data.folders.some((f) => f.path === "src" || f.path.startsWith("src/")), false);

    // invalid moves
    const into = await h.api("/api/team/folders/rename", { method: "POST", cookie: editor.cookie, body: { scope: "personal", oldPath: "dst", newPath: "dst/renamed/inner" } });
    assert.equal(into.data.error, "invalid_folder_move");
    assert.equal((await h.api("/api/team/folders/rename", { method: "POST", cookie: editor.cookie, body: { scope: "personal", oldPath: "", newPath: "x" } })).data.error, "invalid_folder_path");
    assert.equal((await h.api("/api/team/folders/rename", { method: "POST", cookie: editor.cookie, body: { scope: "shared", teamId, oldPath: "x", newPath: "y", targetScope: "nope" } })).data.error, "invalid_scope");
    assert.equal((await h.api("/api/team/folders/rename", { method: "POST", cookie: editor.cookie, body: { scope: "personal", targetScope: "shared", oldPath: "dst", newPath: "x" } })).data.error, "team_id_required");

    // cross-scope: personal -> shared
    const x = await h.api("/api/team/folders/rename", { method: "POST", cookie: editor.cookie, body: { scope: "personal", targetScope: "shared", targetTeamId: teamId, oldPath: "dst/renamed", newPath: "shared/moved" } });
    assert.equal(x.status, 200);
    assert.equal(x.data.scope, "shared");
    assert.equal(x.data.teamId, teamId);
    assert.deepEqual(x.data.files.map((f) => [f.scope, f.teamId]), [["shared", teamId], ["shared", teamId]]);
    assert.equal((await h.api(`/api/team/files/shared/${f1.data.file.id}`, { cookie: viewer.cookie })).data.file.folder, "shared/moved");
    assert.equal((await h.api(`/api/team/files/personal/${f2.data.file.id}`, { cookie: editor.cookie })).status, 404);
    // ...and a viewer cannot be the target of a shared move
    const vx = await h.api("/api/team/folders/rename", { method: "POST", cookie: viewer.cookie, body: { scope: "personal", targetScope: "shared", targetTeamId: teamId, oldPath: "a", newPath: "b" } });
    assert.equal(vx.data.error, "viewer_read_only");
    // shared -> personal
    const back = await h.api("/api/team/folders/rename", { method: "POST", cookie: editor.cookie, body: { scope: "shared", teamId, targetScope: "personal", oldPath: "shared/moved", newPath: "home" } });
    assert.equal(back.data.scope, "personal");
    assert.equal(back.data.movedFileCount, 2);
  });

  it("deletes folders by moving contents to the parent or by trashing them, honouring edit locks", async () => {
    const { h, teamId, owner, admin, editor } = await makeWorld();
    const a = await mkFile(h, editor.cookie, { scope: "shared", teamId, name: "a", folder: "p/q", source: "a" });
    const b = await mkFile(h, editor.cookie, { scope: "shared", teamId, name: "b", folder: "p/q/r", source: "b" });
    await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "shared", teamId, path: "p/q/empty" } });
    const mv = await h.api("/api/team/folders", { method: "DELETE", cookie: editor.cookie, body: { scope: "shared", teamId, path: "p/q" } });
    assert.equal(mv.status, 200);
    assert.deepEqual([mv.data.mode, mv.data.parentPath, mv.data.affectedFileIds.length], ["move_to_parent", "p", 2]);
    assert.equal((await h.api(`/api/team/files/shared/${a.data.file.id}`, { cookie: owner.cookie })).data.file.folder, "p");
    assert.equal((await h.api(`/api/team/files/shared/${b.data.file.id}`, { cookie: owner.cookie })).data.file.folder, "p");
    const flist = (await h.api(`/api/team/files?teamId=${teamId}`, { cookie: owner.cookie })).data.folders.map((f) => f.path);
    assert.deepEqual(flist, ["p"]);

    // trash mode honours locks held by others (423) unless forced by admin/owner
    await h.api(`/api/team/files/shared/${a.data.file.id}/lock`, { method: "POST", cookie: editor.cookie, body: {} });
    const locked = await h.api("/api/team/folders", { method: "DELETE", cookie: owner.cookie, body: { scope: "shared", teamId, path: "p", mode: "trash" } });
    assert.equal(locked.status, 423);
    assert.equal(locked.data.error, "file_locked");
    const forced = await h.api("/api/team/folders?scope=shared&teamId=" + teamId + "&path=p&mode=trash&forceUnlock=1", { method: "DELETE", cookie: admin.cookie });
    assert.equal(forced.status, 200);
    assert.equal(forced.data.affectedFileIds.length, 2);
    const trash = await h.api(`/api/team/trash?teamId=${teamId}`, { cookie: owner.cookie });
    assert.equal(trash.data.shared.length, 2);
    assert.equal((await h.api("/api/team/folders", { method: "DELETE", cookie: owner.cookie, body: { scope: "shared", teamId, path: "p", mode: "bogus" } })).data.error, "invalid_mode");
    assert.equal((await h.api("/api/team/folders", { method: "DELETE", cookie: owner.cookie, body: { scope: "shared", teamId, path: "" } })).data.error, "invalid_folder_path");
    // personal folder delete
    await mkFile(h, owner.cookie, { name: "pf", folder: "x/y", source: "z" });
    const pd = await h.api("/api/team/folders", { method: "DELETE", cookie: owner.cookie, body: { scope: "personal", path: "x", mode: "trash" } });
    assert.equal(pd.data.affectedFileIds.length, 1);
    assert.equal((await h.api("/api/team/trash", { cookie: owner.cookie })).data.personal.length, 1);
  });
});

// ---------------------------------------------------------------------------
// 7. Trash
// ---------------------------------------------------------------------------

describe("Trash — soft delete, restore and permanent purge", () => {
  it("soft-deletes keeping versions, restores, purges permanently and hides trashed files", async () => {
    const { h, teamId, owner, editor, viewer } = await makeWorld();
    const f = await mkFile(h, editor.cookie, { scope: "shared", teamId, name: "doomed", folder: "old/dir", source: "bye" });
    const id = f.data.file.id;
    await h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: editor.cookie, body: { source: "bye2" } });

    const del = await h.api(`/api/team/files/shared/${id}`, { method: "DELETE", cookie: editor.cookie });
    assert.equal(del.status, 200);
    assert.equal(del.data.trashed, true);
    assert.ok(del.data.deletedAt);
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { cookie: editor.cookie })).status, 404);
    assert.equal((await h.api(`/api/team/files?teamId=${teamId}`, { cookie: owner.cookie })).data.shared.length, 0);

    const trash = await h.api(`/api/team/trash?teamId=${teamId}`, { cookie: viewer.cookie }); // viewers can look
    assert.equal(trash.data.shared.length, 1);
    assert.equal(trash.data.files[0].deletedBy.id, editor.user.id);
    assert.equal(trash.data.files[0].deletedByName, "Eve Editor");
    assert.equal((await h.api("/api/team/trash", { cookie: owner.cookie })).data.shared.length, 1); // all-teams listing

    // viewers cannot restore/purge; unknown ids 404; scope mismatch 404
    assert.equal((await h.api(`/api/team/trash/shared/${id}/restore`, { method: "POST", cookie: viewer.cookie })).data.error, "viewer_read_only");
    assert.equal((await h.api(`/api/team/trash/shared/${id}`, { method: "DELETE", cookie: viewer.cookie })).data.error, "viewer_read_only");
    assert.equal((await h.api(`/api/team/trash/shared/nope/restore`, { method: "POST", cookie: owner.cookie })).status, 404);
    assert.equal((await h.api(`/api/team/trash/personal/${id}/restore`, { method: "POST", cookie: owner.cookie })).status, 404);

    const rest = await h.api(`/api/team/trash/shared/${id}/restore`, { method: "POST", cookie: owner.cookie });
    assert.equal(rest.status, 200);
    assert.equal(rest.data.file.source, "bye2");
    assert.equal(rest.data.file.deletedAt, undefined);
    assert.equal((await h.api(`/api/team/files/shared/${id}/versions`, { cookie: owner.cookie })).data.versions.length, 2); // history preserved
    assert.ok((await h.api(`/api/team/files?teamId=${teamId}`, { cookie: owner.cookie })).data.folders.some((x) => x.path === "old/dir"));
    assert.equal((await h.api(`/api/team/trash/shared/${id}/restore`, { method: "POST", cookie: owner.cookie })).status, 404); // not trashed anymore

    // permanent purge via trash and via ?permanent=1
    await h.api(`/api/team/files/shared/${id}`, { method: "DELETE", cookie: owner.cookie });
    const purge = await h.api(`/api/team/trash/shared/${id}`, { method: "DELETE", cookie: owner.cookie });
    assert.deepEqual([purge.data.ok, purge.data.permanent, purge.data.teamId], [true, true, teamId]);
    assert.equal(h.sql.db.prepare("SELECT COUNT(*) AS c FROM file_versions WHERE file_id = ?").get(id).c, 0);
    const g = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "gone", source: "x" });
    const hard = await h.api(`/api/team/files/shared/${g.data.file.id}?permanent=1`, { method: "DELETE", cookie: owner.cookie });
    assert.deepEqual([hard.data.trashed, hard.data.deletedAt], [false, null]);
    assert.equal((await h.api(`/api/team/trash?teamId=${teamId}`, { cookie: owner.cookie })).data.files.length, 0);

    // personal trash round trip
    const p = await mkFile(h, owner.cookie, { name: "p", source: "p" });
    await h.api(`/api/team/files/personal/${p.data.file.id}`, { method: "DELETE", cookie: owner.cookie });
    assert.equal((await h.api("/api/team/trash", { cookie: owner.cookie })).data.personal.length, 1);
    assert.equal((await h.api(`/api/team/trash/personal/${p.data.file.id}/restore`, { method: "POST", cookie: owner.cookie })).status, 200);
  });
});

// ---------------------------------------------------------------------------
// 8. Advisory edit locks
// ---------------------------------------------------------------------------

describe("Advisory edit locks — acquire, heartbeat, release, force and expiry", () => {
  it("returns 423 to others, lets holders write, and lets admins/owners force-unlock", async () => {
    const { h, teamId, owner, admin, editor, viewer } = await makeWorld();
    const f = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "lockme", source: "v1" });
    const id = f.data.file.id;

    assert.equal((await h.api(`/api/team/files/personal/${id}/lock`, { method: "POST", cookie: owner.cookie, body: {} })).data.error, "shared_scope_required");
    const lock = await h.api(`/api/team/files/shared/${id}/lock`, { method: "POST", cookie: editor.cookie, body: {} });
    assert.equal(lock.status, 200);
    assert.equal(lock.data.lock.lockedBy, editor.user.id);
    assert.equal(lock.data.file.lockedByName, "Eve Editor");

    // visible in listings and GETs
    assert.equal((await h.api(`/api/team/files?teamId=${teamId}`, { cookie: viewer.cookie })).data.shared[0].lockedBy, editor.user.id);
    // others: 423 on write/delete/move/lock/restore
    const checks = [
      () => h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: owner.cookie, body: { source: "x" } }),
      () => h.api(`/api/team/files/shared/${id}`, { method: "DELETE", cookie: owner.cookie }),
      () => h.api(`/api/team/files/shared/${id}/move`, { method: "POST", cookie: owner.cookie, body: { targetFolder: "z" } }),
      () => h.api(`/api/team/files/shared/${id}/lock`, { method: "POST", cookie: admin.cookie, body: {} }),
      () => h.api(`/api/team/files/shared/${id}/versions/1/restore`, { method: "POST", cookie: owner.cookie, body: {} }),
    ];
    for (const c of checks) {
      const r = await c();
      assert.equal(r.status, 423);
      assert.equal(r.data.error, "file_locked");
      assert.equal(r.data.lockedBy, editor.user.id);
    }
    // unlock without force by a non-holder is refused even for owners; holder can write and release
    const refused = await h.api(`/api/team/files/shared/${id}/unlock`, { method: "POST", cookie: owner.cookie, body: {} });
    assert.equal(refused.status, 403);
    assert.equal(refused.data.error, "lock_owner_required");
    const holderWrite = await h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: editor.cookie, body: { source: "holder", expectedVersion: 1 } });
    assert.equal(holderWrite.status, 200);
    assert.equal(holderWrite.data.file.lockedBy, editor.user.id);
    const released = await h.api(`/api/team/files/shared/${id}/unlock`, { method: "POST", cookie: editor.cookie, body: {} });
    assert.deepEqual([released.status, released.data.lock, released.data.file.lockedBy], [200, null, null]);
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: owner.cookie, body: { source: "free" } })).status, 200);
  });

  it("enforces lock-owner rules for unlock/force and clears locks on role downgrade or removal", async () => {
    const { h, teamId, owner, admin, editor, viewer } = await makeWorld();
    const f = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "k", source: "v1" });
    const id = f.data.file.id;
    const lockUrl = `/api/team/files/shared/${id}/lock`;
    const unlockUrl = `/api/team/files/shared/${id}/unlock`;
    await h.api(lockUrl, { method: "POST", cookie: editor.cookie, body: {} });

    // an equal-rank editor can't steal; unlock by non-holder without force is refused (403) for non-admins
    const peer = await h.signup("Pete Peer", "pete@acme.test", PW, {
      inviteToken: (await h.api(`/api/team/teams/${teamId}/invites`, { method: "POST", cookie: owner.cookie, body: { role: "member" } })).data.invite.token,
    });
    assert.equal((await h.api(lockUrl, { method: "POST", cookie: peer.cookie, body: { force: true } })).status, 423);
    const noForce = await h.api(unlockUrl, { method: "POST", cookie: peer.cookie, body: { force: true } });
    assert.equal(noForce.status, 403);
    assert.equal(noForce.data.error, "lock_owner_required");

    // holder writes through own lock; version bumps, lock stays
    const own = await h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: editor.cookie, body: { source: "v2", expectedVersion: 1 } });
    assert.equal(own.data.file.lockedBy, editor.user.id);
    // admin w/o force still blocked, with forceUnlock allowed and clears the lock
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: admin.cookie, body: { source: "x" } })).status, 423);
    const forced = await h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: admin.cookie, body: { source: "v3-admin", forceUnlock: true } });
    assert.equal(forced.status, 200);
    assert.equal(forced.data.file.lockedBy, null);
    // admin steals lock explicitly, owner force-unlocks, holder releases
    await h.api(lockUrl, { method: "POST", cookie: editor.cookie, body: {} });
    const steal = await h.api(lockUrl, { method: "POST", cookie: admin.cookie, body: { force: true } });
    assert.equal(steal.data.lock.lockedBy, admin.user.id);
    const ownerUnlock = await h.api(unlockUrl, { method: "POST", cookie: owner.cookie, body: { force: true } });
    assert.deepEqual([ownerUnlock.status, ownerUnlock.data.lock], [200, null]);
    await h.api(lockUrl, { method: "POST", cookie: editor.cookie, body: {} });
    assert.equal((await h.api(unlockUrl, { method: "POST", cookie: editor.cookie, body: {} })).data.file.lockedBy, null);

    // demoting a lock holder to viewer releases their locks; removal too
    await h.api(lockUrl, { method: "POST", cookie: editor.cookie, body: {} });
    await h.api(`/api/team/teams/${teamId}/members/${editor.user.id}/role`, { method: "PATCH", cookie: owner.cookie, body: { role: "viewer" } });
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { cookie: owner.cookie })).data.file.lockedBy, null);
    await h.api(lockUrl, { method: "POST", cookie: peer.cookie, body: {} });
    await h.api(`/api/team/teams/${teamId}/members/${peer.user.id}`, { method: "DELETE", cookie: owner.cookie });
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { cookie: owner.cookie })).data.file.lockedBy, null);
    assert.equal(viewer.user.email, "victor@acme.test");
  });

  it("expires stale locks after LOCK_TTL_MS, supports heartbeat refresh (HTTP + WS) and alarm sweeps", async () => {
    const { h, teamId, owner, editor } = await makeWorld({ LOCK_TTL_MS: "120", WS_HEARTBEAT_INTERVAL_MS: "50" });
    const f = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "ttl", source: "v1" });
    const id = f.data.file.id;
    const lock = await h.api(`/api/team/files/shared/${id}/lock`, { method: "POST", cookie: editor.cookie, body: {} });
    assert.ok(lock.data.lock.expiresAt);

    const ws = await h.connectWs(owner.cookie, `?teamId=${teamId}`);
    ws.drainMessages();
    // heartbeat via re-lock keeps it alive past the original deadline
    await sleep(80);
    assert.equal((await h.api(`/api/team/files/shared/${id}/lock`, { method: "POST", cookie: editor.cookie, body: {} })).status, 200);
    await sleep(80);
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: owner.cookie, body: { source: "x" } })).status, 423);
    // WS heartbeat from the holder keeps it alive too
    const editorWs = await h.connectWs(editor.cookie, `?teamId=${teamId}`);
    await sleep(80);
    await h.wsSend(editorWs, { type: "lock.heartbeat", fileId: id });
    await sleep(80);
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { cookie: owner.cookie })).data.file.lockedBy, editor.user.id);
    ws.drainMessages();
    // let it expire; the alarm sweep broadcasts file.lock(null)
    await sleep(200);
    await h.workspaceDo.alarm();
    const unlocks = ws.drainOfType("file.lock");
    assert.equal(unlocks.length, 1);
    assert.deepEqual([unlocks[0].id, unlocks[0].lock, unlocks[0].lockedBy], [id, null, null]);
    assert.equal((await h.api(`/api/team/files/shared/${id}`, { method: "PUT", cookie: owner.cookie, body: { source: "now-free" } })).status, 200);
    // lazy expiry on GET/PUT path as well
    await h.api(`/api/team/files/shared/${id}/lock`, { method: "POST", cookie: editor.cookie, body: {} });
    await sleep(160);
    assert.equal((await h.api(`/api/team/files?teamId=${teamId}`, { cookie: owner.cookie })).data.shared[0].lockedBy, null);
  });
});

// ---------------------------------------------------------------------------
// 9. Shared team tool cribs
// ---------------------------------------------------------------------------

describe("Shared team tool cribs", () => {
  it("syncs cribs per team with RBAC, size limits and tenant isolation", async () => {
    const { h, teamId, owner, editor, viewer, outsider, outsiderTeamId } = await makeWorld({ MAX_FILE_BYTES: "1024" });
    const empty = await h.api(`/api/team/cribs?teamId=${teamId}`, { cookie: viewer.cookie });
    assert.deepEqual([empty.data.crib, empty.data.payload, empty.data.updatedAt], [null, null, null]);
    assert.equal((await h.api("/api/team/cribs", { cookie: owner.cookie })).data.error, "team_id_required");

    const crib = { tools: [{ id: "T1", dia: 6 }], version: 1 };
    const put = await h.api("/api/team/cribs", { method: "PUT", cookie: editor.cookie, body: { teamId, crib } });
    assert.equal(put.status, 200);
    assert.deepEqual([put.data.crib, put.data.updatedBy, put.data.updatedByName], [crib, editor.user.id, "Eve Editor"]);
    assert.deepEqual((await h.api(`/api/team/cribs?teamId=${teamId}`, { cookie: viewer.cookie })).data.crib, crib);
    // `payload` alias + overwrite
    const crib2 = { tools: [] };
    assert.deepEqual((await h.api(`/api/team/cribs?teamId=${teamId}`, { method: "PUT", cookie: owner.cookie, body: { payload: crib2 } })).data.crib, crib2);
    assert.equal((await h.api("/api/team/cribs", { method: "PUT", cookie: owner.cookie, body: { teamId } })).data.error, "invalid_crib");
    for (const badCrib of [null, "text", 42, [1, 2]]) {
      const badRes = await h.api("/api/team/cribs", { method: "PUT", cookie: owner.cookie, body: { teamId, crib: badCrib } });
      assert.equal(badRes.status, 400);
      assert.equal(badRes.data.error, "invalid_crib");
    }
    assert.equal((await h.api("/api/team/cribs", { method: "PUT", cookie: owner.cookie, body: { crib: {} } })).data.error, "team_id_required");
    const big = await h.api("/api/team/cribs", { method: "PUT", cookie: owner.cookie, body: { teamId, crib: { blob: "x".repeat(2000) } } });
    assert.equal(big.status, 413);
    assert.equal(big.data.error, "crib_too_large");
    // outsider's tenant is fully separate
    assert.equal((await h.api(`/api/team/cribs?teamId=${teamId}`, { cookie: outsider.cookie })).status, 403);
    assert.equal((await h.api("/api/team/cribs", { method: "PUT", cookie: outsider.cookie, body: { teamId, crib: { evil: 1 } } })).status, 403);
    assert.equal((await h.api(`/api/team/cribs?teamId=${outsiderTeamId}`, { cookie: outsider.cookie })).data.crib, null);
    assert.deepEqual((await h.api(`/api/team/cribs?teamId=${teamId}`, { cookie: owner.cookie })).data.crib, crib2);
  });

  it("persists Tools & Setup bundles (toolCribs + setupPresets) per company across DO restarts", async () => {
    const { h, teamId, owner, editor, viewer, outsider, outsiderTeamId } = await makeWorld();
    const bundleA = {
      version: 1,
      toolCribs: [{ id: "crib_a", name: "Company A Haas VF2", flavor: "mill_3axis", tools: [{ assembly_id: "EM-12", tool_number: 1 }] }],
      activeToolCribIds: { mill_3axis: "crib_a" },
      setupPresets: { material: { family: "stainless", grade: "SS316L" }, workholding: { mill: { type: "soft_jaws" } } },
    };
    const bundleB = {
      version: 1,
      toolCribs: [{ id: "crib_b", name: "Company B Makino Cell", flavor: "mill_3axis", tools: [] }],
      activeToolCribIds: { mill_3axis: "crib_b" },
      setupPresets: { material: { family: "titanium", grade: "Ti-6Al-4V" } },
    };
    assert.equal((await h.api("/api/team/cribs", { method: "PUT", cookie: editor.cookie, body: { teamId, crib: bundleA } })).status, 200);
    assert.equal((await h.api("/api/team/cribs", { method: "PUT", cookie: outsider.cookie, body: { teamId: outsiderTeamId, payload: bundleB } })).status, 200);

    // Reboot Durable Object against same SQLite DB -> data & attribution persist
    const h2 = createTestHarness({}, { sql: h.sql });
    const reloadA = await h2.api(`/api/team/cribs?teamId=${teamId}`, { cookie: viewer.cookie });
    assert.equal(reloadA.status, 200);
    assert.deepEqual(reloadA.data.crib, bundleA);
    assert.equal(reloadA.data.updatedBy, editor.user.id);
    assert.equal(reloadA.data.updatedByName, "Eve Editor");
    const reloadB = await h2.api(`/api/team/cribs?teamId=${outsiderTeamId}`, { cookie: outsider.cookie });
    assert.deepEqual(reloadB.data.crib, bundleB);
    assert.equal((await h2.api(`/api/team/cribs?teamId=${teamId}`, { cookie: outsider.cookie })).status, 403);
    assert.equal(owner.user.email, "olivia@acme.test");
  });
});

// ---------------------------------------------------------------------------
// 10. Scoped real-time WebSocket
// ---------------------------------------------------------------------------

describe("WebSocket — scoped broadcasts, presence, subscribe and heartbeat eviction", () => {
  it("rejects non-upgrade and unauthenticated connections", async () => {
    const h = createTestHarness();
    const u = await h.signup("Wes", "wes@x.test");
    assert.equal((await h.api("/api/team/ws", { cookie: u.cookie })).status, 426);
    assert.equal((await h.api("/api/team/ws", { headers: { Upgrade: "websocket" } })).status, 401);
    assert.equal((await h.api("/api/team/ws", { method: "POST", cookie: u.cookie })).status, 405);
  });

  it("broadcasts per team/personal scope with zero cross-tenant leakage", async () => {
    const { h, teamId, owner, editor, viewer, outsider, outsiderTeamId } = await makeWorld();
    const wsOwner = await h.connectWs(owner.cookie, `?teamId=${teamId}`);
    const wsOwner2 = await h.connectWs(owner.cookie, `?teamId=${teamId}`);
    const wsEditor = await h.connectWs(editor.cookie, `?teamId=${teamId}`);
    const wsViewer = await h.connectWs(viewer.cookie, `?teamId=${teamId}`);
    const wsViewerNoSub = await h.connectWs(viewer.cookie); // connected but not subscribed to the team
    const wsOutsider = await h.connectWs(outsider.cookie, `?teamId=${outsiderTeamId}`);
    const wsOutsiderSpoof = await h.connectWs(outsider.cookie, `?teamId=${teamId}`); // forged initial teamId must be ignored
    const all = [wsOwner, wsOwner2, wsEditor, wsViewer, wsViewerNoSub, wsOutsider, wsOutsiderSpoof];
    for (const w of all) w.drainMessages();
    assert.equal(wsOutsiderSpoof.attachment.activeTeamId, null);

    // shared create -> subscribed members only
    const created = await mkFile(h, editor.cookie, { scope: "shared", teamId, name: "live.cnc", source: "G1", folder: "f" });
    const fid = created.data.file.id;
    for (const w of [wsOwner, wsOwner2, wsEditor, wsViewer]) {
      const msgs = w.drainMessages();
      assert.equal(msgs.length, 1);
      assert.equal(msgs[0].type, "file.created");
      assert.equal(msgs[0].teamId, teamId);
      assert.equal(msgs[0].file.id, fid);
      assert.equal("source" in msgs[0].file, false);
      assert.equal(msgs[0].by.id, editor.user.id);
    }
    for (const w of [wsViewerNoSub, wsOutsider, wsOutsiderSpoof]) assert.deepEqual(w.drainMessages(), []);

    // update carries inline source; personal events only go to the owner's sockets
    await h.api(`/api/team/files/shared/${fid}`, { method: "PUT", cookie: editor.cookie, body: { source: "G2", note: "n" } });
    const upd = wsOwner.drainMessages();
    assert.deepEqual([upd[0].type, upd[0].source, upd[0].content, upd[0].note, upd[0].file.version], ["file.updated", "G2", "G2", "n", 2]);
    for (const w of [wsOwner2, wsEditor, wsViewer]) w.drainMessages();
    await mkFile(h, owner.cookie, { name: "private.cnc", source: "p" });
    assert.equal(wsOwner.drainMessages().length, 1);
    assert.equal(wsOwner2.drainMessages().length, 1);
    for (const w of [wsEditor, wsViewer, wsViewerNoSub, wsOutsider, wsOutsiderSpoof]) assert.deepEqual(w.drainMessages(), []);

    // delete -> trashed flag; restore re-emits created
    await h.api(`/api/team/files/shared/${fid}`, { method: "DELETE", cookie: editor.cookie });
    const del = wsViewer.drainMessages().filter((m) => m.type === "file.deleted");
    assert.deepEqual([del[0].id, del[0].trashed], [fid, true]);
    await h.api(`/api/team/trash/shared/${fid}/restore`, { method: "POST", cookie: owner.cookie });
    assert.equal(wsViewer.drainMessages().find((m) => m.type === "file.created").note, "Restored from Trash");

    // folder + crib + lock events
    for (const w of all) w.drainMessages();
    await h.api("/api/team/folders", { method: "POST", cookie: editor.cookie, body: { scope: "shared", teamId, path: "ev/a" } });
    assert.equal(wsOwner.drainMessages()[0].type, "folder.created");
    await h.api("/api/team/folders/rename", { method: "POST", cookie: editor.cookie, body: { scope: "shared", teamId, oldPath: "ev", newPath: "ev2" } });
    assert.equal(wsOwner.drainMessages()[0].type, "folder.updated");
    await h.api("/api/team/folders", { method: "DELETE", cookie: editor.cookie, body: { scope: "shared", teamId, path: "ev2" } });
    assert.equal(wsOwner.drainMessages()[0].type, "folder.deleted");
    await h.api("/api/team/cribs", { method: "PUT", cookie: editor.cookie, body: { teamId, crib: { a: 1 } } });
    const crib = wsViewer.drainMessages().find((m) => m.type === "crib.updated");
    assert.deepEqual([crib.teamId, crib.crib, crib.updatedByName], [teamId, { a: 1 }, "Eve Editor"]);
    await h.api(`/api/team/files/shared/${fid}/lock`, { method: "POST", cookie: editor.cookie, body: {} });
    const lk = wsViewer.drainMessages().find((m) => m.type === "file.lock");
    assert.deepEqual([lk.fileId, lk.lockedBy, lk.lock.name], [fid, editor.user.id, "Eve Editor"]);
    await h.api(`/api/team/files/shared/${fid}/unlock`, { method: "POST", cookie: editor.cookie, body: {} });
    assert.equal(wsViewer.drainMessages().find((m) => m.type === "file.lock").lock, null);
    for (const w of [wsViewerNoSub, wsOutsider, wsOutsiderSpoof]) assert.deepEqual(w.drainMessages(), []);

    // removing a member evicts their subscription (no more leakage)
    await h.api(`/api/team/teams/${teamId}/members/${viewer.user.id}`, { method: "DELETE", cookie: owner.cookie });
    const evict = wsViewer.drainMessages();
    assert.deepEqual([evict[0].type, evict[0].teamId], ["presence.state", null]);
    await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "after.cnc", source: "a" });
    assert.deepEqual(wsViewer.drainMessages(), []);
  });

  it("handles ping/pong, team.subscribe membership checks and presence with editing/line tracking", async () => {
    const { h, teamId, owner, editor, viewer, outsider, outsiderTeamId } = await makeWorld();
    const f = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "p.cnc", source: "x" });
    const fid = f.data.file.id;
    const wsO = await h.connectWs(owner.cookie);
    const wsE = await h.connectWs(editor.cookie);
    const wsV = await h.connectWs(viewer.cookie);
    const wsX = await h.connectWs(outsider.cookie);
    for (const w of [wsO, wsE, wsV, wsX]) assert.deepEqual(w.drainMessages(), [{ type: "presence.state", teamId: null, viewers: {} }]);

    await h.wsSend(wsO, { type: "ping" });
    assert.deepEqual(wsO.drainMessages(), [{ type: "pong" }]);
    await h.wsSend(wsO, "not an object");
    await workspaceRaw(h, wsO, "garbage{");

    // subscribe rules
    await h.wsSend(wsX, { type: "team.subscribe", teamId });
    assert.deepEqual(wsX.drainMessages(), [{ type: "error", error: "forbidden", teamId }]);
    assert.equal(wsX.attachment.activeTeamId, null);
    for (const w of [wsO, wsE, wsV]) {
      await h.wsSend(w, { type: "team.subscribe", teamId });
      assert.equal(w.drainMessages()[0].teamId, teamId);
    }
    // presence requires an active team subscription; ignores foreign teamId and unknown scope
    await h.wsSend(wsX, { type: "presence.open", scope: "shared", fileId: fid });
    assert.deepEqual(wsX.drainMessages(), []);
    await h.wsSend(wsE, { type: "presence.open", scope: "shared", fileId: fid, teamId: outsiderTeamId });
    for (const w of [wsO, wsE, wsV]) assert.deepEqual(w.drainMessages(), []);

    await h.wsSend(wsE, { type: "presence.open", scope: "shared", fileId: fid });
    let state = wsO.drainMessages().at(-1);
    assert.deepEqual(state.viewers[fid].map((v) => [v.id, v.editing, v.line]), [[editor.user.id, false, null]]);
    await h.wsSend(wsE, { type: "presence.editing", fileId: fid, editing: true, line: 42.9 });
    state = wsV.drainMessages().at(-1);
    assert.deepEqual(state.viewers[fid].map((v) => [v.editing, v.line]), [[true, 42]]);
    await h.wsSend(wsE, { type: "presence.editing", editing: true, line: 7 }); // fileId omitted -> keeps current file
    assert.deepEqual(wsO.drainMessages().at(-1).viewers[fid][0].line, 7);
    await h.wsSend(wsV, { type: "presence.open", fileId: fid });
    assert.equal(wsO.drainMessages().at(-1).viewers[fid].length, 2);
    // outsider sockets never get presence of a foreign team
    assert.deepEqual(wsX.drainMessages(), []);

    // personal-scope open clears the shared presence; moving file out clears everyone
    await h.wsSend(wsV, { type: "presence.open", scope: "personal", fileId: "whatever" });
    assert.equal(wsO.drainMessages().at(-1).viewers[fid].length, 1);
    await h.api(`/api/team/files/shared/${fid}`, { method: "DELETE", cookie: owner.cookie });
    assert.deepEqual(wsO.drainMessages().find((m) => m.type === "presence.state").viewers, {});

    // switching team clears file presence, unsubscribing sends empty state, closing cleans up
    const f2 = await mkFile(h, owner.cookie, { scope: "shared", teamId, name: "q.cnc", source: "x" });
    await h.wsSend(wsE, { type: "presence.open", fileId: f2.data.file.id });
    wsO.drainMessages();
    wsE.drainMessages();
    await h.wsSend(wsE, { type: "team.subscribe", teamId: null });
    assert.deepEqual(wsE.drainMessages(), [{ type: "presence.state", teamId: null, viewers: {} }]);
    assert.deepEqual(wsO.drainMessages().at(-1).viewers, {});
    await h.wsSend(wsE, { type: "team.subscribe", teamId });
    await h.wsSend(wsE, { type: "presence.open", fileId: f2.data.file.id });
    wsO.drainMessages();
    await h.disconnectWs(wsE);
    assert.deepEqual(wsO.drainMessages().at(-1).viewers, {});
  });

  it("evicts zombie sockets via alarm ping/pong while keeping live clients open", async () => {
    const { h, teamId, owner, editor } = await makeWorld({ WS_HEARTBEAT_INTERVAL_MS: "60" });
    const live = await h.connectWs(owner.cookie, `?teamId=${teamId}`);
    const zombie = await h.connectWs(editor.cookie, `?teamId=${teamId}`);
    const silent = await h.connectWs(editor.cookie, `?teamId=${teamId}`); // never speaks the heartbeat protocol
    assert.ok(h.getAlarm());
    await h.wsSend(live, { type: "ping" });
    await h.wsSend(zombie, { type: "ping" });
    live.drainMessages();
    zombie.drainMessages();
    silent.drainMessages();

    for (let i = 0; i < 4; i++) {
      await sleep(40);
      await h.workspaceDo.alarm();
      await h.wsSend(live, { type: "pong" }); // live client answers every server ping
    }
    assert.equal(live.closed, false);
    assert.ok(live.drainMessages().some((m) => m.type === "ping"));
    assert.equal(zombie.closed, true);
    assert.equal(zombie.closeInfo.code, 1001);
    assert.equal(silent.closed, false); // legacy clients that never spoke the protocol are not evicted by silence
    // a socket whose send() throws is dropped
    silent.closed = true;
    await h.workspaceDo.alarm();
    assert.equal(h.workspaceDo.ctx.getWebSockets().includes(silent), false);
    // alarm reschedules while sockets exist and stops when none remain
    assert.ok(h.getAlarm());
    await h.disconnectWs(live);
  });
});

/** Send a raw (non-JSON) frame to the DO. */
function workspaceRaw(h, ws, raw) {
  return h.workspaceDo.webSocketMessage(ws, raw);
}

// ---------------------------------------------------------------------------
// 11. v1 -> v2 storage migration
// ---------------------------------------------------------------------------

describe("v1 -> v2 Durable Object SQLite migration", () => {
  function seedV1(sql) {
    sql.db.exec(`CREATE TABLE team_files (
      id TEXT PRIMARY KEY, scope TEXT NOT NULL, owner_id TEXT, folder TEXT NOT NULL DEFAULT '',
      name TEXT NOT NULL, source TEXT NOT NULL, flavor TEXT, material TEXT,
      version INTEGER NOT NULL DEFAULT 1, created_by_json TEXT NOT NULL, updated_by_json TEXT NOT NULL,
      created_at TEXT NOT NULL, updated_at TEXT NOT NULL)`);
    sql.db.exec("CREATE INDEX idx_team_files_scope_owner_updated ON team_files (scope, owner_id, updated_at)");
    const alice = { id: "oid-alice", email: "alice@org.test", name: "Alice" };
    const bob = { id: "oid-bob", email: "Bob@org.test", name: "Bob" };
    const ins = sql.db.prepare(
      `INSERT INTO team_files (id, scope, owner_id, folder, name, source, flavor, material, version, created_by_json, updated_by_json, created_at, updated_at)
       VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)`,
    );
    ins.run("f-shared-1", "shared", null, "prod/lathe", "shaft.cnc", "SHARED SRC", "lathe", "4140", 3, JSON.stringify(alice), JSON.stringify(bob), "2025-01-01T00:00:00.000Z", "2025-02-01T00:00:00.000Z");
    ins.run("f-personal-a", "personal", "oid-alice", "wip", "mine.cnc", "ALICE SRC", null, null, 1, JSON.stringify(alice), JSON.stringify(alice), "2025-01-02T00:00:00.000Z", "2025-01-02T00:00:00.000Z");
    ins.run("f-personal-b", "personal", "oid-bob", "", "bobs.cnc", "BOB SRC", null, null, 2, JSON.stringify(bob), JSON.stringify(bob), "2025-01-03T00:00:00.000Z", "2025-01-04T00:00:00.000Z");
    return { alice, bob };
  }

  it("upgrades a v1 database in place: adopts shared files into an org team, keeps personal files and seeds history", async () => {
    const sql = createMockDoSql();
    const { alice, bob } = seedV1(sql);
    const h = createTestHarness({ ORG_NAME: "Legacy Org" }, { sql });

    // schema upgraded + version recorded
    const cols = sql.db.prepare("SELECT name FROM pragma_table_info('team_files')").all().map((c) => c.name);
    for (const c of ["team_id", "deleted_at", "deleted_by", "locked_by", "locked_at"]) assert.ok(cols.includes(c), c);
    assert.equal(sql.db.prepare("SELECT value FROM meta WHERE key = 'schema_version'").get().value, "2");
    assert.equal(sql.db.prepare("SELECT COUNT(*) AS c FROM team_files").get().c, 3); // nothing lost
    assert.equal(sql.db.prepare("SELECT COUNT(*) AS c FROM file_versions").get().c, 3); // history seeded

    // legacy Entra users (identified by existing cookie) keep access to what they had
    const aliceCookie = await h.authCookieFor(alice);
    const bobCookie = await h.authCookieFor(bob);
    const aliceTeams = await h.api("/api/team/teams", { cookie: aliceCookie });
    assert.equal(aliceTeams.data.teams.length, 1);
    const team = aliceTeams.data.teams[0];
    assert.deepEqual([team.name, team.role, team.memberCount], ["Legacy Org", "owner", 2]); // earliest author becomes owner
    assert.equal((await h.api("/api/team/teams", { cookie: bobCookie })).data.teams[0].role, "member");

    const aliceFiles = await h.api(`/api/team/files?teamId=${team.id}`, { cookie: aliceCookie });
    assert.deepEqual([aliceFiles.data.personal.map((f) => f.id), aliceFiles.data.shared.map((f) => f.id)], [["f-personal-a"], ["f-shared-1"]]);
    const shared = await h.api("/api/team/files/shared/f-shared-1", { cookie: bobCookie });
    assert.deepEqual([shared.data.file.source, shared.data.file.teamId, shared.data.file.version, shared.data.file.createdBy.id], ["SHARED SRC", team.id, 3, "oid-alice"]);
    // personal isolation preserved
    assert.equal((await h.api("/api/team/files/personal/f-personal-a", { cookie: bobCookie })).status, 404);
    assert.equal((await h.api("/api/team/files/personal/f-personal-b", { cookie: bobCookie })).data.file.source, "BOB SRC");
    // folders derived from legacy files; history snapshot present and restorable
    assert.ok(aliceFiles.data.folders.some((f) => f.scope === "shared" && f.path === "prod/lathe"));
    const hist = await h.api("/api/team/files/shared/f-shared-1/versions", { cookie: bobCookie });
    assert.deepEqual([hist.data.versions[0].version, hist.data.versions[0].note], [3, "Migrated from v1"]);
    const edit = await h.api("/api/team/files/shared/f-shared-1", { method: "PUT", cookie: bobCookie, body: { source: "v4", expectedVersion: 3 } });
    assert.equal(edit.data.file.version, 4);

    // a brand-new Entra/dev user auto-joins the legacy org team (v1 "everyone in the org shares" semantics)
    const carolCookie = await h.authCookieFor({ id: "oid-carol", email: "carol@org.test", name: "Carol" });
    const carolTeams = await h.api("/api/team/teams", { cookie: carolCookie });
    assert.deepEqual([carolTeams.data.teams[0].id, carolTeams.data.teams[0].role], [team.id, "member"]);
    // ...but password-signup tenants never do
    const dan = await h.signup("Dan", "dan@elsewhere.test");
    assert.deepEqual((await h.api("/api/team/teams", { cookie: dan.cookie })).data.teams, []);
    assert.equal((await h.api(`/api/team/files/shared/f-shared-1`, { cookie: dan.cookie })).status, 403);
  });

  it("is idempotent across DO restarts, honours LEGACY_AUTO_JOIN=false and skips org-team creation without shared files", async () => {
    const sql = createMockDoSql();
    seedV1(sql);
    const h1 = createTestHarness({}, { sql });
    const teamCount = () => sql.db.prepare("SELECT COUNT(*) AS c FROM teams").get().c;
    assert.equal(teamCount(), 1);
    const versions = sql.db.prepare("SELECT COUNT(*) AS c FROM file_versions").get().c;
    // second boot against the migrated database performs no duplicate migration
    const h2 = createTestHarness({ LEGACY_AUTO_JOIN: "false" }, { sql });
    assert.equal(teamCount(), 1);
    assert.equal(sql.db.prepare("SELECT COUNT(*) AS c FROM file_versions").get().c, versions);
    const eveCookie = await h2.authCookieFor({ id: "oid-eve", email: "eve@org.test", name: "Eve" });
    assert.deepEqual((await h2.api("/api/team/teams", { cookie: eveCookie })).data.teams, []); // auto-join disabled
    assert.equal(typeof h1.workspaceDo.legacyTeamId, "string");
    assert.equal(h2.workspaceDo.legacyTeamId, null);

    // v1 DB with only personal files -> users created, no org team
    const sql2 = createMockDoSql();
    sql2.db.exec(`CREATE TABLE team_files (
      id TEXT PRIMARY KEY, scope TEXT NOT NULL, owner_id TEXT, folder TEXT NOT NULL DEFAULT '', name TEXT NOT NULL,
      source TEXT NOT NULL, flavor TEXT, material TEXT, version INTEGER NOT NULL DEFAULT 1,
      created_by_json TEXT NOT NULL, updated_by_json TEXT NOT NULL, created_at TEXT NOT NULL, updated_at TEXT NOT NULL)`);
    const u = JSON.stringify({ id: "oid-z", email: "z@org.test", name: "Z" });
    sql2.db.prepare(`INSERT INTO team_files VALUES ('p1','personal','oid-z','','z.cnc','S',NULL,NULL,1,?,?,'2025-01-01T00:00:00.000Z','2025-01-01T00:00:00.000Z')`).run(u, u);
    const h3 = createTestHarness({}, { sql: sql2 });
    assert.equal(sql2.db.prepare("SELECT COUNT(*) AS c FROM teams").get().c, 0);
    assert.equal(sql2.db.prepare("SELECT COUNT(*) AS c FROM users").get().c, 1);
    const z = await h3.authCookieFor({ id: "oid-z", email: "z@org.test", name: "Z" });
    assert.equal((await h3.api("/api/team/files/personal/p1", { cookie: z })).data.file.source, "S");
  });

  it("creates the full v2 schema from scratch (fresh Durable Object)", () => {
    const h = createTestHarness();
    const tables = h.sql.db.prepare("SELECT name FROM sqlite_master WHERE type = 'table'").all().map((t) => t.name);
    for (const t of ["users", "teams", "team_members", "team_invites", "team_files", "team_folders", "team_cribs", "file_versions", "meta"]) {
      assert.ok(tables.includes(t), t);
    }
    assert.equal(h.workspaceDo.legacyTeamId, null);
  });
});

// ---------------------------------------------------------------------------
// 12. Node <-> Cloudflare contract parity
// ---------------------------------------------------------------------------

describe("Node <-> Cloudflare parity", () => {
  it("returns the same error codes for identical invalid requests", async () => {
    const h = createTestHarness();
    const u = await h.signup("Par", "par@x.test");
    const probes = [
      [{ scope: "nope" }, "invalid_scope"],
      [{ scope: "shared" }, "team_id_required"],
      [{ name: "" }, "Filename cannot be empty"],
    ];
    for (const [body, err] of probes) assert.equal((await mkFile(h, u.cookie, body)).data.error, err);
    assert.equal((await h.api("/api/team/trash/personal/none/restore", { method: "POST", cookie: u.cookie })).data.error, "not_found");
    assert.equal((await h.api("/api/team/files/personal/none/lock", { method: "POST", cookie: u.cookie, body: {} })).data.error, "shared_scope_required");
  });

  it("sets no-cache on entrypoints/sw.js/unversioned examples.json and immutable on ?v= static assets", async () => {
    const h = createTestHarness();
    for (const p of ["/studio.html", "/sw.js", "/manifest.webmanifest", "/examples.json"]) {
      const r = await h.callWorker(p);
      assert.equal(r.status, 200, p);
      assert.equal(r.headers.get("cache-control"), "private, no-cache, must-revalidate", p);
    }
    const ver = await h.callWorker("/clearnc-pwa.js?v=0.25.9");
    assert.equal(ver.status, 200);
    assert.equal(ver.headers.get("cache-control"), "public, max-age=31536000, immutable");
    const unver = await h.callWorker("/clearnc-pwa.js");
    assert.equal(unver.headers.get("cache-control"), "public, max-age=300");
  });
});
