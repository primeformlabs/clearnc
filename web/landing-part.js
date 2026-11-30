/**
 * ClearNC landing: the hero part in 3D.
 *
 * The sensor bracket from the hero screenshot (140 x 90 x 22, a 12 deep pocket round a bored boss,
 * four through holes) drawn on a 2D canvas with an orthographic camera. Every visible face is
 * filled with the part's own G-code, shaded by a fixed light, and an end mill, then a drill, run
 * that program over it while the caption shows the block being cut. Drag to orbit.
 *
 * No libraries: under an orthographic camera every flat face maps to the screen by an affine
 * transform, so a face is one clipped drawImage of the G-code texture, and a painter's sort of a
 * few dozen faces is enough for this part. Without JavaScript the CSS drawing stays in its place.
 */
(function () {
  'use strict';

  const host = document.querySelector('[data-part-3d]');
  const hero = document.querySelector('.hero');
  if (!host || !hero) return;
  const canvas = host.querySelector('canvas');
  const ctx = canvas && canvas.getContext('2d');
  if (!ctx) return;
  const captionOp = host.querySelector('[data-part-op]');
  const captionBlock = host.querySelector('[data-part-block]');
  const reduceMotion = window.matchMedia('(prefers-reduced-motion: reduce)');
  const DEG = Math.PI / 180;

  /* ---------- the part, in millimetres from the stock's lower corner ---------- */
  const PX = 140, PY = 90, PZ = 22;
  const PK = { x0: 25, y0: 20, x1: 115, y1: 70, z: 10 };
  const BOSS = { x: 70, y: 45, r: 12, bore: 4.5 };
  const HOLES = [[12, 12], [128, 12], [12, 78], [128, 78]];
  const HOLE_R = 4.5;
  const CENTER = [70, 45, 11];
  const LIGHT = norm([0.5, -0.15, 1]);

  function norm(a) { const l = Math.hypot(a[0], a[1], a[2]); return [a[0] / l, a[1] / l, a[2] / l]; }
  function dot(a, b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
  function clamp(v, lo, hi) { return v < lo ? lo : v > hi ? hi : v; }

  // A face: polygon, outward normal, which edges are real edges (not seams between top strips),
  // and the texture frame: origin, u (text runs along it) and v (lines run down it).
  function face(pts, n, u, v, o, opts) {
    return Object.assign({ pts, n, u, v, o, edges: pts.map(() => true), pocket: false }, opts || {});
  }
  const Z = PZ, F = PK.z;
  const TOP = [0, 0, Z];
  const faces = [
    // the top, in four strips round the pocket so the painter's sort sees the near strip in front
    face([[0, 0, Z], [PX, 0, Z], [PX, PK.y0, Z], [PK.x1, PK.y0, Z], [PK.x0, PK.y0, Z], [0, PK.y0, Z]],
      [0, 0, 1], [1, 0, 0], [0, 1, 0], TOP, { edges: [true, true, false, true, false, true], holes: [0, 1] }),
    face([[0, PK.y1, Z], [PK.x0, PK.y1, Z], [PK.x1, PK.y1, Z], [PX, PK.y1, Z], [PX, PY, Z], [0, PY, Z]],
      [0, 0, 1], [1, 0, 0], [0, 1, 0], TOP, { edges: [false, true, false, true, true, true], holes: [2, 3] }),
    face([[0, PK.y0, Z], [PK.x0, PK.y0, Z], [PK.x0, PK.y1, Z], [0, PK.y1, Z]],
      [0, 0, 1], [1, 0, 0], [0, 1, 0], TOP, { edges: [false, true, false, true] }),
    face([[PK.x1, PK.y0, Z], [PX, PK.y0, Z], [PX, PK.y1, Z], [PK.x1, PK.y1, Z]],
      [0, 0, 1], [1, 0, 0], [0, 1, 0], TOP, { edges: [false, true, false, true] }),
    // outer walls
    face([[0, 0, 0], [PX, 0, 0], [PX, 0, Z], [0, 0, Z]], [0, -1, 0], [-1, 0, 0], [0, 0, -1], [PX, 0, Z], { off: [8, 96] }),
    face([[0, PY, 0], [PX, PY, 0], [PX, PY, Z], [0, PY, Z]], [0, 1, 0], [1, 0, 0], [0, 0, -1], [0, PY, Z], { off: [12, 120] }),
    face([[0, 0, 0], [0, PY, 0], [0, PY, Z], [0, 0, Z]], [-1, 0, 0], [0, 1, 0], [0, 0, -1], [0, 0, Z], { off: [40, 70] }),
    face([[PX, 0, 0], [PX, PY, 0], [PX, PY, Z], [PX, 0, Z]], [1, 0, 0], [0, -1, 0], [0, 0, -1], [PX, PY, Z], { off: [30, 132] }),
    face([[0, 0, 0], [PX, 0, 0], [PX, PY, 0], [0, PY, 0]], [0, 0, -1], [1, 0, 0], [0, -1, 0], [0, PY, 0]),
    // the pocket: four walls facing in, and the floor
    face([[PK.x0, PK.y0, F], [PK.x0, PK.y1, F], [PK.x0, PK.y1, Z], [PK.x0, PK.y0, Z]], [1, 0, 0], [0, -1, 0], [0, 0, -1], [PK.x0, PK.y1, Z], { pocket: true, off: [20, 60] }),
    face([[PK.x1, PK.y0, F], [PK.x1, PK.y1, F], [PK.x1, PK.y1, Z], [PK.x1, PK.y0, Z]], [-1, 0, 0], [0, 1, 0], [0, 0, -1], [PK.x1, PK.y0, Z], { pocket: true, off: [50, 30] }),
    face([[PK.x0, PK.y0, F], [PK.x1, PK.y0, F], [PK.x1, PK.y0, Z], [PK.x0, PK.y0, Z]], [0, 1, 0], [1, 0, 0], [0, 0, -1], [PK.x0, PK.y0, Z], { pocket: true, off: [10, 140] }),
    face([[PK.x0, PK.y1, F], [PK.x1, PK.y1, F], [PK.x1, PK.y1, Z], [PK.x0, PK.y1, Z]], [0, -1, 0], [-1, 0, 0], [0, 0, -1], [PK.x1, PK.y1, Z], { pocket: true, off: [60, 4] }),
    face([[PK.x0, PK.y0, F], [PK.x1, PK.y0, F], [PK.x1, PK.y1, F], [PK.x0, PK.y1, F]], [0, 0, 1], [1, 0, 0], [0, 1, 0], [PK.x0, PK.y0, F], { pocket: true, floor: true, off: [40, 74] }),
  ];
  faces.forEach((f) => {
    f.centroid = f.pts.reduce((c, p) => [c[0] + p[0] / f.pts.length, c[1] + p[1] / f.pts.length, c[2] + p[2] / f.pts.length], [0, 0, 0]);
  });
  // the top strips sort by where they are, but share one texture frame so the text runs across them
  const BOSS_SEGMENTS = 36;

  /* ---------- the program: pocket with a helix entry, then G83 drilling ---------- */
  const TOOLS = {
    mill: { name: 'T2 ROUGH_12', r: 6, flute: 26, drill: false, rpm: 'S8000' },
    drill: { name: 'T4 DRILL_9', r: 4.5, flute: 34, drill: true, rpm: 'S2400' },
  };
  const program = buildProgram();

  function buildProgram() {
    const moves = [];
    const blocks = ['%', 'O1001 (SENSOR_BRACKET_VMC)'];
    let n = 0;
    let pos = [70, 45, 95];
    let last = { X: null, Y: null, Z: null };
    let op = null;
    const f3 = (v) => (Math.round(v * 1000) / 1000).toFixed(3);
    const word = (axis, value) => {
      const s = f3(value);
      if (last[axis] === s) return '';
      last[axis] = s;
      return ' ' + axis + s;
    };
    const coords = (p) => word('X', p[0] - 70) + word('Y', p[1] - 45) + word('Z', p[2] - PZ);
    function block(text) {
      n += 10;
      const s = 'N' + String(n).padStart(4, '0') + ' ' + text;
      blocks.push(s);
      return s;
    }
    function push(kind, pts, text, speed, extra) {
      const all = [pos].concat(pts);
      const cum = [0];
      for (let i = 1; i < all.length; i++) {
        cum.push(cum[i - 1] + Math.hypot(all[i][0] - all[i - 1][0], all[i][1] - all[i - 1][1], all[i][2] - all[i - 1][2]));
      }
      moves.push(Object.assign({ kind, pts: all, cum, len: cum[cum.length - 1], block: text, op, speed }, extra || {}));
      pos = all[all.length - 1];
    }
    const rapid = (p, extra) => push('G00', [p], block('G00' + coords(p)), 460, extra);
    const feed = (p, f, speed) => push('G01', [p], block('G01' + coords(p) + ' F' + f), speed || 130);
    function arc(cx, cy, r, a0, turns, z0, z1, cw, f) {
      const steps = Math.max(12, Math.round(Math.abs(turns) * 64));
      const pts = [];
      for (let i = 1; i <= steps; i++) {
        const a = a0 + (cw ? -1 : 1) * (i / steps) * turns * 2 * Math.PI;
        pts.push([cx + r * Math.cos(a), cy + r * Math.sin(a), z0 + (z1 - z0) * (i / steps)]);
      }
      const end = pts[pts.length - 1];
      const text = block((cw ? 'G02' : 'G03') + coords(end) + ' I' + f3(cx - pos[0]) + ' J' + f3(cy - pos[1]) + ' F' + f);
      push(cw ? 'G02' : 'G03', pts, text, 120);
    }

    block('G90 G54 G17 G21 G40 G49 G80');

    // OP 1: pocket round the boss, T2 rough_12
    op = { label: 'OP 1  POCKET', tool: TOOLS.mill, trail: true };
    rapid([70, 45, 95], { toolChange: TOOLS.mill, note: block('T2 M06 (ROUGH_12)') });
    block('S8000 M03');
    const hx = 45, hy = 45;
    rapid([hx + 3, hy, 60]);
    rapid([hx + 3, hy, PZ + 2]);
    for (let t = 0; t < 3; t++) arc(hx, hy, 3, 0, 1, PZ + 2 - t * 4.667, PZ + 2 - (t + 1) * 4.667, false, 600);
    feed([31, 64, PK.z], 1800);
    const ys = [64, 26];
    // left of the boss: six vertical passes
    for (let i = 0; i < 6; i++) feed([31 + i * 4.2, ys[i % 2 ? 0 : 1], PK.z], 1800), i < 5 && feed([31 + (i + 1) * 4.2, ys[i % 2 ? 0 : 1], PK.z], 1800);
    feed([52, 45, PK.z], 1800);
    arc(70, 45, 18, Math.PI, 1, PK.z, PK.z, true, 1500);
    feed([52, 26, PK.z], 1800);
    feed([88, 26, PK.z], 1800);
    // right of the boss
    for (let i = 0; i < 6; i++) feed([88 + i * 4.2, ys[i % 2], PK.z], 1800), i < 5 && feed([88 + (i + 1) * 4.2, ys[i % 2], PK.z], 1800);
    // finish the walls
    feed([109, 64, PK.z], 1200);
    feed([31, 64, PK.z], 1200);
    feed([31, 26, PK.z], 1200);
    feed([109, 26, PK.z], 1200);
    feed([109, 30, PK.z], 1200);
    rapid([109, 30, 60]);

    // OP 2: drill the four corners and the boss, T4 drill_9, G83 peck
    op = { label: 'OP 2  DRILL G83', tool: TOOLS.drill, trail: false };
    rapid([70, 45, 95], { toolChange: TOOLS.drill, note: block('T4 M06 (DRILL_9)') });
    block('S2400 M03');
    const holes = HOLES.concat([[BOSS.x, BOSS.y]]);
    holes.forEach((h, i) => {
      rapid([h[0], h[1], PZ + 3]);
      const cyc = i === 0
        ? block('G83' + coords([h[0], h[1], -3]) + ' R3.000 Q8.000 F300')
        : block(coords([h[0], h[1], -3]).trim());
      const pecks = [14, 6, -3];
      let top = PZ + 3;
      pecks.forEach((zp, k) => {
        if (k > 0) push('G00', [[h[0], h[1], top - 0.5]], cyc, 460);
        push('G01', [[h[0], h[1], zp]], cyc, 60, { drilling: true });
        push('G00', [[h[0], h[1], PZ + 3]], cyc, 460);
        top = zp;
      });
    });
    block('G80');
    rapid([70, 45, 95]);
    block('M05');
    block('M30');
    blocks.push('%');
    return { moves, text: blocks.join('  ') };
  }

  /* ---------- state ---------- */
  let dpr = 1, W = 0, H = 0, scale = 1, ox = 0, oy = 0;
  let C = [0, 0, 1], R = [1, 0, 0], U = [0, 1, 0], sinE = 0.5;
  const cam = { az: 45, el: 30 };
  const user = { az: 0, el: 0, vaz: 0, vel: 0, dragging: false, last: -1e9, resetting: false };
  const parallax = { x: 0, y: 0, tx: 0, ty: 0 };
  const run = { mi: 0, md: 0, pause: 0, fade: 1, started: false, revealStart: -1, reveal: 0 };
  let tool = TOOLS.mill;
  let tip = [70, 45, 95];
  let spin = 0;
  let cutting = false;
  let trails = [];
  let chips = [];
  let shownBlock = '';
  let shownOp = '';
  let colors = {};
  let mono = 'monospace';
  let sans = 'sans-serif';
  const tex = document.createElement('canvas');
  const K = 5; // texture pixels per millimetre
  let visible = true;
  let raf = 0;
  let lastT = 0;
  let clock = 0;

  /* ---------- theme: colours and the G-code texture ---------- */
  function readTheme() {
    const cs = getComputedStyle(document.documentElement);
    const get = (name, fallback) => (cs.getPropertyValue(name) || '').trim() || fallback;
    colors = {
      bg: get('--bg', '#0a0a0b'),
      ink: get('--ink', '#ededec'),
      ok: get('--ok', '#4cc283'),
      mark: get('--ink-3', '#66686e'),
      dark: (document.documentElement.getAttribute('data-theme') || 'dark') !== 'light',
    };
    colors.inkRgb = hexRgb(colors.ink);
    mono = get('--font-mono', 'monospace');
    sans = get('--font-body', 'sans-serif');
    buildTexture();
  }

  function hexRgb(hex) {
    const m = /^#?([0-9a-f]{6})$/i.exec(hex);
    if (!m) return [237, 237, 236];
    const v = parseInt(m[1], 16);
    return [(v >> 16) & 255, (v >> 8) & 255, v & 255];
  }

  function rgba(rgb, a) { return 'rgba(' + rgb[0] + ',' + rgb[1] + ',' + rgb[2] + ',' + a + ')'; }

  function buildTexture() {
    const size = 160 * K;
    tex.width = size;
    tex.height = size;
    const t = tex.getContext('2d');
    t.clearRect(0, 0, size, size);
    t.fillStyle = colors.ink;
    t.font = '400 ' + (2.3 * K) + 'px ' + mono;
    t.textBaseline = 'top';
    const cw = t.measureText('0').width || 2.3 * K * 0.6;
    const lh = 2.85 * K;
    const per = Math.floor(size / cw);
    const lines = Math.ceil(size / lh);
    let s = program.text;
    while (s.length < per * lines) s += '  ' + program.text;
    for (let i = 0; i < lines; i++) t.fillText(s.slice(i * per, (i + 1) * per), 0, i * lh);
  }

  /* ---------- camera and projection ---------- */
  function setCamera() {
    const az = cam.az * DEG, el = cam.el * DEG;
    const ca = Math.cos(az), sa = Math.sin(az), ce = Math.cos(el), se = Math.sin(el);
    C = [ca * ce, sa * ce, se];
    R = [sa, -ca, 0];
    U = [-ca * se, -sa * se, ce];
    sinE = se;
  }

  function S(p) {
    const d = [p[0] - CENTER[0], p[1] - CENTER[1], p[2] - CENTER[2]];
    return [ox + scale * dot(d, R), oy - scale * dot(d, U)];
  }

  function depth(p) { return dot([p[0] - CENTER[0], p[1] - CENTER[1], p[2] - CENTER[2]], C); }

  function shade(n) { return clamp(dot(n, LIGHT) / LIGHT[2], 0, 1); }

  function textAlpha(s) { return colors.dark ? 0.1 + 0.9 * s : 0.9 - 0.68 * s; }

  function resize() {
    const w = host.clientWidth;
    if (!w) return;
    W = w;
    H = Math.round(w * 436 / 641);
    dpr = Math.min(2, window.devicePixelRatio || 1);
    canvas.width = Math.round(W * dpr);
    canvas.height = Math.round(H * dpr);
    canvas.style.height = H + 'px';
    scale = Math.min(W / 216, H / 150);
    ox = W / 2;
    oy = H * 0.57;
    requestFrame();
  }

  /* ---------- drawing ---------- */
  function polyPath(pts) {
    ctx.beginPath();
    pts.forEach((p, i) => {
      const s = S(p);
      if (i) ctx.lineTo(s[0], s[1]); else ctx.moveTo(s[0], s[1]);
    });
    ctx.closePath();
  }

  // map texture pixels onto the plane through o spanned by u and v (both unit vectors, in mm)
  function texture(o, u, v, off, alpha) {
    const so = S([o[0] - u[0] * off[0] - v[0] * off[1], o[1] - u[1] * off[0] - v[1] * off[1], o[2] - u[2] * off[0] - v[2] * off[1]]);
    const k = scale / K * dpr;
    ctx.setTransform(k * dot(u, R), -k * dot(u, U), k * dot(v, R), -k * dot(v, U), so[0] * dpr, so[1] * dpr);
    ctx.globalAlpha = alpha;
    ctx.drawImage(tex, 0, 0);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.globalAlpha = 1;
  }

  function strokeEdges(pts, edges, alpha) {
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      if (!edges[i]) continue;
      const a = S(pts[i]), b = S(pts[(i + 1) % pts.length]);
      ctx.moveTo(a[0], a[1]);
      ctx.lineTo(b[0], b[1]);
    }
    ctx.globalAlpha = alpha;
    ctx.strokeStyle = colors.ink;
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  function drawFace(f) {
    polyPath(f.pts);
    ctx.fillStyle = colors.bg;
    ctx.fill();
    ctx.save();
    ctx.clip();
    texture(f.o, f.u, f.v, f.off || [0, 0], textAlpha(shade(f.n) * (f.pocket ? 0.72 : 1)));
    ctx.restore();
    if (f.floor) drawTrails();
    if (f.holes) f.holes.forEach((i) => drawHole(HOLES[i][0], HOLES[i][1], PZ, HOLE_R, PZ));
    strokeEdges(f.pts, f.edges, f.pocket ? 0.8 : 0.92);
  }

  function ellipsePath(c, r) {
    ctx.beginPath();
    ctx.ellipse(c[0], c[1], r * scale, Math.max(0.01, r * scale * sinE), 0, 0, Math.PI * 2);
  }

  // a through hole: its far wall shows inside the rim, and the tool when it is down the hole
  function drawHole(x, y, z, r, d) {
    const top = S([x, y, z]);
    ctx.save();
    ellipsePath(top, r);
    ctx.fillStyle = colors.bg;
    ctx.fill();
    ctx.clip();
    ctx.fillStyle = rgba(colors.inkRgb, colors.dark ? 0.22 : 0.3);
    ctx.fill();
    ellipsePath(S([x, y, z - d]), r);
    ctx.fillStyle = colors.bg;
    ctx.fill();
    if (tip[2] < PZ && Math.hypot(tip[0] - x, tip[1] - y) < r) drawTool(-Infinity, PZ);
    ctx.restore();
    ellipsePath(top, r);
    ctx.strokeStyle = colors.ink;
    ctx.globalAlpha = 0.85;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  function drawBoss() {
    const { x, y, r } = BOSS;
    const step = (2 * Math.PI) / BOSS_SEGMENTS;
    const arcLen = r * step;
    for (let k = 0; k < BOSS_SEGMENTS; k++) {
      const a0 = k * step, a1 = a0 + step, am = a0 + step / 2;
      const n = [Math.cos(am), Math.sin(am), 0];
      if (dot(n, C) <= 0.001) continue;
      const pts = [[x + r * Math.cos(a0), y + r * Math.sin(a0), PZ], [x + r * Math.cos(a1), y + r * Math.sin(a1), PZ],
        [x + r * Math.cos(a1), y + r * Math.sin(a1), PK.z], [x + r * Math.cos(a0), y + r * Math.sin(a0), PK.z]];
      polyPath(pts);
      ctx.fillStyle = colors.bg;
      ctx.fill();
      ctx.save();
      ctx.clip();
      // text runs clockwise round the boss, continuous from one facet to the next
      const u = [Math.sin(am), -Math.cos(am), 0];
      texture(pts[1], u, [0, 0, -1], [(BOSS_SEGMENTS - 1 - k) * arcLen, 30], textAlpha(shade(n) * 0.85));
      ctx.restore();
    }
    // the visible rim at the floor and the two silhouette lines
    const b = S([x, y, PK.z]), t = S([x, y, PZ]);
    ctx.beginPath();
    ctx.ellipse(b[0], b[1], r * scale, r * scale * sinE, 0, 0, Math.PI);
    ctx.moveTo(b[0] - r * scale, b[1]);
    ctx.lineTo(t[0] - r * scale, t[1]);
    ctx.moveTo(b[0] + r * scale, b[1]);
    ctx.lineTo(t[0] + r * scale, t[1]);
    ctx.strokeStyle = colors.ink;
    ctx.globalAlpha = 0.8;
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.globalAlpha = 1;
    // the top, with its bore
    ellipsePath(t, r);
    ctx.fillStyle = colors.bg;
    ctx.fill();
    ctx.save();
    ctx.clip();
    texture(TOP, [1, 0, 0], [0, 1, 0], [0, 0], textAlpha(1));
    ctx.restore();
    drawHole(x, y, PZ, BOSS.bore, PZ);
    ellipsePath(t, r);
    ctx.strokeStyle = colors.ink;
    ctx.globalAlpha = 0.92;
    ctx.lineWidth = 1.1;
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  function drawTrails() {
    if (!trails.length) return;
    ctx.save();
    ctx.globalAlpha = 0.95 * run.fade;
    ctx.strokeStyle = colors.ok;
    ctx.lineWidth = 1.4;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    trails.forEach((path) => {
      path.forEach((p, i) => {
        const s = S(p);
        if (i) ctx.lineTo(s[0], s[1]); else ctx.moveTo(s[0], s[1]);
      });
    });
    ctx.stroke();
    ctx.restore();
  }

  // one stretch of a vertical cylinder, from z0 up to z1
  function cylinder(z0, z1, r, flutes) {
    if (z1 <= z0) return;
    const b = S([tip[0], tip[1], z0]), t = S([tip[0], tip[1], z1]);
    const rx = r * scale, ry = Math.max(0.01, r * scale * sinE);
    ctx.beginPath();
    ctx.moveTo(b[0] - rx, b[1]);
    ctx.ellipse(b[0], b[1], rx, ry, 0, Math.PI, 0, true);
    ctx.lineTo(t[0] + rx, t[1]);
    ctx.ellipse(t[0], t[1], rx, ry, 0, 0, Math.PI, true);
    ctx.closePath();
    ctx.fillStyle = colors.bg;
    ctx.fill();
    const g = ctx.createLinearGradient(b[0] - rx, 0, b[0] + rx, 0);
    const a = colors.dark ? 0.75 : 0.6;
    g.addColorStop(0, rgba(colors.inkRgb, 0.14 * a));
    g.addColorStop(0.3, rgba(colors.inkRgb, 0.02 * a));
    g.addColorStop(0.78, rgba(colors.inkRgb, 0.2 * a));
    g.addColorStop(1, rgba(colors.inkRgb, 0.34 * a));
    ctx.fillStyle = g;
    ctx.fill();
    ctx.strokeStyle = colors.ink;
    ctx.globalAlpha = 0.9;
    ctx.lineWidth = 1;
    ctx.stroke();
    if (flutes) {
      ctx.beginPath();
      for (let f = 0; f < 2; f++) {
        let pen = false;
        for (let h = z0; h <= z1 + 0.01; h += 0.8) {
          const th = spin + f * Math.PI + (h - tip[2]) * 0.22;
          const front = Math.cos(th) > 0;
          const s = S([tip[0], tip[1], h]);
          const px = s[0] + rx * Math.sin(th), py = s[1] + ry * Math.cos(th);
          if (front) { if (pen) ctx.lineTo(px, py); else ctx.moveTo(px, py); }
          pen = front;
        }
      }
      ctx.globalAlpha = 0.6;
      ctx.stroke();
    }
    ctx.globalAlpha = 1;
  }

  function cone(z0, z1, r) {
    const p = S([tip[0], tip[1], z0]), b = S([tip[0], tip[1], z1]);
    const rx = r * scale, ry = Math.max(0.01, r * scale * sinE);
    ctx.beginPath();
    ctx.moveTo(p[0], p[1]);
    ctx.lineTo(b[0] - rx, b[1]);
    ctx.ellipse(b[0], b[1], rx, ry, 0, Math.PI, 0, true);
    ctx.closePath();
    ctx.fillStyle = colors.bg;
    ctx.fill();
    ctx.fillStyle = rgba(colors.inkRgb, colors.dark ? 0.22 : 0.16);
    ctx.fill();
    ctx.strokeStyle = colors.ink;
    ctx.globalAlpha = 0.9;
    ctx.lineWidth = 1;
    ctx.stroke();
    ctx.globalAlpha = 1;
  }

  // the tool, between two heights: flutes (or a drill point and flutes), shank, collet nut
  function drawTool(zFrom, zTo) {
    const z = tip[2], r = tool.r;
    const parts = [];
    if (tool.drill) {
      parts.push(['cone', z, z + r * 0.6, r]);
      parts.push(['cyl', z + r * 0.6, z + tool.flute, r, true]);
    } else {
      parts.push(['cyl', z, z + tool.flute, r, true]);
    }
    parts.push(['cyl', z + tool.flute, z + tool.flute + 16, r * 0.92, false]);
    parts.push(['cyl', z + tool.flute + 16, z + tool.flute + 26, r + 5, false]);
    parts.push(['cyl', z + tool.flute + 26, z + tool.flute + 90, r + 8, false]);
    parts.forEach((p) => {
      const a = Math.max(p[1], zFrom), b = Math.min(p[2], zTo);
      if (b <= a) return;
      if (p[0] === 'cone') {
        if (a === p[1] && b === p[2]) cone(a, b, p[3]);
        else cylinder(a, b, p[3] * 0.6, false);
      } else {
        cylinder(a, b, p[3], p[4]);
      }
    });
  }

  function drawChips() {
    if (!chips.length) return;
    ctx.fillStyle = colors.ink;
    chips.forEach((c) => {
      const s = S(c.p);
      ctx.globalAlpha = clamp(c.life / c.max, 0, 1) * 0.8;
      ctx.fillRect(s[0] - 0.8, s[1] - 0.8, 1.6, 1.6);
    });
    ctx.globalAlpha = 1;
  }

  // dimensions on the two bottom edges nearest the viewer, and the height at the corner between
  function drawDims() {
    const sx = C[0] >= 0 ? 1 : -1, sy = C[1] >= 0 ? 1 : -1;
    const nx = sx > 0 ? PX : 0, ny = sy > 0 ? PY : 0;
    ctx.save();
    ctx.strokeStyle = colors.ink;
    ctx.fillStyle = colors.ink;
    ctx.lineWidth = 0.9;
    const line = (a, b) => { const p = S(a), q = S(b); ctx.moveTo(p[0], p[1]); ctx.lineTo(q[0], q[1]); };
    const dotAt = (p) => { const s = S(p); ctx.moveTo(s[0] + 1.6, s[1]); ctx.arc(s[0], s[1], 1.6, 0, Math.PI * 2); };
    ctx.beginPath();
    const ya = ny + sy * 14;
    line([0, ny + sy * 3, 0], [0, ny + sy * 17, 0]);
    line([PX, ny + sy * 3, 0], [PX, ny + sy * 17, 0]);
    line([0, ya, 0], [PX, ya, 0]);
    const xa = nx + sx * 14;
    line([nx + sx * 3, 0, 0], [nx + sx * 17, 0, 0]);
    line([nx + sx * 3, PY, 0], [nx + sx * 17, PY, 0]);
    line([xa, 0, 0], [xa, PY, 0]);
    const hc = [nx + sx * 9, ny + sy * 9];
    line([hc[0], hc[1], 0], [hc[0], hc[1], PZ]);
    line([nx + sx * 2, ny + sy * 2, PZ], [nx + sx * 12, ny + sy * 12, PZ]);
    ctx.globalAlpha = 0.5;
    ctx.stroke();
    ctx.beginPath();
    [[0, ya, 0], [PX, ya, 0], [xa, 0, 0], [xa, PY, 0], [hc[0], hc[1], 0], [hc[0], hc[1], PZ]].forEach(dotAt);
    ctx.globalAlpha = 0.75;
    ctx.fill();
    ctx.font = '500 11.5px ' + sans;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    const label = (p, s) => { const q = S(p); ctx.fillText(s, q[0], q[1]); };
    label([70, ny + sy * 24, 0], '140');
    label([nx + sx * 24, 45, 0], '90');
    label([hc[0] + sx * 11, hc[1] + sy * 11, PZ / 2], '22');
    ctx.restore();
  }

  function render() {
    setCamera();
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.clearRect(0, 0, W, H);
    ctx.save();
    if (run.reveal < 1) {
      ctx.beginPath();
      ctx.rect(0, 0, W, H * run.reveal);
      ctx.clip();
    }
    // Draw order: whatever is inside the pocket can only be hidden by the top and the outer walls,
    // never hide them, so the pocket goes first (walls, then the floor with the cut path, then the
    // boss and the tool sorted between themselves), then the outside of the part.
    const shown = faces.filter((f) => dot(f.n, C) > 0.001);
    shown.filter((f) => f.pocket && !f.floor).forEach(drawFace);
    shown.filter((f) => f.floor).forEach(drawFace);
    const inPocket = [{ d: depth([BOSS.x, BOSS.y, 16]), draw: drawBoss }];
    const inHole = tip[2] < PZ && HOLES.concat([[BOSS.x, BOSS.y]]).some((h) => Math.hypot(tip[0] - h[0], tip[1] - h[1]) < HOLE_R + 0.5);
    if (tip[2] < PZ && !inHole) inPocket.push({ d: depth([tip[0], tip[1], Math.min(tip[2] + 6, PZ)]), draw: () => drawTool(-Infinity, PZ) });
    inPocket.sort((a, b) => a.d - b.d).forEach((it) => it.draw());
    shown.filter((f) => !f.pocket).sort((a, b) => depth(a.centroid) - depth(b.centroid)).forEach(drawFace);
    drawTool(PZ, Infinity);
    drawChips();
    drawDims();
    ctx.restore();
  }

  /* ---------- motion ---------- */
  function pointAt(m, d) {
    let i = 1;
    while (i < m.cum.length - 1 && m.cum[i] < d) i++;
    const a = m.pts[i - 1], b = m.pts[i];
    const seg = m.cum[i] - m.cum[i - 1] || 1;
    const t = clamp((d - m.cum[i - 1]) / seg, 0, 1);
    return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t];
  }

  function startMove(m) {
    if (m.toolChange) tool = m.toolChange;
    if (m.kind === 'G00' && trails.length && trails[trails.length - 1].length) trails.push([]);
    setCaption(m.op ? m.op.label + '  ' + m.op.tool.name : '', m.block);
  }

  function setCaption(op, block) {
    if (captionOp && op !== shownOp) { captionOp.textContent = op; shownOp = op; }
    if (captionBlock && block !== shownBlock) { captionBlock.textContent = block; shownBlock = block; }
  }

  function advance(dt) {
    const moves = program.moves;
    if (run.pause > 0) {
      run.pause -= dt;
      run.fade = clamp(run.pause / 0.8, 0, 1);
      if (run.pause <= 0) { run.mi = 0; run.md = 0; trails = []; run.fade = 1; }
      cutting = false;
      return;
    }
    let time = dt;
    cutting = false;
    while (time > 0 && run.mi < moves.length) {
      const m = moves[run.mi];
      if (run.md === 0) startMove(m);
      const need = (m.len - run.md) / m.speed;
      if (time < need) { run.md += time * m.speed; time = 0; }
      else { time -= need; run.md = 0; run.mi++; if (run.mi < moves.length) continue; }
      cutting = m.kind !== 'G00';
      tip = pointAt(m, run.md || m.len);
      if (cutting && m.op && m.op.trail) {
        if (!trails.length) trails.push([]);
        const path = trails[trails.length - 1];
        const lastP = path[path.length - 1];
        if (!lastP || Math.hypot(tip[0] - lastP[0], tip[1] - lastP[1], tip[2] - lastP[2]) > 0.7) path.push(tip.slice());
      }
    }
    if (run.mi >= moves.length) { run.pause = 2.2; setCaption('', 'M30  program end'); }
  }

  function spawnChips(dt) {
    if (!cutting || tip[2] > PZ + 1) return;
    const count = Math.random() < dt * 60 ? 2 : 0;
    for (let i = 0; i < count; i++) {
      const a = Math.random() * Math.PI * 2;
      const sp = 40 + Math.random() * 60;
      const life = 0.35 + Math.random() * 0.4;
      chips.push({
        p: [tip[0] + Math.cos(a) * tool.r, tip[1] + Math.sin(a) * tool.r, Math.max(tip[2], PK.z) + 1],
        v: [Math.cos(a) * sp, Math.sin(a) * sp, 50 + Math.random() * 90],
        life, max: life,
      });
    }
  }

  function updateChips(dt) {
    spawnChips(dt);
    chips = chips.filter((c) => {
      c.life -= dt;
      c.v[2] -= 420 * dt;
      c.p = [c.p[0] + c.v[0] * dt, c.p[1] + c.v[1] * dt, c.p[2] + c.v[2] * dt];
      return c.life > 0;
    });
  }

  function wrap180(a) { return ((a + 180) % 360 + 360) % 360 - 180; }

  function updateCamera(t, dt) {
    const still = reduceMotion.matches;
    const idleAz = still ? 45 : 45 + 13 * Math.sin(t * 0.19);
    const idleEl = still ? 30 : 30 + 3 * Math.sin(t * 0.15 + 1);
    parallax.x += (parallax.tx - parallax.x) * Math.min(1, dt * 3);
    parallax.y += (parallax.ty - parallax.y) * Math.min(1, dt * 3);
    if (!user.dragging) {
      user.az += user.vaz * dt;
      user.el += user.vel * dt;
      const decay = Math.exp(-dt * 3.5);
      user.vaz *= decay;
      user.vel *= decay;
      if (user.resetting || t - user.last > 3.5) {
        user.az = wrap180(user.az);
        const k = Math.min(1, dt * (user.resetting ? 6 : 1.4));
        user.az -= user.az * k;
        user.el -= user.el * k;
        if (Math.abs(user.az) < 0.05 && Math.abs(user.el) < 0.05) user.resetting = false;
      }
    }
    cam.az = idleAz + parallax.x * 8 + user.az;
    cam.el = clamp(idleEl - parallax.y * 5 + user.el, 12, 62);
  }

  function frame(now) {
    raf = 0;
    const t = now / 1000;
    const dt = lastT ? Math.min(0.05, t - lastT) : 0;
    lastT = t;
    clock = t;
    if (run.revealStart < 0) run.revealStart = t;
    run.reveal = reduceMotion.matches ? 1 : Math.min(1, Math.floor(((t - run.revealStart) / 1.3) * 26) / 26);
    updateCamera(t, dt);
    if (!reduceMotion.matches) {
      if (run.reveal >= 1) advance(dt);
      spin += dt * (cutting ? 26 : 12);
      updateChips(dt);
    }
    render();
    if (visible && !reduceMotion.matches) raf = requestAnimationFrame(frame);
    else lastT = 0;
  }

  function requestFrame() {
    if (!raf && W) raf = requestAnimationFrame(frame);
  }

  // with reduced motion the part holds still: the whole pocket path drawn, the drill parked above
  function staticState() {
    trails = [[]];
    program.moves.forEach((m) => {
      if (!m.op || !m.op.trail) return;
      if (m.kind === 'G00') { trails.push([]); return; }
      m.pts.forEach((p) => trails[trails.length - 1].push(p));
    });
    tool = TOOLS.mill;
    tip = [45, 45, PZ + 14];
    setCaption('OP 1  POCKET  T2 ROUGH_12', 'G01 X-18.000 Y19.000 Z-12.000 F1800');
  }

  /* ---------- interaction: drag to orbit, double-click to square up, the hero leans to the pointer ---------- */
  let lastX = 0, lastY = 0, lastMoveT = 0;
  canvas.addEventListener('pointerdown', (e) => {
    user.dragging = true;
    user.resetting = false;
    user.vaz = 0;
    user.vel = 0;
    lastX = e.clientX;
    lastY = e.clientY;
    lastMoveT = performance.now();
    host.classList.add('is-dragging');
    try { canvas.setPointerCapture(e.pointerId); } catch (_) { /* older browsers */ }
  });
  canvas.addEventListener('pointermove', (e) => {
    if (!user.dragging) return;
    const now = performance.now();
    const dx = e.clientX - lastX, dy = e.clientY - lastY;
    const step = Math.max(8, now - lastMoveT) / 1000;
    lastX = e.clientX;
    lastY = e.clientY;
    lastMoveT = now;
    user.az -= dx * 0.45;
    user.el += dy * 0.3;
    user.el = clamp(user.el, -24, 30);
    user.vaz = (-dx * 0.45) / step;
    user.vel = (dy * 0.3) / step;
    user.last = clock;
    requestFrame();
  });
  const endDrag = () => {
    if (!user.dragging) return;
    user.dragging = false;
    user.last = clock;
    if (performance.now() - lastMoveT > 80) { user.vaz = 0; user.vel = 0; }
    host.classList.remove('is-dragging');
    requestFrame();
  };
  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);
  canvas.addEventListener('dblclick', () => { user.resetting = true; user.vaz = 0; user.vel = 0; requestFrame(); });

  hero.addEventListener('pointermove', (e) => {
    if (e.pointerType !== 'mouse' || reduceMotion.matches) return;
    const r = hero.getBoundingClientRect();
    parallax.tx = clamp(((e.clientX - r.left) / r.width) * 2 - 1, -1, 1);
    parallax.ty = clamp(((e.clientY - r.top) / Math.min(r.height, window.innerHeight)) * 2 - 1, -1, 1);
  });
  hero.addEventListener('pointerleave', () => { parallax.tx = 0; parallax.ty = 0; });

  /* ---------- start ---------- */
  hero.classList.add('has-part-3d');
  readTheme();
  if (reduceMotion.matches) staticState();
  new MutationObserver(() => { readTheme(); requestFrame(); })
    .observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
  if (window.ResizeObserver) new ResizeObserver(resize).observe(host);
  else window.addEventListener('resize', resize);
  if (window.IntersectionObserver) {
    new IntersectionObserver((entries) => {
      visible = entries[0].isIntersecting;
      if (visible) requestFrame();
    }).observe(host);
  }
  reduceMotion.addEventListener && reduceMotion.addEventListener('change', () => {
    if (reduceMotion.matches) staticState(); else { trails = []; run.mi = 0; run.md = 0; }
    requestFrame();
  });
  resize();
})();
