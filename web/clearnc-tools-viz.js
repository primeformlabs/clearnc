/**
 * ClearNC Procedural Shape-Accurate Cutting Tool Visualization
 *
 * Pure zero-dependency 2D/3D procedural tool renderer driven by ClearNC's real
 * SimToolInfo geometry (`tool_type`, `dia_mm`, `flute_len_mm`, `reach_mm`,
 * `shank_dia_mm`, `holder_dia_mm`, `holder_len_mm`, `width_mm`, `angle_deg`,
 * `corner_rad_mm`, `flutes`).
 *
 * Exports:
 *  - drawMillingTool3D(ctx, project, tipPos, axis, tInfo, activeSeg, opts)
 *  - drawLatheTool2D(ctx, toX, toY, originY, scale, toolPos, tInfo, activeSeg, isDark)
 *  - drawLatheTool3D(ctx, project, scale, tipPos3D, tInfo, activeSeg, opts)
 *  - buildMillingToolWebGLMesh(tipPos, axis, tInfo, activeSeg, opts)
 *  - buildLatheToolWebGLMesh(tipPos3D, tInfo, activeSeg, opts)
 *  - isTurningToolType(toolType)
 *  - isCenterlineLatheTool(toolType)
 */

const RING_N = 20;
const COS_RING = new Float64Array(RING_N);
const SIN_RING = new Float64Array(RING_N);
for (let i = 0; i < RING_N; i++) {
  const th = (i / RING_N) * Math.PI * 2;
  COS_RING[i] = Math.cos(th);
  SIN_RING[i] = Math.sin(th);
}

// Preallocated ring scratch buffers to minimize GC churn during 60fps playback
const _ring0X = new Float64Array(RING_N);
const _ring0Y = new Float64Array(RING_N);
const _ring0D = new Float64Array(RING_N);
const _ring1X = new Float64Array(RING_N);
const _ring1Y = new Float64Array(RING_N);
const _ring1D = new Float64Array(RING_N);

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

export function isTurningToolType(toolType) {
  const t = (toolType || '').toLowerCase();
  return (
    t === 'od_turn' ||
    t === 'od_rough' ||
    t === 'od_finish' ||
    t === 'id_bore' ||
    t === 'boring_bar' ||
    t === 'od_groove' ||
    t === 'id_groove' ||
    t === 'face_groove' ||
    t === 'od_thread' ||
    t === 'id_thread' ||
    t === 'part_off' ||
    t === 'parting' ||
    t === 'cutoff'
  );
}

export function isCenterlineLatheTool(toolType) {
  const t = (toolType || '').toLowerCase();
  return (
    t === 'twist_drill' ||
    t === 'u_drill' ||
    t === 'indexable_drill' ||
    t === 'center_drill' ||
    t === 'spot_drill' ||
    t === 'countersink' ||
    t === 'tap' ||
    t === 'rigid_tap' ||
    t === 'reamer'
  );
}

function normalizeMillKind(toolType, segKind) {
  const t = (toolType || '').toLowerCase();
  if (segKind === 'probe' || t === 'touch_probe' || t === 'probe') return 'touch_probe';
  if (t === 'u_drill' || t === 'indexable_drill') return 'u_drill';
  if (t === 'twist_drill' || t === 'drill') return 'twist_drill';
  if (t === 'spot_drill') return 'spot_drill';
  if (t === 'center_drill') return 'center_drill';
  if (t === 'face_mill' || t === 'shell_mill' || t === 'fly_cutter') return 'face_mill';
  if (t === 'ball_end_mill' || t === 'ball_mill') return 'ball_end_mill';
  if (t === 'bull_nose_end_mill' || t === 'bull_nose' || t === 'corner_radius_end_mill') return 'bull_nose_end_mill';
  if (t === 'chamfer_mill' || t === 'countersink') return 'chamfer_mill';
  if (t === 'engraver') return 'engraver';
  if (t === 't_slot_cutter' || t === 'keyseat_cutter' || t === 't_slot') return 't_slot_cutter';
  if (t === 'tap' || t === 'rigid_tap') return 'tap';
  if (t === 'thread_mill') return 'thread_mill';
  if (t === 'reamer') return 'reamer';
  if (t === 'boring_bar' || t === 'boring_head') return 'boring_bar';
  return 'flat_end_mill';
}

function normalizeLatheKind(toolType) {
  const t = (toolType || '').toLowerCase();
  if (t === 'u_drill' || t === 'indexable_drill') return 'u_drill';
  if (t === 'twist_drill' || t === 'drill') return 'twist_drill';
  if (t === 'center_drill') return 'center_drill';
  if (t === 'spot_drill' || t === 'countersink') return 'spot_drill';
  if (t === 'tap' || t === 'rigid_tap') return 'tap';
  if (t === 'reamer') return 'reamer';
  if (t === 'id_bore' || t === 'boring_bar') return 'id_bore';
  if (t === 'id_groove') return 'id_groove';
  if (t === 'id_thread') return 'id_thread';
  if (t === 'od_thread') return 'od_thread';
  if (t === 'part_off' || t === 'parting' || t === 'cutoff') return 'part_off';
  if (t === 'od_groove' || t === 'face_groove') return 'od_groove';
  return 'od_turn';
}

function buildOrthonormalFrame(ax, ay, az) {
  const al = Math.hypot(ax, ay, az) || 1;
  const nx = ax / al, ny = ay / al, nz = az / al;
  let rx = 0, ry = 0, rz = 1;
  if (Math.abs(nz) > 0.9) { rx = 1; ry = 0; rz = 0; }
  let ux = ry * nz - rz * ny;
  let uy = rz * nx - rx * nz;
  let uz = rx * ny - ry * nx;
  const ul = Math.hypot(ux, uy, uz) || 1;
  ux /= ul; uy /= ul; uz /= ul;
  const vx = ny * uz - nz * uy;
  const vy = nz * ux - nx * uz;
  const vz = nx * uy - ny * ux;
  return { ax: nx, ay: ny, az: nz, ux, uy, uz, vx, vy, vz };
}

function projectRingInto(project, px, py, pz, F, h, rad, outX, outY, outD) {
  const ocx = px + h * F.ax;
  const ocy = py + h * F.ay;
  const ocz = pz + h * F.az;
  for (let i = 0; i < RING_N; i++) {
    const ct = COS_RING[i];
    const st = SIN_RING[i];
    const p = project(
      ocx + (F.ux * ct + F.vx * st) * rad,
      ocy + (F.uy * ct + F.vy * st) * rad,
      ocz + (F.uz * ct + F.vz * st) * rad
    );
    outX[i] = p[0];
    outY[i] = p[1];
    outD[i] = p[2];
  }
}

function drawRingPolygon(ctx, xs, ys, fill, stroke, lw = 0.9) {
  ctx.beginPath();
  ctx.moveTo(xs[0], ys[0]);
  for (let i = 1; i < RING_N; i++) {
    ctx.lineTo(xs[i], ys[i]);
  }
  ctx.closePath();
  if (fill) { ctx.fillStyle = fill; ctx.fill(); }
  if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = lw; ctx.stroke(); }
}

/**
 * Draw a 3D frustum (or cone when r0 == 0 or r1 == 0) along frame F.
 */
function drawFrustum3D(ctx, project, px, py, pz, F, sec) {
  const c0 = project(px + sec.h0 * F.ax, py + sec.h0 * F.ay, pz + sec.h0 * F.az);
  const c1 = project(px + sec.h1 * F.ax, py + sec.h1 * F.ay, pz + sec.h1 * F.az);
  const r0Zero = sec.r0 <= 1e-4;
  const r1Zero = sec.r1 <= 1e-4;

  if (!r0Zero) projectRingInto(project, px, py, pz, F, sec.h0, sec.r0, _ring0X, _ring0Y, _ring0D);
  if (!r1Zero) projectRingInto(project, px, py, pz, F, sec.h1, sec.r1, _ring1X, _ring1Y, _ring1D);

  const adx = c1[0] - c0[0];
  const ady = c1[1] - c0[1];
  const alen = Math.hypot(adx, ady);
  const end0Closer = c0[2] < c1[2];

  // Far cap first (skip if degenerate point or explicitly suppressed)
  if (!sec.noFarCap) {
    if (end0Closer && !r1Zero) {
      drawRingPolygon(ctx, _ring1X, _ring1Y, sec.capFar, sec.stroke, 0.75);
    } else if (!end0Closer && !r0Zero) {
      drawRingPolygon(ctx, _ring0X, _ring0Y, sec.capFar, sec.stroke, 0.75);
    }
  }

  // Lateral metallic silhouette body
  if (alen > 0.35 && !(r0Zero && r1Zero)) {
    const nxS = -ady / alen;
    const nyS = adx / alen;

    let min0X = c0[0], min0Y = c0[1], max0X = c0[0], max0Y = c0[1];
    if (!r0Zero) {
      let vMin0 = Infinity, vMax0 = -Infinity;
      for (let i = 0; i < RING_N; i++) {
        const d = (_ring0X[i] - c0[0]) * nxS + (_ring0Y[i] - c0[1]) * nyS;
        if (d < vMin0) { vMin0 = d; min0X = _ring0X[i]; min0Y = _ring0Y[i]; }
        if (d > vMax0) { vMax0 = d; max0X = _ring0X[i]; max0Y = _ring0Y[i]; }
      }
    }

    let min1X = c1[0], min1Y = c1[1], max1X = c1[0], max1Y = c1[1];
    if (!r1Zero) {
      let vMin1 = Infinity, vMax1 = -Infinity;
      for (let i = 0; i < RING_N; i++) {
        const d = (_ring1X[i] - c1[0]) * nxS + (_ring1Y[i] - c1[1]) * nyS;
        if (d < vMin1) { vMin1 = d; min1X = _ring1X[i]; min1Y = _ring1Y[i]; }
        if (d > vMax1) { vMax1 = d; max1X = _ring1X[i]; max1Y = _ring1Y[i]; }
      }
    }

    // Metallic gradient perpendicular to axis across the widest end
    const gx0 = sec.r1 >= sec.r0 ? min1X : min0X;
    const gy0 = sec.r1 >= sec.r0 ? min1Y : min0Y;
    const gx1 = sec.r1 >= sec.r0 ? max1X : max0X;
    const gy1 = sec.r1 >= sec.r0 ? max1Y : max0Y;
    if (Math.hypot(gx1 - gx0, gy1 - gy0) > 0.5) {
      const grad = ctx.createLinearGradient(gx0, gy0, gx1, gy1);
      grad.addColorStop(0, sec.bodyDark);
      grad.addColorStop(0.32, sec.bodyLight);
      grad.addColorStop(0.68, sec.bodyMid);
      grad.addColorStop(1, sec.bodyDark);
      ctx.fillStyle = grad;
    } else {
      ctx.fillStyle = sec.bodyMid;
    }

    ctx.beginPath();
    ctx.moveTo(min0X, min0Y);
    if (!r0Zero) ctx.lineTo(max0X, max0Y);
    ctx.lineTo(max1X, max1Y);
    if (!r1Zero) ctx.lineTo(min1X, min1Y);
    ctx.closePath();
    ctx.fill();

    if (sec.stroke) {
      ctx.strokeStyle = sec.stroke;
      ctx.lineWidth = sec.edgeLw ?? 0.95;
      ctx.beginPath();
      ctx.moveTo(min0X, min0Y); ctx.lineTo(min1X, min1Y);
      ctx.moveTo(max0X, max0Y); ctx.lineTo(max1X, max1Y);
      ctx.stroke();
    }
  }

  // Optional surface feature overlay (flutes, inserts, thread rings) BEFORE near cap
  if (sec.drawDetail) {
    sec.drawDetail(ctx);
  }

  // Near cap on top (unless suppressed for continuous curved caps like ball/torus bands)
  if (!sec.noNearCap) {
    if (end0Closer && !r0Zero) {
      drawRingPolygon(ctx, _ring0X, _ring0Y, sec.capNear, sec.stroke, sec.capLw ?? 0.95);
    } else if (!end0Closer && !r1Zero) {
      drawRingPolygon(ctx, _ring1X, _ring1Y, sec.capNear, sec.stroke, sec.capLw ?? 0.95);
    }
  }
}

/**
 * Draw front-facing helical flute grooves along a cylinder/cone from h0 to h1.
 */
function drawHelicalFlutes3D(ctx, project, px, py, pz, F, opts) {
  const { h0, h1, r0, r1, fluteCount, turns, color, lineWidth, highlightColor } = opts;
  const span = h1 - h0;
  if (span <= 0.4) return;
  const nFlutes = clamp(fluteCount || 3, 2, 5);
  const steps = Math.max(8, Math.min(22, Math.round(turns * 16 + 6)));

  ctx.save();
  ctx.lineCap = 'round';
  ctx.lineJoin = 'round';

  for (let f = 0; f < nFlutes; f++) {
    const baseAng = (f / nFlutes) * Math.PI * 2 + 0.35;
    let inPath = false;
    ctx.strokeStyle = color;
    ctx.lineWidth = lineWidth;
    ctx.beginPath();
    for (let s = 0; s <= steps; s++) {
      const t = s / steps;
      const h = h0 + t * span;
      const r = r0 + t * (r1 - r0);
      const ang = baseAng + t * turns * Math.PI * 2;
      const ca = Math.cos(ang);
      const sa = Math.sin(ang);
      const cx = px + h * F.ax;
      const cy = py + h * F.ay;
      const cz = pz + h * F.az;
      const cProj = project(cx, cy, cz);
      const pProj = project(
        cx + (F.ux * ca + F.vx * sa) * r,
        cy + (F.uy * ca + F.vy * sa) * r,
        cz + (F.uz * ca + F.vz * sa) * r
      );
      if (pProj[2] <= cProj[2] + 0.08) {
        if (!inPath) { ctx.moveTo(pProj[0], pProj[1]); inPath = true; }
        else ctx.lineTo(pProj[0], pProj[1]);
      } else {
        inPath = false;
      }
    }
    ctx.stroke();

    // Subtle bright cutting-edge highlight just beside each flute groove
    if (highlightColor) {
      let inHi = false;
      ctx.strokeStyle = highlightColor;
      ctx.lineWidth = Math.max(0.65, lineWidth * 0.45);
      ctx.beginPath();
      for (let s = 0; s <= steps; s++) {
        const t = s / steps;
        const h = h0 + t * span;
        const r = r0 + t * (r1 - r0);
        const ang = baseAng + 0.16 + t * turns * Math.PI * 2;
        const ca = Math.cos(ang);
        const sa = Math.sin(ang);
        const cx = px + h * F.ax;
        const cy = py + h * F.ay;
        const cz = pz + h * F.az;
        const cProj = project(cx, cy, cz);
        const pProj = project(
          cx + (F.ux * ca + F.vx * sa) * r,
          cy + (F.uy * ca + F.vy * sa) * r,
          cz + (F.uz * ca + F.vz * sa) * r
        );
        if (pProj[2] <= cProj[2] + 0.04) {
          if (!inHi) { ctx.moveTo(pProj[0], pProj[1]); inHi = true; }
          else ctx.lineTo(pProj[0], pProj[1]);
        } else {
          inHi = false;
        }
      }
      ctx.stroke();
    }
  }
  ctx.restore();
}

/**
 * Draw front-facing grooved thread rings for taps & thread mills.
 */
function drawThreadRings3D(ctx, project, px, py, pz, F, h0, h1, r0, r1, ringCount, darkCol, hiCol, isTap) {
  const nRings = clamp(ringCount, 4, 14);
  const segs = 14;
  ctx.save();
  ctx.lineCap = 'round';
  for (let k = 0; k < nRings; k++) {
    const t = (k + 0.5) / nRings;
    const h = h0 + t * (h1 - h0);
    const r = r0 + t * (r1 - r0);
    const cx = px + h * F.ax;
    const cy = py + h * F.ay;
    const cz = pz + h * F.az;
    const cProj = project(cx, cy, cz);

    // Dark root groove
    let inPath = false;
    ctx.strokeStyle = darkCol;
    ctx.lineWidth = 1.15;
    ctx.beginPath();
    for (let i = 0; i <= segs; i++) {
      const ang = (i / segs) * Math.PI * 2;
      const ca = Math.cos(ang), sa = Math.sin(ang);
      const p = project(
        cx + (F.ux * ca + F.vx * sa) * r,
        cy + (F.uy * ca + F.vy * sa) * r,
        cz + (F.uz * ca + F.vz * sa) * r
      );
      if (p[2] <= cProj[2] + 0.05) {
        if (!inPath) { ctx.moveTo(p[0], p[1]); inPath = true; }
        else ctx.lineTo(p[0], p[1]);
      } else {
        inPath = false;
      }
    }
    ctx.stroke();

    // Bright crest highlight slightly above root
    const hHi = h + (h1 - h0) / (nRings * 2.4);
    const cx2 = px + hHi * F.ax;
    const cy2 = py + hHi * F.ay;
    const cz2 = pz + hHi * F.az;
    const cProj2 = project(cx2, cy2, cz2);
    inPath = false;
    ctx.strokeStyle = hiCol;
    ctx.lineWidth = 0.75;
    ctx.beginPath();
    for (let i = 0; i <= segs; i++) {
      const ang = (i / segs) * Math.PI * 2;
      const ca = Math.cos(ang), sa = Math.sin(ang);
      const p = project(
        cx2 + (F.ux * ca + F.vx * sa) * r * 1.02,
        cy2 + (F.uy * ca + F.vy * sa) * r * 1.02,
        cz2 + (F.uz * ca + F.vz * sa) * r * 1.02
      );
      if (p[2] <= cProj2[2] + 0.02) {
        if (!inPath) { ctx.moveTo(p[0], p[1]); inPath = true; }
        else ctx.lineTo(p[0], p[1]);
      } else {
        inPath = false;
      }
    }
    ctx.stroke();
  }

  // Straight longitudinal chip-flute relief slots on a tap
  if (isTap) {
    drawHelicalFlutes3D(ctx, project, px, py, pz, F, {
      h0, h1, r0, r1, fluteCount: 3, turns: 0.04,
      color: 'rgba(15, 23, 42, 0.55)', lineWidth: 1.5,
    });
  }
  ctx.restore();
}

/**
 * Draw indexable gold TiAlN carbide insert pockets around a face mill cutter periphery.
 */
function drawFaceMillInserts3D(ctx, project, px, py, pz, F, headR, headH, insertCount) {
  const n = clamp(insertCount || 5, 3, 10);
  const insH = clamp(headH * 0.44, 3.8, Math.min(headH * 0.65, headR * 0.45));
  const arcHalf = clamp(0.24 * (5 / Math.max(4, n)), 0.12, 0.28);

  const inserts = [];
  for (let i = 0; i < n; i++) {
    const ang = (i / n) * Math.PI * 2 + 0.25;
    const ca = Math.cos(ang), sa = Math.sin(ang);
    const hMid = insH * 0.52;
    const cx = px + hMid * F.ax;
    const cy = py + hMid * F.ay;
    const cz = pz + hMid * F.az;
    const cProj = project(cx, cy, cz);
    const pMid = project(
      cx + (F.ux * ca + F.vx * sa) * headR,
      cy + (F.uy * ca + F.vy * sa) * headR,
      cz + (F.uz * ca + F.vz * sa) * headR
    );
    // Only draw inserts on the camera-facing front half (plus slight wrap margin)
    if (pMid[2] <= cProj[2] + headR * 0.18) {
      inserts.push({ ang, depth: pMid[2] });
    }
  }
  inserts.sort((a, b) => b.depth - a.depth);

  ctx.save();
  for (const ins of inserts) {
    const a0 = ins.ang - arcHalf;
    const a1 = ins.ang + arcHalf;
    const aGullet = ins.ang - arcHalf * 1.95;

    const ptAt = (h, a, rScale = 1.0) => {
      const ca = Math.cos(a), sa = Math.sin(a);
      const rr = headR * rScale;
      return project(
        px + h * F.ax + (F.ux * ca + F.vx * sa) * rr,
        py + h * F.ay + (F.uy * ca + F.vy * sa) * rr,
        pz + h * F.az + (F.uz * ca + F.vz * sa) * rr
      );
    };

    // Dark recessed chip gullet ahead of the carbide insert
    const g0 = ptAt(0.2, aGullet, 0.96);
    const g1 = ptAt(0.2, a0, 1.0);
    const g2 = ptAt(insH * 1.18, a0, 0.99);
    const g3 = ptAt(insH * 1.05, aGullet, 0.93);
    ctx.fillStyle = '#090d16';
    ctx.beginPath();
    ctx.moveTo(g0[0], g0[1]);
    ctx.lineTo(g1[0], g1[1]);
    ctx.lineTo(g2[0], g2[1]);
    ctx.lineTo(g3[0], g3[1]);
    ctx.closePath();
    ctx.fill();

    // Gold/TiAlN indexable carbide insert polygon (slightly proud at periphery)
    const p0 = ptAt(0.0, a0, 1.025);
    const p1 = ptAt(0.3, a1, 1.015);
    const p2 = ptAt(insH, a1 + 0.04, 1.01);
    const p3 = ptAt(insH * 0.94, a0 + 0.03, 1.02);

    const grad = ctx.createLinearGradient(p0[0], p0[1], p2[0], p2[1]);
    grad.addColorStop(0, '#fef08a');
    grad.addColorStop(0.45, '#f59e0b');
    grad.addColorStop(1, '#b45309');
    ctx.fillStyle = grad;
    ctx.strokeStyle = '#78350f';
    ctx.lineWidth = 1.0;
    ctx.beginPath();
    ctx.moveTo(p0[0], p0[1]);
    ctx.lineTo(p1[0], p1[1]);
    ctx.lineTo(p2[0], p2[1]);
    ctx.lineTo(p3[0], p3[1]);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Center Torx clamp screw dot inside the carbide insert
    const pScr = ptAt(insH * 0.48, ins.ang + 0.02, 1.025);
    ctx.fillStyle = '#451a03';
    ctx.beginPath();
    ctx.arc(pScr[0], pScr[1], 1.35, 0, Math.PI * 2);
    ctx.fill();
  }
  ctx.restore();
}

/**
 * Draw dual stepped gold/TiAlN indexable carbide inserts across the flat 180° nose of a U-drill
 * (central inner insert + outer peripheral insert stepped cleanly across the flat face).
 */
function drawUDrillInserts3D(ctx, project, px, py, pz, F, fluteR, insH) {
  const ptAt = (h, uOff, vOff) =>
    project(
      px + h * F.ax + uOff * F.ux + vOff * F.vx,
      py + h * F.ay + uOff * F.uy + vOff * F.vy,
      pz + h * F.az + uOff * F.uz + vOff * F.vz
    );

  const insSpecs = [
    // Inner central insert (on -U flute, spanning centerline out to ~0.58R)
    { u0: -fluteR * 0.58, u1: fluteR * 0.12, h1: insH * 0.92, vOff: -fluteR * 0.10 },
    // Outer peripheral insert (on +U flute, stepped across to exact outer cutting edge at +1.0R)
    { u0: fluteR * 0.42, u1: fluteR, h1: insH, vOff: fluteR * 0.10 },
  ];

  const ordered = insSpecs.map((sp) => {
    const mid = ptAt(sp.h1 * 0.5, (sp.u0 + sp.u1) * 0.5, sp.vOff);
    return { ...sp, depth: mid[2] };
  });
  ordered.sort((a, b) => b.depth - a.depth);

  ctx.save();
  for (const ins of ordered) {
    const p0 = ptAt(0, ins.u0, ins.vOff);
    const p1 = ptAt(0, ins.u1, ins.vOff);
    const p2 = ptAt(ins.h1, ins.u1, ins.vOff);
    const p3 = ptAt(ins.h1, ins.u0, ins.vOff);

    const grad = ctx.createLinearGradient(p0[0], p0[1], p2[0], p2[1]);
    grad.addColorStop(0, '#fef08a');
    grad.addColorStop(0.45, '#f59e0b');
    grad.addColorStop(1, '#b45309');
    ctx.fillStyle = grad;
    ctx.strokeStyle = '#78350f';
    ctx.lineWidth = 1.05;
    ctx.beginPath();
    ctx.moveTo(p0[0], p0[1]);
    ctx.lineTo(p1[0], p1[1]);
    ctx.lineTo(p2[0], p2[1]);
    ctx.lineTo(p3[0], p3[1]);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Torx clamp screw dot
    const pScr = ptAt(ins.h1 * 0.52, (ins.u0 + ins.u1) * 0.5, ins.vOff);
    ctx.fillStyle = '#451a03';
    ctx.beginPath();
    ctx.arc(pScr[0], pScr[1], 1.35, 0, Math.PI * 2);
    ctx.fill();
  }
  ctx.restore();
}

/**
 * Draw a 3D Renishaw-style Touch Probe oriented along ANY 3D axis (3-axis or 5-axis).
 */
function drawTouchProbe3D(ctx, project, px, py, pz, F, tInfo, activeSeg, scale, isDark) {
  const safeScale = Math.max(0.25, scale || 2.0);
  const tipDia = clamp(tInfo?.dia_mm || 6, 3, 10);
  const ballR = Math.max(tipDia * 0.5, 3.8 / safeScale);
  const stylusR = Math.max(ballR * 0.34, 1.15 / safeScale);
  const bodyR = Math.max(ballR * 2.8, 12, 8.5 / safeScale);
  const stylusLen = clamp((tInfo?.reach_mm || 54) * 0.58, 22, 42);
  const bodyLen = 28;
  const shankLen = 18;

  const sections = [
    // Ceramic/carbon-fiber stylus stem
    {
      h0: ballR * 0.75, h1: stylusLen, r0: stylusR, r1: stylusR * 1.15,
      bodyDark: isDark ? '#94a3b8' : '#475569',
      bodyMid: isDark ? '#e2e8f0' : '#94a3b8',
      bodyLight: '#ffffff',
      capFar: '#cbd5e1', capNear: '#f8fafc',
      stroke: isDark ? 'rgba(15,23,42,0.55)' : 'rgba(15,23,42,0.75)',
    },
    // Stainless stylus adapter ferrule
    {
      h0: stylusLen, h1: stylusLen + 4.5, r0: stylusR * 2.2, r1: bodyR * 0.52,
      bodyDark: '#475569', bodyMid: '#94a3b8', bodyLight: '#e2e8f0',
      capFar: '#64748b', capNear: '#cbd5e1', stroke: 'rgba(15,23,42,0.8)',
    },
    // Lower Renishaw probe head body
    {
      h0: stylusLen + 4.5, h1: stylusLen + 9.5, r0: bodyR * 0.94, r1: bodyR,
      bodyDark: '#0f172a', bodyMid: '#1e293b', bodyLight: '#475569',
      capFar: '#0f172a', capNear: '#334155', stroke: 'rgba(148,163,184,0.6)',
    },
    // Glowing Magenta/Cyan Status LED Ring
    {
      h0: stylusLen + 9.5, h1: stylusLen + 14.0, r0: bodyR * 1.03, r1: bodyR * 1.03,
      bodyDark: '#a21caf', bodyMid: '#e879f9', bodyLight: '#fdf4ff',
      capFar: '#c026d3', capNear: '#f0abfc', stroke: 'rgba(112,26,117,0.85)',
    },
    // Upper probe head housing
    {
      h0: stylusLen + 14.0, h1: stylusLen + bodyLen, r0: bodyR, r1: bodyR * 0.96,
      bodyDark: '#0f172a', bodyMid: '#1e293b', bodyLight: '#475569',
      capFar: '#0f172a', capNear: '#334155', stroke: 'rgba(148,163,184,0.6)',
    },
    // Taper shank collar
    {
      h0: stylusLen + bodyLen, h1: stylusLen + bodyLen + shankLen, r0: bodyR * 0.72, r1: bodyR * 0.82,
      bodyDark: '#1e293b', bodyMid: '#475569', bodyLight: '#94a3b8',
      capFar: '#334155', capNear: '#64748b', stroke: 'rgba(15,23,42,0.85)',
    },
  ];

  // Add ruby ball as a depth-sorted element so it occludes properly from above/below
  const pBall = project(px + ballR * 0.1 * F.ax, py + ballR * 0.1 * F.ay, pz + ballR * 0.1 * F.az);
  const ballPx = Math.max(4.4, ballR * safeScale);

  const items = sections.map((sec) => {
    const mh = (sec.h0 + sec.h1) * 0.5;
    return { kind: 'frustum', sec, depth: project(px + mh * F.ax, py + mh * F.ay, pz + mh * F.az)[2] };
  });
  items.push({ kind: 'ruby', depth: pBall[2] - 0.1 });
  items.sort((a, b) => b.depth - a.depth);

  ctx.save();
  for (const it of items) {
    if (it.kind === 'frustum') {
      drawFrustum3D(ctx, project, px, py, pz, F, it.sec);
    } else {
      const grad = ctx.createRadialGradient(
        pBall[0] - ballPx * 0.32, pBall[1] - ballPx * 0.32, ballPx * 0.1,
        pBall[0], pBall[1], ballPx
      );
      grad.addColorStop(0, '#ffe4e6');
      grad.addColorStop(0.28, '#fb7185');
      grad.addColorStop(0.7, '#e11d48');
      grad.addColorStop(1, '#881337');
      ctx.fillStyle = grad;
      ctx.strokeStyle = activeSeg?.collision ? '#ef4444' : '#fda4af';
      ctx.lineWidth = 1.15;
      ctx.beginPath();
      ctx.arc(pBall[0], pBall[1], ballPx, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = 'rgba(255,255,255,0.92)';
      ctx.beginPath();
      ctx.arc(pBall[0] - ballPx * 0.3, pBall[1] - ballPx * 0.3, Math.max(1.2, ballPx * 0.25), 0, Math.PI * 2);
      ctx.fill();
    }
  }
  ctx.restore();
}

/**
 * Draw a realistic, shape-accurate 3D milling / drilling / probing tool aligned
 * along arbitrary unit vector `axis = [ax, ay, az]` (pointing from tip toward spindle).
 *
 * Works seamlessly across 3-Axis Mill (`axis = [0,0,1]`), 5-Axis Mill, and Mill-Turn!
 */
export function drawMillingTool3D(ctx, project, tipPos, axis, tInfo, activeSeg, opts = {}) {
  const [px, py, pz] = tipPos;
  const isDark = opts.isDark !== false;
  const scale = Math.max(0.2, opts.scale || 2.0);
  const showSpindleNose = Boolean(opts.showSpindleNose);
  const isIntegrex = Boolean(opts.isIntegrex);
  const showAxisGuide = Boolean(opts.showAxisGuide);
  const showTcpDot = opts.showTcpDot !== false;

  const rawType = tInfo?.tool_type || 'flat_end_mill';

  // Delegate INTEGREX / Mill-Turn turning tools to the dedicated 3D turning tool generator
  if (isIntegrex && isTurningToolType(rawType)) {
    const isSub = Boolean(activeSeg?.work_plane && /sub/i.test(activeSeg.work_plane));
    drawLatheTool3D(ctx, project, scale, tipPos, tInfo, activeSeg, {
      isDark,
      spindleDir: isSub ? [-1, 0, 0] : [1, 0, 0],
      radialDir: [0, 0, 1],
      tangentialDir: [0, 1, 0],
      toolAxis: axis,
      showSpindleNose,
    });
    return;
  }

  const F = buildOrthonormalFrame(axis[0], axis[1], axis[2]);
  const kind = normalizeMillKind(rawType, activeSeg?.kind);

  if (kind === 'touch_probe') {
    drawTouchProbe3D(ctx, project, px, py, pz, F, tInfo, activeSeg, scale, isDark);
    return;
  }

  // Real-world dimensions with gentle zoom-out readability clamps
  const rawDia = Math.max(1.0, tInfo?.dia_mm || (kind === 'face_mill' ? 50 : kind === 'u_drill' ? 20 : 10));
  const minVisualR = (kind === 'face_mill' ? 6.0 : 2.6) / scale;
  const fluteR = Math.max(rawDia * 0.5, minVisualR);
  const diaScale = fluteR / (rawDia * 0.5);

  const rawShankDia = tInfo?.shank_dia_mm || (
    kind === 'face_mill'
      ? Math.min(rawDia * 0.55, 32)
      : kind === 'u_drill'
        ? (rawDia <= 16 ? 20 : rawDia <= 25 ? 25 : Math.max(32, rawDia))
        : kind === 't_slot_cutter'
          ? Math.min(Math.max((tInfo?.neck_dia_mm || rawDia * 0.55) * 1.15, rawDia * 0.55), rawDia * 0.85)
          : rawDia
  );
  const shankR = kind === 'center_drill'
    ? Math.max((tInfo?.shank_dia_mm || Math.max(rawDia * 2.4, rawDia + 3.0)) * 0.5, fluteR * 1.85)
    : kind === 'face_mill'
      ? Math.max(rawShankDia * 0.5, fluteR * 0.44)
      : kind === 't_slot_cutter'
        ? Math.max(rawShankDia * 0.5 * Math.min(diaScale, 1.35), fluteR * 0.42)
        : Math.max(rawShankDia * 0.5 * Math.min(diaScale, 1.35), fluteR * 0.82);

  const rawHolderDia = tInfo?.holder_dia_mm || Math.max(30, rawDia * (kind === 'face_mill' ? 0.92 : 2.4));
  const holderR = Math.max(rawHolderDia * 0.5, shankR * 1.42, 7.5 / scale);

  const defaultFluteLen = kind === 'face_mill'
    ? clamp(rawDia * 0.44, 14, 34)
    : kind === 'u_drill'
      ? clamp(rawDia * 3.0, 24, 96)
      : kind === 't_slot_cutter'
        ? clamp(tInfo?.cut_width_mm || rawDia * 0.44, 4, 18)
        : kind === 'spot_drill' || kind === 'engraver'
          ? clamp(rawDia * 1.8, 10, 26)
          : kind === 'chamfer_mill'
            ? clamp(rawDia * 1.3, 8, 22)
            : clamp(rawDia * 2.6, 12, 38);
  const fluteLen = Math.max(
    kind === 'face_mill' ? 12 : kind === 't_slot_cutter' ? 3.0 : Math.max(fluteR * 1.35, 6),
    kind === 't_slot_cutter' ? (tInfo?.cut_width_mm || tInfo?.flute_len_mm || defaultFluteLen) : (tInfo?.flute_len_mm || defaultFluteLen)
  );
  const reach = Math.max(
    fluteLen + (kind === 't_slot_cutter' ? 12 : kind === 'u_drill' ? 14 : 6),
    tInfo?.reach_mm || (fluteLen + (kind === 't_slot_cutter' ? 22 : kind === 'u_drill' ? 16 : 14))
  );
  const holderLen = clamp(tInfo?.holder_len_mm || 36, 22, 48);
  const flutes = tInfo?.flutes || (kind === 'face_mill' ? 5 : (kind === 'twist_drill' || kind === 'u_drill') ? 2 : kind === 'ball_end_mill' ? 2 : 4);
  const strokeDark = isDark ? 'rgba(15, 23, 42, 0.82)' : 'rgba(15, 23, 42, 0.85)';
  const strokeGold = 'rgba(120, 53, 15, 0.88)';
  const strokeHolder = isDark ? 'rgba(148, 163, 184, 0.62)' : 'rgba(15, 23, 42, 0.85)';

  // Material palettes
  const PAL_GOLD = {
    bodyDark: '#92400e', bodyMid: '#f59e0b', bodyLight: '#fef08a',
    capFar: '#b45309', capNear: '#fcd34d', stroke: strokeGold,
  };
  const PAL_STEEL = {
    bodyDark: '#334155', bodyMid: '#94a3b8', bodyLight: '#f1f5f9',
    capFar: '#475569', capNear: '#cbd5e1', stroke: strokeDark,
  };
  const PAL_BRIGHT_HSS = {
    bodyDark: '#475569', bodyMid: '#cbd5e1', bodyLight: '#ffffff',
    capFar: '#64748b', capNear: '#e2e8f0', stroke: strokeDark,
  };
  const PAL_GUNMETAL = {
    bodyDark: '#0b1120', bodyMid: '#273549', bodyLight: '#64748b',
    capFar: '#0f172a', capNear: '#334155', stroke: strokeHolder,
  };
  const PAL_COLLET = {
    bodyDark: '#1e1b4b', bodyMid: '#4f46e5', bodyLight: '#a5b4fc',
    capFar: '#312e81', capNear: '#818cf8', stroke: 'rgba(30, 27, 75, 0.9)',
  };

  const sections = [];

  if (kind === 'face_mill') {
    const headH = clamp(tInfo?.flute_len_mm || clamp(rawDia * 0.42, 14, 30), 12, Math.max(14, reach - 6));
    const leadH = Math.min(3.0, headH * 0.16);
    const leadR = fluteR * 0.92;
    // Slight 45-degree entry bevel at bottom of face mill head
    sections.push({
      h0: 0, h1: leadH, r0: leadR, r1: fluteR,
      ...PAL_GUNMETAL, noNearCap: false,
    });
    // Wide gunmetal indexable face mill cutter head with gold carbide inserts around bottom periphery
    sections.push({
      h0: leadH, h1: headH, r0: fluteR, r1: fluteR,
      ...PAL_GUNMETAL,
      drawDetail: (c) => drawFaceMillInserts3D(c, project, px, py, pz, F, fluteR, headH, flutes),
    });
    // Shell-mill arbor drive hub above the head
    const arborTop = Math.max(headH + 8, reach);
    sections.push({
      h0: headH, h1: arborTop, r0: shankR, r1: shankR * 1.06,
      ...PAL_STEEL,
    });
    // Stepped spindle holder above arbor
    const hBase = arborTop;
    const hTop = hBase + holderLen;
    sections.push({
      h0: hBase, h1: hBase + 6, r0: Math.max(shankR * 1.12, holderR * 0.72), r1: holderR,
      ...PAL_COLLET,
    });
    sections.push({
      h0: hBase + 6, h1: hTop, r0: holderR, r1: holderR * 1.04,
      ...PAL_GUNMETAL,
    });
  } else if (kind === 'u_drill') {
    // Indexable U-Drill: flat 180° nose + dual stepped gold carbide inserts + coolant-fluted body + flanged collar
    const insH = clamp(fluteR * 0.62, 3.2, 8.5);
    const bodyR = fluteR * 0.96;
    const turns = clamp(fluteLen / Math.max(fluteR * 12, 18), 0.14, 0.48);
    let Fins = F;
    if (Array.isArray(opts.radialDir)) {
      const rDotA = opts.radialDir[0] * F.ax + opts.radialDir[1] * F.ay + opts.radialDir[2] * F.az;
      const rx = opts.radialDir[0] - rDotA * F.ax;
      const ry = opts.radialDir[1] - rDotA * F.ay;
      const rz = opts.radialDir[2] - rDotA * F.az;
      const rl = Math.hypot(rx, ry, rz);
      if (rl > 1e-4) {
        const ux = rx / rl, uy = ry / rl, uz = rz / rl;
        const vx = F.ay * uz - F.az * uy;
        const vy = F.az * ux - F.ax * uz;
        const vz = F.ax * uy - F.ay * ux;
        Fins = { ax: F.ax, ay: F.ay, az: F.az, ux, uy, uz, vx, vy, vz };
      }
    }
    sections.push({
      h0: 0, h1: fluteLen, r0: bodyR, r1: bodyR,
      ...PAL_STEEL,
      drawDetail: (c) => {
        drawHelicalFlutes3D(c, project, px, py, pz, F, {
          h0: insH * 0.75, h1: fluteLen, r0: bodyR, r1: bodyR,
          fluteCount: 2, turns,
          color: 'rgba(15, 23, 42, 0.72)',
          highlightColor: 'rgba(226, 232, 240, 0.55)',
          lineWidth: clamp(fluteR * scale * 0.36, 1.3, 3.0),
        });
        drawUDrillInserts3D(c, project, px, py, pz, Fins, fluteR, insH);
      },
    });
    // Distinct wider steel flange collar above the fluted body
    const flangeR = Math.max(fluteR * 1.28, shankR * 1.18);
    const flangeH = clamp(fluteR * 0.72, 4.5, 11.0);
    const chamfH = Math.min(2.0, flangeH * 0.28);
    sections.push({
      h0: fluteLen, h1: fluteLen + chamfH, r0: bodyR, r1: flangeR,
      ...PAL_STEEL, noNearCap: true,
    });
    sections.push({
      h0: fluteLen + chamfH, h1: fluteLen + flangeH, r0: flangeR, r1: flangeR,
      ...PAL_STEEL,
    });
  } else if (kind === 'twist_drill') {
    const ang = clamp(tInfo?.angle_deg || 118, 60, 165);
    const halfRad = (ang * 0.5) * Math.PI / 180;
    const coneH = clamp(fluteR / Math.tan(halfRad), fluteR * 0.25, fluteLen * 0.45);
    // True conical drill point
    sections.push({
      h0: 0, h1: coneH, r0: 0, r1: fluteR,
      ...PAL_BRIGHT_HSS, noFarCap: true, noNearCap: true,
      drawDetail: (c) => {
        // Subtle cutting lips from apex to cone shoulder
        const pApex = project(px, py, pz);
        const hLip = coneH;
        const cx = px + hLip * F.ax, cy = py + hLip * F.ay, cz = pz + hLip * F.az;
        const cProj = project(cx, cy, cz);
        c.save();
        c.strokeStyle = 'rgba(15, 23, 42, 0.72)';
        c.lineWidth = 1.1;
        for (let k = 0; k < 2; k++) {
          const a = 0.55 + k * Math.PI;
          const pEdge = project(
            cx + (F.ux * Math.cos(a) + F.vx * Math.sin(a)) * fluteR,
            cy + (F.uy * Math.cos(a) + F.vy * Math.sin(a)) * fluteR,
            cz + (F.uz * Math.cos(a) + F.vz * Math.sin(a)) * fluteR
          );
          if (pEdge[2] <= cProj[2] + 0.15) {
            c.beginPath();
            c.moveTo(pApex[0], pApex[1]);
            c.lineTo(pEdge[0], pEdge[1]);
            c.stroke();
          }
        }
        c.restore();
      },
    });
    // Fluted metallic drill body with helical twist flutes
    const turns = clamp((fluteLen - coneH) / Math.max(fluteR * 4.4, 6), 0.7, 3.2);
    sections.push({
      h0: coneH, h1: fluteLen, r0: fluteR, r1: fluteR,
      ...PAL_BRIGHT_HSS,
      drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
        h0: coneH, h1: fluteLen, r0: fluteR, r1: fluteR,
        fluteCount: 2, turns,
        color: 'rgba(15, 23, 42, 0.72)',
        highlightColor: 'rgba(255, 255, 255, 0.65)',
        lineWidth: clamp(fluteR * scale * 0.42, 1.2, 2.8),
      }),
    });
  } else if (kind === 'center_drill') {
    // Stepped center drill: small pilot tip + short pilot cylinder + 60° flare + full body
    const pilotR = fluteR;
    const pilotConeH = clamp(pilotR / Math.tan(59 * Math.PI / 180), 0.6, pilotR * 0.8);
    const pilotLen = Math.max(pilotConeH + pilotR * 1.15, rawDia * 1.0);
    const ang = clamp(tInfo?.angle_deg || 60, 45, 120);
    const flareH = clamp((shankR - pilotR) / Math.tan((ang * 0.5) * Math.PI / 180), pilotR * 0.8, 12);
    const bodyTop = Math.max(pilotLen + flareH + 8, fluteLen);

    sections.push({
      h0: 0, h1: pilotConeH, r0: 0, r1: pilotR,
      ...PAL_BRIGHT_HSS, noFarCap: true, noNearCap: true,
    });
    sections.push({
      h0: pilotConeH, h1: pilotLen, r0: pilotR, r1: pilotR,
      ...PAL_BRIGHT_HSS,
    });
    sections.push({
      h0: pilotLen, h1: pilotLen + flareH, r0: pilotR, r1: shankR,
      ...PAL_GOLD,
      drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
        h0: pilotLen, h1: pilotLen + flareH, r0: pilotR, r1: shankR,
        fluteCount: 2, turns: 0.08,
        color: 'rgba(120, 53, 15, 0.75)', lineWidth: 1.2,
      }),
    });
    sections.push({
      h0: pilotLen + flareH, h1: bodyTop, r0: shankR, r1: shankR,
      ...PAL_STEEL,
    });
  } else if (kind === 'spot_drill' || kind === 'chamfer_mill' || kind === 'engraver') {
    const defaultAng = kind === 'engraver' ? 60 : 90;
    const ang = clamp(tInfo?.angle_deg || defaultAng, 20, 150);
    const halfRad = (ang * 0.5) * Math.PI / 180;
    const tipR = kind === 'chamfer_mill'
      ? clamp((tInfo?.corner_rad_mm || 0) * Math.min(diaScale, 1.3), 0, fluteR * 0.55)
      : kind === 'engraver'
        ? clamp((tInfo?.corner_rad_mm || 0.12) * Math.min(diaScale, 1.2), 0, fluteR * 0.22)
        : 0;
    const coneH = clamp((fluteR - tipR) / Math.tan(halfRad), fluteR * 0.45, fluteLen * 0.9);

    sections.push({
      h0: 0, h1: coneH, r0: tipR, r1: fluteR,
      ...PAL_GOLD, noFarCap: tipR <= 1e-4, noNearCap: fluteLen > coneH + 0.5,
      drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
        h0: 0, h1: coneH, r0: tipR, r1: fluteR,
        fluteCount: kind === 'engraver' ? 2 : kind === 'spot_drill' ? 2 : clamp(flutes || 4, 2, 4),
        turns: 0.06,
        color: 'rgba(120, 53, 15, 0.78)',
        highlightColor: 'rgba(254, 240, 138, 0.65)',
        lineWidth: 1.25,
      }),
    });
    if (fluteLen > coneH + 0.5) {
      sections.push({
        h0: coneH, h1: fluteLen, r0: fluteR, r1: fluteR,
        ...PAL_GOLD,
        drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
          h0: coneH, h1: fluteLen, r0: fluteR, r1: fluteR,
          fluteCount: kind === 'engraver' ? 2 : kind === 'spot_drill' ? 2 : clamp(flutes || 4, 2, 4),
          turns: 0.25,
          color: 'rgba(120, 53, 15, 0.65)',
          lineWidth: 1.1,
        }),
      });
    }
  } else if (kind === 't_slot_cutter') {
    // T-Slot / Keyseat Cutter: wide toothed carbide cutting disc at bottom + slim steel neck + shoulder + shank
    const headH = clamp(
      tInfo?.cut_width_mm || tInfo?.flute_len_mm || rawDia * 0.44,
      3.0,
      Math.max(4.0, Math.min(reach * 0.52, rawDia * 0.85))
    );
    const neckR = clamp(
      tInfo?.neck_dia_mm ? tInfo.neck_dia_mm * 0.5 * Math.min(diaScale, 1.35) : fluteR * 0.52,
      fluteR * 0.24,
      fluteR * 0.78
    );
    const toothCount = clamp(flutes || 6, 4, 10);
    const bevelH = Math.min(0.65, headH * 0.14);
    const discR0 = fluteR * 0.96;

    // Subtle bottom relief bevel + wide toothed carbide disc
    sections.push({
      h0: 0, h1: bevelH, r0: discR0, r1: fluteR,
      ...PAL_GOLD, noFarCap: false, noNearCap: true,
    });
    sections.push({
      h0: bevelH, h1: headH, r0: fluteR, r1: fluteR,
      ...PAL_GOLD, noFarCap: true, noNearCap: false,
      drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
        h0: 0.15, h1: headH - 0.15, r0: fluteR, r1: fluteR,
        fluteCount: toothCount,
        turns: 0.08,
        color: 'rgba(120, 53, 15, 0.86)',
        highlightColor: 'rgba(254, 240, 138, 0.78)',
        lineWidth: clamp(fluteR * scale * 0.22, 1.0, 2.0),
      }),
    });

    // Slim relieved steel neck rising above cutting disc
    const neckTop = Math.max(headH + 4.0, reach * 0.78);
    sections.push({
      h0: headH, h1: neckTop, r0: neckR, r1: neckR,
      ...PAL_STEEL,
    });

    // Smooth chamfered shoulder from slim neck to shank (when shank > neck)
    if (shankR > neckR + 0.25 && reach > neckTop + 1.0) {
      const shoulderTop = Math.min(reach, neckTop + Math.max(2.0, (shankR - neckR) * 1.4));
      sections.push({
        h0: neckTop, h1: shoulderTop, r0: neckR, r1: shankR,
        ...PAL_STEEL,
      });
    }
  } else if (kind === 'ball_end_mill') {
    // 4-band smooth hemispherical ball tip (h = 0 .. R)
    const ballH = Math.min(fluteR, fluteLen * 0.6);
    const bands = 4;
    for (let b = 0; b < bands; b++) {
      const a0 = (b / bands) * (Math.PI * 0.5);
      const a1 = ((b + 1) / bands) * (Math.PI * 0.5);
      const h0 = ballH * (1 - Math.cos(a0));
      const h1 = ballH * (1 - Math.cos(a1));
      const r0 = fluteR * Math.sin(a0);
      const r1 = fluteR * Math.sin(a1);
      sections.push({
        h0, h1, r0, r1,
        ...PAL_GOLD,
        noFarCap: true,
        noNearCap: b < bands - 1,
      });
    }
    if (fluteLen > ballH + 0.5) {
      const turns = clamp((fluteLen - ballH) / Math.max(fluteR * 5.0, 8), 0.45, 2.2);
      sections.push({
        h0: ballH, h1: fluteLen, r0: fluteR, r1: fluteR,
        ...PAL_GOLD,
        drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
          h0: ballH, h1: fluteLen, r0: fluteR, r1: fluteR,
          fluteCount: clamp(flutes || 2, 2, 4), turns,
          color: 'rgba(120, 53, 15, 0.68)',
          highlightColor: 'rgba(254, 240, 138, 0.55)',
          lineWidth: 1.15,
        }),
      });
    }
  } else if (kind === 'bull_nose_end_mill') {
    const cr = clamp((tInfo?.corner_rad_mm || rawDia * 0.16) * Math.min(diaScale, 1.35), fluteR * 0.14, fluteR * 0.68);
    const flatR = fluteR - cr;
    const bands = 3;
    for (let b = 0; b < bands; b++) {
      const a0 = (b / bands) * (Math.PI * 0.5);
      const a1 = ((b + 1) / bands) * (Math.PI * 0.5);
      const h0 = cr * (1 - Math.cos(a0));
      const h1 = cr * (1 - Math.cos(a1));
      const r0 = flatR + cr * Math.sin(a0);
      const r1 = flatR + cr * Math.sin(a1);
      sections.push({
        h0, h1, r0, r1,
        ...PAL_GOLD,
        noFarCap: b > 0,
        noNearCap: b < bands - 1,
      });
    }
    if (fluteLen > cr + 0.5) {
      const turns = clamp((fluteLen - cr) / Math.max(fluteR * 4.8, 8), 0.45, 2.2);
      sections.push({
        h0: cr, h1: fluteLen, r0: fluteR, r1: fluteR,
        ...PAL_GOLD,
        drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
          h0: cr, h1: fluteLen, r0: fluteR, r1: fluteR,
          fluteCount: clamp(flutes || 4, 2, 5), turns,
          color: 'rgba(120, 53, 15, 0.68)',
          highlightColor: 'rgba(254, 240, 138, 0.55)',
          lineWidth: 1.15,
        }),
      });
    }
  } else if (kind === 'tap' || kind === 'thread_mill') {
    if (kind === 'tap') {
      const leadH = clamp(fluteR * 1.1, 2.0, fluteLen * 0.3);
      sections.push({
        h0: 0, h1: leadH, r0: fluteR * 0.68, r1: fluteR,
        ...PAL_BRIGHT_HSS,
        drawDetail: (c) => drawThreadRings3D(c, project, px, py, pz, F, 0.3, leadH, fluteR * 0.72, fluteR, 3, 'rgba(15,23,42,0.75)', 'rgba(255,255,255,0.7)', false),
      });
      const nRings = clamp(Math.round((fluteLen - leadH) / Math.max(1.4, rawDia * 0.22)), 5, 13);
      sections.push({
        h0: leadH, h1: fluteLen, r0: fluteR, r1: fluteR,
        ...PAL_BRIGHT_HSS,
        drawDetail: (c) => drawThreadRings3D(c, project, px, py, pz, F, leadH, fluteLen, fluteR, fluteR, nRings, 'rgba(15,23,42,0.78)', 'rgba(255,255,255,0.72)', true),
      });
    } else {
      // Thread mill: grooved multi-tooth head + reduced neck!
      const headH = clamp(Math.min(fluteLen * 0.55, rawDia * 1.45), 4.5, 18);
      const neckR = fluteR * 0.6;
      sections.push({
        h0: 0, h1: headH, r0: fluteR, r1: fluteR,
        ...PAL_GOLD,
        drawDetail: (c) => drawThreadRings3D(c, project, px, py, pz, F, 0.5, headH - 0.4, fluteR, fluteR, clamp(Math.round(headH / 1.8), 4, 9), 'rgba(120,53,15,0.85)', 'rgba(254,240,138,0.8)', false),
      });
      if (fluteLen > headH + 0.5) {
        sections.push({
          h0: headH, h1: fluteLen, r0: neckR, r1: neckR,
          ...PAL_STEEL,
        });
      }
    }
  } else if (kind === 'reamer') {
    const leadH = Math.min(2.2, fluteR * 0.38);
    sections.push({
      h0: 0, h1: leadH, r0: fluteR * 0.85, r1: fluteR,
      ...PAL_BRIGHT_HSS,
    });
    sections.push({
      h0: leadH, h1: fluteLen, r0: fluteR, r1: fluteR,
      ...PAL_BRIGHT_HSS,
      drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
        h0: leadH, h1: fluteLen, r0: fluteR, r1: fluteR,
        fluteCount: 5, turns: 0.02,
        color: 'rgba(30, 41, 59, 0.72)',
        highlightColor: 'rgba(255, 255, 255, 0.65)',
        lineWidth: 1.0,
      }),
    });
  } else if (kind === 'boring_bar') {
    // Precision milling boring head + bar + protruding gold radial carbide insert tip
    const barR = Math.max(fluteR * 0.62, 2.2 / scale);
    const barLen = Math.max(fluteLen, 14);
    sections.push({
      h0: 1.5, h1: barLen, r0: barR, r1: barR * 1.08,
      ...PAL_STEEL,
      drawDetail: (c) => {
        // Protruding gold single-point radial carbide tip at bottom
        const tipRad = fluteR * 1.06;
        const p0 = project(px + F.ux * tipRad, py + F.uy * tipRad, pz + F.uz * tipRad);
        const p1 = project(px + 4.5 * F.ax + F.ux * (barR * 0.8), py + 4.5 * F.ay + F.uy * (barR * 0.8), pz + 4.5 * F.az + F.uz * (barR * 0.8));
        const p2 = project(px + 2.2 * F.ax + F.ux * (barR * 0.55) + F.vx * (barR * 0.35), py + 2.2 * F.ay + F.uy * (barR * 0.55) + F.vy * (barR * 0.35), pz + 2.2 * F.az + F.uz * (barR * 0.55) + F.vz * (barR * 0.35));
        c.save();
        c.fillStyle = '#f59e0b';
        c.strokeStyle = '#78350f';
        c.lineWidth = 1.0;
        c.beginPath();
        c.moveTo(p0[0], p0[1]);
        c.lineTo(p1[0], p1[1]);
        c.lineTo(p2[0], p2[1]);
        c.closePath();
        c.fill();
        c.stroke();
        c.restore();
      },
    });
  } else {
    // Default: flat_end_mill
    const turns = clamp(fluteLen / Math.max(fluteR * 4.8, 8), 0.55, 2.4);
    sections.push({
      h0: 0, h1: fluteLen, r0: fluteR, r1: fluteR,
      ...PAL_GOLD,
      drawDetail: (c) => drawHelicalFlutes3D(c, project, px, py, pz, F, {
        h0: 0, h1: fluteLen, r0: fluteR, r1: fluteR,
        fluteCount: clamp(flutes || 4, 2, 5), turns,
        color: 'rgba(120, 53, 15, 0.72)',
        highlightColor: 'rgba(254, 240, 138, 0.55)',
        lineWidth: clamp(fluteR * scale * 0.28, 0.95, 2.2),
      }),
    });
  }

  // Shared Shank + ER Collet Nut + Stepped BT/CAT/HSK Tool Holder (except face_mill which built its own arbor)
  let holderTopH = reach + holderLen;
  if (kind !== 'face_mill') {
    const shankStart = (kind === 'center_drill' || kind === 't_slot_cutter' || kind === 'u_drill')
      ? Math.max(fluteLen, sections[sections.length - 1].h1)
      : fluteLen;
    const effReach = Math.max(shankStart + 2, reach);
    if (effReach > shankStart + 0.5) {
      sections.push({
        h0: shankStart, h1: effReach, r0: shankR, r1: shankR,
        ...PAL_STEEL,
      });
    }
    const colletH = clamp(holderLen * 0.24, 6.5, 11);
    const colletEnd = effReach + colletH;
    // Tapered ER collet nut
    sections.push({
      h0: effReach, h1: colletEnd,
      r0: Math.max(shankR * 1.24, holderR * 0.52),
      r1: holderR * 0.86,
      ...PAL_COLLET,
    });
    // Lower stepped holder body
    const vGroove0 = effReach + holderLen * 0.66;
    const vGroove1 = effReach + holderLen * 0.78;
    holderTopH = effReach + holderLen;
    sections.push({
      h0: colletEnd, h1: vGroove0,
      r0: holderR, r1: holderR * 1.02,
      ...PAL_GUNMETAL,
    });
    // V-flange ATC retention groove ring
    sections.push({
      h0: vGroove0, h1: vGroove1,
      r0: holderR * 0.88, r1: holderR * 0.88,
      bodyDark: '#020617', bodyMid: '#1e293b', bodyLight: '#475569',
      capFar: '#0f172a', capNear: '#334155', stroke: strokeHolder,
    });
    // Upper holder flange
    sections.push({
      h0: vGroove1, h1: holderTopH,
      r0: holderR * 1.06, r1: holderR * 1.06,
      ...PAL_GUNMETAL,
    });
  } else {
    holderTopH = sections[sections.length - 1].h1;
  }

  // Optional Machine Spindle Nose / INTEGREX B-Axis Swivel Head housing above holder
  if (showSpindleNose) {
    const spH = isIntegrex ? 24 : 18;
    sections.push({
      h0: holderTopH, h1: holderTopH + spH,
      r0: holderR * 1.44, r1: holderR * (isIntegrex ? 1.68 : 1.54),
      bodyDark: '#0b1120', bodyMid: '#1e293b', bodyLight: '#475569',
      capFar: '#0f172a', capNear: '#334155',
      stroke: isIntegrex ? 'rgba(251,146,60,0.85)' : (isDark ? 'rgba(56,189,248,0.65)' : 'rgba(15,23,42,0.85)'),
    });
  }

  // Depth-sort far-to-near so 3D tool occlusion is exact from every viewing angle
  for (let i = 0; i < sections.length; i++) {
    const sec = sections[i];
    const mh = (sec.h0 + sec.h1) * 0.5;
    sec._depth = project(px + mh * F.ax, py + mh * F.ay, pz + mh * F.az)[2];
  }
  sections.sort((a, b) => b._depth - a._depth);

  ctx.save();
  // Subtle dashed tool-axis guide when tilted in 5-axis
  if (showAxisGuide && Math.abs(F.az) < 0.995) {
    const pTip = project(px, py, pz);
    const pTop = project(px + (holderTopH + 14) * F.ax, py + (holderTopH + 14) * F.ay, pz + (holderTopH + 14) * F.az);
    ctx.strokeStyle = 'rgba(167, 139, 250, 0.55)';
    ctx.lineWidth = 1.1;
    ctx.setLineDash([4, 4]);
    ctx.beginPath();
    ctx.moveTo(pTip[0], pTip[1]);
    ctx.lineTo(pTop[0], pTop[1]);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  for (let i = 0; i < sections.length; i++) {
    drawFrustum3D(ctx, project, px, py, pz, F, sections[i]);
  }

  // Crisp TCP (Tool Center Point) indicator dot
  if (showTcpDot) {
    const pTip = project(px, py, pz);
    ctx.fillStyle = activeSeg?.collision ? '#ef4444' : activeSeg?.op_kind === 'sampled_5axis' ? '#c084fc' : '#38bdf8';
    ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
    ctx.lineWidth = 1.15;
    ctx.beginPath();
    ctx.arc(pTip[0], pTip[1], 3.0, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }
  ctx.restore();
}

/* ============================================================================
 * LATHE 2D SECTION VIEW PROCEDURAL TOOLS
 * ============================================================================ */

function drawLatheAxialTool2D(ctx, tx, cy, scale, tInfo, kind, isDark) {
  const rawDia = Math.max(1.2, tInfo?.dia_mm || (kind === 'u_drill' ? 20 : 10));
  const rPx = Math.max(3.2, rawDia * 0.5 * scale);
  const fluteLenPx = clamp((tInfo?.flute_len_mm || Math.min(48, rawDia * 3.2)) * scale, Math.max(24, rPx * 3.2), 140);
  const reachPx = Math.max(fluteLenPx + 10, clamp((tInfo?.reach_mm || (rawDia * 4.2)) * scale, fluteLenPx + 10, 175));
  const holderH = Math.max(rPx * 1.9, 13);
  const holderLen = clamp(24, 18, 34);
  const edgeCol = isDark ? '#0f172a' : '#1e293b';

  const makeSteelGrad = (y0, y1) => {
    const g = ctx.createLinearGradient(0, y0, 0, y1);
    g.addColorStop(0, '#475569');
    g.addColorStop(0.28, '#f1f5f9');
    g.addColorStop(0.68, '#94a3b8');
    g.addColorStop(1, '#334155');
    return g;
  };

  if (kind === 'u_drill') {
    // Indexable U-Drill: flat 180° nose + dual stepped gold carbide inserts + coolant-fluted steel body + flange collar
    const fluteEnd = tx + fluteLenPx;
    const flangeLenPx = clamp(rPx * 0.78, 6.5, 15);
    const flangeChamfPx = Math.min(3.0, flangeLenPx * 0.3);
    const flangeR = Math.max(rPx * 1.28, rPx + 3.5);
    const flangeEnd = fluteEnd + flangeLenPx;
    const shankEnd = Math.max(flangeEnd + 10, tx + reachPx);
    const shankR2d = Math.max(rPx * 0.96, (tInfo?.shank_dia_mm ? tInfo.shank_dia_mm * 0.5 * scale : rPx * 1.05));

    // Cylindrical Weldon shank behind flange collar
    ctx.fillStyle = makeSteelGrad(cy - shankR2d, cy + shankR2d);
    ctx.strokeStyle = edgeCol;
    ctx.lineWidth = 1.1;
    ctx.fillRect(flangeEnd, cy - shankR2d, shankEnd - flangeEnd, shankR2d * 2);
    ctx.strokeRect(flangeEnd, cy - shankR2d, shankEnd - flangeEnd, shankR2d * 2);

    // Wider chamfered steel flange collar
    const bodyR2d = rPx * 0.96;
    ctx.fillStyle = makeSteelGrad(cy - flangeR, cy + flangeR);
    ctx.beginPath();
    ctx.moveTo(fluteEnd, cy - bodyR2d);
    ctx.lineTo(fluteEnd + flangeChamfPx, cy - flangeR);
    ctx.lineTo(flangeEnd, cy - flangeR);
    ctx.lineTo(flangeEnd, cy + flangeR);
    ctx.lineTo(fluteEnd + flangeChamfPx, cy + flangeR);
    ctx.lineTo(fluteEnd, cy + bodyR2d);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Flat-nose nitrided alloy-steel fluted drill body (slightly under nominal OD for chip clearance behind outer insert)
    const bodyGrad = ctx.createLinearGradient(0, cy - bodyR2d, 0, cy + bodyR2d);
    bodyGrad.addColorStop(0, '#334155');
    bodyGrad.addColorStop(0.28, '#cbd5e1');
    bodyGrad.addColorStop(0.68, '#64748b');
    bodyGrad.addColorStop(1, '#1e293b');
    ctx.fillStyle = bodyGrad;
    ctx.strokeStyle = edgeCol;
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.moveTo(tx, cy - bodyR2d);
    ctx.lineTo(fluteEnd, cy - bodyR2d);
    ctx.lineTo(fluteEnd, cy + bodyR2d);
    ctx.lineTo(tx, cy + bodyR2d);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Gentle wide-pitch coolant flutes + internal TSC channel indicator clipped inside body
    ctx.save();
    ctx.clip();
    const flutePitch = clamp(rPx * 3.8, 16, 40);
    ctx.strokeStyle = 'rgba(15, 23, 42, 0.56)';
    ctx.lineWidth = clamp(rPx * 0.28, 1.4, 3.2);
    for (let x = tx + 6; x < fluteEnd + flutePitch; x += flutePitch) {
      ctx.beginPath();
      ctx.moveTo(x, cy - rPx - 2);
      ctx.lineTo(x + flutePitch * 0.52, cy + rPx + 2);
      ctx.stroke();
    }
    // Subtle center through-coolant (TSC) channel line
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.55)';
    ctx.lineWidth = 1.0;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(tx + 4, cy);
    ctx.lineTo(fluteEnd - 2, cy);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.restore();

    // Dual stepped gold/TiAlN carbide indexable inserts at flat 180° nose (outer peripheral + central inner)
    const insW = clamp(rPx * 0.68, 4.5, 11);
    const drawGoldInsert2D = (yTop, yBot) => {
      const ig = ctx.createLinearGradient(tx, yTop, tx + insW, yBot);
      ig.addColorStop(0, '#fef08a');
      ig.addColorStop(0.45, '#f59e0b');
      ig.addColorStop(1, '#b45309');
      ctx.fillStyle = ig;
      ctx.strokeStyle = '#78350f';
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.moveTo(tx, yTop);
      ctx.lineTo(tx + insW, yTop + 0.5);
      ctx.lineTo(tx + insW, yBot - 0.5);
      ctx.lineTo(tx, yBot);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // Torx insert clamp screw dot
      ctx.fillStyle = '#451a03';
      ctx.beginPath();
      ctx.arc(tx + insW * 0.52, (yTop + yBot) * 0.5, Math.max(1.1, Math.min(1.8, (yBot - yTop) * 0.16)), 0, Math.PI * 2);
      ctx.fill();
    };

    // Outer peripheral insert (upper cutting edge seated at exact +toolR OD)
    drawGoldInsert2D(cy - rPx, cy - rPx * 0.22);
    // Central inner insert (stepped across spindle centerline)
    drawGoldInsert2D(cy - rPx * 0.12, cy + rPx * 0.66);

    drawLatheAxialHolder2D(ctx, shankEnd, cy, Math.max(holderH, flangeR * 1.25), holderLen, isDark);
    return;
  }

  if (kind === 'center_drill') {
    const pilotR = rPx;
    const bodyDia = tInfo?.shank_dia_mm || Math.max(rawDia * 2.4, rawDia + 3.0);
    const bodyR = Math.max(pilotR * 1.9, bodyDia * 0.5 * scale);
    const pilotConePx = Math.max(2.5, pilotR / Math.tan(59 * Math.PI / 180));
    const pilotLenPx = Math.max(pilotConePx + 5, rawDia * 1.05 * scale);
    const ang = clamp(tInfo?.angle_deg || 60, 45, 120);
    const flarePx = Math.max(5, (bodyR - pilotR) / Math.tan((ang * 0.5) * Math.PI / 180));
    const bodyEnd = tx + pilotLenPx + flarePx + Math.max(22, bodyR * 2.2);

    ctx.fillStyle = makeSteelGrad(cy - bodyR, cy + bodyR);
    ctx.strokeStyle = edgeCol;
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.moveTo(tx, cy);
    ctx.lineTo(tx + pilotConePx, cy - pilotR);
    ctx.lineTo(tx + pilotLenPx, cy - pilotR);
    ctx.lineTo(tx + pilotLenPx + flarePx, cy - bodyR);
    ctx.lineTo(bodyEnd, cy - bodyR);
    ctx.lineTo(bodyEnd, cy + bodyR);
    ctx.lineTo(tx + pilotLenPx + flarePx, cy + bodyR);
    ctx.lineTo(tx + pilotLenPx, cy + pilotR);
    ctx.lineTo(tx + pilotConePx, cy + pilotR);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Gold tint on 60° countersink flare
    ctx.fillStyle = 'rgba(245, 158, 11, 0.45)';
    ctx.beginPath();
    ctx.moveTo(tx + pilotLenPx, cy - pilotR);
    ctx.lineTo(tx + pilotLenPx + flarePx, cy - bodyR);
    ctx.lineTo(tx + pilotLenPx + flarePx, cy + bodyR);
    ctx.lineTo(tx + pilotLenPx, cy + pilotR);
    ctx.closePath();
    ctx.fill();

    // Turret collet holder
    drawLatheAxialHolder2D(ctx, bodyEnd, cy, Math.max(bodyR * 1.5, 14), holderLen, isDark);
    return;
  }

  if (kind === 'tap') {
    const leadPx = clamp(rPx * 1.15, 5, fluteLenPx * 0.28);
    const bodyEnd = tx + fluteLenPx;
    const shankEnd = tx + reachPx;

    // Shank behind threads
    ctx.fillStyle = makeSteelGrad(cy - rPx * 0.9, cy + rPx * 0.9);
    ctx.strokeStyle = edgeCol;
    ctx.lineWidth = 1.1;
    ctx.fillRect(bodyEnd, cy - rPx * 0.88, shankEnd - bodyEnd, rPx * 1.76);
    ctx.strokeRect(bodyEnd, cy - rPx * 0.88, shankEnd - bodyEnd, rPx * 1.76);

    // Tapered lead + grooved threaded body
    ctx.fillStyle = makeSteelGrad(cy - rPx, cy + rPx);
    ctx.beginPath();
    ctx.moveTo(tx, cy - rPx * 0.62);
    ctx.lineTo(tx + leadPx, cy - rPx);
    ctx.lineTo(bodyEnd, cy - rPx);
    ctx.lineTo(bodyEnd, cy + rPx);
    ctx.lineTo(tx + leadPx, cy + rPx);
    ctx.lineTo(tx, cy + rPx * 0.62);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Sawtooth thread grooves
    const toothPitch = clamp(rPx * 0.55, 3.2, 6.5);
    ctx.strokeStyle = 'rgba(15, 23, 42, 0.72)';
    ctx.lineWidth = 1.05;
    ctx.beginPath();
    for (let x = tx + 2; x < bodyEnd - 1; x += toothPitch) {
      const fracLead = x < tx + leadPx ? (x - tx) / leadPx : 1;
      const rr = rPx * (0.64 + 0.36 * fracLead);
      ctx.moveTo(x, cy - rr);
      ctx.lineTo(x + toothPitch * 0.3, cy + rr);
    }
    ctx.stroke();

    // Central straight flute relief
    ctx.fillStyle = 'rgba(15, 23, 42, 0.35)';
    ctx.fillRect(tx + 2, cy - rPx * 0.22, bodyEnd - tx - 3, rPx * 0.44);

    drawLatheAxialHolder2D(ctx, shankEnd, cy, holderH, holderLen, isDark);
    return;
  }

  // twist_drill, spot_drill, reamer
  const ang = clamp(tInfo?.angle_deg || (kind === 'spot_drill' ? 90 : 118), 55, 160);
  const conePx = kind === 'reamer'
    ? Math.min(3.5, rPx * 0.4)
    : clamp(rPx / Math.tan((ang * 0.5) * Math.PI / 180), 3.0, Math.min(rPx * 2.4, fluteLenPx * 0.45));
  const fluteEnd = tx + fluteLenPx;
  const shankEnd = tx + reachPx;

  // Unfluted shank
  ctx.fillStyle = makeSteelGrad(cy - rPx * 0.94, cy + rPx * 0.94);
  ctx.strokeStyle = edgeCol;
  ctx.lineWidth = 1.1;
  ctx.fillRect(fluteEnd, cy - rPx * 0.94, shankEnd - fluteEnd, rPx * 1.88);
  ctx.strokeRect(fluteEnd, cy - rPx * 0.94, shankEnd - fluteEnd, rPx * 1.88);

  // Main drill/spot/reamer body + true conical tip
  ctx.fillStyle = kind === 'spot_drill'
    ? (() => {
        const g = ctx.createLinearGradient(0, cy - rPx, 0, cy + rPx);
        g.addColorStop(0, '#b45309');
        g.addColorStop(0.32, '#fef08a');
        g.addColorStop(0.7, '#f59e0b');
        g.addColorStop(1, '#78350f');
        return g;
      })()
    : makeSteelGrad(cy - rPx, cy + rPx);
  ctx.strokeStyle = edgeCol;
  ctx.lineWidth = 1.25;
  ctx.beginPath();
  if (kind === 'reamer') {
    ctx.moveTo(tx, cy - rPx * 0.8);
    ctx.lineTo(tx + conePx, cy - rPx);
    ctx.lineTo(fluteEnd, cy - rPx);
    ctx.lineTo(fluteEnd, cy + rPx);
    ctx.lineTo(tx + conePx, cy + rPx);
    ctx.lineTo(tx, cy + rPx * 0.8);
  } else {
    ctx.moveTo(tx, cy);
    ctx.lineTo(tx + conePx, cy - rPx);
    ctx.lineTo(fluteEnd, cy - rPx);
    ctx.lineTo(fluteEnd, cy + rPx);
    ctx.lineTo(tx + conePx, cy + rPx);
  }
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  // Helical twist-flute stripes (or straight flutes for reamer)
  ctx.save();
  ctx.clip();
  if (kind === 'reamer') {
    ctx.strokeStyle = 'rgba(15, 23, 42, 0.55)';
    ctx.lineWidth = 1.1;
    for (const f of [-0.55, 0, 0.55]) {
      ctx.beginPath();
      ctx.moveTo(tx + conePx, cy + f * rPx);
      ctx.lineTo(fluteEnd, cy + f * rPx);
      ctx.stroke();
    }
  } else {
    const pitch = clamp(rPx * 2.35, 8, 22);
    ctx.strokeStyle = kind === 'spot_drill' ? 'rgba(120, 53, 15, 0.62)' : 'rgba(15, 23, 42, 0.62)';
    ctx.lineWidth = clamp(rPx * 0.34, 1.4, 3.6);
    for (let x = tx + conePx - pitch; x < fluteEnd + pitch; x += pitch) {
      ctx.beginPath();
      ctx.moveTo(x, cy - rPx - 2);
      ctx.lineTo(x + pitch * 0.68, cy + rPx + 2);
      ctx.stroke();
    }
    // Chisel edge line from apex
    ctx.strokeStyle = 'rgba(15, 23, 42, 0.55)';
    ctx.lineWidth = 1.0;
    ctx.beginPath();
    ctx.moveTo(tx, cy);
    ctx.lineTo(tx + conePx, cy);
    ctx.stroke();
  }
  ctx.restore();

  drawLatheAxialHolder2D(ctx, shankEnd, cy, holderH, holderLen, isDark);
}

function drawLatheAxialHolder2D(ctx, x0, cy, halfH, len, isDark) {
  const colletLen = 7;
  // Tapered ER collet nut
  const cg = ctx.createLinearGradient(0, cy - halfH, 0, cy + halfH);
  cg.addColorStop(0, '#312e81');
  cg.addColorStop(0.35, '#818cf8');
  cg.addColorStop(0.75, '#4f46e5');
  cg.addColorStop(1, '#1e1b4b');
  ctx.fillStyle = cg;
  ctx.strokeStyle = isDark ? 'rgba(148,163,184,0.65)' : '#0f172a';
  ctx.lineWidth = 1.1;
  ctx.beginPath();
  ctx.moveTo(x0, cy - halfH * 0.62);
  ctx.lineTo(x0 + colletLen, cy - halfH * 0.9);
  ctx.lineTo(x0 + colletLen, cy + halfH * 0.9);
  ctx.lineTo(x0, cy + halfH * 0.62);
  ctx.closePath();
  ctx.fill();
  ctx.stroke();

  // Dark steel turret toolholder body
  const hg = ctx.createLinearGradient(0, cy - halfH, 0, cy + halfH);
  hg.addColorStop(0, '#0f172a');
  hg.addColorStop(0.32, '#475569');
  hg.addColorStop(0.7, '#1e293b');
  hg.addColorStop(1, '#090d16');
  ctx.fillStyle = hg;
  ctx.fillRect(x0 + colletLen, cy - halfH, len, halfH * 2);
  ctx.strokeRect(x0 + colletLen, cy - halfH, len, halfH * 2);
}

/**
 * Draw a shape-accurate 2D Lathe tool (insert + holder, boring bar, grooving/parting blade,
 * threading insert, or coaxial drill/center drill/tap) in the 2D Section View.
 */
export function drawLatheTool2D(ctx, toX, toY, originY, scale, toolPos, tInfo, activeSeg, isDark) {
  const z = toolPos[2];
  const r = Math.abs(toolPos[0]);
  const tx = toX(z);
  const ty = toY(r);
  const kind = normalizeLatheKind(tInfo?.tool_type);

  ctx.save();

  // Axial centerline tools (twist_drill, u_drill, center_drill, spot_drill, tap, reamer)
  if (
    kind === 'twist_drill' ||
    kind === 'u_drill' ||
    kind === 'center_drill' ||
    kind === 'spot_drill' ||
    kind === 'tap' ||
    kind === 'reamer'
  ) {
    const opKind = (activeSeg?.op_kind || '').toLowerCase();
    const isEccentricBore = kind === 'u_drill' && (opKind === 'bore_rough' || opKind === 'bore_finish');
    let cy;
    if (isEccentricBore) {
      const toolR = Math.max(0, (tInfo?.dia_mm || 20) * 0.5);
      const axisR = r >= toolR ? (r - toolR) : r;
      cy = toY(axisR);
    } else {
      cy = r < 0.5 ? originY : ty;
    }
    drawLatheAxialTool2D(ctx, tx, cy, scale, tInfo, kind, isDark);
    ctx.restore();
    return;
  }

  const goldGrad = (x0, y0, x1, y1) => {
    const g = ctx.createLinearGradient(x0, y0, x1, y1);
    g.addColorStop(0, '#fef08a');
    g.addColorStop(0.45, '#f59e0b');
    g.addColorStop(1, '#b45309');
    return g;
  };
  const shankGradH = (x0, x1) => {
    const g = ctx.createLinearGradient(x0, 0, x1, 0);
    g.addColorStop(0, '#1e293b');
    g.addColorStop(0.32, '#64748b');
    g.addColorStop(0.72, '#334155');
    g.addColorStop(1, '#0f172a');
    return g;
  };
  const shankGradV = (y0, y1) => {
    const g = ctx.createLinearGradient(0, y0, 0, y1);
    g.addColorStop(0, '#1e293b');
    g.addColorStop(0.3, '#64748b');
    g.addColorStop(0.7, '#334155');
    g.addColorStop(1, '#0f172a');
    return g;
  };
  const holderStroke = isDark ? '#94a3b8' : '#0f172a';
  const insertStroke = '#78350f';

  if (kind === 'id_bore' || kind === 'id_groove' || kind === 'id_thread') {
    // Slim horizontal steel boring bar extending right (+Z) below the cutting tip
    const barThick = clamp(Math.max(7.5, Math.min(12, 3.2 * scale)), 7, 13);
    const barLen = clamp((tInfo?.reach_mm || 48) * scale * 0.72, 46, 92);
    const shankLen = 22;
    const barTopY = ty + (kind === 'id_groove' ? 5.5 : 4.2);

    // Cylindrical steel boring bar shaft
    ctx.fillStyle = shankGradV(barTopY, barTopY + barThick);
    ctx.strokeStyle = holderStroke;
    ctx.lineWidth = 1.15;
    ctx.beginPath();
    ctx.roundRect(tx + 1, barTopY, barLen, barThick, 2);
    ctx.fill();
    ctx.stroke();

    // Stepped thicker rear clamping collar on turret side
    ctx.fillStyle = shankGradV(barTopY - 3, barTopY + barThick + 3);
    ctx.fillRect(tx + 1 + barLen, barTopY - 3, shankLen, barThick + 6);
    ctx.strokeRect(tx + 1 + barLen, barTopY - 3, shankLen, barThick + 6);

    if (kind === 'id_groove') {
      const wPx = Math.max(3.6, (tInfo?.width_mm || 3.0) * scale);
      ctx.fillStyle = goldGrad(tx, ty, tx + wPx, barTopY + 3);
      ctx.strokeStyle = insertStroke;
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.moveTo(tx, ty);
      ctx.lineTo(tx + wPx, ty);
      ctx.lineTo(tx + wPx + 1.5, barTopY + 3.5);
      ctx.lineTo(tx - 0.5, barTopY + 3.5);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    } else if (kind === 'id_thread') {
      const ang = clamp(tInfo?.angle_deg || 60, 29, 75);
      const insH = Math.max(7.5, barTopY - ty + 3.5);
      const halfBase = insH * Math.tan((ang * 0.5) * Math.PI / 180);
      ctx.fillStyle = goldGrad(tx - halfBase, ty, tx + halfBase, ty + insH);
      ctx.strokeStyle = insertStroke;
      ctx.lineWidth = 1.1;
      ctx.beginPath();
      ctx.moveTo(tx, ty);
      ctx.lineTo(tx + halfBase, ty + insH);
      ctx.lineTo(tx - halfBase, ty + insH);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    } else {
      // id_bore: angled diamond carbide insert (DCMT / CCMT) seated at front nose
      const noseR = clamp((tInfo?.corner_rad_mm || 0.4) * scale * 1.4, 0.8, 3.0);
      ctx.fillStyle = goldGrad(tx, ty, tx + 11, barTopY + 5);
      ctx.strokeStyle = insertStroke;
      ctx.lineWidth = 1.15;
      ctx.beginPath();
      ctx.moveTo(tx + noseR * 0.4, ty);
      ctx.lineTo(tx + 11.5, ty + 2.8);
      ctx.lineTo(tx + 8.5, barTopY + 5.2);
      ctx.lineTo(tx + 0.8, barTopY + 3.2);
      ctx.quadraticCurveTo(tx - 0.8, ty + 0.5, tx + noseR * 0.4, ty);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();

      // Center clamp screw dot
      ctx.fillStyle = '#451a03';
      ctx.beginPath();
      ctx.arc(tx + 5.4, ty + 4.4, 1.35, 0, Math.PI * 2);
      ctx.fill();
    }
  } else if (kind === 'od_groove' || kind === 'part_off') {
    // Narrow square-nose grooving / parting blade matching exact width_mm + recessed steel blade block
    const isPartOff = kind === 'part_off';
    const wPx = Math.max(3.6, (tInfo?.width_mm || 3.0) * scale);
    const tipH = clamp(Math.max(6.5, wPx * 1.45), 6.5, 11);
    const bladeLen = isPartOff ? clamp(36, 30, 52) : clamp(20, 16, 30);
    const blockW = Math.max(wPx + 12, 17);
    const blockH = 26;

    // Slim recessed steel parting/grooving blade extending up (+R)
    const bladeLeft = tx + 0.2;
    const bladeW = Math.max(wPx - 0.4, 3.0);
    ctx.fillStyle = shankGradH(bladeLeft, bladeLeft + bladeW);
    ctx.strokeStyle = holderStroke;
    ctx.lineWidth = 1.05;
    ctx.fillRect(bladeLeft, ty - tipH - bladeLen, bladeW, bladeLen + 1);
    ctx.strokeRect(bladeLeft, ty - tipH - bladeLen, bladeW, bladeLen + 1);

    // Clamping blade-holder block above
    const blkLeft = tx - 2.5;
    const blkTop = ty - tipH - bladeLen - blockH + 4;
    ctx.fillStyle = shankGradH(blkLeft, blkLeft + blockW);
    ctx.fillRect(blkLeft, blkTop, blockW, blockH);
    ctx.strokeRect(blkLeft, blkTop, blockW, blockH);

    // Two subtle clamp bolts on the parting block
    ctx.fillStyle = isDark ? '#94a3b8' : '#cbd5e1';
    ctx.beginPath();
    ctx.arc(blkLeft + blockW * 0.62, blkTop + blockH * 0.35, 1.8, 0, Math.PI * 2);
    ctx.arc(blkLeft + blockW * 0.62, blkTop + blockH * 0.72, 1.8, 0, Math.PI * 2);
    ctx.fill();

    // Gold square-nose carbide grooving/parting insert tip
    ctx.fillStyle = goldGrad(tx, ty - tipH, tx + wPx, ty);
    ctx.strokeStyle = insertStroke;
    ctx.lineWidth = 1.15;
    ctx.beginPath();
    ctx.moveTo(tx, ty);
    ctx.lineTo(tx + wPx, ty);
    ctx.lineTo(tx + wPx - 0.3, ty - tipH);
    ctx.lineTo(tx + 0.3, ty - tipH);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
  } else if (kind === 'od_thread') {
    // Sharp 60° (or angle_deg) V-point threading insert seated in dark steel shank
    const ang = clamp(tInfo?.angle_deg || 60, 29, 75);
    const insH = 12.5;
    const halfBase = insH * Math.tan((ang * 0.5) * Math.PI / 180);

    // Dark steel threading shank above insert
    const shankW = Math.max(15, halfBase * 2 + 4);
    ctx.fillStyle = shankGradH(tx - halfBase - 1, tx - halfBase - 1 + shankW);
    ctx.strokeStyle = holderStroke;
    ctx.lineWidth = 1.15;
    ctx.beginPath();
    ctx.moveTo(tx - halfBase - 1, ty - insH + 2);
    ctx.lineTo(tx + halfBase + 3, ty - insH + 2);
    ctx.lineTo(tx + halfBase + 3, ty - insH - 34);
    ctx.lineTo(tx - halfBase - 1, ty - insH - 34);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Sharp gold 60° triangular threading insert
    ctx.fillStyle = goldGrad(tx - halfBase, ty - insH, tx + halfBase, ty);
    ctx.strokeStyle = insertStroke;
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(tx, ty);
    ctx.lineTo(tx - halfBase, ty - insH);
    ctx.lineTo(tx + halfBase, ty - insH);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Center screw dot
    ctx.fillStyle = '#451a03';
    ctx.beginPath();
    ctx.arc(tx, ty - insH * 0.64, 1.4, 0, Math.PI * 2);
    ctx.fill();
  } else {
    // od_turn / od_rough / od_finish: Diamond carbide insert (CNMG / VNMG / DNMG) + dark steel shank holder
    const noseMm = tInfo?.corner_rad_mm || 0.6;
    const isFinish = noseMm <= 0.45 || /finish|vnmg|dnmg/i.test(tInfo?.name || '');
    const insH = isFinish ? 14.5 : 13.0;
    const leftDx = isFinish ? -3.2 : -5.5;
    const rightDx = isFinish ? 7.2 : 9.2;
    const noseR = clamp(noseMm * scale * 1.4, 1.0, 3.4);

    // Dark steel shank holder with pocket shoulder
    const shLeft = tx + leftDx - 1.5;
    const shRight = tx + rightDx + 7.5;
    const shTop = ty - insH - 34;
    ctx.fillStyle = shankGradH(shLeft, shRight);
    ctx.strokeStyle = holderStroke;
    ctx.lineWidth = 1.15;
    ctx.beginPath();
    ctx.moveTo(shLeft, ty - insH * 0.65);
    ctx.lineTo(tx + leftDx + 0.5, ty - insH * 0.55);
    ctx.lineTo(tx + rightDx + 1.5, ty - insH * 0.45);
    ctx.lineTo(shRight, ty - insH * 0.55);
    ctx.lineTo(shRight, shTop);
    ctx.lineTo(shLeft, shTop);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Clamp finger accent on holder
    ctx.fillStyle = isDark ? '#475569' : '#64748b';
    ctx.fillRect(tx - 1.5, ty - insH - 12, 8, 5);

    // Gold TiN/TiAlN diamond carbide insert with visible rounded nose
    ctx.fillStyle = goldGrad(tx + leftDx, ty - insH, tx + rightDx, ty);
    ctx.strokeStyle = insertStroke;
    ctx.lineWidth = 1.25;
    ctx.beginPath();
    ctx.moveTo(tx - noseR * 0.5, ty - noseR * 0.45);
    ctx.lineTo(tx + leftDx, ty - insH * 0.68);
    ctx.lineTo(tx + (leftDx + rightDx) * 0.45, ty - insH * 1.24);
    ctx.lineTo(tx + rightDx, ty - insH * 0.52);
    ctx.lineTo(tx + noseR * 0.65, ty - noseR * 0.35);
    ctx.quadraticCurveTo(tx, ty + noseR * 0.35, tx - noseR * 0.5, ty - noseR * 0.45);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Dark center mounting hole / pin inside the diamond insert
    ctx.fillStyle = '#451a03';
    ctx.beginPath();
    ctx.arc(tx + (leftDx + rightDx) * 0.25, ty - insH * 0.66, 1.55, 0, Math.PI * 2);
    ctx.fill();
  }

  // Crisp cutting-tip indicator dot on collision
  if (activeSeg?.collision) {
    ctx.fillStyle = '#ef4444';
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.arc(tx, ty, 3.6, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();
  }

  ctx.restore();
}

/* ============================================================================
 * LATHE 3D CUTAWAY & MILL-TURN TURNING TOOLS
 * ============================================================================ */

/**
 * Draw a depth-sorted 3D extruded prism defined by a 2D polygon in local (s, r) coordinates
 * extruded by [-halfT, +halfT] along tangential vector T.
 */
function drawExtrudedPrism3D(ctx, project, origin, S, R, T, poly2d, halfT, colors) {
  const n = poly2d.length;
  if (n < 3) return;
  const front = new Array(n);
  const back = new Array(n);
  let frontDepth = 0;
  let backDepth = 0;

  for (let i = 0; i < n; i++) {
    const s = poly2d[i][0];
    const r = poly2d[i][1];
    const bx = origin[0] + s * S[0] + r * R[0];
    const by = origin[1] + s * S[1] + r * R[1];
    const bz = origin[2] + s * S[2] + r * R[2];
    const pf = project(bx - halfT * T[0], by - halfT * T[1], bz - halfT * T[2]);
    const pb = project(bx + halfT * T[0], by + halfT * T[1], bz + halfT * T[2]);
    front[i] = pf;
    back[i] = pb;
    frontDepth += pf[2];
    backDepth += pb[2];
  }
  frontDepth /= n;
  backDepth /= n;

  const faces = [
    { pts: front, depth: frontDepth, fill: colors.faceA, stroke: colors.stroke },
    { pts: back, depth: backDepth, fill: colors.faceB, stroke: colors.stroke },
  ];
  for (let i = 0; i < n; i++) {
    const j = (i + 1) % n;
    const p0 = front[i], p1 = front[j], p2 = back[j], p3 = back[i];
    const d = (p0[2] + p1[2] + p2[2] + p3[2]) * 0.25;
    faces.push({
      pts: [p0, p1, p2, p3],
      depth: d,
      fill: (i & 1) === 0 ? colors.sideA : colors.sideB,
      stroke: colors.stroke,
    });
  }
  faces.sort((a, b) => b.depth - a.depth);

  for (let f = 0; f < faces.length; f++) {
    const face = faces[f];
    const pts = face.pts;
    ctx.beginPath();
    ctx.moveTo(pts[0][0], pts[0][1]);
    for (let k = 1; k < pts.length; k++) ctx.lineTo(pts[k][0], pts[k][1]);
    ctx.closePath();
    ctx.fillStyle = face.fill;
    ctx.fill();
    if (face.stroke) {
      ctx.strokeStyle = face.stroke;
      ctx.lineWidth = 0.85;
      ctx.stroke();
    }
  }
}

/**
 * Draw a shape-accurate 3D Lathe cutting tool (for 3D Revolved Cutaway Lathe View
 * AND Mill-Turn INTEGREX turning mode!).
 *
 * Coordinate frame:
 *  - `tipPos3D`: `[x, y, z]` world coordinates of the active cutting tip.
 *  - `opts.spindleDir`: unit vector pointing away from chuck along spindle Z (default `[1, 0, 0]`).
 *  - `opts.radialDir`: unit vector pointing radially outward toward turret (default `[0, 0, 1]`).
 *  - `opts.tangentialDir`: unit vector perpendicular to cutaway plane (default `[0, 1, 0]`).
 */
export function drawLatheTool3D(ctx, project, scale, tipPos3D, tInfo, activeSeg, opts = {}) {
  const isDark = opts.isDark !== false;
  const safeScale = Math.max(0.25, scale || 2.0);
  const S = opts.spindleDir || [1, 0, 0];
  const R = opts.radialDir || [0, 0, 1];
  const T = opts.tangentialDir || [0, 1, 0];
  const showSpindleNose = Boolean(opts.showSpindleNose);
  const kind = normalizeLatheKind(tInfo?.tool_type);

  // Coaxial lathe drills, U-drills, center drills, taps, reamers -> full 3D procedural rotating tool along spindleDir!
  if (
    kind === 'twist_drill' ||
    kind === 'u_drill' ||
    kind === 'center_drill' ||
    kind === 'spot_drill' ||
    kind === 'tap' ||
    kind === 'reamer'
  ) {
    drawMillingTool3D(ctx, project, tipPos3D, S, tInfo, activeSeg, {
      scale: safeScale,
      isDark,
      showSpindleNose: false,
      isIntegrex: false,
      showAxisGuide: false,
      showTcpDot: true,
      radialDir: R,
    });
    return;
  }

  // Real-world mm sizing with gentle readability clamp when zoomed out
  const unitMm = Math.max(1.0, 2.2 / safeScale);
  const strokeHolder = isDark ? 'rgba(148, 163, 184, 0.72)' : 'rgba(15, 23, 42, 0.88)';
  const strokeInsert = 'rgba(120, 53, 15, 0.92)';

  const HOLDER_COL = {
    faceA: '#334155',
    faceB: '#1e293b',
    sideA: '#475569',
    sideB: '#0f172a',
    stroke: strokeHolder,
  };
  const GOLD_COL = {
    faceA: '#fbbf24',
    faceB: '#d97706',
    sideA: '#fef08a',
    sideB: '#b45309',
    stroke: strokeInsert,
  };

  const drawBHeadCollar = (hStart, rad) => {
    if (!showSpindleNose) return;
    const Fhead = buildOrthonormalFrame(R[0], R[1], R[2]);
    const noseSec = {
      h0: hStart, h1: hStart + 20,
      r0: rad * 1.25, r1: rad * 1.48,
      bodyDark: '#0b1120', bodyMid: '#1e293b', bodyLight: '#475569',
      capFar: '#0f172a', capNear: '#334155',
      stroke: 'rgba(251, 146, 60, 0.85)',
    };
    drawFrustum3D(ctx, project, tipPos3D[0], tipPos3D[1], tipPos3D[2], Fhead, noseSec);
  };

  ctx.save();

  if (kind === 'id_bore' || kind === 'id_groove' || kind === 'id_thread') {
    // Slim horizontal 3D cylindrical steel boring bar along +S below tip + 3D gold carbide insert at nose
    const barR = clamp(Math.max(2.6, 3.6 * unitMm), 2.5, 6.0);
    const barLen = clamp(tInfo?.reach_mm || 44, 28, 64);
    const dropR = barR + 1.8 * unitMm;
    const barOrigin = [
      tipPos3D[0] + 1.5 * unitMm * S[0] - dropR * R[0],
      tipPos3D[1] + 1.5 * unitMm * S[1] - dropR * R[1],
      tipPos3D[2] + 1.5 * unitMm * S[2] - dropR * R[2],
    ];
    const F = buildOrthonormalFrame(S[0], S[1], S[2]);

    // Depth-order bar shaft vs insert
    const barMid = project(
      barOrigin[0] + (barLen * 0.5) * S[0],
      barOrigin[1] + (barLen * 0.5) * S[1],
      barOrigin[2] + (barLen * 0.5) * S[2]
    );
    const tipP = project(tipPos3D[0], tipPos3D[1], tipPos3D[2]);

    const drawBar = () => {
      const collarSec = {
        h0: barLen, h1: barLen + 14, r0: barR * 1.45, r1: barR * 1.5,
        bodyDark: '#0f172a', bodyMid: '#334155', bodyLight: '#64748b',
        capFar: '#1e293b', capNear: '#475569', stroke: strokeHolder,
      };
      const shaftSec = {
        h0: 0, h1: barLen, r0: barR, r1: barR,
        bodyDark: '#334155', bodyMid: '#94a3b8', bodyLight: '#e2e8f0',
        capFar: '#475569', capNear: '#cbd5e1', stroke: strokeHolder,
      };
      const secs = [shaftSec, collarSec];
      for (const s of secs) {
        const mh = (s.h0 + s.h1) * 0.5;
        s._d = project(barOrigin[0] + mh * S[0], barOrigin[1] + mh * S[1], barOrigin[2] + mh * S[2])[2];
      }
      secs.sort((a, b) => b._d - a._d);
      for (const s of secs) drawFrustum3D(ctx, project, barOrigin[0], barOrigin[1], barOrigin[2], F, s);
    };

    const drawInsert = () => {
      const halfT = clamp(1.4 * unitMm, 1.1, 2.8);
      if (kind === 'id_groove') {
        const w = Math.max(tInfo?.width_mm || 3.0, 2.2 * unitMm);
        const h = dropR + barR * 0.4;
        drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
          [0, 0], [w, 0], [w + 0.6 * unitMm, -h], [-0.2 * unitMm, -h],
        ], halfT, GOLD_COL);
      } else if (kind === 'id_thread') {
        const ang = clamp(tInfo?.angle_deg || 60, 29, 75);
        const h = dropR + barR * 0.35;
        const hb = h * Math.tan((ang * 0.5) * Math.PI / 180);
        drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
          [0, 0], [hb, -h], [-hb, -h],
        ], halfT, GOLD_COL);
      } else {
        const h = dropR + barR * 0.4;
        drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
          [0, 0], [6.5 * unitMm, -1.8 * unitMm], [5.0 * unitMm, -h], [0.4 * unitMm, -h * 0.72],
        ], halfT, GOLD_COL);
      }
    };

    if (barMid[2] >= tipP[2]) {
      drawBar();
      drawInsert();
    } else {
      drawInsert();
      drawBar();
    }
  } else if (kind === 'od_groove' || kind === 'part_off') {
    const isPartOff = kind === 'part_off';
    const w = Math.max(tInfo?.width_mm || 3.0, 2.2 * unitMm);
    const tipH = clamp(Math.max(4.5, w * 1.5), 4.5, 9.5);
    const bladeH = isPartOff ? 26 * Math.max(1, unitMm * 0.75) : 14 * Math.max(1, unitMm * 0.75);
    const blkH = 18 * Math.max(1, unitMm * 0.75);
    const bladeT = clamp(w * 0.42, 1.3, 3.2);
    const blkT = clamp(Math.max(bladeT * 2.2, 4.5), 4.2, 8.5);

    const drawBlock = () => drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
      [-1.5 * unitMm, tipH + bladeH - 2],
      [w + 8 * unitMm, tipH + bladeH - 2],
      [w + 8 * unitMm, tipH + bladeH + blkH],
      [-1.5 * unitMm, tipH + bladeH + blkH],
    ], blkT, HOLDER_COL);

    const drawBlade = () => drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
      [0.2, tipH - 0.5], [w - 0.2, tipH - 0.5], [w - 0.2, tipH + bladeH], [0.2, tipH + bladeH],
    ], bladeT, HOLDER_COL);

    const drawTip = () => drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
      [0, 0], [w, 0], [w - 0.2, tipH], [0.2, tipH],
    ], bladeT * 1.08, GOLD_COL);

    const pTipD = project(tipPos3D[0], tipPos3D[1], tipPos3D[2])[2];
    const pBlkD = project(
      tipPos3D[0] + (tipH + bladeH + blkH * 0.5) * R[0],
      tipPos3D[1] + (tipH + bladeH + blkH * 0.5) * R[1],
      tipPos3D[2] + (tipH + bladeH + blkH * 0.5) * R[2]
    )[2];

    if (pBlkD >= pTipD) {
      drawBHeadCollar(tipH + bladeH + blkH, Math.max(blkT * 1.35, 9));
      drawBlock(); drawBlade(); drawTip();
    } else {
      drawTip(); drawBlade(); drawBlock();
      drawBHeadCollar(tipH + bladeH + blkH, Math.max(blkT * 1.35, 9));
    }
  } else if (kind === 'od_thread') {
    const ang = clamp(tInfo?.angle_deg || 60, 29, 75);
    const insH = 7.5 * unitMm;
    const hb = insH * Math.tan((ang * 0.5) * Math.PI / 180);
    const insT = clamp(1.8 * unitMm, 1.5, 3.2);
    const shT = clamp(4.8 * unitMm, 4.0, 8.5);
    const shH = 26 * Math.max(1, unitMm * 0.72);

    const drawShank = () => drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
      [-hb - 0.6 * unitMm, insH - 1.2 * unitMm],
      [hb + 2.4 * unitMm, insH - 1.2 * unitMm],
      [hb + 2.4 * unitMm, insH + shH],
      [-hb - 0.6 * unitMm, insH + shH],
    ], shT, HOLDER_COL);

    const drawInsert = () => drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
      [0, 0], [-hb, insH], [hb, insH],
    ], insT, GOLD_COL);

    const pTipD = project(tipPos3D[0], tipPos3D[1], tipPos3D[2])[2];
    const pShD = project(
      tipPos3D[0] + (insH + shH * 0.5) * R[0],
      tipPos3D[1] + (insH + shH * 0.5) * R[1],
      tipPos3D[2] + (insH + shH * 0.5) * R[2]
    )[2];
    if (pShD >= pTipD) {
      drawBHeadCollar(insH + shH, Math.max(shT * 1.4, 9));
      drawShank(); drawInsert();
    } else {
      drawInsert(); drawShank();
      drawBHeadCollar(insH + shH, Math.max(shT * 1.4, 9));
    }
  } else {
    // od_turn / od_rough / od_finish: 3D diamond carbide insert + dark steel shank holder
    const noseMm = tInfo?.corner_rad_mm || 0.6;
    const isFinish = noseMm <= 0.45 || /finish|vnmg|dnmg/i.test(tInfo?.name || '');
    const insH = (isFinish ? 8.2 : 7.4) * unitMm;
    const lS = (isFinish ? -1.8 : -3.4) * unitMm;
    const rS = (isFinish ? 4.4 : 5.8) * unitMm;
    const insT = clamp(2.0 * unitMm, 1.6, 3.4);
    const shT = clamp(5.0 * unitMm, 4.2, 8.8);
    const shH = 26 * Math.max(1, unitMm * 0.72);

    const drawShank = () => drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
      [lS - 1.2 * unitMm, insH * 0.65],
      [rS + 4.8 * unitMm, insH * 0.55],
      [rS + 4.8 * unitMm, insH + shH],
      [lS - 1.2 * unitMm, insH + shH],
    ], shT, HOLDER_COL);

    const drawInsert = () => drawExtrudedPrism3D(ctx, project, tipPos3D, S, R, T, [
      [0, 0],
      [lS, insH * 0.66],
      [(lS + rS) * 0.45, insH * 1.22],
      [rS, insH * 0.52],
    ], insT, GOLD_COL);

    const pTipD = project(tipPos3D[0], tipPos3D[1], tipPos3D[2])[2];
    const pShD = project(
      tipPos3D[0] + (insH + shH * 0.5) * R[0],
      tipPos3D[1] + (insH + shH * 0.5) * R[1],
      tipPos3D[2] + (insH + shH * 0.5) * R[2]
    )[2];
    if (pShD >= pTipD) {
      drawBHeadCollar(insH + shH, Math.max(shT * 1.4, 9));
      drawShank(); drawInsert();
    } else {
      drawInsert(); drawShank();
      drawBHeadCollar(insH + shH, Math.max(shT * 1.4, 9));
    }
  }

  // Highlighted TCP / cutting nose dot
  const pTip = project(tipPos3D[0], tipPos3D[1], tipPos3D[2]);
  ctx.fillStyle = activeSeg?.collision ? '#ef4444' : '#38bdf8';
  ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
  ctx.lineWidth = 1.1;
  ctx.beginPath();
  ctx.arc(pTip[0], pTip[1], activeSeg?.collision ? 3.8 : 2.6, 0, Math.PI * 2);
  ctx.fill();
  ctx.stroke();

  ctx.restore();
}

/* ============================================================================
 * HARDWARE DEPTH-BUFFERED WEBGL 3D TOOL MESH BUILDERS
 * (Shared Z-buffer occlusion with 3D CAD/Voxel solids, vises, clamps & chuck)
 * ============================================================================ */

function _createGlToolBuilder() {
  const tris = [];
  const edges = [];

  const pushTri = (
    ax, ay, az, anx, any, anz,
    bx, by, bz, bnx, bny, bnz,
    cx, cy, cz, cnx, cny, cnz,
    rgb
  ) => {
    const r = rgb[0], g = rgb[1], b = rgb[2];
    tris.push(
      ax, ay, az, anx, any, anz, r, g, b,
      bx, by, bz, bnx, bny, bnz, r, g, b,
      cx, cy, cz, cnx, cny, cnz, r, g, b
    );
  };

  const pushEdge = (ax, ay, az, bx, by, bz, rgb) => {
    const r = rgb[0], g = rgb[1], b = rgb[2];
    edges.push(ax, ay, az, r, g, b, bx, by, bz, r, g, b);
  };

  const pushFrustum = (px, py, pz, F, h0, h1, r0, r1, rgb, opts = {}) => {
    const dh = h1 - h0;
    if (dh <= 1e-5 || (r0 <= 1e-5 && r1 <= 1e-5)) return;
    const segs = opts.segs || 24;
    const cap0 = opts.cap0 !== false && r0 > 1e-4;
    const cap1 = opts.cap1 !== false && r1 > 1e-4;
    const edge0 = opts.edge0 !== false && r0 > 1e-4;
    const edge1 = opts.edge1 !== false && r1 > 1e-4;
    const edgeRgb = opts.edgeRgb || [0.10, 0.14, 0.22];

    const c0x = px + h0 * F.ax, c0y = py + h0 * F.ay, c0z = pz + h0 * F.az;
    const c1x = px + h1 * F.ax, c1y = py + h1 * F.ay, c1z = pz + h1 * F.az;

    // Outward slant normal components for frustum wall (or custom spherical endpoints)
    const dr = r1 - r0;
    const slLen = Math.hypot(dh, dr) || 1;
    const nRad0 = opts.nRad0 != null ? opts.nRad0 : (dh / slLen);
    const nAx0 = opts.nAx0 != null ? opts.nAx0 : (-dr / slLen);
    const nRad1 = opts.nRad1 != null ? opts.nRad1 : (dh / slLen);
    const nAx1 = opts.nAx1 != null ? opts.nAx1 : (-dr / slLen);

    for (let i = 0; i < segs; i++) {
      const a0 = (i / segs) * Math.PI * 2;
      const a1 = ((i + 1) / segs) * Math.PI * 2;
      const ct0 = Math.cos(a0), st0 = Math.sin(a0);
      const ct1 = Math.cos(a1), st1 = Math.sin(a1);

      const d0x = F.ux * ct0 + F.vx * st0;
      const d0y = F.uy * ct0 + F.vy * st0;
      const d0z = F.uz * ct0 + F.vz * st0;
      const d1x = F.ux * ct1 + F.vx * st1;
      const d1y = F.uy * ct1 + F.vy * st1;
      const d1z = F.uz * ct1 + F.vz * st1;

      const p00x = c0x + d0x * r0, p00y = c0y + d0y * r0, p00z = c0z + d0z * r0;
      const p10x = c0x + d1x * r0, p10y = c0y + d1y * r0, p10z = c0z + d1z * r0;
      const p01x = c1x + d0x * r1, p01y = c1y + d0y * r1, p01z = c1z + d0z * r1;
      const p11x = c1x + d1x * r1, p11y = c1y + d1y * r1, p11z = c1z + d1z * r1;

      const n00x = d0x * nRad0 + F.ax * nAx0;
      const n00y = d0y * nRad0 + F.ay * nAx0;
      const n00z = d0z * nRad0 + F.az * nAx0;
      const n10x = d1x * nRad0 + F.ax * nAx0;
      const n10y = d1y * nRad0 + F.ay * nAx0;
      const n10z = d1z * nRad0 + F.az * nAx0;
      const n01x = d0x * nRad1 + F.ax * nAx1;
      const n01y = d0y * nRad1 + F.ay * nAx1;
      const n01z = d0z * nRad1 + F.az * nAx1;
      const n11x = d1x * nRad1 + F.ax * nAx1;
      const n11y = d1y * nRad1 + F.ay * nAx1;
      const n11z = d1z * nRad1 + F.az * nAx1;

      // Side triangles (CCW outward in right-handed U, V, A)
      if (r0 > 1e-5) {
        pushTri(
          p00x, p00y, p00z, n00x, n00y, n00z,
          p10x, p10y, p10z, n10x, n10y, n10z,
          p11x, p11y, p11z, n11x, n11y, n11z,
          rgb
        );
      }
      if (r1 > 1e-5) {
        pushTri(
          p00x, p00y, p00z, n00x, n00y, n00z,
          p11x, p11y, p11z, n11x, n11y, n11z,
          p01x, p01y, p01z, n01x, n01y, n01z,
          rgb
        );
      }

      // Bottom cap (-A outward normal)
      if (cap0) {
        pushTri(
          c0x, c0y, c0z, -F.ax, -F.ay, -F.az,
          p10x, p10y, p10z, -F.ax, -F.ay, -F.az,
          p00x, p00y, p00z, -F.ax, -F.ay, -F.az,
          rgb
        );
      }
      // Top cap (+A outward normal)
      if (cap1) {
        pushTri(
          c1x, c1y, c1z, F.ax, F.ay, F.az,
          p01x, p01y, p01z, F.ax, F.ay, F.az,
          p11x, p11y, p11z, F.ax, F.ay, F.az,
          rgb
        );
      }

      if (edge0) pushEdge(p00x, p00y, p00z, p10x, p10y, p10z, edgeRgb);
      if (edge1) pushEdge(p01x, p01y, p01z, p11x, p11y, p11z, edgeRgb);
    }
  };

  const pushSphere = (cx, cy, cz, F, r, rgb, rings = 8, segs = 18) => {
    if (r <= 1e-4) return;
    for (let b = 0; b < rings; b++) {
      const phi0 = -Math.PI * 0.5 + (b / rings) * Math.PI;
      const phi1 = -Math.PI * 0.5 + ((b + 1) / rings) * Math.PI;
      const h0 = r * Math.sin(phi0);
      const h1 = r * Math.sin(phi1);
      const r0 = Math.max(0, r * Math.cos(phi0));
      const r1 = Math.max(0, r * Math.cos(phi1));
      pushFrustum(cx, cy, cz, F, h0, h1, r0, r1, rgb, {
        segs,
        cap0: false,
        cap1: false,
        edge0: false,
        edge1: false,
        nRad0: Math.cos(phi0),
        nAx0: Math.sin(phi0),
        nRad1: Math.cos(phi1),
        nAx1: Math.sin(phi1),
      });
    }
  };

  const pushHelicalFlutes = (px, py, pz, F, h0, h1, r0, r1, fluteCount, turns, edgeRgb) => {
    const dh = h1 - h0;
    if (dh <= 1e-3 || fluteCount <= 0) return;
    const steps = clamp(Math.round(Math.max(10, Math.abs(turns) * 18)), 8, 28);
    const epsR = 1.015;
    for (let f = 0; f < fluteCount; f++) {
      const baseAng = (f / fluteCount) * Math.PI * 2 + 0.35;
      let prevX = 0, prevY = 0, prevZ = 0;
      for (let s = 0; s <= steps; s++) {
        const t = s / steps;
        const h = h0 + dh * t;
        const r = (r0 + (r1 - r0) * t) * epsR;
        const ang = baseAng + t * turns * Math.PI * 2;
        const ct = Math.cos(ang), st = Math.sin(ang);
        const wx = px + h * F.ax + (F.ux * ct + F.vx * st) * r;
        const wy = py + h * F.ay + (F.uy * ct + F.vy * st) * r;
        const wz = pz + h * F.az + (F.uz * ct + F.vz * st) * r;
        if (s > 0) pushEdge(prevX, prevY, prevZ, wx, wy, wz, edgeRgb);
        prevX = wx; prevY = wy; prevZ = wz;
      }
    }
  };

  const pushThreadRings = (px, py, pz, F, h0, h1, r0, r1, nRings, edgeRgb) => {
    const segs = 18;
    const epsR = 1.018;
    for (let k = 0; k < nRings; k++) {
      const t = nRings > 1 ? k / (nRings - 1) : 0.5;
      const h = h0 + (h1 - h0) * t;
      const r = (r0 + (r1 - r0) * t) * epsR;
      const cx = px + h * F.ax, cy = py + h * F.ay, cz = pz + h * F.az;
      for (let i = 0; i < segs; i++) {
        const a0 = (i / segs) * Math.PI * 2;
        const a1 = ((i + 1) / segs) * Math.PI * 2;
        const p0x = cx + (F.ux * Math.cos(a0) + F.vx * Math.sin(a0)) * r;
        const p0y = cy + (F.uy * Math.cos(a0) + F.vy * Math.sin(a0)) * r;
        const p0z = cz + (F.uz * Math.cos(a0) + F.vz * Math.sin(a0)) * r;
        const p1x = cx + (F.ux * Math.cos(a1) + F.vx * Math.sin(a1)) * r;
        const p1y = cy + (F.uy * Math.cos(a1) + F.vy * Math.sin(a1)) * r;
        const p1z = cz + (F.uz * Math.cos(a1) + F.vz * Math.sin(a1)) * r;
        pushEdge(p0x, p0y, p0z, p1x, p1y, p1z, edgeRgb);
      }
    }
  };

  // Closed 3D extruded prism from convex 2D polygon in local (S, R) extruded [-halfT, +halfT] along T
  const pushExtrudedPrism = (origin, S, R, T, poly2d, halfT, rgb, edgeRgb) => {
    const n = poly2d.length;
    if (n < 3 || halfT <= 1e-5) return;

    // Normalize polygon winding so (S x R) dot T determines exact outward CCW
    let area = 0;
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      area += poly2d[i][0] * poly2d[j][1] - poly2d[j][0] * poly2d[i][1];
    }
    const cxSR = S[1] * R[2] - S[2] * R[1];
    const cySR = S[2] * R[0] - S[0] * R[2];
    const czSR = S[0] * R[1] - S[1] * R[0];
    const handed = cxSR * T[0] + cySR * T[1] + czSR * T[2];
    const flip = (area < 0) !== (handed < 0);
    const pts = flip ? poly2d.slice().reverse() : poly2d;

    const front = new Array(n); // -halfT * T
    const back = new Array(n);  // +halfT * T
    for (let i = 0; i < n; i++) {
      const s = pts[i][0], r = pts[i][1];
      const bx = origin[0] + s * S[0] + r * R[0];
      const by = origin[1] + s * S[1] + r * R[1];
      const bz = origin[2] + s * S[2] + r * R[2];
      front[i] = [bx - halfT * T[0], by - halfT * T[1], bz - halfT * T[2]];
      back[i] = [bx + halfT * T[0], by + halfT * T[1], bz + halfT * T[2]];
    }

    // Helper ensuring triangle winding matches intended outward normal
    const pushOrientedTri = (a, b, c, nx, ny, nz) => {
      const ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
      const vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
      const crx = uy * vz - uz * vy;
      const cry = uz * vx - ux * vz;
      const crz = ux * vy - uy * vx;
      if (crx * nx + cry * ny + crz * nz >= 0) {
        pushTri(a[0], a[1], a[2], nx, ny, nz, b[0], b[1], b[2], nx, ny, nz, c[0], c[1], c[2], nx, ny, nz, rgb);
      } else {
        pushTri(a[0], a[1], a[2], nx, ny, nz, c[0], c[1], c[2], nx, ny, nz, b[0], b[1], b[2], nx, ny, nz, rgb);
      }
    };

    // Front cap (-T) & Back cap (+T)
    for (let i = 1; i < n - 1; i++) {
      pushOrientedTri(front[0], front[i], front[i + 1], -T[0], -T[1], -T[2]);
      pushOrientedTri(back[0], back[i], back[i + 1], T[0], T[1], T[2]);
    }

    // Compute centroid to guarantee outward side normals
    let midX = 0, midY = 0, midZ = 0;
    for (let i = 0; i < n; i++) {
      midX += (front[i][0] + back[i][0]) * 0.5;
      midY += (front[i][1] + back[i][1]) * 0.5;
      midZ += (front[i][2] + back[i][2]) * 0.5;
    }
    midX /= n; midY /= n; midZ /= n;

    // Side quads + crisp perimeter edges
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      const f0 = front[i], f1 = front[j], b1 = back[j], b0 = back[i];
      const ex = f1[0] - f0[0], ey = f1[1] - f0[1], ez = f1[2] - f0[2];
      let nx = ey * T[2] - ez * T[1];
      let ny = ez * T[0] - ex * T[2];
      let nz = ex * T[1] - ey * T[0];
      const nl = Math.hypot(nx, ny, nz) || 1;
      nx /= nl; ny /= nl; nz /= nl;
      const fx = (f0[0] + f1[0] + b0[0] + b1[0]) * 0.25 - midX;
      const fy = (f0[1] + f1[1] + b0[1] + b1[1]) * 0.25 - midY;
      const fz = (f0[2] + f1[2] + b0[2] + b1[2]) * 0.25 - midZ;
      if (nx * fx + ny * fy + nz * fz < 0) { nx = -nx; ny = -ny; nz = -nz; }

      pushOrientedTri(f0, f1, b1, nx, ny, nz);
      pushOrientedTri(f0, b1, b0, nx, ny, nz);

      if (edgeRgb) {
        pushEdge(f0[0], f0[1], f0[2], f1[0], f1[1], f1[2], edgeRgb);
        pushEdge(b0[0], b0[1], b0[2], b1[0], b1[1], b1[2], edgeRgb);
        pushEdge(f0[0], f0[1], f0[2], b0[0], b0[1], b0[2], edgeRgb);
      }
    }
  };

  return {
    pushTri,
    pushEdge,
    pushFrustum,
    pushSphere,
    pushHelicalFlutes,
    pushThreadRings,
    pushExtrudedPrism,
    finish() {
      const triData = new Float32Array(tris);
      const edgeData = new Float32Array(edges);
      return {
        triData,
        triCount: Math.floor(triData.length / 9),
        edgeData,
        edgeCount: Math.floor(edgeData.length / 6),
      };
    },
  };
}

/**
 * Build a true 3D WebGL solid + crisp edge mesh for any milling / drilling / probing tool
 * (3-Axis Mill, 5-Axis Mill, and INTEGREX Mill-Turn) so the hardware WebGL Z-buffer
 * pixel-accurately occludes the tool behind 3D workpieces, pockets, vises, and fixtures.
 */
export function buildMillingToolWebGLMesh(tipPos, axis, tInfo, activeSeg, opts = {}) {
  const [px, py, pz] = tipPos;
  const isDark = opts.isDark !== false;
  const showSpindleNose = Boolean(opts.showSpindleNose);
  const isIntegrex = Boolean(opts.isIntegrex);
  const isCollision = Boolean(activeSeg?.collision);
  const rawType = tInfo?.tool_type || 'flat_end_mill';

  if (isIntegrex && isTurningToolType(rawType)) {
    const isSub = Boolean(activeSeg?.work_plane && /sub/i.test(activeSeg.work_plane));
    return buildLatheToolWebGLMesh(tipPos, tInfo, activeSeg, {
      isDark,
      spindleDir: isSub ? [-1, 0, 0] : [1, 0, 0],
      radialDir: [0, 0, 1],
      tangentialDir: [0, 1, 0],
      toolAxis: axis,
      showSpindleNose,
    });
  }

  const F = buildOrthonormalFrame(axis[0], axis[1], axis[2]);
  const kind = normalizeMillKind(rawType, activeSeg?.kind);
  const B = _createGlToolBuilder();

  const EDGE_DARK = isDark ? [0.06, 0.09, 0.16] : [0.08, 0.12, 0.20];
  const EDGE_GOLD = [0.46, 0.22, 0.05];
  const EDGE_HOLDER = isDark ? [0.46, 0.54, 0.66] : [0.10, 0.14, 0.22];
  const EDGE_SPINDLE = isIntegrex ? [0.96, 0.56, 0.24] : (isDark ? [0.22, 0.72, 0.94] : [0.10, 0.14, 0.22]);

  const COL_GOLD = isCollision ? [0.95, 0.24, 0.24] : [0.96, 0.66, 0.14];
  const COL_HSS = isCollision ? [0.95, 0.24, 0.24] : [0.80, 0.85, 0.91];
  const COL_STEEL = [0.60, 0.67, 0.75];
  const COL_COLLET = [0.33, 0.31, 0.84];
  const COL_GUNMETAL = [0.20, 0.26, 0.35];
  const COL_GROOVE = [0.11, 0.16, 0.24];
  const COL_SPINDLE = [0.16, 0.22, 0.32];

  if (kind === 'touch_probe') {
    const tipDia = clamp(tInfo?.dia_mm || 6, 3, 10);
    const ballR = Math.max(tipDia * 0.5, 1.5);
    const stylusR = Math.max(ballR * 0.34, 0.6);
    const bodyR = Math.max(ballR * 2.8, 12);
    const stylusLen = clamp((tInfo?.reach_mm || 54) * 0.58, 22, 42);
    const bodyLen = 28;
    const shankLen = 18;

    B.pushSphere(
      px + ballR * 0.1 * F.ax,
      py + ballR * 0.1 * F.ay,
      pz + ballR * 0.1 * F.az,
      F, ballR,
      isCollision ? [0.96, 0.22, 0.22] : [0.90, 0.16, 0.34],
      8, 18
    );
    B.pushFrustum(px, py, pz, F, ballR * 0.75, stylusLen, stylusR, stylusR * 1.15, [0.86, 0.90, 0.94], { segs: 16, edgeRgb: EDGE_DARK });
    B.pushFrustum(px, py, pz, F, stylusLen, stylusLen + 4.5, stylusR * 2.2, bodyR * 0.52, COL_STEEL, { segs: 20, edgeRgb: EDGE_DARK });
    B.pushFrustum(px, py, pz, F, stylusLen + 4.5, stylusLen + 9.5, bodyR * 0.94, bodyR, COL_GUNMETAL, { segs: 24, edgeRgb: EDGE_HOLDER });
    B.pushFrustum(px, py, pz, F, stylusLen + 9.5, stylusLen + 14.0, bodyR * 1.03, bodyR * 1.03, [0.86, 0.42, 0.94], { segs: 24, edgeRgb: [0.54, 0.12, 0.58] });
    B.pushFrustum(px, py, pz, F, stylusLen + 14.0, stylusLen + bodyLen, bodyR, bodyR * 0.96, COL_GUNMETAL, { segs: 24, edgeRgb: EDGE_HOLDER });
    B.pushFrustum(px, py, pz, F, stylusLen + bodyLen, stylusLen + bodyLen + shankLen, bodyR * 0.72, bodyR * 0.82, COL_STEEL, { segs: 22, edgeRgb: EDGE_DARK });
    return B.finish();
  }

  // True physical dimensions so cutters physically fit inside pockets & holes without wall clipping
  const rawDia = Math.max(0.9, tInfo?.dia_mm || (kind === 'face_mill' ? 50 : kind === 'u_drill' ? 20 : 10));
  const fluteR = rawDia * 0.5;
  const rawShankDia = tInfo?.shank_dia_mm || (
    kind === 'face_mill'
      ? Math.min(rawDia * 0.55, 32)
      : kind === 'u_drill'
        ? (rawDia <= 16 ? 20 : rawDia <= 25 ? 25 : Math.max(32, rawDia))
        : kind === 't_slot_cutter'
          ? Math.max(tInfo?.neck_dia_mm || rawDia * 0.52, Math.min(rawDia * 0.65, 16))
          : rawDia
  );
  const shankR = kind === 'center_drill'
    ? Math.max((tInfo?.shank_dia_mm || Math.max(rawDia * 2.4, rawDia + 3.0)) * 0.5, fluteR * 1.85)
    : kind === 'face_mill'
      ? Math.max(rawShankDia * 0.5, fluteR * 0.44)
      : kind === 't_slot_cutter'
        ? Math.max(rawShankDia * 0.5, fluteR * 0.42)
        : Math.max(rawShankDia * 0.5, fluteR * 0.82);
  const rawHolderDia = tInfo?.holder_dia_mm || Math.max(30, rawDia * (kind === 'face_mill' ? 0.92 : 2.4));
  const holderR = Math.max(rawHolderDia * 0.5, shankR * 1.42);

  const defaultFluteLen = kind === 'face_mill'
    ? clamp(rawDia * 0.44, 14, 34)
    : kind === 'u_drill'
      ? clamp(rawDia * 3.0, 24, 96)
      : kind === 't_slot_cutter'
        ? clamp(tInfo?.cut_width_mm || rawDia * 0.44, 3.0, 18)
        : kind === 'spot_drill' || kind === 'engraver'
          ? clamp(rawDia * 1.8, 10, 26)
          : kind === 'chamfer_mill'
            ? clamp(rawDia * 1.3, 8, 22)
            : clamp(rawDia * 2.6, 12, 38);
  const fluteLen = Math.max(
    kind === 'face_mill' ? 12 : kind === 't_slot_cutter' ? 3.0 : Math.max(fluteR * 1.35, 6),
    kind === 't_slot_cutter' ? (tInfo?.cut_width_mm || tInfo?.flute_len_mm || defaultFluteLen) : (tInfo?.flute_len_mm || defaultFluteLen)
  );
  const reach = Math.max(
    fluteLen + (kind === 't_slot_cutter' ? 12 : kind === 'u_drill' ? 14 : 6),
    tInfo?.reach_mm || (fluteLen + (kind === 't_slot_cutter' ? 22 : kind === 'u_drill' ? 16 : 14))
  );
  const holderLen = clamp(tInfo?.holder_len_mm || 36, 22, 48);
  const flutes = tInfo?.flutes || (kind === 'face_mill' ? 5 : (kind === 'twist_drill' || kind === 'u_drill') ? 2 : kind === 'ball_end_mill' ? 2 : 4);

  let shankStart = fluteLen;
  let holderTopH = reach + holderLen;

  if (kind === 'face_mill') {
    const headH = clamp(tInfo?.flute_len_mm || clamp(rawDia * 0.42, 14, 30), 12, Math.max(14, reach - 6));
    const leadH = Math.min(3.0, headH * 0.16);
    const leadR = fluteR * 0.92;
    B.pushFrustum(px, py, pz, F, 0, leadH, leadR, fluteR, COL_GUNMETAL, { segs: 28, cap1: false, edgeRgb: EDGE_HOLDER });
    B.pushFrustum(px, py, pz, F, leadH, headH, fluteR, fluteR, COL_GUNMETAL, { segs: 28, cap0: false, edge0: false, edgeRgb: EDGE_HOLDER });

    // 3D gold carbide inserts seated around lower periphery
    const nIns = clamp(flutes || 5, 3, 8);
    const insH = Math.min(headH * 0.48, Math.max(5.0, fluteR * 0.32));
    const insHalfW = clamp(fluteR * 0.14, 1.4, 3.8);
    const insThick = clamp(fluteR * 0.08, 0.9, 2.2);
    for (let k = 0; k < nIns; k++) {
      const ang = (k / nIns) * Math.PI * 2 + 0.3;
      const ct = Math.cos(ang), st = Math.sin(ang);
      const radDir = [F.ux * ct + F.vx * st, F.uy * ct + F.vy * st, F.uz * ct + F.vz * st];
      const tanDir = [-F.ux * st + F.vx * ct, -F.uy * st + F.vy * ct, -F.uz * st + F.vz * ct];
      const axDir = [F.ax, F.ay, F.az];
      const insOrigin = [
        px + radDir[0] * (fluteR * 0.96),
        py + radDir[1] * (fluteR * 0.96),
        pz + radDir[2] * (fluteR * 0.96),
      ];
      B.pushExtrudedPrism(
        insOrigin,
        axDir,
        radDir,
        tanDir,
        [[0.2, -insThick], [insH, -insThick], [insH, insThick * 0.7], [0.2, insThick * 0.7]],
        insHalfW,
        COL_GOLD,
        EDGE_GOLD
      );
    }

    const arborTop = Math.max(headH + 8, reach);
    B.pushFrustum(px, py, pz, F, headH, arborTop, shankR, shankR * 1.06, COL_STEEL, { segs: 22, edgeRgb: EDGE_DARK });
    const hBase = arborTop;
    holderTopH = hBase + holderLen;
    B.pushFrustum(px, py, pz, F, hBase, hBase + 6, Math.max(shankR * 1.12, holderR * 0.72), holderR, COL_COLLET, { segs: 24, edgeRgb: EDGE_DARK });
    B.pushFrustum(px, py, pz, F, hBase + 6, holderTopH, holderR, holderR * 1.04, COL_GUNMETAL, { segs: 24, edgeRgb: EDGE_HOLDER });
  } else if (kind === 'u_drill') {
    // Dedicated Indexable U-Drill 3D solid:
    //  - Flat 180° cutting nose at h = 0 (two stepped gold carbide indexable inserts)
    //  - Nitrided alloy-steel coolant-fluted cylindrical body (0.96*R for realistic chip clearance behind outer insert + 0.25mm axial relief)
    //  - Distinct wider flanged steel collar between fluted body and Weldon shank
    const COL_UDRILL_BODY = isCollision ? [0.95, 0.24, 0.24] : [0.46, 0.53, 0.62];
    const bodyR = fluteR * 0.96;
    const insH = clamp(fluteR * 0.62, 3.2, 8.5);
    const insHalfT = clamp(fluteR * 0.16, 1.0, 2.8);
    const bodyReliefH = Math.min(0.25, insH * 0.08);

    // Align outer peripheral insert along opts.radialDir (e.g. lathe +R bore wall) when provided
    let insUx = F.ux, insUy = F.uy, insUz = F.uz;
    let insVx = F.vx, insVy = F.vy, insVz = F.vz;
    if (Array.isArray(opts.radialDir)) {
      const rDotA = opts.radialDir[0] * F.ax + opts.radialDir[1] * F.ay + opts.radialDir[2] * F.az;
      const rx = opts.radialDir[0] - rDotA * F.ax;
      const ry = opts.radialDir[1] - rDotA * F.ay;
      const rz = opts.radialDir[2] - rDotA * F.az;
      const rl = Math.hypot(rx, ry, rz);
      if (rl > 1e-4) {
        insUx = rx / rl; insUy = ry / rl; insUz = rz / rl;
        insVx = F.ay * insUz - F.az * insUy;
        insVy = F.az * insUx - F.ax * insUz;
        insVz = F.ax * insUy - F.ay * insUx;
      }
    }

    // Fluted alloy-steel cylindrical body with flat bottom face right behind inserts
    B.pushFrustum(px, py, pz, F, bodyReliefH, fluteLen, bodyR, bodyR, COL_UDRILL_BODY, {
      segs: 26,
      cap0: true,
      cap1: false,
      edgeRgb: EDGE_DARK,
    });
    const turns = clamp(fluteLen / Math.max(fluteR * 12, 18), 0.14, 0.48);
    B.pushHelicalFlutes(px, py, pz, F, insH * 0.75, fluteLen, bodyR, bodyR, 2, turns, EDGE_DARK);

    // Insert 1: Central / inner gold carbide indexable insert (spans centerline r=0 out to 0.58R on -insU side, flush at h=0)
    B.pushExtrudedPrism(
      [px, py, pz],
      [F.ax, F.ay, F.az],
      [-insUx, -insUy, -insUz],
      [-insVx, -insVy, -insVz],
      [
        [0, -fluteR * 0.12],
        [insH * 0.92, -fluteR * 0.12],
        [insH * 0.92, fluteR * 0.58],
        [0, fluteR * 0.58],
      ],
      insHalfT,
      COL_GOLD,
      EDGE_GOLD
    );

    // Insert 2: Outer / peripheral gold carbide indexable insert (180° opposed on +insU side, 0.42R..1.00R exact OD, flush at h=0)
    B.pushExtrudedPrism(
      [px, py, pz],
      [F.ax, F.ay, F.az],
      [insUx, insUy, insUz],
      [insVx, insVy, insVz],
      [
        [0, fluteR * 0.42],
        [insH, fluteR * 0.42],
        [insH, fluteR],
        [0, fluteR],
      ],
      insHalfT,
      COL_GOLD,
      EDGE_GOLD
    );

    // Distinct wider flanged steel shank collar above fluted body
    const flangeR = Math.max(fluteR * 1.28, shankR * 1.18);
    const flangeH = clamp(fluteR * 0.72, 4.5, 11.0);
    const chamfH = Math.min(2.0, flangeH * 0.28);
    B.pushFrustum(px, py, pz, F, fluteLen, fluteLen + chamfH, bodyR, flangeR, COL_STEEL, {
      segs: 26,
      cap0: false,
      cap1: false,
      edgeRgb: EDGE_DARK,
    });
    B.pushFrustum(px, py, pz, F, fluteLen + chamfH, fluteLen + flangeH, flangeR, flangeR, COL_STEEL, {
      segs: 26,
      cap0: false,
      edge0: false,
      edgeRgb: EDGE_DARK,
    });
    shankStart = fluteLen + flangeH;
  } else if (kind === 'twist_drill') {
    const ang = clamp(tInfo?.angle_deg || 118, 60, 165);
    const coneH = clamp(fluteR / Math.tan((ang * 0.5) * Math.PI / 180), fluteR * 0.25, fluteLen * 0.45);
    B.pushFrustum(px, py, pz, F, 0, coneH, 0, fluteR, COL_HSS, { segs: 22, cap0: false, cap1: false, edge0: false, edgeRgb: EDGE_DARK });
    B.pushFrustum(px, py, pz, F, coneH, fluteLen, fluteR, fluteR, COL_HSS, { segs: 22, cap0: false, edge0: false, edgeRgb: EDGE_DARK });
    const turns = clamp((fluteLen - coneH) / Math.max(fluteR * 4.4, 6), 0.7, 3.2);
    B.pushHelicalFlutes(px, py, pz, F, coneH, fluteLen, fluteR, fluteR, 2, turns, EDGE_DARK);
  } else if (kind === 'center_drill') {
    const pilotR = fluteR;
    const pilotConeH = clamp(pilotR / Math.tan(59 * Math.PI / 180), 0.6, pilotR * 0.8);
    const pilotLen = Math.max(pilotConeH + pilotR * 1.15, rawDia * 1.0);
    const ang = clamp(tInfo?.angle_deg || 60, 45, 120);
    const flareH = clamp((shankR - pilotR) / Math.tan((ang * 0.5) * Math.PI / 180), pilotR * 0.8, 12);
    const bodyTop = Math.max(pilotLen + flareH + 8, fluteLen);
    B.pushFrustum(px, py, pz, F, 0, pilotConeH, 0, pilotR, COL_HSS, { segs: 18, cap0: false, cap1: false, edge0: false, edgeRgb: EDGE_DARK });
    B.pushFrustum(px, py, pz, F, pilotConeH, pilotLen, pilotR, pilotR, COL_HSS, { segs: 18, cap0: false, edge0: false, edgeRgb: EDGE_DARK });
    B.pushFrustum(px, py, pz, F, pilotLen, pilotLen + flareH, pilotR, shankR, COL_GOLD, { segs: 20, cap0: false, edgeRgb: EDGE_GOLD });
    B.pushFrustum(px, py, pz, F, pilotLen + flareH, bodyTop, shankR, shankR, COL_STEEL, { segs: 20, cap0: false, edge0: false, edgeRgb: EDGE_DARK });
    shankStart = bodyTop;
  } else if (kind === 'spot_drill' || kind === 'chamfer_mill' || kind === 'engraver') {
    const defaultAng = kind === 'engraver' ? 60 : 90;
    const ang = clamp(tInfo?.angle_deg || defaultAng, 20, 150);
    const tipR = kind === 'chamfer_mill'
      ? clamp(tInfo?.corner_rad_mm || 0, 0, fluteR * 0.55)
      : kind === 'engraver'
        ? clamp(tInfo?.tip_dia_mm ? tInfo.tip_dia_mm * 0.5 : 0.1, 0, fluteR * 0.25)
        : 0;
    const coneH = clamp((fluteR - tipR) / Math.tan((ang * 0.5) * Math.PI / 180), fluteR * 0.45, fluteLen * 0.85);
    const fCount = (kind === 'spot_drill' || kind === 'engraver') ? 2 : clamp(flutes || 4, 2, 4);
    B.pushFrustum(px, py, pz, F, 0, coneH, tipR, fluteR, COL_GOLD, { segs: 22, cap0: tipR > 1e-4, cap1: fluteLen <= coneH + 0.5, edgeRgb: EDGE_GOLD });
    B.pushHelicalFlutes(px, py, pz, F, 0, coneH, tipR, fluteR, fCount, 0.06, EDGE_GOLD);
    if (fluteLen > coneH + 0.5) {
      B.pushFrustum(px, py, pz, F, coneH, fluteLen, fluteR, fluteR, COL_GOLD, { segs: 22, cap0: false, edge0: false, edgeRgb: EDGE_GOLD });
      B.pushHelicalFlutes(px, py, pz, F, coneH, fluteLen, fluteR, fluteR, fCount, 0.25, EDGE_GOLD);
    }
  } else if (kind === 't_slot_cutter') {
    // T-Slot / Keyseat Cutter: wide toothed carbide disc + slim steel neck + shoulder + shank
    const headH = clamp(
      tInfo?.cut_width_mm || tInfo?.flute_len_mm || rawDia * 0.44,
      3.0,
      Math.max(4.0, Math.min(reach * 0.52, rawDia * 0.85))
    );
    const neckR = clamp(
      tInfo?.neck_dia_mm ? tInfo.neck_dia_mm * 0.5 : fluteR * 0.52,
      fluteR * 0.24,
      fluteR * 0.78
    );
    const toothCount = clamp(flutes || 6, 4, 10);
    const bevelH = Math.min(0.65, headH * 0.14);
    const discR0 = fluteR * 0.96;
    B.pushFrustum(px, py, pz, F, 0, bevelH, discR0, fluteR, COL_GOLD, { segs: 26, cap1: false, edgeRgb: EDGE_GOLD });
    B.pushFrustum(px, py, pz, F, bevelH, headH, fluteR, fluteR, COL_GOLD, { segs: 26, cap0: false, edge0: false, edgeRgb: EDGE_GOLD });
    B.pushHelicalFlutes(px, py, pz, F, 0.15, headH - 0.15, fluteR, fluteR, toothCount, 0.08, EDGE_GOLD);
    const neckTop = Math.max(headH + 4.0, reach * 0.78);
    B.pushFrustum(px, py, pz, F, headH, neckTop, neckR, neckR, COL_STEEL, { segs: 20, edgeRgb: EDGE_DARK });
    if (shankR > neckR + 0.25 && reach > neckTop + 1.0) {
      const shoulderTop = Math.min(reach, neckTop + Math.max(2.0, (shankR - neckR) * 1.4));
      B.pushFrustum(px, py, pz, F, neckTop, shoulderTop, neckR, shankR, COL_STEEL, { segs: 20, edgeRgb: EDGE_DARK });
      shankStart = shoulderTop;
    } else {
      shankStart = neckTop;
    }
  } else if (kind === 'ball_end_mill') {
    const ballH = Math.min(fluteR, fluteLen * 0.6);
    const bands = 6;
    for (let b = 0; b < bands; b++) {
      const a0 = (b / bands) * (Math.PI * 0.5);
      const a1 = ((b + 1) / bands) * (Math.PI * 0.5);
      B.pushFrustum(
        px, py, pz, F,
        ballH * (1 - Math.cos(a0)),
        ballH * (1 - Math.cos(a1)),
        fluteR * Math.sin(a0),
        fluteR * Math.sin(a1),
        COL_GOLD,
        {
          segs: 22,
          cap0: false,
          cap1: false,
          edge0: false,
          edge1: b === bands - 1,
          edgeRgb: EDGE_GOLD,
          nRad0: Math.sin(a0), nAx0: -Math.cos(a0),
          nRad1: Math.sin(a1), nAx1: -Math.cos(a1),
        }
      );
    }
    if (fluteLen > ballH + 0.5) {
      B.pushFrustum(px, py, pz, F, ballH, fluteLen, fluteR, fluteR, COL_GOLD, { segs: 22, cap0: false, edge0: false, edgeRgb: EDGE_GOLD });
      const turns = clamp((fluteLen - ballH) / Math.max(fluteR * 5.0, 8), 0.45, 2.2);
      B.pushHelicalFlutes(px, py, pz, F, ballH, fluteLen, fluteR, fluteR, clamp(flutes || 2, 2, 4), turns, EDGE_GOLD);
    }
  } else if (kind === 'bull_nose_end_mill') {
    const cr = clamp(tInfo?.corner_rad_mm || rawDia * 0.16, fluteR * 0.14, fluteR * 0.68);
    const flatR = fluteR - cr;
    const bands = 4;
    for (let b = 0; b < bands; b++) {
      const a0 = (b / bands) * (Math.PI * 0.5);
      const a1 = ((b + 1) / bands) * (Math.PI * 0.5);
      B.pushFrustum(
        px, py, pz, F,
        cr * (1 - Math.cos(a0)),
        cr * (1 - Math.cos(a1)),
        flatR + cr * Math.sin(a0),
        flatR + cr * Math.sin(a1),
        COL_GOLD,
        {
          segs: 22,
          cap0: b === 0 && flatR > 1e-4,
          cap1: false,
          edge0: b === 0,
          edge1: b === bands - 1,
          edgeRgb: EDGE_GOLD,
          nRad0: Math.sin(a0), nAx0: -Math.cos(a0),
          nRad1: Math.sin(a1), nAx1: -Math.cos(a1),
        }
      );
    }
    if (fluteLen > cr + 0.5) {
      B.pushFrustum(px, py, pz, F, cr, fluteLen, fluteR, fluteR, COL_GOLD, { segs: 22, cap0: false, edge0: false, edgeRgb: EDGE_GOLD });
      const turns = clamp((fluteLen - cr) / Math.max(fluteR * 4.8, 8), 0.45, 2.2);
      B.pushHelicalFlutes(px, py, pz, F, cr, fluteLen, fluteR, fluteR, clamp(flutes || 4, 2, 5), turns, EDGE_GOLD);
    }
  } else if (kind === 'tap') {
    const leadH = clamp(fluteR * 1.1, 2.0, fluteLen * 0.3);
    B.pushFrustum(px, py, pz, F, 0, leadH, fluteR * 0.68, fluteR, COL_HSS, { segs: 20, cap1: false, edgeRgb: EDGE_DARK });
    B.pushFrustum(px, py, pz, F, leadH, fluteLen, fluteR, fluteR, COL_HSS, { segs: 20, cap0: false, edge0: false, edgeRgb: EDGE_DARK });
    const nRings = clamp(Math.round((fluteLen - leadH) / Math.max(1.4, rawDia * 0.22)), 5, 13);
    B.pushThreadRings(px, py, pz, F, 0.3, leadH, fluteR * 0.72, fluteR, 3, EDGE_DARK);
    B.pushThreadRings(px, py, pz, F, leadH, fluteLen, fluteR, fluteR, nRings, EDGE_DARK);
  } else if (kind === 'thread_mill') {
    const headH = clamp(Math.min(fluteLen * 0.55, rawDia * 1.45), 4.5, 18);
    const neckR = fluteR * 0.6;
    B.pushFrustum(px, py, pz, F, 0, headH, fluteR, fluteR, COL_GOLD, { segs: 20, edgeRgb: EDGE_GOLD });
    B.pushThreadRings(px, py, pz, F, 0.5, headH - 0.4, fluteR, fluteR, clamp(Math.round(headH / 1.8), 4, 9), EDGE_GOLD);
    if (fluteLen > headH + 0.5) {
      B.pushFrustum(px, py, pz, F, headH, fluteLen, neckR, neckR, COL_STEEL, { segs: 18, edgeRgb: EDGE_DARK });
    }
  } else if (kind === 'reamer') {
    const leadH = Math.min(2.2, fluteR * 0.38);
    B.pushFrustum(px, py, pz, F, 0, leadH, fluteR * 0.85, fluteR, COL_HSS, { segs: 22, cap1: false, edgeRgb: EDGE_DARK });
    B.pushFrustum(px, py, pz, F, leadH, fluteLen, fluteR, fluteR, COL_HSS, { segs: 22, cap0: false, edge0: false, edgeRgb: EDGE_DARK });
    B.pushHelicalFlutes(px, py, pz, F, leadH, fluteLen, fluteR, fluteR, 5, 0.02, EDGE_DARK);
  } else if (kind === 'boring_bar') {
    const barR = Math.max(fluteR * 0.62, 1.5);
    const barLen = Math.max(fluteLen, 14);
    B.pushFrustum(px, py, pz, F, 1.5, barLen, barR, barR * 1.08, COL_STEEL, { segs: 20, edgeRgb: EDGE_DARK });
    // Protruding single-point carbide radial tip
    B.pushExtrudedPrism(
      [px, py, pz],
      [F.ax, F.ay, F.az],
      [F.ux, F.uy, F.uz],
      [F.vx, F.vy, F.vz],
      [[0, fluteR * 1.04], [4.5, barR * 0.8], [2.2, barR * 0.45]],
      Math.max(0.8, barR * 0.28),
      COL_GOLD,
      EDGE_GOLD
    );
  } else {
    // Default: flat_end_mill
    B.pushFrustum(px, py, pz, F, 0, fluteLen, fluteR, fluteR, COL_GOLD, { segs: 24, edgeRgb: EDGE_GOLD });
    const turns = clamp(fluteLen / Math.max(fluteR * 4.8, 8), 0.55, 2.4);
    B.pushHelicalFlutes(px, py, pz, F, 0, fluteLen, fluteR, fluteR, clamp(flutes || 4, 2, 5), turns, EDGE_GOLD);
  }

  // Shared Shank + ER Collet Nut + Stepped BT/CAT/HSK Tool Holder
  if (kind !== 'face_mill') {
    const effReach = Math.max(shankStart + 2, reach);
    if (effReach > shankStart + 0.5) {
      B.pushFrustum(px, py, pz, F, shankStart, effReach, shankR, shankR, COL_STEEL, { segs: 22, edgeRgb: EDGE_DARK });
    }
    const colletH = clamp(holderLen * 0.24, 6.5, 11);
    const colletEnd = effReach + colletH;
    B.pushFrustum(px, py, pz, F, effReach, colletEnd, Math.max(shankR * 1.24, holderR * 0.52), holderR * 0.86, COL_COLLET, { segs: 22, edgeRgb: EDGE_DARK });
    const vGroove0 = effReach + holderLen * 0.66;
    const vGroove1 = effReach + holderLen * 0.78;
    holderTopH = effReach + holderLen;
    B.pushFrustum(px, py, pz, F, colletEnd, vGroove0, holderR, holderR * 1.02, COL_GUNMETAL, { segs: 24, edgeRgb: EDGE_HOLDER });
    B.pushFrustum(px, py, pz, F, vGroove0, vGroove1, holderR * 0.88, holderR * 0.88, COL_GROOVE, { segs: 24, edgeRgb: EDGE_HOLDER });
    B.pushFrustum(px, py, pz, F, vGroove1, holderTopH, holderR * 1.06, holderR * 1.06, COL_GUNMETAL, { segs: 24, edgeRgb: EDGE_HOLDER });
  }

  // Optional Machine Spindle Nose / INTEGREX B-Axis Swivel Head housing above holder
  if (showSpindleNose) {
    const spH = isIntegrex ? 24 : 18;
    B.pushFrustum(px, py, pz, F, holderTopH, holderTopH + spH, holderR * 1.44, holderR * (isIntegrex ? 1.68 : 1.54), COL_SPINDLE, {
      segs: 26,
      edgeRgb: EDGE_SPINDLE,
    });
  }

  return B.finish();
}

/**
 * Build a true 3D WebGL solid + crisp edge mesh for a Lathe 3D Cutaway or INTEGREX turning tool
 * so the hardware WebGL Z-buffer pixel-accurately occludes the tool behind the turned part, bore wall, or chuck.
 */
export function buildLatheToolWebGLMesh(tipPos3D, tInfo, activeSeg, opts = {}) {
  const isDark = opts.isDark !== false;
  const S = opts.spindleDir || [1, 0, 0];
  const R = opts.radialDir || [0, 0, 1];
  const T = opts.tangentialDir || [0, 1, 0];
  const showSpindleNose = Boolean(opts.showSpindleNose);
  const isCollision = Boolean(activeSeg?.collision);
  const kind = normalizeLatheKind(tInfo?.tool_type);

  if (
    kind === 'twist_drill' ||
    kind === 'u_drill' ||
    kind === 'center_drill' ||
    kind === 'spot_drill' ||
    kind === 'tap' ||
    kind === 'reamer'
  ) {
    return buildMillingToolWebGLMesh(tipPos3D, S, tInfo, activeSeg, {
      isDark,
      showSpindleNose: false,
      isIntegrex: false,
      radialDir: R,
    });
  }

  const B = _createGlToolBuilder();
  const unitMm = 1.0;
  const COL_HOLDER = [0.22, 0.28, 0.37];
  const COL_STEEL = [0.62, 0.69, 0.78];
  const COL_GOLD = isCollision ? [0.95, 0.24, 0.24] : [0.96, 0.68, 0.15];
  const EDGE_HOLDER = isDark ? [0.48, 0.56, 0.68] : [0.10, 0.14, 0.22];
  const EDGE_GOLD = [0.46, 0.22, 0.05];

  const pushBHeadCollar = (hStart, rad) => {
    if (!showSpindleNose) return;
    const Fhead = buildOrthonormalFrame(R[0], R[1], R[2]);
    B.pushFrustum(tipPos3D[0], tipPos3D[1], tipPos3D[2], Fhead, hStart, hStart + 20, rad * 1.25, rad * 1.48, [0.16, 0.22, 0.32], {
      segs: 24,
      edgeRgb: [0.96, 0.56, 0.24],
    });
  };

  if (kind === 'id_bore' || kind === 'id_groove' || kind === 'id_thread') {
    const barR = clamp(3.4 * unitMm, 2.4, 5.8);
    const barLen = clamp(tInfo?.reach_mm || 44, 28, 64);
    const dropR = barR + 1.8 * unitMm;
    const barOrigin = [
      tipPos3D[0] + 1.5 * unitMm * S[0] - dropR * R[0],
      tipPos3D[1] + 1.5 * unitMm * S[1] - dropR * R[1],
      tipPos3D[2] + 1.5 * unitMm * S[2] - dropR * R[2],
    ];
    const F = buildOrthonormalFrame(S[0], S[1], S[2]);
    B.pushFrustum(barOrigin[0], barOrigin[1], barOrigin[2], F, 0, barLen, barR, barR, COL_STEEL, { segs: 20, edgeRgb: EDGE_HOLDER });
    B.pushFrustum(barOrigin[0], barOrigin[1], barOrigin[2], F, barLen, barLen + 14, barR * 1.45, barR * 1.5, COL_HOLDER, { segs: 20, edgeRgb: EDGE_HOLDER });

    const halfT = clamp(1.4 * unitMm, 1.1, 2.6);
    if (kind === 'id_groove') {
      const w = Math.max(tInfo?.width_mm || 3.0, 2.2);
      const h = dropR + barR * 0.4;
      B.pushExtrudedPrism(tipPos3D, S, R, T, [[0, 0], [w, 0], [w + 0.6, -h], [-0.2, -h]], halfT, COL_GOLD, EDGE_GOLD);
    } else if (kind === 'id_thread') {
      const ang = clamp(tInfo?.angle_deg || 60, 29, 75);
      const h = dropR + barR * 0.35;
      const hb = h * Math.tan((ang * 0.5) * Math.PI / 180);
      B.pushExtrudedPrism(tipPos3D, S, R, T, [[0, 0], [hb, -h], [-hb, -h]], halfT, COL_GOLD, EDGE_GOLD);
    } else {
      const h = dropR + barR * 0.4;
      B.pushExtrudedPrism(tipPos3D, S, R, T, [[0, 0], [6.5, -1.8], [5.0, -h], [0.4, -h * 0.72]], halfT, COL_GOLD, EDGE_GOLD);
    }
  } else if (kind === 'od_groove' || kind === 'part_off') {
    const isPartOff = kind === 'part_off';
    const w = Math.max(tInfo?.width_mm || 3.0, 2.2);
    const tipH = clamp(Math.max(4.5, w * 1.5), 4.5, 9.5);
    const bladeH = isPartOff ? 26 : 14;
    const blkH = 18;
    const bladeT = clamp(w * 0.42, 1.3, 3.2);
    const blkT = clamp(Math.max(bladeT * 2.2, 4.5), 4.2, 8.5);

    B.pushExtrudedPrism(tipPos3D, S, R, T, [
      [-1.5, tipH + bladeH - 2], [w + 8, tipH + bladeH - 2], [w + 8, tipH + bladeH + blkH], [-1.5, tipH + bladeH + blkH],
    ], blkT, COL_HOLDER, EDGE_HOLDER);
    B.pushExtrudedPrism(tipPos3D, S, R, T, [
      [0.2, tipH - 0.5], [w - 0.2, tipH - 0.5], [w - 0.2, tipH + bladeH], [0.2, tipH + bladeH],
    ], bladeT, COL_HOLDER, EDGE_HOLDER);
    B.pushExtrudedPrism(tipPos3D, S, R, T, [
      [0, 0], [w, 0], [w - 0.2, tipH], [0.2, tipH],
    ], bladeT * 1.08, COL_GOLD, EDGE_GOLD);
    pushBHeadCollar(tipH + bladeH + blkH, Math.max(blkT * 1.35, 9));
  } else if (kind === 'od_thread') {
    const ang = clamp(tInfo?.angle_deg || 60, 29, 75);
    const insH = 7.5;
    const hb = insH * Math.tan((ang * 0.5) * Math.PI / 180);
    const insT = 1.8;
    const shT = 4.8;
    const shH = 26;
    B.pushExtrudedPrism(tipPos3D, S, R, T, [
      [-hb - 0.6, insH - 1.2], [hb + 2.4, insH - 1.2], [hb + 2.4, insH + shH], [-hb - 0.6, insH + shH],
    ], shT, COL_HOLDER, EDGE_HOLDER);
    B.pushExtrudedPrism(tipPos3D, S, R, T, [[0, 0], [-hb, insH], [hb, insH]], insT, COL_GOLD, EDGE_GOLD);
    pushBHeadCollar(insH + shH, Math.max(shT * 1.4, 9));
  } else {
    const noseMm = tInfo?.corner_rad_mm || 0.6;
    const isFinish = noseMm <= 0.45 || /finish|vnmg|dnmg/i.test(tInfo?.name || '');
    const insH = isFinish ? 8.2 : 7.4;
    const lS = isFinish ? -1.8 : -3.4;
    const rS = isFinish ? 4.4 : 5.8;
    const insT = 2.0;
    const shT = 5.0;
    const shH = 26;
    B.pushExtrudedPrism(tipPos3D, S, R, T, [
      [lS - 1.2, insH * 0.65], [rS + 4.8, insH * 0.55], [rS + 4.8, insH + shH], [lS - 1.2, insH + shH],
    ], shT, COL_HOLDER, EDGE_HOLDER);
    B.pushExtrudedPrism(tipPos3D, S, R, T, [
      [0, 0], [lS, insH * 0.66], [(lS + rS) * 0.45, insH * 1.22], [rS, insH * 0.52],
    ], insT, COL_GOLD, EDGE_GOLD);
    pushBHeadCollar(insH + shH, Math.max(shT * 1.4, 9));
  }

  return B.finish();
}
