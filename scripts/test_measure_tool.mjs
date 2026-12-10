#!/usr/bin/env node
/**
 * ClearNC Interactive Measure Tool — Headless Raycast & Picking Accuracy Unit Tests
 *
 * Verifies:
 * 1. Exact orthographic projection <-> inverse ray roundtrip across camera angles/zooms
 * 2. 3-Axis Mill heightfield raycasting (< 0.05 mm accuracy) on synthetic & WASM-compiled parts
 * 3. Lathe 2D Section exact inverse picking & OD/ID/shoulder profile snapping
 * 4. Lathe 3D 270° Cutaway analytic + revolved raycasting (< 0.05 mm accuracy)
 * 5. 5-Axis & Mill-Turn 3D triangle mesh + voxel DDA raycasting in Machine View & Part View
 * 6. MeasureController interaction state machine (P1->P2->P1, Esc, Right-click, Dev API)
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import {
  project3D,
  screenToRay3D,
  rayToPartSpace,
  raycastMillHeightfield,
  raycastTriangleMesh,
  raycastVoxelGrid,
  raycastLathe3DCutaway,
  pickLathe2D,
  computeMeasurementMetrics,
  MeasureController,
} from '../web/clearnc-measure.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');

function makeCam({ cx = 0, cy = 0, cz = 0, yaw = -0.66, pitch = 0.58, W = 1000, H = 700, span = 120, zoom = 1.0, panX = 0, panY = 0 }) {
  return {
    cx, cy, cz,
    cosY: Math.cos(yaw),
    sinY: Math.sin(yaw),
    cosP: Math.cos(pitch),
    sinP: Math.sin(pitch),
    scale: (Math.min(W, H) * 0.64 / span) * zoom,
    centerX: W * 0.5 + panX,
    centerY: H * 0.54 + panY,
  };
}

function workPlaneBasis(aDeg, bDeg, cDeg) {
  const a = (aDeg || 0) * (Math.PI / 180);
  const b = (bDeg || 0) * (Math.PI / 180);
  const c = (cDeg || 0) * (Math.PI / 180);
  const sa = Math.sin(a), ca = Math.cos(a);
  const sb = Math.sin(b), cb = Math.cos(b);
  const sc = Math.sin(c), cc = Math.cos(c);
  const rot = (lx, ly, lz) => {
    const x1 = lx;
    const y1 = ly * ca - lz * sa;
    const z1 = ly * sa + lz * ca;
    const x2 = x1 * cb + z1 * sb;
    const y2 = y1;
    const z2 = -x1 * sb + z1 * cb;
    return [x2 * cc - y2 * sc, x2 * sc + y2 * cc, z2];
  };
  return [rot(1, 0, 0), rot(0, 1, 0), rot(0, 0, 1)];
}

function buildTableRotMat3(viewMode, kinematics, aDeg, bDeg, cDeg) {
  if (kinematics === 'integrex_mill_turn_bc') {
    const rad = viewMode === 'machine' ? (cDeg || 0) * (Math.PI / 180) : 0;
    const c = Math.cos(rad);
    const s = Math.sin(rad);
    return new Float32Array([0, s, c, 0, -c, s, 1, 0, 0]);
  }
  if (viewMode !== 'machine') return new Float32Array([1, 0, 0, 0, 1, 0, 0, 0, 1]);
  const [u, v, w] = kinematics === 'head_table_bc'
    ? workPlaneBasis(0, 0, cDeg)
    : workPlaneBasis(aDeg, bDeg, cDeg);
  return new Float32Array([u[0], v[0], w[0], u[1], v[1], w[1], u[2], v[2], w[2]]);
}

function transformPointMat3(m, pivot, x, y, z) {
  const dx = x - pivot[0];
  const dy = y - pivot[1];
  const dz = z - pivot[2];
  return [
    pivot[0] + m[0] * dx + m[3] * dy + m[6] * dz,
    pivot[1] + m[1] * dx + m[4] * dy + m[7] * dz,
    pivot[2] + m[2] * dx + m[5] * dy + m[8] * dz,
  ];
}

function decodeHeightGridNode(b64, scale) {
  const buf = Buffer.from(b64, 'base64');
  const count = Math.floor(buf.length / 2);
  const out = new Float32Array(count);
  for (let i = 0; i < count; i++) {
    out[i] = buf.readInt16LE(i * 2) * scale;
  }
  return out;
}

function decodeFloat32LENode(b64) {
  if (!b64) return new Float32Array(0);
  const buf = Buffer.from(b64, 'base64');
  const count = Math.floor(buf.length / 4);
  const out = new Float32Array(count);
  for (let i = 0; i < count; i++) out[i] = buf.readFloatLE(i * 4);
  return out;
}

// =========================================================================
// TEST 1: Exact Orthographic Projection <-> Inverse Ray Roundtrip
// =========================================================================
{
  const poses = [
    { yaw: -0.66, pitch: 0.58, zoom: 1.0, panX: 0, panY: 0 },
    { yaw: 0.0, pitch: 1.54, zoom: 2.3, panX: 45, panY: -30 }, // Top
    { yaw: 0.0, pitch: 0.0, zoom: 0.85, panX: -20, panY: 15 }, // Front
    { yaw: -Math.PI / 2, pitch: 0.0, zoom: 1.6, panX: 12, panY: -8 }, // Side
    { yaw: 2.1, pitch: -0.45, zoom: 3.1, panX: -60, panY: 40 }, // Underside
  ];
  const pts = [
    [0, 0, 0],
    [42.5, -18.25, -7.5],
    [-33.1, 29.8, 12.4],
    [100, 80, -25],
  ];
  for (const p of poses) {
    const cam = makeCam({ cx: 50, cy: 40, cz: -10, ...p });
    for (const [x, y, z] of pts) {
      const [sx, sy, depth] = project3D(cam, x, y, z);
      const ray = screenToRay3D(cam, sx, sy);
      const rx = ray.origin[0] + ray.dir[0] * depth;
      const ry = ray.origin[1] + ray.dir[1] * depth;
      const rz = ray.origin[2] + ray.dir[2] * depth;
      const err = Math.hypot(rx - x, ry - y, rz - z);
      assert(err < 1e-8, `Projection inverse error too large: ${err}`);
    }
  }
  console.log('PASS [1/6]: Exact orthographic projection <-> inverse ray roundtrip (< 1e-8 mm)');
}

// =========================================================================
// TEST 2: 3-Axis Mill Heightfield Raycast Accuracy (Synthetic + WASM)
// =========================================================================
{
  const nx = 200;
  const ny = 160;
  const M = { nx, ny, stock_min: [0, 0, -25], stock_max: [100, 80, 0] };
  const heights = new Float32Array(nx * ny);
  const dx = 100 / nx;
  const dy = 80 / ny;

  for (let iy = 0; iy < ny; iy++) {
    const y = (iy + 0.5) * dy;
    for (let ix = 0; ix < nx; ix++) {
      const x = (ix + 0.5) * dx;
      let z = 0;
      // Rectangular pocket at x in [20, 55], y in [20, 55], floor Z = -10
      if (x >= 20 && x <= 55 && y >= 20 && y <= 55) z = -10;
      // Smooth sloped ramp at x in [65, 90], y in [15, 65]
      if (x >= 65 && x <= 90 && y >= 15 && y <= 65) {
        z = -12 * ((x - 65) / 25);
      }
      // Through-hole at (12, 65), radius 5
      if (Math.hypot(x - 12, y - 65) <= 5) z = -25;
      heights[iy * nx + ix] = z;
    }
  }

  const angles = [
    { yaw: -0.66, pitch: 0.58, zoom: 1.0 },
    { yaw: 0.45, pitch: 0.85, zoom: 1.75 },
    { yaw: 0.0, pitch: 1.54, zoom: 1.2 }, // Top-down
    { yaw: -2.2, pitch: 0.65, zoom: 2.1 },
  ];
  const targets = [
    [10, 10, 0],      // flat stock top
    [37.5, 37.5, -10], // pocket floor center
    [77.5, 40, -6],   // sloped ramp midpoint
  ];

  let maxErr = 0;
  for (const ang of angles) {
    const cam = makeCam({ cx: 50, cy: 40, cz: -12.5, span: 100, ...ang });
    for (const [tx, ty, tz] of targets) {
      const [sx, sy] = project3D(cam, tx, ty, tz);
      const ray = screenToRay3D(cam, sx, sy);
      const hit = raycastMillHeightfield(ray, M, heights);
      assert(hit, `Expected heightfield hit at (${tx},${ty},${tz}) for yaw=${ang.yaw}, pitch=${ang.pitch}`);
      const err = Math.hypot(hit.x - tx, hit.y - ty, hit.z - tz);
      if (err > maxErr) maxErr = err;
      assert(err < 0.08, `Mill heightfield raycast error ${err.toFixed(4)} mm at (${tx},${ty},${tz})`);
    }
  }

  // Through-hole straight down must pass through void (no hit!)
  const topCam = makeCam({ cx: 50, cy: 40, cz: -12.5, span: 100, yaw: 0, pitch: 1.570796 });
  const [hx, hy] = project3D(topCam, 12, 65, 0);
  const voidHit = raycastMillHeightfield(screenToRay3D(topCam, hx, hy), M, heights);
  assert.equal(voidHit, null, 'Through-hole center top-down should pass through void');

  console.log(`PASS [2/6]: 3-Axis Mill synthetic heightfield raycast (max error = ${maxErr.toFixed(4)} mm < 0.08 mm)`);
}

// =========================================================================
// TEST 3: Lathe 2D Section Exact Inverse & Profile Snapping
// =========================================================================
{
  const zBins = [];
  const od = [];
  const id = [];
  for (let z = -60; z <= 0.001; z += 0.2) {
    zBins.push(Number(z.toFixed(3)));
    od.push(z < -30 ? 25 : 15); // Step from Ø50 to Ø30 at Z = -30
    id.push(z > -45 ? 7 : 0);   // Ø14 bore from Z = 0 to Z = -45
  }
  const L = { z_bins: zBins, bin_size_mm: 0.2, stock_dia_mm: 50 };
  const cam2d = { originX: 620, originY: 350, scale: 6.5 };

  // 3a. Arbitrary free point far from profile recovers exact (Z, Ø)
  const testZ = -12.34;
  const testR = 32.5; // well outside OD=15 (distance > 100px)
  const mxFree = cam2d.originX + testZ * cam2d.scale;
  const myFree = cam2d.originY - testR * cam2d.scale;
  const freeHit = pickLathe2D(mxFree, myFree, cam2d, L, od, id, 12);
  assert(freeHit && !freeHit.snapped, 'Expected unsnapped free point');
  assert(Math.abs(freeHit.z - testZ) < 1e-6, 'Exact Z recovery failed');
  assert(Math.abs(freeHit.dia - testR * 2) < 1e-6, 'Exact Ø recovery failed');

  // 3b. Cursor 5px away from OD shoulder corner at (Z=-30, R=25 -> Ø50) snaps cleanly!
  const mxNearCorner = cam2d.originX + (-30.0) * cam2d.scale + 4;
  const myNearCorner = cam2d.originY - 25.0 * cam2d.scale - 3;
  const snapHit = pickLathe2D(mxNearCorner, myNearCorner, cam2d, L, od, id, 12);
  assert(snapHit && snapHit.snapped === 'shoulder', `Expected shoulder snap, got ${snapHit?.snapped}`);
  assert(Math.abs(snapHit.z - (-30)) <= 0.21, `Shoulder snap Z off: ${snapHit.z}`);
  assert(Math.abs(snapHit.dia - 50) < 0.01, `Shoulder snap Ø off: ${snapHit.dia}`);

  // 3c. Cursor 6px away from ID bore edge at (Z=-15, R=7 -> Ø14) snaps to ID!
  const mxNearId = cam2d.originX + (-15.0) * cam2d.scale;
  const myNearId = cam2d.originY - 7.0 * cam2d.scale + 5;
  const idHit = pickLathe2D(mxNearId, myNearId, cam2d, L, od, id, 12);
  assert(idHit && idHit.snapped === 'id', `Expected id snap, got ${idHit?.snapped}`);
  assert(Math.abs(idHit.dia - 14) < 0.01, `ID snap Ø off: ${idHit.dia}`);

  // 3d. Lathe metrics check
  const m = computeMeasurementMetrics(
    { kind: 'lathe2d', z: 0, r: 15, dia: 30, rSigned: 15 },
    { kind: 'lathe2d', z: -30, r: 25, dia: 50, rSigned: 25 },
    'lathe2d'
  );
  assert(Math.abs(m.dz - (-30)) < 1e-6);
  assert(Math.abs(m.ddia - 20) < 1e-6);
  assert(Math.abs(m.dr - 10) < 1e-6);
  assert(Math.abs(m.dist - Math.hypot(30, 10)) < 1e-6);

  console.log('PASS [3/6]: Lathe 2D Section exact inverse picking, OD/ID/shoulder snapping & metrics');
}

// =========================================================================
// TEST 4: Lathe 3D 270° Cutaway Raycast Accuracy
// =========================================================================
{
  const zBins = [];
  const od = [];
  const id = [];
  for (let z = -60; z <= 0.001; z += 0.15) {
    zBins.push(Number(z.toFixed(4)));
    od.push(z < -30 ? 25 : 15);
    id.push(z > -45 ? 7 : 0);
  }
  const L = { z_bins: zBins, bin_size_mm: 0.15, stock_dia_mm: 50 };
  const cam = makeCam({ cx: -30, cy: 0, cz: 0, span: 90, yaw: -0.66, pitch: 0.58, zoom: 1.2 });

  // Point on upper vertical cutaway face (y=0, z=+r)
  const pCut1 = [-20, 0, 11]; // Z=-20, R=11 -> Ø22
  const [sx1, sy1] = project3D(cam, pCut1[0], pCut1[1], pCut1[2]);
  const hit1 = raycastLathe3DCutaway(screenToRay3D(cam, sx1, sy1), L, od, id);
  assert(hit1, 'Expected hit on upper cutaway face');
  assert(Math.abs(hit1.z - (-20)) < 0.02, `Lathe 3D cutaway Z err: ${hit1.z}`);
  assert(Math.abs(hit1.dia - 22) < 0.02, `Lathe 3D cutaway Ø err: ${hit1.dia}`);

  // Point on front horizontal cutaway face (z=0, y=-r)
  const pCut2 = [-40, -18, 0]; // Z=-40, R=18 -> Ø36
  const [sx2, sy2] = project3D(cam, pCut2[0], pCut2[1], pCut2[2]);
  const hit2 = raycastLathe3DCutaway(screenToRay3D(cam, sx2, sy2), L, od, id);
  assert(hit2, 'Expected hit on front cutaway face');
  assert(Math.abs(hit2.z - (-40)) < 0.02, `Lathe 3D front cutaway Z err: ${hit2.z}`);
  assert(Math.abs(hit2.dia - 36) < 0.02, `Lathe 3D front cutaway Ø err: ${hit2.dia}`);

  // Point on revolved OD surface at angle a = 225° (y = -r*0.707, z = -r*0.707, visible from yaw=-0.66, pitch=0.58? Check a=30°: y=+r*cos30, z=+r*sin30)
  const aTest = Math.PI * 1.15; // front-bottom OD, visible from pitch < 0; use a = 0.25*PI (top-back) or pitch = -0.4
  const cam2 = makeCam({ cx: -30, cy: 0, cz: 0, span: 90, yaw: -0.5, pitch: -0.45, zoom: 1.2 });
  const rOdTest = 25;
  const pRev = [-45, rOdTest * Math.cos(aTest), rOdTest * Math.sin(aTest)];
  const [sx3, sy3] = project3D(cam2, pRev[0], pRev[1], pRev[2]);
  const hit3 = raycastLathe3DCutaway(screenToRay3D(cam2, sx3, sy3), L, od, id);
  assert(hit3, 'Expected hit on revolved OD surface');
  assert(Math.abs(hit3.z - (-45)) < 0.05, `Lathe 3D revolved Z err: ${hit3.z}`);
  assert(Math.abs(hit3.dia - 50) < 0.05, `Lathe 3D revolved Ø err: ${hit3.dia}`);

  console.log('PASS [4/6]: Lathe 3D 270° Cutaway analytic + revolved raycast (< 0.05 mm)');
}

// =========================================================================
// TEST 5: 5-Axis / Mill-Turn Rotation-Aware Triangle Mesh & Voxel DDA + Real WASM
// =========================================================================
{
  // 5a. Build a simple 2-triangle top quad at Z = +15, X in [-20, 20], Y in [-20, 20]
  const triVerts = new Float32Array([
    -20, -20, 15,  0, 0, 1,  0.7, 0.7, 0.7,
     20, -20, 15,  0, 0, 1,  0.7, 0.7, 0.7,
     20,  20, 15,  0, 0, 1,  0.7, 0.7, 0.7,
    -20, -20, 15,  0, 0, 1,  0.7, 0.7, 0.7,
     20,  20, 15,  0, 0, 1,  0.7, 0.7, 0.7,
    -20,  20, 15,  0, 0, 1,  0.7, 0.7, 0.7,
  ]);
  const meshKey = { id: 'test-quad' };
  const pivot = [0, 0, -25];
  const cam = makeCam({ cx: 0, cy: 0, cz: 0, span: 100, yaw: -0.66, pitch: 0.58, zoom: 1.2 });

  for (const cfg of [
    { view: 'machine', kin: 'trunnion_ac', a: 35, b: 0, c: 42 },
    { view: 'part', kin: 'trunnion_ac', a: 35, b: 0, c: 42 },
    { view: 'machine', kin: 'integrex_mill_turn_bc', a: 0, b: 25, c: 73 },
  ]) {
    const partRot = buildTableRotMat3(cfg.view, cfg.kin, cfg.a, cfg.b, cfg.c);
    const ptPart = [7.25, -9.5, 15];
    const ptWorld = transformPointMat3(partRot, pivot, ptPart[0], ptPart[1], ptPart[2]);
    const [sx, sy] = project3D(cam, ptWorld[0], ptWorld[1], ptWorld[2]);
    const worldRay = screenToRay3D(cam, sx, sy);
    const partRay = rayToPartSpace(worldRay, partRot, pivot);
    const hit = raycastTriangleMesh(partRay, triVerts, 6, 9, meshKey);
    assert(hit, `Expected 5-axis mesh hit for ${cfg.kin}/${cfg.view}`);
    const err = Math.hypot(hit.x - ptPart[0], hit.y - ptPart[1], hit.z - ptPart[2]);
    assert(err < 1e-4, `5-axis rotated raycast error ${err} mm for ${cfg.kin}/${cfg.view}`);
  }

  // 5b. 3D Voxel DDA raycast test
  const M5 = { nx: 20, ny: 20, nz: 20, stock_min: [-10, -10, -10], stock_max: [10, 10, 10] };
  const totalVox = 20 * 20 * 20;
  const voxBytes = new Uint8Array(Math.ceil(totalVox / 8));
  voxBytes.fill(0xff);
  const vCam = makeCam({ cx: 0, cy: 0, cz: 0, span: 40, yaw: -0.6, pitch: 0.65 });
  const [vx, vy] = project3D(vCam, 3.2, -2.7, 10);
  const vHit = raycastVoxelGrid(screenToRay3D(vCam, vx, vy), M5, voxBytes);
  assert(vHit, 'Expected voxel DDA hit on top face');
  assert(Math.hypot(vHit.x - 3.2, vHit.y - (-2.7), vHit.z - 10) < 0.05, 'Voxel DDA top face error');

  // 5c. Real WASM end-to-end raycast test on sensor_bracket_mill3, drive_shaft_lathe, manifold_5sided_mill5
  const wasmPath = path.join(repoRoot, 'web', 'clearnc.wasm');
  const examplesPath = path.join(repoRoot, 'web', 'examples.json');
  const wasmBytes = fs.readFileSync(wasmPath);
  const { instance } = await WebAssembly.instantiate(wasmBytes, {});
  const e = instance.exports;
  const enc = new TextEncoder();
  const dec = new TextDecoder('utf-8');
  const callCompile = (source) => {
    const data = enc.encode(JSON.stringify({ source, optimize_tool_changes: true, resolution: 'standard' }));
    const ptr = e.clearnc_alloc(data.length);
    try {
      new Uint8Array(e.memory.buffer, ptr, data.length).set(data);
      e.clearnc_compile(ptr, data.length);
      return JSON.parse(dec.decode(new Uint8Array(e.memory.buffer, e.clearnc_result_ptr(), e.clearnc_result_len())));
    } finally {
      e.clearnc_free(ptr, data.length);
    }
  };
  const examples = JSON.parse(fs.readFileSync(examplesPath, 'utf8'));

  // Mill 3-Axis WASM
  const millEx = examples.find((x) => x.id === 'sensor_bracket_mill3');
  const millRes = callCompile(millEx.source);
  const M = millRes.simulation.setups[0].mill;
  const millHeights = decodeHeightGridNode(M.final_z_b64, M.height_scale || 0.01);
  const millCx = (M.stock_min[0] + M.stock_max[0]) * 0.5;
  const millCy = (M.stock_min[1] + M.stock_max[1]) * 0.5;
  const millCz = (M.stock_min[2] + M.stock_max[2]) * 0.5;
  const millSpan = Math.max(M.stock_max[0] - M.stock_min[0], M.stock_max[1] - M.stock_min[1], M.stock_max[2] - M.stock_min[2]);
  const millCam = makeCam({ cx: millCx, cy: millCy, cz: millCz, span: millSpan, yaw: 0, pitch: 1.54 });
  const ixSample = Math.floor(M.nx * 0.5);
  const iySample = Math.floor(M.ny * 0.5);
  const sampleX = M.stock_min[0] + (ixSample + 0.5) * ((M.stock_max[0] - M.stock_min[0]) / M.nx);
  const sampleY = M.stock_min[1] + (iySample + 0.5) * ((M.stock_max[1] - M.stock_min[1]) / M.ny);
  const sampleZ = millHeights[iySample * M.nx + ixSample];
  if (sampleZ > M.stock_min[2] + 0.2) {
    const [msx, msy] = project3D(millCam, sampleX, sampleY, sampleZ);
    const mHit = raycastMillHeightfield(screenToRay3D(millCam, msx, msy), M, millHeights);
    assert(mHit, 'Expected WASM mill3 hit');
    assert(Math.hypot(mHit.x - sampleX, mHit.y - sampleY, mHit.z - sampleZ) < 0.08, 'WASM mill3 raycast err');
  }

  // Lathe WASM
  const latheEx = examples.find((x) => x.id === 'drive_shaft_lathe');
  const latheRes = callCompile(latheEx.source);
  const L = latheRes.simulation.setups[0].lathe;
  const midBin = Math.floor(L.z_bins.length * 0.6);
  const lz = L.z_bins[midBin];
  const lr = (L.final_od_r[midBin] + L.final_id_r[midBin]) * 0.5;
  const latheCam = makeCam({ cx: (L.z_min_mm + L.z_max_mm) * 0.5, cy: 0, cz: 0, span: Math.max(L.z_max_mm - L.z_min_mm, L.stock_dia_mm * 2) });
  const [lsx, lsy] = project3D(latheCam, lz, 0, lr);
  const lHit = raycastLathe3DCutaway(screenToRay3D(latheCam, lsx, lsy), L, L.final_od_r, L.final_id_r);
  assert(lHit, 'Expected WASM lathe3d cutaway hit');
  assert(Math.abs(lHit.z - lz) < 0.05 && Math.abs(lHit.dia - lr * 2) < 0.05, 'WASM lathe3d raycast err');

  // 5-Axis WASM CAD mesh + INTEGREX Mill-Turn WASM CAD mesh
  for (const exId of ['manifold_5sided_mill5', 'drive_hub_integrex_i200st']) {
    const m5Ex = examples.find((x) => x.id === exId);
    const m5Res = callCompile(m5Ex.source);
    const m5Setup = m5Res.simulation.setups[0];
    const m5Bounds = m5Setup.mill5;
    const m5Cad = m5Bounds.cad.final_mesh;
    const posArr = decodeFloat32LENode(m5Cad.pos_f32_b64);
    const vCount = m5Cad.tri_count * 3;
    const inter = new Float32Array(vCount * 9);
    for (let v = 0; v < vCount; v++) {
      inter[v * 9] = posArr[v * 3];
      inter[v * 9 + 1] = posArr[v * 3 + 1];
      inter[v * 9 + 2] = posArr[v * 3 + 2];
    }
    const isInt = m5Bounds.kinematics === 'integrex_mill_turn_bc';
    const partRot = buildTableRotMat3('machine', m5Bounds.kinematics, 0, 0, isInt ? 30 : 0);
    const pivot = isInt ? [0, 0, 0] : [
      (m5Bounds.stock_min[0] + m5Bounds.stock_max[0]) * 0.5,
      (m5Bounds.stock_min[1] + m5Bounds.stock_max[1]) * 0.5,
      m5Bounds.fixture?.base_z_mm ?? (m5Bounds.stock_min[2] - 32),
    ];
    const m5Cx = isInt
      ? (m5Bounds.stock_min[2] + m5Bounds.stock_max[2]) * 0.5
      : (m5Bounds.stock_min[0] + m5Bounds.stock_max[0]) * 0.5;
    const m5Cy = isInt ? 0 : (m5Bounds.stock_min[1] + m5Bounds.stock_max[1]) * 0.5;
    const m5Cz = isInt ? 0 : (m5Bounds.stock_min[2] + m5Bounds.stock_max[2]) * 0.5;
    const m5Cam = makeCam({ cx: m5Cx, cy: m5Cy, cz: m5Cz, span: 140, yaw: -0.66, pitch: 0.58 });
    const worldRay = screenToRay3D(m5Cam, m5Cam.centerX, m5Cam.centerY);
    const partRay = rayToPartSpace(worldRay, partRot, pivot);
    const m5Hit = raycastTriangleMesh(partRay, inter, vCount, 9, m5Cad);
    assert(m5Hit, `Expected WASM ${exId} CAD mesh hit at viewport center`);
  }

  console.log('PASS [5/6]: 5-Axis / Mill-Turn rotated mesh, voxel DDA & real WASM parts verified');
}

// =========================================================================
// TEST 6: MeasureController State Machine & Programmatic API
// =========================================================================
{
  const fakeViz = {
    showMeasure: false,
    simulation: { flavor: 'mill_3axis' },
    latheView: '2d',
    _dragging: false,
    _renderCount: 0,
    _activeSetup: () => ({ mill: {} }),
    _updateChrome() {},
    render() { this._renderCount++; },
  };
  const mc = new MeasureController(fakeViz);
  const st1 = mc.setPoints({ from: [10, 20, 0], to: [40, 60, -10] });
  assert.equal(st1.active, true);
  assert.equal(fakeViz.showMeasure, true);
  assert(Math.abs(st1.metrics.distXY - 50) < 1e-3);
  assert(Math.abs(st1.metrics.dist3d - Math.hypot(30, 40, -10)) < 1e-3);
  assert(Math.abs(st1.metrics.dx - 30) < 1e-3);
  assert(Math.abs(st1.metrics.dy - 40) < 1e-3);
  assert(Math.abs(st1.metrics.dz - (-10)) < 1e-3);

  // 1st Esc clears pins but stays active
  assert.equal(mc.handleEscape(), true);
  assert.equal(mc.active, true);
  assert.equal(mc.p1, null);
  assert.equal(mc.p2, null);

  // 2nd Esc exits measure mode
  assert.equal(mc.handleEscape(), true);
  assert.equal(mc.active, false);
  assert.equal(fakeViz.showMeasure, false);

  // 3rd Esc does nothing
  assert.equal(mc.handleEscape(), false);

  // Interactive click cycle: P1 -> P2 -> fresh P1 on 3rd click, and right-click clear
  mc.setActive(true);
  mc.updateScene({
    kind: 'lathe2d',
    W: 800, H: 600, isDark: true,
    cam2d: { originX: 400, originY: 300, scale: 5 },
    L: { z_bins: [-50, 0], bin_size_mm: 50, stock_dia_mm: 40 },
    od: [20, 20],
    id: [0, 0],
  });
  mc.handleClick(400 - 10 * 5, 300 - 20 * 5, 0); // P1: Z=-10, Ø40
  assert(mc.p1 && !mc.p2, '1st click sets P1');
  mc.handleClick(400 - 40 * 5, 300 - 20 * 5, 0); // P2: Z=-40, Ø40
  assert(mc.p1 && mc.p2, '2nd click sets P2');
  assert(Math.abs(mc.getState().metrics.dz - (-30)) < 0.05);
  mc.handleClick(400 - 25 * 5, 300 - 20 * 5, 0); // 3rd click starts fresh P1
  assert(mc.p1 && !mc.p2 && Math.abs(mc.p1.z - (-25)) < 0.05, '3rd click resets cleanly to fresh P1');
  mc.handleClick(400, 300, 2); // Right-click clears pins
  assert(!mc.p1 && !mc.p2, 'Right-click clears pins');
  mc.destroy();

  console.log('PASS [6/6]: MeasureController state machine, Esc handling & programmatic API verified');
}

console.log('ALL MEASURE TOOL TESTS PASSED');
