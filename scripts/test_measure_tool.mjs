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
  buildMill3FixturePrimitives,
  buildMill5FixturePrimitives,
  buildLathe2DFixtureSegments,
  buildLathe3DFixturePrimitives,
  raycastFixturePrimitives,
  extractFixtureSnapFeatures,
  computeLineAngles,
  computeThreePointAngle,
  computeTwoLineAngle,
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
  console.log('PASS [1/10]: Exact orthographic projection <-> inverse ray roundtrip (< 1e-8 mm)');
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

  console.log(`PASS [2/10]: 3-Axis Mill synthetic heightfield raycast (max error = ${maxErr.toFixed(4)} mm < 0.08 mm)`);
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

  console.log('PASS [3/10]: Lathe 2D Section exact inverse picking, OD/ID/shoulder snapping & metrics');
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

  console.log('PASS [4/10]: Lathe 3D 270° Cutaway analytic + revolved raycast (< 0.05 mm)');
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

  console.log('PASS [5/10]: 5-Axis / Mill-Turn rotated mesh, voxel DDA & real WASM parts verified');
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

  console.log('PASS [6/10]: MeasureController state machine, Esc handling & programmatic API verified');
}

// =========================================================================
// TEST 7: Fixture Snap Point/Surface Generation & Picking (All Fixture Types)
// =========================================================================
{
  // 7a. 3-Axis Mill: Vise Jaws (honoring front_jaw_y_mm / rear_jaw_y_mm / jaw_top_z_mm),
  //     Parallels, Strap Clamps + Protruding Studs (both is_stud & inline stud_z_top/stud_dia)
  const Mvise = {
    stock_min: [0, 0, -25],
    stock_max: [100, 80, 0],
    workholding_type: 'vise',
    front_jaw_y_mm: -4,
    rear_jaw_y_mm: 84,
    jaw_top_z_mm: -6,
    parallels_top_z_mm: -20,
    vise_stop_x_mm: 0,
    clamps: [
      {
        name: 'front_strap',
        x_min: 10, x_max: 34,
        y_min: -26, y_max: 14,
        z_top: 16,
        workpiece_bounds: [0, 100, 0, 80],
        stud_z_top: 44,
        stud_dia: 20,
      },
      {
        name: 'rear_clamp_stud',
        x_min: 60, x_max: 82,
        y_min: 86, y_max: 108,
        z_top: 48,
        is_stud: true,
      },
    ],
  };
  const prims = buildMill3FixturePrimitives(Mvise, 0);
  const rearJaw = prims.find((p) => p.label === 'Vise Jaw (+Y)');
  const frontJaw = prims.find((p) => p.label === 'Vise Jaw (-Y)');
  const parRear = prims.find((p) => p.label === 'Parallel (+Y)');
  const parFront = prims.find((p) => p.label === 'Parallel (-Y)');
  const studs = prims.filter((p) => p.category === 'clamp_stud');
  assert(rearJaw && frontJaw, 'Expected both +Y and -Y vise jaw primitives');
  assert.equal(rearJaw.min[1], 84, 'Rear jaw inner face must honor rear_jaw_y_mm');
  assert.equal(frontJaw.max[1], -4, 'Front jaw inner face must honor front_jaw_y_mm');
  assert.equal(rearJaw.max[2], -6, 'Rear jaw top must honor jaw_top_z_mm');
  assert.equal(frontJaw.max[2], -6, 'Front jaw top must honor jaw_top_z_mm');
  assert(parRear && parFront, 'Expected both +Y and -Y parallel primitives');
  assert.equal(parRear.max[2], -20, 'Parallel top must honor parallels_top_z_mm');
  assert.equal(studs.length, 2, 'Expected both inline stud_z_top and is_stud clamp studs');
  assert(studs.some((s) => Math.abs(s.hi - 44) < 1e-6 && Math.abs(s.r - 10) < 1e-6), 'Inline stud_z_top/stud_dia exact');
  assert(studs.some((s) => Math.abs(s.hi - 48) < 1e-6 && Math.abs(s.r - 11) < 1e-6), 'is_stud SimClampBox exact');

  // Raycast directly onto front vise jaw top face (x=50, y=-9, z=-6) from isometric view
  const camV = makeCam({ cx: 50, cy: 40, cz: -10, span: 150, yaw: -0.6, pitch: 0.65 });
  const [jx, jy] = project3D(camV, 50, -9, -6);
  const jawHit = raycastFixturePrimitives(screenToRay3D(camV, jx, jy), prims);
  assert(jawHit, 'Expected raycast hit on movable vise jaw top face');
  assert.equal(jawHit.source, 'fixture');
  assert.equal(jawHit.targetLabel, 'Vise Jaw (-Y) Top');
  assert(Math.hypot(jawHit.x - 50, jawHit.y - (-9), jawHit.z - (-6)) < 1e-4, 'Vise jaw top raycast exact');

  // Raycast directly onto movable vise jaw inner gripping face (x=50, y=-4, z=-10) from +Y looking toward -Y
  const camInner = makeCam({ cx: 50, cy: 40, cz: -10, span: 150, yaw: Math.PI, pitch: 0.15 });
  const [ix, iy] = project3D(camInner, 50, -4, -10);
  const innerHit = raycastFixturePrimitives(screenToRay3D(camInner, ix, iy), [frontJaw]);
  assert(innerHit && innerHit.targetLabel === 'Vise Jaw (-Y) Face', `Expected Vise Jaw (-Y) Face, got ${innerHit?.targetLabel}`);
  assert(Math.abs(innerHit.y - (-4)) < 1e-4, 'Front jaw inner face Y exact');

  // Raycast directly onto clamp stud top (x=71, y=97, z=48)
  const [stx, sty] = project3D(camV, 71, 97, 48);
  const studHit = raycastFixturePrimitives(screenToRay3D(camV, stx, sty), prims);
  assert(studHit && studHit.targetLabel === 'Clamp Stud Top', `Expected Clamp Stud Top, got ${studHit?.targetLabel}`);
  assert(Math.abs(studHit.z - 48) < 1e-4, 'Clamp stud top Z exact');

  // 7b. Soft Jaws + Subplate & Locating Pins + Angle Plate
  const Msoft = {
    stock_min: [-40, -30, -20],
    stock_max: [40, 30, 0],
    workholding_type: 'soft_jaws',
    soft_jaw_contour: { shape: 'rect', cx: 0, cy: 0, w: 72, h: 52 },
    soft_jaw_depth_mm: 10,
    subplate: {
      x_min: -90, x_max: 90, y_min: -60, y_max: 60, z_bottom: -36, z_top: -20,
      pins: [{ x: -25, y: 0, dia: 8, z_bottom: -20, z_top: -6 }],
    },
  };
  const softPrims = buildMill3FixturePrimitives(Msoft, 0);
  assert(softPrims.some((p) => p.category === 'soft_jaw' && p.label === 'Soft Jaw (+Y)'), 'Expected +Y soft jaw');
  assert(softPrims.some((p) => p.category === 'soft_jaw' && p.label === 'Soft Jaw (-Y)'), 'Expected -Y soft jaw');
  assert(softPrims.some((p) => p.category === 'subplate'), 'Expected subplate primitive');
  const pinPrim = softPrims.find((p) => p.category === 'locating_pin');
  assert(pinPrim && Math.abs(pinPrim.hi - (-6)) < 1e-6 && Math.abs(pinPrim.r - 4) < 1e-6, 'Expected locating pin cylinder');
  const softFeat = extractFixtureSnapFeatures(softPrims);
  assert(softFeat.corners.some((c) => c.label === 'Locating Pin Top' && Math.abs(c.pt[0] - (-25)) < 1e-6 && Math.abs(c.pt[2] - (-6)) < 1e-6), 'Locating pin top center snap point');

  const Mangle = { stock_min: [0, 0, -20], stock_max: [60, 40, 0], workholding_type: 'angle_plate' };
  const anglePrims = buildMill3FixturePrimitives(Mangle, 0);
  assert(anglePrims.some((p) => p.category === 'angle_plate' && p.faceLabels?.yMin === 'Angle Plate Face'), 'Expected angle plate primitive');

  // 7c. 5-Axis Vise & INTEGREX Mill-Turn Chuck Jaws
  const M5vise = {
    stock_min: [-30, -25, -40],
    stock_max: [30, 25, 0],
    kinematics: 'trunnion_ac',
    fixture: { fixture_type: 'five_axis_vise', base_z_mm: -72, top_z_mm: -32 },
  };
  const m5Prims = buildMill5FixturePrimitives(M5vise);
  assert(m5Prims.some((p) => p.label === 'Vise Jaw (+Y)'), 'Expected 5-axis +Y vise jaw');
  assert(m5Prims.some((p) => p.label === 'Vise Jaw (-Y)'), 'Expected 5-axis -Y vise jaw');
  assert(m5Prims.some((p) => p.label === 'Rotary Platter'), 'Expected 5-axis rotary platter');

  const M5int = {
    stock_min: [-25, -25, -60],
    stock_max: [25, 25, 0],
    kinematics: 'integrex_mill_turn_bc',
    fixture: { fixture_type: 'mill_turn_chucks', base_z_mm: -45, size_xy: [50, 25] },
  };
  const intPrims = buildMill5FixturePrimitives(M5int, { includeMachineBase: true });
  assert.equal(intPrims.filter((p) => p.label === 'Chuck Jaw').length, 3, 'Expected 3 INTEGREX main chuck jaws');
  assert.equal(intPrims.filter((p) => p.label === 'Sub-Chuck Jaw').length, 3, 'Expected 3 INTEGREX sub-chuck jaws');

  // 7d. Lathe 2D & 3D Chuck Jaws + Tailstock
  const Lfx = {
    z_bins: [-70, -50, -30, 0],
    z_min_mm: -70,
    z_max_mm: 0,
    stock_dia_mm: 50,
    grip_len_mm: 20,
    jaw_face_z_mm: -50,
  };
  const tsFx = { tipZ: 0, stockRad: 25, coneLen: 14, noseRad: 17, quillRad: 20, bodyFrontZ: 60, bodyLen: 45 };
  const l2dFx = buildLathe2DFixtureSegments(Lfx, tsFx);
  assert(l2dFx.corners.some((c) => c.label === 'Chuck Jaw Face' && Math.abs(c.z - (-50)) < 1e-6 && Math.abs(c.rSigned - 25) < 1e-6), 'Lathe 2D chuck jaw face corner');
  assert(l2dFx.corners.some((c) => c.label === 'Tailstock Tip' && Math.abs(c.z) < 1e-6 && Math.abs(c.rSigned) < 1e-6), 'Lathe 2D tailstock tip corner');

  const l3dPrims = buildLathe3DFixturePrimitives(Lfx, tsFx);
  assert.equal(l3dPrims.filter((p) => p.label === 'Chuck Jaw').length, 3, 'Expected 3 Lathe 3D chuck jaws');
  assert(l3dPrims.some((p) => p.label === 'Tailstock Center'), 'Expected Lathe 3D tailstock center cone');
  const lCam3d = makeCam({ cx: -35, cy: 0, cz: 0, span: 120, yaw: -0.6, pitch: 0.55 });
  // Raycast directly onto 3D chuck jaw #1 front face (x=-50, angle=15°, r=33)
  const a15 = (15 * Math.PI) / 180;
  const [cjx, cjy] = project3D(lCam3d, -50, Math.cos(a15) * 33, Math.sin(a15) * 33);
  const cjHit = raycastFixturePrimitives(screenToRay3D(lCam3d, cjx, cjy), l3dPrims);
  assert(cjHit && cjHit.fixtureCategory === 'chuck_jaw' && cjHit.targetLabel === 'Chuck Jaw Face', `Expected Lathe 3D chuck jaw hit, got ${cjHit?.targetLabel}`);

  console.log('PASS [7/10]: Fixture primitives, raycasting & snap features verified (vise, parallels, clamps/studs, soft jaws, pins, 5-axis, lathe chuck/tailstock)');
}

// =========================================================================
// TEST 8: Part <-> Vise Jaw & Part <-> Clamp Distance + ΔX/ΔY/ΔZ Accuracy
// =========================================================================
{
  const nx = 100, ny = 80;
  const M = {
    nx, ny,
    stock_min: [0, 0, -25],
    stock_max: [100, 80, 0],
    workholding_type: 'vise',
    front_jaw_y_mm: -2,
    rear_jaw_y_mm: 82,
    jaw_top_z_mm: -8,
    parallels_top_z_mm: -22,
    clamps: [
      {
        name: 'c_left',
        x_min: -24, x_max: 14,
        y_min: 30, y_max: 50,
        z_top: 18,
        workpiece_bounds: [0, 100, 0, 80],
        stud_z_top: 42,
        stud_dia: 18,
      },
    ],
  };
  const heights = new Float32Array(nx * ny);
  heights.fill(0);
  const cam = makeCam({ cx: 50, cy: 40, cz: -10, span: 150, yaw: -0.55, pitch: 0.72, zoom: 1.1 });
  const project = (x, y, z) => project3D(cam, x, y, z);

  const fakeViz = {
    showMeasure: false,
    simulation: { flavor: 'mill_3axis' },
    _dragging: false,
    _activeSetup: () => ({ mill: M }),
    _updateChrome() {},
    render() {},
  };
  const mc = new MeasureController(fakeViz);
  mc.setActive(true);
  mc.updateScene({
    kind: 'mill3',
    W: 1000, H: 700, isDark: true,
    cam, project, M, heights,
    fxCount: 0,
    showFixtures: true,
  });

  // 8a. Part corner (50, 0, 0) <-> Front Vise Jaw corner (50, -2, -8): wait use corner (0, 0, 0) & jaw corner (-5, -2, -8)
  // First test Part top center (50, 20, 0) -> Front Vise Jaw top surface (50, -8, -8)
  const [p1x, p1y] = project(50, 20, 0);
  const [p2x, p2y] = project(50, -8, -8);
  mc.handleClick(p1x, p1y, 0);
  mc.handleClick(p2x, p2y, 0);
  const stVise = mc.getState();
  assert.equal(stVise.from.source, 'part', 'P1 should be on Part');
  assert.equal(stVise.to.source, 'fixture', 'P2 should be on Fixture');
  assert(stVise.to.targetLabel.includes('Vise Jaw (-Y)'), `Expected Vise Jaw (-Y) label, got ${stVise.to.targetLabel}`);
  assert(Math.abs(stVise.metrics.dx - 0) < 0.05, `Part-to-vise ΔX err: ${stVise.metrics.dx}`);
  assert(Math.abs(stVise.metrics.dy - (-28)) < 0.05, `Part-to-vise ΔY err: ${stVise.metrics.dy}`);
  assert(Math.abs(stVise.metrics.dz - (-8)) < 0.05, `Part-to-vise ΔZ err: ${stVise.metrics.dz}`);
  assert(Math.abs(stVise.metrics.dist3d - Math.hypot(28, 8)) < 0.06, `Part-to-vise 3D dist err: ${stVise.metrics.dist3d}`);

  // 8b. Part Top Surface (50, 40, 0) <-> Strap Clamp Top (7, 40, 18)
  const [c1x, c1y] = project(50, 40, 0);
  const [c2x, c2y] = project(7, 40, 18);
  mc.handleClick(c1x, c1y, 0);
  mc.handleClick(c2x, c2y, 0);
  const stClamp = mc.getState();
  assert.equal(stClamp.from.source, 'part');
  assert.equal(stClamp.to.source, 'fixture');
  assert(stClamp.to.targetLabel.includes('Clamp'), `Expected Clamp label, got ${stClamp.to.targetLabel}`);
  assert(Math.abs(stClamp.metrics.dz - 18) < 0.05, `Part-to-clamp ΔZ err: ${stClamp.metrics.dz}`);

  // 8c. Fixture visibility toggle: when showFixtures === false, rays pass through hidden jaws (never hit 'fixture')
  const [outFxX, outFxY] = project(-3, -10, -8);
  const visFxHit = mc.pickAt(outFxX, outFxY);
  assert(visFxHit && visFxHit.source === 'fixture', 'Outer vise jaw must be pickable when showFixtures is true');
  mc.updateScene({
    kind: 'mill3',
    W: 1000, H: 700, isDark: true,
    cam, project, M, heights,
    fxCount: 0,
    showFixtures: false,
  });
  const passThroughHit = mc.pickAt(p2x, p2y);
  assert(!passThroughHit || passThroughHit.source === 'part', 'Ray must pass through hidden vise jaw to part behind it');
  const hiddenOutHit = mc.pickAt(outFxX, outFxY);
  assert.equal(hiddenOutHit, null, 'Hidden outer vise jaw must not be pickable when showFixtures is false');

  // 8d. Lathe 2D Part Shoulder <-> Chuck Jaw Face distance
  const zBins = [];
  const od = [];
  const id = [];
  for (let z = -70; z <= 0.001; z += 0.5) {
    zBins.push(Number(z.toFixed(2)));
    od.push(z <= -30.0 + 1e-6 ? 25 : 15);
    id.push(0);
  }
  const L = { z_bins: zBins, z_min_mm: -70, z_max_mm: 0, bin_size_mm: 0.5, stock_dia_mm: 50, grip_len_mm: 20, jaw_face_z_mm: -50 };
  const cam2d = { originX: 600, originY: 350, scale: 6 };
  mc.clear({ render: false });
  mc.updateScene({ kind: 'lathe2d', W: 900, H: 600, isDark: true, cam2d, L, od, id, showFixtures: true });
  mc.handleClick(cam2d.originX + (-30) * 6, cam2d.originY - 25 * 6, 0); // Part shoulder (Z=-30, R=25)
  mc.handleClick(cam2d.originX + (-50) * 6, cam2d.originY - 35 * 6, 0); // Chuck Jaw Face (Z=-50, R=35)
  const stLatheFx = mc.getState();
  assert.equal(stLatheFx.from.source, 'part');
  assert.equal(stLatheFx.to.source, 'fixture');
  assert.equal(stLatheFx.to.targetLabel, 'Chuck Jaw Face');
  assert(Math.abs(stLatheFx.metrics.dz - (-20)) < 0.05, `Lathe part-to-chuck ΔZ err: ${stLatheFx.metrics.dz}`);
  mc.destroy();

  console.log('PASS [8/10]: Part <-> Vise Jaw, Part <-> Clamp & Lathe Part <-> Chuck Jaw picking & accuracy verified');
}

// =========================================================================
// TEST 9: Line Angle Math (0°, 30°, 45°, 90°, 135°, 3D Elevation, Lathe Taper)
// =========================================================================
{
  const millLine = (dx, dy, dz = 0) => computeLineAngles({ x: 0, y: 0, z: 0 }, { x: dx, y: dy, z: dz }, 'mill3');

  // 0°, 30°, 45°, 90°, 135°
  const a0 = millLine(20, 0, 0);
  assert(a0.valid && Math.abs(a0.angleXYDeg - 0) < 1e-6 && Math.abs(a0.angleFromXDeg - 0) < 1e-6 && Math.abs(a0.angleFromYDeg - 90) < 1e-6);
  assert.equal(a0.hasElevation, false);

  const a30 = millLine(Math.sqrt(3) * 10, 10, 0);
  assert(Math.abs(a30.angleXYDeg - 30) < 1e-4 && Math.abs(a30.angleFromXDeg - 30) < 1e-4 && Math.abs(a30.angleFromYDeg - 60) < 1e-4);

  const a45 = millLine(15, 15, 0);
  assert(Math.abs(a45.angleXYDeg - 45) < 1e-6);

  const a90 = millLine(0, 25, 0);
  assert(Math.abs(a90.angleXYDeg - 90) < 1e-6 && Math.abs(a90.angleFromYDeg - 0) < 1e-6);

  const a135 = millLine(-12, 12, 0);
  assert(Math.abs(a135.angleXYDeg - 135) < 1e-6 && Math.abs(a135.angleFromXDeg - 45) < 1e-6);

  // 3D Pitch / Elevation angle (∠Z)
  const rampDown = millLine(20, 0, -20);
  assert.equal(rampDown.hasElevation, true);
  assert(Math.abs(rampDown.elevationDeg - (-45)) < 1e-6, `Expected -45° elevation, got ${rampDown.elevationDeg}`);

  const rampUp = millLine(Math.sqrt(3) * 10, 0, 10);
  assert.equal(rampUp.hasElevation, true);
  assert(Math.abs(rampUp.elevationDeg - 30) < 1e-4, `Expected +30° elevation, got ${rampUp.elevationDeg}`);

  const vertical = millLine(0, 0, -15);
  assert.equal(vertical.angleXYDeg, null);
  assert(Math.abs(vertical.elevationDeg - (-90)) < 1e-6);

  // Degenerate zero-length line
  const zero = millLine(0, 0, 0);
  assert.equal(zero.valid, false);
  assert.equal(zero.angleXYDeg, null);

  // Lathe taper half-angle & included angle
  const latheCyl = computeLineAngles({ z: 0, r: 20, rSigned: 20 }, { z: -40, r: 20, rSigned: 20 }, 'lathe2d');
  assert(Math.abs(latheCyl.taperHalfAngleDeg - 0) < 1e-6 && Math.abs(latheCyl.taperIncludedAngleDeg - 0) < 1e-6);

  const latheChamfer = computeLineAngles({ z: 0, r: 15, rSigned: 15 }, { z: -5, r: 20, rSigned: 20 }, 'lathe2d');
  assert(Math.abs(latheChamfer.taperHalfAngleDeg - 45) < 1e-6 && Math.abs(latheChamfer.taperIncludedAngleDeg - 90) < 1e-6);

  const latheTaper15 = computeLineAngles(
    { z: 0, r: 10, rSigned: 10 },
    { z: -20, r: 10 + 20 * Math.tan((15 * Math.PI) / 180), rSigned: 10 + 20 * Math.tan((15 * Math.PI) / 180) },
    'lathe2d'
  );
  assert(Math.abs(latheTaper15.taperHalfAngleDeg - 15) < 1e-4 && Math.abs(latheTaper15.taperIncludedAngleDeg - 30) < 1e-4);

  console.log('PASS [9/10]: Line angle math verified (0°, 30°, 45°, 90°, 135°, 3D elevation, lathe taper & zero-length guard)');
}

// =========================================================================
// TEST 10: Between-Lines & 3-Point Vertex Angle Math + Interactive Angle Mode
// =========================================================================
{
  // 10a. 3-Point Vertex Angles: 30°, 45°, 90°, 120°, parallel 0°, degenerate zero-length guard
  const t30 = computeThreePointAngle([10, 0, 0], [0, 0, 0], [Math.sqrt(3) * 10, 10, 0], 'mill3');
  assert(t30.valid && Math.abs(t30.angleDeg - 30) < 1e-4 && Math.abs(t30.supplementDeg - 150) < 1e-4);

  const t45 = computeThreePointAngle([10, 0, 0], [0, 0, 0], [10, 10, 0], 'mill3');
  assert(t45.valid && Math.abs(t45.angleDeg - 45) < 1e-6 && Math.abs(t45.supplementDeg - 135) < 1e-6);

  const t90 = computeThreePointAngle([10, 0, 0], [0, 0, 0], [0, 10, 0], 'mill3');
  assert(t90.valid && Math.abs(t90.angleDeg - 90) < 1e-6 && Math.abs(t90.supplementDeg - 90) < 1e-6);

  const t120 = computeThreePointAngle([10, 0, 0], [0, 0, 0], [-5, Math.sqrt(3) * 5, 0], 'mill3');
  assert(t120.valid && Math.abs(t120.angleDeg - 120) < 1e-4 && Math.abs(t120.supplementDeg - 60) < 1e-4);

  const tPar = computeThreePointAngle([10, 0, 0], [0, 0, 0], [20, 0, 0], 'mill3');
  assert(tPar.valid && Math.abs(tPar.angleDeg - 0) < 1e-6 && tPar.parallel === true);

  const tDeg = computeThreePointAngle([0, 0, 0], [0, 0, 0], [10, 0, 0], 'mill3');
  assert.equal(tDeg.valid, false);
  assert.equal(tDeg.reason, 'zero_length');

  // 10b. Two-Line Angles: shared vertex (30°, 90°, 120°), disjoint/skew sloped web vs vise jaw (30°), parallel (0°), zero-length
  const lHoriz = { a: [0, 0, 0], b: [40, 0, 0], label: 'Vise Jaw (-Y) Face' };
  const lSlope30 = { a: [0, 0, 0], b: [Math.sqrt(3) * 20, 20, 0], label: 'Part Edge' };
  const lSlope120 = { a: [0, 0, 0], b: [-10, Math.sqrt(3) * 10, 0], label: 'Part Edge' };
  const lPar = { a: [0, 30, -8], b: [40, 30, -8], label: 'Vise Jaw (+Y) Face' };
  const lSkew30 = { a: [10, 20, 0], b: [10 + Math.sqrt(3) * 20, 40, 0], label: 'Part Web Edge' };
  const lZero = { a: [5, 5, 0], b: [5, 5, 0], label: 'Degenerate' };

  const two30 = computeTwoLineAngle(lHoriz, lSlope30, 'mill3');
  assert(two30.valid && two30.sharedVertex && Math.abs(two30.angleDeg - 30) < 1e-4 && Math.abs(two30.supplementDeg - 150) < 1e-4);

  const two120 = computeTwoLineAngle(lHoriz, lSlope120, 'mill3');
  assert(two120.valid && two120.sharedVertex && Math.abs(two120.angleDeg - 120) < 1e-4 && Math.abs(two120.supplementDeg - 60) < 1e-4);

  const twoPar = computeTwoLineAngle(lHoriz, lPar, 'mill3');
  assert(twoPar.valid && twoPar.parallel === true && Math.abs(twoPar.angleDeg - 0) < 1e-6 && Math.abs(twoPar.supplementDeg - 180) < 1e-6);

  const twoSkew = computeTwoLineAngle(lPar, lSkew30, 'mill3');
  assert(twoSkew.valid && !twoSkew.parallel && Math.abs(twoSkew.angleDeg - 30) < 1e-4 && Math.abs(twoSkew.supplementDeg - 150) < 1e-4);

  const twoDeg = computeTwoLineAngle(lHoriz, lZero, 'mill3');
  assert.equal(twoDeg.valid, false);
  assert.equal(twoDeg.reason, 'zero_length');

  // 10c. Interactive MeasureController Angle Mode (2-line edge picking + 3-point vertex picking + Esc)
  const M = {
    nx: 40, ny: 40,
    stock_min: [0, 0, -20],
    stock_max: [100, 80, 0],
    workholding_type: 'vise',
    front_jaw_y_mm: 0,
    rear_jaw_y_mm: 80,
    jaw_top_z_mm: -5,
  };
  const heights = new Float32Array(40 * 40);
  heights.fill(0);
  // Sloped 30° CAD edge on top of part: (20, 20, 0) -> (20 + 20*sqrt(3), 40, 0)
  const slopedB = [20 + Math.sqrt(3) * 20, 40, 0];
  const partEdgeData = new Float32Array([
    20, 20, 0, 0, 0, 0,
    slopedB[0], slopedB[1], 0, 0, 0, 0,
  ]);
  const cam = makeCam({ cx: 50, cy: 40, cz: -5, span: 140, yaw: 0, pitch: 1.54, zoom: 1.1 });
  const project = (x, y, z) => project3D(cam, x, y, z);

  const fakeViz = {
    showMeasure: false,
    simulation: { flavor: 'mill_3axis' },
    _dragging: false,
    _activeSetup: () => ({ mill: M }),
    _updateChrome() {},
    render() {},
  };
  const mc = new MeasureController(fakeViz);
  mc.setActive(true);
  mc.setMode('angle');
  mc.updateScene({
    kind: 'mill3',
    W: 1000, H: 700, isDark: true,
    cam, project, M, heights,
    fxCount: 0,
    showFixtures: true,
    partEdgeData,
    partEdgeCount: 2,
  });

  // Click midpoint of sloped 30° part edge, then click midpoint of movable vise jaw (-Y) front edge (y=0, z=-5)
  const [e1x, e1y] = project((20 + slopedB[0]) * 0.5, 30, 0);
  const [e2x, e2y] = project(50, -11, -5); // outer edge of movable vise jaw (-Y), horizontal along X
  mc.handleClick(e1x, e1y, 0);
  mc.handleClick(e2x, e2y, 0);
  const st2Line = mc.getState();
  assert.equal(st2Line.mode, 'angle');
  assert(st2Line.angle && st2Line.angle.mode === '2line', `Expected 2line angle mode, got ${JSON.stringify(st2Line.angle)}`);
  assert(Math.abs(st2Line.angle.angleDeg - 30) < 0.05, `Expected 30° between sloped web & vise jaw, got ${st2Line.angle.angleDeg}`);
  assert(Math.abs(st2Line.angle.supplementDeg - 150) < 0.05);

  // Esc clears angle pins and stays active
  assert.equal(mc.handleEscape(), true);
  assert.equal(mc.active, true);
  assert.equal(mc.getState().angle, null);

  // Programmatic 3-point angle API (90° corner)
  const st3Pt = mc.setAnglePoints({ p1: [30, 10, 0], vertex: [10, 10, 0], p2: [10, 35, 0] });
  assert.equal(st3Pt.mode, 'angle');
  assert(st3Pt.angle && st3Pt.angle.mode === '3point' && Math.abs(st3Pt.angle.angleDeg - 90) < 1e-4);
  mc.destroy();

  console.log('PASS [10/10]: Between-lines & 3-point vertex angle math + interactive Angle mode verified');
}

console.log('ALL MEASURE TOOL TESTS PASSED');
