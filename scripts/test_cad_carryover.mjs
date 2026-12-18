#!/usr/bin/env node
/**
 * Unit tests for 2.5D CAD Solid mesh builder carryover fixes in web/clearnc-cad.js:
 *  1. Preserving Op 1 inherited_outer when Op 2 has its own outer_profile (boss/step)
 *  2. Multi-tier inherited_outers composed with Op 2 outer_profile
 *  3. Multiple distinct outer_profile contours in a single setup (stepped silhouette + rough/finish merge)
 *  4. Partial-side outer_profile trims sharing edges with stock (exact 2D intersection & difference shoulders)
 *  5. Same-side reclamp (+Z -> +Z) with inherited_same_side: true (top-down outer, pockets, holes, slots)
 *  6. Partial-depth inherited_z_split shoulder preserved in Op 2 after facing to Z=0
 *  7. Full backward compatibility with existing CadMillModel payloads (no new optional fields)
 */

import assert from 'node:assert/strict';
import {
  buildCadMillMesh,
  evaluateCadMillState,
  intersectPolygons2D,
  polygonSignedArea,
} from '../web/clearnc-cad.js';

function assertClose(actual, expected, tol, label) {
  assert.ok(
    Math.abs(actual - expected) <= tol,
    `${label}: expected ${expected} ± ${tol}, got ${actual}`
  );
}

/**
 * Inspect built mesh triangles (stride 9: x,y,z, nx,ny,nz, r,g,b; 3 verts = 27 floats/tri).
 * Verifies zero NaN/Infinity values and returns helper queries on horizontal faces & Z bands.
 */
function inspectMesh(mesh) {
  assert.ok(mesh && mesh.triData instanceof Float32Array, 'triData should be Float32Array');
  assert.ok(mesh.triCount > 0, 'mesh should contain triangles');
  assert.equal(mesh.triData.length, mesh.triCount * 9, 'triData length matches triCount * 9');
  assert.equal(mesh.triCount % 3, 0, 'triCount must be divisible by 3');

  const d = mesh.triData;
  for (let i = 0; i < d.length; i++) {
    assert.ok(Number.isFinite(d[i]), `mesh triData[${i}] must be finite, got ${d[i]}`);
  }
  const ed = mesh.edgeData;
  for (let i = 0; i < ed.length; i++) {
    assert.ok(Number.isFinite(ed[i]), `mesh edgeData[${i}] must be finite, got ${ed[i]}`);
  }

  const tris = [];
  for (let i = 0; i < d.length; i += 27) {
    const ax = d[i], ay = d[i + 1], az = d[i + 2];
    const nax = d[i + 3], nay = d[i + 4], naz = d[i + 5];
    const bx = d[i + 9], by = d[i + 10], bz = d[i + 11];
    const cx = d[i + 18], cy = d[i + 19], cz = d[i + 20];
    const ux = bx - ax, uy = by - ay, uz = bz - az;
    const vx = cx - ax, vy = cy - ay, vz = cz - az;
    const wx = uy * vz - uz * vy;
    const wy = uz * vx - ux * vz;
    const wz = ux * vy - uy * vx;
    const area = 0.5 * Math.hypot(wx, wy, wz);
    tris.push({ ax, ay, az, bx, by, bz, cx, cy, cz, nx: nax, ny: nay, nz: naz, area });
  }

  function horizontalFaceStats(zTarget, nzSign, zTol = 0.05) {
    let area = 0;
    let count = 0;
    let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
    for (const t of tris) {
      if (
        Math.abs(t.az - zTarget) <= zTol &&
        Math.abs(t.bz - zTarget) <= zTol &&
        Math.abs(t.cz - zTarget) <= zTol &&
        (nzSign > 0 ? t.nz > 0.9 : t.nz < -0.9)
      ) {
        area += t.area;
        count++;
        for (const [x, y] of [[t.ax, t.ay], [t.bx, t.by], [t.cx, t.cy]]) {
          if (x < xMin) xMin = x;
          if (x > xMax) xMax = x;
          if (y < yMin) yMin = y;
          if (y > yMax) yMax = y;
        }
      }
    }
    return { count, area, xMin, xMax, yMin, yMax };
  }

  function verticalWallBoundsAtZ(zMid) {
    let xMin = Infinity, xMax = -Infinity, yMin = Infinity, yMax = -Infinity;
    let count = 0;
    for (const t of tris) {
      if (Math.abs(t.nz) > 0.2) continue;
      const zLo = Math.min(t.az, t.bz, t.cz);
      const zHi = Math.max(t.az, t.bz, t.cz);
      if (zLo <= zMid + 0.05 && zHi >= zMid - 0.05) {
        count++;
        for (const [x, y] of [[t.ax, t.ay], [t.bx, t.by], [t.cx, t.cy]]) {
          if (x < xMin) xMin = x;
          if (x > xMax) xMax = x;
          if (y < yMin) yMin = y;
          if (y > yMax) yMax = y;
        }
      }
    }
    return { count, xMin, xMax, yMin, yMax };
  }

  return { tris, horizontalFaceStats, verticalWallBoundsAtZ };
}

function makeM(stockMin, stockMax) {
  return { stock_min: stockMin, stock_max: stockMax };
}

let passed = 0;
function test(name, fn) {
  fn();
  passed++;
  console.log(`PASS: ${name}`);
}

// ---------------------------------------------------------------------------
// 1. Op 2 has its own boss profile_outside + Op 1 inherited_outer
// ---------------------------------------------------------------------------
test('Op 2 boss outer_profile preserves Op 1 inherited_outer + shoulder hole', () => {
  const stockMin = [-60, -45, -20];
  const stockMax = [60, 45, 0];
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    inherited_outer: { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 },
    inherited_z_split: 0.0,
    events: [
      {
        kind: 'outer_profile',
        at_segment: 5,
        contour: { shape: 'rect', cx: 0, cy: 0, w: 40, h: 40, corner_rad: 0 },
        z_top: 0,
        z_bottom: -6,
        wall_alw: 0,
      },
      // Hole drilled on the z=-6 shoulder (outside 40x40 boss, inside 100x80 base)
      {
        kind: 'hole',
        at_segment: 10,
        x: 35,
        y: 0,
        z_top: -6,
        depth: 14,
        dia: 10,
        hole_kind: 'drill',
        tip_angle_deg: 180,
      },
    ],
  };

  const state = evaluateCadMillState(cad, makeM(stockMin, stockMax), 100);
  assert.equal(state.outerBands.length, 2, 'Expected 2 stacked outer bands (Op 1 base + Op 2 boss)');
  assertClose(state.outerBands[0].zBot, -20, 0.01, 'lower band zBot');
  assertClose(state.outerBands[0].zTop, -6, 0.01, 'lower band zTop');
  assertClose(state.outerBands[1].zBot, -6, 0.01, 'upper band zBot');
  assertClose(state.outerBands[1].zTop, 0, 0.01, 'upper band zTop');

  const mesh = buildCadMillMesh(cad, makeM(stockMin, stockMax), 100);
  const info = inspectMesh(mesh);

  // Top face at z=0 is strictly the 40x40 boss (area 1600, hole is on z=-6 shoulder so NOT punched here)
  const top = info.horizontalFaceStats(0, +1);
  assertClose(top.xMin, -20, 0.05, 'boss top xMin');
  assertClose(top.xMax, 20, 0.05, 'boss top xMax');
  assertClose(top.yMin, -20, 0.05, 'boss top yMin');
  assertClose(top.yMax, 20, 0.05, 'boss top yMax');
  assertClose(top.area, 1600, 1.0, 'boss top area');

  // Upward shoulder at z=-6 is (100x80 - 40x40 - Ø10 hole) = 8000 - 1600 - 78.54 = 6321.46
  const shoulder = info.horizontalFaceStats(-6, +1);
  assertClose(shoulder.xMin, -50, 0.05, 'Op 1 base shoulder xMin');
  assertClose(shoulder.xMax, 50, 0.05, 'Op 1 base shoulder xMax');
  assertClose(shoulder.yMin, -40, 0.05, 'Op 1 base shoulder yMin');
  assertClose(shoulder.yMax, 40, 0.05, 'Op 1 base shoulder yMax');
  const holeArea = Math.PI * 25;
  assertClose(shoulder.area, 8000 - 1600 - holeArea, 3.0, 'shoulder area with Ø10 hole');

  // Bottom face at z=-20 is Op 1's 100x80 silhouette minus through-hole
  const bot = info.horizontalFaceStats(-20, -1);
  assertClose(bot.xMin, -50, 0.05, 'Op 1 bottom xMin');
  assertClose(bot.xMax, 50, 0.05, 'Op 1 bottom xMax');
  assertClose(bot.area, 8000 - holeArea, 3.0, 'Op 1 bottom area');

  // Side walls at z=-13 span Op 1's 100x80; at z=-3 span Op 2's 40x40
  const lowerWall = info.verticalWallBoundsAtZ(-13);
  assertClose(lowerWall.xMax, 50, 0.05, 'lower wall preserves Op 1 xMax');
  assertClose(lowerWall.yMax, 40, 0.05, 'lower wall preserves Op 1 yMax');
  const upperWall = info.verticalWallBoundsAtZ(-3);
  assertClose(upperWall.xMax, 20, 0.05, 'upper wall matches Op 2 boss xMax');
  assertClose(upperWall.yMax, 20, 0.05, 'upper wall matches Op 2 boss yMax');
});

// ---------------------------------------------------------------------------
// 2. Multi-tier inherited_outers (Op 1 stepped boss flipped) + Op 2 top boss
// ---------------------------------------------------------------------------
test('Multi-tier inherited_outers composes cleanly with Op 2 outer_profile', () => {
  const stockMin = [-60, -45, -20];
  const stockMax = [60, 45, 0];
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    inherited_outer: { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 },
    inherited_outers: [
      { contour: { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 }, z_bottom: -20, z_top: 0 },
      { contour: { shape: 'rect', cx: 0, cy: 0, w: 50, h: 40, corner_rad: 0 }, z_bottom: -20, z_top: -14 },
    ],
    inherited_z_split: 0.0,
    events: [
      {
        kind: 'outer_profile',
        at_segment: 5,
        contour: { shape: 'rect', cx: 0, cy: 0, w: 30, h: 30, corner_rad: 0 },
        z_top: 0,
        z_bottom: -5,
        wall_alw: 0,
      },
    ],
  };

  const state = evaluateCadMillState(cad, makeM(stockMin, stockMax), 50);
  assert.equal(state.outerBands.length, 3, 'Expected 3 tiers: bottom boss, middle flange, top boss');

  const mesh = buildCadMillMesh(cad, makeM(stockMin, stockMax), 50);
  const info = inspectMesh(mesh);

  // Bottom face: flipped Op 1 boss (50x40 = 2000)
  assertClose(info.horizontalFaceStats(-20, -1).area, 2000, 1.0, 'flipped bottom boss area');
  // Downward overhang at z=-14: 100x80 - 50x40 = 6000
  assertClose(info.horizontalFaceStats(-14, -1).area, 6000, 1.0, 'downward flange overhang area');
  // Upward shoulder at z=-5: 100x80 - 30x30 = 7100
  assertClose(info.horizontalFaceStats(-5, +1).area, 7100, 1.0, 'upward flange shoulder area');
  // Top face at z=0: Op 2 boss (30x30 = 900)
  assertClose(info.horizontalFaceStats(0, +1).area, 900, 1.0, 'top Op 2 boss area');
});

// ---------------------------------------------------------------------------
// 3. Single setup with TWO distinct outer_profile contours at different Z depths
// ---------------------------------------------------------------------------
test('Single setup with two distinct outer_profile contours renders stepped silhouette', () => {
  const stockMin = [-60, -45, -20];
  const stockMax = [60, 45, 0];
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    events: [
      // Rough + finish of full perimeter (same contour -> must merge into 1 tier!)
      {
        kind: 'outer_profile',
        at_segment: 2,
        contour: { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 },
        z_top: 0,
        z_bottom: -16,
        wall_alw: 0.5,
      },
      {
        kind: 'outer_profile',
        at_segment: 4,
        contour: { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 },
        z_top: 0,
        z_bottom: -16,
        wall_alw: 0.0,
      },
      // Shallower distinct boss contour in the SAME setup
      {
        kind: 'outer_profile',
        at_segment: 8,
        contour: { shape: 'rect', cx: 0, cy: 0, w: 44, h: 34, corner_rad: 0 },
        z_top: 0,
        z_bottom: -6,
        wall_alw: 0.0,
      },
    ],
  };

  const state = evaluateCadMillState(cad, makeM(stockMin, stockMax), 100);
  assert.equal(state.outerBands.length, 3, 'Expected carrier tab + base profile + upper boss');
  assert.equal(state.hasCarrierTab, true, 'Carrier tab flag stays true for Op 1');

  const mesh = buildCadMillMesh(cad, makeM(stockMin, stockMax), 100);
  const info = inspectMesh(mesh);

  // Carrier tab bottom at z=-20: 120x90 = 10800
  assertClose(info.horizontalFaceStats(-20, -1).area, 10800, 1.0, 'carrier tab bottom area');
  // Carrier tab shoulder at z=-16: 120x90 - 100x80 = 2800
  assertClose(info.horizontalFaceStats(-16, +1).area, 2800, 1.0, 'carrier tab shoulder area');
  // Mid-tier step shoulder at z=-6: 100x80 - 44x34 = 6504
  assertClose(info.horizontalFaceStats(-6, +1).area, 8000 - 44 * 34, 1.0, 'boss step shoulder area');
  // Top boss face at z=0: 44x34 = 1496
  assertClose(info.horizontalFaceStats(0, +1).area, 44 * 34, 1.0, 'top boss area');
});

// ---------------------------------------------------------------------------
// 4. Partial-side outer_profile trims sharing edges with stock (shared-edge difference)
// ---------------------------------------------------------------------------
test('Partial-side outer_profile trims compose via exact 2D intersection & shared-edge subtraction', () => {
  const stockMin = [-50, -40, -20];
  const stockMax = [50, 40, 0];
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    events: [
      // Left side trim: x in [-42..50], y full [-40..40], down to z=-10
      {
        kind: 'outer_profile',
        at_segment: 2,
        contour: { shape: 'rect', cx: 4, cy: 0, w: 92, h: 80, corner_rad: 0 },
        z_top: 0,
        z_bottom: -10,
        wall_alw: 0,
      },
      // Front side trim: x full [-50..50], y in [-30..40], down to z=-6
      {
        kind: 'outer_profile',
        at_segment: 4,
        contour: { shape: 'rect', cx: 0, cy: 5, w: 100, h: 70, corner_rad: 0 },
        z_top: 0,
        z_bottom: -6,
        wall_alw: 0,
      },
    ],
  };

  const mesh = buildCadMillMesh(cad, makeM(stockMin, stockMax), 100);
  const info = inspectMesh(mesh);

  // Top face at z=0: intersection [-42..50] x [-30..40] = 92 * 70 = 6440
  const top = info.horizontalFaceStats(0, +1);
  assertClose(top.xMin, -42, 0.05, 'top xMin after left trim');
  assertClose(top.xMax, 50, 0.05, 'top xMax');
  assertClose(top.yMin, -30, 0.05, 'top yMin after front trim');
  assertClose(top.yMax, 40, 0.05, 'top yMax');
  assertClose(top.area, 92 * 70, 1.0, 'top intersected area');

  // Step at z=-6: [-42..50]x[-40..40] \ [-42..50]x[-30..40] = 92 * 10 = 920
  assertClose(info.horizontalFaceStats(-6, +1).area, 920, 1.0, 'front-trim shoulder area at z=-6');
  // Step at z=-10: [-50..50]x[-40..40] \ [-42..50]x[-40..40] = 8 * 80 = 640
  assertClose(info.horizontalFaceStats(-10, +1).area, 640, 1.0, 'left-trim shoulder area at z=-10');
  // Bottom at z=-20: full stock 100 * 80 = 8000
  assertClose(info.horizontalFaceStats(-20, -1).area, 8000, 1.0, 'bottom full stock area');
});

// ---------------------------------------------------------------------------
// 5. Same-side reclamp (+Z -> +Z) with inherited_same_side: true
// ---------------------------------------------------------------------------
test('Same-side +Z -> +Z reclamp keeps outer, pockets, holes & slots oriented top-down', () => {
  const stockMin = [-60, -45, -20];
  const stockMax = [60, 45, 0];
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    inherited_same_side: true,
    inherited_outer: { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 },
    inherited_z_split: -12.0, // Top-down from Z=0 to Z=-12; raw tab [-20..-12] at bottom
    inherited_bottom_pockets: [
      // Same-side blind pocket emitted in inherited_bottom_pockets with top-down [z_bottom, z_top]
      {
        boundary: { shape: 'rect', cx: 0, cy: 0, w: 30, h: 20, corner_rad: 0 },
        islands: [],
        z_bottom: -6.0,
        z_top: 0.0,
      },
    ],
    inherited_blind_holes: [
      { x: 25, y: 15, dia: 10, z_top: 0.0, depth: 8.0 },
    ],
    inherited_through_holes: [
      { x: 25, y: -15, dia: 8 },
    ],
    inherited_through_pockets: [
      {
        boundary: { shape: 'rect', cx: -25, cy: 0, w: 10, h: 20, corner_rad: 0 },
        islands: [],
        z_bottom: -20.0,
        z_top: 0.0,
      },
    ],
    events: [],
  };

  const state = evaluateCadMillState(cad, makeM(stockMin, stockMax), 0);
  assert.equal(state.isSameSide, true);
  assert.equal(state.outerBands.length, 2, 'Expected bottom stock tab + top machined outer');
  assert.equal(state.outerBands[0].isMachined, false, 'Lower band [-20..-12] is raw carrier tab');
  assert.equal(state.outerBands[1].isMachined, true, 'Upper band [-12..0] is inherited outer');
  assert.equal(state.inheritedBottomPockets.length, 0, 'Same-side pockets must NOT be placed on underside');
  assert.equal(state.pocketEntries.length, 1, 'Same-side blind pocket routed to top-down pocketEntries');
  assert.equal(state.holeMeshList.length, 1, 'Same-side blind hole routed to top-down holeMeshList');
  assert.equal(state.inheritedThroughPockets.length, 1);
  assert.equal(state.inheritedThroughPockets[0].capped, false, 'Same-side through-pocket must not be capped');

  const mesh = buildCadMillMesh(cad, makeM(stockMin, stockMax), 0);
  const info = inspectMesh(mesh);

  // Top face at z=0: 100x80 (8000) - pocket (600) - through-slot (200) - blind hole (pi*25) - through hole (pi*16)
  const expectedTop = 8000 - 600 - 200 - Math.PI * 25 - Math.PI * 16;
  assertClose(info.horizontalFaceStats(0, +1).area, expectedTop, 4.0, 'same-side top face area');

  // Blind pocket floor at z=-6 faces UPWARD (+Z), area = 30 * 20 = 600
  assertClose(info.horizontalFaceStats(-6, +1).area, 600, 1.0, 'same-side blind pocket floor (+Z)');

  // Carrier tab upward shoulder at z=-12: 120x90 - 100x80 = 2800
  assertClose(info.horizontalFaceStats(-12, +1).area, 2800, 1.0, 'same-side carrier tab shoulder (+Z)');

  // Bottom face at z=-20: 120x90 (10800) - through-slot (200) - through-hole (pi*16) (blind pocket & blind hole do NOT pierce bottom!)
  const expectedBot = 10800 - 200 - Math.PI * 16;
  assertClose(info.horizontalFaceStats(-20, -1).area, expectedBot, 4.0, 'same-side bottom face area');
});

// ---------------------------------------------------------------------------
// 6. Partial-depth inherited_z_split shoulder preserved cleanly in Op 2
// ---------------------------------------------------------------------------
test('Partial-depth inherited_z_split shoulder preserved in Op 2 before and after facing to Z=0', () => {
  const stockMin = [-60, -45, -20];
  const stockMax = [60, 45, 2];
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    inherited_outer: { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 },
    inherited_z_split: -10.0, // Op 1 only profiled 10mm deep on a 20mm part!
    inherited_through_pockets: [
      {
        boundary: { shape: 'rect', cx: 0, cy: 0, w: 20, h: 10, corner_rad: 0 },
        islands: [],
        z_bottom: -20.0,
        z_top: 0.0,
      },
    ],
    events: [
      { kind: 'face', at_segment: 5, z_new: 0.0 },
    ],
  };

  // Before facing (fullCount = 0, zTop = +2.0)
  const statePre = evaluateCadMillState(cad, makeM(stockMin, stockMax), 0);
  assert.equal(statePre.outerBands.length, 2);
  assertClose(statePre.outerBands[0].zTop, -10.0, 0.01, 'pre-face split at -10');
  assert.equal(statePre.inheritedThroughPockets[0].capped, true, 'through-slot capped under unfaced +2mm cap');

  const infoPre = inspectMesh(buildCadMillMesh(cad, makeM(stockMin, stockMax), 0));
  assertClose(infoPre.horizontalFaceStats(2, +1).area, 10800, 1.0, 'pre-face raw top cap');
  assertClose(infoPre.horizontalFaceStats(-10, -1).area, 2800, 1.0, 'pre-face downward shoulder at z=-10');
  assertClose(infoPre.horizontalFaceStats(-20, -1).area, 8000 - 200, 1.0, 'pre-face bottom Op 1 silhouette minus slot');

  // After facing to Z=0 (fullCount = 10, zTop = 0.0)
  const statePost = evaluateCadMillState(cad, makeM(stockMin, stockMax), 10);
  assert.equal(statePost.outerBands.length, 2, 'Partial-depth shoulder MUST remain after facing to Z=0');
  assertClose(statePost.outerBands[0].zTop, -10.0, 0.01, 'post-face split still at -10');
  assert.equal(statePost.inheritedThroughPockets[0].capped, false, 'through-slot breaks open once faced to Z=0');

  const infoPost = inspectMesh(buildCadMillMesh(cad, makeM(stockMin, stockMax), 10));
  assertClose(infoPost.horizontalFaceStats(0, +1).area, 10800 - 200, 1.0, 'post-face top face (unprofiled stock minus open slot)');
  assertClose(infoPost.horizontalFaceStats(-10, -1).area, 2800, 1.0, 'post-face downward shoulder preserved at z=-10');
  assertClose(infoPost.horizontalFaceStats(-20, -1).area, 8000 - 200, 1.0, 'post-face bottom Op 1 silhouette');
});

// ---------------------------------------------------------------------------
// 7. Backward compatibility with legacy CadMillModel payloads (no new fields)
// ---------------------------------------------------------------------------
test('Backward compatibility with legacy Op 2 CadMillModel payloads', () => {
  const stockMin = [-60, -45, -20];
  const stockMax = [60, 45, 2];
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    inherited_outer: { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 },
    inherited_z_split: 0.0,
    inherited_bottom_pockets: [
      {
        boundary: { shape: 'rect', cx: -20, cy: 0, w: 20, h: 20, corner_rad: 0 },
        islands: [],
        z_bottom: -20.0,
        z_top: -12.0,
      },
    ],
    inherited_through_holes: [{ x: 25, y: 0, dia: 16 }],
    events: [{ kind: 'face', at_segment: 5, z_new: 0.0 }],
  };

  // Pre-face
  const stPre = evaluateCadMillState(cad, makeM(stockMin, stockMax), 0);
  assert.equal(stPre.hasUnfacedCapOverInherited, true);
  assert.ok(stPre.inheritedLowerLoop && stPre.inheritedLowerLoop.length >= 4);
  const infoPre = inspectMesh(buildCadMillMesh(cad, makeM(stockMin, stockMax), 0));
  assertClose(infoPre.horizontalFaceStats(0, -1).area, 2800, 1.0, 'legacy pre-face overhang at z=0');

  // Post-face
  const stPost = evaluateCadMillState(cad, makeM(stockMin, stockMax), 10);
  assert.equal(stPost.hasUnfacedCapOverInherited, false);
  assert.equal(stPost.outerBands.length, 1);
  const infoPost = inspectMesh(buildCadMillMesh(cad, makeM(stockMin, stockMax), 10));
  const holeArea = Math.PI * 64;
  assertClose(infoPost.horizontalFaceStats(0, +1).area, 8000 - holeArea, 4.0, 'legacy post-face top area');
  assertClose(infoPost.horizontalFaceStats(-12, -1).area, 400, 1.0, 'legacy underside blind pocket ceiling (-Z)');
  assertClose(infoPost.horizontalFaceStats(-20, -1).area, 8000 - 400 - holeArea, 4.0, 'legacy bottom face area');
});

// ---------------------------------------------------------------------------
// 8. Non-convex L-bracket polygon intersection + stepped Op 2 cut
// ---------------------------------------------------------------------------
test('Non-convex L-bracket inherited_outer composed with Op 2 step outer_profile', () => {
  const stockMin = [-60, -60, -20];
  const stockMax = [60, 60, 0];
  // L-bracket covering [-50..50]x[-50..50] minus top-right quadrant [0..50]x[0..50] (area = 7500)
  const lPts = [
    [-50, -50],
    [50, -50],
    [50, 0],
    [0, 0],
    [0, 50],
    [-50, 50],
  ];
  // Op 2 profiles top left wing [-50..0]x[-50..50] down to z=-8 (area = 5000, shares left/top/bottom edges!)
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    inherited_outer: { shape: 'polygon', pts: lPts },
    inherited_z_split: 0.0,
    events: [
      {
        kind: 'outer_profile',
        at_segment: 3,
        contour: { shape: 'rect', cx: -25, cy: 0, w: 50, h: 100, corner_rad: 0 },
        z_top: 0,
        z_bottom: -8,
        wall_alw: 0,
      },
    ],
  };

  const clipped = intersectPolygons2D(lPts, [[-50, -50], [0, -50], [0, 50], [-50, 50]]);
  assertClose(Math.abs(polygonSignedArea(clipped)), 5000, 1.0, 'L-bracket ∩ wing area');

  const mesh = buildCadMillMesh(cad, makeM(stockMin, stockMax), 10);
  const info = inspectMesh(mesh);
  assertClose(info.horizontalFaceStats(0, +1).area, 5000, 1.0, 'L-bracket upper wing top area');
  assertClose(info.horizontalFaceStats(-8, +1).area, 2500, 1.0, 'L-bracket lower foot step shoulder area');
  assertClose(info.horizontalFaceStats(-20, -1).area, 7500, 1.0, 'L-bracket bottom face area');
});

// ---------------------------------------------------------------------------
// 9. Per-tier edge_break isolation + same-side facing depth clamping
// ---------------------------------------------------------------------------
test('Per-tier edge_break stays on matched contour and same-side facing trims blind hole depth', () => {
  const stockMin = [-60, -45, -20];
  const stockMax = [60, 45, 0];
  const baseContour = { shape: 'rect', cx: 0, cy: 0, w: 100, h: 80, corner_rad: 0 };
  const bossContour = { shape: 'rect', cx: 0, cy: 0, w: 40, h: 40, corner_rad: 0 };
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    inherited_same_side: true,
    inherited_outers: [{ contour: baseContour, z_bottom: -20, z_top: 0 }],
    inherited_blind_holes: [
      { x: 0, y: 0, dia: 10, z_top: 0, depth: 8 },
      { x: 10, y: 0, dia: 6, z_top: 0, depth: 1.5 }, // Faced away when zTop -> -2.0
    ],
    events: [
      { kind: 'face', at_segment: 2, z_new: -2.0 },
      { kind: 'outer_profile', at_segment: 4, contour: baseContour, z_top: -2, z_bottom: -20, wall_alw: 0 },
      { kind: 'edge_break', at_segment: 5, contour: baseContour, side: 'outside', z_face: -6, size: 1.0 },
      { kind: 'outer_profile', at_segment: 6, contour: bossContour, z_top: -2, z_bottom: -8, wall_alw: 0 },
    ],
  };

  const state = evaluateCadMillState(cad, makeM(stockMin, stockMax), 20);
  assert.equal(state.outerBands.length, 2);
  assertClose(state.outerBands[0].effCh, 1.0, 0.01, 'lower tier retains its 1.0mm edge_break');
  assertClose(state.outerBands[1].effCh, 0.0, 0.01, 'upper boss does NOT inherit base edge_break');
  // Shallow blind hole (depth 1.5) was faced away at z=-2; deep hole (bottom -8) remains with depth 6
  assert.equal(state.holeMeshList.length, 1, 'shallow faced-away blind hole skipped');
  assertClose(state.holeMeshList[0].cylDepth, 6.0, 0.05, 'remaining blind hole depth after 2mm face');

  const info = inspectMesh(buildCadMillMesh(cad, makeM(stockMin, stockMax), 20));
  assertClose(info.horizontalFaceStats(-2, +1).area, 1600 - Math.PI * 25, 3.0, 'top boss area minus deep hole');
});

// ---------------------------------------------------------------------------
// 10. Flipped Op 2 underside blind holes, open boss pocket, stepped bore & breakthrough
// ---------------------------------------------------------------------------
test('Flipped Op 2 renders underside blind holes in island & shoulder plus opposing stepped breakthrough', () => {
  const stockMin = [-54.5, -54.5, -78];
  const stockMax = [54.5, 54.5, 0];
  const outer = { shape: 'rect', cx: 0, cy: 0, w: 105, h: 105, corner_rad: 4 };
  const cad = {
    stock_form: 'block',
    stock_min: stockMin,
    stock_max: stockMax,
    inherited_z_split: -6,
    inherited_outer: outer,
    inherited_outers: [{ contour: outer, z_bottom: -78, z_top: -6 }],
    inherited_bottom_pockets: [
      {
        boundary: { shape: 'rect', cx: 0, cy: 0, w: 105, h: 105, corner_rad: 0 },
        islands: [{ shape: 'circle', cx: 0, cy: 0, dia: 50 }],
        open_sides: ['-x', '+x', '-y', '+y'],
        z_bottom: -78,
        z_top: -75,
      },
    ],
    inherited_blind_holes: [
      { x: 0, y: 0, dia: 47, z_top: -24.85, depth: 53.15, tip_angle_deg: 180 },
      { x: 45, y: 45, dia: 9.5, z_top: -68.5, depth: 9.5, tip_angle_deg: 180 },
      { x: 24.75, y: 24.75, dia: 5, z_top: -58.5, depth: 19.5, tip_angle_deg: 118 },
    ],
    events: [
      { kind: 'face', at_segment: 2, z_new: -4 },
      { kind: 'hole', at_segment: 4, x: 45, y: 45, z_top: 0, depth: 69.64, dia: 5.5, hole_kind: 'drill', tip_angle_deg: 135 },
      { kind: 'hole', at_segment: 6, x: 0, y: 0, z_top: -4, depth: 18, dia: 86, hole_kind: 'bore', tip_angle_deg: 180 },
      { kind: 'hole', at_segment: 8, x: 0, y: 0, z_top: -4, depth: 20.85, dia: 49.5, hole_kind: 'bore', tip_angle_deg: 180 },
      { kind: 'outer_profile', at_segment: 10, contour: outer, z_top: -4, z_bottom: -6.5, wall_alw: 0 },
    ],
  };

  const state = evaluateCadMillState(cad, makeM(stockMin, stockMax), 20);
  assert.ok(state.fullOpenBottomPocket, '4-side open underside boss pocket must be recognized as fullOpenBottomPocket');
  assert.equal(state.inheritedBottomHoles.length, 3, 'all 3 underside blind holes must be classified');
  const centerTop = state.holeMeshList.find((h) => h.x === 0 && h.y === 0);
  assert.equal(centerTop.tiers.length, 2, 'Op 2 center bore must preserve 2 stepped tiers (D86 -> D49.5)');

  const info = inspectMesh(buildCadMillMesh(cad, makeM(stockMin, stockMax), 20));
  // Underside boss rim at z=-78 has D47 bore punched out: pi*(25^2 - 23.5^2) ~= 228.5 mm^2
  assertClose(info.horizontalFaceStats(-78, -1).area, Math.PI * (25 * 25 - 23.5 * 23.5), 10.0, 'underside boss rim minus D47 bore');
  // Op 2 D49.5 meets Op 1 D47 at z=-24.85: annular upward step pi*(24.75^2 - 23.5^2) ~= 189.5 mm^2, zero downward cap!
  assertClose(info.horizontalFaceStats(-24.85, +1).area, Math.PI * (24.75 * 24.75 - 23.5 * 23.5), 10.0, 'D49.5 -> D47 breakthrough step');
  assertClose(info.horizontalFaceStats(-24.85, -1).area, 0, 0.5, 'no opaque downward cap at D47/D49.5 breakthrough');
  // Op 2 D5.5 drill breaks into Op 1 D9.5 counterbore at z=-68.5: annular downward seat pi*(4.75^2 - 2.75^2) ~= 47.1 mm^2
  assertClose(info.horizontalFaceStats(-68.5, -1).area, Math.PI * (4.75 * 4.75 - 2.75 * 2.75), 3.0, 'D9.5 -> D5.5 counterbore seat');
  // Op 2 D86 -> D49.5 step at z=-22: pi*(43^2 - 24.75^2) ~= 3884 mm^2
  assertClose(info.horizontalFaceStats(-22, +1).area, Math.PI * (43 * 43 - 24.75 * 24.75), 40.0, 'D86 -> D49.5 step shelf');
});

console.log(`\nAll ${passed} CAD carryover tests passed!`);
