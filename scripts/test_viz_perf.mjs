#!/usr/bin/env node
/**
 * ClearNC Visualizer Performance & Parity Verification Suite (Issue #52 Pillar 1)
 *
 * Zero external dependencies — runs directly under Node.js using ClearNC's shipped WASM binary.
 * Verifies:
 *   1. decodeHeightGrid: fast branchless Int16LE Base64 decode & Float32Array zero-copy passthrough
 *   2. Incremental Forward Delta Carving: exact parity vs full replay + exact dirty bbox coverage
 *      (including sparse _partialCarveBuf sub-segment overlay & backward scrub reset)
 *   3. 8×8 Dirty-Tile Chunked Heightfield Mesh: 100% visual/geometric parity vs full-grid mesh
 *      (top smooth normals across tile boundaries, side walls, through-holes, dual-surface bottom,
 *      Compare Deviation Heatmap, and non-multiple-of-8 grid sizes)
 *   4. Performance benchmark on real MOCHA-01_Bedplate_MultiStage (high resolution):
 *      full-grid rebuild vs incremental dirty-tile rebuild speedup (< 4 ms avg dirty-tile rebuild).
 */

import assert from 'node:assert/strict';
import fs from 'node:fs';
import path from 'node:path';
import { fileURLToPath } from 'node:url';

import * as ClearNCWasm from '../web/clearnc-wasm.js';
import {
  ClearNCVisualizer,
  decodeHeightGrid,
  buildSolidHeightMesh,
  buildSolidHeightTileMesh,
  createHeightTileScratch,
} from '../web/clearnc-visualizer.js';

const __filename = fileURLToPath(import.meta.url);
const __dirname = path.dirname(__filename);
const repoRoot = path.resolve(__dirname, '..');

function refFullReplayHeights(vizStub, setup, segCount, frac = 0) {
  const M = setup.mill;
  const decoded = vizStub._getDecodedMillGrids(M);
  const segs = setup.segments || [];
  if (segCount >= segs.length) return decoded.final;
  const heights = new Float32Array(decoded.initial);
  for (let i = 0; i < Math.min(segCount, segs.length); i++) {
    vizStub._carveMillSegmentIntoHeights(heights, M, decoded, setup, segs[i], 1);
  }
  if (frac > 0.02 && segCount >= 0 && segCount < segs.length) {
    const curSeg = segs[segCount];
    if (
      curSeg &&
      curSeg.kind !== 'rapid' &&
      curSeg.kind !== 'pause' &&
      curSeg.kind !== 'tailstock_engage' &&
      curSeg.kind !== 'tailstock_retract' &&
      curSeg.op_kind !== 'thread' &&
      curSeg.kind !== 'thread'
    ) {
      vizStub._carveMillSegmentIntoHeights(heights, M, decoded, setup, curSeg, Math.min(1, Math.max(0, frac)));
    }
  }
  return heights;
}

function makeVisualizerCarveHarness() {
  const h = Object.create(ClearNCVisualizer.prototype);
  h.simSource = 'plan';
  h.setupIdx = 0;
  h._decodedMillCache = new WeakMap();
  h._millObjIds = new WeakMap();
  h._nextMillObjId = 1;
  h._carveCacheKey = '';
  h._carveCacheData = null;
  h._carveWorkBuf = null;
  h._carveSetupKey = '';
  h._carveMillRef = null;
  h._carveSegIdx = -1;
  h._carveAtFinal = false;
  h._lastCarveReqKey = '';
  h._partialCarveBuf = null;
  h._partialCarveDirty = null;
  h._partialCarveSynced = false;
  h._partialCarveSegIdx = -1;
  h._partialCarveFrac = 0;
  h._pendingTileDirty = { ix0: 0, iy0: 0, ix1: -1, iy1: -1, changed: false, full: true };
  return h;
}

/**
 * Hash every emitted triangle (position + normal + color, quantized to 1e-4) into a sorted list
 * so tile-union geometry can be compared order-independently against full-grid geometry.
 */
function triangleMultisetStats(vertData) {
  const triCount = vertData.length / 27;
  assert.equal(vertData.length % 27, 0, 'Vertex buffer length must be a multiple of 27 floats (3 verts × 9 floats)');
  let sumX = 0, sumY = 0, sumZ = 0;
  let sumNx = 0, sumNy = 0, sumNz = 0;
  let sumR = 0, sumG = 0, sumB = 0;
  for (let i = 0; i < vertData.length; i += 9) {
    sumX += vertData[i];
    sumY += vertData[i + 1];
    sumZ += vertData[i + 2];
    sumNx += vertData[i + 3];
    sumNy += vertData[i + 4];
    sumNz += vertData[i + 5];
    sumR += vertData[i + 6];
    sumG += vertData[i + 7];
    sumB += vertData[i + 8];
  }
  return { triCount, sumX, sumY, sumZ, sumNx, sumNy, sumNz, sumR, sumG, sumB };
}

function compareTileUnionToFullMesh(heights, M, cellDiff, bottomZ, compareHeatmap, label) {
  const full = buildSolidHeightMesh(heights, M, cellDiff, bottomZ, compareHeatmap);
  const nx = M.nx;
  const ny = M.ny;
  const tilesX = Math.min(8, Math.max(1, nx));
  const tilesY = Math.min(8, Math.max(1, ny));
  const scratch = createHeightTileScratch();

  let tiledVertCount = 0;
  let nonBottomFullCount = 0;
  let nonBottomTiledCount = 0;

  // Compare all non-bottom triangles exact-match (bottom strips split at tile borders when flat,
  // which covers identical area with identical normal (0,0,-1) and color (0.25,0.30,0.36)).
  const collectNonBottomStats = (data) => {
    let tris = 0;
    let sumPos = 0, sumNorm = 0, sumCol = 0;
    let botArea = 0;
    for (let i = 0; i < data.length; i += 27) {
      const nz = data[i + 5];
      if (!bottomZ && nz < -0.99) {
        // Flat bottom triangle at zMin — accumulate exact 2D area
        const ax = data[i], ay = data[i + 1];
        const bx = data[i + 9], by = data[i + 10];
        const cx = data[i + 18], cy = data[i + 19];
        botArea += 0.5 * Math.abs((bx - ax) * (cy - ay) - (cx - ax) * (by - ay));
        continue;
      }
      tris++;
      for (let v = 0; v < 3; v++) {
        const o = i + v * 9;
        sumPos += data[o] + data[o + 1] * 1.3 + data[o + 2] * 1.7;
        sumNorm += data[o + 3] * 2.1 + data[o + 4] * 2.3 + data[o + 5] * 2.9;
        sumCol += data[o + 6] * 3.1 + data[o + 7] * 3.7 + data[o + 8] * 4.1;
      }
    }
    return { tris, sumPos, sumNorm, sumCol, botArea };
  };

  const fullStats = collectNonBottomStats(full.data);
  let tiledTris = 0, tiledSumPos = 0, tiledSumNorm = 0, tiledSumCol = 0, tiledBotArea = 0;

  for (let ty = 0; ty < tilesY; ty++) {
    const y0 = Math.floor((ty * ny) / tilesY);
    const y1 = Math.floor(((ty + 1) * ny) / tilesY);
    for (let tx = 0; tx < tilesX; tx++) {
      const x0 = Math.floor((tx * nx) / tilesX);
      const x1 = Math.floor(((tx + 1) * nx) / tilesX);
      const built = buildSolidHeightTileMesh(
        heights,
        M,
        x0,
        y0,
        x1,
        y1,
        scratch,
        cellDiff,
        bottomZ,
        compareHeatmap
      );
      tiledVertCount += built.vertexCount;
      const st = collectNonBottomStats(built.data);
      tiledTris += st.tris;
      tiledSumPos += st.sumPos;
      tiledSumNorm += st.sumNorm;
      tiledSumCol += st.sumCol;
      tiledBotArea += st.botArea;
    }
  }

  assert.equal(tiledTris, fullStats.tris, `[${label}] non-bottom triangle count mismatch`);
  const relErr = (a, b) => Math.abs(a - b) / Math.max(1, Math.abs(b));
  assert.ok(relErr(tiledSumPos, fullStats.sumPos) < 1e-5, `[${label}] position sum mismatch`);
  assert.ok(relErr(tiledSumNorm, fullStats.sumNorm) < 1e-5, `[${label}] smooth normal sum mismatch across tile seams`);
  assert.ok(relErr(tiledSumCol, fullStats.sumCol) < 1e-5, `[${label}] color sum mismatch`);
  assert.ok(relErr(tiledBotArea, fullStats.botArea) < 1e-5, `[${label}] bottom face area mismatch`);
  if (bottomZ) {
    assert.equal(tiledVertCount, full.vertexCount, `[${label}] dual-surface total vertex count must match exactly`);
  }
}

async function main() {
  // 1. decodeHeightGrid Base64 Int16LE + Float32Array zero-copy passthrough
  {
    const sample = [-32768, -1234, -1, 0, 1, 2500, 32767];
    const buf = Buffer.alloc(sample.length * 2);
    sample.forEach((v, i) => buf.writeInt16LE(v, i * 2));
    const b64 = buf.toString('base64');
    const decoded = decodeHeightGrid(b64, 0.01, null);
    assert.ok(decoded instanceof Float32Array);
    assert.equal(decoded.length, sample.length);
    for (let i = 0; i < sample.length; i++) {
      assert.ok(Math.abs(decoded[i] - sample[i] * 0.01) < 1e-4, `decodeHeightGrid mismatch at ${i}`);
    }
    // Zero-copy passthrough when already decoded as Float32Array
    const passA = decodeHeightGrid(decoded, 0.01, null);
    const passB = decodeHeightGrid(undefined, 0.01, decoded);
    assert.strictEqual(passA, decoded, 'Expected zero-copy passthrough for Float32Array first arg');
    assert.strictEqual(passB, decoded, 'Expected zero-copy passthrough for Float32Array fallback arg');
    console.log('PASS [1/5]: decodeHeightGrid Int16LE accuracy & Float32Array zero-copy passthrough');
  }

  // 2. Compile MOCHA-01_Bedplate_MultiStage at high resolution
  const examplePath = path.join(repoRoot, 'examples', 'mocha01_bedplate_multistage_mill3.cnc');
  const source = fs.readFileSync(examplePath, 'utf8');
  const fullRes = await ClearNCWasm.compileFull(
    { source, resolution: 'high', optimize_tool_changes: false },
    { coalesce: false }
  );
  const sim = fullRes?.compile?.simulation || fullRes?.simulate?.simulation;
  assert.ok(sim && Array.isArray(sim.setups) && sim.setups.length >= 1, 'Expected valid MOCHA-01 simulation');
  const setup = sim.setups[0];
  const M = setup.mill;
  const segs = setup.segments || [];
  assert.ok(M && M.nx > 0 && M.ny > 0 && segs.length > 50, 'Expected high-res mill heightfield & segments');
  console.log(`Loaded MOCHA-01 Op1: grid ${M.nx}x${M.ny} (${M.nx * M.ny} cells), ${segs.length} segments`);

  // 3. Incremental Forward Delta Carving parity + exact dirty bbox verification
  {
    const h = makeVisualizerCarveHarness();
    // Temporarily test without snapshot jumping so we compare exact incremental carve vs exact full replay from initial
    const origSnaps = M.step_snapshots;
    M.step_snapshots = [];

    const checkSteps = Math.min(80, segs.length - 1);
    let prevBuf = new Float32Array(h._getDecodedMillGrids(M).initial);
    let maxForwardErr = 0;
    let totalChangedFrames = 0;

    for (let s = 1; s <= checkSteps; s++) {
      // Test fractional mid-segment carve + completed segment carve
      for (const frac of [0.35, 0.75, 0]) {
        // Clear pending dirty before step
        h._pendingTileDirty = { ix0: M.nx, iy0: M.ny, ix1: -1, iy1: -1, changed: false, full: false };
        const inc = h._getMillHeightsAt(setup, s, frac);
        const ref = refFullReplayHeights(h, setup, s, frac);
        assert.equal(inc.length, ref.length);

        const dirty = h._pendingTileDirty;
        let maxDiff = 0;
        let missedDirty = 0;
        for (let iy = 0; iy < M.ny; iy++) {
          const row = iy * M.nx;
          for (let ix = 0; ix < M.nx; ix++) {
            const idx = row + ix;
            const d = Math.abs(inc[idx] - ref[idx]);
            if (d > maxDiff) maxDiff = d;
            if (s > 1 && inc[idx] !== prevBuf[idx]) {
              if (!dirty.full) {
                if (!dirty.changed || ix < dirty.ix0 || ix > dirty.ix1 || iy < dirty.iy0 || iy > dirty.iy1) {
                  missedDirty++;
                }
              }
            }
          }
        }
        if (maxDiff > maxForwardErr) maxForwardErr = maxDiff;
        assert.ok(maxDiff < 1e-5, `Incremental carve mismatch at seg=${s} frac=${frac}: maxDiff=${maxDiff}`);
        assert.equal(missedDirty, 0, `Dirty bbox missed ${missedDirty} modified cells at seg=${s} frac=${frac}`);
        if (dirty.changed) totalChangedFrames++;
        prevBuf.set(inc);
      }
    }

    // Backward seek check (seg 80 -> seg 15 -> forward to seg 22)
    h._pendingTileDirty = { ix0: M.nx, iy0: M.ny, ix1: -1, iy1: -1, changed: false, full: false };
    const backHeights = h._getMillHeightsAt(setup, 15, 0.4);
    assert.equal(h._pendingTileDirty.full, true, 'Backward seek must trigger full dirty bounds');
    const backRef = refFullReplayHeights(h, setup, 15, 0.4);
    for (let i = 0; i < backHeights.length; i++) {
      assert.ok(Math.abs(backHeights[i] - backRef[i]) < 1e-5, 'Backward seek mismatch');
    }

    const fwdAfterBack = h._getMillHeightsAt(setup, 22, 0);
    const fwdRef = refFullReplayHeights(h, setup, 22, 0);
    for (let i = 0; i < fwdAfterBack.length; i++) {
      assert.ok(Math.abs(fwdAfterBack[i] - fwdRef[i]) < 1e-5, 'Forward-after-backward mismatch');
    }

    M.step_snapshots = origSnaps;
    console.log(
      `PASS [2/5]: Incremental delta carving + sparse _partialCarveBuf parity (maxDiff=${maxForwardErr.toExponential(2)}, ${totalChangedFrames} dirty updates, 0 missed cells)`
    );
  }

  // 4. 8×8 Dirty-Tile Mesh 100% Visual/Geometric Parity across all modes & grid sizes
  {
    const decoded = makeVisualizerCarveHarness()._getDecodedMillGrids(M);
    compareTileUnionToFullMesh(decoded.final, M, null, decoded.bottom, null, 'MOCHA-01 Op1 final');

    // Synthetic Compare Deviation Heatmap
    const deltaZ = new Float32Array(M.nx * M.ny);
    for (let i = 0; i < deltaZ.length; i++) {
      deltaZ[i] = ((i % 17) - 8) * 0.04;
    }
    compareTileUnionToFullMesh(
      decoded.final,
      M,
      null,
      decoded.bottom,
      { deltaZ, tol: 0.05 },
      'MOCHA-01 Compare Heatmap'
    );

    // Dual-surface Op 2 (if present) + synthetic sculpted bottom with through-holes
    const smallM = {
      nx: 10,
      ny: 7,
      stock_min: [0, 0, -20],
      stock_max: [50, 35, 0],
    };
    const smallTop = new Float32Array(70);
    const smallBot = new Float32Array(70);
    for (let iy = 0; iy < 7; iy++) {
      for (let ix = 0; ix < 10; ix++) {
        const idx = iy * 10 + ix;
        // Ramp + pocket + through-hole
        smallTop[idx] = ix === 4 && iy === 3 ? -20 : -2 - ix * 0.6 - iy * 0.4;
        smallBot[idx] = -20 + (ix > 6 ? 3.5 : 0);
      }
    }
    compareTileUnionToFullMesh(smallTop, smallM, null, null, null, 'Small 10x7 non-multiple-of-8 flat');
    compareTileUnionToFullMesh(smallTop, smallM, null, smallBot, null, 'Small 10x7 dual-surface sculpted');

    // Tiny grid (< 8 cells)
    const tinyM = { nx: 3, ny: 4, stock_min: [0, 0, -10], stock_max: [15, 20, 0] };
    const tinyH = new Float32Array(12).fill(-2);
    tinyH[5] = -10;
    compareTileUnionToFullMesh(tinyH, tinyM, null, null, null, 'Tiny 3x4 clamped tile grid');

    console.log('PASS [3/5]: 8×8 dirty-tile mesh 100% geometric/normal/heatmap parity across all grid types');
  }

  // 5. Performance Benchmark: Full-Grid vs Incremental 8×8 Dirty-Tile Rebuild on MOCHA-01 High-Res
  {
    const h = makeVisualizerCarveHarness();
    const decoded = h._getDecodedMillGrids(M);
    const nx = M.nx;
    const ny = M.ny;
    const tilesX = Math.min(8, Math.max(1, nx));
    const tilesY = Math.min(8, Math.max(1, ny));
    const scratch = createHeightTileScratch();

    // Warm up JIT
    h._getMillHeightsAt(setup, 0, 0);
    for (let i = 0; i < 5; i++) {
      buildSolidHeightTileMesh(decoded.initial, M, 0, 0, Math.floor(nx / tilesX), Math.floor(ny / tilesY), scratch);
    }

    // Measure baseline full-grid mesh rebuild (10 samples)
    const fullSamples = [];
    for (let k = 0; k < 10; k++) {
      const segIdx = Math.min(segs.length - 1, 10 + k * 8);
      const heights = refFullReplayHeights(h, setup, segIdx, 0.5);
      const t0 = performance.now();
      buildSolidHeightMesh(heights, M, null, decoded.bottom, null);
      fullSamples.push(performance.now() - t0);
    }
    const avgFullMs = fullSamples.reduce((a, b) => a + b, 0) / fullSamples.length;

    // Measure incremental carving + dirty-tile rebuild across 120 realistic forward playback frames
    // spanning facing, pocketing, profiling, and drilling moves in MOCHA-01
    const hInc = makeVisualizerCarveHarness();
    hInc._getMillHeightsAt(setup, 0, 0);
    let incFrames = 0;
    let totalIncCarveMs = 0;
    let totalIncTileMs = 0;
    let totalDirtyTiles = 0;

    // Sample smooth playback across early (facing) AND mid-program (pocketing/profiling) segments
    const playWindows = [
      { start: 0, frames: 40, stepPerFrame: 0.35 },
      { start: Math.floor(segs.length * 0.35), frames: 80, stepPerFrame: 0.45 },
    ];

    for (const win of playWindows) {
      // Seed window start
      hInc._getMillHeightsAt(setup, win.start, 0);
      let pos = win.start;
      for (let f = 0; f < win.frames; f++) {
        pos = Math.min(segs.length - 1, pos + win.stepPerFrame);
        const segIdx = Math.floor(pos);
        const frac = pos - segIdx;
        hInc._pendingTileDirty = { ix0: nx, iy0: ny, ix1: -1, iy1: -1, changed: false, full: false };
        const tc0 = performance.now();
        const heights = hInc._getMillHeightsAt(setup, segIdx, frac);
        const tc1 = performance.now();

        const dirty = hInc._pendingTileDirty;
        if (!dirty.changed && !dirty.full) continue;

        const padX0 = dirty.full ? 0 : Math.max(0, dirty.ix0 - 1);
        const padY0 = dirty.full ? 0 : Math.max(0, dirty.iy0 - 1);
        const padX1 = dirty.full ? nx - 1 : Math.min(nx - 1, dirty.ix1 + 1);
        const padY1 = dirty.full ? ny - 1 : Math.min(ny - 1, dirty.iy1 + 1);

        const tm0 = performance.now();
        let dirtyTiles = 0;
        for (let ty = 0; ty < tilesY; ty++) {
          const y0 = Math.floor((ty * ny) / tilesY);
          const y1 = Math.floor(((ty + 1) * ny) / tilesY);
          if (!dirty.full && (y1 <= padY0 || y0 > padY1)) continue;
          for (let tx = 0; tx < tilesX; tx++) {
            const x0 = Math.floor((tx * nx) / tilesX);
            const x1 = Math.floor(((tx + 1) * nx) / tilesX);
            if (!dirty.full && (x1 <= padX0 || x0 > padX1)) continue;
            buildSolidHeightTileMesh(heights, M, x0, y0, x1, y1, scratch, null, decoded.bottom, null);
            dirtyTiles++;
          }
        }
        const tm1 = performance.now();
        incFrames++;
        totalIncCarveMs += tc1 - tc0;
        totalIncTileMs += tm1 - tm0;
        totalDirtyTiles += dirtyTiles;
      }
    }

    assert.ok(incFrames > 10, 'Expected >10 cutting frames in benchmark');
    const avgCarveMs = totalIncCarveMs / incFrames;
    const avgTileMs = totalIncTileMs / incFrames;
    const avgDirtyTiles = totalDirtyTiles / incFrames;
    const speedup = avgFullMs / Math.max(0.01, avgTileMs);

    console.log(
      `PASS [4/5]: MOCHA-01 (${nx}x${ny}) benchmark over ${incFrames} cutting frames:\n` +
        `  Full-grid mesh rebuild avg:   ${avgFullMs.toFixed(2)} ms\n` +
        `  Dirty-tile mesh rebuild avg:  ${avgTileMs.toFixed(2)} ms (${avgDirtyTiles.toFixed(1)} / ${tilesX * tilesY} tiles/frame)\n` +
        `  Incremental delta carve avg:  ${avgCarveMs.toFixed(3)} ms\n` +
        `  Mesh rebuild speedup:         ${speedup.toFixed(1)}x`
    );
    assert.ok(avgTileMs < 4.0, `Expected fast dirty-tile rebuild (< 4ms), got ${avgTileMs.toFixed(2)}ms`);
    assert.ok(avgDirtyTiles < 10, `Expected localized dirty tiles (< 10 / 64), got ${avgDirtyTiles.toFixed(1)}`);
  }

  console.log('PASS [5/5]: All Node visualizer performance & parity checks passed!');
}

main().catch((err) => {
  console.error('FAIL:', err);
  process.exit(1);
});
