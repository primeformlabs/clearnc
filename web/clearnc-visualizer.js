/**
 * ClearNC Live 2D/3D Lathe & Hardware-Accelerated Exact CAD Solid WebGL Visualizer
 * - Exact Progressive CAD B-Rep Solid + Crisp Dark Feature Edges (SolidCraft-grade WebGL1)
 * - Voxel High/Ultra height-map cross-check modes (Base64 LE Int16 height grids)
 * - Lathe 2D Axisymmetric Cross-Section + 270-degree 3D Revolved Cutaway Solid + 3 Chuck Jaws
 * - Depth-buffered solid 3D vise jaws & active strap clamps with crisp edges
 * - Transparent 2D overlay canvas for wireframes, toggleable toolpaths, cutter & 3D crash markers
 */

export const CLEARNC_VIEWER_VERSION = '0.29.49';

import {
  buildCadMillMesh,
  evaluateCadMillState,
  tessellateContour2D,
  buildFixtureSolidAndEdgeMesh,
  buildLathe3DCutawayMesh,
  buildLathe3DChuckJawsMesh,
  buildLathe3DTailstockMesh,
  evalLatheThreadGrooveFactor,
  normalizeUnderSupportBox,
  resolveUnderSupports,
  filterActiveUnderSupports,
  buildUnderSupportsCacheKey,
  inferActiveStageName,
  underSupportStageMatches,
} from './clearnc-cad.js?v=0.29.49';

export {
  buildFixtureSolidAndEdgeMesh,
  normalizeUnderSupportBox,
  resolveUnderSupports,
  filterActiveUnderSupports,
  buildUnderSupportsCacheKey,
  inferActiveStageName,
  underSupportStageMatches,
};
import {
  decodeStepCadMesh,
  extractStepTrianglesFloat32,
  parseExactStepDeviationSummary,
  computeStepDeviationAnalysis,
  transformCadMeshForSetup,
} from './clearnc-step-preview.js?v=0.29.49';
import {
  drawMillingTool3D,
  drawLatheTool2D,
  drawLatheTool3D,
  buildMillingToolWebGLMesh,
  buildLatheToolWebGLMesh,
  isCenterlineLatheTool,
} from './clearnc-tools-viz.js?v=0.29.49';
import { MeasureController } from './clearnc-measure.js?v=0.29.49';
import {
  parseStepToMesh,
  tessellateStepWithSolidcoreWasm,
  autoAlignStepMesh,
  buildAlignedTargetBuffers,
  computeStepDiff,
  findNearestMachinedTri,
  ALIGN_AXIS_IDS,
  computeAlignedSnapOffsets,
  flipAlignInPlace,
} from './clearnc-step-diff.js?v=0.29.49';

/* ===== FROZEN EXACT FRAME BINARY PROTOCOL (v0.27.0 — MAGIC "CNCE") ===== */

export const EXACT_FRAME_MAGIC = 0x434e4345; // "CNCE" little-endian u32
export const EXACT_FRAME_VERSION = 1;
export const EXACT_FRAME_HEADER_BYTES = 32;
export const EXACT_FRAME_FLAG_WATERTIGHT = 1;
export const EXACT_FRAME_FLAG_LATHE = 2;
export const EXACT_FRAME_FLAG_STEP_DEVIATION = 4;
export const EXACT_FRAME_FLAG_PROVENANCE = 8;

const _exactTextDecoder = typeof TextDecoder !== 'undefined' ? new TextDecoder('utf-8') : null;

/**
 * Zero-copy little-endian parser for `ExactFrameBinary` buffers returned by
 * `ClearNCWasm.evalExactFrame` / `computeExactStepDeviation`.
 *
 * Layout (32-byte header + contiguous payload):
 *   [0] u32 magic = 0x434E4345 ("CNCE")
 *   [1] u32 version = 1
 *   [2] u32 tri_count      -> triData  = tri_count * 27 f32s (stride 9: x,y,z,nx,ny,nz,r,g,b)
 *   [3] u32 edge_count     -> edgeData = edge_count * 12 f32s (stride 6: x,y,z,r,g,b)
 *   [4] u32 feature_json_len (UTF-8 bytes after edgeData)
 *   [5] u32 flags          (bit0=watertight, bit1=lathe, bit2=step_deviation)
 *   [6] f32 volume_cm3
 *   [7] u32 seg_idx
 */
export function parseExactFrameBinary(arrayBuffer) {
  if (!arrayBuffer) return null;
  let buf = arrayBuffer;
  let byteOffset = 0;
  let byteLength = 0;
  if (arrayBuffer instanceof ArrayBuffer) {
    buf = arrayBuffer;
    byteOffset = 0;
    byteLength = arrayBuffer.byteLength;
  } else if (ArrayBuffer.isView(arrayBuffer)) {
    buf = arrayBuffer.buffer;
    byteOffset = arrayBuffer.byteOffset;
    byteLength = arrayBuffer.byteLength;
  } else {
    return null;
  }
  if (byteLength < EXACT_FRAME_HEADER_BYTES) return null;

  const dv = new DataView(buf, byteOffset, byteLength);
  const magic = dv.getUint32(0, true);
  if (magic !== EXACT_FRAME_MAGIC) return null;

  const version = dv.getUint32(4, true);
  const triCount = dv.getUint32(8, true);
  const edgeCount = dv.getUint32(12, true);
  const featureJsonLen = dv.getUint32(16, true);
  const flags = dv.getUint32(20, true);
  const volumeCm3 = dv.getFloat32(24, true);
  const segIdx = dv.getUint32(28, true);

  const triBytes = triCount * 27 * 4;
  const edgeBytes = edgeCount * 12 * 4;
  const hasOpIds = version >= 2 && (flags & EXACT_FRAME_FLAG_PROVENANCE) !== 0;
  const opIdBytes = hasOpIds ? triCount * 4 : 0;
  const triOffset = EXACT_FRAME_HEADER_BYTES;
  const edgeOffset = triOffset + triBytes;
  const opIdOffset = edgeOffset + edgeBytes;
  const featOffset = opIdOffset + opIdBytes;
  if (featOffset + featureJsonLen > byteLength) {
    return null;
  }

  let triData;
  let edgeData;
  let triOpIds = null;
  if (((byteOffset + triOffset) & 3) === 0) {
    triData = new Float32Array(buf, byteOffset + triOffset, triCount * 27);
    edgeData = new Float32Array(buf, byteOffset + edgeOffset, edgeCount * 12);
    if (hasOpIds) {
      triOpIds = new Uint32Array(buf, byteOffset + opIdOffset, triCount);
    }
  } else {
    const triCopy = new Uint8Array(buf, byteOffset + triOffset, triBytes).slice();
    const edgeCopy = new Uint8Array(buf, byteOffset + edgeOffset, edgeBytes).slice();
    triData = new Float32Array(triCopy.buffer);
    edgeData = new Float32Array(edgeCopy.buffer);
    if (hasOpIds) {
      const opCopy = new Uint8Array(buf, byteOffset + opIdOffset, opIdBytes).slice();
      triOpIds = new Uint32Array(opCopy.buffer);
    }
  }

  let features = null;
  let provenance = null;
  if (featureJsonLen > 0) {
    try {
      const jsonBytes = new Uint8Array(buf, byteOffset + featOffset, featureJsonLen);
      const jsonStr = _exactTextDecoder
        ? _exactTextDecoder.decode(jsonBytes)
        : Buffer.from(jsonBytes.buffer, jsonBytes.byteOffset, jsonBytes.byteLength).toString('utf8');
      features = JSON.parse(jsonStr);
      if (Array.isArray(features)) {
        if (hasOpIds) provenance = features;
      } else if (features && Array.isArray(features.provenance)) {
        provenance = features.provenance;
      }
    } catch (_err) {
      features = null;
    }
  }

  return {
    magic,
    version,
    triCount,
    edgeCount,
    featureJsonLen,
    flags,
    isWatertight: Boolean(flags & EXACT_FRAME_FLAG_WATERTIGHT),
    isLathe: Boolean(flags & EXACT_FRAME_FLAG_LATHE),
    hasStepDeviation: Boolean(flags & EXACT_FRAME_FLAG_STEP_DEVIATION),
    hasProvenance: hasOpIds,
    volumeCm3: Number.isFinite(volumeCm3) ? volumeCm3 : 0,
    segIdx,
    triData,
    edgeData,
    triOpIds,
    provenance,
    features,
  };
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function lerp(a, b, t) {
  return a + (b - a) * t;
}

function smoothstep(t) {
  const c = clamp(t, 0, 1);
  return c * c * (3 - 2 * c);
}

/**
 * Evaluate exact 3D position along a milling SimSegment at parameter t in [0, 1].
 * Supports linear moves as well as 2.5D XY and 5-axis tilted-plane circular/helical arcs.
 */
function evalMillSegmentPoint(seg, t) {
  const f = seg.from;
  const to = seg.to;
  const c = seg.arc_center;
  const sw = seg.arc_sweep_rad;
  if (Array.isArray(c) && typeof sw === 'number' && Math.abs(sw) > 1e-6) {
    const nRaw = Array.isArray(seg.tool_axis) ? seg.tool_axis : [0, 0, 1];
    const nLen = Math.hypot(nRaw[0], nRaw[1], nRaw[2]) || 1;
    const nx = nRaw[0] / nLen;
    const ny = nRaw[1] / nLen;
    const nz = nRaw[2] / nLen;
    const dx0 = f[0] - c[0];
    const dy0 = f[1] - c[1];
    const dz0 = f[2] - c[2];
    const a0 = dx0 * nx + dy0 * ny + dz0 * nz;
    const ux = dx0 - a0 * nx;
    const uy = dy0 - a0 * ny;
    const uz = dz0 - a0 * nz;
    const wx = ny * uz - nz * uy;
    const wy = nz * ux - nx * uz;
    const wz = nx * uy - ny * ux;
    const axialDelta = (to[0] - f[0]) * nx + (to[1] - f[1]) * ny + (to[2] - f[2]) * nz;
    const theta = sw * t;
    const ct = Math.cos(theta);
    const st = Math.sin(theta);
    const axial = a0 + axialDelta * t;
    return [
      c[0] + axial * nx + ux * ct + wx * st,
      c[1] + axial * ny + uy * ct + wy * st,
      c[2] + axial * nz + uz * ct + wz * st,
    ];
  }
  return [
    lerp(f[0], to[0], t),
    lerp(f[1], to[1], t),
    lerp(f[2], to[2], t),
  ];
}

/**
 * Evaluate exact Lathe [r, 0, z] position along a turning SimSegment at parameter t in [0, 1].
 */
function evalLatheSegmentPoint(seg, t) {
  const f = seg.from;
  const to = seg.to;
  const c = seg.arc_center;
  const sw = seg.arc_sweep_rad;
  if (Array.isArray(c) && typeof sw === 'number' && Math.abs(sw) > 1e-6) {
    const r0 = Math.abs(f[0]);
    const z0 = f[2];
    const cr = c[0];
    const cz = c[2];
    const uz = z0 - cz;
    const ur = r0 - cr;
    const theta = sw * t;
    const ct = Math.cos(theta);
    const st = Math.sin(theta);
    const z = cz + uz * ct - ur * st;
    const r = Math.max(0, cr + uz * st + ur * ct);
    return [r, 0, z];
  }
  return [
    lerp(f[0], to[0], t),
    0,
    lerp(f[2], to[2], t),
  ];
}

/**
 * Stroke a milling SimSegment (straight line or smooth curved/helical arc) up to tEnd in [0, 1].
 * Returns the final projected screen point [sx, sy].
 */
function strokeMillSegment(ctx, projectFn, seg, tEnd) {
  const c = seg.arc_center;
  const sw = seg.arc_sweep_rad;
  if (Array.isArray(c) && typeof sw === 'number' && Math.abs(sw) > 1e-6 && tEnd > 1e-6) {
    const spanRad = Math.abs(sw * tEnd);
    const steps = Math.max(4, Math.min(48, Math.ceil(spanRad / (Math.PI / 18))));
    let lastPt = projectFn(seg.from[0], seg.from[1], seg.from[2]);
    ctx.moveTo(lastPt[0], lastPt[1]);
    for (let k = 1; k <= steps; k++) {
      const pt = (k === steps && tEnd >= 1 - 1e-6)
        ? seg.to
        : evalMillSegmentPoint(seg, (tEnd * k) / steps);
      lastPt = projectFn(pt[0], pt[1], pt[2]);
      ctx.lineTo(lastPt[0], lastPt[1]);
    }
    return lastPt;
  }
  const p0 = projectFn(seg.from[0], seg.from[1], seg.from[2]);
  const p1 = projectFn(
    lerp(seg.from[0], seg.to[0], tEnd),
    lerp(seg.from[1], seg.to[1], tEnd),
    lerp(seg.from[2], seg.to[2], tEnd)
  );
  ctx.moveTo(p0[0], p0[1]);
  ctx.lineTo(p1[0], p1[1]);
  return p1;
}

/**
 * Stroke a lathe SimSegment (straight line or smooth circular fillet arc) up to tEnd in [0, 1].
 * mapPt(z, r) returns [screenX, screenY].
 */
function strokeLatheSegment(ctx, mapPt, seg, tEnd) {
  const c = seg.arc_center;
  const sw = seg.arc_sweep_rad;
  if (Array.isArray(c) && typeof sw === 'number' && Math.abs(sw) > 1e-6 && tEnd > 1e-6) {
    const spanRad = Math.abs(sw * tEnd);
    const steps = Math.max(4, Math.min(36, Math.ceil(spanRad / (Math.PI / 18))));
    let lastPt = mapPt(seg.from[2], Math.abs(seg.from[0]));
    ctx.moveTo(lastPt[0], lastPt[1]);
    for (let k = 1; k <= steps; k++) {
      const pt = (k === steps && tEnd >= 1 - 1e-6)
        ? seg.to
        : evalLatheSegmentPoint(seg, (tEnd * k) / steps);
      lastPt = mapPt(pt[2], Math.abs(pt[0]));
      ctx.lineTo(lastPt[0], lastPt[1]);
    }
    return lastPt;
  }
  const r0 = Math.abs(seg.from[0]);
  const z0 = seg.from[2];
  const r1 = lerp(r0, Math.abs(seg.to[0]), tEnd);
  const z1 = lerp(z0, seg.to[2], tEnd);
  const p0 = mapPt(z0, r0);
  const p1 = mapPt(z1, r1);
  ctx.moveTo(p0[0], p0[1]);
  ctx.lineTo(p1[0], p1[1]);
  return p1;
}

/**
 * Decode Base64 little-endian Int16 height grid -> Float32Array in mm.
 * Zero-copy passthrough when heights arrive already decoded as Float32Array
 * (e.g., from the off-main-thread compiler worker).
 * Falls back cleanly to plain numeric arrays if provided.
 */
export function decodeHeightGrid(b64, scale, fallbackArr) {
  if (b64 instanceof Float32Array) return b64;
  if (fallbackArr instanceof Float32Array) return fallbackArr;
  if (b64 && typeof b64 === 'string') {
    const s = scale || 0.01;
    if (typeof atob === 'function') {
      const bin = atob(b64);
      const count = bin.length >> 1;
      const out = new Float32Array(count);
      for (let i = 0, j = 0; i < count; i++, j += 2) {
        const val = ((bin.charCodeAt(j) | (bin.charCodeAt(j + 1) << 8)) << 16) >> 16;
        out[i] = val * s;
      }
      return out;
    }
    if (typeof Buffer !== 'undefined') {
      const bytes = Buffer.from(b64, 'base64');
      const count = bytes.length >> 1;
      const out = new Float32Array(count);
      for (let i = 0, j = 0; i < count; i++, j += 2) {
        const val = ((bytes[j] | (bytes[j + 1] << 8)) << 16) >> 16;
        out[i] = val * s;
      }
      return out;
    }
  }
  if (fallbackArr && fallbackArr.length) {
    return Float32Array.from(fallbackArr);
  }
  return null;
}

/* ===== OPERATION-SCOPED TOOLPATH FILTERING (v0.27.0 — OP | STEP | SETUP) ===== */

const _NON_CUTTING_SEG_KINDS = new Set(['pause', 'tailstock_engage', 'tailstock_retract']);
const _NON_CUTTING_OP_KINDS = new Set([
  'setup_end',
  'pause',
  'optional_stop',
  'check_tool',
  'clamp_swap',
  'dwell',
  'tool_change',
  'bar_stop',
  'tailstock_engage',
  'tailstock_retract',
]);

function _isNonCuttingMetaSegment(seg) {
  if (!seg) return true;
  const kind = String(seg.kind || '').toLowerCase();
  if (_NON_CUTTING_SEG_KINDS.has(kind)) return true;
  const opKind = String(seg.op_kind || '').toLowerCase();
  if (opKind && _NON_CUTTING_OP_KINDS.has(opKind)) return true;
  return false;
}

function _isCuttingMotionSegment(seg) {
  if (!seg || _isNonCuttingMetaSegment(seg)) return false;
  const kind = String(seg.kind || '').toLowerCase();
  return kind !== 'rapid';
}

function _resolvePlayPosSegmentIndex(playPos, total) {
  if (total <= 0) return -1;
  const p = Number(playPos);
  if (!Number.isFinite(p) || p >= total) return total - 1;
  if (p <= 0) return 0;
  const fl = Math.floor(p);
  // Exact positive integer playPos (e.g. scrubber tick, stepBy, jumpToStep = lastSegIdx + 1)
  // represents completion of segments [0..fl-1]; segment `fl` has not started yet.
  if (p - fl < 1e-6) {
    return clamp(fl - 1, 0, total - 1);
  }
  return clamp(fl, 0, total - 1);
}

/**
 * Assign a deterministic `opGroupId` to every segment in a setup so individual
 * operations inside the same step (e.g. `slot_l pocket`, `slot_l profile_inside`,
 * `slot_r pocket`, `slot_r profile_inside`) are cleanly distinguished via
 * `(step_index, source_line, op_kind)`, with contiguous `(step_index, op_kind, tool_idx)`
 * fallback when `source_line` is absent/0 (e.g. G-code replay).
 */
export function computeSegmentOpGroups(segments) {
  const segs = Array.isArray(segments) ? segments : [];
  const total = segs.length;
  const segmentGroupIds = new Int32Array(total);
  const groups = [];
  const bySourceLine = new Map();
  const byStepIndex = new Map();
  const keyToGroupId = new Map();

  let prevFallbackSig = null;
  let prevFallbackGroupId = -1;

  for (let i = 0; i < total; i++) {
    const seg = segs[i];
    const stepIndex = Number.isFinite(Number(seg?.step_index)) ? Number(seg.step_index) : 0;
    const rawLine = Number(seg?.source_line);
    const sourceLine = Number.isFinite(rawLine) && rawLine > 0 ? Math.trunc(rawLine) : 0;
    const opKind = String(seg?.op_kind || '');
    const toolId =
      seg?.tool_idx !== undefined && seg?.tool_idx !== null
        ? String(seg.tool_idx)
        : String(seg?.tool_name || '');
    const isMeta = _isNonCuttingMetaSegment(seg);
    const isCutting = _isCuttingMotionSegment(seg);

    let groupId;
    if (sourceLine > 0) {
      prevFallbackSig = null;
      prevFallbackGroupId = -1;
      const key = `s:${stepIndex}|l:${sourceLine}|op:${opKind}`;
      const existing = keyToGroupId.get(key);
      if (existing !== undefined) {
        groupId = existing;
      } else {
        groupId = groups.length;
        keyToGroupId.set(key, groupId);
        groups.push({
          opGroupId: groupId,
          key,
          stepIndex,
          sourceLine,
          opKind,
          toolId,
          startIdx: i,
          endIdx: i + 1,
          count: 0,
          hasCutting: false,
          isMeta,
        });
        let list = bySourceLine.get(sourceLine);
        if (!list) {
          list = [];
          bySourceLine.set(sourceLine, list);
        }
        list.push(groupId);
      }
    } else {
      const fallbackSig = `s:${stepIndex}|op:${opKind}|t:${toolId}`;
      if (prevFallbackSig === fallbackSig && prevFallbackGroupId >= 0) {
        groupId = prevFallbackGroupId;
      } else {
        groupId = groups.length;
        prevFallbackSig = fallbackSig;
        prevFallbackGroupId = groupId;
        groups.push({
          opGroupId: groupId,
          key: `g:${groupId}|${fallbackSig}`,
          stepIndex,
          sourceLine: 0,
          opKind,
          toolId,
          startIdx: i,
          endIdx: i + 1,
          count: 0,
          hasCutting: false,
          isMeta,
        });
      }
    }

    segmentGroupIds[i] = groupId;
    const grp = groups[groupId];
    if (i < grp.startIdx) grp.startIdx = i;
    if (i + 1 > grp.endIdx) grp.endIdx = i + 1;
    grp.count += 1;
    if (isCutting) grp.hasCutting = true;
    if (!isMeta) grp.isMeta = false;

    let stInfo = byStepIndex.get(stepIndex);
    if (!stInfo) {
      stInfo = {
        stepIndex,
        startIdx: i,
        endIdx: i + 1,
        cuttingStartIdx: isMeta ? -1 : i,
        cuttingEndIdx: isMeta ? -1 : i + 1,
        hasCutting: isCutting,
        hasNonMeta: !isMeta,
        groupIds: [],
      };
      byStepIndex.set(stepIndex, stInfo);
    } else {
      if (i < stInfo.startIdx) stInfo.startIdx = i;
      if (i + 1 > stInfo.endIdx) stInfo.endIdx = i + 1;
      if (!isMeta) {
        if (stInfo.cuttingStartIdx === -1 || i < stInfo.cuttingStartIdx) stInfo.cuttingStartIdx = i;
        if (i + 1 > stInfo.cuttingEndIdx) stInfo.cuttingEndIdx = i + 1;
        stInfo.hasNonMeta = true;
      }
      if (isCutting) stInfo.hasCutting = true;
    }
    if (stInfo.groupIds.length === 0 || stInfo.groupIds[stInfo.groupIds.length - 1] !== groupId) {
      if (!stInfo.groupIds.includes(groupId)) {
        stInfo.groupIds.push(groupId);
      }
    }
  }

  return {
    segmentGroupIds,
    groups,
    bySourceLine,
    byStepIndex,
  };
}

/**
 * Resolve visible segment range & scope metadata for `scope` in `'op' | 'step' | 'setup'`.
 *
 * - `'setup'` -> all segments `[0, segments.length)`
 * - `'step'`  -> all segments matching active step (`focusedStepIndex` if explicitly focused,
 *                else active segment at `playPos`, falling back to nearest preceding cutting
 *                segment when at `SETUP_END` or on a `PAUSE`/`CHECK_TOOL`)
 * - `'op'`    -> ONLY segments belonging to the single active operation (`focusedLine` if an
 *                op line is focused, else operation at `playPos`, falling back to nearest
 *                preceding cutting operation at `SETUP_END` or `PAUSE`/`CHECK_TOOL`)
 */
export function resolveVisibleToolpathRange(
  segments,
  opGroups,
  { scope = 'op', playPos = null, focusedLine = null, focusedStepIndex = null } = {}
) {
  const segs = Array.isArray(segments) ? segments : [];
  const total = segs.length;
  const normScope = scope === 'step' || scope === 'setup' ? scope : 'op';

  if (total === 0) {
    return {
      scope: normScope,
      startIdx: 0,
      endIdx: 0,
      opGroupId: null,
      stepIndex: null,
      sourceLine: null,
      opKind: null,
      focused: false,
      cacheKey: `${normScope}:empty`,
    };
  }

  if (normScope === 'setup') {
    return {
      scope: 'setup',
      startIdx: 0,
      endIdx: total,
      opGroupId: null,
      stepIndex: null,
      sourceLine: null,
      opKind: null,
      focused: false,
      cacheKey: `setup:0:${total}`,
    };
  }

  const og =
    opGroups && opGroups.segmentGroupIds && opGroups.segmentGroupIds.length === total
      ? opGroups
      : computeSegmentOpGroups(segs);

  const effectivePlayPos = playPos === null || playPos === undefined ? total : playPos;
  const fLine = Number(focusedLine);
  const hasFocusedLine = Number.isFinite(fLine) && fLine > 0;
  const hasFocusedStep =
    focusedStepIndex !== null &&
    focusedStepIndex !== undefined &&
    Number.isFinite(Number(focusedStepIndex));
  const fStep = hasFocusedStep ? Number(focusedStepIndex) : null;

  const findNearestCuttingGroupId = (startSegIdx) => {
    const curGid = og.segmentGroupIds[startSegIdx];
    const curGrp = og.groups[curGid];
    if (curGrp && curGrp.hasCutting && !curGrp.isMeta) return curGid;

    // Walk backward first (handles SETUP_END, PAUSE, CHECK_TOOL cleanly!)
    for (let k = startSegIdx - 1; k >= 0; k--) {
      const gid = og.segmentGroupIds[k];
      const g = og.groups[gid];
      if (g && g.hasCutting && !g.isMeta) return gid;
    }

    // Forward fallback if paused on a leading checkpoint before the first cut
    for (let k = startSegIdx + 1; k < total; k++) {
      const gid = og.segmentGroupIds[k];
      const g = og.groups[gid];
      if (g && g.hasCutting && !g.isMeta) return gid;
    }

    // Degenerate rapid-only fallback: nearest non-meta group
    if (curGrp && !curGrp.isMeta) return curGid;
    for (let k = startSegIdx - 1; k >= 0; k--) {
      const gid = og.segmentGroupIds[k];
      if (og.groups[gid] && !og.groups[gid].isMeta) return gid;
    }
    for (let k = startSegIdx + 1; k < total; k++) {
      const gid = og.segmentGroupIds[k];
      if (og.groups[gid] && !og.groups[gid].isMeta) return gid;
    }
    return curGid;
  };

  if (normScope === 'step') {
    let targetStep = null;
    let isFocused = false;

    if (hasFocusedStep) {
      const stInfo = og.byStepIndex.get(fStep);
      if (stInfo && (stInfo.hasCutting || stInfo.hasNonMeta)) {
        targetStep = fStep;
        isFocused = true;
      }
    }
    if (targetStep === null && hasFocusedLine) {
      const gids = og.bySourceLine.get(Math.trunc(fLine));
      if (gids && gids.length > 0) {
        const picked =
          gids.map((id) => og.groups[id]).find((g) => g && g.hasCutting && !g.isMeta) ||
          og.groups[gids[0]];
        if (picked) {
          targetStep = picked.stepIndex;
          isFocused = true;
        }
      }
    }
    if (targetStep === null) {
      const activeIdx = _resolvePlayPosSegmentIndex(effectivePlayPos, total);
      const gid = findNearestCuttingGroupId(activeIdx);
      const grp = og.groups[gid];
      targetStep = grp ? grp.stepIndex : 0;
    }

    const stInfo = og.byStepIndex.get(targetStep);
    if (!stInfo) {
      return {
        scope: 'step',
        startIdx: 0,
        endIdx: total,
        opGroupId: null,
        stepIndex: targetStep,
        sourceLine: null,
        opKind: null,
        focused: isFocused,
        cacheKey: `step:${targetStep}:0:${total}`,
      };
    }
    const startIdx =
      stInfo.hasNonMeta && stInfo.cuttingStartIdx >= 0 ? stInfo.cuttingStartIdx : stInfo.startIdx;
    const endIdx =
      stInfo.hasNonMeta && stInfo.cuttingEndIdx >= 0 ? stInfo.cuttingEndIdx : stInfo.endIdx;
    return {
      scope: 'step',
      startIdx,
      endIdx,
      opGroupId: null,
      stepIndex: targetStep,
      sourceLine: null,
      opKind: null,
      focused: isFocused,
      cacheKey: `step:${targetStep}:${startIdx}:${endIdx}:${isFocused ? 1 : 0}`,
    };
  }

  // normScope === 'op'
  let targetGrp = null;
  let isFocused = false;

  if (hasFocusedLine) {
    const gids = og.bySourceLine.get(Math.trunc(fLine));
    if (gids && gids.length > 0) {
      const cands = gids.map((id) => og.groups[id]).filter(Boolean);
      targetGrp =
        (hasFocusedStep ? cands.find((g) => g.stepIndex === fStep && g.hasCutting && !g.isMeta) : null) ||
        cands.find((g) => g.hasCutting && !g.isMeta) ||
        (hasFocusedStep ? cands.find((g) => g.stepIndex === fStep && !g.isMeta) : null) ||
        cands.find((g) => !g.isMeta) ||
        null;
      if (targetGrp) isFocused = true;
    }
  }

  if (!targetGrp) {
    const activeIdx = _resolvePlayPosSegmentIndex(effectivePlayPos, total);
    const gid = findNearestCuttingGroupId(activeIdx);
    targetGrp = og.groups[gid] || og.groups[0];
  }

  return {
    scope: 'op',
    startIdx: targetGrp.startIdx,
    endIdx: targetGrp.endIdx,
    opGroupId: targetGrp.opGroupId,
    stepIndex: targetGrp.stepIndex,
    sourceLine: targetGrp.sourceLine > 0 ? targetGrp.sourceLine : null,
    opKind: targetGrp.opKind || null,
    focused: isFocused,
    cacheKey: `op:${targetGrp.opGroupId}:${targetGrp.startIdx}:${targetGrp.endIdx}:${isFocused ? 1 : 0}`,
  };
}

/* ===== WEBGL1 SHADERS (EXACT MATCH WITH 2D OVERLAY PROJECTION) ===== */

const VERT_SRC = `
attribute vec3 aPos;
attribute vec3 aNorm;
attribute vec3 aColor;

uniform vec3 uCenter;
uniform vec2 uYaw;      // (cosY, sinY)
uniform vec2 uPitch;    // (cosP, sinP)
uniform vec4 uViewport; // (W, H, centerX, centerY)
uniform vec2 uScaleSpan;// (scale, span)
uniform mat3 uPartRot;
uniform vec3 uPartPivot;

varying vec3 vNorm;
varying vec3 vColor;

void main() {
  vec3 pWorld = uPartPivot + uPartRot * (aPos - uPartPivot);
  vec3 r = pWorld - uCenter;
  float x1 = r.x * uYaw.x - r.y * uYaw.y;
  float y1 = r.x * uYaw.y + r.y * uYaw.x;
  float y2 = y1 * uPitch.y + r.z * uPitch.x;
  float zEye = y1 * uPitch.x - r.z * uPitch.y;

  float W = uViewport.x;
  float H = uViewport.y;
  float cx = uViewport.z;
  float cy = uViewport.w;
  float sc = uScaleSpan.x;
  float sp = uScaleSpan.y;

  float ndcX = (2.0 * (cx + x1 * sc)) / W - 1.0;
  float ndcY = 1.0 - (2.0 * (cy - y2 * sc)) / H;
  float ndcZ = clamp(zEye / (sp * 2.6), -0.98, 0.98);

  gl_Position = vec4(ndcX, ndcY, ndcZ, 1.0);

  // Transform normal by part rotation then into view space so lighting tracks tilted faces accurately
  vec3 nWorld = uPartRot * aNorm;
  float nx1 = nWorld.x * uYaw.x - nWorld.y * uYaw.y;
  float ny1 = nWorld.x * uYaw.y + nWorld.y * uYaw.x;
  float ny2 = ny1 * uPitch.y + nWorld.z * uPitch.x;
  float nzEye = -(ny1 * uPitch.x - nWorld.z * uPitch.y);
  vNorm = normalize(vec3(nx1, ny2, nzEye));
  vColor = aColor;
}
`;

const FRAG_SRC = `
precision mediump float;

uniform float uAlpha;

varying vec3 vNorm;
varying vec3 vColor;

void main() {
  vec3 N = normalize(vNorm);
  if (!gl_FrontFacing) N = -N;

  // 3-point CAD studio lighting in view space (+Z points toward viewer, +Y up, +X right)
  vec3 L1 = normalize(vec3(0.42, 0.58, 0.78));   // key light upper-right-front
  vec3 L2 = normalize(vec3(-0.65, -0.25, 0.55)); // cool fill light left-front
  vec3 V  = vec3(0.0, 0.0, 1.0);

  float diff1 = max(dot(N, L1), 0.0);
  float diff2 = max(dot(N, L2), 0.0);

  vec3 H = normalize(L1 + V);
  float spec = pow(max(dot(N, H), 0.0), 18.0) * 0.09;

  // Clean matte neutral machined-metal shading (no glossy plastic sheen)
  float hemi = 0.40 + 0.08 * N.y;
  vec3 lit = vColor * (hemi + diff1 * 0.48 + diff2 * 0.22) + vec3(spec);

  gl_FragColor = vec4(clamp(lit, 0.0, 1.0), uAlpha);
}
`;

const LINE_VERT_SRC = `
attribute vec3 aPos;
attribute vec3 aColor;

uniform vec3 uCenter;
uniform vec2 uYaw;
uniform vec2 uPitch;
uniform vec4 uViewport;
uniform vec2 uScaleSpan;
uniform mat3 uPartRot;
uniform vec3 uPartPivot;

varying vec3 vColor;

void main() {
  vec3 pWorld = uPartPivot + uPartRot * (aPos - uPartPivot);
  vec3 r = pWorld - uCenter;
  float x1 = r.x * uYaw.x - r.y * uYaw.y;
  float y1 = r.x * uYaw.y + r.y * uYaw.x;
  float y2 = y1 * uPitch.y + r.z * uPitch.x;
  float zEye = y1 * uPitch.x - r.z * uPitch.y;

  float W = uViewport.x;
  float H = uViewport.y;
  float cx = uViewport.z;
  float cy = uViewport.w;
  float sc = uScaleSpan.x;
  float sp = uScaleSpan.y;

  float ndcX = (2.0 * (cx + x1 * sc)) / W - 1.0;
  float ndcY = 1.0 - (2.0 * (cy - y2 * sc)) / H;
  float ndcZ = clamp(zEye / (sp * 2.6), -0.98, 0.98) - 0.00005;

  gl_Position = vec4(ndcX, ndcY, ndcZ, 1.0);
  vColor = aColor;
}
`;

const LINE_FRAG_SRC = `
precision mediump float;
varying vec3 vColor;
void main() {
  gl_FragColor = vec4(vColor, 1.0);
}
`;

/**
 * Reusable scratch buffers for zero-GC dirty-tile WebGL heightfield mesh builds.
 */
export function createHeightTileScratch() {
  return {
    cellCount: 0,
    cellNx: null,
    cellNy: null,
    cellNz: null,
    botCellCount: 0,
    botNx: null,
    botNy: null,
    botNz: null,
    cn00: new Float32Array(3),
    cn10: new Float32Array(3),
    cn11: new Float32Array(3),
    cn01: new Float32Array(3),
    rgb: new Float32Array(3),
    verts: new Float32Array(65536),
  };
}

/**
 * Build an interleaved Float32Array [x,y,z, nx,ny,nz, r,g,b] solid triangle mesh
 * for a single spatial tile `[tileX0, tileX1) × [tileY0, tileY1)` of a dual-surface
 * height field (`heights` top + optional `bottomZ` underside) with edge-aware smooth
 * vertex normals on ramps/chamfers/curved surfaces while preserving razor-sharp 90°
 * vertical walls, plus optional STEP diff or Compare Plan-vs-G-Code deviation heatmap.
 *
 * Uses reusable `scratch` typed arrays so steady-state frame updates perform ZERO
 * per-frame multi-MB allocations. Returns a zero-copy `subarray` view over `scratch.verts`
 * (upload to WebGL immediately before reusing `scratch` for the next tile).
 */
export function buildSolidHeightTileMesh(
  heights,
  M,
  tileX0,
  tileY0,
  tileX1,
  tileY1,
  scratch = null,
  cellDiff = null,
  bottomZ = null,
  compareHeatmap = null
) {
  const nx = M.nx;
  const ny = M.ny;
  const cellCount = nx * ny;
  const xStart = Math.max(0, Math.min(nx, tileX0 | 0));
  const xEnd = Math.max(xStart, Math.min(nx, tileX1 | 0));
  const yStart = Math.max(0, Math.min(ny, tileY0 | 0));
  const yEnd = Math.max(yStart, Math.min(ny, tileY1 | 0));
  if (xStart >= xEnd || yStart >= yEnd || cellCount <= 0) {
    return { data: new Float32Array(0), vertexCount: 0 };
  }

  const sc = scratch || createHeightTileScratch();
  const [xMin, yMin, zMin] = M.stock_min;
  const [xMax, yMax, zMax] = M.stock_max;
  const dx = (xMax - xMin) / nx;
  const dy = (yMax - yMin) / ny;
  const cellSize = Math.max(dx, dy);
  const zSpan = Math.max(1.0, zMax - zMin);
  const wallThresh = 0.02;
  const slopeClamp = cellSize * 2.1;   // > ~64 deg treated as vertical cliff, not slope
  const smoothThresh = cellSize * 1.2; // Edge-aware corner normal smoothing threshold (razor-sharp vertical walls)

  const hasBottom = Boolean(bottomZ && bottomZ.length === cellCount);
  const zMinSolid = zMin + 0.04;

  // Pass 1: count quads inside this tile so we know exact vertex buffer size
  // Void cells (heights[idx] <= bottomZ[idx] + 0.04: through-holes, through-slots, trimmed outer profiles)
  // are omitted so openings and cut-out silhouettes render cleanly as true open voids!
  let quadCount = 0;
  for (let iy = yStart; iy < yEnd; iy++) {
    const row = iy * nx;
    let inBottomRun = false;
    for (let ix = xStart; ix < xEnd; ix++) {
      const idx = row + ix;
      const z = heights[idx];
      const zb = hasBottom ? bottomZ[idx] : zMin;
      if (!(z > zb + 0.04)) {
        if (!hasBottom && inBottomRun) {
          quadCount++;
          inBottomRun = false;
        }
        continue;
      }
      quadCount++; // top quad
      if (hasBottom) {
        quadCount++; // sculpted underside quad
      } else if (!inBottomRun) {
        inBottomRun = true;
      }

      // -X exposed or through-wall
      if (ix === 0 || !(heights[idx - 1] > (hasBottom ? bottomZ[idx - 1] + 0.04 : zMinSolid))) quadCount++;
      // +X exposed/through-wall or interior top/bottom step-walls
      if (ix + 1 === nx || !(heights[idx + 1] > (hasBottom ? bottomZ[idx + 1] + 0.04 : zMinSolid))) {
        quadCount++;
      } else {
        const zN = heights[idx + 1];
        const zbN = hasBottom ? bottomZ[idx + 1] : zMin;
        if (z - (zb > zN ? zb : zN) > wallThresh) quadCount++;
        if ((z < zbN ? z : zbN) - zb > wallThresh) quadCount++;
        if (zN - (zbN > z ? zbN : z) > wallThresh) quadCount++;
        if ((zN < zb ? zN : zb) - zbN > wallThresh) quadCount++;
      }
      // -Y exposed or through-wall
      if (iy === 0 || !(heights[idx - nx] > (hasBottom ? bottomZ[idx - nx] + 0.04 : zMinSolid))) quadCount++;
      // +Y exposed/through-wall or interior top/bottom step-walls
      if (iy + 1 === ny || !(heights[idx + nx] > (hasBottom ? bottomZ[idx + nx] + 0.04 : zMinSolid))) {
        quadCount++;
      } else {
        const zN = heights[idx + nx];
        const zbN = hasBottom ? bottomZ[idx + nx] : zMin;
        if (z - (zb > zN ? zb : zN) > wallThresh) quadCount++;
        if ((z < zbN ? z : zbN) - zb > wallThresh) quadCount++;
        if (zN - (zbN > z ? zbN : z) > wallThresh) quadCount++;
        if ((zN < zb ? zN : zb) - zbN > wallThresh) quadCount++;
      }
    }
    if (!hasBottom && inBottomRun) quadCount++;
  }

  if (quadCount === 0) {
    return { data: sc.verts.subarray(0, 0), vertexCount: 0 };
  }

  // Ensure reusable per-cell normal scratch buffers match grid size
  if (!sc.cellNx || sc.cellCount < cellCount) {
    sc.cellCount = cellCount;
    sc.cellNx = new Float32Array(cellCount);
    sc.cellNy = new Float32Array(cellCount);
    sc.cellNz = new Float32Array(cellCount);
  }
  const cellNx = sc.cellNx;
  const cellNy = sc.cellNy;
  const cellNz = sc.cellNz;

  let botNx = null;
  let botNy = null;
  let botNz = null;
  if (hasBottom) {
    if (!sc.botNx || sc.botCellCount < cellCount) {
      sc.botCellCount = cellCount;
      sc.botNx = new Float32Array(cellCount);
      sc.botNy = new Float32Array(cellCount);
      sc.botNz = new Float32Array(cellCount);
    }
    botNx = sc.botNx;
    botNy = sc.botNy;
    botNz = sc.botNz;
  }

  // Pass 1b: precompute per-cell local surface normals ONLY for this tile + 1-cell halo
  // so edge-aware smooth corner averaging matches full-grid normals bit-for-bit across tile seams!
  const normX0 = xStart > 0 ? xStart - 1 : 0;
  const normX1 = xEnd < nx ? xEnd + 1 : nx;
  const normY0 = yStart > 0 ? yStart - 1 : 0;
  const normY1 = yEnd < ny ? yEnd + 1 : ny;

  for (let iy = normY0; iy < normY1; iy++) {
    const row = iy * nx;
    for (let ix = normX0; ix < normX1; ix++) {
      const idx = row + ix;
      const z = heights[idx];
      const zb = hasBottom ? bottomZ[idx] : zMin;
      if (!(z > zb + 0.04)) continue;

      const solidL = ix > 0 && (heights[idx - 1] > (hasBottom ? bottomZ[idx - 1] + 0.04 : zMinSolid));
      const solidR = ix + 1 < nx && (heights[idx + 1] > (hasBottom ? bottomZ[idx + 1] + 0.04 : zMinSolid));
      const solidD = iy > 0 && (heights[idx - nx] > (hasBottom ? bottomZ[idx - nx] + 0.04 : zMinSolid));
      const solidU = iy + 1 < ny && (heights[idx + nx] > (hasBottom ? bottomZ[idx + nx] + 0.04 : zMinSolid));

      let gx = 0;
      const dL = solidL ? z - heights[idx - 1] : Infinity;
      const dR = solidR ? heights[idx + 1] - z : Infinity;
      const okL = solidL && Math.abs(dL) <= slopeClamp;
      const okR = solidR && Math.abs(dR) <= slopeClamp;
      if (okL && okR) gx = (dL + dR) / (2 * dx);
      else if (okL) gx = dL / dx;
      else if (okR) gx = dR / dx;

      let gy = 0;
      const dD = solidD ? z - heights[idx - nx] : Infinity;
      const dU = solidU ? heights[idx + nx] - z : Infinity;
      const okD = solidD && Math.abs(dD) <= slopeClamp;
      const okU = solidU && Math.abs(dU) <= slopeClamp;
      if (okD && okU) gy = (dD + dU) / (2 * dy);
      else if (okD) gy = dD / dy;
      else if (okU) gy = dU / dy;

      const len = Math.hypot(-gx, -gy, 1.0);
      if (len > 1e-9 && Number.isFinite(len)) {
        const inv = 1.0 / len;
        cellNx[idx] = -gx * inv;
        cellNy[idx] = -gy * inv;
        cellNz[idx] = inv;
      } else {
        cellNx[idx] = 0;
        cellNy[idx] = 0;
        cellNz[idx] = 1;
      }

      if (hasBottom) {
        let bgx = 0;
        const bdL = solidL ? zb - bottomZ[idx - 1] : Infinity;
        const bdR = solidR ? bottomZ[idx + 1] - zb : Infinity;
        const bokL = solidL && Math.abs(bdL) <= slopeClamp;
        const bokR = solidR && Math.abs(bdR) <= slopeClamp;
        if (bokL && bokR) bgx = (bdL + bdR) / (2 * dx);
        else if (bokL) bgx = bdL / dx;
        else if (bokR) bgx = bdR / dx;

        let bgy = 0;
        const bdD = solidD ? zb - bottomZ[idx - nx] : Infinity;
        const bdU = solidU ? bottomZ[idx + nx] - zb : Infinity;
        const bokD = solidD && Math.abs(bdD) <= slopeClamp;
        const bokU = solidU && Math.abs(bdU) <= slopeClamp;
        if (bokD && bokU) bgy = (bdD + bdU) / (2 * dy);
        else if (bokD) bgy = bdD / dy;
        else if (bokU) bgy = bdU / dy;

        const bLen = Math.hypot(bgx, bgy, 1.0);
        if (bLen > 1e-9 && Number.isFinite(bLen)) {
          const bInv = 1.0 / bLen;
          botNx[idx] = bgx * bInv;
          botNy[idx] = bgy * bInv;
          botNz[idx] = -bInv;
        } else {
          botNx[idx] = 0;
          botNy[idx] = 0;
          botNz[idx] = -1;
        }
      }
    }
  }

  // 6 vertices per quad, 9 floats per vertex — grow reusable vertex scratch buffer only when needed
  const neededFloats = quadCount * 54;
  if (!sc.verts || sc.verts.length < neededFloats) {
    let nextCap = sc.verts ? sc.verts.length : 65536;
    while (nextCap < neededFloats) nextCap *= 2;
    sc.verts = new Float32Array(nextCap);
  }
  const buf = sc.verts;
  let ptr = 0;

  const pushTri = (ax, ay, az, bx, by, bz, cx, cy, cz, nmx, nmy, nmz, r, g, b) => {
    buf[ptr++] = ax; buf[ptr++] = ay; buf[ptr++] = az;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;

    buf[ptr++] = bx; buf[ptr++] = by; buf[ptr++] = bz;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;

    buf[ptr++] = cx; buf[ptr++] = cy; buf[ptr++] = cz;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;
  };

  const pushQuad = (ax, ay, az, bx, by, bz, cx, cy, cz, dxp, dyp, dzp, nmx, nmy, nmz, r, g, b) => {
    pushTri(ax, ay, az, bx, by, bz, cx, cy, cz, nmx, nmy, nmz, r, g, b);
    pushTri(ax, ay, az, cx, cy, cz, dxp, dyp, dzp, nmx, nmy, nmz, r, g, b);
  };

  const pushSmoothQuad = (
    ax, ay, az, anx, any, anz,
    bx, by, bz, bnx, bny, bnz,
    cx, cy, cz, cnx, cny, cnz,
    dxp, dyp, dzp, dnx, dny, dnz,
    r, g, b
  ) => {
    // Tri 1: A, B, C
    buf[ptr++] = ax;  buf[ptr++] = ay;  buf[ptr++] = az;
    buf[ptr++] = anx; buf[ptr++] = any; buf[ptr++] = anz;
    buf[ptr++] = r;   buf[ptr++] = g;   buf[ptr++] = b;

    buf[ptr++] = bx;  buf[ptr++] = by;  buf[ptr++] = bz;
    buf[ptr++] = bnx; buf[ptr++] = bny; buf[ptr++] = bnz;
    buf[ptr++] = r;   buf[ptr++] = g;   buf[ptr++] = b;

    buf[ptr++] = cx;  buf[ptr++] = cy;  buf[ptr++] = cz;
    buf[ptr++] = cnx; buf[ptr++] = cny; buf[ptr++] = cnz;
    buf[ptr++] = r;   buf[ptr++] = g;   buf[ptr++] = b;

    // Tri 2: A, C, D
    buf[ptr++] = ax;  buf[ptr++] = ay;  buf[ptr++] = az;
    buf[ptr++] = anx; buf[ptr++] = any; buf[ptr++] = anz;
    buf[ptr++] = r;   buf[ptr++] = g;   buf[ptr++] = b;

    buf[ptr++] = cx;  buf[ptr++] = cy;  buf[ptr++] = cz;
    buf[ptr++] = cnx; buf[ptr++] = cny; buf[ptr++] = cnz;
    buf[ptr++] = r;   buf[ptr++] = g;   buf[ptr++] = b;

    buf[ptr++] = dxp; buf[ptr++] = dyp; buf[ptr++] = dzp;
    buf[ptr++] = dnx; buf[ptr++] = dny; buf[ptr++] = dnz;
    buf[ptr++] = r;   buf[ptr++] = g;   buf[ptr++] = b;
  };

  // Scratch vectors for zero-GC edge-aware corner normal averaging & color computation
  const cn00 = sc.cn00;
  const cn10 = sc.cn10;
  const cn11 = sc.cn11;
  const cn01 = sc.cn01;
  const rgb = sc.rgb;

  const smoothCornerNormal = (out, gcx, gcy, zRef, fbNx, fbNy, fbNz, gridZ, nxArr, nyArr, nzArr) => {
    let sx = 0;
    let sy = 0;
    let sz = 0;
    for (let oy = -1; oy <= 0; oy++) {
      const cy = gcy + oy;
      if (cy < 0 || cy >= ny) continue;
      const rOff = cy * nx;
      for (let ox = -1; ox <= 0; ox++) {
        const cx = gcx + ox;
        if (cx < 0 || cx >= nx) continue;
        const nIdx = rOff + cx;
        if (!(heights[nIdx] > (hasBottom ? bottomZ[nIdx] + 0.04 : zMinSolid))) continue;
        if (Math.abs(gridZ[nIdx] - zRef) <= smoothThresh) {
          sx += nxArr[nIdx];
          sy += nyArr[nIdx];
          sz += nzArr[nIdx];
        }
      }
    }
    const len = Math.hypot(sx, sy, sz);
    if (len > 1e-9 && Number.isFinite(len)) {
      const inv = 1.0 / len;
      out[0] = sx * inv;
      out[1] = sy * inv;
      out[2] = sz * inv;
    } else {
      out[0] = fbNx;
      out[1] = fbNy;
      out[2] = fbNz;
    }
  };

  const hmDelta = compareHeatmap?.deltaZ && compareHeatmap.deltaZ.length === cellCount
    ? compareHeatmap.deltaZ
    : null;
  const hmTol = Number(compareHeatmap?.tol ?? 0.05);
  const hmScale = Math.max(hmTol * 9, 0.45);

  const fillHeatmapColor = (dz, isWall) => {
    const dim = isWall ? 0.80 : 1.0;
    if (Math.abs(dz) <= hmTol) {
      rgb[0] = 0.13 * dim;
      rgb[1] = 0.77 * dim;
      rgb[2] = 0.45 * dim;
      return;
    }
    if (dz > hmTol) {
      const t = clamp((dz - hmTol) / hmScale, 0, 1);
      rgb[0] = lerp(0.98, 0.94, t) * dim;
      rgb[1] = lerp(0.84, 0.18, t) * dim;
      rgb[2] = lerp(0.14, 0.16, t) * dim;
      return;
    }
    const t = clamp((-dz - hmTol) / hmScale, 0, 1);
    rgb[0] = lerp(0.10, 0.12, t) * dim;
    rgb[1] = lerp(0.84, 0.34, t) * dim;
    rgb[2] = lerp(0.94, 0.96, t) * dim;
  };

  // Brushed CNC-machined aluminum/steel color palette (zero-allocation writers into `rgb`)
  const fillTopColor = (z, nZ, st, cellIdx) => {
    if (hmDelta) {
      fillHeatmapColor(hmDelta[cellIdx], false);
      return;
    }
    if (st === 1) { rgb[0] = 0.98; rgb[1] = 0.34; rgb[2] = 0.22; return; }
    if (st === 2) { rgb[0] = 0.96; rgb[1] = 0.14; rgb[2] = 0.22; return; }
    if (nZ < 0.94 && nZ > 0.30) {
      rgb[0] = 0.80; rgb[1] = 0.89; rgb[2] = 0.96;
      return;
    }
    if (z >= zMax - 0.08) {
      rgb[0] = 0.70; rgb[1] = 0.74; rgb[2] = 0.79;
      return;
    }
    const normZ = clamp((z - zMin) / zSpan, 0, 1);
    rgb[0] = lerp(0.46, 0.84, normZ);
    rgb[1] = lerp(0.66, 0.88, normZ);
    rgb[2] = lerp(0.80, 0.92, normZ);
  };

  const fillBottomColor = (zb, bnZ) => {
    const absNz = Math.abs(bnZ);
    if (absNz < 0.94 && absNz > 0.30) {
      rgb[0] = 0.80; rgb[1] = 0.89; rgb[2] = 0.96;
      return;
    }
    if (zb <= zMin + 0.08) {
      rgb[0] = 0.78; rgb[1] = 0.84; rgb[2] = 0.90;
      return;
    }
    const depthNorm = clamp((zb - zMin) / zSpan, 0, 1);
    rgb[0] = lerp(0.76, 0.46, depthNorm);
    rgb[1] = lerp(0.84, 0.65, depthNorm);
    rgb[2] = lerp(0.90, 0.80, depthNorm);
  };

  const skirtR = 0.38, skirtG = 0.44, skirtB = 0.51;
  const fillWallColor = (cellIdx, st, isSkirt, zMid) => {
    if (hmDelta) {
      fillHeatmapColor(hmDelta[cellIdx], true);
      return;
    }
    if (st === 1) { rgb[0] = 0.84; rgb[1] = 0.26; rgb[2] = 0.16; return; }
    if (st === 2) { rgb[0] = 0.78; rgb[1] = 0.10; rgb[2] = 0.18; return; }
    if (isSkirt) { rgb[0] = skirtR; rgb[1] = skirtG; rgb[2] = skirtB; return; }
    const normZ = clamp((zMid - zMin) / zSpan, 0, 1);
    rgb[0] = lerp(0.36, 0.56, normZ);
    rgb[1] = lerp(0.50, 0.67, normZ);
    rgb[2] = lerp(0.62, 0.76, normZ);
  };

  // Pass 2: emit solid cell tops, sculpted/flat bottoms, exposed/through walls, and interior step walls
  for (let iy = yStart; iy < yEnd; iy++) {
    const row = iy * nx;
    const y0 = yMin + iy * dy;
    const y1 = y0 + dy;
    let botRunStart = -1;

    for (let ix = xStart; ix < xEnd; ix++) {
      const idx = row + ix;
      const z = heights[idx];
      const zb = hasBottom ? bottomZ[idx] : zMin;
      if (!(z > zb + 0.04)) {
        if (!hasBottom && botRunStart >= 0) {
          const rx0 = xMin + botRunStart * dx;
          const rx1 = xMin + ix * dx;
          pushQuad(rx0, y1, zMin, rx1, y1, zMin, rx1, y0, zMin, rx0, y0, zMin, 0, 0, -1, 0.25, 0.30, 0.36);
          botRunStart = -1;
        }
        continue;
      }
      if (!hasBottom && botRunStart < 0) botRunStart = ix;

      const x0 = xMin + ix * dx;
      const x1 = x0 + dx;

      const solidL = ix > 0 && (heights[idx - 1] > (hasBottom ? bottomZ[idx - 1] + 0.04 : zMinSolid));
      const solidR = ix + 1 < nx && (heights[idx + 1] > (hasBottom ? bottomZ[idx + 1] + 0.04 : zMinSolid));
      const solidD = iy > 0 && (heights[idx - nx] > (hasBottom ? bottomZ[idx - nx] + 0.04 : zMinSolid));
      const solidU = iy + 1 < ny && (heights[idx + nx] > (hasBottom ? bottomZ[idx + nx] + 0.04 : zMinSolid));

      const nmx = cellNx[idx];
      const nmy = cellNy[idx];
      const nmz = cellNz[idx];

      // Edge-aware smooth corner normals for the top quad (+Z winding)
      smoothCornerNormal(cn00, ix,     iy,     z, nmx, nmy, nmz, heights, cellNx, cellNy, cellNz);
      smoothCornerNormal(cn10, ix + 1, iy,     z, nmx, nmy, nmz, heights, cellNx, cellNy, cellNz);
      smoothCornerNormal(cn11, ix + 1, iy + 1, z, nmx, nmy, nmz, heights, cellNx, cellNy, cellNz);
      smoothCornerNormal(cn01, ix,     iy + 1, z, nmx, nmy, nmz, heights, cellNx, cellNy, cellNz);

      const st = cellDiff ? cellDiff[idx] : 0;
      fillTopColor(z, nmz, st, idx);
      // Cell top quad (+Z winding) with edge-aware smooth vertex normals
      pushSmoothQuad(
        x0, y0, z, cn00[0], cn00[1], cn00[2],
        x1, y0, z, cn10[0], cn10[1], cn10[2],
        x1, y1, z, cn11[0], cn11[1], cn11[2],
        x0, y1, z, cn01[0], cn01[1], cn01[2],
        rgb[0], rgb[1], rgb[2]
      );

      // Sculpted underside quad (-Z winding, carrying Op 1 machined pockets/bosses/holes/chamfers)
      if (hasBottom) {
        const bnmx = botNx[idx];
        const bnmy = botNy[idx];
        const bnmz = botNz[idx];
        smoothCornerNormal(cn01, ix,     iy + 1, zb, bnmx, bnmy, bnmz, bottomZ, botNx, botNy, botNz);
        smoothCornerNormal(cn11, ix + 1, iy + 1, zb, bnmx, bnmy, bnmz, bottomZ, botNx, botNy, botNz);
        smoothCornerNormal(cn10, ix + 1, iy,     zb, bnmx, bnmy, bnmz, bottomZ, botNx, botNy, botNz);
        smoothCornerNormal(cn00, ix,     iy,     zb, bnmx, bnmy, bnmz, bottomZ, botNx, botNy, botNz);
        fillBottomColor(zb, bnmz);
        pushSmoothQuad(
          x0, y1, zb, cn01[0], cn01[1], cn01[2],
          x1, y1, zb, cn11[0], cn11[1], cn11[2],
          x1, y0, zb, cn10[0], cn10[1], cn10[2],
          x0, y0, zb, cn00[0], cn00[1], cn00[2],
          rgb[0], rgb[1], rgb[2]
        );
      }

      // West (-X) outer billet skirt OR through-cut wall
      if (!solidL) {
        fillWallColor(idx, st, ix === 0, (zb + z) * 0.5);
        pushQuad(x0, y1, zb, x0, y0, zb, x0, y0, z, x0, y1, z, -1, 0, 0, rgb[0], rgb[1], rgb[2]);
      }

      // East (+X) outer billet skirt, through-cut wall, OR interior top/bottom step walls
      if (!solidR) {
        fillWallColor(idx, st, ix + 1 === nx, (zb + z) * 0.5);
        pushQuad(x1, y0, zb, x1, y1, zb, x1, y1, z, x1, y0, z, 1, 0, 0, rgb[0], rgb[1], rgb[2]);
      } else {
        const zN = heights[idx + 1];
        const zbN = hasBottom ? bottomZ[idx + 1] : zMin;
        const stN = cellDiff ? cellDiff[idx + 1] : 0;
        const hiALo = zb > zN ? zb : zN;
        if (z - hiALo > wallThresh) {
          fillWallColor(idx, st, false, (hiALo + z) * 0.5);
          pushQuad(x1, y0, hiALo, x1, y1, hiALo, x1, y1, z, x1, y0, z, 1, 0, 0, rgb[0], rgb[1], rgb[2]);
        }
        const loAHi = z < zbN ? z : zbN;
        if (loAHi - zb > wallThresh) {
          fillWallColor(idx, st, false, (zb + loAHi) * 0.5);
          pushQuad(x1, y0, zb, x1, y1, zb, x1, y1, loAHi, x1, y0, loAHi, 1, 0, 0, rgb[0], rgb[1], rgb[2]);
        }
        const hiBLo = zbN > z ? zbN : z;
        if (zN - hiBLo > wallThresh) {
          fillWallColor(idx + 1, stN, false, (hiBLo + zN) * 0.5);
          pushQuad(x1, y1, hiBLo, x1, y0, hiBLo, x1, y0, zN, x1, y1, zN, -1, 0, 0, rgb[0], rgb[1], rgb[2]);
        }
        const loBHi = zN < zb ? zN : zb;
        if (loBHi - zbN > wallThresh) {
          fillWallColor(idx + 1, stN, false, (zbN + loBHi) * 0.5);
          pushQuad(x1, y1, zbN, x1, y0, zbN, x1, y0, loBHi, x1, y1, loBHi, -1, 0, 0, rgb[0], rgb[1], rgb[2]);
        }
      }

      // South (-Y) outer billet skirt OR through-cut wall
      if (!solidD) {
        fillWallColor(idx, st, iy === 0, (zb + z) * 0.5);
        pushQuad(x0, y0, zb, x1, y0, zb, x1, y0, z, x0, y0, z, 0, -1, 0, rgb[0], rgb[1], rgb[2]);
      }

      // North (+Y) outer billet skirt, through-cut wall, OR interior top/bottom step walls
      if (!solidU) {
        fillWallColor(idx, st, iy + 1 === ny, (zb + z) * 0.5);
        pushQuad(x1, y1, zb, x0, y1, zb, x0, y1, z, x1, y1, z, 0, 1, 0, rgb[0], rgb[1], rgb[2]);
      } else {
        const zN = heights[idx + nx];
        const zbN = hasBottom ? bottomZ[idx + nx] : zMin;
        const stN = cellDiff ? cellDiff[idx + nx] : 0;
        const hiALo = zb > zN ? zb : zN;
        if (z - hiALo > wallThresh) {
          fillWallColor(idx, st, false, (hiALo + z) * 0.5);
          pushQuad(x1, y1, hiALo, x0, y1, hiALo, x0, y1, z, x1, y1, z, 0, 1, 0, rgb[0], rgb[1], rgb[2]);
        }
        const loAHi = z < zbN ? z : zbN;
        if (loAHi - zb > wallThresh) {
          fillWallColor(idx, st, false, (zb + loAHi) * 0.5);
          pushQuad(x1, y1, zb, x0, y1, zb, x0, y1, loAHi, x1, y1, loAHi, 0, 1, 0, rgb[0], rgb[1], rgb[2]);
        }
        const hiBLo = zbN > z ? zbN : z;
        if (zN - hiBLo > wallThresh) {
          fillWallColor(idx + nx, stN, false, (hiBLo + zN) * 0.5);
          pushQuad(x0, y1, hiBLo, x1, y1, hiBLo, x1, y1, zN, x0, y1, zN, 0, -1, 0, rgb[0], rgb[1], rgb[2]);
        }
        const loBHi = zN < zb ? zN : zb;
        if (loBHi - zbN > wallThresh) {
          fillWallColor(idx + nx, stN, false, (zbN + loBHi) * 0.5);
          pushQuad(x0, y1, zbN, x1, y1, zbN, x1, y1, loBHi, x0, y1, loBHi, 0, -1, 0, rgb[0], rgb[1], rgb[2]);
        }
      }
    }

    if (!hasBottom && botRunStart >= 0) {
      const rx0 = xMin + botRunStart * dx;
      const rx1 = xMin + xEnd * dx;
      pushQuad(rx0, y1, zMin, rx1, y1, zMin, rx1, y0, zMin, rx0, y0, zMin, 0, 0, -1, 0.25, 0.30, 0.36);
    }
  }

  return {
    data: buf.subarray(0, ptr),
    vertexCount: ptr / 9,
  };
}

/**
 * Full-grid convenience wrapper over `buildSolidHeightTileMesh` returning an owned Float32Array.
 */
export function buildSolidHeightMesh(heights, M, cellDiff = null, bottomZ = null, compareHeatmap = null) {
  const built = buildSolidHeightTileMesh(
    heights,
    M,
    0,
    0,
    M.nx,
    M.ny,
    null,
    cellDiff,
    bottomZ,
    compareHeatmap
  );
  return {
    data: built.data.slice(),
    vertexCount: built.vertexCount,
  };
}

function x0Safe(v) { return v; }

/**
 * Append a watertight solid 3D box (6 outward-facing CCW quads, 36 verts × 9 floats)
 * into `verts` for hardware depth-buffered WebGL rendering of vise jaws & strap clamps.
 */
function appendSolidBox3D(verts, x0, x1, y0, y1, z0, z1, r, g, b) {
  const pushTri = (ax, ay, az, bx, by, bz, cx, cy, cz, nx, ny, nz) => {
    verts.push(
      ax, ay, az, nx, ny, nz, r, g, b,
      bx, by, bz, nx, ny, nz, r, g, b,
      cx, cy, cz, nx, ny, nz, r, g, b
    );
  };
  const pushQuad = (ax, ay, az, bx, by, bz, cx, cy, cz, dx, dy, dz, nx, ny, nz) => {
    pushTri(ax, ay, az, bx, by, bz, cx, cy, cz, nx, ny, nz);
    pushTri(ax, ay, az, cx, cy, cz, dx, dy, dz, nx, ny, nz);
  };
  // +Z top
  pushQuad(x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1, 0, 0, 1);
  // -Z bottom
  pushQuad(x0, y1, z0, x1, y1, z0, x1, y0, z0, x0, y0, z0, 0, 0, -1);
  // +X east
  pushQuad(x1, y0, z0, x1, y1, z0, x1, y1, z1, x1, y0, z1, 1, 0, 0);
  // -X west
  pushQuad(x0, y1, z0, x0, y0, z0, x0, y0, z1, x0, y1, z1, -1, 0, 0);
  // +Y north
  pushQuad(x1, y1, z0, x0, y1, z0, x0, y1, z1, x1, y1, z1, 0, 1, 0);
  // -Y south
  pushQuad(x0, y0, z0, x1, y0, z0, x1, y0, z1, x0, y0, z1, 0, -1, 0);
}

/**
 * Compute a deterministic fixture cache key for 3-Axis Mill WebGL solids/edges.
 * Includes active `under_supports` geometry & stage state so live edits to `risers` / `parallels`
 * immediately rebuild the 3D fixture mesh without a page reload.
 */
export function buildMill3FixtureCacheKey(M, fxCount, {
  simSource = 'plan',
  setupIdx = 0,
  theme = 'dark',
  underSupports = null,
  activeStageName = null,
  setup = null,
  sim = null,
} = {}) {
  const activeClampMask = Array.isArray(M.clamps)
    ? M.clamps.map((cl) => ((cl.installed_at_segment != null && fxCount < cl.installed_at_segment) || (cl.released_at_segment != null && fxCount >= cl.released_at_segment) ? '0' : '1')).join('')
    : '';
  const activeToeMask = Array.isArray(M.toe_clamps)
    ? M.toe_clamps.map((cl) => ((cl.installed_at_segment != null && fxCount < cl.installed_at_segment) || (cl.released_at_segment != null && fxCount >= cl.released_at_segment) ? '0' : '1')).join('')
    : '';
  const reseatedFlag = M.reseat_at_segment != null && fxCount >= M.reseat_at_segment ? '1' : '0';
  const subplateTag = M.subplate ? `sp:${M.subplate.pins?.length || 0}:${M.subplate.z_top ?? ''}` : '';
  const softJawTag = M.soft_jaw_contour ? `sj:${M.soft_jaw_depth_mm ?? ''}` : '';
  const resolvedSupports = underSupports ?? resolveUnderSupports(M, setup, sim);
  const underSupportTag = buildUnderSupportsCacheKey(resolvedSupports, fxCount, activeStageName, setup);
  return [
    simSource,
    setupIdx,
    theme,
    M.workholding_type || '',
    M.jaw_top_z_mm ?? '',
    M.front_jaw_y_mm ?? '',
    M.rear_jaw_y_mm ?? '',
    M.parallels_top_z_mm ?? '',
    M.vise_stop_x_mm ?? '',
    reseatedFlag,
    activeClampMask,
    activeToeMask,
    subplateTag,
    softJawTag,
    underSupportTag,
    (M.stock_min || []).join(','),
    (M.stock_max || []).join(','),
  ].join('|');
}

/**
 * Build WebGL vertex buffer for opaque depth-buffered 3D workholding solids:
 * under-part risers/parallels, vise jaws (offset 0.05mm outward from stock skirt to prevent Z-fighting),
 * and active (non-released) strap clamps.
 */
function buildFixtureSolidMesh(M, fullCount, opts = null) {
  const verts = [];
  const [xMin, yMin, zMin] = M.stock_min;
  const [xMax, yMax, zMax] = M.stock_max;

  // Under-part risers / parallels / stage supports (machined steel-slate #64748b / #475569)
  const rawUnderSupports = opts?.underSupports ?? resolveUnderSupports(M, opts?.setup ?? null, opts?.sim ?? null);
  const activeUnderSupports = filterActiveUnderSupports(rawUnderSupports, {
    fxCount: fullCount,
    activeStageName: opts?.activeStageName ?? null,
    setup: opts?.setup ?? null,
  });
  for (const sup of activeUnderSupports) {
    appendSolidBox3D(verts, sup.x_min, sup.x_max, sup.y_min, sup.y_max, sup.z_bottom, sup.z_top, 0.392, 0.455, 0.545);
  }

  // Vise jaws (matte dark-bronze / anodized industrial orange-steel)
  if (M.jaw_top_z_mm != null && M.workholding_type === 'vise') {
    const jz = M.jaw_top_z_mm;
    const jawYMax = typeof M.rear_jaw_y_mm === 'number' ? M.rear_jaw_y_mm : yMax;
    const jawYMin = typeof M.front_jaw_y_mm === 'number' ? M.front_jaw_y_mm : yMin;
    const pad = 10.0;
    const gap = 0.05; // eliminates Z-fighting against the stock perimeter skirt
    const vr = 0.76, vg = 0.42, vb = 0.16;
    if (jz > zMin - 5.9) {
      // Rear (+Y) vise jaw
      appendSolidBox3D(verts, xMin - 4, xMax + 4, jawYMax + gap, jawYMax + gap + pad, zMin - 6, jz, vr, vg, vb);
      // Front (-Y) vise jaw
      appendSolidBox3D(verts, xMin - 4, xMax + 4, jawYMin - gap - pad, jawYMin - gap, zMin - 6, jz, vr, vg, vb);
    }
  }

  // Active strap clamps (omitted once released at clamp_swap M00)
  if (Array.isArray(M.clamps)) {
    const cr = 0.84, cg = 0.46, cb = 0.14;
    for (const cl of M.clamps) {
      const notYetInstalled = cl.installed_at_segment != null && fullCount < cl.installed_at_segment;
      const released = cl.released_at_segment != null && fullCount >= cl.released_at_segment;
      if (notYetInstalled || released) continue;
      const zBot = cl.z_top > zMax + 0.25 ? zMax + 0.05 : zMax - 1.0;
      const zTop = Math.max(zBot + 0.5, cl.z_top);
      appendSolidBox3D(verts, cl.x_min, cl.x_max, cl.y_min, cl.y_max, zBot, zTop, cr, cg, cb);
    }
  }

  return {
    data: new Float32Array(verts),
    vertexCount: verts.length / 9,
  };
}

/**
 * Decode Base64 bit-packed 3D voxel occupancy grid (1 bit/voxel, LSB-first) -> Uint8Array.
 * Linear index: idx = (iz * ny + iy) * nx + ix; occupied iff ((bytes[idx >> 3] >> (idx & 7)) & 1) === 1.
 */
export function decodeVoxelGrid(b64) {
  if (!b64 || typeof b64 !== 'string') return null;
  const bin = atob(b64);
  const len = bin.length;
  const bytes = new Uint8Array(len);
  for (let i = 0; i < len; i++) bytes[i] = bin.charCodeAt(i);
  return bytes;
}

/**
 * Decode Base64 little-endian Float32 buffer -> Float32Array.
 */
function decodeFloat32LE(b64) {
  if (!b64 || typeof b64 !== 'string') return new Float32Array(0);
  const bin = atob(b64);
  const len = bin.length;
  const bytes = new Uint8Array(len);
  for (let i = 0; i < len; i++) bytes[i] = bin.charCodeAt(i);
  const count = len >> 2;
  const view = new DataView(bytes.buffer, bytes.byteOffset, len);
  const out = new Float32Array(count);
  for (let i = 0; i < count; i++) {
    out[i] = view.getFloat32(i * 4, true);
  }
  return out;
}

/**
 * Decode a compact binary Mill5CadMesh (pos_f32_b64, norm_f32_b64, tag_u8_b64, edges_f32_b64)
 * into interleaved WebGL1 buffers:
 * - triData: Float32Array [x,y,z, nx,ny,nz, r,g,b] × (tri_count * 3)
 * - edgeData: Float32Array [x,y,z, r,g,b] × (edge_count * 2)
 * Maps face tags (0=raw stock, 1=machined cut, 2=drilled bore, 3=chamfer) to 3-axis CAD Solid palette.
 */
export function decodeMill5CadMesh(mesh, theme = 'dark') {
  if (!mesh || !mesh.tri_count) {
    return {
      triData: new Float32Array(0),
      triCount: 0,
      edgeData: new Float32Array(0),
      edgeCount: 0,
      rawTriCount: 0,
      rawEdgeCount: 0,
    };
  }

  const pos = decodeFloat32LE(mesh.pos_f32_b64);
  const norm = decodeFloat32LE(mesh.norm_f32_b64);
  const tags = decodeVoxelGrid(mesh.tag_u8_b64);
  const edges = decodeFloat32LE(mesh.edges_f32_b64);

  const triCount = Math.min(mesh.tri_count, Math.floor(pos.length / 9), Math.floor(norm.length / 9));
  const vertCount = triCount * 3;
  const triData = new Float32Array(vertCount * 9);
  const perVertTags = Boolean(tags && tags.length >= vertCount && tags.length !== triCount);

  for (let t = 0; t < triCount; t++) {
    const triTag = tags && !perVertTags && t < tags.length ? tags[t] : 0;
    for (let k = 0; k < 3; k++) {
      const vIdx = t * 3 + k;
      const pOff = vIdx * 3;
      const nx = norm[pOff];
      const ny = norm[pOff + 1];
      const nz = norm[pOff + 2];
      const tag = perVertTags ? tags[vIdx] : triTag;

      let r, g, b;
      if (tag === 3) {
        // Chamfer / edge-break highlight
        r = 0.88; g = 0.93; b = 0.97;
      } else if (tag === 2) {
        // Precision drilled hole / bore tint
        r = 0.45; g = 0.57; b = 0.69;
      } else if (tag === 1) {
        // Bright machined silver-blue surface
        if (Math.abs(nz) > 0.72) {
          r = 0.72; g = 0.82; b = 0.90;
        } else {
          r = 0.64; g = 0.76; b = 0.86;
        }
      } else {
        // Raw stock exterior brushed aluminum-gray
        if (nz > 0.72) {
          r = 0.71; g = 0.75; b = 0.80;
        } else if (nz < -0.72) {
          r = 0.36; g = 0.41; b = 0.48;
        } else {
          r = 0.55; g = 0.61; b = 0.68;
        }
      }

      const dOff = vIdx * 9;
      triData[dOff]     = pos[pOff];
      triData[dOff + 1] = pos[pOff + 1];
      triData[dOff + 2] = pos[pOff + 2];
      triData[dOff + 3] = nx;
      triData[dOff + 4] = ny;
      triData[dOff + 5] = nz;
      triData[dOff + 6] = r;
      triData[dOff + 7] = g;
      triData[dOff + 8] = b;
    }
  }

  const edgeCount = Math.min(mesh.edge_count || 0, Math.floor(edges.length / 6));
  const edgeVertCount = edgeCount * 2;
  const edgeData = new Float32Array(edgeVertCount * 6);
  const er = theme === 'light' ? 0.12 : 0.09;
  const eg = theme === 'light' ? 0.17 : 0.14;
  const eb = theme === 'light' ? 0.24 : 0.21;

  for (let e = 0; e < edgeCount; e++) {
    const sOff = e * 6;
    const dOff = e * 12;
    edgeData[dOff]      = edges[sOff];
    edgeData[dOff + 1]  = edges[sOff + 1];
    edgeData[dOff + 2]  = edges[sOff + 2];
    edgeData[dOff + 3]  = er;
    edgeData[dOff + 4]  = eg;
    edgeData[dOff + 5]  = eb;
    edgeData[dOff + 6]  = edges[sOff + 3];
    edgeData[dOff + 7]  = edges[sOff + 4];
    edgeData[dOff + 8]  = edges[sOff + 5];
    edgeData[dOff + 9]  = er;
    edgeData[dOff + 10] = eg;
    edgeData[dOff + 11] = eb;
  }

  return {
    triData,
    triCount: vertCount,
    edgeData,
    edgeCount: edgeVertCount,
    rawTriCount: triCount,
    rawEdgeCount: edgeCount,
  };
}

/**
 * Unpack a bit-packed 3D voxel buffer into a flat 0/1 Uint8Array(nx * ny * nz) for fast neighbor lookups.
 */
function unpackVoxelOccupancy(bytes, totalCells) {
  const occ = new Uint8Array(totalCells);
  if (!bytes || !bytes.length) return occ;
  const maxBytes = bytes.length;
  for (let i = 0; i < totalCells; i++) {
    const byteIdx = i >> 3;
    if (byteIdx >= maxBytes) break;
    occ[i] = (bytes[byteIdx] >> (i & 7)) & 1;
  }
  return occ;
}

/**
 * Build an interleaved Float32Array [x,y,z, nx,ny,nz, r,g,b] exposed-face 3D surface mesh
 * from a bit-packed 5-axis 3D voxel grid, with exact outward normals for all 6 faces (±X, ±Y, ±Z),
 * subtle crevice ambient occlusion, and crisp color differentiation between raw stock exterior
 * faces vs. freshly machined interior/cut faces.
 */
function buildVoxel5AxisMesh(voxelsBytes, initBytes, M5, theme) {
  const nx = M5.nx || 0;
  const ny = M5.ny || 0;
  const nz = M5.nz || 0;
  const total = nx * ny * nz;
  if (total <= 0 || !voxelsBytes) {
    return { triData: new Float32Array(0), triCount: 0 };
  }

  const [xMin, yMin, zMin] = M5.stock_min;
  const [xMax, yMax, zMax] = M5.stock_max;
  const dx = (xMax - xMin) / nx;
  const dy = (yMax - yMin) / ny;
  const dz = (zMax - zMin) / nz;
  const zSpan = Math.max(1.0, zMax - zMin);
  const isDovetail = M5.stock_form === 'dovetail_block';
  const isLight = theme === 'light';

  const occ = unpackVoxelOccupancy(voxelsBytes, total);
  const initOcc = initBytes ? unpackVoxelOccupancy(initBytes, total) : occ;
  const strideZ = nx * ny;

  const atOcc = (ix, iy, iz) => {
    if (ix < 0 || ix >= nx || iy < 0 || iy >= ny || iz < 0 || iz >= nz) return 0;
    return occ[iz * strideZ + iy * nx + ix];
  };

  // Pass 1: count exposed faces for single exact Float32Array allocation
  let faceCount = 0;
  for (let iz = 0; iz < nz; iz++) {
    const zOff = iz * strideZ;
    for (let iy = 0; iy < ny; iy++) {
      const rowOff = zOff + iy * nx;
      for (let ix = 0; ix < nx; ix++) {
        if (!occ[rowOff + ix]) continue;
        if (ix + 1 >= nx || !occ[rowOff + ix + 1]) faceCount++;
        if (ix === 0 || !occ[rowOff + ix - 1]) faceCount++;
        if (iy + 1 >= ny || !occ[rowOff + nx + ix]) faceCount++;
        if (iy === 0 || !occ[rowOff - nx + ix]) faceCount++;
        if (iz + 1 >= nz || !occ[rowOff + strideZ + ix]) faceCount++;
        if (iz === 0 || !occ[rowOff - strideZ + ix]) faceCount++;
      }
    }
  }

  if (faceCount === 0) {
    return { triData: new Float32Array(0), triCount: 0 };
  }

  const buf = new Float32Array(faceCount * 6 * 9);
  let ptr = 0;

  const pushQuad = (ax, ay, az, bx, by, bz, cx, cy, cz, dxp, dyp, dzp, nmx, nmy, nmz, r, g, b) => {
    // Tri 1: a, b, c
    buf[ptr++] = ax; buf[ptr++] = ay; buf[ptr++] = az;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;
    buf[ptr++] = bx; buf[ptr++] = by; buf[ptr++] = bz;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;
    buf[ptr++] = cx; buf[ptr++] = cy; buf[ptr++] = cz;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;
    // Tri 2: a, c, d
    buf[ptr++] = ax; buf[ptr++] = ay; buf[ptr++] = az;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;
    buf[ptr++] = cx; buf[ptr++] = cy; buf[ptr++] = cz;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;
    buf[ptr++] = dxp; buf[ptr++] = dyp; buf[ptr++] = dzp;
    buf[ptr++] = nmx; buf[ptr++] = nmy; buf[ptr++] = nmz;
    buf[ptr++] = r; buf[ptr++] = g; buf[ptr++] = b;
  };

  // Color differentiation: raw stock exterior vs. freshly machined interior/cut faces
  const faceColor = (isMachined, normZ, isHoriz, ao) => {
    let r, g, b;
    if (isMachined) {
      // Crisp bright machined silver-cyan (like Mastercam / Vericut cut verification)
      const boost = isHoriz ? 0.05 : 0.0;
      r = lerp(0.54, 0.80, normZ) + boost;
      g = lerp(0.75, 0.91, normZ) + boost;
      b = lerp(0.88, 0.98, normZ) + boost;
    } else {
      // Uncut raw stock exterior: slightly darker brushed anodized billet slate
      if (isDovetail && normZ < 0.22) {
        r = 0.43; g = 0.48; b = 0.55;
      } else if (isHoriz) {
        r = isLight ? 0.58 : 0.62;
        g = isLight ? 0.63 : 0.67;
        b = isLight ? 0.69 : 0.73;
      } else {
        r = isLight ? 0.48 : 0.51;
        g = isLight ? 0.53 : 0.56;
        b = isLight ? 0.60 : 0.63;
      }
    }
    return [clamp(r * ao, 0, 1), clamp(g * ao, 0, 1), clamp(b * ao, 0, 1)];
  };

  // Pass 2: emit exposed outward quads with exact normals & crevice AO
  for (let iz = 0; iz < nz; iz++) {
    const zOff = iz * strideZ;
    const z0 = zMin + iz * dz;
    const z1 = z0 + dz;
    const normZ = clamp(((z0 + z1) * 0.5 - zMin) / zSpan, 0, 1);

    for (let iy = 0; iy < ny; iy++) {
      const rowOff = zOff + iy * nx;
      const y0 = yMin + iy * dy;
      const y1 = y0 + dy;

      for (let ix = 0; ix < nx; ix++) {
        const idx = rowOff + ix;
        if (!occ[idx]) continue;

        const x0 = xMin + ix * dx;
        const x1 = x0 + dx;

        // +X face (normal +1, 0, 0)
        if (ix + 1 >= nx || !occ[idx + 1]) {
          const isMach = ix + 1 < nx && initOcc[idx + 1] === 1;
          const occN = atOcc(ix + 1, iy + 1, iz) + atOcc(ix + 1, iy - 1, iz) + atOcc(ix + 1, iy, iz + 1) + atOcc(ix + 1, iy, iz - 1);
          const [r, g, b] = faceColor(isMach, normZ, false, 1.0 - occN * 0.068);
          pushQuad(x1, y0, z0, x1, y1, z0, x1, y1, z1, x1, y0, z1, 1, 0, 0, r, g, b);
        }
        // -X face (normal -1, 0, 0)
        if (ix === 0 || !occ[idx - 1]) {
          const isMach = ix > 0 && initOcc[idx - 1] === 1;
          const occN = atOcc(ix - 1, iy + 1, iz) + atOcc(ix - 1, iy - 1, iz) + atOcc(ix - 1, iy, iz + 1) + atOcc(ix - 1, iy, iz - 1);
          const [r, g, b] = faceColor(isMach, normZ, false, 1.0 - occN * 0.068);
          pushQuad(x0, y1, z0, x0, y0, z0, x0, y0, z1, x0, y1, z1, -1, 0, 0, r, g, b);
        }
        // +Y face (normal 0, +1, 0)
        if (iy + 1 >= ny || !occ[idx + nx]) {
          const isMach = iy + 1 < ny && initOcc[idx + nx] === 1;
          const occN = atOcc(ix + 1, iy + 1, iz) + atOcc(ix - 1, iy + 1, iz) + atOcc(ix, iy + 1, iz + 1) + atOcc(ix, iy + 1, iz - 1);
          const [r, g, b] = faceColor(isMach, normZ, false, 1.0 - occN * 0.068);
          pushQuad(x1, y1, z0, x0, y1, z0, x0, y1, z1, x1, y1, z1, 0, 1, 0, r, g, b);
        }
        // -Y face (normal 0, -1, 0)
        if (iy === 0 || !occ[idx - nx]) {
          const isMach = iy > 0 && initOcc[idx - nx] === 1;
          const occN = atOcc(ix + 1, iy - 1, iz) + atOcc(ix - 1, iy - 1, iz) + atOcc(ix, iy - 1, iz + 1) + atOcc(ix, iy - 1, iz - 1);
          const [r, g, b] = faceColor(isMach, normZ, false, 1.0 - occN * 0.068);
          pushQuad(x0, y0, z0, x1, y0, z0, x1, y0, z1, x0, y0, z1, 0, -1, 0, r, g, b);
        }
        // +Z face (normal 0, 0, +1)
        if (iz + 1 >= nz || !occ[idx + strideZ]) {
          const isMach = iz + 1 < nz && initOcc[idx + strideZ] === 1;
          const occN = atOcc(ix + 1, iy, iz + 1) + atOcc(ix - 1, iy, iz + 1) + atOcc(ix, iy + 1, iz + 1) + atOcc(ix, iy - 1, iz + 1);
          const [r, g, b] = faceColor(isMach, normZ, true, 1.0 - occN * 0.068);
          pushQuad(x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1, 0, 0, 1, r, g, b);
        }
        // -Z face (normal 0, 0, -1)
        if (iz === 0 || !occ[idx - strideZ]) {
          const isMach = iz > 0 && initOcc[idx - strideZ] === 1;
          const occN = atOcc(ix + 1, iy, iz - 1) + atOcc(ix - 1, iy, iz - 1) + atOcc(ix, iy + 1, iz - 1) + atOcc(ix, iy - 1, iz - 1);
          const [r, g, b] = faceColor(isMach, normZ, true, 1.0 - occN * 0.068);
          pushQuad(x0, y1, z0, x1, y1, z0, x1, y0, z0, x0, y0, z0, 0, 0, -1, r, g, b);
        }
      }
    }
  }

  return {
    triData: ptr === buf.length ? buf : buf.subarray(0, ptr),
    triCount: ptr / 9,
  };
}

/**
 * Build a crisp procedural raw-stock mesh (round bar / tube / hex bar / block) from
 * stock metadata alone so Stage-1 progressive loading displays the exact pristine
 * billet immediately (< 5 ms) — NEVER flashing a finished-part mesh before Exact 3D
 * evaluates `seg = 0` or a requested step.
 */
function buildRawStockPreviewMesh(stockObj, theme) {
  const triVerts = [];
  const edgeVerts = [];
  if (!stockObj || !Array.isArray(stockObj.stock_min) || !Array.isArray(stockObj.stock_max)) {
    return { triData: new Float32Array(0), triCount: 0, edgeData: new Float32Array(0), edgeCount: 0 };
  }
  const [xMin, yMin, zMin] = stockObj.stock_min;
  const [xMax, yMax, zMax] = stockObj.stock_max;
  const isLight = theme === 'light';
  const r = isLight ? 0.69 : 0.62;
  const g = isLight ? 0.74 : 0.67;
  const b = isLight ? 0.80 : 0.74;
  const er = isLight ? 0.14 : 0.08;
  const eg = isLight ? 0.18 : 0.11;
  const eb = isLight ? 0.24 : 0.16;
  const form = stockObj.stock_form || 'block';
  const cx = (xMin + xMax) * 0.5;
  const cy = (yMin + yMax) * 0.5;
  const rad = Math.max(1.0, Math.max(xMax - xMin, yMax - yMin) * 0.5);

  if (form === 'mill_turn_hex_bar') {
    const af = Number(stockObj.stock_across_flats_mm) || (rad * Math.sqrt(3));
    const hr = af / Math.sqrt(3);
    appendCylinderWithEdges3D(triVerts, edgeVerts, cx, cy, zMin, zMax, hr, hr, 6, r, g, b, er, eg, eb);
  } else if (
    form === 'cylinder' ||
    form === 'tube' ||
    form === 'mill_turn_bar' ||
    form === 'mill_turn_tube'
  ) {
    appendCylinderWithEdges3D(triVerts, edgeVerts, cx, cy, zMin, zMax, rad, rad, 64, r, g, b, er, eg, eb);
  } else {
    appendBoxWithEdges3D(triVerts, edgeVerts, xMin, xMax, yMin, yMax, zMin, zMax, r, g, b, er, eg, eb);
  }

  return {
    triData: new Float32Array(triVerts),
    triCount: Math.floor(triVerts.length / 9),
    edgeData: new Float32Array(edgeVerts),
    edgeCount: Math.floor(edgeVerts.length / 6),
  };
}

/**
 * Append a solid box + 12 crisp wireframe edges for 5-axis workholding & trunnion rendering.
 */
function appendBoxWithEdges3D(triVerts, edgeVerts, x0, x1, y0, y1, z0, z1, r, g, b, er, eg, eb) {
  appendSolidBox3D(triVerts, x0, x1, y0, y1, z0, z1, r, g, b);
  const pushEdge = (ax, ay, az, bx, by, bz) => {
    edgeVerts.push(ax, ay, az, er, eg, eb, bx, by, bz, er, eg, eb);
  };
  pushEdge(x0, y0, z0, x1, y0, z0); pushEdge(x1, y0, z0, x1, y1, z0);
  pushEdge(x1, y1, z0, x0, y1, z0); pushEdge(x0, y1, z0, x0, y0, z0);
  pushEdge(x0, y0, z1, x1, y0, z1); pushEdge(x1, y0, z1, x1, y1, z1);
  pushEdge(x1, y1, z1, x0, y1, z1); pushEdge(x0, y1, z1, x0, y0, z1);
  pushEdge(x0, y0, z0, x0, y0, z1); pushEdge(x1, y0, z0, x1, y0, z1);
  pushEdge(x1, y1, z0, x1, y1, z1); pushEdge(x0, y1, z0, x0, y1, z1);
}

/**
 * Append a vertical frustum/cylinder (radBot at z0 -> radTop at z1) with crisp top/bottom rim edges.
 */
function appendCylinderWithEdges3D(triVerts, edgeVerts, cx, cy, z0, z1, radBot, radTop, segs, r, g, b, er, eg, eb) {
  const pushTri = (ax, ay, az, bx, by, bz, cxp, cyp, czp, nx, ny, nz) => {
    triVerts.push(
      ax, ay, az, nx, ny, nz, r, g, b,
      bx, by, bz, nx, ny, nz, r, g, b,
      cxp, cyp, czp, nx, ny, nz, r, g, b
    );
  };
  const dz = z1 - z0;
  const dr = radBot - radTop;
  const slant = Math.hypot(dz, dr) || 1;
  const nzSlope = dr / slant;
  const nrSlope = dz / slant;

  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2;
    const a1 = ((i + 1) / segs) * Math.PI * 2;
    const c0 = Math.cos(a0), s0 = Math.sin(a0);
    const c1 = Math.cos(a1), s1 = Math.sin(a1);
    const cm = Math.cos((a0 + a1) * 0.5), sm = Math.sin((a0 + a1) * 0.5);

    const bx0 = cx + c0 * radBot, by0 = cy + s0 * radBot;
    const bx1 = cx + c1 * radBot, by1 = cy + s1 * radBot;
    const tx0 = cx + c0 * radTop, ty0 = cy + s0 * radTop;
    const tx1 = cx + c1 * radTop, ty1 = cy + s1 * radTop;

    // Side quad
    const snx = cm * nrSlope, sny = sm * nrSlope, snz = nzSlope;
    pushTri(bx0, by0, z0, bx1, by1, z0, tx1, ty1, z1, snx, sny, snz);
    pushTri(bx0, by0, z0, tx1, ty1, z1, tx0, ty0, z1, snx, sny, snz);

    // Top cap (+Z)
    pushTri(cx, cy, z1, tx0, ty0, z1, tx1, ty1, z1, 0, 0, 1);
    // Bottom cap (-Z)
    pushTri(cx, cy, z0, bx1, by1, z0, bx0, by0, z0, 0, 0, -1);

    // Crisp rim edges
    edgeVerts.push(tx0, ty0, z1, er, eg, eb, tx1, ty1, z1, er, eg, eb);
    edgeVerts.push(bx0, by0, z0, er, eg, eb, bx1, by1, z0, er, eg, eb);
  }
}

const IDENTITY_MAT3 = new Float32Array([
  1, 0, 0,
  0, 1, 0,
  0, 0, 1,
]);

/**
 * Exact match with src/compiler_mill5.rs `work_plane_basis(A, B, C)`:
 * R_wp = Rz(C) * Ry(B) * Rx(A). Returns columns [u, v, w].
 */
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

/**
 * Compute column-major WebGL mat3 for the physical rotating table/spindle in Machine Kinematics View:
 * - Trunnion (`trunnion_ac` / `trunnion_bc`): R_table = R_wp(A, B, C)^T = Rx(-A)*Ry(-B)*Rz(-C)
 *   so R_table * t_w === [0, 0, 1] (spindle remains strictly vertical +Z).
 * - Head-Table (`head_table_bc`): R_table = Rz(-C) (table spins in C while spindle head tilts in B).
 * - INTEGREX Mill-Turn (`integrex_mill_turn_bc`): Horizontal Z spindle left-to-right via SO(3)
 *   M_disp(x,y,z) = (z, -y, x), composed with Rz(-C) in Machine View (or M_disp in Part View).
 * - Part View (non-INTEGREX): Identity mat3.
 */
function buildTableRotMat3(viewMode, kinematics, aDeg, bDeg, cDeg) {
  if (kinematics === 'integrex_mill_turn_bc') {
    const rad = viewMode === 'machine' ? (cDeg || 0) * (Math.PI / 180) : 0;
    const c = Math.cos(rad);
    const s = Math.sin(rad);
    // M_disp * Rz(-C) in column-major order: maps lathe (x,y,z) -> display (z, x*s - y*c, x*c + y*s)
    return new Float32Array([
      0, s, c,
      0, -c, s,
      1, 0, 0,
    ]);
  }
  if (viewMode !== 'machine') return IDENTITY_MAT3;
  const [u, v, w] = kinematics === 'head_table_bc'
    ? workPlaneBasis(0, 0, cDeg)
    : workPlaneBasis(aDeg, bDeg, cDeg);
  // Transpose of R_wp = [u, v, w] has rows u^T, v^T, w^T -> column-major cols are [ux,vx,wx], [uy,vy,wy], [uz,vz,wz]
  return new Float32Array([
    u[0], v[0], w[0],
    u[1], v[1], w[1],
    u[2], v[2], w[2],
  ]);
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

function transformVecMat3(m, vx, vy, vz) {
  return [
    m[0] * vx + m[3] * vy + m[6] * vz,
    m[1] * vx + m[4] * vy + m[7] * vz,
    m[2] * vx + m[5] * vy + m[8] * vz,
  ];
}

/**
 * Append a horizontal cylinder along X (axis='x') or Y (axis='y') for trunnion pivot journals.
 */
function appendAxisCylinderWithEdges3D(triVerts, edgeVerts, axis, c0, c1, uC, vC, rad, segs, r, g, b, er, eg, eb) {
  const pushTri = (ax, ay, az, bx, by, bz, cxp, cyp, czp, nx, ny, nz) => {
    triVerts.push(
      ax, ay, az, nx, ny, nz, r, g, b,
      bx, by, bz, nx, ny, nz, r, g, b,
      cxp, cyp, czp, nx, ny, nz, r, g, b
    );
  };
  const pt = (axVal, cosA, sinA, radVal) => {
    if (axis === 'x') return [axVal, uC + cosA * radVal, vC + sinA * radVal];
    return [uC + cosA * radVal, axVal, vC + sinA * radVal];
  };
  const nrm = (cosA, sinA) => (axis === 'x' ? [0, cosA, sinA] : [cosA, 0, sinA]);
  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2;
    const a1 = ((i + 1) / segs) * Math.PI * 2;
    const ca0 = Math.cos(a0), sa0 = Math.sin(a0);
    const ca1 = Math.cos(a1), sa1 = Math.sin(a1);
    const cam = Math.cos((a0 + a1) * 0.5), sam = Math.sin((a0 + a1) * 0.5);
    const p00 = pt(c0, ca0, sa0, rad);
    const p01 = pt(c0, ca1, sa1, rad);
    const p10 = pt(c1, ca0, sa0, rad);
    const p11 = pt(c1, ca1, sa1, rad);
    const n = nrm(cam, sam);
    if (axis === 'x') {
      pushTri(p00[0], p00[1], p00[2], p10[0], p10[1], p10[2], p11[0], p11[1], p11[2], n[0], n[1], n[2]);
      pushTri(p00[0], p00[1], p00[2], p11[0], p11[1], p11[2], p01[0], p01[1], p01[2], n[0], n[1], n[2]);
    } else {
      pushTri(p00[0], p00[1], p00[2], p01[0], p01[1], p01[2], p11[0], p11[1], p11[2], n[0], n[1], n[2]);
      pushTri(p00[0], p00[1], p00[2], p11[0], p11[1], p11[2], p10[0], p10[1], p10[2], n[0], n[1], n[2]);
    }
    edgeVerts.push(p00[0], p00[1], p00[2], er, eg, eb, p01[0], p01[1], p01[2], er, eg, eb);
    edgeVerts.push(p10[0], p10[1], p10[2], er, eg, eb, p11[0], p11[1], p11[2], er, eg, eb);
  }
}

/**
 * Append a horizontal capped cylinder along X (for INTEGREX display-frame spindle nose & sub-chuck).
 */
function appendCappedCylinderXWithEdges3D(triVerts, edgeVerts, x0, x1, cy, cz, rad, segs, r, g, b, er, eg, eb) {
  appendAxisCylinderWithEdges3D(triVerts, edgeVerts, 'x', x0, x1, cy, cz, rad, segs, r, g, b, er, eg, eb);
  const pushTri = (ax, ay, az, bx, by, bz, cxp, cyp, czp, nx, ny, nz) => {
    triVerts.push(
      ax, ay, az, nx, ny, nz, r, g, b,
      bx, by, bz, nx, ny, nz, r, g, b,
      cxp, cyp, czp, nx, ny, nz, r, g, b
    );
  };
  for (let i = 0; i < segs; i++) {
    const a0 = (i / segs) * Math.PI * 2;
    const a1 = ((i + 1) / segs) * Math.PI * 2;
    const y0 = cy + Math.cos(a0) * rad, z0 = cz + Math.sin(a0) * rad;
    const y1 = cy + Math.cos(a1) * rad, z1 = cz + Math.sin(a1) * rad;
    // +X cap
    pushTri(x1, cy, cz, x1, y0, z0, x1, y1, z1, 1, 0, 0);
    // -X cap
    pushTri(x0, cy, cz, x0, y1, z1, x0, y0, z0, -1, 0, 0);
  }
}

/**
 * Append a rotated solid jaw box around Z (or around X_disp when inDisplayX=true for sub-spindle).
 */
function appendRotatedJaw3D(triVerts, edgeVerts, angRad, rIn, rOut, halfW, a0, a1, r, g, b, er, eg, eb, inDisplayX = false) {
  const ca = Math.cos(angRad), sa = Math.sin(angRad);
  const mapPt = (rv, tv, zv) => {
    const lx = rv * ca - tv * sa;
    const ly = rv * sa + tv * ca;
    return inDisplayX ? [zv, -ly, lx] : [lx, ly, zv];
  };
  const mapNm = (nx, ny, nz) => (inDisplayX ? [nz, -ny, nx] : [nx, ny, nz]);
  const pushTri = (pa, pb, pc, nm) => {
    triVerts.push(
      pa[0], pa[1], pa[2], nm[0], nm[1], nm[2], r, g, b,
      pb[0], pb[1], pb[2], nm[0], nm[1], nm[2], r, g, b,
      pc[0], pc[1], pc[2], nm[0], nm[1], nm[2], r, g, b
    );
  };
  const pushQuad = (pa, pb, pc, pd, nm) => {
    pushTri(pa, pb, pc, nm);
    pushTri(pa, pc, pd, nm);
  };
  const p000 = mapPt(rIn, -halfW, a0), p100 = mapPt(rOut, -halfW, a0);
  const p110 = mapPt(rOut, halfW, a0), p010 = mapPt(rIn, halfW, a0);
  const p001 = mapPt(rIn, -halfW, a1), p101 = mapPt(rOut, -halfW, a1);
  const p111 = mapPt(rOut, halfW, a1), p011 = mapPt(rIn, halfW, a1);

  pushQuad(p001, p101, p111, p011, mapNm(0, 0, 1));
  pushQuad(p010, p110, p100, p000, mapNm(0, 0, -1));
  pushQuad(p100, p110, p111, p101, mapNm(ca, sa, 0));
  pushQuad(p010, p000, p001, p011, mapNm(-ca, -sa, 0));
  pushQuad(p110, p010, p011, p111, mapNm(-sa, ca, 0));
  pushQuad(p000, p100, p101, p001, mapNm(sa, -ca, 0));

  const pushEdge = (pa, pb) => {
    edgeVerts.push(pa[0], pa[1], pa[2], er, eg, eb, pb[0], pb[1], pb[2], er, eg, eb);
  };
  pushEdge(p000, p100); pushEdge(p100, p110); pushEdge(p110, p010); pushEdge(p010, p000);
  pushEdge(p001, p101); pushEdge(p101, p111); pushEdge(p111, p011); pushEdge(p011, p001);
  pushEdge(p000, p001); pushEdge(p100, p101); pushEdge(p110, p111); pushEdge(p010, p011);
}

/**
 * Build WebGL solid + wireframe edge mesh for the STATIONARY 5-axis / Mill-Turn machine base:
 * - INTEGREX (`integrex_mill_turn_bc`): Horizontal Main Spindle Headstock (left), opposing Sub-Spindle
 *   Headstock & 3-Jaw Sub-Chuck (right), and slant-bed linear guideway rails underneath (display coords).
 * - Trunnion A/C or B/C: dual flanking trunnion cradle stanchions, pivot journals, and cast-iron bed rail.
 * - Head-Table B/C: stationary rotary table base housing + square machine bed platen.
 */
function buildMill5MachineBaseMesh(M5, theme) {
  const triVerts = [];
  const edgeVerts = [];
  const isLight = theme === 'light';
  const er = isLight ? 0.14 : 0.08;
  const eg = isLight ? 0.19 : 0.11;
  const eb = isLight ? 0.27 : 0.16;
  const rimR = isLight ? 0.28 : 0.44;
  const rimG = isLight ? 0.35 : 0.52;
  const rimB = isLight ? 0.45 : 0.65;

  const [xMin, yMin, zMin] = M5.stock_min;
  const [xMax, yMax] = M5.stock_max;
  const cx = (xMin + xMax) * 0.5;
  const cy = (yMin + yMax) * 0.5;
  const stockW = Math.max(10, xMax - xMin);
  const stockD = Math.max(10, yMax - yMin);

  const fx = M5.fixture || {};
  const fw = fx.size_xy?.[0] || Math.max(60, stockW * 1.12);
  const fd = fx.size_xy?.[1] || Math.max(54, stockD * 1.12);
  const baseZ = fx.base_z_mm != null ? fx.base_z_mm : (zMin - 32);
  const trunDia = fx.trunnion_dia_mm || Math.max(fw, fd) * 1.65;
  const trunR = Math.max(trunDia * 0.5, Math.max(fw, fd) * 0.68);
  const kin = M5.kinematics || 'trunnion_ac';

  if (kin === 'integrex_mill_turn_bc') {
    // Mazak INTEGREX i-200ST stationary horizontal frame in display coords (X_disp=Z_lathe, Y_disp=-Y_lathe, Z_disp=X_lathe)
    const jawFaceZ = fx.base_z_mm != null ? fx.base_z_mm : zMin;
    const subJawFaceZ = fx.top_z_mm != null ? fx.top_z_mm : (M5.stock_max[2] + 95);
    const stockDia = fx.size_xy?.[0] || Math.max(stockW, stockD, 45);
    const gripLen = fx.size_xy?.[1] || 25;
    const chuckR = Math.max((fx.trunnion_dia_mm || Math.max(stockDia * 2.3, 150)) * 0.5, stockDia * 0.88);
    const chuckLen = 28;
    const mainFrontX = jawFaceZ - gripLen - chuckLen - 3;
    const mainBackX = mainFrontX - 54;
    const hsHalfY = chuckR + 15;
    const hsTopZ = chuckR + 16;
    const bedTopZ = -chuckR - 18;
    const bedBotZ = bedTopZ - 16;
    const hsR = 0.17, hsG = 0.21, hsB = 0.28;
    const accentR = 0.86, accentG = 0.42, accentB = 0.15;

    // 1. Left Main Spindle Headstock + Spindle Nose Collar
    appendBoxWithEdges3D(triVerts, edgeVerts, mainBackX, mainFrontX, -hsHalfY, hsHalfY, bedTopZ, hsTopZ, hsR, hsG, hsB, rimR, rimG, rimB);
    appendBoxWithEdges3D(triVerts, edgeVerts, mainBackX + 4, mainFrontX - 3, -hsHalfY - 1.2, -hsHalfY, hsTopZ - 14, hsTopZ - 6, accentR, accentG, accentB, er, eg, eb);
    appendCappedCylinderXWithEdges3D(triVerts, edgeVerts, mainFrontX, mainFrontX + 3.5, 0, 0, chuckR * 0.72, 32, 0.34, 0.40, 0.48, rimR, rimG, rimB);

    // 2. Right Sub-Spindle Headstock + Opposing 3-Jaw Sub-Chuck
    const hasSub = subJawFaceZ > M5.stock_max[2] + 4;
    let rightEndX = M5.stock_max[2] + 36;
    if (hasSub) {
      const subChuckR = chuckR * 0.86;
      const subJawLen = 18;
      const subChuckX0 = subJawFaceZ + subJawLen;
      const subChuckX1 = subChuckX0 + 24;
      const subHsX0 = subChuckX1 + 3;
      const subHsX1 = subHsX0 + 48;
      rightEndX = subHsX1;

      // Opposing sub-chuck body + 3 bronze-amber jaws facing left (-X_disp)
      appendCappedCylinderXWithEdges3D(triVerts, edgeVerts, subChuckX0, subChuckX1, 0, 0, subChuckR, 36, 0.24, 0.29, 0.36, rimR, rimG, rimB);
      const subGripR = Math.max(stockDia * 0.42, 16);
      const jawHalfW = Math.max(7, subGripR * 0.34);
      for (let k = 0; k < 3; k++) {
        appendRotatedJaw3D(
          triVerts, edgeVerts,
          (k * 2 * Math.PI) / 3,
          subGripR, subChuckR * 0.90, jawHalfW,
          subJawFaceZ, subChuckX0 + 0.5,
          0.78, 0.46, 0.18, er, eg, eb, true
        );
      }
      // Sub-spindle nose + headstock casting
      appendCappedCylinderXWithEdges3D(triVerts, edgeVerts, subChuckX1, subHsX0, 0, 0, subChuckR * 0.72, 28, 0.34, 0.40, 0.48, rimR, rimG, rimB);
      appendBoxWithEdges3D(triVerts, edgeVerts, subHsX0, subHsX1, -(hsHalfY - 4), hsHalfY - 4, bedTopZ, hsTopZ - 4, hsR, hsG, hsB, rimR, rimG, rimB);
      appendBoxWithEdges3D(triVerts, edgeVerts, subHsX0 + 3, subHsX1 - 4, -(hsHalfY - 4) - 1.2, -(hsHalfY - 4), hsTopZ - 16, hsTopZ - 9, accentR, accentG, accentB, er, eg, eb);
    }

    // 3. Full-Span Slant-Bed Base + Twin Ground-Steel Linear Guideway Rails underneath
    const bedHalfY = hsHalfY + 8;
    appendBoxWithEdges3D(triVerts, edgeVerts, mainBackX - 4, rightEndX + 4, -bedHalfY, bedHalfY, bedBotZ, bedTopZ, 0.12, 0.15, 0.21, rimR, rimG, rimB);
    const railW = 9;
    const railY = hsHalfY * 0.62;
    appendBoxWithEdges3D(triVerts, edgeVerts, mainFrontX, hasSub ? (subJawFaceZ + 44) : rightEndX, -railY - railW * 0.5, -railY + railW * 0.5, bedTopZ, bedTopZ + 5, 0.56, 0.62, 0.70, er, eg, eb);
    appendBoxWithEdges3D(triVerts, edgeVerts, mainFrontX, hasSub ? (subJawFaceZ + 44) : rightEndX, railY - railW * 0.5, railY + railW * 0.5, bedTopZ, bedTopZ + 5, 0.56, 0.62, 0.70, er, eg, eb);
  } else if (kin === 'head_table_bc') {
    // Stationary rotary base housing + fixed square machine bed platen directly under the spinning platter
    const housingTop = baseZ - 14.4;
    const housingBot = housingTop - 22.0;
    const bedBot = housingBot - 11.0;
    appendCylinderWithEdges3D(
      triVerts, edgeVerts,
      cx, cy, housingBot, housingTop,
      trunR * 1.12, trunR * 1.07, 48,
      0.16, 0.20, 0.26,
      rimR, rimG, rimB
    );
    const bedHalf = trunR * 1.24;
    appendBoxWithEdges3D(
      triVerts, edgeVerts,
      cx - bedHalf, cx + bedHalf,
      cy - bedHalf, cy + bedHalf,
      bedBot, housingBot,
      0.13, 0.16, 0.22,
      rimR, rimG, rimB
    );
    // Fixed C=0° front index reference bracket on stationary housing (-Y face)
    appendBoxWithEdges3D(
      triVerts, edgeVerts,
      cx - 5, cx + 5,
      cy - trunR * 1.15, cy - trunR * 1.02,
      housingTop - 6, housingTop + 2,
      0.22, 0.70, 0.92,
      er, eg, eb
    );
  } else {
    // Stationary trunnion cradle stanchions flanking ±X (trunnion_ac) or ±Y (trunnion_bc)
    const clearance = 10.0;
    const stThick = 20.0;
    const stSpan = Math.max(38.0, trunR * 0.54);
    const bedTop = baseZ - Math.max(54.0, trunR * 0.86);
    const bedBot = bedTop - 13.0;
    const stTop = baseZ + 14.0;
    const journalR = 12.0;
    const bodyR = 0.17, bodyG = 0.21, bodyB = 0.28;
    const bedR = 0.13, bedG = 0.16, bedB = 0.22;
    const jR = 0.36, jG = 0.42, jB = 0.50;

    if (kin === 'trunnion_ac') {
      const innerX = trunR + clearance;
      const outerX = innerX + stThick;
      // Left (-X) & Right (+X) stationary trunnion stanchion towers
      appendBoxWithEdges3D(triVerts, edgeVerts, cx - outerX, cx - innerX, cy - stSpan * 0.5, cy + stSpan * 0.5, bedTop, stTop, bodyR, bodyG, bodyB, rimR, rimG, rimB);
      appendBoxWithEdges3D(triVerts, edgeVerts, cx + innerX, cx + outerX, cy - stSpan * 0.5, cy + stSpan * 0.5, bedTop, stTop, bodyR, bodyG, bodyB, rimR, rimG, rimB);
      // Cylindrical horizontal A-axis trunnion pivot journals at z = baseZ
      appendAxisCylinderWithEdges3D(triVerts, edgeVerts, 'x', cx - innerX, cx - trunR + 1.5, cy, baseZ, journalR, 20, jR, jG, jB, rimR, rimG, rimB);
      appendAxisCylinderWithEdges3D(triVerts, edgeVerts, 'x', cx + trunR - 1.5, cx + innerX, cy, baseZ, journalR, 20, jR, jG, jB, rimR, rimG, rimB);
      // Stationary cast-iron machine base rail connecting both stanchions
      appendBoxWithEdges3D(triVerts, edgeVerts, cx - outerX - 8, cx + outerX + 8, cy - stSpan * 0.68, cy + stSpan * 0.68, bedBot, bedTop, bedR, bedG, bedB, rimR, rimG, rimB);
    } else {
      const innerY = trunR + clearance;
      const outerY = innerY + stThick;
      // Front (-Y) & Rear (+Y) stationary trunnion stanchion towers (B-axis runs along Y)
      appendBoxWithEdges3D(triVerts, edgeVerts, cx - stSpan * 0.5, cx + stSpan * 0.5, cy - outerY, cy - innerY, bedTop, stTop, bodyR, bodyG, bodyB, rimR, rimG, rimB);
      appendBoxWithEdges3D(triVerts, edgeVerts, cx - stSpan * 0.5, cx + stSpan * 0.5, cy + innerY, cy + outerY, bedTop, stTop, bodyR, bodyG, bodyB, rimR, rimG, rimB);
      // Cylindrical horizontal B-axis trunnion pivot journals at z = baseZ
      appendAxisCylinderWithEdges3D(triVerts, edgeVerts, 'y', cy - innerY, cy - trunR + 1.5, cx, baseZ, journalR, 20, jR, jG, jB, rimR, rimG, rimB);
      appendAxisCylinderWithEdges3D(triVerts, edgeVerts, 'y', cy + trunR - 1.5, cy + innerY, cx, baseZ, journalR, 20, jR, jG, jB, rimR, rimG, rimB);
      // Stationary machine base rail connecting both stanchions
      appendBoxWithEdges3D(triVerts, edgeVerts, cx - stSpan * 0.68, cx + stSpan * 0.68, cy - outerY - 8, cy + outerY + 8, bedBot, bedTop, bedR, bedG, bedB, rimR, rimG, rimB);
    }
  }

  return {
    triData: new Float32Array(triVerts),
    triCount: triVerts.length / 9,
    edgeData: new Float32Array(edgeVerts),
    edgeCount: edgeVerts.length / 6,
  };
}

/**
 * Build WebGL solid + wireframe edge mesh for 5-axis workholding (dovetail_vise, five_axis_vise,
 * riser, pyramid, zero_point_chuck) mounted on the rotating circular 5-axis rotary platter.
 */
function buildMill5FixtureMesh(M5, theme) {
  const triVerts = [];
  const edgeVerts = [];
  const isLight = theme === 'light';
  const er = isLight ? 0.14 : 0.08;
  const eg = isLight ? 0.19 : 0.11;
  const eb = isLight ? 0.27 : 0.16;
  const rimR = isLight ? 0.25 : 0.42;
  const rimG = isLight ? 0.32 : 0.50;
  const rimB = isLight ? 0.42 : 0.62;

  const [xMin, yMin, zMin] = M5.stock_min;
  const [xMax, yMax] = M5.stock_max;
  const cx = (xMin + xMax) * 0.5;
  const cy = (yMin + yMax) * 0.5;
  const stockW = Math.max(10, xMax - xMin);
  const stockD = Math.max(10, yMax - yMin);

  const fx = M5.fixture || {};
  const fType = fx.fixture_type || 'five_axis_vise';
  const kin = M5.kinematics || 'trunnion_ac';

  // Mazak INTEGREX i-200ST: Rotating 3-Jaw Main Chuck in lathe (x,y,z) coords (rotates with workpiece in C!)
  if (kin === 'integrex_mill_turn_bc' || fType === 'mill_turn_chucks') {
    const jawFaceZ = fx.base_z_mm != null ? fx.base_z_mm : zMin;
    const isHexBar = M5.stock_form === 'mill_turn_hex_bar' && Number.isFinite(M5.stock_across_flats_mm) && M5.stock_across_flats_mm > 0;
    const stockDia = fx.size_xy?.[0] || Math.max(stockW, stockD, 45);
    const gripLen = fx.size_xy?.[1] || 25;
    const stockR = stockDia * 0.5;
    const jawSeatR = isHexBar ? M5.stock_across_flats_mm * 0.5 : stockR;
    const chuckR = Math.max((fx.trunnion_dia_mm || Math.max(stockDia * 2.3, 150)) * 0.5, stockR * 1.75);
    const chuckBodyTopZ = jawFaceZ - gripLen;
    const chuckBodyBotZ = chuckBodyTopZ - 28;

    // Circular 3-jaw main chuck body
    appendCylinderWithEdges3D(
      triVerts, edgeVerts,
      0, 0, chuckBodyBotZ, chuckBodyTopZ,
      chuckR, chuckR, 48,
      0.24, 0.29, 0.36,
      rimR, rimG, rimB
    );
    // 3 hard stepped bronze-amber jaws gripping the bar OD (or 3 alternating hex flats at AF/2!)
    const jawHalfW = isHexBar
      ? Math.min(Math.max(6, jawSeatR * 0.36), jawSeatR * 0.52)
      : Math.max(8, stockR * 0.36);
    const jawAngOffset = isHexBar ? Math.PI / 6 : 0;
    for (let k = 0; k < 3; k++) {
      const ang = (k * 2 * Math.PI) / 3 + jawAngOffset;
      appendRotatedJaw3D(
        triVerts, edgeVerts,
        ang,
        jawSeatR + 0.15, chuckR * 0.92, jawHalfW,
        chuckBodyTopZ - 0.5, jawFaceZ,
        0.82, 0.48, 0.18, er, eg, eb, false
      );
    }
    // Bright cyan C=0° index notch on Jaw #1 (+X outer rim) so C-axis spin is unmistakable
    appendRotatedJaw3D(
      triVerts, edgeVerts,
      0,
      chuckR * 0.88, chuckR + 2.2, 4.0,
      chuckBodyTopZ - 8.0, chuckBodyTopZ + 0.8,
      0.22, 0.74, 0.97, er, eg, eb, false
    );
    return {
      triData: new Float32Array(triVerts),
      triCount: triVerts.length / 9,
      edgeData: new Float32Array(edgeVerts),
      edgeCount: edgeVerts.length / 6,
    };
  }

  const fw = fx.size_xy?.[0] || Math.max(60, stockW * 1.12);
  const fd = fx.size_xy?.[1] || Math.max(54, stockD * 1.12);
  const topZ = fx.top_z_mm != null ? fx.top_z_mm : (zMin + 6);
  const baseZ = fx.base_z_mm != null ? fx.base_z_mm : (zMin - 32);
  const trunDia = fx.trunnion_dia_mm || Math.max(fw, fd) * 1.65;
  const trunR = Math.max(trunDia * 0.5, Math.max(fw, fd) * 0.68);

  // 1. Circular 5-Axis Trunnion Rotary Platter below baseZ
  const platterThick = 14.0;
  const platterBot = baseZ - platterThick;
  appendCylinderWithEdges3D(
    triVerts, edgeVerts,
    cx, cy, platterBot, baseZ,
    trunR, trunR, 48,
    0.23, 0.28, 0.35,
    rimR, rimG, rimB
  );
  // Lower rotary drive collar beneath platter
  appendCylinderWithEdges3D(
    triVerts, edgeVerts,
    cx, cy, platterBot - 9.0, platterBot,
    trunR * 0.72, trunR * 0.74, 36,
    0.16, 0.20, 0.26,
    er, eg, eb
  );

  // Radial T-slot lines & center registration circle etched on rotary platter top face
  const slotZ = baseZ + 0.18;
  const slotR = isLight ? 0.36 : 0.40;
  const slotG = isLight ? 0.43 : 0.48;
  const slotB = isLight ? 0.52 : 0.58;
  for (let k = 0; k < 6; k++) {
    const ang = (k / 6) * Math.PI * 2;
    const xA = cx + Math.cos(ang) * (trunR * 0.28);
    const yA = cy + Math.sin(ang) * (trunR * 0.28);
    const xB = cx + Math.cos(ang) * (trunR * 0.96);
    const yB = cy + Math.sin(ang) * (trunR * 0.96);
    edgeVerts.push(xA, yA, slotZ, slotR, slotG, slotB, xB, yB, slotZ, slotR, slotG, slotB);
  }
  const ringSegs = 32;
  const innerRingR = trunR * 0.88;
  for (let i = 0; i < ringSegs; i++) {
    const a0 = (i / ringSegs) * Math.PI * 2;
    const a1 = ((i + 1) / ringSegs) * Math.PI * 2;
    edgeVerts.push(
      cx + Math.cos(a0) * innerRingR, cy + Math.sin(a0) * innerRingR, slotZ, slotR, slotG, slotB,
      cx + Math.cos(a1) * innerRingR, cy + Math.sin(a1) * innerRingR, slotZ, slotR, slotG, slotB
    );
  }

  // Bright cyan C=0° index notch block on the front (-Y) platter perimeter so rotary C-spin is unmistakable
  appendBoxWithEdges3D(
    triVerts, edgeVerts,
    cx - 4.5, cx + 4.5,
    cy - trunR - 1.5, cy - trunR + 7.5,
    baseZ - 3.5, baseZ + 0.6,
    0.22, 0.74, 0.97,
    er, eg, eb
  );

  // 2. 5-Axis Workholding Fixture Body & Clamping Jaws (baseZ -> topZ)
  const bodyTopZ = Math.min(zMin - 0.15, Math.max(baseZ + 6, topZ - 6));
  const hw = fw * 0.5;
  const hd = fd * 0.5;
  const jawR = 0.80, jawG = 0.46, jawB = 0.17;
  const baseR = 0.31, baseG = 0.36, baseB = 0.44;

  if (fType === 'zero_point_chuck') {
    const chR = Math.min(trunR * 0.56, Math.max(hw, hd) * 0.92);
    appendCylinderWithEdges3D(triVerts, edgeVerts, cx, cy, baseZ, Math.max(baseZ + 6, bodyTopZ), chR, chR, 36, baseR, baseG, baseB, er, eg, eb);
    if (topZ > bodyTopZ + 0.5) {
      appendCylinderWithEdges3D(triVerts, edgeVerts, cx, cy, bodyTopZ, topZ, chR * 0.86, chR * 0.82, 36, jawR, jawG, jawB, er, eg, eb);
    }
  } else if (fType === 'riser' || fType === 'pyramid') {
    const topZSafe = Math.min(zMin - 0.1, Math.max(baseZ + 8, topZ));
    const rBot = Math.max(hw, hd) * 1.02;
    const rTop = Math.min(stockW, stockD) * 0.48;
    appendCylinderWithEdges3D(triVerts, edgeVerts, cx, cy, baseZ, topZSafe - 4, rBot, Math.max(rTop, rBot * 0.65), 4, baseR, baseG, baseB, er, eg, eb);
    appendBoxWithEdges3D(triVerts, edgeVerts, cx - hw * 0.82, cx + hw * 0.82, cy - hd * 0.82, cy + hd * 0.82, topZSafe - 4, topZSafe, jawR, jawG, jawB, er, eg, eb);
  } else {
    // dovetail_vise or five_axis_vise: precision riser base + dual opposing bronze-amber jaws
    if (bodyTopZ > baseZ + 0.5) {
      appendBoxWithEdges3D(triVerts, edgeVerts, cx - hw, cx + hw, cy - hd, cy + hd, baseZ, bodyTopZ, baseR, baseG, baseB, er, eg, eb);
    }
    const jawZ0 = Math.max(baseZ, bodyTopZ - 1.5);
    const jawZ1 = Math.max(jawZ0 + 4.0, topZ);
    const jawThick = Math.max(9.0, fd * 0.22);
    const jawHalfX = Math.max(hw * 0.92, stockW * 0.5 + 2.0);
    // Offset jaws cleanly outside the gripped stock/dovetail stub to prevent Z-fighting
    const gripHalfY = fType === 'dovetail_vise'
      ? Math.max(stockD * 0.36, 12.0)
      : (stockD * 0.5 + 0.15);

    // Rear (+Y) jaw
    appendBoxWithEdges3D(
      triVerts, edgeVerts,
      cx - jawHalfX, cx + jawHalfX,
      cy + gripHalfY, cy + gripHalfY + jawThick,
      jawZ0, jawZ1,
      jawR, jawG, jawB, er, eg, eb
    );
    // Front (-Y) jaw
    appendBoxWithEdges3D(
      triVerts, edgeVerts,
      cx - jawHalfX, cx + jawHalfX,
      cy - gripHalfY - jawThick, cy - gripHalfY,
      jawZ0, jawZ1,
      jawR, jawG, jawB, er, eg, eb
    );
    // Precision vise guide rail / clamping screw spindle boss on front & rear
    const screwZ0 = baseZ + (bodyTopZ - baseZ) * 0.35;
    const screwZ1 = baseZ + (bodyTopZ - baseZ) * 0.72;
    if (screwZ1 > screwZ0 + 1) {
      appendBoxWithEdges3D(triVerts, edgeVerts, cx - 5, cx + 5, cy - hd - 6, cy - hd, screwZ0, screwZ1, 0.58, 0.64, 0.72, er, eg, eb);
      appendBoxWithEdges3D(triVerts, edgeVerts, cx - 5, cx + 5, cy + hd, cy + hd + 6, screwZ0, screwZ1, 0.58, 0.64, 0.72, er, eg, eb);
    }
  }

  return {
    triData: new Float32Array(triVerts),
    triCount: triVerts.length / 9,
    edgeData: new Float32Array(edgeVerts),
    edgeCount: edgeVerts.length / 6,
  };
}

const VIZ_MOBILE_CSS = `
.viz-stage,
.viz-canvas {
  touch-action: none;
}
.viz-stages-group {
  display: inline-flex;
  align-items: center;
  gap: 4px;
}
.viz-stage-arrow {
  opacity: 0.45;
  font-size: 11px;
  user-select: none;
  padding: 0 1px;
}
.viz-stage-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
}
.viz-stage-idx {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  min-width: 16px;
  height: 16px;
  padding: 0 4px;
  border-radius: 999px;
  font-size: 10px;
  font-weight: 700;
  background: rgba(148, 163, 184, 0.22);
}
.viz-stage-btn.active .viz-stage-idx {
  background: rgba(255, 255, 255, 0.25);
}
/* Customer / Minimal embedded display mode — clean customer-facing controls only */
.viz-root[data-viz-mode="customer"] [data-el="sim-source"],
.viz-root[data-viz-mode="customer"] [data-el="orient-part-btn"],
.viz-root[data-viz-mode="customer"] [data-el="mill5-view"],
.viz-root[data-viz-mode="customer"] [data-el="tp-scope"],
.viz-root[data-viz-mode="customer"] [data-toggle="toolpaths"],
.viz-root[data-viz-mode="customer"] [data-toggle="rapids"],
.viz-root[data-viz-mode="customer"] [data-toggle="fixtures"],
.viz-root[data-viz-mode="customer"] [data-toggle="stock"],
.viz-root[data-viz-mode="customer"] [data-toggle="datums"],
.viz-root[data-viz-mode="customer"] [data-toggle="measure"],
.viz-root[data-viz-mode="customer"] [data-toggle="profiles"],
.viz-root[data-viz-mode="customer"] [data-toggle="targetcad"],
.viz-root[data-viz-mode="customer"] [data-toggle="stepdiff"],
.viz-root[data-viz-mode="customer"] [data-toggle="diagnostics"],
.viz-root[data-viz-mode="customer"] [data-toggle="autopause"],
.viz-root[data-viz-mode="customer"] [data-el="cp-panel"],
.viz-root[data-viz-mode="customer"] [data-el="crash-pill"],
.viz-root[data-viz-mode="customer"] [data-el="gouge-pill"],
.viz-root[data-viz-mode="customer"] [data-el="diag-tooltip"],
.viz-root[data-viz-mode="customer"] [data-el="compare-bar"],
.viz-root[data-viz-mode="customer"] [data-el="cnc-modals"],
.viz-root[data-viz-mode="customer"] [data-el="handoff-card"],
.viz-root[data-viz-mode="customer"] [data-el="step-match-wrap"],
.viz-root[data-viz-mode="customer"] [data-el="profile-legend"],
.viz-root[data-viz-mode="customer"] [data-el="hud-gcode"],
.viz-root[data-viz-mode="customer"] [data-el="hud-coords"],
.viz-root[data-viz-mode="customer"] [data-el="hud-legend"],
.viz-root[data-viz-mode="customer"] [data-el="m-engine-chip"],
.viz-root[data-viz-mode="customer"] [data-cam="top"],
.viz-root[data-viz-mode="customer"] [data-cam="front"],
.viz-root[data-viz-mode="customer"] [data-cam="side"] {
  display: none !important;
}
.viz-root[data-viz-mode="customer"].viz-cust-step-active [data-el="step-match-wrap"],
.viz-root[data-viz-mode="customer"].viz-cust-step-active [data-el="hud-legend"] {
  display: flex !important;
}
.viz-root[data-viz-mode="customer"] .viz-topbar {
  position: relative;
  z-index: 30;
  flex-wrap: wrap;
}
.viz-topbar,
.viz-topbar-group {
  flex-wrap: wrap;
}
.viz-root[data-viz-mode="customer"] [data-action="compare-step"] {
  display: inline-flex !important;
}
.viz-cust-toggles {
  display: none;
  align-items: center;
  gap: 4px;
  margin-left: 2px;
}
.viz-root[data-viz-mode="customer"] .viz-cust-toggles {
  display: inline-flex;
}
.viz-cust-sep {
  width: 1px;
  height: 15px;
  background: var(--border-strong);
  margin: 0 3px;
  opacity: 0.7;
  flex-shrink: 0;
}
.viz-btn.viz-cust-icon-btn {
  position: relative;
  width: 26px;
  height: 25px;
  padding: 0;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}
.viz-btn.viz-cust-icon-btn svg {
  width: 14px;
  height: 14px;
  display: block;
  pointer-events: none;
}
.viz-btn.viz-cust-icon-btn[data-cust-toggle="alerts"].active {
  background: #dc2626;
  border-color: #dc2626;
  color: #ffffff;
}
.viz-btn.viz-cust-icon-btn[data-cust-toggle="stepdiff"].active {
  background: #059669;
  border-color: #059669;
  color: #ffffff;
}
.viz-btn.viz-cust-icon-btn[data-cust-toggle="targetcad"].active {
  background: #0891b2;
  border-color: #0891b2;
  color: #ffffff;
}
.viz-btn.viz-cust-icon-btn[data-tip]::after {
  content: attr(data-tip);
  position: absolute;
  top: calc(100% + 6px);
  left: 50%;
  transform: translateX(-50%) translateY(-2px);
  padding: 4px 8px;
  border-radius: 6px;
  background: #0f172a;
  color: #f8fafc;
  font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
  font-size: 11px;
  font-weight: 500;
  line-height: 1.25;
  white-space: nowrap;
  box-shadow: 0 4px 12px rgba(15, 23, 42, 0.25);
  pointer-events: none;
  opacity: 0;
  visibility: hidden;
  transition: opacity 0.12s ease, transform 0.12s ease;
  z-index: 80;
}
.viz-btn.viz-cust-icon-btn[data-tip]:last-child::after {
  left: auto;
  right: 0;
  transform: translateY(-2px);
}
.viz-btn.viz-cust-icon-btn[data-tip]:hover::after,
.viz-btn.viz-cust-icon-btn[data-tip]:focus-visible::after {
  opacity: 1;
  visibility: visible;
  transform: translateX(-50%) translateY(0);
}
.viz-btn.viz-cust-icon-btn[data-tip]:last-child:hover::after,
.viz-btn.viz-cust-icon-btn[data-tip]:last-child:focus-visible::after {
  transform: translateY(0);
}
.viz-m-topbar,
.viz-m-sheet-backdrop,
.viz-m-sheet-hdr,
.viz-m-extra-opts,
.viz-m-speed-pill,
.viz-m-step-pill,
.viz-m-engine-chip,
.viz-m-legend-bar,
.viz-m-thumb-cluster,
.viz-m-sheet {
  display: none;
}

/* ===== DEDICATED MOBILE 3D VIEWPORT 2.0 (strictly scoped to [data-mobile="true"]) ===== */
.viz-root[data-mobile="true"] {
  position: relative;
  --viz-m-blue: #3b82f6;
  --viz-m-blue-soft: rgba(59, 130, 246, 0.16);
  --viz-m-cyan: #22d3ee;
  --viz-m-pill-bg: color-mix(in srgb, var(--bg-surface, #121316) 90%, transparent);
  --viz-m-sheet-bg: var(--bg-surface, #14161b);
  --viz-m-card-bg: var(--bg-elevated, #191b20);
}
.viz-root[data-mobile="true"][data-viz-theme="light"] {
  --viz-m-blue: #2563eb;
  --viz-m-blue-soft: rgba(37, 99, 235, 0.12);
  --viz-m-cyan: #0891b2;
  --viz-m-pill-bg: color-mix(in srgb, var(--bg-surface, #ffffff) 94%, transparent);
  --viz-m-sheet-bg: var(--bg-surface, #ffffff);
  --viz-m-card-bg: var(--bg-elevated, #f3f4f6);
}

/* Hide legacy desktop/v1 chrome on mobile to guarantee >=84-88% unobstructed 3D canvas */
.viz-root[data-mobile="true"] .viz-topbar,
.viz-root[data-mobile="true"] .viz-m-topbar,
.viz-root[data-mobile="true"] .viz-hud-tl-stack,
.viz-root[data-mobile="true"] .viz-handoff-card,
.viz-root[data-mobile="true"] .viz-step-match-wrap,
.viz-root[data-mobile="true"] .viz-profile-legend,
.viz-root[data-mobile="true"] .viz-hud-bl,
.viz-root[data-mobile="true"] .viz-hud-br {
  display: none !important;
}

.viz-root[data-mobile="true"] .viz-stage {
  min-height: 0;
  flex: 1 1 auto;
}

/* Tier-0 Top-Left Step Telemetry Pill (1-line, >=44px touch target, opens Sheet C) */
.viz-root[data-mobile="true"] .viz-m-step-pill {
  position: absolute;
  top: 10px;
  left: 10px;
  z-index: 12;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 36px;
  max-width: calc(100% - 172px);
  padding: 0 11px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-pill-bg);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 700;
  line-height: 1;
  cursor: pointer;
  box-shadow: 0 4px 14px rgba(0, 0, 0, 0.24);
  backdrop-filter: blur(8px);
  -webkit-backdrop-filter: blur(8px);
  -webkit-tap-highlight-color: transparent;
  transition: border-color 0.15s ease, background 0.15s ease;
}
.viz-root[data-mobile="true"] .viz-m-step-pill::before {
  content: '';
  position: absolute;
  inset: -4px 0;
}
.viz-root[data-mobile="true"] .viz-m-step-pill.active,
.viz-root[data-mobile="true"] .viz-m-step-pill:active {
  border-color: var(--viz-m-blue);
}
.viz-root[data-mobile="true"] .viz-m-step-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: var(--viz-m-cyan);
  flex-shrink: 0;
}
.viz-root[data-mobile="true"] .viz-m-step-dot.is-rapid { background: var(--amber, #f59e0b); }
.viz-root[data-mobile="true"] .viz-m-step-dot.is-cycle { background: #38bdf8; }
.viz-root[data-mobile="true"] .viz-m-step-dot.is-crash { background: var(--red, #ef4444); }
.viz-root[data-mobile="true"] .viz-m-step-dot.is-idle { background: var(--text-muted); }
.viz-root[data-mobile="true"] .viz-m-step-txt {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  min-width: 0;
}
.viz-root[data-mobile="true"] .viz-m-step-caret {
  font-size: 10px;
  opacity: 0.72;
  flex-shrink: 0;
}

/* Tier-0 Top-Right Compact Render Engine Badge */
.viz-root[data-mobile="true"] .viz-m-engine-chip {
  position: absolute;
  top: 10px;
  right: 10px;
  z-index: 12;
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 28px;
  max-width: 148px;
  padding: 0 8px;
  border-radius: 8px;
  border: 1px solid var(--border);
  background: var(--viz-m-pill-bg);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 10px;
  font-weight: 600;
  cursor: pointer;
  box-shadow: 0 2px 10px rgba(0, 0, 0, 0.18);
  -webkit-tap-highlight-color: transparent;
}
.viz-root[data-mobile="true"] .viz-m-engine-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: var(--viz-m-cyan);
  flex-shrink: 0;
}
.viz-root[data-mobile="true"] .viz-m-engine-chip.is-voxel .viz-m-engine-dot {
  background: var(--amber, #f59e0b);
}
.viz-root[data-mobile="true"] .viz-m-engine-txt {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

/* Conditional Red Crash / Gouge Pills (ONLY rendered when count > 0) */
.viz-root[data-mobile="true"] .viz-crash-pill,
.viz-root[data-mobile="true"] .viz-gouge-pill {
  top: 44px;
  right: 10px;
  z-index: 13;
  min-height: 30px;
  padding: 4px 10px;
  border-radius: 999px;
  font-size: 10.5px;
  font-weight: 700;
  max-width: calc(100% - 20px);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  box-shadow: 0 4px 14px rgba(239, 68, 68, 0.32);
}
.viz-root[data-mobile="true"] .viz-gouge-pill.below-crash {
  top: 78px;
}

/* Optional Pinned Translucent Legend Bar (shown ONLY when Pin Legend toggled ON in Sheet A) */
.viz-root[data-mobile="true"] .viz-m-legend-bar.visible {
  position: absolute;
  bottom: 62px;
  left: 10px;
  right: 10px;
  z-index: 11;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px 10px;
  padding: 6px 10px;
  border-radius: 10px;
  background: var(--viz-m-pill-bg);
  border: 1px solid var(--border-strong);
  color: var(--text-secondary);
  font-size: 10px;
  font-weight: 600;
  pointer-events: none;
  box-shadow: 0 4px 14px rgba(0, 0, 0, 0.22);
}
.viz-root[data-mobile="true"] .viz-m-swatch-item {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  white-space: nowrap;
}
.viz-root[data-mobile="true"] .viz-m-swatch {
  width: 9px;
  height: 9px;
  border-radius: 2px;
  display: inline-block;
  flex-shrink: 0;
}

/* Contextual Measure Card & M00 Checkpoint Panel (dock cleanly above thumb cluster) */
.viz-root[data-mobile="true"] .viz-measure-card {
  bottom: 62px;
  left: 10px;
  right: 10px;
  width: auto;
  max-width: none;
  z-index: 14;
  border-radius: 12px;
}
.viz-root[data-mobile="true"] .viz-cp-panel {
  bottom: 62px;
  left: 10px;
  right: 10px;
  width: auto;
  z-index: 15;
  border-radius: 12px;
}

/* Tier-0 Bottom-Right 3-Pill Thumb Cluster (>=44px tap targets) */
.viz-root[data-mobile="true"] .viz-m-thumb-cluster {
  position: absolute;
  bottom: 10px;
  right: 10px;
  z-index: 13;
  display: flex;
  align-items: center;
  gap: 7px;
  pointer-events: auto;
}
.viz-root[data-mobile="true"] .viz-m-thumb-pill {
  height: 44px;
  min-height: 44px;
  padding: 0 13px;
  border-radius: 12px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-pill-bg);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12.5px;
  font-weight: 700;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
  cursor: pointer;
  box-shadow: 0 4px 16px rgba(0, 0, 0, 0.30);
  backdrop-filter: blur(8px);
  -webkit-backdrop-filter: blur(8px);
  -webkit-tap-highlight-color: transparent;
  transition: background 0.15s ease, border-color 0.15s ease, color 0.15s ease;
}
.viz-root[data-mobile="true"] .viz-m-thumb-pill.icon-only {
  width: 44px;
  min-width: 44px;
  padding: 0;
  font-size: 16px;
}
.viz-root[data-mobile="true"] .viz-m-thumb-pill.active-state {
  background: var(--viz-m-blue);
  border-color: var(--viz-m-blue);
  color: #ffffff;
}
.viz-root[data-mobile="true"] .viz-m-pill-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: var(--viz-m-blue);
  display: none;
  flex-shrink: 0;
}
.viz-root[data-mobile="true"] .viz-m-thumb-pill.has-badge .viz-m-pill-dot {
  display: inline-block;
}
.viz-root[data-mobile="true"] .viz-m-thumb-pill.active-state .viz-m-pill-dot {
  background: #ffffff;
}
.viz-root[data-mobile="true"] .viz-m-pill-badge {
  display: none;
  font-size: 9.5px;
  font-weight: 800;
  padding: 2px 5px;
  border-radius: 5px;
  background: var(--amber-bg, rgba(245, 158, 11, 0.18));
  color: var(--amber, #f59e0b);
  line-height: 1.1;
  letter-spacing: 0.02em;
}
.viz-root[data-mobile="true"] .viz-m-pill-badge.visible {
  display: inline-block;
}

/* ===== LIVE NON-BLURRED SHEET BACKDROP & BOTTOM SHEETS (A & C) ===== */
.viz-root[data-mobile="true"] .viz-m-sheet-backdrop {
  display: block;
  position: absolute;
  inset: 0;
  z-index: 24;
  background: rgba(0, 0, 0, 0.08);
  backdrop-filter: none !important;
  -webkit-backdrop-filter: none !important;
  opacity: 0;
  pointer-events: none;
  transition: opacity 0.2s ease;
}
.viz-root[data-mobile="true"][data-mobile-sheet="sheetA"] .viz-m-sheet-backdrop,
.viz-root[data-mobile="true"][data-mobile-sheet="sheetC"] .viz-m-sheet-backdrop {
  opacity: 1;
  pointer-events: auto;
}

.viz-root[data-mobile="true"] .viz-m-sheet {
  display: flex;
  flex-direction: column;
  position: absolute;
  left: 0;
  right: 0;
  bottom: 0;
  z-index: 26;
  max-height: 54vh;
  background: var(--viz-m-sheet-bg);
  border-top: 1px solid var(--border-strong);
  border-radius: 20px 20px 0 0;
  box-shadow: 0 -12px 36px rgba(0, 0, 0, 0.42);
  transform: translateY(105%);
  opacity: 0;
  pointer-events: none;
  transition: transform 0.24s cubic-bezier(0.22, 1, 0.36, 1), opacity 0.16s ease;
  padding-bottom: env(safe-area-inset-bottom, 0px);
}
.viz-root[data-mobile="true"][data-mobile-sheet="sheetA"] .viz-m-sheet-a,
.viz-root[data-mobile="true"][data-mobile-sheet="sheetC"] .viz-m-sheet-c {
  transform: translateY(0);
  opacity: 1;
  pointer-events: auto;
}

.viz-root[data-mobile="true"] .viz-m-sheet-hdr {
  display: flex;
  flex-direction: column;
  align-items: stretch;
  gap: 6px;
  padding: 8px 14px 10px;
  border-bottom: 1px solid var(--border);
  flex-shrink: 0;
  touch-action: pan-y;
}
.viz-root[data-mobile="true"] .viz-m-sheet-handle {
  width: 38px;
  height: 4px;
  border-radius: 999px;
  background: var(--border-strong);
  margin: 0 auto;
}
.viz-root[data-mobile="true"] .viz-m-sheet-title-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.viz-root[data-mobile="true"] .viz-m-sheet-title {
  font-size: 14px;
  font-weight: 800;
  color: var(--text-primary);
  letter-spacing: -0.01em;
}
.viz-root[data-mobile="true"] .viz-m-sheet-close {
  min-width: 44px;
  height: 36px;
  padding: 0 10px;
  border-radius: 9px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-card-bg);
  color: var(--text-primary);
  font-size: 16px;
  font-weight: 700;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}

.viz-root[data-mobile="true"] .viz-m-sheet-body {
  overflow-y: auto;
  -webkit-overflow-scrolling: touch;
  padding: 12px 14px 18px;
  display: flex;
  flex-direction: column;
  gap: 13px;
}
.viz-root[data-mobile="true"] .viz-m-sec-label {
  font-size: 10.5px;
  font-weight: 800;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  color: var(--text-muted);
  margin-bottom: 6px;
}
.viz-root[data-mobile="true"] .viz-m-sec[hidden] {
  display: none;
}

/* Sheet A Controls */
.viz-root[data-mobile="true"] .viz-m-cam-row {
  display: grid;
  grid-template-columns: repeat(5, 1fr);
  gap: 6px;
}
.viz-root[data-mobile="true"] .viz-m-cam-row.is-2d {
  grid-template-columns: 1fr;
}
.viz-root[data-mobile="true"] .viz-m-seg-row {
  display: grid;
  grid-template-columns: repeat(2, 1fr);
  gap: 6px;
}
.viz-root[data-mobile="true"] .viz-m-seg-row.cols-3 {
  grid-template-columns: repeat(3, 1fr);
}
.viz-root[data-mobile="true"] .viz-m-seg-btn {
  min-height: 44px;
  padding: 6px 8px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-card-bg);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  cursor: pointer;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 1px;
  text-align: center;
  line-height: 1.15;
  -webkit-tap-highlight-color: transparent;
}
.viz-root[data-mobile="true"] .viz-m-seg-btn small {
  font-size: 9.5px;
  font-weight: 600;
  color: var(--text-muted);
}
.viz-root[data-mobile="true"] .viz-m-seg-btn.active {
  background: var(--viz-m-blue);
  border-color: var(--viz-m-blue);
  color: #ffffff;
}
.viz-root[data-mobile="true"] .viz-m-seg-btn.active small {
  color: rgba(255, 255, 255, 0.84);
}
.viz-root[data-mobile="true"] .viz-m-seg-btn.compact {
  min-height: 38px;
  font-size: 11.5px;
}
.viz-root[data-mobile="true"] .viz-m-orient-btn {
  margin-top: 7px;
  width: 100%;
  min-height: 44px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-card-bg);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  cursor: pointer;
  display: flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
}
.viz-root[data-mobile="true"] .viz-m-setup-row {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  margin-bottom: 8px;
}
.viz-root[data-mobile="true"] .viz-m-setup-row:empty {
  display: none;
  margin-bottom: 0;
}
.viz-root[data-mobile="true"] .viz-m-setup-chip {
  min-height: 44px;
  padding: 0 14px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-card-bg);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  cursor: pointer;
}
.viz-root[data-mobile="true"] .viz-m-setup-chip.active {
  background: var(--viz-m-blue);
  border-color: var(--viz-m-blue);
  color: #ffffff;
}
.viz-root[data-mobile="true"] .viz-m-toggle-grid {
  display: grid;
  grid-template-columns: repeat(2, 1fr);
  gap: 7px;
}
.viz-root[data-mobile="true"] .viz-m-layer-pill {
  min-height: 44px;
  padding: 0 12px;
  border-radius: 10px;
  border: 1px solid var(--border);
  background: var(--viz-m-card-bg);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  cursor: pointer;
  text-align: left;
  -webkit-tap-highlight-color: transparent;
}
.viz-root[data-mobile="true"] .viz-m-layer-pill.on {
  background: var(--viz-m-blue-soft);
  border-color: var(--viz-m-blue);
  color: var(--text-primary);
}
.viz-root[data-mobile="true"] .viz-m-dot-ind {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  background: var(--text-muted);
  flex-shrink: 0;
}
.viz-root[data-mobile="true"] .viz-m-layer-pill.on .viz-m-dot-ind {
  background: var(--viz-m-blue);
}
.viz-root[data-mobile="true"] .viz-m-legend-box {
  display: flex;
  flex-wrap: wrap;
  gap: 8px 11px;
  padding: 10px 11px;
  border-radius: 10px;
  background: var(--viz-m-card-bg);
  border: 1px solid var(--border);
  font-size: 11px;
  font-weight: 600;
  color: var(--text-primary);
}
.viz-root[data-mobile="true"] .viz-m-prof-list {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  margin-top: 8px;
}
.viz-root[data-mobile="true"] .viz-m-prof-list:empty {
  display: none;
  margin-top: 0;
}
.viz-root[data-mobile="true"] .viz-m-prof-chip {
  min-height: 36px;
  padding: 0 10px;
  border-radius: 8px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-card-bg);
  color: var(--text-primary);
  font-family: var(--font-mono, monospace);
  font-size: 11px;
  font-weight: 600;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  cursor: pointer;
}
.viz-root[data-mobile="true"] .viz-m-prof-chip i {
  width: 8px;
  height: 8px;
  border-radius: 2px;
  background: var(--prof-color, #22d3ee);
  display: inline-block;
}
.viz-root[data-mobile="true"] .viz-m-prof-chip small {
  color: var(--text-muted);
  font-size: 9.5px;
}

/* Sheet C Controls & Telemetry Cards */
.viz-root[data-mobile="true"] .viz-mc-step-nav {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.viz-root[data-mobile="true"] .viz-mc-step-btn {
  min-height: 44px;
  min-width: 78px;
  padding: 0 11px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-card-bg);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  cursor: pointer;
  flex-shrink: 0;
}
.viz-root[data-mobile="true"] .viz-mc-step-meta {
  flex: 1;
  min-width: 0;
  text-align: center;
}
.viz-root[data-mobile="true"] .viz-mc-step-title {
  font-size: 12.5px;
  font-weight: 800;
  color: var(--text-primary);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.viz-root[data-mobile="true"] .viz-mc-step-sub {
  font-size: 10.5px;
  color: var(--text-secondary);
  margin-top: 2px;
  display: flex;
  align-items: center;
  justify-content: center;
  gap: 5px;
  flex-wrap: wrap;
}
.viz-root[data-mobile="true"] .viz-mc-kind-badge {
  font-family: var(--font-mono, monospace);
  font-size: 9.5px;
  font-weight: 800;
  padding: 1px 5px;
  border-radius: 4px;
  background: var(--viz-m-blue-soft);
  color: var(--viz-m-cyan);
}
.viz-root[data-mobile="true"] .viz-mc-kind-badge.is-rapid {
  background: var(--amber-bg, rgba(245, 158, 11, 0.15));
  color: var(--amber, #f59e0b);
}
.viz-root[data-mobile="true"] .viz-mc-kind-badge.is-crash {
  background: var(--red-bg, rgba(239, 68, 68, 0.16));
  color: var(--red, #ef4444);
}
.viz-root[data-mobile="true"] .viz-mc-coords-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 7px;
  font-family: var(--font-mono, monospace);
  text-align: center;
}
.viz-root[data-mobile="true"] .viz-mc-coords-grid.cols-2 {
  grid-template-columns: repeat(2, 1fr);
}
.viz-root[data-mobile="true"] .viz-mc-coord-card {
  padding: 8px 6px;
  border-radius: 10px;
  background: var(--viz-m-card-bg);
  border: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.viz-root[data-mobile="true"] .viz-mc-coord-card span {
  font-size: 9.5px;
  font-weight: 700;
  color: var(--text-muted);
  letter-spacing: 0.04em;
}
.viz-root[data-mobile="true"] .viz-mc-coord-card strong {
  font-size: 13.5px;
  font-weight: 800;
  color: var(--text-primary);
}
.viz-root[data-mobile="true"] .viz-mc-coord-card.is-z strong {
  color: var(--viz-m-cyan);
}
.viz-root[data-mobile="true"] .viz-mc-rotary-row {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 6px;
  padding: 7px 10px;
  border-radius: 10px;
  background: var(--viz-m-card-bg);
  border: 1px solid var(--border);
  font-family: var(--font-mono, monospace);
  font-size: 11px;
  color: var(--text-primary);
}
.viz-root[data-mobile="true"] .viz-mc-nc-card {
  width: 100%;
  min-height: 48px;
  padding: 9px 12px;
  border-radius: 11px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-card-bg);
  color: var(--text-primary);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  text-align: left;
  cursor: pointer;
}
.viz-root[data-mobile="true"] .viz-mc-nc-card:disabled {
  cursor: default;
  opacity: 0.82;
}
.viz-root[data-mobile="true"] .viz-mc-nc-meta {
  min-width: 0;
  flex: 1;
}
.viz-root[data-mobile="true"] .viz-mc-nc-lbl {
  font-size: 9.5px;
  font-weight: 800;
  text-transform: uppercase;
  letter-spacing: 0.05em;
  color: var(--text-muted);
}
.viz-root[data-mobile="true"] .viz-mc-nc-code {
  font-family: var(--font-mono, monospace);
  font-size: 11.5px;
  font-weight: 700;
  color: var(--viz-m-blue);
  margin-top: 2px;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.viz-root[data-mobile="true"] .viz-mc-nc-jump {
  font-size: 11.5px;
  font-weight: 800;
  color: var(--viz-m-blue);
  flex-shrink: 0;
}
.viz-root[data-mobile="true"] .viz-mc-modals-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
  font-family: var(--font-mono, monospace);
  font-size: 10.5px;
}
.viz-root[data-mobile="true"] .viz-mc-chip {
  padding: 3px 7px;
  border-radius: 6px;
  background: var(--viz-m-card-bg);
  border: 1px solid var(--border);
  color: var(--text-primary);
  font-weight: 700;
}
.viz-root[data-mobile="true"] .viz-mc-chip.is-blue {
  background: var(--viz-m-blue-soft);
  border-color: color-mix(in srgb, var(--viz-m-blue) 45%, transparent);
  color: var(--viz-m-blue);
}
.viz-root[data-mobile="true"] .viz-mc-chip.is-green {
  background: var(--green-bg, rgba(34, 197, 94, 0.14));
  color: var(--green, #22c55e);
}
.viz-root[data-mobile="true"] .viz-mc-chip.is-amber {
  background: var(--amber-bg, rgba(245, 158, 11, 0.15));
  color: var(--amber, #f59e0b);
}
.viz-root[data-mobile="true"] .viz-mc-dtg-row {
  margin-top: 7px;
  padding: 6px 10px;
  border-radius: 8px;
  background: var(--viz-m-card-bg);
  border: 1px solid var(--border);
  font-family: var(--font-mono, monospace);
  font-size: 10.5px;
  color: var(--text-secondary);
  display: flex;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.viz-root[data-mobile="true"] .viz-mc-info-card {
  padding: 9px 11px;
  border-radius: 10px;
  background: var(--viz-m-card-bg);
  border: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 6px;
  font-size: 11px;
  color: var(--text-secondary);
}
.viz-root[data-mobile="true"] .viz-mc-info-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-weight: 800;
  color: var(--text-primary);
}
.viz-root[data-mobile="true"] .viz-mc-ref-axes {
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.viz-root[data-mobile="true"] .viz-mc-ref-btn {
  min-height: 38px;
  padding: 6px 9px;
  border-radius: 8px;
  border: 1px solid var(--border);
  background: var(--viz-m-sheet-bg);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11px;
  text-align: left;
  cursor: pointer;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.viz-root[data-mobile="true"] .viz-mc-ref-btn.is-focused {
  border-color: var(--viz-m-blue);
  background: var(--viz-m-blue-soft);
}
.viz-root[data-mobile="true"] .viz-mc-mini-btn {
  min-height: 32px;
  padding: 0 9px;
  border-radius: 7px;
  border: 1px solid var(--border-strong);
  background: var(--viz-m-sheet-bg);
  color: var(--text-primary);
  font-size: 10.5px;
  font-weight: 700;
  cursor: pointer;
}
.viz-root[data-mobile="true"] .viz-mc-mini-btn.active {
  background: var(--viz-m-blue);
  border-color: var(--viz-m-blue);
  color: #ffffff;
}

/* Flush 54px Bottom Playback Dock (with safe-area-inset-bottom & touch-action:none scrubber) */
.viz-root[data-mobile="true"] .viz-controls {
  padding: 6px 10px calc(6px + env(safe-area-inset-bottom, 0px));
  min-height: 54px;
  flex-shrink: 0;
  border-top: 1px solid var(--border);
  background: var(--bg-surface, var(--bg-app));
  z-index: 15;
}
.viz-root[data-mobile="true"] .viz-ctrl-row {
  gap: 8px;
  min-height: 42px;
  align-items: center;
}
.viz-root[data-mobile="true"] .viz-play-btn {
  min-width: 44px;
  width: 44px;
  height: 44px;
  padding: 0;
  border-radius: 11px;
  font-size: 15px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
}
.viz-root[data-mobile="true"] .viz-controls [data-action="prev-step"],
.viz-root[data-mobile="true"] .viz-controls [data-action="next-step"],
.viz-root[data-mobile="true"] .viz-controls [data-toggle="autopause"],
.viz-root[data-mobile="true"] .viz-step-lbl,
.viz-root[data-mobile="true"] .viz-controls [data-el="speed"] {
  display: none;
}
.viz-root[data-mobile="true"] .viz-m-speed-pill {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  height: 38px;
  min-width: 42px;
  padding: 0 8px;
  border-radius: 9px;
  font-size: 11.5px;
  font-weight: 700;
  flex-shrink: 0;
}
.viz-root[data-mobile="true"] .viz-scrubber-wrap {
  height: 42px;
  min-width: 80px;
  flex: 1;
}
.viz-root[data-mobile="true"] .viz-scrubber {
  height: 42px;
  -webkit-appearance: none;
  appearance: none;
  background: transparent;
  touch-action: none;
}
.viz-root[data-mobile="true"] .viz-scrubber::-webkit-slider-runnable-track {
  height: 5px;
  border-radius: 999px;
  background: var(--border-strong);
}
.viz-root[data-mobile="true"] .viz-scrubber::-webkit-slider-thumb {
  -webkit-appearance: none;
  appearance: none;
  width: 22px;
  height: 22px;
  border-radius: 50%;
  background: var(--viz-m-blue);
  border: 2px solid var(--bg-surface, #121316);
  box-shadow: 0 2px 6px rgba(0, 0, 0, 0.36);
  margin-top: -8.5px;
}
.viz-root[data-mobile="true"] .viz-scrubber::-moz-range-track {
  height: 5px;
  border-radius: 999px;
  background: var(--border-strong);
}
.viz-root[data-mobile="true"] .viz-scrubber::-moz-range-thumb {
  width: 22px;
  height: 22px;
  border-radius: 50%;
  background: var(--viz-m-blue);
  border: 2px solid var(--bg-surface, #121316);
  box-shadow: 0 2px 6px rgba(0, 0, 0, 0.36);
}
.viz-root[data-mobile="true"] .viz-move-counter {
  font-size: 10.5px;
  min-width: 52px;
  text-align: right;
  flex-shrink: 0;
}
.viz-move-step-btn {
  padding: 4px 7px;
  min-width: 24px;
  font-size: 13px;
  line-height: 1;
}
.viz-step-zoom-btn.active {
  background: rgba(56, 189, 248, 0.18);
  border-color: rgba(56, 189, 248, 0.55);
  color: #38bdf8;
}
.viz-root[data-viz-theme="light"] .viz-step-zoom-btn.active {
  background: rgba(2, 132, 199, 0.12);
  border-color: rgba(2, 132, 199, 0.45);
  color: #0369a1;
}
.viz-move-counter {
  cursor: pointer;
  border-radius: 4px;
  padding: 2px 5px;
  transition: background 0.12s ease, color 0.12s ease;
}
.viz-move-counter:hover {
  background: rgba(148, 163, 184, 0.16);
}
.viz-move-input {
  width: 66px;
  padding: 2px 5px;
  font: inherit;
  font-size: 11.5px;
  font-variant-numeric: tabular-nums;
  border-radius: 4px;
  border: 1px solid rgba(56, 189, 248, 0.7);
  background: rgba(15, 23, 42, 0.92);
  color: #e2e8f0;
  outline: none;
}
.viz-root[data-viz-theme="light"] .viz-move-input {
  background: #ffffff;
  color: #0f172a;
  border-color: #0284c7;
}
.viz-compare-step-btn {
  border-color: rgba(34, 211, 238, 0.45);
  color: #67e8f9;
  background: rgba(34, 211, 238, 0.08);
  font-weight: 600;
}
.viz-root[data-viz-theme="light"] .viz-compare-step-btn {
  border-color: rgba(2, 132, 199, 0.45);
  color: #0369a1;
  background: rgba(2, 132, 199, 0.08);
}
.viz-compare-step-btn.active {
  background: rgba(34, 211, 238, 0.22);
  border-color: rgba(34, 211, 238, 0.72);
  color: #22d3ee;
}
.viz-udiff-panel {
  position: absolute;
  top: 52px;
  right: 12px;
  width: 298px;
  max-width: calc(100% - 24px);
  max-height: calc(100% - 76px);
  overflow-y: auto;
  background: rgba(11, 17, 32, 0.92);
  border: 1px solid rgba(148, 163, 184, 0.28);
  border-radius: 10px;
  padding: 10px 11px;
  color: #e2e8f0;
  font-size: 11.5px;
  backdrop-filter: blur(8px);
  box-shadow: 0 10px 28px rgba(0, 0, 0, 0.45);
  z-index: 28;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.viz-root[data-viz-theme="light"] .viz-udiff-panel {
  background: rgba(255, 255, 255, 0.95);
  color: #0f172a;
  border-color: rgba(15, 23, 42, 0.16);
}
.viz-udiff-panel.drag-over {
  border-color: #22d3ee;
  box-shadow: 0 0 0 2px rgba(34, 211, 238, 0.4);
}
.viz-udiff-hdr {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}
.viz-udiff-title {
  font-weight: 600;
  font-size: 12px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.viz-udiff-close {
  border: 0;
  background: transparent;
  color: inherit;
  opacity: 0.7;
  cursor: pointer;
  font-size: 14px;
  padding: 0 3px;
}
.viz-udiff-close:hover { opacity: 1; }
.viz-udiff-row {
  display: flex;
  align-items: center;
  gap: 4px;
  flex-wrap: wrap;
}
.viz-udiff-seg {
  display: grid;
  grid-template-columns: repeat(4, 1fr);
  gap: 3px;
}
.viz-udiff-btn {
  padding: 3px 6px;
  font-size: 10.5px;
  border-radius: 5px;
  border: 1px solid rgba(148, 163, 184, 0.30);
  background: rgba(30, 41, 59, 0.55);
  color: inherit;
  cursor: pointer;
}
.viz-root[data-viz-theme="light"] .viz-udiff-btn {
  background: rgba(241, 245, 249, 0.9);
  border-color: rgba(15, 23, 42, 0.18);
}
.viz-udiff-btn.active {
  background: rgba(34, 211, 238, 0.22);
  border-color: rgba(34, 211, 238, 0.65);
  color: #22d3ee;
  font-weight: 600;
}
.viz-root[data-viz-theme="light"] .viz-udiff-btn.active {
  color: #0369a1;
  border-color: #0284c7;
  background: rgba(2, 132, 199, 0.12);
}
.viz-udiff-slider-row {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 10.5px;
}
.viz-udiff-slider-row input[type="range"] { flex: 1; min-width: 0; }
.viz-udiff-manual {
  border-top: 1px solid rgba(148, 163, 184, 0.22);
  padding-top: 6px;
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.viz-udiff-manual-hdr {
  display: flex;
  align-items: center;
  justify-content: space-between;
  background: rgba(30, 41, 59, 0.45);
  border: 1px solid rgba(148, 163, 184, 0.22);
  border-radius: 6px;
  padding: 4px 7px;
  font-size: 10.5px;
  font-weight: 600;
  color: inherit;
  cursor: pointer;
  width: 100%;
  text-align: left;
}
.viz-root[data-viz-theme="light"] .viz-udiff-manual-hdr {
  background: rgba(241, 245, 249, 0.92);
  border-color: rgba(15, 23, 42, 0.16);
}
.viz-udiff-manual-body {
  display: flex;
  flex-direction: column;
  gap: 6px;
  padding: 2px 1px;
}
.viz-udiff-axes {
  display: grid;
  grid-template-columns: repeat(6, 1fr);
  gap: 3px;
}
.viz-udiff-rot-grid {
  display: grid;
  grid-template-columns: 36px auto auto 1fr;
  gap: 3px 4px;
  align-items: center;
  font-size: 10px;
}
.viz-udiff-off-grid {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  gap: 4px;
  font-size: 10px;
}
.viz-udiff-off-cell {
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.viz-udiff-num {
  width: 100%;
  min-width: 0;
  padding: 2px 4px;
  font-size: 10.5px;
  font-variant-numeric: tabular-nums;
  border-radius: 4px;
  border: 1px solid rgba(148, 163, 184, 0.30);
  background: rgba(15, 23, 42, 0.58);
  color: inherit;
}
.viz-root[data-viz-theme="light"] .viz-udiff-num {
  background: #ffffff;
  border-color: rgba(15, 23, 42, 0.22);
}
@keyframes vizUdiffPulse {
  0%, 100% { box-shadow: 0 0 0 0 rgba(16, 185, 129, 0.45); }
  50% { box-shadow: 0 0 0 4px rgba(16, 185, 129, 0.08); }
}
.viz-udiff-ok-btn {
  width: 100%;
  padding: 5px 10px;
  font-size: 11px;
  font-weight: 700;
  border-radius: 6px;
  border: 1px solid rgba(16, 185, 129, 0.55);
  background: rgba(16, 185, 129, 0.16);
  color: #34d399;
  cursor: pointer;
  letter-spacing: 0.01em;
}
.viz-udiff-ok-btn.dirty {
  background: rgba(16, 185, 129, 0.30);
  border-color: #10b981;
  color: #ecfdf5;
  animation: vizUdiffPulse 1.8s ease-in-out infinite;
}
.viz-root[data-viz-theme="light"] .viz-udiff-ok-btn {
  background: rgba(5, 150, 105, 0.10);
  border-color: rgba(5, 150, 105, 0.55);
  color: #047857;
}
.viz-root[data-viz-theme="light"] .viz-udiff-ok-btn.dirty {
  background: #059669;
  border-color: #047857;
  color: #ffffff;
}
.viz-udiff-metrics {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 3px 8px;
  font-size: 10.5px;
  font-variant-numeric: tabular-nums;
  padding: 6px 7px;
  border-radius: 6px;
  background: rgba(15, 23, 42, 0.45);
}
.viz-root[data-viz-theme="light"] .viz-udiff-metrics {
  background: rgba(241, 245, 249, 0.85);
}
.viz-udiff-metrics .lbl { opacity: 0.72; }
.viz-udiff-colorbar {
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 9.5px;
  opacity: 0.9;
}
.viz-udiff-bar {
  height: 7px;
  border-radius: 4px;
  background: linear-gradient(90deg, #ef4444 0%, #f59e0b 25%, #29cc7a 50%, #22d3ee 75%, #2563eb 100%);
}
.viz-udiff-bar-lbls {
  display: flex;
  justify-content: space-between;
}
.viz-udiff-status {
  font-size: 10.5px;
  opacity: 0.85;
  color: #38bdf8;
}
.viz-prov-pill {
  position: absolute;
  bottom: 54px;
  left: 50%;
  transform: translateX(-50%);
  display: inline-flex;
  align-items: center;
  gap: 8px;
  padding: 5px 10px;
  border-radius: 999px;
  background: rgba(11, 17, 32, 0.92);
  border: 1px solid rgba(251, 191, 36, 0.55);
  color: #fef3c7;
  font-size: 11.5px;
  box-shadow: 0 8px 22px rgba(0, 0, 0, 0.4);
  z-index: 29;
  max-width: calc(100% - 28px);
  white-space: nowrap;
}
.viz-root[data-viz-theme="light"] .viz-prov-pill {
  background: rgba(255, 251, 235, 0.96);
  border-color: rgba(217, 119, 6, 0.55);
  color: #78350f;
}
.viz-prov-text {
  overflow: hidden;
  text-overflow: ellipsis;
}
.viz-prov-btn {
  border: 1px solid rgba(251, 191, 36, 0.45);
  background: rgba(251, 191, 36, 0.14);
  color: inherit;
  border-radius: 999px;
  padding: 1px 7px;
  font-size: 10.5px;
  cursor: pointer;
}
.viz-prov-btn.active {
  background: rgba(251, 191, 36, 0.34);
  font-weight: 600;
}
.viz-prov-close {
  border: 0;
  background: transparent;
  color: inherit;
  opacity: 0.75;
  cursor: pointer;
  font-size: 13px;
  padding: 0 2px;
}
.viz-prov-close:hover { opacity: 1; }
.viz-udiff-ops {
  max-height: 155px;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 3px;
  border-top: 1px solid rgba(148, 163, 184, 0.22);
  padding-top: 6px;
}
.viz-udiff-op-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  padding: 3px 6px;
  border-radius: 5px;
  border: 1px solid rgba(148, 163, 184, 0.16);
  background: rgba(15, 23, 42, 0.42);
  color: inherit;
  cursor: pointer;
  font-size: 10px;
  text-align: left;
  width: 100%;
}
.viz-udiff-op-row:hover {
  border-color: rgba(251, 191, 36, 0.65);
  background: rgba(251, 191, 36, 0.14);
}
.viz-udiff-op-name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  flex: 1;
}
.viz-udiff-badge {
  font-size: 9px;
  font-weight: 700;
  padding: 1px 4px;
  border-radius: 3px;
  flex-shrink: 0;
}
.viz-udiff-badge.PASS { background: rgba(34, 197, 94, 0.22); color: #4ade80; }
.viz-udiff-badge.WARN { background: rgba(245, 158, 11, 0.22); color: #fbbf24; }
.viz-udiff-badge.ISSUE { background: rgba(239, 68, 68, 0.24); color: #f87171; }
`;

export function selectMill3RenderEngine({
  useWebGL = false,
  renderMode = 'cad',
  playing = false,
  setupIndex = 1,
  M = null,
  fullCount = 0,
  frac = 0,
  total = 0,
  activeMillDiff = null,
  activeCompareHeatmap = null,
} = {}) {
  const hasMillGrid = Boolean(M && (M.initial_z_b64 || M.initial_z) && M.nx > 0 && M.ny > 0);
  const vm = M?.volumetric_mesh;
  const hasVolumetricMesh = Boolean(
    vm && (
      vm.final_mesh?.tri_count > 0 ||
      vm.initial_mesh?.tri_count > 0 ||
      (Array.isArray(vm.step_meshes) && vm.step_meshes.some((sm) => sm?.mesh?.tri_count > 0))
    )
  );
  const isCarryoverSetup = Number(setupIndex || 1) >= 2 || Boolean(M?.from_setup);
  const atStartOrEnd = (fullCount <= 0 && frac <= 0.02) || fullCount >= total;
  const atCadEventBoundary = atStartOrEnd || (
    frac <= 0.02 &&
    Array.isArray(M?.cad?.events) &&
    M.cad.events.some((e) => (e.at_segment ?? -1) === fullCount)
  );
  const atVolStepBoundary = atStartOrEnd || (
    frac <= 0.02 &&
    Array.isArray(vm?.step_meshes) &&
    vm.step_meshes.some((sm) => (sm?.after_segment ?? -1) === fullCount)
  );
  // Multi-setup 3D volumetric carryover & stepped revolved blank stock (Turn → Mill):
  // whenever a carryover setup (Op 2+) OR a 3-axis milling setup starting from a stepped
  // revolved blank has a true 3D volumetric mesh (`initial_mesh` / `step_meshes` / `final_mesh`),
  // keep `useVolumetric3D = true` during BOTH live playback AND scrubbing/paused, and in BOTH
  // CAD Solid and Voxel modes. Falling back to the 2.5D heightfield collapses each (x, y) column
  // into [bottom_z, heights], hiding turned shoulders, grooves, bores, and carried-over side cuts.
  const isRevolvedStock = Boolean(M?.cad?.stock_form === 'revolved');
  const useVolumetric3D = Boolean(
    useWebGL &&
    hasVolumetricMesh &&
    (isCarryoverSetup || isRevolvedStock) &&
    !activeMillDiff &&
    !activeCompareHeatmap
  );
  // In CAD Solid mode (when not rendering 3D volumetric carryover), render crisp exact B-Rep
  // whenever paused, scrubbing, stepping, or at start/end; switch temporarily to live 2.5D
  // heightfield carving while actively playing mid-operation so chip removal animates smoothly.
  const wantsLiveCarving = Boolean(
    !useVolumetric3D &&
    playing &&
    hasMillGrid &&
    !atCadEventBoundary
  );
  const useCadSolid = Boolean(
    useWebGL &&
    !useVolumetric3D &&
    renderMode === 'cad' &&
    Boolean(M?.cad) &&
    !wantsLiveCarving &&
    !activeMillDiff &&
    !activeCompareHeatmap
  );
  const useAnalytical2D = Boolean(
    !useWebGL &&
    renderMode === 'cad' &&
    Boolean(M?.cad) &&
    !wantsLiveCarving &&
    !activeMillDiff &&
    !activeCompareHeatmap
  );
  const actualMillEngine = useVolumetric3D
    ? 'volumetric_3d'
    : useCadSolid
      ? 'cad_solid'
      : useWebGL
        ? (renderMode === 'cad' && !activeMillDiff && !activeCompareHeatmap ? 'live_carving' : 'voxel_webgl')
        : useAnalytical2D
          ? 'cad_2d'
          : 'fallback_2d';

  return {
    hasMillGrid,
    hasVolumetricMesh,
    isCarryoverSetup,
    atStartOrEnd,
    atCadEventBoundary,
    atVolStepBoundary,
    wantsLiveCarving,
    useVolumetric3D,
    useCadSolid,
    useAnalytical2D,
    actualMillEngine,
  };
}

function normalizeLatheViewOption(val) {
  const s = String(val ?? '').trim().toLowerCase();
  if (s === '3d' || s === '3d_cutaway' || s === '3d-cutaway' || s === 'cutaway') return '3d';
  if (s === '2d' || s === '2d_section' || s === '2d-section' || s === 'section') return '2d';
  return '2d';
}

function normalizeDisplayModeOption(options = {}) {
  if (options.customerMode === true) return 'customer';
  const raw = String(options.mode ?? options.displayMode ?? 'full').trim().toLowerCase();
  return (raw === 'customer' || raw === 'minimal') ? 'customer' : 'full';
}

export class ClearNCVisualizer {
  constructor(hostEl, options = {}) {
    this.hostEl = hostEl;
    this._destroyed = false;
    this._disposingGl = false;
    this.displayMode = normalizeDisplayModeOption(options);
    this.customerMode = this.displayMode === 'customer';
    this.onStepActive = options.onStepActive || (() => {});
    this.onStageActive = options.onStageActive || (() => {});
    this.onCollisionClick = options.onCollisionClick || (() => {});
    this.onGougeClick = options.onGougeClick || (() => {});
    this.onDiagnosticClick = options.onDiagnosticClick || (() => {});
    this.onProfileClick = options.onProfileClick || (() => {});
    this.onResolutionChange = options.onResolutionChange || (() => {});
    this.onStepDeviationChange = options.onStepDeviationChange || (() => {});
    this.onOrientPart = options.onOrientPart || null;
    this.onGcodeLineActive = options.onGcodeLineActive || (() => {});
    this.onDivergenceClick = options.onDivergenceClick || (() => {});
    this.onSimSourceChange = options.onSimSourceChange || (() => {});

    // Unified Physically Exact WASM Session & Single-Flight Frame Streaming State (v0.27.0)
    this._exactClient = null;
    this._exactSessionId = 0;
    this._exactSessionLoading = false;
    this._exactGen = 0;
    this._exactFrameReqId = 0;
    this._exactAppliedReqId = 0;
    this._exactFrame = null;
    this._exactFrameSetupIdx = -1;
    this._exactFrameKey = '';
    this._exactAppliedKey = '';
    this._exactInflight = false;
    this._exactInflightKey = '';
    this._exactInflightSince = 0;
    this._exactPendingReq = null;
    this._exactFailState = null;
    this._exactStepDevFrame = null;
    this._exactStepDevSetupIdx = -1;
    this._exactStepDevKey = '';
    this._exactStepDevAppliedKey = '';
    this._exactStepDevInflight = false;
    this._exactStepDevPendingReq = null;
    this._stepTrisCache = new WeakMap();

    this.simulation = null;
    this.planSimulation = null;
    this.gcodeSimulation = null;
    this.gcodeCompare = null;
    this.gcodeVerification = null;
    this.gcodeTextMap = null;
    this._gcodeLinesCache = new Map();
    this._ncModalsCache = new Map();
    this._segModalsCache = new WeakMap();
    this._compareHeatmapCache = new WeakMap();
    this.simSource = 'plan'; // 'plan' | 'gcode' | 'compare'
    this.showCncModals = false; // Collapsed pill by default in G-Code/Compare modes
    this.showCompareHeatmap = false; // Default OFF so Compare toolpath overlay stays clean
    this._lastCncModalsSnapshot = null;
    this.focusedDivergence = null;
    this._lastNotifiedGcodeKey = null;
    this._activeHudGcodeMeta = null;
    this.gouges = [];
    this.focusedGouge = null;
    this.diagnostics = [];
    this.showDiagnostics = !this.customerMode;
    this.focusedDiagnostic = null;
    this.hoveredDiagnostic = null;
    this.theme = options.theme || 'dark';
    this.resolution = options.resolution || 'high';
    this.renderMode = 'cad'; // 'cad' | 'voxel_high' | 'voxel_ultra'
    this.mill5Mode = 'cad';  // 'cad' | 'voxel_standard' | 'voxel_high' | 'voxel_ultra'
    this.mill5View = 'machine'; // 'machine' | 'part'
    this.latheView = normalizeLatheViewOption(
      options.defaultLatheView ?? options.latheView ?? options.initialView ?? '2d'
    );   // '2d' | '3d'
    this._defaultLatheView = this.latheView;
    this.setupIdx = 0;
    this.stages = [];
    this.stageIdx = 0;
    this._inStageSwitch = false;

    // Playback state
    this.playing = false;
    this.speed = 1;
    this.playPos = 0;
    this.stepZoom = false;
    this._scrubberZoomRange = null;
    this._editingMoveCounter = false;
    this._rafId = null;
    this._lastTs = 0;
    this._pulsePhase = 0;
    this._tailstockSpinPhase = 0;
    this._lastNotifiedStepKey = null;

    // Display toggles
    this.showToolpaths = false;
    this.showRapids = false;
    this.toolpathScope = 'op'; // 'op' | 'step' | 'setup'
    this.focusedOpLine = null;
    this.focusedStepIndex = null;
    this._opGroupsCache = new WeakMap();
    this._cachedToolpathRange = null;
    this._cachedToolpathRangeSegs = null;
    this._cachedToolpathRangeScope = '';
    this._cachedToolpathRangeActiveKey = null;
    this._cachedToolpathRangeFocusLine = 0;
    this._cachedToolpathRangeFocusStep = null;
    this.showFixtures = true;
    this.showStockGhost = true;
    this.showDatums = true;
    this.showCollisionLabels = true;
    this.showMeasure = false;
    this.showProfiles = true;
    this._focusedRefAxis = null;
    this._refChecklistOpen = false;
    this._handoffCollapsed = true;
    this._refCardPhaseKey = '';
    this._camAnim = null;
    this.hoveredProfileName = null;
    this.hoveredFixture = null;
    this._hitProfilePolys = [];
    this._hitFixtureBoxes = [];
    this.showTargetCad = false;  // Default OFF: show pure ClearNC machined output until user enables STEP Overlay
    this.showStepDiff = false;   // Default OFF: color-coded Green/Blue/Red STEP deviation heatmap
    this.targetCadMesh = null;
    // Pure-client Upload Target STEP & 3D Visual Diff state (v0.29.49)
    this._uStepMesh = null;
    this._uStepName = '';
    this._uStepAlign = { axisMap: '+Z', flip: false, rotXDeg: 0, rotYDeg: 0, yawDeg: 0, dxMm: 0, dyMm: 0, dzMm: 0 };
    this._uStepManualOpen = false;
    this._uStepAlignDirty = false;
    this._uStepMode = 'heatmap'; // 'heatmap' | 'overlay' | 'both' | 'target'
    this._uStepTolMm = 1.0;
    this._uStepOpacity = 0.28;
    this._uStepAlignedBuf = null;
    this._uStepDiffResult = null;
    this._uStepBusy = false;
    this._uStepSourceKey = '';
    this._uStepGen = 0;
    // Bidirectional Surface <-> Code Provenance state (v0.29.49)
    this._allowTargetStepCodeLink = false;
    this._selectedOpId = 0;
    this._selectedPatchMode = 'op'; // 'patch' | 'op'
    this._selectedPatchSet = null;
    this._selectedProvEntry = null;
    this._pendingHighlightOpId = 0;
    this._followCursorTimeline = false;
    this._lastGlCam = null;
    this.onSurfaceSelect = typeof options.onSurfaceSelect === 'function' ? options.onSurfaceSelect : null;
    this.stepDeviation = null;
    this._stepDiffCardOpen = false;
    this.autoPause = false;
    this.focusedCollision = null;
    this._confirmedCheckpoints = new Set();
    this._activeCheckpointSegIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._pendingNextSetupIdx = -1;

    // Camera state (3D Mill)
    this.yaw = -0.66;
    this.pitch = 0.58;
    this.millZoom = 1.0;
    this.millPanX = 0;
    this.millPanY = 0;

    // Camera state (2D Lathe)
    this.latheZoom = 1.0;
    this.lathePanX = 0;
    this.lathePanY = 0;

    // Pointer & multi-touch state
    this._mobileMode = Boolean(options.mobileMode);
    this._mobileDrawerOpen = false;
    this._mobileActiveSheet = null; // null | 'sheetA' | 'sheetC'
    this._mobileShowDatumLabels = false; // Default OFF on mobile: crisp compact G54 triad only
    this._mobilePinLegend = false; // Optional translucent legend bar pinned on 3D canvas
    this._mobileJobBadge = '';
    this._activeCamPreset = 'iso';
    this._setupStepStatsCache = new WeakMap();
    this._lastHudState = null;
    this._dragging = false;
    this._dragMode = 'orbit';
    this._dragLastX = 0;
    this._dragLastY = 0;
    this._touchMode = 'none';
    this._touchStartX = 0;
    this._touchStartY = 0;
    this._touchLastX = 0;
    this._touchLastY = 0;
    this._touchStartTime = 0;
    this._touchTotalMove = 0;
    this._touchDragActive = false;
    this._touchHadMulti = false;
    this._pinchPrevDist = 0;
    this._pinchPrevMidX = 0;
    this._pinchPrevMidY = 0;
    this._hitCrashBoxes = [];
    this._hitGougeBoxes = [];
    this._hitDivergenceBoxes = [];
    this._hitDiagBoxes = [];
    this._hitProfilePolys = [];

    // Decoded height-grid, 5-axis CAD Solid & volumetric voxel caches per simulation
    this._decodedMillCache = new WeakMap();
    this._decodedMill5Cache = new WeakMap();
    this._decodedMill5CadCache = new WeakMap();
    this._millObjIds = new WeakMap();
    this._nextMillObjId = 1;
    this._carveCacheKey = '';
    this._carveCacheData = null;

    // Incremental forward delta-carving state for 3-axis milling
    this._carveWorkBuf = null;
    this._carveSetupKey = '';
    this._carveMillRef = null;
    this._carveSegIdx = -1;
    this._carveAtFinal = false;
    this._lastCarveReqKey = '';
    this._partialCarveBuf = null;
    this._partialCarveDirty = null;
    this._partialCarveSynced = false;
    this._partialCarveSegIdx = -1;
    this._partialCarveFrac = 0;
    this._pendingTileDirty = { ix0: 0, iy0: 0, ix1: -1, iy1: -1, changed: false, full: true };

    // 8×8 dirty-tile chunked WebGL heightfield state + adaptive frame pacing
    this._glTileVbos = [];
    this._glTileGrid = { tilesX: 0, tilesY: 0, nx: 0, ny: 0 };
    this._glTileBaseKey = '';
    this._glUseTiles = false;
    this._tileScratch = null;
    this._tileStats = {
      totalRebuilds: 0,
      incrementalRebuilds: 0,
      totalDirtyTiles: 0,
      incrementalDirtyTiles: 0,
      lastFrameDirtyTiles: 0,
      lastFrameRebuildMs: 0,
      totalIncrementalMs: 0,
    };
    this._emaFrameMs = 16.67;
    this._lastRenderPerfMs = 0;
    this._carveFrameSkipCounter = 0;
    this._lastRenderedHeights = null;

    // WebGL state
    this.gl = null;
    this._glProg = null;
    this._glLineProg = null;
    this._glVbo = null;
    this._glEdgeVbo = null;
    this._glFixtureVbo = null;
    this._glFixtureEdgeVbo = null;
    this._glBaseVbo = null;
    this._glBaseEdgeVbo = null;
    this._glLoc = null;
    this._glLineLoc = null;
    this._glVertexCount = 0;
    this._glEdgeCount = 0;
    this._glMeshKey = '';
    this._glFixtureVertexCount = 0;
    this._glFixtureEdgeCount = 0;
    this._glFixtureKey = '';
    this._glBaseVertexCount = 0;
    this._glBaseEdgeCount = 0;
    this._glBaseKey = '';
    this._glOverlayVbo = null;
    this._glOverlayEdgeVbo = null;
    this._glOverlayVertexCount = 0;
    this._glOverlayEdgeCount = 0;
    this._glOverlayKey = '';
    this._glToolVbo = null;
    this._glToolEdgeVbo = null;
    this._glToolVertexCount = 0;
    this._glToolEdgeCount = 0;
    this._glToolKey = '';
    this._glContextListenersBound = false;
    this._activeMillEngine = null;

    this._buildDom();
    this._measure = new MeasureController(this);
    this._measure.mount(this.stageEl);
    this._initWebGL();
    this._bindEvents();
    this._startPulseLoop();
  }

  _buildDom() {
    this.hostEl.innerHTML = `
      <style data-el="viz-mobile-styles">${VIZ_MOBILE_CSS}</style>
      <div class="viz-root" data-viz-mode="${this.displayMode}" data-mobile="${this._mobileMode ? 'true' : 'false'}" data-viz-theme="${this.theme}" data-mobile-drawer="closed" data-mobile-sheet="none">
        <div class="viz-m-sheet-backdrop" data-el="viz-m-backdrop"></div>
        <div class="viz-topbar">
          <div class="viz-m-sheet-hdr">
            <div class="viz-m-sheet-handle" aria-hidden="true"></div>
            <div class="viz-m-sheet-title-row">
              <span class="viz-m-sheet-title">3D Controls &amp; Layers</span>
              <button type="button" class="viz-m-sheet-close" data-m-act="close-drawer" aria-label="Close 3D Controls &amp; Layers">&times;</button>
            </div>
          </div>
          <div class="viz-topbar-group viz-stages-group" data-el="viz-stages" style="display:none;"></div>
          <div class="viz-topbar-group" data-el="viz-setups"></div>
          <div class="viz-topbar-group">
            <div class="viz-seg viz-source-seg" data-el="sim-source" role="group" aria-label="Simulation Source" style="display:none;">
              <button type="button" class="viz-btn active" data-sim-source="plan" title="ClearNC motion-plan simulation">Plan</button>
              <button type="button" class="viz-btn" data-sim-source="gcode" title="Actual replayed Machine G-Code simulation">G-Code</button>
              <button type="button" class="viz-btn" data-sim-source="compare" title="Overlay Machine G-Code toolpaths over ClearNC Plan with equivalence check">Compare</button>
            </div>
          </div>
          <div class="viz-topbar-group" data-el="viz-cameras">
            <button type="button" class="viz-btn" data-cam="iso" title="Isometric 3D view">Iso</button>
            <button type="button" class="viz-btn" data-cam="top" title="Top-down XY view">Top</button>
            <button type="button" class="viz-btn" data-cam="front" title="Front XZ view">Front</button>
            <button type="button" class="viz-btn" data-cam="side" title="Side YZ view">Side</button>
            <button type="button" class="viz-btn" data-cam="fit" title="Reset camera">Reset</button>
            <span class="viz-cust-toggles" data-el="viz-cust-toggles" role="group" aria-label="Display layers">
              <span class="viz-cust-sep" aria-hidden="true"></span>
              <button type="button" class="viz-btn viz-cust-icon-btn active" data-cust-toggle="datums" aria-pressed="true" aria-label="Toggle datum labels" data-tip="Hide datum labels">
                <svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="8" cy="8" r="4.5"/><path d="M8 1.5v2.2M8 12.3v2.2M1.5 8h2.2M12.3 8h2.2"/><circle cx="8" cy="8" r="1" fill="currentColor" stroke="none"/></svg>
              </button>
              <button type="button" class="viz-btn viz-cust-icon-btn active" data-cust-toggle="alerts" aria-pressed="true" aria-label="Toggle collision labels" data-tip="Hide collision labels" style="display:none;">
                <svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M7.13 2.5a1 1 0 0 1 1.74 0l5.15 9a1 1 0 0 1-.87 1.5H2.85a1 1 0 0 1-.87-1.5l5.15-9z"/><path d="M8 6.2v3"/><circle cx="8" cy="11.2" r="0.65" fill="currentColor" stroke="none"/></svg>
              </button>
              <button type="button" class="viz-btn viz-cust-icon-btn active" data-cust-toggle="stock" aria-pressed="true" aria-label="Toggle raw stock outline" data-tip="Hide stock outline">
                <svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M8 1.8L13.5 4.9v6.2L8 14.2 2.5 11.1V4.9L8 1.8z" stroke-dasharray="2.4 1.6"/><path d="M8 8v6.2M8 8l5.5-3.1M8 8L2.5 4.9" opacity="0.65"/></svg>
              </button>
              <button type="button" class="viz-btn viz-cust-icon-btn active" data-cust-toggle="fixtures" aria-pressed="true" aria-label="Toggle workholding fixtures" data-tip="Hide fixtures">
                <svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M2.5 4.5h3v7h-3zM10.5 4.5h3v7h-3z"/><path d="M5.5 8h5"/><path d="M2 13h12"/></svg>
              </button>
              <button type="button" class="viz-btn viz-cust-icon-btn" data-cust-toggle="toolpaths" aria-pressed="false" aria-label="Toggle toolpath lines" data-tip="Show toolpaths">
                <svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M2.5 12.5h11l-9-4.5h9l-9-4.5h9"/><circle cx="2.5" cy="12.5" r="1.2" fill="currentColor" stroke="none"/><circle cx="13.5" cy="3.5" r="1.2" fill="currentColor" stroke="none"/></svg>
              </button>
              <button type="button" class="viz-btn viz-cust-icon-btn" data-cust-toggle="targetcad" aria-pressed="false" aria-label="Toggle STEP overlay" data-tip="Show STEP overlay" style="display:none;">
                <svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M8 2L13.5 5v6L8 14 2.5 11V5L8 2z"/><path d="M8 8v6M8 8l5.5-3M8 8L2.5 5" opacity="0.65"/></svg>
              </button>
              <button type="button" class="viz-btn viz-cust-icon-btn" data-cust-toggle="stepdiff" aria-pressed="false" aria-label="Toggle 3D STEP diff" data-tip="Show 3D STEP diff" style="display:none;">
                <svg viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.55" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M8 1.8L13.8 5 8 8.2 2.2 5 8 1.8z"/><path d="M2.2 8.2L8 11.4l5.8-3.2"/><path d="M2.2 11.3L8 14.5l5.8-3.2"/></svg>
              </button>
            </span>
          </div>
          <div class="viz-topbar-group">
            <button type="button" class="viz-btn viz-orient-btn" data-el="orient-part-btn" style="display:none;" title="Visually orient workpiece in vise and update setup axis &amp; flip">&#x21bb; Orient Part</button>
            <div class="viz-seg" data-el="mill5-view" role="group" aria-label="5-Axis Kinematics View Mode" style="display:none;">
              <button type="button" class="viz-btn active" data-m5view="machine" title="Machine Kinematics View: turntable tilts/spins under vertical spindle (Trunnion) or spins in C while head tilts in B (Head-Table)">Machine View</button>
              <button type="button" class="viz-btn" data-m5view="part" title="Part-Fixed View: keep workpiece upright while cutter orbits around part">Part View</button>
            </div>
            <div class="viz-seg" data-el="lathe-view" role="group" aria-label="Lathe View Mode" style="display:none;">
              <button type="button" class="viz-btn ${this.latheView === '2d' ? 'active' : ''}" data-lview="2d">2D Section</button>
              <button type="button" class="viz-btn ${this.latheView === '3d' ? 'active' : ''}" data-lview="3d">3D Cutaway</button>
            </div>
            <button type="button" class="viz-btn" data-toggle="toolpaths" aria-pressed="false" title="Show or hide toolpath lines to inspect the pure machined solid">Toolpaths</button>
            <button type="button" class="viz-btn" data-toggle="rapids" aria-pressed="false" title="Toggle amber rapid moves">Rapids</button>
            <div class="viz-seg viz-tp-scope-seg" data-el="tp-scope" role="group" aria-label="Toolpath Scope" style="display:none;">
              <button type="button" class="viz-btn active" data-action="tp-scope" data-scope="op" aria-pressed="true" title="Show toolpaths for the single active or focused operation">Op</button>
              <button type="button" class="viz-btn" data-action="tp-scope" data-scope="step" aria-pressed="false" title="Show all toolpaths in the active step">Step</button>
              <button type="button" class="viz-btn" data-action="tp-scope" data-scope="setup" aria-pressed="false" title="Show all toolpaths across the entire setup">Setup</button>
            </div>
            <button type="button" class="viz-btn active" data-toggle="fixtures" title="Show or hide workholding fixtures, clamps, vise jaws, chuck &amp; tailstock">Fixtures</button>
            <button type="button" class="viz-btn active" data-toggle="stock" title="Toggle raw stock wireframe">Stock</button>
            <button type="button" class="viz-btn active" data-toggle="datums" data-el="datums-toggle-btn" title="Toggle 3D/2D work-offset &amp; setup referencing overlays">Datums</button>
            <button type="button" class="viz-btn viz-measure-btn" data-toggle="measure" data-el="measure-toggle-btn" title="Interactive Measure Tool — hover for live coords, click 2 points to measure distance (Esc to clear)">Measure</button>
            <button type="button" class="viz-btn viz-compare-step-btn" data-action="compare-step" data-el="compare-step-btn" title="Upload a target .step/.stp file to auto-align and inspect 3D signed-distance diffs">Compare STEP</button>
            <input type="file" accept=".step,.stp" data-el="compare-step-input" style="display:none;" />
            <button type="button" class="viz-btn active" data-toggle="profiles" data-el="profiles-toggle-btn" style="display:none;" title="Toggle declared program profile and contour outlines">Profiles</button>
            <button type="button" class="viz-btn" data-toggle="targetcad" data-el="target-cad-btn" style="display:none;" title="Overlay the original imported STEP geometry over ClearNC's machined output (off by default)">STEP Overlay</button>
            <button type="button" class="viz-btn" data-toggle="stepdiff" data-el="step-diff-btn" style="display:none;" title="Highlight only mismatched STEP surfaces in red over ClearNC's machined solid">STEP Diff</button>
            <button type="button" class="viz-btn active" data-toggle="diagnostics" data-el="diag-toggle-btn" style="display:none;" title="Toggle 2D/3D diagnostic pins and collision-zone overlays">Issues</button>
          </div>
          <div class="viz-m-extra-opts" data-el="viz-m-extra-opts">
            <button type="button" class="viz-btn" data-m-extra="heatmap" style="display:none;">Compare Heatmap</button>
            <button type="button" class="viz-btn" data-m-extra="cnc-modals" style="display:none;">CNC Modals</button>
            <button type="button" class="viz-btn" data-m-extra="prev-step">&laquo; Prev Step</button>
            <button type="button" class="viz-btn" data-m-extra="next-step">Next Step &raquo;</button>
          </div>
        </div>

        <div class="viz-stage">
          <canvas class="viz-webgl"></canvas>
          <canvas class="viz-canvas"></canvas>

          <div class="viz-m-topbar" data-el="viz-m-topbar" aria-label="Mobile 3D quick controls">
            <div class="viz-m-topbar-group" data-el="viz-m-setups"></div>
            <div class="viz-m-topbar-group" data-el="viz-m-cams">
              <button type="button" class="viz-btn" data-m-cam="iso" title="Isometric 3D view">ISO</button>
              <button type="button" class="viz-btn" data-m-cam="top" title="Top-down XY view">Top</button>
              <button type="button" class="viz-btn" data-m-cam="fit" title="Fit / reset view">Fit</button>
            </div>
            <button type="button" class="viz-btn" data-m-act="measure" title="Toggle interactive measure tool">Measure</button>
            <button type="button" class="viz-btn viz-m-layers-btn" data-m-act="layers" aria-expanded="false" title="Open 3D Controls &amp; Layers">
              <svg width="13" height="13" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M8 2L2 5.5L8 9L14 5.5L8 2Z"/><path d="M2 8.5L8 12L14 8.5"/><path d="M2 11.5L8 15L14 11.5"/></svg>
              <span>Layers</span>
            </button>
          </div>

          <button type="button" class="viz-m-step-pill" data-el="m-step-pill" aria-expanded="false" title="Inspect step telemetry, coordinates &amp; CNC modals">
            <span class="viz-m-step-dot is-idle" data-el="m-step-dot"></span>
            <span class="viz-m-step-txt" data-el="m-step-txt">No simulation</span>
            <span class="viz-m-step-caret" aria-hidden="true">&#9662;</span>
          </button>

          <button type="button" class="viz-m-engine-chip" data-el="m-engine-chip" title="Exact 3D physical simulation readout — tap for Display &amp; Layers">
            <span class="viz-m-engine-dot" aria-hidden="true"></span>
            <span class="viz-m-engine-txt" data-el="m-engine-txt">Exact 3D &middot; loading&hellip;</span>
          </button>

          <div class="viz-hud-tl-stack">
            <div class="viz-hud viz-hud-tl" data-el="hud-tl">
              <div class="viz-hud-step" data-el="hud-step">No simulation loaded</div>
              <div class="viz-hud-sub" data-el="hud-sub">Compile a ClearNC program to preview stock &amp; toolpath</div>
              <div class="viz-hud-coords" data-el="hud-coords"></div>
              <button type="button" class="viz-hud-gcode" data-el="hud-gcode" style="display:none;" title="Click to jump to this executing NC block in G-Code output"></button>
              <div class="viz-hud-rotary" data-el="hud-rotary" style="display:none;"></div>
              <div class="viz-hud-tailstock" data-el="hud-tailstock" style="display:none;"></div>
            </div>
            <div class="viz-compare-bar" data-el="compare-bar" style="display:none;">
              <button type="button" class="viz-compare-badge" data-el="compare-badge" style="display:none;"></button>
              <button type="button" class="viz-heatmap-btn" data-el="compare-heatmap-btn" style="display:none;" title="Toggle 3D cut-surface deviation heatmap (G-Code vs Plan heightfield)">Heatmap</button>
            </div>
            <div class="viz-cnc-modals collapsed" data-el="cnc-modals" style="display:none;">
              <button type="button" class="viz-cnc-modals-hdr" data-el="cnc-modals-hdr" aria-expanded="false" title="Toggle live CNC controller modals &amp; Distance-to-Go readout">
                <span class="viz-cnc-modals-label">CNC Modals</span>
                <span class="viz-cnc-modals-summary" data-el="cnc-modals-summary"></span>
                <span class="viz-cnc-modals-caret" data-el="cnc-modals-caret">&#9656;</span>
              </button>
              <div class="viz-cnc-modals-body" data-el="cnc-modals-body"></div>
            </div>
          </div>

          <button type="button" class="viz-crash-pill" data-el="crash-pill" style="display:none;"></button>
          <button type="button" class="viz-gouge-pill" data-el="gouge-pill" style="display:none;"></button>
          <div class="viz-diag-tooltip" data-el="diag-tooltip" style="display:none;"></div>

          <div class="viz-step-match-wrap" data-el="step-match-wrap" style="display:none;">
            <button type="button" class="viz-step-match-pill" data-el="step-match-pill" title="Click to inspect STEP vs. Machined match breakdown"></button>
            <div class="viz-step-match-card" data-el="step-match-card" style="display:none;"></div>
          </div>
          <div class="viz-udiff-panel" data-el="udiff-panel" style="display:none;"></div>
          <div class="viz-prov-pill" data-el="prov-pill" style="display:none;"></div>

          <div class="viz-handoff-card collapsed" data-el="handoff-card" style="display:none;">
            <div class="viz-handoff-hdr" data-el="handoff-hdr" role="button" tabindex="0" aria-expanded="false">
              <span class="viz-handoff-title-wrap" data-el="handoff-title">DATUM PICKUP</span>
              <span class="viz-handoff-hdr-right">
                <button type="button" class="viz-ref-reset-pill" data-ref-reset="1" style="display:none;" title="Show all referencing axes">All</button>
                <span data-el="handoff-caret">&#9656;</span>
              </span>
            </div>
            <div class="viz-handoff-body" data-el="handoff-body"></div>
          </div>

          <div class="viz-cp-panel" data-el="cp-panel" style="display:none;">
            <div class="viz-cp-hdr">
              <span class="viz-cp-badge" data-el="cp-badge">M00 · CHECKPOINT</span>
              <button type="button" class="viz-cp-dismiss" data-el="cp-dismiss" title="Hide panel">✕</button>
            </div>
            <div class="viz-cp-title" data-el="cp-title"></div>
            <ul class="viz-cp-list" data-el="cp-list"></ul>
            <div class="viz-cp-footer">
              <span class="viz-hud-sub" data-el="cp-status">Operator action required</span>
              <button type="button" class="viz-cp-confirm-btn" data-el="cp-confirm">&#10003; Confirm &amp; Resume Play</button>
            </div>
          </div>

          <div class="viz-profile-legend" data-el="profile-legend" style="display:none;"></div>

          <div class="viz-hud viz-hud-bl" data-el="hud-legend">
            <span class="viz-leg" data-leg="cut"><i style="background:#22c55e"></i>Cut</span>
            <span class="viz-leg" data-leg="cmp-plan" style="display:none;"><i style="background:rgba(134, 239, 172, 0.65)"></i>Plan</span>
            <span class="viz-leg" data-leg="cmp-gcode" style="display:none;"><i style="background:#06b6d4"></i>G-Code</span>
            <span class="viz-leg" data-leg="cmp-div" style="display:none;"><i style="background:#f97316"></i>Divergence</span>
            <span class="viz-leg" data-leg="cmp-hm-intol" style="display:none;"><i style="background:#22c55e"></i>In-Tol (&le;0.05mm)</span>
            <span class="viz-leg" data-leg="cmp-hm-excess" style="display:none;"><i style="background:linear-gradient(90deg,#facc15,#ef4444)"></i>Excess (+&Delta;Z)</span>
            <span class="viz-leg" data-leg="cmp-hm-overcut" style="display:none;"><i style="background:linear-gradient(90deg,#22d3ee,#2563eb)"></i>Overcut (-&Delta;Z)</span>
            <span class="viz-leg" data-leg="rapid"><i style="background:#f59e0b"></i>Rapid</span>
            <span class="viz-leg" data-leg="cycle"><i style="background:#38bdf8"></i>Cycle</span>
            <span class="viz-leg" data-leg="probe"><i style="background:#e879f9"></i>Probe</span>
            <span class="viz-leg" data-leg="rtcp" style="display:none;"><i style="background:#a78bfa"></i>5X RTCP</span>
            <span class="viz-leg" data-leg="fixture"><i style="background:#fb923c"></i>Clamp/Jaw</span>
            <span class="viz-leg" data-leg="under-support" style="display:none;"><i style="background:#64748b"></i>Riser/Support</span>
            <span class="viz-leg" data-leg="crash" style="display:none;"><i style="background:#ef4444"></i>Crash</span>
            <span class="viz-leg" data-leg="gouge" style="display:none;"><i style="background:#ec4899"></i>Gouge</span>
            <span class="viz-leg" data-leg="targetcad" style="display:none;"><i style="background:#22d3ee"></i>STEP Overlay</span>
            <span class="viz-leg" data-leg="stepdiff-ok" style="display:none;"><i style="background:#29cc7a"></i>In-Tol</span>
            <span class="viz-leg" data-leg="stepdiff-uncut" style="display:none;"><i style="background:#38bdf8"></i>Excess Stock</span>
            <span class="viz-leg" data-leg="stepdiff-over" style="display:none;"><i style="background:#f52438"></i>Gouge</span>
          </div>

          <div class="viz-hud viz-hud-br" data-el="hud-hint">Exact 3D &middot; loading&hellip; &middot; Drag orbit &middot; Shift+Drag pan &middot; Scroll zoom</div>

          <div class="viz-m-legend-bar" data-el="m-legend-bar" aria-label="Pinned color legend"></div>

          <div class="viz-m-thumb-cluster" data-el="m-thumb-cluster" aria-label="3D quick actions">
            <button type="button" class="viz-m-thumb-pill icon-only" data-m-act="measure-pill" aria-pressed="false" title="Toggle 2-Point Measure">&#x1F4CF;</button>
            <button type="button" class="viz-m-thumb-pill" data-m-act="layers-pill" aria-expanded="false" title="Display, Layers, Camera &amp; Legends">
              <span>Layers</span>
              <span class="viz-m-pill-dot" aria-hidden="true"></span>
            </button>
            <button type="button" class="viz-m-thumb-pill" data-m-act="job-pill" title="Job, Multi-Stage &amp; Recovery">
              <span>Job</span>
              <span class="viz-m-pill-badge" data-el="m-job-badge"></span>
            </button>
          </div>
        </div>

        <div class="viz-controls">
          <div class="viz-ctrl-row">
            <button type="button" class="viz-btn viz-play-btn" data-action="play" title="Play / Pause simulation">&#9654; Play</button>
            <button type="button" class="viz-btn" data-action="prev-step" title="Previous step">&laquo;<span class="viz-step-lbl"> Step</span></button>
            <button type="button" class="viz-btn viz-move-step-btn" data-action="prev-move" title="Previous move (−1) · Left arrow">&lsaquo;</button>
            <button type="button" class="viz-btn viz-move-step-btn" data-action="next-move" title="Next move (+1) · Right arrow">&rsaquo;</button>
            <button type="button" class="viz-btn" data-action="next-step" title="Next step"><span class="viz-step-lbl">Step </span>&raquo;</button>
            <button type="button" class="viz-btn" data-action="jump-end" title="Jump to finished part (end)">End &#9197;</button>
            <button type="button" class="viz-btn viz-step-zoom-btn" data-toggle="step-zoom" aria-pressed="false" title="Zoom timeline scrubber to the active step's move range">Step Zoom</button>
            <button type="button" class="viz-btn viz-step-zoom-btn" data-toggle="follow-cursor" aria-pressed="false" title="Automatically jump timeline to an operation's end move when moving cursor in code">Follow Cursor</button>
            <button type="button" class="viz-btn viz-autopause-btn" data-toggle="autopause" aria-pressed="false" title="Automatically pause playback at operator checkpoints">Auto-Pause</button>
            <select class="viz-select" data-el="speed" title="Playback speed">
              <option value="0.5">0.5x</option>
              <option value="1" selected>1x</option>
              <option value="2">2x</option>
              <option value="4">4x</option>
            </select>
            <button type="button" class="viz-btn viz-m-speed-pill" data-el="m-speed-pill" title="Tap to cycle playback speed">1x</button>
            <div class="viz-scrubber-wrap">
              <input type="range" class="viz-scrubber" data-el="scrubber" min="0" max="100" step="1" value="100" aria-label="Toolpath playback position" />
              <div class="viz-scrubber-marks" data-el="scrubber-marks"></div>
            </div>
            <span class="viz-move-counter" data-el="move-counter" title="Click to jump to an exact move number">0 / 0</span>
          </div>
        </div>

        <!-- Mobile Sheet A: Live Non-Blurred Display, Layers, Camera & Legends -->
        <section class="viz-m-sheet viz-m-sheet-a" data-el="m-sheet-a" aria-label="Display, Layers &amp; Camera">
          <div class="viz-m-sheet-hdr" data-m-sheet-drag="sheetA">
            <div class="viz-m-sheet-handle" aria-hidden="true"></div>
            <div class="viz-m-sheet-title-row">
              <span class="viz-m-sheet-title">Display, Layers &amp; Camera</span>
              <button type="button" class="viz-m-sheet-close" data-m-act="close-sheet" aria-label="Close Display &amp; Layers">&times;</button>
            </div>
          </div>
          <div class="viz-m-sheet-body">
            <div class="viz-m-sec" data-m-sec="camera">
              <div class="viz-m-sec-label">Camera Presets</div>
              <div class="viz-m-cam-row" data-el="m-a-cams">
                <button type="button" class="viz-m-seg-btn active" data-m-a-cam="iso">Iso</button>
                <button type="button" class="viz-m-seg-btn" data-m-a-cam="top">Top</button>
                <button type="button" class="viz-m-seg-btn" data-m-a-cam="front">Front</button>
                <button type="button" class="viz-m-seg-btn" data-m-a-cam="side">Side</button>
                <button type="button" class="viz-m-seg-btn" data-m-a-cam="fit">Fit</button>
              </div>
              <button type="button" class="viz-m-orient-btn" data-el="m-a-orient" style="display:none;">&#x21bb; Orient Part in Vise</button>
            </div>

            <div class="viz-m-sec" data-el="m-a-setup-sec" hidden>
              <div class="viz-m-sec-label">Setup &amp; Compare</div>
              <div class="viz-m-setup-row" data-el="m-a-setups"></div>
              <div class="viz-m-seg-row cols-3" data-el="m-a-source" style="display:none;">
                <button type="button" class="viz-m-seg-btn active" data-m-a-src="plan">Plan</button>
                <button type="button" class="viz-m-seg-btn" data-m-a-src="gcode">G-Code</button>
                <button type="button" class="viz-m-seg-btn" data-m-a-src="compare">Compare</button>
              </div>
              <button type="button" class="viz-m-layer-pill" data-el="m-a-heatmap" style="display:none;margin-top:7px;width:100%;">
                <span>Compare Surface Heatmap</span>
                <span class="viz-m-dot-ind" aria-hidden="true"></span>
              </button>
            </div>

            <div class="viz-m-sec" data-el="m-a-engine-sec" hidden>
              <div class="viz-m-sec-label">Viewport Mode</div>
              <div class="viz-m-seg-row" data-el="m-a-mill5-view" style="display:none;">
                <button type="button" class="viz-m-seg-btn compact active" data-m-a-m5view="machine">Machine View</button>
                <button type="button" class="viz-m-seg-btn compact" data-m-a-m5view="part">Part View</button>
              </div>
              <div class="viz-m-seg-row" data-el="m-a-lathe-view" style="display:none;">
                <button type="button" class="viz-m-seg-btn ${this.latheView === '2d' ? 'active' : ''}" data-m-a-lview="2d"><span>2D Profile</span><small>Section</small></button>
                <button type="button" class="viz-m-seg-btn ${this.latheView === '3d' ? 'active' : ''}" data-m-a-lview="3d"><span>3D Lathe</span><small>Cutaway</small></button>
              </div>
            </div>

            <div class="viz-m-sec">
              <div class="viz-m-sec-label">Visibility Layers (Live 3D)</div>
              <div class="viz-m-toggle-grid" data-el="m-a-layers">
                <button type="button" class="viz-m-layer-pill" data-m-a-toggle="toolpaths" aria-pressed="false"><span>Toolpaths</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill" data-m-a-toggle="rapids" aria-pressed="false"><span>Rapids</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill on" data-m-a-toggle="fixtures"><span>Fixtures</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill on" data-m-a-toggle="stock"><span>Raw Stock</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill" data-m-a-toggle="datums"><span>Datum Labels</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill" data-m-a-toggle="pin-legend"><span>Pin Legend</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill" data-m-a-toggle="autopause"><span>Auto-Pause</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill on" data-m-a-toggle="profiles" style="display:none;"><span>Profiles</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill" data-m-a-toggle="targetcad" style="display:none;"><span>STEP Overlay</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill" data-m-a-toggle="stepdiff" style="display:none;"><span>STEP Diff</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
                <button type="button" class="viz-m-layer-pill on" data-m-a-toggle="diagnostics" style="display:none;"><span>Issues</span><span class="viz-m-dot-ind" aria-hidden="true"></span></button>
              </div>
              <div class="viz-m-seg-row cols-3" data-el="m-a-tp-scope" role="group" aria-label="Toolpath Scope" style="display:none;margin-top:7px;">
                <button type="button" class="viz-m-seg-btn compact active" data-action="tp-scope" data-scope="op" aria-pressed="true">Op</button>
                <button type="button" class="viz-m-seg-btn compact" data-action="tp-scope" data-scope="step" aria-pressed="false">Step</button>
                <button type="button" class="viz-m-seg-btn compact" data-action="tp-scope" data-scope="setup" aria-pressed="false">Setup</button>
              </div>
            </div>

            <div class="viz-m-sec">
              <div class="viz-m-sec-label">Color &amp; Profile Legend</div>
              <div class="viz-m-legend-box" data-el="m-a-legend"></div>
              <div class="viz-m-prof-list" data-el="m-a-profiles"></div>
            </div>
          </div>
        </section>

        <!-- Mobile Sheet C: Step Telemetry, Modals & Trace Inspector -->
        <section class="viz-m-sheet viz-m-sheet-c" data-el="m-sheet-c" aria-label="Step Telemetry &amp; Modals">
          <div class="viz-m-sheet-hdr" data-m-sheet-drag="sheetC">
            <div class="viz-m-sheet-handle" aria-hidden="true"></div>
            <div class="viz-m-sheet-title-row">
              <span class="viz-m-sheet-title">Step Telemetry &amp; Modals</span>
              <button type="button" class="viz-m-sheet-close" data-m-act="close-sheet" aria-label="Close Step Telemetry">&times;</button>
            </div>
          </div>
          <div class="viz-m-sheet-body" data-el="m-c-body">
            <div class="viz-mc-step-nav">
              <button type="button" class="viz-mc-step-btn" data-m-c-act="prev-step">&laquo; Prev</button>
              <div class="viz-mc-step-meta">
                <div class="viz-mc-step-title" data-el="m-c-step-title">No simulation loaded</div>
                <div class="viz-mc-step-sub" data-el="m-c-step-sub">Compile a ClearNC program to inspect steps</div>
              </div>
              <button type="button" class="viz-mc-step-btn" data-m-c-act="next-step">Next &raquo;</button>
            </div>

            <div class="viz-mc-coords-grid" data-el="m-c-coords"></div>
            <div class="viz-mc-rotary-row" data-el="m-c-rotary" style="display:none;"></div>

            <button type="button" class="viz-mc-nc-card" data-el="m-c-nc-card" style="display:none;">
              <div class="viz-mc-nc-meta">
                <div class="viz-mc-nc-lbl" data-el="m-c-nc-lbl">Executing NC Block</div>
                <div class="viz-mc-nc-code" data-el="m-c-nc-code"></div>
              </div>
              <span class="viz-mc-nc-jump" data-el="m-c-nc-jump">Jump &rarr;</span>
            </button>

            <div class="viz-m-sec" data-el="m-c-modals-sec" hidden>
              <div class="viz-m-sec-label">Active CNC Modals &amp; DTG</div>
              <div class="viz-mc-modals-chips" data-el="m-c-modals-chips"></div>
              <div class="viz-mc-dtg-row" data-el="m-c-dtg" style="display:none;"></div>
            </div>

            <div class="viz-m-sec" data-el="m-c-handoff-sec" hidden>
              <div class="viz-m-sec-label">Setup Datum Handoff</div>
              <div class="viz-mc-info-card" data-el="m-c-handoff"></div>
            </div>

            <div class="viz-m-sec" data-el="m-c-compare-sec" hidden>
              <div class="viz-m-sec-label">Compare &amp; STEP Match</div>
              <div class="viz-mc-info-card" data-el="m-c-compare"></div>
            </div>
          </div>
        </section>
      </div>
    `;

    const q = (s) => this.hostEl.querySelector(s);
    this.rootEl = q('.viz-root');
    this.mBackdropEl = q('[data-el="viz-m-backdrop"]');
    this.mTopbarEl = q('[data-el="viz-m-topbar"]');
    this.mSetupsEl = q('[data-el="viz-m-setups"]');
    this.mCamsEl = q('[data-el="viz-m-cams"]');
    this.mMeasureBtnEl = q('[data-m-act="measure"]');
    this.mLayersBtnEl = q('[data-m-act="layers"]');
    this.mCloseDrawerBtnEl = q('[data-m-act="close-drawer"]');
    this.mExtraHeatmapBtnEl = q('[data-m-extra="heatmap"]');
    this.mExtraModalsBtnEl = q('[data-m-extra="cnc-modals"]');
    this.mSpeedPillEl = q('[data-el="m-speed-pill"]');
    this.mStepPillEl = q('[data-el="m-step-pill"]');
    this.mStepDotEl = q('[data-el="m-step-dot"]');
    this.mStepTxtEl = q('[data-el="m-step-txt"]');
    this.mEngineChipEl = q('[data-el="m-engine-chip"]');
    this.mEngineTxtEl = q('[data-el="m-engine-txt"]');
    this.mLegendBarEl = q('[data-el="m-legend-bar"]');
    this.mMeasurePillEl = q('[data-m-act="measure-pill"]');
    this.mLayersPillEl = q('[data-m-act="layers-pill"]');
    this.mJobPillEl = q('[data-m-act="job-pill"]');
    this.mJobBadgeEl = q('[data-el="m-job-badge"]');
    this.mSheetAEl = q('[data-el="m-sheet-a"]');
    this.mSheetCEl = q('[data-el="m-sheet-c"]');
    this.mACamsEl = q('[data-el="m-a-cams"]');
    this.mAOrientBtnEl = q('[data-el="m-a-orient"]');
    this.mASetupSecEl = q('[data-el="m-a-setup-sec"]');
    this.mASetupsEl = q('[data-el="m-a-setups"]');
    this.mASourceEl = q('[data-el="m-a-source"]');
    this.mAHeatmapBtnEl = q('[data-el="m-a-heatmap"]');
    this.mAEngineSecEl = q('[data-el="m-a-engine-sec"]');
    this.mAMill5ViewEl = q('[data-el="m-a-mill5-view"]');
    this.mALatheViewEl = q('[data-el="m-a-lathe-view"]');
    this.mALayersEl = q('[data-el="m-a-layers"]');
    this.mATpScopeEl = q('[data-el="m-a-tp-scope"]');
    this.mALegendEl = q('[data-el="m-a-legend"]');
    this.mAProfilesEl = q('[data-el="m-a-profiles"]');
    this.mCStepTitleEl = q('[data-el="m-c-step-title"]');
    this.mCStepSubEl = q('[data-el="m-c-step-sub"]');
    this.mCCoordsEl = q('[data-el="m-c-coords"]');
    this.mCRotaryEl = q('[data-el="m-c-rotary"]');
    this.mCNcCardEl = q('[data-el="m-c-nc-card"]');
    this.mCNcLblEl = q('[data-el="m-c-nc-lbl"]');
    this.mCNcCodeEl = q('[data-el="m-c-nc-code"]');
    this.mCNcJumpEl = q('[data-el="m-c-nc-jump"]');
    this.mCModalsSecEl = q('[data-el="m-c-modals-sec"]');
    this.mCModalsChipsEl = q('[data-el="m-c-modals-chips"]');
    this.mCDtgEl = q('[data-el="m-c-dtg"]');
    this.mCHandoffSecEl = q('[data-el="m-c-handoff-sec"]');
    this.mCHandoffEl = q('[data-el="m-c-handoff"]');
    this.mCCompareSecEl = q('[data-el="m-c-compare-sec"]');
    this.mCCompareEl = q('[data-el="m-c-compare"]');
    this._activeSheetCNcMeta = null;
    this.stagesEl = q('[data-el="viz-stages"]');
    this.setupsEl = q('[data-el="viz-setups"]');
    this.simSourceEl = q('[data-el="sim-source"]');
    this.camerasEl = q('[data-el="viz-cameras"]');
    this.orientPartBtnEl = q('[data-el="orient-part-btn"]');
    this.mill5ViewEl = q('[data-el="mill5-view"]');
    this.latheViewEl = q('[data-el="lathe-view"]');
    this.toolpathsToggleBtnEl = q('[data-toggle="toolpaths"]');
    this.rapidsToggleBtnEl = q('[data-toggle="rapids"]');
    this.tpScopeEl = q('[data-el="tp-scope"]');
    this.stageEl = q('.viz-stage');
    this.glCanvas = q('.viz-webgl');
    this.canvas = q('.viz-canvas');
    if (this.stageEl) this.stageEl.style.touchAction = 'none';
    if (this.canvas) this.canvas.style.touchAction = 'none';
    this.ctx = this.canvas.getContext('2d');
    this.hudStepEl = q('[data-el="hud-step"]');
    this.hudSubEl = q('[data-el="hud-sub"]');
    this.hudCoordsEl = q('[data-el="hud-coords"]');
    this.hudGcodeEl = q('[data-el="hud-gcode"]');
    this.compareBarEl = q('[data-el="compare-bar"]');
    this.compareBadgeEl = q('[data-el="compare-badge"]');
    this.compareHeatmapBtnEl = q('[data-el="compare-heatmap-btn"]');
    this.cncModalsEl = q('[data-el="cnc-modals"]');
    this.cncModalsHdrEl = q('[data-el="cnc-modals-hdr"]');
    this.cncModalsSummaryEl = q('[data-el="cnc-modals-summary"]');
    this.cncModalsCaretEl = q('[data-el="cnc-modals-caret"]');
    this.cncModalsBodyEl = q('[data-el="cnc-modals-body"]');
    this.hudRotaryEl = q('[data-el="hud-rotary"]');
    this.hudTailstockEl = q('[data-el="hud-tailstock"]');
    this.hudLegendEl = q('[data-el="hud-legend"]');
    this.hudHintEl = q('[data-el="hud-hint"]');
    this.crashPillEl = q('[data-el="crash-pill"]');
    this.gougePillEl = q('[data-el="gouge-pill"]');
    this.diagToggleBtnEl = q('[data-el="diag-toggle-btn"]');
    this.datumsToggleBtnEl = q('[data-el="datums-toggle-btn"]');
    this.profilesToggleBtnEl = q('[data-el="profiles-toggle-btn"]');
    this.profileLegendEl = q('[data-el="profile-legend"]');
    this.diagTooltipEl = q('[data-el="diag-tooltip"]');
    this.handoffCardEl = q('[data-el="handoff-card"]');
    this.handoffHdrEl = q('[data-el="handoff-hdr"]');
    this.handoffTitleEl = q('[data-el="handoff-title"]');
    this.handoffCaretEl = q('[data-el="handoff-caret"]');
    this.handoffResetBtnEl = q('[data-ref-reset="1"]');
    this.handoffBodyEl = q('[data-el="handoff-body"]');
    this.cpPanelEl = q('[data-el="cp-panel"]');
    this.cpBadgeEl = q('[data-el="cp-badge"]');
    this.cpTitleEl = q('[data-el="cp-title"]');
    this.cpListEl = q('[data-el="cp-list"]');
    this.cpStatusEl = q('[data-el="cp-status"]');
    this.cpConfirmBtnEl = q('[data-el="cp-confirm"]');
    this.cpDismissBtnEl = q('[data-el="cp-dismiss"]');
    this.playBtnEl = q('[data-action="play"]');
    this.speedEl = q('[data-el="speed"]');
    this.scrubberEl = q('[data-el="scrubber"]');
    this.scrubberMarksEl = q('[data-el="scrubber-marks"]');
    this.moveCounterEl = q('[data-el="move-counter"]');
    this.stepZoomBtnEl = q('[data-toggle="step-zoom"]');
    this.followCursorBtnEl = q('[data-toggle="follow-cursor"]');
    this.compareStepBtnEl = q('[data-el="compare-step-btn"]');
    this.compareStepInputEl = q('[data-el="compare-step-input"]');
    this.uDiffPanelEl = q('[data-el="udiff-panel"]');
    this.provPillEl = q('[data-el="prov-pill"]');

    this._syncPlayBtnLabel();
    this._syncSpeedPill();
    this._resizeObserver = new ResizeObserver(() => this.resize());
    this._resizeObserver.observe(this.stageEl);
  }

  _initWebGL() {
    if (this._destroyed) return;
    if (this.glCanvas && !this._glContextListenersBound) {
      this._glContextListenersBound = true;
      this._onGlContextLost = (e) => {
        if (this._disposingGl || this._destroyed) return;
        e.preventDefault();
        this.gl = null;
        this._glProg = null;
        this._glLineProg = null;
        this._glTileVbos = [];
        this._glTileGrid = { tilesX: 0, tilesY: 0, nx: 0, ny: 0 };
        this._glTileBaseKey = '';
        this._glUseTiles = false;
        this._pendingTileDirty.full = true;
        this._pendingTileDirty.changed = true;
        this._glMeshKey = '';
        this._glFixtureKey = '';
        this._glBaseKey = '';
        this._glOverlayKey = '';
        this._glToolKey = '';
        this._activeMillEngine = null;
        this._updateChrome();
        this.render();
      };
      this._onGlContextRestored = () => {
        if (this._disposingGl || this._destroyed) return;
        this._initWebGL();
        this._glTileBaseKey = '';
        this._glUseTiles = false;
        this._pendingTileDirty.full = true;
        this._pendingTileDirty.changed = true;
        this._glMeshKey = '';
        this._glFixtureKey = '';
        this._glBaseKey = '';
        this._glOverlayKey = '';
        this._glToolKey = '';
        this._activeMillEngine = null;
        this._updateChrome();
        this.render();
      };
      this.glCanvas.addEventListener('webglcontextlost', this._onGlContextLost);
      this.glCanvas.addEventListener('webglcontextrestored', this._onGlContextRestored);
    }
    try {
      const attrs = { antialias: true, alpha: true, depth: true, preserveDrawingBuffer: true };
      const gl =
        this.glCanvas.getContext('webgl', attrs) ||
        this.glCanvas.getContext('experimental-webgl', attrs);
      if (!gl || (typeof gl.isContextLost === 'function' && gl.isContextLost())) {
        this.gl = null;
        return;
      }

      const compileShader = (type, src) => {
        const sh = gl.createShader(type);
        gl.shaderSource(sh, src);
        gl.compileShader(sh);
        if (!gl.getShaderParameter(sh, gl.COMPILE_STATUS)) {
          gl.deleteShader(sh);
          return null;
        }
        return sh;
      };

      const vs = compileShader(gl.VERTEX_SHADER, VERT_SRC);
      const fs = compileShader(gl.FRAGMENT_SHADER, FRAG_SRC);
      if (!vs || !fs) return;

      const prog = gl.createProgram();
      gl.attachShader(prog, vs);
      gl.attachShader(prog, fs);
      gl.linkProgram(prog);
      if (!gl.getProgramParameter(prog, gl.LINK_STATUS)) {
        gl.deleteProgram(prog);
        return;
      }

      const lvs = compileShader(gl.VERTEX_SHADER, LINE_VERT_SRC);
      const lfs = compileShader(gl.FRAGMENT_SHADER, LINE_FRAG_SRC);
      let lineProg = null;
      if (lvs && lfs) {
        lineProg = gl.createProgram();
        gl.attachShader(lineProg, lvs);
        gl.attachShader(lineProg, lfs);
        gl.linkProgram(lineProg);
        if (!gl.getProgramParameter(lineProg, gl.LINK_STATUS)) {
          gl.deleteProgram(lineProg);
          lineProg = null;
        }
      }

      this.gl = gl;
      this._glProg = prog;
      this._glLineProg = lineProg;
      this._glVbo = gl.createBuffer();
      this._glEdgeVbo = gl.createBuffer();
      this._glFixtureVbo = gl.createBuffer();
      this._glFixtureEdgeVbo = gl.createBuffer();
      this._glBaseVbo = gl.createBuffer();
      this._glBaseEdgeVbo = gl.createBuffer();
      this._glOverlayVbo = gl.createBuffer();
      this._glOverlayEdgeVbo = gl.createBuffer();
      this._glToolVbo = gl.createBuffer();
      this._glToolEdgeVbo = gl.createBuffer();
      this._glLoc = {
        aPos: gl.getAttribLocation(prog, 'aPos'),
        aNorm: gl.getAttribLocation(prog, 'aNorm'),
        aColor: gl.getAttribLocation(prog, 'aColor'),
        uCenter: gl.getUniformLocation(prog, 'uCenter'),
        uYaw: gl.getUniformLocation(prog, 'uYaw'),
        uPitch: gl.getUniformLocation(prog, 'uPitch'),
        uViewport: gl.getUniformLocation(prog, 'uViewport'),
        uScaleSpan: gl.getUniformLocation(prog, 'uScaleSpan'),
        uPartRot: gl.getUniformLocation(prog, 'uPartRot'),
        uPartPivot: gl.getUniformLocation(prog, 'uPartPivot'),
        uAlpha: gl.getUniformLocation(prog, 'uAlpha'),
      };
      if (lineProg) {
        this._glLineLoc = {
          aPos: gl.getAttribLocation(lineProg, 'aPos'),
          aColor: gl.getAttribLocation(lineProg, 'aColor'),
          uCenter: gl.getUniformLocation(lineProg, 'uCenter'),
          uYaw: gl.getUniformLocation(lineProg, 'uYaw'),
          uPitch: gl.getUniformLocation(lineProg, 'uPitch'),
          uViewport: gl.getUniformLocation(lineProg, 'uViewport'),
          uScaleSpan: gl.getUniformLocation(lineProg, 'uScaleSpan'),
          uPartRot: gl.getUniformLocation(lineProg, 'uPartRot'),
          uPartPivot: gl.getUniformLocation(lineProg, 'uPartPivot'),
        };
      }
    } catch (_e) {
      this.gl = null;
    }
  }

  _disposeGlTileVbos() {
    const gl = this.gl;
    if (gl && !(typeof gl.isContextLost === 'function' && gl.isContextLost())) {
      for (let i = 0; i < this._glTileVbos.length; i++) {
        if (this._glTileVbos[i]?.vbo) {
          try {
            gl.deleteBuffer(this._glTileVbos[i].vbo);
          } catch (_e) { /* ignore */ }
        }
      }
    }
    this._glTileVbos = [];
    this._glTileGrid = { tilesX: 0, tilesY: 0, nx: 0, ny: 0 };
    this._glTileBaseKey = '';
    this._glUseTiles = false;
  }

  _resetMillCarveState() {
    this._carveCacheKey = '';
    this._carveCacheData = null;
    this._carveSetupKey = '';
    this._carveMillRef = null;
    this._carveSegIdx = -1;
    this._carveAtFinal = false;
    this._lastCarveReqKey = '';
    this._partialCarveDirty = null;
    this._partialCarveSynced = false;
    this._partialCarveSegIdx = -1;
    this._partialCarveFrac = 0;
    this._lastRenderedHeights = null;
    this._glTileBaseKey = '';
    this._pendingTileDirty.ix0 = 0;
    this._pendingTileDirty.iy0 = 0;
    this._pendingTileDirty.ix1 = -1;
    this._pendingTileDirty.iy1 = -1;
    this._pendingTileDirty.changed = true;
    this._pendingTileDirty.full = true;
  }

  _getMillObjId(M) {
    if (!M || typeof M !== 'object') return 0;
    let id = this._millObjIds.get(M);
    if (!id) {
      id = this._nextMillObjId++;
      this._millObjIds.set(M, id);
    }
    return id;
  }

  /**
   * Switch display mode between `'customer'` / `'minimal'` and `'full'`.
   */
  setDisplayMode(mode) {
    if (this._destroyed) return;
    this.displayMode = normalizeDisplayModeOption({ mode });
    this.customerMode = this.displayMode === 'customer';
    if (this.rootEl) {
      this.rootEl.dataset.vizMode = this.displayMode;
    }
    if (this.customerMode) {
      this.autoPause = false;
      this.showDiagnostics = false;
      this.showFixtures = true;
      if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';
      if (this.crashPillEl) this.crashPillEl.style.display = 'none';
      if (this.gougePillEl) this.gougePillEl.style.display = 'none';
    }
    this._updateChrome();
    this.render();
  }

  /**
   * Programmatically switch lathe viewport between `'2d'` (`'2d_section'`) and `'3d'` (`'3d_cutaway'`).
   */
  setLatheView(view) {
    if (this._destroyed) return;
    const next = normalizeLatheViewOption(view);
    if (next === this.latheView) return;
    this.latheView = next;
    this._glMeshKey = '';
    this.latheViewEl?.querySelectorAll('[data-lview]').forEach((b) => {
      b.classList.toggle('active', b.dataset.lview === this.latheView);
    });
    this.mALatheViewEl?.querySelectorAll('[data-m-a-lview]').forEach((b) => {
      b.classList.toggle('active', b.dataset.mALview === this.latheView);
    });
    if (next === '3d') {
      this.yaw = -0.62;
      this.pitch = 0.42;
      this.millZoom = 1.0;
      this.millPanX = 0;
      this.millPanY = 0;
    }
    this._updateChrome();
    this.render();
  }

  /**
   * Cleanly tear down the visualizer: stop rAF loop, disconnect observers, remove all
   * global/canvas event listeners, release WebGL buffers/programs/context, and clear DOM.
   */
  destroy({ keepDom = false } = {}) {
    if (this._destroyed) return;
    this._destroyed = true;
    this.playing = false;
    this.clearExactSession({ free: true });

    if (this._rafId) {
      cancelAnimationFrame(this._rafId);
      this._rafId = null;
    }
    if (this._resizeObserver) {
      try {
        this._resizeObserver.disconnect();
      } catch (_e) { /* ignore */ }
      this._resizeObserver = null;
    }
    if (this._measure) {
      try {
        this._measure.destroy();
      } catch (_e) { /* ignore */ }
      this._measure = null;
    }

    if (typeof window !== 'undefined') {
      if (this._onWindowMouseMove) {
        window.removeEventListener('mousemove', this._onWindowMouseMove);
        this._onWindowMouseMove = null;
      }
      if (this._onWindowMouseUp) {
        window.removeEventListener('mouseup', this._onWindowMouseUp);
        this._onWindowMouseUp = null;
      }
      if (this._onWindowKeyDown) {
        window.removeEventListener('keydown', this._onWindowKeyDown);
        this._onWindowKeyDown = null;
      }
      if (this._onJobBadgeUpdate) {
        window.removeEventListener('clearnc-job-badge-update', this._onJobBadgeUpdate);
        this._onJobBadgeUpdate = null;
      }
      if (this._onCloseVizSheets) {
        window.removeEventListener('clearnc-close-viz-sheets', this._onCloseVizSheets);
        this._onCloseVizSheets = null;
      }
    }

    if (this.glCanvas && this._glContextListenersBound) {
      if (this._onGlContextLost) {
        this.glCanvas.removeEventListener('webglcontextlost', this._onGlContextLost);
        this._onGlContextLost = null;
      }
      if (this._onGlContextRestored) {
        this.glCanvas.removeEventListener('webglcontextrestored', this._onGlContextRestored);
        this._onGlContextRestored = null;
      }
      this._glContextListenersBound = false;
    }

    this._disposingGl = true;
    this._disposeGlTileVbos();
    const gl = this.gl;
    if (gl && !(typeof gl.isContextLost === 'function' && gl.isContextLost())) {
      const bufs = [
        this._glVbo,
        this._glEdgeVbo,
        this._glFixtureVbo,
        this._glFixtureEdgeVbo,
        this._glBaseVbo,
        this._glBaseEdgeVbo,
        this._glOverlayVbo,
        this._glOverlayEdgeVbo,
        this._glToolVbo,
        this._glToolEdgeVbo,
      ];
      for (const b of bufs) {
        if (b) {
          try {
            gl.deleteBuffer(b);
          } catch (_e) { /* ignore */ }
        }
      }
      for (const prog of [this._glProg, this._glLineProg]) {
        if (prog) {
          try {
            const shaders = gl.getAttachedShaders?.(prog) || [];
            for (const sh of shaders) {
              try { gl.detachShader(prog, sh); } catch (_e) { /* ignore */ }
              try { gl.deleteShader(sh); } catch (_e) { /* ignore */ }
            }
            gl.deleteProgram(prog);
          } catch (_e) { /* ignore */ }
        }
      }
      try {
        const loseExt = gl.getExtension('WEBGL_lose_context');
        if (loseExt && typeof loseExt.loseContext === 'function') {
          loseExt.loseContext();
        }
      } catch (_e) { /* ignore */ }
    }
    this.gl = null;
    this._glProg = null;
    this._glLineProg = null;
    this._glVbo = null;
    this._glEdgeVbo = null;
    this._glFixtureVbo = null;
    this._glFixtureEdgeVbo = null;
    this._glBaseVbo = null;
    this._glBaseEdgeVbo = null;
    this._glOverlayVbo = null;
    this._glOverlayEdgeVbo = null;
    this._glToolVbo = null;
    this._glToolEdgeVbo = null;
    this._resetMillCarveState();
    this.simulation = null;
    this.planSimulation = null;
    this.gcodeSimulation = null;
    this._gcodeLinesCache?.clear?.();
    this._ncModalsCache?.clear?.();
    if (!keepDom && this.hostEl) {
      this.hostEl.innerHTML = '';
    }
  }

  /** Alias for `destroy()` for frameworks expecting `dispose()`. */
  dispose(opts) {
    this.destroy(opts);
  }

  _bindEvents() {
    this.playBtnEl.addEventListener('click', () => this.togglePlay());
    this.hostEl.querySelector('[data-action="prev-step"]').addEventListener('click', () => this.stepBy(-1));
    this.hostEl.querySelector('[data-action="prev-move"]')?.addEventListener('click', () => this.moveBy(-1));
    this.hostEl.querySelector('[data-action="next-move"]')?.addEventListener('click', () => this.moveBy(1));
    this.hostEl.querySelector('[data-action="next-step"]').addEventListener('click', () => this.stepBy(1));
    this.hostEl.querySelector('[data-action="jump-end"]')?.addEventListener('click', () => this.jumpToEnd());
    this.stepZoomBtnEl?.addEventListener('click', () => this.setStepZoom(!this.stepZoom));
    this.followCursorBtnEl?.addEventListener('click', () => {
      this._followCursorTimeline = !this._followCursorTimeline;
      this.followCursorBtnEl.classList.toggle('active', this._followCursorTimeline);
      this.followCursorBtnEl.setAttribute('aria-pressed', String(this._followCursorTimeline));
    });
    this.moveCounterEl?.addEventListener('click', () => this._openMoveCounterEditor());
    this.compareStepBtnEl?.addEventListener('click', () => {
      if (this._uStepMesh) {
        if (this.uDiffPanelEl) {
          this.uDiffPanelEl.style.display = this.uDiffPanelEl.style.display === 'none' ? 'flex' : 'none';
        }
      } else {
        this.compareStepInputEl?.click();
      }
    });
    this.compareStepInputEl?.addEventListener('change', (e) => {
      const f = e.target?.files?.[0];
      if (f) this.loadUploadedStepFile(f);
      if (e.target) e.target.value = '';
    });
    this.uDiffPanelEl?.addEventListener('dragover', (e) => {
      e.preventDefault();
      this.uDiffPanelEl.classList.add('drag-over');
    });
    this.uDiffPanelEl?.addEventListener('dragleave', () => {
      this.uDiffPanelEl.classList.remove('drag-over');
    });
    this.uDiffPanelEl?.addEventListener('drop', (e) => {
      e.preventDefault();
      this.uDiffPanelEl.classList.remove('drag-over');
      const f = e.dataTransfer?.files?.[0];
      if (f && /\.(step|stp)$/i.test(f.name || '')) this.loadUploadedStepFile(f);
    });

    this.speedEl.addEventListener('change', () => {
      this.speed = Number(this.speedEl.value) || 1;
      this._syncSpeedPill();
    });

    this.mSpeedPillEl?.addEventListener('click', () => {
      const steps = [0.5, 1, 2, 4];
      const idx = steps.indexOf(Number(this.speed));
      const next = steps[(idx + 1) % steps.length];
      this.speed = next;
      if (this.speedEl) this.speedEl.value = String(next);
      this._syncSpeedPill();
    });

    this.mCamsEl?.querySelectorAll('[data-m-cam]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.setCameraPreset(btn.dataset.mCam);
      });
    });

    this.mMeasureBtnEl?.addEventListener('click', () => {
      this.setMeasureActive(!this.showMeasure);
    });

    this.mLayersBtnEl?.addEventListener('click', () => {
      this._setMobileDrawerOpen(!this._mobileDrawerOpen);
    });

    this.mCloseDrawerBtnEl?.addEventListener('click', () => {
      this._setMobileDrawerOpen(false);
    });

    this.mBackdropEl?.addEventListener('click', () => {
      this._setMobileSheet(null);
    });

    this.hostEl.querySelectorAll('[data-m-act="close-sheet"]').forEach((btn) => {
      btn.addEventListener('click', () => this._setMobileSheet(null));
    });

    this.mStepPillEl?.addEventListener('click', () => {
      this._setMobileSheet(this._mobileActiveSheet === 'sheetC' ? null : 'sheetC');
    });

    this.mEngineChipEl?.addEventListener('click', () => {
      this._setMobileSheet(this._mobileActiveSheet === 'sheetA' ? null : 'sheetA');
    });

    this.mMeasurePillEl?.addEventListener('click', () => {
      const next = !this.showMeasure;
      if (next && this._mobileActiveSheet) this._setMobileSheet(null);
      this.setMeasureActive(next);
    });

    this.mLayersPillEl?.addEventListener('click', () => {
      this._setMobileSheet(this._mobileActiveSheet === 'sheetA' ? null : 'sheetA');
    });

    this.mJobPillEl?.addEventListener('click', () => {
      this._setMobileSheet(null);
      if (typeof window !== 'undefined') {
        window.dispatchEvent(new CustomEvent('clearnc-open-job-sheet'));
      }
    });

    // Swipe-down gesture on Sheet A & Sheet C headers to dismiss cleanly
    this.hostEl.querySelectorAll('[data-m-sheet-drag]').forEach((hdr) => {
      let startY = 0;
      let dragging = false;
      hdr.addEventListener('touchstart', (e) => {
        if (e.touches.length !== 1) return;
        startY = e.touches[0].clientY;
        dragging = true;
      }, { passive: true });
      hdr.addEventListener('touchmove', (e) => {
        if (!dragging || e.touches.length !== 1) return;
        const dy = e.touches[0].clientY - startY;
        if (dy > 44) {
          dragging = false;
          this._setMobileSheet(null);
        }
      }, { passive: true });
      hdr.addEventListener('touchend', () => { dragging = false; }, { passive: true });
    });

    // Sheet A interactive controls (all update 3D canvas LIVE!)
    this.mACamsEl?.querySelectorAll('[data-m-a-cam]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.setCameraPreset(btn.dataset.mACam);
        this._syncMobileSheetA();
      });
    });

    this.mAOrientBtnEl?.addEventListener('click', () => {
      const setup = this._activeSetup();
      if (setup && this.onOrientPart) {
        this._setMobileSheet(null);
        this.onOrientPart(setup);
      }
    });

    this.mASourceEl?.querySelectorAll('[data-m-a-src]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.setSimSource(btn.dataset.mASrc);
      });
    });

    this.mAHeatmapBtnEl?.addEventListener('click', () => {
      this.setCompareHeatmap(!this.showCompareHeatmap);
    });

    this.mAMill5ViewEl?.querySelectorAll('[data-m-a-m5view]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const next = btn.dataset.mAM5view === 'part' ? 'part' : 'machine';
        if (next === this.mill5View) return;
        this.mill5View = next;
        this._glBaseKey = '';
        this.mill5ViewEl?.querySelectorAll('[data-m5view]').forEach((b) => {
          b.classList.toggle('active', b.dataset.m5view === this.mill5View);
        });
        this._updateChrome();
        this.render();
      });
    });

    this.mALatheViewEl?.querySelectorAll('[data-m-a-lview]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const next = btn.dataset.mALview === '3d' ? '3d' : '2d';
        if (next === this.latheView) return;
        this.latheView = next;
        this._glMeshKey = '';
        this.latheViewEl?.querySelectorAll('[data-lview]').forEach((b) => {
          b.classList.toggle('active', b.dataset.lview === this.latheView);
        });
        if (next === '3d') {
          this.setCameraPreset('iso', { silent: true });
        }
        this._measure?.handleContextChange({ preserveLatheSwitch: true });
        this._updateChrome();
        this.render();
      });
    });

    this.mALayersEl?.querySelectorAll('[data-m-a-toggle]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.mAToggle;
        const desktopBtn = this.hostEl.querySelector(`[data-toggle="${key}"]`);
        if (key === 'toolpaths') {
          this.setShowToolpaths(!this.showToolpaths, { silent: true });
        } else if (key === 'rapids') {
          this.setShowRapids(!this.showRapids, { silent: true });
        } else if (key === 'fixtures') {
          this.showFixtures = !this.showFixtures;
          if (!this.showFixtures && this.hoveredFixture) {
            this.hoveredFixture = null;
            this._hideDiagTooltip();
          }
          desktopBtn?.classList.toggle('active', this.showFixtures);
          this._syncLegend();
        } else if (key === 'stock') {
          this.showStockGhost = !this.showStockGhost;
          desktopBtn?.classList.toggle('active', this.showStockGhost);
        } else if (key === 'datums') {
          this._mobileShowDatumLabels = !this._mobileShowDatumLabels;
          if (!this._mobileShowDatumLabels) this._focusedRefAxis = null;
        } else if (key === 'pin-legend') {
          this._mobilePinLegend = !this._mobilePinLegend;
          this._syncMobileLegendBar();
        } else if (key === 'autopause') {
          this.autoPause = !this.autoPause;
          desktopBtn?.classList.toggle('active', this.autoPause);
          desktopBtn?.setAttribute('aria-pressed', this.autoPause ? 'true' : 'false');
          this._syncCheckpointPanel();
        } else if (key === 'profiles') {
          this.showProfiles = !this.showProfiles;
          desktopBtn?.classList.toggle('active', this.showProfiles);
          if (!this.showProfiles) {
            this.hoveredProfileName = null;
            this._hideDiagTooltip();
          }
          this._syncProfilesChrome();
        } else if (key === 'targetcad') {
          this.showTargetCad = !this.showTargetCad;
          if (this.showTargetCad) this.showStepDiff = false;
          this._glOverlayKey = '';
          this._syncStepOverlayChrome();
        } else if (key === 'stepdiff') {
          this.showStepDiff = !this.showStepDiff;
          if (this.showStepDiff) this.showTargetCad = false;
          this._glOverlayKey = '';
          this._glMeshKey = '';
          if (this.showStepDiff) this._requestExactStepDeviation({ force: true });
          this._syncStepOverlayChrome();
        } else if (key === 'diagnostics') {
          this.showDiagnostics = !this.showDiagnostics;
          desktopBtn?.classList.toggle('active', this.showDiagnostics);
          if (!this.showDiagnostics) this._hideDiagTooltip();
        }
        this._syncMobileLayersBadge();
        this._syncMobileSheetA();
        this.render();
      });
    });

    this.mATpScopeEl?.querySelectorAll('[data-action="tp-scope"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.setToolpathScope(btn.dataset.scope);
      });
    });

    // Sheet C interactive controls
    this.hostEl.querySelector('[data-m-c-act="prev-step"]')?.addEventListener('click', () => {
      this.stepBy(-1);
      this._syncMobileSheetC();
    });
    this.hostEl.querySelector('[data-m-c-act="next-step"]')?.addEventListener('click', () => {
      this.stepBy(1);
      this._syncMobileSheetC();
    });

    this.mCNcCardEl?.addEventListener('click', () => {
      const meta = this._activeSheetCNcMeta;
      if (meta && meta.gcode_line > 0) {
        this._setMobileSheet(null);
        this.onGcodeLineActive({
          setup_index: meta.setup_index,
          program_key: meta.program_key,
          gcode_line: meta.gcode_line,
          playing: false,
          jump: true,
        });
      }
    });

    this.mCHandoffEl?.addEventListener('click', (e) => {
      const resetBtn = e.target.closest('[data-mc-ref-reset]');
      if (resetBtn) {
        e.stopPropagation();
        this._focusedRefAxis = null;
        this._camAnim = null;
        this._syncReferencingCardState();
        this._syncMobileSheetC();
        this.render();
        return;
      }
      const axisBtn = e.target.closest('[data-mc-ref-axis]');
      if (axisBtn) {
        e.stopPropagation();
        const ax = axisBtn.dataset.mcRefAxis;
        if (!ax) return;
        const nextFocus = this._focusedRefAxis === ax ? null : ax;
        this._focusedRefAxis = nextFocus;
        if (nextFocus) {
          this._mobileShowDatumLabels = true;
          this._animateCameraForRefAxis(nextFocus);
        } else {
          this._camAnim = null;
        }
        this._syncReferencingCardState();
        this._syncMobileLayersBadge();
        this._syncMobileSheetC();
        this.render();
      }
    });

    this.mCCompareEl?.addEventListener('click', (e) => {
      const btn = e.target.closest('[data-mc-act]');
      if (!btn) return;
      e.stopPropagation();
      const act = btn.dataset.mcAct;
      if (act === 'heatmap') {
        this.setCompareHeatmap(!this.showCompareHeatmap);
        this._syncMobileSheetC();
      } else if (act === 'next-div') {
        const allDivs = this._getAllDivergences();
        if (allDivs.length > 0) {
          const curIdx = this.focusedDivergence ? allDivs.findIndex((d) => d === this.focusedDivergence) : -1;
          const next = allDivs[(curIdx + 1) % allDivs.length];
          this.jumpToDivergence(next);
          this.onDivergenceClick(next);
          this._syncMobileSheetC();
        }
      } else if (act === 'step-overlay') {
        this.showTargetCad = !this.showTargetCad;
        if (this.showTargetCad) this.showStepDiff = false;
        this._glOverlayKey = '';
        this._syncStepOverlayChrome();
        this._syncMobileSheetC();
        this.render();
      } else if (act === 'step-diff') {
        this.showStepDiff = !this.showStepDiff;
        if (this.showStepDiff) this.showTargetCad = false;
        this._glOverlayKey = '';
        this._glMeshKey = '';
        if (this.showStepDiff) this._requestExactStepDeviation({ force: true });
        this._syncStepOverlayChrome();
        this._syncMobileSheetC();
        this.render();
      }
    });

    // Listen for Studio -> Visualizer Job badge & sheet sync events
    if (typeof window !== 'undefined') {
      this._onJobBadgeUpdate = (e) => {
        const d = e?.detail;
        const txt = typeof d === 'string'
          ? d
          : String(d?.badge ?? d?.text ?? d?.label ?? '');
        this._setMobileJobBadge(txt);
      };
      this._onCloseVizSheets = () => {
        this._setMobileSheet(null);
      };
      window.addEventListener('clearnc-job-badge-update', this._onJobBadgeUpdate);
      window.addEventListener('clearnc-close-viz-sheets', this._onCloseVizSheets);
    }

    this.mExtraHeatmapBtnEl?.addEventListener('click', () => {
      this.setCompareHeatmap(!this.showCompareHeatmap);
    });

    this.mExtraModalsBtnEl?.addEventListener('click', () => {
      this.setCncModalsOpen(!this.showCncModals);
    });

    this.hostEl.querySelector('[data-m-extra="prev-step"]')?.addEventListener('click', () => {
      this.stepBy(-1);
    });

    this.hostEl.querySelector('[data-m-extra="next-step"]')?.addEventListener('click', () => {
      this.stepBy(1);
    });

    this.simSourceEl?.querySelectorAll('[data-sim-source]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const next = btn.dataset.simSource;
        this.setSimSource(next);
      });
    });

    this.hudGcodeEl?.addEventListener('click', (e) => {
      e.stopPropagation();
      const meta = this._activeHudGcodeMeta;
      if (meta && meta.gcode_line > 0) {
        this.onGcodeLineActive({
          setup_index: meta.setup_index,
          program_key: meta.program_key,
          gcode_line: meta.gcode_line,
          playing: false,
          jump: true,
        });
      }
    });

    this.compareBadgeEl?.addEventListener('click', (e) => {
      e.stopPropagation();
      const allDivs = this._getAllDivergences();
      if (allDivs.length === 0) return;
      const curIdx = this.focusedDivergence
        ? allDivs.findIndex((d) => d === this.focusedDivergence)
        : -1;
      const next = allDivs[(curIdx + 1) % allDivs.length];
      this.jumpToDivergence(next);
      this.onDivergenceClick(next);
    });

    this.compareHeatmapBtnEl?.addEventListener('click', (e) => {
      e.stopPropagation();
      this.setCompareHeatmap(!this.showCompareHeatmap);
    });

    this.cncModalsHdrEl?.addEventListener('click', (e) => {
      e.stopPropagation();
      this.setCncModalsOpen(!this.showCncModals);
    });

    this.orientPartBtnEl?.addEventListener('click', () => {
      const setup = this._activeSetup();
      if (setup && this.onOrientPart) {
        if (this._mobileMode) this._setMobileDrawerOpen(false);
        this.onOrientPart(setup);
      }
    });

    this.mill5ViewEl.querySelectorAll('[data-m5view]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const next = btn.dataset.m5view === 'part' ? 'part' : 'machine';
        if (next === this.mill5View) return;
        this.mill5View = next;
        this._glBaseKey = '';
        this.mill5ViewEl.querySelectorAll('[data-m5view]').forEach((b) => {
          b.classList.toggle('active', b.dataset.m5view === this.mill5View);
        });
        this._updateChrome();
        this.render();
      });
    });

    this.latheViewEl.querySelectorAll('[data-lview]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const next = btn.dataset.lview === '3d' ? '3d' : '2d';
        if (next === this.latheView) return;
        this.latheView = next;
        this._glMeshKey = '';
        this.latheViewEl.querySelectorAll('[data-lview]').forEach((b) => {
          b.classList.toggle('active', b.dataset.lview === this.latheView);
        });
        if (next === '3d') {
          this.setCameraPreset('iso', { silent: true });
        }
        this._measure?.handleContextChange({ preserveLatheSwitch: true });
        this._updateChrome();
        this.render();
      });
    });

    this.scrubberEl.addEventListener('input', () => {
      this.pause({ silent: true });
      this.clearFocusedOperation();
      this.playPos = Number(this.scrubberEl.value) || 0;
      if (this.playPos <= 0.01) {
        this._confirmedCheckpoints.clear();
      }
      this._pendingNextSetupIdx = -1;
      this._dismissedCheckpointSegIdx = -1;
      this._syncCheckpointPanel();
      this._requestExactFrame({ force: true });
      this._notifyCurrentStep();
      this.render();
    });

    this.scrubberMarksEl.addEventListener('click', (e) => {
      const mark = e.target.closest('[data-jump-seg]');
      if (!mark) return;
      e.stopPropagation();
      const targetSeg = Number(mark.dataset.jumpSeg);
      const setup = this._activeSetup();
      const total = setup?.segments?.length || 0;
      if (!Number.isFinite(targetSeg) || total === 0) return;
      this.pause({ silent: true });
      this.clearFocusedOperation();
      // Land cleanly on the target segment so user sees the engage/retract frame & checkpoint callout
      this.playPos = clamp(targetSeg + 0.01, 0, total);
      this.scrubberEl.value = String(Math.floor(this.playPos));
      this._pendingNextSetupIdx = -1;
      this._dismissedCheckpointSegIdx = -1;
      this._glFixtureKey = '';
      this._syncCheckpointPanel();
      this._notifyCurrentStep();
      this.render();
    });

    this.camerasEl.querySelectorAll('[data-cam]').forEach((btn) => {
      btn.addEventListener('click', () => this.setCameraPreset(btn.dataset.cam));
    });

    this.hostEl.querySelectorAll('[data-cust-toggle]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.custToggle;
        if (key === 'datums') {
          this.showDatums = !this.showDatums;
          if (!this.showDatums) this._focusedRefAxis = null;
          this.datumsToggleBtnEl?.classList.toggle('active', this.showDatums);
        } else if (key === 'alerts') {
          this.showCollisionLabels = !this.showCollisionLabels;
        } else if (key === 'stock') {
          this.showStockGhost = !this.showStockGhost;
          this.hostEl.querySelector('[data-toggle="stock"]')?.classList.toggle('active', this.showStockGhost);
        } else if (key === 'fixtures') {
          this.showFixtures = !this.showFixtures;
          if (!this.showFixtures && this.hoveredFixture) {
            this.hoveredFixture = null;
            this._hideDiagTooltip();
          }
          this.hostEl.querySelector('[data-toggle="fixtures"]')?.classList.toggle('active', this.showFixtures);
          this._syncLegend();
        } else if (key === 'toolpaths') {
          this.setShowToolpaths(!this.showToolpaths);
          this._syncCustomerToggleChrome();
          return;
        } else if (key === 'targetcad') {
          this.showTargetCad = !this.showTargetCad;
          if (this.showTargetCad) this.showStepDiff = false;
          this._glOverlayKey = '';
          this._syncStepOverlayChrome();
        } else if (key === 'stepdiff') {
          this.showStepDiff = !this.showStepDiff;
          if (this.showStepDiff) this.showTargetCad = false;
          this._glOverlayKey = '';
          this._glMeshKey = '';
          if (this.showStepDiff) {
            this._recomputeStepDeviation();
            if (this._exactClient && this._exactSessionId > 0) {
              this._requestExactStepDeviation({ force: true });
            }
          }
          this._syncStepOverlayChrome();
        }
        this._syncCustomerToggleChrome();
        this.render();
      });
    });

    this.tpScopeEl?.querySelectorAll('[data-action="tp-scope"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.setToolpathScope(btn.dataset.scope);
      });
    });

    this.hostEl.querySelectorAll('[data-toggle]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.toggle;
        if (key === 'toolpaths') {
          this.setShowToolpaths(!this.showToolpaths);
          return;
        } else if (key === 'rapids') {
          this.setShowRapids(!this.showRapids);
          return;
        } else if (key === 'fixtures') {
          this.showFixtures = !this.showFixtures;
          if (!this.showFixtures && this.hoveredFixture) {
            this.hoveredFixture = null;
            this._hideDiagTooltip();
          }
          btn.classList.toggle('active', this.showFixtures);
          this._syncLegend();
        } else if (key === 'stock') {
          this.showStockGhost = !this.showStockGhost;
          btn.classList.toggle('active', this.showStockGhost);
        } else if (key === 'datums') {
          this.showDatums = !this.showDatums;
          btn.classList.toggle('active', this.showDatums);
        } else if (key === 'measure') {
          this.setMeasureActive(!this.showMeasure);
          if (this._mobileMode && this.showMeasure) {
            this._setMobileDrawerOpen(false);
          }
          return;
        } else if (key === 'profiles') {
          this.showProfiles = !this.showProfiles;
          btn.classList.toggle('active', this.showProfiles);
          if (!this.showProfiles) {
            this.hoveredProfileName = null;
            this._hideDiagTooltip();
          }
          this._syncProfilesChrome();
        } else if (key === 'targetcad') {
          this.showTargetCad = !this.showTargetCad;
          if (this.showTargetCad) this.showStepDiff = false;
          this._glOverlayKey = '';
          this._syncStepOverlayChrome();
        } else if (key === 'stepdiff') {
          this.showStepDiff = !this.showStepDiff;
          if (this.showStepDiff) this.showTargetCad = false;
          this._glOverlayKey = '';
          this._glMeshKey = '';
          if (this.showStepDiff) this._requestExactStepDeviation({ force: true });
          this._syncStepOverlayChrome();
        } else if (key === 'diagnostics') {
          this.showDiagnostics = !this.showDiagnostics;
          btn.classList.toggle('active', this.showDiagnostics);
          if (!this.showDiagnostics) this._hideDiagTooltip();
        } else if (key === 'autopause') {
          this.autoPause = !this.autoPause;
          btn.classList.toggle('active', this.autoPause);
          btn.setAttribute('aria-pressed', this.autoPause ? 'true' : 'false');
          this._syncCheckpointPanel();
          this._syncMobileLayersBadge();
        }
        this.render();
      });
    });

    const matchPill = this.hostEl.querySelector('[data-el="step-match-pill"]');
    const matchCard = this.hostEl.querySelector('[data-el="step-match-card"]');
    matchPill?.addEventListener('click', (e) => {
      e.stopPropagation();
      this._stepDiffCardOpen = !this._stepDiffCardOpen;
      this._renderStepMatchHud();
    });
    matchCard?.addEventListener('click', (e) => {
      e.stopPropagation();
      const act = e.target.closest('[data-step-hud-act]')?.dataset.stepHudAct;
      if (act === 'toggle-overlay') {
        this.showTargetCad = !this.showTargetCad;
        if (this.showTargetCad) this.showStepDiff = false;
        this._glOverlayKey = '';
        this._syncStepOverlayChrome();
        this.render();
      } else if (act === 'toggle-diff') {
        this.showStepDiff = !this.showStepDiff;
        if (this.showStepDiff) this.showTargetCad = false;
        this._glOverlayKey = '';
        this._glMeshKey = '';
        if (this.showStepDiff) this._requestExactStepDeviation({ force: true });
        this._syncStepOverlayChrome();
        this.render();
      } else if (act === 'close-card') {
        this._stepDiffCardOpen = false;
        this._renderStepMatchHud();
      }
    });

    this.cpConfirmBtnEl?.addEventListener('click', () => this._confirmActiveCheckpoint());
    this.cpDismissBtnEl?.addEventListener('click', () => {
      this._pendingNextSetupIdx = -1;
      this._dismissedCheckpointSegIdx = this._activeCheckpointSegIdx;
      if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';
    });

    this.crashPillEl.addEventListener('click', () => {
      const colls = this.simulation?.collisions || [];
      if (colls.length === 0) return;
      const curIdx = this.focusedCollision
        ? colls.findIndex((c) => c === this.focusedCollision)
        : -1;
      const next = colls[(curIdx + 1) % colls.length];
      this.jumpToCollision(next);
      this.onCollisionClick(next);
    });

    this.gougePillEl?.addEventListener('click', () => {
      const list = this.gouges || [];
      if (list.length === 0) return;
      const curIdx = this.focusedGouge ? list.findIndex((g) => g === this.focusedGouge) : -1;
      const next = list[(curIdx + 1) % list.length];
      this.focusedGouge = next;
      const targetIdx = (this.simulation?.setups || []).findIndex(
        (s) => s.setup_index === next.setup_index
      );
      if (targetIdx >= 0 && targetIdx !== this.setupIdx) {
        this.setupIdx = targetIdx;
        this._carveCacheKey = '';
        this._glMeshKey = '';
        this._glFixtureKey = '';
        this.playPos = this._activeSetup()?.segments?.length || 0;
        this._invalidateExactFrameForSetupSwitch();
        this._updateChrome();
        this.render();
      }
      this.onGougeClick(next);
    });

    const toggleHandoffCollapsed = () => {
      this._handoffCollapsed = !this.handoffCardEl.classList.contains('collapsed');
      this.handoffCardEl.classList.toggle('collapsed', this._handoffCollapsed);
      this.handoffHdrEl.setAttribute('aria-expanded', String(!this._handoffCollapsed));
      if (this.handoffCaretEl) {
        this.handoffCaretEl.innerHTML = this._handoffCollapsed ? '&#9656;' : '&#9662;';
      }
    };
    this.handoffHdrEl.addEventListener('click', (e) => {
      if (e.target.closest('[data-ref-reset]')) return;
      toggleHandoffCollapsed();
    });
    this.handoffHdrEl.addEventListener('keydown', (e) => {
      if (e.target.closest('[data-ref-reset]')) return;
      if (e.key === 'Enter' || e.key === ' ') {
        e.preventDefault();
        toggleHandoffCollapsed();
      }
    });
    this.handoffResetBtnEl?.addEventListener('click', (e) => {
      e.stopPropagation();
      this._focusedRefAxis = null;
      this._camAnim = null;
      this._syncReferencingCardState();
      this.render();
    });
    this.handoffBodyEl.addEventListener('click', (e) => {
      const phaseBtn = e.target.closest('[data-ref-phase]');
      if (phaseBtn) {
        e.stopPropagation();
        const setup = this._activeSetup();
        const ref = setup?.referencing;
        const total = setup?.segments?.length || 0;
        if (!ref) return;
        this.pause({ silent: true });
        const which = phaseBtn.dataset.refPhase;
        const targetPos = which === 'before'
          ? 0
          : clamp(Number(ref.locate_at_segment ?? total), 0, total);
        this.playPos = targetPos;
        if (this.playPos <= 0.01) this._confirmedCheckpoints.clear();
        this.scrubberEl.value = String(Math.floor(this.playPos));
        this._pendingNextSetupIdx = -1;
        this._dismissedCheckpointSegIdx = -1;
        this._glFixtureKey = '';
        this._syncCheckpointPanel();
        this._notifyCurrentStep();
        this._syncReferencingCardState();
        this.render();
        return;
      }

      const axisBtn = e.target.closest('[data-ref-axis]');
      if (axisBtn) {
        e.stopPropagation();
        const ax = axisBtn.dataset.refAxis;
        if (!ax) return;
        const nextFocus = this._focusedRefAxis === ax ? null : ax;
        this._focusedRefAxis = nextFocus;
        if (nextFocus) {
          this.showDatums = true;
          this.datumsToggleBtnEl?.classList.add('active');
          this._animateCameraForRefAxis(nextFocus);
        } else {
          this._camAnim = null;
        }
        this._syncReferencingCardState();
        this.render();
        return;
      }

      const clBtn = e.target.closest('[data-ref-checklist-toggle]');
      if (clBtn) {
        e.stopPropagation();
        this._refChecklistOpen = !this._refChecklistOpen;
        const wrap = clBtn.closest('.viz-ref-checklist');
        wrap?.classList.toggle('open', this._refChecklistOpen);
        const caret = clBtn.querySelector('[data-ref-cl-caret]');
        if (caret) caret.innerHTML = this._refChecklistOpen ? '&#9662;' : '&#9656;';
        return;
      }
    });

    // Pointer interaction on top overlay canvas
    this.canvas.addEventListener('mousedown', (e) => {
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      if (!this.showMeasure) {
        for (const hit of this._hitCrashBoxes) {
          if (Math.hypot(mx - hit.x, my - hit.y) <= hit.r + 6) {
            this.jumpToCollision(hit.collision);
            this.onCollisionClick(hit.collision);
            return;
          }
        }
        for (const hit of this._hitGougeBoxes) {
          if (Math.hypot(mx - hit.x, my - hit.y) <= hit.r + 6) {
            this.focusedGouge = hit.gouge;
            this.onGougeClick(hit.gouge);
            return;
          }
        }
        for (const hit of this._hitDivergenceBoxes) {
          if (Math.hypot(mx - hit.x, my - hit.y) <= hit.r + 6) {
            this.jumpToDivergence(hit.divergence);
            this.onDivergenceClick(hit.divergence);
            return;
          }
        }
        const diagHit = this._hitTestDiag(mx, my);
        if (diagHit) {
          this.focusDiagnostic(diagHit.diag);
          this.onDiagnosticClick(diagHit.diag);
          return;
        }
      }
      this._dragging = true;
      this._camAnim = null;
      this._dragStartX = e.clientX;
      this._dragStartY = e.clientY;
      this._dragButton = e.button;
      this._dragMoved = false;
      this._hideDiagTooltip();
      const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
      if (this.hoveredFixture) {
        this.hoveredFixture = null;
        this._hideDiagTooltip();
      }
      this._dragMode = (e.button === 2 || e.shiftKey || is2DLathe) ? 'pan' : 'orbit';
      this._dragLastX = e.clientX;
      this._dragLastY = e.clientY;
    });

    this.canvas.addEventListener('mousemove', (e) => {
      if (this._dragging) return;
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      if (this.showMeasure) {
        this._hideDiagTooltip();
        this._measure.handleMouseMove(mx, my);
        return;
      }
      const diagHit = this._hitTestDiag(mx, my);
      if (diagHit) {
        const changed =
          this.hoveredDiagnostic !== diagHit.diag ||
          this.hoveredProfileName !== null ||
          this.hoveredFixture !== null;
        this.hoveredDiagnostic = diagHit.diag;
        this.hoveredProfileName = null;
        this.hoveredFixture = null;
        this._syncProfileChipHover();
        this.canvas.style.cursor = 'pointer';
        this._showDiagTooltip(diagHit.diag, mx, my);
        if (changed) this.render();
        return;
      }
      const overCrashOrGouge =
        this._hitCrashBoxes.some((h) => Math.hypot(mx - h.x, my - h.y) <= h.r + 6) ||
        this._hitGougeBoxes.some((h) => Math.hypot(mx - h.x, my - h.y) <= h.r + 6) ||
        this._hitDivergenceBoxes.some((h) => Math.hypot(mx - h.x, my - h.y) <= h.r + 6);
      if (overCrashOrGouge) {
        const changed =
          this.hoveredDiagnostic !== null ||
          this.hoveredProfileName !== null ||
          this.hoveredFixture !== null;
        this.hoveredProfileName = null;
        this.hoveredFixture = null;
        this._syncProfileChipHover();
        this._hideDiagTooltip();
        this.canvas.style.cursor = 'pointer';
        if (changed) this.render();
        return;
      }
      const profHit = this._hitTestProfile(mx, my);
      if (profHit) {
        const changed =
          this.hoveredProfileName !== profHit.profile.name ||
          this.hoveredDiagnostic !== null ||
          this.hoveredFixture !== null;
        this.hoveredDiagnostic = null;
        this.hoveredProfileName = profHit.profile.name;
        this.hoveredFixture = null;
        this._syncProfileChipHover();
        this.canvas.style.cursor = 'pointer';
        this._showProfileTooltip(profHit.profile, profHit.color, mx, my);
        if (changed) this.render();
        return;
      }
      const fxHit = this._hitTestFixture(mx, my);
      if (fxHit) {
        const changed =
          this.hoveredFixture?.id !== fxHit.id ||
          this.hoveredDiagnostic !== null ||
          this.hoveredProfileName !== null;
        this.hoveredDiagnostic = null;
        this.hoveredProfileName = null;
        this.hoveredFixture = fxHit;
        this._syncProfileChipHover();
        this.canvas.style.cursor = 'default';
        this._showFixtureTooltip(fxHit, mx, my);
        if (changed) this.render();
        return;
      }
      this.canvas.style.cursor = '';
      if (this.hoveredDiagnostic || this.hoveredProfileName || this.hoveredFixture) {
        this.hoveredProfileName = null;
        this.hoveredFixture = null;
        this._syncProfileChipHover();
        this._hideDiagTooltip();
        this.render();
      } else {
        this._hideDiagTooltip();
      }
    });

    this.canvas.addEventListener('mouseleave', () => {
      this.canvas.style.cursor = '';
      this._measure?.handleMouseLeave();
      if (this.hoveredDiagnostic || this.hoveredProfileName || this.hoveredFixture) {
        this.hoveredProfileName = null;
        this.hoveredFixture = null;
        this._syncProfileChipHover();
        this._hideDiagTooltip();
        this.render();
      } else {
        this._hideDiagTooltip();
      }
    });

    this.canvas.addEventListener('contextmenu', (e) => e.preventDefault());

    this._onWindowMouseMove = (e) => {
      if (this._destroyed || !this._dragging) return;
      const dx = e.clientX - this._dragLastX;
      const dy = e.clientY - this._dragLastY;
      if (Math.hypot(e.clientX - this._dragStartX, e.clientY - this._dragStartY) >= 4) {
        this._dragMoved = true;
      }
      this._dragLastX = e.clientX;
      this._dragLastY = e.clientY;

      const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
      if (is2DLathe) {
        this.lathePanX += dx;
        this.lathePanY += dy;
      } else if (this._dragMode === 'pan') {
        this.millPanX += dx;
        this.millPanY += dy;
      } else {
        this.yaw += dx * 0.008;
        this.pitch = clamp(this.pitch + dy * 0.008, -1.54, 1.54);
      }
      this.render();
    };
    window.addEventListener('mousemove', this._onWindowMouseMove);

    this._onWindowMouseUp = (e) => {
      if (this._destroyed) return;
      const wasClick = this._dragging && !this._dragMoved;
      const clickBtn = this._dragButton ?? e.button;
      this._dragging = false;
      const onCanvas =
        e.target === this.canvas ||
        (typeof e.composedPath === 'function' && e.composedPath().includes(this.canvas));
      if (wasClick && this.showMeasure && onCanvas) {
        const rect = this.canvas.getBoundingClientRect();
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        this._measure.handleClick(mx, my, clickBtn);
        return;
      }
      if (wasClick && this.showProfiles && onCanvas) {
        const rect = this.canvas.getBoundingClientRect();
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        const profHit = this._hitTestProfile(mx, my);
        if (profHit && profHit.profile) {
          this.onProfileClick(profHit.profile);
          return;
        }
      }
      if (wasClick && clickBtn === 0 && onCanvas && !this.showMeasure) {
        const rect = this.canvas.getBoundingClientRect();
        const mx = e.clientX - rect.left;
        const my = e.clientY - rect.top;
        this._handleSurfaceClick(mx, my, { doubleClick: e.detail >= 2 });
      }
    };
    window.addEventListener('mouseup', this._onWindowMouseUp);

    this._onWindowKeyDown = (e) => {
      if (this._destroyed) return;
      if (e.key === 'Escape' && (this._selectedOpId > 0 || this._selectedProvEntry)) {
        this.clearSurfaceSelection();
        return;
      }
      if (e.key !== 'ArrowLeft' && e.key !== 'ArrowRight') return;
      if (e.ctrlKey || e.metaKey || e.altKey) return;
      const tgt = e.target;
      if (tgt && tgt.nodeType === 1) {
        const tag = tgt.tagName;
        if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || tgt.isContentEditable) return;
        if (tgt.closest?.('.clearnc-editor, .editor-textarea, .cm-editor, [contenteditable="true"]')) return;
      }
      const total = this._activeSetup()?.segments?.length || 0;
      if (total <= 0) return;
      e.preventDefault();
      const step = e.shiftKey ? 10 : 1;
      this.moveBy(e.key === 'ArrowRight' ? step : -step);
    };
    window.addEventListener('keydown', this._onWindowKeyDown);

    this.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      this._camAnim = null;
      const rect = this.canvas.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      const W = rect.width;
      const H = rect.height;
      const factor = e.deltaY < 0 ? 1.12 : 0.89;
      const isLathe = this.simulation?.flavor === 'lathe';
      const is2DLathe = isLathe && this.latheView !== '3d';
      if (is2DLathe) {
        const oldZoom = this.latheZoom;
        const newZoom = clamp(oldZoom * factor, 0.35, 16.0);
        const k = newZoom / oldZoom;
        const baseX = W * 0.52;
        const baseY = H * 0.52;
        this.lathePanX = this.lathePanX * k + (mx - baseX) * (1 - k);
        this.lathePanY = this.lathePanY * k + (my - baseY) * (1 - k);
        this.latheZoom = newZoom;
      } else {
        const oldZoom = this.millZoom;
        const newZoom = clamp(oldZoom * factor, 0.35, 12.0);
        const k = newZoom / oldZoom;
        const baseX = W * 0.5;
        const baseY = isLathe ? H * 0.53 : H * 0.54;
        this.millPanX = this.millPanX * k + (mx - baseX) * (1 - k);
        this.millPanY = this.millPanY * k + (my - baseY) * (1 - k);
        this.millZoom = newZoom;
      }
      this.render();
    }, { passive: false });

    // Native Multi-Touch Gestures on overlay canvas (1-finger orbit/pan, 2-finger pinch+pan, single tap)
    this.canvas.addEventListener('touchstart', (e) => {
      if (!e.touches || e.touches.length === 0) return;
      e.preventDefault();
      this._dragging = false;
      if (e.touches.length === 1) {
        const t0 = e.touches[0];
        this._touchMode = 'single';
        this._touchStartX = t0.clientX;
        this._touchStartY = t0.clientY;
        this._touchLastX = t0.clientX;
        this._touchLastY = t0.clientY;
        this._touchStartTime = performance.now();
        this._touchTotalMove = 0;
        this._touchDragActive = false;
        this._touchHadMulti = false;
      } else {
        const t0 = e.touches[0];
        const t1 = e.touches[1];
        this._touchMode = 'pinch';
        this._touchHadMulti = true;
        this._touchDragActive = true;
        this._camAnim = null;
        this._hideDiagTooltip();
        this._pinchPrevDist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
        this._pinchPrevMidX = (t0.clientX + t1.clientX) * 0.5;
        this._pinchPrevMidY = (t0.clientY + t1.clientY) * 0.5;
      }
    }, { passive: false });

    this.canvas.addEventListener('touchmove', (e) => {
      if (!e.touches || e.touches.length === 0) return;
      e.preventDefault();

      if (e.touches.length >= 2) {
        const t0 = e.touches[0];
        const t1 = e.touches[1];
        const dist = Math.hypot(t1.clientX - t0.clientX, t1.clientY - t0.clientY);
        const midClientX = (t0.clientX + t1.clientX) * 0.5;
        const midClientY = (t0.clientY + t1.clientY) * 0.5;

        if (this._touchMode !== 'pinch') {
          this._touchMode = 'pinch';
          this._touchHadMulti = true;
          this._touchDragActive = true;
          this._camAnim = null;
          this._hideDiagTooltip();
          this._pinchPrevDist = dist;
          this._pinchPrevMidX = midClientX;
          this._pinchPrevMidY = midClientY;
          return;
        }

        const rect = this.canvas.getBoundingClientRect();
        const W = rect.width;
        const H = rect.height;
        const prevMx = this._pinchPrevMidX - rect.left;
        const prevMy = this._pinchPrevMidY - rect.top;
        const panDx = midClientX - this._pinchPrevMidX;
        const panDy = midClientY - this._pinchPrevMidY;
        const ratio = this._pinchPrevDist > 2 && dist > 2 ? dist / this._pinchPrevDist : 1;

        this._camAnim = null;
        const isLathe = this.simulation?.flavor === 'lathe';
        const is2DLathe = isLathe && this.latheView !== '3d';
        if (is2DLathe) {
          const oldZoom = this.latheZoom;
          const newZoom = clamp(oldZoom * ratio, 0.35, 16.0);
          const k = newZoom / oldZoom;
          const baseX = W * 0.52;
          const baseY = H * 0.52;
          this.lathePanX = this.lathePanX * k + (prevMx - baseX) * (1 - k) + panDx;
          this.lathePanY = this.lathePanY * k + (prevMy - baseY) * (1 - k) + panDy;
          this.latheZoom = newZoom;
        } else {
          const oldZoom = this.millZoom;
          const newZoom = clamp(oldZoom * ratio, 0.35, 12.0);
          const k = newZoom / oldZoom;
          const baseX = W * 0.5;
          const baseY = isLathe ? H * 0.53 : H * 0.54;
          this.millPanX = this.millPanX * k + (prevMx - baseX) * (1 - k) + panDx;
          this.millPanY = this.millPanY * k + (prevMy - baseY) * (1 - k) + panDy;
          this.millZoom = newZoom;
        }

        this._pinchPrevDist = dist;
        this._pinchPrevMidX = midClientX;
        this._pinchPrevMidY = midClientY;
        this.render();
        return;
      }

      if (e.touches.length === 1 && this._touchMode === 'single') {
        const t0 = e.touches[0];
        const dx = t0.clientX - this._touchLastX;
        const dy = t0.clientY - this._touchLastY;
        this._touchLastX = t0.clientX;
        this._touchLastY = t0.clientY;
        this._touchTotalMove += Math.hypot(dx, dy);
        const straightDist = Math.hypot(t0.clientX - this._touchStartX, t0.clientY - this._touchStartY);

        if (!this._touchDragActive && Math.max(this._touchTotalMove, straightDist) < 3) {
          return;
        }
        this._touchDragActive = true;
        this._camAnim = null;
        this._hideDiagTooltip();

        const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
        if (is2DLathe) {
          this.lathePanX += dx;
          this.lathePanY += dy;
        } else {
          this.yaw += dx * 0.01;
          this.pitch = clamp(this.pitch + dy * 0.01, -1.54, 1.54);
        }
        this.render();
      }
    }, { passive: false });

    this.canvas.addEventListener('touchend', (e) => {
      e.preventDefault();
      if (e.touches && e.touches.length === 1) {
        // Re-anchor smoothly when transitioning from 2 fingers back to 1 finger
        const t0 = e.touches[0];
        this._touchMode = 'single';
        this._touchDragActive = true;
        this._touchLastX = t0.clientX;
        this._touchLastY = t0.clientY;
        return;
      }
      if (!e.touches || e.touches.length === 0) {
        const wasSingle = this._touchMode === 'single' && !this._touchHadMulti;
        const elapsed = performance.now() - this._touchStartTime;
        const endTouch = e.changedTouches && e.changedTouches[0];
        const straightDist = endTouch
          ? Math.hypot(endTouch.clientX - this._touchStartX, endTouch.clientY - this._touchStartY)
          : 0;
        const totalMove = Math.max(this._touchTotalMove, straightDist);

        this._touchMode = 'none';
        this._touchDragActive = false;
        this._touchHadMulti = false;

        if (wasSingle && endTouch && totalMove < 10 && elapsed < 350) {
          const rect = this.canvas.getBoundingClientRect();
          const mx = endTouch.clientX - rect.left;
          const my = endTouch.clientY - rect.top;
          this._handleCanvasTouchTap(mx, my);
        }
      }
    }, { passive: false });

    this.canvas.addEventListener('touchcancel', () => {
      this._touchMode = 'none';
      this._touchDragActive = false;
      this._touchHadMulti = false;
    }, { passive: false });
  }

  _handleCanvasTouchTap(mx, my) {
    if (this._mobileDrawerOpen) {
      this._setMobileDrawerOpen(false);
    }
    if (this.showMeasure) {
      this._hideDiagTooltip();
      this._measure?.handleMouseMove(mx, my);
      this._measure?.handleClick(mx, my, 0);
      return;
    }

    for (const hit of this._hitCrashBoxes) {
      if (Math.hypot(mx - hit.x, my - hit.y) <= (hit.r || 10) + 16) {
        this.jumpToCollision(hit.collision);
        this.onCollisionClick(hit.collision);
        return;
      }
    }
    for (const hit of this._hitGougeBoxes) {
      if (Math.hypot(mx - hit.x, my - hit.y) <= (hit.r || 10) + 16) {
        this.focusedGouge = hit.gouge;
        this.onGougeClick(hit.gouge);
        return;
      }
    }
    for (const hit of this._hitDivergenceBoxes) {
      if (Math.hypot(mx - hit.x, my - hit.y) <= (hit.r || 10) + 16) {
        this.jumpToDivergence(hit.divergence);
        this.onDivergenceClick(hit.divergence);
        return;
      }
    }
    const diagHit = this._hitTestDiag(mx, my, 16);
    if (diagHit) {
      this.focusDiagnostic(diagHit.diag);
      this.onDiagnosticClick(diagHit.diag);
      this._showDiagTooltip(diagHit.diag, mx, my);
      return;
    }
    if (this.showProfiles) {
      const profHit = this._hitTestProfile(mx, my, 16);
      if (profHit && profHit.profile) {
        this.hoveredProfileName = profHit.profile.name;
        this._syncProfileChipHover();
        this._showProfileTooltip(profHit.profile, profHit.color, mx, my);
        this.onProfileClick(profHit.profile);
        this.render();
        return;
      }
    }
    const fxHit = this._hitTestFixture(mx, my, 10);
    if (fxHit) {
      this.hoveredFixture = fxHit;
      this.hoveredProfileName = null;
      this._syncProfileChipHover();
      this._showFixtureTooltip(fxHit, mx, my);
      this.render();
      return;
    }
    if (this.hoveredDiagnostic || this.hoveredProfileName || this.hoveredFixture) {
      this.hoveredProfileName = null;
      this.hoveredFixture = null;
      this._syncProfileChipHover();
      this._hideDiagTooltip();
      this.render();
    } else {
      this._hideDiagTooltip();
    }
  }

  _effectiveShowDatums() {
    return this._mobileMode ? Boolean(this._mobileShowDatumLabels) : Boolean(this.showDatums);
  }

  _activeWorkOffsetLabel(setup) {
    const s = setup || this._activeSetup();
    return s?.referencing?.work_offset || s?.mill?.work_offset || s?.mill5?.work_offset || 'G54';
  }

  setMobileMode(enabled) {
    this._mobileMode = Boolean(enabled);
    if (this.rootEl) {
      this.rootEl.setAttribute('data-mobile', this._mobileMode ? 'true' : 'false');
    }
    if (!this._mobileMode) {
      this._setMobileSheet(null);
    }
    this._syncPlayBtnLabel();
    this._syncSpeedPill();
    this._updateChrome();
    if (this._lastHudState) {
      const h = this._lastHudState;
      this._syncMobileStepPill(h.setup, h.seg);
    }
    this.resize();
    this.render();
  }

  _setMobileSheet(sheetName) {
    const next = this._mobileMode && (sheetName === 'sheetA' || sheetName === 'sheetC') ? sheetName : null;
    this._mobileActiveSheet = next;
    this._mobileDrawerOpen = Boolean(next);
    if (this.rootEl) {
      this.rootEl.setAttribute('data-mobile-sheet', next || 'none');
      this.rootEl.setAttribute('data-mobile-drawer', next ? 'open' : 'closed');
    }
    if (this.mLayersPillEl) {
      this.mLayersPillEl.setAttribute('aria-expanded', String(next === 'sheetA'));
      this.mLayersPillEl.classList.toggle('active-state', next === 'sheetA');
    }
    if (this.mStepPillEl) {
      this.mStepPillEl.setAttribute('aria-expanded', String(next === 'sheetC'));
      this.mStepPillEl.classList.toggle('active', next === 'sheetC');
    }
    if (this.mLayersBtnEl) {
      this.mLayersBtnEl.setAttribute('aria-expanded', String(next === 'sheetA'));
      this.mLayersBtnEl.classList.toggle('active', next === 'sheetA');
    }
    if (next === 'sheetA') {
      this._syncMobileSheetA();
    } else if (next === 'sheetC') {
      this._syncMobileSheetC();
    }
  }

  _setMobileDrawerOpen(open) {
    this._setMobileSheet(open ? 'sheetA' : null);
  }

  _setMobileJobBadge(text) {
    const clean = String(text || '').trim();
    this._mobileJobBadge = clean;
    if (!this.mJobBadgeEl) return;
    this.mJobBadgeEl.textContent = clean;
    this.mJobBadgeEl.classList.toggle('visible', clean.length > 0);
  }

  _syncPlayBtnLabel() {
    if (!this.playBtnEl) return;
    if (this.playing) {
      this.playBtnEl.innerHTML = this._mobileMode ? '&#10074;&#10074;' : '&#10074;&#10074; Pause';
      this.playBtnEl.setAttribute('aria-label', 'Pause simulation');
      this.playBtnEl.classList.add('active');
    } else {
      this.playBtnEl.innerHTML = this._mobileMode ? '&#9654;' : '&#9654; Play';
      this.playBtnEl.setAttribute('aria-label', 'Play simulation');
      this.playBtnEl.classList.remove('active');
    }
  }

  _syncSpeedPill() {
    if (!this.mSpeedPillEl) return;
    const v = Number(this.speed) || 1;
    this.mSpeedPillEl.textContent = `${v}x`;
  }

  _syncMobileLayersBadge() {
    const hasGcodeSim = Boolean(this.gcodeSimulation && this.gcodeSimulation.setups?.length > 0);
    const hasSpecialLayer =
      (hasGcodeSim && this.simSource !== 'plan') ||
      this.showCompareHeatmap ||
      this.showTargetCad ||
      this.showStepDiff ||
      this.autoPause ||
      this._mobileShowDatumLabels ||
      this._mobilePinLegend ||
      this.showToolpaths ||
      this.showRapids ||
      !this.showFixtures;
    if (this.mLayersBtnEl) {
      this.mLayersBtnEl.classList.toggle('has-badge', Boolean(hasSpecialLayer));
    }
    if (this.mLayersPillEl) {
      this.mLayersPillEl.classList.toggle('has-badge', Boolean(hasSpecialLayer));
    }
  }

  _syncMobileEngineChip() {
    if (!this.mEngineChipEl || !this.mEngineTxtEl) return;
    const sim = this.simulation;
    const setup = this._activeSetup();
    const isLathe = sim?.flavor === 'lathe';
    const is3D = !isLathe || this.latheView === '3d';
    const active = this._getActiveExactRenderFrame(this.setupIdx, { requireLathe: isLathe && this.latheView === '3d' });
    const activeFrame = active?.frame || null;
    const isExactLoading = Boolean(
      this._exactSessionLoading ||
      (this._exactSessionId > 0 && (this._exactInflight || this._exactPendingReq))
    );

    let label;
    if (!setup) {
      label = isExactLoading ? 'Exact 3D · loading…' : 'Preview 3D';
    } else if (!is3D) {
      label = 'Exact 2D · Section';
    } else if (activeFrame) {
      label = Number.isFinite(activeFrame.volumeCm3) && activeFrame.volumeCm3 > 0
        ? `Exact 3D · ${activeFrame.volumeCm3.toFixed(1)} cm³`
        : 'Exact 3D';
    } else if (isExactLoading) {
      label = 'Exact 3D · loading…';
    } else {
      label = 'Preview 3D';
    }
    this.mEngineTxtEl.textContent = label;
    this.mEngineChipEl.classList.remove('is-voxel');
  }

  _buildMobileLegendHtml(compact = false) {
    const sim = this.simulation;
    const setup = this._activeSetup();
    const isMill5 = Boolean(setup?.mill5) || sim?.flavor === 'mill_5axis' || sim?.flavor === 'mill_turn';
    const hasGcodeSim = Boolean(this.gcodeSimulation && this.gcodeSimulation.setups?.length > 0);
    const isCompare = this.simSource === 'compare' && hasGcodeSim;
    const setupDivCount = isCompare ? this._getSetupDivergences(setup).length : 0;
    const hasCompareHm = Boolean(isCompare && this.showCompareHeatmap && this._getCompareHeatmapData(setup));
    const collCount = sim?.collisions?.length || 0;
    const gougeCount = (this.gouges || []).length;
    const hasMesh = Boolean(this.targetCadMesh && (this.targetCadMesh.positions_f32_b64 || this.targetCadMesh.pos_f32_b64));
    const hasDev = Boolean(this.stepDeviation?.available);

    const items = [];
    const push = (bg, label) => {
      items.push(`<span class="viz-m-swatch-item"><i class="viz-m-swatch" style="background:${bg}"></i>${label}</span>`);
    };
    if (isCompare) {
      if (!compact || this.showToolpaths) {
        push('rgba(134, 239, 172, 0.75)', 'Plan');
        push('#06b6d4', 'G-Code');
      }
      if (setupDivCount > 0) push('#f97316', `Divergence (${setupDivCount})`);
      if (hasCompareHm) {
        push('#22c55e', 'In-Tol');
        push('linear-gradient(90deg,#facc15,#ef4444)', 'Excess');
        push('linear-gradient(90deg,#22d3ee,#2563eb)', 'Overcut');
      }
    } else if (!compact || this.showToolpaths) {
      push('#22c55e', compact ? 'Cut' : 'Cut Pass');
    }
    if (!compact || this.showRapids) push('#f59e0b', 'Rapid');
    if (!compact) {
      push('#38bdf8', 'Cycle');
      push(isMill5 ? '#a78bfa' : '#e879f9', isMill5 ? '5X RTCP' : 'Probe');
    }
    const hasUnderSupports = resolveUnderSupports(setup?.mill, setup, sim).length > 0;
    if (!compact || this.showFixtures) push('#fb923c', compact ? 'Clamp' : 'Clamp/Jaw');
    if (this.showFixtures && hasUnderSupports) push('#64748b', compact ? 'Riser' : 'Riser/Support');
    push('#64748b', compact ? 'Solid' : 'Machined Solid');
    if (!compact || collCount > 0) push('#ef4444', collCount > 0 ? `Crash (${collCount})` : 'Crash/Gouge');
    if (gougeCount > 0) push('#ec4899', `Gouge (${gougeCount})`);
    if (hasMesh && this.showTargetCad) push('#22d3ee', 'STEP Overlay');
    if (hasDev && this.showStepDiff) {
      push('#fa5738', 'Uncut');
      push('#f52438', 'Overcut');
    }
    return items.join('');
  }

  _syncMobileLegendBar() {
    if (!this.mLegendBarEl) return;
    const show = Boolean(this._mobileMode && this._mobilePinLegend);
    this.mLegendBarEl.classList.toggle('visible', show);
    if (show) {
      this.mLegendBarEl.innerHTML = this._buildMobileLegendHtml(true);
    }
  }

  _syncMobileSheetA() {
    if (!this.mSheetAEl) return;
    const sim = this.simulation;
    const setup = this._activeSetup();
    const isLathe = sim?.flavor === 'lathe';
    const isMill5 = Boolean(setup?.mill5) || sim?.flavor === 'mill_5axis' || sim?.flavor === 'mill_turn';
    const is3D = !isLathe || this.latheView === '3d';
    const hasGcodeSim = Boolean(this.gcodeSimulation && this.gcodeSimulation.setups?.length > 0);
    const isCompare = this.simSource === 'compare' && hasGcodeSim;

    // 1. Camera Presets & Orient Part
    if (this.mACamsEl) {
      this.mACamsEl.classList.toggle('is-2d', !is3D);
      this.mACamsEl.querySelectorAll('[data-m-a-cam]').forEach((btn) => {
        const cam = btn.dataset.mACam;
        const hide = !is3D && cam !== 'fit';
        btn.style.display = hide ? 'none' : '';
        btn.classList.toggle('active', !hide && this._activeCamPreset === cam);
      });
    }
    if (this.mAOrientBtnEl) {
      const showOrient =
        !isLathe &&
        !isMill5 &&
        Boolean(this.onOrientPart) &&
        Boolean(setup?.mill) &&
        (setup.setup_index >= 2 || Boolean(setup.mill?.from_setup));
      this.mAOrientBtnEl.style.display = showOrient ? '' : 'none';
    }

    // 2. Setup & Compare
    const hasMultiSetup = Boolean(sim?.setups && sim.setups.length > 1);
    if (this.mASetupSecEl) {
      this.mASetupSecEl.hidden = !hasMultiSetup && !hasGcodeSim;
    }
    if (this.mASetupsEl) {
      if (hasMultiSetup) {
        this.mASetupsEl.innerHTML = sim.setups
          .map((s, idx) => `<button type="button" class="viz-m-setup-chip${idx === this.setupIdx ? ' active' : ''}" data-m-a-setup="${idx}">Op ${s.setup_index}</button>`)
          .join('');
        this.mASetupsEl.querySelectorAll('[data-m-a-setup]').forEach((btn) => {
          btn.addEventListener('click', () => {
            this.setupIdx = Number(btn.dataset.mASetup);
            this._carveCacheKey = '';
            this._glMeshKey = '';
            this._glFixtureKey = '';
            this._confirmedCheckpoints.clear();
            this._activeCheckpointSegIdx = -1;
            this._dismissedCheckpointSegIdx = -1;
            this._pendingNextSetupIdx = -1;
            this._focusedRefAxis = null;
            this._camAnim = null;
            this.clearFocusedOperation();
            this.playPos = this._activeSetup()?.segments?.length || 0;
            this._invalidateExactFrameForSetupSwitch();
            this._updateChrome();
            this._notifyCurrentStep();
            this.render();
          });
        });
      } else {
        this.mASetupsEl.innerHTML = '';
      }
    }
    if (this.mASourceEl) {
      this.mASourceEl.style.display = hasGcodeSim ? '' : 'none';
      this.mASourceEl.querySelectorAll('[data-m-a-src]').forEach((b) => {
        b.classList.toggle('active', b.dataset.mASrc === this.simSource);
      });
    }
    if (this.mAHeatmapBtnEl) {
      const hm = isCompare ? this._getCompareHeatmapData(setup) : null;
      this.mAHeatmapBtnEl.style.display = hm ? '' : 'none';
      this.mAHeatmapBtnEl.classList.toggle('on', Boolean(this.showCompareHeatmap));
    }

    // 3. Viewport Mode (Lathe 2D/3D or 5-Axis Machine/Part View; hidden on standard 3-axis mill)
    if (this.mAEngineSecEl) {
      this.mAEngineSecEl.hidden = !isLathe && !isMill5;
    }
    if (this.mALatheViewEl && this.mAMill5ViewEl) {
      if (isLathe) {
        this.mAMill5ViewEl.style.display = 'none';
        this.mALatheViewEl.style.display = '';
        this.mALatheViewEl.querySelectorAll('[data-m-a-lview]').forEach((b) => {
          b.classList.toggle('active', b.dataset.mALview === this.latheView);
        });
      } else if (isMill5) {
        this.mALatheViewEl.style.display = 'none';
        this.mAMill5ViewEl.style.display = '';
        this.mAMill5ViewEl.querySelectorAll('[data-m-a-m5view]').forEach((b) => {
          b.classList.toggle('active', b.dataset.mAM5view === this.mill5View);
        });
      } else {
        this.mALatheViewEl.style.display = 'none';
        this.mAMill5ViewEl.style.display = 'none';
      }
    }

    // 4. Visibility Layers
    if (this.mALayersEl) {
      const profilesCount = Array.isArray(setup?.profiles) ? setup.profiles.length : 0;
      const diagCount = (this.diagnostics || []).filter((d) => d && d.location).length;
      const hasMesh = Boolean(this.targetCadMesh && (this.targetCadMesh.positions_f32_b64 || this.targetCadMesh.pos_f32_b64));
      const hasDev = Boolean(this.stepDeviation?.available);

      const states = {
        toolpaths: { show: true, on: this.showToolpaths },
        rapids: { show: true, on: this.showRapids },
        fixtures: { show: true, on: this.showFixtures },
        stock: { show: true, on: this.showStockGhost },
        datums: { show: true, on: this._mobileShowDatumLabels },
        'pin-legend': { show: true, on: this._mobilePinLegend },
        autopause: { show: true, on: this.autoPause },
        profiles: { show: profilesCount > 0, on: this.showProfiles, label: `Profiles (${profilesCount})` },
        targetcad: { show: hasMesh, on: this.showTargetCad },
        stepdiff: { show: hasDev, on: this.showStepDiff },
        diagnostics: { show: diagCount > 0, on: this.showDiagnostics, label: `Issues (${diagCount})` },
      };
      for (const [key, cfg] of Object.entries(states)) {
        const btn = this.mALayersEl.querySelector(`[data-m-a-toggle="${key}"]`);
        if (!btn) continue;
        btn.style.display = cfg.show ? '' : 'none';
        btn.classList.toggle('on', Boolean(cfg.on));
        btn.setAttribute('aria-pressed', String(Boolean(cfg.on)));
        if (cfg.label) {
          const span = btn.querySelector('span');
          if (span) span.textContent = cfg.label;
        }
      }
    }
    this._syncToolpathScopeChrome();

    // 5. Restored Color & Profile Legend
    if (this.mALegendEl) {
      this.mALegendEl.innerHTML = this._buildMobileLegendHtml(false);
    }
    if (this.mAProfilesEl) {
      const profiles = Array.isArray(setup?.profiles) ? setup.profiles : [];
      if (profiles.length > 0 && this.showProfiles) {
        const esc = (s) => String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;');
        const isDark = this.theme !== 'light';
        this.mAProfilesEl.innerHTML = profiles
          .map((p, idx) => {
            const col = this._profileColor(idx, isDark);
            const tag = p.kind === 'contour' ? '2D' : String(p.kind || 'od').toUpperCase();
            return `<button type="button" class="viz-m-prof-chip" data-m-a-prof="${esc(p.name)}" style="--prof-color:${col}"><i></i><span>${esc(p.name)}</span><small>${esc(tag)}</small></button>`;
          })
          .join('');
        this.mAProfilesEl.querySelectorAll('[data-m-a-prof]').forEach((chip) => {
          chip.addEventListener('click', () => {
            const prof = profiles.find((p) => p.name === chip.dataset.mAProf);
            if (prof) {
              this._setMobileSheet(null);
              this.onProfileClick(prof);
            }
          });
        });
      } else {
        this.mAProfilesEl.innerHTML = '';
      }
    }
  }

  _getSetupStepStats(setup, seg) {
    if (!setup || !Array.isArray(setup.segments) || setup.segments.length === 0) {
      return { ordinal: 0, total: 0 };
    }
    let map = this._setupStepStatsCache.get(setup);
    if (!map) {
      const order = [];
      const idxMap = new Map();
      for (const s of setup.segments) {
        const k = s?.step_index;
        if (k != null && !idxMap.has(k)) {
          order.push(k);
          idxMap.set(k, order.length);
        }
      }
      map = { idxMap, total: order.length };
      this._setupStepStatsCache.set(setup, map);
    }
    const ordinal = seg && seg.step_index != null ? (map.idxMap.get(seg.step_index) || seg.step_index) : 0;
    return { ordinal, total: map.total };
  }

  _syncMobileStepPill(setup, seg) {
    if (!this.mStepTxtEl || !this.mStepDotEl) return;
    if (!setup) {
      this.mStepTxtEl.textContent = 'No simulation';
      this.mStepDotEl.className = 'viz-m-step-dot is-idle';
      return;
    }
    if (!seg) {
      const opTag = (this.simulation?.setups?.length || 0) > 1 ? `Op${setup.setup_index} · ` : '';
      this.mStepTxtEl.textContent = `${opTag}Raw Stock`;
      this.mStepDotEl.className = 'viz-m-step-dot is-idle';
      return;
    }
    const stats = this._getSetupStepStats(setup, seg);
    const stepTag = stats.total > 0 ? `S${stats.ordinal}/${stats.total}` : `S${seg.step_index ?? 1}`;
    const title = seg.step_title || seg.op_kind || 'Cut';
    this.mStepTxtEl.textContent = `${stepTag} · ${title}`;
    let dotCls = 'viz-m-step-dot';
    if (seg.collision) dotCls += ' is-crash';
    else if (seg.kind === 'rapid') dotCls += ' is-rapid';
    else if (seg.kind === 'drill' || seg.kind === 'thread') dotCls += ' is-cycle';
    this.mStepDotEl.className = dotCls;
  }

  _resolveSheetCNcLine(setup, seg) {
    if (!setup || !seg) return null;
    if (this._activeHudGcodeMeta?.gcode_line > 0) {
      const ln = this._activeHudGcodeMeta.gcode_line;
      const raw = this._lookupGcodeLine(setup, ln);
      return {
        ...this._activeHudGcodeMeta,
        blockText: String(raw || '').trim(),
      };
    }
    const activeIdx = this._activeSegmentIndex(setup);
    const directLine = this._resolveActiveGcodeLine(setup, activeIdx);
    if (directLine > 0) {
      const programKey = this._resolveGcodeProgramKey(setup);
      const raw = this._lookupGcodeLine(setup, directLine);
      return {
        setup_index: setup.setup_index,
        program_key: programKey,
        gcode_line: directLine,
        blockText: String(raw || '').trim(),
      };
    }
    // Fallback in Plan mode: look up first matching NC line for this step in gcodeSimulation if available
    const gcSetup = this.gcodeSimulation?.setups?.find((s) => s.setup_index === setup.setup_index);
    if (gcSetup && Array.isArray(gcSetup.segments)) {
      const match = gcSetup.segments.find((s) => s.step_index === seg.step_index && Number(s.gcode_line) > 0);
      if (match) {
        const ln = Number(match.gcode_line);
        const programKey = this._resolveGcodeProgramKey(gcSetup);
        const raw = this._lookupGcodeLine(gcSetup, ln);
        return {
          setup_index: setup.setup_index,
          program_key: programKey,
          gcode_line: ln,
          blockText: String(raw || '').trim(),
        };
      }
    }
    return null;
  }

  _syncMobileSheetC() {
    if (!this.mSheetCEl) return;
    const esc = (s) => String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    const h = this._lastHudState || {};
    const setup = h.setup || this._activeSetup();
    const seg = h.seg || null;
    const pos = h.pos || seg?.to || [0, 0, 0];
    const extra5x = h.extra5x || null;
    const latheTs = h.latheTs || null;

    if (!setup || !seg) {
      if (this.mCStepTitleEl) {
        this.mCStepTitleEl.textContent = setup ? `${setup.title || `Op ${setup.setup_index}`} · Raw Stock` : 'No simulation loaded';
      }
      if (this.mCStepSubEl) {
        this.mCStepSubEl.textContent = setup ? 'Press Play or tap Next to step through operations' : 'Compile a ClearNC program to inspect steps';
      }
      if (this.mCCoordsEl) this.mCCoordsEl.innerHTML = '';
      if (this.mCRotaryEl) this.mCRotaryEl.style.display = 'none';
      if (this.mCNcCardEl) this.mCNcCardEl.style.display = 'none';
      this._activeSheetCNcMeta = null;
      if (this.mCModalsSecEl) this.mCModalsSecEl.hidden = true;
    } else {
      const stats = this._getSetupStepStats(setup, seg);
      const setupCount = this.simulation?.setups?.length || 0;
      const opTag = setupCount > 1 ? `Op ${setup.setup_index} · ` : '';
      const stepTag = stats.total > 0 ? `Step ${stats.ordinal} / ${stats.total}` : `Step ${seg.step_index ?? 1}`;
      if (this.mCStepTitleEl) {
        this.mCStepTitleEl.textContent = `${opTag}${stepTag} · ${seg.step_title || seg.op_kind}`;
      }
      const toolInfo = setup.tools?.[seg.tool_name];
      const toolMeta = toolInfo
        ? `${seg.tool_name}${toolInfo.dia_mm ? ` Ø${toolInfo.dia_mm}mm` : ''}`
        : (seg.tool_name || seg.op_kind || '');
      const kindLabel = seg.collision ? 'CRASH' : String(seg.kind || 'cut').toUpperCase();
      const kindCls = seg.collision ? ' is-crash' : seg.kind === 'rapid' ? ' is-rapid' : '';
      if (this.mCStepSubEl) {
        this.mCStepSubEl.innerHTML =
          `<span>${esc(toolMeta)} &middot; ${esc(String(seg.op_kind || '').toUpperCase())}</span>` +
          `<span class="viz-mc-kind-badge${kindCls}">${esc(kindLabel)}</span>`;
      }

      // Live Axis Coordinates
      const isLathe = this.simulation?.flavor === 'lathe';
      const isMill5 = Boolean(setup.mill5) || this.simulation?.flavor === 'mill_5axis' || this.simulation?.flavor === 'mill_turn';
      const isIntegrex = setup.mill5?.kinematics === 'integrex_mill_turn_bc';
      const wpName = extra5x?.workPlane || seg.work_plane || (seg.op_kind === 'sampled_5axis' ? 'RTCP 5-Axis' : this._activeWorkOffsetLabel(setup));
      const isTurn = isLathe || (isIntegrex && (String(wpName).toLowerCase().includes('turning') || [
        'face', 'turn_rough', 'turn_finish', 'groove', 'thread',
        'bore_rough', 'bore_finish', 'part_off', 'back_face', 'part_transfer',
      ].includes(seg.op_kind)));

      if (this.mCCoordsEl) {
        if (isTurn) {
          const dia = isLathe ? Math.abs(pos[0] * 2) : Math.hypot(pos[0], pos[1]) * 2;
          this.mCCoordsEl.classList.add('cols-2');
          this.mCCoordsEl.innerHTML =
            `<div class="viz-mc-coord-card"><span>&Oslash; DIA (mm)</span><strong>${dia.toFixed(2)}</strong></div>` +
            `<div class="viz-mc-coord-card is-z"><span>Z AXIS (mm)</span><strong>${Number(pos[2] || 0).toFixed(2)}</strong></div>`;
        } else {
          this.mCCoordsEl.classList.remove('cols-2');
          this.mCCoordsEl.innerHTML =
            `<div class="viz-mc-coord-card"><span>X AXIS</span><strong>${Number(pos[0] || 0).toFixed(2)}</strong></div>` +
            `<div class="viz-mc-coord-card"><span>Y AXIS</span><strong>${Number(pos[1] || 0).toFixed(2)}</strong></div>` +
            `<div class="viz-mc-coord-card is-z"><span>Z AXIS</span><strong>${Number(pos[2] || 0).toFixed(2)}</strong></div>`;
        }
      }

      // Rotary / Tailstock row
      if (this.mCRotaryEl) {
        if (isMill5) {
          const rot = extra5x?.rotary || seg.rotary_deg || [0, 0, 0];
          const kin = setup.mill5?.kinematics || (this.simulation?.flavor === 'mill_turn' ? 'integrex_mill_turn_bc' : 'trunnion_ac');
          const rotStr = kin === 'trunnion_ac'
            ? `A ${Number(rot[0] || 0).toFixed(1)}° · C ${Number(rot[2] || 0).toFixed(1)}°`
            : `B ${Number(rot[1] || 0).toFixed(1)}° · C ${Number(rot[2] || 0).toFixed(1)}°`;
          const viewNice = this.mill5View === 'part' ? 'Part View' : 'Machine View';
          this.mCRotaryEl.innerHTML = `<strong>${esc(rotStr)}</strong><span class="viz-mc-chip is-blue">${esc(wpName)}</span><span class="viz-mc-chip">${esc(viewNice)}</span>`;
          this.mCRotaryEl.style.display = 'flex';
        } else if (isLathe && latheTs) {
          const tsTxt = `Tailstock: ${String(latheTs.state || 'retracted').toUpperCase()}${Number.isFinite(latheTs.centerZ) ? ` · Z${latheTs.centerZ.toFixed(1)}mm` : ''}`;
          this.mCRotaryEl.innerHTML = `<span class="viz-mc-chip is-amber">${esc(tsTxt)}</span>`;
          this.mCRotaryEl.style.display = 'flex';
        } else {
          this.mCRotaryEl.style.display = 'none';
        }
      }

      // Executing NC Block card
      const ncMeta = this._resolveSheetCNcLine(setup, seg);
      this._activeSheetCNcMeta = ncMeta;
      if (this.mCNcCardEl && this.mCNcLblEl && this.mCNcCodeEl && this.mCNcJumpEl) {
        if (ncMeta && ncMeta.gcode_line > 0) {
          this.mCNcCardEl.style.display = 'flex';
          this.mCNcCardEl.disabled = false;
          this.mCNcLblEl.textContent = `Executing NC Block · Line ${ncMeta.gcode_line}`;
          this.mCNcCodeEl.textContent = ncMeta.blockText || `L${ncMeta.gcode_line}`;
          this.mCNcJumpEl.style.display = '';
        } else if (seg.source_line > 0) {
          this.mCNcCardEl.style.display = 'flex';
          this.mCNcCardEl.disabled = true;
          this.mCNcLblEl.textContent = `ClearNC Source · Line ${seg.source_line}`;
          this.mCNcCodeEl.textContent = 'Switch to G-Code or Compare in Layers for NC block trace';
          this.mCNcJumpEl.style.display = 'none';
        } else {
          this.mCNcCardEl.style.display = 'none';
        }
      }

      // Active CNC Modals & DTG
      const r = this._computeControllerReadout(setup, seg, pos);
      if (this.mCModalsSecEl && this.mCModalsChipsEl && this.mCDtgEl) {
        if (r) {
          this.mCModalsSecEl.hidden = false;
          const chips = [];
          if (r.workOffset) chips.push(`<span class="viz-mc-chip is-blue">${esc(r.workOffset)}</span>`);
          if (!isLathe) chips.push('<span class="viz-mc-chip">G17</span>');
          chips.push('<span class="viz-mc-chip">G90</span>');
          if (r.activeGCode) {
            const gCls = r.activeGCode === 'G00' ? ' is-amber' : ' is-blue';
            chips.push(`<span class="viz-mc-chip${gCls}">${esc(r.activeGCode)}</span>`);
          }
          if (r.g43H) chips.push(`<span class="viz-mc-chip">${esc(r.g43H)}</span>`);
          if (r.retractMode) chips.push(`<span class="viz-mc-chip">${esc(r.retractMode)}</span>`);
          if (r.toolCode) chips.push(`<span class="viz-mc-chip">${esc(r.toolCode)}</span>`);
          if (r.spindleRpm != null) chips.push(`<span class="viz-mc-chip is-green">M03 S${Math.round(r.spindleRpm)}</span>`);
          if (r.feedMmMin != null) {
            const fStr = r.feedUnit === 'mm/rev' ? r.feedMmMin.toFixed(2) : String(Math.round(r.feedMmMin));
            chips.push(`<span class="viz-mc-chip is-green">F${esc(fStr)}</span>`);
          }
          this.mCModalsChipsEl.innerHTML = chips.join('');

          const fmtD = (v) => {
            const n = Math.abs(v) < 0.0005 ? 0 : v;
            return `${n >= 0 ? '+' : ''}${n.toFixed(2)}`;
          };
          this.mCDtgEl.style.display = 'flex';
          this.mCDtgEl.innerHTML = r.mode === 'lathe'
            ? `<span>DTG (mm)</span><span>&Delta;&Oslash; ${fmtD(r.dtg.dia)} &middot; &Delta;Z ${fmtD(r.dtg.z)}</span>`
            : `<span>DTG (mm)</span><span>&Delta;X ${fmtD(r.dtg.x)} &middot; &Delta;Y ${fmtD(r.dtg.y)} &middot; &Delta;Z ${fmtD(r.dtg.z)}</span>`;
        } else {
          this.mCModalsSecEl.hidden = true;
        }
      }
    }

    // Setup Datum Handoff / Referencing Card
    if (this.mCHandoffSecEl && this.mCHandoffEl) {
      const ref = setup?.referencing || null;
      const handoff = setup?.mill?.handoff || null;
      if (ref && Array.isArray(ref.axes) && ref.axes.length > 0) {
        this.mCHandoffSecEl.hidden = false;
        const wo = ref.work_offset || setup?.mill?.work_offset || 'G54';
        const modeLbl = this._refPickupLabel(ref.pickup_mode || 'setup_datum');
        const resetBtn = this._focusedRefAxis
          ? `<button type="button" class="viz-mc-mini-btn" data-mc-ref-reset="1">Show All Axes</button>`
          : '';
        const rows = ref.axes.map((ax) => {
          const axKey = String(ax.axis || '').toLowerCase();
          const meta = this._refAxisMeta(axKey);
          const focused = this._focusedRefAxis === axKey ? ' is-focused' : '';
          return `<button type="button" class="viz-mc-ref-btn${focused}" data-mc-ref-axis="${esc(axKey)}">` +
            `<span><strong style="color:${meta.color}">${esc(meta.short)}</strong> &middot; ${esc(ax.chip || ax.label || meta.short)}</span>` +
            `<span style="color:var(--text-muted);font-size:10px;">${focused ? 'Focused' : 'Focus'}</span>` +
            `</button>`;
        }).join('');
        this.mCHandoffEl.innerHTML =
          `<div class="viz-mc-info-head"><span>${esc(wo)} &middot; ${esc(modeLbl)}</span>${resetBtn}</div>` +
          `<div class="viz-mc-ref-axes">${rows}</div>`;
      } else if (handoff) {
        this.mCHandoffSecEl.hidden = false;
        const wo = handoff.work_offset || 'G55';
        const note = handoff.flip_note || handoff.manual_note || handoff.manual_method || 'Confirm work offset before cutting.';
        this.mCHandoffEl.innerHTML =
          `<div class="viz-mc-info-head"><span>${esc(wo)} &middot; ${esc(handoff.mode || 'Manual Pickup')}</span></div>` +
          `<div>${esc(note)}</div>`;
      } else {
        this.mCHandoffSecEl.hidden = true;
      }
    }

    // Compare Deviation & STEP Match Breakdown
    if (this.mCCompareSecEl && this.mCCompareEl) {
      const isCompare = this.simSource === 'compare' && Boolean(this.gcodeSimulation) && Boolean(setup);
      const d = this.stepDeviation?.available ? this.stepDeviation : null;
      if (!isCompare && !d) {
        this.mCCompareSecEl.hidden = true;
      } else {
        this.mCCompareSecEl.hidden = false;
        const parts = [];
        if (isCompare) {
          const sc = this._getSetupCompare(setup);
          const gc = this.gcodeCompare;
          const maxDev = Number(sc?.max_deviation_mm ?? gc?.max_deviation_mm ?? this.gcodeVerification?.max_deviation_mm ?? 0);
          const divs = this._getSetupDivergences(setup);
          const hm = this._getCompareHeatmapData(setup);
          const status = divs.length > 0 ? `${divs.length} divergence${divs.length === 1 ? '' : 's'}` : 'MATCH';
          parts.push(
            `<div class="viz-mc-info-head">` +
              `<span>Plan vs G-Code: ${maxDev.toFixed(2)} mm &middot; ${esc(status)}</span>` +
              `<span style="display:flex;gap:5px;">` +
                (hm ? `<button type="button" class="viz-mc-mini-btn${this.showCompareHeatmap ? ' active' : ''}" data-mc-act="heatmap">Heatmap</button>` : '') +
                (divs.length > 0 ? `<button type="button" class="viz-mc-mini-btn" data-mc-act="next-div">Jump &rarr;</button>` : '') +
              `</span>` +
            `</div>` +
            (hm ? `<div>${hm.inTolPct.toFixed(1)}% In-Tol &middot; ${hm.excessPct.toFixed(1)}% Excess &middot; ${hm.overcutPct.toFixed(1)}% Overcut</div>` : '')
          );
        }
        if (d) {
          parts.push(
            `<div class="viz-mc-info-head">` +
              `<span>STEP Match: ${d.matchPct.toFixed(1)}%</span>` +
              `<span style="display:flex;gap:5px;">` +
                `<button type="button" class="viz-mc-mini-btn${this.showTargetCad ? ' active' : ''}" data-mc-act="step-overlay">Overlay</button>` +
                `<button type="button" class="viz-mc-mini-btn${this.showStepDiff ? ' active' : ''}" data-mc-act="step-diff">Diff</button>` +
              `</span>` +
            `</div>` +
            `<div>Matched: <strong>${d.matchPct.toFixed(1)}%</strong> &middot; Uncut: <strong>${d.uncutPct.toFixed(1)}%</strong> &middot; Overcut: <strong>${d.overcutPct.toFixed(1)}%</strong></div>`
          );
        }
        this.mCCompareEl.innerHTML = parts.join('');
      }
    }
  }

  resetView() {
    this.setCameraPreset('fit');
  }

  setMeasureActive(enabled) {
    const next = Boolean(enabled);
    if (this._measure) {
      this._measure.setActive(next);
    } else {
      this.showMeasure = next;
      this._updateChrome?.();
    }
    if (
      next &&
      this._exactSessionId > 0 &&
      (!this._exactFrame || this._exactFrameSetupIdx !== this.setupIdx || !this._exactFrame.features)
    ) {
      this._requestExactFrame({ includeFeatures: true });
    }
  }

  /**
   * Indicate whether the studio is asynchronously initializing a WASM exact 3D session so the
   * HUD readout honestly displays `Exact 3D · loading…` until the first exact frame arrives.
   */
  setExactSessionLoading(loading) {
    const next = Boolean(loading);
    if (this._exactSessionLoading === next) return;
    this._exactSessionLoading = next;
    this._syncExactReadoutBadge();
    this._syncMobileEngineChip();
  }

  /**
   * Clear any cached exact frame / STEP deviation frame belonging to a different setup and
   * immediately request the newly selected setup's exact frame on the dedicated exact worker.
   */
  _invalidateExactFrameForSetupSwitch() {
    if (this._exactFrame && this._exactFrameSetupIdx !== this.setupIdx) {
      this._exactFrame = null;
      this._exactFrameSetupIdx = -1;
      this._exactFrameKey = '';
      this._exactAppliedKey = '';
    } else if (this._exactFrameSetupIdx !== this.setupIdx) {
      this._exactAppliedKey = '';
    }
    if (this._exactPendingReq && this._exactPendingReq.setupIdx !== this.setupIdx) {
      this._exactPendingReq = null;
    }
    if (this._exactStepDevFrame && this._exactStepDevSetupIdx !== this.setupIdx) {
      this._exactStepDevFrame = null;
      this._exactStepDevSetupIdx = -1;
      this._exactStepDevKey = '';
      this._exactStepDevAppliedKey = '';
    } else if (this._exactStepDevSetupIdx !== this.setupIdx) {
      this._exactStepDevAppliedKey = '';
    }
    if (this._exactStepDevPendingReq && this._exactStepDevPendingReq.setupIdx !== this.setupIdx) {
      this._exactStepDevPendingReq = null;
    }
    this._exactFailState = null;
    this._glMeshKey = '';
    this._glOverlayKey = '';
    if (this.targetCadMesh && this.simulation) {
      this._recomputeStepDeviation();
    }
    if (this._exactClient && this._exactSessionId > 0) {
      this._requestExactFrame({ force: true });
      if (this.showStepDiff && this.targetCadMesh) {
        this._requestExactStepDeviation({ force: true });
      }
    }
    this._syncExactReadoutBadge();
    this._syncMobileEngineChip();
  }

  /* ===== UNIFIED EXACT PHYSICAL WASM FRAME STREAMING (v0.27.0) ===== */

  /**
   * Bind a stateful WASM exact geometry session for zero-copy 60fps binary frame streaming.
   * Cleanly tears down any previously bound session and immediately fetches the active frame.
   */
  setExactSession(wasmClient, sessionId) {
    const prevClient = this._exactClient;
    const prevSessionId = this._exactSessionId;
    const nextId = Number(sessionId) || 0;

    if (prevClient && prevSessionId > 0 && (prevClient !== wasmClient || prevSessionId !== nextId)) {
      try {
        prevClient.freeExactSession?.(prevSessionId);
      } catch (_e) { /* ignore */ }
    }

    this._exactGen += 1;
    this._exactAppliedReqId = 0;
    this._exactClient = wasmClient && nextId > 0 ? wasmClient : null;
    this._exactSessionId = this._exactClient ? nextId : 0;
    this._exactSessionLoading = false;
    this._exactFrame = null;
    this._exactFrameSetupIdx = -1;
    this._exactFrameKey = '';
    this._exactAppliedKey = '';
    this._exactInflight = false;
    this._exactInflightKey = '';
    this._exactInflightSince = 0;
    this._exactPendingReq = null;
    this._exactFailState = null;
    this._exactStepDevFrame = null;
    this._exactStepDevSetupIdx = -1;
    this._exactStepDevKey = '';
    this._exactStepDevAppliedKey = '';
    this._exactStepDevInflight = false;
    this._exactStepDevPendingReq = null;
    this._glMeshKey = '';

    if (this._exactClient && this._exactSessionId > 0) {
      this._syncStepOverlayChrome();
      this._requestExactFrame({ force: true });
      if (this.showStepDiff && this.targetCadMesh) {
        this._requestExactStepDeviation({ force: true });
      }
      this._syncExactReadoutBadge();
      this._syncMobileEngineChip();
    } else {
      this._syncStepOverlayChrome();
      this._syncExactReadoutBadge();
      this._syncMobileEngineChip();
    }
  }

  /**
   * Release the active WASM exact session, invalidate cached frames, and free GPU solid VBO contents.
   */
  clearExactSession({ free = true } = {}) {
    const client = this._exactClient;
    const sessionId = this._exactSessionId;
    this._exactGen += 1;
    this._exactAppliedReqId = 0;
    this._exactClient = null;
    this._exactSessionId = 0;
    this._exactSessionLoading = false;
    this._exactFrame = null;
    this._exactFrameSetupIdx = -1;
    this._exactFrameKey = '';
    this._exactAppliedKey = '';
    this._exactInflight = false;
    this._exactInflightKey = '';
    this._exactInflightSince = 0;
    this._exactPendingReq = null;
    this._exactFailState = null;
    this._exactStepDevFrame = null;
    this._exactStepDevSetupIdx = -1;
    this._exactStepDevKey = '';
    this._exactStepDevAppliedKey = '';
    this._exactStepDevInflight = false;
    this._exactStepDevPendingReq = null;
    this._glMeshKey = '';

    const gl = this.gl;
    if (gl && !(typeof gl.isContextLost === 'function' && gl.isContextLost())) {
      try {
        if (this._glVbo) {
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(0), gl.STATIC_DRAW);
        }
        if (this._glEdgeVbo) {
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(0), gl.STATIC_DRAW);
        }
      } catch (_e) { /* ignore */ }
    }
    this._glVertexCount = 0;
    this._glEdgeCount = 0;

    if (free && client && sessionId > 0) {
      try {
        client.freeExactSession?.(sessionId);
      } catch (_e) { /* ignore */ }
    }
    this._syncExactReadoutBadge();
    this._syncMobileEngineChip();
  }

  _parseExactBuffer(buf) {
    if (!buf) return null;
    if (typeof this._exactClient?.parseExactFrameBinary === 'function') {
      try {
        const parsed = this._exactClient.parseExactFrameBinary(buf);
        if (parsed && parsed.magic === EXACT_FRAME_MAGIC) return parsed;
      } catch (_e) { /* fall through to inline parser */ }
    }
    return parseExactFrameBinary(buf);
  }

  _buildExactFrameRequest({ includeFeatures = null } = {}) {
    if (!this._exactClient || this._exactSessionId <= 0) return null;
    const setup = this._activeSetup();
    if (!setup) return null;
    const segs = setup.segments || [];
    const total = segs.length;
    const fullCount = Math.floor(this.playPos);
    const segIdx = clamp(fullCount, 0, total);
    let frac = fullCount < total ? clamp(this.playPos - fullCount, 0, 1) : 0;
    if (this.playing && this.speed >= 8) {
      frac = 0;
    } else if (this.playing && frac > 0) {
      frac = Math.round(frac * 10) / 10;
    } else if (frac > 0) {
      frac = Math.round(frac * 20) / 20;
    }
    const wantFeatures = includeFeatures != null
      ? (includeFeatures ? 1 : 0)
      : (this.showMeasure ? 1 : 0);
    const setupIdx = this.setupIdx;
    const key = `${this._exactSessionId}:${setupIdx}:${segIdx}:${frac.toFixed(2)}:${wantFeatures}`;
    const reqId = ++this._exactFrameReqId;
    return {
      gen: this._exactGen,
      reqId,
      sessionId: this._exactSessionId,
      setupIdx,
      segIdx,
      frac,
      includeFeatures: wantFeatures,
      key,
    };
  }

  _isExactWatchdogOrResetError(err) {
    if (!err) return false;
    if (
      err.code === 'EXACT_WORKER_TIMEOUT' ||
      err.code === 'EXACT_WORKER_RESET' ||
      err.workerRespawned
    ) {
      return true;
    }
    const msg = String(err.message || err).toLowerCase();
    return msg.includes('timed out') || msg.includes('respawn') || msg.includes('terminated');
  }

  /**
   * Single-flight latest-frame coalescing evaluator for `evalExactFrame`.
   * Guarantees rapid scrubbing or high playback speeds never queue stale frames.
   */
  _requestExactFrame({ force = false, includeFeatures = null } = {}) {
    const req = this._buildExactFrameRequest({ includeFeatures });
    if (!req) return;
    if (force) {
      this._exactFailState = null;
    } else if (
      this._exactFailState &&
      this._exactFailState.key === req.key &&
      this._exactFailState.count >= 2 &&
      (Date.now() - this._exactFailState.at) < 30000
    ) {
      // Prevent runaway retry storms on the exact same failing frame during camera orbit;
      // switching setups, scrubbing playPos, or force:true clears this immediately.
      return;
    }
    if (!force && (req.key === this._exactAppliedKey || req.key === this._exactInflightKey)) {
      if (req.key === this._exactInflightKey) {
        this._exactPendingReq = null;
      }
      return;
    }
    if (this._exactInflight) {
      if (req.key === this._exactInflightKey) {
        this._exactPendingReq = null;
        return;
      }
      this._exactPendingReq = req;
      return;
    }
    this._dispatchExactFrame(req);
  }

  _dispatchExactFrame(req) {
    const client = this._exactClient;
    if (!client || typeof client.evalExactFrame !== 'function' || req.gen !== this._exactGen) {
      this._exactInflight = false;
      this._exactInflightKey = '';
      this._exactPendingReq = null;
      return;
    }
    this._exactInflight = true;
    this._exactInflightKey = req.key;
    this._exactInflightSince = Date.now();
    let p;
    try {
      p = client.evalExactFrame(req.sessionId, req.setupIdx, req.segIdx, req.frac, req.includeFeatures);
    } catch (err) {
      if (!err?._exactWarnLogged) {
        console.warn('[ClearNC Exact3D] evalExactFrame threw:', err?.message || err);
      }
      const pending = this._exactPendingReq;
      this._exactPendingReq = null;
      this._exactInflight = false;
      this._exactInflightKey = '';
      this._exactInflightSince = 0;
      const prevFail = this._exactFailState;
      this._exactFailState = {
        key: req.key,
        setupIdx: req.setupIdx,
        count: prevFail && prevFail.key === req.key ? prevFail.count + 1 : 1,
        isWatchdogOrReset: this._isExactWatchdogOrResetError(err),
        at: Date.now(),
      };
      if (
        pending &&
        pending.gen === this._exactGen &&
        pending.setupIdx === this.setupIdx &&
        pending.key !== this._exactAppliedKey &&
        pending.key !== req.key
      ) {
        this._exactFailState = null;
        this._dispatchExactFrame(pending);
      } else {
        this._syncExactReadoutBadge();
        this._syncMobileEngineChip();
      }
      return;
    }
    Promise.resolve(p).then(
      (rawBuf) => {
        if (req.gen !== this._exactGen) return;
        const pending = this._exactPendingReq;
        this._exactPendingReq = null;
        this._exactInflight = false;
        this._exactInflightKey = '';
        this._exactInflightSince = 0;

        let applied = false;
        const curExpected = this._buildExactFrameRequest();
        const isStaleSeg = Boolean(
          curExpected &&
          !this.playing &&
          (req.setupIdx !== curExpected.setupIdx || req.segIdx !== curExpected.segIdx)
        );
        const isOlderReq = req.reqId < this._exactAppliedReqId;
        if (req.setupIdx === this.setupIdx && rawBuf && !isStaleSeg && !isOlderReq) {
          const parsed = this._parseExactBuffer(rawBuf);
          if (parsed && parsed.triCount > 0) {
            this._exactFrame = parsed;
            this._exactFrameSetupIdx = req.setupIdx;
            this._exactFrameKey = req.key;
            this._exactAppliedKey = req.key;
            this._exactAppliedReqId = req.reqId;
            this._exactFailState = null;
            this._glMeshKey = '';
            if (this._pendingHighlightOpId > 0) {
              const pid = this._pendingHighlightOpId;
              this._pendingHighlightOpId = 0;
              const entry = this._getProvenanceEntry(pid, parsed.provenance);
              this._selectedOpId = pid;
              this._selectedPatchMode = 'op';
              this._selectedPatchSet = null;
              this._selectedProvEntry = entry || this._selectedProvEntry;
              if (this._selectedProvEntry) this._renderProvenancePill(this._selectedProvEntry);
            }
            applied = true;
          }
        }

        if (
          pending &&
          pending.gen === this._exactGen &&
          pending.setupIdx === this.setupIdx &&
          pending.key !== this._exactAppliedKey
        ) {
          this._dispatchExactFrame(pending);
        } else if (!applied && req.setupIdx !== this.setupIdx) {
          const curReq = this._buildExactFrameRequest();
          if (curReq && curReq.key !== this._exactAppliedKey) {
            this._dispatchExactFrame(curReq);
          }
        }

        if (applied) {
          this._lastTs = performance.now();
          this._syncExactReadoutBadge();
          this._syncMobileEngineChip();
          this.render();
        } else {
          this._syncExactReadoutBadge();
          this._syncMobileEngineChip();
        }
      },
      (err) => {
        if (req.gen !== this._exactGen) return;
        if (!err?._exactWarnLogged) {
          console.warn('[ClearNC Exact3D] evalExactFrame failed:', err?.message || err);
        }
        const pending = this._exactPendingReq;
        this._exactPendingReq = null;
        this._exactInflight = false;
        this._exactInflightKey = '';
        this._exactInflightSince = 0;
        if (this._exactAppliedKey === req.key) {
          this._exactAppliedKey = '';
        }
        const prevFail = this._exactFailState;
        this._exactFailState = {
          key: req.key,
          setupIdx: req.setupIdx,
          count: prevFail && prevFail.key === req.key ? prevFail.count + 1 : 1,
          isWatchdogOrReset: this._isExactWatchdogOrResetError(err),
          at: Date.now(),
        };
        if (
          pending &&
          pending.gen === this._exactGen &&
          pending.setupIdx === this.setupIdx &&
          pending.key !== this._exactAppliedKey &&
          pending.key !== req.key
        ) {
          this._exactFailState = null;
          this._dispatchExactFrame(pending);
        } else if (req.setupIdx !== this.setupIdx) {
          const curReq = this._buildExactFrameRequest();
          if (curReq && curReq.key !== this._exactAppliedKey && curReq.key !== req.key) {
            this._exactFailState = null;
            this._dispatchExactFrame(curReq);
          }
        }
        this._syncExactReadoutBadge();
        this._syncMobileEngineChip();
      }
    );
  }

  _getTargetCadMeshForSetup(setupIdx = this.setupIdx) {
    const mesh = this.targetCadMesh;
    if (!mesh) return null;
    if (
      setupIdx <= 0 ||
      this.simulation?.flavor !== 'mill_3axis' ||
      (mesh.frame && mesh.frame !== 'op1_datum')
    ) {
      return mesh;
    }
    if (!this._setupCadMeshCache) this._setupCadMeshCache = new WeakMap();
    let bySim = this._setupCadMeshCache.get(mesh);
    if (!bySim) {
      bySim = new WeakMap();
      this._setupCadMeshCache.set(mesh, bySim);
    }
    let bySetup = bySim.get(this.simulation);
    if (!bySetup) {
      bySetup = new Map();
      bySim.set(this.simulation, bySetup);
    }
    if (bySetup.has(setupIdx)) return bySetup.get(setupIdx);
    const transformed = transformCadMeshForSetup(mesh, this.simulation, setupIdx);
    bySetup.set(setupIdx, transformed);
    return transformed;
  }

  _getStepTrianglesForCurrentSetup() {
    const mesh = this._getTargetCadMeshForSetup(this.setupIdx);
    if (!mesh) return new Float32Array(0);
    const isLathe = this.simulation?.flavor === 'lathe';
    const axisMap =
      isLathe && mesh.coordinate_convention === 'lathe_op1_spindle_z'
        ? 'lathe_z_to_x'
        : 'identity';
    let byMap = this._stepTrisCache.get(mesh);
    if (!byMap) {
      byMap = new Map();
      this._stepTrisCache.set(mesh, byMap);
    }
    if (byMap.has(axisMap)) return byMap.get(axisMap);
    const tris = extractStepTrianglesFloat32(mesh, { axisMap });
    byMap.set(axisMap, tris);
    return tris;
  }

  /**
   * True 3D STEP signed-distance deviation evaluation across ALL setups (Op 1..Op 4, 5-axis, lathe)
   * via `wasmClient.computeExactStepDeviation`, with single-flight coalescing.
   */
  _requestExactStepDeviation({ force = false, tolMm = 0.15 } = {}) {
    if (!this.showStepDiff || !this.targetCadMesh) return;
    const client = this._exactClient;
    if (!client || this._exactSessionId <= 0 || typeof client.computeExactStepDeviation !== 'function') return;
    const setup = this._activeSetup();
    if (!setup) return;
    const stepTris = this._getStepTrianglesForCurrentSetup();
    if (!stepTris || stepTris.length < 9) return;

    const total = setup.segments?.length || 0;
    const segIdx = clamp(Math.floor(this.playPos), 0, total);
    const setupIdx = this.setupIdx;
    const key = `dev:${this._exactSessionId}:${setupIdx}:${segIdx}:${stepTris.length}:${tolMm}`;
    if (!force && key === this._exactStepDevAppliedKey) return;

    const req = {
      gen: this._exactGen,
      sessionId: this._exactSessionId,
      setupIdx,
      segIdx,
      stepTris,
      tolMm,
      key,
    };
    if (this._exactStepDevInflight) {
      this._exactStepDevPendingReq = req;
      return;
    }
    this._dispatchExactStepDeviation(req);
  }

  _dispatchExactStepDeviation(req) {
    const client = this._exactClient;
    if (!client || typeof client.computeExactStepDeviation !== 'function' || req.gen !== this._exactGen) {
      this._exactStepDevInflight = false;
      this._exactStepDevPendingReq = null;
      return;
    }
    this._exactStepDevInflight = true;
    let p;
    try {
      p = client.computeExactStepDeviation(req.sessionId, req.setupIdx, req.segIdx, req.stepTris, req.tolMm);
    } catch (_err) {
      this._exactStepDevInflight = false;
      this._exactStepDevPendingReq = null;
      return;
    }
    Promise.resolve(p).then(
      (rawBuf) => {
        if (req.gen !== this._exactGen) return;
        const pending = this._exactStepDevPendingReq;
        this._exactStepDevPendingReq = null;
        this._exactStepDevInflight = false;

        if (req.setupIdx === this.setupIdx && rawBuf) {
          const parsed = this._parseExactBuffer(rawBuf);
          if (parsed && parsed.triCount > 0) {
            this._exactStepDevFrame = parsed;
            this._exactStepDevSetupIdx = req.setupIdx;
            this._exactStepDevKey = req.key;
            this._exactStepDevAppliedKey = req.key;
            const summary = parseExactStepDeviationSummary(parsed, {
              toleranceMm: req.tolMm,
              setupIdx: req.setupIdx,
              flavor: this.simulation?.flavor || 'mill_3axis',
            });
            if (summary) {
              this.stepDeviation = summary;
              this._syncStepOverlayChrome();
              try {
                this.onStepDeviationChange(this.stepDeviation);
              } catch (_e) { /* ignore */ }
            }
            this._glMeshKey = '';
            this.render();
          }
        }

        if (
          pending &&
          pending.gen === this._exactGen &&
          pending.setupIdx === this.setupIdx &&
          pending.key !== this._exactStepDevAppliedKey
        ) {
          this._dispatchExactStepDeviation(pending);
        }
      },
      () => {
        if (req.gen !== this._exactGen) return;
        const pending = this._exactStepDevPendingReq;
        this._exactStepDevPendingReq = null;
        this._exactStepDevInflight = false;
        if (
          pending &&
          pending.gen === this._exactGen &&
          pending.setupIdx === this.setupIdx &&
          pending.key !== this._exactStepDevAppliedKey &&
          pending.key !== req.key
        ) {
          this._dispatchExactStepDeviation(pending);
        }
      }
    );
  }

  _syncExactFrameIfNeeded() {
    if (this._exactFrame && this._exactFrameSetupIdx !== this.setupIdx) {
      this._exactFrame = null;
      this._exactFrameSetupIdx = -1;
      this._exactFrameKey = '';
      this._exactAppliedKey = '';
    }
    if (this._exactPendingReq && this._exactPendingReq.setupIdx !== this.setupIdx) {
      this._exactPendingReq = null;
    }
    if (this._exactStepDevFrame && this._exactStepDevSetupIdx !== this.setupIdx) {
      this._exactStepDevFrame = null;
      this._exactStepDevSetupIdx = -1;
      this._exactStepDevKey = '';
      this._exactStepDevAppliedKey = '';
    }
    if (this._exactStepDevPendingReq && this._exactStepDevPendingReq.setupIdx !== this.setupIdx) {
      this._exactStepDevPendingReq = null;
    }
    if (!this._exactClient || this._exactSessionId <= 0) return;
    this._requestExactFrame();
    if (this.showStepDiff && this.targetCadMesh) {
      this._requestExactStepDeviation();
    }
  }

  _hasActiveExactStepDevFrameFor(setupIdx) {
    return Boolean(
      this.showStepDiff &&
      this._exactStepDevFrame &&
      this._exactStepDevFrame.triCount > 0 &&
      this._exactStepDevSetupIdx === setupIdx
    );
  }

  _hasActiveExactFrameFor(setupIdx, { requireLathe = false } = {}) {
    if (!this._exactFrame || this._exactFrame.triCount <= 0 || this._exactFrameSetupIdx !== setupIdx) {
      return false;
    }
    if (requireLathe && !(this._exactFrame.flags & EXACT_FRAME_FLAG_LATHE)) {
      return false;
    }
    return true;
  }

  _getActiveExactRenderFrame(setupIdx, { requireLathe = false } = {}) {
    if (this._hasActiveExactStepDevFrameFor(setupIdx)) {
      if (!requireLathe || (this._exactStepDevFrame.flags & EXACT_FRAME_FLAG_LATHE)) {
        return { frame: this._exactStepDevFrame, key: this._exactStepDevKey, isDeviation: true };
      }
    }
    if (this._hasActiveExactFrameFor(setupIdx, { requireLathe })) {
      return { frame: this._exactFrame, key: this._exactFrameKey, isDeviation: false };
    }
    return null;
  }

  _formatExactReadout({ is3D = true, isMill5 = false, kinLabel = '', viewLabel = '' } = {}) {
    const isLathe = this.simulation?.flavor === 'lathe';
    const active = this._getActiveExactRenderFrame(this.setupIdx, { requireLathe: isLathe && this.latheView === '3d' });
    const vol = active?.frame?.volumeCm3;
    const isExactLoading = Boolean(
      this._exactSessionLoading ||
      (this._exactSessionId > 0 && (this._exactInflight || this._exactPendingReq))
    );
    let base;
    if (!is3D) {
      base = 'Exact 2D · 1 µm';
    } else if (active?.frame) {
      const updating = this._exactSessionId > 0 && (this._exactInflight || this._exactPendingReq);
      if (updating) {
        base = Number.isFinite(vol) && vol > 0 ? `Exact 3D · ${vol.toFixed(2)} cm³ · updating…` : 'Exact 3D · updating…';
      } else {
        base = Number.isFinite(vol) && vol > 0 ? `Exact 3D · ${vol.toFixed(2)} cm³` : 'Exact 3D';
      }
    } else if (this._exactSessionId > 0 || isExactLoading) {
      base = 'Exact 3D · loading…';
    } else {
      base = 'Raw Stock · Preview';
    }
    if (is3D && isMill5 && kinLabel) {
      return `${base} · ${kinLabel} · ${viewLabel}`;
    }
    return base;
  }

  _syncExactReadoutBadge() {
    if (!this.hudHintEl || this._mobileMode || this.showMeasure) return;
    const sim = this.simulation;
    const setup = this._activeSetup();
    const isLathe = sim?.flavor === 'lathe';
    const isMill5 = Boolean(setup?.mill5) || sim?.flavor === 'mill_5axis' || sim?.flavor === 'mill_turn';
    const is3D = !isLathe || this.latheView === '3d';
    const kinLabel = setup?.mill5?.kinematics === 'integrex_mill_turn_bc'
      ? 'INTEGREX i-200ST'
      : setup?.mill5?.kinematics === 'head_table_bc'
        ? 'Head-Table B/C'
        : setup?.mill5?.kinematics === 'trunnion_bc'
          ? 'Trunnion B/C'
          : 'Trunnion A/C';
    const viewLabel = this.mill5View === 'part' ? 'Part View' : 'Machine View';
    const prefix = this._formatExactReadout({ is3D, isMill5, kinLabel, viewLabel });
    this.hudHintEl.textContent = is3D
      ? `${prefix} · Drag orbit · Shift+Drag pan · Scroll zoom`
      : `${prefix} · Drag pan · Scroll zoom`;
  }

  stop() {
    this.pause({ silent: true });
    this.playPos = 0;
    this._confirmedCheckpoints.clear();
    this._activeCheckpointSegIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._pendingNextSetupIdx = -1;
    this._glMeshKey = '';
    this._glFixtureKey = '';
    if (this.scrubberEl) this.scrubberEl.value = '0';
    this._syncCheckpointPanel?.();
    this._requestExactFrame({ force: true });
    this._notifyCurrentStep?.();
    this._syncMobileEngineChip();
    this.render();
  }

  reset() {
    this.stop();
  }

  /* ===== BIDIRECTIONAL SURFACE <-> CODE PROVENANCE (v0.29.49) ===== */

  setAllowTargetStepCodeLink(allowed) {
    this._allowTargetStepCodeLink = Boolean(allowed);
  }

  clearSurfaceSelection() {
    this._selectedOpId = 0;
    this._selectedPatchSet = null;
    this._selectedProvEntry = null;
    this._glMeshKey = '';
    if (this.provPillEl) this.provPillEl.style.display = 'none';
    this.render();
  }

  _getProvenanceEntry(opId, provList) {
    if (!Array.isArray(provList)) return null;
    for (let i = 0; i < provList.length; i++) {
      if ((provList[i]?.id >>> 0) === (opId >>> 0)) return provList[i];
    }
    return null;
  }

  _resolveOpEndSeg(entry) {
    if (!entry) return -1;
    if (Number.isFinite(Number(entry.end_seg)) && Number(entry.end_seg) >= 0) {
      return Number(entry.end_seg);
    }
    // Graceful fallback if loaded CNCE frame lacks end_seg: match active setup segments by line or step title
    const setup = this._activeSetup();
    const segs = setup?.segments || [];
    let last = -1;
    for (let i = 0; i < segs.length; i++) {
      const s = segs[i];
      if (!s) continue;
      if (entry.line > 0 && s.source_line >= entry.line && s.source_line <= (entry.end_line >= entry.line ? entry.end_line : entry.line)) {
        last = i + 1;
      } else if (last < 0 && entry.step && s.step_title === entry.step) {
        last = i + 1;
      }
    }
    return last;
  }

  _countOpTris(triOpIds, opId) {
    if (!triOpIds || !(opId > 0)) return 0;
    let cnt = 0;
    for (let i = 0; i < triOpIds.length; i++) {
      if ((triOpIds[i] >>> 0) === (opId >>> 0)) cnt++;
    }
    return cnt;
  }

  _renderProvenancePill(entry, customMsg = '') {
    const el = this.provPillEl;
    if (!el) return;
    if (!entry && !customMsg) {
      el.style.display = 'none';
      return;
    }
    const esc = (s) => String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    if (customMsg) {
      el.innerHTML = `<span class="viz-prov-text">${esc(customMsg)}</span><button type="button" class="viz-prov-close" data-prov-act="clear">&times;</button>`;
      el.style.display = 'inline-flex';
      el.querySelector('[data-prov-act="clear"]')?.addEventListener('click', () => this.clearSurfaceSelection());
      return;
    }
    const activeFrame = this._getActiveExactRenderFrame(this.setupIdx)?.frame || null;
    const triHits = this._countOpTris(activeFrame?.triOpIds, entry.id);
    const endSeg = this._resolveOpEndSeg(entry);
    const totalSegs = this._activeSetup()?.segments?.length || 0;
    const overwritten = entry.id > 0 && activeFrame?.triOpIds && triHits === 0;
    const ln = entry.line > 0 ? `Line ${entry.line}` : 'Stock';
    const stepPart = entry.step ? ` · ${entry.step}` : '';
    const toolPart = entry.tool ? ` · ${entry.tool}` : '';
    const text = overwritten
      ? `Surfaces overwritten by later cuts (${ln}${stepPart})`
      : `${ln}${stepPart}${toolPart}`;
    const mode = this._selectedPatchMode;
    const canJumpSeg = endSeg >= 0 && totalSegs > 0;
    el.innerHTML =
      `<span class="viz-prov-text">${esc(text)}</span>` +
      (canJumpSeg ? `<button type="button" class="viz-prov-btn active" data-prov-act="view-step" title="Jump timeline to Move ${endSeg} right when this operation finished">View at Step (${endSeg})</button>` : '') +
      (!overwritten ? `<button type="button" class="viz-prov-btn${mode === 'patch' ? ' active' : ''}" data-prov-act="patch" title="Highlight connected face patch">Patch</button>` : '') +
      (!overwritten ? `<button type="button" class="viz-prov-btn${mode === 'op' ? ' active' : ''}" data-prov-act="op" title="Highlight all faces from this operation">All Op</button>` : '') +
      `<button type="button" class="viz-prov-close" data-prov-act="clear" title="Clear selection (Esc)">&times;</button>`;
    el.style.display = 'inline-flex';
    el.querySelector('[data-prov-act="clear"]')?.addEventListener('click', () => this.clearSurfaceSelection());
    el.querySelector('[data-prov-act="view-step"]')?.addEventListener('click', () => {
      if (endSeg >= 0) {
        this._pendingHighlightOpId = entry.id >>> 0;
        this._selectedProvEntry = entry;
        this.jumpToMove(endSeg);
      }
    });
    el.querySelector('[data-prov-act="patch"]')?.addEventListener('click', () => {
      this._selectedPatchMode = 'patch';
      this._glMeshKey = '';
      this._renderProvenancePill(entry);
      this.render();
    });
    el.querySelector('[data-prov-act="op"]')?.addEventListener('click', () => {
      this._selectedPatchMode = 'op';
      this._glMeshKey = '';
      this._renderProvenancePill(entry);
      this.render();
    });
  }

  _pickRayTriangle(triData, mx, my) {
    const cam = this._lastGlCam;
    if (!cam || !triData || triData.length < 27 || !cam.scale) return null;
    const { cx, cy, cz, cosY, sinY, cosP, sinP, centerX, centerY, scale } = cam;
    const partRot = cam.partRot || IDENTITY_MAT3;
    const partPivot = cam.partPivot || [0, 0, 0];

    const sx = (mx - centerX) / scale;
    const sy = -(my - centerY) / scale;
    const pickTriCount = Math.floor(triData.length / 27);
    let bestDepth = -Infinity;
    let bestTri = -1;
    let bestPt = null;

    for (let ti = 0; ti < pickTriCount; ti++) {
      const b = ti * 27;
      let p0 = [triData[b], triData[b + 1], triData[b + 2]];
      let p1 = [triData[b + 9], triData[b + 10], triData[b + 11]];
      let p2 = [triData[b + 18], triData[b + 19], triData[b + 20]];
      if (partRot !== IDENTITY_MAT3) {
        p0 = transformPointMat3(partRot, partPivot, p0[0], p0[1], p0[2]);
        p1 = transformPointMat3(partRot, partPivot, p1[0], p1[1], p1[2]);
        p2 = transformPointMat3(partRot, partPivot, p2[0], p2[1], p2[2]);
      }
      const proj = (p) => {
        const rx = p[0] - cx, ry = p[1] - cy, rz = p[2] - cz;
        const x1 = rx * cosY - ry * sinY;
        const y1 = rx * sinY + ry * cosY;
        return [x1, y1 * sinP + rz * cosP, y1 * cosP - rz * sinP];
      };
      const a = proj(p0), c = proj(p1), d = proj(p2);
      if (sx < Math.min(a[0], c[0], d[0]) || sx > Math.max(a[0], c[0], d[0])) continue;
      if (sy < Math.min(a[1], c[1], d[1]) || sy > Math.max(a[1], c[1], d[1])) continue;
      const v0x = c[0] - a[0], v0y = c[1] - a[1];
      const v1x = d[0] - a[0], v1y = d[1] - a[1];
      const v2x = sx - a[0], v2y = sy - a[1];
      const den = v0x * v1y - v1x * v0y;
      if (Math.abs(den) < 1e-9) continue;
      const inv = 1.0 / den;
      const u = (v2x * v1y - v1x * v2y) * inv;
      const v = (v0x * v2y - v2x * v0y) * inv;
      if (u >= -1e-5 && v >= -1e-5 && u + v <= 1.00001) {
        const w = 1 - u - v;
        const depth = w * a[2] + u * c[2] + v * d[2];
        if (depth > bestDepth) {
          bestDepth = depth;
          bestTri = ti;
          bestPt = [
            w * triData[b] + u * triData[b + 9] + v * triData[b + 18],
            w * triData[b + 1] + u * triData[b + 10] + v * triData[b + 19],
            w * triData[b + 2] + u * triData[b + 11] + v * triData[b + 20],
          ];
        }
      }
    }
    return bestTri >= 0 ? { triIdx: bestTri, point: bestPt } : null;
  }

  _collectConnectedOpPatch(triData, triOpIds, seedTri) {
    const targetOp = triOpIds[seedTri];
    const triCount = Math.floor(triData.length / 27);
    const keyOf = (x, y, z) => `${Math.round(x * 200)},${Math.round(y * 200)},${Math.round(z * 200)}`;
    const byVert = new Map();
    for (let ti = 0; ti < triCount; ti++) {
      if (triOpIds[ti] !== targetOp) continue;
      const b = ti * 27;
      for (let v = 0; v < 3; v++) {
        const k = keyOf(triData[b + v * 9], triData[b + v * 9 + 1], triData[b + v * 9 + 2]);
        let list = byVert.get(k);
        if (!list) { list = []; byVert.set(k, list); }
        list.push(ti);
      }
    }
    const visited = new Set([seedTri]);
    const queue = [seedTri];
    while (queue.length > 0) {
      const cur = queue.pop();
      const b = cur * 27;
      for (let v = 0; v < 3; v++) {
        const k = keyOf(triData[b + v * 9], triData[b + v * 9 + 1], triData[b + v * 9 + 2]);
        const list = byVert.get(k);
        if (!list) continue;
        for (let i = 0; i < list.length; i++) {
          const nb = list[i];
          if (!visited.has(nb)) {
            visited.add(nb);
            queue.push(nb);
          }
        }
      }
    }
    return visited;
  }

  _applySelectedTintToTriData(srcTriData, triOpIds) {
    if (!this._selectedOpId || !triOpIds) return srcTriData;
    const out = new Float32Array(srcTriData.length);
    out.set(srcTriData);
    const usePatch = this._selectedPatchMode === 'patch' && this._selectedPatchSet;
    const triCount = Math.min(triOpIds.length, Math.floor(out.length / 27));
    for (let ti = 0; ti < triCount; ti++) {
      const hit = usePatch ? this._selectedPatchSet.has(ti) : (triOpIds[ti] === this._selectedOpId);
      if (!hit) continue;
      const b = ti * 27;
      for (let v = 0; v < 3; v++) {
        out[b + v * 9 + 6] = 0.98;
        out[b + v * 9 + 7] = 0.72;
        out[b + v * 9 + 8] = 0.14;
      }
    }
    return out;
  }

  _handleSurfaceClick(mx, my, { doubleClick = false } = {}) {
    const active = this._getActiveExactRenderFrame(this.setupIdx);
    const machFrame = active?.frame || null;
    const machTris = machFrame?.triData || null;
    const triOpIds = machFrame?.triOpIds || null;
    const provList = machFrame?.provenance || null;

    // Gated Target STEP -> Code (#118: ONLY when loaded program was generated by Design2CNC!)
    if (this._uStepAlignedBuf?.triCount > 0 && this._uStepMode === 'target') {
      if (!this._allowTargetStepCodeLink) return;
      const tHit = this._pickRayTriangle(this._uStepAlignedBuf.triData, mx, my);
      if (!tHit) {
        this.clearSurfaceSelection();
        return;
      }
      if (!machTris || !triOpIds) {
        this._renderProvenancePill(null, 'Jump to End to link Target STEP surface to code.');
        return;
      }
      const near = findNearestMachinedTri(machTris, tHit.point, 2.0);
      if (!near) {
        const hitFaceId = this._uStepMesh?.triFaceIds?.[tHit.triIdx];
        const faceHint = hitFaceId != null && this._uStepMesh?.engine === 'solidcore-wasm'
          ? ` (CAD face #${hitFaceId})`
          : '';
        this._renderProvenancePill(null, `Uncut / missing target surface (> 2.0 mm)${faceHint}`);
        return;
      }
      const opId = triOpIds[near.triIdx] >>> 0;
      const entry = this._getProvenanceEntry(opId, provList);
      this._selectedOpId = opId;
      this._selectedPatchMode = 'op';
      this._selectedPatchSet = null;
      this._selectedProvEntry = entry;
      this._glMeshKey = '';
      this._renderProvenancePill(entry);
      if (entry && this.onSurfaceSelect) this.onSurfaceSelect(entry);
      this.render();
      return;
    }

    if (!machTris || !triOpIds || !provList) return;
    const hit = this._pickRayTriangle(machTris, mx, my);
    if (!hit) {
      if (this._selectedOpId > 0) this.clearSurfaceSelection();
      return;
    }
    const opId = triOpIds[hit.triIdx] >>> 0;
    const entry = this._getProvenanceEntry(opId, provList);
    this._selectedOpId = opId;
    this._selectedPatchMode = doubleClick ? 'op' : 'patch';
    this._selectedPatchSet = doubleClick ? null : this._collectConnectedOpPatch(machTris, triOpIds, hit.triIdx);
    this._selectedProvEntry = entry;
    this._glMeshKey = '';
    this._renderProvenancePill(entry);
    if (entry && this.onSurfaceSelect) this.onSurfaceSelect(entry);
    this.render();
  }

  /**
   * Bidirectional Code -> 3D: highlight all surfaces created by the operation covering `lineNum`.
   */
  highlightOpByLine(lineNum) {
    const active = this._getActiveExactRenderFrame(this.setupIdx);
    const provList = active?.frame?.provenance || null;
    if (!Array.isArray(provList) || !(lineNum > 0)) return false;
    let best = null;
    let bestSpan = Infinity;
    for (let i = 0; i < provList.length; i++) {
      const e = provList[i];
      if (!e || !(e.id > 0) || !(e.line > 0)) continue;
      const end = e.end_line >= e.line ? e.end_line : e.line;
      if (lineNum >= e.line && lineNum <= end) {
        const span = end - e.line;
        if (span < bestSpan) { bestSpan = span; best = e; }
      }
    }
    if (!best) return false;
    const endSeg = this._resolveOpEndSeg(best);
    if (this._followCursorTimeline && endSeg >= 0 && Math.floor(this.playPos) !== endSeg) {
      this._pendingHighlightOpId = best.id >>> 0;
      this._selectedProvEntry = best;
      this.jumpToMove(endSeg);
      return true;
    }
    if (this._selectedOpId === best.id && this._selectedPatchMode === 'op') return true;
    this._selectedOpId = best.id;
    this._selectedPatchMode = 'op';
    this._selectedPatchSet = null;
    this._selectedProvEntry = best;
    this._glMeshKey = '';
    this._renderProvenancePill(best);
    this.render();
    return true;
  }

  /* ===== UPLOAD TARGET STEP & 3D VISUAL DIFF (v0.29.49) ===== */

  _getCurrentMachinedTriData() {
    const active = this._getActiveExactRenderFrame(this.setupIdx);
    if (active?.frame?.triData && active.frame.triData.length >= 27) {
      return active.frame.triData;
    }
    return null;
  }

  openCompareStepPicker() {
    if (this._uStepMesh) {
      if (this.uDiffPanelEl) {
        this.uDiffPanelEl.style.display = this.uDiffPanelEl.style.display === 'none' ? 'flex' : 'none';
      }
      return;
    }
    this.compareStepInputEl?.click();
  }

  async loadUploadedStepFile(file) {
    if (!file) return;
    const gen = ++this._uStepGen;
    this._uStepName = file.name || 'target.step';
    this._uStepBusy = true;
    this.compareStepBtnEl?.classList.add('active');
    this._renderUploadedStepDiffHud('Tessellating STEP (SolidCore B-Rep)…');
    try {
      await new Promise((r) => setTimeout(r, 16));
      const bytes = new Uint8Array(await file.arrayBuffer());
      if (gen !== this._uStepGen) return;
      const mesh = await tessellateStepWithSolidcoreWasm(bytes);
      if (gen !== this._uStepGen) return;
      if (!mesh || mesh.triCount === 0) {
        this._uStepBusy = false;
        this._renderUploadedStepDiffHud('No solid faces found in STEP file.');
        return;
      }
      this._uStepMesh = mesh;
      this._uStepSourceKey = '';
      this._uStepDiffResult = null;
      this._uStepAlignedBuf = null;
      this._runAutoAlignPreviewOnly();
    } catch (err) {
      if (gen !== this._uStepGen) return;
      this._uStepBusy = false;
      this._renderUploadedStepDiffHud(`Error: ${err?.message || err}`);
    }
  }

  clearUploadedStepDiff() {
    this._uStepGen += 1;
    this._uStepMesh = null;
    this._uStepName = '';
    this._uStepAlignedBuf = null;
    this._uStepDiffResult = null;
    this._uStepBusy = false;
    this._uStepAlignDirty = false;
    this._uStepSourceKey = '';
    this._glMeshKey = '';
    this._glOverlayKey = '';
    this.compareStepBtnEl?.classList.remove('active');
    if (this.uDiffPanelEl) this.uDiffPanelEl.style.display = 'none';
    this.render();
  }

  _uStepAlignKey() {
    const al = this._uStepAlign || {};
    return [
      al.axisMap || '+Z',
      al.flip ? 1 : 0,
      Number(al.rotXDeg || 0).toFixed(1),
      Number(al.rotYDeg || 0).toFixed(1),
      Number(al.yawDeg || 0).toFixed(2),
      Number(al.dxMm || 0).toFixed(2),
      Number(al.dyMm || 0).toFixed(2),
      Number(al.dzMm || 0).toFixed(2),
    ].join(':');
  }

  _runAutoAlignPreviewOnly() {
    if (!this._uStepMesh) return;
    const machTris = this._getCurrentMachinedTriData();
    if (machTris && machTris.length >= 27) {
      this._uStepAlign = autoAlignStepMesh(this._uStepMesh, machTris);
    }
    if (this._uStepMode === 'heatmap') this._uStepMode = 'overlay';
    this._uStepAlignDirty = true;
    this._uStepBusy = false;
    this._applyManualAlignLive();
    this._renderUploadedStepDiffHud('');
  }

  _syncDirtyIndicatorsInPlace() {
    const el = this.uDiffPanelEl;
    if (!el) return;
    const okBtn = el.querySelector('[data-udiff-act="confirm-compare"]');
    if (okBtn) {
      okBtn.classList.toggle('dirty', Boolean(this._uStepAlignDirty));
      okBtn.textContent = this._uStepAlignDirty ? 'OK · Compare' : 'Re-Compare';
    }
    const statusEl = el.querySelector('.viz-udiff-status');
    if (statusEl && this._uStepAlignDirty && !this._uStepBusy) {
      statusEl.textContent = 'Adjust alignment, then click OK · Compare';
    } else if (!statusEl && this._uStepAlignDirty && !this._uStepBusy) {
      const hdr = el.querySelector('.viz-udiff-hdr');
      if (hdr) {
        const div = document.createElement('div');
        div.className = 'viz-udiff-status';
        div.textContent = 'Adjust alignment, then click OK · Compare';
        hdr.insertAdjacentElement('afterend', div);
      }
    }
  }

  _applyManualAlignLive({ recenterZMode = null, recenterXY = false } = {}) {
    if (!this._uStepMesh) return;
    const machTris = this._getCurrentMachinedTriData();
    if ((recenterZMode || recenterXY) && machTris && machTris.length >= 27) {
      const snapped = computeAlignedSnapOffsets(this._uStepMesh, machTris, this._uStepAlign, recenterZMode || 'auto');
      if (recenterXY || recenterZMode) {
        if (recenterXY || recenterZMode === 'auto') {
          this._uStepAlign.dxMm = snapped.dxMm;
          this._uStepAlign.dyMm = snapped.dyMm;
        }
        if (recenterZMode) {
          this._uStepAlign.dzMm = snapped.dzMm;
        }
      }
    }
    this._uStepAlignDirty = true;
    // Keep target ghost visible while aligning so user sees both parts moving smoothly at 60 FPS
    if (this._uStepMode === 'heatmap') {
      this._uStepMode = 'overlay';
    }
    const isDark = this.theme !== 'light';
    this._uStepAlignedBuf = buildAlignedTargetBuffers(this._uStepMesh, this._uStepAlign, {
      faceColor: isDark ? [0.16, 0.80, 0.94] : [0.05, 0.54, 0.72],
      edgeColor: isDark ? [0.22, 0.95, 0.98] : [0.02, 0.44, 0.64],
    });
    this._glOverlayKey = '';
    this._glMeshKey = '';
    this._syncDirtyIndicatorsInPlace();
    this.render();
  }

  async _recomputeUploadedStepDiff({ autoAlign = false, gen = ++this._uStepGen } = {}) {
    if (!this._uStepMesh) return;
    const machTris = this._getCurrentMachinedTriData();
    this._uStepBusy = true;
    this._renderUploadedStepDiffHud(autoAlign ? 'Auto-aligning & comparing…' : 'Comparing…');
    await new Promise((r) => setTimeout(r, 16));
    if (gen !== this._uStepGen || !this._uStepMesh) return;

    if (autoAlign && machTris) {
      this._uStepAlign = autoAlignStepMesh(this._uStepMesh, machTris);
    }
    const isDark = this.theme !== 'light';
    const aligned = buildAlignedTargetBuffers(this._uStepMesh, this._uStepAlign, {
      faceColor: isDark ? [0.16, 0.80, 0.94] : [0.05, 0.54, 0.72],
      edgeColor: isDark ? [0.22, 0.95, 0.98] : [0.02, 0.44, 0.64],
    });
    this._uStepAlignedBuf = aligned;
    if (machTris && machTris.length >= 27) {
      const activeFrame = this._getActiveExactRenderFrame(this.setupIdx)?.frame || null;
      this._uStepDiffResult = computeStepDiff(aligned.triData, machTris, {
        tolMm: this._uStepTolMm,
        triOpIds: activeFrame?.triOpIds || null,
        provenance: activeFrame?.provenance || null,
      });
      this._uStepSourceKey = this._exactFrameKey || 'live';
    } else {
      this._uStepDiffResult = null;
    }
    this._uStepBusy = false;
    this._uStepAlignDirty = false;
    if (this._uStepMode === 'overlay') this._uStepMode = 'both';
    this._glMeshKey = '';
    this._glOverlayKey = '';
    this._renderUploadedStepDiffHud('');
    this.render();
  }

  _renderUploadedStepDiffHud(statusMsg = '') {
    const el = this.uDiffPanelEl;
    if (!el) return;
    el.style.display = 'flex';
    const esc = (s) => String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    const d = this._uStepDiffResult;
    const al = this._uStepAlign || { axisMap: '+Z', flip: false, rotXDeg: 0, rotYDeg: 0, yawDeg: 0, dxMm: 0, dyMm: 0, dzMm: 0 };
    const mode = this._uStepMode;
    const hasMach = Boolean(this._getCurrentMachinedTriData());
    const statusText = statusMsg || (!hasMach && this._uStepMesh
      ? 'Jump to End or Play to diff against solid.'
      : (this._uStepAlignDirty
        ? 'Adjust alignment, then click OK · Compare'
        : (al.rawStock ? 'Raw stock active — jump to End to diff cuts.' : '')));

    el.innerHTML = `
      <div class="viz-udiff-hdr">
        <span class="viz-udiff-title" title="${esc(this._uStepName)}">STEP: ${esc(this._uStepName)}</span>
        <button type="button" class="viz-udiff-close" data-udiff-act="clear" title="Clear uploaded STEP diff">&times;</button>
      </div>
      ${statusText ? `<div class="viz-udiff-status">${esc(statusText)}</div>` : ''}
      <button type="button" class="viz-udiff-ok-btn${this._uStepAlignDirty ? ' dirty' : ''}" data-udiff-act="confirm-compare">${this._uStepAlignDirty ? 'OK · Compare' : 'Re-Compare'}</button>
      <div class="viz-udiff-seg">
        ${['heatmap', 'overlay', 'both', 'target'].map((m) => `<button type="button" class="viz-udiff-btn${mode === m ? ' active' : ''}" data-udiff-mode="${m}">${m[0].toUpperCase() + m.slice(1)}</button>`).join('')}
      </div>
      <div class="viz-udiff-row">
        <button type="button" class="viz-udiff-btn" data-udiff-act="auto-align" title="Auto-align using 16-bin axial profile + 3D surface yaw fit">Auto-Align</button>
        <button type="button" class="viz-udiff-btn${al.flip ? ' active' : ''}" data-udiff-act="flip" title="Flip 180° front-to-back in place">Flip 180°</button>
        <button type="button" class="viz-udiff-btn" data-udiff-act="upload">Replace</button>
        ${[0.5, 1.0, 2.0].map((t) => `<button type="button" class="viz-udiff-btn${this._uStepTolMm === t ? ' active' : ''}" data-udiff-tol="${t}">${t}</button>`).join('')}
      </div>
      <div class="viz-udiff-slider-row">
        <span>Yaw</span>
        <input type="range" min="0" max="360" step="0.5" value="${Number(al.yawDeg || 0).toFixed(1)}" data-udiff-yaw />
        <input type="number" class="viz-udiff-num" style="width:54px;text-align:right;" step="0.1" value="${Number(al.yawDeg || 0).toFixed(1)}" data-udiff-yaw-num />
      </div>
      ${(mode === 'overlay' || mode === 'both') ? `
      <div class="viz-udiff-slider-row">
        <span>Ghost</span>
        <input type="range" min="0.08" max="0.85" step="0.02" value="${this._uStepOpacity.toFixed(2)}" data-udiff-opacity />
        <span style="min-width:38px;text-align:right;">${Math.round(this._uStepOpacity * 100)}%</span>
      </div>` : ''}
      <div class="viz-udiff-manual">
        <button type="button" class="viz-udiff-manual-hdr" data-udiff-act="toggle-manual">
          <span>Manual Align</span>
          <span style="opacity:0.75;">${al.axisMap || '+Z'}${al.flip ? ' flip' : ''} &middot; ${this._uStepManualOpen ? '&#9662;' : '&#9656;'}</span>
        </button>
        ${this._uStepManualOpen ? `
        <div class="viz-udiff-manual-body">
          <div style="font-size:10px;opacity:0.75;">Principal Axis &rarr; Part Z</div>
          <div class="viz-udiff-axes">
            ${ALIGN_AXIS_IDS.map((ax) => `<button type="button" class="viz-udiff-btn${al.axisMap === ax ? ' active' : ''}" data-udiff-axis="${ax}">${ax}</button>`).join('')}
          </div>
          <div style="font-size:10px;opacity:0.75;">Rotate Axes (90° steps)</div>
          <div class="viz-udiff-rot-grid">
            <span>Rot X</span>
            <button type="button" class="viz-udiff-btn" data-udiff-rot="x:-90">-90°</button>
            <button type="button" class="viz-udiff-btn" data-udiff-rot="x:90">+90°</button>
            <span style="text-align:right;font-variant-numeric:tabular-nums;">${Number(al.rotXDeg || 0).toFixed(0)}°</span>
            <span>Rot Y</span>
            <button type="button" class="viz-udiff-btn" data-udiff-rot="y:-90">-90°</button>
            <button type="button" class="viz-udiff-btn" data-udiff-rot="y:90">+90°</button>
            <span style="text-align:right;font-variant-numeric:tabular-nums;">${Number(al.rotYDeg || 0).toFixed(0)}°</span>
            <span>Yaw Z</span>
            <button type="button" class="viz-udiff-btn" data-udiff-rot="z:-90">-90°</button>
            <button type="button" class="viz-udiff-btn" data-udiff-rot="z:90">+90°</button>
            <span style="text-align:right;font-variant-numeric:tabular-nums;">${Number(al.yawDeg || 0).toFixed(1)}°</span>
          </div>
          <div style="font-size:10px;opacity:0.75;">Offset (mm)</div>
          <div class="viz-udiff-off-grid">
            <label class="viz-udiff-off-cell"><span>&Delta;X</span><input type="number" class="viz-udiff-num" step="0.5" value="${Number(al.dxMm || 0).toFixed(2)}" data-udiff-off="dxMm" /></label>
            <label class="viz-udiff-off-cell"><span>&Delta;Y</span><input type="number" class="viz-udiff-num" step="0.5" value="${Number(al.dyMm || 0).toFixed(2)}" data-udiff-off="dyMm" /></label>
            <label class="viz-udiff-off-cell"><span>&Delta;Z</span><input type="number" class="viz-udiff-num" step="0.5" value="${Number(al.dzMm || 0).toFixed(2)}" data-udiff-off="dzMm" /></label>
          </div>
          <div class="viz-udiff-row">
            <button type="button" class="viz-udiff-btn" data-udiff-snap="xy">Center XY</button>
            <button type="button" class="viz-udiff-btn" data-udiff-snap="front">Front Z</button>
            <button type="button" class="viz-udiff-btn" data-udiff-snap="center">Mid Z</button>
            <button type="button" class="viz-udiff-btn" data-udiff-snap="rear">Rear Z</button>
          </div>
        </div>` : ''}
      </div>
      ${d ? `
      <div class="viz-udiff-metrics">
        <div><span class="lbl">@0.5mm</span> <strong>${d.match05Pct.toFixed(1)}%</strong></div>
        <div><span class="lbl">@1.0mm</span> <strong>${d.match10Pct.toFixed(1)}%</strong></div>
        <div><span class="lbl">@2.0mm</span> <strong>${d.match20Pct.toFixed(1)}%</strong></div>
        <div><span class="lbl">RMS</span> <strong>${d.rmsMm.toFixed(2)} mm</strong></div>
        <div><span class="lbl">Max Gouge</span> <strong style="color:#f87171">${d.maxGougeMm.toFixed(2)}</strong></div>
        <div><span class="lbl">Max Left</span> <strong style="color:#38bdf8">${d.maxLeftoverMm.toFixed(2)}</strong></div>
        <div><span class="lbl">Mach Vol</span> <strong>${d.machinedVolCm3.toFixed(1)} cm³</strong></div>
        <div><span class="lbl">Uncovered</span> <strong>${(d.uncoveredTargetPct || 0).toFixed(1)}%</strong></div>
      </div>
      <div class="viz-udiff-colorbar">
        <div class="viz-udiff-bar"></div>
        <div class="viz-udiff-bar-lbls"><span>Gouge (&minus;)</span><span>0 (&plusmn;${this._uStepTolMm}mm)</span><span>Leftover (+)</span></div>
      </div>
      ${Array.isArray(d.perOp) && d.perOp.length > 0 ? `
      <div class="viz-udiff-ops">
        <div style="font-size:10px;opacity:0.75;font-weight:600;">Per-Op Issues (${d.perOp.length}) — click to inspect</div>
        ${d.perOp.slice(0, 18).map((op) => `
          <button type="button" class="viz-udiff-op-row" data-udiff-op-id="${op.id}" data-udiff-op-line="${op.line || 0}">
            <span class="viz-udiff-badge ${op.status}">${op.status}</span>
            <span class="viz-udiff-op-name" title="${esc(`${op.label} — G:${op.maxGougeMm.toFixed(2)} L:${op.maxLeftoverMm.toFixed(2)} @1mm:${op.matchPct10.toFixed(0)}%`)}">${esc(op.label)}</span>
            <span style="flex-shrink:0;opacity:0.85;">${op.maxErrMm.toFixed(1)}mm</span>
          </button>`).join('')}
      </div>` : ''}` : ''}
    `;

    el.querySelectorAll('[data-udiff-op-id]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const opId = Number(btn.dataset.udiffOpId) >>> 0;
        const activeFrame = this._getActiveExactRenderFrame(this.setupIdx)?.frame || null;
        const entry = this._getProvenanceEntry(opId, activeFrame?.provenance);
        this._selectedOpId = opId;
        this._selectedPatchMode = 'op';
        this._selectedPatchSet = null;
        this._selectedProvEntry = entry;
        this._glMeshKey = '';
        this._renderProvenancePill(entry);
        if (entry && this.onSurfaceSelect) this.onSurfaceSelect(entry);
        this.render();
      });
    });

    el.querySelector('[data-udiff-act="clear"]')?.addEventListener('click', () => this.clearUploadedStepDiff());
    el.querySelector('[data-udiff-act="upload"]')?.addEventListener('click', () => this.compareStepInputEl?.click());
    el.querySelector('[data-udiff-act="confirm-compare"]')?.addEventListener('click', () => this._recomputeUploadedStepDiff({ autoAlign: false }));
    el.querySelector('[data-udiff-act="auto-align"]')?.addEventListener('click', () => this._runAutoAlignPreviewOnly());
    el.querySelector('[data-udiff-act="flip"]')?.addEventListener('click', () => {
      this._uStepAlign = flipAlignInPlace(this._uStepMesh, this._getCurrentMachinedTriData(), this._uStepAlign, 'auto');
      this._uStepAlign.rawStock = false;
      this._applyManualAlignLive();
      this._renderUploadedStepDiffHud('');
    });
    el.querySelector('[data-udiff-act="toggle-manual"]')?.addEventListener('click', () => {
      this._uStepManualOpen = !this._uStepManualOpen;
      this._renderUploadedStepDiffHud('');
    });
    el.querySelectorAll('[data-udiff-axis]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this._uStepAlign.axisMap = btn.dataset.udiffAxis;
        this._uStepAlign.flip = false;
        this._uStepAlign.rotXDeg = 0;
        this._uStepAlign.rotYDeg = 0;
        this._uStepAlign.rawStock = false;
        this._applyManualAlignLive({ recenterXY: true, recenterZMode: 'auto' });
        this._renderUploadedStepDiffHud('');
      });
    });
    el.querySelectorAll('[data-udiff-rot]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const [axis, deltaStr] = String(btn.dataset.udiffRot || '').split(':');
        const delta = Number(deltaStr) || 0;
        if (axis === 'x') this._uStepAlign.rotXDeg = (((Number(this._uStepAlign.rotXDeg) || 0) + delta) % 360 + 360) % 360;
        else if (axis === 'y') this._uStepAlign.rotYDeg = (((Number(this._uStepAlign.rotYDeg) || 0) + delta) % 360 + 360) % 360;
        else if (axis === 'z') this._uStepAlign.yawDeg = (((Number(this._uStepAlign.yawDeg) || 0) + delta) % 360 + 360) % 360;
        this._uStepAlign.rawStock = false;
        this._applyManualAlignLive({ recenterXY: true, recenterZMode: 'auto' });
        this._renderUploadedStepDiffHud('');
      });
    });
    el.querySelectorAll('[data-udiff-off]').forEach((inp) => {
      inp.addEventListener('input', () => {
        const k = inp.dataset.udiffOff;
        const v = Number(inp.value);
        if (!Number.isFinite(v)) return;
        this._uStepAlign[k] = v;
        this._uStepAlign.rawStock = false;
        this._applyManualAlignLive();
      });
    });
    el.querySelectorAll('[data-udiff-snap]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const snap = btn.dataset.udiffSnap;
        this._uStepAlign.rawStock = false;
        if (snap === 'xy') {
          this._applyManualAlignLive({ recenterXY: true });
        } else {
          this._applyManualAlignLive({ recenterZMode: snap });
        }
        this._renderUploadedStepDiffHud('');
      });
    });
    el.querySelectorAll('[data-udiff-mode]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this._uStepMode = btn.dataset.udiffMode;
        this._glMeshKey = '';
        this._glOverlayKey = '';
        this._renderUploadedStepDiffHud('');
        this.render();
      });
    });
    el.querySelectorAll('[data-udiff-tol]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this._uStepTolMm = Number(btn.dataset.udiffTol) || 1.0;
        this._recomputeUploadedStepDiff({ autoAlign: false });
      });
    });
    const yawSlider = el.querySelector('[data-udiff-yaw]');
    const yawNum = el.querySelector('[data-udiff-yaw-num]');
    yawSlider?.addEventListener('input', () => {
      this._uStepAlign.yawDeg = ((Number(yawSlider.value) || 0) % 360 + 360) % 360;
      this._uStepAlign.rawStock = false;
      if (yawNum) yawNum.value = this._uStepAlign.yawDeg.toFixed(1);
      this._applyManualAlignLive();
    });
    yawNum?.addEventListener('input', () => {
      const v = Number(yawNum.value);
      if (!Number.isFinite(v)) return;
      this._uStepAlign.yawDeg = ((v % 360) + 360) % 360;
      this._uStepAlign.rawStock = false;
      if (yawSlider) yawSlider.value = this._uStepAlign.yawDeg.toFixed(1);
      this._applyManualAlignLive();
    });
    const opSlider = el.querySelector('[data-udiff-opacity]');
    opSlider?.addEventListener('input', () => {
      this._uStepOpacity = Number(opSlider.value) || 0.28;
      const lbl = opSlider.nextElementSibling;
      if (lbl) lbl.textContent = `${Math.round(this._uStepOpacity * 100)}%`;
      this.render();
    });
  }

  _prepareUploadedStepOverlay() {
    const gl = this.gl;
    if (!gl || !this._glOverlayVbo || !this._uStepAlignedBuf) {
      return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.28 };
    }
    if (this._uStepMode !== 'overlay' && this._uStepMode !== 'both') {
      return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.28 };
    }
    const buf = this._uStepAlignedBuf;
    const key = `ustep_ov|${this._uStepName}|${this._uStepAlignKey()}|${this.theme}|${buf.triCount}`;
    if (this._glOverlayKey !== key) {
      gl.bindBuffer(gl.ARRAY_BUFFER, this._glOverlayVbo);
      gl.bufferData(gl.ARRAY_BUFFER, buf.triData, gl.STATIC_DRAW);
      this._glOverlayVertexCount = buf.triCount * 3;
      gl.bindBuffer(gl.ARRAY_BUFFER, this._glOverlayEdgeVbo);
      gl.bufferData(gl.ARRAY_BUFFER, buf.edgeData, gl.STATIC_DRAW);
      this._glOverlayEdgeCount = buf.edgeCount * 2;
      this._glOverlayKey = key;
    }
    return {
      triVbo: this._glOverlayVertexCount > 0 ? this._glOverlayVbo : null,
      triCount: this._glOverlayVertexCount,
      edgeVbo: this._glOverlayEdgeCount > 0 ? this._glOverlayEdgeVbo : null,
      edgeCount: this._glOverlayEdgeCount,
      alpha: this._uStepOpacity,
    };
  }

  /**
   * Jump directly to the end of the active setup (`seg = total`) and evaluate the
   * finished machined part on-demand (Stage 3).
   */
  jumpToEnd() {
    const setup = this._activeSetup();
    const total = setup?.segments?.length || 0;
    this.pause({ silent: true });
    this.playPos = total;
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._scrubberZoomRange = null;
    this._glMeshKey = '';
    this._glFixtureKey = '';
    if (this.scrubberEl) {
      this.scrubberEl.max = String(Math.max(1, total));
      this.scrubberEl.value = String(total);
    }
    this._syncCheckpointPanel?.();
    this._requestExactFrame({ force: true });
    this._updateChrome();
    this._notifyCurrentStep?.();
    this._syncMobileEngineChip();
    this.render();
  }

  setTheme(theme) {
    this.theme = theme === 'light' ? 'light' : 'dark';
    if (this.rootEl) {
      this.rootEl.setAttribute('data-viz-theme', this.theme);
    }
    this._glMeshKey = '';
    this._glFixtureKey = '';
    this._glBaseKey = '';
    this._glToolKey = '';
    this._syncProfilesChrome();
    this._syncMobileLegendBar();
    if (this._mobileActiveSheet === 'sheetA') this._syncMobileSheetA();
    this.render();
  }

  setResolution(res) {
    if (res && ['standard', 'high', 'ultra'].includes(res)) {
      this.resolution = res;
    }
  }

  setTargetCadMesh(cadMesh, { resetToggles = true, ownerKey = null, deferDeviation = false } = {}) {
    this.targetCadMesh = cadMesh || null;
    this._targetCadMeshOwnerKey = ownerKey || null;
    this.stepDeviation = null;
    if (resetToggles) {
      // Always start with pure ClearNC output visible; user explicitly enables STEP Overlay or STEP Diff
      this.showTargetCad = false;
      this.showStepDiff = false;
      this._stepDiffCardOpen = false;
    }
    this._exactStepDevFrame = null;
    this._exactStepDevSetupIdx = -1;
    this._exactStepDevKey = '';
    this._exactStepDevAppliedKey = '';
    this._glOverlayKey = '';
    this._glOverlayVertexCount = 0;
    this._glOverlayEdgeCount = 0;
    const ownerMismatch = Boolean(
      this._targetCadMeshOwnerKey && this._simulationOwnerKey !== this._targetCadMeshOwnerKey
    );
    if (deferDeviation || ownerMismatch) {
      this._renderStepMatchHud();
      try {
        this.onStepDeviationChange(null);
      } catch (_e) { /* ignore */ }
    } else {
      this._recomputeStepDeviation();
    }
    this._syncStepOverlayChrome();
    if (!deferDeviation && !ownerMismatch && this.showStepDiff && this.targetCadMesh && this._exactClient && this._exactSessionId > 0) {
      this._requestExactStepDeviation({ force: true });
    }
    this.render();
  }

  _recomputeStepDeviation() {
    const hasMesh = Boolean(this.targetCadMesh && (this.targetCadMesh.positions_f32_b64 || this.targetCadMesh.pos_f32_b64 || this.targetCadMesh.triangles));
    const ownerMismatch = Boolean(
      this._targetCadMeshOwnerKey && this._simulationOwnerKey !== this._targetCadMeshOwnerKey
    );
    if (!hasMesh || !this.simulation || ownerMismatch) {
      this.stepDeviation = null;
    } else if (this._exactClient && this._exactSessionId > 0 && this.showStepDiff) {
      this._requestExactStepDeviation({ force: true });
      if (!this.stepDeviation?.is3DExact || this.stepDeviation?.setupIdx !== this.setupIdx) {
        const evalIdx = this.simulation.flavor === 'mill_3axis' ? this.setupIdx : 0;
        this.stepDeviation = computeStepDeviationAnalysis(
          this._getTargetCadMeshForSetup(evalIdx),
          this.simulation,
          { setupIdx: evalIdx }
        );
      }
    } else {
      const evalIdx = this.simulation.flavor === 'mill_3axis' ? this.setupIdx : 0;
      this.stepDeviation = computeStepDeviationAnalysis(
        this._getTargetCadMeshForSetup(evalIdx),
        this.simulation,
        { setupIdx: evalIdx }
      );
    }
    this._glOverlayKey = '';
    this._renderStepMatchHud();
    try {
      this.onStepDeviationChange(this.stepDeviation);
    } catch (_e) { /* ignore */ }
  }

  _syncStepOverlayChrome() {
    const hasMesh = Boolean(this.targetCadMesh && (this.targetCadMesh.positions_f32_b64 || this.targetCadMesh.pos_f32_b64 || this.targetCadMesh.triangles));
    const hasExact3DDev = Boolean(hasMesh && this._exactClient && this._exactSessionId > 0);
    const hasDev = Boolean(this.stepDeviation?.available || hasExact3DDev);
    const cadBtn = this.hostEl?.querySelector('[data-el="target-cad-btn"]');
    const diffBtn = this.hostEl?.querySelector('[data-el="step-diff-btn"]');
    const legCad = this.hostEl?.querySelector('[data-leg="targetcad"]');
    const legOk = this.hostEl?.querySelector('[data-leg="stepdiff-ok"]');
    const legUncut = this.hostEl?.querySelector('[data-leg="stepdiff-uncut"]');
    const legOver = this.hostEl?.querySelector('[data-leg="stepdiff-over"]');

    if (cadBtn) {
      cadBtn.style.display = hasMesh ? '' : 'none';
      cadBtn.classList.toggle('active', this.showTargetCad);
    }
    if (diffBtn) {
      diffBtn.style.display = hasDev ? '' : 'none';
      diffBtn.classList.toggle('active', this.showStepDiff);
    }
    if (legCad) legCad.style.display = hasMesh && this.showTargetCad ? 'inline-flex' : 'none';
    if (legOk) legOk.style.display = hasDev && this.showStepDiff ? 'inline-flex' : 'none';
    if (legUncut) legUncut.style.display = hasDev && this.showStepDiff ? 'inline-flex' : 'none';
    if (legOver) legOver.style.display = hasDev && this.showStepDiff ? 'inline-flex' : 'none';
    this._syncLegend();
    this._syncMobileLayersBadge();
    this._renderStepMatchHud();
    this._syncCustomerToggleChrome();
  }

  _syncLegend() {
    if (!this.hudLegendEl) return;
    const sim = this.simulation;
    const setup = this._activeSetup();
    const isMill5 = Boolean(setup?.mill5) || sim?.flavor === 'mill_5axis' || sim?.flavor === 'mill_turn';
    const hasGcodeSim = Boolean(this.gcodeSimulation && this.gcodeSimulation.setups?.length > 0);
    const isCompare = this.simSource === 'compare' && hasGcodeSim;
    const setupDivCount = isCompare ? this._getSetupDivergences(setup).length : 0;
    const compareHm = isCompare && this.showCompareHeatmap ? this._getCompareHeatmapData(setup) : null;
    const hasCompareHm = Boolean(compareHm);
    const hasCollisions = (sim?.collisions?.length || 0) > 0;
    const hasGouges = (this.gouges || []).length > 0;
    const hasMesh = Boolean(this.targetCadMesh && (this.targetCadMesh.positions_f32_b64 || this.targetCadMesh.pos_f32_b64 || this.targetCadMesh.triangles));
    const hasDev = Boolean(this.stepDeviation?.available || (hasMesh && this._exactClient && this._exactSessionId > 0));

    const hasUnderSupports = resolveUnderSupports(setup?.mill, setup, sim).length > 0;
    const rules = {
      cut: this.showToolpaths && !isCompare,
      'cmp-plan': this.showToolpaths && isCompare,
      'cmp-gcode': this.showToolpaths && isCompare,
      'cmp-div': isCompare && setupDivCount > 0,
      'cmp-hm-intol': hasCompareHm,
      'cmp-hm-excess': hasCompareHm,
      'cmp-hm-overcut': hasCompareHm,
      rapid: this.showRapids,
      cycle: this.showToolpaths,
      probe: this.showToolpaths && !isMill5,
      rtcp: this.showToolpaths && isMill5,
      fixture: this.showFixtures,
      'under-support': this.showFixtures && hasUnderSupports,
      crash: hasCollisions,
      gouge: hasGouges,
      targetcad: hasMesh && this.showTargetCad,
      'stepdiff-ok': hasDev && this.showStepDiff,
      'stepdiff-uncut': hasDev && this.showStepDiff,
      'stepdiff-over': hasDev && this.showStepDiff,
    };

    let visibleCount = 0;
    for (const [key, show] of Object.entries(rules)) {
      const el = this.hudLegendEl.querySelector(`[data-leg="${key}"]`);
      if (el) {
        el.style.display = show ? 'inline-flex' : 'none';
        if (show) visibleCount++;
      }
    }
    this.hudLegendEl.style.display = visibleCount > 0 ? 'flex' : 'none';
    this._syncMobileLegendBar();
    if (this._mobileActiveSheet === 'sheetA') this._syncMobileSheetA();
  }

  _renderStepMatchHud() {
    const wrap = this.hostEl?.querySelector('[data-el="step-match-wrap"]');
    const pill = this.hostEl?.querySelector('[data-el="step-match-pill"]');
    const card = this.hostEl?.querySelector('[data-el="step-match-card"]');
    if (!wrap || !pill || !card) return;
    const d = this.stepDeviation;
    if (!d || !d.available) {
      wrap.style.display = 'none';
      return;
    }

    wrap.style.display = '';
    const isExact3D = Boolean(d.is3DExact);
    const setupNum = (d.setupIdx != null ? d.setupIdx : this.setupIdx) + 1;
    const tone = (d.maxGougeMm > d.toleranceMm || d.overcutPct > 0) ? 'is-err' : d.matchPct >= 98 ? 'is-ok' : 'is-warn';
    pill.className = `viz-step-match-pill ${tone}`;
    if (isExact3D) {
      const gougeStr = (d.maxGougeMm || 0).toFixed(2);
      const excessStr = (d.maxExcessMm || 0).toFixed(2);
      pill.textContent = `3D STEP (Op ${setupNum}): ${d.matchPct.toFixed(1)}% in tol · Gouge ${gougeStr}mm · Excess ${excessStr}mm ${this._stepDiffCardOpen ? '▾' : '▴'}`;
    } else {
      const multiSetup = (this.simulation?.setups?.length || 1) > 1;
      const scopeTag = multiSetup ? ` (Op ${setupNum})` : '';
      const overTag = d.overcutPct > 0 ? ` · ${d.maxOvercutMm.toFixed(2)}mm overcut` : '';
      pill.textContent = `STEP Match${scopeTag}: ${d.matchPct.toFixed(1)}%${overTag} ${this._stepDiffCardOpen ? '▾' : '▴'}`;
    }

    if (!this._stepDiffCardOpen) {
      card.style.display = 'none';
      return;
    }

    const esc = (s) =>
      String(s ?? '')
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;');
    const fmtArea = (a) => (Number.isFinite(a) && a > 0 ? `${Math.round(a).toLocaleString()} mm²` : '');
    const dimUnit = d.flavor === 'lathe' ? 'mm radial' : 'mm';
    const matchSub = d.matchedAreaMm2 > 0 ? ` (${fmtArea(d.matchedAreaMm2)})` : '';
    const uncutDetails = [];
    if (d.uncutAreaMm2 > 0) uncutDetails.push(fmtArea(d.uncutAreaMm2));
    if (d.maxUncutMm > 0) uncutDetails.push(`max ${d.maxUncutMm.toFixed(2)}${dimUnit}`);
    const uncutSub = uncutDetails.length > 0 ? ` (${uncutDetails.join(' · ')})` : '';
    const overDetails = [];
    if (d.overcutAreaMm2 > 0) overDetails.push(fmtArea(d.overcutAreaMm2));
    if (d.maxOvercutMm > 0) overDetails.push(`max ${d.maxOvercutMm.toFixed(2)}${dimUnit}`);
    const overSub = overDetails.length > 0 ? ` (${overDetails.join(' · ')})` : '';

    card.style.display = '';
    card.innerHTML = isExact3D ? `
      <div class="viz-sm-head">
        <strong>3D STEP Deviation (Op ${setupNum})</strong>
        <button type="button" class="viz-sm-close" data-step-hud-act="close-card" aria-label="Close">&times;</button>
      </div>
      <div class="viz-sm-bar" aria-label="3D surface deviation distribution">
        <span class="viz-sm-seg is-match" style="width:${d.matchPct}%;"></span>
        <span class="viz-sm-seg is-uncut" style="width:${d.uncutPct}%;"></span>
        <span class="viz-sm-seg is-over" style="width:${d.overcutPct}%;"></span>
      </div>
      <div class="viz-sm-stats">
        <div><i style="background:#29cc7a"></i>Within ±${d.toleranceMm.toFixed(2)}mm: <strong>${d.matchPct.toFixed(1)}%</strong></div>
        <div><i style="background:#38bdf8"></i>Max excess stock: <strong>${(d.maxExcessMm || 0).toFixed(3)} mm</strong></div>
        <div><i style="background:#f52438"></i>Max gouge: <strong>${(d.maxGougeMm || 0).toFixed(3)} mm</strong></div>
        <div class="viz-sm-muted">Mean |deviation|: ${(d.meanAbsMm || 0).toFixed(3)} mm</div>
      </div>
      <ul class="viz-sm-findings">
        ${(d.findings || []).map((f) => `<li>${esc(f)}</li>`).join('')}
      </ul>
      <div class="viz-sm-actions">
        <button type="button" class="viz-btn${this.showTargetCad ? ' active' : ''}" data-step-hud-act="toggle-overlay">${this.showTargetCad ? 'Hide STEP Overlay' : 'Show STEP Overlay'}</button>
        <button type="button" class="viz-btn${this.showStepDiff ? ' active' : ''}" data-step-hud-act="toggle-diff">${this.showStepDiff ? 'Hide STEP Diff' : 'Show STEP Diff'}</button>
      </div>
    ` : `
      <div class="viz-sm-head">
        <strong>STEP vs. Machined (Op ${setupNum})</strong>
        <button type="button" class="viz-sm-close" data-step-hud-act="close-card" aria-label="Close">&times;</button>
      </div>
      <div class="viz-sm-bar" aria-label="Surface match distribution">
        <span class="viz-sm-seg is-match" style="width:${d.matchPct}%;"></span>
        <span class="viz-sm-seg is-uncut" style="width:${d.uncutPct}%;"></span>
        <span class="viz-sm-seg is-over" style="width:${d.overcutPct}%;"></span>
      </div>
      <div class="viz-sm-stats">
        <div><i style="background:#29cc7a"></i>Matched (±${d.toleranceMm.toFixed(2)}mm): <strong>${d.matchPct.toFixed(1)}%</strong>${matchSub}</div>
        <div><i style="background:#fa5738"></i>Uncut stock: <strong>${d.uncutPct.toFixed(1)}%</strong>${uncutSub}</div>
        <div><i style="background:#f52438"></i>Overcut / gouge: <strong>${d.overcutPct.toFixed(1)}%</strong>${overSub}</div>
        ${d.op2UnreachablePct > 0.5 ? `<div class="viz-sm-muted">${setupNum === 1 ? 'Op 2 / workholding side' : 'Underside / workholding side'}: ${d.op2UnreachablePct.toFixed(1)}%${d.op2AreaMm2 > 0 ? ` (${fmtArea(d.op2AreaMm2)})` : ''} (excluded from Op ${setupNum} %)</div>` : ''}
      </div>
      <ul class="viz-sm-findings">
        ${(d.findings || []).map((f) => `<li>${esc(f)}</li>`).join('')}
      </ul>
      <div class="viz-sm-actions">
        <button type="button" class="viz-btn${this.showTargetCad ? ' active' : ''}" data-step-hud-act="toggle-overlay">${this.showTargetCad ? 'Hide STEP Overlay' : 'Show STEP Overlay'}</button>
        <button type="button" class="viz-btn${this.showStepDiff ? ' active' : ''}" data-step-hud-act="toggle-diff">${this.showStepDiff ? 'Hide STEP Diff' : 'Show STEP Diff'}</button>
      </div>
    `;
  }

  _prepareTargetCadOverlay(isLathe3D = false) {
    const gl = this.gl;
    if (!gl || !this._glOverlayVbo || (!this.showTargetCad && !this.showStepDiff) || !this.targetCadMesh) {
      return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.24 };
    }
    // When 3D exact STEP deviation heatmap is rendered directly on the solid mesh, skip duplicate overlay unless Target CAD wireframe is explicitly ON
    if (this.showStepDiff && !this.showTargetCad && this._hasActiveExactStepDevFrameFor(this.setupIdx)) {
      return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.24 };
    }
    // Op 1 datum-aligned overlay transforms automatically onto Op 2..N for 3-axis milling
    if (this.targetCadMesh.frame === 'op1_datum' && this.setupIdx !== 0 && this.simulation?.flavor !== 'mill_3axis') {
      return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.24 };
    }
    const activeCadMesh = this._getTargetCadMeshForSetup(this.setupIdx) || this.targetCadMesh;

    const hasDirectSolidDiff = Boolean(
      this.showStepDiff &&
      this.stepDeviation?.available &&
      ((isLathe3D && this.stepDeviation.latheDiff) || (!isLathe3D && this.stepDeviation.millCellStatus))
    );
    if (hasDirectSolidDiff && !this.showTargetCad) {
      return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.24 };
    }

    const mode = this.showStepDiff && this.stepDeviation?.available && !hasDirectSolidDiff ? 'diff' : 'cad';
    const axisMap =
      isLathe3D && activeCadMesh.coordinate_convention === 'lathe_op1_spindle_z'
        ? 'lathe_z_to_x'
        : 'identity';
    const key = [
      mode,
      this.setupIdx,
      this.theme,
      axisMap,
      activeCadMesh.triangle_count || 0,
      activeCadMesh.edge_segment_count || 0,
      this.stepDeviation?.matchPct ?? -1,
      this.stepDeviation?.overcutPct ?? -1,
      (activeCadMesh.positions_f32_b64 || activeCadMesh.pos_f32_b64 || '').slice(0, 24),
    ].join('|');

    if (this._glOverlayKey !== key) {
      if (mode === 'diff' && this.stepDeviation?.heatmapTriVertexCount > 0) {
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glOverlayVbo);
        gl.bufferData(gl.ARRAY_BUFFER, this.stepDeviation.heatmapTriData, gl.STATIC_DRAW);
        this._glOverlayVertexCount = this.stepDeviation.heatmapTriVertexCount;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glOverlayEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, this.stepDeviation.heatmapEdgeData, gl.STATIC_DRAW);
        this._glOverlayEdgeCount = this.stepDeviation.heatmapEdgeVertexCount;
      } else {
        const isDark = this.theme !== 'light';
        const decoded = decodeStepCadMesh(activeCadMesh, {
          faceColor: isDark ? [0.16, 0.80, 0.94] : [0.05, 0.54, 0.72],
          edgeColor: isDark ? [0.22, 0.95, 0.98] : [0.02, 0.44, 0.64],
          axisMap,
        });
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glOverlayVbo);
        gl.bufferData(gl.ARRAY_BUFFER, decoded.triData, gl.STATIC_DRAW);
        this._glOverlayVertexCount = decoded.triVertexCount;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glOverlayEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, decoded.edgeData, gl.STATIC_DRAW);
        this._glOverlayEdgeCount = decoded.edgeVertexCount;
      }
      this._glOverlayKey = key;
    }

    return {
      triVbo: this._glOverlayVertexCount > 0 ? this._glOverlayVbo : null,
      triCount: this._glOverlayVertexCount,
      edgeVbo: this._glOverlayEdgeCount > 0 ? this._glOverlayEdgeVbo : null,
      edgeCount: this._glOverlayEdgeCount,
      alpha: mode === 'diff' ? 0.78 : 0.24,
    };
  }

  setSimulation(
    sim,
    {
      preservePosition = false,
      preserveResolution = false,
      preserveExactSession = false,
      initialPlayPos = 0,
      jumpToFirstCollision = false,
      gouges = null,
      diagnostics = null,
      gcodeSimulation = null,
      gcodeCompare = null,
      gcodeVerification = null,
      gcodeText = null,
      ownerKey = null,
    } = {}
  ) {
    this._simulationOwnerKey = ownerKey || null;
    if (!this._inStageSwitch) {
      this.stages = [];
      this.stageIdx = 0;
    }
    if (!preserveExactSession) {
      if (this._exactSessionId > 0 || this._exactFrame || this._exactStepDevFrame || this._exactInflight) {
        this.clearExactSession({ free: true });
      }
    }
    const prevFlavor = this.simulation?.flavor;
    const prevKin = this._activeSetup()?.mill5?.kinematics;
    this.planSimulation = sim || null;
    this.gcodeSimulation =
      gcodeSimulation && Array.isArray(gcodeSimulation.setups) && gcodeSimulation.setups.length > 0
        ? gcodeSimulation
        : null;
    this.gcodeCompare = gcodeCompare || null;
    this.gcodeVerification = gcodeVerification || null;
    this._setGcodeTextSource(gcodeText);
    this._ncModalsCache.clear();
    this._segModalsCache = new WeakMap();
    this._compareHeatmapCache = new WeakMap();
    this._lastCncModalsSnapshot = null;
    if (!this.gcodeSimulation) {
      this.simSource = 'plan';
      this.showCompareHeatmap = false;
    }
    this.simulation =
      this.simSource === 'plan'
        ? this.planSimulation
        : (this.gcodeSimulation || this.planSimulation);
    this.focusedDivergence = null;
    this._lastNotifiedGcodeKey = null;
    this._activeHudGcodeMeta = null;
    if (Array.isArray(gouges)) {
      this.gouges = gouges;
    } else if (Array.isArray(sim?.gouges)) {
      this.gouges = sim.gouges;
    } else if (!sim) {
      this.gouges = [];
    }
    if (Array.isArray(diagnostics)) {
      this.diagnostics = diagnostics;
    } else if (!sim) {
      this.diagnostics = [];
    }
    this.focusedGouge = null;
    this.focusedDiagnostic = null;
    this.hoveredDiagnostic = null;
    this._camAnim = null;
    this._cachedToolpathRange = null;
    this._cachedToolpathRangeSegs = null;
    if (!preservePosition) {
      this._focusedRefAxis = null;
      this.clearFocusedOperation();
      this._measure?.handleContextChange();
    }
    this._hideDiagTooltip();
    this._syncDiagnosticToggle();
    this._syncCustomerToggleChrome();
    this._resetMillCarveState();
    this._glMeshKey = '';
    this._glFixtureKey = '';
    this._glBaseKey = '';
    this._glToolKey = '';
    this.focusedCollision = null;
    if (!preservePosition) {
      this._confirmedCheckpoints.clear();
      this._activeCheckpointSegIdx = -1;
      this._dismissedCheckpointSegIdx = -1;
      this._pendingNextSetupIdx = -1;
    }

    if (!this.simulation || !Array.isArray(this.simulation.setups) || this.simulation.setups.length === 0) {
      this.pause({ silent: true });
      this._disposeGlTileVbos();
      this.setupIdx = 0;
      this.playPos = 0;
      this._updateChrome();
      this.render();
      return;
    }

    if (this.setupIdx >= this.simulation.setups.length) {
      this.setupIdx = 0;
    }
    const nextKin = this._activeSetup()?.mill5?.kinematics;
    if (prevFlavor !== this.simulation.flavor || prevKin !== nextKin) {
      this.setCameraPreset('iso', { silent: true });
    }

    const setup = this._activeSetup();
    const total = setup?.segments?.length || 0;
    const activeRes = setup?.mill5?.resolution || setup?.mill?.resolution || setup?.lathe?.resolution;
    if (activeRes && !preserveResolution) this.setResolution(activeRes);

    const colls = this.simulation.collisions || [];
    if (jumpToFirstCollision && colls.length > 0 && !preservePosition) {
      this.pause({ silent: true });
      this.jumpToCollision(colls[0], { silent: true });
    } else if (!preservePosition) {
      this.pause({ silent: true });
      this.playPos = clamp(Number.isFinite(initialPlayPos) ? initialPlayPos : 0, 0, total);
    } else {
      this.playPos = clamp(this.playPos, 0, total);
    }

    this._recomputeStepDeviation();
    this._syncStepOverlayChrome();
    this._updateChrome();
    this._notifyCurrentStep();
    this.resize();
  }

  /**
   * Load an ordered multi-stage manufacturing route (e.g. Stage 1: CNC Turning → Stage 2: CNC Milling)
   * into a single unified sequential viewer instance. Accepts either a `ChainResult` object returned
   * by `compileChain(...)` or an array of stage descriptors `{ id, title, flavor, simulation, ... }`.
   */
  setStages(stagesOrChain, { initialStage = 0, playPos = undefined, autoPlay = false } = {}) {
    const rawList = Array.isArray(stagesOrChain)
      ? stagesOrChain
      : Array.isArray(stagesOrChain?.stages)
        ? stagesOrChain.stages
        : [];
    const normalized = [];
    for (let i = 0; i < rawList.length; i++) {
      const s = rawList[i];
      if (!s || !s.simulation || !Array.isArray(s.simulation.setups) || s.simulation.setups.length === 0) {
        continue;
      }
      const flavor = s.flavor || s.simulation.flavor || null;
      const defaultTitle =
        flavor === 'lathe'
          ? 'CNC Turning'
          : flavor === 'mill_3axis'
            ? 'CNC Milling'
            : flavor === 'mill_5axis'
              ? '5-Axis Milling'
              : flavor === 'mill_turn'
                ? 'Mill-Turn'
                : `Stage ${normalized.length + 1}`;
      normalized.push({
        id: s.id || `stage_${normalized.length + 1}`,
        title: s.title || s.program_name || defaultTitle,
        flavor,
        simulation: s.simulation,
        gcodeSimulation: s.gcodeSimulation || s.gcode_verification?.gcode_simulation || null,
        gcodeVerification: s.gcodeVerification || s.gcode_verification || null,
        diagnostics: s.diagnostics || s.validation?.diagnostics || null,
        gouges: s.gouges || null,
        defaultLatheView: s.defaultLatheView || null,
        handoffCheck: s.handoffCheck || s.handoff_check || null,
      });
    }

    this.stages = normalized;
    if (normalized.length === 0) {
      this.stageIdx = 0;
      this.setSimulation(null);
      return;
    }

    const targetIdx = clamp(Math.floor(Number(initialStage) || 0), 0, normalized.length - 1);
    this.setStage(targetIdx, { playPos, keepPlaying: Boolean(autoPlay) });
  }

  /**
   * Jump directly to a specific process stage in the loaded multi-stage route.
   */
  setStage(index, { playPos = undefined, keepPlaying = false } = {}) {
    if (!Array.isArray(this.stages) || this.stages.length === 0) return;
    const nextIdx = clamp(Math.floor(Number(index) || 0), 0, this.stages.length - 1);
    const stage = this.stages[nextIdx];
    if (!stage) return;

    this.stageIdx = nextIdx;
    this.setupIdx = 0;
    if (stage.flavor === 'lathe') {
      const wantLatheView = normalizeLatheViewOption(stage.defaultLatheView ?? this._defaultLatheView);
      this.latheView = wantLatheView;
    }

    this._inStageSwitch = true;
    try {
      this.setSimulation(stage.simulation, {
        preservePosition: false,
        preserveResolution: true,
        gouges: stage.gouges,
        diagnostics: stage.diagnostics,
        gcodeSimulation: stage.gcodeSimulation,
        gcodeVerification: stage.gcodeVerification,
      });
    } finally {
      this._inStageSwitch = false;
    }

    const setup = this._activeSetup();
    const total = setup?.segments?.length || 0;
    if (typeof playPos === 'number' && Number.isFinite(playPos)) {
      this.playPos = clamp(playPos, 0, total);
    } else if (keepPlaying) {
      this.playPos = 0;
    }
    if (this.scrubberEl) {
      this.scrubberEl.max = String(Math.max(1, total));
      this.scrubberEl.value = String(Math.floor(this.playPos));
    }

    if (keepPlaying && total > 0) {
      this.playing = true;
      this._lastTs = performance.now();
      this._syncPlayBtnLabel();
    } else {
      this.pause({ silent: true });
    }

    this._updateChrome();
    this._notifyCurrentStep();
    this.onStageActive({
      index: this.stageIdx,
      stage,
      total: this.stages.length,
    });
    this.render();
  }

  getStages() {
    return this.stages.slice();
  }

  getActiveStageIndex() {
    return this.stageIdx;
  }

  _setGcodeTextSource(gcodeText) {
    this.gcodeTextMap = gcodeText || null;
    this._gcodeLinesCache.clear();
    if (!gcodeText) return;
    if (typeof gcodeText === 'string') {
      this._gcodeLinesCache.set('__string__', gcodeText.split(/\r?\n/));
    } else if (typeof gcodeText === 'object') {
      for (const [k, v] of Object.entries(gcodeText)) {
        if (typeof v === 'string') {
          this._gcodeLinesCache.set(k, v.split(/\r?\n/));
        }
      }
    }
  }

  _resolveGcodeProgramKey(setup) {
    if (!setup) return 'main';
    if (typeof this.gcodeTextMap === 'string') {
      return setup.gcode_program_key || 'main';
    }
    if (this.gcodeTextMap && typeof this.gcodeTextMap === 'object') {
      const preferred = setup.gcode_program_key || `setup_${setup.setup_index}`;
      if (Object.prototype.hasOwnProperty.call(this.gcodeTextMap, preferred)) {
        return preferred;
      }
      const keys = Object.keys(this.gcodeTextMap);
      const ci = keys.find((k) => k.toLowerCase() === String(preferred).toLowerCase());
      if (ci) return ci;
      if (keys.length > 0) return keys[0];
    }
    return setup.gcode_program_key || `setup_${setup.setup_index || 1}`;
  }

  _lookupGcodeLine(setup, lineNum) {
    if (!lineNum || lineNum < 1 || !this.gcodeTextMap) return '';
    if (typeof this.gcodeTextMap === 'string') {
      const lines = this._gcodeLinesCache.get('__string__');
      return lines && lineNum <= lines.length ? lines[lineNum - 1] : '';
    }
    const key = this._resolveGcodeProgramKey(setup);
    const lines = this._gcodeLinesCache.get(key);
    return lines && lineNum <= lines.length ? lines[lineNum - 1] : '';
  }

  _resolveActiveGcodeLine(setup, segIdx) {
    const segs = setup?.segments || [];
    if (!setup || segs.length === 0 || segIdx < 0) return null;
    const clampedIdx = clamp(segIdx, 0, segs.length - 1);
    const cur = segs[clampedIdx];
    if (cur && Number(cur.gcode_line) > 0) return Number(cur.gcode_line);
    // Walk back briefly if paused on a synthetic/meta segment without gcode_line
    for (let k = clampedIdx - 1; k >= Math.max(0, clampedIdx - 12); k--) {
      if (Number(segs[k]?.gcode_line) > 0) return Number(segs[k].gcode_line);
    }
    return null;
  }

  _getPlanSetupForActive() {
    const active = this._activeSetup();
    if (!active || !Array.isArray(this.planSimulation?.setups)) return null;
    return (
      this.planSimulation.setups.find((s) => s.setup_index === active.setup_index) ||
      this.planSimulation.setups[this.setupIdx] ||
      null
    );
  }

  _getSetupCompare(setup) {
    if (!setup || !Array.isArray(this.gcodeCompare?.setups)) return null;
    return this.gcodeCompare.setups.find((s) => s.setup_index === setup.setup_index) || null;
  }

  _getAllDivergences() {
    if (!this.gcodeCompare) return [];
    if (Array.isArray(this.gcodeCompare.divergences) && this.gcodeCompare.divergences.length > 0) {
      return this.gcodeCompare.divergences;
    }
    const out = [];
    for (const s of this.gcodeCompare.setups || []) {
      if (Array.isArray(s.divergences)) out.push(...s.divergences);
    }
    return out;
  }

  _getSetupDivergences(setup) {
    if (!setup || !this.gcodeCompare) return [];
    const sc = this._getSetupCompare(setup);
    if (Array.isArray(sc?.divergences) && sc.divergences.length > 0) {
      return sc.divergences;
    }
    return (this.gcodeCompare.divergences || []).filter((d) => d && d.setup_index === setup.setup_index);
  }

  setSimSource(nextSource) {
    const normalized =
      nextSource === 'gcode' || nextSource === 'compare' ? nextSource : 'plan';
    const effective =
      normalized !== 'plan' && !this.gcodeSimulation ? 'plan' : normalized;
    if (effective === this.simSource) return;

    const prevSetup = this._activeSetup();
    const prevSetupNumber = prevSetup?.setup_index ?? null;
    const prevTotal = prevSetup?.segments?.length || 0;
    const wasAtEnd = prevTotal === 0 || this.playPos >= prevTotal - 0.01;
    const progress = prevTotal > 0 ? clamp(this.playPos / prevTotal, 0, 1) : 1;

    this.simSource = effective;
    this.simulation =
      effective === 'plan'
        ? this.planSimulation
        : (this.gcodeSimulation || this.planSimulation);

    const setups = this.simulation?.setups || [];
    if (setups.length > 0) {
      const matchedIdx =
        prevSetupNumber !== null
          ? setups.findIndex((s) => s.setup_index === prevSetupNumber)
          : -1;
      this.setupIdx = matchedIdx >= 0 ? matchedIdx : clamp(this.setupIdx, 0, setups.length - 1);
    } else {
      this.setupIdx = 0;
    }

    const nextTotal = this._activeSetup()?.segments?.length || 0;
    this.playPos = wasAtEnd ? nextTotal : clamp(progress * nextTotal, 0, nextTotal);

    this._resetMillCarveState();
    this._glMeshKey = '';
    this._glFixtureKey = '';
    this._glBaseKey = '';
    this._glToolKey = '';
    this._confirmedCheckpoints.clear();
    this._activeCheckpointSegIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._pendingNextSetupIdx = -1;
    this._lastNotifiedStepKey = null;
    this._lastNotifiedGcodeKey = null;
    this.focusedDivergence = null;
    this.clearFocusedOperation();

    this._updateChrome();
    this._notifyCurrentStep();
    try {
      this.onSimSourceChange(effective);
    } catch (_e) { /* ignore */ }
    this.render();
  }

  jumpToDivergence(div) {
    if (!div || !this.simulation?.setups) return;
    if (this.simSource !== 'compare' && this.gcodeSimulation) {
      this.setSimSource('compare');
    }
    const setups = this.simulation?.setups || [];
    const idx = setups.findIndex((s) => s.setup_index === div.setup_index);
    if (idx >= 0 && idx !== this.setupIdx) {
      this.setupIdx = idx;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
    }
    this.pause({ silent: true });
    this.clearFocusedOperation();
    this.focusedDivergence = div;
    const setup = this._activeSetup();
    const segs = setup?.segments || [];
    if (div.gcode_line > 0 && segs.length > 0) {
      const segIdx = segs.findIndex((s) => Number(s.gcode_line) === Number(div.gcode_line));
      if (segIdx >= 0) {
        this.playPos = clamp(segIdx === segs.length - 1 ? segs.length : segIdx + 0.99, 0, segs.length);
      }
    }
    this._invalidateExactFrameForSetupSwitch();
    this._updateChrome();
    this._notifyCurrentStep();
    this.render();
  }

  setCameraPreset(preset, { silent = false } = {}) {
    this._camAnim = null;
    this._activeCamPreset = preset || 'iso';
    const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
    const isIntegrex = this._activeSetup()?.mill5?.kinematics === 'integrex_mill_turn_bc';
    if (is2DLathe) {
      this.latheZoom = 1.0;
      this.lathePanX = 0;
      this.lathePanY = 0;
    } else {
      if (preset === 'top') {
        this.yaw = 0;
        this.pitch = 1.54;
      } else if (preset === 'front') {
        this.yaw = 0;
        this.pitch = 0.06;
      } else if (preset === 'side' || preset === 'right') {
        this.yaw = -Math.PI * 0.5;
        this.pitch = 0.08;
      } else if (isIntegrex) {
        // Real Mazak INTEGREX operator isometric view: Main Chuck left, Sub-Spindle right, B-axis head above
        this.yaw = -0.34;
        this.pitch = 0.34;
      } else {
        this.yaw = -0.66;
        this.pitch = 0.58;
      }
      this.millZoom = 1.0;
      this.millPanX = 0;
      this.millPanY = 0;
    }
    if (!silent) this.render();
  }

  selectSetup(setupNumber) {
    if (!this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === setupNumber);
    if (idx === -1) return;
    this.setupIdx = idx;
    this._resetMillCarveState();
    this._glMeshKey = '';
    this._glFixtureKey = '';
    this._confirmedCheckpoints.clear();
    this._activeCheckpointSegIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._pendingNextSetupIdx = -1;
    this._focusedRefAxis = null;
    this._camAnim = null;
    this.clearFocusedOperation();
    this._measure?.handleContextChange();
    const total = this._activeSetup()?.segments?.length || 0;
    this.playPos = total;
    this._invalidateExactFrameForSetupSwitch();
    this._updateChrome();
    if (this.simSource !== 'plan') this._notifyCurrentStep();
    this.render();
  }

  focusReferencingAxis(setupNumber, axis = null, { expandCard = true, animateCamera = true } = {}) {
    if (!this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === setupNumber);
    if (idx !== -1 && idx !== this.setupIdx) {
      this.setupIdx = idx;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
      this._confirmedCheckpoints.clear();
      this._activeCheckpointSegIdx = -1;
      this._dismissedCheckpointSegIdx = -1;
      this._pendingNextSetupIdx = -1;
      const total = this._activeSetup()?.segments?.length || 0;
      this.playPos = total;
      this._invalidateExactFrameForSetupSwitch();
    }
    const setup = this._activeSetup();
    if (!setup) return;

    const ref = setup.referencing || null;
    const axObj = axis && ref?.axes ? ref.axes.find((a) => a.axis === axis) : null;
    const total = setup.segments?.length || 0;
    if (
      axObj &&
      ref?.has_preliminary_cut &&
      ref?.locate_at_segment != null &&
      axObj.active_from_segment > 0 &&
      Math.floor(this.playPos) < axObj.active_from_segment
    ) {
      this.pause({ silent: true });
      this.playPos = clamp(Number(ref.locate_at_segment), 0, total);
      this._glFixtureKey = '';
    }

    this.showDatums = true;
    if (this._mobileMode) this._mobileShowDatumLabels = true;
    this.datumsToggleBtnEl?.classList.add('active');
    this._focusedRefAxis = axObj ? axObj.axis : null;

    if (expandCard && this.handoffCardEl) {
      this._handoffCollapsed = false;
      this.handoffCardEl.classList.remove('collapsed');
      this.handoffHdrEl?.setAttribute('aria-expanded', 'true');
      if (this.handoffCaretEl) this.handoffCaretEl.innerHTML = '&#9662;';
    }

    this._updateChrome();
    if (animateCamera && this._focusedRefAxis) {
      this._animateCameraForRefAxis(this._focusedRefAxis);
    }
    this.render();
  }

  _animateCameraForRefAxis(axis) {
    const is2DLathe = this.simulation?.flavor === 'lathe' && this.latheView !== '3d';
    if (is2DLathe) return;
    if (axis === 'x' || axis === 'y') {
      // Top-down XY inspection angle
      this._camAnim = { targetYaw: 0, targetPitch: 1.50, targetZoom: 1.04, targetPanX: 0, targetPanY: 0 };
    } else if (axis === 'z') {
      // Front-right side elevation for Z parallels / top height
      this._camAnim = { targetYaw: -0.46, targetPitch: 0.22, targetZoom: 1.04, targetPanX: 0, targetPanY: 0 };
    } else if (axis === 'rot') {
      // Rear-isometric looking cleanly at the +Y fixed-jaw edge
      this._camAnim = { targetYaw: -2.48, targetPitch: 0.50, targetZoom: 1.04, targetPanX: 0, targetPanY: 0 };
    } else {
      this._camAnim = { targetYaw: -0.66, targetPitch: 0.58, targetZoom: 1.0, targetPanX: 0, targetPanY: 0 };
    }
  }

  setShowToolpaths(enabled, { silent = false } = {}) {
    this.showToolpaths = Boolean(enabled);
    this._syncToolpathScopeChrome();
    this._syncCustomerToggleChrome();
    this._syncLegend();
    this._syncMobileLayersBadge();
    if (this._mobileActiveSheet === 'sheetA') this._syncMobileSheetA();
    if (!silent) this.render();
  }

  _syncCustomerToggleChrome() {
    const wrap = this.hostEl?.querySelector('[data-el="viz-cust-toggles"]');
    if (!wrap) return;
    const hasAlerts = ((this.simulation?.collisions?.length || 0) > 0) || ((this.gouges?.length || 0) > 0);
    const hasMesh = Boolean(this.targetCadMesh && (this.targetCadMesh.positions_f32_b64 || this.targetCadMesh.pos_f32_b64 || this.targetCadMesh.triangles));
    const hasDev = Boolean(hasMesh && (this.stepDeviation?.available || (this._exactClient && this._exactSessionId > 0)));
    if (this.rootEl) {
      this.rootEl.classList.toggle('viz-cust-step-active', Boolean((hasMesh && this.showTargetCad) || (hasDev && this.showStepDiff)));
    }
    const states = {
      datums: { on: Boolean(this.showDatums), show: true, onTip: 'Hide datum labels', offTip: 'Show datum labels' },
      alerts: { on: Boolean(this.showCollisionLabels), show: hasAlerts, onTip: 'Hide collision labels', offTip: 'Show collision labels' },
      stock: { on: Boolean(this.showStockGhost), show: true, onTip: 'Hide stock outline', offTip: 'Show stock outline' },
      fixtures: { on: Boolean(this.showFixtures), show: true, onTip: 'Hide fixtures', offTip: 'Show fixtures' },
      toolpaths: { on: Boolean(this.showToolpaths), show: true, onTip: 'Hide toolpaths', offTip: 'Show toolpaths' },
      targetcad: { on: Boolean(this.showTargetCad), show: hasMesh, onTip: 'Hide STEP overlay', offTip: 'Show STEP overlay' },
      stepdiff: { on: Boolean(this.showStepDiff), show: hasDev, onTip: 'Hide 3D STEP diff', offTip: 'Show 3D STEP diff' },
    };
    wrap.querySelectorAll('[data-cust-toggle]').forEach((btn) => {
      const cfg = states[btn.dataset.custToggle];
      if (!cfg) return;
      btn.style.display = cfg.show ? '' : 'none';
      btn.classList.toggle('active', cfg.on);
      btn.setAttribute('aria-pressed', cfg.on ? 'true' : 'false');
      btn.setAttribute('data-tip', cfg.on ? cfg.onTip : cfg.offTip);
    });
  }

  setShowRapids(enabled, { silent = false } = {}) {
    this.showRapids = Boolean(enabled);
    this._syncToolpathScopeChrome();
    this._syncLegend();
    this._syncMobileLayersBadge();
    if (this._mobileActiveSheet === 'sheetA') this._syncMobileSheetA();
    if (!silent) this.render();
  }

  setToolpathScope(scope, { silent = false } = {}) {
    const next = scope === 'step' || scope === 'setup' ? scope : 'op';
    if (next === this.toolpathScope) {
      this._syncToolpathScopeChrome();
      return;
    }
    this.toolpathScope = next;
    this._cachedToolpathRange = null;
    this._syncToolpathScopeChrome();
    if (this._mobileActiveSheet === 'sheetA') this._syncMobileSheetA();
    if (!silent && (this.showToolpaths || this.showRapids)) {
      this.render();
    }
  }

  setFocusedOperation(opts = null) {
    if (!opts) {
      return this.clearFocusedOperation({ render: true });
    }
    const rawLine = Number(opts.line ?? opts.sourceLine ?? opts.source_line ?? 0);
    const nextLine = Number.isFinite(rawLine) && rawLine > 0 ? Math.trunc(rawLine) : null;
    const rawStep = opts.stepIndex ?? opts.step_index;
    const nextStep =
      rawStep !== null && rawStep !== undefined && Number.isFinite(Number(rawStep))
        ? Number(rawStep)
        : null;
    const rawSetup = opts.setupIndex ?? opts.setup_index;
    const nextSetup =
      rawSetup !== null && rawSetup !== undefined && Number.isFinite(Number(rawSetup))
        ? Number(rawSetup)
        : null;

    const setup = this._activeSetup();
    if (setup && nextSetup !== null && setup.setup_index !== nextSetup) {
      return false;
    }

    const segs = setup?.segments || [];
    let matched = false;
    let resolvedLine = nextLine;
    let resolvedStep = nextStep;

    if (segs.length > 0) {
      const opGroups = this._getSegmentOpGroups(segs);
      const lineMatched = Boolean(nextLine !== null && opGroups?.bySourceLine.has(nextLine));
      const stepMatched = Boolean(nextStep !== null && opGroups?.byStepIndex.has(nextStep));
      matched = lineMatched || stepMatched;
      resolvedLine = lineMatched ? nextLine : null;
      resolvedStep = stepMatched ? nextStep : null;
      if (lineMatched && resolvedStep === null) {
        const gids = opGroups.bySourceLine.get(nextLine);
        const firstGrp = gids?.length ? opGroups.groups[gids[0]] : null;
        if (firstGrp) resolvedStep = firstGrp.stepIndex;
      }
    }

    const changed = this.focusedOpLine !== resolvedLine || this.focusedStepIndex !== resolvedStep;
    this.focusedOpLine = resolvedLine;
    this.focusedStepIndex = resolvedStep;
    if (changed) {
      this._cachedToolpathRange = null;
      if (this.showToolpaths || this.showRapids) {
        this.render();
      }
    }
    return matched;
  }

  clearFocusedOperation({ render = false } = {}) {
    const had = this.focusedOpLine !== null || this.focusedStepIndex !== null;
    this.focusedOpLine = null;
    this.focusedStepIndex = null;
    if (had) {
      this._cachedToolpathRange = null;
      if (render && (this.showToolpaths || this.showRapids)) {
        this.render();
      }
    }
    return had;
  }

  _syncToolpathScopeChrome() {
    const showAny = Boolean(this.showToolpaths || this.showRapids);
    if (this.toolpathsToggleBtnEl) {
      this.toolpathsToggleBtnEl.classList.toggle('active', Boolean(this.showToolpaths));
      this.toolpathsToggleBtnEl.setAttribute('aria-pressed', String(Boolean(this.showToolpaths)));
    }
    if (this.rapidsToggleBtnEl) {
      this.rapidsToggleBtnEl.classList.toggle('active', Boolean(this.showRapids));
      this.rapidsToggleBtnEl.setAttribute('aria-pressed', String(Boolean(this.showRapids)));
    }
    if (this.tpScopeEl) {
      this.tpScopeEl.style.display = showAny ? '' : 'none';
      this.tpScopeEl.querySelectorAll('[data-action="tp-scope"]').forEach((btn) => {
        const on = btn.dataset.scope === this.toolpathScope;
        btn.classList.toggle('active', on);
        btn.setAttribute('aria-pressed', String(on));
      });
    }
    if (this.mATpScopeEl) {
      this.mATpScopeEl.style.display = showAny ? '' : 'none';
      this.mATpScopeEl.querySelectorAll('[data-action="tp-scope"]').forEach((btn) => {
        const on = btn.dataset.scope === this.toolpathScope;
        btn.classList.toggle('active', on);
        btn.setAttribute('aria-pressed', String(on));
      });
    }
  }

  _getSegmentOpGroups(segs) {
    if (!Array.isArray(segs) || segs.length === 0) return null;
    let cached = this._opGroupsCache.get(segs);
    if (!cached) {
      cached = computeSegmentOpGroups(segs);
      this._opGroupsCache.set(segs, cached);
    }
    return cached;
  }

  _getVisibleToolpathRange(segs, opGroups) {
    if (!Array.isArray(segs) || segs.length === 0) return null;
    const total = segs.length;
    const scope = this.toolpathScope || 'op';
    const fLine = this.focusedOpLine || 0;
    const fStep = this.focusedStepIndex ?? null;
    let activeKey = -1;
    if (scope !== 'setup') {
      const segIdx = _resolvePlayPosSegmentIndex(this.playPos, total);
      activeKey =
        scope === 'op'
          ? (opGroups && segIdx >= 0 ? opGroups.segmentGroupIds[segIdx] : segIdx)
          : (segIdx >= 0 ? (Number.isFinite(Number(segs[segIdx]?.step_index)) ? Number(segs[segIdx].step_index) : 0) : -1);
    }
    if (
      this._cachedToolpathRange &&
      this._cachedToolpathRangeSegs === segs &&
      this._cachedToolpathRangeScope === scope &&
      this._cachedToolpathRangeActiveKey === activeKey &&
      this._cachedToolpathRangeFocusLine === fLine &&
      this._cachedToolpathRangeFocusStep === fStep
    ) {
      return this._cachedToolpathRange;
    }
    const range = resolveVisibleToolpathRange(segs, opGroups, {
      scope,
      playPos: this.playPos,
      focusedLine: fLine > 0 ? fLine : null,
      focusedStepIndex: fStep,
    });
    this._cachedToolpathRange = range;
    this._cachedToolpathRangeSegs = segs;
    this._cachedToolpathRangeScope = scope;
    this._cachedToolpathRangeActiveKey = activeKey;
    this._cachedToolpathRangeFocusLine = fLine;
    this._cachedToolpathRangeFocusStep = fStep;
    return range;
  }

  _resolveComparePlanRange(planSegs, activeVis, fullCount, total) {
    if (!Array.isArray(planSegs) || planSegs.length === 0) return null;
    const opGroups = this._getSegmentOpGroups(planSegs);
    if (!activeVis || activeVis.scope === 'setup') {
      return {
        opGroups,
        vis: resolveVisibleToolpathRange(planSegs, opGroups, {
          scope: 'setup',
          playPos: planSegs.length,
        }),
      };
    }
    const scaledPlayPos =
      fullCount >= total
        ? planSegs.length
        : (this.playPos / Math.max(1, total)) * planSegs.length;
    const vis = resolveVisibleToolpathRange(planSegs, opGroups, {
      scope: activeVis.scope,
      playPos: scaledPlayPos,
      focusedLine: activeVis.sourceLine || this.focusedOpLine || null,
      focusedStepIndex: activeVis.stepIndex ?? this.focusedStepIndex ?? null,
    });
    return { opGroups, vis };
  }

  _matchesVisRange(i, seg, opGroups, vis) {
    if (!vis || vis.scope === 'setup') return true;
    if (vis.scope === 'op') {
      return opGroups ? opGroups.segmentGroupIds[i] === vis.opGroupId : true;
    }
    if (vis.scope === 'step') {
      const sIdx = Number.isFinite(Number(seg?.step_index)) ? Number(seg.step_index) : 0;
      return sIdx === vis.stepIndex;
    }
    return true;
  }

  _shouldDrawSegment(seg, { isPlanCompare = false } = {}) {
    if (!seg) return false;
    if (seg.kind === 'pause' || seg.kind === 'tailstock_engage' || seg.kind === 'tailstock_retract') {
      return false;
    }
    if (!isPlanCompare && seg.collision) return true;
    if (seg.kind === 'rapid') return Boolean(this.showRapids);
    return Boolean(this.showToolpaths);
  }

  jumpToStep(setupNumber, stepNumber) {
    if (!this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === setupNumber);
    if (idx !== -1 && idx !== this.setupIdx) {
      this.setupIdx = idx;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
      this._confirmedCheckpoints.clear();
    }
    const setup = this._activeSetup();
    if (!setup) return;

    this.pause({ silent: true });
    this.clearFocusedOperation();
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    const segs = setup.segments || [];
    let lastSegIdx = -1;
    for (let i = 0; i < segs.length; i++) {
      if (segs[i].step_index === stepNumber) lastSegIdx = i;
    }
    this.playPos = lastSegIdx >= 0 ? lastSegIdx + 1 : segs.length;
    this._invalidateExactFrameForSetupSwitch();
    this._updateChrome();
    if (this.simSource !== 'plan') this._notifyCurrentStep();
    this.render();
  }

  jumpToCollision(collision, { silent = false } = {}) {
    if (!collision || !this.simulation?.setups) return;
    const idx = this.simulation.setups.findIndex((s) => s.setup_index === collision.setup_index);
    if (idx !== -1) {
      this.setupIdx = idx;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
    }
    this.pause({ silent: true });
    this.clearFocusedOperation();
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this.focusedCollision = collision;
    const total = this._activeSetup()?.segments?.length || 0;
    const target = typeof collision.move_index === 'number' ? collision.move_index + 1 : total;
    this.playPos = clamp(target, 0, total);
    this._invalidateExactFrameForSetupSwitch();
    this._updateChrome();
    this.render();
    if (!silent) this._notifyCurrentStep();
  }

  _syncDiagnosticToggle() {
    if (!this.diagToggleBtnEl) return;
    const count = (this.diagnostics || []).filter((d) => d && d.location).length;
    if (count > 0) {
      this.diagToggleBtnEl.style.display = 'inline-flex';
      this.diagToggleBtnEl.textContent = `Issues (${count})`;
      this.diagToggleBtnEl.classList.toggle('active', this.showDiagnostics);
    } else {
      this.diagToggleBtnEl.style.display = 'none';
    }
  }

  _setupDiagnostics(setup) {
    if (!setup || !Array.isArray(this.diagnostics) || this.diagnostics.length === 0) return [];
    const setups = this.simulation?.setups || [];
    return this.diagnostics.filter((d) => {
      if (!d || !d.location) return false;
      const loc = d.location;
      if (loc.setup_index !== undefined && loc.setup_index !== null) {
        return loc.setup_index === setup.setup_index || setups[loc.setup_index] === setup;
      }
      if (d.setup && setup.title) {
        return d.setup === setup.title;
      }
      return setups.length <= 1 || this.setupIdx === 0;
    });
  }

  focusDiagnostic(diag) {
    if (!diag) return;
    const setups = this.simulation?.setups || [];
    let targetIdx = -1;
    const loc = diag.location;
    if (loc && loc.setup_index !== undefined && loc.setup_index !== null) {
      targetIdx = setups.findIndex((s) => s.setup_index === loc.setup_index);
      if (targetIdx === -1 && loc.setup_index >= 0 && loc.setup_index < setups.length) {
        targetIdx = loc.setup_index;
      }
    }
    if (targetIdx === -1 && diag.setup) {
      targetIdx = setups.findIndex((s) => s.title === diag.setup);
    }
    if (targetIdx >= 0 && targetIdx !== this.setupIdx) {
      this.setupIdx = targetIdx;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
      this.playPos = this._activeSetup()?.segments?.length || 0;
    }
    this.pause({ silent: true });
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this.showDiagnostics = true;
    this.focusedDiagnostic = diag;

    const setup = this._activeSetup();
    const segs = setup?.segments || [];
    const total = segs.length;
    if (total > 0 && this.playPos <= 0) {
      this.playPos = total;
    }
    this._invalidateExactFrameForSetupSwitch();
    this._syncDiagnosticToggle();
    this._syncCustomerToggleChrome();
    this._updateChrome();
    this.render();
  }

  _hitTestDiag(mx, my, extraRadius = 4) {
    const pad = Math.max(0, extraRadius - 4);
    for (let i = this._hitDiagBoxes.length - 1; i >= 0; i--) {
      const hit = this._hitDiagBoxes[i];
      if (Math.hypot(mx - hit.x, my - hit.y) <= (hit.r || 12) + extraRadius) {
        return hit;
      }
      if (Array.isArray(hit.box) && hit.box.length === 4) {
        const [bx, by, bw, bh] = hit.box;
        if (mx >= bx - pad && mx <= bx + bw + pad && my >= by - pad && my <= by + bh + pad) {
          return hit;
        }
      }
    }
    return null;
  }

  _showDiagTooltip(diag, mx, my) {
    if (!this.diagTooltipEl || !diag) return;
    const esc = (s) =>
      String(s ?? '')
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;');
    const isWarn = diag.severity === 'warning';
    const sevLabel = isWarn ? 'WARNING' : 'ERROR';
    const ctxStr = [diag.setup, diag.step].filter(Boolean).join(' \u2192 ');
    const loc = diag.location;
    let coordStr = '';
    if (loc) {
      if (loc.dia != null && this.simulation?.flavor === 'lathe') {
        coordStr = `\u00D8${Number(loc.dia).toFixed(2)}mm  Z${Number(loc.z || 0).toFixed(2)}mm`;
      } else {
        coordStr = `X${Number(loc.x || 0).toFixed(2)}  Y${Number(loc.y || 0).toFixed(2)}  Z${Number(loc.z || 0).toFixed(2)}`;
      }
    }
    this.diagTooltipEl.className = `viz-diag-tooltip ${isWarn ? 'is-warning' : 'is-error'}`;
    this.diagTooltipEl.style.borderLeftColor = '';
    this.diagTooltipEl.innerHTML = `
      <div class="viz-diag-tt-head">
        <span class="viz-diag-tt-code">${esc(sevLabel)} ${esc(diag.code || '')}</span>
        ${coordStr ? `<span class="viz-diag-tt-coord">${esc(coordStr)}</span>` : ''}
      </div>
      ${ctxStr ? `<div class="viz-diag-tt-ctx">${esc(ctxStr)}</div>` : ''}
      <div class="viz-diag-tt-msg">${esc(diag.message || '')}</div>
      ${diag.hint ? `<div class="viz-diag-tt-hint"><strong>Hint:</strong> ${esc(diag.hint)}</div>` : ''}
    `;
    this.diagTooltipEl.style.display = 'block';
    const stageW = this.stageEl?.clientWidth || 600;
    const stageH = this.stageEl?.clientHeight || 400;
    const ttW = this.diagTooltipEl.offsetWidth || 280;
    const ttH = this.diagTooltipEl.offsetHeight || 110;
    let left = mx + 16;
    let top = my + 14;
    if (left + ttW > stageW - 10) left = Math.max(10, mx - ttW - 16);
    if (top + ttH > stageH - 10) top = Math.max(10, my - ttH - 14);
    this.diagTooltipEl.style.left = `${Math.round(left)}px`;
    this.diagTooltipEl.style.top = `${Math.round(top)}px`;
  }

  _hideDiagTooltip() {
    this.hoveredDiagnostic = null;
    if (this.diagTooltipEl) {
      this.diagTooltipEl.style.display = 'none';
    }
  }

  togglePlay() {
    if (this.playing) {
      this.pause();
    } else {
      const setups = this.simulation?.setups || [];
      if (setups.length === 0) return;

      // Pressing Play while stopped on an inter-setup Cycle Start or segment checkpoint confirms & resumes
      if (this._pendingNextSetupIdx >= 0 || this._activeCheckpointSegIdx >= 0) {
        this._confirmActiveCheckpoint();
        return;
      }

      const total = this._activeSetup()?.segments?.length || 0;
      if (total === 0) return;
      if (this.playPos >= total - 0.01) {
        const atLastSetup = this.setupIdx >= setups.length - 1;
        if (atLastSetup && this.stages.length > 1 && this.stageIdx >= this.stages.length - 1) {
          this.setStage(0, { playPos: 0, keepPlaying: true });
          return;
        }
        if (atLastSetup && setups.length > 1) {
          this.setupIdx = 0;
          this._carveCacheKey = '';
          this._glMeshKey = '';
          this._glFixtureKey = '';
        }
        this.playPos = 0;
        this._confirmedCheckpoints.clear();
        this._activeCheckpointSegIdx = -1;
        this._dismissedCheckpointSegIdx = -1;
        this._pendingNextSetupIdx = -1;
        this._invalidateExactFrameForSetupSwitch();
        this._updateChrome();
      }
      if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';
      this.clearFocusedOperation();
      this.playing = true;
      this._lastTs = performance.now();
      this._syncPlayBtnLabel();
    }
  }

  _confirmActiveCheckpoint() {
    // 1. Inter-setup transition confirmation (Op N complete -> Cycle Start Op N+1)
    if (this._pendingNextSetupIdx >= 0 && this.simulation?.setups?.[this._pendingNextSetupIdx]) {
      this.setupIdx = this._pendingNextSetupIdx;
      this._pendingNextSetupIdx = -1;
      this._carveCacheKey = '';
      this._glMeshKey = '';
      this._glFixtureKey = '';
      this._confirmedCheckpoints.clear();
      this._activeCheckpointSegIdx = -1;
      this._dismissedCheckpointSegIdx = -1;
      this.playPos = 0;
      if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';
      this._invalidateExactFrameForSetupSwitch();
      this._updateChrome();
      const nextTotal = this._activeSetup()?.segments?.length || 0;
      if (nextTotal > 0) {
        this.playing = true;
        this._lastTs = performance.now();
        this._syncPlayBtnLabel();
      }
      this._notifyCurrentStep();
      this.render();
      return;
    }

    // 2. Intra-setup checkpoint confirmation (reclamp / locate_datum / guided_capture / clamp_swap)
    const setup = this._activeSetup();
    const segs = setup?.segments || [];
    const total = segs.length;
    if (total === 0) return;

    const idx = this._activeCheckpointSegIdx >= 0
      ? this._activeCheckpointSegIdx
      : clamp(Math.ceil(this.playPos) - 1, 0, total - 1);
    if (this._getSegmentCheckpoint(setup, idx)) {
      this._confirmedCheckpoints.add(`${this.setupIdx}:${idx}`);
    }
    this._activeCheckpointSegIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    if (this.cpPanelEl) this.cpPanelEl.style.display = 'none';

    // Advance past this checkpoint segment so fixture/datum changes apply RIGHT on click!
    if (this.playPos < idx + 1) {
      this.playPos = Math.min(total, idx + 1);
    }

    // Force immediate 3D fixture & solid refresh (jaws snap closed, clamps vanish, datum markers light up)
    this._glFixtureKey = '';
    this._glMeshKey = '';

    if (this.playPos < total - 0.01) {
      this.playing = true;
      this._lastTs = performance.now();
      this._syncPlayBtnLabel();
    }
    this.scrubberEl.value = String(Math.floor(this.playPos));
    this._notifyCurrentStep();
    this.render();
  }

  _getSegmentCheckpoint(setup, idx) {
    const segs = setup?.segments || [];
    if (idx < 0 || idx >= segs.length) return null;
    const seg = segs[idx];
    if (!seg) return null;
    if (seg.checkpoint) return seg.checkpoint;

    // Manual lathe tailstock engage / retract stop (M00 operator checklist)
    const isTsEngage = seg.kind === 'tailstock_engage';
    const isTsRetract = seg.kind === 'tailstock_retract';
    if (isTsEngage || isTsRetract) {
      const L = setup.lathe;
      const ev = Array.isArray(L?.tailstock_events)
        ? L.tailstock_events.find((e) => this._resolveTailstockEventSegIdx(e, segs) === idx)
        : null;
      const mode = seg.mode || ev?.mode || (seg.is_checkpoint ? 'manual' : 'auto');
      const isManual = Boolean(seg.is_checkpoint || mode === 'manual');
      if (!isManual) return null;

      const cz = Number.isFinite(seg.tailstock_z)
        ? seg.tailstock_z
        : (Number.isFinite(ev?.center_z_mm) ? ev.center_z_mm : 0);
      if (isTsEngage) {
        return {
          kind: 'tailstock_manual',
          title: seg.step_title || 'Manual Tailstock Engage',
          checklist: [
            'Verify center-drilled hole is clean and free of chips',
            `Advance tailstock live center into center hole (Z${cz.toFixed(1)}mm)`,
            'Verify thrust pressure and lock tailstock quill lever',
            'Confirm tool & turret clearance before resuming spindle',
          ],
          confirm_label: 'Confirm Engaged & Resume',
        };
      }
      return {
        kind: 'tailstock_manual',
        title: seg.step_title || 'Manual Tailstock Retract',
        checklist: [
          'Unlock tailstock quill lock lever',
          'Retract tailstock live center & quill cleanly clear of bar (+Z)',
          'Verify clearance for parting / unload and press Resume',
        ],
        confirm_label: 'Confirm Retracted & Resume',
      };
    }
    return null;
  }

  _resolveTailstockEventSegIdx(ev, segs) {
    if (!ev) return -1;
    const n = segs?.length || 0;
    const raw = ev.segment_index;
    if (typeof raw !== 'number' || !Number.isFinite(raw)) return -1;
    const wantKind = ev.action === 'retract' ? 'tailstock_retract' : 'tailstock_engage';
    if (raw >= 0 && raw < n && segs[raw]?.kind === wantKind) return raw;
    if (raw >= 1 && raw - 1 < n && segs[raw - 1]?.kind === wantKind) return raw - 1;
    return clamp(Math.floor(raw), 0, Math.max(0, n - 1));
  }

  _effectiveFixtureCount(setup, fullCount) {
    if (!this.autoPause) return fullCount;
    const segs = setup?.segments || [];
    const idx = Math.floor(this.playPos);
    if (
      idx >= 0 &&
      idx < segs.length &&
      fullCount === idx &&
      this._getSegmentCheckpoint(setup, idx) &&
      !this._confirmedCheckpoints.has(`${this.setupIdx}:${idx}`)
    ) {
      return idx - 1;
    }
    return fullCount;
  }

  _syncCheckpointPanel() {
    if (!this.cpPanelEl) return;
    if (this.customerMode || !this.autoPause) {
      this.cpPanelEl.style.display = 'none';
      this._activeCheckpointSegIdx = -1;
      this._pendingNextSetupIdx = -1;
      return;
    }
    const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');

    // 1. Setup Transition / Cycle Start Panel between consecutive setups
    if (this._pendingNextSetupIdx >= 0) {
      const setups = this.simulation?.setups || [];
      const curSetup = this._activeSetup();
      const nextSetup = setups[this._pendingNextSetupIdx];
      if (curSetup && nextSetup) {
        const curWO = curSetup.mill?.work_offset || curSetup.mill?.handoff?.work_offset || `G5${3 + curSetup.setup_index}`;
        const nextWO = nextSetup.mill?.work_offset || nextSetup.mill?.handoff?.work_offset || `G5${3 + nextSetup.setup_index}`;
        const woSuffix = curWO && nextWO ? ` · ${curWO} → ${nextWO}` : '';

        const whType = nextSetup.mill?.workholding_type || '';
        const whNames = {
          vise: 'hard vise jaws & parallels',
          soft_jaws: 'milled stepped soft jaws',
          strap_clamps: 'table strap clamps',
          toe_clamps: 'low-profile end toe clamps',
          dowel_subplate: 'dowel-pin grid fixture subplate',
        };
        const whLabel = whNames[whType] || (whType ? whType.replace(/_/g, ' ') : `Op ${nextSetup.setup_index} workholding`);
        const flipInstruction = nextSetup.mill?.handoff?.flip_note
          || `Flip and seat workpiece in ${whLabel} for Op ${nextSetup.setup_index}`;

        const items = [
          `Unclamp finished Op ${curSetup.setup_index} part and clear chips`,
          flipInstruction,
          `Confirm work offset (${nextWO}) and clear work zone`,
          `Press Cycle Start to begin Op ${nextSetup.setup_index}`,
        ];

        this._activeCheckpointSegIdx = -1;
        this.cpBadgeEl.textContent = `OP ${curSetup.setup_index} COMPLETE → OP ${nextSetup.setup_index} CYCLE START${woSuffix}`;
        this.cpTitleEl.textContent = `Setup ${nextSetup.setup_index}: ${nextSetup.title || `Op ${nextSetup.setup_index}`}`;
        this.cpListEl.innerHTML = items
          .map((line) => (
            `<li><label class="viz-cp-item"><input type="checkbox" checked /><span>${esc(String(line).replace(/^\d+\.\s*/, ''))}</span></label></li>`
          ))
          .join('');
        this.cpPanelEl.classList.add('is-confirmed');
        this.cpPanelEl.classList.remove('is-guided-capture');
        this.cpPanelEl.classList.remove('is-operator-seed');
        this.cpStatusEl.textContent = `Ready for Op ${nextSetup.setup_index} Cycle Start`;
        this.cpConfirmBtnEl.innerHTML = `&#9654; Confirm Flip &amp; Cycle Start (Op ${nextSetup.setup_index})`;
        this.cpPanelEl.style.display = 'flex';
        return;
      }
      this._pendingNextSetupIdx = -1;
    }

    // 2. Segment M00 / #3006 Checkpoint Panel
    const setup = this._activeSetup();
    const segs = setup?.segments || [];
    if (!setup || segs.length === 0 || this.playPos <= 0) {
      this.cpPanelEl.style.display = 'none';
      this._activeCheckpointSegIdx = -1;
      return;
    }

    const idx = clamp(Math.ceil(this.playPos) - 1, 0, segs.length - 1);
    const seg = segs[idx];
    const cp = this._getSegmentCheckpoint(setup, idx);
    if (!cp || idx === this._dismissedCheckpointSegIdx) {
      this.cpPanelEl.style.display = 'none';
      this._activeCheckpointSegIdx = -1;
      return;
    }

    this._activeCheckpointSegIdx = idx;
    const key = `${this.setupIdx}:${idx}`;
    const isConfirmed = this._confirmedCheckpoints.has(key);
    const isGuidedCapture = cp.kind === 'guided_capture';
    const isOperatorSeed = cp.kind === 'operator_seed';
    const kindLabel = String(cp.kind || 'checkpoint').replace(/_/g, ' ').toUpperCase();
    const woLabel = cp.work_offset ? ` · ${cp.work_offset}` : '';

    this.cpBadgeEl.textContent = isOperatorSeed
      ? `SEED · JOG OVER FIRST FEATURE${woLabel}`
      : isGuidedCapture
        ? `#3006 · GUIDED MACRO CAPTURE${cp.work_offset ? ` → ${cp.work_offset}` : ''}`
        : `M00 · ${kindLabel}${woLabel}`;
    this.cpTitleEl.textContent = cp.title || seg.step_title || (
      isOperatorSeed
        ? 'Seed Probe Over First Feature'
        : isGuidedCapture
          ? 'Guided Position Capture'
          : 'Operator Checkpoint'
    );

    const items = Array.isArray(cp.checklist) && cp.checklist.length > 0
      ? cp.checklist
      : [cp.action || (
        isOperatorSeed
          ? 'Jog touch probe roughly over the first reference feature (±2mm) and press Cycle Start.'
          : isGuidedCapture
            ? 'Jog spindle/indicator to reference feature and press Cycle Start to capture #5021-#5023 -> G10 L2.'
            : 'Verify workholding and part datum before resuming.'
      )];
    this.cpListEl.innerHTML = items
      .map((line) => (
        `<li><label class="viz-cp-item"><input type="checkbox" checked /><span>${esc(String(line).replace(/^\d+\.\s*/, ''))}</span></label></li>`
      ))
      .join('');

    this.cpPanelEl.classList.toggle('is-confirmed', isConfirmed);
    this.cpPanelEl.classList.toggle('is-guided-capture', isGuidedCapture);
    this.cpPanelEl.classList.toggle('is-operator-seed', isOperatorSeed);
    this.cpStatusEl.textContent = isConfirmed
      ? 'Confirmed — ready to continue'
      : isOperatorSeed
        ? 'Paused at SEED · Position probe over first feature'
        : isGuidedCapture
          ? 'Paused at #3006 · Jog & capture machine position'
          : 'Paused at M00 · Operator action required';
    const defaultLabel = isOperatorSeed
      ? 'Seed Positioned & Run Probe'
      : isGuidedCapture
        ? (cp.work_offset ? `Capture Position & Store ${cp.work_offset}` : 'Capture Position & Resume')
        : 'Confirm & Resume Play';
    const btnText = isConfirmed ? 'Resume Play' : (cp.confirm_label || defaultLabel);
    this.cpConfirmBtnEl.innerHTML = isConfirmed
      ? `&#9654; ${esc(btnText)}`
      : `&#10003; ${esc(btnText)}`;
    this.cpPanelEl.style.display = 'flex';
  }

  pause({ silent = false } = {}) {
    const wasPlaying = this.playing;
    this.playing = false;
    this._syncPlayBtnLabel();
    // Flush an immediate redraw on pause/stop so the canvas never stays frozen on a
    // mid-playback frame (only request ExactFeatureIndex when Measure Tool is active).
    if (wasPlaying && !silent) {
      this._requestExactFrame?.();
      this.render();
      this._syncMobileEngineChip();
    }
  }

  /**
   * Jump cleanly to an exact integer move index (`0..total`) and evaluate Exact 3D at that move.
   */
  jumpToMove(targetMove) {
    const setup = this._activeSetup();
    const total = setup?.segments?.length || 0;
    if (total === 0) return;
    const parsed = Number(targetMove);
    if (!Number.isFinite(parsed)) return;
    this.pause({ silent: true });
    this.clearFocusedOperation();
    this.playPos = clamp(Math.round(parsed), 0, total);
    if (this.playPos <= 0.01) {
      this._confirmedCheckpoints.clear();
    }
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._syncCheckpointPanel?.();
    this._requestExactFrame({ force: true });
    this._updateChrome();
    this._notifyCurrentStep();
    this.render();
  }

  /**
   * Step forward/backward by an exact number of motion segments (e.g. `±1` or `±10`).
   */
  moveBy(delta) {
    const setup = this._activeSetup();
    const total = setup?.segments?.length || 0;
    if (total === 0) return;
    const cur = Math.floor(this.playPos);
    this.jumpToMove(cur + delta);
  }

  /**
   * Return the active step's `[startSeg, endSeg]` segment span for Step-Zoom scrubbing.
   */
  _getActiveStepRange(setup, segPos = this.playPos) {
    const segs = setup?.segments || [];
    const total = segs.length;
    if (total === 0) return { startSeg: 0, endSeg: 0, stepIndex: 0 };
    const idx = clamp(Math.floor(segPos), 0, total - 1);
    const stepIdx = segs[idx]?.step_index;
    let startSeg = idx;
    while (startSeg > 0 && segs[startSeg - 1]?.step_index === stepIdx) startSeg -= 1;
    let endSeg = idx + 1;
    while (endSeg < total && segs[endSeg]?.step_index === stepIdx) endSeg += 1;
    return { startSeg, endSeg, stepIndex: stepIdx ?? 0 };
  }

  /**
   * Toggle Step-Zoom mode on the timeline scrubber (`Full` vs active step `[startSeg..endSeg]`).
   */
  setStepZoom(enabled) {
    this.stepZoom = Boolean(enabled);
    if (!this.stepZoom) {
      this._scrubberZoomRange = null;
    }
    this._updateChrome();
  }

  _syncScrubberRange(setup) {
    if (!this.scrubberEl) return { min: 0, max: 0 };
    const total = setup?.segments?.length || 0;
    let min = 0;
    let max = Math.max(0, total);
    if (this.stepZoom && total > 0) {
      let rng = this._scrubberZoomRange;
      const curFloor = Math.floor(this.playPos);
      // Keep the zoomed range pinned when the thumb reaches the exact endSeg of the zoomed step
      // (so dragging 90 -> 114 never jumps the slider range out from under the cursor).
      const stillInCurrentZoom = rng && curFloor >= rng.startSeg && curFloor <= rng.endSeg && rng.endSeg <= total;
      if (!stillInCurrentZoom) {
        rng = this._getActiveStepRange(setup, this.playPos);
        this._scrubberZoomRange = rng;
      }
      min = rng.startSeg;
      max = Math.max(rng.startSeg + 1, rng.endSeg);
    } else {
      this._scrubberZoomRange = null;
    }
    this.scrubberEl.min = String(min);
    this.scrubberEl.max = String(max);
    this.scrubberEl.value = String(clamp(Math.floor(this.playPos), min, max));
    if (this.stepZoomBtnEl) {
      this.stepZoomBtnEl.classList.toggle('active', Boolean(this.stepZoom));
      this.stepZoomBtnEl.setAttribute('aria-pressed', String(Boolean(this.stepZoom)));
      this.stepZoomBtnEl.textContent = this.stepZoom && total > 0
        ? `Zoom ${min}–${max}`
        : 'Step Zoom';
    }
    return { min, max };
  }

  _openMoveCounterEditor() {
    if (this._editingMoveCounter || !this.moveCounterEl) return;
    const setup = this._activeSetup();
    const total = setup?.segments?.length || 0;
    if (total === 0) return;
    this._editingMoveCounter = true;
    const cur = Math.floor(this.playPos);
    const input = document.createElement('input');
    input.type = 'number';
    input.min = '0';
    input.max = String(total);
    input.step = '1';
    input.value = String(cur);
    input.className = 'viz-move-input';
    input.setAttribute('aria-label', 'Jump to exact move number');

    let finished = false;
    const finish = (commit) => {
      if (finished) return;
      finished = true;
      this._editingMoveCounter = false;
      const val = input.value;
      if (commit && val !== '') {
        this.jumpToMove(Number(val));
      } else {
        this.moveCounterEl.textContent = this._mobileMode
          ? `${Math.floor(this.playPos)}/${total}`
          : `${Math.floor(this.playPos)} / ${total}`;
      }
    };

    input.addEventListener('keydown', (e) => {
      e.stopPropagation();
      if (e.key === 'Enter') {
        e.preventDefault();
        finish(true);
      } else if (e.key === 'Escape') {
        e.preventDefault();
        finish(false);
      }
    });
    input.addEventListener('blur', () => finish(true));

    this.moveCounterEl.textContent = '';
    this.moveCounterEl.appendChild(input);
    input.focus();
    input.select();
  }

  stepBy(delta) {
    const setup = this._activeSetup();
    if (!setup || !setup.segments?.length) return;
    this.pause({ silent: true });
    this.clearFocusedOperation();
    const segs = setup.segments;
    const stepEndsSet = new Set([0, segs.length]);
    let curStep = segs[0].step_index;
    for (let i = 0; i < segs.length; i++) {
      if (segs[i].step_index !== curStep) {
        stepEndsSet.add(i);
        curStep = segs[i].step_index;
      }
      if (segs[i].kind === 'tailstock_engage' || segs[i].kind === 'tailstock_retract') {
        stepEndsSet.add(i);
        stepEndsSet.add(Math.min(segs.length, i + 1));
      }
    }
    if (Array.isArray(setup.lathe?.tailstock_events)) {
      for (const ev of setup.lathe.tailstock_events) {
        const ei = this._resolveTailstockEventSegIdx(ev, segs);
        if (ei >= 0) {
          stepEndsSet.add(ei);
          stepEndsSet.add(Math.min(segs.length, ei + 1));
        }
      }
    }
    const stepEnds = Array.from(stepEndsSet).sort((a, b) => a - b);

    const cur = Math.round(this.playPos);
    if (delta > 0) {
      const nxt = stepEnds.find((p) => p > cur);
      if (nxt !== undefined) {
        this.playPos = nxt;
      } else if (this.stages.length > 1 && this.stageIdx + 1 < this.stages.length) {
        this.setStage(this.stageIdx + 1, { playPos: 0, keepPlaying: false });
        return;
      } else {
        this.playPos = segs.length;
      }
    } else {
      const prevs = stepEnds.filter((p) => p < cur);
      if (prevs.length > 0) {
        this.playPos = prevs[prevs.length - 1];
      } else if (this.stages.length > 1 && this.stageIdx > 0) {
        this.setStage(this.stageIdx - 1, { keepPlaying: false });
        return;
      } else {
        this.playPos = 0;
      }
    }
    // If stepping right onto a tailstock event or manual checkpoint segment, nudge +0.01 so activeIdx & panel sync cleanly
    const landIdx = Math.floor(this.playPos);
    if (
      landIdx < segs.length &&
      this.playPos === landIdx &&
      (segs[landIdx]?.kind === 'tailstock_engage' ||
        segs[landIdx]?.kind === 'tailstock_retract' ||
        this._getSegmentCheckpoint(setup, landIdx))
    ) {
      this.playPos = landIdx + 0.01;
    }
    this._pendingNextSetupIdx = -1;
    this._dismissedCheckpointSegIdx = -1;
    this._requestExactFrame({ force: true });
    this._updateChrome();
    this._notifyCurrentStep();
    this.render();
  }

  resize() {
    if (this._destroyed || !this.stageEl) return;
    const rect = this.stageEl.getBoundingClientRect();
    if (rect.width < 10 || rect.height < 10) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const pw = Math.round(rect.width * dpr);
    const ph = Math.round(rect.height * dpr);

    this.canvas.width = pw;
    this.canvas.height = ph;
    this.canvas.style.width = `${rect.width}px`;
    this.canvas.style.height = `${rect.height}px`;
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    this.glCanvas.width = pw;
    this.glCanvas.height = ph;
    this.glCanvas.style.width = `${rect.width}px`;
    this.glCanvas.style.height = `${rect.height}px`;
    if (this.gl) {
      this.gl.viewport(0, 0, pw, ph);
    }

    this.render();
  }

  _startPulseLoop() {
    const tick = (ts) => {
      if (this._destroyed) {
        this._rafId = null;
        return;
      }
      const rawFrameMs = this._lastTs ? Math.min(100, Math.max(0, ts - this._lastTs)) : 16.67;
      const dt = this._lastTs ? Math.min(0.1, rawFrameMs / 1000) : 0.016;
      this._lastTs = ts;
      this._pulsePhase = (this._pulsePhase + dt * 4.5) % (Math.PI * 2);

      let needsDraw = false;
      if (this.playing) {
        const setup = this._activeSetup();
        const segs = setup?.segments || [];
        const total = segs.length;
        if (total > 0) {
          const prevPos = this.playPos;
          const prevSegIdx = clamp(Math.floor(prevPos), 0, total - 1);
          const curKind = segs[prevSegIdx]?.kind;
          // Lockstep Exact 3D pacing: hold tool playback while WASM computes the active cut frame
          // (2.5s safety guard prevents deadlocks on very heavy cold jumps).
          const holdForExact =
            this._exactSessionId > 0 &&
            !this._exactFailState &&
            this._exactInflight &&
            this._exactInflightSince > 0 &&
            Date.now() - this._exactInflightSince < 2500 &&
            (curKind !== 'rapid' || Math.abs(prevSegIdx - (this._exactFrame?.segIdx ?? -1)) >= 1);
          if (holdForExact) {
            this._rafId = requestAnimationFrame(tick);
            return;
          }
          const isTsTransition = curKind === 'tailstock_engage' || curKind === 'tailstock_retract';
          const baseRate = isTsTransition ? 1.35 : Math.max(6, Math.min(36, total / 8));
          let nextPos = prevPos + dt * baseRate * this.speed;
          // Don't skip past a tailstock transition segment in a single fast tick so the quill visibly glides!
          if (!isTsTransition) {
            const scanEnd = Math.min(total - 1, Math.floor(nextPos));
            for (let k = prevSegIdx + 1; k <= scanEnd; k++) {
              if (segs[k]?.kind === 'tailstock_engage' || segs[k]?.kind === 'tailstock_retract') {
                nextPos = k + 0.005;
                break;
              }
            }
          }

          let hitCheckpointIdx = -1;
          if (this.autoPause) {
            const startIdx = Math.max(0, Math.floor(prevPos));
            const endIdx = Math.min(total - 1, Math.floor(nextPos));
            for (let i = startIdx; i <= endIdx; i++) {
              if (this._getSegmentCheckpoint(setup, i) && !this._confirmedCheckpoints.has(`${this.setupIdx}:${i}`)) {
                hitCheckpointIdx = i;
                break;
              }
            }
          }

          if (hitCheckpointIdx >= 0) {
            // Pause AT hitCheckpointIdx + 0.01 (floor === hitCheckpointIdx) so fixture changes stay BEFORE until confirmed!
            this.playPos = hitCheckpointIdx + 0.01;
            this.pause({ silent: true });
            this._dismissedCheckpointSegIdx = -1;
            this._glFixtureKey = '';
            this._syncCheckpointPanel();
          } else if (nextPos >= total) {
            const setups = this.simulation?.setups || [];
            const hasNextSetup = this.setupIdx + 1 < setups.length;
            if (hasNextSetup) {
              if (this.autoPause) {
                this.playPos = total;
                this.pause({ silent: true });
                this._pendingNextSetupIdx = this.setupIdx + 1;
                this._activeCheckpointSegIdx = -1;
                this._dismissedCheckpointSegIdx = -1;
                this._syncCheckpointPanel();
              } else {
                // Auto-Pause OFF: seamlessly advance to next setup and continue playing
                this.setupIdx += 1;
                this._carveCacheKey = '';
                this._glMeshKey = '';
                this._glFixtureKey = '';
                this._confirmedCheckpoints.clear();
                this._activeCheckpointSegIdx = -1;
                this._dismissedCheckpointSegIdx = -1;
                this._pendingNextSetupIdx = -1;
                this.playPos = 0;
                this._updateChrome();
              }
            } else if (this.stages.length > 1 && this.stageIdx + 1 < this.stages.length) {
              // Seamlessly transition to the next process stage (e.g. Turning → Milling) and keep playing!
              this.setStage(this.stageIdx + 1, { playPos: 0, keepPlaying: true });
            } else {
              this.playPos = total;
              this.pause({ silent: true });
              this._pendingNextSetupIdx = -1;
              this._syncCheckpointPanel();
            }
          } else {
            this.playPos = nextPos;
            if (this._activeCheckpointSegIdx >= 0) {
              this._syncCheckpointPanel();
            }
          }
          this.scrubberEl.value = String(Math.floor(this.playPos));
          this._notifyCurrentStep();
          needsDraw = true;
        } else {
          this.pause();
        }
      }

      // Subtle live-center spindle rotation animation when lathe tailstock is engaged
      if (this.simulation?.flavor === 'lathe' && this.hostEl.offsetParent !== null) {
        const activeSetup = this._activeSetup();
        if (activeSetup?.lathe && (this.playing || this._latheTailstockSpinActive)) {
          this._tailstockSpinPhase = (this._tailstockSpinPhase + dt * (this.playing ? 6.5 : 2.6)) % (Math.PI * 2);
          if (this._latheTailstockSpinActive) needsDraw = true;
        }
      }

      // Smooth camera transition for Click-to-Focus referencing axes
      if (this._camAnim && this.hostEl.offsetParent !== null) {
        const a = this._camAnim;
        const t = 1 - Math.exp(-dt * 11.5);
        const dYaw = ((a.targetYaw - this.yaw + Math.PI * 3) % (Math.PI * 2)) - Math.PI;
        const dPitch = a.targetPitch - this.pitch;
        const dZoom = a.targetZoom - this.millZoom;
        const dPanX = a.targetPanX - this.millPanX;
        const dPanY = a.targetPanY - this.millPanY;
        if (
          Math.abs(dYaw) < 0.002 &&
          Math.abs(dPitch) < 0.002 &&
          Math.abs(dZoom) < 0.002 &&
          Math.abs(dPanX) < 0.5 &&
          Math.abs(dPanY) < 0.5
        ) {
          this.yaw = a.targetYaw;
          this.pitch = a.targetPitch;
          this.millZoom = a.targetZoom;
          this.millPanX = a.targetPanX;
          this.millPanY = a.targetPanY;
          this._camAnim = null;
        } else {
          this.yaw += dYaw * t;
          this.pitch += dPitch * t;
          this.millZoom += dZoom * t;
          this.millPanX += dPanX * t;
          this.millPanY += dPanY * t;
        }
        needsDraw = true;
      }

      const hasLocDiags = this.showDiagnostics && (this.diagnostics || []).some((d) => d && d.location);
      const hasCompareDivs =
        this.simSource === 'compare' &&
        this._getSetupDivergences(this._activeSetup()).length > 0;
      if (
        !needsDraw &&
        ((this.simulation?.collision_count > 0) ||
          (this.gouges && this.gouges.length > 0) ||
          hasLocDiags ||
          hasCompareDivs) &&
        this.hostEl.offsetParent !== null
      ) {
        needsDraw = true;
      }

      if (needsDraw) {
        const r0 = performance.now();
        this.render();
        if (!this.playing) this._syncMobileEngineChip();
        const renderMs = performance.now() - r0;
        this._lastRenderPerfMs = renderMs;
        // Exponential moving average (EMA) frame time for adaptive high-speed carve pacing
        const sampleMs = this.playing ? Math.max(rawFrameMs, renderMs) : renderMs;
        this._emaFrameMs = this._emaFrameMs * 0.85 + sampleMs * 0.15;
      }
      this._rafId = requestAnimationFrame(tick);
    };
    this._rafId = requestAnimationFrame(tick);
  }

  _activeSetup() {
    return this.simulation?.setups?.[this.setupIdx] || null;
  }

  _updateChrome() {
    const sim = this.simulation;
    const setup = this._activeSetup();
    const isLathe = sim?.flavor === 'lathe';
    const isMill5 = Boolean(setup?.mill5) || sim?.flavor === 'mill_5axis' || sim?.flavor === 'mill_turn';
    const is3D = !isLathe || this.latheView === '3d';
    const hasGcodeSim = Boolean(this.gcodeSimulation && this.gcodeSimulation.setups?.length > 0);
    const isCompare = this.simSource === 'compare' && hasGcodeSim;
    const isGcodeOnly = this.simSource === 'gcode' && hasGcodeSim;

    if (this.simSourceEl) {
      this.simSourceEl.style.display = hasGcodeSim ? 'inline-flex' : 'none';
      this.simSourceEl.querySelectorAll('[data-sim-source]').forEach((b) => {
        b.classList.toggle('active', b.dataset.simSource === this.simSource);
      });
    }

    this.camerasEl.querySelector('[data-cam="iso"]').style.display = is3D ? '' : 'none';
    this.camerasEl.querySelector('[data-cam="top"]').style.display = is3D ? '' : 'none';
    this.camerasEl.querySelector('[data-cam="front"]').style.display = is3D ? '' : 'none';
    const sideBtn = this.camerasEl.querySelector('[data-cam="side"]');
    if (sideBtn) sideBtn.style.display = is3D ? '' : 'none';
    if (this.orientPartBtnEl) {
      const showOrient =
        !isLathe &&
        !isMill5 &&
        Boolean(this.onOrientPart) &&
        Boolean(setup?.mill) &&
        (setup.setup_index >= 2 || Boolean(setup.mill?.from_setup));
      this.orientPartBtnEl.style.display = showOrient ? 'inline-flex' : 'none';
    }
    if (this.mill5ViewEl) {
      this.mill5ViewEl.style.display = isMill5 ? 'inline-flex' : 'none';
      this.mill5ViewEl.querySelectorAll('[data-m5view]').forEach((b) => {
        b.classList.toggle('active', b.dataset.m5view === this.mill5View);
      });
    }
    this.latheViewEl.style.display = isLathe ? 'inline-flex' : 'none';
    this._syncProfilesChrome();
    this._syncLegend();

    if (this.customerMode) {
      this.hudHintEl.textContent = is3D
        ? 'Drag to orbit · Shift+Drag to pan · Scroll to zoom'
        : 'Drag to pan · Scroll to zoom';
    } else if (this._mobileMode) {
      this.hudHintEl.textContent = this.showMeasure
        ? (is3D
            ? 'Measure ON · Tap 2 points · 1-finger orbit · Pinch zoom'
            : 'Measure ON · Tap 2 points (snaps OD/ID) · 1-finger pan · Pinch zoom')
        : (is3D
            ? '1-finger orbit · Pinch zoom · 2-finger pan'
            : '1-finger pan · Pinch zoom');
    } else if (this.showMeasure) {
      this.hudHintEl.textContent = is3D
        ? 'Measure ON · Click 2 points · Drag orbit · Right-click/Esc clear'
        : 'Measure ON · Click 2 points (snaps OD/ID) · Drag pan · Right-click/Esc clear';
    } else {
      this._syncExactReadoutBadge();
    }

    // Sync mobile quick overlay bar (camera pills, measure toggle, layers badge, multi-setup pills)
    if (this.mCamsEl) {
      const mIso = this.mCamsEl.querySelector('[data-m-cam="iso"]');
      const mTop = this.mCamsEl.querySelector('[data-m-cam="top"]');
      if (mIso) mIso.style.display = is3D ? '' : 'none';
      if (mTop) mTop.style.display = is3D ? '' : 'none';
    }
    if (this.mMeasureBtnEl) {
      this.mMeasureBtnEl.classList.toggle('active', Boolean(this.showMeasure));
    }
    if (this.mMeasurePillEl) {
      this.mMeasurePillEl.classList.toggle('active-state', Boolean(this.showMeasure));
      this.mMeasurePillEl.setAttribute('aria-pressed', String(Boolean(this.showMeasure)));
    }
    this._syncMobileLayersBadge();
    this._syncMobileEngineChip();
    this._syncToolpathScopeChrome();
    if (this.mExtraModalsBtnEl) {
      const showModalsOpt = hasGcodeSim && (isGcodeOnly || isCompare);
      this.mExtraModalsBtnEl.style.display = showModalsOpt ? '' : 'none';
      this.mExtraModalsBtnEl.classList.toggle('active', Boolean(this.showCncModals));
      this.mExtraModalsBtnEl.textContent = this.showCncModals ? 'CNC Modals: ON' : 'CNC Modals';
    }

    if (this.stagesEl) {
      if (this.stages.length > 1) {
        const escStage = (s) =>
          String(s ?? '')
            .replace(/&/g, '&amp;')
            .replace(/</g, '&lt;')
            .replace(/>/g, '&gt;');
        this.stagesEl.style.display = 'inline-flex';
        this.stagesEl.innerHTML = this.stages
          .map((st, idx) => {
            const active = idx === this.stageIdx ? 'active' : '';
            const arrow = idx > 0 ? '<span class="viz-stage-arrow" aria-hidden="true">&#8594;</span>' : '';
            return `${arrow}<button type="button" class="viz-btn viz-stage-btn ${active}" data-viz-stage="${idx}"><span class="viz-stage-idx">${idx + 1}</span><span>${escStage(st.title)}</span></button>`;
          })
          .join('');
        this.stagesEl.querySelectorAll('[data-viz-stage]').forEach((btn) => {
          btn.addEventListener('click', () => {
            const target = Number(btn.dataset.vizStage);
            if (Number.isFinite(target) && target !== this.stageIdx) {
              this.setStage(target, { keepPlaying: false });
            }
          });
        });
      } else {
        this.stagesEl.style.display = 'none';
        this.stagesEl.innerHTML = '';
      }
    }

    if (sim && sim.setups && sim.setups.length > 0) {
      const hideSingleOpTab = this.stages.length > 1 && sim.setups.length === 1;
      this.setupsEl.style.display = hideSingleOpTab ? 'none' : '';
      this.setupsEl.innerHTML = sim.setups
        .map((s, idx) => {
          const active = idx === this.setupIdx ? 'active' : '';
          return `<button type="button" class="viz-btn ${active}" data-viz-setup="${idx}">Op ${s.setup_index}</button>`;
        })
        .join('');
      const bindSetupSwitch = (btn) => {
        btn.addEventListener('click', () => {
          this.setupIdx = Number(btn.dataset.vizSetup);
          this._carveCacheKey = '';
          this._glMeshKey = '';
          this._glFixtureKey = '';
          this._confirmedCheckpoints.clear();
          this._activeCheckpointSegIdx = -1;
          this._dismissedCheckpointSegIdx = -1;
          this._pendingNextSetupIdx = -1;
          this._focusedRefAxis = null;
          this._camAnim = null;
          this.clearFocusedOperation();
          this.playPos = this._activeSetup()?.segments?.length || 0;
          this._invalidateExactFrameForSetupSwitch();
          this._updateChrome();
          this._notifyCurrentStep();
          this.render();
        });
      };
      this.setupsEl.querySelectorAll('[data-viz-setup]').forEach(bindSetupSwitch);

      if (this.mSetupsEl) {
        if (sim.setups.length > 1) {
          this.mSetupsEl.innerHTML = sim.setups
            .map((s, idx) => {
              const active = idx === this.setupIdx ? 'active' : '';
              return `<button type="button" class="viz-btn ${active}" data-viz-setup="${idx}">Op ${s.setup_index}</button>`;
            })
            .join('');
          this.mSetupsEl.querySelectorAll('[data-viz-setup]').forEach(bindSetupSwitch);
        } else {
          this.mSetupsEl.innerHTML = '';
        }
      }
    } else {
      this.setupsEl.innerHTML = '';
      if (this.mSetupsEl) this.mSetupsEl.innerHTML = '';
    }

    const total = setup?.segments?.length || 0;
    const { min: scrubMin, max: scrubMax } = this._syncScrubberRange(setup);
    const scrubSpan = Math.max(1, scrubMax - scrubMin);

    if (total > 0 && setup) {
      const marks = [];
      // Build fast map of tailstock event metadata by segment index
      const tsMarkByIdx = new Map();
      if (Array.isArray(setup.lathe?.tailstock_events)) {
        for (const ev of setup.lathe.tailstock_events) {
          const ei = this._resolveTailstockEventSegIdx(ev, setup.segments);
          if (ei >= 0) tsMarkByIdx.set(ei, ev);
        }
      }
      let prevStep = null;
      for (let i = 0; i < setup.segments.length; i++) {
        if (this.stepZoom && (i < scrubMin || i >= scrubMax)) {
          prevStep = setup.segments[i].step_index;
          continue;
        }
        const seg = setup.segments[i];
        const pct = ((i + 1 - scrubMin) / scrubSpan) * 100;
        const tsEv = tsMarkByIdx.get(i);
        const isTsEngage = seg.kind === 'tailstock_engage' || tsEv?.action === 'engage';
        const isTsRetract = seg.kind === 'tailstock_retract' || tsEv?.action === 'retract';
        if (seg.collision) {
          marks.push(`<span class="viz-mark crash" style="left:${pct.toFixed(2)}%" title="Collision at move ${i + 1}"></span>`);
        } else if (isTsEngage || isTsRetract) {
          const mode = seg.mode || tsEv?.mode || 'auto';
          const code = seg.controller_code || tsEv?.controller_code || (mode === 'manual' ? 'M00' : '');
          const cz = Number.isFinite(seg.tailstock_z) ? seg.tailstock_z : (Number.isFinite(tsEv?.center_z_mm) ? tsEv.center_z_mm : 0);
          const actionLabel = isTsEngage ? 'Engage Tailstock' : 'Retract Tailstock';
          const codeTag = code ? ` (${code})` : '';
          const zTag = isTsEngage ? ` · Z${cz.toFixed(1)}mm` : '';
          const cls = isTsEngage
            ? `tailstock-engage${mode === 'manual' ? ' is-manual' : ''}`
            : 'tailstock-retract';
          const tip = `${actionLabel}${zTag}${codeTag} — Click to jump`.replace(/"/g, '&quot;');
          marks.push(`<span class="viz-mark ${cls}" data-jump-seg="${i}" style="left:${pct.toFixed(2)}%" title="${tip}"></span>`);
        } else if (seg.checkpoint) {
          const isGuided = seg.checkpoint.kind === 'guided_capture';
          const isSeed = seg.checkpoint.kind === 'operator_seed';
          const cpTitle = String(seg.checkpoint.title || 'Operator Checkpoint').replace(/"/g, '&quot;');
          const prefix = isSeed ? 'SEED' : isGuided ? '#3006' : 'M00';
          const cls = isSeed ? ' seed' : isGuided ? ' guided' : '';
          marks.push(`<span class="viz-mark checkpoint${cls}" data-jump-seg="${i}" style="left:${pct.toFixed(2)}%" title="${prefix}: ${cpTitle}"></span>`);
        } else if (prevStep !== null && seg.step_index !== prevStep) {
          marks.push(`<span class="viz-mark step" style="left:${((i / total) * 100).toFixed(2)}%"></span>`);
        }
        prevStep = seg.step_index;
      }
      this.scrubberMarksEl.innerHTML = marks.join('');
    } else {
      this.scrubberMarksEl.innerHTML = '';
    }

    const colls = this.customerMode ? [] : (sim?.collisions || []);
    if (colls.length > 0) {
      this.crashPillEl.style.display = 'inline-flex';
      this.crashPillEl.textContent = `⚠ ${colls.length} CRASH${colls.length === 1 ? '' : 'ES'} DETECTED — Jump`;
    } else {
      this.crashPillEl.style.display = 'none';
    }
    this._syncDiagnosticToggle();
    this._syncCustomerToggleChrome();

    const gouges = this.customerMode ? [] : (this.gouges || []);
    if (this.gougePillEl) {
      if (gouges.length > 0) {
        const worst = Math.max(...gouges.map((g) => Number(g.depth_mm) || 0));
        this.gougePillEl.style.display = 'inline-flex';
        this.gougePillEl.classList.toggle('below-crash', colls.length > 0);
        this.gougePillEl.textContent = `⚠ ${gouges.length} PART GOUGE${gouges.length === 1 ? '' : 'S'} (${worst.toFixed(2)}mm) — Inspect NC`;
      } else {
        this.gougePillEl.style.display = 'none';
      }
    }
    this._syncLegend();

    // Setup Referencing Card (4-axis card when setup.referencing is present; graceful fallback to mill.handoff)
    this._renderReferencingCard(setup, colls);

    this._renderCompareBadge(setup);
    this._syncCheckpointPanel();
    this._syncMobileLegendBar();
    if (this._mobileActiveSheet === 'sheetA') this._syncMobileSheetA();
    if (this._mobileActiveSheet === 'sheetC') this._syncMobileSheetC();
  }

  setCncModalsOpen(open) {
    this.showCncModals = Boolean(open);
    if (this.cncModalsEl) {
      this.cncModalsEl.classList.toggle('collapsed', !this.showCncModals);
    }
    if (this.cncModalsHdrEl) {
      this.cncModalsHdrEl.setAttribute('aria-expanded', String(this.showCncModals));
    }
    if (this.cncModalsCaretEl) {
      this.cncModalsCaretEl.innerHTML = this.showCncModals ? '&#9662;' : '&#9656;';
    }
    if (this.mExtraModalsBtnEl) {
      this.mExtraModalsBtnEl.classList.toggle('active', Boolean(this.showCncModals));
      this.mExtraModalsBtnEl.textContent = this.showCncModals ? 'CNC Modals: ON' : 'CNC Modals';
    }
    this.render();
  }

  setCompareHeatmap(enabled) {
    const next = Boolean(enabled);
    if (this.showCompareHeatmap === next) return;
    this.showCompareHeatmap = next;
    this._glMeshKey = '';
    const setup = this._activeSetup();
    this._renderCompareBadge(setup);
    this._syncLegend();
    this._syncMobileLayersBadge();
    this.render();
  }

  _getCompareHeatmapData(setup) {
    if (this.simSource !== 'compare' || !setup?.mill || !this.gcodeSimulation) return null;
    const planSetup = this._getPlanSetupForActive();
    if (!planSetup?.mill) return null;
    const M = setup.mill;
    const PM = planSetup.mill;
    const nx = M.nx;
    const ny = M.ny;
    if (!nx || !ny) return null;

    const tol = Number(this.gcodeCompare?.tolerance_mm ?? 0.05);
    const cached = this._compareHeatmapCache.get(setup);
    if (cached && cached.planMill === PM && cached.tol === tol) {
      return cached;
    }

    const gcDec = this._getDecodedMillGrids(M);
    const plDec = this._getDecodedMillGrids(PM);
    const zGc = gcDec?.final;
    const zPl = plDec?.final;
    if (!zGc || !zPl || zGc.length !== nx * ny) return null;

    const cellCount = nx * ny;
    const deltaZ = new Float32Array(cellCount);
    const bot = gcDec.bottom;
    const zMin = M.stock_min[2];
    const sameGrid = PM.nx === nx && PM.ny === ny && zPl.length === cellCount;
    const pNx = PM.nx;
    const pNy = PM.ny;

    let totalCells = 0;
    let inTolCount = 0;
    let excessCount = 0;
    let overcutCount = 0;
    let maxExcessMm = 0;
    let maxOvercutMm = 0;

    for (let iy = 0; iy < ny; iy++) {
      const row = iy * nx;
      const pIy = sameGrid ? iy : clamp(Math.floor(((iy + 0.5) * pNy) / ny), 0, pNy - 1);
      const pRow = pIy * pNx;
      for (let ix = 0; ix < nx; ix++) {
        const idx = row + ix;
        const pIdx = sameGrid ? idx : pRow + clamp(Math.floor(((ix + 0.5) * pNx) / nx), 0, pNx - 1);
        const zb = bot ? bot[idx] : zMin;
        const zg = zGc[idx];
        const zp = zPl[pIdx];
        const solidG = zg > zb + 0.04;
        const solidP = zp > zb + 0.04;
        if (!solidG && !solidP) {
          deltaZ[idx] = 0;
          continue;
        }
        const dz = zg - zp;
        deltaZ[idx] = dz;
        totalCells++;
        if (Math.abs(dz) <= tol) {
          inTolCount++;
        } else if (dz > tol) {
          excessCount++;
          if (dz > maxExcessMm) maxExcessMm = dz;
        } else {
          overcutCount++;
          if (-dz > maxOvercutMm) maxOvercutMm = -dz;
        }
      }
    }

    const denom = Math.max(1, totalCells);
    const result = {
      planMill: PM,
      tol,
      deltaZ,
      gcodeHeights: zGc,
      totalCells,
      inTolCount,
      excessCount,
      overcutCount,
      inTolPct: (inTolCount / denom) * 100,
      excessPct: (excessCount / denom) * 100,
      overcutPct: (overcutCount / denom) * 100,
      maxExcessMm,
      maxOvercutMm,
    };
    this._compareHeatmapCache.set(setup, result);
    return result;
  }

  _getNcModalsTable(setup) {
    const key = this._resolveGcodeProgramKey(setup);
    if (!key) return null;
    const cached = this._ncModalsCache.get(key);
    if (cached) return cached;
    if (!this._gcodeLinesCache.has(key)) {
      const text = this.gcodeTextMap?.[key];
      if (typeof text === 'string') {
        this._gcodeLinesCache.set(key, text.split(/\r?\n/));
      } else {
        return null;
      }
    }
    const lines = this._gcodeLinesCache.get(key) || [];
    const isLathe = this.simulation?.flavor === 'lathe';
    let workOffset = null;
    let activeG = null;
    let cannedG = null;
    let g43H = null;
    let retractMode = null;
    let feedMode = null;
    let toolCode = null;
    let spindleRpm = null;
    let feedVal = null;

    const table = new Array(lines.length);
    for (let li = 0; li < lines.length; li++) {
      // Strip comments (...) and ;...
      const raw = String(lines[li] || '');
      const clean = raw
        .replace(/;.*$/, '')
        .replace(/\([^)]*\)/g, ' ')
        .toUpperCase();

      let lineCycle = null;
      const cycMatch = clean.match(/\bCYCLE(\d+)\b/);
      if (cycMatch) {
        const cname = `CYCLE${cycMatch[1]}`;
        if (/\bMCALL\b/.test(clean)) cannedG = cname;
        else lineCycle = cname;
      } else if (/\bMCALL\b/.test(clean)) {
        cannedG = null;
      }

      const hasG50 = /\bG0*50\b/.test(clean);
      const hasG43 = /\bG0*43(?:\.\d+)?\b/.test(clean);
      const hasG49 = /\bG0*49\b/.test(clean);
      if (hasG49) g43H = null;

      // Tool word Txx or Txxxx (lathe T0101)
      const tMatch = clean.match(/(?:^|[^A-Z])T(\d{1,4})\b/);
      if (tMatch) {
        const digits = tMatch[1];
        toolCode = digits.length === 1 ? `T0${digits}` : `T${digits}`;
      }

      // G43 Hxx length offset
      const hMatch = clean.match(/(?:^|[^A-Z])H(\d{1,3})\b/);
      if (hasG43 && hMatch) {
        const hd = hMatch[1];
        g43H = `G43 H${hd.length === 1 ? '0' + hd : hd}`;
      }

      // Work offset: G54.1 Pn, G15 Hn, or G54..G59
      const g541 = clean.match(/\bG54\.1\b(?:\s+P(\d+))?/);
      const g15 = clean.match(/\bG0*15\b.*\bH(\d+)\b/);
      const g5x = clean.match(/\bG0*(5[4-9])\b/);
      if (g541) {
        workOffset = g541[1] ? `G54.1 P${g541[1]}` : 'G54.1';
      } else if (g15) {
        workOffset = `G15 H${g15[1]}`;
      } else if (g5x) {
        workOffset = `G${g5x[1]}`;
      }

      // Motion & cycle G codes
      const gTokens = clean.match(/\bG\d+(?:\.\d+)?\b/g) || [];
      let sawCannedOnLine = false;
      for (const tok of gTokens) {
        const num = Number(tok.slice(1));
        if (!Number.isFinite(num) || Math.abs(num - Math.round(num)) > 1e-6) continue;
        const gi = Math.round(num);
        if (gi === 0) { activeG = 'G00'; if (!sawCannedOnLine) cannedG = null; }
        else if (gi === 1) { activeG = 'G01'; if (!sawCannedOnLine) cannedG = null; }
        else if (gi === 2) { activeG = 'G02'; if (!sawCannedOnLine) cannedG = null; }
        else if (gi === 3) { activeG = 'G03'; if (!sawCannedOnLine) cannedG = null; }
        else if (gi === 80) { cannedG = null; }
        else if (gi === 73 || gi === 77 || gi === 81 || gi === 82 || gi === 83 || gi === 84) {
          cannedG = `G${gi}`;
          sawCannedOnLine = true;
        } else if (isLathe && (gi === 74 || gi === 76 || gi === 92)) {
          lineCycle = `G${gi}`;
        } else if (gi === 98) {
          if (isLathe) feedMode = 'G98';
          else retractMode = 'G98';
        } else if (gi === 99) {
          if (isLathe) feedMode = 'G99';
          else retractMode = 'G99';
        } else if (gi === 94) {
          feedMode = 'G94';
        } else if (gi === 95) {
          feedMode = 'G95';
        }
      }

      if (!hasG50) {
        const sMatch = clean.match(/(?:^|[^A-Z0-9_])S(\d+(?:\.\d+)?)/);
        if (sMatch) {
          const sv = Number(sMatch[1]);
          if (Number.isFinite(sv) && sv > 0) spindleRpm = Math.round(sv);
        }
      }
      const fMatch = clean.match(/(?:^|[^A-Z0-9_])F(\d+(?:\.\d+)?)/);
      if (fMatch) {
        const fv = Number(fMatch[1]);
        if (Number.isFinite(fv) && fv > 0) feedVal = Math.round(fv * 100) / 100;
      }

      table[li] = {
        workOffset,
        activeG: lineCycle || cannedG || activeG,
        cannedG: lineCycle || cannedG,
        g43H,
        retractMode,
        feedMode,
        toolCode,
        spindleRpm,
        feedVal,
      };
    }

    this._ncModalsCache.set(key, table);
    return table;
  }

  _getSegmentModalsTable(setup) {
    if (!setup || !Array.isArray(setup.segments)) return null;
    const cached = this._segModalsCache.get(setup);
    if (cached) return cached;
    let workOffset = setup.referencing?.work_offset || setup.mill?.work_offset || null;
    let spindleRpm = null;
    let feedMmMin = null;
    let retractMode = null;
    const segs = setup.segments;
    const out = new Array(segs.length);
    for (let i = 0; i < segs.length; i++) {
      const s = segs[i];
      if (s.work_offset) workOffset = s.work_offset;
      if (Number.isFinite(s.spindle_rpm) && s.spindle_rpm > 0) spindleRpm = s.spindle_rpm;
      if (Number.isFinite(s.feed_mm_min) && s.feed_mm_min > 0) feedMmMin = s.feed_mm_min;
      if (s.retract_mode) retractMode = s.retract_mode;
      out[i] = {
        workOffset,
        activeGCode: s.active_g_code || null,
        retractMode: s.retract_mode || (s.kind === 'drill' ? retractMode : null),
        spindleRpm,
        feedMmMin,
      };
    }
    this._segModalsCache.set(setup, out);
    return out;
  }

  _computeControllerReadout(setup, seg, pos) {
    if (!setup || !seg) return null;
    const activeIdx = this._activeSegmentIndex(setup);
    const segTable = this._getSegmentModalsTable(setup);
    const segM = segTable && activeIdx >= 0 ? segTable[activeIdx] : null;
    const lineNum = this._resolveActiveGcodeLine(setup, activeIdx);
    const ncTable = lineNum ? this._getNcModalsTable(setup) : null;
    const ncM = ncTable && lineNum > 0 && lineNum <= ncTable.length ? ncTable[lineNum - 1] : null;

    const isLathe = this.simulation?.flavor === 'lathe';
    const isMillTurnTurn =
      this.simulation?.flavor === 'mill_turn' &&
      (seg.from_dia != null || seg.to_dia != null);
    const useDiaMode = isLathe || isMillTurnTurn;

    const workOffset = segM?.workOffset || ncM?.workOffset || setup.referencing?.work_offset || setup.mill?.work_offset || 'G54';
    const fallbackG =
      seg.kind === 'rapid' ? 'G00'
      : seg.kind === 'arc_cw' ? 'G02'
      : seg.kind === 'arc_ccw' ? 'G03'
      : seg.kind === 'drill' ? 'G81'
      : seg.kind === 'thread' ? 'G92'
      : seg.kind === 'cut' ? 'G01'
      : null;
    const activeGCode = segM?.activeGCode || ncM?.activeG || fallbackG;
    const g43H = !useDiaMode ? (ncM?.g43H || null) : null;
    const isDrillActive = !useDiaMode && (
      seg.kind === 'drill' ||
      /^(G81|G82|G83|G73|G84|G77)$/.test(String(activeGCode || ''))
    );
    const retractMode = isDrillActive
      ? (segM?.retractMode || ncM?.retractMode || null)
      : (!useDiaMode && ncM?.retractMode ? ncM.retractMode : null);
    const toolCode = ncM?.toolCode || null;
    const spindleRpm = segM?.spindleRpm ?? ncM?.spindleRpm ?? null;
    const feedMmMin = segM?.feedMmMin ?? ncM?.feedVal ?? null;
    const feedUnit = useDiaMode && (ncM?.feedMode === 'G99' || ncM?.feedMode === 'G95' || (feedMmMin != null && feedMmMin < 5))
      ? 'mm/rev'
      : 'mm/min';

    const curPos = Array.isArray(pos) ? pos : (seg.to || [0, 0, 0]);
    const target = Array.isArray(seg.to) ? seg.to : curPos;

    if (useDiaMode) {
      const curDia = isLathe
        ? Math.abs(curPos[0] * 2)
        : Math.hypot(curPos[0], curPos[1]) * 2;
      const toDia = seg.to_dia != null
        ? Math.abs(Number(seg.to_dia))
        : (isLathe ? Math.abs(target[0] * 2) : Math.hypot(target[0], target[1]) * 2);
      const curZ = Number(curPos[2] || 0);
      const toZ = Number(target[2] || 0);
      return {
        mode: 'lathe',
        workOffset,
        activeGCode,
        g43H,
        retractMode,
        feedMode: ncM?.feedMode || null,
        toolCode,
        toolName: seg.tool_name || null,
        spindleRpm,
        feedMmMin,
        feedUnit,
        workCoords: { dia: curDia, z: curZ },
        dtg: { dia: toDia - curDia, z: toZ - curZ },
      };
    }

    const cx = Number(curPos[0] || 0);
    const cy = Number(curPos[1] || 0);
    const cz = Number(curPos[2] || 0);
    const tx = Number(target[0] || 0);
    const ty = Number(target[1] || 0);
    const tz = Number(target[2] || 0);
    return {
      mode: 'mill',
      workOffset,
      activeGCode,
      g43H,
      retractMode,
      feedMode: ncM?.feedMode || null,
      toolCode,
      toolName: seg.tool_name || null,
      spindleRpm,
      feedMmMin,
      feedUnit,
      workCoords: { x: cx, y: cy, z: cz },
      dtg: { x: tx - cx, y: ty - cy, z: tz - cz },
    };
  }

  _updateCncModalsHud(setup, seg, pos) {
    if (!this.cncModalsEl) return;
    const isGcodeMode = this.simSource === 'gcode' || this.simSource === 'compare';
    if (!isGcodeMode || !setup || !seg) {
      this.cncModalsEl.style.display = 'none';
      this._lastCncModalsSnapshot = null;
      return;
    }

    const r = this._computeControllerReadout(setup, seg, pos);
    this._lastCncModalsSnapshot = r;
    if (!r) {
      this.cncModalsEl.style.display = 'none';
      return;
    }

    this.cncModalsEl.style.display = 'flex';
    this.cncModalsEl.classList.toggle('collapsed', !this.showCncModals);
    this.cncModalsHdrEl?.setAttribute('aria-expanded', String(this.showCncModals));
    if (this.cncModalsCaretEl) {
      this.cncModalsCaretEl.innerHTML = this.showCncModals ? '&#9662;' : '&#9656;';
    }

    const esc = (s) => String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    const summaryParts = [r.workOffset, r.activeGCode, r.toolCode].filter(Boolean);
    if (this.cncModalsSummaryEl) {
      this.cncModalsSummaryEl.textContent = summaryParts.join(' · ');
    }

    if (!this.showCncModals || !this.cncModalsBodyEl) return;

    const gCls =
      r.activeGCode === 'G00' ? 'is-rapid'
      : /^(G81|G82|G83|G73|G84|G77|G74|G76|G92|CYCLE)/.test(String(r.activeGCode || '')) ? 'is-cycle'
      : 'is-feed';

    const chips = [];
    if (r.workOffset) chips.push(`<span class="viz-cm-chip is-wo">${esc(r.workOffset)}</span>`);
    if (r.activeGCode) chips.push(`<span class="viz-cm-chip ${gCls}">${esc(r.activeGCode)}</span>`);
    if (r.g43H) chips.push(`<span class="viz-cm-chip is-h">${esc(r.g43H)}</span>`);
    if (r.retractMode) chips.push(`<span class="viz-cm-chip is-ret">${esc(r.retractMode)}</span>`);
    if (r.toolCode) chips.push(`<span class="viz-cm-chip is-tool">${esc(r.toolCode)}</span>`);
    if (r.spindleRpm != null) chips.push(`<span class="viz-cm-chip is-s">S${Math.round(r.spindleRpm)}</span>`);
    if (r.feedMmMin != null) {
      const fStr = r.feedUnit === 'mm/rev' ? r.feedMmMin.toFixed(2) : String(Math.round(r.feedMmMin));
      chips.push(`<span class="viz-cm-chip is-f">F${esc(fStr)}</span>`);
    }

    const fmtSigned = (v) => {
      const n = Math.abs(v) < 0.0005 ? 0 : v;
      return `${n >= 0 ? '+' : ''}${n.toFixed(3)}`;
    };

    const rowsHtml = r.mode === 'lathe'
      ? `
        <div class="viz-cm-row"><span class="viz-cm-ax">&Oslash;</span><span class="viz-cm-val">${r.workCoords.dia.toFixed(3)}</span><span class="viz-cm-dtg${Math.abs(r.dtg.dia) > 0.001 ? ' is-moving' : ''}">${fmtSigned(r.dtg.dia)}</span></div>
        <div class="viz-cm-row"><span class="viz-cm-ax">Z</span><span class="viz-cm-val">${r.workCoords.z.toFixed(3)}</span><span class="viz-cm-dtg${Math.abs(r.dtg.z) > 0.001 ? ' is-moving' : ''}">${fmtSigned(r.dtg.z)}</span></div>
      `
      : `
        <div class="viz-cm-row"><span class="viz-cm-ax">X</span><span class="viz-cm-val">${r.workCoords.x.toFixed(3)}</span><span class="viz-cm-dtg${Math.abs(r.dtg.x) > 0.001 ? ' is-moving' : ''}">${fmtSigned(r.dtg.x)}</span></div>
        <div class="viz-cm-row"><span class="viz-cm-ax">Y</span><span class="viz-cm-val">${r.workCoords.y.toFixed(3)}</span><span class="viz-cm-dtg${Math.abs(r.dtg.y) > 0.001 ? ' is-moving' : ''}">${fmtSigned(r.dtg.y)}</span></div>
        <div class="viz-cm-row"><span class="viz-cm-ax">Z</span><span class="viz-cm-val">${r.workCoords.z.toFixed(3)}</span><span class="viz-cm-dtg${Math.abs(r.dtg.z) > 0.001 ? ' is-moving' : ''}">${fmtSigned(r.dtg.z)}</span></div>
      `;

    const sfNote = [
      r.spindleRpm != null ? `${Math.round(r.spindleRpm)} RPM` : null,
      r.feedMmMin != null ? `${r.feedUnit === 'mm/rev' ? r.feedMmMin.toFixed(2) : Math.round(r.feedMmMin)} ${r.feedUnit}` : null,
    ].filter(Boolean).join(' · ');

    this.cncModalsBodyEl.innerHTML = `
      <div class="viz-cm-chips">${chips.join('')}</div>
      <div class="viz-cm-grid">
        <div class="viz-cm-grid-hdr"><span>AX</span><span>WORK (mm)</span><span>DTG (&Delta;mm)</span></div>
        ${rowsHtml}
      </div>
      ${sfNote ? `<div class="viz-cm-meta">${esc(sfNote)}</div>` : ''}
    `;
  }

  _renderCompareBadge(setup) {
    if (!this.compareBadgeEl) return;
    const show = this.simSource === 'compare' && Boolean(this.gcodeSimulation) && Boolean(setup);
    if (!show) {
      if (this.compareBarEl) this.compareBarEl.style.display = 'none';
      this.compareBadgeEl.style.display = 'none';
      this.compareBadgeEl.innerHTML = '';
      if (this.compareHeatmapBtnEl) this.compareHeatmapBtnEl.style.display = 'none';
      if (this.mExtraHeatmapBtnEl) this.mExtraHeatmapBtnEl.style.display = 'none';
      return;
    }
    const sc = this._getSetupCompare(setup);
    const gc = this.gcodeCompare;
    const tol = Number(gc?.tolerance_mm ?? 0.05);
    const maxDev = Number(
      sc?.max_deviation_mm ??
      gc?.max_deviation_mm ??
      this.gcodeVerification?.max_deviation_mm ??
      0
    );
    const setupDivs = this._getSetupDivergences(setup);
    const allDivs = this._getAllDivergences();
    const matched = sc
      ? Boolean(sc.matched)
      : gc
        ? Boolean(gc.matched)
        : (maxDev <= tol && allDivs.length === 0);

    const hm = this._getCompareHeatmapData(setup);
    const devTxt = maxDev.toFixed(2);
    const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    let cls = 'viz-compare-badge is-match';
    let label = `Plan vs G-Code: ${devTxt} mm max dev · MATCH`;
    let title = sc
      ? `Plan ${sc.plan_cutting_segments ?? 0} cuts vs G-Code ${sc.gcode_cutting_segments ?? 0} cuts (tol ≤ ${tol.toFixed(2)} mm)`
      : `Plan and replayed Machine G-Code match within ${tol.toFixed(2)} mm`;

    if (!matched || setupDivs.length > 0) {
      const divCount = setupDivs.length || allDivs.length;
      const severe = maxDev > tol * 2 || divCount > 0;
      cls = severe ? 'viz-compare-badge is-diff' : 'viz-compare-badge is-warn';
      const suffix = divCount > 0
        ? `${divCount} DIVERGENCE${divCount === 1 ? '' : 'S'}`
        : 'DIFF';
      label = `Plan vs G-Code: ${devTxt} mm max dev · ${suffix}`;
      title = divCount > 0
        ? `Click to inspect divergence in G-Code output (max Δ ${maxDev.toFixed(3)} mm, tol ${tol.toFixed(2)} mm)`
        : `Deviation exceeds ${tol.toFixed(2)} mm tolerance`;
    }

    const hmBreakdown = hm
      ? `<span class="viz-compare-hm-stats">${hm.inTolPct.toFixed(1)}% In-Tol &middot; ${hm.excessPct.toFixed(1)}% Excess &middot; ${hm.overcutPct.toFixed(1)}% Overcut</span>`
      : '';

    this.compareBadgeEl.className = hm ? `${cls} has-hm-stats` : cls;
    this.compareBadgeEl.title = title;
    this.compareBadgeEl.innerHTML =
      `<span class="viz-compare-main"><span class="viz-compare-dot"></span><span>${esc(label)}</span></span>${hmBreakdown}`;
    this.compareBadgeEl.style.display = 'inline-flex';

    if (this.compareHeatmapBtnEl) {
      if (hm) {
        this.compareHeatmapBtnEl.style.display = 'inline-flex';
        this.compareHeatmapBtnEl.classList.toggle('active', Boolean(this.showCompareHeatmap));
        this.compareHeatmapBtnEl.textContent = this.showCompareHeatmap ? 'Heatmap: ON' : 'Heatmap';
      } else {
        this.compareHeatmapBtnEl.style.display = 'none';
      }
    }
    if (this.mExtraHeatmapBtnEl) {
      if (hm) {
        this.mExtraHeatmapBtnEl.style.display = '';
        this.mExtraHeatmapBtnEl.classList.toggle('active', Boolean(this.showCompareHeatmap));
        this.mExtraHeatmapBtnEl.textContent = this.showCompareHeatmap ? 'Compare Heatmap: ON' : 'Compare Heatmap';
      } else {
        this.mExtraHeatmapBtnEl.style.display = 'none';
      }
    }
    if (this.compareBarEl) {
      this.compareBarEl.style.display = 'flex';
    }
  }

  _refAxisMeta(axis, isDark = this.theme === 'dark') {
    const key = String(axis || '').toLowerCase();
    if (key === 'rot') {
      return {
        short: 'θ',
        color: isDark ? '#34d399' : '#059669',
        glow: isDark ? 'rgba(16, 185, 129, 0.34)' : 'rgba(5, 150, 105, 0.28)',
      };
    }
    if (key === 'z') {
      return {
        short: 'Z0',
        color: isDark ? '#22d3ee' : '#0891b2',
        glow: isDark ? 'rgba(34, 211, 238, 0.34)' : 'rgba(8, 145, 178, 0.28)',
      };
    }
    if (key === 'x') {
      return {
        short: 'X0',
        color: isDark ? '#fbbf24' : '#d97706',
        glow: isDark ? 'rgba(245, 158, 11, 0.34)' : 'rgba(217, 119, 6, 0.28)',
      };
    }
    if (key === 'y') {
      return {
        short: 'Y0',
        color: isDark ? '#c084fc' : '#7c3aed',
        glow: isDark ? 'rgba(168, 85, 247, 0.34)' : 'rgba(124, 58, 237, 0.28)',
      };
    }
    return {
      short: key ? `${key.toUpperCase()}0` : 'REF',
      color: isDark ? '#f472b6' : '#db2777',
      glow: isDark ? 'rgba(236, 72, 153, 0.34)' : 'rgba(219, 39, 119, 0.28)',
    };
  }

  _refPickupLabel(mode) {
    switch (mode) {
      case 'setup_datum': return 'Setup Datum';
      case 'manual': return 'Manual M00';
      case 'guided_macro': return 'Guided Macro';
      case 'probe': return 'Auto Probe';
      case 'fixture': return 'Fixture';
      default: return mode ? String(mode).replace(/_/g, ' ') : 'Referencing';
    }
  }

  _refOwnerLabel(owner) {
    switch (owner) {
      case 'operator': return 'Operator';
      case 'fixture': return 'Fixture';
      case 'guided_macro': return 'Macro';
      case 'machine_probe': return 'Probe';
      case 'machine': return 'Machine';
      default: return owner ? String(owner).replace(/_/g, ' ') : '';
    }
  }

  _refPhaseLabel(phase) {
    switch (phase) {
      case 'pre_cut': return 'Pre-Cut';
      case 'post_cut': return 'Post-Cut';
      case 'both': return 'Pre+Verify';
      default: return '';
    }
  }

  _renderReferencingCard(setup, colls = []) {
    if (!this.handoffCardEl) return;
    const esc = (s) => String(s ?? '').replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    const ref = setup?.referencing || null;
    const handoff = setup?.mill?.handoff || null;

    if (ref && Array.isArray(ref.axes) && ref.axes.length > 0) {
      if (this._focusedRefAxis && !ref.axes.some((a) => a.axis === this._focusedRefAxis)) {
        this._focusedRefAxis = null;
      }
      const mode = ref.pickup_mode || 'setup_datum';
      const isProbe = mode === 'probe';
      const isGuided = mode === 'guided_macro';
      const isManual = mode === 'manual';
      const wo = ref.work_offset || setup?.mill?.work_offset || `G${53 + (setup?.setup_index || 1)}`;
      const has2Phase = Boolean(ref.has_preliminary_cut && ref.locate_at_segment != null);

      this.handoffCardEl.style.display = 'flex';
      this.handoffCardEl.classList.add('is-ref-card');
      this.handoffCardEl.classList.toggle('collapsed', Boolean(this._handoffCollapsed));
      this.handoffHdrEl?.setAttribute('aria-expanded', String(!this._handoffCollapsed));
      if (this.handoffCaretEl) {
        this.handoffCaretEl.innerHTML = this._handoffCollapsed ? '&#9656;' : '&#9662;';
      }
      this.handoffCardEl.classList.toggle('mode-probe', isProbe);
      this.handoffCardEl.classList.toggle('mode-guided', isGuided);
      this.handoffCardEl.classList.toggle('mode-manual', isManual);
      this.handoffCardEl.classList.toggle('mode-datum', !isProbe && !isGuided && !isManual);
      this.handoffCardEl.classList.toggle('has-crash', colls.length > 0);

      const twoPhaseBadge = ref.has_preliminary_cut
        ? `<span class="viz-ref-hdr-pill is-2phase" title="${esc(ref.preliminary_cut_label || 'Preliminary facing cut before XY datum pickup')}">2-Phase</span>`
        : '';
      this.handoffTitleEl.innerHTML = `
        <span class="viz-ref-wo-pill">${esc(wo)}</span>
        <span class="viz-ref-mode-pill">${esc(this._refPickupLabel(mode))}</span>
        ${twoPhaseBadge}
      `;

      let html = '';

      if (has2Phase) {
        const preLabel = ref.preliminary_cut_label
          ? `1. Before Facing`
          : '1. Before Facing';
        const preTitle = ref.preliminary_cut_label
          ? `Jump to start (before ${ref.preliminary_cut_label})`
          : 'Jump to segment 0 (raw stock / carrier tab intact)';
        const postTitle = `Jump to segment ${ref.locate_at_segment} (after facing — precision XY pickup)`;
        html += `
          <div class="viz-ref-phase-bar" role="group" aria-label="Referencing Phase">
            <button type="button" class="viz-ref-phase-btn" data-ref-phase="before" title="${esc(preTitle)}">${esc(preLabel)}</button>
            <button type="button" class="viz-ref-phase-btn" data-ref-phase="after" title="${esc(postTitle)}">2. After Facing</button>
          </div>
        `;
        if (ref.pre_cut_xy_note) {
          html += `<div class="viz-ref-precut-note" data-el="ref-precut-note" style="display:none;">${esc(ref.pre_cut_xy_note)}</div>`;
        }
      }

      html += `<div class="viz-ref-axes">`;
      for (const ax of ref.axes) {
        const axKey = String(ax.axis || '').toLowerCase();
        const meta = this._refAxisMeta(axKey);
        const ownerLabel = this._refOwnerLabel(ax.owner);
        const phaseLabel = ref.has_preliminary_cut ? this._refPhaseLabel(ax.phase) : '';
        const mathParts = [];
        if (ax.formula) mathParts.push(ax.formula);
        if (ax.check_note) {
          mathParts.push(ax.check_note);
        } else if (Number.isFinite(ax.check_span_mm)) {
          const tolStr = Number.isFinite(ax.check_tol_mm) ? ` ±${ax.check_tol_mm}` : '';
          mathParts.push(`Check ${Number(ax.check_span_mm).toFixed(3)} mm${tolStr}`);
        }
        const mathLine = mathParts.join(' · ');

        html += `
          <button type="button" class="viz-ref-row axis-${esc(axKey)}" data-ref-axis="${esc(axKey)}" data-ref-phase-tag="${esc(ax.phase || 'pre_cut')}" data-ref-active-from="${Number(ax.active_from_segment || 0)}" title="Click to isolate ${esc(ax.label || meta.short)} in viewport">
            <div class="viz-ref-row-top">
              <span class="viz-ref-axis-pill axis-${esc(axKey)}">${esc(meta.short)}</span>
              <span class="viz-ref-axis-name">${esc(ax.chip || ax.label || meta.short)}</span>
              <span class="viz-ref-row-tags">
                ${phaseLabel ? `<span class="viz-ref-tag is-phase-${esc(ax.phase || 'pre_cut')}">${esc(phaseLabel)}</span>` : ''}
                ${ownerLabel ? `<span class="viz-ref-tag is-owner">${esc(ownerLabel)}</span>` : ''}
              </span>
            </div>
            ${ax.summary ? `<div class="viz-ref-row-summary">${esc(ax.summary)}</div>` : ''}
            ${mathLine ? `<div class="viz-ref-row-math">${esc(mathLine)}</div>` : ''}
          </button>
        `;
      }
      html += `</div>`;

      // Expandable Checklist drawer if legacy mill.handoff checklist exists
      const clLines = handoff
        ? (Array.isArray(handoff.checklist) && handoff.checklist.length > 0
            ? handoff.checklist
            : [handoff.flip_note, handoff.manual_note].filter(Boolean))
        : [];
      if (clLines.length > 0) {
        html += `
          <div class="viz-ref-checklist ${this._refChecklistOpen ? 'open' : ''}">
            <button type="button" class="viz-ref-checklist-hdr" data-ref-checklist-toggle="1">
              <span>Operator Checklist (${clLines.length})</span>
              <span data-ref-cl-caret>${this._refChecklistOpen ? '&#9662;' : '&#9656;'}</span>
            </button>
            <div class="viz-ref-checklist-body">
              <ol class="viz-handoff-list">${clLines.map((l) => `<li>${esc(String(l).replace(/^\d+\.\s*/, ''))}</li>`).join('')}</ol>
            </div>
          </div>
        `;
      }

      this.handoffBodyEl.innerHTML = html;
      this._refCardPhaseKey = '';
      this._syncReferencingCardState();
      return;
    }

    // Graceful fallback: legacy mill.handoff card when setup.referencing is absent
    this.handoffCardEl.classList.remove('is-ref-card', 'mode-datum');
    if (this.handoffResetBtnEl) this.handoffResetBtnEl.style.display = 'none';
    if (handoff) {
      const isProbe = handoff.mode === 'probe';
      const isGuided = handoff.mode === 'guided_macro';
      const wo = handoff.work_offset || 'G55';
      const tag = handoff.from_datum ? ` · ${handoff.from_datum}` : '';
      this.handoffCardEl.style.display = 'block';
      this.handoffCardEl.classList.toggle('collapsed', Boolean(this._handoffCollapsed));
      this.handoffHdrEl?.setAttribute('aria-expanded', String(!this._handoffCollapsed));
      if (this.handoffCaretEl) {
        this.handoffCaretEl.innerHTML = this._handoffCollapsed ? '&#9656;' : '&#9662;';
      }
      this.handoffCardEl.classList.toggle('mode-probe', isProbe);
      this.handoffCardEl.classList.toggle('mode-guided', isGuided);
      this.handoffCardEl.classList.toggle('mode-manual', !isProbe && !isGuided);
      this.handoffCardEl.classList.toggle('has-crash', colls.length > 0);
      this.handoffTitleEl.textContent = isProbe
        ? `AUTO PROBE · ${wo}${tag}`
        : isGuided
          ? `GUIDED MACRO · ${wo} · #5021-#5023 → G10 L2`
          : `MANUAL PICKUP · ${wo}${tag}`;

      const lines = Array.isArray(handoff.checklist) && handoff.checklist.length > 0
        ? handoff.checklist
        : [handoff.flip_note, handoff.manual_note].filter(Boolean);
      this.handoffBodyEl.innerHTML = lines.length > 0
        ? `<ol class="viz-handoff-list">${lines.map((l) => `<li>${esc(l.replace(/^\d+\.\s*/, ''))}</li>`).join('')}</ol>`
        : `<div>${esc(handoff.manual_method || 'Confirm work offset before cutting.')}</div>`;
    } else {
      this.handoffCardEl.style.display = 'none';
    }
  }

  _syncReferencingCardState() {
    if (!this.handoffCardEl || !this.handoffCardEl.classList.contains('is-ref-card')) return;
    const setup = this._activeSetup();
    const ref = setup?.referencing;
    if (!ref) return;

    const curIdx = Math.floor(this.playPos);
    const has2Phase = Boolean(ref.has_preliminary_cut && ref.locate_at_segment != null);
    const isBefore = has2Phase && curIdx < Number(ref.locate_at_segment);
    const stateKey = `${this.setupIdx}:${isBefore ? 'before' : 'after'}:${this._focusedRefAxis || ''}`;
    if (this._refCardPhaseKey === stateKey) return;
    this._refCardPhaseKey = stateKey;

    if (this.handoffResetBtnEl) {
      this.handoffResetBtnEl.style.display = this._focusedRefAxis ? 'inline-flex' : 'none';
    }

    if (has2Phase) {
      const beforeBtn = this.handoffBodyEl.querySelector('[data-ref-phase="before"]');
      const afterBtn = this.handoffBodyEl.querySelector('[data-ref-phase="after"]');
      beforeBtn?.classList.toggle('active', isBefore);
      afterBtn?.classList.toggle('active', !isBefore);
      const noteEl = this.handoffBodyEl.querySelector('[data-el="ref-precut-note"]');
      if (noteEl) noteEl.style.display = isBefore ? 'block' : 'none';
    }

    this.handoffBodyEl.querySelectorAll('[data-ref-axis]').forEach((row) => {
      const ax = row.dataset.refAxis;
      const activeFrom = Number(row.dataset.refActiveFrom || 0);
      const isPendingPostCut = has2Phase && activeFrom > 0 && curIdx < activeFrom;
      const isFocused = Boolean(this._focusedRefAxis && this._focusedRefAxis === ax);
      const isDimmed = Boolean(this._focusedRefAxis && this._focusedRefAxis !== ax);
      row.classList.toggle('is-focused', isFocused);
      row.classList.toggle('is-dimmed', isDimmed);
      row.classList.toggle('is-pending-postcut', isPendingPostCut);
    });
  }

  _activeSegmentIndex(setup) {
    const total = setup?.segments?.length || 0;
    if (total === 0) return -1;
    const fullCount = Math.floor(this.playPos);
    return clamp(fullCount < total ? fullCount : total - 1, 0, total - 1);
  }

  _notifyCurrentStep() {
    const setup = this._activeSetup();
    const idx = this._activeSegmentIndex(setup);
    if (!setup || idx < 0) {
      if (this._lastNotifiedGcodeKey !== null) {
        this._lastNotifiedGcodeKey = null;
        this.onGcodeLineActive({
          setup_index: null,
          program_key: null,
          gcode_line: null,
          playing: this.playing,
          jump: false,
        });
      }
      return;
    }
    const seg = setup.segments[idx];
    if (!seg) return;
    const isGcodeMode = this.simSource === 'gcode' || this.simSource === 'compare';
    const programKey = isGcodeMode ? this._resolveGcodeProgramKey(setup) : null;
    const gcodeLine = isGcodeMode ? this._resolveActiveGcodeLine(setup, idx) : null;

    const stepKey = `${seg.setup_index}:${seg.step_index}`;
    if (stepKey !== this._lastNotifiedStepKey) {
      this._lastNotifiedStepKey = stepKey;
      this.onStepActive({
        setup_index: seg.setup_index,
        step_index: seg.step_index,
        step_title: seg.step_title,
        source_line: seg.source_line,
        gcode_line: gcodeLine,
        program_key: programKey,
      });
    }

    const gcKey = isGcodeMode && gcodeLine ? `${programKey}:${gcodeLine}` : null;
    if (gcKey !== this._lastNotifiedGcodeKey) {
      this._lastNotifiedGcodeKey = gcKey;
      this.onGcodeLineActive({
        setup_index: setup.setup_index,
        program_key: programKey,
        gcode_line: gcodeLine,
        playing: this.playing,
        jump: false,
      });
    }
  }

  _updateHudGcodeLine(setup, seg) {
    if (!this.hudGcodeEl) return;
    const isGcodeMode = this.simSource === 'gcode' || this.simSource === 'compare';
    if (!isGcodeMode || !setup || !seg) {
      this.hudGcodeEl.style.display = 'none';
      this.hudGcodeEl.innerHTML = '';
      this._activeHudGcodeMeta = null;
      return;
    }
    const activeIdx = this._activeSegmentIndex(setup);
    const lineNum = this._resolveActiveGcodeLine(setup, activeIdx);
    if (!lineNum) {
      this.hudGcodeEl.style.display = 'none';
      this.hudGcodeEl.innerHTML = '';
      this._activeHudGcodeMeta = null;
      return;
    }
    const rawLine = this._lookupGcodeLine(setup, lineNum);
    const blockText = String(rawLine || '').trim();
    const programKey = this._resolveGcodeProgramKey(setup);
    this._activeHudGcodeMeta = {
      setup_index: setup.setup_index,
      program_key: programKey,
      gcode_line: lineNum,
    };
    const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    if (blockText) {
      this.hudGcodeEl.innerHTML =
        `<span class="viz-hud-nc-ln">NC L${lineNum}</span>` +
        `<span class="viz-hud-nc-sep">&middot;</span>` +
        `<span class="viz-hud-nc-code">${esc(blockText)}</span>`;
      this.hudGcodeEl.title = `NC L${lineNum}: ${blockText} — Click to jump to G-Code output`;
    } else {
      this.hudGcodeEl.innerHTML = `<span class="viz-hud-nc-ln">NC L${lineNum}</span>`;
      this.hudGcodeEl.title = `NC L${lineNum} — Click to jump to G-Code output`;
    }
    this.hudGcodeEl.style.display = 'flex';
  }

  _updateHud(setup, seg, pos, total, extra5x = null, latheTs = null) {
    this._lastHudState = { setup, seg, pos, total, extra5x, latheTs };
    if (!this._editingMoveCounter) {
      this.moveCounterEl.textContent = this._mobileMode
        ? `${Math.floor(this.playPos)}/${total}`
        : `${Math.floor(this.playPos)} / ${total}`;
    }
    this._syncScrubberRange(setup);
    this._syncReferencingCardState();
    this._syncMobileStepPill(setup, seg);
    this._syncMobileEngineChip();

    const hideTailstockHud = () => {
      if (this.hudTailstockEl) {
        this.hudTailstockEl.style.display = 'none';
        this.hudTailstockEl.innerHTML = '';
      }
    };

    if (!setup) {
      this.hudStepEl.textContent = 'No simulation available';
      this.hudSubEl.textContent = 'Fix syntax errors or compile to visualize stock removal';
      this.hudCoordsEl.textContent = '';
      this._updateHudGcodeLine(null, null);
      this._updateCncModalsHud(null, null, null);
      if (this.hudRotaryEl) {
        this.hudRotaryEl.style.display = 'none';
        this.hudRotaryEl.innerHTML = '';
      }
      hideTailstockHud();
      if (this._mobileActiveSheet === 'sheetC') this._syncMobileSheetC();
      return;
    }

    const setupCount = this.simulation?.setups?.length || 0;
    const opPrefix = setupCount > 1 ? `Op ${setup.setup_index}/${setupCount} · ` : '';

    if (!seg) {
      this.hudStepEl.textContent = `${opPrefix}${setup.title} — Raw Stock`;
      this.hudSubEl.textContent = 'Press Play or drag scrubber to simulate cutting';
      this.hudCoordsEl.textContent = '';
      this._updateHudGcodeLine(null, null);
      this._updateCncModalsHud(null, null, null);
      if (this.hudRotaryEl) {
        this.hudRotaryEl.style.display = 'none';
        this.hudRotaryEl.innerHTML = '';
      }
      if (this.simulation.flavor === 'lathe' && latheTs) {
        this._renderTailstockHudPill(latheTs);
      } else {
        hideTailstockHud();
      }
      if (this._mobileActiveSheet === 'sheetC') this._syncMobileSheetC();
      return;
    }

    const toolInfo = setup.tools?.[seg.tool_name];
    const toolMeta = toolInfo
      ? `${seg.tool_name} (${toolInfo.dia_mm ? `Ø${toolInfo.dia_mm}mm` : toolInfo.tool_type})`
      : (seg.tool_name || seg.op_kind);

    this.hudStepEl.textContent = `${opPrefix}S${seg.setup_index}.${seg.step_index} · ${seg.step_title}`;
    this.hudSubEl.textContent = `${seg.op_kind.toUpperCase()} · Tool: ${toolMeta} · ${seg.kind.toUpperCase()}`;
    this._updateHudGcodeLine(setup, seg);
    this._updateCncModalsHud(setup, seg, pos);

    if (this.simulation.flavor === 'lathe') {
      const dia = Math.abs(pos[0] * 2);
      this.hudCoordsEl.textContent = `Ø ${dia.toFixed(2)} mm   Z ${pos[2].toFixed(2)} mm`;
      if (this.hudRotaryEl) this.hudRotaryEl.style.display = 'none';
      if (latheTs) {
        this._renderTailstockHudPill(latheTs);
      } else {
        hideTailstockHud();
      }
    } else if (setup.mill5 || this.simulation.flavor === 'mill_5axis' || this.simulation.flavor === 'mill_turn') {
      hideTailstockHud();
      const rot = extra5x?.rotary || seg.rotary_deg || [0, 0, 0];
      const kin = setup.mill5?.kinematics || (this.simulation.flavor === 'mill_turn' ? 'integrex_mill_turn_bc' : 'trunnion_ac');
      const isIntegrex = kin === 'integrex_mill_turn_bc';
      const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
      const wpName = extra5x?.workPlane || seg.work_plane || (seg.op_kind === 'sampled_5axis' ? 'RTCP 5-Axis' : 'G54 (+Z)');
      const modeNice = this.mill5View === 'part' ? 'Part View' : 'Machine View';

      if (isIntegrex) {
        const bVal = Number(rot[1] || 0);
        const cVal = Number(rot[2] || 0);
        const wpLow = String(wpName || '').toLowerCase();
        const isSub = wpLow.includes('sub');
        const isTurn = wpLow.includes('turning') || [
          'face', 'turn_rough', 'turn_finish', 'groove', 'thread',
          'bore_rough', 'bore_finish', 'part_off', 'back_face', 'part_transfer',
        ].includes(seg.op_kind);

        if (isTurn) {
          const dia = Math.hypot(pos[0], pos[1]) * 2;
          this.hudCoordsEl.textContent = `Ø ${dia.toFixed(2)} mm   Z ${pos[2].toFixed(2)} mm`;
        } else {
          this.hudCoordsEl.textContent = `X ${pos[0].toFixed(2)}   Y ${pos[1].toFixed(2)}   Z ${pos[2].toFixed(2)} mm`;
        }

        if (this.hudRotaryEl) {
          const modePill = isSub
            ? 'Sub-Spindle Op 2'
            : isTurn
              ? 'INTEGREX i-200ST · Turning'
              : `INTEGREX i-200ST · B-Axis Mill · B${bVal.toFixed(0)}° C${cVal.toFixed(0)}°`;
          this.hudRotaryEl.innerHTML =
            `<span>B ${bVal.toFixed(1)}°   C ${cVal.toFixed(1)}°</span>` +
            `<span class="viz-hud-wp-pill">${esc(modePill)}</span>` +
            `<span class="viz-hud-wp-pill">${esc(wpName)} · ${esc(modeNice)}</span>`;
          this.hudRotaryEl.style.display = 'flex';
        }
      } else {
        this.hudCoordsEl.textContent = `X ${pos[0].toFixed(2)}   Y ${pos[1].toFixed(2)}   Z ${pos[2].toFixed(2)} mm`;
        if (this.hudRotaryEl) {
          const rotStr = kin === 'trunnion_ac'
            ? `A ${Number(rot[0] || 0).toFixed(1)}°   C ${Number(rot[2] || 0).toFixed(1)}°`
            : (kin === 'trunnion_bc' || kin === 'head_table_bc')
              ? `B ${Number(rot[1] || 0).toFixed(1)}°   C ${Number(rot[2] || 0).toFixed(1)}°`
              : `A ${Number(rot[0] || 0).toFixed(1)}°   B ${Number(rot[1] || 0).toFixed(1)}°   C ${Number(rot[2] || 0).toFixed(1)}°`;
          const kinNice = kin === 'head_table_bc' ? 'Head-Table B/C' : kin === 'trunnion_bc' ? 'Trunnion B/C' : 'Trunnion A/C';
          this.hudRotaryEl.innerHTML =
            `<span>${esc(rotStr)}</span>` +
            `<span class="viz-hud-wp-pill">${esc(wpName)}</span>` +
            `<span class="viz-hud-wp-pill">${esc(kinNice)} · ${esc(modeNice)}</span>`;
          this.hudRotaryEl.style.display = 'flex';
        }
      }
    } else {
      this.hudCoordsEl.textContent = `X ${pos[0].toFixed(2)}   Y ${pos[1].toFixed(2)}   Z ${pos[2].toFixed(2)} mm`;
      if (this.hudRotaryEl) this.hudRotaryEl.style.display = 'none';
      hideTailstockHud();
    }
    if (this._mobileActiveSheet === 'sheetC') {
      this._syncMobileSheetC();
    }
  }

  _renderTailstockHudPill(ts) {
    if (!this.hudTailstockEl) return;
    if (!ts) {
      this.hudTailstockEl.style.display = 'none';
      this.hudTailstockEl.innerHTML = '';
      return;
    }
    const esc = (s) => String(s).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;');
    const codeTag = ts.controllerCode ? ` (${ts.controllerCode})` : (ts.mode === 'manual' ? ' (M00)' : '');
    let cls = 'is-retracted';
    let label = `TAILSTOCK: RETRACTED`;
    if (ts.isColliding) {
      cls = 'is-collision';
      label = `TAILSTOCK: COLLISION · Z${ts.centerZ.toFixed(1)}mm`;
    } else if (ts.awaitingManualConfirm) {
      cls = 'is-manual';
      label = `TAILSTOCK: MANUAL STOP${codeTag || ' (M00)'}`;
    } else if (ts.state === 'approaching') {
      cls = 'is-moving';
      label = `TAILSTOCK: APPROACHING · Z${ts.tipZ.toFixed(1)}mm${codeTag}`;
    } else if (ts.state === 'retracting') {
      cls = 'is-moving';
      label = `TAILSTOCK: RETRACTING · Z${ts.tipZ.toFixed(1)}mm${codeTag}`;
    } else if (ts.state === 'engaged') {
      cls = 'is-engaged';
      label = `TAILSTOCK: ENGAGED · Z${ts.centerZ.toFixed(1)}mm${codeTag}`;
    } else {
      cls = 'is-retracted';
      label = `TAILSTOCK: RETRACTED${codeTag}`;
    }

    const metaParts = [];
    metaParts.push(ts.mode === 'manual' ? 'MANUAL · No OEM M-code' : `AUTO${ts.controllerCode ? ` ${ts.controllerCode}` : ''}`);
    if (ts.state === 'engaged' && ts.supportedSpan && ts.supportedSpan.lengthMm > 1) {
      metaParts.push(`Span ${ts.supportedSpan.lengthMm.toFixed(1)}mm`);
    }
    this.hudTailstockEl.innerHTML =
      `<span class="viz-ts-pill ${cls}"><span class="viz-ts-dot"></span>${esc(label)}</span>` +
      `<span class="viz-ts-meta">${esc(metaParts.join(' · '))}</span>`;
    this.hudTailstockEl.style.display = 'flex';
  }

  /* ===== MASTER RENDER ===== */

  render() {
    if (this._destroyed || !this.stageEl || !this.ctx) return;
    const ctx = this.ctx;
    const rect = this.stageEl.getBoundingClientRect();
    const W = rect.width;
    const H = rect.height;
    if (W < 10 || H < 10) return;

    const isDark = this.theme === 'dark';
    ctx.clearRect(0, 0, W, H);

    this._hitCrashBoxes = [];
    this._hitGougeBoxes = [];
    this._hitDivergenceBoxes = [];
    this._hitDiagBoxes = [];
    this._hitProfilePolys = [];
    this._hitFixtureBoxes = [];
    const setup = this._activeSetup();
    const glReady = Boolean(this.gl && !(typeof this.gl.isContextLost === 'function' && this.gl.isContextLost()));
    const isLathe3D = Boolean(setup && this.simulation?.flavor === 'lathe' && this.latheView === '3d' && setup.lathe && glReady);
    const isMill5WebGL = Boolean(setup && setup.mill5 && glReady);
    const isMillWebGL = Boolean(setup && this.simulation?.flavor !== 'lathe' && setup.mill && glReady);
    const useWebGLNow = isMillWebGL || isMill5WebGL || isLathe3D;

    this.glCanvas.style.display = useWebGLNow ? 'block' : 'none';
    if (!useWebGLNow) {
      ctx.fillStyle = isDark ? '#0a0a0b' : '#fbfbfa';
      ctx.fillRect(0, 0, W, H);
      this._drawBackdropGrid(ctx, W, H, isDark);
    } else if (this.gl) {
      this.gl.clearColor(0, 0, 0, 0);
      this.gl.clear(this.gl.COLOR_BUFFER_BIT | this.gl.DEPTH_BUFFER_BIT);
    }

    if (!setup) {
      this._updateHud(null, null, [0, 0, 0], 0);
      return;
    }

    this._syncExactFrameIfNeeded();

    if (this.simulation.flavor === 'lathe' && setup.lathe) {
      if (isLathe3D) {
        this._renderLathe3D(ctx, W, H, setup, isDark);
      } else {
        this._renderLathe(ctx, W, H, setup, isDark);
      }
    } else if (setup.mill5) {
      this._renderMill5D(ctx, W, H, setup, isDark, isMill5WebGL);
    } else if (setup.mill) {
      this._renderMill3D(ctx, W, H, setup, isDark, isMillWebGL);
    }
  }

  _drawBackdropGrid(ctx, W, H, isDark) {
    ctx.save();
    ctx.strokeStyle = isDark ? 'rgba(237, 237, 236, 0.035)' : 'rgba(12, 12, 13, 0.04)';
    ctx.lineWidth = 1;
    const step = 32;
    ctx.beginPath();
    for (let x = 0; x < W; x += step) {
      ctx.moveTo(x + 0.5, 0);
      ctx.lineTo(x + 0.5, H);
    }
    for (let y = 0; y < H; y += step) {
      ctx.moveTo(0, y + 0.5);
      ctx.lineTo(W, y + 0.5);
    }
    ctx.stroke();
    ctx.restore();
  }

  /* ===== LATHE 2D AXISYMMETRIC CROSS-SECTION (HIGH-RES 0.10-0.25mm BINS) ===== */

  _getLatheProfileAt(setup, segCount, fracPos) {
    const L = setup.lathe;
    const segs = setup.segments || [];
    if (segCount <= 0) {
      return { od: L.initial_od_r, id: L.initial_id_r };
    }
    if (segCount >= segs.length && (!fracPos || fracPos >= segs.length)) {
      return { od: L.final_od_r, id: L.final_id_r };
    }

    const cacheKey = `lathe:${this.simSource}:${this.setupIdx}:${segCount}`;
    if (this._carveCacheKey === cacheKey && this._carveCacheData) {
      return this._carveCacheData;
    }

    let baseIdx = 0;
    let od = Float64Array.from(L.initial_od_r);
    let id = Float64Array.from(L.initial_id_r);
    if (Array.isArray(L.step_snapshots)) {
      for (const snap of L.step_snapshots) {
        const snapCount = (snap.after_segment ?? -1) + 1;
        if (snapCount > 0 && snapCount <= segCount && snapCount > baseIdx) {
          baseIdx = snapCount;
          od = Float64Array.from(snap.od_r);
          id = Float64Array.from(snap.id_r);
        }
      }
    }

    const zBins = L.z_bins;
    const binSize = L.bin_size_mm || 0.15;
    const z0Bin = zBins[0] ?? L.z_min_mm;
    const nBins = zBins.length;

    for (let i = baseIdx; i < Math.min(segCount, segs.length); i++) {
      const s = segs[i];
      if (s.kind === 'rapid' || s.kind === 'pause' || s.kind === 'tailstock_engage' || s.kind === 'tailstock_retract' || s.op_kind === 'thread' || s.kind === 'thread') continue;
      const r0 = Math.abs(s.from[0]);
      const z0 = s.from[2];
      const r1 = Math.abs(s.to[0]);
      const z1 = s.to[2];
      const toolInfo = setup.tools?.[s.tool_name];
      const toolType = toolInfo?.tool_type || toolInfo?.type || '';
      const opKind = s.op_kind || '';

      if (opKind === 'face') {
        const zCutLim = z1 - binSize * 0.55;
        for (let b = 0; b < nBins; b++) {
          if (zBins[b] >= zCutLim) {
            od[b] = 0;
            id[b] = 0;
          }
        }
        continue;
      }

      if (opKind === 'groove' || opKind === 'part_off') {
        // Match Rust simulate.rs exact front-corner-referenced blade geometry: [z - tool_width, z]
        const toolWidth = toolInfo?.width_mm || 3.0;
        const isIdGroove = opKind === 'groove' && toolType === 'id_groove';
        const zLo = z1 - toolWidth - 0.05;
        const zHi = z1 + binSize * 0.6;
        const iLo = clamp(Math.floor((zLo - z0Bin) / binSize), 0, nBins - 1);
        const iHi = clamp(Math.ceil((zHi - z0Bin) / binSize), 0, nBins - 1);
        for (let b = iLo; b <= iHi; b++) {
          const zb = zBins[b];
          if (zb < zLo || zb > zHi || od[b] <= 0) continue;
          if (isIdGroove) {
            id[b] = Math.max(id[b], Math.min(r1, od[b]));
            if (id[b] >= od[b]) {
              od[b] = 0;
              id[b] = 0;
            }
          } else {
            od[b] = Math.min(od[b], r1);
            if (od[b] <= id[b]) {
              od[b] = 0;
              id[b] = 0;
            }
          }
        }
        continue;
      }

      if (opKind === 'drill' || opKind === 'center_drill' || opKind === 'spot_drill' || opKind === 'ream' || opKind === 'tap') {
        const drillR = (toolInfo?.dia_mm || 10) * 0.5;
        const zLo = Math.min(z0, z1) - 0.05;
        const zHi = Math.max(z0, z1) + 0.05;
        const iLo = clamp(Math.floor((zLo - z0Bin) / binSize), 0, nBins - 1);
        const iHi = clamp(Math.ceil((zHi - z0Bin) / binSize), 0, nBins - 1);
        for (let b = iLo; b <= iHi; b++) {
          const zb = zBins[b];
          if (zb >= zLo && zb <= zHi && od[b] > 0 && drillR > id[b]) {
            id[b] = Math.min(od[b], drillR);
          }
        }
        continue;
      }

      const isInternal = opKind.startsWith('bore');
      const hasArc = Array.isArray(s.arc_center) && typeof s.arc_sweep_rad === 'number' && Math.abs(s.arc_sweep_rad) > 1e-6;
      const carveLinearSub = (sr0, sz0, sr1, sz1) => {
        const za = Math.min(sz0, sz1);
        const zbMax = Math.max(sz0, sz1);
        const zLo = za - 0.05;
        const zHi = zbMax + 0.05;
        const iLo = clamp(Math.floor((zLo - z0Bin) / binSize), 0, nBins - 1);
        const iHi = clamp(Math.ceil((zHi - z0Bin) / binSize), 0, nBins - 1);
        if (isInternal) {
          for (let b = iLo; b <= iHi; b++) {
            const zb = zBins[b];
            if (zb < zLo || zb > zHi || od[b] <= 0) continue;
            const t = Math.abs(sz1 - sz0) > 1e-6 ? clamp((zb - sz0) / (sz1 - sz0), 0, 1) : 1;
            const rAt = lerp(sr0, sr1, t);
            if (rAt > id[b]) id[b] = Math.min(od[b], rAt);
          }
        } else if (zbMax - za > 1e-4) {
          for (let b = iLo; b <= iHi; b++) {
            const zb = zBins[b];
            if (zb < zLo || zb > zHi || od[b] <= 0) continue;
            const t = clamp((zb - sz0) / (sz1 - sz0), 0, 1);
            const rAt = lerp(sr0, sr1, t);
            if (rAt < od[b]) od[b] = Math.max(id[b], rAt);
          }
        }
      };

      if (hasArc) {
        const steps = Math.max(4, Math.min(20, Math.ceil(Math.abs(s.arc_sweep_rad) / (Math.PI / 16))));
        let prev = [r0, 0, z0];
        for (let k = 1; k <= steps; k++) {
          const cur = k === steps ? [r1, 0, z1] : evalLatheSegmentPoint(s, k / steps);
          carveLinearSub(Math.abs(prev[0]), prev[2], Math.abs(cur[0]), cur[2]);
          prev = cur;
        }
      } else {
        carveLinearSub(r0, z0, r1, z1);
      }
    }

    const res = { od, id };
    this._carveCacheKey = cacheKey;
    this._carveCacheData = res;
    return res;
  }

  _getActiveLatheThreads(setup, fullCount, playPos) {
    const L = setup.lathe;
    const raw = Array.isArray(L?.threads) ? L.threads : [];
    if (raw.length === 0) return [];
    const total = (setup.segments || []).length;
    const atEnd = fullCount >= total || playPos >= total;
    const out = [];
    for (const th of raw) {
      const segIdx = th.after_segment ?? 0;
      if (atEnd || fullCount > segIdx) {
        out.push({ ...th, depthFraction: 1 });
      } else if (fullCount === segIdx) {
        const frac = clamp(playPos - fullCount, 0.05, 1);
        out.push({ ...th, depthFraction: Math.round(frac * 10) / 10 });
      }
    }
    return out;
  }

  _getActiveLatheKnurls(setup, fullCount, playPos) {
    const L = setup.lathe;
    const raw = Array.isArray(L?.knurls) ? L.knurls : [];
    if (raw.length === 0) return [];
    const total = (setup.segments || []).length;
    const atEnd = fullCount >= total || playPos >= total;
    const out = [];
    for (const kn of raw) {
      const segIdx = kn.after_segment ?? 0;
      if (atEnd || fullCount >= segIdx) {
        out.push(kn);
      }
    }
    return out;
  }

  /**
   * Compute dynamic frame-accurate tailstock state from `tailstock_initial_active` + `tailstock_events`
   * at fractional playback position `playPos`. Falls back cleanly to static `tailstock_active` when
   * no timeline events exist.
   */
  _getLatheTailstockState(setup, playPos, od, id) {
    const L = setup?.lathe;
    if (!L) return null;
    const segs = setup.segments || [];
    const hasTimeline = Array.isArray(L.tailstock_events) || typeof L.tailstock_initial_active === 'boolean';
    const events = Array.isArray(L.tailstock_events) ? L.tailstock_events : [];

    // Fallback for static or legacy JSON with tailstock_active and no timeline events
    if (!hasTimeline) {
      if (!L.tailstock_active && L.tailstock_center_z_mm == null) return null;
    } else if (!L.tailstock_initial_active && !L.tailstock_active && events.length === 0) {
      return null;
    }

    const stockR = Math.max(8, (L.stock_dia_mm || 40) * 0.5);
    const zBins = L.z_bins || [];
    const nBins = zBins.length;

    // Locate current machined front face Z & any center-drilled hole depth at the front face
    let faceZ = 0.0;
    let faceIdx = -1;
    if (nBins > 0 && od && id) {
      for (let i = nBins - 1; i >= 0; i--) {
        if (od[i] - id[i] > 0.04) {
          faceZ = zBins[i];
          faceIdx = i;
          break;
        }
      }
    }
    let centerHoleDepth = 0;
    if (faceIdx >= 0 && id) {
      let holeStartZ = null;
      let holeEndZ = null;
      for (let i = faceIdx; i >= Math.max(0, faceIdx - 120); i--) {
        if (id[i] > 0.25 && id[i] < stockR * 0.55) {
          if (holeStartZ === null) holeStartZ = zBins[i];
          holeEndZ = zBins[i];
        } else if (holeStartZ !== null) {
          break;
        }
      }
      if (holeStartZ !== null && holeEndZ !== null && Math.abs(faceZ - holeStartZ) <= 1.2) {
        centerHoleDepth = Math.max(0, holeStartZ - holeEndZ);
      }
    }

    // Sort timeline events by resolved 0-based segment index
    const resolvedEvents = events
      .map((ev) => ({
        ev,
        segIdx: this._resolveTailstockEventSegIdx(ev, segs),
      }))
      .filter((item) => item.segIdx >= 0)
      .sort((a, b) => a.segIdx - b.segIdx);

    const firstEngage = resolvedEvents.find((e) => e.ev.action === 'engage')?.ev || null;
    let centerZ = Number.isFinite(firstEngage?.center_z_mm)
      ? firstEngage.center_z_mm
      : (Number.isFinite(L.tailstock_center_z_mm) ? L.tailstock_center_z_mm : faceZ);
    let retractedBaseZ = Number.isFinite(firstEngage?.retracted_z_mm)
      ? firstEngage.retracted_z_mm
      : (Math.max(faceZ, L.z_max_mm || 0) + 46);
    let mode = firstEngage?.mode || 'auto';
    let controllerCode = firstEngage?.controller_code || (mode === 'manual' ? 'M00' : '');

    const computeSeatGeom = (cz) => {
      if (cz <= faceZ + 1.0) {
        const seatIn = centerHoleDepth > 0.4 ? Math.min(2.6, centerHoleDepth * 0.52) : 0;
        const seatedTipZ = cz - seatIn;
        const coneLen = clamp(Math.max(10, stockR * 0.55), 10, 18);
        return { seatedTipZ, coneLen };
      }
      // Extended-point live center: 60° point seats into center hole at faceZ while bearing nose starts at cz
      const seatIn = centerHoleDepth > 0.4 ? Math.min(2.4, centerHoleDepth * 0.5) : 0;
      const seatedTipZ = faceZ - seatIn;
      const coneLen = clamp(Math.max(10, cz - seatedTipZ), 10, 22);
      return { seatedTipZ, coneLen };
    };

    const fullCount = Math.floor(playPos);
    const frac = playPos - fullCount;
    const fxCount = this._effectiveFixtureCount(setup, fullCount);

    let engaged = (hasTimeline && (events.length > 0 || L.tailstock_initial_active))
      ? Boolean(L.tailstock_initial_active)
      : Boolean(L.tailstock_active);
    let state = engaged ? 'engaged' : 'retracted';
    let geom = computeSeatGeom(centerZ);
    let retractedTipZ = Math.max(retractedBaseZ, geom.seatedTipZ + 38);
    let tipZ = engaged ? geom.seatedTipZ : retractedTipZ;
    let awaitingManualConfirm = false;

    for (const { ev, segIdx } of resolvedEvents) {
      const evCenterZ = Number.isFinite(ev.center_z_mm) ? ev.center_z_mm : centerZ;
      const evRetractZ = Number.isFinite(ev.retracted_z_mm) ? ev.retracted_z_mm : retractedBaseZ;
      const evMode = ev.mode || mode || 'auto';
      const evCode = ev.controller_code || (evMode === 'manual' ? 'M00' : '');
      const evGeom = computeSeatGeom(evCenterZ);
      const evRetractTip = Math.max(evRetractZ, evGeom.seatedTipZ + 38);

      const isManualUnconfirmed = Boolean(
        this.autoPause &&
        this._getSegmentCheckpoint(setup, segIdx) &&
        !this._confirmedCheckpoints.has(`${this.setupIdx}:${segIdx}`)
      );

      if (fullCount === segIdx && playPos > segIdx && playPos < segIdx + 1) {
        centerZ = evCenterZ;
        retractedBaseZ = evRetractZ;
        geom = evGeom;
        retractedTipZ = evRetractTip;
        mode = evMode;
        controllerCode = evCode;

        if (ev.action === 'engage') {
          if (isManualUnconfirmed && fxCount < segIdx) {
            engaged = false;
            state = 'approaching';
            awaitingManualConfirm = true;
            tipZ = lerp(retractedTipZ, geom.seatedTipZ, 0.22);
          } else {
            const t = smoothstep(clamp(frac, 0, 1));
            tipZ = lerp(retractedTipZ, geom.seatedTipZ, t);
            engaged = t >= 0.96;
            state = engaged ? 'engaged' : 'approaching';
          }
        } else if (ev.action === 'retract') {
          if (isManualUnconfirmed && fxCount < segIdx) {
            engaged = true;
            state = 'retracting';
            awaitingManualConfirm = true;
            tipZ = geom.seatedTipZ;
          } else {
            const t = smoothstep(clamp(frac, 0, 1));
            tipZ = lerp(geom.seatedTipZ, retractedTipZ, t);
            engaged = t < 0.04;
            state = t >= 0.96 ? 'retracted' : 'retracting';
          }
        }
        break;
      }

      if (playPos >= segIdx + 1 || (fullCount === segIdx && playPos >= segIdx + 1 - 1e-6)) {
        centerZ = evCenterZ;
        retractedBaseZ = evRetractZ;
        geom = evGeom;
        retractedTipZ = evRetractTip;
        mode = evMode;
        controllerCode = evCode;
        if (ev.action === 'engage') {
          engaged = true;
          state = 'engaged';
          tipZ = geom.seatedTipZ;
        } else if (ev.action === 'retract') {
          engaged = false;
          state = 'retracted';
          tipZ = retractedTipZ;
        }
      } else {
        break;
      }
    }

    const activeIdx = segs.length > 0 ? clamp(fullCount < segs.length ? fullCount : segs.length - 1, 0, segs.length - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;
    const gripLen = Math.max(0, L.grip_len_mm || 0);
    const jawZ1 = L.jaw_face_z_mm != null ? L.jaw_face_z_mm : (L.z_min_mm + gripLen);

    // Check if the current playback frame has a tailstock collision
    let isColliding = false;
    if (activeSeg?.collision) {
      const setupColls = (this.simulation?.collisions || []).filter(
        (c) => c.setup_index === setup.setup_index
      );
      const matchesTsColl = setupColls.some((c) => {
        const msg = String(c.message || '').toLowerCase();
        const isTsMsg = msg.includes('tailstock') || msg.includes('live center');
        if (!isTsMsg) return false;
        if (typeof c.segment_index === 'number') {
          return Math.abs(c.segment_index - activeIdx) <= 1;
        }
        return true;
      });
      if (matchesTsColl || (engaged && activeSeg.to && activeSeg.to[2] >= centerZ - 0.1)) {
        isColliding = true;
      }
    }

    const spindleRunning = Boolean(
      state === 'engaged' &&
      !awaitingManualConfirm &&
      activeSeg &&
      activeSeg.kind !== 'pause' &&
      activeSeg.kind !== 'tailstock_engage' &&
      activeSeg.kind !== 'tailstock_retract'
    );

    const noseRad = clamp(stockR * 0.68, Math.max(geom.coneLen * Math.tan(Math.PI / 6) + 2.5, 10), 22);
    const quillRad = clamp(stockR * 0.82, Math.max(noseRad + 1.5, 13), 26);
    // Anchor the cast body behind the retracted quill so the quill visually telescopes out!
    const bodyFrontZ = retractedTipZ + geom.coneLen + 5.5 + 15.0 + 3.0 + 12.0;
    const bodyLen = clamp(Math.max(38, stockR * 1.9), 34, 64);

    return {
      state,
      engaged,
      tipZ,
      centerZ,
      seatedTipZ: geom.seatedTipZ,
      retractedTipZ,
      coneLen: geom.coneLen,
      noseRad,
      quillRad,
      bodyFrontZ,
      bodyLen,
      stockRad: stockR,
      mode,
      controllerCode,
      awaitingManualConfirm,
      isColliding,
      spindleRunning,
      spinAngle: this._tailstockSpinPhase || 0,
      supportedSpan: engaged
        ? { zStart: jawZ1, zEnd: Math.min(faceZ, geom.seatedTipZ + 2.5), lengthMm: Math.max(0, faceZ - jawZ1) }
        : null,
    };
  }

  /**
   * Draw realistic 2D Section Tailstock assembly:
   * 60° hardened live-center cone + tapered bearing nose + bearing collar + cylindrical quill + cast tailstock body.
   */
  _drawLatheTailstock2D(ctx, ts, toX, toY, originY, isDark) {
    if (!ts) return;
    const xTip = ts.tipZ;
    const coneLen = ts.coneLen;
    const rCone = coneLen * Math.tan(Math.PI / 6); // exact 60° cone
    const rNose = ts.noseRad;
    const rQuill = ts.quillRad;
    const xConeEnd = xTip + coneLen;
    const xCollarFront = xConeEnd + 5.5;
    const xCollarBack = xCollarFront + 15.0;
    const xQuillStart = xCollarBack + 3.0;
    const xBodyFront = Math.max(xQuillStart + 10.0, ts.bodyFrontZ);
    const xBodyBack = xBodyFront + ts.bodyLen;
    const rBoss = rQuill + 4.5;
    const rBarrel = rQuill + 6.5;

    const isColl = ts.isColliding;
    const pulse = 0.5 + 0.5 * Math.sin(this._pulsePhase * 2);
    const outlineCol = isColl
      ? (pulse > 0.5 ? '#ef4444' : '#fca5a5')
      : (ts.engaged ? (isDark ? '#e2e8f0' : '#0f172a') : (isDark ? '#94a3b8' : '#475569'));
    const accentCol = isColl
      ? '#ef4444'
      : ts.awaitingManualConfirm
        ? '#f59e0b'
        : ts.engaged
          ? '#10b981'
          : '#38bdf8';

    ctx.save();
    if (isColl) {
      ctx.shadowColor = 'rgba(239, 68, 68, 0.75)';
      ctx.shadowBlur = 10 + pulse * 8;
    }

    // Helper for vertical metallic gradient centered on originY
    const steelGrad = (r, cEdge, cHi, cMid) => {
      const g = ctx.createLinearGradient(0, toY(r), 0, toY(-r));
      g.addColorStop(0, cEdge);
      g.addColorStop(0.28, cHi);
      g.addColorStop(0.55, cMid);
      g.addColorStop(1, cEdge);
      return g;
    };

    // 1. Cast-iron Tailstock Body Housing (drawn first behind quill)
    const bodyGrad = steelGrad(
      rBarrel,
      isColl ? '#7f1d1d' : (isDark ? '#1e293b' : '#475569'),
      isColl ? '#b91c1c' : (isDark ? '#475569' : '#64748b'),
      isColl ? '#991b1b' : (isDark ? '#334155' : '#475569')
    );
    ctx.fillStyle = bodyGrad;
    ctx.strokeStyle = isColl ? outlineCol : (isDark ? '#64748b' : '#334155');
    ctx.lineWidth = isColl ? 2.2 : 1.4;

    // Front boss collar
    const bossX0 = toX(xBodyFront);
    const bossX1 = toX(xBodyFront + 7);
    ctx.fillRect(bossX0, toY(rBoss), bossX1 - bossX0, toY(-rBoss) - toY(rBoss));
    ctx.strokeRect(bossX0, toY(rBoss), bossX1 - bossX0, toY(-rBoss) - toY(rBoss));

    // Main barrel body + lower cast saddle down toward bedways
    const bX0 = bossX1;
    const bX1 = toX(xBodyBack);
    const saddleBotR = -(Math.max(ts.stockRad * 1.5, rBarrel + 12));
    ctx.beginPath();
    ctx.moveTo(bX0, toY(rBarrel));
    ctx.lineTo(bX1, toY(rBarrel));
    ctx.lineTo(bX1, toY(saddleBotR));
    ctx.lineTo(bX0, toY(saddleBotR));
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Quill lock lever on top of body
    const lockX = toX(xBodyFront + 15);
    const lockY = toY(rBarrel);
    ctx.fillStyle = accentCol;
    ctx.fillRect(lockX - 3, lockY - 10, 6, 10);
    ctx.fillRect(lockX - 2, lockY - 12, 14, 4);

    // 2. Cylindrical Tailstock Quill (telescoping ground chrome barrel)
    const qX0 = toX(xQuillStart);
    const qX1 = toX(xBodyFront);
    ctx.fillStyle = steelGrad(
      rQuill,
      isColl ? '#991b1b' : (isDark ? '#475569' : '#64748b'),
      isColl ? '#f87171' : (isDark ? '#e2e8f0' : '#f1f5f9'),
      isColl ? '#dc2626' : (isDark ? '#94a3b8' : '#cbd5e1')
    );
    ctx.strokeStyle = outlineCol;
    ctx.lineWidth = isColl ? 2.2 : 1.4;
    ctx.fillRect(qX0, toY(rQuill), Math.max(1, qX1 - qX0), toY(-rQuill) - toY(rQuill));
    ctx.strokeRect(qX0, toY(rQuill), Math.max(1, qX1 - qX0), toY(-rQuill) - toY(rQuill));

    // 10mm quill graduation marks so sliding motion reads crisply
    ctx.save();
    ctx.strokeStyle = isDark ? 'rgba(15, 23, 42, 0.55)' : 'rgba(15, 23, 42, 0.45)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (let gz = xQuillStart + 8; gz < xBodyFront - 3; gz += 10) {
      const gx = toX(gz);
      ctx.moveTo(gx, toY(rQuill * 0.72));
      ctx.lineTo(gx, toY(-rQuill * 0.72));
    }
    ctx.stroke();
    ctx.restore();

    // 3. Bearing Collar & Tapered Nose Seal
    ctx.fillStyle = steelGrad(
      rNose,
      isColl ? '#991b1b' : (isDark ? '#334155' : '#475569'),
      isColl ? '#fca5a5' : (isDark ? '#cbd5e1' : '#e2e8f0'),
      isColl ? '#ef4444' : (isDark ? '#64748b' : '#94a3b8')
    );
    ctx.strokeStyle = outlineCol;
    ctx.lineWidth = isColl ? 2.3 : 1.5;
    ctx.beginPath();
    ctx.moveTo(toX(xConeEnd), toY(rCone));
    ctx.lineTo(toX(xCollarFront), toY(rNose));
    ctx.lineTo(toX(xCollarBack), toY(rNose));
    ctx.lineTo(toX(xQuillStart), toY(rQuill));
    ctx.lineTo(toX(xQuillStart), toY(-rQuill));
    ctx.lineTo(toX(xCollarBack), toY(-rNose));
    ctx.lineTo(toX(xCollarFront), toY(-rNose));
    ctx.lineTo(toX(xConeEnd), toY(-rCone));
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Accent bearing seal band on collar
    const bandX0 = toX(xCollarFront + 1.8);
    const bandX1 = toX(xCollarFront + 4.4);
    ctx.fillStyle = accentCol;
    ctx.fillRect(bandX0, toY(rNose), Math.max(2, bandX1 - bandX0), toY(-rNose) - toY(rNose));

    // 4. 60° Hardened Live-Center Cone (tip at xTip seated in center hole!)
    ctx.fillStyle = steelGrad(
      Math.max(rCone, 4),
      isColl ? '#b91c1c' : (isDark ? '#64748b' : '#64748b'),
      isColl ? '#fecaca' : '#f8fafc',
      isColl ? '#ef4444' : (isDark ? '#cbd5e1' : '#e2e8f0')
    );
    ctx.strokeStyle = isColl ? '#ef4444' : (ts.engaged ? accentCol : outlineCol);
    ctx.lineWidth = isColl ? 2.5 : 1.6;
    ctx.beginPath();
    ctx.moveTo(toX(xTip), originY);
    ctx.lineTo(toX(xConeEnd), toY(rCone));
    ctx.lineTo(toX(xConeEnd), toY(-rCone));
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Visual live-center rotation cue when engaged & spindle running (moving phase stripes on cone)
    if (ts.engaged && ts.spindleRunning) {
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(toX(xTip), originY);
      ctx.lineTo(toX(xConeEnd), toY(rCone));
      ctx.lineTo(toX(xConeEnd), toY(-rCone));
      ctx.closePath();
      ctx.clip();

      const phase = ((ts.spinAngle || 0) / (Math.PI * 2)) % 1;
      ctx.strokeStyle = isColl ? 'rgba(255,255,255,0.75)' : 'rgba(56, 189, 248, 0.75)';
      ctx.lineWidth = 1.25;
      for (let k = -1; k <= 2; k++) {
        const u = ((k + phase) / 2) * 2 - 1; // -1..+1 across cone radius
        const yOff = Math.sin(u * Math.PI * 0.5) * rCone;
        ctx.beginPath();
        ctx.moveTo(toX(xTip + coneLen * 0.25), toY(yOff * 0.28));
        ctx.lineTo(toX(xConeEnd), toY(yOff));
        ctx.stroke();
      }
      ctx.restore();
    }

    // 5. Crisp 2D Label above live center / quill
    ctx.shadowBlur = 0;
    const tagText = isColl
      ? 'TAILSTOCK COLLISION'
      : ts.awaitingManualConfirm
        ? 'TAILSTOCK · MANUAL M00'
        : ts.state === 'approaching'
          ? 'LIVE CENTER · APPROACHING'
          : ts.state === 'retracting'
            ? 'LIVE CENTER · RETRACTING'
            : ts.engaged
              ? `LIVE CENTER · ENGAGED${ts.controllerCode ? ` (${ts.controllerCode})` : ''}`
              : 'LIVE CENTER · RETRACTED';
    ctx.fillStyle = accentCol;
    ctx.font = '600 10px monospace';
    ctx.fillText(tagText, toX(xConeEnd) - 4, toY(rBarrel) - 16);

    ctx.restore();
  }

  _renderLathe(ctx, W, H, setup, isDark) {
    const L = setup.lathe;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const fxCount = this._effectiveFixtureCount(setup, fullCount);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    let toolPos = [L.stock_dia_mm * 0.5 + 15, 0, L.z_max_mm + 10];
    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = evalLatheSegmentPoint(activeSeg, t);
    }

    const { od, id } = this._getLatheProfileAt(setup, fullCount, this.playPos);
    const ts = this._getLatheTailstockState(setup, this.playPos, od, id);
    this._latheTailstockSpinActive = Boolean(ts && ts.state === 'engaged' && ts.spindleRunning);

    this._updateHud(setup, activeSeg, toolPos, total, null, ts);

    const gripLen = Math.max(0, L.grip_len_mm || 0);
    const jawZ1 = L.jaw_face_z_mm != null ? L.jaw_face_z_mm : (L.z_min_mm + gripLen);
    const jawZ0 = jawZ1 - gripLen;
    const stockR = L.stock_dia_mm * 0.5;
    const isHex = L.stock_form === 'hex_bar' && Number.isFinite(L.stock_across_flats_mm) && L.stock_across_flats_mm > 0;
    const hexFlatR = isHex ? L.stock_across_flats_mm * 0.5 : stockR;
    const zBinsPre = L.z_bins || [];
    const initOdArr = Array.isArray(L.initial_od_r) ? L.initial_od_r : null;
    const initIdArr = Array.isArray(L.initial_id_r) ? L.initial_id_r : null;
    const wpSource = L.workpiece_source || null;
    const hasCarriedBlank =
      this.setupIdx > 0 &&
      wpSource !== 'stock' &&
      Boolean(initOdArr) &&
      initOdArr.some((r) => r < stockR - 0.1) &&
      initOdArr.some((r) => r > 0.05);
    let jawBlankR = 0;
    if (initOdArr && zBinsPre.length === initOdArr.length) {
      const inset = jawZ1 - jawZ0 > 1.2 ? 0.35 : 0;
      for (let i = 0; i < zBinsPre.length; i++) {
        if (zBinsPre[i] >= jawZ0 + inset && zBinsPre[i] <= jawZ1 - inset && initOdArr[i] > jawBlankR) {
          jawBlankR = initOdArr[i];
        }
      }
    }
    const baseSeatR = jawBlankR > 0.05 ? jawBlankR : stockR;
    const jawSeatR = isHex ? Math.min(baseSeatR, hexFlatR) : baseSeatR;
    const jawOuterR = Math.max(stockR, jawSeatR) + Math.max(16, stockR * 0.65);

    const zLeft = Math.min(jawZ0 - 8, L.z_min_mm - 8);
    // Keep camera framing anchored to static setup bounds so facing/part-off/tailstock never shift the part!
    const staticTsBodyFrontZ = (L.z_max_mm || 0) + 46 + clamp(Math.max(10, stockR * 0.55), 10, 18) + 35.5;
    const zRight = ts
      ? Math.max(L.z_max_mm + 24, staticTsBodyFrontZ + ts.bodyLen * 0.72)
      : Math.max(L.z_max_mm + 18, 20);
    const maxR = Math.max(jawOuterR + 10, ts ? ts.quillRad + 22 : 36, 36);

    const spanZ = Math.max(20, zRight - zLeft);
    const spanR = maxR * 2.15;
    const baseScale = Math.min((W - 90) / spanZ, (H - 120) / spanR);
    const scale = baseScale * this.latheZoom;

    const midZ = (zLeft + zRight) * 0.5;
    const originX = W * 0.52 + this.lathePanX - midZ * scale;
    const originY = H * 0.52 + this.lathePanY;

    const toX = (z) => originX + z * scale;
    const toY = (r) => originY - r * scale;

    // 1. Centerline & Z0 datum
    const showDatumLabels = this._effectiveShowDatums();
    const hasLatheRef = Boolean(showDatumLabels && setup?.referencing?.axes?.length);
    ctx.save();
    ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.35)' : 'rgba(71, 85, 105, 0.35)';
    ctx.setLineDash([8, 4, 2, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(20, originY);
    ctx.lineTo(W - 20, originY);
    ctx.stroke();
    ctx.setLineDash([]);

    if (showDatumLabels && !hasLatheRef) {
      ctx.strokeStyle = isDark ? 'rgba(56, 189, 248, 0.38)' : 'rgba(2, 132, 199, 0.38)';
      ctx.beginPath();
      ctx.moveTo(toX(0), 50);
      ctx.lineTo(toX(0), H - 30);
      ctx.stroke();
      ctx.fillStyle = isDark ? '#7dd3fc' : '#0369a1';
      ctx.font = '600 11px monospace';
      const z0Label = L.z_zero_mode === 'jaw_stop'
        ? 'Z0 (JAW STOP)'
        : L.z_zero_mode === 'back_face'
          ? 'Z0 (BACK FACE)'
          : L.z_zero_mode === 'chuck_face'
            ? 'Z0 (CHUCK FACE)'
            : 'Z0';
      ctx.fillText(z0Label, toX(0) + 4, 62);
    }
    ctx.restore();

    // 2. Raw bar stock ghost (or carried-over Op 2+ blank ghost, drawn behind machined solid & chuck jaws)
    if (this.showStockGhost) {
      ctx.save();
      ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.42)' : 'rgba(71, 85, 105, 0.42)';
      ctx.fillStyle = isDark ? 'rgba(148, 163, 184, 0.05)' : 'rgba(71, 85, 105, 0.05)';
      ctx.setLineDash([5, 4]);
      ctx.lineWidth = 1.2;
      if (hasCarriedBlank && initOdArr && zBinsPre.length > 1) {
        let maxCarriedOd = 0;
        const drawGhostHalf = (sign) => {
          let runStart = -1;
          const flushGhost = (a, b) => {
            if (b < a) return;
            ctx.beginPath();
            ctx.moveTo(toX(zBinsPre[a]), toY(sign * initOdArr[a]));
            for (let i = a + 1; i <= b; i++) {
              ctx.lineTo(toX(zBinsPre[i]), toY(sign * initOdArr[i]));
            }
            const idB = initIdArr ? initIdArr[b] : 0;
            ctx.lineTo(toX(zBinsPre[b]), toY(sign * idB));
            for (let i = b - 1; i >= a; i--) {
              const idI = initIdArr ? initIdArr[i] : 0;
              ctx.lineTo(toX(zBinsPre[i]), toY(sign * idI));
            }
            ctx.closePath();
            ctx.fill();
            ctx.stroke();
          };
          for (let i = 0; i < zBinsPre.length; i++) {
            const rOd = initOdArr[i];
            const rId = initIdArr ? initIdArr[i] : 0;
            if (rOd > maxCarriedOd) maxCarriedOd = rOd;
            const solid = rOd - rId > 0.04;
            if (solid && runStart === -1) runStart = i;
            if (!solid && runStart !== -1) {
              flushGhost(runStart, i - 1);
              runStart = -1;
            }
          }
          if (runStart !== -1) flushGhost(runStart, zBinsPre.length - 1);
        };
        drawGhostHalf(1);
        drawGhostHalf(-1);
        ctx.setLineDash([]);
        ctx.fillStyle = isDark ? '#94a3b8' : '#475569';
        ctx.font = '10.5px monospace';
        const sy = toY(Math.max(maxCarriedOd, jawSeatR));
        const carriedKind = wpSource === 'remaining_stock' ? 'Remaining Stock' : 'Parted Blank';
        ctx.fillText(`Op ${setup.setup_index} ${carriedKind} Ø${(maxCarriedOd * 2).toFixed(1)}mm`, toX(jawZ1) + 6, sy - 6);
      } else {
        const sx = toX(L.z_min_mm);
        const sw = toX(L.z_max_mm) - sx;
        const sy = toY(stockR);
        const sh = toY(-stockR) - sy;
        ctx.fillRect(sx, sy, sw, sh);
        ctx.strokeRect(sx, sy, sw, sh);
        ctx.setLineDash([]);
        ctx.fillStyle = isDark ? '#94a3b8' : '#475569';
        ctx.font = '10.5px monospace';
        // Position cleanly to the right of the jaw face so it never overlaps CHUCK JAWS
        const baseRawLabel = isHex
          ? `HEX ${L.stock_across_flats_mm.toFixed(1)}mm AF (Ø${L.stock_dia_mm.toFixed(1)} AC)`
          : `Raw Ø${L.stock_dia_mm.toFixed(1)}mm`;
        const rawLabel = wpSource === 'remaining_stock'
          ? `Op ${setup.setup_index} Remaining Stock Ø${L.stock_dia_mm.toFixed(1)}mm`
          : wpSource === 'stock'
            ? `Op ${setup.setup_index} ${baseRawLabel}`
            : baseRawLabel;
        ctx.fillText(rawLabel, toX(jawZ1) + 6, sy - 6);
      }
      ctx.restore();
    }

    // 3. Crisp machined turned steel cross-section (extends cleanly inside the chuck jaws!)
    const activeThreads = this._getActiveLatheThreads(setup, fullCount, this.playPos);
    const zBins = L.z_bins;
    if (zBins && zBins.length > 1) {
      const build2DRunWithThreads = (a, b) => {
        const zLoRun = zBins[a];
        const zHiRun = zBins[b];
        const zList = [];
        for (let i = a; i <= b; i++) zList.push(zBins[i]);
        for (const th of activeThreads) {
          const tLo = Math.max(zLoRun, Math.min(th.z_start_mm, th.z_end_mm));
          const tHi = Math.min(zHiRun, Math.max(th.z_start_mm, th.z_end_mm));
          const pitch = Math.max(0.2, th.pitch_mm || 1.5);
          if (tHi <= tLo + 0.1) continue;
          const nP = Math.ceil((tHi - tLo) / pitch);
          if (nP > 120) continue;
          zList.push(tLo, tHi);
          for (let p = 0; p < nP; p++) {
            const zb = tLo + p * pitch;
            for (const f of [0.125, 0.5, 0.875]) {
              const zt = zb + f * pitch;
              if (zt > tLo + 0.01 && zt < tHi - 0.01) zList.push(zt);
            }
          }
        }
        zList.sort((x, y) => x - y);
        const span = zBins[zBins.length - 1] - zBins[0] || 1;
        const pts = [];
        for (const z of zList) {
          if (pts.length > 0 && z - pts[pts.length - 1].z < 0.02) continue;
          const idxF = clamp(((z - zBins[0]) / span) * (zBins.length - 1), 0, zBins.length - 1);
          const i0 = Math.min(zBins.length - 2, Math.floor(idxF));
          const t = idxF - i0;
          let rOd = lerp(od[i0], od[i0 + 1], t);
          let rId = lerp(id[i0], id[i0 + 1], t);
          for (const th of activeThreads) {
            const tLo = Math.min(th.z_start_mm, th.z_end_mm);
            const tHi = Math.max(th.z_start_mm, th.z_end_mm);
            if (z < tLo - 1e-4 || z > tHi + 1e-4) continue;
            const pitch = Math.max(0.2, th.pitch_mm || 1.5);
            if ((tHi - tLo) / pitch > 120) continue;
            const g = evalLatheThreadGrooveFactor(th, z);
            const majorR = (th.major_dia_mm || 20) * 0.5;
            const minorR = (th.minor_dia_mm || (majorR * 2 - 1.5)) * 0.5;
            if (th.side === 'id') {
              if (rId > 0.05 && rId <= majorR + 0.1) {
                const crestR = Math.max(rId, minorR);
                rId = Math.min(rOd - 0.05, Math.max(rId, crestR + g * Math.max(0, majorR - crestR)));
              }
            } else if (rOd > minorR + 0.03) {
              const crestR = Math.min(rOd, majorR);
              rOd = Math.max(rId + 0.05, Math.min(rOd, crestR - g * Math.max(0, crestR - minorR)));
            }
          }
          pts.push({ z, rOd, rId });
        }
        return pts;
      };

      const drawHalf = (sign) => {
        ctx.save();
        const grad = ctx.createLinearGradient(0, toY(sign * stockR), 0, originY);
        if (isDark) {
          grad.addColorStop(0, '#475569');
          grad.addColorStop(0.28, '#cbd5e1');
          grad.addColorStop(0.62, '#7b93ab');
          grad.addColorStop(1, '#334155');
        } else {
          grad.addColorStop(0, '#64748b');
          grad.addColorStop(0.28, '#e2e8f0');
          grad.addColorStop(0.65, '#94a3b8');
          grad.addColorStop(1, '#475569');
        }
        ctx.fillStyle = grad;
        ctx.strokeStyle = isDark ? '#f1f5f9' : '#0f172a';
        ctx.lineWidth = 1.6;
        ctx.lineJoin = 'round';

        const isSharpStep = (arr, i0, i1, runA, runB) => {
          const dz = Math.abs(zBins[i1] - zBins[i0]);
          if (dz < 1e-6) return false;
          const dr = Math.abs(arr[i1] - arr[i0]);
          if (dr <= dz * 2.5) return false;
          const leftFlat = i0 <= runA || Math.abs(arr[i0] - arr[i0 - 1]) < dz * 0.45;
          const rightFlat = i1 >= runB || Math.abs(arr[i1 + 1] - arr[i1]) < dz * 0.45;
          return leftFlat || rightFlat;
        };

        let runStart = -1;
        const flushRun = (a, b) => {
          if (b < a) return;
          if (activeThreads.length > 0) {
            const pts = build2DRunWithThreads(a, b);
            if (pts.length < 2) return;
            ctx.beginPath();
            ctx.moveTo(toX(pts[0].z), toY(sign * pts[0].rOd));
            for (let i = 1; i < pts.length; i++) {
              ctx.lineTo(toX(pts[i].z), toY(sign * pts[i].rOd));
            }
            for (let i = pts.length - 1; i >= 0; i--) {
              ctx.lineTo(toX(pts[i].z), toY(sign * pts[i].rId));
            }
            ctx.closePath();
            ctx.fill();
            ctx.stroke();
            return;
          }
          ctx.beginPath();
          ctx.moveTo(toX(zBins[a]), toY(sign * od[a]));
          for (let i = a + 1; i <= b; i++) {
            if (isSharpStep(od, i - 1, i, a, b)) {
              const zMid = 0.5 * (zBins[i - 1] + zBins[i]);
              ctx.lineTo(toX(zMid), toY(sign * od[i - 1]));
              ctx.lineTo(toX(zMid), toY(sign * od[i]));
            }
            ctx.lineTo(toX(zBins[i]), toY(sign * od[i]));
          }
          ctx.lineTo(toX(zBins[b]), toY(sign * id[b]));
          for (let i = b - 1; i >= a; i--) {
            if (isSharpStep(id, i, i + 1, a, b)) {
              const zMid = 0.5 * (zBins[i] + zBins[i + 1]);
              ctx.lineTo(toX(zMid), toY(sign * id[i + 1]));
              ctx.lineTo(toX(zMid), toY(sign * id[i]));
            }
            ctx.lineTo(toX(zBins[i]), toY(sign * id[i]));
          }
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
        };

        for (let i = 0; i < zBins.length; i++) {
          const solid = od[i] - id[i] > 0.04;
          if (solid && runStart === -1) runStart = i;
          if (!solid && runStart !== -1) {
            flushRun(runStart, i - 1);
            runStart = -1;
          }
        }
        if (runStart !== -1) flushRun(runStart, zBins.length - 1);
        ctx.restore();
      };
      drawHalf(1);
      drawHalf(-1);

      // 3b. Engineering thread drafting callouts (dashed root/major lines + spec badge)
      for (const th of activeThreads) {
        const zLo = Math.min(th.z_start_mm, th.z_end_mm);
        const zHi = Math.max(th.z_start_mm, th.z_end_mm);
        if (zHi <= zLo + 0.2) continue;
        const majorR = (th.major_dia_mm || 20) * 0.5;
        const minorR = (th.minor_dia_mm || (majorR * 2 - 1.5)) * 0.5;
        const refR0 = th.side === 'id' ? majorR : minorR;
        const refR1 = Math.max(0.2, refR0 + (th.taper_mm || 0));
        const x1 = toX(zLo);
        const x2 = toX(zHi);

        ctx.save();
        ctx.strokeStyle = isDark ? 'rgba(56, 189, 248, 0.72)' : 'rgba(2, 132, 199, 0.78)';
        ctx.lineWidth = 1.1;
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.moveTo(x1, toY(refR0));
        ctx.lineTo(x2, toY(refR1));
        ctx.moveTo(x1, toY(-refR0));
        ctx.lineTo(x2, toY(-refR1));
        ctx.stroke();
        ctx.setLineDash([]);

        const hasLhInSpec = /lh/i.test(th.spec || '');
        const lhSuffix = (th.hand === 'left' && !hasLhInSpec) ? ' LH' : '';
        const label = `${th.spec}${lhSuffix}${th.class ? `-${th.class}` : ''} (${(th.side || 'od').toUpperCase()})`;
        ctx.font = '600 10.5px monospace';
        const tw = ctx.measureText(label).width;
        const mx = (x1 + x2) * 0.5;
        const labelY = th.side === 'id' ? toY(0) - 4 : toY(Math.max(majorR, majorR + (th.taper_mm || 0))) - 10;
        ctx.fillStyle = isDark ? 'rgba(15, 23, 42, 0.84)' : 'rgba(255, 255, 255, 0.90)';
        ctx.strokeStyle = isDark ? 'rgba(56, 189, 248, 0.65)' : 'rgba(2, 132, 199, 0.65)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.roundRect(mx - tw * 0.5 - 5, labelY - 11, tw + 10, 15, 3);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = isDark ? '#38bdf8' : '#0369a1';
        ctx.textAlign = 'center';
        ctx.fillText(label, mx, labelY);
        ctx.restore();
      }

      // 3c. Knurl grip band drafting crosshatch + callout badge
      const activeKnurls = this._getActiveLatheKnurls(setup, fullCount, this.playPos);
      for (const kn of activeKnurls) {
        const zLo = Math.min(kn.z_start_mm, kn.z_end_mm);
        const zHi = Math.max(kn.z_start_mm, kn.z_end_mm);
        if (zHi <= zLo + 0.2) continue;
        const knR = (kn.dia_mm || L.stock_dia_mm || 30) * 0.5;
        const bandH = Math.max(4, Math.min(10, (kn.depth_mm || 0.35) * scale * 2.5));
        const x1 = toX(zLo);
        const x2 = toX(zHi);
        const w = Math.max(2, x2 - x1);
        const pat = kn.pattern || 'diamond';
        ctx.save();
        ctx.strokeStyle = isDark ? 'rgba(226, 232, 240, 0.62)' : 'rgba(30, 41, 59, 0.58)';
        ctx.lineWidth = 1;
        for (const sign of [1, -1]) {
          const yOuter = toY(sign * knR);
          const yTop = sign > 0 ? yOuter : yOuter - bandH;
          ctx.save();
          ctx.beginPath();
          ctx.rect(x1, yTop, w, bandH);
          ctx.clip();
          const step = Math.max(4, Math.min(8, (kn.pitch_mm || 0.8) * scale * 1.4));
          ctx.beginPath();
          if (pat === 'straight') {
            for (let hx = x1; hx <= x2; hx += step) {
              ctx.moveTo(hx, yTop);
              ctx.lineTo(hx, yTop + bandH);
            }
          } else {
            for (let hx = x1 - bandH; hx <= x2 + bandH; hx += step) {
              ctx.moveTo(hx, yTop);
              ctx.lineTo(hx + bandH, yTop + bandH);
              if (pat === 'diamond') {
                ctx.moveTo(hx + bandH, yTop);
                ctx.lineTo(hx, yTop + bandH);
              }
            }
          }
          ctx.stroke();
          ctx.restore();
        }
        const kLbl = `KNURL ${pat.toUpperCase()} P${Number(kn.pitch_mm || 0.8).toFixed(1)}`;
        ctx.font = '600 10px monospace';
        const kw = ctx.measureText(kLbl).width;
        const kmx = (x1 + x2) * 0.5;
        const kLabelY = toY(knR) - 10;
        ctx.fillStyle = isDark ? 'rgba(15, 23, 42, 0.84)' : 'rgba(255, 255, 255, 0.90)';
        ctx.strokeStyle = isDark ? 'rgba(148, 163, 184, 0.65)' : 'rgba(71, 85, 105, 0.65)';
        ctx.beginPath();
        ctx.roundRect(kmx - kw * 0.5 - 5, kLabelY - 11, kw + 10, 15, 3);
        ctx.fill();
        ctx.stroke();
        ctx.fillStyle = isDark ? '#e2e8f0' : '#1e293b';
        ctx.textAlign = 'center';
        ctx.fillText(kLbl, kmx, kLabelY);
        ctx.restore();
      }

      // Subtle dashed Across-Flats (AF/2) reference line across untouched hex bar regions
      if (isHex) {
        ctx.save();
        ctx.strokeStyle = isDark ? 'rgba(251, 191, 36, 0.72)' : 'rgba(180, 83, 9, 0.72)';
        ctx.setLineDash([5, 4]);
        ctx.lineWidth = 1.25;
        let hexRunStart = -1;
        const drawHexFlatRun = (a, b) => {
          if (b <= a) return;
          const x0 = toX(zBins[a]);
          const x1 = toX(zBins[b]);
          for (const sign of [1, -1]) {
            const yAf = toY(sign * hexFlatR);
            ctx.beginPath();
            ctx.moveTo(x0, yAf);
            ctx.lineTo(x1, yAf);
            ctx.stroke();
          }
        };
        for (let i = 0; i < zBins.length; i++) {
          const isHexZone = od[i] > hexFlatR + 0.05 && od[i] - id[i] > 0.04;
          if (isHexZone && hexRunStart === -1) hexRunStart = i;
          if (!isHexZone && hexRunStart !== -1) {
            drawHexFlatRun(hexRunStart, i - 1);
            hexRunStart = -1;
          }
        }
        if (hexRunStart !== -1) drawHexFlatRun(hexRunStart, zBins.length - 1);
        ctx.setLineDash([]);
        ctx.restore();
      }
    }

    // 4. Chuck jaws gripping the solid bar OD (seated at AF/2 hex flats for hex_bar)
    if (this.showFixtures && gripLen > 0) {
      const drawJaw = (sign) => {
        const x1 = toX(jawZ0);
        const x2 = toX(jawZ1);
        const yInner = toY(sign * jawSeatR);
        const yOuter = toY(sign * jawOuterR);
        const topY = Math.min(yInner, yOuter);
        const h = Math.abs(yOuter - yInner);
        const w = Math.max(2, x2 - x1);

        ctx.save();
        ctx.fillStyle = isDark ? 'rgba(251, 146, 60, 0.24)' : 'rgba(234, 88, 12, 0.20)';
        ctx.strokeStyle = '#fb923c';
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        ctx.rect(x1, topY, w, h);
        ctx.fill();
        ctx.stroke();

        // Subtle stepped jaw face & diagonal section hatching
        ctx.save();
        ctx.beginPath();
        ctx.rect(x1, topY, w, h);
        ctx.clip();
        ctx.strokeStyle = isDark ? 'rgba(251, 146, 60, 0.22)' : 'rgba(234, 88, 12, 0.22)';
        ctx.lineWidth = 1;
        const hatchStep = 7;
        ctx.beginPath();
        for (let hx = x1 - h; hx < x2 + h; hx += hatchStep) {
          ctx.moveTo(hx, topY);
          ctx.lineTo(hx + h, topY + h);
        }
        ctx.stroke();
        ctx.restore();

        // Clamping serration teeth along the bar OD contact line (y = ±stockR)
        const toothStep = Math.max(4, Math.min(7, w / 5));
        const toothDir = sign > 0 ? -1 : 1; // points into jaw body away from bar center
        ctx.strokeStyle = '#fb923c';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(x1, yInner);
        ctx.lineTo(x2, yInner);
        ctx.stroke();

        ctx.lineWidth = 1.1;
        ctx.beginPath();
        for (let tx = x1 + toothStep * 0.5; tx < x2 - 2; tx += toothStep) {
          ctx.moveTo(tx, yInner);
          ctx.lineTo(tx + toothStep * 0.45, yInner + toothDir * 3.5);
          ctx.lineTo(tx + toothStep * 0.9, yInner);
        }
        ctx.stroke();
        ctx.restore();
      };
      drawJaw(1);
      drawJaw(-1);

      ctx.save();
      ctx.fillStyle = '#fb923c';
      ctx.font = '600 10.5px monospace';
      ctx.fillText('CHUCK JAWS', toX(jawZ0) + 2, toY(jawOuterR) - 5);

      // Clean grip length & chuck stick-out dimension callouts beneath lower jaw
      const dimY = toY(-jawOuterR) + 16;
      const stickOutMm = (this.setupIdx > 0 && wpSource !== 'stock') || !Number.isFinite(L.stick_out_mm)
        ? Math.max(0, (L.z_max_mm || 0) - jawZ1)
        : L.stick_out_mm;
      const drawDimSpan = (xA, xB, y, label, col) => {
        if (xB - xA < 14) return;
        ctx.strokeStyle = col;
        ctx.fillStyle = col;
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.moveTo(xA, y - 4); ctx.lineTo(xA, y + 4);
        ctx.moveTo(xB, y - 4); ctx.lineTo(xB, y + 4);
        ctx.moveTo(xA, y); ctx.lineTo(xB, y);
        ctx.stroke();
        ctx.font = '600 9.5px monospace';
        ctx.textAlign = 'center';
        ctx.fillText(label, (xA + xB) * 0.5, y + 12);
      };
      drawDimSpan(toX(jawZ0), toX(jawZ1), dimY, `Grip ${gripLen.toFixed(1)}mm`, '#fb923c');
      if (stickOutMm > 1) {
        drawDimSpan(
          toX(jawZ1),
          toX(L.z_max_mm),
          dimY,
          `Stick-out ${stickOutMm.toFixed(1)}mm`,
          isDark ? '#94a3b8' : '#475569'
        );
      }
      ctx.textAlign = 'left';
      ctx.restore();
    }

    // 4b. Subtle Supported-Span Indicator while Tailstock is Engaged
    if (this.showFixtures && ts && ts.state === 'engaged' && ts.supportedSpan && ts.supportedSpan.lengthMm > 2) {
      const spA = toX(ts.supportedSpan.zStart);
      const spB = toX(ts.supportedSpan.zEnd);
      const spY = toY(stockR) - 22;
      if (spB - spA > 24) {
        ctx.save();
        const spCol = ts.isColliding ? '#ef4444' : '#10b981';
        ctx.strokeStyle = spCol;
        ctx.fillStyle = spCol;
        ctx.lineWidth = 1.1;
        ctx.setLineDash([4, 3]);
        ctx.beginPath();
        ctx.moveTo(spA, spY);
        ctx.lineTo(spB, spY);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.beginPath();
        ctx.moveTo(spA, spY - 4); ctx.lineTo(spA, spY + 4);
        ctx.moveTo(spB, spY - 4); ctx.lineTo(spB, spY + 4);
        ctx.stroke();
        ctx.font = '600 9.5px monospace';
        ctx.textAlign = 'center';
        ctx.fillText(`Supported Span ${ts.supportedSpan.lengthMm.toFixed(1)}mm`, (spA + spB) * 0.5, spY - 5);
        ctx.textAlign = 'left';
        ctx.restore();
      }
    }

    // 4c. Dynamic Step-by-Step Animated Tailstock Assembly (60° live center + nose + quill + body)
    if (this.showFixtures && ts) {
      this._drawLatheTailstock2D(ctx, ts, toX, toY, originY, isDark);
    }

    // 5. Toolpaths (toggleable via Toolpaths & Rapids buttons; scoped to Op | Step | Setup; dual Plan + G-Code in Compare mode)
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    const latheRefFocusDim = Boolean(this._focusedRefAxis && hasLatheRef);
    const isCompare = this.simSource === 'compare' && Boolean(this.gcodeSimulation);
    const showAnyPaths = this.showToolpaths || this.showRapids;
    const hasColls = (this.simulation?.collisions?.length || 0) > 0;
    if (showAnyPaths || hasColls) {
      const opGroups = showAnyPaths ? this._getSegmentOpGroups(segs) : null;
      const vis = showAnyPaths ? this._getVisibleToolpathRange(segs, opGroups) : null;
      ctx.save();
      if (isCompare && showAnyPaths) {
        const planSetup = this._getPlanSetupForActive();
        const planSegs = planSetup?.segments || [];
        const planDrawLimit =
          fullCount >= total
            ? planSegs.length
            : Math.min(planSegs.length, Math.ceil((this.playPos / Math.max(1, total)) * planSegs.length));
        const planScope = this._resolveComparePlanRange(planSegs, vis, fullCount, total);
        const planStart = planScope?.vis ? planScope.vis.startIdx : 0;
        const planEnd = planScope?.vis
          ? (planScope.vis.focused ? planScope.vis.endIdx : Math.min(planScope.vis.endIdx, planDrawLimit))
          : planDrawLimit;
        for (let i = planStart; i < planEnd; i++) {
          const s = planSegs[i];
          if (!this._shouldDrawSegment(s, { isPlanCompare: true })) continue;
          if (planScope?.vis && !this._matchesVisRange(i, s, planScope.opGroups, planScope.vis)) continue;
          ctx.globalAlpha = latheRefFocusDim ? 0.14 : (s.kind === 'rapid' ? 0.22 : 0.42);
          ctx.beginPath();
          if (s.kind === 'rapid') {
            ctx.strokeStyle = isDark ? 'rgba(245, 158, 11, 0.7)' : 'rgba(217, 119, 6, 0.7)';
            ctx.lineWidth = 1.1;
            ctx.setLineDash([4, 4]);
          } else {
            ctx.strokeStyle = isDark ? '#86efac' : '#16a34a';
            ctx.lineWidth = 3.4;
            ctx.setLineDash([]);
          }
          strokeLatheSegment(ctx, (z, r) => [toX(z), toY(r)], s, 1);
          ctx.stroke();
        }
      }
      const loopStart = showAnyPaths && vis ? vis.startIdx : 0;
      const loopEnd = showAnyPaths && vis
        ? (vis.focused ? vis.endIdx : Math.min(vis.endIdx, drawLimit))
        : drawLimit;
      for (let i = loopStart; i < loopEnd; i++) {
        const s = segs[i];
        if (!this._shouldDrawSegment(s)) continue;
        if (showAnyPaths && vis && !s.collision && !this._matchesVisRange(i, s, opGroups, vis)) continue;

        const isCurrent = (!vis || !vis.focused) && i === fullCount && fullCount < total;
        const tEnd = isCurrent ? frac : 1;

        ctx.globalAlpha = (!s.collision && latheRefFocusDim) ? 0.20 : 1.0;
        ctx.beginPath();
        if (s.collision) {
          ctx.strokeStyle = '#ef4444';
          ctx.lineWidth = 2.8;
          ctx.setLineDash([]);
        } else if (s.kind === 'rapid') {
          ctx.strokeStyle = isCompare ? 'rgba(245, 158, 11, 0.52)' : 'rgba(245, 158, 11, 0.72)';
          ctx.lineWidth = 1.2;
          ctx.setLineDash([4, 4]);
        } else if (s.kind === 'drill' || s.kind === 'thread') {
          ctx.strokeStyle = isCompare ? (isDark ? '#38bdf8' : '#0284c7') : '#38bdf8';
          ctx.lineWidth = 1.9;
          ctx.setLineDash([]);
        } else {
          ctx.strokeStyle = isCompare ? (isDark ? '#06b6d4' : '#0891b2') : '#22c55e';
          ctx.lineWidth = 1.85;
          ctx.setLineDash([]);
        }
        strokeLatheSegment(ctx, (z, r) => [toX(z), toY(r)], s, tEnd);
        ctx.stroke();
      }
      if (hasColls && showAnyPaths && vis && vis.scope !== 'setup') {
        ctx.globalAlpha = 1.0;
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
        for (let i = 0; i < drawLimit; i++) {
          if (i >= loopStart && i < loopEnd) continue;
          const s = segs[i];
          if (!s?.collision || s.kind === 'pause' || s.kind === 'tailstock_engage' || s.kind === 'tailstock_retract') continue;
          const tEnd = i === fullCount && fullCount < total ? frac : 1;
          ctx.beginPath();
          strokeLatheSegment(ctx, (z, r) => [toX(z), toY(r)], s, tEnd);
          ctx.stroke();
        }
      }
      ctx.restore();
    }

    // 6. Animated Realistic Shape-Accurate Lathe Tool Insert + Holder (hidden during tailstock-only engage/retract moves)
    if (activeSeg && activeSeg.kind !== 'tailstock_engage' && activeSeg.kind !== 'tailstock_retract' && activeSeg.kind !== 'pause') {
      const tInfo = setup.tools?.[activeSeg.tool_name];
      drawLatheTool2D(ctx, toX, toY, originY, scale, toolPos, tInfo, activeSeg, isDark);
    }

    // 6b. Lathe 2D Setup Referencing Overlays (X0 Spindle CL, Z0, C0)
    if (hasLatheRef) {
      this._drawLathe2DReferencingOverlays(ctx, W, H, toX, toY, originY, setup, L, isDark);
    }

    // 7. Pulsing Red Crash Callouts
    if (this.showCollisionLabels) {
      const setupColls = (this.simulation.collisions || []).filter(
        (c) => c.setup_index === setup.setup_index
      );
      for (const c of setupColls) {
        const cr = c.dia != null ? Math.abs(c.dia * 0.5) : Math.abs(c.x || 0);
        const cz = c.z || 0;
        this._drawCrashMarker(ctx, W, H, toX(cz), toY(cr), c, isDark);
      }

      // 7b. Pulsing Magenta Finished-Part Gouge Callouts
      const setupGouges = (this.gouges || []).filter(
        (g) => g.setup_index === setup.setup_index
      );
      for (const g of setupGouges) {
        const pos = g.position_xyz || [0, 0, 0];
        this._drawGougeMarker(ctx, W, H, toX(pos[2] || 0), toY(Math.abs(pos[0] || 0)), g, isDark);
      }
    }

    // 7b1. Pulsing Divergence Markers in Compare mode
    if (isCompare) {
      for (const div of this._getSetupDivergences(setup)) {
        const pos = div.position_xyz || [0, 0, 0];
        this._drawDivergenceMarker(ctx, W, H, toX(pos[2] || 0), toY(Math.abs(pos[0] || 0)), div, isDark);
      }
    }

    // 7b2. Declared Program Profile Outlines (OD / ID / Face)
    this._drawLathe2DProfiles(ctx, W, H, toX, toY, setup, isDark);

    // 7c. Level 1 & Level 2 Diagnostic Overlays (insert wedge, clash zones, pulsing pins)
    this._drawLathe2DDiagnosticOverlays(ctx, W, H, toX, toY, setup, isDark);

    // 8. Interactive Measure Tool overlay
    this._measure?.drawOverlay(ctx, {
      kind: 'lathe2d',
      W, H, isDark,
      cam2d: { originX, originY, scale },
      L, od, id,
      showFixtures: this.showFixtures,
      ts,
    });
  }

  /* ===== 3-AXIS MILLING: DECODING & PROGRESSIVE CARVE ===== */

  _getDecodedMillGrids(M) {
    let cached = this._decodedMillCache.get(M);
    if (cached) return cached;
    const s = M.height_scale || 0.01;
    const initial = decodeHeightGrid(M.initial_z_b64, s, M.initial_z);
    const final = decodeHeightGrid(M.final_z_b64, s, M.final_z);
    const bottom = (M.bottom_z_b64 || M.bottom_z)
      ? decodeHeightGrid(M.bottom_z_b64, s, M.bottom_z)
      : null;
    const breakthrough = (M.breakthrough_z_b64 || M.breakthrough_z)
      ? decodeHeightGrid(M.breakthrough_z_b64, s, M.breakthrough_z)
      : null;
    const snapshots = (M.step_snapshots || []).map((sn) => ({
      step_index: sn.step_index,
      step_title: sn.step_title,
      after_segment: sn.after_segment,
      heights: decodeHeightGrid(sn.heights_z_b64, s, sn.heights_z),
    }));
    cached = { initial, final, bottom, breakthrough, snapshots };
    this._decodedMillCache.set(M, cached);
    return cached;
  }

  _unionDirtyRect(dst, src) {
    if (!dst || !src || (!src.changed && !src.full)) return;
    if (src.full) {
      dst.full = true;
      dst.changed = true;
      return;
    }
    if (!dst.changed) {
      dst.ix0 = src.ix0;
      dst.iy0 = src.iy0;
      dst.ix1 = src.ix1;
      dst.iy1 = src.iy1;
      dst.changed = true;
      return;
    }
    if (src.ix0 < dst.ix0) dst.ix0 = src.ix0;
    if (src.iy0 < dst.iy0) dst.iy0 = src.iy0;
    if (src.ix1 > dst.ix1) dst.ix1 = src.ix1;
    if (src.iy1 > dst.iy1) dst.iy1 = src.iy1;
  }

  _copyHeightRectDiff(dst, src, nx, ix0, iy0, ix1, iy1, dirtyOut) {
    for (let iy = iy0; iy <= iy1; iy++) {
      const row = iy * nx;
      for (let ix = ix0; ix <= ix1; ix++) {
        const idx = row + ix;
        const v = src[idx];
        if (dst[idx] !== v) {
          dst[idx] = v;
          if (dirtyOut) {
            if (ix < dirtyOut.ix0) dirtyOut.ix0 = ix;
            if (ix > dirtyOut.ix1) dirtyOut.ix1 = ix;
            if (iy < dirtyOut.iy0) dirtyOut.iy0 = iy;
            if (iy > dirtyOut.iy1) dirtyOut.iy1 = iy;
            dirtyOut.changed = true;
          }
        }
      }
    }
  }

  _carveMillSegmentIntoHeights(heights, M, decoded, setup, s, tEnd = 1, dirtyOut = null) {
    if (!s || s.kind === 'rapid' || s.kind === 'pause' || s.kind === 'tailstock_engage' || s.kind === 'tailstock_retract' || s.op_kind === 'thread' || s.kind === 'thread') return;
    if (tEnd <= 1e-4) return;
    const [xMin, yMin, zMin] = M.stock_min;
    const [xMax, yMax] = M.stock_max;
    const bot = decoded.bottom;
    const bt = decoded.breakthrough;
    const nx = M.nx;
    const ny = M.ny;
    const dx = (xMax - xMin) / nx;
    const dy = (yMax - yMin) / ny;

    const tInfo = setup.tools?.[s.tool_name];
    const dia = tInfo?.dia_mm || 8;
    const tType = tInfo?.tool_type || 'flat_end_mill';
    const r = dia * 0.5;
    const r2 = r * r;
    const effR = r + 0.08; // Match Rust simulate.rs carving radius margin
    const effR2 = effR * effR;
    const cellDiag = Math.hypot(dx, dy);
    const [sx0, sy0, sz0] = s.from;
    const endPt = tEnd >= 0.999 ? s.to : evalMillSegmentPoint(s, tEnd);
    const [sx1, sy1, sz1] = endPt;

    const applyCarveAtCell = (idx, ix, iy, zAt) => {
      const prev = heights[idx];
      if (zAt < prev) heights[idx] = zAt;
      // Op 2 dual-surface carryover breakthrough: once top carving meets carried-over underside, drop cell to void!
      if (bot && heights[idx] <= bot[idx] + 0.04) {
        heights[idx] = zMin;
      }
      // Op 2 flipped carryover breakthrough: once Op 2 carving crosses Op 1 cavity ceiling, drop cell to void!
      if (bt && bt[idx] > zMin + 0.01 && heights[idx] <= bt[idx] + 0.05) {
        heights[idx] = zMin;
      }
      if (dirtyOut && heights[idx] !== prev) {
        if (ix < dirtyOut.ix0) dirtyOut.ix0 = ix;
        if (ix > dirtyOut.ix1) dirtyOut.ix1 = ix;
        if (iy < dirtyOut.iy0) dirtyOut.iy0 = iy;
        if (iy > dirtyOut.iy1) dirtyOut.iy1 = iy;
        dirtyOut.changed = true;
      }
    };

    const carveChord = (x0, y0, z0, x1, y1, z1) => {
      const cutZ = Math.min(z0, z1);
      const ix0 = clamp(Math.floor((Math.min(x0, x1) - effR - xMin) / dx), 0, nx - 1);
      const ix1 = clamp(Math.ceil((Math.max(x0, x1) + effR - xMin) / dx), 0, nx - 1);
      const iy0 = clamp(Math.floor((Math.min(y0, y1) - effR - yMin) / dy), 0, ny - 1);
      const iy1 = clamp(Math.ceil((Math.max(y0, y1) + effR - yMin) / dy), 0, ny - 1);
      const vx = x1 - x0;
      const vy = y1 - y0;
      const len2 = vx * vx + vy * vy;
      let carvedAny = false;

      for (let iy = iy0; iy <= iy1; iy++) {
        const cy = yMin + (iy + 0.5) * dy;
        const rowOff = iy * nx;
        for (let ix = ix0; ix <= ix1; ix++) {
          const cx = xMin + (ix + 0.5) * dx;
          let t = 0;
          if (len2 > 1e-8) t = clamp(((cx - x0) * vx + (cy - y0) * vy) / len2, 0, 1);
          const px = x0 + t * vx;
          const py = y0 + t * vy;
          const d2 = (cx - px) * (cx - px) + (cy - py) * (cy - py);
          if (d2 <= effR2) {
            carvedAny = true;
            const dEff = Math.min(Math.sqrt(d2), r);
            const baseZ = len2 > 1e-8 ? lerp(z0, z1, t) : cutZ;
            let zOff = 0;
            if (tType === 'chamfer_mill' || tType === 'spot_drill' || tType === 'countersink') {
              zOff = dEff; // 90 deg cone = 45 deg bevel
            } else if (tType === 'twist_drill') {
              zOff = dEff * 0.6009; // 118 deg drill point
            } else if (tType === 'ball_end_mill') {
              zOff = r - Math.sqrt(Math.max(0, r2 - dEff * dEff));
            }
            applyCarveAtCell(rowOff + ix, ix, iy, baseZ + zOff);
          }
        }
      }

      // Guarantee small drills / spot drills (r < cell_diag/2) always carve their containing cell(s)
      if (!carvedAny || r < cellDiag * 0.5) {
        const chordLen = Math.sqrt(len2);
        const stepMm = Math.max(0.1, Math.min(dx, dy) * 0.5);
        const nSteps = Math.max(1, Math.ceil(chordLen / stepMm));
        for (let k = 0; k <= nSteps; k++) {
          const tk = nSteps > 0 ? k / nSteps : 0;
          const px = x0 + tk * vx;
          const py = y0 + tk * vy;
          const pz = len2 > 1e-8 ? lerp(z0, z1, tk) : cutZ;
          const ix = Math.floor((px - xMin) / dx);
          const iy = Math.floor((py - yMin) / dy);
          if (ix >= 0 && ix < nx && iy >= 0 && iy < ny) {
            applyCarveAtCell(iy * nx + ix, ix, iy, pz);
          }
        }
      }
    };

    const hasArc = Array.isArray(s.arc_center) && typeof s.arc_sweep_rad === 'number' && Math.abs(s.arc_sweep_rad) > 1e-6;
    if (hasArc) {
      const steps = Math.max(4, Math.min(24, Math.ceil((Math.abs(s.arc_sweep_rad) * tEnd) / (Math.PI / 16))));
      let prev = [sx0, sy0, sz0];
      for (let k = 1; k <= steps; k++) {
        const tk = (k / steps) * tEnd;
        const cur = k === steps ? endPt : evalMillSegmentPoint(s, tk);
        carveChord(prev[0], prev[1], prev[2], cur[0], cur[1], cur[2]);
        prev = cur;
      }
    } else {
      carveChord(sx0, sy0, sz0, sx1, sy1, sz1);
    }
  }

  _getMillHeightsAt(setup, segCount, frac = 0) {
    const M = setup.mill;
    const decoded = this._getDecodedMillGrids(M);
    const segs = setup.segments || [];
    const nx = M.nx;
    const ny = M.ny;
    const cellCount = nx * ny;
    const setupKey = `mill:${this.simSource}:${this.setupIdx}:${nx}x${ny}`;
    const sameSetup = this._carveMillRef === M && this._carveSetupKey === setupKey;

    if (segCount >= segs.length) {
      if (!sameSetup || !this._carveAtFinal) {
        this._carveMillRef = M;
        this._carveSetupKey = setupKey;
        this._carveSegIdx = segs.length;
        this._carveAtFinal = true;
        this._lastCarveReqKey = '';
        this._partialCarveDirty = null;
        this._partialCarveSynced = false;
        this._pendingTileDirty.full = true;
        this._pendingTileDirty.changed = true;
      }
      return decoded.final;
    }

    const clampedSeg = Math.max(0, Math.min(segCount, segs.length));
    const curSeg = clampedSeg < segs.length ? segs[clampedSeg] : null;
    const clampedFrac = frac > 0.02 ? clamp(frac, 0, 1) : 0;
    const wantsPartial = Boolean(
      clampedFrac > 0.02 &&
      curSeg &&
      curSeg.kind !== 'rapid' &&
      curSeg.kind !== 'pause' &&
      curSeg.kind !== 'tailstock_engage' &&
      curSeg.kind !== 'tailstock_retract' &&
      curSeg.op_kind !== 'thread' &&
      curSeg.kind !== 'thread'
    );
    const reqKey = `${setupKey}:${clampedSeg}:${wantsPartial ? clampedFrac.toFixed(3) : '0'}`;

    // O(1) cache hit when frame/camera re-renders the exact same segment & fractional bucket
    if (sameSetup && !this._carveAtFinal && this._lastCarveReqKey === reqKey) {
      if (wantsPartial && this._partialCarveBuf && this._partialCarveBuf.length === cellCount) {
        return this._partialCarveBuf;
      }
      if (!wantsPartial && this._carveWorkBuf && this._carveWorkBuf.length === cellCount) {
        return this._carveWorkBuf;
      }
    }

    if (!this._carveWorkBuf || this._carveWorkBuf.length !== cellCount) {
      this._carveWorkBuf = new Float32Array(cellCount);
      this._carveSegIdx = -1;
      this._partialCarveSynced = false;
      this._partialCarveDirty = null;
    }

    const baseDirty = { ix0: nx, iy0: ny, ix1: -1, iy1: -1, changed: false, full: false };

    if (!sameSetup || this._carveAtFinal || this._carveSegIdx < 0 || clampedSeg < this._carveSegIdx) {
      // Setup/data switch, leaving final state, or backward seek: reset from nearest snapshot <= clampedSeg
      let baseIdx = 0;
      let bestSnapHeights = null;
      for (const snap of decoded.snapshots) {
        if (snap.after_segment <= clampedSeg && snap.after_segment > baseIdx && snap.heights) {
          baseIdx = snap.after_segment;
          bestSnapHeights = snap.heights;
        }
      }
      this._carveWorkBuf.set(bestSnapHeights || decoded.initial);
      for (let i = baseIdx; i < clampedSeg; i++) {
        this._carveMillSegmentIntoHeights(this._carveWorkBuf, M, decoded, setup, segs[i], 1);
      }
      this._carveMillRef = M;
      this._carveSetupKey = setupKey;
      this._carveSegIdx = clampedSeg;
      this._carveAtFinal = false;
      this._partialCarveSynced = false;
      this._partialCarveDirty = null;
      baseDirty.full = true;
      baseDirty.changed = true;
      baseDirty.ix0 = 0;
      baseDirty.iy0 = 0;
      baseDirty.ix1 = nx - 1;
      baseDirty.iy1 = ny - 1;
    } else if (clampedSeg > this._carveSegIdx) {
      // Incremental forward delta carving: carve ONLY newly completed segments [_carveSegIdx .. clampedSeg)
      // in-place and compute the exact dirty cell bounding box.
      // (Only jump to an intermediate snapshot on large forward scrubs > 64 segments.)
      let jumpedSnap = false;
      if (clampedSeg - this._carveSegIdx > 64 && decoded.snapshots.length > 0) {
        let bestIdx = this._carveSegIdx;
        let bestSnapHeights = null;
        for (const snap of decoded.snapshots) {
          if (snap.after_segment <= clampedSeg && snap.after_segment > bestIdx && snap.heights) {
            bestIdx = snap.after_segment;
            bestSnapHeights = snap.heights;
          }
        }
        if (bestSnapHeights) {
          this._carveWorkBuf.set(bestSnapHeights);
          for (let i = bestIdx; i < clampedSeg; i++) {
            this._carveMillSegmentIntoHeights(this._carveWorkBuf, M, decoded, setup, segs[i], 1);
          }
          this._carveSegIdx = clampedSeg;
          this._partialCarveSynced = false;
          this._partialCarveDirty = null;
          baseDirty.full = true;
          baseDirty.changed = true;
          baseDirty.ix0 = 0;
          baseDirty.iy0 = 0;
          baseDirty.ix1 = nx - 1;
          baseDirty.iy1 = ny - 1;
          jumpedSnap = true;
        }
      }
      if (!jumpedSnap) {
        for (let i = this._carveSegIdx; i < clampedSeg; i++) {
          this._carveMillSegmentIntoHeights(this._carveWorkBuf, M, decoded, setup, segs[i], 1, baseDirty);
        }
        this._carveSegIdx = clampedSeg;
      }
    }

    // Maintain _partialCarveBuf synced with _carveWorkBuf using ONLY sparse diff-tracked rect copies
    // so tiles already displaying previously carved sub-segment cells are NOT falsely dirtied!
    const canExtendSamePartial = Boolean(
      wantsPartial &&
      this._partialCarveSynced &&
      !baseDirty.full &&
      !baseDirty.changed &&
      this._partialCarveSegIdx === clampedSeg &&
      clampedFrac >= this._partialCarveFrac &&
      this._partialCarveBuf &&
      this._partialCarveBuf.length === cellCount
    );

    if (canExtendSamePartial) {
      // Forward fractional advance on the SAME segment: carve directly onto _partialCarveBuf
      // so ONLY the newly-cut tip cells mark dirty!
      const pDirty = { ix0: nx, iy0: ny, ix1: -1, iy1: -1, changed: false, full: false };
      this._carveMillSegmentIntoHeights(
        this._partialCarveBuf,
        M,
        decoded,
        setup,
        curSeg,
        clampedFrac,
        pDirty
      );
      if (pDirty.changed) {
        if (!this._partialCarveDirty) {
          this._partialCarveDirty = {
            ix0: pDirty.ix0,
            iy0: pDirty.iy0,
            ix1: pDirty.ix1,
            iy1: pDirty.iy1,
            changed: true,
            full: false,
          };
        } else {
          this._unionDirtyRect(this._partialCarveDirty, pDirty);
        }
        this._unionDirtyRect(this._pendingTileDirty, pDirty);
      }
      this._partialCarveFrac = clampedFrac;
      this._lastCarveReqKey = reqKey;
      return this._partialCarveBuf;
    }

    if (this._partialCarveSynced) {
      if (!this._partialCarveBuf || this._partialCarveBuf.length !== cellCount || baseDirty.full) {
        this._partialCarveSynced = false;
        this._partialCarveDirty = null;
        this._partialCarveSegIdx = -1;
        this._partialCarveFrac = 0;
        this._unionDirtyRect(this._pendingTileDirty, baseDirty);
      } else {
        const syncDirty = { ix0: nx, iy0: ny, ix1: -1, iy1: -1, changed: false, full: false };
        if (baseDirty.changed) {
          this._copyHeightRectDiff(
            this._partialCarveBuf,
            this._carveWorkBuf,
            nx,
            baseDirty.ix0,
            baseDirty.iy0,
            baseDirty.ix1,
            baseDirty.iy1,
            syncDirty
          );
        }
        if (this._partialCarveDirty) {
          const prevP = this._partialCarveDirty;
          this._copyHeightRectDiff(
            this._partialCarveBuf,
            this._carveWorkBuf,
            nx,
            prevP.ix0,
            prevP.iy0,
            prevP.ix1,
            prevP.iy1,
            syncDirty
          );
          this._partialCarveDirty = null;
        }
        this._partialCarveSegIdx = -1;
        this._partialCarveFrac = 0;
        this._unionDirtyRect(this._pendingTileDirty, syncDirty);
      }
    } else {
      this._unionDirtyRect(this._pendingTileDirty, baseDirty);
    }

    this._lastCarveReqKey = reqKey;

    if (wantsPartial) {
      if (!this._partialCarveBuf || this._partialCarveBuf.length !== cellCount) {
        this._partialCarveBuf = new Float32Array(cellCount);
        this._partialCarveSynced = false;
      }
      if (!this._partialCarveSynced) {
        this._partialCarveBuf.set(this._carveWorkBuf);
        this._partialCarveSynced = true;
      }
      const pDirty = { ix0: nx, iy0: ny, ix1: -1, iy1: -1, changed: false, full: false };
      this._carveMillSegmentIntoHeights(
        this._partialCarveBuf,
        M,
        decoded,
        setup,
        curSeg,
        clampedFrac,
        pDirty
      );
      if (pDirty.changed) {
        this._partialCarveDirty = pDirty;
        this._partialCarveSegIdx = clampedSeg;
        this._partialCarveFrac = clampedFrac;
        this._unionDirtyRect(this._pendingTileDirty, pDirty);
      }
      return this._partialCarveBuf;
    }

    return this._carveWorkBuf;
  }

  _ensureGlTilePool(gl, nx, ny) {
    const tilesX = Math.min(8, Math.max(1, nx));
    const tilesY = Math.min(8, Math.max(1, ny));
    const needed = tilesX * tilesY;
    const prev = this._glTileVbos;
    if (prev.length !== needed) {
      if (prev.length > needed) {
        for (let i = needed; i < prev.length; i++) {
          if (prev[i]?.vbo) gl.deleteBuffer(prev[i].vbo);
        }
        prev.length = needed;
      } else {
        for (let i = prev.length; i < needed; i++) {
          prev.push({ vbo: gl.createBuffer(), vertexCount: 0, dirty: true });
        }
      }
    }
    this._glTileGrid.tilesX = tilesX;
    this._glTileGrid.tilesY = tilesY;
    this._glTileGrid.nx = nx;
    this._glTileGrid.ny = ny;
    return prev;
  }

  _updateGlHeightTiles(gl, heights, M, decodedMill, activeMillDiff, activeCompareHeatmap, tileBaseKey) {
    const nx = M.nx;
    const ny = M.ny;
    const tiles = this._ensureGlTilePool(gl, nx, ny);
    const { tilesX, tilesY } = this._glTileGrid;
    const dirty = this._pendingTileDirty;
    const baseChanged = this._glTileBaseKey !== tileBaseKey || !this._glUseTiles;
    const rebuildAll = baseChanged || dirty.full;

    if (!rebuildAll && !dirty.changed) {
      this._tileStats.lastFrameDirtyTiles = 0;
      this._tileStats.lastFrameRebuildMs = 0;
      return;
    }

    if (!this._tileScratch) {
      this._tileScratch = createHeightTileScratch();
    }

    const t0 = performance.now();
    let dirtyTileCount = 0;

    // Pad dirty cell bbox by 1 cell on all sides for shared boundary walls & smooth corner normals
    const padX0 = rebuildAll ? 0 : Math.max(0, dirty.ix0 - 1);
    const padY0 = rebuildAll ? 0 : Math.max(0, dirty.iy0 - 1);
    const padX1 = rebuildAll ? nx - 1 : Math.min(nx - 1, dirty.ix1 + 1);
    const padY1 = rebuildAll ? ny - 1 : Math.min(ny - 1, dirty.iy1 + 1);

    for (let ty = 0; ty < tilesY; ty++) {
      const cellY0 = Math.floor((ty * ny) / tilesY);
      const cellY1 = Math.floor(((ty + 1) * ny) / tilesY);
      if (!rebuildAll && (cellY1 <= padY0 || cellY0 > padY1)) continue;
      const rowOff = ty * tilesX;
      for (let tx = 0; tx < tilesX; tx++) {
        const cellX0 = Math.floor((tx * nx) / tilesX);
        const cellX1 = Math.floor(((tx + 1) * nx) / tilesX);
        if (!rebuildAll && (cellX1 <= padX0 || cellX0 > padX1)) continue;
        const tile = tiles[rowOff + tx];
        const built = buildSolidHeightTileMesh(
          heights,
          M,
          cellX0,
          cellY0,
          cellX1,
          cellY1,
          this._tileScratch,
          activeMillDiff,
          decodedMill.bottom,
          activeCompareHeatmap
        );
        gl.bindBuffer(gl.ARRAY_BUFFER, tile.vbo);
        gl.bufferData(gl.ARRAY_BUFFER, built.data, gl.DYNAMIC_DRAW);
        tile.vertexCount = built.vertexCount;
        tile.dirty = false;
        dirtyTileCount++;
      }
    }

    const elapsedMs = performance.now() - t0;
    this._glTileBaseKey = tileBaseKey;
    this._glUseTiles = true;
    this._glEdgeCount = 0;
    this._glMeshKey = `tiles:${tileBaseKey}`;

    // Clear consumed dirty bounds
    dirty.ix0 = nx;
    dirty.iy0 = ny;
    dirty.ix1 = -1;
    dirty.iy1 = -1;
    dirty.changed = false;
    dirty.full = false;

    this._tileStats.totalRebuilds++;
    this._tileStats.totalDirtyTiles += dirtyTileCount;
    this._tileStats.lastFrameDirtyTiles = dirtyTileCount;
    this._tileStats.lastFrameRebuildMs = elapsedMs;
    if (!rebuildAll) {
      this._tileStats.incrementalRebuilds++;
      this._tileStats.incrementalDirtyTiles += dirtyTileCount;
      this._tileStats.totalIncrementalMs += elapsedMs;
    }
  }

  _uploadGlToolMesh(toolKey, buildFn) {
    const gl = this.gl;
    if (!gl || !this._glToolVbo || !this._glToolEdgeVbo) {
      return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0 };
    }
    if (!toolKey || !buildFn) {
      this._glToolKey = '';
      this._glToolVertexCount = 0;
      this._glToolEdgeCount = 0;
      return { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0 };
    }
    if (this._glToolKey !== toolKey) {
      const built = buildFn();
      gl.bindBuffer(gl.ARRAY_BUFFER, this._glToolVbo);
      gl.bufferData(gl.ARRAY_BUFFER, built ? built.triData : new Float32Array(0), gl.DYNAMIC_DRAW);
      this._glToolVertexCount = built ? built.triCount : 0;
      gl.bindBuffer(gl.ARRAY_BUFFER, this._glToolEdgeVbo);
      gl.bufferData(gl.ARRAY_BUFFER, built ? built.edgeData : new Float32Array(0), gl.DYNAMIC_DRAW);
      this._glToolEdgeCount = built ? built.edgeCount : 0;
      this._glToolKey = toolKey;
    }
    return {
      triVbo: this._glToolVertexCount > 0 ? this._glToolVbo : null,
      triCount: this._glToolVertexCount,
      edgeVbo: this._glToolEdgeCount > 0 ? this._glToolEdgeVbo : null,
      edgeCount: this._glToolEdgeCount,
    };
  }

  /* ===== SHARED WEBGL SOLID + CRISP CAD EDGES PASS ===== */

  _drawGlScene(
    cam,
    triVbo, triCount, edgeVbo, edgeCount,
    fxTriVbo, fxTriCount, fxEdgeVbo, fxEdgeCount,
    baseTriVbo = null, baseTriCount = 0, baseEdgeVbo = null, baseEdgeCount = 0,
    overlayTriVbo = null, overlayTriCount = 0, overlayEdgeVbo = null, overlayEdgeCount = 0,
    overlayAlpha = 0.24,
    tool = null,
    doubleSided = false
  ) {
    const gl = this.gl;
    if (!gl) return;
    this._lastGlCam = cam;
    const { cx, cy, cz, cosY, sinY, cosP, sinP, W, H, centerX, centerY, scale, span } = cam;
    const partRot = cam.partRot || IDENTITY_MAT3;
    const partPivot = cam.partPivot || [0, 0, 0];
    const toolTriVbo = tool?.triVbo || null;
    const toolTriCount = tool?.triCount || 0;
    const toolEdgeVbo = tool?.edgeVbo || null;
    const toolEdgeCount = tool?.edgeCount || 0;

    gl.enable(gl.DEPTH_TEST);
    gl.depthFunc(gl.LEQUAL);
    if (doubleSided) {
      gl.disable(gl.CULL_FACE);
    } else {
      gl.enable(gl.CULL_FACE);
      gl.cullFace(gl.BACK);
    }
    gl.depthMask(true);
    gl.disable(gl.BLEND);
    // Slope-scaled depth offset on solid faces so crisp CAD B-Rep edges never clip or z-fight
    // at shallow grazing angles, while hidden back-facing edges remain strictly occluded.
    gl.enable(gl.POLYGON_OFFSET_FILL);
    gl.polygonOffset(1.0, 1.0);

    gl.useProgram(this._glProg);
    gl.uniform3f(this._glLoc.uCenter, cx, cy, cz);
    gl.uniform2f(this._glLoc.uYaw, cosY, sinY);
    gl.uniform2f(this._glLoc.uPitch, cosP, sinP);
    gl.uniform4f(this._glLoc.uViewport, W, H, centerX, centerY);
    gl.uniform2f(this._glLoc.uScaleSpan, scale, span);
    gl.uniformMatrix3fv(this._glLoc.uPartRot, false, partRot);
    gl.uniform3f(this._glLoc.uPartPivot, partPivot[0], partPivot[1], partPivot[2]);
    if (this._glLoc.uAlpha) gl.uniform1f(this._glLoc.uAlpha, 1.0);

    const triStride = 9 * 4;
    gl.enableVertexAttribArray(this._glLoc.aPos);
    gl.enableVertexAttribArray(this._glLoc.aNorm);
    gl.enableVertexAttribArray(this._glLoc.aColor);

    if (Array.isArray(triVbo)) {
      for (let i = 0; i < triVbo.length; i++) {
        const tile = triVbo[i];
        if (tile && tile.vbo && tile.vertexCount > 0) {
          gl.bindBuffer(gl.ARRAY_BUFFER, tile.vbo);
          gl.vertexAttribPointer(this._glLoc.aPos, 3, gl.FLOAT, false, triStride, 0);
          gl.vertexAttribPointer(this._glLoc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
          gl.vertexAttribPointer(this._glLoc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
          gl.drawArrays(gl.TRIANGLES, 0, tile.vertexCount);
        }
      }
    } else if (triVbo && triCount > 0) {
      gl.bindBuffer(gl.ARRAY_BUFFER, triVbo);
      gl.vertexAttribPointer(this._glLoc.aPos, 3, gl.FLOAT, false, triStride, 0);
      gl.vertexAttribPointer(this._glLoc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
      gl.vertexAttribPointer(this._glLoc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
      gl.drawArrays(gl.TRIANGLES, 0, triCount);
    }

    if (fxTriVbo && fxTriCount > 0) {
      gl.bindBuffer(gl.ARRAY_BUFFER, fxTriVbo);
      gl.vertexAttribPointer(this._glLoc.aPos, 3, gl.FLOAT, false, triStride, 0);
      gl.vertexAttribPointer(this._glLoc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
      gl.vertexAttribPointer(this._glLoc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
      gl.drawArrays(gl.TRIANGLES, 0, fxTriCount);
    }

    // Stationary machine base / trunnion cradle stanchions (uPartRot = Identity)
    if (baseTriVbo && baseTriCount > 0) {
      gl.uniformMatrix3fv(this._glLoc.uPartRot, false, IDENTITY_MAT3);
      gl.uniform3f(this._glLoc.uPartPivot, 0, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, baseTriVbo);
      gl.vertexAttribPointer(this._glLoc.aPos, 3, gl.FLOAT, false, triStride, 0);
      gl.vertexAttribPointer(this._glLoc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
      gl.vertexAttribPointer(this._glLoc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
      gl.drawArrays(gl.TRIANGLES, 0, baseTriCount);
    }

    // Hardware Z-buffered 3D cutting tool / holder / probe (in machine/world coordinates: uPartRot = Identity)
    if (toolTriVbo && toolTriCount > 0) {
      gl.uniformMatrix3fv(this._glLoc.uPartRot, false, IDENTITY_MAT3);
      gl.uniform3f(this._glLoc.uPartPivot, 0, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, toolTriVbo);
      gl.vertexAttribPointer(this._glLoc.aPos, 3, gl.FLOAT, false, triStride, 0);
      gl.vertexAttribPointer(this._glLoc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
      gl.vertexAttribPointer(this._glLoc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
      gl.drawArrays(gl.TRIANGLES, 0, toolTriCount);
    }

    gl.disable(gl.POLYGON_OFFSET_FILL);

    // Crisp Dark CAD B-Rep Feature Edges + Tool Flutes/Edges in the SAME hardware depth buffer!
    const hasRotatingEdges = (edgeVbo && edgeCount > 0) || (fxEdgeVbo && fxEdgeCount > 0);
    const hasBaseEdges = baseEdgeVbo && baseEdgeCount > 0;
    const hasToolEdges = toolEdgeVbo && toolEdgeCount > 0;
    if (this._glLineProg && this._glLineLoc && (hasRotatingEdges || hasBaseEdges || hasToolEdges)) {
      gl.disableVertexAttribArray(this._glLoc.aNorm);
      gl.useProgram(this._glLineProg);
      gl.uniform3f(this._glLineLoc.uCenter, cx, cy, cz);
      gl.uniform2f(this._glLineLoc.uYaw, cosY, sinY);
      gl.uniform2f(this._glLineLoc.uPitch, cosP, sinP);
      gl.uniform4f(this._glLineLoc.uViewport, W, H, centerX, centerY);
      gl.uniform2f(this._glLineLoc.uScaleSpan, scale, span);

      const lineStride = 6 * 4;
      gl.enableVertexAttribArray(this._glLineLoc.aPos);
      gl.enableVertexAttribArray(this._glLineLoc.aColor);

      if (hasRotatingEdges) {
        gl.uniformMatrix3fv(this._glLineLoc.uPartRot, false, partRot);
        gl.uniform3f(this._glLineLoc.uPartPivot, partPivot[0], partPivot[1], partPivot[2]);
        if (edgeVbo && edgeCount > 0) {
          gl.bindBuffer(gl.ARRAY_BUFFER, edgeVbo);
          gl.vertexAttribPointer(this._glLineLoc.aPos, 3, gl.FLOAT, false, lineStride, 0);
          gl.vertexAttribPointer(this._glLineLoc.aColor, 3, gl.FLOAT, false, lineStride, 3 * 4);
          gl.drawArrays(gl.LINES, 0, edgeCount);
        }
        if (fxEdgeVbo && fxEdgeCount > 0) {
          gl.bindBuffer(gl.ARRAY_BUFFER, fxEdgeVbo);
          gl.vertexAttribPointer(this._glLineLoc.aPos, 3, gl.FLOAT, false, lineStride, 0);
          gl.vertexAttribPointer(this._glLineLoc.aColor, 3, gl.FLOAT, false, lineStride, 3 * 4);
          gl.drawArrays(gl.LINES, 0, fxEdgeCount);
        }
      }

      if (hasBaseEdges || hasToolEdges) {
        gl.uniformMatrix3fv(this._glLineLoc.uPartRot, false, IDENTITY_MAT3);
        gl.uniform3f(this._glLineLoc.uPartPivot, 0, 0, 0);
        if (hasBaseEdges) {
          gl.bindBuffer(gl.ARRAY_BUFFER, baseEdgeVbo);
          gl.vertexAttribPointer(this._glLineLoc.aPos, 3, gl.FLOAT, false, lineStride, 0);
          gl.vertexAttribPointer(this._glLineLoc.aColor, 3, gl.FLOAT, false, lineStride, 3 * 4);
          gl.drawArrays(gl.LINES, 0, baseEdgeCount);
        }
        if (hasToolEdges) {
          gl.bindBuffer(gl.ARRAY_BUFFER, toolEdgeVbo);
          gl.vertexAttribPointer(this._glLineLoc.aPos, 3, gl.FLOAT, false, lineStride, 0);
          gl.vertexAttribPointer(this._glLineLoc.aColor, 3, gl.FLOAT, false, lineStride, 3 * 4);
          gl.drawArrays(gl.LINES, 0, toolEdgeCount);
        }
      }
    }

    // Optional Translucent Target STEP CAD Overlay (Op 1 datum-aligned comparison)
    if (overlayTriVbo && overlayTriCount > 0) {
      gl.enable(gl.BLEND);
      gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
      gl.depthMask(false);
      gl.disable(gl.CULL_FACE);
      gl.useProgram(this._glProg);
      gl.uniform3f(this._glLoc.uCenter, cx, cy, cz);
      gl.uniform2f(this._glLoc.uYaw, cosY, sinY);
      gl.uniform2f(this._glLoc.uPitch, cosP, sinP);
      gl.uniform4f(this._glLoc.uViewport, W, H, centerX, centerY);
      gl.uniform2f(this._glLoc.uScaleSpan, scale, span);
      gl.uniformMatrix3fv(this._glLoc.uPartRot, false, partRot);
      gl.uniform3f(this._glLoc.uPartPivot, partPivot[0], partPivot[1], partPivot[2]);
      if (this._glLoc.uAlpha) gl.uniform1f(this._glLoc.uAlpha, overlayAlpha);
      gl.enableVertexAttribArray(this._glLoc.aPos);
      gl.enableVertexAttribArray(this._glLoc.aNorm);
      gl.enableVertexAttribArray(this._glLoc.aColor);
      gl.bindBuffer(gl.ARRAY_BUFFER, overlayTriVbo);
      gl.vertexAttribPointer(this._glLoc.aPos, 3, gl.FLOAT, false, triStride, 0);
      gl.vertexAttribPointer(this._glLoc.aNorm, 3, gl.FLOAT, false, triStride, 3 * 4);
      gl.vertexAttribPointer(this._glLoc.aColor, 3, gl.FLOAT, false, triStride, 6 * 4);
      gl.drawArrays(gl.TRIANGLES, 0, overlayTriCount);

      if (this._glLineProg && this._glLineLoc && overlayEdgeVbo && overlayEdgeCount > 0) {
        gl.disableVertexAttribArray(this._glLoc.aNorm);
        gl.useProgram(this._glLineProg);
        gl.uniform3f(this._glLineLoc.uCenter, cx, cy, cz);
        gl.uniform2f(this._glLineLoc.uYaw, cosY, sinY);
        gl.uniform2f(this._glLineLoc.uPitch, cosP, sinP);
        gl.uniform4f(this._glLineLoc.uViewport, W, H, centerX, centerY);
        gl.uniform2f(this._glLineLoc.uScaleSpan, scale, span);
        gl.uniformMatrix3fv(this._glLineLoc.uPartRot, false, partRot);
        gl.uniform3f(this._glLineLoc.uPartPivot, partPivot[0], partPivot[1], partPivot[2]);
        const lineStride = 6 * 4;
        gl.enableVertexAttribArray(this._glLineLoc.aPos);
        gl.enableVertexAttribArray(this._glLineLoc.aColor);
        gl.bindBuffer(gl.ARRAY_BUFFER, overlayEdgeVbo);
        gl.vertexAttribPointer(this._glLineLoc.aPos, 3, gl.FLOAT, false, lineStride, 0);
        gl.vertexAttribPointer(this._glLineLoc.aColor, 3, gl.FLOAT, false, lineStride, 3 * 4);
        gl.drawArrays(gl.LINES, 0, overlayEdgeCount);
      }

      gl.depthMask(true);
      gl.disable(gl.BLEND);
      gl.enable(gl.CULL_FACE);
      gl.useProgram(this._glProg);
      if (this._glLoc.uAlpha) gl.uniform1f(this._glLoc.uAlpha, 1.0);
    }
  }

  /* ===== LATHE 3D 270-DEGREE REVOLVED CUTAWAY SOLID ===== */

  _renderLathe3D(ctx, W, H, setup, isDark) {
    const L = setup.lathe;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const fxCount = this._effectiveFixtureCount(setup, fullCount);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    let toolPos = [L.stock_dia_mm * 0.5 + 15, 0, L.z_max_mm + 10];
    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = evalLatheSegmentPoint(activeSeg, t);
    }
    const { od, id } = this._getLatheProfileAt(setup, fullCount, this.playPos);
    const ts = this._getLatheTailstockState(setup, this.playPos, od, id);
    this._latheTailstockSpinActive = Boolean(ts && ts.state === 'engaged' && ts.spindleRunning);
    this._updateHud(setup, activeSeg, toolPos, total, null, ts);

    const gripLen = Math.max(0, L.grip_len_mm || 0);
    const jawZ1 = L.jaw_face_z_mm != null ? L.jaw_face_z_mm : (L.z_min_mm + gripLen);
    const jawZ0 = jawZ1 - gripLen;
    const stockR = (L.stock_dia_mm || 40) * 0.5;
    const xMin = Math.min(jawZ0, L.z_min_mm);
    const staticTsBodyFrontZ = (L.z_max_mm || 0) + 46 + clamp(Math.max(10, stockR * 0.55), 10, 18) + 35.5;
    const xMax = ts
      ? Math.max(L.z_max_mm, staticTsBodyFrontZ + ts.bodyLen * 0.55)
      : L.z_max_mm;
    const cx = (xMin + xMax) * 0.5;
    const cy = 0;
    const cz = 0;
    const span = Math.max(xMax - xMin, stockR * 3.2, 40);

    const cosY = Math.cos(this.yaw);
    const sinY = Math.sin(this.yaw);
    const cosP = Math.cos(this.pitch);
    const sinP = Math.sin(this.pitch);
    const scale = (Math.min(W, H) * 0.66 / span) * this.millZoom;
    const centerX = W * 0.5 + this.millPanX;
    const centerY = H * 0.53 + this.millPanY;

    const project = (x, y, z) => {
      const rx = x - cx;
      const ry = y - cy;
      const rz = z - cz;
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      const y2 = y1 * sinP + rz * cosP;
      const depth = y1 * cosP - rz * sinP;
      return [centerX + x1 * scale, centerY - y2 * scale, depth];
    };

    const useUStepTargetLathe = Boolean(this._uStepAlignedBuf?.triCount > 0 && this._uStepMode === 'target');
    const exactLathe = this._getActiveExactRenderFrame(this.setupIdx, { requireLathe: true });
    const useExactLathe = Boolean(exactLathe && exactLathe.frame.triCount > 0);
    if (useUStepTargetLathe) {
      const meshKey = `ustep_target_lathe:${this._uStepName}:${this._uStepAlignKey()}:${this.theme}`;
      if (this._glMeshKey !== meshKey) {
        const solidBuf = buildAlignedTargetBuffers(this._uStepMesh, this._uStepAlign, {
          faceColor: isDark ? [0.75, 0.78, 0.82] : [0.64, 0.67, 0.71],
          edgeColor: isDark ? [0.06, 0.07, 0.10] : [0.08, 0.10, 0.13],
        });
        const gl = this.gl;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
        gl.bufferData(gl.ARRAY_BUFFER, solidBuf.triData, gl.STATIC_DRAW);
        this._glVertexCount = solidBuf.triCount * 3;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, solidBuf.edgeData, gl.STATIC_DRAW);
        this._glEdgeCount = solidBuf.edgeCount * 2;
        this._glMeshKey = meshKey;
      }
    } else if (useExactLathe) {
      const f = exactLathe.frame;
      const meshKey = `exact_lathe3d:${exactLathe.key}:${this.theme}:${this.showFixtures ? 1 : 0}`;
      if (this._glMeshKey !== meshKey) {
        const gl = this.gl;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
        gl.bufferData(gl.ARRAY_BUFFER, f.triData, gl.STATIC_DRAW);
        this._glVertexCount = f.triCount * 3;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, f.edgeData, gl.STATIC_DRAW);
        this._glEdgeCount = f.edgeCount * 2;
        this._glMeshKey = meshKey;
      }
    } else {
      const activeStepDiff =
        this.showStepDiff && this.setupIdx === 0 && this.stepDeviation?.available
          ? this.stepDeviation.latheDiff
          : null;
      const activeThreads = this._getActiveLatheThreads(setup, fullCount, this.playPos);
      const activeKnurls = this._getActiveLatheKnurls(setup, fullCount, this.playPos);
      const thSig = activeThreads.map((t) => `${t.after_segment}:${t.depthFraction}`).join(',');
      const knSig = activeKnurls.map((k) => `${k.after_segment}:${k.pattern}`).join(',');
      const meshKey = `lathe3d:${this.simSource}:${this.setupIdx}:${fullCount}:${this.theme}:${this.showFixtures ? 1 : 0}:${L.z_bins?.length || 0}:${L.stock_form || ''}:${L.stock_across_flats_mm || 0}:${activeStepDiff ? 1 : 0}:${this.stepDeviation?.matchPct ?? -1}:${this.stepDeviation?.overcutPct ?? -1}:${thSig}:${knSig}`;
      if (this._glMeshKey !== meshKey) {
        const built = buildLathe3DCutawayMesh(L, od, id, this.theme, activeStepDiff, activeThreads, this.showFixtures, activeKnurls);
        const gl = this.gl;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
        gl.bufferData(gl.ARRAY_BUFFER, built.triData, gl.STATIC_DRAW);
        this._glVertexCount = built.triCount;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, built.edgeData, gl.STATIC_DRAW);
        this._glEdgeCount = built.edgeCount;
        this._glMeshKey = meshKey;
      }
    }

    // 3D Chuck Jaws for Exact 3D Lathe View (rendered via stationary base VBOs so jaws grip the chuck end cleanly)
    const showLatheJaws = Boolean(
      useExactLathe && this.showFixtures && gripLen > 0 && this.gl && this._glBaseVbo && this._glBaseEdgeVbo
    );
    if (showLatheJaws) {
      let jawOdSig = '';
      const initOdArr = Array.isArray(L.initial_od_r) ? L.initial_od_r : null;
      const zBinsArr = Array.isArray(L.z_bins) ? L.z_bins : null;
      if (initOdArr && zBinsArr && initOdArr.length === zBinsArr.length && initOdArr.length > 0) {
        let jawMaxR = 0;
        const inset = jawZ1 - jawZ0 > 1.2 ? 0.35 : 0;
        for (let i = 0; i < zBinsArr.length; i++) {
          if (zBinsArr[i] >= jawZ0 + inset && zBinsArr[i] <= jawZ1 - inset && initOdArr[i] > jawMaxR) {
            jawMaxR = initOdArr[i];
          }
        }
        jawOdSig = `${initOdArr.length}:${jawMaxR.toFixed(2)}`;
      }
      const jawsKey = [
        'lathe3d_jaws',
        this.simSource,
        this.setupIdx,
        this.theme,
        gripLen.toFixed(2),
        jawZ1.toFixed(2),
        (L.z_min_mm ?? 0).toFixed(2),
        (L.stock_dia_mm || 0).toFixed(2),
        L.stock_form || '',
        (L.stock_across_flats_mm || 0).toFixed(2),
        L.workpiece_source || '',
        jawOdSig,
      ].join(':');
      if (this._glBaseKey !== jawsKey) {
        const jawsBuilt = buildLathe3DChuckJawsMesh(L, this.theme);
        const gl = this.gl;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glBaseVbo);
        gl.bufferData(gl.ARRAY_BUFFER, jawsBuilt.triData, gl.STATIC_DRAW);
        this._glBaseVertexCount = jawsBuilt.triCount;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glBaseEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, jawsBuilt.edgeData, gl.STATIC_DRAW);
        this._glBaseEdgeCount = jawsBuilt.edgeCount;
        this._glBaseKey = jawsKey;
      }
    } else if (this._glBaseVertexCount !== 0 || this._glBaseEdgeCount !== 0) {
      this._glBaseVertexCount = 0;
      this._glBaseEdgeCount = 0;
      this._glBaseKey = '';
    }

    // Animated 3D Tailstock Live Center + Bearing Collar + Cylindrical Quill + Cast Body
    if (ts) {
      const spinBucket = ts.engaged && ts.spindleRunning ? Math.round((ts.spinAngle || 0) * 18) : 0;
      const tsKey = [
        'lathe3d_ts',
        this.setupIdx,
        this.theme,
        ts.tipZ.toFixed(2),
        ts.coneLen.toFixed(1),
        ts.bodyFrontZ.toFixed(1),
        ts.engaged ? '1' : '0',
        ts.isColliding ? '1' : '0',
        spinBucket,
      ].join(':');
      if (this._glFixtureKey !== tsKey) {
        const tsBuilt = buildLathe3DTailstockMesh(ts, this.theme);
        const gl = this.gl;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glFixtureVbo);
        gl.bufferData(gl.ARRAY_BUFFER, tsBuilt.triData, gl.STATIC_DRAW);
        this._glFixtureVertexCount = tsBuilt.triCount;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glFixtureEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, tsBuilt.edgeData, gl.STATIC_DRAW);
        this._glFixtureEdgeCount = tsBuilt.edgeCount;
        this._glFixtureKey = tsKey;
      }
    } else if (this._glFixtureVertexCount !== 0 || this._glFixtureEdgeCount !== 0) {
      this._glFixtureVertexCount = 0;
      this._glFixtureEdgeCount = 0;
      this._glFixtureKey = '';
    }

    const showLatheTs = this.showFixtures && Boolean(ts);
    const showLatheTool = Boolean(activeSeg && activeSeg.kind !== 'tailstock_engage' && activeSeg.kind !== 'tailstock_retract' && activeSeg.kind !== 'pause');
    const activeLatheToolInfo = showLatheTool ? setup.tools?.[activeSeg.tool_name] : null;
    const activeLatheTip3D = showLatheTool
      ? (() => {
        const rawR = Math.abs(toolPos[0]);
        const tType = (activeLatheToolInfo?.tool_type || '').toLowerCase();
        const opKind = (activeSeg?.op_kind || '').toLowerCase();
        const isUDrill = tType === 'u_drill' || tType === 'indexable_drill';
        const isEccentricBore = isUDrill && (opKind === 'bore_rough' || opKind === 'bore_finish');
        const isCenterlineDrill = isCenterlineLatheTool(tType) || tType === 'drill';
        let axisR = rawR;
        if (isEccentricBore) {
          const toolR = Math.max(0, (activeLatheToolInfo?.dia_mm || 20) * 0.5);
          axisR = rawR >= toolR ? (rawR - toolR) : rawR;
        } else if (isCenterlineDrill && rawR < 0.5) {
          axisR = 0;
        }
        return [toolPos[2], 0, axisR];
      })()
      : null;
    let latheGlTool = null;
    if (showLatheTool && this.gl) {
      const tInfo = activeLatheToolInfo;
      const tip3D = activeLatheTip3D;
      const lToolKey = `l3d:${this.setupIdx}:${this.theme}:${activeSeg.tool_name || ''}:${tInfo?.tool_type || ''}:${tInfo?.dia_mm ?? ''}:${tInfo?.width_mm ?? ''}:${tInfo?.nose_rad_mm ?? ''}:${tInfo?.corner_rad_mm ?? ''}:${tInfo?.reach_mm ?? ''}:${tInfo?.angle_deg ?? ''}:${activeSeg.kind || ''}:${activeSeg.collision ? 1 : 0}:${tip3D[0].toFixed(3)},${tip3D[2].toFixed(3)}`;
      latheGlTool = this._uploadGlToolMesh(lToolKey, () => buildLatheToolWebGLMesh(tip3D, tInfo, activeSeg, {
        isDark,
        spindleDir: [1, 0, 0],
        radialDir: [0, 0, 1],
        tangentialDir: [0, 1, 0],
      }));
    }
    const ov = useUStepTargetLathe
      ? { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.28 }
      : this._prepareTargetCadOverlay(true);
    this._drawGlScene(
      { cx, cy, cz, cosY, sinY, cosP, sinP, W, H, centerX, centerY, scale, span },
      this._glVbo, this._glVertexCount,
      this._glEdgeVbo, this._glEdgeCount,
      showLatheTs ? this._glFixtureVbo : null, showLatheTs ? this._glFixtureVertexCount : 0,
      showLatheTs ? this._glFixtureEdgeVbo : null, showLatheTs ? this._glFixtureEdgeCount : 0,
      showLatheJaws ? this._glBaseVbo : null, showLatheJaws ? this._glBaseVertexCount : 0,
      showLatheJaws ? this._glBaseEdgeVbo : null, showLatheJaws ? this._glBaseEdgeCount : 0,
      ov.triVbo, ov.triCount, ov.edgeVbo, ov.edgeCount, ov.alpha,
      latheGlTool,
      useUStepTargetLathe
    );

    // 3D Lathe Toolpath overlay in the cutaway plane (y = 0, z = +r -> upper cutaway edge!)
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    const lathe3DRefFocusDim = Boolean(this._focusedRefAxis && this._effectiveShowDatums() && setup?.referencing?.axes?.length);
    const isCompare = this.simSource === 'compare' && Boolean(this.gcodeSimulation);
    const showAnyPaths = this.showToolpaths || this.showRapids;
    const hasColls = (this.simulation?.collisions?.length || 0) > 0;
    if (showAnyPaths || hasColls) {
      const opGroups = showAnyPaths ? this._getSegmentOpGroups(segs) : null;
      const vis = showAnyPaths ? this._getVisibleToolpathRange(segs, opGroups) : null;
      ctx.save();
      if (isCompare && showAnyPaths) {
        const planSetup = this._getPlanSetupForActive();
        const planSegs = planSetup?.segments || [];
        const planDrawLimit =
          fullCount >= total
            ? planSegs.length
            : Math.min(planSegs.length, Math.ceil((this.playPos / Math.max(1, total)) * planSegs.length));
        const planScope = this._resolveComparePlanRange(planSegs, vis, fullCount, total);
        const planStart = planScope?.vis ? planScope.vis.startIdx : 0;
        const planEnd = planScope?.vis
          ? (planScope.vis.focused ? planScope.vis.endIdx : Math.min(planScope.vis.endIdx, planDrawLimit))
          : planDrawLimit;
        for (let i = planStart; i < planEnd; i++) {
          const s = planSegs[i];
          if (!this._shouldDrawSegment(s, { isPlanCompare: true })) continue;
          if (planScope?.vis && !this._matchesVisRange(i, s, planScope.opGroups, planScope.vis)) continue;
          ctx.globalAlpha = lathe3DRefFocusDim ? 0.14 : (s.kind === 'rapid' ? 0.22 : 0.42);
          ctx.beginPath();
          if (s.kind === 'rapid') {
            ctx.strokeStyle = isDark ? 'rgba(245, 158, 11, 0.7)' : 'rgba(217, 119, 6, 0.7)';
            ctx.lineWidth = 1.05;
            ctx.setLineDash([4, 4]);
          } else {
            ctx.strokeStyle = isDark ? '#86efac' : '#16a34a';
            ctx.lineWidth = 3.2;
            ctx.setLineDash([]);
          }
          strokeLatheSegment(ctx, (z, r) => project(z, 0, r), s, 1);
          ctx.stroke();
        }
      }
      const loopStart = showAnyPaths && vis ? vis.startIdx : 0;
      const loopEnd = showAnyPaths && vis
        ? (vis.focused ? vis.endIdx : Math.min(vis.endIdx, drawLimit))
        : drawLimit;
      for (let i = loopStart; i < loopEnd; i++) {
        const s = segs[i];
        if (!this._shouldDrawSegment(s)) continue;
        if (showAnyPaths && vis && !s.collision && !this._matchesVisRange(i, s, opGroups, vis)) continue;

        const isCurrent = (!vis || !vis.focused) && i === fullCount && fullCount < total;
        const tEnd = isCurrent ? frac : 1;

        ctx.globalAlpha = (!s.collision && lathe3DRefFocusDim) ? 0.20 : 1.0;
        ctx.beginPath();
        if (s.collision) {
          ctx.strokeStyle = '#ef4444';
          ctx.lineWidth = 2.8;
          ctx.setLineDash([]);
        } else if (s.kind === 'rapid') {
          ctx.strokeStyle = isCompare ? 'rgba(245, 158, 11, 0.50)' : 'rgba(245, 158, 11, 0.65)';
          ctx.lineWidth = 1.1;
          ctx.setLineDash([4, 4]);
        } else if (s.kind === 'drill' || s.kind === 'thread') {
          ctx.strokeStyle = isCompare ? (isDark ? '#38bdf8' : '#0284c7') : '#38bdf8';
          ctx.lineWidth = 1.8;
          ctx.setLineDash([]);
        } else {
          ctx.strokeStyle = isCompare ? (isDark ? '#06b6d4' : '#0891b2') : '#22c55e';
          ctx.lineWidth = 1.75;
          ctx.setLineDash([]);
        }
        strokeLatheSegment(ctx, (z, r) => project(z, 0, r), s, tEnd);
        ctx.stroke();
      }
      if (hasColls && showAnyPaths && vis && vis.scope !== 'setup') {
        ctx.globalAlpha = 1.0;
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
        for (let i = 0; i < drawLimit; i++) {
          if (i >= loopStart && i < loopEnd) continue;
          const s = segs[i];
          if (!s?.collision || s.kind === 'pause' || s.kind === 'tailstock_engage' || s.kind === 'tailstock_retract') continue;
          const tEnd = i === fullCount && fullCount < total ? frac : 1;
          ctx.beginPath();
          strokeLatheSegment(ctx, (z, r) => project(z, 0, r), s, tEnd);
          ctx.stroke();
        }
      }
      ctx.restore();
    }

    // Animated 3D Lathe Tool (2D fallback only when WebGL is unavailable; WebGL renders depth-buffered 3D tool above!)
    if (showLatheTool && !latheGlTool?.triVbo) {
      drawLatheTool3D(ctx, project, scale, activeLatheTip3D, activeLatheToolInfo, activeSeg, {
        isDark,
        spindleDir: [1, 0, 0],
        radialDir: [0, 0, 1],
        tangentialDir: [0, 1, 0],
      });
    }

    // Pulsing red 3D crash markers
    if (this._effectiveShowDatums() && setup?.referencing?.axes?.length) {
      this._drawLathe3DReferencingOverlays(ctx, project, setup, L, isDark);
    }

    if (this.showCollisionLabels) {
      const setupColls = (this.simulation.collisions || []).filter(
        (c) => c.setup_index === setup.setup_index
      );
      for (const c of setupColls) {
        const cr = c.dia != null ? Math.abs(c.dia * 0.5) : Math.abs(c.x || 0);
        const czCoord = c.z || 0;
        const p = project(czCoord, 0, cr);
        this._drawCrashMarker(ctx, W, H, p[0], p[1], c, isDark);
      }

      // Pulsing magenta 3D finished-part gouge markers
      const setupGouges = (this.gouges || []).filter(
        (g) => g.setup_index === setup.setup_index
      );
      for (const g of setupGouges) {
        const pos = g.position_xyz || [0, 0, 0];
        const p = project(pos[2] || 0, 0, Math.abs(pos[0] || 0));
        this._drawGougeMarker(ctx, W, H, p[0], p[1], g, isDark);
      }
    }

    // Pulsing 3D Divergence markers in Compare mode
    if (isCompare) {
      for (const div of this._getSetupDivergences(setup)) {
        const pos = div.position_xyz || [0, 0, 0];
        const p = project(pos[2] || 0, 0, Math.abs(pos[0] || 0));
        this._drawDivergenceMarker(ctx, W, H, p[0], p[1], div, isDark);
      }
    }

    // 3D Red Mismatch Callout Pins when STEP Diff is active
    this._drawStepMismatchPins(ctx, W, H, project, isDark);

    // Declared Program Profile Outlines projected onto the cutaway plane
    this._drawLathe3DProfiles(ctx, W, H, project, setup, isDark);

    // Level 1 & Level 2 3D Lathe Diagnostic Overlays (projected insert wedge, rings, pins)
    this._drawLathe3DDiagnosticOverlays(ctx, W, H, project, setup, isDark);

    // Mini XYZ triad (showing spindle Z axis along horizontal X, radial X along vertical Z)
    const triadX = this._mobileMode ? 32 : 42;
    const triadY = this._mobileMode
      ? (this._mobilePinLegend ? H - 102 : H - 40)
      : ((this.showProfiles && setup?.profiles?.length > 0) ? H - 104 : H - 62);
    this._drawAxesTriad(ctx, triadX, triadY, cosY, sinY, cosP, sinP, true, this._mobileMode ? this._activeWorkOffsetLabel(setup) : '');

    // Interactive Measure Tool overlay
    const exactLatheMeasure = exactLathe?.frame || null;
    this._measure?.drawOverlay(ctx, {
      kind: 'lathe3d',
      W, H, isDark,
      cam: { cx, cy, cz, cosY, sinY, cosP, sinP, centerX, centerY, scale },
      project,
      L, od, id,
      showFixtures: this.showFixtures,
      ts,
      exactTriData: exactLatheMeasure?.triData || null,
      exactTriVertCount: exactLatheMeasure ? exactLatheMeasure.triCount * 3 : 0,
      exactEdgeData: exactLatheMeasure?.edgeData || null,
      exactEdgeCount: exactLatheMeasure ? exactLatheMeasure.edgeCount * 2 : 0,
      exactFeatures: exactLatheMeasure?.features || (this._exactFrameSetupIdx === this.setupIdx ? this._exactFrame?.features : null) || null,
      exactFrameKeyObj: exactLatheMeasure || null,
    });
  }

  /* ===== 5-AXIS VOLUMETRIC MILLING: BIT-PACKED 3D VOXEL DECODING & WEBGL RENDERER ===== */

  _getDecodedMill5CadMesh(cadMesh, theme) {
    if (!cadMesh) return null;
    let byTheme = this._decodedMill5CadCache.get(cadMesh);
    if (!byTheme) {
      byTheme = {};
      this._decodedMill5CadCache.set(cadMesh, byTheme);
    }
    if (!byTheme[theme]) {
      byTheme[theme] = decodeMill5CadMesh(cadMesh, theme);
    }
    return byTheme[theme];
  }

  _selectMill5CadMesh(cad, fullCount, totalSegs) {
    if (!cad) return { mesh: null, tag: 'none' };
    if (fullCount <= 0 && cad.initial_mesh) {
      return { mesh: cad.initial_mesh, tag: 'init' };
    }
    if (fullCount >= totalSegs && cad.final_mesh) {
      return { mesh: cad.final_mesh, tag: 'final' };
    }
    const steps = Array.isArray(cad.step_meshes) ? cad.step_meshes : [];
    let best = null;
    let bestTag = 'init';
    for (let i = 0; i < steps.length; i++) {
      const sm = steps[i];
      if (sm && sm.mesh && (sm.after_segment ?? 0) <= fullCount) {
        best = sm.mesh;
        bestTag = `step_${sm.step_index ?? i}_${sm.after_segment ?? 0}`;
      }
    }
    if (best) return { mesh: best, tag: bestTag };
    if (cad.initial_mesh) return { mesh: cad.initial_mesh, tag: 'init' };
    // Safety invariant: NEVER flash/bleed the finished-part mesh when at an earlier segment!
    return { mesh: null, tag: 'raw_stock' };
  }

  _getDecodedMill5Voxels(M5) {
    let cached = this._decodedMill5Cache.get(M5);
    if (cached) return cached;
    const initial = decodeVoxelGrid(M5.initial_voxels_b64);
    const final = decodeVoxelGrid(M5.final_voxels_b64);
    const snapshots = (M5.step_snapshots || []).map((sn) => ({
      step_index: sn.step_index,
      step_title: sn.step_title,
      after_segment: sn.after_segment,
      voxels: decodeVoxelGrid(sn.voxels_b64),
    }));
    cached = { initial, final, snapshots };
    this._decodedMill5Cache.set(M5, cached);
    return cached;
  }

  _getMill5VoxelsAt(setup, segCount) {
    const M5 = setup.mill5;
    const decoded = this._getDecodedMill5Voxels(M5);
    const segs = setup.segments || [];
    if (segCount <= 0) return decoded.initial;
    if (segCount >= segs.length) return decoded.final;

    const cacheKey = `mill5:${this.simSource}:${this.setupIdx}:${M5.nx}x${M5.ny}x${M5.nz}:${segCount}`;
    if (this._carveCacheKey === cacheKey && this._carveCacheData) {
      return this._carveCacheData;
    }

    let baseIdx = 0;
    let baseBytes = decoded.initial;
    for (const snap of decoded.snapshots) {
      if (snap.after_segment <= segCount && snap.after_segment > baseIdx && snap.voxels) {
        baseIdx = snap.after_segment;
        baseBytes = snap.voxels;
      }
    }

    if (!baseBytes || baseIdx === segCount) {
      this._carveCacheKey = cacheKey;
      this._carveCacheData = baseBytes;
      return baseBytes;
    }

    // Progressive intra-step 3D oriented-cutter voxel carving from baseIdx -> segCount
    const bytes = new Uint8Array(baseBytes);
    const nx = M5.nx, ny = M5.ny, nz = M5.nz;
    const [xMin, yMin, zMin] = M5.stock_min;
    const [xMax, yMax, zMax] = M5.stock_max;
    const dx = (xMax - xMin) / nx;
    const dy = (yMax - yMin) / ny;
    const dz = (zMax - zMin) / nz;
    const minCell = Math.max(0.25, Math.min(dx, dy, dz));
    const strideZ = nx * ny;

    for (let i = baseIdx; i < Math.min(segCount, segs.length); i++) {
      const s = segs[i];
      if (s.kind === 'rapid' || s.kind === 'pause' || s.kind === 'probe') continue;
      const tInfo = setup.tools?.[s.tool_name];
      const dia = tInfo?.dia_mm || 8;
      const r = dia * 0.5;
      const r2 = r * r;
      const fluteLen = tInfo?.flute_len_mm || Math.min(28, dia * 3.0);
      const tType = tInfo?.tool_type || 'flat_end_mill';

      const [x0, y0, z0] = s.from;
      const [x1, y1, z1] = s.to;
      const a0 = s.from_tool_axis || s.tool_axis || [0, 0, 1];
      const a1 = s.tool_axis || a0;

      const segLen = Math.hypot(x1 - x0, y1 - y0, z1 - z0);
      const nSteps = Math.max(1, Math.min(48, Math.ceil(segLen / (minCell * 0.75))));

      for (let st = 0; st <= nSteps; st++) {
        const t = nSteps > 0 ? st / nSteps : 1;
        const px = lerp(x0, x1, t);
        const py = lerp(y0, y1, t);
        const pz = lerp(z0, z1, t);

        let ax = lerp(a0[0], a1[0], t);
        let ay = lerp(a0[1], a1[1], t);
        let az = lerp(a0[2], a1[2], t);
        const aLen = Math.hypot(ax, ay, az) || 1;
        ax /= aLen; ay /= aLen; az /= aLen;

        // Tight 3D bounding box of oriented tool cylinder [P .. P + fluteLen*A] padded by r
        const qx = px + ax * fluteLen;
        const qy = py + ay * fluteLen;
        const qz = pz + az * fluteLen;
        const ix0 = clamp(Math.floor((Math.min(px, qx) - r - xMin) / dx), 0, nx - 1);
        const ix1 = clamp(Math.ceil((Math.max(px, qx) + r - xMin) / dx), 0, nx - 1);
        const iy0 = clamp(Math.floor((Math.min(py, qy) - r - yMin) / dy), 0, ny - 1);
        const iy1 = clamp(Math.ceil((Math.max(py, qy) + r - yMin) / dy), 0, ny - 1);
        const iz0 = clamp(Math.floor((Math.min(pz, qz) - r - zMin) / dz), 0, nz - 1);
        const iz1 = clamp(Math.ceil((Math.max(pz, qz) + r - zMin) / dz), 0, nz - 1);

        for (let iz = iz0; iz <= iz1; iz++) {
          const vz = zMin + (iz + 0.5) * dz - pz;
          const zOff = iz * strideZ;
          for (let iy = iy0; iy <= iy1; iy++) {
            const vy = yMin + (iy + 0.5) * dy - py;
            const rowOff = zOff + iy * nx;
            for (let ix = ix0; ix <= ix1; ix++) {
              const idx = rowOff + ix;
              const bIdx = idx >> 3;
              const mask = 1 << (idx & 7);
              if ((bytes[bIdx] & mask) === 0) continue;

              const vx = xMin + (ix + 0.5) * dx - px;
              const h = vx * ax + vy * ay + vz * az;
              if (h < -minCell * 0.25 || h > fluteLen) continue;

              const d2 = vx * vx + vy * vy + vz * vz - h * h;
              if (d2 > r2) continue;

              let minH = 0;
              if (tType === 'ball_end_mill') {
                minH = r - Math.sqrt(Math.max(0, r2 - d2));
              } else if (tType === 'twist_drill') {
                minH = Math.sqrt(Math.max(0, d2)) * 0.6009;
              } else if (tType === 'chamfer_mill' || tType === 'spot_drill' || tType === 'countersink') {
                minH = Math.sqrt(Math.max(0, d2));
              }
              if (h >= minH - minCell * 0.15) {
                bytes[bIdx] &= ~mask;
              }
            }
          }
        }
      }
    }

    this._carveCacheKey = cacheKey;
    this._carveCacheData = bytes;
    return bytes;
  }

  _renderMill5D(ctx, W, H, setup, isDark, useWebGL) {
    const M5 = setup.mill5;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    const [xMin, yMin, zMin] = M5.stock_min;
    const [xMax, yMax, zMax] = M5.stock_max;
    const fx = M5.fixture || {};
    const kin = M5.kinematics || 'trunnion_ac';
    const isIntegrex = kin === 'integrex_mill_turn_bc';
    const isMachineView = this.mill5View !== 'part';
    const fxBaseZ = fx.base_z_mm != null ? fx.base_z_mm : (zMin - 32);
    const platterBot = fxBaseZ - 20;
    const trunDia = fx.trunnion_dia_mm || Math.max(xMax - xMin, yMax - yMin) * 1.5;

    let cx = (xMin + xMax) * 0.5;
    let cy = (yMin + yMax) * 0.5;
    let cz = isMachineView
      ? (fxBaseZ + (zMax - fxBaseZ) * 0.34)
      : (platterBot * 0.38 + zMin * 0.12 + zMax * 0.50);
    let span = Math.max(
      (xMax - xMin) * 1.22,
      (yMax - yMin) * 1.22,
      (zMax - platterBot) * (isMachineView ? 1.32 : 1.12),
      trunDia * (isMachineView ? 1.16 : 0.78),
      75
    );
    const partPivot = isIntegrex ? [0, 0, 0] : [cx, cy, fxBaseZ];

    if (isIntegrex) {
      // Display coords for INTEGREX: X_disp = Z_lathe (Main Chuck left -> Sub-Spindle right), Z_disp = X_lathe (up)
      const jawFaceZ = fx.base_z_mm != null ? fx.base_z_mm : zMin;
      const subJawFaceZ = fx.top_z_mm != null ? fx.top_z_mm : (zMax + 90);
      const gripLen = fx.size_xy?.[1] || 25;
      const hasSub = isMachineView && subJawFaceZ > zMax + 4;
      const zLeft = isMachineView ? (jawFaceZ - gripLen - 55) : (jawFaceZ - gripLen - 25);
      const zRight = hasSub ? (subJawFaceZ + 52) : (zMax + 34);
      cx = (zLeft + zRight) * 0.5;
      cy = 0;
      cz = isMachineView ? 4 : 8;
      span = Math.max((zRight - zLeft) * 0.76, trunDia * (isMachineView ? 1.45 : 1.15), 140);
    }

    let toolPos = [cx, cy, zMax + 30];
    let toolAxis = [0, 0, 1];
    let rotaryDeg = [0, 0, 0];
    let activeWpName = null;

    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = activeSeg.from_dia != null
        ? evalLatheSegmentPoint(activeSeg, t)
        : evalMillSegmentPoint(activeSeg, t);
      const a0 = activeSeg.from_tool_axis || activeSeg.tool_axis || [0, 0, 1];
      const a1 = activeSeg.tool_axis || a0;
      const ax = lerp(a0[0], a1[0], t);
      const ay = lerp(a0[1], a1[1], t);
      const az = lerp(a0[2], a1[2], t);
      const al = Math.hypot(ax, ay, az) || 1;
      toolAxis = [ax / al, ay / al, az / al];

      // Smoothly interpolate rotary angles (A, B, C) across segments during playback & scrubbing
      const rot1 = Array.isArray(activeSeg.rotary_deg) ? activeSeg.rotary_deg : [0, 0, 0];
      const prevSeg = activeIdx > 0 ? segs[activeIdx - 1] : null;
      const rot0 = Array.isArray(prevSeg?.rotary_deg) ? prevSeg.rotary_deg : rot1;
      if (fullCount < total) {
        rotaryDeg = [
          lerp(rot0[0] || 0, rot1[0] || 0, t),
          lerp(rot0[1] || 0, rot1[1] || 0, t),
          lerp(rot0[2] || 0, rot1[2] || 0, t),
        ];
      } else {
        rotaryDeg = [rot1[0] || 0, rot1[1] || 0, rot1[2] || 0];
      }
      activeWpName = activeSeg.work_plane || null;
    }

    // Exact table rotation matrix matching compiler_mill5::work_plane_basis(A, B, C):
    // - Trunnion A/C or B/C: R_table = R_wp(A,B,C)^T -> tilts/spins platter+vise+part so spindle stays strictly +Z
    // - Head-Table B/C: R_table = Rz(-C) -> spins platter+part in C while spindle head tilts in B
    // - Part View: Identity
    const partRot = buildTableRotMat3(
      this.mill5View,
      kin,
      rotaryDeg[0],
      rotaryDeg[1],
      rotaryDeg[2]
    );

    this._updateHud(setup, activeSeg, toolPos, total, {
      rotary: rotaryDeg,
      workPlane: activeWpName,
    });

    const cosY = Math.cos(this.yaw);
    const sinY = Math.sin(this.yaw);
    const cosP = Math.cos(this.pitch);
    const sinP = Math.sin(this.pitch);
    const scale = (Math.min(W, H) * 0.62 / span) * this.millZoom;
    const centerX = W * 0.5 + this.millPanX;
    const centerY = H * 0.54 + this.millPanY;

    // Project a point already in MACHINE frame
    const project = (x, y, z) => {
      const rx = x - cx;
      const ry = y - cy;
      const rz = z - cz;
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      const y2 = y1 * sinP + rz * cosP;
      const depth = y1 * cosP - rz * sinP;
      return [centerX + x1 * scale, centerY - y2 * scale, depth];
    };

    // Project a point in WORKPIECE frame (rotated with the physical table/spindle around partPivot)
    const projectPart = (x, y, z) => {
      if (!isMachineView && !isIntegrex) return project(x, y, z);
      const mp = transformPointMat3(partRot, partPivot, x, y, z);
      return project(mp[0], mp[1], mp[2]);
    };

    // Always keep pristine smooth CAD solid rendering when M5.cad is present —
    // never drop back into blocky voxels mid-cut or while paused/scrubbing.
    const useProgressiveM5MidCut = false;
    const exactM5Early = this._getActiveExactRenderFrame(this.setupIdx);
    const hasVoxelBytes = Boolean(M5.initial_voxels_b64 && M5.nx > 0 && M5.ny > 0 && M5.nz > 0);
    const useMill5Cad = Boolean(M5.cad && this.mill5Mode === 'cad' && !useProgressiveM5MidCut);
    const useRawStockM5 = Boolean(!exactM5Early && !useMill5Cad && !hasVoxelBytes);
    const decoded = (exactM5Early || useMill5Cad || useRawStockM5) ? null : this._getDecodedMill5Voxels(M5);
    const curVoxels = (exactM5Early || useMill5Cad || useRawStockM5) ? null : this._getMill5VoxelsAt(setup, fullCount);

    // Compute 5-axis / INTEGREX tool tip & orientation in machine frame upfront so WebGL renders it in the shared Z-buffer!
    let tipMachine = null;
    let axisMachine = null;
    let m5ToolInfo = null;
    let m5GlTool = null;
    if (activeSeg && activeSeg.kind !== 'pause') {
      m5ToolInfo = setup.tools?.[activeSeg.tool_name];
      tipMachine = (isMachineView || isIntegrex)
        ? transformPointMat3(partRot, partPivot, toolPos[0], toolPos[1], toolPos[2])
        : toolPos;
      axisMachine = toolAxis;
      if (isIntegrex) {
        const tv = transformVecMat3(partRot, toolAxis[0], toolAxis[1], toolAxis[2]);
        const tl = Math.hypot(tv[0], tv[1], tv[2]) || 1;
        axisMachine = [tv[0] / tl, tv[1] / tl, tv[2] / tl];
      } else if (isMachineView) {
        if (kin === 'head_table_bc') {
          const tv = transformVecMat3(partRot, toolAxis[0], toolAxis[1], toolAxis[2]);
          const tl = Math.hypot(tv[0], tv[1], tv[2]) || 1;
          axisMachine = [tv[0] / tl, tv[1] / tl, tv[2] / tl];
        } else {
          // Physical trunnion machine: spindle axis is strictly vertical machine +Z!
          axisMachine = [0, 0, 1];
        }
      }
    }

    // 1. Hardware WebGL Exact Solid (+ Crisp Crease Edges) or Legacy Fallback
    //    + Rotating Platter/Vise + Stationary Cradle/Bed
    const exactM5 = exactM5Early || this._getActiveExactRenderFrame(this.setupIdx);
    const useExactM5 = Boolean(exactM5 && exactM5.frame.triCount > 0);
    const useUStepTarget = Boolean(this._uStepAlignedBuf?.triCount > 0 && this._uStepMode === 'target');
    const useUStepHeatmap = Boolean(
      this._uStepDiffResult?.heatmapTriData &&
      (this._uStepMode === 'heatmap' || this._uStepMode === 'both') &&
      useExactM5
    );
    if (useWebGL && this.gl && (useUStepTarget || useExactM5 || useMill5Cad || curVoxels || useRawStockM5)) {
      const gl = this.gl;
      if (useUStepTarget) {
        const meshKey = `ustep_target_solid:${this._uStepName}:${this._uStepAlignKey()}:${this.theme}`;
        if (this._glMeshKey !== meshKey) {
          const solidBuf = buildAlignedTargetBuffers(this._uStepMesh, this._uStepAlign, {
            faceColor: isDark ? [0.75, 0.78, 0.82] : [0.64, 0.67, 0.71],
            edgeColor: isDark ? [0.06, 0.07, 0.10] : [0.08, 0.10, 0.13],
          });
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, solidBuf.triData, gl.STATIC_DRAW);
          this._glVertexCount = solidBuf.triCount * 3;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, solidBuf.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = solidBuf.edgeCount * 2;
          this._glMeshKey = meshKey;
        }
      } else if (useUStepHeatmap) {
        const f = exactM5.frame;
        const d = this._uStepDiffResult;
        const meshKey = `ustep_hm:${exactM5.key}:${this._uStepTolMm}:${this._uStepAlignKey()}:${d.rmsMm.toFixed(3)}:${this.theme}`;
        if (this._glMeshKey !== meshKey) {
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, d.heatmapTriData, gl.STATIC_DRAW);
          this._glVertexCount = d.triCount * 3;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, f.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = f.edgeCount * 2;
          this._glMeshKey = meshKey;
        }
      } else if (useExactM5) {
        const f = exactM5.frame;
        const selKey = this._selectedOpId > 0 ? `:sel${this._selectedOpId}:${this._selectedPatchMode}:${this._selectedPatchSet?.size || 0}` : '';
        const meshKey = `exact_m5:${exactM5.key}:${this.theme}${selKey}`;
        if (this._glMeshKey !== meshKey) {
          const uploadTri = this._selectedOpId > 0 && f.triOpIds
            ? this._applySelectedTintToTriData(f.triData, f.triOpIds)
            : f.triData;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, uploadTri, gl.STATIC_DRAW);
          this._glVertexCount = f.triCount * 3;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, f.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = f.edgeCount * 2;
          this._glMeshKey = meshKey;
        }
      } else if (useRawStockM5 || (useMill5Cad && !this._selectMill5CadMesh(M5.cad, fullCount, total).mesh)) {
        const meshKey = `raw_m5:${this.setupIdx}:${this.theme}:${M5.stock_form || 'block'}:${(M5.stock_min || []).join(',')}:${(M5.stock_max || []).join(',')}`;
        if (this._glMeshKey !== meshKey) {
          const built = buildRawStockPreviewMesh(M5, this.theme);
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.triData, gl.STATIC_DRAW);
          this._glVertexCount = built.triCount;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = built.edgeCount;
          this._glMeshKey = meshKey;
        }
      } else if (useMill5Cad) {
        const picked = this._selectMill5CadMesh(M5.cad, fullCount, total);
        const cadMesh = picked.mesh;
        const meshKey = `m5cad:${this.simSource}:${this.setupIdx}:${picked.tag}:${this.theme}:${cadMesh?.tri_count || 0}:${cadMesh?.edge_count || 0}:${cadMesh?.pos_f32_b64 ? cadMesh.pos_f32_b64.slice(0, 14) : ''}`;
        if (this._glMeshKey !== meshKey) {
          const built = this._getDecodedMill5CadMesh(cadMesh, this.theme);
          if (built && built.triCount > 0) {
            gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
            gl.bufferData(gl.ARRAY_BUFFER, built.triData, gl.STATIC_DRAW);
            this._glVertexCount = built.triCount;
            gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
            gl.bufferData(gl.ARRAY_BUFFER, built.edgeData, gl.STATIC_DRAW);
            this._glEdgeCount = built.edgeCount;
          } else {
            this._glVertexCount = 0;
            this._glEdgeCount = 0;
          }
          this._glMeshKey = meshKey;
        }
      } else {
        const meshKey = `m5:${this.simSource}:${this.setupIdx}:${M5.nx}x${M5.ny}x${M5.nz}:${fullCount}:${this.theme}:${M5.final_voxels_b64 ? M5.final_voxels_b64.slice(0, 16) : ''}`;
        if (this._glMeshKey !== meshKey) {
          const built = buildVoxel5AxisMesh(curVoxels, decoded.initial, M5, this.theme);
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.triData, gl.STATIC_DRAW);
          this._glVertexCount = built.triCount;
          this._glEdgeCount = 0;
          this._glMeshKey = meshKey;
        }
      }

      const fixtureKey = [
        'm5fx',
        this.setupIdx,
        this.theme,
        kin,
        fx.fixture_type || '',
        fx.base_z_mm ?? '',
        fx.top_z_mm ?? '',
        fx.trunnion_dia_mm ?? '',
        M5.stock_min.join(','),
        M5.stock_max.join(','),
      ].join('|');
      if (this._glFixtureKey !== fixtureKey) {
        const fxBuilt = buildMill5FixtureMesh(M5, this.theme);
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glFixtureVbo);
        gl.bufferData(gl.ARRAY_BUFFER, fxBuilt.triData, gl.STATIC_DRAW);
        this._glFixtureVertexCount = fxBuilt.triCount;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glFixtureEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, fxBuilt.edgeData, gl.STATIC_DRAW);
        this._glFixtureEdgeCount = fxBuilt.edgeCount;
        this._glFixtureKey = fixtureKey;
      }

      const baseKey = isMachineView ? `m5base|${fixtureKey}` : 'none';
      if (this._glBaseKey !== baseKey) {
        if (isMachineView) {
          const baseBuilt = buildMill5MachineBaseMesh(M5, this.theme);
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glBaseVbo);
          gl.bufferData(gl.ARRAY_BUFFER, baseBuilt.triData, gl.STATIC_DRAW);
          this._glBaseVertexCount = baseBuilt.triCount;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glBaseEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, baseBuilt.edgeData, gl.STATIC_DRAW);
          this._glBaseEdgeCount = baseBuilt.edgeCount;
        } else {
          this._glBaseVertexCount = 0;
          this._glBaseEdgeCount = 0;
        }
        this._glBaseKey = baseKey;
      }

      if (tipMachine && axisMachine && activeSeg && activeSeg.kind !== 'pause') {
        const m5TKey = `m5t:${this.theme}:${activeSeg.tool_name || ''}:${activeSeg.kind || ''}:${activeSeg.collision ? 1 : 0}:${isMachineView ? 1 : 0}:${isIntegrex ? 1 : 0}:${activeSeg.work_plane || ''}:${tipMachine[0].toFixed(3)},${tipMachine[1].toFixed(3)},${tipMachine[2].toFixed(3)}:${axisMachine[0].toFixed(4)},${axisMachine[1].toFixed(4)},${axisMachine[2].toFixed(4)}`;
        m5GlTool = this._uploadGlToolMesh(m5TKey, () => buildMillingToolWebGLMesh(tipMachine, axisMachine, m5ToolInfo, activeSeg, {
          isDark,
          showSpindleNose: isMachineView,
          isIntegrex,
        }));
      }

      const showM5Fx = this.showFixtures;
      const showM5Base = this.showFixtures && isMachineView;
      const showM5Edges = useUStepTarget || useExactM5 || useMill5Cad;
      const uOv = this._prepareUploadedStepOverlay();
      this._drawGlScene(
        { cx, cy, cz, cosY, sinY, cosP, sinP, W, H, centerX, centerY, scale, span, partRot, partPivot },
        this._glVbo, this._glVertexCount,
        showM5Edges ? this._glEdgeVbo : null, showM5Edges ? this._glEdgeCount : 0,
        showM5Fx ? this._glFixtureVbo : null, showM5Fx ? this._glFixtureVertexCount : 0,
        showM5Fx ? this._glFixtureEdgeVbo : null, showM5Fx ? this._glFixtureEdgeCount : 0,
        showM5Base ? this._glBaseVbo : null, showM5Base ? this._glBaseVertexCount : 0,
        showM5Base ? this._glBaseEdgeVbo : null, showM5Base ? this._glBaseEdgeCount : 0,
        uOv.triVbo, uOv.triCount, uOv.edgeVbo, uOv.edgeCount, uOv.alpha,
        m5GlTool,
        useUStepTarget
      );
    }

    // 2. Raw Stock Wireframe Ghost (rotates with workpiece!)
    if (this.showStockGhost) {
      const ghostStroke = isDark ? 'rgba(148, 163, 184, 0.30)' : 'rgba(71, 85, 105, 0.32)';
      if (M5.stock_form === 'cylinder' || M5.stock_form === 'tube' || M5.stock_form === 'mill_turn_bar' || M5.stock_form === 'mill_turn_tube' || M5.stock_form === 'mill_turn_hex_bar') {
        const rOut = Math.max(xMax - xMin, yMax - yMin) * 0.5;
        const scx = (xMin + xMax) * 0.5;
        const scy = (yMin + yMax) * 0.5;
        ctx.save();
        ctx.strokeStyle = ghostStroke;
        ctx.setLineDash([4, 4]);
        ctx.lineWidth = 1;
        for (const zRing of [zMin, zMax]) {
          ctx.beginPath();
          for (let k = 0; k <= 36; k++) {
            const ang = (k / 36) * Math.PI * 2;
            const pt = projectPart(scx + Math.cos(ang) * rOut, scy + Math.sin(ang) * rOut, zRing);
            if (k === 0) ctx.moveTo(pt[0], pt[1]);
            else ctx.lineTo(pt[0], pt[1]);
          }
          ctx.stroke();
        }
        for (let k = 0; k < 4; k++) {
          const ang = (k / 4) * Math.PI * 2;
          const pA = projectPart(scx + Math.cos(ang) * rOut, scy + Math.sin(ang) * rOut, zMin);
          const pB = projectPart(scx + Math.cos(ang) * rOut, scy + Math.sin(ang) * rOut, zMax);
          ctx.beginPath();
          ctx.moveTo(pA[0], pA[1]);
          ctx.lineTo(pB[0], pB[1]);
          ctx.stroke();
        }
        ctx.restore();
      } else {
        this._drawWireBox3D(ctx, projectPart, xMin, xMax, yMin, yMax, zMin, zMax, ghostStroke);
      }
    }

    // 3. 3D 5-Axis Toolpaths (rotates rigidly with workpiece in Machine View!; scoped to Op | Step | Setup; dual Plan + G-Code in Compare mode)
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    const isCompare = this.simSource === 'compare' && Boolean(this.gcodeSimulation);
    const refFocusDim5 = Boolean(this._focusedRefAxis && this._effectiveShowDatums() && setup?.referencing?.axes?.length);
    const showAnyPaths = this.showToolpaths || this.showRapids;
    const hasColls = (this.simulation?.collisions?.length || 0) > 0;
    if (showAnyPaths || hasColls) {
      const opGroups = showAnyPaths ? this._getSegmentOpGroups(segs) : null;
      const vis = showAnyPaths ? this._getVisibleToolpathRange(segs, opGroups) : null;
      ctx.save();
      if (isCompare && showAnyPaths) {
        const planSetup = this._getPlanSetupForActive();
        const planSegs = planSetup?.segments || [];
        const planDrawLimit =
          fullCount >= total
            ? planSegs.length
            : Math.min(planSegs.length, Math.ceil((this.playPos / Math.max(1, total)) * planSegs.length));
        const planScope = this._resolveComparePlanRange(planSegs, vis, fullCount, total);
        const planStart = planScope?.vis ? planScope.vis.startIdx : 0;
        const planEnd = planScope?.vis
          ? (planScope.vis.focused ? planScope.vis.endIdx : Math.min(planScope.vis.endIdx, planDrawLimit))
          : planDrawLimit;
        for (let i = planStart; i < planEnd; i++) {
          const s = planSegs[i];
          if (!this._shouldDrawSegment(s, { isPlanCompare: true })) continue;
          if (planScope?.vis && !this._matchesVisRange(i, s, planScope.opGroups, planScope.vis)) continue;
          ctx.globalAlpha = refFocusDim5 ? 0.14 : (s.kind === 'rapid' ? 0.20 : 0.40);
          ctx.beginPath();
          if (s.kind === 'rapid') {
            ctx.strokeStyle = isDark ? 'rgba(245, 158, 11, 0.7)' : 'rgba(217, 119, 6, 0.7)';
            ctx.lineWidth = 1.05;
            ctx.setLineDash([4, 4]);
          } else {
            ctx.strokeStyle = isDark ? '#86efac' : '#16a34a';
            ctx.lineWidth = 3.2;
            ctx.setLineDash([]);
          }
          if (s.from_dia != null) {
            strokeLatheSegment(ctx, (z, r) => projectPart(r, 0, z), s, 1);
          } else {
            strokeMillSegment(ctx, projectPart, s, 1);
          }
          ctx.stroke();
        }
      }
      const loopStart = showAnyPaths && vis ? vis.startIdx : 0;
      const loopEnd = showAnyPaths && vis
        ? (vis.focused ? vis.endIdx : Math.min(vis.endIdx, drawLimit))
        : drawLimit;
      for (let i = loopStart; i < loopEnd; i++) {
        const s = segs[i];
        if (!this._shouldDrawSegment(s)) continue;
        if (showAnyPaths && vis && !s.collision && !this._matchesVisRange(i, s, opGroups, vis)) continue;

        const isCurrent = (!vis || !vis.focused) && i === fullCount && fullCount < total;
        const tEnd = isCurrent ? frac : 1;

        const isSimul5x = s.op_kind === 'sampled_5axis' || (
          s.from_tool_axis && s.tool_axis &&
          Math.hypot(
            s.tool_axis[0] - s.from_tool_axis[0],
            s.tool_axis[1] - s.from_tool_axis[1],
            s.tool_axis[2] - s.from_tool_axis[2]
          ) > 1e-3
        );

        ctx.globalAlpha = (!s.collision && refFocusDim5) ? 0.18 : 1.0;
        ctx.beginPath();
        if (s.collision) {
          ctx.strokeStyle = '#ef4444';
          ctx.lineWidth = 2.8;
          ctx.setLineDash([]);
        } else if (s.kind === 'rapid') {
          ctx.strokeStyle = isCompare ? 'rgba(245, 158, 11, 0.48)' : 'rgba(245, 158, 11, 0.58)';
          ctx.lineWidth = 1.05;
          ctx.setLineDash([4, 4]);
        } else if (s.kind === 'drill') {
          ctx.strokeStyle = isCompare ? (isDark ? '#38bdf8' : '#0284c7') : '#38bdf8';
          ctx.lineWidth = 1.75;
          ctx.setLineDash([]);
        } else if (isSimul5x) {
          ctx.strokeStyle = isCompare ? (isDark ? '#22d3ee' : '#0e7490') : '#a78bfa';
          ctx.lineWidth = 2.0;
          ctx.setLineDash([]);
        } else {
          ctx.strokeStyle = isCompare ? (isDark ? '#06b6d4' : '#0891b2') : '#22c55e';
          ctx.lineWidth = 1.65;
          ctx.setLineDash([]);
        }
        if (s.from_dia != null) {
          strokeLatheSegment(ctx, (z, r) => projectPart(r, 0, z), s, tEnd);
        } else {
          strokeMillSegment(ctx, projectPart, s, tEnd);
        }
        ctx.stroke();
      }
      if (hasColls && showAnyPaths && vis && vis.scope !== 'setup') {
        ctx.globalAlpha = 1.0;
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
        for (let i = 0; i < drawLimit; i++) {
          if (i >= loopStart && i < loopEnd) continue;
          const s = segs[i];
          if (!s?.collision || s.kind === 'pause') continue;
          const tEnd = i === fullCount && fullCount < total ? frac : 1;
          ctx.beginPath();
          if (s.from_dia != null) {
            strokeLatheSegment(ctx, (z, r) => projectPart(r, 0, z), s, tEnd);
          } else {
            strokeMillSegment(ctx, projectPart, s, tEnd);
          }
          ctx.stroke();
        }
      }
      ctx.restore();
    }

    // 4. Workpiece G54 Origin & Active Tilted 3+2 Work Plane Overlay (rotates with workpiece!)
    if (this._effectiveShowDatums()) {
      const wpRect = this._drawMill5WorkPlaneOverlay(ctx, projectPart, M5, activeWpName, isDark);
      if (setup?.referencing?.axes?.length) {
        this._drawMillReferencingOverlays(ctx, projectPart, M5, setup.referencing, fullCount, isDark, wpRect ? [wpRect] : []);
      }
    }

    // 5. Oriented 3D 5-Axis / INTEGREX B-Axis Head (rendered in WebGL Z-buffer above; 2D fallback + subtle tilt guide here)
    if (tipMachine && axisMachine && activeSeg && activeSeg.kind !== 'pause') {
      if (!m5GlTool?.triVbo) {
        this._drawOrientedTool5Axis(ctx, project, tipMachine, axisMachine, m5ToolInfo, activeSeg, isDark, isMachineView, isIntegrex, scale);
      } else if (Math.abs(axisMachine[2]) < 0.995) {
        // Subtle dashed tilted tool-axis guide in 5-axis mode
        const pTip = project(tipMachine[0], tipMachine[1], tipMachine[2]);
        const pTop = project(tipMachine[0] + 85 * axisMachine[0], tipMachine[1] + 85 * axisMachine[1], tipMachine[2] + 85 * axisMachine[2]);
        ctx.save();
        ctx.strokeStyle = isDark ? 'rgba(56, 189, 248, 0.34)' : 'rgba(2, 132, 199, 0.32)';
        ctx.lineWidth = 1.05;
        ctx.setLineDash([4, 4]);
        ctx.beginPath();
        ctx.moveTo(pTip[0], pTip[1]);
        ctx.lineTo(pTop[0], pTop[1]);
        ctx.stroke();
        ctx.restore();
      }
    }

    // 6. Pulsing Red 3D Crash Markers (rotates with workpiece!)
    if (this.showCollisionLabels) {
      const setupColls = (this.simulation.collisions || []).filter(
        (c) => c.setup_index === setup.setup_index
      );
      for (const c of setupColls) {
        const p = projectPart(c.x || 0, c.y || 0, c.z || 0);
        this._drawCrashMarker(ctx, W, H, p[0], p[1], c, isDark);
      }

      // 6b. Pulsing Magenta 3D Finished-Part Gouge Markers (rotates with workpiece!)
      const setupGouges = (this.gouges || []).filter(
        (g) => g.setup_index === setup.setup_index
      );
      for (const g of setupGouges) {
        const pos = g.position_xyz || [0, 0, 0];
        const p = projectPart(pos[0] || 0, pos[1] || 0, pos[2] || 0);
        this._drawGougeMarker(ctx, W, H, p[0], p[1], g, isDark);
      }
    }

    // 6b1. Pulsing 3D Divergence Markers in Compare mode (rotates with workpiece!)
    if (isCompare) {
      for (const div of this._getSetupDivergences(setup)) {
        const pos = div.position_xyz || [0, 0, 0];
        const p = projectPart(pos[0] || 0, pos[1] || 0, pos[2] || 0);
        this._drawDivergenceMarker(ctx, W, H, p[0], p[1], div, isDark);
      }
    }

    // 6b2. Declared Program Profile & Contour Outlines (rotates with workpiece!)
    this._drawMill3DProfiles(ctx, W, H, projectPart, setup, isDark);

    // 6c. Level 1 & Level 2 Diagnostic Overlays (rotates with workpiece!)
    this._drawMill3DDiagnosticOverlays(ctx, W, H, projectPart, setup, isDark);

    // 7. Mini XYZ Triad (horizontal Z left-to-right & vertical X up for INTEGREX!)
    const triadX5 = this._mobileMode ? 32 : 42;
    const triadY = this._mobileMode
      ? (this._mobilePinLegend ? H - 102 : H - 40)
      : ((this.showProfiles && setup?.profiles?.length > 0) ? H - 104 : H - 62);
    this._drawAxesTriad(ctx, triadX5, triadY, cosY, sinY, cosP, sinP, isIntegrex, this._mobileMode ? this._activeWorkOffsetLabel(setup) : '');

    // 8. Interactive Measure Tool overlay (respects active Machine View vs Part View rotation!)
    let m5CadMeshObj = null;
    let m5CadBuilt = null;
    if (this.showMeasure && useMill5Cad) {
      m5CadMeshObj = this._selectMill5CadMesh(M5.cad, fullCount, total).mesh;
      m5CadBuilt = m5CadMeshObj ? this._getDecodedMill5CadMesh(m5CadMeshObj, this.theme) : null;
    }
    const exactM5Measure = useExactM5 ? exactM5.frame : null;
    this._measure?.drawOverlay(ctx, {
      kind: 'mill5',
      W, H, isDark,
      cam: { cx, cy, cz, cosY, sinY, cosP, sinP, centerX, centerY, scale },
      project,
      projectPart,
      partRot,
      partPivot,
      isMachineView,
      isIntegrex,
      M5,
      curVoxels,
      cadMeshObj: m5CadMeshObj,
      cadTriData: m5CadBuilt?.triData || null,
      cadTriVertCount: m5CadBuilt?.triCount || 0,
      cadEdgeData: m5CadBuilt?.edgeData || null,
      cadEdgeCount: m5CadBuilt?.edgeCount || 0,
      exactTriData: exactM5Measure?.triData || null,
      exactTriVertCount: exactM5Measure ? exactM5Measure.triCount * 3 : 0,
      exactEdgeData: exactM5Measure?.edgeData || null,
      exactEdgeCount: exactM5Measure ? exactM5Measure.edgeCount * 2 : 0,
      exactFeatures: exactM5Measure?.features || (this._exactFrameSetupIdx === this.setupIdx ? this._exactFrame?.features : null) || null,
      exactFrameKeyObj: exactM5Measure || null,
      showFixtures: this.showFixtures,
    });
  }

  /**
   * Render a 3D oriented milling cutter / drill / face mill / probe / turning tool
   * aligned strictly along unit vector `axis = [ax, ay, az]` (tip -> spindle).
   */
  _drawOrientedTool5Axis(ctx, project, tipPos, axis, tInfo, activeSeg, isDark, showSpindleNose = false, isIntegrex = false, scale = 2.0) {
    drawMillingTool3D(ctx, project, tipPos, axis, tInfo, activeSeg, {
      scale,
      isDark,
      showSpindleNose,
      isIntegrex,
      showAxisGuide: true,
      showTcpDot: true,
    });
  }

  _drawMill5WorkPlaneOverlay(ctx, project, M5, activeWpName, isDark) {
    // Workpiece G54 origin triad at (0, 0, 0)
    const p0 = project(0, 0, 0);
    const px = project(8, 0, 0);
    const py = project(0, 8, 0);
    const pz = project(0, 0, 8);
    ctx.save();
    ctx.lineWidth = 1.5;
    ctx.strokeStyle = '#f87171';
    ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(px[0], px[1]); ctx.stroke();
    ctx.strokeStyle = '#4ade80';
    ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(py[0], py[1]); ctx.stroke();
    ctx.strokeStyle = '#38bdf8';
    ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(pz[0], pz[1]); ctx.stroke();
    ctx.restore();

    if (!activeWpName || !Array.isArray(M5.work_planes)) return;
    const wp = M5.work_planes.find((w) => w.name === activeWpName);
    if (!wp || !Array.isArray(wp.origin) || !Array.isArray(wp.axis)) return;

    const [ox, oy, oz] = wp.origin;
    let [ax, ay, az] = wp.axis;
    const al = Math.hypot(ax, ay, az) || 1;
    ax /= al; ay /= al; az /= al;

    let rx = 0, ry = 0, rz = 1;
    if (Math.abs(az) > 0.9) { rx = 1; ry = 0; rz = 0; }
    let ux = ry * az - rz * ay, uy = rz * ax - rx * az, uz = rx * ay - ry * ax;
    const ul = Math.hypot(ux, uy, uz) || 1;
    ux /= ul; uy /= ul; uz /= ul;
    const vx = ay * uz - az * uy, vy = az * ux - ax * uz, vz = ax * uy - ay * ux;

    // Translucent violet 3+2 tilted plane indicator frame at wp.origin
    const hs = 11;
    const c0 = project(ox + (-ux - vx) * hs, oy + (-uy - vy) * hs, oz + (-uz - vz) * hs);
    const c1 = project(ox + (ux - vx) * hs, oy + (uy - vy) * hs, oz + (uz - vz) * hs);
    const c2 = project(ox + (ux + vx) * hs, oy + (uy + vy) * hs, oz + (uz + vz) * hs);
    const c3 = project(ox + (-ux + vx) * hs, oy + (-uy + vy) * hs, oz + (-uz + vz) * hs);
    const po = project(ox, oy, oz);
    const pn = project(ox + ax * 14, oy + ay * 14, oz + az * 14);

    ctx.save();
    ctx.fillStyle = isDark ? 'rgba(139, 92, 246, 0.14)' : 'rgba(124, 58, 237, 0.12)';
    ctx.strokeStyle = isDark ? 'rgba(167, 139, 250, 0.85)' : 'rgba(109, 40, 217, 0.85)';
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    ctx.moveTo(c0[0], c0[1]); ctx.lineTo(c1[0], c1[1]); ctx.lineTo(c2[0], c2[1]); ctx.lineTo(c3[0], c3[1]);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Outward tilted plane normal arrow
    ctx.strokeStyle = '#c084fc';
    ctx.lineWidth = 2.0;
    ctx.beginPath();
    ctx.moveTo(po[0], po[1]);
    ctx.lineTo(pn[0], pn[1]);
    ctx.stroke();
    ctx.fillStyle = '#c084fc';
    ctx.beginPath();
    ctx.arc(pn[0], pn[1], 3.0, 0, Math.PI * 2);
    ctx.fill();
    ctx.restore();

    const kin = M5.kinematics || 'trunnion_ac';
    const angTag = (kin === 'trunnion_bc' || kin === 'head_table_bc' || kin === 'integrex_mill_turn_bc' || Math.abs(wp.tilt_b_deg || 0) > 0.01)
      ? `B${Number(wp.tilt_b_deg || 0).toFixed(0)}° C${Number(wp.rotate_c_deg || 0).toFixed(0)}°`
      : `A${Number(wp.tilt_a_deg || 0).toFixed(0)}° C${Number(wp.rotate_c_deg || 0).toFixed(0)}°`;
    return this._drawDatumPill(ctx, pn[0], pn[1], `${wp.name} (${angTag})`, isDark ? '#c084fc' : '#6d28d9', isDark);
  }

  /* ===== 3-AXIS MILLING: HARDWARE WEBGL EXACT CAD / VOXEL SOLID + 2D OVERLAY ===== */

  _renderMill3D(ctx, W, H, setup, isDark, useWebGL) {
    const M = setup.mill;
    const segs = setup.segments || [];
    const total = segs.length;

    const fullCount = Math.floor(this.playPos);
    const fxCount = this._effectiveFixtureCount(setup, fullCount);
    const frac = this.playPos - fullCount;
    const activeIdx = total > 0 ? clamp(fullCount < total ? fullCount : total - 1, 0, total - 1) : -1;
    const activeSeg = activeIdx >= 0 ? segs[activeIdx] : null;

    const [xMin, yMin, zMin] = M.stock_min;
    const [xMax, yMax, zMax] = M.stock_max;
    const cx = (xMin + xMax) * 0.5;
    const cy = (yMin + yMax) * 0.5;
    const cz = (zMin + zMax) * 0.5;
    const span = Math.max(xMax - xMin, yMax - yMin, zMax - zMin, 40);

    let toolPos = [cx, cy, zMax + 25];
    if (activeSeg) {
      const t = fullCount < total ? frac : 1;
      toolPos = evalMillSegmentPoint(activeSeg, t);
    }

    this._updateHud(setup, activeSeg, toolPos, total);

    const cosY = Math.cos(this.yaw);
    const sinY = Math.sin(this.yaw);
    const cosP = Math.cos(this.pitch);
    const sinP = Math.sin(this.pitch);
    const scale = (Math.min(W, H) * 0.64 / span) * this.millZoom;
    const centerX = W * 0.5 + this.millPanX;
    const centerY = H * 0.54 + this.millPanY;

    const project = (x, y, z) => {
      const rx = x - cx;
      const ry = y - cy;
      const rz = z - cz;
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      const y2 = y1 * sinP + rz * cosP;
      const depth = y1 * cosP - rz * sinP;
      return [centerX + x1 * scale, centerY - y2 * scale, depth];
    };

    const activeCompareHeatmap =
      this.simSource === 'compare' && this.showCompareHeatmap
        ? this._getCompareHeatmapData(setup)
        : null;
    const activeMillDiff =
      !activeCompareHeatmap &&
      this.showStepDiff &&
      (this.stepDeviation?.setupIdx ?? 0) === this.setupIdx &&
      this.stepDeviation?.available
        ? this.stepDeviation.millCellStatus
        : null;
    const {
      useVolumetric3D,
      useCadSolid,
      useAnalytical2D,
      actualMillEngine,
    } = selectMill3RenderEngine({
      useWebGL,
      renderMode: this.renderMode,
      playing: this.playing,
      setupIndex: setup.setup_index,
      M,
      fullCount,
      frac,
      total,
      activeMillDiff,
      activeCompareHeatmap,
    });

    // Synchronize the calm physical readout badge
    const isRevolvedStock = Boolean(M?.cad?.stock_form === 'revolved');
    const exactM3 =
      !activeCompareHeatmap && !(useVolumetric3D && isRevolvedStock)
        ? this._getActiveExactRenderFrame(this.setupIdx)
        : null;
    const useExactM3 = Boolean(useWebGL && this.gl && exactM3 && exactM3.frame.triCount > 0);
    const effectiveEngine = useExactM3 ? 'exact_3d' : actualMillEngine;
    if (this._activeMillEngine !== effectiveEngine) {
      this._activeMillEngine = effectiveEngine;
      this._syncExactReadoutBadge();
    }

    // Adaptive mesh-carve bucket cadence during high-speed playback if EMA frame time > 20ms:
    // keeps camera orbit/pan/zoom & 3D tool tip silky smooth at 60fps.
    const highSpeedPlayback = Boolean(this.playing && fullCount < total && this.speed >= 16);
    const frameBudgetExceeded = Boolean(this.playing && fullCount < total && this._emaFrameMs > 20);
    let fracSteps = 10;
    if (highSpeedPlayback) {
      fracSteps = this._emaFrameMs > 20 ? 1 : 2;
    } else if (frameBudgetExceeded) {
      fracSteps = this._emaFrameMs > 28 ? 2 : 5;
    }
    const fracBucket =
      frac > 0.02 && fullCount < total && fracSteps > 1
        ? Math.min(fracSteps, Math.round(frac * fracSteps))
        : 0;
    const effectiveFrac = fracSteps > 1 ? fracBucket / fracSteps : 0;

    let deferTileMeshUpdate = false;
    if (highSpeedPlayback && this._emaFrameMs > 20 && this._glUseTiles && this._lastRenderedHeights) {
      const skipEvery = this._emaFrameMs > 36 ? 3 : 2;
      this._carveFrameSkipCounter = (this._carveFrameSkipCounter + 1) % skipEvery;
      if (this._carveFrameSkipCounter !== 0) {
        deferTileMeshUpdate = true;
      }
    } else {
      this._carveFrameSkipCounter = 0;
    }

    const hasMillHeightGrid = Boolean(M && (M.initial_z_b64 || M.initial_z) && M.nx > 0 && M.ny > 0);
    const useRawStockM3 = Boolean(!useExactM3 && !useVolumetric3D && !useCadSolid && !useAnalytical2D && !hasMillHeightGrid);
    const heights =
      useExactM3 || useVolumetric3D || useCadSolid || useAnalytical2D || useRawStockM3
        ? null
        : activeCompareHeatmap
          ? activeCompareHeatmap.gcodeHeights
          : deferTileMeshUpdate
            ? this._lastRenderedHeights
            : this._getMillHeightsAt(setup, fullCount, effectiveFrac);
    if (heights) this._lastRenderedHeights = heights;

    const showMillTool = Boolean(
      activeSeg &&
      activeSeg.kind !== 'pause' &&
      (this.showToolpaths || this.showRapids || this.playing || activeSeg.collision || activeSeg.kind === 'probe' || fullCount < total)
    );
    let millGlTool = null;

    const underSupports = resolveUnderSupports(M, setup, this.simulation);
    const activeUnderSupports = filterActiveUnderSupports(underSupports, { fxCount, setup });

    // 1. Hardware-Accelerated WebGL Exact Solid Mesh + Crisp Dark CAD Edges (with graceful legacy fallback)
    const useUStepTargetM3 = Boolean(this._uStepAlignedBuf?.triCount > 0 && this._uStepMode === 'target');
    const useUStepHeatmapM3 = Boolean(
      this._uStepDiffResult?.heatmapTriData &&
      (this._uStepMode === 'heatmap' || this._uStepMode === 'both') &&
      useExactM3
    );
    if (useWebGL && this.gl && (useUStepTargetM3 || useExactM3 || useVolumetric3D || useCadSolid || heights || useRawStockM3)) {
      const gl = this.gl;
      if (useUStepTargetM3) {
        this._glUseTiles = false;
        const meshKey = `ustep_target_m3_solid:${this._uStepName}:${this._uStepAlignKey()}:${this.theme}`;
        if (this._glMeshKey !== meshKey) {
          const solidBuf = buildAlignedTargetBuffers(this._uStepMesh, this._uStepAlign, {
            faceColor: isDark ? [0.75, 0.78, 0.82] : [0.64, 0.67, 0.71],
            edgeColor: isDark ? [0.06, 0.07, 0.10] : [0.08, 0.10, 0.13],
          });
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, solidBuf.triData, gl.STATIC_DRAW);
          this._glVertexCount = solidBuf.triCount * 3;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, solidBuf.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = solidBuf.edgeCount * 2;
          this._glMeshKey = meshKey;
        }
      } else if (useUStepHeatmapM3) {
        this._glUseTiles = false;
        const f = exactM3.frame;
        const d = this._uStepDiffResult;
        const meshKey = `ustep_hm_m3:${exactM3.key}:${this._uStepTolMm}:${this._uStepAlignKey()}:${d.rmsMm.toFixed(3)}:${this.theme}`;
        if (this._glMeshKey !== meshKey) {
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, d.heatmapTriData, gl.STATIC_DRAW);
          this._glVertexCount = d.triCount * 3;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, f.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = f.edgeCount * 2;
          this._glMeshKey = meshKey;
        }
      } else if (useExactM3) {
        this._glUseTiles = false;
        const f = exactM3.frame;
        const selKey = this._selectedOpId > 0 ? `:sel${this._selectedOpId}:${this._selectedPatchMode}:${this._selectedPatchSet?.size || 0}` : '';
        const meshKey = `exact_m3:${exactM3.key}:${this.theme}${selKey}`;
        if (this._glMeshKey !== meshKey) {
          const uploadTri = this._selectedOpId > 0 && f.triOpIds
            ? this._applySelectedTintToTriData(f.triData, f.triOpIds)
            : f.triData;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, uploadTri, gl.STATIC_DRAW);
          this._glVertexCount = f.triCount * 3;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, f.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = f.edgeCount * 2;
          this._glMeshKey = meshKey;
        }
      } else if (useRawStockM3 || (useVolumetric3D && !this._selectMill5CadMesh(M.volumetric_mesh, fullCount, total).mesh)) {
        this._glUseTiles = false;
        const meshKey = `raw_m3:${this.setupIdx}:${this.theme}:${(M.stock_min || []).join(',')}:${(M.stock_max || []).join(',')}`;
        if (this._glMeshKey !== meshKey) {
          const built = buildRawStockPreviewMesh(M, this.theme);
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.triData, gl.STATIC_DRAW);
          this._glVertexCount = built.triCount;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = built.edgeCount;
          this._glMeshKey = meshKey;
        }
      } else if (useVolumetric3D) {
        this._glUseTiles = false;
        const picked = this._selectMill5CadMesh(M.volumetric_mesh, fullCount, total);
        const vMesh = picked.mesh;
        const meshKey = `vol3:${this.simSource}:${this.setupIdx}:${picked.tag}:${this.theme}:${vMesh?.tri_count || 0}:${vMesh?.edge_count || 0}:${vMesh?.pos_f32_b64 ? vMesh.pos_f32_b64.slice(0, 14) : ''}`;
        if (this._glMeshKey !== meshKey) {
          const built = this._getDecodedMill5CadMesh(vMesh, this.theme);
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built ? built.triData : new Float32Array(0), gl.STATIC_DRAW);
          this._glVertexCount = built ? built.triCount : 0;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built ? built.edgeData : new Float32Array(0), gl.STATIC_DRAW);
          this._glEdgeCount = built ? built.edgeCount : 0;
          this._glMeshKey = meshKey;
        }
      } else if (useCadSolid) {
        this._glUseTiles = false;
        const activeEvCount = (M.cad.events || []).filter((e) => (e.at_segment ?? 0) <= fullCount).length;
        const inhKey = `${M.cad.inherited_outer ? 1 : 0}:${M.cad.inherited_outers?.length || 0}:${M.cad.inherited_bottom_pockets?.length || 0}:${M.cad.inherited_through_holes?.length || 0}:${M.cad.inherited_through_pockets?.length || 0}:${M.cad.inherited_blind_holes?.length || 0}:${M.cad.inherited_same_side ? 1 : 0}:${M.cad.inherited_z_split ?? ''}`;
        const meshKey = `cad:${this.simSource}:${this.setupIdx}:${activeEvCount}:${M.cad.events?.length || 0}:${inhKey}:${this.theme}:${M.stock_min.join(',')}`;
        if (this._glMeshKey !== meshKey) {
          const built = buildCadMillMesh(M.cad, M, fullCount, this.theme);
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.triData, gl.STATIC_DRAW);
          this._glVertexCount = built.triCount;
          gl.bindBuffer(gl.ARRAY_BUFFER, this._glEdgeVbo);
          gl.bufferData(gl.ARRAY_BUFFER, built.edgeData, gl.STATIC_DRAW);
          this._glEdgeCount = built.edgeCount;
          this._glMeshKey = meshKey;
          this._measureMill3Cad = {
            key: meshKey,
            triData: built.triData,
            triCount: built.triCount,
            edgeData: built.edgeData,
            edgeCount: built.edgeCount,
          };
        }
      } else {
        const decodedMill = this._getDecodedMillGrids(M);
        const diffTag = activeCompareHeatmap
          ? `cmphm:${activeCompareHeatmap.inTolPct.toFixed(1)}:${activeCompareHeatmap.excessPct.toFixed(1)}:${activeCompareHeatmap.overcutPct.toFixed(1)}:${activeCompareHeatmap.tol}`
          : activeMillDiff
            ? `diff:${this.stepDeviation.matchPct}:${this.stepDeviation.overcutPct}`
            : 'nodiff';
        const botTag = decodedMill.bottom ? 'sculpted' : 'flat';
        const millId = this._getMillObjId(M);
        const tileBaseKey = `vox:${this.simSource}:${this.setupIdx}:${M.nx}x${M.ny}:${diffTag}:${botTag}:${millId}:${activeCompareHeatmap ? 'cmp' : 'live'}`;
        if (!deferTileMeshUpdate || this._glTileBaseKey !== tileBaseKey || !this._glUseTiles) {
          this._updateGlHeightTiles(
            gl,
            heights,
            M,
            decodedMill,
            activeMillDiff,
            activeCompareHeatmap,
            tileBaseKey
          );
        }
      }

      // 1b. Hardware Depth-Buffered Workholding Solids + Crisp Dark Edges (all 5 multi-setup plans + under-part risers/parallels)
      // Uses fxCount so unconfirmed checkpoint transitions stay in their BEFORE state until confirmed!
      const fixtureKey = buildMill3FixtureCacheKey(M, fxCount, {
        simSource: this.simSource,
        setupIdx: this.setupIdx,
        theme: this.theme,
        underSupports,
        setup,
        sim: this.simulation,
      });
      if (this._glFixtureKey !== fixtureKey) {
        const fxBuilt = buildFixtureSolidAndEdgeMesh(M, fxCount, this.theme, {
          underSupports,
          setup,
          sim: this.simulation,
        });
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glFixtureVbo);
        gl.bufferData(gl.ARRAY_BUFFER, fxBuilt.triData, gl.STATIC_DRAW);
        this._glFixtureVertexCount = fxBuilt.triCount;
        gl.bindBuffer(gl.ARRAY_BUFFER, this._glFixtureEdgeVbo);
        gl.bufferData(gl.ARRAY_BUFFER, fxBuilt.edgeData, gl.STATIC_DRAW);
        this._glFixtureEdgeCount = fxBuilt.edgeCount;
        this._glFixtureKey = fixtureKey;
      }

      if (showMillTool) {
        const tInfo = setup.tools?.[activeSeg.tool_name];
        const m3TKey = `m3t:${this.theme}:${activeSeg.tool_name || ''}:${activeSeg.kind || ''}:${activeSeg.collision ? 1 : 0}:${toolPos[0].toFixed(3)},${toolPos[1].toFixed(3)},${toolPos[2].toFixed(3)}`;
        millGlTool = this._uploadGlToolMesh(m3TKey, () => buildMillingToolWebGLMesh(toolPos, [0, 0, 1], tInfo, activeSeg, {
          isDark,
          showSpindleNose: false,
          isIntegrex: false,
        }));
      }

      const uOvM3 = this._prepareUploadedStepOverlay();
      const ov = useUStepTargetM3
        ? { triVbo: null, triCount: 0, edgeVbo: null, edgeCount: 0, alpha: 0.28 }
        : (uOvM3.triVbo ? uOvM3 : this._prepareTargetCadOverlay(false));
      this._drawGlScene(
        { cx, cy, cz, cosY, sinY, cosP, sinP, W, H, centerX, centerY, scale, span },
        this._glUseTiles ? this._glTileVbos : this._glVbo,
        this._glUseTiles ? 0 : this._glVertexCount,
        this._glEdgeVbo, this._glEdgeCount,
        this.showFixtures ? this._glFixtureVbo : null, this.showFixtures ? this._glFixtureVertexCount : 0,
        this.showFixtures ? this._glFixtureEdgeVbo : null, this.showFixtures ? this._glFixtureEdgeCount : 0,
        null, 0, null, 0,
        ov.triVbo, ov.triCount, ov.edgeVbo, ov.edgeCount, ov.alpha,
        millGlTool,
        useUStepTargetM3
      );
    } else if (useAnalytical2D || heights) {
      // Graceful 2D Canvas fallback when WebGL is unavailable:
      // draw crisp analytical 2D B-Rep in CAD Solid mode, or min-Z pooled heightfield in Voxel mode!
      if (useAnalytical2D) {
        this._renderMillCad2DFallback(ctx, project, M.cad, M, fullCount, isDark);
      } else {
        this._renderMill2DFallback(ctx, project, heights, M, cosY, sinY, isDark);
      }

      if (this.showFixtures && M.jaw_top_z_mm != null && M.workholding_type === 'vise') {
        const jz = M.jaw_top_z_mm;
        const jawYMax = typeof M.rear_jaw_y_mm === 'number' ? M.rear_jaw_y_mm : yMax;
        const jawYMin = typeof M.front_jaw_y_mm === 'number' ? M.front_jaw_y_mm : yMin;
        const pad = 10;
        this._drawBox3D(ctx, project, xMin - 4, xMax + 4, jawYMax + 0.05, jawYMax + 0.05 + pad, zMin - 6, jz,
          isDark ? 'rgba(251, 146, 60, 0.22)' : 'rgba(234, 88, 12, 0.18)',
          'rgba(251, 146, 60, 0.65)');
        this._drawBox3D(ctx, project, xMin - 4, xMax + 4, jawYMin - 0.05 - pad, jawYMin - 0.05, zMin - 6, jz,
          isDark ? 'rgba(251, 146, 60, 0.22)' : 'rgba(234, 88, 12, 0.18)',
          'rgba(251, 146, 60, 0.65)');
      }
    }

    // 2. Raw Stock Bounding Wireframe
    if (this.showStockGhost) {
      this._drawWireBox3D(
        ctx,
        project,
        xMin, xMax, yMin, yMax, zMin, zMax,
        isDark ? 'rgba(148, 163, 184, 0.34)' : 'rgba(71, 85, 105, 0.36)'
      );
    }

    // 3a. Under-Part Risers / Parallels / Stage Support hit-targets (hover-only labels; 2D boxes ONLY in non-WebGL fallback)
    if (this.showFixtures && activeUnderSupports.length > 0) {
      for (let i = 0; i < activeUnderSupports.length; i++) {
        const sup = activeUnderSupports[i];
        if (!useWebGL) {
          this._drawBox3D(
            ctx,
            project,
            sup.x_min, sup.x_max, sup.y_min, sup.y_max,
            sup.z_bottom, sup.z_top,
            isDark ? 'rgba(100, 116, 139, 0.30)' : 'rgba(71, 85, 105, 0.24)',
            isDark ? '#64748b' : '#475569'
          );
        }
        const lbl = sup.stage_name ? `${sup.name} (${sup.stage_name})` : sup.name;
        const fxColor = isDark ? '#94a3b8' : '#475569';
        const hitId = `sup:${i}:${lbl}`;
        this._pushFixtureHitBox(project, [sup.x_min, sup.x_max, sup.y_min, sup.y_max, sup.z_bottom, sup.z_top], {
          id: hitId,
          name: lbl,
          kindLabel: sup.stage_name ? `UNDER-SUPPORT · ${sup.stage_name}` : 'UNDER-SUPPORT',
          color: fxColor,
          boundsStr: `${(sup.x_max - sup.x_min).toFixed(1)} × ${(sup.y_max - sup.y_min).toFixed(1)}mm · Z ${Number(sup.z_bottom).toFixed(1)} to ${Number(sup.z_top).toFixed(1)}mm`,
        });
        if (this.hoveredFixture?.id === hitId) {
          this._drawWireBox3D(
            ctx,
            project,
            sup.x_min, sup.x_max, sup.y_min, sup.y_max, sup.z_bottom, sup.z_top,
            isDark ? 'rgba(148, 163, 184, 0.92)' : 'rgba(51, 65, 85, 0.92)'
          );
        }
      }
    }

    // 3. Strap Clamp & Toe Clamp hit-targets (hover-only labels; 2D boxes ONLY in non-WebGL fallback)
    if (this.showFixtures && Array.isArray(M.clamps)) {
      for (let i = 0; i < M.clamps.length; i++) {
        const cl = M.clamps[i];
        const inactive = (cl.installed_at_segment != null && fxCount < cl.installed_at_segment) || (cl.released_at_segment != null && fxCount >= cl.released_at_segment);
        if (inactive) continue;
        const clZMin = zMax + 0.05;
        if (!useWebGL) {
          this._drawBox3D(
            ctx,
            project,
            cl.x_min, cl.x_max, cl.y_min, cl.y_max,
            clZMin, cl.z_top,
            'rgba(251, 146, 60, 0.28)',
            '#fb923c'
          );
        }
        const isStud = Boolean(cl.is_stud) || /_stud$/i.test(String(cl.name || ''));
        const hitId = `clamp:${i}:${cl.name || ''}`;
        this._pushFixtureHitBox(project, [cl.x_min, cl.x_max, cl.y_min, cl.y_max, clZMin, cl.z_top], {
          id: hitId,
          name: cl.name || (isStud ? 'Clamp Stud' : 'Strap Clamp'),
          kindLabel: isStud ? 'CLAMP STUD' : 'STRAP CLAMP',
          color: '#fb923c',
          boundsStr: `${(cl.x_max - cl.x_min).toFixed(1)} × ${(cl.y_max - cl.y_min).toFixed(1)}mm · Top Z ${Number(cl.z_top).toFixed(1)}mm`,
        });
        if (this.hoveredFixture?.id === hitId) {
          this._drawWireBox3D(
            ctx,
            project,
            cl.x_min, cl.x_max, cl.y_min, cl.y_max, clZMin, cl.z_top,
            '#fb923c'
          );
        }
      }
    }

    if (this.showFixtures && Array.isArray(M.toe_clamps)) {
      for (let i = 0; i < M.toe_clamps.length; i++) {
        const tc = M.toe_clamps[i];
        const inactive = (tc.installed_at_segment != null && fxCount < tc.installed_at_segment) || (tc.released_at_segment != null && fxCount >= tc.released_at_segment);
        if (inactive) continue;
        if (!useWebGL) {
          this._drawBox3D(
            ctx,
            project,
            tc.x_min, tc.x_max, tc.y_min, tc.y_max,
            zMin, tc.z_top,
            'rgba(217, 119, 6, 0.28)',
            '#f59e0b'
          );
        }
        const hitId = `toe:${i}:${tc.name || 'Toe Clamp'}`;
        this._pushFixtureHitBox(project, [tc.x_min, tc.x_max, tc.y_min, tc.y_max, zMin, tc.z_top], {
          id: hitId,
          name: tc.name || 'Toe Clamp',
          kindLabel: 'TOE CLAMP',
          color: '#f59e0b',
          boundsStr: `${(tc.x_max - tc.x_min).toFixed(1)} × ${(tc.y_max - tc.y_min).toFixed(1)}mm · Top Z ${Number(tc.z_top).toFixed(1)}mm`,
        });
        if (this.hoveredFixture?.id === hitId) {
          this._drawWireBox3D(
            ctx,
            project,
            tc.x_min, tc.x_max, tc.y_min, tc.y_max, zMin, tc.z_top,
            '#f59e0b'
          );
        }
      }
    }

    // 5. 3D Toolpath Segments (toggleable via Toolpaths & Rapids buttons; scoped to Op | Step | Setup; dual Plan + G-Code in Compare mode!)
    // For multi-stage workholding (clamp_swap M00 checkpoints), softly dim prior-stage
    // toolpaths once the active fixture has moved past the swap so current-stage paths
    // clearly stand out around the active clamps.
    const drawLimit = Math.min(total, Math.ceil(this.playPos));
    const millRefFocusDim = Boolean(this._focusedRefAxis && this._effectiveShowDatums() && setup?.referencing?.axes?.length);
    const isCompare = this.simSource === 'compare' && Boolean(this.gcodeSimulation);
    const showAnyPaths = this.showToolpaths || this.showRapids;
    const hasColls = (this.simulation?.collisions?.length || 0) > 0;
    if (showAnyPaths || hasColls) {
      let activeStageStartSeg = 0;
      const stageScanLimit = Math.min(total, fxCount + 1);
      for (let i = 0; i < stageScanLimit; i++) {
        const s = segs[i];
        if (s.kind === 'pause' && (s.op_kind === 'clamp_swap' || s.checkpoint?.kind === 'clamp_swap')) {
          activeStageStartSeg = i + 1;
        }
      }
      const opGroups = showAnyPaths ? this._getSegmentOpGroups(segs) : null;
      const vis = showAnyPaths ? this._getVisibleToolpathRange(segs, opGroups) : null;
      ctx.save();
      if (isCompare && showAnyPaths) {
        const planSetup = this._getPlanSetupForActive();
        const planSegs = planSetup?.segments || [];
        const planDrawLimit =
          fullCount >= total
            ? planSegs.length
            : Math.min(planSegs.length, Math.ceil((this.playPos / Math.max(1, total)) * planSegs.length));
        let planStageStart = 0;
        if (activeStageStartSeg > 0) {
          const planFxLimit = Math.min(planSegs.length, planDrawLimit);
          for (let i = 0; i < planFxLimit; i++) {
            const ps = planSegs[i];
            if (ps.kind === 'pause' && (ps.op_kind === 'clamp_swap' || ps.checkpoint?.kind === 'clamp_swap')) {
              planStageStart = i + 1;
            }
          }
        }
        const planScope = this._resolveComparePlanRange(planSegs, vis, fullCount, total);
        const planStart = planScope?.vis ? planScope.vis.startIdx : 0;
        const planEnd = planScope?.vis
          ? (planScope.vis.focused ? planScope.vis.endIdx : Math.min(planScope.vis.endIdx, planDrawLimit))
          : planDrawLimit;
        for (let i = planStart; i < planEnd; i++) {
          const s = planSegs[i];
          if (!this._shouldDrawSegment(s, { isPlanCompare: true })) continue;
          if (planScope?.vis && !this._matchesVisRange(i, s, planScope.opGroups, planScope.vis)) continue;
          const isPlanPriorStage = planStageStart > 0 && i < planStageStart;
          if (millRefFocusDim) {
            ctx.globalAlpha = 0.12;
          } else if (isPlanPriorStage) {
            ctx.globalAlpha = s.kind === 'rapid' ? 0.08 : 0.14;
          } else {
            ctx.globalAlpha = s.kind === 'rapid' ? 0.20 : 0.40;
          }
          ctx.beginPath();
          if (s.kind === 'rapid') {
            ctx.strokeStyle = isDark ? 'rgba(245, 158, 11, 0.7)' : 'rgba(217, 119, 6, 0.7)';
            ctx.lineWidth = 1.0;
            ctx.setLineDash([4, 4]);
          } else {
            ctx.strokeStyle = isDark ? '#86efac' : '#16a34a';
            ctx.lineWidth = 3.2;
            ctx.setLineDash([]);
          }
          strokeMillSegment(ctx, project, s, 1);
          ctx.stroke();
        }
      }
      const loopStart = showAnyPaths && vis ? vis.startIdx : 0;
      const loopEnd = showAnyPaths && vis
        ? (vis.focused ? vis.endIdx : Math.min(vis.endIdx, drawLimit))
        : drawLimit;
      for (let i = loopStart; i < loopEnd; i++) {
        const s = segs[i];
        if (!this._shouldDrawSegment(s)) continue;
        if (showAnyPaths && vis && !s.collision && !this._matchesVisRange(i, s, opGroups, vis)) continue;

        const isCurrent = (!vis || !vis.focused) && i === fullCount && fullCount < total;
        const tEnd = isCurrent ? frac : 1;
        const isPriorStage = activeStageStartSeg > 0 && i < activeStageStartSeg;

        if (s.collision) {
          ctx.globalAlpha = 1.0;
        } else if (millRefFocusDim) {
          ctx.globalAlpha = 0.18;
        } else if (isPriorStage) {
          ctx.globalAlpha = s.kind === 'rapid' ? 0.12 : 0.22;
        } else {
          ctx.globalAlpha = 1.0;
        }
        ctx.beginPath();
        if (s.collision) {
          ctx.strokeStyle = '#ef4444';
          ctx.lineWidth = 2.8;
          ctx.setLineDash([]);
        } else if (s.kind === 'probe') {
          ctx.strokeStyle = '#e879f9';
          ctx.lineWidth = 2.0;
          ctx.setLineDash([6, 3]);
        } else if (s.kind === 'rapid') {
          ctx.strokeStyle = isCompare ? 'rgba(245, 158, 11, 0.50)' : 'rgba(245, 158, 11, 0.62)';
          ctx.lineWidth = 1.05;
          ctx.setLineDash([4, 4]);
        } else if (s.kind === 'drill') {
          ctx.strokeStyle = isCompare ? (isDark ? '#38bdf8' : '#0284c7') : '#38bdf8';
          ctx.lineWidth = 1.7;
          ctx.setLineDash([]);
        } else {
          ctx.strokeStyle = isCompare ? (isDark ? '#06b6d4' : '#0891b2') : '#22c55e';
          ctx.lineWidth = isCompare ? 1.65 : 1.5;
          ctx.setLineDash([]);
        }
        const p1 = strokeMillSegment(ctx, project, s, tEnd);
        ctx.stroke();

        if (s.kind === 'probe') {
          ctx.fillStyle = '#22d3ee';
          ctx.beginPath();
          ctx.arc(p1[0], p1[1], 3.0, 0, Math.PI * 2);
          ctx.fill();
        }
      }
      if (hasColls && showAnyPaths && vis && vis.scope !== 'setup') {
        ctx.globalAlpha = 1.0;
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2.8;
        ctx.setLineDash([]);
        for (let i = 0; i < drawLimit; i++) {
          if (i >= loopStart && i < loopEnd) continue;
          const s = segs[i];
          if (!s?.collision || s.kind === 'pause') continue;
          const tEnd = i === fullCount && fullCount < total ? frac : 1;
          ctx.beginPath();
          strokeMillSegment(ctx, project, s, tEnd);
          ctx.stroke();
        }
      }
      ctx.restore();
    }

    // 6. Animated Shape-Accurate 3D Cutting Tool OR 3D Ruby-Tip Touch Probe
    //    (WebGL renders the depth-buffered 3D tool above; keep 2D draw only as non-WebGL fallback!)
    if (showMillTool && !millGlTool?.triVbo) {
      const tInfo = setup.tools?.[activeSeg.tool_name];
      drawMillingTool3D(ctx, project, toolPos, [0, 0, 1], tInfo, activeSeg, {
        scale,
        isDark,
        showSpindleNose: false,
        isIntegrex: false,
        showAxisGuide: false,
        showTcpDot: true,
      });
    }

    // 6b. 3D Work Offset Origin & Multi-Setup Datum / Referencing Overlays
    this._drawMillDatumOverlays(ctx, project, M, fxCount, isDark, setup, fullCount);

    // 7. Pulsing Red 3D Crash Markers
    if (this.showCollisionLabels) {
      const setupColls = (this.simulation.collisions || []).filter(
        (c) => c.setup_index === setup.setup_index
      );
      for (const c of setupColls) {
        const p = project(c.x || 0, c.y || 0, c.z || 0);
        this._drawCrashMarker(ctx, W, H, p[0], p[1], c, isDark);
      }

      // 7b. Pulsing Magenta 3D Finished-Part Gouge Markers
      const setupGouges = (this.gouges || []).filter(
        (g) => g.setup_index === setup.setup_index
      );
      for (const g of setupGouges) {
        const pos = g.position_xyz || [0, 0, 0];
        const p = project(pos[0] || 0, pos[1] || 0, pos[2] || 0);
        this._drawGougeMarker(ctx, W, H, p[0], p[1], g, isDark);
      }
    }

    // 7b1. Pulsing 3D Divergence Markers in Compare mode
    if (isCompare) {
      for (const div of this._getSetupDivergences(setup)) {
        const pos = div.position_xyz || [0, 0, 0];
        const p = project(pos[0] || 0, pos[1] || 0, pos[2] || 0);
        this._drawDivergenceMarker(ctx, W, H, p[0], p[1], div, isDark);
      }
    }

    // 3D Red Mismatch Callout Pins when STEP Diff is active
    this._drawStepMismatchPins(ctx, W, H, project, isDark);

    // 7b2. Declared 2D Profile & Contour Outlines
    this._drawMill3DProfiles(ctx, W, H, project, setup, isDark);

    // 7c. Level 1 & Level 2 3D Mill Diagnostic Overlays (holder collar, tap cone, pins)
    this._drawMill3DDiagnosticOverlays(ctx, W, H, project, setup, isDark);

    // 8. Mini XYZ Triad
    const triadX3 = this._mobileMode ? 32 : 42;
    const triadY = this._mobileMode
      ? (this._mobilePinLegend ? H - 102 : H - 40)
      : ((this.showProfiles && setup?.profiles?.length > 0) ? H - 104 : H - 62);
    this._drawAxesTriad(ctx, triadX3, triadY, cosY, sinY, cosP, sinP, false, this._mobileMode ? this._activeWorkOffsetLabel(setup) : '');

    // 9. Interactive Measure Tool overlay
    let volMeshObj = null;
    let volBuilt = null;
    if (this.showMeasure && useVolumetric3D) {
      volMeshObj = this._selectMill5CadMesh(M.volumetric_mesh, fullCount, total).mesh;
      volBuilt = volMeshObj ? this._getDecodedMill5CadMesh(volMeshObj, this.theme) : null;
    }
    const m3CadCache = (useCadSolid && !useVolumetric3D && this._measureMill3Cad?.key === this._glMeshKey)
      ? this._measureMill3Cad
      : null;
    const exactM3Measure = useExactM3 ? exactM3.frame : null;
    this._measure?.drawOverlay(ctx, {
      kind: 'mill3',
      W, H, isDark,
      cam: { cx, cy, cz, cosY, sinY, cosP, sinP, centerX, centerY, scale },
      project,
      M,
      setup,
      sim: this.simulation,
      underSupports,
      fxCount,
      showFixtures: this.showFixtures,
      getHeights: () => heights || this._getMillHeightsAt(setup, fullCount),
      getBottom: () => this._getDecodedMillGrids(M).bottom,
      volMeshKeyObj: volMeshObj,
      volTriData: volBuilt?.triData || null,
      volTriVertCount: volBuilt?.triCount || 0,
      cadMeshKeyObj: m3CadCache,
      cadTriData: m3CadCache?.triData || null,
      cadTriVertCount: m3CadCache?.triCount || 0,
      partEdgeData: exactM3Measure?.edgeData || volBuilt?.edgeData || m3CadCache?.edgeData || null,
      partEdgeCount: exactM3Measure ? exactM3Measure.edgeCount * 2 : (volBuilt?.edgeCount || m3CadCache?.edgeCount || 0),
      exactTriData: exactM3Measure?.triData || null,
      exactTriVertCount: exactM3Measure ? exactM3Measure.triCount * 3 : 0,
      exactEdgeData: exactM3Measure?.edgeData || null,
      exactEdgeCount: exactM3Measure ? exactM3Measure.edgeCount * 2 : 0,
      exactFeatures: exactM3Measure?.features || (this._exactFrameSetupIdx === this.setupIdx ? this._exactFrame?.features : null) || null,
      exactFrameKeyObj: exactM3Measure || null,
    });
  }

  _drawDatumPill(ctx, x, y, text, accentColor, isDark, opts = {}) {
    if (!text) return null;
    ctx.save();
    ctx.font = '700 10px monospace';
    const w = ctx.measureText(text).width + 12;
    const h = 17;
    const rx = opts.rx != null ? opts.rx : x + (opts.dx ?? 8);
    const ry = opts.ry != null ? opts.ry : (opts.below ? y + (opts.dy ?? 8) : y - h - (opts.dy ?? 4));
    ctx.fillStyle = isDark ? 'rgba(9, 14, 24, 0.90)' : 'rgba(255, 255, 255, 0.94)';
    ctx.strokeStyle = accentColor;
    ctx.lineWidth = 1.1;
    ctx.beginPath();
    ctx.roundRect(rx, ry, w, h, 4);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = accentColor;
    ctx.fillText(text, rx + 6, ry + 12);
    ctx.restore();
    return { x: rx, y: ry, w, h };
  }

  _drawMillDatumOverlays(ctx, project, M, fxCount, isDark, setup = null, fullCount = fxCount) {
    const showVerbose = this._effectiveShowDatums();
    if (!this._mobileMode && !showVerbose) return;

    const ref = setup?.referencing || null;
    const hasRefPlan = Boolean(ref && Array.isArray(ref.axes) && ref.axes.length > 0);
    const seedBoxes = [];

    // 1. Work Offset Origin Crosshairs + Badge (G54 / G55 / G56 at 0,0,0)
    const wo = ref?.work_offset || M.work_offset || M.handoff?.work_offset;
    if (wo) {
      const p0 = project(0, 0, 0);
      const px = project(7, 0, 0);
      const py = project(0, 7, 0);
      const pz = project(0, 0, 7);
      ctx.save();
      if (this._focusedRefAxis && hasRefPlan && showVerbose) {
        ctx.globalAlpha = 0.72;
      }
      ctx.lineWidth = 1.7;
      ctx.strokeStyle = '#f87171';
      ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(px[0], px[1]); ctx.stroke();
      ctx.strokeStyle = '#4ade80';
      ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(py[0], py[1]); ctx.stroke();
      ctx.strokeStyle = '#38bdf8';
      ctx.beginPath(); ctx.moveTo(p0[0], p0[1]); ctx.lineTo(pz[0], pz[1]); ctx.stroke();

      ctx.fillStyle = '#22d3ee';
      ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
      ctx.lineWidth = 1.3;
      ctx.beginPath();
      ctx.arc(p0[0], p0[1], 3.8, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();

      // Mobile default: keep crisp 3D origin crosshair only; hide verbose multi-datum callout pills until Datum Labels toggled ON in Sheet A
      if (this._mobileMode && !showVerbose) {
        return;
      }

      // When structured 4-axis referencing overlays are active, hand the origin pill off to
      // _drawMillReferencingOverlays' unified 2D de-overlap pass (preferring down-right of (0,0,0))
      // so it never collides with X0/Y0 span labels OR nearby touch pins (e.g. tight center bores).
      if (hasRefPlan) {
        seedBoxes.push({ x: p0[0] - 8, y: p0[1] - 8, w: 16, h: 16 });
        this._drawMillReferencingOverlays(ctx, project, M, ref, fullCount, isDark, seedBoxes, {
          x: p0[0],
          y: p0[1],
          text: `${wo} (0,0,0)`,
          color: isDark ? '#38bdf8' : '#0284c7',
          alpha: this._focusedRefAxis ? 0.72 : 1.0,
        });
        return;
      }

      this._drawDatumPill(ctx, p0[0], p0[1], `${wo} (0,0,0)`, isDark ? '#38bdf8' : '#0284c7', isDark);
    }

    // Mobile default: stop before verbose referencing / datum callout markers when Datum Labels are OFF
    if (this._mobileMode && !showVerbose) return;

    // 2. Structured 4-Axis Setup Referencing Overlays (when sim.referencing is present)
    if (hasRefPlan) {
      this._drawMillReferencingOverlays(ctx, project, M, ref, fullCount, isDark, seedBoxes);
      return;
    }

    // 3. Graceful fallback: Active 3D Universal Datum Reference Markers
    if (!Array.isArray(M.datum_markers) || M.datum_markers.length === 0) return;
    const fullCountLegacy = fxCount;

    const drawRing3D = (cxR, cyR, czR, radius, accent, glow, segsN = 32) => {
      ctx.save();
      ctx.beginPath();
      for (let k = 0; k <= segsN; k++) {
        const ang = (k / segsN) * Math.PI * 2;
        const pt = project(cxR + Math.cos(ang) * radius, cyR + Math.sin(ang) * radius, czR);
        if (k === 0) ctx.moveTo(pt[0], pt[1]);
        else ctx.lineTo(pt[0], pt[1]);
      }
      ctx.strokeStyle = glow;
      ctx.lineWidth = 5.0;
      ctx.stroke();
      ctx.strokeStyle = accent;
      ctx.lineWidth = 1.9;
      ctx.stroke();

      const pc = project(cxR, cyR, czR);
      ctx.strokeStyle = accent;
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.moveTo(pc[0] - 5, pc[1]); ctx.lineTo(pc[0] + 5, pc[1]);
      ctx.moveTo(pc[0], pc[1] - 5); ctx.lineTo(pc[0], pc[1] + 5);
      ctx.stroke();
      ctx.restore();
    };

    for (const dm of M.datum_markers) {
      if (dm.active_from_segment != null && fullCountLegacy < dm.active_from_segment) continue;
      const x = Number(dm.x) || 0;
      const y = Number(dm.y) || 0;
      const z = Number(dm.z) || 0;
      const kind = dm.kind || 'corner';

      if (kind === 'two_hole_angle') {
        const x2 = dm.x2 != null ? Number(dm.x2) : x + 40;
        const y2 = dm.y2 != null ? Number(dm.y2) : y;
        const rA = Math.max(2.0, (Number(dm.dia) || 16) * 0.5);
        const rB = Math.max(2.0, (Number(dm.dia2 ?? dm.dia) || 16) * 0.5);

        // Glowing cyan/emerald rings around BOTH Feature A and Feature B
        drawRing3D(x, y, z + 0.18, rA, '#22d3ee', 'rgba(34, 211, 238, 0.34)');
        drawRing3D(x2, y2, z + 0.18, rB, '#34d399', 'rgba(52, 211, 153, 0.34)');

        // Connecting dashed magenta Hole A -> Hole B angular rotation axis
        const pA = project(x, y, z + 0.22);
        const pB = project(x2, y2, z + 0.22);
        ctx.save();
        ctx.strokeStyle = 'rgba(232, 121, 249, 0.32)';
        ctx.lineWidth = 5.0;
        ctx.beginPath(); ctx.moveTo(pA[0], pA[1]); ctx.lineTo(pB[0], pB[1]); ctx.stroke();

        ctx.strokeStyle = '#e879f9';
        ctx.lineWidth = 2.0;
        ctx.setLineDash([7, 4]);
        ctx.beginPath(); ctx.moveTo(pA[0], pA[1]); ctx.lineTo(pB[0], pB[1]); ctx.stroke();
        ctx.setLineDash([]);

        // Midpoint highlight dot
        const midX = (x + x2) * 0.5;
        const midY = (y + y2) * 0.5;
        const pMid = project(midX, midY, z + 0.24);
        ctx.fillStyle = '#e879f9';
        ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.arc(pMid[0], pMid[1], 4.0, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
        ctx.restore();

        const lbl = dm.g68_active
          ? `${dm.label || 'Hole A → Hole B'} · G68 ROTATION`
          : (dm.label || 'Hole A → Hole B');
        this._drawDatumPill(ctx, pMid[0], pMid[1] + 22, lbl, '#e879f9', isDark);
      } else if (kind === 'bore' || kind === 'dowel_pin' || kind === 'boss') {
        const defaultDia = kind === 'dowel_pin' ? 8 : kind === 'boss' ? 20 : 12;
        const radius = Math.max(1.5, ((Number(dm.dia) || defaultDia) * 0.5) + (kind === 'dowel_pin' ? 0.5 : 0));
        const accent = (kind === 'dowel_pin' || kind === 'boss') ? '#34d399' : '#22d3ee';
        const glow = (kind === 'dowel_pin' || kind === 'boss') ? 'rgba(52, 211, 153, 0.32)' : 'rgba(34, 211, 238, 0.32)';
        drawRing3D(x, y, z + 0.15, radius, accent, glow);

        const edgePt = project(x + radius, y, z + 0.15);
        const fallback = kind === 'dowel_pin' ? 'Dowel Pin' : kind === 'boss' ? 'Datum Boss' : 'Datum Bore';
        this._drawDatumPill(ctx, edgePt[0], edgePt[1], dm.label || fallback, accent, isDark);
      } else if (kind === 'rect_web' || kind === 'rect_pocket') {
        const hw = Math.max(2.0, (Number(dm.w) || 40) * 0.5);
        const hh = Math.max(2.0, (Number(dm.h) || 30) * 0.5);
        const accent = kind === 'rect_web' ? '#34d399' : '#22d3ee';
        const glow = kind === 'rect_web' ? 'rgba(52, 211, 153, 0.30)' : 'rgba(34, 211, 238, 0.30)';
        const c0 = project(x - hw, y - hh, z + 0.2);
        const c1 = project(x + hw, y - hh, z + 0.2);
        const c2 = project(x + hw, y + hh, z + 0.2);
        const c3 = project(x - hw, y + hh, z + 0.2);

        ctx.save();
        ctx.beginPath();
        ctx.moveTo(c0[0], c0[1]);
        ctx.lineTo(c1[0], c1[1]);
        ctx.lineTo(c2[0], c2[1]);
        ctx.lineTo(c3[0], c3[1]);
        ctx.closePath();
        ctx.strokeStyle = glow;
        ctx.lineWidth = 5.0;
        ctx.stroke();
        ctx.strokeStyle = accent;
        ctx.lineWidth = 1.9;
        ctx.stroke();

        // 4 cardinal touch dots on web/pocket walls
        const touches = [
          project(x - hw, y, z + 0.2),
          project(x + hw, y, z + 0.2),
          project(x, y - hh, z + 0.2),
          project(x, y + hh, z + 0.2),
        ];
        for (const tp of touches) {
          ctx.fillStyle = '#e879f9';
          ctx.beginPath(); ctx.arc(tp[0], tp[1], 3.2, 0, Math.PI * 2); ctx.fill();
        }
        ctx.restore();

        this._drawDatumPill(ctx, c2[0], c2[1], dm.label || (kind === 'rect_web' ? 'Web Datum' : 'Pocket Datum'), accent, isDark);
      } else if (kind === 'arc_three_point') {
        const radius = Math.max(3.0, (Number(dm.dia) || 30) * 0.5);
        const a0 = -Math.PI / 3;
        const aSpan = (2 * Math.PI) / 3;
        const stepsN = 20;

        ctx.save();
        ctx.beginPath();
        for (let k = 0; k <= stepsN; k++) {
          const ang = a0 + (k / stepsN) * aSpan;
          const pt = project(x + Math.cos(ang) * radius, y + Math.sin(ang) * radius, z + 0.2);
          if (k === 0) ctx.moveTo(pt[0], pt[1]);
          else ctx.lineTo(pt[0], pt[1]);
        }
        ctx.strokeStyle = 'rgba(34, 211, 238, 0.34)';
        ctx.lineWidth = 5.0;
        ctx.stroke();
        ctx.strokeStyle = '#22d3ee';
        ctx.lineWidth = 2.0;
        ctx.stroke();

        // 3 glowing touch-point dots along arc
        for (const frac of [0, 0.5, 1]) {
          const ang = a0 + frac * aSpan;
          const pt = project(x + Math.cos(ang) * radius, y + Math.sin(ang) * radius, z + 0.2);
          ctx.fillStyle = '#e879f9';
          ctx.strokeStyle = '#22d3ee';
          ctx.lineWidth = 1.5;
          ctx.beginPath(); ctx.arc(pt[0], pt[1], 3.8, 0, Math.PI * 2); ctx.fill(); ctx.stroke();
        }
        ctx.restore();

        const pLbl = project(x + radius, y, z + 0.2);
        this._drawDatumPill(ctx, pLbl[0], pLbl[1], dm.label || '3-Pt Arc Datum', '#22d3ee', isDark);
      } else if (kind === 'slot_center') {
        const sw = Number(dm.w) || 24;
        const sh = Number(dm.h) || 10;
        const horiz = sw >= sh;
        const halfLen = Math.max(sw, sh) * 0.5;
        const halfWid = Math.min(sw, sh) * 0.5;
        const pL0 = horiz ? project(x - halfLen, y, z + 0.2) : project(x, y - halfLen, z + 0.2);
        const pL1 = horiz ? project(x + halfLen, y, z + 0.2) : project(x, y + halfLen, z + 0.2);
        const pW0 = horiz ? project(x, y - halfWid, z + 0.2) : project(x - halfWid, y, z + 0.2);
        const pW1 = horiz ? project(x, y + halfWid, z + 0.2) : project(x + halfWid, y, z + 0.2);

        ctx.save();
        ctx.strokeStyle = '#22d3ee';
        ctx.lineWidth = 2.0;
        ctx.setLineDash([6, 3]);
        ctx.beginPath(); ctx.moveTo(pL0[0], pL0[1]); ctx.lineTo(pL1[0], pL1[1]); ctx.stroke();
        ctx.setLineDash([]);

        ctx.strokeStyle = '#e879f9';
        ctx.lineWidth = 1.8;
        ctx.beginPath(); ctx.moveTo(pW0[0], pW0[1]); ctx.lineTo(pW1[0], pW1[1]); ctx.stroke();
        for (const tp of [pW0, pW1]) {
          ctx.fillStyle = '#e879f9';
          ctx.beginPath(); ctx.arc(tp[0], tp[1], 3.4, 0, Math.PI * 2); ctx.fill();
        }
        ctx.restore();

        const lbl = dm.g68_active
          ? `${dm.label || 'Slot Center'} · G68 ROTATION`
          : (dm.label || 'Slot Center');
        this._drawDatumPill(ctx, pL1[0], pL1[1], lbl, '#22d3ee', isDark);
      } else if (kind === 'edge_angle') {
        const x2 = dm.x2 != null ? Number(dm.x2) : x + 20;
        const y2 = dm.y2 != null ? Number(dm.y2) : y;
        const pA = project(x, y, z + 0.2);
        const pB = project(x2, y2, z + 0.2);

        ctx.save();
        // Outer glow line
        ctx.strokeStyle = 'rgba(232, 121, 249, 0.34)';
        ctx.lineWidth = 5.5;
        ctx.beginPath(); ctx.moveTo(pA[0], pA[1]); ctx.lineTo(pB[0], pB[1]); ctx.stroke();

        // Core probed-edge vector
        ctx.strokeStyle = '#e879f9';
        ctx.lineWidth = 2.0;
        ctx.setLineDash([6, 3]);
        ctx.beginPath(); ctx.moveTo(pA[0], pA[1]); ctx.lineTo(pB[0], pB[1]); ctx.stroke();
        ctx.setLineDash([]);

        // Two probed touch-point dots
        for (const pt of [pA, pB]) {
          ctx.fillStyle = '#22d3ee';
          ctx.strokeStyle = '#e879f9';
          ctx.lineWidth = 1.6;
          ctx.beginPath();
          ctx.arc(pt[0], pt[1], 4.0, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
        }
        ctx.restore();

        const mx = (pA[0] + pB[0]) * 0.5;
        const my = (pA[1] + pB[1]) * 0.5;
        const lbl = dm.g68_active
          ? `${dm.label || 'Probed Edge'} · G68 ROTATION`
          : (dm.label || 'Probed Edge');
        this._drawDatumPill(ctx, mx, my, lbl, '#e879f9', isDark);
      } else {
        // vise_stop, corner, soft_jaw
        const p = project(x, y, z + 0.2);
        const accent = kind === 'vise_stop' ? '#f59e0b' : kind === 'soft_jaw' ? '#38bdf8' : '#22d3ee';

        ctx.save();
        ctx.strokeStyle = accent;
        ctx.fillStyle = accent;
        ctx.lineWidth = 1.8;
        ctx.beginPath();
        ctx.moveTo(p[0], p[1] - 6);
        ctx.lineTo(p[0] + 6, p[1]);
        ctx.lineTo(p[0], p[1] + 6);
        ctx.lineTo(p[0] - 6, p[1]);
        ctx.closePath();
        ctx.stroke();

        ctx.beginPath();
        ctx.arc(p[0], p[1], 2.2, 0, Math.PI * 2);
        ctx.fill();
        ctx.restore();

        this._drawDatumPill(ctx, p[0], p[1], dm.label || kind.replace(/_/g, ' '), accent, isDark);
      }
    }
  }

  _drawMillReferencingOverlays(ctx, project, M, ref, fullCount, isDark, seedBoxes = [], originBadge = null) {
    if (!ref || !Array.isArray(ref.axes) || ref.axes.length === 0) return;

    const viewW = this.canvas?.clientWidth || ctx.canvas?.width || 900;
    const viewH = this.canvas?.clientHeight || ctx.canvas?.height || 600;
    const fixedBoxes = Array.isArray(seedBoxes) ? seedBoxes.filter(Boolean).map((b) => ({ ...b })) : [];
    const pendingPills = [];
    const pendingPins = [];

    const partCx = (Array.isArray(M?.stock_min) && Array.isArray(M?.stock_max))
      ? (M.stock_min[0] + M.stock_max[0]) * 0.5
      : 0;
    const partCy = (Array.isArray(M?.stock_min) && Array.isArray(M?.stock_max))
      ? (M.stock_min[1] + M.stock_max[1]) * 0.5
      : 0;

    // Exact ray-to-AABB perimeter distance from box center along unit vector (dx, dy)
    const boxExtent = (dx, dy, bw, bh) => {
      const ax = Math.abs(dx);
      const ay = Math.abs(dy);
      const tx = ax > 1e-4 ? (bw * 0.5) / ax : 1e9;
      const ty = ay > 1e-4 ? (bh * 0.5) / ay : 1e9;
      return Math.min(tx, ty);
    };

    const measurePill = (text, { compact = false, focused = false } = {}) => {
      const font = compact ? '700 9.5px monospace' : (focused ? '700 10.5px monospace' : '700 10px monospace');
      const padX = compact ? 5 : 6;
      const h = compact ? 15 : 17;
      ctx.save();
      ctx.font = font;
      const w = ctx.measureText(text).width + padX * 2;
      ctx.restore();
      return { font, padX, w, h };
    };

    const queuePill = (spec) => {
      if (!spec?.text) return;
      const m = spec.metrics || measurePill(spec.text, { compact: spec.compact, focused: spec.focused });
      const prefX = spec.centered ? spec.cx - m.w * 0.5 : (spec.rx ?? (spec.cx + 6));
      const prefY = spec.centered ? spec.cy - m.h * 0.5 : (spec.ry ?? (spec.cy - m.h - 3));
      pendingPills.push({
        text: spec.text,
        accentColor: spec.accentColor,
        font: m.font,
        padX: m.padX,
        w: m.w,
        h: m.h,
        prefX,
        prefY,
        x: prefX,
        y: prefY,
        anchorX: spec.anchorX ?? (prefX + m.w * 0.5),
        anchorY: spec.anchorY ?? (prefY + m.h * 0.5),
        anchorRadius: spec.anchorRadius || 0,
        dirX: spec.dirX ?? 0,
        dirY: spec.dirY ?? -1,
        focused: Boolean(spec.focused),
        alpha: spec.alpha ?? 1.0,
        priority: spec.priority ?? 10,
        drawLeader: Boolean(spec.drawLeader),
      });
    };

    const drawArrowhead = (x0, y0, x1, y1, size, color) => {
      const dx = x1 - x0;
      const dy = y1 - y0;
      const len = Math.hypot(dx, dy);
      if (len < 1e-3) return;
      const ux = dx / len;
      const uy = dy / len;
      const px = -uy;
      const py = ux;
      ctx.fillStyle = color;
      ctx.beginPath();
      ctx.moveTo(x1, y1);
      ctx.lineTo(x1 - ux * size + px * size * 0.45, y1 - uy * size + py * size * 0.45);
      ctx.lineTo(x1 - ux * size - px * size * 0.45, y1 - uy * size - py * size * 0.45);
      ctx.closePath();
      ctx.fill();
    };

    const drawWitnessTick = (px, py, dx, dy, halfLen) => {
      const len = Math.hypot(dx, dy);
      if (len < 1e-3) return;
      const nx = -dy / len;
      const ny = dx / len;
      ctx.beginPath();
      ctx.moveTo(px - nx * halfLen, py - ny * halfLen);
      ctx.lineTo(px + nx * halfLen, py + ny * halfLen);
      ctx.stroke();
    };

    // Painter's order: draw unfocused axes first, focused axis last so it pops on top
    const orderedAxes = [...ref.axes].sort((a, b) => {
      const aF = this._focusedRefAxis === String(a.axis || '').toLowerCase() ? 1 : 0;
      const bF = this._focusedRefAxis === String(b.axis || '').toLowerCase() ? 1 : 0;
      return aF - bF;
    });

    const wo = ref.work_offset || M?.work_offset || 'G54';

    if (originBadge?.text) {
      const mOrg = measurePill(originBadge.text, { compact: false, focused: false });
      queuePill({
        text: originBadge.text,
        accentColor: originBadge.color,
        metrics: mOrg,
        centered: false,
        rx: originBadge.x + 10,
        ry: originBadge.y + 9,
        anchorX: originBadge.x,
        anchorY: originBadge.y,
        anchorRadius: 4,
        dirX: 0.7,
        dirY: 0.7,
        focused: false,
        alpha: originBadge.alpha ?? 1.0,
        priority: 60,
        drawLeader: false,
      });
    }

    // PASS 1: Draw all 3D geometry (planes, highlight edges, span lines, midpoints, approach vectors)
    // and collect pins + pills for crisp z-ordered, de-overlapped rendering in Pass 2.
    for (const ax of orderedAxes) {
      const axKey = String(ax.axis || '').toLowerCase();
      const meta = this._refAxisMeta(axKey, isDark);
      const activeFrom = Number(ax.active_from_segment || 0);
      const isPreActive = Boolean(ref.has_preliminary_cut && activeFrom > 0 && fullCount < activeFrom);
      const isFocused = this._focusedRefAxis === axKey;
      const isOtherDimmed = Boolean(this._focusedRefAxis && !isFocused);
      const alpha = isOtherDimmed ? (isPreActive ? 0.12 : 0.18) : (isPreActive ? 0.28 : 1.0);

      ctx.save();
      ctx.globalAlpha = alpha;

      // A. Reference Z plane hint (e.g. parallels top or stock top)
      if (Number.isFinite(ax.highlight_plane_z) && Array.isArray(M?.stock_min) && Array.isArray(M?.stock_max)) {
        const [xMin, yMin] = M.stock_min;
        const [xMax, yMax] = M.stock_max;
        const pad = 2.5;
        const pz = Number(ax.highlight_plane_z);
        const c0 = project(xMin - pad, yMin - pad, pz);
        const c1 = project(xMax + pad, yMin - pad, pz);
        const c2 = project(xMax + pad, yMax + pad, pz);
        const c3 = project(xMin - pad, yMax + pad, pz);

        ctx.save();
        ctx.fillStyle = isDark
          ? (isFocused ? 'rgba(34, 211, 238, 0.18)' : 'rgba(34, 211, 238, 0.09)')
          : (isFocused ? 'rgba(8, 145, 178, 0.16)' : 'rgba(8, 145, 178, 0.08)');
        ctx.strokeStyle = meta.color;
        ctx.lineWidth = isFocused ? 1.8 : 1.1;
        ctx.setLineDash([5, 4]);
        ctx.beginPath();
        ctx.moveTo(c0[0], c0[1]);
        ctx.lineTo(c1[0], c1[1]);
        ctx.lineTo(c2[0], c2[1]);
        ctx.lineTo(c3[0], c3[1]);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.restore();
      }

      // B. Highlighted Edge (typically Rotation θ against fixed jaw)
      if (Array.isArray(ax.highlight_edge) && ax.highlight_edge.length === 2) {
        const e0 = ax.highlight_edge[0];
        const e1 = ax.highlight_edge[1];
        const pA = project(e0[0], e0[1], e0[2]);
        const pB = project(e1[0], e1[1], e1[2]);

        ctx.save();
        ctx.lineCap = 'round';
        ctx.strokeStyle = meta.glow;
        ctx.lineWidth = isFocused ? 9.5 : 6.5;
        ctx.beginPath();
        ctx.moveTo(pA[0], pA[1]);
        ctx.lineTo(pB[0], pB[1]);
        ctx.stroke();

        ctx.strokeStyle = meta.color;
        ctx.lineWidth = isFocused ? 3.2 : 2.4;
        ctx.setLineDash(isPreActive ? [6, 4] : []);
        ctx.beginPath();
        ctx.moveTo(pA[0], pA[1]);
        ctx.lineTo(pB[0], pB[1]);
        ctx.stroke();
        ctx.setLineDash([]);

        for (const pt of [pA, pB]) {
          ctx.fillStyle = meta.color;
          ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
          ctx.lineWidth = 1.4;
          ctx.beginPath();
          ctx.arc(pt[0], pt[1], isFocused ? 4.2 : 3.2, 0, Math.PI * 2);
          ctx.fill();
          ctx.stroke();
        }
        ctx.restore();

        if (!isOtherDimmed) {
          const dTag = Array.isArray(ax.datum_tags) && ax.datum_tags.length > 0 ? ax.datum_tags[0] : '';
          let rotLabel = dTag && ax.method === 'fixed_jaw'
            ? `${meta.short}: ${dTag} ∥ FIXED JAW`
            : dTag
              ? `${meta.short}: ${dTag} · ${ax.chip || ax.label}`
              : `${meta.short}: ${ax.chip || ax.label}`;
          if (isPreActive) rotLabel += ' (after facing)';

          // Offset cleanly outward behind the +Y fixed-jaw edge (away from the part interior / holes)
          const mid3 = [(e0[0] + e1[0]) * 0.5, (e0[1] + e1[1]) * 0.5, (e0[2] + e1[2]) * 0.5];
          const ex = e1[0] - e0[0];
          const ey = e1[1] - e0[1];
          const eLen = Math.hypot(ex, ey) || 1;
          let onx = -ey / eLen;
          let ony = ex / eLen;
          const dotOut = onx * (mid3[0] - partCx) + ony * (mid3[1] - partCy);
          if (dotOut < -1e-3 || (Math.abs(dotOut) <= 1e-3 && ony < 0)) {
            onx = -onx;
            ony = -ony;
          }
          const pMid = project(mid3[0], mid3[1], mid3[2]);
          const pOut = project(mid3[0] + onx * 12, mid3[1] + ony * 12, mid3[2]);
          const sdx = pOut[0] - pMid[0];
          const sdy = pOut[1] - pMid[1];
          const sLen = Math.hypot(sdx, sdy);
          const dirX = sLen > 1.5 ? sdx / sLen : 0;
          const dirY = sLen > 1.5 ? sdy / sLen : -1;

          const metrics = measurePill(rotLabel, { focused: isFocused });
          const pushDist = boxExtent(dirX, dirY, metrics.w, metrics.h) + 18;
          queuePill({
            text: rotLabel,
            accentColor: meta.color,
            metrics,
            centered: true,
            cx: pMid[0] + dirX * pushDist,
            cy: pMid[1] + dirY * pushDist,
            anchorX: pMid[0],
            anchorY: pMid[1],
            dirX,
            dirY,
            focused: isFocused,
            alpha,
            priority: isFocused ? 100 : 32,
            drawLeader: true,
          });
        }
      }

      // C. Dimension Span Line (Z parallels height arrow, X/Y precision spans, or rot 2-hole span)
      if (Array.isArray(ax.span_line) && ax.span_line.length === 2) {
        const s0 = ax.span_line[0];
        const s1 = ax.span_line[1];
        const p0 = project(s0[0], s0[1], s0[2]);
        const p1 = project(s1[0], s1[1], s1[2]);
        const dx = p1[0] - p0[0];
        const dy = p1[1] - p0[1];
        const lenPx = Math.hypot(dx, dy);

        ctx.save();
        if (isFocused) {
          ctx.strokeStyle = meta.glow;
          ctx.lineWidth = 6.5;
          ctx.beginPath();
          ctx.moveTo(p0[0], p0[1]);
          ctx.lineTo(p1[0], p1[1]);
          ctx.stroke();
        }

        ctx.strokeStyle = meta.color;
        ctx.lineWidth = isFocused ? 2.4 : 1.75;
        ctx.setLineDash(axKey === 'z' && !isPreActive ? [] : [6, 4]);
        ctx.beginPath();
        ctx.moveTo(p0[0], p0[1]);
        ctx.lineTo(p1[0], p1[1]);
        ctx.stroke();
        ctx.setLineDash([]);

        // Witness ticks at both endpoints
        ctx.lineWidth = isFocused ? 1.8 : 1.3;
        drawWitnessTick(p0[0], p0[1], dx, dy, isFocused ? 7.5 : 6.0);
        drawWitnessTick(p1[0], p1[1], dx, dy, isFocused ? 7.5 : 6.0);

        if (lenPx > 20) {
          const arrowSz = isFocused ? 7.5 : 6.0;
          drawArrowhead(p0[0], p0[1], p1[0], p1[1], arrowSz, meta.color);
          if (lenPx > 34) {
            drawArrowhead(p1[0], p1[1], p0[0], p0[1], arrowSz, meta.color);
          }
        }
        ctx.restore();

        if (!isOtherDimmed) {
          const mx = (p0[0] + p1[0]) * 0.5;
          const my = (p0[1] + p1[1]) * 0.5;
          if (axKey === 'z') {
            const dz = Math.abs(s1[2] - s0[2]);
            let spanLbl = dz > 0.001
              ? `${s1[2] >= s0[2] ? '+' : '-'}${dz.toFixed(3)} mm → ${wo} Z0`
              : `Z0: ${ax.chip || ax.label}`;
            if (isPreActive) spanLbl += ' (after facing)';
            const metrics = measurePill(spanLbl, { focused: isFocused });
            queuePill({
              text: spanLbl,
              accentColor: meta.color,
              metrics,
              centered: false,
              rx: mx + 12,
              ry: my - metrics.h * 0.5,
              anchorX: mx,
              anchorY: my,
              dirX: 1,
              dirY: 0,
              focused: isFocused,
              alpha,
              priority: isFocused ? 100 : 28,
              drawLeader: false,
            });
          } else {
            const rawSpan = Math.hypot(s1[0] - s0[0], s1[1] - s0[1], s1[2] - s0[2]);
            const spanVal = Number.isFinite(ax.check_span_mm) ? Number(ax.check_span_mm) : rawSpan;
            let spanLbl = spanVal > 0.001
              ? `${meta.short}: ${spanVal.toFixed(3)} mm`
              : `${meta.short}: ${ax.chip || ax.label}`;
            if (isPreActive) spanLbl += ' · after facing';
            const metrics = measurePill(spanLbl, { focused: isFocused });

            if (axKey === 'x') {
              // Offset X0 span pill cleanly ABOVE its span line (and slightly left) so it
              // never collides with the down-right G54/G55 (0,0,0) origin badge.
              let nx = lenPx > 2 ? -dy / lenPx : 0;
              let ny = lenPx > 2 ? dx / lenPx : -1;
              if (ny > 0) {
                nx = -nx;
                ny = -ny;
              }
              if (Math.abs(ny) < 0.35) {
                nx = 0;
                ny = -1;
              }
              const pushDist = boxExtent(nx, ny, metrics.w, metrics.h) + 18;
              queuePill({
                text: spanLbl,
                accentColor: meta.color,
                metrics,
                centered: true,
                cx: mx + nx * pushDist - 8,
                cy: my + ny * pushDist,
                anchorX: mx,
                anchorY: my,
                dirX: nx,
                dirY: ny,
                focused: isFocused,
                alpha,
                priority: isFocused ? 100 : 30,
                drawLeader: true,
              });
            } else if (axKey === 'y') {
              // Anchor Y0 span pill away from y=0 (shifted ~30% toward the -Y end) and outward
              // to the -X side so it never collides with [1] / X = ... or G54/G55 (0,0,0).
              const tBias = s0[1] >= s1[1] ? 0.68 : 0.32;
              const a3 = [
                s0[0] + (s1[0] - s0[0]) * tBias,
                s0[1] + (s1[1] - s0[1]) * tBias,
                s0[2] + (s1[2] - s0[2]) * tBias,
              ];
              const pAnc = project(a3[0], a3[1], a3[2]);
              const sideSign = a3[0] > partCx + 1 ? 1 : -1;
              const pOut = project(a3[0] + sideSign * 12, a3[1], a3[2]);
              const odx = pOut[0] - pAnc[0];
              const ody = pOut[1] - pAnc[1];
              const oLen = Math.hypot(odx, ody);
              const dirX = oLen > 1.5 ? odx / oLen : sideSign;
              const dirY = oLen > 1.5 ? ody / oLen : 0;
              const pushDist = boxExtent(dirX, dirY, metrics.w, metrics.h) + 14;
              queuePill({
                text: spanLbl,
                accentColor: meta.color,
                metrics,
                centered: true,
                cx: pAnc[0] + dirX * pushDist,
                cy: pAnc[1] + dirY * pushDist,
                anchorX: pAnc[0],
                anchorY: pAnc[1],
                dirX,
                dirY,
                focused: isFocused,
                alpha,
                priority: isFocused ? 100 : 29,
                drawLeader: true,
              });
            } else {
              queuePill({
                text: spanLbl,
                accentColor: meta.color,
                metrics,
                centered: true,
                cx: mx,
                cy: my + 16,
                anchorX: mx,
                anchorY: my,
                dirX: 0,
                dirY: 1,
                focused: isFocused,
                alpha,
                priority: isFocused ? 100 : 25,
                drawLeader: false,
              });
            }
          }
        }
      } else if (Number.isFinite(ax.highlight_plane_z) && !isOtherDimmed && Array.isArray(M?.stock_max) && Array.isArray(M?.stock_min)) {
        const pCorner = project(M.stock_max[0], M.stock_min[1], Number(ax.highlight_plane_z));
        let lbl = `${meta.short}: ${ax.chip || ax.label}`;
        if (isPreActive) lbl += ' (after facing)';
        const metrics = measurePill(lbl, { focused: isFocused });
        queuePill({
          text: lbl,
          accentColor: meta.color,
          metrics,
          centered: false,
          rx: pCorner[0] + 10,
          ry: pCorner[1] - metrics.h - 4,
          anchorX: pCorner[0],
          anchorY: pCorner[1],
          dirX: 1,
          dirY: -0.5,
          focused: isFocused,
          alpha,
          priority: isFocused ? 100 : 26,
          drawLeader: false,
        });
      }

      // D. Midpoint marker + dashed projection line to (0,0,0) when distinct
      if (Array.isArray(ax.midpoint) && ax.midpoint.length >= 3) {
        const mp = ax.midpoint;
        const pMid = project(mp[0], mp[1], mp[2]);
        const distOrg = Math.hypot(mp[0], mp[1], mp[2]);

        ctx.save();
        if (distOrg > 0.4) {
          const pOrg = project(0, 0, 0);
          ctx.strokeStyle = meta.color;
          ctx.lineWidth = isFocused ? 1.6 : 1.15;
          ctx.setLineDash([3, 4]);
          ctx.beginPath();
          ctx.moveTo(pMid[0], pMid[1]);
          ctx.lineTo(pOrg[0], pOrg[1]);
          ctx.stroke();
          ctx.setLineDash([]);
          if (Math.hypot(pOrg[0] - pMid[0], pOrg[1] - pMid[1]) > 18) {
            drawArrowhead(pMid[0], pMid[1], pOrg[0], pOrg[1], 5.5, meta.color);
          }
        }

        // Crisp diamond at midpoint
        const dr = isFocused ? 4.8 : 3.8;
        ctx.fillStyle = meta.color;
        ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
        ctx.lineWidth = 1.3;
        ctx.beginPath();
        ctx.moveTo(pMid[0], pMid[1] - dr);
        ctx.lineTo(pMid[0] + dr, pMid[1]);
        ctx.lineTo(pMid[0], pMid[1] + dr);
        ctx.lineTo(pMid[0] - dr, pMid[1]);
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
        ctx.restore();
      }

      // E. Numbered Touch-Point Pins ([1], [2], [3], [4]) + normal approach vector + outward coord pill
      if (Array.isArray(ax.touch_points) && ax.touch_points.length > 0) {
        const center3 = Array.isArray(ax.midpoint) && ax.midpoint.length >= 3
          ? ax.midpoint
          : [partCx, partCy, Number(ax.touch_points[0]?.xyz?.[2] || 0)];

        for (const tp of ax.touch_points) {
          if (!Array.isArray(tp?.xyz) || tp.xyz.length < 3) continue;
          const [tx, ty, tz] = tp.xyz;
          const pt = project(tx, ty, tz);

          // Queue circular [1]..[4] badge AT the exact projected touch point (highest z-order)
          // and register its rect as a fixed obstacle so no coordinate or span pill can cover it.
          const pinR = isFocused ? 9.5 : 8.2;

          // Probe approach arrow along surface normal (ending cleanly at the badge rim)
          if (Array.isArray(tp.normal) && tp.normal.length >= 3) {
            const nLen = Math.hypot(tp.normal[0], tp.normal[1], tp.normal[2]) || 1;
            const nx = tp.normal[0] / nLen;
            const ny = tp.normal[1] / nLen;
            const nz = tp.normal[2] / nLen;
            const pApp = project(tx + nx * 8.5, ty + ny * 8.5, tz + nz * 8.5);
            const adx = pApp[0] - pt[0];
            const ady = pApp[1] - pt[1];
            const aLen = Math.hypot(adx, ady);
            if (aLen > 3) {
              const ux = adx / aLen;
              const uy = ady / aLen;
              const tipX = pt[0] + ux * (pinR + 1.5);
              const tipY = pt[1] + uy * (pinR + 1.5);
              const startDist = Math.max(aLen, pinR + 12);
              const startX = pt[0] + ux * startDist;
              const startY = pt[1] + uy * startDist;
              ctx.save();
              ctx.strokeStyle = meta.color;
              ctx.lineWidth = isFocused ? 2.1 : 1.5;
              ctx.setLineDash(isPreActive ? [3, 3] : []);
              ctx.beginPath();
              ctx.moveTo(startX, startY);
              ctx.lineTo(tipX, tipY);
              ctx.stroke();
              ctx.setLineDash([]);
              drawArrowhead(startX, startY, tipX, tipY, isFocused ? 6.2 : 4.8, meta.color);
              ctx.restore();
            }
          }

          pendingPins.push({
            x: pt[0],
            y: pt[1],
            r: pinR,
            index: tp.index ?? '',
            color: meta.color,
            glow: meta.glow,
            focused: isFocused,
            alpha,
          });
          fixedBoxes.push({
            x: pt[0] - pinR - 3,
            y: pt[1] - pinR - 3,
            w: (pinR + 3) * 2,
            h: (pinR + 3) * 2,
          });

          // Compute genuine outward screen direction away from feature/part center for the coord label
          if (tp.label && !isOtherDimmed && (!isPreActive || isFocused)) {
            let outDx = 0;
            let outDy = -1;
            const vx = tx - center3[0];
            const vy = ty - center3[1];
            const vz = tz - center3[2];
            const vLen = Math.hypot(vx, vy, vz);
            let pOut = null;
            if (vLen > 0.5) {
              pOut = project(tx + (vx / vLen) * 10, ty + (vy / vLen) * 10, tz + (vz / vLen) * 10);
            } else if (Array.isArray(tp.normal) && tp.normal.length >= 3) {
              const nLen = Math.hypot(tp.normal[0], tp.normal[1], tp.normal[2]) || 1;
              pOut = project(
                tx - (tp.normal[0] / nLen) * 10,
                ty - (tp.normal[1] / nLen) * 10,
                tz - (tp.normal[2] / nLen) * 10
              );
            }
            if (pOut) {
              const odx = pOut[0] - pt[0];
              const ody = pOut[1] - pt[1];
              const oLen = Math.hypot(odx, ody);
              if (oLen > 1.5) {
                outDx = odx / oLen;
                outDy = ody / oLen;
              }
            }

            const metrics = measurePill(tp.label, { compact: true, focused: isFocused });
            const pushDist = pinR + 14 + boxExtent(outDx, outDy, metrics.w, metrics.h);
            queuePill({
              text: tp.label,
              accentColor: meta.color,
              metrics,
              compact: true,
              centered: true,
              cx: pt[0] + outDx * pushDist,
              cy: pt[1] + outDy * pushDist,
              anchorX: pt[0],
              anchorY: pt[1],
              anchorRadius: pinR,
              dirX: outDx,
              dirY: outDy,
              focused: isFocused,
              alpha,
              priority: isFocused ? 90 : 20,
              drawLeader: true,
            });
          }
        }
      }

      ctx.restore();
    }

    // PASS 2: Lightweight 2D screen-space bounding-box de-overlap solver across ALL referencing pills
    // against fixed obstacles (G54/G55 origin badge, origin dot, and all [1]-[4] pins) and each other.
    const PAD_X = 4;
    const PAD_Y = 4;
    const MARGIN = 6;
    const occupied = [...fixedBoxes];

    const clampToView = (rx, ry, rw, rh) => {
      const cx = viewW > rw + MARGIN * 2 ? clamp(rx, MARGIN, viewW - rw - MARGIN) : rx;
      const cy = viewH > rh + MARGIN * 2 ? clamp(ry, MARGIN, viewH - rh - MARGIN) : ry;
      return [cx, cy];
    };

    const hitsAny = (rx, ry, rw, rh) => occupied.some(
      (b) => rx < b.x + b.w + PAD_X && rx + rw + PAD_X > b.x && ry < b.y + b.h + PAD_Y && ry + rh + PAD_Y > b.y
    );

    const resolveOrder = [...pendingPills].sort((a, b) => b.priority - a.priority);
    for (const p of resolveOrder) {
      let [rx, ry] = clampToView(p.prefX, p.prefY, p.w, p.h);
      if (!hitsAny(rx, ry, p.w, p.h)) {
        p.x = rx;
        p.y = ry;
        occupied.push({ x: rx, y: ry, w: p.w, h: p.h });
        continue;
      }

      // Build candidate positions: edge-clearing pops around colliding boxes + multi-ring radial search
      const candidates = [];
      const blockers = occupied.filter(
        (b) => rx < b.x + b.w + PAD_X && rx + p.w + PAD_X > b.x && ry < b.y + b.h + PAD_Y && ry + p.h + PAD_Y > b.y
      );
      for (const b of blockers) {
        candidates.push([rx, b.y - p.h - PAD_Y]);
        candidates.push([rx, b.y + b.h + PAD_Y]);
        candidates.push([b.x - p.w - PAD_X, ry]);
        candidates.push([b.x + b.w + PAD_X, ry]);
        candidates.push([b.x - p.w - PAD_X, b.y - p.h - PAD_Y]);
        candidates.push([b.x + b.w + PAD_X, b.y - p.h - PAD_Y]);
        candidates.push([b.x - p.w - PAD_X, b.y + b.h + PAD_Y]);
        candidates.push([b.x + b.w + PAD_X, b.y + b.h + PAD_Y]);
      }

      const baseDirs = [
        [p.dirX, p.dirY],
        [-p.dirY, p.dirX],
        [p.dirY, -p.dirX],
        [0, -1],
        [0, 1],
        [-1, 0],
        [1, 0],
        [-0.707, -0.707],
        [0.707, -0.707],
        [-0.707, 0.707],
        [0.707, 0.707],
      ];
      for (const rad of [16, 28, 42, 58, 76, 98, 124]) {
        for (const [ux, uy] of baseDirs) {
          if (Math.hypot(ux, uy) < 0.1) continue;
          candidates.push([p.prefX + ux * rad, p.prefY + uy * rad]);
        }
      }

      let bestX = rx;
      let bestY = ry;
      let bestScore = Infinity;
      for (const [rawX, rawY] of candidates) {
        const [cx, cy] = clampToView(rawX, rawY, p.w, p.h);
        if (hitsAny(cx, cy, p.w, p.h)) continue;
        const moveDx = cx - p.prefX;
        const moveDy = cy - p.prefY;
        const dist = Math.hypot(moveDx, moveDy);
        const clampPenalty = Math.hypot(cx - rawX, cy - rawY) * 2.0;
        const alignDot = dist > 1e-3 ? (moveDx * p.dirX + moveDy * p.dirY) / dist : 1;
        const dirPenalty = (1 - alignDot) * 8;
        const score = dist + clampPenalty + dirPenalty;
        if (score < bestScore) {
          bestScore = score;
          bestX = cx;
          bestY = cy;
        }
      }

      p.x = bestX;
      p.y = bestY;
      occupied.push({ x: p.x, y: p.y, w: p.w, h: p.h });
    }

    // PASS 3: Render subtle leader ticks, then pills (unfocused first, focused on top),
    // then numbered [1]..[4] touch-point badges last (highest z-order).
    const renderPills = [...pendingPills].sort((a, b) => (a.focused ? 1 : 0) - (b.focused ? 1 : 0));

    for (const p of renderPills) {
      const movedDist = Math.hypot(p.x - p.prefX, p.y - p.prefY);
      if (!p.drawLeader && movedDist < 10) continue;
      const nearX = clamp(p.anchorX, p.x, p.x + p.w);
      const nearY = clamp(p.anchorY, p.y, p.y + p.h);
      const ldx = nearX - p.anchorX;
      const ldy = nearY - p.anchorY;
      const lDist = Math.hypot(ldx, ldy);
      const startR = (p.anchorRadius || 0) + 1.5;
      if (lDist > startR + 2.5) {
        const sx = p.anchorX + (ldx / lDist) * startR;
        const sy = p.anchorY + (ldy / lDist) * startR;
        ctx.save();
        ctx.globalAlpha = p.alpha * 0.72;
        ctx.strokeStyle = p.accentColor;
        ctx.lineWidth = p.focused ? 1.35 : 1.0;
        ctx.beginPath();
        ctx.moveTo(sx, sy);
        ctx.lineTo(nearX, nearY);
        ctx.stroke();
        ctx.restore();
      }
    }

    for (const p of renderPills) {
      ctx.save();
      ctx.globalAlpha = p.alpha;
      ctx.font = p.font;
      ctx.fillStyle = isDark ? 'rgba(9, 14, 24, 0.92)' : 'rgba(255, 255, 255, 0.95)';
      ctx.strokeStyle = p.accentColor;
      ctx.lineWidth = p.focused ? 1.5 : 1.1;
      ctx.beginPath();
      ctx.roundRect(p.x, p.y, p.w, p.h, 4);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = p.accentColor;
      ctx.fillText(p.text, p.x + p.padX, p.y + p.h - 4);
      ctx.restore();
    }

    const renderPins = [...pendingPins].sort((a, b) => (a.focused ? 1 : 0) - (b.focused ? 1 : 0));
    for (const pin of renderPins) {
      ctx.save();
      ctx.globalAlpha = pin.alpha;
      if (pin.focused) {
        ctx.fillStyle = pin.glow;
        ctx.beginPath();
        ctx.arc(pin.x, pin.y, pin.r + 3, 0, Math.PI * 2);
        ctx.fill();
      }
      ctx.fillStyle = isDark ? 'rgba(9, 14, 24, 0.96)' : 'rgba(255, 255, 255, 0.97)';
      ctx.strokeStyle = pin.color;
      ctx.lineWidth = pin.focused ? 2.0 : 1.6;
      ctx.beginPath();
      ctx.arc(pin.x, pin.y, pin.r, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = pin.color;
      ctx.font = pin.focused ? '700 10.5px monospace' : '700 9.5px monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(String(pin.index), pin.x, pin.y + 0.5);
      ctx.restore();
    }
  }

  _drawLathe2DReferencingOverlays(ctx, W, H, toX, toY, originY, setup, L, isDark) {
    const ref = setup?.referencing;
    if (!ref || !Array.isArray(ref.axes) || ref.axes.length === 0) return;

    const wo = ref.work_offset || `G${53 + (setup?.setup_index || 1)}`;
    const orderedAxes = [...ref.axes].sort((a, b) => {
      const aF = this._focusedRefAxis === String(a.axis || '').toLowerCase() ? 1 : 0;
      const bF = this._focusedRefAxis === String(b.axis || '').toLowerCase() ? 1 : 0;
      return aF - bF;
    });

    const drawLatheBadge = (x, y, text, color, focused) => {
      if (!text) return;
      ctx.save();
      ctx.font = focused ? '700 10.5px monospace' : '700 10px monospace';
      const w = ctx.measureText(text).width + 12;
      const h = 18;
      const rx = clamp(x, 12, Math.max(12, W - w - 12));
      const ry = clamp(y, 50, Math.max(50, H - h - 42));
      ctx.fillStyle = isDark ? 'rgba(9, 14, 24, 0.92)' : 'rgba(255, 255, 255, 0.95)';
      ctx.strokeStyle = color;
      ctx.lineWidth = focused ? 1.6 : 1.15;
      ctx.beginPath();
      ctx.roundRect(rx, ry, w, h, 4);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = color;
      ctx.fillText(text, rx + 6, ry + 12.5);
      ctx.restore();
    };

    for (const ax of orderedAxes) {
      const axKey = String(ax.axis || '').toLowerCase();
      const meta = this._refAxisMeta(axKey, isDark);
      const isFocused = this._focusedRefAxis === axKey;
      const isOtherDimmed = Boolean(this._focusedRefAxis && !isFocused);
      const alpha = isOtherDimmed ? 0.18 : 1.0;

      ctx.save();
      ctx.globalAlpha = alpha;

      if (axKey === 'x') {
        // X0 Spindle Centerline highlight + origin crosshair + callout badge
        if (isFocused) {
          ctx.strokeStyle = meta.glow;
          ctx.lineWidth = 6.5;
          ctx.beginPath();
          ctx.moveTo(20, originY);
          ctx.lineTo(W - 20, originY);
          ctx.stroke();
        }
        ctx.strokeStyle = meta.color;
        ctx.lineWidth = isFocused ? 2.2 : 1.35;
        ctx.setLineDash([10, 4, 2, 4]);
        ctx.beginPath();
        ctx.moveTo(20, originY);
        ctx.lineTo(W - 20, originY);
        ctx.stroke();
        ctx.setLineDash([]);

        // Centerline crosshair at Z=0, X=0
        const ox = toX(0);
        ctx.fillStyle = meta.color;
        ctx.strokeStyle = isDark ? '#0f172a' : '#ffffff';
        ctx.lineWidth = 1.3;
        ctx.beginPath();
        ctx.arc(ox, originY, isFocused ? 4.5 : 3.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();

        if (!isOtherDimmed) {
          const badgeX = Math.min(toX(L.z_max_mm || 0) + 14, W - 165);
          const lbl = `X0 · ${ax.chip || 'Spindle CL'}`;
          drawLatheBadge(badgeX, originY - 24, lbl, meta.color, isFocused);
        }
      } else if (axKey === 'z') {
        // Z0 datum face vertical plane + ticks + callout badge
        const z0x = toX(0);
        if (isFocused) {
          ctx.strokeStyle = meta.glow;
          ctx.lineWidth = 7.0;
          ctx.beginPath();
          ctx.moveTo(z0x, 52);
          ctx.lineTo(z0x, H - 34);
          ctx.stroke();
        }
        ctx.strokeStyle = meta.color;
        ctx.lineWidth = isFocused ? 2.4 : 1.6;
        ctx.beginPath();
        ctx.moveTo(z0x, 52);
        ctx.lineTo(z0x, H - 34);
        ctx.stroke();

        // Witness ticks at top and bottom of Z0 line
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(z0x - 6, 52); ctx.lineTo(z0x + 6, 52);
        ctx.moveTo(z0x - 6, H - 34); ctx.lineTo(z0x + 6, H - 34);
        ctx.stroke();

        // Optional Z offset span (e.g. from jaw face / chuck face to Z0)
        if (Array.isArray(ax.span_line) && ax.span_line.length === 2) {
          const xA = toX(ax.span_line[0][2]);
          const xB = toX(ax.span_line[1][2]);
          if (Math.abs(xB - xA) > 10) {
            const sy = 76;
            ctx.strokeStyle = meta.color;
            ctx.lineWidth = isFocused ? 1.8 : 1.25;
            ctx.setLineDash([5, 3]);
            ctx.beginPath();
            ctx.moveTo(xA, sy);
            ctx.lineTo(xB, sy);
            ctx.stroke();
            ctx.setLineDash([]);
            ctx.beginPath();
            ctx.moveTo(xA, sy - 5); ctx.lineTo(xA, sy + 5);
            ctx.moveTo(xB, sy - 5); ctx.lineTo(xB, sy + 5);
            ctx.stroke();
          }
        }

        if (!isOtherDimmed) {
          const lbl = `${wo} Z0 · ${ax.chip || ax.label || 'Part Face'}`;
          drawLatheBadge(z0x + 6, 52, lbl, meta.color, isFocused);
        }
      } else if (axKey === 'c' || axKey === 'rot') {
        const ox = toX(0);
        ctx.strokeStyle = meta.color;
        ctx.lineWidth = isFocused ? 2.0 : 1.3;
        ctx.beginPath();
        ctx.arc(ox, originY, isFocused ? 14 : 10, -Math.PI * 0.4, Math.PI * 0.4);
        ctx.stroke();
        if (!isOtherDimmed) {
          drawLatheBadge(ox + 10, originY + 12, `${meta.short} · ${ax.chip || ax.label}`, meta.color, isFocused);
        }
      }

      ctx.restore();
    }
  }

  _drawLathe3DReferencingOverlays(ctx, project, setup, L, isDark) {
    const ref = setup?.referencing;
    if (!ref || !Array.isArray(ref.axes) || ref.axes.length === 0) return;

    const wo = ref.work_offset || `G${53 + (setup?.setup_index || 1)}`;
    const stockR = (L.stock_dia_mm || 40) * 0.5;
    const zMin = Number.isFinite(L.z_min_mm) ? L.z_min_mm : -60;
    const zMax = Number.isFinite(L.z_max_mm) ? L.z_max_mm : 0;

    for (const ax of ref.axes) {
      const axKey = String(ax.axis || '').toLowerCase();
      const meta = this._refAxisMeta(axKey, isDark);
      const isFocused = this._focusedRefAxis === axKey;
      const isOtherDimmed = Boolean(this._focusedRefAxis && !isFocused);
      ctx.save();
      ctx.globalAlpha = isOtherDimmed ? 0.18 : 1.0;

      if (axKey === 'x') {
        const p0 = project(zMin - 8, 0, 0);
        const p1 = project(zMax + 14, 0, 0);
        ctx.strokeStyle = meta.color;
        ctx.lineWidth = isFocused ? 2.4 : 1.4;
        ctx.setLineDash([8, 4, 2, 4]);
        ctx.beginPath();
        ctx.moveTo(p0[0], p0[1]);
        ctx.lineTo(p1[0], p1[1]);
        ctx.stroke();
        ctx.setLineDash([]);
        if (!isOtherDimmed) {
          this._drawDatumPill(ctx, p1[0], p1[1], `X0 · ${ax.chip || 'Spindle CL'}`, meta.color, isDark);
        }
      } else if (axKey === 'z') {
        const ringR = stockR * 1.12;
        ctx.strokeStyle = meta.color;
        ctx.lineWidth = isFocused ? 2.4 : 1.5;
        ctx.beginPath();
        const segsN = 32;
        for (let k = 0; k <= segsN; k++) {
          const ang = (k / segsN) * Math.PI * 2;
          const pt = project(0, Math.sin(ang) * ringR, Math.cos(ang) * ringR);
          if (k === 0) ctx.moveTo(pt[0], pt[1]);
          else ctx.lineTo(pt[0], pt[1]);
        }
        ctx.stroke();
        if (!isOtherDimmed) {
          const topPt = project(0, 0, ringR);
          this._drawDatumPill(ctx, topPt[0], topPt[1], `${wo} Z0 · ${ax.chip || 'Part Face'}`, meta.color, isDark);
        }
      }
      ctx.restore();
    }
  }

  _renderMillCad2DFallback(ctx, project, cad, M, fullCount, isDark) {
    const state = evaluateCadMillState(cad, M, fullCount);
    const traceLoop = (loop, z) => {
      if (!loop || loop.length < 3) return false;
      ctx.beginPath();
      for (let i = 0; i < loop.length; i++) {
        const p = project(loop[i][0], loop[i][1], z);
        if (i === 0) ctx.moveTo(p[0], p[1]);
        else ctx.lineTo(p[0], p[1]);
      }
      ctx.closePath();
      return true;
    };

    const edgeCol = isDark ? 'rgba(15, 23, 42, 0.88)' : 'rgba(30, 41, 59, 0.82)';
    const topFill = state.wasFaced
      ? (isDark ? '#cbd5e1' : '#dce4ee')
      : (isDark ? '#94a3b8' : '#b8c4d2');
    const tabFill = isDark ? '#7d92aa' : '#9ab0c7';
    const wallFill = isDark ? '#64748b' : '#8598ad';
    const pocketFill = isDark ? '#58718a' : '#7a95b0';
    const throughFill = isDark ? '#0f172a' : '#e2e8f0';
    const chamferFill = isDark ? '#e2e8f0' : '#f1f5f9';
    const holeFill = isDark ? '#1e293b' : '#475569';
    const tapFill = isDark ? '#1d3557' : '#334e68';

    ctx.save();
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';

    if (state.stockForm === 'cylinder_x') {
      const r = (cad.stock_dia_mm || Math.max(state.yMax - state.yMin, state.zMax - state.zMin) || 30) * 0.5;
      const bodyLoop = [
        [state.xMin, -r],
        [state.xMax, -r],
        [state.xMax, r],
        [state.xMin, r],
      ];
      if (traceLoop(bodyLoop, 0)) {
        ctx.fillStyle = topFill;
        ctx.strokeStyle = edgeCol;
        ctx.lineWidth = 1.25;
        ctx.fill();
        ctx.stroke();
      }
      ctx.restore();
      return;
    }

    const {
      zMin,
      zTop,
      stockRect,
      hasCarrierTab,
      zOuterBot,
      effOuterCh,
      outerLoop,
      outerTopRimLoop,
      pocketEntries,
      holeMeshList,
      inheritedThroughPockets,
      inheritedThroughMeshList,
    } = state;

    // 1. Carrier tab / lower stock outline
    if (hasCarrierTab) {
      if (traceLoop(stockRect, zMin)) {
        ctx.fillStyle = wallFill;
        ctx.fill();
      }
      if (traceLoop(stockRect, zOuterBot)) {
        ctx.fillStyle = tabFill;
        ctx.strokeStyle = edgeCol;
        ctx.lineWidth = 1.1;
        ctx.fill();
        ctx.stroke();
      }
    }

    // 2. Subtle side wall projection when tilted away from Top view
    if (outerLoop.length >= 3 && Math.abs(Math.cos(this.pitch)) > 0.08) {
      ctx.fillStyle = wallFill;
      for (let i = 0; i < outerLoop.length; i++) {
        const a = outerLoop[i];
        const b = outerLoop[(i + 1) % outerLoop.length];
        const p0 = project(a[0], a[1], zOuterBot);
        const p1 = project(b[0], b[1], zOuterBot);
        const p2 = project(b[0], b[1], zTop - effOuterCh);
        const p3 = project(a[0], a[1], zTop - effOuterCh);
        const area2 = (p1[0] - p0[0]) * (p2[1] - p0[1]) - (p1[1] - p0[1]) * (p2[0] - p0[0]);
        if (area2 < 0) {
          ctx.beginPath();
          ctx.moveTo(p0[0], p0[1]);
          ctx.lineTo(p1[0], p1[1]);
          ctx.lineTo(p2[0], p2[1]);
          ctx.lineTo(p3[0], p3[1]);
          ctx.closePath();
          ctx.fill();
        }
      }
    }

    // 3. Outer body + chamfer bevel + top face
    if (effOuterCh > 0 && traceLoop(outerLoop, zTop - effOuterCh)) {
      ctx.fillStyle = chamferFill;
      ctx.strokeStyle = edgeCol;
      ctx.lineWidth = 1.15;
      ctx.fill();
      ctx.stroke();
    }
    if (traceLoop(outerTopRimLoop, zTop)) {
      ctx.fillStyle = topFill;
      ctx.strokeStyle = edgeCol;
      ctx.lineWidth = 1.25;
      ctx.fill();
      ctx.stroke();
    }

    // 4. Pockets & rounded slots (outermost to innermost) with true end-mill corner radii & islands
    for (const pe of pocketEntries) {
      if (pe.effInCh > 0 && traceLoop(pe.topRimLoop, pe.hostZ)) {
        ctx.fillStyle = chamferFill;
        ctx.strokeStyle = edgeCol;
        ctx.lineWidth = 0.95;
        ctx.fill();
        ctx.stroke();
      }
      const openZ = pe.effInCh > 0 ? pe.hostZ - pe.effInCh : pe.hostZ;
      if (traceLoop(pe.loop, openZ)) {
        ctx.fillStyle = pe.isThrough ? throughFill : pocketFill;
        ctx.strokeStyle = edgeCol;
        ctx.lineWidth = 1.1;
        ctx.fill();
        ctx.stroke();
      }
      if (!pe.isThrough && Math.abs(Math.cos(this.pitch)) > 0.08 && traceLoop(pe.loop, pe.zFloor)) {
        ctx.strokeStyle = isDark ? 'rgba(15, 23, 42, 0.45)' : 'rgba(30, 41, 59, 0.40)';
        ctx.lineWidth = 0.8;
        ctx.stroke();
      }
      for (const isl of pe.islands) {
        if (traceLoop(isl.loop, pe.hostZ)) {
          ctx.fillStyle = topFill;
          ctx.strokeStyle = edgeCol;
          ctx.lineWidth = 1.1;
          ctx.fill();
          ctx.stroke();
        }
      }
    }

    // 5. Inherited through-pockets and through-holes (Op 2+)
    for (const itp of inheritedThroughPockets) {
      if (itp.capped) continue;
      if (traceLoop(itp.loop, itp.zTop)) {
        ctx.fillStyle = throughFill;
        ctx.strokeStyle = edgeCol;
        ctx.lineWidth = 1.1;
        ctx.fill();
        ctx.stroke();
      }
      for (const islLoop of itp.islands) {
        if (traceLoop(islLoop, itp.zTop)) {
          ctx.fillStyle = topFill;
          ctx.strokeStyle = edgeCol;
          ctx.lineWidth = 1.0;
          ctx.fill();
          ctx.stroke();
        }
      }
    }
    for (const ith of inheritedThroughMeshList) {
      if (ith.capped) continue;
      if (traceLoop(ith.loop, ith.zTop)) {
        ctx.fillStyle = throughFill;
        ctx.strokeStyle = edgeCol;
        ctx.lineWidth = 1.05;
        ctx.fill();
        ctx.stroke();
      }
    }

    // 6. Drilled / tapped / countersunk holes (true analytical circles + bevel rings)
    for (const hm of holeMeshList) {
      if (hm.rSpot > hm.rCyl + 0.05) {
        if (traceLoop(hm.rimLoop, hm.hostZ)) {
          ctx.fillStyle = chamferFill;
          ctx.strokeStyle = edgeCol;
          ctx.lineWidth = 0.95;
          ctx.fill();
          ctx.stroke();
        }
      }
      if (hm.rCyl > 0.05) {
        const tanHalf = Math.tan(((hm.spotAngle * 0.5) * Math.PI) / 180);
        const bevelH = hm.rSpot > hm.rCyl + 0.05
          ? (hm.rSpot - hm.rCyl) / Math.max(0.2, tanHalf)
          : 0;
        const cylTopZ = Math.max(zMin + 0.02, hm.hostZ - bevelH);
        const cylLoop = tessellateContour2D(
          { shape: 'circle', cx: hm.x, cy: hm.y, dia: hm.rCyl * 2 },
          0,
          { circleSegs: 36 }
        );
        if (traceLoop(cylLoop, cylTopZ)) {
          ctx.fillStyle = hm.isThrough ? throughFill : (hm.isTapped ? tapFill : holeFill);
          ctx.strokeStyle = edgeCol;
          ctx.lineWidth = 1.05;
          ctx.fill();
          ctx.stroke();
        }
      } else if (hm.rSpot > 0.05 && traceLoop(hm.rimLoop, hm.hostZ)) {
        ctx.fillStyle = holeFill;
        ctx.strokeStyle = edgeCol;
        ctx.lineWidth = 0.95;
        ctx.fill();
        ctx.stroke();
      }
    }

    ctx.restore();
  }

  _renderMill2DFallback(ctx, project, heights, M, cosY, sinY, isDark) {
    const [xMin, yMin, zMin] = M.stock_min;
    const [xMax, yMax, zMax] = M.stock_max;
    const nx = M.nx;
    const ny = M.ny;
    // Full grid up to 30k cells; otherwise min-Z block-pooled with high 160-cell cap so
    // small holes and slots are never dropped by point-sampling decimation.
    const step = nx * ny <= 30000 ? 1 : Math.max(1, Math.ceil(Math.max(nx, ny) / 160));
    const dx = (xMax - xMin) / nx;
    const dy = (yMax - yMin) / ny;
    const zSpan = Math.max(1, zMax - zMin);

    const xInc = sinY >= 0 ? step : -step;
    const yInc = cosY >= 0 ? step : -step;
    const ixStart = xInc > 0 ? 0 : Math.floor((nx - 1) / step) * step;
    const iyStart = yInc > 0 ? 0 : Math.floor((ny - 1) / step) * step;

    const decoded2d = this._getDecodedMillGrids(M);
    const bot2d = decoded2d.bottom;

    ctx.save();
    ctx.lineWidth = 0.85;
    ctx.lineJoin = 'miter';
    for (let iy = iyStart; yInc > 0 ? iy < ny : iy >= 0; iy += yInc) {
      const iyEnd = Math.min(ny, iy + step);
      const y0 = yMin + iy * dy;
      const y1 = yMin + iyEnd * dy;
      for (let ix = ixStart; xInc > 0 ? ix < nx : ix >= 0; ix += xInc) {
        const ixEnd = Math.min(nx, ix + step);
        // Min-Z block pooling across every cell in [ix..ixEnd, iy..iyEnd]
        let z = Infinity;
        let zb = zMin;
        for (let sy = iy; sy < iyEnd; sy++) {
          const rowOff = sy * nx;
          for (let sx = ix; sx < ixEnd; sx++) {
            const idx = rowOff + sx;
            const cz = heights[idx];
            if (cz < z) {
              z = cz;
              zb = bot2d ? bot2d[idx] : zMin;
            }
          }
        }
        if (z <= zb + 0.04) continue;
        const x0 = xMin + ix * dx;
        const x1 = xMin + ixEnd * dx;
        const norm = clamp((z - zMin) / zSpan, 0, 1);
        const r = Math.round(lerp(60, 195, norm));
        const g = Math.round(lerp(110, 215, norm));
        const b = Math.round(lerp(155, 232, norm));
        const p00 = project(x0, y0, z);
        const p10 = project(x1, y0, z);
        const p11 = project(x1, y1, z);
        const p01 = project(x0, y1, z);
        const col = `rgb(${r},${g},${b})`;
        ctx.fillStyle = col;
        ctx.strokeStyle = col;
        ctx.beginPath();
        ctx.moveTo(p00[0], p00[1]);
        ctx.lineTo(p10[0], p10[1]);
        ctx.lineTo(p11[0], p11[1]);
        ctx.lineTo(p01[0], p01[1]);
        ctx.closePath();
        ctx.fill();
        // Matching stroke eliminates subpixel seams between adjacent heightfield quads
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  _drawBox3D(ctx, project, x0, x1, y0, y1, z0, z1, fill, stroke) {
    const v = [
      project(x0, y0, z0), project(x1, y0, z0), project(x1, y1, z0), project(x0, y1, z0),
      project(x0, y0, z1), project(x1, y0, z1), project(x1, y1, z1), project(x0, y1, z1),
    ];
    const faces = [
      [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7],
    ];
    ctx.save();
    ctx.fillStyle = fill;
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 1;
    for (const f of faces) {
      ctx.beginPath();
      ctx.moveTo(v[f[0]][0], v[f[0]][1]);
      ctx.lineTo(v[f[1]][0], v[f[1]][1]);
      ctx.lineTo(v[f[2]][0], v[f[2]][1]);
      ctx.lineTo(v[f[3]][0], v[f[3]][1]);
      ctx.closePath();
      ctx.fill();
      ctx.stroke();
    }
    ctx.restore();
  }

  _drawWireBox3D(ctx, project, x0, x1, y0, y1, z0, z1, stroke) {
    const v = [
      project(x0, y0, z0), project(x1, y0, z0), project(x1, y1, z0), project(x0, y1, z0),
      project(x0, y0, z1), project(x1, y0, z1), project(x1, y1, z1), project(x0, y1, z1),
    ];
    const edges = [
      [0, 1], [1, 2], [2, 3], [3, 0],
      [4, 5], [5, 6], [6, 7], [7, 4],
      [0, 4], [1, 5], [2, 6], [3, 7],
    ];
    ctx.save();
    ctx.strokeStyle = stroke;
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = 1;
    ctx.beginPath();
    for (const [a, b] of edges) {
      ctx.moveTo(v[a][0], v[a][1]);
      ctx.lineTo(v[b][0], v[b][1]);
    }
    ctx.stroke();
    ctx.restore();
  }

  _drawAxesTriad(ctx, ox, oy, cosY, sinY, cosP, sinP, isIntegrex = false, workOffsetLabel = '') {
    const len = 22;
    const axes = isIntegrex
      ? [
        { vec: [0, 0, 1], color: '#f87171', label: 'X' },
        { vec: [0, -1, 0], color: '#4ade80', label: 'Y' },
        { vec: [1, 0, 0], color: '#38bdf8', label: 'Z' },
      ]
      : [
        { vec: [1, 0, 0], color: '#f87171', label: 'X' },
        { vec: [0, 1, 0], color: '#4ade80', label: 'Y' },
        { vec: [0, 0, 1], color: '#38bdf8', label: 'Z' },
      ];
    ctx.save();
    ctx.font = '700 10px monospace';
    for (const a of axes) {
      const [rx, ry, rz] = a.vec;
      const x1 = rx * cosY - ry * sinY;
      const y1 = rx * sinY + ry * cosY;
      const y2 = y1 * sinP + rz * cosP;
      const ex = ox + x1 * len;
      const ey = oy - y2 * len;
      ctx.strokeStyle = a.color;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      ctx.moveTo(ox, oy);
      ctx.lineTo(ex, ey);
      ctx.stroke();
      ctx.fillStyle = a.color;
      ctx.fillText(a.label, ex + 2, ey + 3);
    }
    if (workOffsetLabel) {
      ctx.font = '700 9.5px monospace';
      ctx.fillStyle = this.theme === 'light' ? '#475569' : '#94a3b8';
      ctx.fillText(String(workOffsetLabel), ox - 10, oy + 20);
    }
    ctx.restore();
  }

  _drawCrashMarker(ctx, W, H, x, y, collision, isDark) {
    const pulse = 0.5 + 0.5 * Math.sin(this._pulsePhase);
    const outerR = 11 + pulse * 10;

    this._hitCrashBoxes.push({ x, y, r: 16, collision });

    ctx.save();
    ctx.strokeStyle = `rgba(239, 68, 68, ${(0.85 - pulse * 0.5).toFixed(2)})`;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(x, y, outerR, 0, Math.PI * 2);
    ctx.stroke();

    ctx.fillStyle = '#ef4444';
    ctx.beginPath();
    ctx.arc(x, y, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    ctx.stroke();

    const coordTxt =
      collision.dia != null
        ? `Ø${collision.dia.toFixed(1)} Z${(collision.z || 0).toFixed(1)}`
        : `X${(collision.x || 0).toFixed(1)} Y${(collision.y || 0).toFixed(1)} Z${(collision.z || 0).toFixed(1)}`;
    const title = `${collision.code} · ${collision.kind.replace(/_/g, ' ')}`;
    const sub = `L${collision.source_line} @ ${coordTxt}`;

    ctx.font = '700 11px monospace';
    const w1 = ctx.measureText(title).width;
    ctx.font = '10.5px monospace';
    const w2 = ctx.measureText(sub).width;
    const boxW = Math.max(w1, w2) + 16;
    const boxH = 34;

    let bx = x + 16;
    let by = y - boxH - 10;
    if (bx + boxW > W - 10) bx = x - boxW - 16;
    if (by < 48) by = y + 14;
    bx = clamp(bx, 10, W - boxW - 10);
    by = clamp(by, 48, H - boxH - 36);

    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(bx + (bx > x ? 0 : boxW), by + boxH * 0.5);
    ctx.stroke();

    ctx.fillStyle = isDark ? 'rgba(30, 10, 14, 0.94)' : 'rgba(254, 242, 242, 0.96)';
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(bx, by, boxW, boxH, 5);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = isDark ? '#fca5a5' : '#b91c1c';
    ctx.font = '700 11px monospace';
    ctx.fillText(title, bx + 8, by + 14);
    ctx.fillStyle = isDark ? '#e2e8f0' : '#450a0a';
    ctx.font = '10.5px monospace';
    ctx.fillText(sub, bx + 8, by + 27);
    ctx.restore();
  }

  _drawStepMismatchPins(ctx, W, H, project, isDark) {
    if (!this.showStepDiff || !this.stepDeviation?.available || this.setupIdx !== 0) return;
    const d = this.stepDeviation;
    const isLathe = d.flavor === 'lathe';
    const pins = [];
    if (d.overcutPct > 0 && Array.isArray(d.worstOvercutPos)) {
      pins.push({
        pos: d.worstOvercutPos,
        label: isLathe
          ? `-${d.maxOvercutMm.toFixed(2)}mm radial gouge`
          : `-${d.maxOvercutMm.toFixed(2)}mm gouge`,
        color: '#f52438',
        bg: isDark ? 'rgba(42, 10, 14, 0.92)' : 'rgba(255, 241, 242, 0.95)',
        dy: -30,
      });
    }
    if (d.uncutPct > 0 && Array.isArray(d.worstUncutPos)) {
      pins.push({
        pos: d.worstUncutPos,
        label: isLathe
          ? `+${d.maxUncutMm.toFixed(2)}mm radial uncut`
          : `+${d.maxUncutMm.toFixed(2)}mm uncut stock`,
        color: '#fa5738',
        bg: isDark ? 'rgba(44, 16, 10, 0.92)' : 'rgba(255, 244, 240, 0.95)',
        dy: pins.length > 0 ? 28 : -30,
      });
    }
    if (pins.length === 0) return;

    ctx.save();
    ctx.font = '600 11px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace';
    for (const pin of pins) {
      const p = project(pin.pos[0], pin.pos[1], pin.pos[2]);
      if (!p || !Number.isFinite(p[0]) || !Number.isFinite(p[1])) continue;
      const px = p[0], py = p[1];
      const textW = ctx.measureText(pin.label).width;
      const boxW = textW + 14;
      const boxH = 21;
      const bx = clamp(px + 14, 8, Math.max(8, W - boxW - 8));
      const by = clamp(py + pin.dy - boxH * 0.5, 8, Math.max(8, H - boxH - 8));

      // Leader line
      ctx.beginPath();
      ctx.strokeStyle = pin.color;
      ctx.lineWidth = 1.5;
      ctx.moveTo(px, py);
      ctx.lineTo(bx, by + boxH * 0.5);
      ctx.stroke();

      // Anchor dot
      ctx.beginPath();
      ctx.arc(px, py, 4.5, 0, Math.PI * 2);
      ctx.fillStyle = pin.color;
      ctx.fill();
      ctx.lineWidth = 1.5;
      ctx.strokeStyle = '#ffffff';
      ctx.stroke();

      // Pill label
      ctx.fillStyle = pin.bg;
      ctx.strokeStyle = pin.color;
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.roundRect ? ctx.roundRect(bx, by, boxW, boxH, 4) : ctx.rect(bx, by, boxW, boxH);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = isDark ? '#ffffff' : '#991b1b';
      ctx.textBaseline = 'middle';
      ctx.fillText(pin.label, bx + 7, by + boxH * 0.5 + 0.5);
    }
    ctx.restore();
  }

  _drawGougeMarker(ctx, W, H, x, y, gouge, isDark) {
    const pulse = 0.5 + 0.5 * Math.sin(this._pulsePhase + 1.2);
    const outerR = 11 + pulse * 10;

    this._hitGougeBoxes.push({ x, y, r: 16, gouge });

    ctx.save();
    ctx.strokeStyle = `rgba(236, 72, 153, ${(0.88 - pulse * 0.5).toFixed(2)})`;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    ctx.arc(x, y, outerR, 0, Math.PI * 2);
    ctx.stroke();

    // Diamond core (visually distinct from circular crash dot)
    ctx.fillStyle = '#ec4899';
    ctx.beginPath();
    ctx.moveTo(x, y - 7);
    ctx.lineTo(x + 7, y);
    ctx.lineTo(x, y + 7);
    ctx.lineTo(x - 7, y);
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.5;
    ctx.stroke();

    const depth = Number(gouge.depth_mm || 0).toFixed(2);
    const ruleNice = String(gouge.rule || 'part_gouge')
      .replace(/^part_gouge_/, '')
      .replace(/_/g, ' ');
    const title = `CNC-GC06 · GOUGE -${depth}mm`;
    const sub = `NC L${gouge.gcode_line || 1} · ${ruleNice}`;

    ctx.font = '700 11px monospace';
    const w1 = ctx.measureText(title).width;
    ctx.font = '10.5px monospace';
    const w2 = ctx.measureText(sub).width;
    const boxW = Math.max(w1, w2) + 16;
    const boxH = 34;

    let bx = x + 16;
    let by = y - boxH - 10;
    if (bx + boxW > W - 10) bx = x - boxW - 16;
    if (by < 48) by = y + 14;
    bx = clamp(bx, 10, W - boxW - 10);
    by = clamp(by, 48, H - boxH - 36);

    ctx.strokeStyle = '#ec4899';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(bx + (bx > x ? 0 : boxW), by + boxH * 0.5);
    ctx.stroke();

    ctx.fillStyle = isDark ? 'rgba(36, 10, 28, 0.95)' : 'rgba(253, 242, 248, 0.96)';
    ctx.strokeStyle = '#ec4899';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(bx, by, boxW, boxH, 5);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = isDark ? '#f9a8d4' : '#9d174d';
    ctx.font = '700 11px monospace';
    ctx.fillText(title, bx + 8, by + 14);
    ctx.fillStyle = isDark ? '#e2e8f0' : '#500724';
    ctx.font = '10.5px monospace';
    ctx.fillText(sub, bx + 8, by + 27);
    ctx.restore();
  }

  _drawDivergenceMarker(ctx, W, H, x, y, div, isDark) {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    const pulse = 0.5 + 0.5 * Math.sin(this._pulsePhase * 1.1 + 0.6);
    const outerR = 11 + pulse * 10;

    this._hitDivergenceBoxes.push({ x, y, r: 16, divergence: div });

    ctx.save();
    ctx.strokeStyle = `rgba(249, 115, 22, ${(0.90 - pulse * 0.52).toFixed(2)})`;
    ctx.lineWidth = 2.4;
    ctx.beginPath();
    ctx.arc(x, y, outerR, 0, Math.PI * 2);
    ctx.stroke();

    // High-contrast warning triangle core
    ctx.fillStyle = '#f97316';
    ctx.beginPath();
    ctx.moveTo(x, y - 8);
    ctx.lineTo(x + 7.5, y + 6);
    ctx.lineTo(x - 7.5, y + 6);
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.4;
    ctx.stroke();

    const devMm = Number(div.deviation_mm || 0).toFixed(2);
    const title = `Δ ${devMm}mm · NC L${div.gcode_line || 1}`;
    const rawReason = String(div.reason || 'Plan vs G-Code divergence');
    const sub = rawReason.length > 34 ? `${rawReason.slice(0, 33)}…` : rawReason;

    ctx.font = '700 11px monospace';
    const w1 = ctx.measureText(title).width;
    ctx.font = '10px monospace';
    const w2 = ctx.measureText(sub).width;
    const boxW = Math.max(w1, w2) + 16;
    const boxH = 34;

    let bx = x + 16;
    let by = y - boxH - 10;
    if (bx + boxW > W - 10) bx = x - boxW - 16;
    if (by < 48) by = y + 14;
    bx = clamp(bx, 10, W - boxW - 10);
    by = clamp(by, 48, H - boxH - 36);

    ctx.strokeStyle = '#f97316';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(bx + (bx > x ? 0 : boxW), by + boxH * 0.5);
    ctx.stroke();

    ctx.fillStyle = isDark ? 'rgba(38, 18, 6, 0.95)' : 'rgba(255, 247, 237, 0.96)';
    ctx.strokeStyle = '#f97316';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(bx, by, boxW, boxH, 5);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = isDark ? '#fdba74' : '#9a3412';
    ctx.font = '700 11px monospace';
    ctx.fillText(title, bx + 8, by + 14);
    ctx.fillStyle = isDark ? '#f1f5f9' : '#431407';
    ctx.font = '10px monospace';
    ctx.fillText(sub, bx + 8, by + 27);
    ctx.restore();
  }

  /* ===== LEVEL 1 & LEVEL 2 DIAGNOSTIC PINS + COLLISION-ZONE OVERLAYS ===== */

  _drawHatchedPolygon(ctx, pts, fillStyle, strokeStyle, hatchStyle, lineWidth = 2.0) {
    if (!Array.isArray(pts) || pts.length < 3) return;
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (const p of pts) {
      if (!p || !Number.isFinite(p[0]) || !Number.isFinite(p[1])) return;
      if (p[0] < minX) minX = p[0];
      if (p[0] > maxX) maxX = p[0];
      if (p[1] < minY) minY = p[1];
      if (p[1] > maxY) maxY = p[1];
    }
    const buildPath = () => {
      ctx.beginPath();
      ctx.moveTo(pts[0][0], pts[0][1]);
      for (let i = 1; i < pts.length; i++) {
        ctx.lineTo(pts[i][0], pts[i][1]);
      }
      ctx.closePath();
    };

    ctx.save();
    buildPath();
    ctx.fillStyle = fillStyle;
    ctx.fill();

    // Diagonal hatch lines clipped inside polygon
    ctx.save();
    buildPath();
    ctx.clip();
    ctx.strokeStyle = hatchStyle;
    ctx.lineWidth = 1.1;
    const span = (maxX - minX) + (maxY - minY);
    const step = 6;
    ctx.beginPath();
    for (let d = -span; d <= span; d += step) {
      ctx.moveTo(minX + d, maxY + 4);
      ctx.lineTo(minX + d + (maxY - minY) + 8, minY - 4);
    }
    ctx.stroke();
    ctx.restore();

    // Crisp glowing outline
    buildPath();
    ctx.strokeStyle = strokeStyle;
    ctx.lineWidth = lineWidth;
    ctx.lineJoin = 'round';
    ctx.shadowColor = strokeStyle;
    ctx.shadowBlur = 6;
    ctx.stroke();
    ctx.restore();
  }

  _drawDiagnosticPin(ctx, W, H, x, y, diag, isDark, indexOffset = 0) {
    if (!Number.isFinite(x) || !Number.isFinite(y)) return;
    const isWarn = diag.severity === 'warning';
    const isFocused = diag === this.focusedDiagnostic;
    const isHovered = diag === this.hoveredDiagnostic;
    const pulse = 0.5 + 0.5 * Math.sin(this._pulsePhase + indexOffset * 0.9);

    const accent = isWarn ? '#f59e0b' : '#ef4444';
    const rgb = isWarn ? '245, 158, 11' : '239, 68, 68';
    const bg = isWarn
      ? (isDark ? 'rgba(38, 24, 6, 0.94)' : 'rgba(255, 251, 235, 0.96)')
      : (isDark ? 'rgba(34, 10, 14, 0.94)' : 'rgba(254, 242, 242, 0.96)');
    const textCol = isWarn
      ? (isDark ? '#fde68a' : '#b45309')
      : (isDark ? '#fca5a5' : '#b91c1c');

    const outerR = (isFocused ? 11 : 8) + pulse * (isFocused ? 11 : 7);

    ctx.save();
    // Pulsing outer ring
    ctx.strokeStyle = `rgba(${rgb}, ${(0.88 - pulse * 0.52).toFixed(2)})`;
    ctx.lineWidth = isFocused ? 2.6 : 2.0;
    ctx.beginPath();
    ctx.arc(x, y, outerR, 0, Math.PI * 2);
    ctx.stroke();

    // Secondary staggered focus halo
    if (isFocused) {
      const p2 = 0.5 + 0.5 * Math.sin(this._pulsePhase + Math.PI);
      ctx.strokeStyle = `rgba(${rgb}, ${(0.72 - p2 * 0.48).toFixed(2)})`;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      ctx.arc(x, y, 13 + p2 * 13, 0, Math.PI * 2);
      ctx.stroke();
    }

    // Solid anchor dot
    const dotR = isFocused || isHovered ? 6 : 5;
    ctx.fillStyle = accent;
    ctx.beginPath();
    ctx.arc(x, y, dotR, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1.6;
    ctx.stroke();

    // Concise callout pill label
    const label = diag.location?.short_label || `${diag.code || 'ISSUE'}${diag.step ? ` · ${diag.step}` : ''}`;
    ctx.font = '700 11px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace';
    const textW = ctx.measureText(label).width;
    const boxW = textW + 16;
    const boxH = 22;

    const staggerY = (indexOffset % 3) * 28;
    const extraLift = diag.location?.overlay_kind === 'insert_wedge' ? 38 : 0;
    let bx = x + 18;
    let by = y - boxH - 14 - extraLift - staggerY;
    if (bx + boxW > W - 10) bx = x - boxW - 16;
    if (by < 48) by = y + 14 + staggerY;
    bx = clamp(bx, 10, Math.max(10, W - boxW - 10));
    by = clamp(by, 48, Math.max(48, H - boxH - 36));

    // Leader line
    ctx.strokeStyle = accent;
    ctx.lineWidth = isFocused || isHovered ? 1.8 : 1.25;
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(bx + (bx > x ? 0 : boxW), by + boxH * 0.5);
    ctx.stroke();

    // Pill card
    ctx.fillStyle = bg;
    ctx.strokeStyle = accent;
    ctx.lineWidth = isFocused || isHovered ? 2.0 : 1.4;
    if (isFocused || isHovered) {
      ctx.shadowColor = `rgba(${rgb}, 0.55)`;
      ctx.shadowBlur = 8;
    }
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(bx, by, boxW, boxH, 5);
    else ctx.rect(bx, by, boxW, boxH);
    ctx.fill();
    ctx.stroke();
    ctx.shadowBlur = 0;

    ctx.fillStyle = textCol;
    ctx.textBaseline = 'middle';
    ctx.fillText(label, bx + 8, by + boxH * 0.5 + 0.5);
    ctx.restore();

    this._hitDiagBoxes.push({
      x,
      y,
      r: 12,
      box: [bx, by, boxW, boxH],
      diag,
    });
  }

  /* ===== DECLARED PROGRAM PROFILES & 2D CONTOUR OVERLAYS ===== */

  _profileColor(idx, isDark = this.theme === 'dark') {
    const palette = isDark
      ? ['#22d3ee', '#a78bfa', '#2dd4bf', '#f472b6', '#60a5fa', '#818cf8']
      : ['#0284c7', '#7c3aed', '#0d9488', '#db2777', '#2563eb', '#4f46e5'];
    return palette[idx % palette.length];
  }

  _syncProfilesChrome() {
    const setup = this._activeSetup();
    const profiles = Array.isArray(setup?.profiles) ? setup.profiles : [];
    const count = profiles.length;

    if (this.profilesToggleBtnEl) {
      if (count > 0) {
        this.profilesToggleBtnEl.style.display = 'inline-flex';
        this.profilesToggleBtnEl.textContent = `Profiles (${count})`;
        this.profilesToggleBtnEl.classList.toggle('active', this.showProfiles);
      } else {
        this.profilesToggleBtnEl.style.display = 'none';
      }
    }

    if (!this.profileLegendEl) return;
    if (count === 0 || !this.showProfiles) {
      this.profileLegendEl.style.display = 'none';
      this.profileLegendEl.innerHTML = '';
      return;
    }

    const esc = (s) =>
      String(s ?? '')
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;')
        .replace(/"/g, '&quot;');
    const isDark = this.theme === 'dark';

    this.profileLegendEl.style.display = 'flex';
    this.profileLegendEl.innerHTML = profiles
      .map((p, idx) => {
        const col = this._profileColor(idx, isDark);
        const tag = p.kind === 'contour' ? '2D' : String(p.kind || 'od').toUpperCase();
        const hoveredCls = this.hoveredProfileName === p.name ? ' is-hovered' : '';
        const tip = p.source_line > 0 ? `Click to jump to Line ${p.source_line}` : p.name;
        return `<button type="button" class="viz-prof-chip${hoveredCls}" data-prof-name="${esc(p.name)}" style="--prof-color:${col}" title="${esc(tip)}"><i></i><span>${esc(p.name)}</span><small>${esc(tag)}</small></button>`;
      })
      .join('');

    this.profileLegendEl.querySelectorAll('[data-prof-name]').forEach((chip) => {
      const name = chip.dataset.profName;
      const prof = profiles.find((p) => p.name === name);
      chip.addEventListener('mouseenter', () => {
        if (this.hoveredProfileName !== name) {
          this.hoveredProfileName = name;
          this._syncProfileChipHover();
          this.render();
        }
      });
      chip.addEventListener('mouseleave', () => {
        if (this.hoveredProfileName === name) {
          this.hoveredProfileName = null;
          this._syncProfileChipHover();
          this.render();
        }
      });
      chip.addEventListener('click', (e) => {
        e.stopPropagation();
        if (prof) this.onProfileClick(prof);
      });
    });
    if (this._mobileActiveSheet === 'sheetA') this._syncMobileSheetA();
  }

  _syncProfileChipHover() {
    if (!this.profileLegendEl) return;
    this.profileLegendEl.querySelectorAll('[data-prof-name]').forEach((chip) => {
      chip.classList.toggle('is-hovered', chip.dataset.profName === this.hoveredProfileName);
    });
  }

  _pointToSegDist(px, py, x1, y1, x2, y2) {
    const dx = x2 - x1;
    const dy = y2 - y1;
    const lenSq = dx * dx + dy * dy;
    if (lenSq < 1e-6) return Math.hypot(px - x1, py - y1);
    const t = Math.max(0, Math.min(1, ((px - x1) * dx + (py - y1) * dy) / lenSq));
    return Math.hypot(px - (x1 + t * dx), py - (y1 + t * dy));
  }

  _hitTestProfile(mx, my, maxDist = 7.5) {
    if (!this.showProfiles || !Array.isArray(this._hitProfilePolys) || this._hitProfilePolys.length === 0) {
      return null;
    }
    let best = null;
    let bestDist = maxDist;
    for (let i = this._hitProfilePolys.length - 1; i >= 0; i--) {
      const entry = this._hitProfilePolys[i];
      const pts = entry.pts;
      if (!Array.isArray(pts) || pts.length < 2) continue;
      for (let k = 1; k < pts.length; k++) {
        const d = this._pointToSegDist(mx, my, pts[k - 1][0], pts[k - 1][1], pts[k][0], pts[k][1]);
        if (d < bestDist) {
          bestDist = d;
          best = entry;
        }
      }
      if (entry.closed && pts.length >= 3) {
        const d = this._pointToSegDist(
          mx,
          my,
          pts[pts.length - 1][0],
          pts[pts.length - 1][1],
          pts[0][0],
          pts[0][1]
        );
        if (d < bestDist) {
          bestDist = d;
          best = entry;
        }
      }
    }
    return best;
  }

  _showProfileTooltip(profile, color, mx, my) {
    if (!this.diagTooltipEl || !profile) return;
    const esc = (s) =>
      String(s ?? '')
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;');
    const isContour = profile.kind === 'contour';
    const kindLabel = isContour
      ? '2D CONTOUR'
      : `${String(profile.kind || 'od').toUpperCase()} PROFILE`;

    let boundsStr = '';
    if (!isContour && Array.isArray(profile.points_rz) && profile.points_rz.length >= 2) {
      let minD = Infinity;
      let maxD = -Infinity;
      let minZ = Infinity;
      let maxZ = -Infinity;
      for (const [r, z] of profile.points_rz) {
        const d = Math.abs(r) * 2;
        if (d < minD) minD = d;
        if (d > maxD) maxD = d;
        if (z < minZ) minZ = z;
        if (z > maxZ) maxZ = z;
      }
      boundsStr = `\u00D8${minD.toFixed(2)}\u2013${maxD.toFixed(2)}mm \u00B7 Z ${minZ.toFixed(2)} to ${maxZ.toFixed(2)}mm`;
    } else if (Array.isArray(profile.points_xy) && profile.points_xy.length >= 2) {
      let minX = Infinity;
      let maxX = -Infinity;
      let minY = Infinity;
      let maxY = -Infinity;
      for (const [x, y] of profile.points_xy) {
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
      }
      const w = (maxX - minX).toFixed(1);
      const h = (maxY - minY).toFixed(1);
      const zSpan =
        profile.z_bottom_mm != null
          ? ` \u00B7 Z ${(profile.z_mm ?? 0).toFixed(1)} to ${profile.z_bottom_mm.toFixed(1)}mm`
          : profile.z_mm != null
            ? ` \u00B7 Z ${profile.z_mm.toFixed(1)}mm`
            : '';
      boundsStr = `${w} \u00D7 ${h}mm${zSpan}`;
    }

    const usedStr =
      Array.isArray(profile.used_by) && profile.used_by.length > 0
        ? `Used by: ${profile.used_by.join(', ')}`
        : 'Declared in program (unused in this setup)';

    this.diagTooltipEl.className = 'viz-diag-tooltip is-profile';
    this.diagTooltipEl.style.borderLeftColor = color;
    this.diagTooltipEl.innerHTML = `
      <div class="viz-diag-tt-head">
        <span class="viz-diag-tt-code" style="color:${color}">${esc(profile.name)}</span>
        <span class="viz-diag-tt-coord">${esc(kindLabel)}</span>
      </div>
      ${boundsStr ? `<div class="viz-diag-tt-ctx">${esc(boundsStr)}</div>` : ''}
      <div class="viz-diag-tt-msg">${esc(usedStr)}</div>
      ${profile.source_line > 0 ? `<div class="viz-diag-tt-hint">Click to jump to <strong>Line ${profile.source_line}</strong></div>` : ''}
    `;
    this.diagTooltipEl.style.display = 'block';
    const stageW = this.stageEl?.clientWidth || 600;
    const stageH = this.stageEl?.clientHeight || 400;
    const ttW = this.diagTooltipEl.offsetWidth || 250;
    const ttH = this.diagTooltipEl.offsetHeight || 96;
    let left = mx + 16;
    let top = my + 14;
    if (left + ttW > stageW - 10) left = Math.max(10, mx - ttW - 16);
    if (top + ttH > stageH - 10) top = Math.max(10, my - ttH - 14);
    this.diagTooltipEl.style.left = `${Math.round(left)}px`;
    this.diagTooltipEl.style.top = `${Math.round(top)}px`;
  }

  _pushFixtureHitBox(project, [x0, x1, y0, y1, z0, z1], meta) {
    if (![x0, x1, y0, y1, z0, z1].every(Number.isFinite)) return;
    const corners = [
      project(x0, y0, z0),
      project(x1, y0, z0),
      project(x1, y1, z0),
      project(x0, y1, z0),
      project(x0, y0, z1),
      project(x1, y0, z1),
      project(x1, y1, z1),
      project(x0, y1, z1),
    ];
    let minX = Infinity;
    let maxX = -Infinity;
    let minY = Infinity;
    let maxY = -Infinity;
    let minDepth = Infinity;
    for (const c of corners) {
      if (!c || !Number.isFinite(c[0]) || !Number.isFinite(c[1])) continue;
      if (c[0] < minX) minX = c[0];
      if (c[0] > maxX) maxX = c[0];
      if (c[1] < minY) minY = c[1];
      if (c[1] > maxY) maxY = c[1];
      if (Number.isFinite(c[2]) && c[2] < minDepth) minDepth = c[2];
    }
    if (!Number.isFinite(minX) || !Number.isFinite(maxX)) return;
    const area = Math.max(1, (maxX - minX) * (maxY - minY));
    this._hitFixtureBoxes.push({ ...meta, minX, maxX, minY, maxY, minDepth, area });
  }

  _hitTestFixture(mx, my, pad = 4) {
    if (!this.showFixtures || !Array.isArray(this._hitFixtureBoxes) || this._hitFixtureBoxes.length === 0) {
      return null;
    }
    let best = null;
    for (const fx of this._hitFixtureBoxes) {
      if (mx < fx.minX - pad || mx > fx.maxX + pad || my < fx.minY - pad || my > fx.maxY + pad) {
        continue;
      }
      if (!best) {
        best = fx;
        continue;
      }
      const depthDiff = fx.minDepth - best.minDepth;
      if (depthDiff < -12) {
        best = fx;
      } else if (Math.abs(depthDiff) <= 12 && fx.area < best.area) {
        best = fx;
      }
    }
    return best;
  }

  _showFixtureTooltip(fx, mx, my) {
    if (!this.diagTooltipEl || !fx) return;
    const esc = (s) =>
      String(s ?? '')
        .replace(/&/g, '&amp;')
        .replace(/</g, '&lt;')
        .replace(/>/g, '&gt;');
    const color = fx.color || '#94a3b8';
    this.diagTooltipEl.className = 'viz-diag-tooltip is-profile';
    this.diagTooltipEl.style.borderLeftColor = color;
    this.diagTooltipEl.innerHTML = `
      <div class="viz-diag-tt-head">
        <span class="viz-diag-tt-code" style="color:${color}">${esc(fx.name)}</span>
        <span class="viz-diag-tt-coord">${esc(fx.kindLabel || 'FIXTURE')}</span>
      </div>
      ${fx.boundsStr ? `<div class="viz-diag-tt-ctx">${esc(fx.boundsStr)}</div>` : ''}
    `;
    this.diagTooltipEl.style.display = 'block';
    const stageW = this.stageEl?.clientWidth || 600;
    const stageH = this.stageEl?.clientHeight || 400;
    const ttW = this.diagTooltipEl.offsetWidth || 220;
    const ttH = this.diagTooltipEl.offsetHeight || 56;
    let left = mx + 16;
    let top = my + 14;
    if (left + ttW > stageW - 10) left = Math.max(10, mx - ttW - 16);
    if (top + ttH > stageH - 10) top = Math.max(10, my - ttH - 14);
    this.diagTooltipEl.style.left = `${Math.round(left)}px`;
    this.diagTooltipEl.style.top = `${Math.round(top)}px`;
  }

  _strokeProfilePolyline(ctx, pts, { color, isDark, isHovered, dimmed, closed = false, drawEndpoints = true, alpha = 1.0, dashed = true }) {
    if (!Array.isArray(pts) || pts.length < 2) return;
    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';
    ctx.globalAlpha = dimmed ? alpha * 0.26 : alpha;

    const tracePath = () => {
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        if (i === 0) ctx.moveTo(pts[i][0], pts[i][1]);
        else ctx.lineTo(pts[i][0], pts[i][1]);
      }
      if (closed) ctx.closePath();
    };

    // Subtle halo for crisp separation against machined metal and green toolpaths
    ctx.strokeStyle = isDark ? 'rgba(10, 14, 24, 0.78)' : 'rgba(255, 255, 255, 0.88)';
    ctx.lineWidth = isHovered ? 5.4 : 3.8;
    tracePath();
    ctx.stroke();

    if (isHovered) {
      ctx.shadowColor = color;
      ctx.shadowBlur = 9;
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = isHovered ? 3.0 : 2.0;
    if (dashed && !isHovered) {
      ctx.setLineDash([9, 4]);
    }
    tracePath();
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.shadowBlur = 0;

    if (drawEndpoints && !closed) {
      const ends = [pts[0], pts[pts.length - 1]];
      const rad = isHovered ? 4.0 : 2.8;
      for (const [ex, ey] of ends) {
        ctx.beginPath();
        ctx.arc(ex, ey, rad, 0, Math.PI * 2);
        ctx.fillStyle = isDark ? '#0f172a' : '#ffffff';
        ctx.fill();
        ctx.lineWidth = 1.8;
        ctx.strokeStyle = color;
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  _drawLathe2DProfiles(ctx, W, H, toX, toY, setup, isDark) {
    if (!this.showProfiles) return;
    const profiles = Array.isArray(setup?.profiles) ? setup.profiles : [];
    if (profiles.length === 0) return;

    const anyHovered = Boolean(this.hoveredProfileName);
    profiles.forEach((p, idx) => {
      if (!Array.isArray(p.points_rz) || p.points_rz.length < 2) return;
      const color = this._profileColor(idx, isDark);
      const isHovered = this.hoveredProfileName === p.name;
      const dimmed = anyHovered && !isHovered;

      const topPts = p.points_rz.map(([r, z]) => [toX(z), toY(Math.abs(r))]);
      const botPts = p.points_rz.map(([r, z]) => [toX(z), toY(-Math.abs(r))]);

      // Faint symmetric mirror across centerline
      this._strokeProfilePolyline(ctx, botPts, {
        color,
        isDark,
        isHovered,
        dimmed,
        closed: false,
        drawEndpoints: false,
        alpha: isHovered ? 0.45 : 0.22,
        dashed: true,
      });

      // Primary upper-half profile outline
      this._strokeProfilePolyline(ctx, topPts, {
        color,
        isDark,
        isHovered,
        dimmed,
        closed: false,
        drawEndpoints: true,
        alpha: 0.95,
        dashed: true,
      });

      this._hitProfilePolys.push({ pts: topPts, closed: false, profile: p, color });
    });
  }

  _drawLathe3DProfiles(ctx, W, H, project, setup, isDark) {
    if (!this.showProfiles) return;
    const profiles = Array.isArray(setup?.profiles) ? setup.profiles : [];
    if (profiles.length === 0) return;

    const anyHovered = Boolean(this.hoveredProfileName);
    profiles.forEach((p, idx) => {
      if (!Array.isArray(p.points_rz) || p.points_rz.length < 2) return;
      const color = this._profileColor(idx, isDark);
      const isHovered = this.hoveredProfileName === p.name;
      const dimmed = anyHovered && !isHovered;

      // Project onto the front vertical cutaway plane (x = z, y = 0, z = +r)
      const pts = p.points_rz.map(([r, z]) => project(z, 0, Math.abs(r)));
      this._strokeProfilePolyline(ctx, pts, {
        color,
        isDark,
        isHovered,
        dimmed,
        closed: false,
        drawEndpoints: true,
        alpha: 0.95,
        dashed: true,
      });

      this._hitProfilePolys.push({ pts, closed: false, profile: p, color });
    });
  }

  _drawMill3DProfiles(ctx, W, H, project, setup, isDark) {
    if (!this.showProfiles) return;
    const profiles = Array.isArray(setup?.profiles) ? setup.profiles : [];
    if (profiles.length === 0) return;

    const anyHovered = Boolean(this.hoveredProfileName);
    profiles.forEach((p, idx) => {
      const color = this._profileColor(idx, isDark);
      const isHovered = this.hoveredProfileName === p.name;
      const dimmed = anyHovered && !isHovered;

      if (Array.isArray(p.points_xy) && p.points_xy.length >= 2) {
        const zTop = p.z_mm ?? 0;
        const zBot = p.z_bottom_mm;
        const closed = Boolean(p.closed);

        // Optional softer bottom-depth outline when the contour cuts downward
        if (zBot != null && zBot < zTop - 0.15) {
          const botPts = p.points_xy.map(([x, y]) => project(x, y, zBot));
          this._strokeProfilePolyline(ctx, botPts, {
            color,
            isDark,
            isHovered,
            dimmed,
            closed,
            drawEndpoints: false,
            alpha: isHovered ? 0.55 : 0.30,
            dashed: true,
          });
        }

        const topPts = p.points_xy.map(([x, y]) => project(x, y, zTop));
        this._strokeProfilePolyline(ctx, topPts, {
          color,
          isDark,
          isHovered,
          dimmed,
          closed,
          drawEndpoints: !closed,
          alpha: 0.95,
          dashed: true,
        });

        this._hitProfilePolys.push({ pts: topPts, closed, profile: p, color });
      } else if (Array.isArray(p.points_rz) && p.points_rz.length >= 2) {
        // Mill-turn turning profile on the radial-axial cutaway plane (x = +r, y = 0, z = z)
        const pts = p.points_rz.map(([r, z]) => project(Math.abs(r), 0, z));
        this._strokeProfilePolyline(ctx, pts, {
          color,
          isDark,
          isHovered,
          dimmed,
          closed: false,
          drawEndpoints: true,
          alpha: 0.95,
          dashed: true,
        });
        this._hitProfilePolys.push({ pts, closed: false, profile: p, color });
      }
    });
  }

  _drawLatheAngleCue(ctx, W, H, mapRZ, cue, isDark) {
    if (!cue || !Array.isArray(cue.origin_rz) || !Array.isArray(cue.edge_end_rz) || !Array.isArray(cue.ref_end_rz)) {
      return;
    }
    const o = mapRZ(cue.origin_rz[0], cue.origin_rz[1]);
    const e = mapRZ(cue.edge_end_rz[0], cue.edge_end_rz[1]);
    const r = mapRZ(cue.ref_end_rz[0], cue.ref_end_rz[1]);
    const edgePx = Math.hypot(e[0] - o[0], e[1] - o[1]);
    const refPx = Math.hypot(r[0] - o[0], r[1] - o[1]);
    if (Math.min(edgePx, refPx) < 26) return;

    const aRef = Math.atan2(r[1] - o[1], r[0] - o[0]);
    const aEdge = Math.atan2(e[1] - o[1], e[0] - o[0]);
    const delta = Math.atan2(Math.sin(aEdge - aRef), Math.cos(aEdge - aRef));
    const anticlockwise = delta < 0;
    const arcR = Math.min(Math.max(edgePx * 0.82, 34), 130);

    // Extended horizontal reference ray so the 0° axis clearly peeks past the insert corner
    const rExtX = o[0] + (r[0] - o[0]) * 1.15;
    const rExtY = o[1] + (r[1] - o[1]) * 1.15;

    const accent = isDark ? '#fbbf24' : '#b45309';
    const halo = isDark ? 'rgba(15, 23, 42, 0.85)' : 'rgba(255, 255, 255, 0.92)';

    ctx.save();
    ctx.lineCap = 'round';
    ctx.lineJoin = 'round';

    // 1. Subtle filled angle sector between the 0° horizontal baseline and the insert back edge
    ctx.beginPath();
    ctx.moveTo(o[0], o[1]);
    ctx.arc(o[0], o[1], arcR, aRef, aRef + delta, anticlockwise);
    ctx.closePath();
    ctx.fillStyle = isDark ? 'rgba(251, 191, 36, 0.28)' : 'rgba(245, 158, 11, 0.26)';
    ctx.fill();

    // 2. Dashed 0° horizontal reference baseline
    ctx.strokeStyle = halo;
    ctx.lineWidth = 3.4;
    ctx.beginPath();
    ctx.moveTo(o[0], o[1]);
    ctx.lineTo(rExtX, rExtY);
    ctx.stroke();

    ctx.strokeStyle = accent;
    ctx.lineWidth = 1.6;
    ctx.setLineDash([5, 3]);
    ctx.beginPath();
    ctx.moveTo(o[0], o[1]);
    ctx.lineTo(rExtX, rExtY);
    ctx.stroke();
    ctx.setLineDash([]);

    // 3. Highlight the exact colliding insert edge (e.g. the 5° back edge)
    ctx.strokeStyle = accent;
    ctx.lineWidth = 2.6;
    ctx.beginPath();
    ctx.moveTo(o[0], o[1]);
    ctx.lineTo(e[0], e[1]);
    ctx.stroke();

    // 4. Crisp CAD angle arc right between the two rays
    ctx.strokeStyle = halo;
    ctx.lineWidth = 3.6;
    ctx.beginPath();
    ctx.arc(o[0], o[1], arcR, aRef, aRef + delta, anticlockwise);
    ctx.stroke();

    ctx.strokeStyle = accent;
    ctx.lineWidth = 1.9;
    ctx.beginPath();
    ctx.arc(o[0], o[1], arcR, aRef, aRef + delta, anticlockwise);
    ctx.stroke();

    // 5. Crisp angle callout pill positioned cleanly outside the insert (opposite side of the angle ray)
    const label = cue.label || `${Number(cue.clearance_deg || 0).toFixed(0)}\u00B0 clearance`;
    const midA = aRef + delta * 0.5;
    const arcMidX = o[0] + Math.cos(midA) * arcR;
    const arcMidY = o[1] + Math.sin(midA) * arcR;
    // Place pill neatly below the horizontal reference line (away from the upper red diamond)
    const dirY = delta <= 0 ? 1 : -1;
    const pillAnchorX = o[0] + Math.cos(aRef) * (arcR * 0.78);
    const pillAnchorY = o[1] + Math.sin(aRef) * (arcR * 0.78) + dirY * 26;

    ctx.font = '700 10.5px ui-monospace, SFMono-Regular, Menlo, monospace';
    const textW = ctx.measureText(label).width;
    const boxW = textW + 14;
    const boxH = 20;
    const bx = clamp(pillAnchorX - boxW * 0.35, 8, W - boxW - 8);
    const by = clamp(pillAnchorY - boxH * 0.5, 8, H - boxH - 8);

    // Thin leader line from pill to the exact 5° arc midpoint
    const lx = clamp(arcMidX, bx + 6, bx + boxW - 6);
    const ly = dirY > 0 ? by : by + boxH;
    ctx.strokeStyle = accent;
    ctx.lineWidth = 1.3;
    ctx.beginPath();
    ctx.moveTo(lx, ly);
    ctx.lineTo(arcMidX, arcMidY);
    ctx.stroke();

    ctx.beginPath();
    ctx.arc(arcMidX, arcMidY, 2.5, 0, Math.PI * 2);
    ctx.fillStyle = accent;
    ctx.fill();

    ctx.fillStyle = isDark ? 'rgba(15, 23, 42, 0.94)' : 'rgba(255, 251, 235, 0.96)';
    ctx.strokeStyle = accent;
    ctx.lineWidth = 1.4;
    ctx.beginPath();
    if (ctx.roundRect) ctx.roundRect(bx, by, boxW, boxH, 5);
    else ctx.rect(bx, by, boxW, boxH);
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = isDark ? '#fde68a' : '#92400e';
    ctx.textBaseline = 'middle';
    ctx.fillText(label, bx + 7, by + boxH * 0.5 + 0.5);
    ctx.restore();
  }

  _drawLathe2DDiagnosticOverlays(ctx, W, H, toX, toY, setup, isDark) {
    if (!this.showDiagnostics) return;
    const diags = this._setupDiagnostics(setup);
    if (diags.length === 0) return;

    // Pass 1: Level 2 geometric overlays beneath pins
    for (const d of diags) {
      const loc = d.location;
      const isWarn = d.severity === 'warning';
      const rgb = isWarn ? '245, 158, 11' : '239, 68, 68';
      const hex = isWarn ? '#f59e0b' : '#ef4444';
      const kind = loc.overlay_kind || 'pin';

      if (Array.isArray(loc.profile_rz) && loc.profile_rz.length >= 2) {
        ctx.save();
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        // Subtle contrast halo behind dashed commanded profile wall
        ctx.strokeStyle = isDark ? 'rgba(15, 23, 42, 0.78)' : 'rgba(255, 255, 255, 0.88)';
        ctx.lineWidth = 4.2;
        ctx.beginPath();
        loc.profile_rz.forEach(([r, z], idx) => (idx === 0 ? ctx.moveTo(toX(z), toY(r)) : ctx.lineTo(toX(z), toY(r))));
        ctx.stroke();

        ctx.strokeStyle = hex;
        ctx.lineWidth = 2.4;
        ctx.setLineDash([6, 4]);
        ctx.beginPath();
        loc.profile_rz.forEach(([r, z], idx) => (idx === 0 ? ctx.moveTo(toX(z), toY(r)) : ctx.lineTo(toX(z), toY(r))));
        ctx.stroke();
        ctx.restore();
      }

      if (kind === 'insert_wedge' && Array.isArray(loc.wedge_rz) && loc.wedge_rz.length >= 3) {
        const pts = loc.wedge_rz.map(([r, z]) => [toX(z), toY(r)]);
        this._drawHatchedPolygon(
          ctx,
          pts,
          `rgba(${rgb}, 0.38)`,
          hex,
          `rgba(${rgb}, 0.55)`,
          2.0
        );
        if (loc.angle_cue) {
          this._drawLatheAngleCue(ctx, W, H, (r, z) => [toX(z), toY(r)], loc.angle_cue, isDark);
        }
      } else if (kind === 'zone_ring') {
        const r = Math.max(4, Math.abs(loc.radius_mm ?? loc.x ?? 10));
        ctx.save();
        ctx.fillStyle = `rgba(${rgb}, 0.24)`;
        ctx.strokeStyle = hex;
        ctx.lineWidth = 1.6;
        ctx.setLineDash([4, 3]);
        if (Array.isArray(loc.z_span) && loc.z_span.length === 2) {
          const x0 = Math.min(toX(loc.z_span[0]), toX(loc.z_span[1]));
          const x1 = Math.max(toX(loc.z_span[0]), toX(loc.z_span[1]));
          const yTop = toY(r);
          const yBot = toY(-r);
          const bandW = Math.max(6, x1 - x0);
          ctx.fillRect(x0, yTop, bandW, yBot - yTop);
          ctx.strokeRect(x0, yTop, bandW, yBot - yTop);
        } else {
          const cx = toX(loc.z || 0);
          const yTop = toY(r);
          const yBot = toY(-r);
          ctx.fillRect(cx - 5, yTop, 10, yBot - yTop);
          ctx.strokeRect(cx - 5, yTop, 10, yBot - yTop);
        }
        ctx.restore();
      } else if (kind === 'tap_cone') {
        const zLo = Array.isArray(loc.z_span) && loc.z_span.length === 2
          ? Math.min(loc.z_span[0], loc.z_span[1])
          : ((loc.z || 0) - 4);
        const zHi = Array.isArray(loc.z_span) && loc.z_span.length === 2
          ? Math.max(loc.z_span[0], loc.z_span[1])
          : ((loc.z || 0) + 2);
        const r = Math.max(2, Math.abs(loc.radius_mm ?? (loc.dia ? loc.dia * 0.5 : 4)));
        const pts = [
          [toX(zLo), toY(0)],
          [toX(zHi), toY(r)],
          [toX(zHi), toY(-r)],
        ];
        this._drawHatchedPolygon(
          ctx,
          pts,
          `rgba(${rgb}, 0.36)`,
          hex,
          `rgba(${rgb}, 0.50)`,
          1.8
        );
      }
    }

    // Pass 2: Level 1 pulsing pins on top
    for (let i = 0; i < diags.length; i++) {
      const d = diags[i];
      const loc = d.location;
      const px = toX(loc.z || 0);
      const py = toY(Math.abs(loc.x || 0));
      this._drawDiagnosticPin(ctx, W, H, px, py, d, isDark, i);
    }
  }

  _drawLathe3DDiagnosticOverlays(ctx, W, H, project, setup, isDark) {
    if (!this.showDiagnostics) return;
    const diags = this._setupDiagnostics(setup);
    if (diags.length === 0) return;

    // Pass 1: Level 2 projected 3D overlays
    for (const d of diags) {
      const loc = d.location;
      const isWarn = d.severity === 'warning';
      const rgb = isWarn ? '245, 158, 11' : '239, 68, 68';
      const hex = isWarn ? '#f59e0b' : '#ef4444';
      const kind = loc.overlay_kind || 'pin';

      if (Array.isArray(loc.profile_rz) && loc.profile_rz.length >= 2) {
        const pPts = loc.profile_rz.map(([r, z]) => project(z, 0, r));
        ctx.save();
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.strokeStyle = isDark ? 'rgba(15, 23, 42, 0.78)' : 'rgba(255, 255, 255, 0.88)';
        ctx.lineWidth = 4.2;
        ctx.beginPath();
        pPts.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
        ctx.stroke();

        ctx.strokeStyle = hex;
        ctx.lineWidth = 2.4;
        ctx.setLineDash([6, 4]);
        ctx.beginPath();
        pPts.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
        ctx.stroke();
        ctx.restore();
      }

      if (kind === 'insert_wedge' && Array.isArray(loc.wedge_rz) && loc.wedge_rz.length >= 3) {
        // Project directly onto the front vertical cutaway plane (x = z, y = 0, z = +r)
        const pts = loc.wedge_rz.map(([r, z]) => project(z, 0, r));
        this._drawHatchedPolygon(
          ctx,
          pts,
          `rgba(${rgb}, 0.44)`,
          hex,
          `rgba(${rgb}, 0.58)`,
          2.0
        );
        if (loc.angle_cue) {
          this._drawLatheAngleCue(ctx, W, H, (r, z) => project(z, 0, r), loc.angle_cue, isDark);
        }
      } else if (kind === 'zone_ring') {
        const r = Math.max(3, Math.abs(loc.radius_mm ?? loc.x ?? 10));
        const segs = 32;
        const buildRing = (zCoord) => {
          const ring = [];
          for (let k = 0; k <= segs; k++) {
            const a = (k / segs) * Math.PI * 2;
            ring.push(project(zCoord, r * Math.cos(a), r * Math.sin(a)));
          }
          return ring;
        };
        ctx.save();
        if (Array.isArray(loc.z_span) && loc.z_span.length === 2 && Math.abs(loc.z_span[1] - loc.z_span[0]) > 0.2) {
          const r0 = buildRing(loc.z_span[0]);
          const r1 = buildRing(loc.z_span[1]);
          ctx.fillStyle = `rgba(${rgb}, 0.20)`;
          for (let k = 0; k < segs; k++) {
            ctx.beginPath();
            ctx.moveTo(r0[k][0], r0[k][1]);
            ctx.lineTo(r0[k + 1][0], r0[k + 1][1]);
            ctx.lineTo(r1[k + 1][0], r1[k + 1][1]);
            ctx.lineTo(r1[k][0], r1[k][1]);
            ctx.closePath();
            ctx.fill();
          }
          ctx.strokeStyle = hex;
          ctx.lineWidth = 1.8;
          for (const ring of [r0, r1]) {
            ctx.beginPath();
            ring.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
            ctx.stroke();
          }
        } else {
          const ring = buildRing(loc.z || 0);
          ctx.fillStyle = `rgba(${rgb}, 0.18)`;
          ctx.strokeStyle = hex;
          ctx.lineWidth = 2.2;
          ctx.beginPath();
          ring.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
          ctx.closePath();
          ctx.fill();
          ctx.stroke();
        }
        ctx.restore();
      } else if (kind === 'tap_cone') {
        const zLo = Array.isArray(loc.z_span) && loc.z_span.length === 2
          ? Math.min(loc.z_span[0], loc.z_span[1])
          : ((loc.z || 0) - 4);
        const zHi = Array.isArray(loc.z_span) && loc.z_span.length === 2
          ? Math.max(loc.z_span[0], loc.z_span[1])
          : ((loc.z || 0) + 2);
        const r = Math.max(2, Math.abs(loc.radius_mm ?? (loc.dia ? loc.dia * 0.5 : 4)));
        const apex = project(zLo, 0, 0);
        const segs = 24;
        const base = [];
        for (let k = 0; k <= segs; k++) {
          const a = (k / segs) * Math.PI * 2;
          base.push(project(zHi, r * Math.cos(a), r * Math.sin(a)));
        }
        ctx.save();
        ctx.fillStyle = `rgba(${rgb}, 0.28)`;
        for (let k = 0; k < segs; k++) {
          ctx.beginPath();
          ctx.moveTo(apex[0], apex[1]);
          ctx.lineTo(base[k][0], base[k][1]);
          ctx.lineTo(base[k + 1][0], base[k + 1][1]);
          ctx.closePath();
          ctx.fill();
        }
        ctx.strokeStyle = hex;
        ctx.lineWidth = 1.7;
        ctx.beginPath();
        base.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
        ctx.stroke();
        for (let k = 0; k < segs; k += 6) {
          ctx.beginPath();
          ctx.moveTo(apex[0], apex[1]);
          ctx.lineTo(base[k][0], base[k][1]);
          ctx.stroke();
        }
        ctx.restore();
      }
    }

    // Pass 2: Level 1 pulsing pins on top
    for (let i = 0; i < diags.length; i++) {
      const d = diags[i];
      const loc = d.location;
      const p = project(loc.z || 0, 0, Math.abs(loc.x || 0));
      this._drawDiagnosticPin(ctx, W, H, p[0], p[1], d, isDark, i);
    }
  }

  _drawMill3DDiagnosticOverlays(ctx, W, H, project, setup, isDark) {
    if (!this.showDiagnostics) return;
    const diags = this._setupDiagnostics(setup);
    if (diags.length === 0) return;

    // Pass 1: Level 2 projected 3D overlays (holder collar, tap cone, zone ring)
    for (const d of diags) {
      const loc = d.location;
      const isWarn = d.severity === 'warning';
      const rgb = isWarn ? '245, 158, 11' : '239, 68, 68';
      const hex = isWarn ? '#f59e0b' : '#ef4444';
      const kind = loc.overlay_kind || 'pin';
      const cx = loc.x || 0;
      const cy = loc.y || 0;
      const cz = loc.z || 0;

      if (kind === 'holder_ring') {
        const r = Math.max(4, Math.abs(loc.radius_mm ?? (loc.dia ? loc.dia * 0.5 : 16)));
        const z0 = Array.isArray(loc.z_span) && loc.z_span.length === 2
          ? Math.min(loc.z_span[0], loc.z_span[1])
          : cz;
        const z1 = Array.isArray(loc.z_span) && loc.z_span.length === 2
          ? Math.max(loc.z_span[0], loc.z_span[1])
          : (cz + 10);
        const segs = 28;
        const bot = [];
        const top = [];
        for (let k = 0; k <= segs; k++) {
          const a = (k / segs) * Math.PI * 2;
          const ox = Math.cos(a) * r;
          const oy = Math.sin(a) * r;
          bot.push(project(cx + ox, cy + oy, z0));
          top.push(project(cx + ox, cy + oy, z1));
        }
        ctx.save();
        ctx.fillStyle = `rgba(${rgb}, 0.24)`;
        for (let k = 0; k < segs; k++) {
          ctx.beginPath();
          ctx.moveTo(bot[k][0], bot[k][1]);
          ctx.lineTo(bot[k + 1][0], bot[k + 1][1]);
          ctx.lineTo(top[k + 1][0], top[k + 1][1]);
          ctx.lineTo(top[k][0], top[k][1]);
          ctx.closePath();
          ctx.fill();
        }
        ctx.fillStyle = `rgba(${rgb}, 0.30)`;
        ctx.beginPath();
        bot.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
        ctx.closePath();
        ctx.fill();
        ctx.strokeStyle = hex;
        ctx.lineWidth = 1.8;
        for (const ring of [bot, top]) {
          ctx.beginPath();
          ring.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
          ctx.stroke();
        }
        for (let k = 0; k < segs; k += 7) {
          ctx.beginPath();
          ctx.moveTo(bot[k][0], bot[k][1]);
          ctx.lineTo(top[k][0], top[k][1]);
          ctx.stroke();
        }
        ctx.restore();
      } else if (kind === 'tap_cone') {
        const r = Math.max(2, Math.abs(loc.radius_mm ?? (loc.dia ? loc.dia * 0.5 : 4)));
        const z0 = Array.isArray(loc.z_span) && loc.z_span.length === 2
          ? Math.min(loc.z_span[0], loc.z_span[1])
          : (cz - 3);
        const z1 = Array.isArray(loc.z_span) && loc.z_span.length === 2
          ? Math.max(loc.z_span[0], loc.z_span[1])
          : (cz + 2);
        const apex = project(cx, cy, z0);
        const segs = 24;
        const top = [];
        for (let k = 0; k <= segs; k++) {
          const a = (k / segs) * Math.PI * 2;
          top.push(project(cx + Math.cos(a) * r, cy + Math.sin(a) * r, z1));
        }
        ctx.save();
        ctx.fillStyle = `rgba(${rgb}, 0.32)`;
        for (let k = 0; k < segs; k++) {
          ctx.beginPath();
          ctx.moveTo(apex[0], apex[1]);
          ctx.lineTo(top[k][0], top[k][1]);
          ctx.lineTo(top[k + 1][0], top[k + 1][1]);
          ctx.closePath();
          ctx.fill();
        }
        ctx.strokeStyle = hex;
        ctx.lineWidth = 1.7;
        ctx.beginPath();
        top.forEach((p, idx) => (idx === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
        ctx.stroke();
        for (let k = 0; k < segs; k += 6) {
          ctx.beginPath();
          ctx.moveTo(apex[0], apex[1]);
          ctx.lineTo(top[k][0], top[k][1]);
          ctx.stroke();
        }
        ctx.restore();
      } else if (kind === 'zone_ring') {
        const r = Math.max(4, Math.abs(loc.radius_mm ?? (loc.dia ? loc.dia * 0.5 : 8)));
        const segs = 28;
        ctx.save();
        ctx.fillStyle = `rgba(${rgb}, 0.24)`;
        ctx.strokeStyle = hex;
        ctx.lineWidth = 2.0;
        ctx.beginPath();
        for (let k = 0; k <= segs; k++) {
          const a = (k / segs) * Math.PI * 2;
          const p = project(cx + Math.cos(a) * r, cy + Math.sin(a) * r, cz);
          if (k === 0) ctx.moveTo(p[0], p[1]);
          else ctx.lineTo(p[0], p[1]);
        }
        ctx.closePath();
        ctx.fill();
        ctx.stroke();
        ctx.restore();
      }
    }

    // Pass 2: Level 1 pulsing pins on top
    for (let i = 0; i < diags.length; i++) {
      const d = diags[i];
      const loc = d.location;
      const p = project(loc.x || 0, loc.y || 0, loc.z || 0);
      this._drawDiagnosticPin(ctx, W, H, p[0], p[1], d, isDark, i);
    }
  }
}
