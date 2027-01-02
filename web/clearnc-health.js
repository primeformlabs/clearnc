/**
 * ClearNC Studio — Process Health & Live Parameter Tuner (`Load & Health` tab)
 *
 * Self-contained, zero-dependency UI component that renders:
 * - Overview strip (material family, spindle rating, peak load %, peak deflection µm, cycle time, Auto-Tune All)
 * - 3 crisp inline-SVG/CSS charts (Spindle Load %, Part/Tool Deflection µm, Cycle Time Breakdown)
 * - Scannable per-step Operating Window cards with Speed / Feed / DOC bullet gauges
 * - Interactive Live Parameter Tuner with shaded Green/Amber/Red slider tracks, live physics preview,
 *   Safe / Balanced / Fast presets, and an airtight brace-aware ClearNC source patcher.
 */

import { escapeHtml } from './clearnc-highlighter.js?v=0.31.2';
import {
  groupByMachiningHierarchy,
  filterHierarchyAndPruneEmpty,
  normalizeHealthStatus,
  toggleFilterSet,
  getOperationStatusReason,
  formatSetupBadge,
  formatStepCode,
  formatOpCode,
} from './clearnc-hierarchy.js?v=0.31.2';

/* ===== FORMATTING HELPERS ===== */

function fmtTime(sec) {
  if (sec === null || sec === undefined || Number.isNaN(sec)) return '—';
  const s = Math.max(0, Number(sec));
  if (s >= 60) {
    const m = Math.floor(s / 60);
    const rem = Math.round(s % 60);
    return `${m}m ${String(rem).padStart(2, '0')}s`;
  }
  return s >= 10 ? `${s.toFixed(1)}s` : `${s.toFixed(1)}s`;
}

function fmtParamValue(val, unit) {
  const n = Number(val);
  if (!Number.isFinite(n)) return '0';
  if (unit === 'rpm' || unit === 'mm/min') return String(Math.round(n));
  if (unit === 'm/min') return n >= 20 ? String(Math.round(n)) : Number(n.toFixed(1)).toString();
  if (unit === 'mm/rev' || unit === 'mm/tooth') {
    if (n < 0.1) return Number(n.toFixed(3)).toString();
    return Number(n.toFixed(3)).toString();
  }
  return Number(n.toFixed(2)).toString();
}

function formatClearncQuantity(val, unit) {
  const v = fmtParamValue(val, unit);
  if (unit === 'mm') return `${v}mm`;
  return `${v} ${unit}`;
}

function stepSizeForUnit(unit, optMax) {
  if (unit === 'rpm') return optMax > 2500 ? 50 : 10;
  if (unit === 'mm/min') return optMax > 400 ? 10 : 5;
  if (unit === 'm/min') return optMax > 40 ? 5 : 1;
  if (unit === 'mm/rev' || unit === 'mm/tooth') return optMax < 0.12 ? 0.005 : 0.01;
  return 0.05;
}

function statusRank(status) {
  if (status === 'risk') return 3;
  if (status === 'caution' || status === 'low' || status === 'high') return 2;
  return 1;
}

function gaugeStatusLabel(status) {
  switch (status) {
    case 'optimal': return 'Optimal';
    case 'low': return 'Too Slow';
    case 'high': return 'High';
    case 'risk': return 'Risk';
    default: return 'Caution';
  }
}

function overallStatusLabel(status) {
  switch (status) {
    case 'optimal': return 'Optimal';
    case 'caution': return 'Caution';
    case 'risk': return 'Risk';
    default: return '—';
  }
}

/**
 * Extract the optional target contour/boundary name from a health or audit operation entry.
 * Supports `op.contour`, `op.boundary`, or `op.contour_name` and degrades cleanly to `''` when absent.
 */
export function getHealthOpContourName(op) {
  if (!op || typeof op !== 'object') return '';
  for (const candidate of [op.contour, op.boundary, op.contour_name]) {
    if (typeof candidate === 'string') {
      const trimmed = candidate.trim();
      if (trimmed) return trimmed;
    }
  }
  return '';
}

function shortOpLabel(op, idx) {
  const kind = (op.op_kind || 'op').replace(/_/g, ' ');
  const code = op.opCode || `${op.setup_index || 1}.${op.step_index || 1}`;
  const contourName = getHealthOpContourName(op);
  return contourName ? `${code} · ${kind} · ${contourName}` : `${code} · ${kind}`;
}

/* ===== BRACE-AWARE CLEARNC SOURCE PATCHER ===== */

/**
 * Locate the exact `{ ... }` body range `[openIdx, closeIdx]` for an operation starting on 1-based `sourceLine`.
 * Handles both single-line (`turn_rough { ... }`) and multi-line op blocks, skipping comments and strings.
 */
function findOpBlockRange(source, sourceLine, opKind) {
  if (!source || !sourceLine || sourceLine < 1) return null;
  const lines = source.split('\n');
  if (sourceLine > lines.length) return null;

  // Compute byte/char offset of the start of `sourceLine`
  let lineStartOffset = 0;
  for (let i = 0; i < sourceLine - 1; i++) {
    lineStartOffset += lines[i].length + 1;
  }

  // Search from lineStartOffset for the opKind identifier (or first `{` on/after that line)
  let searchFrom = lineStartOffset;
  if (opKind) {
    const lineText = lines[sourceLine - 1];
    const kindRe = new RegExp(`\\b${opKind.replace(/[.*+?^${}()|[\]\\]/g, '\\$&')}\\b`);
    const m = kindRe.exec(lineText);
    if (m) {
      searchFrom = lineStartOffset + m.index + m[0].length;
    }
  }

  // Scan forward to opening `{`, respecting line comments and strings
  const len = source.length;
  let i = searchFrom;
  let openIdx = -1;
  while (i < len) {
    const ch = source[i];
    if (ch === '/' && source[i + 1] === '/') {
      while (i < len && source[i] !== '\n') i++;
      continue;
    }
    if (ch === '"') {
      i++;
      while (i < len && source[i] !== '"') {
        if (source[i] === '\\') i++;
        i++;
      }
      i++;
      continue;
    }
    if (ch === '{') {
      openIdx = i;
      break;
    }
    // Safety bailout if we hit a closing brace before finding an opening brace
    if (ch === '}') return null;
    i++;
  }
  if (openIdx < 0) return null;

  // Scan to matching closing `}`
  let depth = 0;
  i = openIdx;
  while (i < len) {
    const ch = source[i];
    if (ch === '/' && source[i + 1] === '/') {
      while (i < len && source[i] !== '\n') i++;
      continue;
    }
    if (ch === '"') {
      i++;
      while (i < len && source[i] !== '"') {
        if (source[i] === '\\') i++;
        i++;
      }
      i++;
      continue;
    }
    if (ch === '{') {
      depth++;
    } else if (ch === '}') {
      depth--;
      if (depth === 0) {
        return { openIdx, closeIdx: i };
      }
    }
    i++;
  }
  return null;
}

/**
 * Patch a single `key: <value>` field inside an op block substring without disturbing
 * indentation, trailing comments, or neighboring fields (works on both single-line and multi-line ops).
 */
function patchFieldInBlock(blockBody, fieldKey, newFormattedValue) {
  if (!fieldKey) return { text: blockBody, changed: false };
  const escKey = fieldKey.replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
  // Match `fieldKey` followed by `:` and its value up to `,`, `}`, `//` comment, or newline
  // Note: allow single `/` inside ClearNC units like `m/min`, `mm/rev`, `mm/min`, `mm/tooth`.
  const re = new RegExp(
    `(^|[{,\\n\\r\\t ])(${escKey}\\s*:\\s*)((?:(?!\\/\\/)[^,}\\n\\r])+?)(?=\\s*(?:,|\\}|\\/\\/|\\r?\\n|$))`,
    'm'
  );
  const m = re.exec(blockBody);
  if (!m) return { text: blockBody, changed: false };
  const oldVal = m[3].trim();
  if (oldVal === newFormattedValue) {
    return { text: blockBody, changed: false };
  }
  const start = m.index + m[1].length + m[2].length;
  const end = start + m[3].length;
  const patched = blockBody.slice(0, start) + newFormattedValue + blockBody.slice(end);
  return { text: patched, changed: true };
}

/**
 * Patch one or many ClearNC operations cleanly in source text.
 * `patches` is an array of `{ source_line, op_kind, updates: Array<{ key, value, unit }> }`.
 * Applies patches in descending offset order so earlier line offsets never shift.
 */
export function patchClearncSourceOps(source, patches) {
  if (!source || !Array.isArray(patches) || patches.length === 0) {
    return { source, changedCount: 0 };
  }

  // Resolve block ranges upfront against the original source
  const resolved = [];
  const seenRanges = new Set();
  for (const p of patches) {
    const range = findOpBlockRange(source, p.source_line, p.op_kind);
    if (!range) continue;
    const rangeKey = `${range.openIdx}:${range.closeIdx}`;
    if (seenRanges.has(rangeKey)) continue;
    seenRanges.add(rangeKey);
    resolved.push({ ...p, range });
  }

  // Sort bottom-up by openIdx so splicing never invalidates earlier ranges
  resolved.sort((a, b) => b.range.openIdx - a.range.openIdx);

  let out = source;
  let changedCount = 0;

  for (const item of resolved) {
    const { openIdx, closeIdx } = item.range;
    let inner = out.slice(openIdx + 1, closeIdx);
    let opChanged = false;
    for (const upd of item.updates || []) {
      if (!upd || !upd.key || upd.value === null || upd.value === undefined) continue;
      const formatted = formatClearncQuantity(upd.value, upd.unit);
      const res = patchFieldInBlock(inner, upd.key, formatted);
      if (res.changed) {
        inner = res.text;
        opChanged = true;
      }
    }
    if (opChanged) {
      out = out.slice(0, openIdx + 1) + inner + out.slice(closeIdx);
      changedCount++;
    }
  }

  return { source: out, changedCount };
}

/* ===== AUTO-DEFAULTS TRANSPARENCY & SAFE SOURCE-EDITING UTILITIES ===== */

const NON_OP_BLOCK_KEYWORDS = new Set([
  'program',
  'params',
  'tools',
  'tool',
  'contour',
  'profile',
  'setup',
  'step',
  'workholding',
  'stock',
  'machine',
  'fixture',
  'clamp',
  'pin',
  'macro',
  'stages',
  'soft_jaws',
  'defaults',
]);

function getLineBoundsByNumber(source, lineNum) {
  if (!source || !Number.isInteger(lineNum) || lineNum < 1) return null;
  let curLine = 1;
  let start = 0;
  const len = source.length;
  while (curLine < lineNum && start < len) {
    const nl = source.indexOf('\n', start);
    if (nl === -1) return null;
    start = nl + 1;
    curLine++;
  }
  if (curLine !== lineNum) return null;
  let end = source.indexOf('\n', start);
  if (end === -1) end = len;
  if (end > start && source[end - 1] === '\r') end--;
  return { start, end };
}

function skipCommentOrString(source, i, limit) {
  const ch = source[i];
  if (ch === '/' && source[i + 1] === '/') {
    i += 2;
    while (i < limit && source[i] !== '\n') i++;
    return i;
  }
  if (ch === '/' && source[i + 1] === '*') {
    i += 2;
    while (i < limit) {
      if (source[i] === '*' && source[i + 1] === '/') return i + 2;
      i++;
    }
    return limit;
  }
  if (ch === '"') {
    i++;
    while (i < limit) {
      if (source[i] === '\\') {
        i += 2;
        continue;
      }
      if (source[i] === '"') return i + 1;
      i++;
    }
    return limit;
  }
  return i;
}

/**
 * Locate the exact `{ ... }` range of an operation starting on 1-based `lineNum`.
 * Never crosses into a following operation and never matches `defaults { ... }`
 * unless `allowDefaults: true` is explicitly passed.
 */
export function findOpBlockForLine(source, lineNum, { opKind = null, allowDefaults = false } = {}) {
  const bounds = getLineBoundsByNumber(source, lineNum);
  if (!bounds) return null;

  const len = source.length;
  let i = bounds.start;
  while (i < bounds.end) {
    const ch = source[i];
    if (ch === ' ' || ch === '\t') {
      i++;
      continue;
    }
    if (ch === '/' && source[i + 1] === '*') {
      i = skipCommentOrString(source, i, len);
      continue;
    }
    break;
  }
  if (i >= bounds.end) return null;
  if (source[i] === '/' && source[i + 1] === '/') return null;

  // Read leading operation identifier
  if (!/[A-Za-z_]/.test(source[i])) return null;
  const identStart = i;
  while (i < bounds.end && /[A-Za-z0-9_]/.test(source[i])) i++;
  const ident = source.slice(identStart, i);

  if (NON_OP_BLOCK_KEYWORDS.has(ident)) {
    if (!(allowDefaults && ident === 'defaults')) return null;
  }
  if (opKind && ident !== opKind) return null;

  // Scan from end of ident to opening `{` (same line, or immediate next line for Allman style)
  let openIdx = -1;
  let crossedNewline = false;
  while (i < len) {
    const ch = source[i];
    if (ch === ' ' || ch === '\t' || ch === '\r') {
      i++;
      continue;
    }
    if (ch === '\n') {
      if (crossedNewline) return null;
      crossedNewline = true;
      i++;
      continue;
    }
    if (ch === '/' && (source[i + 1] === '/' || source[i + 1] === '*')) {
      i = skipCommentOrString(source, i, len);
      continue;
    }
    if (ch === '{') {
      openIdx = i;
      break;
    }
    return null;
  }
  if (openIdx < 0) return null;

  // Match closing `}`, ignoring strings and comments
  let depth = 0;
  i = openIdx;
  while (i < len) {
    const ch = source[i];
    if (ch === '"' || (ch === '/' && (source[i + 1] === '/' || source[i + 1] === '*'))) {
      i = skipCommentOrString(source, i, len);
      continue;
    }
    if (ch === '{') {
      depth++;
    } else if (ch === '}') {
      depth--;
      if (depth === 0) {
        return { opKind: ident, openIdx, closeIdx: i };
      }
    }
    i++;
  }
  return null;
}

/**
 * Scan all top-level `key: value` parameter spans inside a `{ ... }` op block.
 * Tracks nested `(...)`, `{...}`, `[...]`, string literals, and comments so values like
 * `entry: helix(dia: 0.7mm, ramp: 2deg)` or `lead_in: arc(rad: 0.45mm)` stay atomic.
 */
export function scanTopLevelBlockParams(source, openIdx, closeIdx) {
  const params = [];
  if (!source || openIdx < 0 || closeIdx <= openIdx || closeIdx >= source.length) {
    return params;
  }

  let i = openIdx + 1;
  while (i < closeIdx) {
    const ch = source[i];
    if (ch === ' ' || ch === '\t' || ch === '\r' || ch === '\n' || ch === ',') {
      i++;
      continue;
    }
    if (ch === '"' || (ch === '/' && (source[i + 1] === '/' || source[i + 1] === '*'))) {
      i = skipCommentOrString(source, i, closeIdx);
      continue;
    }

    if (/[A-Za-z_]/.test(ch)) {
      const keyStart = i;
      while (i < closeIdx && /[A-Za-z0-9_]/.test(source[i])) i++;
      const keyEnd = i;
      let la = i;
      while (la < closeIdx && (source[la] === ' ' || source[la] === '\t')) la++;

      if (la < closeIdx && source[la] === ':' && source[la + 1] !== ':') {
        const key = source.slice(keyStart, keyEnd);
        const colonIdx = la;
        let v = colonIdx + 1;
        while (v < closeIdx && (source[v] === ' ' || source[v] === '\t')) v++;
        const valStart = v;

        let parenDepth = 0;
        let braceDepth = 0;
        let bracketDepth = 0;
        let prevWasWs = false;

        while (v < closeIdx) {
          const c = source[v];
          if (c === '"' || (c === '/' && (source[v + 1] === '/' || source[v + 1] === '*'))) {
            if (parenDepth === 0 && braceDepth === 0 && bracketDepth === 0 && c === '/') {
              break; // comment terminates top-level value
            }
            v = skipCommentOrString(source, v, closeIdx);
            prevWasWs = false;
            continue;
          }
          if (c === '(') {
            parenDepth++;
            v++;
            prevWasWs = false;
            continue;
          }
          if (c === ')') {
            if (parenDepth > 0) parenDepth--;
            v++;
            prevWasWs = false;
            continue;
          }
          if (c === '{') {
            braceDepth++;
            v++;
            prevWasWs = false;
            continue;
          }
          if (c === '}') {
            if (braceDepth > 0) braceDepth--;
            v++;
            prevWasWs = false;
            continue;
          }
          if (c === '[') {
            bracketDepth++;
            v++;
            prevWasWs = false;
            continue;
          }
          if (c === ']') {
            if (bracketDepth > 0) bracketDepth--;
            v++;
            prevWasWs = false;
            continue;
          }

          if (parenDepth === 0 && braceDepth === 0 && bracketDepth === 0) {
            if (c === ',' || c === '\n' || c === '\r') break;
            // Handle comma-less single-line sibling key (`key1: 1mm key2: 2mm`)
            if (prevWasWs && /[A-Za-z_]/.test(c)) {
              let kEnd = v;
              while (kEnd < closeIdx && /[A-Za-z0-9_]/.test(source[kEnd])) kEnd++;
              let kColon = kEnd;
              while (kColon < closeIdx && (source[kColon] === ' ' || source[kColon] === '\t')) kColon++;
              if (kColon < closeIdx && source[kColon] === ':' && source[kColon + 1] !== ':') {
                break;
              }
            }
          }

          prevWasWs = c === ' ' || c === '\t';
          v++;
        }

        let valEnd = v;
        while (valEnd > valStart && (source[valEnd - 1] === ' ' || source[valEnd - 1] === '\t')) {
          valEnd--;
        }

        params.push({
          key,
          keyStart,
          keyEnd,
          colonIdx,
          valStart,
          valEnd,
        });
        i = v;
        continue;
      }
      continue;
    }

    // Skip any other unexpected punctuation safely
    i++;
  }

  return params;
}

/**
 * Safely remove a single top-level `key: value` parameter from an operation on 1-based `lineNum`.
 * Preserves surrounding commas, spacing, nested `(...)` values on other params, comments,
 * strings, and never modifies `defaults { ... }` unless `options.allowDefaults === true`.
 */
export function removeParamFromOpLine(source, lineNum, key, options = {}) {
  if (!source || !key || !Number.isInteger(lineNum) || lineNum < 1) {
    return { source: source ?? '', changed: false };
  }

  const block = findOpBlockForLine(source, lineNum, options);
  if (!block) return { source, changed: false };

  const params = scanTopLevelBlockParams(source, block.openIdx, block.closeIdx);
  const idx = params.findIndex((p) => p.key === key);
  if (idx === -1) return { source, changed: false };

  const target = params[idx];

  // Check if the parameter occupies its own line inside a multi-line op block
  const lineStart = source.lastIndexOf('\n', target.keyStart - 1) + 1;
  let lineEnd = source.indexOf('\n', target.valEnd);
  const hasTrailingNl = lineEnd !== -1;
  const lineEndWithNl = hasTrailingNl ? lineEnd + 1 : source.length;
  const contentLineEnd = hasTrailingNl && lineEnd > lineStart && source[lineEnd - 1] === '\r'
    ? lineEnd - 1
    : (hasTrailingNl ? lineEnd : source.length);

  const beforeOnLine = source.slice(lineStart, target.keyStart);
  const afterOnLine = source.slice(target.valEnd, contentLineEnd);

  if (/^[ \t]*$/.test(beforeOnLine)) {
    // Pure standalone line (optional trailing comma + whitespace only) -> remove entire line
    if (/^[ \t]*,?[ \t]*$/.test(afterOnLine)) {
      const next = source.slice(0, lineStart) + source.slice(lineEndWithNl);
      return { source: next, changed: true };
    }
    // Standalone param followed by an inline comment on the same line -> keep the comment intact
    const commentMatch = afterOnLine.match(/^[ \t]*,?[ \t]*(\/\/|\/\*)/);
    if (commentMatch) {
      const commentOffset = target.valEnd + afterOnLine.indexOf(commentMatch[1]);
      const next = source.slice(0, target.keyStart) + source.slice(commentOffset);
      return { source: next, changed: true };
    }
  }

  // Inline / single-line op removal with spotless comma & whitespace cleanup
  let afterWs = target.valEnd;
  while (afterWs < block.closeIdx && (source[afterWs] === ' ' || source[afterWs] === '\t')) {
    afterWs++;
  }
  const hasTrailingComma = afterWs < block.closeIdx && source[afterWs] === ',';

  let beforeWs = target.keyStart;
  while (beforeWs > block.openIdx + 1 && (source[beforeWs - 1] === ' ' || source[beforeWs - 1] === '\t')) {
    beforeWs--;
  }
  const hasLeadingComma = beforeWs > block.openIdx + 1 && source[beforeWs - 1] === ',';
  const hasNextParam = idx < params.length - 1;

  let cutStart = target.keyStart;
  let cutEnd = target.valEnd;
  let replacement = '';

  if (hasTrailingComma && hasNextParam) {
    // First or middle param with trailing comma: remove `key: value, `
    cutStart = target.keyStart;
    cutEnd = afterWs + 1;
    while (cutEnd < block.closeIdx && (source[cutEnd] === ' ' || source[cutEnd] === '\t')) {
      cutEnd++;
    }
  } else if (hasLeadingComma) {
    // Last param (with or without trailing comma before `}`): remove `, key: value[,]`
    cutStart = beforeWs - 1;
    while (cutStart > block.openIdx + 1 && (source[cutStart - 1] === ' ' || source[cutStart - 1] === '\t')) {
      cutStart--;
    }
    cutEnd = hasTrailingComma ? afterWs + 1 : target.valEnd;
  } else {
    // Only param in block, or comma-less inline param
    cutStart = target.keyStart;
    cutEnd = hasTrailingComma ? afterWs + 1 : target.valEnd;

    const charBefore = cutStart > 0 ? source[cutStart - 1] : '';
    const charAfter = cutEnd < source.length ? source[cutEnd] : '';
    if ((charBefore === ' ' || charBefore === '\t') && (charAfter === ' ' || charAfter === '\t')) {
      // Collapse double spaces to a single space
      while (cutEnd < block.closeIdx && (source[cutEnd] === ' ' || source[cutEnd] === '\t')) {
        cutEnd++;
      }
      if (cutEnd === block.closeIdx) {
        // Only param in `{ key: val }` -> keep clean `{ }`
        replacement = '';
      }
    } else if (charAfter === ' ' || charAfter === '\t') {
      while (cutEnd < block.closeIdx && (source[cutEnd] === ' ' || source[cutEnd] === '\t')) {
        cutEnd++;
      }
    }
  }

  const next = source.slice(0, cutStart) + replacement + source.slice(cutEnd);
  return { source: next, changed: next !== source };
}

const PROCESS_INTENT_ALLOWANCE_KEYS = new Set(['leave_wall', 'leave_floor']);

/**
 * Returns true when a diff entry represents an intentional non-zero wall/floor
 * stock allowance (`leave_wall` / `leave_floor` with `verdict !== 'same'`).
 * Such entries encode machining process intent (stock left for finishing)
 * and must NEVER be auto-cleaned or offered a `[Use Auto]` / `[Omit & Use Auto]` button.
 */
export function isNonZeroAllowanceDiff(diff) {
  if (!diff || !PROCESS_INTENT_ALLOWANCE_KEYS.has(diff.key)) return false;
  return diff.verdict !== 'same';
}

/**
 * Determine whether an explicit param diff row or editor hover card may offer an
 * `[Omit & Use Auto]` / `[Use Auto]` button.
 * Defense-in-depth: never permits omitting `comp_mode` or non-zero
 * `leave_wall` / `leave_floor` process-intent allowances (`verdict !== 'same'`).
 */
export function canOmitExplicitDiff(diff, isCleanable = isDiffCleanable(diff)) {
  if (!diff || !diff.key) return false;
  if (diff.key === 'comp_mode') return false;
  if (isNonZeroAllowanceDiff(diff)) return false;
  const isInlineOp =
    diff.inline_removable !== false &&
    (diff.inline_removable === true || diff.source_origin === 'op');
  if (!isInlineOp) return false;
  return diff.verdict === 'same'
    ? Boolean(isCleanable)
    : AUTO_STRIPPABLE_CUTTING_KEYS.has(diff.key);
}

/**
 * Determine whether an `ExplicitParamDiff` is provably safe for `Clean Redundant` to strip
 * with zero G-code / cycle-time drift.
 *
 * - Never strips `comp_mode` (shop-floor G41/G42 cutter compensation setting).
 * - Never strips non-zero `leave_wall` / `leave_floor` process-intent allowances (`verdict !== 'same'`).
 * - Trusts the backend's closed-loop shadow-verified `diff.cleanable` boolean when present.
 * - Falls back to strict `<= 0.5%` tolerance for legacy WASM payloads without `cleanable`.
 */
export function isDiffCleanable(diff) {
  if (!diff || !diff.key || diff.key === 'comp_mode') return false;
  if (isNonZeroAllowanceDiff(diff)) return false;
  if (typeof diff.cleanable === 'boolean') return diff.cleanable;
  return (
    diff.verdict === 'same' &&
    diff.source_origin === 'op' &&
    (diff.delta_pct == null || Math.abs(Number(diff.delta_pct)) <= 0.5)
  );
}

/**
 * Compute per-source-line cleanable keys using INTERSECTION across all `audit.ops`
 * sharing the same `source_line` (loops, multi-contour/multi-boundary expansions, macros).
 * Returns Map<source_line, { source_line, op_kind, keys: string[] }> with only non-empty entries.
 */
function getCleanableKeysByLine(audit) {
  const ops = getAuditOps(audit);
  const byLine = new Map();

  for (const op of ops) {
    if (!op || !Number.isInteger(op.source_line) || op.source_line < 1) continue;
    const diffs = Array.isArray(op.explicit_diffs) ? op.explicit_diffs : [];
    const cleanableKeys = [];
    const cleanableSet = new Set();
    for (const d of diffs) {
      if (isDiffCleanable(d) && !cleanableSet.has(d.key)) {
        cleanableSet.add(d.key);
        cleanableKeys.push(d.key);
      }
    }

    if (!byLine.has(op.source_line)) {
      byLine.set(op.source_line, {
        source_line: op.source_line,
        op_kind: op.op_kind || null,
        keys: cleanableKeys,
      });
    } else {
      const existing = byLine.get(op.source_line);
      // Shared source_line MUST take the INTERSECTION (never union!) across all ops on that line
      existing.keys = existing.keys.filter((k) => cleanableSet.has(k));
      if (!existing.op_kind && op.op_kind) {
        existing.op_kind = op.op_kind;
      }
    }
  }

  for (const [line, entry] of byLine.entries()) {
    if (entry.keys.length === 0) {
      byLine.delete(line);
    }
  }
  return byLine;
}

/**
 * Safely strip ONLY verified cleanable redundant explicit `key: value` parameters written directly
 * on operations (`isDiffCleanable(diff)` intersected across shared `source_line`s) in descending
 * line order. Never touches `comp_mode`, conservative/aggressive/custom overrides, `defaults { ... }`,
 * comments, or strings.
 */
export function cleanRedundantParamsInSource(source, audit) {
  if (!source || !audit) {
    return { source: source ?? '', removedCount: 0, opCount: 0 };
  }

  const opsByLine = getCleanableKeysByLine(audit);
  if (opsByLine.size === 0) {
    return { source, removedCount: 0, opCount: 0 };
  }

  // Sort bottom-up by source_line so multi-line deletions never shift earlier line numbers
  const tasks = Array.from(opsByLine.values()).sort((a, b) => b.source_line - a.source_line);

  let out = source;
  let removedCount = 0;
  let opCount = 0;

  for (const task of tasks) {
    let opRemoved = 0;
    for (const key of task.keys) {
      const res = removeParamFromOpLine(out, task.source_line, key, { opKind: task.op_kind });
      if (res.changed) {
        out = res.source;
        removedCount++;
        opRemoved++;
      }
    }
    if (opRemoved > 0) opCount++;
  }

  return { source: out, removedCount, opCount };
}

/* ===== RESOLVED OPERATION RECIPE, OP-LEVEL USE AUTO & PROGRAM-LEVEL AUTO ALL ===== */

/**
 * Strict allowlist of cutting-parameter keys that Operation-level "Use Auto" and
 * Program-level "Auto All" may strip when audited as inline-removable on an operation line.
 * NEVER includes geometry, tool, datums, z_top/z_bottom/depth, leave_wall/leave_floor,
 * comp_mode, coolant, or cut_direction.
 */
export const AUTO_STRIPPABLE_CUTTING_KEYS = new Set([
  'speed',
  'feed',
  'step_down',
  'step_over',
  'depth_of_cut',
  'doc',
  'peck',
  'entry',
  'lead_in',
  'lead_out',
  'strategy',
]);

const FINISHING_OP_KINDS = new Set([
  'turn_finish',
  'chamfer',
  'edge_break',
  'ream',
  'tap',
  'rigid_tap',
  'thread',
  'bore',
  'finish_bore',
]);

const PROFILE_OP_KINDS = new Set([
  'profile_outside',
  'profile_inside',
  'contour',
]);

const RECIPE_PARAM_ORDER = [
  'speed',
  'feed',
  'step_over',
  'step_down',
  'depth_of_cut',
  'doc',
  'peck',
  'entry',
];

const RECIPE_PARAM_LABELS = {
  speed: 'Speed',
  feed: 'Feed',
  step_over: 'Step-over',
  step_down: 'Step-down',
  depth_of_cut: 'DOC',
  doc: 'DOC',
  peck: 'Peck',
  entry: 'Entry',
  lead_in: 'Lead-in',
  lead_out: 'Lead-out',
  strategy: 'Strategy',
};

/**
 * Return the operations array from an `AutoDefaultsAudit` payload (supports both `ops`
 * and `operations` property names for forward/backward compatibility).
 */
export function getAuditOps(audit) {
  if (!audit) return [];
  if (Array.isArray(audit.ops)) return audit.ops;
  if (Array.isArray(audit.operations)) return audit.operations;
  return [];
}

function parseLeadingPositiveMm(valStr) {
  if (valStr === null || valStr === undefined) return 0;
  const m = String(valStr).trim().match(/^(-?[0-9]+(?:\.[0-9]+)?)/);
  if (!m) return 0;
  const n = Number(m[1]);
  return Number.isFinite(n) ? n : 0;
}

/**
 * Determine whether an operation is a finishing cut.
 * Trusts the backend `auditOp.is_finishing` boolean when present, and falls back to a
 * deterministic heuristic for older WASM binaries.
 */
export function isOpFinishing(auditOp, healthOp = null) {
  if (typeof auditOp?.is_finishing === 'boolean') return auditOp.is_finishing;
  if (typeof healthOp?.is_finishing === 'boolean') return healthOp.is_finishing;

  const kind = String(auditOp?.op_kind || healthOp?.op_kind || '').toLowerCase();
  if (!kind) return false;
  if (FINISHING_OP_KINDS.has(kind)) return true;

  const strategy = String(auditOp?.resolved_recipe?.strategy || '').toLowerCase();
  if (strategy.includes('finish')) return true;
  if (strategy.includes('rough') || strategy.includes('peel') || strategy.includes('hem')) return false;

  if (PROFILE_OP_KINDS.has(kind)) {
    const diffs = Array.isArray(auditOp?.explicit_diffs) ? auditOp.explicit_diffs : [];
    const autoApplied = Array.isArray(auditOp?.auto_applied) ? auditOp.auto_applied : [];
    const leaveWallDiff = diffs.find((d) => d?.key === 'leave_wall');
    if (leaveWallDiff && parseLeadingPositiveMm(leaveWallDiff.user_value) > 1e-4) {
      return false;
    }
    const leaveWallAuto = autoApplied.find((a) => a?.key === 'leave_wall');
    if (leaveWallAuto && parseLeadingPositiveMm(leaveWallAuto.value) > 1e-4) {
      return false;
    }
    return true;
  }

  return false;
}

/**
 * Return the deduplicated list of inline-removable cutting-parameter keys on `auditOp`.
 * Strictly enforces `AUTO_STRIPPABLE_CUTTING_KEYS` and never touches inherited `defaults { ... }`
 * parameters, geometry, tool, datums, depth extents, allowances, or `comp_mode`.
 * When `source` is provided, also verifies each key exists as a top-level inline param in the op block.
 */
export function getRemovableCuttingKeysForOp(auditOp, source = null) {
  if (!auditOp || !Number.isInteger(auditOp.source_line) || auditOp.source_line < 1) {
    return [];
  }

  let presentInlineKeys = null;
  let inlineParamRaw = null;
  if (typeof source === 'string' && source.length > 0) {
    const block = findOpBlockForLine(source, auditOp.source_line, {
      opKind: auditOp.op_kind || null,
      allowDefaults: false,
    });
    if (!block) return [];
    const params = scanTopLevelBlockParams(source, block.openIdx, block.closeIdx);
    presentInlineKeys = new Set();
    inlineParamRaw = new Map();
    for (const p of params) {
      presentInlineKeys.add(p.key);
      if (!inlineParamRaw.has(p.key)) {
        inlineParamRaw.set(p.key, source.slice(p.valStart, p.valEnd).trim());
      }
    }
  }

  const keys = [];
  const blockedKeys = new Set();
  const addKey = (k) => {
    if (!k || !AUTO_STRIPPABLE_CUTTING_KEYS.has(k)) return;
    if (blockedKeys.has(k)) return;
    if (presentInlineKeys && !presentInlineKeys.has(k)) return;
    if (!keys.includes(k)) keys.push(k);
  };

  for (const d of auditOp.explicit_diffs || []) {
    if (!d || !d.key) continue;
    if (d.inline_removable === false) {
      blockedKeys.add(d.key);
      continue;
    }
    const isInline = d.inline_removable === true || d.source_origin === 'op';
    if (!isInline) continue;
    addKey(d.key);
  }

  // Also honor explicit inline_removable / manual cutting params from resolved_recipe when present
  const recipeParams = auditOp.resolved_recipe?.params;
  if (Array.isArray(recipeParams)) {
    for (const p of recipeParams) {
      if (!p || !p.key) continue;
      if (p.inline_removable === false) {
        blockedKeys.add(p.key);
        continue;
      }
      const isManualOrigin = p.origin === 'manual' || p.origin === 'op' || p.origin === 'explicit';
      const isInline =
        p.inline_removable === true ||
        (isManualOrigin && (!presentInlineKeys || presentInlineKeys.has(p.key)));
      if (!isInline) continue;
      addKey(p.key);
    }
  }

  // Detect explicit inline `strategy: <non-auto>` overrides even when `strategy` wasn't
  // recorded in `explicit_diffs` (e.g. pockets whose only manual override is `strategy: hem`).
  if (!blockedKeys.has('strategy') && !keys.includes('strategy')) {
    if (inlineParamRaw && inlineParamRaw.has('strategy')) {
      const rawStrat = String(inlineParamRaw.get('strategy') || '').trim().toLowerCase();
      if (rawStrat && rawStrat !== 'auto') {
        addKey('strategy');
      }
    } else if (!presentInlineKeys) {
      const stratOrigin = String(auditOp.resolved_recipe?.strategy_origin || '').trim().toLowerCase();
      if (stratOrigin === 'manual' || stratOrigin === 'op' || stratOrigin === 'explicit') {
        addKey('strategy');
      }
    }
  }

  return keys;
}

/**
 * Pure single-operation source-stripping helper for Operation-level "Use Auto".
 * Strips ONLY audited inline-removable cutting-parameter overrides on `auditOp` while
 * preserving geometry, tool, datums, z_top/z_bottom/depth, leave_wall/leave_floor,
 * comp_mode, shared `defaults { ... }` blocks, commas, braces, comments, and indentation.
 */
export function stripCuttingOverridesFromOp(source, auditOp, options = {}) {
  if (!source || !auditOp || !Number.isInteger(auditOp.source_line) || auditOp.source_line < 1) {
    return { source: source ?? '', changed: false, removedKeys: [], removedCount: 0 };
  }

  const candidateKeys = Array.isArray(options.keys)
    ? options.keys.filter((k) => AUTO_STRIPPABLE_CUTTING_KEYS.has(k))
    : getRemovableCuttingKeysForOp(auditOp, source);

  if (candidateKeys.length === 0) {
    return { source, changed: false, removedKeys: [], removedCount: 0 };
  }

  let out = source;
  const removedKeys = [];
  for (const key of candidateKeys) {
    const res = removeParamFromOpLine(out, auditOp.source_line, key, {
      opKind: auditOp.op_kind || null,
      allowDefaults: false,
    });
    if (res.changed) {
      out = res.source;
      removedKeys.push(key);
    }
  }

  return {
    source: out,
    changed: removedKeys.length > 0 && out !== source,
    removedKeys,
    removedCount: removedKeys.length,
  };
}

/**
 * Pure program/setup-level source-stripping helper for Program-level "Auto All…".
 * Removes audited inline-removable cutting-parameter overrides across matching operations
 * in descending `source_line` order so multi-line deletions never shift earlier lines.
 *
 * Options:
 * - `keepFinishing` (default `true`): skips operations where `isOpFinishing(op)` is true.
 * - `setupIndex` (default `null`): when set to a positive integer, restricts edits to that setup.
 */
export function stripCuttingOverridesInSource(
  source,
  audit,
  { keepFinishing = true, setupIndex = null } = {}
) {
  const empty = {
    source: source ?? '',
    changed: false,
    removedCount: 0,
    opCount: 0,
    affectedLines: [],
    skippedFinishingOpCount: 0,
    skippedFinishingParamCount: 0,
    perOpRemoved: [],
  };
  const ops = getAuditOps(audit);
  if (!source || ops.length === 0) return empty;

  const targetSetup = Number.isInteger(setupIndex) && setupIndex > 0 ? setupIndex : null;
  const tasksByLine = new Map();
  let skippedFinishingOpCount = 0;
  let skippedFinishingParamCount = 0;
  const seenSkippedLines = new Set();

  for (const op of ops) {
    if (!op || !Number.isInteger(op.source_line) || op.source_line < 1) continue;
    const opSetup = Number.isInteger(op.setup_index) && op.setup_index > 0 ? op.setup_index : 1;
    if (targetSetup !== null && opSetup !== targetSetup) continue;

    const keys = getRemovableCuttingKeysForOp(op, source);
    if (keys.length === 0) continue;

    if (keepFinishing && isOpFinishing(op)) {
      const skipKey = `${op.source_line}:${op.op_kind || ''}`;
      if (!seenSkippedLines.has(skipKey)) {
        seenSkippedLines.add(skipKey);
        skippedFinishingOpCount++;
        skippedFinishingParamCount += keys.length;
      }
      continue;
    }

    const entryKey = `${op.source_line}:${op.op_kind || ''}`;
    if (!tasksByLine.has(entryKey)) {
      tasksByLine.set(entryKey, {
        op,
        source_line: op.source_line,
        op_kind: op.op_kind || null,
        setup_index: opSetup,
        step_index: op.step_index || 1,
        keys: [...keys],
      });
    } else {
      const existing = tasksByLine.get(entryKey);
      for (const k of keys) {
        if (!existing.keys.includes(k)) existing.keys.push(k);
      }
    }
  }

  // Bottom-up by source_line so multi-line deletions never invalidate earlier line numbers
  const tasks = Array.from(tasksByLine.values()).sort((a, b) => b.source_line - a.source_line);

  let out = source;
  let removedCount = 0;
  let opCount = 0;
  const affectedLines = [];
  const perOpRemoved = [];

  for (const task of tasks) {
    const res = stripCuttingOverridesFromOp(out, task.op, { keys: task.keys });
    if (res.changed) {
      out = res.source;
      removedCount += res.removedCount;
      opCount++;
      affectedLines.push(task.source_line);
      perOpRemoved.push({
        source_line: task.source_line,
        op_kind: task.op_kind,
        setup_index: task.setup_index,
        step_index: task.step_index,
        keys: res.removedKeys,
      });
    }
  }

  affectedLines.sort((a, b) => a - b);
  perOpRemoved.sort((a, b) => a.source_line - b.source_line);

  return {
    source: out,
    changed: removedCount > 0 && out !== source,
    removedCount,
    opCount,
    affectedLines,
    skippedFinishingOpCount,
    skippedFinishingParamCount,
    perOpRemoved,
  };
}

/**
 * Normalize backend parameter origin strings into calm, consistent UI tags:
 * `Auto`, `Manual`, or `Default`.
 */
export function normalizeRecipeOrigin(origin) {
  const raw = String(origin || '').toLowerCase().trim();
  if (raw === 'auto' || raw === 'auto_applied') {
    return { code: 'auto', label: 'Auto' };
  }
  if (raw === 'manual' || raw === 'op' || raw === 'explicit') {
    return { code: 'manual', label: 'Manual' };
  }
  if (
    raw === 'step_default' ||
    raw === 'setup_default' ||
    raw === 'program_default' ||
    raw === 'default'
  ) {
    return { code: 'default', label: 'Default' };
  }
  return { code: 'auto', label: 'Auto' };
}

/**
 * Format a parameter value alongside its effective value (e.g. RCT chip-thinned feed):
 * `"430 mm/min"` + `"602 mm/min"` -> `"430 → 602 mm/min"`.
 */
export function formatEffectiveParamValue(value, effectiveValue) {
  const base = String(value || '').trim();
  const eff = String(effectiveValue || '').trim();
  if (!eff || eff === base) return base;

  const baseMatch = base.match(/^([0-9]+(?:\.[0-9]+)?)\s*(.+)$/);
  const effMatch = eff.match(/^([0-9]+(?:\.[0-9]+)?)\s*(.+)$/);
  if (baseMatch && effMatch && baseMatch[2].trim().toLowerCase() === effMatch[2].trim().toLowerCase()) {
    return `${baseMatch[1]} → ${effMatch[1]} ${effMatch[2].trim()}`;
  }
  return `${base} → ${eff}`;
}

function inferFallbackStrategyName(healthOp, auditOp, finishing) {
  const kind = String(auditOp?.op_kind || healthOp?.op_kind || '').toLowerCase();
  const diffs = Array.isArray(auditOp?.explicit_diffs) ? auditOp.explicit_diffs : [];
  const autoApplied = Array.isArray(auditOp?.auto_applied) ? auditOp.auto_applied : [];
  const stratItem =
    diffs.find((d) => d?.key === 'strategy') || autoApplied.find((a) => a?.key === 'strategy');
  const stratText = String(
    stratItem?.user_value || stratItem?.value || healthOp?.summary_note || ''
  ).toLowerCase();

  if (kind === 'pocket') {
    if (stratText.includes('hem') && stratText.includes('rct')) return 'HEM Adaptive + RCT';
    if (stratText.includes('hem')) return 'HEM Adaptive';
    if (stratText.includes('adaptive') || stratText.includes('trochoidal')) return 'Adaptive Pocket';
    return 'Conventional Pocket';
  }
  if (kind === 'face_mill' || kind === 'face' || kind === 'back_face') return 'Face Mill';
  if (PROFILE_OP_KINDS.has(kind)) {
    if (stratText.includes('hem') || stratText.includes('peel')) {
      return stratText.includes('rct') ? 'HEM Outside Peel + RCT' : 'HEM Outside Peel';
    }
    return finishing ? 'Profile Finish' : 'Profile Rough';
  }
  if (kind === 'drill') {
    const hasPeck =
      diffs.some((d) => d?.key === 'peck') || autoApplied.some((a) => a?.key === 'peck');
    return hasPeck ? 'Peck Drill' : 'Drill';
  }
  if (kind === 'spot_drill') return 'Spot Drill';
  if (kind === 'tap' || kind === 'rigid_tap') return 'Tap';
  if (kind === 'ream') return 'Ream';
  if (kind === 'bore' || kind === 'finish_bore') return 'Bore';
  if (kind === 'chamfer' || kind === 'edge_break') return 'Chamfer';
  if (kind === 'slot') return 'Slot Mill';
  if (kind === 'turn_rough') return 'Turn Rough';
  if (kind === 'turn_finish') return 'Turn Finish';
  if (kind === 'thread') return 'Thread';
  if (kind === 'groove') return 'Groove';
  if (kind === 'part_off') return 'Part Off';

  if (!kind) return 'Operation';
  return kind
    .split('_')
    .map((w) => (w ? w[0].toUpperCase() + w.slice(1) : ''))
    .join(' ');
}

/**
 * Resolve an operation's complete cutting recipe from backend `auditOp.resolved_recipe`,
 * or synthesize a clean graceful fallback from existing `auto_defaults_audit` + `process_health`
 * fields when running against older WASM binaries.
 */
export function resolveOperationRecipe(healthOp = null, auditOp = null) {
  const finishing = isOpFinishing(auditOp, healthOp);
  const rr = auditOp?.resolved_recipe;

  if (rr && (rr.strategy || (Array.isArray(rr.params) && rr.params.length > 0))) {
    const params = (Array.isArray(rr.params) ? rr.params : [])
      .map((p) => {
        if (!p || !p.key) return null;
        const val = String(p.value ?? '').trim();
        if (!val) return null;
        const effVal = p.effective_value ? String(p.effective_value).trim() : null;
        return {
          key: String(p.key),
          label: String(p.label || RECIPE_PARAM_LABELS[p.key] || p.key),
          value: val,
          effectiveValue: effVal && effVal !== val ? effVal : null,
          origin: normalizeRecipeOrigin(p.origin),
        };
      })
      .filter(Boolean);

    return {
      strategy: String(rr.strategy || inferFallbackStrategyName(healthOp, auditOp, finishing)),
      rctActive: Boolean(rr.rct_active),
      rctFactor:
        typeof rr.rct_factor === 'number' && Number.isFinite(rr.rct_factor) && rr.rct_factor > 1.01
          ? rr.rct_factor
          : null,
      zLevels: Number.isInteger(rr.z_levels) && rr.z_levels > 0 ? rr.z_levels : null,
      isFinishing: finishing,
      params,
      isFallback: false,
    };
  }

  // Graceful fallback synthesis from auditOp + healthOp
  const byKey = new Map();
  for (const diff of auditOp?.explicit_diffs || []) {
    if (!diff?.key || !RECIPE_PARAM_ORDER.includes(diff.key)) continue;
    const val = String(diff.user_value || '').trim();
    if (!val) continue;
    byKey.set(diff.key, {
      key: diff.key,
      label: RECIPE_PARAM_LABELS[diff.key] || diff.key,
      value: val,
      effectiveValue: null,
      origin: normalizeRecipeOrigin(diff.source_origin || 'manual'),
    });
  }
  for (const item of auditOp?.auto_applied || []) {
    if (!item?.key || !RECIPE_PARAM_ORDER.includes(item.key) || byKey.has(item.key)) continue;
    const val = String(item.value || '').trim();
    if (!val) continue;
    byKey.set(item.key, {
      key: item.key,
      label: RECIPE_PARAM_LABELS[item.key] || item.key,
      value: val,
      effectiveValue: null,
      origin: { code: 'auto', label: 'Auto' },
    });
  }

  if (healthOp) {
    if (!byKey.has('speed') && healthOp.speed && Number.isFinite(Number(healthOp.speed.prog_value))) {
      byKey.set('speed', {
        key: 'speed',
        label: 'Speed',
        value: `${fmtParamValue(healthOp.speed.prog_value, healthOp.speed.prog_unit)} ${healthOp.speed.prog_unit || ''}`.trim(),
        effectiveValue: null,
        origin: { code: auditOp ? 'default' : 'manual', label: auditOp ? 'Default' : 'Manual' },
      });
    }
    if (!byKey.has('feed') && healthOp.feed && Number.isFinite(Number(healthOp.feed.prog_value))) {
      byKey.set('feed', {
        key: 'feed',
        label: 'Feed',
        value: `${fmtParamValue(healthOp.feed.prog_value, healthOp.feed.prog_unit)} ${healthOp.feed.prog_unit || ''}`.trim(),
        effectiveValue: null,
        origin: { code: auditOp ? 'default' : 'manual', label: auditOp ? 'Default' : 'Manual' },
      });
    }
    if (
      !byKey.has('step_down') &&
      !byKey.has('doc') &&
      !byKey.has('depth_of_cut') &&
      healthOp.doc &&
      Number.isFinite(Number(healthOp.doc.prog_value))
    ) {
      const docKey = healthOp.editable_fields?.doc_key || (healthOp.is_milling === false ? 'doc' : 'step_down');
      byKey.set(docKey, {
        key: docKey,
        label: RECIPE_PARAM_LABELS[docKey] || 'Step-down',
        value: `${fmtParamValue(healthOp.doc.prog_value, healthOp.doc.prog_unit)} ${healthOp.doc.prog_unit || 'mm'}`.trim(),
        effectiveValue: null,
        origin: { code: auditOp ? 'default' : 'manual', label: auditOp ? 'Default' : 'Manual' },
      });
    }
  }

  const params = RECIPE_PARAM_ORDER.map((k) => byKey.get(k)).filter(Boolean);
  const strategy = inferFallbackStrategyName(healthOp, auditOp, finishing);

  return {
    strategy,
    rctActive: strategy.includes('RCT'),
    rctFactor: null,
    zLevels: null,
    isFinishing: finishing,
    params,
    isFallback: true,
  };
}

/**
 * Render a calm, compact Resolved Recipe row/block shared by Load & Health op cards
 * and Editor operation-line hover cards.
 */
export function renderResolvedRecipeHtml(
  recipe,
  { compact = false, inlineActionHtml = '', className = '' } = {}
) {
  if (!recipe || (!recipe.strategy && (!recipe.params || recipe.params.length === 0))) {
    return '';
  }

  const rctTitle =
    recipe.rctActive && recipe.rctFactor
      ? `Radial Chip Thinning active (×${recipe.rctFactor.toFixed(2)} feed compensation)`
      : recipe.rctActive
        ? 'Radial Chip Thinning active'
        : '';

  const zLevelsHtml =
    Number.isInteger(recipe.zLevels) && recipe.zLevels > 0
      ? `<span class="ph-recipe-zlevels">${recipe.zLevels} ${recipe.zLevels === 1 ? 'Z-level' : 'Z-levels'}</span>`
      : '';

  const chipsHtml = (recipe.params || [])
    .map((p) => {
      const displayVal = formatEffectiveParamValue(p.value, p.effectiveValue);
      const originCode = p.origin?.code || 'auto';
      const originLabel = p.origin?.label || 'Auto';
      const chipTitle = p.effectiveValue
        ? `${p.label}: ${p.value} programmed → ${p.effectiveValue} effective (${originLabel})`
        : `${p.label}: ${p.value} (${originLabel})`;
      return `
        <span class="ph-recipe-chip${p.effectiveValue ? ' is-rct-boosted' : ''}" title="${escapeHtml(chipTitle)}">
          <span class="ph-recipe-chip-lbl">${escapeHtml(p.label)}</span>
          <span class="ph-recipe-chip-val">${escapeHtml(displayVal)}</span>
          <span class="ph-recipe-origin is-${escapeHtml(originCode)}">${escapeHtml(originLabel)}</span>
        </span>
      `;
    })
    .join('');

  return `
    <div class="ph-recipe-row${compact ? ' is-compact' : ''}${className ? ` ${className}` : ''}">
      <div class="ph-recipe-main">
        <span class="ph-recipe-strategy${recipe.rctActive ? ' is-rct' : ''}"${rctTitle ? ` title="${escapeHtml(rctTitle)}"` : ''}>${escapeHtml(recipe.strategy)}</span>
        ${zLevelsHtml}
        ${chipsHtml ? `<div class="ph-recipe-chips">${chipsHtml}</div>` : ''}
      </div>
      ${inlineActionHtml ? `<div class="ph-recipe-act">${inlineActionHtml}</div>` : ''}
    </div>
  `;
}

function extractHealthCountsFromCompile(compJson) {
  const ph = compJson?.process_health;
  if (ph) {
    return {
      opt: Number(ph.optimal_count) || 0,
      warn: Number(ph.caution_count) || 0,
      risk: Number(ph.risk_count) || 0,
    };
  }
  return { opt: 0, warn: 0, risk: 0 };
}

function extractCycleSecondsFromCompile(compJson) {
  const phCycle = compJson?.process_health?.total_cycle_s;
  if (typeof phCycle === 'number' && Number.isFinite(phCycle) && phCycle >= 0) return phCycle;
  const est = compJson?.estimated_cycle_seconds;
  if (typeof est === 'number' && Number.isFinite(est) && est >= 0) return est;
  return null;
}

function countCompileErrors(compJson) {
  const diags = compJson?.validation?.diagnostics;
  if (!Array.isArray(diags)) return compJson && compJson.ok === false ? 1 : 0;
  return diags.filter((d) => d?.severity === 'error').length;
}

function makeOpIdentityKey(op) {
  return `${op?.setup_index || 1}:${op?.step_index || 1}:${op?.op_index || 1}:${op?.op_kind || ''}`;
}

/**
 * Compute structured Live Impact Preview comparing before vs after in-memory compile results
 * for Program-level "Auto All…".
 */
export function computeAutoAllImpactSummary(beforeCompile, afterCompile, stripResult) {
  const removedCount = Number(stripResult?.removedCount) || 0;
  const opCount = Number(stripResult?.opCount) || 0;
  const skippedFinishingOpCount = Number(stripResult?.skippedFinishingOpCount) || 0;
  const skippedFinishingParamCount = Number(stripResult?.skippedFinishingParamCount) || 0;

  const cycleBeforeS = extractCycleSecondsFromCompile(beforeCompile);
  const cycleAfterS = extractCycleSecondsFromCompile(afterCompile);
  let cycleDeltaS = null;
  let cycleDeltaPct = null;
  if (cycleBeforeS !== null && cycleAfterS !== null) {
    cycleDeltaS = cycleAfterS - cycleBeforeS;
    cycleDeltaPct = cycleBeforeS > 1e-6 ? ((cycleAfterS - cycleBeforeS) / cycleBeforeS) * 100 : 0;
  }

  const healthBefore = extractHealthCountsFromCompile(beforeCompile);
  const healthAfter = extractHealthCountsFromCompile(afterCompile);
  const optDelta = healthAfter.opt - healthBefore.opt;
  const warnDelta = healthAfter.warn - healthBefore.warn;
  const riskDelta = healthAfter.risk - healthBefore.risk;
  const beforeErrCount = countCompileErrors(beforeCompile);
  const afterErrCount = countCompileErrors(afterCompile);
  const newErrorCount = Math.max(0, afterErrCount - beforeErrCount);
  const hasHealthRegression = warnDelta > 0 || riskDelta > 0 || newErrorCount > 0;

  // Compute strategy upgrades across matched operations
  const beforeAuditOps = getAuditOps(beforeCompile?.auto_defaults_audit);
  const afterAuditOps = getAuditOps(afterCompile?.auto_defaults_audit);
  const beforeHealthOps = Array.isArray(beforeCompile?.process_health?.ops)
    ? beforeCompile.process_health.ops
    : [];
  const afterHealthOps = Array.isArray(afterCompile?.process_health?.ops)
    ? afterCompile.process_health.ops
    : [];

  const beforeHealthByKey = new Map(beforeHealthOps.map((o) => [makeOpIdentityKey(o), o]));
  const afterHealthByKey = new Map(afterHealthOps.map((o) => [makeOpIdentityKey(o), o]));
  const beforeAuditByKey = new Map(beforeAuditOps.map((o) => [makeOpIdentityKey(o), o]));

  const upgradeCounts = new Map();
  for (const afterOp of afterAuditOps) {
    const key = makeOpIdentityKey(afterOp);
    const beforeOp = beforeAuditByKey.get(key) || null;
    if (!beforeOp) continue;
    const beforeRecipe = resolveOperationRecipe(beforeHealthByKey.get(key) || null, beforeOp);
    const afterRecipe = resolveOperationRecipe(afterHealthByKey.get(key) || null, afterOp);
    if (
      beforeRecipe.strategy &&
      afterRecipe.strategy &&
      beforeRecipe.strategy !== afterRecipe.strategy
    ) {
      const dest = afterRecipe.strategy;
      upgradeCounts.set(dest, (upgradeCounts.get(dest) || 0) + 1);
    }
  }

  const strategyUpgrades = Array.from(upgradeCounts.entries())
    .sort((a, b) => b[1] - a[1] || a[0].localeCompare(b[0]))
    .map(([to, count]) => ({
      to,
      count,
      label: `${count} ${count === 1 ? 'op' : 'ops'} → ${to}`,
    }));

  return {
    removedCount,
    opCount,
    skippedFinishingOpCount,
    skippedFinishingParamCount,
    cycleBeforeS,
    cycleAfterS,
    cycleDeltaS,
    cycleDeltaPct,
    healthBefore,
    healthAfter,
    optDelta,
    warnDelta,
    riskDelta,
    beforeErrCount,
    afterErrCount,
    newErrorCount,
    hasHealthRegression,
    strategyUpgrades,
  };
}

/* ===== INTERACTIVE HEALTH CARD: SOURCE REWRITER, OP-AWARE PARAMS & WHAT-IF COMPARISON ===== */

const POCKET_STRATEGY_OPTIONS = [
  { value: 'auto', label: 'Auto' },
  { value: 'hem', label: 'HEM' },
  { value: 'adaptive', label: 'Adaptive' },
  { value: 'trochoidal', label: 'Trochoidal' },
  { value: 'concentric', label: 'Concentric' },
];

const FACE_MILL_STRATEGY_OPTIONS = [
  { value: 'auto', label: 'Auto' },
  { value: 'conventional', label: 'Conventional' },
  { value: 'hem', label: 'HEM Side-Facing' },
];

export const PROFILE_STRATEGY_OPTIONS = [
  { value: 'auto', label: 'Auto' },
  { value: 'conventional', label: 'Conventional' },
  { value: 'hem', label: 'HEM Outside Peel' },
];

const MILL_ENTRY_OPTIONS = [
  { value: 'auto', label: 'Auto' },
  { value: 'helix', label: 'Helix' },
  { value: 'ramp', label: 'Ramp' },
  { value: 'plunge', label: 'Plunge' },
];

function formatEditValueFromSpec(key, val) {
  if (val === null || val === undefined) return null;
  if (typeof val === 'object') {
    if (val.mode === 'auto' || val.omit === true) return null;
    if (typeof val.raw === 'string' && val.raw.trim()) return val.raw.trim();
    if (typeof val.value === 'string') {
      const s = val.value.trim();
      if (!s || s.toLowerCase() === 'auto') return null;
      if (val.unit && /^[+-]?[0-9]+(?:\.[0-9]+)?$/.test(s)) {
        return formatEditValueFromSpec(key, { value: Number(s), unit: val.unit });
      }
      return s;
    }
    if (typeof val.value === 'number' && Number.isFinite(val.value)) {
      const unit = val.unit || (key === 'step_over' ? '%' : 'mm');
      if (unit === '%') return `${Number(val.value.toFixed(1))}%`;
      if (unit === 'mm') return `${fmtParamValue(val.value, 'mm')}mm`;
      return `${fmtParamValue(val.value, unit)} ${unit}`;
    }
    return null;
  }
  if (typeof val === 'string') {
    const s = val.trim();
    if (!s || s.toLowerCase() === 'auto') return null;
    return s;
  }
  if (typeof val === 'number' && Number.isFinite(val)) {
    if (key === 'step_over') return `${Number(val.toFixed(1))}%`;
    return `${fmtParamValue(val, 'mm')}mm`;
  }
  return null;
}

/**
 * Pure, brace- and comment-safe single-operation source rewriter for the upgraded
 * interactive Health Card sandbox.
 *
 * `editsMap` maps cutting-parameter keys (strictly validated against `AUTO_STRIPPABLE_CUTTING_KEYS`)
 * to either:
 * - `null` / `'auto'` / `{ mode: 'auto' }` -> omits the inline parameter so ClearNC Auto applies
 * - formatted string (e.g. `'15%'`, `'7.4mm'`, `'adaptive'`, `'helix'`) or `{ value, unit }` ->
 *   updates the existing inline parameter in-place OR inserts a new inline parameter inside the
 *   operation's `{ ... }` block (NEVER modifying shared `defaults { ... }` blocks, geometry,
 *   tool, datums, depth extents, allowances, or `comp_mode`).
 */
export function applyOperationParamEditsInSource(source, opLine, editsMap, { opKind = null } = {}) {
  const empty = { source: source ?? '', changed: false, appliedKeys: [], omittedKeys: [] };
  if (!source || !Number.isInteger(opLine) || opLine < 1 || !editsMap) return empty;

  const entries =
    editsMap instanceof Map ? Array.from(editsMap.entries()) : Object.entries(editsMap);
  if (entries.length === 0) return empty;

  // Validate block exists and is NOT a `defaults {}` or structural block
  const initialBlock = findOpBlockForLine(source, opLine, { opKind, allowDefaults: false });
  if (!initialBlock) return empty;

  let out = source;
  const appliedKeys = [];
  const omittedKeys = [];

  for (const [key, rawEdit] of entries) {
    if (!key || !AUTO_STRIPPABLE_CUTTING_KEYS.has(key)) continue;

    const formatted = formatEditValueFromSpec(key, rawEdit);
    if (formatted === null) {
      const rem = removeParamFromOpLine(out, opLine, key, { opKind, allowDefaults: false });
      if (rem.changed) {
        out = rem.source;
        omittedKeys.push(key);
      }
      continue;
    }

    const block = findOpBlockForLine(out, opLine, { opKind, allowDefaults: false });
    if (!block) break;
    const params = scanTopLevelBlockParams(out, block.openIdx, block.closeIdx);
    const existing = params.find((p) => p.key === key);

    if (existing) {
      const currentVal = out.slice(existing.valStart, existing.valEnd).trim();
      if (currentVal !== formatted) {
        out = out.slice(0, existing.valStart) + formatted + out.slice(existing.valEnd);
        appliedKeys.push(key);
      }
      continue;
    }

    // Insert new inline parameter inside `{ ... }` cleanly (single-line or multi-line)
    const blockInner = out.slice(block.openIdx + 1, block.closeIdx);
    const isMultiLine = blockInner.includes('\n');

    if (isMultiLine) {
      const nl = blockInner.includes('\r\n') ? '\r\n' : '\n';
      const closeLineStart = out.lastIndexOf('\n', block.closeIdx - 1) + 1;
      const beforeCloseOnLine = out.slice(closeLineStart, block.closeIdx);

      // Determine param indentation from existing params (fallback: op indent + 2 spaces)
      const opLineStart = out.lastIndexOf('\n', block.openIdx) + 1;
      const opIndent = (out.slice(opLineStart, block.openIdx).match(/^[ \t]*/) || [''])[0];
      let paramIndent = `${opIndent}  `;
      if (params.length > 0) {
        const lastP = params[params.length - 1];
        const pLineStart = out.lastIndexOf('\n', lastP.keyStart - 1) + 1;
        const pPrefix = out.slice(pLineStart, lastP.keyStart);
        if (/^[ \t]*$/.test(pPrefix)) {
          paramIndent = pPrefix;
        }
      }

      if (/^[ \t]*$/.test(beforeCloseOnLine)) {
        const insertion = `${paramIndent}${key}: ${formatted}${nl}`;
        out = out.slice(0, closeLineStart) + insertion + out.slice(closeLineStart);
        appliedKeys.push(key);
      } else if (params.length > 0) {
        const lastP = params[params.length - 1];
        out = out.slice(0, lastP.valEnd) + `, ${key}: ${formatted}` + out.slice(lastP.valEnd);
        appliedKeys.push(key);
      } else {
        out = out.slice(0, block.closeIdx) + `${key}: ${formatted}` + out.slice(block.closeIdx);
        appliedKeys.push(key);
      }
    } else if (params.length > 0) {
      const lastP = params[params.length - 1];
      let afterWs = lastP.valEnd;
      while (afterWs < block.closeIdx && (out[afterWs] === ' ' || out[afterWs] === '\t')) {
        afterWs++;
      }
      if (afterWs < block.closeIdx && out[afterWs] === ',') {
        const insPos = afterWs + 1;
        out = out.slice(0, insPos) + ` ${key}: ${formatted}` + out.slice(insPos);
      } else {
        out = out.slice(0, lastP.valEnd) + `, ${key}: ${formatted}` + out.slice(lastP.valEnd);
      }
      appliedKeys.push(key);
    } else {
      out = out.slice(0, block.openIdx + 1) + ` ${key}: ${formatted} ` + out.slice(block.closeIdx);
      appliedKeys.push(key);
    }
  }

  return {
    source: out,
    changed: out !== source,
    appliedKeys,
    omittedKeys,
  };
}

function parseNumericAndUnit(valStr, fallbackUnit = 'mm') {
  if (valStr === null || valStr === undefined) return { value: null, unit: fallbackUnit };
  const s = String(valStr).trim();
  const m = s.match(/^(-?[0-9]+(?:\.[0-9]+)?)\s*(%|mm\/min|mm\/tooth|mm\/rev|m\/min|rpm|mm)?/i);
  if (!m) return { value: null, unit: fallbackUnit };
  const num = Number(m[1]);
  if (!Number.isFinite(num)) return { value: null, unit: fallbackUnit };
  return { value: num, unit: m[2] ? m[2].toLowerCase() : fallbackUnit };
}

function normalizeEntryEnumValue(raw) {
  const s = String(raw || '').trim().toLowerCase();
  if (!s) return 'auto';
  if (s.startsWith('helix')) return 'helix';
  if (s.startsWith('ramp')) return 'ramp';
  if (s.startsWith('plunge')) return 'plunge';
  return 'auto';
}

export function normalizeStrategyEnumValue(raw, opKind = '') {
  const s = String(raw || '').trim().toLowerCase();
  const kind = String(opKind || '').trim().toLowerCase();
  if (!s || s === 'auto') return 'auto';
  if (kind === 'face_mill') {
    if (s.includes('hem') || s.includes('side')) return 'hem';
    if (s.includes('conventional') || s.includes('shallow') || s.includes('zigzag') || s.includes('standard')) {
      return 'conventional';
    }
    return 'auto';
  }
  if (kind === 'profile_outside' || kind === 'profile_inside') {
    if (s.includes('hem') || s.includes('peel')) return 'hem';
    if (s.includes('conventional') || s.includes('contour') || s.includes('standard') || s.includes('profile')) {
      return 'conventional';
    }
    return 'auto';
  }
  if (s.includes('hem')) return 'hem';
  if (s.includes('adaptive')) return 'adaptive';
  if (s.includes('trochoidal')) return 'trochoidal';
  if (s.includes('concentric') || s.includes('conventional')) return 'concentric';
  return 'auto';
}

/**
 * Return the operation-aware list of editable cutting-parameter descriptors for an expanded
 * Load & Health operation card.
 */
export function getOperationTunerParamSpecs(healthOp, auditOp = null, source = null) {
  if (!healthOp) return [];
  const kind = String(healthOp.op_kind || auditOp?.op_kind || '').toLowerCase();
  const isMilling = healthOp.is_milling !== false;

  // Inspect actual inline params written on this operation's `{ ... }` block when source is available
  const inlineParamRaw = new Map();
  if (typeof source === 'string' && source.length > 0 && Number.isInteger(healthOp.source_line) && healthOp.source_line > 0) {
    const block = findOpBlockForLine(source, healthOp.source_line, { opKind: kind || null, allowDefaults: false });
    if (block) {
      for (const p of scanTopLevelBlockParams(source, block.openIdx, block.closeIdx)) {
        if (!inlineParamRaw.has(p.key)) {
          inlineParamRaw.set(p.key, source.slice(p.valStart, p.valEnd).trim());
        }
      }
    }
  }

  const diffByKey = new Map();
  for (const d of auditOp?.explicit_diffs || []) {
    if (d?.key && !diffByKey.has(d.key)) diffByKey.set(d.key, d);
  }
  const autoByKey = new Map();
  for (const a of auditOp?.auto_applied || []) {
    if (a?.key && !autoByKey.has(a.key)) autoByKey.set(a.key, a);
  }
  const recipeParamByKey = new Map();
  for (const rp of auditOp?.resolved_recipe?.params || []) {
    if (rp?.key && !recipeParamByKey.has(rp.key)) recipeParamByKey.set(rp.key, rp);
  }

  const detectOrigin = (key) => {
    const inlinePresent = inlineParamRaw.has(key);
    const diff = diffByKey.get(key);
    const rp = recipeParamByKey.get(key);
    if (inlinePresent) return { mode: 'manual', origin: { code: 'manual', label: 'Manual' }, inlinePresent: true };
    if (diff) {
      const isInline = diff.inline_removable !== false && (diff.inline_removable === true || diff.source_origin === 'op');
      const norm = normalizeRecipeOrigin(isInline ? 'manual' : diff.source_origin);
      return { mode: norm.code === 'manual' ? 'manual' : 'default', origin: norm, inlinePresent: isInline };
    }
    if (rp) {
      const norm = normalizeRecipeOrigin(rp.origin);
      const isInline = rp.inline_removable === true || (norm.code === 'manual' && !source);
      return { mode: norm.code, origin: norm, inlinePresent: isInline };
    }
    if (autoByKey.has(key)) return { mode: 'auto', origin: { code: 'auto', label: 'Auto' }, inlinePresent: false };
    return { mode: 'auto', origin: { code: 'auto', label: 'Auto' }, inlinePresent: false };
  };

  // Decide operation-aware parameter keys
  const docKey = healthOp.editable_fields?.doc_key || (isMilling ? 'step_down' : 'doc');
  let keys;
  if (kind === 'pocket') {
    keys = ['strategy', 'step_over', 'step_down', 'speed', 'feed', 'entry'];
  } else if (kind === 'rest_pocket') {
    keys = ['step_over', 'step_down', 'speed', 'feed'];
  } else if (kind === 'level_rough') {
    keys = ['step_over', 'step_down', 'speed', 'feed', 'entry'];
  } else if (kind === 'face_mill') {
    keys = ['strategy', 'step_over', 'step_down', 'speed', 'feed'];
  } else if (kind === 'profile_outside') {
    keys = ['strategy', 'step_over', 'step_down', 'speed', 'feed', 'entry'];
  } else if (kind === 'profile_inside' || kind === 'contour') {
    keys =
      inlineParamRaw.has('step_over') || recipeParamByKey.has('step_over')
        ? ['step_over', 'step_down', 'speed', 'feed', 'entry']
        : ['step_down', 'speed', 'feed', 'entry'];
  } else if (kind === 'slot') {
    keys = ['step_down', 'speed', 'feed', 'entry'];
  } else if (kind === 'chamfer' || kind === 'edge_break' || kind === 'countersink') {
    keys = healthOp.doc ? ['step_down', 'speed', 'feed'] : ['speed', 'feed'];
  } else if (kind === 'drill' || kind === 'peck_drill') {
    keys = ['speed', 'feed', 'peck'];
  } else if (kind === 'bore' || kind === 'finish_bore') {
    keys =
      healthOp.doc ||
      inlineParamRaw.has('step_down') ||
      recipeParamByKey.has('step_down') ||
      diffByKey.has('step_down') ||
      autoByKey.has('step_down')
        ? ['step_down', 'speed', 'feed']
        : ['speed', 'feed'];
  } else if (kind === 'spot_drill' || kind === 'ream' || kind === 'tap' || kind === 'rigid_tap') {
    keys = ['speed', 'feed'];
  } else if (!isMilling) {
    keys = [];
    if (healthOp.doc || kind === 'turn_rough' || kind === 'face' || kind === 'back_face') {
      keys.push(docKey);
    }
    keys.push('speed', 'feed');
    if (kind === 'groove' || inlineParamRaw.has('peck')) keys.push('peck');
  } else {
    keys = healthOp.doc ? [docKey, 'speed', 'feed'] : ['speed', 'feed'];
  }

  const specs = [];
  for (const key of keys) {
    const { mode, origin, inlinePresent } = detectOrigin(key);
    const rawInline = inlineParamRaw.get(key) ?? diffByKey.get(key)?.user_value ?? null;
    const autoHint = diffByKey.get(key)?.auto_value ?? autoByKey.get(key)?.value ?? null;
    const rp = recipeParamByKey.get(key) || null;

    if (key === 'strategy') {
      const strategyOptions =
        kind === 'face_mill'
          ? FACE_MILL_STRATEGY_OPTIONS
          : (kind === 'profile_outside' || kind === 'profile_inside')
            ? PROFILE_STRATEGY_OPTIONS
            : POCKET_STRATEGY_OPTIONS;
      const currentEnum = inlinePresent ? normalizeStrategyEnumValue(rawInline, kind) : 'auto';
      specs.push({
        key,
        label: 'Strategy',
        controlType: 'enum',
        options: strategyOptions,
        unit: '',
        mode: currentEnum === 'auto' && !inlinePresent ? 'auto' : mode,
        origin: currentEnum === 'auto' && !inlinePresent ? { code: 'auto', label: 'Auto' } : origin,
        inlinePresent,
        rawInlineValue: rawInline,
        value: currentEnum,
        resolvedHint: auditOp?.resolved_recipe?.strategy || autoHint || 'Auto',
        gauge: null,
        locked: false,
      });
      continue;
    }

    if (key === 'entry') {
      const currentEnum = inlinePresent ? normalizeEntryEnumValue(rawInline) : 'auto';
      specs.push({
        key,
        label: 'Entry',
        controlType: 'enum',
        options: MILL_ENTRY_OPTIONS,
        unit: '',
        mode: currentEnum === 'auto' && !inlinePresent ? 'auto' : mode,
        origin: currentEnum === 'auto' && !inlinePresent ? { code: 'auto', label: 'Auto' } : origin,
        inlinePresent,
        rawInlineValue: rawInline,
        value: currentEnum,
        resolvedHint: rp?.value || autoHint || 'Auto',
        gauge: null,
        locked: false,
      });
      continue;
    }

    if (key === 'step_over') {
      const parsed = parseNumericAndUnit(rawInline || rp?.value || autoHint, '%');
      const unit = parsed.unit === 'mm' ? 'mm' : '%';
      const defaultNum = unit === '%' ? (kind === 'face_mill' ? 65 : 25) : 2.0;
      const val = parsed.value !== null && parsed.value > 0 ? parsed.value : defaultNum;
      specs.push({
        key,
        label: 'Step-over',
        controlType: 'number',
        unit,
        altUnits: ['%', 'mm'],
        mode,
        origin,
        inlinePresent,
        rawInlineValue: rawInline,
        value: val,
        resolvedHint: rp?.value || autoHint || `${val}${unit}`,
        gauge: null,
        locked: false,
        step: unit === '%' ? 5 : 0.25,
        min: unit === '%' ? 5 : 0.1,
        max: unit === '%' ? 95 : 100,
      });
      continue;
    }

    if (key === 'peck') {
      const parsed = parseNumericAndUnit(rawInline || rp?.value || autoHint, 'mm');
      const val = parsed.value !== null && parsed.value > 0 ? parsed.value : 3.0;
      specs.push({
        key,
        label: 'Peck',
        controlType: 'number',
        unit: 'mm',
        mode,
        origin,
        inlinePresent,
        rawInlineValue: rawInline,
        value: val,
        resolvedHint: rp?.value || autoHint || `${val}mm`,
        gauge: null,
        locked: false,
        step: 0.5,
        min: 0.2,
        max: 50,
      });
      continue;
    }

    if (key === 'speed' && healthOp.speed) {
      const g = healthOp.speed;
      const unit = g.prog_unit || 'rpm';
      specs.push({
        key: healthOp.editable_fields?.speed_key || 'speed',
        gaugeField: 'speed',
        label: g.label || 'Speed',
        controlType: 'number',
        unit,
        mode,
        origin,
        inlinePresent,
        rawInlineValue: rawInline,
        value: Number(g.prog_value) || 0,
        resolvedHint: rp?.value || autoHint || `${fmtParamValue(g.prog_value, unit)} ${unit}`,
        gauge: g,
        locked: false,
        step: stepSizeForUnit(unit, g.opt_max),
        min: Math.min(g.scale_min, g.opt_min * 0.4, (Number(g.prog_value) || 1) * 0.85),
        max: Math.max(g.scale_max, g.opt_max * 1.65, (Number(g.prog_value) || 1) * 1.15),
      });
      continue;
    }

    if (key === 'feed' && healthOp.feed) {
      const g = healthOp.feed;
      const unit = g.prog_unit || 'mm/min';
      const locked = !healthOp.editable_fields?.feed_key && (kind === 'tap' || kind === 'rigid_tap' || kind === 'thread');
      specs.push({
        key: healthOp.editable_fields?.feed_key || 'feed',
        gaugeField: 'feed',
        label: g.label || 'Feed',
        controlType: 'number',
        unit,
        mode,
        origin,
        inlinePresent,
        rawInlineValue: rawInline,
        value: Number(g.prog_value) || 0,
        resolvedHint: rp?.effective_value ? formatEffectiveParamValue(rp.value, rp.effective_value) : (rp?.value || autoHint || `${fmtParamValue(g.prog_value, unit)} ${unit}`),
        gauge: g,
        locked,
        step: stepSizeForUnit(unit, g.opt_max),
        min: Math.min(g.scale_min, g.opt_min * 0.4, (Number(g.prog_value) || 1) * 0.85),
        max: Math.max(g.scale_max, g.opt_max * 1.65, (Number(g.prog_value) || 1) * 1.15),
      });
      continue;
    }

    if (key === 'step_down' || key === 'doc' || key === 'depth_of_cut') {
      const g = healthOp.doc || null;
      const parsed = parseNumericAndUnit(rawInline || rp?.value || autoHint, g?.prog_unit || 'mm');
      const unit = g?.prog_unit || parsed.unit || 'mm';
      const val = g && Number.isFinite(Number(g.prog_value)) ? Number(g.prog_value) : (parsed.value || 2.0);
      specs.push({
        key,
        gaugeField: g ? 'doc' : null,
        label: g ? (g.label === 'Axial Stepdown' ? 'Step-down' : g.label) : (isMilling ? 'Step-down' : 'DOC'),
        controlType: 'number',
        unit,
        mode,
        origin,
        inlinePresent,
        rawInlineValue: rawInline,
        value: val,
        resolvedHint: rp?.value || autoHint || `${fmtParamValue(val, unit)}${unit}`,
        gauge: g,
        locked: false,
        step: g ? stepSizeForUnit(unit, g.opt_max) : 0.25,
        min: g ? Math.min(g.scale_min, g.opt_min * 0.4, val * 0.85) : 0.1,
        max: g ? Math.max(g.scale_max, g.opt_max * 1.65, val * 1.15) : 50,
      });
    }
  }

  return specs;
}

function findMatchingOpInList(ops, targetOp) {
  if (!Array.isArray(ops) || !targetOp) return null;
  const targetContour = getHealthOpContourName(targetOp);
  if (targetContour && Number.isInteger(targetOp.source_line) && targetOp.source_line > 0) {
    const exactContour = ops.find(
      (o) =>
        o.source_line === targetOp.source_line &&
        (!o.op_kind || !targetOp.op_kind || o.op_kind === targetOp.op_kind) &&
        getHealthOpContourName(o) === targetContour
    );
    if (exactContour) return exactContour;
  }
  const exact = ops.find(
    (o) =>
      (o.setup_index || 1) === (targetOp.setup_index || 1) &&
      (o.step_index || 1) === (targetOp.step_index || 1) &&
      (o.op_index || 1) === (targetOp.op_index || 1) &&
      (!o.op_kind || !targetOp.op_kind || o.op_kind === targetOp.op_kind)
  );
  if (exact) return exact;
  if (Number.isInteger(targetOp.source_line) && targetOp.source_line > 0) {
    const byLine = ops.find(
      (o) => o.source_line === targetOp.source_line && (!o.op_kind || !targetOp.op_kind || o.op_kind === targetOp.op_kind)
    );
    if (byLine) return byLine;
  }
  return null;
}

/**
 * Compute structured Before -> After What-If comparison for a single operation card
 * (used by both the instant "vs. All Auto" benchmark and live parameter sandbox previews).
 */
export function computeOpWhatIfComparison(beforeCompile, afterCompile, targetOp) {
  const beforeHealthOps = Array.isArray(beforeCompile?.process_health?.ops)
    ? beforeCompile.process_health.ops
    : [];
  const afterHealthOps = Array.isArray(afterCompile?.process_health?.ops)
    ? afterCompile.process_health.ops
    : [];
  const beforeAuditOps = getAuditOps(beforeCompile?.auto_defaults_audit);
  const afterAuditOps = getAuditOps(afterCompile?.auto_defaults_audit);

  const bHealth = findMatchingOpInList(beforeHealthOps, targetOp) || targetOp || null;
  const aHealth = findMatchingOpInList(afterHealthOps, targetOp) || null;
  const bAudit = findMatchingOpInList(beforeAuditOps, targetOp) || null;
  const aAudit = findMatchingOpInList(afterAuditOps, targetOp) || null;

  const beforeRecipe = resolveOperationRecipe(bHealth, bAudit);
  const afterRecipe = resolveOperationRecipe(aHealth || bHealth, aAudit);

  const opCycleBeforeS = typeof bHealth?.est_cycle_s === 'number' ? bHealth.est_cycle_s : null;
  const opCycleAfterS = typeof aHealth?.est_cycle_s === 'number' ? aHealth.est_cycle_s : null;
  let opCycleDeltaS = null;
  let opCycleDeltaPct = null;
  if (opCycleBeforeS !== null && opCycleAfterS !== null) {
    opCycleDeltaS = opCycleAfterS - opCycleBeforeS;
    opCycleDeltaPct = opCycleBeforeS > 1e-6 ? ((opCycleAfterS - opCycleBeforeS) / opCycleBeforeS) * 100 : 0;
  }

  const totalCycleBeforeS = extractCycleSecondsFromCompile(beforeCompile);
  const totalCycleAfterS = extractCycleSecondsFromCompile(afterCompile);
  let totalCycleDeltaS = null;
  let totalCycleDeltaPct = null;
  if (totalCycleBeforeS !== null && totalCycleAfterS !== null) {
    totalCycleDeltaS = totalCycleAfterS - totalCycleBeforeS;
    totalCycleDeltaPct =
      totalCycleBeforeS > 1e-6 ? ((totalCycleAfterS - totalCycleBeforeS) / totalCycleBeforeS) * 100 : 0;
  }

  const statusBefore = normalizeHealthStatus(bHealth?.overall_status || 'optimal');
  const statusAfter = normalizeHealthStatus(aHealth?.overall_status || statusBefore);
  const beforeErrCount = countCompileErrors(beforeCompile);
  const afterErrCount = countCompileErrors(afterCompile);
  const newErrorCount = Math.max(0, afterErrCount - beforeErrCount);

  const statusWorsened = statusRank(statusAfter) > statusRank(statusBefore) || newErrorCount > 0;
  const statusImproved = !statusWorsened && statusRank(statusAfter) < statusRank(statusBefore);

  const loadBeforePct = typeof bHealth?.spindle_load_pct === 'number' ? bHealth.spindle_load_pct : null;
  const loadAfterPct = typeof aHealth?.spindle_load_pct === 'number' ? aHealth.spindle_load_pct : null;
  const deflBeforeUm = typeof bHealth?.deflection_um === 'number' ? bHealth.deflection_um : null;
  const deflAfterUm = typeof aHealth?.deflection_um === 'number' ? aHealth.deflection_um : null;
  const mrrBefore = typeof bHealth?.mrr_cm3_min === 'number' ? bHealth.mrr_cm3_min : null;
  const mrrAfter = typeof aHealth?.mrr_cm3_min === 'number' ? aHealth.mrr_cm3_min : null;

  const sameCycle = opCycleDeltaPct === null || Math.abs(opCycleDeltaPct) < 0.5;
  const sameStrategy = beforeRecipe.strategy === afterRecipe.strategy;
  const sameZLevels = beforeRecipe.zLevels === afterRecipe.zLevels;
  const sameLoad = loadBeforePct === null || loadAfterPct === null || Math.abs(loadAfterPct - loadBeforePct) < 0.5;
  const sameDefl = deflBeforeUm === null || deflAfterUm === null || Math.abs(deflAfterUm - deflBeforeUm) < 0.3;
  const matchesCurrent = sameCycle && sameStrategy && sameZLevels && sameLoad && sameDefl && statusBefore === statusAfter && newErrorCount === 0;

  return {
    opCycleBeforeS,
    opCycleAfterS,
    opCycleDeltaS,
    opCycleDeltaPct,
    totalCycleBeforeS,
    totalCycleAfterS,
    totalCycleDeltaS,
    totalCycleDeltaPct,
    strategyBefore: beforeRecipe.strategy,
    strategyAfter: afterRecipe.strategy,
    zLevelsBefore: beforeRecipe.zLevels,
    zLevelsAfter: afterRecipe.zLevels,
    rctActiveAfter: afterRecipe.rctActive,
    loadBeforePct,
    loadAfterPct,
    deflBeforeUm,
    deflAfterUm,
    mrrBefore,
    mrrAfter,
    statusBefore,
    statusAfter,
    statusWorsened,
    statusImproved,
    newErrorCount,
    matchesCurrent,
    afterRecipe,
  };
}

const GHOST_KEY_ORDER = [
  'step_down',
  'depth_of_cut',
  'doc',
  'step_over',
  'peck',
  'speed',
  'feed',
  'leave_wall',
  'leave_floor',
  'entry',
  'lead_in',
  'comp_mode',
  'cut_direction',
  'coolant',
];

function formatGhostItem(item) {
  const k = String(item?.key || '').trim();
  const v = String(item?.value || '').trim();
  if (!k || !v) return '';

  if (k === 'step_down') return `ap ${v}`;
  if (k === 'depth_of_cut' || k === 'doc') return `doc ${v}`;
  if (k === 'step_over') return `ae ${v}`;
  if (k === 'speed') {
    const rpmMatch = v.match(/^([0-9]+(?:\.[0-9]+)?)\s*rpm$/i);
    if (rpmMatch) return `S${rpmMatch[1]}`;
    return `Vc ${v}`;
  }
  if (k === 'feed') {
    const fMatch = v.match(/^([0-9]+(?:\.[0-9]+)?)\s*mm\/min$/i);
    if (fMatch) return `F${fMatch[1]}`;
    return `F ${v}`;
  }
  if (k === 'leave_wall') return `wall ${v}`;
  if (k === 'leave_floor') return `floor ${v}`;
  if (k === 'peck') return `peck ${v}`;
  if (k === 'entry') return v;
  if (k === 'lead_in') return `lead ${v}`;
  if (k === 'comp_mode') return `comp ${v}`;
  if (k === 'coolant' || k === 'cut_direction') return v;
  return `${k} ${v}`;
}

/**
 * Format omitted `auto_applied` parameters into a calm, compact active-line ghost string,
 * e.g. `auto: ap 3.2mm · ae 25% · S3450 · F460`.
 */
export function formatAutoAppliedGhost(autoApplied, { maxItems = 6 } = {}) {
  if (!Array.isArray(autoApplied) || autoApplied.length === 0) return '';
  const ordered = [...autoApplied].sort((a, b) => {
    const ia = GHOST_KEY_ORDER.indexOf(a?.key);
    const ib = GHOST_KEY_ORDER.indexOf(b?.key);
    const ra = ia === -1 ? 999 : ia;
    const rb = ib === -1 ? 999 : ib;
    return ra - rb;
  });

  const parts = [];
  for (const item of ordered) {
    const txt = formatGhostItem(item);
    if (txt) parts.push(txt);
  }
  if (parts.length === 0) return '';

  if (parts.length > maxItems) {
    const shown = parts.slice(0, maxItems);
    const extra = parts.length - maxItems;
    return `auto: ${shown.join(' · ')} · +${extra}`;
  }
  return `auto: ${parts.join(' · ')}`;
}

function roundSignedPct(n) {
  if (typeof n !== 'number' || !Number.isFinite(n)) return null;
  const r = Math.round(Math.abs(n));
  return r === 0 ? 0 : (n < 0 ? -r : r);
}

/**
 * Format an `explicit_diffs` verdict & signed delta percentage into crisp UI copy.
 */
export function formatAutoDefaultDelta(diff) {
  if (!diff) return '';
  const v = diff.verdict;
  const pct = roundSignedPct(diff.delta_pct);
  const pctStr = pct === null ? '' : `${pct > 0 ? '+' : ''}${pct}%`;

  if (v === 'same') {
    if (diff.cleanable === false || diff.key === 'comp_mode') {
      return 'Matches Auto';
    }
    return 'Matches Auto · safe to omit';
  }
  if (v === 'conservative') return pctStr ? `${pctStr} · Conservative` : 'Conservative';
  if (v === 'aggressive') return pctStr ? `${pctStr} · Aggressive` : 'Aggressive';
  return 'Custom override';
}

function formatAutoDefaultDeltaCompact(diff) {
  if (!diff) return '—';
  const v = diff.verdict;
  const pct = roundSignedPct(diff.delta_pct);
  const pctStr = pct === null ? '' : `${pct > 0 ? '+' : ''}${pct}%`;

  if (v === 'same') return 'Matches Auto';
  if (v === 'conservative') return pctStr ? `${pctStr} · Conserv.` : 'Conservative';
  if (v === 'aggressive') return pctStr ? `${pctStr} · Aggress.` : 'Aggressive';
  return 'Custom';
}

/**
 * Build a fast per-line lookup index for ClearNCEditor:
 * - `opByLine`: Map<1-based line, OpDefaultsAudit> (for active-line ghost preview)
 * - `diffSpansByLine`: Map<1-based line, Array<{ startCol, endCol, keyStart, valEnd, op, diff }>>
 *   (powers hover diff tooltips and optional "Defaults" redundant-param dimming)
 * - `redundantCount`: count of removable op-level `"same"` spans matched in source
 */
export function buildAutoDefaultsEditorIndex(source, audit) {
  const opByLine = new Map();
  const allOpsByLine = new Map();
  const removableKeysByLine = new Map();
  const diffSpansByLine = new Map();
  let redundantCount = 0;

  const ops = getAuditOps(audit);
  if (!source || ops.length === 0) {
    return { opByLine, allOpsByLine, removableKeysByLine, diffSpansByLine, redundantCount };
  }

  const cleanableByLine = getCleanableKeysByLine(audit);
  const seenDiffSpanKey = new Set();

  // Precompute line start offsets once (O(N)) for fast offset -> (line, col) mapping
  const lineStarts = [0];
  for (let i = 0; i < source.length; i++) {
    if (source[i] === '\n') lineStarts.push(i + 1);
  }
  const offsetToLineCol = (off) => {
    let lo = 0;
    let hi = lineStarts.length - 1;
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (lineStarts[mid] <= off) lo = mid;
      else hi = mid - 1;
    }
    return { line: lo + 1, col: off - lineStarts[lo] };
  };

  for (const op of ops) {
    if (!op || !Number.isInteger(op.source_line) || op.source_line < 1) continue;
    if (!allOpsByLine.has(op.source_line)) {
      allOpsByLine.set(op.source_line, op);
    }
    if (Array.isArray(op.auto_applied) && op.auto_applied.length > 0 && !opByLine.has(op.source_line)) {
      opByLine.set(op.source_line, op);
    }

    const block = findOpBlockForLine(source, op.source_line, { opKind: op.op_kind || null });
    if (!block) continue;

    const params = scanTopLevelBlockParams(source, block.openIdx, block.closeIdx);
    const paramByKey = new Map();
    for (const p of params) {
      if (!paramByKey.has(p.key)) paramByKey.set(p.key, p);
    }

    const removableKeys = getRemovableCuttingKeysForOp(op, source);
    if (removableKeys.length > 0 && !removableKeysByLine.has(op.source_line)) {
      removableKeysByLine.set(op.source_line, removableKeys);
    }

    const diffs = Array.isArray(op.explicit_diffs) ? op.explicit_diffs : [];
    if (diffs.length === 0) continue;

    const lineCleanableKeys = cleanableByLine.get(op.source_line)?.keys || [];

    for (const diff of diffs) {
      if (!diff || !diff.key) continue;
      const span = paramByKey.get(diff.key);
      if (!span) continue;

      const startLoc = offsetToLineCol(span.keyStart);
      const spanUid = `${startLoc.line}:${span.keyStart}:${span.valEnd}`;
      if (seenDiffSpanKey.has(spanUid)) continue;
      seenDiffSpanKey.add(spanUid);

      const endLoc = offsetToLineCol(span.valEnd);
      // Span lies on startLoc.line (single-line value) or start line of multi-line value
      const endCol = endLoc.line === startLoc.line
        ? endLoc.col
        : ((lineStarts[startLoc.line] ?? source.length) - lineStarts[startLoc.line - 1]);

      const cleanable = lineCleanableKeys.includes(diff.key);
      const canOmit = canOmitExplicitDiff(diff, cleanable);

      if (!diffSpansByLine.has(startLoc.line)) {
        diffSpansByLine.set(startLoc.line, []);
      }
      diffSpansByLine.get(startLoc.line).push({
        startCol: startLoc.col,
        endCol,
        keyStart: span.keyStart,
        valEnd: span.valEnd,
        op,
        diff,
        cleanable,
        canOmit,
      });

      if (cleanable) {
        redundantCount++;
      }
    }
  }

  return { opByLine, allOpsByLine, removableKeysByLine, diffSpansByLine, redundantCount };
}

function countAllRemovableCuttingParams(audit, source = null) {
  let n = 0;
  for (const op of getAuditOps(audit)) {
    n += getRemovableCuttingKeysForOp(op, source).length;
  }
  return n;
}

export function shouldShowAutoDefaultsCard(audit, source = null) {
  if (!audit) return false;
  const ops = getAuditOps(audit);
  if (ops.length > 0) return true;
  const redundant = Number(audit.redundant_count) || 0;
  const conservative = Number(audit.conservative_count) || 0;
  const aggressive = Number(audit.aggressive_count) || 0;
  const custom = Number(audit.custom_count) || 0;
  const suggestions = Array.isArray(audit.step_suggestions) ? audit.step_suggestions.length : 0;
  const removableCutting = countAllRemovableCuttingParams(audit, source);
  return (
    redundant > 0 ||
    conservative > 0 ||
    aggressive > 0 ||
    custom > 0 ||
    suggestions > 0 ||
    removableCutting > 0
  );
}

function countRemovableSameOpParams(audit) {
  const byLine = getCleanableKeysByLine(audit);
  let n = 0;
  for (const entry of byLine.values()) {
    n += entry.keys.length;
  }
  return n;
}

/* ===== CLIENT-SIDE LIVE PHYSICS PREVIEW ===== */

function evalGaugeStatusClient(val, optMin, optMax, op, kind) {
  const loTol = optMin * 0.97;
  const hiTol = optMax * 1.03;
  if (kind === 'doc' && !op.is_milling && op.work_hardening && op.nose_rad_mm > 0.05 && val < op.nose_rad_mm * 0.85) {
    return 'low';
  }
  if (val >= loTol && val <= hiTol) return 'optimal';
  if (val < loTol) return 'low';
  if (val > optMax * 1.38) return 'risk';
  return 'high';
}

function deflectionThresholds(op) {
  if (op && (op.op_kind === 'face' || op.op_kind === 'back_face')) {
    return { warn: 40, risk: 80 };
  }
  return { warn: 25, risk: 50 };
}

function deflectionClassFor(op, deflUm) {
  const { warn, risk } = deflectionThresholds(op);
  if (deflUm > risk) return 'is-risk';
  if (deflUm > warn) return 'is-caution';
  return 'is-optimal';
}

function computeLivePreview(op, draft) {
  const curSpd = Math.max(op.speed.prog_value || 1, 1e-6);
  const curFeed = Math.max(op.feed.prog_value || 1, 1e-6);
  const curDoc = op.doc ? Math.max(op.doc.prog_value || 1, 1e-6) : 1;

  const newSpd = Math.max(Number(draft.speed) || curSpd, 1e-6);
  const newFeed = op.editable_fields?.feed_key ? Math.max(Number(draft.feed) || curFeed, 1e-6) : curFeed;
  const newDoc = op.doc ? Math.max(Number(draft.doc) || curDoc, 1e-6) : 1;

  const spdRatio = newSpd / curSpd;
  const feedRatio = newFeed / curFeed;
  const docRatio = op.doc ? newDoc / curDoc : 1;

  // Dynamic feed window for milling when feed is in mm/min and speed changes:
  // opt_min/opt_max in mm/min scale linearly with RPM!
  let dynFeedOptMin = op.feed.opt_min;
  let dynFeedOptMax = op.feed.opt_max;
  if (op.is_milling && op.feed.prog_unit === 'mm/min' && op.editable_fields?.feed_key) {
    dynFeedOptMin = op.feed.opt_min * spdRatio;
    dynFeedOptMax = op.feed.opt_max * spdRatio;
  }

  let predLoadPct = op.spindle_load_pct;
  let predDeflUm = op.deflection_um;
  let predMrr = op.mrr_cm3_min;
  let predCycleS = op.est_cycle_s;
  let predStressPct = typeof op.stress_utilization_pct === 'number' ? op.stress_utilization_pct : null;
  let predStressMpa = typeof op.von_mises_stress_mpa === 'number' ? op.von_mises_stress_mpa : null;
  let predPeakForceN = typeof op.peak_force_n === 'number' ? op.peak_force_n : null;

  if (op.is_milling) {
    // Milling: P ∝ ap * Vf; F ∝ P / Vc ∝ ap * (Vf / RPM) = ap * fz; Time ∝ (1/ap_passes) * (1/Vf)
    const fzRatio = feedRatio / spdRatio;
    predLoadPct = op.spindle_load_pct * docRatio * feedRatio;
    predDeflUm = op.deflection_um * docRatio * fzRatio;
    predMrr = op.mrr_cm3_min * docRatio * feedRatio;
    if (predStressPct !== null) predStressPct = predStressPct * docRatio * Math.pow(Math.max(fzRatio, 0), 0.78);
    if (predStressMpa !== null) predStressMpa = predStressMpa * docRatio * Math.pow(Math.max(fzRatio, 0), 0.78);
    if (predPeakForceN !== null) predPeakForceN = predPeakForceN * docRatio * Math.pow(Math.max(fzRatio, 0), 0.78);
    // Cut time scales inversely with Vf and (for stepped roughing) inversely with stepdown
    const cutShare = 0.78;
    const rapidShare = 1 - cutShare;
    const passScale = op.doc ? (1 / docRatio) : 1;
    predCycleS = op.est_cycle_s * (rapidShare + cutShare * passScale / feedRatio);
  } else {
    // Lathe: P ∝ doc * fpr * Vc; F ∝ doc * fpr; Time ∝ (1/doc_passes) * (1/(fpr*Vc))
    const fprRatio = op.feed.prog_unit === 'mm/min' ? (feedRatio / spdRatio) : feedRatio;
    predLoadPct = op.spindle_load_pct * docRatio * fprRatio * spdRatio;
    predDeflUm = op.deflection_um * docRatio * fprRatio;
    predMrr = op.mrr_cm3_min * docRatio * fprRatio * spdRatio;
    const cutShare = 0.75;
    const rapidShare = 1 - cutShare;
    const passScale = op.doc && op.editable_fields?.doc_key === 'doc' ? (1 / docRatio) : 1;
    const feedMinRatio = op.feed.prog_unit === 'mm/min' ? feedRatio : (fprRatio * spdRatio);
    predCycleS = op.est_cycle_s * (rapidShare + cutShare * passScale / Math.max(feedMinRatio, 0.05));
  }

  const spdStatus = evalGaugeStatusClient(newSpd, op.speed.opt_min, op.speed.opt_max, op, 'speed');
  const feedStatus = op.editable_fields?.feed_key
    ? evalGaugeStatusClient(newFeed, dynFeedOptMin, dynFeedOptMax, op, 'feed')
    : 'optimal';
  const docStatus = op.doc
    ? evalGaugeStatusClient(newDoc, op.doc.opt_min, op.doc.opt_max, op, 'doc')
    : 'optimal';

  const predVc = op.speed.actual_vc_m_min ? op.speed.actual_vc_m_min * spdRatio : null;
  const predRpm = op.speed.actual_rpm ? op.speed.actual_rpm * spdRatio : null;
  const predFz = op.feed.actual_fz_mm_tooth ? op.feed.actual_fz_mm_tooth * (feedRatio / spdRatio) : null;

  const { warn: deflWarn, risk: deflRisk } = deflectionThresholds(op);
  let overall = 'optimal';
  if (
    spdStatus === 'risk' ||
    feedStatus === 'risk' ||
    docStatus === 'risk' ||
    predLoadPct > 90 ||
    predDeflUm > deflRisk ||
    (predStressPct !== null && predStressPct > 125)
  ) {
    overall = 'risk';
  } else if (
    spdStatus !== 'optimal' ||
    feedStatus !== 'optimal' ||
    docStatus !== 'optimal' ||
    predLoadPct > 70 ||
    predDeflUm > deflWarn ||
    (predStressPct !== null && predStressPct > 100)
  ) {
    overall = 'caution';
  }

  return {
    speed: newSpd,
    feed: newFeed,
    doc: newDoc,
    spdStatus,
    feedStatus,
    docStatus,
    dynFeedOptMin,
    dynFeedOptMax,
    predLoadPct: Math.max(0, predLoadPct),
    predDeflUm: Math.max(0, predDeflUm),
    predMrr: Math.max(0, predMrr),
    predCycleS: Math.max(0.5, predCycleS),
    predStressPct: predStressPct !== null ? Math.max(0, predStressPct) : null,
    predStressMpa: predStressMpa !== null ? Math.max(0, predStressMpa) : null,
    predPeakForceN: predPeakForceN !== null ? Math.max(0, predPeakForceN) : null,
    predVc,
    predRpm,
    predFz,
    overall,
  };
}

/* ===== VISUAL GAUGE & CHART RENDERERS ===== */

function buildSliderGradient(scaleMin, scaleMax, optMin, optMax) {
  const span = Math.max(scaleMax - scaleMin, 1e-6);
  const pct = (v) => Math.max(0, Math.min(100, ((v - scaleMin) / span) * 100));
  const pLo = pct(optMin);
  const pHi = pct(optMax);
  const pRisk = pct(optMax * 1.38);
  const pLowRisk = pct(optMin * 0.55);
  return `linear-gradient(90deg,
    rgba(240, 100, 90, 0.35) 0%,
    rgba(224, 179, 65, 0.42) ${pLowRisk.toFixed(1)}%,
    rgba(224, 179, 65, 0.42) ${pLo.toFixed(1)}%,
    rgba(76, 194, 131, 0.65) ${pLo.toFixed(1)}%,
    rgba(76, 194, 131, 0.65) ${pHi.toFixed(1)}%,
    rgba(224, 179, 65, 0.48) ${pHi.toFixed(1)}%,
    rgba(224, 179, 65, 0.48) ${pRisk.toFixed(1)}%,
    rgba(240, 100, 90, 0.55) ${pRisk.toFixed(1)}%,
    rgba(240, 100, 90, 0.55) 100%)`;
}

function renderMiniBulletGauge(title, gauge) {
  if (!gauge) {
    return `
      <div class="ph-bullet is-empty">
        <div class="ph-bullet-head">
          <span class="ph-bullet-lbl">${escapeHtml(title)}</span>
          <span class="ph-bullet-val">—</span>
        </div>
        <div class="ph-bullet-track"><div class="ph-bullet-na">N/A</div></div>
      </div>
    `;
  }
  const span = Math.max(gauge.scale_max - gauge.scale_min, 1e-6);
  const pct = (v) => Math.max(2, Math.min(98, ((v - gauge.scale_min) / span) * 100));
  const optLeft = Math.max(0, Math.min(100, ((gauge.opt_min - gauge.scale_min) / span) * 100));
  const optWidth = Math.max(4, Math.min(100 - optLeft, ((gauge.opt_max - gauge.opt_min) / span) * 100));
  const markerPos = pct(gauge.prog_value);
  const stCls = `is-${gauge.status}`;
  const valStr = `${fmtParamValue(gauge.prog_value, gauge.prog_unit)} ${gauge.prog_unit}`;
  const optStr = `${fmtParamValue(gauge.opt_min, gauge.prog_unit)}–${fmtParamValue(gauge.opt_max, gauge.prog_unit)}`;

  return `
    <div class="ph-bullet ${stCls}" title="${escapeHtml(gauge.note || `${title}: ${valStr} (opt ${optStr} ${gauge.prog_unit})`)}">
      <div class="ph-bullet-head">
        <span class="ph-bullet-lbl">${escapeHtml(title)}</span>
        <span class="ph-bullet-val">${escapeHtml(valStr)}</span>
      </div>
      <div class="ph-bullet-track">
        <div class="ph-bullet-opt" style="left:${optLeft.toFixed(1)}%;width:${optWidth.toFixed(1)}%;"></div>
        <div class="ph-bullet-marker ${stCls}" style="left:${markerPos.toFixed(1)}%;"></div>
      </div>
      <div class="ph-bullet-foot">
        <span>opt ${escapeHtml(optStr)}</span>
        <span class="ph-bullet-tag ${stCls}">${escapeHtml(gaugeStatusLabel(gauge.status))}</span>
      </div>
    </div>
  `;
}

function renderThresholdBarChart({ title, unit, ops, selectedIdx, activeStatusFilters, getValue, getStatus, warnThresh, riskThresh, yCeilingMin, chartKey }) {
  if (!ops.length) return '';
  const values = ops.map(getValue);
  const maxVal = Math.max(yCeilingMin, ...values.map((v) => v * 1.15));
  const hasFilter = Boolean(activeStatusFilters && activeStatusFilters.size > 0);

  const W = 320;
  const H = 132;
  const padL = 32;
  const padR = 10;
  const padT = 12;
  const padB = 26;
  const plotW = W - padL - padR;
  const plotH = H - padT - padB;

  const yPos = (v) => padT + plotH - Math.min(1, Math.max(0, v / maxVal)) * plotH;
  const yWarn = yPos(warnThresh);
  const yRisk = yPos(riskThresh);
  const yZero = padT + plotH;

  const n = ops.length;
  const slotW = plotW / Math.max(n, 1);
  const barW = Math.max(8, Math.min(28, slotW * 0.62));
  const labelEvery = n > 14 ? Math.ceil(n / 7) : n > 10 ? 2 : 1;

  const barsSvg = ops
    .map((op, i) => {
      const origIdx = Number.isInteger(op._origIdx) ? op._origIdx : i;
      const v = values[i];
      const x = padL + i * slotW + (slotW - barW) / 2;
      const y = yPos(v);
      const h = Math.max(2, yZero - y);
      const st = getStatus ? getStatus(op, v) : (v > riskThresh ? 'risk' : v > warnThresh ? 'caution' : 'optimal');
      const color =
        st === 'risk' ? 'var(--red)' : st === 'caution' ? 'var(--amber)' : 'var(--green)';
      const isSel = origIdx === selectedIdx;
      const matchesFilter = !hasFilter || activeStatusFilters.has(normalizeHealthStatus(op.overall_status));
      const barOpacity = isSel ? '1' : matchesFilter ? '0.86' : '0.18';
      const lbl = `${op.setup_index || 1}.${op.step_index || 1}`;
      const stepLabel = formatStepCode(op.setup_index || 1, op.step_index || 1);
      const contourTag = getHealthOpContourName(op);
      const kindWithContour = contourTag ? `${op.op_kind} · ${contourTag}` : op.op_kind;
      return `
        <g class="ph-chart-bar ${isSel ? 'is-selected' : ''} ${matchesFilter ? '' : 'is-dimmed'}" data-chart-op-idx="${origIdx}">
          <title>${escapeHtml(`Setup ${op.setup_index || 1} · ${stepLabel}: ${op.step_title} (${kindWithContour}) — ${v.toFixed(1)} ${unit}`)}</title>
          <rect x="${(padL + i * slotW).toFixed(1)}" y="${padT}" width="${slotW.toFixed(1)}" height="${plotH + padB}" fill="transparent" />
          <rect x="${x.toFixed(1)}" y="${y.toFixed(1)}" width="${barW.toFixed(1)}" height="${h.toFixed(1)}" rx="2" fill="${color}" opacity="${barOpacity}" ${isSel ? 'stroke="var(--text-primary)" stroke-width="1.5"' : ''} />
          ${i % labelEvery === 0 ? `<text x="${(x + barW / 2).toFixed(1)}" y="${(H - 8).toFixed(1)}" text-anchor="middle" class="ph-svg-axis">${escapeHtml(lbl)}</text>` : ''}
        </g>
      `;
    })
    .join('');

  return `
    <div class="ph-chart-card" data-chart="${chartKey}">
      <div class="ph-chart-head">
        <span class="ph-chart-title">${escapeHtml(title)}</span>
        <span class="ph-chart-legend">
          <span class="ph-leg-item"><span class="ph-leg-dot is-optimal"></span>≤${warnThresh}${unit}</span>
          <span class="ph-leg-item"><span class="ph-leg-dot is-caution"></span>${warnThresh}–${riskThresh}</span>
          <span class="ph-leg-item"><span class="ph-leg-dot is-risk"></span>&gt;${riskThresh}</span>
        </span>
      </div>
      <svg class="ph-svg" viewBox="0 0 ${W} ${H}" preserveAspectRatio="none" role="img" aria-label="${escapeHtml(title)}">
        <!-- Shaded Green / Amber / Red Zones -->
        <rect x="${padL}" y="${padT}" width="${plotW}" height="${Math.max(0, yRisk - padT).toFixed(1)}" fill="var(--red-bg)" />
        <rect x="${padL}" y="${yRisk.toFixed(1)}" width="${plotW}" height="${Math.max(0, yWarn - yRisk).toFixed(1)}" fill="var(--amber-bg)" />
        <rect x="${padL}" y="${yWarn.toFixed(1)}" width="${plotW}" height="${Math.max(0, yZero - yWarn).toFixed(1)}" fill="var(--green-bg)" />

        <!-- Threshold Hairlines -->
        <line x1="${padL}" y1="${yRisk.toFixed(1)}" x2="${W - padR}" y2="${yRisk.toFixed(1)}" stroke="var(--red)" stroke-opacity="0.45" stroke-dasharray="3 3" stroke-width="1" />
        <line x1="${padL}" y1="${yWarn.toFixed(1)}" x2="${W - padR}" y2="${yWarn.toFixed(1)}" stroke="var(--amber)" stroke-opacity="0.45" stroke-dasharray="3 3" stroke-width="1" />
        <line x1="${padL}" y1="${yZero.toFixed(1)}" x2="${W - padR}" y2="${yZero.toFixed(1)}" stroke="var(--border-strong)" stroke-width="1" />

        <!-- Y-Axis Labels -->
        <text x="${padL - 4}" y="${(yRisk + 3).toFixed(1)}" text-anchor="end" class="ph-svg-axis">${riskThresh}</text>
        <text x="${padL - 4}" y="${(yWarn + 3).toFixed(1)}" text-anchor="end" class="ph-svg-axis">${warnThresh}</text>
        <text x="${padL - 4}" y="${(yZero + 3).toFixed(1)}" text-anchor="end" class="ph-svg-axis">0</text>

        ${barsSvg}
      </svg>
    </div>
  `;
}

function renderCycleBreakdownChart(ops, totalCycleS, selectedIdx, filterSummary = '') {
  if (!ops.length) {
    return `
      <div class="ph-chart-card ph-chart-cycle">
        <div class="ph-chart-head">
          <span class="ph-chart-title">Cycle Time Breakdown</span>
          ${filterSummary ? `<span class="ph-filter-chip-inline">${escapeHtml(filterSummary)}</span>` : ''}
        </div>
        <div class="ph-cyc-empty">No operations match the active filter</div>
      </div>
    `;
  }
  const maxS = Math.max(1, ...ops.map((o) => o.est_cycle_s || 0));
  const filteredSumS = ops.reduce((a, b) => a + (b.est_cycle_s || 0), 0);
  const sumS = Math.max(totalCycleS || 0, filteredSumS, 0.1);

  const rows = ops
    .map((op, i) => {
      const origIdx = Number.isInteger(op._origIdx) ? op._origIdx : i;
      const s = op.est_cycle_s || 0;
      const pctW = Math.max(3, Math.min(100, (s / maxS) * 100));
      const share = Math.round((s / sumS) * 100);
      const isSel = origIdx === selectedIdx;
      const barCls = `is-${op.overall_status}`;
      const contourTag = getHealthOpContourName(op);
      const kindWithContour = contourTag ? `${op.op_kind} · ${contourTag}` : op.op_kind;
      return `
        <button type="button" class="ph-cyc-row ${isSel ? 'is-selected' : ''}" data-chart-op-idx="${origIdx}" title="${escapeHtml(`Setup ${op.setup_index || 1} · ${op.opCode || formatStepCode(op.setup_index || 1, op.step_index || 1)} · ${op._cleanStepTitle || op.step_title} (${kindWithContour}) — ${fmtTime(s)} (${share}%)`)}">
          <span class="ph-cyc-name">${escapeHtml(shortOpLabel(op, i))}</span>
          <span class="ph-cyc-track"><span class="ph-cyc-fill ${barCls}" style="width:${pctW.toFixed(1)}%;"></span></span>
          <span class="ph-cyc-val">${escapeHtml(fmtTime(s))}</span>
        </button>
      `;
    })
    .join('');

  return `
    <div class="ph-chart-card ph-chart-cycle">
      <div class="ph-chart-head">
        <span class="ph-chart-title">Cycle Time Breakdown</span>
        <span class="ph-chart-legend">
          ${filterSummary ? `<span class="ph-filter-chip-inline">${escapeHtml(filterSummary)}</span>` : ''}
          <span>${filterSummary ? `${escapeHtml(fmtTime(filteredSumS))} / ${escapeHtml(fmtTime(totalCycleS))}` : `Total ${escapeHtml(fmtTime(totalCycleS))}`}</span>
        </span>
      </div>
      <div class="ph-cyc-list">${rows}</div>
    </div>
  `;
}

/* ===== MULTI-TOOL PLAN TRANSPARENCY CARD & TIMELINE CHIP ===== */

const MULTI_TOOL_POLICY_LABELS = {
  balanced: 'Balanced',
  fastest: 'Fastest',
  tool_life: 'Tool Life',
};

const MULTI_TOOL_ROLE_LABELS = {
  bulk_face: 'Bulk Face',
  hem_rough: 'HEM Rough',
  rough: 'Rough',
  pocket_rough: 'Pocket Rough',
  rest_rough: 'Rest Rough',
  rest_corners: 'Rest Corners',
  finish_wall: 'Finish Wall',
  finish_pass: 'Finish Pass',
  finish: 'Finish',
  semi_finish: 'Semi-Finish',
  spot_drill: 'Spot Drill',
  pilot_drill: 'Pilot Drill',
  entry_pilot: 'Entry Pilot',
  helical_bore: 'Helical Bore',
  slot_mill: 'Slot Mill',
};

const MULTI_TOOL_TYPE_LABELS = {
  face_mill: 'Face Mill',
  flat_end_mill: 'Flat End Mill',
  roughing_end_mill: 'Roughing End Mill',
  bull_nose_end_mill: 'Bull-Nose End Mill',
  bull_end_mill: 'Bull End Mill',
  ball_end_mill: 'Ball End Mill',
  twist_drill: 'Twist Drill',
  u_drill: 'Indexable U-Drill',
  indexable_drill: 'Indexable Drill',
  spot_drill: 'Spot Drill',
  center_drill: 'Center Drill',
};

function toTitleLabel(raw, fallback = '') {
  const s = String(raw || '').trim();
  if (!s) return fallback;
  return s
    .split(/[_\s-]+/)
    .filter(Boolean)
    .map((w) => w.charAt(0).toUpperCase() + w.slice(1))
    .join(' ');
}

export function extractMultiToolPlans(compileResult, simResult = null) {
  const raw = compileResult?.multi_tool_plans || simResult?.multi_tool_plans || [];
  if (!Array.isArray(raw) || raw.length === 0) return [];
  return raw.filter((p) => p && typeof p === 'object');
}

export function formatMultiToolPolicy(policy) {
  const key = String(policy || 'balanced').trim().toLowerCase();
  return MULTI_TOOL_POLICY_LABELS[key] || toTitleLabel(key, 'Balanced');
}

export function formatMultiToolRole(role) {
  const key = String(role || '').trim().toLowerCase();
  return MULTI_TOOL_ROLE_LABELS[key] || toTitleLabel(key, 'Rough');
}

function formatMultiToolType(toolType) {
  const key = String(toolType || '').trim().toLowerCase();
  return MULTI_TOOL_TYPE_LABELS[key] || toTitleLabel(key, '');
}

function formatMultiToolDia(diaMm) {
  const n = Number(diaMm);
  if (!Number.isFinite(n) || n <= 0) return '';
  const rounded = Math.abs(n - Math.round(n)) < 0.05 ? String(Math.round(n)) : Number(n.toFixed(1)).toString();
  return `Ø${rounded}`;
}

function formatMultiToolVolume(volCm3) {
  const n = Number(volCm3);
  if (!Number.isFinite(n) || n <= 0) return '';
  return n >= 100 ? `${n.toFixed(1)} cm³` : `${n.toFixed(1)} cm³`;
}

function formatSavedDuration(sec) {
  const s = Number(sec);
  if (!Number.isFinite(s) || s <= 0) return '';
  const totalSec = Math.round(s);
  const m = Math.floor(totalSec / 60);
  const rem = totalSec % 60;
  if (m > 0) return `${m}m ${String(rem).padStart(2, '0')}s`;
  return `${rem}s`;
}

export function formatMultiToolTimeSaved(timeSavedS) {
  const s = Number(timeSavedS);
  if (!Number.isFinite(s) || s <= 5) return '';
  return `Saves ${formatSavedDuration(s)} vs single tool`;
}

function normalizeSkippedReason(toolName, rawReason) {
  const reason = String(rawReason || '').trim();
  if (!reason) return 'Not selected for this region';
  const esc = String(toolName || '').replace(/[.*+?^${}()|[\]\\]/g, '\\$&');
  if (esc) {
    const leadRe = new RegExp(`^skipped\\s+\`?${esc}\`?\\s*(?:\\([^)]*\\))?\\s*[:—-]\\s*`, 'i');
    const stripped = reason.replace(leadRe, '').trim();
    if (stripped) return stripped;
  }
  return reason;
}

/**
 * Render the calm, collapsible Multi-Tool Plan Breakdown card for Load & Health.
 * CRITICAL CALMNESS RULE: returns empty string when `plans` is empty so normal
 * single-tool programs have zero extra clutter.
 */
export function renderMultiToolPlansCardHtml(
  plans,
  { cardCollapsed = false, expandedPlanIndices = new Set() } = {}
) {
  const list = Array.isArray(plans) ? plans.filter((p) => p && typeof p === 'object') : [];
  if (list.length === 0) return '';

  const expandedSet =
    expandedPlanIndices instanceof Set
      ? expandedPlanIndices
      : new Set(Array.isArray(expandedPlanIndices) ? expandedPlanIndices : []);

  const totalSavedS = list.reduce((acc, p) => {
    const s = Number(p.time_saved_s);
    return acc + (Number.isFinite(s) && s > 5 ? s : 0);
  }, 0);
  const totalToolsUsed = new Set(
    list.flatMap((p) => (Array.isArray(p.dispatched) ? p.dispatched.map((d) => d?.tool).filter(Boolean) : []))
  ).size;

  const summaryBits = [];
  if (list.length === 1 && list[0].boundary) {
    summaryBits.push(list[0].boundary);
  }
  if (totalToolsUsed > 0) {
    summaryBits.push(`${totalToolsUsed} tool${totalToolsUsed === 1 ? '' : 's'}`);
  }
  const totalSavedText = totalSavedS > 5 ? `Saves ${formatSavedDuration(totalSavedS)}` : '';

  const plansHtml = cardCollapsed
    ? ''
    : `
      <div class="mtp-panel-body">
        ${list
          .map((plan, idx) => {
            const sourceLine = Number.isInteger(Number(plan.source_line)) && Number(plan.source_line) > 0
              ? Number(plan.source_line)
              : 0;
            const boundaryName = String(plan.boundary || plan.step_title || `Region ${idx + 1}`).trim();
            const policyKey = String(plan.policy || 'balanced').trim().toLowerCase();
            const policyLabel = formatMultiToolPolicy(policyKey);
            const depthVal = Number(plan.depth_mm);
            const depthLabel = Number.isFinite(depthVal) && depthVal > 0
              ? `${Number(depthVal.toFixed(1))}mm deep`
              : '';
            const volLabel = formatMultiToolVolume(plan.total_volume_cm3);
            const savedBadgeText = formatMultiToolTimeSaved(plan.time_saved_s);
            const dispatched = Array.isArray(plan.dispatched) ? plan.dispatched.filter((d) => d && d.tool) : [];
            const skipped = Array.isArray(plan.skipped) ? plan.skipped.filter((s) => s && s.tool) : [];
            const isExpanded = expandedSet.has(idx);

            // Compute normalized bar widths
            const rawSum = dispatched.reduce((acc, d) => acc + Math.max(0, Number(d.volume_pct) || 0), 0);
            const barSegmentsHtml = dispatched
              .map((d, segIdx) => {
                const pct = Math.max(0, Number(d.volume_pct) || 0);
                const widthPct = rawSum > 0 ? (pct / rawSum) * 100 : (100 / Math.max(1, dispatched.length));
                const diaStr = formatMultiToolDia(d.dia_mm);
                const roleStr = formatMultiToolRole(d.role);
                const tip = `${diaStr ? `${diaStr} ` : ''}${d.tool} (${Math.round(pct)}% · ${roleStr})`;
                return `<span class="mtp-vol-seg mtp-seg-${segIdx % 5}" style="width:${widthPct.toFixed(2)}%" title="${escapeHtml(tip)}"></span>`;
              })
              .join('');

            const chainHtml = dispatched
              .map((d, segIdx) => {
                const pct = Math.max(0, Number(d.volume_pct) || 0);
                const diaStr = formatMultiToolDia(d.dia_mm);
                const roleStr = formatMultiToolRole(d.role);
                const arrow = segIdx > 0 ? '<span class="mtp-chain-arrow" aria-hidden="true">→</span>' : '';
                return `
                  ${arrow}
                  <span class="mtp-chain-node">
                    <span class="mtp-seg-dot mtp-seg-${segIdx % 5}" aria-hidden="true"></span>
                    <span class="mtp-chain-tool">${escapeHtml(diaStr ? `${diaStr} ${d.tool}` : d.tool)}</span>
                    <span class="mtp-chain-meta">(${Math.round(pct)}% · ${escapeHtml(roleStr)})</span>
                  </span>
                `;
              })
              .join('');

            const detailsHtml = isExpanded
              ? `
                <div class="mtp-details">
                  ${
                    dispatched.length > 0
                      ? `
                        <div class="mtp-dispatched-list">
                          ${dispatched
                            .map((d, segIdx) => {
                              const diaStr = formatMultiToolDia(d.dia_mm);
                              const typeStr = formatMultiToolType(d.tool_type);
                              const roleStr = formatMultiToolRole(d.role);
                              const pctNum = Math.max(0, Number(d.volume_pct) || 0);
                              const pctTxt = `${Number(pctNum.toFixed(1))}%`;
                              const estTimeTxt = Number.isFinite(Number(d.est_time_s)) && Number(d.est_time_s) > 0
                                ? fmtTime(d.est_time_s)
                                : '';
                              const reasonTxt = String(d.reason || '').trim();
                              return `
                                <div class="mtp-dispatched-row">
                                  <div class="mtp-dispatched-main">
                                    <span class="mtp-seg-dot mtp-seg-${segIdx % 5}" aria-hidden="true"></span>
                                    <span class="mtp-dispatched-tool">${escapeHtml(diaStr ? `${diaStr} ${d.tool}` : d.tool)}</span>
                                    ${typeStr ? `<span class="mtp-dispatched-type">${escapeHtml(typeStr)}</span>` : ''}
                                    <span class="mtp-role-badge">${escapeHtml(roleStr)}</span>
                                    <span class="mtp-dispatched-metrics">
                                      <span class="mtp-metric-pct">${escapeHtml(pctTxt)}</span>
                                      ${estTimeTxt ? `<span class="mtp-metric-time">${escapeHtml(estTimeTxt)}</span>` : ''}
                                    </span>
                                  </div>
                                  ${reasonTxt ? `<div class="mtp-item-reason">${escapeHtml(reasonTxt)}</div>` : ''}
                                </div>
                              `;
                            })
                            .join('')}
                        </div>
                      `
                      : ''
                  }
                  ${
                    (Number(plan.est_total_time_s) > 0 || Number(plan.est_single_tool_time_s) > 0)
                      ? `
                        <div class="mtp-time-summary">
                          ${Number(plan.est_total_time_s) > 0 ? `<span>Multi-tool est. <strong>${escapeHtml(fmtTime(plan.est_total_time_s))}</strong></span>` : ''}
                          ${Number(plan.est_single_tool_time_s) > 0 ? `<span>Single-tool baseline <strong>${escapeHtml(fmtTime(plan.est_single_tool_time_s))}</strong></span>` : ''}
                          ${savedBadgeText ? `<span class="mtp-time-saved-inline">${escapeHtml(savedBadgeText)}</span>` : ''}
                        </div>
                      `
                      : ''
                  }
                  ${
                    skipped.length > 0
                      ? `
                        <div class="mtp-skipped-section">
                          <div class="mtp-skipped-title">Skipped tools (${skipped.length})</div>
                          <div class="mtp-skipped-list">
                            ${skipped
                              .map((s) => {
                                const diaStr = formatMultiToolDia(s.dia_mm);
                                const reasonTxt = normalizeSkippedReason(s.tool, s.reason);
                                return `
                                  <div class="mtp-skipped-row">
                                    <span class="mtp-skipped-lead">Skipped <code>${escapeHtml(s.tool)}</code>${diaStr ? ` <span class="mtp-skipped-dia">(${escapeHtml(diaStr)})</span>` : ''}:</span>
                                    <span class="mtp-skipped-reason">${escapeHtml(reasonTxt)}</span>
                                  </div>
                                `;
                              })
                              .join('')}
                          </div>
                        </div>
                      `
                      : ''
                  }
                </div>
              `
              : '';

            const toggleLabel = isExpanded
              ? 'Hide details ▾'
              : `Details${skipped.length > 0 ? ` · ${skipped.length} skipped` : ''} ▸`;

            return `
              <div class="mtp-plan-card${sourceLine > 0 ? ' is-clickable' : ''}${isExpanded ? ' is-expanded' : ''}"
                   data-mtp-plan-idx="${idx}"
                   ${sourceLine > 0 ? `data-action="mtp-jump-line" data-line="${sourceLine}" tabindex="0" title="Click to highlight line ${sourceLine} in editor"` : ''}>
                <div class="mtp-plan-head">
                  <div class="mtp-plan-head-left">
                    <span class="mtp-boundary">${escapeHtml(boundaryName)}</span>
                    ${sourceLine > 0 ? `<span class="mtp-line-pill">L${sourceLine}</span>` : ''}
                    <span class="mtp-policy-badge is-${escapeHtml(policyKey)}">${escapeHtml(policyLabel)}</span>
                    ${volLabel ? `<span class="mtp-vol-badge">${escapeHtml(volLabel)}</span>` : ''}
                    ${depthLabel ? `<span class="mtp-meta-chip">${escapeHtml(depthLabel)}</span>` : ''}
                    ${savedBadgeText ? `<span class="mtp-saved-badge">${escapeHtml(savedBadgeText)}</span>` : ''}
                  </div>
                  <div class="mtp-plan-head-right">
                    <button type="button" class="mtp-details-btn" data-action="mtp-toggle-details" data-plan-idx="${idx}" aria-expanded="${isExpanded ? 'true' : 'false'}">${escapeHtml(toggleLabel)}</button>
                  </div>
                </div>
                ${
                  dispatched.length > 0
                    ? `
                      <div class="mtp-vol-bar" role="img" aria-label="Volume share across ${dispatched.length} tools">${barSegmentsHtml}</div>
                      <div class="mtp-chain">${chainHtml}</div>
                    `
                    : ''
                }
                ${detailsHtml}
              </div>
            `;
          })
          .join('')}
      </div>
    `;

  const cardTitle = list.length === 1 ? 'Multi-Tool Plan' : `Multi-Tool Plans (${list.length})`;

  return `
    <div class="mtp-panel${cardCollapsed ? ' is-collapsed' : ''}" data-el="multi-tool-plans">
      <div class="mtp-panel-head" data-action="mtp-toggle-card" role="button" tabindex="0" aria-expanded="${cardCollapsed ? 'false' : 'true'}">
        <div class="mtp-panel-head-left">
          <span class="mtp-chevron">${cardCollapsed ? '▸' : '▾'}</span>
          <span class="mtp-panel-title">${escapeHtml(cardTitle)}</span>
          ${summaryBits.length > 0 ? `<span class="mtp-panel-summary">${escapeHtml(summaryBits.join(' · '))}</span>` : ''}
        </div>
        ${totalSavedText ? `<span class="mtp-saved-pill">${escapeHtml(totalSavedText)}</span>` : ''}
      </div>
      ${plansHtml}
    </div>
  `;
}

/**
 * Match Multi-Tool Plan entries to a Steps Timeline step model.
 * Returns [] when no plans match (normal single-tool programs).
 */
export function matchMultiToolPlansForStep(plans, stepModel, setupModel = null) {
  if (!Array.isArray(plans) || plans.length === 0 || !stepModel) return [];
  const opLines = new Set();
  if (Number(stepModel.srcLine) > 0) opLines.add(Number(stepModel.srcLine));
  for (const op of stepModel.ops || []) {
    if (Number(op?.line) > 0) opLines.add(Number(op.line));
  }
  const stepTitles = new Set(
    [stepModel.cleanTitle, stepModel.trace?.step_title]
      .map((s) => String(s || '').trim().toLowerCase())
      .filter(Boolean)
  );
  const setupTitles = new Set(
    [setupModel?.title, setupModel?.cleanTitle]
      .map((s) => String(s || '').trim().toLowerCase())
      .filter(Boolean)
  );

  const matched = [];
  for (const plan of plans) {
    if (!plan || typeof plan !== 'object') continue;
    const pLine = Number(plan.source_line || 0);
    if (pLine > 0 && opLines.has(pLine)) {
      matched.push(plan);
      continue;
    }
    const pStep = String(plan.step_title || '').trim().toLowerCase();
    if (pStep && stepTitles.has(pStep)) {
      const pSetup = String(plan.setup_name || '').trim().toLowerCase();
      if (!pSetup || setupTitles.size === 0 || setupTitles.has(pSetup)) {
        matched.push(plan);
      }
    }
  }
  return matched;
}

/**
 * Render a compact inline Multi-Tool breakdown chip for a Steps Timeline step card.
 * Returns '' when plan is null/empty.
 */
export function renderTimelineMultiToolChipHtml(plan) {
  if (!plan || typeof plan !== 'object') return '';
  const dispatched = Array.isArray(plan.dispatched) ? plan.dispatched.filter((d) => d && d.tool) : [];
  if (dispatched.length === 0) return '';

  const sourceLine = Number.isInteger(Number(plan.source_line)) && Number(plan.source_line) > 0
    ? Number(plan.source_line)
    : 0;
  const policyKey = String(plan.policy || 'balanced').trim().toLowerCase();
  const policyLabel = formatMultiToolPolicy(policyKey);
  const savedS = Number(plan.time_saved_s);
  const savedShort = Number.isFinite(savedS) && savedS > 5 ? `Saves ${formatSavedDuration(savedS)}` : '';

  const chainHtml = dispatched
    .map((d, i) => {
      const diaStr = formatMultiToolDia(d.dia_mm);
      const pct = Math.round(Math.max(0, Number(d.volume_pct) || 0));
      const arrow = i > 0 ? '<span class="tl-mtp-arrow" aria-hidden="true">→</span>' : '';
      return `${arrow}<span class="tl-mtp-node">${escapeHtml(diaStr ? `${diaStr} ${d.tool}` : d.tool)} <span class="tl-mtp-pct">(${pct}%)</span></span>`;
    })
    .join('');

  const tipParts = [
    plan.boundary ? `Multi-tool plan for ${plan.boundary}` : 'Multi-tool plan',
    `Policy: ${policyLabel}`,
    savedShort || '',
    sourceLine > 0 ? `Click to jump to L${sourceLine}` : '',
  ].filter(Boolean);

  return `
    <button type="button" class="tl-mtp-chip" data-action="tl-mtp-jump" data-line="${sourceLine}" title="${escapeHtml(tipParts.join(' · '))}">
      <span class="tl-mtp-tag is-${escapeHtml(policyKey)}">${escapeHtml(policyLabel)}</span>
      <span class="tl-mtp-chain">${chainHtml}</span>
      ${savedShort ? `<span class="tl-mtp-saved">${escapeHtml(savedShort)}</span>` : ''}
    </button>
  `;
}

/* ===== MAIN CONTROLLER CLASS ===== */

export class ClearNCHealthPanel {
  constructor(
    mountEl,
    {
      onApplyPatch,
      onJumpToLine,
      onSelectStep,
      onOmitAutoDefault,
      onCleanRedundant,
      onOpUseAuto,
      onPreviewAutoAll,
      onApplyAutoAll,
      onPreviewOpEdit,
      onApplySourceEdit,
      getCurrentSource,
    } = {}
  ) {
    this.mountEl = mountEl;
    this.onApplyPatch = onApplyPatch || (() => {});
    this.onJumpToLine = onJumpToLine || (() => {});
    this.onSelectStep = onSelectStep || (() => {});
    this.onOmitAutoDefault = onOmitAutoDefault || (() => {});
    this.onCleanRedundant = onCleanRedundant || (() => {});
    this.onOpUseAuto = onOpUseAuto || (() => {});
    this.onPreviewAutoAll = onPreviewAutoAll || null;
    this.onApplyAutoAll = onApplyAutoAll || (() => {});
    this.onPreviewOpEdit = onPreviewOpEdit || null;
    this.onApplySourceEdit = onApplySourceEdit || null;
    this.getCurrentSource = getCurrentSource || (() => '');

    this.report = null;
    this.autoDefaultsAudit = null;
    this.setupMetaByIndex = null;
    this.multiToolPlans = [];
    this.multiToolCardCollapsed = false;
    this.multiToolExpandedPlans = new Set();
    this.autoDefaultsExpanded = false;
    this.autoAllOpen = false;
    this.autoAllKeepFinishing = true;
    this.autoAllScope = 'all'; // 'all' | positive setupIndex
    this.autoAllLoading = false;
    this.autoAllError = null;
    this.autoAllPreview = null; // { candidateSource, stripResult, impact }
    this._autoAllReqSeq = 0;
    this.selectedOpIdx = -1;
    this.draftByOpKey = new Map(); // opKey -> { speed, feed, doc, dirty, activePreset }
    this.sandboxByOpKey = new Map(); // opKey -> interactive what-if sandbox state
    this._opAutoBenchmarkCache = new Map(); // `${sourceHash}:${line}:${kind}` -> benchmark state
    this.autoTuneProfile = 'balanced'; // 'safe' | 'balanced' | 'fast'
    this.activeStatusFilters = new Set(); // empty = All; values: 'optimal' | 'caution' | 'risk'
    this.collapsedGroups = new Set(); // collapsed setup/stage/step keys
  }

  _opKey(op) {
    const contour = getHealthOpContourName(op);
    return `${op.setup_index}:${op.step_index}:${op.op_index ?? ''}:${op.op_kind}:${op.source_line}${contour ? `:${contour}` : ''}`;
  }

  _sourceFingerprint() {
    const src = String(this.getCurrentSource?.() || '');
    let h = 2166136261;
    for (let i = 0; i < src.length; i++) {
      h ^= src.charCodeAt(i);
      h = Math.imul(h, 16777619);
    }
    return `${src.length}:${h >>> 0}`;
  }

  _benchmarkCacheKey(op) {
    const contour = getHealthOpContourName(op);
    return `${this._sourceFingerprint()}:${op?.source_line || 0}:${op?.op_kind || ''}${contour ? `:${contour}` : ''}`;
  }

  _clearSandboxTimers() {
    for (const sb of this.sandboxByOpKey.values()) {
      if (sb?.debounceTimer) {
        clearTimeout(sb.debounceTimer);
        sb.debounceTimer = null;
      }
    }
  }

  setReport(report, autoDefaultsAudit, setupMetaByIndex, multiToolPlans) {
    this.report = report || null;
    if (arguments.length >= 2) {
      this.autoDefaultsAudit = autoDefaultsAudit || null;
    }
    if (arguments.length >= 3) {
      this.setupMetaByIndex = setupMetaByIndex || null;
    }
    if (arguments.length >= 4) {
      this.multiToolPlans = Array.isArray(multiToolPlans)
        ? multiToolPlans.filter((p) => p && typeof p === 'object')
        : [];
      for (const idx of Array.from(this.multiToolExpandedPlans)) {
        if (idx >= this.multiToolPlans.length) {
          this.multiToolExpandedPlans.delete(idx);
        }
      }
    }
    // Clear drafts/sandboxes, stale loading benchmarks, and close stale Auto All preview on fresh compile
    this.draftByOpKey.clear();
    this._clearSandboxTimers();
    this.sandboxByOpKey.clear();
    for (const [k, v] of this._opAutoBenchmarkCache.entries()) {
      if (v?.loading) this._opAutoBenchmarkCache.delete(k);
    }
    this.autoAllOpen = false;
    this.autoAllLoading = false;
    this.autoAllError = null;
    this.autoAllPreview = null;
    this._autoAllReqSeq++;
    if (!this.report || !Array.isArray(this.report.ops) || this.report.ops.length === 0) {
      this.selectedOpIdx = -1;
    } else if (this.selectedOpIdx >= this.report.ops.length) {
      this.selectedOpIdx = 0;
    }
    this.render();
    if (this.selectedOpIdx >= 0 && this.report?.ops?.[this.selectedOpIdx]) {
      this._ensureOpAutoBenchmark(this.report.ops[this.selectedOpIdx]);
    }
  }

  setAutoDefaultsAudit(audit) {
    this.autoDefaultsAudit = audit || null;
    this.autoAllOpen = false;
    this.autoAllLoading = false;
    this.autoAllError = null;
    this.autoAllPreview = null;
    this._autoAllReqSeq++;
    this.render();
  }

  setMultiToolPlans(plans) {
    this.multiToolPlans = Array.isArray(plans)
      ? plans.filter((p) => p && typeof p === 'object')
      : [];
    for (const idx of Array.from(this.multiToolExpandedPlans)) {
      if (idx >= this.multiToolPlans.length) {
        this.multiToolExpandedPlans.delete(idx);
      }
    }
    this.render();
  }

  _renderMultiToolPlansCard() {
    return renderMultiToolPlansCardHtml(this.multiToolPlans, {
      cardCollapsed: this.multiToolCardCollapsed,
      expandedPlanIndices: this.multiToolExpandedPlans,
    });
  }

  _findAuditOpForHealthOp(healthOp) {
    const auditOps = getAuditOps(this.autoDefaultsAudit);
    if (!healthOp || auditOps.length === 0) return null;
    const targetContour = getHealthOpContourName(healthOp);
    if (Number.isInteger(healthOp.source_line) && healthOp.source_line > 0) {
      if (targetContour) {
        const exactContour = auditOps.find(
          (a) =>
            a.source_line === healthOp.source_line &&
            (!a.op_kind || !healthOp.op_kind || a.op_kind === healthOp.op_kind) &&
            getHealthOpContourName(a) === targetContour
        );
        if (exactContour) return exactContour;
      }
      if (Number.isInteger(healthOp.op_index) && healthOp.op_index > 0) {
        const exactIdx = auditOps.find(
          (a) =>
            a.source_line === healthOp.source_line &&
            (!a.op_kind || !healthOp.op_kind || a.op_kind === healthOp.op_kind) &&
            a.op_index === healthOp.op_index
        );
        if (exactIdx) return exactIdx;
      }
      const exact = auditOps.find(
        (a) =>
          a.source_line === healthOp.source_line &&
          (!a.op_kind || !healthOp.op_kind || a.op_kind === healthOp.op_kind)
      );
      if (exact) return exact;
      const byLine = auditOps.find((a) => a.source_line === healthOp.source_line);
      if (byLine) return byLine;
    }
    return (
      auditOps.find(
        (a) =>
          (a.setup_index || 1) === (healthOp.setup_index || 1) &&
          (a.step_index || 1) === (healthOp.step_index || 1) &&
          (a.op_index || 1) === (healthOp.op_index || 1) &&
          a.op_kind === healthOp.op_kind
      ) || null
    );
  }

  _findAuditOpByLineAndKind(lineNum, opKind) {
    const auditOps = getAuditOps(this.autoDefaultsAudit);
    return (
      auditOps.find(
        (a) => a.source_line === lineNum && (!opKind || a.op_kind === opKind)
      ) ||
      auditOps.find((a) => a.source_line === lineNum) ||
      null
    );
  }

  _getAvailableSetups() {
    const byIdx = new Map();
    if (this.setupMetaByIndex instanceof Map) {
      for (const [idx, meta] of this.setupMetaByIndex.entries()) {
        if (Number.isInteger(idx) && idx > 0) {
          byIdx.set(idx, {
            index: idx,
            title: meta?.title || '',
          });
        }
      }
    }
    for (const op of this.report?.ops || []) {
      const idx = Number.isInteger(op?.setup_index) && op.setup_index > 0 ? op.setup_index : 1;
      if (!byIdx.has(idx)) {
        byIdx.set(idx, { index: idx, title: op.setup_title || '' });
      }
    }
    for (const op of getAuditOps(this.autoDefaultsAudit)) {
      const idx = Number.isInteger(op?.setup_index) && op.setup_index > 0 ? op.setup_index : 1;
      if (!byIdx.has(idx)) {
        byIdx.set(idx, { index: idx, title: op.setup_title || '' });
      }
    }
    return Array.from(byIdx.values()).sort((a, b) => a.index - b.index);
  }

  _getActiveSetupIndex() {
    if (this.selectedOpIdx >= 0 && this.report?.ops?.[this.selectedOpIdx]) {
      const idx = this.report.ops[this.selectedOpIdx].setup_index;
      if (Number.isInteger(idx) && idx > 0) return idx;
    }
    const setups = this._getAvailableSetups();
    return setups[0]?.index || 1;
  }

  openAutoAllPreview() {
    this.autoAllOpen = true;
    const setups = this._getAvailableSetups();
    if (
      this.autoAllScope !== 'all' &&
      !setups.some((s) => s.index === Number(this.autoAllScope))
    ) {
      this.autoAllScope = 'all';
    }
    return this._refreshAutoAllPreview();
  }

  closeAutoAllPreview() {
    this.autoAllOpen = false;
    this.autoAllLoading = false;
    this.autoAllError = null;
    this._autoAllReqSeq++;
    this.render();
  }

  setAutoAllKeepFinishing(keepFinishing) {
    this.autoAllKeepFinishing = Boolean(keepFinishing);
    if (this.autoAllOpen) {
      return this._refreshAutoAllPreview();
    }
    this.render();
    return Promise.resolve(null);
  }

  setAutoAllScope(scope) {
    this.autoAllScope = scope === 'all' ? 'all' : Number(scope) || 'all';
    if (this.autoAllOpen) {
      return this._refreshAutoAllPreview();
    }
    this.render();
    return Promise.resolve(null);
  }

  async _refreshAutoAllPreview() {
    const seq = ++this._autoAllReqSeq;
    const setupIndex = this.autoAllScope === 'all' ? null : Number(this.autoAllScope) || null;
    const keepFinishing = Boolean(this.autoAllKeepFinishing);

    if (typeof this.onPreviewAutoAll !== 'function') {
      this.autoAllLoading = false;
      this.autoAllError = null;
      this.render();
      return null;
    }

    this.autoAllLoading = true;
    this.autoAllError = null;
    this.render();

    try {
      const preview = await this.onPreviewAutoAll({ keepFinishing, setupIndex });
      if (seq !== this._autoAllReqSeq || !this.autoAllOpen) return null;
      this.autoAllPreview = preview || null;
      this.autoAllLoading = false;
      this.autoAllError = null;
      this.render();
      return this.autoAllPreview;
    } catch (err) {
      if (seq !== this._autoAllReqSeq || !this.autoAllOpen) return null;
      this.autoAllLoading = false;
      this.autoAllPreview = null;
      this.autoAllError = err?.message || 'Unable to compute live Auto All preview';
      this.render();
      return null;
    }
  }

  selectByStep(setupIndex, stepIndex) {
    if (!this.report?.ops?.length) return;
    const idx = this.report.ops.findIndex(
      (o) => o.setup_index === setupIndex && o.step_index === stepIndex
    );
    if (idx >= 0 && idx !== this.selectedOpIdx) {
      this.selectedOpIdx = idx;
      if (this._lastFullTree) {
        this._expandAncestorsForOpIdx(this._lastFullTree, idx);
      }
      this.render();
    }
  }

  _getDraft(op) {
    const k = this._opKey(op);
    if (!this.draftByOpKey.has(k)) {
      this.draftByOpKey.set(k, {
        speed: op.speed.prog_value,
        feed: op.feed.prog_value,
        doc: op.doc ? op.doc.prog_value : null,
        dirty: false,
        activePreset: null,
      });
    }
    return this.draftByOpKey.get(k);
  }

  _getSandbox(op) {
    const k = this._opKey(op);
    if (!this.sandboxByOpKey.has(k)) {
      const auditOp = this._findAuditOpForHealthOp(op);
      const source = this.getCurrentSource?.() || '';
      const specs = getOperationTunerParamSpecs(op, auditOp, source);
      const paramState = {};
      for (const sp of specs) {
        paramState[sp.key] = {
          mode: sp.mode,
          value: sp.value,
          unit: sp.unit,
          rawInlineValue: sp.rawInlineValue,
        };
      }
      this.sandboxByOpKey.set(k, {
        dirty: false,
        activePreset: null,
        allAutoActive: false,
        specs,
        params: paramState,
        edits: {},
        loading: false,
        error: null,
        candidateSource: null,
        comparison: null,
        reqSeq: 0,
        debounceTimer: null,
      });
    }
    return this.sandboxByOpKey.get(k);
  }

  _resetSandbox(op) {
    const k = this._opKey(op);
    const existing = this.sandboxByOpKey.get(k);
    if (existing?.debounceTimer) clearTimeout(existing.debounceTimer);
    this.sandboxByOpKey.delete(k);
    this.draftByOpKey.delete(k);
    this.render();
  }

  _buildEditsMapFromSandbox(sb) {
    const out = {};
    for (const [key, edit] of Object.entries(sb.edits || {})) {
      out[key] = edit;
    }
    return out;
  }

  _syncDraftFromSandbox(op, sb) {
    const draft = this._getDraft(op);
    const spdKey = op.editable_fields?.speed_key || 'speed';
    const feedKey = op.editable_fields?.feed_key || 'feed';
    const docKey = op.editable_fields?.doc_key || (op.is_milling === false ? 'doc' : 'step_down');
    if (sb.params[spdKey] && Number.isFinite(Number(sb.params[spdKey].value))) {
      draft.speed = Number(sb.params[spdKey].value);
    }
    if (sb.params[feedKey] && Number.isFinite(Number(sb.params[feedKey].value))) {
      draft.feed = Number(sb.params[feedKey].value);
    }
    if (op.doc && sb.params[docKey] && Number.isFinite(Number(sb.params[docKey].value))) {
      draft.doc = Number(sb.params[docKey].value);
    }
    draft.dirty = sb.dirty;
    draft.activePreset = sb.activePreset;
    return draft;
  }

  async _ensureOpAutoBenchmark(op) {
    if (!op || typeof this.onPreviewOpEdit !== 'function') return null;
    const auditOp = this._findAuditOpForHealthOp(op);
    const source = this.getCurrentSource?.() || '';
    const removableKeys = auditOp ? getRemovableCuttingKeysForOp(auditOp, source) : [];
    if (removableKeys.length === 0) return null;

    const cacheKey = this._benchmarkCacheKey(op);
    const refreshActiveTunerDom = () => {
      const curOp = this.report?.ops?.[this.selectedOpIdx];
      if (!curOp || this._benchmarkCacheKey(curOp) !== cacheKey) return;
      const activeTuner =
        this.mountEl?.querySelector?.(`.ph-tuner[data-tuner-op-idx="${this.selectedOpIdx}"]`) ||
        this.mountEl?.querySelector?.('.ph-tuner');
      if (activeTuner) {
        this._updateAutoBenchmarkDom(activeTuner, curOp);
      }
    };

    const cached = this._opAutoBenchmarkCache.get(cacheKey);
    if (cached && !cached.error) {
      if (!cached.loading) {
        refreshActiveTunerDom();
        return cached;
      }
      if (cached.promise && Date.now() - (cached.startedAt || 0) < 12000) {
        await cached.promise;
        refreshActiveTunerDom();
        return cached;
      }
      this._opAutoBenchmarkCache.delete(cacheKey);
    }

    const editsMap = {};
    for (const k of removableKeys) editsMap[k] = null;

    const entry = {
      loading: true,
      startedAt: Date.now(),
      comparison: null,
      candidateSource: null,
      error: null,
      promise: null,
    };
    this._opAutoBenchmarkCache.set(cacheKey, entry);

    const tunerEl =
      this.mountEl?.querySelector?.(`.ph-tuner[data-tuner-op-idx="${op._origIdx ?? this.selectedOpIdx}"]`) ||
      this.mountEl?.querySelector?.('.ph-tuner');
    if (tunerEl) this._updateAutoBenchmarkDom(tunerEl, op);

    let timeoutId = null;
    const runPromise = (async () => {
      try {
        const timeoutPromise = new Promise((_, reject) => {
          timeoutId = setTimeout(() => reject(new Error('Auto benchmark timed out')), 12000);
        });
        const res = await Promise.race([
          this.onPreviewOpEdit({
            sourceLine: op.source_line,
            opKind: op.op_kind,
            editsMap,
            allAuto: true,
            op,
          }),
          timeoutPromise,
        ]);
        entry.loading = false;
        entry.comparison = res?.comparison || null;
        entry.candidateSource = res?.candidateSource || null;
        entry.error = null;
      } catch (err) {
        entry.loading = false;
        entry.error = err?.message || 'Unable to compute All-Auto benchmark';
      } finally {
        if (timeoutId !== null) clearTimeout(timeoutId);
        entry.promise = null;
      }
      refreshActiveTunerDom();
      return entry;
    })();
    entry.promise = runPromise;
    return await runPromise;
  }

  _scheduleOpSandboxPreview(op, { immediate = false } = {}) {
    const sb = this._getSandbox(op);
    if (sb.debounceTimer) {
      clearTimeout(sb.debounceTimer);
      sb.debounceTimer = null;
    }

    if (typeof this.onPreviewOpEdit !== 'function') {
      return Promise.resolve(null);
    }

    const editsMap = this._buildEditsMapFromSandbox(sb);
    if (Object.keys(editsMap).length === 0) {
      sb.loading = false;
      sb.error = null;
      sb.comparison = null;
      sb.candidateSource = null;
      const tunerEl = this.mountEl?.querySelector?.('.ph-tuner');
      if (tunerEl) this._updateSandboxComparisonDom(tunerEl, op, sb);
      return Promise.resolve(null);
    }

    const runPreview = async () => {
      const seq = ++sb.reqSeq;
      sb.loading = true;
      sb.error = null;
      const tunerBefore = this.mountEl?.querySelector?.('.ph-tuner');
      if (tunerBefore && this.report?.ops?.[this.selectedOpIdx] === op) {
        this._updateSandboxComparisonDom(tunerBefore, op, sb);
      }

      try {
        const res = await this.onPreviewOpEdit({
          sourceLine: op.source_line,
          opKind: op.op_kind,
          editsMap,
          allAuto: sb.allAutoActive,
          op,
        });
        if (seq !== sb.reqSeq) return null;
        sb.loading = false;
        sb.error = null;
        sb.candidateSource = res?.candidateSource || null;
        sb.comparison = res?.comparison || null;
      } catch (err) {
        if (seq !== sb.reqSeq) return null;
        sb.loading = false;
        sb.error = err?.message || 'Preview failed';
        sb.comparison = null;
      }

      const tunerAfter = this.mountEl?.querySelector?.('.ph-tuner');
      if (tunerAfter && this.report?.ops?.[this.selectedOpIdx] === op) {
        this._updateSandboxComparisonDom(tunerAfter, op, sb);
      }
      return sb;
    };

    if (immediate) {
      return runPreview();
    }

    return new Promise((resolve) => {
      sb.debounceTimer = setTimeout(() => {
        sb.debounceTimer = null;
        runPreview().then(resolve);
      }, 150);
    });
  }

  setSandboxParamAuto(op, key, toAuto) {
    const sb = this._getSandbox(op);
    const sp = sb.specs.find((s) => s.key === key);
    if (!sp || sp.locked) return Promise.resolve(null);

    const cur = sb.params[key];
    sb.dirty = true;
    sb.activePreset = null;
    sb.allAutoActive = false;

    if (toAuto) {
      cur.mode = 'auto';
      if (sp.controlType === 'enum') cur.value = 'auto';
      sb.edits[key] = null;
    } else {
      cur.mode = 'manual';
      if (sp.controlType === 'enum') {
        const nextVal = cur.value && cur.value !== 'auto' ? cur.value : (sp.options?.[1]?.value || 'adaptive');
        cur.value = nextVal;
        sb.edits[key] = nextVal;
      } else {
        sb.edits[key] = { value: Number(cur.value), unit: cur.unit || sp.unit };
      }
    }

    this._syncDraftFromSandbox(op, sb);
    this.render();
    return this._scheduleOpSandboxPreview(op, { immediate: true });
  }

  setSandboxAllAuto(op) {
    const sb = this._getSandbox(op);
    sb.dirty = true;
    sb.activePreset = null;
    sb.allAutoActive = true;
    for (const sp of sb.specs) {
      if (sp.locked) continue;
      if (!AUTO_STRIPPABLE_CUTTING_KEYS.has(sp.key)) continue;
      sb.params[sp.key].mode = 'auto';
      if (sp.controlType === 'enum') sb.params[sp.key].value = 'auto';
      sb.edits[sp.key] = null;
    }
    this._syncDraftFromSandbox(op, sb);
    this.render();
    return this._scheduleOpSandboxPreview(op, { immediate: true });
  }

  setSandboxParamValue(op, key, rawVal, unitOverride = null, { immediate = false, rerender = false } = {}) {
    const sb = this._getSandbox(op);
    const sp = sb.specs.find((s) => s.key === key);
    if (!sp || sp.locked) return Promise.resolve(null);

    const cur = sb.params[key];
    sb.dirty = true;
    sb.activePreset = null;
    sb.allAutoActive = false;

    if (sp.controlType === 'enum') {
      const val = String(rawVal || 'auto').trim().toLowerCase();
      cur.value = val;
      if (val === 'auto') {
        cur.mode = 'auto';
        sb.edits[key] = null;
      } else {
        cur.mode = 'manual';
        sb.edits[key] = val;
      }
    } else {
      const num = Number(rawVal);
      if (!Number.isFinite(num) || num <= 0) return Promise.resolve(null);
      const unit = unitOverride || cur.unit || sp.unit;
      cur.value = num;
      cur.unit = unit;
      cur.mode = 'manual';
      sb.edits[key] = { value: num, unit };
    }

    const draft = this._syncDraftFromSandbox(op, sb);
    if (rerender) {
      this.render();
    } else {
      const tunerEl = this.mountEl?.querySelector?.('.ph-tuner');
      if (tunerEl) {
        this._updateLiveTunerDom(tunerEl, op, draft);
        const row = tunerEl.querySelector(`[data-param-row="${key}"]`);
        if (row) {
          const badge = row.querySelector('.ph-param-origin');
          if (badge) {
            badge.className = `ph-recipe-origin ph-param-origin is-${cur.mode === 'auto' ? 'auto' : 'manual'}`;
            badge.textContent = cur.mode === 'auto' ? 'Auto' : 'Manual';
          }
          const autoBtn = row.querySelector('[data-action="tuner-toggle-param-auto"]');
          if (autoBtn) {
            const isAuto = cur.mode === 'auto';
            autoBtn.classList.toggle('is-active', isAuto);
            autoBtn.setAttribute('aria-pressed', isAuto ? 'true' : 'false');
          }
        }
        const applyBtn = tunerEl.querySelector('[data-action="apply-op"]');
        if (applyBtn) applyBtn.disabled = false;
      }
    }
    return this._scheduleOpSandboxPreview(op, { immediate });
  }

  _applyOpSandbox(op) {
    const sb = this._getSandbox(op);
    const editsMap = this._buildEditsMapFromSandbox(sb);
    const currentSource = this.getCurrentSource?.() || '';

    if (typeof this.onApplySourceEdit === 'function' && currentSource && Object.keys(editsMap).length > 0) {
      const candidateSource =
        sb.candidateSource ||
        applyOperationParamEditsInSource(currentSource, op.source_line, editsMap, {
          opKind: op.op_kind,
        }).source;
      const stepLabel = formatStepCode(op.setup_index || 1, op.step_index || 1);
      const toastMsg = sb.allAutoActive
        ? `Switched ${op.op_kind.replace(/_/g, ' ')} (${stepLabel}) to Auto (Ctrl+Z to undo)`
        : `Applied parameters to ${op.op_kind.replace(/_/g, ' ')} (${stepLabel}) (Ctrl+Z to undo)`;
      this.onApplySourceEdit({ candidateSource, toastMsg, op });
      return;
    }

    // Backward-compatible fallback for callers only wiring onApplyPatch
    this._applySingleOp(op);
  }

  toggleOpCard(idx) {
    if (!Number.isInteger(idx) || !this.report?.ops?.[idx]) return;
    if (this.selectedOpIdx === idx) {
      // Collapse: do NOT scroll editor
      this.selectedOpIdx = -1;
      this.render();
      return;
    }
    this.selectedOpIdx = idx;
    const op = this.report.ops[idx];
    this.render();
    // Auto-scroll and visually highlight the expanded operation's line in editor
    this.onSelectStep(op.setup_index, op.step_index, op.source_line, {
      expand: true,
      scrollToLine: true,
    });
    this._ensureOpAutoBenchmark(op);
  }

  _applySingleOp(op) {
    const draft = this._getDraft(op);
    const updates = [];
    if (op.editable_fields?.speed_key) {
      updates.push({
        key: op.editable_fields.speed_key,
        value: draft.speed,
        unit: op.speed.prog_unit,
      });
    }
    if (op.editable_fields?.feed_key) {
      updates.push({
        key: op.editable_fields.feed_key,
        value: draft.feed,
        unit: op.feed.prog_unit,
      });
    }
    if (op.editable_fields?.doc_key && op.doc && draft.doc !== null) {
      updates.push({
        key: op.editable_fields.doc_key,
        value: draft.doc,
        unit: op.doc.prog_unit,
      });
    }
    this.onApplyPatch(
      [{ source_line: op.source_line, op_kind: op.op_kind, updates }],
      `Updated ${op.op_kind} (${formatStepCode(op.setup_index || 1, op.step_index || 1)})`
    );
  }

  _autoTuneAll(profile) {
    const ops = this.report?.ops || [];
    if (!ops.length) return;
    const targetOps = ops.filter((o) => o.overall_status !== 'optimal');
    const list = targetOps.length > 0 ? targetOps : ops;
    const patches = list.map((op) => {
      const preset = op.presets?.[profile] || op.presets?.balanced;
      if (!preset) return null;
      const updates = [];
      if (op.editable_fields?.speed_key) {
        updates.push({
          key: op.editable_fields.speed_key,
          value: preset.speed,
          unit: preset.speed_unit || op.speed.prog_unit,
        });
      }
      if (op.editable_fields?.feed_key) {
        updates.push({
          key: op.editable_fields.feed_key,
          value: preset.feed,
          unit: preset.feed_unit || op.feed.prog_unit,
        });
      }
      if (op.editable_fields?.doc_key && preset.doc !== null && preset.doc !== undefined) {
        updates.push({
          key: op.editable_fields.doc_key,
          value: preset.doc,
          unit: preset.doc_unit || op.doc?.prog_unit || 'mm',
        });
      }
      return { source_line: op.source_line, op_kind: op.op_kind, updates };
    }).filter(Boolean);

    const label = profile.charAt(0).toUpperCase() + profile.slice(1);
    const scope = targetOps.length > 0 ? `${targetOps.length} out-of-band op${targetOps.length === 1 ? '' : 's'}` : `all ${ops.length} ops`;
    this.onApplyPatch(patches, `Auto-tuned ${scope} → ${label}`);
  }

  _renderAutoBenchmarkHtml(op) {
    const auditOp = this._findAuditOpForHealthOp(op);
    const source = this.getCurrentSource?.() || '';
    const removableKeys = auditOp ? getRemovableCuttingKeysForOp(auditOp, source) : [];
    if (removableKeys.length === 0) return '';

    const cacheKey = this._benchmarkCacheKey(op);
    const entry = this._opAutoBenchmarkCache.get(cacheKey);
    if (!entry) return '';

    if (entry.loading) {
      return `<div class="ph-auto-bench is-loading">vs. All Auto: evaluating…</div>`;
    }
    if (entry.error || !entry.comparison) return '';

    const cmp = entry.comparison;
    if (cmp.matchesCurrent) {
      return `<div class="ph-auto-bench is-match">vs. All Auto: <strong>Matches Auto</strong></div>`;
    }

    const timeStr = cmp.opCycleAfterS !== null ? fmtTime(cmp.opCycleAfterS) : '—';
    const pct = cmp.opCycleDeltaPct !== null ? Math.round(cmp.opCycleDeltaPct) : null;
    const pctStr = pct !== null ? `${pct > 0 ? '+' : ''}${pct}%` : '';
    const pctCls = pct !== null ? (pct < -1 ? 'is-better' : pct > 1 ? 'is-slower' : 'is-neutral') : 'is-neutral';
    const statusLabel = cmp.statusAfter === 'optimal' ? 'Opt' : cmp.statusAfter === 'caution' ? 'Warn' : 'Risk';
    const metaBits = [pctStr, cmp.strategyAfter, statusLabel].filter(Boolean).join(' · ');

    return `
      <div class="ph-auto-bench">
        <span class="ph-auto-bench-lbl">vs. All Auto:</span>
        <strong class="ph-auto-bench-time">${escapeHtml(timeStr)}</strong>
        ${metaBits ? `<span class="ph-auto-bench-meta ${pctCls}">(${escapeHtml(metaBits)})</span>` : ''}
        <button type="button" class="ph-auto-bench-try" data-action="tuner-all-auto" title="Preview All Auto in sandbox">Try All Auto</button>
      </div>
    `;
  }

  _renderSandboxComparisonHtml(op, sb, prev) {
    if (sb.loading) {
      return `<div class="ph-whatif-loading">Computing live What-If preview…</div>`;
    }
    if (sb.error) {
      return `<div class="ph-whatif-error">${escapeHtml(sb.error)}</div>`;
    }

    const cmp = sb.comparison;
    if (sb.dirty && cmp) {
      const opPct = cmp.opCycleDeltaPct !== null ? Math.round(cmp.opCycleDeltaPct) : 0;
      const opPctCls = opPct < -1 ? 'is-better' : opPct > 1 ? 'is-slower' : 'is-neutral';
      const opPctStr = `${opPct > 0 ? '+' : ''}${opPct}%`;

      const progPct = cmp.totalCycleDeltaPct !== null ? Math.round(cmp.totalCycleDeltaPct) : null;
      const progDeltaStr =
        cmp.totalCycleBeforeS !== null && cmp.totalCycleAfterS !== null && progPct !== null
          ? `Program: ${fmtTime(cmp.totalCycleBeforeS)} → ${fmtTime(cmp.totalCycleAfterS)} (${progPct > 0 ? '+' : ''}${progPct}%)`
          : '';

      const stratLine = [
        cmp.strategyAfter || '—',
        Number.isInteger(cmp.zLevelsAfter) && cmp.zLevelsAfter > 0
          ? `${cmp.zLevelsAfter} ${cmp.zLevelsAfter === 1 ? 'Z-level' : 'Z-levels'}`
          : '',
      ]
        .filter(Boolean)
        .join(' · ');

      const stLabel = (s) => (s === 'optimal' ? 'Opt' : s === 'caution' ? 'Warn' : 'Risk');
      const loadVal = cmp.loadAfterPct !== null ? `${cmp.loadAfterPct.toFixed(1)}%` : '—';
      const loadCls =
        cmp.loadAfterPct !== null
          ? (cmp.loadAfterPct > 90 ? 'is-risk' : cmp.loadAfterPct > 70 ? 'is-caution' : 'is-optimal')
          : '';
      const deflVal = cmp.deflAfterUm !== null ? `${cmp.deflAfterUm.toFixed(1)} µm` : '—';
      const deflCls = cmp.deflAfterUm !== null ? deflectionClassFor(op, cmp.deflAfterUm) : '';
      const mrrVal = cmp.mrrAfter !== null ? `${cmp.mrrAfter.toFixed(1)} cm³/min` : '—';

      return `
        <div class="ph-whatif-strip${cmp.statusWorsened ? ' is-worsened' : cmp.statusImproved ? ' is-improved' : ''}">
          <div class="ph-whatif-top">
            <div class="ph-whatif-time">
              <span class="ph-prev-lbl">Op Cycle Time</span>
              <div class="ph-whatif-time-row">
                <span class="ph-whatif-ba">${escapeHtml(fmtTime(cmp.opCycleBeforeS))} → <strong>${escapeHtml(fmtTime(cmp.opCycleAfterS))}</strong></span>
                <span class="ad-aa-delta-pill ${opPctCls}">${escapeHtml(opPctStr)}</span>
              </div>
              ${progDeltaStr ? `<span class="ph-whatif-prog">${escapeHtml(progDeltaStr)}</span>` : ''}
            </div>
            <div class="ph-whatif-strategy">
              <span class="ph-prev-lbl">Strategy &amp; Levels</span>
              <span class="ph-whatif-strat-val${cmp.rctActiveAfter ? ' is-rct' : ''}">${escapeHtml(stratLine)}</span>
            </div>
            <div class="ph-whatif-status-box">
              <span class="ph-prev-lbl">Status</span>
              <div class="ph-whatif-status-row">
                <span class="ph-pill is-${cmp.statusBefore}">${escapeHtml(stLabel(cmp.statusBefore))}</span>
                <span class="ph-whatif-arrow">→</span>
                <span class="ph-pill is-${cmp.statusAfter}">${escapeHtml(stLabel(cmp.statusAfter))}</span>
                ${cmp.statusWorsened ? `<span class="ph-whatif-warn-tag">⚠ Worsened</span>` : ''}
              </div>
            </div>
          </div>
          <div class="ph-whatif-kpis">
            <div class="ph-prev-kpi">
              <span class="ph-prev-lbl">Spindle Load</span>
              <span class="ph-prev-val ${loadCls}" data-prev="load">${escapeHtml(loadVal)}</span>
            </div>
            <div class="ph-prev-kpi">
              <span class="ph-prev-lbl">Deflection</span>
              <span class="ph-prev-val ${deflCls}" data-prev="defl">${escapeHtml(deflVal)}</span>
            </div>
            <div class="ph-prev-kpi">
              <span class="ph-prev-lbl">MRR</span>
              <span class="ph-prev-val" data-prev="mrr">${escapeHtml(mrrVal)}</span>
            </div>
            <div class="ph-prev-kpi">
              <span class="ph-prev-lbl">Step Time</span>
              <span class="ph-prev-val" data-prev="time">${escapeHtml(fmtTime(cmp.opCycleAfterS))}</span>
            </div>
          </div>
        </div>
      `;
    }

    const loadCls = prev.predLoadPct > 90 ? 'is-risk' : prev.predLoadPct > 70 ? 'is-caution' : 'is-optimal';
    const deflCls = deflectionClassFor(op, prev.predDeflUm);
    const stressCls =
      prev.predStressPct !== null
        ? prev.predStressPct > 100
          ? 'is-risk'
          : prev.predStressPct > 85
            ? 'is-caution'
            : 'is-optimal'
        : '';
    const stressKpiHtml =
      prev.predStressPct !== null && prev.predStressMpa !== null
        ? `
        <div class="ph-prev-kpi">
          <span class="ph-prev-lbl">Core Stress</span>
          <span class="ph-prev-val ${stressCls}" data-prev="stress">${prev.predStressPct.toFixed(0)}% limit (${Math.round(prev.predStressMpa)} MPa)</span>
        </div>`
        : '';
    const forceKpiHtml =
      prev.predPeakForceN !== null
        ? `
        <div class="ph-prev-kpi">
          <span class="ph-prev-lbl">Peak Force (N)</span>
          <span class="ph-prev-val" data-prev="force">${Math.round(prev.predPeakForceN)} N</span>
        </div>`
        : '';

    return `
      <div class="ph-preview-strip" data-el="live-preview">
        <div class="ph-prev-kpi">
          <span class="ph-prev-lbl">Predicted Load</span>
          <span class="ph-prev-val ${loadCls}" data-prev="load">${prev.predLoadPct.toFixed(1)}%</span>
        </div>
        <div class="ph-prev-kpi">
          <span class="ph-prev-lbl">Deflection</span>
          <span class="ph-prev-val ${deflCls}" data-prev="defl">${prev.predDeflUm.toFixed(1)} µm</span>
        </div>${stressKpiHtml}${forceKpiHtml}
        <div class="ph-prev-kpi">
          <span class="ph-prev-lbl">MRR</span>
          <span class="ph-prev-val" data-prev="mrr">${prev.predMrr.toFixed(1)} cm³/min</span>
        </div>
        <div class="ph-prev-kpi">
          <span class="ph-prev-lbl">Step Time</span>
          <span class="ph-prev-val" data-prev="time">${escapeHtml(fmtTime(prev.predCycleS))}</span>
        </div>
      </div>
    `;
  }

  _updateAutoBenchmarkDom(tunerEl, op) {
    const slot = tunerEl?.querySelector?.('[data-el="auto-benchmark"]');
    if (!slot) return;
    slot.innerHTML = this._renderAutoBenchmarkHtml(op);
    slot.querySelector('[data-action="tuner-all-auto"]')?.addEventListener('click', () => {
      this.setSandboxAllAuto(op);
    });
  }

  _updateSandboxComparisonDom(tunerEl, op, sb) {
    const slot = tunerEl?.querySelector?.('[data-el="whatif-comparison"]');
    if (!slot) return;
    const draft = this._syncDraftFromSandbox(op, sb);
    const prev = computeLivePreview(op, draft);
    slot.innerHTML = this._renderSandboxComparisonHtml(op, sb, prev);
    const resetBtn = tunerEl.querySelector('[data-action="reset-draft"]');
    if (resetBtn) resetBtn.disabled = !sb.dirty;
    const applyBtn = tunerEl.querySelector('[data-action="apply-op"]');
    if (applyBtn) applyBtn.disabled = !sb.dirty || sb.loading;
  }

  _renderTuner(op, idx) {
    const sb = this._getSandbox(op);
    const draft = this._syncDraftFromSandbox(op, sb);
    const prev = computeLivePreview(op, draft);

    const spdExtra = prev.predVc !== null
      ? (op.speed.prog_unit === 'rpm'
          ? `Surface speed Vc ≈ ${prev.predVc.toFixed(1)} m/min`
          : `Spindle speed ≈ ${Math.round(prev.predRpm || 0)} rpm`)
      : (op.speed.secondary_text || '');
    const feedExtra = prev.predFz !== null
      ? `Chip load fz ≈ ${prev.predFz.toFixed(4)} mm/tooth`
      : (op.feed.secondary_text || '');
    const docExtra = op.doc?.secondary_text || '';

    const renderParamControlRow = (sp) => {
      const st = sb.params[sp.key] || { mode: sp.mode, value: sp.value, unit: sp.unit };
      const isAuto = st.mode === 'auto';
      const originCode = isAuto ? 'auto' : st.mode === 'default' ? 'default' : 'manual';
      const originLabel = isAuto ? 'Auto' : st.mode === 'default' ? 'Default' : 'Manual';

      let optHtml = '';
      let sliderHtml = '';
      let statusPillHtml = '';
      let extraInfo = '';

      if (sp.gauge && sp.gaugeField) {
        const g = sp.gauge;
        const optMin = sp.gaugeField === 'feed' ? prev.dynFeedOptMin : g.opt_min;
        const optMax = sp.gaugeField === 'feed' ? prev.dynFeedOptMax : g.opt_max;
        const status =
          sp.gaugeField === 'speed' ? prev.spdStatus : sp.gaugeField === 'feed' ? prev.feedStatus : prev.docStatus;
        const sMin = Math.min(g.scale_min, optMin * 0.4, Number(st.value) * 0.85);
        const sMax = Math.max(g.scale_max, optMax * 1.65, Number(st.value) * 1.15);
        const step = stepSizeForUnit(g.prog_unit, optMax);
        const grad = buildSliderGradient(sMin, sMax, optMin, optMax);
        const optTxt = `${fmtParamValue(optMin, g.prog_unit)}–${fmtParamValue(optMax, g.prog_unit)} ${g.prog_unit}`;

        optHtml = `<span class="ph-tuner-opt">opt ${escapeHtml(optTxt)}</span>`;
        statusPillHtml = `<span class="ph-pill is-${status}" data-live-status="${sp.gaugeField}">${escapeHtml(gaugeStatusLabel(status))}</span>`;
        if (!sp.locked) {
          sliderHtml = `
            <div class="ph-slider-wrap">
              <input type="range" class="ph-range" data-range-field="${sp.gaugeField}" data-param-key="${escapeHtml(sp.key)}"
                min="${sMin.toFixed(4)}" max="${sMax.toFixed(4)}" step="${step}" value="${Number(st.value) || g.prog_value}"
                style="background:${grad};" />
            </div>
          `;
        }
        extraInfo = sp.gaugeField === 'speed' ? spdExtra : sp.gaugeField === 'feed' ? feedExtra : docExtra;
      }

      let controlHtml = '';
      if (sp.locked) {
        controlHtml = `<span class="ph-locked-val">${escapeHtml(fmtParamValue(st.value, sp.unit))} ${escapeHtml(sp.unit)} (pitch-locked)</span>`;
      } else if (sp.controlType === 'enum') {
        controlHtml = `
          <select class="ph-param-select" data-param-select="${escapeHtml(sp.key)}" aria-label="${escapeHtml(sp.label)}">
            ${(sp.options || [])
              .map(
                (o) =>
                  `<option value="${escapeHtml(o.value)}"${String(st.value) === String(o.value) ? ' selected' : ''}>${escapeHtml(o.label)}</option>`
              )
              .join('')}
          </select>
        `;
      } else {
        const curUnit = st.unit || sp.unit;
        const unitEl =
          Array.isArray(sp.altUnits) && sp.altUnits.length > 1
            ? `<select class="ph-unit-select" data-param-unit="${escapeHtml(sp.key)}" aria-label="${escapeHtml(sp.label)} unit">
                 ${sp.altUnits.map((u) => `<option value="${escapeHtml(u)}"${curUnit === u ? ' selected' : ''}>${escapeHtml(u)}</option>`).join('')}
               </select>`
            : `<span class="ph-unit-tag">${escapeHtml(curUnit)}</span>`;
        controlHtml = `
          <input type="number" class="ph-num-input${isAuto ? ' is-auto-mode' : ''}" data-param-num="${escapeHtml(sp.key)}"${sp.gaugeField ? ` data-num-field="${sp.gaugeField}"` : ''}
            value="${escapeHtml(fmtParamValue(st.value, curUnit))}" min="${sp.min ?? 0.01}" max="${sp.max ?? 99999}" step="${sp.step ?? 0.1}" />
          ${unitEl}
        `;
      }

      const autoToggleHtml =
        !sp.locked && AUTO_STRIPPABLE_CUTTING_KEYS.has(sp.key)
          ? `<button type="button" class="ph-param-auto-btn${isAuto ? ' is-active' : ''}" data-action="tuner-toggle-param-auto" data-param-key="${escapeHtml(sp.key)}" aria-pressed="${isAuto ? 'true' : 'false'}" title="${isAuto ? `Currently Auto (${escapeHtml(sp.resolvedHint || '')}) — click to set manual override` : `Switch ${escapeHtml(sp.label)} to Auto`}">Auto</button>`
          : '';

      return `
        <div class="ph-tuner-row${isAuto ? ' is-param-auto' : ''}" data-param-row="${escapeHtml(sp.key)}"${sp.gaugeField ? ` data-tuner-field="${sp.gaugeField}"` : ''}>
          <div class="ph-tuner-row-head">
            <div class="ph-tuner-lbl-wrap">
              <span class="ph-tuner-lbl">${escapeHtml(sp.label)}</span>
              <span class="ph-recipe-origin ph-param-origin is-${originCode}">${escapeHtml(originLabel)}</span>
              ${optHtml}
            </div>
            <div class="ph-tuner-input-wrap">
              ${statusPillHtml}
              ${controlHtml}
              ${autoToggleHtml}
            </div>
          </div>
          ${sliderHtml}
          ${extraInfo ? `<div class="ph-tuner-sub" data-live-sub="${sp.gaugeField}">${escapeHtml(extraInfo)}</div>` : ''}
        </div>
      `;
    };

    const benchHtml = this._renderAutoBenchmarkHtml(op);
    const comparisonHtml = this._renderSandboxComparisonHtml(op, sb, prev);

    return `
      <div class="ph-tuner" data-tuner-op-idx="${idx}">
        <div class="ph-tuner-top">
          <div class="ph-presets-bar">
            <span class="ph-presets-lbl">Presets:</span>
            ${['safe', 'balanced', 'fast']
              .map(
                (p) =>
                  `<button type="button" class="ph-preset-btn ${sb.activePreset === p ? 'active' : ''}" data-action="preset" data-preset="${p}">${p.charAt(0).toUpperCase() + p.slice(1)}</button>`
              )
              .join('')}
            <button type="button" class="ph-preset-btn ph-all-auto-btn${sb.allAutoActive ? ' active' : ''}" data-action="tuner-all-auto" title="Switch all cutting parameters on this operation to Auto in sandbox">All Auto</button>
          </div>
          <div class="ph-tuner-actions">
            <button type="button" class="btn ph-btn-sm" data-action="reset-draft" ${sb.dirty ? '' : 'disabled'}>Reset</button>
            <button type="button" class="btn btn-primary ph-btn-sm" data-action="apply-op" ${sb.dirty && !sb.loading ? '' : 'disabled'}>Apply</button>
          </div>
        </div>

        <div class="ph-auto-bench-slot" data-el="auto-benchmark">${benchHtml}</div>

        <div class="ph-tuner-sliders ph-tuner-params">
          ${sb.specs.map(renderParamControlRow).join('')}
        </div>

        <div class="ph-whatif-slot" data-el="whatif-comparison">${comparisonHtml}</div>
      </div>
    `;
  }

  _renderAutoAllPreviewPanel() {
    if (!this.autoAllOpen) return '';

    const setups = this._getAvailableSetups();
    const activeSetupIdx = this._getActiveSetupIndex();
    const showScopeSelector = setups.length > 1;
    const preview = this.autoAllPreview;
    const impact = preview?.impact || null;
    const stripRes = preview?.stripResult || null;

    let bodyHtml = '';
    if (this.autoAllLoading) {
      bodyHtml = `<div class="ad-aa-status">Computing live impact preview…</div>`;
    } else if (this.autoAllError) {
      bodyHtml = `<div class="ad-aa-status is-error">${escapeHtml(this.autoAllError)}</div>`;
    } else if (impact) {
      const nParams = impact.removedCount;
      const mOps = impact.opCount;
      const keptFin = impact.skippedFinishingOpCount;

      if (nParams === 0) {
        const reason =
          keptFin > 0 && this.autoAllKeepFinishing
            ? `All ${keptFin} manual ${keptFin === 1 ? 'operation' : 'operations'} in scope ${keptFin === 1 ? 'is a finishing cut' : 'are finishing cuts'} (uncheck "Keep finishing overrides" to include).`
            : 'No inline cutting overrides to switch in this scope.';
        bodyHtml = `<div class="ad-aa-empty">${escapeHtml(reason)}</div>`;
      } else {
        const countLine = `Switching ${nParams} ${nParams === 1 ? 'parameter' : 'parameters'} across ${mOps} ${mOps === 1 ? 'operation' : 'operations'} to Auto`;
        const keptNote =
          this.autoAllKeepFinishing && keptFin > 0
            ? ` · ${keptFin} finishing ${keptFin === 1 ? 'op' : 'ops'} preserved`
            : '';

        let cycleHtml = '—';
        if (impact.cycleBeforeS !== null && impact.cycleAfterS !== null) {
          const pct = impact.cycleDeltaPct !== null ? Math.round(impact.cycleDeltaPct) : 0;
          const pctCls = pct < -1 ? 'is-better' : pct > 1 ? 'is-slower' : 'is-neutral';
          const pctTxt = `${pct > 0 ? '+' : ''}${pct}%`;
          cycleHtml = `
            <span class="ad-aa-before-after">${escapeHtml(fmtTime(impact.cycleBeforeS))} → <strong>${escapeHtml(fmtTime(impact.cycleAfterS))}</strong></span>
            <span class="ad-aa-delta-pill ${pctCls}">${escapeHtml(pctTxt)}</span>
          `;
        }

        const hb = impact.healthBefore;
        const ha = impact.healthAfter;
        const fmtHealth = (h) => `${h.opt} Opt / ${h.warn} Warn / ${h.risk} Risk`;
        const regBits = [];
        if (impact.riskDelta > 0) regBits.push(`+${impact.riskDelta} Risk`);
        if (impact.warnDelta > 0) regBits.push(`+${impact.warnDelta} Warn`);
        if (impact.newErrorCount > 0) {
          regBits.push(`+${impact.newErrorCount} ${impact.newErrorCount === 1 ? 'Error' : 'Errors'}`);
        }

        const upgradesHtml =
          impact.strategyUpgrades && impact.strategyUpgrades.length > 0
            ? `
              <div class="ad-aa-upgrades">
                <span class="ad-aa-metric-lbl">Strategy upgrades</span>
                <div class="ad-aa-upgrade-list">
                  ${impact.strategyUpgrades
                    .map((u) => `<span class="ad-aa-upgrade-pill">${escapeHtml(u.label)}</span>`)
                    .join('')}
                </div>
              </div>
            `
            : '';

        bodyHtml = `
          <div class="ad-aa-summary">
            <span class="ad-aa-count">${escapeHtml(countLine)}</span>
            ${keptNote ? `<span class="ad-aa-kept">${escapeHtml(keptNote)}</span>` : ''}
          </div>
          <div class="ad-aa-metrics">
            <div class="ad-aa-metric">
              <span class="ad-aa-metric-lbl">Cycle Time</span>
              <div class="ad-aa-metric-val">${cycleHtml}</div>
            </div>
            <div class="ad-aa-metric${impact.hasHealthRegression ? ' is-regression-warn' : ''}">
              <span class="ad-aa-metric-lbl">Process Health</span>
              <div class="ad-aa-metric-val ad-aa-health-row">
                <span class="ad-aa-before-after">${escapeHtml(fmtHealth(hb))} → <strong>${escapeHtml(fmtHealth(ha))}</strong></span>
                ${
                  impact.hasHealthRegression && regBits.length > 0
                    ? `<span class="ad-aa-regression-badge">⚠ ${escapeHtml(regBits.join(' · '))}</span>`
                    : ''
                }
              </div>
            </div>
          </div>
          ${upgradesHtml}
        `;
      }
    }

    const canApply = !this.autoAllLoading && !this.autoAllError && Boolean(stripRes?.changed);

    return `
      <div class="ad-auto-all-panel" data-el="ad-auto-all-panel">
        <div class="ad-aa-head">
          <span class="ad-aa-title">Auto All — Live Impact Preview</span>
          <div class="ad-aa-controls">
            <label class="ad-aa-check" title="Preserve manual cutting parameters on finishing operations">
              <input type="checkbox" data-action="ad-aa-toggle-finishing" ${this.autoAllKeepFinishing ? 'checked' : ''} />
              <span>Keep finishing overrides</span>
            </label>
            ${
              showScopeSelector
                ? `
                  <select class="ad-aa-scope" data-action="ad-aa-scope" aria-label="Auto All Setup Scope">
                    <option value="all"${this.autoAllScope === 'all' ? ' selected' : ''}>All Setups (${setups.length})</option>
                    ${setups
                      .map((s) => {
                        const isActive = s.index === activeSetupIdx;
                        const lbl = `Setup ${s.index}${s.title ? ` · ${s.title}` : ''}${isActive ? ' (Active)' : ''}`;
                        const sel = String(this.autoAllScope) === String(s.index) ? ' selected' : '';
                        return `<option value="${s.index}"${sel}>${escapeHtml(lbl)}</option>`;
                      })
                      .join('')}
                  </select>
                `
                : ''
            }
          </div>
        </div>
        <div class="ad-aa-body">
          ${bodyHtml}
        </div>
        <div class="ad-aa-footer">
          <span class="ad-aa-undo-hint">Single undoable edit (Ctrl+Z)</span>
          <div class="ad-aa-footer-btns">
            <button type="button" class="ad-clean-btn" data-action="ad-aa-cancel">Cancel</button>
            <button type="button" class="btn btn-primary ad-aa-apply-btn" data-action="ad-aa-apply" ${canApply ? '' : 'disabled'}>Apply Auto All</button>
          </div>
        </div>
      </div>
    `;
  }

  _findHealthOpForAuditOp(auditOp) {
    const healthOps = Array.isArray(this.report?.ops) ? this.report.ops : [];
    if (!auditOp || healthOps.length === 0) return null;
    const targetContour = getHealthOpContourName(auditOp);
    if (Number.isInteger(auditOp.source_line) && auditOp.source_line > 0) {
      if (targetContour) {
        const exactContour = healthOps.find(
          (h) =>
            h.source_line === auditOp.source_line &&
            (!h.op_kind || !auditOp.op_kind || h.op_kind === auditOp.op_kind) &&
            getHealthOpContourName(h) === targetContour
        );
        if (exactContour) return exactContour;
      }
      if (Number.isInteger(auditOp.op_index) && auditOp.op_index > 0) {
        const exactIdx = healthOps.find(
          (h) =>
            h.source_line === auditOp.source_line &&
            (!h.op_kind || !auditOp.op_kind || h.op_kind === auditOp.op_kind) &&
            h.op_index === auditOp.op_index
        );
        if (exactIdx) return exactIdx;
      }
      const exact = healthOps.find(
        (h) =>
          h.source_line === auditOp.source_line &&
          (!h.op_kind || !auditOp.op_kind || h.op_kind === auditOp.op_kind)
      );
      if (exact) return exact;
    }
    return (
      healthOps.find(
        (h) =>
          (h.setup_index || 1) === (auditOp.setup_index || 1) &&
          (h.step_index || 1) === (auditOp.step_index || 1) &&
          (h.op_index || 1) === (auditOp.op_index || 1) &&
          (!h.op_kind || !auditOp.op_kind || h.op_kind === auditOp.op_kind)
      ) || null
    );
  }

  _renderAllAutoSummaryTable(auditOps) {
    if (!Array.isArray(auditOps) || auditOps.length === 0) return '';

    const rowsHtml = auditOps
      .map((op) => {
        const healthOp = this._findHealthOpForAuditOp(op);
        const recipe = resolveOperationRecipe(healthOp, op);
        const paramVals = [];
        const tooltipParts = [];
        const seenKeys = new Set();

        for (const p of recipe?.params || []) {
          if (!p?.key || seenKeys.has(p.key)) continue;
          seenKeys.add(p.key);
          const formatted = formatEffectiveParamValue(p.value, p.effectiveValue);
          if (!formatted) continue;
          paramVals.push(formatted);
          tooltipParts.push(`${p.label || p.key}: ${formatted}`);
        }

        for (const a of op?.auto_applied || []) {
          if (!a?.key || a.key === 'strategy' || seenKeys.has(a.key)) continue;
          const v = String(a.value || '').trim();
          if (!v) continue;
          seenKeys.add(a.key);
          const lbl = RECIPE_PARAM_LABELS[a.key] || a.key;
          paramVals.push(a.key === 'entry' || a.key === 'coolant' ? v : `${a.key === 'peck' ? 'peck ' : ''}${v}`);
          tooltipParts.push(`${lbl}: ${v}`);
        }

        const hasLine = Number.isInteger(op.source_line) && op.source_line > 0;
        const opLabel = `${hasLine ? `L${op.source_line} · ` : ''}${op.op_kind || 'op'}`;
        const opCellHtml = hasLine
          ? `<button type="button" class="ad-line-btn" data-action="ad-jump-line" data-line="${op.source_line}" title="Jump to line ${op.source_line}">${escapeHtml(opLabel)}</button>`
          : `<span class="ad-op-label">${escapeHtml(opLabel)}</span>`;
        const zLevelsHtml =
          Number.isInteger(recipe?.zLevels) && recipe.zLevels > 0
            ? `<span class="ph-recipe-zlevels">${recipe.zLevels} ${recipe.zLevels === 1 ? 'Z-level' : 'Z-levels'}</span>`
            : '';
        const paramsText = paramVals.length > 0 ? paramVals.join(' · ') : '—';
        const rowTitle = tooltipParts.join(' · ');

        return `
          <tr${rowTitle ? ` title="${escapeHtml(rowTitle)}"` : ''}>
            <td class="ad-cell-op">
              ${opCellHtml}
              ${op.tool_name ? `<span class="ad-op-group-tool">${escapeHtml(op.tool_name)}</span>` : ''}
            </td>
            <td class="ad-cell-strategy">
              <div class="ad-strat-cell">
                <span class="ph-recipe-strategy${recipe?.rctActive ? ' is-rct' : ''}">${escapeHtml(recipe?.strategy || 'Auto')}</span>
                ${zLevelsHtml}
              </div>
            </td>
            <td class="ad-cell-params">${escapeHtml(paramsText)}</td>
          </tr>
        `;
      })
      .join('');

    return `
      <div class="ad-table-wrap">
        <table class="ad-table ad-auto-summary-table">
          <thead>
            <tr>
              <th>Line / Op</th>
              <th>Strategy</th>
              <th>Auto-Applied Parameters</th>
            </tr>
          </thead>
          <tbody>
            ${rowsHtml}
          </tbody>
        </table>
      </div>
    `;
  }

  _renderAutoDefaultsCard(audit) {
    const currentSource = this.getCurrentSource?.() || '';
    if (!shouldShowAutoDefaultsCard(audit, currentSource)) return '';

    const auditOps = getAuditOps(audit);
    const cleanableByLine = getCleanableKeysByLine(audit);
    const removableCount = countRemovableSameOpParams(audit);
    const redundantCount = auditOps.length > 0 ? removableCount : (Number(audit.redundant_count) || 0);
    const removableCuttingCount = countAllRemovableCuttingParams(audit, currentSource);
    const tunedCount =
      (Number(audit.conservative_count) || 0) +
      (Number(audit.aggressive_count) || 0) +
      (Number(audit.custom_count) || 0);
    const suggestions = Array.isArray(audit.step_suggestions) ? audit.step_suggestions : [];

    const opGroups = [];
    for (const op of auditOps) {
      const diffs = (op?.explicit_diffs || []).filter((d) => d && d.key);
      const removableKeys = getRemovableCuttingKeysForOp(op, currentSource);
      const syntheticDiffs = [];
      if (removableKeys.includes('strategy') && !diffs.some((d) => d.key === 'strategy')) {
        let userStrat = '';
        if (currentSource && Number.isInteger(op.source_line) && op.source_line > 0) {
          const blk = findOpBlockForLine(currentSource, op.source_line, {
            opKind: op.op_kind || null,
            allowDefaults: false,
          });
          if (blk) {
            const sp = scanTopLevelBlockParams(currentSource, blk.openIdx, blk.closeIdx).find(
              (p) => p.key === 'strategy'
            );
            if (sp) userStrat = currentSource.slice(sp.valStart, sp.valEnd).trim();
          }
        }
        syntheticDiffs.push({
          key: 'strategy',
          user_value: userStrat || 'manual',
          auto_value: op.resolved_recipe?.strategy || 'Auto',
          delta_pct: null,
          verdict: 'custom',
          source_origin: 'op',
          inline_removable: true,
          cleanable: false,
          reason: 'Explicit manual strategy override on operation',
        });
      }
      const allDiffs = [...diffs, ...syntheticDiffs];
      if (allDiffs.length === 0 && removableKeys.length === 0) continue;
      opGroups.push({ op, diffs: allDiffs, removableKeys, finishing: isOpFinishing(op) });
    }

    const isAllAuto = opGroups.length === 0 && suggestions.length === 0 && auditOps.length > 0;

    const summaryBits = [];
    if (!isAllAuto) {
      if (redundantCount > 0) {
        summaryBits.push(`${redundantCount} match Auto`);
      }
      if (tunedCount > 0) {
        summaryBits.push(`${tunedCount} tuned override${tunedCount === 1 ? '' : 's'}`);
      }
      if (summaryBits.length === 0 && suggestions.length > 0) {
        summaryBits.push(`${suggestions.length} boilerplate hint${suggestions.length === 1 ? '' : 's'}`);
      }
      if (summaryBits.length === 0 && removableCuttingCount > 0) {
        summaryBits.push(
          `${removableCuttingCount} inline cutting override${removableCuttingCount === 1 ? '' : 's'}`
        );
      }
      if (summaryBits.length === 0 && opGroups.length > 0) {
        const totalExplicit = opGroups.reduce((acc, g) => acc + g.diffs.length, 0);
        summaryBits.push(`${totalExplicit} explicit setting${totalExplicit === 1 ? '' : 's'}`);
      }
    }

    const allAutoLabel = `All ${auditOps.length} ${auditOps.length === 1 ? 'op' : 'ops'} using Auto ✓`;

    const bodyHtml = this.autoDefaultsExpanded
      ? `
        <div class="ad-panel-body">
          ${
            isAllAuto
              ? this._renderAllAutoSummaryTable(auditOps)
              : opGroups.length > 0
                ? `
                  <div class="ad-table-wrap">
                    <table class="ad-table">
                      <thead>
                        <tr>
                          <th>Line / Op</th>
                          <th>Param</th>
                          <th>Yours</th>
                          <th>Auto</th>
                          <th>Diff</th>
                          <th>Action</th>
                        </tr>
                      </thead>
                      <tbody>
                        ${opGroups
                          .map(({ op, diffs, removableKeys, finishing }) => {
                            const lineCleanableKeys = cleanableByLine.get(op.source_line)?.keys || [];
                            const opGroupRow =
                              removableKeys.length > 0
                                ? `
                                  <tr class="ad-op-group-row" data-ad-op-line="${op.source_line}">
                                    <td colspan="5" class="ad-op-group-cell">
                                      <button type="button" class="ad-line-btn" data-action="ad-jump-line" data-line="${op.source_line}" title="Jump to line ${op.source_line}">
                                        L${op.source_line} · ${escapeHtml(op.op_kind || 'op')}
                                      </button>
                                      ${op.tool_name ? `<span class="ad-op-group-tool">${escapeHtml(op.tool_name)}</span>` : ''}
                                      ${finishing ? `<span class="ad-finish-tag">Finish</span>` : ''}
                                    </td>
                                    <td class="ad-cell-act">
                                      <button type="button" class="ad-op-use-auto-btn" data-action="ad-op-use-auto" data-line="${op.source_line}" data-op-kind="${escapeHtml(op.op_kind || '')}" title="Switch ${removableKeys.length} inline cutting ${removableKeys.length === 1 ? 'override' : 'overrides'} (${escapeHtml(removableKeys.join(', '))}) on L${op.source_line} to Auto">Use Auto (${removableKeys.length})</button>
                                    </td>
                                  </tr>
                                `
                                : '';

                            const diffRows = diffs
                              .map((diff) => {
                                const isInlineOp =
                                  diff.inline_removable !== false &&
                                  (diff.inline_removable === true || diff.source_origin === 'op');
                                const isRowCleanable =
                                  isDiffCleanable(diff) && lineCleanableKeys.includes(diff.key);
                                const canOmit = canOmitExplicitDiff(diff, isRowCleanable);
                                const originNote =
                                  diff.source_origin === 'step_default'
                                    ? 'step default'
                                    : diff.source_origin === 'setup_default'
                                      ? 'setup default'
                                      : diff.source_origin === 'program_default'
                                        ? 'program default'
                                        : diff.key === 'comp_mode'
                                          ? 'kept'
                                          : isInlineOp
                                            ? 'kept'
                                            : 'inherited';
                                const vCls = `is-${diff.verdict || 'custom'}`;
                                return `
                                  <tr title="${escapeHtml(diff.reason || '')}">
                                    <td class="ad-cell-op">
                                      <button type="button" class="ad-line-btn" data-action="ad-jump-line" data-line="${op.source_line}" title="Jump to line ${op.source_line}">
                                        L${op.source_line} · ${escapeHtml(op.op_kind || 'op')}
                                      </button>
                                    </td>
                                    <td class="ad-cell-key">${escapeHtml(diff.key)}</td>
                                    <td class="ad-cell-val">${escapeHtml(diff.user_value || '—')}</td>
                                    <td class="ad-cell-auto">${escapeHtml(diff.auto_value || '—')}</td>
                                    <td class="ad-cell-diff">
                                      <span class="ad-verdict-pill ${vCls}">${escapeHtml(formatAutoDefaultDeltaCompact(diff))}</span>
                                    </td>
                                    <td class="ad-cell-act">
                                      ${
                                        canOmit
                                          ? `<button type="button" class="ad-use-auto-btn" data-action="ad-use-auto" data-line="${op.source_line}" data-key="${escapeHtml(diff.key)}" data-op-kind="${escapeHtml(op.op_kind || '')}" title="Omit ${escapeHtml(diff.key)} and use ClearNC Auto (${escapeHtml(diff.auto_value || '')})">Use Auto</button>`
                                          : `<span class="ad-origin-tag">${escapeHtml(originNote)}</span>`
                                      }
                                    </td>
                                  </tr>
                                `;
                              })
                              .join('');

                            return `${opGroupRow}${diffRows}`;
                          })
                          .join('')}
                      </tbody>
                    </table>
                  </div>
                `
                : ''
          }
          ${
            suggestions.length > 0
              ? `
                <div class="ad-suggestions">
                  ${suggestions
                    .map((s) => {
                      const msg = typeof s === 'string' ? s : s?.message || s?.text || '';
                      const firstLine = typeof s === 'object' && Array.isArray(s?.source_lines) && s.source_lines.length > 0
                        ? s.source_lines[0]
                        : null;
                      if (!msg) return '';
                      return `
                        <div class="ad-suggestion-item">
                          <span class="ad-suggestion-text">${escapeHtml(msg)}</span>
                          ${
                            firstLine
                              ? `<button type="button" class="ad-line-btn" data-action="ad-jump-line" data-line="${firstLine}">L${firstLine}</button>`
                              : ''
                          }
                        </div>
                      `;
                    })
                    .join('')}
                </div>
              `
              : ''
          }
        </div>
      `
      : '';

    return `
      <div class="ad-panel ${this.autoDefaultsExpanded ? 'is-expanded' : ''}${this.autoAllOpen ? ' has-auto-all-open' : ''}${isAllAuto ? ' is-all-auto' : ''}">
        <div class="ad-panel-head" data-action="ad-toggle" role="button" tabindex="0" aria-expanded="${this.autoDefaultsExpanded ? 'true' : 'false'}">
          <div class="ad-panel-head-left">
            <span class="ad-chevron">${this.autoDefaultsExpanded ? '▾' : '▸'}</span>
            <span class="ad-panel-title">Auto-Defaults</span>
            ${
              isAllAuto
                ? `<span class="ad-panel-summary ad-all-auto-pill">${escapeHtml(allAutoLabel)}</span>`
                : `<span class="ad-panel-summary">${escapeHtml(summaryBits.join(' · '))}</span>`
            }
          </div>
          <div class="ad-panel-head-actions">
            ${
              removableCount > 0
                ? `<button type="button" class="ad-clean-btn" data-action="ad-clean-redundant" title="Safely strip ${removableCount} redundant parameter${removableCount === 1 ? '' : 's'} matching ClearNC Auto (zero G-code change)">Clean Redundant</button>`
                : ''
            }
            ${
              removableCuttingCount > 0
                ? `<button type="button" class="ad-auto-all-btn${this.autoAllOpen ? ' is-active' : ''}" data-action="ad-open-auto-all" aria-expanded="${this.autoAllOpen ? 'true' : 'false'}" title="Preview switching inline cutting overrides to ClearNC Auto across the program">Auto All…</button>`
                : ''
            }
          </div>
        </div>
        ${this._renderAutoAllPreviewPanel()}
        ${bodyHtml}
      </div>
    `;
  }

  _renderHealthCountPills(stats) {
    if (!stats) return '';
    const bits = [];
    if (stats.optimalCount > 0) {
      bits.push(`<span class="ph-tree-stat is-optimal">${stats.optimalCount} Opt</span>`);
    }
    if (stats.cautionCount > 0) {
      bits.push(`<span class="ph-tree-stat is-caution">${stats.cautionCount} Warn</span>`);
    }
    if (stats.riskCount > 0) {
      bits.push(`<span class="ph-tree-stat is-risk">${stats.riskCount} Risk</span>`);
    }
    return bits.join('<span class="ph-dot-sep">·</span>');
  }

  _collectCollapsibleKeys(tree) {
    const keys = [];
    for (const su of tree?.setups || []) {
      keys.push(su.key);
      for (const sg of su.stages || []) {
        if (su.hasStages) keys.push(sg.key);
        for (const st of sg.steps || []) {
          keys.push(st.key);
        }
      }
    }
    return keys;
  }

  _expandAncestorsForOpIdx(tree, origIdx) {
    for (const su of tree?.setups || []) {
      for (const sg of su.stages || []) {
        for (const st of sg.steps || []) {
          if (st.ops.some((o) => o._origIdx === origIdx)) {
            this.collapsedGroups.delete(su.key);
            if (su.hasStages) this.collapsedGroups.delete(sg.key);
            this.collapsedGroups.delete(st.key);
            return;
          }
        }
      }
    }
  }

  _renderOpCard(op) {
    const idx = op._origIdx;
    const isSel = idx === this.selectedOpIdx;
    const normStatus = normalizeHealthStatus(op.overall_status);
    const stCls = `is-${normStatus}`;
    const loadChipCls = op.spindle_load_pct > 90 ? 'is-risk' : op.spindle_load_pct > 70 ? 'is-caution' : 'is-optimal';
    const deflChipCls = op.deflection_status ? `is-${op.deflection_status}` : deflectionClassFor(op, op.deflection_um);
    const hasCoreStress = typeof op.stress_utilization_pct === 'number' && typeof op.von_mises_stress_mpa === 'number';
    const stressChipCls = hasCoreStress
      ? op.stress_utilization_pct > 100
        ? 'is-risk'
        : op.stress_utilization_pct > 85
          ? 'is-caution'
          : 'is-optimal'
      : '';
    const stressChipHtml = hasCoreStress
      ? `<span class="ph-chip ${stressChipCls}" title="Core Stress: ${Math.round(op.von_mises_stress_mpa)} MPa (${op.stress_utilization_pct.toFixed(0)}% limit)">${op.stress_utilization_pct.toFixed(0)}% limit · ${Math.round(op.von_mises_stress_mpa)} MPa</span>`
      : '';
    const forceChipHtml =
      typeof op.peak_force_n === 'number' && op.peak_force_n > 0
        ? `<span class="ph-chip" title="Peak Force (N)">${Math.round(op.peak_force_n)} N</span>`
        : '';
    const reasonText = op._statusReason || getOperationStatusReason(op);
    const opCode = op.opCode || formatOpCode(op.setup_index || 1, op.step_index || 1, op.opSeqInStep || op.op_index || 1);
    const kindLabel = (op.op_kind || 'op').replace(/_/g, ' ');
    const contourName = getHealthOpContourName(op);
    const contourTagHtml = contourName
      ? `<span class="ph-op-contour" title="Target contour: ${escapeHtml(contourName)}">${escapeHtml(contourName)}</span>`
      : '';
    const auditOp = this._findAuditOpForHealthOp(op);
    const currentSource = this.getCurrentSource?.() || '';
    const recipe = resolveOperationRecipe(op, auditOp);
    const removableKeys = auditOp ? getRemovableCuttingKeysForOp(auditOp, currentSource) : [];
    const opUseAutoHtml =
      auditOp && removableKeys.length > 0
        ? `<button type="button" class="ad-op-use-auto-btn" data-action="ad-op-use-auto" data-line="${auditOp.source_line}" data-op-kind="${escapeHtml(auditOp.op_kind || op.op_kind || '')}" title="Switch ${removableKeys.length} inline cutting ${removableKeys.length === 1 ? 'override' : 'overrides'} (${escapeHtml(removableKeys.join(', '))}) to Auto">Use Auto (${removableKeys.length})</button>`
        : '';
    const recipeHtml = renderResolvedRecipeHtml(recipe, {
      compact: true,
      inlineActionHtml: opUseAutoHtml,
    });

    return `
      <div class="ph-op-card ${stCls} ${isSel ? 'is-expanded' : ''}" data-op-idx="${idx}">
        <div class="ph-op-header" data-action="toggle-op" data-op-idx="${idx}">
          <div class="ph-op-head-main">
            <div class="ph-op-title-row">
              <span class="ph-status-dot ${stCls}" title="${escapeHtml(overallStatusLabel(normStatus))}"></span>
              <span class="ph-op-code">${escapeHtml(opCode)}</span>
              <span class="ph-op-kind">${escapeHtml(kindLabel)}</span>
              ${contourTagHtml}
              <span class="ph-op-tool">${escapeHtml(op.tool_summary || op.tool_name || '')}</span>
              ${op.source_line ? `<span class="ph-op-line">L${op.source_line}</span>` : ''}
            </div>
            ${
              normStatus !== 'optimal' && reasonText
                ? `<div class="ph-op-reason ${stCls}" title="${escapeHtml(reasonText)}">${escapeHtml(reasonText)}</div>`
                : ''
            }
          </div>
          <div class="ph-op-metrics">
            <span class="ph-chip ${loadChipCls}" title="Spindle Load">${op.spindle_load_pct.toFixed(0)}% load</span>
            <span class="ph-chip ${deflChipCls}" title="Predicted Deflection">${op.deflection_um.toFixed(1)} µm</span>
            ${stressChipHtml}
            ${forceChipHtml}
            <span class="ph-chip" title="Estimated Operation Time">${escapeHtml(fmtTime(op.est_cycle_s))}</span>
            <span class="ph-chevron">${isSel ? '▾' : '▸'}</span>
          </div>
        </div>

        <div class="ph-bullets-grid" data-action="toggle-op" data-op-idx="${idx}">
          ${renderMiniBulletGauge('Speed', op.speed)}
          ${renderMiniBulletGauge('Feed', op.feed)}
          ${renderMiniBulletGauge(op.doc ? (op.doc.label === 'Axial Stepdown' ? 'Stepdown' : op.doc.label === 'Depth of Cut' ? 'DOC' : op.doc.label) : 'DOC', op.doc)}
        </div>

        ${recipeHtml}

        ${isSel ? this._renderTuner(op, idx) : ''}
      </div>
    `;
  }

  _renderStepGroup(st) {
    const isCollapsed = this.collapsedGroups.has(st.key);
    const tools = st.stats.tools || [];
    const shownTools = tools.slice(0, 2);
    const extraTools = tools.length - shownTools.length;
    const worstCls = st.stats.riskCount > 0 ? 'has-risk' : st.stats.cautionCount > 0 ? 'has-caution' : 'is-clean';

    return `
      <div class="ph-tree-step ${worstCls} ${isCollapsed ? 'is-collapsed' : ''}" data-tree-key="${escapeHtml(st.key)}">
        <button type="button" class="ph-tree-step-hdr" data-action="toggle-tree-group" data-group-key="${escapeHtml(st.key)}" aria-expanded="${isCollapsed ? 'false' : 'true'}">
          <span class="ph-tree-hdr-left">
            <span class="ph-tree-chev">${isCollapsed ? '▸' : '▾'}</span>
            <span class="ph-tree-step-code">${escapeHtml(st.stepCode)}</span>
            <span class="ph-tree-step-title">${escapeHtml(st.title)}</span>
            ${st.stageQualifier ? `<span class="ph-tree-qual">${escapeHtml(st.stageQualifier)}</span>` : ''}
          </span>
          <span class="ph-tree-hdr-right">
            ${shownTools.map((t) => `<span class="ph-tree-tool">${escapeHtml(t)}</span>`).join('')}
            ${extraTools > 0 ? `<span class="ph-tree-tool">+${extraTools}</span>` : ''}
            <span class="ph-tree-time">${escapeHtml(fmtTime(st.stats.cycleS))}</span>
            <span class="ph-tree-counts">${this._renderHealthCountPills(st.stats)}</span>
          </span>
        </button>
        ${isCollapsed ? '' : `<div class="ph-tree-ops">${st.ops.map((op) => this._renderOpCard(op)).join('')}</div>`}
      </div>
    `;
  }

  _renderHierarchyTree(tree) {
    if (!tree || !tree.setups || tree.setups.length === 0) {
      const activeNames = Array.from(this.activeStatusFilters)
        .map((s) => (s === 'optimal' ? 'Opt' : s === 'caution' ? 'Warn' : 'Risk'))
        .join(' + ');
      return `
        <div class="ph-empty-filter">
          <span>No <strong>${escapeHtml(activeNames || 'matching')}</strong> operations in this program.</span>
          <button type="button" class="ph-filter-reset-btn" data-action="clear-health-filter">Show All Operations</button>
        </div>
      `;
    }

    return tree.setups
      .map((su) => {
        const isSetupCollapsed = this.collapsedGroups.has(su.key);
        const badgeText = formatSetupBadge(su.setupIndex, {
          workOffset: su.workOffset,
          orientation: su.orientation,
        });
        const setupWorstCls =
          su.stats.riskCount > 0 ? 'has-risk' : su.stats.cautionCount > 0 ? 'has-caution' : 'is-clean';
        const toolCount = su.stats.tools?.length || 0;

        let bodyHtml = '';
        if (!isSetupCollapsed) {
          if (su.hasStages) {
            bodyHtml = su.stages
              .map((sg) => {
                const isStageCollapsed = this.collapsedGroups.has(sg.key);
                return `
                  <div class="ph-tree-stage ${isStageCollapsed ? 'is-collapsed' : ''}" data-tree-key="${escapeHtml(sg.key)}">
                    <button type="button" class="ph-tree-stage-hdr" data-action="toggle-tree-group" data-group-key="${escapeHtml(sg.key)}" aria-expanded="${isStageCollapsed ? 'false' : 'true'}">
                      <span class="ph-tree-hdr-left">
                        <span class="ph-tree-chev">${isStageCollapsed ? '▸' : '▾'}</span>
                        <span class="ph-tree-stage-pill">${escapeHtml(sg.label || 'Stage')}</span>
                        <span class="ph-tree-stage-meta">${sg.stats.totalSteps} step${sg.stats.totalSteps === 1 ? '' : 's'}</span>
                      </span>
                      <span class="ph-tree-hdr-right">
                        <span class="ph-tree-time">${escapeHtml(fmtTime(sg.stats.cycleS))}</span>
                        <span class="ph-tree-counts">${this._renderHealthCountPills(sg.stats)}</span>
                      </span>
                    </button>
                    ${isStageCollapsed ? '' : `<div class="ph-tree-steps">${sg.steps.map((st) => this._renderStepGroup(st)).join('')}</div>`}
                  </div>
                `;
              })
              .join('');
          } else {
            const singleSteps = su.stages.flatMap((sg) => sg.steps || []);
            bodyHtml = `<div class="ph-tree-steps">${singleSteps.map((st) => this._renderStepGroup(st)).join('')}</div>`;
          }
        }

        return `
          <div class="ph-tree-setup ${setupWorstCls} ${isSetupCollapsed ? 'is-collapsed' : ''}" data-tree-key="${escapeHtml(su.key)}">
            <button type="button" class="ph-tree-setup-hdr" data-action="toggle-tree-group" data-group-key="${escapeHtml(su.key)}" aria-expanded="${isSetupCollapsed ? 'false' : 'true'}">
              <span class="ph-tree-hdr-left">
                <span class="ph-tree-chev">${isSetupCollapsed ? '▸' : '▾'}</span>
                <span class="ph-tree-setup-badge">${escapeHtml(badgeText)}</span>
                ${su.cleanTitle ? `<span class="ph-tree-setup-title">${escapeHtml(su.cleanTitle)}</span>` : ''}
              </span>
              <span class="ph-tree-hdr-right">
                ${toolCount > 0 ? `<span class="ph-tree-meta-chip">${toolCount} tool${toolCount === 1 ? '' : 's'}</span>` : ''}
                <span class="ph-tree-time">${escapeHtml(fmtTime(su.stats.cycleS))}</span>
                <span class="ph-tree-counts">${this._renderHealthCountPills(su.stats)}</span>
              </span>
            </button>
            ${isSetupCollapsed ? '' : `<div class="ph-tree-setup-body">${bodyHtml}</div>`}
          </div>
        `;
      })
      .join('');
  }

  render() {
    if (!this.mountEl) return;
    const r = this.report;
    if (!r || !Array.isArray(r.ops) || r.ops.length === 0) {
      this.mountEl.innerHTML = `
        <div class="empty-state">
          Compile a Lathe, 3-Axis Mill, 5-Axis Mill, or Mill-Turn program to inspect spindle load,
          deflection, material operating windows, and interactive parameter tuning.
        </div>
      `;
      return;
    }

    const loadCls = r.peak_load_pct > 90 ? 'is-risk' : r.peak_load_pct > 70 ? 'is-caution' : 'is-optimal';
    const worstDeflStatus = r.ops.some((o) => o.deflection_status === 'risk')
      ? 'is-risk'
      : r.ops.some((o) => o.deflection_status === 'caution')
        ? 'is-caution'
        : 'is-optimal';
    const deflCls = worstDeflStatus;
    const outOfBandCount = r.caution_count + r.risk_count;
    const profileLabel = this.autoTuneProfile.charAt(0).toUpperCase() + this.autoTuneProfile.slice(1);

    const fullTree = groupByMachiningHierarchy(r.ops, {
      setupMetaByIndex: this.setupMetaByIndex,
    });
    const hasFilter = this.activeStatusFilters.size > 0;
    const displayTree = hasFilter
      ? filterHierarchyAndPruneEmpty(fullTree, (op) =>
          this.activeStatusFilters.has(normalizeHealthStatus(op.overall_status))
        )
      : fullTree;

    // Flatten ordered ops with canonical opCodes for charts & Cycle Time Breakdown
    const orderedAllOps = fullTree.setups.flatMap((su) =>
      su.stages.flatMap((sg) => sg.steps.flatMap((st) => st.ops))
    );
    const orderedFilteredOps = displayTree.setups.flatMap((su) =>
      su.stages.flatMap((sg) => sg.steps.flatMap((st) => st.ops))
    );
    const filterSummary = hasFilter
      ? Array.from(this.activeStatusFilters)
          .map((s) => (s === 'optimal' ? 'Opt' : s === 'caution' ? 'Warn' : 'Risk'))
          .join(' + ')
      : '';

    const allKeys = this._collectCollapsibleKeys(displayTree);
    const anyCollapsed = allKeys.some((k) => this.collapsedGroups.has(k));
    const treeHtml = this._renderHierarchyTree(displayTree);

    const filterPill = (statusKey, count, label, cls) => {
      const active = this.activeStatusFilters.has(statusKey);
      const dimmed = hasFilter && !active;
      return `<button type="button" class="ph-filter-pill ${cls}${active ? ' is-active' : ''}${dimmed ? ' is-dimmed' : ''}" data-action="toggle-health-filter" data-status="${statusKey}" aria-pressed="${active ? 'true' : 'false'}" title="Filter operations by ${label} (click again to clear)">${count} ${label}</button>`;
    };

    this.mountEl.innerHTML = `
      <div class="ph-root">
        <div class="ph-overview">
          <div class="ph-overview-top">
            <div class="ph-context-pills">
              <span class="ph-ctx-pill"><strong>${escapeHtml(r.material_family)}</strong>${r.material_input ? ` · ${escapeHtml(r.material_input)}` : ''}</span>
              <span class="ph-ctx-pill">${escapeHtml(r.machine_name)} · <strong>${r.machine_power_kw.toFixed(1)} kW</strong></span>
            </div>
            <div class="ph-autotune-bar">
              <div class="ph-profile-pills" role="group" aria-label="Auto-Tune Profile">
                ${['safe', 'balanced', 'fast']
                  .map(
                    (p) =>
                      `<button type="button" class="ph-prof-pill ${this.autoTuneProfile === p ? 'active' : ''}" data-action="set-profile" data-profile="${p}">${p.charAt(0).toUpperCase() + p.slice(1)}</button>`
                  )
                  .join('')}
              </div>
              <button type="button" class="btn btn-primary ph-autotune-btn" data-action="autotune-all" title="Apply ${profileLabel} presets across ${outOfBandCount > 0 ? 'all out-of-band operations' : 'all operations'}">
                Auto-Tune ${outOfBandCount > 0 ? `(${outOfBandCount})` : 'All'} → ${profileLabel}
              </button>
            </div>
          </div>

          <div class="ph-kpi-grid">
            <div class="ph-kpi">
              <div class="ph-kpi-lbl">Peak Spindle Load</div>
              <div class="ph-kpi-val ${loadCls}">${r.peak_load_pct.toFixed(1)}%</div>
            </div>
            <div class="ph-kpi">
              <div class="ph-kpi-lbl">Peak Deflection</div>
              <div class="ph-kpi-val ${deflCls}">${r.peak_deflection_um.toFixed(1)} µm</div>
            </div>
            <div class="ph-kpi">
              <div class="ph-kpi-lbl">Est. Cycle Time</div>
              <div class="ph-kpi-val">${escapeHtml(fmtTime(r.total_cycle_s))}</div>
            </div>
            <div class="ph-kpi ph-kpi-health">
              <div class="ph-kpi-lbl">Process Health <span class="ph-kpi-subhint">· Click to filter</span></div>
              <div class="ph-kpi-counts" role="group" aria-label="Filter operations by process health">
                ${filterPill('optimal', r.optimal_count, 'Opt', 'is-optimal')}
                ${filterPill('caution', r.caution_count, 'Warn', 'is-caution')}
                ${filterPill('risk', r.risk_count, 'Risk', 'is-risk')}
                ${hasFilter ? `<button type="button" class="ph-filter-reset-pill" data-action="clear-health-filter" title="Clear active health filter">All</button>` : ''}
              </div>
            </div>
          </div>
        </div>

        <div class="ph-charts-grid">
          ${renderThresholdBarChart({
            title: 'Spindle Load (%)',
            unit: '%',
            ops: orderedAllOps,
            selectedIdx: this.selectedOpIdx,
            activeStatusFilters: this.activeStatusFilters,
            getValue: (o) => o.spindle_load_pct || 0,
            warnThresh: 70,
            riskThresh: 90,
            yCeilingMin: 100,
            chartKey: 'load',
          })}
          ${renderThresholdBarChart({
            title: 'Part / Tool Deflection (µm)',
            unit: 'µm',
            ops: orderedAllOps,
            selectedIdx: this.selectedOpIdx,
            activeStatusFilters: this.activeStatusFilters,
            getValue: (o) => o.deflection_um || 0,
            getStatus: (o, v) => o.deflection_status || (deflectionClassFor(o, v).replace('is-', '')),
            warnThresh: 25,
            riskThresh: 50,
            yCeilingMin: 60,
            chartKey: 'deflection',
          })}
          ${renderCycleBreakdownChart(orderedFilteredOps, r.total_cycle_s, this.selectedOpIdx, filterSummary)}
        </div>

        ${this._renderMultiToolPlansCard()}

        ${this._renderAutoDefaultsCard(this.autoDefaultsAudit)}

        <div class="ph-ops-section">
          <div class="ph-section-head">
            <div class="ph-section-head-left">
              <span>Operating Windows &amp; Live Parameter Tuner</span>
              ${
                hasFilter
                  ? `<span class="ph-filter-active-badge">Showing ${displayTree.stats.totalOps} of ${fullTree.stats.totalOps} (${escapeHtml(filterSummary)})</span>`
                  : `<span class="ph-section-hint">${fullTree.stats.totalSetups} setup${fullTree.stats.totalSetups === 1 ? '' : 's'} · ${fullTree.stats.totalSteps} step${fullTree.stats.totalSteps === 1 ? '' : 's'} · ${fullTree.stats.totalOps} ops</span>`
              }
            </div>
            <div class="ph-section-head-right">
              ${hasFilter ? `<button type="button" class="ph-tree-ctrl-btn" data-action="clear-health-filter">Show All</button>` : ''}
              ${
                allKeys.length > 0
                  ? `<button type="button" class="ph-tree-ctrl-btn" data-action="toggle-all-tree" data-mode="${anyCollapsed ? 'expand' : 'collapse'}">${anyCollapsed ? 'Expand All' : 'Collapse All'}</button>`
                  : ''
              }
            </div>
          </div>
          <div class="ph-ops-tree">${treeHtml}</div>
        </div>
      </div>
    `;

    this._lastDisplayTree = displayTree;
    this._lastFullTree = fullTree;
    this._bindEvents();
  }

  _selectAndScrollToOp(idx) {
    if (!this.report?.ops?.[idx]) return;
    this.selectedOpIdx = idx;
    const op = this.report.ops[idx];
    // If active filter hides this op, clear filter so user can tune it
    if (this.activeStatusFilters.size > 0 && !this.activeStatusFilters.has(normalizeHealthStatus(op.overall_status))) {
      this.activeStatusFilters.clear();
    }
    if (this._lastFullTree) {
      this._expandAncestorsForOpIdx(this._lastFullTree, idx);
    }
    this.render();
    this.onSelectStep(op.setup_index, op.step_index, op.source_line, {
      expand: true,
      scrollToLine: true,
    });
    this._ensureOpAutoBenchmark(op);
    if (typeof requestAnimationFrame === 'function') {
      requestAnimationFrame(() => {
        const card = this.mountEl.querySelector(`.ph-op-card[data-op-idx="${idx}"]`);
        card?.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
      });
    }
  }

  _updateLiveTunerDom(tunerEl, op, draft) {
    const prev = computeLivePreview(op, draft);
    const setStatus = (field, status) => {
      const el = tunerEl.querySelector(`[data-live-status="${field}"]`);
      if (el) {
        el.className = `ph-pill is-${status}`;
        el.textContent = gaugeStatusLabel(status);
      }
    };
    setStatus('speed', prev.spdStatus);
    setStatus('feed', prev.feedStatus);
    if (op.doc) setStatus('doc', prev.docStatus);

    // Update dynamic feed slider gradient & opt label when milling RPM changes
    if (op.is_milling && op.feed.prog_unit === 'mm/min' && op.editable_fields?.feed_key) {
      const feedRow = tunerEl.querySelector('[data-tuner-field="feed"]');
      const optEl = feedRow?.querySelector('.ph-tuner-opt');
      if (optEl) {
        optEl.textContent = `opt ${fmtParamValue(prev.dynFeedOptMin, 'mm/min')}–${fmtParamValue(prev.dynFeedOptMax, 'mm/min')} mm/min`;
      }
      const rangeEl = feedRow?.querySelector('[data-range-field="feed"]');
      if (rangeEl) {
        const sMin = Number(rangeEl.min);
        const sMax = Number(rangeEl.max);
        rangeEl.style.background = buildSliderGradient(sMin, sMax, prev.dynFeedOptMin, prev.dynFeedOptMax);
      }
    }

    const spdSub = tunerEl.querySelector('[data-live-sub="speed"]');
    if (spdSub && prev.predVc !== null) {
      spdSub.textContent =
        op.speed.prog_unit === 'rpm'
          ? `Surface speed Vc ≈ ${prev.predVc.toFixed(1)} m/min`
          : `Spindle speed ≈ ${Math.round(prev.predRpm || 0)} rpm`;
    }
    const feedSub = tunerEl.querySelector('[data-live-sub="feed"]');
    if (feedSub && prev.predFz !== null) {
      feedSub.textContent = `Chip load fz ≈ ${prev.predFz.toFixed(4)} mm/tooth`;
    }

    const loadEl = tunerEl.querySelector('[data-prev="load"]');
    if (loadEl) {
      const cls = prev.predLoadPct > 90 ? 'is-risk' : prev.predLoadPct > 70 ? 'is-caution' : 'is-optimal';
      loadEl.className = `ph-prev-val ${cls}`;
      loadEl.textContent = `${prev.predLoadPct.toFixed(1)}%`;
    }
    const deflEl = tunerEl.querySelector('[data-prev="defl"]');
    if (deflEl) {
      const cls = deflectionClassFor(op, prev.predDeflUm);
      deflEl.className = `ph-prev-val ${cls}`;
      deflEl.textContent = `${prev.predDeflUm.toFixed(1)} µm`;
    }
    const mrrEl = tunerEl.querySelector('[data-prev="mrr"]');
    if (mrrEl) mrrEl.textContent = `${prev.predMrr.toFixed(1)} cm³/min`;
    const timeEl = tunerEl.querySelector('[data-prev="time"]');
    if (timeEl) timeEl.textContent = fmtTime(prev.predCycleS);

    const resetBtn = tunerEl.querySelector('[data-action="reset-draft"]');
    if (resetBtn) resetBtn.disabled = !draft.dirty;
  }

  _bindEvents() {
    const root = this.mountEl;

    // Profile selector pills
    root.querySelectorAll('[data-action="set-profile"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.autoTuneProfile = btn.dataset.profile || 'balanced';
        this.render();
      });
    });

    // Clickable Process Health KPI filter pills (Opt / Warn / Risk)
    root.querySelectorAll('[data-action="toggle-health-filter"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const status = btn.dataset.status;
        if (!status) return;
        this.activeStatusFilters = toggleFilterSet(this.activeStatusFilters, status);
        // When activating a filter, expand surviving parent groups so matching ops are immediately visible
        if (this.activeStatusFilters.size > 0 && this._lastFullTree) {
          const filtered = filterHierarchyAndPruneEmpty(this._lastFullTree, (op) =>
            this.activeStatusFilters.has(normalizeHealthStatus(op.overall_status))
          );
          for (const k of this._collectCollapsibleKeys(filtered)) {
            this.collapsedGroups.delete(k);
          }
        }
        this.render();
      });
    });

    // Reset health filter pills
    root.querySelectorAll('[data-action="clear-health-filter"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.activeStatusFilters.clear();
        this.render();
      });
    });

    // Collapsible hierarchy group headers (Setup / Stage / Step)
    root.querySelectorAll('[data-action="toggle-tree-group"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.groupKey;
        if (!key) return;
        if (this.collapsedGroups.has(key)) {
          this.collapsedGroups.delete(key);
        } else {
          this.collapsedGroups.add(key);
        }
        this.render();
      });
    });

    // Expand All / Collapse All toggle
    root.querySelector('[data-action="toggle-all-tree"]')?.addEventListener('click', (e) => {
      const mode = e.currentTarget.dataset.mode;
      const keys = this._collectCollapsibleKeys(this._lastDisplayTree);
      if (mode === 'expand') {
        for (const k of keys) this.collapsedGroups.delete(k);
      } else {
        for (const k of keys) this.collapsedGroups.add(k);
      }
      this.render();
    });

    // Auto-Tune All button
    root.querySelector('[data-action="autotune-all"]')?.addEventListener('click', () => {
      this._autoTuneAll(this.autoTuneProfile);
    });

    // Multi-Tool Plan card collapse toggle
    const mtpHead = root.querySelector('[data-action="mtp-toggle-card"]');
    if (mtpHead) {
      const toggleMtpCard = () => {
        this.multiToolCardCollapsed = !this.multiToolCardCollapsed;
        this.render();
      };
      mtpHead.addEventListener('click', toggleMtpCard);
      mtpHead.addEventListener('keydown', (e) => {
        if (e.key === 'Enter' || e.key === ' ') {
          e.preventDefault();
          toggleMtpCard();
        }
      });
    }

    // Multi-Tool Plan per-region details toggle
    root.querySelectorAll('[data-action="mtp-toggle-details"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const idx = Number(btn.dataset.planIdx);
        if (!Number.isInteger(idx) || idx < 0) return;
        if (this.multiToolExpandedPlans.has(idx)) {
          this.multiToolExpandedPlans.delete(idx);
        } else {
          this.multiToolExpandedPlans.add(idx);
        }
        this.render();
      });
    });

    // Multi-Tool Plan card click -> highlight & scroll to source_line in editor
    root.querySelectorAll('[data-action="mtp-jump-line"]').forEach((card) => {
      const jump = () => {
        const ln = Number(card.dataset.line);
        if (Number.isInteger(ln) && ln > 0) this.onJumpToLine(ln);
      };
      card.addEventListener('click', (e) => {
        if (e.target.closest('[data-action="mtp-toggle-details"]')) return;
        jump();
      });
      card.addEventListener('keydown', (e) => {
        if (e.target.closest('[data-action="mtp-toggle-details"]')) return;
        if (e.key === 'Enter' || e.key === ' ') {
          e.preventDefault();
          jump();
        }
      });
    });

    // Auto-Defaults collapsible accordion
    const adHead = root.querySelector('[data-action="ad-toggle"]');
    if (adHead) {
      const toggleAd = () => {
        this.autoDefaultsExpanded = !this.autoDefaultsExpanded;
        this.render();
      };
      adHead.addEventListener('click', (e) => {
        if (
          e.target.closest('[data-action="ad-clean-redundant"]') ||
          e.target.closest('[data-action="ad-open-auto-all"]')
        ) {
          return;
        }
        toggleAd();
      });
      adHead.addEventListener('keydown', (e) => {
        if (e.key === 'Enter' || e.key === ' ') {
          e.preventDefault();
          toggleAd();
        }
      });
    }

    root.querySelector('[data-action="ad-clean-redundant"]')?.addEventListener('click', (e) => {
      e.stopPropagation();
      if (this.autoDefaultsAudit) {
        this.onCleanRedundant(this.autoDefaultsAudit);
      }
    });

    root.querySelector('[data-action="ad-open-auto-all"]')?.addEventListener('click', (e) => {
      e.stopPropagation();
      if (this.autoAllOpen) {
        this.closeAutoAllPreview();
      } else {
        this.openAutoAllPreview();
      }
    });

    root.querySelector('[data-action="ad-aa-toggle-finishing"]')?.addEventListener('change', (e) => {
      this.setAutoAllKeepFinishing(Boolean(e.currentTarget.checked));
    });

    root.querySelector('[data-action="ad-aa-scope"]')?.addEventListener('change', (e) => {
      this.setAutoAllScope(e.currentTarget.value);
    });

    root.querySelector('[data-action="ad-aa-cancel"]')?.addEventListener('click', () => {
      this.closeAutoAllPreview();
    });

    root.querySelector('[data-action="ad-aa-apply"]')?.addEventListener('click', () => {
      if (this.autoAllPreview?.stripResult?.changed && this.autoAllPreview?.candidateSource) {
        const payload = this.autoAllPreview;
        this.closeAutoAllPreview();
        this.onApplyAutoAll(payload);
      }
    });

    root.querySelectorAll('[data-action="ad-jump-line"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const ln = Number(btn.dataset.line);
        if (Number.isInteger(ln) && ln > 0) this.onJumpToLine(ln);
      });
    });

    root.querySelectorAll('[data-action="ad-use-auto"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const ln = Number(btn.dataset.line);
        const key = btn.dataset.key;
        const opKind = btn.dataset.opKind || null;
        if (Number.isInteger(ln) && ln > 0 && key) {
          this.onOmitAutoDefault(ln, key, opKind);
        }
      });
    });

    root.querySelectorAll('[data-action="ad-op-use-auto"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const ln = Number(btn.dataset.line);
        const opKind = btn.dataset.opKind || null;
        if (Number.isInteger(ln) && ln > 0) {
          const auditOp = this._findAuditOpByLineAndKind(ln, opKind);
          if (auditOp) {
            this.onOpUseAuto(auditOp);
          }
        }
      });
    });

    // Chart bars click -> select & scroll
    root.querySelectorAll('[data-chart-op-idx]').forEach((el) => {
      el.addEventListener('click', () => {
        const idx = Number(el.dataset.chartOpIdx);
        if (Number.isInteger(idx)) this._selectAndScrollToOp(idx);
      });
    });

    // Op card header / bullets click -> toggle expand (auto-scrolls & highlights on expand only)
    root.querySelectorAll('[data-action="toggle-op"]').forEach((el) => {
      el.addEventListener('click', () => {
        const idx = Number(el.dataset.opIdx);
        if (Number.isInteger(idx)) this.toggleOpCard(idx);
      });
    });

    // Tuner controls (if an op is expanded)
    const tunerEl = root.querySelector('.ph-tuner');
    if (!tunerEl || this.selectedOpIdx < 0) return;
    const op = this.report.ops[this.selectedOpIdx];
    if (!op) return;
    const sb = this._getSandbox(op);

    // Preset buttons (Safe / Balanced / Fast)
    tunerEl.querySelectorAll('[data-action="preset"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const pName = btn.dataset.preset;
        const preset = op.presets?.[pName];
        if (!preset) return;
        const spdKey = op.editable_fields?.speed_key || 'speed';
        const feedKey = op.editable_fields?.feed_key || 'feed';
        const docKey = op.editable_fields?.doc_key || (op.is_milling === false ? 'doc' : 'step_down');
        if (sb.params[spdKey] && preset.speed !== undefined) {
          sb.params[spdKey].mode = 'manual';
          sb.params[spdKey].value = preset.speed;
          sb.edits[spdKey] = { value: preset.speed, unit: preset.speed_unit || op.speed.prog_unit };
        }
        if (op.editable_fields?.feed_key && sb.params[feedKey] && preset.feed !== undefined) {
          sb.params[feedKey].mode = 'manual';
          sb.params[feedKey].value = preset.feed;
          sb.edits[feedKey] = { value: preset.feed, unit: preset.feed_unit || op.feed.prog_unit };
        }
        if (op.doc && sb.params[docKey] && preset.doc !== null && preset.doc !== undefined) {
          sb.params[docKey].mode = 'manual';
          sb.params[docKey].value = preset.doc;
          sb.edits[docKey] = { value: preset.doc, unit: preset.doc_unit || op.doc.prog_unit || 'mm' };
        }
        sb.dirty = true;
        sb.activePreset = pName;
        sb.allAutoActive = false;
        this._syncDraftFromSandbox(op, sb);
        this.render();
        this._scheduleOpSandboxPreview(op, { immediate: true });
      });
    });

    // All Auto sandbox toggle (top bar + benchmark link)
    tunerEl.querySelectorAll('[data-action="tuner-all-auto"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.setSandboxAllAuto(op);
      });
    });

    // Per-parameter Auto toggle
    tunerEl.querySelectorAll('[data-action="tuner-toggle-param-auto"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.paramKey;
        if (!key) return;
        const isCurrentlyAuto = sb.params[key]?.mode === 'auto';
        this.setSandboxParamAuto(op, key, !isCurrentlyAuto);
      });
    });

    // Enum selects (strategy, entry)
    tunerEl.querySelectorAll('[data-param-select]').forEach((sel) => {
      sel.addEventListener('change', () => {
        const key = sel.dataset.paramSelect;
        if (!key) return;
        this.setSandboxParamValue(op, key, sel.value, null, { immediate: true, rerender: true });
      });
    });

    // Unit selectors (e.g. step_over % vs mm)
    tunerEl.querySelectorAll('[data-param-unit]').forEach((sel) => {
      sel.addEventListener('change', () => {
        const key = sel.dataset.paramUnit;
        if (!key) return;
        const curVal = sb.params[key]?.value;
        this.setSandboxParamValue(op, key, curVal, sel.value, { immediate: true, rerender: true });
      });
    });

    // Reset sandbox
    tunerEl.querySelector('[data-action="reset-draft"]')?.addEventListener('click', () => {
      this._resetSandbox(op);
    });

    // Apply sandbox edits in ONE undoable edit
    tunerEl.querySelector('[data-action="apply-op"]')?.addEventListener('click', () => {
      this._applyOpSandbox(op);
    });

    // Numeric inputs & range sliders -> live debounced (150ms) what-if WASM preview
    tunerEl.querySelectorAll('[data-param-num]').forEach((numEl) => {
      const key = numEl.dataset.paramNum;
      const gaugeField = numEl.dataset.numField || null;
      const rangeEl = gaugeField ? tunerEl.querySelector(`[data-range-field="${gaugeField}"]`) : null;

      numEl.addEventListener('input', () => {
        const v = Number(numEl.value);
        if (!Number.isFinite(v) || v <= 0) return;
        if (rangeEl) {
          rangeEl.value = String(Math.max(Number(rangeEl.min), Math.min(Number(rangeEl.max), v)));
        }
        tunerEl.querySelectorAll('.ph-preset-btn.active').forEach((b) => b.classList.remove('active'));
        this.setSandboxParamValue(op, key, v, sb.params[key]?.unit, { immediate: false, rerender: false });
      });

      if (rangeEl) {
        rangeEl.addEventListener('input', () => {
          const v = Number(rangeEl.value);
          if (!Number.isFinite(v) || v <= 0) return;
          const unit = sb.params[key]?.unit || 'mm';
          numEl.value = fmtParamValue(v, unit);
          tunerEl.querySelectorAll('.ph-preset-btn.active').forEach((b) => b.classList.remove('active'));
          this.setSandboxParamValue(op, key, v, unit, { immediate: false, rerender: false });
        });
      }
    });
  }
}

export function updateHealthTabBadge(badgeEl, report) {
  if (!badgeEl) return;
  if (!report || !Array.isArray(report.ops) || report.ops.length === 0) {
    badgeEl.textContent = '—';
    badgeEl.className = 'tab-badge';
    return;
  }
  if (report.risk_count > 0) {
    badgeEl.textContent = `${report.risk_count} Risk`;
    badgeEl.className = 'tab-badge has-errors';
  } else if (report.caution_count > 0) {
    badgeEl.textContent = `${report.caution_count} Caution`;
    badgeEl.className = 'tab-badge has-warnings';
  } else {
    badgeEl.textContent = '✓ Optimal';
    badgeEl.className = 'tab-badge is-clean';
  }
}
