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

import { escapeHtml } from './clearnc-highlighter.js?v=0.24.10';
import {
  groupByMachiningHierarchy,
  filterHierarchyAndPruneEmpty,
  normalizeHealthStatus,
  toggleFilterSet,
  getOperationStatusReason,
  formatSetupBadge,
  formatStepCode,
  formatOpCode,
} from './clearnc-hierarchy.js?v=0.24.10';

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

function shortOpLabel(op, idx) {
  const kind = (op.op_kind || 'op').replace(/_/g, ' ');
  const code = op.opCode || `${op.setup_index || 1}.${op.step_index || 1}`;
  return `${code} · ${kind}`;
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

/**
 * Safely strip ONLY redundant `"same"` explicit `key: value` parameters written directly on
 * operations (`source_origin === "op"`) across an entire program in descending line order.
 * Never touches conservative/aggressive/custom overrides, `defaults { ... }`, comments, or strings.
 */
export function cleanRedundantParamsInSource(source, audit) {
  if (!source || !audit || !Array.isArray(audit.ops) || audit.ops.length === 0) {
    return { source: source ?? '', removedCount: 0, opCount: 0 };
  }

  // Group removable keys by (source_line, op_kind)
  const opsByLine = new Map();
  for (const op of audit.ops) {
    if (!op || !Number.isInteger(op.source_line) || op.source_line < 1) continue;
    const diffs = Array.isArray(op.explicit_diffs) ? op.explicit_diffs : [];
    const sameKeys = [];
    for (const d of diffs) {
      if (d && d.verdict === 'same' && d.source_origin === 'op' && d.key) {
        if (!sameKeys.includes(d.key)) sameKeys.push(d.key);
      }
    }
    if (sameKeys.length === 0) continue;
    const entryKey = `${op.source_line}:${op.op_kind || ''}`;
    if (!opsByLine.has(entryKey)) {
      opsByLine.set(entryKey, {
        source_line: op.source_line,
        op_kind: op.op_kind || null,
        keys: [...sameKeys],
      });
    } else {
      const existing = opsByLine.get(entryKey);
      for (const k of sameKeys) {
        if (!existing.keys.includes(k)) existing.keys.push(k);
      }
    }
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

  if (v === 'same') return 'Matches Auto · safe to omit';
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
  const diffSpansByLine = new Map();
  let redundantCount = 0;

  if (!source || !audit || !Array.isArray(audit.ops) || audit.ops.length === 0) {
    return { opByLine, diffSpansByLine, redundantCount };
  }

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

  for (const op of audit.ops) {
    if (!op || !Number.isInteger(op.source_line) || op.source_line < 1) continue;
    if (Array.isArray(op.auto_applied) && op.auto_applied.length > 0 && !opByLine.has(op.source_line)) {
      opByLine.set(op.source_line, op);
    }

    const diffs = Array.isArray(op.explicit_diffs) ? op.explicit_diffs : [];
    if (diffs.length === 0) continue;

    const block = findOpBlockForLine(source, op.source_line, { opKind: op.op_kind || null });
    if (!block) continue;

    const params = scanTopLevelBlockParams(source, block.openIdx, block.closeIdx);
    const paramByKey = new Map();
    for (const p of params) {
      if (!paramByKey.has(p.key)) paramByKey.set(p.key, p);
    }

    for (const diff of diffs) {
      if (!diff || !diff.key) continue;
      const span = paramByKey.get(diff.key);
      if (!span) continue;

      const startLoc = offsetToLineCol(span.keyStart);
      const endLoc = offsetToLineCol(span.valEnd);
      // Span lies on startLoc.line (single-line value) or start line of multi-line value
      const endCol = endLoc.line === startLoc.line
        ? endLoc.col
        : ((lineStarts[startLoc.line] ?? source.length) - lineStarts[startLoc.line - 1]);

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
      });

      if (diff.verdict === 'same' && diff.source_origin === 'op') {
        redundantCount++;
      }
    }
  }

  return { opByLine, diffSpansByLine, redundantCount };
}

function shouldShowAutoDefaultsCard(audit) {
  if (!audit) return false;
  const redundant = Number(audit.redundant_count) || 0;
  const conservative = Number(audit.conservative_count) || 0;
  const aggressive = Number(audit.aggressive_count) || 0;
  const suggestions = Array.isArray(audit.step_suggestions) ? audit.step_suggestions.length : 0;
  return redundant > 0 || conservative > 0 || aggressive > 0 || suggestions > 0;
}

function countRemovableSameOpParams(audit) {
  if (!audit || !Array.isArray(audit.ops)) return 0;
  let n = 0;
  for (const op of audit.ops) {
    for (const d of op?.explicit_diffs || []) {
      if (d?.verdict === 'same' && d?.source_origin === 'op') n++;
    }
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

  if (op.is_milling) {
    // Milling: P ∝ ap * Vf; F ∝ P / Vc ∝ ap * (Vf / RPM) = ap * fz; Time ∝ (1/ap_passes) * (1/Vf)
    const fzRatio = feedRatio / spdRatio;
    predLoadPct = op.spindle_load_pct * docRatio * feedRatio;
    predDeflUm = op.deflection_um * docRatio * fzRatio;
    predMrr = op.mrr_cm3_min * docRatio * feedRatio;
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
    predDeflUm > deflRisk
  ) {
    overall = 'risk';
  } else if (
    spdStatus !== 'optimal' ||
    feedStatus !== 'optimal' ||
    docStatus !== 'optimal' ||
    predLoadPct > 70 ||
    predDeflUm > deflWarn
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
      return `
        <g class="ph-chart-bar ${isSel ? 'is-selected' : ''} ${matchesFilter ? '' : 'is-dimmed'}" data-chart-op-idx="${origIdx}">
          <title>${escapeHtml(`Setup ${op.setup_index || 1} · ${stepLabel}: ${op.step_title} (${op.op_kind}) — ${v.toFixed(1)} ${unit}`)}</title>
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
      return `
        <button type="button" class="ph-cyc-row ${isSel ? 'is-selected' : ''}" data-chart-op-idx="${origIdx}" title="${escapeHtml(`Setup ${op.setup_index || 1} · ${op.opCode || formatStepCode(op.setup_index || 1, op.step_index || 1)} · ${op._cleanStepTitle || op.step_title} (${op.op_kind}) — ${fmtTime(s)} (${share}%)`)}">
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

/* ===== MAIN CONTROLLER CLASS ===== */

export class ClearNCHealthPanel {
  constructor(mountEl, { onApplyPatch, onJumpToLine, onSelectStep, onOmitAutoDefault, onCleanRedundant } = {}) {
    this.mountEl = mountEl;
    this.onApplyPatch = onApplyPatch || (() => {});
    this.onJumpToLine = onJumpToLine || (() => {});
    this.onSelectStep = onSelectStep || (() => {});
    this.onOmitAutoDefault = onOmitAutoDefault || (() => {});
    this.onCleanRedundant = onCleanRedundant || (() => {});

    this.report = null;
    this.autoDefaultsAudit = null;
    this.setupMetaByIndex = null;
    this.autoDefaultsExpanded = false;
    this.selectedOpIdx = -1;
    this.draftByOpKey = new Map(); // opKey -> { speed, feed, doc, dirty, activePreset }
    this.autoTuneProfile = 'balanced'; // 'safe' | 'balanced' | 'fast'
    this.activeStatusFilters = new Set(); // empty = All; values: 'optimal' | 'caution' | 'risk'
    this.collapsedGroups = new Set(); // collapsed setup/stage/step keys
  }

  _opKey(op) {
    return `${op.setup_index}:${op.step_index}:${op.op_kind}:${op.source_line}`;
  }

  setReport(report, autoDefaultsAudit, setupMetaByIndex) {
    this.report = report || null;
    if (arguments.length >= 2) {
      this.autoDefaultsAudit = autoDefaultsAudit || null;
    }
    if (arguments.length >= 3) {
      this.setupMetaByIndex = setupMetaByIndex || null;
    }
    // Clear drafts whose ops disappeared or were freshly updated by compile
    this.draftByOpKey.clear();
    if (!this.report || !Array.isArray(this.report.ops) || this.report.ops.length === 0) {
      this.selectedOpIdx = -1;
    } else if (this.selectedOpIdx >= this.report.ops.length) {
      this.selectedOpIdx = 0;
    }
    this.render();
  }

  setAutoDefaultsAudit(audit) {
    this.autoDefaultsAudit = audit || null;
    this.render();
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

  _renderTuner(op, idx) {
    const draft = this._getDraft(op);
    const prev = computeLivePreview(op, draft);

    const renderSliderRow = ({ field, label, gauge, value, optMin, optMax, status, locked, extraInfo }) => {
      const sMin = Math.min(gauge.scale_min, optMin * 0.4, value * 0.85);
      const sMax = Math.max(gauge.scale_max, optMax * 1.65, value * 1.15);
      const step = stepSizeForUnit(gauge.prog_unit, optMax);
      const grad = buildSliderGradient(sMin, sMax, optMin, optMax);
      const optTxt = `${fmtParamValue(optMin, gauge.prog_unit)}–${fmtParamValue(optMax, gauge.prog_unit)} ${gauge.prog_unit}`;

      return `
        <div class="ph-tuner-row" data-tuner-field="${field}">
          <div class="ph-tuner-row-head">
            <div class="ph-tuner-lbl-wrap">
              <span class="ph-tuner-lbl">${escapeHtml(label)}</span>
              <span class="ph-tuner-opt">opt ${escapeHtml(optTxt)}</span>
            </div>
            <div class="ph-tuner-input-wrap">
              <span class="ph-pill is-${status}" data-live-status="${field}">${escapeHtml(gaugeStatusLabel(status))}</span>
              ${
                locked
                  ? `<span class="ph-locked-val">${escapeHtml(fmtParamValue(value, gauge.prog_unit))} ${escapeHtml(gauge.prog_unit)} (pitch-locked)</span>`
                  : `<input type="number" class="ph-num-input" data-num-field="${field}" value="${escapeHtml(fmtParamValue(value, gauge.prog_unit))}" min="${sMin.toFixed(3)}" max="${sMax.toFixed(3)}" step="${step}" />
                     <span class="ph-unit-tag">${escapeHtml(gauge.prog_unit)}</span>`
              }
            </div>
          </div>
          ${
            locked
              ? ''
              : `<div class="ph-slider-wrap">
                   <input type="range" class="ph-range" data-range-field="${field}"
                     min="${sMin.toFixed(4)}" max="${sMax.toFixed(4)}" step="${step}" value="${value}"
                     style="background:${grad};" />
                 </div>`
          }
          ${extraInfo ? `<div class="ph-tuner-sub" data-live-sub="${field}">${escapeHtml(extraInfo)}</div>` : ''}
        </div>
      `;
    };

    const spdExtra = prev.predVc !== null
      ? (op.speed.prog_unit === 'rpm'
          ? `Surface speed Vc ≈ ${prev.predVc.toFixed(1)} m/min`
          : `Spindle speed ≈ ${Math.round(prev.predRpm || 0)} rpm`)
      : (op.speed.secondary_text || '');

    const feedExtra = prev.predFz !== null
      ? `Chip load fz ≈ ${prev.predFz.toFixed(4)} mm/tooth`
      : (op.feed.secondary_text || '');

    const docExtra = op.doc?.secondary_text || '';

    const loadCls = prev.predLoadPct > 90 ? 'is-risk' : prev.predLoadPct > 70 ? 'is-caution' : 'is-optimal';
    const deflCls = deflectionClassFor(op, prev.predDeflUm);

    return `
      <div class="ph-tuner" data-tuner-op-idx="${idx}">
        <div class="ph-tuner-top">
          <div class="ph-presets-bar">
            <span class="ph-presets-lbl">Presets:</span>
            ${['safe', 'balanced', 'fast']
              .map(
                (p) =>
                  `<button type="button" class="ph-preset-btn ${draft.activePreset === p ? 'active' : ''}" data-action="preset" data-preset="${p}">${p.charAt(0).toUpperCase() + p.slice(1)}</button>`
              )
              .join('')}
          </div>
          <div class="ph-tuner-actions">
            <button type="button" class="btn ph-btn-sm" data-action="jump-line" data-line="${op.source_line}">Jump to L${op.source_line}</button>
            <button type="button" class="btn ph-btn-sm" data-action="reset-draft" ${draft.dirty ? '' : 'disabled'}>Reset</button>
            <button type="button" class="btn btn-primary ph-btn-sm" data-action="apply-op" ${draft.dirty ? '' : ''}>Apply to Program</button>
          </div>
        </div>

        <div class="ph-tuner-sliders">
          ${renderSliderRow({
            field: 'speed',
            label: op.speed.label,
            gauge: op.speed,
            value: draft.speed,
            optMin: op.speed.opt_min,
            optMax: op.speed.opt_max,
            status: prev.spdStatus,
            locked: false,
            extraInfo: spdExtra,
          })}
          ${renderSliderRow({
            field: 'feed',
            label: op.feed.label,
            gauge: op.feed,
            value: draft.feed,
            optMin: prev.dynFeedOptMin,
            optMax: prev.dynFeedOptMax,
            status: prev.feedStatus,
            locked: !op.editable_fields?.feed_key,
            extraInfo: feedExtra,
          })}
          ${
            op.doc
              ? renderSliderRow({
                  field: 'doc',
                  label: op.doc.label,
                  gauge: op.doc,
                  value: draft.doc,
                  optMin: op.doc.opt_min,
                  optMax: op.doc.opt_max,
                  status: prev.docStatus,
                  locked: !op.editable_fields?.doc_key,
                  extraInfo: docExtra,
                })
              : ''
          }
        </div>

        <div class="ph-preview-strip" data-el="live-preview">
          <div class="ph-prev-kpi">
            <span class="ph-prev-lbl">Predicted Load</span>
            <span class="ph-prev-val ${loadCls}" data-prev="load">${prev.predLoadPct.toFixed(1)}%</span>
          </div>
          <div class="ph-prev-kpi">
            <span class="ph-prev-lbl">Deflection</span>
            <span class="ph-prev-val ${deflCls}" data-prev="defl">${prev.predDeflUm.toFixed(1)} µm</span>
          </div>
          <div class="ph-prev-kpi">
            <span class="ph-prev-lbl">MRR</span>
            <span class="ph-prev-val" data-prev="mrr">${prev.predMrr.toFixed(1)} cm³/min</span>
          </div>
          <div class="ph-prev-kpi">
            <span class="ph-prev-lbl">Step Time</span>
            <span class="ph-prev-val" data-prev="time">${escapeHtml(fmtTime(prev.predCycleS))}</span>
          </div>
        </div>
      </div>
    `;
  }

  _renderAutoDefaultsCard(audit) {
    if (!shouldShowAutoDefaultsCard(audit)) return '';

    const redundantCount = Number(audit.redundant_count) || 0;
    const removableCount = countRemovableSameOpParams(audit);
    const tunedCount =
      (Number(audit.conservative_count) || 0) +
      (Number(audit.aggressive_count) || 0) +
      (Number(audit.custom_count) || 0);
    const suggestions = Array.isArray(audit.step_suggestions) ? audit.step_suggestions : [];

    const summaryBits = [];
    if (redundantCount > 0) {
      summaryBits.push(`${redundantCount} match Auto`);
    }
    if (tunedCount > 0) {
      summaryBits.push(`${tunedCount} tuned override${tunedCount === 1 ? '' : 's'}`);
    }
    if (summaryBits.length === 0 && suggestions.length > 0) {
      summaryBits.push(`${suggestions.length} boilerplate hint${suggestions.length === 1 ? '' : 's'}`);
    }

    const rows = [];
    for (const op of audit.ops || []) {
      for (const diff of op?.explicit_diffs || []) {
        if (!diff || !diff.key) continue;
        rows.push({ op, diff });
      }
    }

    const bodyHtml = this.autoDefaultsExpanded
      ? `
        <div class="ad-panel-body">
          ${
            rows.length > 0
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
                      ${rows
                        .map(({ op, diff }) => {
                          const canOmit = diff.source_origin === 'op';
                          const originNote =
                            diff.source_origin === 'step_default'
                              ? 'step default'
                              : diff.source_origin === 'setup_default'
                                ? 'setup default'
                                : '';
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
                                    : `<span class="ad-origin-tag">${escapeHtml(originNote || 'inherited')}</span>`
                                }
                              </td>
                            </tr>
                          `;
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
      <div class="ad-panel ${this.autoDefaultsExpanded ? 'is-expanded' : ''}">
        <div class="ad-panel-head" data-action="ad-toggle" role="button" tabindex="0" aria-expanded="${this.autoDefaultsExpanded ? 'true' : 'false'}">
          <div class="ad-panel-head-left">
            <span class="ad-chevron">${this.autoDefaultsExpanded ? '▾' : '▸'}</span>
            <span class="ad-panel-title">Auto-Defaults</span>
            <span class="ad-panel-summary">${escapeHtml(summaryBits.join(' · '))}</span>
          </div>
          ${
            removableCount > 0
              ? `<button type="button" class="ad-clean-btn" data-action="ad-clean-redundant" title="Safely strip ${removableCount} redundant parameter${removableCount === 1 ? '' : 's'} matching ClearNC Auto (zero G-code change)">Clean Redundant</button>`
              : ''
          }
        </div>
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
    const reasonText = op._statusReason || getOperationStatusReason(op);
    const opCode = op.opCode || formatOpCode(op.setup_index || 1, op.step_index || 1, op.opSeqInStep || op.op_index || 1);
    const kindLabel = (op.op_kind || 'op').replace(/_/g, ' ');

    return `
      <div class="ph-op-card ${stCls} ${isSel ? 'is-expanded' : ''}" data-op-idx="${idx}">
        <div class="ph-op-header" data-action="toggle-op" data-op-idx="${idx}">
          <div class="ph-op-head-main">
            <div class="ph-op-title-row">
              <span class="ph-status-dot ${stCls}" title="${escapeHtml(overallStatusLabel(normStatus))}"></span>
              <span class="ph-op-code">${escapeHtml(opCode)}</span>
              <span class="ph-op-kind">${escapeHtml(kindLabel)}</span>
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
            <span class="ph-chip" title="Estimated Operation Time">${escapeHtml(fmtTime(op.est_cycle_s))}</span>
            <span class="ph-chevron">${isSel ? '▾' : '▸'}</span>
          </div>
        </div>

        <div class="ph-bullets-grid" data-action="toggle-op" data-op-idx="${idx}">
          ${renderMiniBulletGauge('Speed', op.speed)}
          ${renderMiniBulletGauge('Feed', op.feed)}
          ${renderMiniBulletGauge(op.doc ? (op.doc.label === 'Axial Stepdown' ? 'Stepdown' : op.doc.label === 'Depth of Cut' ? 'DOC' : op.doc.label) : 'DOC', op.doc)}
        </div>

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
    this.onSelectStep(op.setup_index, op.step_index, op.source_line);
    requestAnimationFrame(() => {
      const card = this.mountEl.querySelector(`.ph-op-card[data-op-idx="${idx}"]`);
      card?.scrollIntoView({ block: 'nearest', behavior: 'smooth' });
    });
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

    // Auto-Defaults collapsible accordion
    const adHead = root.querySelector('[data-action="ad-toggle"]');
    if (adHead) {
      const toggleAd = () => {
        this.autoDefaultsExpanded = !this.autoDefaultsExpanded;
        this.render();
      };
      adHead.addEventListener('click', (e) => {
        if (e.target.closest('[data-action="ad-clean-redundant"]')) return;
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

    // Chart bars click -> select & scroll
    root.querySelectorAll('[data-chart-op-idx]').forEach((el) => {
      el.addEventListener('click', () => {
        const idx = Number(el.dataset.chartOpIdx);
        if (Number.isInteger(idx)) this._selectAndScrollToOp(idx);
      });
    });

    // Op card header / bullets click -> toggle expand
    root.querySelectorAll('[data-action="toggle-op"]').forEach((el) => {
      el.addEventListener('click', () => {
        const idx = Number(el.dataset.opIdx);
        if (!Number.isInteger(idx)) return;
        if (this.selectedOpIdx === idx) {
          this.selectedOpIdx = -1;
          this.render();
        } else {
          this.selectedOpIdx = idx;
          const op = this.report.ops[idx];
          this.render();
          if (op) this.onSelectStep(op.setup_index, op.step_index, op.source_line);
        }
      });
    });

    // Tuner controls (if an op is expanded)
    const tunerEl = root.querySelector('.ph-tuner');
    if (!tunerEl || this.selectedOpIdx < 0) return;
    const op = this.report.ops[this.selectedOpIdx];
    if (!op) return;
    const draft = this._getDraft(op);

    // Preset buttons
    tunerEl.querySelectorAll('[data-action="preset"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const pName = btn.dataset.preset;
        const preset = op.presets?.[pName];
        if (!preset) return;
        draft.speed = preset.speed;
        if (op.editable_fields?.feed_key) draft.feed = preset.feed;
        if (op.doc && preset.doc !== null && preset.doc !== undefined) draft.doc = preset.doc;
        draft.dirty = true;
        draft.activePreset = pName;
        this.render();
      });
    });

    // Jump to Line
    tunerEl.querySelector('[data-action="jump-line"]')?.addEventListener('click', () => {
      this.onJumpToLine(op.source_line);
    });

    // Reset Draft
    tunerEl.querySelector('[data-action="reset-draft"]')?.addEventListener('click', () => {
      draft.speed = op.speed.prog_value;
      draft.feed = op.feed.prog_value;
      draft.doc = op.doc ? op.doc.prog_value : null;
      draft.dirty = false;
      draft.activePreset = null;
      this.render();
    });

    // Apply to Program
    tunerEl.querySelector('[data-action="apply-op"]')?.addEventListener('click', () => {
      this._applySingleOp(op);
    });

    // Range sliders <-> Numeric inputs live binding
    ['speed', 'feed', 'doc'].forEach((field) => {
      const rangeEl = tunerEl.querySelector(`[data-range-field="${field}"]`);
      const numEl = tunerEl.querySelector(`[data-num-field="${field}"]`);
      if (!rangeEl || !numEl) return;
      const unit = field === 'speed' ? op.speed.prog_unit : field === 'feed' ? op.feed.prog_unit : op.doc?.prog_unit || 'mm';

      rangeEl.addEventListener('input', () => {
        const v = Number(rangeEl.value);
        if (!Number.isFinite(v)) return;
        draft[field] = v;
        draft.dirty = true;
        draft.activePreset = null;
        numEl.value = fmtParamValue(v, unit);
        tunerEl.querySelectorAll('.ph-preset-btn.active').forEach((b) => b.classList.remove('active'));
        this._updateLiveTunerDom(tunerEl, op, draft);
      });

      numEl.addEventListener('input', () => {
        const v = Number(numEl.value);
        if (!Number.isFinite(v) || v <= 0) return;
        draft[field] = v;
        draft.dirty = true;
        draft.activePreset = null;
        rangeEl.value = String(Math.max(Number(rangeEl.min), Math.min(Number(rangeEl.max), v)));
        tunerEl.querySelectorAll('.ph-preset-btn.active').forEach((b) => b.classList.remove('active'));
        this._updateLiveTunerDom(tunerEl, op, draft);
      });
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
