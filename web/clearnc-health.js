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

import { escapeHtml } from './clearnc-highlighter.js?v=0.18.13';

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
  return `S${op.step_index} · ${kind}`;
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

function renderThresholdBarChart({ title, unit, ops, selectedIdx, getValue, getStatus, warnThresh, riskThresh, yCeilingMin, chartKey }) {
  if (!ops.length) return '';
  const values = ops.map(getValue);
  const maxVal = Math.max(yCeilingMin, ...values.map((v) => v * 1.15));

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
      const v = values[i];
      const x = padL + i * slotW + (slotW - barW) / 2;
      const y = yPos(v);
      const h = Math.max(2, yZero - y);
      const st = getStatus ? getStatus(op, v) : (v > riskThresh ? 'risk' : v > warnThresh ? 'caution' : 'optimal');
      const color =
        st === 'risk' ? 'var(--red)' : st === 'caution' ? 'var(--amber)' : 'var(--green)';
      const isSel = i === selectedIdx;
      const lbl = `S${op.step_index}`;
      return `
        <g class="ph-chart-bar ${isSel ? 'is-selected' : ''}" data-chart-op-idx="${i}">
          <title>${escapeHtml(`Step ${op.step_index}: ${op.step_title} (${op.op_kind}) — ${v.toFixed(1)} ${unit}`)}</title>
          <rect x="${(padL + i * slotW).toFixed(1)}" y="${padT}" width="${slotW.toFixed(1)}" height="${plotH + padB}" fill="transparent" />
          <rect x="${x.toFixed(1)}" y="${y.toFixed(1)}" width="${barW.toFixed(1)}" height="${h.toFixed(1)}" rx="2" fill="${color}" opacity="${isSel ? '1' : '0.82'}" ${isSel ? 'stroke="var(--text-primary)" stroke-width="1.5"' : ''} />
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

function renderCycleBreakdownChart(ops, totalCycleS, selectedIdx) {
  if (!ops.length) return '';
  const maxS = Math.max(1, ...ops.map((o) => o.est_cycle_s || 0));
  const sumS = Math.max(totalCycleS || 0, ops.reduce((a, b) => a + (b.est_cycle_s || 0), 0), 0.1);

  const rows = ops
    .map((op, i) => {
      const s = op.est_cycle_s || 0;
      const pctW = Math.max(3, Math.min(100, (s / maxS) * 100));
      const share = Math.round((s / sumS) * 100);
      const isSel = i === selectedIdx;
      const barCls = `is-${op.overall_status}`;
      return `
        <button type="button" class="ph-cyc-row ${isSel ? 'is-selected' : ''}" data-chart-op-idx="${i}" title="${escapeHtml(`${op.step_title} (${op.op_kind}) — ${fmtTime(s)} (${share}%)`)}">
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
        <span class="ph-chart-legend">Total ${escapeHtml(fmtTime(totalCycleS))}</span>
      </div>
      <div class="ph-cyc-list">${rows}</div>
    </div>
  `;
}

/* ===== MAIN CONTROLLER CLASS ===== */

export class ClearNCHealthPanel {
  constructor(mountEl, { onApplyPatch, onJumpToLine, onSelectStep } = {}) {
    this.mountEl = mountEl;
    this.onApplyPatch = onApplyPatch || (() => {});
    this.onJumpToLine = onJumpToLine || (() => {});
    this.onSelectStep = onSelectStep || (() => {});

    this.report = null;
    this.selectedOpIdx = -1;
    this.draftByOpKey = new Map(); // opKey -> { speed, feed, doc, dirty, activePreset }
    this.autoTuneProfile = 'balanced'; // 'safe' | 'balanced' | 'fast'
  }

  _opKey(op) {
    return `${op.setup_index}:${op.step_index}:${op.op_kind}:${op.source_line}`;
  }

  setReport(report) {
    this.report = report || null;
    // Clear drafts whose ops disappeared or were freshly updated by compile
    this.draftByOpKey.clear();
    if (!this.report || !Array.isArray(this.report.ops) || this.report.ops.length === 0) {
      this.selectedOpIdx = -1;
    } else if (this.selectedOpIdx >= this.report.ops.length) {
      this.selectedOpIdx = 0;
    }
    this.render();
  }

  selectByStep(setupIndex, stepIndex) {
    if (!this.report?.ops?.length) return;
    const idx = this.report.ops.findIndex(
      (o) => o.setup_index === setupIndex && o.step_index === stepIndex
    );
    if (idx >= 0 && idx !== this.selectedOpIdx) {
      this.selectedOpIdx = idx;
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
      `Updated ${op.op_kind} (Step ${op.step_index})`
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

    const opsHtml = r.ops
      .map((op, idx) => {
        const isSel = idx === this.selectedOpIdx;
        const stCls = `is-${op.overall_status}`;
        const loadChipCls = op.spindle_load_pct > 90 ? 'is-risk' : op.spindle_load_pct > 70 ? 'is-caution' : 'is-optimal';
        const deflChipCls = op.deflection_status ? `is-${op.deflection_status}` : deflectionClassFor(op, op.deflection_um);

        return `
          <div class="ph-op-card ${stCls} ${isSel ? 'is-expanded' : ''}" data-op-idx="${idx}">
            <div class="ph-op-header" data-action="toggle-op" data-op-idx="${idx}">
              <div class="ph-op-title-row">
                <span class="ph-status-dot ${stCls}" title="${escapeHtml(overallStatusLabel(op.overall_status))}"></span>
                <span class="ph-op-step">S${op.step_index}</span>
                <span class="ph-op-title">${escapeHtml(op.step_title)}</span>
                <span class="ph-op-kind">${escapeHtml(op.op_kind)}</span>
                <span class="ph-op-tool">${escapeHtml(op.tool_summary)}</span>
              </div>
              <div class="ph-op-metrics">
                <span class="ph-chip ${loadChipCls}" title="Spindle Load">${op.spindle_load_pct.toFixed(0)}% load</span>
                <span class="ph-chip ${deflChipCls}" title="Predicted Deflection">${op.deflection_um.toFixed(1)} µm</span>
                <span class="ph-chip" title="Estimated Step Time">${escapeHtml(fmtTime(op.est_cycle_s))}</span>
                <span class="ph-chevron">${isSel ? '▾' : '▸'}</span>
              </div>
            </div>

            <div class="ph-bullets-grid" data-action="toggle-op" data-op-idx="${idx}">
              ${renderMiniBulletGauge('Speed', op.speed)}
              ${renderMiniBulletGauge('Feed', op.feed)}
              ${renderMiniBulletGauge(op.doc ? (op.doc.label === 'Axial Stepdown' ? 'Stepdown' : op.doc.label === 'Depth of Cut' ? 'DOC' : op.doc.label) : 'DOC', op.doc)}
            </div>

            ${
              op.overall_status !== 'optimal'
                ? `<div class="ph-op-note ${stCls}">${escapeHtml(op.summary_note)}</div>`
                : ''
            }

            ${isSel ? this._renderTuner(op, idx) : ''}
          </div>
        `;
      })
      .join('');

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
            <div class="ph-kpi">
              <div class="ph-kpi-lbl">Process Health</div>
              <div class="ph-kpi-counts">
                <span class="is-optimal">${r.optimal_count} Opt</span>
                <span class="ph-dot-sep">·</span>
                <span class="is-caution">${r.caution_count} Warn</span>
                <span class="ph-dot-sep">·</span>
                <span class="is-risk">${r.risk_count} Risk</span>
              </div>
            </div>
          </div>
        </div>

        <div class="ph-charts-grid">
          ${renderThresholdBarChart({
            title: 'Spindle Load (%)',
            unit: '%',
            ops: r.ops,
            selectedIdx: this.selectedOpIdx,
            getValue: (o) => o.spindle_load_pct || 0,
            warnThresh: 70,
            riskThresh: 90,
            yCeilingMin: 100,
            chartKey: 'load',
          })}
          ${renderThresholdBarChart({
            title: 'Part / Tool Deflection (µm)',
            unit: 'µm',
            ops: r.ops,
            selectedIdx: this.selectedOpIdx,
            getValue: (o) => o.deflection_um || 0,
            getStatus: (o, v) => o.deflection_status || (deflectionClassFor(o, v).replace('is-', '')),
            warnThresh: 25,
            riskThresh: 50,
            yCeilingMin: 60,
            chartKey: 'deflection',
          })}
          ${renderCycleBreakdownChart(r.ops, r.total_cycle_s, this.selectedOpIdx)}
        </div>

        <div class="ph-ops-section">
          <div class="ph-section-head">
            <span>Operating Windows &amp; Live Parameter Tuner</span>
            <span class="ph-section-hint">Click any bar or step to tune Speed, Feed &amp; DOC into the green zone</span>
          </div>
          <div class="ph-ops-list">${opsHtml}</div>
        </div>
      </div>
    `;

    this._bindEvents();
  }

  _selectAndScrollToOp(idx) {
    if (!this.report?.ops?.[idx]) return;
    this.selectedOpIdx = idx;
    const op = this.report.ops[idx];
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

    // Auto-Tune All button
    root.querySelector('[data-action="autotune-all"]')?.addEventListener('click', () => {
      this._autoTuneAll(this.autoTuneProfile);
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
