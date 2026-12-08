/**
 * ClearNC Studio Opt-In Failed-Program Review Submission
 *
 * 100% zero-server design compatible with GitHub Pages & offline usage:
 * - Programs stay strictly local in the user's browser by default.
 * - Nothing is ever uploaded automatically.
 * - When the user explicitly opts in, generates a crisp Markdown diagnostic report
 *   (with editable/redactable `.cnc` source) and offers:
 *     1. Open Pre-Filled GitHub Issue (auto-copies full report to clipboard if URL > 6000 chars)
 *     2. Download Review Report (.md)
 *     3. Copy Report to Clipboard
 *
 * Zero external dependencies. Self-contained ES module.
 */

export const DEFAULT_GITHUB_REPO = 'primeformlabs/clearnc';
export const DEFAULT_ISSUE_LABELS = ['program-review'];
export const DEFAULT_MAX_URL_LENGTH = 6000;

export const PRIVACY_NOTICE_TEXT =
  '100% Local-Only by Default — Your .cnc programs stay strictly in your browser and are never uploaded to any server unless you explicitly click Submit below.';

const FLAVOR_LABELS = {
  mill_3axis: '3-Axis Milling',
  mill_5axis: '5-Axis Milling',
  lathe: 'CNC Lathe',
  mill_turn: 'Multi-Tasking Mill-Turn',
};

const PICKUP_MODE_LABELS = {
  manual: 'Manual (M00 Checklist)',
  guided_macro: 'Guided Macro (#3006 / G10 L2)',
  probe: 'Automated 3D Probe',
};

function escapeHtml(str) {
  return String(str ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;')
    .replace(/'/g, '&#39;');
}

function fmtNum(val, digits = 3) {
  const n = Number(val);
  if (!Number.isFinite(n)) return '—';
  return n.toFixed(digits);
}

function safeFence(content, lang = 'cnc') {
  const text = String(content ?? '').replace(/\r\n?/g, '\n').trimEnd();
  // Avoid breaking Markdown fence if source somehow contains triple backticks
  const fence = text.includes('```') ? '````' : '```';
  return `${fence}${lang}\n${text}\n${fence}`;
}

function summarizeFindings(payload = {}) {
  const diagnostics = Array.isArray(payload.diagnostics) ? payload.diagnostics : [];
  const simCollisions = Array.isArray(payload.simulation?.collisions)
    ? payload.simulation.collisions
    : [];
  const gv = payload.gcodeVerification || null;
  const gouges = Array.isArray(gv?.gouges) ? gv.gouges : [];
  const gcIssues = Array.isArray(gv?.issues) ? gv.issues : [];
  const cert = payload.certification || null;
  const certFailures = Array.isArray(cert?.failures) ? cert.failures : [];
  const certFailed = Boolean(cert && cert.status === 'failed');

  const errors = diagnostics.filter((d) => d?.severity === 'error');
  const warnings = diagnostics.filter((d) => d?.severity === 'warning');
  const simDiagErrors = diagnostics.filter(
    (d) => typeof d?.code === 'string' && d.code.startsWith('CNC-SIM')
  );
  const gougeDiagErrors = diagnostics.filter((d) => d?.code === 'CNC-GC06');

  const crashCount = Math.max(
    Number(payload.simulation?.collision_count || 0),
    simCollisions.length,
    simDiagErrors.length
  );
  const gougeCount = Math.max(
    Number(gv?.part_gouges_total || 0),
    gouges.length,
    gougeDiagErrors.length
  );
  const gcErrorCount = gv && !gv.ok ? Math.max(Number(gv.error_count || 0), gcIssues.filter((i) => i?.severity === 'error').length) : 0;

  return {
    diagnostics,
    errors,
    warnings,
    simCollisions,
    simDiagErrors,
    gv,
    gouges,
    gcIssues,
    cert,
    certFailures,
    certFailed,
    crashCount,
    gougeCount,
    gcErrorCount,
  };
}

/**
 * Generate a concise, descriptive default GitHub issue title for a review payload.
 * @param {object} payload
 * @returns {string}
 */
export function buildDefaultIssueTitle(payload = {}) {
  const f = summarizeFindings(payload);
  const fileName = payload.fileName || 'program.cnc';
  const flavor = f.cert?.flavor || payload.flavor || 'mill_3axis';
  const controller = f.cert?.controller || payload.machineId || payload.controller || payload.machineName || 'default';
  const machine = payload.machineName || payload.machineId || payload.controller || '';

  if (f.certFailed) {
    const ruleCode = f.certFailures[0]?.code || 'CERTIFICATION_FAILED';
    const title = `[Certification Failure] ${ruleCode} — ${flavor} / ${controller}`;
    return title.length > 120 ? `${title.slice(0, 117)}...` : title;
  }

  const parts = [];
  if (f.crashCount > 0) parts.push(`${f.crashCount} crash${f.crashCount === 1 ? '' : 'es'}`);
  if (f.gougeCount > 0) parts.push(`${f.gougeCount} gouge${f.gougeCount === 1 ? '' : 's'}`);
  if (f.errors.length > 0 && parts.length === 0) {
    parts.push(`${f.errors.length} error${f.errors.length === 1 ? '' : 's'}`);
  } else if (f.gcErrorCount > 0 && parts.length === 0) {
    parts.push(`G-code verify failed (${f.gcErrorCount})`);
  }

  const issuePart = parts.length > 0 ? `: ${parts.join(', ')}` : '';
  const machinePart = machine ? ` (${machine})` : '';
  const title = `[Program Review] ${fileName}${issuePart}${machinePart}`;
  return title.length > 120 ? `${title.slice(0, 117)}...` : title;
}

/**
 * Build a crisp, structured Markdown diagnostic report for a ClearNC program.
 *
 * @param {object} payload
 * @param {string} [payload.version='v0.18.15']
 * @param {string} [payload.fileName='untitled.cnc']
 * @param {string} [payload.flavor='mill_3axis']
 * @param {string} [payload.machineId]
 * @param {string} [payload.machineName]
 * @param {string} [payload.controller]
 * @param {string} [payload.pickupMode='manual']
 * @param {boolean} [payload.optimize=true]
 * @param {string} [payload.source='']
 * @param {object[]} [payload.diagnostics=[]]
 * @param {object|null} [payload.simulation=null]
 * @param {object|null} [payload.gcodeVerification=null]
 * @param {string} [payload.userNote='']
 * @param {boolean} [payload.includeSource=true]
 * @returns {string}
 */
export function buildReviewReport(payload = {}) {
  const {
    version = 'v0.18.15',
    fileName = 'untitled.cnc',
    flavor = 'mill_3axis',
    machineId = '',
    machineName = '',
    controller = '',
    pickupMode = 'manual',
    optimize = true,
    source = '',
    userNote = '',
    includeSource = true,
  } = payload;

  const f = summarizeFindings(payload);
  const flavorLabel = FLAVOR_LABELS[flavor] ? `${FLAVOR_LABELS[flavor]} (\`${flavor}\`)` : `\`${flavor || 'unknown'}\``;
  const machineDesc = machineName
    ? machineId && machineId !== machineName
      ? `${machineName} (\`${machineId}\`)`
      : machineName
    : machineId || controller || 'Default';
  const controllerLine = controller && controller !== machineId && controller !== machineName
    ? ` / Controller: \`${controller}\``
    : '';
  const pickupLabel = PICKUP_MODE_LABELS[pickupMode] || pickupMode || 'manual';
  const batchLabel = optimize === false ? 'Strict Order (tool batching off)' : 'Batched Tools (dependency-safe)';

  const lines = [];
  lines.push('## ClearNC Program Review Report');
  lines.push('');
  lines.push('### Environment');
  lines.push(`- **ClearNC Version:** \`${version}\``);
  lines.push(`- **Program File:** \`${fileName}\``);
  lines.push(`- **Flavor:** ${flavorLabel}`);
  lines.push(`- **Machine / Controller:** ${machineDesc}${controllerLine}`);
  lines.push(`- **Datum Pickup Mode:** ${pickupLabel}`);
  lines.push(`- **Tool-Change Batching:** ${batchLabel}`);
  lines.push('');

  // High-level summary counts
  lines.push('### Diagnostic Summary');
  lines.push(`- **Compile / Validation Errors:** ${f.errors.length} error(s), ${f.warnings.length} warning(s)`);
  lines.push(`- **Simulation Collisions (\`CNC-SIM*\`):** ${f.crashCount}`);
  lines.push(`- **Part Gouges (\`CNC-GC06\`):** ${f.gougeCount}`);
  if (f.gv) {
    const gvStatus = f.gv.ok ? 'PASS' : `FAILED (${f.gcErrorCount} error(s))`;
    const moves = f.gv.total_replayed_moves ?? 0;
    const maxDev = fmtNum(f.gv.max_deviation_mm ?? 0, 3);
    lines.push(
      `- **Post-G-Code Verification:** ${gvStatus} · ${moves} replayed moves · max Δ ${maxDev} mm · ${f.gv.sim_collisions_total || 0} replay crash(es)`
    );
  } else {
    lines.push('- **Post-G-Code Verification:** Not run / unavailable');
  }
  if (f.cert) {
    const engLabel = f.cert.engine_label || f.cert.engine || 'unknown';
    const certStatus =
      f.cert.status === 'certified'
        ? `CERTIFIED (${engLabel})`
        : f.cert.status === 'failed'
          ? `FAILED (${f.certFailures.length || 1} violation(s) via ${engLabel})`
          : `UNSUPPORTED (${engLabel})`;
    lines.push(
      `- **Formal Certification:** ${certStatus} · ${f.cert.sections_checked ?? 0} setup(s) · ${f.cert.blocks_checked ?? 0} block(s)`
    );
    if (f.cert.envelope_summary) {
      lines.push(`- **Safety Envelope:** \`${f.cert.envelope_summary}\``);
    }
  }
  lines.push('');

  // Formal Certification Failures & CLI Repro
  if (f.certFailed && f.certFailures.length > 0) {
    lines.push('### Formal Certification Violations');
    for (const fail of f.certFailures) {
      const setupTxt = fail.setup || 'main';
      const lineTxt = fail.line > 0 ? `L${fail.line}` : 'Program';
      lines.push(
        `- **\`${fail.code || 'SAFETY_VIOLATION'}\`** in \`${setupTxt}\` **${lineTxt}**: ${fail.message || 'Safety invariant violated'}`
      );
      if (fail.gcode_line) {
        lines.push(`  - Offending G-code: \`${fail.gcode_line}\``);
      }
      if (Array.isArray(fail.context) && fail.context.length > 0) {
        const ctxLines = fail.context.map((c) => {
          const mark = c.is_error ? '>>>' : '   ';
          const num = String(c.line ?? '').padStart(4, ' ');
          return `${mark} ${num} | ${c.text ?? ''}`;
        });
        lines.push(safeFence(ctxLines.join('\n'), 'gcode'));
      }
    }
    lines.push('');
    const reproCmd =
      f.cert?.cli_repro_cmd ||
      `clearnc certify ${fileName} --controller ${controller || machineId || 'default'}`;
    lines.push('### CLI Reproduction Command');
    lines.push(safeFence(reproCmd, 'bash'));
    lines.push('');
  }

  // User note
  const trimmedNote = String(userNote || '').trim();
  if (trimmedNote) {
    lines.push('### User Notes (What Happened / Expected Behavior)');
    lines.push(trimmedNote);
    lines.push('');
  }

  // Simulation Crashes (CNC-SIM*)
  if (f.simCollisions.length > 0 || f.simDiagErrors.length > 0) {
    lines.push('### Simulation Crashes (`CNC-SIM*`)');
    if (f.simCollisions.length > 0) {
      for (const c of f.simCollisions) {
        const code = c.code || 'CNC-SIM';
        const kind = c.kind ? ` (${c.kind})` : '';
        const loc = c.source_line > 0 ? `L${c.source_line}` : 'Program';
        const stepCtx = [c.setup_title || (c.setup_index ? `Setup ${c.setup_index}` : ''), c.step_title || (c.step_index ? `Step ${c.step_index}` : '')]
          .filter(Boolean)
          .join(' → ');
        const toolStr = c.tool_name ? ` · tool \`${c.tool_name}\`` : '';
        const coords =
          Number.isFinite(Number(c.x)) && Number.isFinite(Number(c.z))
            ? ` · pos (${fmtNum(c.x, 2)}, ${fmtNum(c.y ?? 0, 2)}, ${fmtNum(c.z, 2)} mm)`
            : '';
        lines.push(
          `- **\`${code}\`**${kind} at **${loc}**${stepCtx ? ` [${stepCtx}]` : ''}${toolStr}${coords}: ${c.message || 'Collision detected'}`
        );
      }
    } else {
      for (const d of f.simDiagErrors) {
        const loc = d.span?.line > 0 ? `L${d.span.line}:${d.span.column || 1}` : 'Program';
        lines.push(`- **\`${d.code}\`** at **${loc}**: ${d.message}`);
      }
    }
    lines.push('');
  }

  // Part Gouges (CNC-GC06)
  if (f.gouges.length > 0) {
    lines.push('### Part Gouges (`CNC-GC06`)');
    for (const g of f.gouges) {
      const progKey = g.program_key || 'main';
      const ncLine = g.gcode_line > 0 ? `NC L${g.gcode_line}` : 'NC line unknown';
      const srcLine = g.source_line > 0 ? ` (ClearNC L${g.source_line})` : '';
      const depth = Number.isFinite(Number(g.depth_mm)) ? `${fmtNum(g.depth_mm, 3)} mm` : 'unknown depth';
      const pos =
        Array.isArray(g.position_xyz) && g.position_xyz.length === 3
          ? ` at (${fmtNum(g.position_xyz[0], 2)}, ${fmtNum(g.position_xyz[1], 2)}, ${fmtNum(g.position_xyz[2], 2)} mm)`
          : '';
      lines.push(
        `- **\`CNC-GC06\`** in \`${progKey}\` **${ncLine}**${srcLine} — depth **${depth}**${pos}: ${g.message || g.rule || 'Finished-part gouge'}`
      );
    }
    lines.push('');
  }

  // G-code verification issues (non-gouge or when gouges list wasn't populated separately)
  const nonGougeGcIssues = f.gcIssues.filter((i) => !(i?.code === 'CNC-GC06' && f.gouges.length > 0));
  if (nonGougeGcIssues.length > 0) {
    lines.push('### G-Code Verification Issues');
    for (const iss of nonGougeGcIssues) {
      const progKey = iss.program_key || 'main';
      const ncLine = iss.gcode_line > 0 ? `NC L${iss.gcode_line}` : 'Program';
      const sev = String(iss.severity || 'error').toUpperCase();
      lines.push(
        `- **${sev} \`${iss.code || 'CNC-GC'}\`** in \`${progKey}\` **${ncLine}**: ${iss.message || ''}${iss.hint ? ` *(Hint: ${iss.hint})*` : ''}`
      );
    }
    lines.push('');
  }

  // Compiler / Validation diagnostics
  if (f.diagnostics.length > 0) {
    lines.push('### Diagnostics');
    for (const d of f.diagnostics) {
      const sev = String(d.severity || 'error').toUpperCase();
      const code = d.code || 'CNC';
      const loc = d.span?.line > 0 ? `L${d.span.line}:${d.span.column || 1}` : 'Program';
      const ctx = [d.setup, d.step].filter(Boolean).join(' → ');
      const ctxStr = ctx ? ` [${ctx}]` : '';
      const hintStr = d.hint ? ` *(Hint: ${d.hint})*` : '';
      lines.push(`- **${sev} \`${code}\`** (${loc}${ctxStr}): ${d.message || ''}${hintStr}`);
    }
    lines.push('');
  }

  // Source code section
  lines.push('### ClearNC Source (`.cnc`)');
  if (includeSource === false) {
    lines.push('_(Source code omitted by user)_');
  } else if (String(source || '').trim()) {
    lines.push(safeFence(source, 'cnc'));
  } else {
    lines.push('_(Empty source)_');
  }

  return lines.join('\n');
}

/**
 * Build a pre-filled GitHub New Issue URL.
 *
 * If the fully encoded URL exceeds `maxUrlLength` (default 6000 chars), automatically falls
 * back to a compact summary body with an explicit prompt to paste the auto-copied full report
 * and sets `truncated: true`.
 *
 * @param {object} params
 * @param {string} params.title
 * @param {string} params.body
 * @param {string} [params.repo='primeformlabs/clearnc']
 * @param {string[]} [params.labels=['program-review']]
 * @param {number} [params.maxUrlLength=6000]
 * @returns {{ url: string, truncated: boolean, length: number }}
 */
export function buildGitHubIssueUrl({
  title = '[Program Review]',
  body = '',
  repo = DEFAULT_GITHUB_REPO,
  labels = DEFAULT_ISSUE_LABELS,
  maxUrlLength = DEFAULT_MAX_URL_LENGTH,
} = {}) {
  const cleanRepo = String(repo || DEFAULT_GITHUB_REPO).replace(/^\/+|\/+$/g, '');
  const baseUrl = `https://github.com/${cleanRepo}/issues/new`;
  const labelList = Array.isArray(labels)
    ? labels.map((l) => String(l).trim()).filter(Boolean)
    : typeof labels === 'string' && labels.trim()
      ? [labels.trim()]
      : [];

  const encodeUrl = (bodyText) => {
    const params = [];
    if (title) params.push(`title=${encodeURIComponent(String(title))}`);
    if (labelList.length > 0) params.push(`labels=${encodeURIComponent(labelList.join(','))}`);
    if (bodyText) params.push(`body=${encodeURIComponent(String(bodyText))}`);
    return `${baseUrl}?${params.join('&')}`;
  };

  const fullUrl = encodeUrl(body);
  if (fullUrl.length <= maxUrlLength) {
    return { url: fullUrl, truncated: false, length: fullUrl.length };
  }

  // Strip the fenced .cnc source section first to build a crisp summary body
  const pasteNotice = [
    '> **Note:** The full review report (including `.cnc` source) exceeded GitHub URL length limits and has been **copied to your clipboard**.',
    '> Please press **Ctrl+V / Cmd+V** below to paste the full report, or attach the downloaded `.md` report file.',
  ].join('\n');

  const sourceMarker = '### ClearNC Source';
  const markerIdx = String(body).indexOf(sourceMarker);
  let summaryPart = markerIdx !== -1 ? String(body).slice(0, markerIdx).trimEnd() : String(body);

  let fallbackBody = `${pasteNotice}\n\n${summaryPart}\n\n### ClearNC Source (\`.cnc\`)\n<!-- Paste full copied report or .cnc source here -->`;
  let fallbackUrl = encodeUrl(fallbackBody);

  // If even the summary exceeds maxUrlLength (e.g., hundreds of diagnostics), trim summary cleanly
  if (fallbackUrl.length > maxUrlLength) {
    const overhead = encodeUrl(`${pasteNotice}\n\n...\n\n<!-- Paste full copied report here -->`).length;
    const budget = Math.max(0, maxUrlLength - overhead - 40);
    // Binary search largest prefix of summaryPart that fits encoded budget
    let lo = 0;
    let hi = summaryPart.length;
    while (lo < hi) {
      const mid = Math.ceil((lo + hi) / 2);
      const candidate = `${pasteNotice}\n\n${summaryPart.slice(0, mid).trimEnd()}\n\n_(Summary truncated — paste full report from clipboard below)_`;
      if (encodeUrl(candidate).length <= maxUrlLength) {
        lo = mid;
      } else {
        hi = mid - 1;
      }
    }
    if (budget > 0 && lo > 0) {
      fallbackBody = `${pasteNotice}\n\n${summaryPart.slice(0, lo).trimEnd()}\n\n_(Summary truncated — paste full report from clipboard below)_`;
    } else {
      fallbackBody = pasteNotice;
    }
    fallbackUrl = encodeUrl(fallbackBody);
  }

  return {
    url: fallbackUrl,
    truncated: true,
    length: fallbackUrl.length,
  };
}

/* ============================================================================
 * Self-Contained Themed Modal (Shadow DOM & Light/Dark Compatible)
 * ========================================================================== */

export const REVIEW_MODAL_CSS = /* css */ `
.cnr-backdrop {
  position: fixed;
  inset: 0;
  z-index: 9999;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 16px;
  background: rgba(0, 0, 0, 0.68);
  backdrop-filter: blur(3px);
  font-family: -apple-system, BlinkMacSystemFont, "SF Pro Text", "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif;
  color: var(--text-primary, #ededec);
}

.cnr-modal {
  width: min(760px, 100%);
  max-height: min(90vh, 860px);
  display: flex;
  flex-direction: column;
  background: var(--bg-surface, #0d0d0f);
  color: var(--text-primary, #ededec);
  border: 1px solid var(--border-strong, #303136);
  border-radius: var(--radius, 6px);
  box-shadow: var(--shadow, 0 18px 48px rgba(0, 0, 0, 0.6));
  overflow: hidden;
}

.cnr-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 13px 16px;
  background: var(--bg-elevated, #121214);
  border-bottom: 1px solid var(--border, #1f2023);
}

.cnr-title {
  margin: 0;
  font-size: 14.5px;
  font-weight: 600;
  color: var(--text-primary, #ededec);
  display: flex;
  align-items: center;
  gap: 8px;
}

.cnr-close {
  appearance: none;
  border: 1px solid var(--border, #1f2023);
  background: transparent;
  color: var(--text-secondary, #9d9ea3);
  width: 28px;
  height: 28px;
  border-radius: var(--radius-sm, 4px);
  cursor: pointer;
  font-size: 16px;
  line-height: 1;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}
.cnr-close:hover {
  background: var(--bg-hover, #17171a);
  color: var(--text-primary, #ededec);
}

.cnr-body {
  padding: 14px 16px;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.cnr-privacy-banner {
  padding: 10px 12px;
  border-radius: var(--radius-sm, 4px);
  background: var(--green-bg, rgba(76, 194, 131, 0.11));
  border: 1px solid color-mix(in srgb, var(--green, #4cc283) 40%, transparent);
  color: var(--text-primary, #ededec);
  font-size: 12.5px;
  line-height: 1.45;
}
.cnr-privacy-banner strong {
  color: var(--green, #4cc283);
}

.cnr-summary-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
}

.cnr-chip {
  font-family: var(--font-mono, monospace);
  font-size: 11px;
  font-weight: 600;
  padding: 3px 8px;
  border-radius: 999px;
  background: var(--bg-elevated, #121214);
  border: 1px solid var(--border, #1f2023);
  color: var(--text-secondary, #9d9ea3);
}
.cnr-chip.is-error {
  color: var(--red, #f0645a);
  background: var(--red-bg, rgba(240, 100, 90, 0.12));
  border-color: transparent;
}
.cnr-chip.is-warn {
  color: var(--amber, #e0b341);
  background: var(--amber-bg, rgba(224, 179, 65, 0.12));
  border-color: transparent;
}
.cnr-chip.is-ok {
  color: var(--green, #4cc283);
  background: var(--green-bg, rgba(76, 194, 131, 0.11));
  border-color: transparent;
}

.cnr-field {
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.cnr-label-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
}

.cnr-label {
  font-size: 12px;
  font-weight: 600;
  color: var(--text-secondary, #9d9ea3);
}

.cnr-hint {
  font-size: 11.5px;
  color: var(--text-muted, #66686e);
}

.cnr-checkbox-row {
  display: inline-flex;
  align-items: center;
  gap: 7px;
  font-size: 12.5px;
  font-weight: 600;
  color: var(--text-primary, #ededec);
  cursor: pointer;
  user-select: none;
}
.cnr-checkbox-row input[type="checkbox"] {
  accent-color: var(--accent, #ededec);
  width: 15px;
  height: 15px;
  cursor: pointer;
}

.cnr-textarea {
  width: 100%;
  box-sizing: border-box;
  border-radius: var(--radius-sm, 4px);
  border: 1px solid var(--border-strong, #303136);
  background: var(--bg-app, #0a0a0b);
  color: var(--text-primary, #ededec);
  padding: 9px 11px;
  font-size: 12.5px;
  line-height: 1.45;
  resize: vertical;
  outline: none;
}
.cnr-textarea:focus {
  border-color: var(--accent, #ededec);
  box-shadow: 0 0 0 2px var(--accent-bg, rgba(237, 237, 236, 0.08));
}
.cnr-textarea.cnr-source-input {
  font-family: var(--font-mono, monospace);
  font-size: 12px;
  min-height: 170px;
  max-height: 300px;
  tab-size: 2;
  white-space: pre;
  overflow: auto;
}
.cnr-textarea.is-disabled {
  opacity: 0.45;
}

.cnr-foot {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: 12px 16px;
  background: var(--bg-elevated, #121214);
  border-top: 1px solid var(--border, #1f2023);
}

.cnr-status {
  font-size: 12px;
  color: var(--text-secondary, #9d9ea3);
  min-height: 16px;
}
.cnr-status.is-ok {
  color: var(--green, #4cc283);
}
.cnr-status.is-warn {
  color: var(--amber, #e0b341);
}

.cnr-actions {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 8px;
  flex-wrap: wrap;
}

.cnr-btn {
  appearance: none;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
  height: 33px;
  padding: 0 13px;
  border-radius: var(--radius-sm, 4px);
  border: 1px solid var(--border-strong, #303136);
  background: var(--bg-surface, #0d0d0f);
  color: var(--text-primary, #ededec);
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
  transition: background 0.12s ease, border-color 0.12s ease, color 0.12s ease;
}
.cnr-btn:hover {
  background: var(--bg-hover, #17171a);
  border-color: var(--hover-border, #4a4c52);
}

.cnr-btn-primary {
  background: var(--accent-strong, #ededec);
  border-color: var(--accent-strong, #ededec);
  color: var(--on-accent, #0a0a0b);
  font-weight: 600;
}
.cnr-btn-primary:hover {
  background: var(--accent-hover, #ffffff);
  border-color: var(--accent-hover, #ffffff);
  color: var(--on-accent, #0a0a0b);
}
`;

/**
 * Pure HTML renderer for the opt-in Review Submission modal.
 * All dynamic strings are safely HTML-escaped.
 *
 * @param {object} payload
 * @param {{ titleId?: string, includeSource?: boolean }} [options]
 * @returns {string}
 */
export function renderReviewModalHtml(payload = {}, options = {}) {
  const f = summarizeFindings(payload);
  const titleId = options.titleId || 'cnr-review-modal-title';
  const includeSource = options.includeSource !== false;
  const fileName = payload.fileName || 'untitled.cnc';
  const machineLabel = payload.machineName || payload.machineId || payload.controller || 'Default';
  const noteVal = payload.userNote || '';
  const sourceVal = payload.source || '';

  const chips = [
    `<span class="cnr-chip">${escapeHtml(fileName)}</span>`,
    `<span class="cnr-chip">${escapeHtml(machineLabel)}</span>`,
  ];
  if (f.certFailed) {
    const cnt = f.certFailures.length || 1;
    chips.push(`<span class="cnr-chip is-error">Certification Failed (${cnt})</span>`);
  } else if (f.cert?.status === 'certified') {
    const certTag = f.cert.engine === 'lean4_kernel' ? 'Lean 4 Certified' : 'Safety Gate Certified';
    chips.push(`<span class="cnr-chip is-ok">${certTag}</span>`);
  }
  if (f.crashCount > 0) {
    chips.push(`<span class="cnr-chip is-error">${f.crashCount} Crash${f.crashCount === 1 ? '' : 'es'}</span>`);
  }
  if (f.gougeCount > 0) {
    chips.push(`<span class="cnr-chip is-error">${f.gougeCount} Part Gouge${f.gougeCount === 1 ? '' : 's'}</span>`);
  }
  if (f.errors.length > 0) {
    chips.push(`<span class="cnr-chip is-error">${f.errors.length} Error${f.errors.length === 1 ? '' : 's'}</span>`);
  } else if (f.warnings.length > 0) {
    chips.push(`<span class="cnr-chip is-warn">${f.warnings.length} Warning${f.warnings.length === 1 ? '' : 's'}</span>`);
  } else if (f.crashCount === 0 && f.gougeCount === 0 && !f.certFailed) {
    chips.push('<span class="cnr-chip is-ok">0 Errors</span>');
  }

  return `
    <div class="cnr-modal" role="dialog" aria-modal="true" aria-labelledby="${escapeHtml(titleId)}">
      <div class="cnr-head">
        <h2 class="cnr-title" id="${escapeHtml(titleId)}">Submit Program for ClearNC Review</h2>
        <button type="button" class="cnr-close" data-cnr-action="close" aria-label="Close review modal">&times;</button>
      </div>

      <div class="cnr-body">
        <div class="cnr-privacy-banner" role="note">
          <strong>100% Local-Only by Default</strong> — Your <code>.cnc</code> programs stay strictly in your browser and are never uploaded to any server unless you explicitly click Submit below.
        </div>

        <div class="cnr-summary-chips">${chips.join('')}</div>

        <div class="cnr-field">
          <div class="cnr-label-row">
            <label class="cnr-label" for="cnr-user-note">What happened / expected behavior? (optional)</label>
            <span class="cnr-hint">Describe the bug, false-positive crash/gouge, or controller issue</span>
          </div>
          <textarea
            id="cnr-user-note"
            class="cnr-textarea"
            data-cnr-el="note"
            rows="3"
            placeholder="Example: Expected finish pass to clear the shoulder, or controller rejected G84 tap line..."
          >${escapeHtml(noteVal)}</textarea>
        </div>

        <div class="cnr-field">
          <div class="cnr-label-row">
            <label class="cnr-checkbox-row">
              <input type="checkbox" data-cnr-el="include-source"${includeSource ? ' checked' : ''} />
              <span>Include <code>.cnc</code> source code</span>
            </label>
            <span class="cnr-hint">Editable — redact part names or proprietary dimensions before sharing</span>
          </div>
          <textarea
            class="cnr-textarea cnr-source-input${includeSource ? '' : ' is-disabled'}"
            data-cnr-el="source"
            spellcheck="false"
            aria-label="Editable ClearNC source preview"
            ${includeSource ? '' : 'disabled'}
          >${escapeHtml(sourceVal)}</textarea>
        </div>
      </div>

      <div class="cnr-foot">
        <div class="cnr-status" data-cnr-el="status" aria-live="polite"></div>
        <div class="cnr-actions">
          <button type="button" class="cnr-btn" data-cnr-action="copy">Copy Report</button>
          <button type="button" class="cnr-btn" data-cnr-action="download">Download Review Report (.md)</button>
          <button type="button" class="cnr-btn cnr-btn-primary" data-cnr-action="github">Open Pre-Filled GitHub Issue</button>
        </div>
      </div>
    </div>
  `;
}

export async function copyTextToClipboard(text) {
  if (typeof navigator !== 'undefined' && navigator.clipboard && typeof navigator.clipboard.writeText === 'function') {
    try {
      await navigator.clipboard.writeText(text);
      return true;
    } catch (_e) {
      // Fallback below
    }
  }
  if (typeof document !== 'undefined') {
    try {
      const ta = document.createElement('textarea');
      ta.value = text;
      ta.style.position = 'fixed';
      ta.style.opacity = '0';
      document.body.appendChild(ta);
      ta.select();
      const ok = document.execCommand('copy');
      ta.remove();
      return Boolean(ok);
    } catch (_e) {
      return false;
    }
  }
  return false;
}

function triggerMarkdownDownload(filename, markdown) {
  if (typeof document === 'undefined' || typeof Blob === 'undefined' || typeof URL === 'undefined') {
    return false;
  }
  const blob = new Blob([String(markdown ?? '')], { type: 'text/markdown;charset=utf-8' });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename;
  a.style.display = 'none';
  document.body.appendChild(a);
  a.click();
  a.remove();
  setTimeout(() => {
    try {
      URL.revokeObjectURL(url);
    } catch (_e) { /* ignore */ }
  }, 100);
  return true;
}

/**
 * Mount and open an accessible, themed Opt-In Review Submission modal inside Studio's shadow DOM
 * (or any container element).
 *
 * @param {ShadowRoot|HTMLElement} hostRoot - Studio's `shadowRoot`, `.studio-root`, or `document.body`.
 * @param {object} payload - Report payload (version, fileName, flavor, machineId, machineName, controller, pickupMode, optimize, source, diagnostics, simulation, gcodeVerification, userNote).
 * @param {{ repo?: string, labels?: string[], maxUrlLength?: number, onClose?: () => void, onSubmit?: (info: { action: string, report: string, url?: string, truncated?: boolean }) => void }} [options]
 * @returns {{ close: () => void, getReport: () => string, element: HTMLElement }}
 */
export function openReviewSubmitModal(hostRoot, payload = {}, options = {}) {
  if (!hostRoot || typeof document === 'undefined') {
    throw new Error('openReviewSubmitModal requires a DOM hostRoot in a browser environment');
  }

  // Mount inside `.studio-root` when given Studio's shadowRoot so [data-theme="dark"|"light"] CSS tokens cascade cleanly
  const isShadow = typeof ShadowRoot !== 'undefined' && hostRoot instanceof ShadowRoot;
  const styleTarget = isShadow ? hostRoot : hostRoot.getRootNode?.() || document.head;
  const mountTarget =
    (hostRoot.querySelector && hostRoot.querySelector('.studio-root')) ||
    hostRoot;

  // Inject scoped modal CSS once per root
  const hasStyles =
    styleTarget &&
    typeof styleTarget.querySelector === 'function' &&
    styleTarget.querySelector('style[data-clearnc-review-styles]');
  if (!hasStyles && styleTarget && typeof styleTarget.appendChild === 'function') {
    const styleEl = document.createElement('style');
    styleEl.setAttribute('data-clearnc-review-styles', '1');
    styleEl.textContent = REVIEW_MODAL_CSS;
    styleTarget.appendChild(styleEl);
  }

  // Remove any previously open review modal in this mountTarget
  const existing = mountTarget.querySelector?.('.cnr-backdrop');
  if (existing) existing.remove();

  const previouslyFocused =
    (isShadow ? hostRoot.activeElement : null) || document.activeElement || null;

  const backdrop = document.createElement('div');
  backdrop.className = 'cnr-backdrop';
  backdrop.innerHTML = renderReviewModalHtml(payload, { includeSource: payload.includeSource !== false });
  mountTarget.appendChild(backdrop);

  const noteEl = backdrop.querySelector('[data-cnr-el="note"]');
  const includeSourceEl = backdrop.querySelector('[data-cnr-el="include-source"]');
  const sourceEl = backdrop.querySelector('[data-cnr-el="source"]');
  const statusEl = backdrop.querySelector('[data-cnr-el="status"]');
  const closeBtn = backdrop.querySelector('[data-cnr-action="close"]');
  const copyBtn = backdrop.querySelector('[data-cnr-action="copy"]');
  const downloadBtn = backdrop.querySelector('[data-cnr-action="download"]');
  const githubBtn = backdrop.querySelector('[data-cnr-action="github"]');

  const setStatus = (msg, cls = '') => {
    if (!statusEl) return;
    statusEl.textContent = msg;
    statusEl.className = `cnr-status ${cls}`.trim();
  };

  const getReport = () =>
    buildReviewReport({
      ...payload,
      userNote: noteEl ? noteEl.value : payload.userNote,
      source: sourceEl ? sourceEl.value : payload.source,
      includeSource: includeSourceEl ? includeSourceEl.checked : true,
    });

  const refreshSizeHint = () => {
    const report = getReport();
    const title = options.title || buildDefaultIssueTitle(payload);
    const { truncated } = buildGitHubIssueUrl({
      title,
      body: report,
      repo: options.repo || DEFAULT_GITHUB_REPO,
      labels: options.labels || DEFAULT_ISSUE_LABELS,
      maxUrlLength: options.maxUrlLength || DEFAULT_MAX_URL_LENGTH,
    });
    if (truncated) {
      setStatus(
        'Large report detected: clicking "Open Pre-Filled GitHub Issue" will auto-copy the full report to your clipboard for quick paste.',
        'is-warn'
      );
    } else {
      setStatus('Ready — nothing is sent until you click one of the actions below.', '');
    }
  };

  if (includeSourceEl && sourceEl) {
    includeSourceEl.addEventListener('change', () => {
      const enabled = includeSourceEl.checked;
      sourceEl.disabled = !enabled;
      sourceEl.classList.toggle('is-disabled', !enabled);
      refreshSizeHint();
    });
  }
  if (noteEl) noteEl.addEventListener('input', refreshSizeHint);
  if (sourceEl) sourceEl.addEventListener('input', refreshSizeHint);

  const onKeyDown = (e) => {
    if (e.key === 'Escape') {
      e.preventDefault();
      e.stopPropagation();
      close();
    }
  };

  const close = () => {
    document.removeEventListener('keydown', onKeyDown, true);
    backdrop.remove();
    if (previouslyFocused && typeof previouslyFocused.focus === 'function') {
      try {
        previouslyFocused.focus();
      } catch (_e) { /* ignore */ }
    }
    if (typeof options.onClose === 'function') {
      options.onClose();
    }
  };

  document.addEventListener('keydown', onKeyDown, true);

  backdrop.addEventListener('click', (e) => {
    if (e.target === backdrop) {
      close();
    }
  });
  if (closeBtn) closeBtn.addEventListener('click', close);

  if (copyBtn) {
    copyBtn.addEventListener('click', async () => {
      const report = getReport();
      const ok = await copyTextToClipboard(report);
      if (ok) {
        const old = copyBtn.textContent;
        copyBtn.textContent = 'Copied!';
        setStatus('Full Markdown review report copied to clipboard.', 'is-ok');
        setTimeout(() => {
          copyBtn.textContent = old;
        }, 1600);
      } else {
        setStatus('Clipboard access blocked — use "Download Review Report (.md)" instead.', 'is-warn');
      }
      if (typeof options.onSubmit === 'function') {
        options.onSubmit({ action: 'copy', report });
      }
    });
  }

  if (downloadBtn) {
    downloadBtn.addEventListener('click', () => {
      const report = getReport();
      const stem = String(payload.fileName || 'program')
        .replace(/\.cnc$/i, '')
        .replace(/[^A-Za-z0-9_-]/g, '_') || 'program';
      const filename = `${stem}-review-report.md`;
      triggerMarkdownDownload(filename, report);
      setStatus(`Downloaded ${filename} locally.`, 'is-ok');
      if (typeof options.onSubmit === 'function') {
        options.onSubmit({ action: 'download', report });
      }
    });
  }

  if (githubBtn) {
    githubBtn.addEventListener('click', async () => {
      const report = getReport();
      const title = options.title || buildDefaultIssueTitle(payload);
      const { url, truncated } = buildGitHubIssueUrl({
        title,
        body: report,
        repo: options.repo || DEFAULT_GITHUB_REPO,
        labels: options.labels || DEFAULT_ISSUE_LABELS,
        maxUrlLength: options.maxUrlLength || DEFAULT_MAX_URL_LENGTH,
      });

      if (truncated) {
        const copied = await copyTextToClipboard(report);
        setStatus(
          copied
            ? 'Full report copied to clipboard! Paste (Ctrl+V / Cmd+V) into the GitHub issue tab that just opened.'
            : 'Opened GitHub issue summary — copy or download the full .md report to attach.',
          copied ? 'is-ok' : 'is-warn'
        );
      } else {
        setStatus('Opened pre-filled GitHub issue in a new tab.', 'is-ok');
      }

      if (typeof window !== 'undefined' && typeof window.open === 'function') {
        window.open(url, '_blank', 'noopener,noreferrer');
      }

      if (typeof options.onSubmit === 'function') {
        options.onSubmit({ action: 'github', report, url, truncated });
      }
    });
  }

  refreshSizeHint();
  if (noteEl) {
    requestAnimationFrame(() => noteEl.focus());
  }

  return {
    close,
    getReport,
    element: backdrop,
  };
}
