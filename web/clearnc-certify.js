/**
 * ClearNC Studio Formal Certification Badge, Detail Modal & One-Click GitHub Issue Reporter
 *
 * Supports both:
 * - Native Lean 4 Proof Kernel (`engine === "lean4_kernel"` via `POST /api/certify` under `clearnc serve`)
 * - In-browser WASM Safety Gate (`engine === "wasm_safety_gate"` via `clearnc.wasm` on static hosts)
 *
 * Zero external dependencies. Self-contained ES module matching Studio's datasheet dark/light palette.
 */

import {
  DEFAULT_GITHUB_REPO,
  DEFAULT_MAX_URL_LENGTH,
  buildGitHubIssueUrl,
  copyTextToClipboard,
} from './clearnc-review-submit.js?v=0.18.14';

export const CERT_FAILURE_LABELS = ['certification-failure', 'bug'];
export const VERIFY_FAILURE_LABELS = ['verification-failure', 'bug'];

const FLAVOR_LABELS = {
  mill_3axis: '3-Axis Milling',
  mill_5axis: '5-Axis Milling',
  lathe: 'CNC Lathe',
  mill_turn: 'Multi-Tasking Mill-Turn',
};

function escapeHtml(str) {
  return String(str ?? '')
    .replace(/&/g, '&amp;')
    .replace(/</g, '&lt;')
    .replace(/>/g, '&gt;')
    .replace(/"/g, '&quot;')
    .replace(/'/g, '&#39;');
}

function safeFence(content, lang = 'cnc') {
  const text = String(content ?? '').replace(/\r\n?/g, '\n').trimEnd();
  const fence = text.includes('```') ? '````' : '```';
  return `${fence}${lang}\n${text}\n${fence}`;
}

/**
 * Parse a comma-separated `envelope_summary` string (e.g.
 * `"retract_z=30.000mm, clearance_z=2.000mm, max_rpm=8000"`) into key/value chips.
 *
 * @param {string|null|undefined} summary
 * @returns {Array<{ key: string, value: string }>}
 */
export function parseEnvelopeSummary(summary) {
  const raw = String(summary ?? '').trim();
  if (!raw) return [];
  return raw
    .split(',')
    .map((part) => part.trim())
    .filter(Boolean)
    .map((part) => {
      const eq = part.indexOf('=');
      if (eq === -1) return { key: '', value: part };
      return {
        key: part.slice(0, eq).trim(),
        value: part.slice(eq + 1).trim(),
      };
    });
}

/**
 * Compute badge visual state, label, and tooltip from the active certification report
 * and post-G-code verification state.
 *
 * @param {object|null} certReport
 * @param {{ certifying?: boolean, gcodeVerification?: object|null, hasGcode?: boolean, online?: boolean }} [ctx]
 * @returns {{ state: string, label: string, title: string, clickable: boolean, isFailure: boolean }}
 */
export function formatCertificationBadgeState(certReport, ctx = {}) {
  const { certifying = false, gcodeVerification = null, hasGcode = false, online = true } = ctx;
  const gvFailed = Boolean(gcodeVerification && !gcodeVerification.ok);

  if (certifying) {
    return {
      state: 'certifying',
      label: 'Certifying…',
      title: 'Running formal safety certification on compiled G-code…',
      clickable: Boolean(certReport),
      isFailure: false,
    };
  }

  if (certReport && certReport.status === 'failed') {
    const cnt = Array.isArray(certReport.failures) && certReport.failures.length > 0
      ? certReport.failures.length
      : 1;
    return {
      state: 'failed',
      label: 'Certification Failed',
      title: `Formal certification failed (${cnt} safety violation${cnt === 1 ? '' : 's'}) — click for details & GitHub issue reporting`,
      clickable: true,
      isFailure: true,
    };
  }

  if (gvFailed) {
    const cnt = Number(gcodeVerification.error_count || gcodeVerification.issues?.length || 1);
    return {
      state: 'failed',
      label: 'Certification Failed',
      title: `G-code verification failed (${cnt} error${cnt === 1 ? '' : 's'}) — click for details & GitHub issue reporting`,
      clickable: true,
      isFailure: true,
    };
  }

  if (certReport && certReport.status === 'certified') {
    if (certReport.engine === 'lean4_kernel') {
      return {
        state: 'lean4',
        label: 'Lean 4 Certified',
        title: `Certified Safe by Lean 4 Proof Kernel (${certReport.sections_checked ?? 1} setup, ${certReport.blocks_checked ?? 0} blocks) — click to inspect proven invariants`,
        clickable: true,
        isFailure: false,
      };
    }
    return {
      state: 'wasm_gate',
      label: 'Safety Gate Certified',
      title: `Certified Safe by Browser WASM Safety Gate (${certReport.sections_checked ?? 1} setup, ${certReport.blocks_checked ?? 0} blocks) — click to inspect verified invariants`,
      clickable: true,
      isFailure: false,
    };
  }

  if (certReport && certReport.status === 'unsupported') {
    return {
      state: 'unsupported',
      label: 'Cert Unavailable',
      title: certReport.note || 'Formal certification is not supported for this program flavor',
      clickable: true,
      isFailure: false,
    };
  }

  if (!online) {
    return {
      state: 'idle',
      label: 'Cert Offline',
      title: 'Connect to clearnc serve or WASM runtime to run formal certification',
      clickable: false,
      isFailure: false,
    };
  }

  return {
    state: 'idle',
    label: hasGcode ? 'Not Certified' : 'Cert Ready',
    title: hasGcode
      ? 'Formal certification has not run for this build'
      : 'Compile a valid program to run formal safety certification',
    clickable: Boolean(certReport),
    isFailure: false,
  };
}

/**
 * Determine whether the active state represents a reportable certification or G-code verification failure.
 *
 * @param {object|null} certReport
 * @param {object|null} gcodeVerification
 * @returns {boolean}
 */
export function hasReportableVerificationFailure(certReport, gcodeVerification = null) {
  if (certReport && certReport.status === 'failed') return true;
  if (gcodeVerification && !gcodeVerification.ok) return true;
  return false;
}

/**
 * Extract primary failure rule code for issue titles and toasts.
 *
 * @param {object} payload
 * @returns {string}
 */
export function extractPrimaryFailureCode(payload = {}) {
  const cert = payload.certification || null;
  if (cert?.status === 'failed' && Array.isArray(cert.failures) && cert.failures.length > 0) {
    return cert.failures[0]?.code || 'SAFETY_VIOLATION';
  }
  const gv = payload.gcodeVerification || null;
  if (gv && !gv.ok) {
    if (Array.isArray(gv.issues) && gv.issues.length > 0 && gv.issues[0]?.code) {
      return gv.issues[0].code;
    }
    if ((gv.part_gouges_total || 0) > 0 || (Array.isArray(gv.gouges) && gv.gouges.length > 0)) {
      return 'CNC-GC06';
    }
    return 'GCODE_VERIFY_FAILED';
  }
  return 'CERTIFICATION_FAILED';
}

/**
 * Build the structured GitHub issue title for a failed certification or G-code verification:
 * `[Certification Failure] <rule_code> — <flavor> / <controller>`
 *
 * @param {object} payload
 * @returns {string}
 */
export function buildCertificationFailureTitle(payload = {}) {
  const cert = payload.certification || null;
  const ruleCode = extractPrimaryFailureCode(payload);
  const flavor = cert?.flavor || payload.flavor || 'mill_3axis';
  const controller = cert?.controller || payload.machineId || payload.controller || 'default';
  const title = `[Certification Failure] ${ruleCode} — ${flavor} / ${controller}`;
  return title.length > 120 ? `${title.slice(0, 117)}...` : title;
}

/**
 * Select appropriate GitHub labels for a failed certification / verification report.
 *
 * @param {object} payload
 * @returns {string[]}
 */
export function buildCertificationIssueLabels(payload = {}) {
  if (payload.certification?.status === 'failed') {
    return CERT_FAILURE_LABELS.slice();
  }
  return VERIFY_FAILURE_LABELS.slice();
}

/**
 * Build the exact CLI reproduction command for a certification failure report.
 *
 * @param {object} payload
 * @returns {string}
 */
export function buildCliReproCommand(payload = {}) {
  const cert = payload.certification || null;
  const fileName = payload.fileName || 'program.cnc';
  const controller = cert?.controller || payload.machineId || payload.controller || '';
  if (cert?.cli_repro_cmd) {
    return String(cert.cli_repro_cmd).replace('<file.cnc>', fileName);
  }
  return controller
    ? `clearnc certify ${fileName} --controller ${controller}`
    : `clearnc certify ${fileName}`;
}

/**
 * Build a crisp, reproducible Markdown GitHub issue body for a failed certification
 * and/or G-code verification.
 *
 * @param {object} payload
 * @returns {string}
 */
export function buildCertificationFailureReport(payload = {}) {
  const cert = payload.certification || null;
  const gv = payload.gcodeVerification || null;
  const versionRaw = cert?.clearnc_version || payload.version || '0.18.14';
  const version = String(versionRaw).startsWith('v') ? versionRaw : `v${versionRaw}`;
  const fileName = payload.fileName || 'program.cnc';
  const flavor = cert?.flavor || payload.flavor || 'mill_3axis';
  const flavorDesc = FLAVOR_LABELS[flavor] ? `${FLAVOR_LABELS[flavor]} (\`${flavor}\`)` : `\`${flavor}\``;
  const controller = cert?.controller || payload.machineId || payload.controller || 'default';
  const machineDesc = payload.machineName
    ? `${payload.machineName} (\`${controller}\`)`
    : `\`${controller}\``;
  const engineDesc = cert
    ? `${cert.engine_label || cert.engine || 'unknown'} (\`${cert.engine || 'unknown'}\`)`
    : 'Post-G-Code Verifier (Formal certification did not run)';
  const reproCmd = buildCliReproCommand(payload);

  const lines = [];
  lines.push('## ClearNC Failed Verification Report');
  lines.push('');
  lines.push('### Environment');
  lines.push(`- **ClearNC Version:** \`${version}\``);
  lines.push(`- **Certification Engine:** ${engineDesc}`);
  lines.push(`- **Flavor:** ${flavorDesc}`);
  lines.push(`- **Machine / Controller:** ${machineDesc}`);
  lines.push(`- **Program File:** \`${fileName}\``);
  if (cert) {
    lines.push(
      `- **Scope Checked:** ${cert.sections_checked ?? 0} setup(s), ${cert.blocks_checked ?? 0} block(s)`
    );
  }
  if (cert?.note) {
    lines.push(`- **Engine Note:** ${cert.note}`);
  }
  lines.push('');

  // Active safety envelope parameters
  if (cert?.envelope_summary) {
    lines.push('### Safety Envelope Parameters');
    const pairs = parseEnvelopeSummary(cert.envelope_summary);
    if (pairs.length > 0 && pairs.some((p) => p.key)) {
      for (const p of pairs) {
        if (p.key) {
          lines.push(`- \`${p.key}\`: \`${p.value}\``);
        } else {
          lines.push(`- \`${p.value}\``);
        }
      }
    } else {
      lines.push(`\`${cert.envelope_summary}\``);
    }
    lines.push('');
  }

  // Formal Certification Failures
  const certFailures = Array.isArray(cert?.failures) ? cert.failures : [];
  if (cert?.status === 'failed' || certFailures.length > 0) {
    lines.push('### Formal Certification Violation Details');
    if (certFailures.length === 0) {
      lines.push('- Certification failed with no structured failure details.');
    } else {
      for (const fail of certFailures) {
        const setupName = fail.setup || 'main';
        const lineStr = fail.line > 0 ? `Line ${fail.line}` : 'Program';
        lines.push(
          `#### \`${fail.code || 'SAFETY_VIOLATION'}\` — \`${setupName}\` (${lineStr})`
        );
        lines.push(`- **Reason:** ${fail.message || 'Safety invariant violated'}`);
        if (fail.gcode_line) {
          lines.push(`- **Failing G-Code:** \`${fail.gcode_line}\``);
        }
        if (Array.isArray(fail.context) && fail.context.length > 0) {
          const ctxBlock = fail.context
            .map((c) => {
              const marker = c.is_error ? '>>>' : '   ';
              const ln = String(c.line ?? '').padStart(4, ' ');
              return `${marker} ${ln} | ${c.text ?? ''}`;
            })
            .join('\n');
          lines.push('');
          lines.push(safeFence(ctxBlock, 'gcode'));
        }
        lines.push('');
      }
    }
  }

  // Post-G-Code Verification Failures (when G-code verify failed alone or alongside certification)
  if (gv && !gv.ok) {
    lines.push('### G-Code Verification Errors');
    const gcIssues = Array.isArray(gv.issues) ? gv.issues : [];
    const gouges = Array.isArray(gv.gouges) ? gv.gouges : [];
    if (gcIssues.length > 0) {
      for (const iss of gcIssues) {
        const progKey = iss.program_key || 'main';
        const ncLine = iss.gcode_line > 0 ? `NC L${iss.gcode_line}` : 'Program';
        const sev = String(iss.severity || 'error').toUpperCase();
        lines.push(
          `- **${sev} \`${iss.code || 'CNC-GC'}\`** in \`${progKey}\` **${ncLine}**: ${iss.message || ''}${iss.hint ? ` *(Hint: ${iss.hint})*` : ''}`
        );
      }
    } else if (gouges.length > 0) {
      for (const g of gouges) {
        const progKey = g.program_key || 'main';
        const ncLine = g.gcode_line > 0 ? `NC L${g.gcode_line}` : 'Program';
        lines.push(
          `- **ERROR \`CNC-GC06\`** in \`${progKey}\` **${ncLine}**: ${g.message || 'Finished-part gouge'}`
        );
      }
    } else {
      lines.push(`- G-code verification failed (${gv.error_count || 1} error(s)).`);
    }
    lines.push('');
  }

  // CLI Repro Command
  lines.push('### Exact CLI Reproduction Command');
  lines.push(safeFence(reproCmd, 'bash'));
  lines.push('');

  // Optional user notes
  const note = String(payload.userNote || '').trim();
  if (note) {
    lines.push('### Additional Notes');
    lines.push(note);
    lines.push('');
  }

  // ClearNC Source (exact heading used by buildGitHubIssueUrl smart truncation)
  lines.push('### ClearNC Source (`.cnc`)');
  if (payload.includeSource === false) {
    lines.push('_(Source code omitted by user)_');
  } else if (String(payload.source || '').trim()) {
    lines.push(safeFence(payload.source, 'cnc'));
  } else {
    lines.push('_(Empty source)_');
  }

  return lines.join('\n');
}

/**
 * One-click GitHub Issue submission for failed certification / G-code verification.
 * Builds the structured report + pre-filled GitHub URL, copies full report to clipboard
 * when URL exceeds GitHub limits, opens the GitHub New Issue tab, and reports status via callback.
 *
 * @param {object} payload
 * @param {{ repo?: string, maxUrlLength?: number, openWindow?: boolean, onToast?: (msg: string, opts?: { kind?: string, durationMs?: number }) => void }} [options]
 * @returns {Promise<{ title: string, labels: string[], report: string, url: string, truncated: boolean, copied: boolean }>}
 */
export async function submitVerificationFailureToGitHub(payload = {}, options = {}) {
  const title = buildCertificationFailureTitle(payload);
  const labels = buildCertificationIssueLabels(payload);
  const report = buildCertificationFailureReport(payload);
  const { url, truncated } = buildGitHubIssueUrl({
    title,
    body: report,
    repo: options.repo || DEFAULT_GITHUB_REPO,
    labels,
    maxUrlLength: options.maxUrlLength || DEFAULT_MAX_URL_LENGTH,
  });

  let copied = false;
  if (truncated) {
    copied = await copyTextToClipboard(report);
  }

  if (options.openWindow !== false && typeof window !== 'undefined' && typeof window.open === 'function') {
    window.open(url, '_blank', 'noopener,noreferrer');
  }

  if (typeof options.onToast === 'function') {
    if (truncated) {
      options.onToast(
        copied
          ? 'Large report copied to clipboard — press Ctrl+V in the GitHub issue tab to paste the full .cnc repro.'
          : 'Opened GitHub issue summary — copy the report from the modal to attach the full .cnc source.',
        { kind: copied ? 'info' : 'warn', durationMs: 5200 }
      );
    } else {
      const code = extractPrimaryFailureCode(payload);
      options.onToast(`Opened pre-filled GitHub issue for ${code}`, { durationMs: 3200 });
    }
  }

  return { title, labels, report, url, truncated, copied };
}

/* ============================================================================
 * Self-Contained Themed Certification Detail Modal (Shadow DOM, Dark & Light)
 * ========================================================================== */

export const CERT_MODAL_CSS = /* css */ `
.cnc-cert-backdrop {
  position: fixed;
  inset: 0;
  z-index: 9998;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 16px;
  background: rgba(0, 0, 0, 0.68);
  backdrop-filter: blur(3px);
  font-family: -apple-system, BlinkMacSystemFont, "SF Pro Text", "Segoe UI", Roboto, "Helvetica Neue", Arial, sans-serif;
  color: var(--text-primary, #ededec);
}

.cnc-cert-modal {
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
.cnc-cert-modal.is-failed {
  border-color: color-mix(in srgb, var(--red, #f0645a) 55%, var(--border-strong, #303136));
}
.cnc-cert-modal.is-certified {
  border-color: color-mix(in srgb, var(--green, #4cc283) 45%, var(--border-strong, #303136));
}

.cnc-cert-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 13px 16px;
  background: var(--bg-elevated, #121214);
  border-bottom: 1px solid var(--border, #1f2023);
}
.cnc-cert-modal.is-failed .cnc-cert-head {
  background: color-mix(in srgb, var(--red-bg, rgba(240, 100, 90, 0.12)) 65%, var(--bg-elevated, #121214));
}
.cnc-cert-modal.is-certified .cnc-cert-head {
  background: color-mix(in srgb, var(--green-bg, rgba(76, 194, 131, 0.11)) 55%, var(--bg-elevated, #121214));
}

.cnc-cert-head-left {
  display: flex;
  align-items: center;
  gap: 10px;
  min-width: 0;
  flex-wrap: wrap;
}

.cnc-cert-title {
  margin: 0;
  font-size: 14.5px;
  font-weight: 600;
  color: var(--text-primary, #ededec);
}

.cnc-cert-pill {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 9px;
  border-radius: 999px;
  font-family: var(--font-mono, monospace);
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.02em;
  border: 1px solid transparent;
}
.cnc-cert-pill.is-lean4 {
  color: var(--green, #4cc283);
  background: var(--green-bg, rgba(76, 194, 131, 0.11));
  border-color: color-mix(in srgb, var(--green, #4cc283) 42%, transparent);
}
.cnc-cert-pill.is-wasm_gate {
  color: var(--green, #4cc283);
  background: var(--green-bg, rgba(76, 194, 131, 0.11));
  border-color: color-mix(in srgb, var(--green, #4cc283) 34%, transparent);
}
.cnc-cert-pill.is-failed {
  color: var(--red, #f0645a);
  background: var(--red-bg, rgba(240, 100, 90, 0.12));
  border-color: color-mix(in srgb, var(--red, #f0645a) 45%, transparent);
}
.cnc-cert-pill.is-unsupported {
  color: var(--amber, #e0b341);
  background: var(--amber-bg, rgba(224, 179, 65, 0.12));
  border-color: color-mix(in srgb, var(--amber, #e0b341) 42%, transparent);
}

.cnc-cert-close {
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
  flex-shrink: 0;
}
.cnc-cert-close:hover {
  background: var(--bg-hover, #17171a);
  color: var(--text-primary, #ededec);
}

.cnc-cert-body {
  padding: 14px 16px;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 14px;
}

.cnc-cert-kpi-grid {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  gap: 8px;
}
@media (max-width: 620px) {
  .cnc-cert-kpi-grid {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
}

.cnc-cert-kpi {
  padding: 8px 10px;
  border-radius: var(--radius-sm, 4px);
  background: var(--bg-elevated, #121214);
  border: 1px solid var(--border, #1f2023);
  display: flex;
  flex-direction: column;
  gap: 3px;
  min-width: 0;
}
.cnc-cert-kpi-label {
  font-size: 10px;
  font-weight: 600;
  text-transform: uppercase;
  letter-spacing: 0.05em;
  color: var(--text-muted, #66686e);
}
.cnc-cert-kpi-val {
  font-family: var(--font-mono, monospace);
  font-size: 12px;
  font-weight: 600;
  color: var(--text-primary, #ededec);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.cnc-cert-note {
  padding: 8px 11px;
  border-radius: var(--radius-sm, 4px);
  background: var(--bg-elevated, #121214);
  border: 1px solid var(--border-strong, #303136);
  color: var(--text-secondary, #9d9ea3);
  font-size: 12px;
  line-height: 1.45;
}
.cnc-cert-note.is-info {
  border-left: 3px solid var(--indigo, #b7a6e8);
}

.cnc-cert-section {
  display: flex;
  flex-direction: column;
  gap: 7px;
}
.cnc-cert-section-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-size: 11px;
  font-weight: 700;
  text-transform: uppercase;
  letter-spacing: 0.05em;
  color: var(--text-secondary, #9d9ea3);
}

.cnc-cert-env-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
}
.cnc-cert-env-chip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 3px 8px;
  border-radius: var(--radius-sm, 4px);
  background: var(--bg-elevated, #121214);
  border: 1px solid var(--border, #1f2023);
  font-family: var(--font-mono, monospace);
  font-size: 11px;
  color: var(--text-primary, #ededec);
}
.cnc-cert-env-k {
  color: var(--text-muted, #66686e);
}

.cnc-cert-inv-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.cnc-cert-inv-item {
  padding: 8px 10px;
  border-radius: var(--radius-sm, 4px);
  background: var(--bg-elevated, #121214);
  border: 1px solid var(--border, #1f2023);
  border-left: 3px solid var(--green, #4cc283);
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.cnc-cert-inv-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.cnc-cert-inv-theorem {
  font-family: var(--font-mono, monospace);
  font-size: 11.5px;
  font-weight: 600;
  color: var(--green, #4cc283);
}
.cnc-cert-inv-module {
  font-family: var(--font-mono, monospace);
  font-size: 10px;
  padding: 1px 6px;
  border-radius: 999px;
  background: var(--bg-surface, #0d0d0f);
  border: 1px solid var(--border, #1f2023);
  color: var(--text-muted, #66686e);
}
.cnc-cert-inv-summary {
  font-size: 12px;
  color: var(--text-secondary, #9d9ea3);
  line-height: 1.4;
}

.cnc-cert-fail-list {
  display: flex;
  flex-direction: column;
  gap: 9px;
}
.cnc-cert-fail-card {
  padding: 10px 12px;
  border-radius: var(--radius-sm, 4px);
  background: var(--bg-elevated, #121214);
  border: 1px solid color-mix(in srgb, var(--red, #f0645a) 40%, var(--border, #1f2023));
  border-left: 3px solid var(--red, #f0645a);
  display: flex;
  flex-direction: column;
  gap: 6px;
  cursor: pointer;
  transition: background 0.12s ease, border-color 0.12s ease;
}
.cnc-cert-fail-card:hover {
  background: var(--bg-hover, #17171a);
  border-color: var(--red, #f0645a);
}
.cnc-cert-fail-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.cnc-cert-fail-code {
  font-family: var(--font-mono, monospace);
  font-size: 11.5px;
  font-weight: 700;
  color: var(--red, #f0645a);
}
.cnc-cert-fail-loc {
  font-family: var(--font-mono, monospace);
  font-size: 11px;
  color: var(--text-secondary, #9d9ea3);
}
.cnc-cert-fail-jump {
  color: var(--amber, #e0b341);
  font-weight: 600;
}
.cnc-cert-fail-msg {
  font-size: 12.5px;
  color: var(--text-primary, #ededec);
  line-height: 1.42;
}
.cnc-cert-fail-snippet {
  margin: 0;
  padding: 7px 9px;
  border-radius: var(--radius-sm, 4px);
  background: var(--bg-app, #0a0a0b);
  border: 1px solid var(--border, #1f2023);
  font-family: var(--font-mono, monospace);
  font-size: 11.5px;
  line-height: 1.45;
  overflow-x: auto;
}
.cnc-cert-ctx-line {
  display: flex;
  gap: 10px;
  padding: 1px 4px;
  border-radius: 2px;
  color: var(--text-secondary, #9d9ea3);
  white-space: pre;
}
.cnc-cert-ctx-line.is-err {
  background: var(--red-bg, rgba(240, 100, 90, 0.16));
  color: var(--text-primary, #ededec);
  font-weight: 600;
}
.cnc-cert-ctx-ln {
  min-width: 34px;
  text-align: right;
  color: var(--text-muted, #66686e);
  user-select: none;
}
.cnc-cert-ctx-line.is-err .cnc-cert-ctx-ln {
  color: var(--red, #f0645a);
}

.cnc-cert-cli-box {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 7px 10px;
  border-radius: var(--radius-sm, 4px);
  background: var(--bg-app, #0a0a0b);
  border: 1px solid var(--border, #1f2023);
  font-family: var(--font-mono, monospace);
  font-size: 11.5px;
  color: var(--text-secondary, #9d9ea3);
  overflow-x: auto;
}
.cnc-cert-cli-box code {
  white-space: nowrap;
  color: var(--text-primary, #ededec);
}

.cnc-cert-foot {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
  padding: 11px 16px;
  background: var(--bg-elevated, #121214);
  border-top: 1px solid var(--border, #1f2023);
}
.cnc-cert-foot-meta {
  font-size: 11.5px;
  color: var(--text-muted, #66686e);
}
.cnc-cert-foot-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
  margin-left: auto;
}
.cnc-cert-btn {
  appearance: none;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
  height: 32px;
  padding: 0 12px;
  border-radius: var(--radius-sm, 4px);
  border: 1px solid var(--border-strong, #303136);
  background: var(--bg-surface, #0d0d0f);
  color: var(--text-primary, #ededec);
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  transition: background 0.12s ease, border-color 0.12s ease;
}
.cnc-cert-btn:hover {
  background: var(--bg-hover, #17171a);
  border-color: var(--hover-border, #4a4c52);
}
.cnc-cert-btn-report {
  background: var(--red, #f0645a);
  border-color: var(--red, #f0645a);
  color: #ffffff;
  font-weight: 600;
}
.cnc-cert-btn-report:hover {
  background: color-mix(in srgb, var(--red, #f0645a) 88%, #ffffff);
  border-color: var(--red, #f0645a);
}
`;

/**
 * Pure HTML renderer for the Certification Detail Modal.
 * All dynamic strings are safely HTML-escaped.
 *
 * @param {object|null} certReport
 * @param {object} [context]
 * @returns {string}
 */
export function renderCertificationModalHtml(certReport, context = {}) {
  const gv = context.gcodeVerification || null;
  const badge = formatCertificationBadgeState(certReport, {
    gcodeVerification: gv,
    hasGcode: true,
    online: true,
  });
  const isFailure = badge.isFailure;
  const isCertified = !isFailure && certReport?.status === 'certified';

  const engineLabel = certReport?.engine_label ||
    (certReport?.engine === 'lean4_kernel'
      ? 'Lean 4 Proof Kernel'
      : certReport?.engine === 'wasm_safety_gate'
        ? 'WASM Safety Gate'
        : gv && !gv.ok
          ? 'G-Code Verifier'
          : 'Unavailable');
  const sectionsChecked = certReport?.sections_checked ?? (gv?.programs_checked ?? 0);
  const blocksChecked = certReport?.blocks_checked ?? (gv?.total_replayed_moves ?? 0);
  const flavor = certReport?.flavor || context.flavor || 'mill_3axis';
  const controller = certReport?.controller || context.controller || 'default';
  const progName = certReport?.program_name || context.programName || context.fileName || 'Program';

  const envPairs = parseEnvelopeSummary(certReport?.envelope_summary);
  const envHtml = envPairs.length > 0
    ? `
      <div class="cnc-cert-section">
        <div class="cnc-cert-section-head"><span>Active Safety Envelope</span></div>
        <div class="cnc-cert-env-chips">
          ${envPairs
            .map((p) =>
              p.key
                ? `<span class="cnc-cert-env-chip"><span class="cnc-cert-env-k">${escapeHtml(p.key)}:</span> ${escapeHtml(p.value)}</span>`
                : `<span class="cnc-cert-env-chip">${escapeHtml(p.value)}</span>`
            )
            .join('')}
        </div>
      </div>
    `
    : '';

  const noteHtml = certReport?.note
    ? `<div class="cnc-cert-note is-info">${escapeHtml(certReport.note)}</div>`
    : certReport?.engine === 'wasm_safety_gate' && isCertified
      ? `<div class="cnc-cert-note is-info">Verified locally in your browser using the Rust 1:1 port of ClearNC&rsquo;s Lean 4 SafetyGate rules. Run <code>clearnc serve</code> or <code>clearnc certify</code> locally for native Lean 4 proof-kernel certification.</div>`
      : '';

  // Proven invariants section (when certified)
  const invariants = Array.isArray(certReport?.invariants_verified) ? certReport.invariants_verified : [];
  const invariantsHtml = invariants.length > 0
    ? `
      <div class="cnc-cert-section">
        <div class="cnc-cert-section-head">
          <span>Safety Invariants Verified (${invariants.length})</span>
        </div>
        <div class="cnc-cert-inv-list">
          ${invariants
            .map(
              (inv) => `
              <div class="cnc-cert-inv-item">
                <div class="cnc-cert-inv-top">
                  <span class="cnc-cert-inv-theorem">&#10003; ${escapeHtml(inv.theorem || 'invariant')}</span>
                  ${inv.module ? `<span class="cnc-cert-inv-module">${escapeHtml(inv.module)}</span>` : ''}
                </div>
                <div class="cnc-cert-inv-summary">${escapeHtml(inv.summary || '')}</div>
              </div>
            `
            )
            .join('')}
        </div>
      </div>
    `
    : '';

  // Certification failures section
  const certFailures = Array.isArray(certReport?.failures) ? certReport.failures : [];
  const certFailuresHtml = certFailures.length > 0
    ? `
      <div class="cnc-cert-section">
        <div class="cnc-cert-section-head">
          <span>Certification Failures (${certFailures.length})</span>
          <span style="font-weight:400;text-transform:none;letter-spacing:0;">Click any violation to jump to the offending block</span>
        </div>
        <div class="cnc-cert-fail-list">
          ${certFailures
            .map((fail, idx) => {
              const setupName = fail.setup || 'main';
              const lineNum = Number(fail.line || 0);
              const isCompileFail = setupName === 'compile';
              const locLabel = isCompileFail
                ? `ClearNC L${lineNum || 1}`
                : `${setupName} · NC L${lineNum || 1}`;
              const jumpHint = isCompileFail ? 'Jump to Source ↗' : 'Jump to G-Code ↗';
              const ctxRows = Array.isArray(fail.context) && fail.context.length > 0
                ? fail.context
                    .map(
                      (c) =>
                        `<div class="cnc-cert-ctx-line${c.is_error ? ' is-err' : ''}"><span class="cnc-cert-ctx-ln">${escapeHtml(c.line ?? '')}</span><span>${escapeHtml(c.text ?? '')}</span></div>`
                    )
                    .join('')
                : fail.gcode_line
                  ? `<div class="cnc-cert-ctx-line is-err"><span class="cnc-cert-ctx-ln">${escapeHtml(lineNum || '')}</span><span>${escapeHtml(fail.gcode_line)}</span></div>`
                  : '';

              return `
                <div class="cnc-cert-fail-card" role="button" tabindex="0" data-cert-fail-idx="${idx}" data-fail-setup="${escapeHtml(setupName)}" data-fail-line="${lineNum}">
                  <div class="cnc-cert-fail-top">
                    <span class="cnc-cert-fail-code">&#9888; ${escapeHtml(fail.code || 'SAFETY_VIOLATION')}</span>
                    <span class="cnc-cert-fail-loc">${escapeHtml(locLabel)} · <span class="cnc-cert-fail-jump">${jumpHint}</span></span>
                  </div>
                  <div class="cnc-cert-fail-msg">${escapeHtml(fail.message || 'Safety invariant violated')}</div>
                  ${ctxRows ? `<div class="cnc-cert-fail-snippet">${ctxRows}</div>` : ''}
                </div>
              `;
            })
            .join('')}
        </div>
      </div>
    `
    : '';

  // G-code verification failures section (when G-code verification also/alone failed)
  const gcIssues = gv && !gv.ok && Array.isArray(gv.issues) ? gv.issues : [];
  const gcFailHtml = gcIssues.length > 0
    ? `
      <div class="cnc-cert-section">
        <div class="cnc-cert-section-head">
          <span>Post-G-Code Verification Errors (${gcIssues.length})</span>
        </div>
        <div class="cnc-cert-fail-list">
          ${gcIssues
            .map(
              (iss) => `
              <div class="cnc-cert-fail-card" role="button" tabindex="0" data-fail-setup="${escapeHtml(iss.program_key || 'main')}" data-fail-line="${Number(iss.gcode_line || 1)}">
                <div class="cnc-cert-fail-top">
                  <span class="cnc-cert-fail-code">&#9888; ${escapeHtml(iss.code || 'CNC-GC')}</span>
                  <span class="cnc-cert-fail-loc">${escapeHtml(iss.program_key || 'main')} · NC L${Number(iss.gcode_line || 1)} · <span class="cnc-cert-fail-jump">Jump to G-Code ↗</span></span>
                </div>
                <div class="cnc-cert-fail-msg">${escapeHtml(iss.message || '')}</div>
              </div>
            `
            )
            .join('')}
        </div>
      </div>
    `
    : '';

  const reproCmd = buildCliReproCommand({
    certification: certReport,
    fileName: context.fileName || 'program.cnc',
    controller,
    machineId: context.machineId || controller,
  });

  const cliHtml = `
    <div class="cnc-cert-section">
      <div class="cnc-cert-section-head"><span>Local Lean 4 CLI Command</span></div>
      <div class="cnc-cert-cli-box">
        <code>${escapeHtml(reproCmd)}</code>
        <button type="button" class="cnc-cert-btn" style="height:24px;padding:0 8px;font-size:11px;" data-cert-action="copy-cli">Copy</button>
      </div>
    </div>
  `;

  const reportButtonsHtml = isFailure
    ? `
      <button type="button" class="cnc-cert-btn" data-cert-action="customize-report" title="Edit notes or redact .cnc source before filing">Customize / Redact…</button>
      <button type="button" class="cnc-cert-btn cnc-cert-btn-report" data-cert-action="report-github">Report Failed Verification to GitHub</button>
    `
    : '';

  const modalStateCls = isFailure ? 'is-failed' : isCertified ? 'is-certified' : '';
  const pillCls = `is-${badge.state}`;

  return `
    <div class="cnc-cert-modal ${modalStateCls}" role="dialog" aria-modal="true" aria-labelledby="cnc-cert-modal-title">
      <div class="cnc-cert-head">
        <div class="cnc-cert-head-left">
          <h2 class="cnc-cert-title" id="cnc-cert-modal-title">Formal Safety Certification</h2>
          <span class="cnc-cert-pill ${escapeHtml(pillCls)}">${escapeHtml(badge.label)}</span>
        </div>
        <button type="button" class="cnc-cert-close" data-cert-action="close" aria-label="Close certification modal">&times;</button>
      </div>

      <div class="cnc-cert-body">
        <div class="cnc-cert-kpi-grid">
          <div class="cnc-cert-kpi">
            <span class="cnc-cert-kpi-label">Engine</span>
            <span class="cnc-cert-kpi-val" title="${escapeHtml(engineLabel)}">${escapeHtml(engineLabel)}</span>
          </div>
          <div class="cnc-cert-kpi">
            <span class="cnc-cert-kpi-label">Flavor / Target</span>
            <span class="cnc-cert-kpi-val" title="${escapeHtml(`${flavor} / ${controller}`)}">${escapeHtml(flavor)} · ${escapeHtml(controller)}</span>
          </div>
          <div class="cnc-cert-kpi">
            <span class="cnc-cert-kpi-label">Setups Verified</span>
            <span class="cnc-cert-kpi-val">${escapeHtml(String(sectionsChecked))}</span>
          </div>
          <div class="cnc-cert-kpi">
            <span class="cnc-cert-kpi-label">G-Code Blocks</span>
            <span class="cnc-cert-kpi-val">${escapeHtml(String(blocksChecked))}</span>
          </div>
        </div>

        ${noteHtml}
        ${envHtml}
        ${certFailuresHtml}
        ${gcFailHtml}
        ${invariantsHtml}
        ${cliHtml}
      </div>

      <div class="cnc-cert-foot">
        <span class="cnc-cert-foot-meta">${escapeHtml(progName)}</span>
        <div class="cnc-cert-foot-actions">
          ${reportButtonsHtml}
          <button type="button" class="cnc-cert-btn" data-cert-action="close">Close</button>
        </div>
      </div>
    </div>
  `;
}

/**
 * Mount and open the Formal Certification Detail Modal inside Studio's shadow DOM.
 *
 * @param {ShadowRoot|HTMLElement} hostRoot
 * @param {object|null} certReport
 * @param {object} [options]
 * @returns {{ close: () => void, element: HTMLElement }}
 */
export function openCertificationModal(hostRoot, certReport, options = {}) {
  if (!hostRoot || typeof document === 'undefined') {
    throw new Error('openCertificationModal requires a DOM hostRoot in a browser environment');
  }

  const isShadow = typeof ShadowRoot !== 'undefined' && hostRoot instanceof ShadowRoot;
  const styleTarget = isShadow ? hostRoot : hostRoot.getRootNode?.() || document.head;
  const mountTarget =
    (hostRoot.querySelector && hostRoot.querySelector('.studio-root')) || hostRoot;

  const hasStyles =
    styleTarget &&
    typeof styleTarget.querySelector === 'function' &&
    styleTarget.querySelector('style[data-clearnc-cert-styles]');
  if (!hasStyles && styleTarget && typeof styleTarget.appendChild === 'function') {
    const styleEl = document.createElement('style');
    styleEl.setAttribute('data-clearnc-cert-styles', '1');
    styleEl.textContent = CERT_MODAL_CSS;
    styleTarget.appendChild(styleEl);
  }

  const existing = mountTarget.querySelector?.('.cnc-cert-backdrop');
  if (existing) existing.remove();

  const previouslyFocused =
    (isShadow ? hostRoot.activeElement : null) || document.activeElement || null;

  const backdrop = document.createElement('div');
  backdrop.className = 'cnc-cert-backdrop';
  backdrop.innerHTML = renderCertificationModalHtml(certReport, options);
  mountTarget.appendChild(backdrop);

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
    options.onClose?.();
  };

  document.addEventListener('keydown', onKeyDown, true);

  backdrop.addEventListener('click', (e) => {
    if (e.target === backdrop) close();
  });

  backdrop.querySelectorAll('[data-cert-action="close"]').forEach((btn) => {
    btn.addEventListener('click', close);
  });

  const copyCliBtn = backdrop.querySelector('[data-cert-action="copy-cli"]');
  if (copyCliBtn) {
    copyCliBtn.addEventListener('click', async () => {
      const cmd = buildCliReproCommand({
        certification: certReport,
        fileName: options.fileName || 'program.cnc',
        controller: options.controller,
        machineId: options.machineId,
      });
      const ok = await copyTextToClipboard(cmd);
      if (ok) {
        const old = copyCliBtn.textContent;
        copyCliBtn.textContent = 'Copied!';
        setTimeout(() => { copyCliBtn.textContent = old; }, 1400);
        options.onToast?.('Copied CLI certification command to clipboard');
      }
    });
  }

  const reportBtn = backdrop.querySelector('[data-cert-action="report-github"]');
  if (reportBtn) {
    reportBtn.addEventListener('click', async () => {
      if (typeof options.onReportGitHub === 'function') {
        await options.onReportGitHub();
      }
    });
  }

  const customizeBtn = backdrop.querySelector('[data-cert-action="customize-report"]');
  if (customizeBtn) {
    customizeBtn.addEventListener('click', () => {
      close();
      options.onCustomizeReport?.();
    });
  }

  // Click / Enter on any failure card jumps straight to the offending G-code (or source) line
  backdrop.querySelectorAll('.cnc-cert-fail-card').forEach((card) => {
    const triggerJump = () => {
      const setup = card.dataset.failSetup || 'main';
      const line = Number(card.dataset.failLine || 0);
      close();
      if (setup === 'compile') {
        options.onJumpToSourceLine?.(line);
      } else {
        options.onJumpToGcodeLine?.(setup, line);
      }
    };
    card.addEventListener('click', triggerJump);
    card.addEventListener('keydown', (e) => {
      if (e.key === 'Enter' || e.key === ' ') {
        e.preventDefault();
        triggerJump();
      }
    });
  });

  backdrop.querySelector('[data-cert-action="close"]')?.focus();

  return { close, element: backdrop };
}
