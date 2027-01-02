/**
 * <clearnc-studio mode="edit|view" theme="dark|light" api-base="">
 * Self-contained, framework-free embeddable Web Component for ClearNC editing,
 * live validation/compilation, G-code inspection, and bidirectional step traceability.
 */

import { STUDIO_CSS } from './clearnc-styles.js?v=0.31.3';
import {
  CONTROLLERS_BY_FLAVOR,
  FALLBACK_SCHEMA,
  FALLBACK_EXAMPLES,
  NEW_TEMPLATES,
  normalizeSchema,
} from './clearnc-schema.js?v=0.31.3';
import {
  escapeHtml,
  highlightGcodeLine,
  extractProgramContext,
} from './clearnc-highlighter.js?v=0.31.3';
import { ClearNCEditor } from './clearnc-editor.js?v=0.31.3';
import { ClearNCVisualizer } from './clearnc-visualizer.js?v=0.31.3';
import * as ClearNCWasm from './clearnc-wasm.js?v=0.31.3';
import {
  ClearNCWorkspace,
  parseImportedCncFile,
  downloadTextFile,
  FILES_PANEL_MIN_WIDTH,
  getDefaultFilesPanelWidth,
  getFilesPanelMaxWidth,
  clampFilesPanelWidth,
  isFilesPanelResizable,
  readSavedFilesPanelWidth,
  saveFilesPanelWidth,
  clearSavedFilesPanelWidth,
  resolveEffectiveFilesPanelWidth,
} from './clearnc-workspace.js?v=0.31.3';
import { openReviewSubmitModal } from './clearnc-review-submit.js?v=0.31.3';
import {
  formatCertificationBadgeState,
  hasReportableVerificationFailure,
  openCertificationModal,
  submitVerificationFailureToGitHub,
} from './clearnc-certify.js?v=0.31.3';
import {
  buildToolOffsetsMap,
  buildToolReferencedOverrides,
  extractDeclaredToolReferencedMap,
} from './clearnc-tooling.js?v=0.31.3';
import { ClearNCStepProviderClient } from './clearnc-step-provider.js?v=0.31.3';
import {
  openToolsAndSetupModal,
  openStepImportModal,
} from './clearnc-tooling-ui.js?v=0.31.3';
import {
  ClearNCHealthPanel,
  patchClearncSourceOps,
  removeParamFromOpLine,
  cleanRedundantParamsInSource,
  stripCuttingOverridesFromOp,
  stripCuttingOverridesInSource,
  applyOperationParamEditsInSource,
  computeAutoAllImpactSummary,
  computeOpWhatIfComparison,
  updateHealthTabBadge,
  extractMultiToolPlans,
  matchMultiToolPlansForStep,
  renderTimelineMultiToolChipHtml,
} from './clearnc-health.js?v=0.31.3';
import {
  stripRedundantSetupPrefix,
  formatSetupHeaderTitle,
  formatSetupBadge,
  formatStageLabel,
  formatStepCode,
  formatOpCode,
  extractStageInfo,
  toggleFilterSet,
  collectStepTools,
  classifyDiagnosticTier,
  isViseGripDiagnostic,
  sortDiagnosticsBySetup,
  normalizeVizHudStepText,
  formatVizSetupButton,
} from './clearnc-hierarchy.js?v=0.31.3';
import { ClearNCDropzone } from './clearnc-dropzone.js?v=0.31.3';
import {
  openVisualOrienterModal,
  patchSetupOrientationInSource,
} from './clearnc-orienter.js?v=0.31.3';
import {
  TeamWorkspaceClient,
  TeamConflictError,
  TeamLockedError,
  TeamAuthError,
  normalizeFolderPath,
  getUserInitials,
  formatTeamRelativeTime,
  formatByteSize,
  groupFilesByFolder,
  buildFolderTree,
  resolveTeamDropTarget,
  computeLineDiff,
  decideRemoteFileUpdateAction,
} from './clearnc-team.js?v=0.31.3';
import { installClearNCDevApi } from './clearnc-dev-api.js?v=0.31.3';
import {
  CNC_QUICK_SYMBOLS,
  MOBILE_SUBSHEET_TITLES,
  detectCurrentStudioUiMode,
  setStudioUiOverride,
  normalizeMobileTab,
  normalizeMobileSubsheet,
  insertQuickSymbolAtSelection,
  resolveDefaultSimulationResolution,
} from './clearnc-mobile.js?v=0.31.3';

function formatCycleTime(seconds) {
  if (seconds === null || seconds === undefined || Number.isNaN(seconds)) return '—';
  if (seconds > 0 && seconds < 1) return '<1s';
  const s = Math.max(0, Math.round(seconds));
  const m = Math.floor(s / 60);
  const rem = s % 60;
  return m > 0 ? `${m}m ${String(rem).padStart(2, '0')}s` : `${rem}s`;
}

/**
 * Estimate per-step and per-setup cycle durations from a compiled `MotionPlan` setup,
 * matching Rust `MotionPlan::estimate_cycle_seconds(15000.0, 6.0)` so step times reconcile
 * cleanly with the top-level Est. Cycle KPI.
 */
function estimateSetupCycleBreakdown(mSetup, rapidMmMin = 15000.0, toolChangeS = 6.0) {
  const byStepIdx = new Map();
  const byStepTitle = new Map();
  const byStepOpLine = new Map();
  const byOpLine = new Map();
  let setupTotalS = 0;
  const moves = mSetup?.moves || [];
  let cx = 0;
  let cy = 0;
  let cz = 0;
  let curFeed = 300.0;
  let curRpm = 1000.0;

  const addTime = (mv, dt) => {
    if (!Number.isFinite(dt) || dt <= 0) return;
    setupTotalS += dt;
    if (mv.op_kind === 'setup_end') return;
    const sIdx = mv.step_index != null && mv.step_index > 0 ? mv.step_index : 0;
    if (sIdx > 0) {
      byStepIdx.set(sIdx, (byStepIdx.get(sIdx) || 0) + dt);
    }
    if (mv.step_title) {
      byStepTitle.set(mv.step_title, (byStepTitle.get(mv.step_title) || 0) + dt);
    }
    const ln = Number(mv.source_line || 0);
    if (ln > 0 && mv.kind !== 'tool_change') {
      if (sIdx > 0) {
        const key = `${sIdx}:${ln}`;
        byStepOpLine.set(key, (byStepOpLine.get(key) || 0) + dt);
      }
      byOpLine.set(ln, (byOpLine.get(ln) || 0) + dt);
    }
  };

  for (const mv of moves) {
    if (mv.kind === 'tool_change') {
      addTime(mv, toolChangeS);
      continue;
    }
    if (mv.kind === 'dwell') {
      const secs = Math.max(0, Number(mv.meta?.seconds) || 0);
      addTime(mv, secs);
      continue;
    }
    if (mv.kind === 'spindle') {
      if (mv.spindle_rpm != null) {
        curRpm = mv.spindle_rpm;
      } else if (mv.surface_speed_m_min != null) {
        curRpm = Math.min(mv.max_rpm ?? 2500.0, 1200.0);
      }
      continue;
    }
    if (mv.feed != null) {
      curFeed = mv.feed_mode === 'mm_rev' ? mv.feed * curRpm : mv.feed;
    }
    const nx = mv.dia != null ? mv.dia / 2.0 : (mv.x ?? cx);
    const ny = mv.y ?? cy;
    const nz = mv.z ?? cz;
    let dist = Math.hypot(nx - cx, ny - cy, nz - cz);

    if ((mv.kind === 'arc_cw' || mv.kind === 'arc_ccw') && (mv.i != null || mv.j != null)) {
      const ai = Number(mv.i || 0);
      const aj = Number(mv.j || 0);
      const rad = Math.hypot(ai, aj);
      if (rad > 1e-6) {
        const ccx = cx + ai;
        const ccy = cy + aj;
        const a0 = Math.atan2(cy - ccy, cx - ccx);
        const a1 = Math.atan2(ny - ccy, nx - ccx);
        let sweep = mv.kind === 'arc_ccw' ? a1 - a0 : a0 - a1;
        while (sweep < 0) sweep += 2 * Math.PI;
        if (sweep < 1e-6 && Math.hypot(nx - cx, ny - cy) < 1e-4) {
          sweep = 2 * Math.PI;
        }
        const xyArc = rad * sweep;
        dist = Math.hypot(xyArc, nz - cz);
      }
    }

    let dt = 0;
    if (mv.kind === 'rapid') {
      dt = (dist / Math.max(rapidMmMin, 1.0)) * 60.0;
    } else if (mv.kind === 'linear' || mv.kind === 'arc_cw' || mv.kind === 'arc_ccw') {
      dt = (dist / Math.max(curFeed, 1.0)) * 60.0;
    } else if (mv.kind === 'probe') {
      dt = (dist / 1500.0) * 60.0 + 0.5;
    } else if (mv.kind === 'cycle_drill' || mv.kind === 'cycle_peck' || mv.kind === 'cycle_tap') {
      const d = Math.abs(Number(mv.meta?.depth_mm) || 10.0);
      dt = ((2.0 * d) / Math.max(curFeed, 1.0)) * 60.0;
    } else if (mv.kind === 'cycle_thread') {
      const passes = Number(mv.meta?.passes) || 6;
      const len = Math.abs(Number(mv.meta?.length_mm) || 20.0);
      const pitch = Number(mv.meta?.pitch_mm) || 1.5;
      const tfeed = Math.max(curRpm * pitch, 1.0);
      dt = passes * ((len / tfeed) * 60.0 + 0.4);
    }
    addTime(mv, dt);
    cx = nx;
    cy = ny;
    cz = nz;
  }

  return { setupTotalS, byStepIdx, byStepTitle, byStepOpLine, byOpLine };
}

function formatRelativeTime(ts) {
  return formatTeamRelativeTime(ts);
}

function flavorShortCode(flavor) {
  if (flavor === 'mill_5axis') return '5X';
  if (flavor === 'lathe') return 'LTH';
  if (flavor === 'mill_turn') return 'MT';
  return '3X';
}

function flavorPillLabel(flavor) {
  if (flavor === 'mill_5axis') return '5-Axis';
  if (flavor === 'lathe') return 'Lathe';
  if (flavor === 'mill_turn') return 'Mill-Turn';
  return '3-Axis';
}

const FILE_CONTEXT_MENU_ICONS = {
  history:
    '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="8" cy="8" r="6"/><path d="M8 4.8V8l2.2 1.4"/></svg>',
  rename:
    '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M11.3 2.5a1.5 1.5 0 0 1 2.1 2.1L5.6 12.4 2.5 13.5l1.1-3.1 7.7-7.9z"/></svg>',
  folder:
    '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M2 4.2A1.2 1.2 0 0 1 3.2 3h3l1.3 1.5h5.3A1.2 1.2 0 0 1 14 5.7v6.1a1.2 1.2 0 0 1-1.2 1.2H3.2A1.2 1.2 0 0 1 2 11.8V4.2z"/></svg>',
  move:
    '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M3 5.5h10M10 2.5l3 3-3 3M13 10.5H3M6 7.5l-3 3 3 3"/></svg>',
  copy:
    '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><rect x="5.5" y="5.5" width="8" height="8" rx="1.4"/><path d="M10.5 5.5V3.9A1.4 1.4 0 0 0 9.1 2.5H3.9A1.4 1.4 0 0 0 2.5 3.9v5.2a1.4 1.4 0 0 0 1.4 1.4h1.6"/></svg>',
  download:
    '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M8 2.5v7.5M5 7.5L8 10.5l3-3M3 13h10"/></svg>',
  trash:
    '<svg width="14" height="14" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M2.5 4.2h11M6 4.2V2.8h4v1.4M4.2 4.2l.6 8.6a1.1 1.1 0 0 0 1.1 1h4.2a1.1 1.1 0 0 0 1.1-1l.6-8.6"/></svg>',
};

/**
 * Build grouped floating context-menu items for any Files sidebar file card
 * (Shared Team, Personal Cloud, Local "My Programs", or Built-in Example),
 * enforcing viewer read-only and active-team permission guards.
 */
export function buildFileCardContextMenuItems(opts = {}) {
  const {
    kind = 'team',
    scope = 'personal',
    version = 1,
    supportsVersionHistory = true,
    readOnlyViewer = false,
    role = '',
    hasActiveTeam = true,
    sharedScopeLabel = 'Shared Team',
    teamMode = false,
  } = opts;

  const isViewer = Boolean(readOnlyViewer || String(role || '').toLowerCase() === 'viewer');
  const teamName = String(sharedScopeLabel || '').trim() || 'Shared Team';
  const canWriteShared = Boolean(hasActiveTeam) && !isViewer;

  if (kind === 'local') {
    return [
      { type: 'item', id: 'rename', label: 'Rename', icon: 'rename' },
      { type: 'item', id: 'duplicate', label: 'Duplicate', icon: 'copy' },
      { type: 'item', id: 'download', label: 'Download .cnc', icon: 'download' },
      { type: 'divider' },
      { type: 'item', id: 'delete', label: 'Delete', icon: 'trash', danger: true },
    ];
  }

  if (kind === 'example') {
    if (teamMode) {
      const items = [
        { type: 'item', id: 'fork-personal', label: 'Save Copy to My Personal', icon: 'copy' },
      ];
      if (canWriteShared) {
        items.push({
          type: 'item',
          id: 'fork-shared',
          label: `Save Copy to ${teamName}`,
          icon: 'move',
        });
      }
      return items;
    }
    return [{ type: 'item', id: 'fork', label: 'Fork to My Programs', icon: 'copy' }];
  }

  // Cloud file cards ('team': scope === 'shared' | 'personal')
  const isShared = scope === 'shared';
  const canEditFile = isShared ? !isViewer : true;
  const verNum =
    Number.isFinite(Number(version)) && Number(version) > 0
      ? Math.floor(Number(version))
      : 1;

  const items = [];
  if (supportsVersionHistory) {
    items.push({
      type: 'item',
      id: 'history',
      label: `Version History (v${verNum})`,
      icon: 'history',
    });
  }
  if (canEditFile) {
    items.push({ type: 'item', id: 'rename', label: 'Rename', icon: 'rename' });
    items.push({ type: 'item', id: 'move-modal', label: 'Move to Folder\u2026', icon: 'folder' });
  }
  if (isShared) {
    if (canEditFile) {
      items.push({ type: 'item', id: 'move', label: 'Move to Personal', icon: 'move' });
    }
    items.push({ type: 'item', id: 'copy', label: 'Copy to Personal', icon: 'copy' });
  } else if (canWriteShared) {
    items.push({ type: 'item', id: 'move', label: `Move to ${teamName}`, icon: 'move' });
    items.push({ type: 'item', id: 'copy', label: `Copy to ${teamName}`, icon: 'copy' });
  }
  items.push({ type: 'item', id: 'download', label: 'Download .cnc', icon: 'download' });

  if (canEditFile) {
    items.push({ type: 'divider' });
    items.push({
      type: 'item',
      id: 'delete',
      label: 'Move to Trash',
      icon: 'trash',
      danger: true,
    });
  }

  return items;
}

/**
 * Compute viewport-clamped & auto-flipped fixed coordinates for the floating
 * file-card context menu so cards near the bottom or edges never clip off-screen.
 */
export function clampContextMenuPosition(opts = {}) {
  const {
    anchorRect = null,
    anchorX = 0,
    anchorY = 0,
    menuWidth = 210,
    menuHeight = 220,
    viewportWidth = 1280,
    viewportHeight = 800,
    margin = 8,
    gap = 4,
  } = opts;

  const vw = Math.max(120, Number(viewportWidth) || 0);
  const vh = Math.max(120, Number(viewportHeight) || 0);
  const m = Math.max(0, Number(margin) || 0);
  const g = Math.max(0, Number(gap) || 0);
  const maxHeight = Math.max(120, Math.floor(vh - m * 2));
  const mw = Math.min(Math.max(0, Number(menuWidth) || 0), Math.max(0, vw - m * 2));
  const mh = Math.min(Math.max(0, Number(menuHeight) || 0), maxHeight);

  let left;
  let top;
  let flippedX = false;
  let flippedY = false;

  if (anchorRect && typeof anchorRect === 'object') {
    left = (Number(anchorRect.right) || 0) - mw;
    if (left < m) {
      left = Number(anchorRect.left) || m;
      flippedX = true;
    }
    top = (Number(anchorRect.bottom) || 0) + g;
    if (top + mh > vh - m) {
      top = (Number(anchorRect.top) || 0) - mh - g;
      flippedY = true;
    }
  } else {
    left = Number(anchorX) || 0;
    if (left + mw > vw - m) {
      left = left - mw;
      flippedX = true;
    }
    top = Number(anchorY) || 0;
    if (top + mh > vh - m) {
      top = top - mh;
      flippedY = true;
    }
  }

  const maxLeft = Math.max(m, vw - mw - m);
  const maxTop = Math.max(m, vh - mh - m);
  left = Math.round(Math.min(Math.max(left, m), maxLeft));
  top = Math.round(Math.min(Math.max(top, m), maxTop));

  return { left, top, maxHeight, flippedX, flippedY };
}

/**
 * Format compact certification checkmark tooltip & accessibility metadata for
 * the top-header machine picker button.
 */
export function formatMachineCertTooltip(machine = {}) {
  const tier = machine?.certification || 'spec_verified';
  const label = machine?.name || machine?.model || machine?.id || 'selected controller';
  if (tier === 'controller_verified') {
    return {
      tier,
      isVerified: true,
      shortLabel: 'Controller-Verified',
      tooltip: `Controller-Verified: post-processor G-code syntax, canned cycles, and macro dialects verified for ${label}`,
    };
  }
  if (tier === 'shop_floor_proven') {
    return {
      tier,
      isVerified: true,
      shortLabel: 'Shop-Floor Proven',
      tooltip: `Shop-Floor Proven: post-processor validated on live production runs for ${label}`,
    };
  }
  return {
    tier: 'spec_verified',
    isVerified: false,
    shortLabel: 'Spec-Verified',
    tooltip: `Spec-Verified: post-processor configured from OEM controller specifications for ${label}`,
  };
}

/**
 * Normalize compiled G-code text to CNC-standard CRLF (`\r\n`) line endings,
 * ending cleanly with `\r\n` so every USB/CF/DNC controller reads the final `%`.
 *
 * @param {string} gcode
 * @returns {string}
 */
export function normalizeGcodeCrlf(gcode) {
  const raw = String(gcode ?? '');
  if (!raw) return '';
  const trimmed = raw
    .replace(/\r\n/g, '\n')
    .replace(/\r/g, '\n')
    .replace(/\n+$/, '');
  if (!trimmed) return '';
  return `${trimmed.replace(/\n/g, '\r\n')}\r\n`;
}

function _stripKnownProgramExt(name) {
  return String(name ?? '')
    .trim()
    .replace(/\.(cnc|nc|eia|mpf|min|ngc|tap)$/i, '');
}

function _sanitizeAsciiFilenameToken(raw, allowUnderscore) {
  const s = String(raw ?? '');
  if (allowUnderscore) {
    return s
      .toUpperCase()
      .replace(/[^A-Z0-9]+/g, '_')
      .replace(/^_+|_+$/g, '');
  }
  return s.toUpperCase().replace(/[^A-Z0-9]+/g, '');
}

function _normalizeControllerExt(ext, defaultExt) {
  const clean = String(ext ?? '')
    .trim()
    .replace(/^\.+/, '')
    .replace(/[^A-Za-z0-9]+/g, '')
    .toUpperCase();
  return clean ? `.${clean}` : defaultExt;
}

/**
 * Format a controller-safe CNC program filename (stem + uppercase extension) matching
 * physical hardware filesystem & DNC controller limits:
 * - Mitsubishi M80 / Fanuc / Haas / Mazak / Syntec / Brother (ISO `.NC` / `.EIA`):
 *   strictly uppercase `A-Z`, `0-9`, `_` (no spaces, hyphens, or special symbols;
 *   consecutive `_` collapsed; leading/trailing `_` trimmed), max 32-char stem
 *   preserving `setupSuffix` cleanly within budget, fallback `PROGRAM`.
 * - Siemens SINUMERIK (`.MPF`):
 *   strictly uppercase `A-Z`, `0-9`, `_`, MUST start with `A-Z` (prepends `P_` if
 *   starting with a digit), max 24-char stem, `.MPF` extension (zero hyphens).
 * - Okuma OSP (`.MIN`):
 *   strictly uppercase `A-Z`, `0-9` ONLY (NO `_` or `-`), MUST start with `A-Z`
 *   (prepends `P` if starting with a digit), max 16-char stem, `.MIN` extension.
 * - Heidenhain (`.H`):
 *   strictly uppercase `A-Z`, `0-9`, `_`, max 24-char stem, `.H` extension.
 *
 * @param {string} rawName
 * @param {object} [opts]
 * @param {string} [opts.controller]
 * @param {string} [opts.dialect]
 * @param {string} [opts.setupSuffix]
 * @param {string} [opts.extension]
 * @returns {string}
 */
export function formatControllerSafeGcodeFilename(
  rawName,
  { controller = '', dialect = '', setupSuffix = '', extension = '' } = {},
) {
  const hay = `${dialect || ''} ${controller || ''}`.toLowerCase();
  const extHint = String(extension || '').trim().toLowerCase();

  const isOkuma = hay.includes('okuma') || hay.includes('osp') || extHint === '.min' || extHint === 'min';
  const isSiemens =
    !isOkuma &&
    (hay.includes('siemens') ||
      hay.includes('sinumerik') ||
      hay.includes('840d') ||
      hay.includes('828d') ||
      extHint === '.mpf' ||
      extHint === 'mpf');
  const isHeidenhain =
    !isOkuma &&
    !isSiemens &&
    (hay.includes('heidenhain') || hay.includes('tnc') || extHint === '.h' || extHint === 'h');

  let allowUnderscore = true;
  let mustStartLetter = false;
  let digitPrefix = '';
  let maxStemLen = 32;
  let finalExt = _normalizeControllerExt(extension, '.NC');

  if (isOkuma) {
    allowUnderscore = false;
    mustStartLetter = true;
    digitPrefix = 'P';
    maxStemLen = 16;
    finalExt = '.MIN';
  } else if (isSiemens) {
    allowUnderscore = true;
    mustStartLetter = true;
    digitPrefix = 'P_';
    maxStemLen = 24;
    finalExt = '.MPF';
  } else if (isHeidenhain) {
    allowUnderscore = true;
    mustStartLetter = false;
    digitPrefix = '';
    maxStemLen = 24;
    finalExt = '.H';
  }

  let base = _sanitizeAsciiFilenameToken(_stripKnownProgramExt(rawName), allowUnderscore);
  if (!base) base = 'PROGRAM';
  if (mustStartLetter && /^[0-9]/.test(base)) {
    base = `${digitPrefix}${base}`;
  }

  const suffixCore = _sanitizeAsciiFilenameToken(setupSuffix, allowUnderscore);
  const cleanSuffix = suffixCore ? (allowUnderscore ? `_${suffixCore}` : suffixCore) : '';

  let stem;
  if (!cleanSuffix) {
    stem = base.slice(0, maxStemLen);
    if (allowUnderscore) stem = stem.replace(/_+$/g, '');
    if (!stem) stem = 'PROGRAM';
  } else if (cleanSuffix.length >= maxStemLen) {
    let s = cleanSuffix.replace(/^_+/g, '');
    if (mustStartLetter && /^[0-9]/.test(s)) s = `${digitPrefix}${s}`;
    stem = s.slice(0, maxStemLen);
    if (allowUnderscore) stem = stem.replace(/_+$/g, '');
    if (!stem) stem = 'PROGRAM';
  } else {
    const baseBudget = maxStemLen - cleanSuffix.length;
    let head = base.slice(0, baseBudget);
    if (allowUnderscore) head = head.replace(/_+$/g, '');
    if (!head) {
      let s = cleanSuffix.replace(/^_+/g, '');
      if (mustStartLetter && /^[0-9]/.test(s)) s = `${digitPrefix}${s}`;
      stem = s.slice(0, maxStemLen);
    } else {
      stem = `${head}${cleanSuffix}`;
    }
  }

  return `${stem}${finalExt}`;
}

/**
 * Build structured view model for the top-right Account & Company dropdown menu.
 */
export function buildAccountMenuModel(opts = {}) {
  const {
    user = null,
    teams = [],
    activeTeamId = null,
    multiTenant = false,
    orgName = '',
    wsState = 'disconnected',
    theme = 'dark',
    mode = 'edit',
  } = opts;
  const safeUser = user && typeof user === 'object' ? user : {};
  const userName = String(safeUser.name || safeUser.email || 'Account').trim();
  const userEmail = String(safeUser.email || '').trim();
  const initials = getUserInitials(safeUser);
  const resolvedTheme = theme === 'light' ? 'light' : 'dark';
  const resolvedMode = mode === 'view' ? 'view' : 'edit';
  const syncLabel =
    wsState === 'connected'
      ? 'Live sync connected'
      : wsState === 'reconnecting'
        ? 'Reconnecting live sync…'
        : wsState === 'connecting'
          ? 'Connecting live sync…'
          : 'Cloud sync';
  const teamList = Array.isArray(teams)
    ? teams.map((t) => ({
        id: t.id,
        name: t.name || 'Company',
        memberCount: Number.isFinite(Number(t.memberCount)) ? Number(t.memberCount) : null,
        role: t.role || '',
        active: Boolean(activeTeamId && t.id === activeTeamId),
      }))
    : [];
  return {
    userName,
    userEmail,
    initials,
    syncState: wsState || 'disconnected',
    syncLabel,
    orgName: String(orgName || '').trim(),
    showCompanySection: Boolean(multiTenant),
    teams: teamList,
    activeTeamId: activeTeamId || null,
    canManageMembers: Boolean(multiTenant && (activeTeamId || teamList.length > 0)),
    showCreateTeam: Boolean(multiTenant),
    theme: resolvedTheme,
    themeToggleLabel: resolvedTheme === 'light' ? 'Switch to Dark Theme' : 'Switch to Light Theme',
    mode: resolvedMode,
    isViewMode: resolvedMode === 'view',
  };
}

/**
 * Resolve the single unified top-bar status pill from compile status and formal
 * safety certification state. Priority:
 *   1. Compiling / Pending -> busy spinner + "Compiling…"
 *   2. Crashes / Compile Errors -> red pill -> click opens Diagnostics
 *   3. Certifying -> busy spinner + "Certifying…"
 *   4. Certification Failed -> red pill -> click opens Diagnostics
 *   5. Warnings -> amber pill ("N warnings") -> click opens Diagnostics
 *   6. Certified & Clean -> green pill ("Certified" / "Safety Certified") -> click opens Cert Modal
 *   7. Valid / Clean -> green pill ("Valid") -> click triggers/views Cert Modal
 *   8. Idle / Ready / Offline -> quiet pill ("Ready" / "Offline Mode") -> click triggers/views Cert Modal
 */
export function resolveUnifiedStatusState(opts = {}) {
  const {
    compileState = 'idle',
    statusText = 'Ready',
    statusCls = '',
    certBadge = null,
    certifying = false,
  } = opts;

  const safeStatusText = String(statusText || 'Ready').trim() || 'Ready';
  const badge = certBadge && typeof certBadge === 'object'
    ? certBadge
    : { state: 'idle', label: 'Cert Ready', title: 'Compile a valid program to run formal safety certification' };

  let kind = 'idle';
  let label = safeStatusText;
  let icon = '◆';
  let clickAction = 'cert-modal';

  if (compileState === 'compiling' || compileState === 'pending') {
    kind = 'busy';
    label = 'Compiling…';
    icon = '';
    clickAction = 'diagnostics';
  } else if (statusCls === 'is-error') {
    kind = 'error';
    label = safeStatusText;
    icon = '⚠';
    clickAction = 'diagnostics';
  } else if (certifying || badge.state === 'certifying') {
    kind = 'busy';
    label = 'Certifying…';
    icon = '';
    clickAction = 'cert-modal';
  } else if (badge.state === 'failed') {
    kind = 'error';
    label = 'Cert Failed';
    icon = '⚠';
    clickAction = 'diagnostics';
  } else if (statusCls === 'is-warn') {
    kind = 'warn';
    label = safeStatusText.replace(/^Valid\s*[·•-]\s*/i, '') || safeStatusText;
    icon = '⚠';
    clickAction = 'diagnostics';
  } else if (badge.state === 'lean4') {
    kind = 'certified';
    label = 'Certified';
    icon = '✓';
    clickAction = 'cert-modal';
  } else if (badge.state === 'wasm_gate') {
    kind = 'certified';
    label = 'Safety Certified';
    icon = '✓';
    clickAction = 'cert-modal';
  } else if (statusCls === 'is-ok') {
    kind = 'ok';
    label = 'Valid';
    icon = '✓';
    clickAction = 'cert-modal';
  } else {
    kind = 'idle';
    label = safeStatusText;
    icon = '◆';
    clickAction = 'cert-modal';
  }

  const certSummary = badge.title || badge.label || 'Cert Ready';
  const actionHint =
    clickAction === 'diagnostics'
      ? 'Click to open Diagnostics'
      : 'Click for Safety Certification details';
  const title = `Compile: ${safeStatusText} · Safety: ${certSummary} (${actionHint})`;
  const ariaLabel = icon ? `${label} — ${actionHint}` : `${label}`;

  return {
    kind,
    label,
    icon,
    certState: badge.state || 'idle',
    clickAction,
    title,
    ariaLabel,
  };
}

const FLAVOR_META = [
  { id: 'mill_3axis', shortLabel: '3-Axis', fullLabel: '3-Axis Milling' },
  { id: 'mill_5axis', shortLabel: '5-Axis', fullLabel: '5-Axis Milling' },
  { id: 'lathe', shortLabel: 'Lathe', fullLabel: 'CNC Lathe' },
  { id: 'mill_turn', shortLabel: 'Mill-Turn', fullLabel: 'Multi-Tasking Mill-Turn' },
];

const DIALECT_ORDER = [
  'fanuc',
  'haas',
  'siemens',
  'mitsubishi',
  'mazak',
  'syntec',
  'brother',
  'okuma',
  'heidenhain',
  'linuxcnc',
  'hurco',
  'other',
];

const DIALECT_LABELS = {
  fanuc: 'Fanuc',
  haas: 'Haas',
  siemens: 'Siemens',
  mitsubishi: 'Mitsubishi',
  mazak: 'Mazak',
  syntec: 'Syntec',
  brother: 'Brother',
  okuma: 'Okuma',
  heidenhain: 'Heidenhain',
  linuxcnc: 'LinuxCNC',
  hurco: 'Hurco',
  other: 'Other',
};

export class ClearNCStudioElement extends HTMLElement {
  static get observedAttributes() {
    return [
      'mode',
      'layout',
      'theme',
      'api-base',
      'controller',
      'optimize-tools',
      'has-probe',
      'pickup-mode',
      'step-provider-url',
    ];
  }

  constructor() {
    super();
    this.attachShadow({ mode: 'open' });

    this.schema = FALLBACK_SCHEMA;
    this.examples = FALLBACK_EXAMPLES.slice();
    this.online = false;
    this._backend = null; // 'http' | 'wasm' | null
    this.workspace = new ClearNCWorkspace();
    this.stepProvider = new ClearNCStepProviderClient({ workspace: this.workspace });
    this._lastStepSummary = null;
    this._stepCadMeshes = new Map(); // workspaceFileId -> cad_mesh

    this._mode = 'edit';
    this._layout = 'both'; // 'code' | 'both' | 'visual'
    this._theme = 'dark';
    this._apiBase = '';
    this._controller = '';
    this._optimizeToolChanges = null; // null lets ClearNC program `tool_order` decide (defaults to batched)
    this._optionalStopOnToolChange = false;
    this._stageExportFilter = 'all'; // 'all' | 'only:<name>' | 'resume:<name>'
    this._stageRecoveryOverrides = new Map(); // stageName -> { skip_facing, skip_all_ops, already_at_z_mm, from_z_mm }
    this._stageNames = [];
    this._stageRecoveryOpen = false;
    this._jobToolRefOverrides = new Map(); // toolName -> boolean (true = Already Set / Skip, false = Needs Touch-Off)
    this._pickupMode = 'auto'; // 'auto' | 'manual' | 'guided_macro' | 'probe'
    this._resolution = 'high';
    this._userPickedResolution = false;
    this._preserveVizPosOnNextFlush = false;
    this._uiMode = 'desktop'; // 'desktop' | 'mobile'
    this._mobileTab = '3d'; // 'files' | '3d' | 'code' | 'gcode' | 'more'
    this._mobileSubsheet = null; // null | 'timeline' | 'health' | 'diagnostics'
    this._mobileSubsheetReturnTab = '3d';
    this._mobileCodeLocked = true;
    this._mobileCodeWrap = false;
    this._mobileCodeMoreOpen = false;
    this._mobileDrawerOpen = false;
    this._mobileDrawerTeamOpen = false;
    this._mobileJobSheetOpen = false;
    this._mobileFilesSearch = '';
    this._mobileFilesFilter = 'all';
    this._mobileMyProgsCollapsed = false;
    this._mobileGcodeTraceExplicit = false;
    this._mobileFileActionSheet = null;
    this._mobileExampleBarDismissed = false;
    this._showReturnToMobilePill = false;
    this._mobileResizeRaf = null;
    this._activeTab = 'visualize';
    this._selectedGcodeSetup = null;
    this._machineDialectFilter = 'all';
    this._pickerPreviewFlavor = null;
    this._machineFocusIndex = -1;

    this._sidebarOpen = true;
    this._filesPanelWidth = null;
    this._filesPanelRelayoutRaf = null;
    this._cleanupFilesPanelResizer = null;
    this._activeExampleId = null;
    this._exampleDirty = false;
    this._viewStates = new Map(); // tabKey -> { selectionStart, selectionEnd, scrollTop, scrollLeft }
    this._saveState = 'idle'; // 'idle' | 'saving' | 'saved'
    this._renamingFileId = null;
    this._toastTimer = null;
    this._activeModalEl = null;
    this._dropzone = null;

    // Team Workspace Mode state (inactive by default until GET /api/team/config returns enabled: true)
    this.teamClient = null;
    this._teamMode = false;
    this._cloudMultiTenant = false;
    this._teamConfig = { enabled: false };
    this._teamUser = null;
    this._pendingInvite = null;
    this._cloudModalEl = null;
    this._authModalTab = 'login';
    this._teamSearchQuery = '';
    this._teamCollapsed = { personal: false, shared: false, examples: true };
    this._teamCollapsedFolders = this._readCollapsedTeamFolders();
    this._teamOpenTabs = []; // Array<{ scope, id }>
    this._activeTeamFile = null; // Full FileFull currently open in editor
    this._teamSavedSource = '';
    this._teamDirty = false;
    this._teamSaving = false;
    this._teamSaveError = false;
    this._teamSaveTimer = null;
    this._teamConflict = null;
    this._teamConflictShowDiff = true;
    this._teamRenamingKey = null;
    this._draggingTeamFile = null;
    this._teamDragExpandTimer = null;
    this._teamDragExpandKey = null;
    this._teamJustMovedId = null;
    this._teamJustMovedTimer = null;
    this._teamEditingIdleTimer = null;
    this._teamEditingSentAt = 0;
    this._teamEditingActive = false;
    this._teamUnsubs = [];
    this._fileContextMenu = null;
    this._onFileMenuDocPointerDown = null;
    this._onFileMenuDocKeyDown = null;
    this._onFileMenuScrollOrResize = null;
    this._accountMenuOpen = false;
    this._onAccountMenuDocPointerDown = null;
    this._onAccountMenuDocKeyDown = null;
    this._onAccountMenuResize = null;

    this.lastValidate = null;
    this.lastCompile = null;
    this.lastSimulation = null;
    this.lastOptimization = null;
    this.lastCertification = null;
    this._certifying = false;
    this._lastCompileError = null;
    this._lastCompiledSource = null;
    this._lastDiagnostics = [];
    this._lastGouges = [];
    this.selectedTrace = null; // TraceEntry or { setup_index, step_index, source_line, ... }
    this._activeSimGcodeLine = null; // { setupIndex, programKey, line }
    this._lastActiveGcodeRowEl = null;
    this._renderedGcodeProgramKey = null;
    this._gcodeUserScrollUntil = 0;
    this._lastGcodeAutoScrollTs = 0;
    this.programCtx = extractProgramContext('');
    this._debounceTimer = null;
    this._upgradeTimer = null;
    this._typingDebounceMs = 500;
    this._reqSeq = 0;
    this._compileSeq = 0;
    this._exactSessionSeq = 0;
    this._exactSessionId = 0;
    this._exactSessionMode = 'plan';
    this._exactSessionCompileSeq = 0;
    this._exactSessionStartedSeq = 0;
    this._exactSessionStartedMode = 'plan';
    this._exactSessionFailed = false;
    this._lastAppliedCompileSeq = 0;
    this._lastExactSessionReq = null;
    this._proveMode = null;
    this._safeRestartBlocks = null;
    this._includeTapePercent = null;
    this._preserveVizResOnNextFlush = false;
    this._compileState = 'idle'; // 'idle' | 'pending' | 'compiling'
    this._statusText = 'Ready';
    this._statusCls = '';
    this._dirtyPanels = {
      visualize: false,
      timeline: false,
      health: false,
      gcode: false,
      diagnostics: false,
    };
    this._pendingVisualizerJump = null;
    this._timelineCollapsedGroups = new Set();
    this._timelineExpandedSteps = new Set();
    this._timelineExpandedOverrides = new Set();
    this._timelineOverrideState = new Map();
    this._diagActiveFilters = new Set();
    this._diagCollapsedGroups = new Set();
    this._vizChromeObserver = null;
    this._syncingVizChrome = false;

    this._renderShell();
  }

  connectedCallback() {
    this._mode = this.getAttribute('mode') === 'view' ? 'view' : 'edit';
    const attrLayout = this.getAttribute('layout');
    const savedLayout = !attrLayout ? this._readSavedLayout() : null;
    const initLayout = attrLayout || savedLayout || 'both';
    this._layout = ['code', 'both', 'visual'].includes(initLayout) ? initLayout : 'both';
    const savedTheme = !this.hasAttribute('theme') ? this._readSavedTheme() : null;
    this._theme = this.getAttribute('theme') || savedTheme || 'dark';
    this._apiBase = (this.getAttribute('api-base') || '').replace(/\/+$/, '');
    this._controller = this.getAttribute('controller') || '';
    if (this.hasAttribute('optimize-tools')) {
      const attrVal = this.getAttribute('optimize-tools');
      this._optimizeToolChanges = attrVal === 'true' ? true : attrVal === 'false' ? false : null;
    }
    if (this.hasAttribute('pickup-mode')) {
      const pm = this.getAttribute('pickup-mode');
      this._pickupMode = ['auto', 'manual', 'guided_macro', 'probe'].includes(pm) ? pm : 'auto';
    } else if (this.hasAttribute('has-probe')) {
      this._pickupMode = this.getAttribute('has-probe') === 'true' ? 'probe' : 'auto';
    }
    if (this.hasAttribute('step-provider-url')) {
      const spUrl = (this.getAttribute('step-provider-url') || '').trim();
      if (spUrl) {
        this.stepProvider.setEmbedderProvider({ url: spUrl });
      }
    }

    const savedSidebar = this._readSavedSidebar();
    if (savedSidebar !== null) {
      this._sidebarOpen = savedSidebar && this._mode !== 'view';
    } else {
      this._sidebarOpen = window.innerWidth >= 1024 && this._mode !== 'view';
    }
    this._filesPanelWidth = readSavedFilesPanelWidth();
    this._syncSidebarVisibility();

    this._applyModeAndTheme();
    this._applyLayout({ save: false });
    this._syncUiModeFromViewport({ isInitial: true });
    this._applyFilesPanelWidth({ relayout: false });
    this._syncOptimizeToggle();
    this._syncProbeToggle();
    this._initEditor();
    this._initVisualizer();
    this.visualizer?.setMobileMode?.(this._uiMode === 'mobile');
    if (this._uiMode === 'mobile') {
      this._setMobileTab(this._mobileTab, { force: true });
    } else {
      let urlTab = null;
      try {
        const rawTab = new URLSearchParams(window.location.search).get('tab');
        if (rawTab) {
          const normalized = rawTab.trim().toLowerCase();
          if (['visualize', 'timeline', 'health', 'gcode', 'diagnostics'].includes(normalized)) {
            urlTab = normalized;
          }
        }
      } catch (_e) { /* ignore malformed URL */ }
      if (urlTab && urlTab !== this._activeTab) {
        this._switchTab(urlTab);
      } else if (this._activeTab === 'visualize' && this._layout !== 'code' && this.visualizer) {
        requestAnimationFrame(() => this.visualizer?.resize?.());
      }
    }
    this._initHealthPanel();
    this._initSplitter();
    this._initFilesPanelResizer();
    this._initDropzone();
    installClearNCDevApi(this);
    this._bootstrapFromServer();

    this._onWindowResize = () => {
      if (this._mobileResizeRaf) cancelAnimationFrame(this._mobileResizeRaf);
      this._mobileResizeRaf = requestAnimationFrame(() => {
        this._mobileResizeRaf = null;
        this._syncUiModeFromViewport({ isInitial: false });
        this._applyFilesPanelWidth({ relayout: false });
      });
    };
    window.addEventListener('resize', this._onWindowResize, { passive: true });
    window.addEventListener('orientationchange', this._onWindowResize, { passive: true });
    try {
      this._coarsePointerMql = window.matchMedia('(pointer: coarse)');
      this._coarsePointerMql?.addEventListener?.('change', this._onWindowResize);
    } catch (_e) {
      this._coarsePointerMql = null;
    }

    this._onBeforeUnload = (e) => {
      this.workspace?.flush?.();
      if (this._teamMode && this._teamDirty) {
        e.preventDefault();
        e.returnValue = '';
      }
    };
    window.addEventListener('beforeunload', this._onBeforeUnload);

    this._onOpenJobSheetEvent = () => {
      if (this._uiMode === 'mobile') {
        this._openMobileJobSheet();
      }
    };
    window.addEventListener('clearnc-open-job-sheet', this._onOpenJobSheetEvent);

    this._onPwaStateChange = () => {
      this._syncMobileInstallRow();
    };
    window.addEventListener('clearnc-pwa-change', this._onPwaStateChange);
    window.addEventListener('beforeinstallprompt', this._onPwaStateChange);
    window.addEventListener('appinstalled', this._onPwaStateChange);

    this._onVisualViewportChange = () => {
      this._syncMobileKeyboardAccessoryOffset();
    };
    if (window.visualViewport) {
      window.visualViewport.addEventListener('resize', this._onVisualViewportChange);
      window.visualViewport.addEventListener('scroll', this._onVisualViewportChange);
    }

    this._onGlobalKeyDownMobile = (e) => {
      if (e.key !== 'Escape' || this._uiMode !== 'mobile') return;
      if (this._mobileFileActionSheet) {
        e.preventDefault();
        this._closeMobileActionSheet();
      } else if (this._mobileJobSheetOpen) {
        e.preventDefault();
        this._closeMobileJobSheet();
      } else if (this._mobileDrawerOpen) {
        e.preventDefault();
        if (this._mobileDrawerTeamOpen) {
          this._setMobileDrawerTeamOpen(false);
        } else {
          this._setMobileDrawerOpen(false);
        }
      } else if (this._mobileCodeMoreOpen) {
        e.preventDefault();
        this._setMobileCodeMoreOpen(false);
      }
    };
    document.addEventListener('keydown', this._onGlobalKeyDownMobile);
  }

  disconnectedCallback() {
    clearTimeout(this._debounceTimer);
    this._debounceTimer = null;
    clearTimeout(this._upgradeTimer);
    this._upgradeTimer = null;
    clearTimeout(this._teamSaveTimer);
    this._teamSaveTimer = null;
    if (this._mobileResizeRaf) {
      cancelAnimationFrame(this._mobileResizeRaf);
      this._mobileResizeRaf = null;
    }
    if (this._filesPanelRelayoutRaf) {
      cancelAnimationFrame(this._filesPanelRelayoutRaf);
      this._filesPanelRelayoutRaf = null;
    }
    if (this._cleanupFilesPanelResizer) {
      this._cleanupFilesPanelResizer();
      this._cleanupFilesPanelResizer = null;
    }
    if (this._vizChromeObserver) {
      this._vizChromeObserver.disconnect();
      this._vizChromeObserver = null;
    }
    if (this._onWindowResize) {
      window.removeEventListener('resize', this._onWindowResize);
      window.removeEventListener('orientationchange', this._onWindowResize);
    }
    if (this._onOpenJobSheetEvent) {
      window.removeEventListener('clearnc-open-job-sheet', this._onOpenJobSheetEvent);
    }
    if (this._onPwaStateChange) {
      window.removeEventListener('clearnc-pwa-change', this._onPwaStateChange);
      window.removeEventListener('beforeinstallprompt', this._onPwaStateChange);
      window.removeEventListener('appinstalled', this._onPwaStateChange);
    }
    if (this._onVisualViewportChange && window.visualViewport) {
      window.visualViewport.removeEventListener('resize', this._onVisualViewportChange);
      window.visualViewport.removeEventListener('scroll', this._onVisualViewportChange);
    }
    if (this._onGlobalKeyDownMobile) {
      document.removeEventListener('keydown', this._onGlobalKeyDownMobile);
    }
    try {
      this._coarsePointerMql?.removeEventListener?.('change', this._onWindowResize);
    } catch (_e) { /* ignore */ }
    this._coarsePointerMql = null;
    clearTimeout(this._teamDragExpandTimer);
    this._teamDragExpandTimer = null;
    clearTimeout(this._teamJustMovedTimer);
    this._teamJustMovedTimer = null;
    clearTimeout(this._teamEditingIdleTimer);
    this._teamEditingIdleTimer = null;
    this._closeFileContextMenu({ restoreFocus: false });
    this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
    this._cleanupTeamSubscriptions();
    this._teardownExactSession();
    this.teamClient?.disconnectWs?.();
    if (this._onBeforeUnload) {
      window.removeEventListener('beforeunload', this._onBeforeUnload);
    }
    this._dropzone?.destroy?.();
    this._dropzone = null;
    this.visualizer?.destroy?.();
    this.workspace?.flush?.();
  }

  attributeChangedCallback(name, _oldVal, newVal) {
    if (!this.rootEl) return;
    if (name === 'mode') {
      this._mode = newVal === 'view' ? 'view' : 'edit';
      this._applyModeAndTheme();
    } else if (name === 'layout') {
      const next = ['code', 'both', 'visual'].includes(newVal) ? newVal : 'both';
      this._layout = next;
      this._applyLayout({ save: false });
    } else if (name === 'theme') {
      this._theme = newVal === 'light' ? 'light' : 'dark';
      this._applyModeAndTheme();
    } else if (name === 'api-base') {
      this._apiBase = (newVal || '').replace(/\/+$/, '');
    } else if (name === 'controller') {
      this._controller = newVal || '';
      this._syncControllerDropdown();
    } else if (name === 'optimize-tools') {
      this._optimizeToolChanges = newVal === 'true' ? true : newVal === 'false' ? false : null;
      this._syncOptimizeToggle();
      this.compileNow();
    } else if (name === 'pickup-mode') {
      const next = ['auto', 'manual', 'guided_macro', 'probe'].includes(newVal) ? newVal : 'auto';
      if (next !== this._pickupMode) {
        this._pickupMode = next;
        this._syncProbeToggle();
        this.compileNow();
      }
    } else if (name === 'has-probe') {
      const next = newVal === 'true' ? 'probe' : 'auto';
      if (next !== this._pickupMode) {
        this._pickupMode = next;
        this._syncProbeToggle();
        this.compileNow();
      }
    } else if (name === 'step-provider-url') {
      const spUrl = (newVal || '').trim();
      this.stepProvider.setEmbedderProvider(spUrl ? { url: spUrl } : null);
      this._syncStepProviderBadge();
    }
  }

  /* ===== PUBLIC EMBEDDER JS API ===== */
  /**
   * Configure an external STEP-to-ClearNC provider programmatically.
   * Accepts `{ url }`, `{ bytes, name? }`, `{ adapter }`, `{ mock: true }`, a URL string, or `null` to clear.
   */
  setStepProvider(spec) {
    this.stepProvider.setEmbedderProvider(spec);
    this._syncStepProviderBadge();
  }

  getStepProviderStatus() {
    return this.stepProvider.getStatusSummary();
  }
  get layout() {
    return this._layout;
  }
  set layout(val) {
    const next = ['code', 'both', 'visual'].includes(val) ? val : 'both';
    if (next === this._layout) return;
    this._layout = next;
    this._applyLayout({ save: true, userAction: true });
  }
  get pickupMode() {
    return this._pickupMode;
  }
  set pickupMode(val) {
    const next = ['auto', 'manual', 'guided_macro', 'probe'].includes(val) ? val : 'auto';
    if (next === this._pickupMode) return;
    this._pickupMode = next;
    this._syncProbeToggle();
    this._persistActiveFileMeta();
    this.compileNow();
  }
  _getEffectivePickupMode(source = '') {
    if (this._pickupMode && this._pickupMode !== 'auto') {
      return this._pickupMode;
    }
    const fallback = this.workspace?.getSetupPresets?.()?.datumPickupFallback;
    if (fallback === 'manual') {
      const hasDeclaredProbe = /\btype\s*:\s*touch_probe\b/.test(String(source || ''));
      return hasDeclaredProbe ? 'auto' : 'manual';
    }
    return 'auto';
  }
  get hasProbe() {
    return this._pickupMode === 'probe';
  }
  set hasProbe(val) {
    this.pickupMode = val ? 'probe' : 'auto';
  }
  get optionalStopOnToolChange() {
    return this._optionalStopOnToolChange;
  }
  set optionalStopOnToolChange(val) {
    const next = Boolean(val);
    if (next === this._optionalStopOnToolChange) return;
    this._optionalStopOnToolChange = next;
    this._syncOptionalStopToggle();
    this.compileNow();
  }
  get proveMode() {
    return Boolean(this._proveMode);
  }
  set proveMode(val) {
    const next = Boolean(val);
    if (next === Boolean(this._proveMode)) return;
    this._proveMode = next;
    this._syncPostModeToggles();
    this.compileNow();
  }
  get safeRestartBlocks() {
    return this._safeRestartBlocks !== null ? Boolean(this._safeRestartBlocks) : Boolean(this._proveMode);
  }
  set safeRestartBlocks(val) {
    const next = Boolean(val);
    if (next === this.safeRestartBlocks && this._safeRestartBlocks !== null) return;
    this._safeRestartBlocks = next;
    this._syncPostModeToggles();
    this.compileNow();
  }
  _defaultIncludeTapePercent() {
    const m = this._getActiveMachineProfile?.();
    const dialect = String(m?.dialect || this._controller || '').toLowerCase();
    if (!dialect) return false;
    if (
      dialect.includes('mitsubishi') ||
      dialect.includes('m80') ||
      dialect.includes('siemens') ||
      dialect.includes('okuma')
    ) {
      return false;
    }
    return true;
  }
  get includeTapePercent() {
    return this._includeTapePercent !== null
      ? Boolean(this._includeTapePercent)
      : this._defaultIncludeTapePercent();
  }
  set includeTapePercent(val) {
    const next = Boolean(val);
    this._includeTapePercent = next === this._defaultIncludeTapePercent() ? null : next;
    this._syncPostModeToggles();
    this.compileNow();
  }
  _buildPostModeFields() {
    const out = {};
    if (this._proveMode !== null && this._proveMode !== undefined) {
      out.prove_mode = Boolean(this._proveMode);
    }
    if (this._safeRestartBlocks !== null && this._safeRestartBlocks !== undefined) {
      out.safe_restart_blocks = Boolean(this._safeRestartBlocks);
    }
    if (this._includeTapePercent !== null && this._includeTapePercent !== undefined) {
      out.include_tape_percent = Boolean(this._includeTapePercent);
    }
    return out;
  }
  _syncPostModeToggles() {
    const proveOn = Boolean(this._proveMode);
    const srOn = this._safeRestartBlocks !== null ? Boolean(this._safeRestartBlocks) : proveOn;
    const tapeOn = this.includeTapePercent;
    const flavor = this.programCtx?.flavor || 'mill_3axis';
    const m = this._getActiveMachineProfile?.();
    const dialect = String(m?.dialect || this._controller || '').toLowerCase();
    const tapeApplicable =
      (flavor === 'mill_3axis' || flavor === 'mill_5axis') &&
      !dialect.includes('siemens') &&
      !dialect.includes('okuma');
    if (this.proveModeBtnEl) {
      this.proveModeBtnEl.classList.toggle('active', proveOn);
      this.proveModeBtnEl.setAttribute('aria-pressed', proveOn ? 'true' : 'false');
    }
    if (this.safeRestartBtnEl) {
      this.safeRestartBtnEl.classList.toggle('active', srOn);
      this.safeRestartBtnEl.setAttribute('aria-pressed', srOn ? 'true' : 'false');
    }
    if (this.tapePercentBtnEl) {
      this.tapePercentBtnEl.hidden = !tapeApplicable;
      this.tapePercentBtnEl.classList.toggle('active', tapeOn);
      this.tapePercentBtnEl.setAttribute('aria-pressed', tapeOn ? 'true' : 'false');
    }
  }
  _buildMill3PostOptions() {
    const opts = {};
    if (this._optionalStopOnToolChange) {
      opts.optional_stop_on_tool_change = true;
    }
    if (this._proveMode !== null && this._proveMode !== undefined) {
      opts.prove_mode = Boolean(this._proveMode);
    }
    if (this._safeRestartBlocks !== null && this._safeRestartBlocks !== undefined) {
      opts.safe_restart_blocks = Boolean(this._safeRestartBlocks);
    }
    if (this._includeTapePercent !== null && this._includeTapePercent !== undefined) {
      opts.include_tape_percent = Boolean(this._includeTapePercent);
    }
    if (this._stageExportFilter && this._stageExportFilter !== 'all') {
      if (this._stageExportFilter.startsWith('only:')) {
        opts.only_stage = this._stageExportFilter.slice(5);
      } else if (this._stageExportFilter.startsWith('resume:')) {
        opts.resume_from_stage = this._stageExportFilter.slice(7);
      }
    }
    if (this._stageRecoveryOverrides && this._stageRecoveryOverrides.size > 0) {
      const overrides = [];
      for (const [stage, ov] of this._stageRecoveryOverrides.entries()) {
        if (!this._stageNames.includes(stage)) continue;
        const hasAny =
          Boolean(ov.skip_facing) ||
          Boolean(ov.skip_all_ops) ||
          (ov.already_at_z_mm !== null && ov.already_at_z_mm !== undefined && Number.isFinite(ov.already_at_z_mm)) ||
          (ov.from_z_mm !== null && ov.from_z_mm !== undefined && Number.isFinite(ov.from_z_mm));
        if (!hasAny) continue;
        const entry = {
          stage,
          skip_facing: Boolean(ov.skip_facing),
          skip_all_ops: Boolean(ov.skip_all_ops),
        };
        if (ov.already_at_z_mm !== null && ov.already_at_z_mm !== undefined && Number.isFinite(ov.already_at_z_mm)) {
          entry.already_at_z_mm = ov.already_at_z_mm;
        }
        if (ov.from_z_mm !== null && ov.from_z_mm !== undefined && Number.isFinite(ov.from_z_mm)) {
          entry.from_z_mm = ov.from_z_mm;
        }
        overrides.push(entry);
      }
      if (overrides.length > 0) {
        opts.stage_overrides = overrides;
      }
    }
    return Object.keys(opts).length > 0 ? opts : null;
  }
  _syncOptionalStopToggle() {
    if (this.optStopBtnEl) {
      const on = Boolean(this._optionalStopOnToolChange);
      this.optStopBtnEl.classList.toggle('active', on);
      this.optStopBtnEl.setAttribute('aria-pressed', on ? 'true' : 'false');
      this.optStopBtnEl.title = on
        ? 'M01 Optional Stop before each tool change: ON (click to disable)'
        : 'Emit M01 optional stop at safe Z home before each tool change (mill_3axis)';
    }
    this._syncMobileJobSheet();
  }
  _syncStageExportSelector(source) {
    if (!this.stageExportSelectEl) return;
    const names = [];
    if (typeof source === 'string' && /\bstages\s*:/.test(source)) {
      const re = /\bstage\s*\([^)]*?\bname\s*:\s*"([^"]+)"/g;
      let m;
      while ((m = re.exec(source)) !== null) {
        if (!names.includes(m[1])) names.push(m[1]);
      }
    }
    this._stageNames = names;
    if (names.length < 2) {
      if (this.stageControlsEl) this.stageControlsEl.style.display = 'none';
      this.stageExportSelectEl.style.display = 'none';
      if (this.stageRecoveryWrapEl) this.stageRecoveryWrapEl.style.display = 'none';
      this._closeStageRecoveryPopover();
      if (this._stageExportFilter !== 'all') {
        this._stageExportFilter = 'all';
      }
      if (this._stageRecoveryOverrides.size > 0) {
        this._stageRecoveryOverrides.clear();
      }
      this._syncMobileJobSheet();
      return;
    }
    const prev = this._stageExportFilter;
    const options = [{ val: 'all', label: `All Stages (${names.length})` }];
    for (const nm of names) {
      options.push({ val: `only:${nm}`, label: `Only: ${nm}` });
    }
    for (let i = 1; i < names.length; i++) {
      options.push({ val: `resume:${names[i]}`, label: `Resume: ${names[i]}+` });
    }
    const key = options.map((o) => o.val).join('|');
    if (this.stageExportSelectEl.dataset.optsKey !== key) {
      this.stageExportSelectEl.innerHTML = options
        .map((o) => `<option value="${o.val.replace(/"/g, '&quot;')}">${o.label.replace(/</g, '&lt;')}</option>`)
        .join('');
      this.stageExportSelectEl.dataset.optsKey = key;
    }
    const valid = options.some((o) => o.val === prev);
    this._stageExportFilter = valid ? prev : 'all';
    this.stageExportSelectEl.value = this._stageExportFilter;
    if (this.stageControlsEl) this.stageControlsEl.style.display = '';
    this.stageExportSelectEl.style.display = '';
    if (this.stageRecoveryWrapEl) this.stageRecoveryWrapEl.style.display = '';
    this._syncStageRecoveryUi();
    this._syncMobileJobSheet();
  }
  _syncStageRecoveryUi() {
    if (this.stageRecoveryBtnEl) {
      let activeCount = 0;
      for (const nm of this._stageNames) {
        const ov = this._stageRecoveryOverrides.get(nm);
        if (
          ov &&
          (ov.skip_facing ||
            ov.skip_all_ops ||
            Number.isFinite(ov.already_at_z_mm) ||
            Number.isFinite(ov.from_z_mm))
        ) {
          activeCount++;
        }
      }
      this.stageRecoveryBtnEl.classList.toggle('active', activeCount > 0);
      this.stageRecoveryBtnEl.setAttribute('aria-expanded', this._stageRecoveryOpen ? 'true' : 'false');
      this.stageRecoveryBtnEl.textContent = activeCount > 0 ? `Recovery (${activeCount})` : 'Recovery';
      if (this._stageRecoveryOpen) {
        this._renderStageRecoveryPopover();
      }
    }
    this._syncMobileJobSheet();
  }
  _closeStageRecoveryPopover() {
    this._stageRecoveryOpen = false;
    if (this.stageRecoveryPopoverEl) {
      this.stageRecoveryPopoverEl.hidden = true;
    }
    if (this.stageRecoveryBtnEl) {
      this.stageRecoveryBtnEl.setAttribute('aria-expanded', 'false');
    }
  }
  _renderStageRecoveryPopover() {
    if (!this.stageRecoveryListEl) return;
    const rows = this._stageNames
      .map((nm) => {
        const ov = this._stageRecoveryOverrides.get(nm) || {};
        const esc = nm.replace(/&/g, '&amp;').replace(/"/g, '&quot;').replace(/</g, '&lt;');
        const atZVal = Number.isFinite(ov.already_at_z_mm) ? String(ov.already_at_z_mm) : '';
        const topZVal = Number.isFinite(ov.from_z_mm) ? String(ov.from_z_mm) : '';
        return `
          <div class="stage-recovery-row" data-stage-name="${esc}">
            <div class="stage-recovery-name">${esc}</div>
            <label class="stage-recovery-chk" title="Skip face_mill passes in this stage">
              <input type="checkbox" data-rec-field="skip_facing" ${ov.skip_facing ? 'checked' : ''} />
              <span>Skip Face</span>
            </label>
            <label class="stage-recovery-chk" title="Skip ALL operations in this stage">
              <input type="checkbox" data-rec-field="skip_all_ops" ${ov.skip_all_ops ? 'checked' : ''} />
              <span>Skip All</span>
            </label>
            <label class="stage-recovery-num" title="Pre-machined top Z (mm) when facing is skipped, e.g. -1.5">
              <span>At Z</span>
              <input type="number" step="0.1" placeholder="auto" data-rec-field="already_at_z_mm" value="${atZVal}" />
            </label>
            <label class="stage-recovery-num" title="Override raw stock top Z (mm) for thicker stage stock, e.g. 0.3">
              <span>Top Z</span>
              <input type="number" step="0.1" placeholder="auto" data-rec-field="from_z_mm" value="${topZVal}" />
            </label>
          </div>
        `;
      })
      .join('');
    this.stageRecoveryListEl.innerHTML = rows;
  }
  get optimizeToolChanges() {
    return this._optimizeToolChanges;
  }
  set optimizeToolChanges(val) {
    const next = val === null || val === undefined || val === 'auto' ? null : Boolean(val);
    if (next === this._optimizeToolChanges) return;
    this._optimizeToolChanges = next;
    this._syncOptimizeToggle();
    this._persistActiveFileMeta();
    this.compileNow();
  }
  get source() {
    return this.editor ? this.editor.getValue() : '';
  }
  set source(val) {
    this.setSource(val);
  }
  get mode() {
    return this._mode;
  }
  set mode(val) {
    this.setAttribute('mode', val === 'view' ? 'view' : 'edit');
  }
  get theme() {
    return this._theme;
  }
  set theme(val) {
    this.setAttribute('theme', val === 'light' ? 'light' : 'dark');
  }

  setSource(text, { compile = true, keepHistory = false, preserveToolRefOverrides = false } = {}) {
    if (!this.editor) return;
    if (!preserveToolRefOverrides && this._jobToolRefOverrides) {
      this._jobToolRefOverrides.clear();
    }
    this.editor.setValue(text, { silent: true, keepHistory });
    this.programCtx = extractProgramContext(text);
    this.selectedTrace = null;
    this.editor.setHighlightRange(null);
    this._updateProgramHeader();
    this._syncControllerDropdown();
    this._updateTimelineBadge();
    this._renderOrMarkDirty('timeline');
    if (compile) this.compileNow();
  }

  loadExample(id, { keepHistory = false, compile = true } = {}) {
    const ex = this.examples.find((e) => e.id === id);
    if (!ex) return;
    this._saveCurrentViewState();
    this.workspace?.flush?.();
    if (this._teamMode) {
      clearTimeout(this._teamSaveTimer);
      this._teamSaveTimer = null;
      this._activeTeamFile = null;
      this._teamSavedSource = '';
      this._teamDirty = false;
      this._teamConflict = null;
      this._renderTeamConflictBanner();
      this.teamClient?.sendPresenceOpen?.(null);
    }
    this._activeExampleId = ex.id;
    this._exampleDirty = false;
    this._saveState = 'idle';
    if (this.workspace?.isInitialized) {
      this.workspace.setActiveTab(null).catch(() => {});
    }
    this._activeFileOwnerKey = `ex:${ex.id}`;
    if (this.exampleSelectEl) this.exampleSelectEl.value = ex.id;
    this.visualizer?.setTargetCadMesh?.(null, { ownerKey: this._activeFileOwnerKey, deferDeviation: Boolean(compile) });
    this.setSource(ex.source, { compile, keepHistory });
    this._restoreViewState(`ex:${ex.id}`);
    this._renderEditorTabs();
    this._renderWorkspaceSidebar();
    this._syncExampleEditBar();
  }

  async _executeCompileRequest(seq, source, controller, toolOffsets, mill3Post, resolution, toolSetup = null) {
    let valJson = null;
    let compJson = null;
    let sim = null;
    let opt = null;
    const effectiveToolSetup = toolSetup || this._buildToolSetupOptions(source);
    const effectivePickupMode = this._getEffectivePickupMode(source);

    const postModeFields = this._buildPostModeFields();
    if (this._backend === 'wasm') {
      const fullRes = await ClearNCWasm.compileFull({
        source,
        controller: controller || null,
        tool_offsets: toolOffsets,
        tool_setup: effectiveToolSetup,
        optimize_tool_changes: this._optimizeToolChanges,
        resolution,
        pickup_mode: effectivePickupMode,
        has_probe: effectivePickupMode === 'probe',
        ...postModeFields,
        ...(mill3Post ? { mill3_post: mill3Post } : {}),
      });
      if (fullRes?.superseded || seq !== this._compileSeq) {
        return { superseded: true };
      }
      valJson = fullRes?.validate || null;
      compJson = fullRes?.compile || null;
      const simJson = fullRes?.simulate || null;
      sim = compJson?.simulation || simJson?.simulation || null;
      opt = compJson?.optimization || simJson?.optimization || null;
      return { superseded: false, valJson, compJson, sim, opt };
    }

    const [valRes, compRes] = await Promise.all([
      fetch(`${this._apiBase}/api/validate`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ source }),
      }),
      fetch(`${this._apiBase}/api/compile`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          source,
          controller: controller || null,
          tool_offsets: toolOffsets,
          tool_setup: effectiveToolSetup,
          optimize_tool_changes: this._optimizeToolChanges,
          resolution,
          pickup_mode: effectivePickupMode,
          has_probe: effectivePickupMode === 'probe',
          ...postModeFields,
          ...(mill3Post ? { mill3_post: mill3Post } : {}),
        }),
      }),
    ]);

    if (seq !== this._compileSeq) return { superseded: true };

    valJson = valRes.ok ? await valRes.json() : null;
    compJson = compRes.ok ? await compRes.json() : null;

    if (!valJson && !compJson) {
      throw new Error('Server returned an invalid response');
    }

    sim = compJson?.simulation || null;
    opt = compJson?.optimization || null;
    if (!sim && source.trim()) {
      try {
        const simRes = await fetch(`${this._apiBase}/api/simulate`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({
            source,
            optimize_tool_changes: this._optimizeToolChanges,
            resolution,
            pickup_mode: effectivePickupMode,
            has_probe: effectivePickupMode === 'probe',
          }),
        });
        if (seq !== this._compileSeq) return { superseded: true };
        if (simRes.ok) {
          const simJson = await simRes.json();
          sim = simJson?.simulation || null;
          if (!opt && simJson?.optimization) opt = simJson.optimization;
        }
      } catch (_e) { /* optional endpoint fallback */ }
    }

    return { superseded: false, valJson, compJson, sim, opt };
  }

  _applyCompileResult(
    seq,
    source,
    valJson,
    compJson,
    sim,
    opt,
    {
      isPreviewTier = false,
      preservePosition = false,
      controller = null,
      toolOffsets = null,
      toolSetup = null,
      mill3Post = null,
      resolution = this._resolution,
    } = {}
  ) {
    if (seq !== this._compileSeq) return;
    this._lastAppliedCompileSeq = seq;
    this._setCompileState('idle');
    this.online = true;
    this._lastCompileError = null;
    this._lastCompiledSource = source;
    this.lastValidate = valJson;
    this.lastCompile = compJson;
    this.lastSimulation = sim;
    this.lastOptimization = opt;
    this.lastCertification = null;
    this._certifying = false;

    const diags =
      compJson?.validation?.diagnostics ||
      valJson?.validation?.diagnostics ||
      [];
    const errCount = diags.filter((d) => d.severity === 'error').length;
    const warnCount = diags.filter((d) => d.severity === 'warning').length;
    const crashCount = sim?.collision_count || 0;
    const gcVerify = compJson?.gcode_verification || null;
    const gouges = Array.isArray(gcVerify?.gouges) ? gcVerify.gouges : [];
    const gougeCount = gcVerify?.part_gouges_total || gouges.length || 0;
    const gcFailed = gcVerify && !gcVerify.ok;

    this._lastDiagnostics = diags;
    this._lastGouges = gouges;
    this._pendingVisualizerJump = null;

    this.editor.setDiagnostics(diags);
    this.editor.setAutoDefaultsAudit(
      compJson?.auto_defaults_audit || null,
      source,
      compJson?.process_health || null
    );

    if (crashCount > 0 && gougeCount > 0) {
      this._setStatus(`${crashCount} crash${crashCount === 1 ? '' : 'es'} · ${gougeCount} gouge${gougeCount === 1 ? '' : 's'}`, 'is-error');
    } else if (crashCount > 0) {
      this._setStatus(`${crashCount} crash${crashCount === 1 ? '' : 'es'} · ${errCount} error${errCount === 1 ? '' : 's'}`, 'is-error');
    } else if (gougeCount > 0) {
      this._setStatus(`${gougeCount} part gouge${gougeCount === 1 ? '' : 's'}`, 'is-error');
    } else if (gcFailed) {
      this._setStatus(`G-code verify failed · ${gcVerify.error_count || errCount} error${(gcVerify.error_count || errCount) === 1 ? '' : 's'}`, 'is-error');
    } else if (errCount > 0) {
      this._setStatus(`${errCount} error${errCount === 1 ? '' : 's'}`, 'is-error');
    } else if (warnCount > 0) {
      this._setStatus(`Valid · ${warnCount} warning${warnCount === 1 ? '' : 's'}`, 'is-warn');
    } else {
      const cyc = compJson?.estimated_cycle_seconds;
      const prefix = gcVerify?.ok ? 'Verified' : 'Valid';
      this._setStatus(
        cyc !== null && cyc !== undefined
          ? `${prefix} · Est. ${formatCycleTime(cyc)}`
          : `${prefix} · 0 errors`,
        'is-ok'
      );
    }

    // Ensure selected G-code setup key is valid (keep 'tool_setup' accessible whenever >= 1 tool is used)
    const usedTools = this._getCompiledUsedTools(compJson);
    const hasToolSetupTab = Boolean(compJson?.tool_setup_gcode) || usedTools.length > 0;
    if (compJson?.gcode && typeof compJson.gcode === 'object') {
      const keys = Object.keys(compJson.gcode);
      const validKeys = hasToolSetupTab ? [...keys, 'tool_setup'] : keys;
      if (!this._selectedGcodeSetup || !validKeys.includes(this._selectedGcodeSetup)) {
        this._selectedGcodeSetup = keys[0] || null;
      }
    } else if (hasToolSetupTab && this._selectedGcodeSetup === 'tool_setup') {
      this._selectedGcodeSetup = 'tool_setup';
    } else {
      this._selectedGcodeSetup = null;
    }

    this._updateProgramHeader();
    this._renderOptimizationBanner(opt);
    this._updateAllTabBadges(sim, gougeCount, diags, compJson?.process_health || null);
    this._updateCertificationBadge();

    if (preservePosition) {
      this._preserveVizPosOnNextFlush = true;
    }
    if (isPreviewTier) {
      this._preserveVizResOnNextFlush = true;
    }

    // Lazy panel rendering: mark all 5 output panels dirty, then flush ONLY the
    // currently visible active tab (skipping all right-hand renders in Code-only layout).
    this._markAllPanelsDirty();
    if (this._isRightPaneVisible()) {
      this._flushActivePanel();
    } else if (this.visualizer?.playing) {
      this.visualizer.pause();
    }

    this.dispatchEvent(
      new CustomEvent('clearnc-compile', {
        detail: { validate: valJson, compile: compJson, previewTier: isPreviewTier },
        bubbles: true,
        composed: true,
      })
    );

    // Start/refresh stateful WASM exact 3D session asynchronously on the dedicated exactWorker
    // for BOTH Tier-1 preview and full compiles so interactive edits never leave _exactSessionId === 0.
    if (sim && source && source.trim()) {
      const exactReq = this._buildExactSessionRequest({
        source,
        controller,
        toolOffsets,
        toolSetup,
        mill3Post,
        compJson,
      });
      this._lastExactSessionReq = { seq, req: exactReq };
      const exactMode = this.visualizer?.simSource === 'gcode' ? 'gcode' : 'plan';
      const alreadyStartedForSeq =
        this._exactSessionStartedSeq === seq &&
        this._exactSessionStartedMode === exactMode &&
        !this._exactSessionFailed;
      if (!alreadyStartedForSeq) {
        this._startExactSession(seq, exactReq, exactMode);
      }
    } else if (!sim) {
      this._teardownExactSession();
    }

    // Run formal safety certification asynchronously whenever final G-code was generated
    if (!isPreviewTier && compJson?.gcode) {
      const effectivePickupMode = this._getEffectivePickupMode(source);
      this._runCertification(seq, {
        source,
        controller: controller || null,
        tool_offsets: toolOffsets,
        optimize_tool_changes: this._optimizeToolChanges,
        resolution,
        pickup_mode: effectivePickupMode,
        has_probe: effectivePickupMode === 'probe',
        ...this._buildPostModeFields(),
        ...(mill3Post ? { mill3_post: mill3Post } : {}),
      });
    }
  }

  _buildExactSessionRequest({
    source,
    controller = null,
    toolOffsets = null,
    toolSetup = null,
    mill3Post = null,
    compJson = null,
  } = {}) {
    const effectiveToolSetup = toolSetup || this._buildToolSetupOptions(source);
    const effectivePickupMode = this._getEffectivePickupMode(source);
    const proveModeRaw =
      this._proveMode ??
      mill3Post?.prove_mode ??
      compJson?.setup_card?.prove_mode ??
      compJson?.lathe_post?.prove_mode ??
      compJson?.mill5_post?.prove_mode ??
      compJson?.millturn_post?.prove_mode;
    const safeRestartRaw =
      this._safeRestartBlocks ??
      mill3Post?.safe_restart_blocks ??
      compJson?.setup_card?.safe_restart_blocks ??
      compJson?.setup_card?.safe_restart ??
      compJson?.lathe_post?.safe_restart ??
      compJson?.mill5_post?.safe_restart ??
      compJson?.millturn_post?.safe_restart;
    const proveMode = Boolean(proveModeRaw);
    const safeRestartBlocks =
      safeRestartRaw !== undefined && safeRestartRaw !== null
        ? Boolean(safeRestartRaw)
        : proveMode;
    return {
      source,
      controller: controller || null,
      tool_offsets: toolOffsets,
      tool_setup: effectiveToolSetup,
      optimize_tool_changes: this._optimizeToolChanges,
      pickup_mode: effectivePickupMode,
      has_probe: effectivePickupMode === 'probe',
      prove_mode: proveMode,
      safe_restart_blocks: safeRestartBlocks,
      ...(mill3Post ? { mill3_post: mill3Post } : {}),
    };
  }

  _teardownExactSession() {
    this._exactSessionSeq += 1;
    const prevId = this._exactSessionId;
    this._exactSessionId = 0;
    this._exactSessionCompileSeq = 0;
    this._exactSessionStartedSeq = 0;
    this._exactSessionFailed = false;
    if (this.visualizer && typeof this.visualizer.clearExactSession === 'function') {
      this.visualizer.clearExactSession({ free: true });
    } else if (prevId > 0 && typeof ClearNCWasm.freeExactSession === 'function') {
      try {
        ClearNCWasm.freeExactSession(prevId);
      } catch (_e) { /* ignore */ }
    }
    this.visualizer?.setExactSessionLoading?.(false);
  }

  async _startExactSession(compileSeq, reqBase, mode = 'plan') {
    if (typeof ClearNCWasm.createExactSession !== 'function') {
      console.warn('[ClearNC Exact3D] createExactSession is unavailable on WASM client; falling back to preview renderer.');
      this.visualizer?.setExactSessionLoading?.(false);
      return;
    }
    const sessionSeq = ++this._exactSessionSeq;
    const effectiveMode = mode === 'gcode' ? 'gcode' : 'plan';
    this._exactSessionStartedSeq = compileSeq;
    this._exactSessionStartedMode = effectiveMode;
    this._exactSessionFailed = false;
    this.visualizer?.setExactSessionLoading?.(true);
    try {
      const res = await ClearNCWasm.createExactSession({
        ...(reqBase || {}),
        mode: effectiveMode,
      });
      if (res?.unsupported) {
        if (sessionSeq === this._exactSessionSeq && compileSeq === this._compileSeq) {
          this._exactSessionFailed = true;
          this.visualizer?.setExactSessionLoading?.(false);
        }
        console.warn(
          '[ClearNC Exact3D] Loaded clearnc.wasm does not export exact 3D session APIs (unsupported); verify web/clearnc.wasm is up to date.'
        );
        return;
      }
      const sessionId = Number(res?.sessionId ?? res?.session_id ?? 0) || 0;
      if (sessionId <= 0) {
        if (sessionSeq === this._exactSessionSeq && compileSeq === this._compileSeq) {
          this._exactSessionFailed = true;
          this.visualizer?.setExactSessionLoading?.(false);
        }
        console.warn('[ClearNC Exact3D] createExactSession returned sessionId=0; falling back to preview renderer.');
        return;
      }
      if (sessionSeq !== this._exactSessionSeq || compileSeq !== this._compileSeq) {
        try {
          ClearNCWasm.freeExactSession?.(sessionId);
        } catch (_e) { /* ignore */ }
        return;
      }
      this._exactSessionId = sessionId;
      this._exactSessionMode = effectiveMode;
      this._exactSessionCompileSeq = compileSeq;
      this.visualizer?.setExactSession?.(ClearNCWasm, sessionId);
    } catch (err) {
      if (sessionSeq === this._exactSessionSeq && compileSeq === this._compileSeq) {
        this._exactSessionFailed = true;
        this.visualizer?.setExactSessionLoading?.(false);
      }
      console.warn('[ClearNC Exact3D] Failed to create exact 3D session:', err?.message || err);
    }
  }

  _onVisualizerSimSourceChange(nextSource) {
    const desiredMode = nextSource === 'gcode' ? 'gcode' : 'plan';
    if (!this._lastExactSessionReq) return;
    if (
      this._exactSessionId > 0 &&
      this._exactSessionMode === desiredMode &&
      this._exactSessionCompileSeq === this._compileSeq
    ) {
      return;
    }
    const reqSeq = this._lastExactSessionReq.seq;
    const reqPayload = this._lastExactSessionReq.req;
    this._teardownExactSession();
    this._startExactSession(reqSeq, reqPayload, desiredMode);
  }

  async _runResolutionUpgrade(seq, { source, controller, toolOffsets, mill3Post, toolSetup, targetResolution }) {
    this._upgradeTimer = null;
    if (seq !== this._compileSeq || this._resolution !== targetResolution) return;
    try {
      const res = await this._executeCompileRequest(
        seq,
        source,
        controller,
        toolOffsets,
        mill3Post,
        targetResolution,
        toolSetup
      );
      if (res.superseded || seq !== this._compileSeq || this._resolution !== targetResolution) return;
      this._applyCompileResult(seq, source, res.valJson, res.compJson, res.sim, res.opt, {
        isPreviewTier: false,
        preservePosition: true,
        controller,
        toolOffsets,
        toolSetup,
        mill3Post,
        resolution: targetResolution,
      });
    } catch (_upgradeErr) {
      // Keep the already-valid Tier 1 standard preview if background upgrade fails or is interrupted
    }
  }

  async compileNow({ interactive = false } = {}) {
    if (this._debounceTimer) {
      clearTimeout(this._debounceTimer);
      this._debounceTimer = null;
    }
    if (this._upgradeTimer) {
      clearTimeout(this._upgradeTimer);
      this._upgradeTimer = null;
    }
    const seq = ++this._reqSeq;
    this._compileSeq = seq;
    const source = this.source;
    // Immediately tear down stale exact session/mesh on every new compile so a previous
    // example's exact geometry can never render against the new program's toolpaths.
    this._teardownExactSession();
    if (source.trim()) {
      this.visualizer?.setExactSessionLoading?.(true);
    }
    const controller = this._getEffectiveController();
    const targetResolution = this._resolution;
    const useTwoTier = Boolean(
      interactive &&
      (targetResolution === 'high' || targetResolution === 'ultra') &&
      source.trim()
    );
    const firstResolution = useTwoTier ? 'standard' : targetResolution;

    this._setCompileState('compiling');

    try {
      const toolOffsets = this._getActiveToolOffsets(source);
      const toolSetup = this._buildToolSetupOptions(source);
      this._syncStageExportSelector(source);
      const mill3Post = this._buildMill3PostOptions();

      const res = await this._executeCompileRequest(
        seq,
        source,
        controller,
        toolOffsets,
        mill3Post,
        firstResolution,
        toolSetup
      );
      if (res.superseded || seq !== this._compileSeq) return;

      const shouldUpgrade = Boolean(useTwoTier && (res.sim || res.compJson?.gcode));
      this._applyCompileResult(seq, source, res.valJson, res.compJson, res.sim, res.opt, {
        isPreviewTier: shouldUpgrade,
        preservePosition: false,
        controller,
        toolOffsets,
        toolSetup,
        mill3Post,
        resolution: firstResolution,
      });

      if (shouldUpgrade && seq === this._compileSeq) {
        this._upgradeTimer = setTimeout(() => {
          this._runResolutionUpgrade(seq, {
            source,
            controller,
            toolOffsets,
            mill3Post,
            toolSetup,
            targetResolution,
          });
        }, 0);
      }
    } catch (err) {
      if (seq !== this._compileSeq) return;
      this._setCompileState('idle');
      this._teardownExactSession();
      // Safety: immediately clear all stale compiled NC, verification state, and 3D simulation so
      // an operator can never view a stale green "Verified" badge or download stale NC after a failure.
      this.lastValidate = null;
      this.lastCompile = null;
      this.lastSimulation = null;
      this.lastOptimization = null;
      this.lastCertification = null;
      this._certifying = false;
      this._updateCertificationBadge();
      this._selectedGcodeSetup = null;
      this.selectedTrace = null;
      this._activeSimGcodeLine = null;
      this._lastActiveGcodeRowEl = null;
      this._renderedGcodeProgramKey = null;
      this._pendingVisualizerJump = null;
      this._lastGouges = [];
      this.editor?.setHighlightRange(null);

      const isWasmFailure = this._backend === 'wasm';
      const errMsg = err && err.message ? String(err.message) : 'Unexpected compiler error';
      this._lastCompileError = isWasmFailure ? errMsg : null;
      this._lastCompiledSource = source;

      if (isWasmFailure) {
        this.online = true;
        const errDiags = [
          {
            severity: 'error',
            code: 'CNC-INTERNAL',
            message: `Compiler runtime error: ${errMsg}. Previous G-code output was cleared for safety.`,
            line: 1,
          },
        ];
        this._lastDiagnostics = errDiags;
        this._setStatus('Compiler Error', 'is-error');
        this.editor?.setDiagnostics(errDiags);
        this.editor?.setAutoDefaultsAudit(null);
        this._updateProgramHeader();
        this._renderOptimizationBanner(null);
        this._updateAllTabBadges(null, 0, errDiags, null);
        this._markAllPanelsDirty();
        if (this._isRightPaneVisible()) {
          this._flushActivePanel();
        } else if (this.visualizer?.playing) {
          this.visualizer.pause();
        }
      } else {
        this.online = false;
        this._lastDiagnostics = [];
        this._setStatus('Offline Mode', '');
        this.editor?.setDiagnostics([]);
        this.editor?.setAutoDefaultsAudit(null);
        this._updateProgramHeader();
        this._renderOptimizationBanner(null);
        this._updateAllTabBadges(null, 0, [], null);
        this._markAllPanelsDirty();
        if (this._isRightPaneVisible()) {
          this._flushActivePanel();
        } else if (this.visualizer?.playing) {
          this.visualizer.pause();
        }
      }
    }
  }

  /* ===== DOM & SHELL ===== */

  _renderShell() {
    this.shadowRoot.innerHTML = `
      <style>${STUDIO_CSS}</style>
      <div class="studio-root" data-theme="dark" data-mode="edit" data-layout="both" data-compile-state="idle" data-ui="desktop" data-mobile-tab="3d">
        <header class="toolbar">
          <div class="toolbar-group toolbar-group-left">
            <button type="button" class="btn btn-files is-active" data-action="toggle-sidebar" aria-pressed="true" title="Toggle Local Workspace &amp; Files Sidebar">
              &#9776; Files <span class="btn-files-badge" data-el="files-count-badge">0</span>
            </button>
            <div class="brand">
              <span>ClearNC</span>
              <span class="brand-sub">Studio</span>
              <a class="version-pill" href="./changelog.html" title="ClearNC v0.31.3 Release Notes">v0.31.3</a>
              <a class="cloud-brand-credit" data-el="cloud-brand-credit" style="display:none;" target="_blank" rel="noopener noreferrer"></a>
            </div>
            <span class="flavor-badge" data-flavor="mill_3axis">3-AXIS MILL</span>
            <div class="machine-picker" data-el="machine-picker">
              <select class="machine-picker-native" data-el="controller" aria-label="Target CNC Controller" tabindex="-1"></select>
              <button type="button" class="machine-picker-btn" data-el="machine-picker-btn" aria-haspopup="listbox" aria-expanded="false" title="Select target CNC machine &amp; controller">
                <span class="machine-picker-label" data-el="machine-picker-label">Mitsubishi M80</span>
                <span class="machine-cert-icon" data-el="machine-picker-cert" data-tier="controller_verified" role="img" aria-label="Controller-Verified" title="Controller-Verified: post-processor G-code syntax, canned cycles, and macro dialects verified for Mitsubishi M80"><svg width="13" height="13" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M3.2 8.4l3.1 3.1 6.5-6.8"/></svg></span>
                <span class="machine-picker-caret">&#9662;</span>
              </button>
              <div class="machine-popover" data-el="machine-popover" role="dialog" aria-label="Select CNC Machine">
                <div class="machine-popover-head">
                  <div class="machine-popover-title">
                    <span data-el="machine-popover-heading">Target CNC Machine</span>
                    <span class="machine-popover-count" data-el="machine-popover-count"></span>
                  </div>
                  <div class="machine-flavor-strip" data-el="machine-flavor-strip" role="tablist" aria-label="Machine Flavors"></div>
                  <input type="search" class="machine-search" data-el="machine-search" placeholder="Search OEM, model, controller, G-code, taper..." autocomplete="off" />
                  <div class="machine-dialect-pills" data-el="machine-dialect-pills" role="group" aria-label="Filter by Controller Dialect"></div>
                </div>
                <div class="machine-preview-notice" data-el="machine-preview-notice" style="display:none;"></div>
                <div class="machine-popover-list" data-el="machine-popover-list" role="listbox"></div>
                <div class="machine-popover-foot">
                  <div class="machine-popover-hints">
                    <span><kbd class="kbd">&uarr;</kbd><kbd class="kbd">&darr;</kbd> navigate</span>
                    <span><kbd class="kbd">Enter</kbd> select</span>
                    <span><kbd class="kbd">Esc</kbd> close</span>
                  </div>
                  <div class="machine-popover-custom-actions">
                    <button type="button" class="machine-custom-btn" data-action="import-custom-machine" title="Import custom shop MachineProfile (.json)">+ Import Machine (.json)</button>
                    <button type="button" class="machine-custom-clear" data-action="clear-custom-machines" data-el="clear-custom-machines-btn" style="display:none;" title="Remove all imported custom machines">Clear</button>
                  </div>
                </div>
              </div>
            </div>

            <button type="button" class="btn btn-ide" data-action="open-tools-setup" title="Manage Tool Crib (T/H/D offsets), Material/Stock/Workholding &amp; STEP Provider">Tools &amp; Setup</button>
            <button type="button" class="btn btn-ide" data-action="open-verify-nc" title="Verify external .nc/.tap/.mpf G-code against stock and tool offsets">Verify NC</button>
          </div>

          <div class="toolbar-group toolbar-group-right">
            <div class="segmented segmented-layout" role="group" aria-label="Workspace Layout" title="Switch between Code, Split, or Visual layout">
              <button type="button" data-layout-btn="code" aria-pressed="false" title="Code only" aria-label="Code only">
                <svg width="15" height="15" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><rect x="2" y="2.5" width="12" height="11" rx="1.6"/><path d="M5 6h6M5 8.5h4.5M5 11h5.5"/></svg>
              </button>
              <button type="button" data-layout-btn="both" class="active" aria-pressed="true" title="Split Code &amp; Visual" aria-label="Split Code &amp; Visual">
                <svg width="15" height="15" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><rect x="2" y="2.5" width="12" height="11" rx="1.6"/><line x1="8" y1="2.5" x2="8" y2="13.5"/></svg>
              </button>
              <button type="button" data-layout-btn="visual" aria-pressed="false" title="Visual full width" aria-label="Visual full width">
                <svg width="15" height="15" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><rect x="2" y="2.5" width="12" height="11" rx="1.6"/><path d="M8 5.2l3 1.7v3.4L8 12l-3-1.7V6.9l3-1.7z"/></svg>
              </button>
            </div>

            <button type="button" class="unified-status-pill" data-el="unified-status-pill" data-status-kind="idle" data-cert-state="idle" data-click-action="cert-modal" title="Compile: Ready · Safety: Compile a valid program to run formal safety certification (Click for Safety Certification details)" aria-label="Ready — Click for Safety Certification details">
              <span class="unified-status-icon" data-el="unified-status-icon" aria-hidden="true">&#9670;</span>
              <span class="unified-status-spinner" aria-hidden="true"></span>
              <span class="unified-status-text" data-el="unified-status-text">Ready</span>
            </button>
          </div>

          <div class="toolbar-group toolbar-account-group">
            <button type="button" class="btn btn-icon toolbar-theme-btn" data-action="theme" title="Switch to light theme" aria-label="Switch to light theme"><svg class="icon-sun" width="15" height="15" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M7.5 1H8.5V3.5H7.5z"/><path d="M10.8 3.4H13.3V4.4H10.8z" transform="rotate(-45 12.041 3.923)"/><path d="M12.5 7.5H15V8.5H12.5z"/><path d="M11.6 10.8H12.6V13.3H11.6z" transform="rotate(-45 12.075 12.04)"/><path d="M7.5 12.5H8.5V15H7.5z"/><path d="M2.7 11.6H5.2V12.6H2.7z" transform="rotate(-45 3.96 12.078)"/><path d="M1 7.5H3.5V8.5H1z"/><path d="M3.4 2.7H4.4V5.2H3.4z" transform="rotate(-45 3.925 3.961)"/><path d="M8,6c1.1,0,2,0.9,2,2s-0.9,2-2,2S6,9.1,6,8S6.9,6,8,6 M8,5C6.3,5,5,6.3,5,8s1.3,3,3,3s3-1.3,3-3S9.7,5,8,5z"/></svg><svg class="icon-moon" width="15" height="15" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M7.2,2.3c-1,4.4,1.7,8.7,6.1,9.8c0.1,0,0.1,0,0.2,0c-1.1,1.2-2.7,1.8-4.3,1.8c-0.1,0-0.2,0-0.2,0C5.6,13.8,3,11,3.2,7.7 C3.2,5.3,4.8,3.1,7.2,2.3 M8,1L8,1C4.1,1.6,1.5,5.3,2.1,9.1c0.6,3.3,3.4,5.8,6.8,5.9c0.1,0,0.2,0,0.3,0c2.3,0,4.4-1.1,5.8-3 c0.2-0.2,0.1-0.6-0.1-0.7c-0.1-0.1-0.2-0.1-0.3-0.1c-3.9-0.3-6.7-3.8-6.4-7.6C8.3,3,8.4,2.4,8.6,1.8c0.1-0.3,0-0.6-0.3-0.7 C8.1,1,8.1,1,8,1z"/></svg></button>
            <a class="btn btn-icon btn-help" href="./index.html" target="_blank" rel="noopener noreferrer" data-action="open-docs-help" title="Docs &amp; Tutorial (opens in new tab)" aria-label="Docs &amp; Tutorial">
              <svg width="15" height="15" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="8" cy="8" r="6.5"/><path d="M6.2 6.2a1.9 1.9 0 0 1 3.6.7c0 1.2-1.8 1.5-1.8 2.6"/><circle cx="8" cy="11.7" r="0.65" fill="currentColor" stroke="none"/></svg>
            </a>
            <button type="button" class="btn-cloud-signin" data-el="cloud-signin-btn" data-action="open-cloud-auth" style="display:none;" title="Sign in or create an account for Cloud Sync &amp; Team folders">Sign In</button>
            <button type="button" class="team-account-btn" data-el="team-user-chip" data-action="toggle-account-menu" aria-haspopup="menu" aria-expanded="false" aria-label="Account and company menu" style="display:none;">
              <span class="team-avatar" data-el="team-avatar">TM</span>
              <span class="team-sync-dot" data-el="team-sync-dot" data-state="disconnected" aria-hidden="true"></span>
            </button>
          </div>
        </header>

        <header class="m-topbar" data-el="m-topbar" aria-label="Mobile Studio Top Bar">
          <button type="button" class="m-hamburger-btn" data-m-action="open-drawer" aria-label="Open Studio menu" title="Menu">
            <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" aria-hidden="true">
              <line x1="4" y1="7" x2="20" y2="7"/>
              <line x1="4" y1="12" x2="20" y2="12"/>
              <line x1="4" y1="17" x2="20" y2="17"/>
            </svg>
          </button>
          <div class="m-topbar-center">
            <button type="button" class="m-topbar-file" data-m-action="open-files" title="Browse files &amp; examples">
              <span class="ws-flavor-dot m-flavor-dot" data-m-el="flavor-dot" data-flavor="mill_3axis"></span>
              <span class="m-file-name" data-m-el="filename">program.cnc</span>
              <span class="m-dirty-dot" data-m-el="dirty-dot" aria-hidden="true"></span>
            </button>
            <button type="button" class="m-topbar-status" data-m-el="safety-pill" data-m-action="open-diagnostics" title="Diagnostics &amp; Formal Safety Certification">
              <span class="m-safety-dot" aria-hidden="true"></span>
              <span class="m-safety-text" data-m-el="safety-text">Ready</span>
            </button>
          </div>
          <div class="m-mode-switcher" data-el="m-mode-switcher" role="tablist" aria-label="Workspace View">
            <button type="button" class="m-mode-btn active" role="tab" data-m-mode="3d" aria-selected="true">3D</button>
            <button type="button" class="m-mode-btn" role="tab" data-m-mode="code" aria-selected="false">Code</button>
            <button type="button" class="m-mode-btn" role="tab" data-m-mode="gcode" aria-selected="false">NC</button>
          </div>
        </header>

        <div class="workspace">
          <aside class="ws-sidebar" data-el="ws-sidebar" aria-label="Local Workspace Files">
            <div class="m-files-controls" data-el="m-files-controls">
              <div class="m-files-search-row">
                <input type="search" class="m-files-search" data-m-el="files-search" placeholder="Search programs &amp; examples..." autocomplete="off" aria-label="Search programs and examples" />
                <button type="button" class="m-files-new-btn" data-m-action="files-new" title="Create new program">+ New</button>
              </div>
              <div class="m-files-chips" data-m-el="files-chips" role="group" aria-label="Filter by machine type">
                <button type="button" class="m-filter-chip active" data-m-files-filter="all">All</button>
                <button type="button" class="m-filter-chip" data-m-files-filter="mill_3axis">3-Axis</button>
                <button type="button" class="m-filter-chip" data-m-files-filter="lathe">Lathe</button>
                <button type="button" class="m-filter-chip" data-m-files-filter="mill_5axis">5-Axis</button>
                <button type="button" class="m-filter-chip" data-m-files-filter="edm">EDM</button>
              </div>
              <div class="m-files-import-row">
                <button type="button" class="m-files-import-btn" data-action="ws-import-cnc">Import .cnc</button>
                <button type="button" class="m-files-import-btn" data-action="ws-import-step">&#9651; Import STEP</button>
              </div>
            </div>
            <div class="ws-cloud-guest-banner" data-el="ws-cloud-guest-banner">
              <div class="ws-cloud-guest-head">
                <span class="ws-cloud-guest-icon" aria-hidden="true">&#9729;</span>
                <span class="ws-cloud-guest-title" data-el="ws-cloud-guest-title">ClearNC Cloud</span>
              </div>
              <div class="ws-cloud-guest-desc" data-el="ws-cloud-guest-desc">
                Sign in to save files to Cloud &amp; share with your team.
              </div>
              <button type="button" class="btn btn-primary ws-cloud-guest-btn" data-action="open-cloud-auth">
                Sign In / Create Account
              </button>
            </div>

            <div class="ws-team-panel" data-el="ws-team-panel" aria-label="Team Workspace Folders">
              <div class="ws-team-top">
                <div class="ws-team-search-wrap">
                  <input type="search" class="ws-team-search" data-el="ws-team-search" placeholder="Filter personal &amp; shared files..." autocomplete="off" aria-label="Filter team workspace files" />
                  <button type="button" class="ws-team-search-clear" data-action="ws-team-search-clear" title="Clear filter" aria-label="Clear filter">&times;</button>
                </div>
                <div class="ws-team-import-row">
                  <button type="button" class="ws-mini-btn" data-action="ws-import-cnc" title="Import .cnc file(s) into My Personal">Import .cnc</button>
                  <button type="button" class="ws-mini-btn" data-action="ws-import-step" title="Import .step / .stp 3D CAD file into My Personal">&#9651; STEP</button>
                  <button type="button" class="ws-mini-btn" data-action="ws-team-trash-open" title="View recently deleted programs and restore">&#128465; Trash</button>
                </div>
              </div>

              <div class="ws-team-sections" data-el="ws-team-sections">
                <div class="ws-team-section" data-team-section="personal" data-team-drop-scope="personal">
                  <div class="ws-section-head">
                    <button type="button" class="ws-team-sec-toggle" data-action="ws-team-toggle" data-team-toggle="personal" aria-expanded="true">
                      <span class="ws-chevron" aria-hidden="true">&#9662;</span>
                      <span class="ws-team-sec-icon" aria-hidden="true"><svg width="12" height="12" viewBox="0 0 16 16" fill="currentColor"><path d="M11 7V5a3 3 0 0 0-6 0v2H4a1 1 0 0 0-1 1v6a1 1 0 0 0 1 1h8a1 1 0 0 0 1-1V8a1 1 0 0 0-1-1h-1zm-4.5-2a1.5 1.5 0 0 1 3 0v2h-3V5z"/></svg></span>
                      <span>My Personal</span>
                      <span class="ws-count" data-el="ws-team-personal-count">0</span>
                    </button>
                    <div class="ws-head-actions">
                      <button type="button" class="ws-icon-btn" data-action="ws-team-new-folder" data-scope="personal" title="Create new folder in My Personal">+ Folder</button>
                      <div class="ws-new-wrap" data-el="ws-team-new-personal" data-team-new-scope="personal">
                        <button type="button" class="ws-icon-btn is-accent" data-action="ws-team-new-toggle" data-scope="personal" aria-haspopup="menu" aria-expanded="false" title="Create new .cnc program in My Personal">+ New</button>
                        <div class="ws-new-menu" role="menu">
                          <div class="ws-team-new-folder-wrap">
                            <label class="ws-team-new-folder-label">Folder (optional)</label>
                            <input type="text" class="ws-team-new-folder-input" data-team-new-folder="personal" placeholder="e.g. Prototypes/Rev1" autocomplete="off" />
                          </div>
                          <button type="button" role="menuitem" data-team-new-flavor="mill_3axis" data-scope="personal"><span class="ws-flavor-dot" data-flavor="mill_3axis"></span>3-Axis Mill (.cnc)</button>
                          <button type="button" role="menuitem" data-team-new-flavor="mill_5axis" data-scope="personal"><span class="ws-flavor-dot" data-flavor="mill_5axis"></span>5-Axis Mill (.cnc)</button>
                          <button type="button" role="menuitem" data-team-new-flavor="lathe" data-scope="personal"><span class="ws-flavor-dot" data-flavor="lathe"></span>CNC Lathe (.cnc)</button>
                          <button type="button" role="menuitem" data-team-new-flavor="mill_turn" data-scope="personal"><span class="ws-flavor-dot" data-flavor="mill_turn"></span>Mill-Turn (.cnc)</button>
                        </div>
                      </div>
                    </div>
                  </div>
                  <div class="ws-team-drop-hint" data-el="ws-team-drop-hint-personal">Drop to move to My Personal (root)</div>
                  <div class="ws-team-list" data-el="ws-team-personal-list"></div>
                </div>

                <div class="ws-team-section" data-team-section="shared" data-team-drop-scope="shared">
                  <div class="ws-team-switcher-wrap" data-el="ws-team-switcher-wrap"></div>
                  <div class="ws-section-head">
                    <button type="button" class="ws-team-sec-toggle" data-action="ws-team-toggle" data-team-toggle="shared" aria-expanded="true">
                      <span class="ws-chevron" aria-hidden="true">&#9662;</span>
                      <span class="ws-team-sec-icon" aria-hidden="true"><svg width="12" height="12" viewBox="0 0 16 16" fill="currentColor"><path d="M8 1a7 7 0 1 0 0 14A7 7 0 0 0 8 1zm4.9 6h-2.1a10.6 10.6 0 0 0-.9-3.5A5.5 5.5 0 0 1 12.9 7zM8 2.6c.7.9 1.3 2.4 1.5 4.4h-3c.2-2 .8-3.5 1.5-4.4zM6.1 3.5A10.6 10.6 0 0 0 5.2 7H3.1a5.5 5.5 0 0 1 3-3.5zM3.1 9h2.1c.2 1.3.5 2.5.9 3.5A5.5 5.5 0 0 1 3.1 9zm4.9 4.4c-.7-.9-1.3-2.4-1.5-4.4h3c-.2 2-.8 3.5-1.5 4.4zm1.9-.9c.4-1 .7-2.2.9-3.5h2.1a5.5 5.5 0 0 1-3 3.5z"/></svg></span>
                      <span data-el="ws-team-shared-title">Shared Team</span>
                      <span class="ws-count" data-el="ws-team-shared-count">0</span>
                    </button>
                    <div class="ws-head-actions">
                      <button type="button" class="ws-icon-btn" data-action="ws-team-new-folder" data-scope="shared" data-el="ws-team-new-folder-shared" title="Create new folder in Shared Team">+ Folder</button>
                      <div class="ws-new-wrap" data-el="ws-team-new-shared" data-team-new-scope="shared">
                        <button type="button" class="ws-icon-btn is-accent" data-action="ws-team-new-toggle" data-scope="shared" aria-haspopup="menu" aria-expanded="false" title="Create new .cnc program in Shared Team">+ New</button>
                        <div class="ws-new-menu" role="menu">
                          <div class="ws-team-new-folder-wrap">
                            <label class="ws-team-new-folder-label">Folder (optional)</label>
                            <input type="text" class="ws-team-new-folder-input" data-team-new-folder="shared" placeholder="e.g. Production/Brackets" autocomplete="off" />
                          </div>
                          <button type="button" role="menuitem" data-team-new-flavor="mill_3axis" data-scope="shared"><span class="ws-flavor-dot" data-flavor="mill_3axis"></span>3-Axis Mill (.cnc)</button>
                          <button type="button" role="menuitem" data-team-new-flavor="mill_5axis" data-scope="shared"><span class="ws-flavor-dot" data-flavor="mill_5axis"></span>5-Axis Mill (.cnc)</button>
                          <button type="button" role="menuitem" data-team-new-flavor="lathe" data-scope="shared"><span class="ws-flavor-dot" data-flavor="lathe"></span>CNC Lathe (.cnc)</button>
                          <button type="button" role="menuitem" data-team-new-flavor="mill_turn" data-scope="shared"><span class="ws-flavor-dot" data-flavor="mill_turn"></span>Mill-Turn (.cnc)</button>
                        </div>
                      </div>
                    </div>
                  </div>
                  <div class="ws-team-drop-hint" data-el="ws-team-drop-hint-shared">Drop to move to Shared Team (root)</div>
                  <div class="ws-team-list" data-el="ws-team-shared-list"></div>
                </div>
              </div>
            </div>

            <div class="ws-section ws-my-programs" data-el="ws-my-programs-section">
              <div class="ws-section-head">
                <span class="ws-section-title">
                  <span class="ws-my-static-label">My Programs</span>
                  <button type="button" class="m-ws-sec-toggle" data-m-action="toggle-my-progs" aria-expanded="true">
                    <span class="ws-chevron" aria-hidden="true">&#9662;</span>
                    <span>My Programs</span>
                  </button>
                  <span class="ws-count" data-el="ws-my-count">0</span>
                </span>
                <div class="ws-head-actions">
                  <div class="ws-new-wrap" data-el="ws-new-wrap">
                    <button type="button" class="ws-icon-btn is-accent" data-action="ws-new-toggle" aria-haspopup="menu" aria-expanded="false" title="Create new .cnc program in My Programs">+ New</button>
                    <div class="ws-new-menu" data-el="ws-new-menu" role="menu">
                      <button type="button" role="menuitem" data-new-flavor="mill_3axis"><span class="ws-flavor-dot" data-flavor="mill_3axis"></span>3-Axis Mill (.cnc)</button>
                      <button type="button" role="menuitem" data-new-flavor="mill_5axis"><span class="ws-flavor-dot" data-flavor="mill_5axis"></span>5-Axis Mill (.cnc)</button>
                      <button type="button" role="menuitem" data-new-flavor="lathe"><span class="ws-flavor-dot" data-flavor="lathe"></span>CNC Lathe (.cnc)</button>
                      <button type="button" role="menuitem" data-new-flavor="mill_turn"><span class="ws-flavor-dot" data-flavor="mill_turn"></span>Mill-Turn (.cnc)</button>
                    </div>
                  </div>
                  <button type="button" class="ws-icon-btn" data-action="ws-import-cnc" title="Import .cnc or .step/.stp file(s) from disk">Import</button>
                </div>
              </div>

              <button type="button" class="ws-step-btn" data-action="ws-import-step" data-el="ws-step-btn" title="Drop or select a .step / .stp 3D CAD file to generate a ClearNC program via an external WASM provider">
                <span>&#9651; Import STEP</span>
                <span class="ws-step-pill" data-el="ws-step-pill">Configure</span>
              </button>

              <div class="ws-folder-bar" data-el="ws-folder-bar" style="display:none;"></div>
              <div class="ws-file-list" data-el="ws-my-list"></div>

              <div class="ws-tools-row">
                <button type="button" class="ws-mini-btn" data-action="ws-backup" title="Export all My Programs as a portable JSON backup">Backup</button>
                <button type="button" class="ws-mini-btn" data-action="ws-restore" title="Restore or merge a workspace JSON backup">Restore</button>
                <button type="button" class="ws-mini-btn" data-action="ws-open-folder" data-el="ws-open-folder-btn" style="display:none;" title="Link a local folder on disk (Chrome/Edge File System Access API)">Open Folder</button>
              </div>
            </div>

            <div class="ws-section ws-examples" data-el="ws-examples-section">
              <div class="ws-section-head">
                <span class="ws-section-title">
                  <span class="ws-ex-static-label">Built-in Examples</span>
                  <button type="button" class="ws-ex-toggle-btn" data-action="ws-ex-toggle" aria-expanded="false">
                    <span class="ws-chevron" aria-hidden="true">&#9662;</span>
                    <span>Built-in Examples</span>
                  </button>
                  <span class="ws-count" data-el="ws-ex-count">0</span>
                </span>
              </div>
              <div class="ws-file-list" data-el="ws-ex-list"></div>
            </div>

            <div class="ws-footer">
              <div class="ws-privacy-pill" data-el="ws-privacy-pill" title="Your .cnc programs stay strictly in your browser (IndexedDB / localStorage) and are never uploaded automatically.">
                &#128274; Local-Only &middot; Saved in browser (never uploaded)
              </div>
              <button type="button" class="ws-report-btn" data-action="open-review" title="Generate an opt-in diagnostic review report">
                Report Issue / Submit Program
              </button>
            </div>
          </aside>

          <div class="ws-sidebar-resizer" data-el="ws-sidebar-resizer" role="separator" aria-orientation="vertical" aria-label="Resize Files sidebar" aria-valuemin="200" aria-valuemax="520" tabindex="0" title="Drag to resize Files panel (double-click to reset)"></div>

          <div class="workspace-panes" data-el="workspace-panes">
            <section class="pane-left">
              <div class="editor-tabs-bar" data-el="editor-tabs-bar" role="tablist" aria-label="Open ClearNC Programs"></div>
              <div class="team-conflict-banner" data-el="team-conflict-banner" role="alert"></div>
              <div class="example-edit-bar" data-el="example-edit-bar" style="display:none;">
                <span data-el="example-edit-text">Editing built-in example &mdash; Save a copy to My Programs so your edits are kept locally.</span>
                <div class="example-edit-actions" data-el="example-edit-actions" style="display:inline-flex;gap:6px;flex-wrap:wrap;">
                  <button type="button" class="btn btn-primary" style="height:22px;font-size:11px;padding:0 8px;" data-action="fork-current-example">Save Copy to My Programs</button>
                </div>
                <button type="button" class="m-example-bar-dismiss" data-m-action="dismiss-example-bar" aria-label="Dismiss notice" title="Dismiss">&times;</button>
              </div>
              <div class="step-summary-banner" data-el="step-summary-banner" role="status"></div>
              <div class="viewer-banner" data-el="viewer-banner">
                <div>
                  <div class="viewer-title" data-el="viewer-title">Program</div>
                </div>
                <div class="viewer-meta" data-el="viewer-meta"></div>
              </div>
              <div class="editor-mount" style="flex:1;display:flex;min-height:0;"></div>
              <div class="m-code-more-menu" data-el="m-code-more-menu" role="menu" aria-label="Code Actions">
                <button type="button" class="m-code-more-item" role="menuitem" data-m-action="code-format"><span>Format Code</span><span class="m-code-more-hint">Auto</span></button>
                <button type="button" class="m-code-more-item" role="menuitem" data-m-action="code-wrap"><span>Wrap Lines</span><span class="m-code-more-hint" data-m-el="code-wrap-state">OFF</span></button>
                <button type="button" class="m-code-more-item" role="menuitem" data-m-action="code-goto"><span>Go to Line</span><span class="m-code-more-hint">:Ln</span></button>
                <button type="button" class="m-code-more-item" role="menuitem" data-m-action="code-save-dup"><span>Save / Duplicate</span></button>
                <button type="button" class="m-code-more-item" role="menuitem" data-m-action="code-copy-all"><span>Copy All</span></button>
                <button type="button" class="m-code-more-item" role="menuitem" data-m-action="code-history" data-m-el="code-history-btn" style="display:none;"><span>Version History</span></button>
                <button type="button" class="m-code-more-item" role="menuitem" data-m-action="download-cnc"><span>Download .cnc</span></button>
              </div>
              <div class="m-code-fab-pill" data-el="m-code-fab-pill" role="toolbar" aria-label="Mobile Code Quick Actions">
                <button type="button" class="m-cfp-btn is-primary" data-m-action="code-enter-edit" data-m-el="code-edit-btn" title="Enter Edit Mode">&#9998; Edit</button>
                <button type="button" class="m-cfp-btn" data-m-action="code-find" aria-label="Find in Code" title="Find">&#128269;</button>
                <button type="button" class="m-cfp-btn" data-m-action="code-more-toggle" aria-label="More Code Actions" aria-haspopup="menu" aria-expanded="false" title="More Actions">&ctdot;</button>
              </div>
              <div class="m-kb-accessory" data-el="m-kb-accessory" role="toolbar" aria-label="CNC Keyboard Accessory Bar">
                <button type="button" class="m-kb-btn is-done" data-m-action="code-exit-edit" title="Finish editing &amp; return to Scroll Lock">&#10003; Done</button>
                <button type="button" class="m-kb-btn" data-m-action="code-undo" aria-label="Undo" title="Undo">&#8630;</button>
                <button type="button" class="m-kb-btn" data-m-action="code-redo" aria-label="Redo" title="Redo">&#8631;</button>
                <button type="button" class="m-kb-btn" data-m-action="code-format" title="Format ClearNC code">Fmt</button>
                <button type="button" class="m-kb-btn" data-m-action="code-insert-op" title="Insert machining operation">+Op</button>
                <span class="m-kb-sep" aria-hidden="true"></span>
                ${CNC_QUICK_SYMBOLS.map((sym) => `<button type="button" class="m-kb-btn m-sym-btn" data-m-symbol="${escapeHtml(sym.insert)}" title="${escapeHtml(sym.title)}">${escapeHtml(sym.label)}</button>`).join('')}
              </div>
            </section>

            <div class="splitter" title="Drag to resize panes"></div>

            <aside class="pane-right" data-active-tab="visualize">
              <div class="pane-progress-bar" data-el="pane-progress-bar" aria-hidden="true">
                <div class="pane-progress-fill"></div>
              </div>
              <div class="m-subsheet-bar" data-el="m-subsheet-bar">
                <button type="button" class="m-subsheet-back" data-m-action="close-subsheet" aria-label="Back">&larr; Back</button>
                <span class="m-subsheet-title" data-m-el="subsheet-title">Details</span>
                <button type="button" class="m-subsheet-cert-btn" data-m-el="subsheet-cert-btn" data-m-action="open-cert-modal" style="display:none;">Cert Report</button>
              </div>
              <div class="panel-tabs">
                <div class="tab-list" role="tablist">
                  <button type="button" class="tab-btn active" role="tab" aria-selected="true" data-tab="visualize">
                    Visualize <span class="tab-badge is-clean" data-badge="visualize">OK</span>
                  </button>
                  <button type="button" class="tab-btn" role="tab" aria-selected="false" data-tab="timeline">
                    Steps Timeline <span class="tab-badge" data-badge="timeline">0</span>
                  </button>
                  <button type="button" class="tab-btn" role="tab" aria-selected="false" data-tab="health">
                    Load &amp; Health <span class="tab-badge" data-badge="health">—</span>
                  </button>
                  <button type="button" class="tab-btn" role="tab" aria-selected="false" data-tab="gcode">
                    Compiled G-Code <span class="tab-badge" data-badge="gcode">—</span>
                  </button>
                  <button type="button" class="tab-btn" role="tab" aria-selected="false" data-tab="diagnostics">
                    Diagnostics <span class="tab-badge is-clean" data-badge="diagnostics">0</span>
                  </button>
                </div>
                <div class="panel-tabs-stage-controls" data-el="stage-controls" style="display:none;">
                  <select class="btn btn-ide panel-stage-select" data-el="stage-export" style="display:none;" aria-label="Multi-stage export filter" title="Export all stages, a single stage, or resume from a stage"></select>
                  <div class="stage-recovery-wrap" data-el="stage-recovery-wrap" style="display:none;">
                    <button type="button" class="btn btn-ide panel-stage-btn" data-action="toggle-stage-recovery" aria-expanded="false" title="Per-stage recovery overrides: skip facing/ops or set pre-machined Z (already_at_z) / uneven stock top">Recovery</button>
                    <div class="stage-recovery-popover" data-el="stage-recovery-popover" hidden>
                      <div class="stage-recovery-head">
                        <span>Multi-Stage Recovery</span>
                        <button type="button" class="btn btn-xs" data-action="reset-stage-recovery" title="Clear all per-stage recovery overrides">Reset</button>
                      </div>
                      <div class="stage-recovery-list" data-el="stage-recovery-list"></div>
                    </div>
                  </div>
                </div>
              </div>

              <div class="opt-bar" data-el="opt-bar" style="display:none;">
                <span class="opt-pill" data-el="opt-pill"></span>
                <span class="opt-meta" data-el="opt-meta"></span>
              </div>

              <div class="panel-body">
                <div class="tab-pane active" data-pane="visualize" style="overflow:hidden;">
                  <div class="viz-mount" style="flex:1;display:flex;min-height:0;"></div>
                </div>

                <div class="tab-pane" data-pane="timeline">
                  <div class="kpi-strip" data-el="kpi-strip">
                    <div class="kpi-card"><div class="kpi-label">Est. Cycle</div><div class="kpi-value" data-kpi="cycle">—</div></div>
                    <div class="kpi-card"><div class="kpi-label">Setups</div><div class="kpi-value" data-kpi="setups">0</div></div>
                    <div class="kpi-card"><div class="kpi-label">Steps</div><div class="kpi-value" data-kpi="steps">0</div></div>
                    <div class="kpi-card"><div class="kpi-label">Tools</div><div class="kpi-value" data-kpi="tools">0</div></div>
                  </div>
                  <div class="timeline-list" data-el="timeline-list"></div>
                </div>

                <div class="tab-pane" data-pane="health">
                  <div class="health-mount" data-el="health-mount"></div>
                </div>

                <div class="tab-pane" data-pane="gcode">
                  <div class="m-gcode-strip" data-el="m-gcode-strip" aria-label="Mobile G-Code Controls">
                    <button type="button" class="m-gc-btn m-gc-machine" data-m-action="open-machine-picker" title="Select target CNC machine &amp; controller">
                      <span class="m-gc-machine-name" data-m-el="gcode-machine-name">Mitsubishi M80</span>
                      <span class="m-gc-caret" aria-hidden="true">&#9662;</span>
                    </button>
                    <button type="button" class="m-gc-btn m-gc-job" data-m-action="open-job-sheet" data-m-el="gcode-job-btn" title="Job, Multi-Stage &amp; Recovery">
                      <span>Job</span>
                      <span class="m-gc-job-badge" data-m-el="gcode-job-badge"></span>
                    </button>
                    <button type="button" class="m-gc-btn" data-m-action="copy-gcode">Copy</button>
                    <button type="button" class="m-gc-btn is-primary" data-m-action="download-gcode" data-m-el="gcode-download-btn">&#8595; .nc</button>
                  </div>
                  <div class="gcode-toolbar" data-el="gcode-toolbar">
                    <div class="setup-switcher" data-el="setup-switcher"></div>
                    <div style="display:flex;gap:6px;flex-wrap:wrap;align-items:center;">
                      <button type="button" class="btn gcode-post-toggle" data-action="toggle-prove-mode" aria-pressed="false" title="First-Article Prove-Out mode (all 4 flavors: mill_3axis, lathe, mill_5axis, mill_turn)">Prove-Out</button>
                      <button type="button" class="btn gcode-post-toggle" data-action="toggle-safe-restart" aria-pressed="false" title="Emit safe mid-program restart headers on every tool/op block (all 4 flavors)">Safe Restart</button>
                      <button type="button" class="btn gcode-post-toggle" data-action="toggle-tape-percent" aria-pressed="false" title="Wrap G-code with % tape framing (OFF by default on Mitsubishi M80/M80V memory .NC to prevent P36 EOR alarm; enable only for RS-232 serial transfer)">Tape %</button>
                      <button type="button" class="btn" data-action="copy-gcode">Copy</button>
                      <button type="button" class="btn" data-action="download-gcode">Download .nc</button>
                    </div>
                  </div>
                  <div class="gc-verify-banner" data-el="gc-verify-banner"></div>
                  <div class="trace-banner" data-el="trace-banner">
                    <span data-el="trace-banner-text"></span>
                    <button type="button" class="btn" style="height:22px;font-size:11px;" data-action="clear-trace">Clear</button>
                  </div>
                  <div class="gcode-viewer" data-el="gcode-viewer"></div>
                  <button type="button" class="m-gcode-cert-fab" data-m-el="gcode-cert-card" data-m-action="open-cert-modal" data-cert-state="idle" title="Inspect Formal Safety Certification">
                    <span class="m-gcode-cert-icon" data-m-el="gcode-cert-icon" aria-hidden="true">&#128737;</span>
                    <span class="m-gcode-cert-title" data-m-el="gcode-cert-title">Safety Gate</span>
                  </button>
                </div>

                <div class="tab-pane" data-pane="diagnostics">
                  <div class="diag-list" data-el="diag-list"></div>
                </div>

                <div class="bg-compile-pill" data-el="bg-compile-pill" aria-live="polite">
                  <span class="bg-compile-spinner" aria-hidden="true"></span>
                  <span class="bg-compile-label" data-el="bg-compile-label">Updating&hellip;</span>
                </div>
              </div>
            </aside>
          </div>

        </div>

        <!-- Mobile Slide-Out Sidebar Drawer + Nested Multi-Click Workspace & Team Layer -->
        <div class="m-sidebar-backdrop" data-el="m-sidebar-backdrop" aria-hidden="true"></div>
        <aside class="m-sidebar-drawer" data-el="m-sidebar-drawer" role="dialog" aria-modal="true" aria-label="ClearNC Studio Menu">
          <div class="m-drawer-track" data-el="m-drawer-track">
            <!-- Pane 1: Main Navigation -->
            <div class="m-drawer-pane m-drawer-main" data-el="m-drawer-main">
              <div class="m-drawer-head">
                <div class="m-drawer-brand">
                  <span class="m-drawer-title">ClearNC Studio</span>
                  <span class="m-drawer-ver">v0.31.3</span>
                </div>
                <button type="button" class="m-drawer-close" data-m-action="close-drawer" aria-label="Close menu">&times;</button>
              </div>
              <div class="m-drawer-part-card">
                <div class="m-drawer-part-title">
                  <span class="ws-flavor-dot" data-m-el="drawer-flavor-dot" data-flavor="mill_3axis"></span>
                  <span class="m-drawer-part-name" data-m-el="drawer-filename">program.cnc</span>
                </div>
                <button type="button" class="m-drawer-part-sub" data-m-action="open-machine-picker" data-m-el="drawer-part-meta" title="Change target CNC machine">Mitsubishi M80 &middot; 3-Axis Mill &#9662;</button>
                <div class="m-drawer-part-actions">
                  <button type="button" class="m-drawer-mini-btn" data-m-action="compile">&#8635; Compile</button>
                  <button type="button" class="m-drawer-mini-btn" data-m-action="download-cnc">&#8595; .cnc</button>
                </div>
              </div>
              <div class="m-drawer-scroll">
                <div class="m-drawer-sec">Workspaces</div>
                <button type="button" class="m-drawer-item active" data-m-nav="3d">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#11041;</span><span>3D Preview</span></span>
                  <span class="m-drawer-meta" data-m-el="drawer-3d-meta">OK</span>
                </button>
                <button type="button" class="m-drawer-item" data-m-nav="code">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&lt;/&gt;</span><span>Part Code (.cnc)</span></span>
                  <span class="m-drawer-meta" data-m-el="drawer-code-meta">&mdash;</span>
                </button>
                <button type="button" class="m-drawer-item" data-m-nav="gcode">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#9636;</span><span>Compiled G-Code</span></span>
                  <span class="m-drawer-meta" data-m-el="drawer-gcode-meta">&mdash;</span>
                </button>
                <button type="button" class="m-drawer-item" data-m-nav="files">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#128193;</span><span>Files &amp; Examples</span></span>
                  <span class="m-drawer-meta" data-m-el="drawer-files-meta">0</span>
                </button>

                <div class="m-drawer-sec">Engineering &amp; Shop Floor</div>
                <button type="button" class="m-drawer-item" data-m-open-sheet="timeline">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#9776;</span><span>Steps &amp; Cycle Time</span></span>
                  <span class="m-drawer-meta" data-m-el="more-timeline-meta">0 steps</span>
                </button>
                <button type="button" class="m-drawer-item" data-m-open-sheet="health">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#9889;</span><span>Load &amp; Health</span></span>
                  <span class="m-drawer-meta" data-m-el="more-health-meta">&mdash;</span>
                </button>
                <button type="button" class="m-drawer-item" data-m-open-sheet="diagnostics">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#9670;</span><span>Diagnostics &amp; Safety</span></span>
                  <span class="m-drawer-meta" data-m-el="more-diag-meta">Ready</span>
                </button>
                <button type="button" class="m-drawer-item" data-m-action="open-tools-setup">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#128295;</span><span>Tools &amp; Setup</span></span>
                  <span class="m-drawer-meta">T/H/D</span>
                </button>
                <button type="button" class="m-drawer-item" data-m-action="open-job-sheet">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#9881;</span><span>Job &amp; Recovery</span></span>
                  <span class="m-drawer-meta" data-m-el="drawer-job-meta">Default</span>
                </button>

                <button type="button" class="m-drawer-install-cta" data-m-install-app hidden>
                  <span class="m-drawer-install-copy">
                    <strong>Install Full-Screen App</strong>
                    <span>Zero browser URL bar &middot; Works offline</span>
                  </span>
                  <span class="m-drawer-install-plus" aria-hidden="true">+</span>
                </button>
              </div>
              <button type="button" class="m-drawer-team-footer" data-m-action="open-drawer-team">
                <span class="m-drawer-team-left">
                  <span class="m-drawer-avatar" data-m-el="drawer-team-avatar">LC</span>
                  <span class="m-drawer-team-copy">
                    <strong>Workspace &amp; Team</strong>
                    <span data-m-el="drawer-team-sub">Local-Only &middot; Preferences</span>
                  </span>
                </span>
                <span class="m-drawer-chev" aria-hidden="true">&#8250;</span>
              </button>
            </div>

            <!-- Pane 2: Nested Multi-Click Workspace & Team Layer -->
            <div class="m-drawer-pane m-drawer-team" data-el="m-drawer-team">
              <div class="m-drawer-head">
                <button type="button" class="m-drawer-back-btn" data-m-action="close-drawer-team">&lsaquo; Back</button>
                <span class="m-drawer-sub-title">Workspace &amp; Team</span>
                <button type="button" class="m-drawer-close" data-m-action="close-drawer" aria-label="Close menu">&times;</button>
              </div>
              <div class="m-drawer-scroll">
                <div class="m-drawer-sec">Account &amp; Organization</div>
                <div class="m-drawer-cloud-slot" data-m-el="more-cloud-slot"></div>

                <div class="m-drawer-sec">Review &amp; Local Backup</div>
                <button type="button" class="m-drawer-item" data-m-action="open-review">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#128172;</span><span>Review &amp; Approvals (GitHub)</span></span>
                  <span class="m-drawer-chev" aria-hidden="true">&#8250;</span>
                </button>
                <div class="m-drawer-backup-row">
                  <button type="button" class="m-drawer-mini-btn" data-m-action="backup-json">&#8595; Backup .json</button>
                  <button type="button" class="m-drawer-mini-btn" data-m-action="restore-json">&#8593; Restore .json</button>
                </div>

                <div class="m-drawer-sec">Preferences &amp; Links</div>
                <div class="m-drawer-control">
                  <span class="m-drawer-control-label">Theme</span>
                  <div class="m-seg" role="group" aria-label="Theme">
                    <button type="button" data-m-theme="dark" class="active">Dark</button>
                    <button type="button" data-m-theme="light">Light</button>
                  </div>
                </div>
                <button type="button" class="m-drawer-item" data-m-action="switch-to-desktop">
                  <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#128421;</span><span>Switch to Desktop Layout</span></span>
                  <span class="m-drawer-chev" aria-hidden="true">&#8250;</span>
                </button>
                <div class="m-drawer-links">
                  <a class="m-more-link" href="./index.html" target="_blank" rel="noopener noreferrer">Docs &amp; Tutorial</a>
                  <a class="m-more-link" href="./changelog.html" target="_blank" rel="noopener noreferrer">Release Notes</a>
                  <a class="m-more-link" data-m-el="more-brand-link" style="display:none;" target="_blank" rel="noopener noreferrer"></a>
                </div>
              </div>
            </div>
          </div>
        </aside>

        <!-- Sheet B: Job, Multi-Stage & Recovery Bottom Sheet -->
        <div class="m-job-backdrop" data-el="m-job-backdrop" aria-hidden="true"></div>
        <section class="m-job-sheet" data-el="m-job-sheet" role="dialog" aria-modal="true" aria-label="Job, Multi-Stage and Recovery">
          <div class="m-sheet-handle" aria-hidden="true"></div>
          <div class="m-job-head">
            <h3>Job &amp; Recovery</h3>
            <button type="button" class="m-sheet-close-btn" data-m-action="close-job-sheet" aria-label="Close Job Controls">&times;</button>
          </div>
          <div class="m-job-body">
            <div class="m-job-sec" data-m-el="job-stage-section" hidden>
              <div class="m-job-sec-label">Multi-Stage Export Filter</div>
              <select class="m-job-select" data-m-el="job-stage-select" aria-label="Multi-Stage Export Filter"></select>
            </div>

            <div class="m-job-sec" data-m-el="job-recovery-section" hidden>
              <div class="m-job-sec-head">
                <span class="m-job-sec-label">Per-Stage Recovery Overrides</span>
                <button type="button" class="m-job-reset-btn" data-m-action="job-reset-recovery">Reset All</button>
              </div>
              <div class="m-job-recovery-list" data-m-el="job-recovery-list"></div>
            </div>
          </div>
        </section>

        <!-- Mobile Context Action Sheet (File Actions & + New Program) -->
        <div class="m-action-sheet-backdrop" data-el="m-action-sheet-backdrop" aria-hidden="true"></div>
        <section class="m-action-sheet" data-el="m-action-sheet" role="dialog" aria-modal="true" aria-label="Actions">
          <div class="m-sheet-handle" aria-hidden="true"></div>
          <div class="m-action-sheet-head">
            <span class="m-action-sheet-title" data-m-el="action-sheet-title">Actions</span>
            <button type="button" class="m-sheet-close-btn" data-m-action="close-action-sheet" aria-label="Close">&times;</button>
          </div>
          <div class="m-action-sheet-list" data-m-el="action-sheet-list"></div>
        </section>

        <div class="m-machine-backdrop" data-el="m-machine-backdrop" role="dialog" aria-modal="true" aria-label="Select CNC Machine">
          <div class="m-machine-sheet">
            <div class="m-machine-sheet-head">
              <span>Select CNC Machine</span>
              <button type="button" class="m-sheet-close-btn" data-m-action="close-machine-picker" aria-label="Close Machine Picker">&times;</button>
            </div>
            <div class="m-machine-sheet-slot" data-el="m-machine-slot"></div>
          </div>
        </div>

        <button type="button" class="m-return-pill" data-el="m-return-pill" data-m-action="switch-to-mobile" title="Return to Mobile Studio Layout">
          <span aria-hidden="true">&#128241;</span> Mobile View
        </button>

        <input type="file" accept=".cnc,.step,.stp,text/plain" multiple data-el="import-cnc-input" style="display:none;" />
        <input type="file" accept=".step,.stp" data-el="import-step-input" style="display:none;" />
        <input type="file" accept=".json,application/json" data-el="restore-json-input" style="display:none;" />
        <input type="file" accept=".json,application/json" data-el="import-custom-machine-input" style="display:none;" />
        <input type="file" accept=".nc,.tap,.mpf,.txt,.cnc,text/plain" data-el="verify-nc-file-input" style="display:none;" />

        <div class="verify-nc-backdrop" data-el="verify-nc-modal" role="dialog" aria-modal="true" aria-label="Verify External NC Program" hidden>
          <div class="verify-nc-modal">
            <div class="verify-nc-head">
              <h3>Verify External G-Code (.nc / .tap / .mpf)</h3>
              <button type="button" class="btn btn-icon" data-action="close-verify-nc" aria-label="Close Verify NC modal">&times;</button>
            </div>
            <div class="verify-nc-body">
              <div class="verify-nc-actions">
                <span style="font-size:12px;color:var(--text-secondary);">Paste raw NC code or upload a file to replay modal checks, Macro-B/G68/M98 emulation, and 3D stock collision checks.</span>
                <button type="button" class="btn" data-action="verify-nc-upload">Upload .nc / .tap / .mpf</button>
              </div>
              <textarea class="verify-nc-textarea" data-el="verify-nc-gcode" placeholder="O2001&#10;G90 G21 G17&#10;T01 M06&#10;S6000 M03&#10;G00 G43 H01 Z25.&#10;..."></textarea>
              <div class="verify-nc-grid">
                <label class="verify-nc-field">
                  <span>Controller</span>
                  <select data-el="verify-nc-controller"></select>
                </label>
                <label class="verify-nc-field">
                  <span>Flavor</span>
                  <select data-el="verify-nc-flavor">
                    <option value="mill_3axis">mill_3axis</option>
                    <option value="mill_5axis">mill_5axis</option>
                    <option value="lathe">lathe</option>
                    <option value="mill_turn">mill_turn</option>
                  </select>
                </label>
                <label class="verify-nc-field">
                  <span>Stock Form</span>
                  <select data-el="verify-nc-stock-form">
                    <option value="block">block (X/Y/Z)</option>
                    <option value="round_bar">round_bar (Dia/Len)</option>
                  </select>
                </label>
                <label class="verify-nc-field" data-el="verify-nc-block-x-wrap">
                  <span>Stock X (mm)</span>
                  <input type="number" step="0.1" data-el="verify-nc-stock-x" value="100" />
                </label>
                <label class="verify-nc-field" data-el="verify-nc-block-y-wrap">
                  <span>Stock Y (mm)</span>
                  <input type="number" step="0.1" data-el="verify-nc-stock-y" value="80" />
                </label>
                <label class="verify-nc-field" data-el="verify-nc-block-z-wrap">
                  <span>Stock Z (mm)</span>
                  <input type="number" step="0.1" data-el="verify-nc-stock-z" value="20" />
                </label>
                <label class="verify-nc-field" data-el="verify-nc-bar-dia-wrap" style="display:none;">
                  <span>Bar Dia (mm)</span>
                  <input type="number" step="0.1" data-el="verify-nc-bar-dia" value="50" />
                </label>
                <label class="verify-nc-field" data-el="verify-nc-bar-len-wrap" style="display:none;">
                  <span>Bar Len (mm)</span>
                  <input type="number" step="0.1" data-el="verify-nc-bar-len" value="100" />
                </label>
              </div>
              <label class="verify-nc-field">
                <span>Tools JSON (optional)</span>
                <textarea class="verify-nc-textarea is-compact" data-el="verify-nc-tools">[{"t":1,"h":1,"d":1,"tool_type":"flat_end_mill","dia_mm":10,"flute_len_mm":22,"reach_mm":35,"center_cutting":true}]</textarea>
              </label>
              <div class="verify-nc-actions">
                <button type="button" class="btn btn-primary" data-action="run-verify-nc">Run Verify NC</button>
                <button type="button" class="btn" data-action="verify-nc-load-viz" data-el="verify-nc-load-viz-btn" style="display:none;">Load in 3D Visualizer</button>
              </div>
              <div data-el="verify-nc-output"></div>
            </div>
          </div>
        </div>

        <div class="team-auth-gate" data-el="team-auth-gate" role="dialog" aria-modal="true" aria-label="Sign in to ClearNC Team Workspace"></div>

        <div class="ws-file-context-menu" data-el="ws-file-context-menu" role="menu" aria-hidden="true" tabindex="-1" hidden></div>
        <div class="team-account-menu" data-el="team-account-menu" role="menu" aria-hidden="true" tabindex="-1" hidden></div>

        <div class="studio-toast" data-el="studio-toast" role="status" aria-live="polite"></div>
      </div>
    `;

    const q = (sel) => this.shadowRoot.querySelector(sel);
    this.rootEl = q('.studio-root');
    this.flavorBadgeEl = q('.flavor-badge');
    this.exampleSelectEl = q('[data-el="examples"]');
    this.toggleSidebarBtnEl = q('[data-action="toggle-sidebar"]');
    this.filesCountBadgeEl = q('[data-el="files-count-badge"]');
    this.wsSidebarEl = q('[data-el="ws-sidebar"]');
    this.wsSidebarResizerEl = q('[data-el="ws-sidebar-resizer"]');
    this.wsMyCountEl = q('[data-el="ws-my-count"]');
    this.wsMyListEl = q('[data-el="ws-my-list"]');
    this.wsExSectionEl = q('[data-el="ws-examples-section"]');
    this.wsExCountEl = q('[data-el="ws-ex-count"]');
    this.wsExListEl = q('[data-el="ws-ex-list"]');
    this.wsPrivacyPillEl = q('[data-el="ws-privacy-pill"]');
    this.wsNewWrapEl = q('[data-el="ws-new-wrap"]');
    this.wsFolderBarEl = q('[data-el="ws-folder-bar"]');
    this.wsOpenFolderBtnEl = q('[data-el="ws-open-folder-btn"]');
    this.editorTabsBarEl = q('[data-el="editor-tabs-bar"]');
    this.exampleEditBarEl = q('[data-el="example-edit-bar"]');
    this.exampleEditTextEl = q('[data-el="example-edit-text"]');
    this.exampleEditActionsEl = q('[data-el="example-edit-actions"]');
    this.stepSummaryBannerEl = q('[data-el="step-summary-banner"]');
    this.wsStepBtnEl = q('[data-el="ws-step-btn"]');
    this.wsStepPillEl = q('[data-el="ws-step-pill"]');
    this.workspacePanesEl = q('[data-el="workspace-panes"]');
    this.importCncInputEl = q('[data-el="import-cnc-input"]');
    this.importStepInputEl = q('[data-el="import-step-input"]');
    this.restoreJsonInputEl = q('[data-el="restore-json-input"]');
    this.wsFileContextMenuEl = q('[data-el="ws-file-context-menu"]');
    this.toastEl = q('[data-el="studio-toast"]');

    // Team Workspace DOM refs (dormant unless Team Mode is enabled)
    this.cloudBrandCreditEl = q('[data-el="cloud-brand-credit"]');
    this.cloudSignInBtnEl = q('[data-el="cloud-signin-btn"]');
    this.wsCloudGuestBannerEl = q('[data-el="ws-cloud-guest-banner"]');
    this.wsCloudGuestTitleEl = q('[data-el="ws-cloud-guest-title"]');
    this.wsCloudGuestDescEl = q('[data-el="ws-cloud-guest-desc"]');
    this.wsTeamSwitcherWrapEl = q('[data-el="ws-team-switcher-wrap"]');
    this.wsTeamSharedTitleEl = q('[data-el="ws-team-shared-title"]');
    this.teamUserChipEl = q('[data-el="team-user-chip"]');
    this.teamAccountMenuEl = q('[data-el="team-account-menu"]');
    this.teamSyncDotEl = q('[data-el="team-sync-dot"]');
    this.teamAvatarEl = q('[data-el="team-avatar"]');
    this.teamUserNameEl = q('[data-el="team-user-name"]');
    this.teamAuthGateEl = q('[data-el="team-auth-gate"]');
    this.teamConflictBannerEl = q('[data-el="team-conflict-banner"]');
    this.wsTeamPanelEl = q('[data-el="ws-team-panel"]');
    this.wsTeamSearchEl = q('[data-el="ws-team-search"]');
    this.wsTeamSearchClearEl = q('[data-action="ws-team-search-clear"]');
    this.wsTeamSectionsEl = q('[data-el="ws-team-sections"]');
    this.wsTeamPersonalCountEl = q('[data-el="ws-team-personal-count"]');
    this.wsTeamSharedCountEl = q('[data-el="ws-team-shared-count"]');
    this.wsTeamPersonalListEl = q('[data-el="ws-team-personal-list"]');
    this.wsTeamSharedListEl = q('[data-el="ws-team-shared-list"]');
    this.wsTeamNewPersonalEl = q('[data-el="ws-team-new-personal"]');
    this.wsTeamNewSharedEl = q('[data-el="ws-team-new-shared"]');
    this.wsTeamNewFolderSharedEl = q('[data-el="ws-team-new-folder-shared"]');

    this.controllerSelectEl = q('[data-el="controller"]');
    this.machinePickerEl = q('[data-el="machine-picker"]');
    this.machinePickerBtnEl = q('[data-el="machine-picker-btn"]');
    this.machinePickerLabelEl = q('[data-el="machine-picker-label"]');
    this.machinePickerCertEl = q('[data-el="machine-picker-cert"]');
    this.machinePopoverEl = q('[data-el="machine-popover"]');
    this.machinePopoverHeadingEl = q('[data-el="machine-popover-heading"]');
    this.machinePopoverCountEl = q('[data-el="machine-popover-count"]');
    this.machineFlavorStripEl = q('[data-el="machine-flavor-strip"]');
    this.machineSearchEl = q('[data-el="machine-search"]');
    this.machineDialectPillsEl = q('[data-el="machine-dialect-pills"]');
    this.machinePreviewNoticeEl = q('[data-el="machine-preview-notice"]');
    this.machinePopoverListEl = q('[data-el="machine-popover-list"]');
    this.downloadGcodeBtnEl = q('[data-action="download-gcode"]');
    this.optStopBtnEl = q('[data-action="toggle-opt-stop"]');
    this.proveModeBtnEl = q('[data-action="toggle-prove-mode"]');
    this.safeRestartBtnEl = q('[data-action="toggle-safe-restart"]');
    this.tapePercentBtnEl = q('[data-action="toggle-tape-percent"]');
    this.importCustomMachineInputEl = q('[data-el="import-custom-machine-input"]');
    this.clearCustomMachinesBtnEl = q('[data-el="clear-custom-machines-btn"]');
    this.verifyNcModalEl = q('[data-el="verify-nc-modal"]');
    this.verifyNcFileInputEl = q('[data-el="verify-nc-file-input"]');
    this.verifyNcGcodeEl = q('[data-el="verify-nc-gcode"]');
    this.verifyNcControllerEl = q('[data-el="verify-nc-controller"]');
    this.verifyNcFlavorEl = q('[data-el="verify-nc-flavor"]');
    this.verifyNcStockFormEl = q('[data-el="verify-nc-stock-form"]');
    this.verifyNcStockXEl = q('[data-el="verify-nc-stock-x"]');
    this.verifyNcStockYEl = q('[data-el="verify-nc-stock-y"]');
    this.verifyNcStockZEl = q('[data-el="verify-nc-stock-z"]');
    this.verifyNcBarDiaEl = q('[data-el="verify-nc-bar-dia"]');
    this.verifyNcBarLenEl = q('[data-el="verify-nc-bar-len"]');
    this.verifyNcToolsEl = q('[data-el="verify-nc-tools"]');
    this.verifyNcOutputEl = q('[data-el="verify-nc-output"]');
    this.verifyNcLoadVizBtnEl = q('[data-el="verify-nc-load-viz-btn"]');
    this._lastVerifyNcReport = null;
    this.stageControlsEl = q('[data-el="stage-controls"]');
    this.stageExportSelectEl = q('[data-el="stage-export"]');
    this.stageRecoveryWrapEl = q('[data-el="stage-recovery-wrap"]');
    this.stageRecoveryBtnEl = q('[data-action="toggle-stage-recovery"]');
    this.stageRecoveryPopoverEl = q('[data-el="stage-recovery-popover"]');
    this.stageRecoveryListEl = q('[data-el="stage-recovery-list"]');
    this.stageRecoveryResetBtnEl = q('[data-action="reset-stage-recovery"]');
    this.probeToggleEl = q('[data-el="probe-toggle"]');
    this.unifiedStatusPillEl = q('[data-el="unified-status-pill"]');
    this.unifiedStatusIconEl = q('[data-el="unified-status-icon"]');
    this.unifiedStatusTextEl = q('[data-el="unified-status-text"]');
    this.certBadgeEl = q('[data-el="cert-badge"]');
    this.certBadgeIconEl = q('.cert-badge-icon');
    this.certBadgeTextEl = q('[data-el="cert-badge-text"]');
    this.statusPillEl = q('[data-el="status"]');
    this.statusTextEl = q('.status-text');
    this.themeBtnEl = q('[data-action="theme"]');
    this.viewerTitleEl = q('[data-el="viewer-title"]');
    this.viewerMetaEl = q('[data-el="viewer-meta"]');
    this.editorMountEl = q('.editor-mount');
    this.vizMountEl = q('.viz-mount');
    this.optBarEl = q('[data-el="opt-bar"]');
    this.optPillEl = q('[data-el="opt-pill"]');
    this.optMetaEl = q('[data-el="opt-meta"]');
    this.timelineListEl = q('[data-el="timeline-list"]');
    this.healthMountEl = q('[data-el="health-mount"]');
    this.setupSwitcherEl = q('[data-el="setup-switcher"]');
    this.gcodeToolbarEl = q('[data-el="gcode-toolbar"]');
    this.gcVerifyBannerEl = q('[data-el="gc-verify-banner"]');
    this.gcodeViewerEl = q('[data-el="gcode-viewer"]');
    const noteManualGcodeScroll = () => {
      this._gcodeUserScrollUntil = performance.now() + 2500;
    };
    this.gcodeViewerEl?.addEventListener('wheel', noteManualGcodeScroll, { passive: true });
    this.gcodeViewerEl?.addEventListener('pointerdown', noteManualGcodeScroll, { passive: true });
    this.gcodeViewerEl?.addEventListener('touchstart', noteManualGcodeScroll, { passive: true });
    this.traceBannerEl = q('[data-el="trace-banner"]');
    this.traceBannerTextEl = q('[data-el="trace-banner-text"]');
    this.diagListEl = q('[data-el="diag-list"]');
    this.paneLeftEl = q('.pane-left');
    this.paneRightEl = q('.pane-right');
    this.splitterEl = q('.splitter');

    // Dedicated Mobile Studio 2.0 Shell DOM refs (strictly dormant in desktop mode)
    this.mTopbarEl = q('[data-el="m-topbar"]');
    this.mFlavorDotEl = q('[data-m-el="flavor-dot"]');
    this.mFilenameEl = q('[data-m-el="filename"]');
    this.mDirtyDotEl = q('[data-m-el="dirty-dot"]');
    this.mSafetyPillEl = q('[data-m-el="safety-pill"]');
    this.mSafetyTextEl = q('[data-m-el="safety-text"]');
    this.mModeSwitcherEl = q('[data-el="m-mode-switcher"]');

    // Mobile Files controls
    this.mFilesControlsEl = q('[data-el="m-files-controls"]');
    this.mFilesSearchEl = q('[data-m-el="files-search"]');
    this.mFilesChipsEl = q('[data-m-el="files-chips"]');
    this.wsMyProgramsSectionEl = q('[data-el="ws-my-programs-section"]');

    // Mobile Code controls (Floating Pill + More Menu + Docked Keyboard Accessory)
    this.mCodeFabPillEl = q('[data-el="m-code-fab-pill"]');
    this.mCodeMoreMenuEl = q('[data-el="m-code-more-menu"]');
    this.mCodeWrapStateEl = q('[data-m-el="code-wrap-state"]');
    this.mCodeHistoryBtnEl = q('[data-m-el="code-history-btn"]');
    this.mKbAccessoryEl = q('[data-el="m-kb-accessory"]');

    // Mobile Subsheet header
    this.mSubsheetBarEl = q('[data-el="m-subsheet-bar"]');
    this.mSubsheetTitleEl = q('[data-m-el="subsheet-title"]');
    this.mSubsheetCertBtnEl = q('[data-m-el="subsheet-cert-btn"]');

    // Mobile G-Code compact strip & floating cert pill
    this.mGcodeStripEl = q('[data-el="m-gcode-strip"]');
    this.mGcodeMachineNameEl = q('[data-m-el="gcode-machine-name"]');
    this.mGcodeJobBtnEl = q('[data-m-el="gcode-job-btn"]');
    this.mGcodeJobBadgeEl = q('[data-m-el="gcode-job-badge"]');
    this.mGcodeDownloadBtnEl = q('[data-m-el="gcode-download-btn"]');
    this.mGcodeCertCardEl = q('[data-m-el="gcode-cert-card"]');
    this.mGcodeCertIconEl = q('[data-m-el="gcode-cert-icon"]');
    this.mGcodeCertTitleEl = q('[data-m-el="gcode-cert-title"]');

    // Mobile Slide-Out Sidebar Drawer & Nested Workspace/Team Layer
    this.mSidebarBackdropEl = q('[data-el="m-sidebar-backdrop"]');
    this.mSidebarDrawerEl = q('[data-el="m-sidebar-drawer"]');
    this.mDrawerTrackEl = q('[data-el="m-drawer-track"]');
    this.mDrawerFlavorDotEl = q('[data-m-el="drawer-flavor-dot"]');
    this.mDrawerFilenameEl = q('[data-m-el="drawer-filename"]');
    this.mDrawerPartMetaEl = q('[data-m-el="drawer-part-meta"]');
    this.mDrawer3dMetaEl = q('[data-m-el="drawer-3d-meta"]');
    this.mDrawerCodeMetaEl = q('[data-m-el="drawer-code-meta"]');
    this.mDrawerGcodeMetaEl = q('[data-m-el="drawer-gcode-meta"]');
    this.mDrawerFilesMetaEl = q('[data-m-el="drawer-files-meta"]');
    this.mDrawerJobMetaEl = q('[data-m-el="drawer-job-meta"]');
    this.mDrawerTeamAvatarEl = q('[data-m-el="drawer-team-avatar"]');
    this.mDrawerTeamSubEl = q('[data-m-el="drawer-team-sub"]');
    this.mInstallAppBtnEl = q('[data-m-install-app]');
    this.mMoreTimelineMetaEl = q('[data-m-el="more-timeline-meta"]');
    this.mMoreHealthMetaEl = q('[data-m-el="more-health-meta"]');
    this.mMoreDiagMetaEl = q('[data-m-el="more-diag-meta"]');
    this.mMoreProbeRowEl = q('[data-m-el="more-probe-row"]');
    this.mMoreCloudSlotEl = q('[data-m-el="more-cloud-slot"]');
    this.mMoreBrandLinkEl = q('[data-m-el="more-brand-link"]');

    // Mobile Sheet B (Job, Multi-Stage, M01 & Recovery)
    this.mJobBackdropEl = q('[data-el="m-job-backdrop"]');
    this.mJobSheetEl = q('[data-el="m-job-sheet"]');
    this.mJobM01RowEl = q('[data-m-el="job-m01-row"]');
    this.mJobM01SwitchEl = q('[data-m-el="job-m01-switch"]');
    this.mJobStageSectionEl = q('[data-m-el="job-stage-section"]');
    this.mJobStageSelectEl = q('[data-m-el="job-stage-select"]');
    this.mJobRecoverySectionEl = q('[data-m-el="job-recovery-section"]');
    this.mJobRecoveryListEl = q('[data-m-el="job-recovery-list"]');

    // Mobile Context Action Sheet (File ... & + New)
    this.mActionSheetBackdropEl = q('[data-el="m-action-sheet-backdrop"]');
    this.mActionSheetEl = q('[data-el="m-action-sheet"]');
    this.mActionSheetTitleEl = q('[data-m-el="action-sheet-title"]');
    this.mActionSheetListEl = q('[data-m-el="action-sheet-list"]');

    this.mMachineBackdropEl = q('[data-el="m-machine-backdrop"]');
    this.mMachineSlotEl = q('[data-el="m-machine-slot"]');
    this.mReturnPillEl = q('[data-el="m-return-pill"]');

    this._bindShellEvents();
    this._bindFileContextMenuEvents();
    this._bindMobileShellEvents();
  }

  _bindShellEvents() {
    const sr = this.shadowRoot;

    // Sidebar toggle
    this.toggleSidebarBtnEl.addEventListener('click', () => {
      this._sidebarOpen = !this._sidebarOpen;
      this._saveSidebar(this._sidebarOpen);
      this._syncSidebarVisibility();
    });

    // IDE quick toolbar actions (Find lives in editor tab bar via delegated click; Format runs on Shift+Alt+F and Ctrl+S)
    sr.querySelector('[data-action="ide-find"]')?.addEventListener('click', () => {
      this.editor?.openFind?.();
    });
    sr.querySelector('[data-action="open-tools-setup"]')?.addEventListener('click', () => {
      this._openToolsAndSetupModal('crib');
    });
    sr.querySelector('[data-action="open-verify-nc"]')?.addEventListener('click', () => {
      this._openVerifyNcModal();
    });
    sr.querySelector('[data-action="close-verify-nc"]')?.addEventListener('click', () => {
      this._closeVerifyNcModal();
    });
    this.verifyNcModalEl?.addEventListener('click', (e) => {
      if (e.target === this.verifyNcModalEl) this._closeVerifyNcModal();
    });
    sr.querySelector('[data-action="verify-nc-upload"]')?.addEventListener('click', () => {
      if (this.verifyNcFileInputEl) {
        this.verifyNcFileInputEl.value = '';
        this.verifyNcFileInputEl.click();
      }
    });
    this.verifyNcFileInputEl?.addEventListener('change', async () => {
      const f = this.verifyNcFileInputEl.files?.[0];
      if (!f || !this.verifyNcGcodeEl) return;
      this.verifyNcGcodeEl.value = await f.text();
    });
    this.verifyNcStockFormEl?.addEventListener('change', () => this._syncVerifyNcStockInputs());
    this.verifyNcFlavorEl?.addEventListener('change', () => {
      const fl = this.verifyNcFlavorEl.value;
      if ((fl === 'lathe' || fl === 'mill_turn') && this.verifyNcStockFormEl) {
        this.verifyNcStockFormEl.value = 'round_bar';
        this._syncVerifyNcStockInputs();
      } else if ((fl === 'mill_3axis' || fl === 'mill_5axis') && this.verifyNcStockFormEl) {
        this.verifyNcStockFormEl.value = 'block';
        this._syncVerifyNcStockInputs();
      }
    });
    sr.querySelector('[data-action="run-verify-nc"]')?.addEventListener('click', () => {
      this._runVerifyNcFromModal();
    });
    this.verifyNcLoadVizBtnEl?.addEventListener('click', () => {
      this._loadVerifyNcSimInVisualizer();
    });
    sr.querySelector('[data-action="import-custom-machine"]')?.addEventListener('click', () => {
      if (this.importCustomMachineInputEl) {
        this.importCustomMachineInputEl.value = '';
        this.importCustomMachineInputEl.click();
      }
    });
    this.importCustomMachineInputEl?.addEventListener('change', async () => {
      const f = this.importCustomMachineInputEl.files?.[0];
      if (f) await this._importCustomMachineFile(f);
    });
    this.clearCustomMachinesBtnEl?.addEventListener('click', () => {
      this._clearSavedCustomMachines();
    });
    sr.querySelectorAll('[data-action="ws-import-step"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.importStepInputEl.value = '';
        this.importStepInputEl.click();
      });
    });
    this.importStepInputEl.addEventListener('change', async () => {
      const file = this.importStepInputEl.files?.[0];
      if (file) await this._openStepFileObject(file);
    });

    // Opt-in Submit for Review buttons (toolbar + sidebar footer)
    sr.querySelectorAll('[data-action="open-review"]').forEach((btn) => {
      btn.addEventListener('click', () => this._openReviewModal());
    });

    // Save edited example to My Programs (or Personal/Shared in Team Mode)
    this.exampleEditBarEl.addEventListener('click', (e) => {
      const btn = e.target.closest('[data-action]');
      if (!btn) return;
      const act = btn.dataset.action;
      if (act === 'fork-current-example') {
        this._forkCurrentExample();
      } else if (act === 'team-fork-example-personal') {
        this._forkCurrentExampleToTeam('personal');
      } else if (act === 'team-fork-example-shared') {
        this._forkCurrentExampleToTeam('shared');
      }
    });

    // Legacy Examples dropdown (guarded if present; Built-in Examples live in the Programs sidebar)
    if (this.exampleSelectEl) {
      this.exampleSelectEl.addEventListener('change', async () => {
        const id = this.exampleSelectEl.value;
        if (!id) return;
        if (this._teamMode && this._activeTeamFile && this._teamDirty && !this._teamConflict) {
          const ok = await this._saveActiveTeamFile({ explicit: false });
          if (!ok) {
            this.exampleSelectEl.value = '';
            return;
          }
        }
        this.loadExample(id);
      });
    }

    // Sidebar + New template popover
    sr.querySelector('[data-action="ws-new-toggle"]').addEventListener('click', (e) => {
      e.stopPropagation();
      const willOpen = !this.wsNewWrapEl.classList.contains('is-open');
      this._setNewMenuOpen(willOpen);
    });
    this.wsNewWrapEl.addEventListener('click', (e) => {
      e.stopPropagation();
      const btn = e.target.closest('[data-new-flavor]');
      if (!btn) return;
      const flavor = btn.dataset.newFlavor;
      this._setNewMenuOpen(false);
      this._createNewProgram(flavor);
    });

    // Import .cnc, Backup, Restore, Open Folder
    sr.querySelectorAll('[data-action="ws-import-cnc"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.importCncInputEl.value = '';
        this.importCncInputEl.click();
      });
    });
    this.importCncInputEl.addEventListener('change', async () => {
      const files = Array.from(this.importCncInputEl.files || []);
      const stepFile = files.find((f) => /\.(step|stp)$/i.test(f.name));
      const cncFiles = files.filter((f) => !/\.(step|stp)$/i.test(f.name));
      if (cncFiles.length > 0) await this._importCncFileObjects(cncFiles);
      if (stepFile) await this._openStepFileObject(stepFile);
    });

    sr.querySelector('[data-action="ws-backup"]').addEventListener('click', () => {
      const json = this.workspace.exportWorkspaceJson();
      const stamp = new Date().toISOString().slice(0, 10);
      downloadTextFile(`clearnc-workspace-${stamp}.json`, json, 'application/json;charset=utf-8');
      this._showToast(`Exported workspace backup (${this.workspace.listFiles().length} programs)`);
    });

    sr.querySelector('[data-action="ws-restore"]').addEventListener('click', () => {
      this.restoreJsonInputEl.value = '';
      this.restoreJsonInputEl.click();
    });
    this.restoreJsonInputEl.addEventListener('change', async () => {
      const file = this.restoreJsonInputEl.files?.[0];
      if (!file) return;
      try {
        const text = await file.text();
        const res = await this.workspace.importWorkspaceJson(text);
        this._renderWorkspaceSidebar();
        this._renderEditorTabs();
        if (res.imported.length > 0) {
          await this._activateWorkspaceFile(res.imported[0].id);
        }
        this._showToast(
          `Restored ${res.imported.length} program${res.imported.length === 1 ? '' : 's'}${res.skipped ? ` (${res.skipped} skipped)` : ''}`
        );
      } catch (err) {
        this._showToast(`Restore failed: ${err?.message || 'Invalid backup JSON'}`);
      }
    });

    this.wsOpenFolderBtnEl.addEventListener('click', async () => {
      try {
        const res = await this.workspace.openLocalFolder();
        if (res?.linked) {
          this._renderWorkspaceSidebar();
          this._renderEditorTabs();
          if (res.files?.length > 0) {
            await this._activateWorkspaceFile(res.files[0].id);
          }
          this._showToast(`Linked folder "${res.folderName}" (${res.files?.length || 0} .cnc files)`);
        }
      } catch (err) {
        this._showToast(`Folder sync error: ${err?.message || 'Unable to open folder'}`);
      }
    });

    // Linked folder actions (Refresh / Unlink)
    this.wsFolderBarEl.addEventListener('click', async (e) => {
      const act = e.target.closest('[data-folder-action]')?.dataset.folderAction;
      if (!act) return;
      if (act === 'refresh') {
        const res = await this.workspace.refreshLocalFolder().catch(() => null);
        this._renderWorkspaceSidebar();
        this._renderEditorTabs();
        if (res?.linked) this._showToast(`Synced folder "${res.folderName}"`);
      } else if (act === 'unlink') {
        this.workspace.unlinkLocalFolder();
        this._renderWorkspaceSidebar();
        this._showToast('Unlinked local folder');
      }
    });

    // Delegated clicks inside "My Programs" list
    this.wsMyListEl.addEventListener('click', async (e) => {
      if (e.target.closest('[data-file-menu-trigger]') || e.target.closest('.ws-rename-input')) return;
      const item = e.target.closest('[data-ws-file-id]');
      if (item) {
        const fileRec = this.workspace.getFile(item.dataset.wsFileId);
        await this._activateWorkspaceFile(item.dataset.wsFileId);
        if (this._uiMode === 'mobile') {
          this._onMobileFileOpened(fileRec?.name || 'program.cnc');
        } else if (window.innerWidth <= 860) {
          this._sidebarOpen = false;
          this._syncSidebarVisibility();
        }
      }
    });

    // Inline rename commit/cancel
    this.wsMyListEl.addEventListener('keydown', async (e) => {
      const inp = e.target.closest('.ws-rename-input');
      if (!inp) return;
      if (e.key === 'Enter') {
        e.preventDefault();
        await this._commitInlineRename(inp.dataset.renameId, inp.value);
      } else if (e.key === 'Escape') {
        e.preventDefault();
        this._renamingFileId = null;
        this._renderWorkspaceSidebar();
      }
    });
    this.wsMyListEl.addEventListener('focusout', async (e) => {
      const inp = e.target.closest('.ws-rename-input');
      if (!inp || !this._renamingFileId) return;
      await this._commitInlineRename(inp.dataset.renameId, inp.value);
    });

    // Delegated clicks inside "Built-in Examples" list
    this.wsExListEl.addEventListener('click', async (e) => {
      if (e.target.closest('[data-file-menu-trigger]')) return;
      const item = e.target.closest('[data-ws-example-id]');
      if (item) {
        if (this._teamMode && this._activeTeamFile && this._teamDirty && !this._teamConflict) {
          const ok = await this._saveActiveTeamFile({ explicit: false });
          if (!ok) return;
        }
        const exObj = this.examples.find((x) => x.id === item.dataset.wsExampleId);
        this.loadExample(item.dataset.wsExampleId);
        if (this._uiMode === 'mobile') {
          this._onMobileFileOpened(exObj?.filename || exObj?.name || `${item.dataset.wsExampleId}.cnc`);
        } else if (window.innerWidth <= 860) {
          this._sidebarOpen = false;
          this._syncSidebarVisibility();
        }
      }
    });

    // Delegated clicks on Open Editor Tabs bar
    this.editorTabsBarEl.addEventListener('keydown', async (e) => {
      if (e.key !== 'Enter' && e.key !== ' ') return;
      const lockBtn = e.target.closest('[data-action="team-toggle-lock"]');
      if (lockBtn && this._teamMode) {
        e.preventDefault();
        e.stopPropagation();
        await this._toggleActiveFileLock(lockBtn, lockBtn.dataset.lockFileId || null);
      }
    });
    this.editorTabsBarEl.addEventListener('click', async (e) => {
      const findBtn = e.target.closest('[data-action="ide-find"]');
      if (findBtn) {
        e.stopPropagation();
        this.editor?.openFind?.();
        return;
      }
      const lockBtn = e.target.closest('[data-action="team-toggle-lock"]');
      if (lockBtn && this._teamMode) {
        e.stopPropagation();
        await this._toggleActiveFileLock(lockBtn, lockBtn.dataset.lockFileId || null);
        return;
      }
      const histBtn = e.target.closest('[data-action="team-open-history"]');
      if (histBtn && this._teamMode && this._activeTeamFile) {
        e.stopPropagation();
        await this._openVersionHistoryModal(this._activeTeamFile.scope, this._activeTeamFile.id);
        return;
      }
      const saveNoteBtn = e.target.closest('[data-action="team-save-note"]');
      if (saveNoteBtn && this._teamMode && this._activeTeamFile) {
        e.stopPropagation();
        this._openSaveWithNoteModal();
        return;
      }
      const saveBtn = e.target.closest('[data-action="team-save-now"]');
      if (saveBtn && this._teamMode) {
        e.stopPropagation();
        await this._saveActiveTeamFile({ explicit: true });
        return;
      }
      const closeTeamBtn = e.target.closest('[data-close-team-tab]');
      if (closeTeamBtn && this._teamMode) {
        e.stopPropagation();
        await this._closeTeamTab(closeTeamBtn.dataset.closeTeamScope, closeTeamBtn.dataset.closeTeamTab);
        return;
      }
      const teamTab = e.target.closest('[data-tab-team-id]');
      if (teamTab && this._teamMode) {
        await this._activateTeamFile(teamTab.dataset.tabTeamScope, teamTab.dataset.tabTeamId);
        return;
      }
      const closeBtn = e.target.closest('[data-close-tab]');
      if (closeBtn) {
        e.stopPropagation();
        await this._closeWorkspaceTab(closeBtn.dataset.closeTab);
        return;
      }
      const addBtn = e.target.closest('[data-action="tab-new-file"]');
      if (addBtn) {
        e.stopPropagation();
        if (this._teamMode) {
          const scope = this._activeTeamFile?.scope || 'personal';
          await this._createNewTeamProgram(scope, this.programCtx.flavor || 'mill_3axis', '');
        } else {
          await this._createNewProgram(this.programCtx.flavor || 'mill_3axis');
        }
        return;
      }
      const fileTab = e.target.closest('[data-tab-file-id]');
      if (fileTab) {
        await this._activateWorkspaceFile(fileTab.dataset.tabFileId);
        return;
      }
      const exTab = e.target.closest('[data-tab-example-id]');
      if (exTab) {
        this.loadExample(exTab.dataset.tabExampleId);
      }
    });

    this._bindTeamWorkspaceEvents();

    // Controller selector (hidden native select + grouped searchable Machine Picker)
    this.controllerSelectEl.addEventListener('change', () => {
      this._controller = this.controllerSelectEl.value;
      this._renderMachinePickerButton();
      this._persistActiveFileMeta();
      this.compileNow();
    });

    this.machinePickerBtnEl.addEventListener('click', (e) => {
      e.stopPropagation();
      const willOpen = !this.machinePickerEl.classList.contains('is-open');
      this._setMachinePickerOpen(willOpen);
    });

    this.machineSearchEl.addEventListener('input', () => {
      this._machineFocusIndex = -1;
      this._renderMachinePopoverList(this.machineSearchEl.value);
    });

    this.machinePopoverEl.addEventListener('keydown', (e) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        this._setMachinePickerOpen(false);
        this.machinePickerBtnEl.focus();
      } else if (e.key === 'ArrowDown') {
        e.preventDefault();
        this._moveMachineFocus(1);
      } else if (e.key === 'ArrowUp') {
        e.preventDefault();
        this._moveMachineFocus(-1);
      } else if (e.key === 'Enter') {
        const onFilterControl = e.target.closest('[data-dialect-filter], [data-flavor-tab]');
        if (!onFilterControl) {
          // A machine reached with Tab has focus but no arrow-key index: Enter picks it.
          const items = this.machinePopoverListEl.querySelectorAll('.machine-item');
          const target = e.target.closest('.machine-item') || items[this._machineFocusIndex] || items[0];
          if (target?.dataset.machineId) {
            e.preventDefault();
            this._selectMachineFromPicker(target.dataset.machineId, target.dataset.machineFlavor);
          }
        }
      }
    });

    this.machinePopoverListEl.addEventListener('mousemove', (e) => {
      const item = e.target.closest('.machine-item');
      if (!item) return;
      const items = Array.from(this.machinePopoverListEl.querySelectorAll('.machine-item'));
      const idx = items.indexOf(item);
      if (idx !== -1 && idx !== this._machineFocusIndex) {
        this._setMachineFocusIndex(idx, { scroll: false });
      }
    });

    this.machinePopoverEl.addEventListener('click', (e) => {
      e.stopPropagation();
      const flavorTab = e.target.closest('[data-flavor-tab]');
      if (flavorTab) {
        const chosen = flavorTab.dataset.flavorTab;
        const activeFlavor = this.programCtx.flavor || 'mill_3axis';
        this._pickerPreviewFlavor = chosen === activeFlavor ? null : chosen;
        this._machineDialectFilter = 'all';
        this._machineFocusIndex = -1;
        this._renderMachinePopoverList(this.machineSearchEl.value);
        this.machineSearchEl.focus();
        return;
      }
      const dialectBtn = e.target.closest('[data-dialect-filter]');
      if (dialectBtn) {
        this._machineDialectFilter = dialectBtn.dataset.dialectFilter || 'all';
        this._machineFocusIndex = -1;
        this._renderMachinePopoverList(this.machineSearchEl.value);
        this.machineSearchEl.focus();
        return;
      }
      const item = e.target.closest('[data-machine-id]');
      if (!item) return;
      const id = item.dataset.machineId;
      if (id) {
        this._selectMachineFromPicker(id, item.dataset.machineFlavor);
      }
    });

    this.shadowRoot.addEventListener('click', () => {
      if (this.machinePickerEl.classList.contains('is-open')) {
        this._setMachinePickerOpen(false);
      }
      if (this.wsNewWrapEl?.classList.contains('is-open')) {
        this._setNewMenuOpen(false);
      }
      this._closeAllTeamNewMenus();
    });
    document.addEventListener('click', (e) => {
      if (!this.contains(e.target)) {
        if (this.machinePickerEl.classList.contains('is-open')) {
          this._setMachinePickerOpen(false);
        }
        if (this.wsNewWrapEl?.classList.contains('is-open')) {
          this._setNewMenuOpen(false);
        }
        this._closeAllTeamNewMenus();
      }
    });

    // Tool-Change Optimizer toggle (Batch Tools vs Strict Order)
    sr.querySelectorAll('[data-opt-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.optimizeToolChanges = btn.dataset.optBtn === 'batched';
      });
    });

    // Optional Stop (M01) before tool changes toggle (mill_3axis)
    this.optStopBtnEl?.addEventListener('click', () => {
      this.optionalStopOnToolChange = !this._optionalStopOnToolChange;
    });
    this._syncOptionalStopToggle();

    // First-Article Prove-Out & Safe Restart block toggles (all 4 flavors)
    this.proveModeBtnEl?.addEventListener('click', () => {
      this.proveMode = !this.proveMode;
    });
    this.safeRestartBtnEl?.addEventListener('click', () => {
      this.safeRestartBlocks = !this.safeRestartBlocks;
    });
    this.tapePercentBtnEl?.addEventListener('click', () => {
      this.includeTapePercent = !this.includeTapePercent;
    });
    this._syncPostModeToggles();

    // Multi-stage single-stage export / resume-from-stage selector
    this.stageExportSelectEl?.addEventListener('change', () => {
      this._stageExportFilter = this.stageExportSelectEl.value || 'all';
      this.compileNow();
    });

    // Multi-stage per-stage recovery popover (skip facing / skip ops / already_at_z / from_z)
    this.stageRecoveryBtnEl?.addEventListener('click', (e) => {
      e.stopPropagation();
      this._stageRecoveryOpen = !this._stageRecoveryOpen;
      if (this.stageRecoveryPopoverEl) {
        this.stageRecoveryPopoverEl.hidden = !this._stageRecoveryOpen;
      }
      this._syncStageRecoveryUi();
    });
    this.stageRecoveryResetBtnEl?.addEventListener('click', (e) => {
      e.stopPropagation();
      this._stageRecoveryOverrides.clear();
      this._syncStageRecoveryUi();
      this.compileNow();
    });
    this.stageRecoveryListEl?.addEventListener('change', (e) => {
      const inp = e.target;
      const row = inp?.closest?.('.stage-recovery-row');
      if (!row || !inp?.dataset?.recField) return;
      const stageName = row.dataset.stageName;
      const field = inp.dataset.recField;
      const cur = { ...(this._stageRecoveryOverrides.get(stageName) || {}) };
      if (inp.type === 'checkbox') {
        cur[field] = inp.checked;
      } else {
        const raw = inp.value.trim();
        cur[field] = raw === '' ? null : Number(raw);
        if (field === 'already_at_z_mm' && Number.isFinite(cur[field])) {
          cur.skip_facing = true;
          const sfChk = row.querySelector('input[data-rec-field="skip_facing"]');
          if (sfChk) sfChk.checked = true;
        }
      }
      this._stageRecoveryOverrides.set(stageName, cur);
      this._syncStageRecoveryUi();
      this.compileNow();
    });
    sr.addEventListener('click', (e) => {
      if (this._stageRecoveryOpen && this.stageRecoveryWrapEl && !this.stageRecoveryWrapEl.contains(e.target)) {
        this._closeStageRecoveryPopover();
      }
    });

    // Multi-Setup Datum Pickup toggle (Manual vs Guided Macro vs With Probe)
    sr.querySelectorAll('[data-probe-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.pickupMode = btn.dataset.probeBtn;
      });
    });

    // Workspace Layout toggle (Code / Both / Visual)
    sr.querySelectorAll('[data-layout-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.layout = btn.dataset.layoutBtn;
      });
    });

    // Edit / Viewer mode toggle
    sr.querySelectorAll('[data-mode-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.mode = btn.dataset.modeBtn;
      });
    });

    // Theme toggle (offline/signed-out top bar fallback; signed-in users also have it in RA menu)
    this.themeBtnEl?.addEventListener('click', () => {
      const next = this._theme === 'dark' ? 'light' : 'dark';
      this._saveTheme(next);
      this.theme = next;
    });

    // Download .cnc (guarded; removed from desktop top toolbar in v0.26.0 — lives in file card menu)
    sr.querySelector('[data-action="download-cnc"]')?.addEventListener('click', () => {
      const activeFile = this._getActiveWorkspaceFile();
      const filename = activeFile
        ? activeFile.name
        : `${(this.programCtx.programName || this._activeExampleId || 'program').replace(/[^A-Za-z0-9_-]/g, '_')}.cnc`;
      downloadTextFile(filename, this.source);
    });

    // Copy & Download G-code (with safety guard on unverified / crashing / gouging NC)
    sr.querySelector('[data-action="copy-gcode"]').addEventListener('click', async () => {
      const nc = this._getActiveGcodeString();
      if (!nc) return;
      try {
        await navigator.clipboard.writeText(nc);
        const btn = sr.querySelector('[data-action="copy-gcode"]');
        const old = btn.textContent;
        btn.textContent = 'Copied!';
        setTimeout(() => { btn.textContent = old; }, 1200);
      } catch (_e) { /* clipboard blocked */ }
    });
    sr.querySelector('[data-action="download-gcode"]').addEventListener('click', () => {
      this._handleDownloadGcode();
    });

    // Clear trace
    sr.querySelector('[data-action="clear-trace"]').addEventListener('click', () => {
      this._clearTraceSelection();
    });

    // Unified status pill: errors/warnings open Diagnostics; clean/certified opens Safety Certification details
    this.unifiedStatusPillEl?.addEventListener('click', () => {
      const action = this.unifiedStatusPillEl.dataset.clickAction || 'cert-modal';
      if (action === 'diagnostics') {
        if (this._layout === 'code') {
          this._layout = 'both';
          this._applyLayout({ save: true });
        }
        this._switchTab('diagnostics');
      } else if (
        !this.lastCertification &&
        !this.lastCompile?.gcode_verification &&
        this.lastCompile?.gcode &&
        !this._certifying
      ) {
        this.certifyNow();
      } else {
        this._openCertificationModal();
      }
    });

    // Legacy guarded bindings (for embedder compatibility if custom markup includes old elements)
    this.certBadgeEl?.addEventListener('click', () => {
      this._openCertificationModal();
    });

    if (this.statusPillEl) {
      this.statusPillEl.style.cursor = 'pointer';
      this.statusPillEl.title = 'Click to view safety diagnostics';
      this.statusPillEl.addEventListener('click', () => {
        if (this._layout === 'code') {
          this._layout = 'both';
          this._applyLayout({ save: true });
        }
        this._switchTab('diagnostics');
      });
    }

    // Tabs
    sr.querySelectorAll('.tab-btn').forEach((btn) => {
      btn.addEventListener('click', () => this._switchTab(btn.dataset.tab));
    });

    // Global Studio shortcuts: Ctrl+Enter compiles, Ctrl+S / Cmd+S saves
    sr.addEventListener('keydown', (e) => {
      if ((e.ctrlKey || e.metaKey) && !e.altKey && !e.shiftKey && e.key === 'Enter') {
        const origin = typeof e.composedPath === 'function' ? e.composedPath()[0] : e.target;
        if (origin && (origin.tagName === 'INPUT' || origin.tagName === 'SELECT')) return;
        e.preventDefault();
        this.compileNow();
        return;
      }
      if ((e.ctrlKey || e.metaKey) && !e.altKey && !e.shiftKey && e.key.toLowerCase() === 's') {
        e.preventDefault();
        this._handleSaveShortcut();
      }
    });
  }

  _isStructurallyBalancedForFormat(source) {
    const text = String(source ?? '');
    let brace = 0;
    let bracket = 0;
    let paren = 0;
    let inStr = false;
    let inBlockComment = false;
    let inLineComment = false;
    for (let i = 0; i < text.length; i++) {
      const ch = text[i];
      const next = text[i + 1];
      if (inLineComment) {
        if (ch === '\n') inLineComment = false;
        continue;
      }
      if (inBlockComment) {
        if (ch === '*' && next === '/') {
          inBlockComment = false;
          i++;
        }
        continue;
      }
      if (inStr) {
        if (ch === '\\') {
          i++;
          continue;
        }
        if (ch === '\n') return false;
        if (ch === '"') inStr = false;
        continue;
      }
      if (ch === '/' && next === '/') {
        inLineComment = true;
        i++;
        continue;
      }
      if (ch === '/' && next === '*') {
        inBlockComment = true;
        i++;
        continue;
      }
      if (ch === '"') {
        inStr = true;
        continue;
      }
      if (ch === '{') brace++;
      else if (ch === '}') {
        brace--;
        if (brace < 0) return false;
      } else if (ch === '[') bracket++;
      else if (ch === ']') {
        bracket--;
        if (bracket < 0) return false;
      } else if (ch === '(') paren++;
      else if (ch === ')') {
        paren--;
        if (paren < 0) return false;
      }
    }
    return !inStr && !inBlockComment && brace === 0 && bracket === 0 && paren === 0;
  }

  async _canSafelyAutoFormat(source) {
    if (this._mode === 'view') return false;
    if (!source || !source.trim()) return false;
    if (!this._isStructurallyBalancedForFormat(source)) return false;

    const hasSyntaxError = (diags) =>
      Array.isArray(diags) &&
      diags.some((d) => d && (d.code === 'CNC-SYN' || d.rule === 'syntax_error'));

    if (this._lastCompiledSource === source) {
      if (this._lastCompileError) return false;
      return !hasSyntaxError(this._lastDiagnostics);
    }

    if (this._backend === 'wasm') {
      try {
        const valRes = await ClearNCWasm.validate({ source });
        if (hasSyntaxError(valRes?.validation?.diagnostics)) return false;
        return true;
      } catch (_err) {
        return false;
      }
    }
    return true;
  }

  async _handleSaveShortcut() {
    let didFormat = false;
    const curSource = this.source;
    if (this._mode !== 'view' && (await this._canSafelyAutoFormat(curSource))) {
      // Only apply if user did not keep typing while async syntax check ran
      if (this.source === curSource) {
        didFormat = Boolean(this.editor?.formatDocument?.());
      }
    }

    if (this._teamMode && this._teamUser) {
      if (this._activeTeamFile) {
        this._saveActiveTeamFile({ explicit: true });
      } else if (this._activeExampleId) {
        this._forkCurrentExampleToTeam('personal');
      }
      return;
    }

    this.workspace?.flush?.();
    if (this.workspace?.getActiveTabId?.()) {
      this._saveState = 'saved';
      this._renderSaveIndicator();
      this._showToast(didFormat ? 'Formatted & saved locally' : 'Saved locally');
    } else if (didFormat) {
      this._showToast('Formatted ClearNC document');
    }
  }

  _initEditor() {
    this.editor = new ClearNCEditor(this.editorMountEl, {
      schema: this.schema,
      mode: this._mode,
      onChange: (src, ctx) => {
        const prevFlavor = this.programCtx.flavor;
        this.programCtx = ctx;
        this._updateProgramHeader();
        if (ctx.flavor !== prevFlavor) {
          this._controller = '';
          this._syncControllerDropdown();
        }

        if (this._teamMode) {
          if (this._activeTeamFile) {
            this._teamDirty = src !== this._teamSavedSource;
            this._saveState = this._teamDirty ? 'dirty' : 'saved';
            this._renderSaveIndicator();
            this._renderEditorTabs();
            if (this._activeTeamFile.scope === 'shared') {
              this._notifyTeamEditingPresence(src);
            }
            if (this._teamDirty && !this._teamConflict) {
              this._scheduleTeamAutoSave();
            } else if (!this._teamDirty) {
              clearTimeout(this._teamSaveTimer);
              this._teamSaveTimer = null;
            }
          } else if (this._activeExampleId) {
            if (!this._exampleDirty) {
              this._exampleDirty = true;
              this._syncExampleEditBar();
              this._renderEditorTabs();
            }
          }
        } else {
          // Local-first auto-save for active "My Programs" file, or dirty prompt for built-in example
          const activeId = this.workspace?.getActiveTabId?.();
          if (activeId) {
            this._saveState = 'saving';
            this._renderSaveIndicator();
            this.workspace
              .updateFile(
                activeId,
                {
                  source: src,
                  flavor: ctx.flavor || 'mill_3axis',
                  controller: this._getEffectiveController(),
                  pickupMode: this._pickupMode,
                  optimize: this._optimizeToolChanges,
                },
                { debounceMs: 400 }
              )
              .then(() => {
                if (this.workspace.getActiveTabId() === activeId) {
                  this._saveState = 'saved';
                  this._renderSaveIndicator();
                  this._renderWorkspaceSidebar();
                }
              })
              .catch(() => {});
          } else if (this._activeExampleId) {
            if (!this._exampleDirty) {
              this._exampleDirty = true;
              this._syncExampleEditBar();
              this._renderEditorTabs();
            }
          }
        }

        this._scheduleCompile();
        this.dispatchEvent(
          new CustomEvent('clearnc-change', {
            detail: { source: src, flavor: ctx.flavor },
            bubbles: true,
            composed: true,
          })
        );
      },
      onLineClick: (lineNum) => {
        this._traceFromClearNCLine(lineNum);
      },
      onCompileNow: () => {
        this.compileNow();
      },
      onAutoDefaultOmitted: (lineNum, key) => {
        clearTimeout(this._debounceTimer);
        this.compileNow();
        this._showToast(`Omitted ${key} on L${lineNum} — using ClearNC Auto`);
      },
      onOpUseAuto: (lineNum, opKind, res) => {
        clearTimeout(this._debounceTimer);
        this.compileNow();
        const n = res?.removedCount || 0;
        const label = opKind ? `${opKind.replace(/_/g, ' ')} (L${lineNum})` : `L${lineNum}`;
        this._showToast(
          `Switched ${n} ${n === 1 ? 'param' : 'params'} on ${label} to Auto (Ctrl+Z to undo)`,
          {
            actionLabel: 'Undo',
            onAction: () => {
              if (this.editor?.undo()) this.compileNow();
            },
          }
        );
      },
    });

    // Lightweight live cursor sync in Edit mode (Code/Both views): arrowing onto an operation
    // line isolates that operation in the 3D visualizer when Toolpaths or Rapids are ON.
    this._lastCursorFocusLine = 0;
    this.editor?.textareaEl?.addEventListener('keyup', (e) => {
      if (
        e.key === 'ArrowUp' ||
        e.key === 'ArrowDown' ||
        e.key === 'ArrowLeft' ||
        e.key === 'ArrowRight' ||
        e.key === 'Home' ||
        e.key === 'End' ||
        e.key === 'PageUp' ||
        e.key === 'PageDown'
      ) {
        const ln = Number(this.editor?.activeLine || 0);
        if (ln > 0 && ln !== this._lastCursorFocusLine) {
          this._lastCursorFocusLine = ln;
          this._syncVisualizerFocusedLine(ln);
        }
      }
    });
  }

  _initVisualizer() {
    this.visualizer = new ClearNCVisualizer(this.vizMountEl, {
      theme: this._theme,
      resolution: this._resolution,
      onSimSourceChange: (nextSource) => {
        this._onVisualizerSimSourceChange(nextSource);
      },
      onStepDeviationChange: (dev) => {
        if (this._lastStepSummary) {
          if (
            this._lastStepSummary.ownerKey &&
            this._activeFileOwnerKey &&
            this._lastStepSummary.ownerKey !== this._activeFileOwnerKey
          ) {
            return;
          }
          this._lastStepSummary.deviation = dev?.available ? dev : null;
          this._renderStepSummaryBanner();
        }
      },
      onStepActive: ({ setup_index, step_index, source_line, gcode_line, program_key }) => {
        // 3-way sync: playback highlights active ClearNC step & compiled G-code range
        const entries = this.lastCompile?.source_map?.entries || [];
        let trace = entries.find(
          (e) => e.setup_index === setup_index && e.step_index === step_index
        );
        if (!trace && gcode_line > 0) {
          trace = entries.find(
            (e) =>
              e.setup_index === setup_index &&
              gcode_line >= e.gcode_start_line &&
              gcode_line <= e.gcode_end_line
          );
        }
        this.selectedTrace = trace || {
          setup_index,
          step_index,
          source_line,
          gcode_start_line: null,
          gcode_end_line: null,
        };
        const effSourceLine = source_line || trace?.source_line || null;
        const range = this._findClearNCStepRange(setup_index, step_index, effSourceLine);
        this.editor.setHighlightRange(range);
        if (this.lastCompile?.gcode && typeof this.lastCompile.gcode === 'object') {
          const sk = program_key || `setup_${setup_index}`;
          if (Object.prototype.hasOwnProperty.call(this.lastCompile.gcode, sk)) {
            this._selectedGcodeSetup = sk;
          }
        }
        this._renderOrMarkDirty('timeline');
        this._renderOrMarkDirty('gcode');
      },
      onGcodeLineActive: ({ setup_index, program_key, gcode_line, playing, jump }) => {
        this._onSimGcodeLineActive({ setup_index, program_key, gcode_line, playing, jump });
      },
      onDivergenceClick: (div) => {
        if (div?.gcode_line > 0) {
          this._jumpToGcodeIssue(div.program_key || `setup_${div.setup_index || 1}`, div.gcode_line);
        }
      },
      onCollisionClick: (collision) => {
        if (collision?.source_line > 0) {
          if (this._uiMode === 'mobile') this._setMobileTab('code');
          this.editor.scrollToLine(collision.source_line, {
            focus: this._mode === 'edit' && !(this._uiMode === 'mobile' && this._mobileCodeLocked),
            col: 1,
          });
        }
      },
      onGougeClick: (gouge) => {
        if (gouge?.gcode_line > 0) {
          this._jumpToGcodeIssue(gouge.program_key || 'main', gouge.gcode_line);
        }
      },
      onDiagnosticClick: (d) => {
        if (d?.span?.line > 0) {
          if (this._uiMode === 'mobile') this._setMobileTab('code');
          this.editor.scrollToLine(d.span.line, {
            focus: false,
            col: d.span.column || 1,
          });
        }
      },
      onProfileClick: (p) => {
        if (p?.source_line > 0) {
          if (this._uiMode === 'mobile') this._setMobileTab('code');
          this.editor.scrollToLine(p.source_line, {
            focus: false,
            col: 1,
          });
        }
      },
      onOrientPart: (setup) => {
        this._openVisualOrienter(setup);
      },
    });
    this._installVisualizerHierarchySync();
  }

  _buildSetupMetaMap() {
    const map = new Map();
    const valSetups = this.lastValidate?.setups || [];
    const ctxSetups = this.programCtx?.setups || [];
    const mSetups = this.lastCompile?.motion_plan?.setups || [];
    const simSetups = this.lastSimulation?.setups || [];
    const primary = valSetups.length > 0 ? valSetups : ctxSetups;

    primary.forEach((su, i) => {
      const idx = su.index || i + 1;
      const ms = mSetups.find((m) => m.index === idx);
      const ss = simSetups.find((s) => s.setup_index === idx) || simSetups[i];
      map.set(idx, {
        index: idx,
        title: su.title || ms?.title || ss?.title || '',
        workOffset: ss?.referencing?.work_offset || ms?.work_offset || `G${53 + idx}`,
        orientation: su.orientation || ms?.orientation || ss?.orientation || '',
        line: su.line || 0,
      });
    });

    for (const ss of simSetups) {
      const idx = ss?.setup_index;
      if (idx && !map.has(idx)) {
        const ms = mSetups.find((m) => m.index === idx);
        map.set(idx, {
          index: idx,
          title: ss.title || ms?.title || '',
          workOffset: ss.referencing?.work_offset || ms?.work_offset || `G${53 + idx}`,
          orientation: ss.orientation || ms?.orientation || '',
          line: 0,
        });
      }
    }
    return map;
  }

  _installVisualizerHierarchySync() {
    if (!this.vizMountEl || typeof MutationObserver === 'undefined') return;
    if (this._vizChromeObserver) {
      this._vizChromeObserver.disconnect();
    }
    this._vizChromeObserver = new MutationObserver(() => {
      if (this._syncingVizChrome) return;
      this._syncVisualizerHierarchyChrome();
    });
    this._vizChromeObserver.observe(this.vizMountEl, {
      childList: true,
      subtree: true,
      characterData: true,
    });
    this._syncVisualizerHierarchyChrome();
  }

  _syncVisualizerHierarchyChrome() {
    if (!this.vizMountEl || this._syncingVizChrome) return;
    this._syncingVizChrome = true;
    try {
      const simSetups = this.lastSimulation?.setups || [];
      const metaMap = this._buildSetupMetaMap();

      const updateSetupButtons = (selector, showWorkOffsetSub) => {
        const btns = this.vizMountEl.querySelectorAll(selector);
        btns.forEach((btn, i) => {
          const rawIdx = Number(btn.dataset.vizSetup ?? btn.dataset.mASetup ?? i);
          const ss = simSetups[rawIdx] || null;
          const setupIndex = ss?.setup_index || rawIdx + 1;
          const meta = metaMap.get(setupIndex);
          const info = formatVizSetupButton(
            {
              setup_index: setupIndex,
              title: ss?.title || meta?.title || '',
              work_offset: ss?.referencing?.work_offset || meta?.workOffset || '',
              orientation: ss?.orientation || meta?.orientation || '',
            },
            setupIndex
          );
          if (btn.title !== info.tooltip) btn.title = info.tooltip;
          if (showWorkOffsetSub && info.subLabel) {
            const desiredKey = `${info.label}|${info.subLabel}`;
            if (btn.dataset.setupSynced !== desiredKey) {
              btn.innerHTML = `${escapeHtml(info.label)} <span class="viz-setup-wo">${escapeHtml(info.subLabel)}</span>`;
              btn.dataset.setupSynced = desiredKey;
            }
          } else if (btn.textContent !== info.label) {
            btn.textContent = info.label;
          }
        });
      };

      updateSetupButtons('[data-el="viz-setups"] [data-viz-setup]', true);
      updateSetupButtons('[data-el="viz-m-setups"] [data-viz-setup]', false);
      updateSetupButtons('[data-el="m-a-setups"] [data-m-a-setup]', false);

      const hudStep = this.vizMountEl.querySelector('[data-el="hud-step"]');
      if (hudStep && hudStep.textContent) {
        const nextTxt = normalizeVizHudStepText(hudStep.textContent);
        if (nextTxt !== hudStep.textContent) hudStep.textContent = nextTxt;
      }

      const mStep = this.vizMountEl.querySelector('[data-el="m-c-step-title"]');
      if (mStep && mStep.textContent) {
        const nextTxt = normalizeVizHudStepText(mStep.textContent);
        if (nextTxt !== mStep.textContent) mStep.textContent = nextTxt;
      }

      const cpBadge = this.vizMountEl.querySelector('[data-el="cp-badge"]');
      if (cpBadge && /\bOP\s+\d+/i.test(cpBadge.textContent || '')) {
        cpBadge.textContent = cpBadge.textContent.replace(/\bOP\s+(\d+)/g, 'SETUP $1');
      }
      const cpStatus = this.vizMountEl.querySelector('[data-el="cp-status"]');
      if (cpStatus && /\bOp\s+\d+/.test(cpStatus.textContent || '')) {
        cpStatus.textContent = cpStatus.textContent.replace(/\bOp\s+(\d+)/g, 'Setup $1');
      }
      const cpConfirm = this.vizMountEl.querySelector('[data-el="cp-confirm"]');
      if (cpConfirm && /\bOp\s+\d+/.test(cpConfirm.textContent || '')) {
        cpConfirm.textContent = cpConfirm.textContent.replace(/\bOp\s+(\d+)/g, 'Setup $1');
      }
    } finally {
      this._syncingVizChrome = false;
    }
  }

  _openVisualOrienter(setup) {
    if (!setup) return;
    const setupIndex = Number(setup.setup_index || 2);
    const fromSetupIndex = Number(setup.mill?.from_setup || 1);
    const fromSetupObj = (this.lastSimulation?.setups || []).find(
      (s) => Number(s?.setup_index) === fromSetupIndex
    );
    const fromSetupAxis = fromSetupObj?.orientation || '+Z';
    const currentSource = this.editor?.getValue() || this.source || '';
    openVisualOrienterModal(this.shadowRoot, {
      setupIndex,
      setupTitle: setup.title || `Setup ${setupIndex}`,
      currentAxis: setup.orientation || '-Z',
      currentFlip: setup.mill?.flip || null,
      fromSetupIndex,
      fromSetupAxis,
      simulation: this.lastSimulation,
      source: currentSource,
      theme: this._theme,
      readOnly: this._mode !== 'edit',
      onApply: ({ setupIndex: targetIdx, axis, flip, move }) => {
        if (this._mode !== 'edit') {
          this._showToast('Switch to Edit mode to update setup orientation');
          return;
        }
        const liveSrc = this.editor?.getValue() || '';
        const res = patchSetupOrientationInSource(liveSrc, targetIdx, { axis, flip });
        if (!res.changed) {
          this._showToast(`Setup ${targetIdx} already set to ${move.label} (${axis})`);
          return;
        }
        clearTimeout(this._debounceTimer);
        this.editor.setValue(res.source, { silent: false, keepHistory: true });
        this.compileNow();
        this._showToast(`Updated Setup ${targetIdx} → ${move.label} (axis: ${axis}, flip: "${flip}")`);
      },
    });
  }

  _updateVisualizeBadge(sim, gougeCount = 0) {
    const badgeEl = this.shadowRoot.querySelector('[data-badge="visualize"]');
    if (!badgeEl) return;
    badgeEl.className = 'tab-badge';
    if (!sim) {
      badgeEl.textContent = '—';
      return;
    }
    const crashes = sim.collision_count || 0;
    if (crashes > 0) {
      badgeEl.textContent = gougeCount > 0 ? `${crashes} CRASH · ${gougeCount} GOUGE` : `${crashes} CRASH`;
      badgeEl.classList.add('has-errors');
    } else if (gougeCount > 0) {
      badgeEl.textContent = `${gougeCount} GOUGE`;
      badgeEl.classList.add('has-errors');
    } else {
      badgeEl.textContent = 'OK';
      badgeEl.classList.add('is-clean');
    }
  }

  _syncOptimizeToggle() {
    this.shadowRoot.querySelectorAll('[data-opt-btn]').forEach((btn) => {
      const isBatchedBtn = btn.dataset.optBtn === 'batched';
      btn.classList.toggle('active', isBatchedBtn === this._optimizeToolChanges);
    });
  }

  _syncProbeToggle() {
    this.shadowRoot.querySelectorAll('[data-probe-btn]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.probeBtn === this._pickupMode);
    });
  }

  _renderOptimizationBanner(opt) {
    if (!this.optBarEl) return;
    if (!opt || typeof opt !== 'object') {
      this.optBarEl.style.display = 'none';
      return;
    }
    const before = opt.tool_changes_before ?? 0;
    const after = opt.tool_changes_after ?? before;
    const saved = opt.tool_changes_saved ?? Math.max(0, before - after);
    const savedSec = opt.time_saved_seconds ?? saved * 6.0;
    const reordered = opt.reordered_ops ?? 0;

    this.optBarEl.style.display = 'flex';
    this.optPillEl.className = 'opt-pill';

    if (opt.policy === 'strict') {
      this.optPillEl.classList.add('is-strict');
      this.optPillEl.textContent = `Tool order: Strict (${after} change${after === 1 ? '' : 's'})`;
      this.optMetaEl.textContent =
        this._optimizeToolChanges === false
          ? 'Original feature-by-feature order'
          : 'Program policy (tool_order: strict)';
    } else if (saved > 0) {
      this.optPillEl.classList.add('is-saved');
      this.optPillEl.textContent = `Tool changes: ${before} → ${after} (-${saved}, saved ${formatCycleTime(savedSec)})`;
      this.optMetaEl.textContent = `${reordered} op${reordered === 1 ? '' : 's'} reordered · Dependency-safe`;
    } else {
      this.optPillEl.classList.add('is-optimal');
      this.optPillEl.textContent = `Tool changes: ${after} (already optimal)`;
      this.optMetaEl.textContent = 'Dependency-safe batching active';
    }
  }

  _initHealthPanel() {
    this.healthPanel = new ClearNCHealthPanel(this.healthMountEl, {
      onApplyPatch: (patches, toastMsg) => {
        if (this._mode === 'view') {
          this._showToast('Switch to Edit mode to apply tuned parameters');
          return;
        }
        const current = this.editor?.getValue() || '';
        const { source: patched, changedCount } = patchClearncSourceOps(current, patches);
        if (changedCount === 0 || patched === current) {
          this._showToast('Parameters already match selected values');
          return;
        }
        clearTimeout(this._debounceTimer);
        this.editor.setValue(patched, { silent: false, keepHistory: true });
        this.compileNow();
        this._showToast(toastMsg || `Updated ${changedCount} operation${changedCount === 1 ? '' : 's'}`);
      },
      onJumpToLine: (lineNum) => {
        if (lineNum > 0 && this.editor) {
          if (this._layout === 'visual') {
            this._layout = 'both';
            this._applyLayout({ save: true });
          }
          this.editor.scrollToLine(lineNum, { focus: this._mode === 'edit', col: 1 });
          this.editor.setHighlightRange({ start: lineNum, end: lineNum });
        }
        if (lineNum > 0) {
          this._syncVisualizerFocusedLine(lineNum);
        }
      },
      onSelectStep: (setupIndex, stepIndex, sourceLine, opts = {}) => {
        if (sourceLine > 0 && this.editor) {
          this.editor.setHighlightRange({ start: sourceLine, end: sourceLine });
          if (opts?.scrollToLine !== false) {
            this.editor.scrollToLine(sourceLine, { focus: false, col: 1 });
          }
        }
        if (this.visualizer && typeof this.visualizer.setFocusedOperation === 'function') {
          this.visualizer.setFocusedOperation({
            setupIndex: Number.isFinite(Number(setupIndex)) ? Number(setupIndex) : null,
            stepIndex: Number.isFinite(Number(stepIndex)) ? Number(stepIndex) : null,
            line: Number(sourceLine) > 0 ? Number(sourceLine) : null,
          });
        }
      },
      onOmitAutoDefault: (lineNum, key, opKind) => {
        if (this._mode === 'view') {
          this._showToast('Switch to Edit mode to omit parameters');
          return;
        }
        const current = this.editor?.getValue() || '';
        const { source: patched, changed } = removeParamFromOpLine(current, lineNum, key, { opKind });
        if (!changed || patched === current) {
          this._showToast(`Could not omit ${key} on L${lineNum}`);
          return;
        }
        clearTimeout(this._debounceTimer);
        this.editor.setValue(patched, { silent: false, keepHistory: true });
        this.compileNow();
        this._showToast(`Omitted ${key} on L${lineNum} — using ClearNC Auto`);
      },
      onCleanRedundant: (audit) => {
        if (this._mode === 'view') {
          this._showToast('Switch to Edit mode to clean redundant parameters');
          return;
        }
        const current = this.editor?.getValue() || '';
        const { source: patched, removedCount, opCount } = cleanRedundantParamsInSource(current, audit);
        if (removedCount === 0 || patched === current) {
          this._showToast('No redundant op parameters to clean');
          return;
        }
        clearTimeout(this._debounceTimer);
        this.editor.setValue(patched, { silent: false, keepHistory: true });
        this.compileNow();
        this._showToast(
          `Cleaned ${removedCount} redundant param${removedCount === 1 ? '' : 's'} across ${opCount} op${opCount === 1 ? '' : 's'} (zero G-code change)`
        );
      },
      onOpUseAuto: (auditOp) => {
        if (this._mode === 'view') {
          this._showToast('Switch to Edit mode to switch operations to Auto');
          return;
        }
        const current = this.editor?.getValue() || '';
        const res = stripCuttingOverridesFromOp(current, auditOp);
        if (!res.changed || res.source === current) {
          this._showToast('No inline cutting overrides to switch on this operation');
          return;
        }
        clearTimeout(this._debounceTimer);
        this.editor.setValue(res.source, { silent: false, keepHistory: true });
        this.compileNow();
        const opLabel = `${(auditOp.op_kind || 'operation').replace(/_/g, ' ')} (L${auditOp.source_line})`;
        this._showToast(
          `Switched ${res.removedCount} ${res.removedCount === 1 ? 'param' : 'params'} on ${opLabel} to Auto (Ctrl+Z to undo)`,
          {
            actionLabel: 'Undo',
            onAction: () => {
              if (this.editor?.undo()) this.compileNow();
            },
          }
        );
      },
      onPreviewAutoAll: async ({ keepFinishing = true, setupIndex = null } = {}) => {
        const current = this.editor?.getValue() || '';
        const audit = this.lastCompile?.auto_defaults_audit || null;
        const stripResult = stripCuttingOverridesInSource(current, audit, {
          keepFinishing,
          setupIndex,
        });
        if (!stripResult.changed) {
          return {
            candidateSource: current,
            stripResult,
            impact: computeAutoAllImpactSummary(this.lastCompile, this.lastCompile, stripResult),
          };
        }
        const afterCompile = await this._compileSourceForPreview(stripResult.source);
        return {
          candidateSource: stripResult.source,
          stripResult,
          impact: computeAutoAllImpactSummary(this.lastCompile, afterCompile, stripResult),
        };
      },
      onApplyAutoAll: ({ candidateSource, stripResult } = {}) => {
        if (this._mode === 'view') {
          this._showToast('Switch to Edit mode to apply Auto All');
          return;
        }
        const current = this.editor?.getValue() || '';
        if (!candidateSource || candidateSource === current) {
          this._showToast('No inline cutting overrides to switch');
          return;
        }
        clearTimeout(this._debounceTimer);
        this.editor.setValue(candidateSource, { silent: false, keepHistory: true });
        this.compileNow();
        const n = stripResult?.removedCount || 0;
        const m = stripResult?.opCount || 0;
        this._showToast(
          `Switched ${n} ${n === 1 ? 'parameter' : 'parameters'} across ${m} ${m === 1 ? 'op' : 'ops'} to Auto (Ctrl+Z to undo)`,
          {
            durationMs: 6000,
            actionLabel: 'Undo',
            onAction: () => {
              if (this.editor?.undo()) this.compileNow();
            },
          }
        );
      },
      getCurrentSource: () => this.editor?.getValue() || '',
      onPreviewOpEdit: async ({ sourceLine, opKind, editsMap, op } = {}) => {
        const current = this.editor?.getValue() || '';
        const editResult = applyOperationParamEditsInSource(current, sourceLine, editsMap, {
          opKind,
        });
        if (!editResult.changed) {
          return {
            candidateSource: current,
            editResult,
            afterCompile: this.lastCompile,
            comparison: computeOpWhatIfComparison(this.lastCompile, this.lastCompile, op),
          };
        }
        const afterCompile = await this._compileSourceForPreview(editResult.source);
        return {
          candidateSource: editResult.source,
          editResult,
          afterCompile,
          comparison: computeOpWhatIfComparison(this.lastCompile, afterCompile, op),
        };
      },
      onApplySourceEdit: ({ candidateSource, toastMsg } = {}) => {
        if (this._mode === 'view') {
          this._showToast('Switch to Edit mode to apply parameter changes');
          return;
        }
        const current = this.editor?.getValue() || '';
        if (!candidateSource || candidateSource === current) {
          this._showToast('Parameters already match selected values');
          return;
        }
        clearTimeout(this._debounceTimer);
        this.editor.setValue(candidateSource, { silent: false, keepHistory: true });
        this.compileNow();
        this._showToast(toastMsg || 'Applied parameter updates (Ctrl+Z to undo)', {
          durationMs: 5500,
          actionLabel: 'Undo',
          onAction: () => {
            if (this.editor?.undo()) this.compileNow();
          },
        });
      },
    });
  }

  async _compileSourceForPreview(candidateSource) {
    const controller = this._getEffectiveController();
    const toolOffsets = this._getActiveToolOffsets(candidateSource);
    const toolSetup = this._buildToolSetupOptions(candidateSource);
    const mill3Post = this._buildMill3PostOptions();
    const effectivePickupMode = this._getEffectivePickupMode(candidateSource);
    const payload = {
      source: candidateSource,
      controller: controller || null,
      tool_offsets: toolOffsets,
      tool_setup: toolSetup,
      optimize_tool_changes: this._optimizeToolChanges,
      resolution: 'fast',
      pickup_mode: effectivePickupMode,
      has_probe: effectivePickupMode === 'probe',
      ...this._buildPostModeFields(),
      ...(mill3Post ? { mill3_post: mill3Post } : {}),
    };

    if (this._backend === 'wasm') {
      return await ClearNCWasm.compile(payload, { coalesce: false });
    }

    const resp = await fetch(`${this._apiBase}/api/compile`, {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
    if (!resp.ok) {
      throw new Error(`Preview compile failed (HTTP ${resp.status})`);
    }
    return await resp.json();
  }

  _getMultiToolPlans() {
    return extractMultiToolPlans(this.lastCompile, this.lastSimulation);
  }

  _renderHealth(report) {
    this._dirtyPanels.health = false;
    this._updateHealthBadge(report);
    if (this.healthPanel) {
      this.healthPanel.setReport(
        report,
        this.lastCompile?.auto_defaults_audit || null,
        this._buildSetupMetaMap(),
        this._getMultiToolPlans()
      );
    }
  }

  _initSplitter() {
    let dragging = false;
    const ws = this.workspacePanesEl || this.shadowRoot.querySelector('.workspace-panes');

    this.splitterEl.addEventListener('mousedown', (e) => {
      e.preventDefault();
      dragging = true;
      this.splitterEl.classList.add('dragging');
    });

    window.addEventListener('mousemove', (e) => {
      if (!dragging) return;
      const rect = ws.getBoundingClientRect();
      if (window.innerWidth <= 860) {
        const pct = Math.max(25, Math.min(75, ((e.clientY - rect.top) / rect.height) * 100));
        this.paneLeftEl.style.flex = `0 0 ${pct}%`;
        this.paneRightEl.style.flex = `1 1 ${100 - pct}%`;
      } else {
        const pct = Math.max(28, Math.min(74, ((e.clientX - rect.left) / rect.width) * 100));
        this.paneLeftEl.style.flex = `0 0 ${pct}%`;
        this.paneRightEl.style.flex = `1 1 ${100 - pct}%`;
      }
    });

    window.addEventListener('mouseup', () => {
      if (!dragging) return;
      dragging = false;
      this.splitterEl.classList.remove('dragging');
    });
  }

  _scheduleFilesPanelRelayout() {
    if (this._filesPanelRelayoutRaf) return;
    this._filesPanelRelayoutRaf = requestAnimationFrame(() => {
      this._filesPanelRelayoutRaf = null;
      this.editor?._syncScroll?.();
      this.visualizer?.resize?.();
    });
  }

  _applyFilesPanelWidth({ relayout = false } = {}) {
    if (!this.wsSidebarEl) return;
    const viewportWidth = typeof window !== 'undefined' ? window.innerWidth : 1280;
    const effective = resolveEffectiveFilesPanelWidth({
      savedWidth: this._filesPanelWidth,
      viewportWidth,
      uiMode: this._uiMode,
    });
    const maxW = getFilesPanelMaxWidth(viewportWidth);
    const defaultW = getDefaultFilesPanelWidth(this._teamMode);

    if (effective !== null) {
      this.wsSidebarEl.style.setProperty('--ws-sidebar-width', `${effective}px`);
      this.wsSidebarEl.classList.add('has-custom-width');
    } else {
      this.wsSidebarEl.style.removeProperty('--ws-sidebar-width');
      this.wsSidebarEl.classList.remove('has-custom-width');
    }

    if (this.wsSidebarResizerEl) {
      this.wsSidebarResizerEl.setAttribute('aria-valuemin', String(FILES_PANEL_MIN_WIDTH));
      this.wsSidebarResizerEl.setAttribute('aria-valuemax', String(maxW));
      this.wsSidebarResizerEl.setAttribute('aria-valuenow', String(effective ?? defaultW));
    }

    if (relayout) {
      this._scheduleFilesPanelRelayout();
    }
  }

  _setFilesPanelWidth(rawWidth, { save = true, relayout = true } = {}) {
    const viewportWidth = typeof window !== 'undefined' ? window.innerWidth : 1280;
    const clamped = clampFilesPanelWidth(rawWidth, viewportWidth);
    if (clamped === null) return null;
    this._filesPanelWidth = clamped;
    if (save) {
      saveFilesPanelWidth(clamped);
    }
    this._applyFilesPanelWidth({ relayout });
    return clamped;
  }

  _resetFilesPanelWidth() {
    this._filesPanelWidth = null;
    clearSavedFilesPanelWidth();
    this._applyFilesPanelWidth({ relayout: true });
  }

  _initFilesPanelResizer() {
    const handle = this.wsSidebarResizerEl;
    const sidebar = this.wsSidebarEl;
    if (!handle || !sidebar) return;

    if (this._cleanupFilesPanelResizer) {
      this._cleanupFilesPanelResizer();
      this._cleanupFilesPanelResizer = null;
    }

    let dragging = false;
    let dragMode = null; // 'pointer' | 'mouse'
    let activePointerId = null;
    let startX = 0;
    let startWidth = 0;
    let didMove = false;

    const canResizeNow = () =>
      isFilesPanelResizable({
        viewportWidth: typeof window !== 'undefined' ? window.innerWidth : 1280,
        uiMode: this._uiMode,
        sidebarOpen: this._sidebarOpen,
      });

    const startDrag = (clientX, mode, pointerId) => {
      if (!canResizeNow()) return false;
      dragging = true;
      dragMode = mode;
      activePointerId = pointerId;
      didMove = false;
      startX = clientX;
      const rectWidth = sidebar.getBoundingClientRect?.().width || 0;
      startWidth =
        rectWidth > 0
          ? rectWidth
          : (this._filesPanelWidth ?? getDefaultFilesPanelWidth(this._teamMode));
      handle.classList.add('dragging');
      this.rootEl?.classList.add('is-resizing-sidebar');
      return true;
    };

    const updateDrag = (clientX) => {
      if (!dragging) return;
      if (!canResizeNow()) {
        finishDrag({ commit: false });
        return;
      }
      const delta = clientX - startX;
      if (Math.abs(delta) >= 1) didMove = true;
      const clamped = clampFilesPanelWidth(startWidth + delta, window.innerWidth);
      if (clamped !== null) {
        this._setFilesPanelWidth(clamped, { save: false, relayout: true });
      }
    };

    const finishDrag = ({ commit = true } = {}) => {
      if (!dragging) return;
      if (dragMode === 'pointer' && activePointerId !== null) {
        try {
          handle.releasePointerCapture?.(activePointerId);
        } catch (_e) { /* ignore */ }
      }
      const shouldCommit = commit && didMove && this._filesPanelWidth !== null;
      dragging = false;
      dragMode = null;
      activePointerId = null;
      didMove = false;
      handle.classList.remove('dragging');
      this.rootEl?.classList.remove('is-resizing-sidebar');
      if (shouldCommit) {
        saveFilesPanelWidth(this._filesPanelWidth);
      }
      this._scheduleFilesPanelRelayout();
    };

    const onPointerDown = (e) => {
      if (e.button !== undefined && e.button !== 0) return;
      if (dragging || !canResizeNow()) return;
      e.preventDefault();
      if (startDrag(e.clientX, 'pointer', e.pointerId ?? null)) {
        try {
          if (e.pointerId !== undefined) handle.setPointerCapture?.(e.pointerId);
        } catch (_e) { /* ignore */ }
      }
    };

    const onPointerMove = (e) => {
      if (!dragging || dragMode !== 'pointer') return;
      if (activePointerId !== null && e.pointerId !== undefined && e.pointerId !== activePointerId) return;
      updateDrag(e.clientX);
    };

    const onPointerUp = (e) => {
      if (!dragging || dragMode !== 'pointer') return;
      if (activePointerId !== null && e.pointerId !== undefined && e.pointerId !== activePointerId) return;
      finishDrag({ commit: true });
    };

    const onPointerCancel = (e) => {
      if (!dragging || dragMode !== 'pointer') return;
      if (activePointerId !== null && e.pointerId !== undefined && e.pointerId !== activePointerId) return;
      finishDrag({ commit: false });
    };

    const onMouseDown = (e) => {
      if (e.button !== undefined && e.button !== 0) return;
      if (dragging || !canResizeNow()) return;
      e.preventDefault();
      startDrag(e.clientX, 'mouse', null);
    };

    const onMouseMove = (e) => {
      if (!dragging || dragMode !== 'mouse') return;
      updateDrag(e.clientX);
    };

    const onMouseUp = () => {
      if (!dragging || dragMode !== 'mouse') return;
      finishDrag({ commit: true });
    };

    const onDblClick = (e) => {
      if (!canResizeNow()) return;
      e.preventDefault();
      finishDrag({ commit: false });
      this._resetFilesPanelWidth();
    };

    const onKeyDown = (e) => {
      if (!canResizeNow()) return;
      if (e.key === 'ArrowLeft' || e.key === 'ArrowRight') {
        e.preventDefault();
        const step = e.shiftKey ? 32 : 16;
        const base =
          this._filesPanelWidth ??
          (sidebar.getBoundingClientRect?.().width || getDefaultFilesPanelWidth(this._teamMode));
        const delta = e.key === 'ArrowRight' ? step : -step;
        this._setFilesPanelWidth(base + delta, { save: true, relayout: true });
      } else if (e.key === 'Home' || e.key === '0') {
        e.preventDefault();
        this._resetFilesPanelWidth();
      }
    };

    handle.addEventListener('pointerdown', onPointerDown);
    handle.addEventListener('mousedown', onMouseDown);
    handle.addEventListener('dblclick', onDblClick);
    handle.addEventListener('keydown', onKeyDown);
    window.addEventListener('pointermove', onPointerMove);
    window.addEventListener('pointerup', onPointerUp);
    window.addEventListener('pointercancel', onPointerCancel);
    window.addEventListener('mousemove', onMouseMove);
    window.addEventListener('mouseup', onMouseUp);

    this._cleanupFilesPanelResizer = () => {
      finishDrag({ commit: false });
      handle.removeEventListener('pointerdown', onPointerDown);
      handle.removeEventListener('mousedown', onMouseDown);
      handle.removeEventListener('dblclick', onDblClick);
      handle.removeEventListener('keydown', onKeyDown);
      window.removeEventListener('pointermove', onPointerMove);
      window.removeEventListener('pointerup', onPointerUp);
      window.removeEventListener('pointercancel', onPointerCancel);
      window.removeEventListener('mousemove', onMouseMove);
      window.removeEventListener('mouseup', onMouseUp);
    };
  }

  async _bootstrapFromServer() {
    const explicitApiBase = this.hasAttribute('api-base') && this._apiBase.length > 0;

    // Probe Team Workspace config in parallel (2.5s timeout, swallows 404/network errors silently)
    this.teamClient = new TeamWorkspaceClient({ apiBase: this._apiBase });
    const teamConfigPromise = this.teamClient.probeConfig().catch(() => ({ enabled: false }));

    // Initialize local-first browser workspace storage in parallel
    const wsInitPromise = this.workspace.init().catch(() => ({
      files: [],
      openTabs: [],
      activeTabId: null,
      backend: 'memory',
    }));

    const tryHttp = async () => {
      try {
        const [schemaRes, exRes] = await Promise.all([
          fetch(`${this._apiBase}/api/schema`).catch(() => null),
          fetch(`${this._apiBase}/api/examples`).catch(() => null),
        ]);
        if (schemaRes && schemaRes.ok) {
          const remoteSchema = await schemaRes.json();
          this.schema = normalizeSchema(remoteSchema);
          this.editor.setSchema(this.schema);
          this._backend = 'http';
          this.online = true;
        }
        if (exRes && exRes.ok) {
          const remoteExamples = await exRes.json();
          if (Array.isArray(remoteExamples) && remoteExamples.length > 0) {
            this.examples = remoteExamples;
          }
        }
        return this._backend === 'http';
      } catch (_e) {
        return false;
      }
    };

    const tryWasm = async () => {
      try {
        await ClearNCWasm.initWasm();
        const [wasmSchema, staticExamples] = await Promise.all([
          ClearNCWasm.getSchema().catch(() => null),
          ClearNCWasm.getExamples().catch(() => null),
        ]);
        if (wasmSchema) {
          this.schema = normalizeSchema(wasmSchema);
          this.editor.setSchema(this.schema);
        }
        if (Array.isArray(staticExamples) && staticExamples.length > 0) {
          this.examples = staticExamples;
        }
        this._backend = 'wasm';
        this.online = true;
        return true;
      } catch (_e) {
        return false;
      }
    };

    // Explicit api-base -> prefer HTTP API first (fallback to WASM).
    // No api-base -> prefer in-browser WASM first (zero 404 console errors on static hosts,
    // works identically under any subpath and on `clearnc serve`, fallback to HTTP API).
    if (explicitApiBase) {
      const ok = await tryHttp();
      if (!ok) await tryWasm();
    } else {
      const ok = await tryWasm();
      if (!ok) await tryHttp();
    }

    await this._restoreSavedCustomMachines();

    await wsInitPromise;
    const teamConfig = await teamConfigPromise;
    if (this.wsOpenFolderBtnEl) {
      this.wsOpenFolderBtnEl.style.display =
        ClearNCWorkspace.supportsLocalFolder() && this._uiMode !== 'mobile' ? '' : 'none';
    }
    this._populateExamplesDropdown();
    this._syncStepProviderBadge();

    if (teamConfig && teamConfig.enabled === true) {
      const handled = await this._initTeamWorkspace(teamConfig);
      if (handled) return;
    }

    this._renderWorkspaceSidebar();
    this._renderEditorTabs();

    // Load initial source if embedder hasn't already set one
    if (!this.source.trim()) {
      // Support client-side CLI launch via `#cnc=<base64url>&title=<name>` (e.g. `design2cnc compile --studio`).
      // Hash fragments never leave the browser and are cleared immediately after loading.
      let hashProgram = null;
      try {
        const rawHash = (window.location.hash || '').replace(/^#/, '');
        if (rawHash && rawHash.includes('cnc=')) {
          const hp = new URLSearchParams(rawHash);
          const b64 = hp.get('cnc');
          if (b64) {
            const norm = b64.replace(/-/g, '+').replace(/_/g, '/');
            const pad = norm.length % 4 === 0 ? '' : '='.repeat(4 - (norm.length % 4));
            const bin = atob(norm + pad);
            const bytes = new Uint8Array(bin.length);
            for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
            const decoded = new TextDecoder('utf-8').decode(bytes);
            if (decoded && decoded.trim()) {
              hashProgram = {
                title: (hp.get('title') || 'design2cnc_part').trim(),
                source: decoded,
              };
            }
          }
        }
      } catch (_e) { /* ignore malformed hash */ }

      if (hashProgram) {
        try {
          const fileName = hashProgram.title.endsWith('.cnc')
            ? hashProgram.title
            : `${hashProgram.title}.cnc`;
          const created = await this.workspace.createFile({
            name: fileName,
            source: hashProgram.source,
          });
          await this._activateWorkspaceFile(created.id);
        } catch (_e) {
          this.setSource(hashProgram.source, { compile: true });
        }
        try {
          window.history.replaceState(null, '', `${window.location.pathname}${window.location.search}`);
        } catch (_e) { /* ignore history restrictions */ }
      } else {
        let requestedId = null;
        try {
          requestedId = new URLSearchParams(window.location.search).get('example');
        } catch (_e) { /* ignore malformed URL */ }

        let explicitExample = null;
        if (requestedId) {
          const cleanReq = requestedId.trim().replace(/\.cnc$/i, '');
          explicitExample =
            this.examples.find((e) => e.id === requestedId || e.id === cleanReq || e.id.replace(/\.cnc$/i, '') === cleanReq) ||
            this.examples.find((e) => e.id.includes(cleanReq)) ||
            null;
        }

        if (explicitExample) {
          this.loadExample(explicitExample.id);
        } else if (this.workspace.getActiveTabId()) {
          await this._activateWorkspaceFile(this.workspace.getActiveTabId());
        } else {
          const preferred =
            this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
          if (preferred) {
            this.loadExample(preferred.id);
          } else {
            this.setSource(NEW_TEMPLATES.mill_3axis, { compile: true });
          }
        }
      }
    } else {
      this._syncControllerDropdown();
      this._renderEditorTabs();
      this.compileNow();
    }
  }

  _populateExamplesDropdown() {
    const sel = this.exampleSelectEl;
    if (!sel) return;
    sel.innerHTML =
      '<option value="">Examples…</option>' +
      this.examples
        .map((ex) => {
          const tag =
            ex.flavor === 'lathe'
              ? 'Lathe'
              : ex.flavor === 'mill_5axis'
                ? '5-Axis'
                : ex.flavor === 'mill_turn'
                  ? 'Mill-Turn'
                  : '3-Axis';
          return `<option value="${escapeHtml(ex.id)}">[${tag}] ${escapeHtml(ex.name)}</option>`;
        })
        .join('');
  }

  _applyModeAndTheme() {
    this.rootEl.dataset.mode = this._mode;
    this.rootEl.dataset.theme = this._theme;
    const themeLabel = this._theme === 'dark' ? 'Switch to light theme' : 'Switch to dark theme';
    if (this.themeBtnEl) {
      this.themeBtnEl.title = themeLabel;
      this.themeBtnEl.setAttribute('aria-label', themeLabel);
    }

    this.shadowRoot.querySelectorAll('[data-mode-btn]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.modeBtn === this._mode);
    });

    if (this._accountMenuOpen) {
      this._renderAccountMenuContents();
    }

    // Hide edit-only toolbar controls in View mode for clean HMI presentation
    const hideInView = this._mode === 'view';
    const formatBtn = this.shadowRoot.querySelector('[data-action="ide-format"]');
    if (formatBtn) formatBtn.style.display = hideInView ? 'none' : '';
    if (hideInView && this._sidebarOpen) {
      this._sidebarOpen = false;
      this._syncSidebarVisibility();
    }

    if (this.editor) {
      const effectiveEditorMode =
        this._mode === 'view' || (this._uiMode === 'mobile' && this._mobileCodeLocked)
          ? 'view'
          : 'edit';
      this.editor.setMode(effectiveEditorMode);
    }
    if (this.visualizer) {
      this.visualizer.setTheme(this._theme);
    }
    // Make Visualize the primary right-pane tab in Read-Only Viewer (HMI) mode
    if (this._mode === 'view') {
      this._switchTab('visualize');
    }
    this._syncMobileChrome();
  }

  _applyLayout({ save = false, userAction = false } = {}) {
    if (!this.rootEl) return;
    this.rootEl.dataset.layout = this._layout;
    this.shadowRoot.querySelectorAll('[data-layout-btn]').forEach((btn) => {
      const isActive = btn.dataset.layoutBtn === this._layout;
      btn.classList.toggle('active', isActive);
      btn.setAttribute('aria-pressed', isActive ? 'true' : 'false');
    });
    if (save) {
      this._saveLayout(this._layout);
    }
    if (userAction && this._layout === 'visual' && this._activeTab === 'timeline') {
      this._switchTab('visualize');
    }
    if (this._layout !== 'code') {
      this._flushActivePanel();
      if (this._activeTab === 'visualize' && this.visualizer) {
        requestAnimationFrame(() => {
          this.visualizer?.resize?.();
        });
      }
    } else if (this.visualizer?.playing) {
      this.visualizer.pause();
    }
  }

  _updateProgramHeader() {
    const flavor =
      this.lastCompile?.flavor ||
      this.lastValidate?.flavor ||
      this.programCtx.flavor ||
      'mill_3axis';
    const name =
      this.lastCompile?.program_name ||
      this.lastValidate?.program_name ||
      this.programCtx.programName ||
      'Untitled Program';

    this.flavorBadgeEl.dataset.flavor = flavor;
    this.flavorBadgeEl.textContent =
      flavor === 'lathe'
        ? 'LATHE'
        : flavor === 'mill_5axis'
          ? '5-AXIS MILL'
          : flavor === 'mill_turn'
            ? 'MILL-TURN'
            : flavor === 'mill_3axis'
              ? '3-AXIS MILL'
              : flavor.toUpperCase();
    if (this.probeToggleEl) {
      this.probeToggleEl.style.display = (flavor === 'lathe' || flavor === 'mill_5axis' || flavor === 'mill_turn') ? 'none' : '';
    }
    if (this.optStopBtnEl) {
      this.optStopBtnEl.style.display = (flavor === 'lathe' || flavor === 'mill_5axis' || flavor === 'mill_turn') ? 'none' : '';
    }

    this.viewerTitleEl.textContent = name;
    const tags = [];
    if (this.programCtx.material) tags.push(`Material: ${this.programCtx.material}`);
    const activeMachine = this._getActiveMachineProfile();
    if (activeMachine) {
      tags.push(`Machine: ${activeMachine.manufacturer} ${activeMachine.model}`);
      tags.push(`Cert: ${activeMachine.certification_label || 'Verified'}`);
    } else {
      tags.push(`Controller: ${this._getEffectiveController()}`);
    }
    if (this.lastCompile?.estimated_cycle_seconds != null) {
      tags.push(`Est. Cycle: ${formatCycleTime(this.lastCompile.estimated_cycle_seconds)}`);
    }
    if (this.lastOptimization?.tool_changes_saved > 0) {
      const o = this.lastOptimization;
      tags.push(`Tool changes: ${o.tool_changes_before} → ${o.tool_changes_after} (-${o.tool_changes_saved})`);
    }
    this.viewerMetaEl.innerHTML = tags
      .map((t) => `<span class="viewer-tag">${escapeHtml(t)}</span>`)
      .join('');
    this._syncMobileChrome();
  }

  _getMachinesForFlavor(flavor) {
    const all = Array.isArray(this.schema?.machines) ? this.schema.machines : [];
    const filtered = all.filter((m) => m.flavor === flavor);
    if (filtered.length > 0) return filtered;
    const map = this.schema.controllers || CONTROLLERS_BY_FLAVOR;
    const list = map[flavor] || CONTROLLERS_BY_FLAVOR[flavor] || CONTROLLERS_BY_FLAVOR.mill_3axis;
    return list.map((c) => ({
      id: c.id,
      name: c.label || c.name || c.id,
      manufacturer: 'Standard',
      model: c.label || c.name || c.id,
      controller_display: c.label || c.name || c.id,
      flavor,
      default: Boolean(c.default),
      certification: 'controller_verified',
      certification_label: 'Controller-Verified',
      kinematics: null,
      options: null,
    }));
  }

  _getActiveMachineProfile() {
    const flavor = this.programCtx.flavor || 'mill_3axis';
    const list = this._getMachinesForFlavor(flavor);
    const id = this._getEffectiveController();
    return list.find((m) => m.id === id) || list.find((m) => m.default) || list[0] || null;
  }

  _getDialectFamily(machine) {
    const d = (machine?.dialect || '').toLowerCase();
    if (d === 'fanuc_iso') return 'fanuc';
    if (d === 'haas_ngc') return 'haas';
    if (d === 'siemens_840d') return 'siemens';
    if (d === 'mitsubishi_m80') return 'mitsubishi';
    if (d === 'mazak_eia') return 'mazak';
    if (d === 'syntec_turn' || d === 'syntec_mill') return 'syntec';
    if (d === 'brother_speedio') return 'brother';
    if (d === 'okuma_osp') return 'okuma';
    if (d === 'heidenhain_tnc') return 'heidenhain';
    if (d === 'linuxcnc') return 'linuxcnc';
    if (d === 'hurco_winmax') return 'hurco';
    const hay = `${machine?.id || ''} ${machine?.controller_display || ''} ${machine?.name || ''}`.toLowerCase();
    if (hay.includes('fanuc')) return 'fanuc';
    if (hay.includes('haas')) return 'haas';
    if (hay.includes('siemens') || hay.includes('sinumerik')) return 'siemens';
    if (hay.includes('mitsubishi')) return 'mitsubishi';
    if (hay.includes('mazak') || hay.includes('mazatrol')) return 'mazak';
    if (hay.includes('syntec')) return 'syntec';
    if (hay.includes('brother') || hay.includes('speedio')) return 'brother';
    if (hay.includes('okuma') || hay.includes('osp')) return 'okuma';
    if (hay.includes('heidenhain')) return 'heidenhain';
    if (hay.includes('linuxcnc') || hay.includes('pathpilot')) return 'linuxcnc';
    if (hay.includes('hurco')) return 'hurco';
    return 'other';
  }

  _getMachineFileExtension(machine) {
    if (machine?.file_extension && typeof machine.file_extension === 'string' && machine.file_extension.startsWith('.')) {
      return machine.file_extension;
    }
    const fam = this._getDialectFamily(machine);
    if (fam === 'siemens') return '.mpf';
    if (fam === 'okuma') return '.min';
    if (fam === 'heidenhain') return '.h';
    if (fam === 'linuxcnc') return '.ngc';
    return '.nc';
  }

  _getActiveFileExtension() {
    return this._getMachineFileExtension(this._getActiveMachineProfile());
  }

  _syncDownloadGcodeButton() {
    if (!this.downloadGcodeBtnEl) return;
    const ext = this._getActiveFileExtension();
    const isToolSetup = this._selectedGcodeSetup === 'tool_setup';
    this.downloadGcodeBtnEl.textContent = `Download ${ext}`;
    this.downloadGcodeBtnEl.title = isToolSetup
      ? `Download one-time Tool Setup G-code (*_tool_setup${ext})`
      : `Download compiled G-code (${ext})`;
    const hasActiveNc = Boolean(this._getActiveGcodeString());
    this.downloadGcodeBtnEl.disabled = !hasActiveNc;
    if (this.mGcodeDownloadBtnEl) {
      this.mGcodeDownloadBtnEl.textContent = `⬇ ${ext}`;
      this.mGcodeDownloadBtnEl.disabled = !hasActiveNc;
    }
  }

  _formatWorkEnvelope(kin) {
    if (!kin || !kin.x_travel_mm || !kin.z_travel_mm) return null;
    const fmt = (v) => (Math.abs(v - Math.round(v)) < 0.05 ? String(Math.round(v)) : String(Number(v.toFixed(1))));
    if (kin.y_travel_mm > 0) {
      return `${fmt(kin.x_travel_mm)}×${fmt(kin.y_travel_mm)}×${fmt(kin.z_travel_mm)} mm`;
    }
    return `X${fmt(kin.x_travel_mm)}×Z${fmt(kin.z_travel_mm)} mm`;
  }

  _formatKinematicsChip(kin) {
    if (!kin || !kin.archetype) return null;
    const fmtLim = (axis, lim) =>
      Array.isArray(lim) && lim.length === 2 ? ` ${axis} ${lim[0]}°..${lim[1]}°` : '';
    switch (kin.archetype) {
      case 'trunnion_ac':
        return `AC Trunnion${fmtLim('A', kin.a_limits_deg)}`;
      case 'trunnion_bc':
        return `BC Trunnion${fmtLim('B', kin.b_limits_deg)}`;
      case 'head_table_bc':
        return `BC Head-Table${fmtLim('B', kin.b_limits_deg)}`;
      case 'integrex_mill_turn_bc':
      case 'mill_turn_bc':
        return `B/C Mill-Turn${fmtLim('B', kin.b_limits_deg)}`;
      case 'hmc_4axis_b': {
        const lim =
          Array.isArray(kin.b_limits_deg) && kin.b_limits_deg.length === 2
            ? `B ${kin.b_limits_deg[0]}..${kin.b_limits_deg[1]}°`
            : 'B 0..360°';
        return `4-Axis HMC (${lim})`;
      }
      case 'trunnion_ac_turn':
        return `AC Trunnion+Turn${fmtLim('A', kin.a_limits_deg)}`;
      default:
        return null;
    }
  }

  _setMachinePickerOpen(open) {
    this.machinePickerEl.classList.toggle('is-open', open);
    this.machinePickerBtnEl.setAttribute('aria-expanded', open ? 'true' : 'false');
    if (this._uiMode === 'mobile' && this.mMachineBackdropEl && this.mMachineSlotEl) {
      if (open) {
        if (this.machinePopoverEl.parentElement !== this.mMachineSlotEl) {
          this.mMachineSlotEl.appendChild(this.machinePopoverEl);
        }
        this.mMachineBackdropEl.classList.add('is-open');
        this._machineDialectFilter = 'all';
        this._pickerPreviewFlavor = null;
        this._machineFocusIndex = -1;
        this.machineSearchEl.value = '';
        this.machinePopoverEl.classList.remove('align-left');
        this._renderMachinePopoverList('');
      } else {
        this.mMachineBackdropEl.classList.remove('is-open');
        if (this.machinePopoverEl.parentElement !== this.machinePickerEl) {
          this.machinePickerEl.appendChild(this.machinePopoverEl);
        }
      }
      return;
    }
    // Ensure popover is back in desktop host if previously opened on mobile
    if (this.mMachineBackdropEl) {
      this.mMachineBackdropEl.classList.remove('is-open');
    }
    if (this.machinePopoverEl.parentElement !== this.machinePickerEl) {
      this.machinePickerEl.appendChild(this.machinePopoverEl);
    }
    if (open) {
      this._machineDialectFilter = 'all';
      this._pickerPreviewFlavor = null;
      this._machineFocusIndex = -1;
      this.machineSearchEl.value = '';
      // Align popover to left edge of picker (now beside machine type on the left),
      // falling back to right-aligned only if left-aligned would overflow the right edge.
      const rect = this.machinePickerEl.getBoundingClientRect();
      const popWidth = Math.min(460, window.innerWidth - 24);
      const fitsLeftAligned = rect.left + popWidth <= window.innerWidth - 12;
      const clipsLeft = rect.right - popWidth < 12;
      this.machinePopoverEl.classList.toggle('align-left', fitsLeftAligned || clipsLeft);
      this._renderMachinePopoverList('');
      requestAnimationFrame(() => this.machineSearchEl.focus());
    }
  }

  _setMachineFocusIndex(idx, { scroll = true } = {}) {
    const items = this.machinePopoverListEl.querySelectorAll('.machine-item');
    if (items.length === 0) {
      this._machineFocusIndex = -1;
      return;
    }
    const clamped = ((idx % items.length) + items.length) % items.length;
    this._machineFocusIndex = clamped;
    items.forEach((el, i) => {
      el.classList.toggle('is-focused', i === clamped);
    });
    if (scroll) {
      items[clamped].scrollIntoView({ block: 'nearest' });
    }
  }

  _moveMachineFocus(delta) {
    const items = this.machinePopoverListEl.querySelectorAll('.machine-item');
    if (items.length === 0) return;
    if (this._machineFocusIndex < 0) {
      this._setMachineFocusIndex(delta > 0 ? 0 : items.length - 1, { scroll: true });
    } else {
      this._setMachineFocusIndex(this._machineFocusIndex + delta, { scroll: true });
    }
  }

  _selectMachineFromPicker(id, targetFlavor) {
    const activeFlavor = this.programCtx.flavor || 'mill_3axis';
    if (!targetFlavor || targetFlavor === activeFlavor) {
      this._controller = id;
      this.controllerSelectEl.value = id;
      this._renderMachinePickerButton();
      this._syncPostModeToggles?.();
      this._setMachinePickerOpen(false);
      this._persistActiveFileMeta();
      this.compileNow();
      return;
    }
    // Cross-flavor catalog selection: safely load a matching flavor example/template on the chosen machine
    this._setMachinePickerOpen(false);
    this._controller = id;
    // The replaced program stays one undo away (Ctrl+Z).
    const matchEx = this.examples.find((ex) => ex.flavor === targetFlavor);
    if (matchEx) {
      this.loadExample(matchEx.id, { keepHistory: true });
    } else {
      if (this.exampleSelectEl) this.exampleSelectEl.value = '';
      this.setSource(NEW_TEMPLATES[targetFlavor] || NEW_TEMPLATES.mill_3axis, { compile: true, keepHistory: true });
    }
  }

  _renderMachinePickerButton() {
    const active = this._getActiveMachineProfile();
    if (!active) return;
    this.machinePickerLabelEl.textContent = active.name || active.model || active.id;
    const certMeta = formatMachineCertTooltip(active);
    if (this.machinePickerCertEl) {
      this.machinePickerCertEl.dataset.tier = certMeta.tier;
      this.machinePickerCertEl.setAttribute('aria-label', certMeta.tooltip);
      this.machinePickerCertEl.title = certMeta.tooltip;
      this.machinePickerCertEl.innerHTML = certMeta.isVerified
        ? '<svg width="13" height="13" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M3.2 8.4l3.1 3.1 6.5-6.8"/></svg>'
        : '<svg width="13" height="13" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="8" cy="8" r="5.5"/><path d="M5.6 8.2l1.7 1.7 3.2-3.4"/></svg>';
    }
    this.machinePickerBtnEl.title = `${active.manufacturer ? `${active.manufacturer} ` : ''}${active.model || active.name || active.id} (${active.controller_display || active.id}) · ${certMeta.tooltip}`;
    this._syncDownloadGcodeButton();
    this._syncMobileChrome();
  }

  _renderMachinePopoverList(query) {
    const activeFlavor = this.programCtx.flavor || 'mill_3axis';
    const targetFlavor = this._pickerPreviewFlavor || activeFlavor;
    const isPreviewingOtherFlavor = targetFlavor !== activeFlavor;
    const list = this._getMachinesForFlavor(targetFlavor);
    const flavorMeta = FLAVOR_META.find((f) => f.id === targetFlavor) || FLAVOR_META[0];
    const flavorLabel = flavorMeta.fullLabel;

    // 1. Render compact 4-flavor catalog strip with live machine counts
    if (this.machineFlavorStripEl) {
      this.machineFlavorStripEl.innerHTML = FLAVOR_META.map((fm) => {
        const count = this._getMachinesForFlavor(fm.id).length;
        const isSelected = fm.id === targetFlavor;
        const isCurrentProg = fm.id === activeFlavor;
        return `<button type="button" class="machine-flavor-tab${isSelected ? ' active' : ''}${isCurrentProg ? ' is-current-program' : ''}" role="tab" aria-selected="${isSelected}" data-flavor-tab="${fm.id}" title="${escapeHtml(fm.fullLabel)} (${count} machines)">${escapeHtml(fm.shortLabel)} <span class="machine-flavor-count">${count}</span></button>`;
      }).join('');
    }

    // 2. Compute dynamic controller dialect counts for targetFlavor
    const dialectCounts = new Map();
    for (const m of list) {
      const fam = this._getDialectFamily(m);
      dialectCounts.set(fam, (dialectCounts.get(fam) || 0) + 1);
    }
    if (this._machineDialectFilter !== 'all' && !dialectCounts.has(this._machineDialectFilter)) {
      this._machineDialectFilter = 'all';
    }
    if (this.machineDialectPillsEl) {
      const pills = [
        `<button type="button" class="dialect-pill${this._machineDialectFilter === 'all' ? ' active' : ''}" data-dialect-filter="all">All <span class="dialect-pill-count">${list.length}</span></button>`,
      ];
      for (const fam of DIALECT_ORDER) {
        const cnt = dialectCounts.get(fam);
        if (!cnt) continue;
        const isSel = this._machineDialectFilter === fam;
        pills.push(
          `<button type="button" class="dialect-pill${isSel ? ' active' : ''}" data-dialect-filter="${fam}">${escapeHtml(DIALECT_LABELS[fam] || fam)} <span class="dialect-pill-count">${cnt}</span></button>`
        );
      }
      this.machineDialectPillsEl.innerHTML = pills.join('');
    }

    // 3. Cross-flavor preview notice
    if (this.machinePreviewNoticeEl) {
      if (isPreviewingOtherFlavor) {
        this.machinePreviewNoticeEl.style.display = 'block';
        this.machinePreviewNoticeEl.textContent = `Previewing ${flavorLabel} catalog — select a machine to load a ${flavorMeta.shortLabel} example on it.`;
      } else {
        this.machinePreviewNoticeEl.style.display = 'none';
      }
    }

    // 4. Filter by dialect pill + search query
    const q = (query || '').trim().toLowerCase();
    const matched = list.filter((m) => {
      if (this._machineDialectFilter !== 'all' && this._getDialectFamily(m) !== this._machineDialectFilter) {
        return false;
      }
      if (!q) return true;
      const hay = [
        m.id,
        m.name,
        m.manufacturer,
        m.model,
        m.controller_display,
        m.dialect,
        this._getDialectFamily(m),
        this._getMachineFileExtension(m),
        m.summary,
        m.kinematics?.taper,
        m.kinematics?.archetype,
        m.options?.work_plane_code,
        m.options?.rtcp_code,
        m.options?.tsc_on_mcode,
        m.options?.smoothing_on,
      ]
        .filter(Boolean)
        .join(' ')
        .toLowerCase();
      return hay.includes(q);
    });

    const isFiltered = Boolean(q) || this._machineDialectFilter !== 'all';
    this.machinePopoverHeadingEl.textContent = `${flavorLabel} Machines`;
    this.machinePopoverCountEl.textContent = isFiltered
      ? `${matched.length} of ${list.length} matching`
      : `${list.length} verified`;

    if (matched.length === 0) {
      this._machineFocusIndex = -1;
      const filterDesc = [
        this._machineDialectFilter !== 'all' ? DIALECT_LABELS[this._machineDialectFilter] : '',
        q ? `"${query.trim()}"` : '',
      ]
        .filter(Boolean)
        .join(' · ');
      this.machinePopoverListEl.innerHTML = `<div class="machine-empty">No ${escapeHtml(flavorLabel)} machines match ${escapeHtml(filterDesc)}.</div>`;
      return;
    }

    // 5. Group by OEM manufacturer (active machine's OEM first, then alphabetical)
    const groups = new Map();
    for (const m of matched) {
      const oem = m.manufacturer || 'Standard';
      if (!groups.has(oem)) groups.set(oem, []);
      groups.get(oem).push(m);
    }
    const activeId = isPreviewingOtherFlavor ? null : this._getEffectiveController();
    const activeMachine = activeId ? matched.find((m) => m.id === activeId) : null;
    const activeOem = activeMachine?.manufacturer || null;
    const sortedOems = Array.from(groups.keys()).sort((a, b) => {
      if (activeOem && a === activeOem) return -1;
      if (activeOem && b === activeOem) return 1;
      if (a === 'Standard') return 1;
      if (b === 'Standard') return -1;
      return a.localeCompare(b);
    });

    const html = [];
    let flatIndex = 0;
    let activeFlatIndex = -1;
    for (const oem of sortedOems) {
      const items = groups.get(oem);
      html.push(
        `<div class="machine-oem-group"><span class="machine-oem-name">${escapeHtml(oem)}</span><span class="machine-oem-count">${items.length}</span></div>`
      );
      for (const m of items) {
        const isActive = Boolean(activeId) && m.id === activeId;
        if (isActive) activeFlatIndex = flatIndex;
        const ext = this._getMachineFileExtension(m);
        const chips = [];
        if (m.controller_display) {
          chips.push({ text: m.controller_display, cls: 'is-ctrl' });
        }
        const env = this._formatWorkEnvelope(m.kinematics);
        if (env) chips.push({ text: env, cls: '' });
        const kinChip = this._formatKinematicsChip(m.kinematics);
        if (kinChip) chips.push({ text: kinChip, cls: 'is-kin' });
        const spindleParts = [];
        if (m.kinematics?.max_spindle_rpm) spindleParts.push(`${m.kinematics.max_spindle_rpm.toLocaleString()} RPM`);
        if (m.kinematics?.taper) spindleParts.push(m.kinematics.taper);
        if (spindleParts.length > 0) chips.push({ text: spindleParts.join(' · '), cls: '' });
        if (m.kinematics?.tool_capacity) {
          const capLabel = m.flavor === 'lathe' ? `${m.kinematics.tool_capacity}-st Turret` : `${m.kinematics.tool_capacity} ATC`;
          chips.push({ text: capLabel, cls: '' });
        }
        if (m.kinematics?.chuck_size_mm) {
          chips.push({ text: `${Math.round(m.kinematics.chuck_size_mm)}mm Chuck`, cls: '' });
        }
        const codePair = [m.options?.work_plane_code, m.options?.rtcp_code].filter(Boolean).join('/');
        if (codePair) chips.push({ text: codePair, cls: 'is-code' });
        if (m.options?.tsc_on_mcode) chips.push({ text: `${m.options.tsc_on_mcode} TSC`, cls: 'is-code' });
        if (m.kinematics?.has_sub_spindle) chips.push({ text: 'Sub-Spindle', cls: 'is-kin' });

        const tier = m.certification || 'spec_verified';
        const certLabel = m.certification_label || 'Spec-Verified';
        const extBadge = ext !== '.nc' ? `<span class="machine-ext-pill" data-ext="${escapeHtml(ext)}">${escapeHtml(ext)}</span>` : '';
        html.push(`
          <button type="button" class="machine-item${isActive ? ' active' : ''}" role="option" aria-selected="${isActive}" data-machine-id="${escapeHtml(m.id)}" data-machine-flavor="${escapeHtml(m.flavor || targetFlavor)}">
            <div class="machine-item-top">
              <span class="machine-item-name">${isActive ? '&#10003; ' : ''}${escapeHtml(m.model || m.name)}</span>
              <span class="machine-item-badges">
                ${extBadge}
                <span class="cert-pill" data-tier="${escapeHtml(tier)}">${escapeHtml(certLabel)}</span>
              </span>
            </div>
            <div class="machine-item-chips">${chips.map((c) => `<span class="machine-spec-chip${c.cls ? ` ${c.cls}` : ''}">${escapeHtml(c.text)}</span>`).join('')}</div>
          </button>
        `);
        flatIndex++;
      }
    }
    this.machinePopoverListEl.innerHTML = html.join('');

    // Initialize keyboard focus highlight
    const nextIdx =
      this._machineFocusIndex >= 0 && this._machineFocusIndex < flatIndex
        ? this._machineFocusIndex
        : activeFlatIndex >= 0
          ? activeFlatIndex
          : 0;
    this._setMachineFocusIndex(nextIdx, { scroll: false });
  }

  _syncControllerDropdown() {
    const flavor = this.programCtx.flavor || 'mill_3axis';
    const list = this._getMachinesForFlavor(flavor);
    const current = this._controller;

    this.controllerSelectEl.innerHTML = list
      .map((c) => `<option value="${escapeHtml(c.id)}">${escapeHtml(c.name || c.label || c.id)}</option>`)
      .join('');

    if (current && list.some((c) => c.id === current)) {
      this.controllerSelectEl.value = current;
    } else {
      const def = list.find((c) => c.default) || list[0];
      if (def) {
        this._controller = def.id;
        this.controllerSelectEl.value = def.id;
      }
    }
    this._renderMachinePickerButton();
    if (this.machinePickerEl?.classList.contains('is-open')) {
      this._renderMachinePopoverList(this.machineSearchEl?.value || '');
    }
  }

  _getEffectiveController() {
    if (this._controller) return this._controller;
    const flavor = this.programCtx.flavor || 'mill_3axis';
    if (flavor === 'lathe') return 'syntec_22ta';
    if (flavor === 'mill_5axis') return 'fanuc_5axis';
    if (flavor === 'mill_turn') return 'mazak_integrex_i200st';
    return 'mitsubishi_m80';
  }

  _scheduleCompile() {
    clearTimeout(this._debounceTimer);
    clearTimeout(this._upgradeTimer);
    this._upgradeTimer = null;
    this._setCompileState('pending');
    this._debounceTimer = setTimeout(() => {
      this._debounceTimer = null;
      this.compileNow({ interactive: true });
    }, this._typingDebounceMs);
  }

  _setCompileState(state) {
    this._compileState = state;
    if (this.rootEl) {
      this.rootEl.dataset.compileState = state;
    }
    if (state === 'pending') {
      this._setStatus('Pending…', 'is-pending');
    } else if (state === 'compiling') {
      const label =
        this._backend === 'wasm' && ClearNCWasm.isUsingWorker()
          ? 'Compiling in background…'
          : 'Compiling…';
      this._setStatus(label, 'is-compiling');
    }
  }

  _setStatus(text, cls) {
    this._statusText = text || 'Ready';
    this._statusCls = cls || '';
    if (this.statusTextEl) {
      this.statusTextEl.textContent = this._statusText;
    }
    if (this.statusPillEl) {
      this.statusPillEl.className = `status-pill ${this._statusCls}`.trim();
    }
    this._updateUnifiedStatusPill();
    this._syncMobileChrome();
  }

  /* ===== LAZY PANEL RENDERING & LIGHTWEIGHT TAB BADGES ===== */

  _isRightPaneVisible() {
    if (this._uiMode === 'mobile') {
      return Boolean(this._mobileSubsheet) || this._mobileTab === '3d' || this._mobileTab === 'gcode';
    }
    return this._layout !== 'code';
  }

  _markAllPanelsDirty() {
    this._dirtyPanels.visualize = true;
    this._dirtyPanels.timeline = true;
    this._dirtyPanels.health = true;
    this._dirtyPanels.gcode = true;
    this._dirtyPanels.diagnostics = true;
  }

  _markPanelDirty(tabName) {
    if (Object.prototype.hasOwnProperty.call(this._dirtyPanels, tabName)) {
      this._dirtyPanels[tabName] = true;
    }
  }

  _flushPanel(tabName) {
    if (!this._dirtyPanels[tabName]) return false;
    this._dirtyPanels[tabName] = false;
    if (tabName === 'visualize') {
      if (this.visualizer) {
        const gv = this.lastCompile?.gcode_verification || null;
        const preservePosition = Boolean(this._preserveVizPosOnNextFlush);
        this._preserveVizPosOnNextFlush = false;
        const preserveResolution = Boolean(this._preserveVizResOnNextFlush);
        this._preserveVizResOnNextFlush = false;
        const preserveExactSession = Boolean(
          this._lastAppliedCompileSeq > 0 &&
          (this._exactSessionCompileSeq === this._lastAppliedCompileSeq ||
            (this._exactSessionStartedSeq === this._lastAppliedCompileSeq && !this._exactSessionFailed))
        );
        this.visualizer.setSimulation(this.lastSimulation, {
          preservePosition,
          preserveResolution,
          preserveExactSession,
          gouges: this._lastGouges,
          diagnostics: this._lastDiagnostics,
          gcodeSimulation: gv?.gcode_simulation || null,
          gcodeCompare: gv?.compare || null,
          gcodeVerification: gv,
          gcodeText: this.lastCompile?.gcode || null,
          ownerKey: this._activeFileOwnerKey || null,
        });
        if (this._pendingVisualizerJump) {
          const pending = this._pendingVisualizerJump;
          this._pendingVisualizerJump = null;
          if (pending.type === 'step') {
            this.visualizer.jumpToStep(pending.setupIndex, pending.stepIndex);
            if (typeof this.visualizer.setFocusedOperation === 'function') {
              this.visualizer.setFocusedOperation({
                setupIndex: pending.setupIndex,
                stepIndex: pending.stepIndex,
                line: pending.focusOpLine > 0 ? pending.focusOpLine : null,
              });
            }
          } else if (pending.type === 'ref_axis') {
            this.visualizer.focusReferencingAxis(pending.setupIndex, pending.axis, {
              expandCard: true,
              animateCamera: true,
            });
          } else if (pending.type === 'diag' && pending.diag) {
            this.visualizer.focusDiagnostic(pending.diag);
          }
        }
        this._syncVisualizerHierarchyChrome();
      }
    } else if (tabName === 'timeline') {
      this._renderTimeline();
    } else if (tabName === 'health') {
      this._renderHealth(this.lastCompile?.process_health || null);
    } else if (tabName === 'gcode') {
      this._renderGcode();
    } else if (tabName === 'diagnostics') {
      this._renderDiagnostics(this._lastDiagnostics);
    }
    return true;
  }

  _flushActivePanel() {
    if (!this._isRightPaneVisible()) return false;
    return this._flushPanel(this._activeTab);
  }

  _renderOrMarkDirty(tabName) {
    this._markPanelDirty(tabName);
    if (this._isRightPaneVisible() && this._activeTab === tabName) {
      this._flushPanel(tabName);
    }
  }

  _updateAllTabBadges(sim, gougeCount, diags, healthReport) {
    this._updateVisualizeBadge(sim, gougeCount);
    this._updateTimelineBadge();
    this._updateHealthBadge(healthReport);
    this._updateGcodeBadge();
    this._updateDiagnosticsBadge(diags);
    this._syncMobileChrome();
  }

  _updateTimelineBadge() {
    const badgeEl = this.shadowRoot.querySelector('[data-badge="timeline"]');
    if (!badgeEl) return;
    const setupsFromServer = this.lastValidate?.setups || [];
    const setupsFromClient = this.programCtx.setups || [];
    const setups = setupsFromServer.length > 0 ? setupsFromServer : setupsFromClient;
    let totalSteps = 0;
    for (const su of setups) totalSteps += (su.steps || []).length;
    badgeEl.textContent = String(totalSteps);
  }

  _updateHealthBadge(report) {
    const badgeEl = this.shadowRoot.querySelector('[data-badge="health"]');
    updateHealthTabBadge(badgeEl, report);
  }

  _updateGcodeBadge() {
    this._syncDownloadGcodeButton();
    const badgeEl = this.shadowRoot.querySelector('[data-badge="gcode"]');
    const gc = this.lastCompile?.gcode;
    const gv = this.lastCompile?.gcode_verification || null;
    if (this.downloadGcodeBtnEl) {
      this.downloadGcodeBtnEl.disabled = !this._getActiveGcodeString();
    }
    if (!badgeEl) return;
    if (!gc) {
      if (this._lastCompileError) {
        badgeEl.textContent = 'ERR';
        badgeEl.className = 'tab-badge has-errors';
      } else {
        badgeEl.textContent = '—';
        badgeEl.className = 'tab-badge';
      }
      return;
    }
    const ncText = this._getActiveGcodeString();
    let lineCount = ncText.length > 0 ? 1 : 0;
    for (let i = 0; i < ncText.length; i++) {
      if (ncText.charCodeAt(i) === 10) lineCount++;
    }
    const certFailed = Boolean(this.lastCertification && this.lastCertification.status === 'failed');
    const certFailCount = certFailed ? (this.lastCertification?.failures?.length || 1) : 0;
    badgeEl.className = 'tab-badge';
    if ((gv && !gv.ok) || certFailed) {
      const totalErr = (gv && !gv.ok ? (gv.error_count || 1) : 0) + certFailCount;
      badgeEl.textContent = `${totalErr} ERR`;
      badgeEl.classList.add('has-errors');
    } else if (gv && gv.ok) {
      badgeEl.textContent = `${lineCount}L ✓`;
      badgeEl.classList.add('is-clean');
    } else {
      badgeEl.textContent = `${lineCount}L`;
    }
  }

  _updateDiagnosticsBadge(diags = []) {
    const badgeEl = this.shadowRoot.querySelector('[data-badge="diagnostics"]');
    if (!badgeEl) return;
    const certFailCount =
      this.lastCertification?.status === 'failed'
        ? (this.lastCertification.failures?.length || 1)
        : 0;
    const errCount = diags.filter((d) => d.severity === 'error').length + certFailCount;
    const warnCount = diags.filter((d) => d.severity === 'warning').length;
    badgeEl.textContent = String(diags.length + certFailCount);
    badgeEl.className = 'tab-badge';
    if (errCount > 0) badgeEl.classList.add('has-errors');
    else if (warnCount > 0) badgeEl.classList.add('has-warnings');
    else badgeEl.classList.add('is-clean');
  }

  _switchTab(tabName) {
    this._activeTab = tabName;
    if (this.paneRightEl) {
      this.paneRightEl.dataset.activeTab = tabName;
    }
    this.shadowRoot.querySelectorAll('.tab-btn').forEach((b) => {
      const isActive = b.dataset.tab === tabName;
      b.classList.toggle('active', isActive);
      b.setAttribute('aria-selected', isActive ? 'true' : 'false');
    });
    this.shadowRoot.querySelectorAll('.tab-pane').forEach((p) => {
      p.classList.toggle('active', p.dataset.pane === tabName);
    });
    if (tabName === 'gcode' && this._activeSimGcodeLine?.line > 0) {
      const gc = this.lastCompile?.gcode;
      const pk = this._activeSimGcodeLine.programKey;
      if (gc && typeof gc === 'object' && pk && Object.prototype.hasOwnProperty.call(gc, pk) && this._selectedGcodeSetup !== pk) {
        this._selectedGcodeSetup = pk;
        this._markPanelDirty('gcode');
      }
    }
    if (this._isRightPaneVisible()) {
      this._flushPanel(tabName);
    }
    if (tabName === 'gcode' && this._activeSimGcodeLine?.line > 0) {
      requestAnimationFrame(() => {
        this._syncActiveGcodeLineHighlight({ scroll: true, playing: false, forceScroll: true });
      });
    }
    if (tabName === 'visualize' && this.visualizer) {
      requestAnimationFrame(() => this.visualizer.resize());
    }
  }

  /* ===== STEPS TIMELINE & BIDIRECTIONAL TRACEABILITY ===== */

  _renderTimeline() {
    this._dirtyPanels.timeline = false;
    const entries = this.lastCompile?.source_map?.entries || [];
    const setupsFromServer = this.lastValidate?.setups || [];
    const setupsFromClient = this.programCtx.setups || [];
    const motionSetups = this.lastCompile?.motion_plan?.setups || [];

    // Build unified setup list
    const setups = setupsFromServer.length > 0 ? setupsFromServer : setupsFromClient;
    let totalSteps = 0;
    for (const su of setups) totalSteps += (su.steps || []).length;

    const toolsCount =
      this.lastCompile?.motion_plan?.tools_used?.length ??
      this.programCtx.tools.length;

    const sr = this.shadowRoot;
    sr.querySelector('[data-kpi="cycle"]').textContent = formatCycleTime(
      this.lastCompile?.estimated_cycle_seconds
    );
    sr.querySelector('[data-kpi="setups"]').textContent = String(setups.length);
    sr.querySelector('[data-kpi="steps"]').textContent = String(totalSteps);
    const opt = this.lastOptimization;
    const toolsEl = sr.querySelector('[data-kpi="tools"]');
    if (opt && opt.tool_changes_after != null) {
      toolsEl.textContent =
        opt.tool_changes_saved > 0
          ? `${toolsCount} (${opt.tool_changes_before}→${opt.tool_changes_after})`
          : `${toolsCount} (${opt.tool_changes_after} chg)`;
    } else {
      toolsEl.textContent = String(toolsCount);
    }
    sr.querySelector('[data-badge="timeline"]').textContent = String(totalSteps);

    if (setups.length === 0) {
      this.timelineListEl.innerHTML =
        '<div class="empty-state">No setups parsed yet. Add a <code>setup "Setup 1" { ... }</code> block to see the step timeline.</div>';
      return;
    }

    const totalCycleS = this.lastCompile?.estimated_cycle_seconds || 0;
    const simSetups = this.lastSimulation?.setups || [];
    const healthOpsAll = this.lastCompile?.process_health?.ops || [];

    const computeStepOverrideEnvelope = (setupIndex, stepIndex) => {
      const matched = healthOpsAll.filter(
        (o) => o && o.setup_index === setupIndex && o.step_index === stepIndex && o.override_envelope
      );
      if (matched.length === 0) return null;
      let gov = matched[0];
      let govScore = -1;
      for (const o of matched) {
        const sc = (o.override_envelope.locked_100 ? 1000 : 0) + (o.stress_utilization_pct || 0) + (o.overall_status === 'risk' ? 500 : o.overall_status === 'caution' ? 100 : 0);
        if (sc > govScore) {
          govScore = sc;
          gov = o;
        }
      }
      const base = gov.override_envelope;
      const locked100 = matched.some((o) => o.override_envelope.locked_100);
      const feedMin = locked100 ? 100 : Math.max(...matched.map((o) => o.override_envelope.feed_min_pct));
      const feedMax = locked100 ? 100 : Math.max(feedMin, Math.min(...matched.map((o) => o.override_envelope.feed_max_pct)));
      const feedSafer = locked100 ? 100 : Math.max(feedMin, Math.min(feedMax, Math.min(...matched.map((o) => o.override_envelope.feed_safer_pct))));
      const spMin = locked100 ? 100 : Math.max(...matched.map((o) => o.override_envelope.spindle_min_pct));
      const spMax = locked100 ? 100 : Math.max(spMin, Math.min(...matched.map((o) => o.override_envelope.spindle_max_pct)));
      const spSafer = locked100 ? 100 : Math.max(spMin, Math.min(spMax, Math.max(...matched.map((o) => o.override_envelope.spindle_safer_pct))));
      return {
        ...base,
        gov_tool: gov.tool_name,
        gov_op: gov.op_kind,
        locked_100: locked100,
        rapid_prove_out_pct: Math.min(...matched.map((o) => o.override_envelope.rapid_prove_out_pct)),
        rapid_max_pct: Math.min(...matched.map((o) => o.override_envelope.rapid_max_pct)),
        feed_min_pct: feedMin,
        feed_safer_pct: feedSafer,
        feed_max_pct: feedMax,
        spindle_min_pct: spMin,
        spindle_safer_pct: spSafer,
        spindle_max_pct: spMax,
        forbid_joint_spindle_drop: matched.some((o) => o.override_envelope.forbid_joint_spindle_drop),
      };
    };

    const evaluateLiveOverride = (env, rapidPct, feedPct, spindlePct) => {
      const fScale = feedPct / 100;
      const sScale = Math.max(0.1, spindlePct / 100);
      const ratio = fScale / sScale;
      const rpm = Math.round(env.base_rpm * sScale);
      const vc = env.base_vc_m_min * sScale;
      const feed = env.base_feed_mm_min * fScale;
      const fz = env.base_fz_mm * ratio;
      const bueFloor = env.bue_floor_vc_m_min;
      const bueHit = bueFloor != null && vc < bueFloor - 0.1;
      const jointTrap = env.forbid_joint_spindle_drop && feedPct < 95 && spindlePct < 95 && Math.abs(ratio - 1.0) <= 0.12;
      const mc = Number.isFinite(env.kienzle_mc) ? env.kienzle_mc : 0.24;
      const kienzleScale = Math.pow(Math.max(0.2, ratio), Math.max(0.5, 1.0 - mc)) * (bueHit ? 1.38 : 1.0);
      const estForceN = env.base_force_n != null ? Math.round(env.base_force_n * kienzleScale) : null;
      const estStressPct = env.base_stress_pct != null ? Math.round(env.base_stress_pct * kienzleScale * 10) / 10 : null;

      const dangers = [];
      const cautions = [];
      if (env.locked_100 && (feedPct !== 100 || spindlePct !== 100)) {
        dangers.push('Synchronized tap/thread — Feed & Spindle MUST stay 100%');
      }
      if (bueHit) {
        dangers.push(
          jointTrap
            ? `BUE cold-weld zone (Vc ${vc.toFixed(1)} < ${bueFloor.toFixed(0)} m/min) + joint drop keeps chip load ${(ratio * 100).toFixed(0)}%`
            : `BUE cold-weld zone (Vc ${vc.toFixed(1)} < ${bueFloor.toFixed(0)} m/min)`
        );
      }
      if (estStressPct != null && estStressPct > 100.0) {
        dangers.push(`Flute-core stress ${estStressPct.toFixed(0)}% exceeds 100% limit — snap risk`);
      }
      if (rpm > env.max_rpm + 1) {
        dangers.push(`Exceeds machine max speed (${rpm} > ${env.max_rpm} rpm)`);
      }
      if (!env.locked_100 && spindlePct < env.spindle_min_pct && !bueHit) {
        dangers.push(`Spindle ${spindlePct}% below safe min (${env.spindle_min_pct}%)`);
      }
      if (!env.locked_100 && feedPct > env.feed_max_pct && (estStressPct == null || estStressPct <= 100.0)) {
        dangers.push(`Feed ${feedPct}% exceeds safe max (${env.feed_max_pct}%)`);
      }
      if (dangers.length === 0) {
        if (!env.locked_100 && (feedPct < env.feed_min_pct || (env.forbid_joint_spindle_drop && fz < env.fz_opt_min_mm * 0.90))) {
          cautions.push(`Chip load ${fz.toFixed(4)} below rubbing floor — work-hardening risk`);
        }
        if (estStressPct != null && estStressPct > 85.0) {
          cautions.push(`Elevated flute stress (${estStressPct.toFixed(0)}%) — lower Feed to ${env.feed_safer_pct}%`);
        }
        if (!env.locked_100 && spindlePct > env.spindle_max_pct) {
          cautions.push(`Spindle ${spindlePct}% above optimal Vc window — faster wear`);
        }
        if (rapidPct === 100) {
          cautions.push('Rapid 100%: use 25% on first prove-out approach');
        }
      }
      const level = dangers.length > 0 ? 'danger' : cautions.length > 0 ? 'caution' : 'safe';
      const label = level === 'danger' ? 'DANGER — DO NOT RUN' : level === 'caution' ? 'CAUTION' : 'SAFE';
      const reason = dangers[0] || cautions[0] || `Inside validated physics window (${env.gov_tool})`;
      return { level, label, reason, rpm, vc, feed, fz, estForceN, estStressPct };
    };

    const stepEnvByKey = new Map();

    const refAxisShort = (ax) => {
      const k = String(ax || '').toLowerCase();
      if (k === 'rot') return 'θ';
      if (k === 'z') return 'Z0';
      if (k === 'x') return 'X0';
      if (k === 'y') return 'Y0';
      return k ? `${k.toUpperCase()}0` : 'REF';
    };

    // Build 4-level timeline model: Setup -> [Stage] -> Step -> Operations
    const allGroupKeys = [];
    const allStepKeys = [];
    let totalOpsCount = 0;

    // Prefer authoritative backend cycle_breakdown when present (1:1 reconciled with estimated_cycle_seconds)
    const backendCycleSetups = new Map();
    const cb = this.lastCompile?.cycle_breakdown;
    if (cb && Array.isArray(cb.setups)) {
      for (const csu of cb.setups) {
        if (!csu) continue;
        const sIdx = Number(csu.setup_index || 0);
        const stepMap = new Map();
        for (const cst of csu.steps || []) {
          if (!cst) continue;
          const stIdx = Number(cst.step_index || 0);
          const opByIndex = new Map();
          const opList = Array.isArray(cst.ops) ? cst.ops : [];
          for (const cop of opList) {
            if (!cop) continue;
            const oi = Number(cop.op_index || 0);
            const sec = Number(cop.seconds);
            if (oi > 0 && Number.isFinite(sec) && sec > 0) {
              opByIndex.set(oi, sec);
            }
          }
          stepMap.set(stIdx, {
            total_seconds: Number(cst.total_seconds),
            ops: opList,
            opByIndex,
          });
        }
        backendCycleSetups.set(sIdx, {
          total_seconds: Number(csu.total_seconds),
          steps: stepMap,
        });
      }
    }

    const healthOpCycleByKey = new Map();
    const healthOpCycleByLine = new Map();
    for (const hop of this.lastCompile?.process_health?.ops || []) {
      const sec = Number(hop?.est_cycle_s);
      if (!Number.isFinite(sec) || sec <= 0) continue;
      const sIdx = Number(hop.setup_index || 0);
      const stIdx = Number(hop.step_index || 0);
      const ln = Number(hop.source_line || 0);
      if (ln > 0) {
        healthOpCycleByKey.set(`${sIdx}:${stIdx}:${ln}`, sec);
        if (!healthOpCycleByLine.has(`${sIdx}:${ln}`)) {
          healthOpCycleByLine.set(`${sIdx}:${ln}`, sec);
        }
      }
    }

    const buildOpRowsForStep = (setupIndex, stepIndex, stOps, stepMoves, trace, timing = null) => {
      // Index gcode line ranges per source_line from motion moves belonging to this step
      const gcRangeBySrcLine = new Map();
      for (const mv of stepMoves || []) {
        const ln = Number(mv?.source_line || 0);
        const gcLn = Number(mv?.gcode_line || 0);
        if (ln > 0 && gcLn > 0) {
          const cur = gcRangeBySrcLine.get(ln);
          if (!cur) gcRangeBySrcLine.set(ln, { start: gcLn, end: gcLn });
          else {
            if (gcLn < cur.start) cur.start = gcLn;
            if (gcLn > cur.end) cur.end = gcLn;
          }
        }
      }

      const resolveOpCycleSec = (ln, opIdx = -1, opSeq = 0, opKind = '', opTool = '') => {
        const bStep = backendCycleSetups.get(setupIndex)?.steps?.get(stepIndex);
        if (bStep) {
          if (opSeq > 0) {
            const bySeq = bStep.opByIndex.get(opSeq);
            if (Number.isFinite(bySeq) && bySeq > 0) return bySeq;
          }
          if (opIdx >= 0 && bStep.ops[opIdx]) {
            const s = Number(bStep.ops[opIdx].seconds);
            if (Number.isFinite(s) && s > 0) return s;
          }
          if (opKind) {
            const matched = bStep.ops.find(
              (o) =>
                o &&
                o.kind === opKind &&
                (!opTool || !o.tool || o.tool === opTool) &&
                Number.isFinite(Number(o.seconds)) &&
                Number(o.seconds) > 0
            );
            if (matched) return Number(matched.seconds);
          }
        }
        if (!ln || ln <= 0) return null;
        const fromStepPlan = timing?.byStepOpLine?.get(`${stepIndex}:${ln}`);
        if (Number.isFinite(fromStepPlan) && fromStepPlan > 0) return fromStepPlan;
        const fromPlan = timing?.byOpLine?.get(ln);
        if (Number.isFinite(fromPlan) && fromPlan > 0) return fromPlan;
        const fromHealth =
          healthOpCycleByKey.get(`${setupIndex}:${stepIndex}:${ln}`) ??
          healthOpCycleByLine.get(`${setupIndex}:${ln}`);
        return Number.isFinite(fromHealth) && fromHealth > 0 ? fromHealth : null;
      };

      if (Array.isArray(stOps) && stOps.length > 0) {
        return stOps.map((op, opIdx) => {
          const ln = Number(op.line || 0);
          const gc = ln > 0 ? gcRangeBySrcLine.get(ln) : null;
          const kindStr = op.kind || op.op_kind || 'op';
          const toolStr = op.tool || op.tool_name || '';
          return {
            opSeq: opIdx + 1,
            opCode: formatOpCode(setupIndex, stepIndex, opIdx + 1),
            kind: kindStr,
            tool: toolStr,
            line: ln,
            transformLabel: op.transform_label || '',
            gcodeStart: gc?.start || null,
            gcodeEnd: gc?.end || null,
            cycleSec: resolveOpCycleSec(ln, opIdx, opIdx + 1, kindStr, toolStr),
          };
        });
      }

      // Fallback: derive distinct operations from motion moves when validate ops aren't available
      const seen = new Map();
      const derived = [];
      for (const mv of stepMoves || []) {
        if (!mv || mv.op_kind === 'setup_end' || mv.op_kind === 'tool_change') continue;
        const ln = Number(mv.source_line || 0);
        const kind = mv.op_kind || mv.kind || 'op';
        const k = `${ln}:${kind}`;
        if (!seen.has(k)) {
          const opIdx = derived.length;
          const item = {
            opSeq: opIdx + 1,
            opCode: formatOpCode(setupIndex, stepIndex, opIdx + 1),
            kind,
            tool: mv.tool_name || '',
            line: ln,
            transformLabel: mv.transform_label || '',
            gcodeStart: Number(mv.gcode_line || 0) || null,
            gcodeEnd: Number(mv.gcode_line || 0) || null,
            cycleSec: resolveOpCycleSec(ln, opIdx, opIdx + 1, kind, mv.tool_name || ''),
          };
          seen.set(k, item);
          derived.push(item);
        } else {
          const item = seen.get(k);
          if (!item.tool && mv.tool_name) item.tool = mv.tool_name;
          const gcLn = Number(mv.gcode_line || 0);
          if (gcLn > 0) {
            item.gcodeStart = item.gcodeStart ? Math.min(item.gcodeStart, gcLn) : gcLn;
            item.gcodeEnd = item.gcodeEnd ? Math.max(item.gcodeEnd, gcLn) : gcLn;
          }
        }
      }
      if (derived.length === 0 && trace) {
        derived.push({
          opSeq: 1,
          opCode: formatOpCode(setupIndex, stepIndex, 1),
          kind: 'step',
          tool: '',
          line: Number(trace.source_line || 0),
          transformLabel: '',
          gcodeStart: trace.gcode_start_line || null,
          gcodeEnd: trace.gcode_end_line || null,
        });
      }
      return derived;
    };

    const setupModels = setups.map((su, sIdx) => {
      const setupIndex = su.index || sIdx + 1;
      const setupKey = `tl-setup:${setupIndex}`;
      allGroupKeys.push(setupKey);

      const mSetup = motionSetups.find((m) => m.index === setupIndex);
      const simSetup = simSetups.find((s) => s.setup_index === setupIndex) || simSetups[sIdx] || null;
      const refPlan =
        simSetup?.referencing && Array.isArray(simSetup.referencing.axes) && simSetup.referencing.axes.length > 0
          ? simSetup.referencing
          : null;
      const workOffset = refPlan?.work_offset || mSetup?.work_offset || `G${53 + setupIndex}`;
      const orient = su.orientation || mSetup?.orientation || '';
      const rawTiming = mSetup ? estimateSetupCycleBreakdown(mSetup) : null;
      const bSetupCycle = backendCycleSetups.get(setupIndex) || null;
      const timing =
        bSetupCycle || rawTiming
          ? {
              setupTotalS:
                bSetupCycle && Number.isFinite(bSetupCycle.total_seconds) && bSetupCycle.total_seconds > 0
                  ? bSetupCycle.total_seconds
                  : (rawTiming?.setupTotalS || 0),
              byStepIdx: (() => {
                const m = new Map(rawTiming?.byStepIdx || []);
                if (bSetupCycle) {
                  for (const [stIdx, info] of bSetupCycle.steps.entries()) {
                    if (Number.isFinite(info.total_seconds) && info.total_seconds > 0) {
                      m.set(stIdx, info.total_seconds);
                    }
                  }
                }
                return m;
              })(),
              byStepTitle: rawTiming?.byStepTitle || new Map(),
              byStepOpLine: rawTiming?.byStepOpLine || new Map(),
              byOpLine: rawTiming?.byOpLine || new Map(),
            }
          : null;
      const mMoves = mSetup?.moves || [];

      const setupEntries = entries.filter((e) => e.setup_index === setupIndex);
      const stageHits = setupEntries.filter((e) => extractStageInfo(e).stageName);
      const hasMultiStage = stageHits.length > 0;

      // Index validated source steps for op lookup (works for both single-stage and multi-stage)
      const valSteps = su.steps || [];
      const findValStepForCompiled = (entry, cleanTitle) => {
        const ln = Number(entry?.source_line || 0);
        if (ln > 0) {
          const byOpLine = valSteps.find(
            (vs) =>
              vs.line === ln ||
              (Array.isArray(vs.ops) && vs.ops.some((o) => o.line === ln))
          );
          if (byOpLine) return byOpLine;
        }
        return valSteps.find((vs) => vs.title === cleanTitle) || null;
      };

      const renderStepModels = [];
      if (hasMultiStage) {
        // Multi-stage setup: preserve true compiled Stage 1A -> Clamp Swap -> Stage 1B sequence
        setupEntries.forEach((entry, eIdx) => {
          const stepIndex = entry.step_index || eIdx + 1;
          const isClampSwap = /^clamp\s+swap:/i.test(entry.step_title || '');
          const stageInfo = extractStageInfo(entry);
          const stepMoves = mMoves.filter(
            (mv) =>
              mv.op_kind !== 'setup_end' &&
              mv.step_index === stepIndex &&
              (!entry.step_title || mv.step_title === entry.step_title)
          );
          const matchedVal = isClampSwap ? null : findValStepForCompiled(entry, stageInfo.cleanStepTitle);
          const ops = isClampSwap
            ? []
            : buildOpRowsForStep(setupIndex, stepIndex, matchedVal?.ops || null, stepMoves, entry, timing);
          totalOpsCount += ops.length;
          const tools = isClampSwap
            ? []
            : collectStepTools(stepMoves, matchedVal?.ops || null, entry.tools || []);
          const stepSec = timing
            ? (timing.byStepTitle.get(entry.step_title) ?? timing.byStepIdx.get(stepIndex) ?? null)
            : null;
          const stepKey = `tl-step:${setupIndex}:${stageInfo.stageName || (isClampSwap ? 'swap' : 'general')}:${stepIndex}:${eIdx}`;
          if (!isClampSwap) allStepKeys.push(stepKey);

          renderStepModels.push({
            key: stepKey,
            setupIndex,
            stepIndex,
            stageName: stageInfo.stageName,
            stageQualifier: stageInfo.stageQualifier,
            cleanTitle: stageInfo.cleanStepTitle || entry.step_title,
            isClampSwap,
            tools,
            ops,
            matchingTraces: [entry],
            trace: entry,
            srcLine: entry.source_line || matchedVal?.line || 0,
            stepSec,
          });
        });
      } else {
        // Single-stage setup: completely omit Stage level
        valSteps.forEach((st, stIdx) => {
          const stepIndex = st.index || stIdx + 1;
          const matchingTraces = setupEntries.filter(
            (e) => e.step_index === stepIndex || e.step_title === st.title
          );
          const trace = matchingTraces[0] || null;
          const stepMoves = mMoves.filter(
            (mv) =>
              mv.op_kind !== 'setup_end' &&
              (mv.step_index === stepIndex || (mv.step_title && mv.step_title === st.title))
          );
          // Collect tools strictly from cutting/drilling/probing moves or declared ops — never prior-step retract leaks!
          const tools = collectStepTools(
            stepMoves,
            st.ops || null,
            matchingTraces.flatMap((t) => t.tools || [])
          );
          const ops = buildOpRowsForStep(setupIndex, stepIndex, st.ops || null, stepMoves, trace, timing);
          totalOpsCount += ops.length;
          const stepSec = timing
            ? (timing.byStepIdx.get(stepIndex) ?? timing.byStepTitle.get(st.title) ?? null)
            : null;
          const stepKey = `tl-step:${setupIndex}:${stepIndex}`;
          allStepKeys.push(stepKey);

          renderStepModels.push({
            key: stepKey,
            setupIndex,
            stepIndex,
            stageName: null,
            stageQualifier: '',
            cleanTitle: st.title,
            isClampSwap: false,
            tools,
            ops,
            matchingTraces,
            trace,
            srcLine: trace?.source_line || st.line || 0,
            stepSec,
          });
        });
      }

      // Group steps into stages ONLY when hasMultiStage === true
      const stageGroups = [];
      if (hasMultiStage) {
        let curStage = null;
        for (const sm of renderStepModels) {
          if (sm.isClampSwap) {
            stageGroups.push({ isClampSwap: true, step: sm });
            curStage = null;
            continue;
          }
          const stgName = sm.stageName || 'Pre-Stage Setup';
          if (!curStage || curStage.stageName !== stgName) {
            const stageKey = `tl-stage:${setupIndex}:${stgName}:${stageGroups.length}`;
            allGroupKeys.push(stageKey);
            curStage = {
              isClampSwap: false,
              key: stageKey,
              stageName: stgName,
              label: sm.stageName ? formatStageLabel(sm.stageName) : stgName,
              steps: [],
              cycleS: 0,
              opCount: 0,
            };
            stageGroups.push(curStage);
          }
          curStage.steps.push(sm);
          if (sm.stepSec != null) curStage.cycleS += sm.stepSec;
          curStage.opCount += sm.ops.length;
        }
      }

      return {
        key: setupKey,
        setupIndex,
        title: su.title || '',
        cleanTitle: stripRedundantSetupPrefix(su.title || '', setupIndex),
        line: su.line || 1,
        workOffset,
        orient,
        timing,
        refPlan,
        hasMultiStage,
        steps: renderStepModels,
        stageGroups,
      };
    });

    const anyGroupCollapsed = allGroupKeys.some((k) => this._timelineCollapsedGroups.has(k));
    const allStepsExpanded =
      allStepKeys.length > 0 && allStepKeys.every((k) => this._timelineExpandedSteps.has(k));
    const canExpandMore = anyGroupCollapsed || !allStepsExpanded;
    const multiToolPlans = this._getMultiToolPlans();

    const renderStepCardHtml = (sm, su = null) => {
      const isSelected =
        this.selectedTrace &&
        this.selectedTrace.setup_index === sm.setupIndex &&
        this.selectedTrace.step_index === sm.stepIndex;
      const isStepExpanded = this._timelineExpandedSteps.has(sm.key);
      const trace = sm.trace;
      const ncBadge =
        sm.matchingTraces.length > 1 && trace
          ? `<span class="trace-link nc-range">NC L${trace.gcode_start_line}–L${trace.gcode_end_line} (+${sm.matchingTraces.length - 1} batched)</span>`
          : trace
            ? `<span class="trace-link nc-range">NC L${trace.gcode_start_line}–L${trace.gcode_end_line}</span>`
            : '';
      const sharePct =
        sm.stepSec != null && totalCycleS > 0
          ? Math.min(100, Math.round((sm.stepSec / totalCycleS) * 100))
          : null;
      const durationBadge =
        sm.stepSec != null
          ? `<span class="step-duration" title="Estimated step time: ${formatCycleTime(sm.stepSec)}${sharePct != null ? ` (${sharePct}% of total cycle)` : ''}">${formatCycleTime(sm.stepSec)}</span>`
          : '';
      const opsCount = sm.ops.length;
      const stepMtpPlans =
        multiToolPlans.length > 0 ? matchMultiToolPlansForStep(multiToolPlans, sm, su) : [];
      const mtpChipsHtml =
        stepMtpPlans.length > 0
          ? `<div class="tl-mtp-list">${stepMtpPlans.map((p) => renderTimelineMultiToolChipHtml(p)).join('')}</div>`
          : '';

      const opsListHtml =
        isStepExpanded && opsCount > 0
          ? `
            <div class="tl-ops-list">
              ${sm.ops
                .map((op) => {
                  const kindClean = String(op.kind || 'op').replace(/_/g, ' ');
                  const ncOpStr =
                    op.gcodeStart && op.gcodeEnd
                      ? (op.gcodeStart === op.gcodeEnd
                          ? `NC L${op.gcodeStart}`
                          : `NC L${op.gcodeStart}–L${op.gcodeEnd}`)
                      : '';
                  return `
                    <button type="button" class="tl-op-row" data-action="tl-select-op" data-setup-idx="${sm.setupIndex}" data-step-idx="${sm.stepIndex}" data-source-line="${op.line || sm.srcLine}">
                      <span class="tl-op-left">
                        <span class="tl-op-code">${escapeHtml(op.opCode)}</span>
                        <span class="tl-op-kind">${escapeHtml(kindClean)}</span>
                        ${op.tool ? `<span class="tl-op-tool">${escapeHtml(op.tool)}</span>` : ''}
                        ${op.transformLabel ? `<span class="tl-op-xform">${escapeHtml(op.transformLabel)}</span>` : ''}
                      </span>
                      <span class="tl-op-right">
                        ${op.cycleSec != null && op.cycleSec > 0 ? `<span class="tl-op-time" title="Estimated operation time: ${formatCycleTime(op.cycleSec)}">${formatCycleTime(op.cycleSec)}</span>` : ''}
                        ${op.line ? `<span class="tl-op-loc">L${op.line}</span>` : ''}
                        ${ncOpStr ? `<span class="tl-op-nc">${escapeHtml(ncOpStr)}</span>` : ''}
                      </span>
                    </button>
                  `;
                })
                .join('')}
            </div>
          `
          : '';

      const stepOvrEnv = computeStepOverrideEnvelope(sm.setupIndex, sm.stepIndex);
      if (stepOvrEnv) stepEnvByKey.set(sm.key, stepOvrEnv);
      const isOvrOpen = this._timelineExpandedOverrides.has(sm.key);
      const ovrState = this._timelineOverrideState.get(sm.key) || {
        rapid: stepOvrEnv ? stepOvrEnv.rapid_prove_out_pct : 25,
        feed: 100,
        spindle: 100,
      };
      const isOvrModified = ovrState.feed !== 100 || ovrState.spindle !== 100 || ovrState.rapid !== (stepOvrEnv?.rapid_prove_out_pct ?? 25);
      const liveEval = stepOvrEnv ? evaluateLiveOverride(stepOvrEnv, ovrState.rapid, ovrState.feed, ovrState.spindle) : null;

      const ovrStripHtml = stepOvrEnv
        ? `
          <div class="tl-ovr-strip" data-ovr-wrap="${escapeHtml(sm.key)}">
            <div class="tl-ovr-pills">
              <span class="tl-ovr-pill" title="Prove-out approach rapid -> verified max">Rapid <b>${stepOvrEnv.rapid_prove_out_pct}%→${stepOvrEnv.rapid_max_pct}%</b></span>
              ${
                stepOvrEnv.locked_100
                  ? `<span class="tl-ovr-pill is-locked">Feed &amp; Spindle <b>LOCKED 100%</b></span>`
                  : `
                    <span class="tl-ovr-pill" title="Validated safe Feed override window">Feed <b>${stepOvrEnv.feed_min_pct}–${stepOvrEnv.feed_max_pct}%</b> <em>(safer ${stepOvrEnv.feed_safer_pct}%)</em></span>
                    <span class="tl-ovr-pill ${stepOvrEnv.forbid_joint_spindle_drop ? 'is-bue' : ''}" title="Validated safe Spindle override window">Spindle <b>${stepOvrEnv.spindle_min_pct}–${stepOvrEnv.spindle_max_pct}%</b> <em>(keep ${stepOvrEnv.spindle_safer_pct}%)</em></span>
                  `
              }
            </div>
            <button type="button" class="tl-ovr-toggle ${isOvrOpen ? 'is-open' : ''} ${liveEval && liveEval.level !== 'safe' && isOvrModified ? `is-${liveEval.level}` : ''}" data-action="tl-toggle-ovr" data-step-key="${escapeHtml(sm.key)}" aria-expanded="${isOvrOpen ? 'true' : 'false'}" title="Test M80 Rapid / Feed / Spindle overrides live (read-only)">
              Overrides${isOvrModified ? ` (${ovrState.feed}/${ovrState.spindle}%)` : ''} ${isOvrOpen ? '▾' : '▸'}
            </button>
          </div>
          ${
            isOvrOpen && liveEval
              ? `
                <div class="tl-ovr-panel" data-ovr-panel="${escapeHtml(sm.key)}">
                  <div class="tl-ovr-hdr">
                    <span class="tl-ovr-verdict is-${liveEval.level}" data-ovr-verdict="${escapeHtml(sm.key)}">${escapeHtml(liveEval.label)}</span>
                    <span class="tl-ovr-actions">
                      ${
                        stepOvrEnv.locked_100
                          ? ''
                          : `<button type="button" class="tl-ovr-btn" data-action="tl-ovr-safer" data-step-key="${escapeHtml(sm.key)}" title="Preview safest validated panel override">Safer (${stepOvrEnv.feed_safer_pct}/${stepOvrEnv.spindle_safer_pct}%)</button>`
                      }
                      <button type="button" class="tl-ovr-btn" data-action="tl-ovr-reset" data-step-key="${escapeHtml(sm.key)}" title="Reset overrides to 100%">100%</button>
                    </span>
                  </div>
                  <div class="tl-ovr-controls">
                    <div class="tl-ovr-row">
                      <span class="tl-ovr-lbl">Rapid</span>
                      <div class="tl-ovr-btns">
                        ${[25, 50, 100]
                          .map(
                            (v) =>
                              `<button type="button" class="tl-ovr-step ${ovrState.rapid === v ? 'active' : ''}" data-action="tl-ovr-rapid" data-step-key="${escapeHtml(sm.key)}" data-val="${v}">${v}%</button>`
                          )
                          .join('')}
                      </div>
                      <span class="tl-ovr-range">Prove ${stepOvrEnv.rapid_prove_out_pct}%</span>
                    </div>
                    <div class="tl-ovr-row">
                      <span class="tl-ovr-lbl">Feed</span>
                      <input type="range" class="tl-ovr-slider" min="50" max="150" step="5" value="${ovrState.feed}" ${stepOvrEnv.locked_100 ? 'disabled' : ''} data-action="tl-ovr-slider" data-axis="feed" data-step-key="${escapeHtml(sm.key)}" />
                      <span class="tl-ovr-val" data-ovr-feed-val="${escapeHtml(sm.key)}">${ovrState.feed}%</span>
                      <span class="tl-ovr-range">Safe ${stepOvrEnv.feed_min_pct}–${stepOvrEnv.feed_max_pct}%</span>
                    </div>
                    <div class="tl-ovr-row">
                      <span class="tl-ovr-lbl">Spindle</span>
                      <input type="range" class="tl-ovr-slider" min="50" max="120" step="5" value="${ovrState.spindle}" ${stepOvrEnv.locked_100 ? 'disabled' : ''} data-action="tl-ovr-slider" data-axis="spindle" data-step-key="${escapeHtml(sm.key)}" />
                      <span class="tl-ovr-val" data-ovr-spindle-val="${escapeHtml(sm.key)}">${ovrState.spindle}%</span>
                      <span class="tl-ovr-range">Safe ${stepOvrEnv.spindle_min_pct}–${stepOvrEnv.spindle_max_pct}%</span>
                    </div>
                  </div>
                  <div class="tl-ovr-telemetry" data-ovr-telemetry="${escapeHtml(sm.key)}">
                    <span>S <b>${liveEval.rpm}</b> rpm (Vc <b>${liveEval.vc.toFixed(1)}</b>)</span>
                    <span>F <b>${liveEval.feed.toFixed(0)}</b> (fz <b>${liveEval.fz.toFixed(4)}</b>)</span>
                    ${liveEval.estStressPct != null ? `<span>Stress <b>${liveEval.estStressPct.toFixed(1)}%</b></span>` : ''}
                    ${liveEval.estForceN != null ? `<span>Force <b>${liveEval.estForceN} N</b></span>` : ''}
                  </div>
                  <div class="tl-ovr-reason is-${liveEval.level}" data-ovr-reason="${escapeHtml(sm.key)}">${escapeHtml(liveEval.reason)}</div>
                  <div class="tl-ovr-rules">
                    <div class="tl-ovr-rule is-safer"><b>Make safer:</b> ${escapeHtml(stepOvrEnv.make_safer_tip)}</div>
                    <div class="tl-ovr-rule is-forbid"><b>Do not do:</b> ${escapeHtml(stepOvrEnv.do_not_do)}</div>
                  </div>
                </div>
              `
              : ''
          }
        `
        : '';

      return `
        <div class="step-card ${isSelected ? 'selected' : ''} ${isStepExpanded ? 'is-ops-open' : ''}"
             data-setup-idx="${sm.setupIndex}"
             data-step-idx="${sm.stepIndex}"
             data-source-line="${sm.srcLine}">
          <div class="step-card-top">
            ${
              opsCount > 0
                ? `<button type="button" class="tl-step-expand-btn" data-action="tl-toggle-step-ops" data-step-key="${escapeHtml(sm.key)}" aria-expanded="${isStepExpanded ? 'true' : 'false'}" title="${isStepExpanded ? 'Hide operations' : `Show ${opsCount} operation${opsCount === 1 ? '' : 's'}`}">${isStepExpanded ? '▾' : '▸'}</button>`
                : `<span class="tl-step-expand-spacer"></span>`
            }
            <span class="step-num">${escapeHtml(formatStepCode(sm.setupIndex, sm.stepIndex))}</span>
            <span class="step-name">${escapeHtml(sm.cleanTitle)}${sm.stageQualifier ? ` <span class="tl-stage-qual">${escapeHtml(sm.stageQualifier)}</span>` : ''}</span>
            ${durationBadge}
          </div>
          <div class="step-card-meta">
            <div class="tool-pills">
              ${sm.tools.map((t) => `<span class="tool-pill">${escapeHtml(t)}</span>`).join('')}
              ${
                opsCount > 0
                  ? `<button type="button" class="tl-ops-count-pill" data-action="tl-toggle-step-ops" data-step-key="${escapeHtml(sm.key)}">${opsCount} op${opsCount === 1 ? '' : 's'} ${isStepExpanded ? '▾' : '▸'}</button>`
                  : ''
              }
            </div>
            <div class="trace-badges">
              ${sm.srcLine ? `<span class="trace-link">CNC L${sm.srcLine}</span>` : ''}
              ${ncBadge}
            </div>
          </div>
          ${ovrStripHtml}
          ${mtpChipsHtml}
          ${opsListHtml}
        </div>
      `;
    };

    const toolbarHtml = `
      <div class="tl-toolbar">
        <span class="tl-toolbar-summary">${setupModels.length} setup${setupModels.length === 1 ? '' : 's'} · ${totalSteps} step${totalSteps === 1 ? '' : 's'}${totalOpsCount > 0 ? ` · ${totalOpsCount} op${totalOpsCount === 1 ? '' : 's'}` : ''}</span>
        <button type="button" class="tl-ctrl-btn" data-action="tl-toggle-all" data-mode="${canExpandMore ? 'expand' : 'collapse'}">${canExpandMore ? 'Expand All' : 'Collapse All'}</button>
      </div>
    `;

    const bodyHtml = setupModels
      .map((su) => {
        const isSetupCollapsed = this._timelineCollapsedGroups.has(su.key);
        const setupTimePill =
          su.timing && su.timing.setupTotalS > 0
            ? `<span class="setup-pill setup-duration" title="Estimated setup cycle time">${formatCycleTime(su.timing.setupTotalS)}</span>`
            : '';

        const refChipsHtml =
          !isSetupCollapsed && su.refPlan
            ? `
              <div class="setup-ref-bar" role="group" aria-label="Setup referencing summary">
                <button type="button" class="setup-ref-wo" data-ref-setup="${su.setupIndex}" data-ref-axis="" title="Inspect ${escapeHtml(su.workOffset)} setup referencing in 3D">
                  ${escapeHtml(su.workOffset)}${su.refPlan.has_preliminary_cut ? ' · 2-Phase' : ''}
                </button>
                ${su.refPlan.axes
                  .map((ax) => {
                    const axKey = String(ax.axis || '').toLowerCase();
                    const shortAx = refAxisShort(axKey);
                    const chipTxt = ax.chip || ax.label || shortAx;
                    const tip = `${ax.label || shortAx}: ${ax.summary || chipTxt} — Click to focus in Visualizer`;
                    return `<button type="button" class="setup-ref-chip axis-${escapeHtml(axKey)}" data-ref-setup="${su.setupIndex}" data-ref-axis="${escapeHtml(axKey)}" title="${escapeHtml(tip)}"><span class="setup-ref-chip-k">${escapeHtml(shortAx)}:</span> ${escapeHtml(chipTxt)}</button>`;
                  })
                  .join('')}
              </div>
            `
            : '';

        let innerHtml = '';
        if (!isSetupCollapsed) {
          if (su.hasMultiStage) {
            innerHtml = su.stageGroups
              .map((sg) => {
                if (sg.isClampSwap) {
                  return `
                    <div class="tl-clamp-swap-row" data-setup-line="${sg.step.srcLine || su.line}">
                      <span class="tl-clamp-swap-badge">Clamp Swap</span>
                      <span class="tl-clamp-swap-text">${escapeHtml(sg.step.cleanTitle.replace(/^clamp\s+swap:\s*/i, ''))}</span>
                    </div>
                  `;
                }
                const isStageCollapsed = this._timelineCollapsedGroups.has(sg.key);
                return `
                  <div class="tl-stage-group ${isStageCollapsed ? 'is-collapsed' : ''}">
                    <button type="button" class="tl-stage-header" data-action="tl-toggle-group" data-group-key="${escapeHtml(sg.key)}" aria-expanded="${isStageCollapsed ? 'false' : 'true'}">
                      <span class="tl-stage-hdr-left">
                        <span class="tl-chev">${isStageCollapsed ? '▸' : '▾'}</span>
                        <span class="tl-stage-pill">${escapeHtml(sg.label)}</span>
                        <span class="tl-stage-meta">${sg.steps.length} step${sg.steps.length === 1 ? '' : 's'}</span>
                      </span>
                      <span class="tl-stage-hdr-right">
                        ${sg.cycleS > 0 ? `<span class="step-duration">${escapeHtml(formatCycleTime(sg.cycleS))}</span>` : ''}
                      </span>
                    </button>
                    ${isStageCollapsed ? '' : `<div class="step-cards">${sg.steps.map((st) => renderStepCardHtml(st, su)).join('')}</div>`}
                  </div>
                `;
              })
              .join('');
          } else {
            innerHtml = `<div class="step-cards">${su.steps.map((st) => renderStepCardHtml(st, su)).join('')}</div>`;
          }
        }

        const badgeStr = formatSetupBadge(su.setupIndex, {
          workOffset: su.workOffset,
          orientation: su.orient,
        });
        const nonSwapCount = su.steps.filter((s) => !s.isClampSwap).length;

        return `
          <div class="setup-group ${isSetupCollapsed ? 'is-collapsed' : ''}">
            <div class="setup-header" data-action="tl-toggle-group" data-group-key="${escapeHtml(su.key)}" data-setup-line="${su.line}">
              <div class="setup-header-left">
                <span class="tl-chev">${isSetupCollapsed ? '▸' : '▾'}</span>
                <span class="setup-badge-canon">${escapeHtml(badgeStr)}</span>
                ${su.cleanTitle ? `<span class="setup-title">${escapeHtml(su.cleanTitle)}</span>` : ''}
              </div>
              <div class="setup-meta">
                <span class="setup-pill">${nonSwapCount} step${nonSwapCount === 1 ? '' : 's'}</span>
                ${setupTimePill}
                <button type="button" class="setup-jump-btn" data-action="tl-jump-setup" data-setup-line="${su.line}" title="Jump to Setup ${su.setupIndex} in editor">L${su.line}</button>
              </div>
            </div>
            ${refChipsHtml}
            ${innerHtml}
          </div>
        `;
      })
      .join('');

    this.timelineListEl.innerHTML = toolbarHtml + bodyHtml;

    // Expand All / Collapse All
    this.timelineListEl.querySelector('[data-action="tl-toggle-all"]')?.addEventListener('click', (e) => {
      const mode = e.currentTarget.dataset.mode;
      if (mode === 'expand') {
        for (const k of allGroupKeys) this._timelineCollapsedGroups.delete(k);
        for (const k of allStepKeys) this._timelineExpandedSteps.add(k);
      } else {
        for (const k of allGroupKeys) this._timelineCollapsedGroups.add(k);
        this._timelineExpandedSteps.clear();
      }
      this._renderTimeline();
    });

    // Setup / Stage collapse toggles
    this.timelineListEl.querySelectorAll('[data-action="tl-toggle-group"]').forEach((hdr) => {
      hdr.addEventListener('click', (e) => {
        if (e.target.closest('[data-action="tl-jump-setup"]')) return;
        const key = hdr.dataset.groupKey;
        if (!key) return;
        if (this._timelineCollapsedGroups.has(key)) {
          this._timelineCollapsedGroups.delete(key);
        } else {
          this._timelineCollapsedGroups.add(key);
        }
        this._renderTimeline();
      });
    });

    // Setup jump-to-source button
    this.timelineListEl.querySelectorAll('[data-action="tl-jump-setup"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const ln = Number(btn.dataset.setupLine);
        if (ln > 0) this.editor.scrollToLine(ln);
      });
    });

    // Step operations expand/collapse button
    this.timelineListEl.querySelectorAll('[data-action="tl-toggle-step-ops"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const key = btn.dataset.stepKey;
        if (!key) return;
        if (this._timelineExpandedSteps.has(key)) {
          this._timelineExpandedSteps.delete(key);
        } else {
          this._timelineExpandedSteps.add(key);
        }
        this._renderTimeline();
      });
    });

    // Step Override Control drawer toggle & interactive read-only live tester
    const updateOvrLiveDom = (key) => {
      const env = stepEnvByKey.get(key);
      if (!env) return;
      const st = this._timelineOverrideState.get(key) || { rapid: env.rapid_prove_out_pct, feed: 100, spindle: 100 };
      const ev = evaluateLiveOverride(env, st.rapid, st.feed, st.spindle);
      const escKey = typeof CSS !== 'undefined' && CSS.escape ? CSS.escape(key) : key.replace(/"/g, '\\"');
      const vEl = this.timelineListEl.querySelector(`[data-ovr-verdict="${escKey}"]`);
      if (vEl) {
        vEl.className = `tl-ovr-verdict is-${ev.level}`;
        vEl.textContent = ev.label;
      }
      const fEl = this.timelineListEl.querySelector(`[data-ovr-feed-val="${escKey}"]`);
      if (fEl) fEl.textContent = `${st.feed}%`;
      const sEl = this.timelineListEl.querySelector(`[data-ovr-spindle-val="${escKey}"]`);
      if (sEl) sEl.textContent = `${st.spindle}%`;
      const tEl = this.timelineListEl.querySelector(`[data-ovr-telemetry="${escKey}"]`);
      if (tEl) {
        tEl.innerHTML =
          `<span>S <b>${ev.rpm}</b> rpm (Vc <b>${ev.vc.toFixed(1)}</b>)</span>` +
          `<span>F <b>${ev.feed.toFixed(0)}</b> (fz <b>${ev.fz.toFixed(4)}</b>)</span>` +
          (ev.estStressPct != null ? `<span>Stress <b>${ev.estStressPct.toFixed(1)}%</b></span>` : '') +
          (ev.estForceN != null ? `<span>Force <b>${ev.estForceN} N</b></span>` : '');
      }
      const rEl = this.timelineListEl.querySelector(`[data-ovr-reason="${escKey}"]`);
      if (rEl) {
        rEl.className = `tl-ovr-reason is-${ev.level}`;
        rEl.textContent = ev.reason;
      }
    };

    this.timelineListEl.querySelectorAll('[data-ovr-panel], [data-ovr-wrap]').forEach((el) => {
      el.addEventListener('click', (e) => e.stopPropagation());
    });
    this.timelineListEl.querySelectorAll('[data-action="tl-toggle-ovr"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const key = btn.dataset.stepKey;
        if (!key) return;
        if (this._timelineExpandedOverrides.has(key)) {
          this._timelineExpandedOverrides.delete(key);
        } else {
          this._timelineExpandedOverrides.add(key);
        }
        this._renderTimeline();
      });
    });
    this.timelineListEl.querySelectorAll('[data-action="tl-ovr-rapid"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const key = btn.dataset.stepKey;
        const val = Number(btn.dataset.val);
        const env = stepEnvByKey.get(key);
        if (!env || !Number.isFinite(val)) return;
        const cur = this._timelineOverrideState.get(key) || { rapid: env.rapid_prove_out_pct, feed: 100, spindle: 100 };
        this._timelineOverrideState.set(key, { ...cur, rapid: val });
        this._renderTimeline();
      });
    });
    this.timelineListEl.querySelectorAll('[data-action="tl-ovr-safer"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const key = btn.dataset.stepKey;
        const env = stepEnvByKey.get(key);
        if (!env) return;
        this._timelineOverrideState.set(key, {
          rapid: env.rapid_prove_out_pct,
          feed: env.feed_safer_pct,
          spindle: env.spindle_safer_pct,
        });
        this._renderTimeline();
      });
    });
    this.timelineListEl.querySelectorAll('[data-action="tl-ovr-reset"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const key = btn.dataset.stepKey;
        const env = stepEnvByKey.get(key);
        if (!env) return;
        this._timelineOverrideState.set(key, {
          rapid: env.rapid_prove_out_pct,
          feed: 100,
          spindle: 100,
        });
        this._renderTimeline();
      });
    });
    this.timelineListEl.querySelectorAll('[data-action="tl-ovr-slider"]').forEach((inp) => {
      inp.addEventListener('click', (e) => e.stopPropagation());
      inp.addEventListener('input', (e) => {
        e.stopPropagation();
        const key = inp.dataset.stepKey;
        const axis = inp.dataset.axis;
        const val = Number(inp.value);
        const env = stepEnvByKey.get(key);
        if (!env || !axis || !Number.isFinite(val)) return;
        const cur = this._timelineOverrideState.get(key) || { rapid: env.rapid_prove_out_pct, feed: 100, spindle: 100 };
        this._timelineOverrideState.set(key, { ...cur, [axis]: val });
        updateOvrLiveDom(key);
      });
    });

    // Operation row click -> jump to exact op line & select step + isolate op toolpath
    this.timelineListEl.querySelectorAll('[data-action="tl-select-op"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const setupIndex = Number(btn.dataset.setupIdx);
        const stepIndex = Number(btn.dataset.stepIdx);
        const sourceLine = Number(btn.dataset.sourceLine);
        this._selectStep(setupIndex, stepIndex, sourceLine, {
          openGcode: false,
          scrollEditor: false,
          focusOpLine: sourceLine,
        });
        if (sourceLine > 0) {
          this.editor.scrollToLine(sourceLine, { focus: this._mode === 'edit', col: 1 });
        }
      });
    });

    // Wire click events on setup referencing summary chips
    this.timelineListEl.querySelectorAll('[data-ref-setup]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const setupIndex = Number(btn.dataset.refSetup);
        const axis = btn.dataset.refAxis || null;
        if (!Number.isFinite(setupIndex)) return;
        if (this._layout === 'code') {
          this._layout = 'both';
          this._applyLayout({ save: true });
        }
        this._pendingVisualizerJump = { type: 'ref_axis', setupIndex, axis };
        this._switchTab('visualize');
        if (this._pendingVisualizerJump?.type === 'ref_axis' && this.visualizer) {
          this._pendingVisualizerJump = null;
          this.visualizer.focusReferencingAxis(setupIndex, axis, {
            expandCard: true,
            animateCamera: true,
          });
        }
      });
    });

    // Multi-Tool Plan inline chip click -> highlight & scroll to source_line in editor
    this.timelineListEl.querySelectorAll('[data-action="tl-mtp-jump"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const ln = Number(btn.dataset.line);
        if (ln > 0 && this.editor) {
          if (this._layout === 'visual') {
            this._layout = 'both';
            this._applyLayout({ save: true });
          }
          this.editor.scrollToLine(ln, { focus: this._mode === 'edit', col: 1 });
          this.editor.setHighlightRange({ start: ln, end: ln });
          this._syncVisualizerFocusedLine(ln);
        }
      });
    });

    // Wire click events on step cards
    this.timelineListEl.querySelectorAll('.step-card').forEach((card) => {
      card.addEventListener('click', (e) => {
        if (e.target.closest('[data-action="tl-toggle-step-ops"], [data-action="tl-select-op"], [data-action="tl-mtp-jump"]')) return;
        const setupIndex = Number(card.dataset.setupIdx);
        const stepIndex = Number(card.dataset.stepIdx);
        const sourceLine = Number(card.dataset.sourceLine);
        const clickedNcBadge = Boolean(e.target.closest('.nc-range'));
        this._selectStep(setupIndex, stepIndex, sourceLine, { openGcode: clickedNcBadge });
      });
      card.addEventListener('dblclick', (e) => {
        if (e.target.closest('[data-action="tl-toggle-step-ops"], [data-action="tl-select-op"], [data-action="tl-mtp-jump"]')) return;
        const setupIndex = Number(card.dataset.setupIdx);
        const stepIndex = Number(card.dataset.stepIdx);
        const sourceLine = Number(card.dataset.sourceLine);
        this._selectStep(setupIndex, stepIndex, sourceLine, { openGcode: true });
      });
    });
  }

  _selectStep(
    setupIndex,
    stepIndex,
    fallbackSourceLine,
    { openGcode = false, scrollEditor = true, focusOpLine = null } = {}
  ) {
    const entries = this.lastCompile?.source_map?.entries || [];
    const trace = entries.find(
      (e) => e.setup_index === setupIndex && e.step_index === stepIndex
    );

    this.selectedTrace = trace || {
      setup_index: setupIndex,
      step_index: stepIndex,
      source_line: fallbackSourceLine,
      gcode_start_line: null,
      gcode_end_line: null,
    };

    // Highlight exact ClearNC step block range in editor
    const range = this._findClearNCStepRange(setupIndex, stepIndex, this.selectedTrace.source_line);
    this.editor.setHighlightRange(range);
    if (scrollEditor && range) this.editor.scrollToLine(range.start);

    // Switch G-code setup tab if multi-setup
    if (this.lastCompile?.gcode && typeof this.lastCompile.gcode === 'object') {
      const setupKey = `setup_${setupIndex}`;
      if (Object.prototype.hasOwnProperty.call(this.lastCompile.gcode, setupKey)) {
        this._selectedGcodeSetup = setupKey;
      }
    }

    this._renderOrMarkDirty('timeline');
    this._renderOrMarkDirty('gcode');

    const focusLineNum = Number(focusOpLine) > 0 ? Number(focusOpLine) : null;
    if (this.visualizer) {
      if (this._dirtyPanels.visualize) {
        this._pendingVisualizerJump = {
          type: 'step',
          setupIndex,
          stepIndex,
          focusOpLine: focusLineNum,
        };
      } else {
        this.visualizer.jumpToStep(setupIndex, stepIndex);
        if (typeof this.visualizer.setFocusedOperation === 'function') {
          this.visualizer.setFocusedOperation({
            setupIndex,
            stepIndex,
            line: focusLineNum,
          });
        }
      }
    }

    if (openGcode && trace) {
      if (this._layout === 'code') {
        this._layout = 'both';
        this._applyLayout({ save: true });
      }
      this._switchTab('gcode');
    }
    if (trace && this._isRightPaneVisible() && this._activeTab === 'gcode') {
      this._scrollGcodeToLine(trace.gcode_start_line);
    }

    this.dispatchEvent(
      new CustomEvent('clearnc-step-select', {
        detail: this.selectedTrace,
        bubbles: true,
        composed: true,
      })
    );
  }

  _syncVisualizerFocusedLine(lineNum) {
    if (!this.visualizer || typeof this.visualizer.setFocusedOperation !== 'function') return;
    const ln = Number(lineNum);
    if (!Number.isFinite(ln) || ln <= 0) return;
    let setupIndex = null;
    let stepIndex = null;
    for (const su of this.programCtx?.setups || []) {
      for (const st of su.steps || []) {
        if (ln >= st.line && ln <= st.endLine) {
          setupIndex = su.index;
          stepIndex = st.index;
          break;
        }
      }
      if (stepIndex !== null) break;
    }
    this.visualizer.setFocusedOperation({ setupIndex, stepIndex, line: ln });
  }

  _traceFromClearNCLine(lineNum) {
    this._lastCursorFocusLine = Number(lineNum) || 0;
    // Find which ClearNC step contains `lineNum` (never scroll the editor on in-editor click!)
    for (const su of this.programCtx.setups) {
      for (const st of su.steps) {
        if (lineNum >= st.line && lineNum <= st.endLine) {
          this._selectStep(su.index, st.index, st.line, {
            openGcode: false,
            scrollEditor: false,
            focusOpLine: lineNum,
          });
          return;
        }
      }
    }
  }

  _traceFromGcodeLine(gcodeLine) {
    if (this._selectedGcodeSetup === 'tool_setup') return;
    const entries = this.lastCompile?.source_map?.entries || [];
    const activeSetupIdx = this._getActiveGcodeSetupIndex();
    const hit = entries.find(
      (e) =>
        (!activeSetupIdx || e.setup_index === activeSetupIdx) &&
        gcodeLine >= e.gcode_start_line &&
        gcodeLine <= e.gcode_end_line
    );
    if (!hit) return;

    this.selectedTrace = hit;
    const range = this._findClearNCStepRange(hit.setup_index, hit.step_index, hit.source_line);
    this.editor.setHighlightRange(range);
    if (range) this.editor.scrollToLine(range.start);
    this._renderOrMarkDirty('timeline');
    this._renderOrMarkDirty('gcode');
    if (this.visualizer) {
      if (this._dirtyPanels.visualize) {
        this._pendingVisualizerJump = {
          type: 'step',
          setupIndex: hit.setup_index,
          stepIndex: hit.step_index,
        };
      } else {
        this.visualizer.jumpToStep(hit.setup_index, hit.step_index);
      }
    }
  }

  _clearTraceSelection() {
    this.selectedTrace = null;
    this._mobileGcodeTraceExplicit = false;
    this.editor.setHighlightRange(null);
    this.visualizer?.clearFocusedOperation?.({ render: true });
    this._renderOrMarkDirty('timeline');
    this._renderOrMarkDirty('gcode');
  }

  _findClearNCStepRange(setupIndex, stepIndex, fallbackLine) {
    const su = this.programCtx.setups[setupIndex - 1];
    const st = su?.steps?.[stepIndex - 1];
    if (st) return { start: st.line, end: st.endLine };
    if (fallbackLine && fallbackLine > 0) return { start: fallbackLine, end: fallbackLine };
    return null;
  }

  /* ===== COMPILED G-CODE PANEL ===== */

  _getActiveGcodeSetupIndex() {
    if (!this._selectedGcodeSetup) return 1;
    const m = this._selectedGcodeSetup.match(/(\d+)$/);
    return m ? Number(m[1]) : 1;
  }

  _getActiveGcodeString() {
    if (this._selectedGcodeSetup === 'tool_setup') {
      return this.lastCompile?.tool_setup_gcode || '';
    }
    const gc = this.lastCompile?.gcode;
    if (!gc) return '';
    if (typeof gc === 'string') return gc;
    if (typeof gc === 'object') {
      return gc[this._selectedGcodeSetup] || Object.values(gc)[0] || '';
    }
    return '';
  }

  _getActiveGcodeProgramKey() {
    if (this._selectedGcodeSetup === 'tool_setup') {
      return 'tool_setup';
    }
    const gc = this.lastCompile?.gcode;
    if (!gc) return 'main';
    if (typeof gc === 'string') return 'main';
    if (typeof gc === 'object') {
      return this._selectedGcodeSetup || Object.keys(gc)[0] || 'setup_1';
    }
    return 'main';
  }

  _jumpToGcodeIssue(programKey, gcodeLine) {
    const gc = this.lastCompile?.gcode;
    if (String(programKey || '').toLowerCase() === 'tool_setup') {
      this._selectedGcodeSetup = 'tool_setup';
    } else if (gc && typeof gc === 'object' && programKey) {
      if (Object.prototype.hasOwnProperty.call(gc, programKey)) {
        this._selectedGcodeSetup = programKey;
      } else {
        const keys = Object.keys(gc);
        const ciMatch = keys.find((k) => k.toLowerCase() === String(programKey).toLowerCase());
        if (ciMatch) this._selectedGcodeSetup = ciMatch;
      }
    }
    if (this._uiMode === 'mobile') {
      this._setMobileTab('gcode');
    } else if (this._layout === 'code') {
      this._layout = 'both';
      this._applyLayout({ save: true });
    }
    this._markPanelDirty('gcode');
    this._switchTab('gcode');
    if (gcodeLine > 0) {
      requestAnimationFrame(() => {
        this._scrollGcodeToLine(gcodeLine, { flash: true });
      });
    }
  }

  _getCompiledUsedTools(compJson = null) {
    const comp = compJson || this.lastCompile;
    if (!comp) return [];
    const cardTools = Array.isArray(comp.setup_card?.tools) ? comp.setup_card.tools : [];
    const cardByName = new Map();
    for (const ct of cardTools) {
      if (ct && ct.name) cardByName.set(ct.name, ct);
    }

    const mpUsed = Array.isArray(comp.motion_plan?.tools_used) ? comp.motion_plan.tools_used : null;
    if (mpUsed) {
      const seen = new Set();
      const declared = Array.isArray(comp.motion_plan?.tools_declared) ? comp.motion_plan.tools_declared : [];
      const declaredSlots = comp.motion_plan?.tool_declared_slots || {};
      const out = [];
      for (let i = 0; i < mpUsed.length; i++) {
        const name = mpUsed[i];
        if (!name || seen.has(name)) continue;
        seen.add(name);
        const ct = cardByName.get(name);
        const slot = declaredSlots[name];
        const declIdx = declared.indexOf(name);
        const fallbackNum = declIdx >= 0 ? declIdx + 1 : out.length + 1;
        const toolNumber = Number(ct?.tool_number ?? slot?.tool_number ?? fallbackNum);
        const hOffset = Number(ct?.h_offset ?? slot?.length_offset_number ?? toolNumber);
        out.push({
          name,
          toolNumber: Number.isFinite(toolNumber) && toolNumber > 0 ? toolNumber : fallbackNum,
          hOffset: Number.isFinite(hOffset) && hOffset > 0 ? hOffset : fallbackNum,
          toolType: ct?.tool_type || '',
        });
      }
      return out;
    }

    return cardTools
      .filter((ct) => ct && ct.name)
      .map((ct, idx) => ({
        name: ct.name,
        toolNumber: Number(ct.tool_number) > 0 ? Number(ct.tool_number) : idx + 1,
        hOffset: Number(ct.h_offset) > 0 ? Number(ct.h_offset) : (Number(ct.tool_number) || idx + 1),
        toolType: ct.tool_type || '',
      }));
  }

  _isToolMarkedReferenced(toolName, source = '') {
    const src = source || this.source || '';
    const overrides = this._buildToolReferencedOverrides(null, src);
    if (Object.prototype.hasOwnProperty.call(overrides, toolName)) {
      return Boolean(overrides[toolName]);
    }
    const sourceRefs = extractDeclaredToolReferencedMap(src);
    if (sourceRefs.has(toolName)) {
      return Boolean(sourceRefs.get(toolName));
    }
    return false;
  }

  _renderGcodeVerificationBanner(gv) {
    if (!this.gcVerifyBannerEl) return;
    if (this._selectedGcodeSetup === 'tool_setup') {
      const usedTools = this._getCompiledUsedTools();
      const toolSetupGcode = this.lastCompile?.tool_setup_gcode || '';
      const tsProgram = Array.isArray(gv?.programs)
        ? gv.programs.find((p) => p.program_key === 'tool_setup') || null
        : null;
      const tsIssues = Array.isArray(gv?.issues)
        ? gv.issues.filter((i) => i.program_key === 'tool_setup')
        : [];
      const tsErrorIssues = tsIssues.filter((i) => i.severity === 'error');
      const src = this.source || '';

      const toolStates = usedTools.map((t) => ({
        ...t,
        skipped: this._isToolMarkedReferenced(t.name, src),
      }));
      const includedCount = toolStates.filter((t) => !t.skipped).length;
      const allIncluded = toolStates.length > 0 && includedCount === toolStates.length;
      const allSkipped = toolStates.length > 0 && includedCount === 0;

      const lineCount = toolSetupGcode ? toolSetupGcode.split('\n').length : 0;
      const hasFailed = Boolean((tsProgram && !tsProgram.ok) || tsErrorIssues.length > 0);
      const isVerified = Boolean(toolSetupGcode && tsProgram && tsProgram.ok === true && !hasFailed);

      let bannerCls = 'gc-verify-banner visible is-tool-setup';
      let headline = '';
      let metaText = '';
      let actionsHtml = '';
      let issuesHtml = '';

      if (!toolSetupGcode) {
        bannerCls += ' is-neutral';
        headline = `&#9881; One-Time Tool Setup &mdash; All ${usedTools.length} Tool${usedTools.length === 1 ? '' : 's'} Marked Already Set`;
        metaText = '0 tools in setup program &middot; click any tool chip below to include';
      } else if (hasFailed) {
        const errCnt = tsErrorIssues.length || tsProgram?.modal_errors || 1;
        bannerCls += ' is-error';
        headline = `&#9888; Tool Setup Verification Failed (${errCnt} error${errCnt === 1 ? '' : 's'}) &mdash; Do Not Run on Machine`;
        metaText = `${tsProgram?.total_lines || lineCount} lines checked`;
        actionsHtml = `
          <button type="button" class="btn-cert-report-inline" data-action="gc-report-github">Report Failed Verification to GitHub</button>
          <button type="button" class="btn-review-inline" data-action="gc-submit-review">Customize Review</button>
        `;
        issuesHtml = tsIssues.length
          ? `<div class="gc-verify-issues">${tsIssues
              .map(
                (iss) => `
                  <div class="gc-verify-item" data-gc-iss-key="tool_setup" data-gc-iss-line="${iss.gcode_line || 1}">
                    <span class="gc-verify-item-loc">tool_setup L${iss.gcode_line || 1} [${escapeHtml(iss.code || 'CNC-TS')}]</span>
                    <span>${escapeHtml(iss.message || '')}</span>
                  </div>
                `
              )
              .join('')}</div>`
          : '';
      } else if (isVerified) {
        bannerCls += ' is-ok';
        headline = `&#10003; Tool Setup Verified (${includedCount} of ${usedTools.length} tool${usedTools.length === 1 ? '' : 's'})`;
        metaText = `${tsProgram.total_lines || lineCount} lines &middot; safety invariants checked &middot; run once at job setup`;
      } else {
        bannerCls += ' is-neutral';
        headline = `&#9881; One-Time Tool Setup (${includedCount} of ${usedTools.length} tool${usedTools.length === 1 ? '' : 's'}) &mdash; Verification Pending`;
        metaText = `${lineCount} lines &middot; run once at job setup to teach offsets at safe home`;
      }

      const chipsHtml = toolStates.length > 0
        ? `
          <div class="ts-chips-bar" role="group" aria-label="Tools included in Tool Setup program">
            <div class="ts-chips-list">
              ${toolStates
                .map((t) => {
                  const code = `T${String(t.toolNumber).padStart(2, '0')}`;
                  const chipTitle = t.skipped
                    ? `${code} ${t.name}: Already Set (Skipped) — click to include in Tool Setup`
                    : `${code} ${t.name}: Needs Touch-Off — click to mark Already Set (Skip)`;
                  return `
                    <button
                      type="button"
                      class="ts-tool-chip ${t.skipped ? 'is-skipped' : 'is-included'}"
                      data-ts-tool="${escapeHtml(t.name)}"
                      aria-pressed="${t.skipped ? 'false' : 'true'}"
                      title="${escapeHtml(chipTitle)}"
                    >
                      <span class="ts-chip-icon" aria-hidden="true">${t.skipped ? '&#9675;' : '&#10003;'}</span>
                      <span class="ts-chip-code">${escapeHtml(code)}</span>
                      <span class="ts-chip-name">${escapeHtml(t.name)}</span>
                      ${t.skipped ? '<span class="ts-chip-tag">(Skipped)</span>' : ''}
                    </button>
                  `;
                })
                .join('')}
            </div>
            <div class="ts-chips-actions">
              <button type="button" class="ts-quick-btn" data-ts-action="select-all"${allIncluded ? ' disabled' : ''} title="Include all used tools in Tool Setup (Needs Touch-Off)">Select All</button>
              <button type="button" class="ts-quick-btn" data-ts-action="skip-all"${allSkipped ? ' disabled' : ''} title="Mark all used tools Already Set (Skip)">Skip All</button>
            </div>
          </div>
        `
        : '';

      this.gcVerifyBannerEl.className = bannerCls;
      this.gcVerifyBannerEl.innerHTML = `
        <div class="gc-verify-head">
          <span>${headline}</span>
          <div class="gc-verify-actions">
            <span class="gc-verify-meta">${metaText}</span>
            ${actionsHtml}
          </div>
        </div>
        ${chipsHtml}
        ${issuesHtml}
      `;

      this.gcVerifyBannerEl.querySelectorAll('[data-ts-tool]').forEach((chip) => {
        chip.addEventListener('click', () => {
          const tname = chip.dataset.tsTool;
          if (!tname) return;
          const currentlySkipped = this._isToolMarkedReferenced(tname, this.source);
          this._jobToolRefOverrides.set(tname, !currentlySkipped);
          this.compileNow();
        });
      });
      this.gcVerifyBannerEl.querySelector('[data-ts-action="select-all"]')?.addEventListener('click', () => {
        for (const t of usedTools) {
          this._jobToolRefOverrides.set(t.name, false);
        }
        this.compileNow();
      });
      this.gcVerifyBannerEl.querySelector('[data-ts-action="skip-all"]')?.addEventListener('click', () => {
        for (const t of usedTools) {
          this._jobToolRefOverrides.set(t.name, true);
        }
        this.compileNow();
      });
      this.gcVerifyBannerEl.querySelector('[data-action="gc-report-github"]')?.addEventListener('click', (e) => {
        e.stopPropagation();
        this._reportVerificationFailureToGitHub();
      });
      this.gcVerifyBannerEl.querySelector('[data-action="gc-submit-review"]')?.addEventListener('click', (e) => {
        e.stopPropagation();
        this._openReviewModal();
      });
      this.gcVerifyBannerEl.querySelectorAll('.gc-verify-item').forEach((el) => {
        el.addEventListener('click', () => {
          const key = el.dataset.gcIssKey || 'tool_setup';
          const ln = Number(el.dataset.gcIssLine);
          this._jumpToGcodeIssue(key, ln);
        });
      });
      return;
    }

    const cert = this.lastCertification;
    const certFailed = Boolean(cert && cert.status === 'failed');
    const certFailures = Array.isArray(cert?.failures) ? cert.failures : [];
    const gvFailed = Boolean(gv && !gv.ok);

    if (!gv && !certFailed) {
      if (cert?.status === 'certified') {
        const certLabel = cert.engine === 'lean4_kernel' ? 'Lean 4 Certified' : 'Safety Gate Certified';
        this.gcVerifyBannerEl.className = 'gc-verify-banner visible is-ok';
        this.gcVerifyBannerEl.innerHTML = `
          <div class="gc-verify-head">
            <span>&#10003; ${escapeHtml(certLabel)} (${cert.sections_checked ?? 1} setup${cert.sections_checked === 1 ? '' : 's'} &middot; ${cert.blocks_checked ?? 0} blocks)</span>
            <button type="button" class="gc-cert-inline-pill" data-action="gc-open-cert">Inspect Proof Details</button>
          </div>
        `;
        this.gcVerifyBannerEl.querySelector('[data-action="gc-open-cert"]')?.addEventListener('click', () => {
          this._openCertificationModal();
        });
        return;
      }
      this.gcVerifyBannerEl.className = 'gc-verify-banner';
      this.gcVerifyBannerEl.innerHTML = '';
      return;
    }

    if (!gvFailed && !certFailed && gv?.ok) {
      const devTxt = Number(gv.max_deviation_mm || 0).toFixed(3);
      const certPillHtml = cert?.status === 'certified'
        ? `<button type="button" class="gc-cert-inline-pill" data-action="gc-open-cert" title="Inspect formal certification details">&#10003; ${cert.engine === 'lean4_kernel' ? 'Lean 4 Certified' : 'Safety Gate Certified'}</button>`
        : '';
      this.gcVerifyBannerEl.className = 'gc-verify-banner visible is-ok';
      this.gcVerifyBannerEl.innerHTML = `
        <div class="gc-verify-head">
          <span>&#10003; G-Code Verified (Modal Safety + Motion Replay + Crash &amp; Gouge Check)</span>
          <div class="gc-verify-actions">
            <span class="gc-verify-meta">${gv.programs_checked} program${gv.programs_checked === 1 ? '' : 's'} · ${gv.total_replayed_moves} replayed moves · max &Delta; ${devTxt}mm · 0 crashes · 0 gouges</span>
            ${certPillHtml}
          </div>
        </div>
      `;
      this.gcVerifyBannerEl.querySelector('[data-action="gc-open-cert"]')?.addEventListener('click', () => {
        this._openCertificationModal();
      });
      return;
    }

    // Failure banner: covers G-code verification failures, Formal Certification failures, or both
    const certItemsHtml = certFailures
      .map(
        (fail) => `
          <div class="gc-verify-item" data-gc-iss-key="${escapeHtml(fail.setup || 'main')}" data-gc-iss-line="${Number(fail.line || 1)}">
            <span class="gc-verify-item-loc">${escapeHtml(fail.setup || 'main')} L${Number(fail.line || 1)} [${escapeHtml(fail.code || 'SAFETY_VIOLATION')}]</span>
            <span>${escapeHtml(fail.message || '')}</span>
          </div>
        `
      )
      .join('');

    const gcIssues = gvFailed && Array.isArray(gv?.issues) ? gv.issues : [];
    const gcItemsHtml = gcIssues
      .map(
        (iss) => `
          <div class="gc-verify-item" data-gc-iss-key="${escapeHtml(iss.program_key || 'main')}" data-gc-iss-line="${iss.gcode_line || 1}">
            <span class="gc-verify-item-loc">${escapeHtml(iss.program_key || 'main')} L${iss.gcode_line || 1} [${escapeHtml(iss.code || 'CNC-GC')}]</span>
            <span>${escapeHtml(iss.message || '')}</span>
          </div>
        `
      )
      .join('');

    const headline = certFailed && gvFailed
      ? `&#9888; Formal Certification &amp; G-Code Verification Failed (${certFailures.length + (gv.error_count || gcIssues.length)} issue${certFailures.length + (gv.error_count || gcIssues.length) === 1 ? '' : 's'})`
      : certFailed
        ? `&#9888; Formal Certification Failed (${certFailures.length || 1} safety violation${certFailures.length === 1 ? '' : 's'}) — Do Not Run on Machine`
        : `&#9888; G-Code Verification Failed (${gv.error_count || gcIssues.length} error${(gv.error_count || gcIssues.length) === 1 ? '' : 's'}) — Review Highlighted Lines Before Running`;

    const gougeTotal = gv ? (gv.part_gouges_total || (gv.gouges ? gv.gouges.length : 0)) : 0;
    const metaText = gv
      ? `${gv.total_replayed_moves} replayed moves · ${gv.sim_collisions_total || 0} replay crash${(gv.sim_collisions_total || 0) === 1 ? '' : 'es'} · ${gougeTotal} part gouge${gougeTotal === 1 ? '' : 's'}`
      : `${cert?.blocks_checked ?? 0} blocks checked`;

    this.gcVerifyBannerEl.className = 'gc-verify-banner visible is-error';
    this.gcVerifyBannerEl.innerHTML = `
      <div class="gc-verify-head">
        <span>${headline}</span>
        <div class="gc-verify-actions">
          <span class="gc-verify-meta">${metaText}</span>
          <button type="button" class="btn-cert-report-inline" data-action="gc-report-github">Report Failed Verification to GitHub</button>
          <button type="button" class="btn-review-inline" data-action="gc-submit-review">Customize Review</button>
        </div>
      </div>
      <div class="gc-verify-issues">${certItemsHtml}${gcItemsHtml}</div>
    `;

    this.gcVerifyBannerEl.querySelector('[data-action="gc-report-github"]')?.addEventListener('click', (e) => {
      e.stopPropagation();
      this._reportVerificationFailureToGitHub();
    });
    this.gcVerifyBannerEl.querySelector('[data-action="gc-submit-review"]')?.addEventListener('click', (e) => {
      e.stopPropagation();
      this._openReviewModal();
    });
    this.gcVerifyBannerEl.querySelectorAll('.gc-verify-item').forEach((el) => {
      el.addEventListener('click', () => {
        const key = el.dataset.gcIssKey;
        const ln = Number(el.dataset.gcIssLine);
        if (key === 'compile') {
          if (ln > 0) this.editor?.scrollToLine(ln, { focus: this._mode === 'edit', col: 1 });
        } else {
          this._jumpToGcodeIssue(key, ln);
        }
      });
    });
  }

  _renderGcode() {
    this._dirtyPanels.gcode = false;
    this._syncDownloadGcodeButton();
    const badgeEl = this.shadowRoot.querySelector('[data-badge="gcode"]');
    const gc = this.lastCompile?.gcode;
    const gv = this.lastCompile?.gcode_verification || null;

    if (!gc) {
      if (this._lastCompileError) {
        badgeEl.textContent = 'ERR';
        badgeEl.className = 'tab-badge has-errors';
      } else {
        badgeEl.textContent = '—';
        badgeEl.className = 'tab-badge';
      }
      if (this.downloadGcodeBtnEl) this.downloadGcodeBtnEl.disabled = true;
      this.setupSwitcherEl.innerHTML = '';
      if (this.gcodeToolbarEl) this.gcodeToolbarEl.classList.remove('has-multi-setup');
      this._renderGcodeVerificationBanner(null);
      this.traceBannerEl.classList.remove('visible');
      this.traceBannerEl.classList.remove('is-mobile-explicit');
      this.gcodeViewerEl.innerHTML = this._lastCompileError
        ? `<div class="empty-state">Compiler error &mdash; no G-code generated. Previous output cleared for safety.<br><code>${escapeHtml(this._lastCompileError)}</code></div>`
        : this.online
          ? '<div class="empty-state">Fix compile-time safety diagnostics to generate verified G-code.</div>'
          : '<div class="empty-state">Start <code>clearnc serve</code> to compile live G-code. Syntax highlighting &amp; Tab-Tab-Tab editing work offline.</div>';
      this._lastActiveGcodeRowEl = null;
      this._renderedGcodeProgramKey = null;
      return;
    }
    if (this.downloadGcodeBtnEl) this.downloadGcodeBtnEl.disabled = false;

    const failedKeys = new Set(
      (gv?.issues || [])
        .filter((i) => i.severity === 'error')
        .map((i) => i.program_key)
    );

    // Setup switcher buttons for multi-setup programs and/or companion one-time Tool Setup program
    const usedTools = this._getCompiledUsedTools();
    const hasToolSetupTab = Boolean(this.lastCompile?.tool_setup_gcode) || usedTools.length > 0;
    const tsErrCls = failedKeys.has('tool_setup') ? 'has-gc-error' : '';
    const tsErrMark = failedKeys.has('tool_setup') ? ' !' : '';
    let isMultiSetupBar = false;
    if (typeof gc === 'object') {
      const keys = Object.keys(gc);
      const setupMetaMap = this._buildSetupMetaMap();
      isMultiSetupBar = keys.length > 1 || hasToolSetupTab;
      const setupBtns = keys
        .map((k) => {
          const active = k === this._selectedGcodeSetup ? 'active' : '';
          const errCls = failedKeys.has(k) ? 'has-gc-error' : '';
          const sm = k.match(/^setup_(\d+)$/);
          const suIdx = sm ? Number(sm[1]) : 0;
          const meta = suIdx ? setupMetaMap.get(suIdx) : null;
          const btnLbl = suIdx
            ? `Setup ${suIdx}${meta?.workOffset ? ` · ${meta.workOffset}` : ''}`
            : k;
          const btnTitle = suIdx && meta ? formatSetupHeaderTitle(suIdx, meta.title) : k;
          return `<button type="button" class="setup-switch-btn ${active} ${errCls}" data-gc-setup="${escapeHtml(k)}" title="${escapeHtml(btnTitle)}">${escapeHtml(btnLbl)}${failedKeys.has(k) ? ' !' : ''}</button>`;
        })
        .join('');
      const toolSetupBtn = hasToolSetupTab
        ? `<button type="button" class="setup-switch-btn ${this._selectedGcodeSetup === 'tool_setup' ? 'active' : ''} ${tsErrCls}" data-gc-setup="tool_setup" title="One-time Tool Touch-Off Setup Program — run once before production">Tool Setup (One-Time)${tsErrMark}</button>`
        : '';
      this.setupSwitcherEl.innerHTML = setupBtns + toolSetupBtn;
      this.setupSwitcherEl.querySelectorAll('[data-gc-setup]').forEach((btn) => {
        btn.addEventListener('click', () => {
          this._selectedGcodeSetup = btn.dataset.gcSetup;
          this._renderGcode();
        });
      });
    } else if (hasToolSetupTab) {
      isMultiSetupBar = true;
      const mainLabel = escapeHtml(this.lastCompile?.controller || 'production');
      const mainActive = this._selectedGcodeSetup !== 'tool_setup' ? 'active' : '';
      const setupActive = this._selectedGcodeSetup === 'tool_setup' ? 'active' : '';
      const mainHasErr = Array.from(failedKeys).some((k) => k !== 'tool_setup');
      const mainErrCls = mainHasErr ? 'has-gc-error' : '';
      this.setupSwitcherEl.innerHTML =
        `<button type="button" class="setup-switch-btn ${mainActive} ${mainErrCls}" data-gc-setup="">Production (${mainLabel})${mainHasErr ? ' !' : ''}</button>` +
        `<button type="button" class="setup-switch-btn ${setupActive} ${tsErrCls}" data-gc-setup="tool_setup" title="One-time Tool Touch-Off Setup Program — run once before production">Tool Setup (One-Time)${tsErrMark}</button>`;
      this.setupSwitcherEl.querySelectorAll('[data-gc-setup]').forEach((btn) => {
        btn.addEventListener('click', () => {
          this._selectedGcodeSetup = btn.dataset.gcSetup || null;
          this._renderGcode();
        });
      });
    } else {
      this.setupSwitcherEl.innerHTML = `<span class="setup-pill">${escapeHtml(this.lastCompile?.controller || 'lathe')}</span>`;
    }
    if (this.gcodeToolbarEl) {
      this.gcodeToolbarEl.classList.toggle('has-multi-setup', isMultiSetupBar);
    }

    this._renderGcodeVerificationBanner(gv);

    const ncText = this._getActiveGcodeString();
    const lines = ncText ? ncText.split('\n') : [];
    const certFailed = Boolean(this.lastCertification && this.lastCertification.status === 'failed');
    const certFailCount = certFailed ? (this.lastCertification?.failures?.length || 1) : 0;
    badgeEl.className = 'tab-badge';
    if ((gv && !gv.ok) || certFailed) {
      const totalErr = (gv && !gv.ok ? (gv.error_count || 1) : 0) + certFailCount;
      badgeEl.textContent = `${totalErr} ERR`;
      badgeEl.classList.add('has-errors');
    } else if (gv && gv.ok) {
      badgeEl.textContent = `${lines.length}L ✓`;
      badgeEl.classList.add('is-clean');
    } else {
      badgeEl.textContent = `${lines.length}L`;
    }

    if (this.downloadGcodeBtnEl) this.downloadGcodeBtnEl.disabled = !ncText;
    if (this.mGcodeDownloadBtnEl) this.mGcodeDownloadBtnEl.disabled = !ncText;

    if (this._selectedGcodeSetup === 'tool_setup' && !ncText) {
      this.traceBannerEl.classList.remove('visible');
      this.traceBannerEl.classList.remove('is-mobile-explicit');
      this.gcodeViewerEl.innerHTML =
        '<div class="empty-state ts-empty-state">All tools marked Already Set &mdash; click any tool chip above to include it in the one-time Tool Setup program.</div>';
      this._lastActiveGcodeRowEl = null;
      this._renderedGcodeProgramKey = 'tool_setup';
      return;
    }

    const activeProgKey = this._getActiveGcodeProgramKey();
    this._renderedGcodeProgramKey = activeProgKey;
    const activeSimLine =
      this._activeSimGcodeLine &&
      this._activeSimGcodeLine.line > 0 &&
      (this._activeSimGcodeLine.programKey === activeProgKey ||
        (activeProgKey === 'main' && (!this._activeSimGcodeLine.programKey || this._activeSimGcodeLine.programKey === 'main' || this._activeSimGcodeLine.programKey === 'setup_1')))
        ? this._activeSimGcodeLine.line
        : null;
    const issuesByLine = new Map();
    for (const iss of gv?.issues || []) {
      if (iss.program_key === activeProgKey && iss.gcode_line > 0) {
        if (!issuesByLine.has(iss.gcode_line)) {
          issuesByLine.set(iss.gcode_line, []);
        }
        issuesByLine.get(iss.gcode_line).push(iss);
      }
    }
    for (const fail of this.lastCertification?.failures || []) {
      const fSetup = fail.setup || 'main';
      const matchesSetup =
        fSetup === activeProgKey ||
        (activeProgKey === 'main' && (fSetup === 'setup_1' || fSetup === 'main')) ||
        (typeof gc === 'string' && fSetup !== 'compile');
      if (matchesSetup && fail.line > 0) {
        if (!issuesByLine.has(fail.line)) {
          issuesByLine.set(fail.line, []);
        }
        issuesByLine.get(fail.line).push({
          severity: 'error',
          code: fail.code || 'SAFETY_VIOLATION',
          message: fail.message || 'Formal certification violation',
        });
      }
    }

    const activeSetupIdx = this._getActiveGcodeSetupIndex();
    const allEntries = this.lastCompile?.source_map?.entries || [];
    const tracedSpans =
      this._selectedGcodeSetup !== 'tool_setup' &&
      this.selectedTrace &&
      this.selectedTrace.setup_index === activeSetupIdx
        ? allEntries.filter(
            (e) =>
              e.setup_index === activeSetupIdx &&
              e.step_index === this.selectedTrace.step_index
          )
        : [];
    const tr = tracedSpans[0] || null;

    if (tr) {
      this.traceBannerEl.classList.add('visible');
      this.traceBannerEl.classList.toggle('is-mobile-explicit', Boolean(this._mobileGcodeTraceExplicit));
      const spansTxt = tracedSpans
        .map((s) => `L${s.gcode_start_line}–L${s.gcode_end_line}`)
        .join(', ');
      this.traceBannerTextEl.textContent = `Traced: ${tr.setup_title || `Setup ${tr.setup_index}`} → "${tr.step_title || `Step ${tr.step_index}`}" (ClearNC L${tr.source_line} ⇄ NC ${spansTxt})`;
    } else {
      this.traceBannerEl.classList.remove('visible');
      this.traceBannerEl.classList.remove('is-mobile-explicit');
    }

    this.gcodeViewerEl.innerHTML = lines
      .map((line, i) => {
        const ln = i + 1;
        const isTraced = tracedSpans.some(
          (s) => ln >= s.gcode_start_line && ln <= s.gcode_end_line
        );
        const isSimActive = activeSimLine === ln;
        const lineIssues = issuesByLine.get(ln) || [];
        const hasErr = lineIssues.some((x) => x.severity === 'error');
        const hasWarn = !hasErr && lineIssues.length > 0;
        const cls = [
          'gcode-row',
          isTraced ? 'is-traced' : '',
          isSimActive ? 'is-sim-active' : '',
          hasErr ? 'is-gc-error' : '',
          hasWarn ? 'is-gc-warn' : '',
        ]
          .filter(Boolean)
          .join(' ');
        const errPill = lineIssues.length
          ? `<span class="gcode-row-err" title="${escapeHtml(lineIssues.map((x) => `[${x.code}] ${x.message}`).join(' | '))}">&#9888; ${escapeHtml(lineIssues[0].code)}: ${escapeHtml(lineIssues[0].message)}</span>`
          : '';
        return `<div class="${cls}" data-gc-line="${ln}"><span class="gcode-ln">${ln}</span><span class="gcode-code">${highlightGcodeLine(line)}</span>${errPill}</div>`;
      })
      .join('');

    this.gcodeViewerEl.querySelectorAll('.gcode-row').forEach((row) => {
      row.addEventListener('click', () => {
        const ln = Number(row.dataset.gcLine);
        this._mobileGcodeTraceExplicit = true;
        this._traceFromGcodeLine(ln);
      });
    });
    this._lastActiveGcodeRowEl =
      this.gcodeViewerEl.querySelector('.gcode-row.is-sim-active') || null;
  }

  _onSimGcodeLineActive({ setup_index, program_key, gcode_line, playing = false, jump = false }) {
    if (jump && gcode_line > 0) {
      const targetKey = program_key || `setup_${setup_index || 1}`;
      this._activeSimGcodeLine = {
        setupIndex: setup_index,
        programKey: targetKey,
        line: gcode_line,
      };
      const gc = this.lastCompile?.gcode;
      if (gc && typeof gc === 'object' && targetKey) {
        if (Object.prototype.hasOwnProperty.call(gc, targetKey)) {
          this._selectedGcodeSetup = targetKey;
        } else {
          const keys = Object.keys(gc);
          const ciMatch = keys.find((k) => k.toLowerCase() === String(targetKey).toLowerCase());
          if (ciMatch) this._selectedGcodeSetup = ciMatch;
        }
      }
      if (this._layout === 'code') {
        this._layout = 'both';
        this._applyLayout({ save: true });
      }
      this._markPanelDirty('gcode');
      this._switchTab('gcode');
      return;
    }

    this._activeSimGcodeLine =
      gcode_line > 0
        ? {
            setupIndex: setup_index,
            programKey: program_key || `setup_${setup_index || 1}`,
            line: gcode_line,
          }
        : null;

    const gc = this.lastCompile?.gcode;
    if (
      this._activeSimGcodeLine &&
      gc &&
      typeof gc === 'object' &&
      this._activeSimGcodeLine.programKey &&
      Object.prototype.hasOwnProperty.call(gc, this._activeSimGcodeLine.programKey) &&
      this._selectedGcodeSetup !== this._activeSimGcodeLine.programKey
    ) {
      this._selectedGcodeSetup = this._activeSimGcodeLine.programKey;
      this._markPanelDirty('gcode');
    }

    const gcodeVisible = this._isRightPaneVisible() && this._activeTab === 'gcode';
    if (gcodeVisible) {
      if (this._dirtyPanels.gcode || this._renderedGcodeProgramKey !== this._getActiveGcodeProgramKey()) {
        this._renderGcode();
      }
      this._syncActiveGcodeLineHighlight({ scroll: true, playing });
    } else if (this._renderedGcodeProgramKey === this._getActiveGcodeProgramKey()) {
      // Fast O(1) class swap on already-rendered DOM rows so switching tabs is instantaneous
      this._syncActiveGcodeLineHighlight({ scroll: false, playing });
    }
  }

  _syncActiveGcodeLineHighlight({ scroll = false, playing = false, forceScroll = false } = {}) {
    if (!this.gcodeViewerEl) return;
    if (this._lastActiveGcodeRowEl) {
      this._lastActiveGcodeRowEl.classList.remove('is-sim-active');
      this._lastActiveGcodeRowEl = null;
    }
    const active = this._activeSimGcodeLine;
    if (!active || !active.line) return;
    const activeProgKey = this._getActiveGcodeProgramKey();
    const matchesProg =
      active.programKey === activeProgKey ||
      (activeProgKey === 'main' && (!active.programKey || active.programKey === 'main' || active.programKey === 'setup_1'));
    if (!matchesProg) return;

    const row = this.gcodeViewerEl.querySelector(`[data-gc-line="${active.line}"]`);
    if (!row) return;
    row.classList.add('is-sim-active');
    this._lastActiveGcodeRowEl = row;

    if (!scroll || !this._isRightPaneVisible() || this._activeTab !== 'gcode') return;
    const now = performance.now();
    if (!forceScroll && now < this._gcodeUserScrollUntil) return;
    const minGap = playing ? 180 : 60;
    if (!forceScroll && now - this._lastGcodeAutoScrollTs < minGap) return;

    const box = this.gcodeViewerEl;
    const boxRect = box.getBoundingClientRect();
    const rowRect = row.getBoundingClientRect();
    const margin = Math.min(36, boxRect.height * 0.18);
    const inView =
      rowRect.top >= boxRect.top + margin &&
      rowRect.bottom <= boxRect.bottom - margin;
    if (!inView || forceScroll) {
      this._lastGcodeAutoScrollTs = now;
      const dist = Math.abs(
        (rowRect.top + rowRect.height * 0.5) - (boxRect.top + boxRect.height * 0.5)
      );
      row.scrollIntoView({
        block: 'center',
        behavior: (forceScroll || playing || dist > 1200) ? 'auto' : 'smooth',
      });
    }
  }

  _scrollGcodeToLine(lineNum, { flash = false } = {}) {
    if (!lineNum) return;
    const row = this.gcodeViewerEl.querySelector(`[data-gc-line="${lineNum}"]`);
    if (row) {
      const boxRect = this.gcodeViewerEl.getBoundingClientRect();
      const rowRect = row.getBoundingClientRect();
      const dist = Math.abs(
        (rowRect.top + rowRect.height * 0.5) - (boxRect.top + boxRect.height * 0.5)
      );
      row.scrollIntoView({ block: 'center', behavior: dist > 1200 ? 'auto' : 'smooth' });
      if (flash) {
        row.classList.remove('is-cert-jump');
        void row.offsetWidth;
        row.classList.add('is-cert-jump');
      }
    }
  }

  /* ===== DIAGNOSTICS PANEL ===== */

  _renderDiagnostics(diags = []) {
    this._dirtyPanels.diagnostics = false;
    this._updateDiagnosticsBadge(diags);
    const errCount = diags.filter((d) => d.severity === 'error').length;
    const warnCount = diags.filter((d) => d.severity === 'warning').length;

    const cert = this.lastCertification;
    const certFailed = Boolean(cert && cert.status === 'failed');
    const gv = this.lastCompile?.gcode_verification || null;
    const gvFailed = Boolean(gv && !gv.ok);

    if (diags.length === 0 && !certFailed) {
      const gcBullet = gv?.ok
        ? `<li>Post-G-code replay verified (${gv.total_replayed_moves} moves, 0 crashes, max &Delta; ${Number(gv.max_deviation_mm || 0).toFixed(3)}mm)</li>`
        : '';
      const certBullet = cert?.status === 'certified'
        ? `<li>Formal safety certification passed via ${escapeHtml(cert.engine_label || (cert.engine === 'lean4_kernel' ? 'Lean 4 Proof Kernel' : 'Browser WASM Safety Gate'))} (${cert.sections_checked ?? 1} setup${cert.sections_checked === 1 ? '' : 's'}, ${cert.blocks_checked ?? 0} blocks)</li>`
        : '';
      this.diagListEl.innerHTML = `
        <div class="clean-card">
          <strong>All ClearNC safety &amp; unit checks passed (0 errors, 0 warnings)</strong>
          <ul class="clean-checks">
            <li>Explicit physical unit dimensions verified (no mm/dia/rad/RPM mixups)</li>
            <li>Tool geometry, center-cutting entry, and workholding keep-out zones verified</li>
            <li>Spindle speed limits and controller post-processor invariants satisfied</li>
            ${gcBullet}
            ${certBullet}
          </ul>
        </div>
      `;
      return;
    }

    const gcIssues = gv?.issues || [];
    const certFailures = certFailed && Array.isArray(cert?.failures) ? cert.failures : [];
    const showActionBar = errCount > 0 || certFailed || gvFailed;
    const canReportCertFailure = hasReportableVerificationFailure(cert, gv);
    const actionBarText = certFailed
      ? `<strong>Formal Certification Failed</strong> (${certFailures.length || 1} violation${certFailures.length === 1 ? '' : 's'})${errCount > 0 ? ` · ${errCount} error${errCount === 1 ? '' : 's'}` : ''}`
      : `<strong>${errCount} error${errCount === 1 ? '' : 's'}</strong> detected${warnCount > 0 ? ` · ${warnCount} warning${warnCount === 1 ? '' : 's'}` : ''} — need help or found a compiler edge case?`;
    const actionBarHtml = showActionBar
      ? `
          <div class="diag-action-bar">
            <span>${actionBarText}</span>
            <div class="gc-verify-actions">
              ${canReportCertFailure ? '<button type="button" class="btn-cert-report-inline" data-action="diag-report-github">Report Failed Verification to GitHub</button>' : ''}
              <button type="button" class="btn-review-inline" data-action="diag-submit-review">Submit for Review</button>
            </div>
          </div>
        `
      : '';

    const setupsMeta = Array.from(this._buildSetupMetaMap().values());
    const hasFilter = this._diagActiveFilters.size > 0;
    const grouped = sortDiagnosticsBySetup(diags, {
      setupsMeta,
      activeFilters: hasFilter ? this._diagActiveFilters : null,
    });
    const totalErrorCount = grouped.totalCounts.error + certFailures.length;
    const totalHighCount = grouped.totalCounts.high;
    const totalAdvCount = grouped.totalCounts.advisory;

    const showCertCards = !hasFilter || this._diagActiveFilters.has('error');
    const certCardsHtml =
      showCertCards && certFailures.length > 0
        ? certFailures
            .map(
              (fail) => `
                <div class="diag-card severity-error" data-cert-fail-setup="${escapeHtml(fail.setup || 'main')}" data-cert-fail-line="${Number(fail.line || 1)}">
                  <div class="diag-top">
                    <span class="diag-code-wrap">
                      <span class="diag-tier-pill is-error">CERT ERROR</span>
                      <span class="diag-code">${escapeHtml(fail.code || 'SAFETY_VIOLATION')}</span>
                    </span>
                    <span class="diag-loc">${escapeHtml(fail.setup || 'main')} L${Number(fail.line || 1)} · View G-Code Line ↗</span>
                  </div>
                  <div class="diag-msg">${escapeHtml(fail.message || 'Safety invariant violated')}</div>
                  ${fail.gcode_line ? `<div class="diag-hint">G-code: <code>${escapeHtml(fail.gcode_line)}</code></div>` : ''}
                </div>
              `
            )
            .join('')
        : '';

    const filterPill = (tierKey, count, label, cls) => {
      const active = this._diagActiveFilters.has(tierKey);
      const dimmed = hasFilter && !active;
      return `<button type="button" class="diag-filter-pill ${cls}${active ? ' is-active' : ''}${dimmed ? ' is-dimmed' : ''}" data-action="toggle-diag-filter" data-tier="${tierKey}" aria-pressed="${active ? 'true' : 'false'}" title="Filter diagnostics by ${label}">${count} ${label}</button>`;
    };

    const groupKeys = grouped.groups.map((g) => g.key);
    const anyCollapsed = groupKeys.some((k) => this._diagCollapsedGroups.has(k));

    const filterBarHtml = `
      <div class="diag-filter-bar" role="toolbar" aria-label="Diagnostics filter and grouping">
        <div class="diag-filter-pills" role="group" aria-label="Filter diagnostics by severity and risk tier">
          ${filterPill('error', totalErrorCount, totalErrorCount === 1 ? 'Error' : 'Errors', 'is-error')}
          ${filterPill('high', totalHighCount, 'High-Risk', 'is-high')}
          ${filterPill('advisory', totalAdvCount, totalAdvCount === 1 ? 'Advisory' : 'Advisories', 'is-advisory')}
          ${hasFilter ? `<button type="button" class="diag-filter-reset-pill" data-action="clear-diag-filter" title="Show all diagnostics">All</button>` : ''}
        </div>
        ${
          groupKeys.length > 1
            ? `<button type="button" class="diag-ctrl-btn" data-action="diag-toggle-all" data-mode="${anyCollapsed ? 'expand' : 'collapse'}">${anyCollapsed ? 'Expand All' : 'Collapse All'}</button>`
            : ''
        }
      </div>
    `;

    const renderGroupCounts = (c) => {
      const bits = [];
      if (c.error > 0) bits.push(`<span class="diag-grp-stat is-error">${c.error} Err</span>`);
      if (c.high > 0) bits.push(`<span class="diag-grp-stat is-high">${c.high} High-Risk</span>`);
      if (c.advisory > 0) bits.push(`<span class="diag-grp-stat is-advisory">${c.advisory} Adv</span>`);
      return bits.join('<span class="ph-dot-sep">·</span>');
    };

    const groupsHtml =
      grouped.groups.length === 0 && !certCardsHtml
        ? `
          <div class="diag-empty-filter">
            <span>No diagnostics match the active filter.</span>
            <button type="button" class="diag-filter-reset-pill" data-action="clear-diag-filter">Show All</button>
          </div>
        `
        : grouped.groups
            .map((grp) => {
              const isCollapsed = this._diagCollapsedGroups.has(grp.key);
              const badgeStr =
                grp.setupIndex > 0
                  ? formatSetupBadge(grp.setupIndex, {
                      workOffset: grp.workOffset,
                      orientation: grp.orientation,
                    })
                  : 'Program / Global';
              const grpRiskCls =
                grp.counts.error > 0
                  ? 'has-error'
                  : grp.counts.high > 0
                    ? 'has-high'
                    : 'has-advisory';

              const cardsHtml = isCollapsed
                ? ''
                : grp.items
                    .map((item) => {
                      const d = item.diag;
                      const sev = d.severity === 'warning' ? 'warning' : d.severity === 'info' ? 'info' : 'error';
                      const tier = item.tier;
                      const tierCls = tier === 'high' ? 'tier-high' : tier === 'advisory' ? 'tier-advisory' : 'tier-error';
                      const tierLabel =
                        tier === 'error'
                          ? 'ERROR'
                          : tier === 'high'
                            ? 'HIGH-RISK SAFETY'
                            : sev === 'info'
                              ? 'INFO'
                              : 'ADVISORY';
                      const line = item.line;
                      const col = d.span?.column || 1;
                      const loc = line > 0 ? `Line ${line}:${col}` : 'Program';
                      const actionTag = item.actionLabel
                        ? `<span class="diag-action-cta ${item.isViseGrip ? 'is-grip' : tierCls}"> · ${escapeHtml(item.actionLabel)}</span>`
                        : '';

                      // Concise hierarchy context inside the setup group (stage + step)
                      const ctxParts = [];
                      if (item.stageName) ctxParts.push(formatStageLabel(item.stageName));
                      if (item.stepIndex > 0 && item.setupIndex > 0) {
                        const stCode = formatStepCode(item.setupIndex, item.stepIndex);
                        ctxParts.push(item.cleanStepTitle ? `${stCode} · ${item.cleanStepTitle}` : stCode);
                      } else if (item.cleanStepTitle) {
                        ctxParts.push(item.cleanStepTitle);
                      }
                      const ctx = ctxParts.join(' · ');

                      return `
                        <div class="diag-card severity-${sev} ${tierCls}"
                             data-diag-idx="${item.origIdx}"
                             data-diag-code="${escapeHtml(d.code || '')}"
                             data-diag-line="${line}"
                             data-diag-col="${col}"
                             data-diag-setup="${escapeHtml(d.setup || '')}"
                             data-diag-setup-idx="${item.setupIndex}">
                          <div class="diag-top">
                            <span class="diag-code-wrap">
                              <span class="diag-tier-pill is-${tier}">${escapeHtml(tierLabel)}</span>
                              ${d.code ? `<span class="diag-code">${escapeHtml(d.code)}</span>` : ''}
                            </span>
                            <span class="diag-loc">${escapeHtml(loc)}${actionTag}</span>
                          </div>
                          <div class="diag-msg">${escapeHtml(d.message)}</div>
                          ${ctx ? `<div class="diag-ctx">${escapeHtml(ctx)}</div>` : ''}
                          ${d.hint ? `<div class="diag-hint">Hint: ${escapeHtml(d.hint)}</div>` : ''}
                        </div>
                      `;
                    })
                    .join('');

              return `
                <div class="diag-setup-group ${grpRiskCls} ${isCollapsed ? 'is-collapsed' : ''}" data-diag-group="${escapeHtml(grp.key)}">
                  <button type="button" class="diag-setup-hdr" data-action="diag-toggle-group" data-group-key="${escapeHtml(grp.key)}" aria-expanded="${isCollapsed ? 'false' : 'true'}">
                    <span class="diag-setup-hdr-left">
                      <span class="tl-chev">${isCollapsed ? '▸' : '▾'}</span>
                      <span class="diag-setup-badge">${escapeHtml(badgeStr)}</span>
                      ${grp.cleanTitle ? `<span class="diag-setup-title">${escapeHtml(grp.cleanTitle)}</span>` : ''}
                    </span>
                    <span class="diag-setup-hdr-right">${renderGroupCounts(grp.counts)}</span>
                  </button>
                  ${isCollapsed ? '' : `<div class="diag-setup-cards">${cardsHtml}</div>`}
                </div>
              `;
            })
            .join('');

    this.diagListEl.innerHTML = actionBarHtml + filterBarHtml + certCardsHtml + groupsHtml;

    // Filter pills
    this.diagListEl.querySelectorAll('[data-action="toggle-diag-filter"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const tier = btn.dataset.tier;
        if (!tier) return;
        this._diagActiveFilters = toggleFilterSet(this._diagActiveFilters, tier);
        // Ensure surviving setup groups expand when a filter is activated
        if (this._diagActiveFilters.size > 0) {
          this._diagCollapsedGroups.clear();
        }
        this._renderDiagnostics(diags);
      });
    });

    this.diagListEl.querySelectorAll('[data-action="clear-diag-filter"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this._diagActiveFilters.clear();
        this._renderDiagnostics(diags);
      });
    });

    this.diagListEl.querySelector('[data-action="diag-toggle-all"]')?.addEventListener('click', (e) => {
      const mode = e.currentTarget.dataset.mode;
      if (mode === 'expand') {
        for (const k of groupKeys) this._diagCollapsedGroups.delete(k);
      } else {
        for (const k of groupKeys) this._diagCollapsedGroups.add(k);
      }
      this._renderDiagnostics(diags);
    });

    this.diagListEl.querySelectorAll('[data-action="diag-toggle-group"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.groupKey;
        if (!key) return;
        if (this._diagCollapsedGroups.has(key)) {
          this._diagCollapsedGroups.delete(key);
        } else {
          this._diagCollapsedGroups.add(key);
        }
        this._renderDiagnostics(diags);
      });
    });

    this.diagListEl.querySelector('[data-action="diag-report-github"]')?.addEventListener('click', () => {
      this._reportVerificationFailureToGitHub();
    });
    this.diagListEl.querySelector('[data-action="diag-submit-review"]')?.addEventListener('click', () => {
      this._openReviewModal();
    });

    this.diagListEl.querySelectorAll('.diag-card[data-cert-fail-setup]').forEach((card) => {
      card.addEventListener('click', () => {
        const setup = card.dataset.certFailSetup || 'main';
        const ln = Number(card.dataset.certFailLine || 0);
        if (setup === 'compile') {
          if (ln > 0) this.editor?.scrollToLine(ln, { focus: this._mode === 'edit', col: 1 });
        } else {
          this._jumpToGcodeIssue(setup, ln);
        }
      });
    });

    this.diagListEl.querySelectorAll('.diag-card[data-diag-idx]').forEach((card) => {
      card.addEventListener('click', () => {
        const ln = Number(card.dataset.diagLine);
        const col = Number(card.dataset.diagCol) || 1;
        const code = card.dataset.diagCode || '';
        const setupIdx = Number(card.dataset.diagSetupIdx) || 0;
        const diagIdx = Number(card.dataset.diagIdx);
        const diagObj = Number.isInteger(diagIdx) ? diags[diagIdx] : null;
        const isGrip = isViseGripDiagnostic(diagObj);

        if (ln > 0) {
          this.editor.scrollToLine(ln, { focus: this._mode === 'edit', col });
        }
        // Clicking a CNC-GC* diagnostic jumps straight to the failing G-code line!
        if (code.startsWith('CNC-GC')) {
          const setupTxt = card.dataset.diagSetup || '';
          const m = setupTxt.match(/^(\S+)\s+\(NC L(\d+)\)$/);
          if (m) {
            this._jumpToGcodeIssue(m[1], Number(m[2]));
            return;
          }
          const first = gcIssues.find((x) => x.code === code) || gcIssues[0];
          if (first) {
            this._jumpToGcodeIssue(first.program_key, first.gcode_line);
            return;
          }
        }
        // Workholding grip warning (CNC-SIM06 / kind === 'vise_grip') jumps cleanly to that Setup in Visualize!
        if (isGrip && this.visualizer && this.lastSimulation) {
          if (this._uiMode === 'mobile') this._setMobileTab('3d');
          if (diagObj?.location) {
            this._pendingVisualizerJump = { type: 'diag', diag: diagObj };
            this._switchTab('visualize');
            if (this._pendingVisualizerJump?.type === 'diag') {
              this._pendingVisualizerJump = null;
              this.visualizer.focusDiagnostic(diagObj);
            }
          } else if (setupIdx > 0) {
            this._pendingVisualizerJump = { type: 'step', setupIndex: setupIdx, stepIndex: 1 };
            this._switchTab('visualize');
            if (this._pendingVisualizerJump?.type === 'step') {
              this._pendingVisualizerJump = null;
              this.visualizer.jumpToStep(setupIdx, 1);
            }
          } else {
            this._switchTab('visualize');
          }
          return;
        }
        // Clicking a CNC-SIM* collision diagnostic jumps the visualizer directly to that crash frame!
        if (code.startsWith('CNC-SIM') && this.visualizer && this.lastSimulation?.collisions?.length) {
          const match =
            this.lastSimulation.collisions.find((c) => c.code === code && c.source_line === ln) ||
            this.lastSimulation.collisions.find((c) => c.source_line === ln) ||
            this.lastSimulation.collisions[0];
          if (match) {
            if (this._uiMode === 'mobile') this._setMobileTab('3d');
            this._switchTab('visualize');
            this.visualizer.jumpToCollision(match);
            return;
          }
        }
        // Clicking any diagnostic with spatial 2D/3D location focuses it in the visualizer!
        if (diagObj?.location && this.visualizer && this.lastSimulation) {
          if (this._uiMode === 'mobile') this._setMobileTab('3d');
          this._pendingVisualizerJump = { type: 'diag', diag: diagObj };
          this._switchTab('visualize');
          if (this._pendingVisualizerJump?.type === 'diag') {
            this._pendingVisualizerJump = null;
            this.visualizer.focusDiagnostic(diagObj);
          }
          return;
        }
        if (this._uiMode === 'mobile' && ln > 0) {
          this._setMobileTab('code');
        }
      });
    });
  }

  /* ===== LOCAL-FIRST WORKSPACE, TABS, REVIEW & EXPORT SAFETY GUARD ===== */

  _getActiveWorkspaceFile() {
    if (this._teamMode && this._activeTeamFile) {
      return this._activeTeamFile;
    }
    const id = this.workspace?.getActiveTabId?.();
    return id ? this.workspace.getFile(id) : null;
  }

  _getCurrentTabKey() {
    if (this._teamMode && this._activeTeamFile) {
      return `team:${this._activeTeamFile.scope}:${this._activeTeamFile.id}`;
    }
    const activeId = this.workspace?.getActiveTabId?.();
    if (activeId) return `file:${activeId}`;
    if (this._activeExampleId) return `ex:${this._activeExampleId}`;
    return null;
  }

  _saveCurrentViewState() {
    const key = this._getCurrentTabKey();
    if (!key || !this.editor?.getViewState) return;
    this._viewStates.set(key, this.editor.getViewState());
  }

  _restoreViewState(key) {
    if (!key || !this.editor?.setViewState) return;
    const st = this._viewStates.get(key);
    if (!st) return;
    requestAnimationFrame(() => {
      this.editor?.setViewState?.(st, { focus: false });
    });
  }

  _syncSidebarVisibility() {
    if (!this.wsSidebarEl || !this.toggleSidebarBtnEl) return;
    this.wsSidebarEl.classList.toggle('is-collapsed', !this._sidebarOpen);
    this.wsSidebarResizerEl?.classList.toggle('is-hidden', !this._sidebarOpen);
    this.toggleSidebarBtnEl.classList.toggle('is-active', this._sidebarOpen);
    this.toggleSidebarBtnEl.setAttribute('aria-pressed', this._sidebarOpen ? 'true' : 'false');
    this._applyFilesPanelWidth({ relayout: false });
    this._scheduleFilesPanelRelayout();
  }

  _setNewMenuOpen(open) {
    if (!this.wsNewWrapEl) return;
    this.wsNewWrapEl.classList.toggle('is-open', open);
    const btn = this.wsNewWrapEl.querySelector('[data-action="ws-new-toggle"]');
    if (btn) btn.setAttribute('aria-expanded', open ? 'true' : 'false');
  }

  _syncExampleEditBar() {
    if (!this.exampleEditBarEl) return;
    const hasActiveFile = this._teamMode
      ? Boolean(this._activeTeamFile)
      : Boolean(this.workspace?.getActiveTabId?.());
    const showRaw = Boolean(this._activeExampleId && !hasActiveFile && this._exampleDirty);
    if (!showRaw) {
      this._mobileExampleBarDismissed = false;
    }
    const show = showRaw && !(this._uiMode === 'mobile' && this._mobileExampleBarDismissed);
    this.exampleEditBarEl.style.display = show ? 'flex' : 'none';
    if (!show) return;
    if (this._teamMode) {
      if (this.exampleEditTextEl) {
        this.exampleEditTextEl.textContent =
          this._uiMode === 'mobile'
            ? 'Built-in example edited'
            : 'Editing built-in example — Save a copy to My Personal or Shared Team to keep your changes.';
      }
      if (this.exampleEditActionsEl) {
        this.exampleEditActionsEl.innerHTML = `
          <button type="button" class="btn btn-primary" style="height:22px;font-size:11px;padding:0 8px;" data-action="team-fork-example-personal">Save to Personal</button>
          <button type="button" class="btn" style="height:22px;font-size:11px;padding:0 8px;" data-action="team-fork-example-shared">Save to Shared</button>
        `;
      }
    } else if (this.exampleEditTextEl) {
      this.exampleEditTextEl.textContent =
        this._uiMode === 'mobile'
          ? 'Built-in example'
          : 'Editing built-in example — Save a copy to My Programs so your edits are kept locally.';
    }
  }

  _persistActiveFileMeta() {
    const activeId = this.workspace?.getActiveTabId?.();
    if (!activeId) return;
    this.workspace
      .updateFile(
        activeId,
        {
          controller: this._getEffectiveController(),
          pickupMode: this._pickupMode,
          optimize: this._optimizeToolChanges,
        },
        { debounceMs: 200 }
      )
      .catch(() => {});
  }

  async _createNewProgram(flavor = 'mill_3axis') {
    const validFlavor = NEW_TEMPLATES[flavor] ? flavor : 'mill_3axis';
    const defaultNames = {
      mill_3axis: 'new_3axis_part.cnc',
      mill_5axis: 'new_5axis_part.cnc',
      lathe: 'new_lathe_part.cnc',
      mill_turn: 'new_millturn_part.cnc',
    };
    const rec = await this.workspace.createFile({
      name: defaultNames[validFlavor] || 'untitled.cnc',
      source: NEW_TEMPLATES[validFlavor],
      flavor: validFlavor,
      controller: '',
      pickupMode: this._pickupMode,
      optimize: this._optimizeToolChanges,
    });
    await this._activateWorkspaceFile(rec.id);
    if (this._uiMode === 'mobile') {
      this._setMobileTab('code');
      this._showToast(`Created ${rec.name}`, {
        actionLabel: '3D',
        onAction: () => this._setMobileTab('3d'),
      });
    } else {
      this._showToast(`Created ${rec.name} in My Programs`);
    }
  }

  async _activateWorkspaceFile(id, { compile = true } = {}) {
    const file = this.workspace.getFile(id);
    if (!file) return;
    this._saveCurrentViewState();
    await this.workspace.flush();
    await this.workspace.openTab(id, { activate: true });

    this._activeExampleId = null;
    this._exampleDirty = false;
    this._saveState = 'saved';
    this._activeFileOwnerKey = `file:${id}`;
    if (this.exampleSelectEl) this.exampleSelectEl.value = '';
    this.visualizer?.setTargetCadMesh?.(this._stepCadMeshes.get(id) || null, {
      ownerKey: this._activeFileOwnerKey,
      deferDeviation: Boolean(compile),
    });

    // Restore per-file target machine cleanly (tool_order & datum pickup are controlled by ClearNC source / Setup presets)
    this._controller = file.controller || '';

    this.setSource(file.source, { compile });
    this._restoreViewState(`file:${file.id}`);
    this._renderEditorTabs();
    this._renderWorkspaceSidebar();
    this._syncExampleEditBar();
  }

  async _closeWorkspaceTab(id) {
    this._saveCurrentViewState();
    await this.workspace.flush();
    const wasActive = this.workspace.getActiveTabId() === id;
    const { activeTabId } = await this.workspace.closeTab(id);
    this._viewStates.delete(`file:${id}`);

    if (wasActive) {
      if (activeTabId) {
        await this._activateWorkspaceFile(activeTabId);
      } else {
        const fallback =
          this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
        if (fallback) {
          this.loadExample(fallback.id);
        } else {
          this._renderEditorTabs();
          this._renderWorkspaceSidebar();
        }
      }
    } else {
      this._renderEditorTabs();
      this._renderWorkspaceSidebar();
    }
  }

  async _forkCurrentExample() {
    const ex = this.examples.find((e) => e.id === this._activeExampleId);
    const savedView = this.editor?.getViewState?.() || null;
    const rec = await this.workspace.forkExample(
      {
        id: ex?.id || 'custom_example',
        name: ex?.name || this.programCtx.programName || 'my_program',
        flavor: this.programCtx.flavor || ex?.flavor || 'mill_3axis',
        source: this.source,
      },
      {
        controller: this._getEffectiveController(),
        pickupMode: this._pickupMode,
        optimize: this._optimizeToolChanges,
      }
    );
    if (savedView) {
      this._viewStates.set(`file:${rec.id}`, savedView);
    }
    await this._activateWorkspaceFile(rec.id);
    this._showToast(`Saved copy "${rec.name}" to My Programs`);
  }

  async _importCncFileObjects(files, { silent = false } = {}) {
    if (this._teamMode && this._teamUser) {
      return this._importCncFilesToTeam(files, { silent });
    }
    const created = [];
    for (const file of files) {
      try {
        const text = await file.text();
        const parsed = parseImportedCncFile(file.name, text);
        const rec = await this.workspace.createFile({
          name: parsed.name,
          source: parsed.source,
          flavor: parsed.flavor,
          controller: '',
          pickupMode: this._pickupMode,
          optimize: this._optimizeToolChanges,
          activate: false,
        });
        created.push(rec);
      } catch (_e) { /* skip unreadable file */ }
    }
    if (created.length > 0) {
      await this._activateWorkspaceFile(created[0].id);
      if (!silent) {
        this._showToast(
          created.length === 1
            ? `Imported "${created[0].name}" into My Programs`
            : `Imported ${created.length} .cnc files into My Programs`
        );
      }
    }
    return created;
  }

  async _commitInlineRename(id, rawName) {
    if (!id || this._renamingFileId !== id) return;
    this._renamingFileId = null;
    const trimmed = String(rawName || '').trim();
    if (trimmed) {
      const updated = await this.workspace.renameFile(id, trimmed);
      if (updated) this._showToast(`Renamed to ${updated.name}`);
    }
    this._renderWorkspaceSidebar();
    this._renderEditorTabs();
  }

  _confirmDeleteWorkspaceFile(rec) {
    this._openConfirmModal({
      title: 'Delete Local Program?',
      danger: true,
      bodyHtml: `<p style="margin:0;">Delete <strong>${escapeHtml(rec.name)}</strong> from your browser&rsquo;s My Programs?</p><p style="margin:0;font-size:11.5px;">This cannot be undone unless you have a workspace JSON backup or downloaded <code>.cnc</code> file.</p>`,
      actions: [
        { label: 'Cancel', cls: 'btn', onClick: () => this._closeConfirmModal() },
        {
          label: 'Delete Program',
          cls: 'btn btn-danger-outline',
          onClick: async () => {
            this._closeConfirmModal();
            const wasActive = this.workspace.getActiveTabId() === rec.id;
            await this.workspace.deleteFile(rec.id);
            this._viewStates.delete(`file:${rec.id}`);
            const nextId = this.workspace.getActiveTabId();
            if (wasActive) {
              if (nextId) {
                await this._activateWorkspaceFile(nextId);
              } else {
                const fallback =
                  this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
                if (fallback) this.loadExample(fallback.id);
              }
            }
            this._renderWorkspaceSidebar();
            this._renderEditorTabs();
            this._showToast(`Deleted ${rec.name}`);
          },
        },
      ],
    });
  }

  _matchesMobileFileFilter(item) {
    if (this._uiMode !== 'mobile') return true;
    const f = this._mobileFilesFilter || 'all';
    if (f !== 'all') {
      const fl = String(item?.flavor || 'mill_3axis').toLowerCase();
      if (f === 'mill_3axis' && fl !== 'mill_3axis') return false;
      if (f === 'mill_5axis' && fl !== 'mill_5axis') return false;
      if (f === 'lathe' && fl !== 'lathe' && fl !== 'mill_turn') return false;
      if (f === 'edm' && !fl.includes('edm')) return false;
    }
    const q = (this._mobileFilesSearch || '').trim().toLowerCase();
    if (q) {
      const hay = [
        item?.name,
        item?.filename,
        item?.id,
        item?.folder,
        item?.flavor,
        item?.description,
      ]
        .filter(Boolean)
        .join(' ')
        .toLowerCase();
      if (!hay.includes(q)) return false;
    }
    return true;
  }

  _renderWorkspaceSidebar() {
    if (this._teamMode) {
      this._renderTeamSidebar();
      return;
    }
    if (!this.wsMyListEl || !this.wsExListEl) return;
    const allFiles = this.workspace?.isInitialized ? this.workspace.listFiles() : [];
    const files = allFiles.filter((f) => this._matchesMobileFileFilter(f));
    const filteredExamples = this.examples.filter((ex) => this._matchesMobileFileFilter(ex));
    const activeFileId = this.workspace?.getActiveTabId?.() || null;

    if (this.wsMyCountEl) this.wsMyCountEl.textContent = String(allFiles.length);
    if (this.filesCountBadgeEl) this.filesCountBadgeEl.textContent = String(allFiles.length);
    if (this.wsExCountEl) this.wsExCountEl.textContent = String(this.examples.length);
    if (this.wsMyProgramsSectionEl) {
      this.wsMyProgramsSectionEl.classList.toggle('is-m-collapsed', Boolean(this._mobileMyProgsCollapsed));
      const togBtn = this.wsMyProgramsSectionEl.querySelector('[data-m-action="toggle-my-progs"]');
      if (togBtn) togBtn.setAttribute('aria-expanded', this._mobileMyProgsCollapsed ? 'false' : 'true');
    }

    // Linked local folder status bar
    if (this.wsFolderBarEl) {
      if (this.workspace?.isFolderLinked?.()) {
        const folderName = this.workspace.getLinkedFolderName() || 'Folder';
        this.wsFolderBarEl.style.display = 'flex';
        this.wsFolderBarEl.innerHTML = `
          <span class="ws-folder-name" title="Synced with local folder: ${escapeHtml(folderName)}">&#128193; ${escapeHtml(folderName)}</span>
          <span class="ws-folder-actions">
            <button type="button" class="ws-folder-btn" data-folder-action="refresh" title="Refresh .cnc files from disk">&#8635;</button>
            <button type="button" class="ws-folder-btn" data-folder-action="unlink" title="Unlink local folder">Unlink</button>
          </span>
        `;
      } else {
        this.wsFolderBarEl.style.display = 'none';
      }
    }

    // "My Programs" list
    if (files.length === 0) {
      if (this._uiMode === 'mobile') {
        this.wsMyListEl.innerHTML =
          allFiles.length === 0
            ? '<div class="ws-empty m-ws-empty-compact">No saved programs yet &middot; Tap <strong>+ New</strong> or fork an example</div>'
            : '<div class="ws-empty m-ws-empty-compact">No saved programs match this filter</div>';
      } else {
        this.wsMyListEl.innerHTML =
          '<div class="ws-empty">No saved programs yet.<br>Click <strong>+ New</strong>, drop a <code>.cnc</code> file here, or <strong>Fork</strong> an example below.</div>';
      }
    } else {
      this.wsMyListEl.innerHTML = files
        .map((f) =>
          this._renderLocalFileRowHtml(f, {
            isActive: f.id === activeFileId,
            isRenaming: f.id === this._renamingFileId,
          })
        )
        .join('');
    }

    // "Built-in Examples" list
    if (filteredExamples.length === 0) {
      this.wsExListEl.innerHTML =
        '<div class="ws-empty m-ws-empty-compact">No examples match this filter</div>';
    } else {
      this.wsExListEl.innerHTML = filteredExamples
        .map((ex) =>
          this._renderExampleRowHtml(ex, {
            isActive: !activeFileId && this._activeExampleId === ex.id,
          })
        )
        .join('');
    }
  }

  _renderLocalFileRowHtml(f, { isActive = false, isRenaming = false } = {}) {
    const relTime = formatRelativeTime(f.updatedAt);
    const folderTag = f.folderHandleName ? ' · 📁' : '';
    const metaText = `${relTime || 'Saved locally'}${folderTag}`;
    const menuKey = `local:${f.id}`;
    const isMenuOpen = this._fileContextMenu?.key === menuKey;
    return `
      <div class="ws-file-item ws-local-file-item${isActive ? ' active' : ''}${isMenuOpen ? ' is-menu-open' : ''}"
           data-ws-file-id="${escapeHtml(f.id)}"
           data-ws-file-name="${escapeHtml(f.name)}"
           title="${escapeHtml(f.name)}">
        <div class="ws-file-main">
          ${
            isRenaming
              ? `<input type="text" class="ws-rename-input" data-rename-id="${escapeHtml(f.id)}" value="${escapeHtml(f.name)}" />`
              : `
                <div class="ws-file-row-top">
                  <span class="ws-file-name">${escapeHtml(f.name)}</span>
                  <span class="ws-team-flavor-pill" data-flavor="${escapeHtml(f.flavor || 'mill_3axis')}">${flavorPillLabel(f.flavor)}</span>
                  <button type="button"
                          class="ws-file-menu-trigger${isMenuOpen ? ' is-open' : ''}"
                          draggable="false"
                          data-file-menu-trigger
                          data-file-menu-kind="local"
                          data-file-id="${escapeHtml(f.id)}"
                          data-file-name="${escapeHtml(f.name)}"
                          aria-haspopup="menu"
                          aria-expanded="${isMenuOpen ? 'true' : 'false'}"
                          aria-label="More actions for ${escapeHtml(f.name)}"
                          title="More actions">&#8943;</button>
                </div>
                <div class="ws-file-row-sub">
                  <span class="ws-file-meta">${escapeHtml(metaText)}</span>
                </div>
              `
          }
        </div>
      </div>
    `;
  }

  _renderExampleRowHtml(ex, { isActive = false } = {}) {
    const menuKey = `example:${ex.id}`;
    const isMenuOpen = this._fileContextMenu?.key === menuKey;
    return `
      <div class="ws-file-item ws-example-file-item${isActive ? ' active' : ''}${isMenuOpen ? ' is-menu-open' : ''}"
           data-ws-example-id="${escapeHtml(ex.id)}"
           data-ws-example-name="${escapeHtml(ex.name)}"
           title="${escapeHtml(ex.name)}">
        <div class="ws-file-main">
          <div class="ws-file-row-top">
            <span class="ws-file-name">${escapeHtml(ex.name)}</span>
            <span class="ws-team-flavor-pill" data-flavor="${escapeHtml(ex.flavor || 'mill_3axis')}">${flavorPillLabel(ex.flavor)}</span>
            <button type="button"
                    class="ws-file-menu-trigger${isMenuOpen ? ' is-open' : ''}"
                    draggable="false"
                    data-file-menu-trigger
                    data-file-menu-kind="example"
                    data-example-id="${escapeHtml(ex.id)}"
                    data-file-name="${escapeHtml(ex.name)}"
                    aria-haspopup="menu"
                    aria-expanded="${isMenuOpen ? 'true' : 'false'}"
                    aria-label="More actions for ${escapeHtml(ex.name)}"
                    title="More actions">&#8943;</button>
          </div>
        </div>
      </div>
    `;
  }

  _isActiveTeamViewer() {
    const activeTeam = this.teamClient?.getActiveTeam?.();
    return String(activeTeam?.role || '').toLowerCase() === 'viewer';
  }

  _hasActiveTeamForSharedActions() {
    if (!this._teamMode) return false;
    if (!this._cloudMultiTenant) return true;
    return Boolean(this.teamClient?.activeTeamId);
  }

  _bindFileContextMenuEvents() {
    if (!this.wsSidebarEl) return;

    // Unified capture-phase handler for calm file card `⋯` trigger buttons (Desktop floating menu & Mobile sheet)
    this.wsSidebarEl.addEventListener(
      'click',
      (e) => {
        const trigger = e.target.closest('[data-file-menu-trigger]');
        if (!trigger) return;
        e.preventDefault();
        e.stopPropagation();
        if (this._uiMode === 'mobile') {
          this._openMobileFileActions(trigger);
          return;
        }
        this._toggleFileContextMenuFromTrigger(trigger);
      },
      true
    );

    // Right-click context menu on any sidebar file card (Shared, Personal, Local, Example)
    this.wsSidebarEl.addEventListener('contextmenu', (e) => {
      if (e.target.closest('.ws-rename-input, input, textarea')) return;
      const teamRow = e.target.closest('[data-team-file-id]');
      if (teamRow) {
        e.preventDefault();
        e.stopPropagation();
        const triggerEl = teamRow.querySelector('[data-file-menu-trigger]');
        this._openFileContextMenu({
          kind: 'team',
          scope: teamRow.dataset.teamFileScope || 'personal',
          fileId: teamRow.dataset.teamFileId || '',
          fileName: teamRow.dataset.teamFileName || 'program.cnc',
          triggerEl,
          point: { x: e.clientX, y: e.clientY },
        });
        return;
      }
      const localRow = e.target.closest('[data-ws-file-id]');
      if (localRow) {
        e.preventDefault();
        e.stopPropagation();
        const triggerEl = localRow.querySelector('[data-file-menu-trigger]');
        this._openFileContextMenu({
          kind: 'local',
          fileId: localRow.dataset.wsFileId || '',
          fileName: localRow.dataset.wsFileName || 'program.cnc',
          triggerEl,
          point: { x: e.clientX, y: e.clientY },
        });
        return;
      }
      const exRow = e.target.closest('[data-ws-example-id]');
      if (exRow) {
        e.preventDefault();
        e.stopPropagation();
        const triggerEl = exRow.querySelector('[data-file-menu-trigger]');
        this._openFileContextMenu({
          kind: 'example',
          exampleId: exRow.dataset.wsExampleId || '',
          fileName: exRow.dataset.wsExampleName || 'Example',
          triggerEl,
          point: { x: e.clientX, y: e.clientY },
        });
      }
    });

    if (this.wsFileContextMenuEl) {
      this.wsFileContextMenuEl.addEventListener('click', async (e) => {
        const itemBtn = e.target.closest('[data-ctx-act]');
        if (!itemBtn || itemBtn.disabled) return;
        e.preventDefault();
        e.stopPropagation();
        const act = itemBtn.dataset.ctxAct;
        const ctx = this._fileContextMenu;
        this._closeFileContextMenu({ restoreFocus: false });
        if (!act || !ctx) return;
        if (ctx.kind === 'team') {
          await this._runTeamFileAction(act, ctx.scope, ctx.fileId);
        } else if (ctx.kind === 'local') {
          await this._runLocalFileAction(act, ctx.fileId);
        } else if (ctx.kind === 'example') {
          await this._runExampleAction(act, ctx.exampleId);
        }
      });

      this.wsFileContextMenuEl.addEventListener('keydown', (e) => {
        if (!this._fileContextMenu) return;
        if (e.key === 'Escape') {
          e.preventDefault();
          e.stopPropagation();
          this._closeFileContextMenu({ restoreFocus: true });
          return;
        }
        if (e.key === 'Tab') {
          this._closeFileContextMenu({ restoreFocus: false });
          return;
        }
        const items = Array.from(
          this.wsFileContextMenuEl.querySelectorAll('[role="menuitem"]:not(:disabled)')
        );
        if (items.length === 0) return;
        const curIdx = items.indexOf(this.shadowRoot?.activeElement);
        if (e.key === 'ArrowDown') {
          e.preventDefault();
          items[(curIdx + 1) % items.length]?.focus();
        } else if (e.key === 'ArrowUp') {
          e.preventDefault();
          items[(curIdx - 1 + items.length) % items.length]?.focus();
        } else if (e.key === 'Home') {
          e.preventDefault();
          items[0]?.focus();
        } else if (e.key === 'End') {
          e.preventDefault();
          items[items.length - 1]?.focus();
        }
      });
    }
  }

  _buildContextMenuItemsForTarget({ kind, scope = 'personal', fileId = '' }) {
    if (kind === 'local') {
      return buildFileCardContextMenuItems({ kind: 'local' });
    }
    if (kind === 'example') {
      return buildFileCardContextMenuItems({
        kind: 'example',
        teamMode: Boolean(this._teamMode),
        hasActiveTeam: this._hasActiveTeamForSharedActions(),
        readOnlyViewer: this._isActiveTeamViewer(),
        sharedScopeLabel: this._getSharedScopeLabel(),
      });
    }
    const meta = this.teamClient?.getCachedFileMeta?.(scope, fileId);
    const activeTeam = this.teamClient?.getActiveTeam?.();
    return buildFileCardContextMenuItems({
      kind: 'team',
      scope,
      version: meta?.version || 1,
      supportsVersionHistory: Boolean(this._teamMode && this.teamClient),
      readOnlyViewer: this._isActiveTeamViewer(),
      role: activeTeam?.role || '',
      hasActiveTeam: this._hasActiveTeamForSharedActions(),
      sharedScopeLabel: this._getSharedScopeLabel(),
    });
  }

  _toggleFileContextMenuFromTrigger(trigger) {
    const kind = trigger.dataset.fileMenuKind || 'local';
    const scope = trigger.dataset.scope || 'personal';
    const fileId = trigger.dataset.fileId || '';
    const exampleId = trigger.dataset.exampleId || '';
    const fileName = trigger.dataset.fileName || 'Program';
    const key =
      kind === 'team' ? `team:${scope}:${fileId}` : kind === 'example' ? `example:${exampleId}` : `local:${fileId}`;
    if (this._fileContextMenu && this._fileContextMenu.key === key) {
      this._closeFileContextMenu({ restoreFocus: false });
      return;
    }
    this._openFileContextMenu({
      kind,
      scope,
      fileId,
      exampleId,
      fileName,
      triggerEl: trigger,
      point: null,
    });
  }

  _openFileContextMenu({
    kind,
    scope = 'personal',
    fileId = '',
    exampleId = '',
    fileName = '',
    triggerEl = null,
    point = null,
  }) {
    const menuEl = this.wsFileContextMenuEl;
    if (!menuEl) return;

    this._closeFileContextMenu({ restoreFocus: false });

    const items = this._buildContextMenuItemsForTarget({ kind, scope, fileId });
    if (!items || items.length === 0) return;

    const key =
      kind === 'team' ? `team:${scope}:${fileId}` : kind === 'example' ? `example:${exampleId}` : `local:${fileId}`;
    const rowEl = triggerEl?.closest?.('.ws-file-item') || null;

    menuEl.setAttribute('aria-label', `Actions for ${fileName || 'file'}`);
    menuEl.innerHTML = items
      .map((entry) => {
        if (entry.type === 'divider') {
          return '<div class="ws-ctx-menu-divider" role="separator"></div>';
        }
        const iconSvg = FILE_CONTEXT_MENU_ICONS[entry.icon] || '';
        return `
          <button type="button"
                  class="ws-ctx-menu-item${entry.danger ? ' is-danger' : ''}"
                  role="menuitem"
                  data-ctx-act="${escapeHtml(entry.id)}"${entry.disabled ? ' disabled' : ''}>
            <span class="ws-ctx-menu-icon">${iconSvg}</span>
            <span class="ws-ctx-menu-label">${escapeHtml(entry.label)}</span>
          </button>
        `;
      })
      .join('');

    // Measure and clamp inside viewport bounds so bottom/edge cards never clip
    menuEl.style.visibility = 'hidden';
    menuEl.style.left = '0px';
    menuEl.style.top = '0px';
    menuEl.style.maxHeight = '';
    menuEl.hidden = false;
    menuEl.setAttribute('aria-hidden', 'false');

    const rect = menuEl.getBoundingClientRect();
    const anchorRect = !point && triggerEl ? triggerEl.getBoundingClientRect() : null;
    const pos = clampContextMenuPosition({
      anchorRect,
      anchorX: point?.x ?? 0,
      anchorY: point?.y ?? 0,
      menuWidth: rect.width || 210,
      menuHeight: rect.height || 220,
      viewportWidth: window.innerWidth || 1280,
      viewportHeight: window.innerHeight || 800,
    });

    menuEl.style.left = `${pos.left}px`;
    menuEl.style.top = `${pos.top}px`;
    menuEl.style.maxHeight = `${pos.maxHeight}px`;
    menuEl.style.visibility = '';

    triggerEl?.setAttribute('aria-expanded', 'true');
    triggerEl?.classList.add('is-open');
    rowEl?.classList.add('is-menu-open');

    this._fileContextMenu = {
      key,
      kind,
      scope,
      fileId,
      exampleId,
      fileName,
      triggerEl,
      rowEl,
    };

    this._onFileMenuDocPointerDown = (e) => {
      if (!this._fileContextMenu) return;
      const path = typeof e.composedPath === 'function' ? e.composedPath() : [e.target];
      if (path.includes(menuEl)) return;
      if (triggerEl && path.includes(triggerEl)) return;
      this._closeFileContextMenu({ restoreFocus: false });
    };
    this._onFileMenuDocKeyDown = (e) => {
      if (!this._fileContextMenu) return;
      if (e.key === 'Escape') {
        e.preventDefault();
        e.stopPropagation();
        this._closeFileContextMenu({ restoreFocus: true });
      }
    };
    this._onFileMenuScrollOrResize = () => {
      if (!this._fileContextMenu) return;
      this._closeFileContextMenu({ restoreFocus: false });
    };

    document.addEventListener('pointerdown', this._onFileMenuDocPointerDown, true);
    document.addEventListener('keydown', this._onFileMenuDocKeyDown, true);
    this.wsSidebarEl?.addEventListener('scroll', this._onFileMenuScrollOrResize, {
      capture: true,
      passive: true,
    });
    window.addEventListener('resize', this._onFileMenuScrollOrResize);

    try {
      menuEl.focus({ preventScroll: true });
    } catch (_e) { /* ignore */ }
  }

  _closeFileContextMenu({ restoreFocus = false } = {}) {
    if (this._onFileMenuDocPointerDown) {
      document.removeEventListener('pointerdown', this._onFileMenuDocPointerDown, true);
      this._onFileMenuDocPointerDown = null;
    }
    if (this._onFileMenuDocKeyDown) {
      document.removeEventListener('keydown', this._onFileMenuDocKeyDown, true);
      this._onFileMenuDocKeyDown = null;
    }
    if (this._onFileMenuScrollOrResize) {
      this.wsSidebarEl?.removeEventListener('scroll', this._onFileMenuScrollOrResize, true);
      window.removeEventListener('resize', this._onFileMenuScrollOrResize);
      this._onFileMenuScrollOrResize = null;
    }

    const prev = this._fileContextMenu;
    this._fileContextMenu = null;

    if (prev?.triggerEl) {
      prev.triggerEl.setAttribute('aria-expanded', 'false');
      prev.triggerEl.classList.remove('is-open');
    }
    if (prev?.rowEl) {
      prev.rowEl.classList.remove('is-menu-open');
    }
    // Also clean any stale active-menu states after a background re-render
    this.wsSidebarEl?.querySelectorAll('.ws-file-item.is-menu-open').forEach((el) => {
      el.classList.remove('is-menu-open');
    });
    this.wsSidebarEl?.querySelectorAll('[data-file-menu-trigger][aria-expanded="true"]').forEach((el) => {
      el.setAttribute('aria-expanded', 'false');
      el.classList.remove('is-open');
    });

    if (this.wsFileContextMenuEl) {
      this.wsFileContextMenuEl.hidden = true;
      this.wsFileContextMenuEl.setAttribute('aria-hidden', 'true');
      this.wsFileContextMenuEl.innerHTML = '';
    }

    if (restoreFocus && prev?.triggerEl?.isConnected) {
      try {
        prev.triggerEl.focus({ preventScroll: true });
      } catch (_e) { /* ignore */ }
    }
  }

  async _runLocalFileAction(act, id) {
    if (!id || !this.workspace) return;
    if (act === 'rename') {
      this._renamingFileId = id;
      this._renderWorkspaceSidebar();
      const inp = this.wsMyListEl?.querySelector('.ws-rename-input');
      if (inp) {
        inp.focus();
        const dot = inp.value.lastIndexOf('.');
        inp.setSelectionRange(0, dot > 0 ? dot : inp.value.length);
      }
    } else if (act === 'duplicate') {
      const dup = await this.workspace.duplicateFile(id);
      if (dup) {
        await this._activateWorkspaceFile(dup.id);
        this._showToast(`Duplicated as ${dup.name}`);
      }
    } else if (act === 'download') {
      const rec = this.workspace.getFile(id);
      if (rec) downloadTextFile(rec.name, rec.source);
    } else if (act === 'delete') {
      const rec = this.workspace.getFile(id);
      if (rec) this._confirmDeleteWorkspaceFile(rec);
    }
  }

  async _runTeamFileAction(act, scope, id) {
    if (!scope || !id || !this.teamClient) return;
    const isViewer = this._isActiveTeamViewer();
    if (act === 'history') {
      await this._openVersionHistoryModal(scope, id);
    } else if (act === 'move-modal') {
      if (scope === 'shared' && isViewer) {
        this._showToast('Read-only viewers cannot move shared programs', { kind: 'warn' });
        return;
      }
      this._openMoveCopyModal(scope, id, 'move');
    } else if (act === 'move') {
      if (scope === 'shared' && isViewer) {
        this._showToast('Read-only viewers cannot move shared programs', { kind: 'warn' });
        return;
      }
      const targetScope = scope === 'personal' ? 'shared' : 'personal';
      if (targetScope === 'shared') {
        if (!this._requireActiveTeamForShared()) return;
        if (isViewer) {
          this._showToast('Read-only viewers cannot move programs into Shared Team', { kind: 'warn' });
          return;
        }
      }
      const meta = this.teamClient.getCachedFileMeta(scope, id);
      await this._moveTeamFile(scope, id, targetScope, meta?.folder || '');
    } else if (act === 'copy') {
      const targetScope = scope === 'personal' ? 'shared' : 'personal';
      if (targetScope === 'shared') {
        if (!this._requireActiveTeamForShared()) return;
        if (isViewer) {
          this._showToast('Read-only viewers cannot copy programs into Shared Team', { kind: 'warn' });
          return;
        }
      }
      const meta = this.teamClient.getCachedFileMeta(scope, id);
      await this._copyTeamFile(scope, id, targetScope, meta?.folder || '');
    } else if (act === 'rename') {
      if (scope === 'shared' && isViewer) {
        this._showToast('Read-only viewers cannot rename shared programs', { kind: 'warn' });
        return;
      }
      this._teamRenamingKey = `${scope}:${id}`;
      this._renderTeamSidebar();
      const inp = this.wsTeamSectionsEl?.querySelector('.ws-rename-input');
      if (inp) {
        inp.focus();
        const slash = inp.value.lastIndexOf('/');
        const dot = inp.value.lastIndexOf('.');
        const start = slash >= 0 ? slash + 1 : 0;
        const end = dot > start ? dot : inp.value.length;
        inp.setSelectionRange(start, end);
      }
    } else if (act === 'download') {
      await this._downloadTeamFile(scope, id);
    } else if (act === 'delete') {
      if (scope === 'shared' && isViewer) {
        this._showToast('Read-only viewers cannot delete shared programs', { kind: 'warn' });
        return;
      }
      this._confirmDeleteTeamFile(scope, id);
    }
  }

  async _runExampleAction(act, exampleId) {
    if (!exampleId) return;
    const ex = this.examples.find((x) => x.id === exampleId);
    if (!ex) return;
    if (act === 'fork') {
      const rec = await this.workspace.forkExample(ex, {
        controller:
          ex.flavor === (this.programCtx.flavor || 'mill_3axis')
            ? this._getEffectiveController()
            : '',
        pickupMode: this._pickupMode,
        optimize: this._optimizeToolChanges,
      });
      await this._activateWorkspaceFile(rec.id);
      this._showToast(`Saved "${rec.name}" to My Programs`);
    } else if (act === 'fork-personal') {
      await this._saveExampleToTeam(ex, 'personal');
    } else if (act === 'fork-shared') {
      if (!this._requireActiveTeamForShared()) return;
      if (this._isActiveTeamViewer()) {
        this._showToast('Read-only viewers cannot save examples into Shared Team', { kind: 'warn' });
        return;
      }
      await this._saveExampleToTeam(ex, 'shared');
    }
  }

  _renderEditorTabs() {
    if (this._teamMode) {
      this._renderTeamEditorTabs();
      return;
    }
    if (!this.editorTabsBarEl) return;
    const openFiles = this.workspace?.isInitialized ? this.workspace.getOpenTabFiles() : [];
    const activeFileId = this.workspace?.getActiveTabId?.() || null;

    const tabsHtml = openFiles.map((f) => {
      const isActive = f.id === activeFileId;
      return `
        <button type="button" class="editor-tab${isActive ? ' active' : ''}" role="tab" aria-selected="${isActive}" data-tab-file-id="${escapeHtml(f.id)}" title="${escapeHtml(f.name)} (Saved locally)">
          <span class="ws-flavor-dot" data-flavor="${escapeHtml(f.flavor || 'mill_3axis')}"></span>
          <span class="editor-tab-label">${escapeHtml(f.name)}</span>
          <span class="editor-tab-close" data-close-tab="${escapeHtml(f.id)}" title="Close tab">&times;</span>
        </button>
      `;
    });

    if (!activeFileId && this._activeExampleId) {
      const ex = this.examples.find((e) => e.id === this._activeExampleId);
      const exLabel = ex?.name || this._activeExampleId;
      tabsHtml.push(`
        <button type="button" class="editor-tab active" role="tab" aria-selected="true" data-tab-example-id="${escapeHtml(this._activeExampleId)}" title="${escapeHtml(exLabel)} (Built-in example)">
          <span class="ws-flavor-dot" data-flavor="${escapeHtml(ex?.flavor || this.programCtx.flavor || 'mill_3axis')}"></span>
          <span class="editor-tab-label">${this._exampleDirty ? '* ' : ''}${escapeHtml(exLabel)}</span>
          <span class="editor-tab-badge">Example</span>
        </button>
      `);
    }

    this.editorTabsBarEl.innerHTML = `
      <div class="editor-tabs-scroll">
        ${tabsHtml.join('')}
        <button type="button" class="editor-tab-add" data-action="tab-new-file" title="New .cnc program in My Programs">+</button>
      </div>
      <div class="editor-tabs-right">
        <span class="editor-save-pill" data-el="editor-save-pill"></span>
        <button type="button" class="editor-find-btn" data-action="ide-find" title="Find &amp; Replace (Ctrl+F / Ctrl+H)" aria-label="Find &amp; Replace"><svg width="13" height="13" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="7" cy="7" r="4.5"/><path d="M10.4 10.4L14 14"/></svg></button>
      </div>
    `;
    this._renderSaveIndicator();
    this._syncMobileChrome();
  }

  _renderSaveIndicator() {
    if (this._teamMode) {
      this._renderTeamSaveIndicator();
      this._syncMobileChrome();
      return;
    }
    const pill = this.editorTabsBarEl?.querySelector('[data-el="editor-save-pill"]');
    if (!pill) return;
    const activeFileId = this.workspace?.getActiveTabId?.();
    pill.className = 'editor-save-pill';
    if (activeFileId) {
      if (this._saveState === 'saving') {
        pill.hidden = false;
        pill.classList.add('is-saving');
        pill.innerHTML = '<span class="editor-save-dot"></span>Saving&hellip;';
      } else {
        pill.hidden = true;
        pill.innerHTML = '';
      }
    } else if (this._activeExampleId && this._exampleDirty) {
      pill.hidden = false;
      pill.textContent = 'Unsaved example edits';
    } else {
      pill.hidden = true;
      pill.innerHTML = '';
    }
  }

  _getActiveToolCrib() {
    if (!this.workspace?.isInitialized) return null;
    const flavor = this.programCtx?.flavor || 'mill_3axis';
    return this.workspace.getActiveToolCrib(flavor);
  }

  _getActiveToolOffsets(source = '') {
    const crib = this._getActiveToolCrib();
    if (!crib) return null;
    return buildToolOffsetsMap(crib, source);
  }

  _buildToolReferencedOverrides(activeCrib = null, source = '') {
    const crib = activeCrib !== null ? activeCrib : this._getActiveToolCrib();
    const src = source || this.source || '';
    return buildToolReferencedOverrides(crib, src, this._jobToolRefOverrides);
  }

  _buildToolSetupOptions(source = '') {
    return {
      include_all_tools: true,
      tool_referenced_overrides: this._buildToolReferencedOverrides(null, source),
    };
  }

  _syncStepProviderBadge() {
    if (!this.wsStepPillEl) return;
    const status = this.stepProvider.getStatusSummary();
    if (status.configured) {
      this.wsStepPillEl.classList.add('is-ready');
      this.wsStepPillEl.textContent =
        status.mode === 'mock' ? 'Mock' : status.mode === 'local' ? 'Local WASM' : 'Ready';
    } else {
      this.wsStepPillEl.classList.remove('is-ready');
      this.wsStepPillEl.textContent = 'Configure';
    }
  }

  _openToolsAndSetupModal(initialTab = 'crib', initialFlavor = null, onClosedOrChanged = null) {
    const fl = initialFlavor || this.programCtx?.flavor || 'mill_3axis';
    this._toolsSetupModalHandle = openToolsAndSetupModal(this.shadowRoot, {
      workspace: this.workspace,
      providerClient: this.stepProvider,
      initialTab,
      initialFlavor: fl,
      onToast: (msg) => this._showToast(msg),
      onChanged: (reason) => {
        this._syncStepProviderBadge();
        if (reason === 'tool_crib' || reason === 'tool_offsets' || reason === 'setup_presets') {
          this.compileNow();
        }
        onClosedOrChanged?.(reason);
      },
    });
  }

  async _openStepFileObject(fileObj) {
    if (!fileObj) return;
    let bytes;
    try {
      const buf = await fileObj.arrayBuffer();
      bytes = new Uint8Array(buf);
    } catch (err) {
      this._showToast(`Could not read STEP file: ${err?.message || 'Read error'}`);
      return;
    }

    openStepImportModal(this.shadowRoot, {
      file: {
        name: fileObj.name || 'part.step',
        size: bytes.byteLength,
        bytes,
      },
      workspace: this.workspace,
      providerClient: this.stepProvider,
      machines: Array.isArray(this.schema?.machines) ? this.schema.machines : [],
      activeController: this._getEffectiveController(),
      onToast: (msg) => this._showToast(msg),
      onOpenToolsModal: (tab, flavor, onBack) => {
        this._openToolsAndSetupModal(tab, flavor, () => onBack?.());
      },
      onCompleted: async (payload) => {
        await this._handleStepImportCompleted(payload);
      },
    });
  }

  async _handleStepImportCompleted({ fileName, request, response, elapsedMs }) {
    const partBase = (response.part_name || fileName || 'step_part')
      .replace(/\.(step|stp|cnc)$/i, '')
      .trim();
    const flavor =
      response.process_family === 'lathe' || response.process_family === 'mill_3axis'
        ? response.process_family
        : undefined;
    const chosenController = response.controller || request?.controller || '';
    let rec;
    if (this._teamMode && this._teamUser) {
      rec = await this.teamClient.createFile({
        scope: 'personal',
        name: `${partBase || 'step_part'}.cnc`,
        folder: '',
        source: response.clearnc_source,
        flavor: flavor || 'mill_3axis',
        material: response.material || request?.material_grade || null,
      });
    } else {
      rec = await this.workspace.createFile({
        name: `${partBase || 'step_part'}.cnc`,
        source: response.clearnc_source,
        flavor,
        controller: chosenController,
        pickupMode: this._pickupMode,
        optimize: request?.optimize_tool_changes !== false,
        activate: true,
      });
    }

    if (chosenController) {
      this._controller = chosenController;
    }

    if (response.cad_mesh && (response.cad_mesh.positions_f32_b64 || response.cad_mesh.pos_f32_b64)) {
      this._stepCadMeshes.set(rec.id, response.cad_mesh);
    } else {
      this._stepCadMeshes.delete(rec.id);
    }

    const dims = response.cad_mesh?.dimensions_mm || null;
    const ownerKey =
      this._teamMode && this._teamUser
        ? `team:${rec.scope || 'personal'}:${rec.id}`
        : `file:${rec.id}`;
    this._lastStepSummary = {
      ownerKey,
      fileName: fileName || `${partBase}.step`,
      programName: rec.name,
      processFamily: response.process_family || rec.flavor,
      confidence: response.classification_summary?.confidence ?? null,
      material: response.material || request?.material_grade || '',
      estimatedCycleSeconds: response.estimated_cycle_seconds ?? null,
      elapsedMs: elapsedMs || 0,
      hasCadOverlay: Boolean(response.cad_mesh && (response.cad_mesh.positions_f32_b64 || response.cad_mesh.pos_f32_b64)),
      dimensions: dims,
      deviation: null,
      warnings: Array.isArray(response.warnings) ? response.warnings : [],
      errors: Array.isArray(response.errors) ? response.errors : [],
    };
    this._renderStepSummaryBanner();
    if (this._teamMode && this._teamUser) {
      await this._activateTeamFile(rec.scope || 'personal', rec.id, { preloadedFile: rec });
    } else {
      await this._activateWorkspaceFile(rec.id);
    }
    this._showToast(`Generated ${rec.name} from ${fileName} — running ClearNC verification`);
  }

  _renderStepSummaryBanner() {
    if (!this.stepSummaryBannerEl) return;
    const s = this._lastStepSummary;
    if (!s) {
      this.stepSummaryBannerEl.classList.remove('visible');
      this.stepSummaryBannerEl.innerHTML = '';
      return;
    }

    const familyLabel =
      s.processFamily === 'lathe'
        ? 'CNC Lathe'
        : s.processFamily === 'mill_3axis'
          ? '3-Axis Mill'
          : s.processFamily || 'CNC';
    const confStr =
      typeof s.confidence === 'number' && Number.isFinite(s.confidence)
        ? `${Math.round(s.confidence * 100)}% · `
        : '';
    const cycStr =
      s.estimatedCycleSeconds !== null && s.estimatedCycleSeconds !== undefined
        ? `Provider est. ${formatCycleTime(s.estimatedCycleSeconds)}`
        : '';
    const dimBit =
      s.dimensions && Number(s.dimensions.x) > 0
        ? `${Number(s.dimensions.x).toFixed(1)}×${Number(s.dimensions.y).toFixed(1)}×${Number(s.dimensions.z).toFixed(1)} mm`
        : '';
    const dev = s.deviation;
    const matchBit =
      dev && dev.available
        ? `STEP Match: ${dev.matchPct.toFixed(1)}%${dev.overcutPct > 0 ? ` (${dev.maxOvercutMm.toFixed(2)}mm overcut)` : dev.uncutPct > 0 ? ` (${dev.maxUncutMm.toFixed(2)}mm max uncut)` : ''}`
        : s.hasCadOverlay
          ? 'STEP overlay available in Visualize'
          : '';
    const metaBits = [
      `Source: ${s.fileName}`,
      dimBit ? `Part: ${dimBit}` : '',
      s.material ? `Material: ${s.material}` : '',
      cycStr,
      matchBit,
      s.elapsedMs ? `Planned in ${(s.elapsedMs / 1000).toFixed(2)}s` : '',
    ].filter(Boolean);

    const warnItems = [...(s.errors || []), ...(s.warnings || [])];
    this.stepSummaryBannerEl.classList.add('visible');
    this.stepSummaryBannerEl.innerHTML = `
      <div class="step-summary-main">
        <div class="step-summary-row">
          <span class="step-summary-pill">STEP &rarr; ${escapeHtml(confStr + familyLabel)}</span>
          <span class="step-summary-meta">${escapeHtml(metaBits.join(' · '))}</span>
        </div>
        ${
          warnItems.length > 0
            ? `<ul class="step-summary-warns">${warnItems.map((w) => `<li>${escapeHtml(w)}</li>`).join('')}</ul>`
            : ''
        }
      </div>
      <button type="button" class="ws-act-btn" data-action="dismiss-step-banner" aria-label="Dismiss STEP summary">&times;</button>
    `;
    this.stepSummaryBannerEl
      .querySelector('[data-action="dismiss-step-banner"]')
      ?.addEventListener('click', () => {
        this._lastStepSummary = null;
        this._renderStepSummaryBanner();
      });
  }

  /* ===== FORMAL CERTIFICATION LIFECYCLE & GITHUB FAILURE REPORTING ===== */

  async _runCertification(seq, reqPayload) {
    this._certifying = true;
    this._updateCertificationBadge();

    let report = null;
    const preferHttp = this._backend === 'http' || ClearNCWasm.hasClearncHttpServer();

    if (preferHttp) {
      try {
        const res = await fetch(`${this._apiBase}/api/certify`, {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify(reqPayload),
        });
        if (res.ok) {
          report = await res.json();
        }
      } catch (_httpErr) {
        report = null;
      }
    }

    if (!report && this._backend === 'wasm') {
      try {
        report = await ClearNCWasm.certify(reqPayload);
      } catch (_wasmErr) {
        report = null;
      }
    }

    if (seq !== this._reqSeq) return null; // stale compile superseded
    this._certifying = false;
    this.lastCertification = report;
    this._updateCertificationBadge();
    this._updateGcodeBadge();
    this._updateDiagnosticsBadge(this._lastDiagnostics);
    this._renderOrMarkDirty('gcode');
    this._renderOrMarkDirty('diagnostics');

    this.dispatchEvent(
      new CustomEvent('clearnc-certify', {
        detail: { certification: report },
        bubbles: true,
        composed: true,
      })
    );
    return report;
  }

  /**
   * Public API to trigger formal certification on the current program (optionally supplying
   * `gcodeOverride` for verification/crash-injection testing).
   */
  async certifyNow({ gcodeOverride = null } = {}) {
    const seq = this._reqSeq;
    const source = this.source;
    const controller = this._getEffectiveController();
    const toolOffsets = this._getActiveToolOffsets(source);
    const mill3Post = this._buildMill3PostOptions();
    const effectivePickupMode = this._getEffectivePickupMode(source);
    return this._runCertification(seq, {
      source,
      controller: controller || null,
      tool_offsets: toolOffsets,
      optimize_tool_changes: this._optimizeToolChanges,
      resolution: this._resolution,
      pickup_mode: effectivePickupMode,
      has_probe: effectivePickupMode === 'probe',
      ...this._buildPostModeFields(),
      ...(mill3Post ? { mill3_post: mill3Post } : {}),
      gcode_override: gcodeOverride ?? null,
    });
  }

  _updateUnifiedStatusPill() {
    if (!this.unifiedStatusPillEl) return;
    const certBadge = formatCertificationBadgeState(this.lastCertification, {
      certifying: this._certifying,
      gcodeVerification: this.lastCompile?.gcode_verification || null,
      hasGcode: Boolean(this.lastCompile?.gcode),
      online: this.online,
    });
    const state = resolveUnifiedStatusState({
      compileState: this._compileState,
      statusText: this._statusText,
      statusCls: this._statusCls,
      certBadge,
      certifying: this._certifying,
    });
    this.unifiedStatusPillEl.dataset.statusKind = state.kind;
    this.unifiedStatusPillEl.dataset.certState = state.certState;
    this.unifiedStatusPillEl.dataset.clickAction = state.clickAction;
    this.unifiedStatusPillEl.title = state.title;
    this.unifiedStatusPillEl.setAttribute('aria-label', state.ariaLabel);
    if (this.unifiedStatusIconEl) {
      this.unifiedStatusIconEl.textContent = state.icon;
    }
    if (this.unifiedStatusTextEl) {
      this.unifiedStatusTextEl.textContent = state.label;
    }
  }

  _updateCertificationBadge() {
    const badge = formatCertificationBadgeState(this.lastCertification, {
      certifying: this._certifying,
      gcodeVerification: this.lastCompile?.gcode_verification || null,
      hasGcode: Boolean(this.lastCompile?.gcode),
      online: this.online,
    });
    if (this.certBadgeEl && this.certBadgeTextEl) {
      this.certBadgeEl.dataset.certState = badge.state;
      this.certBadgeEl.title = badge.title;
      this.certBadgeTextEl.textContent = badge.label;
      if (this.certBadgeIconEl) {
        if (badge.state === 'lean4' || badge.state === 'wasm_gate') {
          this.certBadgeIconEl.innerHTML = '&#10003;';
        } else if (badge.state === 'failed') {
          this.certBadgeIconEl.innerHTML = '&#9888;';
        } else if (badge.state === 'unsupported') {
          this.certBadgeIconEl.innerHTML = '&#8212;';
        } else {
          this.certBadgeIconEl.innerHTML = '&#9670;';
        }
      }
    }
    this._updateUnifiedStatusPill();
    this._syncMobileChrome();
  }

  _buildVerificationPayload() {
    const activeFile = this._getActiveWorkspaceFile();
    const activeMachine = this._getActiveMachineProfile();
    const diags =
      this.lastCompile?.validation?.diagnostics ||
      this.lastValidate?.validation?.diagnostics ||
      [];
    const version = this.schema?.engine_version
      ? `v${this.schema.engine_version}`
      : 'v0.31.3';
    const fallbackBase = (this._activeExampleId || this.programCtx.programName || 'program').replace(/[^A-Za-z0-9_-]/g, '_');

    return {
      version,
      fileName: activeFile?.name || `${fallbackBase}.cnc`,
      programName: this.lastCompile?.program_name || this.programCtx.programName || fallbackBase,
      flavor: this.lastCertification?.flavor || this.lastCompile?.flavor || this.programCtx.flavor || 'mill_3axis',
      machineId: activeMachine?.id || this._getEffectiveController(),
      machineName: activeMachine?.name || activeMachine?.model || '',
      controller: this.lastCertification?.controller || activeMachine?.id || this._getEffectiveController(),
      pickupMode: this._pickupMode,
      optimize: this._optimizeToolChanges,
      source: this.source,
      diagnostics: diags,
      simulation: this.lastSimulation,
      gcodeVerification: this.lastCompile?.gcode_verification || null,
      certification: this.lastCertification || null,
    };
  }

  _openCertificationModal() {
    const payload = this._buildVerificationPayload();
    if (!this.lastCertification && !payload.gcodeVerification) {
      this._showToast('Compile a valid ClearNC program to inspect formal certification results');
      return;
    }
    openCertificationModal(this.shadowRoot, this.lastCertification, {
      ...payload,
      onJumpToGcodeLine: (setup, line) => {
        this._jumpToGcodeIssue(setup, line);
      },
      onJumpToSourceLine: (line) => {
        if (this._uiMode === 'mobile') {
          this._setMobileTab('code');
        } else if (this._layout === 'visual') {
          this._layout = 'both';
          this._applyLayout({ save: true });
        }
        if (line > 0) {
          this.editor?.scrollToLine(line, {
            focus: this._mode === 'edit' && !(this._uiMode === 'mobile' && this._mobileCodeLocked),
            col: 1,
          });
        }
      },
      onReportGitHub: async () => {
        await this._reportVerificationFailureToGitHub();
      },
      onCustomizeReport: () => {
        this._openReviewModal();
      },
      onToast: (msg, opts) => {
        this._showToast(msg, opts);
      },
    });
  }

  async _reportVerificationFailureToGitHub() {
    const payload = this._buildVerificationPayload();
    return submitVerificationFailureToGitHub(payload, {
      onToast: (msg, opts) => this._showToast(msg, opts),
    });
  }

  _openReviewModal() {
    openReviewSubmitModal(this.shadowRoot, this._buildVerificationPayload());
  }

  _handleDownloadGcode() {
    const nc = this._getActiveGcodeString();
    if (!nc) return;
    const activeFile = this._getActiveWorkspaceFile();
    const rawName = activeFile
      ? activeFile.name.replace(/\.cnc$/i, '')
      : this.programCtx.programName || 'program';
    const activeMachine = this._getActiveMachineProfile();
    const rawExt = this._getActiveFileExtension();
    const filename = formatControllerSafeGcodeFilename(rawName, {
      controller: activeMachine?.id || this._getEffectiveController(),
      dialect: activeMachine?.dialect || '',
      setupSuffix: this._selectedGcodeSetup ? `_${this._selectedGcodeSetup}` : '',
      extension: rawExt,
    });
    const ext = filename.includes('.') ? filename.slice(filename.lastIndexOf('.')) : rawExt.toUpperCase();
    const crlfNc = normalizeGcodeCrlf(nc);

    const crashes = this.lastSimulation?.collision_count || 0;
    const gv = this.lastCompile?.gcode_verification || null;
    const gouges = gv?.part_gouges_total || (Array.isArray(gv?.gouges) ? gv.gouges.length : 0);
    const gvFailed = Boolean(gv && !gv.ok);
    const certFailed = Boolean(this.lastCertification && this.lastCertification.status === 'failed');
    const diags = this.lastCompile?.validation?.diagnostics || [];
    const errCount = diags.filter((d) => d.severity === 'error').length;

    if (crashes === 0 && gouges === 0 && !gvFailed && !certFailed && errCount === 0) {
      downloadTextFile(filename, crlfNc);
      return;
    }

    const warnings = [];
    if (certFailed) {
      const fCnt = this.lastCertification?.failures?.length || 1;
      warnings.push(`Formal safety certification failed (${fCnt} violation${fCnt === 1 ? '' : 's'})`);
    }
    if (crashes > 0) warnings.push(`${crashes} simulation crash${crashes === 1 ? '' : 'es'} (CNC-SIM)`);
    if (gouges > 0) warnings.push(`${gouges} finished-part gouge${gouges === 1 ? '' : 's'} (CNC-GC06)`);
    if (gvFailed) warnings.push(`Post-G-code verification failed (${gv.error_count || (gv.issues?.length || 1)} error${(gv.error_count || 1) === 1 ? '' : 's'})`);
    if (errCount > 0 && crashes === 0 && gouges === 0 && !gvFailed && !certFailed) {
      warnings.push(`${errCount} compile/validation error${errCount === 1 ? '' : 's'}`);
    }

    const modalActions = [
      { label: 'Cancel (Recommended)', cls: 'btn btn-primary', onClick: () => this._closeConfirmModal() },
    ];
    if (certFailed || gvFailed) {
      modalActions.push({
        label: 'Report to GitHub',
        cls: 'btn',
        onClick: () => {
          this._closeConfirmModal();
          this._reportVerificationFailureToGitHub();
        },
      });
    } else {
      modalActions.push({
        label: 'Submit for Review',
        cls: 'btn',
        onClick: () => {
          this._closeConfirmModal();
          this._openReviewModal();
        },
      });
    }
    modalActions.push({
      label: `Download Unverified ${ext}`,
      cls: 'btn btn-danger-outline',
      onClick: () => {
        this._closeConfirmModal();
        downloadTextFile(filename, crlfNc);
      },
    });

    this._openConfirmModal({
      title: `⚠ Unverified G-Code Safety Warning (${ext})`,
      danger: true,
      bodyHtml: `
        <p style="margin:0;">This compiled G-code program has active safety findings and <strong>should NOT be run on a physical CNC machine</strong> until resolved:</p>
        <ul class="studio-modal-list">${warnings.map((w) => `<li>${escapeHtml(w)}</li>`).join('')}</ul>
        <p style="margin:0;font-size:11.5px;">Tip: You can always download the editable <code>.cnc</code> source freely or report this verification failure on GitHub.</p>
      `,
      actions: modalActions,
    });
  }

  _openConfirmModal({ title, bodyHtml, actions = [], danger = false }) {
    this._closeConfirmModal();
    const backdrop = document.createElement('div');
    backdrop.className = 'studio-modal-backdrop';
    backdrop.setAttribute('role', 'dialog');
    backdrop.setAttribute('aria-modal', 'true');
    backdrop.innerHTML = `
      <div class="studio-modal${danger ? ' is-danger' : ''}">
        <div class="studio-modal-head">
          <span>${escapeHtml(title)}</span>
          <button type="button" class="ws-act-btn" data-modal-close aria-label="Close">&times;</button>
        </div>
        <div class="studio-modal-body">${bodyHtml}</div>
        <div class="studio-modal-foot"></div>
      </div>
    `;
    const foot = backdrop.querySelector('.studio-modal-foot');
    actions.forEach((act) => {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = act.cls || 'btn';
      btn.textContent = act.label;
      btn.addEventListener('click', act.onClick);
      foot.appendChild(btn);
    });
    backdrop.querySelector('[data-modal-close]')?.addEventListener('click', () => this._closeConfirmModal());
    backdrop.addEventListener('click', (e) => {
      if (e.target === backdrop) this._closeConfirmModal();
    });
    const onEsc = (e) => {
      if (e.key === 'Escape') this._closeConfirmModal();
    };
    backdrop._escHandler = onEsc;
    document.addEventListener('keydown', onEsc);
    this.rootEl.appendChild(backdrop);
    this._activeModalEl = backdrop;
    foot.querySelector('button')?.focus();
  }

  _closeConfirmModal() {
    if (!this._activeModalEl) return;
    if (this._activeModalEl._escHandler) {
      document.removeEventListener('keydown', this._activeModalEl._escHandler);
    }
    this._activeModalEl.remove();
    this._activeModalEl = null;
  }

  _initDropzone() {
    this._dropzone?.destroy?.();
    this._dropzone = new ClearNCDropzone({
      rootEl: this.rootEl,
      isEnabled: () => this._mode !== 'view' && !(this._teamMode && !this._teamUser),
      onDropCnc: (files, opts) => this._importCncFileObjects(files, opts),
      onDropStep: (file) => this._openStepFileObject(file),
      onNotice: (msg, opts) => this._showToast(msg, opts),
    });
  }

  _showToast(msg, { kind = 'info', durationMs, actionLabel = null, onAction = null } = {}) {
    if (!this.toastEl) return;
    clearTimeout(this._toastTimer);
    if (actionLabel && typeof onAction === 'function') {
      this.toastEl.innerHTML = `<span class="studio-toast-msg">${escapeHtml(msg)}</span><button type="button" class="studio-toast-act">${escapeHtml(actionLabel)}</button>`;
      const actBtn = this.toastEl.querySelector('.studio-toast-act');
      actBtn?.addEventListener('click', (e) => {
        e.stopPropagation();
        clearTimeout(this._toastTimer);
        this.toastEl?.classList.remove('visible');
        onAction();
      });
    } else {
      this.toastEl.textContent = msg;
    }
    this.toastEl.classList.toggle('is-warn', kind === 'warn');
    this.toastEl.classList.toggle('has-action', Boolean(actionLabel && typeof onAction === 'function'));
    this.toastEl.classList.add('visible');
    const ms = durationMs ?? (actionLabel ? 3600 : kind === 'warn' ? 4200 : 2800);
    this._toastTimer = setTimeout(() => {
      this.toastEl?.classList.remove('visible');
    }, ms);
  }

  /* ===== TEAM WORKSPACE MODE & REAL-TIME SYNC ===== */

  _cleanupTeamSubscriptions() {
    for (const unsub of this._teamUnsubs) {
      try {
        unsub();
      } catch (_e) { /* ignore */ }
    }
    this._teamUnsubs = [];
  }

  async _initTeamWorkspace(config) {
    this._teamConfig = config;
    const isMulti = config.mode === 'multi_tenant';
    this._cloudMultiTenant = isMulti;

    // Subtle brand credit pill in top bar when brandName & brandUrl are configured
    if (this.cloudBrandCreditEl && config.brandName && config.brandUrl) {
      this.cloudBrandCreditEl.textContent = `by ${config.brandName}`;
      this.cloudBrandCreditEl.href = config.brandUrl;
      this.cloudBrandCreditEl.title = `Hosted by ${config.brandName}`;
      this.cloudBrandCreditEl.style.display = 'inline-flex';
    }

    // Inspect `?invite=<token>` in multi-tenant mode
    if (isMulti) {
      let inviteToken = null;
      try {
        inviteToken = new URLSearchParams(window.location.search).get('invite');
      } catch (_e) { /* ignore */ }
      if (inviteToken && inviteToken.trim()) {
        const info = await this.teamClient.getInviteInfo(inviteToken.trim());
        if (info && info.valid) {
          this._pendingInvite = { ...info, token: inviteToken.trim() };
        } else {
          this._pendingInvite = null;
          this._clearInviteFromUrl();
          this._showToast(info?.error || 'Invite link is invalid or has expired', { kind: 'warn' });
        }
      }
    }

    let me = null;
    try {
      me = await this.teamClient.getMe();
    } catch (_err) {
      me = null;
    }

    if (!me || !me.user) {
      this._teamUser = null;
      if (isMulti) {
        // Multi-tenant Guest Access Mode: visitors can browse & test all 18 examples locally!
        this._enterCloudGuestMode();
        if (this._pendingInvite?.valid) {
          this._showMultiTenantAuthModal({ tab: 'signup' });
        }
        return false;
      }

      // Single-tenant v1: blocking Microsoft Entra ID auth gate
      this._teamMode = true;
      this.rootEl.dataset.teamMode = 'true';
      this.wsSidebarEl?.setAttribute(
        'aria-label',
        `${config.orgName || 'Team'} Workspace Files`
      );
      if (this.wsExSectionEl) {
        this.wsExSectionEl.classList.toggle('is-team-collapsed', this._teamCollapsed.examples);
        const exToggle = this.shadowRoot.querySelector('[data-action="ws-ex-toggle"]');
        exToggle?.setAttribute('aria-expanded', this._teamCollapsed.examples ? 'false' : 'true');
      }
      this._showTeamAuthGate();
      if (!this.source.trim()) {
        const preferred =
          this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
        if (preferred) this.loadExample(preferred.id);
      }
      return true;
    }

    await this._enterSignedInTeamMode(me, { initialLoad: true });
    return true;
  }

  _enterCloudGuestMode() {
    this._teamMode = false;
    this._teamUser = null;
    delete this.rootEl.dataset.teamMode;
    delete this.rootEl.dataset.multiTenant;
    this.rootEl.dataset.cloudGuest = 'true';
    this.wsSidebarEl?.setAttribute('aria-label', 'Local Workspace Files');
    this._closeAccountMenu({ restoreFocus: false });
    if (this.teamUserChipEl) this.teamUserChipEl.style.display = 'none';
    this._syncThemeButtonVisibility();
    if (this.cloudSignInBtnEl) {
      this.cloudSignInBtnEl.style.display = 'inline-flex';
      this.cloudSignInBtnEl.innerHTML = this._pendingInvite?.valid
        ? `Join ${escapeHtml(this._pendingInvite.teamName)}`
        : 'Sign In';
    }
    this._renderCloudGuestBanner();
    if (this.wsPrivacyPillEl) {
      this.wsPrivacyPillEl.style.display = '';
      this.wsPrivacyPillEl.classList.remove('is-team-sync', 'is-team-reconnecting');
      this.wsPrivacyPillEl.innerHTML = '<svg width="12" height="12" viewBox="0 0 16 16" fill="currentColor" style="vertical-align:-2px;margin-right:4px" aria-hidden="true"><path d="M11 7V5a3 3 0 0 0-6 0v2H4a1 1 0 0 0-1 1v6a1 1 0 0 0 1 1h8a1 1 0 0 0 1-1V8a1 1 0 0 0-1-1h-1zm-4.5-2a1.5 1.5 0 0 1 3 0v2h-3V5z"/></svg>Local Mode &middot; Sign in for Cloud Sync';
      this.wsPrivacyPillEl.title = 'Local browser storage active. Sign in to sync to ClearNC Cloud.';
    }
    this._syncMobileChrome();
    this._applyFilesPanelWidth({ relayout: false });
  }

  _renderCloudGuestBanner() {
    if (!this.wsCloudGuestDescEl) return;
    const orgName = this._teamConfig?.orgName || 'ClearNC Cloud';
    if (this.wsCloudGuestTitleEl) {
      this.wsCloudGuestTitleEl.textContent = orgName;
    }
    if (this._pendingInvite?.valid) {
      this.wsCloudGuestDescEl.innerHTML = `
        Sign in to save files to Cloud &amp; share with your team.
        <div class="ws-cloud-guest-invite-note">Invite ready: Join ${escapeHtml(this._pendingInvite.teamName)}</div>
      `;
    } else {
      this.wsCloudGuestDescEl.textContent =
        'Sign in to save files to Cloud & share with your team.';
    }
  }

  async _enterSignedInTeamMode(me, { initialLoad = false } = {}) {
    const config = this._teamConfig || {};
    this._teamMode = true;
    this._teamUser = me.user;
    this.rootEl.dataset.teamMode = 'true';
    if (this._cloudMultiTenant) {
      this.rootEl.dataset.multiTenant = 'true';
    } else {
      delete this.rootEl.dataset.multiTenant;
    }
    delete this.rootEl.dataset.cloudGuest;
    if (this.cloudSignInBtnEl) this.cloudSignInBtnEl.style.display = 'none';
    this._syncThemeButtonVisibility();

    this.wsSidebarEl?.setAttribute(
      'aria-label',
      `${config.orgName || 'Team'} Workspace Files`
    );
    this._applyFilesPanelWidth({ relayout: false });
    if (this.wsExSectionEl) {
      this.wsExSectionEl.classList.toggle('is-team-collapsed', this._teamCollapsed.examples);
      const exToggle = this.shadowRoot.querySelector('[data-action="ws-ex-toggle"]');
      exToggle?.setAttribute('aria-expanded', this._teamCollapsed.examples ? 'false' : 'true');
    }

    // In multi-tenant mode, restore preferred active team if user didn't just join one
    if (this._cloudMultiTenant) {
      if (!Array.isArray(this.teamClient.teams) || this.teamClient.teams.length === 0) {
        try {
          await this.teamClient.listTeams();
        } catch (_e) { /* keep empty */ }
      }
      if (!me.joinedTeam) {
        const savedTeamId = this._readSavedActiveTeamId();
        if (savedTeamId && this.teamClient.teams.some((t) => t.id === savedTeamId)) {
          this.teamClient.setActiveTeam(savedTeamId);
        }
      }
      if (this.teamClient.activeTeamId) {
        this._saveActiveTeamId(this.teamClient.activeTeamId);
      }
    }

    this._hideTeamAuthGate();
    this._renderTeamUserChip();
    this._bindTeamClientEvents();

    try {
      await this.teamClient.listFiles();
    } catch (err) {
      if (err instanceof TeamAuthError) {
        this._handleSessionExpired();
        return;
      }
      this._showToast(`Failed to load cloud files: ${err?.message || 'Network error'}`, { kind: 'warn' });
    }

    await this._syncCompanyToolsAndSetup({ recompile: false });

    this.teamClient.connectWs();
    this._renderWorkspaceSidebar();
    this._renderEditorTabs();

    if (initialLoad && !this.source.trim()) {
      await this._loadInitialTeamProgram();
    } else if (!this._activeTeamFile) {
      await this._loadInitialTeamProgram();
    } else {
      this._syncControllerDropdown();
      this._renderEditorTabs();
      this.compileNow();
    }

    if (this._cloudMultiTenant && this._pendingInvite?.valid) {
      this._showAcceptInviteModal(this._pendingInvite);
    }
    this._syncMobileChrome();
  }

  _clearInviteFromUrl() {
    try {
      const url = new URL(window.location.href);
      if (url.searchParams.has('invite')) {
        url.searchParams.delete('invite');
        const nextSearch = url.searchParams.toString();
        const nextUrl = `${url.pathname}${nextSearch ? `?${nextSearch}` : ''}${url.hash}`;
        window.history.replaceState(null, '', nextUrl);
      }
    } catch (_e) { /* ignore */ }
  }

  _getSharedScopeLabel() {
    if (this._cloudMultiTenant) {
      const activeTeam = this.teamClient?.getActiveTeam?.();
      if (activeTeam?.name) return activeTeam.name;
    }
    return 'Shared Team';
  }

  _requireActiveTeamForShared() {
    if (!this._cloudMultiTenant) return true;
    if (this.teamClient?.activeTeamId) return true;
    this._showToast('Create or join a team first to share programs', { kind: 'warn' });
    this._openCreateTeamModal();
    return false;
  }

  async _loadInitialTeamProgram() {
    // 1. Support `#cnc=<base64url>&title=<name>` CLI launch into Personal folder
    let hashProgram = null;
    try {
      const rawHash = (window.location.hash || '').replace(/^#/, '');
      if (rawHash && rawHash.includes('cnc=')) {
        const hp = new URLSearchParams(rawHash);
        const b64 = hp.get('cnc');
        if (b64) {
          const norm = b64.replace(/-/g, '+').replace(/_/g, '/');
          const pad = norm.length % 4 === 0 ? '' : '='.repeat(4 - (norm.length % 4));
          const bin = atob(norm + pad);
          const bytes = new Uint8Array(bin.length);
          for (let i = 0; i < bin.length; i++) bytes[i] = bin.charCodeAt(i);
          const decoded = new TextDecoder('utf-8').decode(bytes);
          if (decoded && decoded.trim()) {
            hashProgram = {
              title: (hp.get('title') || 'design2cnc_part').trim(),
              source: decoded,
            };
          }
        }
      }
    } catch (_e) { /* ignore malformed hash */ }

    if (hashProgram) {
      try {
        const fileName = hashProgram.title.endsWith('.cnc')
          ? hashProgram.title
          : `${hashProgram.title}.cnc`;
        const parsed = parseImportedCncFile(fileName, hashProgram.source);
        const created = await this.teamClient.createFile({
          scope: 'personal',
          name: parsed.name,
          folder: '',
          source: parsed.source,
          flavor: parsed.flavor,
          material: parsed.material,
        });
        await this._activateTeamFile('personal', created.id, { preloadedFile: created });
      } catch (_e) {
        this.setSource(hashProgram.source, { compile: true });
      }
      try {
        window.history.replaceState(null, '', `${window.location.pathname}${window.location.search}`);
      } catch (_e) { /* ignore */ }
      return;
    }

    // 2. Explicit `?example=<id>` query parameter
    let requestedId = null;
    try {
      requestedId = new URLSearchParams(window.location.search).get('example');
    } catch (_e) { /* ignore */ }

    if (requestedId) {
      const cleanReq = requestedId.trim().replace(/\.cnc$/i, '');
      const explicitExample =
        this.examples.find((e) => e.id === requestedId || e.id === cleanReq || e.id.replace(/\.cnc$/i, '') === cleanReq) ||
        this.examples.find((e) => e.id.includes(cleanReq)) ||
        null;
      if (explicitExample) {
        this.loadExample(explicitExample.id);
        return;
      }
    }

    // 3. Restore last opened team file if it still exists
    const last = this._readSavedTeamLastFile();
    if (last && this.teamClient.getCachedFileMeta(last.scope, last.id)) {
      await this._activateTeamFile(last.scope, last.id);
      return;
    }

    // 4. Open first Shared or Personal file if available, else preferred Built-in Example
    const firstShared = this.teamClient.files.shared[0];
    const firstPersonal = this.teamClient.files.personal[0];
    if (firstShared) {
      await this._activateTeamFile('shared', firstShared.id);
      return;
    }
    if (firstPersonal) {
      await this._activateTeamFile('personal', firstPersonal.id);
      return;
    }

    const preferred =
      this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
    if (preferred) {
      this.loadExample(preferred.id);
    } else {
      this.setSource(NEW_TEMPLATES.mill_3axis, { compile: true });
    }
  }

  _showTeamAuthGate() {
    if (this._cloudMultiTenant) {
      this._showMultiTenantAuthModal();
      return;
    }
    if (!this.teamAuthGateEl) return;
    const cfg = this._teamConfig || {};
    const orgName = cfg.orgName || 'Team Workspace';
    const loginUrl = cfg.loginUrl || '/auth/login';
    const devFormHtml = cfg.devAuth
      ? `
        <div class="team-dev-auth">
          <div class="team-dev-auth-title">Local Dev Sign-In</div>
          <form class="team-dev-auth-form" data-el="team-dev-auth-form">
            <div class="team-dev-auth-row">
              <input type="email" class="team-dev-input" name="email" placeholder="engineer@company.com" required autocomplete="email" />
              <input type="text" class="team-dev-input" name="name" placeholder="Name (optional)" autocomplete="name" />
            </div>
            <button type="submit" class="btn" style="width:100%;justify-content:center;">Sign in (Dev Mode)</button>
          </form>
        </div>
      `
      : '';

    this.teamAuthGateEl.innerHTML = `
      <div class="team-auth-card">
        <div class="team-auth-brand">
          <div class="team-auth-logo">
            <span>ClearNC</span>
            <span class="brand-sub">Studio</span>
          </div>
          <span class="team-auth-org-pill">${escapeHtml(orgName)}</span>
        </div>
        <div>
          <h2 class="team-auth-title">Sign in to ${escapeHtml(orgName)}</h2>
          <p class="team-auth-desc" style="margin-top:6px;">
            Sign in with your organization Microsoft Teams / Microsoft 365 account to access your Personal &amp; Shared ClearNC folders.
          </p>
        </div>
        <div class="team-auth-features">
          <div class="team-auth-feature">
            <strong>My Personal</strong>
            Private .cnc drafts synced across your sessions.
          </div>
          <div class="team-auth-feature">
            <strong>Shared Team</strong>
            Real-time sync, live presence &amp; conflict-safe edits.
          </div>
        </div>
        <a class="team-ms-btn" href="${escapeHtml(loginUrl)}">
          <svg width="16" height="16" viewBox="0 0 21 21" aria-hidden="true">
            <rect x="1" y="1" width="9" height="9" fill="#f25022"/>
            <rect x="11" y="1" width="9" height="9" fill="#7fba00"/>
            <rect x="1" y="11" width="9" height="9" fill="#00a4ef"/>
            <rect x="11" y="11" width="9" height="9" fill="#ffb900"/>
          </svg>
          <span>Sign in with Microsoft</span>
        </a>
        <div class="team-auth-note">
          Single-tenant organization authentication via Microsoft Entra ID.
        </div>
        ${devFormHtml}
      </div>
    `;
    this.teamAuthGateEl.classList.add('visible');
    if (this.teamUserChipEl) this.teamUserChipEl.style.display = 'none';
    this._syncThemeButtonVisibility();

    const devForm = this.teamAuthGateEl.querySelector('[data-el="team-dev-auth-form"]');
    if (devForm) {
      devForm.addEventListener('submit', (e) => {
        e.preventDefault();
        const fd = new FormData(devForm);
        const email = String(fd.get('email') || '').trim();
        const name = String(fd.get('name') || '').trim();
        if (!email) return;
        const sep = loginUrl.includes('?') ? '&' : '?';
        const qs = new URLSearchParams({ email });
        if (name) qs.set('name', name);
        window.location.assign(`${loginUrl}${sep}${qs.toString()}`);
      });
    }
  }

  _showMultiTenantAuthModal({ tab = null } = {}) {
    if (!this.teamAuthGateEl) return;
    const cfg = this._teamConfig || {};
    const authCfg = cfg.auth || { password: true, microsoft: false, signupEnabled: true };
    const orgName = cfg.orgName || 'ClearNC Cloud';
    const invite = this._pendingInvite?.valid ? this._pendingInvite : null;
    const signupAllowed = authCfg.signupEnabled !== false;
    const activeTab =
      tab === 'signup' && signupAllowed
        ? 'signup'
        : tab === 'login'
          ? 'login'
          : this._authModalTab === 'signup' && signupAllowed
            ? 'signup'
            : 'login';
    this._authModalTab = activeTab;

    const inviteBannerHtml = invite
      ? `
        <div class="team-auth-invite-banner">
          <span class="team-auth-invite-kicker">Team Invitation</span>
          <div>
            You&rsquo;ve been invited to join <strong>${escapeHtml(invite.teamName)}</strong> by <strong>${escapeHtml(invite.invitedBy || 'a teammate')}</strong>.
          </div>
        </div>
      `
      : '';

    const tabsHtml =
      authCfg.password !== false && signupAllowed
        ? `
          <div class="team-auth-tabs" role="tablist">
            <button type="button" class="team-auth-tab${activeTab === 'login' ? ' active' : ''}" role="tab" aria-selected="${activeTab === 'login'}" data-auth-tab="login">Sign In</button>
            <button type="button" class="team-auth-tab${activeTab === 'signup' ? ' active' : ''}" role="tab" aria-selected="${activeTab === 'signup'}" data-auth-tab="signup">Create Account</button>
          </div>
        `
        : '';

    const prefillEmail = invite?.email ? escapeHtml(invite.email) : '';
    const submitLabel =
      activeTab === 'signup'
        ? invite
          ? `Create Account & Join ${invite.teamName}`
          : 'Create Account'
        : invite
          ? `Sign In & Join ${invite.teamName}`
          : 'Sign In';

    const formHtml =
      authCfg.password !== false
        ? `
          <form class="team-auth-form" data-el="cloud-auth-form" novalidate>
            ${
              activeTab === 'signup'
                ? `
                  <div class="team-auth-field">
                    <label for="cloud-auth-name">Full Name</label>
                    <input id="cloud-auth-name" type="text" class="team-auth-input" name="name" placeholder="e.g. Rajesh Patel" required autocomplete="name" />
                  </div>
                `
                : ''
            }
            <div class="team-auth-field">
              <label for="cloud-auth-email">Work or Shop Email</label>
              <input id="cloud-auth-email" type="email" class="team-auth-input" name="email" value="${prefillEmail}" placeholder="machinist@shop.com" required autocomplete="email" />
            </div>
            <div class="team-auth-field">
              <label for="cloud-auth-password">Password</label>
              <input id="cloud-auth-password" type="password" class="team-auth-input" name="password" placeholder="${activeTab === 'signup' ? 'At least 8 characters' : 'Enter your password'}" required autocomplete="${activeTab === 'signup' ? 'new-password' : 'current-password'}" />
            </div>
            <div class="team-auth-error" data-el="cloud-auth-error" role="alert"></div>
            <button type="submit" class="btn btn-primary team-auth-submit" data-el="cloud-auth-submit">${escapeHtml(submitLabel)}</button>
          </form>
        `
        : '';

    let msHref = cfg.loginUrl || '/auth/login';
    if (invite?.token) {
      const sep = msHref.includes('?') ? '&' : '?';
      msHref = `${msHref}${sep}invite=${encodeURIComponent(invite.token)}`;
    }
    const msHtml = authCfg.microsoft
      ? `
        ${authCfg.password !== false ? '<div class="team-auth-divider">or</div>' : ''}
        <a class="team-ms-btn" href="${escapeHtml(msHref)}">
          <svg width="16" height="16" viewBox="0 0 21 21" aria-hidden="true">
            <rect x="1" y="1" width="9" height="9" fill="#f25022"/>
            <rect x="11" y="1" width="9" height="9" fill="#7fba00"/>
            <rect x="1" y="11" width="9" height="9" fill="#00a4ef"/>
            <rect x="11" y="11" width="9" height="9" fill="#ffb900"/>
          </svg>
          <span>Continue with Microsoft</span>
        </a>
      `
      : '';

    const brandFootHtml =
      cfg.brandName && cfg.brandUrl
        ? ` &middot; by <a href="${escapeHtml(cfg.brandUrl)}" target="_blank" rel="noopener noreferrer" style="color:inherit;">${escapeHtml(cfg.brandName)}</a>`
        : '';

    this.teamAuthGateEl.innerHTML = `
      <div class="team-auth-card" role="document">
        <button type="button" class="team-auth-close" data-action="close-cloud-auth" title="Continue in Local Mode" aria-label="Close">&times;</button>
        <div class="team-auth-brand">
          <div class="team-auth-logo">
            <span>ClearNC</span>
            <span class="brand-sub">Cloud</span>
          </div>
          <span class="team-auth-org-pill">${escapeHtml(orgName)}</span>
        </div>
        ${inviteBannerHtml}
        <div>
          <h2 class="team-auth-title">${activeTab === 'signup' ? 'Create your ClearNC Cloud account' : `Sign in to ${escapeHtml(orgName)}`}</h2>
          <p class="team-auth-desc" style="margin-top:4px;">
            Sync Personal &amp; Team .cnc programs, live presence, and full version history across every machine.
          </p>
        </div>
        ${tabsHtml}
        ${formHtml}
        ${msHtml}
        <div class="team-auth-guest-row">
          <button type="button" class="team-auth-guest-link" data-action="close-cloud-auth">Continue in Local Mode</button>
        </div>
        <div class="team-auth-note">
          Your browser-local examples remain available offline${brandFootHtml}
        </div>
      </div>
    `;
    this.teamAuthGateEl.classList.add('visible');

    // Close / backdrop / Esc bindings
    const closeAuth = () => this._hideTeamAuthGate();
    this.teamAuthGateEl.querySelectorAll('[data-action="close-cloud-auth"]').forEach((btn) => {
      btn.addEventListener('click', closeAuth);
    });
    const onBackdropClick = (e) => {
      if (e.target === this.teamAuthGateEl) closeAuth();
    };
    const onEsc = (e) => {
      if (e.key === 'Escape') closeAuth();
    };
    this._detachAuthGateListeners();
    this.teamAuthGateEl._backdropHandler = onBackdropClick;
    this.teamAuthGateEl._escHandler = onEsc;
    this.teamAuthGateEl.addEventListener('click', onBackdropClick);
    document.addEventListener('keydown', onEsc);

    // Tab switching
    this.teamAuthGateEl.querySelectorAll('[data-auth-tab]').forEach((tabBtn) => {
      tabBtn.addEventListener('click', () => {
        const nextTab = tabBtn.dataset.authTab;
        if (nextTab && nextTab !== this._authModalTab) {
          this._showMultiTenantAuthModal({ tab: nextTab });
        }
      });
    });

    // Form submission
    const form = this.teamAuthGateEl.querySelector('[data-el="cloud-auth-form"]');
    const errEl = this.teamAuthGateEl.querySelector('[data-el="cloud-auth-error"]');
    const submitBtn = this.teamAuthGateEl.querySelector('[data-el="cloud-auth-submit"]');

    const setErr = (msg) => {
      if (!errEl) return;
      errEl.textContent = msg || '';
      errEl.classList.toggle('visible', Boolean(msg));
    };

    if (form) {
      form.addEventListener('submit', async (e) => {
        e.preventDefault();
        setErr('');
        const fd = new FormData(form);
        const name = String(fd.get('name') || '').trim();
        const email = String(fd.get('email') || '').trim();
        const password = String(fd.get('password') || '');

        if (activeTab === 'signup' && !name) {
          setErr('Please enter your name.');
          return;
        }
        if (!email || !email.includes('@')) {
          setErr('Please enter a valid email address.');
          return;
        }
        if (!password || (activeTab === 'signup' && password.length < 8)) {
          setErr(activeTab === 'signup' ? 'Password must be at least 8 characters.' : 'Please enter your password.');
          return;
        }

        if (submitBtn) {
          submitBtn.disabled = true;
          submitBtn.textContent = activeTab === 'signup' ? 'Creating account…' : 'Signing in…';
        }
        try {
          const inviteToken = invite?.token || undefined;
          const result =
            activeTab === 'signup'
              ? await this.teamClient.signup({ name, email, password, inviteToken })
              : await this.teamClient.login({ email, password, inviteToken });

          if (result.joinedTeam || inviteToken) {
            this._pendingInvite = null;
            this._clearInviteFromUrl();
          }

          await this._enterSignedInTeamMode(
            {
              user: result.user,
              teams: result.teams,
              joinedTeam: result.joinedTeam,
            },
            { initialLoad: false }
          );

          if (result.joinedTeam) {
            this._showToast(`Welcome! Joined "${result.joinedTeam.name}"`);
          } else {
            this._showToast(
              activeTab === 'signup'
                ? `Account created — signed in as ${result.user?.name || email}`
                : `Signed in as ${result.user?.name || email}`
            );
          }
        } catch (err) {
          setErr(err?.message || 'Authentication failed. Please check your details.');
          if (submitBtn) {
            submitBtn.disabled = false;
            submitBtn.textContent = submitLabel;
          }
        }
      });

      const firstInput = form.querySelector('input');
      requestAnimationFrame(() => firstInput?.focus());
    }
  }

  _showAcceptInviteModal(invite) {
    if (!invite || !invite.valid || !this.teamClient) return;
    this._openCloudModal({
      title: 'Team Invitation',
      size: 'sm',
      bodyHtml: `
        <div class="team-auth-invite-banner">
          <span class="team-auth-invite-kicker">You&rsquo;re Invited</span>
          <div>
            You&rsquo;ve been invited to join <strong>${escapeHtml(invite.teamName)}</strong> by <strong>${escapeHtml(invite.invitedBy || 'a teammate')}</strong>.
          </div>
        </div>
        <p class="team-auth-desc" style="margin:0;">
          Joining adds <strong>${escapeHtml(invite.teamName)}</strong> to your Team Switcher so you can collaborate on shared .cnc programs with real-time sync and version history.
        </p>
        <div class="team-auth-error" data-el="invite-accept-error" role="alert"></div>
      `,
      footHtml: `
        <button type="button" class="btn" data-action="invite-decline">Not Now</button>
        <button type="button" class="btn btn-primary" data-action="invite-accept">Accept &amp; Join ${escapeHtml(invite.teamName)}</button>
      `,
      onMount: (modalEl) => {
        modalEl.querySelector('[data-action="invite-decline"]')?.addEventListener('click', () => {
          this._pendingInvite = null;
          this._clearInviteFromUrl();
          this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
        });
        const acceptBtn = modalEl.querySelector('[data-action="invite-accept"]');
        const errEl = modalEl.querySelector('[data-el="invite-accept-error"]');
        acceptBtn?.addEventListener('click', async () => {
          acceptBtn.disabled = true;
          acceptBtn.textContent = 'Joining…';
          if (errEl) {
            errEl.textContent = '';
            errEl.classList.remove('visible');
          }
          try {
            const team = await this.teamClient.acceptInvite(invite.token);
            this._pendingInvite = null;
            this._clearInviteFromUrl();
            if (team?.id) {
              this._saveActiveTeamId(team.id);
              await this.teamClient.listFiles(team.id);
            } else {
              await this.teamClient.listTeams();
              await this.teamClient.listFiles();
            }
            await this._syncCompanyToolsAndSetup({ recompile: true });
            this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
            this._renderTeamSidebar();
            this._renderTeamEditorTabs();
            this._showToast(`Joined "${team?.name || invite.teamName}"!`);
          } catch (err) {
            if (errEl) {
              errEl.textContent = err?.message || 'Could not accept invite.';
              errEl.classList.add('visible');
            }
            acceptBtn.disabled = false;
            acceptBtn.textContent = `Accept & Join ${invite.teamName}`;
          }
        });
      },
    });
  }

  _detachAuthGateListeners() {
    if (!this.teamAuthGateEl) return;
    if (this.teamAuthGateEl._backdropHandler) {
      this.teamAuthGateEl.removeEventListener('click', this.teamAuthGateEl._backdropHandler);
      this.teamAuthGateEl._backdropHandler = null;
    }
    if (this.teamAuthGateEl._escHandler) {
      document.removeEventListener('keydown', this.teamAuthGateEl._escHandler);
      this.teamAuthGateEl._escHandler = null;
    }
  }

  _hideTeamAuthGate() {
    if (!this.teamAuthGateEl) return;
    this._detachAuthGateListeners();
    this.teamAuthGateEl.classList.remove('visible');
    this.teamAuthGateEl.innerHTML = '';
  }

  _handleSessionExpired() {
    this.teamClient?.disconnectWs?.();
    this._cleanupTeamSubscriptions();
    this._teamUser = null;
    this._activeTeamFile = null;
    this._teamOpenTabs = [];
    this._teamSavedSource = '';
    this._teamDirty = false;
    this._teamConflict = null;
    this._renderTeamConflictBanner();
    this._clearCompanyToolsAndSetup({ recompile: false });

    if (this._cloudMultiTenant) {
      this._enterCloudGuestMode();
      this._renderWorkspaceSidebar();
      this._renderEditorTabs();
      this._showMultiTenantAuthModal({ tab: 'login' });
    } else {
      this._showTeamAuthGate();
    }
    this._showToast('Session expired — please sign in again', { kind: 'warn' });
  }

  async _handleTeamSignOut() {
    if (!this.teamClient) return;
    if (this._teamDirty && this._activeTeamFile && !this._teamConflict) {
      await this._saveActiveTeamFile({ explicit: false });
    }
    clearTimeout(this._teamSaveTimer);
    this._teamSaveTimer = null;
    this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
    this._cleanupTeamSubscriptions();
    await this.teamClient.logout();
    this._teamUser = null;
    this._activeTeamFile = null;
    this._teamOpenTabs = [];
    this._teamSavedSource = '';
    this._teamDirty = false;
    this._teamConflict = null;
    this._renderTeamConflictBanner();
    this._clearCompanyToolsAndSetup({ recompile: false });

    if (this._cloudMultiTenant) {
      this._enterCloudGuestMode();
      this._renderWorkspaceSidebar();
      this._renderEditorTabs();
      const activeLocalId = this.workspace?.getActiveTabId?.();
      if (activeLocalId) {
        await this._activateWorkspaceFile(activeLocalId);
      } else {
        const fallback =
          this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
        if (fallback) this.loadExample(fallback.id);
      }
      this._showToast('Signed out — switched to Local Mode');
      return;
    }

    this._showTeamAuthGate();
    this._renderWorkspaceSidebar();
    this._renderEditorTabs();
    this._syncMobileChrome();
  }

  _syncThemeButtonVisibility() {
    if (this.themeBtnEl) {
      this.themeBtnEl.style.display = this._teamUser ? 'none' : '';
    }
  }

  _renderTeamUserChip() {
    if (!this.teamUserChipEl || !this._teamUser) return;
    const user = this._teamUser;
    const orgName = this.teamClient?.orgName || this._teamConfig?.orgName || 'ClearNC Cloud';
    const initials = getUserInitials(user);
    this.teamUserChipEl.style.display = 'inline-flex';
    this._syncThemeButtonVisibility();
    if (this.teamAvatarEl) this.teamAvatarEl.textContent = initials;
    this.teamUserChipEl.setAttribute(
      'aria-label',
      `${user.name || user.email || 'Account'} (${initials}) — Account & Company menu`
    );
    this._updateTeamSyncChrome();
    if (this._accountMenuOpen) {
      this._renderAccountMenuContents();
    }
  }

  _updateTeamSyncChrome() {
    if (!this._teamMode || !this.teamClient) return;
    const state = this.teamClient.wsState || 'disconnected';
    const orgName = this.teamClient.orgName || this._teamConfig?.orgName || 'ClearNC Cloud';
    const stateLabel =
      state === 'connected'
        ? 'Live Sync Active'
        : state === 'reconnecting'
          ? 'Reconnecting…'
          : state === 'connecting'
            ? 'Connecting…'
            : 'Sync offline';

    if (this.teamSyncDotEl) {
      this.teamSyncDotEl.dataset.state = state;
      this.teamSyncDotEl.title = `${orgName} · ${stateLabel}`;
    }
    if (this.teamUserChipEl && this._teamUser) {
      this.teamUserChipEl.title = `${this._teamUser.name || this._teamUser.email}${this._teamUser.email ? ` (${this._teamUser.email})` : ''} · ${orgName} · ${stateLabel}`;
    }
    if (this.wsPrivacyPillEl) {
      // Hide persistent bottom-left sync card when healthy/live-connected;
      // only show a compact warning if offline or reconnecting.
      if (state === 'connected') {
        this.wsPrivacyPillEl.style.display = 'none';
        this.wsPrivacyPillEl.classList.remove('is-team-sync', 'is-team-reconnecting');
      } else {
        this.wsPrivacyPillEl.style.display = '';
        this.wsPrivacyPillEl.classList.remove('is-team-sync');
        this.wsPrivacyPillEl.classList.add('is-team-reconnecting');
        const warnText =
          state === 'reconnecting'
            ? 'Reconnecting to Cloud Sync…'
            : state === 'connecting'
              ? 'Connecting to Cloud Sync…'
              : 'Cloud Sync offline';
        this.wsPrivacyPillEl.innerHTML = `&#9888; ${escapeHtml(warnText)}`;
        this.wsPrivacyPillEl.title = `${orgName} · ${stateLabel}`;
      }
    }
    if (this._accountMenuOpen) {
      this._renderAccountMenuContents();
    }
    this._syncMobileChrome();
  }

  _buildAccountMenuModel() {
    const activeTeam = this.teamClient?.getActiveTeam?.() || null;
    const teams = Array.isArray(this.teamClient?.teams) ? this.teamClient.teams : [];
    const orgName = activeTeam?.name || this.teamClient?.orgName || this._teamConfig?.orgName || 'ClearNC Cloud';
    return buildAccountMenuModel({
      user: this._teamUser,
      teams,
      activeTeamId: this.teamClient?.activeTeamId || activeTeam?.id || null,
      multiTenant: Boolean(this._cloudMultiTenant),
      orgName,
      wsState: this.teamClient?.wsState || 'disconnected',
      theme: this._theme,
      mode: this._mode,
    });
  }

  _renderAccountMenuContents() {
    const menuEl = this.teamAccountMenuEl;
    if (!menuEl || !this._teamUser) return;
    const model = this._buildAccountMenuModel();
    const checkSvg =
      '<svg width="13" height="13" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M3.2 8.4l3.1 3.1 6.5-6.8"/></svg>';
    const sunSvg =
      '<svg width="13" height="13" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M7.5 1H8.5V3.5H7.5z"/><path d="M10.8 3.4H13.3V4.4H10.8z" transform="rotate(-45 12.041 3.923)"/><path d="M12.5 7.5H15V8.5H12.5z"/><path d="M11.6 10.8H12.6V13.3H11.6z" transform="rotate(-45 12.075 12.04)"/><path d="M7.5 12.5H8.5V15H7.5z"/><path d="M2.7 11.6H5.2V12.6H2.7z" transform="rotate(-45 3.96 12.078)"/><path d="M1 7.5H3.5V8.5H1z"/><path d="M3.4 2.7H4.4V5.2H3.4z" transform="rotate(-45 3.925 3.961)"/><path d="M8,6c1.1,0,2,0.9,2,2s-0.9,2-2,2S6,9.1,6,8S6.9,6,8,6 M8,5C6.3,5,5,6.3,5,8s1.3,3,3,3s3-1.3,3-3S9.7,5,8,5z"/></svg>';
    const moonSvg =
      '<svg width="13" height="13" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M7.2,2.3c-1,4.4,1.7,8.7,6.1,9.8c0.1,0,0.1,0,0.2,0c-1.1,1.2-2.7,1.8-4.3,1.8c-0.1,0-0.2,0-0.2,0C5.6,13.8,3,11,3.2,7.7 C3.2,5.3,4.8,3.1,7.2,2.3 M8,1L8,1C4.1,1.6,1.5,5.3,2.1,9.1c0.6,3.3,3.4,5.8,6.8,5.9c0.1,0,0.2,0,0.3,0c2.3,0,4.4-1.1,5.8-3 c0.2-0.2,0.1-0.6-0.1-0.7c-0.1-0.1-0.2-0.1-0.3-0.1c-3.9-0.3-6.7-3.8-6.4-7.6C8.3,3,8.4,2.4,8.6,1.8c0.1-0.3,0-0.6-0.3-0.7 C8.1,1,8.1,1,8,1z"/></svg>';
    const reviewSvg =
      '<svg width="13" height="13" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><path d="M3 3.5h10v7.5H6.5L3 13.5V3.5z"/><path d="M6 6.5h4M6 8.8h2.5"/></svg>';
    const companySectionHtml = model.showCompanySection
      ? `
        <div class="account-menu-divider" role="separator"></div>
        <div class="account-menu-section-label">Company / Team</div>
        ${
          model.teams.length > 0
            ? model.teams
                .map(
                  (t) => `
                    <button type="button"
                            class="account-menu-item${t.active ? ' is-active' : ''}"
                            role="menuitemradio"
                            aria-checked="${t.active ? 'true' : 'false'}"
                            data-account-act="switch-team"
                            data-team-id="${escapeHtml(t.id)}">
                      <span class="account-menu-check" aria-hidden="true">${t.active ? checkSvg : ''}</span>
                      <span class="account-menu-item-label">${escapeHtml(t.name)}</span>
                      ${t.memberCount != null ? `<span class="account-menu-item-meta">${t.memberCount}</span>` : ''}
                    </button>
                  `
                )
                .join('')
            : '<div class="account-menu-empty">No company or team yet</div>'
        }
        ${
          model.canManageMembers
            ? `<button type="button" class="account-menu-item" role="menuitem" data-account-act="team-members">
                 <span class="account-menu-check" aria-hidden="true"></span>
                 <span class="account-menu-item-label">Invite / Manage Members&hellip;</span>
               </button>`
            : ''
        }
        <button type="button" class="account-menu-item" role="menuitem" data-account-act="team-create">
          <span class="account-menu-check" aria-hidden="true">+</span>
          <span class="account-menu-item-label">Create New Company / Team&hellip;</span>
        </button>
      `
      : '';

    const studioSectionHtml = `
      <div class="account-menu-divider" role="separator"></div>
      <div class="account-menu-section-label">Studio</div>
      <button type="button" class="account-menu-item" role="menuitem" data-account-act="toggle-theme">
        <span class="account-menu-icon" aria-hidden="true">${model.theme === 'dark' ? sunSvg : moonSvg}</span>
        <span class="account-menu-item-label">${escapeHtml(model.themeToggleLabel)}</span>
      </button>
      <button type="button" class="account-menu-item${model.isViewMode ? ' is-active' : ''}" role="menuitemcheckbox" aria-checked="${model.isViewMode ? 'true' : 'false'}" data-account-act="toggle-view-mode">
        <span class="account-menu-check" aria-hidden="true">${model.isViewMode ? checkSvg : ''}</span>
        <span class="account-menu-item-label">View-Only Mode</span>
      </button>
      <button type="button" class="account-menu-item" role="menuitem" data-account-act="open-review">
        <span class="account-menu-icon" aria-hidden="true">${reviewSvg}</span>
        <span class="account-menu-item-label">Submit for Review / Report Issue&hellip;</span>
      </button>
    `;

    menuEl.innerHTML = `
      <div class="account-menu-header">
        <div class="account-menu-name">${escapeHtml(model.userName)}</div>
        ${model.userEmail ? `<div class="account-menu-email">${escapeHtml(model.userEmail)}</div>` : ''}
        <div class="account-menu-sync" data-state="${escapeHtml(model.syncState)}">
          <span class="team-sync-dot" data-state="${escapeHtml(model.syncState)}" aria-hidden="true"></span>
          <span>${escapeHtml(model.syncLabel)}</span>
        </div>
      </div>
      ${companySectionHtml}
      ${studioSectionHtml}
      <div class="account-menu-divider" role="separator"></div>
      <button type="button" class="account-menu-item is-danger" role="menuitem" data-account-act="signout">
        <span class="account-menu-check" aria-hidden="true"></span>
        <span class="account-menu-item-label">Sign Out</span>
      </button>
    `;
  }

  _toggleAccountMenu() {
    if (this._accountMenuOpen) {
      this._closeAccountMenu({ restoreFocus: false });
    } else {
      this._openAccountMenu();
    }
  }

  _openAccountMenu() {
    const menuEl = this.teamAccountMenuEl;
    const triggerEl = this.teamUserChipEl;
    if (!menuEl || !triggerEl || !this._teamUser) return;

    this._closeFileContextMenu({ restoreFocus: false });
    this._closeAllTeamNewMenus();
    this._setMachinePickerOpen(false);
    this._closeAccountMenu({ restoreFocus: false });

    this._renderAccountMenuContents();

    menuEl.style.visibility = 'hidden';
    menuEl.style.left = '0px';
    menuEl.style.top = '0px';
    menuEl.style.maxHeight = '';
    menuEl.hidden = false;
    menuEl.setAttribute('aria-hidden', 'false');

    const rect = menuEl.getBoundingClientRect();
    const anchorRect = triggerEl.getBoundingClientRect();
    const pos = clampContextMenuPosition({
      anchorRect,
      menuWidth: rect.width || 248,
      menuHeight: rect.height || 240,
      viewportWidth: window.innerWidth || 1280,
      viewportHeight: window.innerHeight || 800,
      margin: 8,
      gap: 6,
    });

    menuEl.style.left = `${pos.left}px`;
    menuEl.style.top = `${pos.top}px`;
    menuEl.style.maxHeight = `${pos.maxHeight}px`;
    menuEl.style.visibility = '';
    menuEl.classList.add('is-open');

    this._accountMenuOpen = true;
    triggerEl.classList.add('is-open');
    triggerEl.setAttribute('aria-expanded', 'true');

    this._onAccountMenuDocPointerDown = (e) => {
      const path = typeof e.composedPath === 'function' ? e.composedPath() : [e.target];
      if (path.includes(menuEl) || path.includes(triggerEl)) return;
      this._closeAccountMenu({ restoreFocus: false });
    };
    this._onAccountMenuDocKeyDown = (e) => {
      if (e.key === 'Escape') {
        e.preventDefault();
        e.stopPropagation();
        this._closeAccountMenu({ restoreFocus: true });
      }
    };
    this._onAccountMenuResize = () => {
      this._closeAccountMenu({ restoreFocus: false });
    };
    document.addEventListener('pointerdown', this._onAccountMenuDocPointerDown, true);
    document.addEventListener('keydown', this._onAccountMenuDocKeyDown, true);
    window.addEventListener('resize', this._onAccountMenuResize, { passive: true });
  }

  _closeAccountMenu({ restoreFocus = false } = {}) {
    if (this._onAccountMenuDocPointerDown) {
      document.removeEventListener('pointerdown', this._onAccountMenuDocPointerDown, true);
      this._onAccountMenuDocPointerDown = null;
    }
    if (this._onAccountMenuDocKeyDown) {
      document.removeEventListener('keydown', this._onAccountMenuDocKeyDown, true);
      this._onAccountMenuDocKeyDown = null;
    }
    if (this._onAccountMenuResize) {
      window.removeEventListener('resize', this._onAccountMenuResize);
      this._onAccountMenuResize = null;
    }
    const wasOpen = this._accountMenuOpen;
    this._accountMenuOpen = false;
    if (this.teamAccountMenuEl) {
      this.teamAccountMenuEl.classList.remove('is-open');
      this.teamAccountMenuEl.hidden = true;
      this.teamAccountMenuEl.setAttribute('aria-hidden', 'true');
      this.teamAccountMenuEl.innerHTML = '';
    }
    if (this.teamUserChipEl) {
      this.teamUserChipEl.classList.remove('is-open');
      this.teamUserChipEl.setAttribute('aria-expanded', 'false');
      if (restoreFocus && wasOpen) {
        try {
          this.teamUserChipEl.focus();
        } catch (_e) { /* ignore */ }
      }
    }
  }

  async _handleAccountMenuAction(act, teamId = '') {
    this._closeAccountMenu({ restoreFocus: false });
    if (act === 'switch-team' && teamId) {
      await this._switchActiveTeam(teamId);
    } else if (act === 'team-members') {
      await this._openTeamMembersModal();
    } else if (act === 'team-create') {
      this._openCreateTeamModal();
    } else if (act === 'toggle-theme') {
      const next = this._theme === 'dark' ? 'light' : 'dark';
      this._saveTheme?.(next);
      this.theme = next;
    } else if (act === 'toggle-view-mode') {
      this.mode = this._mode === 'view' ? 'edit' : 'view';
    } else if (act === 'open-review') {
      this._openReviewModal();
    } else if (act === 'signout') {
      await this._handleTeamSignOut();
    }
  }

  _closeAllTeamNewMenus() {
    for (const wrap of [this.wsTeamNewPersonalEl, this.wsTeamNewSharedEl]) {
      if (!wrap) continue;
      wrap.classList.remove('is-open');
      const btn = wrap.querySelector('[data-action="ws-team-new-toggle"]');
      btn?.setAttribute('aria-expanded', 'false');
    }
  }

  _bindTeamWorkspaceEvents() {
    const sr = this.shadowRoot;

    // Guest Sign In / Create Account triggers (top bar + sidebar banner)
    sr.querySelectorAll('[data-action="open-cloud-auth"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        if (!this._cloudMultiTenant) return;
        this._showMultiTenantAuthModal({ tab: this._pendingInvite?.valid ? 'signup' : 'login' });
      });
    });

    // Top-right Account Avatar button & floating Account/Company dropdown menu
    this.teamUserChipEl?.addEventListener('click', (e) => {
      e.stopPropagation();
      this._toggleAccountMenu();
    });
    this.teamAccountMenuEl?.addEventListener('click', async (e) => {
      const btn = e.target.closest('[data-account-act]');
      if (!btn || btn.disabled) return;
      e.stopPropagation();
      await this._handleAccountMenuAction(btn.dataset.accountAct, btn.dataset.teamId || '');
    });

    // Legacy sign out button guard
    sr.querySelector('[data-action="team-signout"]')?.addEventListener('click', () => {
      this._handleTeamSignOut();
    });

    // Sidebar zero-team link (company switching & management now live in top-right RA Account menu)
    if (this.wsTeamSwitcherWrapEl) {
      this.wsTeamSwitcherWrapEl.addEventListener('click', async (e) => {
        const btn = e.target.closest('[data-action]');
        if (!btn) return;
        const act = btn.dataset.action;
        if (act === 'team-create-open') {
          this._openCreateTeamModal();
        } else if (act === 'team-members-open') {
          await this._openTeamMembersModal();
        }
      });
    }

    // Sidebar search filter
    if (this.wsTeamSearchEl) {
      this.wsTeamSearchEl.addEventListener('input', () => {
        this._teamSearchQuery = this.wsTeamSearchEl.value || '';
        this.wsTeamSearchClearEl?.classList.toggle('visible', this._teamSearchQuery.length > 0);
        this._renderTeamSidebar();
      });
    }
    this.wsTeamSearchClearEl?.addEventListener('click', () => {
      this._teamSearchQuery = '';
      if (this.wsTeamSearchEl) {
        this.wsTeamSearchEl.value = '';
        this.wsTeamSearchEl.focus();
      }
      this.wsTeamSearchClearEl.classList.remove('visible');
      this._renderTeamSidebar();
    });

    // Collapsible Built-in Examples toggle in Team Mode
    sr.querySelector('[data-action="ws-ex-toggle"]')?.addEventListener('click', () => {
      this._teamCollapsed.examples = !this._teamCollapsed.examples;
      this.wsExSectionEl?.classList.toggle('is-team-collapsed', this._teamCollapsed.examples);
      const btn = sr.querySelector('[data-action="ws-ex-toggle"]');
      btn?.setAttribute('aria-expanded', this._teamCollapsed.examples ? 'false' : 'true');
    });

    // Trash button
    sr.querySelector('[data-action="ws-team-trash-open"]')?.addEventListener('click', async () => {
      await this._openTrashModal();
    });

    // + Folder buttons on Personal & Shared headers
    sr.querySelectorAll('[data-action="ws-team-new-folder"]').forEach((btn) => {
      btn.addEventListener('click', (e) => {
        e.stopPropagation();
        const scope = btn.dataset.scope === 'shared' ? 'shared' : 'personal';
        if (scope === 'shared' && !this._requireActiveTeamForShared()) return;
        this._openCreateFolderModal(scope, '');
      });
    });

    // Collapsible Personal / Shared toggles
    sr.querySelectorAll('[data-action="ws-team-toggle"]').forEach((btn) => {
      btn.addEventListener('click', () => {
        const key = btn.dataset.teamToggle;
        if (key !== 'personal' && key !== 'shared') return;
        this._teamCollapsed[key] = !this._teamCollapsed[key];
        const sec = sr.querySelector(`[data-team-section="${key}"]`);
        sec?.classList.toggle('is-collapsed-section', this._teamCollapsed[key]);
        btn.setAttribute('aria-expanded', this._teamCollapsed[key] ? 'false' : 'true');
      });
    });

    // + New dropdown menus on Personal & Shared
    for (const wrap of [this.wsTeamNewPersonalEl, this.wsTeamNewSharedEl]) {
      if (!wrap) continue;
      const toggleBtn = wrap.querySelector('[data-action="ws-team-new-toggle"]');
      toggleBtn?.addEventListener('click', (e) => {
        e.stopPropagation();
        const willOpen = !wrap.classList.contains('is-open');
        this._closeAllTeamNewMenus();
        if (willOpen) {
          wrap.classList.add('is-open');
          toggleBtn.setAttribute('aria-expanded', 'true');
          const folderInput = wrap.querySelector('.ws-team-new-folder-input');
          if (folderInput) {
            folderInput.value = '';
            requestAnimationFrame(() => folderInput.focus());
          }
        }
      });
      wrap.addEventListener('click', (e) => {
        e.stopPropagation();
        const flavorBtn = e.target.closest('[data-team-new-flavor]');
        if (!flavorBtn) return;
        const flavor = flavorBtn.dataset.teamNewFlavor;
        const scope = flavorBtn.dataset.scope || wrap.dataset.teamNewScope || 'personal';
        const folderInput = wrap.querySelector('.ws-team-new-folder-input');
        const folder = normalizeFolderPath(folderInput?.value || '');
        this._closeAllTeamNewMenus();
        this._createNewTeamProgram(scope, flavor, folder);
      });
    }

    // Delegated clicks, folder tree toggles/actions, inline rename, and full HTML5 Drag-and-Drop
    if (this.wsTeamSectionsEl) {
      this.wsTeamSectionsEl.addEventListener('click', async (e) => {
        const folderActBtn = e.target.closest('[data-team-folder-act]');
        if (folderActBtn) {
          e.stopPropagation();
          const act = folderActBtn.dataset.teamFolderAct;
          const scope = folderActBtn.dataset.scope === 'shared' ? 'shared' : 'personal';
          const folderPath = folderActBtn.dataset.folderPath || '';
          if (!folderPath) return;
          if (act === 'new-file') {
            this._openCreateFileInFolderModal(scope, folderPath);
          } else if (act === 'new-subfolder') {
            this._openCreateFolderModal(scope, folderPath);
          } else if (act === 'rename') {
            this._openRenameMoveFolderModal(scope, folderPath);
          } else if (act === 'delete') {
            this._confirmDeleteFolder(scope, folderPath);
          }
          return;
        }

        const folderToggle = e.target.closest('[data-team-folder-toggle]');
        if (folderToggle) {
          e.stopPropagation();
          const key = folderToggle.dataset.teamFolderToggle;
          if (!key) return;
          if (this._teamCollapsedFolders.has(key)) {
            this._teamCollapsedFolders.delete(key);
          } else {
            this._teamCollapsedFolders.add(key);
          }
          this._saveCollapsedTeamFolders();
          this._renderTeamSidebar();
          return;
        }

        if (e.target.closest('[data-file-menu-trigger]') || e.target.closest('.ws-rename-input')) return;

        const row = e.target.closest('[data-team-file-id]');
        if (row) {
          const scope = row.dataset.teamFileScope;
          const id = row.dataset.teamFileId;
          const fileName = row.dataset.teamFileName || 'program.cnc';
          await this._activateTeamFile(scope, id);
          if (this._uiMode === 'mobile') {
            this._onMobileFileOpened(fileName);
          } else if (window.innerWidth <= 860) {
            this._sidebarOpen = false;
            this._syncSidebarVisibility();
          }
        }
      });

      this.wsTeamSectionsEl.addEventListener('keydown', async (e) => {
        const inp = e.target.closest('.ws-rename-input[data-team-rename-id]');
        if (!inp) return;
        if (e.key === 'Enter') {
          e.preventDefault();
          await this._commitTeamInlineRename(
            inp.dataset.teamRenameScope,
            inp.dataset.teamRenameId,
            inp.value
          );
        } else if (e.key === 'Escape') {
          e.preventDefault();
          this._teamRenamingKey = null;
          this._renderTeamSidebar();
        }
      });

      this.wsTeamSectionsEl.addEventListener('focusout', async (e) => {
        const inp = e.target.closest('.ws-rename-input[data-team-rename-id]');
        if (!inp || !this._teamRenamingKey) return;
        await this._commitTeamInlineRename(
          inp.dataset.teamRenameScope,
          inp.dataset.teamRenameId,
          inp.value
        );
      });

      // Full HTML5 Drag-and-Drop for Files AND Folders (within scope, to root, into folders, across Personal <-> Shared)
      const clearDropHighlights = () => {
        this.wsTeamSectionsEl.querySelectorAll('.is-drop-target').forEach((el) => {
          el.classList.remove('is-drop-target');
        });
      };

      const clearAutoExpandTimer = () => {
        if (this._teamDragExpandTimer) {
          clearTimeout(this._teamDragExpandTimer);
          this._teamDragExpandTimer = null;
        }
        this._teamDragExpandKey = null;
      };

      const scheduleAutoExpand = (key, fn) => {
        if (this._teamDragExpandKey === key) return;
        clearAutoExpandTimer();
        this._teamDragExpandKey = key;
        this._teamDragExpandTimer = setTimeout(() => {
          this._teamDragExpandTimer = null;
          this._teamDragExpandKey = null;
          fn();
        }, 400);
      };

      this.wsTeamSectionsEl.addEventListener('dragstart', (e) => {
        if (e.target.closest('[data-file-menu-trigger]') || e.target.closest('.ws-rename-input')) {
          e.preventDefault();
          return;
        }
        this._closeFileContextMenu({ restoreFocus: false });
        const fileRow = e.target.closest('[data-team-file-id]');
        if (fileRow) {
          if (fileRow.getAttribute('draggable') === 'false') {
            e.preventDefault();
            return;
          }
          const payload = {
            kind: 'file',
            scope: fileRow.dataset.teamFileScope,
            id: fileRow.dataset.teamFileId,
            name: fileRow.dataset.teamFileName || 'program.cnc',
            folder: fileRow.dataset.teamFileFolder || '',
          };
          this._draggingTeamFile = payload;
          fileRow.classList.add('is-dragging');
          if (e.dataTransfer) {
            e.dataTransfer.effectAllowed = 'move';
            try {
              e.dataTransfer.setData('application/x-clearnc-team-file', JSON.stringify(payload));
              e.dataTransfer.setData('text/plain', payload.name);
            } catch (_err) { /* ignore */ }
          }
          return;
        }

        const folderHead = e.target.closest('[data-team-folder-drag]');
        if (folderHead) {
          const payload = {
            kind: 'folder',
            scope: folderHead.dataset.scope,
            path: folderHead.dataset.folderPath,
            name: folderHead.dataset.folderName || folderHead.dataset.folderPath,
          };
          this._draggingTeamFile = payload;
          folderHead.closest('.ws-team-folder-group')?.classList.add('is-dragging');
          if (e.dataTransfer) {
            e.dataTransfer.effectAllowed = 'move';
            try {
              e.dataTransfer.setData('application/x-clearnc-team-file', JSON.stringify(payload));
              e.dataTransfer.setData('text/plain', payload.path);
            } catch (_err) { /* ignore */ }
          }
        }
      });

      this.wsTeamSectionsEl.addEventListener('dragend', () => {
        this._draggingTeamFile = null;
        clearAutoExpandTimer();
        this.wsTeamSectionsEl.querySelectorAll('.is-dragging').forEach((el) => {
          el.classList.remove('is-dragging');
        });
        this.wsTeamSectionsEl.querySelectorAll('.is-drop-folder-active').forEach((el) => {
          el.classList.remove('is-drop-folder-active');
        });
        clearDropHighlights();
      });

      this.wsTeamSectionsEl.addEventListener('dragover', (e) => {
        const drag = this._draggingTeamFile;
        if (!drag) return;
        const folderGroup = e.target.closest('[data-team-drop-folder]');
        const sec = e.target.closest('[data-team-drop-scope]');
        if (!sec) {
          clearAutoExpandTimer();
          return;
        }
        const targetScope = sec.dataset.teamDropScope;

        // Hover auto-expand on collapsed section (Personal / Shared) or collapsed folder
        if (this._teamCollapsed[targetScope]) {
          scheduleAutoExpand(`sec:${targetScope}`, () => {
            this._setTeamSectionCollapsed(targetScope, false);
          });
        } else if (folderGroup) {
          const fPath = folderGroup.dataset.teamDropFolder || '';
          const fKey = `${targetScope}:${fPath}`;
          if (fPath && this._teamCollapsedFolders.has(fKey)) {
            scheduleAutoExpand(`folder:${fKey}`, () => {
              this._teamCollapsedFolders.delete(fKey);
              this._saveCollapsedTeamFolders();
              this._renderTeamSidebar();
            });
          } else {
            clearAutoExpandTimer();
          }
        } else {
          clearAutoExpandTimer();
        }

        const dropFolderPath = folderGroup ? (folderGroup.dataset.teamDropFolder || '') : null;
        const resolved = resolveTeamDropTarget({
          drag,
          targetScope,
          dropFolderPath,
          hasActiveTeam: Boolean(this.teamClient?.activeTeamId),
          isMultiTenant: Boolean(this._cloudMultiTenant),
        });
        if (!resolved.valid) {
          clearDropHighlights();
          return;
        }

        e.preventDefault();
        if (e.dataTransfer) e.dataTransfer.dropEffect = 'move';
        clearDropHighlights();
        const scopeLabel = targetScope === 'shared' ? this._getSharedScopeLabel() : 'My Personal';
        if (folderGroup) {
          folderGroup.classList.add('is-drop-target');
          sec.classList.add('is-drop-folder-active');
          const hint = sec.querySelector('.ws-team-drop-hint');
          if (hint) {
            hint.textContent =
              drag.kind === 'folder'
                ? `Drop folder "${drag.name}" into ${scopeLabel} / ${resolved.targetParent}`
                : `Drop "${drag.name}" into ${scopeLabel} / ${resolved.targetFolder}`;
          }
        } else {
          sec.classList.add('is-drop-target');
          sec.classList.remove('is-drop-folder-active');
          const hint = sec.querySelector('.ws-team-drop-hint');
          if (hint) {
            hint.textContent =
              drag.kind === 'folder'
                ? `Drop folder "${drag.name}" into ${scopeLabel} (root)`
                : `Drop "${drag.name}" into ${scopeLabel} (root)`;
          }
        }
      });

      this.wsTeamSectionsEl.addEventListener('dragleave', (e) => {
        if (!this._draggingTeamFile) return;
        const sec = e.target.closest('[data-team-drop-scope]');
        if (sec && !sec.contains(e.relatedTarget)) {
          sec.classList.remove('is-drop-target');
          sec.classList.remove('is-drop-folder-active');
          clearAutoExpandTimer();
        }
        const fg = e.target.closest('[data-team-drop-folder]');
        if (fg && !fg.contains(e.relatedTarget)) {
          fg.classList.remove('is-drop-target');
        }
      });

      this.wsTeamSectionsEl.addEventListener('drop', async (e) => {
        let drag = this._draggingTeamFile;
        if (!drag && e.dataTransfer) {
          try {
            const raw = e.dataTransfer.getData('application/x-clearnc-team-file');
            if (raw) drag = JSON.parse(raw);
          } catch (_err) { /* ignore */ }
        }
        clearAutoExpandTimer();
        clearDropHighlights();
        this.wsTeamSectionsEl.querySelectorAll('.is-drop-folder-active').forEach((el) => {
          el.classList.remove('is-drop-folder-active');
        });
        this._draggingTeamFile = null;
        if (!drag) return;

        const folderGroup = e.target.closest('[data-team-drop-folder]');
        const sec = e.target.closest('[data-team-drop-scope]');
        if (!sec) return;

        const targetScope = sec.dataset.teamDropScope;
        const dropFolderPath = folderGroup ? (folderGroup.dataset.teamDropFolder || '') : null;
        const resolved = resolveTeamDropTarget({
          drag,
          targetScope,
          dropFolderPath,
          hasActiveTeam: Boolean(this.teamClient?.activeTeamId),
          isMultiTenant: Boolean(this._cloudMultiTenant),
        });
        if (!resolved.valid) return;

        e.preventDefault();
        e.stopPropagation();

        if (resolved.kind === 'folder') {
          await this._renameMoveTeamFolder({
            scope: resolved.sourceScope,
            oldPath: resolved.oldPath,
            newPath: resolved.newPath,
            targetScope: resolved.targetScope,
          });
        } else {
          await this._moveTeamFile(drag.scope, drag.id, resolved.targetScope, resolved.targetFolder);
        }
      });
    }

    // Conflict & Deleted Banner actions
    this.teamConflictBannerEl?.addEventListener('click', async (e) => {
      const btn = e.target.closest('[data-conflict-act]');
      if (!btn) return;
      const act = btn.dataset.conflictAct;
      if (act === 'reload') {
        await this._resolveTeamConflictReload();
      } else if (act === 'save-personal') {
        await this._resolveTeamConflictSaveCopyToPersonal();
      } else if (act === 'overwrite') {
        await this._resolveTeamConflictOverwrite();
      } else if (act === 'toggle-diff') {
        this._teamConflictShowDiff = !this._teamConflictShowDiff;
        this._renderTeamConflictBanner();
      } else if (act === 'open-diff-modal') {
        this._openConflictDiffModal();
      } else if (act === 'save-deleted-personal') {
        await this._saveDeletedBufferToScope('personal');
      } else if (act === 'recreate-shared') {
        await this._saveDeletedBufferToScope('shared');
      } else if (act === 'dismiss') {
        this._teamConflict = null;
        this._renderTeamConflictBanner();
      }
    });
  }

  _bindTeamClientEvents() {
    this._cleanupTeamSubscriptions();
    if (!this.teamClient) return;

    this._teamUnsubs.push(
      this.teamClient.on('ws-state', () => {
        this._updateTeamSyncChrome();
      }),
      this.teamClient.on('auth-required', () => {
        this._handleSessionExpired();
      }),
      this.teamClient.on('teams-changed', () => {
        this._renderTeamSwitcher();
      }),
      this.teamClient.on('active-team-changed', () => {
        this._renderTeamSwitcher();
      }),
      this.teamClient.on('files-synced', () => {
        this._handleTeamFilesResynced();
      }),
      this.teamClient.on('file.created', (ev) => {
        this._handleTeamWsFileCreated(ev);
      }),
      this.teamClient.on('file.updated', (ev) => {
        this._handleTeamWsFileUpdated(ev);
      }),
      this.teamClient.on('file.deleted', (ev) => {
        this._handleTeamWsFileDeleted(ev);
      }),
      this.teamClient.on('folder.created', (ev) => {
        this._handleTeamWsFolderChanged('created', ev);
      }),
      this.teamClient.on('folder.updated', (ev) => {
        this._handleTeamWsFolderChanged('updated', ev);
      }),
      this.teamClient.on('folder.deleted', (ev) => {
        this._handleTeamWsFolderChanged('deleted', ev);
      }),
      this.teamClient.on('file.lock', (ev) => {
        this._handleTeamWsFileLock(ev);
      }),
      this.teamClient.on('crib.updated', (ev) => {
        this._handleTeamWsCribUpdated(ev);
      }),
      this.teamClient.on('presence.state', () => {
        this._renderTeamSidebar();
        this._renderTeamEditorTabs();
      })
    );
  }

  _renderTeamSwitcher() {
    if (!this._teamMode || !this._cloudMultiTenant || !this.wsTeamSwitcherWrapEl || !this.teamClient) {
      return;
    }
    const teams = Array.isArray(this.teamClient.teams) ? this.teamClient.teams : [];
    const activeTeam = this.teamClient.getActiveTeam();

    if (this.wsTeamSharedTitleEl) {
      this.wsTeamSharedTitleEl.textContent = activeTeam ? activeTeam.name : 'Shared Team';
    }
    if (this.wsTeamNewSharedEl) {
      this.wsTeamNewSharedEl.style.display = activeTeam ? '' : 'none';
    }
    if (this.wsTeamNewFolderSharedEl) {
      this.wsTeamNewFolderSharedEl.style.display = activeTeam ? '' : 'none';
    }

    if (teams.length === 0) {
      this.wsTeamSwitcherWrapEl.style.display = '';
      this.wsTeamSwitcherWrapEl.innerHTML = `
        <button type="button" class="ws-team-zero-link" data-action="team-create-open">+ Create a Company / Team</button>
      `;
    } else {
      // Company switcher, Invite/Members, and + New Team now live in the top-right Account dropdown menu.
      this.wsTeamSwitcherWrapEl.innerHTML = '';
      this.wsTeamSwitcherWrapEl.style.display = 'none';
    }
    if (this._accountMenuOpen) {
      this._renderAccountMenuContents();
    }
  }

  async _switchActiveTeam(teamId) {
    if (!this.teamClient || !this._cloudMultiTenant) return;
    if (!teamId || teamId === this.teamClient.activeTeamId) return;

    if (this._activeTeamFile && this._teamDirty && !this._teamConflict) {
      const ok = await this._saveActiveTeamFile({ explicit: false });
      if (!ok) {
        this._renderTeamSwitcher(); // revert select dropdown
        return;
      }
    }

    const wasSharedActive = this._activeTeamFile?.scope === 'shared';
    this._teamOpenTabs = this._teamOpenTabs.filter((t) => t.scope !== 'shared');
    if (wasSharedActive) {
      clearTimeout(this._teamSaveTimer);
      this._teamSaveTimer = null;
      this._activeTeamFile = null;
      this._teamSavedSource = '';
      this._teamDirty = false;
      this._teamConflict = null;
      this._renderTeamConflictBanner();
      this.teamClient.sendPresenceOpen(null);
    }

    this.teamClient.setActiveTeam(teamId);
    this._saveActiveTeamId(teamId);

    try {
      await this.teamClient.listFiles(teamId);
    } catch (err) {
      if (!(err instanceof TeamAuthError)) {
        this._showToast(`Failed to switch team: ${err?.message || 'Error'}`, { kind: 'warn' });
      }
    }

    await this._syncCompanyToolsAndSetup({ recompile: true });

    this._renderTeamSidebar();
    this._renderTeamEditorTabs();
    const activeTeam = this.teamClient.getActiveTeam();
    if (activeTeam) {
      this._showToast(`Switched to team "${activeTeam.name}"`);
    }

    if (wasSharedActive && !this._activeTeamFile) {
      const firstShared = this.teamClient.files.shared[0];
      const nextPersonalTab = this._teamOpenTabs[this._teamOpenTabs.length - 1];
      if (firstShared) {
        await this._activateTeamFile('shared', firstShared.id);
      } else if (nextPersonalTab) {
        await this._activateTeamFile(nextPersonalTab.scope, nextPersonalTab.id);
      } else {
        const fallback =
          this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
        if (fallback) this.loadExample(fallback.id);
      }
    }
  }

  _renderTeamSidebar() {
    if (!this._teamMode || !this.teamClient) return;
    this._renderTeamSwitcher();
    const personalAll = this.teamClient.files.personal || [];
    const sharedAll = this.teamClient.files.shared || [];
    const totalCount = personalAll.length + sharedAll.length;

    if (this.filesCountBadgeEl) this.filesCountBadgeEl.textContent = String(totalCount);
    if (this.wsTeamPersonalCountEl) this.wsTeamPersonalCountEl.textContent = String(personalAll.length);
    if (this.wsTeamSharedCountEl) this.wsTeamSharedCountEl.textContent = String(sharedAll.length);
    if (this.wsExCountEl) this.wsExCountEl.textContent = String(this.examples.length);

    const q = this._teamSearchQuery.trim().toLowerCase();
    const matchesQuery = (f) => {
      if (!q) return true;
      const hay = [
        f.name,
        f.folder,
        flavorPillLabel(f.flavor),
        f.flavor,
        f.updatedBy?.name,
        f.updatedBy?.email,
      ]
        .filter(Boolean)
        .join(' ')
        .toLowerCase();
      return hay.includes(q);
    };

    const personalFiltered = personalAll.filter((f) => matchesQuery(f) && this._matchesMobileFileFilter(f));
    const sharedFiltered = sharedAll.filter((f) => matchesQuery(f) && this._matchesMobileFileFilter(f));

    if (this.wsTeamPersonalListEl) {
      this.wsTeamPersonalListEl.innerHTML = this._renderTeamFileListHtml('personal', personalFiltered, personalAll.length);
    }
    if (this.wsTeamSharedListEl) {
      this.wsTeamSharedListEl.innerHTML = this._renderTeamFileListHtml('shared', sharedFiltered, sharedAll.length);
    }

    // Built-in Examples list (calm fixed-height rows with floating context menu)
    if (this.wsExListEl) {
      const hasActiveTeam = Boolean(this._activeTeamFile);
      const filteredExamples = this.examples.filter((ex) => this._matchesMobileFileFilter(ex));
      this.wsExListEl.innerHTML =
        filteredExamples.length === 0
          ? '<div class="ws-empty m-ws-empty-compact">No examples match this filter</div>'
          : filteredExamples
              .map((ex) =>
                this._renderExampleRowHtml(ex, {
                  isActive: !hasActiveTeam && this._activeExampleId === ex.id,
                })
              )
              .join('');
    }
  }

  _renderTeamFileListHtml(scope, files, totalInScope) {
    if (scope === 'shared' && this._cloudMultiTenant && !this.teamClient?.activeTeamId) {
      return '<div class="ws-empty">Create or join a team above to start sharing programs with your shop.</div>';
    }
    const q = this._teamSearchQuery.trim().toLowerCase();
    const explicitFoldersAll = Array.isArray(this.teamClient?.folders?.[scope])
      ? this.teamClient.folders[scope]
      : [];
    const explicitFolders = q
      ? explicitFoldersAll.filter((fl) => fl.path.toLowerCase().includes(q))
      : explicitFoldersAll;

    if (files.length === 0 && explicitFolders.length === 0) {
      if (q && totalInScope > 0) {
        return `<div class="ws-empty">No ${scope === 'shared' ? 'shared' : 'personal'} files match &ldquo;${escapeHtml(this._teamSearchQuery.trim())}&rdquo;.</div>`;
      }
      const sharedLabel = escapeHtml(this._getSharedScopeLabel());
      return scope === 'shared'
        ? `<div class="ws-empty">No shared programs in <strong>${sharedLabel}</strong> yet.<br>Click <strong>+ New</strong>, <strong>+ Folder</strong>, or drag a file from <strong>My Personal</strong> here to share.</div>`
        : '<div class="ws-empty">No personal programs yet.<br>Click <strong>+ New</strong>, <strong>+ Folder</strong>, drop a <code>.cnc</code> file, or save an example below.</div>';
    }

    const tree = buildFolderTree(files, explicitFolders);
    const parts = [];
    for (const f of tree.root) {
      parts.push(this._renderTeamFileRowHtml(scope, f));
    }
    for (const folderNode of tree.folders) {
      parts.push(this._renderTeamFolderNodeHtml(scope, folderNode, Boolean(q)));
    }
    return parts.join('');
  }

  _renderTeamFolderNodeHtml(scope, node, forceExpand = false) {
    const folderKey = `${scope}:${node.path}`;
    const isCollapsed = !forceExpand && this._teamCollapsedFolders.has(folderKey);
    const isEmpty = node.files.length === 0 && node.children.length === 0;
    const childHtml = [
      ...node.files.map((f) => this._renderTeamFileRowHtml(scope, f)),
      ...node.children.map((ch) => this._renderTeamFolderNodeHtml(scope, ch, forceExpand)),
    ].join('');

    return `
      <div class="ws-team-folder-group${isCollapsed ? ' is-folder-collapsed' : ''}"
           data-team-drop-folder="${escapeHtml(node.path)}"
           data-folder-depth="${node.depth}"
           style="--folder-depth:${Math.min(node.depth, 5)};">
        <div class="ws-team-folder-head"
             draggable="true"
             data-team-folder-drag="true"
             data-scope="${escapeHtml(scope)}"
             data-folder-path="${escapeHtml(node.path)}"
             data-folder-name="${escapeHtml(node.name)}"
             title="Folder: ${escapeHtml(node.path)} (drag to move or drop files here)">
          <span class="ws-drag-grip" aria-hidden="true">&#8942;&#8942;</span>
          <button type="button" class="ws-team-folder-toggle" data-team-folder-toggle="${escapeHtml(folderKey)}" aria-expanded="${!isCollapsed}">
            <span class="ws-chevron" aria-hidden="true">&#9662;</span>
            <span aria-hidden="true">${isCollapsed ? '&#128193;' : '&#128194;'}</span>
            <span class="ws-team-folder-path">${escapeHtml(node.name)}</span>
          </button>
          <span class="ws-count">${node.totalFileCount}</span>
          <span class="ws-team-folder-actions">
            <button type="button" class="ws-folder-act-btn" data-team-folder-act="new-file" data-scope="${escapeHtml(scope)}" data-folder-path="${escapeHtml(node.path)}" title="New .cnc file in ${escapeHtml(node.path)}">+</button>
            <button type="button" class="ws-folder-act-btn" data-team-folder-act="new-subfolder" data-scope="${escapeHtml(scope)}" data-folder-path="${escapeHtml(node.path)}" title="New subfolder inside ${escapeHtml(node.path)}">&#128193;+</button>
            <button type="button" class="ws-folder-act-btn" data-team-folder-act="rename" data-scope="${escapeHtml(scope)}" data-folder-path="${escapeHtml(node.path)}" title="Rename or move folder">&#9998;</button>
            <button type="button" class="ws-folder-act-btn is-danger" data-team-folder-act="delete" data-scope="${escapeHtml(scope)}" data-folder-path="${escapeHtml(node.path)}" title="Delete folder">&times;</button>
          </span>
        </div>
        <div class="ws-team-folder-items">
          ${isEmpty ? '<div class="ws-team-folder-empty">Empty folder — drop files here</div>' : childHtml}
        </div>
      </div>
    `;
  }

  _renderTeamFileRowHtml(scope, f) {
    const isActive =
      this._activeTeamFile &&
      this._activeTeamFile.scope === scope &&
      this._activeTeamFile.id === f.id;
    const isJustMoved = this._teamJustMovedId && this._teamJustMovedId === `${scope}:${f.id}`;
    const isRenaming = this._teamRenamingKey === `${scope}:${f.id}`;
    const isViewer = this._isActiveTeamViewer();
    const canDrag = !isRenaming && !(scope === 'shared' && isViewer);
    const relTime = formatTeamRelativeTime(f.updatedAt);
    const authorName = f.updatedBy?.name || f.createdBy?.name || '';
    const verNum = Number(f.version) > 0 ? Math.floor(Number(f.version)) : 1;
    const verLabel = `v${verNum}`;
    const metaText =
      scope === 'shared'
        ? [authorName ? `Edited by ${authorName}` : '', relTime || (authorName ? '' : 'Shared'), verLabel]
            .filter(Boolean)
            .join(' · ')
        : [relTime || 'Just created', verLabel].filter(Boolean).join(' · ');

    const otherViewers = scope === 'shared' && this.teamClient?.getOtherViewers
      ? this.teamClient.getOtherViewers(f.id)
      : [];
    let viewerPillHtml = '';
    if (otherViewers.length > 0) {
      const editors = otherViewers.filter((u) => u.editing);
      if (editors.length > 0) {
        const firstEd = editors[0].name.split(/\s+/)[0] || editors[0].name;
        const lineHint = editors[0].line ? ` L${editors[0].line}` : '';
        const extra = otherViewers.length > 1 ? ` +${otherViewers.length - 1}` : '';
        const tip = `Actively editing: ${editors.map((u) => `${u.name}${u.line ? ` (line ${u.line})` : ''}`).join(', ')}`;
        viewerPillHtml = `<span class="ws-team-viewer-pill is-editing" title="${escapeHtml(tip)}"><span class="ws-team-viewer-dot"></span>Editing: ${escapeHtml(firstEd + lineHint + extra)}</span>`;
      } else {
        const firstViewer = otherViewers[0].name.split(/\s+/)[0] || otherViewers[0].name;
        const extra = otherViewers.length > 1 ? ` +${otherViewers.length - 1}` : '';
        const tip = `Currently viewing: ${otherViewers.map((u) => u.name).join(', ')}`;
        viewerPillHtml = `<span class="ws-team-viewer-pill" title="${escapeHtml(tip)}"><span class="ws-team-viewer-dot"></span>Viewing: ${escapeHtml(firstViewer + extra)}</span>`;
      }
    }

    let lockPillHtml = '';
    if (scope === 'shared' && f.lockedBy) {
      const isMine = Boolean(this._teamUser?.id && f.lockedBy === this._teamUser.id);
      const who = isMine ? 'You' : (f.lockedByName || 'Teammate').split(/\s+/)[0];
      lockPillHtml = `<span class="ws-team-lock-pill${isMine ? ' is-mine' : ''}" title="${escapeHtml(`Locked for editing by ${isMine ? 'you' : (f.lockedByName || 'a teammate')}`)}">&#128274; ${escapeHtml(who)}</span>`;
    }

    const renameVal = f.folder ? `${f.folder}/${f.name}` : f.name;
    const menuKey = `team:${scope}:${f.id}`;
    const isMenuOpen = this._fileContextMenu?.key === menuKey;

    return `
      <div class="ws-file-item ws-team-file-item${isActive ? ' active' : ''}${isJustMoved ? ' is-just-moved' : ''}${isMenuOpen ? ' is-menu-open' : ''}"
           draggable="${canDrag ? 'true' : 'false'}"
           data-team-file-id="${escapeHtml(f.id)}"
           data-team-file-scope="${escapeHtml(scope)}"
           data-team-file-name="${escapeHtml(f.name)}"
           data-team-file-folder="${escapeHtml(f.folder || '')}"
           title="${escapeHtml(f.folder ? `${f.folder}/${f.name}` : f.name)}">
        <div class="ws-file-main">
          ${
            isRenaming
              ? `<input type="text" class="ws-rename-input" data-team-rename-scope="${escapeHtml(scope)}" data-team-rename-id="${escapeHtml(f.id)}" value="${escapeHtml(renameVal)}" title="Enter filename or folder/filename.cnc" />`
              : `
                <div class="ws-file-row-top">
                  ${canDrag ? '<span class="ws-drag-grip ws-file-drag-grip" aria-hidden="true" title="Drag to move to another folder or workspace">&#8942;</span>' : ''}
                  <span class="ws-file-name">${escapeHtml(f.name)}</span>
                  <span class="ws-team-flavor-pill" data-flavor="${escapeHtml(f.flavor || 'mill_3axis')}">${flavorPillLabel(f.flavor)}</span>
                  <button type="button"
                          class="ws-file-menu-trigger${isMenuOpen ? ' is-open' : ''}"
                          draggable="false"
                          data-file-menu-trigger
                          data-file-menu-kind="team"
                          data-scope="${escapeHtml(scope)}"
                          data-file-id="${escapeHtml(f.id)}"
                          data-file-name="${escapeHtml(f.name)}"
                          aria-haspopup="menu"
                          aria-expanded="${isMenuOpen ? 'true' : 'false'}"
                          aria-label="More actions for ${escapeHtml(f.name)}"
                          title="More actions">&#8943;</button>
                </div>
                <div class="ws-file-row-sub">
                  <span class="ws-file-meta">${escapeHtml(metaText)}</span>
                  ${lockPillHtml}
                  ${viewerPillHtml}
                </div>
              `
          }
        </div>
      </div>
    `;
  }

  _renderTeamEditorTabs() {
    if (!this.editorTabsBarEl || !this._teamMode) return;
    const tabsHtml = [];
    const myId = this._teamUser?.id || '';
    const activeTeam = this.teamClient?.getActiveTeam?.();
    const isViewer = this._isActiveTeamViewer();
    const canForceUnlock = activeTeam?.role === 'owner' || activeTeam?.role === 'admin';

    for (const tab of this._teamOpenTabs) {
      const meta =
        this.teamClient?.getCachedFileMeta(tab.scope, tab.id) ||
        (this._activeTeamFile &&
        this._activeTeamFile.scope === tab.scope &&
        this._activeTeamFile.id === tab.id
          ? this._activeTeamFile
          : null);
      if (!meta) continue;
      const isActive =
        this._activeTeamFile &&
        this._activeTeamFile.scope === tab.scope &&
        this._activeTeamFile.id === tab.id;
      const scopeGlyph = tab.scope === 'shared' ? '&#127760;' : '&#128274;';
      const scopeTitle = tab.scope === 'shared' ? 'Shared Team' : 'My Personal';
      const dirtyPrefix = isActive && this._teamDirty ? '* ' : '';

      let tabLockHtml = '';
      if (tab.scope === 'shared') {
        const lockedBy = meta.lockedBy ?? (isActive ? this._activeTeamFile?.lockedBy : null) ?? null;
        const lockedByName = meta.lockedByName ?? (isActive ? this._activeTeamFile?.lockedByName : null) ?? null;
        if (!lockedBy) {
          if (!isViewer) {
            tabLockHtml = `<span class="editor-tab-lock is-unlocked" role="button" tabindex="0" data-action="team-toggle-lock" data-lock-file-id="${escapeHtml(tab.id)}" title="Lock file for exclusive editing" aria-label="Lock file for exclusive editing">&#128275;</span>`;
          }
        } else if (myId && lockedBy === myId) {
          tabLockHtml = `<span class="editor-tab-lock is-locked-mine" role="button" tabindex="0" data-action="team-toggle-lock" data-lock-file-id="${escapeHtml(tab.id)}" title="Locked by you — click to unlock" aria-label="Locked by you — click to unlock">&#128274;</span>`;
        } else {
          const holderName = lockedByName || 'teammate';
          const tip = canForceUnlock
            ? `Locked by ${holderName} — click to unlock`
            : `Locked by ${holderName}`;
          tabLockHtml = `<span class="editor-tab-lock is-locked-other" role="button" tabindex="0" data-action="team-toggle-lock" data-lock-file-id="${escapeHtml(tab.id)}" title="${escapeHtml(tip)}" aria-label="${escapeHtml(tip)}">&#128274;</span>`;
        }
      }

      tabsHtml.push(`
        <button type="button" class="editor-tab${isActive ? ' active' : ''}" role="tab" aria-selected="${isActive}" data-tab-team-scope="${escapeHtml(tab.scope)}" data-tab-team-id="${escapeHtml(tab.id)}" title="${escapeHtml(meta.folder ? `${meta.folder}/${meta.name}` : meta.name)} (${scopeTitle})">
          <span class="editor-tab-scope" aria-hidden="true">${scopeGlyph}</span>
          <span class="ws-flavor-dot" data-flavor="${escapeHtml(meta.flavor || 'mill_3axis')}"></span>
          <span class="editor-tab-label">${dirtyPrefix}${escapeHtml(meta.name)}</span>
          ${tabLockHtml}
          <span class="editor-tab-close" data-close-team-scope="${escapeHtml(tab.scope)}" data-close-team-tab="${escapeHtml(tab.id)}" title="Close tab">&times;</span>
        </button>
      `);
    }

    if (!this._activeTeamFile && this._activeExampleId) {
      const ex = this.examples.find((e) => e.id === this._activeExampleId);
      const exLabel = ex?.name || this._activeExampleId;
      tabsHtml.push(`
        <button type="button" class="editor-tab active" role="tab" aria-selected="true" data-tab-example-id="${escapeHtml(this._activeExampleId)}" title="${escapeHtml(exLabel)} (Built-in example)">
          <span class="ws-flavor-dot" data-flavor="${escapeHtml(ex?.flavor || this.programCtx.flavor || 'mill_3axis')}"></span>
          <span class="editor-tab-label">${this._exampleDirty ? '* ' : ''}${escapeHtml(exLabel)}</span>
          <span class="editor-tab-badge">Example</span>
        </button>
      `);
    }

    let presenceChipHtml = '';
    if (this._activeTeamFile && this._activeTeamFile.scope === 'shared') {
      const others = this.teamClient?.getOtherViewers(this._activeTeamFile.id) || [];
      if (others.length > 0) {
        const editors = others.filter((u) => u.editing);
        if (editors.length > 0) {
          const edNames = editors.map((u) => `${u.name.split(/\s+/)[0] || u.name}${u.line ? ` L${u.line}` : ''}`);
          const label = edNames.length <= 2 ? edNames.join(', ') : `${edNames[0]} +${edNames.length - 1}`;
          presenceChipHtml = `<span class="editor-presence-chip is-editing" title="Teammates actively editing: ${escapeHtml(editors.map((u) => u.name).join(', '))}"><span class="ws-team-viewer-dot"></span>Editing: ${escapeHtml(label)}</span>`;
        } else {
          const names = others.map((u) => u.name.split(/\s+/)[0] || u.name);
          const label = names.length <= 2 ? names.join(', ') : `${names[0]}, ${names[1]} +${names.length - 2}`;
          presenceChipHtml = `<span class="editor-presence-chip" title="Teammates currently viewing this file: ${escapeHtml(others.map((u) => u.name).join(', '))}"><span class="ws-team-viewer-dot"></span>Viewing: ${escapeHtml(label)}</span>`;
        }
      }
    }

    const historyBtnHtml = this._activeTeamFile
      ? `<button type="button" class="editor-history-btn" data-action="team-open-history" title="View version history &amp; visual diff">&#128339; v${this._activeTeamFile.version || 1}</button>`
      : '';

    const saveNoteBtnHtml = this._activeTeamFile
      ? `<button type="button" class="editor-note-btn" data-action="team-save-note" title="Save with a revision commit note">&#9998; Note</button>`
      : '';

    const saveBtnHtml = this._activeTeamFile
      ? `<button type="button" class="editor-save-btn${this._teamDirty ? ' is-dirty' : ''}" data-action="team-save-now" title="Save changes now (Ctrl+S)">Save</button>`
      : '';

    this.editorTabsBarEl.innerHTML = `
      <div class="editor-tabs-scroll">
        ${tabsHtml.join('')}
        <button type="button" class="editor-tab-add" data-action="tab-new-file" title="New .cnc program">+</button>
      </div>
      <div class="editor-tabs-right">
        ${presenceChipHtml}
        <span class="editor-save-pill" data-el="editor-save-pill" hidden></span>
        <button type="button" class="editor-find-btn" data-action="ide-find" title="Find &amp; Replace (Ctrl+F / Ctrl+H)" aria-label="Find &amp; Replace"><svg width="13" height="13" viewBox="0 0 16 16" fill="none" stroke="currentColor" stroke-width="1.7" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true"><circle cx="7" cy="7" r="4.5"/><path d="M10.4 10.4L14 14"/></svg></button>
        ${historyBtnHtml}
        ${saveNoteBtnHtml}
        ${saveBtnHtml}
      </div>
    `;
    this._renderTeamSaveIndicator();
  }

  _renderTeamSaveIndicator() {
    const pill = this.editorTabsBarEl?.querySelector('[data-el="editor-save-pill"]');
    if (!pill) return;
    pill.className = 'editor-save-pill';
    if (this._teamConflict) {
      pill.hidden = false;
      pill.classList.add('is-conflict');
      pill.innerHTML = `<span class="editor-save-dot"></span>${this._teamConflict.reason === 'deleted' ? 'Removed remotely' : 'Sync conflict'}`;
      return;
    }
    if (this._activeTeamFile) {
      if (this._teamSaving) {
        pill.hidden = false;
        pill.classList.add('is-saving');
        pill.innerHTML = '<span class="editor-save-dot"></span>Saving&hellip;';
      } else if (this._teamSaveError) {
        pill.hidden = false;
        pill.classList.add('is-conflict');
        pill.innerHTML = '<span class="editor-save-dot"></span>Save failed';
      } else if (this._teamDirty) {
        pill.hidden = false;
        pill.classList.add('is-saving');
        pill.innerHTML = '<span class="editor-save-dot"></span>Unsaved';
      } else {
        // Cleanly saved & synced: keep editor tab bar calm (sync dot is on top-right RA avatar & version is on vN button)
        pill.hidden = true;
        pill.innerHTML = '';
      }
    } else if (this._activeExampleId && this._exampleDirty) {
      pill.hidden = false;
      pill.textContent = 'Unsaved example edits';
    } else {
      pill.hidden = true;
      pill.innerHTML = '';
    }
  }

  _renderTeamConflictBanner() {
    if (!this.teamConflictBannerEl) return;
    const c = this._teamConflict;
    if (!c) {
      this.teamConflictBannerEl.className = 'team-conflict-banner';
      this.teamConflictBannerEl.innerHTML = '';
      this._renderTeamSaveIndicator();
      return;
    }

    if (c.reason === 'deleted') {
      const byBit = c.byName ? ` by ${escapeHtml(c.byName)}` : '';
      const scopeLabel = c.scope === 'shared' ? 'Shared Team' : 'My Personal';
      this.teamConflictBannerEl.className = 'team-conflict-banner visible is-deleted';
      this.teamConflictBannerEl.innerHTML = `
        <div class="team-conflict-head">
          <span>&#9888; &ldquo;${escapeHtml(c.name)}&rdquo; was deleted or moved out of ${scopeLabel}${byBit}</span>
        </div>
        <div class="team-conflict-desc">
          Your current code is still safe in the editor. Save a copy to My Personal so no work is lost.
        </div>
        <div class="team-conflict-actions">
          <button type="button" class="btn btn-primary" data-conflict-act="save-deleted-personal">Save Copy to Personal</button>
          ${c.scope === 'shared' ? '<button type="button" class="btn" data-conflict-act="recreate-shared">Re-create in Shared</button>' : ''}
          <button type="button" class="btn" data-conflict-act="dismiss">Dismiss</button>
        </div>
      `;
      this._renderTeamSaveIndicator();
      return;
    }

    const remoteVer = c.remoteFile?.version ? `v${c.remoteFile.version}` : 'a newer version';
    const byWho = c.byName || c.remoteFile?.updatedBy?.name || 'A teammate';
    const scopeLabel = c.scope === 'shared' ? 'Shared' : 'Personal';
    const hasRemoteSource = typeof c.remoteFile?.source === 'string';
    const diffPreviewHtml =
      hasRemoteSource && this._teamConflictShowDiff
        ? `<div class="team-conflict-diff-wrap">${this._renderVisualDiffHtml(c.remoteFile.source, this.source, {
            oldLabel: `${byWho} (${remoteVer})`,
            newLabel: 'Your Local Edits',
            contextLines: 2,
          })}</div>`
        : '';

    this.teamConflictBannerEl.className = 'team-conflict-banner visible';
    this.teamConflictBannerEl.innerHTML = `
      <div class="team-conflict-head">
        <span>&#9888; Concurrent Edit Conflict on &ldquo;${escapeHtml(c.name)}&rdquo;</span>
        ${
          hasRemoteSource
            ? `<div style="display:inline-flex;gap:6px;">
                 <button type="button" class="ws-team-act-chip" data-conflict-act="toggle-diff">${this._teamConflictShowDiff ? 'Hide Diff' : 'Show Diff'}</button>
                 <button type="button" class="ws-team-act-chip" data-conflict-act="open-diff-modal">Full Diff</button>
               </div>`
            : ''
        }
      </div>
      <div class="team-conflict-desc">
        <strong>${escapeHtml(byWho)}</strong> saved ${escapeHtml(remoteVer)} while you have unsaved local edits. Auto-save is paused until you choose how to resolve this:
      </div>
      ${diffPreviewHtml}
      <div class="team-conflict-actions">
        <button type="button" class="btn" data-conflict-act="reload">Reload Latest</button>
        <button type="button" class="btn btn-primary" data-conflict-act="save-personal">Save My Copy to Personal</button>
        <button type="button" class="btn btn-danger-outline" data-conflict-act="overwrite">Overwrite ${scopeLabel}</button>
      </div>
    `;
    this._renderTeamSaveIndicator();
  }

  _openTeamTab(scope, id) {
    if (!this._teamOpenTabs.some((t) => t.scope === scope && t.id === id)) {
      this._teamOpenTabs.push({ scope, id });
    }
  }

  async _activateTeamFile(scope, id, { preloadedFile = null } = {}) {
    if (!this._teamMode || !this.teamClient || !id) return;
    if (
      this._activeTeamFile &&
      this._activeTeamFile.scope === scope &&
      this._activeTeamFile.id === id &&
      !preloadedFile
    ) {
      return;
    }

    // Flush dirty edits on current file before switching
    if (this._activeTeamFile && this._teamDirty && !this._teamConflict) {
      const savedOk = await this._saveActiveTeamFile({ explicit: false });
      if (!savedOk) return; // keep current file open so user can resolve conflict
    }

    this._saveCurrentViewState();
    clearTimeout(this._teamSaveTimer);
    this._teamSaveTimer = null;

    let fullFile = preloadedFile;
    if (!fullFile || typeof fullFile.source !== 'string') {
      try {
        fullFile = await this.teamClient.getFile(scope, id);
      } catch (err) {
        if (err instanceof TeamAuthError) return;
        this._showToast(`Unable to open file: ${err?.message || 'Not found'}`, { kind: 'warn' });
        await this.teamClient.listFiles().catch(() => {});
        this._renderTeamSidebar();
        return;
      }
    }

    this._activeTeamFile = { ...fullFile };
    this._teamSavedSource = fullFile.source ?? '';
    this._teamDirty = false;
    this._teamSaving = false;
    this._teamSaveError = false;
    this._teamConflict = null;
    this._activeExampleId = null;
    this._exampleDirty = false;
    if (this.exampleSelectEl) this.exampleSelectEl.value = '';
    this._openTeamTab(fullFile.scope, fullFile.id);
    this._saveTeamLastFile(fullFile.scope, fullFile.id);

    this._activeFileOwnerKey = `team:${fullFile.scope}:${fullFile.id}`;
    this.visualizer?.setTargetCadMesh?.(this._stepCadMeshes.get(fullFile.id) || null, {
      ownerKey: this._activeFileOwnerKey,
      deferDeviation: true,
    });
    this.setSource(this._teamSavedSource, { compile: true });
    this._restoreViewState(`team:${fullFile.scope}:${fullFile.id}`);
    this._renderTeamConflictBanner();
    this._renderTeamEditorTabs();
    this._renderTeamSidebar();
    this._syncExampleEditBar();

    // Update Shared file presence on WebSocket
    this._stopTeamEditingPresence({ emit: false });
    this.teamClient.sendPresenceOpen(fullFile.scope === 'shared' ? fullFile.id : null);
  }

  async _closeTeamTab(scope, id) {
    const isActive =
      this._activeTeamFile &&
      this._activeTeamFile.scope === scope &&
      this._activeTeamFile.id === id;

    if (isActive && this._teamDirty && !this._teamConflict) {
      const ok = await this._saveActiveTeamFile({ explicit: false });
      if (!ok) return;
    }

    this._saveCurrentViewState();
    this._teamOpenTabs = this._teamOpenTabs.filter((t) => !(t.scope === scope && t.id === id));
    this._viewStates.delete(`team:${scope}:${id}`);

    if (isActive) {
      clearTimeout(this._teamSaveTimer);
      this._teamSaveTimer = null;
      this._activeTeamFile = null;
      this._teamSavedSource = '';
      this._teamDirty = false;
      this._teamConflict = null;
      this._renderTeamConflictBanner();
      this.teamClient?.sendPresenceOpen?.(null);

      const nextTab = this._teamOpenTabs[this._teamOpenTabs.length - 1];
      if (nextTab) {
        await this._activateTeamFile(nextTab.scope, nextTab.id);
      } else {
        const fallback =
          this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
        if (fallback) {
          this.loadExample(fallback.id);
        } else {
          this._renderTeamEditorTabs();
          this._renderTeamSidebar();
        }
      }
    } else {
      this._renderTeamEditorTabs();
      this._renderTeamSidebar();
    }
  }

  async _createNewTeamProgram(scope = 'personal', flavor = 'mill_3axis', folder = '') {
    if (!this.teamClient) return;
    if (scope === 'shared' && !this._requireActiveTeamForShared()) return;
    const validFlavor = NEW_TEMPLATES[flavor] ? flavor : 'mill_3axis';
    const defaultNames = {
      mill_3axis: 'new_3axis_part.cnc',
      mill_5axis: 'new_5axis_part.cnc',
      lathe: 'new_lathe_part.cnc',
      mill_turn: 'new_millturn_part.cnc',
    };
    const existing = new Set((this.teamClient.files[scope] || []).map((f) => f.name.toLowerCase()));
    let name = defaultNames[validFlavor] || 'untitled.cnc';
    if (existing.has(name.toLowerCase())) {
      const stem = name.replace(/\.cnc$/i, '');
      let idx = 2;
      while (existing.has(`${stem}_${idx}.cnc`.toLowerCase())) idx++;
      name = `${stem}_${idx}.cnc`;
    }
    try {
      const cleanFolder = normalizeFolderPath(folder);
      const file = await this.teamClient.createFile({
        scope,
        name,
        folder: cleanFolder,
        source: NEW_TEMPLATES[validFlavor],
        flavor: validFlavor,
      });
      this._expandTeamDestination(file.scope, file.folder || cleanFolder);
      await this._activateTeamFile(file.scope, file.id, { preloadedFile: file });
      this._flashMovedTeamFile(file.scope, file.id);
      this._syncMobileChrome();
      const locLabel = scope === 'shared' ? this._getSharedScopeLabel() : 'My Personal';
      if (this._uiMode === 'mobile') {
        this._setMobileTab('code');
        this._showToast(`Created "${file.name}"`, {
          actionLabel: '3D',
          onAction: () => this._setMobileTab('3d'),
        });
      } else {
        this._showToast(`Created "${file.name}" in ${locLabel}${file.folder ? ` / ${file.folder}` : ''}`);
      }
    } catch (err) {
      if (!(err instanceof TeamAuthError)) {
        this._showToast(`Failed to create program: ${err?.message || 'Error'}`, { kind: 'warn' });
      }
    }
  }

  async _saveExampleToTeam(ex, targetScope = 'personal') {
    if (!this.teamClient || !ex) return;
    if (targetScope === 'shared' && !this._requireActiveTeamForShared()) return;
    const baseName = `${String(ex.id || ex.name || 'example').replace(/\.cnc$/i, '')}.cnc`;
    try {
      const file = await this.teamClient.createFile({
        scope: targetScope,
        name: baseName,
        folder: '',
        source: ex.source,
        flavor: ex.flavor || 'mill_3axis',
      });
      await this._activateTeamFile(file.scope, file.id, { preloadedFile: file });
      this._showToast(
        `Saved "${file.name}" to ${targetScope === 'shared' ? this._getSharedScopeLabel() : 'My Personal'}`
      );
    } catch (err) {
      if (!(err instanceof TeamAuthError)) {
        this._showToast(`Save failed: ${err?.message || 'Error'}`, { kind: 'warn' });
      }
    }
  }

  async _forkCurrentExampleToTeam(targetScope = 'personal') {
    if (targetScope === 'shared' && !this._requireActiveTeamForShared()) return;
    const ex = this.examples.find((e) => e.id === this._activeExampleId);
    const savedView = this.editor?.getViewState?.() || null;
    const baseName = `${String(ex?.id || this.programCtx.programName || 'my_program').replace(/[^A-Za-z0-9_-]/g, '_')}.cnc`;
    try {
      const file = await this.teamClient.createFile({
        scope: targetScope,
        name: baseName,
        folder: '',
        source: this.source,
        flavor: this.programCtx.flavor || ex?.flavor || 'mill_3axis',
        material: this.programCtx.material || null,
      });
      if (savedView) {
        this._viewStates.set(`team:${file.scope}:${file.id}`, savedView);
      }
      await this._activateTeamFile(file.scope, file.id, { preloadedFile: file });
      this._showToast(
        `Saved "${file.name}" to ${targetScope === 'shared' ? this._getSharedScopeLabel() : 'My Personal'}`
      );
    } catch (err) {
      if (!(err instanceof TeamAuthError)) {
        this._showToast(`Save failed: ${err?.message || 'Error'}`, { kind: 'warn' });
      }
    }
  }

  async _importCncFilesToTeam(files, { silent = false } = {}) {
    const created = [];
    for (const file of files) {
      try {
        const text = await file.text();
        const parsed = parseImportedCncFile(file.name, text);
        const rec = await this.teamClient.createFile({
          scope: 'personal',
          name: parsed.name,
          folder: '',
          source: parsed.source,
          flavor: parsed.flavor,
          material: parsed.material,
        });
        created.push(rec);
      } catch (_e) { /* skip unreadable file */ }
    }
    if (created.length > 0) {
      await this._activateTeamFile('personal', created[0].id, { preloadedFile: created[0] });
      if (!silent) {
        this._showToast(
          created.length === 1
            ? `Imported "${created[0].name}" into My Personal`
            : `Imported ${created.length} .cnc files into My Personal`
        );
      }
    }
    return created;
  }

  _scheduleTeamAutoSave() {
    clearTimeout(this._teamSaveTimer);
    this._teamSaveTimer = setTimeout(() => {
      this._teamSaveTimer = null;
      if (this._teamMode && this._activeTeamFile && this._teamDirty && !this._teamConflict) {
        this._saveActiveTeamFile({ explicit: false });
      }
    }, 1200);
  }

  async _saveActiveTeamFile({ explicit = false, force = false, note = undefined, forceUnlock = false } = {}) {
    if (!this._teamMode || !this.teamClient || !this._activeTeamFile) return false;
    if (this._teamSaving) return false;
    clearTimeout(this._teamSaveTimer);
    this._teamSaveTimer = null;

    const active = this._activeTeamFile;
    const sourceToSave = this.source;
    const hasNote = typeof note === 'string' && note.trim().length > 0;
    if (!force && !hasNote && !this._teamDirty && sourceToSave === this._teamSavedSource) {
      if (explicit) this._showToast('All changes already synced');
      return true;
    }

    this._teamSaving = true;
    this._teamSaveError = false;
    this._renderTeamSaveIndicator();

    try {
      const patch = {
        source: sourceToSave,
        flavor: this.programCtx.flavor || active.flavor || 'mill_3axis',
        material: this.programCtx.material || active.material || null,
        expectedVersion: force ? undefined : active.version,
        force,
        forceUnlock,
      };
      if (hasNote) patch.note = note.trim();

      const updated = await this.teamClient.updateFile(active.scope, active.id, patch);

      this._teamSaving = false;
      this._stopTeamEditingPresence();
      // Only update active pointer if the same file is still open
      if (
        this._activeTeamFile &&
        this._activeTeamFile.scope === updated.scope &&
        this._activeTeamFile.id === updated.id
      ) {
        this._activeTeamFile = { ...updated, source: sourceToSave };
        this._teamSavedSource = sourceToSave;
        this._teamDirty = this.source !== this._teamSavedSource;
        this._teamConflict = null;
        this._renderTeamConflictBanner();
      }
      this._renderTeamSidebar();
      this._renderTeamEditorTabs();
      this._syncMobileChrome();
      if (explicit) {
        const noteSuffix = hasNote ? ` — "${note.trim()}"` : '';
        this._showToast(`Saved "${updated.name}" (v${updated.version})${noteSuffix}`);
      }
      return true;
    } catch (err) {
      this._teamSaving = false;
      if (err instanceof TeamConflictError) {
        const remote = err.current;
        this._teamConflict = {
          scope: active.scope,
          id: active.id,
          name: remote?.name || active.name,
          remoteFile: remote,
          reason: 'conflict',
          byName: remote?.updatedBy?.name || 'A teammate',
        };
        this._renderTeamConflictBanner();
        this._renderTeamSidebar();
        this._showToast('Concurrent edit conflict detected — review diff & choose how to resolve', {
          kind: 'warn',
        });
        return false;
      }
      if (err instanceof TeamLockedError) {
        if (active.scope === 'shared') {
          this.teamClient._applyLockToCachedFile(active.id, err);
          this._activeTeamFile = {
            ...active,
            lockedBy: err.lockedBy,
            lockedByName: err.lockedByName,
            lockedAt: err.lockedAt,
          };
        }
        this._renderTeamSaveIndicator();
        this._renderTeamEditorTabs();
        this._renderTeamSidebar();
        const locker = err.lockedByName || 'another teammate';
        const activeTeam = this.teamClient?.getActiveTeam?.();
        const canForce = activeTeam?.role === 'owner' || activeTeam?.role === 'admin';
        if (explicit && canForce) {
          this._showToast(`Locked by ${locker}`, {
            kind: 'warn',
            actionLabel: 'Force Save',
            onAction: () => this._saveActiveTeamFile({ explicit: true, force: true, forceUnlock: true, note }),
          });
        } else {
          this._showToast(`File is locked for editing by ${locker}`, { kind: 'warn' });
        }
        return false;
      }
      if (!(err instanceof TeamAuthError)) {
        this._teamSaveError = true;
        this._renderTeamSaveIndicator();
        const isViewerRo = err?.status === 403 && err?.data?.error === 'viewer_read_only';
        this._showToast(
          isViewerRo
            ? 'Read-only Viewer role — copy to My Personal to make edits'
            : `Save failed: ${err?.message || 'Network error'}`,
          { kind: 'warn' }
        );
      }
      return false;
    }
  }

  async _moveTeamFile(scope, id, targetScope, targetFolder = '', { targetTeamId = undefined, targetName = undefined } = {}) {
    if (!this.teamClient) return null;
    if (targetScope === 'shared' && !targetTeamId && !this._requireActiveTeamForShared()) return null;
    const isActive =
      this._activeTeamFile &&
      this._activeTeamFile.scope === scope &&
      this._activeTeamFile.id === id;

    if (isActive && this._teamDirty && !this._teamConflict) {
      const ok = await this._saveActiveTeamFile({ explicit: false });
      if (!ok) return null;
    }

    try {
      const cleanFolder = normalizeFolderPath(targetFolder);
      const moved = await this.teamClient.moveFile(scope, id, {
        targetScope,
        targetTeamId,
        targetFolder: cleanFolder,
        targetName,
      });

      const movedToOtherTeam =
        moved.scope === 'shared' &&
        this._cloudMultiTenant &&
        moved.teamId &&
        this.teamClient.activeTeamId &&
        moved.teamId !== this.teamClient.activeTeamId;

      // Update any open tab reference
      if (movedToOtherTeam) {
        this._teamOpenTabs = this._teamOpenTabs.filter((t) => !(t.scope === scope && t.id === id));
        if (isActive) {
          this._activeTeamFile = null;
          this._teamSavedSource = '';
          this._teamDirty = false;
          this.teamClient.sendPresenceOpen(null);
        }
      } else {
        this._teamOpenTabs = this._teamOpenTabs.map((t) =>
          t.scope === scope && t.id === id ? { scope: moved.scope, id: moved.id } : t
        );
        if (isActive) {
          this._activeTeamFile = { ...moved, source: moved.source ?? this._teamSavedSource };
          this._saveTeamLastFile(moved.scope, moved.id);
          this.teamClient.sendPresenceOpen(moved.scope === 'shared' ? moved.id : null);
        }
        this._expandTeamDestination(moved.scope, moved.folder || '');
      }

      this._renderTeamSidebar();
      this._renderTeamEditorTabs();
      this._syncMobileChrome();
      if (!movedToOtherTeam) {
        this._flashMovedTeamFile(moved.scope, moved.id);
      }

      const targetTeamName =
        moved.scope === 'shared' && moved.teamId
          ? this.teamClient.teams.find((t) => t.id === moved.teamId)?.name || this._getSharedScopeLabel()
          : this._getSharedScopeLabel();
      const destLabel = moved.scope === 'shared' ? targetTeamName : 'My Personal';
      this._showToast(`Moved "${moved.name}" to ${destLabel}${moved.folder ? ` / ${moved.folder}` : ''}`);
      return moved;
    } catch (err) {
      if (!(err instanceof TeamAuthError)) {
        this._showToast(`Move failed: ${err?.message || 'Error'}`, { kind: 'warn' });
      }
      return null;
    }
  }

  async _copyTeamFile(scope, id, targetScope, targetFolder = '', { targetTeamId = undefined, targetName = undefined } = {}) {
    if (!this.teamClient) return null;
    if (targetScope === 'shared' && !targetTeamId && !this._requireActiveTeamForShared()) return null;

    // Flush unsaved local edits first so the server copies the latest code
    const isActive =
      this._activeTeamFile &&
      this._activeTeamFile.scope === scope &&
      this._activeTeamFile.id === id;
    if (isActive && this._teamDirty && !this._teamConflict) {
      const ok = await this._saveActiveTeamFile({ explicit: false });
      if (!ok) return null;
    }

    try {
      const cleanFolder = normalizeFolderPath(targetFolder);
      const copied = await this.teamClient.copyFile(scope, id, {
        targetScope,
        targetTeamId,
        targetFolder: cleanFolder,
        targetName,
      });

      const copiedToOtherTeam =
        copied.scope === 'shared' &&
        this._cloudMultiTenant &&
        copied.teamId &&
        this.teamClient.activeTeamId &&
        copied.teamId !== this.teamClient.activeTeamId;

      if (!copiedToOtherTeam) {
        this._expandTeamDestination(copied.scope, copied.folder || '');
      }
      this._renderTeamSidebar();
      this._syncMobileChrome();
      if (!copiedToOtherTeam) {
        this._flashMovedTeamFile(copied.scope, copied.id);
      }

      const targetTeamName =
        copied.scope === 'shared' && copied.teamId
          ? this.teamClient.teams.find((t) => t.id === copied.teamId)?.name || this._getSharedScopeLabel()
          : this._getSharedScopeLabel();
      const destLabel = copied.scope === 'shared' ? targetTeamName : 'My Personal';
      this._showToast(`Copied "${copied.name}" to ${destLabel}${copied.folder ? ` / ${copied.folder}` : ''}`);
      return copied;
    } catch (err) {
      if (!(err instanceof TeamAuthError)) {
        this._showToast(`Copy failed: ${err?.message || 'Error'}`, { kind: 'warn' });
      }
      return null;
    }
  }

  async _downloadTeamFile(scope, id) {
    try {
      const isActive =
        this._activeTeamFile &&
        this._activeTeamFile.scope === scope &&
        this._activeTeamFile.id === id;
      if (isActive) {
        downloadTextFile(this._activeTeamFile.name, this.source);
        return;
      }
      const full = await this.teamClient.getFile(scope, id);
      downloadTextFile(full.name, full.source || '');
    } catch (err) {
      this._showToast(`Download failed: ${err?.message || 'Error'}`, { kind: 'warn' });
    }
  }

  async _commitTeamInlineRename(scope, id, rawInput) {
    const key = `${scope}:${id}`;
    if (this._teamRenamingKey !== key) return;
    this._teamRenamingKey = null;

    const cleaned = String(rawInput || '').trim().replace(/\\/g, '/');
    if (!cleaned) {
      this._renderTeamSidebar();
      return;
    }
    const meta = this.teamClient.getCachedFileMeta(scope, id);
    const parts = cleaned.split('/').filter(Boolean);
    const nextName = parts.pop() || meta?.name || 'untitled.cnc';
    const nextFolder = normalizeFolderPath(parts.join('/'));

    try {
      const updated = await this.teamClient.updateFile(scope, id, {
        name: nextName,
        folder: nextFolder,
      });
      if (
        this._activeTeamFile &&
        this._activeTeamFile.scope === scope &&
        this._activeTeamFile.id === id
      ) {
        this._activeTeamFile = { ...this._activeTeamFile, ...updated };
      }
      this._showToast(
        `Renamed to ${updated.folder ? `${updated.folder}/` : ''}${updated.name}`
      );
    } catch (err) {
      if (!(err instanceof TeamAuthError)) {
        this._showToast(`Rename failed: ${err?.message || 'Error'}`, { kind: 'warn' });
      }
    }
    this._renderTeamSidebar();
    this._renderTeamEditorTabs();
  }

  _confirmDeleteTeamFile(scope, id) {
    const rec = this.teamClient?.getCachedFileMeta(scope, id);
    if (!rec) return;
    const isShared = scope === 'shared';
    this._openConfirmModal({
      title: isShared ? 'Move Shared Program to Trash?' : 'Move Personal Program to Trash?',
      danger: true,
      bodyHtml: isShared
        ? `<p style="margin:0;">Move <strong>${escapeHtml(rec.name)}</strong> from <strong>${escapeHtml(this._getSharedScopeLabel())}</strong> to Trash?</p><p style="margin:0;font-size:11.5px;">Its full version history is preserved and can be restored anytime from <strong>Trash</strong>.</p>`
        : `<p style="margin:0;">Move <strong>${escapeHtml(rec.name)}</strong> from <strong>My Personal</strong> to Trash?</p><p style="margin:0;font-size:11.5px;">You can restore it or permanently delete it later from <strong>Trash</strong>.</p>`,
      actions: [
        { label: 'Cancel', cls: 'btn', onClick: () => this._closeConfirmModal() },
        {
          label: 'Move to Trash',
          cls: 'btn btn-danger-outline',
          onClick: async () => {
            this._closeConfirmModal();
            try {
              const wasActive =
                this._activeTeamFile &&
                this._activeTeamFile.scope === scope &&
                this._activeTeamFile.id === id;
              await this.teamClient.deleteFile(scope, id);
              this._teamOpenTabs = this._teamOpenTabs.filter(
                (t) => !(t.scope === scope && t.id === id)
              );
              this._viewStates.delete(`team:${scope}:${id}`);
              if (wasActive) {
                clearTimeout(this._teamSaveTimer);
                this._teamSaveTimer = null;
                this._stopTeamEditingPresence();
                this._activeTeamFile = null;
                this._teamSavedSource = '';
                this._teamDirty = false;
                this._teamConflict = null;
                this._renderTeamConflictBanner();
                this.teamClient.sendPresenceOpen(null);
                const nextTab = this._teamOpenTabs[this._teamOpenTabs.length - 1];
                if (nextTab) {
                  await this._activateTeamFile(nextTab.scope, nextTab.id);
                } else {
                  const fallback =
                    this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
                  if (fallback) this.loadExample(fallback.id);
                }
              }
              this._renderTeamSidebar();
              this._renderTeamEditorTabs();
              this._syncMobileChrome();
              this._showToast(`Moved "${rec.name}" to Trash`, {
                actionLabel: 'Open Trash',
                onAction: () => this._openTrashModal(),
              });
            } catch (err) {
              if (!(err instanceof TeamAuthError)) {
                this._showToast(`Delete failed: ${err?.message || 'Error'}`, { kind: 'warn' });
              }
            }
          },
        },
      ],
    });
  }

  _handleTeamWsFileCreated({ scope, file, by }) {
    this._renderTeamSidebar();
    this._syncMobileChrome();
    if (scope === 'shared' && by?.id && by.id !== this._teamUser?.id) {
      this._showToast(`${by.name || 'A teammate'} added "${file.name}" to ${this._getSharedScopeLabel()}`);
    }
  }

  async _handleTeamWsFileUpdated({ scope, file, source, by }) {
    this._renderTeamSidebar();
    this._renderTeamEditorTabs();
    this._syncMobileChrome();

    const active = this._activeTeamFile;
    const action = decideRemoteFileUpdateAction({
      activeFile: active,
      incomingFile: file,
      isDirty: this._teamDirty,
      isSaving: this._teamSaving,
    });
    if (action === 'ignore') return;

    let remoteSource = typeof source === 'string' ? source : null;
    let fullRemote = { ...file };
    if (remoteSource === null) {
      try {
        fullRemote = await this.teamClient.getFile(scope, file.id);
        remoteSource = fullRemote.source ?? '';
      } catch (_err) {
        return;
      }
    } else {
      fullRemote.source = remoteSource;
    }

    // Re-check active file in case user switched tabs while fetching
    if (
      !this._activeTeamFile ||
      this._activeTeamFile.scope !== scope ||
      this._activeTeamFile.id !== file.id
    ) {
      return;
    }

    const byName = by?.name || fullRemote.updatedBy?.name || 'A teammate';
    const isSelf = Boolean(by?.id && this._teamUser?.id && by.id === this._teamUser.id);
    const recheckedAction = decideRemoteFileUpdateAction({
      activeFile: this._activeTeamFile,
      incomingFile: fullRemote,
      isDirty: this._teamDirty,
      isSaving: this._teamSaving,
    });

    if (recheckedAction === 'apply_live') {
      const viewState = this.editor?.getViewState?.() || null;
      this._activeTeamFile = { ...fullRemote, source: remoteSource };
      this._teamSavedSource = remoteSource;
      this._teamConflict = null;
      this.setSource(remoteSource, { compile: true });
      if (viewState) {
        requestAnimationFrame(() => {
          this.editor?.setViewState?.(viewState, { focus: false });
        });
      }
      this._renderTeamConflictBanner();
      this._renderTeamEditorTabs();
      this._showToast(
        isSelf
          ? `Synced "${fullRemote.name}" (v${fullRemote.version})`
          : `Updated by ${byName} just now`
      );
    } else if (recheckedAction === 'conflict') {
      clearTimeout(this._teamSaveTimer);
      this._teamSaveTimer = null;
      this._teamConflict = {
        scope,
        id: file.id,
        name: fullRemote.name,
        remoteFile: fullRemote,
        reason: 'remote_edit',
        byName,
      };
      this._renderTeamConflictBanner();
    }
  }

  _handleTeamWsFolderChanged(kind, ev) {
    if (this._activeTeamFile && kind === 'updated' && ev?.oldPath && ev?.newPath) {
      const active = this._activeTeamFile;
      if (active.scope === ev.scope && active.folder) {
        if (active.folder === ev.oldPath) {
          this._activeTeamFile = { ...active, folder: ev.newPath };
        } else if (active.folder.startsWith(`${ev.oldPath}/`)) {
          this._activeTeamFile = {
            ...active,
            folder: `${ev.newPath}${active.folder.slice(ev.oldPath.length)}`,
          };
        }
      }
    }
    this._renderTeamSidebar();
    this._renderTeamEditorTabs();
    this._syncMobileChrome();
  }

  _handleTeamWsFileLock(ev) {
    if (
      this._activeTeamFile &&
      this._activeTeamFile.scope === 'shared' &&
      this._activeTeamFile.id === ev.fileId
    ) {
      this._activeTeamFile = {
        ...this._activeTeamFile,
        lockedBy: ev.lockedBy || null,
        lockedByName: ev.lockedByName || null,
        lockedAt: ev.lockedAt || null,
      };
    }
    this._renderTeamSidebar();
    this._renderTeamEditorTabs();
    if (ev?.by?.id && ev.by.id !== this._teamUser?.id) {
      const meta = this.teamClient?.getCachedFileMeta('shared', ev.fileId);
      const fname = meta?.name || 'Shared program';
      if (ev.lockedBy) {
        this._showToast(`${ev.lockedByName || ev.by.name || 'A teammate'} locked "${fname}" for editing`);
      } else {
        this._showToast(`${ev.by.name || 'A teammate'} unlocked "${fname}"`);
      }
    }
  }

  _clearCompanyToolsAndSetup({ recompile = true } = {}) {
    this._companyToolsLoadSeq = (this._companyToolsLoadSeq || 0) + 1;
    this.workspace?.clearCompanyToolsContext?.();
    this._toolsSetupModalHandle?.refresh?.();
    if (recompile && this.source?.trim()) {
      const activeCrib = this._getActiveToolCrib();
      if (activeCrib?.applyOffsetsToCompile !== false) {
        this.compileNow();
      }
    }
  }

  async _syncCompanyToolsAndSetup({ recompile = true } = {}) {
    if (!this.workspace) return;
    if (!this._teamMode || !this.teamClient || !this.teamClient.isAuthenticated) {
      this._clearCompanyToolsAndSetup({ recompile });
      return;
    }

    const isMulti = Boolean(this._cloudMultiTenant);
    const activeTeam = isMulti ? this.teamClient.getActiveTeam() : null;
    const teamId = isMulti ? (this.teamClient.activeTeamId || activeTeam?.id || null) : 'default';
    if (!teamId) {
      this._clearCompanyToolsAndSetup({ recompile });
      return;
    }

    const teamName = isMulti
      ? (activeTeam?.name || 'Team')
      : (this.teamClient.orgName || this._teamConfig?.orgName || 'Team Workspace');
    const readOnly = !this.teamClient.canEditActiveTeam();
    const loadSeq = (this._companyToolsLoadSeq = (this._companyToolsLoadSeq || 0) + 1);

    this.workspace.setCompanyToolsContext({
      teamId,
      teamName,
      readOnly,
      onSyncSave: async (bundle) => {
        try {
          const saved = await this.teamClient.saveTeamCrib(isMulti ? teamId : null, bundle);
          return {
            ok: true,
            updatedBy: saved?.updatedBy ?? this._teamUser?.id ?? null,
            updatedByName: saved?.updatedByName ?? this._teamUser?.name ?? null,
            updatedAt: saved?.updatedAt ?? new Date().toISOString(),
          };
        } catch (err) {
          if (err instanceof TeamAuthError) {
            this._handleSessionExpired();
          } else {
            const msg =
              err?.data?.error === 'viewer_read_only'
                ? `View-only access: cannot edit ${teamName} Tools & Setup`
                : `Could not sync ${teamName} Tools & Setup: ${err?.message || 'Error'}`;
            this._showToast(msg, { kind: 'warn' });
          }
          return { ok: false, error: err };
        }
      },
    });

    try {
      const res = await this.teamClient.getTeamCrib(isMulti ? teamId : null);
      if (loadSeq !== this._companyToolsLoadSeq) return;
      const currentTeamId = isMulti ? this.teamClient.activeTeamId : 'default';
      if (!this._teamMode || currentTeamId !== teamId) return;
      const payload = res?.crib !== undefined ? res.crib : (res?.payload ?? null);
      this.workspace.applyCompanyToolsAndSetup(teamId, payload, {
        teamName,
        readOnly,
        updatedBy: res?.updatedBy ?? null,
        updatedByName: res?.updatedByName ?? null,
        updatedAt: res?.updatedAt ?? null,
      });
      this._toolsSetupModalHandle?.refresh?.();
      if (recompile && this.source?.trim()) {
        const activeCrib = this._getActiveToolCrib();
        if (activeCrib?.applyOffsetsToCompile !== false) {
          this.compileNow();
        }
      }
    } catch (err) {
      if (loadSeq !== this._companyToolsLoadSeq) return;
      if (err instanceof TeamAuthError) {
        this._handleSessionExpired();
        return;
      }
      // Restore clean local fallback so previous company's tools never bleed on transient fetch error
      this.workspace.applyCompanyToolsAndSetup(teamId, null, { teamName, readOnly });
      this._toolsSetupModalHandle?.refresh?.();
    }
  }

  _handleTeamWsCribUpdated(ev) {
    if (!ev || !this._teamMode || !this.teamClient) return;
    const isMulti = Boolean(this._cloudMultiTenant);
    const expectedTeamId = isMulti ? this.teamClient.activeTeamId : 'default';
    if (isMulti) {
      if (!expectedTeamId || ev.teamId !== expectedTeamId) return;
    } else if (ev.teamId && ev.teamId !== 'default') {
      return;
    }

    const actorId = ev.by?.id || ev.updatedBy || '';
    const isSelf = Boolean(actorId && this._teamUser?.id && actorId === this._teamUser.id);
    const activeTeam = isMulti ? this.teamClient.getActiveTeam() : null;
    const teamName = activeTeam?.name || this.teamClient.orgName || this._teamConfig?.orgName || 'Team';
    const payload = ev.crib !== undefined ? ev.crib : (ev.payload ?? null);

    if (!isSelf) {
      this.workspace?.applyCompanyToolsAndSetup?.(expectedTeamId, payload, {
        teamName,
        readOnly: !this.teamClient.canEditActiveTeam(),
        updatedBy: ev.updatedBy ?? ev.by?.id ?? null,
        updatedByName: ev.updatedByName ?? ev.by?.name ?? null,
        updatedAt: ev.updatedAt ?? null,
      });
      this._toolsSetupModalHandle?.refresh?.();
      const activeCrib = this._getActiveToolCrib();
      if (activeCrib?.applyOffsetsToCompile !== false && this.source?.trim()) {
        this.compileNow();
      }
      const actorName = ev.by?.name || ev.updatedByName || 'A teammate';
      this._showToast(`${actorName} updated ${teamName} Tools & Setup`);
    } else {
      this._toolsSetupModalHandle?.refresh?.();
    }
  }

  _handleTeamWsFileDeleted({ scope, id, by }) {
    const active = this._activeTeamFile;
    const isActive = Boolean(active && active.scope === scope && active.id === id);

    if (!isActive) {
      this._teamOpenTabs = this._teamOpenTabs.filter((t) => !(t.scope === scope && t.id === id));
      this._viewStates.delete(`team:${scope}:${id}`);
      this._renderTeamSidebar();
      this._renderTeamEditorTabs();
      return;
    }

    clearTimeout(this._teamSaveTimer);
    this._teamSaveTimer = null;
    const byName = by?.name || '';
    this._teamConflict = {
      scope,
      id,
      name: active.name,
      folder: active.folder || '',
      remoteFile: null,
      reason: 'deleted',
      byName,
    };
    this._renderTeamConflictBanner();
    this._renderTeamSidebar();
    this._renderTeamEditorTabs();
  }

  async _handleTeamFilesResynced() {
    this._renderTeamSidebar();
    this._renderTeamEditorTabs();
    this._syncCompanyToolsAndSetup({ recompile: true }).catch(() => {});
    const active = this._activeTeamFile;
    if (!active) return;

    const latestMeta = this.teamClient.getCachedFileMeta(active.scope, active.id);
    if (!latestMeta) {
      // Active file was deleted or moved while we were disconnected
      if (!this._teamConflict) {
        this._handleTeamWsFileDeleted({ scope: active.scope, id: active.id, by: null });
      }
      return;
    }
    if (latestMeta.version > (active.version || 0)) {
      await this._handleTeamWsFileUpdated({
        scope: active.scope,
        file: latestMeta,
        source: null,
        by: latestMeta.updatedBy,
      });
    }
  }

  async _resolveTeamConflictReload() {
    const c = this._teamConflict;
    if (!c) return;
    let remote = c.remoteFile;
    if (!remote || typeof remote.source !== 'string') {
      try {
        remote = await this.teamClient.getFile(c.scope, c.id);
      } catch (err) {
        this._showToast(`Could not reload latest: ${err?.message || 'Error'}`, { kind: 'warn' });
        return;
      }
    }
    this._activeTeamFile = { ...remote };
    this._teamSavedSource = remote.source ?? '';
    this._teamDirty = false;
    this._teamConflict = null;
    this.setSource(this._teamSavedSource, { compile: true });
    this._renderTeamConflictBanner();
    this._renderTeamEditorTabs();
    this._renderTeamSidebar();
    this._showToast(`Reloaded latest "${remote.name}" (v${remote.version})`);
  }

  async _resolveTeamConflictSaveCopyToPersonal() {
    const c = this._teamConflict;
    const active = this._activeTeamFile;
    const baseName = (c?.name || active?.name || 'program.cnc').replace(/\.cnc$/i, '');
    const copyName = `${baseName} (my copy).cnc`;
    try {
      const created = await this.teamClient.createFile({
        scope: 'personal',
        name: copyName,
        folder: '',
        source: this.source,
        flavor: this.programCtx.flavor || active?.flavor || 'mill_3axis',
        material: this.programCtx.material || active?.material || null,
      });
      this._teamConflict = null;
      this._teamDirty = false;
      await this._activateTeamFile('personal', created.id, { preloadedFile: created });
      this._showToast(`Saved your edits as "${created.name}" in My Personal`);
    } catch (err) {
      this._showToast(`Failed to save copy: ${err?.message || 'Error'}`, { kind: 'warn' });
    }
  }

  async _resolveTeamConflictOverwrite() {
    const c = this._teamConflict;
    if (!c || !this._activeTeamFile) return;
    const ok = await this._saveActiveTeamFile({ explicit: true, force: true });
    if (ok) {
      this._showToast(`Overwrote "${this._activeTeamFile.name}" with your version`);
    }
  }

  async _saveDeletedBufferToScope(targetScope = 'personal') {
    const c = this._teamConflict;
    const active = this._activeTeamFile;
    const name = c?.name || active?.name || 'recovered.cnc';
    const folder = targetScope === 'shared' ? (c?.folder || active?.folder || '') : '';
    try {
      const created = await this.teamClient.createFile({
        scope: targetScope,
        name,
        folder,
        source: this.source,
        flavor: this.programCtx.flavor || active?.flavor || 'mill_3axis',
        material: this.programCtx.material || active?.material || null,
      });
      if (active) {
        this._teamOpenTabs = this._teamOpenTabs.filter(
          (t) => !(t.scope === active.scope && t.id === active.id)
        );
      }
      this._teamConflict = null;
      this._teamDirty = false;
      await this._activateTeamFile(created.scope, created.id, { preloadedFile: created });
      const label = targetScope === 'shared' ? 'Shared Team' : 'My Personal';
      this._showToast(`Saved "${created.name}" to ${label}`);
    } catch (err) {
      this._showToast(`Save failed: ${err?.message || 'Error'}`, { kind: 'warn' });
    }
  }

  _readSavedTeamLastFile() {
    try {
      const raw = localStorage.getItem('clearnc-team-last-file');
      if (!raw) return null;
      const parsed = JSON.parse(raw);
      if (parsed && (parsed.scope === 'personal' || parsed.scope === 'shared') && parsed.id) {
        return parsed;
      }
      return null;
    } catch (_e) {
      return null;
    }
  }

  _saveTeamLastFile(scope, id) {
    try {
      localStorage.setItem('clearnc-team-last-file', JSON.stringify({ scope, id }));
    } catch (_e) { /* storage disabled */ }
  }

  _readSavedActiveTeamId() {
    try {
      return localStorage.getItem('clearnc-cloud-active-team') || null;
    } catch (_e) {
      return null;
    }
  }

  _saveActiveTeamId(teamId) {
    try {
      if (teamId) localStorage.setItem('clearnc-cloud-active-team', String(teamId));
      else localStorage.removeItem('clearnc-cloud-active-team');
    } catch (_e) { /* storage disabled */ }
  }

  _readCollapsedTeamFolders() {
    try {
      const raw = localStorage.getItem('clearnc-team-collapsed-folders');
      if (!raw) return new Set();
      const arr = JSON.parse(raw);
      return Array.isArray(arr) ? new Set(arr.filter((x) => typeof x === 'string')) : new Set();
    } catch (_e) {
      return new Set();
    }
  }

  _saveCollapsedTeamFolders() {
    try {
      localStorage.setItem(
        'clearnc-team-collapsed-folders',
        JSON.stringify(Array.from(this._teamCollapsedFolders || []))
      );
    } catch (_e) { /* storage disabled */ }
  }

  _setTeamSectionCollapsed(scope, collapsed) {
    if (scope !== 'personal' && scope !== 'shared') return;
    this._teamCollapsed[scope] = Boolean(collapsed);
    const sec = this.shadowRoot?.querySelector(`[data-team-section="${scope}"]`);
    sec?.classList.toggle('is-collapsed-section', this._teamCollapsed[scope]);
    const btn = this.shadowRoot?.querySelector(`[data-action="ws-team-toggle"][data-team-toggle="${scope}"]`);
    btn?.setAttribute('aria-expanded', this._teamCollapsed[scope] ? 'false' : 'true');
  }

  _expandTeamDestination(scope, folderPath = '') {
    if (scope === 'personal' || scope === 'shared') {
      this._setTeamSectionCollapsed(scope, false);
    }
    const clean = normalizeFolderPath(folderPath);
    if (!clean) return;
    const parts = clean.split('/');
    let cur = '';
    let changed = false;
    for (const part of parts) {
      cur = cur ? `${cur}/${part}` : part;
      const key = `${scope}:${cur}`;
      if (this._teamCollapsedFolders.delete(key)) {
        changed = true;
      }
    }
    if (changed) this._saveCollapsedTeamFolders();
  }

  _flashMovedTeamFile(scope, id) {
    if (!scope || !id) return;
    clearTimeout(this._teamJustMovedTimer);
    this._teamJustMovedId = `${scope}:${id}`;
    this._renderTeamSidebar();
    requestAnimationFrame(() => {
      const row = this.wsTeamSectionsEl?.querySelector(
        `[data-team-file-scope="${CSS.escape(scope)}"][data-team-file-id="${CSS.escape(id)}"]`
      );
      row?.scrollIntoView?.({ block: 'nearest', behavior: 'smooth' });
    });
    this._teamJustMovedTimer = setTimeout(() => {
      this._teamJustMovedTimer = null;
      this._teamJustMovedId = null;
      this.wsTeamSectionsEl?.querySelectorAll('.is-just-moved').forEach((el) => {
        el.classList.remove('is-just-moved');
      });
    }, 1800);
  }

  async _withTeamBtnBusy(btn, busyLabel, fn) {
    if (!btn) return fn();
    if (btn.disabled) return;
    const prevHtml = btn.innerHTML;
    btn.disabled = true;
    btn.classList.add('is-busy');
    if (busyLabel) btn.textContent = busyLabel;
    try {
      return await fn();
    } finally {
      if (btn.isConnected) {
        btn.disabled = false;
        btn.classList.remove('is-busy');
        btn.innerHTML = prevHtml;
      }
    }
  }

  _notifyTeamEditingPresence(src) {
    if (!this._teamMode || !this.teamClient || !this._activeTeamFile || this._activeTeamFile.scope !== 'shared') {
      return;
    }
    const fileId = this._activeTeamFile.id;
    const viewState = this.editor?.getViewState?.() || null;
    const selStart = Number(viewState?.selectionStart) || 0;
    const line = Math.max(1, String(src || '').slice(0, selStart).split('\n').length);
    const now = Date.now();
    if (!this._teamEditingActive || now - this._teamEditingSentAt > 1200) {
      this._teamEditingActive = true;
      this._teamEditingSentAt = now;
      this.teamClient.sendPresenceEditing(fileId, { editing: true, line });
    }
    clearTimeout(this._teamEditingIdleTimer);
    this._teamEditingIdleTimer = setTimeout(() => {
      this._teamEditingIdleTimer = null;
      this._stopTeamEditingPresence();
    }, 3500);
  }

  _stopTeamEditingPresence({ emit = true } = {}) {
    clearTimeout(this._teamEditingIdleTimer);
    this._teamEditingIdleTimer = null;
    if (
      emit &&
      this._teamEditingActive &&
      this.teamClient &&
      this._activeTeamFile &&
      this._activeTeamFile.scope === 'shared'
    ) {
      this.teamClient.sendPresenceEditing(this._activeTeamFile.id, { editing: false });
    }
    this._teamEditingActive = false;
  }

  _renderVisualDiffHtml(oldText, newText, { oldLabel = 'Previous', newLabel = 'Current', contextLines = 3, showAll = false } = {}) {
    const diff = computeLineDiff(oldText ?? '', newText ?? '');
    if (diff.same) {
      return `<div class="diff-empty">No differences between <strong>${escapeHtml(oldLabel)}</strong> and <strong>${escapeHtml(newLabel)}</strong>.</div>`;
    }

    const total = diff.lines.length;
    const include = new Uint8Array(total);
    if (showAll) {
      include.fill(1);
    } else {
      for (let i = 0; i < total; i++) {
        if (diff.lines[i].type !== 'equal') {
          const from = Math.max(0, i - contextLines);
          const to = Math.min(total - 1, i + contextLines);
          for (let k = from; k <= to; k++) include[k] = 1;
        }
      }
    }

    const rows = [];
    let skipped = 0;
    for (let i = 0; i < total; i++) {
      if (!include[i]) {
        skipped++;
        continue;
      }
      if (skipped > 0) {
        rows.push(
          `<tr class="diff-hunk"><td colspan="4">··· ${skipped} unchanged ${skipped === 1 ? 'line' : 'lines'} hidden ···</td></tr>`
        );
        skipped = 0;
      }
      const item = diff.lines[i];
      const cls = item.type === 'add' ? 'diff-add' : item.type === 'remove' ? 'diff-del' : 'diff-ctx';
      const sign = item.type === 'add' ? '+' : item.type === 'remove' ? '−' : ' ';
      rows.push(
        `<tr class="${cls}">` +
          `<td class="diff-ln">${item.oldLine ?? ''}</td>` +
          `<td class="diff-ln">${item.newLine ?? ''}</td>` +
          `<td class="diff-sign">${sign}</td>` +
          `<td class="diff-code">${escapeHtml(item.text)}</td>` +
        `</tr>`
      );
    }
    if (skipped > 0) {
      rows.push(
        `<tr class="diff-hunk"><td colspan="4">··· ${skipped} unchanged ${skipped === 1 ? 'line' : 'lines'} hidden ···</td></tr>`
      );
    }

    return `
      <div class="diff-box">
        <div class="diff-bar">
          <span class="diff-bar-labels">
            <span class="diff-legend-old">&minus; ${escapeHtml(oldLabel)}</span>
            <span class="diff-legend-arrow">&rarr;</span>
            <span class="diff-legend-new">+ ${escapeHtml(newLabel)}</span>
          </span>
          <span class="diff-bar-stats">
            <span class="vh-diff-plus">+${diff.added}</span>
            <span class="vh-diff-minus">-${diff.removed}</span>
          </span>
        </div>
        <div class="diff-scroll">
          <table class="diff-table"><tbody>${rows.join('')}</tbody></table>
        </div>
      </div>
    `;
  }

  _openConflictDiffModal() {
    const c = this._teamConflict;
    if (!c || typeof c.remoteFile?.source !== 'string') return;
    const remoteVer = c.remoteFile?.version ? `v${c.remoteFile.version}` : 'Latest';
    const byWho = c.byName || c.remoteFile?.updatedBy?.name || 'Teammate';
    const scopeLabel = c.scope === 'shared' ? 'Shared' : 'Personal';

    this._openCloudModal({
      title: `Conflict Diff — ${c.name}`,
      badgeHtml: `<span class="team-auth-org-pill">${escapeHtml(byWho)} ${escapeHtml(remoteVer)} vs Your Edits</span>`,
      size: 'wide',
      bodyHtml: this._renderVisualDiffHtml(c.remoteFile.source, this.source, {
        oldLabel: `${byWho} (${remoteVer})`,
        newLabel: 'Your Local Edits',
        showAll: true,
      }),
      footHtml: `
        <button type="button" class="btn" data-action="cdiff-reload">Reload Latest</button>
        <button type="button" class="btn btn-primary" data-action="cdiff-personal">Save My Copy to Personal</button>
        <button type="button" class="btn btn-danger-outline" data-action="cdiff-overwrite">Overwrite ${escapeHtml(scopeLabel)}</button>
        <button type="button" class="btn" data-cloud-modal-close>Close</button>
      `,
      onMount: (el) => {
        el.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
        el.querySelector('[data-action="cdiff-reload"]')?.addEventListener('click', async () => {
          this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
          await this._resolveTeamConflictReload();
        });
        el.querySelector('[data-action="cdiff-personal"]')?.addEventListener('click', async () => {
          this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
          await this._resolveTeamConflictSaveCopyToPersonal();
        });
        el.querySelector('[data-action="cdiff-overwrite"]')?.addEventListener('click', async () => {
          this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
          await this._resolveTeamConflictOverwrite();
        });
      },
    });
  }

  _openSaveWithNoteModal() {
    if (!this._teamMode || !this._activeTeamFile) return;
    const file = this._activeTeamFile;
    this._openCloudModal({
      title: `Save Revision Note — ${file.name}`,
      badgeHtml: `<span class="team-auth-org-pill">v${(file.version || 1) + 1}</span>`,
      size: 'sm',
      bodyHtml: `
        <form class="team-auth-form" data-el="save-note-form">
          <p class="team-auth-desc" style="margin:0;">
            Add an optional note describing what changed in this revision. Notes appear in Version History for your team.
          </p>
          <div class="team-auth-field">
            <label for="cloud-save-note-input">Commit / Revision Note</label>
            <input id="cloud-save-note-input" type="text" class="team-auth-input" name="note" placeholder="e.g. Reduced finish pass step-down to 0.5mm" maxlength="200" autocomplete="off" />
          </div>
          <div style="display:flex;justify-content:flex-end;gap:8px;margin-top:4px;">
            <button type="button" class="btn" data-cloud-modal-close>Cancel</button>
            <button type="submit" class="btn btn-primary" data-el="save-note-submit">Save Revision</button>
          </div>
        </form>
      `,
      onMount: (el) => {
        el.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
        const form = el.querySelector('[data-el="save-note-form"]');
        const inp = form?.querySelector('input[name="note"]');
        const btn = form?.querySelector('[data-el="save-note-submit"]');
        requestAnimationFrame(() => inp?.focus());
        form?.addEventListener('submit', async (e) => {
          e.preventDefault();
          const note = String(inp?.value || '').trim();
          if (btn) {
            btn.disabled = true;
            btn.textContent = 'Saving…';
          }
          const ok = await this._saveActiveTeamFile({ explicit: true, note: note || undefined });
          if (ok) {
            this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
          } else if (btn) {
            btn.disabled = false;
            btn.textContent = 'Save Revision';
          }
        });
      },
    });
  }

  async _toggleActiveFileLock(btn = null, targetFileId = null) {
    if (!this.teamClient) return;
    if (this._isActiveTeamViewer()) {
      this._showToast('View-only access: cannot change edit lock', { kind: 'warn' });
      return;
    }
    const fileId = targetFileId || (this._activeTeamFile?.scope === 'shared' ? this._activeTeamFile.id : null);
    if (!fileId) return;
    const isActiveTarget = Boolean(this._activeTeamFile && this._activeTeamFile.scope === 'shared' && this._activeTeamFile.id === fileId);
    const cached = this.teamClient.getCachedFileMeta('shared', fileId);
    const targetName = cached?.name || (isActiveTarget ? this._activeTeamFile.name : 'program.cnc');
    const lockedBy = cached?.lockedBy ?? (isActiveTarget ? this._activeTeamFile.lockedBy : null) ?? null;
    const lockedByName = cached?.lockedByName ?? (isActiveTarget ? this._activeTeamFile.lockedByName : null) ?? null;
    const myId = this._teamUser?.id || '';
    const activeTeam = this.teamClient.getActiveTeam?.();
    const canForceUnlock = activeTeam?.role === 'owner' || activeTeam?.role === 'admin';

    if (lockedBy && lockedBy !== myId && !canForceUnlock) {
      this._showToast(`Locked for editing by ${lockedByName || 'a teammate'}`, { kind: 'warn' });
      return;
    }

    await this._withTeamBtnBusy(btn, '…', async () => {
      try {
        if (!lockedBy) {
          const res = await this.teamClient.lockFile(fileId);
          if (isActiveTarget && res.file) this._activeTeamFile = { ...this._activeTeamFile, ...res.file };
          this._renderTeamEditorTabs();
          this._renderTeamSidebar();
          this._showToast(`Locked "${targetName}" for exclusive editing`);
        } else {
          const isForce = lockedBy !== myId;
          const res = await this.teamClient.unlockFile(fileId, { force: isForce });
          if (isActiveTarget) {
            if (res.file) {
              this._activeTeamFile = { ...this._activeTeamFile, ...res.file };
            } else {
              this._activeTeamFile = {
                ...this._activeTeamFile,
                lockedBy: null,
                lockedByName: null,
                lockedAt: null,
              };
            }
          }
          this._renderTeamEditorTabs();
          this._renderTeamSidebar();
          this._showToast(
            isForce
              ? `Force-unlocked "${targetName}"`
              : `Unlocked "${targetName}"`
          );
        }
      } catch (err) {
        if (err instanceof TeamLockedError) {
          this.teamClient._applyLockToCachedFile(fileId, err);
          if (isActiveTarget) {
            this._activeTeamFile = {
              ...this._activeTeamFile,
              lockedBy: err.lockedBy,
              lockedByName: err.lockedByName,
              lockedAt: err.lockedAt,
            };
          }
          this._renderTeamEditorTabs();
          this._renderTeamSidebar();
          this._showToast(`Already locked by ${err.lockedByName || 'another teammate'}`, { kind: 'warn' });
        } else if (!(err instanceof TeamAuthError)) {
          this._showToast(`Lock action failed: ${err?.message || 'Error'}`, { kind: 'warn' });
        }
      }
    });
  }

  _openCreateFolderModal(scope = 'personal', parentPath = '') {
    if (!this.teamClient) return;
    if (scope === 'shared' && !this._requireActiveTeamForShared()) return;
    const scopeLabel = scope === 'shared' ? this._getSharedScopeLabel() : 'My Personal';
    const prefix = normalizeFolderPath(parentPath);

    this._openCloudModal({
      title: prefix ? `New Subfolder in ${prefix}` : `New Folder in ${scopeLabel}`,
      badgeHtml: `<span class="team-auth-org-pill">${escapeHtml(scopeLabel)}</span>`,
      size: 'sm',
      bodyHtml: `
        <form class="team-auth-form" data-el="create-folder-form">
          <div class="team-auth-field">
            <label for="cloud-new-folder-path">${prefix ? 'Subfolder Name (nested "/" paths supported)' : 'Folder Path (nested "/" paths supported)'}</label>
            <input id="cloud-new-folder-path" type="text" class="team-auth-input" name="path" placeholder="${prefix ? 'e.g. Rev2' : 'e.g. Production/Brackets'}" required maxlength="160" autocomplete="off" />
          </div>
          <div class="team-auth-error" data-el="create-folder-error" role="alert"></div>
          <div style="display:flex;justify-content:flex-end;gap:8px;margin-top:4px;">
            <button type="button" class="btn" data-cloud-modal-close>Cancel</button>
            <button type="submit" class="btn btn-primary" data-el="create-folder-submit">Create Folder</button>
          </div>
        </form>
      `,
      onMount: (el) => {
        el.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
        const form = el.querySelector('[data-el="create-folder-form"]');
        const inp = form?.querySelector('input[name="path"]');
        const errEl = form?.querySelector('[data-el="create-folder-error"]');
        const submitBtn = form?.querySelector('[data-el="create-folder-submit"]');
        requestAnimationFrame(() => inp?.focus());

        form?.addEventListener('submit', async (e) => {
          e.preventDefault();
          const raw = normalizeFolderPath(inp?.value || '');
          const fullPath = prefix && raw ? `${prefix}/${raw}` : raw;
          if (!fullPath) {
            if (errEl) {
              errEl.textContent = 'Please enter a valid folder name.';
              errEl.classList.add('visible');
            }
            return;
          }
          if (submitBtn) {
            submitBtn.disabled = true;
            submitBtn.textContent = 'Creating…';
          }
          try {
            await this.teamClient.createFolder({ scope, path: fullPath });
            this._expandTeamDestination(scope, fullPath);
            this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
            this._renderTeamSidebar();
            this._syncMobileChrome();
            this._showToast(`Created folder "${fullPath}" in ${scopeLabel}`);
          } catch (err) {
            if (errEl) {
              errEl.textContent = err?.message || 'Failed to create folder.';
              errEl.classList.add('visible');
            }
            if (submitBtn) {
              submitBtn.disabled = false;
              submitBtn.textContent = 'Create Folder';
            }
          }
        });
      },
    });
  }

  _openCreateFileInFolderModal(scope = 'personal', folderPath = '') {
    if (!this.teamClient) return;
    const cleanFolder = normalizeFolderPath(folderPath);
    const scopeLabel = scope === 'shared' ? this._getSharedScopeLabel() : 'My Personal';
    this._openCloudModal({
      title: `New Program in ${cleanFolder || scopeLabel}`,
      badgeHtml: `<span class="team-auth-org-pill">${escapeHtml(scopeLabel)}</span>`,
      size: 'sm',
      bodyHtml: `
        <div class="team-folder-flavor-grid">
          <button type="button" class="btn" data-new-in-folder-flavor="mill_3axis"><span class="ws-flavor-dot" data-flavor="mill_3axis"></span>3-Axis Mill (.cnc)</button>
          <button type="button" class="btn" data-new-in-folder-flavor="mill_5axis"><span class="ws-flavor-dot" data-flavor="mill_5axis"></span>5-Axis Mill (.cnc)</button>
          <button type="button" class="btn" data-new-in-folder-flavor="lathe"><span class="ws-flavor-dot" data-flavor="lathe"></span>CNC Lathe (.cnc)</button>
          <button type="button" class="btn" data-new-in-folder-flavor="mill_turn"><span class="ws-flavor-dot" data-flavor="mill_turn"></span>Mill-Turn (.cnc)</button>
        </div>
      `,
      onMount: (el) => {
        el.querySelectorAll('[data-new-in-folder-flavor]').forEach((btn) => {
          btn.addEventListener('click', async () => {
            const flavor = btn.dataset.newInFolderFlavor;
            this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
            await this._createNewTeamProgram(scope, flavor, cleanFolder);
          });
        });
      },
    });
  }

  async _renameMoveTeamFolder({ scope, oldPath, newPath, targetScope = scope, targetTeamId = undefined }) {
    if (!this.teamClient) return false;
    const cleanOld = normalizeFolderPath(oldPath);
    const cleanNew = normalizeFolderPath(newPath);
    if (!cleanOld || !cleanNew) return false;
    if (targetScope === 'shared' && !targetTeamId && !this._requireActiveTeamForShared()) return false;
    try {
      const res = await this.teamClient.renameFolder({
        scope,
        oldPath: cleanOld,
        newPath: cleanNew,
        targetScope,
        targetTeamId,
      });
      // Update active file pointer if it lived inside the moved folder
      if (this._activeTeamFile && this._activeTeamFile.scope === scope && this._activeTeamFile.folder) {
        const af = this._activeTeamFile.folder;
        if (af === cleanOld || af.startsWith(`${cleanOld}/`)) {
          const nextFolder = af === cleanOld ? cleanNew : `${cleanNew}${af.slice(cleanOld.length)}`;
          this._activeTeamFile = { ...this._activeTeamFile, scope: targetScope, folder: nextFolder };
        }
      }
      this._expandTeamDestination(targetScope, cleanNew);
      this._renderTeamSidebar();
      this._renderTeamEditorTabs();
      this._syncMobileChrome();
      const dstLabel = targetScope === 'shared' ? this._getSharedScopeLabel() : 'My Personal';
      this._showToast(
        `Moved folder "${cleanOld}" → ${dstLabel} / ${cleanNew}${res.movedFileCount ? ` (${res.movedFileCount} files)` : ''}`
      );
      return true;
    } catch (err) {
      if (!(err instanceof TeamAuthError)) {
        this._showToast(`Folder move failed: ${err?.message || 'Error'}`, { kind: 'warn' });
      }
      return false;
    }
  }

  _openRenameMoveFolderModal(scope, oldPath) {
    if (!this.teamClient) return;
    const cleanOld = normalizeFolderPath(oldPath);
    const teams = Array.isArray(this.teamClient.teams) ? this.teamClient.teams : [];
    const activeTeamId = this.teamClient.activeTeamId;

    const scopeOptions = [
      `<option value="personal:"${scope === 'personal' ? ' selected' : ''}>My Personal</option>`,
      ...(this._cloudMultiTenant
        ? teams.map(
            (t) =>
              `<option value="shared:${escapeHtml(t.id)}"${scope === 'shared' && t.id === activeTeamId ? ' selected' : ''}>Team: ${escapeHtml(t.name)}</option>`
          )
        : [`<option value="shared:"${scope === 'shared' ? ' selected' : ''}>Shared Team</option>`]),
    ].join('');

    this._openCloudModal({
      title: `Rename / Move Folder`,
      badgeHtml: `<span class="team-auth-org-pill">${escapeHtml(cleanOld)}</span>`,
      size: 'sm',
      bodyHtml: `
        <form class="team-auth-form" data-el="rename-folder-form">
          <div class="team-auth-field">
            <label for="cloud-rf-dest">Destination Workspace</label>
            <select id="cloud-rf-dest" class="team-auth-input" name="dest">${scopeOptions}</select>
          </div>
          <div class="team-auth-field">
            <label for="cloud-rf-path">New Folder Path</label>
            <input id="cloud-rf-path" type="text" class="team-auth-input" name="newPath" value="${escapeHtml(cleanOld)}" required maxlength="160" autocomplete="off" />
          </div>
          <div class="team-auth-error" data-el="rf-error" role="alert"></div>
          <div style="display:flex;justify-content:flex-end;gap:8px;margin-top:4px;">
            <button type="button" class="btn" data-cloud-modal-close>Cancel</button>
            <button type="submit" class="btn btn-primary" data-el="rf-submit">Save Changes</button>
          </div>
        </form>
      `,
      onMount: (el) => {
        el.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
        const form = el.querySelector('[data-el="rename-folder-form"]');
        const pathInp = form?.querySelector('input[name="newPath"]');
        const destSel = form?.querySelector('select[name="dest"]');
        const errEl = form?.querySelector('[data-el="rf-error"]');
        const submitBtn = form?.querySelector('[data-el="rf-submit"]');
        requestAnimationFrame(() => {
          pathInp?.focus();
          pathInp?.select();
        });
        form?.addEventListener('submit', async (e) => {
          e.preventDefault();
          const newPath = normalizeFolderPath(pathInp?.value || '');
          if (!newPath) {
            if (errEl) {
              errEl.textContent = 'Folder path cannot be empty.';
              errEl.classList.add('visible');
            }
            return;
          }
          const [dstScope, dstTeamId] = String(destSel?.value || `${scope}:`).split(':');
          if (submitBtn) {
            submitBtn.disabled = true;
            submitBtn.textContent = 'Updating…';
          }
          const ok = await this._renameMoveTeamFolder({
            scope,
            oldPath: cleanOld,
            newPath,
            targetScope: dstScope || scope,
            targetTeamId: dstTeamId || undefined,
          });
          if (ok) {
            this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
          } else if (submitBtn) {
            submitBtn.disabled = false;
            submitBtn.textContent = 'Save Changes';
          }
        });
      },
    });
  }

  _confirmDeleteFolder(scope, folderPath) {
    const clean = normalizeFolderPath(folderPath);
    if (!clean) return;
    const parts = clean.split('/');
    parts.pop();
    const parentLabel = parts.length > 0 ? `"${parts.join('/')}"` : 'workspace root';
    this._openConfirmModal({
      title: `Delete Folder "${clean}"?`,
      danger: true,
      bodyHtml: `
        <p style="margin:0;">Choose what to do with any programs inside <strong>${escapeHtml(clean)}</strong>:</p>
        <p style="margin:4px 0 0;font-size:11.5px;color:var(--text-secondary);">You can either move contained programs up to ${escapeHtml(parentLabel)}, or move them to Trash (restorable).</p>
      `,
      actions: [
        { label: 'Cancel', cls: 'btn', onClick: () => this._closeConfirmModal() },
        {
          label: 'Move Files Up & Delete Folder',
          cls: 'btn btn-primary',
          onClick: async () => {
            this._closeConfirmModal();
            try {
              await this.teamClient.deleteFolder({ scope, path: clean, mode: 'move_to_parent' });
              this._renderTeamSidebar();
              this._renderTeamEditorTabs();
              this._syncMobileChrome();
              this._showToast(`Deleted folder "${clean}" (files moved up)`);
            } catch (err) {
              if (!(err instanceof TeamAuthError)) {
                this._showToast(`Delete folder failed: ${err?.message || 'Error'}`, { kind: 'warn' });
              }
            }
          },
        },
        {
          label: 'Move Folder & Files to Trash',
          cls: 'btn btn-danger-outline',
          onClick: async () => {
            this._closeConfirmModal();
            try {
              await this.teamClient.deleteFolder({ scope, path: clean, mode: 'trash' });
              this._renderTeamSidebar();
              this._renderTeamEditorTabs();
              this._syncMobileChrome();
              this._showToast(`Moved folder "${clean}" and its files to Trash`);
            } catch (err) {
              if (!(err instanceof TeamAuthError)) {
                this._showToast(`Delete folder failed: ${err?.message || 'Error'}`, { kind: 'warn' });
              }
            }
          },
        },
      ],
    });
  }

  _openMoveCopyModal(scope, id, initialMode = 'move') {
    if (!this.teamClient || !id) return;
    const meta = this.teamClient.getCachedFileMeta(scope, id);
    if (!meta) return;
    const teams = Array.isArray(this.teamClient.teams) ? this.teamClient.teams : [];
    const activeTeamId = this.teamClient.activeTeamId;

    const getExistingFoldersForScope = (sc) => {
      const tree = buildFolderTree(
        this.teamClient.files[sc] || [],
        this.teamClient.folders?.[sc] || []
      );
      return tree.allFolderPaths;
    };

    const destOptions = [
      `<option value="personal:"${scope === 'personal' ? ' selected' : ''}>My Personal</option>`,
      ...(this._cloudMultiTenant
        ? teams.map(
            (t) =>
              `<option value="shared:${escapeHtml(t.id)}"${scope === 'shared' && t.id === activeTeamId ? ' selected' : ''}>Team: ${escapeHtml(t.name)}</option>`
          )
        : [`<option value="shared:"${scope === 'shared' ? ' selected' : ''}>Shared Team</option>`]),
    ].join('');

    this._openCloudModal({
      title: `Move / Copy — ${meta.name}`,
      size: 'sm',
      bodyHtml: `
        <form class="team-auth-form" data-el="mc-form">
          <div class="team-auth-tabs" role="tablist">
            <button type="button" class="team-auth-tab${initialMode !== 'copy' ? ' active' : ''}" data-mc-mode="move">Move</button>
            <button type="button" class="team-auth-tab${initialMode === 'copy' ? ' active' : ''}" data-mc-mode="copy">Copy</button>
          </div>
          <div class="team-auth-field">
            <label for="mc-dest-select">Destination Workspace</label>
            <select id="mc-dest-select" class="team-auth-input" name="dest">${destOptions}</select>
          </div>
          <div class="team-auth-field">
            <label for="mc-folder-select">Existing Folder</label>
            <select id="mc-folder-select" class="team-auth-input" name="folderPick"></select>
          </div>
          <div class="team-auth-field">
            <label for="mc-folder-custom">Or Enter / Create Folder Path (blank = root)</label>
            <input id="mc-folder-custom" type="text" class="team-auth-input" name="folderCustom" value="${escapeHtml(meta.folder || '')}" placeholder="e.g. Production/Brackets" autocomplete="off" />
          </div>
          <div class="team-auth-error" data-el="mc-error" role="alert"></div>
          <div style="display:flex;justify-content:flex-end;gap:8px;margin-top:4px;">
            <button type="button" class="btn" data-cloud-modal-close>Cancel</button>
            <button type="submit" class="btn btn-primary" data-el="mc-submit">${initialMode === 'copy' ? 'Copy Program' : 'Move Program'}</button>
          </div>
        </form>
      `,
      onMount: (el) => {
        el.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
        let mode = initialMode === 'copy' ? 'copy' : 'move';
        const form = el.querySelector('[data-el="mc-form"]');
        const destSel = form?.querySelector('[name="dest"]');
        const folderSel = form?.querySelector('[name="folderPick"]');
        const customInp = form?.querySelector('[name="folderCustom"]');
        const errEl = form?.querySelector('[data-el="mc-error"]');
        const submitBtn = form?.querySelector('[data-el="mc-submit"]');

        const populateFolders = () => {
          const [sc] = String(destSel?.value || 'personal:').split(':');
          const paths = getExistingFoldersForScope(sc === 'shared' ? 'shared' : 'personal');
          const curVal = normalizeFolderPath(customInp?.value || '');
          if (folderSel) {
            folderSel.innerHTML = [
              `<option value=""${curVal === '' ? ' selected' : ''}>(Root — no folder)</option>`,
              ...paths.map(
                (p) => `<option value="${escapeHtml(p)}"${curVal === p ? ' selected' : ''}>${escapeHtml(p)}</option>`
              ),
            ].join('');
          }
        };
        populateFolders();

        destSel?.addEventListener('change', populateFolders);
        folderSel?.addEventListener('change', () => {
          if (customInp) customInp.value = folderSel.value || '';
        });

        el.querySelectorAll('[data-mc-mode]').forEach((tab) => {
          tab.addEventListener('click', () => {
            mode = tab.dataset.mcMode === 'copy' ? 'copy' : 'move';
            el.querySelectorAll('[data-mc-mode]').forEach((t) =>
              t.classList.toggle('active', t === tab)
            );
            if (submitBtn) submitBtn.textContent = mode === 'copy' ? 'Copy Program' : 'Move Program';
          });
        });

        form?.addEventListener('submit', async (e) => {
          e.preventDefault();
          if (errEl) {
            errEl.textContent = '';
            errEl.classList.remove('visible');
          }
          const [dstScope, dstTeamId] = String(destSel?.value || 'personal:').split(':');
          const dstFolder = normalizeFolderPath(customInp?.value || '');
          if (submitBtn) {
            submitBtn.disabled = true;
            submitBtn.textContent = mode === 'copy' ? 'Copying…' : 'Moving…';
          }
          const res =
            mode === 'copy'
              ? await this._copyTeamFile(scope, id, dstScope || 'personal', dstFolder, {
                  targetTeamId: dstTeamId || undefined,
                })
              : await this._moveTeamFile(scope, id, dstScope || 'personal', dstFolder, {
                  targetTeamId: dstTeamId || undefined,
                });
          if (res) {
            this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
          } else if (submitBtn) {
            submitBtn.disabled = false;
            submitBtn.textContent = mode === 'copy' ? 'Copy Program' : 'Move Program';
          }
        });
      },
    });
  }

  async _openTrashModal() {
    if (!this.teamClient) return;
    let state = { loading: true, error: '', items: [] };

    const modalEl = this._openCloudModal({
      title: 'Trash — Recently Deleted Programs',
      badgeHtml: `<span class="team-auth-org-pill">Restorable</span>`,
      bodyHtml: '<div class="vh-empty">Loading deleted programs…</div>',
      footHtml: '<button type="button" class="btn" data-cloud-modal-close>Done</button>',
      onMount: (el) => {
        el.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
      },
    });

    const bodyEl = modalEl.querySelector('.cloud-modal-body');

    const renderBody = () => {
      if (!bodyEl) return;
      if (state.loading) {
        bodyEl.innerHTML = '<div class="vh-empty">Loading deleted programs…</div>';
        return;
      }
      if (state.error) {
        bodyEl.innerHTML = `<div class="team-auth-error visible">${escapeHtml(state.error)}</div>`;
        return;
      }
      if (state.items.length === 0) {
        bodyEl.innerHTML = '<div class="vh-empty">Trash is empty. Deleted programs appear here with their full version history intact.</div>';
        return;
      }

      bodyEl.innerHTML = `
        <div class="tm-list">
          ${state.items
            .map((item) => {
              const scopeLabel = item.scope === 'shared' ? this._getSharedScopeLabel() : 'My Personal';
              const pathTxt = item.folder ? `${item.folder}/${item.name}` : item.name;
              const delWhen = formatTeamRelativeTime(item.deletedAt || item.updatedAt);
              const delBy = item.deletedByName ? ` by ${item.deletedByName}` : '';
              return `
                <div class="tm-row">
                  <div class="tm-row-info" style="min-width:0;flex:1;">
                    <span class="tm-row-name">${escapeHtml(pathTxt)}</span>
                    <span class="tm-row-sub">${escapeHtml(scopeLabel)} &middot; Deleted${escapeHtml(delBy)}${delWhen ? ` ${escapeHtml(delWhen)}` : ''}</span>
                  </div>
                  <div class="tm-row-right">
                    <button type="button" class="ws-team-act-chip" data-trash-restore="${escapeHtml(item.id)}" data-trash-scope="${escapeHtml(item.scope)}">Restore</button>
                    <button type="button" class="ws-team-act-chip is-danger" data-trash-purge="${escapeHtml(item.id)}" data-trash-scope="${escapeHtml(item.scope)}" title="Permanently delete forever">Delete Forever</button>
                  </div>
                </div>
              `;
            })
            .join('')}
        </div>
      `;

      bodyEl.querySelectorAll('[data-trash-restore]').forEach((btn) => {
        btn.addEventListener('click', async () => {
          const id = btn.dataset.trashRestore;
          const sc = btn.dataset.trashScope;
          btn.disabled = true;
          btn.textContent = 'Restoring…';
          try {
            const restored = await this.teamClient.restoreTrashedFile(sc, id);
            state.items = state.items.filter((x) => !(x.id === id && x.scope === sc));
            this._expandTeamDestination(restored.scope, restored.folder || '');
            this._renderTeamSidebar();
            this._syncMobileChrome();
            renderBody();
            this._showToast(`Restored "${restored.name}"`);
          } catch (err) {
            this._showToast(`Restore failed: ${err?.message || 'Error'}`, { kind: 'warn' });
            btn.disabled = false;
            btn.textContent = 'Restore';
          }
        });
      });

      bodyEl.querySelectorAll('[data-trash-purge]').forEach((btn) => {
        btn.addEventListener('click', async () => {
          const id = btn.dataset.trashPurge;
          const sc = btn.dataset.trashScope;
          btn.disabled = true;
          btn.textContent = 'Deleting…';
          try {
            await this.teamClient.purgeTrashedFile(sc, id);
            state.items = state.items.filter((x) => !(x.id === id && x.scope === sc));
            renderBody();
            this._showToast('Permanently deleted program');
          } catch (err) {
            this._showToast(`Permanent delete failed: ${err?.message || 'Error'}`, { kind: 'warn' });
            btn.disabled = false;
            btn.textContent = 'Delete Forever';
          }
        });
      });
    };

    try {
      const res = await this.teamClient.listTrash();
      state.loading = false;
      state.items = res.all || [];
      renderBody();
    } catch (err) {
      state.loading = false;
      state.error = err?.status === 404 ? 'Trash is not enabled on this server.' : (err?.message || 'Could not load Trash.');
      renderBody();
    }
  }

  /* ===== CLOUD MODALS: CREATE TEAM, MEMBERS & INVITES, VERSION HISTORY ===== */

  _openCloudModal({ title, badgeHtml = '', size = 'md', bodyClass = '', bodyHtml = '', footHtml = '', onMount = null } = {}) {
    this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
    const backdrop = document.createElement('div');
    backdrop.className = 'cloud-modal-backdrop';
    backdrop.setAttribute('role', 'dialog');
    backdrop.setAttribute('aria-modal', 'true');
    const sizeCls = size === 'sm' ? ' cloud-modal-sm' : size === 'wide' ? ' cloud-modal-wide' : '';
    backdrop.innerHTML = `
      <div class="cloud-modal${sizeCls}">
        <div class="cloud-modal-head">
          <div class="cloud-modal-title-wrap">
            <h3 class="cloud-modal-title">${escapeHtml(title || '')}</h3>
            ${badgeHtml}
          </div>
          <button type="button" class="cloud-modal-close" data-cloud-modal-close aria-label="Close">&times;</button>
        </div>
        <div class="cloud-modal-body${bodyClass ? ` ${bodyClass}` : ''}">${bodyHtml}</div>
        ${footHtml ? `<div class="cloud-modal-foot">${footHtml}</div>` : ''}
      </div>
    `;
    const close = () => this._closeCloudModal();
    backdrop.querySelector('[data-cloud-modal-close]')?.addEventListener('click', close);
    backdrop.addEventListener('click', (e) => {
      if (e.target === backdrop) close();
    });
    const onEsc = (e) => {
      if (e.key === 'Escape') close();
    };
    backdrop._escHandler = onEsc;
    document.addEventListener('keydown', onEsc);
    this.rootEl.appendChild(backdrop);
    this._cloudModalEl = backdrop;
    onMount?.(backdrop);
    return backdrop;
  }

  _closeCloudModal() {
    if (!this._cloudModalEl) return;
    if (this._cloudModalEl._escHandler) {
      document.removeEventListener('keydown', this._cloudModalEl._escHandler);
    }
    this._cloudModalEl.remove();
    this._cloudModalEl = null;
  }

  async _copyTextToClipboard(text, successMsg = 'Copied to clipboard') {
    const val = String(text || '');
    if (!val) return false;
    try {
      if (navigator.clipboard?.writeText) {
        await navigator.clipboard.writeText(val);
        this._showToast(successMsg);
        return true;
      }
    } catch (_e) { /* fallback below */ }
    try {
      const ta = document.createElement('textarea');
      ta.value = val;
      ta.style.position = 'fixed';
      ta.style.opacity = '0';
      document.body.appendChild(ta);
      ta.select();
      document.execCommand('copy');
      ta.remove();
      this._showToast(successMsg);
      return true;
    } catch (_e) {
      this._showToast('Could not copy automatically — please copy the link manually', { kind: 'warn' });
      return false;
    }
  }

  _openCreateTeamModal() {
    if (!this.teamClient) return;
    this._openCloudModal({
      title: 'Create a New Team',
      size: 'sm',
      bodyHtml: `
        <form class="team-auth-form" data-el="create-team-form">
          <p class="team-auth-desc" style="margin:0;">
            Create a shared workspace for your machine shop, engineering team, or production cell.
          </p>
          <div class="team-auth-field">
            <label for="cloud-new-team-name">Team Name</label>
            <input id="cloud-new-team-name" type="text" class="team-auth-input" name="name" placeholder="e.g. Acme Precision CNC" required maxlength="64" autocomplete="off" />
          </div>
          <div class="team-auth-error" data-el="create-team-error" role="alert"></div>
          <div style="display:flex;justify-content:flex-end;gap:8px;margin-top:4px;">
            <button type="button" class="btn" data-cloud-modal-close>Cancel</button>
            <button type="submit" class="btn btn-primary" data-el="create-team-submit">Create Team</button>
          </div>
        </form>
      `,
      onMount: (modalEl) => {
        modalEl.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
        const form = modalEl.querySelector('[data-el="create-team-form"]');
        const input = form?.querySelector('input[name="name"]');
        const errEl = form?.querySelector('[data-el="create-team-error"]');
        const submitBtn = form?.querySelector('[data-el="create-team-submit"]');
        requestAnimationFrame(() => input?.focus());

        form?.addEventListener('submit', async (e) => {
          e.preventDefault();
          const name = String(input?.value || '').trim();
          if (errEl) {
            errEl.textContent = '';
            errEl.classList.remove('visible');
          }
          if (!name) {
            if (errEl) {
              errEl.textContent = 'Please enter a team name.';
              errEl.classList.add('visible');
            }
            return;
          }
          if (submitBtn) {
            submitBtn.disabled = true;
            submitBtn.textContent = 'Creating…';
          }
          try {
            const team = await this.teamClient.createTeam(name);
            this._saveActiveTeamId(team.id);
            await this.teamClient.listFiles(team.id);
            await this._syncCompanyToolsAndSetup({ recompile: true });
            this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
            this._renderTeamSidebar();
            this._renderTeamEditorTabs();
            this._showToast(`Created team "${team.name}"`);
          } catch (err) {
            if (errEl) {
              errEl.textContent = err?.message || 'Failed to create team.';
              errEl.classList.add('visible');
            }
            if (submitBtn) {
              submitBtn.disabled = false;
              submitBtn.textContent = 'Create Team';
            }
          }
        });
      },
    });
  }

  async _openTeamMembersModal() {
    if (!this.teamClient || !this.teamClient.activeTeamId) {
      this._openCreateTeamModal();
      return;
    }
    const teamId = this.teamClient.activeTeamId;
    const activeTeam = this.teamClient.getActiveTeam();
    const myId = this._teamUser?.id || '';
    let state = {
      loading: true,
      error: '',
      team: activeTeam,
      members: [],
      invites: [],
      lastCreatedInvite: null,
    };

    const modalEl = this._openCloudModal({
      title: `${activeTeam?.name || 'Team'} — Members & Invites`,
      badgeHtml: activeTeam?.role
        ? `<span class="tm-role-badge" data-role="${escapeHtml(activeTeam.role)}">${escapeHtml(activeTeam.role)}</span>`
        : '',
      bodyHtml: '<div class="vh-empty">Loading team members…</div>',
      footHtml: '<button type="button" class="btn" data-cloud-modal-close>Done</button>',
      onMount: (el) => {
        el.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
      },
    });

    const bodyEl = modalEl.querySelector('.cloud-modal-body');

    const resolveInviteUrl = (inv) => {
      if (!inv) return '';
      if (inv.url && /^https?:\/\//i.test(inv.url)) return inv.url;
      const origin = typeof window !== 'undefined' ? window.location.origin : '';
      const path = typeof window !== 'undefined' ? window.location.pathname : '/studio.html';
      if (inv.url && inv.url.startsWith('/')) return `${origin}${inv.url}`;
      return `${origin}${path}?invite=${encodeURIComponent(inv.token)}`;
    };

    const renderBody = () => {
      if (!bodyEl) return;
      if (state.loading) {
        bodyEl.innerHTML = '<div class="vh-empty">Loading team members…</div>';
        return;
      }
      if (state.error) {
        bodyEl.innerHTML = `<div class="team-auth-error visible">${escapeHtml(state.error)}</div>`;
        return;
      }

      const myMember = state.members.find((m) => m.id === myId);
      const myRole = myMember?.role || state.team?.role || 'member';
      const canManage = myRole === 'owner' || myRole === 'admin';
      const ownersCount = state.members.filter((m) => m.role === 'owner').length;

      const membersHtml =
        state.members.length === 0
          ? '<div class="vh-empty">No members found.</div>'
          : state.members
              .map((m) => {
                const isSelf = Boolean(myId && m.id === myId);
                const canLeave = isSelf && !(m.role === 'owner' && ownersCount <= 1);
                const canRemove = !isSelf && canManage && m.role !== 'owner';
                const canChangeRole =
                  !isSelf &&
                  ((myRole === 'owner' && !(m.role === 'owner' && ownersCount <= 1)) ||
                    (myRole === 'admin' && m.role !== 'owner'));
                let roleControlHtml = `<span class="tm-role-badge" data-role="${escapeHtml(m.role)}">${escapeHtml(m.role)}</span>`;
                if (canChangeRole) {
                  roleControlHtml = `
                    <select class="tm-role-select" data-tm-role-select="${escapeHtml(m.id)}" aria-label="Role for ${escapeHtml(m.name)}">
                      ${myRole === 'owner' ? `<option value="owner"${m.role === 'owner' ? ' selected' : ''}>Owner</option>` : ''}
                      <option value="admin"${m.role === 'admin' ? ' selected' : ''}>Admin</option>
                      <option value="member"${m.role === 'member' ? ' selected' : ''}>Member (Editor)</option>
                      <option value="viewer"${m.role === 'viewer' ? ' selected' : ''}>Viewer (Read-only)</option>
                    </select>
                  `;
                }
                let actHtml = '';
                if (canLeave) {
                  actHtml = `<button type="button" class="ws-team-act-chip is-danger" data-tm-remove="${escapeHtml(m.id)}" data-tm-self="true">Leave</button>`;
                } else if (canRemove) {
                  actHtml = `<button type="button" class="ws-team-act-chip is-danger" data-tm-remove="${escapeHtml(m.id)}">Remove</button>`;
                }
                return `
                  <div class="tm-row">
                    <div class="tm-row-left">
                      <span class="team-avatar">${escapeHtml(getUserInitials(m))}</span>
                      <div class="tm-row-info">
                        <span class="tm-row-name">${escapeHtml(m.name)}${isSelf ? ' (you)' : ''}</span>
                        <span class="tm-row-sub">${escapeHtml(m.email || '')}</span>
                      </div>
                    </div>
                    <div class="tm-row-right">
                      ${roleControlHtml}
                      ${actHtml}
                    </div>
                  </div>
                `;
              })
              .join('');

      const createdBoxHtml = state.lastCreatedInvite
        ? `
          <div class="tm-invite-result">
            <input type="text" class="tm-invite-url-input" readonly value="${escapeHtml(resolveInviteUrl(state.lastCreatedInvite))}" aria-label="Invite URL" />
            <button type="button" class="btn btn-primary" style="height:24px;font-size:11px;padding:0 9px;" data-tm-copy-url="${escapeHtml(resolveInviteUrl(state.lastCreatedInvite))}">Copy Invite Link</button>
          </div>
        `
        : '';

      const inviteSectionHtml = canManage
        ? `
          <div class="tm-invite-card">
            <div class="tm-section-title" style="margin:0;">Create One-Click Invite Link</div>
            <form class="tm-invite-form" data-el="tm-invite-form">
              <input type="email" class="team-auth-input" name="email" placeholder="Email (optional — blank for open link)" autocomplete="off" />
              <select name="role" aria-label="Invited role">
                <option value="member" selected>Member (Editor)</option>
                <option value="viewer">Viewer (Read-only)</option>
                <option value="admin">Admin</option>
                ${myRole === 'owner' ? '<option value="owner">Owner</option>' : ''}
              </select>
              <button type="submit" class="btn btn-primary" style="height:30px;font-size:11.5px;padding:0 11px;">Create Link</button>
            </form>
            <div class="team-auth-error" data-el="tm-invite-error" role="alert"></div>
            ${createdBoxHtml}
          </div>
        `
        : '';

      const activeInvitesHtml =
        state.invites.length === 0
          ? '<div class="vh-empty" style="padding:10px;">No active invite links.</div>'
          : state.invites
              .map((inv) => {
                const fullUrl = resolveInviteUrl(inv);
                const expTxt = inv.expiresAt
                  ? `Expires ${new Date(inv.expiresAt).toLocaleDateString()}`
                  : 'Active';
                return `
                  <div class="tm-row">
                    <div class="tm-row-info" style="min-width:0;flex:1;">
                      <span class="tm-row-name">${inv.email ? escapeHtml(inv.email) : 'Open team invite link'}</span>
                      <span class="tm-row-sub">${escapeHtml(expTxt)}</span>
                    </div>
                    <div class="tm-row-right">
                      <span class="tm-role-badge" data-role="${escapeHtml(inv.role)}">${escapeHtml(inv.role)}</span>
                      <button type="button" class="ws-team-act-chip" data-tm-copy-url="${escapeHtml(fullUrl)}" title="Copy invite link">Copy</button>
                      ${
                        canManage
                          ? `<button type="button" class="ws-team-act-chip is-danger" data-tm-revoke="${escapeHtml(inv.token)}" title="Revoke invite">Revoke</button>`
                          : ''
                      }
                    </div>
                  </div>
                `;
              })
              .join('');

      bodyEl.innerHTML = `
        <div>
          <div class="tm-section-title">Team Members (${state.members.length})</div>
          <div class="tm-list">${membersHtml}</div>
        </div>
        ${inviteSectionHtml}
        <div>
          <div class="tm-section-title">Active Invites (${state.invites.length})</div>
          <div class="tm-list">${activeInvitesHtml}</div>
        </div>
      `;

      // Bind invite creation
      const invForm = bodyEl.querySelector('[data-el="tm-invite-form"]');
      const invErr = bodyEl.querySelector('[data-el="tm-invite-error"]');
      invForm?.addEventListener('submit', async (e) => {
        e.preventDefault();
        if (invErr) {
          invErr.textContent = '';
          invErr.classList.remove('visible');
        }
        const fd = new FormData(invForm);
        const email = String(fd.get('email') || '').trim();
        const role = String(fd.get('role') || 'member').trim();
        const btn = invForm.querySelector('button[type="submit"]');
        if (btn) {
          btn.disabled = true;
          btn.textContent = 'Creating…';
        }
        try {
          const invite = await this.teamClient.createInvite(teamId, {
            email: email || undefined,
            role,
          });
          state.lastCreatedInvite = invite;
          state.invites = [invite, ...state.invites.filter((x) => x.token !== invite.token)];
          renderBody();
          await this._copyTextToClipboard(resolveInviteUrl(invite), 'Invite link created & copied!');
        } catch (err) {
          if (invErr) {
            invErr.textContent = err?.message || 'Failed to create invite.';
            invErr.classList.add('visible');
          }
          if (btn) {
            btn.disabled = false;
            btn.textContent = 'Create Link';
          }
        }
      });

      // Bind copy buttons
      bodyEl.querySelectorAll('[data-tm-copy-url]').forEach((btn) => {
        btn.addEventListener('click', () => {
          this._copyTextToClipboard(btn.dataset.tmCopyUrl, 'Invite link copied!');
        });
      });

      // Bind revoke invite
      bodyEl.querySelectorAll('[data-tm-revoke]').forEach((btn) => {
        btn.addEventListener('click', async () => {
          const token = btn.dataset.tmRevoke;
          if (!token) return;
          btn.disabled = true;
          try {
            await this.teamClient.revokeInvite(teamId, token);
            state.invites = state.invites.filter((x) => x.token !== token);
            if (state.lastCreatedInvite?.token === token) state.lastCreatedInvite = null;
            renderBody();
            this._showToast('Invite revoked');
          } catch (err) {
            this._showToast(`Revoke failed: ${err?.message || 'Error'}`, { kind: 'warn' });
            btn.disabled = false;
          }
        });
      });

      // Bind member role change
      bodyEl.querySelectorAll('[data-tm-role-select]').forEach((sel) => {
        sel.addEventListener('change', async () => {
          const memberId = sel.dataset.tmRoleSelect;
          const nextRole = sel.value;
          if (!memberId || !nextRole) return;
          sel.disabled = true;
          try {
            const res = await this.teamClient.updateMemberRole(teamId, memberId, nextRole);
            state.members = state.members.map((m) =>
              m.id === memberId ? { ...m, role: res.member?.role || nextRole } : m
            );
            renderBody();
            this._showToast(`Updated member role to ${nextRole}`);
          } catch (err) {
            this._showToast(`Role update failed: ${err?.message || 'Error'}`, { kind: 'warn' });
            renderBody();
          }
        });
      });

      // Bind remove / leave member
      bodyEl.querySelectorAll('[data-tm-remove]').forEach((btn) => {
        btn.addEventListener('click', async () => {
          const memberId = btn.dataset.tmRemove;
          const isSelf = btn.dataset.tmSelf === 'true';
          if (!memberId) return;
          btn.disabled = true;
          try {
            await this.teamClient.removeTeamMember(teamId, memberId);
            if (isSelf) {
              this._saveActiveTeamId(this.teamClient.activeTeamId);
              await this.teamClient.listFiles().catch(() => {});
              await this._syncCompanyToolsAndSetup({ recompile: true });
              this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
              this._renderTeamSidebar();
              this._renderTeamEditorTabs();
              this._showToast(`Left "${state.team?.name || 'team'}"`);
              return;
            }
            state.members = state.members.filter((m) => m.id !== memberId);
            renderBody();
            this._renderTeamSwitcher();
            this._showToast('Member removed');
          } catch (err) {
            this._showToast(`Action failed: ${err?.message || 'Error'}`, { kind: 'warn' });
            btn.disabled = false;
          }
        });
      });
    };

    try {
      const res = await this.teamClient.getTeamMembers(teamId);
      state.loading = false;
      state.team = res.team || activeTeam;
      state.members = res.members || [];
      state.invites = res.invites || [];
      renderBody();
    } catch (err) {
      state.loading = false;
      state.error = err?.message || 'Failed to load team members.';
      renderBody();
    }
  }

  async _openVersionHistoryModal(scope, id) {
    if (!this.teamClient || !id) return;
    const meta =
      this.teamClient.getCachedFileMeta(scope, id) ||
      (this._activeTeamFile && this._activeTeamFile.scope === scope && this._activeTeamFile.id === id
        ? this._activeTeamFile
        : null);
    const fileName = meta?.name || 'program.cnc';
    const scopeLabel = scope === 'shared' ? this._getSharedScopeLabel() : 'My Personal';

    let versions = [];
    let selectedVer = null;
    let previewMode = 'diff_current'; // 'source' | 'diff_current' | 'diff_prev'
    const sourceCache = new Map();
    let latestSource =
      this._activeTeamFile && this._activeTeamFile.scope === scope && this._activeTeamFile.id === id
        ? this._teamSavedSource
        : null;

    const modalEl = this._openCloudModal({
      title: `Version History — ${fileName}`,
      badgeHtml: `<span class="team-auth-org-pill">${escapeHtml(scopeLabel)}</span>`,
      size: 'wide',
      bodyClass: 'vh-body',
      bodyHtml: `
        <div class="vh-list-pane" data-el="vh-list"><div class="vh-empty">Loading versions…</div></div>
        <div class="vh-preview-pane" data-el="vh-preview"><div class="vh-empty">Select a version to preview.</div></div>
      `,
      footHtml: `
        <div style="flex:1;font-size:11px;color:var(--text-muted);" data-el="vh-foot-hint">Restoring creates a new incremented version so history is never lost.</div>
        <button type="button" class="btn" data-action="vh-copy" disabled>Copy Source</button>
        <button type="button" class="btn btn-primary" data-action="vh-restore" disabled>Restore This Version</button>
        <button type="button" class="btn" data-cloud-modal-close>Close</button>
      `,
      onMount: (el) => {
        el.querySelectorAll('[data-cloud-modal-close]').forEach((b) =>
          b.addEventListener('click', () => this._closeCloudModal())
        );
      },
    });

    const listEl = modalEl.querySelector('[data-el="vh-list"]');
    const previewEl = modalEl.querySelector('[data-el="vh-preview"]');
    const copyBtn = modalEl.querySelector('[data-action="vh-copy"]');
    const restoreBtn = modalEl.querySelector('[data-action="vh-restore"]');

    const computeLineDelta = (oldSrc, curSrc) => {
      if (typeof oldSrc !== 'string' || typeof curSrc !== 'string') return null;
      const a = oldSrc.split('\n');
      const b = curSrc.split('\n');
      if (oldSrc === curSrc) return { same: true, added: 0, removed: 0 };
      const setA = new Map();
      for (const l of a) setA.set(l, (setA.get(l) || 0) + 1);
      let common = 0;
      for (const l of b) {
        const c = setA.get(l) || 0;
        if (c > 0) {
          common++;
          setA.set(l, c - 1);
        }
      }
      return {
        same: false,
        added: Math.max(0, a.length - common),
        removed: Math.max(0, b.length - common),
      };
    };

    const renderList = () => {
      if (!listEl) return;
      if (versions.length === 0) {
        listEl.innerHTML = '<div class="vh-empty">No saved version snapshots yet.</div>';
        return;
      }
      const newestVer = versions[0]?.version;
      listEl.innerHTML = versions
        .map((v) => {
          const isCurrent = v.version === newestVer;
          const isSelected = v.version === selectedVer;
          const who = v.updatedBy?.name || 'Saved';
          const when = formatTeamRelativeTime(v.createdAt);
          const sizeStr = formatByteSize(v.sizeBytes);
          const metaParts = [who, when, sizeStr].filter(Boolean).join(' · ');
          return `
            <button type="button" class="vh-item${isSelected ? ' active' : ''}" data-vh-ver="${v.version}">
              <div class="vh-item-top">
                <span class="vh-ver-tag">v${v.version}</span>
                ${isCurrent ? '<span class="vh-current-pill">Current</span>' : ''}
              </div>
              <div class="vh-item-meta">${escapeHtml(metaParts)}</div>
              ${v.note ? `<div class="vh-item-note" title="${escapeHtml(v.note)}">${escapeHtml(v.note)}</div>` : ''}
            </button>
          `;
        })
        .join('');

      listEl.querySelectorAll('[data-vh-ver]').forEach((btn) => {
        btn.addEventListener('click', () => {
          selectVersion(Number(btn.dataset.vhVer));
        });
      });
    };

    const selectVersion = async (ver) => {
      selectedVer = ver;
      renderList();
      if (!previewEl) return;
      const newestVer = versions[0]?.version;
      const isCurrent = ver === newestVer;

      if (copyBtn) copyBtn.disabled = true;
      if (restoreBtn) {
        restoreBtn.disabled = true;
        restoreBtn.textContent = isCurrent ? 'Current Version' : `Restore v${ver}`;
      }

      let detail = sourceCache.get(ver) || null;
      if (!detail) {
        previewEl.innerHTML = `<div class="vh-empty">Loading v${ver}…</div>`;
        try {
          detail = await this.teamClient.getFileVersion(scope, id, ver);
          sourceCache.set(ver, detail);
          if (isCurrent && latestSource === null && typeof detail.source === 'string') {
            latestSource = detail.source;
          }
        } catch (err) {
          if (selectedVer === ver) {
            previewEl.innerHTML = `<div class="vh-empty">Failed to load v${ver}: ${escapeHtml(err?.message || 'Error')}</div>`;
          }
          return;
        }
      }
      if (selectedVer !== ver) return;

      const src = detail.source ?? '';
      const linesCount = src ? src.split('\n').length : 0;
      const who = detail.updatedBy?.name || 'Saved';
      const when = formatTeamRelativeTime(detail.createdAt);

      // Ensure latest source is loaded for diff vs current
      if (!isCurrent && latestSource === null && newestVer) {
        try {
          const latestDet = sourceCache.get(newestVer) || (await this.teamClient.getFileVersion(scope, id, newestVer));
          sourceCache.set(newestVer, latestDet);
          latestSource = latestDet.source ?? '';
        } catch (_e) { /* ignore */ }
      }
      if (selectedVer !== ver) return;

      // Determine previous version in history (list is sorted desc)
      const curIdx = versions.findIndex((x) => x.version === ver);
      const prevVerRec = curIdx >= 0 && curIdx + 1 < versions.length ? versions[curIdx + 1] : null;
      let prevSource = null;
      if (previewMode === 'diff_prev' && prevVerRec) {
        let prevDet = sourceCache.get(prevVerRec.version) || null;
        if (!prevDet) {
          try {
            prevDet = await this.teamClient.getFileVersion(scope, id, prevVerRec.version);
            sourceCache.set(prevVerRec.version, prevDet);
          } catch (_e) { /* ignore */ }
        }
        prevSource = prevDet?.source ?? null;
      }
      if (selectedVer !== ver) return;

      const effectiveMode =
        previewMode === 'diff_current' && isCurrent
          ? prevVerRec
            ? 'diff_prev'
            : 'source'
          : previewMode === 'diff_prev' && !prevVerRec
            ? 'source'
            : previewMode;

      // If we fell back to diff_prev on current version, fetch prev source
      if (effectiveMode === 'diff_prev' && prevVerRec && prevSource === null) {
        let prevDet = sourceCache.get(prevVerRec.version) || null;
        if (!prevDet) {
          try {
            prevDet = await this.teamClient.getFileVersion(scope, id, prevVerRec.version);
            sourceCache.set(prevVerRec.version, prevDet);
          } catch (_e) { /* ignore */ }
        }
        prevSource = prevDet?.source ?? null;
      }
      if (selectedVer !== ver) return;

      const delta = !isCurrent && latestSource !== null ? computeLineDiff(src, latestSource) : null;
      const deltaHtml = delta
        ? delta.same
          ? '<span>identical to current</span>'
          : `<span class="vh-diff-plus">+${delta.added}</span><span class="vh-diff-minus">-${delta.removed}</span>`
        : '';

      let bodyContentHtml = `<div class="vh-code-wrap"><pre class="vh-code-pre">${escapeHtml(src)}</pre></div>`;
      if (effectiveMode === 'diff_current' && !isCurrent && latestSource !== null) {
        bodyContentHtml = `<div class="vh-diff-wrap">${this._renderVisualDiffHtml(src, latestSource, {
          oldLabel: `v${detail.version}`,
          newLabel: `Current (v${newestVer})`,
          contextLines: 3,
        })}</div>`;
      } else if (effectiveMode === 'diff_prev' && prevVerRec && prevSource !== null) {
        bodyContentHtml = `<div class="vh-diff-wrap">${this._renderVisualDiffHtml(prevSource, src, {
          oldLabel: `v${prevVerRec.version}`,
          newLabel: `v${detail.version}`,
          contextLines: 3,
        })}</div>`;
      }

      previewEl.innerHTML = `
        <div class="vh-preview-head">
          <div>
            <strong>v${detail.version}</strong> &middot; ${escapeHtml(who)}${when ? ` &middot; ${escapeHtml(when)}` : ''}${detail.note ? ` &mdash; <em>${escapeHtml(detail.note)}</em>` : ''}
          </div>
          <div class="vh-preview-stats">
            <div class="vh-mode-tabs">
              ${!isCurrent ? `<button type="button" class="vh-mode-tab${effectiveMode === 'diff_current' ? ' active' : ''}" data-vh-mode="diff_current">Diff vs Current</button>` : ''}
              ${prevVerRec ? `<button type="button" class="vh-mode-tab${effectiveMode === 'diff_prev' ? ' active' : ''}" data-vh-mode="diff_prev">Diff vs v${prevVerRec.version}</button>` : ''}
              <button type="button" class="vh-mode-tab${effectiveMode === 'source' ? ' active' : ''}" data-vh-mode="source">Source</button>
            </div>
            <span>${linesCount} lines</span>
            ${deltaHtml}
          </div>
        </div>
        ${bodyContentHtml}
      `;

      previewEl.querySelectorAll('[data-vh-mode]').forEach((tab) => {
        tab.addEventListener('click', () => {
          previewMode = tab.dataset.vhMode;
          selectVersion(ver);
        });
      });

      if (copyBtn) copyBtn.disabled = false;
      if (restoreBtn) {
        restoreBtn.disabled = isCurrent;
        restoreBtn.textContent = isCurrent ? 'Current Version' : `Restore v${ver}`;
      }
    };

    copyBtn?.addEventListener('click', () => {
      const detail = sourceCache.get(selectedVer);
      if (detail && typeof detail.source === 'string') {
        this._copyTextToClipboard(detail.source, `Copied v${selectedVer} source`);
      }
    });

    restoreBtn?.addEventListener('click', async () => {
      if (!selectedVer) return;
      restoreBtn.disabled = true;
      restoreBtn.textContent = 'Restoring…';
      try {
        const restored = await this.teamClient.restoreFileVersion(scope, id, selectedVer);
        const isOpen =
          this._activeTeamFile &&
          this._activeTeamFile.scope === restored.scope &&
          this._activeTeamFile.id === restored.id;

        if (isOpen) {
          const nextSource =
            typeof restored.source === 'string'
              ? restored.source
              : sourceCache.get(selectedVer)?.source ?? '';
          this._activeTeamFile = { ...restored, source: nextSource };
          this._teamSavedSource = nextSource;
          this._teamDirty = false;
          this._teamConflict = null;
          this.setSource(nextSource, { compile: true });
          this._renderTeamConflictBanner();
        }
        this._closeAccountMenu({ restoreFocus: false });
    this._closeCloudModal();
        this._renderTeamSidebar();
        this._renderTeamEditorTabs();
        this._showToast(`Restored "${restored.name}" from v${selectedVer} (now v${restored.version})`);
      } catch (err) {
        this._showToast(`Restore failed: ${err?.message || 'Error'}`, { kind: 'warn' });
        restoreBtn.disabled = false;
        restoreBtn.textContent = `Restore v${selectedVer}`;
      }
    });

    try {
      versions = await this.teamClient.listFileVersions(scope, id);
      renderList();
      if (versions.length > 0) {
        await selectVersion(versions[0].version);
      } else if (previewEl) {
        previewEl.innerHTML = '<div class="vh-empty">No versions available for this file yet.</div>';
      }
    } catch (err) {
      const msg =
        err?.status === 404
          ? 'Version history is not enabled on this server.'
          : err?.message || 'Could not load version history.';
      if (listEl) listEl.innerHTML = `<div class="vh-empty">${escapeHtml(msg)}</div>`;
      if (previewEl) previewEl.innerHTML = `<div class="vh-empty">${escapeHtml(msg)}</div>`;
    }
  }

  /* ===== MOBILE STUDIO 2.0 SHELL, SLIDE-OUT DRAWER, NESTED TEAM LAYER & SHEET B ===== */

  get uiMode() {
    return this._uiMode;
  }

  setUiModeOverride(mode) {
    setStudioUiOverride(mode);
    this._syncUiModeFromViewport({ isInitial: false, userOverride: true });
  }

  _syncUiModeFromViewport({ isInitial = false, userOverride = false } = {}) {
    const info = detectCurrentStudioUiMode();
    const prevMode = this._uiMode;
    this._uiMode = info.mode;
    this._showReturnToMobilePill = info.showReturnToMobilePill;

    if (this._uiMode === 'mobile' && !this._userPickedResolution) {
      const mobileRes = resolveDefaultSimulationResolution('mobile', null);
      if (this._resolution !== mobileRes) {
        this._resolution = mobileRes;
        this.visualizer?.setResolution?.(mobileRes);
      }
    }

    this._applyUiMode({ modeChanged: prevMode !== this._uiMode, isInitial, userOverride });
  }

  _applyUiMode({ modeChanged = false, isInitial = false, userOverride = false } = {}) {
    if (!this.rootEl) return;
    const isMobile = this._uiMode === 'mobile';
    this.rootEl.dataset.ui = this._uiMode;

    if (this.mReturnPillEl) {
      this.mReturnPillEl.classList.toggle('visible', !isMobile && this._showReturnToMobilePill);
    }

    if (this.wsOpenFolderBtnEl) {
      this.wsOpenFolderBtnEl.style.display =
        ClearNCWorkspace.supportsLocalFolder() && !isMobile ? '' : 'none';
    }

    // Close machine picker & mobile overlays on UI mode transitions
    if (modeChanged && this.machinePickerEl?.classList.contains('is-open')) {
      this._setMachinePickerOpen(false);
    }
    if (modeChanged) {
      this._setMobileDrawerOpen(false);
      this._closeMobileJobSheet();
      this._closeMobileActionSheet();
      this._setMobileCodeMoreOpen(false);
    }

    if (this.visualizer) {
      this.visualizer.setMobileMode?.(isMobile);
    }

    this._applyFilesPanelWidth({ relayout: false });

    if (isMobile) {
      if (modeChanged || isInitial) {
        this._mobileCodeLocked = true;
        this._setMobileTab(this._mobileTab === 'more' ? '3d' : this._mobileTab, { force: true });
      }
    } else if (modeChanged) {
      // Returning to desktop: close any mobile subsheet, restore editor mode, and flush desktop layout
      this._mobileSubsheet = null;
      delete this.rootEl.dataset.mobileSubsheet;
      delete this.rootEl.dataset.mobileCodeMode;
      delete this.rootEl.dataset.mobileCodeWrap;
      if (this.editor) {
        if (this.editor.textareaEl) this.editor.textareaEl.setAttribute('wrap', 'off');
        this.editor.setMode(this._mode);
      }
      this._applyLayout({ save: false });
      this._renderWorkspaceSidebar();
      if (this._activeTab === 'visualize' && this.visualizer) {
        requestAnimationFrame(() => this.visualizer?.resize?.());
      }
    }

    if (userOverride) {
      this._showToast(isMobile ? 'Switched to Mobile Studio' : 'Switched to Desktop Layout');
    }

    this._syncExampleEditBar();
    this._syncMobileResolutionToggle();
    this._syncMobileJobSheet();
    this._syncMobileInstallRow();
    this._syncMobileChrome();
  }

  _setMobileTab(tab, { force = false } = {}) {
    const normalized = normalizeMobileTab(tab, '3d');
    if (normalized === 'more') {
      this._setMobileDrawerOpen(true);
      return;
    }
    const next = normalized;
    const prevTab = this._mobileTab;
    const hadSubsheet = Boolean(this._mobileSubsheet);

    // Pause 3D playback whenever leaving the 3D tab to save mobile battery & GPU
    if ((prevTab === '3d' && next !== '3d') || hadSubsheet) {
      if (this.visualizer?.playing && next !== '3d') {
        this.visualizer.pause();
      }
    }

    // Leaving Code view closes edit keyboard & more popover cleanly
    if (prevTab === 'code' && next !== 'code') {
      this._setMobileCodeMoreOpen(false);
      if (!this._mobileCodeLocked) {
        this._mobileCodeLocked = true;
        this.editor?.textareaEl?.blur?.();
        this._applyMobileCodeLock();
      }
    }

    this._mobileTab = next;
    this._mobileSubsheet = null;
    this._setMobileDrawerOpen(false);

    if (this.rootEl) {
      this.rootEl.dataset.mobileTab = next;
      delete this.rootEl.dataset.mobileSubsheet;
    }

    this.mModeSwitcherEl?.querySelectorAll('[data-m-mode]').forEach((btn) => {
      const active = btn.dataset.mMode === next;
      btn.classList.toggle('active', active);
      btn.setAttribute('aria-selected', active ? 'true' : 'false');
    });

    this.mSidebarDrawerEl?.querySelectorAll('[data-m-nav]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.mNav === next);
    });
    this.mSidebarDrawerEl?.querySelectorAll('[data-m-open-sheet]').forEach((btn) => {
      btn.classList.remove('active');
    });

    if (this._uiMode === 'mobile') {
      if (next === '3d') {
        this.visualizer?.setMobileMode?.(true);
        this._switchTab('visualize');
        requestAnimationFrame(() => this.visualizer?.resize?.());
      } else if (next === 'gcode') {
        this._switchTab('gcode');
      } else if (next === 'code') {
        this._applyMobileCodeLock();
        if (force || prevTab !== 'code') {
          requestAnimationFrame(() => this.editor?.render?.());
        }
      } else if (next === 'files') {
        this._renderWorkspaceSidebar();
      }
    }

    this._syncMobileChrome();
  }

  _openMobileSubsheet(sheet) {
    const valid = normalizeMobileSubsheet(sheet);
    if (!valid || this._uiMode !== 'mobile') return;
    if (this.visualizer?.playing) {
      this.visualizer.pause();
    }
    this._setMobileDrawerOpen(false);
    this._closeMobileJobSheet();
    this._setMobileCodeMoreOpen(false);
    if (!this._mobileSubsheet) {
      this._mobileSubsheetReturnTab = this._mobileTab === 'more' ? '3d' : (this._mobileTab || '3d');
    }
    this._mobileSubsheet = valid;
    if (this.rootEl) {
      this.rootEl.dataset.mobileSubsheet = valid;
    }
    if (this.mSubsheetTitleEl) {
      this.mSubsheetTitleEl.textContent = MOBILE_SUBSHEET_TITLES[valid] || 'Details';
    }
    if (this.mSubsheetCertBtnEl) {
      this.mSubsheetCertBtnEl.style.display = valid === 'diagnostics' ? 'inline-flex' : 'none';
    }
    this.mModeSwitcherEl?.querySelectorAll('[data-m-mode]').forEach((btn) => {
      btn.classList.remove('active');
      btn.setAttribute('aria-selected', 'false');
    });
    this.mSidebarDrawerEl?.querySelectorAll('[data-m-nav]').forEach((btn) => {
      btn.classList.remove('active');
    });
    this.mSidebarDrawerEl?.querySelectorAll('[data-m-open-sheet]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.mOpenSheet === valid);
    });
    this._switchTab(valid);
    this._syncMobileChrome();
  }

  _closeMobileSubsheet() {
    if (!this._mobileSubsheet) return;
    const rawReturn = this._mobileSubsheetReturnTab;
    const returnTab = rawReturn && rawReturn !== 'more' ? normalizeMobileTab(rawReturn, '3d') : '3d';
    this._mobileSubsheet = null;
    if (this.rootEl) {
      delete this.rootEl.dataset.mobileSubsheet;
    }
    this._setMobileTab(returnTab, { force: true });
  }

  _onMobileFileOpened(fileName) {
    const label = fileName || 'program.cnc';
    this._mobileGcodeTraceExplicit = false;
    this._mobileExampleBarDismissed = false;
    this._setMobileTab('3d');
    this._showToast(`Opened ${label}`, {
      actionLabel: 'Code',
      onAction: () => this._setMobileTab('code'),
    });
  }

  /* ===== MOBILE SLIDE-OUT SIDEBAR DRAWER & NESTED TEAM LAYER ===== */

  _setMobileDrawerOpen(open, { teamLayer = false } = {}) {
    const next = Boolean(open) && this._uiMode === 'mobile';
    this._mobileDrawerOpen = next;
    if (!next) {
      this._mobileDrawerTeamOpen = false;
    } else if (teamLayer) {
      this._mobileDrawerTeamOpen = true;
    }
    this.mSidebarBackdropEl?.classList.toggle('is-open', next);
    this.mSidebarDrawerEl?.classList.toggle('is-open', next);
    this.mDrawerTrackEl?.classList.toggle('is-team-open', this._mobileDrawerTeamOpen);
    if (next) {
      this._closeMobileJobSheet();
      this._setMobileCodeMoreOpen(false);
      try {
        window.dispatchEvent(new CustomEvent('clearnc-close-viz-sheets'));
      } catch (_e) { /* ignore */ }
      this._syncMobileInstallRow();
      this._syncMobileChrome();
    }
  }

  _setMobileDrawerTeamOpen(open) {
    this._mobileDrawerTeamOpen = Boolean(open);
    this.mDrawerTrackEl?.classList.toggle('is-team-open', this._mobileDrawerTeamOpen);
  }

  _syncMobileInstallRow() {
    if (!this.mInstallAppBtnEl) return;
    const pwa = window.clearncPwa;
    let show = false;
    try {
      if (pwa && typeof pwa.canShowInstall === 'function' && typeof pwa.isStandalone === 'function') {
        show = !pwa.isStandalone() && Boolean(pwa.canShowInstall());
      }
    } catch (_e) {
      show = false;
    }
    this.mInstallAppBtnEl.hidden = !show;
    this.mInstallAppBtnEl.style.display = show ? '' : 'none';
  }

  /* ===== SHEET B: JOB, MULTI-STAGE, M01 & RECOVERY ===== */

  _openMobileJobSheet() {
    if (this._uiMode !== 'mobile') return;
    this._setMobileDrawerOpen(false);
    this._closeMobileActionSheet();
    this._setMobileCodeMoreOpen(false);
    try {
      window.dispatchEvent(new CustomEvent('clearnc-close-viz-sheets'));
    } catch (_e) { /* ignore */ }
    this._mobileJobSheetOpen = true;
    this._syncMobileJobSheet();
    this.mJobBackdropEl?.classList.add('is-open');
    this.mJobSheetEl?.classList.add('is-open');
  }

  _closeMobileJobSheet() {
    if (!this._mobileJobSheetOpen) return;
    this._mobileJobSheetOpen = false;
    this.mJobBackdropEl?.classList.remove('is-open');
    this.mJobSheetEl?.classList.remove('is-open');
  }

  _getActiveRecoveryCount() {
    let count = 0;
    for (const nm of this._stageNames || []) {
      const ov = this._stageRecoveryOverrides?.get?.(nm);
      if (
        ov &&
        (ov.skip_facing ||
          ov.skip_all_ops ||
          Number.isFinite(ov.already_at_z_mm) ||
          Number.isFinite(ov.from_z_mm))
      ) {
        count++;
      }
    }
    return count;
  }

  _syncMobileJobSheet() {
    const m01 = Boolean(this._optionalStopOnToolChange);
    const hasStages = Array.isArray(this._stageNames) && this._stageNames.length >= 2;
    const stageFilter = hasStages ? (this._stageExportFilter || 'all') : 'all';
    const recCount = hasStages ? this._getActiveRecoveryCount() : 0;

    // 1. M01 switch state
    if (this.mJobM01SwitchEl) {
      this.mJobM01SwitchEl.classList.toggle('is-on', m01);
      this.mJobM01SwitchEl.setAttribute('aria-checked', m01 ? 'true' : 'false');
    }

    // 2. Multi-stage export filter select
    if (this.mJobStageSectionEl && this.mJobStageSelectEl) {
      this.mJobStageSectionEl.hidden = !hasStages;
      if (hasStages) {
        const options = [{ val: 'all', label: `All Stages (${this._stageNames.length})` }];
        for (const nm of this._stageNames) {
          options.push({ val: `only:${nm}`, label: `Only Stage ${nm}` });
        }
        for (let i = 1; i < this._stageNames.length; i++) {
          options.push({ val: `resume:${this._stageNames[i]}`, label: `Resume From ${this._stageNames[i]}+` });
        }
        const key = options.map((o) => o.val).join('|');
        if (this.mJobStageSelectEl.dataset.optsKey !== key) {
          this.mJobStageSelectEl.innerHTML = options
            .map((o) => `<option value="${escapeHtml(o.val)}">${escapeHtml(o.label)}</option>`)
            .join('');
          this.mJobStageSelectEl.dataset.optsKey = key;
        }
        this.mJobStageSelectEl.value = stageFilter;
      }
    }

    // 3. Per-stage Recovery Override cards
    if (this.mJobRecoverySectionEl && this.mJobRecoveryListEl) {
      this.mJobRecoverySectionEl.hidden = !hasStages;
      if (hasStages) {
        this.mJobRecoveryListEl.innerHTML = this._stageNames
          .map((nm) => {
            const ov = this._stageRecoveryOverrides.get(nm) || {};
            const esc = escapeHtml(nm);
            const atZVal = Number.isFinite(ov.already_at_z_mm) ? String(ov.already_at_z_mm) : '';
            const topZVal = Number.isFinite(ov.from_z_mm) ? String(ov.from_z_mm) : '';
            return `
              <div class="m-rec-card" data-m-stage-name="${esc}">
                <div class="m-rec-top">
                  <span class="m-rec-title">Stage ${esc}</span>
                  <div class="m-rec-chips">
                    <button type="button" class="m-rec-chip${ov.skip_facing ? ' active' : ''}" data-m-rec-toggle="skip_facing" aria-pressed="${ov.skip_facing ? 'true' : 'false'}">Skip Face</button>
                    <button type="button" class="m-rec-chip${ov.skip_all_ops ? ' active' : ''}" data-m-rec-toggle="skip_all_ops" aria-pressed="${ov.skip_all_ops ? 'true' : 'false'}">Skip All</button>
                  </div>
                </div>
                <div class="m-rec-inputs">
                  <label class="m-rec-field">
                    <span>At Z</span>
                    <input type="number" step="0.1" inputmode="decimal" placeholder="auto" data-m-rec-num="already_at_z_mm" value="${escapeHtml(atZVal)}" />
                  </label>
                  <label class="m-rec-field">
                    <span>Top Z</span>
                    <input type="number" step="0.1" inputmode="decimal" placeholder="auto" data-m-rec-num="from_z_mm" value="${escapeHtml(topZVal)}" />
                  </label>
                </div>
              </div>
            `;
          })
          .join('');
      }
    }

    // 4. Sync Job badges on G-Code strip & Sidebar Drawer
    const tags = [];
    if (m01) tags.push('Stop');
    if (stageFilter !== 'all') tags.push('Stg');
    if (recCount > 0) tags.push(`R${recCount}`);
    const badgeText = tags.join('·');

    if (this.mGcodeJobBadgeEl) {
      this.mGcodeJobBadgeEl.textContent = badgeText;
      this.mGcodeJobBadgeEl.classList.toggle('visible', tags.length > 0);
    }
    if (this.mGcodeJobBtnEl) {
      this.mGcodeJobBtnEl.classList.toggle('has-active', tags.length > 0);
    }
    if (this.mDrawerJobMetaEl) {
      this.mDrawerJobMetaEl.textContent =
        tags.length > 0 ? tags.join(' · ') : hasStages ? `All (${this._stageNames.length})` : 'Default';
    }

    // Notify 3D visualizer (mobile-3d-sheets-dev) so its Job thumb pill reflects active state
    try {
      const detail = {
        badge: badgeText,
        text: badgeText,
        badgeText,
        m01,
        stageFilter,
        recoveryCount: recCount,
        hasActiveOverrides: tags.length > 0,
      };
      window.dispatchEvent(new CustomEvent('clearnc-job-badge-update', { detail }));
      window.dispatchEvent(new CustomEvent('clearnc-job-state-change', { detail }));
    } catch (_e) { /* ignore */ }
  }

  /* ===== MOBILE FULL-SCREEN CODE MODE & KEYBOARD ACCESSORY ===== */

  _setMobileCodeMoreOpen(open) {
    this._mobileCodeMoreOpen = Boolean(open);
    this.mCodeMoreMenuEl?.classList.toggle('is-open', this._mobileCodeMoreOpen);
    const btn = this.mCodeFabPillEl?.querySelector('[data-m-action="code-more-toggle"]');
    if (btn) btn.setAttribute('aria-expanded', this._mobileCodeMoreOpen ? 'true' : 'false');
  }

  _setMobileCodeEditMode(editing) {
    if (this._mode === 'view') {
      this._showToast('Read-only viewer mode');
      return;
    }
    const wantEdit = Boolean(editing);
    this._mobileCodeLocked = !wantEdit;
    this._setMobileCodeMoreOpen(false);
    this._applyMobileCodeLock();
    if (wantEdit) {
      requestAnimationFrame(() => {
        const ta = this.editor?.textareaEl;
        if (ta) {
          ta.focus();
          this._syncMobileKeyboardAccessoryOffset();
        }
      });
    } else {
      this.editor?.textareaEl?.blur?.();
      this._syncMobileKeyboardAccessoryOffset();
      this.compileNow();
    }
  }

  _syncMobileKeyboardAccessoryOffset() {
    if (!this.mKbAccessoryEl) return;
    if (this._uiMode !== 'mobile' || this._mobileCodeLocked || this._mobileTab !== 'code') {
      this.mKbAccessoryEl.style.transform = '';
      return;
    }
    const vv = window.visualViewport;
    if (!vv) {
      this.mKbAccessoryEl.style.transform = '';
      return;
    }
    const keyboardHeight = Math.max(0, window.innerHeight - (vv.height + vv.offsetTop));
    this.mKbAccessoryEl.style.transform = keyboardHeight > 20 ? `translateY(${-Math.round(keyboardHeight)}px)` : '';
  }

  _applyMobileCodeLock() {
    if (!this.editor || !this.rootEl) return;
    if (this._uiMode !== 'mobile') {
      delete this.rootEl.dataset.mobileCodeMode;
      delete this.rootEl.dataset.mobileCodeWrap;
      return;
    }
    const locked = this._mode === 'view' || Boolean(this._mobileCodeLocked);
    this.rootEl.dataset.mobileCodeMode = locked ? 'locked' : 'edit';
    this.rootEl.dataset.mobileCodeWrap = this._mobileCodeWrap ? 'on' : 'off';
    if (this.editor.textareaEl) {
      this.editor.textareaEl.setAttribute('wrap', this._mobileCodeWrap ? 'soft' : 'off');
    }
    if (this.mCodeWrapStateEl) {
      this.mCodeWrapStateEl.textContent = this._mobileCodeWrap ? 'ON' : 'OFF';
    }
    this.editor.setMode(locked ? 'view' : 'edit');
    this._syncMobileKeyboardAccessoryOffset();
  }

  _insertMobileQuickSymbol(symbolText) {
    if (!this.editor || !symbolText) return;
    if (this._mode === 'view') {
      this._showToast('Switch to Edit mode to modify program');
      return;
    }
    if (this._mobileCodeLocked) {
      this._mobileCodeLocked = false;
      this._applyMobileCodeLock();
    }
    const ta = this.editor.textareaEl;
    if (typeof this.editor._insertRawText === 'function' && ta) {
      ta.focus();
      this.editor._insertRawText(symbolText);
      return;
    }
    const cur = this.editor.getValue();
    const start = ta ? ta.selectionStart : cur.length;
    const end = ta ? ta.selectionEnd : cur.length;
    const next = insertQuickSymbolAtSelection(cur, start, end, symbolText);
    this.editor.setValue(next.value, { silent: false, keepHistory: true });
    if (ta) {
      ta.focus();
      ta.setSelectionRange(next.selectionStart, next.selectionEnd);
    }
  }

  /* ===== MOBILE CONTEXT ACTION SHEET (FILES ... & + NEW) ===== */

  _openMobileActionSheet(title, items, context) {
    if (!this.mActionSheetEl || !this.mActionSheetListEl) return;
    this._mobileFileActionSheet = context || { kind: 'custom' };
    if (this.mActionSheetTitleEl) this.mActionSheetTitleEl.textContent = title || 'Actions';
    this.mActionSheetListEl.innerHTML = items
      .map(
        (it) => `
          <button type="button" class="m-action-sheet-item${it.danger ? ' is-danger' : ''}" data-m-sheet-act="${escapeHtml(it.id)}">
            ${it.flavor ? `<span class="ws-flavor-dot" data-flavor="${escapeHtml(it.flavor)}"></span>` : ''}
            <span>${escapeHtml(it.label)}</span>
          </button>
        `
      )
      .join('');
    this.mActionSheetBackdropEl?.classList.add('is-open');
    this.mActionSheetEl.classList.add('is-open');
  }

  _closeMobileActionSheet() {
    this._mobileFileActionSheet = null;
    this.mActionSheetBackdropEl?.classList.remove('is-open');
    this.mActionSheetEl?.classList.remove('is-open');
  }

  _openMobileNewProgramSheet() {
    this._openMobileActionSheet(
      'New ClearNC Program',
      [
        { id: 'new:mill_3axis', label: '3-Axis Mill (.cnc)', flavor: 'mill_3axis' },
        { id: 'new:mill_5axis', label: '5-Axis Mill (.cnc)', flavor: 'mill_5axis' },
        { id: 'new:lathe', label: 'CNC Lathe (.cnc)', flavor: 'lathe' },
        { id: 'new:mill_turn', label: 'Mill-Turn (.cnc)', flavor: 'mill_turn' },
      ],
      { kind: 'new-program' }
    );
  }

  _openMobileFileActions(btn) {
    const kind = btn.dataset.fileMenuKind || btn.dataset.mFileMore || 'local';
    const name = btn.dataset.fileName || 'Program';
    const fileId = btn.dataset.fileId || '';
    const scope = btn.dataset.scope || 'personal';
    const exampleId = btn.dataset.exampleId || '';

    const menuItems = this._buildContextMenuItemsForTarget({ kind, scope, fileId })
      .filter((entry) => entry.type === 'item')
      .map((entry) => ({
        id: `${kind}:${entry.id}`,
        label: entry.label,
        danger: Boolean(entry.danger),
      }));

    const sheetItems = [{ id: `${kind}:code`, label: 'Open in Part Code' }, ...menuItems];
    if (kind === 'local') {
      this._openMobileActionSheet(name, sheetItems, { kind: 'local', id: fileId, name });
    } else if (kind === 'team') {
      this._openMobileActionSheet(name, sheetItems, { kind: 'team', id: fileId, scope, name });
    } else if (kind === 'example') {
      this._openMobileActionSheet(name, sheetItems, { kind: 'example', exampleId, name });
    }
  }

  _syncMobileResolutionToggle() {
    const activeRes = ['standard', 'high', 'ultra'].includes(this._resolution)
      ? this._resolution
      : 'standard';
    this.shadowRoot.querySelectorAll('[data-m-res]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.mRes === activeRes);
    });
  }

  _bindMobileShellEvents() {
    const sr = this.shadowRoot;

    // 1. Slim Top Bar actions & [ 3D | Code | NC ] switcher
    this.mTopbarEl?.addEventListener('click', (e) => {
      const modeBtn = e.target.closest('[data-m-mode]');
      if (modeBtn) {
        this._setMobileTab(modeBtn.dataset.mMode);
        return;
      }
      const actEl = e.target.closest('[data-m-action]');
      if (!actEl) return;
      const act = actEl.dataset.mAction;
      if (act === 'open-drawer') {
        this._setMobileDrawerOpen(true);
      } else if (act === 'open-files') {
        this._setMobileTab('files');
      } else if (act === 'open-diagnostics') {
        this._openMobileSubsheet('diagnostics');
      }
    });

    // 2. Left-edge swipe-to-open & swipe-left-to-close gestures for Sidebar Drawer
    let edgeTouchStart = null;
    this.rootEl?.addEventListener(
      'touchstart',
      (e) => {
        if (this._uiMode !== 'mobile' || e.touches.length !== 1) return;
        const t = e.touches[0];
        if (!this._mobileDrawerOpen && t.clientX <= 22) {
          edgeTouchStart = { x: t.clientX, y: t.clientY, mode: 'open' };
        } else if (this._mobileDrawerOpen) {
          edgeTouchStart = { x: t.clientX, y: t.clientY, mode: 'close' };
        } else {
          edgeTouchStart = null;
        }
      },
      { passive: true }
    );
    this.rootEl?.addEventListener(
      'touchend',
      (e) => {
        if (!edgeTouchStart || e.changedTouches.length === 0) return;
        const t = e.changedTouches[0];
        const dx = t.clientX - edgeTouchStart.x;
        const dy = Math.abs(t.clientY - edgeTouchStart.y);
        if (dy < 64) {
          if (edgeTouchStart.mode === 'open' && dx > 52) {
            this._setMobileDrawerOpen(true);
          } else if (edgeTouchStart.mode === 'close' && dx < -52) {
            this._setMobileDrawerOpen(false);
          }
        }
        edgeTouchStart = null;
      },
      { passive: true }
    );

    // 3. Slide-Out Sidebar Drawer & Nested Workspace/Team Layer
    this.mSidebarBackdropEl?.addEventListener('click', () => {
      this._setMobileDrawerOpen(false);
    });
    this.mSidebarDrawerEl?.addEventListener('change', async (e) => {
      const sel = e.target.closest('[data-m-team-select]');
      if (sel && sel.value) {
        await this._switchActiveTeam(sel.value);
        this._syncMobileChrome();
      }
    });
    this.mSidebarDrawerEl?.addEventListener('click', async (e) => {
      const installBtn = e.target.closest('[data-m-install-app]');
      if (installBtn) {
        this._setMobileDrawerOpen(false);
        if (!installBtn.dataset.pwaClickWired) {
          await window.clearncPwa?.promptInstall?.();
        }
        this._syncMobileInstallRow();
        return;
      }
      const navBtn = e.target.closest('[data-m-nav]');
      if (navBtn) {
        this._setMobileTab(navBtn.dataset.mNav);
        return;
      }
      const sheetBtn = e.target.closest('[data-m-open-sheet]');
      if (sheetBtn) {
        this._openMobileSubsheet(sheetBtn.dataset.mOpenSheet);
        return;
      }
      const themeBtn = e.target.closest('[data-m-theme]');
      if (themeBtn) {
        const next = themeBtn.dataset.mTheme === 'light' ? 'light' : 'dark';
        this._saveTheme(next);
        this.theme = next;
        return;
      }
      const actBtn = e.target.closest('[data-m-action]');
      if (!actBtn) return;
      const act = actBtn.dataset.mAction;
      if (act === 'close-drawer') {
        this._setMobileDrawerOpen(false);
      } else if (act === 'open-drawer-team') {
        this._setMobileDrawerTeamOpen(true);
      } else if (act === 'close-drawer-team') {
        this._setMobileDrawerTeamOpen(false);
      } else if (act === 'compile') {
        this._setMobileDrawerOpen(false);
        if (this._teamMode && this._activeTeamFile && this._teamDirty && !this._teamConflict) {
          await this._saveActiveTeamFile({ explicit: true });
        }
        this.compileNow();
      } else if (act === 'download-cnc') {
        this._setMobileDrawerOpen(false);
        const activeFile = this._getActiveWorkspaceFile();
        const filename = activeFile
          ? activeFile.name
          : `${(this.programCtx.programName || this._activeExampleId || 'program').replace(/[^A-Za-z0-9_-]/g, '_')}.cnc`;
        downloadTextFile(filename, this.source);
      } else if (act === 'open-machine-picker') {
        e.stopPropagation();
        this._setMobileDrawerOpen(false);
        this._setMachinePickerOpen(true);
      } else if (act === 'open-tools-setup') {
        this._setMobileDrawerOpen(false);
        this._openToolsAndSetupModal('crib');
      } else if (act === 'open-job-sheet') {
        this._openMobileJobSheet();
      } else if (act === 'open-review') {
        this._setMobileDrawerOpen(false);
        this._openReviewModal();
      } else if (act === 'backup-json') {
        this._setMobileDrawerOpen(false);
        const json = this.workspace.exportWorkspaceJson();
        const stamp = new Date().toISOString().slice(0, 10);
        downloadTextFile(`clearnc-workspace-${stamp}.json`, json, 'application/json;charset=utf-8');
        this._showToast(`Exported workspace backup (${this.workspace.listFiles().length} programs)`);
      } else if (act === 'restore-json') {
        this._setMobileDrawerOpen(false);
        this.restoreJsonInputEl.value = '';
        this.restoreJsonInputEl.click();
      } else if (act === 'switch-to-desktop') {
        this._setMobileDrawerOpen(false);
        this.setUiModeOverride('desktop');
      } else if (act === 'm-cloud-auth') {
        this._setMobileDrawerOpen(false);
        this._showMultiTenantAuthModal({ tab: this._pendingInvite?.valid ? 'signup' : 'login' });
      } else if (act === 'm-cloud-create-team') {
        this._setMobileDrawerOpen(false);
        this._openCreateTeamModal();
      } else if (act === 'm-cloud-teams') {
        this._setMobileDrawerOpen(false);
        if (this.teamClient?.activeTeamId) {
          await this._openTeamMembersModal();
        } else {
          this._openCreateTeamModal();
        }
      } else if (act === 'm-cloud-history') {
        this._setMobileDrawerOpen(false);
        if (this._teamMode && this._activeTeamFile) {
          await this._openVersionHistoryModal(this._activeTeamFile.scope, this._activeTeamFile.id);
        } else {
          this._showToast('Open a cloud file to inspect Version History');
        }
      } else if (act === 'm-cloud-signout') {
        this._setMobileDrawerOpen(false);
        await this._handleTeamSignOut();
      }
    });

    // 4. Mobile Full-Screen Code: Floating Pill, More Menu, Keyboard Accessory & Double-Tap Edit
    this.exampleEditBarEl?.addEventListener('click', (e) => {
      if (e.target.closest('[data-m-action="dismiss-example-bar"]')) {
        e.stopPropagation();
        this._mobileExampleBarDismissed = true;
        this._syncExampleEditBar();
      }
    });

    // Double-tap on code in Scroll Lock mode enters Edit mode
    let lastCodeTapTs = 0;
    this.editorMountEl?.addEventListener('touchend', (e) => {
      if (this._uiMode !== 'mobile' || this._mobileTab !== 'code' || !this._mobileCodeLocked) return;
      if (e.target.closest('.editor-statusbar, .editor-ide-bar')) return;
      const now = Date.now();
      if (now - lastCodeTapTs < 320) {
        lastCodeTapTs = 0;
        this._setMobileCodeEditMode(true);
      } else {
        lastCodeTapTs = now;
      }
    });

    this.mCodeFabPillEl?.addEventListener('click', (e) => {
      const actBtn = e.target.closest('[data-m-action]');
      if (!actBtn) return;
      e.stopPropagation();
      const act = actBtn.dataset.mAction;
      if (act === 'code-enter-edit') {
        this._setMobileCodeEditMode(true);
      } else if (act === 'code-find') {
        this._setMobileCodeMoreOpen(false);
        this.editor?.openFind?.();
      } else if (act === 'code-more-toggle') {
        this._setMobileCodeMoreOpen(!this._mobileCodeMoreOpen);
      }
    });

    this.mCodeMoreMenuEl?.addEventListener('click', async (e) => {
      const actBtn = e.target.closest('[data-m-action]');
      if (!actBtn) return;
      e.stopPropagation();
      const act = actBtn.dataset.mAction;
      this._setMobileCodeMoreOpen(false);
      if (act === 'code-format') {
        if (this.editor?.formatDocument?.()) {
          this._showToast('Formatted ClearNC code');
          this.compileNow();
        } else {
          this._showToast('Code is already formatted');
        }
      } else if (act === 'code-wrap') {
        this._mobileCodeWrap = !this._mobileCodeWrap;
        this._applyMobileCodeLock();
        this._showToast(this._mobileCodeWrap ? 'Wrap Lines: ON' : 'Wrap Lines: OFF');
      } else if (act === 'code-goto') {
        this.editor?.openGoToLine?.();
      } else if (act === 'code-save-dup') {
        if (this._teamMode && this._activeTeamFile) {
          await this._saveActiveTeamFile({ explicit: true });
        } else if (this.workspace?.getActiveTabId?.()) {
          const dup = await this.workspace.duplicateFile(this.workspace.getActiveTabId());
          if (dup) {
            await this._activateWorkspaceFile(dup.id);
            this._showToast(`Saved duplicate ${dup.name}`);
          }
        } else if (this._activeExampleId) {
          if (this._teamMode) await this._forkCurrentExampleToTeam('personal');
          else await this._forkCurrentExample();
        }
      } else if (act === 'code-copy-all') {
        await this._copyTextToClipboard(this.source || '', 'Copied ClearNC code');
      } else if (act === 'code-history' && this._teamMode && this._activeTeamFile) {
        await this._openVersionHistoryModal(this._activeTeamFile.scope, this._activeTeamFile.id);
      } else if (act === 'download-cnc') {
        const activeFile = this._getActiveWorkspaceFile();
        const filename = activeFile
          ? activeFile.name
          : `${(this.programCtx.programName || this._activeExampleId || 'program').replace(/[^A-Za-z0-9_-]/g, '_')}.cnc`;
        downloadTextFile(filename, this.source);
      }
    });

    // Close code more menu when tapping elsewhere in pane-left
    this.paneLeftEl?.addEventListener('click', (e) => {
      if (
        this._mobileCodeMoreOpen &&
        !e.target.closest('[data-el="m-code-more-menu"]') &&
        !e.target.closest('[data-el="m-code-fab-pill"]')
      ) {
        this._setMobileCodeMoreOpen(false);
      }
    });

    // Keyboard Accessory Bar (preserve editor focus on button press!)
    this.mKbAccessoryEl?.addEventListener('mousedown', (e) => {
      if (e.target.closest('.m-kb-btn') && !e.target.closest('[data-m-action="code-exit-edit"]')) {
        e.preventDefault();
      }
    });
    this.mKbAccessoryEl?.addEventListener('click', (e) => {
      const symBtn = e.target.closest('[data-m-symbol]');
      if (symBtn) {
        this._insertMobileQuickSymbol(symBtn.dataset.mSymbol);
        return;
      }
      const actBtn = e.target.closest('[data-m-action]');
      if (!actBtn) return;
      const act = actBtn.dataset.mAction;
      if (act === 'code-exit-edit') {
        this._setMobileCodeEditMode(false);
      } else if (act === 'code-undo') {
        this.editor?.undo?.();
      } else if (act === 'code-redo') {
        this.editor?.redo?.();
      } else if (act === 'code-format') {
        if (this.editor?.formatDocument?.()) {
          this._showToast('Formatted ClearNC code');
        }
      } else if (act === 'code-insert-op') {
        if (this.editor?.textareaEl) {
          this.editor.textareaEl.focus();
          this.editor._openOperationAutocomplete?.(true);
        }
      }
    });

    // 5. Subsheet bar
    this.mSubsheetBarEl?.addEventListener('click', (e) => {
      const actBtn = e.target.closest('[data-m-action]');
      if (!actBtn) return;
      const act = actBtn.dataset.mAction;
      if (act === 'close-subsheet') {
        this._closeMobileSubsheet();
      } else if (act === 'open-cert-modal') {
        this._openCertificationModal();
      }
    });

    // 6. Compact Mobile G-Code strip & floating Cert pill
    this.mGcodeStripEl?.addEventListener('click', async (e) => {
      const actBtn = e.target.closest('[data-m-action]');
      if (!actBtn) return;
      const act = actBtn.dataset.mAction;
      if (act === 'open-machine-picker') {
        e.stopPropagation();
        this._setMachinePickerOpen(true);
      } else if (act === 'open-job-sheet') {
        this._openMobileJobSheet();
      } else if (act === 'copy-gcode') {
        const nc = this._getActiveGcodeString();
        if (!nc) {
          this._showToast('No compiled G-code available yet', { kind: 'warn' });
          return;
        }
        await this._copyTextToClipboard(nc, 'Copied G-code to clipboard');
      } else if (act === 'download-gcode') {
        this._handleDownloadGcode();
      }
    });
    this.mGcodeCertCardEl?.addEventListener('click', () => {
      this._openCertificationModal();
    });

    // 7. Sheet B (Job, Multi-Stage, M01 & Recovery) events
    this.mJobBackdropEl?.addEventListener('click', () => {
      this._closeMobileJobSheet();
    });
    this.mJobStageSelectEl?.addEventListener('change', () => {
      const val = this.mJobStageSelectEl.value || 'all';
      this._stageExportFilter = val;
      if (this.stageExportSelectEl) this.stageExportSelectEl.value = val;
      this._syncMobileJobSheet();
      this.compileNow();
    });
    this.mJobRecoveryListEl?.addEventListener('click', (e) => {
      const chip = e.target.closest('[data-m-rec-toggle]');
      if (!chip) return;
      const card = chip.closest('[data-m-stage-name]');
      const stageName = card?.dataset?.mStageName;
      const field = chip.dataset.mRecToggle;
      if (!stageName || !field) return;
      const cur = { ...(this._stageRecoveryOverrides.get(stageName) || {}) };
      cur[field] = !Boolean(cur[field]);
      this._stageRecoveryOverrides.set(stageName, cur);
      this._syncStageRecoveryUi();
      this.compileNow();
    });
    this.mJobRecoveryListEl?.addEventListener('change', (e) => {
      const inp = e.target.closest('[data-m-rec-num]');
      if (!inp) return;
      const card = inp.closest('[data-m-stage-name]');
      const stageName = card?.dataset?.mStageName;
      const field = inp.dataset.mRecNum;
      if (!stageName || !field) return;
      const cur = { ...(this._stageRecoveryOverrides.get(stageName) || {}) };
      const raw = inp.value.trim();
      cur[field] = raw === '' ? null : Number(raw);
      if (field === 'already_at_z_mm' && Number.isFinite(cur[field])) {
        cur.skip_facing = true;
      }
      this._stageRecoveryOverrides.set(stageName, cur);
      this._syncStageRecoveryUi();
      this.compileNow();
    });
    this.mJobSheetEl?.addEventListener('click', (e) => {
      const actBtn = e.target.closest('[data-m-action]');
      if (!actBtn) return;
      const act = actBtn.dataset.mAction;
      if (act === 'close-job-sheet') {
        this._closeMobileJobSheet();
      } else if (act === 'job-toggle-m01') {
        this.optionalStopOnToolChange = !this._optionalStopOnToolChange;
      } else if (act === 'job-reset-recovery') {
        this._stageRecoveryOverrides.clear();
        this._syncStageRecoveryUi();
        this.compileNow();
        this._showToast('Cleared all recovery overrides');
      }
    });

    // 8. Mobile Files Controls: Search, Machine Filter Chips, + New, Collapsible My Programs & File ... menu
    this.mFilesSearchEl?.addEventListener('input', () => {
      this._mobileFilesSearch = this.mFilesSearchEl.value || '';
      this._renderWorkspaceSidebar();
    });
    this.mFilesChipsEl?.addEventListener('click', (e) => {
      const chip = e.target.closest('[data-m-files-filter]');
      if (!chip) return;
      this._mobileFilesFilter = chip.dataset.mFilesFilter || 'all';
      this.mFilesChipsEl.querySelectorAll('[data-m-files-filter]').forEach((b) => {
        b.classList.toggle('active', b === chip);
      });
      this._renderWorkspaceSidebar();
    });
    this.wsSidebarEl?.addEventListener(
      'click',
      (e) => {
        if (this._uiMode !== 'mobile') return;
        const actBtn = e.target.closest('[data-m-action]');
        if (!actBtn) return;
        const act = actBtn.dataset.mAction;
        if (act === 'files-new') {
          e.preventDefault();
          e.stopPropagation();
          this._openMobileNewProgramSheet();
        } else if (act === 'toggle-my-progs') {
          e.preventDefault();
          e.stopPropagation();
          this._mobileMyProgsCollapsed = !this._mobileMyProgsCollapsed;
          this._renderWorkspaceSidebar();
        }
      },
      true
    );

    // 9. Mobile Context Action Sheet handlers
    this.mActionSheetBackdropEl?.addEventListener('click', () => {
      this._closeMobileActionSheet();
    });
    this.mActionSheetEl?.addEventListener('click', async (e) => {
      if (e.target.closest('[data-m-action="close-action-sheet"]')) {
        this._closeMobileActionSheet();
        return;
      }
      const itemBtn = e.target.closest('[data-m-sheet-act]');
      if (!itemBtn) return;
      const act = itemBtn.dataset.mSheetAct;
      const ctx = this._mobileFileActionSheet;
      this._closeMobileActionSheet();
      if (!act || !ctx) return;

      if (act.startsWith('new:')) {
        const flavor = act.slice(4);
        if (this._teamMode) {
          await this._createNewTeamProgram('personal', flavor, '');
        } else {
          await this._createNewProgram(flavor);
        }
        return;
      }
      if (ctx.kind === 'local' && ctx.id) {
        if (act === 'local:code') {
          await this._activateWorkspaceFile(ctx.id);
          this._setMobileTab('code');
        } else if (act.startsWith('local:')) {
          await this._runLocalFileAction(act.slice(6), ctx.id);
        }
      } else if (ctx.kind === 'team' && ctx.id) {
        if (act === 'team:code') {
          await this._activateTeamFile(ctx.scope, ctx.id);
          this._setMobileTab('code');
        } else if (act.startsWith('team:')) {
          await this._runTeamFileAction(act.slice(5), ctx.scope, ctx.id);
        }
      } else if (ctx.kind === 'example' && ctx.exampleId) {
        if (act === 'example:code') {
          this.loadExample(ctx.exampleId);
          this._setMobileTab('code');
        } else if (act.startsWith('example:')) {
          await this._runExampleAction(act.slice(8), ctx.exampleId);
        }
      }
    });

    // 10. Machine Picker mobile sheet backdrop & close button
    this.mMachineBackdropEl?.addEventListener('click', (e) => {
      if (e.target === this.mMachineBackdropEl || e.target.closest('[data-m-action="close-machine-picker"]')) {
        this._setMachinePickerOpen(false);
        return;
      }
      e.stopPropagation();
    });

    // 11. Floating Return to Mobile View pill (shown only in Desktop mode on narrow/touch screens)
    this.mReturnPillEl?.addEventListener('click', () => {
      this.setUiModeOverride('mobile');
    });

    // Keep mobile theme buttons synced initially
    sr.querySelectorAll('[data-m-theme]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.mTheme === this._theme);
    });
  }

  _syncMobileChrome() {
    if (!this.rootEl) return;

    const flavor =
      this.lastCompile?.flavor ||
      this.lastValidate?.flavor ||
      this.programCtx.flavor ||
      'mill_3axis';

    // 1. Active filename, flavor dot, dirty indicator
    const activeFile = this._getActiveWorkspaceFile();
    let fileName = activeFile?.name || '';
    if (!fileName && this._activeExampleId) {
      const ex = this.examples.find((x) => x.id === this._activeExampleId);
      fileName = ex?.filename || ex?.name || `${this._activeExampleId}.cnc`;
    }
    if (!fileName) {
      fileName = `${this.programCtx.programName || 'program'}.cnc`;
    }

    if (this.mFilenameEl) this.mFilenameEl.textContent = fileName;
    if (this.mFlavorDotEl) this.mFlavorDotEl.dataset.flavor = flavor;
    if (this.mDrawerFilenameEl) this.mDrawerFilenameEl.textContent = fileName;
    if (this.mDrawerFlavorDotEl) this.mDrawerFlavorDotEl.dataset.flavor = flavor;
    const isDirty = this._teamMode ? this._teamDirty : this._exampleDirty;
    if (this.mDirtyDotEl) {
      this.mDirtyDotEl.classList.toggle('visible', Boolean(isDirty));
    }

    // Active machine & short controller label
    const activeMachine = this._getActiveMachineProfile();
    const machineLabel = activeMachine?.name || activeMachine?.model || this._getEffectiveController() || 'Mitsubishi M80';
    const shortMachine =
      activeMachine?.shortName ||
      activeMachine?.model ||
      machineLabel.replace(/^(Mitsubishi|Fanuc|Haas|Siemens|Mazak|Okuma|Heidenhain)\s+/i, '').slice(0, 14) ||
      'M80';
    const ext = this._getActiveFileExtension();

    // Active part summary card inside Drawer (Machine + Material/Flavor)
    const matMatch = (this.source || '').match(/\bmaterial\s*:\s*"([^"]+)"/i);
    const matLabel = matMatch?.[1] || flavorPillLabel(flavor);
    if (this.mDrawerPartMetaEl) {
      this.mDrawerPartMetaEl.textContent = `${machineLabel} · ${matLabel} ▾`;
    }

    // Brand credit link inside Nested Workspace & Team layer
    const brandName = this._teamConfig?.brandName || '';
    const brandUrl = this._teamConfig?.brandUrl || '';
    if (this.mMoreBrandLinkEl) {
      if (brandName && brandUrl) {
        this.mMoreBrandLinkEl.textContent = `by ${brandName}`;
        this.mMoreBrandLinkEl.href = brandUrl;
        this.mMoreBrandLinkEl.style.display = 'inline-flex';
      } else {
        this.mMoreBrandLinkEl.style.display = 'none';
      }
    }

    // 2. Safety/Controller subline in slim Top Bar & Diagnostics counts
    const diags = Array.isArray(this._lastDiagnostics) ? this._lastDiagnostics : [];
    const crashCount = this.lastSimulation?.collision_count || 0;
    const gv = this.lastCompile?.gcode_verification || null;
    const gougeCount = gv?.part_gouges_total || (Array.isArray(this._lastGouges) ? this._lastGouges.length : 0);
    const certFailed = Boolean(this.lastCertification && this.lastCertification.status === 'failed');
    const certFailCount = certFailed ? (this.lastCertification?.failures?.length || 1) : 0;
    const errCount = diags.filter((d) => d.severity === 'error').length + crashCount + gougeCount + certFailCount + (gv && !gv.ok ? Math.max(1, gv.error_count || 1) : 0);
    const warnCount = diags.filter((d) => d.severity === 'warning').length;

    const certBadge = formatCertificationBadgeState(this.lastCertification, {
      certifying: this._certifying,
      gcodeVerification: gv,
      hasGcode: Boolean(this.lastCompile?.gcode),
      online: this.online,
    });

    if (this.mSafetyPillEl && this.mSafetyTextEl) {
      this.mSafetyPillEl.className = 'm-topbar-status';
      if (this._compileState === 'compiling' || this._compileState === 'pending') {
        this.mSafetyPillEl.classList.add('is-busy');
        this.mSafetyTextEl.textContent = `Sync… · ${shortMachine}`;
      } else if (errCount > 0) {
        this.mSafetyPillEl.classList.add('is-error');
        this.mSafetyTextEl.textContent = `${errCount} Error${errCount === 1 ? '' : 's'} · ${shortMachine}`;
      } else if (this._certifying) {
        this.mSafetyPillEl.classList.add('is-certifying');
        this.mSafetyTextEl.textContent = `Certifying… · ${shortMachine}`;
      } else if (warnCount > 0) {
        this.mSafetyPillEl.classList.add('is-warn');
        this.mSafetyTextEl.textContent = `${warnCount} Warn · ${shortMachine}`;
      } else if (certBadge.state === 'lean4' || certBadge.state === 'wasm_gate') {
        this.mSafetyPillEl.classList.add('is-ok');
        this.mSafetyTextEl.textContent = `✓ Certified · ${shortMachine}`;
      } else if (this.lastCompile?.gcode) {
        this.mSafetyPillEl.classList.add('is-ok');
        this.mSafetyTextEl.textContent = `✓ Safe · ${shortMachine}`;
      } else {
        this.mSafetyTextEl.textContent = `${this.online ? 'Ready' : 'Offline'} · ${shortMachine}`;
      }
    }

    // 3. Code more menu history button & code lock state
    if (this.mCodeHistoryBtnEl) {
      this.mCodeHistoryBtnEl.style.display =
        this._teamMode && this._activeTeamFile ? 'flex' : 'none';
    }
    this._applyMobileCodeLock();

    // 4. Compact G-Code strip & floating Cert pill
    if (this.mGcodeMachineNameEl) this.mGcodeMachineNameEl.textContent = shortMachine;
    if (this.mGcodeDownloadBtnEl) {
      this.mGcodeDownloadBtnEl.textContent = `⬇ ${ext}`;
      this.mGcodeDownloadBtnEl.disabled = !this._getActiveGcodeString();
    }

    if (this.mGcodeCertCardEl) {
      this.mGcodeCertCardEl.dataset.certState = certBadge.state;
      if (this.mGcodeCertIconEl) {
        if (certBadge.state === 'lean4' || certBadge.state === 'wasm_gate') {
          this.mGcodeCertIconEl.innerHTML = '&#10003;';
        } else if (certBadge.state === 'failed') {
          this.mGcodeCertIconEl.innerHTML = '&#9888;';
        } else {
          this.mGcodeCertIconEl.innerHTML = '&#128737;';
        }
      }
      if (this.mGcodeCertTitleEl) {
        if (certBadge.state === 'lean4') this.mGcodeCertTitleEl.textContent = 'Certified';
        else if (certBadge.state === 'wasm_gate') this.mGcodeCertTitleEl.textContent = 'Verified';
        else if (certBadge.state === 'failed') this.mGcodeCertTitleEl.textContent = 'Gate Failed';
        else if (certBadge.state === 'certifying') this.mGcodeCertTitleEl.textContent = 'Certifying…';
        else this.mGcodeCertTitleEl.textContent = 'Safety Gate';
      }
    }

    // 5. Sidebar live badges & Sheet B probe visibility
    if (this.mMoreProbeRowEl) {
      this.mMoreProbeRowEl.style.display =
        flavor === 'lathe' || flavor === 'mill_5axis' || flavor === 'mill_turn' ? 'none' : '';
    }
    if (this.mDrawer3dMetaEl) {
      this.mDrawer3dMetaEl.textContent =
        crashCount > 0 ? `${crashCount} Crash` : gougeCount > 0 ? `${gougeCount} Gouge` : 'OK';
    }
    if (this.mDrawerCodeMetaEl) {
      const codeErrs = diags.filter((d) => d.severity === 'error').length;
      const lineCount = (this.source || '').split('\n').length;
      this.mDrawerCodeMetaEl.textContent = codeErrs > 0 ? `${codeErrs} Err` : `${lineCount}L`;
    }
    if (this.mDrawerGcodeMetaEl) {
      const gcBadge = this.shadowRoot.querySelector('[data-badge="gcode"]')?.textContent || '—';
      this.mDrawerGcodeMetaEl.textContent = gcBadge;
    }
    if (this.mDrawerFilesMetaEl) {
      const userCount = this._teamMode && this.teamClient
        ? (this.teamClient.files.personal?.length || 0) + (this.teamClient.files.shared?.length || 0)
        : (this.workspace?.isInitialized ? this.workspace.listFiles().length : 0);
      this.mDrawerFilesMetaEl.textContent = String(userCount + this.examples.length);
    }
    if (this.mMoreTimelineMetaEl) {
      const stepCount = this.shadowRoot.querySelector('[data-badge="timeline"]')?.textContent || '0';
      const cyc = this.lastCompile?.estimated_cycle_seconds;
      this.mMoreTimelineMetaEl.textContent =
        cyc != null ? `${stepCount} · ${formatCycleTime(cyc)}` : `${stepCount} steps`;
    }
    if (this.mMoreHealthMetaEl) {
      const healthBadge = this.shadowRoot.querySelector('[data-badge="health"]')?.textContent || '—';
      this.mMoreHealthMetaEl.textContent = healthBadge || '—';
    }
    if (this.mMoreDiagMetaEl) {
      this.mMoreDiagMetaEl.textContent =
        errCount > 0
          ? `${errCount} Err`
          : warnCount > 0
            ? `${warnCount} Warn`
            : certBadge.state === 'lean4' || certBadge.state === 'wasm_gate'
              ? '✓ Cert'
              : 'OK';
    }

    // Theme & resolution toggles
    this.shadowRoot.querySelectorAll('[data-m-theme]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.mTheme === this._theme);
    });
    this._syncMobileResolutionToggle();
    this._syncMobileInstallRow();

    // 6. Pinned Footer Entry + Nested Workspace & Team Layer
    if (this._teamMode && this._teamUser) {
      const u = this._teamUser;
      const activeTeam = this.teamClient?.getActiveTeam?.();
      const teams = this.teamClient?.teams || [];
      const wsState = this.teamClient?.wsState || 'disconnected';
      const syncText = wsState === 'connected' ? '● Live Sync' : 'Cloud Sync';
      if (this.mDrawerTeamAvatarEl) this.mDrawerTeamAvatarEl.textContent = getUserInitials(u);
      if (this.mDrawerTeamSubEl) {
        this.mDrawerTeamSubEl.textContent = `${activeTeam?.name || u.name || 'Cloud'} · ${syncText}`;
      }
      if (this.mMoreCloudSlotEl) {
        const teamLabel = activeTeam?.name
          ? `${activeTeam.name} (${activeTeam.memberCount ?? 1} member${(activeTeam.memberCount ?? 1) === 1 ? '' : 's'})`
          : (this._teamConfig?.orgName || 'Personal Cloud');
        const teamSwitcherHtml =
          this._cloudMultiTenant
            ? `
              <div class="m-drawer-team-switch">
                <label class="m-drawer-control-label" for="m-team-sel">Active Team / Organization</label>
                ${
                  teams.length > 0
                    ? `<select id="m-team-sel" class="m-job-select" data-m-team-select>
                        ${teams
                          .map(
                            (t) =>
                              `<option value="${escapeHtml(t.id)}"${t.id === this.teamClient?.activeTeamId ? ' selected' : ''}>${escapeHtml(t.name)} (${t.memberCount ?? 1})</option>`
                          )
                          .join('')}
                      </select>`
                    : `<div class="m-cloud-local-note">No team joined yet</div>`
                }
                <div class="m-drawer-backup-row">
                  <button type="button" class="m-drawer-mini-btn" data-m-action="m-cloud-create-team">+ Create Team</button>
                  <button type="button" class="m-drawer-mini-btn" data-m-action="m-cloud-teams">Members &amp; Invites</button>
                </div>
              </div>
            `
            : '';
        this.mMoreCloudSlotEl.innerHTML = `
          <div class="m-cloud-user-card">
            <span class="m-cloud-avatar">${escapeHtml(getUserInitials(u))}</span>
            <div class="m-cloud-user-info">
              <div class="m-cloud-user-name">${escapeHtml(u.name || u.email)}</div>
              <div class="m-cloud-user-sub">${escapeHtml(u.email || '')} &middot; ${escapeHtml(teamLabel)}</div>
            </div>
            <span class="team-sync-dot" data-state="${escapeHtml(wsState)}" title="Cloud sync status"></span>
          </div>
          ${teamSwitcherHtml}
          <button type="button" class="m-drawer-item" data-m-action="m-cloud-history" ${this._activeTeamFile ? '' : 'disabled'}>
            <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#128337;</span><span>Version History</span></span>
            <span class="m-drawer-meta">${this._activeTeamFile ? escapeHtml(`v${this._activeTeamFile.version || 1}`) : 'Cloud file'}</span>
          </button>
          <button type="button" class="m-drawer-item is-danger-item" data-m-action="m-cloud-signout">
            <span class="m-drawer-item-left"><span class="m-drawer-ic" aria-hidden="true">&#8618;</span><span>Sign Out</span></span>
          </button>
        `;
      }
    } else if (this._cloudMultiTenant) {
      if (this.mDrawerTeamAvatarEl) this.mDrawerTeamAvatarEl.textContent = '☁';
      if (this.mDrawerTeamSubEl) {
        this.mDrawerTeamSubEl.textContent = this._pendingInvite?.valid
          ? `Invite ready: ${this._pendingInvite.teamName}`
          : 'Sign In · Teams · Settings';
      }
      if (this.mMoreCloudSlotEl) {
        const inviteNote = this._pendingInvite?.valid
          ? `Invite ready: Join ${this._pendingInvite.teamName}`
          : 'Save programs to Cloud & collaborate with teams';
        this.mMoreCloudSlotEl.innerHTML = `
          <button type="button" class="m-drawer-signin-card" data-m-action="m-cloud-auth">
            <strong>&#9729; Sign In / Create Account</strong>
            <span>${escapeHtml(inviteNote)}</span>
          </button>
        `;
      }
    } else {
      if (this.mDrawerTeamAvatarEl) this.mDrawerTeamAvatarEl.textContent = 'LC';
      if (this.mDrawerTeamSubEl) this.mDrawerTeamSubEl.textContent = 'Local-Only · Settings';
      if (this.mMoreCloudSlotEl) {
        this.mMoreCloudSlotEl.innerHTML = `
          <div class="m-cloud-local-note">&#128274; Local-Only Storage &middot; Saved in browser</div>
        `;
      }
    }
  }

  /* ===== UTILITIES ===== */

  _downloadText(filename, content) {
    downloadTextFile(filename, content);
  }

  _readSavedSidebar() {
    try {
      const v = localStorage.getItem('clearnc-studio-sidebar');
      if (v === '1') return true;
      if (v === '0') return false;
      return null;
    } catch (_e) {
      return null;
    }
  }

  _saveSidebar(open) {
    try {
      localStorage.setItem('clearnc-studio-sidebar', open ? '1' : '0');
    } catch (_e) { /* storage disabled */ }
  }

  _readSavedLayout() {
    try {
      const v = localStorage.getItem('clearnc-studio-layout');
      return ['code', 'both', 'visual'].includes(v) ? v : null;
    } catch (_e) {
      return null;
    }
  }

  _saveLayout(layout) {
    try {
      localStorage.setItem('clearnc-studio-layout', layout);
    } catch (_e) { /* storage disabled */ }
  }

  _readSavedTheme() {
    try {
      return localStorage.getItem('clearnc-studio-theme') || localStorage.getItem('clearnc-landing-theme');
    } catch (_e) {
      return null;
    }
  }

  _saveTheme(theme) {
    try {
      localStorage.setItem('clearnc-studio-theme', theme);
    } catch (_e) { /* storage disabled */ }
  }

  /* ===== CUSTOM MACHINE PROFILES (localStorage: clearnc.customMachines.v1) ===== */

  _readSavedCustomMachines() {
    try {
      const raw = localStorage.getItem('clearnc.customMachines.v1');
      if (!raw) return [];
      const parsed = JSON.parse(raw);
      return Array.isArray(parsed) ? parsed.filter((m) => m && typeof m === 'object' && m.id) : [];
    } catch (_e) {
      return [];
    }
  }

  _writeSavedCustomMachines(list) {
    try {
      if (!Array.isArray(list) || list.length === 0) {
        localStorage.removeItem('clearnc.customMachines.v1');
      } else {
        localStorage.setItem('clearnc.customMachines.v1', JSON.stringify(list));
      }
    } catch (_e) { /* storage disabled */ }
    this._syncCustomMachineClearBtn();
  }

  _syncCustomMachineClearBtn() {
    if (!this.clearCustomMachinesBtnEl) return;
    const saved = this._readSavedCustomMachines();
    this.clearCustomMachinesBtnEl.style.display = saved.length > 0 ? '' : 'none';
    if (saved.length > 0) {
      this.clearCustomMachinesBtnEl.textContent = `Clear (${saved.length})`;
    }
  }

  _mergeCustomMachinesIntoSchema(profiles) {
    if (!this.schema || !Array.isArray(profiles) || profiles.length === 0) return;
    if (!Array.isArray(this.schema.machines)) this.schema.machines = [];
    if (!this.schema.controllers || typeof this.schema.controllers !== 'object') {
      this.schema.controllers = {};
    }
    for (const p of profiles) {
      if (!p || !p.id) continue;
      const idx = this.schema.machines.findIndex((m) => String(m.id).toLowerCase() === String(p.id).toLowerCase());
      const entry = { ...p, _isCustom: true };
      if (idx >= 0) this.schema.machines[idx] = entry;
      else this.schema.machines.push(entry);
      const fl = p.flavor || 'mill_3axis';
      if (!Array.isArray(this.schema.controllers[fl])) this.schema.controllers[fl] = [];
      if (!this.schema.controllers[fl].some((c) => String(c.id).toLowerCase() === String(p.id).toLowerCase())) {
        this.schema.controllers[fl].push({ id: p.id, name: p.name || p.id, default: false });
      }
    }
  }

  async _restoreSavedCustomMachines() {
    const saved = this._readSavedCustomMachines();
    this._syncCustomMachineClearBtn();
    if (saved.length === 0) return;
    try {
      await ClearNCWasm.registerCustomMachine(saved);
      if (this._backend === 'wasm') {
        const refreshed = await ClearNCWasm.getSchema({ forceRefresh: true }).catch(() => null);
        if (refreshed) {
          this.schema = normalizeSchema(refreshed);
          this.editor?.setSchema?.(this.schema);
        }
      }
    } catch (_err) {
      // Gracefully keep profiles visible client-side if loaded WASM predates clearnc_register_custom_machine
    }
    this._mergeCustomMachinesIntoSchema(saved);
    this._syncControllerDropdown();
  }

  async _importCustomMachineFile(file) {
    try {
      const text = await file.text();
      const parsed = JSON.parse(text);
      const incoming = Array.isArray(parsed)
        ? parsed
        : parsed && Array.isArray(parsed.profile)
          ? parsed.profile
          : parsed && parsed.profile && typeof parsed.profile === 'object'
            ? [parsed.profile]
            : [parsed];
      const valid = incoming.filter((p) => p && typeof p === 'object' && p.id);
      if (valid.length === 0) {
        throw new Error('JSON must contain a valid MachineProfile with an "id" field.');
      }

      let wasmRegistered = false;
      try {
        await ClearNCWasm.registerCustomMachine(valid);
        wasmRegistered = true;
      } catch (regErr) {
        this._showToast?.(`Saved locally (runtime registration unavailable: ${regErr.message})`, { kind: 'warn' });
      }

      const existing = this._readSavedCustomMachines();
      for (const p of valid) {
        const idx = existing.findIndex((m) => String(m.id).toLowerCase() === String(p.id).toLowerCase());
        if (idx >= 0) existing[idx] = p;
        else existing.push(p);
      }
      this._writeSavedCustomMachines(existing);

      if (wasmRegistered && this._backend === 'wasm') {
        const refreshed = await ClearNCWasm.getSchema({ forceRefresh: true }).catch(() => null);
        if (refreshed) {
          this.schema = normalizeSchema(refreshed);
          this.editor?.setSchema?.(this.schema);
        }
      }
      this._mergeCustomMachinesIntoSchema(existing);
      const first = valid[0];
      if (first.flavor && first.flavor === (this.programCtx.flavor || 'mill_3axis')) {
        this._controller = first.id;
      }
      this._syncControllerDropdown();
      if (wasmRegistered) {
        this._showToast?.(`Imported ${valid.length} custom machine(s): ${first.name || first.id}`, { kind: 'ok' });
      }
      if (this._controller === first.id) {
        this.compileNow();
      }
    } catch (err) {
      this._showToast?.(`Custom machine import failed: ${err?.message || err}`, { kind: 'error' });
    }
  }

  _clearSavedCustomMachines() {
    this._writeSavedCustomMachines([]);
    this._showToast?.('Cleared saved custom machines. Reload to reset built-in runtime registry.', { kind: 'ok' });
    this._syncControllerDropdown();
  }

  /* ===== EXTERNAL G-CODE VERIFIER MODAL ("VERIFY NC") ===== */

  _openVerifyNcModal() {
    if (!this.verifyNcModalEl) return;
    if (this.verifyNcControllerEl) {
      const machines = Array.isArray(this.schema?.machines) ? this.schema.machines : [];
      const curCtrl = this._getEffectiveController();
      this.verifyNcControllerEl.innerHTML = machines
        .map((m) => `<option value="${escapeHtml(m.id)}">${escapeHtml(m.name || m.id)} (${escapeHtml(m.flavor)})</option>`)
        .join('');
      if (curCtrl && machines.some((m) => m.id === curCtrl)) {
        this.verifyNcControllerEl.value = curCtrl;
        const matched = machines.find((m) => m.id === curCtrl);
        if (matched?.flavor && this.verifyNcFlavorEl) {
          this.verifyNcFlavorEl.value = matched.flavor;
          if (this.verifyNcStockFormEl) {
            this.verifyNcStockFormEl.value =
              matched.flavor === 'lathe' || matched.flavor === 'mill_turn' ? 'round_bar' : 'block';
          }
        }
      }
    }
    this._syncVerifyNcStockInputs();
    this.verifyNcModalEl.hidden = false;
    this.verifyNcGcodeEl?.focus();
  }

  _closeVerifyNcModal() {
    if (this.verifyNcModalEl) this.verifyNcModalEl.hidden = true;
  }

  _syncVerifyNcStockInputs() {
    const form = this.verifyNcStockFormEl?.value || 'block';
    const isBar = form === 'round_bar';
    const q = (sel) => this.shadowRoot?.querySelector(sel);
    const show = (sel, on) => {
      const el = q(sel);
      if (el) el.style.display = on ? '' : 'none';
    };
    show('[data-el="verify-nc-block-x-wrap"]', !isBar);
    show('[data-el="verify-nc-block-y-wrap"]', !isBar);
    show('[data-el="verify-nc-block-z-wrap"]', !isBar);
    show('[data-el="verify-nc-bar-dia-wrap"]', isBar);
    show('[data-el="verify-nc-bar-len-wrap"]', isBar);
  }

  async _runVerifyNcFromModal() {
    if (!this.verifyNcOutputEl) return;
    const gcode = this.verifyNcGcodeEl?.value || '';
    if (!gcode.trim()) {
      this.verifyNcOutputEl.innerHTML = '<div class="verify-nc-error">Paste or upload G-code before running Verify NC.</div>';
      return;
    }
    const controller = this.verifyNcControllerEl?.value || this._getEffectiveController() || 'fanuc_mill';
    const flavor = this.verifyNcFlavorEl?.value || 'mill_3axis';
    const stockForm = this.verifyNcStockFormEl?.value || 'block';
    const stock = stockForm === 'round_bar'
      ? {
          form: 'round_bar',
          dia: Number(this.verifyNcBarDiaEl?.value) || 50,
          len: Number(this.verifyNcBarLenEl?.value) || 100,
        }
      : {
          form: 'block',
          size: [
            Number(this.verifyNcStockXEl?.value) || 100,
            Number(this.verifyNcStockYEl?.value) || 80,
            Number(this.verifyNcStockZEl?.value) || 20,
          ],
        };

    let tools = [];
    const rawTools = (this.verifyNcToolsEl?.value || '').trim();
    if (rawTools) {
      try {
        const parsed = JSON.parse(rawTools);
        if (!Array.isArray(parsed)) throw new Error('Tools JSON must be an array.');
        tools = parsed;
      } catch (err) {
        this.verifyNcOutputEl.innerHTML = `<div class="verify-nc-error">Invalid Tools JSON: ${escapeHtml(err.message)}</div>`;
        return;
      }
    }

    this.verifyNcOutputEl.innerHTML = '<div class="verify-nc-stat">Running Verify NC…</div>';
    if (this.verifyNcLoadVizBtnEl) this.verifyNcLoadVizBtnEl.style.display = 'none';
    this._lastVerifyNcReport = null;

    try {
      const report = await ClearNCWasm.verifyNc({ gcode, controller, flavor, stock, tools });
      this._lastVerifyNcReport = report;
      const ok = Boolean(report?.ok);
      const issues = Array.isArray(report?.issues) ? report.issues : [];
      const sim = report?.gcode_simulation || report?.verification?.gcode_simulation || null;
      if (this.verifyNcLoadVizBtnEl) {
        this.verifyNcLoadVizBtnEl.style.display = sim ? '' : 'none';
      }
      const rows = issues
        .map((it) => `<tr>
          <td><code>${escapeHtml(it.code || '')}</code></td>
          <td>${escapeHtml(String(it.gcode_line ?? it.line ?? '—'))}</td>
          <td>${escapeHtml(it.message || '')}</td>
          <td>${escapeHtml(it.hint || '')}</td>
        </tr>`)
        .join('');
      this.verifyNcOutputEl.innerHTML = `
        <div class="verify-nc-result">
          <div class="verify-nc-result-head">
            <span class="verify-nc-badge ${ok ? 'is-pass' : 'is-fail'}">${ok ? 'PASS' : 'FAIL'}</span>
            <div class="verify-nc-stats">
              <span class="verify-nc-stat">Replayed Moves: <strong>${escapeHtml(String(report?.replayed_moves ?? 0))}</strong></span>
              <span class="verify-nc-stat">Modal Errors: <strong>${escapeHtml(String(report?.error_count ?? 0))}</strong></span>
              <span class="verify-nc-stat">Sim Collisions: <strong>${escapeHtml(String(report?.sim_collisions_total ?? 0))}</strong></span>
              <span class="verify-nc-stat">Emu Trace Steps: <strong>${escapeHtml(String(report?.emu_steps ?? report?.emulated_blocks ?? 0))}</strong></span>
            </div>
          </div>
          ${issues.length > 0 ? `
            <div class="verify-nc-table-wrap">
              <table class="verify-nc-table">
                <thead><tr><th>Code</th><th>Line</th><th>Message</th><th>Hint</th></tr></thead>
                <tbody>${rows}</tbody>
              </table>
            </div>` : '<div style="font-size:12px;color:var(--green);">No modal, syntax, or simulation issues reported.</div>'}
        </div>`;
    } catch (err) {
      this.verifyNcOutputEl.innerHTML = `<div class="verify-nc-error">${escapeHtml(err?.message || String(err))}</div>`;
    }
  }

  _loadVerifyNcSimInVisualizer() {
    const rep = this._lastVerifyNcReport;
    const sim = rep?.gcode_simulation || rep?.verification?.gcode_simulation || null;
    if (!sim || !this.visualizer?.setSimulation) return;
    this._closeVerifyNcModal();
    if (typeof this.setTab === 'function') this.setTab('visualize');
    else if (typeof this._activateTab === 'function') this._activateTab('visualize');
    this.visualizer.setSimulation(sim, {
      flavor: rep.flavor || sim.flavor || 'mill_3axis',
      source: 'verify-nc',
    });
    this._showToast?.('Loaded Verify NC replay in 3D Visualizer.', { kind: 'ok' });
  }
}

if (!customElements.get('clearnc-studio')) {
  customElements.define('clearnc-studio', ClearNCStudioElement);
}
