/**
 * ClearNC Studio — Shared 4-Level Machining Hierarchy, Filtering & Diagnostics Helpers
 *
 * Canonical hierarchy across Steps Timeline, Load & Health, Diagnostics, and Visualize:
 *   Setup (`Setup 1 · G54 (+Z)`)
 *     -> Stage *(ONLY present when multi-stage clamping exists, e.g. `Stage 1A`, `Stage 1B`)*
 *       -> Step (`Step 1.4 · Mill 4x Base A thru-slots`)
 *         -> Operation (`1.4.1 · pocket · Ø8 slot_8`)
 *
 * Pure ES module (zero DOM dependencies) so both browser UI and Node unit tests import it directly.
 */

/* ===== CANONICAL TERMINOLOGY & LABEL FORMATTERS ===== */

/**
 * Remove redundant leading "Op 1 - ", "Setup 1: ", "OP1 — " prefixes from user-authored setup titles
 * so UI chrome can display `Setup 1` cleanly without repeating `Setup 1 · Op 1 - ...`.
 */
export function stripRedundantSetupPrefix(title, setupIndex) {
  const raw = String(title || '').trim();
  if (!raw) return '';
  const idx = Number.isFinite(Number(setupIndex)) && Number(setupIndex) > 0 ? Number(setupIndex) : null;
  const numPattern = idx !== null ? `(?:0?${idx})` : '\\d+';
  const re = new RegExp(`^(?:op(?:eration)?|setup)\\s*${numPattern}(?:\\s*[-:–—|·/]\\s*|\\s+|$)`, 'i');
  const stripped = raw.replace(re, '').trim();
  // If the entire title was literally "Op 1" or "Setup 1", return empty subtitle
  if (!stripped) return '';
  return stripped;
}

/**
 * Format canonical Setup label for headers: e.g. `Setup 1 · G54 (+Z)` or `Setup 1 · Datum A Face UP`.
 */
export function formatSetupHeaderTitle(setupIndex, title = '') {
  const idx = Math.max(1, Number(setupIndex) || 1);
  const clean = stripRedundantSetupPrefix(title, idx);
  return clean ? `Setup ${idx} · ${clean}` : `Setup ${idx}`;
}

/**
 * Format compact Setup badge + offset/orientation caption: e.g. `Setup 1 · G54 (+Z)`.
 */
export function formatSetupBadge(setupIndex, { workOffset = '', orientation = '' } = {}) {
  const idx = Math.max(1, Number(setupIndex) || 1);
  const wo = String(workOffset || '').trim();
  const orient = String(orientation || '').trim();
  const suffix = wo && orient ? `${wo} (${orient})` : wo || orient;
  return suffix ? `Setup ${idx} · ${suffix}` : `Setup ${idx}`;
}

/**
 * Normalize a stage name into a clean display label without doubling `"Stage Stage ..."`.
 */
export function formatStageLabel(stageName) {
  const raw = String(stageName || '').trim();
  if (!raw) return '';
  return /^stage\b/i.test(raw) ? raw : `Stage ${raw}`;
}

export function formatStepCode(setupIndex, stepIndex) {
  const su = Math.max(1, Number(setupIndex) || 1);
  const st = Math.max(1, Number(stepIndex) || 1);
  return `Step ${su}.${st}`;
}

export function formatOpCode(setupIndex, stepIndex, opIndex) {
  const su = Math.max(1, Number(setupIndex) || 1);
  const st = Math.max(1, Number(stepIndex) || 1);
  const op = Math.max(1, Number(opIndex) || 1);
  return `${su}.${st}.${op}`;
}

/**
 * Extract optional multi-stage clamping name & cleaned step title from an item.
 * - Prefers explicit `item.stage_name` / `item.stage`.
 * - Falls back to compiler multi-stage step title prefix `[1A End Clamps 50mm - partial] ...`
 *   or `[1B Edge Clamps Inset] ...` ONLY when it matches a valid stage prefix.
 * - Never invents a stage on single-stage setups.
 */
export function extractStageInfo(item) {
  const rawTitle = String(item?.step_title ?? item?.title ?? '').trim();
  const explicitStage = String(item?.stage_name ?? item?.stage ?? '').trim();

  // Check bracketed stage prefix emitted by multi-stage compiler, e.g.:
  // "[1A End Clamps 50mm - partial] Face Datum A..."
  // "[1B Edge Clamps Inset - 6/26 holes] Spot drill..."
  // "[1B Edge Clamps Inset] Finish bore..."
  // "[Stage 1A] ..."
  let parsedStage = '';
  let qualifier = '';
  let cleanTitle = rawTitle;

  const bracketMatch = rawTitle.match(/^\[([^\]]+)\]\s*(.*)$/);
  if (bracketMatch) {
    const inside = bracketMatch[1].trim();
    const rest = bracketMatch[2].trim();
    // Split optional " - partial" / " - remainder" / " - 20/26 holes" qualifier
    const dashMatch = inside.match(
      /^(.+?)\s*-\s*(partial|remainder|remaining|finish|rough|\d+\s*\/\s*\d+.*)$/i
    );
    const candidateStage = (dashMatch ? dashMatch[1] : inside).trim();
    const candidateQual = dashMatch ? dashMatch[2].trim() : '';
    // Recognize stage tags like "1A", "1B", "Stage 1A", "1A End Clamps 50mm", "2B Edge Clamps"
    const looksLikeStage =
      Boolean(explicitStage) ||
      /^(?:stage\s+)?\d+[a-z]\b/i.test(candidateStage) ||
      /^stage\s+\S+/i.test(candidateStage);
    if (looksLikeStage && candidateStage) {
      parsedStage = candidateStage;
      qualifier = candidateQual;
      cleanTitle = rest || rawTitle;
    }
  }

  const stageName = explicitStage || parsedStage || null;
  return {
    stageName,
    stageQualifier: qualifier,
    cleanStepTitle: cleanTitle || rawTitle,
  };
}

/* ===== PROCESS HEALTH STATUS NORMALIZATION & FILTER TOGGLING ===== */

/**
 * Canonical health bucket: `'optimal'` | `'caution'` | `'risk'`.
 */
export function normalizeHealthStatus(status) {
  const s = String(status || '').toLowerCase();
  if (s === 'risk' || s === 'error') return 'risk';
  if (s === 'caution' || s === 'warn' || s === 'warning' || s === 'low' || s === 'high') {
    return 'caution';
  }
  return 'optimal';
}

/**
 * Toggle a filter key inside an active Set (supports multi-select; clicking the sole active
 * filter clears back to empty = "All"). Passing `'all'` or `null` resets to empty.
 */
export function toggleFilterSet(currentSet, key) {
  const next = new Set(currentSet || []);
  if (!key || key === 'all') {
    next.clear();
    return next;
  }
  if (next.has(key)) {
    next.delete(key);
  } else {
    next.add(key);
  }
  return next;
}

/**
 * Concise 1-line inline status reason for warned/risk operations (used on collapsed headers).
 * Prefers backend `op.status_reason`, falling back to `op.summary_note` or gauge notes.
 */
export function getOperationStatusReason(op) {
  if (!op) return '';
  const status = normalizeHealthStatus(op.overall_status);
  if (status === 'optimal') return '';
  const explicit = String(op.status_reason || '').trim();
  if (explicit) return explicit;
  const summary = String(op.summary_note || '').trim();
  if (summary && !/^all parameters inside optimal window$/i.test(summary)) {
    return summary;
  }
  const bits = [];
  if (op.spindle_load_pct > 70) bits.push(`Spindle load ${Number(op.spindle_load_pct).toFixed(0)}%`);
  if (op.deflection_status && op.deflection_status !== 'optimal') {
    bits.push(`Deflection ${Number(op.deflection_um || 0).toFixed(1)} µm`);
  }
  if (op.speed?.status && op.speed.status !== 'optimal') bits.push(`Speed ${op.speed.status}`);
  if (op.feed?.status && op.feed.status !== 'optimal') bits.push(`Feed ${op.feed.status}`);
  if (op.doc?.status && op.doc.status !== 'optimal') bits.push(`DOC ${op.doc.status}`);
  return bits.join(' · ') || summary || '';
}

/* ===== 4-LEVEL HIERARCHY BUILDER & EMPTY-GROUP PRUNING ===== */

function createEmptyStats() {
  return {
    totalSetups: 0,
    totalSteps: 0,
    totalOps: 0,
    optimalCount: 0,
    cautionCount: 0,
    riskCount: 0,
    cycleS: 0,
    tools: [],
  };
}

function summarizeOps(ops) {
  const stats = createEmptyStats();
  const toolSet = new Set();
  for (const op of ops) {
    stats.totalOps++;
    const st = normalizeHealthStatus(op.overall_status);
    if (st === 'risk') stats.riskCount++;
    else if (st === 'caution') stats.cautionCount++;
    else stats.optimalCount++;
    const sec = Number(op.est_cycle_s ?? op.cycle_s ?? 0);
    if (Number.isFinite(sec) && sec > 0) stats.cycleS += sec;
    const tName = op.tool_name || op.tool || '';
    if (tName) toolSet.add(tName);
  }
  stats.tools = Array.from(toolSet);
  return stats;
}

function rollupStepList(steps) {
  const stats = createEmptyStats();
  const toolSet = new Set();
  for (const st of steps) {
    stats.totalSteps++;
    stats.totalOps += st.stats.totalOps;
    stats.optimalCount += st.stats.optimalCount;
    stats.cautionCount += st.stats.cautionCount;
    stats.riskCount += st.stats.riskCount;
    stats.cycleS += st.stats.cycleS;
    for (const t of st.stats.tools || []) toolSet.add(t);
  }
  stats.tools = Array.from(toolSet);
  return stats;
}

function rollupStageList(stages) {
  const stats = createEmptyStats();
  const toolSet = new Set();
  for (const sg of stages) {
    stats.totalSteps += sg.stats.totalSteps;
    stats.totalOps += sg.stats.totalOps;
    stats.optimalCount += sg.stats.optimalCount;
    stats.cautionCount += sg.stats.cautionCount;
    stats.riskCount += sg.stats.riskCount;
    stats.cycleS += sg.stats.cycleS;
    for (const t of sg.stats.tools || []) toolSet.add(t);
  }
  stats.tools = Array.from(toolSet);
  return stats;
}

/**
 * Group a flat list of machining operations (e.g. `ProcessHealthReport.ops`) into the canonical
 * 4-level hierarchy: `Setup -> [Stage] -> Step -> Operation`.
 *
 * - Single-stage setups have `hasStages: false` (and a single unnamed stage bucket so callers can
 *   either inspect `setup.hasStages` to omit Stage headers or walk `setup.stages` uniformly).
 * - Multi-stage setups have `hasStages: true` with explicit `Stage 1A`, `Stage 1B`, ... groups.
 * - Operations inside each step are numbered 1..K (`opSeqInStep`) so `<setup>.<step>.<op>` is
 *   always unique and never collides across setups.
 */
export function groupByMachiningHierarchy(items = [], { setupMetaByIndex = null } = {}) {
  const list = Array.isArray(items) ? items : [];
  const setupMap = new Map();

  const getMeta = (setupIndex) => {
    if (!setupMetaByIndex) return null;
    if (setupMetaByIndex instanceof Map) return setupMetaByIndex.get(setupIndex) || null;
    return setupMetaByIndex[setupIndex] || null;
  };

  list.forEach((item, origIdx) => {
    if (!item) return;
    const setupIndex = Math.max(1, Number(item.setup_index) || 1);
    const stepIndex = Math.max(1, Number(item.step_index) || 1);
    const { stageName, stageQualifier, cleanStepTitle } = extractStageInfo(item);
    const meta = getMeta(setupIndex);

    if (!setupMap.has(setupIndex)) {
      const rawSetupTitle = item.setup_title || meta?.title || '';
      setupMap.set(setupIndex, {
        key: `setup:${setupIndex}`,
        setupIndex,
        title: rawSetupTitle,
        cleanTitle: stripRedundantSetupPrefix(rawSetupTitle, setupIndex),
        workOffset: item.work_offset || meta?.workOffset || meta?.work_offset || `G${53 + setupIndex}`,
        orientation: item.orientation || meta?.orientation || '',
        line: meta?.line || 0,
        stageNamesSeen: new Set(),
        stageOrder: [],
        stageMap: new Map(),
      });
    }

    const setupNode = setupMap.get(setupIndex);
    if (stageName) setupNode.stageNamesSeen.add(stageName);
    const stageKeyId = stageName || '__single__';

    if (!setupNode.stageMap.has(stageKeyId)) {
      setupNode.stageOrder.push(stageKeyId);
      setupNode.stageMap.set(stageKeyId, {
        key: `stage:${setupIndex}:${stageKeyId}`,
        setupIndex,
        stageName: stageName || null,
        label: stageName ? formatStageLabel(stageName) : null,
        stepMap: new Map(),
      });
    }

    const stageNode = setupNode.stageMap.get(stageKeyId);
    const stepKey = `${stepIndex}`;
    if (!stageNode.stepMap.has(stepKey)) {
      stageNode.stepMap.set(stepKey, {
        key: `step:${setupIndex}:${stageKeyId}:${stepIndex}`,
        setupIndex,
        stageName: stageName || null,
        stepIndex,
        stepCode: formatStepCode(setupIndex, stepIndex),
        title: cleanStepTitle || `Step ${setupIndex}.${stepIndex}`,
        rawTitle: String(item.step_title ?? item.title ?? ''),
        stageQualifier: stageQualifier || '',
        ops: [],
      });
    }

    const stepNode = stageNode.stepMap.get(stepKey);
    stepNode.ops.push({
      ...item,
      _origIdx: Number.isInteger(item._origIdx) ? item._origIdx : origIdx,
      _stageName: stageName || null,
      _cleanStepTitle: cleanStepTitle,
      _statusReason: getOperationStatusReason(item),
    });
  });

  const setups = Array.from(setupMap.values())
    .sort((a, b) => a.setupIndex - b.setupIndex)
    .map((su) => {
      const hasStages = su.stageNamesSeen.size > 0;
      const stages = su.stageOrder.map((sk) => {
        const sg = su.stageMap.get(sk);
        const steps = Array.from(sg.stepMap.values())
          .sort((a, b) => a.stepIndex - b.stepIndex)
          .map((st) => {
            // Preserve intra-step order by op_index (when 1-based local) or original compile order
            const ops = st.ops
              .slice()
              .sort((a, b) => {
                const oa = Number(a.op_index) || 0;
                const ob = Number(b.op_index) || 0;
                if (oa !== ob) return oa - ob;
                return (a._origIdx ?? 0) - (b._origIdx ?? 0);
              })
              .map((op, localIdx) => {
                const opSeqInStep = localIdx + 1;
                return {
                  ...op,
                  opSeqInStep,
                  opCode: formatOpCode(su.setupIndex, st.stepIndex, opSeqInStep),
                };
              });
            return {
              ...st,
              ops,
              stats: summarizeOps(ops),
            };
          });
        return {
          key: sg.key,
          setupIndex: su.setupIndex,
          stageName: hasStages ? (sg.stageName || 'General') : null,
          label: hasStages ? formatStageLabel(sg.stageName || 'General') : null,
          steps,
          stats: rollupStepList(steps),
        };
      });

      return {
        key: su.key,
        setupIndex: su.setupIndex,
        title: su.title,
        cleanTitle: su.cleanTitle,
        headerLabel: formatSetupHeaderTitle(su.setupIndex, su.title),
        workOffset: su.workOffset,
        orientation: su.orientation,
        line: su.line,
        hasStages,
        stages,
        stats: rollupStageList(stages),
      };
    });

  const rootStats = createEmptyStats();
  rootStats.totalSetups = setups.length;
  for (const su of setups) {
    rootStats.totalSteps += su.stats.totalSteps;
    rootStats.totalOps += su.stats.totalOps;
    rootStats.optimalCount += su.stats.optimalCount;
    rootStats.cautionCount += su.stats.cautionCount;
    rootStats.riskCount += su.stats.riskCount;
    rootStats.cycleS += su.stats.cycleS;
  }

  return { setups, stats: rootStats };
}

/**
 * Filter a 4-level hierarchy tree by an operation predicate and automatically hide
 * (prune) every Step, Stage, and Setup that has 0 matching operations.
 */
export function filterHierarchyAndPruneEmpty(tree, predicate) {
  if (!tree || !Array.isArray(tree.setups)) {
    return { setups: [], stats: createEmptyStats() };
  }
  const pred = typeof predicate === 'function' ? predicate : () => true;
  const keptSetups = [];

  for (const su of tree.setups) {
    const keptStages = [];
    for (const sg of su.stages || []) {
      const keptSteps = [];
      for (const st of sg.steps || []) {
        const matchedOps = (st.ops || []).filter((op) => pred(op, st, sg, su));
        if (matchedOps.length === 0) continue;
        keptSteps.push({
          ...st,
          ops: matchedOps,
          stats: summarizeOps(matchedOps),
        });
      }
      if (keptSteps.length === 0) continue;
      keptStages.push({
        ...sg,
        steps: keptSteps,
        stats: rollupStepList(keptSteps),
      });
    }
    if (keptStages.length === 0) continue;
    keptSetups.push({
      ...su,
      stages: keptStages,
      stats: rollupStageList(keptStages),
    });
  }

  const rootStats = createEmptyStats();
  rootStats.totalSetups = keptSetups.length;
  for (const su of keptSetups) {
    rootStats.totalSteps += su.stats.totalSteps;
    rootStats.totalOps += su.stats.totalOps;
    rootStats.optimalCount += su.stats.optimalCount;
    rootStats.cautionCount += su.stats.cautionCount;
    rootStats.riskCount += su.stats.riskCount;
    rootStats.cycleS += su.stats.cycleS;
  }

  return { setups: keptSetups, stats: rootStats };
}

/* ===== STEPS TIMELINE TOOL-BADGE LEAK PREVENTION ===== */

/**
 * Motion move kinds that represent actual tool work (cutting, drilling, threading, probing).
 * Excludes retract/transition moves (`rapid`, `coolant`, `spindle`, `dwell`, `pause`, `tool_change`)
 * that can still carry the prior step's `tool_name` before the new step's tool change.
 */
export const ACTIVE_TOOL_MOVE_KINDS = new Set([
  'linear',
  'arc_cw',
  'arc_ccw',
  'cycle_drill',
  'cycle_peck',
  'cycle_tap',
  'cycle_thread',
  'cycle_bore',
  'cycle_ream',
  'probe',
]);

/**
 * Collect unique tool names strictly belonging to a step without leaking a prior step's tool
 * from retract / coolant-off / spindle-stop transition moves.
 *
 * Precedence:
 * 1. Cutting / drilling / probing moves belonging to this step in `stepMoves`.
 * 2. Declared `tool` fields on the step's parsed operations (`stepOps`, e.g. `check_tool` / uncompiled).
 * 3. `tool_change` moves in `stepMoves` (only if neither 1 nor 2 yielded tools).
 * 4. `fallbackTraceTools` (only when neither `stepMoves` nor `stepOps` are available).
 */
export function collectStepTools(stepMoves = null, stepOps = null, fallbackTraceTools = null) {
  const tools = [];
  const pushUnique = (name) => {
    const t = String(name || '').trim();
    if (t && !tools.includes(t)) tools.push(t);
  };

  if (Array.isArray(stepMoves) && stepMoves.length > 0) {
    for (const mv of stepMoves) {
      if (!mv || !mv.tool_name) continue;
      if (ACTIVE_TOOL_MOVE_KINDS.has(mv.kind)) {
        pushUnique(mv.tool_name);
      }
    }
    if (tools.length > 0) return tools;
  }

  if (Array.isArray(stepOps) && stepOps.length > 0) {
    for (const op of stepOps) {
      pushUnique(op?.tool || op?.tool_name);
    }
    if (tools.length > 0) return tools;
  }

  if (Array.isArray(stepMoves) && stepMoves.length > 0) {
    for (const mv of stepMoves) {
      if (mv?.kind === 'tool_change' && mv.tool_name) {
        pushUnique(mv.tool_name);
      }
    }
    if (tools.length > 0) return tools;
  }

  if (Array.isArray(fallbackTraceTools) && fallbackTraceTools.length > 0) {
    for (const t of fallbackTraceTools) pushUnique(t);
  }

  return tools;
}

/* ===== DIAGNOSTICS RISK TIERS, SETUP ORDERING & FILTERING (ISSUE #68) ===== */

const HIGH_RISK_DIAG_CODES = new Set([
  'CNC-SIM01',
  'CNC-SIM02',
  'CNC-SIM03',
  'CNC-SIM04',
  'CNC-SIM05',
  'CNC-SIM06',
  'CNC-SIM07',
  'CNC-SIM08',
  'CNC-SIM09',
  'CNC-M03',
  'CNC-M05',
  'CNC-M09',
  'CNC-M11',
  'CNC-M12',
  'CNC-M22',
  'CNC-L05',
  'CNC-L09',
  'CNC-L15',
]);

/**
 * Classify a diagnostic into UI filter tier: `'error'` | `'high'` | `'advisory'`.
 * Honors backend `diag.risk_tier` (`"high"` | `"advisory"`) first, with deterministic fallback.
 */
export function classifyDiagnosticTier(diag) {
  if (!diag) return 'advisory';
  const sev = String(diag.severity || '').toLowerCase();
  if (sev === 'error') return 'error';
  if (sev === 'warning') {
    const rt = String(diag.risk_tier || '').toLowerCase();
    if (rt === 'high' || rt === 'high_risk' || rt === 'safety') return 'high';
    if (rt === 'advisory' || rt === 'low' || rt === 'process') return 'advisory';
    const code = String(diag.code || '').toUpperCase();
    if (HIGH_RISK_DIAG_CODES.has(code) || code.startsWith('CNC-SIM') || code.startsWith('CNC-GC')) {
      return 'high';
    }
    return 'advisory';
  }
  return 'advisory';
}

/**
 * True when the diagnostic is a workholding vise-grip caution (`CNC-SIM06` / `vise_grip`),
 * which should show "Inspect Grip ↗" rather than "View Crash ↗".
 */
export function isViseGripDiagnostic(diag) {
  if (!diag) return false;
  const code = String(diag.code || '').toUpperCase();
  const locKind = String(diag.location?.kind || diag.location?.overlay_kind || '').toLowerCase();
  return code === 'CNC-SIM06' || locKind === 'vise_grip';
}

/**
 * Action CTA label shown on a diagnostic card header.
 */
export function getDiagnosticActionLabel(diag) {
  if (!diag) return '';
  if (isViseGripDiagnostic(diag)) return 'Inspect Grip ↗';
  const code = String(diag.code || '').toUpperCase();
  if (code.startsWith('CNC-SIM')) return 'View Crash ↗';
  if (code.startsWith('CNC-GC')) return 'View G-Code Line ↗';
  if (diag.location) return 'View in 2D/3D ↗';
  return '';
}

/**
 * Resolve 1-based setup index for a diagnostic (`0` = Program / Global).
 */
export function resolveDiagnosticSetupIndex(diag, setupsMeta = []) {
  if (!diag) return 0;
  if (Number.isInteger(diag.setup_index) && diag.setup_index > 0) {
    return diag.setup_index;
  }
  const setupStr = String(diag.setup || '').trim();
  if (setupStr && Array.isArray(setupsMeta) && setupsMeta.length > 0) {
    const exact = setupsMeta.find((s) => s && s.title && s.title === setupStr);
    if (exact && Number.isInteger(exact.index || exact.setup_index)) {
      return exact.index || exact.setup_index;
    }
  }
  if (setupStr) {
    // Matches "Op 2 - ...", "Setup 3 ...", "setup_2 (NC L45)"
    const m = setupStr.match(/\b(?:op(?:eration)?|setup)[_\s#]*(\d+)\b/i);
    if (m) return Number(m[1]);
  }
  // Fallback to location.setup_index if provided
  const locIdx = diag.location?.setup_index;
  if (Number.isInteger(locIdx)) {
    if (Array.isArray(setupsMeta) && setupsMeta.length > 0) {
      const byOneBased = setupsMeta.find((s) => (s.index || s.setup_index) === locIdx);
      if (byOneBased) return locIdx;
      // Legacy 0-based location.setup_index fallback
      if (locIdx >= 0 && locIdx < setupsMeta.length) {
        return setupsMeta[locIdx].index || setupsMeta[locIdx].setup_index || locIdx + 1;
      }
    }
    if (locIdx > 0) return locIdx;
  }
  return 0;
}

function tierSortRank(tier) {
  if (tier === 'error') return 0;
  if (tier === 'high') return 1;
  return 2;
}

/**
 * Group, order, and optionally filter diagnostics by machining Setup sequence:
 *   Program / Global (setupIndex === 0) -> Setup 1 -> Setup 2 -> Setup 3 -> Setup 4
 *
 * When `activeFilters` (Set or Array of `'error' | 'high' | 'advisory'`) is non-empty,
 * only matching diagnostics are kept and any Setup group with 0 matching items is hidden.
 */
export function sortDiagnosticsBySetup(diags = [], { setupsMeta = [], activeFilters = null } = {}) {
  const list = Array.isArray(diags) ? diags : [];
  const metaList = Array.isArray(setupsMeta) ? setupsMeta : [];
  const metaByIdx = new Map();
  for (const s of metaList) {
    const idx = Number(s?.index || s?.setup_index || 0);
    if (idx > 0 && !metaByIdx.has(idx)) metaByIdx.set(idx, s);
  }

  const filterSet =
    activeFilters instanceof Set
      ? activeFilters
      : Array.isArray(activeFilters)
        ? new Set(activeFilters)
        : null;
  const hasFilter = Boolean(filterSet && filterSet.size > 0);

  const totalCounts = { error: 0, high: 0, advisory: 0 };
  const groupMap = new Map();

  list.forEach((d, origIdx) => {
    if (!d) return;
    const tier = classifyDiagnosticTier(d);
    if (tier === 'error') totalCounts.error++;
    else if (tier === 'high') totalCounts.high++;
    else totalCounts.advisory++;

    if (hasFilter && !filterSet.has(tier)) return;

    const setupIndex = resolveDiagnosticSetupIndex(d, metaList);
    if (!groupMap.has(setupIndex)) {
      const meta = metaByIdx.get(setupIndex) || null;
      const rawTitle = meta?.title || d.setup || '';
      const workOffset = meta?.workOffset || meta?.work_offset || (setupIndex > 0 ? `G${53 + setupIndex}` : '');
      const orientation = meta?.orientation || '';
      groupMap.set(setupIndex, {
        key: setupIndex === 0 ? 'diag-setup:global' : `diag-setup:${setupIndex}`,
        setupIndex,
        label: setupIndex === 0 ? 'Program / Global' : formatSetupHeaderTitle(setupIndex, rawTitle),
        cleanTitle: setupIndex === 0 ? '' : stripRedundantSetupPrefix(rawTitle, setupIndex),
        workOffset,
        orientation,
        items: [],
        counts: { error: 0, high: 0, advisory: 0 },
      });
    }

    const grp = groupMap.get(setupIndex);
    if (tier === 'error') grp.counts.error++;
    else if (tier === 'high') grp.counts.high++;
    else grp.counts.advisory++;

    const { stageName, cleanStepTitle } = extractStageInfo({
      stage_name: d.stage_name,
      step_title: d.step,
    });

    grp.items.push({
      diag: d,
      origIdx,
      tier,
      setupIndex,
      stepIndex: Number.isInteger(d.step_index) && d.step_index > 0 ? d.step_index : 0,
      stageName,
      cleanStepTitle,
      isViseGrip: isViseGripDiagnostic(d),
      actionLabel: getDiagnosticActionLabel(d),
      line: Number(d.span?.line || 0),
    });
  });

  const groups = Array.from(groupMap.values())
    .filter((g) => g.items.length > 0)
    .sort((a, b) => a.setupIndex - b.setupIndex)
    .map((g) => {
      g.items.sort((a, b) => {
        const tr = tierSortRank(a.tier) - tierSortRank(b.tier);
        if (tr !== 0) return tr;
        if (a.stepIndex !== b.stepIndex) {
          if (a.stepIndex === 0) return -1;
          if (b.stepIndex === 0) return 1;
          return a.stepIndex - b.stepIndex;
        }
        if (a.line !== b.line) return a.line - b.line;
        return a.origIdx - b.origIdx;
      });
      return g;
    });

  const visibleCount = groups.reduce((acc, g) => acc + g.items.length, 0);
  return { groups, totalCounts, visibleCount };
}

/* ===== VISUALIZE SETUP SWITCHER & HUD NORMALIZERS ===== */

/**
 * Convert legacy visualizer HUD step strings (`Op 3/4 · S3.4 · Mill slots`)
 * into canonical Studio terminology (`Setup 3/4 · Step 3.4 · Mill slots`).
 */
export function normalizeVizHudStepText(rawText) {
  let txt = String(rawText || '');
  if (!txt) return '';
  txt = txt.replace(/^Op\s+(\d+\/\d+)\s*·\s*/i, 'Setup $1 · ');
  txt = txt.replace(/^Op\s*(\d+)\s*·\s*/i, 'Setup $1 · ');
  txt = txt.replace(/\bS(\d+\.\d+)\b/g, 'Step $1');
  // Clean redundant "Setup 3/4 · Op 3 - Foo — Raw Stock" -> "Setup 3/4 · Foo — Raw Stock"
  txt = txt.replace(
    /^(Setup\s+(\d+)\/\d+\s*·\s*)(?:Op|Setup)\s*\2(?:\s*[-:–—]\s*|\s+)/i,
    '$1'
  );
  return txt;
}

/**
 * Format Visualize setup switcher button text & tooltip cleanly (`Setup 1`, tooltip `Setup 1 · G54 (+Z) — ...`).
 */
export function formatVizSetupButton(setup, fallbackIndex = 1) {
  const setupIndex = Math.max(1, Number(setup?.setup_index || setup?.index || fallbackIndex) || 1);
  const workOffset = String(setup?.work_offset || setup?.referencing?.work_offset || `G${53 + setupIndex}`).trim();
  const orient = String(setup?.orientation || '').trim();
  const cleanTitle = stripRedundantSetupPrefix(setup?.title || '', setupIndex);
  const badge = formatSetupBadge(setupIndex, { workOffset, orientation: orient });
  const tooltip = cleanTitle ? `${badge} — ${cleanTitle}` : badge;
  return {
    label: `Setup ${setupIndex}`,
    subLabel: workOffset,
    tooltip,
  };
}
