/**
 * ClearNC Studio Developer & Browser-Agent API (`window.clearncDev` / `window.__clearnc`)
 *
 * Zero-dependency deterministic control & inspection surface for AI browser agents,
 * automated visual/functional test harnesses, and optional WebMCP auto-registration.
 */

export const DEV_API_VERSION = '1.0.0';

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function buildApiDescriptor(version, engineVersion, isReady) {
  return {
    version,
    engineVersion,
    ready: isReady,
    aliases: ['window.clearncDev', 'window.__clearnc'],
    methods: {
      describe: {
        summary: 'Return full API version, readiness, and method documentation.',
        params: {},
        returns: '{ version, engineVersion, ready, aliases, methods }',
      },
      help: {
        summary: 'Alias for describe().',
        params: {},
        returns: '{ version, engineVersion, ready, aliases, methods }',
      },
      getSource: {
        summary: 'Return the full current ClearNC (.cnc) program source text.',
        params: {},
        returns: 'string',
      },
      getLines: {
        summary: 'Return a 1-based inclusive line slice of the current .cnc source.',
        params: { start: 'number (1-based, default 1)', end: 'number (1-based inclusive, default last line)' },
        returns: '{ start, end, totalLines, lines: Array<{ line, text }>, text }',
      },
      setSource: {
        summary: 'Replace editor source cleanly (no file upload), syncing workspace & optionally compiling.',
        params: { source: 'string', opts: '{ compile?: boolean (default true), name?: string }' },
        returns: 'Promise<{ ok, lineCount, compiled, summary }>',
      },
      patchSource: {
        summary: 'Atomically validate and apply one or more exact string edits to the current .cnc source.',
        params: {
          edits: '{ target: string, replacement: string, all?: boolean } | Array<Edit>',
          opts: '{ compile?: boolean (default true) }',
        },
        returns: 'Promise<{ ok, applied, totalReplacements, errors, lineCount, summary }>',
      },
      listExamples: {
        summary: 'List all bundled ClearNC examples.',
        params: {},
        returns: 'Array<{ id, name, flavor, description }>',
      },
      loadExample: {
        summary: 'Load a bundled example by id or name and optionally await compilation.',
        params: { idOrName: 'string', opts: '{ compile?: boolean (default true) }' },
        returns: 'Promise<{ ok, id, name, flavor, lineCount, summary }>',
      },
      listPrograms: {
        summary: 'List saved workspace programs ("My Programs") and active selection.',
        params: {},
        returns: '{ activeId, activeExampleId, programs: Array<{ id, name, flavor, controller, updatedAt, isActive }> }',
      },
      selectProgram: {
        summary: 'Activate a saved workspace program by id or name and optionally await compilation.',
        params: { idOrName: 'string', opts: '{ compile?: boolean (default true) }' },
        returns: 'Promise<{ ok, id, name, flavor, summary }>',
      },
      compile: {
        summary: 'Run and await full compilation with optional machine/setting overrides.',
        params: {
          opts: '{ machine?: string, optimizeToolChanges?: boolean, resolution?: "standard"|"high"|"ultra", datumPickupMode?: "manual"|"guided_macro"|"probe" }',
        },
        returns: 'Promise<CompileSummary>',
      },
      getState: {
        summary: 'Return a full snapshot of active program, machine, settings, compile summary, and visualizer state.',
        params: {},
        returns: '{ ready, compileState, backend, online, activeProgram, machine, settings, compile, viz }',
      },
      getDiagnostics: {
        summary: 'Return structured compiler diagnostics, simulation collisions, and G-code gouges.',
        params: { opts: '{ severity?: "error" | "warning" }' },
        returns: '{ ok, counts, diagnostics, collisions, gouges }',
      },
      getGcode: {
        summary: 'Return emitted machine G-code string for a setup key, 1-based setup index, or active setup.',
        params: { setupKeyOrIndex: 'string | number | undefined' },
        returns: 'string | null',
      },
      getGcodeLines: {
        summary: 'Return a 1-based inclusive line slice of emitted G-code.',
        params: {
          setupKeyOrIndex: 'string | number | undefined',
          startLine: 'number (default 1)',
          endLine: 'number (optional)',
        },
        returns: '{ programKey, startLine, endLine, totalLines, lines: Array<{ line, text }>, text } | null',
      },
      setMachine: {
        summary: 'Select a target CNC machine/controller profile and optionally recompile.',
        params: { machineId: 'string', opts: '{ compile?: boolean (default true) }' },
        returns: 'Promise<{ ok, machine, summary }>',
      },
      setSettings: {
        summary: 'Update Studio settings (batching, resolution, datum pickup, theme, layout, rightTab) and recompile if needed.',
        params: {
          settings: '{ optimizeToolChanges?, resolution?, datumPickupMode?, theme?, layout?, rightTab? }',
          opts: '{ compile?: boolean (default true) }',
        },
        returns: 'Promise<{ ok, settings, compiled, summary }>',
      },
      'viz.getState': {
        summary: 'Inspect current visualizer mode, setup, playback position, active NC line, active clamps, toggles, camera, and visible legend items.',
        params: {},
        returns: 'VisualizerState',
      },
      'viz.setSourceMode': {
        summary: 'Switch visualizer simulation source between Plan, Machine G-Code, and Compare.',
        params: { mode: '"plan" | "gcode" | "compare"' },
        returns: '{ ok, sourceMode, state }',
      },
      'viz.setSetup': {
        summary: 'Switch visualizer to a 1-based setup index (Op 1, Op 2, ...).',
        params: { setupIndex1Based: 'number' },
        returns: '{ ok, setupIndex, state }',
      },
      'viz.seek': {
        summary: 'Seek playback deterministically to a segment, 0..1 progress, NC line, checkpoint index, or 1-based workholding stage.',
        params: { opts: '{ segment?, progress?, gcodeLine?, checkpointIndex?, stage? }' },
        returns: '{ ok, playPos, state }',
      },
      'viz.confirmCheckpoint': {
        summary: 'Confirm active M00 operator checkpoint cleanly (stays paused by default for deterministic inspection).',
        params: { opts: '{ resume?: boolean (default false) }' },
        returns: '{ ok, confirmed, state }',
      },
      'viz.setToggles': {
        summary: 'Set visualizer visibility toggles and sync toolbar buttons + bottom-left legend.',
        params: { toggles: '{ toolpaths?, rapids?, fixtures?, stock?, datums?, measure?, profiles?, diagnostics?, autoPause?, cncModals?, compareHeatmap? }' },
        returns: '{ ok, toggles, legendVisible, legendItems }',
      },
      'viz.setCncModals': {
        summary: 'Expand or collapse the live CNC Controller Modals & Dist-to-Go (DTG) HUD drawer.',
        params: { open: 'boolean' },
        returns: '{ ok, open, cncModals, state }',
      },
      'viz.setCompareHeatmap': {
        summary: 'Toggle the 3-axis Compare cut-surface deviation heatmap (Emerald In-Tol / Yellow-Red Excess / Cyan-Blue Overcut).',
        params: { enabled: 'boolean' },
        returns: '{ ok, enabled, compareHeatmap, legendItems, state }',
      },
      'viz.measure': {
        summary: 'Programmatically place or read an interactive 3D/2D measurement between two points.',
        params: { opts: '{ from?: [x,y,z] | {x,y,z} | {z,dia} | {z,r}, to?: [x,y,z] | {x,y,z} | {z,dia} | {z,r} }' },
        returns: '{ ok, active, kind, from, to, metrics }',
      },
      'viz.clearMeasure': {
        summary: 'Clear active measurement pins in the visualizer.',
        params: {},
        returns: '{ ok, active, kind, from, to, metrics }',
      },
      'viz.setCamera': {
        summary: 'Set camera preset view or explicit orbit/pan/zoom/view angles.',
        params: { opts: '{ view?: "iso"|"top"|"front"|"side"|"reset", yaw?, pitch?, zoom?, panX?, panY?, latheView?, mill5View? }' },
        returns: '{ ok, camera }',
      },
      'viz.setRenderMode': {
        summary: 'Switch solid rendering mode between CAD Solid and Voxel.',
        params: { mode: '"cad" | "voxel" | "voxel_standard" | "voxel_high" | "voxel_ultra"' },
        returns: '{ ok, renderMode, state }',
      },
    },
  };
}

function buildCompileSummary(studio) {
  const comp = studio.lastCompile || null;
  const sim = studio.lastSimulation || null;
  const gv = comp?.gcode_verification || null;
  const diags = Array.isArray(studio._lastDiagnostics) ? studio._lastDiagnostics : [];
  const errors = diags.filter((d) => d?.severity === 'error').length;
  const warnings = diags.filter((d) => d?.severity === 'warning').length;
  const collisions = sim?.collision_count ?? (sim?.collisions?.length || 0);
  const gouges = gv?.part_gouges_total ?? (studio._lastGouges?.length || 0);
  const gcodeCollisions = gv?.sim_collisions_total || 0;
  const compileError = studio._lastCompileError || null;

  const ok = Boolean(
    comp &&
    !compileError &&
    errors === 0 &&
    collisions === 0 &&
    gouges === 0 &&
    gcodeCollisions === 0 &&
    (!gv || gv.ok)
  );

  const gcodeSetups = gv?.gcode_simulation?.setups || [];
  return {
    ok,
    compileError,
    controller: comp?.controller || studio._getEffectiveController?.() || null,
    flavor: sim?.flavor || studio.programCtx?.flavor || null,
    errors,
    warnings,
    collisions,
    gcodeCollisions,
    gouges,
    gcodeVerified: gv ? Boolean(gv.ok) : null,
    compare: gv?.compare
      ? {
          matched: Boolean(gv.compare.matched),
          toleranceMm: gv.compare.tolerance_mm ?? 0.05,
          maxDeviationMm: gv.compare.max_deviation_mm ?? 0,
          divergenceCount: (gv.compare.divergences || []).length,
          setups: (gv.compare.setups || []).map((s) => ({
            setupIndex: s.setup_index,
            programKey: s.program_key,
            maxDeviationMm: s.max_deviation_mm,
            planCuttingSegments: s.plan_cutting_segments,
            gcodeCuttingSegments: s.gcode_cutting_segments,
            matched: Boolean(s.matched),
            divergenceCount: (s.divergences || []).length,
          })),
        }
      : null,
    setups: (sim?.setups || []).map((s) => {
      const gs = gcodeSetups.find((g) => g.setup_index === s.setup_index);
      return {
        setupIndex: s.setup_index,
        title: s.title || `Op ${s.setup_index}`,
        segmentCount: s.segments?.length || 0,
        gcodeSegmentCount: gs?.segments?.length || 0,
        workholdingType:
          s.mill?.workholding_type ||
          (s.lathe ? 'chuck' : s.mill5?.fixture?.fixture_type || null),
      };
    }),
    cycleTimeSec: comp?.estimated_cycle_seconds ?? null,
  };
}

function resolveGcodeBuffer(studio, setupKeyOrIndex) {
  const comp = studio.lastCompile;
  if (!comp) return null;
  if (setupKeyOrIndex === 'tool_setup' && comp.tool_setup_gcode) {
    return { programKey: 'tool_setup', text: comp.tool_setup_gcode };
  }
  const gc = comp.gcode;
  if (!gc) return null;
  if (typeof gc === 'string') {
    return { programKey: 'main', text: gc };
  }
  if (typeof gc === 'object') {
    const keys = Object.keys(gc);
    if (keys.length === 0) return null;
    if (setupKeyOrIndex === undefined || setupKeyOrIndex === null || setupKeyOrIndex === '') {
      const activeKey = studio._selectedGcodeSetup && Object.prototype.hasOwnProperty.call(gc, studio._selectedGcodeSetup)
        ? studio._selectedGcodeSetup
        : keys[0];
      return { programKey: activeKey, text: gc[activeKey] };
    }
    if (typeof setupKeyOrIndex === 'number' && Number.isFinite(setupKeyOrIndex)) {
      const targetKey = `setup_${setupKeyOrIndex}`;
      if (Object.prototype.hasOwnProperty.call(gc, targetKey)) {
        return { programKey: targetKey, text: gc[targetKey] };
      }
      const byIdx = keys[setupKeyOrIndex - 1];
      if (byIdx) return { programKey: byIdx, text: gc[byIdx] };
      return null;
    }
    const raw = String(setupKeyOrIndex);
    if (Object.prototype.hasOwnProperty.call(gc, raw)) {
      return { programKey: raw, text: gc[raw] };
    }
    const ci = keys.find((k) => k.toLowerCase() === raw.toLowerCase());
    if (ci) return { programKey: ci, text: gc[ci] };
    const asNum = Number(raw);
    if (Number.isInteger(asNum) && asNum >= 1) {
      return resolveGcodeBuffer(studio, asNum);
    }
  }
  return null;
}

function getActiveClamps(viz, setup) {
  if (!viz || !setup) return [];
  const fullCount = Math.floor(viz.playPos || 0);
  const fxCount = typeof viz._effectiveFixtureCount === 'function'
    ? viz._effectiveFixtureCount(setup, fullCount)
    : fullCount;
  const out = [];
  if (Array.isArray(setup.mill?.clamps)) {
    for (const cl of setup.mill.clamps) {
      const notYet = cl.installed_at_segment != null && fxCount < cl.installed_at_segment;
      const released = cl.released_at_segment != null && fxCount >= cl.released_at_segment;
      if (!notYet && !released) out.push(cl.name || 'clamp');
    }
  }
  if (Array.isArray(setup.mill?.toe_clamps)) {
    for (const tc of setup.mill.toe_clamps) {
      const notYet = tc.installed_at_segment != null && fxCount < tc.installed_at_segment;
      const released = tc.released_at_segment != null && fxCount >= tc.released_at_segment;
      if (!notYet && !released) out.push(tc.name || 'toe_clamp');
    }
  }
  return out;
}

function getVisibleLegendItems(viz) {
  if (!viz?.hudLegendEl) return { legendVisible: false, legendItems: [] };
  const legendVisible = viz.hudLegendEl.style.display !== 'none';
  if (!legendVisible) return { legendVisible: false, legendItems: [] };
  const items = [];
  viz.hudLegendEl.querySelectorAll('[data-leg]').forEach((el) => {
    if (el.style.display !== 'none') {
      items.push({
        key: el.dataset.leg,
        label: el.textContent.trim(),
      });
    }
  });
  return { legendVisible: items.length > 0, legendItems: items };
}

function findCheckpoints(viz, setup) {
  const segs = setup?.segments || [];
  const cps = [];
  for (let i = 0; i < segs.length; i++) {
    const cp = typeof viz._getSegmentCheckpoint === 'function'
      ? viz._getSegmentCheckpoint(setup, i)
      : (segs[i]?.checkpoint || null);
    if (cp) {
      cps.push({
        index: cps.length,
        segmentIndex: i,
        kind: cp.kind || segs[i]?.op_kind || 'checkpoint',
        title: cp.title || segs[i]?.step_title || 'Checkpoint',
        gcodeLine: segs[i]?.gcode_line ?? null,
      });
    }
  }
  return cps;
}

function findClampSwapSegments(setup) {
  const segs = setup?.segments || [];
  const swaps = [];
  for (let i = 0; i < segs.length; i++) {
    const s = segs[i];
    if (s && s.kind === 'pause' && (s.op_kind === 'clamp_swap' || s.checkpoint?.kind === 'clamp_swap')) {
      swaps.push(i);
    }
  }
  return swaps;
}

export function createClearNCDevApi(studio, { version = DEV_API_VERSION } = {}) {
  const ensureVizSynced = () => {
    if (studio._dirtyPanels?.visualize && typeof studio._flushPanel === 'function') {
      studio._flushPanel('visualize');
    }
    return studio.visualizer || null;
  };

  const getSettingsSnapshot = () => ({
    optimizeToolChanges: Boolean(studio._optimizeToolChanges),
    resolution: studio._resolution || 'high',
    datumPickupMode: studio._pickupMode || 'manual',
    theme: studio._theme || 'dark',
    layout: studio._layout || 'both',
    rightTab: studio._activeTab || 'visualize',
    mode: studio._mode || 'edit',
  });

  const vizApi = {
    getState() {
      const viz = ensureVizSynced();
      if (!viz) {
        return {
          available: false,
          sourceMode: 'plan',
          setupIndex: null,
          playPos: 0,
          totalSegments: 0,
          activeSegment: null,
          activeGcodeLine: null,
          activeGcodeBlock: null,
          activeClamps: [],
          toggles: {},
          renderMode: null,
          legendVisible: false,
          legendItems: [],
        };
      }
      const setup = viz._activeSetup?.() || null;
      const segs = setup?.segments || [];
      const total = segs.length;
      const idx = typeof viz._activeSegmentIndex === 'function'
        ? viz._activeSegmentIndex(setup)
        : (total > 0 ? clamp(Math.floor(viz.playPos) < total ? Math.floor(viz.playPos) : total - 1, 0, total - 1) : -1);
      const activeSeg = idx >= 0 ? segs[idx] : null;
      const isGcodeMode = viz.simSource === 'gcode' || viz.simSource === 'compare';
      const activeGcodeLine = isGcodeMode && idx >= 0 && typeof viz._resolveActiveGcodeLine === 'function'
        ? viz._resolveActiveGcodeLine(setup, idx)
        : (activeSeg?.gcode_line ?? null);
      const activeGcodeBlock = activeGcodeLine && typeof viz._lookupGcodeLine === 'function'
        ? String(viz._lookupGcodeLine(setup, activeGcodeLine) || '').trim() || null
        : null;
      const isMill5 = Boolean(setup?.mill5) || viz.simulation?.flavor === 'mill_5axis' || viz.simulation?.flavor === 'mill_turn';
      const isLathe = viz.simulation?.flavor === 'lathe';
      const effectiveRenderMode = isLathe
        ? (viz.latheView || '2d')
        : isMill5
          ? (viz.mill5Mode === 'cad' && !setup?.mill5?.cad ? `voxel_${viz.resolution || 'high'}` : viz.mill5Mode)
          : (viz.renderMode === 'cad' && !setup?.mill?.cad ? (viz.resolution === 'ultra' ? 'voxel_ultra' : 'voxel_high') : viz.renderMode);
      const { legendVisible, legendItems } = getVisibleLegendItems(viz);
      const checkpoints = findCheckpoints(viz, setup);
      const swaps = findClampSwapSegments(setup);
      const compareHm = viz.simSource === 'compare' && typeof viz._getCompareHeatmapData === 'function'
        ? viz._getCompareHeatmapData(setup)
        : null;

      return {
        available: Boolean(viz.simulation),
        flavor: viz.simulation?.flavor || null,
        sourceMode: viz.simSource || 'plan',
        hasGcodeSimulation: Boolean(viz.gcodeSimulation),
        setupIndex: setup?.setup_index ?? null,
        setupCount: viz.simulation?.setups?.length || 0,
        playPos: viz.playPos ?? 0,
        totalSegments: total,
        progress: total > 0 ? Number(clamp(viz.playPos / total, 0, 1).toFixed(4)) : 0,
        playing: Boolean(viz.playing),
        activeSegmentIndex: idx,
        activeSegment: activeSeg
          ? {
              setupIndex: activeSeg.setup_index,
              stepIndex: activeSeg.step_index,
              stepTitle: activeSeg.step_title,
              opKind: activeSeg.op_kind,
              kind: activeSeg.kind,
              toolName: activeSeg.tool_name,
              gcodeLine: activeSeg.gcode_line ?? null,
              activeGCode: activeSeg.active_g_code ?? null,
              workOffset: activeSeg.work_offset ?? null,
              feedMmMin: activeSeg.feed_mm_min ?? null,
              spindleRpm: activeSeg.spindle_rpm ?? null,
              retractMode: activeSeg.retract_mode ?? null,
              from: activeSeg.from,
              to: activeSeg.to,
              collision: Boolean(activeSeg.collision),
              checkpoint: activeSeg.checkpoint
                ? { kind: activeSeg.checkpoint.kind, title: activeSeg.checkpoint.title }
                : null,
            }
          : null,
        activeGcodeLine,
        activeGcodeBlock,
        cncModals: viz._lastCncModalsSnapshot || null,
        compareHeatmap: compareHm
          ? {
              available: true,
              active: Boolean(viz.showCompareHeatmap),
              toleranceMm: compareHm.tol,
              inTolPct: Number(compareHm.inTolPct.toFixed(1)),
              excessPct: Number(compareHm.excessPct.toFixed(1)),
              overcutPct: Number(compareHm.overcutPct.toFixed(1)),
              maxExcessMm: Number(compareHm.maxExcessMm.toFixed(3)),
              maxOvercutMm: Number(compareHm.maxOvercutMm.toFixed(3)),
            }
          : { available: false, active: false },
        activeClamps: getActiveClamps(viz, setup),
        stageCount: swaps.length + 1,
        checkpoints,
        toggles: {
          toolpaths: Boolean(viz.showToolpaths),
          rapids: Boolean(viz.showRapids),
          fixtures: Boolean(viz.showFixtures),
          stock: Boolean(viz.showStockGhost),
          datums: Boolean(viz.showDatums),
          measure: Boolean(viz.showMeasure),
          profiles: Boolean(viz.showProfiles),
          diagnostics: Boolean(viz.showDiagnostics),
          autoPause: Boolean(viz.autoPause),
          cncModals: Boolean(viz.showCncModals),
          compareHeatmap: Boolean(viz.showCompareHeatmap),
        },
        measurement: viz._measure?.getState?.() || null,
        renderMode: effectiveRenderMode,
        camera: {
          yaw: viz.yaw,
          pitch: viz.pitch,
          zoom: isLathe && viz.latheView !== '3d' ? viz.latheZoom : viz.millZoom,
          panX: isLathe && viz.latheView !== '3d' ? viz.lathePanX : viz.millPanX,
          panY: isLathe && viz.latheView !== '3d' ? viz.lathePanY : viz.millPanY,
          latheView: viz.latheView,
          mill5View: viz.mill5View,
        },
        legendVisible,
        legendItems,
      };
    },

    setSourceMode(mode) {
      const viz = ensureVizSynced();
      if (!viz) return { ok: false, error: 'Visualizer not initialized' };
      const target = String(mode || '').toLowerCase();
      if (!['plan', 'gcode', 'compare'].includes(target)) {
        return { ok: false, error: `Invalid sourceMode "${mode}" (expected "plan" | "gcode" | "compare")` };
      }
      if (target !== 'plan' && !viz.gcodeSimulation) {
        return { ok: false, error: 'G-Code simulation is not available for the current compile result', sourceMode: viz.simSource };
      }
      viz.setSimSource(target);
      return { ok: true, sourceMode: viz.simSource, state: vizApi.getState() };
    },

    setSetup(setupIndex1Based) {
      const viz = ensureVizSynced();
      if (!viz || !viz.simulation?.setups?.length) {
        return { ok: false, error: 'No simulation loaded' };
      }
      const num = Number(setupIndex1Based);
      const exists = viz.simulation.setups.some((s) => s.setup_index === num);
      if (!exists) {
        return {
          ok: false,
          error: `Setup ${setupIndex1Based} not found`,
          availableSetups: viz.simulation.setups.map((s) => s.setup_index),
        };
      }
      viz.selectSetup(num);
      return { ok: true, setupIndex: num, state: vizApi.getState() };
    },

    seek({ segment, progress, gcodeLine, checkpointIndex, stage } = {}) {
      const viz = ensureVizSynced();
      const setup = viz?._activeSetup?.() || null;
      const segs = setup?.segments || [];
      const total = segs.length;
      if (!viz || !setup || total === 0) {
        return { ok: false, error: 'No simulation segments available to seek' };
      }
      viz.pause();
      let targetPos = viz.playPos;

      if (typeof segment === 'number' && Number.isFinite(segment)) {
        targetPos = clamp(segment, 0, total);
      } else if (typeof progress === 'number' && Number.isFinite(progress)) {
        targetPos = clamp(progress, 0, 1) * total;
      } else if (typeof gcodeLine === 'number' && Number.isFinite(gcodeLine)) {
        const wanted = Math.floor(gcodeLine);
        let segIdx = segs.findIndex((s) => Number(s.gcode_line) === wanted);
        if (segIdx < 0) {
          segIdx = segs.findIndex((s) => Number(s.gcode_line) >= wanted);
        }
        if (segIdx < 0) {
          return {
            ok: false,
            error: `No segment found at or after NC line ${wanted} (ensure sourceMode is "gcode" or "compare")`,
          };
        }
        targetPos = segIdx === total - 1 ? total : segIdx + 0.5;
      } else if (typeof checkpointIndex === 'number' && Number.isFinite(checkpointIndex)) {
        const cps = findCheckpoints(viz, setup);
        const cp = cps[Math.floor(checkpointIndex)];
        if (!cp) {
          return { ok: false, error: `Checkpoint index ${checkpointIndex} out of range (found ${cps.length})` };
        }
        targetPos = clamp(cp.segmentIndex + 0.01, 0, total);
      } else if (typeof stage === 'number' && Number.isFinite(stage)) {
        const swaps = findClampSwapSegments(setup);
        const stageNum = Math.floor(stage);
        const maxStage = swaps.length + 1;
        if (stageNum < 1 || stageNum > maxStage) {
          return { ok: false, error: `Stage ${stageNum} out of range (valid: 1..${maxStage})` };
        }
        if (stageNum <= swaps.length) {
          // End of Stage `stageNum` (immediately before its clamp_swap M00 so that stage's clamps are active)
          const swapIdx = swaps[stageNum - 1];
          targetPos = clamp(Math.max(0, swapIdx - 1) + 0.5, 0, total);
        } else {
          // Final stage complete
          targetPos = total;
        }
        // Mark any strictly earlier checkpoints confirmed so Auto-Pause fixture gating reflects the chosen stage
        for (let k = 0; k < stageNum - 1 && k < swaps.length; k++) {
          viz._confirmedCheckpoints?.add(`${viz.setupIdx}:${swaps[k]}`);
        }
      } else {
        return { ok: false, error: 'Provide one of { segment, progress, gcodeLine, checkpointIndex, stage }' };
      }

      viz.playPos = targetPos;
      if (viz.playPos <= 0.01) {
        viz._confirmedCheckpoints?.clear();
      }
      if (viz.scrubberEl) {
        viz.scrubberEl.value = String(Math.floor(viz.playPos));
      }
      viz._pendingNextSetupIdx = -1;
      viz._dismissedCheckpointSegIdx = -1;
      viz._glFixtureKey = '';
      viz._syncCheckpointPanel?.();
      viz._notifyCurrentStep?.();
      viz.render();
      return { ok: true, playPos: viz.playPos, state: vizApi.getState() };
    },

    confirmCheckpoint({ resume = false } = {}) {
      const viz = ensureVizSynced();
      if (!viz) return { ok: false, error: 'Visualizer not initialized' };
      const hadCheckpoint = viz._pendingNextSetupIdx >= 0 || viz._activeCheckpointSegIdx >= 0;
      if (!hadCheckpoint) {
        // Also check if playPos is sitting directly on a checkpoint segment even when autoPause is off
        const setup = viz._activeSetup?.();
        const idx = typeof viz._activeSegmentIndex === 'function' ? viz._activeSegmentIndex(setup) : -1;
        const cp = idx >= 0 && typeof viz._getSegmentCheckpoint === 'function'
          ? viz._getSegmentCheckpoint(setup, idx)
          : null;
        if (!cp) {
          return { ok: false, confirmed: false, error: 'No active M00 checkpoint to confirm', state: vizApi.getState() };
        }
        viz._activeCheckpointSegIdx = idx;
      }
      viz._confirmActiveCheckpoint();
      if (!resume) {
        viz.pause();
        viz.render();
      }
      return { ok: true, confirmed: true, state: vizApi.getState() };
    },

    setToggles(toggles = {}) {
      const viz = ensureVizSynced();
      if (!viz) return { ok: false, error: 'Visualizer not initialized' };
      const applyBool = (prop, toggleAttr, val) => {
        if (typeof val !== 'boolean') return;
        viz[prop] = val;
        const btn = viz.hostEl?.querySelector(`[data-toggle="${toggleAttr}"]`);
        if (btn) btn.classList.toggle('active', val);
      };
      applyBool('showToolpaths', 'toolpaths', toggles.toolpaths);
      applyBool('showRapids', 'rapids', toggles.rapids);
      applyBool('showFixtures', 'fixtures', toggles.fixtures);
      applyBool('showStockGhost', 'stock', toggles.stock);
      applyBool('showDatums', 'datums', toggles.datums);
      if (typeof toggles.measure === 'boolean') {
        viz.setMeasureActive?.(toggles.measure);
      }
      applyBool('showProfiles', 'profiles', toggles.profiles);
      applyBool('showDiagnostics', 'diagnostics', toggles.diagnostics);
      applyBool('autoPause', 'autopause', toggles.autoPause);

      if (typeof toggles.profiles === 'boolean') {
        if (!viz.showProfiles) {
          viz.hoveredProfileName = null;
          viz._hideDiagTooltip?.();
        }
        viz._syncProfilesChrome?.();
      }
      if (typeof toggles.diagnostics === 'boolean' && !viz.showDiagnostics) {
        viz._hideDiagTooltip?.();
      }
      if (typeof toggles.autoPause === 'boolean') {
        viz._syncCheckpointPanel?.();
      }
      if (typeof toggles.cncModals === 'boolean') {
        viz.setCncModalsOpen?.(toggles.cncModals);
      }
      if (typeof toggles.compareHeatmap === 'boolean') {
        viz.setCompareHeatmap?.(toggles.compareHeatmap);
      }
      viz._syncLegend?.();
      viz.render();

      const { legendVisible, legendItems } = getVisibleLegendItems(viz);
      return {
        ok: true,
        toggles: vizApi.getState().toggles,
        legendVisible,
        legendItems,
      };
    },

    setCncModals(open) {
      const viz = ensureVizSynced();
      if (!viz) return { ok: false, error: 'Visualizer not initialized' };
      viz.setCncModalsOpen?.(Boolean(open));
      const st = vizApi.getState();
      return { ok: true, open: Boolean(viz.showCncModals), cncModals: st.cncModals, state: st };
    },

    setCompareHeatmap(enabled) {
      const viz = ensureVizSynced();
      if (!viz) return { ok: false, error: 'Visualizer not initialized' };
      viz.setCompareHeatmap?.(Boolean(enabled));
      const st = vizApi.getState();
      return {
        ok: true,
        enabled: Boolean(viz.showCompareHeatmap),
        compareHeatmap: st.compareHeatmap,
        legendItems: st.legendItems,
        state: st,
      };
    },

    setCamera({ view, yaw, pitch, zoom, panX, panY, latheView, mill5View } = {}) {
      const viz = ensureVizSynced();
      if (!viz) return { ok: false, error: 'Visualizer not initialized' };

      if (latheView === '2d' || latheView === '3d') {
        viz.latheView = latheView;
        viz._glMeshKey = '';
        viz.latheViewEl?.querySelectorAll('[data-lview]').forEach((b) => {
          b.classList.toggle('active', b.dataset.lview === latheView);
        });
        viz._updateChrome?.();
      }
      if (mill5View === 'machine' || mill5View === 'part') {
        viz.mill5View = mill5View;
        viz._glBaseKey = '';
        viz.mill5ViewEl?.querySelectorAll('[data-m5view]').forEach((b) => {
          b.classList.toggle('active', b.dataset.m5view === mill5View);
        });
        viz._updateChrome?.();
      }
      if (typeof view === 'string' && view) {
        const preset = view === 'reset' ? 'fit' : view.toLowerCase();
        if (['iso', 'top', 'front', 'side', 'fit'].includes(preset)) {
          viz.setCameraPreset(preset, { silent: true });
        }
      }
      const is2DLathe = viz.simulation?.flavor === 'lathe' && viz.latheView !== '3d';
      if (typeof yaw === 'number' && Number.isFinite(yaw)) viz.yaw = yaw;
      if (typeof pitch === 'number' && Number.isFinite(pitch)) viz.pitch = pitch;
      if (typeof zoom === 'number' && Number.isFinite(zoom)) {
        if (is2DLathe) viz.latheZoom = clamp(zoom, 0.25, 10);
        else viz.millZoom = clamp(zoom, 0.25, 10);
      }
      if (typeof panX === 'number' && Number.isFinite(panX)) {
        if (is2DLathe) viz.lathePanX = panX;
        else viz.millPanX = panX;
      }
      if (typeof panY === 'number' && Number.isFinite(panY)) {
        if (is2DLathe) viz.lathePanY = panY;
        else viz.millPanY = panY;
      }
      viz._camAnim = null;
      viz.render();
      return { ok: true, camera: vizApi.getState().camera };
    },

    setRenderMode(mode) {
      const viz = ensureVizSynced();
      if (!viz) return { ok: false, error: 'Visualizer not initialized' };
      const raw = String(mode || '').toLowerCase();
      if (!['cad', 'voxel', 'voxel_standard', 'voxel_high', 'voxel_ultra'].includes(raw)) {
        return {
          ok: false,
          error: `Invalid renderMode "${mode}" (expected "cad" | "voxel" | "voxel_standard" | "voxel_high" | "voxel_ultra")`,
        };
      }
      const res = studio._resolution || 'high';
      const mill3Mode = raw === 'voxel'
        ? (res === 'ultra' ? 'voxel_ultra' : 'voxel_high')
        : raw === 'voxel_standard'
          ? 'voxel_high'
          : raw;
      const mill5Mode = raw === 'voxel' ? `voxel_${res}` : raw;

      viz.renderMode = mill3Mode;
      viz.mill5Mode = mill5Mode;
      if (viz.renderModeEl) viz.renderModeEl.value = mill3Mode;
      if (viz.mill5ModeEl) viz.mill5ModeEl.value = mill5Mode;
      viz._glMeshKey = '';
      viz._updateChrome?.();
      viz.render();
      return { ok: true, renderMode: vizApi.getState().renderMode, state: vizApi.getState() };
    },

    measure(opts = null) {
      const viz = ensureVizSynced();
      if (!viz || !viz._measure) return { ok: false, error: 'Visualizer measure tool not initialized' };
      if (!opts || (opts.from === undefined && opts.to === undefined)) {
        return { ok: true, ...viz._measure.getState() };
      }
      const res = viz._measure.setPoints(opts);
      return { ok: true, ...res };
    },

    clearMeasure() {
      const viz = ensureVizSynced();
      if (!viz || !viz._measure) return { ok: false, error: 'Visualizer measure tool not initialized' };
      viz._measure.clear();
      return { ok: true, ...viz._measure.getState() };
    },
  };

  const api = {
    version,
    viz: vizApi,

    describe() {
      const ready = Boolean(
        studio.editor &&
        studio.visualizer &&
        (studio.online || studio.lastCompile || (studio.examples && studio.examples.length > 0))
      );
      return buildApiDescriptor(version, studio.engineVersion || '0.24.11', ready);
    },

    help() {
      return api.describe();
    },

    getSource() {
      return studio.source || '';
    },

    getLines(start = 1, end) {
      const lines = (studio.source || '').split(/\r?\n/);
      const totalLines = lines.length;
      const s = clamp(Math.floor(Number(start) || 1), 1, Math.max(1, totalLines));
      const e = clamp(
        end === undefined || end === null ? totalLines : Math.floor(Number(end)),
        s,
        Math.max(1, totalLines)
      );
      const slice = [];
      for (let ln = s; ln <= e; ln++) {
        slice.push({ line: ln, text: lines[ln - 1] ?? '' });
      }
      return {
        start: s,
        end: e,
        totalLines,
        lines: slice,
        text: slice.map((x) => x.text).join('\n'),
      };
    },

    async setSource(source, { compile = true, name } = {}) {
      if (typeof source !== 'string') {
        return { ok: false, error: 'source must be a string' };
      }
      const lineCount = source.split(/\r?\n/).length;

      if (name && studio.workspace?.isInitialized) {
        const cleanName = String(name).trim();
        const files = studio.workspace.listFiles() || [];
        const existing = files.find((f) => f.name.toLowerCase() === cleanName.toLowerCase());
        if (existing) {
          await studio.workspace.updateFile(existing.id, { source });
          await studio._activateWorkspaceFile(existing.id, { compile: false });
        } else {
          const created = await studio.workspace.createFile({ name: cleanName, source });
          await studio._activateWorkspaceFile(created.id, { compile: false });
        }
      } else {
        studio.setSource(source, { compile: false });
        const activeFile = studio._getActiveWorkspaceFile?.();
        if (activeFile && studio.workspace?.isInitialized) {
          await studio.workspace.updateFile(activeFile.id, { source });
          studio._saveState = 'saved';
          studio._renderSaveIndicator?.();
        } else if (studio._activeExampleId) {
          studio._exampleDirty = true;
          studio._syncExampleEditBar?.();
        }
      }

      if (compile) {
        await studio.compileNow();
        ensureVizSynced();
      }
      const summary = compile ? buildCompileSummary(studio) : null;
      return {
        ok: true,
        lineCount,
        compiled: Boolean(compile),
        summary,
      };
    },

    async patchSource(edits, { compile = true } = {}) {
      const list = Array.isArray(edits) ? edits : (edits && typeof edits === 'object' ? [edits] : null);
      if (!list || list.length === 0) {
        return { ok: false, applied: 0, totalReplacements: 0, errors: ['edits must be an edit object or non-empty array'], summary: null };
      }

      const original = studio.source || '';
      let staged = original;
      const errors = [];
      let totalReplacements = 0;

      // Atomic validation & staging: never modify editor unless ALL edits match cleanly
      for (let i = 0; i < list.length; i++) {
        const ed = list[i];
        if (!ed || typeof ed.target !== 'string' || ed.target.length === 0) {
          errors.push(`Edit[${i}]: target must be a non-empty string`);
          continue;
        }
        if (typeof ed.replacement !== 'string') {
          errors.push(`Edit[${i}]: replacement must be a string`);
          continue;
        }
        if (!staged.includes(ed.target)) {
          const preview = ed.target.length > 60 ? `${ed.target.slice(0, 60)}…` : ed.target;
          errors.push(`Edit[${i}]: target not found (${JSON.stringify(preview)})`);
          continue;
        }
        if (ed.all) {
          const parts = staged.split(ed.target);
          totalReplacements += parts.length - 1;
          staged = parts.join(ed.replacement);
        } else {
          const idx = staged.indexOf(ed.target);
          staged = staged.slice(0, idx) + ed.replacement + staged.slice(idx + ed.target.length);
          totalReplacements += 1;
        }
      }

      if (errors.length > 0) {
        return {
          ok: false,
          applied: 0,
          totalReplacements: 0,
          errors,
          lineCount: original.split(/\r?\n/).length,
          summary: null,
        };
      }

      const res = await api.setSource(staged, { compile });
      return {
        ok: true,
        applied: list.length,
        totalReplacements,
        errors: [],
        lineCount: res.lineCount,
        summary: res.summary,
      };
    },

    listExamples() {
      return (studio.examples || []).map((ex) => ({
        id: ex.id,
        name: ex.name,
        flavor: ex.flavor,
        description: ex.description || '',
      }));
    },

    async loadExample(idOrName, { compile = true } = {}) {
      const q = String(idOrName || '').trim();
      const qLow = q.toLowerCase();
      const clean = qLow.replace(/\.cnc$/i, '');
      const list = studio.examples || [];
      const ex =
        list.find((e) => e.id === q || e.id.toLowerCase() === qLow || e.id.toLowerCase() === clean) ||
        list.find((e) => e.name.toLowerCase() === qLow) ||
        list.find((e) => e.id.toLowerCase().includes(clean) || e.name.toLowerCase().includes(qLow)) ||
        null;
      if (!ex) {
        return {
          ok: false,
          error: `Example not found: "${idOrName}"`,
          available: list.map((e) => e.id),
        };
      }
      studio.loadExample(ex.id, { compile: false });
      if (compile) {
        await studio.compileNow();
        ensureVizSynced();
      }
      return {
        ok: true,
        id: ex.id,
        name: ex.name,
        flavor: ex.flavor,
        lineCount: (studio.source || '').split(/\r?\n/).length,
        summary: compile ? buildCompileSummary(studio) : null,
      };
    },

    listPrograms() {
      const files = studio.workspace?.isInitialized ? (studio.workspace.listFiles() || []) : [];
      const activeId = studio.workspace?.isInitialized ? (studio.workspace.getActiveTabId() || null) : null;
      return {
        activeId,
        activeExampleId: studio._activeExampleId || null,
        programs: files.map((f) => ({
          id: f.id,
          name: f.name,
          flavor: f.flavor || null,
          controller: f.controller || null,
          updatedAt: f.updatedAt || null,
          isActive: f.id === activeId,
        })),
      };
    },

    async selectProgram(idOrName, { compile = true } = {}) {
      if (!studio.workspace?.isInitialized) {
        return { ok: false, error: 'Workspace is not initialized' };
      }
      const q = String(idOrName || '').trim();
      const qLow = q.toLowerCase();
      const files = studio.workspace.listFiles() || [];
      const file =
        files.find((f) => f.id === q) ||
        files.find((f) => f.name.toLowerCase() === qLow) ||
        files.find((f) => f.name.toLowerCase().includes(qLow)) ||
        null;
      if (!file) {
        return {
          ok: false,
          error: `Program not found: "${idOrName}"`,
          available: files.map((f) => ({ id: f.id, name: f.name })),
        };
      }
      await studio._activateWorkspaceFile(file.id, { compile: false });
      if (compile) {
        await studio.compileNow();
        ensureVizSynced();
      }
      return {
        ok: true,
        id: file.id,
        name: file.name,
        flavor: file.flavor || null,
        summary: compile ? buildCompileSummary(studio) : null,
      };
    },

    async compile(opts = {}) {
      if (opts && typeof opts === 'object') {
        const machine = opts.machine ?? opts.controller;
        if (typeof machine === 'string' && machine.trim()) {
          await api.setMachine(machine, { compile: false });
        }
        const settingKeys = ['optimizeToolChanges', 'resolution', 'datumPickupMode', 'pickupMode'];
        const hasSettings = settingKeys.some((k) => opts[k] !== undefined);
        if (hasSettings) {
          await api.setSettings(opts, { compile: false });
        }
      }
      await studio.compileNow();
      ensureVizSynced();
      return buildCompileSummary(studio);
    },

    getState() {
      const activeFile = studio._getActiveWorkspaceFile?.() || null;
      const activeEx = studio._activeExampleId
        ? (studio.examples || []).find((e) => e.id === studio._activeExampleId) || null
        : null;
      const activeMachine = studio._getActiveMachineProfile?.() || null;
      return {
        ready: Boolean(studio.editor && studio.visualizer),
        compileState: studio._compileState || 'idle',
        backend: studio._backend || 'wasm',
        online: Boolean(studio.online),
        activeProgram: activeFile
          ? { kind: 'workspace', id: activeFile.id, name: activeFile.name, dirty: studio._saveState === 'dirty' }
          : activeEx
            ? { kind: 'example', id: activeEx.id, name: activeEx.name, dirty: Boolean(studio._exampleDirty) }
            : { kind: 'scratch', id: null, name: studio.programCtx?.programName || 'untitled', dirty: false },
        machine: {
          id: activeMachine?.id || studio._getEffectiveController?.() || null,
          name: activeMachine?.name || activeMachine?.model || null,
          flavor: activeMachine?.flavor || studio.programCtx?.flavor || null,
        },
        settings: getSettingsSnapshot(),
        compile: buildCompileSummary(studio),
        viz: vizApi.getState(),
      };
    },

    getDiagnostics({ severity } = {}) {
      const allDiags = Array.isArray(studio._lastDiagnostics) ? studio._lastDiagnostics : [];
      const sevFilter = typeof severity === 'string' ? severity.toLowerCase() : null;
      const diagnostics = sevFilter
        ? allDiags.filter((d) => String(d?.severity || '').toLowerCase() === sevFilter)
        : allDiags;
      const collisions = studio.lastSimulation?.collisions || [];
      const gouges = Array.isArray(studio._lastGouges) ? studio._lastGouges : [];
      const errors = allDiags.filter((d) => d?.severity === 'error').length;
      const warnings = allDiags.filter((d) => d?.severity === 'warning').length;
      return {
        ok: errors === 0 && collisions.length === 0 && gouges.length === 0 && !studio._lastCompileError,
        compileError: studio._lastCompileError || null,
        counts: {
          errors,
          warnings,
          collisions: collisions.length,
          gouges: gouges.length,
        },
        diagnostics,
        collisions,
        gouges,
      };
    },

    getGcode(setupKeyOrIndex) {
      const resolved = resolveGcodeBuffer(studio, setupKeyOrIndex);
      return resolved ? resolved.text : null;
    },

    getGcodeLines(setupKeyOrIndex, startLine = 1, endLine) {
      const resolved = resolveGcodeBuffer(studio, setupKeyOrIndex);
      if (!resolved) return null;
      const all = resolved.text.split(/\r?\n/);
      const totalLines = all.length;
      const s = clamp(Math.floor(Number(startLine) || 1), 1, Math.max(1, totalLines));
      const e = clamp(
        endLine === undefined || endLine === null ? totalLines : Math.floor(Number(endLine)),
        s,
        Math.max(1, totalLines)
      );
      const lines = [];
      for (let ln = s; ln <= e; ln++) {
        lines.push({ line: ln, text: all[ln - 1] ?? '' });
      }
      return {
        programKey: resolved.programKey,
        startLine: s,
        endLine: e,
        totalLines,
        lines,
        text: lines.map((x) => x.text).join('\n'),
      };
    },

    async setMachine(machineId, { compile = true } = {}) {
      const q = String(machineId || '').trim();
      if (!q) return { ok: false, error: 'machineId is required' };
      const machines = Array.isArray(studio.schema?.machines) ? studio.schema.machines : [];
      const qLow = q.toLowerCase();
      const matched =
        machines.find((m) => m.id === q || m.id.toLowerCase() === qLow) ||
        machines.find((m) => (m.name || '').toLowerCase() === qLow || (m.model || '').toLowerCase() === qLow) ||
        null;
      const chosenId = matched ? matched.id : q;

      studio._controller = chosenId;
      if (studio.controllerSelectEl) studio.controllerSelectEl.value = chosenId;
      studio._syncControllerDropdown?.();
      studio._renderMachinePickerButton?.();
      studio._persistActiveFileMeta?.();

      if (compile) {
        await studio.compileNow();
        ensureVizSynced();
      }
      return {
        ok: true,
        machine: chosenId,
        summary: compile ? buildCompileSummary(studio) : null,
      };
    },

    async setSettings(settings = {}, { compile = true } = {}) {
      let needsCompile = false;

      if (typeof settings.optimizeToolChanges === 'boolean') {
        if (studio._optimizeToolChanges !== settings.optimizeToolChanges) {
          studio._optimizeToolChanges = settings.optimizeToolChanges;
          studio._syncOptimizeToggle?.();
          needsCompile = true;
        }
      }
      if (typeof settings.resolution === 'string') {
        const res = settings.resolution.toLowerCase();
        if (['standard', 'high', 'ultra'].includes(res) && studio._resolution !== res) {
          studio._resolution = res;
          studio.visualizer?.setResolution?.(res);
          needsCompile = true;
        }
      }
      const rawPickup = settings.datumPickupMode ?? settings.pickupMode;
      if (typeof rawPickup === 'string') {
        const pm = rawPickup.toLowerCase();
        if (['manual', 'guided_macro', 'probe'].includes(pm) && studio._pickupMode !== pm) {
          studio._pickupMode = pm;
          studio._syncProbeToggle?.();
          needsCompile = true;
        }
      }
      if (settings.theme === 'dark' || settings.theme === 'light') {
        studio._saveTheme?.(settings.theme);
        studio.theme = settings.theme;
      }
      if (['code', 'both', 'visual'].includes(settings.layout)) {
        studio.layout = settings.layout;
      }
      if (['visualize', 'timeline', 'health', 'gcode', 'diagnostics'].includes(settings.rightTab)) {
        studio._switchTab?.(settings.rightTab);
      }

      if (needsCompile) {
        studio._persistActiveFileMeta?.();
      }
      const didCompile = Boolean(needsCompile && compile);
      if (didCompile) {
        await studio.compileNow();
        ensureVizSynced();
      }
      return {
        ok: true,
        settings: getSettingsSnapshot(),
        compiled: didCompile,
        summary: didCompile ? buildCompileSummary(studio) : null,
      };
    },
  };

  return api;
}

let webMcpRegistered = false;

function tryRegisterWebMcp(api) {
  if (webMcpRegistered) return;
  try {
    if (
      typeof navigator === 'undefined' ||
      !navigator.modelContext ||
      typeof navigator.modelContext.registerTool !== 'function'
    ) {
      return;
    }
    const mc = navigator.modelContext;
    const tools = [
      {
        name: 'clearnc_get_state',
        description: 'Get full ClearNC Studio state including active program, machine, compile summary, and 3D visualizer state.',
        inputSchema: { type: 'object', properties: {} },
        execute: async () => api.getState(),
      },
      {
        name: 'clearnc_get_source',
        description: 'Get ClearNC (.cnc) source text or a 1-based line slice.',
        inputSchema: {
          type: 'object',
          properties: {
            start: { type: 'number', description: 'Optional 1-based start line' },
            end: { type: 'number', description: 'Optional 1-based inclusive end line' },
          },
        },
        execute: async (args = {}) =>
          args.start !== undefined || args.end !== undefined
            ? api.getLines(args.start, args.end)
            : { source: api.getSource() },
      },
      {
        name: 'clearnc_patch_source',
        description: 'Atomically validate and patch ClearNC source text and recompile.',
        inputSchema: {
          type: 'object',
          properties: {
            edits: {
              type: 'array',
              items: {
                type: 'object',
                properties: {
                  target: { type: 'string' },
                  replacement: { type: 'string' },
                  all: { type: 'boolean' },
                },
                required: ['target', 'replacement'],
              },
            },
            compile: { type: 'boolean' },
          },
          required: ['edits'],
        },
        execute: async (args = {}) => api.patchSource(args.edits, { compile: args.compile !== false }),
      },
      {
        name: 'clearnc_compile',
        description: 'Compile the current ClearNC program with optional machine/setting overrides.',
        inputSchema: {
          type: 'object',
          properties: {
            machine: { type: 'string' },
            optimizeToolChanges: { type: 'boolean' },
            resolution: { type: 'string', enum: ['standard', 'high', 'ultra'] },
            datumPickupMode: { type: 'string', enum: ['manual', 'guided_macro', 'probe'] },
          },
        },
        execute: async (args = {}) => api.compile(args),
      },
      {
        name: 'clearnc_viz_control',
        description: 'Control ClearNC Studio visualizer source mode, setup, playback seek, toggles, camera, and render mode.',
        inputSchema: {
          type: 'object',
          properties: {
            sourceMode: { type: 'string', enum: ['plan', 'gcode', 'compare'] },
            setup: { type: 'number' },
            seek: { type: 'object' },
            toggles: { type: 'object' },
            camera: { type: 'object' },
            renderMode: { type: 'string' },
            confirmCheckpoint: { type: 'boolean' },
          },
        },
        execute: async (args = {}) => {
          if (args.sourceMode) api.viz.setSourceMode(args.sourceMode);
          if (args.setup !== undefined) api.viz.setSetup(args.setup);
          if (args.toggles) api.viz.setToggles(args.toggles);
          if (args.renderMode) api.viz.setRenderMode(args.renderMode);
          if (args.camera) api.viz.setCamera(args.camera);
          if (args.seek) api.viz.seek(args.seek);
          if (args.confirmCheckpoint) api.viz.confirmCheckpoint();
          return api.viz.getState();
        },
      },
      {
        name: 'clearnc_get_diagnostics',
        description: 'Get compiler diagnostics, simulation collisions, and G-code gouges.',
        inputSchema: {
          type: 'object',
          properties: {
            severity: { type: 'string', enum: ['error', 'warning'] },
          },
        },
        execute: async (args = {}) => api.getDiagnostics(args),
      },
    ];

    for (const tool of tools) {
      mc.registerTool(tool);
    }
    webMcpRegistered = true;
  } catch (_err) {
    /* WebMCP is optional progressive enhancement — ignore cleanly if unavailable or unsupported */
  }
}

export function installClearNCDevApi(studio, options = {}) {
  const api = createClearNCDevApi(studio, options);
  studio.devApi = api;
  if (typeof window !== 'undefined') {
    window.clearncDev = api;
    window.__clearnc = api;
  }
  tryRegisterWebMcp(api);
  return api;
}
