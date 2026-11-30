/**
 * <clearnc-studio mode="edit|view" theme="dark|light" api-base="">
 * Self-contained, framework-free embeddable Web Component for ClearNC editing,
 * live validation/compilation, G-code inspection, and bidirectional step traceability.
 */

import { STUDIO_CSS } from './clearnc-styles.js?v=0.11.0';
import {
  CONTROLLERS_BY_FLAVOR,
  FALLBACK_SCHEMA,
  FALLBACK_EXAMPLES,
  NEW_TEMPLATES,
  normalizeSchema,
} from './clearnc-schema.js?v=0.11.0';
import {
  escapeHtml,
  highlightGcodeLine,
  extractProgramContext,
} from './clearnc-highlighter.js?v=0.11.0';
import { ClearNCEditor } from './clearnc-editor.js?v=0.11.0';
import { ClearNCVisualizer } from './clearnc-visualizer.js?v=0.11.0';
import * as ClearNCWasm from './clearnc-wasm.js?v=0.11.0';

function formatCycleTime(seconds) {
  if (seconds === null || seconds === undefined || Number.isNaN(seconds)) return '—';
  const s = Math.max(0, Math.round(seconds));
  const m = Math.floor(s / 60);
  const rem = s % 60;
  return m > 0 ? `${m}m ${String(rem).padStart(2, '0')}s` : `${rem}s`;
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
    return ['mode', 'theme', 'api-base', 'controller', 'optimize-tools', 'has-probe', 'pickup-mode'];
  }

  constructor() {
    super();
    this.attachShadow({ mode: 'open' });

    this.schema = FALLBACK_SCHEMA;
    this.examples = FALLBACK_EXAMPLES.slice();
    this.online = false;
    this._backend = null; // 'http' | 'wasm' | null

    this._mode = 'edit';
    this._theme = 'dark';
    this._apiBase = '';
    this._controller = '';
    this._optimizeToolChanges = true;
    this._pickupMode = 'manual'; // 'manual' | 'guided_macro' | 'probe'
    this._resolution = 'high';
    this._activeTab = 'timeline';
    this._selectedGcodeSetup = null;
    this._machineDialectFilter = 'all';
    this._pickerPreviewFlavor = null;
    this._machineFocusIndex = -1;

    this.lastValidate = null;
    this.lastCompile = null;
    this.lastSimulation = null;
    this.lastOptimization = null;
    this.selectedTrace = null; // TraceEntry or { setup_index, step_index, source_line, ... }
    this.programCtx = extractProgramContext('');
    this._debounceTimer = null;
    this._reqSeq = 0;

    this._renderShell();
  }

  connectedCallback() {
    this._mode = this.getAttribute('mode') === 'view' ? 'view' : 'edit';
    const savedTheme = !this.hasAttribute('theme') ? this._readSavedTheme() : null;
    this._theme = this.getAttribute('theme') || savedTheme || 'dark';
    this._apiBase = (this.getAttribute('api-base') || '').replace(/\/+$/, '');
    this._controller = this.getAttribute('controller') || '';
    if (this.hasAttribute('optimize-tools')) {
      this._optimizeToolChanges = this.getAttribute('optimize-tools') !== 'false';
    }
    if (this.hasAttribute('pickup-mode')) {
      const pm = this.getAttribute('pickup-mode');
      this._pickupMode = ['manual', 'guided_macro', 'probe'].includes(pm) ? pm : 'manual';
    } else if (this.hasAttribute('has-probe')) {
      this._pickupMode = this.getAttribute('has-probe') === 'true' ? 'probe' : 'manual';
    }

    this._applyModeAndTheme();
    this._syncOptimizeToggle();
    this._syncProbeToggle();
    this._initEditor();
    this._initVisualizer();
    this._initSplitter();
    this._bootstrapFromServer();
  }

  attributeChangedCallback(name, _oldVal, newVal) {
    if (!this.rootEl) return;
    if (name === 'mode') {
      this._mode = newVal === 'view' ? 'view' : 'edit';
      this._applyModeAndTheme();
    } else if (name === 'theme') {
      this._theme = newVal === 'light' ? 'light' : 'dark';
      this._applyModeAndTheme();
    } else if (name === 'api-base') {
      this._apiBase = (newVal || '').replace(/\/+$/, '');
    } else if (name === 'controller') {
      this._controller = newVal || '';
      this._syncControllerDropdown();
    } else if (name === 'optimize-tools') {
      this._optimizeToolChanges = newVal !== 'false';
      this._syncOptimizeToggle();
      this.compileNow();
    } else if (name === 'pickup-mode') {
      const next = ['manual', 'guided_macro', 'probe'].includes(newVal) ? newVal : 'manual';
      if (next !== this._pickupMode) {
        this._pickupMode = next;
        this._syncProbeToggle();
        this.compileNow();
      }
    } else if (name === 'has-probe') {
      const next = newVal === 'true' ? 'probe' : 'manual';
      if (next !== this._pickupMode) {
        this._pickupMode = next;
        this._syncProbeToggle();
        this.compileNow();
      }
    }
  }

  /* ===== PUBLIC EMBEDDER JS API ===== */
  get pickupMode() {
    return this._pickupMode;
  }
  set pickupMode(val) {
    const next = ['manual', 'guided_macro', 'probe'].includes(val) ? val : 'manual';
    if (next === this._pickupMode) return;
    this._pickupMode = next;
    this._syncProbeToggle();
    this.compileNow();
  }
  get hasProbe() {
    return this._pickupMode === 'probe';
  }
  set hasProbe(val) {
    this.pickupMode = val ? 'probe' : 'manual';
  }
  get optimizeToolChanges() {
    return this._optimizeToolChanges;
  }
  set optimizeToolChanges(val) {
    const next = Boolean(val);
    if (next === this._optimizeToolChanges) return;
    this._optimizeToolChanges = next;
    this._syncOptimizeToggle();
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

  setSource(text, { compile = true } = {}) {
    if (!this.editor) return;
    this.editor.setValue(text, { silent: true });
    this.programCtx = extractProgramContext(text);
    this.selectedTrace = null;
    this.editor.setHighlightRange(null);
    this._updateProgramHeader();
    this._syncControllerDropdown();
    this._renderTimeline();
    if (compile) this.compileNow();
  }

  loadExample(id) {
    const ex = this.examples.find((e) => e.id === id);
    if (!ex) return;
    this.exampleSelectEl.value = ex.id;
    this.setSource(ex.source, { compile: true });
  }

  async compileNow() {
    const seq = ++this._reqSeq;
    const source = this.source;
    const controller = this._getEffectiveController();

    this._setStatus('Checking...', 'is-warn');

    try {
      let valJson = null;
      let compJson = null;
      let sim = null;
      let opt = null;

      if (this._backend === 'wasm') {
        valJson = await ClearNCWasm.validate({ source });
        compJson = await ClearNCWasm.compile({
          source,
          controller: controller || null,
          optimize_tool_changes: this._optimizeToolChanges,
          resolution: this._resolution,
          pickup_mode: this._pickupMode,
          has_probe: this._pickupMode === 'probe',
        });
        if (seq !== this._reqSeq) return;
        sim = compJson?.simulation || null;
        opt = compJson?.optimization || null;
        if (!sim && source.trim()) {
          try {
            const simJson = await ClearNCWasm.simulate({
              source,
              optimize_tool_changes: this._optimizeToolChanges,
              resolution: this._resolution,
              pickup_mode: this._pickupMode,
              has_probe: this._pickupMode === 'probe',
            });
            sim = simJson?.simulation || null;
            if (!opt && simJson?.optimization) opt = simJson.optimization;
          } catch (_e) { /* ignore optional simulate error */ }
        }
      } else {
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
              optimize_tool_changes: this._optimizeToolChanges,
              resolution: this._resolution,
              pickup_mode: this._pickupMode,
              has_probe: this._pickupMode === 'probe',
            }),
          }),
        ]);

        if (seq !== this._reqSeq) return; // stale response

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
                resolution: this._resolution,
                pickup_mode: this._pickupMode,
                has_probe: this._pickupMode === 'probe',
              }),
            });
            if (simRes.ok) {
              const simJson = await simRes.json();
              sim = simJson?.simulation || null;
              if (!opt && simJson?.optimization) opt = simJson.optimization;
            }
          } catch (_e) { /* optional endpoint fallback */ }
        }
      }

      if (seq !== this._reqSeq) return;
      this.online = true;
      this.lastValidate = valJson;
      this.lastCompile = compJson;
      this.lastSimulation = sim;
      this.lastOptimization = opt;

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

      this.editor.setDiagnostics(diags);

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

      // Ensure selected G-code setup key is valid
      if (compJson?.gcode && typeof compJson.gcode === 'object') {
        const keys = Object.keys(compJson.gcode);
        if (!this._selectedGcodeSetup || !keys.includes(this._selectedGcodeSetup)) {
          this._selectedGcodeSetup = keys[0] || null;
        }
      } else {
        this._selectedGcodeSetup = null;
      }

      this._updateProgramHeader();
      this._updateVisualizeBadge(sim, gougeCount);
      this._renderOptimizationBanner(opt);
      if (this.visualizer) {
        this.visualizer.setSimulation(sim, { gouges });
      }
      this._renderTimeline();
      this._renderGcode();
      this._renderDiagnostics(diags);

      this.dispatchEvent(
        new CustomEvent('clearnc-compile', {
          detail: { validate: valJson, compile: compJson },
          bubbles: true,
          composed: true,
        })
      );
    } catch (_err) {
      if (seq !== this._reqSeq) return;
      this.online = false;
      this._setStatus('Offline Mode', '');
      this._renderOptimizationBanner(null);
      this._renderTimeline();
      this._renderGcode();
      this._renderDiagnostics([]);
    }
  }

  /* ===== DOM & SHELL ===== */

  _renderShell() {
    this.shadowRoot.innerHTML = `
      <style>${STUDIO_CSS}</style>
      <div class="studio-root" data-theme="dark" data-mode="edit">
        <header class="toolbar">
          <div class="toolbar-group">
            <a class="btn btn-docs" href="./index.html" title="Back to ClearNC Documentation &amp; Tutorial"><svg class="icon-left" width="14" height="14" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M6.7 12.3 2.9 8.5 15 8.5 15 7.5 2.9 7.5 6.7 3.7 6 3 1 8 6 13z"/></svg><span>Docs &amp; Tutorial</span></a>
            <div class="brand">
              <span>ClearNC</span>
              <span class="brand-sub">Studio</span>
              <a class="version-pill" href="./changelog.html" title="ClearNC v0.11.0 Release Notes">v0.11.0</a>
            </div>
            <span class="flavor-badge" data-flavor="mill_3axis">3-AXIS MILL</span>

            <select class="ctrl-select" data-el="examples" aria-label="Load Example">
              <option value="">Examples…</option>
            </select>
            <button type="button" class="btn btn-tpl" data-action="new-mill" title="Start a new 3-Axis Milling template">+ New 3-Axis</button>
            <button type="button" class="btn btn-tpl" data-action="new-mill5" title="Start a new 5-Axis Milling template">+ New 5-Axis</button>
            <button type="button" class="btn btn-tpl" data-action="new-lathe" title="Start a new Lathe template">+ New Lathe</button>
            <button type="button" class="btn btn-tpl" data-action="new-millturn" title="Start a new Mazak INTEGREX Mill-Turn template">+ New Mill-Turn</button>
          </div>

          <div class="toolbar-group">
            <div class="machine-picker" data-el="machine-picker">
              <select class="machine-picker-native" data-el="controller" aria-label="Target CNC Controller" tabindex="-1"></select>
              <button type="button" class="machine-picker-btn" data-el="machine-picker-btn" aria-haspopup="listbox" aria-expanded="false" title="Select target CNC machine &amp; controller">
                <span class="machine-picker-label" data-el="machine-picker-label">Mitsubishi M80</span>
                <span class="cert-pill" data-el="machine-picker-cert" data-tier="controller_verified">Controller-Verified</span>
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
                  <span><kbd class="kbd">&uarr;</kbd><kbd class="kbd">&darr;</kbd> navigate</span>
                  <span><kbd class="kbd">Enter</kbd> select</span>
                  <span><kbd class="kbd">Esc</kbd> close</span>
                </div>
              </div>
            </div>

            <div class="segmented" role="group" aria-label="Tool-Change Order">
              <button type="button" data-opt-btn="batched" class="active" title="Dependency-safe tool batching to minimize tool changes">Batch Tools</button>
              <button type="button" data-opt-btn="strict" title="Keep exact feature-by-feature step order">Strict Order</button>
            </div>

            <div class="segmented" data-el="probe-toggle" role="group" aria-label="Multi-Setup Datum Pickup Mode">
              <button type="button" data-probe-btn="manual" class="active" title="Emit M00 manual operator datum pickup checklist">Manual</button>
              <button type="button" data-probe-btn="guided_macro" title="Emit Mitsubishi M80 / Fanuc #3006 guided jog &amp; #5021-#5023 -&gt; G10 L2 capture macros">Guided Macro</button>
              <button type="button" data-probe-btn="probe" title="Emit automated 3D touch-probe macro cycles (G65 P9814/P9811)">With Probe</button>
            </div>

            <div class="segmented" role="group" aria-label="Studio Mode">
              <button type="button" data-mode-btn="edit" class="active">Edit</button>
              <button type="button" data-mode-btn="view">View</button>
            </div>

            <button type="button" class="btn btn-icon" data-action="theme" title="Switch to light theme" aria-label="Switch to light theme"><svg class="icon-sun" width="16" height="16" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M7.5 1H8.5V3.5H7.5z"/><path d="M10.8 3.4H13.3V4.4H10.8z" transform="rotate(-45 12.041 3.923)"/><path d="M12.5 7.5H15V8.5H12.5z"/><path d="M11.6 10.8H12.6V13.3H11.6z" transform="rotate(-45 12.075 12.04)"/><path d="M7.5 12.5H8.5V15H7.5z"/><path d="M2.7 11.6H5.2V12.6H2.7z" transform="rotate(-45 3.96 12.078)"/><path d="M1 7.5H3.5V8.5H1z"/><path d="M3.4 2.7H4.4V5.2H3.4z" transform="rotate(-45 3.925 3.961)"/><path d="M8,6c1.1,0,2,0.9,2,2s-0.9,2-2,2S6,9.1,6,8S6.9,6,8,6 M8,5C6.3,5,5,6.3,5,8s1.3,3,3,3s3-1.3,3-3S9.7,5,8,5z"/></svg><svg class="icon-moon" width="16" height="16" viewBox="0 0 16 16" fill="currentColor" aria-hidden="true"><path d="M7.2,2.3c-1,4.4,1.7,8.7,6.1,9.8c0.1,0,0.1,0,0.2,0c-1.1,1.2-2.7,1.8-4.3,1.8c-0.1,0-0.2,0-0.2,0C5.6,13.8,3,11,3.2,7.7 C3.2,5.3,4.8,3.1,7.2,2.3 M8,1L8,1C4.1,1.6,1.5,5.3,2.1,9.1c0.6,3.3,3.4,5.8,6.8,5.9c0.1,0,0.2,0,0.3,0c2.3,0,4.4-1.1,5.8-3 c0.2-0.2,0.1-0.6-0.1-0.7c-0.1-0.1-0.2-0.1-0.3-0.1c-3.9-0.3-6.7-3.8-6.4-7.6C8.3,3,8.4,2.4,8.6,1.8c0.1-0.3,0-0.6-0.3-0.7 C8.1,1,8.1,1,8,1z"/></svg></button>
            <button type="button" class="btn" data-action="download-cnc" title="Download ClearNC source (.cnc)">.cnc</button>
            <span class="status-pill" data-el="status"><span class="dot"></span><span class="status-text">Ready</span></span>
          </div>
        </header>

        <div class="workspace">
          <section class="pane-left">
            <div class="viewer-banner" data-el="viewer-banner">
              <div>
                <div class="viewer-title" data-el="viewer-title">Program</div>
              </div>
              <div class="viewer-meta" data-el="viewer-meta"></div>
            </div>
            <div class="editor-mount" style="flex:1;display:flex;min-height:0;"></div>
          </section>

          <div class="splitter" title="Drag to resize panes"></div>

          <aside class="pane-right">
            <div class="panel-tabs">
              <div class="tab-list" role="tablist">
                <button type="button" class="tab-btn" role="tab" data-tab="visualize">
                  Visualize <span class="tab-badge is-clean" data-badge="visualize">OK</span>
                </button>
                <button type="button" class="tab-btn active" role="tab" data-tab="timeline">
                  Steps Timeline <span class="tab-badge" data-badge="timeline">0</span>
                </button>
                <button type="button" class="tab-btn" role="tab" data-tab="gcode">
                  Compiled G-Code <span class="tab-badge" data-badge="gcode">—</span>
                </button>
                <button type="button" class="tab-btn" role="tab" data-tab="diagnostics">
                  Diagnostics <span class="tab-badge is-clean" data-badge="diagnostics">0</span>
                </button>
              </div>
            </div>

            <div class="opt-bar" data-el="opt-bar" style="display:none;">
              <span class="opt-pill" data-el="opt-pill"></span>
              <span class="opt-meta" data-el="opt-meta"></span>
            </div>

            <div class="panel-body">
              <div class="tab-pane" data-pane="visualize" style="overflow:hidden;">
                <div class="viz-mount" style="flex:1;display:flex;min-height:0;"></div>
              </div>

              <div class="tab-pane active" data-pane="timeline">
                <div class="kpi-strip" data-el="kpi-strip">
                  <div class="kpi-card"><div class="kpi-label">Est. Cycle</div><div class="kpi-value" data-kpi="cycle">—</div></div>
                  <div class="kpi-card"><div class="kpi-label">Setups</div><div class="kpi-value" data-kpi="setups">0</div></div>
                  <div class="kpi-card"><div class="kpi-label">Steps</div><div class="kpi-value" data-kpi="steps">0</div></div>
                  <div class="kpi-card"><div class="kpi-label">Tools</div><div class="kpi-value" data-kpi="tools">0</div></div>
                </div>
                <div class="timeline-list" data-el="timeline-list"></div>
              </div>

              <div class="tab-pane" data-pane="gcode">
                <div class="gcode-toolbar">
                  <div class="setup-switcher" data-el="setup-switcher"></div>
                  <div style="display:flex;gap:6px;">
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
              </div>

              <div class="tab-pane" data-pane="diagnostics">
                <div class="diag-list" data-el="diag-list"></div>
              </div>
            </div>
          </aside>
        </div>
      </div>
    `;

    const q = (sel) => this.shadowRoot.querySelector(sel);
    this.rootEl = q('.studio-root');
    this.flavorBadgeEl = q('.flavor-badge');
    this.exampleSelectEl = q('[data-el="examples"]');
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
    this.probeToggleEl = q('[data-el="probe-toggle"]');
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
    this.setupSwitcherEl = q('[data-el="setup-switcher"]');
    this.gcVerifyBannerEl = q('[data-el="gc-verify-banner"]');
    this.gcodeViewerEl = q('[data-el="gcode-viewer"]');
    this.traceBannerEl = q('[data-el="trace-banner"]');
    this.traceBannerTextEl = q('[data-el="trace-banner-text"]');
    this.diagListEl = q('[data-el="diag-list"]');
    this.paneLeftEl = q('.pane-left');
    this.paneRightEl = q('.pane-right');
    this.splitterEl = q('.splitter');

    this._bindShellEvents();
  }

  _bindShellEvents() {
    const sr = this.shadowRoot;

    // Example dropdown
    this.exampleSelectEl.addEventListener('change', () => {
      const id = this.exampleSelectEl.value;
      if (id) this.loadExample(id);
    });

    // New templates
    sr.querySelector('[data-action="new-mill"]').addEventListener('click', () => {
      this.exampleSelectEl.value = '';
      this.setSource(NEW_TEMPLATES.mill_3axis, { compile: true });
    });
    sr.querySelector('[data-action="new-mill5"]').addEventListener('click', () => {
      this.exampleSelectEl.value = '';
      this.setSource(NEW_TEMPLATES.mill_5axis, { compile: true });
    });
    sr.querySelector('[data-action="new-lathe"]').addEventListener('click', () => {
      this.exampleSelectEl.value = '';
      this.setSource(NEW_TEMPLATES.lathe, { compile: true });
    });
    sr.querySelector('[data-action="new-millturn"]').addEventListener('click', () => {
      this.exampleSelectEl.value = '';
      this.setSource(NEW_TEMPLATES.mill_turn, { compile: true });
    });

    // Controller selector (hidden native select + grouped searchable Machine Picker)
    this.controllerSelectEl.addEventListener('change', () => {
      this._controller = this.controllerSelectEl.value;
      this._renderMachinePickerButton();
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
          const items = this.machinePopoverListEl.querySelectorAll('.machine-item');
          const target = items[this._machineFocusIndex] || items[0];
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
    });
    document.addEventListener('click', (e) => {
      if (!this.contains(e.target) && this.machinePickerEl.classList.contains('is-open')) {
        this._setMachinePickerOpen(false);
      }
    });

    // Tool-Change Optimizer toggle (Batch Tools vs Strict Order)
    sr.querySelectorAll('[data-opt-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.optimizeToolChanges = btn.dataset.optBtn === 'batched';
      });
    });

    // Multi-Setup Datum Pickup toggle (Manual vs Guided Macro vs With Probe)
    sr.querySelectorAll('[data-probe-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.pickupMode = btn.dataset.probeBtn;
      });
    });

    // Edit / Viewer mode toggle
    sr.querySelectorAll('[data-mode-btn]').forEach((btn) => {
      btn.addEventListener('click', () => {
        this.mode = btn.dataset.modeBtn;
      });
    });

    // Theme toggle
    this.themeBtnEl.addEventListener('click', () => {
      const next = this._theme === 'dark' ? 'light' : 'dark';
      this._saveTheme(next);
      this.theme = next;
    });

    // Download .cnc
    sr.querySelector('[data-action="download-cnc"]').addEventListener('click', () => {
      const name = (this.programCtx.programName || 'program').replace(/[^A-Za-z0-9_-]/g, '_');
      this._downloadText(`${name}.cnc`, this.source);
    });

    // Copy & Download G-code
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
      const nc = this._getActiveGcodeString();
      if (!nc) return;
      const base = (this.programCtx.programName || 'program').replace(/[^A-Za-z0-9_-]/g, '_');
      const suffix = this._selectedGcodeSetup ? `_${this._selectedGcodeSetup}` : '';
      const ext = this._getActiveFileExtension();
      this._downloadText(`${base}${suffix}${ext}`, nc);
    });

    // Clear trace
    sr.querySelector('[data-action="clear-trace"]').addEventListener('click', () => {
      this._clearTraceSelection();
    });

    // Status pill clicks straight to Diagnostics tab
    this.statusPillEl.style.cursor = 'pointer';
    this.statusPillEl.title = 'Click to view safety diagnostics';
    this.statusPillEl.addEventListener('click', () => {
      this._switchTab('diagnostics');
    });

    // Tabs
    sr.querySelectorAll('.tab-btn').forEach((btn) => {
      btn.addEventListener('click', () => this._switchTab(btn.dataset.tab));
    });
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
    });
  }

  _initVisualizer() {
    this.visualizer = new ClearNCVisualizer(this.vizMountEl, {
      theme: this._theme,
      resolution: this._resolution,
      onResolutionChange: (res) => {
        this._resolution = res;
        this.compileNow();
      },
      onStepActive: ({ setup_index, step_index, source_line }) => {
        // 3-way sync: playback highlights active ClearNC step & compiled G-code range
        const entries = this.lastCompile?.source_map?.entries || [];
        const trace = entries.find(
          (e) => e.setup_index === setup_index && e.step_index === step_index
        );
        this.selectedTrace = trace || {
          setup_index,
          step_index,
          source_line,
          gcode_start_line: null,
          gcode_end_line: null,
        };
        const range = this._findClearNCStepRange(setup_index, step_index, source_line);
        this.editor.setHighlightRange(range);
        if (this.lastCompile?.gcode && typeof this.lastCompile.gcode === 'object') {
          const sk = `setup_${setup_index}`;
          if (Object.prototype.hasOwnProperty.call(this.lastCompile.gcode, sk)) {
            this._selectedGcodeSetup = sk;
          }
        }
        this._renderTimeline();
        this._renderGcode();
      },
      onCollisionClick: (collision) => {
        if (collision?.source_line > 0) {
          this.editor.scrollToLine(collision.source_line, {
            focus: this._mode === 'edit',
            col: 1,
          });
        }
      },
      onGougeClick: (gouge) => {
        if (gouge?.gcode_line > 0) {
          this._jumpToGcodeIssue(gouge.program_key || 'main', gouge.gcode_line);
        }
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
      this.optMetaEl.textContent = 'Original feature-by-feature order';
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

  _initSplitter() {
    let dragging = false;
    const ws = this.shadowRoot.querySelector('.workspace');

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

  async _bootstrapFromServer() {
    const explicitApiBase = this.hasAttribute('api-base') && this._apiBase.length > 0;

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

    this._populateExamplesDropdown();

    // Load initial source if embedder hasn't already set one
    if (!this.source.trim()) {
      let requestedId = null;
      try {
        requestedId = new URLSearchParams(window.location.search).get('example');
      } catch (_e) { /* ignore malformed URL */ }

      let preferred = null;
      if (requestedId) {
        const cleanReq = requestedId.trim().replace(/\.cnc$/i, '');
        preferred =
          this.examples.find((e) => e.id === requestedId || e.id === cleanReq || e.id.replace(/\.cnc$/i, '') === cleanReq) ||
          this.examples.find((e) => e.id.includes(cleanReq)) ||
          null;
      }
      if (!preferred) {
        preferred =
          this.examples.find((e) => e.id.includes('sensor_bracket')) || this.examples[0];
      }
      if (preferred) {
        this.loadExample(preferred.id);
      } else {
        this.setSource(NEW_TEMPLATES.mill_3axis, { compile: true });
      }
    } else {
      this._syncControllerDropdown();
      this.compileNow();
    }
  }

  _populateExamplesDropdown() {
    const sel = this.exampleSelectEl;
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
    this.themeBtnEl.title = themeLabel;
    this.themeBtnEl.setAttribute('aria-label', themeLabel);

    this.shadowRoot.querySelectorAll('[data-mode-btn]').forEach((btn) => {
      btn.classList.toggle('active', btn.dataset.modeBtn === this._mode);
    });

    // Hide author-only template buttons in View mode for clean HMI presentation
    const hideInView = this._mode === 'view';
    this.shadowRoot.querySelector('[data-action="new-mill"]').style.display = hideInView ? 'none' : '';
    this.shadowRoot.querySelector('[data-action="new-mill5"]').style.display = hideInView ? 'none' : '';
    this.shadowRoot.querySelector('[data-action="new-lathe"]').style.display = hideInView ? 'none' : '';
    this.shadowRoot.querySelector('[data-action="new-millturn"]').style.display = hideInView ? 'none' : '';

    if (this.editor) {
      this.editor.setMode(this._mode);
    }
    if (this.visualizer) {
      this.visualizer.setTheme(this._theme);
    }
    // Make Visualize the primary right-pane tab in Read-Only Viewer (HMI) mode
    if (this._mode === 'view') {
      this._switchTab('visualize');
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
    if (hay.includes('okuma')) return 'okuma';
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
    this.downloadGcodeBtnEl.textContent = `Download ${ext}`;
    this.downloadGcodeBtnEl.title = `Download compiled G-code (${ext})`;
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
      case 'hmc_4axis_b':
        return '4-Ax HMC (B)';
      case 'trunnion_ac_turn':
        return `AC Trunnion+Turn${fmtLim('A', kin.a_limits_deg)}`;
      default:
        return null;
    }
  }

  _setMachinePickerOpen(open) {
    this.machinePickerEl.classList.toggle('is-open', open);
    this.machinePickerBtnEl.setAttribute('aria-expanded', open ? 'true' : 'false');
    if (open) {
      this._machineDialectFilter = 'all';
      this._pickerPreviewFlavor = null;
      this._machineFocusIndex = -1;
      this.machineSearchEl.value = '';
      // Avoid clipping off the left edge when toolbar wraps on narrower viewports
      const rect = this.machinePickerEl.getBoundingClientRect();
      const popWidth = Math.min(460, window.innerWidth - 24);
      const clipsLeft = rect.right - popWidth < 12;
      this.machinePopoverEl.classList.toggle('align-left', clipsLeft);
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
      this._setMachinePickerOpen(false);
      this.compileNow();
      return;
    }
    // Cross-flavor catalog selection: safely load a matching flavor example/template on the chosen machine
    this._setMachinePickerOpen(false);
    this._controller = id;
    const matchEx = this.examples.find((ex) => ex.flavor === targetFlavor);
    if (matchEx) {
      this.exampleSelectEl.value = matchEx.id;
      this.setSource(matchEx.source, { compile: true });
    } else {
      this.exampleSelectEl.value = '';
      this.setSource(NEW_TEMPLATES[targetFlavor] || NEW_TEMPLATES.mill_3axis, { compile: true });
    }
  }

  _renderMachinePickerButton() {
    const active = this._getActiveMachineProfile();
    if (!active) return;
    this.machinePickerLabelEl.textContent = active.name || active.model || active.id;
    const tier = active.certification || 'spec_verified';
    this.machinePickerCertEl.dataset.tier = tier;
    this.machinePickerCertEl.textContent =
      tier === 'controller_verified'
        ? 'Ctrl-Verified'
        : tier === 'shop_floor_proven'
          ? 'Shop-Proven'
          : 'Spec-Verified';
    this.machinePickerBtnEl.title = `${active.manufacturer} ${active.model} (${active.controller_display || active.id}) · ${active.certification_label || 'Verified'}`;
    this._syncDownloadGcodeButton();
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
        const extBadge = ext !== '.nc' ? `<span class="machine-ext-pill">${escapeHtml(ext)}</span>` : '';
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
    this._debounceTimer = setTimeout(() => this.compileNow(), 280);
  }

  _setStatus(text, cls) {
    this.statusTextEl.textContent = text;
    this.statusPillEl.className = `status-pill ${cls || ''}`.trim();
  }

  _switchTab(tabName) {
    this._activeTab = tabName;
    this.shadowRoot.querySelectorAll('.tab-btn').forEach((b) => {
      b.classList.toggle('active', b.dataset.tab === tabName);
    });
    this.shadowRoot.querySelectorAll('.tab-pane').forEach((p) => {
      p.classList.toggle('active', p.dataset.pane === tabName);
    });
    if (tabName === 'visualize' && this.visualizer) {
      requestAnimationFrame(() => this.visualizer.resize());
    }
  }

  /* ===== STEPS TIMELINE & BIDIRECTIONAL TRACEABILITY ===== */

  _renderTimeline() {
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
        '<div class="empty-state">No setups parsed yet. Add a <code>setup "Op 1" { ... }</code> block to see the step timeline.</div>';
      return;
    }

    this.timelineListEl.innerHTML = setups
      .map((su, sIdx) => {
        const setupIndex = su.index || sIdx + 1;
        const mSetup = motionSetups.find((m) => m.index === setupIndex);
        const workOffset = mSetup?.work_offset || `G${53 + setupIndex}`;
        const orient = su.orientation || mSetup?.orientation || '';

        const stepsHtml = (su.steps || [])
          .map((st, stIdx) => {
            const stepIndex = st.index || stIdx + 1;
            // Find all matching source_map trace spans (a tool-batched step may span multiple blocks)
            const matchingTraces = entries.filter(
              (e) =>
                e.setup_index === setupIndex &&
                (e.step_index === stepIndex || e.step_title === st.title)
            );
            const trace = matchingTraces[0] || null;
            const tools = Array.from(
              new Set(
                matchingTraces.length > 0
                  ? matchingTraces.flatMap((t) => t.tools || [])
                  : (st.ops || []).map((o) => o.tool).filter(Boolean)
              )
            );
            const isSelected =
              this.selectedTrace &&
              this.selectedTrace.setup_index === setupIndex &&
              this.selectedTrace.step_index === stepIndex;

            const ncBadge =
              matchingTraces.length > 1
                ? `<span class="trace-link nc-range">NC L${trace.gcode_start_line}–L${trace.gcode_end_line} (+${matchingTraces.length - 1} batched)</span>`
                : trace
                  ? `<span class="trace-link nc-range">NC L${trace.gcode_start_line}–L${trace.gcode_end_line}</span>`
                  : '';
            const srcLine = trace?.source_line || st.line || 0;

            return `
              <div class="step-card ${isSelected ? 'selected' : ''}"
                   data-setup-idx="${setupIndex}"
                   data-step-idx="${stepIndex}"
                   data-source-line="${srcLine}">
                <div class="step-card-top">
                  <span class="step-num">S${setupIndex}.${stepIndex}</span>
                  <span class="step-name">${escapeHtml(st.title)}</span>
                </div>
                <div class="step-card-meta">
                  <div class="tool-pills">
                    ${tools.map((t) => `<span class="tool-pill">${escapeHtml(t)}</span>`).join('')}
                  </div>
                  <div class="trace-badges">
                    ${srcLine ? `<span class="trace-link">CNC L${srcLine}</span>` : ''}
                    ${ncBadge}
                  </div>
                </div>
              </div>
            `;
          })
          .join('');

        return `
          <div class="setup-group">
            <div class="setup-header" data-setup-line="${su.line || 1}">
              <span class="setup-title">${escapeHtml(su.title)}</span>
              <div class="setup-meta">
                ${orient ? `<span class="setup-pill">${escapeHtml(orient)}</span>` : ''}
                <span class="setup-pill">${escapeHtml(workOffset)}</span>
              </div>
            </div>
            <div class="step-cards">${stepsHtml}</div>
          </div>
        `;
      })
      .join('');

    // Wire click events on step cards
    this.timelineListEl.querySelectorAll('.step-card').forEach((card) => {
      card.addEventListener('click', (e) => {
        const setupIndex = Number(card.dataset.setupIdx);
        const stepIndex = Number(card.dataset.stepIdx);
        const sourceLine = Number(card.dataset.sourceLine);
        const clickedNcBadge = Boolean(e.target.closest('.nc-range'));
        this._selectStep(setupIndex, stepIndex, sourceLine, { openGcode: clickedNcBadge });
      });
      card.addEventListener('dblclick', () => {
        const setupIndex = Number(card.dataset.setupIdx);
        const stepIndex = Number(card.dataset.stepIdx);
        const sourceLine = Number(card.dataset.sourceLine);
        this._selectStep(setupIndex, stepIndex, sourceLine, { openGcode: true });
      });
    });

    this.timelineListEl.querySelectorAll('.setup-header').forEach((hdr) => {
      hdr.addEventListener('click', () => {
        const ln = Number(hdr.dataset.setupLine);
        if (ln > 0) this.editor.scrollToLine(ln);
      });
    });
  }

  _selectStep(setupIndex, stepIndex, fallbackSourceLine, { openGcode = false, scrollEditor = true } = {}) {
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

    this._renderTimeline();
    this._renderGcode();

    if (this.visualizer) {
      this.visualizer.jumpToStep(setupIndex, stepIndex);
    }

    if (openGcode && trace) {
      this._switchTab('gcode');
    }
    if (trace) {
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

  _traceFromClearNCLine(lineNum) {
    // Find which ClearNC step contains `lineNum` (never scroll the editor on in-editor click!)
    for (const su of this.programCtx.setups) {
      for (const st of su.steps) {
        if (lineNum >= st.line && lineNum <= st.endLine) {
          this._selectStep(su.index, st.index, st.line, { openGcode: false, scrollEditor: false });
          return;
        }
      }
    }
  }

  _traceFromGcodeLine(gcodeLine) {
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
    this._renderTimeline();
    this._renderGcode();
    if (this.visualizer) {
      this.visualizer.jumpToStep(hit.setup_index, hit.step_index);
    }
  }

  _clearTraceSelection() {
    this.selectedTrace = null;
    this.editor.setHighlightRange(null);
    this._renderTimeline();
    this._renderGcode();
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
    const gc = this.lastCompile?.gcode;
    if (!gc) return '';
    if (typeof gc === 'string') return gc;
    if (typeof gc === 'object') {
      return gc[this._selectedGcodeSetup] || Object.values(gc)[0] || '';
    }
    return '';
  }

  _getActiveGcodeProgramKey() {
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
    if (gc && typeof gc === 'object' && programKey && Object.prototype.hasOwnProperty.call(gc, programKey)) {
      this._selectedGcodeSetup = programKey;
    }
    this._switchTab('gcode');
    this._renderGcode();
    if (gcodeLine > 0) {
      requestAnimationFrame(() => this._scrollGcodeToLine(gcodeLine));
    }
  }

  _renderGcodeVerificationBanner(gv) {
    if (!this.gcVerifyBannerEl) return;
    if (!gv) {
      this.gcVerifyBannerEl.className = 'gc-verify-banner';
      this.gcVerifyBannerEl.innerHTML = '';
      return;
    }

    if (gv.ok) {
      const devTxt = Number(gv.max_deviation_mm || 0).toFixed(3);
      this.gcVerifyBannerEl.className = 'gc-verify-banner visible is-ok';
      this.gcVerifyBannerEl.innerHTML = `
        <div class="gc-verify-head">
          <span>&#10003; G-Code Verified (Modal Safety + Motion Replay + Crash &amp; Gouge Check)</span>
          <span class="gc-verify-meta">${gv.programs_checked} program${gv.programs_checked === 1 ? '' : 's'} · ${gv.total_replayed_moves} replayed moves · max &Delta; ${devTxt}mm · 0 crashes · 0 gouges</span>
        </div>
      `;
      return;
    }

    const issues = gv.issues || [];
    const itemsHtml = issues
      .map(
        (iss) => `
          <div class="gc-verify-item" data-gc-iss-key="${escapeHtml(iss.program_key || 'main')}" data-gc-iss-line="${iss.gcode_line || 1}">
            <span class="gc-verify-item-loc">${escapeHtml(iss.program_key || 'main')} L${iss.gcode_line || 1} [${escapeHtml(iss.code || 'CNC-GC')}]</span>
            <span>${escapeHtml(iss.message || '')}</span>
          </div>
        `
      )
      .join('');

    const gougeTotal = gv.part_gouges_total || (gv.gouges ? gv.gouges.length : 0);
    this.gcVerifyBannerEl.className = 'gc-verify-banner visible is-error';
    this.gcVerifyBannerEl.innerHTML = `
      <div class="gc-verify-head">
        <span>&#9888; G-Code Verification Failed (${gv.error_count || issues.length} error${(gv.error_count || issues.length) === 1 ? '' : 's'}) — Review Highlighted Lines Before Running</span>
        <span class="gc-verify-meta">${gv.total_replayed_moves} replayed moves · ${gv.sim_collisions_total || 0} replay crash${(gv.sim_collisions_total || 0) === 1 ? '' : 'es'} · ${gougeTotal} part gouge${gougeTotal === 1 ? '' : 's'}</span>
      </div>
      <div class="gc-verify-issues">${itemsHtml}</div>
    `;

    this.gcVerifyBannerEl.querySelectorAll('.gc-verify-item').forEach((el) => {
      el.addEventListener('click', () => {
        this._jumpToGcodeIssue(el.dataset.gcIssKey, Number(el.dataset.gcIssLine));
      });
    });
  }

  _renderGcode() {
    this._syncDownloadGcodeButton();
    const badgeEl = this.shadowRoot.querySelector('[data-badge="gcode"]');
    const gc = this.lastCompile?.gcode;
    const gv = this.lastCompile?.gcode_verification || null;

    if (!gc) {
      badgeEl.textContent = '—';
      badgeEl.className = 'tab-badge';
      this.setupSwitcherEl.innerHTML = '';
      this._renderGcodeVerificationBanner(null);
      this.traceBannerEl.classList.remove('visible');
      this.gcodeViewerEl.innerHTML = this.online
        ? '<div class="empty-state">Fix compile-time safety diagnostics to generate verified G-code.</div>'
        : '<div class="empty-state">Start <code>clearnc serve</code> to compile live G-code. Syntax highlighting &amp; Tab-Tab-Tab editing work offline.</div>';
      return;
    }

    const failedKeys = new Set(
      (gv?.issues || [])
        .filter((i) => i.severity === 'error')
        .map((i) => i.program_key)
    );

    // Setup switcher buttons for multi-setup mill_3axis programs
    if (typeof gc === 'object') {
      const keys = Object.keys(gc);
      this.setupSwitcherEl.innerHTML = keys
        .map((k) => {
          const active = k === this._selectedGcodeSetup ? 'active' : '';
          const errCls = failedKeys.has(k) ? 'has-gc-error' : '';
          return `<button type="button" class="setup-switch-btn ${active} ${errCls}" data-gc-setup="${escapeHtml(k)}">${escapeHtml(k)}${failedKeys.has(k) ? ' !' : ''}</button>`;
        })
        .join('');
      this.setupSwitcherEl.querySelectorAll('[data-gc-setup]').forEach((btn) => {
        btn.addEventListener('click', () => {
          this._selectedGcodeSetup = btn.dataset.gcSetup;
          this._renderGcode();
        });
      });
    } else {
      this.setupSwitcherEl.innerHTML = `<span class="setup-pill">${escapeHtml(this.lastCompile?.controller || 'lathe')}</span>`;
    }

    this._renderGcodeVerificationBanner(gv);

    const ncText = this._getActiveGcodeString();
    const lines = ncText.split('\n');
    badgeEl.className = 'tab-badge';
    if (gv && !gv.ok) {
      badgeEl.textContent = `${gv.error_count || 1} ERR`;
      badgeEl.classList.add('has-errors');
    } else if (gv && gv.ok) {
      badgeEl.textContent = `${lines.length}L ✓`;
      badgeEl.classList.add('is-clean');
    } else {
      badgeEl.textContent = `${lines.length}L`;
    }

    const activeProgKey = this._getActiveGcodeProgramKey();
    const issuesByLine = new Map();
    for (const iss of gv?.issues || []) {
      if (iss.program_key === activeProgKey && iss.gcode_line > 0) {
        if (!issuesByLine.has(iss.gcode_line)) {
          issuesByLine.set(iss.gcode_line, []);
        }
        issuesByLine.get(iss.gcode_line).push(iss);
      }
    }

    const activeSetupIdx = this._getActiveGcodeSetupIndex();
    const allEntries = this.lastCompile?.source_map?.entries || [];
    const tracedSpans =
      this.selectedTrace && this.selectedTrace.setup_index === activeSetupIdx
        ? allEntries.filter(
            (e) =>
              e.setup_index === activeSetupIdx &&
              e.step_index === this.selectedTrace.step_index
          )
        : [];
    const tr = tracedSpans[0] || null;

    if (tr) {
      this.traceBannerEl.classList.add('visible');
      const spansTxt = tracedSpans
        .map((s) => `L${s.gcode_start_line}–L${s.gcode_end_line}`)
        .join(', ');
      this.traceBannerTextEl.textContent = `Traced: ${tr.setup_title || `Setup ${tr.setup_index}`} → "${tr.step_title || `Step ${tr.step_index}`}" (ClearNC L${tr.source_line} ⇄ NC ${spansTxt})`;
    } else {
      this.traceBannerEl.classList.remove('visible');
    }

    this.gcodeViewerEl.innerHTML = lines
      .map((line, i) => {
        const ln = i + 1;
        const isTraced = tracedSpans.some(
          (s) => ln >= s.gcode_start_line && ln <= s.gcode_end_line
        );
        const lineIssues = issuesByLine.get(ln) || [];
        const hasErr = lineIssues.some((x) => x.severity === 'error');
        const hasWarn = !hasErr && lineIssues.length > 0;
        const cls = [
          'gcode-row',
          isTraced ? 'is-traced' : '',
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
        this._traceFromGcodeLine(ln);
      });
    });
  }

  _scrollGcodeToLine(lineNum) {
    if (!lineNum) return;
    const row = this.gcodeViewerEl.querySelector(`[data-gc-line="${lineNum}"]`);
    if (row) {
      row.scrollIntoView({ block: 'center', behavior: 'smooth' });
    }
  }

  /* ===== DIAGNOSTICS PANEL ===== */

  _renderDiagnostics(diags) {
    const badgeEl = this.shadowRoot.querySelector('[data-badge="diagnostics"]');
    const errCount = diags.filter((d) => d.severity === 'error').length;
    const warnCount = diags.filter((d) => d.severity === 'warning').length;

    badgeEl.textContent = String(diags.length);
    badgeEl.className = 'tab-badge';
    if (errCount > 0) badgeEl.classList.add('has-errors');
    else if (warnCount > 0) badgeEl.classList.add('has-warnings');
    else badgeEl.classList.add('is-clean');

    if (diags.length === 0) {
      const gv = this.lastCompile?.gcode_verification;
      const gcBullet = gv?.ok
        ? `<li>Post-G-code replay verified (${gv.total_replayed_moves} moves, 0 crashes, max &Delta; ${Number(gv.max_deviation_mm || 0).toFixed(3)}mm)</li>`
        : '';
      this.diagListEl.innerHTML = `
        <div class="clean-card">
          <strong>All ClearNC safety &amp; unit checks passed (0 errors, 0 warnings)</strong>
          <ul class="clean-checks">
            <li>Explicit physical unit dimensions verified (no mm/dia/rad/RPM mixups)</li>
            <li>Tool geometry, center-cutting entry, and workholding keep-out zones verified</li>
            <li>Spindle speed limits and controller post-processor invariants satisfied</li>
            ${gcBullet}
          </ul>
        </div>
      `;
      return;
    }

    const gcIssues = this.lastCompile?.gcode_verification?.issues || [];
    this.diagListEl.innerHTML = diags
      .map((d, idx) => {
        const sev = d.severity === 'warning' ? 'warning' : 'error';
        const line = d.span?.line || 0;
        const col = d.span?.column || 1;
        const loc = line > 0 ? `Line ${line}:${col}` : 'Program';
        const ctx = [d.setup, d.step].filter(Boolean).join(' → ');
        const isSim = typeof d.code === 'string' && d.code.startsWith('CNC-SIM');
        const isGc = typeof d.code === 'string' && d.code.startsWith('CNC-GC');
        const actionTag = isSim ? ' · View Crash ↗' : isGc ? ' · View G-Code Line ↗' : '';
        return `
          <div class="diag-card severity-${sev}" data-diag-idx="${idx}" data-diag-code="${escapeHtml(d.code || '')}" data-diag-line="${line}" data-diag-col="${col}" data-diag-setup="${escapeHtml(d.setup || '')}">
            <div class="diag-top">
              <span class="diag-code">${escapeHtml(sev.toUpperCase())} ${escapeHtml(d.code || '')}</span>
              <span class="diag-loc">${escapeHtml(loc)}${actionTag}</span>
            </div>
            <div class="diag-msg">${escapeHtml(d.message)}</div>
            ${ctx ? `<div class="diag-ctx">${escapeHtml(ctx)}</div>` : ''}
            ${d.hint ? `<div class="diag-hint">Hint: ${escapeHtml(d.hint)}</div>` : ''}
          </div>
        `;
      })
      .join('');

    this.diagListEl.querySelectorAll('.diag-card').forEach((card) => {
      card.addEventListener('click', () => {
        const ln = Number(card.dataset.diagLine);
        const col = Number(card.dataset.diagCol) || 1;
        const code = card.dataset.diagCode || '';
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
        // Clicking a CNC-SIM* collision diagnostic jumps the visualizer directly to that crash frame!
        if (code.startsWith('CNC-SIM') && this.visualizer && this.lastSimulation?.collisions?.length) {
          const match =
            this.lastSimulation.collisions.find((c) => c.code === code && c.source_line === ln) ||
            this.lastSimulation.collisions.find((c) => c.source_line === ln) ||
            this.lastSimulation.collisions[0];
          if (match) {
            this._switchTab('visualize');
            this.visualizer.jumpToCollision(match);
          }
        }
      });
    });
  }

  /* ===== UTILITIES ===== */

  _downloadText(filename, content) {
    const blob = new Blob([content], { type: 'text/plain;charset=utf-8' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    document.body.appendChild(a);
    a.click();
    a.remove();
    URL.revokeObjectURL(url);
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
}

if (!customElements.get('clearnc-studio')) {
  customElements.define('clearnc-studio', ClearNCStudioElement);
}
