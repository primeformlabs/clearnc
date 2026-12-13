/**
 * ClearNC Interactive Code Editor
 * - Synchronized syntax highlight backdrop + line numbers + diagnostic underlines
 * - Context-aware Autocomplete filtered by active program flavor (lathe vs mill_3axis)
 * - Auto-expanding operation blocks on autocomplete accept, `<op>(` or `<op> {`
 * - Interactive Tab-Tab-Tab Parameter Autofill with live offset tracking
 * - Sleek floating Parameter Hint Bar with clickable enum & symbol chips
 */

import {
  escapeHtml,
  renderHighlightedClearNC,
  extractProgramContext,
} from './clearnc-highlighter.js?v=0.24.6';
import {
  findOperationSchema,
} from './clearnc-schema.js?v=0.24.6';
import {
  analyzeCursorScope,
  getCompletionsAtCaret,
  extractDefinitions,
  resolveDefinitionAtOffset,
  resolveHoverInfo,
} from './clearnc-context.js?v=0.24.6';
import {
  buildAutoDefaultsEditorIndex,
  formatAutoAppliedGhost,
  formatAutoDefaultDelta,
  removeParamFromOpLine,
} from './clearnc-health.js?v=0.24.6';

const LINE_HEIGHT = 21;
const PAD_TOP = 12;
const PAD_LEFT = 16;

// Self-contained scoped styles for inline Find & Replace, Go-to-Line, and match highlights.
// Uses Studio's existing theme CSS variables so both Dark and Light themes work out of the box.
const EDITOR_IDE_CSS = /* css */ `
.editor-ide-bar {
  display: none;
  flex-shrink: 0;
  background: var(--bg-surface, #0d0d0f);
  border-bottom: 1px solid var(--border, #1f2023);
  padding: 6px 10px;
  gap: 6px;
  font-family: -apple-system, BlinkMacSystemFont, "SF Pro Text", "Segoe UI", Roboto, sans-serif;
  font-size: 12px;
  color: var(--text-primary, #ededec);
  z-index: 25;
}
.editor-find-bar.visible {
  display: flex;
  flex-direction: column;
}
.editor-goto-bar.visible {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
}
.ef-row {
  display: flex;
  align-items: center;
  gap: 5px;
  flex-wrap: wrap;
}
.ef-replace-row {
  display: none;
}
.editor-find-bar.has-replace .ef-replace-row {
  display: flex;
}
.ef-spacer {
  width: 24px;
  flex-shrink: 0;
}
.ef-input {
  height: 26px;
  min-width: 150px;
  flex: 1 1 180px;
  max-width: 300px;
  padding: 0 8px;
  border-radius: var(--radius-sm, 4px);
  border: 1px solid var(--border-strong, #303136);
  background: var(--bg-elevated, #121214);
  color: var(--text-primary, #ededec);
  font-family: var(--font-mono, monospace);
  font-size: 12px;
  outline: none;
}
.ef-input:focus {
  border-color: var(--accent, #ededec);
  box-shadow: 0 0 0 1px color-mix(in srgb, var(--accent, #ededec) 35%, transparent);
}
.ef-input.is-invalid {
  border-color: var(--red, #f0645a);
}
.ef-btn,
.ef-icon-btn {
  height: 26px;
  border-radius: var(--radius-sm, 4px);
  border: 1px solid var(--border-strong, #303136);
  background: var(--bg-elevated, #121214);
  color: var(--text-primary, #ededec);
  font-size: 11.5px;
  font-family: inherit;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  padding: 0 8px;
  white-space: nowrap;
  user-select: none;
  transition: background 0.1s, border-color 0.1s, color 0.1s;
}
.ef-icon-btn {
  width: 24px;
  padding: 0;
  font-family: var(--font-mono, monospace);
  font-size: 12px;
}
.ef-btn:hover:not(:disabled),
.ef-icon-btn:hover:not(:disabled) {
  background: var(--bg-hover, #17171a);
  border-color: var(--hover-border, #4a4c52);
}
.ef-btn:disabled,
.ef-icon-btn:disabled {
  opacity: 0.45;
  cursor: default;
}
.ef-case-btn {
  font-family: var(--font-mono, monospace);
  font-weight: 700;
  padding: 0 6px;
  min-width: 28px;
}
.ef-case-btn.is-active {
  background: var(--accent-bg, rgba(237, 237, 236, 0.08));
  border-color: var(--accent, #ededec);
  color: var(--accent, #ededec);
}
.ef-count {
  min-width: 66px;
  text-align: center;
  font-family: var(--font-mono, monospace);
  font-size: 11.5px;
  color: var(--text-secondary, #9d9ea3);
  padding: 0 4px;
  user-select: none;
}
.ef-count.is-empty {
  color: var(--red, #f0645a);
}
.eg-label {
  font-weight: 600;
  font-size: 12px;
  color: var(--text-secondary, #9d9ea3);
  white-space: nowrap;
}
.eg-input {
  max-width: 170px;
  flex: 0 1 160px;
}
.eg-hint {
  font-family: var(--font-mono, monospace);
  font-size: 11.5px;
  color: var(--text-muted, #66686e);
  margin-right: auto;
}
.eg-hint.is-error {
  color: var(--red, #f0645a);
}
.editor-find-layer {
  position: absolute;
  inset: 0;
  pointer-events: none;
  overflow: hidden;
  z-index: 1;
}
.ef-match-box {
  position: absolute;
  background: var(--amber-bg, rgba(224, 179, 65, 0.16));
  border-radius: 2px;
}
.ef-match-box.is-current {
  background: var(--bg-traced, rgba(224, 179, 65, 0.28));
  outline: 1px solid var(--amber, #e0b341);
}
.sb-cursor {
  cursor: pointer;
}
.sb-cursor:hover {
  color: var(--text-primary, #ededec);
  text-decoration: underline;
}
`;

/**
 * Deterministically indents ClearNC `{ ... }` and `[ ... ]` blocks while preserving
 * string literals, `//` line comments, `/* ... *\/` block comments, and clean blank lines.
 */
export function formatClearNCSource(source, { indentSize = 2 } = {}) {
  const normalized = String(source ?? '').replace(/\r\n/g, '\n');
  const lines = normalized.split('\n');
  const indentUnit = ' '.repeat(Math.max(1, indentSize));
  const out = [];

  let depth = 0;
  let inBlockComment = false;

  for (let idx = 0; idx < lines.length; idx++) {
    const trimmedRight = lines[idx].replace(/[ \t]+$/g, '');
    const trimmed = trimmedRight.trimStart();

    if (trimmed.length === 0) {
      out.push('');
      continue;
    }

    const startedInBlockComment = inBlockComment;
    let leadingClosers = 0;
    let inLeading = !startedInBlockComment;
    let opens = 0;
    let closes = 0;
    let inStr = false;

    for (let i = 0; i < trimmed.length; i++) {
      const ch = trimmed[i];
      const next = trimmed[i + 1];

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
        if (ch === '"') {
          inStr = false;
        }
        continue;
      }

      if (ch === '/' && next === '/') {
        break; // line comment: ignore remainder of line
      }
      if (ch === '/' && next === '*') {
        inLeading = false;
        inBlockComment = true;
        i++;
        continue;
      }
      if (ch === '"') {
        inLeading = false;
        inStr = true;
        continue;
      }

      if (ch === '}' || ch === ']') {
        closes++;
        if (inLeading) {
          leadingClosers++;
        }
        continue;
      }

      if (ch === '{' || ch === '[') {
        inLeading = false;
        opens++;
        continue;
      }

      if (ch !== ' ' && ch !== '\t') {
        inLeading = false;
      }
    }

    const lineDepth = Math.max(0, depth - leadingClosers);
    const blockContPad = startedInBlockComment && trimmed.startsWith('*') ? ' ' : '';
    out.push(indentUnit.repeat(lineDepth) + blockContPad + trimmed);

    depth = Math.max(0, depth + opens - closes);
  }

  return out.join('\n');
}

/**
 * Toggles `// ` line comments on the current line or every line in a multi-line selection
 * while accurately preserving `selectionStart` and `selectionEnd`.
 */
export function toggleClearNCComment(source, selStart, selEnd) {
  const text = String(source ?? '').replace(/\r\n/g, '\n');
  const len = text.length;
  const s0 = Math.max(0, Math.min(selStart ?? 0, len));
  const s1 = Math.max(s0, Math.min(selEnd ?? s0, len));
  const isCollapsed = s0 === s1;

  // Build line metadata (start, end, text)
  const rawLines = text.split('\n');
  const lines = [];
  let cursor = 0;
  for (let i = 0; i < rawLines.length; i++) {
    const lineText = rawLines[i];
    lines.push({ start: cursor, end: cursor + lineText.length, text: lineText });
    cursor += lineText.length + 1;
  }

  // Locate first & last affected line (exclude trailing line when selection ends right after '\n')
  const effectiveEnd = !isCollapsed && s1 > 0 && text[s1 - 1] === '\n' ? s1 - 1 : s1;
  let firstIdx = 0;
  let lastIdx = 0;
  for (let i = 0; i < lines.length; i++) {
    if (s0 >= lines[i].start && s0 <= lines[i].end) firstIdx = i;
    if (effectiveEnd >= lines[i].start && effectiveEnd <= lines[i].end) lastIdx = i;
  }

  const targetIndices = [];
  for (let i = firstIdx; i <= lastIdx; i++) {
    targetIndices.push(i);
  }

  const nonBlankIndices = targetIndices.filter((i) => lines[i].text.trim().length > 0);
  const checkIndices = nonBlankIndices.length > 0 ? nonBlankIndices : targetIndices;
  const shouldUncomment = checkIndices.every((i) => /^[ \t]*\/\//.test(lines[i].text));

  let newStart = s0;
  let newEnd = s1;
  const edits = []; // { origOffset, delta, removeLen }

  if (shouldUncomment) {
    for (const i of checkIndices) {
      const m = lines[i].text.match(/^([ \t]*)\/\/( ?)/);
      if (!m) continue;
      const wsLen = m[1].length;
      const removeLen = 2 + m[2].length;
      lines[i].text = lines[i].text.slice(0, wsLen) + lines[i].text.slice(wsLen + removeLen);
      edits.push({ origOffset: lines[i].start + wsLen, delta: -removeLen, removeLen });
    }
  } else {
    let minIndent = Infinity;
    for (const i of checkIndices) {
      const m = lines[i].text.match(/^([ \t]*)/);
      const wsLen = m ? m[1].length : 0;
      if (wsLen < minIndent) minIndent = wsLen;
    }
    if (!Number.isFinite(minIndent)) minIndent = 0;

    for (const i of checkIndices) {
      const insertCol = Math.min(minIndent, lines[i].text.length);
      lines[i].text =
        lines[i].text.slice(0, insertCol) + '// ' + lines[i].text.slice(insertCol);
      edits.push({ origOffset: lines[i].start + insertCol, delta: 3, removeLen: 0 });
    }
  }

  // Apply cumulative offset shifts against original positions
  let startDelta = 0;
  let endDelta = 0;
  for (const ed of edits) {
    if (ed.delta > 0) {
      if (s0 > ed.origOffset || (s0 === ed.origOffset && isCollapsed)) {
        startDelta += ed.delta;
      }
      if (s1 > ed.origOffset || (s1 === ed.origOffset && isCollapsed)) {
        endDelta += ed.delta;
      }
    } else if (ed.removeLen > 0) {
      if (s0 >= ed.origOffset + ed.removeLen) {
        startDelta -= ed.removeLen;
      } else if (s0 > ed.origOffset) {
        startDelta -= s0 - ed.origOffset;
      }
      if (s1 >= ed.origOffset + ed.removeLen) {
        endDelta -= ed.removeLen;
      } else if (s1 > ed.origOffset) {
        endDelta -= s1 - ed.origOffset;
      }
    }
  }

  const nextValue = lines.map((l) => l.text).join('\n');
  newStart = Math.max(0, Math.min(s0 + startDelta, nextValue.length));
  newEnd = Math.max(newStart, Math.min(s1 + endDelta, nextValue.length));

  return {
    value: nextValue,
    selectionStart: newStart,
    selectionEnd: newEnd,
    changed: nextValue !== text,
  };
}

// Preferred tool type matching for smart pre-fill when expanding an operation
const OP_TOOL_TYPE_PREFS = {
  face: ['od_turn'],
  turn_rough: ['od_turn'],
  turn_finish: ['od_turn'],
  corner_break: ['od_turn'],
  bore_rough: ['id_bore'],
  bore_finish: ['id_bore'],
  groove: ['od_groove', 'id_groove'],
  thread: ['od_thread', 'id_thread'],
  part_off: ['part_off'],
  center_drill: ['center_drill', 'spot_drill'],
  face_mill: ['face_mill'],
  level_rough: ['flat_end_mill'],
  pocket: ['flat_end_mill'],
  rest_pocket: ['flat_end_mill'],
  profile_outside: ['flat_end_mill'],
  profile_inside: ['flat_end_mill'],
  slot: ['flat_end_mill'],
  spot_drill: ['spot_drill'],
  drill: ['twist_drill'],
  ream: ['reamer'],
  tap: ['rigid_tap'],
  countersink: ['countersink', 'chamfer_mill'],
  bore: ['boring_bar', 'id_bore'],
  edge_break: ['chamfer_mill', 'corner_rounding_mill'],
  surface_finish: ['ball_end_mill'],
  sampled_5axis: ['ball_end_mill', 'flat_end_mill'],
  datum_pickup: ['touch_probe'],
  locate_datum: ['touch_probe'],
};

export class ClearNCEditor {
  constructor(hostEl, options = {}) {
    this.hostEl = hostEl;
    this.schema = options.schema;
    this.onChange = options.onChange || (() => {});
    this.onLineClick = options.onLineClick || (() => {});
    this.onCompileNow = options.onCompileNow || null;
    this.onAutoDefaultOmitted = options.onAutoDefaultOmitted || null;
    this._ctxTimer = null;

    this.mode = options.mode || 'edit';
    this.value = '';
    this.lastValue = '';
    this.activeLine = 1;
    this.activeCol = 1;
    this.highlightRange = null; // { start, end }
    this.diagnostics = [];
    this.diagnosticsByLine = new Map();
    this.programCtx = extractProgramContext('');
    this.charWidth = 8.1;

    // Autocomplete state
    this.acItems = [];
    this.acIndex = 0;
    this.acVisible = false;
    this.acReplaceStart = 0;
    this.acReplaceEnd = 0;
    this.acScope = null;
    this.currentScopeBreadcrumb = 'root';

    // Tab-stop navigation session state
    // { opName, opSchema, blockStart, blockEnd, stops: [{ start, end, param }], activeIdx }
    this.tabSession = null;

    // Unified Undo / Redo history stack (typing + context help + tab expansion + chips)
    this._undoStack = [];
    this._redoStack = [];
    this._maxHistory = 200;
    this._lastTypingSnapTs = 0;
    this._lastTypingDir = 0;
    this._lastSelStart = 0;
    this._lastSelEnd = 0;

    // Go to Definition, Hover Tooltip & Alt+Left/Right Navigation History
    this._defsCacheSource = null;
    this._defsCache = null;
    this._navBackStack = [];
    this._navForwardStack = [];
    this._hoverTimer = null;
    this._lastMouseXY = null;
    this._activeHoverInfo = null;
    this._suppressNextClick = false;
    this._lastSyncedScrollTop = -1;
    this._lastSyncedScrollLeft = -1;
    this.jumpFlashLine = -1;
    this._jumpFlashTimer = null;

    // Auto-Defaults transparency state (active-line ghost, hover diff, optional redundant dim)
    this.autoDefaultsAudit = null;
    this._autoDefaultsSource = null;
    this._autoDefaultsIndex = null;
    this.showRedundantDefaults = false;
    this._tooltipHideTimer = null;
    this._isMouseInTooltip = false;

    // Inline Find & Replace + Go-to-Line state
    this.findVisible = false;
    this.findReplaceVisible = false;
    this.findCaseSensitive = false;
    this.findMatches = [];
    this.findActiveIdx = -1;
    this.gotoVisible = false;

    this._buildDom();
    this._measureCharWidth();
    this._bindEvents();
  }

  _buildDom() {
    this.hostEl.innerHTML = `
      <div class="editor-shell">
        <style class="editor-ide-styles">${EDITOR_IDE_CSS}</style>

        <div class="editor-ide-bar editor-find-bar" role="search" aria-label="Find and Replace">
          <div class="ef-row">
            <button type="button" class="ef-icon-btn ef-toggle-replace" title="Toggle Replace (Ctrl+H)" aria-label="Toggle Replace" aria-expanded="false">&#9656;</button>
            <input type="text" class="ef-input ef-find-input" placeholder="Find…" aria-label="Find" spellcheck="false" autocomplete="off" />
            <button type="button" class="ef-btn ef-case-btn" title="Match Case" aria-label="Match Case" aria-pressed="false">Aa</button>
            <span class="ef-count" aria-live="polite"></span>
            <button type="button" class="ef-icon-btn ef-prev-btn" title="Previous Match (Shift+Enter)" aria-label="Previous Match">&#8593;</button>
            <button type="button" class="ef-icon-btn ef-next-btn" title="Next Match (Enter)" aria-label="Next Match">&#8595;</button>
            <button type="button" class="ef-icon-btn ef-close-btn" title="Close Find (Esc)" aria-label="Close Find">&times;</button>
          </div>
          <div class="ef-row ef-replace-row">
            <span class="ef-spacer" aria-hidden="true"></span>
            <input type="text" class="ef-input ef-replace-input" placeholder="Replace…" aria-label="Replace" spellcheck="false" autocomplete="off" />
            <button type="button" class="ef-btn ef-replace-btn" title="Replace Current Match (Enter)">Replace</button>
            <button type="button" class="ef-btn ef-replace-all-btn" title="Replace All Matches">Replace All</button>
          </div>
        </div>

        <div class="editor-ide-bar editor-goto-bar" role="dialog" aria-label="Go to Line">
          <span class="eg-label">Go to Line</span>
          <input type="text" class="ef-input eg-input" placeholder="line or line:col" aria-label="Go to Line (line or line:col)" spellcheck="false" autocomplete="off" />
          <span class="eg-hint"></span>
          <button type="button" class="ef-btn eg-go-btn">Go</button>
          <button type="button" class="ef-icon-btn eg-close-btn" title="Close Go to Line (Esc)" aria-label="Close Go to Line">&times;</button>
        </div>

        <div class="editor-stage">
          <div class="editor-gutter" aria-hidden="true"></div>
          <div class="editor-viewport">
            <div class="editor-highlight" aria-hidden="true"></div>
            <div class="editor-find-layer" aria-hidden="true"></div>
            <div class="def-hover-underline" aria-hidden="true"></div>
            <textarea
              class="editor-textarea"
              spellcheck="false"
              autocomplete="off"
              autocorrect="off"
              autocapitalize="off"
              wrap="off"
              aria-label="ClearNC Program Editor"
            ></textarea>
            <div class="def-peek-tooltip" role="tooltip"></div>

            <div class="ac-popup" role="listbox" aria-label="ClearNC Autocomplete">
              <div class="ac-header">
                <span class="ac-header-title">Operations</span>
                <span>Enter / Tab to expand</span>
              </div>
              <div class="ac-list"></div>
            </div>

            <div class="param-hint-bar" role="status" aria-live="polite">
              <div class="ph-top">
                <span class="ph-step">Param 1/1</span>
                <span class="ph-op">op</span>
                <span class="ph-name">param</span>
                <span class="ph-unit">mm</span>
                <span class="ph-req"></span>
              </div>
              <div class="ph-desc"></div>
              <div class="ph-chips"></div>
              <div class="ph-footer">
                <span><span class="kbd">Tab</span> next &middot; <span class="kbd">Shift+Tab</span> prev &middot; <span class="kbd">Esc</span> done</span>
                <div class="ph-nav-btns">
                  <button type="button" class="ph-nav-btn" data-ph-action="prev">&larr; Prev</button>
                  <button type="button" class="ph-nav-btn" data-ph-action="next">Next &rarr;</button>
                  <button type="button" class="ph-nav-btn" data-ph-action="done">Done</button>
                </div>
              </div>
            </div>
          </div>
        </div>
        <div class="editor-statusbar">
          <div class="editor-statusbar-left">
            <span class="sb-cursor" title="Go to Line (Ctrl+G)">Ln 1, Col 1</span>
            <span class="sb-lines">1 line</span>
            <span class="sb-scope" title="Current ClearNC structural scope">Scope: root</span>
            <button type="button" class="sb-defaults-toggle" aria-pressed="false" hidden title="Dim explicit parameters matching ClearNC Auto defaults">Defaults</button>
            <span class="sb-tabmode"></span>
          </div>
          <div class="editor-statusbar-right">
            <span class="sb-tip">Tip: Press <span class="kbd">Ctrl+Space</span> anywhere for context help</span>
            <button type="button" class="ctx-help-btn" title="Open context-aware completions for current cursor scope (Ctrl+Space)">Context Help (Ctrl+Space)</button>
            <button type="button" class="insert-op-btn" title="Insert machining operation block">+ Insert Op</button>
          </div>
        </div>
      </div>
    `;

    this.findBarEl = this.hostEl.querySelector('.editor-find-bar');
    this.findToggleReplaceBtn = this.hostEl.querySelector('.ef-toggle-replace');
    this.findInputEl = this.hostEl.querySelector('.ef-find-input');
    this.findCaseBtn = this.hostEl.querySelector('.ef-case-btn');
    this.findCountEl = this.hostEl.querySelector('.ef-count');
    this.findPrevBtn = this.hostEl.querySelector('.ef-prev-btn');
    this.findNextBtn = this.hostEl.querySelector('.ef-next-btn');
    this.findCloseBtn = this.hostEl.querySelector('.ef-close-btn');
    this.replaceInputEl = this.hostEl.querySelector('.ef-replace-input');
    this.replaceBtn = this.hostEl.querySelector('.ef-replace-btn');
    this.replaceAllBtn = this.hostEl.querySelector('.ef-replace-all-btn');
    this.gotoBarEl = this.hostEl.querySelector('.editor-goto-bar');
    this.gotoInputEl = this.hostEl.querySelector('.eg-input');
    this.gotoHintEl = this.hostEl.querySelector('.eg-hint');
    this.gotoGoBtn = this.hostEl.querySelector('.eg-go-btn');
    this.gotoCloseBtn = this.hostEl.querySelector('.eg-close-btn');

    this.gutterEl = this.hostEl.querySelector('.editor-gutter');
    this.viewportEl = this.hostEl.querySelector('.editor-viewport');
    this.highlightEl = this.hostEl.querySelector('.editor-highlight');
    this.findLayerEl = this.hostEl.querySelector('.editor-find-layer');
    this.textareaEl = this.hostEl.querySelector('.editor-textarea');
    this.defUnderlineEl = this.hostEl.querySelector('.def-hover-underline');
    this.defTooltipEl = this.hostEl.querySelector('.def-peek-tooltip');
    this.acPopupEl = this.hostEl.querySelector('.ac-popup');
    this.acHeaderTitleEl = this.hostEl.querySelector('.ac-header-title');
    this.acListEl = this.hostEl.querySelector('.ac-list');
    this.hintBarEl = this.hostEl.querySelector('.param-hint-bar');
    this.phStepEl = this.hostEl.querySelector('.ph-step');
    this.phOpEl = this.hostEl.querySelector('.ph-op');
    this.phNameEl = this.hostEl.querySelector('.ph-name');
    this.phUnitEl = this.hostEl.querySelector('.ph-unit');
    this.phReqEl = this.hostEl.querySelector('.ph-req');
    this.phDescEl = this.hostEl.querySelector('.ph-desc');
    this.phChipsEl = this.hostEl.querySelector('.ph-chips');
    this.sbCursorEl = this.hostEl.querySelector('.sb-cursor');
    this.sbLinesEl = this.hostEl.querySelector('.sb-lines');
    this.sbScopeEl = this.hostEl.querySelector('.sb-scope');
    this.sbDefaultsToggleEl = this.hostEl.querySelector('.sb-defaults-toggle');
    this.sbTabmodeEl = this.hostEl.querySelector('.sb-tabmode');
    this.sbTipEl = this.hostEl.querySelector('.sb-tip');
    this.ctxHelpBtn = this.hostEl.querySelector('.ctx-help-btn');
    this.insertOpBtn = this.hostEl.querySelector('.insert-op-btn');
  }

  _measureCharWidth() {
    const measure = () => {
      const probe = document.createElement('span');
      probe.style.cssText =
        'position:absolute;visibility:hidden;white-space:pre;font-family:var(--font-mono);font-size:var(--editor-font-size);font-weight:400;letter-spacing:0;font-kerning:none;font-variant-ligatures:none;';
      probe.textContent = '00000000000000000000';
      this.viewportEl.appendChild(probe);
      const w = probe.getBoundingClientRect().width;
      probe.remove();
      if (w > 40) {
        this.charWidth = w / 20;
      }
    };
    measure();
    if (typeof document !== 'undefined' && document.fonts?.ready) {
      document.fonts.ready.then(() => measure()).catch(() => {});
    }
  }

  setSchema(schema) {
    this.schema = schema;
  }

  setMode(mode) {
    this.mode = mode;
    if (mode === 'view') {
      this._hideAutocomplete();
      this._exitTabSession();
      this._setFindReplaceRowVisible(false);
      if (this.findToggleReplaceBtn) this.findToggleReplaceBtn.style.display = 'none';
      if (this.ctxHelpBtn) this.ctxHelpBtn.style.display = 'none';
      this.insertOpBtn.style.display = 'none';
      this.sbTipEl.textContent = 'Read-Only Viewer — click any step to trace G-code';
    } else {
      if (this.findToggleReplaceBtn) this.findToggleReplaceBtn.style.display = '';
      if (this.ctxHelpBtn) this.ctxHelpBtn.style.display = '';
      this.insertOpBtn.style.display = '';
      this.sbTipEl.innerHTML = 'Tip: Press <span class="kbd">Ctrl+Space</span> anywhere for context help';
    }
    this.render();
    if (this.findVisible) this._renderFindHighlights();
  }

  getValue() {
    return this.value;
  }

  /** Replace the whole text. `keepHistory` makes it one undoable edit instead of a fresh document. */
  setValue(text, { silent = false, keepHistory = false } = {}) {
    const normalized = String(text ?? '').replace(/\r\n/g, '\n');
    if (keepHistory) {
      this._pushUndoSnapshot(this.value, this.textareaEl.selectionStart || 0, this.textareaEl.selectionEnd || 0, {
        force: true,
      });
    } else {
      this._undoStack = [];
      this._redoStack = [];
    }
    this.value = normalized;
    this.lastValue = normalized;
    this.textareaEl.value = normalized;
    this._navBackStack = [];
    this._navForwardStack = [];
    this._clearHoverTooltip();
    this._lastTypingSnapTs = 0;
    this._lastTypingDir = 0;
    this._lastSelStart = 0;
    this._lastSelEnd = 0;
    clearTimeout(this._ctxTimer);
    this._ctxTimer = null;
    this.programCtx = extractProgramContext(normalized);
    this._hideAutocomplete();
    this._exitTabSession();
    this._updateCursorMetrics();
    this.render();
    if (this.findVisible) {
      this._updateFindMatches({ scroll: false, select: false });
    }
    if (this.gotoVisible) {
      this._updateGoToLineHint();
    }
    if (!silent) {
      this.onChange(this.value, this.programCtx);
    }
  }

  /* ===== UNIFIED UNDO / REDO HISTORY ===== */

  _pushUndoSnapshot(value, selStart, selEnd, { force = false, dir = 0 } = {}) {
    const now = typeof performance !== 'undefined' ? performance.now() : Date.now();
    this._redoStack = [];

    const top = this._undoStack[this._undoStack.length - 1];
    if (force) {
      if (!top || top.value !== value) {
        this._undoStack.push({ value, selStart, selEnd });
        if (this._undoStack.length > this._maxHistory) {
          this._undoStack.shift();
        }
      }
      this._lastTypingSnapTs = 0;
      this._lastTypingDir = 0;
      return;
    }

    const dirChanged = dir !== 0 && this._lastTypingDir !== 0 && dir !== this._lastTypingDir;
    const expired = this._lastTypingSnapTs === 0 || (now - this._lastTypingSnapTs > 450);
    if (this._undoStack.length === 0 || expired || dirChanged) {
      if (!top || top.value !== value) {
        this._undoStack.push({ value, selStart, selEnd });
        if (this._undoStack.length > this._maxHistory) {
          this._undoStack.shift();
        }
      }
    }
    this._lastTypingSnapTs = now;
    if (dir !== 0) this._lastTypingDir = dir;
  }

  undo() {
    if (this.mode === 'view' || this._undoStack.length === 0) return false;
    this._redoStack.push({
      value: this.value,
      selStart: this.textareaEl.selectionStart || 0,
      selEnd: this.textareaEl.selectionEnd || 0,
    });
    if (this._redoStack.length > this._maxHistory) {
      this._redoStack.shift();
    }
    const snap = this._undoStack.pop();
    this._restoreHistorySnapshot(snap);
    return true;
  }

  redo() {
    if (this.mode === 'view' || this._redoStack.length === 0) return false;
    this._undoStack.push({
      value: this.value,
      selStart: this.textareaEl.selectionStart || 0,
      selEnd: this.textareaEl.selectionEnd || 0,
    });
    if (this._undoStack.length > this._maxHistory) {
      this._undoStack.shift();
    }
    const snap = this._redoStack.pop();
    this._restoreHistorySnapshot(snap);
    return true;
  }

  _restoreHistorySnapshot(snap) {
    if (!snap) return;
    this._exitTabSession(false);
    this._hideAutocomplete();
    this._lastTypingSnapTs = 0;
    this._lastTypingDir = 0;

    this.value = snap.value;
    this.lastValue = snap.value;
    this.textareaEl.value = snap.value;
    clearTimeout(this._ctxTimer);
    this._ctxTimer = null;
    this.programCtx = extractProgramContext(snap.value);

    const maxLen = snap.value.length;
    const s0 = Math.max(0, Math.min(snap.selStart ?? maxLen, maxLen));
    const s1 = Math.max(s0, Math.min(snap.selEnd ?? s0, maxLen));
    this.textareaEl.focus({ preventScroll: true });
    this.textareaEl.setSelectionRange(s0, s1);

    this._updateCursorMetrics();
    this._ensureLineVisible(this.activeLine);
    this.render();
    if (this.findVisible) {
      this._updateFindMatches({ scroll: false, select: false });
    }
    this.onChange(this.value, this.programCtx);
  }

  setDiagnostics(diagnostics) {
    this.diagnostics = Array.isArray(diagnostics) ? diagnostics : [];
    this.diagnosticsByLine = new Map();
    for (const d of this.diagnostics) {
      const ln = d?.span?.line;
      if (ln && ln > 0) {
        if (!this.diagnosticsByLine.has(ln)) this.diagnosticsByLine.set(ln, []);
        this.diagnosticsByLine.get(ln).push(d);
      }
    }
    this.render();
  }

  setHighlightRange(range) {
    this.highlightRange = range;
    this.render();
  }

  setAutoDefaultsAudit(audit, compiledSource = null) {
    this.autoDefaultsAudit = audit || null;
    this._autoDefaultsSource = audit ? String(compiledSource ?? this.value).replace(/\r\n/g, '\n') : null;
    this._autoDefaultsIndex =
      this.autoDefaultsAudit && this._autoDefaultsSource === this.value
        ? buildAutoDefaultsEditorIndex(this.value, this.autoDefaultsAudit)
        : null;
    this._syncAutoDefaultsToggleBtn();
    this.render();
  }

  _syncAutoDefaultsToggleBtn() {
    if (!this.sbDefaultsToggleEl) return;
    const count = this._autoDefaultsIndex?.redundantCount || 0;
    if (count > 0) {
      this.sbDefaultsToggleEl.hidden = false;
      this.sbDefaultsToggleEl.textContent = `Defaults · ${count}`;
      this.sbDefaultsToggleEl.setAttribute('aria-pressed', this.showRedundantDefaults ? 'true' : 'false');
      this.sbDefaultsToggleEl.classList.toggle('is-active', this.showRedundantDefaults);
    } else {
      this.sbDefaultsToggleEl.hidden = true;
      this.sbDefaultsToggleEl.setAttribute('aria-pressed', 'false');
      this.sbDefaultsToggleEl.classList.remove('is-active');
    }
  }

  _isLineComfortablyVisible(lineNum) {
    if (!lineNum || lineNum < 1) return false;
    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    const curTop = scroller.scrollTop;
    const vpH = this.viewportEl.clientHeight;
    if (vpH <= 60) return false;
    const lineTop = PAD_TOP + (lineNum - 1) * LINE_HEIGHT;
    const lineBottom = lineTop + LINE_HEIGHT;
    return lineTop >= curTop + 24 && lineBottom <= curTop + vpH - 32;
  }

  scrollToLine(lineNum, { focus = false, col = 1 } = {}) {
    if (!lineNum || lineNum < 1) return;
    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    const alreadyVisible = this._isLineComfortablyVisible(lineNum);
    const targetTop = alreadyVisible
      ? scroller.scrollTop
      : Math.max(0, (lineNum - 1) * LINE_HEIGHT - this.viewportEl.clientHeight * 0.3);

    if (this.mode === 'view') {
      if (!alreadyVisible) {
        this.highlightEl.scrollTop = targetTop;
        this.gutterEl.scrollTop = targetTop;
      }
    } else {
      if (focus) {
        const offset = this._lineColToOffset(lineNum, col);
        this.textareaEl.focus({ preventScroll: true });
        this.textareaEl.setSelectionRange(offset, offset);
        this._updateCursorMetrics();
        this.render();
      }
      if (!alreadyVisible || focus) {
        this.textareaEl.scrollTop = targetTop;
        this._syncScroll();
        requestAnimationFrame(() => {
          this.textareaEl.scrollTop = targetTop;
          this._syncScroll();
        });
      }
    }
  }

  _bindEvents() {
    const ta = this.textareaEl;

    ta.addEventListener('scroll', () => this._syncScroll());
    this.highlightEl.addEventListener('scroll', () => {
      if (this.mode === 'view') {
        this.gutterEl.scrollTop = this.highlightEl.scrollTop;
        if (this.findVisible) this._renderFindHighlights();
      }
    });
    if (typeof ResizeObserver !== 'undefined') {
      this._resizeObserver = new ResizeObserver(() => this._syncScroll());
      this._resizeObserver.observe(this.viewportEl);
    }

    // Clicking a line in Viewer mode notifies studio (for step tracing), or Ctrl+Click jumps to def
    this.highlightEl.addEventListener('mousedown', (e) => {
      if (this.mode !== 'view') return;
      if ((e.ctrlKey || e.metaKey) && e.button === 0) {
        if (this._tryCtrlClickAt(e.clientX, e.clientY)) {
          e.preventDefault();
          e.stopPropagation();
          this._suppressNextClick = true;
        }
      }
    });
    this.highlightEl.addEventListener('click', (e) => {
      if (this.mode !== 'view') return;
      if (this._suppressNextClick) {
        this._suppressNextClick = false;
        return;
      }
      const lineEl = e.target.closest('.cnc-line');
      if (lineEl) {
        const ln = Number(lineEl.dataset.line);
        if (ln > 0) {
          this.activeLine = ln;
          this.render();
          this.onLineClick(ln);
        }
      }
    });

    // Ctrl+Click / Cmd+Click Go to Definition in Edit mode
    ta.addEventListener('mousedown', (e) => {
      if ((e.ctrlKey || e.metaKey) && e.button === 0) {
        if (this._tryCtrlClickAt(e.clientX, e.clientY)) {
          e.preventDefault();
          e.stopPropagation();
          this._suppressNextClick = true;
        }
      }
    });

    // Plain mouse hover (160ms dwell) + instant Ctrl-hover Go to Definition peek
    this.viewportEl.addEventListener('mousemove', (e) => {
      if (e.target && e.target.closest?.('.def-peek-tooltip')) {
        return; // keep interactive hover tooltip open while pointer is over it
      }
      this._lastMouseXY = { clientX: e.clientX, clientY: e.clientY };
      if (this.acVisible) {
        this._clearHoverTooltip();
        return;
      }
      const ctrlHeld = e.ctrlKey || e.metaKey;
      if (ctrlHeld) {
        if (this._hoverTimer) { clearTimeout(this._hoverTimer); this._hoverTimer = null; }
        this._showHoverAt(e.clientX, e.clientY, true);
      } else {
        this._setDefPointer(false);
        this.defUnderlineEl?.classList.remove('visible');
        if (this._hoverTimer) clearTimeout(this._hoverTimer);
        const cx = e.clientX;
        const cy = e.clientY;
        const delay = this.defTooltipEl?.classList.contains('is-interactive') ? 210 : 160;
        this._hoverTimer = setTimeout(() => {
          this._hoverTimer = null;
          if (this._lastMouseXY && !this.acVisible && !this._isMouseInTooltip) {
            this._showHoverAt(cx, cy, false);
          }
        }, delay);
      }
    });

    this.viewportEl.addEventListener('mouseleave', () => {
      this._lastMouseXY = null;
      this._clearHoverTooltip();
    });

    // Interactive Auto-Defaults hover tooltip (allows clicking [Omit & Use Auto])
    this.defTooltipEl?.addEventListener('mouseenter', () => {
      this._isMouseInTooltip = true;
      if (this._hoverTimer) {
        clearTimeout(this._hoverTimer);
        this._hoverTimer = null;
      }
      if (this._tooltipHideTimer) {
        clearTimeout(this._tooltipHideTimer);
        this._tooltipHideTimer = null;
      }
    });
    this.defTooltipEl?.addEventListener('mouseleave', () => {
      this._isMouseInTooltip = false;
      if (this._tooltipHideTimer) clearTimeout(this._tooltipHideTimer);
      this._tooltipHideTimer = setTimeout(() => {
        this._tooltipHideTimer = null;
        if (!this._isMouseInTooltip) this._clearHoverTooltip();
      }, 120);
    });
    this.defTooltipEl?.addEventListener('mousedown', (e) => {
      if (e.target.closest?.('[data-ad-omit-key]')) {
        e.preventDefault();
        e.stopPropagation();
      }
    });
    this.defTooltipEl?.addEventListener('click', (e) => {
      const btn = e.target.closest?.('[data-ad-omit-key]');
      if (!btn) return;
      e.preventDefault();
      e.stopPropagation();
      const lineNum = Number(btn.dataset.adOmitLine);
      const key = btn.dataset.adOmitKey;
      const opKind = btn.dataset.adOmitOp || null;
      if (Number.isInteger(lineNum) && lineNum > 0 && key) {
        this._applyAutoDefaultOmit(lineNum, key, opKind);
      }
    });

    // Subtle status-bar Defaults toggle (OFF by default)
    this.sbDefaultsToggleEl?.addEventListener('click', () => {
      this.showRedundantDefaults = !this.showRedundantDefaults;
      this._syncAutoDefaultsToggleBtn();
      this.render();
    });

    // Hovering a warning/error dot in the line-number gutter also displays the diagnostic explanation
    this.gutterEl.addEventListener('mousemove', (e) => {
      const lineEl = e.target.closest('.gutter-line[data-line]');
      const lineNum = lineEl ? Number(lineEl.dataset.line) : 0;
      const lineDiags = lineNum ? this.diagnosticsByLine.get(lineNum) || [] : [];
      if (lineDiags.length === 0) {
        this._clearHoverTooltip();
        return;
      }
      this._showDiagnosticTooltipForLine(lineNum, lineDiags, 12);
    });
    this.gutterEl.addEventListener('mouseleave', () => {
      this._clearHoverTooltip();
    });

    window.addEventListener('keydown', (e) => {
      if ((e.key === 'Control' || e.key === 'Meta') && this._lastMouseXY && !this.acVisible) {
        this._showHoverAt(this._lastMouseXY.clientX, this._lastMouseXY.clientY, true);
      }
      // Support View-mode navigation & IDE shortcuts (avoid hijacking inputs outside this editor)
      if (this.mode === 'view' && this.hostEl.offsetParent !== null) {
        const path = typeof e.composedPath === 'function' ? e.composedPath() : [e.target];
        const origin = path[0];
        const insideEditor = path.includes(this.hostEl);
        const isOtherInput =
          !insideEditor &&
          origin &&
          (origin.tagName === 'INPUT' ||
            origin.tagName === 'TEXTAREA' ||
            origin.tagName === 'SELECT' ||
            origin.isContentEditable);
        if (!isOtherInput) {
          const mod = (e.ctrlKey || e.metaKey) && !e.altKey;
          const lowerKey = (e.key || '').toLowerCase();
          if (e.altKey && !e.ctrlKey && !e.metaKey && e.key === 'ArrowLeft') {
            if (this.navigateBack()) e.preventDefault();
          } else if (e.altKey && !e.ctrlKey && !e.metaKey && e.key === 'ArrowRight') {
            if (this.navigateForward()) e.preventDefault();
          } else if (mod && !e.shiftKey && lowerKey === 'f') {
            e.preventDefault();
            this.openFind();
          } else if (mod && !e.shiftKey && lowerKey === 'g') {
            e.preventDefault();
            this.openGoToLine();
          } else if (e.key === 'F8' && !e.ctrlKey && !e.metaKey && !e.altKey) {
            e.preventDefault();
            this.jumpToNextDiagnostic(e.shiftKey ? -1 : 1);
          } else if (e.key === 'F3' && !e.ctrlKey && !e.metaKey && !e.altKey && this.findVisible) {
            e.preventDefault();
            if (e.shiftKey) this.findPrev();
            else this.findNext();
          } else if (e.key === 'Escape' && (this.gotoVisible || this.findVisible)) {
            e.preventDefault();
            if (this.gotoVisible) this.closeGoToLine();
            else if (this.findVisible) this.closeFind();
          }
        }
      }
    });

    window.addEventListener('keyup', (e) => {
      if (e.key === 'Control' || e.key === 'Meta') {
        this._setDefPointer(false);
        this.defUnderlineEl?.classList.remove('visible');
      }
    });

    window.addEventListener('blur', () => {
      this._clearHoverTooltip();
    });

    ta.addEventListener('input', () => this._handleInput());
    ta.addEventListener('keydown', (e) => this._handleKeyDown(e));
    ta.addEventListener('click', () => {
      if (this._suppressNextClick) {
        this._suppressNextClick = false;
        return;
      }
      this._updateCursorMetrics();
      this._checkTabSessionBounds();
      this._hideAutocomplete();
      this.render();
      this.onLineClick(this.activeLine);
    });
    ta.addEventListener('keyup', (e) => {
      if (['ArrowLeft', 'ArrowRight', 'ArrowUp', 'ArrowDown', 'Home', 'End'].includes(e.key)) {
        this._updateCursorMetrics();
        this._checkTabSessionBounds();
        this.render();
      }
    });

    // Autocomplete item click
    this.acListEl.addEventListener('mousedown', (e) => {
      e.preventDefault(); // keep focus in textarea
      const itemEl = e.target.closest('.ac-item');
      if (!itemEl) return;
      const idx = Number(itemEl.dataset.index);
      if (idx >= 0 && idx < this.acItems.length) {
        this._acceptAutocomplete(this.acItems[idx]);
      }
    });

    // Parameter Hint Bar chips & prev/next/done buttons
    this.hintBarEl.addEventListener('mousedown', (e) => {
      e.preventDefault(); // preserve textarea focus
      const chip = e.target.closest('.ph-chip');
      if (chip && this.tabSession) {
        this._applyChipValue(chip.dataset.value);
        return;
      }
      const btn = e.target.closest('[data-ph-action]');
      if (btn && this.tabSession) {
        const action = btn.dataset.phAction;
        if (action === 'prev') this._jumpTabStop(-1);
        else if (action === 'next') this._jumpTabStop(1);
        else if (action === 'done') this._exitTabSession(true);
      }
    });

    // "Context Help (Ctrl+Space)" button — structural context completions at ANY cursor position
    this.ctxHelpBtn?.addEventListener('mousedown', (e) => {
      e.preventDefault();
      if (this.mode === 'view') return;
      ta.focus();
      this._openContextAutocomplete(true);
    });

    // "+ Insert Op" helper button
    this.insertOpBtn.addEventListener('mousedown', (e) => {
      e.preventDefault();
      if (this.mode === 'view') return;
      ta.focus();
      this._openOperationAutocomplete(true);
    });

    // Status bar cursor click opens Go-to-Line
    this.sbCursorEl?.addEventListener('click', () => {
      this.openGoToLine();
    });

    // Inline Find & Replace bar events
    this.findToggleReplaceBtn?.addEventListener('click', () => {
      if (this.mode === 'view') return;
      this._setFindReplaceRowVisible(!this.findReplaceVisible);
      if (this.findReplaceVisible) {
        this.replaceInputEl?.focus();
      } else {
        this.findInputEl?.focus();
      }
    });

    this.findInputEl?.addEventListener('input', () => {
      this._updateFindMatches({ scroll: true, select: true });
    });

    this.findInputEl?.addEventListener('keydown', (e) => {
      const mod = (e.ctrlKey || e.metaKey) && !e.altKey;
      const lowerKey = (e.key || '').toLowerCase();
      if (e.key === 'Escape') {
        e.preventDefault();
        this.closeFind();
      } else if (e.key === 'Enter') {
        e.preventDefault();
        if (e.shiftKey) this.findPrev();
        else this.findNext();
      } else if (mod && !e.shiftKey && lowerKey === 'f') {
        e.preventDefault();
        this.findInputEl.select();
      } else if (mod && !e.shiftKey && lowerKey === 'h') {
        e.preventDefault();
        this.openReplace();
      } else if (mod && !e.shiftKey && lowerKey === 'g') {
        e.preventDefault();
        this.openGoToLine();
      } else if (e.key === 'F3' && !e.ctrlKey && !e.metaKey && !e.altKey) {
        e.preventDefault();
        if (e.shiftKey) this.findPrev();
        else this.findNext();
      }
    });

    this.findCaseBtn?.addEventListener('click', () => {
      this.findCaseSensitive = !this.findCaseSensitive;
      this.findCaseBtn.classList.toggle('is-active', this.findCaseSensitive);
      this.findCaseBtn.setAttribute('aria-pressed', String(this.findCaseSensitive));
      this._updateFindMatches({ scroll: true, select: true });
      this.findInputEl?.focus();
    });

    this.findPrevBtn?.addEventListener('click', () => {
      this.findPrev();
      this.findInputEl?.focus();
    });
    this.findNextBtn?.addEventListener('click', () => {
      this.findNext();
      this.findInputEl?.focus();
    });
    this.findCloseBtn?.addEventListener('click', () => this.closeFind());

    this.replaceInputEl?.addEventListener('keydown', (e) => {
      const mod = (e.ctrlKey || e.metaKey) && !e.altKey;
      const lowerKey = (e.key || '').toLowerCase();
      if (e.key === 'Escape') {
        e.preventDefault();
        this.closeFind();
      } else if (e.key === 'Enter' && (e.ctrlKey || e.metaKey) && e.altKey) {
        e.preventDefault();
        this.replaceAll();
      } else if (e.key === 'Enter') {
        e.preventDefault();
        this.replaceCurrent();
      } else if (mod && !e.shiftKey && lowerKey === 'f') {
        e.preventDefault();
        this.openFind();
      } else if (mod && !e.shiftKey && lowerKey === 'g') {
        e.preventDefault();
        this.openGoToLine();
      }
    });

    this.replaceBtn?.addEventListener('click', () => {
      this.replaceCurrent();
      this.replaceInputEl?.focus();
    });
    this.replaceAllBtn?.addEventListener('click', () => {
      this.replaceAll();
      this.replaceInputEl?.focus();
    });

    // Inline Go-to-Line mini-bar events
    this.gotoInputEl?.addEventListener('input', () => {
      this._updateGoToLineHint();
    });
    this.gotoInputEl?.addEventListener('keydown', (e) => {
      const mod = (e.ctrlKey || e.metaKey) && !e.altKey;
      const lowerKey = (e.key || '').toLowerCase();
      if (e.key === 'Escape') {
        e.preventDefault();
        this.closeGoToLine();
      } else if (e.key === 'Enter') {
        e.preventDefault();
        this._submitGoToLine();
      } else if (mod && !e.shiftKey && lowerKey === 'f') {
        e.preventDefault();
        this.openFind();
      } else if (mod && !e.shiftKey && lowerKey === 'h') {
        e.preventDefault();
        this.openReplace();
      }
    });
    this.gotoGoBtn?.addEventListener('click', () => this._submitGoToLine());
    this.gotoCloseBtn?.addEventListener('click', () => this.closeGoToLine());
  }

  _syncScroll() {
    const st = this.textareaEl.scrollTop;
    const sl = this.textareaEl.scrollLeft;
    const scrollChanged = st !== this._lastSyncedScrollTop || sl !== this._lastSyncedScrollLeft;
    this._lastSyncedScrollTop = st;
    this._lastSyncedScrollLeft = sl;
    this.highlightEl.scrollTop = st;
    this.highlightEl.scrollLeft = sl;
    this.gutterEl.scrollTop = st;
    if (scrollChanged) this._clearHoverTooltip();
    if (this.tabSession) this._positionHintBar();
    if (this.acVisible) this._positionAutocomplete();
    if (this.findVisible) this._renderFindHighlights();
  }

  _handleKeyDown(e) {
    const mod = (e.ctrlKey || e.metaKey) && !e.altKey;
    const lowerKey = (e.key || '').toLowerCase();

    // Immediate Compile shortcut (Ctrl+Enter / Cmd+Enter) in Edit mode
    if (mod && !e.shiftKey && e.key === 'Enter' && this.onCompileNow) {
      e.preventDefault();
      this.onCompileNow();
      return;
    }

    // IDE Navigation & Search shortcuts (available in both Edit and View modes)
    if (mod && !e.shiftKey && lowerKey === 'f') {
      e.preventDefault();
      this.openFind();
      return;
    }
    if (mod && !e.shiftKey && lowerKey === 'h') {
      e.preventDefault();
      if (this.mode === 'view') this.openFind();
      else this.openReplace();
      return;
    }
    if (mod && !e.shiftKey && lowerKey === 'g') {
      e.preventDefault();
      this.openGoToLine();
      return;
    }
    if (e.key === 'F8' && !e.ctrlKey && !e.metaKey && !e.altKey) {
      e.preventDefault();
      this.jumpToNextDiagnostic(e.shiftKey ? -1 : 1);
      return;
    }
    if (e.key === 'F3' && !e.ctrlKey && !e.metaKey && !e.altKey && (this.findVisible || (this.findInputEl?.value || '').length > 0)) {
      e.preventDefault();
      if (!this.findVisible) this.openFind();
      if (e.shiftKey) this.findPrev();
      else this.findNext();
      return;
    }

    // F12 Go to Definition & Alt+Left / Alt+Right Navigation History
    if (e.key === 'F12' && !e.ctrlKey && !e.metaKey && !e.altKey) {
      e.preventDefault();
      this.goToDefinitionAtCaret();
      return;
    }
    if (e.altKey && !e.ctrlKey && !e.metaKey && e.key === 'ArrowLeft') {
      e.preventDefault();
      this.navigateBack();
      return;
    }
    if (e.altKey && !e.ctrlKey && !e.metaKey && e.key === 'ArrowRight') {
      e.preventDefault();
      this.navigateForward();
      return;
    }

    if (this.mode === 'view') return;

    // Toggle Line Comment (Ctrl+/ or Cmd+/)
    if (mod && !e.shiftKey && (e.key === '/' || e.code === 'Slash')) {
      e.preventDefault();
      this.toggleComment();
      return;
    }

    // Auto-Format / Auto-Indent (Shift+Alt+F)
    if (e.shiftKey && e.altKey && !e.ctrlKey && !e.metaKey && (lowerKey === 'f' || e.code === 'KeyF')) {
      e.preventDefault();
      this.formatDocument();
      return;
    }

    // Unified Undo / Redo (Ctrl+Z, Ctrl+Y, Ctrl+Shift+Z / Cmd+Z, Cmd+Shift+Z)
    if (mod && lowerKey === 'z' && !e.shiftKey) {
      e.preventDefault();
      this.undo();
      return;
    }
    if (mod && (lowerKey === 'y' || (lowerKey === 'z' && e.shiftKey))) {
      e.preventDefault();
      this.redo();
      return;
    }

    // Record pre-keystroke selection for accurate typing undo snapshots
    this._lastSelStart = this.textareaEl.selectionStart || 0;
    this._lastSelEnd = this.textareaEl.selectionEnd || 0;

    // Ctrl+Space opens full structural context help anywhere
    if ((e.ctrlKey || e.metaKey) && e.code === 'Space') {
      e.preventDefault();
      this._openContextAutocomplete(true);
      return;
    }

    // Autocomplete popup keyboard navigation
    if (this.acVisible) {
      if (e.key === 'ArrowDown') {
        e.preventDefault();
        this.acIndex = (this.acIndex + 1) % this.acItems.length;
        this._renderAutocompleteList();
        return;
      }
      if (e.key === 'ArrowUp') {
        e.preventDefault();
        this.acIndex = (this.acIndex - 1 + this.acItems.length) % this.acItems.length;
        this._renderAutocompleteList();
        return;
      }
      if (e.key === 'Enter' || e.key === 'Tab') {
        e.preventDefault();
        const item = this.acItems[this.acIndex];
        if (item) this._acceptAutocomplete(item);
        return;
      }
      if (e.key === 'Escape') {
        e.preventDefault();
        this._hideAutocomplete();
        return;
      }
    }

    // Active Tab-Stop Session Navigation (Tab / Shift+Tab / Escape)
    if (this.tabSession) {
      if (e.key === 'Tab') {
        e.preventDefault();
        this._jumpTabStop(e.shiftKey ? -1 : 1);
        return;
      }
      if (e.key === 'Escape') {
        e.preventDefault();
        this._exitTabSession(false);
        return;
      }
    }

    // Escape closes inline Go-to-Line or Find & Replace bar when open
    if (e.key === 'Escape') {
      if (this.gotoVisible) {
        e.preventDefault();
        this.closeGoToLine();
        return;
      }
      if (this.findVisible) {
        e.preventDefault();
        this.closeFind();
        return;
      }
    }

    // Universal Tab / Shift+Tab: indent/un-indent in leading whitespace, else hop parameter values in scope
    // Always preventDefault() so Tab / Shift+Tab never accidentally moves focus out of the editor!
    if (e.key === 'Tab') {
      e.preventDefault();
      const s0 = this.textareaEl.selectionStart || 0;
      const s1 = this.textareaEl.selectionEnd || s0;
      const lineStart = this.value.lastIndexOf('\n', s0 - 1) + 1;
      const beforeCaret = this.value.slice(lineStart, s0);
      const inLeadingWs = s0 === s1 && /^[ \t]*$/.test(beforeCaret);

      if (inLeadingWs) {
        if (e.shiftKey) {
          this._unindentCurrentLine();
        } else {
          this._insertRawText('  ');
        }
        return;
      }

      if (this._jumpFieldValueInScope(e.shiftKey ? -1 : 1)) {
        return;
      }

      if (e.shiftKey) {
        this._unindentCurrentLine();
      } else {
        this._insertRawText('  ');
      }
      return;
    }

    // Smart Enter: preserve indentation + extra 2 spaces after '{'
    if (e.key === 'Enter' && !e.ctrlKey && !e.metaKey) {
      const pos = this.textareaEl.selectionStart;
      const lineStart = this.value.lastIndexOf('\n', pos - 1) + 1;
      const lineBefore = this.value.slice(lineStart, pos);
      const indentMatch = lineBefore.match(/^(\s*)/);
      let indent = indentMatch ? indentMatch[1] : '';
      if (lineBefore.trimEnd().endsWith('{')) {
        indent += '  ';
      }
      if (indent.length > 0) {
        e.preventDefault();
        this._insertRawText('\n' + indent);
      }
    }
  }

  _handleInput() {
    this._clearHoverTooltip();
    const newVal = this.textareaEl.value.replace(/\r\n/g, '\n');
    const prevVal = this.lastValue;
    const delta = newVal.length - prevVal.length;
    const caret = this.textareaEl.selectionStart;

    if (newVal !== prevVal) {
      const dir = delta > 0 ? 1 : delta < 0 ? -1 : 0;
      const inserted = delta > 0 ? newVal.slice(Math.max(0, caret - delta), caret) : '';
      const isBoundaryEdit = Math.abs(delta) > 1 || inserted.includes('\n');
      this._pushUndoSnapshot(prevVal, this._lastSelStart, this._lastSelEnd, {
        force: isBoundaryEdit,
        dir,
      });
    }

    this.value = newVal;
    this.lastValue = newVal;
    // Keep keystrokes snappy on large files (>20 KB) by debouncing full symbol extraction
    // while keeping small/typical files instantaneous (<0.2 ms).
    if (newVal.length > 20000) {
      clearTimeout(this._ctxTimer);
      this._ctxTimer = setTimeout(() => {
        this._ctxTimer = null;
        this.programCtx = extractProgramContext(this.value);
      }, 120);
    } else {
      clearTimeout(this._ctxTimer);
      this._ctxTimer = null;
      this.programCtx = extractProgramContext(newVal);
    }

    // 1. Update active Tab-Stop offsets if a session is live
    if (this.tabSession) {
      const cur = this.tabSession.stops[this.tabSession.activeIdx];
      // Check if edit happened inside/adjacent to current parameter value range
      const prevEndAfterDelta = cur.end + delta;
      if (caret >= cur.start && prevEndAfterDelta >= cur.start && caret <= prevEndAfterDelta + 1) {
        cur.end = prevEndAfterDelta;
        for (let j = this.tabSession.activeIdx + 1; j < this.tabSession.stops.length; j++) {
          this.tabSession.stops[j].start += delta;
          this.tabSession.stops[j].end += delta;
        }
        this.tabSession.blockEnd += delta;
        this._updateHintBarContent();
        this._positionHintBar();
      } else {
        this._exitTabSession(false);
      }
    }

    // 2. Check Auto-Expanding Triggers: `<op_name>(` or `<op_name> {`
    if (delta > 0 && !this.tabSession) {
      if (this._tryAutoExpandTrigger(caret)) {
        return; // expansion handled render & onChange
      }
    }

    // 3. Update live structural context-aware Autocomplete
    if (!this.tabSession) {
      const beforeCaret = newVal.slice(Math.max(0, caret - 6), caret);
      const triggerPunct = delta > 0 && (
        /:\s$/.test(beforeCaret) ||
        /\($/.test(beforeCaret) ||
        /,\s$/.test(beforeCaret) ||
        /[:\[]\s*"$/.test(beforeCaret)
      );
      if (delta > 0 || this.acVisible) {
        this._updateAutocompleteAtCaret(caret, triggerPunct);
      } else {
        this._hideAutocomplete();
      }
    }

    this._updateCursorMetrics();
    this.render();
    if (this.findVisible) {
      this._updateFindMatches({ scroll: false, select: false });
    }
    this.onChange(this.value, this.programCtx);
  }

  /**
   * Detects `<op_name>(` or `<op_name> {` immediately before caret and expands the full
   * operation block with pre-filled parameters and live Tab-Tab-Tab navigation.
   */
  _tryAutoExpandTrigger(caret) {
    const lineStart = this.value.lastIndexOf('\n', caret - 1) + 1;
    const linePrefix = this.value.slice(lineStart, caret);
    const lineEndIdx = this.value.indexOf('\n', caret);
    const lineSuffix = this.value.slice(caret, lineEndIdx === -1 ? this.value.length : lineEndIdx);

    // Only auto-expand if rest of line is blank or closing paren/brace
    if (!/^\s*[\)\}]?\s*$/.test(lineSuffix)) return false;

    // Trigger A: `<op_name>(`
    let match = linePrefix.match(/^(\s*)([A-Za-z_][A-Za-z0-9_]*)\($/);
    let triggerKind = 'paren';

    // Trigger B: `<op_name> {`
    if (!match) {
      match = linePrefix.match(/^(\s*)([A-Za-z_][A-Za-z0-9_]*)\s+\{$/);
      triggerKind = 'brace';
    }

    if (!match) return false;

    const indent = match[1];
    const opName = match[2];
    const opSchema = findOperationSchema(this.schema, opName, this.programCtx.flavor);
    if (!opSchema) return false;

    const replaceStart = lineStart + indent.length;
    // Also consume auto-paired ')' or '}' if immediately after caret
    let replaceEnd = caret;
    if (triggerKind === 'paren' && this.value[caret] === ')') replaceEnd = caret + 1;
    if (triggerKind === 'brace' && this.value[caret] === '}') replaceEnd = caret + 1;

    this._expandOperation(opSchema, replaceStart, replaceEnd, indent);
    return true;
  }

  _expandOperation(opSchema, replaceStart, replaceEnd, indent) {
    this._pushUndoSnapshot(
      this.value,
      this.textareaEl.selectionStart || replaceStart,
      this.textareaEl.selectionEnd || replaceEnd,
      { force: true }
    );
    this._hideAutocomplete();
    const params = Array.isArray(opSchema.params) ? opSchema.params : [];
    const innerIndent = indent + '  ';
    const maxKeyLen = params.reduce((mx, pr) => Math.max(mx, pr.name.length), 0);

    const lines = [`${opSchema.name} {`];
    const relativeStops = [];
    let runningOffset = lines[0].length + 1; // +1 for '\n'

    for (const pr of params) {
      const smartVal = this._chooseSmartDefault(opSchema.name, pr);
      const pad = ' '.repeat(Math.max(1, maxKeyLen - pr.name.length + 1));
      const prefix = `${innerIndent}${pr.name}:${pad}`;
      const lineStr = `${prefix}${smartVal}`;
      const valStart = runningOffset + prefix.length;
      const valEnd = valStart + smartVal.length;
      relativeStops.push({ start: valStart, end: valEnd, param: pr });
      lines.push(lineStr);
      runningOffset += lineStr.length + 1;
    }

    lines.push(`${indent}}`);
    const expandedText = lines.join('\n');

    const newVal =
      this.value.slice(0, replaceStart) + expandedText + this.value.slice(replaceEnd);

    this.value = newVal;
    this.lastValue = newVal;
    this.textareaEl.value = newVal;
    this.programCtx = extractProgramContext(newVal);

    if (relativeStops.length > 0) {
      const absStops = relativeStops.map((s) => ({
        start: replaceStart + s.start,
        end: replaceStart + s.end,
        param: s.param,
      }));
      this.tabSession = {
        opName: opSchema.name,
        opSchema,
        blockStart: replaceStart,
        blockEnd: replaceStart + expandedText.length,
        stops: absStops,
        activeIdx: 0,
      };
      this._selectActiveTabStop();
    } else {
      const endPos = replaceStart + expandedText.length;
      this.textareaEl.setSelectionRange(endPos, endPos);
      this._updateCursorMetrics();
      this.render();
    }

    this.onChange(this.value, this.programCtx);
  }

  _chooseSmartDefault(opName, param) {
    const ctx = this.programCtx;

    // 1. Smart tool match from current program's tools {}
    if (param.name === 'tool' || param.unit_type === 'tool') {
      if (ctx.tools.length > 0) {
        const prefs = OP_TOOL_TYPE_PREFS[opName] || [];
        for (const prefType of prefs) {
          const hit = ctx.tools.find((t) => t.type === prefType);
          if (hit) return hit.name;
        }
        if (param.name === 'from_tool' && ctx.tools.length > 1) {
          return ctx.tools[0].name;
        }
        return ctx.tools[0].name;
      }
    }

    // 2. Smart contour/boundary match
    if (param.name === 'contour' || param.name === 'boundary' || param.unit_type === 'contour') {
      if (ctx.contours.length > 0) {
        if (opName === 'pocket' || opName === 'rest_pocket' || opName === 'profile_inside') {
          const pkt = ctx.contours.find((c) => /pocket|cavity|inner/i.test(c));
          if (pkt) return pkt;
        }
        if (opName === 'edge_break' || opName === 'profile_outside') {
          const outer = ctx.contours.find((c) => /outer|profile|part/i.test(c));
          if (outer) return outer;
        }
        return ctx.contours[0];
      }
    }

    // 3. Smart lathe profile match
    if (param.name === 'profile' || param.unit_type === 'profile') {
      if (ctx.profiles.length > 0) {
        if (opName.startsWith('bore_')) {
          const idp = ctx.profiles.find((p) => /^id|bore/i.test(p));
          if (idp) return idp;
        }
        if (opName.startsWith('turn_')) {
          const odp = ctx.profiles.find((p) => /^od|shaft/i.test(p));
          if (odp) return odp;
        }
        return ctx.profiles[0];
      }
    }

    return String(param.default_value || param.placeholder || '0mm');
  }

  _selectActiveTabStop() {
    if (!this.tabSession) return;
    const stop = this.tabSession.stops[this.tabSession.activeIdx];
    if (!stop) return;
    this.textareaEl.focus();
    this.textareaEl.setSelectionRange(stop.start, stop.end);
    this._updateCursorMetrics();
    this._ensureLineVisible(this.activeLine);
    this._updateHintBarContent();
    this.hintBarEl.classList.add('visible');
    this._positionHintBar();
    this.render();
  }

  _jumpTabStop(direction) {
    if (!this.tabSession) return;
    const nextIdx = this.tabSession.activeIdx + direction;
    if (nextIdx >= this.tabSession.stops.length) {
      // Completed all parameters! Place cursor cleanly after closing '}'
      this._exitTabSession(true);
      return;
    }
    if (nextIdx < 0) {
      this.tabSession.activeIdx = 0;
    } else {
      this.tabSession.activeIdx = nextIdx;
    }
    this._selectActiveTabStop();
  }

  _applyChipValue(newVal) {
    if (!this.tabSession) return;
    const idx = this.tabSession.activeIdx;
    const stop = this.tabSession.stops[idx];
    this._pushUndoSnapshot(this.value, stop.start, stop.end, { force: true });
    const delta = newVal.length - (stop.end - stop.start);
    const updated =
      this.value.slice(0, stop.start) + newVal + this.value.slice(stop.end);

    this.value = updated;
    this.lastValue = updated;
    this.textareaEl.value = updated;
    this.programCtx = extractProgramContext(updated);

    stop.end += delta;
    for (let j = idx + 1; j < this.tabSession.stops.length; j++) {
      this.tabSession.stops[j].start += delta;
      this.tabSession.stops[j].end += delta;
    }
    this.tabSession.blockEnd += delta;

    // Auto-advance to next tab stop for effortless chip clicking!
    if (idx < this.tabSession.stops.length - 1) {
      this._jumpTabStop(1);
    } else {
      this._selectActiveTabStop();
    }
    this.onChange(this.value, this.programCtx);
  }

  _checkTabSessionBounds() {
    if (!this.tabSession) return;
    const pos = this.textareaEl.selectionStart;
    // Allow clicking directly onto any stop inside the expanded block to jump to it!
    const clickedIdx = this.tabSession.stops.findIndex(
      (s) => pos >= s.start && pos <= s.end
    );
    if (clickedIdx !== -1) {
      if (clickedIdx !== this.tabSession.activeIdx) {
        this.tabSession.activeIdx = clickedIdx;
        this._updateHintBarContent();
        this._positionHintBar();
      }
      return;
    }
    // Clicked outside the block -> exit cleanly
    if (pos < this.tabSession.blockStart || pos > this.tabSession.blockEnd) {
      this._exitTabSession(false);
    }
  }

  _exitTabSession(moveAfterBlock = false) {
    if (!this.tabSession) return;
    const endPos = this.tabSession.blockEnd;
    this.tabSession = null;
    this.hintBarEl.classList.remove('visible');
    if (moveAfterBlock) {
      this.textareaEl.focus();
      this.textareaEl.setSelectionRange(endPos, endPos);
      this._updateCursorMetrics();
    }
    this.render();
  }

  _updateHintBarContent() {
    if (!this.tabSession) return;
    const { opName, stops, activeIdx } = this.tabSession;
    const stop = stops[activeIdx];
    const pr = stop.param;
    const currentText = this.value.slice(stop.start, stop.end).trim();

    this.phStepEl.textContent = `Param ${activeIdx + 1}/${stops.length}`;
    this.phOpEl.textContent = opName;
    this.phNameEl.textContent = pr.name;
    this.phUnitEl.textContent = `Expected: ${pr.unit_type || 'value'}`;
    this.phReqEl.textContent = pr.required ? 'Required' : 'Optional';
    this.phDescEl.textContent = pr.description || `Set ${pr.name} parameter`;

    // Build clickable chips: enum choices OR declared tools/contours/profiles
    let chips = [];
    if (Array.isArray(pr.choices) && pr.choices.length > 0) {
      chips = pr.choices;
    } else if (pr.name === 'tool' || pr.name === 'from_tool' || pr.unit_type === 'tool') {
      chips = this.programCtx.tools.map((t) => t.name);
    } else if (pr.name === 'contour' || pr.name === 'boundary' || pr.unit_type === 'contour') {
      chips = this.programCtx.contours;
    } else if (pr.name === 'profile' || pr.unit_type === 'profile') {
      chips = this.programCtx.profiles;
    }

    if (chips.length > 0) {
      this.phChipsEl.style.display = 'flex';
      this.phChipsEl.innerHTML = chips
        .map((ch) => {
          const isCur = ch === currentText ? 'is-current' : '';
          return `<button type="button" class="ph-chip ${isCur}" data-value="${escapeHtml(ch)}">${escapeHtml(ch)}</button>`;
        })
        .join('');
    } else {
      this.phChipsEl.style.display = 'none';
      this.phChipsEl.innerHTML = '';
    }
  }

  _positionHintBar() {
    if (!this.tabSession) return;
    const stop = this.tabSession.stops[this.tabSession.activeIdx];
    const { line, col } = this._offsetToLineCol(stop.start);
    const coords = this._lineColToViewportXY(line, col);
    const vpW = this.viewportEl.clientWidth;
    const vpH = this.viewportEl.clientHeight;
    const barW = Math.min(540, Math.max(340, this.hintBarEl.offsetWidth || 440));
    const barH = this.hintBarEl.offsetHeight || 110;

    let top = coords.top + LINE_HEIGHT + 8;
    if (top + barH > vpH - 10) {
      top = Math.max(8, coords.top - barH - 8);
    }
    const left = Math.max(10, Math.min(coords.left, vpW - barW - 10));

    this.hintBarEl.style.top = `${Math.round(top)}px`;
    this.hintBarEl.style.left = `${Math.round(left)}px`;
  }

  /* ===== FULL STRUCTURAL CONTEXT HELP & AUTOCOMPLETE ===== */

  _openContextAutocomplete(forceAll = true) {
    const caret = this.textareaEl.selectionStart;
    this._updateAutocompleteAtCaret(caret, forceAll, { forceOpsOnly: false });
  }

  _openOperationAutocomplete(forceAll = true) {
    const caret = this.textareaEl.selectionStart;
    this._updateAutocompleteAtCaret(caret, forceAll, { forceOpsOnly: true });
  }

  _updateAutocompleteAtCaret(caret, forceAll = false, { forceOpsOnly = false } = {}) {
    const res = getCompletionsAtCaret(this.value, caret, this.schema, this.programCtx, {
      forceAll,
      forceOpsOnly,
    });

    if (res.scope) {
      this.currentScopeBreadcrumb = res.scope.breadcrumb || 'root';
    }

    if (!res.items || res.items.length === 0) {
      this._hideAutocomplete();
      return;
    }

    this.acScope = res.scope;
    this.acReplaceStart = res.replaceStart;
    this.acReplaceEnd = res.replaceEnd;
    this.acItems = res.items;
    this.acIndex = 0;
    this.acHeaderTitleEl.textContent = res.title || 'Context Help';
    this._showAutocomplete();
  }

  _showAutocomplete() {
    this._clearHoverTooltip();
    this.acVisible = true;
    this._renderAutocompleteList();
    this.acPopupEl.classList.add('visible');
    this._positionAutocomplete();
  }

  _hideAutocomplete() {
    this.acVisible = false;
    this.acPopupEl.classList.remove('visible');
  }

  _renderAutocompleteList() {
    this.acListEl.innerHTML = this.acItems
      .map((item, idx) => {
        const sel = idx === this.acIndex ? 'selected' : '';
        const setCls = item.isSet ? 'is-set' : '';
        const nameCls =
          item.kind === 'symbol' ? 'kind-symbol'
            : item.kind === 'choice' ? 'kind-choice'
              : item.kind === 'field' ? 'kind-field'
                : item.kind === 'call' ? 'kind-call'
                  : item.kind === 'snippet' || item.kind === 'block' ? 'kind-snippet'
                    : item.kind === 'param' ? 'kind-param'
                      : '';
        return `
          <div class="ac-item ${sel} ${setCls}" role="option" aria-selected="${idx === this.acIndex}" data-index="${idx}">
            <div class="ac-item-top">
              <span class="ac-name ${nameCls}">${escapeHtml(item.name)}</span>
              <span class="ac-badge ${setCls}">${escapeHtml(item.badge || item.kind)}</span>
            </div>
            ${item.description ? `<div class="ac-desc">${escapeHtml(item.description)}</div>` : ''}
            ${item.paramsPreview ? `<div class="ac-params">${escapeHtml(item.paramsPreview)}</div>` : ''}
          </div>
        `;
      })
      .join('');

    const selectedEl = this.acListEl.querySelector('.ac-item.selected');
    if (selectedEl) {
      selectedEl.scrollIntoView({ block: 'nearest' });
    }
  }

  _positionAutocomplete() {
    const caret = this.textareaEl.selectionStart;
    const { line, col } = this._offsetToLineCol(caret);
    const coords = this._lineColToViewportXY(line, col);
    const vpW = this.viewportEl.clientWidth;
    const vpH = this.viewportEl.clientHeight;
    const popW = Math.min(410, vpW - 20);
    const popH = Math.min(310, this.acPopupEl.offsetHeight || 240);

    let top = coords.top + LINE_HEIGHT + 4;
    if (top + popH > vpH - 8) {
      top = Math.max(8, coords.top - popH - 4);
    }
    const left = Math.max(8, Math.min(coords.left, vpW - popW - 8));

    this.acPopupEl.style.top = `${Math.round(top)}px`;
    this.acPopupEl.style.left = `${Math.round(left)}px`;
  }

  _acceptAutocomplete(item) {
    const lineStart = this.value.lastIndexOf('\n', this.acReplaceStart - 1) + 1;
    const beforeWord = this.value.slice(lineStart, this.acReplaceStart);
    const indentMatch = beforeWord.match(/^(\s*)/);
    const indent = indentMatch ? indentMatch[1] : '';

    // 1. Operation -> full Tab-Tab-Tab block expansion (pushes its own forced undo snapshot)
    if (item.kind === 'op' && item.opSchema) {
      this._expandOperation(item.opSchema, this.acReplaceStart, this.acReplaceEnd, indent);
      return;
    }

    // Record atomic undo snapshot before any autocomplete / context-help insertion
    this._pushUndoSnapshot(
      this.value,
      this.textareaEl.selectionStart || this.acReplaceStart,
      this.textareaEl.selectionEnd || this.acReplaceEnd,
      { force: true }
    );

    // 2. Multi-line / structural block snippet
    if (item.kind === 'snippet' || item.kind === 'block') {
      const raw = item.insertText ?? item.name;
      const reindented = raw.includes('\n')
        ? raw.split('\n').map((ln, idx) => (idx === 0 ? ln : indent + ln)).join('\n')
        : raw;
      const newVal =
        this.value.slice(0, this.acReplaceStart) +
        reindented +
        this.value.slice(this.acReplaceEnd);

      // Smart cursor placement: empty indented body line, first field value, or quoted placeholder name
      let selStart = this.acReplaceStart + reindented.length;
      let selEnd = selStart;
      const emptyBodyIdx = reindented.indexOf(`\n${indent}  \n`);
      const fieldValM = reindented.match(/[A-Za-z_][A-Za-z0-9_]*:\s*([^,\n}]+)/);
      const quoteM = reindented.match(/"([^"]+)"/);
      if (emptyBodyIdx !== -1) {
        selStart = this.acReplaceStart + emptyBodyIdx + 1 + indent.length + 2;
        selEnd = selStart;
      } else if (fieldValM) {
        const valOff = reindented.indexOf(fieldValM[1], fieldValM.index);
        selStart = this.acReplaceStart + valOff;
        selEnd = selStart + fieldValM[1].trimEnd().length;
      } else if (quoteM && !reindented.includes('\n')) {
        selStart = this.acReplaceStart + quoteM.index + 1;
        selEnd = selStart + quoteM[1].length;
      }

      this.value = newVal;
      this.lastValue = newVal;
      this.textareaEl.value = newVal;
      this.textareaEl.focus();
      this.textareaEl.setSelectionRange(selStart, selEnd);
      this.programCtx = extractProgramContext(newVal);
      this._hideAutocomplete();
      this._updateCursorMetrics();
      this.render();
      this.onChange(this.value, this.programCtx);
      return;
    }

    // 3. Field key -> inserts `key: defaultVal` (or `key: ` and auto-opens value menu!)
    if (item.kind === 'field') {
      const ins = item.insertText ?? `${item.name}: ${item.defaultVal || ''}`;
      const newVal =
        this.value.slice(0, this.acReplaceStart) +
        ins +
        this.value.slice(this.acReplaceEnd);

      let selStart = this.acReplaceStart + ins.length;
      let selEnd = selStart;
      if (!item.triggerValues) {
        const colonIdx = ins.indexOf(': ');
        if (colonIdx !== -1 && ins.length > colonIdx + 2) {
          selStart = this.acReplaceStart + colonIdx + 2;
          selEnd = this.acReplaceStart + ins.length;
        }
      }

      this.value = newVal;
      this.lastValue = newVal;
      this.textareaEl.value = newVal;
      this.textareaEl.focus();
      this.textareaEl.setSelectionRange(selStart, selEnd);
      this.programCtx = extractProgramContext(newVal);
      this._hideAutocomplete();
      this._updateCursorMetrics();
      this.render();
      this.onChange(this.value, this.programCtx);

      if (item.triggerValues) {
        this._openContextAutocomplete(true);
      }
      return;
    }

    // 4. Constructor / function call -> inserts `call(...)` and selects first value (or opens args!)
    if (item.kind === 'call') {
      const ins = item.insertText ?? `${item.name}()`;
      const newVal =
        this.value.slice(0, this.acReplaceStart) +
        ins +
        this.value.slice(this.acReplaceEnd);

      let selStart = this.acReplaceStart + ins.length;
      let selEnd = selStart;
      let openArgs = false;
      if (ins.endsWith('()')) {
        selStart = this.acReplaceStart + ins.length - 1;
        selEnd = selStart;
        openArgs = true;
      } else {
        // Select first argument value so user can immediately edit or press Ctrl+Space
        const firstValM = ins.match(/:\s*([^,)\n]+)/);
        if (firstValM) {
          const valOffset = ins.indexOf(firstValM[1], firstValM.index);
          selStart = this.acReplaceStart + valOffset;
          selEnd = selStart + firstValM[1].length;
        }
      }

      this.value = newVal;
      this.lastValue = newVal;
      this.textareaEl.value = newVal;
      this.textareaEl.focus();
      this.textareaEl.setSelectionRange(selStart, selEnd);
      this.programCtx = extractProgramContext(newVal);
      this._hideAutocomplete();
      this._updateCursorMetrics();
      this.render();
      this.onChange(this.value, this.programCtx);

      if (openArgs) {
        this._openContextAutocomplete(true);
      }
      return;
    }

    // 5. Choice / Symbol / Param -> inserts value cleanly (strip outer quotes if already inside "...")
    let ins = item.insertText ?? item.name;
    const inStr = Boolean(this.acScope?.inString);
    if (inStr) {
      ins = ins.replace(/^"(.*)"$/, '$1');
    }
    const delta = ins.length - (this.acReplaceEnd - this.acReplaceStart);
    const newVal =
      this.value.slice(0, this.acReplaceStart) +
      ins +
      this.value.slice(this.acReplaceEnd);
    let nextCaret = this.acReplaceStart + ins.length;
    if (inStr && this.acScope?.hasClosingQuoteAfter) {
      nextCaret += 1; // step cleanly past closing quote
    }

    // Preserve active tabSession offsets when picking a value from Ctrl+Space!
    if (this.tabSession) {
      const curStop = this.tabSession.stops[this.tabSession.activeIdx];
      if (curStop && this.acReplaceStart >= curStop.start && this.acReplaceEnd <= curStop.end + 1) {
        curStop.end += delta;
        for (let j = this.tabSession.activeIdx + 1; j < this.tabSession.stops.length; j++) {
          this.tabSession.stops[j].start += delta;
          this.tabSession.stops[j].end += delta;
        }
        this.tabSession.blockEnd += delta;
      } else {
        this._exitTabSession(false);
      }
    }

    this.value = newVal;
    this.lastValue = newVal;
    this.textareaEl.value = newVal;
    this.textareaEl.focus();
    this.textareaEl.setSelectionRange(nextCaret, nextCaret);
    this.programCtx = extractProgramContext(newVal);
    this._hideAutocomplete();
    this._updateCursorMetrics();
    if (this.tabSession) {
      this._updateHintBarContent();
      this._positionHintBar();
    }
    this.render();
    this.onChange(this.value, this.programCtx);
  }

  _unindentCurrentLine() {
    const start = this.textareaEl.selectionStart || 0;
    const end = this.textareaEl.selectionEnd || start;
    const lineStart = this.value.lastIndexOf('\n', start - 1) + 1;
    const linePrefix = this.value.slice(lineStart, lineStart + 2);
    let removeCount = 0;
    if (linePrefix.startsWith('  ')) removeCount = 2;
    else if (linePrefix.startsWith(' ') || linePrefix.startsWith('\t')) removeCount = 1;
    if (removeCount === 0) return;

    this._pushUndoSnapshot(this.value, start, end, { force: true });
    const newVal = this.value.slice(0, lineStart) + this.value.slice(lineStart + removeCount);
    const nextStart = Math.max(lineStart, start - removeCount);
    const nextEnd = Math.max(nextStart, end - removeCount);
    this.value = newVal;
    this.lastValue = newVal;
    this.textareaEl.value = newVal;
    this.textareaEl.setSelectionRange(nextStart, nextEnd);
    this.programCtx = extractProgramContext(newVal);
    this._updateCursorMetrics();
    this.render();
    if (this.findVisible) {
      this._updateFindMatches({ scroll: false, select: false });
    }
    this.onChange(this.value, this.programCtx);
  }

  /**
   * Extract all direct-level `key: value` (or `name = value` in params{}) ranges inside
   * the innermost enclosing call `(...)` or `{ ... }` block for universal Tab/Shift+Tab hopping.
   */
  _extractFieldValueRangesInScope(source, pos) {
    const n = source.length;
    const stack = [];
    let inStr = false;
    let inLineComment = false;
    let inBlockComment = false;

    for (let i = 0; i < Math.min(pos, n); i++) {
      const ch = source[i];
      const next = source[i + 1];
      if (inLineComment) { if (ch === '\n') inLineComment = false; continue; }
      if (inBlockComment) { if (ch === '*' && next === '/') { inBlockComment = false; i++; } continue; }
      if (inStr) { if (ch === '\\') { i++; continue; } if (ch === '"') inStr = false; continue; }
      if (ch === '/' && next === '/') { inLineComment = true; i++; continue; }
      if (ch === '/' && next === '*') { inBlockComment = true; i++; continue; }
      if (ch === '"') { inStr = true; continue; }
      if (ch === '{' || ch === '(') {
        stack.push({ ch, openOffset: i });
      } else if (ch === '}' || ch === ')') {
        const matchOpen = ch === '}' ? '{' : '(';
        for (let k = stack.length - 1; k >= 0; k--) {
          if (stack[k].ch === matchOpen) { stack.length = k; break; }
        }
      }
    }

    const findMatchingClose = (openOffset, openCh) => {
      const closeCh = openCh === '{' ? '}' : ')';
      let depth = 0;
      let q = false;
      let lc = false;
      let bc = false;
      for (let i = openOffset + 1; i < n; i++) {
        const ch = source[i];
        const next = source[i + 1];
        if (lc) { if (ch === '\n') lc = false; continue; }
        if (bc) { if (ch === '*' && next === '/') { bc = false; i++; } continue; }
        if (q) { if (ch === '\\') { i++; continue; } if (ch === '"') q = false; continue; }
        if (ch === '/' && next === '/') { lc = true; i++; continue; }
        if (ch === '/' && next === '*') { bc = true; i++; continue; }
        if (ch === '"') { q = true; continue; }
        if (ch === closeCh && depth === 0) return i;
        if (ch === '{' || ch === '(' || ch === '[') depth++;
        else if (ch === '}' || ch === ')' || ch === ']') depth = Math.max(0, depth - 1);
      }
      return n;
    };

    const extractNamedValues = (openOffset, closeOffset, sepChar = ':') => {
      const ranges = [];
      let depth = 0;
      let q = false;
      let lc = false;
      let bc = false;
      let i = openOffset + 1;

      while (i < closeOffset) {
        const ch = source[i];
        const next = source[i + 1];
        if (lc) { if (ch === '\n') lc = false; i++; continue; }
        if (bc) { if (ch === '*' && next === '/') { bc = false; i += 2; continue; } i++; continue; }
        if (q) { if (ch === '\\') { i += 2; continue; } if (ch === '"') q = false; i++; continue; }
        if (ch === '/' && next === '/') { lc = true; i += 2; continue; }
        if (ch === '/' && next === '*') { bc = true; i += 2; continue; }
        if (ch === '"') { q = true; i++; continue; }

        if (ch === '{' || ch === '(' || ch === '[') { depth++; i++; continue; }
        if (ch === '}' || ch === ')' || ch === ']') { depth = Math.max(0, depth - 1); i++; continue; }

        if (depth === 0 && /[A-Za-z_]/.test(ch)) {
          const ks = i;
          while (i < closeOffset && /[A-Za-z0-9_]/.test(source[i])) i++;
          const key = source.slice(ks, i);
          let j = i;
          while (j < closeOffset && (source[j] === ' ' || source[j] === '\t')) j++;
          if (source[j] === sepChar && !(sepChar === '=' && source[j + 1] === '=')) {
            let vs = j + 1;
            while (vs < closeOffset && (source[vs] === ' ' || source[vs] === '\t')) vs++;
            let ve = vs;
            let vd = 0;
            let vq = false;
            while (ve < closeOffset) {
              const vc = source[ve];
              const vn = source[ve + 1];
              if (vq) {
                if (vc === '\\') { ve += 2; continue; }
                if (vc === '"') vq = false;
                ve++;
                continue;
              }
              if (vc === '"') { vq = true; ve++; continue; }
              if (vd === 0 && (vc === ',' || vc === '\n' || (vc === '/' && (vn === '/' || vn === '*')))) {
                break;
              }
              if (vc === '{' || vc === '(' || vc === '[') vd++;
              else if (vc === '}' || vc === ')' || vc === ']') {
                if (vd === 0) break;
                vd--;
              }
              ve++;
            }
            while (ve > vs && (source[ve - 1] === ' ' || source[ve - 1] === '\t' || source[ve - 1] === '\r')) ve--;
            if (ve > vs) {
              ranges.push({ key, start: vs, end: ve });
            }
            i = ve;
            continue;
          }
          continue;
        }
        i++;
      }
      return ranges;
    };

    // Walk from innermost open delimiter outward: prefer enclosing call (...) with named args, else enclosing { ... }
    for (let k = stack.length - 1; k >= 0; k--) {
      const frame = stack[k];
      const closeOffset = findMatchingClose(frame.openOffset, frame.ch);
      if (frame.ch === '(') {
        const ranges = extractNamedValues(frame.openOffset, closeOffset, ':');
        if (ranges.length > 0) {
          return { containerKind: 'call', openOffset: frame.openOffset, closeOffset, ranges };
        }
      } else if (frame.ch === '{') {
        let ranges = extractNamedValues(frame.openOffset, closeOffset, ':');
        if (ranges.length === 0) {
          // Support `params { key = value }` blocks too!
          ranges = extractNamedValues(frame.openOffset, closeOffset, '=');
        }
        if (ranges.length > 0) {
          return { containerKind: 'block', openOffset: frame.openOffset, closeOffset, ranges };
        }
      }
    }

    return { containerKind: null, openOffset: -1, closeOffset: -1, ranges: [] };
  }

  _jumpFieldValueInScope(direction) {
    const s0 = this.textareaEl.selectionStart || 0;
    const s1 = this.textareaEl.selectionEnd || s0;
    const info = this._extractFieldValueRangesInScope(this.value, s0);
    const { ranges, containerKind, closeOffset } = info;
    if (!ranges || ranges.length === 0) return false;

    let targetStart = -1;
    let targetEnd = -1;

    if (direction > 0) {
      const next = ranges.find((r) => r.start > s1);
      if (next) {
        targetStart = next.start;
        targetEnd = next.end;
      } else if (containerKind === 'call' && closeOffset >= 0 && closeOffset < this.value.length) {
        // Past the last argument in a call (...): step cleanly right after closing ')'
        targetStart = Math.min(this.value.length, closeOffset + 1);
        targetEnd = targetStart;
      } else {
        // Wrap cleanly back to first field in block
        targetStart = ranges[0].start;
        targetEnd = ranges[0].end;
      }
    } else {
      let prev = null;
      for (let i = ranges.length - 1; i >= 0; i--) {
        if (ranges[i].end < s0) {
          prev = ranges[i];
          break;
        }
      }
      if (prev) {
        targetStart = prev.start;
        targetEnd = prev.end;
      } else {
        const last = ranges[ranges.length - 1];
        targetStart = last.start;
        targetEnd = last.end;
      }
    }

    if (targetStart < 0) return false;
    const { line } = this._offsetToLineCol(targetStart);
    const keepTop = this._isLineComfortablyVisible(line) ? this.textareaEl.scrollTop : null;
    this.textareaEl.focus({ preventScroll: true });
    this.textareaEl.setSelectionRange(targetStart, targetEnd);
    this._updateCursorMetrics();
    if (keepTop !== null) {
      this.textareaEl.scrollTop = keepTop;
      this._syncScroll();
    } else {
      this._ensureLineVisible(line);
    }
    this.render();
    return true;
  }

  _insertRawText(str) {
    const start = this.textareaEl.selectionStart;
    const end = this.textareaEl.selectionEnd;
    this._pushUndoSnapshot(this.value, start, end, { force: true });
    const newVal = this.value.slice(0, start) + str + this.value.slice(end);
    const nextPos = start + str.length;
    this.value = newVal;
    this.lastValue = newVal;
    this.textareaEl.value = newVal;
    this.textareaEl.setSelectionRange(nextPos, nextPos);
    this.programCtx = extractProgramContext(newVal);
    this._updateCursorMetrics();
    this.render();
    if (this.findVisible) {
      this._updateFindMatches({ scroll: false, select: false });
    }
    this.onChange(this.value, this.programCtx);
  }

  /* ===== GO TO DEFINITION, HOVER PEEK & NAVIGATION HISTORY ===== */

  _getDefinitions() {
    if (this._defsCacheSource !== this.value) {
      this._defsCacheSource = this.value;
      this._defsCache = extractDefinitions(this.value);
    }
    return this._defsCache;
  }

  _clientXYToOffset(clientX, clientY) {
    const rect = this.viewportEl.getBoundingClientRect();
    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    const x = clientX - rect.left + scroller.scrollLeft - PAD_LEFT;
    const y = clientY - rect.top + scroller.scrollTop - PAD_TOP;
    if (x < 0 || y < 0) return -1;

    const lineIdx = Math.floor(y / LINE_HEIGHT);
    const lines = this.value.split('\n');
    if (lineIdx < 0 || lineIdx >= lines.length) return -1;

    const colIdx = Math.floor(x / Math.max(4, this.charWidth));
    if (colIdx < 0 || colIdx > lines[lineIdx].length) return -1;

    return this._lineColToOffset(lineIdx + 1, colIdx + 1);
  }

  _setDefPointer(on) {
    this.textareaEl?.classList.toggle('is-def-pointer', Boolean(on));
    this.highlightEl?.classList.toggle('is-def-pointer', Boolean(on));
  }

  _clearHoverTooltip() {
    if (this._hoverTimer) {
      clearTimeout(this._hoverTimer);
      this._hoverTimer = null;
    }
    if (this._tooltipHideTimer) {
      clearTimeout(this._tooltipHideTimer);
      this._tooltipHideTimer = null;
    }
    this._isMouseInTooltip = false;
    this._activeHoverInfo = null;
    this._setDefPointer(false);
    this.defUnderlineEl?.classList.remove('visible');
    this.defTooltipEl?.classList.remove('visible', 'is-interactive');
  }

  _findAutoDefaultDiffAt(line, col0) {
    if (!this._autoDefaultsIndex || this.value !== this._autoDefaultsSource) return null;
    const spans = this._autoDefaultsIndex.diffSpansByLine.get(line);
    if (!spans || spans.length === 0) return null;
    for (const sp of spans) {
      if (col0 >= sp.startCol && col0 <= sp.endCol) {
        return sp;
      }
    }
    return null;
  }

  _applyAutoDefaultOmit(lineNum, key, opKind) {
    if (this.mode !== 'edit') return;
    const { source: next, changed } = removeParamFromOpLine(this.value, lineNum, key, { opKind });
    this._clearHoverTooltip();
    if (!changed || next === this.value) return;
    const prevTop = this.textareaEl.scrollTop;
    const prevLeft = this.textareaEl.scrollLeft;
    this.setValue(next, { silent: false, keepHistory: true });
    this.textareaEl.scrollTop = prevTop;
    this.textareaEl.scrollLeft = prevLeft;
    this._syncScroll();
    this.textareaEl.focus({ preventScroll: true });
    if (this.onAutoDefaultOmitted) {
      this.onAutoDefaultOmitted(lineNum, key, opKind);
    }
  }

  _renderAutoDefaultHoverHtml(adMatch, hasAbove) {
    if (!adMatch?.diff) return { html: '', interactive: false };
    const { op, diff } = adMatch;
    const verdictCls = `is-${diff.verdict || 'custom'}`;
    const deltaText = formatAutoDefaultDelta(diff);
    const canOmit = this.mode === 'edit' && diff.source_origin === 'op';
    const originLabel =
      diff.source_origin === 'step_default'
        ? 'Inherited from step defaults'
        : diff.source_origin === 'setup_default'
          ? 'Inherited from setup defaults'
          : '';

    const html = `
      <div class="ad-hover-card${hasAbove ? ' has-above' : ''}">
        <div class="ad-hover-top">
          <span class="ad-hover-key">${escapeHtml(diff.key)}</span>
          <span class="ad-hover-verdict ${verdictCls}">${escapeHtml(deltaText)}</span>
        </div>
        <div class="ad-hover-compare">
          <span class="ad-cmp-item"><span class="ad-cmp-lbl">Yours:</span> <strong>${escapeHtml(diff.user_value || '—')}</strong></span>
          <span class="ad-cmp-vs">vs</span>
          <span class="ad-cmp-item"><span class="ad-cmp-lbl">ClearNC Auto:</span> <strong>${escapeHtml(diff.auto_value || '—')}</strong></span>
        </div>
        ${diff.reason ? `<div class="ad-hover-reason">${escapeHtml(diff.reason)}</div>` : ''}
        ${
          canOmit
            ? `<div class="ad-hover-actions">
                 <button type="button" class="ad-omit-btn" data-ad-omit-line="${op.source_line}" data-ad-omit-key="${escapeHtml(diff.key)}" data-ad-omit-op="${escapeHtml(op.op_kind || '')}">Omit &amp; Use Auto</button>
               </div>`
            : originLabel
              ? `<div class="ad-hover-origin">${escapeHtml(originLabel)}</div>`
              : ''
        }
      </div>
    `;
    return { html, interactive: canOmit };
  }

  _renderDiagnosticsHoverHtml(lineDiags) {
    if (!Array.isArray(lineDiags) || lineDiags.length === 0) return '';
    return lineDiags
      .map((d) => {
        const isErr = d?.severity === 'error';
        const sevLabel = isErr ? 'ERROR' : 'WARNING';
        const code = d?.code ? ` ${d.code}` : '';
        return `
          <div class="def-peek-diag ${isErr ? 'is-error' : 'is-warn'}">
            <div class="def-peek-top">
              <span class="def-peek-kind ${isErr ? 'is-error' : 'is-warn'}">${escapeHtml(sevLabel + code)}</span>
              ${d?.rule ? `<span class="def-peek-meta">${escapeHtml(d.rule)}</span>` : ''}
            </div>
            <div class="def-peek-detail">${escapeHtml(d?.message || '')}</div>
            ${d?.hint ? `<div class="def-peek-hint">Hint: ${escapeHtml(d.hint)}</div>` : ''}
          </div>
        `;
      })
      .join('');
  }

  _positionTooltipAt(topPx, leftPx, { gap = 6 } = {}) {
    if (!this.defTooltipEl) return;
    this.defTooltipEl.classList.add('visible');
    const vpW = this.viewportEl.clientWidth;
    const vpH = this.viewportEl.clientHeight;
    const tipW = Math.min(460, this.defTooltipEl.offsetWidth || 320);
    const tipH = this.defTooltipEl.offsetHeight || 64;
    let tipTop = topPx - tipH - gap;
    if (tipTop < 6) tipTop = Math.min(vpH - tipH - 6, topPx + LINE_HEIGHT + gap);
    const tipLeft = Math.max(8, Math.min(leftPx, vpW - tipW - 8));
    this.defTooltipEl.style.top = `${Math.round(Math.max(4, tipTop))}px`;
    this.defTooltipEl.style.left = `${Math.round(tipLeft)}px`;
  }

  _showDiagnosticTooltipForLine(line, lineDiags, leftPx = 12) {
    if (!this.defTooltipEl || !lineDiags?.length) return;
    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    const topPx = PAD_TOP + (line - 1) * LINE_HEIGHT - scroller.scrollTop;
    this.defUnderlineEl?.classList.remove('visible');
    this.defTooltipEl.classList.remove('is-interactive');
    this.defTooltipEl.innerHTML = this._renderDiagnosticsHoverHtml(lineDiags);
    this._positionTooltipAt(topPx, leftPx);
  }

  _showHoverAt(clientX, clientY, ctrlHeld) {
    const offset = this._clientXYToOffset(clientX, clientY);
    if (offset < 0) {
      this._clearHoverTooltip();
      return;
    }
    const hoveredLoc = this._offsetToLineCol(offset);
    const lineDiags = this.diagnosticsByLine.get(hoveredLoc.line) || [];
    const adMatch = ctrlHeld ? null : this._findAutoDefaultDiffAt(hoveredLoc.line, hoveredLoc.col - 1);
    const defs = this._getDefinitions();
    const info = resolveHoverInfo(this.value, offset, this.schema, defs, this.programCtx?.flavor);
    if (!info && lineDiags.length === 0 && !adMatch) {
      this._clearHoverTooltip();
      return;
    }

    this._activeHoverInfo = info || null;
    const isLink = Boolean(ctrlHeld && info?.navigable);
    this._setDefPointer(isLink);

    const anchorLoc = adMatch
      ? { line: hoveredLoc.line, col: adMatch.startCol + 1 }
      : info
        ? this._offsetToLineCol(info.tokenStart)
        : hoveredLoc;
    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    const topPx = PAD_TOP + (anchorLoc.line - 1) * LINE_HEIGHT - scroller.scrollTop;
    const leftPx = PAD_LEFT + (anchorLoc.col - 1) * this.charWidth - scroller.scrollLeft;

    if (isLink && info && this.defUnderlineEl) {
      const tokLen = Math.max(1, info.tokenEnd - info.tokenStart);
      this.defUnderlineEl.style.top = `${Math.round(topPx + LINE_HEIGHT - 2)}px`;
      this.defUnderlineEl.style.left = `${Math.round(leftPx)}px`;
      this.defUnderlineEl.style.width = `${Math.round(tokLen * this.charWidth)}px`;
      this.defUnderlineEl.classList.add('visible');
    } else {
      this.defUnderlineEl?.classList.remove('visible');
    }

    if (this.defTooltipEl) {
      const diagHtml = this._renderDiagnosticsHoverHtml(lineDiags);
      const adRendered = this._renderAutoDefaultHoverHtml(adMatch, Boolean(diagHtml));
      // When hovering an explicit param diff, show the compact Auto-Defaults diff card directly
      // (without stacking redundant generic schema boilerplate underneath).
      const infoHtml = !adRendered.html && info
        ? `
          <div class="def-peek-info${diagHtml ? ' has-diag-above' : ''}">
            <div class="def-peek-top">
              <span class="def-peek-kind">${escapeHtml(info.kind)}</span>
              <span class="def-peek-title">${escapeHtml(info.title)}</span>
            </div>
            ${info.detail ? `<div class="def-peek-detail">${escapeHtml(info.detail)}</div>` : ''}
            ${info.meta ? `<div class="def-peek-meta">${escapeHtml(info.meta)}</div>` : ''}
          </div>
        `
        : '';
      this.defTooltipEl.classList.toggle('is-interactive', Boolean(adRendered.interactive));
      this.defTooltipEl.innerHTML = `${diagHtml}${adRendered.html}${infoHtml}`;
      this._positionTooltipAt(topPx, leftPx, { gap: adRendered.interactive ? 2 : 6 });
    }
  }

  _tryCtrlClickAt(clientX, clientY) {
    const offset = this._clientXYToOffset(clientX, clientY);
    if (offset < 0) return false;
    const hit = resolveDefinitionAtOffset(this.value, offset, this._getDefinitions());
    if (hit && hit.def && !hit.isSelf) {
      const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
      const { line, col } = this._offsetToLineCol(hit.tokenStart);
      this._jumpToDefinition(hit.def, {
        line,
        col,
        start: hit.tokenStart,
        end: hit.tokenEnd,
        scrollTop: scroller.scrollTop,
      });
      return true;
    }
    return false;
  }

  goToDefinitionAtCaret() {
    const offset = this.textareaEl.selectionStart || 0;
    const hit = resolveDefinitionAtOffset(this.value, offset, this._getDefinitions());
    if (hit && hit.def && !hit.isSelf) {
      this._jumpToDefinition(hit.def);
      return true;
    }
    return false;
  }

  _currentNavLocation() {
    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    return {
      line: this.activeLine,
      col: this.activeCol,
      start: this.textareaEl.selectionStart || 0,
      end: this.textareaEl.selectionEnd || 0,
      scrollTop: scroller.scrollTop,
    };
  }

  _jumpToDefinition(def, originLoc = null) {
    if (!def) return;
    this._navBackStack.push(originLoc || this._currentNavLocation());
    if (this._navBackStack.length > 50) this._navBackStack.shift();
    this._navForwardStack = [];
    this._navigateToLocation({
      line: def.line,
      col: def.col,
      start: def.start,
      end: def.end,
      scrollTop: null,
    }, { flash: true });
  }

  navigateBack() {
    if (this._navBackStack.length === 0) return false;
    this._navForwardStack.push(this._currentNavLocation());
    if (this._navForwardStack.length > 50) this._navForwardStack.shift();
    const target = this._navBackStack.pop();
    this._navigateToLocation(target, { flash: true });
    return true;
  }

  navigateForward() {
    if (this._navForwardStack.length === 0) return false;
    this._navBackStack.push(this._currentNavLocation());
    if (this._navBackStack.length > 50) this._navBackStack.shift();
    const target = this._navForwardStack.pop();
    this._navigateToLocation(target, { flash: true });
    return true;
  }

  _navigateToLocation(loc, { flash = false } = {}) {
    if (!loc) return;
    this._clearHoverTooltip();
    this._hideAutocomplete();
    this._exitTabSession(false);

    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    const alreadyVisible = loc.scrollTop == null && this._isLineComfortablyVisible(loc.line);
    const targetTop = alreadyVisible
      ? scroller.scrollTop
      : loc.scrollTop != null
        ? loc.scrollTop
        : Math.max(0, (loc.line - 1) * LINE_HEIGHT - this.viewportEl.clientHeight * 0.35);

    if (flash) {
      this.jumpFlashLine = loc.line;
      if (this._jumpFlashTimer) clearTimeout(this._jumpFlashTimer);
      this._jumpFlashTimer = setTimeout(() => {
        this.jumpFlashLine = -1;
        this._jumpFlashTimer = null;
        this.render();
      }, 900);
    }

    if (this.mode === 'view') {
      this.activeLine = loc.line;
      this.activeCol = loc.col || 1;
      if (!alreadyVisible) {
        this.highlightEl.scrollTop = targetTop;
        this.gutterEl.scrollTop = targetTop;
      }
      this.render();
    } else {
      const maxLen = this.value.length;
      const s0 = Math.max(0, Math.min(loc.start ?? this._lineColToOffset(loc.line, loc.col || 1), maxLen));
      const s1 = Math.max(s0, Math.min(loc.end ?? s0, maxLen));
      this.textareaEl.focus({ preventScroll: true });
      this.textareaEl.setSelectionRange(s0, s1);
      this.textareaEl.scrollTop = targetTop;
      this._updateCursorMetrics();
      this.render();
      this._syncScroll();
      requestAnimationFrame(() => {
        this.textareaEl.scrollTop = targetTop;
        this._syncScroll();
      });
    }
  }

  /* ===== INLINE FIND & REPLACE, GO-TO-LINE, COMMENT TOGGLE, FORMAT, VIEW STATE & DIAGNOSTICS ===== */

  _getSingleLineSelection() {
    if (this.mode !== 'edit' || !this.textareaEl) return '';
    const s0 = this.textareaEl.selectionStart || 0;
    const s1 = this.textareaEl.selectionEnd || 0;
    if (s1 <= s0) return '';
    const sel = this.value.slice(s0, s1);
    if (sel.includes('\n') || sel.length > 200) return '';
    return sel;
  }

  _setFindReplaceRowVisible(visible) {
    const show = Boolean(visible) && this.mode !== 'view';
    this.findReplaceVisible = show;
    this.findBarEl?.classList.toggle('has-replace', show);
    if (this.findToggleReplaceBtn) {
      this.findToggleReplaceBtn.innerHTML = show ? '&#9662;' : '&#9656;';
      this.findToggleReplaceBtn.setAttribute('aria-expanded', String(show));
    }
  }

  openFind() {
    if (this.gotoVisible) this.closeGoToLine({ restoreFocus: false });
    this._hideAutocomplete();
    this.findVisible = true;
    this._setFindReplaceRowVisible(false);
    this.findBarEl?.classList.add('visible');

    const sel = this._getSingleLineSelection();
    if (sel && this.findInputEl) {
      this.findInputEl.value = sel;
    }
    this._updateFindMatches({ scroll: true, select: false });
    if (this.findInputEl) {
      this.findInputEl.focus();
      this.findInputEl.select();
    }
  }

  openReplace() {
    if (this.mode === 'view') {
      this.openFind();
      return;
    }
    if (this.gotoVisible) this.closeGoToLine({ restoreFocus: false });
    this._hideAutocomplete();
    this.findVisible = true;
    this._setFindReplaceRowVisible(true);
    this.findBarEl?.classList.add('visible');

    const sel = this._getSingleLineSelection();
    if (sel && this.findInputEl) {
      this.findInputEl.value = sel;
    }
    this._updateFindMatches({ scroll: true, select: false });

    if (!sel && this.findInputEl?.value && this.replaceInputEl) {
      this.replaceInputEl.focus();
      this.replaceInputEl.select();
    } else if (this.findInputEl) {
      this.findInputEl.focus();
      this.findInputEl.select();
    }
  }

  closeFind({ restoreFocus = true } = {}) {
    if (!this.findVisible) return;
    this.findVisible = false;
    this.findReplaceVisible = false;
    this.findMatches = [];
    this.findActiveIdx = -1;
    this.findBarEl?.classList.remove('visible', 'has-replace');
    if (this.findLayerEl) this.findLayerEl.innerHTML = '';
    if (restoreFocus && this.mode === 'edit' && this.textareaEl) {
      this.textareaEl.focus({ preventScroll: true });
    }
  }

  _updateFindMatches({ scroll = false, select = false, preferFromOffset = null } = {}) {
    const query = this.findInputEl?.value || '';
    this.findMatches = [];
    this.findActiveIdx = -1;

    if (query.length > 0) {
      const haystack = this.findCaseSensitive ? this.value : this.value.toLowerCase();
      const needle = this.findCaseSensitive ? query : query.toLowerCase();
      const qLen = needle.length;
      let idx = haystack.indexOf(needle, 0);
      while (idx !== -1) {
        this.findMatches.push({ start: idx, end: idx + qLen });
        idx = haystack.indexOf(needle, idx + qLen);
      }

      if (this.findMatches.length > 0) {
        const anchor =
          preferFromOffset != null
            ? preferFromOffset
            : this.mode === 'edit'
              ? (this.textareaEl.selectionStart || 0)
              : this._lineColToOffset(this.activeLine, 1);
        let best = this.findMatches.findIndex((m) => m.start >= anchor);
        if (best === -1) best = 0;
        this.findActiveIdx = best;
      }
    }

    this._updateFindCounter();
    if (this.findActiveIdx !== -1 && (scroll || select)) {
      this._selectFindMatch(this.findActiveIdx, { scroll, select });
    } else {
      this._renderFindHighlights();
    }
  }

  _updateFindCounter() {
    const query = this.findInputEl?.value || '';
    const count = this.findMatches.length;
    if (this.findCountEl) {
      if (!query) {
        this.findCountEl.textContent = '';
        this.findCountEl.classList.remove('is-empty');
      } else if (count === 0) {
        this.findCountEl.textContent = '0 matches';
        this.findCountEl.classList.add('is-empty');
      } else {
        this.findCountEl.textContent = `${this.findActiveIdx + 1} / ${count}`;
        this.findCountEl.classList.remove('is-empty');
      }
    }
    const noMatches = count === 0;
    if (this.findPrevBtn) this.findPrevBtn.disabled = noMatches;
    if (this.findNextBtn) this.findNextBtn.disabled = noMatches;
    if (this.replaceBtn) this.replaceBtn.disabled = noMatches || this.mode === 'view';
    if (this.replaceAllBtn) this.replaceAllBtn.disabled = noMatches || this.mode === 'view';
  }

  _selectFindMatch(idx, { scroll = true, select = true, focusEditor = false } = {}) {
    if (idx < 0 || idx >= this.findMatches.length) return false;
    this.findActiveIdx = idx;
    const match = this.findMatches[idx];
    const { line, col } = this._offsetToLineCol(match.start);
    const matchLen = Math.max(1, match.end - match.start);

    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    const vpW = this.viewportEl?.clientWidth || 0;
    const vpH = this.viewportEl?.clientHeight || 0;

    let targetTop = scroller.scrollTop;
    let targetLeft = scroller.scrollLeft;

    if (scroll && vpH > 0) {
      if (!this._isLineComfortablyVisible(line)) {
        targetTop = Math.max(0, (line - 1) * LINE_HEIGHT - vpH * 0.35);
      }
      const matchLeft = PAD_LEFT + (col - 1) * this.charWidth;
      const matchRight = matchLeft + matchLen * this.charWidth;
      if (vpW > 80) {
        if (matchLeft < targetLeft + 24) {
          targetLeft = Math.max(0, matchLeft - 32);
        } else if (matchRight > targetLeft + vpW - 32) {
          targetLeft = Math.max(0, matchRight - vpW + 48);
        }
      }
    }

    if (this.mode === 'view') {
      this.activeLine = line;
      this.activeCol = col;
      if (scroll) {
        this.highlightEl.scrollTop = targetTop;
        this.highlightEl.scrollLeft = targetLeft;
        this.gutterEl.scrollTop = targetTop;
      }
      this.render();
    } else {
      if (select) {
        if (focusEditor) {
          this.textareaEl.focus({ preventScroll: true });
        }
        this.textareaEl.setSelectionRange(match.start, match.end);
        this._updateCursorMetrics();
      }
      if (scroll) {
        this.textareaEl.scrollTop = targetTop;
        this.textareaEl.scrollLeft = targetLeft;
      }
      this.render();
      this._syncScroll();
      if (scroll && typeof requestAnimationFrame === 'function') {
        requestAnimationFrame(() => {
          this.textareaEl.scrollTop = targetTop;
          this.textareaEl.scrollLeft = targetLeft;
          this._syncScroll();
        });
      }
    }

    this._updateFindCounter();
    this._renderFindHighlights();
    return true;
  }

  _renderFindHighlights() {
    if (!this.findLayerEl) return;
    if (!this.findVisible || this.findMatches.length === 0) {
      this.findLayerEl.innerHTML = '';
      return;
    }

    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    const st = scroller.scrollTop || 0;
    const sl = scroller.scrollLeft || 0;
    const vpH = this.viewportEl?.clientHeight || 600;
    const cw = Math.max(4, this.charWidth);

    // Build line start offsets once for fast O(log N) offset->(line, col)
    const lineStarts = [0];
    for (let i = 0; i < this.value.length; i++) {
      if (this.value.charCodeAt(i) === 10) lineStarts.push(i + 1);
    }
    const offsetToLC = (off) => {
      let lo = 0;
      let hi = lineStarts.length - 1;
      while (lo < hi) {
        const mid = (lo + hi + 1) >> 1;
        if (lineStarts[mid] <= off) lo = mid;
        else hi = mid - 1;
      }
      return { line: lo + 1, col: off - lineStarts[lo] + 1 };
    };

    const parts = [];
    for (let i = 0; i < this.findMatches.length; i++) {
      const m = this.findMatches[i];
      const { line, col } = offsetToLC(m.start);
      const top = PAD_TOP + (line - 1) * LINE_HEIGHT - st;
      if (top + LINE_HEIGHT < 0 || top > vpH) continue;
      const left = PAD_LEFT + (col - 1) * cw - sl;
      const width = Math.max(4, (m.end - m.start) * cw);
      const curCls = i === this.findActiveIdx ? ' is-current' : '';
      parts.push(
        `<div class="ef-match-box${curCls}" style="top:${Math.round(top)}px;left:${Math.round(left)}px;width:${Math.round(width)}px;height:${LINE_HEIGHT}px;"></div>`
      );
    }
    this.findLayerEl.innerHTML = parts.join('');
  }

  findNext() {
    if (this.findMatches.length === 0) {
      this._updateFindMatches({ scroll: true, select: true });
      return this.findMatches.length > 0;
    }
    const nextIdx = (this.findActiveIdx + 1) % this.findMatches.length;
    return this._selectFindMatch(nextIdx, { scroll: true, select: true });
  }

  findPrev() {
    if (this.findMatches.length === 0) {
      this._updateFindMatches({ scroll: true, select: true });
      return this.findMatches.length > 0;
    }
    const prevIdx =
      (this.findActiveIdx - 1 + this.findMatches.length) % this.findMatches.length;
    return this._selectFindMatch(prevIdx, { scroll: true, select: true });
  }

  replaceCurrent() {
    if (this.mode === 'view') return false;
    if (this.findMatches.length === 0) {
      this._updateFindMatches({ scroll: false, select: false });
      if (this.findMatches.length === 0) return false;
    }

    const idx = this.findActiveIdx >= 0 && this.findActiveIdx < this.findMatches.length
      ? this.findActiveIdx
      : 0;
    const match = this.findMatches[idx];
    const replacement = this.replaceInputEl?.value ?? '';

    this._pushUndoSnapshot(
      this.value,
      this.textareaEl.selectionStart || match.start,
      this.textareaEl.selectionEnd || match.end,
      { force: true }
    );
    this._exitTabSession(false);
    this._hideAutocomplete();

    const newVal =
      this.value.slice(0, match.start) + replacement + this.value.slice(match.end);
    const nextCaret = match.start + replacement.length;

    this.value = newVal;
    this.lastValue = newVal;
    this.textareaEl.value = newVal;
    this.programCtx = extractProgramContext(newVal);
    this.textareaEl.setSelectionRange(nextCaret, nextCaret);
    this._updateCursorMetrics();
    this.render();

    this._updateFindMatches({
      scroll: true,
      select: true,
      preferFromOffset: nextCaret,
    });
    this.onChange(this.value, this.programCtx);
    return true;
  }

  replaceAll() {
    if (this.mode === 'view') return 0;
    if (this.findMatches.length === 0) {
      this._updateFindMatches({ scroll: false, select: false });
      if (this.findMatches.length === 0) return 0;
    }

    const replacement = this.replaceInputEl?.value ?? '';
    const count = this.findMatches.length;
    const prevSelStart = this.textareaEl.selectionStart || 0;
    const prevSelEnd = this.textareaEl.selectionEnd || prevSelStart;

    this._pushUndoSnapshot(this.value, prevSelStart, prevSelEnd, { force: true });
    this._exitTabSession(false);
    this._hideAutocomplete();

    let out = '';
    let prev = 0;
    for (const m of this.findMatches) {
      out += this.value.slice(prev, m.start) + replacement;
      prev = m.end;
    }
    out += this.value.slice(prev);

    this.value = out;
    this.lastValue = out;
    this.textareaEl.value = out;
    this.programCtx = extractProgramContext(out);

    const clamped = Math.min(prevSelStart, out.length);
    this.textareaEl.setSelectionRange(clamped, clamped);
    this._updateCursorMetrics();
    this.render();
    this._updateFindMatches({ scroll: false, select: false });
    this.onChange(this.value, this.programCtx);
    return count;
  }

  /* ===== GO TO LINE MINI-BAR ===== */

  openGoToLine() {
    if (this.findVisible) this.closeFind({ restoreFocus: false });
    this._hideAutocomplete();
    this.gotoVisible = true;
    this.gotoBarEl?.classList.add('visible');

    const totalLines = this.value.split('\n').length;
    if (this.gotoInputEl) {
      this.gotoInputEl.placeholder = `line or line:col (1–${totalLines})`;
      this.gotoInputEl.value = `${this.activeLine}:${this.activeCol}`;
      this.gotoInputEl.classList.remove('is-invalid');
      this.gotoInputEl.focus();
      this.gotoInputEl.select();
    }
    this._updateGoToLineHint();
  }

  closeGoToLine({ restoreFocus = true } = {}) {
    if (!this.gotoVisible) return;
    this.gotoVisible = false;
    this.gotoBarEl?.classList.remove('visible');
    if (restoreFocus && this.mode === 'edit' && this.textareaEl) {
      this.textareaEl.focus({ preventScroll: true });
    }
  }

  _parseGoToLineInput(raw) {
    const cleaned = String(raw || '').trim().replace(/^:/, '');
    if (!cleaned) return { empty: true };
    const m = cleaned.match(/^(\d+)(?:\s*[:,]\s*(\d+))?$/);
    if (!m) return { invalid: true };
    const lines = this.value.split('\n');
    const maxLine = lines.length;
    const line = Math.max(1, Math.min(parseInt(m[1], 10), maxLine));
    const maxCol = lines[line - 1].length + 1;
    const col = m[2] ? Math.max(1, Math.min(parseInt(m[2], 10), maxCol)) : 1;
    return { line, col, maxLine };
  }

  _updateGoToLineHint() {
    if (!this.gotoHintEl || !this.gotoInputEl) return;
    const totalLines = this.value.split('\n').length;
    const parsed = this._parseGoToLineInput(this.gotoInputEl.value);
    if (parsed.empty) {
      this.gotoInputEl.classList.remove('is-invalid');
      this.gotoHintEl.classList.remove('is-error');
      this.gotoHintEl.textContent = `1–${totalLines} · Current: Ln ${this.activeLine}, Col ${this.activeCol}`;
    } else if (parsed.invalid) {
      this.gotoInputEl.classList.add('is-invalid');
      this.gotoHintEl.classList.add('is-error');
      this.gotoHintEl.textContent = 'Enter line or line:col (e.g. 42 or 42:8)';
    } else {
      this.gotoInputEl.classList.remove('is-invalid');
      this.gotoHintEl.classList.remove('is-error');
      this.gotoHintEl.textContent = `→ Ln ${parsed.line}, Col ${parsed.col} (of ${totalLines})`;
    }
  }

  _submitGoToLine() {
    if (!this.gotoInputEl) return false;
    const parsed = this._parseGoToLineInput(this.gotoInputEl.value);
    if (parsed.empty || parsed.invalid) {
      this._updateGoToLineHint();
      this.gotoInputEl.focus();
      return false;
    }

    this._navBackStack.push(this._currentNavLocation());
    if (this._navBackStack.length > 50) this._navBackStack.shift();
    this._navForwardStack = [];

    this.closeGoToLine({ restoreFocus: false });
    const offset = this._lineColToOffset(parsed.line, parsed.col);
    this._navigateToLocation(
      {
        line: parsed.line,
        col: parsed.col,
        start: offset,
        end: offset,
        scrollTop: null,
      },
      { flash: true }
    );
    return true;
  }

  /* ===== TOGGLE LINE COMMENT (Ctrl+/) ===== */

  toggleComment() {
    if (this.mode === 'view') return false;
    const s0 = this.textareaEl.selectionStart || 0;
    const s1 = this.textareaEl.selectionEnd || s0;
    const res = toggleClearNCComment(this.value, s0, s1);
    if (!res.changed) return false;

    this._pushUndoSnapshot(this.value, s0, s1, { force: true });
    this._exitTabSession(false);
    this._hideAutocomplete();

    const keepTop = this.textareaEl.scrollTop;
    const keepLeft = this.textareaEl.scrollLeft;

    this.value = res.value;
    this.lastValue = res.value;
    this.textareaEl.value = res.value;
    this.programCtx = extractProgramContext(res.value);

    this.textareaEl.focus({ preventScroll: true });
    this.textareaEl.setSelectionRange(res.selectionStart, res.selectionEnd);
    this.textareaEl.scrollTop = keepTop;
    this.textareaEl.scrollLeft = keepLeft;

    this._updateCursorMetrics();
    this.render();
    if (this.findVisible) {
      this._updateFindMatches({ scroll: false, select: false });
    }
    this.onChange(this.value, this.programCtx);
    return true;
  }

  /* ===== AUTO-FORMAT / AUTO-INDENT (Shift+Alt+F) ===== */

  formatDocument() {
    if (this.mode === 'view') return false;
    const formatted = formatClearNCSource(this.value);
    if (formatted === this.value) return false;

    const s0 = this.textareaEl.selectionStart || 0;
    const s1 = this.textareaEl.selectionEnd || s0;
    const keepTop = this.textareaEl.scrollTop;
    const keepLeft = this.textareaEl.scrollLeft;

    // Preserve cursor relative to non-whitespace content on the same line
    const oldLines = this.value.split('\n');
    const newLines = formatted.split('\n');
    const mapOffset = (off) => {
      const { line, col } = this._offsetToLineCol(off);
      const li = Math.max(0, Math.min(line - 1, newLines.length - 1));
      const oldLine = oldLines[li] || '';
      const newLine = newLines[li] || '';
      const oldWs = (oldLine.match(/^[ \t]*/) || [''])[0].length;
      const newWs = (newLine.match(/^[ \t]*/) || [''])[0].length;
      const oldCol0 = col - 1;
      const newCol0 =
        oldCol0 <= oldWs
          ? Math.min(oldCol0, newWs)
          : Math.max(0, Math.min(oldCol0 - oldWs + newWs, newLine.length));
      let base = 0;
      for (let i = 0; i < li; i++) base += newLines[i].length + 1;
      return base + newCol0;
    };

    const nextS0 = mapOffset(s0);
    const nextS1 = s1 === s0 ? nextS0 : Math.max(nextS0, mapOffset(s1));

    this._pushUndoSnapshot(this.value, s0, s1, { force: true });
    this._exitTabSession(false);
    this._hideAutocomplete();

    this.value = formatted;
    this.lastValue = formatted;
    this.textareaEl.value = formatted;
    this.programCtx = extractProgramContext(formatted);

    this.textareaEl.focus({ preventScroll: true });
    this.textareaEl.setSelectionRange(nextS0, nextS1);
    this.textareaEl.scrollTop = keepTop;
    this.textareaEl.scrollLeft = keepLeft;

    this._updateCursorMetrics();
    this.render();
    if (this.findVisible) {
      this._updateFindMatches({ scroll: false, select: false });
    }
    this.onChange(this.value, this.programCtx);
    return true;
  }

  /* ===== PER-FILE VIEW STATE (MULTI-TAB SUPPORT) ===== */

  getViewState() {
    const scroller = this.mode === 'view' ? this.highlightEl : this.textareaEl;
    return {
      selectionStart: this.textareaEl?.selectionStart || 0,
      selectionEnd: this.textareaEl?.selectionEnd || 0,
      scrollTop: scroller?.scrollTop || 0,
      scrollLeft: scroller?.scrollLeft || 0,
    };
  }

  setViewState(state, { focus = false } = {}) {
    if (!state || typeof state !== 'object') return;
    const maxLen = this.value.length;
    const s0 = Math.max(0, Math.min(Number(state.selectionStart) || 0, maxLen));
    const s1 = Math.max(s0, Math.min(Number(state.selectionEnd) || s0, maxLen));
    const scrollTop = Math.max(0, Number(state.scrollTop) || 0);
    const scrollLeft = Math.max(0, Number(state.scrollLeft) || 0);

    if (this.mode === 'view') {
      const { line, col } = this._offsetToLineCol(s0);
      this.activeLine = line;
      this.activeCol = col;
      this.highlightEl.scrollTop = scrollTop;
      this.highlightEl.scrollLeft = scrollLeft;
      this.gutterEl.scrollTop = scrollTop;
      this.render();
      if (typeof requestAnimationFrame === 'function') {
        requestAnimationFrame(() => {
          this.highlightEl.scrollTop = scrollTop;
          this.highlightEl.scrollLeft = scrollLeft;
          this.gutterEl.scrollTop = scrollTop;
          if (this.findVisible) this._renderFindHighlights();
        });
      }
      return;
    }

    if (focus) {
      this.textareaEl.focus({ preventScroll: true });
    }
    this.textareaEl.setSelectionRange(s0, s1);
    this.textareaEl.scrollTop = scrollTop;
    this.textareaEl.scrollLeft = scrollLeft;
    this._updateCursorMetrics();
    this.render();
    this._syncScroll();
    if (typeof requestAnimationFrame === 'function') {
      requestAnimationFrame(() => {
        this.textareaEl.scrollTop = scrollTop;
        this.textareaEl.scrollLeft = scrollLeft;
        this._syncScroll();
      });
    }
  }

  /* ===== DIAGNOSTIC NAVIGATION (F8 / Shift+F8) ===== */

  jumpToNextDiagnostic(dir = 1) {
    const entries = [];
    const seen = new Set();
    for (const d of this.diagnostics) {
      const line = Number(d?.span?.line);
      if (!line || line < 1) continue;
      const col = Math.max(1, Number(d?.span?.col || d?.span?.column) || 1);
      const key = `${line}:${col}`;
      if (seen.has(key)) continue;
      seen.add(key);
      entries.push({ diag: d, line, col });
    }
    if (entries.length === 0) return null;

    entries.sort((a, b) => a.line - b.line || a.col - b.col);

    const curLine = this.activeLine || 1;
    const curCol = this.activeCol || 1;
    let target = null;

    if (dir >= 0) {
      target =
        entries.find(
          (e) => e.line > curLine || (e.line === curLine && e.col > curCol)
        ) || entries[0];
    } else {
      for (let i = entries.length - 1; i >= 0; i--) {
        const e = entries[i];
        if (e.line < curLine || (e.line === curLine && e.col < curCol)) {
          target = e;
          break;
        }
      }
      if (!target) target = entries[entries.length - 1];
    }

    this._navBackStack.push(this._currentNavLocation());
    if (this._navBackStack.length > 50) this._navBackStack.shift();
    this._navForwardStack = [];

    const offset = this._lineColToOffset(target.line, target.col);
    this._navigateToLocation(
      {
        line: target.line,
        col: target.col,
        start: offset,
        end: offset,
        scrollTop: null,
      },
      { flash: true }
    );
    return target.diag;
  }

  /* ===== COORDINATE & RENDER HELPERS ===== */

  _offsetToLineCol(offset) {
    const upTo = this.value.slice(0, Math.max(0, offset));
    const lines = upTo.split('\n');
    return { line: lines.length, col: lines[lines.length - 1].length + 1 };
  }

  _lineColToOffset(lineNum, colNum = 1) {
    const lines = this.value.split('\n');
    const clampedLine = Math.max(1, Math.min(lineNum, lines.length));
    let offset = 0;
    for (let i = 0; i < clampedLine - 1; i++) {
      offset += lines[i].length + 1;
    }
    return offset + Math.max(0, Math.min(colNum - 1, lines[clampedLine - 1].length));
  }

  _lineColToViewportXY(line, col) {
    return {
      top: PAD_TOP + (line - 1) * LINE_HEIGHT - this.textareaEl.scrollTop,
      left: PAD_LEFT + (col - 1) * this.charWidth - this.textareaEl.scrollLeft,
    };
  }

  _ensureLineVisible(lineNum) {
    const lineTop = PAD_TOP + (lineNum - 1) * LINE_HEIGHT;
    const lineBottom = lineTop + LINE_HEIGHT;
    const st = this.textareaEl.scrollTop;
    const vpH = this.viewportEl.clientHeight;
    if (lineTop < st + 40) {
      this.textareaEl.scrollTop = Math.max(0, lineTop - 40);
    } else if (lineBottom > st + vpH - 130) {
      this.textareaEl.scrollTop = Math.max(0, lineBottom - vpH + 140);
    }
    this._syncScroll();
  }

  _updateCursorMetrics() {
    const pos = this.textareaEl.selectionStart || 0;
    this._lastSelStart = pos;
    this._lastSelEnd = this.textareaEl.selectionEnd || pos;
    const { line, col } = this._offsetToLineCol(pos);
    this.activeLine = line;
    this.activeCol = col;
    const sc = analyzeCursorScope(this.value, pos, this.schema, this.programCtx?.flavor);
    this.currentScopeBreadcrumb = sc.breadcrumb || 'root';
  }

  _dimRedundantSpansInLine(lineEl, spans) {
    if (!lineEl || !Array.isArray(spans) || spans.length === 0) return;
    const ranges = spans
      .filter((s) => s.diff?.verdict === 'same' && s.diff?.source_origin === 'op')
      .map((s) => ({ start: s.startCol, end: s.endCol }))
      .sort((a, b) => a.start - b.start);
    if (ranges.length === 0) return;

    const doc = lineEl.ownerDocument;
    if (!doc || typeof doc.createTreeWalker !== 'function') return;

    const walker = doc.createTreeWalker(lineEl, NodeFilter.SHOW_TEXT);
    const textNodes = [];
    let node;
    let col = 0;
    while ((node = walker.nextNode())) {
      const len = node.nodeValue ? node.nodeValue.length : 0;
      if (len > 0) {
        textNodes.push({ node, start: col, end: col + len });
        col += len;
      }
    }

    for (const tn of textNodes) {
      const overlaps = ranges.filter((r) => r.end > tn.start && r.start < tn.end);
      if (overlaps.length === 0) continue;

      const txt = tn.node.nodeValue;
      const frag = doc.createDocumentFragment();
      let cursor = 0;
      for (const r of overlaps) {
        const s = Math.max(0, r.start - tn.start);
        const e = Math.min(txt.length, r.end - tn.start);
        if (s > cursor) frag.appendChild(doc.createTextNode(txt.slice(cursor, s)));
        if (e > s) {
          const sp = doc.createElement('span');
          sp.className = 'ad-redundant-tok';
          sp.textContent = txt.slice(s, e);
          frag.appendChild(sp);
        }
        cursor = Math.max(cursor, e);
      }
      if (cursor < txt.length) frag.appendChild(doc.createTextNode(txt.slice(cursor)));
      tn.node.parentNode?.replaceChild(frag, tn.node);
    }
  }

  _applyAutoDefaultsOverlay() {
    if (!this._autoDefaultsIndex || this.value !== this._autoDefaultsSource) return;

    // 1. Optional subtle dimming on redundant `same` op params (ONLY when toggled ON)
    if (this.showRedundantDefaults && this._autoDefaultsIndex.diffSpansByLine.size > 0) {
      for (const [lineNum, spans] of this._autoDefaultsIndex.diffSpansByLine.entries()) {
        const hasSame = spans.some((s) => s.diff?.verdict === 'same' && s.diff?.source_origin === 'op');
        if (!hasSame) continue;
        const lineEl = this.highlightEl.querySelector(`.cnc-line[data-line="${lineNum}"]`);
        if (lineEl) this._dimRedundantSpansInLine(lineEl, spans);
      }
    }

    // 2. Quiet inline ghost preview on the ACTIVE cursor line ONLY
    if (this.mode === 'edit' && this.activeLine > 0) {
      const activeOp = this._autoDefaultsIndex.opByLine.get(this.activeLine);
      if (activeOp && Array.isArray(activeOp.auto_applied) && activeOp.auto_applied.length > 0) {
        const ghost = formatAutoAppliedGhost(activeOp.auto_applied);
        if (ghost) {
          const activeEl = this.highlightEl.querySelector(`.cnc-line[data-line="${this.activeLine}"]`);
          if (activeEl) {
            const sp = activeEl.ownerDocument.createElement('span');
            sp.className = 'ad-ghost-hint';
            sp.setAttribute('aria-hidden', 'true');
            sp.textContent = `  ${ghost}`;
            activeEl.appendChild(sp);
          }
        }
      }
    }
  }

  render() {
    const linesCount = this.value.split('\n').length;

    // 1. Highlighted backdrop HTML
    this.highlightEl.innerHTML = renderHighlightedClearNC(this.value, {
      activeLine: this.mode === 'edit' ? this.activeLine : -1,
      highlightRange: this.highlightRange,
      diagnosticsByLine: this.diagnosticsByLine,
      tabStops: this.tabSession ? this.tabSession.stops : null,
      activeTabIndex: this.tabSession ? this.tabSession.activeIdx : -1,
      jumpFlashLine: this.jumpFlashLine,
    });
    this._applyAutoDefaultsOverlay();

    // 2. Line numbers gutter
    const gutterParts = [];
    for (let ln = 1; ln <= linesCount; ln++) {
      const diags = this.diagnosticsByLine.get(ln);
      const hasErr = diags?.some((d) => d.severity === 'error');
      const hasWarn = !hasErr && diags?.some((d) => d.severity === 'warning');
      const isActive = this.mode === 'edit' && ln === this.activeLine;
      const isTraced =
        this.highlightRange && ln >= this.highlightRange.start && ln <= this.highlightRange.end;

      const cls = ['gutter-line'];
      if (isActive) cls.push('is-active');
      if (isTraced) cls.push('is-traced');
      const dot = hasErr
        ? '<span class="gutter-dot error" title="Error"></span>'
        : hasWarn
          ? '<span class="gutter-dot warning" title="Warning"></span>'
          : '';
      gutterParts.push(`<div class="${cls.join(' ')}">${dot}<span>${ln}</span></div>`);
    }
    this.gutterEl.innerHTML = gutterParts.join('');

    // Keep highlight backdrop & gutter locked to textarea scroll position after DOM updates
    if (this.mode === 'edit') {
      this._syncScroll();
    }

    // 3. Status bar
    this.sbCursorEl.textContent = `Ln ${this.activeLine}, Col ${this.activeCol}`;
    this.sbLinesEl.textContent = `${linesCount} ${linesCount === 1 ? 'line' : 'lines'}`;
    if (this.sbScopeEl) {
      this.sbScopeEl.textContent = `Scope: ${this.currentScopeBreadcrumb || 'root'}`;
    }
    if (this.tabSession) {
      this.sbTabmodeEl.textContent = `Tab-Fill: ${this.tabSession.opName} (${this.tabSession.activeIdx + 1}/${this.tabSession.stops.length})`;
      this.sbTabmodeEl.style.color = 'var(--accent)';
      this.sbTipEl.style.display = 'none';
    } else {
      this.sbTabmodeEl.textContent = '';
      this.sbTipEl.style.display = '';
    }
  }
}
