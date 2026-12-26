/**
 * ClearNC Studio Shadow-DOM Stylesheet
 * Dark & Light themes in the landing's datasheet palette: neutral greys, ink as the accent, hairline
 * rules for structure. Zero external CDN dependencies.
 */

export const STUDIO_CSS = /* css */ `
:host {
  display: block;
  width: 100%;
  height: 100%;
  min-height: 520px;
  font-family: -apple-system, BlinkMacSystemFont, "SF Pro Text", "Segoe UI Variable Text", "Segoe UI", "Helvetica Neue", Helvetica, Arial, sans-serif;
  box-sizing: border-box;
  --font-mono: ui-monospace, "SF Mono", SFMono-Regular, "Cascadia Mono", "Segoe UI Mono", Menlo, Consolas, "Liberation Mono", monospace;
  --editor-font-size: 13.5px;
  --editor-line-height: 21px;
  --radius: 6px;
  --radius-sm: 4px;
}

:host *, :host *::before, :host *::after {
  box-sizing: border-box;
}

/* ===== DATASHEET DARK THEME (DEFAULT) =====
   The landing's palette: near-black sheet, hairline rules, ink as the accent. Colour is kept for
   meaning: state (ok, warn, error), machine flavour, and syntax. */
.studio-root[data-theme="dark"] {
  color-scheme: dark;
  --bg-app: #0a0a0b;
  --bg-surface: #0d0d0f;
  --bg-elevated: #121214;
  --bg-hover: #17171a;
  --bg-active-line: rgba(237, 237, 236, 0.045);
  --bg-traced: rgba(224, 179, 65, 0.14);
  --border: #1f2023;
  --border-strong: #303136;
  --hover-border: #4a4c52;
  --grid-line: rgba(237, 237, 236, 0.035);
  --chip-border: rgba(237, 237, 236, 0.13);
  --text-primary: #ededec;
  --text-secondary: #9d9ea3;
  --text-muted: #66686e;
  --accent: #ededec;
  --accent-bg: rgba(237, 237, 236, 0.08);
  --accent-strong: #ededec;
  --accent-hover: #ffffff;
  --on-accent: #0a0a0b;
  --amber: #e0b341;
  --amber-bg: rgba(224, 179, 65, 0.12);
  --green: #4cc283;
  --green-bg: rgba(76, 194, 131, 0.11);
  --red: #f0645a;
  --red-bg: rgba(240, 100, 90, 0.12);
  --purple: #c99ae6;
  --indigo: #b7a6e8;
  --indigo-bg: rgba(183, 166, 232, 0.12);
  --indigo-border: rgba(183, 166, 232, 0.32);
  --copper: #e39a5b;
  --copper-bg: rgba(227, 154, 91, 0.12);
  --copper-border: rgba(227, 154, 91, 0.36);
  --c-mill3: #8fb3e8;
  --c-mill5: #e39a5b;
  --c-millturn: #c99ae6;
  --c-lathe: #d9c07a;
  --shadow: 0 18px 48px rgba(0, 0, 0, 0.6);

  /* Syntax colors - Dark (the landing's) */
  --tok-kw: #8fb3e8;
  --tok-op: #d9c07a;
  --tok-unit: #6fcf97;
  --tok-key: #c4c5c9;
  --tok-str: #e39a7b;
  --tok-num: #c99ae6;
  --tok-bool: #8fb3e8;
  --tok-comment: #66686e;
  --tok-ident: #ededec;
  --tok-punct: #85878d;

  /* G-Code colors - Dark */
  --gc-g: #8fb3e8;
  --gc-m: #d9c07a;
  --gc-t: #c99ae6;
  --gc-sf: #6fcf97;
  --gc-coord: #ededec;
  --gc-comment: #66686e;
  --gc-prog: #e39a7b;
  --gc-seq: #45474c;
  --gc-cycle: #e39a5b;
  --gc-kw: #c99ae6;
  --gc-str: #e39a7b;
  --gc-punct: #85878d;

  --tabstop-active-bg: rgba(237, 237, 236, 0.16);
  --tabstop-active-border: #ededec;
  --tabstop-pending-bg: rgba(224, 179, 65, 0.13);
  --tabstop-pending-border: rgba(224, 179, 65, 0.45);
}

/* ===== DATASHEET LIGHT THEME ===== */
.studio-root[data-theme="light"] {
  color-scheme: light;
  --bg-app: #fbfbfa;
  --bg-surface: #ffffff;
  --bg-elevated: #f6f6f4;
  --bg-hover: #f0f0ed;
  --bg-active-line: rgba(12, 12, 13, 0.04);
  --bg-traced: rgba(196, 150, 20, 0.16);
  --border: #e6e6e2;
  --border-strong: #cfcfca;
  --hover-border: #a9aaa5;
  --grid-line: rgba(12, 12, 13, 0.04);
  --chip-border: rgba(12, 12, 13, 0.14);
  --text-primary: #0c0c0d;
  --text-secondary: #55575c;
  --text-muted: #8c8e93;
  --accent: #0c0c0d;
  --accent-bg: rgba(12, 12, 13, 0.06);
  --accent-strong: #0c0c0d;
  --accent-hover: #2a2a2c;
  --on-accent: #fbfbfa;
  --amber: #8a6400;
  --amber-bg: rgba(196, 150, 20, 0.13);
  --green: #17804a;
  --green-bg: rgba(23, 128, 74, 0.09);
  --red: #c42b20;
  --red-bg: rgba(196, 43, 32, 0.08);
  --purple: #7d43a3;
  --indigo: #5b4a9e;
  --indigo-bg: rgba(91, 74, 158, 0.09);
  --indigo-border: rgba(91, 74, 158, 0.28);
  --copper: #b4561a;
  --copper-bg: rgba(180, 86, 26, 0.09);
  --copper-border: rgba(180, 86, 26, 0.3);
  --c-mill3: #2f5fa8;
  --c-mill5: #b4561a;
  --c-millturn: #7d43a3;
  --c-lathe: #866b12;
  --shadow: 0 18px 48px rgba(12, 12, 13, 0.12);

  /* Syntax colors - Light (the landing's) */
  --tok-kw: #2f5fa8;
  --tok-op: #866b12;
  --tok-unit: #17804a;
  --tok-key: #3d3f44;
  --tok-str: #a8431f;
  --tok-num: #7d43a3;
  --tok-bool: #2f5fa8;
  --tok-comment: #8c8e93;
  --tok-ident: #0c0c0d;
  --tok-punct: #6b6d72;

  /* G-Code colors - Light */
  --gc-g: #2f5fa8;
  --gc-m: #866b12;
  --gc-t: #7d43a3;
  --gc-sf: #17804a;
  --gc-coord: #0c0c0d;
  --gc-comment: #8c8e93;
  --gc-prog: #a8431f;
  --gc-seq: #b5b6b1;
  --gc-cycle: #b4561a;
  --gc-kw: #7d43a3;
  --gc-str: #a8431f;
  --gc-punct: #6b6d72;

  --tabstop-active-bg: rgba(12, 12, 13, 0.12);
  --tabstop-active-border: #0c0c0d;
  --tabstop-pending-bg: rgba(196, 150, 20, 0.14);
  --tabstop-pending-border: rgba(138, 100, 0, 0.45);
}

.studio-root {
  position: relative;
  display: flex;
  flex-direction: column;
  width: 100%;
  height: 100%;
  background: var(--bg-app);
  color: var(--text-primary);
  overflow: hidden;
  border: 1px solid var(--border);
}

/* ===== TOOLBAR ===== */
.toolbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 0 14px;
  background: var(--bg-app);
  border-bottom: 1px solid var(--border);
  flex-wrap: nowrap;
  min-height: 48px;
  height: 48px;
  flex-shrink: 0;
}

.toolbar-group {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: nowrap;
  min-width: 0;
}

.toolbar-group-left {
  order: 1;
  flex: 0 1 auto;
}

.toolbar-group-right {
  order: 2;
  margin-left: auto;
  flex-shrink: 0;
}

.toolbar-account-group {
  order: 3;
  flex-shrink: 0;
  flex-wrap: nowrap;
}

@media (min-width: 960px) {
  .toolbar {
    flex-wrap: nowrap;
    min-height: 48px;
    height: 48px;
  }
}

@media (max-width: 1120px) {
  .toolbar {
    padding: 0 10px;
    gap: 6px;
  }
  .toolbar-group {
    gap: 6px;
  }
}

.brand {
  display: flex;
  align-items: baseline;
  gap: 7px;
  font-weight: 600;
  font-size: 15px;
  letter-spacing: -0.03em;
  color: var(--text-primary);
  margin: 0 4px 0 2px;
  white-space: nowrap;
  flex-shrink: 0;
}

.brand-sub {
  font-weight: 450;
  color: var(--text-secondary);
}

.version-pill {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 400;
  letter-spacing: 0;
  color: var(--text-muted);
  text-decoration: none;
  line-height: 1.2;
  transition: color 0.15s;
}
.version-pill:hover {
  color: var(--text-primary);
}

.flavor-badge {
  --flavor: var(--c-mill3);
  display: inline-flex;
  align-items: center;
  gap: 7px;
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 500;
  letter-spacing: 0.02em;
  padding: 0 6px;
  color: var(--text-secondary);
  white-space: nowrap;
  flex-shrink: 0;
}
.flavor-badge::before {
  content: "";
  width: 8px;
  height: 8px;
  border-radius: 2px;
  background: var(--flavor);
  flex-shrink: 0;
}
.flavor-badge[data-flavor="lathe"] {
  --flavor: var(--c-lathe);
}
.flavor-badge[data-flavor="mill_3axis"] {
  --flavor: var(--c-mill3);
}
.flavor-badge[data-flavor="mill_5axis"] {
  --flavor: var(--c-mill5);
}
.flavor-badge[data-flavor="mill_turn"] {
  --flavor: var(--c-millturn);
}

.ctrl-select, .btn {
  height: 30px;
  font-size: 12.5px;
  font-weight: 450;
  border-radius: var(--radius);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-primary);
  padding: 0 10px;
  cursor: pointer;
  outline: none;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  text-decoration: none;
  white-space: nowrap;
  transition: background 0.15s, border-color 0.15s, color 0.15s;
  font-family: inherit;
}
.ctrl-select:hover, .btn:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
}
.btn-tpl {
  padding: 0 9px;
  font-size: 12px;
  color: var(--text-secondary);
}
.btn-tpl:hover {
  color: var(--text-primary);
}
.btn-icon {
  width: 30px;
  padding: 0;
  justify-content: center;
}
.btn-help,
.toolbar-theme-btn {
  width: 30px;
  height: 30px;
  padding: 0;
  border-radius: 50%;
  justify-content: center;
  color: var(--text-secondary);
  flex-shrink: 0;
}
.btn-help:hover,
.btn-help:focus-visible,
.toolbar-theme-btn:hover,
.toolbar-theme-btn:focus-visible {
  color: var(--text-primary);
  background: var(--bg-hover);
  border-color: var(--hover-border);
  outline: none;
}
.studio-root[data-team-mode="true"] .toolbar-theme-btn {
  display: none;
}
.studio-root[data-theme="dark"] .icon-moon,
.studio-root[data-theme="light"] .icon-sun {
  display: none;
}
.btn-primary {
  background: var(--accent-strong);
  border-color: var(--accent-strong);
  color: var(--on-accent);
  font-weight: 500;
}
.btn-primary:hover {
  background: var(--accent-hover);
  border-color: var(--accent-hover);
  color: var(--on-accent);
}

.segmented {
  display: inline-flex;
  background: transparent;
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  padding: 2px;
  gap: 2px;
}
.segmented button {
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-size: 12px;
  font-weight: 450;
  padding: 3px 10px;
  border-radius: 4px;
  cursor: pointer;
  font-family: inherit;
  transition: background 0.15s, color 0.15s;
}
.segmented button:hover {
  color: var(--text-primary);
}
.segmented button.active {
  background: var(--accent-strong);
  color: var(--on-accent);
  font-weight: 500;
}
.segmented-layout {
  flex-shrink: 0;
}
.segmented-layout button {
  width: 26px;
  height: 24px;
  padding: 0;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}

.unified-status-pill {
  appearance: none;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 28px;
  max-width: 230px;
  padding: 0 11px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 550;
  letter-spacing: 0.01em;
  white-space: nowrap;
  cursor: pointer;
  flex-shrink: 0;
  transition: background 0.14s ease, border-color 0.14s ease, color 0.14s ease;
}
.unified-status-pill:hover,
.unified-status-pill:focus-visible {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
  outline: none;
}
.unified-status-text {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.unified-status-icon {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-size: 11px;
  line-height: 1;
  flex-shrink: 0;
}
.unified-status-spinner {
  display: none;
  width: 11px;
  height: 11px;
  border-radius: 50%;
  border: 1.5px solid currentColor;
  border-top-color: transparent;
  flex-shrink: 0;
}
.unified-status-pill[data-status-kind="busy"] {
  color: var(--amber);
  background: var(--amber-bg);
  border-color: color-mix(in srgb, var(--amber) 40%, transparent);
}
.unified-status-pill[data-status-kind="busy"] .unified-status-spinner {
  display: inline-block;
  animation: clearnc-spin 0.75s linear infinite;
}
.unified-status-pill[data-status-kind="busy"] .unified-status-icon {
  display: none;
}
.unified-status-pill[data-status-kind="error"] {
  color: var(--red);
  background: var(--red-bg);
  border-color: color-mix(in srgb, var(--red) 52%, transparent);
}
.unified-status-pill[data-status-kind="error"]:hover {
  background: color-mix(in srgb, var(--red) 18%, transparent);
  border-color: var(--red);
  color: var(--red);
}
.unified-status-pill[data-status-kind="warn"] {
  color: var(--amber);
  background: var(--amber-bg);
  border-color: color-mix(in srgb, var(--amber) 45%, transparent);
}
.unified-status-pill[data-status-kind="warn"]:hover {
  background: color-mix(in srgb, var(--amber) 18%, transparent);
  border-color: var(--amber);
  color: var(--amber);
}
.unified-status-pill[data-status-kind="certified"],
.unified-status-pill[data-status-kind="ok"] {
  color: var(--green);
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 42%, transparent);
}
.unified-status-pill[data-status-kind="certified"]:hover,
.unified-status-pill[data-status-kind="ok"]:hover {
  background: color-mix(in srgb, var(--green) 16%, transparent);
  border-color: var(--green);
  color: var(--green);
}
.unified-status-pill[data-status-kind="idle"] {
  color: var(--text-secondary);
  background: var(--bg-elevated);
  border-color: var(--border-strong);
}

.status-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 400;
  padding: 0 2px;
  color: var(--text-muted);
  white-space: nowrap;
}
.status-pill .dot {
  display: none;
}
.status-pill .status-spinner {
  display: none;
  width: 11px;
  height: 11px;
  border-radius: 50%;
  border: 1.5px solid currentColor;
  border-top-color: transparent;
  flex-shrink: 0;
}
.status-pill.is-pending {
  color: var(--text-secondary);
}
.status-pill.is-pending .status-spinner {
  display: inline-block;
  opacity: 0.72;
  animation: clearnc-spin 1.15s linear infinite;
}
.status-pill.is-compiling {
  color: var(--amber);
}
.status-pill.is-compiling .status-spinner {
  display: inline-block;
  animation: clearnc-spin 0.7s linear infinite;
}
.status-pill.is-ok {
  color: var(--green);
}
.status-pill.is-error {
  color: var(--red);
}
.status-pill.is-warn {
  color: var(--amber);
}

@keyframes clearnc-spin {
  to { transform: rotate(360deg); }
}
@keyframes clearnc-shimmer {
  0% { transform: translateX(-110%); }
  100% { transform: translateX(350%); }
}

/* ===== MAIN SPLIT PANE ===== */
.workspace {
  flex: 1;
  display: flex;
  min-height: 0;
  overflow: hidden;
  position: relative;
}

.workspace-panes {
  flex: 1;
  display: flex;
  min-width: 0;
  min-height: 0;
  overflow: hidden;
  position: relative;
}

.pane-left {
  flex: 1 1 56%;
  min-width: 280px;
  display: flex;
  flex-direction: column;
  min-height: 0;
  background: var(--bg-app);
  position: relative;
}

.splitter {
  width: 5px;
  flex-shrink: 0;
  cursor: col-resize;
  background: linear-gradient(var(--border), var(--border)) center / 1px 100% no-repeat;
}
.splitter:hover, .splitter.dragging {
  background-image: linear-gradient(var(--accent), var(--accent));
}

.pane-right {
  flex: 1 1 44%;
  min-width: 300px;
  display: flex;
  flex-direction: column;
  min-height: 0;
  overflow: hidden;
  background: var(--bg-app);
  position: relative;
}

/* Subtle non-blocking background compile shimmer along top edge of output pane */
.pane-progress-bar {
  position: absolute;
  top: 0;
  left: 0;
  right: 0;
  height: 2px;
  pointer-events: none;
  z-index: 35;
  overflow: hidden;
  opacity: 0;
  transition: opacity 0.22s ease;
  background: transparent;
}
.pane-progress-fill {
  position: absolute;
  top: 0;
  bottom: 0;
  width: 42%;
  border-radius: 1px;
  background: linear-gradient(90deg, transparent 0%, var(--amber) 42%, var(--accent) 58%, transparent 100%);
  transform: translateX(-110%);
  will-change: transform;
}
.studio-root[data-compile-state="pending"] .pane-progress-bar {
  opacity: 0.45;
}
.studio-root[data-compile-state="pending"] .pane-progress-fill {
  animation: clearnc-shimmer 1.85s cubic-bezier(0.4, 0, 0.2, 1) infinite;
}
.studio-root[data-compile-state="compiling"] .pane-progress-bar {
  opacity: 1;
}
.studio-root[data-compile-state="compiling"] .pane-progress-fill {
  animation: clearnc-shimmer 1.15s cubic-bezier(0.4, 0, 0.2, 1) infinite;
}

/* Workspace layout toggle: Code only / Both / Visual only */
.studio-root[data-layout="code"] .pane-right,
.studio-root[data-layout="code"] .splitter {
  display: none;
}
.studio-root[data-layout="code"] .pane-left {
  flex: 1 1 100% !important;
  min-width: 0;
}
.studio-root[data-layout="visual"] .pane-left,
.studio-root[data-layout="visual"] .splitter {
  display: none;
}
.studio-root[data-layout="visual"] .pane-right {
  flex: 1 1 100% !important;
  min-width: 0;
}

/* ===== VIEWER SUMMARY HEADER ===== */
.viewer-banner {
  display: none;
  padding: 10px 16px;
  background: var(--bg-app);
  border-bottom: 1px solid var(--border);
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  flex-wrap: wrap;
}
.studio-root[data-mode="view"] .viewer-banner {
  display: flex;
}
.viewer-title {
  font-size: 15px;
  font-weight: 500;
  letter-spacing: -0.02em;
  color: var(--text-primary);
}
.viewer-meta {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  font-size: 11px;
  color: var(--text-secondary);
  font-family: var(--font-mono);
}
.viewer-tag {
  white-space: nowrap;
  border: 1px solid var(--chip-border);
  padding: 2px 8px;
  border-radius: var(--radius-sm);
}

/* ===== CODE EDITOR & SYNCHRONIZED HIGHLIGHTER ===== */
.editor-shell {
  flex: 1;
  display: flex;
  flex-direction: column;
  min-height: 0;
  position: relative;
  overflow: hidden;
}

.editor-stage {
  flex: 1;
  display: flex;
  min-height: 0;
  position: relative;
  overflow: hidden;
}

.editor-gutter {
  width: 60px;
  flex-shrink: 0;
  background: var(--bg-app);
  border-right: 1px solid var(--border);
  overflow: hidden;
  padding: 12px 0 48px 0;
  user-select: none;
  font-family: var(--font-mono);
  font-size: var(--editor-font-size);
  line-height: var(--editor-line-height);
  color: var(--text-muted);
}

.gutter-line {
  height: var(--editor-line-height);
  padding: 0 3px 0 4px;
  text-align: right;
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 3px;
  position: relative;
}
.gutter-line.is-active {
  color: var(--text-primary);
  font-weight: 600;
  background: var(--bg-active-line);
}
.gutter-line.is-traced {
  color: var(--amber);
  font-weight: 700;
  background: var(--bg-traced);
}
.gutter-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  flex-shrink: 0;
}
.gutter-dot.error { background: var(--red); }
.gutter-dot.warning { background: var(--amber); }

/* Code-block folding chevrons, inline fold pills & subtle footer control */
.gutter-num {
  min-width: 0;
}
.gutter-fold-slot {
  width: 14px;
  height: var(--editor-line-height);
  flex-shrink: 0;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}
.gutter-fold-btn {
  width: 14px;
  height: 16px;
  padding: 0;
  margin: 0;
  border: 0;
  border-radius: 3px;
  background: transparent;
  color: var(--text-muted);
  font-family: inherit;
  font-size: 11px;
  line-height: 1;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  opacity: 0;
  transition: opacity 0.12s ease, color 0.12s ease, background 0.12s ease;
}
.editor-gutter:hover .gutter-fold-btn,
.gutter-fold-btn:focus-visible {
  opacity: 0.68;
}
.gutter-fold-btn:hover {
  opacity: 1 !important;
  color: var(--text-primary);
  background: var(--bg-hover);
}
.gutter-fold-btn.is-folded {
  opacity: 0.92;
  color: var(--text-secondary);
}
.gutter-fold-btn.is-folded:hover {
  color: var(--text-primary);
}
.studio-root[data-ui="mobile"] .gutter-fold-slot {
  display: none;
}

.editor-fold-layer {
  position: absolute;
  inset: 0;
  pointer-events: none;
  overflow: hidden;
  z-index: 3;
}
.editor-fold-pill {
  position: absolute;
  pointer-events: auto;
  height: 17px;
  margin-top: 2px;
  padding: 0 6px;
  border-radius: 3px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 11px;
  line-height: 15px;
  letter-spacing: 0;
  white-space: nowrap;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  gap: 4px;
  user-select: none;
  transition: background 0.12s ease, border-color 0.12s ease, color 0.12s ease;
}
.editor-fold-pill:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.editor-fold-pill .fold-pill-dot {
  width: 5px;
  height: 5px;
  border-radius: 50%;
  flex-shrink: 0;
}
.editor-fold-pill .fold-pill-dot.error { background: var(--red); }
.editor-fold-pill .fold-pill-dot.warning { background: var(--amber); }

.fold-all-btn {
  font-size: 11px;
  padding: 2px 7px;
  height: 22px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-secondary);
  cursor: pointer;
  font-family: var(--font-mono);
  font-weight: 500;
  white-space: nowrap;
  flex-shrink: 0;
  transition: border-color 0.15s, background 0.15s, color 0.15s;
}
.fold-all-btn:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
  color: var(--text-primary);
}
.fold-all-btn.has-folds {
  color: var(--text-primary);
}

.editor-viewport {
  flex: 1;
  position: relative;
  overflow: hidden;
  min-width: 0;
  background: var(--bg-app);
}

.editor-highlight,
.editor-textarea {
  position: absolute;
  inset: 0;
  box-sizing: border-box;
  margin: 0;
  padding: 12px 16px;
  border: 0;
  font-family: var(--font-mono);
  font-size: var(--editor-font-size);
  font-weight: 400;
  line-height: var(--editor-line-height);
  tab-size: 2;
  white-space: pre;
  overflow-wrap: normal;
  word-break: normal;
  letter-spacing: 0;
  font-kerning: none;
  font-variant-ligatures: none;
}

.editor-highlight {
  pointer-events: none;
  overflow: hidden;
  padding: 12px 48px 48px 16px;
  color: var(--text-primary);
  z-index: 1;
}

.editor-textarea {
  z-index: 2;
  background: transparent;
  color: transparent;
  caret-color: var(--accent);
  resize: none;
  outline: none;
  overflow: auto;
  -webkit-text-fill-color: transparent;
}
.editor-textarea::selection {
  background: color-mix(in srgb, var(--accent) 24%, transparent);
}

/* Read-only viewer mode makes the highlighted layer directly scrollable and selectable */
.studio-root[data-mode="view"] .editor-textarea {
  display: none;
}
.studio-root[data-mode="view"] .editor-highlight {
  pointer-events: auto;
  overflow: auto;
  user-select: text;
}

.cnc-line {
  height: var(--editor-line-height);
  min-width: 100%;
  width: max-content;
  padding: 0;
  border-radius: 2px;
}
.cnc-line.is-active {
  background: var(--bg-active-line);
}
.cnc-line.is-traced {
  background: var(--bg-traced);
  box-shadow: inset 3px 0 0 var(--amber);
}
.cnc-line.is-jump-flash {
  animation: cncJumpFlash 0.9s ease-out;
  box-shadow: inset 3px 0 0 var(--accent);
}
@keyframes cncJumpFlash {
  0% { background: color-mix(in srgb, var(--accent) 22%, transparent); }
  100% { background: color-mix(in srgb, var(--accent) 3%, transparent); }
}

.editor-textarea.is-def-pointer,
.editor-highlight.is-def-pointer {
  cursor: pointer !important;
}

.def-hover-underline {
  position: absolute;
  z-index: 3;
  height: 2px;
  background: var(--accent);
  border-radius: 1px;
  pointer-events: none;
  display: none;
}
.def-hover-underline.visible {
  display: block;
}

.def-peek-tooltip {
  position: absolute;
  z-index: 48;
  max-width: min(440px, calc(100% - 20px));
  padding: 7px 10px;
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  box-shadow: var(--shadow);
  pointer-events: none;
  display: none;
  flex-direction: column;
  gap: 3px;
}
.def-peek-tooltip.visible {
  display: flex;
}
.def-peek-top {
  display: flex;
  align-items: center;
  gap: 7px;
  flex-wrap: wrap;
}
.def-peek-kind {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 700;
  text-transform: uppercase;
  padding: 1px 5px;
  border-radius: 3px;
  background: var(--accent-bg);
  color: var(--accent);
  border: 1px solid color-mix(in srgb, var(--accent) 35%, transparent);
}
.def-peek-title {
  font-family: var(--font-mono);
  font-size: 12px;
  font-weight: 700;
  color: var(--text-primary);
}
.def-peek-detail {
  font-family: var(--font-mono);
  font-size: 11.5px;
  color: var(--text-secondary);
  white-space: pre-wrap;
  word-break: break-word;
  line-height: 1.38;
}
.def-peek-meta {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
}
.def-peek-diag {
  display: flex;
  flex-direction: column;
  gap: 3px;
  padding: 5px 7px;
  border-radius: var(--radius-sm);
  border-left: 3px solid var(--amber);
  background: var(--amber-bg);
}
.def-peek-diag.is-error {
  border-left-color: var(--red);
  background: var(--red-bg);
}
.def-peek-kind.is-warn {
  background: var(--amber-bg);
  color: var(--amber);
  border-color: color-mix(in srgb, var(--amber) 45%, transparent);
}
.def-peek-kind.is-error {
  background: var(--red-bg);
  color: var(--red);
  border-color: color-mix(in srgb, var(--red) 45%, transparent);
}
.def-peek-hint {
  font-family: inherit;
  font-size: 11px;
  color: var(--text-primary);
  opacity: 0.9;
  line-height: 1.35;
}
.def-peek-info.has-diag-above {
  margin-top: 4px;
  padding-top: 5px;
  border-top: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.cnc-line.has-error {
  background: color-mix(in srgb, var(--red) 9%, transparent);
}
.cnc-line.has-warning {
  background: color-mix(in srgb, var(--amber) 9%, transparent);
}

.diag-underline-error {
  text-decoration: underline wavy var(--red);
  text-decoration-thickness: 1.4px;
  text-underline-offset: 3px;
}
.diag-underline-warn {
  text-decoration: underline wavy var(--amber);
  text-decoration-thickness: 1.4px;
  text-underline-offset: 3px;
}

/* Syntax tokens (strictly 400 weight for exact 1:1 glyph advance width with <textarea>) */
.tok-kw { color: var(--tok-kw); }
.tok-op { color: var(--tok-op); }
.tok-unit { color: var(--tok-unit); }
.tok-key { color: var(--tok-key); }
.tok-str { color: var(--tok-str); }
.tok-num { color: var(--tok-num); }
.tok-bool { color: var(--tok-bool); }
.tok-comment { color: var(--tok-comment); font-style: italic; }
.tok-ident { color: var(--tok-ident); }
.tok-punct { color: var(--tok-punct); }

/* Tab-stop visual pills */
.tabstop-active {
  background: var(--tabstop-active-bg);
  border-bottom: 2px solid var(--tabstop-active-border);
  border-radius: 2px;
}
.tabstop-pending {
  background: var(--tabstop-pending-bg);
  border-bottom: 1px dashed var(--tabstop-pending-border);
  border-radius: 2px;
}

/* Editor footer status bar */
.editor-statusbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  row-gap: 4px;
  column-gap: 10px;
  flex-shrink: 0;
  padding: 6px 12px;
  background: var(--bg-app);
  border-top: 1px solid var(--border);
  font-size: 11.5px;
  color: var(--text-secondary);
  font-family: var(--font-mono);
  white-space: nowrap;
  overflow: hidden;
  container-type: inline-size;
  container-name: editor-statusbar;
}
.editor-statusbar-left, .editor-statusbar-right {
  display: flex;
  align-items: center;
  gap: 10px;
  min-width: 0;
  overflow: hidden;
}
.editor-statusbar-left {
  flex: 1 1 auto;
}
.editor-statusbar-right {
  flex: 0 1 auto;
  margin-left: auto;
}
.sb-cursor,
.sb-lines,
.sb-tabmode {
  flex-shrink: 0;
  white-space: nowrap;
}
.sb-tabmode:empty {
  display: none;
}
.sb-line-hint {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  max-width: 340px;
  height: 20px;
  padding: 0 8px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 11px;
  line-height: 1;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  cursor: pointer;
  flex: 0 1 auto;
  min-width: 0;
}
.sb-line-hint[hidden] {
  display: none;
}
.sb-line-hint:hover {
  border-color: var(--accent);
  color: var(--text-primary);
}
.sb-line-hint.is-error {
  border-color: color-mix(in srgb, var(--red) 45%, transparent);
  background: var(--red-bg);
  color: var(--red);
}
.sb-line-hint.is-warn {
  border-color: color-mix(in srgb, var(--amber) 45%, transparent);
  background: var(--amber-bg);
  color: var(--amber);
}
.sb-line-hint.is-info {
  border-color: color-mix(in srgb, var(--accent) 40%, transparent);
  background: color-mix(in srgb, var(--accent) 10%, transparent);
  color: var(--text-primary);
}
.sb-tip {
  min-width: 0;
  flex: 0 1 auto;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.kbd {
  display: inline-block;
  padding: 1px 5px;
  border: 1px solid var(--border-strong);
  border-radius: 3px;
  background: var(--bg-elevated);
  font-size: 10.5px;
  color: var(--text-primary);
  font-family: var(--font-mono);
}
.sb-scope {
  color: var(--text-primary);
  min-width: 0;
  flex: 0 1 auto;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  max-width: 280px;
}
.ctx-help-btn {
  font-size: 11px;
  padding: 2px 8px;
  height: 22px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-primary);
  cursor: pointer;
  font-family: var(--font-mono);
  font-weight: 500;
  white-space: nowrap;
  flex-shrink: 0;
  transition: border-color 0.15s, background 0.15s;
}
.ctx-help-btn:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.insert-op-btn {
  font-size: 11px;
  padding: 2px 8px;
  height: 22px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--tok-op);
  cursor: pointer;
  font-family: var(--font-mono);
  font-weight: 600;
  white-space: nowrap;
  flex-shrink: 0;
}
.insert-op-btn:hover {
  border-color: var(--amber);
  background: var(--amber-bg);
}
@container editor-statusbar (max-width: 780px) {
  .sb-tip {
    display: none;
  }
}
@container editor-statusbar (max-width: 520px) {
  .editor-statusbar-left,
  .editor-statusbar-right {
    gap: 8px;
  }
  .sb-scope {
    max-width: 140px;
  }
}

/* ===== FLOATING AUTOCOMPLETE POPUP ===== */
.ac-popup {
  position: absolute;
  z-index: 40;
  width: 390px;
  max-width: calc(100% - 24px);
  max-height: 290px;
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  box-shadow: var(--shadow);
  display: none;
  flex-direction: column;
  overflow: hidden;
}
.ac-popup.visible {
  display: flex;
}
.ac-header {
  padding: 5px 10px;
  font-size: 11px;
  color: var(--text-muted);
  background: var(--bg-elevated);
  border-bottom: 1px solid var(--border);
  display: flex;
  justify-content: space-between;
}
.ac-list {
  overflow-y: auto;
  flex: 1;
}
.ac-item {
  padding: 7px 10px;
  cursor: pointer;
  border-bottom: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.ac-item:last-child { border-bottom: none; }
.ac-item:hover, .ac-item.selected {
  background: var(--accent-bg);
}
.ac-item.is-set {
  opacity: 0.62;
}
.ac-item-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.ac-name {
  font-family: var(--font-mono);
  font-weight: 700;
  font-size: 13px;
  color: var(--tok-op);
}
.ac-name.kind-symbol { color: var(--accent); }
.ac-name.kind-choice { color: var(--tok-unit); }
.ac-name.kind-field { color: var(--tok-key); }
.ac-name.kind-call { color: var(--purple); }
.ac-name.kind-snippet { color: var(--tok-kw); }
.ac-name.kind-param { color: var(--green); }
.ac-badge {
  font-size: 10px;
  font-family: var(--font-mono);
  text-transform: uppercase;
  padding: 1px 5px;
  border-radius: 3px;
  background: var(--bg-elevated);
  color: var(--text-secondary);
  border: 1px solid var(--border);
}
.ac-badge.is-set {
  color: var(--green);
  border-color: color-mix(in srgb, var(--green) 40%, transparent);
}
.ac-desc {
  font-size: 11.5px;
  color: var(--text-secondary);
}
.ac-params {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

/* ===== FLOATING PARAMETER HINT BAR (TAB-STOP NAV) ===== */
.param-hint-bar {
  position: absolute;
  z-index: 45;
  min-width: 340px;
  max-width: min(560px, calc(100% - 20px));
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  box-shadow: var(--shadow);
  padding: 9px 12px;
  display: none;
  flex-direction: column;
  gap: 6px;
}
.param-hint-bar.visible {
  display: flex;
}
.ph-top {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 7px;
  font-size: 12.5px;
}
.ph-step {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 500;
  padding: 2px 7px;
  border-radius: var(--radius-sm);
  background: var(--accent-strong);
  color: var(--on-accent);
}
.ph-op {
  font-family: var(--font-mono);
  font-size: 11.5px;
  color: var(--tok-op);
  font-weight: 700;
}
.ph-name {
  font-family: var(--font-mono);
  font-size: 13px;
  font-weight: 700;
  color: var(--text-primary);
}
.ph-unit {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  padding: 1px 6px;
  border-radius: 3px;
  background: var(--green-bg);
  color: var(--tok-unit);
}
.ph-req {
  font-size: 10px;
  text-transform: uppercase;
  font-weight: 700;
  color: var(--amber);
}
.ph-desc {
  font-size: 12px;
  color: var(--text-secondary);
  line-height: 1.35;
}
.ph-chips {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
}
.ph-chip {
  font-family: var(--font-mono);
  font-size: 11.5px;
  padding: 2px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-primary);
  cursor: pointer;
  transition: border-color 0.15s, background 0.15s;
}
.ph-chip:hover, .ph-chip.is-current {
  border-color: var(--hover-border);
  background: var(--accent-bg);
  color: var(--text-primary);
}
.ph-footer {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-size: 11px;
  color: var(--text-muted);
  border-top: 1px solid var(--border);
  padding-top: 5px;
}
.ph-nav-btns {
  display: flex;
  gap: 4px;
}
.ph-nav-btn {
  font-size: 11px;
  padding: 2px 7px;
  border-radius: 3px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  cursor: pointer;
}
.ph-nav-btn:hover {
  border-color: var(--hover-border);
}

/* ===== RIGHT PANEL TABS ===== */
.panel-tabs {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  background: var(--bg-app);
  border-bottom: 1px solid var(--border);
  padding: 0 6px;
  min-height: 42px;
}
.panel-tabs-stage-controls {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
  padding-right: 4px;
}
.panel-stage-select,
.panel-stage-btn {
  height: 26px;
  font-size: 11.5px;
  padding: 0 8px;
}
.tab-list {
  display: flex;
  gap: 2px;
  min-width: 0;
  overflow-x: auto;
  scrollbar-width: none;
}
.tab-list::-webkit-scrollbar {
  display: none;
}
.tab-btn {
  position: relative;
  flex-shrink: 0;
  white-space: nowrap;
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-size: 12.5px;
  font-weight: 450;
  padding: 12px 10px;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  gap: 7px;
  font-family: inherit;
  transition: color 0.15s;
}
.tab-btn:hover { color: var(--text-primary); }
.tab-btn.active {
  color: var(--text-primary);
  box-shadow: inset 0 -1px 0 var(--accent);
}
.tab-badge {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-variant-numeric: tabular-nums;
  color: var(--text-muted);
}
.tab-badge.has-errors {
  color: var(--red);
}
.tab-badge.has-warnings {
  color: var(--amber);
}
.tab-badge.is-clean {
  color: var(--green);
}

.opt-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 8px 14px;
  background: var(--bg-app);
  border-bottom: 1px solid var(--border);
  flex-wrap: wrap;
}
.opt-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 500;
}
.opt-pill.is-saved {
  color: var(--green);
}
.opt-pill.is-optimal {
  color: var(--text-primary);
}
.opt-pill.is-strict {
  color: var(--amber);
}
.opt-meta {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-muted);
}

.panel-body {
  flex: 1;
  min-height: 0;
  overflow: hidden;
  display: flex;
  flex-direction: column;
  position: relative;
}

/* Non-blocking corner pill shown on output/visual pane while background compile is running */
.bg-compile-pill {
  position: absolute;
  bottom: 14px;
  right: 14px;
  z-index: 30;
  pointer-events: none;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 5px 10px;
  border-radius: 999px;
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 500;
  letter-spacing: 0.01em;
  color: var(--text-primary);
  background: color-mix(in srgb, var(--bg-elevated) 90%, transparent);
  border: 1px solid var(--border-strong);
  box-shadow: 0 4px 16px rgba(0, 0, 0, 0.28);
  backdrop-filter: blur(8px);
  -webkit-backdrop-filter: blur(8px);
  opacity: 0;
  transform: translateY(4px);
  transition: opacity 0.18s ease, transform 0.18s ease;
}
.studio-root[data-theme="light"] .bg-compile-pill {
  box-shadow: 0 4px 14px rgba(12, 12, 13, 0.1);
}
.pane-right[data-active-tab="visualize"] .bg-compile-pill {
  bottom: 84px;
  right: 12px;
}
.studio-root[data-compile-state="compiling"] .bg-compile-pill {
  opacity: 1;
  transform: translateY(0);
}
.bg-compile-spinner {
  width: 10px;
  height: 10px;
  border-radius: 50%;
  border: 1.5px solid var(--amber);
  border-top-color: transparent;
  flex-shrink: 0;
  animation: clearnc-spin 0.7s linear infinite;
}
@media (prefers-reduced-motion: reduce) {
  .status-pill.is-pending .status-spinner,
  .status-pill.is-compiling .status-spinner,
  .bg-compile-spinner,
  .studio-root[data-compile-state="pending"] .pane-progress-fill,
  .studio-root[data-compile-state="compiling"] .pane-progress-fill {
    animation: none;
  }
  .studio-root[data-compile-state="compiling"] .pane-progress-fill {
    width: 100%;
    transform: none;
  }
}
.tab-pane {
  display: none;
  flex: 1;
  min-height: 0;
  overflow-y: auto;
  flex-direction: column;
}
.tab-pane.active {
  display: flex;
}

/* ===== STEPS TIMELINE ===== */
.kpi-strip {
  display: grid;
  grid-template-columns: repeat(4, 1fr);
  gap: 0;
  border-bottom: 1px solid var(--border);
  background: var(--bg-app);
}
.kpi-card {
  padding: 12px 14px 13px;
  box-shadow: 1px 0 0 var(--border), 0 1px 0 var(--border);
}
.kpi-label {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-muted);
}
.kpi-value {
  font-size: 20px;
  font-weight: 500;
  letter-spacing: -0.02em;
  font-variant-numeric: tabular-nums;
  color: var(--text-primary);
  margin-top: 4px;
}

.timeline-list {
  display: flex;
  flex-direction: column;
}

.setup-group {
  border-bottom: 1px solid var(--border);
}
.setup-header {
  padding: 16px 14px 10px;
  border-bottom: 1px solid var(--border);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  cursor: pointer;
}
.setup-title {
  font-weight: 500;
  font-size: 13.5px;
  letter-spacing: -0.01em;
  color: var(--text-primary);
}
.setup-meta {
  display: flex;
  gap: 6px;
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-secondary);
}
.setup-pill {
  padding: 1px 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--chip-border);
}
.setup-pill.setup-duration {
  color: var(--amber);
  font-variant-numeric: tabular-nums;
}

.setup-ref-bar {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px;
  padding: 6px 14px 8px;
  border-bottom: 1px solid var(--border);
  background: color-mix(in srgb, var(--bg-elevated) 55%, transparent);
}
.setup-ref-wo {
  display: inline-flex;
  align-items: center;
  padding: 2px 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 700;
  letter-spacing: 0.02em;
  cursor: pointer;
  transition: border-color 0.14s, background 0.14s;
}
.setup-ref-wo:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.setup-ref-chip {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  padding: 2px 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--chip-border);
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10px;
  line-height: 1.3;
  cursor: pointer;
  transition: border-color 0.14s, background 0.14s, color 0.14s, transform 0.12s;
}
.setup-ref-chip:hover {
  color: var(--text-primary);
  transform: translateY(-0.5px);
}
.setup-ref-chip-k {
  font-weight: 700;
}
.setup-ref-chip.axis-rot {
  border-color: rgba(16, 185, 129, 0.36);
  background: rgba(16, 185, 129, 0.08);
}
.setup-ref-chip.axis-rot .setup-ref-chip-k { color: #34d399; }
.setup-ref-chip.axis-rot:hover { border-color: rgba(16, 185, 129, 0.72); background: rgba(16, 185, 129, 0.16); }
.studio-root[data-theme="light"] .setup-ref-chip.axis-rot .setup-ref-chip-k { color: #059669; }

.setup-ref-chip.axis-z {
  border-color: rgba(34, 211, 238, 0.36);
  background: rgba(34, 211, 238, 0.08);
}
.setup-ref-chip.axis-z .setup-ref-chip-k { color: #22d3ee; }
.setup-ref-chip.axis-z:hover { border-color: rgba(34, 211, 238, 0.72); background: rgba(34, 211, 238, 0.16); }
.studio-root[data-theme="light"] .setup-ref-chip.axis-z .setup-ref-chip-k { color: #0891b2; }

.setup-ref-chip.axis-x {
  border-color: rgba(245, 158, 11, 0.36);
  background: rgba(245, 158, 11, 0.08);
}
.setup-ref-chip.axis-x .setup-ref-chip-k { color: #fbbf24; }
.setup-ref-chip.axis-x:hover { border-color: rgba(245, 158, 11, 0.72); background: rgba(245, 158, 11, 0.16); }
.studio-root[data-theme="light"] .setup-ref-chip.axis-x .setup-ref-chip-k { color: #b45309; }

.setup-ref-chip.axis-y {
  border-color: rgba(168, 85, 247, 0.36);
  background: rgba(168, 85, 247, 0.08);
}
.setup-ref-chip.axis-y .setup-ref-chip-k { color: #c084fc; }
.setup-ref-chip.axis-y:hover { border-color: rgba(168, 85, 247, 0.72); background: rgba(168, 85, 247, 0.16); }
.studio-root[data-theme="light"] .setup-ref-chip.axis-y .setup-ref-chip-k { color: #7c3aed; }

.setup-ref-chip.axis-c {
  border-color: rgba(236, 72, 153, 0.36);
  background: rgba(236, 72, 153, 0.08);
}
.setup-ref-chip.axis-c .setup-ref-chip-k { color: #f472b6; }
.setup-ref-chip.axis-c:hover { border-color: rgba(236, 72, 153, 0.72); background: rgba(236, 72, 153, 0.16); }
.studio-root[data-theme="light"] .setup-ref-chip.axis-c .setup-ref-chip-k { color: #be185d; }

.step-cards {
  display: flex;
  flex-direction: column;
}
.step-card {
  padding: 10px 14px;
  border-bottom: 1px solid var(--border);
  cursor: pointer;
  transition: background 0.15s;
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.step-card:last-child {
  border-bottom: 0;
}
.step-card:hover {
  background: var(--bg-hover);
}
.step-card.selected {
  background: var(--amber-bg);
  box-shadow: inset 2px 0 0 var(--amber);
}
.step-card-top {
  display: flex;
  align-items: flex-start;
  justify-content: space-between;
  gap: 10px;
}
.step-num {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-muted);
  font-variant-numeric: tabular-nums;
  min-width: 30px;
  padding-top: 1px;
  flex-shrink: 0;
}
.step-name {
  font-size: 13px;
  font-weight: 500;
  letter-spacing: -0.005em;
  color: var(--text-primary);
  flex: 1;
}
.step-duration {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 500;
  font-variant-numeric: tabular-nums;
  color: var(--amber);
  padding: 1px 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--chip-border);
  background: var(--bg-app);
  white-space: nowrap;
  flex-shrink: 0;
}
.step-card-meta {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 6px;
}
.tool-pills {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}
.tool-pill {
  font-family: var(--font-mono);
  font-size: 10.5px;
  padding: 1px 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--chip-border);
  color: var(--purple);
}
.trace-badges {
  display: flex;
  gap: 5px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
}
.trace-link {
  padding: 1px 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--chip-border);
  color: var(--text-secondary);
}
.trace-link.nc-range {
  color: var(--tok-unit);
}

/* ===== COMPILED G-CODE PANEL ===== */
.gcode-toolbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 8px 14px;
  background: var(--bg-app);
  border-bottom: 1px solid var(--border);
  flex-wrap: wrap;
}
.setup-switcher {
  display: flex;
  gap: 4px;
  flex-wrap: wrap;
}
.setup-switch-btn {
  font-family: var(--font-mono);
  font-size: 11.5px;
  padding: 3px 9px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-secondary);
  cursor: pointer;
  transition: border-color 0.15s, color 0.15s;
}
.setup-switch-btn:hover {
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.setup-switch-btn.active {
  background: var(--accent-strong);
  border-color: var(--accent-strong);
  color: var(--on-accent);
}
.setup-switch-btn.has-gc-error {
  border-color: var(--red);
  color: var(--red);
}
.setup-switch-btn.active.has-gc-error {
  background: var(--red);
  border-color: var(--red);
  color: var(--on-accent);
}

.gc-verify-banner {
  display: none;
  padding: 9px 14px;
  font-size: 12px;
  border-bottom: 1px solid var(--border);
  flex-direction: column;
  gap: 6px;
}
.gc-verify-banner.visible { display: flex; }
.gc-verify-banner.is-ok {
  background: var(--green-bg);
  border-bottom-color: color-mix(in srgb, var(--green) 45%, transparent);
  color: var(--green);
}
.gc-verify-banner.is-error {
  background: var(--red-bg);
  border-bottom-color: var(--red);
  color: var(--text-primary);
}
.gc-verify-banner.is-neutral {
  background: var(--bg-elevated);
  border-bottom-color: var(--border-strong);
  color: var(--text-primary);
}
.ts-chips-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  padding-top: 6px;
  border-top: 1px solid color-mix(in srgb, var(--border) 70%, transparent);
}
.ts-chips-list {
  display: flex;
  align-items: center;
  gap: 5px;
  flex-wrap: wrap;
  flex: 1;
  min-width: 0;
}
.ts-tool-chip {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  padding: 2px 8px;
  border-radius: 999px;
  font-family: var(--font-mono);
  font-size: 11px;
  line-height: 1.35;
  cursor: pointer;
  white-space: nowrap;
  transition: border-color 0.15s, background 0.15s, color 0.15s, opacity 0.15s;
}
.ts-tool-chip.is-included {
  background: color-mix(in srgb, var(--green) 14%, var(--bg-app));
  border: 1px solid color-mix(in srgb, var(--green) 55%, var(--border-strong));
  color: var(--text-primary);
}
.ts-tool-chip.is-included:hover {
  background: color-mix(in srgb, var(--green) 22%, var(--bg-app));
  border-color: var(--green);
}
.ts-tool-chip.is-included .ts-chip-icon {
  color: var(--green);
  font-weight: 700;
}
.ts-tool-chip.is-skipped {
  background: var(--bg-app);
  border: 1px dashed var(--border-strong);
  color: var(--text-muted);
  opacity: 0.88;
}
.ts-tool-chip.is-skipped:hover {
  border-color: var(--hover-border);
  color: var(--text-secondary);
  opacity: 1;
}
.ts-chip-code {
  font-weight: 700;
}
.ts-chip-tag {
  font-family: var(--font-sans, system-ui, sans-serif);
  font-size: 10px;
  opacity: 0.85;
}
.ts-chips-actions {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  flex-shrink: 0;
}
.ts-quick-btn {
  font-family: var(--font-sans, system-ui, sans-serif);
  font-size: 11px;
  font-weight: 500;
  padding: 2px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-secondary);
  cursor: pointer;
  transition: border-color 0.15s, color 0.15s, background 0.15s;
}
.ts-quick-btn:hover:not(:disabled) {
  border-color: var(--hover-border);
  color: var(--text-primary);
  background: var(--bg-hover);
}
.ts-quick-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}
.ts-empty-state {
  max-width: 480px;
  margin: 24px auto;
  text-align: center;
  line-height: 1.5;
}
.gc-verify-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  font-weight: 500;
}
.gc-verify-banner.is-error .gc-verify-head {
  color: var(--red);
}
.gc-verify-meta {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 500;
  opacity: 0.9;
}
.gc-verify-issues {
  display: flex;
  flex-direction: column;
  gap: 4px;
  max-height: 140px;
  overflow-y: auto;
}
.gc-verify-item {
  display: flex;
  align-items: baseline;
  gap: 8px;
  padding: 4px 8px;
  border-radius: 4px;
  background: color-mix(in srgb, var(--bg-app) 75%, transparent);
  border-left: 3px solid var(--red);
  cursor: pointer;
  font-size: 11.5px;
  color: var(--text-primary);
}
.gc-verify-item:hover {
  background: var(--bg-hover);
}
.gc-verify-item-loc {
  font-family: var(--font-mono);
  font-weight: 700;
  color: var(--red);
  white-space: nowrap;
}

.trace-banner {
  display: none;
  padding: 7px 12px;
  background: var(--amber-bg);
  border-bottom: 1px solid var(--amber);
  font-size: 12px;
  color: var(--text-primary);
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.trace-banner.visible { display: flex; }

.gcode-viewer {
  flex: 1;
  overflow: auto;
  background: var(--bg-app);
  padding: 8px 0;
  font-family: var(--font-mono);
  font-size: 12.5px;
  line-height: 20px;
}
.gcode-row {
  display: flex;
  padding: 0 12px 0 0;
  cursor: pointer;
  min-height: 20px;
}
.gcode-row:hover {
  background: var(--bg-hover);
}
.gcode-row.is-traced {
  background: var(--bg-traced);
}
.gcode-row.is-sim-active {
  background: rgba(6, 182, 212, 0.16);
  box-shadow: inset 3px 0 0 #06b6d4;
}
.studio-root[data-theme="light"] .gcode-row.is-sim-active {
  background: rgba(8, 145, 178, 0.13);
  box-shadow: inset 3px 0 0 #0891b2;
}
.gcode-row.is-sim-active .gcode-ln {
  color: #22d3ee;
  font-weight: 700;
}
.studio-root[data-theme="light"] .gcode-row.is-sim-active .gcode-ln {
  color: #0e7490;
  font-weight: 700;
}
.gcode-row.is-gc-error {
  background: color-mix(in srgb, var(--red-bg) 85%, transparent);
  box-shadow: inset 3px 0 0 var(--red);
}
.gcode-row.is-gc-warn {
  background: color-mix(in srgb, var(--amber-bg) 75%, transparent);
  box-shadow: inset 3px 0 0 var(--amber);
}
.gcode-row.is-gc-error .gcode-ln {
  color: var(--red);
  font-weight: 700;
}
.gcode-row-err {
  margin-left: 12px;
  font-size: 11px;
  color: var(--red);
  font-weight: 600;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  max-width: 48%;
}
.gcode-ln {
  width: 48px;
  flex-shrink: 0;
  text-align: right;
  padding-right: 12px;
  color: var(--text-muted);
  user-select: none;
  border-right: 1px solid var(--border);
  margin-right: 12px;
}
.gcode-row.is-traced .gcode-ln {
  color: var(--amber);
  font-weight: 700;
}
.gcode-code {
  white-space: pre;
  flex: 1;
}

.gc-g { color: var(--gc-g); font-weight: 700; }
.gc-g.gc-special {
  background: var(--accent-bg);
  border-radius: 3px;
  padding: 0 3px;
}
.gc-m { color: var(--gc-m); font-weight: 700; }
.gc-m.gc-special {
  background: var(--amber-bg);
  border-radius: 3px;
  padding: 0 3px;
}
.gc-t { color: var(--gc-t); font-weight: 700; }
.gc-sf { color: var(--gc-sf); font-weight: 600; }
.gc-coord { color: var(--gc-coord); }
.gc-comment { color: var(--gc-comment); font-style: italic; }
.gc-prog { color: var(--gc-prog); font-weight: 700; }
.gc-seq { color: var(--gc-seq); }
.gc-cycle {
  color: var(--gc-cycle);
  font-weight: 700;
}
.gc-kw {
  color: var(--gc-kw);
  font-weight: 700;
}
.gc-str { color: var(--gc-str); }
.gc-punct { color: var(--gc-punct); }

/* ===== DIAGNOSTICS PANEL ===== */
.diag-list {
  padding: 12px 14px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.diag-card {
  padding: 10px 12px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-app);
  cursor: pointer;
  display: flex;
  flex-direction: column;
  gap: 5px;
  transition: border-color 0.12s;
}
.diag-card:hover {
  border-color: var(--hover-border);
}
.diag-card.severity-error {
  border-left: 3.5px solid var(--red);
}
.diag-card.severity-warning {
  border-left: 3.5px solid var(--amber);
}
.diag-card.severity-info {
  border-left: 3.5px solid var(--accent-strong);
}
.diag-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.diag-code {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 700;
  padding: 1px 6px;
  border-radius: 3px;
}
.severity-error .diag-code {
  background: var(--red-bg);
  color: var(--red);
}
.severity-warning .diag-code {
  background: var(--amber-bg);
  color: var(--amber);
}
.severity-info .diag-code {
  background: color-mix(in srgb, var(--accent-strong) 16%, transparent);
  color: var(--accent-strong);
}
.diag-loc {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-secondary);
}
.diag-msg {
  font-size: 13px;
  color: var(--text-primary);
  line-height: 1.4;
}
.diag-ctx {
  font-size: 11.5px;
  color: var(--text-muted);
}
.diag-hint {
  font-size: 12px;
  color: var(--tok-unit);
  background: var(--green-bg);
  padding: 5px 8px;
  border-radius: 3px;
}

.empty-state {
  padding: 28px 20px;
  text-align: center;
  color: var(--text-secondary);
  font-size: 13px;
}
.clean-card {
  padding: 16px;
  border-radius: var(--radius);
  background: var(--green-bg);
  border: 1px solid var(--green);
  color: var(--text-primary);
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.clean-card strong {
  color: var(--green);
  font-size: 14px;
}
.clean-checks {
  margin: 4px 0 0 18px;
  padding: 0;
  font-size: 12px;
  color: var(--text-secondary);
  line-height: 1.6;
}

/* ===== VISUALIZER PANE ===== */
.viz-root {
  display: flex;
  flex-direction: column;
  flex: 1;
  min-width: 0;
  width: 100%;
  min-height: 0;
  height: 100%;
  overflow: hidden;
  background: var(--bg-app);
}
.viz-topbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 5px 6px;
  padding: 6px 10px;
  background: var(--bg-app);
  border-bottom: 1px solid var(--border);
  flex-wrap: wrap;
  min-width: 0;
}
.viz-topbar-group {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 4px;
  min-width: 0;
}
.viz-seg {
  display: inline-flex;
  align-items: center;
  flex-shrink: 0;
  gap: 2px;
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  padding: 1px;
}
.viz-seg .viz-btn {
  border: none;
  height: 21px;
  padding: 0 6px;
  font-size: 10.5px;
  white-space: nowrap;
}
.viz-source-seg {
  border-color: color-mix(in srgb, #06b6d4 40%, var(--border-strong));
  background: color-mix(in srgb, var(--bg-surface) 80%, transparent);
}
.viz-source-seg .viz-btn {
  font-weight: 600;
}
.viz-source-seg .viz-btn[data-sim-source="gcode"].active,
.viz-source-seg .viz-btn[data-sim-source="compare"].active {
  background: #06b6d4;
  border-color: #06b6d4;
  color: #06141a;
}
.studio-root[data-theme="light"] .viz-source-seg .viz-btn[data-sim-source="gcode"].active,
.studio-root[data-theme="light"] .viz-source-seg .viz-btn[data-sim-source="compare"].active {
  background: #0891b2;
  border-color: #0891b2;
  color: #ffffff;
}
.viz-tp-scope-seg {
  border-color: color-mix(in srgb, #22c55e 38%, var(--border-strong));
  background: color-mix(in srgb, var(--bg-surface) 80%, transparent);
}
.viz-tp-scope-seg .viz-btn {
  font-weight: 600;
  font-size: 10px;
  padding: 0 5px;
}
.viz-tp-scope-seg .viz-btn.active {
  background: #22c55e;
  border-color: #22c55e;
  color: #052e16;
}
.studio-root[data-theme="light"] .viz-tp-scope-seg .viz-btn.active {
  background: #16a34a;
  border-color: #16a34a;
  color: #ffffff;
}
.viz-btn, .viz-select {
  height: 25px;
  font-size: 11px;
  font-family: var(--font-mono);
  padding: 0 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-primary);
  cursor: pointer;
  white-space: nowrap;
  flex-shrink: 0;
  transition: border-color 0.15s, background 0.15s;
}
.viz-select {
  max-width: 152px;
}
.viz-btn:hover, .viz-select:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.viz-btn.active {
  background: var(--accent-strong);
  border-color: var(--accent-strong);
  color: var(--on-accent);
}
.viz-play-btn {
  min-width: 68px;
  font-weight: 700;
}

.viz-stage {
  flex: 1;
  position: relative;
  min-height: 240px;
  overflow: hidden;
  user-select: none;
  background-color: var(--bg-app);
  background-image:
    linear-gradient(to right, var(--grid-line) 1px, transparent 1px),
    linear-gradient(to bottom, var(--grid-line) 1px, transparent 1px);
  background-size: 32px 32px;
}
.viz-webgl,
.viz-canvas {
  position: absolute;
  inset: 0;
  display: block;
  width: 100%;
  height: 100%;
}
.viz-webgl {
  z-index: 1;
  pointer-events: none;
}
.viz-canvas {
  z-index: 2;
  cursor: grab;
}
.viz-canvas:active {
  cursor: grabbing;
}

.viz-hud {
  position: absolute;
  z-index: 4;
  pointer-events: none;
  background: color-mix(in srgb, var(--bg-surface) 86%, transparent);
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  padding: 6px 10px;
  backdrop-filter: blur(4px);
}
.viz-hud-tl-stack {
  position: absolute;
  top: 10px;
  left: 10px;
  z-index: 5;
  display: flex;
  flex-direction: column;
  align-items: flex-start;
  gap: 5px;
  max-width: min(304px, calc(100% - 170px));
  pointer-events: none;
}
.viz-hud-tl {
  position: static;
  max-width: 100%;
}
.viz-hud-gcode {
  display: flex;
  align-items: center;
  gap: 5px;
  width: 100%;
  margin-top: 5px;
  padding: 3px 6px;
  border-radius: var(--radius-sm);
  border: 1px solid rgba(6, 182, 212, 0.42);
  background: rgba(6, 182, 212, 0.11);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 10px;
  line-height: 1.3;
  text-align: left;
  cursor: pointer;
  pointer-events: auto;
  overflow: hidden;
  transition: border-color 0.14s, background 0.14s;
}
.viz-hud-gcode:hover {
  border-color: rgba(34, 211, 238, 0.78);
  background: rgba(6, 182, 212, 0.19);
}
.studio-root[data-theme="light"] .viz-hud-gcode {
  border-color: rgba(8, 145, 178, 0.42);
  background: rgba(8, 145, 178, 0.09);
}
.studio-root[data-theme="light"] .viz-hud-gcode:hover {
  border-color: rgba(8, 145, 178, 0.75);
  background: rgba(8, 145, 178, 0.16);
}
.viz-hud-nc-ln {
  flex-shrink: 0;
  font-weight: 700;
  color: #22d3ee;
  letter-spacing: 0.01em;
}
.studio-root[data-theme="light"] .viz-hud-nc-ln {
  color: #0e7490;
}
.viz-hud-nc-sep {
  flex-shrink: 0;
  color: var(--text-muted);
}
.viz-hud-nc-code {
  min-width: 0;
  flex: 1;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  color: var(--text-primary);
}
.viz-compare-bar {
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px;
  max-width: 100%;
  pointer-events: none;
}
.viz-compare-badge {
  display: inline-flex;
  flex-direction: column;
  align-items: flex-start;
  gap: 2px;
  max-width: 100%;
  padding: 4px 8px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: color-mix(in srgb, var(--bg-surface) 92%, transparent);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  line-height: 1.25;
  text-align: left;
  backdrop-filter: blur(5px);
  box-shadow: 0 4px 14px rgba(0, 0, 0, 0.22);
  pointer-events: auto;
  cursor: default;
}
.viz-compare-main {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  max-width: 100%;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.viz-compare-hm-stats {
  font-size: 9px;
  font-weight: 600;
  opacity: 0.92;
  color: var(--text-secondary);
  white-space: nowrap;
}
.viz-compare-badge.is-match {
  border-color: color-mix(in srgb, var(--green) 58%, transparent);
  background: color-mix(in srgb, var(--green-bg) 82%, var(--bg-surface));
  color: var(--green);
}
.viz-compare-badge.is-warn {
  border-color: color-mix(in srgb, var(--amber) 62%, transparent);
  background: color-mix(in srgb, var(--amber-bg) 85%, var(--bg-surface));
  color: var(--amber);
  cursor: pointer;
}
.viz-compare-badge.is-diff {
  border-color: color-mix(in srgb, var(--red) 68%, transparent);
  background: color-mix(in srgb, var(--red-bg) 86%, var(--bg-surface));
  color: var(--red);
  cursor: pointer;
}
.viz-compare-badge.is-warn:hover,
.viz-compare-badge.is-diff:hover {
  filter: brightness(1.08);
}
.viz-compare-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: currentColor;
  flex-shrink: 0;
}
.viz-heatmap-btn {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  padding: 4px 8px;
  border-radius: 999px;
  border: 1px solid rgba(34, 197, 94, 0.45);
  background: color-mix(in srgb, var(--bg-surface) 92%, transparent);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  line-height: 1.2;
  cursor: pointer;
  pointer-events: auto;
  backdrop-filter: blur(5px);
  box-shadow: 0 3px 10px rgba(0, 0, 0, 0.2);
  transition: border-color 0.14s, background 0.14s, color 0.14s;
}
.viz-heatmap-btn:hover {
  border-color: #22c55e;
  background: rgba(34, 197, 94, 0.16);
}
.viz-heatmap-btn.active {
  border-color: #22c55e;
  background: rgba(34, 197, 94, 0.24);
  color: #4ade80;
}
.studio-root[data-theme="light"] .viz-heatmap-btn.active {
  background: rgba(22, 163, 74, 0.16);
  color: #15803d;
}
/* Collapsible CNC Controller Modals & Dist-to-Go (DTG) Readout */
.viz-cnc-modals {
  display: flex;
  flex-direction: column;
  width: 100%;
  max-width: 256px;
  border-radius: var(--radius-md);
  border: 1px solid var(--border-strong);
  background: color-mix(in srgb, var(--bg-surface) 90%, transparent);
  backdrop-filter: blur(6px);
  box-shadow: 0 4px 14px rgba(0, 0, 0, 0.22);
  pointer-events: auto;
  overflow: hidden;
}
.viz-cnc-modals.collapsed {
  width: auto;
  border-radius: 999px;
}
.viz-cnc-modals-hdr {
  display: flex;
  align-items: center;
  gap: 6px;
  width: 100%;
  padding: 3px 9px;
  border: none;
  background: transparent;
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  line-height: 1.3;
  cursor: pointer;
  text-align: left;
  transition: background 0.14s;
}
.viz-cnc-modals-hdr:hover {
  background: rgba(148, 163, 184, 0.12);
}
.viz-cnc-modals-label {
  color: var(--accent, #38bdf8);
  letter-spacing: 0.02em;
  flex-shrink: 0;
}
.viz-cnc-modals-summary {
  color: var(--text-secondary);
  font-weight: 600;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  min-width: 0;
  flex: 1;
}
.viz-cnc-modals-caret {
  color: var(--text-muted);
  font-size: 9px;
  flex-shrink: 0;
}
.viz-cnc-modals-body {
  display: flex;
  flex-direction: column;
  gap: 5px;
  padding: 5px 8px 7px;
  border-top: 1px solid var(--border-subtle, rgba(148, 163, 184, 0.18));
  font-family: var(--font-mono);
  font-size: 10px;
}
.viz-cnc-modals.collapsed .viz-cnc-modals-body {
  display: none;
}
.viz-cm-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 3px;
}
.viz-cm-chip {
  display: inline-flex;
  align-items: center;
  padding: 1px 5px;
  border-radius: 4px;
  font-size: 9px;
  font-weight: 700;
  line-height: 1.35;
  border: 1px solid rgba(148, 163, 184, 0.28);
  background: rgba(148, 163, 184, 0.12);
  color: var(--text-primary);
}
.viz-cm-chip.is-wo {
  border-color: rgba(168, 85, 247, 0.48);
  background: rgba(168, 85, 247, 0.16);
  color: #c084fc;
}
.viz-cm-chip.is-feed {
  border-color: rgba(34, 197, 94, 0.48);
  background: rgba(34, 197, 94, 0.16);
  color: #4ade80;
}
.viz-cm-chip.is-rapid {
  border-color: rgba(245, 158, 11, 0.52);
  background: rgba(245, 158, 11, 0.16);
  color: #fbbf24;
}
.viz-cm-chip.is-cycle {
  border-color: rgba(56, 189, 248, 0.52);
  background: rgba(56, 189, 248, 0.16);
  color: #38bdf8;
}
.viz-cm-chip.is-h,
.viz-cm-chip.is-ret {
  border-color: rgba(6, 182, 212, 0.42);
  background: rgba(6, 182, 212, 0.13);
  color: #22d3ee;
}
.studio-root[data-theme="light"] .viz-cm-chip.is-wo { color: #7e22ce; }
.studio-root[data-theme="light"] .viz-cm-chip.is-feed { color: #15803d; }
.studio-root[data-theme="light"] .viz-cm-chip.is-rapid { color: #b45309; }
.studio-root[data-theme="light"] .viz-cm-chip.is-cycle { color: #0369a1; }
.studio-root[data-theme="light"] .viz-cm-chip.is-h,
.studio-root[data-theme="light"] .viz-cm-chip.is-ret { color: #0e7490; }
.viz-cm-grid {
  display: flex;
  flex-direction: column;
  gap: 1.5px;
}
.viz-cm-grid-hdr,
.viz-cm-row {
  display: grid;
  grid-template-columns: 18px 1fr 1fr;
  gap: 6px;
  align-items: center;
  text-align: right;
}
.viz-cm-grid-hdr {
  font-size: 8.5px;
  font-weight: 700;
  color: var(--text-muted);
  letter-spacing: 0.04em;
  padding-bottom: 1px;
  border-bottom: 1px solid rgba(148, 163, 184, 0.16);
}
.viz-cm-grid-hdr > :first-child,
.viz-cm-row > :first-child {
  text-align: left;
}
.viz-cm-ax {
  font-weight: 700;
  color: var(--text-secondary);
}
.viz-cm-val {
  color: var(--text-primary);
  font-variant-numeric: tabular-nums;
}
.viz-cm-dtg {
  color: var(--text-muted);
  font-variant-numeric: tabular-nums;
}
.viz-cm-dtg.is-moving {
  color: #38bdf8;
  font-weight: 700;
}
.studio-root[data-theme="light"] .viz-cm-dtg.is-moving {
  color: #0284c7;
}
.viz-cm-meta {
  font-size: 9px;
  color: var(--text-secondary);
  border-top: 1px solid rgba(148, 163, 184, 0.14);
  padding-top: 3px;
}
.viz-hud-step {
  font-size: 12.5px;
  font-weight: 700;
  color: var(--text-primary);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.viz-hud-sub {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
  margin-top: 2px;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.viz-hud-coords {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 500;
  color: var(--text-primary);
  margin-top: 3px;
}
.viz-hud-rotary {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 700;
  color: var(--indigo);
  margin-top: 3px;
}
.viz-hud-wp-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 999px;
  background: var(--indigo-bg);
  border: 1px solid var(--indigo-border);
  color: var(--indigo);
  font-size: 10px;
  font-weight: 700;
}
.viz-hud-tailstock {
  display: none;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
  margin-top: 4px;
}
.viz-ts-pill {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 7px;
  border-radius: 999px;
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 700;
  letter-spacing: 0.02em;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-secondary);
}
.viz-ts-pill .viz-ts-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
  flex-shrink: 0;
}
.viz-ts-pill.is-engaged {
  background: rgba(16, 185, 129, 0.16);
  border-color: rgba(16, 185, 129, 0.55);
  color: #34d399;
}
.studio-root[data-theme="light"] .viz-ts-pill.is-engaged {
  color: #047857;
  background: rgba(16, 185, 129, 0.14);
}
.viz-ts-pill.is-moving {
  background: rgba(56, 189, 248, 0.16);
  border-color: rgba(56, 189, 248, 0.55);
  color: #38bdf8;
}
.studio-root[data-theme="light"] .viz-ts-pill.is-moving {
  color: #0369a1;
}
.viz-ts-pill.is-manual {
  background: rgba(245, 158, 11, 0.16);
  border-color: rgba(245, 158, 11, 0.62);
  color: #fbbf24;
}
.studio-root[data-theme="light"] .viz-ts-pill.is-manual {
  color: #b45309;
}
.viz-ts-pill.is-collision {
  background: rgba(239, 68, 68, 0.22);
  border-color: #ef4444;
  color: #f87171;
  box-shadow: 0 0 8px rgba(239, 68, 68, 0.45);
}
.studio-root[data-theme="light"] .viz-ts-pill.is-collision {
  color: #dc2626;
}
.viz-ts-meta {
  font-family: var(--font-mono);
  font-size: 9.5px;
  color: var(--text-muted);
}
.viz-hud-bl {
  bottom: 10px;
  left: 10px;
  z-index: 5;
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 3px 8px;
  max-width: calc(58% - 14px);
  font-size: 10px;
  font-family: var(--font-mono);
  color: var(--text-secondary);
  padding: 4px 8px;
}
.viz-leg {
  display: inline-flex;
  align-items: center;
  gap: 4px;
}
.viz-leg i {
  display: inline-block;
  width: 8px;
  height: 8px;
  border-radius: 2px;
}
.viz-hud-br {
  bottom: 10px;
  right: 10px;
  max-width: calc(56% - 14px);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  font-size: 10.5px;
  font-variant-numeric: tabular-nums;
  letter-spacing: 0.01em;
  color: var(--text-muted);
  padding: 4px 9px;
}

.viz-crash-pill {
  position: absolute;
  top: 10px;
  right: 10px;
  z-index: 5;
  border: 1.5px solid #ef4444;
  background: rgba(220, 38, 38, 0.92);
  color: #ffffff;
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 700;
  padding: 5px 11px;
  border-radius: 999px;
  cursor: pointer;
  box-shadow: 0 0 14px rgba(239, 68, 68, 0.55);
}
.viz-crash-pill:hover {
  background: #ef4444;
}

.viz-diag-tooltip {
  position: absolute;
  z-index: 12;
  pointer-events: none;
  max-width: 320px;
  min-width: 210px;
  padding: 9px 11px;
  border-radius: 7px;
  background: rgba(15, 17, 23, 0.96);
  border: 1px solid rgba(255, 255, 255, 0.14);
  border-left: 3.5px solid #ef4444;
  color: #f1f5f9;
  font-family: var(--font-sans, system-ui, -apple-system, sans-serif);
  font-size: 11.5px;
  line-height: 1.42;
  box-shadow: 0 10px 28px rgba(0, 0, 0, 0.48);
  backdrop-filter: blur(8px);
}
.viz-diag-tooltip.is-warning {
  border-left-color: #f59e0b;
}
.viz-diag-tooltip.is-profile {
  border-left-color: #06b6d4;
}
.viz-diag-tt-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  margin-bottom: 4px;
}
.viz-diag-tt-code {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 700;
  color: #fca5a5;
  letter-spacing: 0.02em;
}
.viz-diag-tooltip.is-warning .viz-diag-tt-code {
  color: #fcd34d;
}
.viz-diag-tt-coord {
  font-family: var(--font-mono);
  font-size: 10px;
  color: #94a3b8;
  white-space: nowrap;
}
.viz-diag-tt-ctx {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: #93c5fd;
  margin-bottom: 4px;
}
.viz-diag-tt-msg {
  color: #e2e8f0;
  word-break: break-word;
}
.viz-diag-tt-hint {
  margin-top: 6px;
  padding-top: 5px;
  border-top: 1px solid rgba(255, 255, 255, 0.10);
  color: #cbd5e1;
  font-size: 11px;
}
.viz-diag-tt-hint strong {
  color: #38bdf8;
  font-weight: 600;
}
.studio-root[data-theme="light"] .viz-diag-tooltip {
  background: rgba(255, 255, 255, 0.98);
  border-color: rgba(15, 23, 42, 0.14);
  border-left-color: #dc2626;
  color: #0f172a;
  box-shadow: 0 10px 26px rgba(15, 23, 42, 0.16);
}
.studio-root[data-theme="light"] .viz-diag-tooltip.is-warning {
  border-left-color: #d97706;
}
.studio-root[data-theme="light"] .viz-diag-tooltip.is-profile {
  border-left-color: #0891b2;
}
.viz-profile-legend {
  position: absolute;
  bottom: 42px;
  left: 10px;
  z-index: 6;
  display: flex;
  flex-wrap: wrap;
  align-items: center;
  gap: 5px;
  max-width: calc(100% - 170px);
  pointer-events: auto;
}
.viz-prof-chip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 7px;
  border-radius: 5px;
  border: 1px solid rgba(148, 163, 184, 0.28);
  background: rgba(15, 23, 42, 0.78);
  color: #e2e8f0;
  font-family: var(--font-mono);
  font-size: 10px;
  line-height: 1.4;
  cursor: pointer;
  backdrop-filter: blur(6px);
  transition: border-color 0.12s ease, background 0.12s ease, transform 0.12s ease;
}
.viz-prof-chip:hover,
.viz-prof-chip.is-hovered {
  border-color: var(--prof-color, #06b6d4);
  background: rgba(15, 23, 42, 0.94);
  transform: translateY(-1px);
}
.viz-prof-chip i {
  display: inline-block;
  width: 11px;
  height: 2.5px;
  border-radius: 2px;
  background: var(--prof-color, #06b6d4);
}
.viz-prof-chip small {
  opacity: 0.7;
  font-size: 9px;
  text-transform: uppercase;
}
.studio-root[data-theme="light"] .viz-prof-chip {
  background: rgba(255, 255, 255, 0.88);
  border-color: rgba(15, 23, 42, 0.16);
  color: #0f172a;
}
.studio-root[data-theme="light"] .viz-prof-chip:hover,
.studio-root[data-theme="light"] .viz-prof-chip.is-hovered {
  background: rgba(255, 255, 255, 0.98);
  border-color: var(--prof-color, #0891b2);
}
.studio-root[data-theme="light"] .viz-diag-tt-code {
  color: #b91c1c;
}
.studio-root[data-theme="light"] .viz-diag-tooltip.is-warning .viz-diag-tt-code {
  color: #b45309;
}
.studio-root[data-theme="light"] .viz-diag-tt-coord {
  color: #64748b;
}
.studio-root[data-theme="light"] .viz-diag-tt-ctx {
  color: #0369a1;
}
.studio-root[data-theme="light"] .viz-diag-tt-msg {
  color: #1e293b;
}
.studio-root[data-theme="light"] .viz-diag-tt-hint {
  border-top-color: rgba(15, 23, 42, 0.10);
  color: #334155;
}
.studio-root[data-theme="light"] .viz-diag-tt-hint strong {
  color: #0284c7;
}

.viz-gouge-pill {
  position: absolute;
  top: 10px;
  right: 10px;
  z-index: 5;
  border: 1.5px solid #f472b6;
  background: rgba(190, 24, 93, 0.94);
  color: #ffffff;
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 700;
  padding: 5px 11px;
  border-radius: 999px;
  cursor: pointer;
  box-shadow: 0 0 14px rgba(236, 72, 153, 0.55);
}
.viz-gouge-pill.below-crash {
  top: 44px;
}
.viz-gouge-pill:hover {
  background: #db2777;
}

.viz-handoff-card {
  position: absolute;
  top: 10px;
  right: 10px;
  z-index: 4;
  max-width: 300px;
  background: color-mix(in srgb, var(--bg-surface) 92%, transparent);
  border: 1px solid var(--border-strong);
  border-radius: 6px;
  backdrop-filter: blur(5px);
  box-shadow: 0 6px 18px rgba(0, 0, 0, 0.28);
  overflow: hidden;
  font-size: 11px;
}
.viz-handoff-card.has-crash {
  top: 44px;
}
.viz-handoff-card.mode-probe {
  border-color: rgba(232, 121, 249, 0.65);
}
.viz-handoff-card.mode-guided {
  border-color: rgba(34, 211, 238, 0.72);
}
.viz-handoff-card.mode-manual {
  border-color: rgba(245, 158, 11, 0.65);
}
.viz-handoff-hdr {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 5px 9px;
  cursor: pointer;
  background: var(--bg-elevated);
  border: none;
  width: 100%;
  text-align: left;
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 700;
}
.viz-handoff-card.mode-probe .viz-handoff-hdr {
  color: #e879f9;
}
.viz-handoff-card.mode-guided .viz-handoff-hdr {
  color: #22d3ee;
  background: rgba(6, 182, 212, 0.14);
}
.studio-root[data-theme="light"] .viz-handoff-card.mode-guided .viz-handoff-hdr {
  color: #0e7490;
  background: rgba(6, 182, 212, 0.12);
}
.viz-handoff-card.mode-manual .viz-handoff-hdr {
  color: var(--amber);
}
.viz-handoff-body {
  padding: 6px 9px 7px;
  border-top: 1px solid var(--border);
  color: var(--text-secondary);
  line-height: 1.4;
}
.viz-handoff-card.collapsed .viz-handoff-body,
.viz-handoff-card.is-ref-card.collapsed .viz-handoff-body {
  display: none !important;
}
.viz-handoff-list {
  margin: 0;
  padding-left: 15px;
}
.viz-handoff-list li {
  margin: 2px 0;
}

/* Upgraded 4-Axis Setup Referencing Card */
.viz-handoff-card.is-ref-card {
  width: 318px;
  max-width: calc(100% - 20px);
  max-height: calc(100% - 20px);
  display: flex;
  flex-direction: column;
}
.viz-handoff-card.is-ref-card.has-crash {
  max-height: calc(100% - 54px);
}
.viz-handoff-card.is-ref-card.collapsed {
  width: auto;
  max-height: none;
}
.viz-handoff-card.is-ref-card .viz-handoff-hdr {
  flex-shrink: 0;
}
.viz-handoff-card.mode-datum {
  border-color: rgba(56, 189, 248, 0.55);
}
.viz-handoff-title-wrap {
  display: inline-flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
  min-width: 0;
}
.viz-handoff-hdr-right {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
}
.viz-ref-wo-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 3px;
  background: rgba(56, 189, 248, 0.18);
  border: 1px solid rgba(56, 189, 248, 0.45);
  color: #38bdf8;
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 700;
}
.studio-root[data-theme="light"] .viz-ref-wo-pill {
  background: rgba(2, 132, 199, 0.12);
  border-color: rgba(2, 132, 199, 0.40);
  color: #0369a1;
}
.viz-ref-mode-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 3px;
  background: var(--accent-bg);
  border: 1px solid var(--chip-border);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 600;
}
.viz-ref-hdr-pill.is-2phase {
  display: inline-flex;
  align-items: center;
  padding: 1px 5px;
  border-radius: 3px;
  background: rgba(245, 158, 11, 0.16);
  border: 1px solid rgba(245, 158, 11, 0.45);
  color: #fbbf24;
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 700;
  text-transform: uppercase;
  letter-spacing: 0.03em;
}
.studio-root[data-theme="light"] .viz-ref-hdr-pill.is-2phase {
  color: #b45309;
  background: rgba(245, 158, 11, 0.14);
}
.viz-ref-reset-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 3px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  cursor: pointer;
}
.viz-ref-reset-pill:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}

.viz-handoff-card.is-ref-card .viz-handoff-body {
  padding: 7px 8px 10px;
  flex: 1 1 auto;
  min-height: 0;
  max-height: min(460px, calc(100vh - 220px));
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.viz-handoff-card.is-ref-card .viz-handoff-body > * {
  flex-shrink: 0;
}
.viz-handoff-card.is-ref-card.collapsed .viz-handoff-body {
  display: none;
}

/* 2-Phase Switcher */
.viz-ref-phase-bar {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 4px;
  padding: 2px;
  border-radius: 5px;
  background: var(--bg-elevated);
  border: 1px solid var(--border);
}
.viz-ref-phase-btn {
  border: 1px solid transparent;
  border-radius: 3.5px;
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  padding: 4px 6px;
  cursor: pointer;
  transition: background 0.14s, color 0.14s, border-color 0.14s;
}
.viz-ref-phase-btn:hover {
  color: var(--text-primary);
  background: var(--bg-hover);
}
.viz-ref-phase-btn.active {
  background: rgba(56, 189, 248, 0.16);
  border-color: rgba(56, 189, 248, 0.45);
  color: #38bdf8;
}
.studio-root[data-theme="light"] .viz-ref-phase-btn.active {
  background: rgba(2, 132, 199, 0.14);
  border-color: rgba(2, 132, 199, 0.42);
  color: #0369a1;
}
.viz-ref-precut-note {
  padding: 5px 7px;
  border-radius: 4px;
  border: 1px dashed rgba(245, 158, 11, 0.48);
  background: rgba(245, 158, 11, 0.09);
  color: #fbbf24;
  font-size: 10px;
  line-height: 1.35;
}
.studio-root[data-theme="light"] .viz-ref-precut-note {
  color: #92400e;
  background: rgba(245, 158, 11, 0.10);
}

/* 4-Axis Click-to-Focus Rows */
.viz-ref-axes {
  display: flex;
  flex-direction: column;
  gap: 4px;
}
.viz-ref-row {
  display: flex;
  flex-direction: column;
  gap: 2.5px;
  width: 100%;
  text-align: left;
  padding: 5px 7px;
  border-radius: 5px;
  border: 1px solid var(--border);
  background: color-mix(in srgb, var(--bg-elevated) 72%, transparent);
  color: var(--text-primary);
  cursor: pointer;
  transition: border-color 0.14s, background 0.14s, opacity 0.14s, box-shadow 0.14s;
}
.viz-ref-row:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.viz-ref-row.is-dimmed {
  opacity: 0.42;
}
.viz-ref-row.is-pending-postcut:not(.is-focused) {
  border-style: dashed;
  opacity: 0.62;
}
.viz-ref-row.is-focused.axis-rot {
  border-color: rgba(16, 185, 129, 0.85);
  background: rgba(16, 185, 129, 0.14);
  box-shadow: 0 0 0 1px rgba(16, 185, 129, 0.25);
}
.viz-ref-row.is-focused.axis-z {
  border-color: rgba(34, 211, 238, 0.85);
  background: rgba(34, 211, 238, 0.14);
  box-shadow: 0 0 0 1px rgba(34, 211, 238, 0.25);
}
.viz-ref-row.is-focused.axis-x {
  border-color: rgba(245, 158, 11, 0.85);
  background: rgba(245, 158, 11, 0.14);
  box-shadow: 0 0 0 1px rgba(245, 158, 11, 0.25);
}
.viz-ref-row.is-focused.axis-y {
  border-color: rgba(168, 85, 247, 0.85);
  background: rgba(168, 85, 247, 0.14);
  box-shadow: 0 0 0 1px rgba(168, 85, 247, 0.25);
}
.viz-ref-row.is-focused.axis-c {
  border-color: rgba(236, 72, 153, 0.85);
  background: rgba(236, 72, 153, 0.14);
  box-shadow: 0 0 0 1px rgba(236, 72, 153, 0.25);
}

.viz-ref-row-top {
  display: flex;
  align-items: center;
  gap: 5px;
  min-width: 0;
}
.viz-ref-axis-pill {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  min-width: 22px;
  padding: 1px 5px;
  border-radius: 3px;
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  flex-shrink: 0;
}
.viz-ref-axis-pill.axis-rot {
  background: rgba(16, 185, 129, 0.16);
  border: 1px solid rgba(16, 185, 129, 0.45);
  color: #34d399;
}
.viz-ref-axis-pill.axis-z {
  background: rgba(34, 211, 238, 0.16);
  border: 1px solid rgba(34, 211, 238, 0.45);
  color: #22d3ee;
}
.viz-ref-axis-pill.axis-x {
  background: rgba(245, 158, 11, 0.16);
  border: 1px solid rgba(245, 158, 11, 0.45);
  color: #fbbf24;
}
.viz-ref-axis-pill.axis-y {
  background: rgba(168, 85, 247, 0.16);
  border: 1px solid rgba(168, 85, 247, 0.45);
  color: #c084fc;
}
.viz-ref-axis-pill.axis-c {
  background: rgba(236, 72, 153, 0.16);
  border: 1px solid rgba(236, 72, 153, 0.45);
  color: #f472b6;
}
.studio-root[data-theme="light"] .viz-ref-axis-pill.axis-rot { color: #059669; }
.studio-root[data-theme="light"] .viz-ref-axis-pill.axis-z { color: #0891b2; }
.studio-root[data-theme="light"] .viz-ref-axis-pill.axis-x { color: #b45309; }
.studio-root[data-theme="light"] .viz-ref-axis-pill.axis-y { color: #7c3aed; }
.studio-root[data-theme="light"] .viz-ref-axis-pill.axis-c { color: #be185d; }

.viz-ref-axis-name {
  font-size: 10.5px;
  font-weight: 600;
  color: var(--text-primary);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.viz-ref-row-tags {
  margin-left: auto;
  display: inline-flex;
  align-items: center;
  gap: 3px;
  flex-shrink: 0;
}
.viz-ref-tag {
  padding: 0.5px 4.5px;
  border-radius: 3px;
  font-family: var(--font-mono);
  font-size: 8.5px;
  font-weight: 600;
  border: 1px solid var(--chip-border);
  color: var(--text-secondary);
  background: var(--bg-surface);
}
.viz-ref-tag.is-phase-pre_cut {
  border-color: rgba(16, 185, 129, 0.36);
  color: #34d399;
}
.viz-ref-tag.is-phase-post_cut {
  border-color: rgba(245, 158, 11, 0.38);
  color: #fbbf24;
}
.viz-ref-tag.is-phase-both {
  border-color: rgba(34, 211, 238, 0.38);
  color: #22d3ee;
}
.studio-root[data-theme="light"] .viz-ref-tag.is-phase-pre_cut { color: #059669; }
.studio-root[data-theme="light"] .viz-ref-tag.is-phase-post_cut { color: #b45309; }
.studio-root[data-theme="light"] .viz-ref-tag.is-phase-both { color: #0891b2; }

.viz-ref-row-summary {
  font-size: 10px;
  color: var(--text-secondary);
  line-height: 1.32;
}
.viz-ref-row-math {
  font-family: var(--font-mono);
  font-size: 9.5px;
  color: var(--text-muted);
  line-height: 1.3;
  word-break: break-word;
}
.viz-ref-row.is-focused .viz-ref-row-math {
  color: var(--text-primary);
}

/* Expandable Operator Checklist Drawer */
.viz-ref-checklist {
  border-top: 1px solid var(--border);
  padding-top: 4px;
}
.viz-ref-checklist-hdr {
  display: flex;
  align-items: center;
  justify-content: space-between;
  width: 100%;
  padding: 3px 4px;
  border: none;
  border-radius: 3px;
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 600;
  cursor: pointer;
}
.viz-ref-checklist-hdr:hover {
  color: var(--text-primary);
  background: var(--bg-hover);
}
.viz-ref-checklist-body {
  display: none;
  padding: 4px 2px 2px;
  font-size: 10px;
  color: var(--text-secondary);
}
.viz-ref-checklist.open .viz-ref-checklist-body {
  display: block;
}

/* Interactive Operator Checkpoint Confirm & Resume Panel */
.viz-cp-panel {
  position: absolute;
  left: 12px;
  bottom: 40px;
  transform: none;
  z-index: 6;
  width: min(340px, calc(100% - 24px));
  flex-direction: column;
  background: color-mix(in srgb, var(--bg-surface) 95%, transparent);
  border: 1.5px solid var(--amber);
  border-radius: 8px;
  box-shadow: 0 10px 26px rgba(0, 0, 0, 0.44);
  backdrop-filter: blur(6px);
  overflow: hidden;
}
.viz-cp-panel.is-guided-capture {
  border-color: #06b6d4;
}
.viz-cp-panel.is-operator-seed {
  border-color: #818cf8;
}
.viz-cp-panel.is-confirmed {
  border-color: var(--green);
}
.viz-cp-hdr {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  padding: 6px 10px;
  background: var(--amber-bg);
  border-bottom: 1px solid var(--border);
}
.viz-cp-panel.is-guided-capture .viz-cp-hdr {
  background: rgba(6, 182, 212, 0.16);
}
.viz-cp-panel.is-operator-seed .viz-cp-hdr {
  background: rgba(99, 102, 241, 0.18);
}
.viz-cp-panel.is-confirmed .viz-cp-hdr {
  background: var(--green-bg);
}
.viz-cp-badge {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 800;
  letter-spacing: 0.03em;
  color: var(--amber);
}
.viz-cp-panel.is-guided-capture .viz-cp-badge {
  color: #22d3ee;
}
.studio-root[data-theme="light"] .viz-cp-panel.is-guided-capture .viz-cp-badge {
  color: #0e7490;
}
.viz-cp-panel.is-operator-seed .viz-cp-badge {
  color: #a5b4fc;
}
.studio-root[data-theme="light"] .viz-cp-panel.is-operator-seed .viz-cp-badge {
  color: #4f46e5;
}
.viz-cp-panel.is-confirmed .viz-cp-badge {
  color: var(--green);
}
.viz-cp-title {
  font-size: 12px;
  font-weight: 700;
  color: var(--text-primary);
  padding: 6px 10px 3px;
}
.viz-cp-list {
  list-style: none;
  margin: 0;
  padding: 3px 10px 6px;
  display: flex;
  flex-direction: column;
  gap: 4px;
  max-height: 118px;
  overflow-y: auto;
}
.viz-cp-item {
  display: flex;
  align-items: flex-start;
  gap: 6px;
  font-size: 11px;
  color: var(--text-secondary);
  line-height: 1.32;
  cursor: pointer;
}
.viz-cp-item input[type="checkbox"] {
  margin-top: 2px;
  accent-color: var(--green);
  cursor: pointer;
  flex-shrink: 0;
}
.viz-cp-footer {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  padding: 6px 10px;
  background: var(--bg-elevated);
  border-top: 1px solid var(--border);
}
.viz-cp-confirm-btn {
  height: 27px;
  padding: 0 11px;
  border-radius: 5px;
  border: 1px solid #16a34a;
  background: #16a34a;
  color: #ffffff;
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 700;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  gap: 5px;
  white-space: nowrap;
}
.viz-cp-confirm-btn:hover {
  background: #22c55e;
  border-color: #22c55e;
}
.viz-cp-panel.is-guided-capture:not(.is-confirmed) .viz-cp-confirm-btn {
  background: #0891b2;
  border-color: #0891b2;
}
.viz-cp-panel.is-guided-capture:not(.is-confirmed) .viz-cp-confirm-btn:hover {
  background: #06b6d4;
  border-color: #06b6d4;
}
.viz-cp-dismiss {
  font-size: 11px;
  color: var(--text-muted);
  background: transparent;
  border: none;
  cursor: pointer;
  padding: 4px 6px;
}
.viz-cp-dismiss:hover {
  color: var(--text-primary);
}
.viz-mark.checkpoint {
  width: 5px;
  height: 13px;
  border-radius: 2px;
  background: #f59e0b;
  box-shadow: 0 0 5px rgba(245, 158, 11, 0.75);
}
.viz-mark.checkpoint.guided {
  background: #06b6d4;
  box-shadow: 0 0 6px rgba(6, 182, 212, 0.85);
}
.viz-mark.checkpoint.seed {
  background: #818cf8;
  box-shadow: 0 0 6px rgba(129, 140, 248, 0.85);
}
.viz-mark.tailstock-engage,
.viz-mark.tailstock-retract {
  width: 6px;
  height: 15px;
  border-radius: 2px;
  z-index: 3;
  pointer-events: auto;
  cursor: pointer;
}
.viz-mark.tailstock-engage {
  background: #10b981;
  box-shadow: 0 0 6px rgba(16, 185, 129, 0.85);
}
.viz-mark.tailstock-engage.is-manual {
  background: #f59e0b;
  box-shadow: 0 0 6px rgba(245, 158, 11, 0.85);
}
.viz-mark.tailstock-retract {
  background: #38bdf8;
  box-shadow: 0 0 6px rgba(56, 189, 248, 0.85);
}
.viz-mark.tailstock-engage:hover,
.viz-mark.tailstock-retract:hover {
  transform: translate(-50%, -50%) scaleY(1.22);
}

.viz-controls {
  padding: 8px 10px;
  background: var(--bg-app);
  border-top: 1px solid var(--border);
  min-width: 0;
}
.viz-ctrl-row {
  display: flex;
  align-items: center;
  gap: 5px;
  min-width: 0;
}
.viz-scrubber-wrap {
  flex: 1;
  position: relative;
  display: flex;
  align-items: center;
  min-width: 90px;
}
.viz-scrubber {
  width: 100%;
  accent-color: var(--accent);
  cursor: pointer;
  margin: 0;
  position: relative;
  z-index: 2;
}
.viz-scrubber-marks {
  position: absolute;
  inset: 0 7px;
  pointer-events: none;
  z-index: 3;
}
.viz-mark {
  position: absolute;
  top: 50%;
  transform: translate(-50%, -50%);
}
.viz-mark.step {
  width: 2px;
  height: 10px;
  background: var(--text-muted);
  opacity: 0.55;
}
.viz-mark.crash {
  width: 7px;
  height: 14px;
  border-radius: 2px;
  background: #ef4444;
  box-shadow: 0 0 6px #ef4444;
}
.viz-move-counter {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-secondary);
  min-width: 58px;
  text-align: right;
}

/* ===== GROUPED SEARCHABLE MACHINE PICKER (4-Layer Architecture) ===== */
.machine-picker {
  position: relative;
  display: inline-flex;
  align-items: center;
}
.machine-picker-native {
  position: absolute;
  width: 1px;
  height: 1px;
  opacity: 0;
  pointer-events: none;
}
.machine-picker-btn {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  height: 30px;
  max-width: 310px;
  padding: 0 10px;
  border-radius: var(--radius);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-primary);
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
  white-space: nowrap;
  transition: border-color 0.15s ease, background 0.15s ease;
}
.machine-picker-btn:hover,
.machine-picker.is-open .machine-picker-btn {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.machine-picker-label {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.machine-picker-caret {
  font-size: 10px;
  color: var(--text-muted);
  flex-shrink: 0;
}
.machine-cert-icon {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 16px;
  height: 16px;
  border-radius: 50%;
  flex-shrink: 0;
  color: var(--green);
  background: color-mix(in srgb, var(--green) 14%, transparent);
}
.machine-cert-icon[data-tier="controller_verified"] {
  color: var(--green);
  background: color-mix(in srgb, var(--green) 14%, transparent);
}
.machine-cert-icon[data-tier="shop_floor_proven"] {
  color: var(--green);
  background: color-mix(in srgb, var(--green) 16%, transparent);
}
.machine-cert-icon[data-tier="spec_verified"] {
  color: var(--amber);
  background: color-mix(in srgb, var(--amber) 13%, transparent);
}
.cert-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 999px;
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  letter-spacing: 0.03em;
  text-transform: uppercase;
  flex-shrink: 0;
  border: 1px solid transparent;
}
.cert-pill[data-tier="controller_verified"] {
  color: var(--green);
  background: color-mix(in srgb, var(--green) 11%, transparent);
  border-color: color-mix(in srgb, var(--green) 34%, transparent);
}
.cert-pill[data-tier="spec_verified"] {
  color: var(--c-mill3);
  background: color-mix(in srgb, var(--c-mill3) 11%, transparent);
  border-color: color-mix(in srgb, var(--c-mill3) 34%, transparent);
}
.cert-pill[data-tier="shop_floor_proven"] {
  color: var(--c-millturn);
  background: color-mix(in srgb, var(--c-millturn) 11%, transparent);
  border-color: color-mix(in srgb, var(--c-millturn) 34%, transparent);
}
.machine-popover {
  position: absolute;
  top: calc(100% + 6px);
  right: 0;
  left: auto;
  width: 460px;
  max-width: calc(100vw - 24px);
  max-height: 540px;
  display: none;
  flex-direction: column;
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  border-radius: 8px;
  box-shadow: var(--shadow);
  z-index: 80;
  overflow: hidden;
}
.machine-popover.align-left {
  left: 0;
  right: auto;
}
.machine-picker.is-open .machine-popover {
  display: flex;
}
.machine-popover-head {
  padding: 10px 12px 9px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-elevated);
  display: flex;
  flex-direction: column;
  gap: 7px;
  flex-shrink: 0;
}
.machine-popover-title {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-size: 11px;
  font-weight: 700;
  text-transform: uppercase;
  letter-spacing: 0.05em;
  color: var(--text-secondary);
}
.machine-popover-count {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  color: var(--accent);
  text-transform: none;
  letter-spacing: 0.01em;
}
.machine-flavor-strip {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  gap: 4px;
}
.machine-flavor-tab {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 4px;
  height: 24px;
  padding: 0 6px;
  border-radius: 5px;
  border: 1px solid var(--border);
  background: var(--bg-surface);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
  transition: border-color 0.12s ease, background 0.12s ease, color 0.12s ease;
}
.machine-flavor-tab:hover {
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.machine-flavor-tab.active {
  background: var(--accent-bg);
  border-color: var(--accent);
  color: var(--accent);
}
.machine-flavor-tab.is-current-program {
  font-weight: 700;
}
.machine-flavor-count {
  font-family: var(--font-mono);
  font-size: 10px;
  opacity: 0.85;
}
.machine-search {
  width: 100%;
  box-sizing: border-box;
  height: 30px;
  padding: 0 10px;
  border-radius: 6px;
  border: 1px solid var(--border);
  background: var(--bg-app);
  color: var(--text-primary);
  font-size: 12px;
  outline: none;
}
.machine-search:focus {
  border-color: var(--hover-border);
}
.machine-dialect-pills {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}
.dialect-pill {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  height: 22px;
  padding: 0 8px;
  border-radius: 999px;
  border: 1px solid var(--border);
  background: var(--bg-surface);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
  transition: border-color 0.12s ease, background 0.12s ease, color 0.12s ease;
}
.dialect-pill:hover {
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.dialect-pill.active {
  background: var(--accent-strong);
  border-color: var(--accent-strong);
  color: var(--on-accent);
}
.dialect-pill-count {
  font-family: var(--font-mono);
  font-size: 10px;
  opacity: 0.82;
}
.machine-preview-notice {
  padding: 6px 12px;
  background: var(--amber-bg);
  border-bottom: 1px solid color-mix(in srgb, var(--amber) 40%, var(--border));
  color: var(--amber);
  font-size: 11px;
  font-weight: 600;
  line-height: 1.35;
  flex-shrink: 0;
}
.machine-popover-list {
  overflow-y: auto;
  padding: 0 0 6px;
  flex: 1 1 auto;
  background: var(--bg-surface);
}
.machine-oem-group {
  position: sticky;
  top: 0;
  z-index: 2;
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 5px 12px;
  background: var(--bg-elevated);
  border-bottom: 1px solid var(--border);
  border-top: 1px solid var(--border);
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 800;
  letter-spacing: 0.07em;
  text-transform: uppercase;
  color: var(--text-secondary);
}
.machine-oem-group:first-child {
  border-top: none;
}
.machine-oem-count {
  font-size: 9.5px;
  font-weight: 700;
  color: var(--text-muted);
  padding: 0 5px;
  border-radius: 999px;
  background: var(--bg-surface);
  border: 1px solid var(--border);
}
.machine-item {
  width: 100%;
  text-align: left;
  background: transparent;
  border: none;
  border-bottom: 1px solid color-mix(in srgb, var(--border) 55%, transparent);
  padding: 8px 12px;
  cursor: pointer;
  display: flex;
  flex-direction: column;
  gap: 5px;
  color: var(--text-primary);
  font-family: inherit;
  transition: background 0.1s ease;
}
.machine-item:hover,
.machine-item.is-focused {
  background: var(--bg-hover);
  outline: none;
}
.machine-item.is-focused {
  box-shadow: inset 2px 0 0 var(--accent);
}
.machine-item.active {
  background: var(--accent-bg);
  box-shadow: inset 2px 0 0 var(--accent);
}
.machine-item.active.is-focused {
  background: color-mix(in srgb, var(--accent) 12%, transparent);
}
.machine-item-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.machine-item-badges {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  flex-shrink: 0;
}
.machine-ext-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 5px;
  border-radius: 4px;
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  background: var(--indigo-bg);
  color: var(--indigo);
  border: 1px solid var(--indigo-border);
}
.machine-ext-pill[data-ext=".min"] {
  background: var(--amber-bg);
  color: var(--amber);
  border-color: color-mix(in srgb, var(--amber) 40%, transparent);
}
.machine-item-name {
  font-size: 12.5px;
  font-weight: 700;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.machine-item-chips {
  display: flex;
  flex-wrap: wrap;
  gap: 4px;
}
.machine-spec-chip {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 4px;
  font-family: var(--font-mono);
  font-size: 10px;
  line-height: 1.45;
  color: var(--text-secondary);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  white-space: nowrap;
}
.machine-spec-chip.is-ctrl {
  color: var(--accent);
  background: var(--accent-bg);
  border-color: color-mix(in srgb, var(--accent) 32%, transparent);
  font-weight: 600;
}
.machine-spec-chip.is-kin {
  color: var(--indigo);
  background: var(--indigo-bg);
  border-color: var(--indigo-border);
}
.machine-spec-chip.is-code {
  color: var(--tok-unit);
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 30%, transparent);
}
.machine-empty {
  padding: 20px 14px;
  text-align: center;
  font-size: 12px;
  color: var(--text-muted);
}
.machine-popover-foot {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 10px;
  padding: 5px 12px;
  border-top: 1px solid var(--border);
  background: var(--bg-elevated);
  font-size: 10.5px;
  color: var(--text-muted);
  flex-shrink: 0;
}

/* ===== LOCAL-FIRST WORKSPACE SIDEBAR & MULTI-FILE TABS (DATASHEET PALETTE) ===== */
.btn-files {
  gap: 5px;
  font-weight: 500;
}
.btn-files.is-active {
  border-color: var(--border-strong);
  background: var(--accent-bg);
  color: var(--text-primary);
}
.btn-files-badge {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  padding: 0 5px;
  border-radius: 999px;
  background: var(--bg-app);
  color: var(--text-secondary);
  border: 1px solid var(--border);
}
.btn-files.is-active .btn-files-badge {
  background: var(--accent-strong);
  color: var(--on-accent);
  border-color: transparent;
}
.btn-ide {
  padding: 0 8px;
  font-size: 12px;
  font-weight: 500;
}
.btn-ide.active {
  background: var(--accent-strong);
  border-color: var(--accent-strong);
  color: var(--on-accent);
}
.btn-ide.active:hover {
  background: var(--accent-hover);
  border-color: var(--accent-hover);
  color: var(--on-accent);
}
select.btn-ide option {
  background: var(--bg-panel);
  color: var(--text-primary);
}
.stage-recovery-wrap {
  position: relative;
  display: inline-flex;
  align-items: center;
}
.stage-recovery-popover {
  position: absolute;
  top: calc(100% + 6px);
  right: 0;
  z-index: 60;
  min-width: 390px;
  background: var(--bg-panel);
  border: 1px solid var(--border-strong);
  border-radius: 8px;
  box-shadow: 0 12px 32px rgba(0, 0, 0, 0.38);
  padding: 10px 12px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.stage-recovery-popover[hidden] {
  display: none;
}
.stage-recovery-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 12px;
  font-weight: 600;
  color: var(--text-primary);
  border-bottom: 1px solid var(--border-subtle);
  padding-bottom: 6px;
}
.stage-recovery-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.stage-recovery-row {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 11px;
  color: var(--text-secondary);
}
.stage-recovery-name {
  min-width: 72px;
  font-weight: 600;
  color: var(--text-primary);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.stage-recovery-chk {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  white-space: nowrap;
  cursor: pointer;
}
.stage-recovery-num {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  white-space: nowrap;
}
.stage-recovery-num input {
  width: 56px;
  padding: 2px 5px;
  font-size: 11px;
  font-family: var(--font-mono);
  background: var(--bg-canvas);
  color: var(--text-primary);
  border: 1px solid var(--border-strong);
  border-radius: 4px;
}
.btn-review-trigger {
  border-color: color-mix(in srgb, var(--amber) 42%, var(--border-strong));
  color: var(--amber);
}
.btn-review-trigger:hover {
  border-color: var(--amber);
  background: var(--amber-bg);
}

.ws-sidebar {
  width: 248px;
  flex-shrink: 0;
  display: flex;
  flex-direction: column;
  min-height: 0;
  background: var(--bg-app);
  border-right: 1px solid var(--border);
  overflow: hidden;
  user-select: none;
}
.ws-sidebar.is-collapsed {
  display: none;
}
.ws-section {
  display: flex;
  flex-direction: column;
  min-height: 0;
}
.ws-my-programs {
  flex: 1 1 52%;
  border-bottom: 1px solid var(--border);
}
.ws-examples {
  flex: 1 1 48%;
}
.ws-section-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  padding: 8px 10px 6px;
  background: var(--bg-surface);
  border-bottom: 1px solid var(--border);
  flex-shrink: 0;
}
.ws-section-title {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  text-transform: uppercase;
  letter-spacing: 0.06em;
  color: var(--text-secondary);
  white-space: nowrap;
}
.ws-count {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  padding: 0 5px;
  border-radius: 999px;
  background: var(--bg-elevated);
  color: var(--text-muted);
  border: 1px solid var(--border);
}
.ws-head-actions {
  display: inline-flex;
  align-items: center;
  gap: 4px;
}
.ws-new-wrap {
  position: relative;
  display: inline-flex;
}
.ws-icon-btn {
  height: 22px;
  padding: 0 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 500;
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s, color 0.12s;
}
.ws-icon-btn:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.ws-icon-btn.is-accent {
  background: var(--accent-strong);
  border-color: var(--accent-strong);
  color: var(--on-accent);
  font-weight: 600;
}
.ws-icon-btn.is-accent:hover {
  background: var(--accent-hover);
  border-color: var(--accent-hover);
  color: var(--on-accent);
}
.ws-new-menu {
  position: absolute;
  top: calc(100% + 4px);
  right: 0;
  min-width: 162px;
  display: none;
  flex-direction: column;
  padding: 4px;
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  box-shadow: var(--shadow);
  z-index: 90;
}
.ws-new-wrap.is-open .ws-new-menu {
  display: flex;
}
.ws-new-menu button {
  display: flex;
  align-items: center;
  gap: 7px;
  width: 100%;
  padding: 6px 8px;
  border: none;
  border-radius: var(--radius-sm);
  background: transparent;
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 500;
  text-align: left;
  cursor: pointer;
}
.ws-new-menu button:hover {
  background: var(--bg-hover);
  color: var(--text-primary);
}
.ws-flavor-dot {
  width: 7px;
  height: 7px;
  border-radius: 1px;
  flex-shrink: 0;
  background: var(--c-mill3);
}
.ws-flavor-dot[data-flavor="mill_5axis"] { background: var(--c-mill5); }
.ws-flavor-dot[data-flavor="lathe"] { background: var(--c-lathe); }
.ws-flavor-dot[data-flavor="mill_turn"] { background: var(--c-millturn); }

.ws-folder-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  padding: 5px 10px;
  background: var(--green-bg);
  border-bottom: 1px solid color-mix(in srgb, var(--green) 35%, var(--border));
  font-size: 11px;
  color: var(--green);
  flex-shrink: 0;
}
.ws-folder-name {
  font-family: var(--font-mono);
  font-weight: 600;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.ws-folder-actions {
  display: inline-flex;
  gap: 4px;
  flex-shrink: 0;
}
.ws-folder-btn {
  border: 1px solid color-mix(in srgb, var(--green) 45%, transparent);
  background: transparent;
  color: var(--green);
  border-radius: 3px;
  font-size: 10px;
  font-weight: 600;
  padding: 1px 5px;
  cursor: pointer;
  font-family: inherit;
}
.ws-folder-btn:hover {
  background: color-mix(in srgb, var(--green) 16%, transparent);
}

.ws-file-list {
  flex: 1 1 auto;
  overflow-y: auto;
  padding: 4px 6px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.ws-empty {
  padding: 14px 10px;
  text-align: center;
  font-size: 11.5px;
  color: var(--text-muted);
  line-height: 1.45;
}
.ws-file-item {
  position: relative;
  display: flex;
  align-items: center;
  padding: 6px 7px 6px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid transparent;
  cursor: pointer;
  min-width: 0;
  transition: background 0.1s ease, border-color 0.1s ease;
}
.ws-file-item:hover {
  background: var(--bg-hover);
  border-color: var(--border);
}
.ws-file-item.is-menu-open {
  background: var(--bg-hover);
  border-color: var(--border-strong);
}
.ws-file-item.active {
  background: var(--accent-bg);
  border-color: var(--border-strong);
}
.ws-file-item.active:hover {
  background: var(--accent-bg);
  border-color: var(--hover-border);
}
.ws-flavor-tag {
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 700;
  letter-spacing: 0.03em;
  padding: 1px 4px;
  border-radius: 3px;
  flex-shrink: 0;
  background: color-mix(in srgb, var(--c-mill3) 14%, transparent);
  color: var(--c-mill3);
}
.ws-flavor-tag[data-flavor="mill_5axis"] {
  background: color-mix(in srgb, var(--c-mill5) 14%, transparent);
  color: var(--c-mill5);
}
.ws-flavor-tag[data-flavor="lathe"] {
  background: color-mix(in srgb, var(--c-lathe) 15%, transparent);
  color: var(--c-lathe);
}
.ws-flavor-tag[data-flavor="mill_turn"] {
  background: color-mix(in srgb, var(--c-millturn) 14%, transparent);
  color: var(--c-millturn);
}
.ws-file-main {
  flex: 1 1 auto;
  min-width: 0;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.ws-file-row-top {
  display: flex;
  align-items: center;
  gap: 5px;
  height: 24px;
  min-height: 24px;
  min-width: 0;
}
.ws-file-row-sub {
  display: flex;
  align-items: center;
  gap: 5px;
  height: 16px;
  min-height: 16px;
  min-width: 0;
  flex-wrap: nowrap;
  overflow: hidden;
}
.ws-file-name {
  flex: 1 1 auto;
  min-width: 0;
  font-size: 12px;
  font-weight: 500;
  line-height: 1.3;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.ws-file-item.active .ws-file-name {
  font-weight: 600;
}
.ws-file-meta {
  flex: 1 1 auto;
  min-width: 0;
  font-family: var(--font-mono);
  font-size: 9.5px;
  line-height: 1.25;
  color: var(--text-muted);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.ws-rename-input {
  width: 100%;
  height: 24px;
  padding: 0 5px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--accent);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 11.5px;
  outline: none;
}
.ws-file-menu-trigger {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 24px;
  height: 24px;
  min-width: 24px;
  padding: 0;
  border: 1px solid transparent;
  border-radius: var(--radius-sm);
  background: transparent;
  color: var(--text-muted);
  font-size: 15px;
  line-height: 1;
  cursor: pointer;
  flex-shrink: 0;
  opacity: 0.68;
  transition: background 0.1s ease, border-color 0.1s ease, color 0.1s ease, opacity 0.1s ease;
}
.ws-file-item:hover .ws-file-menu-trigger,
.ws-file-item.active .ws-file-menu-trigger,
.ws-file-item.is-menu-open .ws-file-menu-trigger,
.ws-file-menu-trigger:focus-visible {
  opacity: 1;
  color: var(--text-secondary);
}
.ws-file-menu-trigger:hover,
.ws-file-menu-trigger.is-open,
.ws-file-menu-trigger[aria-expanded="true"] {
  opacity: 1;
  background: var(--accent-bg);
  border-color: var(--border-strong);
  color: var(--text-primary);
}
.ws-file-menu-trigger:focus-visible {
  outline: 1.5px solid var(--accent);
  outline-offset: -1px;
}

/* ===== FLOATING FILE CARD CONTEXT MENU ===== */
.ws-file-context-menu {
  position: fixed;
  z-index: 950;
  min-width: 196px;
  max-width: 260px;
  padding: 4px;
  border-radius: 8px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-primary);
  box-shadow: var(--shadow), 0 4px 14px rgba(0, 0, 0, 0.18);
  display: flex;
  flex-direction: column;
  gap: 1px;
  overflow-y: auto;
  outline: none;
  animation: wsCtxMenuIn 0.09s ease-out;
}
.ws-file-context-menu[hidden] {
  display: none !important;
}
@keyframes wsCtxMenuIn {
  from {
    opacity: 0;
    transform: translateY(-3px) scale(0.985);
  }
  to {
    opacity: 1;
    transform: translateY(0) scale(1);
  }
}
.ws-ctx-menu-item {
  display: flex;
  align-items: center;
  gap: 8px;
  width: 100%;
  min-height: 30px;
  padding: 5px 9px;
  border: none;
  border-radius: 5px;
  background: transparent;
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 500;
  line-height: 1.25;
  text-align: left;
  cursor: pointer;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  transition: background 0.08s ease, color 0.08s ease;
}
.ws-ctx-menu-item:hover:not(:disabled),
.ws-ctx-menu-item:focus-visible:not(:disabled) {
  background: var(--bg-hover);
  color: var(--text-primary);
  outline: none;
}
.ws-ctx-menu-item:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}
.ws-ctx-menu-icon {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 15px;
  height: 15px;
  flex-shrink: 0;
  color: var(--text-muted);
}
.ws-ctx-menu-item:hover:not(:disabled) .ws-ctx-menu-icon,
.ws-ctx-menu-item:focus-visible:not(:disabled) .ws-ctx-menu-icon {
  color: var(--text-secondary);
}
.ws-ctx-menu-label {
  flex: 1 1 auto;
  min-width: 0;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.ws-ctx-menu-divider {
  height: 1px;
  margin: 4px 6px;
  background: var(--border);
  flex-shrink: 0;
}
.ws-ctx-menu-item.is-danger {
  color: var(--red);
}
.ws-ctx-menu-item.is-danger .ws-ctx-menu-icon {
  color: var(--red);
}
.ws-ctx-menu-item.is-danger:hover:not(:disabled),
.ws-ctx-menu-item.is-danger:focus-visible:not(:disabled) {
  background: var(--red-bg);
  color: var(--red);
}

.ws-tools-row {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 4px;
  padding: 6px 8px;
  border-top: 1px solid var(--border);
  background: var(--bg-surface);
  flex-shrink: 0;
}
.ws-mini-btn {
  flex: 1 1 auto;
  height: 23px;
  padding: 0 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 10.5px;
  font-weight: 500;
  cursor: pointer;
  white-space: nowrap;
  transition: border-color 0.12s, color 0.12s, background 0.12s;
}
.ws-mini-btn:hover {
  border-color: var(--hover-border);
  color: var(--text-primary);
  background: var(--bg-hover);
}

.ws-footer {
  padding: 8px 10px;
  border-top: 1px solid var(--border);
  background: var(--bg-surface);
  display: flex;
  flex-direction: column;
  gap: 6px;
  flex-shrink: 0;
}
.ws-privacy-pill {
  font-size: 10.5px;
  font-weight: 500;
  line-height: 1.35;
  padding: 5px 7px;
  border-radius: var(--radius-sm);
  background: var(--green-bg);
  color: var(--green);
  border: 1px solid color-mix(in srgb, var(--green) 32%, transparent);
}
.ws-report-btn {
  width: 100%;
  height: 26px;
  padding: 0 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 500;
  cursor: pointer;
  transition: border-color 0.12s, color 0.12s, background 0.12s;
}
.ws-report-btn:hover {
  border-color: var(--amber);
  color: var(--amber);
  background: var(--amber-bg);
}

/* ===== MULTI-FILE EDITOR TABS BAR ===== */
.editor-tabs-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  min-height: 34px;
  padding: 0 8px 0 4px;
  background: var(--bg-surface);
  border-bottom: 1px solid var(--border);
  flex-shrink: 0;
  overflow: hidden;
}
.editor-tabs-scroll {
  display: flex;
  align-items: stretch;
  gap: 2px;
  flex: 1 1 auto;
  min-width: 0;
  overflow-x: auto;
  scrollbar-width: thin;
}
.editor-tab {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 33px;
  max-width: 210px;
  padding: 0 8px 0 9px;
  border: none;
  border-bottom: 2px solid transparent;
  border-right: 1px solid color-mix(in srgb, var(--border) 70%, transparent);
  background: transparent;
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  white-space: nowrap;
  flex-shrink: 0;
  transition: background 0.1s, color 0.1s;
}
.editor-tab:hover {
  background: var(--bg-hover);
  color: var(--text-primary);
}
.editor-tab.active {
  background: var(--bg-app);
  color: var(--text-primary);
  font-weight: 600;
  border-bottom-color: var(--accent);
}
.editor-tab-label {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.editor-tab-badge {
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 600;
  text-transform: uppercase;
  padding: 1px 4px;
  border-radius: 3px;
  background: var(--bg-elevated);
  color: var(--text-muted);
  border: 1px solid var(--border);
}
.editor-tab-lock {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 18px;
  height: 18px;
  border-radius: 3px;
  font-size: 11px;
  line-height: 1;
  color: var(--text-muted);
  cursor: pointer;
  flex-shrink: 0;
  transition: opacity 0.12s, background 0.12s, color 0.12s;
}
.editor-tab-lock.is-unlocked {
  opacity: 0;
}
.editor-tab:hover .editor-tab-lock.is-unlocked,
.editor-tab.active .editor-tab-lock.is-unlocked,
.editor-tab-lock.is-unlocked:focus-visible {
  opacity: 0.65;
}
.editor-tab-lock.is-unlocked:hover {
  opacity: 1;
  background: var(--bg-hover);
  color: var(--text-primary);
}
.editor-tab-lock.is-locked-mine {
  opacity: 1;
  color: var(--accent-strong);
  background: color-mix(in srgb, var(--accent-strong) 14%, transparent);
}
.editor-tab-lock.is-locked-mine:hover {
  background: color-mix(in srgb, var(--accent-strong) 22%, transparent);
}
.editor-tab-lock.is-locked-other {
  opacity: 1;
  color: var(--amber);
  background: color-mix(in srgb, var(--amber) 14%, transparent);
}
.editor-tab-lock.is-locked-other:hover {
  background: color-mix(in srgb, var(--amber) 22%, transparent);
}
.editor-tab-close {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 16px;
  height: 16px;
  border-radius: 3px;
  font-size: 13px;
  line-height: 1;
  color: var(--text-muted);
  opacity: 0.7;
}
.editor-tab-close:hover {
  background: var(--bg-hover);
  color: var(--text-primary);
  opacity: 1;
}
.editor-tab-add {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 24px;
  height: 24px;
  align-self: center;
  margin-left: 3px;
  border-radius: var(--radius-sm);
  border: 1px solid transparent;
  background: transparent;
  color: var(--text-secondary);
  font-size: 15px;
  font-weight: 600;
  cursor: pointer;
  flex-shrink: 0;
}
.editor-tab-add:hover {
  background: var(--bg-hover);
  border-color: var(--border-strong);
  color: var(--text-primary);
}
.editor-tabs-right {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
}
.editor-find-btn {
  width: 24px;
  height: 22px;
  padding: 0;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-secondary);
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
  transition: background 0.12s, border-color 0.12s, color 0.12s;
}
.editor-find-btn:hover,
.editor-find-btn:focus-visible {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
  outline: none;
}
.editor-save-pill {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
  white-space: nowrap;
}
.editor-save-pill[hidden],
.editor-save-pill:empty {
  display: none;
}
.editor-save-pill.is-saved {
  color: var(--green);
}
.editor-save-pill.is-saving {
  color: var(--amber);
}
.editor-save-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
}

.example-edit-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 5px 12px;
  background: var(--amber-bg);
  border-bottom: 1px solid color-mix(in srgb, var(--amber) 40%, var(--border));
  color: var(--amber);
  font-size: 11.5px;
  font-weight: 600;
  flex-shrink: 0;
  flex-wrap: wrap;
}

/* Diagnostics & G-code review action bar */
.diag-action-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  background: var(--red-bg);
  border: 1px solid color-mix(in srgb, var(--red) 40%, transparent);
  color: var(--text-primary);
  font-size: 12px;
  flex-wrap: wrap;
}
.diag-action-bar strong {
  color: var(--red);
}
.gc-verify-actions {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.btn-review-inline {
  height: 24px;
  padding: 0 9px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--amber);
  background: var(--amber-bg);
  color: var(--amber);
  font-family: inherit;
  font-size: 11px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
}
.btn-review-inline:hover {
  background: var(--amber);
  color: #0a0a0b;
}

/* Drag-and-drop overlay */
.ws-drop-overlay {
  position: absolute;
  inset: 0;
  z-index: 250;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 18px;
  background: color-mix(in srgb, var(--bg-app) 82%, transparent);
  backdrop-filter: blur(5px);
  -webkit-backdrop-filter: blur(5px);
  pointer-events: none;
  opacity: 0;
  visibility: hidden;
  transition: opacity 0.14s ease, visibility 0s linear 0.14s;
}
.studio-root.is-dragover .ws-drop-overlay {
  opacity: 1;
  visibility: visible;
  transition: opacity 0.14s ease, visibility 0s;
}
.ws-drop-frame {
  width: 100%;
  height: 100%;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 16px;
  border-radius: calc(var(--radius) + 2px);
  border: 1.5px dashed color-mix(in srgb, var(--accent) 38%, transparent);
}
.ws-drop-card {
  width: min(600px, 100%);
  padding: 22px 24px 18px;
  border-radius: calc(var(--radius) + 2px);
  border: 1.5px dashed var(--accent);
  background: var(--bg-surface);
  color: var(--text-primary);
  text-align: center;
  box-shadow: var(--shadow);
  transform: scale(0.985);
  transition: transform 0.14s ease;
}
.studio-root.is-dragover .ws-drop-card {
  transform: scale(1);
}
.ws-drop-head {
  display: flex;
  align-items: center;
  justify-content: center;
  gap: 10px;
  margin-bottom: 16px;
}
.ws-drop-badge-icon {
  width: 34px;
  height: 34px;
  border-radius: 50%;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  background: var(--accent-bg);
  border: 1px solid var(--border-strong);
  color: var(--accent);
  flex-shrink: 0;
}
.ws-drop-title {
  font-size: 15px;
  font-weight: 600;
  letter-spacing: -0.01em;
  color: var(--text-primary);
}
.ws-drop-targets {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 10px;
  text-align: left;
}
.ws-drop-target {
  display: flex;
  align-items: flex-start;
  gap: 11px;
  padding: 12px 13px;
  border-radius: var(--radius);
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
}
.ws-drop-target.is-cnc {
  border-color: color-mix(in srgb, var(--c-mill3) 42%, var(--border-strong));
}
.ws-drop-target.is-step {
  border-color: color-mix(in srgb, var(--copper) 45%, var(--border-strong));
}
.ws-drop-target-icon {
  width: 34px;
  height: 34px;
  border-radius: var(--radius-sm);
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
}
.ws-drop-target.is-cnc .ws-drop-target-icon {
  background: color-mix(in srgb, var(--c-mill3) 14%, transparent);
  color: var(--c-mill3);
  border: 1px solid color-mix(in srgb, var(--c-mill3) 34%, transparent);
}
.ws-drop-target.is-step .ws-drop-target-icon {
  background: var(--copper-bg);
  color: var(--copper);
  border: 1px solid var(--copper-border);
}
.ws-drop-target-body {
  min-width: 0;
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.ws-drop-target-pills {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
}
.ws-drop-ext {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  padding: 1px 6px;
  border-radius: var(--radius-sm);
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  color: var(--text-primary);
}
.ws-drop-target.is-cnc .ws-drop-ext {
  color: var(--c-mill3);
  border-color: color-mix(in srgb, var(--c-mill3) 38%, var(--border));
}
.ws-drop-target.is-step .ws-drop-ext {
  color: var(--copper);
  border-color: var(--copper-border);
}
.ws-drop-arrow {
  color: var(--text-muted);
  font-weight: 500;
  margin-right: 2px;
}
.ws-drop-action {
  font-size: 13px;
  font-weight: 600;
  color: var(--text-primary);
  line-height: 1.25;
}
.ws-drop-target-hint {
  font-size: 11.5px;
  color: var(--text-secondary);
  line-height: 1.35;
}
.ws-drop-sub {
  margin-top: 14px;
  font-size: 11.5px;
  color: var(--text-muted);
  text-align: center;
}
@media (max-width: 560px) {
  .ws-drop-targets {
    grid-template-columns: 1fr;
  }
}

/* In-shadow confirmation & safety guard modal */
.studio-modal-backdrop {
  position: fixed;
  inset: 0;
  z-index: 200;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 16px;
  background: rgba(0, 0, 0, 0.65);
  backdrop-filter: blur(2px);
}
.studio-modal {
  width: min(460px, 100%);
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius);
  box-shadow: var(--shadow);
  overflow: hidden;
  display: flex;
  flex-direction: column;
}
.studio-modal.is-danger {
  border-color: color-mix(in srgb, var(--red) 60%, var(--border-strong));
}
.studio-modal-head {
  padding: 12px 16px;
  background: var(--bg-elevated);
  border-bottom: 1px solid var(--border);
  font-size: 14px;
  font-weight: 600;
  color: var(--text-primary);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.studio-modal.is-danger .studio-modal-head {
  background: var(--red-bg);
  color: var(--red);
  border-bottom-color: color-mix(in srgb, var(--red) 35%, var(--border));
}
.studio-modal-body {
  padding: 14px 16px;
  font-size: 12.5px;
  line-height: 1.5;
  color: var(--text-secondary);
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.studio-modal-list {
  margin: 0;
  padding-left: 18px;
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 11.5px;
}
.studio-modal-foot {
  padding: 10px 16px;
  background: var(--bg-elevated);
  border-top: 1px solid var(--border);
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 8px;
  flex-wrap: wrap;
}
.btn-danger-outline {
  border-color: color-mix(in srgb, var(--red) 60%, transparent);
  color: var(--red);
  background: var(--red-bg);
  font-weight: 600;
}
.btn-danger-outline:hover {
  background: var(--red);
  border-color: var(--red);
  color: #ffffff;
}

/* Subtle toast feedback */
.studio-toast {
  position: absolute;
  bottom: 14px;
  left: 50%;
  transform: translateX(-50%) translateY(10px);
  z-index: 260;
  max-width: min(560px, calc(100% - 28px));
  padding: 7px 15px;
  border-radius: 999px;
  background: var(--bg-elevated);
  border: 1px solid var(--border-strong);
  color: var(--text-primary);
  font-size: 12px;
  font-weight: 500;
  text-align: center;
  box-shadow: var(--shadow);
  opacity: 0;
  pointer-events: none;
  transition: opacity 0.16s ease, transform 0.16s ease;
}
.studio-toast.is-warn {
  background: color-mix(in srgb, var(--amber-bg) 55%, var(--bg-elevated));
  border-color: color-mix(in srgb, var(--amber) 58%, var(--border-strong));
  color: var(--text-primary);
}
.studio-toast.visible {
  opacity: 1;
  transform: translateX(-50%) translateY(0);
}

/* ===== TOOL CRIB, WORKHOLDING, STEP IMPORT & PROVIDER MODALS (v0.18.9 / Issue #23) ===== */
.ws-step-btn {
  width: 100%;
  margin: 0 0 8px;
  padding: 6px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 600;
  cursor: pointer;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  transition: border-color 0.12s ease, background 0.12s ease;
}
.ws-step-btn:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.ws-step-pill {
  font-size: 10px;
  font-weight: 600;
  padding: 1px 6px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  color: var(--text-secondary);
  background: var(--bg-surface);
  white-space: nowrap;
}
.ws-step-pill.is-ready {
  border-color: color-mix(in srgb, var(--green) 45%, transparent);
  background: var(--green-bg);
  color: var(--green);
}

.step-summary-banner {
  display: none;
  align-items: flex-start;
  justify-content: space-between;
  gap: 10px;
  padding: 8px 12px;
  background: var(--bg-elevated);
  border-bottom: 1px solid var(--border);
  font-size: 12px;
  color: var(--text-primary);
}
.step-summary-banner.visible {
  display: flex;
}
.step-summary-main {
  display: flex;
  flex-direction: column;
  gap: 4px;
  min-width: 0;
}
.step-summary-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.step-summary-pill {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 8px;
  border-radius: 999px;
  background: var(--green-bg);
  border: 1px solid color-mix(in srgb, var(--green) 40%, transparent);
  color: var(--green);
  font-size: 11px;
  font-weight: 600;
}
.step-summary-meta {
  color: var(--text-secondary);
  font-size: 11.5px;
}
.step-summary-warns {
  margin: 2px 0 0;
  padding-left: 16px;
  color: var(--amber);
  font-size: 11.5px;
}

.tc-modal {
  width: min(980px, 96vw);
  max-height: 90vh;
}
.tc-step-modal {
  width: min(740px, 96vw);
  max-height: 90vh;
}
.tc-step-modal.tc-step-modal-wide {
  width: min(1040px, 96vw);
}
.tc-step-layout {
  display: grid;
  grid-template-columns: minmax(280px, 0.92fr) minmax(340px, 1.25fr);
  gap: 12px;
  align-items: start;
}
.tc-step-config-col {
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.tc-step-preview-panel {
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  background: var(--bg-elevated);
  display: flex;
  flex-direction: column;
  overflow: hidden;
}
.tc-step-preview-head {
  padding: 8px 10px;
  border-bottom: 1px solid var(--border);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}
.tc-preview-cams {
  display: inline-flex;
  gap: 4px;
}
.tc-step-preview-stage {
  position: relative;
  height: 290px;
  background: radial-gradient(circle at 50% 42%, color-mix(in srgb, var(--bg-surface) 92%, var(--accent) 8%), var(--bg-app));
  display: flex;
  align-items: center;
  justify-content: center;
  overflow: hidden;
}
.tc-step-preview-canvas {
  width: 100%;
  height: 100%;
  display: block;
  cursor: grab;
}
.tc-step-preview-canvas:active {
  cursor: grabbing;
}
.tc-preview-overlay {
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 8px;
  padding: 16px;
  text-align: center;
  font-size: 12px;
  color: var(--text-secondary);
}
.tc-preview-hint {
  position: absolute;
  right: 8px;
  bottom: 6px;
  font-size: 10.5px;
  color: var(--text-muted);
  pointer-events: none;
  background: color-mix(in srgb, var(--bg-app) 76%, transparent);
  padding: 2px 6px;
  border-radius: 3px;
}
.tc-step-preview-foot {
  padding: 7px 10px;
  border-top: 1px solid var(--border);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.tc-modal-body {
  overflow-y: auto;
  max-height: calc(90vh - 106px);
  gap: 12px;
}
.tc-modal-title-group {
  display: flex;
  align-items: center;
  gap: 14px;
  flex-wrap: wrap;
}
.tc-main-tabs {
  display: inline-flex;
  gap: 4px;
  background: var(--bg-app);
  padding: 2px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
}
.tc-main-tab {
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 600;
  padding: 4px 10px;
  border-radius: 3px;
  cursor: pointer;
}
.tc-main-tab:hover {
  color: var(--text-primary);
}
.tc-main-tab.is-active {
  background: var(--bg-surface);
  color: var(--text-primary);
  box-shadow: 0 1px 2px rgba(0, 0, 0, 0.18);
}

.tc-bar, .tc-subbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.tc-flavor-pills {
  display: inline-flex;
  gap: 4px;
  flex-wrap: wrap;
}
.tc-pill {
  padding: 4px 10px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 600;
  cursor: pointer;
}
.tc-pill:hover {
  color: var(--text-primary);
  border-color: var(--hover-border);
}
.tc-pill.is-active {
  background: var(--accent);
  color: var(--on-accent);
  border-color: var(--accent);
}
.tc-crib-controls, .tc-search-row, .tc-io-row, .tc-inline-row {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
}
.tc-inline-row {
  flex-wrap: nowrap;
}
.tc-input, .tc-select {
  height: 28px;
  padding: 0 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
}
.tc-inline-row .tc-input {
  flex: 1;
  min-width: 180px;
}
.tc-check-label {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 12px;
  color: var(--text-primary);
  cursor: pointer;
}
.tc-workspace-split {
  display: grid;
  grid-template-columns: 1fr;
  gap: 12px;
  min-height: 260px;
}
.tc-workspace-split.has-editor {
  grid-template-columns: minmax(0, 1.35fr) minmax(280px, 0.95fr);
}
.tc-table-wrap {
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  overflow: auto;
  max-height: 390px;
  background: var(--bg-app);
}
.tc-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 12px;
}
.tc-table th {
  position: sticky;
  top: 0;
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-weight: 600;
  text-align: left;
  padding: 7px 8px;
  border-bottom: 1px solid var(--border);
  font-size: 11px;
  white-space: nowrap;
}
.tc-table td {
  padding: 6px 8px;
  border-bottom: 1px solid var(--border);
  color: var(--text-primary);
  vertical-align: middle;
}
.tc-table tr:hover td {
  background: var(--bg-hover);
}
.tc-table tr.is-selected td {
  background: var(--accent-bg);
}
.tc-code-pill {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  padding: 2px 6px;
  border-radius: 3px;
  background: var(--bg-elevated);
  border: 1px solid var(--border-strong);
  color: var(--tok-num);
  white-space: nowrap;
}
.tc-id {
  font-family: var(--font-mono);
  font-size: 11.5px;
  color: var(--tok-kw);
}
.tc-cat-badge {
  display: inline-block;
  font-size: 10.5px;
  padding: 1px 6px;
  border-radius: 999px;
  background: var(--bg-elevated);
  border: 1px solid var(--border-strong);
  color: var(--text-secondary);
  white-space: nowrap;
}
.tc-ref-badge {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-size: 10.5px;
  font-weight: 600;
  padding: 2px 8px;
  border-radius: 999px;
  cursor: pointer;
  white-space: nowrap;
  transition: border-color 0.15s, background 0.15s, color 0.15s;
}
.tc-ref-badge.is-referenced {
  background: var(--green-bg);
  border: 1px solid color-mix(in srgb, var(--green) 55%, transparent);
  color: var(--green);
}
.tc-ref-badge.is-referenced:hover {
  border-color: var(--green);
}
.tc-ref-badge.is-unreferenced {
  background: var(--bg-elevated);
  border: 1px solid var(--border-strong);
  color: var(--text-secondary);
}
.tc-ref-badge.is-unreferenced:hover {
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.tc-ref-field {
  padding: 6px 8px;
  border-radius: var(--radius-sm);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
}
.tc-geom-cell {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-secondary);
}
.tc-row-actions {
  text-align: right;
  white-space: nowrap;
}
.tc-row-actions .ws-mini-btn {
  margin-left: 3px;
}
.tc-row-actions .ws-mini-btn.is-danger {
  color: var(--red);
}
.tc-empty {
  text-align: center;
  padding: 24px 12px !important;
  color: var(--text-muted) !important;
}

.tc-editor {
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  background: var(--bg-elevated);
  padding: 10px 12px;
  display: flex;
  flex-direction: column;
  gap: 10px;
  max-height: 390px;
  overflow-y: auto;
}
.tc-editor-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  color: var(--text-primary);
  font-size: 12.5px;
  padding-bottom: 6px;
  border-bottom: 1px solid var(--border);
}
.tc-editor-foot, .tc-setup-foot {
  display: flex;
  justify-content: flex-end;
  gap: 6px;
  padding-top: 6px;
  border-top: 1px solid var(--border);
}
.tc-form-grid {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
}
.tc-grid-2 { grid-template-columns: repeat(2, minmax(0, 1fr)); }
.tc-grid-3 { grid-template-columns: repeat(3, minmax(0, 1fr)); }
.tc-grid-4 { grid-template-columns: repeat(4, minmax(0, 1fr)); }
.tc-two-col {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 10px;
}
.tc-field {
  display: flex;
  flex-direction: column;
  gap: 3px;
  font-size: 11px;
  color: var(--text-secondary);
}
.tc-field input, .tc-field select {
  height: 28px;
  padding: 0 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
}
.tc-field input:focus, .tc-field select:focus {
  outline: none;
  border-color: var(--accent);
}
.tc-section-card {
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  background: var(--bg-elevated);
  padding: 12px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.tc-section-head {
  font-size: 12px;
  font-weight: 600;
  color: var(--text-primary);
}
.tc-hint {
  margin: 0;
  font-size: 11.5px;
  color: var(--text-secondary);
  line-height: 1.45;
}
.tc-radio-row {
  display: flex;
  align-items: center;
  gap: 14px;
  flex-wrap: wrap;
}
.tc-setup-form, .tc-provider-pane {
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.tc-provider-status {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 10px 12px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  flex-wrap: wrap;
}
.tc-provider-status.is-ready {
  border-color: color-mix(in srgb, var(--green) 45%, var(--border-strong));
  background: color-mix(in srgb, var(--green-bg) 55%, var(--bg-elevated));
}
.tc-provider-status-title {
  display: flex;
  align-items: center;
  gap: 7px;
  color: var(--text-primary);
  font-size: 12.5px;
}
.tc-provider-status-sub {
  margin-top: 2px;
  font-size: 11.5px;
  color: var(--text-secondary);
  word-break: break-all;
}
.tc-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  background: var(--amber);
  display: inline-block;
  flex-shrink: 0;
}
.tc-dot.is-ok {
  background: var(--green);
}
.tc-verify-msg {
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  font-size: 12px;
  border: 1px solid var(--border-strong);
}
.tc-verify-msg.is-ok {
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 45%, transparent);
  color: var(--green);
}
.tc-verify-msg.is-err {
  background: var(--red-bg);
  border-color: color-mix(in srgb, var(--red) 45%, transparent);
  color: var(--red);
}
.tc-verify-msg.is-info {
  background: var(--bg-elevated);
  color: var(--text-secondary);
}
.tc-err-box {
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  background: var(--red-bg);
  border: 1px solid color-mix(in srgb, var(--red) 45%, transparent);
  color: var(--red);
  font-size: 11.5px;
}
.tc-provider-callout {
  padding: 10px 12px;
  border-radius: var(--radius-sm);
  background: var(--amber-bg);
  border: 1px solid color-mix(in srgb, var(--amber) 45%, transparent);
  color: var(--text-primary);
  font-size: 12px;
}
.tc-step-file-card {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 10px 12px;
  border-radius: var(--radius-sm);
  background: var(--bg-elevated);
  border: 1px solid var(--border-strong);
  flex-wrap: wrap;
}
.tc-step-file-name {
  font-size: 13px;
  font-weight: 600;
  color: var(--text-primary);
  font-family: var(--font-mono);
}
.tc-step-file-meta {
  font-size: 11px;
  color: var(--text-secondary);
}
.tc-step-prov-pill {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  padding: 4px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  font-size: 11.5px;
  color: var(--text-primary);
}
.tc-step-prov-pill.is-ready {
  border-color: color-mix(in srgb, var(--green) 45%, transparent);
}
.tc-ver-badge {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 999px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  color: var(--accent);
  background: color-mix(in srgb, var(--accent) 14%, transparent);
  border: 1px solid color-mix(in srgb, var(--accent) 34%, transparent);
  line-height: 1.35;
}
.tc-step-modal-foot {
  justify-content: space-between;
}
.tc-step-foot-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  margin-left: auto;
}
.tc-powered-by,
.tc-powered-inline {
  display: inline-flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px;
  font-size: 11.5px;
  color: var(--text-muted);
}
.tc-powered-inline {
  margin-top: 4px;
}
.tc-powered-by a,
.tc-powered-inline a {
  color: var(--text-primary);
  text-decoration: none;
  border-bottom: 1px dotted color-mix(in srgb, var(--text-muted) 55%, transparent);
}
.tc-powered-by a:hover,
.tc-powered-inline a:hover {
  color: var(--accent);
  border-bottom-color: var(--accent);
}
.tc-inline-summary {
  min-height: 28px;
  padding: 5px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-app);
  color: var(--text-secondary);
  font-size: 11.5px;
  display: flex;
  align-items: center;
}
.tc-progress-box {
  padding: 10px 12px;
  border-radius: var(--radius-sm);
  background: var(--bg-elevated);
  border: 1px solid var(--accent);
}
.tc-progress-row {
  display: flex;
  align-items: center;
  gap: 8px;
  font-size: 12px;
  color: var(--text-primary);
}
.tc-spinner {
  width: 14px;
  height: 14px;
  border-radius: 50%;
  border: 2px solid var(--border-strong);
  border-top-color: var(--accent);
  animation: tc-spin 0.8s linear infinite;
  flex-shrink: 0;
}
@keyframes tc-spin {
  to { transform: rotate(360deg); }
}
.tc-elapsed {
  margin-left: auto;
  font-family: var(--font-mono);
  font-size: 11.5px;
  color: var(--text-secondary);
}
.tc-foot-note {
  margin-right: auto;
  font-size: 11px;
  color: var(--text-muted);
}

/* ===== STEP MATCH % PILL & DEVIATION BREAKDOWN CARD IN VISUALIZER HUD ===== */
.viz-step-match-wrap {
  position: absolute;
  bottom: 36px;
  right: 10px;
  max-height: calc(100% - 46px);
  z-index: 22;
  display: flex;
  flex-direction: column-reverse;
  align-items: flex-end;
  gap: 6px;
}
.viz-step-match-pill {
  flex-shrink: 0;
  padding: 5px 10px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: color-mix(in srgb, var(--bg-surface) 92%, transparent);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
  max-width: min(460px, 86vw);
  overflow: hidden;
  text-overflow: ellipsis;
  cursor: pointer;
  box-shadow: 0 4px 14px rgba(0, 0, 0, 0.25);
  backdrop-filter: blur(4px);
}
.viz-step-match-pill.is-ok {
  border-color: color-mix(in srgb, var(--green) 55%, transparent);
  background: color-mix(in srgb, var(--green-bg) 82%, var(--bg-surface));
  color: var(--green);
}
.viz-step-match-pill.is-warn {
  border-color: color-mix(in srgb, var(--amber) 55%, transparent);
  background: color-mix(in srgb, var(--amber-bg) 82%, var(--bg-surface));
  color: var(--amber);
}
.viz-step-match-pill.is-err {
  border-color: color-mix(in srgb, var(--red) 60%, transparent);
  background: color-mix(in srgb, var(--red-bg) 84%, var(--bg-surface));
  color: var(--red);
}
.viz-step-match-card {
  width: min(310px, 82vw);
  flex: 0 1 auto;
  min-height: 0;
  max-height: 100%;
  overflow-y: auto;
  padding: 10px 12px;
  border-radius: var(--radius);
  border: 1px solid var(--border-strong);
  background: color-mix(in srgb, var(--bg-surface) 96%, transparent);
  color: var(--text-primary);
  box-shadow: var(--shadow);
  backdrop-filter: blur(6px);
  display: flex;
  flex-direction: column;
  gap: 8px;
  font-size: 11.5px;
}
.viz-sm-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  font-size: 12px;
}
.viz-sm-close {
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-size: 15px;
  line-height: 1;
  cursor: pointer;
  padding: 0 4px;
}
.viz-sm-bar {
  height: 7px;
  width: 100%;
  border-radius: 999px;
  overflow: hidden;
  display: flex;
  background: var(--bg-elevated);
  border: 1px solid var(--border);
}
.viz-sm-seg {
  display: block;
  height: 100%;
}
.viz-sm-seg.is-match { background: #29cc7a; }
.viz-sm-seg.is-uncut { background: #fa5738; }
.viz-sm-seg.is-over  { background: #f52438; }
.viz-sm-stats {
  display: flex;
  flex-direction: column;
  gap: 3px;
  color: var(--text-secondary);
}
.viz-sm-stats strong {
  color: var(--text-primary);
}
.viz-sm-stats i {
  display: inline-block;
  width: 8px;
  height: 8px;
  border-radius: 2px;
  margin-right: 6px;
  vertical-align: middle;
}
.viz-sm-muted {
  color: var(--text-muted);
  font-size: 10.5px;
  margin-top: 2px;
}
.viz-sm-findings {
  margin: 0;
  padding-left: 15px;
  color: var(--text-secondary);
  font-size: 11px;
  line-height: 1.4;
}
.viz-sm-actions {
  display: flex;
  gap: 6px;
  flex-wrap: wrap;
}
.viz-sm-actions .viz-btn {
  flex: 1;
  text-align: center;
}

/* ===== PROCESS HEALTH & PARAMETER TUNER (LOAD & HEALTH TAB) ===== */
.health-mount {
  flex: 1;
  min-height: 0;
  display: flex;
  flex-direction: column;
}
.ph-root {
  display: flex;
  flex-direction: column;
  gap: 0;
  padding-bottom: 24px;
}

.ph-overview {
  border-bottom: 1px solid var(--border);
  background: var(--bg-app);
}
.ph-overview-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 10px 14px;
  border-bottom: 1px solid var(--border);
  flex-wrap: wrap;
}
.ph-context-pills {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
}
.ph-ctx-pill {
  font-size: 11.5px;
  color: var(--text-secondary);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  padding: 3px 8px;
}
.ph-ctx-pill strong {
  color: var(--text-primary);
  font-weight: 550;
}

.ph-autotune-bar {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.ph-profile-pills {
  display: inline-flex;
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  overflow: hidden;
  background: var(--bg-surface);
}
.ph-prof-pill {
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 500;
  padding: 4px 8px;
  cursor: pointer;
  border-right: 1px solid var(--border);
  transition: background 0.12s, color 0.12s;
}
.ph-prof-pill:last-child {
  border-right: none;
}
.ph-prof-pill:hover {
  color: var(--text-primary);
  background: var(--bg-hover);
}
.ph-prof-pill.active {
  background: var(--accent);
  color: var(--on-accent);
}
.ph-autotune-btn {
  height: 26px;
  font-size: 11.5px;
  padding: 0 10px;
}

.ph-kpi-grid {
  display: grid;
  grid-template-columns: repeat(4, 1fr);
}
.ph-kpi {
  padding: 10px 14px 11px;
  box-shadow: 1px 0 0 var(--border);
}
.ph-kpi:last-child {
  box-shadow: none;
}
.ph-kpi-lbl {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
}
.ph-kpi-val {
  font-size: 18px;
  font-weight: 550;
  letter-spacing: -0.02em;
  font-variant-numeric: tabular-nums;
  color: var(--text-primary);
  margin-top: 3px;
}
.ph-kpi-val.is-optimal, .ph-kpi-counts .is-optimal { color: var(--green); }
.ph-kpi-val.is-caution, .ph-kpi-counts .is-caution { color: var(--amber); }
.ph-kpi-val.is-risk, .ph-kpi-counts .is-risk { color: var(--red); }
.ph-kpi-counts {
  display: flex;
  align-items: center;
  gap: 5px;
  margin-top: 6px;
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 500;
  font-variant-numeric: tabular-nums;
  flex-wrap: wrap;
}
.ph-dot-sep {
  color: var(--text-muted);
}

/* Charts grid */
.ph-charts-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 10px;
  padding: 12px 14px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-surface);
}
.ph-chart-card {
  border: 1px solid var(--border);
  border-radius: var(--radius);
  background: var(--bg-elevated);
  padding: 10px 11px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  min-width: 0;
}
.ph-chart-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  flex-wrap: wrap;
}
.ph-chart-title {
  font-size: 11.5px;
  font-weight: 550;
  color: var(--text-primary);
}
.ph-chart-legend {
  display: inline-flex;
  align-items: center;
  gap: 7px;
  font-family: var(--font-mono);
  font-size: 9.5px;
  color: var(--text-muted);
  flex-wrap: wrap;
}
.ph-leg-item {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  white-space: nowrap;
}
.ph-leg-dot {
  display: inline-block;
  width: 6px;
  height: 6px;
  border-radius: 50%;
  flex-shrink: 0;
}
.ph-leg-dot.is-optimal { background: var(--green); }
.ph-leg-dot.is-caution { background: var(--amber); }
.ph-leg-dot.is-risk { background: var(--red); }

.ph-svg {
  width: 100%;
  height: 132px;
  display: block;
}
.ph-svg-axis {
  font-family: var(--font-mono);
  font-size: 9px;
  fill: var(--text-muted);
}
.ph-chart-bar {
  cursor: pointer;
}
.ph-chart-bar:hover rect {
  opacity: 1;
}

.ph-cyc-list {
  display: flex;
  flex-direction: column;
  gap: 5px;
  max-height: 132px;
  overflow-y: auto;
  overflow-x: hidden;
  padding-right: 2px;
}
.ph-cyc-row {
  display: grid;
  grid-template-columns: minmax(52px, 68px) 1fr 38px;
  align-items: center;
  gap: 5px;
  width: 100%;
  min-width: 0;
  border: 1px solid transparent;
  background: transparent;
  padding: 2px 4px;
  border-radius: var(--radius-sm);
  cursor: pointer;
  text-align: left;
  font-family: inherit;
}
.ph-cyc-row:hover {
  background: var(--bg-hover);
}
.ph-cyc-row.is-selected {
  background: var(--accent-bg);
  border-color: var(--border-strong);
}
.ph-cyc-name {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-secondary);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.ph-cyc-track {
  height: 7px;
  border-radius: 3px;
  background: var(--bg-app);
  border: 1px solid var(--border);
  overflow: hidden;
  display: block;
}
.ph-cyc-fill {
  display: block;
  height: 100%;
  border-radius: 2px;
}
.ph-cyc-fill.is-optimal { background: var(--green); }
.ph-cyc-fill.is-caution { background: var(--amber); }
.ph-cyc-fill.is-risk { background: var(--red); }
.ph-cyc-val {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-primary);
  text-align: right;
  font-variant-numeric: tabular-nums;
}

/* Operating windows & step cards */
.ph-ops-section {
  padding: 12px 14px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.ph-section-head {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  font-size: 12px;
  font-weight: 550;
  color: var(--text-primary);
}
.ph-section-hint {
  font-size: 11px;
  font-weight: 400;
  color: var(--text-muted);
}
.ph-ops-list {
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.ph-op-card {
  border: 1px solid var(--border);
  border-left: 3px solid var(--green);
  border-radius: var(--radius);
  background: var(--bg-surface);
  transition: border-color 0.14s, background 0.14s;
}
.ph-op-card.is-caution { border-left-color: var(--amber); }
.ph-op-card.is-risk { border-left-color: var(--red); }
.ph-op-card.is-expanded {
  border-color: var(--border-strong);
  border-left-width: 3px;
  background: var(--bg-elevated);
}
.ph-op-card.is-expanded.is-optimal { border-left-color: var(--green); }
.ph-op-card.is-expanded.is-caution { border-left-color: var(--amber); }
.ph-op-card.is-expanded.is-risk { border-left-color: var(--red); }

.ph-op-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 9px 12px 6px;
  cursor: pointer;
  flex-wrap: wrap;
}
.ph-op-header:hover .ph-op-title {
  color: var(--accent-hover);
}
.ph-op-title-row {
  display: flex;
  align-items: center;
  gap: 7px;
  min-width: 0;
  flex-wrap: wrap;
}
.ph-status-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  flex-shrink: 0;
}
.ph-status-dot.is-optimal { background: var(--green); }
.ph-status-dot.is-caution { background: var(--amber); }
.ph-status-dot.is-risk { background: var(--red); }
.ph-op-step {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  color: var(--text-muted);
}
.ph-op-title {
  font-size: 12.5px;
  font-weight: 500;
  color: var(--text-primary);
}
.ph-op-kind {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--tok-op);
  background: var(--bg-app);
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  padding: 1px 6px;
}
.ph-op-contour {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 500;
  color: var(--indigo);
  background: var(--indigo-bg);
  border: 1px solid var(--indigo-border);
  border-radius: 999px;
  padding: 1px 7px;
  max-width: 170px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.ph-op-tool {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
}
.ph-op-metrics {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
}
.ph-chip {
  font-family: var(--font-mono);
  font-size: 10.5px;
  padding: 2px 6px;
  border-radius: var(--radius-sm);
  background: var(--bg-app);
  border: 1px solid var(--border);
  color: var(--text-secondary);
  font-variant-numeric: tabular-nums;
}
.ph-chip.is-optimal { color: var(--green); border-color: rgba(76, 194, 131, 0.3); }
.ph-chip.is-caution { color: var(--amber); border-color: rgba(224, 179, 65, 0.35); background: var(--amber-bg); }
.ph-chip.is-risk { color: var(--red); border-color: rgba(240, 100, 90, 0.4); background: var(--red-bg); }
.ph-chevron {
  font-size: 11px;
  color: var(--text-muted);
  margin-left: 2px;
}

/* Mini bullet gauges */
.ph-bullets-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 10px;
  padding: 4px 12px 9px;
  cursor: pointer;
}
.ph-bullet {
  display: flex;
  flex-direction: column;
  gap: 3px;
  min-width: 0;
}
.ph-bullet.is-empty {
  opacity: 0.45;
}
.ph-bullet-head, .ph-bullet-foot {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 4px;
  font-family: var(--font-mono);
  font-size: 10px;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}
.ph-bullet-lbl {
  color: var(--text-muted);
  overflow: hidden;
  text-overflow: ellipsis;
}
.ph-bullet-val {
  color: var(--text-primary);
  font-weight: 550;
  flex-shrink: 0;
}
.ph-bullet-foot {
  color: var(--text-muted);
  font-size: 9.5px;
}
.ph-bullet-foot > span:first-child {
  overflow: hidden;
  text-overflow: ellipsis;
}
.ph-bullet-tag { flex-shrink: 0; }
.ph-bullet-tag.is-optimal { color: var(--green); }
.ph-bullet-tag.is-low, .ph-bullet-tag.is-high { color: var(--amber); }
.ph-bullet-tag.is-risk { color: var(--red); }

.ph-bullet-track {
  position: relative;
  height: 7px;
  border-radius: 3px;
  background: var(--bg-app);
  border: 1px solid var(--border);
  overflow: visible;
}
.ph-bullet-na {
  font-family: var(--font-mono);
  font-size: 8.5px;
  line-height: 6px;
  text-align: center;
  color: var(--text-muted);
}
.ph-bullet-opt {
  position: absolute;
  top: 0;
  bottom: 0;
  background: rgba(76, 194, 131, 0.32);
  border-left: 1px solid var(--green);
  border-right: 1px solid var(--green);
}
.ph-bullet-marker {
  position: absolute;
  top: -2px;
  width: 5px;
  height: 9px;
  border-radius: 2px;
  transform: translateX(-50%);
  background: var(--green);
  border: 1px solid var(--bg-app);
}
.ph-bullet-marker.is-low, .ph-bullet-marker.is-high { background: var(--amber); }
.ph-bullet-marker.is-risk { background: var(--red); }

.ph-op-note {
  margin: 0 12px 9px;
  padding: 5px 9px;
  border-radius: var(--radius-sm);
  font-size: 11.5px;
  line-height: 1.4;
}
.ph-op-note.is-caution {
  background: var(--amber-bg);
  color: var(--amber);
  border: 1px solid rgba(224, 179, 65, 0.28);
}
.ph-op-note.is-risk {
  background: var(--red-bg);
  color: var(--red);
  border: 1px solid rgba(240, 100, 90, 0.32);
}

/* Live Parameter Tuner Drawer */
.ph-tuner {
  border-top: 1px solid var(--border);
  padding: 11px 12px 12px;
  background: var(--bg-app);
  border-radius: 0 0 var(--radius) var(--radius);
  display: flex;
  flex-direction: column;
  gap: 11px;
}
.ph-tuner-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.ph-presets-bar {
  display: flex;
  align-items: center;
  gap: 5px;
}
.ph-presets-lbl {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
  margin-right: 2px;
}
.ph-preset-btn {
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 500;
  padding: 3px 9px;
  border-radius: var(--radius-sm);
  cursor: pointer;
}
.ph-preset-btn:hover {
  color: var(--text-primary);
  border-color: var(--hover-border);
}
.ph-preset-btn.active {
  background: var(--green-bg);
  border-color: var(--green);
  color: var(--green);
}
.ph-tuner-actions {
  display: flex;
  align-items: center;
  gap: 6px;
}
.ph-btn-sm {
  height: 25px;
  font-size: 11px;
  padding: 0 9px;
}

.ph-tuner-sliders {
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.ph-tuner-row {
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.ph-tuner-row-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.ph-tuner-lbl-wrap {
  display: flex;
  align-items: baseline;
  gap: 8px;
}
.ph-tuner-lbl {
  font-size: 12px;
  font-weight: 550;
  color: var(--text-primary);
}
.ph-tuner-opt {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
}
.ph-tuner-input-wrap {
  display: flex;
  align-items: center;
  gap: 6px;
}
.ph-pill {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 550;
  padding: 2px 6px;
  border-radius: var(--radius-sm);
}
.ph-pill.is-optimal { background: var(--green-bg); color: var(--green); }
.ph-pill.is-low, .ph-pill.is-high { background: var(--amber-bg); color: var(--amber); }
.ph-pill.is-risk { background: var(--red-bg); color: var(--red); }

.ph-num-input {
  width: 78px;
  height: 24px;
  padding: 0 6px;
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  background: var(--bg-surface);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-variant-numeric: tabular-nums;
  text-align: right;
}
.ph-num-input:focus {
  outline: none;
  border-color: var(--accent);
}
.ph-unit-tag, .ph-locked-val {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
}
.ph-tuner-sub {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
}

.ph-slider-wrap {
  display: flex;
  align-items: center;
}
.ph-range {
  -webkit-appearance: none;
  appearance: none;
  width: 100%;
  height: 9px;
  border-radius: 5px;
  border: 1px solid var(--border-strong);
  outline: none;
  cursor: pointer;
}
.ph-range::-webkit-slider-thumb {
  -webkit-appearance: none;
  appearance: none;
  width: 15px;
  height: 15px;
  border-radius: 50%;
  background: var(--text-primary);
  border: 2px solid var(--bg-app);
  box-shadow: 0 1px 4px rgba(0, 0, 0, 0.45);
  cursor: grab;
}
.ph-range::-moz-range-thumb {
  width: 15px;
  height: 15px;
  border-radius: 50%;
  background: var(--text-primary);
  border: 2px solid var(--bg-app);
  box-shadow: 0 1px 4px rgba(0, 0, 0, 0.45);
  cursor: grab;
}

.ph-preview-strip {
  display: grid;
  grid-template-columns: repeat(4, 1fr);
  gap: 8px;
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-surface);
}
.ph-prev-kpi {
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.ph-prev-lbl {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}
.ph-prev-val {
  font-family: var(--font-mono);
  font-size: 12.5px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
  color: var(--text-primary);
}
.ph-prev-val.is-optimal { color: var(--green); }
.ph-prev-val.is-caution { color: var(--amber); }
.ph-prev-val.is-risk { color: var(--red); }

/* ===== AUTO-DEFAULTS TRANSPARENCY & DIFF (calm, low-noise) ===== */

.ad-ghost-hint {
  color: var(--text-muted);
  opacity: 0.58;
  font-style: italic;
  pointer-events: none;
  user-select: none;
}

.ad-redundant-tok {
  opacity: 0.62;
  text-decoration: underline dotted color-mix(in srgb, var(--text-muted) 78%, transparent);
  text-underline-offset: 3px;
  text-decoration-thickness: 1px;
}

.sb-defaults-toggle {
  height: 20px;
  padding: 0 7px;
  border-radius: var(--radius-sm);
  border: 1px solid transparent;
  background: transparent;
  color: var(--text-muted);
  font-family: var(--font-mono);
  font-size: 10.5px;
  line-height: 18px;
  cursor: pointer;
  white-space: nowrap;
  flex-shrink: 0;
  transition: color 0.12s, background 0.12s, border-color 0.12s;
}
.sb-defaults-toggle[hidden] {
  display: none;
}
.sb-defaults-toggle:hover {
  color: var(--text-primary);
  border-color: var(--border-strong);
  background: var(--bg-elevated);
}
.sb-defaults-toggle.is-active {
  color: var(--text-primary);
  border-color: var(--border-strong);
  background: var(--accent-bg);
}

.def-peek-tooltip.is-interactive {
  pointer-events: auto;
}

.ad-hover-card {
  display: flex;
  flex-direction: column;
  gap: 5px;
  min-width: 220px;
}
.ad-hover-card.has-above {
  margin-top: 4px;
  padding-top: 6px;
  border-top: 1px solid var(--border);
}
.ad-hover-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
}
.ad-hover-key {
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 700;
  color: var(--text-primary);
}
.ad-hover-verdict,
.ad-verdict-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 3px;
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  white-space: nowrap;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
}
.ad-hover-verdict.is-same,
.ad-verdict-pill.is-same {
  color: var(--text-secondary);
  background: var(--bg-elevated);
  border-color: var(--border-strong);
}
.ad-hover-verdict.is-conservative,
.ad-verdict-pill.is-conservative {
  color: var(--green);
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 32%, transparent);
}
.ad-hover-verdict.is-aggressive,
.ad-verdict-pill.is-aggressive {
  color: var(--amber);
  background: var(--amber-bg);
  border-color: color-mix(in srgb, var(--amber) 38%, transparent);
}
.ad-hover-verdict.is-custom,
.ad-verdict-pill.is-custom {
  color: var(--text-secondary);
  background: var(--bg-elevated);
  border-color: var(--border);
}
.ad-hover-compare {
  display: flex;
  align-items: center;
  gap: 7px;
  flex-wrap: wrap;
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-primary);
}
.ad-cmp-lbl {
  color: var(--text-muted);
}
.ad-cmp-vs {
  color: var(--text-muted);
  font-size: 10px;
}
.ad-hover-reason {
  font-family: inherit;
  font-size: 11px;
  color: var(--text-secondary);
  line-height: 1.35;
}
.ad-hover-actions {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  padding-top: 2px;
}
.ad-hover-origin {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}
.ad-omit-btn,
.ad-use-auto-btn,
.ad-clean-btn {
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 500;
  padding: 3px 8px;
  border-radius: var(--radius-sm);
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s;
}
.ad-omit-btn:hover,
.ad-use-auto-btn:hover,
.ad-clean-btn:hover {
  background: var(--bg-hover, var(--bg-app));
  border-color: var(--hover-border, var(--text-muted));
}
.ad-use-auto-btn {
  padding: 2px 7px;
  font-size: 10.5px;
}

/* Calm collapsible Multi-Tool Plan card inside Load & Health */
.mtp-panel {
  border: 1px solid var(--border);
  border-radius: var(--radius);
  background: var(--bg-surface);
  overflow: hidden;
}
.mtp-panel-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 8px 12px;
  cursor: pointer;
  user-select: none;
  transition: background 0.12s;
}
.mtp-panel-head:hover {
  background: var(--bg-elevated);
}
.mtp-panel-head-left {
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
  flex-wrap: wrap;
}
.mtp-chevron {
  font-size: 11px;
  color: var(--text-muted);
  width: 10px;
  text-align: center;
  flex-shrink: 0;
}
.mtp-panel-title {
  font-size: 12px;
  font-weight: 600;
  color: var(--text-primary);
}
.mtp-panel-summary {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-secondary);
}
.mtp-saved-pill,
.mtp-saved-badge {
  display: inline-flex;
  align-items: center;
  padding: 1px 8px;
  border-radius: 999px;
  border: 1px solid color-mix(in srgb, var(--green) 34%, transparent);
  background: color-mix(in srgb, var(--green-bg) 78%, transparent);
  color: color-mix(in srgb, var(--green) 88%, var(--text-primary));
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 500;
  white-space: nowrap;
}
.mtp-panel-body {
  border-top: 1px solid var(--border);
  background: var(--bg-app);
  padding: 8px 10px 10px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.mtp-plan-card {
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  background: var(--bg-surface);
  padding: 9px 11px;
  display: flex;
  flex-direction: column;
  gap: 8px;
  transition: border-color 0.12s, background 0.12s;
}
.mtp-plan-card.is-clickable {
  cursor: pointer;
}
.mtp-plan-card.is-clickable:hover {
  border-color: var(--border-strong);
  background: color-mix(in srgb, var(--bg-elevated) 55%, var(--bg-surface));
}
.mtp-plan-card:focus-visible {
  outline: 1.5px solid var(--accent);
  outline-offset: 1px;
}
.mtp-plan-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.mtp-plan-head-left {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
  min-width: 0;
}
.mtp-plan-head-right {
  display: flex;
  align-items: center;
  flex-shrink: 0;
}
.mtp-boundary {
  font-family: var(--font-mono);
  font-size: 12px;
  font-weight: 600;
  color: var(--text-primary);
}
.mtp-line-pill,
.mtp-meta-chip,
.mtp-vol-badge {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10px;
  white-space: nowrap;
}
.mtp-vol-badge {
  color: var(--text-primary);
}
.mtp-policy-badge {
  display: inline-flex;
  align-items: center;
  padding: 1px 7px;
  border-radius: 999px;
  border: 1px solid color-mix(in srgb, var(--c-mill3) 34%, var(--border));
  background: color-mix(in srgb, var(--c-mill3) 12%, transparent);
  color: var(--c-mill3);
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  white-space: nowrap;
}
.mtp-policy-badge.is-fastest {
  border-color: color-mix(in srgb, var(--amber) 36%, var(--border));
  background: var(--amber-bg);
  color: var(--amber);
}
.mtp-policy-badge.is-tool_life {
  border-color: color-mix(in srgb, var(--green) 36%, var(--border));
  background: var(--green-bg);
  color: var(--green);
}
.mtp-details-btn {
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 10.5px;
  font-weight: 500;
  padding: 2px 8px;
  border-radius: var(--radius-sm);
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s, color 0.12s;
}
.mtp-details-btn:hover {
  background: var(--bg-hover);
  border-color: var(--border-strong);
  color: var(--text-primary);
}
.mtp-vol-bar {
  display: flex;
  width: 100%;
  height: 7px;
  border-radius: 999px;
  overflow: hidden;
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  gap: 1px;
}
.mtp-vol-seg {
  display: block;
  height: 100%;
  min-width: 3px;
  transition: opacity 0.12s;
}
.mtp-vol-seg:hover {
  opacity: 0.85;
}
.mtp-seg-0 { background: var(--c-mill3); }
.mtp-seg-1 { background: var(--green); }
.mtp-seg-2 { background: var(--amber); }
.mtp-seg-3 { background: var(--purple); }
.mtp-seg-4 { background: var(--copper); }

.mtp-chain {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px 6px;
  font-size: 11px;
  line-height: 1.4;
}
.mtp-chain-node {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-primary);
}
.mtp-seg-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
  display: inline-block;
}
.mtp-chain-tool {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  color: var(--text-primary);
}
.mtp-chain-meta {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
}
.mtp-chain-arrow {
  color: var(--text-muted);
  font-size: 11px;
  user-select: none;
}

.mtp-details {
  border-top: 1px solid var(--border);
  padding-top: 8px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.mtp-dispatched-list {
  display: flex;
  flex-direction: column;
  gap: 5px;
}
.mtp-dispatched-row {
  padding: 6px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid color-mix(in srgb, var(--border) 80%, transparent);
  background: var(--bg-app);
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.mtp-dispatched-main {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
}
.mtp-dispatched-tool {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  color: var(--text-primary);
}
.mtp-dispatched-type {
  font-size: 10.5px;
  color: var(--text-muted);
}
.mtp-role-badge {
  display: inline-flex;
  align-items: center;
  padding: 0 6px;
  border-radius: 3px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10px;
}
.mtp-dispatched-metrics {
  margin-left: auto;
  display: inline-flex;
  align-items: center;
  gap: 8px;
  font-family: var(--font-mono);
  font-size: 10.5px;
}
.mtp-metric-pct {
  color: var(--text-primary);
  font-weight: 600;
}
.mtp-metric-time {
  color: var(--text-secondary);
}
.mtp-item-reason {
  font-size: 11px;
  color: var(--text-secondary);
  padding-left: 13px;
  line-height: 1.4;
}
.mtp-time-summary {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px 12px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
  padding: 4px 2px 0;
}
.mtp-time-summary strong {
  color: var(--text-primary);
  font-weight: 600;
}
.mtp-time-saved-inline {
  color: color-mix(in srgb, var(--green) 88%, var(--text-primary));
  font-weight: 600;
}
.mtp-skipped-section {
  border-top: 1px dashed var(--border);
  padding-top: 7px;
  display: flex;
  flex-direction: column;
  gap: 4px;
}
.mtp-skipped-title {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  color: var(--text-muted);
  text-transform: uppercase;
  letter-spacing: 0.04em;
}
.mtp-skipped-list {
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.mtp-skipped-row {
  font-size: 11px;
  color: var(--text-muted);
  line-height: 1.4;
}
.mtp-skipped-lead code {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  border-radius: 3px;
  padding: 0 4px;
}
.mtp-skipped-dia {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}
.mtp-skipped-reason {
  color: var(--text-secondary);
}

/* Compact inline Multi-Tool chip in Steps Timeline */
.tl-mtp-list {
  display: flex;
  flex-direction: column;
  gap: 4px;
  margin-top: 6px;
}
.tl-mtp-chip {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 5px 6px;
  width: 100%;
  text-align: left;
  padding: 4px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 10.5px;
  cursor: pointer;
  transition: border-color 0.12s, background 0.12s;
}
.tl-mtp-chip:hover {
  border-color: var(--border-strong);
  background: var(--bg-hover);
  color: var(--text-primary);
}
.tl-mtp-tag {
  display: inline-flex;
  align-items: center;
  padding: 0 5px;
  border-radius: 999px;
  border: 1px solid color-mix(in srgb, var(--c-mill3) 34%, var(--border));
  background: color-mix(in srgb, var(--c-mill3) 12%, transparent);
  color: var(--c-mill3);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 600;
  white-space: nowrap;
}
.tl-mtp-tag.is-fastest {
  border-color: color-mix(in srgb, var(--amber) 36%, var(--border));
  background: var(--amber-bg);
  color: var(--amber);
}
.tl-mtp-tag.is-tool_life {
  border-color: color-mix(in srgb, var(--green) 36%, var(--border));
  background: var(--green-bg);
  color: var(--green);
}
.tl-mtp-chain {
  display: inline-flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 3px 4px;
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-primary);
}
.tl-mtp-pct {
  color: var(--text-secondary);
}
.tl-mtp-arrow {
  color: var(--text-muted);
}
.tl-mtp-saved {
  margin-left: auto;
  padding: 0 6px;
  border-radius: 999px;
  border: 1px solid color-mix(in srgb, var(--green) 32%, transparent);
  background: color-mix(in srgb, var(--green-bg) 75%, transparent);
  color: color-mix(in srgb, var(--green) 88%, var(--text-primary));
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 500;
  white-space: nowrap;
}
.studio-root[data-theme="light"] .mtp-plan-card {
  background: var(--bg-surface);
}
.studio-root[data-theme="light"] .mtp-dispatched-row {
  background: var(--bg-elevated);
}

/* Collapsible Auto-Defaults card inside Load & Health */
.ad-panel {
  border: 1px solid var(--border);
  border-radius: var(--radius);
  background: var(--bg-surface);
  overflow: hidden;
}
.ad-panel-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 8px 12px;
  cursor: pointer;
  user-select: none;
  transition: background 0.12s;
}
.ad-panel-head:hover {
  background: var(--bg-elevated);
}
.ad-panel-head-left {
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
  flex-wrap: wrap;
}
.ad-chevron {
  font-size: 11px;
  color: var(--text-muted);
  width: 10px;
  text-align: center;
  flex-shrink: 0;
}
.ad-panel-title {
  font-size: 12px;
  font-weight: 600;
  color: var(--text-primary);
}
.ad-panel-summary {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-secondary);
}
.ad-panel.is-all-auto {
  border-color: color-mix(in srgb, var(--green) 26%, var(--border));
}
.ad-all-auto-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 8px;
  border-radius: 999px;
  border: 1px solid color-mix(in srgb, var(--green) 32%, transparent);
  background: color-mix(in srgb, var(--green-bg) 72%, transparent);
  color: color-mix(in srgb, var(--green) 86%, var(--text-primary));
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 500;
}
.ad-strat-cell {
  display: inline-flex;
  align-items: center;
  gap: 5px;
}
.ad-auto-summary-table .ad-cell-params {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
  white-space: normal;
  line-height: 1.4;
}
.ad-panel-body {
  border-top: 1px solid var(--border);
  background: var(--bg-app);
  padding: 8px 10px 10px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.ad-table-wrap {
  width: 100%;
  overflow-x: auto;
}
.ad-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 11px;
}
.ad-table th {
  text-align: left;
  padding: 4px 7px;
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  color: var(--text-muted);
  border-bottom: 1px solid var(--border);
  white-space: nowrap;
}
.ad-table td {
  padding: 5px 7px;
  border-bottom: 1px solid color-mix(in srgb, var(--border) 60%, transparent);
  vertical-align: middle;
  color: var(--text-secondary);
  white-space: nowrap;
}
.ad-table tbody tr:last-child td {
  border-bottom: none;
}
.ad-table tbody tr:hover td {
  background: color-mix(in srgb, var(--bg-elevated) 65%, transparent);
}
.ad-cell-key,
.ad-cell-val,
.ad-cell-auto {
  font-family: var(--font-mono);
}
.ad-cell-key {
  color: var(--text-primary);
}
.ad-cell-auto {
  color: var(--text-muted);
}
.ad-cell-act {
  text-align: right;
}
.ad-line-btn {
  border: none;
  background: transparent;
  padding: 0;
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 11px;
  cursor: pointer;
  text-decoration: none;
}
.ad-line-btn:hover {
  color: var(--accent);
  text-decoration: underline;
}
.ad-origin-tag {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}
.ad-suggestions {
  display: flex;
  flex-direction: column;
  gap: 4px;
  padding-top: 2px;
}
.ad-suggestion-item {
  display: flex;
  align-items: baseline;
  justify-content: space-between;
  gap: 8px;
  padding: 5px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-surface);
  font-size: 11px;
  color: var(--text-secondary);
  line-height: 1.38;
}
.ad-suggestion-text {
  min-width: 0;
}

/* ===== RESOLVED OPERATION RECIPE, OP-LEVEL USE AUTO & AUTO ALL PREVIEW ===== */

.ph-recipe-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 6px 10px 7px;
  border-top: 1px solid color-mix(in srgb, var(--border) 68%, transparent);
  background: color-mix(in srgb, var(--bg-app) 55%, transparent);
  flex-wrap: wrap;
}
.ph-recipe-row.is-in-tooltip {
  padding: 0;
  border-top: none;
  background: transparent;
}
.ph-recipe-main {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
  min-width: 0;
  flex: 1 1 auto;
}
.ph-recipe-strategy {
  display: inline-flex;
  align-items: center;
  padding: 1px 6px;
  border-radius: 3px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  white-space: nowrap;
}
.ph-recipe-strategy.is-rct {
  color: var(--accent);
  background: var(--accent-bg);
  border-color: color-mix(in srgb, var(--accent) 34%, transparent);
}
.ph-recipe-zlevels {
  display: inline-flex;
  align-items: center;
  padding: 1px 5px;
  border-radius: 3px;
  border: 1px solid var(--border);
  background: var(--bg-surface);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10px;
  white-space: nowrap;
}
.ph-recipe-chips {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  flex-wrap: wrap;
}
.ph-recipe-chip {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  padding: 1px 6px;
  border-radius: 3px;
  border: 1px solid color-mix(in srgb, var(--border) 82%, transparent);
  background: var(--bg-surface);
  font-size: 10.5px;
  line-height: 1.45;
  white-space: nowrap;
}
.ph-recipe-chip.is-rct-boosted {
  border-color: color-mix(in srgb, var(--accent) 30%, var(--border));
}
.ph-recipe-chip-lbl {
  color: var(--text-muted);
  font-size: 10px;
}
.ph-recipe-chip-val {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-primary);
}
.ph-recipe-origin {
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 600;
  letter-spacing: 0.01em;
  padding: 0 4px;
  border-radius: 2px;
  color: var(--text-muted);
  background: color-mix(in srgb, var(--bg-elevated) 85%, transparent);
}
.ph-recipe-origin.is-auto {
  color: color-mix(in srgb, var(--green) 82%, var(--text-secondary));
  background: color-mix(in srgb, var(--green-bg) 70%, transparent);
}
.ph-recipe-origin.is-manual {
  color: var(--text-secondary);
  background: var(--bg-elevated);
}
.ph-recipe-origin.is-default {
  color: var(--text-muted);
  background: color-mix(in srgb, var(--bg-elevated) 70%, transparent);
}
.ph-recipe-act {
  display: flex;
  align-items: center;
  flex-shrink: 0;
}

.ad-panel-head-actions {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
}
.ad-auto-all-btn,
.ad-op-use-auto-btn {
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 500;
  padding: 3px 8px;
  border-radius: var(--radius-sm);
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s, color 0.12s;
}
.ad-auto-all-btn:hover,
.ad-op-use-auto-btn:hover {
  background: var(--bg-hover, var(--bg-app));
  border-color: var(--hover-border, var(--text-muted));
}
.ad-auto-all-btn.is-active {
  border-color: color-mix(in srgb, var(--accent) 48%, var(--border-strong));
  background: var(--accent-bg);
  color: var(--accent);
}
.ad-op-use-auto-btn {
  padding: 2px 7px;
  font-size: 10.5px;
}

.ad-op-group-row td {
  background: color-mix(in srgb, var(--bg-surface) 90%, var(--bg-elevated));
  border-top: 1px solid var(--border);
  border-bottom: 1px solid color-mix(in srgb, var(--border) 60%, transparent);
  padding: 5px 7px;
}
.ad-op-group-row:first-child td {
  border-top: none;
}
.ad-op-group-cell {
  display: flex;
  align-items: center;
  gap: 6px;
}
.ad-op-group-tool {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}
.ad-finish-tag {
  display: inline-flex;
  align-items: center;
  padding: 0 5px;
  border-radius: 3px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-muted);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 600;
}

/* Program-level Auto All live impact preview panel */
.ad-auto-all-panel {
  border-top: 1px solid var(--border);
  background: color-mix(in srgb, var(--bg-elevated) 62%, var(--bg-surface));
  padding: 10px 12px;
  display: flex;
  flex-direction: column;
  gap: 9px;
}
.ad-aa-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
}
.ad-aa-title {
  font-size: 11.5px;
  font-weight: 600;
  color: var(--text-primary);
}
.ad-aa-controls {
  display: flex;
  align-items: center;
  gap: 10px;
  flex-wrap: wrap;
}
.ad-aa-check {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 11px;
  color: var(--text-secondary);
  cursor: pointer;
  user-select: none;
}
.ad-aa-check input {
  accent-color: var(--accent);
  cursor: pointer;
}
.ad-aa-scope {
  background: var(--bg-surface);
  color: var(--text-primary);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  font-family: inherit;
  font-size: 11px;
  padding: 2px 6px;
  cursor: pointer;
}
.ad-aa-body {
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.ad-aa-status,
.ad-aa-empty {
  font-size: 11.5px;
  color: var(--text-secondary);
  padding: 4px 0;
}
.ad-aa-status.is-error {
  color: var(--red);
}
.ad-aa-summary {
  display: flex;
  align-items: baseline;
  gap: 6px;
  flex-wrap: wrap;
  font-size: 11.5px;
}
.ad-aa-count {
  font-weight: 600;
  color: var(--text-primary);
}
.ad-aa-kept {
  font-size: 11px;
  color: var(--text-muted);
}
.ad-aa-metrics {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 8px;
}
.ad-aa-metric {
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  background: var(--bg-surface);
  padding: 7px 9px;
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.ad-aa-metric.is-regression-warn {
  border-color: color-mix(in srgb, var(--amber) 55%, var(--border));
  background: color-mix(in srgb, var(--amber-bg) 70%, var(--bg-surface));
}
.ad-aa-metric-lbl {
  font-size: 10px;
  font-weight: 600;
  text-transform: uppercase;
  letter-spacing: 0.03em;
  color: var(--text-muted);
}
.ad-aa-metric-val {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-secondary);
}
.ad-aa-before-after strong {
  color: var(--text-primary);
}
.ad-aa-delta-pill {
  display: inline-flex;
  align-items: center;
  padding: 0 5px;
  border-radius: 3px;
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
}
.ad-aa-delta-pill.is-better {
  color: var(--green);
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 35%, transparent);
}
.ad-aa-delta-pill.is-slower {
  color: var(--amber);
  background: var(--amber-bg);
  border-color: color-mix(in srgb, var(--amber) 38%, transparent);
}
.ad-aa-regression-badge {
  display: inline-flex;
  align-items: center;
  padding: 0 5px;
  border-radius: 3px;
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  color: var(--amber);
  background: var(--amber-bg);
  border: 1px solid color-mix(in srgb, var(--amber) 45%, transparent);
}
.ad-aa-upgrades {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.ad-aa-upgrade-list {
  display: flex;
  align-items: center;
  gap: 5px;
  flex-wrap: wrap;
}
.ad-aa-upgrade-pill {
  display: inline-flex;
  align-items: center;
  padding: 1px 7px;
  border-radius: 3px;
  border: 1px solid color-mix(in srgb, var(--accent) 34%, transparent);
  background: var(--accent-bg);
  color: var(--accent);
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
}
.ad-aa-footer {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding-top: 2px;
  border-top: 1px solid color-mix(in srgb, var(--border) 65%, transparent);
}
.ad-aa-undo-hint {
  font-size: 10.5px;
  color: var(--text-muted);
}
.ad-aa-footer-btns {
  display: flex;
  align-items: center;
  gap: 6px;
}
.ad-aa-apply-btn {
  padding: 3px 10px;
  font-size: 11px;
}
.ad-aa-apply-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

/* Editor operation-line Resolved Recipe hover tooltip card */
.ad-recipe-hover-card {
  display: flex;
  flex-direction: column;
  gap: 6px;
  min-width: 240px;
  max-width: 430px;
}
.ad-recipe-hover-card.has-above {
  margin-top: 5px;
  padding-top: 6px;
  border-top: 1px solid var(--border);
}
.ad-recipe-hover-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.ad-recipe-hover-title {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
}
.ad-recipe-hover-kind {
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  text-transform: uppercase;
  letter-spacing: 0.03em;
  color: var(--text-muted);
}
.ad-recipe-hover-op {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  color: var(--text-primary);
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

@media (max-width: 640px) {
  .ad-aa-metrics {
    grid-template-columns: 1fr;
  }
}

/* ===== UPGRADED INTERACTIVE HEALTH CARD: FULL PARAMS, BENCHMARK & WHAT-IF SANDBOX ===== */

.ph-all-auto-btn {
  margin-left: 4px;
}
.ph-auto-bench-slot:empty {
  display: none;
}
.ph-auto-bench {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
  padding: 5px 9px;
  border-radius: var(--radius-sm);
  border: 1px solid color-mix(in srgb, var(--accent) 28%, var(--border));
  background: color-mix(in srgb, var(--accent-bg) 55%, var(--bg-surface));
  font-size: 11px;
  color: var(--text-secondary);
}
.ph-auto-bench.is-loading,
.ph-auto-bench.is-match {
  border-color: var(--border);
  background: var(--bg-surface);
  color: var(--text-muted);
}
.ph-auto-bench-lbl {
  color: var(--text-muted);
}
.ph-auto-bench-time {
  font-family: var(--font-mono);
  color: var(--text-primary);
}
.ph-auto-bench-meta {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
}
.ph-auto-bench-meta.is-better {
  color: var(--green);
}
.ph-auto-bench-meta.is-slower {
  color: var(--amber);
}
.ph-auto-bench-try {
  margin-left: auto;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 10.5px;
  font-weight: 500;
  padding: 1px 7px;
  border-radius: var(--radius-sm);
  cursor: pointer;
}
.ph-auto-bench-try:hover {
  background: var(--bg-hover, var(--bg-app));
  border-color: var(--hover-border, var(--text-muted));
}

.ph-tuner-row.is-param-auto .ph-num-input,
.ph-tuner-row.is-param-auto .ph-param-select {
  color: var(--text-secondary);
  border-style: dashed;
}
.ph-param-select,
.ph-unit-select {
  background: var(--bg-surface);
  color: var(--text-primary);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  font-family: var(--font-mono);
  font-size: 11px;
  padding: 2px 6px;
  height: 24px;
  cursor: pointer;
}
.ph-unit-select {
  padding: 2px 4px;
  font-size: 10.5px;
  color: var(--text-secondary);
}
.ph-param-auto-btn {
  height: 22px;
  padding: 0 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-muted);
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s, color 0.12s;
}
.ph-param-auto-btn:hover {
  color: var(--text-primary);
  border-color: var(--hover-border, var(--text-muted));
}
.ph-param-auto-btn.is-active {
  color: var(--green);
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 40%, transparent);
}

.ph-whatif-loading,
.ph-whatif-error {
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-surface);
  font-size: 11px;
  color: var(--text-secondary);
}
.ph-whatif-error {
  color: var(--red);
  border-color: color-mix(in srgb, var(--red) 45%, var(--border));
}
.ph-whatif-strip {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid color-mix(in srgb, var(--accent) 32%, var(--border));
  background: color-mix(in srgb, var(--bg-elevated) 75%, var(--bg-surface));
}
.ph-whatif-strip.is-improved {
  border-color: color-mix(in srgb, var(--green) 38%, var(--border));
}
.ph-whatif-strip.is-worsened {
  border-color: color-mix(in srgb, var(--amber) 58%, var(--border));
  background: color-mix(in srgb, var(--amber-bg) 68%, var(--bg-surface));
}
.ph-whatif-top {
  display: grid;
  grid-template-columns: minmax(0, 1.2fr) minmax(0, 1fr) minmax(0, 1fr);
  gap: 8px;
  align-items: start;
}
.ph-whatif-time,
.ph-whatif-strategy,
.ph-whatif-status-box {
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
}
.ph-whatif-time-row,
.ph-whatif-status-row {
  display: flex;
  align-items: center;
  gap: 5px;
  flex-wrap: wrap;
}
.ph-whatif-ba {
  font-family: var(--font-mono);
  font-size: 11.5px;
  color: var(--text-secondary);
}
.ph-whatif-ba strong {
  color: var(--text-primary);
}
.ph-whatif-prog {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}
.ph-whatif-strat-val {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  color: var(--text-primary);
}
.ph-whatif-strat-val.is-rct {
  color: var(--accent);
}
.ph-whatif-arrow {
  color: var(--text-muted);
  font-size: 10px;
}
.ph-whatif-warn-tag {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  color: var(--amber);
}
.ph-whatif-kpis {
  display: grid;
  grid-template-columns: repeat(4, minmax(0, 1fr));
  gap: 6px;
  padding-top: 6px;
  border-top: 1px solid color-mix(in srgb, var(--border) 68%, transparent);
}
@media (max-width: 720px) {
  .ph-whatif-top {
    grid-template-columns: 1fr;
  }
  .ph-whatif-kpis {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
}

@media (max-width: 1080px) {
  .ph-charts-grid {
    grid-template-columns: 1fr;
  }
}
@media (max-width: 720px) {
  .ph-kpi-grid, .ph-bullets-grid, .ph-preview-strip {
    grid-template-columns: repeat(2, 1fr);
  }
}

@media (max-width: 860px) {
  .tc-workspace-split.has-editor,
  .tc-step-layout,
  .tc-two-col,
  .tc-grid-3,
  .tc-grid-4 {
    grid-template-columns: 1fr;
  }
}

/* Responsive stacking on narrow HMI screens */
@media (max-width: 860px) {
  .workspace-panes {
    flex-direction: column;
  }
  .ws-sidebar {
    position: absolute;
    inset: 0 auto 0 0;
    z-index: 60;
    width: min(270px, 85vw);
    box-shadow: var(--shadow);
  }
  .splitter {
    width: 100%;
    height: 5px;
    cursor: row-resize;
    background-size: 100% 1px;
  }
  .pane-left, .pane-right {
    min-width: 0;
    flex: 1 1 50%;
  }
  .kpi-strip {
    grid-template-columns: repeat(2, 1fr);
  }
  .panel-tabs,
  .tab-list {
    min-width: 0;
  }
  .tab-list {
    overflow-x: auto;
    scrollbar-width: none;
  }
  .tab-list::-webkit-scrollbar {
    display: none;
  }
  .tab-btn {
    flex-shrink: 0;
    white-space: nowrap;
  }
  .sb-tip {
    display: none;
  }
  .editor-statusbar {
    flex-wrap: wrap;
    row-gap: 6px;
  }
}

/* ===== VISUAL PART ORIENTER (3-AXIS MULTI-SETUP) ===== */
.viz-btn.viz-orient-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  border-color: var(--copper-border, rgba(227, 154, 91, 0.45));
  background: var(--copper-bg, rgba(227, 154, 91, 0.12));
  color: var(--text-primary);
  font-weight: 600;
}
.viz-btn.viz-orient-btn:hover {
  border-color: var(--copper, #e39a5b);
  background: rgba(227, 154, 91, 0.22);
}

.ori-backdrop {
  position: fixed;
  inset: 0;
  z-index: 1200;
  background: rgba(4, 6, 10, 0.72);
  backdrop-filter: blur(4px);
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 16px;
}

.ori-modal {
  width: min(940px, 96vw);
  max-height: min(720px, 94vh);
  background: var(--bg-surface);
  color: var(--text-primary);
  border: 1px solid var(--border-strong);
  border-radius: 10px;
  box-shadow: var(--shadow);
  display: flex;
  flex-direction: column;
  overflow: hidden;
}

.ori-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 13px 18px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-elevated);
}

.ori-title-wrap {
  display: flex;
  align-items: center;
  gap: 11px;
  min-width: 0;
}

.ori-badge {
  flex-shrink: 0;
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 700;
  letter-spacing: 0.04em;
  padding: 3px 8px;
  border-radius: 4px;
  background: var(--copper-bg, rgba(227, 154, 91, 0.14));
  color: var(--copper, #e39a5b);
  border: 1px solid var(--copper-border, rgba(227, 154, 91, 0.36));
}

.ori-title {
  font-size: 14.5px;
  font-weight: 650;
  color: var(--text-primary);
  line-height: 1.25;
}

.ori-subtitle {
  font-size: 11.5px;
  color: var(--text-secondary);
  margin-top: 2px;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.ori-close-btn {
  appearance: none;
  background: transparent;
  border: 1px solid transparent;
  color: var(--text-secondary);
  font-size: 20px;
  line-height: 1;
  width: 28px;
  height: 28px;
  border-radius: var(--radius-sm);
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}
.ori-close-btn:hover {
  color: var(--text-primary);
  background: var(--bg-hover);
  border-color: var(--border);
}

.ori-body {
  display: grid;
  grid-template-columns: minmax(320px, 1.15fr) minmax(320px, 1fr);
  gap: 16px;
  padding: 16px 18px;
  overflow-y: auto;
  min-height: 0;
}

.ori-canvas-col {
  display: flex;
  flex-direction: column;
  gap: 10px;
  min-width: 0;
}

.ori-canvas-wrap {
  position: relative;
  border: 1px solid var(--border-strong);
  border-radius: 8px;
  overflow: hidden;
  background: var(--bg-app);
  display: flex;
  flex-direction: column;
}

.ori-canvas {
  width: 100%;
  height: 360px;
  display: block;
  touch-action: none;
  user-select: none;
}

.ori-canvas-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 6px 10px;
  border-top: 1px solid var(--border);
  background: var(--bg-elevated);
}

.ori-canvas-hint {
  font-size: 11px;
  color: var(--text-muted);
}

.ori-reset-cam-btn {
  appearance: none;
  background: transparent;
  border: 1px solid var(--border);
  color: var(--text-secondary);
  border-radius: var(--radius-sm);
  padding: 2px 8px;
  font-size: 11px;
  cursor: pointer;
}
.ori-reset-cam-btn:hover {
  color: var(--text-primary);
  border-color: var(--hover-border);
  background: var(--bg-hover);
}

.ori-face-legend {
  display: flex;
  flex-wrap: wrap;
  gap: 8px 12px;
  padding: 6px 10px;
  border-radius: 6px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
}

.ori-fchip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-size: 11px;
  color: var(--text-secondary);
}
.ori-fchip i {
  width: 9px;
  height: 9px;
  border-radius: 2px;
  display: inline-block;
}

.ori-controls-col {
  display: flex;
  flex-direction: column;
  gap: 12px;
  min-width: 0;
}

.ori-group {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.ori-group-title {
  font-size: 10.5px;
  font-weight: 650;
  text-transform: uppercase;
  letter-spacing: 0.06em;
  color: var(--text-muted);
}

.ori-btn-grid {
  display: grid;
  gap: 6px;
}
.ori-btn-grid.is-2col {
  grid-template-columns: repeat(2, minmax(0, 1fr));
}

.ori-move-btn {
  appearance: none;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  padding: 7px 10px;
  border-radius: 6px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  text-align: left;
  transition: border-color 0.12s ease, background 0.12s ease;
}
.ori-move-btn:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.ori-move-btn.active {
  border-color: var(--accent);
  background: var(--accent-bg);
  box-shadow: inset 0 0 0 1px var(--accent);
}

.ori-move-label {
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.ori-move-axis {
  flex-shrink: 0;
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 650;
  padding: 1px 5px;
  border-radius: 3px;
  color: var(--text-secondary);
  background: var(--bg-app);
  border: 1px solid var(--border);
}
.ori-move-btn.active .ori-move-axis {
  background: var(--accent);
  color: var(--on-accent);
  border-color: var(--accent);
}

.ori-summary-card {
  margin-top: auto;
  border: 1px solid var(--border-strong);
  border-radius: 8px;
  background: var(--bg-elevated);
  padding: 11px 12px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.ori-summary-lines {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.ori-summary-row {
  display: flex;
  align-items: baseline;
  gap: 8px;
  font-size: 12px;
  line-height: 1.4;
  color: var(--text-primary);
}
.ori-summary-row code {
  font-family: var(--font-mono);
  font-size: 11.5px;
  padding: 1px 4px;
  border-radius: 3px;
  background: var(--bg-app);
  border: 1px solid var(--border);
}
.ori-muted {
  color: var(--text-secondary);
}

.ori-summary-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
  transform: translateY(-1px);
}
.ori-summary-dot.is-up { background: #38bdf8; }
.ori-summary-dot.is-jaw { background: #fb923c; }
.ori-summary-dot.is-op1 { background: #60a5fa; }

.ori-snippet {
  border-top: 1px solid var(--border);
  padding-top: 8px;
}

.ori-snippet-hdr {
  font-size: 10px;
  font-weight: 650;
  text-transform: uppercase;
  letter-spacing: 0.06em;
  color: var(--text-muted);
  margin-bottom: 5px;
}

.ori-snippet-code {
  margin: 0;
  padding: 7px 9px;
  border-radius: 5px;
  background: var(--bg-app);
  border: 1px solid var(--border);
  font-family: var(--font-mono);
  font-size: 11px;
  line-height: 1.45;
  color: var(--text-primary);
  white-space: pre-wrap;
  word-break: break-word;
}

.ori-footer {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 12px 18px;
  border-top: 1px solid var(--border);
  background: var(--bg-elevated);
}

.ori-footer-note {
  font-size: 11.5px;
  color: var(--text-secondary);
}
.ori-footer-note code {
  font-family: var(--font-mono);
  font-size: 11px;
  padding: 1px 4px;
  border-radius: 3px;
  background: var(--bg-app);
  border: 1px solid var(--border);
}

.ori-footer-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.ori-btn {
  appearance: none;
  padding: 7px 14px;
  border-radius: 6px;
  font-size: 12.5px;
  font-weight: 600;
  cursor: pointer;
  border: 1px solid var(--border);
}
.ori-btn-secondary {
  background: transparent;
  color: var(--text-secondary);
}
.ori-btn-secondary:hover {
  color: var(--text-primary);
  background: var(--bg-hover);
  border-color: var(--hover-border);
}
.ori-btn-primary {
  background: var(--accent);
  color: var(--on-accent);
  border-color: var(--accent);
}
.ori-btn-primary:hover:not(:disabled) {
  background: var(--accent-hover);
}
.ori-btn-primary:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

@media (max-width: 760px) {
  .ori-body {
    grid-template-columns: 1fr;
  }
  .ori-canvas {
    height: 270px;
  }
  .ori-footer {
    flex-direction: column;
    align-items: stretch;
  }
  .ori-footer-actions {
    justify-content: flex-end;
  }
}

/* ===== FORMAL CERTIFICATION STATUS BADGE & G-CODE FAILURE HIGHLIGHTS ===== */
.cert-status-badge {
  appearance: none;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 26px;
  padding: 0 10px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-muted);
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  letter-spacing: 0.01em;
  white-space: nowrap;
  cursor: pointer;
  transition: background 0.14s ease, border-color 0.14s ease, color 0.14s ease, transform 0.1s ease;
}
.cert-status-badge:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.cert-status-badge[data-cert-state="idle"] {
  opacity: 0.78;
}
.cert-status-badge[data-cert-state="certifying"] {
  color: var(--amber);
  border-color: color-mix(in srgb, var(--amber) 40%, transparent);
  background: var(--amber-bg);
}
.cert-status-badge[data-cert-state="lean4"] {
  color: var(--green);
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 48%, transparent);
}
.cert-status-badge[data-cert-state="lean4"]:hover {
  background: color-mix(in srgb, var(--green) 18%, transparent);
  border-color: var(--green);
}
.cert-status-badge[data-cert-state="wasm_gate"] {
  color: var(--green);
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 36%, transparent);
}
.cert-status-badge[data-cert-state="wasm_gate"]:hover {
  background: color-mix(in srgb, var(--green) 16%, transparent);
  border-color: var(--green);
}
.cert-status-badge[data-cert-state="failed"] {
  color: var(--red);
  background: var(--red-bg);
  border-color: color-mix(in srgb, var(--red) 55%, transparent);
}
.cert-status-badge[data-cert-state="failed"]:hover {
  background: color-mix(in srgb, var(--red) 20%, transparent);
  border-color: var(--red);
}
.cert-status-badge[data-cert-state="unsupported"] {
  color: var(--amber);
  background: var(--amber-bg);
  border-color: color-mix(in srgb, var(--amber) 38%, transparent);
}

.cert-badge-icon {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-size: 11px;
  line-height: 1;
}
.cert-badge-spinner {
  display: none;
  width: 10px;
  height: 10px;
  border-radius: 50%;
  border: 1.5px solid currentColor;
  border-top-color: transparent;
  flex-shrink: 0;
}
.cert-status-badge[data-cert-state="certifying"] .cert-badge-spinner {
  display: inline-block;
  animation: clearnc-spin 0.75s linear infinite;
}
.cert-status-badge[data-cert-state="certifying"] .cert-badge-icon {
  display: none;
}

.btn-cert-report-inline {
  height: 24px;
  padding: 0 9px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--red);
  background: var(--red);
  color: #ffffff;
  font-family: inherit;
  font-size: 11px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
  transition: opacity 0.12s ease;
}
.btn-cert-report-inline:hover {
  opacity: 0.9;
}

.gc-cert-inline-pill {
  appearance: none;
  display: inline-flex;
  align-items: center;
  gap: 4px;
  height: 22px;
  padding: 0 8px;
  border-radius: 999px;
  border: 1px solid color-mix(in srgb, var(--green) 45%, transparent);
  background: color-mix(in srgb, var(--green) 14%, transparent);
  color: var(--green);
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  cursor: pointer;
}
.gc-cert-inline-pill:hover {
  background: color-mix(in srgb, var(--green) 22%, transparent);
  border-color: var(--green);
}

.gcode-row.is-cert-jump {
  animation: cncCertJumpFlash 1.25s ease-out;
  box-shadow: inset 3px 0 0 var(--red);
}
@keyframes cncCertJumpFlash {
  0% { background: color-mix(in srgb, var(--red) 34%, transparent); }
  100% { background: color-mix(in srgb, var(--red) 12%, transparent); }
}

/* ===== TEAM WORKSPACE MODE (ONLY VISIBLE WHEN data-team-mode="true") ===== */
.studio-root[data-team-mode="true"] .ws-sidebar {
  width: 284px;
}
.studio-root[data-team-mode="true"] .ws-my-programs {
  display: none;
}
.ws-team-panel {
  display: none;
  flex-direction: column;
  flex: 1 1 auto;
  min-height: 0;
  overflow: hidden;
  border-bottom: 1px solid var(--border);
}
.studio-root[data-team-mode="true"] .ws-team-panel {
  display: flex;
}
.studio-root[data-team-mode="true"] .ws-examples {
  flex: 0 0 auto;
  max-height: 36%;
}
.studio-root[data-team-mode="true"] .ws-examples.is-team-collapsed {
  flex: 0 0 auto;
  max-height: none;
}
.studio-root[data-team-mode="true"] .ws-examples.is-team-collapsed .ws-file-list {
  display: none;
}
.ws-ex-toggle-btn {
  display: none;
  align-items: center;
  gap: 5px;
  border: none;
  background: transparent;
  color: inherit;
  font: inherit;
  text-transform: inherit;
  letter-spacing: inherit;
  padding: 0;
  cursor: pointer;
}
.studio-root[data-team-mode="true"] .ws-ex-toggle-btn {
  display: inline-flex;
}
.studio-root[data-team-mode="true"] .ws-ex-static-label {
  display: none;
}
.ws-chevron {
  display: inline-block;
  font-size: 9px;
  line-height: 1;
  transition: transform 0.14s ease;
  color: var(--text-muted);
}
.is-collapsed-section .ws-chevron,
.is-team-collapsed .ws-chevron {
  transform: rotate(-90deg);
}

/* Top-right Compact Account Avatar Button & Floating Account/Company Menu */
.team-account-btn {
  position: relative;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 30px;
  height: 30px;
  padding: 0;
  border-radius: 50%;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  cursor: pointer;
  flex-shrink: 0;
  transition: border-color 0.14s ease, box-shadow 0.14s ease, transform 0.1s ease;
}
.team-account-btn:hover,
.team-account-btn.is-open,
.team-account-btn:focus-visible {
  border-color: var(--accent-strong);
  box-shadow: 0 0 0 2px color-mix(in srgb, var(--accent-strong) 24%, transparent);
  outline: none;
}
.team-account-btn .team-avatar {
  width: 26px;
  height: 26px;
  font-size: 10.5px;
}
.team-account-btn .team-sync-dot {
  position: absolute;
  right: -1px;
  bottom: -1px;
  width: 8px;
  height: 8px;
  border: 1.5px solid var(--bg-app);
  box-shadow: none;
}
.team-sync-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
  background: var(--text-muted);
}
.team-sync-dot[data-state="connected"] {
  background: var(--green);
}
.team-sync-dot[data-state="connecting"],
.team-sync-dot[data-state="reconnecting"] {
  background: var(--amber);
  animation: teamPulse 1.3s ease-in-out infinite;
}
@keyframes teamPulse {
  0%, 100% { opacity: 1; }
  50% { opacity: 0.35; }
}
.team-avatar {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 22px;
  height: 22px;
  border-radius: 50%;
  background: var(--accent-strong);
  color: var(--on-accent);
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  letter-spacing: 0.02em;
  flex-shrink: 0;
}
.team-account-menu {
  position: fixed;
  z-index: 140;
  min-width: 236px;
  max-width: 292px;
  padding: 6px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-primary);
  box-shadow: 0 12px 32px rgba(0, 0, 0, 0.38);
  display: flex;
  flex-direction: column;
  gap: 2px;
  overflow-y: auto;
}
.team-account-menu[hidden] {
  display: none;
}
.account-menu-header {
  padding: 7px 9px 6px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.account-menu-name {
  font-size: 12.5px;
  font-weight: 600;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.account-menu-email {
  font-size: 11px;
  color: var(--text-secondary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.account-menu-sync {
  margin-top: 3px;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-size: 10.5px;
  color: var(--text-muted);
}
.account-menu-section-label {
  padding: 4px 9px 2px;
  font-size: 10px;
  font-weight: 600;
  letter-spacing: 0.05em;
  text-transform: uppercase;
  color: var(--text-muted);
}
.account-menu-divider {
  height: 1px;
  margin: 4px 4px;
  background: var(--border);
}
.account-menu-item {
  width: 100%;
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 6px 9px;
  border-radius: var(--radius-sm);
  border: 0;
  background: transparent;
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 450;
  text-align: left;
  cursor: pointer;
  transition: background 0.1s ease, color 0.1s ease;
}
.account-menu-item:hover,
.account-menu-item:focus-visible {
  background: var(--bg-hover);
  outline: none;
}
.account-menu-item.is-active {
  font-weight: 600;
  color: var(--text-primary);
}
.account-menu-item.is-danger {
  color: var(--red);
}
.account-menu-item.is-danger:hover,
.account-menu-item.is-danger:focus-visible {
  background: color-mix(in srgb, var(--red) 12%, transparent);
}
.account-menu-check {
  width: 14px;
  height: 14px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
  color: var(--green);
  font-size: 12px;
  font-weight: 700;
}
.account-menu-icon {
  width: 14px;
  height: 14px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
  color: var(--text-secondary);
}
.account-menu-item-label {
  flex: 1;
  min-width: 0;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.account-menu-item-meta {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
  flex-shrink: 0;
}
.account-menu-empty {
  padding: 4px 9px 6px;
  font-size: 11px;
  color: var(--text-muted);
}

/* Team Sidebar Search & Quick Actions */
.ws-team-top {
  padding: 7px 8px 6px;
  display: flex;
  flex-direction: column;
  gap: 6px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-surface);
  flex-shrink: 0;
}
.ws-team-search-wrap {
  position: relative;
  display: flex;
  align-items: center;
}
.ws-team-search {
  width: 100%;
  height: 26px;
  padding: 0 24px 0 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11.5px;
  outline: none;
  transition: border-color 0.12s;
}
.ws-team-search::placeholder {
  color: var(--text-muted);
}
.ws-team-search:focus {
  border-color: var(--hover-border);
}
.ws-team-search-clear {
  position: absolute;
  right: 4px;
  width: 18px;
  height: 18px;
  border: none;
  background: transparent;
  color: var(--text-muted);
  font-size: 13px;
  line-height: 1;
  cursor: pointer;
  display: none;
  align-items: center;
  justify-content: center;
  border-radius: 3px;
}
.ws-team-search-clear.visible {
  display: inline-flex;
}
.ws-team-search-clear:hover {
  color: var(--text-primary);
  background: var(--bg-hover);
}
.ws-team-import-row {
  display: flex;
  align-items: center;
  gap: 5px;
}
.ws-team-import-row .ws-mini-btn {
  height: 24px;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 5px;
}

/* Dual Collapsible Sections (My Personal & Shared Team) */
.ws-team-sections {
  display: flex;
  flex-direction: column;
  flex: 1 1 auto;
  min-height: 0;
  overflow: hidden;
}
.ws-team-section {
  position: relative;
  display: flex;
  flex-direction: column;
  flex: 1 1 50%;
  min-height: 0;
  border-bottom: 1px solid var(--border);
  transition: background 0.12s, box-shadow 0.12s;
}
.ws-team-section:last-child {
  border-bottom: none;
}
.ws-team-section.is-collapsed-section {
  flex: 0 0 auto;
}
.ws-team-section.is-collapsed-section .ws-team-list {
  display: none;
}
.ws-team-section.is-drop-target {
  background: color-mix(in srgb, var(--c-mill3) 9%, var(--bg-app));
  box-shadow: inset 0 0 0 1.5px var(--c-mill3);
}
.ws-team-drop-hint {
  display: none;
  padding: 5px 10px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  color: var(--c-mill3);
  background: color-mix(in srgb, var(--c-mill3) 14%, var(--bg-surface));
  border-bottom: 1px dashed color-mix(in srgb, var(--c-mill3) 60%, transparent);
  text-align: center;
  flex-shrink: 0;
}
.ws-team-section.is-drop-target .ws-team-drop-hint,
.ws-team-section.is-drop-folder-active .ws-team-drop-hint {
  display: block;
}
.ws-team-sec-toggle {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  text-transform: uppercase;
  letter-spacing: 0.05em;
  padding: 0;
  cursor: pointer;
  min-width: 0;
}
.ws-team-sec-toggle:hover {
  color: var(--text-primary);
}
.ws-team-sec-icon {
  display: inline-flex;
  align-items: center;
  color: var(--text-secondary);
  flex-shrink: 0;
}
.ws-team-live-badge {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  padding: 1px 5px;
  border-radius: 999px;
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 700;
  letter-spacing: 0.04em;
  background: var(--green-bg);
  color: var(--green);
  border: 1px solid color-mix(in srgb, var(--green) 36%, transparent);
}
.ws-team-live-badge[data-state="reconnecting"],
.ws-team-live-badge[data-state="connecting"] {
  background: var(--amber-bg);
  color: var(--amber);
  border-color: color-mix(in srgb, var(--amber) 40%, transparent);
}
.ws-team-live-badge[data-state="disconnected"] {
  background: var(--bg-elevated);
  color: var(--text-muted);
  border-color: var(--border);
}
.ws-team-live-dot {
  width: 5px;
  height: 5px;
  border-radius: 50%;
  background: currentColor;
}
.ws-team-new-folder-wrap {
  padding: 4px 6px 6px;
  border-bottom: 1px solid var(--border);
  margin-bottom: 3px;
}
.ws-team-new-folder-label {
  display: block;
  font-family: var(--font-mono);
  font-size: 9.5px;
  color: var(--text-muted);
  margin-bottom: 3px;
  text-transform: uppercase;
  letter-spacing: 0.04em;
}
.ws-team-new-folder-input {
  width: 100%;
  height: 24px;
  padding: 0 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 11px;
  outline: none;
}
.ws-team-new-folder-input:focus {
  border-color: var(--hover-border);
}

/* Subfolder Groups & Team File Rows */
.ws-team-list {
  flex: 1 1 auto;
  overflow-y: auto;
  padding: 4px 6px;
  display: flex;
  flex-direction: column;
  gap: 2px;
}
.ws-team-folder-group {
  display: flex;
  flex-direction: column;
  gap: 2px;
  margin-top: 3px;
  border-radius: var(--radius-sm);
  transition: background 0.12s, box-shadow 0.12s;
}
.ws-team-folder-group.is-dragging {
  opacity: 0.45;
}
.ws-team-folder-group.is-drop-target {
  background: color-mix(in srgb, var(--c-mill3) 14%, transparent);
  box-shadow: inset 0 0 0 1.5px var(--c-mill3);
}
.ws-team-folder-group.is-folder-collapsed > .ws-team-folder-items {
  display: none;
}
.ws-team-folder-group.is-folder-collapsed > .ws-team-folder-head .ws-chevron {
  transform: rotate(-90deg);
}
.ws-team-folder-head {
  display: flex;
  align-items: center;
  gap: 3px;
  padding: 2px 5px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  color: var(--text-secondary);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  min-height: 24px;
}
.ws-team-folder-head:hover {
  border-color: var(--border-strong);
  color: var(--text-primary);
}
.ws-team-folder-toggle {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  flex: 1;
  min-width: 0;
  border: none;
  background: transparent;
  color: inherit;
  font: inherit;
  padding: 1px 0;
  cursor: pointer;
  text-align: left;
}
.ws-team-folder-path {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  flex: 1;
}
.ws-team-folder-actions {
  display: none;
  align-items: center;
  gap: 2px;
  flex-shrink: 0;
}
.ws-team-folder-head:hover .ws-team-folder-actions,
.ws-team-folder-head:focus-within .ws-team-folder-actions {
  display: inline-flex;
}
.ws-folder-act-btn {
  height: 17px;
  min-width: 17px;
  padding: 0 3px;
  border-radius: 3px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 10px;
  line-height: 1;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}
.ws-folder-act-btn:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.ws-folder-act-btn.is-danger:hover {
  background: var(--red-bg);
  border-color: color-mix(in srgb, var(--red) 45%, transparent);
  color: var(--red);
}
.ws-team-folder-items {
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding-left: 8px;
  border-left: 1px solid var(--border);
  margin-left: 8px;
}
.ws-team-folder-empty {
  padding: 4px 6px;
  font-size: 10.5px;
  font-style: italic;
  color: var(--text-muted);
}
.ws-drag-grip {
  font-size: 9px;
  line-height: 1;
  letter-spacing: -2px;
  color: var(--text-muted);
  opacity: 0.42;
  cursor: grab;
  user-select: none;
  flex-shrink: 0;
  padding: 2px 2px 2px 0;
}
.ws-team-folder-head:hover .ws-drag-grip,
.ws-team-file-item:hover .ws-drag-grip {
  opacity: 0.9;
}
.ws-file-drag-grip {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 10px;
  height: 20px;
  padding: 0;
  font-size: 12px;
  letter-spacing: 0;
  opacity: 0.35;
  transition: opacity 0.1s ease, color 0.1s ease;
}
.ws-team-file-item:hover .ws-file-drag-grip {
  opacity: 0.85;
  color: var(--text-secondary);
}
.ws-team-file-item {
  align-items: center;
  padding: 6px 6px 6px 7px;
}
.ws-team-file-item.is-dragging {
  opacity: 0.45;
}
.ws-team-file-item.is-just-moved {
  animation: teamJustMovedFlash 1.7s ease-out;
}
@keyframes teamJustMovedFlash {
  0% {
    background: color-mix(in srgb, var(--green) 28%, var(--bg-elevated));
    box-shadow: inset 0 0 0 1.5px var(--green);
  }
  100% {
    background: transparent;
    box-shadow: none;
  }
}
.ws-team-flavor-pill {
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 700;
  letter-spacing: 0.02em;
  padding: 1px 5px;
  border-radius: 3px;
  flex-shrink: 0;
  background: color-mix(in srgb, var(--c-mill3) 14%, transparent);
  color: var(--c-mill3);
}
.ws-team-flavor-pill[data-flavor="mill_5axis"] {
  background: color-mix(in srgb, var(--c-mill5) 14%, transparent);
  color: var(--c-mill5);
}
.ws-team-flavor-pill[data-flavor="lathe"] {
  background: color-mix(in srgb, var(--c-lathe) 15%, transparent);
  color: var(--c-lathe);
}
.ws-team-flavor-pill[data-flavor="mill_turn"] {
  background: color-mix(in srgb, var(--c-millturn) 14%, transparent);
  color: var(--c-millturn);
}
.ws-team-viewer-pill {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  padding: 0 5px;
  height: 15px;
  border-radius: 999px;
  background: var(--indigo-bg);
  border: 1px solid var(--indigo-border);
  color: var(--indigo);
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 600;
  flex-shrink: 0;
  max-width: 110px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.ws-team-viewer-dot {
  width: 5px;
  height: 5px;
  border-radius: 50%;
  background: var(--indigo);
  flex-shrink: 0;
}
.ws-team-viewer-pill.is-editing,
.editor-presence-chip.is-editing {
  background: var(--amber-bg);
  border-color: color-mix(in srgb, var(--amber) 48%, transparent);
  color: var(--amber);
}
.ws-team-viewer-pill.is-editing .ws-team-viewer-dot,
.editor-presence-chip.is-editing .ws-team-viewer-dot {
  background: var(--amber);
  animation: teamPulse 1.1s ease-in-out infinite;
}
.ws-team-lock-pill {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  padding: 0 5px;
  height: 15px;
  border-radius: 999px;
  background: var(--amber-bg);
  border: 1px solid color-mix(in srgb, var(--amber) 45%, transparent);
  color: var(--amber);
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 600;
  flex-shrink: 0;
  max-width: 86px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.ws-team-lock-pill.is-mine {
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 40%, transparent);
  color: var(--green);
}
.ws-team-act-chip.is-busy,
.ws-team-act-chip:disabled {
  opacity: 0.58;
  cursor: wait;
}
.ws-team-act-chip {
  height: 19px;
  padding: 0 5px;
  border-radius: 3px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 10px;
  font-weight: 500;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  gap: 3px;
  transition: background 0.1s, border-color 0.1s, color 0.1s;
}
.ws-team-act-chip:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.ws-team-act-chip.is-danger:hover {
  background: var(--red-bg);
  border-color: color-mix(in srgb, var(--red) 45%, transparent);
  color: var(--red);
}

/* Editor Tab Team Scope Icon, Save Button & Presence Pill */
.editor-tab-scope {
  font-size: 10px;
  opacity: 0.72;
  flex-shrink: 0;
}
.editor-save-btn {
  height: 22px;
  padding: 0 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 500;
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s;
}
.editor-save-btn:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
}
.editor-save-btn.is-dirty {
  background: var(--accent-strong);
  border-color: var(--accent-strong);
  color: var(--on-accent);
  font-weight: 600;
}
.editor-save-btn.is-dirty:hover {
  background: var(--accent-hover);
  border-color: var(--accent-hover);
}
.editor-save-pill.is-conflict {
  color: var(--amber);
}
.editor-save-pill.is-conflict .editor-save-dot {
  background: var(--amber);
}
.editor-presence-chip {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  height: 20px;
  padding: 0 7px;
  border-radius: 999px;
  background: var(--indigo-bg);
  border: 1px solid var(--indigo-border);
  color: var(--indigo);
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  white-space: nowrap;
}

/* Non-Destructive Conflict & Deleted File Banner */
.team-conflict-banner {
  display: none;
  flex-direction: column;
  gap: 8px;
  padding: 9px 12px;
  background: color-mix(in srgb, var(--amber-bg) 75%, var(--bg-surface));
  border-bottom: 1px solid color-mix(in srgb, var(--amber) 50%, var(--border));
  color: var(--text-primary);
  font-size: 12px;
  flex-shrink: 0;
}
.team-conflict-banner.visible {
  display: flex;
}
.team-conflict-banner.is-deleted {
  background: color-mix(in srgb, var(--red-bg) 72%, var(--bg-surface));
  border-bottom-color: color-mix(in srgb, var(--red) 48%, var(--border));
}
.team-conflict-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-weight: 600;
  color: var(--text-primary);
}
.team-conflict-desc {
  font-size: 11.5px;
  color: var(--text-secondary);
  line-height: 1.4;
}
.team-conflict-actions {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-wrap: wrap;
}
.team-conflict-actions .btn {
  height: 25px;
  font-size: 11.5px;
  padding: 0 9px;
}

/* Example Fork Buttons in Team Mode */
.ws-ex-team-btns {
  display: inline-flex;
  align-items: center;
  gap: 3px;
}

/* Team Footer Sync Pill */
.ws-privacy-pill.is-team-sync {
  background: var(--green-bg);
  color: var(--green);
  border-color: color-mix(in srgb, var(--green) 36%, transparent);
}
.ws-privacy-pill.is-team-reconnecting {
  background: var(--amber-bg);
  color: var(--amber);
  border-color: color-mix(in srgb, var(--amber) 40%, transparent);
}

/* Microsoft Entra ID Sign-In Gate Overlay */
.team-auth-gate {
  position: absolute;
  inset: 0;
  z-index: 240;
  display: none;
  align-items: center;
  justify-content: center;
  padding: 20px;
  background: color-mix(in srgb, var(--bg-app) 92%, transparent);
  backdrop-filter: blur(6px);
}
.team-auth-gate.visible {
  display: flex;
}
.team-auth-card {
  width: min(440px, 100%);
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  border-radius: 10px;
  box-shadow: var(--shadow);
  padding: 28px 26px 24px;
  display: flex;
  flex-direction: column;
  gap: 16px;
}
.team-auth-brand {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
}
.team-auth-logo {
  display: flex;
  align-items: baseline;
  gap: 6px;
  font-size: 18px;
  font-weight: 700;
  letter-spacing: -0.03em;
  color: var(--text-primary);
}
.team-auth-org-pill {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  padding: 3px 8px;
  border-radius: 999px;
  background: var(--bg-elevated);
  border: 1px solid var(--border-strong);
  color: var(--text-secondary);
}
.team-auth-title {
  margin: 0;
  font-size: 16px;
  font-weight: 600;
  color: var(--text-primary);
  letter-spacing: -0.015em;
}
.team-auth-desc {
  margin: 0;
  font-size: 12.5px;
  line-height: 1.55;
  color: var(--text-secondary);
}
.team-auth-features {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}
.team-auth-feature {
  padding: 9px 10px;
  border-radius: var(--radius);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  font-size: 11.5px;
  line-height: 1.4;
  color: var(--text-secondary);
}
.team-auth-feature strong {
  display: block;
  color: var(--text-primary);
  font-size: 12px;
  margin-bottom: 2px;
}
.team-ms-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 10px;
  width: 100%;
  height: 40px;
  padding: 0 16px;
  border-radius: var(--radius);
  border: 1px solid var(--accent-strong);
  background: var(--accent-strong);
  color: var(--on-accent);
  font-family: inherit;
  font-size: 13.5px;
  font-weight: 600;
  text-decoration: none;
  cursor: pointer;
  transition: background 0.14s, border-color 0.14s, transform 0.08s;
}
.team-ms-btn:hover {
  background: var(--accent-hover);
  border-color: var(--accent-hover);
}
.team-auth-note {
  font-size: 11px;
  color: var(--text-muted);
  text-align: center;
  line-height: 1.45;
}
.team-dev-auth {
  margin-top: 2px;
  padding-top: 14px;
  border-top: 1px dashed var(--border-strong);
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.team-dev-auth-title {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  text-transform: uppercase;
  letter-spacing: 0.06em;
  color: var(--amber);
}
.team-dev-auth-form {
  display: flex;
  flex-direction: column;
  gap: 7px;
}
.team-dev-auth-row {
  display: flex;
  gap: 6px;
}
.team-dev-input {
  flex: 1;
  height: 30px;
  padding: 0 9px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  outline: none;
}
.team-dev-input:focus {
  border-color: var(--hover-border);
}

/* ===== MULTI-TENANT CLEARNC CLOUD UI (v2) ===== */

/* Subtle Brand Credit Pill ("by Design2Order") */
.cloud-brand-credit {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  height: 20px;
  padding: 0 7px;
  border-radius: 999px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-muted);
  font-size: 10.5px;
  font-weight: 500;
  letter-spacing: 0.01em;
  text-decoration: none;
  white-space: nowrap;
  transition: color 0.14s, border-color 0.14s, background 0.14s;
}
.cloud-brand-credit:hover {
  color: var(--text-primary);
  border-color: var(--hover-border);
  background: var(--bg-hover);
}

/* Top-bar Sign In / Cloud Sync Button (Guest Mode) */
.btn-cloud-signin {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 28px;
  padding: 0 10px;
  border-radius: 999px;
  border: 1px solid color-mix(in srgb, var(--accent-strong) 58%, var(--border-strong));
  background: color-mix(in srgb, var(--accent-strong) 13%, var(--bg-elevated));
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.14s, border-color 0.14s, color 0.14s;
}
.btn-cloud-signin:hover {
  background: var(--accent-strong);
  border-color: var(--accent-strong);
  color: var(--on-accent);
}

/* Sidebar Guest Banner (only visible in multi-tenant Guest Mode) */
.ws-cloud-guest-banner {
  display: none;
  flex-direction: column;
  gap: 7px;
  margin: 8px 8px 2px;
  padding: 10px 10px 9px;
  border-radius: var(--radius);
  border: 1px solid color-mix(in srgb, var(--accent-strong) 34%, var(--border-strong));
  background: color-mix(in srgb, var(--accent-strong) 7%, var(--bg-elevated));
  flex-shrink: 0;
}
.studio-root[data-cloud-guest="true"] .ws-cloud-guest-banner {
  display: flex;
}
.ws-cloud-guest-head {
  display: flex;
  align-items: center;
  gap: 6px;
  font-size: 11.5px;
  font-weight: 600;
  color: var(--text-primary);
}
.ws-cloud-guest-icon {
  color: var(--accent-strong);
  font-size: 13px;
  line-height: 1;
}
.ws-cloud-guest-desc {
  font-size: 11px;
  line-height: 1.4;
  color: var(--text-secondary);
}
.ws-cloud-guest-invite-note {
  margin-top: 2px;
  padding: 4px 6px;
  border-radius: var(--radius-sm);
  background: var(--green-bg);
  border: 1px solid color-mix(in srgb, var(--green) 36%, transparent);
  color: var(--green);
  font-size: 10.5px;
  font-weight: 600;
}
.ws-cloud-guest-btn {
  width: 100%;
  height: 27px;
  font-size: 11.5px;
  justify-content: center;
}

/* Multi-Tenant Zero-Team Compact Link (company switcher lives in top-right Account menu) */
.ws-team-switcher-wrap {
  display: none;
  flex-direction: column;
  padding: 6px 8px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-surface);
  flex-shrink: 0;
}
.studio-root[data-multi-tenant="true"] .ws-team-switcher-wrap:not(:empty) {
  display: flex;
}
.ws-team-zero-link {
  width: 100%;
  height: 26px;
  padding: 0 8px;
  border-radius: var(--radius-sm);
  border: 1px dashed var(--border-strong);
  background: transparent;
  color: var(--accent-strong);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 500;
  cursor: pointer;
  text-align: center;
  transition: background 0.12s ease, border-color 0.12s ease;
}
.ws-team-zero-link:hover {
  background: var(--bg-hover);
  border-color: var(--accent-strong);
}

/* Editor Header History Button */
.editor-history-btn {
  height: 22px;
  padding: 0 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  gap: 4px;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s, color 0.12s;
}
.editor-history-btn:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.editor-note-btn,
.editor-lock-btn {
  height: 22px;
  padding: 0 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 10.5px;
  font-weight: 500;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  gap: 4px;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s, color 0.12s;
}
.editor-note-btn:hover,
.editor-lock-btn:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.editor-lock-btn.is-locked-mine {
  background: var(--green-bg);
  border-color: color-mix(in srgb, var(--green) 42%, transparent);
  color: var(--green);
  font-weight: 600;
}
.editor-lock-btn.is-locked-other {
  background: var(--amber-bg);
  border-color: color-mix(in srgb, var(--amber) 45%, transparent);
  color: var(--amber);
  font-weight: 600;
}
.team-folder-flavor-grid {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}
.team-folder-flavor-grid .btn {
  justify-content: flex-start;
  height: 34px;
  font-size: 12px;
}

/* Multi-Tenant Auth Modal Enhancements */
.team-auth-card {
  position: relative;
}
.team-auth-close {
  position: absolute;
  top: 12px;
  right: 12px;
  width: 26px;
  height: 26px;
  border-radius: var(--radius-sm);
  border: 1px solid transparent;
  background: transparent;
  color: var(--text-muted);
  font-size: 17px;
  line-height: 1;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
}
.team-auth-close:hover {
  background: var(--bg-hover);
  border-color: var(--border-strong);
  color: var(--text-primary);
}
.team-auth-invite-banner {
  padding: 10px 12px;
  border-radius: var(--radius);
  border: 1px solid color-mix(in srgb, var(--green) 42%, var(--border-strong));
  background: color-mix(in srgb, var(--green-bg) 82%, var(--bg-elevated));
  color: var(--text-primary);
  font-size: 12px;
  line-height: 1.45;
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.team-auth-invite-kicker {
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  text-transform: uppercase;
  letter-spacing: 0.06em;
  color: var(--green);
}
.team-auth-tabs {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 4px;
  padding: 3px;
  border-radius: var(--radius);
  background: var(--bg-app);
  border: 1px solid var(--border);
}
.team-auth-tab {
  height: 30px;
  border: none;
  border-radius: var(--radius-sm);
  background: transparent;
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 12.5px;
  font-weight: 600;
  cursor: pointer;
  transition: background 0.12s, color 0.12s;
}
.team-auth-tab:hover {
  color: var(--text-primary);
}
.team-auth-tab.active {
  background: var(--bg-elevated);
  color: var(--text-primary);
  box-shadow: 0 1px 2px rgba(0, 0, 0, 0.25);
}
.team-auth-form {
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.team-auth-field {
  display: flex;
  flex-direction: column;
  gap: 4px;
}
.team-auth-field label {
  font-size: 11px;
  font-weight: 600;
  color: var(--text-secondary);
}
.team-auth-input {
  width: 100%;
  height: 34px;
  padding: 0 10px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12.5px;
  outline: none;
  box-sizing: border-box;
  transition: border-color 0.12s;
}
.team-auth-input:focus {
  border-color: var(--accent-strong);
}
.team-auth-error {
  display: none;
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid color-mix(in srgb, var(--red) 45%, transparent);
  background: var(--red-bg);
  color: var(--red);
  font-size: 11.5px;
  line-height: 1.4;
}
.team-auth-error.visible {
  display: block;
}
.team-auth-submit {
  width: 100%;
  height: 38px;
  justify-content: center;
  font-size: 13px;
  font-weight: 600;
}
.team-auth-divider {
  display: flex;
  align-items: center;
  gap: 10px;
  font-size: 11px;
  color: var(--text-muted);
}
.team-auth-divider::before,
.team-auth-divider::after {
  content: '';
  flex: 1;
  height: 1px;
  background: var(--border);
}
.team-auth-guest-row {
  display: flex;
  align-items: center;
  justify-content: center;
  padding-top: 2px;
}
.team-auth-guest-link {
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 12px;
  cursor: pointer;
  padding: 4px 8px;
  border-radius: var(--radius-sm);
  text-decoration: underline;
  text-underline-offset: 2px;
}
.team-auth-guest-link:hover {
  color: var(--text-primary);
  background: var(--bg-hover);
}

/* Shared Cloud Modals (Create Team, Members & Invites, Version History) */
.cloud-modal-backdrop {
  position: absolute;
  inset: 0;
  z-index: 260;
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 18px;
  background: rgba(6, 7, 10, 0.68);
  backdrop-filter: blur(4px);
}
.cloud-modal {
  width: min(520px, 100%);
  max-height: min(84vh, 680px);
  display: flex;
  flex-direction: column;
  background: var(--bg-surface);
  border: 1px solid var(--border-strong);
  border-radius: 10px;
  box-shadow: var(--shadow);
  overflow: hidden;
}
.cloud-modal.cloud-modal-sm {
  width: min(410px, 100%);
}
.cloud-modal.cloud-modal-wide {
  width: min(880px, 100%);
  height: min(78vh, 640px);
}
.cloud-modal-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 13px 16px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-elevated);
  flex-shrink: 0;
}
.cloud-modal-title-wrap {
  display: flex;
  align-items: center;
  gap: 8px;
  min-width: 0;
}
.cloud-modal-title {
  margin: 0;
  font-size: 14px;
  font-weight: 600;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.cloud-modal-close {
  width: 26px;
  height: 26px;
  border-radius: var(--radius-sm);
  border: 1px solid transparent;
  background: transparent;
  color: var(--text-muted);
  font-size: 17px;
  line-height: 1;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
}
.cloud-modal-close:hover {
  background: var(--bg-hover);
  border-color: var(--border-strong);
  color: var(--text-primary);
}
.cloud-modal-body {
  padding: 14px 16px;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 14px;
  flex: 1 1 auto;
  min-height: 0;
}
.cloud-modal-foot {
  display: flex;
  align-items: center;
  justify-content: flex-end;
  gap: 8px;
  padding: 11px 16px;
  border-top: 1px solid var(--border);
  background: var(--bg-elevated);
  flex-shrink: 0;
}

/* Team Members & Invites Modal */
.tm-section-title {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 700;
  text-transform: uppercase;
  letter-spacing: 0.06em;
  color: var(--text-muted);
  margin-bottom: 6px;
}
.tm-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.tm-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-app);
}
.tm-row-left {
  display: flex;
  align-items: center;
  gap: 9px;
  min-width: 0;
}
.tm-row-info {
  display: flex;
  flex-direction: column;
  min-width: 0;
}
.tm-row-name {
  font-size: 12.5px;
  font-weight: 600;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.tm-row-sub {
  font-size: 11px;
  color: var(--text-muted);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.tm-row-right {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
}
.tm-role-badge {
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 700;
  text-transform: uppercase;
  letter-spacing: 0.04em;
  padding: 2px 6px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-secondary);
}
.tm-role-badge[data-role="owner"] {
  background: color-mix(in srgb, var(--accent-strong) 14%, var(--bg-elevated));
  border-color: color-mix(in srgb, var(--accent-strong) 42%, transparent);
  color: var(--accent-strong);
}
.tm-role-badge[data-role="admin"] {
  background: var(--indigo-bg);
  border-color: var(--indigo-border);
  color: var(--indigo);
}
.tm-role-badge[data-role="viewer"] {
  background: var(--amber-bg);
  border-color: color-mix(in srgb, var(--amber) 42%, transparent);
  color: var(--amber);
}
.tm-role-select {
  height: 24px;
  padding: 0 6px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11px;
  cursor: pointer;
}
.tm-invite-card {
  padding: 11px 12px;
  border-radius: var(--radius);
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.tm-invite-form {
  display: flex;
  gap: 6px;
  flex-wrap: wrap;
}
.tm-invite-form .team-auth-input {
  flex: 1 1 180px;
  height: 30px;
  font-size: 12px;
}
.tm-invite-form select {
  height: 30px;
  padding: 0 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11.5px;
}
.tm-invite-result {
  display: flex;
  align-items: center;
  gap: 6px;
  padding: 6px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid color-mix(in srgb, var(--green) 42%, transparent);
  background: color-mix(in srgb, var(--green-bg) 70%, var(--bg-app));
}
.tm-invite-url-input {
  flex: 1;
  min-width: 0;
  border: none;
  background: transparent;
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 11px;
  outline: none;
}

/* Version History Split Modal */
.vh-body {
  padding: 0;
  gap: 0;
  overflow: hidden;
  flex-direction: row;
}
.vh-list-pane {
  width: 265px;
  flex-shrink: 0;
  border-right: 1px solid var(--border);
  background: var(--bg-app);
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  padding: 8px;
  gap: 5px;
}
.vh-item {
  width: 100%;
  text-align: left;
  padding: 8px 9px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-surface);
  color: var(--text-primary);
  font-family: inherit;
  cursor: pointer;
  display: flex;
  flex-direction: column;
  gap: 3px;
  transition: background 0.12s, border-color 0.12s;
}
.vh-item:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
}
.vh-item.active {
  background: color-mix(in srgb, var(--accent-strong) 12%, var(--bg-elevated));
  border-color: var(--accent-strong);
}
.vh-item-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}
.vh-ver-tag {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 700;
  color: var(--text-primary);
}
.vh-current-pill {
  font-family: var(--font-mono);
  font-size: 9px;
  font-weight: 700;
  text-transform: uppercase;
  padding: 1px 5px;
  border-radius: 999px;
  background: var(--green-bg);
  color: var(--green);
  border: 1px solid color-mix(in srgb, var(--green) 36%, transparent);
}
.vh-item-meta {
  font-size: 11px;
  color: var(--text-secondary);
}
.vh-item-note {
  font-size: 10.5px;
  color: var(--text-muted);
  font-style: italic;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.vh-preview-pane {
  flex: 1 1 auto;
  min-width: 0;
  display: flex;
  flex-direction: column;
  background: var(--bg-surface);
}
.vh-preview-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 9px 14px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-elevated);
  font-size: 11.5px;
  color: var(--text-secondary);
  flex-shrink: 0;
}
.vh-preview-head strong {
  color: var(--text-primary);
}
.vh-preview-stats {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-family: var(--font-mono);
  font-size: 10.5px;
}
.vh-diff-plus {
  color: var(--green);
}
.vh-diff-minus {
  color: var(--red);
}
.vh-code-wrap {
  flex: 1 1 auto;
  overflow: auto;
  background: var(--bg-app);
  padding: 10px 14px;
}
.vh-code-pre {
  margin: 0;
  font-family: var(--font-mono);
  font-size: 11.5px;
  line-height: 1.5;
  color: var(--text-primary);
  white-space: pre;
  tab-size: 2;
}
.vh-empty {
  padding: 24px 14px;
  text-align: center;
  font-size: 12px;
  color: var(--text-muted);
  line-height: 1.5;
}
.vh-mode-tabs {
  display: inline-flex;
  align-items: center;
  gap: 2px;
  padding: 2px;
  border-radius: var(--radius-sm);
  background: var(--bg-app);
  border: 1px solid var(--border);
}
.vh-mode-tab {
  height: 20px;
  padding: 0 7px;
  border: none;
  border-radius: 3px;
  background: transparent;
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 10.5px;
  font-weight: 500;
  cursor: pointer;
}
.vh-mode-tab:hover {
  color: var(--text-primary);
}
.vh-mode-tab.active {
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-weight: 600;
}
.vh-diff-wrap {
  flex: 1 1 auto;
  min-height: 0;
  display: flex;
  flex-direction: column;
  overflow: hidden;
  background: var(--bg-app);
}
.team-conflict-diff-wrap {
  max-height: 220px;
  display: flex;
  flex-direction: column;
  border-radius: var(--radius-sm);
  overflow: hidden;
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
}
.diff-box {
  display: flex;
  flex-direction: column;
  flex: 1 1 auto;
  min-height: 0;
  overflow: hidden;
}
.diff-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 5px 10px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  background: var(--bg-elevated);
  border-bottom: 1px solid var(--border);
  flex-shrink: 0;
}
.diff-bar-labels {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.diff-legend-old {
  color: var(--red);
  font-weight: 600;
}
.diff-legend-arrow {
  color: var(--text-muted);
}
.diff-legend-new {
  color: var(--green);
  font-weight: 600;
}
.diff-bar-stats {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  font-weight: 700;
  flex-shrink: 0;
}
.diff-scroll {
  flex: 1 1 auto;
  overflow: auto;
  min-height: 0;
}
.diff-table {
  width: 100%;
  border-collapse: collapse;
  font-family: var(--font-mono);
  font-size: 11px;
  line-height: 1.48;
  tab-size: 2;
}
.diff-table td {
  padding: 0 6px;
  vertical-align: top;
}
.diff-ln {
  width: 34px;
  min-width: 34px;
  text-align: right;
  color: var(--text-muted);
  user-select: none;
  border-right: 1px solid var(--border);
  opacity: 0.72;
}
.diff-sign {
  width: 16px;
  min-width: 16px;
  text-align: center;
  user-select: none;
  font-weight: 700;
}
.diff-code {
  white-space: pre;
  color: var(--text-primary);
  width: 100%;
}
.diff-add {
  background: color-mix(in srgb, var(--green) 14%, transparent);
}
.diff-add .diff-sign,
.diff-add .diff-ln {
  color: var(--green);
}
.diff-del {
  background: color-mix(in srgb, var(--red) 15%, transparent);
}
.diff-del .diff-sign,
.diff-del .diff-ln {
  color: var(--red);
}
.diff-hunk td {
  padding: 3px 10px;
  text-align: center;
  font-size: 10px;
  color: var(--text-muted);
  background: var(--bg-elevated);
  border-top: 1px solid var(--border);
  border-bottom: 1px solid var(--border);
}
.diff-empty {
  padding: 18px 14px;
  text-align: center;
  font-size: 12px;
  color: var(--text-secondary);
}
@media (max-width: 720px) {
  .vh-body {
    flex-direction: column;
  }
  .vh-list-pane {
    width: 100%;
    max-height: 180px;
    border-right: none;
    border-bottom: 1px solid var(--border);
  }
}

/* ===== Interactive 3D & 2D Measure Tool ===== */
.viz-measure-btn.active {
  background: rgba(6, 182, 212, 0.22);
  border-color: #22d3ee;
  color: #67e8f9;
}
.studio-root[data-theme="light"] .viz-measure-btn.active {
  background: rgba(8, 145, 178, 0.14);
  border-color: #0891b2;
  color: #0e7490;
}
.viz-measure-card {
  position: absolute;
  bottom: 40px;
  right: 10px;
  z-index: 10;
  width: 304px;
  max-width: calc(100% - 20px);
  border-radius: 8px;
  background: rgba(11, 15, 22, 0.94);
  border: 1px solid rgba(34, 211, 238, 0.42);
  box-shadow: 0 10px 28px rgba(0, 0, 0, 0.48);
  backdrop-filter: blur(8px);
  color: #e2e8f0;
  font-family: var(--font-mono);
  font-variant-numeric: tabular-nums;
  overflow: hidden;
}
.studio-root[data-theme="light"] .viz-measure-card {
  background: rgba(255, 255, 255, 0.96);
  border-color: rgba(8, 145, 178, 0.48);
  box-shadow: 0 10px 26px rgba(15, 23, 42, 0.16);
  color: #0f172a;
}
.viz-mc-hdr {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 6px 9px;
  background: rgba(34, 211, 238, 0.11);
  border-bottom: 1px solid rgba(34, 211, 238, 0.22);
}
.studio-root[data-theme="light"] .viz-mc-hdr {
  background: rgba(8, 145, 178, 0.08);
  border-bottom-color: rgba(8, 145, 178, 0.20);
}
.viz-mc-title {
  font-size: 10.5px;
  font-weight: 700;
  letter-spacing: 0.06em;
  color: #67e8f9;
}
.studio-root[data-theme="light"] .viz-mc-title {
  color: #0e7490;
}
.viz-mc-actions {
  display: inline-flex;
  align-items: center;
  gap: 5px;
}
.viz-mc-btn {
  border: 1px solid rgba(34, 211, 238, 0.42);
  background: rgba(34, 211, 238, 0.12);
  color: #a5f3fc;
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  padding: 1px 6px;
  border-radius: 4px;
  cursor: pointer;
}
.viz-mc-btn:hover {
  background: rgba(34, 211, 238, 0.26);
}
.studio-root[data-theme="light"] .viz-mc-btn {
  border-color: rgba(8, 145, 178, 0.45);
  background: rgba(8, 145, 178, 0.10);
  color: #0e7490;
}
.viz-mc-close {
  border: none;
  background: transparent;
  color: #94a3b8;
  font-size: 14px;
  line-height: 1;
  padding: 0 3px;
  cursor: pointer;
}
.viz-mc-close:hover {
  color: #f8fafc;
}
.studio-root[data-theme="light"] .viz-mc-close {
  color: #64748b;
}
.studio-root[data-theme="light"] .viz-mc-close:hover {
  color: #0f172a;
}
.viz-mc-body {
  padding: 8px 9px;
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.viz-mc-pts {
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.viz-mc-pt {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  font-size: 10.5px;
}
.viz-mc-tag {
  display: inline-block;
  font-weight: 700;
  font-size: 9.5px;
  padding: 1px 5px;
  border-radius: 3px;
  background: rgba(34, 211, 238, 0.18);
  color: #67e8f9;
}
.studio-root[data-theme="light"] .viz-mc-tag {
  background: rgba(8, 145, 178, 0.14);
  color: #0e7490;
}
.viz-mc-val {
  color: #cbd5e1;
  font-size: 10.5px;
}
.studio-root[data-theme="light"] .viz-mc-val {
  color: #334155;
}
.viz-mc-primary {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
  padding: 6px 0 4px;
  border-top: 1px solid rgba(148, 163, 184, 0.18);
  border-bottom: 1px solid rgba(148, 163, 184, 0.18);
}
.viz-mc-stat {
  display: flex;
  flex-direction: column;
  gap: 1px;
}
.viz-mc-lbl {
  font-size: 9.5px;
  color: #94a3b8;
  text-transform: uppercase;
  letter-spacing: 0.04em;
}
.studio-root[data-theme="light"] .viz-mc-lbl {
  color: #64748b;
}
.viz-mc-num {
  font-size: 13px;
  font-weight: 700;
  color: #22d3ee;
}
.studio-root[data-theme="light"] .viz-mc-num {
  color: #0891b2;
}
.viz-mc-deltas {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  font-size: 10.5px;
  color: #cbd5e1;
}
.viz-mc-deltas b {
  color: #94a3b8;
  font-weight: 600;
}
.studio-root[data-theme="light"] .viz-mc-deltas {
  color: #1e293b;
}
.studio-root[data-theme="light"] .viz-mc-deltas b {
  color: #64748b;
}
.viz-mc-live {
  font-size: 10.5px;
  font-weight: 600;
  color: #67e8f9;
}
.studio-root[data-theme="light"] .viz-mc-live {
  color: #0e7490;
}
.viz-mc-hint {
  font-family: var(--font-sans, system-ui, -apple-system, sans-serif);
  font-size: 10.5px;
  color: #94a3b8;
  line-height: 1.35;
}
.studio-root[data-theme="light"] .viz-mc-hint {
  color: #64748b;
}
.viz-mc-modes {
  display: inline-flex;
  align-items: center;
  padding: 1px;
  border-radius: 5px;
  background: rgba(15, 23, 42, 0.65);
  border: 1px solid rgba(148, 163, 184, 0.24);
  gap: 2px;
}
.studio-root[data-theme="light"] .viz-mc-modes {
  background: rgba(15, 23, 42, 0.06);
  border-color: rgba(15, 23, 42, 0.14);
}
.viz-mc-mode {
  border: none;
  background: transparent;
  color: #94a3b8;
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 600;
  padding: 2px 6px;
  border-radius: 3.5px;
  cursor: pointer;
  line-height: 1.2;
}
.viz-mc-mode:hover {
  color: #e2e8f0;
}
.viz-mc-mode.active {
  background: rgba(34, 211, 238, 0.24);
  color: #67e8f9;
}
.viz-mc-mode.active[data-measure-mode="angle"] {
  background: rgba(251, 191, 36, 0.22);
  color: #fde68a;
}
.studio-root[data-theme="light"] .viz-mc-mode {
  color: #64748b;
}
.studio-root[data-theme="light"] .viz-mc-mode:hover {
  color: #0f172a;
}
.studio-root[data-theme="light"] .viz-mc-mode.active {
  background: rgba(8, 145, 178, 0.16);
  color: #0e7490;
}
.studio-root[data-theme="light"] .viz-mc-mode.active[data-measure-mode="angle"] {
  background: rgba(217, 119, 6, 0.16);
  color: #b45309;
}
.viz-mc-pt-l {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  min-width: 0;
}
.viz-mc-tag.is-fixture {
  background: rgba(251, 146, 60, 0.22);
  color: #fdba74;
}
.studio-root[data-theme="light"] .viz-mc-tag.is-fixture {
  background: rgba(234, 88, 12, 0.14);
  color: #c2410c;
}
.viz-mc-tag.is-angle {
  background: rgba(251, 191, 36, 0.22);
  color: #fde68a;
}
.studio-root[data-theme="light"] .viz-mc-tag.is-angle {
  background: rgba(217, 119, 6, 0.14);
  color: #b45309;
}
.viz-mc-src {
  font-size: 9px;
  font-weight: 600;
  color: #94a3b8;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  max-width: 112px;
}
.viz-mc-src.is-fixture {
  color: #fb923c;
}
.studio-root[data-theme="light"] .viz-mc-src {
  color: #64748b;
}
.studio-root[data-theme="light"] .viz-mc-src.is-fixture {
  color: #c2410c;
}
.viz-mc-angles {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 6px;
  padding-top: 4px;
  border-top: 1px dashed rgba(148, 163, 184, 0.18);
  font-size: 10.5px;
  color: #fde68a;
}
.viz-mc-angles b {
  color: #fbbf24;
  font-weight: 600;
}
.studio-root[data-theme="light"] .viz-mc-angles {
  color: #92400e;
  border-top-color: rgba(15, 23, 42, 0.12);
}
.studio-root[data-theme="light"] .viz-mc-angles b {
  color: #b45309;
}
.viz-mc-num.is-angle,
.viz-mc-live.is-angle {
  color: #fbbf24;
}
.studio-root[data-theme="light"] .viz-mc-num.is-angle,
.studio-root[data-theme="light"] .viz-mc-live.is-angle {
  color: #b45309;
}

/* ============================================================================
 * MOBILE STUDIO 2.0 SHELL, SLIDE-OUT DRAWER, NESTED TEAM LAYER & SHEETS
 * Strictly dormant in Desktop Mode (data-ui="desktop") to keep Desktop 100%
 * pixel-identical. Every mobile layout rule is scoped under
 * .studio-root[data-ui="mobile"].
 * ============================================================================ */

/* Hidden by default in Desktop Mode */
.m-topbar,
.m-files-controls,
.m-ws-sec-toggle,
.m-example-bar-dismiss,
.m-code-fab-pill,
.m-code-more-menu,
.m-kb-accessory,
.m-subsheet-bar,
.m-gcode-strip,
.m-gcode-cert-fab,
.m-sidebar-backdrop,
.m-sidebar-drawer,
.m-job-backdrop,
.m-job-sheet,
.m-action-sheet-backdrop,
.m-action-sheet,
.m-machine-backdrop,
.m-return-pill {
  display: none;
}

/* Optional 1-tap action button inside toast */
.studio-toast.has-action {
  display: inline-flex;
  align-items: center;
  gap: 10px;
  pointer-events: auto;
  padding: 7px 8px 7px 14px;
}
.studio-toast-msg {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.studio-toast-act {
  flex-shrink: 0;
  height: 26px;
  padding: 0 10px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--accent);
  color: var(--on-accent);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 700;
  cursor: pointer;
}

/* Floating "Mobile View" return pill — shown ONLY when on a narrow/touch viewport
   and the user explicitly switched to Desktop Mode */
.studio-root[data-ui="desktop"] .m-return-pill.visible {
  position: fixed;
  right: max(14px, env(safe-area-inset-right));
  bottom: max(14px, env(safe-area-inset-bottom));
  z-index: 120;
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 38px;
  padding: 0 14px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12.5px;
  font-weight: 600;
  box-shadow: var(--shadow);
  cursor: pointer;
  touch-action: manipulation;
  -webkit-tap-highlight-color: transparent;
}
.studio-root[data-ui="desktop"] .m-return-pill.visible:active {
  transform: scale(0.97);
}

/* ===== MOBILE SHELL ROOT & STAGE ===== */
.studio-root[data-ui="mobile"] {
  display: flex;
  flex-direction: column;
  width: 100%;
  height: 100%;
  height: 100dvh;
  min-height: 0;
  overflow: hidden;
  background: var(--bg-app);
  -webkit-tap-highlight-color: transparent;
}

/* Hide desktop chrome & leaked bars completely on ALL Mobile views */
.studio-root[data-ui="mobile"] > .toolbar,
.studio-root[data-ui="mobile"] .panel-tabs,
.studio-root[data-ui="mobile"] .splitter,
.studio-root[data-ui="mobile"] .editor-tabs-bar,
.studio-root[data-ui="mobile"] .opt-bar,
.studio-root[data-ui="mobile"] .m-tabbar {
  display: none !important;
}

.studio-root[data-ui="mobile"] .workspace {
  flex: 1 1 auto;
  min-height: 0;
  display: flex;
  flex-direction: column;
  position: relative;
  overflow: hidden;
  padding-left: env(safe-area-inset-left);
  padding-right: env(safe-area-inset-right);
}

/* Stage visibility strictly controlled by data-mobile-tab & data-mobile-subsheet */
.studio-root[data-ui="mobile"] .ws-sidebar,
.studio-root[data-ui="mobile"] .workspace-panes,
.studio-root[data-ui="mobile"] .pane-left,
.studio-root[data-ui="mobile"] .pane-right {
  display: none !important;
}

/* View 1: Files & Examples */
.studio-root[data-ui="mobile"][data-mobile-tab="files"]:not([data-mobile-subsheet]) .ws-sidebar {
  display: flex !important;
  flex-direction: column;
  position: static !important;
  inset: auto !important;
  width: 100% !important;
  max-width: none !important;
  min-width: 0 !important;
  flex: 1 1 auto;
  height: 100% !important;
  border-right: none !important;
  box-shadow: none !important;
  z-index: auto !important;
  overflow-y: auto;
  -webkit-overflow-scrolling: touch;
  padding-bottom: max(18px, env(safe-area-inset-bottom));
}

/* View 2: 3D (edge-to-edge full-screen visualizer, 0px bottom nav) */
.studio-root[data-ui="mobile"][data-mobile-tab="3d"]:not([data-mobile-subsheet]) .workspace-panes {
  display: flex !important;
  flex-direction: column;
  flex: 1 1 auto;
  min-height: 0;
  width: 100%;
}
.studio-root[data-ui="mobile"][data-mobile-tab="3d"]:not([data-mobile-subsheet]) .pane-right {
  display: flex !important;
  flex: 1 1 auto !important;
  width: 100% !important;
  min-width: 0 !important;
  min-height: 0 !important;
  border: none !important;
}

/* View 3: Code (true full-screen editor, 0px bottom nav) */
.studio-root[data-ui="mobile"][data-mobile-tab="code"]:not([data-mobile-subsheet]) .workspace-panes {
  display: flex !important;
  flex-direction: column;
  flex: 1 1 auto;
  min-height: 0;
  width: 100%;
}
.studio-root[data-ui="mobile"][data-mobile-tab="code"]:not([data-mobile-subsheet]) .pane-left {
  display: flex !important;
  flex: 1 1 auto !important;
  width: 100% !important;
  min-width: 0 !important;
  min-height: 0 !important;
  border: none !important;
  position: relative;
}

/* View 4: Compiled G-Code (true full-screen viewer + compact 44px utility strip) */
.studio-root[data-ui="mobile"][data-mobile-tab="gcode"]:not([data-mobile-subsheet]) .workspace-panes {
  display: flex !important;
  flex-direction: column;
  flex: 1 1 auto;
  min-height: 0;
  width: 100%;
}
.studio-root[data-ui="mobile"][data-mobile-tab="gcode"]:not([data-mobile-subsheet]) .pane-right {
  display: flex !important;
  flex: 1 1 auto !important;
  width: 100% !important;
  min-width: 0 !important;
  min-height: 0 !important;
}
.studio-root[data-ui="mobile"][data-mobile-tab="gcode"]:not([data-mobile-subsheet]) .m-gcode-strip {
  display: flex;
}
.studio-root[data-ui="mobile"][data-mobile-tab="gcode"]:not([data-mobile-subsheet]) .m-gcode-cert-fab {
  display: inline-flex;
}

/* Mobile Sub-Panel Sheet (Timeline / Health / Diagnostics full-screen with Back bar) */
.studio-root[data-ui="mobile"][data-mobile-subsheet] .workspace-panes {
  display: flex !important;
  flex-direction: column;
  flex: 1 1 auto;
  min-height: 0;
  width: 100%;
}
.studio-root[data-ui="mobile"][data-mobile-subsheet] .pane-right {
  display: flex !important;
  flex: 1 1 auto !important;
  width: 100% !important;
  min-width: 0 !important;
  min-height: 0 !important;
}
.studio-root[data-ui="mobile"][data-mobile-subsheet] .m-subsheet-bar {
  display: flex;
}

/* ===== 1. SLIM 48px MOBILE TOP BAR ===== */
.studio-root[data-ui="mobile"] .m-topbar {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
  height: calc(48px + env(safe-area-inset-top));
  min-height: calc(48px + env(safe-area-inset-top));
  padding: env(safe-area-inset-top) max(8px, env(safe-area-inset-right)) 0 max(4px, env(safe-area-inset-left));
  background: var(--bg-surface);
  border-bottom: 1px solid var(--border);
  z-index: 30;
  box-sizing: border-box;
}
.studio-root[data-ui="mobile"] .m-hamburger-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 44px;
  height: 44px;
  min-width: 44px;
  border-radius: 10px;
  border: 1px solid transparent;
  background: transparent;
  color: var(--text-primary);
  cursor: pointer;
  flex-shrink: 0;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-hamburger-btn:active {
  background: var(--bg-hover);
}
.studio-root[data-ui="mobile"] .m-topbar-center {
  flex: 1 1 auto;
  min-width: 0;
  display: flex;
  flex-direction: column;
  justify-content: center;
  gap: 1px;
  overflow: hidden;
}
.studio-root[data-ui="mobile"] .m-topbar-file {
  display: flex;
  align-items: center;
  gap: 5px;
  width: 100%;
  min-width: 0;
  padding: 1px 0;
  border: none;
  background: transparent;
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12.5px;
  font-weight: 700;
  line-height: 1.25;
  text-align: left;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-flavor-dot {
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-file-name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-dirty-dot {
  display: none;
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: var(--amber);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-dirty-dot.visible {
  display: inline-block;
}
.studio-root[data-ui="mobile"] .m-topbar-status {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  max-width: 100%;
  padding: 1px 2px 1px 0;
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  line-height: 1.2;
  text-align: left;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-safety-text {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-safety-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: var(--text-muted);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-topbar-status.is-ok {
  color: var(--green);
}
.studio-root[data-ui="mobile"] .m-topbar-status.is-ok .m-safety-dot {
  background: var(--green);
}
.studio-root[data-ui="mobile"] .m-topbar-status.is-error {
  color: var(--red);
}
.studio-root[data-ui="mobile"] .m-topbar-status.is-error .m-safety-dot {
  background: var(--red);
}
.studio-root[data-ui="mobile"] .m-topbar-status.is-warn,
.studio-root[data-ui="mobile"] .m-topbar-status.is-certifying,
.studio-root[data-ui="mobile"] .m-topbar-status.is-busy {
  color: var(--amber);
}
.studio-root[data-ui="mobile"] .m-topbar-status.is-warn .m-safety-dot,
.studio-root[data-ui="mobile"] .m-topbar-status.is-certifying .m-safety-dot,
.studio-root[data-ui="mobile"] .m-topbar-status.is-busy .m-safety-dot {
  background: var(--amber);
}

/* Compact [ 3D | Code | NC ] Mode Switcher (fits cleanly down to 375px!) */
.studio-root[data-ui="mobile"] .m-mode-switcher {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  align-items: stretch;
  width: 126px;
  min-width: 126px;
  height: 34px;
  padding: 2px;
  gap: 2px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-mode-btn {
  border: none;
  border-radius: 7px;
  background: transparent;
  color: var(--text-muted);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 700;
  cursor: pointer;
  padding: 0;
  touch-action: manipulation;
  transition: background 0.14s ease, color 0.14s ease;
}
.studio-root[data-ui="mobile"] .m-mode-btn.active {
  background: var(--accent);
  color: var(--on-accent);
}

/* ===== 2. MOBILE FILES & EXAMPLES (CLEAN TOUCH BROWSER, ZERO TEAM CLUTTER) ===== */
.studio-root[data-ui="mobile"] .ws-sidebar .ws-cloud-guest-banner,
.studio-root[data-ui="mobile"] .ws-sidebar .ws-team-switcher-wrap,
.studio-root[data-ui="mobile"] .ws-sidebar .ws-team-top,
.studio-root[data-ui="mobile"] .ws-sidebar .ws-tools-row,
.studio-root[data-ui="mobile"] .ws-sidebar .ws-step-btn,
.studio-root[data-ui="mobile"] .ws-sidebar .ws-my-programs .ws-head-actions,
.studio-root[data-ui="mobile"] .ws-sidebar .ws-my-static-label,
.studio-root[data-ui="mobile"] .ws-sidebar .ws-report-btn,
.studio-root[data-ui="mobile"] .ws-sidebar [data-el="ws-open-folder-btn"] {
  display: none !important;
}
.studio-root[data-ui="mobile"] .m-files-controls {
  display: flex;
  flex-direction: column;
  gap: 8px;
  padding: 10px 12px 8px;
  background: var(--bg-surface);
  border-bottom: 1px solid var(--border);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-files-search-row {
  display: flex;
  align-items: center;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .m-files-search {
  flex: 1 1 auto;
  min-width: 0;
  height: 40px;
  padding: 0 12px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 16px;
  outline: none;
}
.studio-root[data-ui="mobile"] .m-files-search:focus {
  border-color: var(--accent);
}
.studio-root[data-ui="mobile"] .m-files-new-btn {
  height: 40px;
  padding: 0 14px;
  border-radius: 10px;
  border: none;
  background: var(--accent);
  color: var(--on-accent);
  font-family: inherit;
  font-size: 13px;
  font-weight: 700;
  white-space: nowrap;
  cursor: pointer;
  flex-shrink: 0;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-files-chips {
  display: flex;
  align-items: center;
  gap: 6px;
  overflow-x: auto;
  scrollbar-width: none;
  padding-bottom: 2px;
}
.studio-root[data-ui="mobile"] .m-files-chips::-webkit-scrollbar {
  display: none;
}
.studio-root[data-ui="mobile"] .m-filter-chip {
  height: 32px;
  padding: 0 12px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 600;
  white-space: nowrap;
  cursor: pointer;
  flex-shrink: 0;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-filter-chip.active {
  background: var(--accent-bg);
  border-color: var(--accent);
  color: var(--accent);
}
.studio-root[data-ui="mobile"] .m-files-import-row {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .m-files-import-btn {
  height: 38px;
  padding: 0 10px;
  border-radius: 9px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12.5px;
  font-weight: 600;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-ws-sec-toggle {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  border: none;
  background: transparent;
  color: inherit;
  font: inherit;
  padding: 0;
  cursor: pointer;
  min-height: 36px;
}
.studio-root[data-ui="mobile"] .ws-my-programs.is-m-collapsed .ws-file-list,
.studio-root[data-ui="mobile"] .ws-my-programs.is-m-collapsed .ws-folder-bar {
  display: none !important;
}
.studio-root[data-ui="mobile"] .ws-my-programs.is-m-collapsed .m-ws-sec-toggle .ws-chevron {
  transform: rotate(-90deg);
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-section-head {
  min-height: 40px;
  padding: 6px 12px;
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-my-programs {
  flex: 0 0 auto !important;
  max-height: none !important;
  min-height: 0 !important;
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-examples {
  flex: 1 0 auto !important;
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-list,
.studio-root[data-ui="mobile"] .ws-sidebar .ws-team-list {
  padding: 6px 12px 10px;
  gap: 7px;
  overflow: visible !important;
  max-height: none !important;
}
.studio-root[data-ui="mobile"] .ws-sidebar .m-ws-empty-compact {
  padding: 10px 12px;
  margin: 0;
  font-size: 12px;
  line-height: 1.35;
  text-align: left;
  border-radius: 9px;
  border: 1px dashed var(--border);
  background: var(--bg-surface);
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-item {
  min-height: 52px;
  padding: 8px 6px 8px 11px;
  border-radius: 11px;
  border: 1px solid var(--border);
  background: var(--bg-surface);
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-item.active {
  border-color: var(--accent);
  background: var(--accent-bg);
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-row-top {
  height: auto;
  min-height: 36px;
  gap: 7px;
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-name {
  font-size: 13.5px;
  font-weight: 600;
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-meta {
  font-size: 11px;
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-drag-grip {
  display: none;
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-menu-trigger {
  width: 36px;
  height: 36px;
  min-width: 36px;
  border-radius: 9px;
  color: var(--text-secondary);
  font-size: 19px;
  opacity: 1;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-file-menu-trigger:active {
  background: var(--bg-hover);
  color: var(--text-primary);
}
.studio-root[data-ui="mobile"] .ws-sidebar .ws-footer {
  padding: 10px 12px 18px;
  border-top: none;
}

/* ===== 3. TRUE FULL-SCREEN MOBILE PART CODE (READ-SAFE DEFAULT + FLOATING PILL) ===== */
.studio-root[data-ui="mobile"] {
  --editor-font-size: 12.5px;
  --editor-line-height: 19px;
}

/* Scroll-Lock Read Mode (default on mobile load: zero accidental keyboard popup!) */
.studio-root[data-ui="mobile"][data-mobile-code-mode="locked"] .editor-textarea {
  display: none !important;
}
.studio-root[data-ui="mobile"][data-mobile-code-mode="locked"] .editor-highlight {
  pointer-events: auto !important;
  overflow: auto !important;
  -webkit-overflow-scrolling: touch;
  user-select: text;
}

/* Slimmer gutter (52px -> 34px) for +30% more visible code per line */
.studio-root[data-ui="mobile"] .editor-gutter {
  width: 34px;
  padding: 8px 0 72px 0;
  font-size: 11px;
}
.studio-root[data-ui="mobile"] .gutter-line {
  padding: 0 5px 0 2px;
  gap: 2px;
}
.studio-root[data-ui="mobile"] .editor-highlight,
.studio-root[data-ui="mobile"] .editor-textarea {
  padding: 8px 12px 72px 8px;
}

/* Optional Wrap Lines toggle on mobile */
.studio-root[data-ui="mobile"][data-mobile-code-wrap="on"] .editor-gutter {
  display: none;
}
.studio-root[data-ui="mobile"][data-mobile-code-wrap="on"] .editor-highlight,
.studio-root[data-ui="mobile"][data-mobile-code-wrap="on"] .editor-textarea {
  white-space: pre-wrap;
  overflow-wrap: break-word;
  word-break: break-word;
  padding-left: 10px;
}
.studio-root[data-ui="mobile"][data-mobile-code-wrap="on"] .cnc-line {
  width: auto;
  min-width: 0;
  height: auto;
  min-height: var(--editor-line-height);
}

/* Ultra-slim single-line 24px editor status footer (never wraps into 55px!) */
.studio-root[data-ui="mobile"] .editor-statusbar {
  height: 24px;
  min-height: 24px;
  padding: 0 10px;
  font-size: 10.5px;
  gap: 6px;
}
.studio-root[data-ui="mobile"] .editor-statusbar-right,
.studio-root[data-ui="mobile"] .sb-scope,
.studio-root[data-ui="mobile"] .sb-tabmode {
  display: none !important;
}
.studio-root[data-ui="mobile"] .editor-statusbar-left {
  width: 100%;
  justify-content: space-between;
  gap: 8px;
}
.studio-root[data-ui="mobile"][data-mobile-code-mode="locked"] .editor-statusbar-left::after {
  content: "🔒 Scroll Lock";
  color: var(--green);
  font-weight: 700;
  margin-left: auto;
}
.studio-root[data-ui="mobile"][data-mobile-code-mode="edit"] .editor-statusbar-left::after {
  content: "✎ Edit Mode";
  color: var(--accent);
  font-weight: 700;
  margin-left: auto;
}

/* Compact 36px single-row dismissible example-edit-bar (NOT 91px!) */
.studio-root[data-ui="mobile"] .example-edit-bar {
  flex-direction: row !important;
  align-items: center !important;
  justify-content: space-between;
  flex-wrap: nowrap;
  gap: 6px;
  height: 36px;
  min-height: 36px;
  max-height: 36px;
  padding: 0 8px 0 10px;
  font-size: 11.5px;
  overflow: hidden;
}
.studio-root[data-ui="mobile"] .example-edit-bar > span {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  min-width: 0;
  flex: 1 1 auto;
}
.studio-root[data-ui="mobile"] .example-edit-actions {
  display: inline-flex !important;
  flex-wrap: nowrap !important;
  gap: 4px;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .example-edit-actions .btn {
  height: 26px !important;
  font-size: 11px !important;
  padding: 0 8px !important;
  white-space: nowrap;
}
.studio-root[data-ui="mobile"] .m-example-bar-dismiss {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 28px;
  height: 28px;
  border-radius: 6px;
  border: none;
  background: transparent;
  color: inherit;
  font-size: 17px;
  line-height: 1;
  cursor: pointer;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .team-conflict-banner,
.studio-root[data-ui="mobile"] .step-summary-banner {
  padding: 6px 10px;
  font-size: 11.5px;
}

/* Bottom-Right Floating Action Pill [ ✎ Edit | 🔍 | ⋯ ] (visible in Read/Scroll Lock mode) */
.studio-root[data-ui="mobile"][data-mobile-tab="code"][data-mobile-code-mode="locked"] .m-code-fab-pill {
  position: absolute;
  right: max(12px, env(safe-area-inset-right));
  bottom: calc(34px + env(safe-area-inset-bottom));
  display: inline-flex;
  align-items: center;
  gap: 2px;
  padding: 3px;
  border-radius: 14px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  box-shadow: 0 10px 28px rgba(0, 0, 0, 0.42);
  z-index: 20;
}
.studio-root[data-ui="mobile"] .m-cfp-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 4px;
  height: 40px;
  min-width: 40px;
  padding: 0 11px;
  border: none;
  border-radius: 10px;
  background: transparent;
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12.5px;
  font-weight: 700;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-cfp-btn.is-primary {
  background: var(--accent);
  color: var(--on-accent);
  padding: 0 13px;
}
.studio-root[data-ui="mobile"] .m-cfp-btn:active {
  opacity: 0.86;
}

/* Crisp Compact [ ⋯ ] Code Actions Popover */
.studio-root[data-ui="mobile"] .m-code-more-menu.is-open {
  position: absolute;
  right: max(12px, env(safe-area-inset-right));
  bottom: calc(86px + env(safe-area-inset-bottom));
  width: 196px;
  display: flex;
  flex-direction: column;
  gap: 2px;
  padding: 5px;
  border-radius: 13px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  box-shadow: 0 14px 36px rgba(0, 0, 0, 0.5);
  z-index: 25;
}
.studio-root[data-ui="mobile"] .m-code-more-item {
  display: flex;
  align-items: center;
  justify-content: space-between;
  width: 100%;
  min-height: 40px;
  padding: 0 11px;
  border: none;
  border-radius: 9px;
  background: transparent;
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12.5px;
  font-weight: 600;
  text-align: left;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-code-more-item:active {
  background: var(--bg-hover);
}
.studio-root[data-ui="mobile"] .m-code-more-hint {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
}

/* Single 42px Docked Keyboard Accessory Bar (visible ONLY in Edit Mode!) */
.studio-root[data-ui="mobile"][data-mobile-tab="code"][data-mobile-code-mode="edit"] .m-kb-accessory {
  display: flex;
  align-items: center;
  gap: 5px;
  flex-shrink: 0;
  height: calc(42px + env(safe-area-inset-bottom));
  padding: 0 max(8px, env(safe-area-inset-right)) env(safe-area-inset-bottom) max(8px, env(safe-area-inset-left));
  background: var(--bg-surface);
  border-top: 1px solid var(--border-strong);
  overflow-x: auto;
  scrollbar-width: none;
  -webkit-overflow-scrolling: touch;
  z-index: 22;
}
.studio-root[data-ui="mobile"] .m-kb-accessory::-webkit-scrollbar {
  display: none;
}
.studio-root[data-ui="mobile"] .m-kb-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
  height: 32px;
  min-width: 34px;
  padding: 0 9px;
  border-radius: 7px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 12px;
  font-weight: 700;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-kb-btn.is-done {
  background: var(--accent);
  border-color: var(--accent);
  color: var(--on-accent);
  font-family: inherit;
  padding: 0 11px;
}
.studio-root[data-ui="mobile"] .m-kb-sep {
  width: 1px;
  height: 20px;
  background: var(--border-strong);
  flex-shrink: 0;
  margin: 0 2px;
}

/* ===== 4. TRUE FULL-SCREEN MOBILE G-CODE (44px COMPACT UTILITY STRIP + FLOATING CERT PILL) ===== */
.studio-root[data-ui="mobile"] [data-pane="gcode"] {
  position: relative;
}
.studio-root[data-ui="mobile"] .m-gcode-strip {
  align-items: center;
  gap: 6px;
  height: 44px;
  min-height: 44px;
  padding: 0 8px;
  background: var(--bg-surface);
  border-bottom: 1px solid var(--border);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-gc-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 4px;
  height: 34px;
  padding: 0 10px;
  border-radius: 8px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  white-space: nowrap;
  cursor: pointer;
  flex-shrink: 0;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-gc-btn.m-gc-machine {
  flex: 1 1 auto;
  min-width: 0;
  justify-content: space-between;
}
.studio-root[data-ui="mobile"] .m-gc-machine-name {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-gc-caret {
  font-size: 10px;
  color: var(--text-muted);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-gc-btn.has-active {
  border-color: color-mix(in srgb, var(--amber) 60%, transparent);
  background: var(--amber-bg);
  color: var(--amber);
}
.studio-root[data-ui="mobile"] .m-gc-job-badge {
  display: none;
  font-family: var(--font-mono);
  font-size: 9.5px;
  font-weight: 800;
  padding: 1px 4px;
  border-radius: 4px;
  background: color-mix(in srgb, var(--amber) 24%, transparent);
}
.studio-root[data-ui="mobile"] .m-gc-job-badge.visible {
  display: inline-block;
}
.studio-root[data-ui="mobile"] .m-gc-btn.is-primary {
  background: var(--accent);
  border-color: var(--accent);
  color: var(--on-accent);
}
.studio-root[data-ui="mobile"] .m-gc-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

/* Multi-Setup Switcher ONLY visible on mobile when >1 setup exists! */
.studio-root[data-ui="mobile"] .gcode-toolbar {
  display: none !important;
}
.studio-root[data-ui="mobile"] .gcode-toolbar.has-multi-setup {
  display: flex !important;
  padding: 4px 8px;
  gap: 6px;
  min-height: 36px;
}
.studio-root[data-ui="mobile"] .gcode-toolbar > div:last-child {
  display: none !important;
}
.studio-root[data-ui="mobile"] .setup-switcher {
  display: flex;
  flex-wrap: nowrap;
  overflow-x: auto;
  scrollbar-width: none;
  gap: 6px;
  width: 100%;
}
.studio-root[data-ui="mobile"] .setup-switcher::-webkit-scrollbar {
  display: none;
}
.studio-root[data-ui="mobile"] .setup-switch-btn,
.studio-root[data-ui="mobile"] .setup-pill {
  flex-shrink: 0;
  min-height: 28px;
  padding: 0 10px;
  font-size: 11.5px;
}

/* Trace banner hidden by default on mobile; shown as compact 1-line 32px strip ONLY when user taps a G-code line */
.studio-root[data-ui="mobile"] .trace-banner {
  display: none !important;
}
.studio-root[data-ui="mobile"] .trace-banner.visible.is-mobile-explicit {
  display: flex !important;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  height: 32px;
  min-height: 32px;
  padding: 0 8px 0 10px;
  font-size: 11px;
  overflow: hidden;
}
.studio-root[data-ui="mobile"] .trace-banner.visible.is-mobile-explicit > span {
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .gcode-viewer {
  -webkit-overflow-scrolling: touch;
  padding-bottom: calc(64px + env(safe-area-inset-bottom));
}

/* Compact Floating Bottom-Right [🛡 Certified] Pill on G-Code */
.studio-root[data-ui="mobile"] .m-gcode-cert-fab {
  position: absolute;
  right: max(12px, env(safe-area-inset-right));
  bottom: max(14px, env(safe-area-inset-bottom));
  align-items: center;
  gap: 6px;
  height: 38px;
  padding: 0 13px;
  border-radius: 999px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  box-shadow: 0 8px 24px rgba(0, 0, 0, 0.42);
  cursor: pointer;
  z-index: 18;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-gcode-cert-fab[data-cert-state="lean4"],
.studio-root[data-ui="mobile"] .m-gcode-cert-fab[data-cert-state="wasm_gate"] {
  border-color: color-mix(in srgb, var(--green) 50%, transparent);
  color: var(--green);
}
.studio-root[data-ui="mobile"] .m-gcode-cert-fab[data-cert-state="failed"] {
  border-color: color-mix(in srgb, var(--red) 55%, transparent);
  background: var(--red-bg);
  color: var(--red);
}
.studio-root[data-ui="mobile"] .m-gcode-cert-fab[data-cert-state="certifying"] {
  border-color: color-mix(in srgb, var(--amber) 50%, transparent);
  color: var(--amber);
}

/* ===== 5. MAIN SLIDE-OUT SIDEBAR DRAWER & NESTED WORKSPACE / TEAM LAYER ===== */
.studio-root[data-ui="mobile"] .m-sidebar-backdrop {
  display: block;
  position: fixed;
  inset: 0;
  background: rgba(0, 0, 0, 0.56);
  backdrop-filter: blur(2px);
  opacity: 0;
  pointer-events: none;
  transition: opacity 0.22s ease;
  z-index: 150;
}
.studio-root[data-ui="mobile"] .m-sidebar-backdrop.is-open {
  opacity: 1;
  pointer-events: auto;
}

.studio-root[data-ui="mobile"] .m-sidebar-drawer {
  display: flex;
  flex-direction: column;
  position: fixed;
  top: 0;
  bottom: 0;
  left: 0;
  width: min(306px, 82vw);
  max-width: 82vw;
  background: var(--bg-surface);
  border-right: 1px solid var(--border-strong);
  box-shadow: 0 24px 64px rgba(0, 0, 0, 0.55);
  transform: translateX(-105%);
  transition: transform 0.25s cubic-bezier(0.22, 1, 0.36, 1);
  z-index: 160;
  overflow: hidden;
  padding-top: env(safe-area-inset-top);
  padding-left: env(safe-area-inset-left);
  box-sizing: border-box;
}
.studio-root[data-ui="mobile"] .m-sidebar-drawer.is-open {
  transform: translateX(0);
}

.studio-root[data-ui="mobile"] .m-drawer-track {
  display: flex;
  width: 200%;
  height: 100%;
  min-height: 0;
  transition: transform 0.26s cubic-bezier(0.22, 1, 0.36, 1);
}
.studio-root[data-ui="mobile"] .m-drawer-track.is-team-open {
  transform: translateX(-50%);
}
.studio-root[data-ui="mobile"] .m-drawer-pane {
  width: 50%;
  height: 100%;
  min-height: 0;
  display: flex;
  flex-direction: column;
  overflow: hidden;
}
.studio-root[data-ui="mobile"] .m-drawer-head {
  height: 50px;
  min-height: 50px;
  padding: 0 12px 0 14px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  border-bottom: 1px solid var(--border);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-brand {
  display: flex;
  align-items: baseline;
  gap: 7px;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-title {
  font-size: 14.5px;
  font-weight: 800;
  color: var(--text-primary);
  letter-spacing: -0.01em;
}
.studio-root[data-ui="mobile"] .m-drawer-ver {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 700;
  color: var(--text-muted);
  padding: 1px 6px;
  border-radius: 6px;
  background: var(--bg-elevated);
  border: 1px solid var(--border);
}
.studio-root[data-ui="mobile"] .m-drawer-sub-title {
  font-size: 13.5px;
  font-weight: 800;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.studio-root[data-ui="mobile"] .m-drawer-close {
  width: 38px;
  height: 38px;
  border-radius: 9px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-size: 20px;
  line-height: 1;
  cursor: pointer;
  flex-shrink: 0;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-drawer-back-btn {
  display: inline-flex;
  align-items: center;
  height: 36px;
  padding: 0 6px 0 2px;
  border: none;
  background: transparent;
  color: var(--accent);
  font-family: inherit;
  font-size: 13.5px;
  font-weight: 700;
  cursor: pointer;
  flex-shrink: 0;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-drawer-part-card {
  margin: 10px 12px 6px;
  padding: 10px 11px;
  border-radius: 12px;
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 6px;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-part-title {
  display: flex;
  align-items: center;
  gap: 7px;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-part-name {
  font-size: 13px;
  font-weight: 700;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.studio-root[data-ui="mobile"] .m-drawer-part-sub {
  border: none;
  background: transparent;
  padding: 0;
  text-align: left;
  font-family: inherit;
  font-size: 11.5px;
  color: var(--text-secondary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  cursor: pointer;
}
.studio-root[data-ui="mobile"] .m-drawer-part-actions,
.studio-root[data-ui="mobile"] .m-drawer-backup-row {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 6px;
  margin-top: 2px;
}
.studio-root[data-ui="mobile"] .m-drawer-mini-btn {
  height: 34px;
  padding: 0 8px;
  border-radius: 8px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 700;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-drawer-mini-btn:active {
  background: var(--bg-hover);
}
.studio-root[data-ui="mobile"] .m-drawer-scroll {
  flex: 1 1 auto;
  min-height: 0;
  overflow-y: auto;
  -webkit-overflow-scrolling: touch;
  padding: 4px 10px 14px;
}
.studio-root[data-ui="mobile"] .m-drawer-sec {
  font-size: 10px;
  font-weight: 800;
  letter-spacing: 0.08em;
  text-transform: uppercase;
  color: var(--text-muted);
  padding: 11px 8px 4px;
}
.studio-root[data-ui="mobile"] .m-drawer-item {
  width: 100%;
  min-height: 44px;
  padding: 0 10px;
  border-radius: 10px;
  border: none;
  background: transparent;
  color: var(--text-primary);
  font-family: inherit;
  font-size: 13px;
  font-weight: 600;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  text-align: left;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-drawer-item:active {
  background: var(--bg-hover);
}
.studio-root[data-ui="mobile"] .m-drawer-item.active {
  background: var(--accent-bg);
  color: var(--accent);
}
.studio-root[data-ui="mobile"] .m-drawer-item:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}
.studio-root[data-ui="mobile"] .m-drawer-item.is-danger-item {
  color: var(--red);
}
.studio-root[data-ui="mobile"] .m-drawer-item-left {
  display: flex;
  align-items: center;
  gap: 10px;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-ic {
  width: 22px;
  text-align: center;
  font-size: 13px;
  opacity: 0.85;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-meta {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  color: var(--text-muted);
  white-space: nowrap;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-chev {
  font-size: 18px;
  color: var(--text-muted);
  flex-shrink: 0;
}

/* Highlighted Install Full-Screen App CTA (hidden when standalone or unavailable) */
.studio-root[data-ui="mobile"] .m-drawer-install-cta {
  width: 100%;
  margin: 10px 0 4px;
  padding: 10px 12px;
  border-radius: 12px;
  border: 1px solid color-mix(in srgb, var(--accent) 48%, transparent);
  background: var(--accent-bg);
  color: var(--text-primary);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  text-align: left;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-drawer-install-cta[hidden] {
  display: none !important;
}
.studio-root[data-ui="mobile"] .m-drawer-install-copy {
  display: flex;
  flex-direction: column;
  gap: 2px;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-install-copy strong {
  font-size: 12.5px;
  color: var(--accent);
}
.studio-root[data-ui="mobile"] .m-drawer-install-copy span {
  font-size: 10.5px;
  color: var(--text-secondary);
}
.studio-root[data-ui="mobile"] .m-drawer-install-plus {
  font-size: 18px;
  font-weight: 800;
  color: var(--accent);
  flex-shrink: 0;
}

/* Pinned Footer Entry (Workspace & Team >) */
.studio-root[data-ui="mobile"] .m-drawer-team-footer {
  margin: 6px 10px max(14px, env(safe-area-inset-bottom));
  padding: 10px 12px;
  border-radius: 13px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  text-align: left;
  cursor: pointer;
  flex-shrink: 0;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-drawer-team-left {
  display: flex;
  align-items: center;
  gap: 10px;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-avatar {
  width: 34px;
  height: 34px;
  border-radius: 50%;
  background: var(--accent);
  color: var(--on-accent);
  font-family: var(--font-mono);
  font-size: 11.5px;
  font-weight: 800;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-team-copy {
  display: flex;
  flex-direction: column;
  gap: 1px;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-drawer-team-copy strong {
  font-size: 13px;
  font-weight: 700;
}
.studio-root[data-ui="mobile"] .m-drawer-team-copy span {
  font-size: 11px;
  color: var(--text-secondary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

/* Nested Workspace & Team Layer Controls */
.studio-root[data-ui="mobile"] .m-drawer-cloud-slot {
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.studio-root[data-ui="mobile"] .m-drawer-signin-card {
  width: 100%;
  padding: 12px;
  border-radius: 12px;
  border: 1px solid color-mix(in srgb, var(--accent) 45%, transparent);
  background: var(--accent-bg);
  color: var(--text-primary);
  display: flex;
  flex-direction: column;
  gap: 3px;
  text-align: left;
  cursor: pointer;
}
.studio-root[data-ui="mobile"] .m-drawer-signin-card strong {
  font-size: 13px;
  color: var(--accent);
}
.studio-root[data-ui="mobile"] .m-drawer-signin-card span {
  font-size: 11px;
  color: var(--text-secondary);
}
.studio-root[data-ui="mobile"] .m-drawer-team-switch {
  display: flex;
  flex-direction: column;
  gap: 7px;
  padding: 8px 4px;
}
.studio-root[data-ui="mobile"] .m-drawer-control {
  display: flex;
  flex-direction: column;
  gap: 7px;
  padding: 6px 4px 10px;
}
.studio-root[data-ui="mobile"] .m-drawer-control-label {
  font-size: 11.5px;
  font-weight: 700;
  color: var(--text-secondary);
}
.studio-root[data-ui="mobile"] .m-drawer-links {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
  padding: 10px 4px 18px;
}
.studio-root[data-ui="mobile"] .m-seg {
  display: flex;
  width: 100%;
  padding: 3px;
  gap: 3px;
  border-radius: 10px;
  border: 1px solid var(--border);
  background: var(--bg-app);
}
.studio-root[data-ui="mobile"] .m-seg button {
  flex: 1 1 0;
  min-height: 38px;
  padding: 0 8px;
  border-radius: 8px;
  border: none;
  background: transparent;
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-seg button.active {
  background: var(--accent);
  color: var(--on-accent);
}
.studio-root[data-ui="mobile"] .m-cloud-user-card {
  display: flex;
  align-items: center;
  gap: 10px;
  padding: 11px 12px;
  border-radius: 12px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
}
.studio-root[data-ui="mobile"] .m-cloud-avatar {
  width: 36px;
  height: 36px;
  border-radius: 50%;
  background: var(--accent);
  color: var(--on-accent);
  display: inline-flex;
  align-items: center;
  justify-content: center;
  font-family: var(--font-mono);
  font-size: 12px;
  font-weight: 700;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-cloud-user-info {
  flex: 1;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .m-cloud-user-name {
  font-size: 13.5px;
  font-weight: 700;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.studio-root[data-ui="mobile"] .m-cloud-user-sub {
  font-size: 11px;
  color: var(--text-secondary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.studio-root[data-ui="mobile"] .m-cloud-local-note {
  padding: 10px 12px;
  border-radius: 10px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  font-size: 12px;
  color: var(--text-secondary);
}
.studio-root[data-ui="mobile"] .m-more-link {
  display: inline-flex;
  align-items: center;
  min-height: 36px;
  padding: 0 11px;
  border-radius: 8px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-size: 12px;
  font-weight: 600;
  text-decoration: none;
}

/* ===== 6. SHEET B: JOB, MULTI-STAGE, M01 & RECOVERY BOTTOM SHEET ===== */
.studio-root[data-ui="mobile"] .m-job-backdrop,
.studio-root[data-ui="mobile"] .m-action-sheet-backdrop {
  display: block;
  position: fixed;
  inset: 0;
  background: rgba(0, 0, 0, 0.28);
  opacity: 0;
  pointer-events: none;
  transition: opacity 0.2s ease;
  z-index: 170;
}
.studio-root[data-ui="mobile"] .m-job-backdrop.is-open,
.studio-root[data-ui="mobile"] .m-action-sheet-backdrop.is-open {
  opacity: 1;
  pointer-events: auto;
}
.studio-root[data-ui="mobile"] .m-job-sheet,
.studio-root[data-ui="mobile"] .m-action-sheet {
  display: flex;
  flex-direction: column;
  position: fixed;
  left: 0;
  right: 0;
  bottom: 0;
  max-height: 78dvh;
  background: var(--bg-surface);
  border-top: 1px solid var(--border-strong);
  border-radius: 20px 20px 0 0;
  box-shadow: 0 -14px 40px rgba(0, 0, 0, 0.45);
  transform: translateY(105%);
  transition: transform 0.26s cubic-bezier(0.22, 1, 0.36, 1);
  z-index: 175;
  padding-bottom: env(safe-area-inset-bottom);
  padding-left: env(safe-area-inset-left);
  padding-right: env(safe-area-inset-right);
  overflow: hidden;
}
.studio-root[data-ui="mobile"] .m-job-sheet.is-open,
.studio-root[data-ui="mobile"] .m-action-sheet.is-open {
  transform: translateY(0);
}
.studio-root[data-ui="mobile"] .m-sheet-handle {
  width: 38px;
  height: 4px;
  border-radius: 999px;
  background: var(--border-strong);
  margin: 8px auto 4px;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-job-head,
.studio-root[data-ui="mobile"] .m-action-sheet-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 4px 14px 10px;
  border-bottom: 1px solid var(--border);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-job-head h3,
.studio-root[data-ui="mobile"] .m-action-sheet-title {
  margin: 0;
  font-size: 14.5px;
  font-weight: 800;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.studio-root[data-ui="mobile"] .m-job-body {
  flex: 1 1 auto;
  overflow-y: auto;
  -webkit-overflow-scrolling: touch;
  padding: 12px 14px 20px;
  display: flex;
  flex-direction: column;
  gap: 14px;
}
.studio-root[data-ui="mobile"] .m-job-switch-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  min-height: 52px;
  padding: 10px 12px;
  border-radius: 12px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
}
.studio-root[data-ui="mobile"] .m-job-switch-title {
  font-size: 13.5px;
  font-weight: 700;
  color: var(--text-primary);
}
.studio-root[data-ui="mobile"] .m-job-switch-sub {
  font-size: 11px;
  color: var(--text-secondary);
  margin-top: 2px;
}
.studio-root[data-ui="mobile"] .m-switch-btn {
  width: 50px;
  height: 28px;
  border-radius: 999px;
  border: none;
  background: var(--border-strong);
  position: relative;
  cursor: pointer;
  flex-shrink: 0;
  transition: background 0.18s ease;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-switch-btn.is-on {
  background: var(--green);
}
.studio-root[data-ui="mobile"] .m-switch-btn::after {
  content: "";
  position: absolute;
  top: 3px;
  left: 3px;
  width: 22px;
  height: 22px;
  border-radius: 50%;
  background: #fff;
  transition: transform 0.18s ease;
}
.studio-root[data-ui="mobile"] .m-switch-btn.is-on::after {
  transform: translateX(22px);
}
.studio-root[data-ui="mobile"] .m-job-sec {
  display: flex;
  flex-direction: column;
  gap: 7px;
}
.studio-root[data-ui="mobile"] .m-job-sec[hidden] {
  display: none !important;
}
.studio-root[data-ui="mobile"] .m-job-sec-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
}
.studio-root[data-ui="mobile"] .m-job-sec-label {
  font-size: 10.5px;
  font-weight: 800;
  letter-spacing: 0.06em;
  text-transform: uppercase;
  color: var(--text-muted);
}
.studio-root[data-ui="mobile"] .m-job-reset-btn {
  height: 28px;
  padding: 0 10px;
  border-radius: 7px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 11px;
  font-weight: 700;
  cursor: pointer;
}
.studio-root[data-ui="mobile"] .m-job-select {
  width: 100%;
  height: 44px;
  padding: 0 12px;
  border-radius: 10px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 14px;
  font-weight: 600;
}
.studio-root[data-ui="mobile"] .m-job-recovery-list {
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .m-rec-card {
  padding: 10px 11px;
  border-radius: 12px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .m-rec-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .m-rec-title {
  font-size: 12.5px;
  font-weight: 800;
  color: var(--text-primary);
}
.studio-root[data-ui="mobile"] .m-rec-chips {
  display: flex;
  gap: 6px;
}
.studio-root[data-ui="mobile"] .m-rec-chip {
  height: 36px;
  padding: 0 10px;
  border-radius: 8px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  color: var(--text-secondary);
  font-family: inherit;
  font-size: 11.5px;
  font-weight: 700;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-rec-chip.active {
  background: var(--amber-bg);
  border-color: var(--amber);
  color: var(--amber);
}
.studio-root[data-ui="mobile"] .m-rec-inputs {
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .m-rec-field {
  display: flex;
  align-items: center;
  gap: 6px;
  height: 40px;
  padding: 0 10px;
  border-radius: 9px;
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
}
.studio-root[data-ui="mobile"] .m-rec-field span {
  font-size: 11px;
  font-weight: 700;
  color: var(--text-muted);
  white-space: nowrap;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-rec-field input {
  width: 100%;
  min-width: 0;
  border: none;
  background: transparent;
  color: var(--text-primary);
  font-family: var(--font-mono);
  font-size: 14px;
  outline: none;
}

/* Mobile Action Sheet Items */
.studio-root[data-ui="mobile"] .m-action-sheet-list {
  display: flex;
  flex-direction: column;
  padding: 8px 12px 16px;
  gap: 4px;
  overflow-y: auto;
}
.studio-root[data-ui="mobile"] .m-action-sheet-item {
  display: flex;
  align-items: center;
  gap: 10px;
  width: 100%;
  min-height: 46px;
  padding: 0 14px;
  border-radius: 11px;
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 14px;
  font-weight: 600;
  text-align: left;
  cursor: pointer;
  touch-action: manipulation;
}
.studio-root[data-ui="mobile"] .m-action-sheet-item:active {
  background: var(--bg-hover);
}
.studio-root[data-ui="mobile"] .m-action-sheet-item.is-danger {
  color: var(--red);
  border-color: color-mix(in srgb, var(--red) 32%, transparent);
}

/* ===== 7. MOBILE SUB-PANEL SHEETS (STEPS, LOAD & HEALTH, DIAGNOSTICS) ===== */
.studio-root[data-ui="mobile"] .m-subsheet-bar {
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-shrink: 0;
  min-height: 46px;
  padding: 5px 10px;
  background: var(--bg-surface);
  border-bottom: 1px solid var(--border);
}
.studio-root[data-ui="mobile"] .m-subsheet-back {
  display: inline-flex;
  align-items: center;
  height: 36px;
  padding: 0 12px;
  border-radius: 8px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-family: inherit;
  font-size: 13px;
  font-weight: 600;
  cursor: pointer;
  touch-action: manipulation;
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-subsheet-title {
  font-size: 13.5px;
  font-weight: 700;
  color: var(--text-primary);
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  flex: 1;
  text-align: center;
}
.studio-root[data-ui="mobile"] .m-subsheet-cert-btn {
  align-items: center;
  height: 34px;
  padding: 0 10px;
  border-radius: 8px;
  border: 1px solid var(--border-strong);
  background: var(--accent);
  color: var(--on-accent);
  font-family: inherit;
  font-size: 12px;
  font-weight: 700;
  cursor: pointer;
  flex-shrink: 0;
}

/* Subsheet zero-clipping responsive layout on 375-390px */
.studio-root[data-ui="mobile"] .kpi-strip {
  grid-template-columns: repeat(4, minmax(0, 1fr)) !important;
  gap: 6px;
  padding: 8px 10px;
}
.studio-root[data-ui="mobile"] .kpi-card {
  padding: 7px 6px;
  min-width: 0;
}
.studio-root[data-ui="mobile"] .kpi-label {
  font-size: 9.5px;
}
.studio-root[data-ui="mobile"] .kpi-value {
  font-size: 13px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}
.studio-root[data-ui="mobile"] .timeline-list,
.studio-root[data-ui="mobile"] .diag-list {
  padding: 10px 10px max(20px, env(safe-area-inset-bottom));
  overflow-x: hidden;
}
.studio-root[data-ui="mobile"] .setup-header {
  flex-wrap: wrap;
  gap: 6px;
  padding: 8px 10px;
}
.studio-root[data-ui="mobile"] .setup-title {
  min-width: 0;
  flex: 1 1 auto;
  word-break: break-word;
}
.studio-root[data-ui="mobile"] .setup-meta {
  flex-wrap: wrap;
  gap: 4px;
}
.studio-root[data-ui="mobile"] .setup-ref-bar {
  flex-wrap: wrap;
}
.studio-root[data-ui="mobile"] .step-card-top,
.studio-root[data-ui="mobile"] .step-card-meta {
  flex-wrap: wrap;
  gap: 6px;
}
.studio-root[data-ui="mobile"] .step-name {
  min-width: 0;
  flex: 1 1 auto;
  word-break: break-word;
}
.studio-root[data-ui="mobile"] .health-mount {
  padding: 10px 10px max(20px, env(safe-area-inset-bottom));
  overflow-x: hidden;
}

/* Position toast cleanly near bottom edge (0px bottom nav!) */
.studio-root[data-ui="mobile"] .studio-toast {
  bottom: calc(18px + env(safe-area-inset-bottom));
  max-width: calc(100vw - 24px);
}

/* Mobile Tools & Machine Setup responsive stacked layout (eliminates 7-row clipping) */
.studio-root[data-ui="mobile"] .tc-modal {
  display: flex;
  flex-direction: column;
}
.studio-root[data-ui="mobile"] .tc-modal-head {
  padding: 12px 14px;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .tc-main-tabs {
  display: grid;
  grid-template-columns: repeat(3, 1fr);
  width: 100%;
  padding: 4px;
  gap: 4px;
  overflow-x: auto;
}
.studio-root[data-ui="mobile"] .tc-main-tab {
  min-height: 36px;
  font-size: 12px;
  padding: 0 6px;
  text-align: center;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}
.studio-root[data-ui="mobile"] .tc-modal-body {
  padding: 10px 12px 18px;
  gap: 10px;
  overflow-y: auto;
  -webkit-overflow-scrolling: touch;
}
.studio-root[data-ui="mobile"] .tc-bar,
.studio-root[data-ui="mobile"] .tc-subbar {
  flex-direction: column;
  align-items: stretch;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .tc-flavor-pills {
  flex-wrap: nowrap;
  overflow-x: auto;
  scrollbar-width: none;
  padding-bottom: 2px;
}
.studio-root[data-ui="mobile"] .tc-flavor-pills::-webkit-scrollbar {
  display: none;
}
.studio-root[data-ui="mobile"] .tc-pill {
  flex-shrink: 0;
  min-height: 32px;
  padding: 0 12px;
}
.studio-root[data-ui="mobile"] .tc-crib-controls,
.studio-root[data-ui="mobile"] .tc-search-row,
.studio-root[data-ui="mobile"] .tc-io-row {
  display: flex;
  flex-wrap: wrap;
  gap: 6px;
}
.studio-root[data-ui="mobile"] .tc-crib-controls .tc-select,
.studio-root[data-ui="mobile"] .tc-search-row .tc-input,
.studio-root[data-ui="mobile"] .tc-search-row .tc-select {
  flex: 1 1 100%;
  min-height: 38px;
  font-size: 14px;
}
.studio-root[data-ui="mobile"] .tc-workspace-split,
.studio-root[data-ui="mobile"] .tc-workspace-split.has-editor {
  grid-template-columns: 1fr !important;
}
.studio-root[data-ui="mobile"] .tc-table-wrap {
  max-height: none;
  overflow-x: auto;
  -webkit-overflow-scrolling: touch;
}
.studio-root[data-ui="mobile"] .tc-form-grid,
.studio-root[data-ui="mobile"] .tc-grid-3,
.studio-root[data-ui="mobile"] .tc-grid-4 {
  grid-template-columns: 1fr !important;
}
.studio-root[data-ui="mobile"] .tc-field input,
.studio-root[data-ui="mobile"] .tc-field select {
  min-height: 38px;
  font-size: 14px;
}

/* ===== 8. FULL-SCREEN MOBILE MODALS & SHEETS (NO CLIPPED DIALOGS ON 375px) ===== */

/* Machine Picker Sheet */
.studio-root[data-ui="mobile"] .m-machine-backdrop.is-open {
  display: flex;
  align-items: flex-end;
  justify-content: center;
  position: fixed;
  inset: 0;
  z-index: 200;
  background: rgba(0, 0, 0, 0.62);
  backdrop-filter: blur(4px);
}
.studio-root[data-ui="mobile"] .m-machine-sheet {
  display: flex;
  flex-direction: column;
  width: 100%;
  height: 90dvh;
  max-height: calc(100dvh - env(safe-area-inset-top) - 12px);
  background: var(--bg-surface);
  border-top: 1px solid var(--border-strong);
  border-radius: 16px 16px 0 0;
  overflow: hidden;
  padding-bottom: env(safe-area-inset-bottom);
  box-shadow: var(--shadow);
}
.studio-root[data-ui="mobile"] .m-machine-sheet-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 12px 14px;
  border-bottom: 1px solid var(--border);
  font-size: 15px;
  font-weight: 700;
  color: var(--text-primary);
  flex-shrink: 0;
}
.studio-root[data-ui="mobile"] .m-sheet-close-btn {
  width: 36px;
  height: 36px;
  border-radius: 8px;
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  font-size: 20px;
  line-height: 1;
  cursor: pointer;
}
.studio-root[data-ui="mobile"] .m-machine-sheet-slot {
  flex: 1 1 auto;
  min-height: 0;
  display: flex;
  flex-direction: column;
}
.studio-root[data-ui="mobile"] .m-machine-sheet-slot .machine-popover {
  display: flex !important;
  flex-direction: column;
  position: static !important;
  inset: auto !important;
  width: 100% !important;
  max-width: none !important;
  flex: 1 1 auto;
  min-height: 0;
  max-height: none !important;
  border: none !important;
  border-radius: 0 !important;
  box-shadow: none !important;
}
.studio-root[data-ui="mobile"] .m-machine-sheet-slot .machine-popover-list {
  flex: 1 1 auto;
  max-height: none !important;
  -webkit-overflow-scrolling: touch;
}
.studio-root[data-ui="mobile"] .m-machine-sheet-slot .machine-search {
  height: 40px;
  font-size: 14px;
}
.studio-root[data-ui="mobile"] .m-machine-sheet-slot .machine-item {
  min-height: 48px;
  padding: 10px 12px;
}
.studio-root[data-ui="mobile"] .m-machine-sheet-slot .machine-popover-foot {
  display: none !important;
}

/* Auth & Invite Gate Modal */
.studio-root[data-ui="mobile"] .team-auth-gate.visible {
  padding: max(12px, env(safe-area-inset-top)) 10px max(12px, env(safe-area-inset-bottom));
  align-items: flex-end;
}
.studio-root[data-ui="mobile"] .team-auth-card {
  width: 100%;
  max-width: 100%;
  max-height: 92dvh;
  overflow-y: auto;
  -webkit-overflow-scrolling: touch;
  border-radius: 16px;
  padding: 18px 16px;
}
.studio-root[data-ui="mobile"] .team-auth-card input,
.studio-root[data-ui="mobile"] .team-auth-card button {
  min-height: 42px;
  font-size: 14px;
}

/* Cloud Modals (Create Team, Team Members & Invites, Version History) */
.studio-root[data-ui="mobile"] .cloud-modal-backdrop {
  padding: max(8px, env(safe-area-inset-top)) 0 0;
  align-items: flex-end;
}
.studio-root[data-ui="mobile"] .cloud-modal,
.studio-root[data-ui="mobile"] .cloud-modal.cloud-modal-sm,
.studio-root[data-ui="mobile"] .cloud-modal.cloud-modal-wide {
  width: 100% !important;
  max-width: 100% !important;
  height: 92dvh;
  max-height: 92dvh;
  border-radius: 16px 16px 0 0;
  padding-bottom: env(safe-area-inset-bottom);
}
.studio-root[data-ui="mobile"] .cloud-modal-body {
  -webkit-overflow-scrolling: touch;
}
.studio-root[data-ui="mobile"] .cloud-modal-foot {
  flex-wrap: wrap;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .cloud-modal-foot button {
  min-height: 40px;
}
.studio-root[data-ui="mobile"] .vh-body {
  flex-direction: column;
}
.studio-root[data-ui="mobile"] .vh-list-pane {
  width: 100% !important;
  max-height: 36%;
  border-right: none;
  border-bottom: 1px solid var(--border);
}

/* Studio Confirm / Tools & Setup / STEP / Orienter Modals */
.studio-root[data-ui="mobile"] .studio-modal-backdrop {
  padding: max(8px, env(safe-area-inset-top)) 0 0;
  align-items: flex-end;
}
.studio-root[data-ui="mobile"] .studio-modal,
.studio-root[data-ui="mobile"] .tc-modal,
.studio-root[data-ui="mobile"] .tc-step-modal,
.studio-root[data-ui="mobile"] .tc-step-modal.tc-step-modal-wide,
.studio-root[data-ui="mobile"] .ori-modal {
  width: 100% !important;
  max-width: 100% !important;
  max-height: 92dvh !important;
  border-radius: 16px 16px 0 0 !important;
  padding-bottom: env(safe-area-inset-bottom);
}
.studio-root[data-ui="mobile"] .tc-modal,
.studio-root[data-ui="mobile"] .tc-step-modal,
.studio-root[data-ui="mobile"] .ori-modal {
  height: 92dvh;
}
.studio-root[data-ui="mobile"] .studio-modal-foot,
.studio-root[data-ui="mobile"] .tc-step-modal-foot {
  flex-wrap: wrap;
  gap: 8px;
}
.studio-root[data-ui="mobile"] .studio-modal-foot .btn {
  min-height: 40px;
  flex: 1 1 auto;
}

/* Certification Report Modal & Review Submit Modal */
.studio-root[data-ui="mobile"] .cnc-cert-backdrop,
.studio-root[data-ui="mobile"] .cnr-backdrop {
  padding: max(8px, env(safe-area-inset-top)) 0 0 !important;
  align-items: flex-end !important;
}
.studio-root[data-ui="mobile"] .cnc-cert-modal,
.studio-root[data-ui="mobile"] .cnr-modal {
  width: 100% !important;
  max-width: 100% !important;
  max-height: 92dvh !important;
  border-radius: 16px 16px 0 0 !important;
  padding-bottom: env(safe-area-inset-bottom);
}

/* Mobile G-Code: compact verification chrome so more NC lines are visible immediately,
   while keeping interactive Tool Setup skip chips accessible on mobile */
.studio-root[data-ui="mobile"] .gc-verify-banner.is-ok:not(.is-tool-setup) {
  display: none !important;
}
.studio-root[data-ui="mobile"] .gc-verify-banner.visible.is-tool-setup {
  display: flex !important;
  padding: 8px 10px;
  gap: 6px;
}
.studio-root[data-ui="mobile"] .ts-chips-bar {
  flex-direction: column;
  align-items: stretch;
  gap: 6px;
}
.studio-root[data-ui="mobile"] .ts-chips-list {
  flex-wrap: nowrap;
  overflow-x: auto;
  scrollbar-width: none;
  padding-bottom: 2px;
}
.studio-root[data-ui="mobile"] .ts-chips-list::-webkit-scrollbar {
  display: none;
}
.studio-root[data-ui="mobile"] .ts-tool-chip {
  flex-shrink: 0;
  min-height: 28px;
  padding: 3px 10px;
  font-size: 11.5px;
}
.studio-root[data-ui="mobile"] .ts-chips-actions {
  justify-content: flex-end;
}
.studio-root[data-ui="mobile"] .ts-quick-btn {
  min-height: 26px;
  padding: 2px 9px;
  font-size: 11px;
}

/* ===== 4-LEVEL COLLAPSIBLE HIERARCHY, CLICKABLE HEALTH/DIAGNOSTIC FILTERS & RISK TIERS (#68, #69) ===== */

/* Shared subtle work-offset tag inside Visualize setup buttons */
.viz-setup-wo {
  font-family: var(--font-mono);
  font-size: 9.5px;
  opacity: 0.72;
  margin-left: 3px;
  font-weight: 500;
}
.viz-btn.active .viz-setup-wo {
  opacity: 0.88;
}

/* Process Health clickable KPI filter pills */
.ph-kpi-subhint {
  font-size: 9.5px;
  color: var(--text-muted);
  opacity: 0.78;
}
.ph-filter-pill {
  display: inline-flex;
  align-items: center;
  gap: 3px;
  padding: 2px 7px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 550;
  font-variant-numeric: tabular-nums;
  cursor: pointer;
  transition: background 0.14s, border-color 0.14s, opacity 0.14s, box-shadow 0.14s;
}
.ph-filter-pill:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
}
.ph-filter-pill.is-optimal { color: var(--green); }
.ph-filter-pill.is-caution { color: var(--amber); }
.ph-filter-pill.is-risk { color: var(--red); }
.ph-filter-pill.is-dimmed { opacity: 0.42; }
.ph-filter-pill.is-active.is-optimal {
  background: var(--green-bg);
  border-color: var(--green);
  box-shadow: 0 0 0 1px color-mix(in srgb, var(--green) 35%, transparent);
}
.ph-filter-pill.is-active.is-caution {
  background: var(--amber-bg);
  border-color: var(--amber);
  box-shadow: 0 0 0 1px color-mix(in srgb, var(--amber) 35%, transparent);
}
.ph-filter-pill.is-active.is-risk {
  background: var(--red-bg);
  border-color: var(--red);
  box-shadow: 0 0 0 1px color-mix(in srgb, var(--red) 35%, transparent);
}
.ph-filter-reset-pill,
.ph-filter-reset-btn,
.ph-tree-ctrl-btn,
.tl-ctrl-btn,
.diag-ctrl-btn,
.diag-filter-reset-pill {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  padding: 2px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: transparent;
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 500;
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.12s, border-color 0.12s, color 0.12s;
}
.ph-filter-reset-pill:hover,
.ph-filter-reset-btn:hover,
.ph-tree-ctrl-btn:hover,
.tl-ctrl-btn:hover,
.diag-ctrl-btn:hover,
.diag-filter-reset-pill:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
  color: var(--text-primary);
}
.ph-filter-chip-inline {
  padding: 1px 5px;
  border-radius: 3px;
  border: 1px solid var(--border-strong);
  background: var(--bg-app);
  color: var(--text-primary);
  font-size: 9.5px;
  font-weight: 600;
}
.ph-filter-active-badge {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 500;
  color: var(--amber);
  background: var(--amber-bg);
  border: 1px solid color-mix(in srgb, var(--amber) 35%, transparent);
  padding: 1px 7px;
  border-radius: var(--radius-sm);
}
.ph-cyc-empty {
  padding: 22px 8px;
  text-align: center;
  font-size: 11px;
  color: var(--text-muted);
}

/* Load & Health 4-level collapsible hierarchy */
.ph-section-head-left,
.ph-section-head-right {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}
.ph-ops-tree {
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.ph-empty-filter,
.diag-empty-filter {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  padding: 12px 14px;
  border: 1px dashed var(--border-strong);
  border-radius: var(--radius);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-size: 12px;
}
.ph-tree-setup {
  border: 1px solid var(--border);
  border-radius: var(--radius);
  background: var(--bg-app);
  overflow: hidden;
}
.ph-tree-setup.has-risk { border-color: color-mix(in srgb, var(--red) 40%, var(--border)); }
.ph-tree-setup.has-caution { border-color: color-mix(in srgb, var(--amber) 36%, var(--border)); }
.ph-tree-setup-hdr,
.ph-tree-stage-hdr,
.ph-tree-step-hdr {
  width: 100%;
  border: 0;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  text-align: left;
  cursor: pointer;
  font-family: inherit;
  transition: background 0.12s;
}
.ph-tree-setup-hdr {
  padding: 9px 12px;
  background: var(--bg-elevated);
  border-bottom: 1px solid var(--border);
  color: var(--text-primary);
}
.ph-tree-setup.is-collapsed .ph-tree-setup-hdr {
  border-bottom: 0;
}
.ph-tree-setup-hdr:hover {
  background: var(--bg-hover);
}
.ph-tree-hdr-left {
  display: flex;
  align-items: center;
  gap: 7px;
  min-width: 0;
  flex: 1 1 auto;
  flex-wrap: wrap;
}
.ph-tree-hdr-right {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
  flex-wrap: wrap;
  justify-content: flex-end;
}
.ph-tree-chev,
.tl-chev {
  font-size: 11px;
  color: var(--text-muted);
  width: 12px;
  text-align: center;
  flex-shrink: 0;
}
.ph-tree-setup-badge,
.setup-badge-canon,
.diag-setup-badge {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 600;
  color: var(--text-primary);
  background: var(--bg-app);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  padding: 1px 7px;
  white-space: nowrap;
}
.ph-tree-setup-title,
.diag-setup-title {
  font-size: 12.5px;
  font-weight: 500;
  color: var(--text-secondary);
  overflow: hidden;
  text-overflow: ellipsis;
}
.ph-tree-meta-chip,
.ph-tree-tool {
  font-family: var(--font-mono);
  font-size: 10px;
  padding: 1px 5px;
  border-radius: 3px;
  border: 1px solid var(--chip-border);
  color: var(--text-secondary);
  background: var(--bg-app);
  white-space: nowrap;
}
.ph-tree-tool {
  color: var(--purple);
}
.ph-tree-time {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-variant-numeric: tabular-nums;
  color: var(--amber);
  white-space: nowrap;
}
.ph-tree-counts {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 550;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}
.ph-tree-stat.is-optimal { color: var(--green); }
.ph-tree-stat.is-caution { color: var(--amber); }
.ph-tree-stat.is-risk { color: var(--red); }

.ph-tree-setup-body {
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 8px;
}
.ph-tree-stage {
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  background: var(--bg-surface);
  overflow: hidden;
}
.ph-tree-stage-hdr {
  padding: 7px 10px;
  background: color-mix(in srgb, var(--indigo-bg) 45%, var(--bg-elevated));
  border-bottom: 1px solid var(--border);
  color: var(--text-primary);
}
.ph-tree-stage.is-collapsed .ph-tree-stage-hdr {
  border-bottom: 0;
}
.ph-tree-stage-hdr:hover {
  background: color-mix(in srgb, var(--indigo-bg) 70%, var(--bg-hover));
}
.ph-tree-stage-pill,
.tl-stage-pill {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  color: var(--indigo);
  background: var(--indigo-bg);
  border: 1px solid var(--indigo-border);
  border-radius: 3px;
  padding: 1px 6px;
  white-space: nowrap;
}
.ph-tree-stage-meta,
.tl-stage-meta {
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-muted);
}
.ph-tree-steps {
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.ph-tree-stage .ph-tree-steps {
  padding: 6px;
}
.ph-tree-step {
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  background: var(--bg-surface);
  overflow: hidden;
}
.ph-tree-step-hdr {
  padding: 7px 10px;
  background: var(--bg-surface);
  color: var(--text-primary);
}
.ph-tree-step:not(.is-collapsed) .ph-tree-step-hdr {
  border-bottom: 1px solid var(--border);
}
.ph-tree-step-hdr:hover {
  background: var(--bg-hover);
}
.ph-tree-step-code {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  color: var(--text-muted);
  white-space: nowrap;
}
.ph-tree-step-title {
  font-size: 12px;
  font-weight: 500;
  color: var(--text-primary);
}
.ph-tree-qual,
.tl-stage-qual {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
  background: var(--bg-elevated);
  border: 1px solid var(--border);
  border-radius: 3px;
  padding: 0 5px;
}
.ph-tree-ops {
  padding: 6px;
  display: flex;
  flex-direction: column;
  gap: 6px;
  background: var(--bg-app);
}
.ph-op-head-main {
  display: flex;
  flex-direction: column;
  gap: 3px;
  min-width: 0;
  flex: 1 1 auto;
}
.ph-op-code {
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 650;
  color: var(--text-primary);
  font-variant-numeric: tabular-nums;
}
.ph-op-line {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-muted);
}
.ph-op-reason {
  font-size: 11.5px;
  line-height: 1.3;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
  padding: 2px 7px;
  border-radius: 3px;
  max-width: 100%;
}
.ph-op-reason.is-caution {
  color: var(--amber);
  background: var(--amber-bg);
}
.ph-op-reason.is-risk {
  color: var(--red);
  background: var(--red-bg);
}

/* Steps Timeline 4-level collapsible hierarchy */
.tl-toolbar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 7px 14px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-surface);
}
.tl-toolbar-summary {
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-muted);
}
.setup-header-left {
  display: flex;
  align-items: center;
  gap: 7px;
  min-width: 0;
  flex: 1 1 auto;
  flex-wrap: wrap;
}
.setup-group.is-collapsed .setup-header {
  border-bottom: 0;
}
.setup-jump-btn {
  border: 1px solid var(--chip-border);
  border-radius: var(--radius-sm);
  background: transparent;
  color: var(--text-muted);
  font-family: var(--font-mono);
  font-size: 10.5px;
  padding: 1px 6px;
  cursor: pointer;
  transition: color 0.12s, border-color 0.12s, background 0.12s;
}
.setup-jump-btn:hover {
  color: var(--text-primary);
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.tl-stage-group {
  border-bottom: 1px solid var(--border);
}
.tl-stage-group:last-child {
  border-bottom: 0;
}
.tl-stage-header {
  width: 100%;
  border: 0;
  border-bottom: 1px solid var(--border);
  padding: 7px 14px 7px 22px;
  background: color-mix(in srgb, var(--indigo-bg) 40%, var(--bg-elevated));
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  cursor: pointer;
  font-family: inherit;
  text-align: left;
}
.tl-stage-group.is-collapsed .tl-stage-header {
  border-bottom: 0;
}
.tl-stage-header:hover {
  background: color-mix(in srgb, var(--indigo-bg) 65%, var(--bg-hover));
}
.tl-stage-hdr-left,
.tl-stage-hdr-right {
  display: flex;
  align-items: center;
  gap: 7px;
}
.tl-clamp-swap-row {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 6px 14px 6px 22px;
  border-bottom: 1px dashed var(--border-strong);
  background: color-mix(in srgb, var(--copper-bg) 45%, var(--bg-app));
  font-size: 11.5px;
  color: var(--text-secondary);
}
.tl-clamp-swap-badge {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 600;
  color: var(--copper);
  border: 1px solid var(--copper-border);
  background: var(--copper-bg);
  border-radius: 3px;
  padding: 1px 6px;
  white-space: nowrap;
}
.tl-step-expand-btn {
  border: 0;
  background: transparent;
  color: var(--text-muted);
  font-size: 11px;
  width: 16px;
  height: 18px;
  padding: 0;
  border-radius: 3px;
  cursor: pointer;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
}
.tl-step-expand-btn:hover {
  color: var(--text-primary);
  background: var(--bg-elevated);
}
.tl-step-expand-spacer {
  width: 16px;
  flex-shrink: 0;
}
.tl-ops-count-pill {
  border: 1px solid var(--border);
  background: var(--bg-elevated);
  color: var(--text-secondary);
  font-family: var(--font-mono);
  font-size: 10px;
  padding: 1px 6px;
  border-radius: var(--radius-sm);
  cursor: pointer;
  transition: border-color 0.12s, color 0.12s, background 0.12s;
}
.tl-ops-count-pill:hover {
  border-color: var(--hover-border);
  color: var(--text-primary);
  background: var(--bg-hover);
}
.tl-ops-list {
  margin-top: 4px;
  padding-top: 5px;
  border-top: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 3px;
}
.tl-op-row {
  width: 100%;
  border: 1px solid transparent;
  background: color-mix(in srgb, var(--bg-elevated) 70%, transparent);
  border-radius: var(--radius-sm);
  padding: 4px 8px;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  cursor: pointer;
  text-align: left;
  font-family: var(--font-mono);
  font-size: 11px;
  color: var(--text-primary);
  transition: background 0.12s, border-color 0.12s;
}
.tl-op-row:hover {
  background: var(--bg-hover);
  border-color: var(--border-strong);
}
.tl-op-left,
.tl-op-right {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
  flex-wrap: wrap;
}
.tl-op-code {
  color: var(--text-muted);
  font-weight: 600;
  font-variant-numeric: tabular-nums;
}
.tl-op-kind {
  color: var(--tok-op);
}
.tl-op-tool {
  color: var(--purple);
}
.tl-op-xform {
  color: var(--text-muted);
  font-size: 10px;
}
.tl-op-loc,
.tl-op-nc {
  font-size: 10px;
  color: var(--text-secondary);
}

/* Steps Timeline: Physics-Validated Rapid/Feed/Spindle Override Control (Read-Only) */
.tl-ovr-strip {
  margin-top: 5px;
  padding-top: 5px;
  border-top: 1px dashed var(--border);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  flex-wrap: wrap;
}
.tl-ovr-pills {
  display: flex;
  align-items: center;
  gap: 5px;
  flex-wrap: wrap;
}
.tl-ovr-pill {
  font-family: var(--font-mono);
  font-size: 10px;
  color: var(--text-secondary);
  background: color-mix(in srgb, var(--bg-elevated) 80%, transparent);
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
  padding: 2px 6px;
}
.tl-ovr-pill b {
  color: var(--text-primary);
  font-weight: 600;
}
.tl-ovr-pill em {
  font-style: normal;
  color: var(--text-muted);
}
.tl-ovr-pill.is-locked {
  border-color: color-mix(in srgb, var(--amber, #f59e0b) 50%, var(--border));
  color: var(--amber, #f59e0b);
}
.tl-ovr-pill.is-bue {
  border-color: color-mix(in srgb, var(--accent, #3b82f6) 40%, var(--border));
}
.tl-ovr-toggle {
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  border-radius: var(--radius-sm);
  padding: 2px 7px;
  font-size: 10px;
  font-weight: 600;
  cursor: pointer;
}
.tl-ovr-toggle:hover {
  background: var(--bg-hover);
}
.tl-ovr-toggle.is-danger {
  border-color: #ef4444;
  color: #fca5a5;
}
.tl-ovr-toggle.is-caution {
  border-color: #f59e0b;
  color: #fcd34d;
}
.tl-ovr-panel {
  margin-top: 6px;
  padding: 8px 9px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: color-mix(in srgb, var(--bg-elevated) 92%, var(--bg-panel));
  display: flex;
  flex-direction: column;
  gap: 6px;
}
.tl-ovr-hdr {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
  flex-wrap: wrap;
}
.tl-ovr-verdict {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 700;
  padding: 2px 7px;
  border-radius: 999px;
  letter-spacing: 0.02em;
}
.tl-ovr-verdict.is-safe {
  background: rgba(34, 197, 94, 0.16);
  color: #4ade80;
  border: 1px solid rgba(34, 197, 94, 0.4);
}
.tl-ovr-verdict.is-caution {
  background: rgba(245, 158, 11, 0.16);
  color: #fbbf24;
  border: 1px solid rgba(245, 158, 11, 0.45);
}
.tl-ovr-verdict.is-danger {
  background: rgba(239, 68, 68, 0.2);
  color: #f87171;
  border: 1px solid rgba(239, 68, 68, 0.55);
}
.tl-ovr-actions {
  display: flex;
  gap: 4px;
}
.tl-ovr-btn,
.tl-ovr-step {
  border: 1px solid var(--border-strong);
  background: var(--bg-panel);
  color: var(--text-secondary);
  border-radius: var(--radius-sm);
  padding: 2px 6px;
  font-family: var(--font-mono);
  font-size: 10px;
  cursor: pointer;
}
.tl-ovr-btn:hover,
.tl-ovr-step:hover {
  color: var(--text-primary);
  background: var(--bg-hover);
}
.tl-ovr-step.active {
  background: var(--accent, #2563eb);
  color: #fff;
  border-color: var(--accent, #2563eb);
}
.tl-ovr-controls {
  display: flex;
  flex-direction: column;
  gap: 4px;
}
.tl-ovr-row {
  display: grid;
  grid-template-columns: 48px 1fr 40px 84px;
  align-items: center;
  gap: 6px;
  font-family: var(--font-mono);
  font-size: 10.5px;
}
.tl-ovr-lbl {
  color: var(--text-secondary);
  font-weight: 600;
}
.tl-ovr-btns {
  display: flex;
  gap: 4px;
}
.tl-ovr-slider {
  width: 100%;
  accent-color: var(--accent, #3b82f6);
  cursor: pointer;
}
.tl-ovr-val {
  text-align: right;
  font-weight: 700;
  color: var(--text-primary);
}
.tl-ovr-range {
  text-align: right;
  font-size: 10px;
  color: var(--text-muted);
}
.tl-ovr-telemetry {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
  font-family: var(--font-mono);
  font-size: 10.5px;
  color: var(--text-secondary);
  padding: 4px 6px;
  border-radius: var(--radius-sm);
  background: color-mix(in srgb, var(--bg-panel) 75%, transparent);
}
.tl-ovr-telemetry b {
  color: var(--text-primary);
}
.tl-ovr-reason {
  font-size: 11px;
  font-weight: 600;
}
.tl-ovr-reason.is-safe { color: #4ade80; }
.tl-ovr-reason.is-caution { color: #fbbf24; }
.tl-ovr-reason.is-danger { color: #f87171; }
.tl-ovr-rules {
  display: flex;
  flex-direction: column;
  gap: 3px;
  padding-top: 4px;
  border-top: 1px solid var(--border);
  font-size: 10.5px;
  line-height: 1.35;
}
.tl-ovr-rule.is-safer { color: var(--text-secondary); }
.tl-ovr-rule.is-safer b { color: #4ade80; }
.tl-ovr-rule.is-forbid { color: var(--text-secondary); }
.tl-ovr-rule.is-forbid b { color: #f87171; }

/* Diagnostics filter bar, Setup grouping & Risk Tier visual separation (#68) */
.diag-filter-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  padding-bottom: 6px;
  border-bottom: 1px solid var(--border);
}
.diag-filter-pills {
  display: flex;
  align-items: center;
  gap: 5px;
  flex-wrap: wrap;
}
.diag-filter-pill {
  display: inline-flex;
  align-items: center;
  padding: 3px 9px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-surface);
  font-family: var(--font-mono);
  font-size: 11px;
  font-weight: 550;
  font-variant-numeric: tabular-nums;
  cursor: pointer;
  transition: background 0.14s, border-color 0.14s, opacity 0.14s;
}
.diag-filter-pill:hover {
  background: var(--bg-hover);
  border-color: var(--hover-border);
}
.diag-filter-pill.is-error { color: var(--red); }
.diag-filter-pill.is-high { color: var(--copper); }
.diag-filter-pill.is-advisory { color: var(--amber); }
.diag-filter-pill.is-dimmed { opacity: 0.42; }
.diag-filter-pill.is-active.is-error {
  background: var(--red-bg);
  border-color: var(--red);
}
.diag-filter-pill.is-active.is-high {
  background: var(--copper-bg);
  border-color: var(--copper);
}
.diag-filter-pill.is-active.is-advisory {
  background: var(--amber-bg);
  border-color: var(--amber);
}
.diag-setup-group {
  border: 1px solid var(--border);
  border-radius: var(--radius);
  background: var(--bg-app);
  overflow: hidden;
}
.diag-setup-group.has-error { border-color: color-mix(in srgb, var(--red) 40%, var(--border)); }
.diag-setup-group.has-high { border-color: color-mix(in srgb, var(--copper) 42%, var(--border)); }
.diag-setup-hdr {
  width: 100%;
  border: 0;
  padding: 8px 11px;
  background: var(--bg-elevated);
  border-bottom: 1px solid var(--border);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  cursor: pointer;
  font-family: inherit;
  text-align: left;
  transition: background 0.12s;
}
.diag-setup-group.is-collapsed .diag-setup-hdr {
  border-bottom: 0;
}
.diag-setup-hdr:hover {
  background: var(--bg-hover);
}
.diag-setup-hdr-left,
.diag-setup-hdr-right {
  display: flex;
  align-items: center;
  gap: 7px;
  min-width: 0;
  flex-wrap: wrap;
}
.diag-grp-stat {
  font-family: var(--font-mono);
  font-size: 10.5px;
  font-weight: 600;
  white-space: nowrap;
}
.diag-grp-stat.is-error { color: var(--red); }
.diag-grp-stat.is-high { color: var(--copper); }
.diag-grp-stat.is-advisory { color: var(--amber); }
.diag-setup-cards {
  padding: 8px;
  display: flex;
  flex-direction: column;
  gap: 7px;
}
.diag-code-wrap {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  flex-wrap: wrap;
}
.diag-tier-pill {
  font-family: var(--font-mono);
  font-size: 10px;
  font-weight: 700;
  letter-spacing: 0.03em;
  padding: 1px 6px;
  border-radius: 3px;
  white-space: nowrap;
}
.diag-tier-pill.is-error {
  background: var(--red-bg);
  color: var(--red);
  border: 1px solid color-mix(in srgb, var(--red) 45%, transparent);
}
.diag-tier-pill.is-high {
  background: var(--copper-bg);
  color: var(--copper);
  border: 1px solid var(--copper-border);
}
.diag-tier-pill.is-advisory {
  background: var(--amber-bg);
  color: var(--amber);
  border: 1px solid color-mix(in srgb, var(--amber) 32%, transparent);
}
.diag-card.severity-warning.tier-high {
  border-left: 3.5px solid var(--copper);
  background: color-mix(in srgb, var(--copper) 6%, var(--bg-app));
}
.diag-card.severity-warning.tier-high .diag-code {
  background: var(--copper-bg);
  color: var(--copper);
}
.diag-card.severity-warning.tier-advisory {
  border-left: 2.5px solid color-mix(in srgb, var(--amber) 72%, transparent);
}
.diag-card.severity-warning.tier-advisory .diag-code {
  background: transparent;
  color: var(--text-secondary);
  border: 1px solid var(--border);
  font-weight: 550;
}
.diag-action-cta {
  font-weight: 600;
}
.diag-action-cta.is-grip {
  color: var(--copper);
}
.diag-action-cta.tier-error {
  color: var(--red);
}

/* ===== HORIZONTALLY RESIZABLE FILES SIDEBAR (DESKTOP ONLY) ===== */
.ws-sidebar-resizer {
  display: none;
}

@media (min-width: 861px) {
  .studio-root:not([data-ui="mobile"]) .ws-sidebar {
    border-right: none;
  }
  .studio-root:not([data-ui="mobile"]) .ws-sidebar.has-custom-width,
  .studio-root[data-team-mode="true"]:not([data-ui="mobile"]) .ws-sidebar.has-custom-width {
    width: var(--ws-sidebar-width);
  }
  .studio-root:not([data-ui="mobile"]) .ws-sidebar-resizer {
    display: block;
    width: 5px;
    flex-shrink: 0;
    cursor: col-resize;
    touch-action: none;
    user-select: none;
    outline: none;
    position: relative;
    z-index: 12;
    background: linear-gradient(var(--border), var(--border)) center / 1px 100% no-repeat;
    transition: background-color 0.12s ease;
  }
  .studio-root:not([data-ui="mobile"]) .ws-sidebar-resizer:hover,
  .studio-root:not([data-ui="mobile"]) .ws-sidebar-resizer:focus-visible,
  .studio-root:not([data-ui="mobile"]) .ws-sidebar-resizer.dragging {
    background: linear-gradient(var(--accent), var(--accent)) center / 2px 100% no-repeat;
  }
  .studio-root:not([data-ui="mobile"]) .ws-sidebar.is-collapsed + .ws-sidebar-resizer,
  .studio-root:not([data-ui="mobile"]) .ws-sidebar-resizer.is-hidden {
    display: none;
  }
  .studio-root.is-resizing-sidebar {
    cursor: col-resize !important;
    user-select: none !important;
  }
  .studio-root.is-resizing-sidebar .workspace-panes,
  .studio-root.is-resizing-sidebar .ws-sidebar {
    pointer-events: none;
    user-select: none;
  }
  .studio-root:not([data-ui="mobile"]) .pane-left {
    min-width: 220px;
  }
  .studio-root:not([data-ui="mobile"]) .pane-right {
    min-width: 240px;
  }
  .studio-root:not([data-ui="mobile"])[data-layout="code"] .pane-left,
  .studio-root:not([data-ui="mobile"])[data-layout="visual"] .pane-right {
    min-width: 0;
  }
}

.studio-root[data-ui="mobile"] .ws-sidebar-resizer {
  display: none !important;
}

/* ===== MACHINE POPOVER CUSTOM IMPORT BAR ===== */
.machine-popover-foot {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.machine-popover-hints {
  display: flex;
  align-items: center;
  gap: 10px;
}
.machine-popover-custom-actions {
  display: flex;
  align-items: center;
  gap: 6px;
}
.machine-custom-btn {
  height: 22px;
  padding: 0 8px;
  font-size: 11px;
  font-weight: 500;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border-strong);
  background: var(--bg-elevated);
  color: var(--text-primary);
  cursor: pointer;
}
.machine-custom-btn:hover {
  border-color: var(--hover-border);
  background: var(--bg-hover);
}
.machine-custom-clear {
  height: 22px;
  padding: 0 6px;
  font-size: 11px;
  border: none;
  background: transparent;
  color: var(--text-muted);
  cursor: pointer;
}
.machine-custom-clear:hover {
  color: var(--red);
}

/* ===== VERIFY NC EXTERNAL G-CODE MODAL ===== */
.verify-nc-backdrop {
  position: fixed;
  inset: 0;
  z-index: 9200;
  background: rgba(0, 0, 0, 0.62);
  display: flex;
  align-items: center;
  justify-content: center;
  padding: 18px;
}
.verify-nc-backdrop[hidden] {
  display: none !important;
}
.verify-nc-modal {
  width: min(920px, 100%);
  max-height: min(88vh, 860px);
  display: flex;
  flex-direction: column;
  background: var(--bg-surface);
  color: var(--text-primary);
  border: 1px solid var(--border-strong);
  border-radius: 10px;
  box-shadow: var(--shadow);
  overflow: hidden;
}
.verify-nc-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 12px 16px;
  border-bottom: 1px solid var(--border);
  background: var(--bg-elevated);
}
.verify-nc-head h3 {
  margin: 0;
  font-size: 14px;
  font-weight: 600;
}
.verify-nc-body {
  padding: 14px 16px;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 12px;
}
.verify-nc-grid {
  display: grid;
  grid-template-columns: repeat(auto-fit, minmax(150px, 1fr));
  gap: 10px;
}
.verify-nc-field {
  display: flex;
  flex-direction: column;
  gap: 4px;
  font-size: 11px;
  color: var(--text-secondary);
}
.verify-nc-field input,
.verify-nc-field select,
.verify-nc-textarea {
  background: var(--bg-app);
  color: var(--text-primary);
  border: 1px solid var(--border-strong);
  border-radius: var(--radius-sm);
  padding: 6px 8px;
  font-size: 12px;
  font-family: inherit;
}
.verify-nc-textarea {
  font-family: var(--font-mono);
  font-size: 11.5px;
  line-height: 1.45;
  min-height: 140px;
  resize: vertical;
  width: 100%;
}
.verify-nc-textarea.is-compact {
  min-height: 68px;
}
.verify-nc-actions {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}
.verify-nc-result {
  border: 1px solid var(--border);
  border-radius: var(--radius);
  background: var(--bg-elevated);
  padding: 12px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.verify-nc-result-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 10px;
  flex-wrap: wrap;
}
.verify-nc-badge {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 9px;
  border-radius: 999px;
  font-size: 11px;
  font-weight: 600;
  letter-spacing: 0.03em;
}
.verify-nc-badge.is-pass {
  background: var(--green-bg);
  color: var(--green);
  border: 1px solid rgba(76, 194, 131, 0.35);
}
.verify-nc-badge.is-fail {
  background: var(--red-bg);
  color: var(--red);
  border: 1px solid rgba(240, 100, 90, 0.35);
}
.verify-nc-stats {
  display: flex;
  flex-wrap: wrap;
  gap: 8px;
}
.verify-nc-stat {
  font-size: 11px;
  padding: 3px 8px;
  border-radius: var(--radius-sm);
  border: 1px solid var(--border);
  background: var(--bg-surface);
  color: var(--text-secondary);
}
.verify-nc-stat strong {
  color: var(--text-primary);
  font-variant-numeric: tabular-nums;
}
.verify-nc-table-wrap {
  max-height: 220px;
  overflow: auto;
  border: 1px solid var(--border);
  border-radius: var(--radius-sm);
}
.verify-nc-table {
  width: 100%;
  border-collapse: collapse;
  font-size: 11.5px;
}
.verify-nc-table th,
.verify-nc-table td {
  text-align: left;
  padding: 6px 8px;
  border-bottom: 1px solid var(--border);
  vertical-align: top;
}
.verify-nc-table th {
  background: var(--bg-surface);
  color: var(--text-secondary);
  font-weight: 600;
  position: sticky;
  top: 0;
}
.verify-nc-error {
  padding: 8px 10px;
  border-radius: var(--radius-sm);
  background: var(--red-bg);
  color: var(--red);
  border: 1px solid rgba(240, 100, 90, 0.35);
  font-size: 12px;
}
.gcode-post-toggle.active {
  background: var(--accent-bg);
  border-color: var(--border-strong);
  color: var(--text-primary);
}
`;
