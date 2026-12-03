/**
 * ClearNC Studio Studio-Wide Drag-and-Drop Controller
 *
 * Handles dragging & dropping `.cnc` and `.step`/`.stp` files anywhere over
 * ClearNC Studio (or its host window), preventing accidental browser navigation,
 * ignoring internal text/element drags, displaying a flicker-free theme-aware
 * drop overlay, and routing dropped files to Studio's existing import flows.
 *
 * Zero external dependencies. Self-contained ES module.
 */

export const SUPPORTED_DROP_EXTENSIONS = Object.freeze(['.cnc', '.step', '.stp']);

const CNC_EXT_RE = /\.cnc$/i;
const STEP_EXT_RE = /\.(step|stp)$/i;

/**
 * Returns true if the DragEvent carries external OS files (and NOT an internal
 * text selection, editor drag, or HTML element drag).
 * @param {DragEvent} event
 * @returns {boolean}
 */
export function isFileDragEvent(event) {
  const dt = event?.dataTransfer;
  if (!dt) return false;
  try {
    const types = dt.types ? Array.from(dt.types) : [];
    return types.includes('Files');
  } catch (_e) {
    return false;
  }
}

/**
 * Partition dropped File objects into ClearNC `.cnc` programs, `.step`/`.stp`
 * 3D CAD models, and unsupported files.
 * @param {FileList | File[] | Iterable<File>} files
 * @returns {{ cncFiles: File[], stepFiles: File[], unsupportedFiles: File[] }}
 */
export function classifyDroppedFiles(files) {
  const cncFiles = [];
  const stepFiles = [];
  const unsupportedFiles = [];

  for (const file of Array.from(files || [])) {
    if (!file) continue;
    const name = String(file.name || '').trim();
    if (CNC_EXT_RE.test(name)) {
      cncFiles.push(file);
    } else if (STEP_EXT_RE.test(name)) {
      stepFiles.push(file);
    } else {
      unsupportedFiles.push(file);
    }
  }

  return { cncFiles, stepFiles, unsupportedFiles };
}

/**
 * Build a friendly, concise notice for unsupported dropped files.
 * @param {File[]} unsupportedFiles
 * @param {{ prefix?: string }} [opts]
 * @returns {string}
 */
export function formatUnsupportedNotice(unsupportedFiles, { prefix = '' } = {}) {
  const list = Array.from(unsupportedFiles || []);
  const supportedLabel = SUPPORTED_DROP_EXTENSIONS.join(', ');
  if (list.length === 0) return prefix;

  if (prefix) {
    if (list.length === 1) {
      const name = list[0]?.name || 'file';
      return `${prefix} \u00B7 Skipped unsupported "${name}" (supported: ${supportedLabel})`;
    }
    return `${prefix} \u00B7 Skipped ${list.length} unsupported files (supported: ${supportedLabel})`;
  }

  if (list.length === 1) {
    const name = list[0]?.name || 'file';
    return `Unsupported file "${name}". Supported types: ${supportedLabel}`;
  }
  return `${list.length} unsupported files skipped. Supported types: ${supportedLabel}`;
}

function buildOverlayMarkup() {
  return `
    <div class="ws-drop-frame">
      <div class="ws-drop-card">
        <div class="ws-drop-head">
          <span class="ws-drop-badge-icon" aria-hidden="true">
            <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round" stroke-linejoin="round">
              <path d="M12 16V4"/>
              <path d="M7 9l5-5 5 5"/>
              <path d="M4 16v2a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2v-2"/>
            </svg>
          </span>
          <div class="ws-drop-title">Drop files to import into ClearNC Studio</div>
        </div>

        <div class="ws-drop-targets">
          <div class="ws-drop-target is-cnc">
            <div class="ws-drop-target-icon" aria-hidden="true">
              <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.75" stroke-linecap="round" stroke-linejoin="round">
                <path d="M14 2H6a2 2 0 0 0-2 2v16a2 2 0 0 0 2 2h12a2 2 0 0 0 2-2V8z"/>
                <polyline points="14 2 14 8 20 8"/>
                <polyline points="10 13 8 15 10 17"/>
                <polyline points="14 13 16 15 14 17"/>
              </svg>
            </div>
            <div class="ws-drop-target-body">
              <div class="ws-drop-target-pills">
                <kbd class="ws-drop-ext">.cnc</kbd>
              </div>
              <div class="ws-drop-action"><span class="ws-drop-arrow" aria-hidden="true">&rarr;</span> Add to My Programs</div>
              <div class="ws-drop-target-hint">Opens in editor &amp; compiles locally</div>
            </div>
          </div>

          <div class="ws-drop-target is-step">
            <div class="ws-drop-target-icon" aria-hidden="true">
              <svg width="20" height="20" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="1.75" stroke-linecap="round" stroke-linejoin="round">
                <path d="M12 2l8.5 5v10L12 22l-8.5-5V7L12 2z"/>
                <polyline points="3.5 7 12 12 20.5 7"/>
                <line x1="12" y1="22" x2="12" y2="12"/>
              </svg>
            </div>
            <div class="ws-drop-target-body">
              <div class="ws-drop-target-pills">
                <kbd class="ws-drop-ext">.step</kbd>
                <kbd class="ws-drop-ext">.stp</kbd>
              </div>
              <div class="ws-drop-action"><span class="ws-drop-arrow" aria-hidden="true">&rarr;</span> Launch Import STEP</div>
              <div class="ws-drop-target-hint">Starts 3D CAD preview immediately</div>
            </div>
          </div>
        </div>

        <div class="ws-drop-sub">Processed 100% locally in your browser &mdash; never uploaded &middot; Esc to cancel</div>
      </div>
    </div>
  `;
}

export class ClearNCDropzone {
  /**
   * @param {object} options
   * @param {HTMLElement} options.rootEl - Studio `.studio-root` container inside Shadow DOM
   * @param {Window} [options.win=window]
   * @param {Document} [options.doc=document]
   * @param {() => boolean} [options.isEnabled]
   * @param {(files: File[], opts?: { silent?: boolean }) => Promise<Array<{ name: string }>>} [options.onDropCnc]
   * @param {(file: File) => Promise<void>} [options.onDropStep]
   * @param {(message: string, opts?: { kind?: 'info' | 'warn', durationMs?: number }) => void} [options.onNotice]
   */
  constructor({
    rootEl,
    win = window,
    doc = document,
    isEnabled = () => true,
    onDropCnc = null,
    onDropStep = null,
    onNotice = null,
  } = {}) {
    if (!rootEl) {
      throw new Error('ClearNCDropzone requires a rootEl');
    }
    this._rootEl = rootEl;
    this._win = win;
    this._doc = doc;
    this._isEnabled = typeof isEnabled === 'function' ? isEnabled : () => true;
    this._onDropCnc = onDropCnc;
    this._onDropStep = onDropStep;
    this._onNotice = onNotice;

    this._dragDepth = 0;
    this._active = false;
    this._destroyed = false;
    this._handledEvents = new WeakSet();
    this._overlayEl = null;

    this._boundDragEnter = (e) => this._handleDragEnter(e);
    this._boundDragOver = (e) => this._handleDragOver(e);
    this._boundDragLeave = (e) => this._handleDragLeave(e);
    this._boundDrop = (e) => this._handleDrop(e);
    this._boundReset = () => this._reset();
    this._boundKeyDown = (e) => {
      if (e.key === 'Escape' && this._active) {
        this._reset();
      }
    };
    this._boundVisibilityChange = () => {
      if (this._doc?.visibilityState === 'hidden') {
        this._reset();
      }
    };

    this._mountOverlay();
    this._attachListeners();
  }

  get isActive() {
    return this._active;
  }

  get overlayEl() {
    return this._overlayEl;
  }

  _mountOverlay() {
    this._rootEl.querySelector('[data-el="ws-drop-overlay"]')?.remove();
    const el = this._doc.createElement('div');
    el.className = 'ws-drop-overlay';
    el.setAttribute('data-el', 'ws-drop-overlay');
    el.setAttribute('aria-hidden', 'true');
    el.innerHTML = buildOverlayMarkup();
    this._rootEl.appendChild(el);
    this._overlayEl = el;
  }

  _attachListeners() {
    // Attach to BOTH Studio root and window so drops anywhere on the page or
    // inside Shadow DOM are captured and never trigger browser file navigation.
    // WeakSet deduplication ensures composed bubbling events are processed once.
    for (const target of [this._rootEl, this._win]) {
      if (!target) continue;
      target.addEventListener('dragenter', this._boundDragEnter);
      target.addEventListener('dragover', this._boundDragOver);
      target.addEventListener('dragleave', this._boundDragLeave);
      target.addEventListener('drop', this._boundDrop);
    }
    this._win?.addEventListener('dragend', this._boundReset);
    this._win?.addEventListener('blur', this._boundReset);
    this._doc?.addEventListener('keydown', this._boundKeyDown);
    this._doc?.addEventListener('visibilitychange', this._boundVisibilityChange);
  }

  _setActive(active) {
    const next = Boolean(active);
    if (this._active === next) return;
    this._active = next;
    this._rootEl.classList.toggle('is-dragover', next);
    if (this._overlayEl) {
      this._overlayEl.setAttribute('aria-hidden', next ? 'false' : 'true');
    }
  }

  _reset() {
    this._dragDepth = 0;
    this._setActive(false);
  }

  _handleDragEnter(e) {
    if (this._destroyed) return;
    if (!isFileDragEvent(e)) return;
    e.preventDefault();

    if (this._handledEvents.has(e)) return;
    this._handledEvents.add(e);

    if (!this._isEnabled()) return;
    this._dragDepth += 1;
    this._setActive(true);
  }

  _handleDragOver(e) {
    if (this._destroyed) return;
    if (!isFileDragEvent(e)) return;
    e.preventDefault();

    const enabled = this._isEnabled();
    if (e.dataTransfer) {
      try {
        e.dataTransfer.dropEffect = enabled ? 'copy' : 'none';
      } catch (_err) { /* read-only in some environments */ }
    }

    if (this._handledEvents.has(e)) return;
    this._handledEvents.add(e);

    if (!enabled) {
      this._reset();
      return;
    }
    if (this._dragDepth === 0) {
      this._dragDepth = 1;
    }
    this._setActive(true);
  }

  _handleDragLeave(e) {
    if (this._destroyed) return;
    if (!isFileDragEvent(e)) return;

    if (this._handledEvents.has(e)) return;
    this._handledEvents.add(e);

    if (!this._active && this._dragDepth === 0) return;

    // If a real OS drag exits the browser viewport completely, reset immediately
    // so mismatched enter/leave counts can never leave the overlay stuck.
    if (
      e.isTrusted &&
      !e.relatedTarget &&
      (e.clientX <= 0 ||
        e.clientY <= 0 ||
        e.clientX >= (this._win?.innerWidth || 0) ||
        e.clientY >= (this._win?.innerHeight || 0))
    ) {
      this._reset();
      return;
    }

    this._dragDepth = Math.max(0, this._dragDepth - 1);
    if (this._dragDepth === 0) {
      this._setActive(false);
    }
  }

  async _handleDrop(e) {
    if (this._destroyed) return;
    const files = Array.from(e?.dataTransfer?.files || []);
    const hasFileDrag = isFileDragEvent(e) || files.length > 0;
    if (!hasFileDrag) {
      this._reset();
      return;
    }

    // Always block default browser navigation on file drop.
    e.preventDefault();

    if (this._handledEvents.has(e)) return;
    this._handledEvents.add(e);

    this._reset();

    if (!this._isEnabled() || files.length === 0) return;

    const { cncFiles, stepFiles, unsupportedFiles } = classifyDroppedFiles(files);
    const hasCnc = cncFiles.length > 0;
    const hasStep = stepFiles.length > 0;
    const hasUnsupported = unsupportedFiles.length > 0;

    let importedCnc = [];
    if (hasCnc && this._onDropCnc) {
      const res = await this._onDropCnc(cncFiles, { silent: true });
      if (Array.isArray(res)) importedCnc = res;
    }

    const primaryStep = hasStep ? stepFiles[0] : null;
    if (primaryStep && this._onDropStep) {
      await this._onDropStep(primaryStep);
    }

    // Emit one clear, non-blocking toast summarizing the drop outcome.
    const parts = [];
    if (importedCnc.length === 1) {
      parts.push(`Imported "${importedCnc[0].name}" into My Programs`);
    } else if (importedCnc.length > 1) {
      parts.push(`Imported ${importedCnc.length} .cnc files into My Programs`);
    } else if (hasCnc && !importedCnc.length) {
      parts.push(`Could not import dropped .cnc file${cncFiles.length === 1 ? '' : 's'}`);
    }

    if (primaryStep) {
      const extraStepNote = stepFiles.length > 1 ? ' (1 STEP file at a time)' : '';
      parts.push(`Opened "${primaryStep.name}" in Import STEP${extraStepNote}`);
    }

    const summaryPrefix = parts.join(' \u00B7 ');
    if (hasUnsupported) {
      this._onNotice?.(formatUnsupportedNotice(unsupportedFiles, { prefix: summaryPrefix }), {
        kind: 'warn',
      });
    } else if (summaryPrefix) {
      this._onNotice?.(summaryPrefix, { kind: 'info' });
    }
  }

  destroy() {
    if (this._destroyed) return;
    this._destroyed = true;
    this._reset();

    for (const target of [this._rootEl, this._win]) {
      if (!target) continue;
      target.removeEventListener('dragenter', this._boundDragEnter);
      target.removeEventListener('dragover', this._boundDragOver);
      target.removeEventListener('dragleave', this._boundDragLeave);
      target.removeEventListener('drop', this._boundDrop);
    }
    this._win?.removeEventListener('dragend', this._boundReset);
    this._win?.removeEventListener('blur', this._boundReset);
    this._doc?.removeEventListener('keydown', this._boundKeyDown);
    this._doc?.removeEventListener('visibilitychange', this._boundVisibilityChange);

    this._overlayEl?.remove();
    this._overlayEl = null;
  }
}
