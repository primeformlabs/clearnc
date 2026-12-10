/**
 * ClearNC Studio — Mobile UI Detection, Overrides & Helpers
 * Pure ES module (zero DOM hard dependencies; safe to import in Node unit tests).
 */

export const STUDIO_UI_MODE_STORAGE_KEY = 'clearnc-studio-ui-mode';

export const MOBILE_TABS = Object.freeze(['files', '3d', 'code', 'gcode', 'more']);

export const MOBILE_SUBSHEETS = Object.freeze(['timeline', 'health', 'diagnostics']);

export const MOBILE_SUBSHEET_TITLES = Object.freeze({
  timeline: 'Steps Timeline & Cycle Time',
  health: 'Spindle Load & Process Health',
  diagnostics: 'Diagnostics & Safety Certification',
});

/**
 * CNC quick-symbol strip buttons shown in the Mobile Code Toolbar.
 * Each item inserts cleanly at the active editor caret/selection.
 */
export const CNC_QUICK_SYMBOLS = Object.freeze([
  { label: '{', insert: '{', title: 'Open block {' },
  { label: '}', insert: '}', title: 'Close block }' },
  { label: ':', insert: ': ', title: 'Colon key separator' },
  { label: 'mm', insert: 'mm', title: 'Millimeters unit' },
  { label: 'rpm', insert: 'rpm', title: 'Spindle speed unit' },
  { label: 'mm/min', insert: 'mm/min', title: 'Feed rate unit' },
  { label: 'deg', insert: 'deg', title: 'Angle degrees unit' },
  { label: 'z_top:', insert: 'z_top: ', title: 'Insert z_top parameter' },
  { label: 'z_bottom:', insert: 'z_bottom: ', title: 'Insert z_bottom parameter' },
  { label: 'step_down:', insert: 'step_down: ', title: 'Insert step_down parameter' },
  { label: 'feed:', insert: 'feed: ', title: 'Insert feed parameter' },
]);

/**
 * Normalize an explicit UI mode value to 'mobile' | 'desktop' | null.
 */
export function normalizeUiModeValue(value) {
  if (typeof value !== 'string') return null;
  const v = value.trim().toLowerCase();
  if (v === 'mobile' || v === 'desktop') return v;
  return null;
}

/**
 * Extract UI override from a URL query string (?ui=mobile|desktop or ?view=mobile|desktop).
 * `?ui=` takes precedence over `?view=`.
 */
export function readQueryUiParam(searchStr) {
  if (!searchStr || typeof searchStr !== 'string') return null;
  try {
    const raw = searchStr.startsWith('?') ? searchStr.slice(1) : searchStr;
    const params = new URLSearchParams(raw);
    const uiVal = normalizeUiModeValue(params.get('ui'));
    if (uiVal) return uiVal;
    const viewVal = normalizeUiModeValue(params.get('view'));
    if (viewVal) return viewVal;
  } catch (_e) {
    /* ignore malformed query string */
  }
  return null;
}

/**
 * Pure auto-detection predicate for narrow or coarse-pointer touch screens.
 */
export function isAutoMobileViewport({ width, coarsePointer = false } = {}) {
  const w = Number(width);
  if (!Number.isFinite(w) || w <= 0) return false;
  return w <= 860 || (Boolean(coarsePointer) && w <= 920);
}

/**
 * Resolve the effective Studio UI mode ('mobile' | 'desktop').
 *
 * Precedence:
 *  1. `queryParam` (?ui=mobile|desktop / ?view=mobile|desktop)
 *  2. `storedOverride` (localStorage 'clearnc-studio-ui-mode': 'mobile' | 'desktop')
 *  3. Auto viewport detection: `width <= 860 || (coarsePointer && width <= 920)` -> 'mobile', else 'desktop'
 */
export function resolveStudioUiMode({
  width,
  coarsePointer = false,
  storedOverride = null,
  queryParam = null,
} = {}) {
  const q = normalizeUiModeValue(queryParam);
  if (q) return q;

  const s = normalizeUiModeValue(storedOverride);
  if (s) return s;

  return isAutoMobileViewport({ width, coarsePointer }) ? 'mobile' : 'desktop';
}

/**
 * Whether to show the floating bottom-right "Mobile View" return pill:
 * true ONLY when effective mode is 'desktop' on a viewport that auto-detects as 'mobile'.
 */
export function shouldShowReturnToMobilePill({ uiMode, width, coarsePointer = false } = {}) {
  return normalizeUiModeValue(uiMode) === 'desktop' && isAutoMobileViewport({ width, coarsePointer });
}

/**
 * Safely read persisted UI override ('mobile' | 'desktop' | null) from storage.
 */
export function readStoredUiOverride(storage = globalThis?.localStorage) {
  try {
    if (!storage || typeof storage.getItem !== 'function') return null;
    return normalizeUiModeValue(storage.getItem(STUDIO_UI_MODE_STORAGE_KEY));
  } catch (_e) {
    return null;
  }
}

/**
 * Persist a UI mode override ('mobile' | 'desktop') or clear it ('auto' | null).
 * Returns the applied setting: 'mobile' | 'desktop' | 'auto'.
 */
export function setStudioUiOverride(mode, storage = globalThis?.localStorage) {
  const normalized = normalizeUiModeValue(mode);
  try {
    if (storage) {
      if (normalized && typeof storage.setItem === 'function') {
        storage.setItem(STUDIO_UI_MODE_STORAGE_KEY, normalized);
      } else if (typeof storage.removeItem === 'function') {
        storage.removeItem(STUDIO_UI_MODE_STORAGE_KEY);
      }
    }
  } catch (_e) {
    /* ignore storage quota / privacy errors */
  }
  return normalized || 'auto';
}

/**
 * Detect current browser UI mode using window dimensions, pointer media query,
 * URL query param, and localStorage override.
 */
export function detectCurrentStudioUiMode({
  win = globalThis?.window,
  storage = globalThis?.localStorage,
} = {}) {
  const width = Number(win?.innerWidth) || 1280;
  let coarsePointer = false;
  try {
    coarsePointer = Boolean(win?.matchMedia?.('(pointer: coarse)')?.matches);
  } catch (_e) {
    coarsePointer = false;
  }
  const queryParam = readQueryUiParam(win?.location?.search || '');
  const storedOverride = readStoredUiOverride(storage);
  const mode = resolveStudioUiMode({ width, coarsePointer, storedOverride, queryParam });
  const autoMode = isAutoMobileViewport({ width, coarsePointer }) ? 'mobile' : 'desktop';
  const showReturnToMobilePill = shouldShowReturnToMobilePill({ uiMode: mode, width, coarsePointer });
  return {
    mode,
    autoMode,
    width,
    coarsePointer,
    queryParam,
    storedOverride,
    showReturnToMobilePill,
  };
}

/**
 * Validate and normalize a mobile tab identifier.
 */
export function normalizeMobileTab(tab, fallback = '3d') {
  if (typeof tab === 'string') {
    const v = tab.trim().toLowerCase();
    if (MOBILE_TABS.includes(v)) return v;
  }
  return MOBILE_TABS.includes(fallback) ? fallback : '3d';
}

/**
 * Validate and normalize a mobile subsheet identifier ('timeline' | 'health' | 'diagnostics' | null).
 */
export function normalizeMobileSubsheet(sheet) {
  if (typeof sheet === 'string') {
    const v = sheet.trim().toLowerCase();
    if (MOBILE_SUBSHEETS.includes(v)) return v;
  }
  return null;
}

/**
 * Pure helper: insert a CNC quick-symbol snippet into `source` at `[selectionStart, selectionEnd]`.
 * Clamps invalid indices safely and returns the updated text and collapsed caret position.
 */
export function insertQuickSymbolAtSelection(source, selectionStart, selectionEnd, symbol) {
  const text = String(source ?? '');
  const ins = String(symbol ?? '');
  const len = text.length;
  const rawStart = Number.isFinite(Number(selectionStart)) ? Math.trunc(Number(selectionStart)) : len;
  const rawEnd = Number.isFinite(Number(selectionEnd)) ? Math.trunc(Number(selectionEnd)) : rawStart;
  const start = Math.max(0, Math.min(len, rawStart));
  const end = Math.max(start, Math.min(len, rawEnd));

  const value = text.slice(0, start) + ins + text.slice(end);
  const cursor = start + ins.length;
  return {
    value,
    selectionStart: cursor,
    selectionEnd: cursor,
  };
}

/**
 * Pick default simulation resolution for mobile vs desktop startup when user hasn't explicitly chosen one.
 * Mobile defaults to 'standard' for memory safety on iOS Safari & Android Chrome.
 */
export function resolveDefaultSimulationResolution(uiMode, userChosenResolution = null) {
  if (userChosenResolution && ['fast', 'standard', 'high', 'ultra'].includes(userChosenResolution)) {
    return userChosenResolution;
  }
  return normalizeUiModeValue(uiMode) === 'mobile' ? 'standard' : 'high';
}
