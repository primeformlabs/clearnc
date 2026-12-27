/**
 * ClearNC Studio Local-First Workspace Storage
 *
 * 100% browser-local storage for user `.cnc` programs and lightweight metadata.
 * NEVER stores compiled G-code (`.nc`, `.mpf`, `.min`, `.h`, `.ngc`).
 *
 * Storage layers:
 *   1. IndexedDB (`clearnc_studio_v1` with `files` and `state` object stores)
 *   2. Automatic localStorage fallback (private / sandboxed browsing)
 *   3. In-memory fallback (headless / restricted environments)
 *
 * Optional Chrome/Edge File System Access API (`window.showDirectoryPicker`)
 * support for syncing `.cnc` files directly with a user-selected local folder.
 *
 * Zero external dependencies. Self-contained ES module.
 */

import {
  createInternalShopM80MillCrib,
  createDefaultToolCribs,
  createDefaultSetupPresets,
  sanitizeToolCrib,
  sanitizeSetupPresets,
} from './clearnc-tooling.js?v=0.29.45';

export const WORKSPACE_DB_NAME = 'clearnc_studio_v1';
export const WORKSPACE_DB_VERSION = 2;
export const WORKSPACE_BACKUP_SCHEMA = 'clearnc-workspace-v1';
export const STEP_PROVIDER_STORAGE_KEY = 'clearnc-step-provider-config';
export const FILES_PANEL_WIDTH_STORAGE_KEY = 'clearnc_files_panel_width';
export const FILES_PANEL_MIN_WIDTH = 200;
export const FILES_PANEL_MAX_WIDTH = 520;
export const FILES_PANEL_MAX_VIEWPORT_RATIO = 0.45;
export const FILES_PANEL_DESKTOP_MIN_VIEWPORT = 861;
export const FILES_PANEL_DEFAULT_WIDTH = 248;
export const FILES_PANEL_DEFAULT_TEAM_WIDTH = 284;

/**
 * Return the default Files sidebar width (px) for the active workspace mode.
 * @param {boolean} [teamMode=false]
 * @returns {number}
 */
export function getDefaultFilesPanelWidth(teamMode = false) {
  return teamMode ? FILES_PANEL_DEFAULT_TEAM_WIDTH : FILES_PANEL_DEFAULT_WIDTH;
}

/**
 * Compute the effective maximum Files sidebar width (px) for a given viewport width,
 * capping both at `FILES_PANEL_MAX_WIDTH` (520px) and `<= 45%` of viewport width.
 * @param {number} viewportWidth
 * @param {{ minWidth?: number, maxWidth?: number, maxViewportRatio?: number }} [options]
 * @returns {number}
 */
export function getFilesPanelMaxWidth(viewportWidth, options = {}) {
  const minWidth = Number.isFinite(Number(options.minWidth))
    ? Number(options.minWidth)
    : FILES_PANEL_MIN_WIDTH;
  const maxWidth = Number.isFinite(Number(options.maxWidth))
    ? Number(options.maxWidth)
    : FILES_PANEL_MAX_WIDTH;
  const ratio = Number.isFinite(Number(options.maxViewportRatio))
    ? Number(options.maxViewportRatio)
    : FILES_PANEL_MAX_VIEWPORT_RATIO;

  const vw = Number(viewportWidth);
  if (Number.isFinite(vw) && vw > 0) {
    const viewportCap = Math.floor(vw * ratio);
    return Math.max(minWidth, Math.min(maxWidth, viewportCap));
  }
  return Math.max(minWidth, maxWidth);
}

/**
 * Clamp a candidate Files sidebar width (px) into `[minWidth, effectiveMax]`.
 * Returns `null` when `rawWidth` is empty or non-numeric.
 * @param {number|string|null|undefined} rawWidth
 * @param {number} [viewportWidth]
 * @param {{ minWidth?: number, maxWidth?: number, maxViewportRatio?: number }} [options]
 * @returns {number|null}
 */
export function clampFilesPanelWidth(rawWidth, viewportWidth, options = {}) {
  if (rawWidth === null || rawWidth === undefined || rawWidth === '') return null;
  const numeric = Number(rawWidth);
  if (!Number.isFinite(numeric)) return null;
  const minWidth = Number.isFinite(Number(options.minWidth))
    ? Number(options.minWidth)
    : FILES_PANEL_MIN_WIDTH;
  const effectiveMax = getFilesPanelMaxWidth(viewportWidth, options);
  return Math.round(Math.max(minWidth, Math.min(effectiveMax, numeric)));
}

/**
 * Determine whether horizontal resizing of the Files sidebar is active (desktop only).
 * Mobile UI mode and narrow overlay drawers (`<= 860px`) remain untouched.
 * @param {{ viewportWidth: number, uiMode?: string, sidebarOpen?: boolean }} [params]
 * @returns {boolean}
 */
export function isFilesPanelResizable({ viewportWidth, uiMode = 'desktop', sidebarOpen = true } = {}) {
  const vw = Number(viewportWidth);
  return (
    Boolean(sidebarOpen) &&
    uiMode !== 'mobile' &&
    Number.isFinite(vw) &&
    vw >= FILES_PANEL_DESKTOP_MIN_VIEWPORT
  );
}

function getDefaultStorage() {
  try {
    return typeof localStorage !== 'undefined' ? localStorage : null;
  } catch (_e) {
    return null;
  }
}

/**
 * Read persisted Files sidebar width from storage (clamped to absolute bounds).
 * Returns `null` when unset or invalid so CSS defaults apply.
 * @param {Storage|null} [storage]
 * @returns {number|null}
 */
export function readSavedFilesPanelWidth(storage = getDefaultStorage()) {
  if (!storage || typeof storage.getItem !== 'function') return null;
  try {
    const raw = storage.getItem(FILES_PANEL_WIDTH_STORAGE_KEY);
    if (raw === null || raw === undefined || String(raw).trim() === '') return null;
    const num = Number(raw);
    if (!Number.isFinite(num) || num <= 0) return null;
    return clampFilesPanelWidth(num, null);
  } catch (_e) {
    return null;
  }
}

/**
 * Persist a custom Files sidebar width to storage, or clear it when `null`/`undefined`.
 * @param {number|null|undefined} width
 * @param {Storage|null} [storage]
 * @returns {number|null}
 */
export function saveFilesPanelWidth(width, storage = getDefaultStorage()) {
  if (width === null || width === undefined) {
    clearSavedFilesPanelWidth(storage);
    return null;
  }
  const clamped = clampFilesPanelWidth(width, null);
  if (clamped === null) return null;
  if (storage && typeof storage.setItem === 'function') {
    try {
      storage.setItem(FILES_PANEL_WIDTH_STORAGE_KEY, String(clamped));
    } catch (_e) { /* storage disabled or quota exceeded */ }
  }
  return clamped;
}

/**
 * Remove any persisted Files sidebar width so the default CSS width is restored.
 * @param {Storage|null} [storage]
 */
export function clearSavedFilesPanelWidth(storage = getDefaultStorage()) {
  if (!storage || typeof storage.removeItem !== 'function') return;
  try {
    storage.removeItem(FILES_PANEL_WIDTH_STORAGE_KEY);
  } catch (_e) { /* storage disabled */ }
}

/**
 * Resolve the effective desktop custom width (px) to apply to `.ws-sidebar`,
 * or `null` when default / mobile responsive width should govern.
 * @param {{ savedWidth: number|null|undefined, viewportWidth: number, uiMode?: string }} [params]
 * @returns {number|null}
 */
export function resolveEffectiveFilesPanelWidth({
  savedWidth = null,
  viewportWidth,
  uiMode = 'desktop',
} = {}) {
  if (!isFilesPanelResizable({ viewportWidth, uiMode, sidebarOpen: true })) {
    return null;
  }
  if (savedWidth === null || savedWidth === undefined) return null;
  return clampFilesPanelWidth(savedWidth, viewportWidth);
}
export const DESIGN2CNC_REPO_URL = 'https://github.com/primeformlabs/design2cnc';
export const DESIGN2CNC_SITE_URL = 'https://design2order.in';
export const DEFAULT_STEP_PROVIDER_MANIFEST_URL =
  'https://cdn.primeform.in/step-provider/latest/version.json';
export const DEFAULT_STEP_PROVIDER_URL =
  'https://cdn.primeform.in/step-provider/latest/clearnc-step-provider.wasm';
const LEGACY_PINNED_STEP_PROVIDER_URLS = new Set([
  'https://cdn.primeform.in/step-provider/v0.2.0/clearnc-step-provider.wasm',
]);

const VALID_FLAVORS = new Set(['mill_3axis', 'mill_5axis', 'lathe', 'mill_turn']);
const VALID_PICKUP_MODES = new Set(['manual', 'guided_macro', 'probe']);

/**
 * Strip comments from ClearNC source (preserving line structure) for quick metadata parsing.
 */
function stripComments(source) {
  return String(source || '')
    .replace(/\/\*[\s\S]*?\*\//g, (m) => m.replace(/[^\n]/g, ' '))
    .replace(/\/\/[^\n]*/g, '');
}

/**
 * Infer ClearNC flavor, program name, and material from `.cnc` source text.
 * @param {string} source
 * @returns {{ flavor: string, programName: string|null, material: string|null }}
 */
export function inferCncMetadata(source) {
  const text = String(source || '');
  const stripped = stripComments(text);

  const progMatch = stripped.match(/\bprogram\s+"([^"]+)"/);
  const programName = progMatch ? progMatch[1].trim() : null;

  const matMatch = stripped.match(/\bmaterial\s*:\s*"([^"]+)"/);
  const material = matMatch ? matMatch[1].trim() : null;

  let flavor = null;
  const flavorMatch = stripped.match(/\bflavor\s*:\s*(lathe|mill_3axis|mill_5axis|mill_turn)\b/);
  if (flavorMatch && VALID_FLAVORS.has(flavorMatch[1])) {
    flavor = flavorMatch[1];
  } else {
    // Heuristic fallback if flavor declaration is incomplete/missing
    if (/\b(integrex_mill_turn_bc|mill_turn_bc|part_transfer|sub_spindle)\b/.test(stripped)) {
      flavor = 'mill_turn';
    } else if (/\b(work_plane|trunnion_ac|trunnion_bc|head_table_bc|sampled_5axis|rtcp)\b/.test(stripped)) {
      flavor = 'mill_5axis';
    } else if (/\b(turn_rough|turn_finish|bore_rough|part_off|round_bar|hex_bar)\b/.test(stripped)) {
      flavor = 'lathe';
    } else {
      flavor = 'mill_3axis';
    }
  }

  return { flavor, programName, material };
}

/**
 * Sanitize and normalize a `.cnc` filename.
 * Ensures a safe basename ending in `.cnc`.
 * @param {string} rawName
 * @param {string} [fallback='untitled.cnc']
 * @returns {string}
 */
export function normalizeCncFileName(rawName, fallback = 'untitled.cnc') {
  const base = String(rawName || '')
    .trim()
    .replace(/^.*[\\/]/, '') // strip any directory segments
    .replace(/[<>:"/\\|?*\x00-\x1f]/g, '_')
    .replace(/\s+/g, ' ')
    .trim();

  if (!base) return fallback;

  // Strip trailing dots/spaces (Windows-safe)
  const trimmed = base.replace(/[. ]+$/, '');
  if (!trimmed) return fallback;

  if (/\.cnc$/i.test(trimmed)) {
    const stem = trimmed.slice(0, -4).trim();
    return stem ? `${stem}.cnc` : fallback;
  }
  return `${trimmed}.cnc`;
}

/**
 * Parse an imported `.cnc` file and infer its clean filename, flavor, and program metadata.
 * @param {string} filename
 * @param {string} text
 * @returns {{ name: string, source: string, flavor: string, programName: string|null, material: string|null }}
 */
export function parseImportedCncFile(filename, text) {
  const normalizedSource = String(text ?? '').replace(/\r\n?/g, '\n');
  const meta = inferCncMetadata(normalizedSource);
  const fallbackName = meta.programName
    ? normalizeCncFileName(meta.programName)
    : 'imported.cnc';
  const name = filename ? normalizeCncFileName(filename, fallbackName) : fallbackName;

  return {
    name,
    source: normalizedSource,
    flavor: meta.flavor,
    programName: meta.programName,
    material: meta.material,
  };
}

/**
 * Trigger a browser text file download cleanly.
 * Safe no-op in non-DOM environments.
 * @param {string} filename
 * @param {string} content
 * @param {string} [mime='text/plain;charset=utf-8']
 * @returns {boolean}
 */
export function downloadTextFile(filename, content, mime = 'text/plain;charset=utf-8') {
  if (typeof document === 'undefined' || typeof Blob === 'undefined' || typeof URL === 'undefined') {
    return false;
  }
  const blob = new Blob([String(content ?? '')], { type: mime });
  const url = URL.createObjectURL(blob);
  const a = document.createElement('a');
  a.href = url;
  a.download = filename || 'download.txt';
  a.style.display = 'none';
  document.body.appendChild(a);
  a.click();
  a.remove();
  // Defer revocation slightly so Safari/Firefox finish starting the download
  setTimeout(() => {
    try {
      URL.revokeObjectURL(url);
    } catch (_e) { /* ignore */ }
  }, 100);
  return true;
}

/**
 * Generate a compact, collision-resistant local file ID.
 */
function generateFileId() {
  if (typeof crypto !== 'undefined' && typeof crypto.randomUUID === 'function') {
    return `cnc_${crypto.randomUUID().replace(/-/g, '').slice(0, 16)}`;
  }
  const ts = Date.now().toString(36);
  const rand = Math.random().toString(36).slice(2, 10);
  return `cnc_${ts}_${rand}`;
}

/**
 * Whitelist and sanitize a file record so ONLY `.cnc` source + lightweight metadata are persisted.
 * Strictly strips any compiled G-code or unexpected large blobs.
 */
function sanitizeFileRecord(raw, now = Date.now()) {
  const source = String(raw?.source ?? '').replace(/\r\n?/g, '\n');
  const inferred = inferCncMetadata(source);
  const flavor = VALID_FLAVORS.has(raw?.flavor) ? raw.flavor : inferred.flavor;
  const pickupMode = VALID_PICKUP_MODES.has(raw?.pickupMode) ? raw.pickupMode : 'manual';
  const optimize = raw?.optimize === undefined ? true : Boolean(raw.optimize);
  const createdAt = Number.isFinite(Number(raw?.createdAt)) ? Number(raw.createdAt) : now;
  const updatedAt = Number.isFinite(Number(raw?.updatedAt)) ? Number(raw.updatedAt) : createdAt;

  const rec = {
    id: typeof raw?.id === 'string' && raw.id.trim() ? raw.id.trim() : generateFileId(),
    name: normalizeCncFileName(raw?.name || inferred.programName || 'untitled.cnc'),
    source,
    flavor,
    controller: typeof raw?.controller === 'string' ? raw.controller : '',
    pickupMode,
    optimize,
    createdAt,
    updatedAt,
  };

  if (typeof raw?.folderHandleName === 'string' && raw.folderHandleName.trim()) {
    rec.folderHandleName = raw.folderHandleName.trim();
  }

  return rec;
}

function cloneFile(rec) {
  return rec ? { ...rec } : null;
}

/* ============================================================================
 * Storage Adapters (IndexedDB -> localStorage -> in-memory fallback)
 * ========================================================================== */

class IndexedDBAdapter {
  constructor(dbName = WORKSPACE_DB_NAME) {
    this.dbName = dbName;
    this.db = null;
    this.kind = 'indexeddb';
  }

  static isAvailable() {
    return typeof indexedDB !== 'undefined' && indexedDB !== null;
  }

  async open() {
    if (!IndexedDBAdapter.isAvailable()) {
      throw new Error('IndexedDB is unavailable');
    }
    if (this.db) return this.db;

    this.db = await new Promise((resolve, reject) => {
      let req;
      try {
        req = indexedDB.open(this.dbName, WORKSPACE_DB_VERSION);
      } catch (err) {
        reject(err);
        return;
      }
      req.onupgradeneeded = (event) => {
        const db = event.target.result;
        if (!db.objectStoreNames.contains('files')) {
          db.createObjectStore('files', { keyPath: 'id' });
        }
        if (!db.objectStoreNames.contains('state')) {
          db.createObjectStore('state', { keyPath: 'key' });
        }
        if (!db.objectStoreNames.contains('tool_cribs')) {
          db.createObjectStore('tool_cribs', { keyPath: 'id' });
        }
        if (!db.objectStoreNames.contains('provider_blobs')) {
          db.createObjectStore('provider_blobs', { keyPath: 'key' });
        }
      };
      req.onsuccess = () => resolve(req.result);
      req.onerror = () => reject(req.error || new Error('Failed to open IndexedDB'));
      req.onblocked = () => reject(new Error('IndexedDB open blocked'));
    });

    // Verify we can actually read (catches Firefox private-mode IDB errors early)
    await this.getAllFiles();
    return this.db;
  }

  _tx(storeName, mode = 'readonly') {
    const tx = this.db.transaction(storeName, mode);
    return { tx, store: tx.objectStore(storeName) };
  }

  async getAllFiles() {
    return new Promise((resolve, reject) => {
      const { store } = this._tx('files', 'readonly');
      const req = store.getAll();
      req.onsuccess = () => resolve(Array.isArray(req.result) ? req.result : []);
      req.onerror = () => reject(req.error);
    });
  }

  async putFile(record) {
    return new Promise((resolve, reject) => {
      const { tx, store } = this._tx('files', 'readwrite');
      store.put(record);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
      tx.onabort = () => reject(tx.error || new Error('IndexedDB transaction aborted'));
    });
  }

  async deleteFile(id) {
    return new Promise((resolve, reject) => {
      const { tx, store } = this._tx('files', 'readwrite');
      store.delete(id);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
      tx.onabort = () => reject(tx.error || new Error('IndexedDB transaction aborted'));
    });
  }

  async getState(key) {
    return new Promise((resolve, reject) => {
      const { store } = this._tx('state', 'readonly');
      const req = store.get(key);
      req.onsuccess = () => resolve(req.result ? req.result.value : undefined);
      req.onerror = () => reject(req.error);
    });
  }

  async putState(key, value) {
    return new Promise((resolve, reject) => {
      const { tx, store } = this._tx('state', 'readwrite');
      store.put({ key, value });
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
      tx.onabort = () => reject(tx.error || new Error('IndexedDB transaction aborted'));
    });
  }

  async getAllToolCribs() {
    if (!this.db.objectStoreNames.contains('tool_cribs')) return [];
    return new Promise((resolve, reject) => {
      const { store } = this._tx('tool_cribs', 'readonly');
      const req = store.getAll();
      req.onsuccess = () => resolve(Array.isArray(req.result) ? req.result : []);
      req.onerror = () => reject(req.error);
    });
  }

  async putToolCrib(record) {
    if (!this.db.objectStoreNames.contains('tool_cribs')) return;
    return new Promise((resolve, reject) => {
      const { tx, store } = this._tx('tool_cribs', 'readwrite');
      store.put(record);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
      tx.onabort = () => reject(tx.error || new Error('IndexedDB transaction aborted'));
    });
  }

  async deleteToolCrib(id) {
    if (!this.db.objectStoreNames.contains('tool_cribs')) return;
    return new Promise((resolve, reject) => {
      const { tx, store } = this._tx('tool_cribs', 'readwrite');
      store.delete(id);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
      tx.onabort = () => reject(tx.error || new Error('IndexedDB transaction aborted'));
    });
  }

  async getProviderBlob(key) {
    if (!this.db.objectStoreNames.contains('provider_blobs')) return null;
    return new Promise((resolve, reject) => {
      const { store } = this._tx('provider_blobs', 'readonly');
      const req = store.get(key);
      req.onsuccess = () => resolve(req.result || null);
      req.onerror = () => reject(req.error);
    });
  }

  async putProviderBlob(key, blobRec) {
    if (!this.db.objectStoreNames.contains('provider_blobs')) return;
    return new Promise((resolve, reject) => {
      const { tx, store } = this._tx('provider_blobs', 'readwrite');
      store.put({ ...blobRec, key });
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
      tx.onabort = () => reject(tx.error || new Error('IndexedDB transaction aborted'));
    });
  }

  async deleteProviderBlob(key) {
    if (!this.db.objectStoreNames.contains('provider_blobs')) return;
    return new Promise((resolve, reject) => {
      const { tx, store } = this._tx('provider_blobs', 'readwrite');
      store.delete(key);
      tx.oncomplete = () => resolve();
      tx.onerror = () => reject(tx.error);
      tx.onabort = () => reject(tx.error || new Error('IndexedDB transaction aborted'));
    });
  }
}

class LocalStorageAdapter {
  constructor(prefix = `${WORKSPACE_DB_NAME}:`) {
    this.prefix = prefix;
    this.filesKey = `${prefix}files`;
    this.stateKey = `${prefix}state`;
    this.toolCribsKey = `${prefix}tool_cribs`;
    this._memBlobs = new Map();
    this.kind = 'localstorage';
  }

  static isAvailable() {
    try {
      if (typeof localStorage === 'undefined' || localStorage === null) return false;
      const probe = '__clearnc_ws_probe__';
      localStorage.setItem(probe, '1');
      localStorage.removeItem(probe);
      return true;
    } catch (_e) {
      return false;
    }
  }

  async open() {
    if (!LocalStorageAdapter.isAvailable()) {
      throw new Error('localStorage is unavailable');
    }
  }

  _readFilesMap() {
    try {
      const raw = localStorage.getItem(this.filesKey);
      if (!raw) return {};
      const parsed = JSON.parse(raw);
      return parsed && typeof parsed === 'object' ? parsed : {};
    } catch (_e) {
      return {};
    }
  }

  _writeFilesMap(map) {
    localStorage.setItem(this.filesKey, JSON.stringify(map));
  }

  _readStateMap() {
    try {
      const raw = localStorage.getItem(this.stateKey);
      if (!raw) return {};
      const parsed = JSON.parse(raw);
      return parsed && typeof parsed === 'object' ? parsed : {};
    } catch (_e) {
      return {};
    }
  }

  async getAllFiles() {
    return Object.values(this._readFilesMap());
  }

  async putFile(record) {
    const map = this._readFilesMap();
    map[record.id] = record;
    this._writeFilesMap(map);
  }

  async deleteFile(id) {
    const map = this._readFilesMap();
    delete map[id];
    this._writeFilesMap(map);
  }

  async getState(key) {
    const map = this._readStateMap();
    return map[key];
  }

  async putState(key, value) {
    const map = this._readStateMap();
    map[key] = value;
    localStorage.setItem(this.stateKey, JSON.stringify(map));
  }

  _readToolCribsMap() {
    try {
      const raw = localStorage.getItem(this.toolCribsKey);
      if (!raw) return {};
      const parsed = JSON.parse(raw);
      return parsed && typeof parsed === 'object' ? parsed : {};
    } catch (_e) {
      return {};
    }
  }

  async getAllToolCribs() {
    return Object.values(this._readToolCribsMap());
  }

  async putToolCrib(record) {
    const map = this._readToolCribsMap();
    map[record.id] = record;
    localStorage.setItem(this.toolCribsKey, JSON.stringify(map));
  }

  async deleteToolCrib(id) {
    const map = this._readToolCribsMap();
    delete map[id];
    localStorage.setItem(this.toolCribsKey, JSON.stringify(map));
  }

  async getProviderBlob(key) {
    return this._memBlobs.get(key) || null;
  }

  async putProviderBlob(key, blobRec) {
    this._memBlobs.set(key, { ...blobRec, key });
  }

  async deleteProviderBlob(key) {
    this._memBlobs.delete(key);
  }
}

class MemoryAdapter {
  constructor() {
    this.files = new Map();
    this.state = new Map();
    this.toolCribs = new Map();
    this.providerBlobs = new Map();
    this.kind = 'memory';
  }

  async open() {}

  async getAllFiles() {
    return Array.from(this.files.values()).map((r) => ({ ...r }));
  }

  async putFile(record) {
    this.files.set(record.id, { ...record });
  }

  async deleteFile(id) {
    this.files.delete(id);
  }

  async getState(key) {
    return this.state.get(key);
  }

  async putState(key, value) {
    this.state.set(key, value);
  }

  async getAllToolCribs() {
    return Array.from(this.toolCribs.values()).map((c) => JSON.parse(JSON.stringify(c)));
  }

  async putToolCrib(record) {
    this.toolCribs.set(record.id, JSON.parse(JSON.stringify(record)));
  }

  async deleteToolCrib(id) {
    this.toolCribs.delete(id);
  }

  async getProviderBlob(key) {
    return this.providerBlobs.get(key) || null;
  }

  async putProviderBlob(key, blobRec) {
    this.providerBlobs.set(key, { ...blobRec, key });
  }

  async deleteProviderBlob(key) {
    this.providerBlobs.delete(key);
  }
}

/* ============================================================================
 * ClearNCWorkspace
 * ========================================================================== */

export class ClearNCWorkspace {
  /**
   * @param {object} [options]
   * @param {string} [options.dbName='clearnc_studio_v1']
   * @param {string} [options.storagePrefix='clearnc_studio_v1:']
   * @param {'indexeddb'|'localstorage'|'memory'|null} [options.forceBackend=null]
   */
  constructor(options = {}) {
    this._dbName = options.dbName || WORKSPACE_DB_NAME;
    this._storagePrefix = options.storagePrefix || `${this._dbName}:`;
    this._forceBackend = options.forceBackend || null;

    this._adapter = null;
    this._initialized = false;
    this._files = new Map(); // id -> sanitized record
    this._openTabs = [];     // string[]
    this._activeTabId = null;

    // Tool cribs, setup presets, and external STEP provider settings
    this._toolCribs = new Map(); // id -> sanitized tool crib
    this._activeToolCribIds = {}; // flavor -> cribId
    this._setupPresets = createDefaultSetupPresets();
    this._companyToolsCtx = null; // null | { teamId, teamName, readOnly, onSyncSave, synced, updatedBy, updatedByName, updatedAt }
    this._localToolsSnapshot = null; // deep snapshot of local browser cribs + presets for clean isolation & restore
    this._stepProviderConfig = {
      mode: 'url', // 'none' | 'url' | 'local' | 'mock'
      url: DEFAULT_STEP_PROVIDER_URL,
      localFileName: '',
      localSha256: '',
      cacheLocalWasm: true,
    };

    // Pending debounced file persist timers
    this._pendingWrites = new Map(); // id -> { timer, resolvers }

    // Optional File System Access API handles (kept strictly in memory for session)
    this._dirHandle = null;
    this._fileHandles = new Map(); // id -> FileSystemFileHandle

    // Change listeners
    this._listeners = new Set();
  }

  /**
   * Whether the current browser supports Chrome/Edge File System Access API local folder sync.
   * @returns {boolean}
   */
  static supportsLocalFolder() {
    return typeof window !== 'undefined' && typeof window.showDirectoryPicker === 'function';
  }

  static parseImportedCncFile(filename, text) {
    return parseImportedCncFile(filename, text);
  }

  static downloadTextFile(filename, content, mime = 'text/plain;charset=utf-8') {
    return downloadTextFile(filename, content, mime);
  }

  /** Active persistence layer: 'indexeddb' | 'localstorage' | 'memory' | null */
  get storageBackend() {
    return this._adapter ? this._adapter.kind : null;
  }

  get isInitialized() {
    return this._initialized;
  }

  /**
   * Subscribe to workspace mutations. Returns an unsubscribe function.
   * @param {(event: { type: string, [key: string]: any }) => void} listener
   * @returns {() => void}
   */
  subscribe(listener) {
    if (typeof listener !== 'function') return () => {};
    this._listeners.add(listener);
    return () => this._listeners.delete(listener);
  }

  _emit(event) {
    for (const fn of this._listeners) {
      try {
        fn(event);
      } catch (_e) { /* listener errors must not break storage */ }
    }
  }

  async _selectAdapter() {
    if (this._forceBackend === 'memory') {
      const mem = new MemoryAdapter();
      await mem.open();
      return mem;
    }
    if (this._forceBackend === 'localstorage') {
      const ls = new LocalStorageAdapter(this._storagePrefix);
      await ls.open();
      return ls;
    }
    if (this._forceBackend === 'indexeddb') {
      const idb = new IndexedDBAdapter(this._dbName);
      await idb.open();
      return idb;
    }

    // Automatic tiering: IndexedDB -> localStorage -> memory
    if (IndexedDBAdapter.isAvailable()) {
      try {
        const idb = new IndexedDBAdapter(this._dbName);
        await idb.open();
        return idb;
      } catch (_e) {
        // Fall through to localStorage
      }
    }
    if (LocalStorageAdapter.isAvailable()) {
      try {
        const ls = new LocalStorageAdapter(this._storagePrefix);
        await ls.open();
        return ls;
      } catch (_e) {
        // Fall through to memory
      }
    }
    const mem = new MemoryAdapter();
    await mem.open();
    return mem;
  }

  /**
   * Initialize storage backend and load saved "My Programs", open tabs, and active tab ID.
   * Safe to call multiple times (idempotent).
   * @returns {Promise<{ files: object[], openTabs: string[], activeTabId: string|null, backend: string }>}
   */
  async init() {
    if (this._initialized) {
      return {
        files: this.listFiles(),
        openTabs: this.getOpenTabs(),
        activeTabId: this.getActiveTabId(),
        backend: this.storageBackend,
      };
    }

    this._adapter = await this._selectAdapter();
    const rawFiles = await this._adapter.getAllFiles();
    this._files.clear();
    for (const raw of rawFiles) {
      if (!raw || typeof raw !== 'object') continue;
      const rec = sanitizeFileRecord(raw);
      this._files.set(rec.id, rec);
    }

    const savedTabs = await this._adapter.getState('openTabs');
    const savedActive = await this._adapter.getState('activeTabId');

    const validTabs = [];
    if (Array.isArray(savedTabs)) {
      for (const id of savedTabs) {
        if (typeof id === 'string' && this._files.has(id) && !validTabs.includes(id)) {
          validTabs.push(id);
        }
      }
    }
    this._openTabs = validTabs;

    if (typeof savedActive === 'string' && this._files.has(savedActive)) {
      this._activeTabId = savedActive;
      if (!this._openTabs.includes(savedActive)) {
        this._openTabs.push(savedActive);
      }
    } else {
      this._activeTabId = this._openTabs[0] || null;
    }

    this._initialized = true;
    await this._loadToolingAndPresets();
    const summary = {
      files: this.listFiles(),
      openTabs: this.getOpenTabs(),
      activeTabId: this.getActiveTabId(),
      backend: this.storageBackend,
    };
    this._emit({ type: 'init', ...summary });
    return summary;
  }

  async _loadToolingAndPresets() {
    // Load persisted tool cribs and ensure curated metric starters exist for every flavor
    const rawCribs = await this._adapter.getAllToolCribs().catch(() => []);
    this._toolCribs.clear();
    for (const raw of rawCribs) {
      if (!raw || typeof raw !== 'object') continue;
      const clean = sanitizeToolCrib(raw);
      this._toolCribs.set(clean.id, clean);
    }

    const starters = createDefaultToolCribs();
    const existingFlavors = new Set(Array.from(this._toolCribs.values()).map((c) => c.flavor));
    for (const starter of starters) {
      if (!existingFlavors.has(starter.flavor)) {
        this._toolCribs.set(starter.id, starter);
        await this._adapter.putToolCrib(starter).catch(() => {});
      }
    }

    const savedActiveCribs = await this._adapter.getState('activeToolCribIds').catch(() => null);
    this._activeToolCribIds =
      savedActiveCribs && typeof savedActiveCribs === 'object' ? { ...savedActiveCribs } : {};
    for (const flavor of ['mill_3axis', 'lathe', 'mill_5axis', 'mill_turn']) {
      const cid = this._activeToolCribIds[flavor];
      if (!cid || !this._toolCribs.has(cid)) {
        const first = Array.from(this._toolCribs.values()).find((c) => c.flavor === flavor);
        if (first) this._activeToolCribIds[flavor] = first.id;
      }
    }

    const savedPresets = await this._adapter.getState('setupPresets').catch(() => null);
    this._setupPresets = sanitizeSetupPresets(savedPresets || {});
    this._captureLocalToolsSnapshot();

    const savedProvider = await this._adapter.getState('stepProviderConfig').catch(() => null);
    let lsProvider = null;
    try {
      if (typeof localStorage !== 'undefined') {
        const raw = localStorage.getItem(STEP_PROVIDER_STORAGE_KEY);
        if (raw) lsProvider = JSON.parse(raw);
      }
    } catch (_e) { /* ignore */ }
    const mergedProvider = {
      ...this._stepProviderConfig,
      ...(savedProvider && typeof savedProvider === 'object' ? savedProvider : {}),
      ...(lsProvider && typeof lsProvider === 'object' ? lsProvider : {}),
    };
    let resolvedMode = ['none', 'url', 'local', 'mock'].includes(mergedProvider.mode)
      ? mergedProvider.mode
      : 'url';
    let resolvedUrl = typeof mergedProvider.url === 'string' ? mergedProvider.url.trim() : '';
    const userDisconnected = Boolean(mergedProvider.userDisconnected);
    // Automatically migrate legacy pinned v0.2.0 default (or pre-default empty config) to auto-updating `latest`
    if (resolvedMode === 'url' && LEGACY_PINNED_STEP_PROVIDER_URLS.has(resolvedUrl)) {
      resolvedUrl = DEFAULT_STEP_PROVIDER_URL;
    } else if (resolvedMode === 'none' && !resolvedUrl && !userDisconnected) {
      resolvedMode = 'url';
      resolvedUrl = DEFAULT_STEP_PROVIDER_URL;
    }
    this._stepProviderConfig = {
      mode: resolvedMode,
      url: resolvedUrl,
      localFileName: typeof mergedProvider.localFileName === 'string' ? mergedProvider.localFileName : '',
      localSha256: typeof mergedProvider.localSha256 === 'string' ? mergedProvider.localSha256 : '',
      cacheLocalWasm: mergedProvider.cacheLocalWasm !== false,
      userDisconnected,
    };
  }

  async _ensureInit() {
    if (!this._initialized) {
      await this.init();
    }
  }

  async _persistState() {
    await this._adapter.putState('openTabs', this._openTabs.slice());
    await this._adapter.putState('activeTabId', this._activeTabId);
  }

  /**
   * Ensure a filename does not collide with an existing workspace file name (case-insensitive).
   */
  _uniqueName(desiredName, excludeId = null) {
    const clean = normalizeCncFileName(desiredName);
    const taken = new Set();
    for (const f of this._files.values()) {
      if (f.id !== excludeId) {
        taken.add(f.name.toLowerCase());
      }
    }
    if (!taken.has(clean.toLowerCase())) return clean;

    const stem = clean.replace(/\.cnc$/i, '');
    let n = 2;
    while (n < 10000) {
      const candidate = `${stem} (${n}).cnc`;
      if (!taken.has(candidate.toLowerCase())) return candidate;
      n++;
    }
    return `${stem}_${Date.now().toString(36)}.cnc`;
  }

  /* ===== FILE CRUD ===== */

  /**
   * List all saved `.cnc` programs sorted by most recently updated first.
   * @returns {object[]}
   */
  listFiles() {
    return Array.from(this._files.values())
      .sort((a, b) => (b.updatedAt - a.updatedAt) || a.name.localeCompare(b.name))
      .map(cloneFile);
  }

  /**
   * Get a single saved `.cnc` file record by ID.
   * @param {string} id
   * @returns {object|null}
   */
  getFile(id) {
    return cloneFile(this._files.get(id) || null);
  }

  /**
   * Create and persist a new `.cnc` file and open its tab.
   * @param {{ name?: string, source?: string, flavor?: string, controller?: string, pickupMode?: string, optimize?: boolean, folderHandleName?: string, open?: boolean, activate?: boolean }} params
   * @returns {Promise<object>}
   */
  async createFile(params = {}) {
    if (!this._initialized) await this.init();
    const now = Date.now();
    const source = String(params.source ?? '').replace(/\r\n?/g, '\n');
    const inferred = inferCncMetadata(source);
    const requestedName = params.name || inferred.programName || 'untitled.cnc';
    const uniqueName = this._uniqueName(requestedName);

    const record = sanitizeFileRecord(
      {
        id: generateFileId(),
        name: uniqueName,
        source,
        flavor: params.flavor || inferred.flavor,
        controller: params.controller || '',
        pickupMode: params.pickupMode || 'manual',
        optimize: params.optimize === undefined ? true : Boolean(params.optimize),
        createdAt: now,
        updatedAt: now,
        folderHandleName: params.folderHandleName,
      },
      now
    );

    this._files.set(record.id, record);
    await this._adapter.putFile(record);

    const shouldOpen = params.open !== false;
    const shouldActivate = params.activate !== false;
    if (shouldOpen) {
      if (!this._openTabs.includes(record.id)) {
        this._openTabs.push(record.id);
      }
      if (shouldActivate) {
        this._activeTabId = record.id;
      }
      await this._persistState();
    }

    // If a local folder is linked and caller opted in (or tagged with folderHandleName), write to disk
    if (this._dirHandle && (params.writeToFolder || record.folderHandleName === this._dirHandle.name)) {
      record.folderHandleName = this._dirHandle.name;
      await this._adapter.putFile(record);
      await this._writeFileToLinkedFolder(record).catch(() => {});
    }

    const out = cloneFile(record);
    this._emit({ type: 'create', file: out });
    return out;
  }

  /**
   * Update source and/or lightweight metadata for an existing `.cnc` file and persist.
   * Supports immediate save (default) or debounced save (`options.debounceMs > 0`).
   * Returns the updated timestamp (`updatedAt`).
   *
   * @param {string} id
   * @param {object} patch
   * @param {{ debounceMs?: number, immediate?: boolean }} [options]
   * @returns {Promise<number|null>}
   */
  async updateFile(id, patch = {}, options = {}) {
    if (!this._initialized) await this.init();
    const existing = this._files.get(id);
    if (!existing) return null;

    const now = Date.now();
    const nextRaw = { ...existing };

    if (Object.prototype.hasOwnProperty.call(patch, 'source')) {
      nextRaw.source = String(patch.source ?? '').replace(/\r\n?/g, '\n');
      if (!Object.prototype.hasOwnProperty.call(patch, 'flavor')) {
        const inferred = inferCncMetadata(nextRaw.source);
        if (inferred.flavor) nextRaw.flavor = inferred.flavor;
      }
    }
    if (Object.prototype.hasOwnProperty.call(patch, 'name') && patch.name) {
      nextRaw.name = normalizeCncFileName(patch.name, existing.name);
    }
    if (Object.prototype.hasOwnProperty.call(patch, 'flavor') && VALID_FLAVORS.has(patch.flavor)) {
      nextRaw.flavor = patch.flavor;
    }
    if (Object.prototype.hasOwnProperty.call(patch, 'controller')) {
      nextRaw.controller = typeof patch.controller === 'string' ? patch.controller : '';
    }
    if (Object.prototype.hasOwnProperty.call(patch, 'pickupMode') && VALID_PICKUP_MODES.has(patch.pickupMode)) {
      nextRaw.pickupMode = patch.pickupMode;
    }
    if (Object.prototype.hasOwnProperty.call(patch, 'optimize')) {
      nextRaw.optimize = Boolean(patch.optimize);
    }
    if (Object.prototype.hasOwnProperty.call(patch, 'folderHandleName')) {
      if (patch.folderHandleName) {
        nextRaw.folderHandleName = String(patch.folderHandleName);
      } else {
        delete nextRaw.folderHandleName;
      }
    }

    nextRaw.updatedAt = Math.max(now, existing.updatedAt);
    const updated = sanitizeFileRecord(nextRaw, now);
    // Preserve exact updatedAt
    updated.updatedAt = nextRaw.updatedAt;
    this._files.set(id, updated);

    const debounceMs = options.immediate ? 0 : Math.max(0, Number(options.debounceMs || 0));

    if (debounceMs > 0) {
      const pending = this._pendingWrites.get(id);
      if (pending) {
        clearTimeout(pending.timer);
      }
      const resolvers = pending ? pending.resolvers : [];
      const promise = new Promise((resolve, reject) => {
        resolvers.push({ resolve, reject });
      });

      const timer = setTimeout(async () => {
        this._pendingWrites.delete(id);
        const latest = this._files.get(id);
        try {
          if (latest) {
            await this._persistSingleFile(latest);
          }
          for (const r of resolvers) r.resolve(latest ? latest.updatedAt : null);
        } catch (err) {
          for (const r of resolvers) r.reject(err);
        }
      }, debounceMs);

      this._pendingWrites.set(id, { timer, resolvers });
      this._emit({ type: 'update', file: cloneFile(updated), persisted: false });
      return promise;
    }

    // Cancel any pending debounced write for this ID and flush immediately
    const pending = this._pendingWrites.get(id);
    if (pending) {
      clearTimeout(pending.timer);
      this._pendingWrites.delete(id);
    }

    await this._persistSingleFile(updated);
    if (pending) {
      for (const r of pending.resolvers) r.resolve(updated.updatedAt);
    }
    this._emit({ type: 'update', file: cloneFile(updated), persisted: true });
    return updated.updatedAt;
  }

  async _persistSingleFile(record) {
    await this._adapter.putFile(record);
    if (this._dirHandle && (this._fileHandles.has(record.id) || record.folderHandleName === this._dirHandle.name)) {
      await this._writeFileToLinkedFolder(record).catch(() => {});
    }
  }

  /**
   * Flush all pending debounced file writes immediately (e.g., before tab switch or unload).
   */
  async flush() {
    if (this._pendingWrites.size === 0) return;
    const entries = Array.from(this._pendingWrites.entries());
    this._pendingWrites.clear();
    for (const [id, { timer, resolvers }] of entries) {
      clearTimeout(timer);
      const latest = this._files.get(id);
      try {
        if (latest) {
          await this._persistSingleFile(latest);
        }
        for (const r of resolvers) r.resolve(latest ? latest.updatedAt : null);
      } catch (err) {
        for (const r of resolvers) r.reject(err);
      }
    }
  }

  /**
   * Rename an existing `.cnc` file.
   * @param {string} id
   * @param {string} newName
   * @returns {Promise<object|null>}
   */
  async renameFile(id, newName) {
    if (!this._initialized) await this.init();
    const existing = this._files.get(id);
    if (!existing) return null;

    const cleanName = this._uniqueName(newName, id);
    const oldName = existing.name;
    await this.updateFile(id, { name: cleanName }, { immediate: true });
    const updated = this.getFile(id);

    // If linked to a local folder and filename changed, write new file (old handle stays safe)
    if (this._dirHandle && oldName !== cleanName && this._fileHandles.has(id)) {
      this._fileHandles.delete(id);
      await this._writeFileToLinkedFolder(updated).catch(() => {});
    }

    this._emit({ type: 'rename', file: updated, oldName });
    return updated;
  }

  /**
   * Duplicate an existing `.cnc` file into a new file and open its tab.
   * @param {string} id
   * @param {string} [newName]
   * @returns {Promise<object|null>}
   */
  async duplicateFile(id, newName) {
    if (!this._initialized) await this.init();
    const orig = this._files.get(id);
    if (!orig) return null;

    const stem = orig.name.replace(/\.cnc$/i, '');
    const desired = newName ? normalizeCncFileName(newName) : `${stem} (copy).cnc`;

    return this.createFile({
      name: desired,
      source: orig.source,
      flavor: orig.flavor,
      controller: orig.controller,
      pickupMode: orig.pickupMode,
      optimize: orig.optimize,
    });
  }

  /**
   * Delete a `.cnc` file from workspace storage and close its tab if open.
   * @param {string} id
   * @returns {Promise<boolean>}
   */
  async deleteFile(id) {
    if (!this._initialized) await this.init();
    if (!this._files.has(id)) return false;

    const pending = this._pendingWrites.get(id);
    if (pending) {
      clearTimeout(pending.timer);
      this._pendingWrites.delete(id);
      for (const r of pending.resolvers) r.resolve(null);
    }

    this._files.delete(id);
    this._fileHandles.delete(id);
    await this._adapter.deleteFile(id);

    const idx = this._openTabs.indexOf(id);
    if (idx !== -1) {
      this._openTabs.splice(idx, 1);
      if (this._activeTabId === id) {
        this._activeTabId = this._openTabs[idx] || this._openTabs[idx - 1] || null;
      }
      await this._persistState();
    } else if (this._activeTabId === id) {
      this._activeTabId = this._openTabs[0] || null;
      await this._persistState();
    }

    this._emit({ type: 'delete', id, openTabs: this.getOpenTabs(), activeTabId: this._activeTabId });
    return true;
  }

  /**
   * Fork a built-in ClearNC example into "My Programs" cleanly.
   * @param {{ id?: string, name?: string, source: string, flavor?: string }} exampleObj
   * @param {{ controller?: string, pickupMode?: string, optimize?: boolean, name?: string }} [options]
   * @returns {Promise<object>}
   */
  async forkExample(exampleObj, options = {}) {
    if (!this._initialized) await this.init();
    if (!exampleObj || typeof exampleObj.source !== 'string') {
      throw new Error('forkExample requires an example object with a source string');
    }
    const baseName =
      options.name ||
      exampleObj.name ||
      exampleObj.id ||
      inferCncMetadata(exampleObj.source).programName ||
      'example';

    return this.createFile({
      name: normalizeCncFileName(baseName),
      source: exampleObj.source,
      flavor: exampleObj.flavor || inferCncMetadata(exampleObj.source).flavor,
      controller: options.controller || '',
      pickupMode: options.pickupMode || 'manual',
      optimize: options.optimize === undefined ? true : Boolean(options.optimize),
    });
  }

  /* ===== OPEN TAB MANAGEMENT ===== */

  /**
   * Returns ordered list of currently open workspace file tab IDs.
   * @returns {string[]}
   */
  getOpenTabs() {
    return this._openTabs.filter((id) => this._files.has(id));
  }

  /**
   * Convenience helper: returns ordered file records for currently open tabs.
   * @returns {object[]}
   */
  getOpenTabFiles() {
    return this.getOpenTabs()
      .map((id) => this.getFile(id))
      .filter(Boolean);
  }

  /**
   * Returns currently active workspace file tab ID, or null if viewing a built-in example / none.
   * @returns {string|null}
   */
  getActiveTabId() {
    return this._activeTabId && this._files.has(this._activeTabId) ? this._activeTabId : null;
  }

  /**
   * Open a saved file in the tab strip (and optionally make it active).
   * @param {string} id
   * @param {{ activate?: boolean }} [options]
   * @returns {Promise<string[]>}
   */
  async openTab(id, options = {}) {
    if (!this._initialized) await this.init();
    if (!this._files.has(id)) return this.getOpenTabs();

    if (!this._openTabs.includes(id)) {
      this._openTabs.push(id);
    }
    if (options.activate !== false) {
      this._activeTabId = id;
    }
    await this._persistState();
    this._emit({ type: 'tabs', openTabs: this.getOpenTabs(), activeTabId: this._activeTabId });
    return this.getOpenTabs();
  }

  /**
   * Close a tab (does NOT delete the file from My Programs).
   * @param {string} id
   * @returns {Promise<{ openTabs: string[], activeTabId: string|null }>}
   */
  async closeTab(id) {
    if (!this._initialized) await this.init();
    const idx = this._openTabs.indexOf(id);
    if (idx !== -1) {
      this._openTabs.splice(idx, 1);
      if (this._activeTabId === id) {
        this._activeTabId = this._openTabs[idx] || this._openTabs[idx - 1] || null;
      }
      await this._persistState();
      this._emit({ type: 'tabs', openTabs: this.getOpenTabs(), activeTabId: this._activeTabId });
    }
    return {
      openTabs: this.getOpenTabs(),
      activeTabId: this.getActiveTabId(),
    };
  }

  /**
   * Set active tab ID (pass `null` when switching to a read-only built-in example).
   * @param {string|null} id
   * @returns {Promise<string|null>}
   */
  async setActiveTab(id) {
    if (!this._initialized) await this.init();
    if (id === null || id === '') {
      this._activeTabId = null;
    } else {
      if (!this._files.has(id)) return this.getActiveTabId();
      if (!this._openTabs.includes(id)) {
        this._openTabs.push(id);
      }
      this._activeTabId = id;
    }
    await this._persistState();
    this._emit({ type: 'tabs', openTabs: this.getOpenTabs(), activeTabId: this._activeTabId });
    return this.getActiveTabId();
  }

  /* ===== IMPORT / EXPORT ===== */

  parseImportedCncFile(filename, text) {
    return parseImportedCncFile(filename, text);
  }

  downloadTextFile(filename, content, mime = 'text/plain;charset=utf-8') {
    return downloadTextFile(filename, content, mime);
  }

  /**
   * Export all "My Programs" `.cnc` files & tab state as a portable JSON backup string.
   * Strictly includes ONLY `.cnc` source and lightweight metadata (never compiled G-code).
   * @returns {string}
   */
  exportWorkspaceJson() {
    const files = this.listFiles().map((f) => sanitizeFileRecord(f));
    const payload = {
      schema: WORKSPACE_BACKUP_SCHEMA,
      exportedAt: new Date().toISOString(),
      fileCount: files.length,
      files,
      state: {
        openTabs: this.getOpenTabs(),
        activeTabId: this.getActiveTabId(),
      },
    };
    return JSON.stringify(payload, null, 2);
  }

  /**
   * Restore / merge a JSON backup into the workspace safely.
   * - Never clobbers existing files on ID collision (remaps colliding IDs to new IDs + disambiguates names).
   * - Skips exact duplicates (identical ID + name + source) so repeated imports are idempotent.
   * @param {string|object} jsonText
   * @returns {Promise<{ imported: object[], skipped: number, renamed: number, totalFiles: number }>}
   */
  async importWorkspaceJson(jsonText) {
    await this._ensureInit();
    let parsed;
    if (typeof jsonText === 'string') {
      try {
        parsed = JSON.parse(jsonText);
      } catch (err) {
        throw new Error(`Invalid workspace backup JSON: ${err.message}`);
      }
    } else if (jsonText && typeof jsonText === 'object') {
      parsed = jsonText;
    } else {
      throw new Error('Workspace backup must be a JSON string or object');
    }

    const incomingFiles = Array.isArray(parsed)
      ? parsed
      : Array.isArray(parsed?.files)
        ? parsed.files
        : null;

    if (!incomingFiles) {
      throw new Error('Invalid workspace backup format: expected a "files" array');
    }

    const imported = [];
    let skipped = 0;
    let renamed = 0;
    const now = Date.now();

    for (const raw of incomingFiles) {
      if (!raw || typeof raw !== 'object' || typeof raw.source !== 'string') {
        skipped++;
        continue;
      }

      const candidate = sanitizeFileRecord(raw, now);
      const existingById = this._files.get(candidate.id);

      if (existingById) {
        // Exact duplicate -> skip without clobbering or duplicating
        if (existingById.source === candidate.source && existingById.name === candidate.name) {
          skipped++;
          continue;
        }
        // ID collision with different content -> safely assign a brand-new ID so existing file is never clobbered
        candidate.id = generateFileId();
        while (this._files.has(candidate.id)) {
          candidate.id = generateFileId();
        }
      }

      const originalName = candidate.name;
      const safeName = this._uniqueName(originalName);
      if (safeName !== originalName) {
        candidate.name = safeName;
        renamed++;
      }

      this._files.set(candidate.id, candidate);
      await this._adapter.putFile(candidate);
      imported.push(cloneFile(candidate));
    }

    // If workspace had no open tabs prior to import, open the first imported file nicely
    if (this._openTabs.length === 0 && imported.length > 0) {
      this._openTabs.push(imported[0].id);
      this._activeTabId = imported[0].id;
      await this._persistState();
    }

    const result = {
      imported,
      skipped,
      renamed,
      totalFiles: this._files.size,
    };
    this._emit({ type: 'import', ...result });
    return result;
  }

  /* ===== OPTIONAL LOCAL FOLDER SYNC (Chrome/Edge File System Access API) ===== */

  /**
   * Whether a local folder is currently linked in this browser session.
   * @returns {boolean}
   */
  isFolderLinked() {
    return Boolean(this._dirHandle);
  }

  /**
   * Name of the currently linked local folder, or null.
   * @returns {string|null}
   */
  getLinkedFolderName() {
    return this._dirHandle ? this._dirHandle.name : null;
  }

  /**
   * Open a local folder via Chrome/Edge File System Access API (`window.showDirectoryPicker`),
   * list `.cnc` files inside, and link them into the workspace for direct disk read/write.
   * Gracefully no-ops on browsers without `showDirectoryPicker`.
   *
   * @returns {Promise<{ supported: boolean, linked: boolean, cancelled?: boolean, folderName: string|null, files: object[] }>}
   */
  async openLocalFolder() {
    await this._ensureInit();
    if (!ClearNCWorkspace.supportsLocalFolder()) {
      return {
        supported: false,
        linked: false,
        folderName: null,
        files: [],
      };
    }

    let dirHandle;
    try {
      dirHandle = await window.showDirectoryPicker({ mode: 'readwrite' });
    } catch (err) {
      if (err && (err.name === 'AbortError' || err.name === 'NotAllowedError')) {
        return {
          supported: true,
          linked: Boolean(this._dirHandle),
          cancelled: true,
          folderName: this.getLinkedFolderName(),
          files: [],
        };
      }
      throw err;
    }

    this._dirHandle = dirHandle;
    this._fileHandles.clear();
    const synced = await this._scanLinkedFolder();

    this._emit({
      type: 'folder',
      linked: true,
      folderName: dirHandle.name,
      files: synced,
    });

    return {
      supported: true,
      linked: true,
      folderName: dirHandle.name,
      files: synced,
    };
  }

  /**
   * Re-scan the currently linked local folder for `.cnc` files.
   * @returns {Promise<object[]>}
   */
  async refreshLocalFolder() {
    await this._ensureInit();
    if (!this._dirHandle) return [];
    const synced = await this._scanLinkedFolder();
    this._emit({
      type: 'folder',
      linked: true,
      folderName: this._dirHandle.name,
      files: synced,
    });
    return synced;
  }

  async _scanLinkedFolder() {
    if (!this._dirHandle) return [];
    const folderName = this._dirHandle.name;
    const synced = [];

    for await (const [entryName, handle] of this._dirHandle.entries()) {
      if (handle.kind !== 'file' || !entryName.toLowerCase().endsWith('.cnc')) {
        continue;
      }
      try {
        const fileObj = await handle.getFile();
        const text = await fileObj.text();
        const parsed = parseImportedCncFile(entryName, text);

        // Match existing file already linked to this folder with the same name
        let existing = null;
        for (const f of this._files.values()) {
          if (f.folderHandleName === folderName && f.name.toLowerCase() === parsed.name.toLowerCase()) {
            existing = f;
            break;
          }
        }

        if (existing) {
          const updatedAt = fileObj.lastModified || Date.now();
          const updated = sanitizeFileRecord({
            ...existing,
            source: parsed.source,
            flavor: parsed.flavor,
            folderHandleName: folderName,
            updatedAt,
          });
          updated.updatedAt = updatedAt;
          this._files.set(existing.id, updated);
          this._fileHandles.set(existing.id, handle);
          await this._adapter.putFile(updated);
          synced.push(cloneFile(updated));
        } else {
          const ts = fileObj.lastModified || Date.now();
          const record = sanitizeFileRecord(
            {
              id: generateFileId(),
              name: this._uniqueName(parsed.name),
              source: parsed.source,
              flavor: parsed.flavor,
              controller: '',
              pickupMode: 'manual',
              optimize: true,
              createdAt: ts,
              updatedAt: ts,
              folderHandleName: folderName,
            },
            ts
          );
          this._files.set(record.id, record);
          this._fileHandles.set(record.id, handle);
          await this._adapter.putFile(record);
          synced.push(cloneFile(record));
        }
      } catch (_e) {
        // Skip unreadable entries cleanly
      }
    }

    return synced;
  }

  /**
   * Explicitly write a workspace `.cnc` file to the linked local folder on disk.
   * No-ops cleanly if no folder is linked.
   * @param {string} id
   * @returns {Promise<boolean>}
   */
  async syncFileToDisk(id) {
    await this._ensureInit();
    const rec = this._files.get(id);
    if (!rec || !this._dirHandle) return false;
    return this._writeFileToLinkedFolder(rec);
  }

  async _writeFileToLinkedFolder(record) {
    if (!this._dirHandle || !record) return false;
    let handle = this._fileHandles.get(record.id);
    if (!handle) {
      handle = await this._dirHandle.getFileHandle(normalizeCncFileName(record.name), { create: true });
      this._fileHandles.set(record.id, handle);
    }
    const writable = await handle.createWritable();
    await writable.write(record.source);
    await writable.close();
    return true;
  }

  /**
   * Disconnect the currently linked local folder handle (files remain safely in browser storage).
   */
  unlinkLocalFolder() {
    this._dirHandle = null;
    this._fileHandles.clear();
    this._emit({ type: 'folder', linked: false, folderName: null, files: [] });
  }

  /* ===== TOOL CRIBS, SETUP PRESETS & EXTERNAL STEP PROVIDER STORAGE ===== */

  _captureLocalToolsSnapshot() {
    this._localToolsSnapshot = {
      toolCribs: Array.from(this._toolCribs.values()).map((c) => JSON.parse(JSON.stringify(c))),
      activeToolCribIds: { ...this._activeToolCribIds },
      setupPresets: JSON.parse(JSON.stringify(this._setupPresets)),
    };
  }

  _ensureFlavorStartersInMemory() {
    const starters = createDefaultToolCribs();
    const existingFlavors = new Set(Array.from(this._toolCribs.values()).map((c) => c.flavor));
    for (const starter of starters) {
      if (!existingFlavors.has(starter.flavor)) {
        this._toolCribs.set(starter.id, starter);
      }
    }
    for (const flavor of ['mill_3axis', 'lathe', 'mill_5axis', 'mill_turn']) {
      const cid = this._activeToolCribIds[flavor];
      if (!cid || !this._toolCribs.has(cid)) {
        const first = Array.from(this._toolCribs.values()).find((c) => c.flavor === flavor);
        if (first) this._activeToolCribIds[flavor] = first.id;
      }
    }
  }

  _restoreLocalToolsSnapshot() {
    this._toolCribs.clear();
    if (this._localToolsSnapshot) {
      for (const raw of this._localToolsSnapshot.toolCribs || []) {
        const clean = sanitizeToolCrib(raw);
        this._toolCribs.set(clean.id, clean);
      }
      this._activeToolCribIds = { ...(this._localToolsSnapshot.activeToolCribIds || {}) };
      this._setupPresets = sanitizeSetupPresets(this._localToolsSnapshot.setupPresets || {});
    } else {
      this._activeToolCribIds = {};
      this._setupPresets = createDefaultSetupPresets();
    }
    this._ensureFlavorStartersInMemory();
  }

  _assertCompanyToolsWritable() {
    if (this._companyToolsCtx?.readOnly) {
      const err = new Error('Viewers have read-only access to company Tools & Setup.');
      err.code = 'viewer_read_only';
      throw err;
    }
  }

  async _persistCompanyToolsSync(payload = null) {
    const ctx = this._companyToolsCtx;
    if (!ctx || ctx.readOnly) return null;
    const bundle = payload || this.exportToolsAndSetupPayload();
    if (typeof ctx.onSyncSave !== 'function') {
      ctx.synced = true;
      return null;
    }
    const res = await ctx.onSyncSave(bundle, { teamId: ctx.teamId });
    if (this._companyToolsCtx === ctx && res?.ok !== false) {
      ctx.synced = true;
      if (res && typeof res === 'object') {
        if (res.updatedBy !== undefined) ctx.updatedBy = res.updatedBy;
        if (res.updatedByName !== undefined) ctx.updatedByName = res.updatedByName;
        if (res.updatedAt !== undefined) ctx.updatedAt = res.updatedAt;
      }
    }
    return res ?? null;
  }

  /**
   * Export the complete sanitized Tools & Setup bundle for company sync:
   * `{ version: 1, toolCribs: [...], activeToolCribIds: {...}, setupPresets: {...} }`.
   */
  exportToolsAndSetupPayload() {
    const toolCribs = Array.from(this._toolCribs.values()).map((c) => sanitizeToolCrib(c));
    const activeToolCribIds = {};
    for (const flavor of ['mill_3axis', 'lathe', 'mill_5axis', 'mill_turn']) {
      const id = this.getActiveToolCribId(flavor);
      if (id) activeToolCribIds[flavor] = id;
    }
    const setupPresets = sanitizeSetupPresets(this._setupPresets || {});
    return {
      version: 1,
      toolCribs,
      activeToolCribIds,
      setupPresets,
    };
  }

  /**
   * Return current company Tools & Setup sync status for Studio UI chrome.
   */
  getCompanyToolsStatus() {
    const ctx = this._companyToolsCtx;
    if (!ctx) {
      return {
        isCompanyMode: false,
        teamId: null,
        teamName: '',
        readOnly: false,
        synced: false,
        updatedBy: null,
        updatedByName: null,
        updatedAt: null,
      };
    }
    return {
      isCompanyMode: true,
      teamId: ctx.teamId,
      teamName: ctx.teamName,
      readOnly: Boolean(ctx.readOnly),
      synced: Boolean(ctx.synced),
      updatedBy: ctx.updatedBy || null,
      updatedByName: ctx.updatedByName || null,
      updatedAt: ctx.updatedAt || null,
    };
  }

  /**
   * Enter or update company-scoped Tools & Setup mode.
   * Local IndexedDB/localStorage is never mutated while company mode is active.
   */
  setCompanyToolsContext({ teamId, teamName = '', readOnly = false, onSyncSave = null } = {}) {
    const id = teamId ? String(teamId).trim() : '';
    if (!id) {
      return this.clearCompanyToolsContext();
    }
    if (!this._companyToolsCtx && !this._localToolsSnapshot) {
      this._captureLocalToolsSnapshot();
    }
    const prev = this._companyToolsCtx;
    const sameTeam = Boolean(prev && prev.teamId === id);
    this._companyToolsCtx = {
      teamId: id,
      teamName: String(teamName || 'Team').trim() || 'Team',
      readOnly: Boolean(readOnly),
      onSyncSave: typeof onSyncSave === 'function' ? onSyncSave : null,
      synced: sameTeam ? Boolean(prev.synced) : false,
      updatedBy: sameTeam ? prev.updatedBy : null,
      updatedByName: sameTeam ? prev.updatedByName : null,
      updatedAt: sameTeam ? prev.updatedAt : null,
    };
    this._emit({ type: 'company_tools_context', status: this.getCompanyToolsStatus() });
    return this.getCompanyToolsStatus();
  }

  /**
   * Apply a company's Tools & Setup bundle into memory without polluting local browser storage.
   * Supports canonical `{ version: 1, toolCribs, activeToolCribIds, setupPresets }`, partial bundles,
   * legacy single-crib payloads (`{ tools: [...] }`), and `null` (uninitialized company).
   */
  applyCompanyToolsAndSetup(teamId, payload, meta = {}) {
    const id = teamId ? String(teamId).trim() : '';
    if (!id) return false;

    if (this._companyToolsCtx) {
      if (this._companyToolsCtx.teamId !== id) {
        return false; // Ignore stale/cross-company payload
      }
      if (meta?.teamName) {
        this._companyToolsCtx.teamName = String(meta.teamName).trim() || this._companyToolsCtx.teamName;
      }
      if (meta?.readOnly !== undefined) {
        this._companyToolsCtx.readOnly = Boolean(meta.readOnly);
      }
    } else {
      if (!this._localToolsSnapshot) {
        this._captureLocalToolsSnapshot();
      }
      this._companyToolsCtx = {
        teamId: id,
        teamName: String(meta?.teamName || 'Team').trim() || 'Team',
        readOnly: Boolean(meta?.readOnly),
        onSyncSave: typeof meta?.onSyncSave === 'function' ? meta.onSyncSave : null,
        synced: false,
        updatedBy: null,
        updatedByName: null,
        updatedAt: null,
      };
    }

    const ctx = this._companyToolsCtx;

    if (payload === null || payload === undefined) {
      // Company has not synced Tools & Setup yet: restore user's local snapshot (never previous company's data!)
      this._restoreLocalToolsSnapshot();
      ctx.synced = false;
      ctx.updatedBy = null;
      ctx.updatedByName = null;
      ctx.updatedAt = null;
      this._emit({ type: 'company_tools_applied', teamId: ctx.teamId, synced: false, status: this.getCompanyToolsStatus() });
      return true;
    }

    this._toolCribs.clear();
    this._activeToolCribIds = {};

    if (payload && typeof payload === 'object') {
      if (Array.isArray(payload.toolCribs)) {
        for (const raw of payload.toolCribs) {
          if (!raw || typeof raw !== 'object') continue;
          const clean = sanitizeToolCrib(raw);
          this._toolCribs.set(clean.id, clean);
        }
        if (payload.activeToolCribIds && typeof payload.activeToolCribIds === 'object') {
          for (const [flavor, cribId] of Object.entries(payload.activeToolCribIds)) {
            if (typeof cribId === 'string' && this._toolCribs.has(cribId)) {
              this._activeToolCribIds[flavor] = cribId;
            }
          }
        }
      } else if (Array.isArray(payload.tools)) {
        // Backward compatibility with legacy single-crib payloads
        const clean = sanitizeToolCrib(payload);
        this._toolCribs.set(clean.id, clean);
        this._activeToolCribIds[clean.flavor] = clean.id;
      }
      this._setupPresets = sanitizeSetupPresets(payload.setupPresets || {});
    } else {
      this._setupPresets = createDefaultSetupPresets();
    }

    this._ensureFlavorStartersInMemory();

    ctx.synced = true;
    ctx.updatedBy = meta?.updatedBy ?? meta?.by?.id ?? null;
    ctx.updatedByName = meta?.updatedByName ?? meta?.by?.name ?? null;
    ctx.updatedAt = meta?.updatedAt ?? null;

    this._emit({ type: 'company_tools_applied', teamId: ctx.teamId, synced: true, status: this.getCompanyToolsStatus() });
    return true;
  }

  /**
   * Leave company mode (e.g. sign-out) and cleanly restore personal browser IndexedDB/localStorage Tools & Setup.
   */
  clearCompanyToolsContext() {
    this._companyToolsCtx = null;
    this._restoreLocalToolsSnapshot();
    const status = this.getCompanyToolsStatus();
    this._emit({ type: 'company_tools_cleared', status });
    return status;
  }

  /**
   * Explicitly seed/push the current in-memory Tools & Setup bundle to the active company.
   */
  async syncCurrentToCompany() {
    await this._ensureInit();
    if (!this._companyToolsCtx) {
      return { ok: false, reason: 'not_in_company_mode' };
    }
    this._assertCompanyToolsWritable();
    const payload = this.exportToolsAndSetupPayload();
    const response = await this._persistCompanyToolsSync(payload);
    const status = this.getCompanyToolsStatus();
    this._emit({ type: 'company_tools_synced', teamId: this._companyToolsCtx.teamId, status });
    return {
      ok: response?.ok !== false,
      payload,
      response,
      status,
    };
  }

  listToolCribs(flavor = null) {
    const all = Array.from(this._toolCribs.values()).map((c) => JSON.parse(JSON.stringify(c)));
    const filtered = flavor ? all.filter((c) => c.flavor === flavor) : all;
    return filtered.sort((a, b) => Number(Boolean(b.builtinStarter)) - Number(Boolean(a.builtinStarter)) || a.name.localeCompare(b.name));
  }

  getToolCrib(id) {
    const rec = this._toolCribs.get(id);
    return rec ? JSON.parse(JSON.stringify(rec)) : null;
  }

  getActiveToolCribId(flavor = 'mill_3axis') {
    const id = this._activeToolCribIds[flavor];
    if (id && this._toolCribs.has(id)) return id;
    const first = Array.from(this._toolCribs.values()).find((c) => c.flavor === flavor);
    return first ? first.id : null;
  }

  getActiveToolCrib(flavor = 'mill_3axis') {
    const id = this.getActiveToolCribId(flavor);
    return id ? this.getToolCrib(id) : null;
  }

  async setActiveToolCribId(flavor, id) {
    await this._ensureInit();
    this._assertCompanyToolsWritable();
    if (!this._toolCribs.has(id)) return null;
    this._activeToolCribIds[flavor] = id;
    if (this._companyToolsCtx) {
      await this._persistCompanyToolsSync();
    } else {
      await this._adapter.putState('activeToolCribIds', { ...this._activeToolCribIds });
      this._captureLocalToolsSnapshot();
    }
    this._emit({ type: 'tool_crib_active', flavor, id });
    return this.getToolCrib(id);
  }

  async saveToolCrib(rawCrib) {
    await this._ensureInit();
    this._assertCompanyToolsWritable();
    const clean = sanitizeToolCrib({ ...rawCrib, updatedAt: Date.now() });
    this._toolCribs.set(clean.id, clean);
    if (!this._activeToolCribIds[clean.flavor] || !this._toolCribs.has(this._activeToolCribIds[clean.flavor])) {
      this._activeToolCribIds[clean.flavor] = clean.id;
    }
    if (this._companyToolsCtx) {
      await this._persistCompanyToolsSync();
    } else {
      await this._adapter.putToolCrib(clean);
      await this._adapter.putState('activeToolCribIds', { ...this._activeToolCribIds });
      this._captureLocalToolsSnapshot();
    }
    const out = this.getToolCrib(clean.id);
    this._emit({ type: 'tool_crib_save', crib: out });
    return out;
  }

  async deleteToolCrib(id) {
    await this._ensureInit();
    this._assertCompanyToolsWritable();
    const existing = this._toolCribs.get(id);
    if (!existing) return false;
    const sameFlavor = Array.from(this._toolCribs.values()).filter((c) => c.flavor === existing.flavor);
    if (sameFlavor.length <= 1) {
      return false; // Always keep at least one crib per flavor
    }
    this._toolCribs.delete(id);
    if (this._activeToolCribIds[existing.flavor] === id) {
      const replacement = Array.from(this._toolCribs.values()).find((c) => c.flavor === existing.flavor);
      this._activeToolCribIds[existing.flavor] = replacement ? replacement.id : '';
    }
    if (this._companyToolsCtx) {
      await this._persistCompanyToolsSync();
    } else {
      await this._adapter.deleteToolCrib(id);
      await this._adapter.putState('activeToolCribIds', { ...this._activeToolCribIds });
      this._captureLocalToolsSnapshot();
    }
    this._emit({ type: 'tool_crib_delete', id, flavor: existing.flavor });
    return true;
  }

  async resetStarterToolCrib(flavor = 'mill_3axis') {
    await this._ensureInit();
    this._assertCompanyToolsWritable();
    const starter = createDefaultToolCribs().find((c) => c.flavor === flavor);
    if (!starter) return null;
    this._toolCribs.set(starter.id, starter);
    this._activeToolCribIds[flavor] = starter.id;
    if (this._companyToolsCtx) {
      await this._persistCompanyToolsSync();
    } else {
      await this._adapter.putToolCrib(starter);
      await this._adapter.putState('activeToolCribIds', { ...this._activeToolCribIds });
      this._captureLocalToolsSnapshot();
    }
    const out = this.getToolCrib(starter.id);
    this._emit({ type: 'tool_crib_save', crib: out });
    return out;
  }

  /**
   * Load the built-in physical shop preset crib (default: Internal Shop M80 VMC / MOCHA Crib)
   * and persist it locally or sync it to the active Company/Team workspace.
   */
  async loadShopPresetCrib(presetId = 'crib_shop_m80_mill_3axis') {
    await this._ensureInit();
    this._assertCompanyToolsWritable();
    const preset =
      presetId === 'crib_shop_m80_mill_3axis'
        ? createInternalShopM80MillCrib()
        : createDefaultToolCribs().find((c) => c.id === presetId);
    if (!preset) return null;
    this._toolCribs.set(preset.id, preset);
    this._activeToolCribIds[preset.flavor] = preset.id;
    if (this._companyToolsCtx) {
      await this._persistCompanyToolsSync();
    } else {
      await this._adapter.putToolCrib(preset);
      await this._adapter.putState('activeToolCribIds', { ...this._activeToolCribIds });
      this._captureLocalToolsSnapshot();
    }
    const out = this.getToolCrib(preset.id);
    this._emit({ type: 'tool_crib_save', crib: out });
    return out;
  }

  getSetupPresets() {
    return JSON.parse(JSON.stringify(this._setupPresets));
  }

  async saveSetupPresets(rawPresets) {
    await this._ensureInit();
    this._assertCompanyToolsWritable();
    this._setupPresets = sanitizeSetupPresets(rawPresets);
    if (this._companyToolsCtx) {
      await this._persistCompanyToolsSync();
    } else {
      await this._adapter.putState('setupPresets', this._setupPresets);
      this._captureLocalToolsSnapshot();
    }
    const out = this.getSetupPresets();
    this._emit({ type: 'setup_presets', presets: out });
    return out;
  }

  async resetSetupPresets() {
    await this._ensureInit();
    this._assertCompanyToolsWritable();
    this._setupPresets = createDefaultSetupPresets();
    if (this._companyToolsCtx) {
      await this._persistCompanyToolsSync();
    } else {
      await this._adapter.putState('setupPresets', this._setupPresets);
      this._captureLocalToolsSnapshot();
    }
    const out = this.getSetupPresets();
    this._emit({ type: 'setup_presets', presets: out });
    return out;
  }

  getStepProviderConfig() {
    return { ...this._stepProviderConfig };
  }

  async saveStepProviderConfig(patch = {}) {
    await this._ensureInit();
    const next = {
      ...this._stepProviderConfig,
      ...patch,
    };
    this._stepProviderConfig = {
      mode: ['none', 'url', 'local', 'mock'].includes(next.mode) ? next.mode : 'none',
      url: typeof next.url === 'string' ? next.url.trim() : '',
      localFileName: typeof next.localFileName === 'string' ? next.localFileName : '',
      localSha256: typeof next.localSha256 === 'string' ? next.localSha256 : '',
      cacheLocalWasm: next.cacheLocalWasm !== false,
      userDisconnected: next.mode === 'none' ? next.userDisconnected !== false : false,
    };
    await this._adapter.putState('stepProviderConfig', this._stepProviderConfig);
    try {
      if (typeof localStorage !== 'undefined') {
        localStorage.setItem(STEP_PROVIDER_STORAGE_KEY, JSON.stringify(this._stepProviderConfig));
      }
    } catch (_e) { /* ignore */ }
    const out = this.getStepProviderConfig();
    this._emit({ type: 'step_provider_config', config: out });
    return out;
  }

  async saveProviderWasmBlob(key, { name, bytes, sha256 }) {
    await this._ensureInit();
    const u8 = bytes instanceof Uint8Array ? bytes : new Uint8Array(bytes);
    await this._adapter.putProviderBlob(key, {
      name: String(name || 'provider.wasm'),
      bytes: u8,
      sha256: String(sha256 || ''),
      size: u8.byteLength,
      updatedAt: Date.now(),
    });
  }

  async getProviderWasmBlob(key) {
    await this._ensureInit();
    return this._adapter.getProviderBlob(key);
  }

  async deleteProviderWasmBlob(key) {
    await this._ensureInit();
    await this._adapter.deleteProviderBlob(key);
  }
}

export default ClearNCWorkspace;
