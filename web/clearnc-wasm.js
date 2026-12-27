/**
 * ClearNC Zero-Dependency WebAssembly Client Runtime
 *
 * In browser environments (`typeof Worker !== 'undefined'`), transparently executes
 * `clearnc.wasm` inside a dedicated ES-module Web Worker (`./clearnc-compiler-worker.js`)
 * with single-slot latest-wins compile coalescing and zero-copy ArrayBuffer transfers,
 * keeping the main UI thread responsive at 60fps during heavy volumetric / 5-axis compiles.
 *
 * In Node.js or restricted environments where Web Workers are unavailable or blocked,
 * falls back transparently to direct in-thread `WebAssembly` instantiation with zero
 * breaking changes to any exported function.
 */

export const CLEARNC_WASM_VERSION = '0.29.50';

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder('utf-8');
const assetQuery = new URL(import.meta.url).search;

const wasmUrlObj = new URL(`./clearnc.wasm${assetQuery}`, import.meta.url);
const examplesUrlObj = new URL(`./examples.json${assetQuery}`, import.meta.url);

/* ===== SHARED STATE ===== */

/** @type {'none' | 'worker' | 'direct'} */
let activeMode = 'none';
let workerDisabled = false;
let initReadyPromise = null;
let detectedClearncHttpServer = false;

/* ===== WORKER TRANSPORT STATE ===== */

/** @type {Worker | null} */
let compilerWorker = null;
let nextRpcId = 1;
/** @type {Map<number, { resolve: Function, reject: Function }>} */
const inflightRpcs = new Map();

/**
 * Dedicated lazily-initialized Web Worker for Exact 3D session & frame streaming.
 * Reuses `./clearnc-compiler-worker.js` so `compileFull` and `certify` on `compilerWorker`
 * can NEVER head-of-line block `exact_session_create`, `exact_eval_frame`,
 * `exact_step_deviation`, or `exact_session_free`.
 * @type {Worker | null}
 */
let exactWorker = null;
let exactWorkerDisabled = false;
let exactWorkerEpoch = 0;
/** @type {Promise<boolean> | null} */
let exactWorkerReadyPromise = null;
/** @type {Map<number, { resolve: Function, reject: Function, timer: any, type: string }>} */
const exactInflightRpcs = new Map();
/** @type {Map<number, { payload: any, workerSessionId: number, workerEpoch: number, rehydratePromise: Promise<number> | null }>} */
const exactSessionRegistry = new Map();
let nextFallbackExactSessionId = 100000;

export const DEFAULT_EXACT_WATCHDOG_TIMEOUTS = Object.freeze({
  init: 15000,
  preview: 15000,
  exact_session_create: 30000,
  exact_eval_frame: 30000,
  exact_step_deviation: 15000,
  exact_session_free: 5000,
});

const EXACT_WATCHDOG_TIMEOUT_ALIASES = Object.freeze({
  init: 'init',
  initMs: 'init',
  exact_session_create: 'exact_session_create',
  createExactSession: 'exact_session_create',
  createSessionMs: 'exact_session_create',
  exact_eval_frame: 'exact_eval_frame',
  evalExactFrame: 'exact_eval_frame',
  evalFrameMs: 'exact_eval_frame',
  exact_step_deviation: 'exact_step_deviation',
  computeExactStepDeviation: 'exact_step_deviation',
  stepDeviationMs: 'exact_step_deviation',
  exact_session_free: 'exact_session_free',
  freeExactSession: 'exact_session_free',
  freeSessionMs: 'exact_session_free',
});

let exactWatchdogTimeouts = { ...DEFAULT_EXACT_WATCHDOG_TIMEOUTS };

export function getExactWorkerTimeouts() {
  return { ...exactWatchdogTimeouts };
}

export function setExactWorkerTimeouts(overrides = null) {
  if (overrides === null) {
    exactWatchdogTimeouts = { ...DEFAULT_EXACT_WATCHDOG_TIMEOUTS };
    return getExactWorkerTimeouts();
  }
  if (typeof overrides !== 'object') {
    return getExactWorkerTimeouts();
  }
  for (const [rawKey, rawVal] of Object.entries(overrides)) {
    const key = EXACT_WATCHDOG_TIMEOUT_ALIASES[rawKey];
    if (!key) continue;
    if (rawVal === null) {
      exactWatchdogTimeouts[key] = DEFAULT_EXACT_WATCHDOG_TIMEOUTS[key];
    } else if (rawVal !== undefined) {
      const ms = Number(rawVal);
      if (Number.isFinite(ms) && ms >= 0) {
        exactWatchdogTimeouts[key] = ms;
      }
    }
  }
  return getExactWorkerTimeouts();
}

/* ===== DIRECT IN-THREAD FALLBACK STATE ===== */

/** @type {WebAssembly.Module | null} */
let directModule = null;
/** @type {WebAssembly.Instance | null} */
let directInstance = null;
/** @type {Promise<WebAssembly.Exports> | null} */
let directReadyPromise = null;

/* ===== SINGLE-SLOT LATEST-WINS COMPILE COALESCER ===== */

/** @type {{ type: string, payload: any, resolve: Function, reject: Function, superseded: boolean } | null} */
let activeCompile = null;
/** @type {{ type: string, payload: any, resolve: Function, reject: Function, superseded: boolean } | null} */
let pendingCompile = null;

function decodeJsonBuffer(buf) {
  if (!buf) return null;
  const view = buf instanceof Uint8Array ? buf : new Uint8Array(buf);
  return JSON.parse(textDecoder.decode(view));
}

function teardownWorker(reason) {
  const w = compilerWorker;
  compilerWorker = null;
  if (w) {
    try {
      w.terminate();
    } catch (_e) {
      /* ignore */
    }
  }
  const err = reason instanceof Error ? reason : new Error(String(reason || 'Compiler worker terminated'));
  for (const [, entry] of inflightRpcs) {
    entry.reject(err);
  }
  inflightRpcs.clear();
  if (activeMode === 'worker') {
    activeMode = 'none';
    initReadyPromise = null;
  }
}

function sendWorkerRpc(type, payload = undefined, extra = undefined, transfer = undefined) {
  return new Promise((resolve, reject) => {
    if (!compilerWorker) {
      reject(new Error('Compiler worker is not initialized'));
      return;
    }
    const id = nextRpcId++;
    inflightRpcs.set(id, { resolve, reject });
    try {
      const msg = {
        id,
        type,
        payload,
        wasmUrl: wasmUrlObj.href,
        ...(extra || {}),
      };
      if (Array.isArray(transfer) && transfer.length > 0) {
        compilerWorker.postMessage(msg, transfer);
      } else {
        compilerWorker.postMessage(msg);
      }
    } catch (err) {
      inflightRpcs.delete(id);
      reject(err);
    }
  });
}

async function initWorkerBackend() {
  if (workerDisabled || typeof Worker === 'undefined') {
    return false;
  }

  let worker;
  try {
    const workerUrl = new URL(`./clearnc-compiler-worker.js${assetQuery}`, import.meta.url);
    worker = new Worker(workerUrl, { type: 'module' });
  } catch (_err) {
    workerDisabled = true;
    return false;
  }

  compilerWorker = worker;

  worker.addEventListener('message', (event) => {
    const msg = event.data || {};
    const entry = inflightRpcs.get(msg.id);
    if (!entry) return;
    inflightRpcs.delete(msg.id);
    if (msg.type === 'error') {
      entry.reject(new Error(msg.error || 'Compiler worker error'));
    } else {
      entry.resolve(msg);
    }
  });

  worker.addEventListener('error', (event) => {
    const detail = event?.message || 'Compiler worker runtime error';
    teardownWorker(new Error(detail));
  });

  worker.addEventListener('messageerror', () => {
    teardownWorker(new Error('Compiler worker message serialization error'));
  });

  try {
    await sendWorkerRpc('init');
    activeMode = 'worker';
    return true;
  } catch (_err) {
    teardownWorker(_err);
    workerDisabled = true;
    return false;
  }
}

function teardownExactWorker(reason, { respawn = false } = {}) {
  const w = exactWorker;
  exactWorker = null;
  exactWorkerReadyPromise = null;
  if (w) {
    try {
      w.terminate();
    } catch (_e) {
      /* ignore */
    }
  }
  const err = reason instanceof Error ? reason : new Error(String(reason || 'Exact 3D worker terminated'));
  const pendingEntries = Array.from(exactInflightRpcs.values());
  exactInflightRpcs.clear();
  for (const entry of pendingEntries) {
    if (entry.timer !== null && entry.timer !== undefined) {
      clearTimeout(entry.timer);
    }
    entry.reject(err);
  }
  if (respawn && !workerDisabled && !exactWorkerDisabled && typeof Worker !== 'undefined') {
    // Proactively spawn a fresh exactWorker so subsequent frames/setups recover immediately.
    initExactWorkerBackend().catch(() => {});
  }
}

function resolveExactRpcTimeoutMs(type, overrideMs) {
  if (overrideMs !== undefined) {
    const ms = Number(overrideMs);
    return Number.isFinite(ms) && ms >= 0 ? ms : 0;
  }
  const configured = exactWatchdogTimeouts[type];
  return Number.isFinite(configured) && configured >= 0 ? configured : 0;
}

function sendExactWorkerRpc(type, payload = undefined, extra = undefined, transfer = undefined, opts = undefined) {
  return new Promise((resolve, reject) => {
    const targetWorker = exactWorker;
    if (!targetWorker) {
      reject(new Error('Exact 3D worker is not initialized'));
      return;
    }
    const id = nextRpcId++;
    const timeoutMs = resolveExactRpcTimeoutMs(type, opts?.timeoutMs);
    let timer = null;
    if (timeoutMs > 0) {
      timer = setTimeout(() => {
        const current = exactInflightRpcs.get(id);
        if (!current || exactWorker !== targetWorker) return;
        const shouldRespawn = type !== 'init';
        const err = new Error(
          `Exact 3D worker timed out after ${timeoutMs}ms during ${type}${shouldRespawn ? '; terminating and respawning worker' : ''}`
        );
        err.code = 'EXACT_WORKER_TIMEOUT';
        err.rpcType = type;
        err.timeoutMs = timeoutMs;
        err.workerRespawned = shouldRespawn;
        err._exactWarnLogged = true;
        console.warn('[ClearNC Exact3D]', err.message);
        teardownExactWorker(err, { respawn: shouldRespawn });
      }, timeoutMs);
    }
    exactInflightRpcs.set(id, { resolve, reject, timer, type });
    try {
      const msg = {
        id,
        type,
        payload,
        wasmUrl: wasmUrlObj.href,
        ...(extra || {}),
      };
      if (Array.isArray(transfer) && transfer.length > 0) {
        targetWorker.postMessage(msg, transfer);
      } else {
        targetWorker.postMessage(msg);
      }
    } catch (err) {
      const entry = exactInflightRpcs.get(id);
      if (entry?.timer !== null && entry?.timer !== undefined) {
        clearTimeout(entry.timer);
      }
      exactInflightRpcs.delete(id);
      reject(err);
    }
  });
}

async function initExactWorkerBackend() {
  if (workerDisabled || exactWorkerDisabled || typeof Worker === 'undefined') {
    return false;
  }
  if (exactWorker && exactWorkerReadyPromise) {
    return exactWorkerReadyPromise;
  }

  exactWorkerReadyPromise = (async () => {
    let worker;
    try {
      const workerUrl = new URL(`./clearnc-compiler-worker.js${assetQuery}`, import.meta.url);
      worker = new Worker(workerUrl, { type: 'module' });
    } catch (_err) {
      exactWorkerDisabled = true;
      exactWorkerReadyPromise = null;
      return false;
    }

    exactWorker = worker;
    exactWorkerEpoch += 1;

    worker.addEventListener('message', (event) => {
      if (exactWorker !== worker) return;
      const msg = event.data || {};
      const entry = exactInflightRpcs.get(msg.id);
      if (!entry) return;
      if (entry.timer !== null && entry.timer !== undefined) {
        clearTimeout(entry.timer);
      }
      exactInflightRpcs.delete(msg.id);
      if (msg.type === 'error') {
        entry.reject(new Error(msg.error || 'Exact 3D worker error'));
      } else {
        entry.resolve(msg);
      }
    });

    worker.addEventListener('error', (event) => {
      if (exactWorker !== worker) return;
      const detail = event?.message || 'Exact 3D worker runtime error';
      const err = new Error(detail);
      err.code = 'EXACT_WORKER_RESET';
      err.workerRespawned = false;
      teardownExactWorker(err, { respawn: false });
    });

    worker.addEventListener('messageerror', () => {
      if (exactWorker !== worker) return;
      const err = new Error('Exact 3D worker message serialization error');
      err.code = 'EXACT_WORKER_RESET';
      err.workerRespawned = false;
      teardownExactWorker(err, { respawn: false });
    });

    try {
      await sendExactWorkerRpc('init');
      return exactWorker === worker;
    } catch (_err) {
      if (exactWorker === worker) {
        teardownExactWorker(_err, { respawn: false });
      }
      exactWorkerDisabled = true;
      return false;
    }
  })();

  return exactWorkerReadyPromise;
}

async function resolveWorkerSessionId(clientSessionId) {
  const sid = clientSessionId >>> 0;
  const entry = exactSessionRegistry.get(sid);
  if (!entry) return sid;
  if (entry.workerEpoch === exactWorkerEpoch && entry.workerSessionId > 0) {
    return entry.workerSessionId;
  }
  if (!entry.rehydratePromise) {
    const targetEpoch = exactWorkerEpoch;
    entry.rehydratePromise = (async () => {
      const res = await sendExactWorkerRpc('exact_session_create', entry.payload);
      if (res?.unsupported || !res?.sessionId) {
        throw new Error('Failed to re-create Exact 3D session after worker respawn');
      }
      const nextWorkerSid = res.sessionId >>> 0;
      if (exactSessionRegistry.get(sid) === entry && exactWorkerEpoch === targetEpoch) {
        entry.workerSessionId = nextWorkerSid;
        entry.workerEpoch = targetEpoch;
      }
      return nextWorkerSid;
    })().finally(() => {
      entry.rehydratePromise = null;
    });
  }
  return entry.rehydratePromise;
}

/* ===== DIRECT IN-THREAD WASM FALLBACK ===== */

function validateDirectExports(ex) {
  if (
    !ex ||
    !ex.memory ||
    typeof ex.clearnc_alloc !== 'function' ||
    typeof ex.clearnc_free !== 'function' ||
    typeof ex.clearnc_result_ptr !== 'function' ||
    typeof ex.clearnc_result_len !== 'function' ||
    typeof ex.clearnc_schema !== 'function' ||
    typeof ex.clearnc_validate !== 'function' ||
    typeof ex.clearnc_compile !== 'function' ||
    typeof ex.clearnc_simulate !== 'function'
  ) {
    throw new Error('Invalid clearnc.wasm exports');
  }
}

async function loadWasmBytesDirect() {
  if (wasmUrlObj.protocol === 'file:' && typeof process !== 'undefined' && process.versions?.node) {
    const fsMod = await import('node:fs/promises');
    const urlMod = await import('node:url');
    const buf = await fsMod.readFile(urlMod.fileURLToPath(wasmUrlObj));
    return new Uint8Array(buf.buffer, buf.byteOffset, buf.byteLength);
  }
  const resp = await fetch(wasmUrlObj);
  if (!resp.ok) {
    throw new Error(`Failed to fetch ${wasmUrlObj.href}: HTTP ${resp.status}`);
  }
  return new Uint8Array(await resp.arrayBuffer());
}

async function initDirectWasm() {
  if (directInstance) {
    if (!compilerWorker) activeMode = 'direct';
    return directInstance.exports;
  }
  if (directModule) {
    const instance = await WebAssembly.instantiate(directModule, {});
    validateDirectExports(instance.exports);
    directInstance = instance;
    if (!compilerWorker) activeMode = 'direct';
    return instance.exports;
  }
  if (!directReadyPromise) {
    directReadyPromise = (async () => {
      const bytes = await loadWasmBytesDirect();
      const module = await WebAssembly.compile(bytes);
      const instance = await WebAssembly.instantiate(module, {});
      validateDirectExports(instance.exports);
      directModule = module;
      directInstance = instance;
      if (!compilerWorker) activeMode = 'direct';
      return instance.exports;
    })().catch((err) => {
      directReadyPromise = null;
      directModule = null;
      directInstance = null;
      throw err;
    });
  }
  return directReadyPromise;
}

function readDirectResultJson(ex) {
  const ptr = ex.clearnc_result_ptr() >>> 0;
  const len = ex.clearnc_result_len() >>> 0;
  const slice = new Uint8Array(ex.memory.buffer, ptr, len);
  return JSON.parse(textDecoder.decode(slice));
}

async function callDirectJsonExport(fnName, payload) {
  const ex = await initDirectWasm();
  const encoded = textEncoder.encode(JSON.stringify(payload ?? {}));
  const len = encoded.length;
  let ptr = 0;
  let trapped = false;
  try {
    ptr = len > 0 ? (ex.clearnc_alloc(len) >>> 0) : 0;
    if (len > 0) {
      new Uint8Array(ex.memory.buffer, ptr, len).set(encoded);
    }
    const status = ex[fnName](ptr, len) | 0;
    const result = readDirectResultJson(ex);
    if (status !== 0 && result && result.error) {
      throw new Error(result.error);
    }
    return result;
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      trapped = true;
      directInstance = null;
    }
    throw err;
  } finally {
    if (ptr && len > 0 && !trapped) {
      try {
        ex.clearnc_free(ptr, len);
      } catch (_freeErr) {
        directInstance = null;
      }
    }
  }
}

/* ===== PUBLIC INITIALIZATION ===== */

/**
 * Initialize ClearNC WASM runtime once (prefers background Web Worker in browsers;
 * transparently falls back to direct in-thread WebAssembly when Workers are unavailable).
 */
export async function initWasm() {
  if (!initReadyPromise) {
    initReadyPromise = (async () => {
      const okWorker = await initWorkerBackend();
      if (okWorker) {
        return { mode: 'worker' };
      }
      return await initDirectWasm();
    })().catch((err) => {
      initReadyPromise = null;
      throw err;
    });
  }
  return initReadyPromise;
}

export const initClearncWasm = initWasm;

export function isUsingWorker() {
  return activeMode === 'worker' && Boolean(compilerWorker);
}

export function isUsingExactWorker() {
  return Boolean(exactWorker);
}

/**
 * Returns true if the page was served by `clearnc serve` (detected cleanly via the
 * `X-ClearNC-Server` response header on the `examples.json` fetch, with zero extra requests
 * and zero 404 console errors on static hosts).
 */
export function hasClearncHttpServer() {
  return detectedClearncHttpServer;
}

export function terminateWorker() {
  if (pendingCompile) {
    pendingCompile.resolve({ superseded: true });
    pendingCompile = null;
  }
  if (activeCompile) {
    activeCompile.superseded = true;
  }
  if (pendingExactEval) {
    pendingExactEval.resolve(null);
    pendingExactEval = null;
  }
  exactSessionRegistry.clear();
  exactWorkerDisabled = false;
  teardownExactWorker(new Error('Exact 3D worker terminated by caller'), { respawn: false });
  teardownWorker(new Error('Compiler worker terminated by caller'));
}

/* ===== COALESCED COMPILE EXECUTION ===== */

function normalizeCompilePayload(payload) {
  if (!payload || typeof payload !== 'object') return payload;
  if (!payload.tool_setup || typeof payload.tool_setup !== 'object') return payload;
  const ts = payload.tool_setup;
  const overrides = {};
  if (ts.tool_referenced_overrides instanceof Map) {
    for (const [k, v] of ts.tool_referenced_overrides.entries()) {
      if (k && typeof v === 'boolean') overrides[k] = v;
    }
  } else if (ts.tool_referenced_overrides && typeof ts.tool_referenced_overrides === 'object') {
    for (const [k, v] of Object.entries(ts.tool_referenced_overrides)) {
      if (k && typeof v === 'boolean') overrides[k] = v;
    }
  }
  return {
    ...payload,
    tool_setup: {
      include_all_tools: Boolean(ts.include_all_tools),
      tool_referenced_overrides: overrides,
    },
  };
}

async function executeRawCompileJob(type, rawPayload) {
  await initWasm();
  const payload = normalizeCompilePayload(rawPayload);

  if (activeMode === 'worker' && compilerWorker) {
    return await sendWorkerRpc(type, payload);
  }

  // Direct in-thread fallback
  if (type === 'compile') {
    const t0 = performance.now();
    const data = await callDirectJsonExport('clearnc_compile', payload);
    return { directData: data, elapsedMs: performance.now() - t0 };
  }

  if (type === 'compileFull') {
    const t0 = performance.now();
    const source = String(payload?.source ?? '');
    const validateResult = await callDirectJsonExport('clearnc_validate', { source });
    const compileResult = await callDirectJsonExport('clearnc_compile', payload);
    let simulateResult = null;
    if (!compileResult?.simulation && source.trim()) {
      try {
        simulateResult = await callDirectJsonExport('clearnc_simulate', {
          source,
          optimize_tool_changes: payload?.optimize_tool_changes,
          resolution: payload?.resolution,
          pickup_mode: payload?.pickup_mode,
          has_probe: payload?.has_probe,
        });
      } catch (_simErr) {
        simulateResult = null;
      }
    }
    return {
      directFull: {
        validate: validateResult,
        compile: compileResult,
        simulate: simulateResult,
        elapsedMs: performance.now() - t0,
      },
    };
  }

  throw new Error(`Unsupported coalesced compile job type "${type}"`);
}

function finalizeCompileResponse(job, rawMsg) {
  if (job.type === 'compile') {
    if (rawMsg.directData !== undefined) return rawMsg.directData;
    if (rawMsg.decodedInWorker) return rawMsg.data;
    return decodeJsonBuffer(rawMsg.rawBuffer);
  }

  if (job.type === 'compileFull') {
    if (rawMsg.directFull !== undefined) return rawMsg.directFull;
    if (rawMsg.decodedInWorker) {
      return {
        validate: rawMsg.validateData ?? null,
        compile: rawMsg.compileData ?? null,
        simulate: rawMsg.simulateData ?? null,
        elapsedMs: rawMsg.elapsedMs ?? 0,
      };
    }
    return {
      validate: decodeJsonBuffer(rawMsg.validateBuffer),
      compile: decodeJsonBuffer(rawMsg.compileBuffer),
      simulate: rawMsg.simulateBuffer ? decodeJsonBuffer(rawMsg.simulateBuffer) : null,
      elapsedMs: rawMsg.elapsedMs ?? 0,
    };
  }

  return rawMsg.data ?? decodeJsonBuffer(rawMsg.rawBuffer);
}

function startCompileJob(job) {
  activeCompile = job;
  executeRawCompileJob(job.type, job.payload).then(
    (rawMsg) => {
      const finished = activeCompile;
      const next = pendingCompile;
      activeCompile = null;
      pendingCompile = null;

      // Immediately dispatch the single newest waiting compile before parsing/resolving
      // so the background worker never sits idle between back-to-back edits.
      if (next) {
        startCompileJob(next);
      }

      if (finished.superseded) {
        // Discard stale buffers with zero JSON.parse cost on the main thread.
        finished.resolve({ superseded: true });
        return;
      }

      try {
        finished.resolve(finalizeCompileResponse(finished, rawMsg));
      } catch (parseErr) {
        finished.reject(parseErr);
      }
    },
    (err) => {
      const finished = activeCompile;
      const next = pendingCompile;
      activeCompile = null;
      pendingCompile = null;

      if (next) {
        startCompileJob(next);
      }

      if (finished.superseded) {
        finished.resolve({ superseded: true });
        return;
      }

      finished.reject(err);
    }
  );
}

function enqueueCoalescedCompile(type, payload) {
  return new Promise((resolve, reject) => {
    const job = { type, payload, resolve, reject, superseded: false };

    if (!activeCompile) {
      startCompileJob(job);
      return;
    }

    // Single-slot latest-wins coalescing:
    // Mark in-flight compile superseded and replace any waiting pending compile.
    activeCompile.superseded = true;
    if (pendingCompile) {
      pendingCompile.superseded = true;
      pendingCompile.resolve({ superseded: true });
    }
    pendingCompile = job;
  });
}

/* ===== PUBLIC RPC EXPORTS ===== */

let _cachedSchema = null;

export async function getSchema({ forceRefresh = false } = {}) {
  if (!forceRefresh && _cachedSchema) return _cachedSchema;
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('schema');
    _cachedSchema = decodeJsonBuffer(res.rawBuffer);
    return _cachedSchema;
  }
  const ex = await initDirectWasm();
  const status = ex.clearnc_schema() | 0;
  const result = readDirectResultJson(ex);
  if (status !== 0 && result && result.error) {
    throw new Error(result.error);
  }
  _cachedSchema = result;
  return result;
}

export async function listMachines(opts = undefined) {
  const schema = await getSchema(opts);
  return Array.isArray(schema?.machines) ? schema.machines : [];
}

export async function getVersion() {
  const schema = await getSchema();
  return schema?.engine_version ?? null;
}

export async function getExamples() {
  if (examplesUrlObj.protocol === 'file:' && typeof process !== 'undefined' && process.versions?.node) {
    const fsMod = await import('node:fs/promises');
    const urlMod = await import('node:url');
    return JSON.parse(await fsMod.readFile(urlMod.fileURLToPath(examplesUrlObj), 'utf8'));
  }
  const resp = await fetch(examplesUrlObj);
  if (!resp.ok) {
    throw new Error(`Failed to fetch ${examplesUrlObj.href}: HTTP ${resp.status}`);
  }
  if (resp.headers?.get?.('X-ClearNC-Server')) {
    detectedClearncHttpServer = true;
  }
  return await resp.json();
}

export const listExamples = getExamples;

export async function validate(req) {
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('validate', req);
    return decodeJsonBuffer(res.rawBuffer);
  }
  return callDirectJsonExport('clearnc_validate', req);
}

/**
 * Fast Stage-1 preview (stock + toolpaths + validation only; ZERO voxel sim, ZERO CSG,
 * ZERO G-code post/replay/verify). Dispatched on the dedicated fast `exactWorker` so a slow
 * background `compileFull` on `compilerWorker` can NEVER block instant raw-stock display.
 * Returns `null` gracefully if the loaded WASM binary does not export `clearnc_preview`.
 */
export async function preview(req) {
  await initWasm();
  const payload = normalizeCompilePayload(req ?? {});
  if (activeMode === 'worker' && (await initExactWorkerBackend()) && exactWorker) {
    const res = await sendExactWorkerRpc('preview', payload);
    if (res?.unsupported) return null;
    if (res?.decodedInWorker) return res.data ?? null;
    return res?.rawBuffer ? decodeJsonBuffer(res.rawBuffer) : null;
  }
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('preview', payload);
    if (res?.unsupported) return null;
    if (res?.decodedInWorker) return res.data ?? null;
    return res?.rawBuffer ? decodeJsonBuffer(res.rawBuffer) : null;
  }
  const ex = await initDirectWasm();
  if (typeof ex.clearnc_preview !== 'function') {
    return null;
  }
  return callDirectJsonExport('clearnc_preview', payload);
}

/**
 * Compile a ClearNC program. Uses single-slot latest-wins coalescing by default so
 * rapid edits never build a worker backlog. Superseded requests resolve cleanly with
 * `{ superseded: true }`.
 */
export async function compile(req, { coalesce = true } = {}) {
  if (!coalesce) {
    const raw = await executeRawCompileJob('compile', req);
    return finalizeCompileResponse({ type: 'compile' }, raw);
  }
  return enqueueCoalescedCompile('compile', req);
}

export const compileProgram = compile;

/**
 * Run atomic validate + compile (+ optional fallback simulate) in a single off-main-thread
 * worker roundtrip with single-slot latest-wins coalescing.
 * Resolves to `{ validate, compile, simulate, elapsedMs }` or `{ superseded: true }`.
 */
export async function compileFull(req, { coalesce = true } = {}) {
  if (!coalesce) {
    const raw = await executeRawCompileJob('compileFull', req);
    return finalizeCompileResponse({ type: 'compileFull' }, raw);
  }
  return enqueueCoalescedCompile('compileFull', req);
}

export async function simulate(req) {
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('simulate', req);
    if (res.decodedInWorker) return res.data;
    return decodeJsonBuffer(res.rawBuffer);
  }
  return callDirectJsonExport('clearnc_simulate', req);
}

/**
 * Run formal safety certification in WASM (`clearnc_certify`).
 * Returns `CertificationReport` or `null` gracefully if the loaded WASM binary
 * does not export `clearnc_certify`.
 */
export async function certify(req) {
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('certify', req);
    if (res?.unsupported || !res?.rawBuffer) return null;
    return decodeJsonBuffer(res.rawBuffer);
  }
  const ex = await initDirectWasm();
  if (typeof ex.clearnc_certify !== 'function') {
    return null;
  }
  return callDirectJsonExport('clearnc_certify', req);
}

/**
 * Compile and simulate an ordered multi-program manufacturing chain (e.g. Op 1 Lathe → Op 2 VMC Mill),
 * handing off exact finished turned stock into downstream 3-axis milling and cross-checking
 * standalone revolved stock declarations.
 */
export async function compileChain(req) {
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('compileChain', req);
    if (res?.unsupported) {
      throw new Error('Loaded clearnc.wasm does not export clearnc_compile_chain');
    }
    if (res?.decodedInWorker) return res.data;
    return decodeJsonBuffer(res.rawBuffer);
  }
  const ex = await initDirectWasm();
  if (typeof ex.clearnc_compile_chain !== 'function') {
    throw new Error('Loaded clearnc.wasm does not export clearnc_compile_chain');
  }
  return callDirectJsonExport('clearnc_compile_chain', req);
}

/**
 * Verify an arbitrary external G-code program (`.nc`/`.tap`/`.mpf`) via
 * `POST /api/verify-nc` when running under `clearnc serve`, or `clearnc_verify_nc` in WASM.
 */
export async function verifyNc(req) {
  if (hasClearncHttpServer()) {
    const resp = await fetch(new URL('/api/verify-nc', window.location.origin), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(req ?? {}),
    });
    const data = await resp.json().catch(() => null);
    if (!resp.ok) {
      throw new Error(data?.error || `HTTP ${resp.status} verifying external NC`);
    }
    return data;
  }
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('verifyNc', req);
    if (res?.unsupported) {
      throw new Error('Loaded clearnc.wasm does not export clearnc_verify_nc (rebuild WASM or run under clearnc serve).');
    }
    if (res?.decodedInWorker) return res.data;
    return decodeJsonBuffer(res.rawBuffer);
  }
  const ex = await initDirectWasm();
  if (typeof ex.clearnc_verify_nc !== 'function') {
    throw new Error('Loaded clearnc.wasm does not export clearnc_verify_nc (rebuild WASM or run under clearnc serve).');
  }
  return callDirectJsonExport('clearnc_verify_nc', req);
}

/**
 * Register one or more custom shop `MachineProfile` JSON objects via
 * `POST /api/machines/custom` when running under `clearnc serve`, or
 * `clearnc_register_custom_machine` in WASM. Automatically invalidates cached schema/machines.
 */
export async function registerCustomMachine(profile) {
  const payload = profile ?? {};
  let result;
  if (hasClearncHttpServer()) {
    const resp = await fetch(new URL('/api/machines/custom', window.location.origin), {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(payload),
    });
    const data = await resp.json().catch(() => null);
    if (!resp.ok) {
      throw new Error(data?.error || `HTTP ${resp.status} registering custom machine`);
    }
    result = data;
  } else {
    await initWasm();
    if (activeMode === 'worker' && compilerWorker) {
      const res = await sendWorkerRpc('registerCustomMachine', payload);
      if (res?.unsupported) {
        throw new Error('Loaded clearnc.wasm does not export clearnc_register_custom_machine (rebuild WASM or run under clearnc serve).');
      }
      result = decodeJsonBuffer(res.rawBuffer);
    } else {
      const ex = await initDirectWasm();
      if (typeof ex.clearnc_register_custom_machine !== 'function') {
        throw new Error('Loaded clearnc.wasm does not export clearnc_register_custom_machine (rebuild WASM or run under clearnc serve).');
      }
      result = await callDirectJsonExport('clearnc_register_custom_machine', payload);
    }
  }
  _cachedSchema = null;
  return result;
}

export async function formatProgram(source, opts = {}) {
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('format', { source, ...(opts || {}) });
    return res.data;
  }
  const { formatClearNCSource } = await import(`./clearnc-editor.js${assetQuery}`);
  return formatClearNCSource(source, opts);
}

/* ===== EXACT 3D BINARY SESSION & SINGLE-FLIGHT FRAME COALESCER (v0.25.0) ===== */

export const EXACT_FRAME_MAGIC = 0x434e4345; // "CNCE"
export const EXACT_FRAME_VERSION = 1;
export const EXACT_FRAME_VERSION_V2 = 2;
export const EXACT_FRAME_HEADER_BYTES = 32;
export const EXACT_FRAME_FLAG_PROVENANCE = 8;

/** @type {{ params: any, resolve: Function, reject: Function } | null} */
let activeExactEval = null;
/** @type {{ params: any, resolve: Function, reject: Function } | null} */
let pendingExactEval = null;

function copyDirectExactBinary(ex, ptr) {
  const len = typeof ex.clearnc_exact_last_len === 'function' ? (ex.clearnc_exact_last_len() >>> 0) : 0;
  const p = ptr >>> 0;
  const out = new Uint8Array(len);
  if (p && len > 0) {
    out.set(new Uint8Array(ex.memory.buffer, p, len));
  }
  return out.buffer;
}

async function executeRawExactEval(params) {
  await initWasm();
  if (activeMode === 'worker' && (await initExactWorkerBackend()) && exactWorker) {
    const workerSessionId = await resolveWorkerSessionId(params.sessionId);
    const res = await sendExactWorkerRpc('exact_eval_frame', {
      ...params,
      sessionId: workerSessionId,
    });
    if (res?.unsupported || !res?.buffer) return null;
    return res.buffer;
  }
  const ex = await initDirectWasm();
  if (typeof ex.clearnc_exact_eval_frame !== 'function') {
    return null;
  }
  try {
    const ptr = ex.clearnc_exact_eval_frame(
      params.sessionId >>> 0,
      params.setupIdx >>> 0,
      params.segIdx >>> 0,
      Number.isFinite(Number(params.frac)) ? Number(params.frac) : 0,
      params.includeFeatures ? 1 : 0
    ) >>> 0;
    return copyDirectExactBinary(ex, ptr);
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      directInstance = null;
    }
    throw err;
  }
}

function finishExactEvalJob(job, ok, value) {
  if (activeExactEval === job) {
    const next = pendingExactEval;
    activeExactEval = null;
    pendingExactEval = null;
    if (next) {
      startExactEvalJob(next);
    }
  }
  if (ok) {
    job.resolve(value);
  } else {
    job.reject(value);
  }
}

function startExactEvalJob(job) {
  activeExactEval = job;
  executeRawExactEval(job.params).then(
    (buffer) => finishExactEvalJob(job, true, buffer),
    (err) => finishExactEvalJob(job, false, err)
  );
}

/**
 * Create a stateful exact 3D playback session in WASM (Plan or G-Code Replay mode).
 * Returns `{ sessionId, setupCount }`.
 */
export async function createExactSession(req) {
  await initWasm();
  const payload = normalizeCompilePayload(req ?? {});
  if (activeMode === 'worker' && (await initExactWorkerBackend()) && exactWorker) {
    const epochAtCreate = exactWorkerEpoch;
    const res = await sendExactWorkerRpc('exact_session_create', payload);
    if (res?.unsupported) {
      return { sessionId: 0, setupCount: 0, unsupported: true };
    }
    const workerSessionId = res.sessionId >>> 0;
    let clientSessionId = workerSessionId;
    if (clientSessionId > 0) {
      if (exactSessionRegistry.has(clientSessionId)) {
        clientSessionId = nextFallbackExactSessionId++;
        while (exactSessionRegistry.has(clientSessionId)) {
          clientSessionId = nextFallbackExactSessionId++;
        }
      }
      exactSessionRegistry.set(clientSessionId, {
        payload,
        workerSessionId,
        workerEpoch: epochAtCreate,
        rehydratePromise: null,
      });
    }
    return {
      sessionId: clientSessionId,
      setupCount: res.setupCount >>> 0,
    };
  }

  const ex = await initDirectWasm();
  if (typeof ex.clearnc_exact_session_create !== 'function') {
    return { sessionId: 0, setupCount: 0, unsupported: true };
  }
  const encoded = textEncoder.encode(JSON.stringify(payload));
  const len = encoded.length;
  let ptr = 0;
  let trapped = false;
  try {
    ptr = len > 0 ? (ex.clearnc_alloc(len) >>> 0) : 0;
    if (len > 0) {
      new Uint8Array(ex.memory.buffer, ptr, len).set(encoded);
    }
    const sessionId = ex.clearnc_exact_session_create(ptr, len) >>> 0;
    if (!sessionId) {
      const errObj = readDirectResultJson(ex);
      throw new Error(errObj?.error || 'clearnc_exact_session_create failed');
    }
    let setupCount = 0;
    if (typeof ex.clearnc_exact_session_setup_count === 'function') {
      setupCount = ex.clearnc_exact_session_setup_count(sessionId) >>> 0;
    } else {
      const meta = readDirectResultJson(ex);
      setupCount = Number(meta?.setup_count) || 0;
    }
    return { sessionId, setupCount };
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      trapped = true;
      directInstance = null;
    }
    throw err;
  } finally {
    if (ptr && len > 0 && !trapped) {
      try {
        ex.clearnc_free(ptr, len);
      } catch (_freeErr) {
        directInstance = null;
      }
    }
  }
}

/**
 * Evaluate exact 3D frame binary buffer at `(setupIdx, segIdx, frac)` with single-flight
 * latest-frame coalescing so rapid scrubbing / 16x playback drops superseded pending frames
 * and never builds a worker backlog.
 * Returns `Promise<ArrayBuffer | null>` (`null` when superseded before dispatch or unsupported).
 */
export function evalExactFrame(sessionId, setupIdx, segIdx, frac = 0, includeFeatures = 0) {
  const params = {
    sessionId: sessionId >>> 0,
    setupIdx: setupIdx >>> 0,
    segIdx: segIdx >>> 0,
    frac: Number.isFinite(Number(frac)) ? Number(frac) : 0,
    includeFeatures: includeFeatures ? 1 : 0,
  };
  return new Promise((resolve, reject) => {
    const job = { params, resolve, reject };
    if (!activeExactEval) {
      startExactEvalJob(job);
      return;
    }
    if (pendingExactEval) {
      pendingExactEval.resolve(null);
    }
    pendingExactEval = job;
  });
}

/**
 * Compute true 3D STEP signed-distance deviation heatmap in WASM across any setup.
 * Returns `Promise<ArrayBuffer | null>` containing an `ExactFrameBinary` with `flags & 4`.
 */
export async function computeExactStepDeviation(
  sessionId,
  setupIdx,
  segIdx,
  stepTrisFloat32,
  tolMm = 0.05
) {
  await initWasm();
  let f32;
  if (stepTrisFloat32 instanceof Float32Array) {
    // Copy into an owned Float32Array before transferring so caller's buffer stays intact
    f32 = new Float32Array(stepTrisFloat32);
  } else if (stepTrisFloat32 instanceof ArrayBuffer) {
    f32 = new Float32Array(stepTrisFloat32.slice(0));
  } else if (ArrayBuffer.isView(stepTrisFloat32)) {
    f32 = new Float32Array(
      stepTrisFloat32.buffer.slice(
        stepTrisFloat32.byteOffset,
        stepTrisFloat32.byteOffset + stepTrisFloat32.byteLength
      )
    );
  } else if (Array.isArray(stepTrisFloat32)) {
    f32 = new Float32Array(stepTrisFloat32);
  } else {
    f32 = new Float32Array(0);
  }

  if (activeMode === 'worker' && (await initExactWorkerBackend()) && exactWorker) {
    const workerSessionId = await resolveWorkerSessionId(sessionId);
    const res = await sendExactWorkerRpc(
      'exact_step_deviation',
      {
        sessionId: workerSessionId,
        setupIdx: setupIdx >>> 0,
        segIdx: segIdx >>> 0,
        stepTris: f32,
        tolMm: Number.isFinite(Number(tolMm)) ? Number(tolMm) : 0.05,
      },
      undefined,
      f32.byteLength > 0 ? [f32.buffer] : undefined
    );
    if (res?.unsupported || !res?.buffer) return null;
    return res.buffer;
  }

  const ex = await initDirectWasm();
  if (typeof ex.clearnc_exact_step_deviation !== 'function') {
    return null;
  }
  const floatCount = f32.length;
  const byteLen = floatCount * 4;
  let ptr = 0;
  let trapped = false;
  try {
    ptr = byteLen > 0 ? (ex.clearnc_alloc(byteLen) >>> 0) : 0;
    if (byteLen > 0) {
      new Uint8Array(ex.memory.buffer, ptr, byteLen).set(
        new Uint8Array(f32.buffer, f32.byteOffset, byteLen)
      );
    }
    const resPtr = ex.clearnc_exact_step_deviation(
      sessionId >>> 0,
      setupIdx >>> 0,
      segIdx >>> 0,
      ptr,
      floatCount,
      Number.isFinite(Number(tolMm)) ? Number(tolMm) : 0.05
    ) >>> 0;
    return copyDirectExactBinary(ex, resPtr);
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      trapped = true;
      directInstance = null;
    }
    throw err;
  } finally {
    if (ptr && byteLen > 0 && !trapped) {
      try {
        ex.clearnc_free(ptr, byteLen);
      } catch (_freeErr) {
        directInstance = null;
      }
    }
  }
}

/**
 * Free an exact 3D playback session in WASM linear memory.
 */
export async function freeExactSession(sessionId) {
  const sid = sessionId >>> 0;
  if (!sid) return;
  if (pendingExactEval && pendingExactEval.params.sessionId === sid) {
    pendingExactEval.resolve(null);
    pendingExactEval = null;
  }
  const entry = exactSessionRegistry.get(sid);
  exactSessionRegistry.delete(sid);
  if (exactWorker) {
    if (entry && entry.workerEpoch !== exactWorkerEpoch) {
      return;
    }
    await sendExactWorkerRpc('exact_session_free', {
      sessionId: entry ? entry.workerSessionId : sid,
    });
    return;
  }
  if (activeMode === 'none') return;
  if (directInstance?.exports && typeof directInstance.exports.clearnc_exact_session_free === 'function') {
    directInstance.exports.clearnc_exact_session_free(sid);
  }
}

/**
 * Pure zero-copy parser for the frozen `ExactFrameBinary` v1 & v2 little-endian binary protocol.
 * v2 appends `triOpIds` (`u32[triCount]`) and UTF-8 JSON `{ provenance: [...] }` after `edgeData`.
 * Returns `{ magic, version, triCount, edgeCount, flags, volumeCm3, segIdx, triData, edgeData, triOpIds, provenance, features }`.
 */
export function parseExactFrameBinary(arrayBuffer) {
  if (!arrayBuffer) return null;
  let buf;
  let baseOffset = 0;
  let byteLength = 0;
  if (arrayBuffer instanceof ArrayBuffer) {
    buf = arrayBuffer;
    byteLength = arrayBuffer.byteLength;
  } else if (ArrayBuffer.isView(arrayBuffer)) {
    buf = arrayBuffer.buffer;
    baseOffset = arrayBuffer.byteOffset;
    byteLength = arrayBuffer.byteLength;
  } else {
    throw new Error('parseExactFrameBinary expects an ArrayBuffer or TypedArray');
  }

  if (byteLength < EXACT_FRAME_HEADER_BYTES) {
    throw new Error(`ExactFrameBinary buffer too short (${byteLength} bytes)`);
  }

  const dv = new DataView(buf, baseOffset, byteLength);
  const magic = dv.getUint32(0, true);
  if (magic !== EXACT_FRAME_MAGIC) {
    throw new Error(`Invalid ExactFrameBinary magic: 0x${magic.toString(16)}`);
  }
  const version = dv.getUint32(4, true);
  if (version !== EXACT_FRAME_VERSION && version !== EXACT_FRAME_VERSION_V2) {
    throw new Error(`Unsupported ExactFrameBinary version: ${version}`);
  }
  const triCount = dv.getUint32(8, true);
  const edgeCount = dv.getUint32(12, true);
  const featureJsonLen = dv.getUint32(16, true);
  const flags = dv.getUint32(20, true);
  const volumeCm3 = dv.getFloat32(24, true);
  const segIdx = dv.getUint32(28, true);

  const triByteOffset = baseOffset + EXACT_FRAME_HEADER_BYTES;
  const triByteLen = triCount * 108;
  const edgeByteOffset = triByteOffset + triByteLen;
  const edgeByteLen = edgeCount * 48;
  const hasOpIds = version >= 2 && (flags & EXACT_FRAME_FLAG_PROVENANCE) !== 0;
  const opIdByteOffset = edgeByteOffset + edgeByteLen;
  const opIdByteLen = hasOpIds ? triCount * 4 : 0;
  const featByteOffset = opIdByteOffset + opIdByteLen;
  const expectedTotal = EXACT_FRAME_HEADER_BYTES + triByteLen + edgeByteLen + opIdByteLen + featureJsonLen;

  if (byteLength < expectedTotal) {
    throw new Error(`ExactFrameBinary truncated: got ${byteLength}, expected ${expectedTotal}`);
  }

  // Zero-copy Float32Array/Uint32Array views when 4-byte aligned (always true for ArrayBuffer from WASM/worker)
  const triData = (triByteOffset & 3) === 0
    ? new Float32Array(buf, triByteOffset, triCount * 27)
    : new Float32Array(buf.slice(triByteOffset, triByteOffset + triByteLen));
  const edgeData = (edgeByteOffset & 3) === 0
    ? new Float32Array(buf, edgeByteOffset, edgeCount * 12)
    : new Float32Array(buf.slice(edgeByteOffset, edgeByteOffset + edgeByteLen));
  const triOpIds = hasOpIds
    ? ((opIdByteOffset & 3) === 0
      ? new Uint32Array(buf, opIdByteOffset, triCount)
      : new Uint32Array(buf.slice(opIdByteOffset, opIdByteOffset + opIdByteLen)))
    : null;

  let features = null;
  let provenance = null;
  if (featureJsonLen > 0) {
    const featBytes = new Uint8Array(buf, featByteOffset, featureJsonLen);
    features = JSON.parse(textDecoder.decode(featBytes));
    if (Array.isArray(features)) {
      if (hasOpIds) provenance = features;
    } else if (features && Array.isArray(features.provenance)) {
      provenance = features.provenance;
    }
  }

  return {
    magic,
    version,
    triCount,
    edgeCount,
    flags,
    volumeCm3,
    segIdx,
    triData,
    edgeData,
    triOpIds,
    provenance,
    features,
  };
}

/**
 * Unified ClearNC WASM client namespace object for callers importing `{ ClearNCWasmClient }`.
 */
export const ClearNCWasmClient = {
  initWasm,
  initClearncWasm,
  isUsingWorker,
  isUsingExactWorker,
  getExactWorkerTimeouts,
  setExactWorkerTimeouts,
  hasClearncHttpServer,
  terminateWorker,
  getSchema,
  listMachines,
  getVersion,
  getExamples,
  listExamples,
  validate,
  preview,
  compile,
  compileProgram,
  compileFull,
  simulate,
  certify,
  verifyNc,
  registerCustomMachine,
  formatProgram,
  createExactSession,
  evalExactFrame,
  computeExactStepDeviation,
  freeExactSession,
  parseExactFrameBinary,
};
