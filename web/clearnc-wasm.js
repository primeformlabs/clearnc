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

function sendWorkerRpc(type, payload = undefined, extra = undefined) {
  return new Promise((resolve, reject) => {
    if (!compilerWorker) {
      reject(new Error('Compiler worker is not initialized'));
      return;
    }
    const id = nextRpcId++;
    inflightRpcs.set(id, { resolve, reject });
    try {
      compilerWorker.postMessage({
        id,
        type,
        payload,
        wasmUrl: wasmUrlObj.href,
        ...(extra || {}),
      });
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
    activeMode = 'direct';
    return directInstance.exports;
  }
  if (directModule) {
    const instance = await WebAssembly.instantiate(directModule, {});
    validateDirectExports(instance.exports);
    directInstance = instance;
    activeMode = 'direct';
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
      activeMode = 'direct';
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

export async function getSchema() {
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('schema');
    return decodeJsonBuffer(res.rawBuffer);
  }
  const ex = await initDirectWasm();
  const status = ex.clearnc_schema() | 0;
  const result = readDirectResultJson(ex);
  if (status !== 0 && result && result.error) {
    throw new Error(result.error);
  }
  return result;
}

export async function listMachines() {
  const schema = await getSchema();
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

export async function formatProgram(source, opts = {}) {
  await initWasm();
  if (activeMode === 'worker' && compilerWorker) {
    const res = await sendWorkerRpc('format', { source, ...(opts || {}) });
    return res.data;
  }
  const { formatClearNCSource } = await import(`./clearnc-editor.js${assetQuery}`);
  return formatClearNCSource(source, opts);
}
