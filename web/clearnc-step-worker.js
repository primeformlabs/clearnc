/**
 * ClearNC Studio Dedicated Web Worker for Pluggable External STEP-to-ClearNC WASM Providers
 *
 * Implements the zero-import `wasm32-unknown-unknown` C-ABI:
 *   memory
 *   alloc(len: usize) -> *mut u8
 *   free(ptr: *mut u8, len: usize)
 *   result_ptr() -> *const u8
 *   result_len() -> usize
 *   step_to_nc_eval(step_ptr, step_len, req_ptr, req_len) -> i32
 *
 * Security & Memory Guarantees:
 * - Strictly lazy-loaded on first `verify` or `evaluate` request.
 * - Zero JS host imports (`WebAssembly.instantiate(module, {})`).
 * - Always reconstructs Uint8Array views over `exports.memory.buffer` after every `alloc`
 *   and after `step_to_nc_eval` in case linear memory grew.
 * - Always frees `step_ptr` and `req_ptr` in `finally` (skips `free` on RuntimeError traps
 *   and discards the trapped instance so the next call re-instantiates cleanly from cache).
 * - Caches compiled `WebAssembly.Module` instances by cache key (URL or SHA-256).
 */

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder('utf-8');

const REQUIRED_EXPORTS = [
  { name: 'memory', type: 'memory' },
  { name: 'alloc', type: 'function' },
  { name: 'free', type: 'function' },
  { name: 'result_ptr', type: 'function' },
  { name: 'result_len', type: 'function' },
  { name: 'step_to_nc_eval', type: 'function' },
];

/** @type {Map<string, { module: WebAssembly.Module, instance: WebAssembly.Instance|null, byteLength: number, etag: string|null }>} */
const moduleCache = new Map();

function postProgress(id, stage, message) {
  self.postMessage({ type: 'progress', id, stage, message });
}

function validateExports(ex) {
  const missing = [];
  for (const req of REQUIRED_EXPORTS) {
    if (req.type === 'memory') {
      if (!ex || !(ex.memory instanceof WebAssembly.Memory)) missing.push(req.name);
    } else if (!ex || typeof ex[req.name] !== 'function') {
      missing.push(req.name);
    }
  }
  if (missing.length > 0) {
    throw new Error(
      `External STEP provider WASM is missing required C-ABI export(s): ${missing.join(', ')}`
    );
  }
}

async function fetchUrlBytes(url, id) {
  postProgress(id, 'fetching', `Downloading external WASM provider...`);
  let resp;
  try {
    resp = await fetch(url, { mode: 'cors', credentials: 'omit' });
  } catch (err) {
    throw new Error(`Failed to fetch provider URL "${url}": ${err?.message || 'Network or CORS error'}`);
  }
  if (!resp.ok) {
    throw new Error(`Provider URL returned HTTP ${resp.status} ${resp.statusText || ''}`.trim());
  }
  const etag = resp.headers?.get?.('etag') || null;
  const buf = await resp.arrayBuffer();
  return { bytes: new Uint8Array(buf), etag };
}

async function ensureCompiledEntry({ id, cacheKey, url, wasmBytes }) {
  const existing = moduleCache.get(cacheKey);
  if (existing && existing.module) {
    postProgress(id, 'cached', 'Using cached WebAssembly provider module');
    if (!existing.instance) {
      existing.instance = await WebAssembly.instantiate(existing.module, {});
      validateExports(existing.instance.exports);
    }
    return existing;
  }

  let bytes = null;
  let etag = null;
  if (wasmBytes && wasmBytes.byteLength > 0) {
    bytes = wasmBytes instanceof Uint8Array ? wasmBytes : new Uint8Array(wasmBytes);
  } else if (url) {
    const fetched = await fetchUrlBytes(url, id);
    bytes = fetched.bytes;
    etag = fetched.etag;
  } else {
    throw new Error('No STEP provider WASM URL or binary bytes were provided.');
  }

  // Basic WASM magic header sanity check (\0asm)
  if (
    bytes.byteLength < 8 ||
    bytes[0] !== 0x00 ||
    bytes[1] !== 0x61 ||
    bytes[2] !== 0x73 ||
    bytes[3] !== 0x6d
  ) {
    throw new Error('Invalid WebAssembly binary (missing \\0asm magic header).');
  }

  postProgress(id, 'compiling', `Compiling WebAssembly provider (${(bytes.byteLength / 1024 / 1024).toFixed(2)} MB)...`);
  const module = await WebAssembly.compile(bytes);
  const instance = await WebAssembly.instantiate(module, {});
  validateExports(instance.exports);

  const entry = {
    module,
    instance,
    byteLength: bytes.byteLength,
    etag,
  };
  moduleCache.set(cacheKey, entry);
  return entry;
}

function readResultPayload(ex) {
  const ptr = ex.result_ptr() >>> 0;
  const len = ex.result_len() >>> 0;
  // Always construct a fresh Uint8Array view over exports.memory.buffer after execution
  const bytes = new Uint8Array(ex.memory.buffer, ptr, len);
  const rawText = textDecoder.decode(bytes);
  if (!rawText) {
    return { ok: false, error: 'Provider returned an empty JSON result buffer.' };
  }
  try {
    return JSON.parse(rawText);
  } catch (err) {
    throw new Error(`Provider returned invalid JSON: ${err.message}`);
  }
}

async function runEvaluate(msg) {
  const { id, cacheKey, url, wasmBytes, stepBytes, requestJson } = msg;
  const entry = await ensureCompiledEntry({ id, cacheKey, url, wasmBytes });
  const ex = entry.instance.exports;

  const stepU8 = stepBytes instanceof Uint8Array ? stepBytes : new Uint8Array(stepBytes || 0);
  const reqU8 = textEncoder.encode(
    typeof requestJson === 'string' ? requestJson : JSON.stringify(requestJson || {})
  );

  postProgress(id, 'evaluating', 'Analyzing STEP geometry and planning ClearNC toolpaths...');

  let stepPtr = 0;
  let reqPtr = 0;
  let trapped = false;

  try {
    if (stepU8.byteLength > 0) {
      stepPtr = ex.alloc(stepU8.byteLength) >>> 0;
      if (!stepPtr) throw new Error('Provider alloc() returned null for STEP buffer.');
      // Reconstruct view after alloc() in case linear memory grew
      new Uint8Array(ex.memory.buffer, stepPtr, stepU8.byteLength).set(stepU8);
    }

    if (reqU8.byteLength > 0) {
      reqPtr = ex.alloc(reqU8.byteLength) >>> 0;
      if (!reqPtr) throw new Error('Provider alloc() returned null for request JSON buffer.');
      // Reconstruct view after second alloc() in case linear memory grew
      new Uint8Array(ex.memory.buffer, reqPtr, reqU8.byteLength).set(reqU8);
    }

    const status = ex.step_to_nc_eval(stepPtr, stepU8.byteLength, reqPtr, reqU8.byteLength) | 0;
    const result = readResultPayload(ex);

    if (status !== 0) {
      const detail =
        (result && typeof result.error === 'string' && result.error) ||
        (Array.isArray(result?.errors) && result.errors.length > 0 && String(result.errors[0]?.message || result.errors[0])) ||
        (result && typeof result.message === 'string' && result.message) ||
        (result && typeof result.stderr === 'string' && result.stderr.trim().slice(0, 240)) ||
        '';
      const errMsg = detail || `STEP provider failed with status code ${status} (empty diagnostic payload)`;
      return {
        ok: false,
        status,
        error: errMsg,
        result,
      };
    }

    if (result && result.ok === false) {
      return {
        ok: false,
        status: 1,
        error: result.error || 'STEP provider reported ok=false.',
        result,
      };
    }

    return {
      ok: true,
      status: 0,
      result,
    };
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      trapped = true;
      // Discard poisoned instance; keep compiled WebAssembly.Module so next retry re-instantiates cleanly
      entry.instance = null;
      throw new Error(`WebAssembly provider trapped during evaluation: ${err.message}`);
    }
    throw err;
  } finally {
    if (!trapped) {
      try {
        if (reqPtr && reqU8.byteLength > 0) ex.free(reqPtr, reqU8.byteLength);
      } catch (_e) {
        entry.instance = null;
      }
      try {
        if (stepPtr && stepU8.byteLength > 0) ex.free(stepPtr, stepU8.byteLength);
      } catch (_e) {
        entry.instance = null;
      }
    }
  }
}

self.addEventListener('message', async (event) => {
  const msg = event.data || {};
  const { id, type } = msg;

  try {
    if (type === 'clear-cache') {
      moduleCache.clear();
      self.postMessage({ type: 'result', id, ok: true });
      return;
    }

    if (type === 'verify') {
      const entry = await ensureCompiledEntry(msg);
      self.postMessage({
        type: 'result',
        id,
        ok: true,
        info: {
          byteLength: entry.byteLength,
          etag: entry.etag,
          exports: REQUIRED_EXPORTS.map((r) => r.name),
        },
      });
      return;
    }

    if (type === 'evaluate') {
      const out = await runEvaluate(msg);
      self.postMessage({
        type: 'result',
        id,
        ...out,
      });
      return;
    }

    throw new Error(`Unknown worker message type "${type}"`);
  } catch (err) {
    self.postMessage({
      type: 'error',
      id,
      error: err?.message || String(err || 'Unknown worker error'),
    });
  }
});
