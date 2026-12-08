/**
 * ClearNC Studio Dedicated Web Worker for Off-Main-Thread clearnc.wasm Compilation
 *
 * Runs parsing, validation, 3D volumetric voxel simulation, meshing, G-code verification,
 * and process-health analysis completely off the browser's main UI thread so the editor
 * stays responsive at 60fps during heavy multi-setup / 5-axis compiles.
 *
 * Memory & Reliability Guarantees:
 * - Zero external dependencies, zero JS host imports (`WebAssembly.instantiate(module, {})`).
 * - Compiles and caches `WebAssembly.Module` + `WebAssembly.Instance` once so subsequent
 *   compiles have zero WASM fetch/reload overhead.
 * - Reconstructs fresh Uint8Array views over `exports.memory.buffer` after every alloc/call
 *   in case linear memory grew.
 * - Recovers cleanly from any `WebAssembly.RuntimeError` trap by discarding only the
 *   poisoned instance and re-instantiating from the cached compiled module.
 * - Transfers raw UTF-8 result `ArrayBuffer`s zero-copy back to the main thread so
 *   superseded results can be discarded with zero JSON.parse / structuredClone overhead.
 */

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder('utf-8');
const assetQuery = new URL(import.meta.url).search;

const REQUIRED_EXPORTS = [
  { name: 'memory', type: 'memory' },
  { name: 'clearnc_alloc', type: 'function' },
  { name: 'clearnc_free', type: 'function' },
  { name: 'clearnc_result_ptr', type: 'function' },
  { name: 'clearnc_result_len', type: 'function' },
  { name: 'clearnc_schema', type: 'function' },
  { name: 'clearnc_validate', type: 'function' },
  { name: 'clearnc_compile', type: 'function' },
  { name: 'clearnc_simulate', type: 'function' },
];

const SIM_OBJECT_NEEDLE = textEncoder.encode('"simulation":{');

/** @type {WebAssembly.Module | null} */
let cachedModule = null;
/** @type {WebAssembly.Instance | null} */
let cachedInstance = null;
/** @type {string | null} */
let cachedWasmUrl = null;
/** @type {Promise<WebAssembly.Exports> | null} */
let initPromise = null;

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
    throw new Error(`Invalid clearnc.wasm exports (missing: ${missing.join(', ')})`);
  }
}

async function ensureExports(wasmUrlOverride) {
  const targetUrl = wasmUrlOverride || cachedWasmUrl || new URL(`./clearnc.wasm${assetQuery}`, import.meta.url).href;

  if (cachedInstance && cachedWasmUrl === targetUrl) {
    return cachedInstance.exports;
  }

  if (cachedModule && cachedWasmUrl === targetUrl) {
    const instance = await WebAssembly.instantiate(cachedModule, {});
    validateExports(instance.exports);
    cachedInstance = instance;
    return instance.exports;
  }

  if (!initPromise || cachedWasmUrl !== targetUrl) {
    cachedWasmUrl = targetUrl;
    initPromise = (async () => {
      const resp = await fetch(targetUrl);
      if (!resp.ok) {
        throw new Error(`Failed to fetch ${targetUrl}: HTTP ${resp.status}`);
      }
      const bytes = new Uint8Array(await resp.arrayBuffer());
      if (
        bytes.byteLength < 8 ||
        bytes[0] !== 0x00 ||
        bytes[1] !== 0x61 ||
        bytes[2] !== 0x73 ||
        bytes[3] !== 0x6d
      ) {
        throw new Error('Invalid clearnc.wasm binary (missing \\0asm magic header)');
      }
      const module = await WebAssembly.compile(bytes);
      const instance = await WebAssembly.instantiate(module, {});
      validateExports(instance.exports);
      cachedModule = module;
      cachedInstance = instance;
      return instance.exports;
    })().catch((err) => {
      initPromise = null;
      cachedModule = null;
      cachedInstance = null;
      throw err;
    });
  }

  return initPromise;
}

function copyResultBytes(ex) {
  const ptr = ex.clearnc_result_ptr() >>> 0;
  const len = ex.clearnc_result_len() >>> 0;
  // Always construct a fresh view over ex.memory.buffer in case linear memory grew,
  // and copy into an owned buffer so it can be transferred zero-copy via postMessage.
  const out = new Uint8Array(len);
  if (len > 0) {
    out.set(new Uint8Array(ex.memory.buffer, ptr, len));
  }
  return out;
}

function extractErrorFromBytes(bytes, fallbackMsg) {
  try {
    const parsed = JSON.parse(textDecoder.decode(bytes));
    if (parsed && typeof parsed.error === 'string' && parsed.error) {
      return parsed.error;
    }
  } catch (_e) {
    /* ignore parse error */
  }
  return fallbackMsg;
}

function bytesContains(haystack, needle) {
  const hLen = haystack.length;
  const nLen = needle.length;
  if (nLen === 0 || hLen < nLen) return false;
  const first = needle[0];
  outer: for (let i = 0; i <= hLen - nLen; i++) {
    if (haystack[i] !== first) continue;
    for (let j = 1; j < nLen; j++) {
      if (haystack[i + j] !== needle[j]) continue outer;
    }
    return true;
  }
  return false;
}

function hasNonNullSimulation(compBytes) {
  if (!compBytes || compBytes.byteLength === 0) return false;
  // Fast ASCII byte scan avoids decoding/parsing a multi-megabyte compile result in the worker.
  if (bytesContains(compBytes, SIM_OBJECT_NEEDLE)) return true;
  // Fallback for formatted JSON with spaces after colon (only needed for small payloads).
  if (compBytes.byteLength < 65536) {
    try {
      const parsed = JSON.parse(textDecoder.decode(compBytes));
      return Boolean(parsed && parsed.simulation);
    } catch (_e) {
      return false;
    }
  }
  return false;
}

function callNoArgExport(ex, fnName) {
  try {
    const status = ex[fnName]() | 0;
    const bytes = copyResultBytes(ex);
    if (status !== 0) {
      throw new Error(extractErrorFromBytes(bytes, `${fnName} failed with status ${status}`));
    }
    return bytes;
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      cachedInstance = null;
    }
    throw err;
  }
}

function callJsonExport(ex, fnName, payload) {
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
    const bytes = copyResultBytes(ex);
    if (status !== 0) {
      throw new Error(extractErrorFromBytes(bytes, `${fnName} failed with status ${status}`));
    }
    return bytes;
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      trapped = true;
      // Discard only the poisoned instance; keep cachedModule so next call re-instantiates quickly.
      cachedInstance = null;
    }
    throw err;
  } finally {
    if (ptr && len > 0 && !trapped) {
      try {
        ex.clearnc_free(ptr, len);
      } catch (_freeErr) {
        cachedInstance = null;
      }
    }
  }
}

function formatClearNCSourceSimple(source, indentSize = 2) {
  const normalized = String(source ?? '').replace(/\r\n/g, '\n');
  const lines = normalized.split('\n');
  const unit = ' '.repeat(Math.max(1, indentSize));
  const out = [];
  let depth = 0;
  let inBlockComment = false;

  for (let idx = 0; idx < lines.length; idx++) {
    const trimmed = lines[idx].replace(/[ \t]+$/g, '').trimStart();
    if (!trimmed) {
      out.push('');
      continue;
    }
    const startedInBlock = inBlockComment;
    let leadingClosers = 0;
    let inLeading = !startedInBlock;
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
        if (ch === '\\') { i++; continue; }
        if (ch === '"') inStr = false;
        continue;
      }
      if (ch === '/' && next === '/') break;
      if (ch === '/' && next === '*') { inLeading = false; inBlockComment = true; i++; continue; }
      if (ch === '"') { inLeading = false; inStr = true; continue; }
      if (ch === '}' || ch === ']') { closes++; if (inLeading) leadingClosers++; continue; }
      if (ch === '{' || ch === '[') { inLeading = false; opens++; continue; }
      if (ch !== ' ' && ch !== '\t') inLeading = false;
    }
    const lineDepth = Math.max(0, depth - leadingClosers);
    const pad = startedInBlock && trimmed.startsWith('*') ? ' ' : '';
    out.push(unit.repeat(lineDepth) + pad + trimmed);
    depth = Math.max(0, depth + opens - closes);
  }
  return out.join('\n');
}

self.addEventListener('message', async (event) => {
  const msg = event.data || {};
  const { id, type } = msg;

  try {
    if (type === 'init') {
      await ensureExports(msg.wasmUrl);
      self.postMessage({ type: 'result', id, ok: true });
      return;
    }

    if (type === 'schema') {
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callNoArgExport(ex, 'clearnc_schema');
      self.postMessage({ type: 'result', id, rawBuffer: bytes.buffer }, [bytes.buffer]);
      return;
    }

    if (type === 'machines' || type === 'version') {
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callNoArgExport(ex, 'clearnc_schema');
      const schema = JSON.parse(textDecoder.decode(bytes));
      const data = type === 'machines' ? (schema?.machines || []) : (schema?.engine_version || null);
      self.postMessage({ type: 'result', id, data });
      return;
    }

    if (type === 'examples') {
      const url = msg.examplesUrl || new URL(`./examples.json${assetQuery}`, import.meta.url).href;
      const resp = await fetch(url);
      if (!resp.ok) {
        throw new Error(`Failed to fetch ${url}: HTTP ${resp.status}`);
      }
      const data = await resp.json();
      self.postMessage({ type: 'result', id, data });
      return;
    }

    if (type === 'format') {
      const src = typeof msg.payload === 'string' ? msg.payload : (msg.payload?.source ?? '');
      const indentSize = typeof msg.payload === 'object' && msg.payload?.indentSize ? msg.payload.indentSize : 2;
      const formatted = formatClearNCSourceSimple(src, indentSize);
      self.postMessage({ type: 'result', id, data: formatted });
      return;
    }

    if (type === 'validate') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callJsonExport(ex, 'clearnc_validate', msg.payload);
      self.postMessage(
        { type: 'result', id, rawBuffer: bytes.buffer, elapsedMs: performance.now() - t0 },
        [bytes.buffer]
      );
      return;
    }

    if (type === 'compile') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callJsonExport(ex, 'clearnc_compile', msg.payload);
      self.postMessage(
        { type: 'result', id, rawBuffer: bytes.buffer, elapsedMs: performance.now() - t0 },
        [bytes.buffer]
      );
      return;
    }

    if (type === 'simulate') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callJsonExport(ex, 'clearnc_simulate', msg.payload);
      self.postMessage(
        { type: 'result', id, rawBuffer: bytes.buffer, elapsedMs: performance.now() - t0 },
        [bytes.buffer]
      );
      return;
    }

    if (type === 'certify') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      if (typeof ex.clearnc_certify !== 'function') {
        self.postMessage({ type: 'result', id, unsupported: true, elapsedMs: performance.now() - t0 });
        return;
      }
      const bytes = callJsonExport(ex, 'clearnc_certify', msg.payload);
      self.postMessage(
        { type: 'result', id, rawBuffer: bytes.buffer, elapsedMs: performance.now() - t0 },
        [bytes.buffer]
      );
      return;
    }

    if (type === 'compileFull') {
      const t0 = performance.now();
      const payload = msg.payload || {};
      const source = String(payload.source ?? '');

      const ex = await ensureExports(msg.wasmUrl);
      const valBytes = callJsonExport(ex, 'clearnc_validate', { source });
      const compEx = await ensureExports(msg.wasmUrl);
      const compBytes = callJsonExport(compEx, 'clearnc_compile', payload);

      let simBytes = null;
      if (source.trim() && !hasNonNullSimulation(compBytes)) {
        try {
          const simEx = await ensureExports(msg.wasmUrl);
          simBytes = callJsonExport(simEx, 'clearnc_simulate', {
            source,
            optimize_tool_changes: payload.optimize_tool_changes,
            resolution: payload.resolution,
            pickup_mode: payload.pickup_mode,
            has_probe: payload.has_probe,
          });
        } catch (_simErr) {
          simBytes = null;
        }
      }

      const transfers = [valBytes.buffer, compBytes.buffer];
      if (simBytes) transfers.push(simBytes.buffer);

      self.postMessage(
        {
          type: 'result',
          id,
          validateBuffer: valBytes.buffer,
          compileBuffer: compBytes.buffer,
          simulateBuffer: simBytes ? simBytes.buffer : null,
          elapsedMs: performance.now() - t0,
        },
        transfers
      );
      return;
    }

    throw new Error(`Unknown compiler worker message type "${type}"`);
  } catch (err) {
    self.postMessage({
      type: 'error',
      id,
      error: err?.message || String(err || 'Unknown compiler worker error'),
    });
  }
});
