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

/**
 * Decode a Base64 little-endian Int16 heightfield grid directly into a Float32Array
 * inside the compiler worker so the main thread never pays atob()/DataView cost,
 * and register the backing ArrayBuffer for zero-copy postMessage transfer.
 */
function decodeHeightGridInWorker(b64, scale, transferSet) {
  if (typeof b64 !== 'string' || !b64) return null;
  const bin = atob(b64);
  const count = bin.length >> 1;
  const out = new Float32Array(count);
  const s = scale || 0.01;
  for (let i = 0, j = 0; i < count; i++, j += 2) {
    const val = ((bin.charCodeAt(j) | (bin.charCodeAt(j + 1) << 8)) << 16) >> 16;
    out[i] = val * s;
  }
  if (transferSet && out.buffer) {
    transferSet.add(out.buffer);
  }
  return out;
}

/**
 * Decode all 3-axis mill Base64 heightfield grids (`initial`, `final`, `bottom`,
 * `breakthrough`, and `step_snapshots`) in-place inside a simulation object, replacing
 * Base64 strings with transferable Float32Array views.
 */
function decodeSimulationHeightfields(sim, transferSet) {
  if (!sim || !Array.isArray(sim.setups)) return;
  for (let i = 0; i < sim.setups.length; i++) {
    const M = sim.setups[i]?.mill;
    if (!M) continue;
    const s = M.height_scale || 0.01;
    if (typeof M.initial_z_b64 === 'string' && M.initial_z_b64) {
      M.initial_z = decodeHeightGridInWorker(M.initial_z_b64, s, transferSet);
      delete M.initial_z_b64;
    }
    if (typeof M.final_z_b64 === 'string' && M.final_z_b64) {
      M.final_z = decodeHeightGridInWorker(M.final_z_b64, s, transferSet);
      delete M.final_z_b64;
    }
    if (typeof M.bottom_z_b64 === 'string' && M.bottom_z_b64) {
      M.bottom_z = decodeHeightGridInWorker(M.bottom_z_b64, s, transferSet);
      delete M.bottom_z_b64;
    }
    if (typeof M.breakthrough_z_b64 === 'string' && M.breakthrough_z_b64) {
      M.breakthrough_z = decodeHeightGridInWorker(M.breakthrough_z_b64, s, transferSet);
      delete M.breakthrough_z_b64;
    }
    if (Array.isArray(M.step_snapshots)) {
      for (let j = 0; j < M.step_snapshots.length; j++) {
        const sn = M.step_snapshots[j];
        if (sn && typeof sn.heights_z_b64 === 'string' && sn.heights_z_b64) {
          sn.heights_z = decodeHeightGridInWorker(sn.heights_z_b64, s, transferSet);
          delete sn.heights_z_b64;
        }
      }
    }
  }
}

function parseAndDecodeCompilePayload(bytes, transferSet) {
  if (!bytes || bytes.byteLength === 0) return null;
  const parsed = JSON.parse(textDecoder.decode(bytes));
  if (parsed) {
    if (parsed.simulation) {
      decodeSimulationHeightfields(parsed.simulation, transferSet);
    }
    if (parsed.gcode_verification?.gcode_simulation) {
      decodeSimulationHeightfields(parsed.gcode_verification.gcode_simulation, transferSet);
    }
  }
  return parsed;
}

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

function normalizeCompilePayload(payload) {
  if (!payload || typeof payload !== 'object') return payload || {};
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

function copyExactBinaryBytes(ex, ptr) {
  const len = typeof ex.clearnc_exact_last_len === 'function' ? (ex.clearnc_exact_last_len() >>> 0) : 0;
  const p = ptr >>> 0;
  const out = new Uint8Array(len);
  if (p && len > 0) {
    out.set(new Uint8Array(ex.memory.buffer, p, len));
  }
  return out;
}

function callExactSessionCreate(ex, payload) {
  if (typeof ex.clearnc_exact_session_create !== 'function') {
    return { unsupported: true, sessionId: 0, setupCount: 0 };
  }
  const encoded = textEncoder.encode(JSON.stringify(normalizeCompilePayload(payload ?? {})));
  const len = encoded.length;
  let ptr = 0;
  let trapped = false;
  try {
    ptr = len > 0 ? (ex.clearnc_alloc(len) >>> 0) : 0;
    if (len > 0) {
      new Uint8Array(ex.memory.buffer, ptr, len).set(encoded);
    }
    const sessionId = ex.clearnc_exact_session_create(ptr, len) >>> 0;
    const metaBytes = copyResultBytes(ex);
    if (!sessionId) {
      throw new Error(extractErrorFromBytes(metaBytes, 'clearnc_exact_session_create failed'));
    }
    let setupCount = 0;
    if (typeof ex.clearnc_exact_session_setup_count === 'function') {
      setupCount = ex.clearnc_exact_session_setup_count(sessionId) >>> 0;
    } else if (metaBytes.byteLength > 0) {
      try {
        const parsed = JSON.parse(textDecoder.decode(metaBytes));
        setupCount = Number(parsed?.setup_count) || 0;
      } catch (_e) {
        setupCount = 0;
      }
    }
    return { unsupported: false, sessionId, setupCount };
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      trapped = true;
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

function callExactEvalFrame(ex, payload) {
  if (typeof ex.clearnc_exact_eval_frame !== 'function') {
    return null;
  }
  const sessionId = (payload?.sessionId >>> 0) || 0;
  const setupIdx = (payload?.setupIdx >>> 0) || 0;
  const segIdx = (payload?.segIdx >>> 0) || 0;
  const frac = Number.isFinite(Number(payload?.frac)) ? Number(payload.frac) : 0;
  const includeFeatures = payload?.includeFeatures ? 1 : 0;
  try {
    const ptr = ex.clearnc_exact_eval_frame(sessionId, setupIdx, segIdx, frac, includeFeatures) >>> 0;
    return copyExactBinaryBytes(ex, ptr);
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      cachedInstance = null;
    }
    throw err;
  }
}

function callExactStepDeviation(ex, payload) {
  if (typeof ex.clearnc_exact_step_deviation !== 'function') {
    return null;
  }
  const sessionId = (payload?.sessionId >>> 0) || 0;
  const setupIdx = (payload?.setupIdx >>> 0) || 0;
  const segIdx = (payload?.segIdx >>> 0) || 0;
  const tolMm = Number.isFinite(Number(payload?.tolMm)) ? Number(payload.tolMm) : 0.05;
  const rawTris = payload?.stepTris;
  let f32View;
  if (rawTris instanceof Float32Array) {
    f32View = rawTris;
  } else if (rawTris instanceof ArrayBuffer) {
    f32View = new Float32Array(rawTris);
  } else if (ArrayBuffer.isView(rawTris)) {
    f32View = new Float32Array(rawTris.buffer, rawTris.byteOffset, Math.floor(rawTris.byteLength / 4));
  } else if (Array.isArray(rawTris)) {
    f32View = new Float32Array(rawTris);
  } else {
    f32View = new Float32Array(0);
  }

  const floatCount = f32View.length;
  const byteLen = floatCount * 4;
  let ptr = 0;
  let trapped = false;
  try {
    ptr = byteLen > 0 ? (ex.clearnc_alloc(byteLen) >>> 0) : 0;
    if (byteLen > 0) {
      const srcBytes = new Uint8Array(f32View.buffer, f32View.byteOffset, byteLen);
      new Uint8Array(ex.memory.buffer, ptr, byteLen).set(srcBytes);
    }
    const resPtr = ex.clearnc_exact_step_deviation(
      sessionId,
      setupIdx,
      segIdx,
      ptr,
      floatCount,
      tolMm
    ) >>> 0;
    return copyExactBinaryBytes(ex, resPtr);
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      trapped = true;
      cachedInstance = null;
    }
    throw err;
  } finally {
    if (ptr && byteLen > 0 && !trapped) {
      try {
        ex.clearnc_free(ptr, byteLen);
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

    if (type === 'preview') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      if (typeof ex.clearnc_preview !== 'function') {
        self.postMessage({ type: 'result', id, unsupported: true, elapsedMs: performance.now() - t0 });
        return;
      }
      const bytes = callJsonExport(ex, 'clearnc_preview', normalizeCompilePayload(msg.payload));
      const transferSet = new Set();
      const data = parseAndDecodeCompilePayload(bytes, transferSet);
      const transfers = Array.from(transferSet);
      self.postMessage(
        { type: 'result', id, data, decodedInWorker: true, elapsedMs: performance.now() - t0 },
        transfers
      );
      return;
    }

    if (type === 'compile') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callJsonExport(ex, 'clearnc_compile', normalizeCompilePayload(msg.payload));
      const transferSet = new Set();
      const data = parseAndDecodeCompilePayload(bytes, transferSet);
      const transfers = Array.from(transferSet);
      self.postMessage(
        { type: 'result', id, data, decodedInWorker: true, elapsedMs: performance.now() - t0 },
        transfers
      );
      return;
    }

    if (type === 'simulate') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callJsonExport(ex, 'clearnc_simulate', msg.payload);
      const transferSet = new Set();
      const data = parseAndDecodeCompilePayload(bytes, transferSet);
      const transfers = Array.from(transferSet);
      self.postMessage(
        { type: 'result', id, data, decodedInWorker: true, elapsedMs: performance.now() - t0 },
        transfers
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

    if (type === 'verifyNc') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      if (typeof ex.clearnc_verify_nc !== 'function') {
        self.postMessage({ type: 'result', id, unsupported: true, elapsedMs: performance.now() - t0 });
        return;
      }
      const bytes = callJsonExport(ex, 'clearnc_verify_nc', msg.payload || {});
      const transferSet = new Set();
      const parsed = bytes && bytes.byteLength > 0 ? JSON.parse(textDecoder.decode(bytes)) : null;
      if (parsed?.gcode_simulation) {
        decodeSimulationHeightfields(parsed.gcode_simulation, transferSet);
      }
      if (parsed?.verification?.gcode_simulation) {
        decodeSimulationHeightfields(parsed.verification.gcode_simulation, transferSet);
      }
      const transfers = Array.from(transferSet);
      self.postMessage(
        { type: 'result', id, data: parsed, decodedInWorker: true, elapsedMs: performance.now() - t0 },
        transfers
      );
      return;
    }

    if (type === 'registerCustomMachine') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      if (typeof ex.clearnc_register_custom_machine !== 'function') {
        self.postMessage({ type: 'result', id, unsupported: true, elapsedMs: performance.now() - t0 });
        return;
      }
      const bytes = callJsonExport(ex, 'clearnc_register_custom_machine', msg.payload || {});
      self.postMessage(
        { type: 'result', id, rawBuffer: bytes.buffer, elapsedMs: performance.now() - t0 },
        [bytes.buffer]
      );
      return;
    }

    if (type === 'compileChain') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      if (typeof ex.clearnc_compile_chain !== 'function') {
        self.postMessage({ type: 'result', id, unsupported: true, elapsedMs: performance.now() - t0 });
        return;
      }
      const bytes = callJsonExport(ex, 'clearnc_compile_chain', msg.payload || {});
      const transferSet = new Set();
      const parsed = bytes && bytes.byteLength > 0 ? JSON.parse(textDecoder.decode(bytes)) : null;
      if (parsed && Array.isArray(parsed.stages)) {
        for (let i = 0; i < parsed.stages.length; i++) {
          const st = parsed.stages[i];
          if (st?.simulation) {
            decodeSimulationHeightfields(st.simulation, transferSet);
          }
          if (st?.gcode_verification?.gcode_simulation) {
            decodeSimulationHeightfields(st.gcode_verification.gcode_simulation, transferSet);
          }
        }
      }
      const transfers = Array.from(transferSet);
      self.postMessage(
        { type: 'result', id, data: parsed, decodedInWorker: true, elapsedMs: performance.now() - t0 },
        transfers
      );
      return;
    }

    if (type === 'compileFull') {
      const t0 = performance.now();
      const payload = normalizeCompilePayload(msg.payload || {});
      const source = String(payload.source ?? '');

      const ex = await ensureExports(msg.wasmUrl);
      const valBytes = callJsonExport(ex, 'clearnc_validate', { source });
      const compEx = await ensureExports(msg.wasmUrl);
      const compBytes = callJsonExport(compEx, 'clearnc_compile', payload);

      const transferSet = new Set();
      const validateData = valBytes.byteLength > 0 ? JSON.parse(textDecoder.decode(valBytes)) : null;
      const compileData = parseAndDecodeCompilePayload(compBytes, transferSet);

      let simulateData = null;
      if (source.trim() && !compileData?.simulation) {
        try {
          const simEx = await ensureExports(msg.wasmUrl);
          const simBytes = callJsonExport(simEx, 'clearnc_simulate', {
            source,
            optimize_tool_changes: payload.optimize_tool_changes,
            resolution: payload.resolution,
            pickup_mode: payload.pickup_mode,
            has_probe: payload.has_probe,
          });
          simulateData = parseAndDecodeCompilePayload(simBytes, transferSet);
        } catch (_simErr) {
          simulateData = null;
        }
      }

      const transfers = Array.from(transferSet);
      self.postMessage(
        {
          type: 'result',
          id,
          decodedInWorker: true,
          validateData,
          compileData,
          simulateData,
          elapsedMs: performance.now() - t0,
        },
        transfers
      );
      return;
    }

    if (type === 'exact_session_create') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      const res = callExactSessionCreate(ex, msg.payload);
      self.postMessage({
        type: 'result',
        id,
        unsupported: res.unsupported,
        sessionId: res.sessionId,
        setupCount: res.setupCount,
        elapsedMs: performance.now() - t0,
      });
      return;
    }

    if (type === 'exact_eval_frame') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callExactEvalFrame(ex, msg.payload);
      if (!bytes) {
        self.postMessage({ type: 'result', id, unsupported: true, buffer: null, elapsedMs: performance.now() - t0 });
        return;
      }
      self.postMessage(
        { type: 'result', id, buffer: bytes.buffer, elapsedMs: performance.now() - t0 },
        [bytes.buffer]
      );
      return;
    }

    if (type === 'exact_step_deviation') {
      const t0 = performance.now();
      const ex = await ensureExports(msg.wasmUrl);
      const bytes = callExactStepDeviation(ex, msg.payload);
      if (!bytes) {
        self.postMessage({ type: 'result', id, unsupported: true, buffer: null, elapsedMs: performance.now() - t0 });
        return;
      }
      self.postMessage(
        { type: 'result', id, buffer: bytes.buffer, elapsedMs: performance.now() - t0 },
        [bytes.buffer]
      );
      return;
    }

    if (type === 'exact_session_free') {
      const ex = await ensureExports(msg.wasmUrl);
      const sessionId = (msg.payload?.sessionId >>> 0) || 0;
      if (sessionId > 0 && typeof ex.clearnc_exact_session_free === 'function') {
        ex.clearnc_exact_session_free(sessionId);
      }
      self.postMessage({ type: 'result', id, ok: true });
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
