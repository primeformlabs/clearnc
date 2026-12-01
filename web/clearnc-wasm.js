/**
 * ClearNC Zero-Dependency WebAssembly Client Runtime
 * Loads ./clearnc.wasm and ./examples.json relative to this module URL so it works
 * identically under any URL subpath (e.g. / or /clearnc/studio/) and regardless of
 * server MIME type configuration.
 */

const textEncoder = new TextEncoder();
const textDecoder = new TextDecoder('utf-8');
const assetQuery = new URL(import.meta.url).search;

let wasmReadyPromise = null;

/**
 * Instantiate ./clearnc.wasm once and return its exported functions + memory.
 */
export async function initWasm() {
  if (!wasmReadyPromise) {
    wasmReadyPromise = (async () => {
      const wasmUrl = new URL(`./clearnc.wasm${assetQuery}`, import.meta.url);
      const resp = await fetch(wasmUrl);
      if (!resp.ok) {
        throw new Error(`Failed to fetch ${wasmUrl.href}: HTTP ${resp.status}`);
      }
      const bytes = await resp.arrayBuffer();
      const { instance } = await WebAssembly.instantiate(bytes, {});
      const ex = instance.exports;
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
      return ex;
    })().catch((err) => {
      wasmReadyPromise = null;
      throw err;
    });
  }
  return wasmReadyPromise;
}

function readResultJson(ex) {
  const ptr = ex.clearnc_result_ptr();
  const len = ex.clearnc_result_len();
  // Always construct a fresh Uint8Array over ex.memory.buffer in case WASM memory grew
  const slice = new Uint8Array(ex.memory.buffer, ptr, len);
  const text = textDecoder.decode(slice);
  return JSON.parse(text);
}

async function callJsonExport(fnName, payload) {
  const ex = await initWasm();
  const encoded = textEncoder.encode(JSON.stringify(payload ?? {}));
  const len = encoded.length;
  let ptr = 0;
  let trapped = false;
  try {
    ptr = len > 0 ? ex.clearnc_alloc(len) : 0;
    if (len > 0) {
      new Uint8Array(ex.memory.buffer, ptr, len).set(encoded);
    }
    const status = ex[fnName](ptr, len);
    const result = readResultJson(ex);
    if (status !== 0 && result && result.error) {
      throw new Error(result.error);
    }
    return result;
  } catch (err) {
    if (err instanceof WebAssembly.RuntimeError || err?.name === 'RuntimeError') {
      // A WASM trap (e.g. unreachable/panic) can leave module state poisoned; re-instantiate on next call.
      trapped = true;
      wasmReadyPromise = null;
    }
    throw err;
  } finally {
    if (ptr && len > 0 && !trapped) {
      try {
        ex.clearnc_free(ptr, len);
      } catch (_freeErr) {
        wasmReadyPromise = null;
      }
    }
  }
}

export async function getSchema() {
  const ex = await initWasm();
  const status = ex.clearnc_schema();
  const result = readResultJson(ex);
  if (status !== 0 && result && result.error) {
    throw new Error(result.error);
  }
  return result;
}

export async function getExamples() {
  const url = new URL(`./examples.json${assetQuery}`, import.meta.url);
  const resp = await fetch(url);
  if (!resp.ok) {
    throw new Error(`Failed to fetch ${url.href}: HTTP ${resp.status}`);
  }
  return await resp.json();
}

export async function validate(req) {
  return callJsonExport('clearnc_validate', req);
}

export async function compile(req) {
  return callJsonExport('clearnc_compile', req);
}

export async function simulate(req) {
  return callJsonExport('clearnc_simulate', req);
}
