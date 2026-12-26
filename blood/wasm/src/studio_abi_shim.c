/* Zero-import ClearNC Studio WebAssembly C-ABI shim for Blood clearnc_wasm.
 *
 * Guarded by `#ifdef __wasm__` so native `blood test` never collides with libc symbols.
 * On `wasm32-unknown-unknown`, exports the exact ClearNC Studio C-ABI symbols matching `src/wasm.rs`:
 *   clearnc_alloc(len), clearnc_free(ptr, len), clearnc_result_ptr(), clearnc_result_len(),
 *   clearnc_schema(), clearnc_validate(ptr, len), clearnc_compile(ptr, len),
 *   clearnc_simulate(ptr, len), clearnc_certify(ptr, len),
 *   clearnc_compile_chain(ptr, len), clearnc_verify_nc(ptr, len),
 *   clearnc_register_custom_machine(ptr, len)
 *
 * Uses a single reusable result buffer (starting at 256 KiB, grown on demand) so typical
 * Studio calls execute in a single pass without redundant re-evaluation.
 *
 * Return-code semantics (matching `src/wasm.rs`):
 *   0 = valid JSON written to result buffer (even if `ok: false` due to ClearNC diagnostics)
 *   1 = malformed request JSON, invalid UTF-8, or allocation failure
 */
#ifdef __wasm__

#include <stddef.h>
#include <stdint.h>

extern void *blood_alloc(size_t size, size_t align);
extern void blood_free(void *ptr, size_t size);

extern int32_t clearnc_raw_schema(uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_validate(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_compile(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_simulate(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_certify(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_compile_chain(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_verify_nc(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_register_custom_machine(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);

static uint8_t *g_result_buf = (uint8_t *)0;
static size_t g_result_cap = 0;
static size_t g_result_len = 0;

static int ensure_result_cap(size_t min_cap) {
    if (g_result_buf != (uint8_t *)0 && g_result_cap >= min_cap) {
        return 1;
    }
    size_t target = min_cap < 262144u ? 262144u : min_cap;
    if (g_result_buf != (uint8_t *)0 && g_result_cap > 0) {
        blood_free(g_result_buf, g_result_cap);
        g_result_buf = (uint8_t *)0;
        g_result_cap = 0;
        g_result_len = 0;
    }
    uint8_t *next = (uint8_t *)blood_alloc(target, 16u);
    if (next == (uint8_t *)0) {
        return 0;
    }
    g_result_buf = next;
    g_result_cap = target;
    return 1;
}

static int starts_with_error_envelope(const uint8_t *buf, size_t len) {
    /* Matches WasmErrorResponse: {"ok":false,"error":"..."} */
    static const uint8_t prefix[20] = {
        '{', '"', 'o', 'k', '"', ':', 'f', 'a', 'l', 's', 'e', ',',
        '"', 'e', 'r', 'r', 'o', 'r', '"', ':'
    };
    if (len < 20u) {
        return 0;
    }
    for (size_t i = 0; i < 20u; ++i) {
        if (buf[i] != prefix[i]) {
            return 0;
        }
    }
    return 1;
}

static int32_t run_raw_noarg(int32_t (*fn)(uint8_t *, size_t)) {
    if (!ensure_result_cap(262144u)) {
        g_result_len = 0;
        return 1;
    }
    int32_t rc = fn(g_result_buf, g_result_cap);
    if (rc < 0) {
        size_t needed = (size_t)(-((int64_t)rc));
        if (!ensure_result_cap(needed)) {
            g_result_len = 0;
            return 1;
        }
        rc = fn(g_result_buf, g_result_cap);
    }
    if (rc < 0) {
        g_result_len = 0;
        return 1;
    }
    g_result_len = (size_t)rc;
    return starts_with_error_envelope(g_result_buf, g_result_len) ? 1 : 0;
}

static int32_t run_raw_in_out(
    int32_t (*fn)(const uint8_t *, size_t, uint8_t *, size_t),
    const uint8_t *in_ptr,
    size_t in_len
) {
    if (!ensure_result_cap(262144u)) {
        g_result_len = 0;
        return 1;
    }
    static const uint8_t empty[1] = { 0 };
    const uint8_t *safe_in = (in_ptr != (const uint8_t *)0 && in_len > 0u) ? in_ptr : empty;
    size_t safe_len = (in_ptr != (const uint8_t *)0) ? in_len : 0u;
    int32_t rc = fn(safe_in, safe_len, g_result_buf, g_result_cap);
    if (rc < 0) {
        size_t needed = (size_t)(-((int64_t)rc));
        if (!ensure_result_cap(needed)) {
            g_result_len = 0;
            return 1;
        }
        rc = fn(safe_in, safe_len, g_result_buf, g_result_cap);
    }
    if (rc < 0) {
        g_result_len = 0;
        return 1;
    }
    g_result_len = (size_t)rc;
    return starts_with_error_envelope(g_result_buf, g_result_len) ? 1 : 0;
}

__attribute__((export_name("clearnc_alloc")))
void *studio_clearnc_alloc(size_t len) {
    return blood_alloc(len > 0u ? len : 1u, 16u);
}

__attribute__((export_name("clearnc_free")))
void studio_clearnc_free(void *ptr, size_t len) {
    if (ptr != (void *)0) {
        blood_free(ptr, len > 0u ? len : 1u);
    }
}

__attribute__((export_name("clearnc_result_ptr")))
const uint8_t *studio_clearnc_result_ptr(void) {
    return g_result_buf;
}

__attribute__((export_name("clearnc_result_len")))
size_t studio_clearnc_result_len(void) {
    return g_result_len;
}

__attribute__((export_name("clearnc_schema")))
int32_t studio_clearnc_schema(void) {
    return run_raw_noarg(clearnc_raw_schema);
}

__attribute__((export_name("clearnc_validate")))
int32_t studio_clearnc_validate(const uint8_t *ptr, size_t len) {
    return run_raw_in_out(clearnc_raw_validate, ptr, len);
}

__attribute__((export_name("clearnc_compile")))
int32_t studio_clearnc_compile(const uint8_t *ptr, size_t len) {
    return run_raw_in_out(clearnc_raw_compile, ptr, len);
}

__attribute__((export_name("clearnc_simulate")))
int32_t studio_clearnc_simulate(const uint8_t *ptr, size_t len) {
    return run_raw_in_out(clearnc_raw_simulate, ptr, len);
}

__attribute__((export_name("clearnc_certify")))
int32_t studio_clearnc_certify(const uint8_t *ptr, size_t len) {
    return run_raw_in_out(clearnc_raw_certify, ptr, len);
}

__attribute__((export_name("clearnc_compile_chain")))
int32_t studio_clearnc_compile_chain(const uint8_t *ptr, size_t len) {
    return run_raw_in_out(clearnc_raw_compile_chain, ptr, len);
}

__attribute__((export_name("clearnc_verify_nc")))
int32_t studio_clearnc_verify_nc(const uint8_t *ptr, size_t len) {
    return run_raw_in_out(clearnc_raw_verify_nc, ptr, len);
}

__attribute__((export_name("clearnc_register_custom_machine")))
int32_t studio_clearnc_register_custom_machine(const uint8_t *ptr, size_t len) {
    return run_raw_in_out(clearnc_raw_register_custom_machine, ptr, len);
}

#endif /* __wasm__ */
