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
extern int32_t clearnc_raw_preview(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_simulate(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_certify(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_compile_chain(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_verify_nc(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);
extern int32_t clearnc_raw_register_custom_machine(const uint8_t *in_ptr, size_t in_len, uint8_t *out_ptr, size_t out_len);

extern int32_t clearnc_raw_exact_session_create(
    const uint8_t *in_ptr, size_t in_len,
    uint8_t *state_ptr, size_t state_len,
    uint8_t *meta_ptr, size_t meta_len
);
extern uint32_t clearnc_raw_exact_session_setup_count(const uint8_t *state_ptr, size_t state_len);
extern int32_t clearnc_raw_exact_eval_frame(
    const uint8_t *state_ptr, size_t state_len,
    uint32_t setup_idx, uint32_t seg_idx, double frac,
    const uint8_t *ckpt_in_ptr, size_t ckpt_in_len,
    uint8_t *frame_out_ptr, size_t frame_out_len,
    uint8_t *ckpt_out_ptr, size_t ckpt_out_len
);
extern int32_t clearnc_raw_exact_step_deviation(
    const uint8_t *state_ptr, size_t state_len,
    uint32_t setup_idx, uint32_t seg_idx,
    const uint8_t *ckpt_in_ptr, size_t ckpt_in_len,
    const uint8_t *step_tris_ptr, size_t step_tris_len,
    double tol_mm,
    uint8_t *frame_out_ptr, size_t frame_out_len
);

static uint8_t *g_result_buf = (uint8_t *)0;
static size_t g_result_cap = 0;
static size_t g_result_len = 0;

/* Live Exact 3D streaming session buffers (`CNCE` v1 binary protocol). */
static uint8_t *g_exact_state_buf = (uint8_t *)0;
static size_t g_exact_state_cap = 0;
static size_t g_exact_state_len = 0;
static uint32_t g_exact_setup_count = 0;
static uint32_t g_exact_session_id = 0;

static uint8_t *g_exact_ckpt_a = (uint8_t *)0;
static uint8_t *g_exact_ckpt_b = (uint8_t *)0;
static size_t g_exact_ckpt_cap = 0;
static int g_exact_ckpt_active = 0; /* 0 = a, 1 = b */
static int g_exact_ckpt_valid = 0;

static uint8_t *g_exact_frame_buf = (uint8_t *)0;
static size_t g_exact_frame_cap = 0;
static size_t g_exact_last_len = 0;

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

__attribute__((export_name("clearnc_preview")))
int32_t studio_clearnc_preview(const uint8_t *ptr, size_t len) {
    return run_raw_in_out(clearnc_raw_preview, ptr, len);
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

static int ensure_buf(uint8_t **buf, size_t *cap, size_t min_cap) {
    if (*buf != (uint8_t *)0 && *cap >= min_cap) {
        return 1;
    }
    size_t target = min_cap < 262144u ? 262144u : min_cap;
    if (*buf != (uint8_t *)0 && *cap > 0) {
        blood_free(*buf, *cap);
        *buf = (uint8_t *)0;
        *cap = 0;
    }
    uint8_t *next = (uint8_t *)blood_alloc(target, 16u);
    if (next == (uint8_t *)0) {
        return 0;
    }
    *buf = next;
    *cap = target;
    return 1;
}

static size_t cstr_len(const uint8_t *buf, size_t cap) {
    size_t i = 0;
    while (i < cap && buf[i] != 0u) {
        ++i;
    }
    return i;
}

__attribute__((export_name("clearnc_exact_session_create")))
uint32_t studio_clearnc_exact_session_create(const uint8_t *ptr, size_t len) {
    if (!ensure_result_cap(262144u) || !ensure_buf(&g_exact_state_buf, &g_exact_state_cap, 262144u)) {
        g_result_len = 0;
        return 0u;
    }
    /* Zero meta prefix so we can determine written JSON length cleanly. */
    for (size_t i = 0; i < 4096u && i < g_result_cap; ++i) { g_result_buf[i] = 0u; }
    static const uint8_t empty[1] = { 0 };
    const uint8_t *safe_in = (ptr != (const uint8_t *)0 && len > 0u) ? ptr : empty;
    size_t safe_len = (ptr != (const uint8_t *)0) ? len : 0u;

    int32_t rc = clearnc_raw_exact_session_create(
        safe_in, safe_len,
        g_exact_state_buf, g_exact_state_cap,
        g_result_buf, g_result_cap
    );
    if (rc < 0) {
        size_t needed = (size_t)(-((int64_t)rc));
        if (!ensure_buf(&g_exact_state_buf, &g_exact_state_cap, needed + 1024u)) {
            g_result_len = 0;
            return 0u;
        }
        for (size_t i = 0; i < 4096u && i < g_result_cap; ++i) { g_result_buf[i] = 0u; }
        rc = clearnc_raw_exact_session_create(
            safe_in, safe_len,
            g_exact_state_buf, g_exact_state_cap,
            g_result_buf, g_result_cap
        );
    }
    g_result_len = cstr_len(g_result_buf, g_result_cap);
    if (rc <= 0) {
        g_exact_state_len = 0;
        g_exact_setup_count = 0;
        g_exact_ckpt_valid = 0;
        return 0u;
    }
    g_exact_state_len = (size_t)rc;
    g_exact_setup_count = clearnc_raw_exact_session_setup_count(g_exact_state_buf, g_exact_state_len);
    g_exact_ckpt_valid = 0;
    g_exact_ckpt_active = 0;
    g_exact_last_len = 0;
    g_exact_session_id += 1u;
    if (g_exact_session_id == 0u) { g_exact_session_id = 1u; }
    return g_exact_session_id;
}

__attribute__((export_name("clearnc_exact_session_setup_count")))
uint32_t studio_clearnc_exact_session_setup_count(uint32_t session_id) {
    if (session_id == 0u || session_id != g_exact_session_id || g_exact_state_len == 0u) {
        return 0u;
    }
    return g_exact_setup_count;
}

__attribute__((export_name("clearnc_exact_last_len")))
size_t studio_clearnc_exact_last_len(void) {
    return g_exact_last_len;
}

__attribute__((export_name("clearnc_exact_eval_frame")))
const uint8_t *studio_clearnc_exact_eval_frame(
    uint32_t session_id,
    uint32_t setup_idx,
    uint32_t seg_idx,
    double frac,
    int32_t include_features
) {
    (void)include_features;
    if (session_id == 0u || session_id != g_exact_session_id || g_exact_state_len == 0u) {
        g_exact_last_len = 0;
        return (const uint8_t *)0;
    }
    /* Avoid double-evaluating complex parts (25+s each!) due to tiny 4 MB initial buffers. */
    size_t init_cap = (g_exact_state_len > 20000u) ? 41943040u : 4194304u;
    if (!ensure_buf(&g_exact_frame_buf, &g_exact_frame_cap, init_cap) ||
        !ensure_buf(&g_exact_ckpt_a, &g_exact_ckpt_cap, init_cap)) {
        g_exact_last_len = 0;
        return (const uint8_t *)0;
    }
    if (g_exact_ckpt_b == (uint8_t *)0) {
        g_exact_ckpt_b = (uint8_t *)blood_alloc(g_exact_ckpt_cap, 16u);
        if (g_exact_ckpt_b == (uint8_t *)0) {
            g_exact_last_len = 0;
            return (const uint8_t *)0;
        }
    }

    static const uint8_t empty[1] = { 0 };
    const uint8_t *ckpt_in = g_exact_ckpt_valid
        ? (g_exact_ckpt_active == 0 ? g_exact_ckpt_a : g_exact_ckpt_b)
        : empty;
    size_t ckpt_in_len = g_exact_ckpt_valid ? g_exact_ckpt_cap : 0u;
    uint8_t *ckpt_out = (g_exact_ckpt_active == 0 ? g_exact_ckpt_b : g_exact_ckpt_a);

    int32_t rc = clearnc_raw_exact_eval_frame(
        g_exact_state_buf, g_exact_state_len,
        setup_idx, seg_idx, frac,
        ckpt_in, ckpt_in_len,
        g_exact_frame_buf, g_exact_frame_cap,
        ckpt_out, g_exact_ckpt_cap
    );
    for (int retry = 0; retry < 3 && rc < 0; retry++) {
        size_t needed = (size_t)(-((int64_t)rc)) + 4194304u;
        size_t old_cap = g_exact_ckpt_cap;
        if (!ensure_buf(&g_exact_frame_buf, &g_exact_frame_cap, needed)) {
            g_exact_last_len = 0;
            return (const uint8_t *)0;
        }
        if (needed > old_cap) {
            uint8_t *new_a = (uint8_t *)blood_alloc(needed, 16u);
            uint8_t *new_b = (uint8_t *)blood_alloc(needed, 16u);
            if (new_a == (uint8_t *)0 || new_b == (uint8_t *)0) {
                if (new_a) blood_free(new_a, needed);
                if (new_b) blood_free(new_b, needed);
                g_exact_last_len = 0;
                return (const uint8_t *)0;
            }
            if (g_exact_ckpt_valid && old_cap > 0u) {
                const uint8_t *src_ckpt = (g_exact_ckpt_active == 0 ? g_exact_ckpt_a : g_exact_ckpt_b);
                uint8_t *dst_ckpt = (g_exact_ckpt_active == 0 ? new_a : new_b);
                for (size_t bi = 0u; bi < old_cap; bi++) dst_ckpt[bi] = src_ckpt[bi];
            }
            blood_free(g_exact_ckpt_a, old_cap);
            blood_free(g_exact_ckpt_b, old_cap);
            g_exact_ckpt_a = new_a;
            g_exact_ckpt_b = new_b;
            g_exact_ckpt_cap = needed;
            ckpt_in = g_exact_ckpt_valid
                ? (g_exact_ckpt_active == 0 ? g_exact_ckpt_a : g_exact_ckpt_b)
                : empty;
            ckpt_in_len = g_exact_ckpt_valid ? g_exact_ckpt_cap : 0u;
            ckpt_out = (g_exact_ckpt_active == 0 ? g_exact_ckpt_b : g_exact_ckpt_a);
        }
        rc = clearnc_raw_exact_eval_frame(
            g_exact_state_buf, g_exact_state_len,
            setup_idx, seg_idx, frac,
            ckpt_in, ckpt_in_len,
            g_exact_frame_buf, g_exact_frame_cap,
            ckpt_out, g_exact_ckpt_cap
        );
    }
    if (rc <= 0) {
        g_exact_last_len = 0;
        return (const uint8_t *)0;
    }
    g_exact_ckpt_active = (g_exact_ckpt_active == 0) ? 1 : 0;
    g_exact_ckpt_valid = 1;
    g_exact_last_len = (size_t)rc;
    return g_exact_frame_buf;
}

__attribute__((export_name("clearnc_exact_step_deviation")))
const uint8_t *studio_clearnc_exact_step_deviation(
    uint32_t session_id,
    uint32_t setup_idx,
    uint32_t seg_idx,
    const uint8_t *step_tris_ptr,
    size_t step_tris_floats,
    float tol_mm
) {
    if (session_id == 0u || session_id != g_exact_session_id || g_exact_state_len == 0u) {
        g_exact_last_len = 0;
        return (const uint8_t *)0;
    }
    size_t init_cap = (g_exact_state_len > 20000u) ? 41943040u : 4194304u;
    if (!ensure_buf(&g_exact_frame_buf, &g_exact_frame_cap, init_cap)) {
        g_exact_last_len = 0;
        return (const uint8_t *)0;
    }
    static const uint8_t empty[1] = { 0 };
    const uint8_t *ckpt_in = g_exact_ckpt_valid
        ? (g_exact_ckpt_active == 0 ? g_exact_ckpt_a : g_exact_ckpt_b)
        : empty;
    size_t ckpt_in_len = g_exact_ckpt_valid ? g_exact_ckpt_cap : 0u;
    const uint8_t *tris_in = (step_tris_ptr != (const uint8_t *)0 && step_tris_floats > 0u) ? step_tris_ptr : empty;
    size_t tris_len = (step_tris_ptr != (const uint8_t *)0) ? (step_tris_floats * 4u) : 0u;

    int32_t rc = clearnc_raw_exact_step_deviation(
        g_exact_state_buf, g_exact_state_len,
        setup_idx, seg_idx,
        ckpt_in, ckpt_in_len,
        tris_in, tris_len,
        (double)tol_mm,
        g_exact_frame_buf, g_exact_frame_cap
    );
    if (rc < 0) {
        size_t needed = (size_t)(-((int64_t)rc)) + 1048576u;
        if (!ensure_buf(&g_exact_frame_buf, &g_exact_frame_cap, needed)) {
            g_exact_last_len = 0;
            return (const uint8_t *)0;
        }
        rc = clearnc_raw_exact_step_deviation(
            g_exact_state_buf, g_exact_state_len,
            setup_idx, seg_idx,
            ckpt_in, ckpt_in_len,
            tris_in, tris_len,
            (double)tol_mm,
            g_exact_frame_buf, g_exact_frame_cap
        );
    }
    if (rc <= 0) {
        g_exact_last_len = 0;
        return (const uint8_t *)0;
    }
    g_exact_last_len = (size_t)rc;
    return g_exact_frame_buf;
}

__attribute__((export_name("clearnc_exact_session_destroy")))
void studio_clearnc_exact_session_destroy(uint32_t session_id) {
    if (session_id != 0u && session_id == g_exact_session_id) {
        g_exact_state_len = 0;
        g_exact_setup_count = 0;
        g_exact_ckpt_valid = 0;
        g_exact_last_len = 0;
    }
}

__attribute__((export_name("clearnc_exact_session_free")))
void studio_clearnc_exact_session_free(uint32_t session_id) {
    studio_clearnc_exact_session_destroy(session_id);
}

#endif /* __wasm__ */
