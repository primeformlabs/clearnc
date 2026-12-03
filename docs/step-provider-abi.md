# ClearNC Studio — External STEP-to-ClearNC WASM Provider ABI & Contract

ClearNC Studio supports importing `.step` / `.stp` 3D CAD models through a **pluggable, lazy-loaded external WebAssembly provider**. The official open-source provider is **[Design2CNC](https://github.com/primeformlabs/design2cnc)** (MIT-licensed, by [Design2Order](https://design2order.in)), which compiles pure-Rust SolidCore B-Rep recognition, 3-axis milling CAM, and 2-axis lathe CAM into a zero-import `design2cnc.wasm` binary. No STEP-to-CAM kernel is bundled inside `primeformlabs/clearnc`; any open-source, commercial, or self-hosted WebAssembly module implementing the zero-import C-ABI and JSON contract below plugs directly into ClearNC Studio.

### Direct CLI → Studio Launch (`#cnc=...`)
CLI tools such as `design2cnc compile part.step --studio` can open a generated `.cnc` program directly inside ClearNC Studio using a strictly client-side URL hash fragment (never sent to any server):

```text
https://primeformlabs.github.io/clearnc/studio.html#cnc=<base64url-utf8-clearnc>&title=<part_name>
```

ClearNC Studio decodes the program into the local browser workspace, compiles and simulates it in 3D immediately, and clears the hash via `history.replaceState`.

---

## 1. Configuration & Lazy Loading

ClearNC Studio loads external providers **strictly on demand** (on the first STEP import or explicit **Verify Provider** check) inside an isolated ES-module Web Worker (`web/clearnc-step-worker.js`). Three configuration paths are supported (in precedence order):

1. **Embedder HTML Attribute:**
   ```html
   <clearnc-studio step-provider-url="https://example.com/my-step-provider.wasm"></clearnc-studio>
   ```
2. **Embedder Programmatic JS API:**
   ```js
   const studio = document.querySelector('clearnc-studio');
   // HTTPS URL:
   studio.setStepProvider({ url: 'https://example.com/my-step-provider.wasm' });
   // Pre-loaded WASM bytes:
   studio.setStepProvider({ bytes: myWasmUint8Array, name: 'Custom STEP Engine' });
   // Custom JS adapter:
   studio.setStepProvider({ adapter: { evaluate: async (stepBytes, req, opts) => ({ ok: true, clearnc_source: '...' }) } });
   // Revert to user Studio Settings:
   studio.setStepProvider(null);
   ```
3. **User Studio Settings (`Tools & Setup → STEP Provider`):**
   - Configure a CORS-enabled HTTPS `.wasm` URL (persisted locally in `localStorage`).
   - Select or drag-and-drop a local `.wasm` file from disk (optionally cached locally in browser `IndexedDB` — never uploaded to any server).
   - Optionally enable the lightweight built-in **Mock / Test Provider** for offline UI demos and contract testing.

---

## 2. Zero-Import WebAssembly C-ABI (`wasm32-unknown-unknown`)

The external `.wasm` binary must instantiate with **zero JavaScript host imports**:

```js
WebAssembly.instantiate(module, {});
```

### Required Exports

| Export | Signature | Description |
|---|---|---|
| `memory` | `WebAssembly.Memory` | Exported linear memory buffer |
| `alloc` | `(len: usize) -> *mut u8` | Allocate `len` bytes in linear memory for host writes |
| `free` | `(ptr: *mut u8, len: usize)` | Release buffer previously allocated with `alloc` |
| `result_ptr` | `() -> *const u8` | Byte offset of UTF-8 JSON result in linear memory |
| `result_len` | `() -> usize` | Byte length of UTF-8 JSON result in linear memory |
| `step_to_nc_eval` | `(step_ptr: *const u8, step_len: usize, req_ptr: *const u8, req_len: usize) -> i32` | Evaluate raw `.step`/`.stp` bytes + UTF-8 JSON request; return `0` on success, non-zero on error |

### Calling Sequence & Linear Memory Safety

ClearNC Studio's Worker (`web/clearnc-step-worker.js`) enforces the following sequence:

1. Allocate `step_ptr = alloc(step_bytes.length)` and copy raw `.step` bytes into a **fresh** `new Uint8Array(exports.memory.buffer, step_ptr, step_len)` view (guarding against `memory.grow`).
2. Allocate `req_ptr = alloc(req_json_bytes.length)` and copy UTF-8 request JSON into a **fresh** `new Uint8Array(exports.memory.buffer, req_ptr, req_len)` view.
3. Call `status = step_to_nc_eval(step_ptr, step_len, req_ptr, req_len)`.
4. Read `out_ptr = result_ptr()` and `out_len = result_len()` using a **fresh** `new Uint8Array(exports.memory.buffer, out_ptr, out_len)` view and parse as UTF-8 JSON.
5. In a `finally` block, call `free(req_ptr, req_len)` and `free(step_ptr, step_len)` unless a `WebAssembly.RuntimeError` trap occurred (on trap, the Worker discards the poisoned instance and re-instantiates cleanly from the cached `WebAssembly.Module` on the next call).

### Minimal Rust (`wasm32-unknown-unknown`) Skeleton

```rust
use std::cell::RefCell;

thread_local! {
    static RESULT_BUF: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
}

#[no_mangle]
pub extern "C" fn alloc(len: usize) -> *mut u8 {
    let mut buf = Vec::<u8>::with_capacity(len);
    let ptr = buf.as_mut_ptr();
    std::mem::forget(buf);
    ptr
}

#[no_mangle]
pub unsafe extern "C" fn free(ptr: *mut u8, len: usize) {
    if !ptr.is_null() && len > 0 {
        let _ = Vec::from_raw_parts(ptr, 0, len);
    }
}

#[no_mangle]
pub extern "C" fn result_ptr() -> *const u8 {
    RESULT_BUF.with(|b| b.borrow().as_ptr())
}

#[no_mangle]
pub extern "C" fn result_len() -> usize {
    RESULT_BUF.with(|b| b.borrow().len())
}

#[no_mangle]
pub unsafe extern "C" fn step_to_nc_eval(
    step_ptr: *const u8,
    step_len: usize,
    req_ptr: *const u8,
    req_len: usize,
) -> i32 {
    let _step_bytes = std::slice::from_raw_parts(step_ptr, step_len);
    let _req_bytes = std::slice::from_raw_parts(req_ptr, req_len);
    let out = br#"{"ok":true,"process_family":"mill_3axis","clearnc_source":"clearnc v1\n..."}"#;
    RESULT_BUF.with(|b| {
        let mut v = b.borrow_mut();
        v.clear();
        v.extend_from_slice(out);
    });
    0
}
```

---

## 3. Request JSON Schema (`req_ptr` / `req_len`)

```json
{
  "part_name": "bracket",
  "process_override": "auto",
  "material_family": "aluminum",
  "material_grade": "AL6061-T6",
  "controller": "mitsubishi_m80",
  "machine_profile": {
    "id": "mitsubishi_m80",
    "name": "3-Axis VMC",
    "flavor": "mill_3axis",
    "controller": "mitsubishi_m80",
    "dialect": "mitsubishi_m80",
    "maximum_spindle_speed_rpm": 12000,
    "spindle_power_kw": 11,
    "travels": { "x": 800, "y": 500, "z": 500 }
  },
  "tools": [
    {
      "assembly_id": "EM-10",
      "name": "10mm 3F Flat End Mill",
      "category": "end_mill",
      "diameter_mm": 10.0,
      "flute_length_mm": 28.0,
      "reach_mm": 50.0,
      "flutes": 3,
      "shank_diameter_mm": 10.0,
      "holder_diameter_mm": 36.0,
      "pocket": 3,
      "tool_number": 3,
      "length_offset_number": 3,
      "diameter_offset_number": 3,
      "tool_material": "carbide"
    }
  ],
  "stock_override": null,
  "stock_allowance_mm": 2.0,
  "workholding": {
    "type": "hard_vise",
    "parallels_height_mm": 32,
    "jaw_grip_height_mm": 6,
    "jaw_width_mm": 150,
    "clamp_clearance_z_mm": 18
  },
  "program_number": 1001,
  "optimize_tool_changes": true,
  "resolution": "standard",
  "include_simulation": false,
  "include_geom_verify": false,
  "split_lathe_setups": false,
  "preview_only": false,
  "include_cad_mesh": true,
  "mesh_deflection_mm": null
}
```

### Optional `v0.2.0` 3D Preview & Target CAD Overlay Request Fields
- `preview_only?: boolean` — When `true`, parse the STEP solid, compute `classification_summary` + `process_family`, and return `cad_mesh` (`frame: "raw_step"`, `clearnc_source: ""`) without running CAM planning so Studio can render an interactive 3D preview inside the Import modal immediately on drop.
- `include_cad_mesh?: boolean` — When `true` on full generation, return `cad_mesh` transformed into the exact ClearNC Op 1 machining datum frame (`frame: "op1_datum"`) so Studio can overlay the translucent target STEP solid onto the 3D machined simulation.
- `mesh_deflection_mm?: number` — Optional chordal tessellation deflection hint in mm (omit for adaptive lightweight default).

### Explicit `stock_override` Variants

- **Milling Block:** `{ "shape": "block", "x_mm": 120, "y_mm": 80, "z_mm": 30 }`
- **Lathe Round Bar:** `{ "shape": "round_bar", "diameter_mm": 50, "length_mm": 110, "stickout_mm": 80 }`
- **Auto Sizing:** `null` (provider sizes stock from STEP bounding box using `stock_allowance_mm`)

---

## 4. Response JSON Schema (`result_ptr` / `result_len`)

### Success (`status === 0`)

```json
{
  "ok": true,
  "process_family": "mill_3axis",
  "part_name": "bracket",
  "material": "AL6061-T6",
  "controller": "mitsubishi_m80",
  "classification_summary": {
    "status": "classified",
    "family": "mill_3axis",
    "confidence": 0.96
  },
  "clearnc_source": "clearnc v1\nprogram \"bracket\" { ... }",
  "estimated_cycle_seconds": 142.5,
  "cad_mesh": {
    "format": "indexed_f32_le_b64",
    "positions_f32_b64": "<base64 LE f32[vertex_count * 3] in mm>",
    "normals_f32_b64": "<base64 LE f32[vertex_count * 3]>",
    "indices_u32_b64": "<base64 LE u32[triangle_count * 3]>",
    "edges_f32_b64": "<optional base64 LE f32[edge_segment_count * 6]>",
    "vertex_count": 24,
    "triangle_count": 12,
    "edge_segment_count": 12,
    "bbox_mm": { "min": [-50, -30, -22], "max": [50, 30, -2] },
    "dimensions_mm": { "x": 100, "y": 60, "z": 20 },
    "frame": "op1_datum",
    "units": "mm",
    "coordinate_convention": "mill_op1_workpiece"
  },
  "warnings": [],
  "errors": []
}
```

#### `cad_mesh` Coordinate-Frame Conventions
- `frame: "raw_step"`, `coordinate_convention: "raw_step_mm"` — Raw STEP coordinates in mm (returned on `preview_only: true`); Studio centers on `bbox_mm` midpoint for pre-generation preview orbit.
- `frame: "op1_datum"`, `coordinate_convention: "mill_op1_workpiece"` — Exact ClearNC 3-axis Op 1 datum (`X`/`Y` centered on Op 1 stock, `Z = 0` at stock top face, part extending into `-Z`).
- `frame: "op1_datum"`, `coordinate_convention: "lathe_op1_spindle_z"` — Exact ClearNC lathe Op 1 datum (spindle centerline along `Z`, front face at `Z = 0`, part in `[-L, 0]`); Studio maps `(x, y, z) -> (z, x, y)` automatically to overlay 1:1 on the 3D revolved cutaway bar.

Providers may also optionally return `compiled_gcode`, `setups_nc`, `source_map`, `validation`, `gcode_verification`, or `simulation`. ClearNC Studio always treats `clearnc_source` as the primary editable artifact, saves it to **My Programs**, applies the active Tool Crib's decoupled `T`/`H`/`D` `tool_offsets`, and runs Studio's own local `clearnc.wasm` static safety validator, 3D CAD/voxel crash simulator, `CNC-GC06` finished-part gouge verifier, and native controller G-code post-processor.

### Error (`status !== 0`)

```json
{
  "ok": false,
  "error": "Human-readable failure or manufacturability blocker description"
}
```

---

## 5. Tool Crib JSON Format & Compiler `tool_offsets`

Exported Tool Cribs use schema `"clearnc-tool-crib-v1"` and can be freely shared or backed up across browsers with zero server dependency. When **Apply T/H/D offsets to compiler** is enabled in ClearNC Studio, the active Tool Crib maps every tool's logical `assembly_id` into ClearNC's `tool_offsets` request field:

```json
{
  "EM-10": {
    "tool_number": 3,
    "length_offset_number": 13,
    "diameter_offset_number": 23
  }
}
```

This guarantees decoupled tool pocket (`T`), length offset (`H`), and cutter compensation (`D`) registers — or lathe `TxxYY` station/offset pairs — work identically for hand-authored and STEP-generated `.cnc` programs.
