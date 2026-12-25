# ClearNC Blood Port (`blood/`)

A complete, zero-dependency, 4-flavor, 59-machine port of the ClearNC CNC compiler, simulator, G-code verifier, exact-integer safety certifier, Studio HTTP server, formal FSM verification suite, and WebAssembly Studio module written in [Blood](https://github.com/anomalyco/blood) (`v0.0.19`).

## Workspace Layout

| Package | Path | Capabilities | Purpose |
|---|---|---|---|
| `clearnc_core` | `core/` | `caps: []` (strictly pure) | Lexer, parser, expander, 4-flavor static validator (`CNC-U*`/`M*`/`L*`/`5X*`/`MT*`), 59-machine registry, multi-tool & intent-only auto-params, cutting physics (`process_health`), all 4 CAM compilers & post-processors (`mill_3axis`, `lathe`, `mill_5axis`, `mill_turn`), 2.5D/3D simulation (`@derive(std.SoA)`), gouge verification, 4-flavor G-code verifiers, Macro-B emulator, pure-Blood Shewchuk exact geometry kernel (`robust_pred`, `exact_geom2d`, `exact_zstack`, `exact_bool3d`, `cad_csg3d`, `exact_session`), 4-flavor exact-integer safety gates (`certify`), setup cards, schema, pretty-printer, fluent AST builder, and multi-program `chain`. |
| `clearnc_cli` | `cli/` | `[.Fs, .Env, .Stdio, .Net, .Process]` | Full 13-command CLI (`validate`, `compile`, `simulate`, `certify`, `inspect`, `trace`, `setup-card`, `verify-nc`, `schema`, `examples-json`, `machines`, `chain`, `serve`) plus HTTP/1.1 Studio server (`serve.blood`) with deterministic `MemFs` router tests. |
| `clearnc_verify` | `verify/` | `caps: []` | Bounded model checking & 21-gate mutation suite (`modal_fsm`, `mill5_fsm`, `lathe_millturn_fsm`) via Blood `pkg/verify`. |
| `clearnc_wasm` | `wasm/` | `caps: []` | Safe `@export` WebAssembly Studio JSON ABI (`clearnc_schema`, `clearnc_machines`, `clearnc_validate`, `clearnc_compile`, `clearnc_certify`, `clearnc_verify_nc`). |

### Key Blood Architecture Highlights
- **Compile-time capability isolation:** `clearnc_core` and `clearnc_wasm` declare `caps: []` — enforced by the compiler so core CAM/safety code can never touch the filesystem, network, clock, or environment.
- **Linear safety tokens:** Every flavor compiler returns a `linear UnverifiedPlan` that can only be consumed by its independent G-code verifier to produce a `VerifiedGCode` token.
- **Always-on checked integer arithmetic:** Exact-integer micron (`i64` µm) and millidegree (`i64` mdeg) safety gates run with checked overflow even in `--release` (`-O3`).
- **Zero external runtime dependencies:** JSON (`std.Json`), HTTP/TCP (`std.sys.Net`), property testing (`std.Tape`), and Shewchuk adaptive-precision geometry (`robust_pred` + `exact_geom2d`) are 100% pure Blood.

## Prerequisites

- **Blood `v0.0.19`** (`blood` on `PATH`)
- **`lld`** (for fast native linking)
- **`clang-19` + `lld-19`** (for linking `--target wasm32-unknown-unknown` WebAssembly modules)

## Common Commands

Run all commands from inside `blood/`:

```bash
# Type, effect, capability, and ownership check across all 4 packages
blood check

# Lint all 4 packages (0 findings required)
blood lint core/ cli/ verify/ wasm/

# Run all 355 unit, property (std.Tape), formal FSM (pkg/verify), MemFs, and 19-example tests
blood test

# Build the release native CLI binary
blood build --release clearnc_cli.main -o target/clearnc-blood

# Build the release WebAssembly Studio binary (requires clang-19 + lld-19)
BLOOD_CC=clang-19 blood build clearnc_wasm --release --emit cdylib \
  --target wasm32-unknown-unknown -o target/clearnc_blood.wasm
```

### Example CLI Usage

```bash
# List all 59 built-in machine profiles
./target/clearnc-blood machines

# Validate, compile, simulate, and certify any ClearNC example
./target/clearnc-blood certify ../examples/sensor_bracket_mill3.cnc --controller haas_vf2ss
./target/clearnc-blood certify ../examples/manifold_5sided_mill5.cnc --controller fanuc_5axis
./target/clearnc-blood certify ../examples/drive_shaft_lathe.cnc --controller syntec_22ta
./target/clearnc-blood certify ../examples/drive_hub_integrex_i200st.cnc --controller mazak_integrex_i200st

# Launch the Studio HTTP server
./target/clearnc-blood serve --port 8080 --web-dir ../web --examples-dir ../examples
```

## Verification & Benchmark Summary (vs. Rust Reference)

| Dimension | Blood (`blood/`) | Rust (`src/`) |
|---|---:|---:|
| **Examples verified (`compile` + `certify`)** | **19/19 (100%)** | 19/19 (100%) |
| **Built-in machines verified** | **59/59 (100%)** | 59/59 (100%) |
| **Workspace tests / lints** | **355/355 passed, 0 lint findings** | — |
| **External runtime crates** | **0** | 5 (`serde`, `serde_json`, `i_overlay`, `i_triangle`, `robust`) |
| **Production LOC** | **102,397 LOC** (122,264 total w/ tests & verify) | 229,423 LOC `src/` (311,171 total w/ `tests/`) |
| **Release CLI binary (`-O3`, raw / gzip-9)** | **5.99 MiB / 2.68 MiB** | 11.15 MiB / 4.30 MiB |
| **Release WASM32 (`-O3`, raw / gzip-9)** | **5.78 MiB / 1.91 MiB** | 6.97 MiB / 1.89 MiB |
| **Cold release build (`-O3`, idle VM)** | **97.8s** (`28.2s` check + `69.6s` build) | 488.4s (`8m 08s`) |
| **Post-1-line-edit `check`** | **0.33s** | 39.27s |
| **Post-1-line-edit scoped `certify` tests** | **2.75s** (`14 ms` warm cached) | 49.79s (`39.6s` warm) |
| **Peak RSS (`sensor_bracket_mill3` compile)** | **13.68 MiB** | 21.73 MiB |
