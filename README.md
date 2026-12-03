# ClearNC

**Live Studio (runs 100% in-browser via WebAssembly — no backend required):** https://primeformlabs.github.io/clearnc/

**ClearNC** is a standalone, pure-Rust, human-readable, deterministic intermediate manufacturing language that compiles into controller-specific CNC G-code while enforcing strict compile-time safety rules, material-aware crash simulation, dependency-safe tool batching, multi-setup datum handoff, and full step-to-G-code traceability.

Zero heavy runtime dependencies (`serde` and `serde_json` only) — compiles both to a native CLI/HTTP server and to a standalone zero-import WebAssembly (`wasm32-unknown-unknown`) studio.

## Flavors (v1)

- **`lathe`** — Axisymmetric turning with explicit `dia` + `z` coordinates, CSS with mandatory `max_spindle`, `safe_index` turret retracts, chuck/tailstock keep-out checks, local turned-OD groove depth checks, OD/ID rough/finish, grooving, synchronized threading, centerline drilling/boring, and part-off. Targets **Syntec 22TA** and **Fanuc ISO turning**.
- **`mill_3axis`** — 3-Axis Cartesian milling across multi-setup programs, climb-preserving `mirror_x`/`mirror_y`, `bolt_circle`, `grid`, `rotate`, facing, level roughing, pocketing with islands, rest-machining, profiling, slotting, hole cycles + rigid tapping, edge breaks, 3D surface finishing, and explicit workholding transitions (`clamp_swap`, `reclamp`, `locate_datum`). Targets **Mitsubishi M80** and **Fanuc ISO milling**.
- **`mill_5axis`** — Reserved extension points (`work_plane`, `tool_axis`, `swarf`) for v2.

## Key Capabilities

- **Compile-Time Safety & Material-Aware Crash Simulator**:
  - Enforces lathe (`CNC-L01..L09`), milling (`CNC-M01..M15`), and cross-setup guards (missing datum references `CNC-M10`, two-sided pocket breakthrough `CNC-M11`, datum pickup order/probe type `CNC-M12`, overhanging carrier-tab / buried datum bore `CNC-M13`, unlocked Z-rotation `CNC-M14`, and an edge or jaw X/Y datum on block stock `CNC-M15`).
  - Simulates material removal (2D axisymmetric radial profile for lathe; exact progressive CAD solid + proportional square-cell voxel height-field for 3-axis milling) to catch rapid-into-stock (`CNC-SIM01`), workholding collisions (`CNC-SIM02`), and shank/reach/clearance violations (`CNC-SIM03`).
- **Dependency-Safe Tool-Change Batching**:
  - Automatically reorders independent operations inside barrier-free regions (`face_mill`, `clamp_swap`, `reclamp`, `locate_datum`, `part_off`, and `(order: strict)` steps remain hard barriers) while preserving hole sequences (`spot_drill -> drill -> tap`), contour dependencies, and zero collisions. Supports `Batched` and `Strict` modes.
- **Multi-Setup Datum Handoff (`reclamp` + `locate_datum`) & 3 Pickup Modes**:
  - **`Manual`** — Structured `M00` operator checklists (zero probe cycles).
  - **`Guided Macro`** — Mitsubishi M80 / Fanuc Custom Macro B `#3006=1` operator prompts capturing machine coordinates (`#5021`–`#5023`) into `G10 L2 P<n>`, with `#3000` span/twist sanity alarms and optional 2-point `ATAN` + `G68`/`G69` coordinate rotation.
  - **`With Probe`** — Renishaw Inspection Plus cycles (`G65 P9832`, `P9810`, `P9814`, `P9843` + `G68`/`G69`, `P9811`, `P9833`) with 3D ruby-tip touch probe animation.
  - Covers all 5 shop-floor workholding plans out of the box: Deck-and-Reseat in a hard vise (`examples/bearing_plate_two_sided_mill3.cnc`), Flush-Wall via end toe clamps (`examples/manifold_flush_wall_mill3.cnc`), Oversized Strap-Clamped plate with `G68` (`examples/large_plate_strap_g68_mill3.cnc`), Organic Curved Link on a dowel-pin subplate (`examples/curved_link_dowel_pins_mill3.cnc`), and Stepped Soft Jaws (`examples/sensor_bracket_mill3.cnc`).
- **ClearNC Studio (`web/`)**:
  - Browser IDE with schema-driven syntax highlighting, autocomplete, Tab-stop parameter autofill, exact progressive 3D CAD solid + Lathe 3D cutaway WebGL visualization, 3D multi-setup fixtures, and interactive `Auto-Pause` operator checkpoints (`Confirm & Resume Play`). Runs either against `clearnc serve` or 100% statically via `web/clearnc.wasm`.
  - **STEP-to-ClearNC Import via [Design2CNC](https://github.com/primeformlabs/design2cnc):** Drop `.step` / `.stp` 3D CAD models directly into Studio to run automated 3-axis milling or 2-axis lathe CAM completely client-side via Design2CNC's lazy-loaded WebAssembly module, or launch Studio straight from the CLI (`design2cnc compile part.step --studio`).

## Quickstart

```bash
# Run the full test suite (validator, optimizer, simulator, post-processors, HTTP & WASM APIs)
cargo test --all-targets

# Validate, inspect, and compile ClearNC programs
cargo run -- validate examples/drive_shaft_lathe.cnc
cargo run -- inspect  examples/bearing_plate_two_sided_mill3.cnc
cargo run -- compile  examples/drive_shaft_lathe.cnc --controller syntec_22ta
cargo run -- compile  examples/large_plate_strap_g68_mill3.cnc --controller mitsubishi_m80

# Launch the local ClearNC Studio web server
cargo run -- serve --port 4710 --web-dir web

# Build the standalone WebAssembly module
cargo build --target wasm32-unknown-unknown --release --lib
```

## License

Licensed under the [MIT License](LICENSE).
