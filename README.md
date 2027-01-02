# ClearNC

**Live Studio (runs 100% in-browser via WebAssembly â€” no backend required):** https://primeformlabs.github.io/clearnc/

**ClearNC** is a standalone, pure-Rust, human-readable, deterministic intermediate manufacturing language that compiles into controller-specific CNC G-code while enforcing strict compile-time safety rules, material-aware crash simulation, dependency-safe tool batching, multi-setup datum handoff, and full step-to-G-code traceability.

Minimal runtime dependencies (`serde`, `serde_json`, plus the pure-Rust `i_overlay`, `i_triangle` and `robust` geometry crates for the Exact 3D kernel; no C/C++ or system libraries) â€” compiles both to a native CLI/HTTP server and to a standalone zero-import WebAssembly (`wasm32-unknown-unknown`) studio.

## Flavors (v0.31.0)

ClearNC ships **four production flavors**, all compiled, simulated, G-code-verified and formally certified:

- **`lathe`** â€” Axisymmetric turning with explicit `dia` + `z` coordinates, CSS with mandatory `max_spindle`, `safe_index` turret retracts, chuck/tailstock keep-out checks, local turned-OD groove depth checks, OD/ID rough/finish, grooving, synchronized threading, centerline drilling/boring, and part-off. Targets **Syntec 22TA**, **Fanuc ISO turning**, and DN Solutions / Okuma / Mazak / Haas class turning centres.
- **`mill_3axis`** â€” 3-Axis Cartesian milling across multi-setup programs, climb-preserving `mirror_x`/`mirror_y`, `bolt_circle`, `grid`, `rotate`, facing, level roughing, pocketing with islands, rest-machining, profiling, slotting, hole cycles + rigid tapping, edge breaks, 3D surface finishing, and explicit workholding transitions (`clamp_swap`, `reclamp`, `locate_datum`). Targets **Mitsubishi M80**, **Fanuc ISO milling**, Haas, Okuma, Makino, DMG MORI and more.
- **`mill_5axis`** â€” Full 5-axis milling with 3+2 `work_plane` and simultaneous RTCP `sampled_5axis` (`G43.4` / `TRAORI`), rotary-axis limit and orientation guards (`CNC-5X*`), and 5-sided machining on trunnion / head-table machines.
- **`mill_turn`** â€” Mill-turn (Integrex-class) programs combining C-axis/Y-axis milling and turning on one machine with mill-turn safety guards (`CNC-MT*`).

**55 machine profiles across 17 OEMs** (Haas, DMG MORI, Okuma, Mazak, Makino, DN Solutions, Fanuc, Siemens, Mitsubishi, Syntec, Hermle, Brother, Matsuura, Jyoti, BFW, LMW, ACE, â€¦), each with its own controller dialect, travel limits and post-processor.

## Key Capabilities

- **Compile-Time Safety & Material-Aware Crash Simulator**:
  - **116 diagnostic codes** across `CNC-L*` (lathe), `CNC-M*` (3-axis milling, up to `CNC-M25` sibling-boss clearance), `CNC-5X*` (5-axis), `CNC-MT*` (mill-turn), `CNC-SIM01..09` (crash/physics simulation) and `CNC-GC*` (closed-loop G-code verification, including the `CNC-GC12` controller-compliance gate).
  - Enforces lathe (`CNC-L*`), milling (`CNC-M*`), and cross-setup guards (missing datum references `CNC-M10`, two-sided pocket breakthrough `CNC-M11`, datum pickup order/probe type `CNC-M12`, overhanging carrier-tab / buried datum bore `CNC-M13`, unlocked Z-rotation `CNC-M14`, and an edge or jaw X/Y datum on block stock `CNC-M15`).
  - Simulates material removal (2D axisymmetric radial profile for lathe; exact progressive CAD solid + proportional square-cell voxel height-field for 3-axis milling) to catch rapid-into-stock (`CNC-SIM01`), workholding collisions (`CNC-SIM02`), and shank/reach/clearance violations (`CNC-SIM03`), illegal axial plunges by non-centre-cutting tools (`CNC-SIM04`), and unplanned cutting-engagement spikes (`CNC-SIM05`). `CNC-SIM06..09` add vise-grip and workpiece-support physics: zero-grip jaws (`CNC-SIM06`), a workpiece split inside the vise (`CNC-SIM07`), loose scrap slugs (`CNC-SIM08`) and parallels resting under air (`CNC-SIM09`).
  - **Multi-Stage Workholding & Inline Voxel Physics**: A single program can chain several workholding stages (e.g. roughing on a vise, flip, finish on soft jaws or a subplate). Stock is carried from stage to stage as an inline voxel model, so engagement, plunge and collision physics are evaluated on the material actually left by the previous stage â€” see `examples/mocha01_bedplate_multistage_mill3.cnc` (MOCHA-01).
  - **Closed-Loop `.nc` Verification**: The emitted G-code is re-parsed, re-simulated against the voxel stock and cross-checked against the intent (`CNC-GC*`: gouges, collisions, uncancelled modal state, missing feed), so what is verified is the exact program the controller will run.
  - **Formal Proof (`--prove`)**: Certifies the final G-code with the Lean 4 `SafetyGate` kernel when the `clearnc-certify` binary is available, and with a 1:1 exact-integer Rust port (`engine: "wasm_safety_gate"`) in the browser/WASM.
- **Exact 3D Kernel (v0.25)**: A single physically exact 3D engine built on 1 Âµm integer swept-volume geometry and BVH-localized exact 3D booleans (backed by `i_overlay`, `i_triangle` and `robust`) replaces the old voxel / CAD-solid resolution tiers. It renders exact cutter geometry mid-cut, 118Â°/140Â° drill tips, edge-break chamfers and multi-setup carryover at 60 fps, with an exact Measure tool and 3D STEP deviation compare. It still ships as a zero-import WASM module.
- **Workholding Under-Support 3D & Plate Rigidity**: Model risers, parallels and wing supports beneath thin plates; `CNC-M23` flags clamps sitting over unsupported air and `CNC-M24` computes cantilever overhang and Eulerâ€“Bernoulli plate deflection under cutting forces. Supports are rendered and measurable in 3D.
- **U-Drill, Deep-Flute HEM & Auto-Defaults Transparency**:
  - First-class `u_drill` / `indexable_drill` support (milling, turning, mill-turn) with dedicated auto-defaults, process health, shop-floor safety checks, flat-bottom 3D geometry and eccentric lathe boring.
  - Deep-Flute HEM: open pockets and side-facing with solid endmills use light radial engagement, deflection-coupled axial depth and radial chip thinning feed boost; drill peck-vs-depth is guarded.
  - Auto-Defaults Transparency: every value ClearNC fills in for you is shown with an explainable diff, so nothing about the program is silent.
- **Multi-Tool Intent Material Removal (v0.27.0)**: pocket and level-rough operations accept `tools: [face_63, rough_12, finish_6]` or `tools: auto`, with `optimize: balanced | fastest | tool_life` and optional `finish: true`. Studio shows a per-plan breakdown of dispatched tools, volume share, cycle-time savings and skip reasons.
- **Deep-Flute HEM Outside Profiling & Native Multi-Contour Lists (v0.27.1â€“v0.27.4)**: `profile_outside` accepts `strategy: auto | conventional | hem`, `chip_thinning` and multi-tool intent with deflection-coupled axial depth, radial chip thinning and open-air linking. Milling ops accept native multi-contour lists (`contours: [...]` / `boundaries: [...]`) with shortest-travel sequencing and sibling-boss keep-out (`CNC-M25`), `stock`/`datum` accept `pre_machined: [...]` faces, and tubular/pre-bored stock carries bore geometry cleanly across setups.
- **3D Volumetric Multi-Setup STEP Match (v0.26.2)**: multi-setup 3-axis/indexed programs are checked against the cumulative 3D voxel solid, including Op 2+ underside walls and vise-jaw/overhang zones; relieved necks now honor real wall clearance in `CNC-SIM03`.
- **Language-Native Probe Pickup & Program-Controlled Tooling (v0.26.0)**: programs and Shop Tool Cribs can declare touch-probe stylus geometry, feeds and `macro_dialect`; datum pickup can be automatic, and `tool_order` / pickup modes can be set directly from the program.
- **Universal Controller-Aware G-Code Sanitizer (v0.27.1)**: every post-processor emits pure 7-bit printable ASCII, strips unsafe control symbols and nested comment parentheses while preserving Macro B / Siemens cycles, adds the hard `CNC-GC12` compliance gate, and exports controller-safe filenames with CRLF normalization.
- **Dependency-Safe Tool-Change Batching**:
  - Automatically reorders independent operations inside barrier-free regions (`face_mill`, `clamp_swap`, `reclamp`, `locate_datum`, `part_off`, and `(order: strict)` steps remain hard barriers) while preserving hole sequences (`spot_drill -> drill -> tap`), contour dependencies, and zero collisions. Supports `Batched` and `Strict` modes.
- **Multi-Setup Datum Handoff (`reclamp` + `locate_datum`) & 3 Pickup Modes**:
  - **`Manual`** â€” Structured `M00` operator checklists (zero probe cycles).
  - **`Guided Macro`** â€” Mitsubishi M80 / Fanuc Custom Macro B `#3006=1` operator prompts capturing machine coordinates (`#5021`â€“`#5023`) into `G10 L2 P<n>`, with `#3000` span/twist sanity alarms and optional 2-point `ATAN` + `G68`/`G69` coordinate rotation.
  - **`With Probe`** â€” Renishaw Inspection Plus cycles (`G65 P9832`, `P9810`, `P9814`, `P9843` + `G68`/`G69`, `P9811`, `P9833`) with 3D ruby-tip touch probe animation.
  - Covers all 5 shop-floor workholding plans out of the box: Deck-and-Reseat in a hard vise (`examples/bearing_plate_two_sided_mill3.cnc`), Flush-Wall via end toe clamps (`examples/manifold_flush_wall_mill3.cnc`), Oversized Strap-Clamped plate with `G68` (`examples/large_plate_strap_g68_mill3.cnc`), Organic Curved Link on a dowel-pin subplate (`examples/curved_link_dowel_pins_mill3.cnc`), and Stepped Soft Jaws (`examples/sensor_bracket_mill3.cnc`).
- **ClearNC Studio (`web/`)**:
  - **4-level machining hierarchy** shared by the Steps Timeline, Load & Health, Diagnostics and Visualize views: Setup â†’ Stage (only when multi-stage clamping exists) â†’ Step â†’ Operation, with filters.
  - Single-row desktop top bar, unified compile/certification status pill, account/company menu, and an on-demand multi-tool plan breakdown card.
  - Browser IDE with schema-driven syntax highlighting, autocomplete, Tab-stop parameter autofill, exact progressive 3D CAD solid + Lathe 3D cutaway WebGL visualization, 3D multi-setup fixtures, and interactive `Auto-Pause` operator checkpoints (`Confirm & Resume Play`). Runs either against `clearnc serve` or 100% statically via `web/clearnc.wasm`.
  - **STEP-to-ClearNC Import via [Design2CNC](https://github.com/primeformlabs/design2cnc):** Drop `.step` / `.stp` 3D CAD models directly into Studio to run automated 3-axis milling or 2-axis lathe CAM completely client-side via Design2CNC's lazy-loaded WebAssembly module, or launch Studio straight from the CLI (`design2cnc compile part.step --studio`). Ships the 11-tool Mitsubishi M80 shop crib preset in local and Company Tools & Setup.

- **Shop-Floor CLI Flags** (`clearnc compile|validate|certify|inspect|trace|simulate <file.cnc>`):
  - `--prove` â€” formally certify the emitted G-code (Lean 4 kernel / 1:1 Rust safety gate).
  - `--safe-restart` â€” emit restart-safe G-code with a safe-start block so a program can be resumed after an interruption.
  - `--setup-card` â€” generate the operator setup card (`clearnc setup-card <file.cnc> --format md|json|text`) listing workholding, datums, tools and stages.
  - `--stage <name>` (alias `--only-stage`) and `--resume-from-stage <name>` â€” emit a single workholding stage, or resume a multi-stage job from a given stage (with `--stage-from-z` / `--stage-already-at-z` / `--skip-face-stage` for mid-job restarts).
  - `--m01` (alias `--optional-stop`) â€” insert optional-stop `M01` checkpoints between operations.
  - `--tool-setup` â€” emit the tool-setup sheet (tool list, lengths/offsets, holders, stick-out).
- **Mobile Studio 2.0 (offline PWA + signed Android APK)**:
  - Studio is an installable, fully offline **PWA** (service worker + web manifest) with a touch-first mobile layout; everything â€” compiler, simulator, 3D viewer â€” runs from `web/clearnc.wasm` with no network.
  - A Capacitor wrapper (`mobile/capacitor/`) packages Studio into a universal, air-gapped, **signed Android `.apk`** published with every release.
- **Self-Hostable Team Workspaces** (`deploy/node-team/`): a zero-dependency Node.js server (Nginx + systemd) providing accounts / optional Microsoft Entra ID SSO, multi-tenant teams and invite links, shared folders, file version history with 1-click restore, live WebSocket sync, edit locks and 4-tier RBAC. **Company-Scoped Tools & Setup Sync** keeps each company's shop tool cribs and setup presets in sync live across all of its members (Viewers get read-only protection) without touching personal local presets. A Cloudflare Workers variant in `deploy/cloudflare-team/` shares the same protocol, RBAC contract and parity test suite.

## Example ClearNC Program (`.cnc`) & AI-Agent Onboarding

ClearNC supports **Intent-Only mode**: specify geometry, tooling, and workholding with explicit physical units, and ClearNC derives material-safe speeds, feeds, step-downs, and tool order automatically while verifying 0 collisions in 3D:

```clearnc
clearnc v1

program "Bracket_Op1" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6" (95 HB)
}

stock { form: block, size: (100mm, 80mm, 25mm) }

tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 34mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }
}

contour cav { rect center: (0mm, 0mm), size: (60mm, 44mm), corner_rad: 6mm }

setup "Op 1 - Top Side" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }

  step "Rough & finish pocket" {
    pocket         { tool: em10, boundary: cav, z_top: 0mm, z_bottom: -10mm, leave_wall: 0.2mm }
    profile_inside { tool: em10, contour:  cav, z_top: 0mm, z_bottom: -10mm, comp_mode: wear }
  }
}
```

### AI Agent Onboarding (1-Line Prompt)
Point Claude Code, Cursor, Codex, Antigravity, or any LLM agent at ClearNC with:
> `"Read skills/clearnc/SKILL.md (or https://primeformlabs.github.io/clearnc/llms.txt) and use clearnc check --json / clearnc compile --compact --json to write and verify ClearNC programs."`

- **Agent Skill & References:** [`skills/clearnc/SKILL.md`](skills/clearnc/SKILL.md) Â· [`AGENTS.md`](AGENTS.md)
- **Web LLM Context & Live JSON Schema:** [`web/llms.txt`](web/llms.txt) Â· [`web/llms-full.txt`](web/llms-full.txt) Â· [`web/schema.json`](web/schema.json) Â· [Interactive Tutorial](https://primeformlabs.github.io/clearnc/tutorial.html)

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

# Prove, plan and resume
cargo run -- compile  examples/mocha01_bedplate_multistage_mill3.cnc --prove --safe-restart --m01 --tool-setup
cargo run -- setup-card examples/mocha01_bedplate_multistage_mill3.cnc --format md
cargo run -- compile  examples/mocha01_bedplate_multistage_mill3.cnc --resume-from-stage "1B Edge Clamps Inset"

# Build the standalone, size-optimized WebAssembly module (wasm-opt from binaryen is optional locally; CI always runs it)
cargo build --target wasm32-unknown-unknown --profile wasm-release --lib
wasm-opt -Oz --enable-bulk-memory --enable-nontrapping-float-to-int \
  target/wasm32-unknown-unknown/wasm-release/clearnc.wasm -o web/clearnc.wasm

# Enforce the WASM size ceiling and compile-latency budget used by CI
node scripts/ci_perf_budget.mjs
```

## License

Licensed under the [MIT License](LICENSE).
