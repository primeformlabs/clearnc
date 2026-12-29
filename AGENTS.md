# AGENTS.md — ClearNC Coding & Manufacturing Agent Guide

ClearNC is a deterministic, crash-verified, pure-Rust CNC programming language (`.cnc` -> controller-native `.nc`/`.mpf`/`.min`) across 4 production flavors (`mill_3axis`, `lathe`, `mill_5axis`, `mill_turn`) and 55 built-in machine profiles.

## 1. Writing or Debugging `.cnc` Programs

**Always read [skills/clearnc/SKILL.md](skills/clearnc/SKILL.md) first.** It contains the canonical syntax rules, the 25-row *"Write this | Not this"* table, Intent-Only physics auto-derivation rules, and minimal working templates for all 4 flavors.

### Fast Agent Inner Loop
1. **Sub-50ms machine-aware static check + auto-derived speeds/feeds:**
   ```bash
   clearnc check part.cnc --controller mitsubishi_m80 --json
   # or pipe from stdin without temp files:
   clearnc check - --controller mitsubishi_m80 --json
   ```
2. **Compact full compile + 3D crash simulation + closed-loop `.nc` verification (`~10 KB` JSON):**
   ```bash
   clearnc compile part.cnc --controller mitsubishi_m80 --compact --json
   ```
3. **Formal G-code safety gate certification (runs offline in Rust or Lean 4):**
   ```bash
   clearnc certify part.cnc --controller mitsubishi_m80 --json
   ```
4. **Zero-guess offline lookup (never guess parameter names or error meanings):**
   ```bash
   clearnc show pocket
   clearnc show workholding
   clearnc show mitsubishi_m80
   clearnc explain CNC-M03
   clearnc machines --flavor mill_3axis
   clearnc guide quickstart
   ```
5. **Canonical formatting:**
   ```bash
   clearnc fmt part.cnc --write
   ```
6. **Stdio MCP server (for MCP-capable AI clients):**
   ```bash
   clearnc mcp
   ```

## 2. Developing the ClearNC Compiler (`src/` & `web/`)

- **Single source of truth for schema & docs:**
  - `src/schema.rs` (`build_schema()`) powers Studio autocomplete, `clearnc show`, `clearnc schema`, `web/schema.json`, and generated sections in `skills/clearnc/`.
  - `src/agent_cli.rs` (`diagnostic_catalog()`, `generate_*()`) powers `clearnc explain`, `clearnc guide`, and reference docs.
  - `src/validator.rs` (`allowed_op_keys`, `KNOWN_TOOL_TYPES`, `MILL3_OPS`, `LATHE_OPS`, `MILL5_OPS`, `MILLTURN_TURN_OPS`) must stay 100% aligned with `src/schema.rs` and `web/clearnc-highlighter.js`.
- **Mandatory zero-drift check after editing ops, parameters, machines, or docs:**
  ```bash
  cargo test --test skill_and_docs_drift
  ```
  *(Pass `CLEARNC_BLESS_DOCS=1 cargo test --test skill_and_docs_drift` to regenerate synced Markdown/JSON blocks from Rust.)*
