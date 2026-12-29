# ClearNC Shop-Floor & CAM Traps (`references/traps.md`)

1. **Blind Tap vs Pilot Drill Depth (`CNC-M03` / `CNC-M11`)**
   - A standard 118°/140° twist drill leaves a conical tip at the bottom, and a rigid tap needs ~2–2.5 lead threads below full thread depth.
   - **Rule:** Drill blind pilot holes at least `tap_depth + 2.5 * pitch + 0.3 * drill_dia` deep (e.g. `15mm` drill depth for a `10mm` `M6x1.0` blind tap), or set `through: true` on through-holes.

2. **SUS304 / Austenitic Stainless Work-Hardening & Small Endmills**
   - Indexable face mills (e.g. `APMT1604` with `corner_rad: 0.8mm`) rub and work-harden SUS304 if `step_down < corner_rad` (`< 0.8mm`). Keep roughing `step_down >= 0.8mm`.
   - For small solid carbide endmills (`<= Ø6mm`) slotting or inside-profiling SUS304 without prior pocket clearing, omit `step_down` (so ClearNC caps axial engagement safely) or keep `step_down <= 0.5 * dia`.

3. **Vise Jaw & Parallel Keep-Out (`CNC-M06` / `CNC-SIM02`)**
   - `profile_outside` around the full perimeter with `z_bottom <= jaw_top_z` will hit the vise jaws. Either grip lower (`jaw_top_z: -20mm` with `z_bottom: -16mm`), machine only non-jaw ends (`sides: x_ends`), or flip in Setup 2.

4. **Non-Center-Cutting Plunge (`CNC-M01` / `CNC-SIM04`)**
   - Solid endmills must declare `center_cutting: true` if plunging or helical-ramping into closed pockets. Indexable cutters / U-drills follow their dedicated entry rules (`entry: helix(...)` for indexable mills; direct axial entry for `u_drill`).

5. **Lathe CSS Requires `safety.max_spindle`**
   - Whenever any turning op uses constant surface speed (`m/min`), `safety { max_spindle: 3000 rpm, safe_index: (dia 160mm, z 40mm) }` is mandatory so `G50 S...` clamps spindle overspeed near `X0`.
   - Centerline ops (`center_drill`, `drill`, `ream`, `tap`) and `thread` must use fixed `rpm` (or omit `speed` for auto-RPM).

6. **Mitsubishi M80 Memory Mode & `%` EOR Framing**
   - Mitsubishi M80/M80V raises `P36 Program end error` if a memory-mode `.NC` file starts with `%` on line 1. ClearNC automatically omits `%` on `mitsubishi_m80*` profiles — always pass `--controller mitsubishi_m80` when targeting M80/M80V.
