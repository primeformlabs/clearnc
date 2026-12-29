---
name: clearnc
description: Write, validate, simulate, format, and formally certify crash-free CNC machining programs (.cnc -> G-code) across 3-axis milling, 2-axis turning, 5-axis milling, and mill-turn machines using ClearNC.
---

# ClearNC v1 Agent Skill

Use this skill whenever generating, editing, reviewing, or debugging ClearNC (`.cnc`) programs or compiling `.cnc` to controller-native G-code.

## 1. Fast Agent Inner Loop

Never guess syntax or ship unverified `.cnc` code. Always run the 3-step loop:

1. **Fast static check (`~15–40 ms`)** — syntax, units, tooling, workholding, machine limits, and Intent-Only auto-derived speeds/feeds:
   ```bash
   clearnc check part.cnc --controller mitsubishi_m80 --json
   # Or pipe via stdin (`-`):
   clearnc check - --controller mitsubishi_m80 --json
   ```
2. **Compact compile + 3D crash simulation + closed-loop G-code replay (`~10 KB` JSON, no multi-MB voxel bloat):**
   ```bash
   clearnc compile part.cnc --controller mitsubishi_m80 --compact --json
   # Write raw .nc directly to disk:
   clearnc compile part.cnc --controller mitsubishi_m80 --out part.nc
   ```
3. **Formal G-code safety certification:**
   ```bash
   clearnc certify part.cnc --controller mitsubishi_m80 --json
   ```

**On any error or unfamiliar operation, query the binary directly instead of guessing:**
- `clearnc show <op|block|machine_id>` (e.g. `clearnc show pocket`, `clearnc show workholding`, `clearnc show mitsubishi_m80`)
- `clearnc explain <CNC-CODE>` (e.g. `clearnc explain CNC-M03`)
- `clearnc machines --flavor mill_3axis`
- `clearnc fmt part.cnc --write`

---

## 2. Canonical Syntax Rules ("Write This, Not That")

ClearNC enforces **one canonical form** with explicit physical units on every dimensional number.

| Concept | Write this (Canonical) | Not this |
|---|---|---|
| File header | `clearnc v1` on line 1, then `program "Name" { ... }` | Missing header or blocks before `program` |
| `params` assignment | `params { width = 80mm }` (`=`) | `params { width: 80mm }` (`:`) |
| Block & op fields | `pocket { boundary: cav, z_bottom: -10mm }` (`:`) | `pocket { boundary = cav }` (`=`) |
| Decimals | `0.5mm`, `-0.25mm` | `.5mm`, `-.25mm` |
| Angles | `90deg`, `45deg` | `90°`, `1.57rad` |
| Tool table | `tools { tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, ... } }` | Top-level `tool em10 { ... }` outside `tools { ... }` |
| Tool substrate | `material: coated_carbide`, `carbide`, `hss_co`, `hss`, `indexable_carbide` | `hss_cobalt`, `solid_carbide` |
| Tool bull-nose type | `type: bull_nose_end_mill, dia: 12mm, corner_rad: 1.0mm` | `bull_end_mill` |
| Contour `rect` | `contour c { rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 6mm }` | `rect { ... }`, `rect(...)`, or `width:` / `height:` |
| Contour `circle` | `contour b { circle center: (0mm, 0mm), dia: 24mm }` | `circle { ... }`, `circle(...)`, or `radius:` |
| Contour `slot` | `contour s { slot from: (-20mm, 0mm), to: (20mm, 0mm), width: 12mm }` | `slot { ... }` |
| Contour `polygon` | `contour p { polygon points: [(-30mm,-20mm), (30mm,-20mm), (0mm,25mm)] }` | `polygon { ... }` |
| Contour freeform path | `contour p { start (0mm, 0mm)  line (40mm, 0mm), fillet: 4mm  arc (50mm, 10mm), rad: 10mm ccw  line (0mm, 0mm) }` | `line to: (40mm, 0mm)` |
| Lathe `profile` coords | `profile od (side: od) { start dia 24mm, z 0mm  line dia 40mm, z -30mm }` | `start 24mm, z 0mm` (missing `dia` prefix) |
| Lathe `safe_index` | `safety { safe_index: (dia 160mm, z 50mm), max_spindle: 3200 rpm }` | `safe_index: (160mm, 50mm)` |
| Setup operation wrapper | `setup "Op 1" (axis: +Z) { ... step "Rough" { pocket { ... } } }` | Bare `pocket { ... }` directly inside `setup` |
| Pocket target key | `pocket { boundary: cav, ... }` (or plural `boundaries: [c1, c2]`) | Mixing `boundary` and `contour` together |
| Profile target key | `profile_outside { contour: outer, ... }` (or `contours: [b1, b2]`) | `boundary:` on `profile_outside` / `profile_inside` |
| Facing Z bounds | `face_mill { tool: fm50, from_z: 1.5mm, to_z: 0mm }` | `z_top` / `z_bottom` / `depth` on `face_mill` |
| Milling step-down | `step_down: 3.0mm` (or omit for Intent-Only auto-derivation) | `doc:` on milling ops (`doc:` is lathe-only) |
| Holemaking coordinates | `drill { tool: dr6, at: [(20mm, 15mm), (-20mm, 15mm)], depth: 16mm }` | `points:` field on `drill` (use `at: my_points_name`) |
| Blind tap pilot depth | Pilot `drill` `depth` >= `tap_depth + 2.5 * pitch + 0.3 * drill_dia` | Same depth on blind `drill` and `tap` (`CNC-M03`/`CNC-M11`) |
| Vise jaw clearance | `workholding { type: vise, jaw_top_z: -18mm }` with cuts above `-18mm` | Cutting `z_bottom <= jaw_top_z` on full perimeter (`CNC-M06`) |
| 5-axis simultaneous | `sampled_5axis { tool: bm8, rtcp: true, moves: [...] }` | Unimplemented `swarf` or `tool_axis` |
| Intent-Only cutting params | Omit `speed`, `feed`, `step_down`, `step_over`, `doc` when unsure | Guessing unsafe RPM/feed/step_down in stainless/titanium |

---

## 3. Operations, Blocks & Units Quick Reference

<!-- BEGIN GENERATED: clearnc-ops -->
**Units:** `mm`, `dia`, `rad`, `deg`, `m/min`, `rpm`, `mm/rev`, `mm/min`, `mm/tooth`, `%`  
**Blocks:** `program`, `machine`, `params`, `stock`, `tools`, `profile`, `contour`, `points`, `coords`, `defaults`, `macro`, `setup`, `work_plane`, `step`, `workholding`, `datum`, `safety`, `apply`, `repeat`, `for`, `assert`

- **`mill_3axis`**: `face_mill(tool, from_z, to_z)` · `level_rough` · `pocket(boundary)` · `rest_pocket(tool, boundary)` · `profile_outside(contour)` · `profile_inside(tool, contour)` · `slot` · `spot_drill(tool, at)` · `drill(tool, at)` · `countersink(tool, at)` · `ream(tool, at)` · `bore(at, z_top)` · `circle_mill(at, dia)` · `tap(tool, at)` · `thread_mill(tool, at)` · `edge_break(tool, contour, size)` · `engrave(tool, depth)` · `t_slot(tool, slot_width, neck_width, entry)` · `surface_finish(tool, z_bottom)` · `sampled_surface(tool, speed, feed, moves)` · `raw_toolpath(tool, speed, feed, moves)` · `dwell(seconds)` · `optional_stop` · `clamp_swap(release_clamps, pause_reason)` · `datum_pickup(work_offset, from_datum, feature_type)` · `reclamp(action, instruction)` · `locate_datum(work_offset, xy, rotation, z)` · `check_tool(tool)` · `probe_adjust(contour, tool)`
- **`lathe`**: `face(tool, from_z, to_z)` · `turn_rough(tool, profile)` · `turn_finish(tool, profile)` · `bore_rough(tool, profile)` · `bore_finish(tool, profile)` · `groove(tool, side, z_start, width, to_dia)` · `thread(tool, side, z_start, z_end)` · `knurl(tool, z_start, z_end)` · `center_drill(tool)` · `drill(tool)` · `ream(tool)` · `tap(tool)` · `corner_break(tool, side, at_dia, at_z, kind, size)` · `part_off(tool, at_z)` · `tailstock(action)` · `bar_stop(tool)` · `check_tool(tool)` · `locate_datum(work_offset)` · `dwell(seconds)` · `raw_toolpath(tool, speed, feed, moves)`
- **`mill_5axis`**: `sampled_5axis(tool, rtcp, speed, feed, moves)`
- **`mill_turn`**: `back_face(tool, from_z, to_z)` · `part_transfer(sub_grip_len, part_off_tool, at_z)`

*(Run `clearnc show <op_or_block>` or see `references/operations.md` for all optional parameters & defaults.)*
<!-- END GENERATED: clearnc-ops -->

---

## 4. Minimal Canonical Templates (All 4 Flavors)

### 4.1 3-Axis Milling (`mill_3axis` — Intent-Only Auto Speeds/Feeds)

```clearnc
clearnc v1

program "Sensor_Mount_Op1" {
  flavor: mill_3axis
  units: metric
  material: "AL6061-T6" (95 HB)
}

stock { form: block, size: (110mm, 80mm, 25mm) }

tools {
  tool fm50  { pocket: 1, type: face_mill, dia: 50mm, flutes: 4, flute_len: 10mm, reach: 40mm, shank_dia: 22mm, holder_dia: 48mm, corner_rad: 0.8mm, material: indexable_carbide }
  tool em10  { pocket: 2, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 34mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }
  tool spot8 { pocket: 3, type: spot_drill, dia: 8mm, angle: 90deg, flutes: 2, flute_len: 16mm, reach: 28mm, shank_dia: 8mm, holder_dia: 28mm, material: carbide }
  tool dr5   { pocket: 4, type: twist_drill, dia: 5.0mm, angle: 118deg, flutes: 2, flute_len: 30mm, reach: 38mm, shank_dia: 6mm, holder_dia: 28mm, material: carbide }
  tool tap6  { pocket: 5, type: rigid_tap, dia: 6mm, spec: "M6x1.0", flutes: 3, flute_len: 20mm, reach: 32mm, shank_dia: 6mm, holder_dia: 28mm, material: hss_co }
}

contour outer_wall { rect center: (0mm, 0mm), size: (96mm, 66mm), corner_rad: 6mm }
contour center_cav { rect center: (0mm, 0mm), size: (52mm, 34mm), corner_rad: 6mm }
points mount_holes {
  (36mm, 22mm)
  mirror: [x, y]
}

setup "Op 1 - Top Side" (axis: +Z) {
  workholding { type: vise, jaw_top_z: -18mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face }
  safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }
  defaults { coolant: flood }

  step "Face top to Z0" {
    face_mill { tool: fm50, from_z: 1.5mm, to_z: 0mm }
  }
  step "Rough & finish outer profile and center pocket" {
    profile_outside { tool: em10, contour: outer_wall, z_top: 0mm, z_bottom: -14mm }
    pocket          { tool: em10, boundary: center_cav, z_top: 0mm, z_bottom: -10mm, leave_wall: 0.2mm }
    profile_inside  { tool: em10, contour: center_cav, z_top: 0mm, z_bottom: -10mm, comp_mode: wear }
  }
  step "Spot, drill & rigid tap 4x M6 blind holes" {
    spot_drill { tool: spot8, at: mount_holes, z_top: 0mm, depth: 2.2mm }
    drill      { tool: dr5,   at: mount_holes, z_top: 0mm, depth: 15.0mm }
    tap        { tool: tap6,  at: mount_holes, z_top: 0mm, depth: 10.0mm }
  }
}
```

### 4.2 2-Axis Lathe (`lathe`)

```clearnc
clearnc v1

program "Drive_Pin_Op1" {
  flavor: lathe
  units: metric
  material: "4140" (220 HB)
}

stock { form: round_bar, dia: 45mm, stick_out: 75mm }

tools {
  tool od_r   { station: 1, type: od_turn, hand: right, insert: "CNMG120408", nose_rad: 0.8mm, approach: 95deg, material: coated_carbide }
  tool od_f   { station: 2, type: od_turn, hand: right, insert: "DNMG150604", nose_rad: 0.4mm, approach: 93deg, material: coated_carbide }
  tool cutoff { station: 3, type: part_off, width: 3.0mm, max_dia: 60mm, material: coated_carbide }
}

profile pin_od (side: od) {
  start dia 20mm, z 0mm, chamfer: 1.0mm
  line  dia 20mm, z -24mm, fillet: 2.0mm
  line  dia 38mm, z -24mm
  line  dia 38mm, z -52mm
}

setup "Op 1 - Main Spindle" {
  workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -70mm }
  datum { z_zero: finished_front_face }
  safety { safe_index: (dia 160mm, z 40mm), clearance_z: 2mm, max_spindle: 3000 rpm }
  defaults { coolant: flood }

  step "Face, rough, finish, and part off" {
    face        { tool: od_r, from_z: 1.5mm, to_z: 0mm }
    turn_rough  { tool: od_r, profile: pin_od, leave_dia: 0.4mm, leave_z: 0.1mm }
    turn_finish { tool: od_f, profile: pin_od }
    part_off    { tool: cutoff, at_z: -52mm, to_dia: dia 0mm }
  }
}
```

### 4.3 5-Axis Indexed & Simultaneous (`mill_5axis`)

```clearnc
clearnc v1

program "Impeller_Hub_5X" {
  flavor: mill_5axis
  units: metric
  material: "AL7075-T6" (150 HB)
}

machine {
  kinematics: trunnion_ac
  a_limits: -120deg..120deg
  c_limits: -360deg..360deg
  clearance_sphere_rad: 140mm
}

stock { form: block, size: (80mm, 80mm, 60mm) }

tools {
  tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 24mm, reach: 36mm, shank_dia: 10mm, holder_dia: 36mm, holder_len: 45mm, gauge_len: 105mm, center_cutting: true, material: coated_carbide }
}

contour side_flat { rect center: (0mm, 0mm), size: (36mm, 24mm), corner_rad: 6mm }

setup "Op 1 - 5-Axis Vise" (axis: +Z) {
  workholding { type: five_axis_vise, vise_top_z: -42mm, grip_z: -42mm }
  datum { work_offset: "G54", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }
  safety { retract_z: 40mm, clearance_z: 3mm, cut_direction: climb }
  defaults { coolant: flood }

  step "3+2 side pocket on +Y tilted face" {
    work_plane "Front_Tilt" (tilt_a: -90deg, rotate_c: 0deg, origin: (0mm, -40mm, -20mm)) {
      pocket { tool: em10, boundary: side_flat, z_top: 0mm, z_bottom: -4mm }
    }
  }
}
```

### 4.4 Mill-Turn Dual-Spindle (`mill_turn`)

```clearnc
clearnc v1

program "Coupling_MillTurn" {
  flavor: mill_turn
  units: metric
  material: "4140" (220 HB)
}

machine {
  kinematics: integrex_mill_turn_bc
  b_limits: -30deg..210deg
  c_limits: -360deg..360deg
  has_sub_spindle: true
  clearance_sphere_rad: 160mm
}

stock { form: round_bar, dia: 50mm, stick_out: 80mm }

tools {
  tool od_r   { station: 1, type: od_turn, hand: right, insert: "CNMG120408", nose_rad: 0.8mm, approach: 95deg, material: coated_carbide }
  tool em8    { station: 2, type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 20mm, reach: 30mm, shank_dia: 8mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }
  tool cutoff { station: 3, type: part_off, width: 3.0mm, max_dia: 65mm, material: coated_carbide }
}

profile body_od (side: od) {
  start dia 36mm, z 0mm, chamfer: 1.0mm
  line  dia 36mm, z -45mm
}

contour key_flat { rect center: (-22mm, 0mm), size: (20mm, 14mm), corner_rad: 4mm }

setup "Complete in One Cycle" {
  workholding { main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -75mm, sub_spindle: true, sub_jaw_face_z: 120mm }
  datum { work_offset: "G54", z_zero: finished_front_face }
  safety { safe_index: (dia 160mm, z 45mm), clearance_z: 2mm, max_spindle: 3000 rpm }
  defaults { coolant: flood }

  step "Face & rough OD on main spindle" {
    face       { tool: od_r, from_z: 1.5mm, to_z: 0mm }
    turn_rough { tool: od_r, profile: body_od, doc: 2.0mm, speed: 160 m/min, feed: 0.25 mm/rev }
  }
  step "Mill radial flat via B90 live tool" {
    work_plane "Radial_Flat" (tilt_b: 90deg, rotate_c: 0deg, origin: (0mm, 0mm, 18mm)) {
      pocket { tool: em8, boundary: key_flat, z_top: 0mm, z_bottom: -2.5mm, step_down: 2.5mm, speed: 4500 rpm, feed: 600 mm/min }
    }
  }
  step "Transfer to sub-spindle & back-face" {
    part_transfer { sub_grip_len: 18mm, sync_rpm: 600 rpm, part_off_tool: cutoff, at_z: -42mm, speed: 110 m/min, feed: 0.08 mm/rev }
    back_face     { tool: od_r, from_z: -42mm, to_z: -41mm, doc: 1.0mm, speed: 160 m/min, feed: 0.18 mm/rev }
  }
}
```

---

## 5. Deep-Dive Reference Routing

Only read these files when you need detailed tables beyond `clearnc show` / `clearnc explain`:
- [references/operations.md](references/operations.md) — Every operation & block parameter table (auto-generated from `src/schema.rs`)
- [references/errors.md](references/errors.md) — Diagnostic code catalog & canonical fixes (auto-generated from `src/agent_cli.rs`)
- [references/machines.md](references/machines.md) — All 55 built-in CNC machines, dialects, RPMs & work envelopes
- [references/traps.md](references/traps.md) — Shop-floor physics & CAM gotchas (SUS304 work-hardening, blind taps, multi-stage clamping, M80 `%` framing)
