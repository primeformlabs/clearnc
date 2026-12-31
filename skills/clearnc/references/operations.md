# ClearNC v1 Complete Operation & Block Reference

> Auto-generated from `src/schema.rs` (`build_schema()`). Do not hand-edit — run `cargo test --test skill_and_docs_drift`.

## Flavor: `mill_3axis`

### `face_mill` (facing)

Face-mill the top stock surface down to target Z in zig-zag passes

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `face_50` | Face mill cutter declared in tools block |
| `boundary` | `contour_ref \| contour_list` | no | `—` | Optional containment contour name or list of contours to face (aliases: `boundaries`, `contours`) |
| `boundaries` | `contour_list` | no | `—` | Plural alias for `boundary`: list of containment contours to face in shortest-travel order |
| `contours` | `contour_list` | no | `—` | Alias for `boundaries` on face_mill |
| `order` | `enum` | no | `auto` | Multi-contour traversal order: auto (nearest-neighbor shortest travel) or strict (exact written order) *(choices: `auto`, `strict`)* |
| `from_z` | `mm` | yes | `1.5mm` | Starting raw stock top Z level |
| `to_z` | `mm` | yes | `0mm` | Finished target face Z level |
| `stage_z` | `stage_list` | no | `—` | Optional per-stage (from_z, to_z, step_down, skip, already_at_z) overrides for multi-stage setups |
| `stages` | `stage_list` | no | `—` | Optional allow-list of workholding stage names/indices to run this operation in |
| `skip_stages` | `stage_list` | no | `—` | Optional deny-list of workholding stage names/indices to skip for this operation |
| `step_down` | `mm` | no | `1.5mm` | Axial depth of cut per facing level (auto-derived if omitted) |
| `equal_z_steps` | `bool` | no | `false` | When true, divides total facing depth into equal Z passes to eliminate shallow final Z-sliver passes *(choices: `false`, `true`)* |
| `step_over` | `%` | no | `75%` | Lateral width-of-cut percentage of cutter diameter (auto-derived if omitted) |
| `strategy` | `enum` | no | `auto` | Facing strategy: auto (auto-selects deep-flute HEM side-facing for solid endmills on thick stock), conventional, or hem *(choices: `auto`, `conventional`, `hem`)* |
| `pattern` | `enum` | no | `zigzag` | Facing pass pattern: bidirectional zigzag (default) or unidirectional one_way climb *(choices: `zigzag`, `one_way`)* |
| `gentle_skim` | `bool` | no | `false` | Gentle/light skim override: acknowledges shallow (< corner_rad / < 0.8mm) work-hardening facing skims and gently caps auto step-over & feed *(choices: `false`, `true`)* |
| `worn_insert` | `bool` | no | `false` | Worn-insert facing override (alias of gentle_skim): suppresses shallow DOC plowing warning and gently derates auto step-over & feed *(choices: `false`, `true`)* |
| `speed` | `rpm \| m/min` | no | `4000 rpm` | Spindle speed (rpm) or surface speed (m/min) — auto-derived if omitted |
| `feed` | `mm/min \| mm/tooth` | no | `1600 mm/min` | Table feed rate (mm/min) or chip load (mm/tooth) — auto-derived if omitted |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `level_rough` (roughing)

Z-level roughing for deep 3D cavities or stepped stock removal

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | no | `rough_12` | Roughing end mill declared in tools block (omit when using multi-tool 'tools') |
| `tools` | `tool_list \| auto` | no | `—` | Multi-tool material removal pool: list of compatible milling tools or 'auto' to pool all compatible milling cutters in the program *(choices: `auto`)* |
| `optimize` | `enum` | no | `balanced` | Multi-tool selection policy: balanced (default: fastest cycle time while preferring indexable face mills on wide open slabs to save endmill wear), fastest, or tool_life *(choices: `balanced`, `fastest`, `tool_life`)* |
| `finish` | `bool` | no | `false` | When true, automatically appends a full-depth finish wall pass (profile_inside) using the smallest qualifying finishing endmill *(choices: `true`, `false`)* |
| `boundary` | `contour_ref \| contour_list` | no | `main_pocket` | Optional containment contour name or list of contours (aliases: `boundaries`, `contours`) |
| `boundaries` | `contour_list` | no | `—` | Plural alias for `boundary`: list of containment contours to rough in shortest-travel order |
| `contours` | `contour_list` | no | `—` | Alias for `boundaries` on level_rough |
| `order` | `enum` | no | `auto` | Multi-contour traversal order: auto (nearest-neighbor shortest travel) or strict (exact written order) *(choices: `auto`, `strict`)* |
| `z_top` | `mm` | no | `0mm` | Top Z level of roughing band (defaults to 0mm) |
| `z_bottom` | `mm` | no | `-10mm` | Bottom Z level of roughing band (or use depth) |
| `depth` | `mm` | no | `10mm` | Axial roughing depth below z_top (alternative to z_bottom) |
| `step_down` | `mm` | no | `2.0mm` | Axial Z step-down per level (auto-derived if omitted) |
| `step_over` | `%` | no | `45%` | Radial engagement percentage (auto-derived if omitted) |
| `entry` | `entry_call` | no | `helix(dia: 10mm, ramp: 3deg)` | Z entry strategy (helix/ramp required for non-center-cutting cutters) *(choices: `helix(dia: 10mm, ramp: 3deg)`, `ramp(angle: 3deg)`, `plunge`, `pre_drill`)* |
| `leave_stock` | `mm` | no | `0.5mm` | Uniform stock allowance left for finishing |
| `speed` | `rpm \| m/min` | no | `8000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `1600 mm/min` | Cutting feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `pocket` (pocketing)

Clear a closed 2D pocket boundary with optional islands and helical/ramp entry

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | no | `rough_12` | End mill declared in tools block (omit when using multi-tool 'tools') |
| `tools` | `tool_list \| auto` | no | `—` | Multi-tool material removal pool: list of compatible milling tools or 'auto' to pool all compatible milling cutters in the program *(choices: `auto`)* |
| `optimize` | `enum` | no | `balanced` | Multi-tool selection policy: balanced (default: fastest cycle time while preferring indexable face mills on wide open slabs to save endmill wear), fastest, or tool_life *(choices: `balanced`, `fastest`, `tool_life`)* |
| `finish` | `bool` | no | `false` | When true, automatically appends a full-depth finish wall pass (profile_inside) using the smallest qualifying finishing endmill *(choices: `true`, `false`)* |
| `boundary` | `contour_ref \| contour_list` | yes | `main_pocket` | Closed pocket contour name or list of contours declared in contour blocks (aliases: `boundaries`, `contours`) |
| `boundaries` | `contour_list` | no | `—` | Plural alias for `boundary`: list of pocket contours expanded and sequenced in shortest-travel order |
| `contours` | `contour_list` | no | `—` | Alias for `boundaries` on pocket |
| `order` | `enum` | no | `auto` | Multi-contour traversal order: auto (nearest-neighbor shortest travel) or strict (exact written order) *(choices: `auto`, `strict`)* |
| `islands` | `contour_list` | no | `[]` | Optional list of island contours to leave standing |
| `z_top` | `mm` | no | `0mm` | Pocket top Z level (defaults to 0mm) |
| `z_bottom` | `mm` | no | `-12mm` | Pocket floor Z level (or use depth) |
| `depth` | `mm` | no | `12mm` | Pocket depth below z_top (alternative to z_bottom) |
| `step_down` | `mm` | no | `3.0mm` | Axial step-down per Z pass (auto-derived if omitted) |
| `step_over` | `%` | no | `45%` | Radial step-over percentage of tool diameter (auto-derived if omitted) |
| `strategy` | `enum` | no | `auto` | Clearing strategy: auto, concentric, trochoidal, adaptive, or hem (high-efficiency milling) *(choices: `auto`, `concentric`, `trochoidal`, `adaptive`, `hem`)* |
| `open_sides` | `auto \| side_list` | no | `auto` | Open stock sides for horizontal open-air entry & zero-sliver sweep-off: auto (detects sides within 0.5mm of raw stock), none, or explicit list from ["+x", "-x", "+y", "-y"] *(choices: `auto`, `none`, `["+x"]`, `["+x", "+y"]`)* |
| `micro_lift` | `mm` | no | `0.2mm` | Z micro-lift on open-air adaptive/trochoidal return chords (0mm disables) |
| `retract_backoff` | `mm` | no | `1.0mm` | Horizontal wall relief backoff before rapid Z retract to prevent tool rub (0mm disables) |
| `max_engagement` | `deg \| %` | no | `—` | Maximum cutter radial engagement angle (deg) or percentage (%) |
| `chip_thinning` | `bool` | no | `true` | Enable radial chip-thinning (RCT) feed compensation when ae < 50% D *(choices: `true`, `false`)* |
| `entry` | `entry_call` | no | `helix(dia: 10mm, ramp: 3deg)` | Z entry strategy (required non-plunge for non-center-cutting tools) *(choices: `helix(dia: 10mm, ramp: 3deg)`, `ramp(angle: 3deg)`, `plunge`, `pre_drill`)* |
| `leave_wall` | `mm` | no | `0.25mm` | Radial wall allowance left for finish profiling |
| `leave_floor` | `mm` | no | `0.15mm` | Axial floor allowance left for finish pass |
| `comp_mode` | `enum` | no | `cam` | Cutter radius compensation mode on finishing wall pass (cam, wear, controller) *(choices: `cam`, `wear`, `controller`)* |
| `datum_tag` | `string` | no | `—` | Optional named datum tag published for downstream setups |
| `verify_size` | `bool \| mm \| record` | no | `—` | Optional closed-loop in-process probing & wear offset compensation after finish pass (bool, tolerance length, or full record) |
| `in_process_probe` | `bool \| record` | no | `—` | Alias for verify_size: enable closed-loop in-process probing & wear adjustment |
| `speed` | `rpm \| m/min` | no | `8000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `1800 mm/min` | Pocket cutting feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `rest_pocket` (pocketing)

Rest-machine tight pocket corners left behind by a larger roughing tool

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `finish_6` | Smaller rest-machining end mill |
| `boundary` | `contour_ref \| contour_list` | yes | `main_pocket` | Closed pocket contour name or list of contours (aliases: `boundaries`, `contours`) |
| `boundaries` | `contour_list` | no | `—` | Plural alias for `boundary`: list of pocket contours to rest-machine |
| `contours` | `contour_list` | no | `—` | Alias for `boundaries` on rest_pocket |
| `order` | `enum` | no | `auto` | Multi-contour traversal order: auto (nearest-neighbor shortest travel) or strict (exact written order) *(choices: `auto`, `strict`)* |
| `islands` | `contour_list` | no | `[]` | Optional list of island contours |
| `from_tool` | `tool_ref` | no | `rough_12` | Optional previous larger tool (automatically inferred from prior roughing operations on the same boundary when omitted) |
| `prev_tool` | `tool_ref` | no | `—` | Optional previous larger tool name for targeted corner-only rest-machining |
| `prev_tool_dia` | `mm` | no | `—` | Optional previous roughing cutter diameter for targeted corner-only rest-machining (cuts only uncut corner crescents) |
| `z_top` | `mm` | no | `0mm` | Pocket top Z level (defaults to 0mm) |
| `z_bottom` | `mm` | no | `-12mm` | Pocket floor Z level (or use depth) |
| `depth` | `mm` | no | `12mm` | Pocket depth below z_top (alternative to z_bottom) |
| `step_down` | `mm` | no | `3.0mm` | Axial step-down per pass (auto-derived if omitted) |
| `step_over` | `percent` | no | `40%` | Radial step-over % for multi-pass corner cusp peeling |
| `leave_wall` | `mm` | no | `0.25mm` | Radial wall allowance left for final profile pass |
| `speed` | `rpm \| m/min` | no | `10000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `1200 mm/min` | Rest-machining feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `profile_outside` (contouring)

Mill outside a closed contour or along an open line path (checks vise jaw Z)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | no | `rough_12` | End mill declared in tools block (omit when using multi-tool 'tools: [...]' or 'tools: auto') |
| `tools` | `tool_ref[] \| auto` | no | `—` | Multi-tool pool or 'auto' — dispatches largest eligible HEM rougher, optional corner rest-clearing, and optional wall finish pass *(choices: `auto`)* |
| `optimize` | `enum` | no | `balanced` | Multi-tool optimization policy when 'tools' is used *(choices: `balanced`, `fastest`, `tool_life`)* |
| `finish` | `bool` | no | `false` | When true with 'tools', appends a full-depth wall finish pass (leave_wall: 0mm, comp_mode: wear) |
| `contour` | `contour_ref \| contour_list` | yes | `outer_profile` | Closed contour name or list of sibling boss contours (alias: `contours`; neighbor bosses are automatically protected as keep-out islands during roughing and lead-ins) |
| `contours` | `contour_list` | no | `—` | Plural alias for `contour`: list of sibling boss contours with automatic keep-out protection and clearance checking (CNC-M25) |
| `order` | `enum` | no | `auto` | Multi-contour traversal order: auto (nearest-neighbor shortest travel) or strict (exact written order) *(choices: `auto`, `strict`)* |
| `sides` | `enum` | no | `all` | Which outer walls to mill: all (closed loop), x_ends / left / right (non-jaw ±X ends allowed below jaw_top_z), or y_ends / front / rear *(choices: `all`, `x_ends`, `left`, `right`, `y_ends`, `front`, `rear`)* |
| `z_top` | `mm` | no | `0mm` | Starting top Z level (defaults to 0mm) |
| `z_bottom` | `mm` | no | `-12mm` | Final bottom Z level (must clear vise jaw_top_z; or use depth) |
| `depth` | `mm` | no | `12mm` | Axial cut depth below z_top (alternative to z_bottom) |
| `step_down` | `mm` | no | `4.5mm` | Axial step-down per profile pass (auto-derived if omitted) |
| `step_over` | `% \| mm` | no | `12%` | Optional radial step-over for automatic multi-pass outside-in stock peeling from raw stock down to leave_wall |
| `strategy` | `enum` | no | `auto` | Outside profiling strategy: auto (auto-selects deep-flute HEM peel on thick heavy stock, single-pass finish on thin skims), conventional, or hem *(choices: `auto`, `conventional`, `hem`)* |
| `chip_thinning` | `bool` | no | `true` | Enable or disable radial chip-thinning (RCT) feed boost on low-ae HEM peeling passes |
| `leave_wall` | `mm` | no | `0mm` | Radial stock left on outer wall (0mm for finish) |
| `comp_mode` | `enum` | no | `cam` | Cutter radius compensation mode (cam, wear, controller) *(choices: `cam`, `wear`, `controller`)* |
| `datum_tag` | `string` | no | `—` | Optional named datum tag published for downstream setups |
| `lead_in` | `lead_in_call` | no | `arc(rad: 4mm)` | Lead-in/out transition geometry *(choices: `arc(rad: 4mm)`, `tangent(len: 4mm)`, `none`)* |
| `entry` | `entry_call` | no | `helix` | Z entry mode for multi-depth closed profiles (auto-helical when omitted; specify plunge for stepped Z levels) *(choices: `helix`, `helix(ramp: 3deg)`, `ramp(angle: 3deg)`, `plunge`)* |
| `helix_ramp` | `bool` | no | `true` | Enable or disable continuous helical Z ramping on multi-depth closed profiles |
| `speed` | `rpm \| m/min` | no | `8000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `1400 mm/min` | Contouring feed rate (auto-derived if omitted) |
| `verify_size` | `bool \| mm \| record` | no | `—` | Optional closed-loop in-process probing & wear offset compensation after finish pass (bool, tolerance length, or full record) |
| `in_process_probe` | `bool \| record` | no | `—` | Alias for verify_size: enable closed-loop in-process probing & wear adjustment |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `profile_inside` (contouring)

Finish or step-mill the inside wall of a closed contour

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `finish_6` | End mill declared in tools block |
| `contour` | `contour_ref \| contour_list` | yes | `main_pocket` | Closed internal contour name or list of contours (alias: `contours`) |
| `contours` | `contour_list` | no | `—` | Plural alias for `contour`: list of internal contours to finish in shortest-travel order |
| `order` | `enum` | no | `auto` | Multi-contour traversal order: auto (nearest-neighbor shortest travel) or strict (exact written order) *(choices: `auto`, `strict`)* |
| `prev_tool_dia` | `mm` | no | `—` | Optional previous roughing cutter diameter: switches to targeted corner-only rest-machining (skips already-cleared straight walls) |
| `prev_tool` | `tool_ref` | no | `—` | Optional previous roughing tool reference for targeted corner-only rest-machining |
| `from_tool` | `tool_ref` | no | `—` | Alias for prev_tool on corner-only rest profiling |
| `step_over` | `%` | no | `40%` | Optional radial step-over % when peeling deep corner cusps with prev_tool_dia / prev_tool |
| `strategy` | `enum` | no | `auto` | Internal profiling strategy: auto, conventional, or hem *(choices: `auto`, `conventional`, `hem`)* |
| `chip_thinning` | `bool` | no | `true` | Enable or disable radial chip-thinning (RCT) feed boost on low-ae HEM passes |
| `z_top` | `mm` | no | `0mm` | Top Z level of internal wall (defaults to 0mm) |
| `z_bottom` | `mm` | no | `-12mm` | Bottom Z level of internal wall (or use depth) |
| `depth` | `mm` | no | `12mm` | Internal wall depth below z_top (alternative to z_bottom) |
| `step_down` | `mm` | no | `6.0mm` | Axial step-down per pass (auto-derived if omitted) |
| `leave_wall` | `mm` | no | `0mm` | Radial wall allowance (0mm for finish) |
| `comp_mode` | `enum` | no | `cam` | Cutter radius compensation mode (cam, wear, controller) *(choices: `cam`, `wear`, `controller`)* |
| `datum_tag` | `string` | no | `—` | Optional named datum tag published for downstream setups |
| `lead_in` | `lead_in_call` | no | `arc(rad: 3mm)` | Lead-in/out arc or tangent transition *(choices: `arc(rad: 3mm)`, `tangent(len: 3mm)`, `none`)* |
| `entry` | `entry_call` | no | `helix` | Z entry mode for multi-depth closed internal profiles (auto-helical when omitted; specify plunge for stepped Z levels) *(choices: `helix`, `helix(ramp: 3deg)`, `ramp(angle: 3deg)`, `plunge`)* |
| `helix_ramp` | `bool` | no | `true` | Enable or disable continuous helical Z ramping on multi-depth closed internal profiles |
| `speed` | `rpm \| m/min` | no | `10000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `1100 mm/min` | Finishing feed rate (auto-derived if omitted) |
| `verify_size` | `bool \| mm \| record` | no | `—` | Optional closed-loop in-process probing & wear offset compensation after finish pass (bool, tolerance length, or full record) |
| `in_process_probe` | `bool \| record` | no | `—` | Alias for verify_size: enable closed-loop in-process probing & wear adjustment |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `slot` (contouring)

Mill a straight or contoured slot to full depth in stepped passes (supports entry: auto / tools: auto open-air entry pilot drilling for narrow closed slots)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | no | `finish_6` | Slot-width end mill declared in tools block (omit when using multi-tool 'tools') |
| `tools` | `tool_list \| auto` | no | `—` | Multi-tool slot & entry-pilot pool: list of tool names or `auto` *(choices: `auto`)* |
| `optimize` | `enum` | no | `balanced` | Multi-tool optimization policy: balanced, fastest, or tool_life *(choices: `balanced`, `fastest`, `tool_life`)* |
| `path` | `path` | no | `line from (-20mm, 0mm) to (20mm, 0mm)` | Slot centerline path (or use 'contour: <name>') |
| `contour` | `contour_ref` | no | `—` | Named contour defining the slot path or obround boundary |
| `width` | `mm` | no | `—` | Optional slot width when using 'path: line ...' |
| `z_top` | `mm` | no | `0mm` | Slot top Z level (defaults to 0mm) |
| `z_bottom` | `mm` | no | `-6mm` | Slot floor Z level (or use depth) |
| `depth` | `mm` | no | `6mm` | Slot depth below z_top (alternative to z_bottom) |
| `max_drill_tip_z` | `mm` | no | `—` | Optional hard minimum Z floor enforced on auto-injected entry pilot drill tip |
| `step_down` | `mm` | no | `2.0mm` | Axial step-down per pass (auto-derived if omitted) |
| `entry` | `entry_call` | no | `ramp(angle: 3deg)` | Z entry mode for slotting (`auto` enables automatic open-air entry pilot drill on narrow closed slots) *(choices: `auto`, `ramp(angle: 3deg)`, `helix(dia: 5mm, ramp: 3deg)`, `plunge`)* |
| `speed` | `rpm \| m/min` | no | `8000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `900 mm/min` | Slotting feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `spot_drill` (holemaking)

Spot-drill hole centers for drill accuracy and optional entry chamfer

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `spot_10` | Spot drill tool declared in tools block |
| `at` | `point_list` | yes | `[(0mm, 0mm)]` | List of (x, y) hole coordinates or a named points block |
| `z_top` | `mm` | no | `0mm` | Surface Z coordinate at hole top (defaults to 0mm) |
| `depth` | `mm` | no | `3.0mm` | Spot-drill depth below z_top (or use z_bottom) |
| `z_bottom` | `mm` | no | `-3.0mm` | Target spot-drill tip Z coordinate (alternative to depth) |
| `order` | `enum` | no | `auto` | Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order) *(choices: `auto`, `strict`)* |
| `speed` | `rpm \| m/min` | no | `4500 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min` | no | `350 mm/min` | Plunge feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `drill` (holemaking)

Drill holes at specified XY locations with optional peck chip-breaking

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `drill_5` | Twist drill declared in tools block |
| `at` | `point_list` | yes | `[(0mm, 0mm)]` | List of (x, y) hole coordinates or a named points block |
| `z_top` | `mm` | no | `0mm` | Surface Z coordinate at hole top (defaults to 0mm) |
| `depth` | `mm` | no | `15mm` | Total drill depth below z_top (or use z_bottom) |
| `z_bottom` | `mm` | no | `-15mm` | Target drill depth Z coordinate (alternative to depth) |
| `depth_ref` | `enum` | no | `—` | Axial depth reference: full_dia (adds conical point height) or tip (exact tip Z) *(choices: `full_dia`, `tip`)* |
| `max_drill_tip_z` | `mm` | no | `—` | Optional hard minimum Z floor enforced on the drill point tip (including cone height) |
| `peck` | `mm` | no | `5mm` | Peck increment for chip evacuation (auto-derived if omitted) |
| `peck_mode` | `enum` | no | `—` | Peck retract strategy ('chip_break' G73 / CYCLE83 VARI=0 or 'full_retract' G83 / CYCLE83 VARI=1; auto-selected from depth/D and material when omitted) *(choices: `chip_break`, `full_retract`)* |
| `order` | `enum` | no | `auto` | Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order) *(choices: `auto`, `strict`)* |
| `speed` | `rpm \| m/min` | no | `5000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min` | no | `500 mm/min` | Axial drilling feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `countersink` (holemaking)

Countersink or orbitally chamfer hole openings at specified XY locations (plunge G81 or multi-pass orbital G02/G03 when dia > tool.dia)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `chamfer_10` | Countersink or chamfer tool declared in tools block |
| `at` | `point_list` | yes | `[(0mm, 0mm)]` | List of (x, y) hole locations or named points block |
| `z_top` | `mm` | no | `0mm` | Surface Z coordinate at hole top (defaults to 0mm) |
| `depth` | `mm` | no | `2.5mm` | Countersink plunge depth below z_top (for plunge-only G81 countersink) |
| `z_bottom` | `mm` | no | `-2.5mm` | Target countersink Z coordinate (alternative to depth) |
| `dia` | `mm` | no | `12.6mm` | Finished top countersink diameter (enables orbital G02/G03 interpolation when larger than tool dia or with hole_dia) |
| `hole_dia` | `mm` | no | `6.5mm` | Optional pre-drilled pilot hole diameter for safe orbital entry inside the hole |
| `tip_offset` | `mm` | no | `0.5mm` | Extra axial immersion of chamfer cone tip below bottom of countersink (default 0.5mm) |
| `passes` | `count` | no | `2` | Optional number of axial multi-pass steps for orbital countersinking |
| `max_step` | `mm` | no | `1.5mm` | Optional maximum axial step per orbital pass |
| `order` | `enum` | no | `auto` | Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order) *(choices: `auto`, `strict`)* |
| `speed` | `rpm \| m/min` | no | `3000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min` | no | `250 mm/min` | Countersink feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `ream` (holemaking)

Ream pre-drilled holes to tight H7-class diameter tolerance

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `reamer_8` | Reamer tool declared in tools block |
| `at` | `point_list` | yes | `[(0mm, 0mm)]` | List of pre-drilled (x, y) hole locations |
| `z_top` | `mm` | no | `0mm` | Surface Z coordinate at hole top (defaults to 0mm) |
| `depth` | `mm` | no | `15mm` | Reaming depth below z_top (or use z_bottom) |
| `z_bottom` | `mm` | no | `-15mm` | Target reaming bottom Z coordinate (alternative to depth) |
| `order` | `enum` | no | `auto` | Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order) *(choices: `auto`, `strict`)* |
| `speed` | `rpm \| m/min` | no | `1200 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min` | no | `240 mm/min` | Reaming feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `bore` (holemaking)

Precision single-point boring (bore_head) or helical circular boring (flat_end_mill/bull_nose_end_mill with dia:, or multi-tool drill-then-enlarge via tools: auto)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | no | `bore_head` | Fine boring head or end mill declared in tools block (omit when using multi-tool 'tools') |
| `tools` | `tool_list \| auto` | no | `—` | Multi-tool drill-then-enlarge pool: list of drill/endmill names or `auto` *(choices: `auto`)* |
| `optimize` | `enum` | no | `balanced` | Multi-tool optimization policy: balanced, fastest, or tool_life *(choices: `balanced`, `fastest`, `tool_life`)* |
| `finish` | `bool` | no | `false` | Automatically emit rough + wall finish helical pass (with leave_wall & wear comp) in multi-tool mode *(choices: `false`, `true`)* |
| `max_drill_tip_z` | `mm` | no | `—` | Optional hard minimum Z floor enforced on auto-injected pilot drill tip |
| `at` | `point_list` | yes | `[(0mm, 0mm)]` | List of (x, y) bore locations or named points block |
| `dia` | `mm` | no | `8.0mm` | Target bore diameter (> tool.dia) for helical circular boring with an end mill |
| `z_top` | `mm` | yes | `0mm` | Surface Z coordinate at bore top |
| `z_bottom` | `mm` | no | `-10mm` | Final bottom Z level of bore (alternative to depth) |
| `depth` | `mm` | no | `15mm` | Boring depth below z_top |
| `step_down` | `mm` | no | `1.0mm` | Helical axial pitch per 360-deg turn |
| `pilot_dia` | `mm` | no | `6.5mm` | Optional pre-drilled pilot diameter (skips unnecessary center roughing) |
| `leave_wall` | `mm` | no | `0.15mm` | Optional radial roughing wall stock before finish pass |
| `finish_pass` | `bool` | no | `false` | Run roughing followed by a finish helical pass in one operation *(choices: `false`, `true`)* |
| `finish_step_down` | `mm` | no | `5.0mm` | Axial pitch per turn on the finish pass |
| `finish_feed` | `mm/min \| mm/tooth` | no | `200 mm/min` | Feed rate for the finish pass |
| `lead_in` | `lead_in_call` | no | `arc(rad: 0.5mm)` | Optional semicircular lead-in arc radius |
| `comp_mode` | `enum` | no | `wear` | Cutter radius compensation mode (cam, wear, controller) *(choices: `cam`, `wear`, `controller`)* |
| `order` | `enum` | no | `auto` | Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order) *(choices: `auto`, `strict`)* |
| `speed` | `rpm \| m/min` | no | `1800 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min` | no | `180 mm/min` | Boring feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `circle_mill` (holemaking)

Helical circular milling of bores directly at XY points (supports multi-tool drill-then-enlarge via tools: auto)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | no | `em_6` | Flat or bull-nose end mill declared in tools block (omit when using multi-tool 'tools') |
| `tools` | `tool_list \| auto` | no | `—` | Multi-tool drill-then-enlarge pool: list of drill/endmill names or `auto` *(choices: `auto`)* |
| `optimize` | `enum` | no | `balanced` | Multi-tool optimization policy: balanced, fastest, or tool_life *(choices: `balanced`, `fastest`, `tool_life`)* |
| `finish` | `bool` | no | `false` | Automatically emit rough + wall finish helical pass (with leave_wall & wear comp) in multi-tool mode *(choices: `false`, `true`)* |
| `max_drill_tip_z` | `mm` | no | `—` | Optional hard minimum Z floor enforced on auto-injected pilot drill tip |
| `at` | `point_list` | yes | `[(0mm, 0mm)]` | List of (x, y) bore locations or named points block |
| `dia` | `mm` | yes | `8.0mm` | Target bore diameter (> tool.dia) |
| `z_top` | `mm` | no | `0mm` | Surface Z coordinate at bore top (defaults to 0mm) |
| `z_bottom` | `mm` | no | `-10mm` | Final bottom Z level of bore (alternative to depth) |
| `depth` | `mm` | no | `10mm` | Bore depth below z_top |
| `step_down` | `mm` | no | `1.0mm` | Helical axial pitch per 360-deg turn (auto-derived if omitted) |
| `pilot_dia` | `mm` | no | `6.5mm` | Optional pre-drilled pilot diameter (skips unnecessary center roughing) |
| `leave_wall` | `mm` | no | `0.15mm` | Optional radial roughing wall stock before finish pass |
| `finish_pass` | `bool` | no | `false` | Run roughing followed by a finish helical pass in one operation *(choices: `false`, `true`)* |
| `finish_step_down` | `mm` | no | `5.0mm` | Axial pitch per turn on the finish pass |
| `finish_feed` | `mm/min \| mm/tooth` | no | `200 mm/min` | Feed rate for the finish pass |
| `lead_in` | `lead_in_call` | no | `arc(rad: 0.5mm)` | Optional semicircular lead-in arc radius |
| `comp_mode` | `enum` | no | `wear` | Cutter radius compensation mode (cam, wear, controller) *(choices: `cam`, `wear`, `controller`)* |
| `order` | `enum` | no | `auto` | Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order) *(choices: `auto`, `strict`)* |
| `speed` | `rpm \| m/min` | no | `3100 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `230 mm/min` | Helical milling feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `tap` (threading)

Rigid tap pre-drilled holes (validates ISO minor-dia pilot and blind tip clearance)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `tap_m6` | Rigid tap tool with ISO spec declared in tools block |
| `at` | `point_list` | yes | `[(0mm, 0mm)]` | List of pre-drilled (x, y) hole locations |
| `spec` | `string` | no | `"M6x1.0"` | Optional ISO/UNC thread spec override (inherited from tool if omitted) |
| `z_top` | `mm` | no | `0mm` | Surface Z coordinate at hole top (defaults to 0mm) |
| `depth` | `mm` | no | `12mm` | Full-thread depth below z_top (or use z_bottom) |
| `z_bottom` | `mm` | no | `-12mm` | Target full-thread bottom Z coordinate (alternative to depth) |
| `through` | `bool` | no | `false` | Set true for through-holes to waive blind lead-thread clearance *(choices: `false`, `true`)* |
| `order` | `enum` | no | `auto` | Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order) *(choices: `auto`, `strict`)* |
| `speed` | `rpm` | no | `800 rpm` | Synchronized rigid tapping speed in rpm (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `thread_mill` (threading)

Helical G02/G03 thread milling for internal holes or external bosses (single-point or multi-form, with G41/G42 comp and inverse-radius feed scaling)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `tm_m8` | Thread mill tool declared in tools block |
| `at` | `point_list` | yes | `[(0mm, 0mm)]` | List of (x, y) hole/boss center coordinates or named points block |
| `spec` | `string` | no | `"M8x1.25"` | ISO metric or UNC/UNF thread designation (optional if declared on tool) |
| `z_top` | `mm` | no | `0mm` | Top surface Z coordinate of the thread |
| `depth` | `mm` | no | `14mm` | Thread depth below z_top (or use z_bottom) |
| `z_bottom` | `mm` | no | `-14mm` | Target thread bottom Z coordinate (alternative to depth) |
| `side` | `enum` | no | `inside` | Internal hole thread (inside) or external boss thread (outside) *(choices: `inside`, `outside`)* |
| `hand` | `enum` | no | `right` | Thread helix handedness *(choices: `right`, `left`)* |
| `direction` | `enum` | no | `climb` | Milling cut direction (climb defaults to bottom-up for internal RH threads) *(choices: `climb`, `conventional`)* |
| `passes` | `count` | no | `1` | Number of radial infeed passes (auto 2 in stainless, 3 in titanium when omitted) |
| `spring_pass` | `bool` | no | `false` | Add a zero-infeed finishing spring pass at full depth *(choices: `false`, `true`)* |
| `comp_mode` | `enum` | no | `wear` | Cutter radius compensation mode (cam, wear, controller) *(choices: `cam`, `wear`, `controller`)* |
| `order` | `enum` | no | `auto` | Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order) *(choices: `auto`, `strict`)* |
| `speed` | `rpm \| m/min` | no | `3200 rpm` | Spindle speed (rpm) or surface speed (m/min) — auto-derived if omitted |
| `feed` | `mm/min \| mm/tooth` | no | `240 mm/min` | Peripheral cutting feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `edge_break` (finishing)

Chamfer or deburr outside or inside edges of a contour at a Z face

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `chamfer_10` | Chamfer or corner-rounding mill declared in tools block |
| `contour` | `contour_ref \| contour_list` | yes | `outer_profile` | Target contour name or list of contours to chamfer/deburr (alias: `contours`) |
| `contours` | `contour_list` | no | `—` | Plural alias for `contour`: list of contours to edge-break in shortest-travel order |
| `order` | `enum` | no | `auto` | Multi-contour traversal order: auto (nearest-neighbor shortest travel) or strict (exact written order) *(choices: `auto`, `strict`)* |
| `side` | `enum` | no | `outside` | Which side of the contour edge to break *(choices: `outside`, `inside`)* |
| `z_face` | `mm` | no | `0mm` | Z elevation of the top edge face (defaults to 0mm; alias: z_top) |
| `z_top` | `mm` | no | `0mm` | Alias for z_face on edge_break |
| `size` | `mm` | yes | `0.8mm` | Chamfer width or edge-break size |
| `floor_z` | `mm` | no | `-5mm` | Optional step floor Z below edge for chamfer tip collision verification |
| `tip_offset` | `mm` | no | `0.5mm` | Extra axial immersion of chamfer cone tip below bottom of chamfer |
| `speed` | `rpm \| m/min` | no | `8000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `1200 mm/min` | Edge-break feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `engrave` (finishing)

Single-line CNC vector text engraving (part numbers, serials, revision codes) with minimal pen-lifts

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `engrave_v` | Engraver, spot drill, chamfer mill, or ball end mill declared in tools block |
| `text` | `string` | no | `"PART-01 REV A"` | ASCII text string to engrave (or pass `contour:` for vector logo/contour engraving) |
| `at` | `xy` | no | `(0mm, 0mm)` | Anchor XY position on the part face |
| `height` | `mm` | no | `6mm` | Character cap height in mm |
| `depth` | `mm` | yes | `0.25mm` | Engraving depth below z_face (typically 0.1-0.5mm) |
| `z_face` | `mm` | no | `0mm` | Surface Z elevation to engrave on (default 0mm) |
| `angle` | `deg` | no | `0deg` | Optional counter-clockwise rotation angle around anchor point |
| `align` | `enum` | no | `left` | Horizontal text alignment relative to anchor point *(choices: `left`, `center`, `right`)* |
| `spacing` | `count` | no | `1.0` | Optional character spacing multiplier (default 1.0) |
| `speed` | `rpm \| m/min` | no | `6000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `250 mm/min` | Engraving feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `t_slot` (milling)

Undercut T-slot / keyseat milling with horizontal open-edge or pre-bored entry and automatic climb widening

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `tslot_18` | T-slot or keyseat cutter declared in tools block |
| `from` | `xy` | no | `(-80mm, 0mm)` | T-slot centerline start XY (or use center + length + angle) |
| `to` | `xy` | no | `(80mm, 0mm)` | T-slot centerline end XY |
| `center` | `xy` | no | `(0mm, 0mm)` | Optional T-slot center XY (alternative to from/to) |
| `length` | `mm` | no | `160mm` | Optional T-slot length when using center + length + angle |
| `angle` | `deg` | no | `0deg` | Optional T-slot axis angle when using center + length |
| `z_top` | `mm` | no | `0mm` | Top of part / throat opening Z coordinate |
| `z_bottom` | `mm` | no | `-14mm` | Bottom floor Z of the wide lower T-slot cavity (or use depth) |
| `depth` | `mm` | no | `14mm` | Lower T-slot floor depth below z_top (alternative to z_bottom) |
| `slot_width` | `mm` | yes | `18mm` | Width of the wide lower T-cavity (>= tool.dia) |
| `neck_width` | `mm` | yes | `11mm` | Width of the pre-milled upper throat (>= tool.neck_dia + 0.2mm) |
| `entry` | `enum` | yes | `open_edge` | Safe non-plunging entry strategy: open_edge or pre_bore *(choices: `open_edge`, `pre_bore`)* |
| `entry_at` | `xy` | no | `(-40mm, 0mm)` | Pre-bored entry hole center XY (for entry: pre_bore) |
| `entry_dia` | `mm` | no | `20mm` | Pre-bored entry hole diameter (>= tool.dia + 0.5mm) |
| `step_over` | `mm` | no | `2.0mm` | Optional radial step-over when slot_width > tool.dia |
| `speed` | `rpm \| m/min` | no | `1200 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `180 mm/min` | Horizontal T-slot cutting feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `surface_finish` (3d_surfacing)

Ball-end-mill 3D surface finishing pass controlled by scallop height

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `ball_6` | Ball end mill declared in tools block |
| `boundary` | `contour_ref \| contour_list` | no | `main_pocket` | Optional containment contour name or list of contours (aliases: `boundaries`, `contours`) |
| `boundaries` | `contour_list` | no | `—` | Plural alias for `boundary`: list of containment contours to surface-finish |
| `contours` | `contour_list` | no | `—` | Alias for `boundaries` on surface_finish |
| `order` | `enum` | no | `auto` | Multi-contour traversal order: auto (nearest-neighbor shortest travel) or strict (exact written order) *(choices: `auto`, `strict`)* |
| `z_top` | `mm` | no | `0mm` | Upper Z bound of 3D surface |
| `z_bottom` | `mm` | yes | `-8mm` | Lower Z bound of 3D surface |
| `scallop` | `mm` | no | `0.0125mm` | Target cusp/scallop height for step-over calculation |
| `step_over` | `%` | no | `10%` | Optional explicit raster step-over percentage |
| `speed` | `rpm \| m/min` | no | `10000 rpm` | Spindle speed (auto-derived if omitted) |
| `feed` | `mm/min \| mm/tooth` | no | `1200 mm/min` | 3D surfacing feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `sampled_surface` (3d_surfacing)

Verbatim 3D ball-end-mill or multi-pass sampled toolpath block participating in validation, simulation, and SourceMap

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `ball_6` | Cutter declared in tools block |
| `contour` | `contour` | no | `—` | Optional target contour for CNC-GC06 gouge verification (defaults to side: outside) |
| `boundary` | `contour` | no | `—` | Optional boundary contour for CNC-GC06 gouge verification (defaults to side: inside) |
| `side` | `enum` | no | `—` | Side of target contour/boundary to stay on during CNC-GC06 gouge verification *(choices: `inside`, `outside`)* |
| `islands` | `contour[]` | no | `—` | Optional protected island contours that explicit moves must stay outside |
| `leave_wall` | `mm` | no | `0mm` | Optional radial stock allowance kept on contour/boundary/island walls during CNC-GC06 verification |
| `leave_floor` | `mm` | no | `0mm` | Optional axial stock allowance kept above z_bottom during CNC-GC06 verification |
| `z_top` | `mm` | no | `0mm` | Upper Z bound of 3D surface |
| `z_bottom` | `mm` | no | `-8mm` | Lower Z bound of 3D surface |
| `retract_z` | `mm` | no | `25mm` | Safe retract plane Z |
| `speed` | `rpm \| m/min` | yes | `12000 rpm` | Spindle speed |
| `feed` | `mm/min \| mm/tooth` | yes | `1500 mm/min` | Default cutting feed rate |
| `moves` | `move_list` | yes | `[]` | Verbatim rapid/line/arc_cw/arc_ccw/dwell moves |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `raw_toolpath` (3d_surfacing)

Verbatim 3-axis toolpath block (alias of sampled_surface for complex multi-pass geometry)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `finish_6` | Cutter declared in tools block |
| `contour` | `contour` | no | `—` | Optional target contour for CNC-GC06 gouge verification (defaults to side: outside) |
| `boundary` | `contour` | no | `—` | Optional boundary contour for CNC-GC06 gouge verification (defaults to side: inside) |
| `side` | `enum` | no | `—` | Side of target contour/boundary to stay on during CNC-GC06 gouge verification *(choices: `inside`, `outside`)* |
| `islands` | `contour[]` | no | `—` | Optional protected island contours that explicit moves must stay outside |
| `leave_wall` | `mm` | no | `0mm` | Optional radial stock allowance kept on contour/boundary/island walls during CNC-GC06 verification |
| `leave_floor` | `mm` | no | `0mm` | Optional axial stock allowance kept above z_bottom during CNC-GC06 verification |
| `z_top` | `mm` | no | `0mm` | Upper Z bound |
| `z_bottom` | `mm` | no | `-8mm` | Lower Z bound |
| `retract_z` | `mm` | no | `25mm` | Safe retract plane Z |
| `speed` | `rpm \| m/min` | yes | `10000 rpm` | Spindle speed |
| `feed` | `mm/min \| mm/tooth` | yes | `1200 mm/min` | Default cutting feed rate |
| `moves` | `move_list` | yes | `[]` | Verbatim rapid/line/arc_cw/arc_ccw/dwell moves |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `dwell` (auxiliary)

Programmed G04 spindle dwell (X seconds on M80, P ms on Fanuc)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `seconds` | `count` | yes | `0.5` | Dwell duration in seconds |

### `optional_stop` (auxiliary)

Stop coolant/spindle, retract Z home, and emit M01 optional stop (honors CNC OPT STOP switch)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `reason` | `string` | no | `"INSPECT SURFACE"` | Optional M01 operator comment |
| `stage` | `enum` | no | `—` | Optional multi-stage placement (all, first, last, or stage name) *(choices: `all`, `first`, `last`)* |

### `clamp_swap` (workholding)

Retract spindle, emit M00 operator pause, and install/release keep-out clamps without moving the workpiece

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `release_clamps` | `string_list` | yes | `["left_strap", "right_strap"]` | Clamp names that will be removed during this swap |
| `install_clamps` | `clamp_list` | no | `—` | New clamps tightened BEFORE releasing prior clamps (supports edge/bite/overhang or center/size, optional stud_z_top/stud_offset/stud_dia for protruding threaded studs/nuts + mirror) |
| `stage_name` | `string` | no | `—` | Target workholding stage name after swap |
| `pause_reason` | `string` | yes | `"Move strap clamps to center tapped holes"` | Plain-English M00 instruction shown to operator on HMI |

### `datum_pickup` (workholding)

Establish work offset (G55+) from an earlier setup's datum_tag via manual pickup checklist or automatic 3D touch probe

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `work_offset` | `string` | yes | `"G55"` | Target work coordinate offset to establish *(choices: `"G54"`, `"G55"`, `"G56"`, `"G57"`)* |
| `from_datum` | `string` | yes | `"D_CENTER_BORE"` | Named datum_tag published by an earlier setup |
| `feature_type` | `enum` | yes | `bore` | Datum geometry type to pick up *(choices: `bore`, `boss`, `corner`, `web`, `surface_z`)* |
| `nominal_dia` | `mm` | no | `32mm` | Nominal bore or boss diameter for probing |
| `tol_dia` | `mm` | no | `0.05mm` | Allowable diameter tolerance band during auto-probe |
| `z_surface` | `mm` | no | `4.5mm` | Expected Z height of top surface to probe |
| `method` | `enum` | no | `auto` | Datum pickup method override (auto uses declared touch_probe if present, else guided_macro; manual forces M00 checklist; probe requires a touch_probe tool) *(choices: `auto`, `guided_macro`, `manual`, `probe`)* |
| `probe_tool` | `tool_ref` | no | `probe_3d` | Optional touch probe tool (type: touch_probe); auto-bound from declared tools when omitted |
| `flip_note` | `string` | no | `"Flip plate 180 deg about X (Op 1 finished face down on parallels)"` | Physical part flip & clamping instruction for operator |
| `manual_method` | `string` | no | `"dial_indicator_bore_and_parallels_z"` | Manual datum pickup method identifier |
| `manual_note` | `string` | no | `"Dial-indicate Op 1 bore -> G55 X0 Y0; touch parallels -> G55 Z0"` | Step-by-step manual pickup instruction printed on M00 pause |

### `reclamp` (workholding)

Interactive operator pause (M00) to flip, re-seat on exposed Op 1 walls, mount on dowel pins, or swap clamps

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `action` | `enum` | yes | `reseat_on_finished_walls` | Physical workholding reclamp action *(choices: `reseat_on_finished_walls`, `flip`, `clamp_swap`, `mount_on_pins`)* |
| `seats` | `seat_list` | no | `[seat(feature: "D_REAR_WALL", against: fixed_jaw), seat(feature: "D_LEFT_WALL", against: vise_stop)]` | Published Op 1 datum features seated against fixture references |
| `release` | `string_list` | no | `—` | Optional clamp names to release during reclamp |
| `instruction` | `string` | yes | `"Open vise, wipe chips, seat Op 1 finished rear wall against fixed jaw & left wall against vise stop, tighten."` | Plain-English operator checklist printed on M00 pause |

### `locate_datum` (workholding)

Lock all 6 DOF (XY, Z-rotation, Z-height) for G55+ via Manual Pickup, Guided Macro B, or Renishaw 3D Touch Probe + G68 rotation

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `work_offset` | `string` | yes | `"G55"` | Target work coordinate offset to set *(choices: `"G54"`, `"G55"`, `"G56"`, `"G57"`)* |
| `seed` | `datum_call` | no | `known_rough` | Bootstrap navigation mode before automatic probing (known_rough, operator_seed, coarse_outer_then_fine) *(choices: `known_rough`, `operator_seed(feature: "D_HOLE_A", note: "Jog probe over Hole A")`, `coarse_outer_then_fine(contour: outer_profile)`)* |
| `xy` | `datum_call` | yes | `bore(datum: "D_CENTER_BORE", dia: 32mm, tol: 0.05mm)` | Universal XY origin lock (bore, boss, two_holes, two_bosses, two_slots, arc_three_point, rect_web, x_web, end_wall, rect_pocket, corner, slot_center, vise_stop, dowel_pins, soft_jaw_pocket) *(choices: `bore(datum: "D_CENTER_BORE", dia: 32mm, tol: 0.05mm)`, `boss(datum: "D_BOSS", dia: 26mm, tol: 0.05mm)`, `two_holes(datum_a: "D_HOLE_A", datum_b: "D_HOLE_B", origin: midpoint, dia_a: 16mm, dia_b: 16mm, tol: 0.05mm)`, `two_slots(datum_a: "D_SLOT_L", datum_b: "D_SLOT_R", origin: midpoint, tol: 0.05mm)`, `two_bosses(datum_a: "D_BOSS_A", datum_b: "D_BOSS_B", origin: midpoint, dia_a: 20mm, dia_b: 20mm, tol: 0.05mm)`, `arc_three_point(datum: "D_ARC", dia: 56mm, start_deg: -60deg, sweep_deg: 120deg, tol: 0.05mm)`, `rect_web(datum: "D_OUTER_WALL", w: 120mm, h: 70mm, tol: 0.05mm)`, `x_web(datum: "D_X_ENDS", w: 180mm, y_wall: fixed_jaw, tol: 0.05mm)`, `end_wall(datum: "D_X_ENDS", side: left, y_wall: fixed_jaw, tol: 0.05mm)`, `rect_pocket(datum: "D_POCKET", w: 60mm, h: 30mm, tol: 0.05mm)`, `corner(datum: "D_OUTER_WALL", corner: back_left)`, `slot_center(datum: "D_SLOT", width: 12mm, axis: x, tol: 0.05mm)`, `vise_stop(x_datum: "D_LEFT_WALL", y_datum: "D_REAR_WALL")`, `dowel_pins(datum_a: "D_DOWEL_A", datum_b: "D_DOWEL_B")`, `soft_jaw_pocket(contour: outer_profile)`)* |
| `rotation` | `datum_call` | yes | `fixed_jaw(datum: "D_REAR_WALL")` | Universal Z-axis rotation lock (fixed_jaw, two_bores, two_bosses, two_features, edge_two_point, slot_angle, dowel_pins, soft_jaw_pocket, none_axisymmetric) *(choices: `fixed_jaw(datum: "D_REAR_WALL")`, `two_bores(datum_a: "D_HOLE_A", datum_b: "D_HOLE_B")`, `two_bosses(datum_a: "D_BOSS_A", datum_b: "D_BOSS_B")`, `two_features(datum_a: "D_A", datum_b: "D_B")`, `edge_two_point(datum: "D_REAR_WALL", span: 160mm)`, `slot_angle(datum: "D_SLOT", span: 60mm)`, `dowel_pins(datum_a: "D_DOWEL_A", datum_b: "D_DOWEL_B")`, `soft_jaw_pocket(contour: outer_profile)`, `none_axisymmetric`)* |
| `z` | `datum_call` | yes | `fresh_faced_top(z: 0mm)` | Universal Z datum height reference (fresh_faced_top, surface, shelf, parallels, parallels_plus_height, subplate_face) *(choices: `fresh_faced_top(z: 0mm)`, `surface(at: (0mm, 0mm), expected_z: 0mm, tol: 0.3mm)`, `shelf(datum: "D_SHELF", at: (30mm, 0mm), expected_z: -5mm, tol: 0.2mm)`, `parallels(height: part_h)`, `parallels_plus_height(height: part_h)`, `subplate_face(height: part_h)`)* |
| `method` | `enum` | no | `auto` | Datum pickup method override (auto uses declared touch_probe if present, else guided_macro; manual forces M00 checklist; probe requires a touch_probe tool) *(choices: `auto`, `guided_macro`, `manual`, `probe`)* |
| `probe_tool` | `tool_ref` | no | `probe_3d` | Optional touch probe tool (type: touch_probe); auto-bound from declared tools when omitted |
| `manual_method` | `ident` | no | `vise_stop_and_edge_finder` | Manual datum pickup method identifier |
| `manual_note` | `string` | no | `"Dial-indicate bore -> G55 X0 Y0; touch fresh top -> G55 Z0"` | Manual pickup instruction printed on M00 pause |

### `check_tool` (probing)

Verify cutter length / breakage on the table tool-setter or via M00 operator inspection stop

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `em_6` | Cutting tool to verify |
| `mode` | `enum` | no | `auto` | Breakage check mode (auto, setter, or manual) *(choices: `auto`, `setter`, `manual`)* |
| `tol` | `mm` | no | `0.05mm` | Maximum allowable tool length breakage/wear deviation |
| `manual_note` | `string` | no | `—` | Optional M00 operator inspection note |

### `probe_adjust` (probing)

Closed-loop in-process probing & adaptive D-register tool-wear compensation with max_adjust safety alarm and conditional spring recut

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `contour` | `contour_ref` | yes | `main_bore` | Named contour (bore, boss, pocket, slot, or web) to measure |
| `tool` | `tool_ref` | yes | `finish_6` | Cutting tool (with comp_mode: wear or controller) whose D-offset is adjusted |
| `z_depth` | `mm` | no | `-4mm` | Z depth at which the probe measures the feature (must clear vise jaws/parallels) |
| `tol` | `mm` | no | `0.015mm` | Acceptable bilateral size tolerance (+/- tol) before adjusting wear offset |
| `max_adjust` | `mm` | no | `0.05mm` | Hard safety clamp: triggers controller alarm if measured error exceeds +/- max_adjust |
| `recut` | `bool` | no | `true` | Execute conditional finish spring pass after adjusting D-offset *(choices: `true`, `false`)* |
| `probe_tool` | `tool_ref` | no | `probe_3d` | Optional touch_probe tool override (auto-detected from tools block) |
| `feature` | `enum` | no | `auto` | Optional feature override: auto, bore, boss, pocket, slot, web *(choices: `auto`, `bore`, `boss`, `pocket`, `slot`, `web`)* |
| `axis` | `enum` | no | `auto` | Optional measurement axis for slots/pockets/webs: auto, x, y *(choices: `auto`, `x`, `y`)* |
| `manual_note` | `string` | no | `—` | Optional operator note shown on manual M00 gauge stop |

## Flavor: `lathe`

### `face` (turning)

Face raw bar end from starting Z to target Z in stepped axial passes

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `od_rough` | OD turning tool declared in tools block |
| `from_z` | `mm` | yes | `1.5mm` | Starting raw stock face Z coordinate |
| `to_z` | `mm` | yes | `0mm` | Finished target face Z coordinate |
| `doc` | `mm` | no | `1.0mm` | Axial depth of cut per facing pass (auto-derived if omitted) |
| `speed` | `m/min \| rpm` | no | `180 m/min` | Constant surface speed (m/min) or fixed rpm (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.22 mm/rev` | Facing feed rate per revolution (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `turn_rough` (turning)

Rough turn an OD profile leaving finish allowance on diameter and Z faces

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `od_rough` | OD roughing tool declared in tools block |
| `profile` | `profile_ref` | yes | `od_shaft` | OD profile name declared in a profile(side: od) block |
| `doc` | `mm` | no | `2.0mm` | Radial depth of cut per roughing pass (auto-derived if omitted) |
| `leave_dia` | `mm` | no | `0.5mm` | Diametral stock left for finishing pass |
| `leave_z` | `mm` | no | `0.15mm` | Axial Z stock left on shoulders for finishing |
| `cleanup_pass` | `bool` | no | `true` | Run a final G71-style profile-following rough cleanup pass (auto-enabled on profiles with tapers, chamfers, or fillets) |
| `speed` | `m/min \| rpm` | no | `180 m/min` | Surface cutting speed (auto-derived if omitted; requires safety.max_spindle) |
| `feed` | `mm/rev \| mm/min` | no | `0.28 mm/rev` | Rough turning feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `turn_finish` (turning)

Finish turn an OD profile to final dimensions including arcs, chamfers, and fillets

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `od_finish` | OD finishing tool declared in tools block |
| `profile` | `profile_ref` | yes | `od_shaft` | OD profile name declared in a profile(side: od) block |
| `comp_mode` | `enum` | no | `cam` | Tool nose radius compensation mode (cam, wear, controller) *(choices: `cam`, `wear`, `controller`)* |
| `speed` | `m/min \| rpm` | no | `220 m/min` | Finishing cutting speed (auto-derived if omitted; requires safety.max_spindle for CSS) |
| `feed` | `mm/rev \| mm/min` | no | `0.12 mm/rev` | Finish turning feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `bore_rough` (boring)

Rough bore an ID profile inside a pre-drilled hole

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `bore_bar` | ID boring bar declared in tools block |
| `profile` | `profile_ref` | yes | `id_bearing_seat` | ID profile name declared in a profile(side: id) block |
| `doc` | `mm` | no | `1.0mm` | Radial depth of cut per rough boring pass (auto-derived if omitted) |
| `leave_dia` | `mm` | no | `0.3mm` | Diametral allowance left for bore finishing |
| `leave_z` | `mm` | no | `0.1mm` | Axial Z allowance left on internal bore steps |
| `cleanup_pass` | `bool` | no | `true` | Run a final G71-style profile-following rough cleanup pass (auto-enabled on profiles with tapers, chamfers, or fillets) |
| `speed` | `m/min \| rpm` | no | `140 m/min` | Cutting speed for rough boring (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.16 mm/rev` | Rough boring feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `bore_finish` (boring)

Finish bore an ID profile to final tolerance and surface finish

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `bore_bar` | ID boring bar declared in tools block |
| `profile` | `profile_ref` | yes | `id_bearing_seat` | ID profile name declared in a profile(side: id) block |
| `comp_mode` | `enum` | no | `cam` | Tool nose radius compensation mode (cam, wear, controller) *(choices: `cam`, `wear`, `controller`)* |
| `speed` | `m/min \| rpm` | no | `170 m/min` | Finishing surface speed (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.09 mm/rev` | Finish boring feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `groove` (grooving)

Plunge-cut an OD, ID, or face groove with optional peck chip-breaking and step-over

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `od_groove` | Grooving tool declared in tools block |
| `side` | `enum` | yes | `od` | Groove orientation on workpiece *(choices: `od`, `id`, `face`)* |
| `z_start` | `mm` | yes | `-23mm` | Leading Z edge of the groove |
| `width` | `mm` | yes | `3.0mm` | Total groove width (must be >= insert width) |
| `to_dia` | `dia mm` | yes | `dia 21.5mm` | Target root diameter using explicit 'dia' prefix |
| `peck` | `mm` | no | `1.5mm` | Radial peck increment for chip breaking |
| `edge_chamfer` | `mm` | no | `0.3mm` | Optional top corner chamfer width on groove walls |
| `speed` | `m/min \| rpm` | no | `110 m/min` | Grooving cutting speed (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.08 mm/rev` | Radial plunge feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `thread` (threading)

Single-point synchronized OD or ID threading cycle (ISO metric, UN, BSP/G/R, NPT, Tr, Acme, LH, or custom)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `od_thread` | Threading insert tool declared in tools block |
| `side` | `enum` | yes | `od` | External (od) or internal (id) thread *(choices: `od`, `id`)* |
| `spec` | `string` | no | `"M24x2"` | Thread designation (e.g. "M24x2", "M20x1.5-LH", "1/2-13 UNC", "G1/2", "1/2-14 NPT", "Tr20x4", "1/2-10 ACME") |
| `hand` | `enum` | no | `right` | Thread helix handedness (right or left) *(choices: `right`, `left`)* |
| `major_dia` | `mm` | no | `—` | Optional explicit major diameter override (or custom/worm thread) |
| `minor_dia` | `mm` | no | `—` | Optional explicit minor diameter for custom/worm thread |
| `pitch` | `mm` | no | `—` | Optional explicit thread pitch for custom/worm thread |
| `thread_depth` | `mm` | no | `—` | Optional explicit radial thread depth for custom/worm thread |
| `flank_angle` | `deg` | no | `60deg` | Included thread flank angle (60deg ISO/UN/NPT, 55deg BSP, 30deg Tr, 29deg Acme) |
| `class` | `string` | no | `"6g"` | Thread tolerance class *(choices: `"6g"`, `"6H"`, `"2A"`, `"2B"`, `"7e"`)* |
| `cycle` | `enum` | no | `g76` | CNC threading cycle output format *(choices: `g76`, `g76_one_line`, `g92`)* |
| `z_start` | `mm` | yes | `0mm` | Thread start Z coordinate |
| `z_end` | `mm` | yes | `-40mm` | Thread end Z coordinate (must clear chuck jaws) |
| `run_in` | `mm` | no | `6.0mm` | Axial Z lead-in distance before z_start for servo sync (typically 2-3 pitches) |
| `infeed` | `enum` | no | `flank_29deg` | Infeed flank strategy *(choices: `flank_29deg`, `flank`, `modified_flank`, `radial`, `alternating`)* |
| `first_pass` | `mm` | no | `0.28mm` | Radial depth of first threading pass |
| `min_pass` | `mm` | no | `0.06mm` | Minimum radial depth clamp for later passes |
| `finish_allowance` | `mm` | no | `0.05mm` | Radial finishing pass allowance (G76 R word) |
| `spring_passes` | `count` | no | `2` | Number of zero-infeed spring cleanup passes |
| `chamfer` | `count` | no | `0` | Pull-out chamfer in tenths of a pitch (0 for exit into relief groove, 10 = 1.0P) |
| `taper` | `mm` | no | `0mm` | Radial taper over thread length (auto-derived for NPT/BSPT; 0mm for straight threads) |
| `infeed_angle` | `deg` | no | `60deg` | Included thread form angle for G76 infeed (auto-derived from standard) |
| `speed` | `rpm` | no | `800 rpm` | Fixed spindle speed in rpm (auto-derived if omitted; CSS forbidden during threading) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `knurl` (turning)

Form or cut a straight, diagonal, or diamond knurl grip band on a turned diameter

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `knurl1` | Knurling tool declared in tools block (type: knurl) |
| `side` | `enum` | no | `od` | Knurl orientation (od or face) *(choices: `od`, `face`)* |
| `pattern` | `enum` | no | `diamond` | Knurl texture pattern *(choices: `diamond`, `straight`, `diagonal`)* |
| `mode` | `enum` | no | `form` | Bump/straddle forming (form) or cut-knurling (cut) *(choices: `form`, `cut`)* |
| `pitch` | `mm` | no | `0.8mm` | Knurl tooth pitch spacing |
| `depth` | `mm` | no | `0.35mm` | Radial infeed depth |
| `dia` | `mm` | no | `—` | Optional blank OD (inferred from turned profile or stock if omitted) |
| `z_start` | `mm` | yes | `-5mm` | Leading Z edge of knurled band |
| `z_end` | `mm` | yes | `-25mm` | Trailing Z edge of knurled band |
| `dwell` | `count` | no | `0.5` | Dwell time in seconds at full radial depth to form uniform crests |
| `speed` | `rpm \| m/min` | no | `250 rpm` | Low spindle speed for knurling (auto-derived if omitted) |
| `feed` | `mm/rev` | no | `0.15 mm/rev` | Axial traverse feed per revolution |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `center_drill` (holemaking)

Spot-center the bar centerline before axial drilling (fixed rpm)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `center_drill_3` | Center drill tool declared in tools block |
| `depth` | `mm` | no | `4.0mm` | Axial center-drill depth from Z0 (or use z_bottom) |
| `z_bottom` | `mm` | no | `-4.0mm` | Target tip Z coordinate (alternative to depth) |
| `speed` | `rpm` | no | `1200 rpm` | Fixed spindle speed in rpm (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.08 mm/rev` | Axial plunge feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `drill` (holemaking)

Centerline axial drilling on lathe with optional G74 peck cycle (fixed rpm)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `drill_14` | Twist drill tool declared in tools block |
| `depth` | `mm` | no | `40mm` | Axial hole depth from Z0 (or use z_bottom) |
| `z_bottom` | `mm` | no | `-40mm` | Target hole bottom Z coordinate (alternative to depth) |
| `peck` | `mm` | no | `6mm` | Peck increment for chip evacuation (auto-derived or omit for direct drill) |
| `speed` | `rpm` | no | `1100 rpm` | Fixed spindle speed in rpm (auto-derived if omitted; CSS forbidden on centerline) |
| `feed` | `mm/rev \| mm/min` | no | `0.16 mm/rev` | Axial drilling feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `ream` (holemaking)

Centerline reaming to tighten bore size and surface finish (fixed rpm)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `reamer_12` | Reamer tool declared in tools block |
| `depth` | `mm` | no | `25mm` | Axial reaming depth from Z0 (or use z_bottom) |
| `z_bottom` | `mm` | no | `-25mm` | Target reaming bottom Z coordinate (alternative to depth) |
| `speed` | `rpm` | no | `600 rpm` | Fixed spindle speed in rpm (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.20 mm/rev` | Axial reaming feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `tap` (threading)

Centerline synchronized tapping cycle (fixed rpm)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `tap_m10` | Rigid tap tool declared in tools block |
| `depth` | `mm` | no | `20mm` | Axial thread depth from Z0 (or use z_bottom) |
| `z_bottom` | `mm` | no | `-20mm` | Target thread bottom Z coordinate (alternative to depth) |
| `speed` | `rpm` | no | `400 rpm` | Fixed tapping spindle speed in rpm (auto-derived if omitted) |
| `feed` | `mm/rev` | no | `1.5 mm/rev` | Thread pitch feed per revolution |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `corner_break` (finishing)

Deburr or break an explicit OD or ID shoulder corner with chamfer or fillet

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `od_finish` | Finishing tool declared in tools block |
| `side` | `enum` | yes | `od` | External (od) or internal (id) corner *(choices: `od`, `id`)* |
| `at_dia` | `dia mm` | yes | `dia 24mm` | Corner diameter with explicit 'dia' prefix |
| `at_z` | `mm` | yes | `0mm` | Axial Z position of the corner |
| `kind` | `enum` | yes | `chamfer` | Corner break geometry *(choices: `chamfer`, `fillet`)* |
| `size` | `mm` | yes | `0.5mm` | Chamfer leg length or fillet radius |
| `speed` | `m/min \| rpm` | no | `180 m/min` | Cutting speed (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.10 mm/rev` | Corner-break feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `part_off` (parting)

Part off finished component from bar stock (must be the final cutting operation)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `cutoff` | Parting blade tool declared in tools block |
| `at_z` | `mm` | yes | `-85mm` | Part-off Z position (checked against chuck jaw face) |
| `to_dia` | `dia mm` | no | `dia 0mm` | Final cutoff diameter (dia 0mm for solid bar, or bore dia) |
| `back_chamfer` | `mm` | no | `0.5mm` | Optional chamfer on the back edge before parting |
| `slow_feed_below` | `dia mm` | no | `dia 16mm` | Diameter below which feed halves to avoid pip/chatter |
| `speed` | `m/min \| rpm` | no | `120 m/min` | Part-off cutting speed (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.08 mm/rev` | Radial parting feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `tailstock` (workholding)

Engage or retract the lathe tailstock live center mid-setup (auto OEM M-code or manual M00 stop)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `action` | `enum` | yes | `engage` | Tailstock quill action *(choices: `engage`, `advance`, `in`, `retract`, `out`)* |
| `center_z` | `mm` | no | `0mm` | Z coordinate of engaged live center tip |
| `mode` | `enum` | no | `auto` | Override machine tailstock mode: 'auto' (OEM M-code) or 'manual' (M00 operator stop) *(choices: `auto`, `manual`)* |
| `pre_centered` | `bool` | no | `false` | Set true if bar stock was already center-drilled before this setup *(choices: `false`, `true`)* |

### `bar_stop` (workholding)

Position a turret bar-puller / bar-stop at Z0 and emit an M00 pause to pull bar stock to length

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `bar_stop_1` | Bar stop tool declared in tools block (type: bar_stop) |
| `z` | `mm` | no | `0mm` | Target bar-face stop Z coordinate |
| `dia` | `mm` | no | `0mm` | Radial stop position (centerline 0mm by default) |
| `feed` | `mm/min` | no | `1000 mm/min` | Approach positioning feed rate |
| `pause_note` | `string` | no | `"Pull bar stock against stop and clamp chuck"` | Operator M00 instruction on controller HMI |

### `check_tool` (probing)

Verify tool length / breakage between cuts (tool setter macro or manual M00 inspection stop)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `drill_6` | Tool to inspect or verify |
| `mode` | `enum` | no | `auto` | Breakage check mode (auto, setter, or manual) *(choices: `auto`, `setter`, `manual`)* |
| `tol` | `mm` | no | `0.05mm` | Maximum allowable length wear / breakage deviation |
| `manual_note` | `string` | no | `—` | Optional M00 operator inspection message |

### `locate_datum` (workholding)

Establish or verify Z0 / C0 datum on lathe or mill-turn setups

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `work_offset` | `string` | yes | `"G55"` | Target work coordinate offset to set *(choices: `"G54"`, `"G55"`, `"G56"`, `"G57"`)* |
| `z` | `datum_call` | no | `fresh_faced_top(z: 0mm)` | Axial Z datum reference |
| `c` | `datum_call` | no | `—` | Optional C-axis angular orientation reference |
| `method` | `enum` | no | `auto` | Datum pickup method (auto, probe, guided_macro, manual) *(choices: `auto`, `probe`, `guided_macro`, `manual`)* |
| `probe_tool` | `tool_ref` | no | `—` | Optional touch probe tool reference |
| `tol` | `mm` | no | `0.05mm` | Datum verification tolerance |
| `manual_method` | `ident` | no | `—` | Manual Z pickup method identifier |
| `manual_note` | `string` | no | `—` | Operator M00 pickup instruction |

### `dwell` (auxiliary)

Programmed G04 spindle dwell in seconds

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `seconds` | `count` | yes | `0.5` | Dwell duration in seconds |

### `raw_toolpath` (custom)

Verbatim lathe motion sequence (rapid/line/arc_cw/arc_ccw/dwell) inside a ClearNC setup

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `od_finish` | Lathe tool declared in tools block |
| `speed` | `m/min \| rpm` | yes | `180 m/min` | Spindle speed |
| `feed` | `mm/rev \| mm/min` | yes | `0.15 mm/rev` | Default cutting feed rate |
| `moves` | `move_list` | yes | `[]` | List of rapid/line/arc_cw/arc_ccw/dwell move calls |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

## Flavor: `mill_5axis`

### `sampled_5axis` (5axis)

Simultaneous 5-axis RTCP pass-through toolpath (`G43.4` / `TRAORI`) with explicit 3D + rotary moves

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `bm8` | Ball or flat end mill declared in tools block |
| `rtcp` | `bool` | yes | `true` | Enable RTCP/TCPC kinematic pivot tracking (required) *(choices: `true`)* |
| `feed_mode` | `enum` | no | `mm_min` | Simultaneous feed mode (mm_min or G93 inverse_time) *(choices: `mm_min`, `inverse_time`)* |
| `speed` | `rpm` | yes | `10000 rpm` | Spindle speed in RPM |
| `feed` | `mm/min` | yes | `900 mm/min` | Nominal feed rate in mm/min |
| `moves` | `move_list` | yes | `[rapid(x: 0mm, y: 0mm, z: 30mm, a: 0deg, c: 0deg)]` | Ordered list of 5-axis rapid()/line() moves |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

## Flavor: `mill_turn`

### `back_face` (turning)

Face the transferred Op 2 back end of the workpiece held in the opposing sub-spindle (`to_z > from_z` toward main spindle)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `tool` | `tool_ref` | yes | `od_finish` | Turning tool mounted for sub-spindle facing |
| `from_z` | `mm` | yes | `-42mm` | Starting raw back-face Z coordinate after transfer (e.g. parting Z) |
| `to_z` | `mm` | yes | `-41mm` | Finished Op 2 back-face Z coordinate (`to_z > from_z`) |
| `doc` | `mm` | no | `1.0mm` | Axial depth of cut per back-facing pass (auto-derived if omitted) |
| `speed` | `m/min \| rpm` | no | `180 m/min` | Cutting speed (auto-derived if omitted) |
| `feed` | `mm/rev \| mm/min` | no | `0.18 mm/rev` | Back-facing feed rate (auto-derived if omitted) |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

### `part_transfer` (Transfer)

Synchronize main & sub-spindles (M511), grip part in sub-chuck (M306), part off, and retract to Op 2 (G55)

| Parameter | Type / Unit | Required | Default | Description |
|---|---|---|---|---|
| `sub_grip_len` | `length` | yes | `20mm` | Sub-spindle chuck grip length on transferred workpiece |
| `sync_rpm` | `spindle_speed` | no | `800 rpm` | Synchronized main/sub-spindle RPM during transfer |
| `part_off_tool` | `tool` | yes | `cutoff` | Parting/cutoff tool name from tools block |
| `at_z` | `length` | yes | `-82mm` | Z coordinate of parting cut along bar |
| `speed` | `surface_speed` | no | `110 m/min` | Cutting speed for part-off |
| `feed` | `feed_rev` | no | `0.08 mm/rev` | Part-off feed per revolution |
| `coolant` | `enum` | no | `flood` | Coolant delivery mode during cutting *(choices: `flood`, `through_spindle`, `mist`, `air`, `off`)* |

## Top-Level & Setup Blocks

### `program`

Top-level program header declaring machine flavor, units, material, and author

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `flavor` | `enum` | `mill_3axis` | Target CNC machine architecture |
| `units` | `enum` | `metric` | Measurement unit system (ClearNC v1 is metric) |
| `material` | `string` | `"6061-T6"` | Workpiece alloy name with optional (HB) hardness |
| `author` | `enum` | `engineer` | Program origin / author role |
| `tool_order` | `enum` | `batched` | Tool-change optimization policy (batched groups same-tool ops safely; strict preserves exact order) |

### `machine`

Optional machine layout, turning turret/mounting config, rotary limits, and clearance envelope

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `turret` | `enum` | `rear_slant` | Lathe turret position (`rear_slant` for slant-bed CNC lathes, `front_flat` for front flat-bed) |
| `tool_mounting` | `enum` | `inverted` | Default turning insert rake-face mounting (`inverted` = rake down/M03 on rear slant-bed, `upright` = rake up/M04 on rear slant-bed) |
| `headstock` | `enum` | `left` | Main lathe headstock side (`left` = chuck in -Z, `right` = chuck in +Z) |
| `tailstock` | `enum` | `programmable` | Lathe tailstock actuation mode (`programmable` OEM M-codes, `manual` M00 stop, or `none`) |
| `chuck_dia` | `mm` | `210mm` | Lathe chuck outside diameter |
| `spindle_power_kw` | `count` | `11` | Continuous spindle motor power rating in kW |
| `has_sub_spindle` | `bool` | `false` | Whether lathe/mill-turn machine has an opposing sub-spindle |
| `kinematics` | `enum` | `trunnion_ac` | 5-Axis / mill-turn rotary architecture |
| `a_limits` | `range_deg` | `-120deg..120deg` | Allowed A-axis tilt range in degrees |
| `b_limits` | `range_deg` | `-30deg..30deg` | Allowed B-axis tilt range in degrees |
| `c_limits` | `range_deg` | `-360deg..360deg` | Allowed C-axis rotary range in degrees |
| `clearance_sphere_rad` | `mm` | `130mm` | Safe indexing clearance sphere radius around part |

### `params`

Named typed physical parameters evaluated at compile time (name = expr)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `param_name` | `expr` | `10mm` | Parameter assignment using `name = value` syntax |

### `stock`

Raw workpiece stock geometry (`block`, `round_bar`, `round_blank`, `disc`, `revolved`, `polygon`, `hex_bar`, `cylinder`, `tube`, `dovetail_block`, `near_net_shape`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `form` | `enum` | `block` | Raw stock shape |
| `size` | `tuple_xyz` | `(120mm, 80mm, 25mm)` | Block or dovetail_block X, Y, Z dimensions |
| `profile` | `ident` | `—` | Declared OD profile name for stepped `revolved` blank stock (Turn -> Mill) |
| `bore_profile` | `ident` | `—` | Optional declared ID bore profile name for hollow `revolved` blank stock |
| `contour` | `ident` | `—` | Declared 2D contour name for cut-plate `polygon` stock (Laser -> Mill) |
| `dia` | `mm` | `45mm` | Outer diameter for round_bar, round_blank, disc, or cylinder stock |
| `thickness` | `mm` | `25mm` | Axial blank thickness for plate-cut round_blank / disc stock |
| `across_flats` | `mm` | `32mm` | Flat-to-flat width (AF) for hexagonal bar stock (hex_bar) |
| `across_corners` | `mm` | `36.95mm` | Optional circumscribed corner-to-corner diameter (AC) for hex_bar stock |
| `od` | `mm` | `90mm` | Outer diameter for hollow tube stock |
| `id` | `mm` | `46mm` | Inner bore diameter for hollow tube stock |
| `length` | `mm` | `64mm` | Axial length for tube or cylinder stock |
| `height` | `mm` | `64mm` | Axial height alias for cylinder stock |
| `axis` | `enum` | `z` | Cylinder/tube symmetry axis |
| `dovetail_height` | `mm` | `10mm` | Bottom dovetail grip stub height for dovetail_block |
| `dovetail_angle` | `deg` | `45deg` | Dovetail undercut angle |
| `allowance` | `mm` | `2mm` | Near-net-shape stock machining allowance |
| `stick_out` | `mm` | `100mm` | Bar stick-out length from chuck jaws (lathe) |
| `pre_bore` | `mm` | `0mm` | Optional existing tube/bore ID (lathe) |
| `from_program` | `string` | `—` | Reference to prior operation program for multi-op stock |
| `orientation` | `ident` | `—` | Stock orientation relative to machine axes |
| `pre_machined` | `bool \| ident \| ident[]` | `—` | Workpiece faces already machined prior to this program (true/all, xy/sides, or list of canonical faces: left, right, front, rear, top, bottom) — enables Setup-1 part_left/part_right/part_front/part_rear datums and projects through 3D setup flips |

### `tools`

Tool table declaring every cutter referenced by setup steps (`tool <name> { ... }`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `type` | `enum` | `flat_end_mill` | Cutter category |
| `dia` | `mm` | `10mm` | Cutter or center-drill pilot diameter |
| `body_dia` | `mm` | `8mm` | Countersink body diameter for stepped center_drill tools (e.g. 8mm for an ISO 3.15x8 center drill) |
| `pilot_len` | `mm` | `3.15mm` | Pilot tip length before the countersink cone begins on center_drill tools |
| `angle` | `deg` | `118deg` | Included cone/point angle (defaults: 60deg center_drill, 90deg spot_drill/countersink/chamfer_mill, 118deg twist_drill — set 135deg for HSS-Co or 140deg for carbide drills) |
| `material` | `enum` | `carbide` | Tool cutting substrate for speed/feed/peck validation (hss, hss_oxide, hss_co, carbide, coated_carbide, indexable, indexable_carbide, cbn, ceramic, pcd) |
| `coolant_type` | `enum` | `external` | Tool coolant delivery capability (external/flood vs tsc/through_spindle) |
| `tip_dia` | `mm` | `6mm` | Ruby stylus ball diameter for touch_probe tools (alias of stylus_dia) |
| `stylus_dia` | `mm` | `6mm` | Ruby stylus ball diameter for touch_probe tools (falls back to tip_dia / dia) |
| `stylus_len` | `mm` | `50mm` | Stylus length for touch_probe tools |
| `probe_protocol` | `enum` | `"auto"` | Touch probe macro protocol family (auto, renishaw, mitsubishi, fanuc, haas, heidenhain, siemens) |
| `macro_family` | `enum` | `"auto"` | Alias for probe_protocol on touch_probe tools |
| `approach_feed` | `mm/min` | `1500 mm/min` | Protected positioning feed rate for touch_probe moves |
| `measure_feed` | `mm/min` | `150 mm/min` | Probing touch measurement feed rate for touch_probe cycles |
| `overtravel` | `mm` | `3mm` | Maximum safe stylus overtravel allowance for touch_probe cycles |
| `repeatability` | `mm` | `0.001mm` | Declared unidirectional repeatability of the touch_probe |
| `flutes` | `count` | `3` | Number of cutting flutes |
| `flute_len` | `mm` | `24mm` | Maximum axial flute cutting length |
| `cut_width` | `mm` | `8mm` | Axial cutting head height for t_slot_cutter / keyseat_cutter tools |
| `thickness` | `mm` | `8mm` | Alias for cut_width on t_slot_cutter / keyseat_cutter tools |
| `reach` | `mm` | `35mm` | Maximum holder-clear projection length |
| `shank_dia` | `mm` | `10mm` | Non-cutting shank diameter above flute_len |
| `neck_dia` | `mm` | `9.2mm` | Relieved neck diameter above flute_len (< dia allows deeper wall reach up to reach) |
| `holder_dia` | `mm` | `38mm` | Stepped tool holder / collet nut diameter (3-axis & 5-axis crash check) |
| `holder_stages` | `tuple_list` | `[(28mm, 22mm), (50mm, 45mm)]` | Stepped 3D holder/collet stages as (dia, z_from_tip) tuples for radial clearance verification |
| `holder_len` | `mm` | `45mm` | Tool holder body length above reach (5-axis crash check) |
| `gauge_len` | `mm` | `90mm` | Spindle gauge line to tool tip length |
| `center_cutting` | `bool` | `true` | Whether end mill can plunge vertically |
| `max_depth` | `mm` | `35mm` | Maximum drill/tap/groove depth |
| `spec` | `string` | `—` | ISO thread spec for rigid_tap or thread_mill tools |
| `pitch` | `mm` | `1.25mm` | Thread mill pitch spacing (validated against spec pitch on multi-form cutters) |
| `teeth` | `count` | `1` | Number of axial thread teeth on a thread_mill (1 = single-point, N > 1 = multi-form) |
| `insert` | `string` | `"CNMG120408"` | ISO 1832 turning/boring insert designation (e.g. CNMG120408, VNMG160404) |
| `hand` | `enum` | `right` | Turning tool handedness (right, left, or neutral) |
| `approach` | `deg` | `95deg` | Turning holder cutting-edge approach angle Kr (15deg..165deg) |
| `nose_rad` | `mm` | `0.8mm` | Turning insert corner nose radius |
| `corner_rad` | `mm` | `0.8mm` | Milling insert corner/nose radius (used for work-hardening plowing check `ap >= corner_rad` and effective flat facing width) |
| `corner_radius` | `mm` | `0.8mm` | Alias for corner_rad: milling insert corner radius subtracted from nominal diameter for effective flat facing width |
| `lead_angle` | `deg` | `90deg` | Face mill insert entering/lead angle (e.g. 90deg APMT square-shoulder, 45deg octomill) |
| `lead_chamfer` | `mm` | `1.0mm` | Face mill 45 deg insert lead chamfer per side (`tdia_eff = dia - 2 * lead_chamfer`) |
| `tip_direction` | `count` | `3` | ISO imaginary tool-tip quadrant 1-8 (3=RH OD, 2=RH ID) |
| `nose_comp` | `bool` | `true` | Enable G40 imaginary-tip nose radius compensation |
| `form` | `string` | `"ISO_60"` | Threading insert profile standard (od_thread / id_thread) |
| `pitch_range` | `range` | `1.0mm..3.0mm` | Supported thread pitch range min..max (od_thread / id_thread) |
| `tip_offset` | `mm` | `3.0mm` | Non-cutting insert nose distance ahead of threading tip toward -Z (for shoulder, blind-bore & chuck clearance) |
| `width` | `mm` | `3.0mm` | Grooving or part-off insert blade width |
| `max_dia` | `mm` | `50mm` | Maximum bar diameter capacity for part_off blade |
| `min_bore` | `mm` | `14mm` | Minimum pre-drilled bore diameter required for id_bore / id_thread / id_groove bar |
| `max_reach` | `mm` | `50mm` | Maximum axial bore depth/reach for internal bars |
| `ref_edge` | `enum` | `front_edge` | Groove/part-off blade touch-off reference edge |
| `comp_mode` | `enum` | `toolpath` | Nose/cutter compensation mode (toolpath, wear, controller) |
| `mounting` | `enum` | `inverted` | Turning toolholder mounting orientation on turret |
| `max_doc` | `mm` | `4.0mm` | Optional manufacturer box rating for maximum depth of cut |
| `max_feed` | `mm/rev \| mm/min` | `0.45 mm/rev` | Optional manufacturer box rating for maximum feed rate |
| `max_fz` | `mm/tooth` | `0.08 mm/tooth` | Optional manufacturer box rating for maximum milling chip load per tooth |
| `vc_min` | `m/min` | `80 m/min` | Optional manufacturer minimum cutting speed |
| `vc_max` | `m/min` | `300 m/min` | Optional manufacturer maximum cutting speed |
| `wiper` | `bool` | `false` | Set true for wiper turning inserts rated for higher finishing feed per rev |
| `high_feed` | `bool` | `false` | Set true for specialty high-feed cutters/inserts |
| `worn_insert` | `bool` | `false` | Set true when running slightly worn face-mill inserts to allow gentle shallow skims and derate auto facing feed/step-over |
| `referenced` | `bool` | `true` | Whether this tool is already referenced in the controller offset table; set false (per tool or at top of tools { referenced: false }) to auto-generate a companion one-time Tool Setup G-code program |
| `station` | `count` | `1` | Explicit turret station number (lathe) matching the tool's loaded position in the machine (aliases: pocket, tool_number, index) |
| `pocket` | `count` | `1` | Explicit ATC magazine pocket number (mill) matching the tool's loaded position in the machine (aliases: station, tool_number, index) |
| `offset` | `count` | `1` | Optional explicit controller geometry/length offset register (defaults to the tool's station/pocket number; aliases: h_offset, d_offset) |

### `profile`

Named 2D lathe turning profile (`profile <name> (side: od|id) { start ... line ... arc ... }`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `side` | `enum` | `od` | Whether profile defines an OD or ID contour |
| `start` | `tuple_dia_z` | `dia 0mm, z 0mm` | Starting profile point with explicit dia and z |
| `line` | `tuple_dia_z` | `dia 24mm, z -20mm` | Linear profile segment with optional chamfer/fillet |

### `contour`

Named 2D XY contour supporting multi-way `circle`, `rect`, `slot`, and `polygon` constructors

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `center` | `tuple_xy` | `(0mm, 0mm)` | Center point for rect, circle, slot, or regular polygon |
| `size` | `tuple_xy` | `(80mm, 50mm)` | Width and height for rect (with center or corner) |
| `corner` | `tuple_xy` | `—` | Bottom-left origin corner for rect (alias: origin) |
| `from` | `tuple_xy` | `—` | First opposite corner (rect) or start endpoint (slot) |
| `to` | `tuple_xy` | `—` | Opposite corner (rect) or end endpoint (slot) |
| `p1` | `tuple_xy` | `—` | First construction point for 2/3-point circle or 3-point rect |
| `p2` | `tuple_xy` | `—` | Second construction point for 2/3-point circle or 3-point rect |
| `p3` | `tuple_xy` | `—` | Third point for circumcircle or angled 3-point rect |
| `through` | `tuple_xy` | `—` | Perimeter point for center+through circle |
| `dia` | `mm` | `20mm` | Diameter for circle or circumscribed regular polygon |
| `rad` | `mm` | `10mm` | Radius for circle or circumscribed regular polygon |
| `corner_rad` | `mm` | `4mm` | Corner fillet radius for rect or polygon |
| `corner_chamfer` | `mm` | `2mm` | Uniform corner chamfer size for polygon |
| `fillet` | `mm` | `5mm` | Inline tangent corner fillet radius on start/line contour corners |
| `chamfer` | `mm` | `2mm` | Inline corner chamfer size on start/line contour corners |
| `angle` | `deg` | `0deg` | Rotation angle for rect, slot, or regular polygon |
| `length` | `mm` | `34mm` | Overall length for center-based obround slot |
| `width` | `mm` | `12mm` | Width for obround slot or p1/p2+width angled rect |
| `sides` | `count` | `6` | Number of sides (>=3) for regular n-gon polygon |
| `across_flats` | `mm` | `24mm` | Across-flats wrench size for regular polygon (e.g. hex) |
| `points` | `point_list` | `—` | Explicit vertex list for custom polygon |
| `mirror` | `list` | `—` | Optional symmetry mirror axes ([x], [y], [x, y]) expanding operations on this contour cleanly across symmetry planes |
| `coords` | `enum` | `drawing` | Coordinate frame override when top-level coords { origin: ... } is active ('centered' opts out of drawing-origin shift) |

### `points`

Named list of (x mm, y mm) hole/feature coordinates referenced by `at:` (supports optional `mirror: [x]|[y]|[x, y]` and `coords: centered`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `point` | `tuple_xy` | `(0mm, 0mm)` | Coordinate tuple `(x mm, y mm)` |
| `mirror` | `list` | `—` | Optional symmetry mirror axes ([x], [y], [x, y]) expanding every point across symmetry planes with on-axis deduplication |
| `coords` | `enum` | `drawing` | Coordinate frame override when top-level coords { origin: ... } is active ('centered' opts out of drawing-origin shift) |

### `coords`

Optional top-level drawing-origin coordinate frame shifting all `points` and `contour` declarations into stock-center coordinates

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `origin` | `tuple_xy \| enum` | `(312.5mm, 60mm)` | Drawing origin in part coordinates `(cx, cy)` or `bottom_left` (with `size: (part_x, part_y)`) to subtract from all drawing-space geometry |
| `size` | `tuple_xy` | `—` | Part XY size used with `origin: bottom_left` to auto-compute `(part_x/2, part_y/2)` shift |

### `defaults`

Scoped operation parameter defaults inside a program, setup, or step (`defaults { coolant: flood, tool: ..., speed: ..., feed: ... }`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `coolant` | `enum` | `flood` | Coolant delivery mode during cutting |
| `tool` | `tool_ref` | `—` | Default tool inherited by operations that omit `tool` |
| `speed` | `m/min \| rpm` | `—` | Default spindle speed inherited by operations that omit `speed` |
| `feed` | `mm/min \| mm/rev` | `—` | Default feed rate inherited by operations that omit `feed` |

### `macro`

Reusable non-recursive operation template (`macro name(arg1, arg2) { ... }`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `params` | `ident_list` | `locations, depth` | Macro parameter names |

### `setup`

Physical machine setup (`setup "Title" (axis: +Z) { workholding, datum, safety, step... }`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `title` | `string` | `"Op 1 - Top Side"` | Human-readable setup name |
| `axis` | `enum` | `+Z` | Tool approach axis for milling |

### `work_plane`

3+2 tilted work plane (`work_plane "Face" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -38mm, -24mm)) { ... }`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `tilt_a` | `deg` | `90deg` | A-axis tilt angle in degrees (trunnion_ac) |
| `tilt_b` | `deg` | `0deg` | B-axis tilt angle in degrees (trunnion_bc / head_table_bc) |
| `rotate_c` | `deg` | `0deg` | C-axis rotary index angle in degrees |
| `origin` | `tuple_xyz` | `(0mm, 0mm, 0mm)` | Local work-plane origin in global workpiece coordinates |

### `step`

Logical manufacturing step inside a setup; maps directly to G-code via SourceMap

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `title` | `string` | `"Face top surface"` | Plain-English step title shown in timeline & NC comments |
| `order` | `enum` | `batched` | Optional step header `(order: strict)` freezes step order as an optimizer barrier |

### `workholding`

Chuck, vise, soft jaws, dovetail vise, 5-axis vise, or strap-clamp keep-out geometry

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `type` | `enum` | `vise` | Milling workholding type |
| `chuck` | `enum` | `hard_3jaw` | Lathe chuck type |
| `jaw_face_z` | `mm` | `-95mm` | Lathe chuck jaw front face Z for collision checking |
| `grip_len` | `mm` | `25mm` | Axial chuck jaw grip length on bar stock (lathe) |
| `steady_rest` | `bool` | `false` | Set true when a lathe steady rest supports slender bar stock during turning |
| `tailstock_pre_centered` | `bool` | `false` | Set true if lathe bar stock already has a center hole drilled prior to this setup |
| `jaw_top_z` | `mm` | `-24mm` | Milling vise jaw top Z for collision checking |
| `vise_top_z` | `mm` | `-52mm` | 5-axis vise / dovetail vise top face Z |
| `grip_z` | `mm` | `-52mm` | 5-axis dovetail or jaw grip Z plane |
| `riser_height` | `mm` | `45mm` | 5-axis fixture riser height above trunnion platter |
| `parallels_top_z` | `mm` | `—` | Optional parallels Z level for through-hole clearance warning |
| `risers` | `support_list` | `—` | Setup-wide under-part riser blocks or inset subplates beneath the workpiece (checked for tool breakthrough, clamp-over-air CNC-M23, overhang chatter CNC-M24, and rendered in 3D) |
| `parallels` | `support_list` | `—` | Setup-wide under-part parallel bars beneath the workpiece (supports mirror: [x] \| [y] \| [x, y]) |
| `supports` | `support_list` | `—` | Setup-wide under-part support blocks or machinist screw jacks beneath the workpiece |
| `from_setup` | `count` | `—` | Prior setup index to inherit finished CAD geometry from |
| `workpiece` | `enum` | `parted` | Lathe carried workpiece source on Setup 2+ (`parted`, `remaining_stock`, or `stock`) |
| `pause` | `enum` | `m00` | Inter-setup stop mode for `remaining_stock` chains (`m00` mandatory stop, `m01` optional stop, `none` continuous run) |
| `orient` | `string` | `—` | Canonical part face pointing UP (+Z spindle) for side-face setups (inferred automatically from setup axis if omitted) |
| `flip` | `string` | `—` | Plain-English 6-sided workpiece orientation move relative to from_setup (legacy angle aliases also accepted) |
| `pins` | `pin_list` | `—` | Ground steel dowel pins for dowel_subplate workholding |
| `keep_out` | `clamp_list` | `—` | Active strap-clamp or toe-clamp keep-out zones (supports edge: "+x"\|"-x"\|"+y"\|"-y"\|front\|rear\|left\|right with at/width/bite/overhang, or center/size, optional stud_z_top/stud_offset/stud_dia for protruding clamp studs/nuts, plus mirror: [x], [y], [x, y]) |
| `stages` | `stage_list \| ident` | `—` | Multi-stage in-place workholding stages (2, 3, or N), or `inherit` when `from_setup: N` is set to inherit Setup N's stages (re-evaluating `edge:` clamps against this setup's workpiece bounds; supports stud_z_top/stud_offset/stud_dia on every clamp plus optional per-stage risers/parallels/supports) |
| `clamp_clearance` | `mm` | `2.0mm` | Extra XY radial safety clearance beyond cutter/holder radius around active clamps |
| `blend_overlap` | `mm` | `3.0mm` | XY overlap where split face_mill passes or profile contours rejoin across stages |
| `allow_overlapping_stages` | `bool` | `false` | Allow consecutive stage clamp footprints to overlap (only when locating pins hold datum) |
| `only_stage` | `string` | `—` | Optional single-stage export filter (compile ONLY this stage name or 1-based index) |
| `resume_from_stage` | `string` | `—` | Optional resume-from-stage filter (skip earlier stages and begin at this stage) |

### `datum`

Work coordinate origin (G54/G55) definition for the setup

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `work_offset` | `string` | `"G54"` | Work coordinate offset (G54, G55, G56, ...) |
| `work_offsets` | `string_list` | `—` | Multi-vise / multi-station work offsets (2..=6 distinct offsets: G54..G59 or G54.1 P1..P6) for unified multi-part production |
| `station_order` | `enum` | `by_tool` | Multi-vise execution order: by_tool (default: run each tool across all stations before tool change) or by_station (complete each station before switching) |
| `xy_from_datum` | `string` | `—` | Published datum_tag from an earlier setup used to align XY |
| `part_thickness` | `mm` | `—` | Finished part thickness for two-sided carry-over & breakthrough checks |
| `corner` | `ident` | `—` | Corner G54/G55 datum shorthand on block stock (mill_3axis): sets X0/Y0 to raw stock corner (Op 1) or finished-wall corner (Op 2) |
| `x_zero` | `ident` | `stock_center` | X datum reference: stock_center (default), stock_left/stock_right (raw stock edge), part_left/part_right (finished part wall), datum_bore, or op1_front_face |
| `y_zero` | `ident` | `stock_center` | Y datum reference: stock_center (default), stock_front/stock_rear (raw stock edge), part_front/part_rear (finished part wall), datum_bore, or shaft_centerline |
| `z_zero` | `ident` | `finished_top_face` | Z datum reference |
| `pickup` | `ident` | `edge_finder` | Datum pickup mode: standard edge_finder/probe, or rough_visual for fast eyeballed Op 1 corner setup on generous raw stock |
| `visual_margin` | `mm` | `3.0mm` | Visual corner pickup tolerance margin (mm) when pickup: rough_visual — verified against stock allowance and added to clamp clearance & outer roughing approach |
| `pre_machined` | `bool \| ident \| ident[]` | `—` | Optional setup-local override declaring already-machined faces in local setup axes (true/all, xy/sides, or list: left, right, front, rear, top, bottom) |
| `part_ref` | `ident` | `—` | Single-setup finished-wall contour reference (mill_3axis): resolves part_left/part_right/part_front/part_rear (and corner: ...) to this contour's XY bounds in stock-center space and emits raw-to-finished pickup offsets in the G-code header |

### `safety`

Mandatory safety planes and limits enforced at compile time (can also be declared once at top-level program scope and inherited/overridden per setup)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `retract_z` | `mm` | `30mm` | Positive rapid retract Z plane above part & clamps (mill_3axis) |
| `clearance_z` | `mm` | `2mm` | Approach clearance plane above stock/face |
| `cut_direction` | `enum` | `climb` | Milling cut direction preserved across mirror transforms |
| `safe_index` | `tuple_dia_z` | `(dia 180mm, z 50mm)` | Mandatory lathe turret safe indexing coordinate |
| `max_spindle` | `rpm` | `2500 rpm` | Mandatory G50 spindle RPM clamp when lathe uses CSS (m/min) |
| `clearance_rad` | `mm` | `2mm` | Lathe radial rapid clearance above stock |
| `jaw_margin` | `mm` | `2mm` | Extra axial clearance margin from lathe chuck jaws |
| `tool_order` | `enum` | `batched` | Per-setup tool-change optimization policy (batched vs strict) |
| `optional_stop` | `bool` | `false` | Emit M01 optional stop at safe Z home before each tool change (mill_3axis) |
| `max_drill_tip_z` | `mm` | `—` | Optional hard minimum Z floor enforced on all drill point tips in this setup |
| `datum_pickup` | `enum` | `auto` | Program/setup datum pickup policy when compiling in auto mode (auto uses touch_probe if declared else guided_macro; manual forces M00 checklist; probe requires a touch_probe tool) |

### `apply`

Apply geometric pattern/symmetry transforms (`mirror_x`, `mirror_y`, `rotate`, `grid`, `bolt_circle`, `axial_repeat`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `transform` | `enum` | `mirror_x` | Transform or comma-separated transform list |

### `repeat`

Bounded compile-time loop (`repeat N times as i { ... }`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `count` | `count` | `2` | Number of iterations (capped at 1000) |
| `var` | `ident` | `i` | Optional 0-based loop index variable |

### `for`

Bounded typed range or collection loop (`for z in -2mm..-10mm step -2mm { ... }`, `for pt in holes_A { ... }`, `for d in [1.50mm, 3.05mm] { ... }`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `var` | `ident` | `i` | Loop variable name |
| `start` | `expr` | `0mm` | Start quantity or collection (points name / literal list) |
| `end` | `expr` | `20mm` | End quantity for range loops (same unit as start) |
| `step` | `expr` | `5mm` | Step quantity for range loops (same unit as start) |

### `assert`

Compile-time physical invariant check (`assert <condition> : "message"`)

| Field | Type / Unit | Default | Description |
|---|---|---|---|
| `condition` | `expr` | `wall >= 2mm` | Boolean physical comparison |
| `message` | `string` | `"Minimum wall thickness violated"` | Diagnostic message emitted when assertion fails |

