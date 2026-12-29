//! Agent- and human-friendly CLI introspection, compact receipts, offline topic guides,
//! and diagnostic catalog (`clearnc guide | show | explain | machines | compile --compact`).

use serde::{Deserialize, Serialize};

use crate::schema::build_schema;
use crate::CompileResult;

/// Canonical diagnostic explanation entry for `clearnc explain <CODE|RULE>` and `references/errors.md`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DiagnosticCatalogEntry {
    pub code: &'static str,
    pub family: &'static str,
    pub title: &'static str,
    pub raised_when: &'static str,
    pub canonical_fix: &'static str,
}

pub fn diagnostic_catalog() -> &'static [DiagnosticCatalogEntry] {
    &[
        DiagnosticCatalogEntry {
            code: "CNC-SYN",
            family: "Syntax",
            title: "Parser / Lexer Syntax Error",
            raised_when: "Source violates ClearNC v1 grammar (e.g. missing `clearnc v1` header, `{` around `contour` `rect`/`circle`, `:` inside `params`, `=` inside operation blocks, or bare operations inside `setup` without `step`).",
            canonical_fix: "Follow the diagnostic `Hint:` — use `=` inside `params { x = 10mm }`, `:` inside blocks/ops, inline `rect center: (0mm, 0mm), size: (60mm, 40mm)` inside `contour`, and wrap ops in `step \"Title\" { ... }`.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-U00",
            family: "Schema & Keys",
            title: "Unknown Parameter, Block Key, or Enum Value",
            raised_when: "An unrecognized field name, stock form, workholding type, or enum value was specified.",
            canonical_fix: "Use `clearnc show <op_or_block>` to see exact allowed parameter names and choices, or apply the `Did you mean ...?` suggestion.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-U01",
            family: "Units & Expressions",
            title: "Dimension or Unit Mismatch in Expression",
            raised_when: "Incompatible physical dimensions were combined (e.g. adding `mm` and `deg`, or passing `mm/min` where `mm` length is required).",
            canonical_fix: "Attach explicit physical unit suffixes (`mm`, `deg`, `rpm`, `m/min`, `mm/min`, `mm/rev`, `mm/tooth`, `%`) matching the parameter's dimension.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-U09",
            family: "Flavor",
            title: "Operation Not Valid in Program Flavor",
            raised_when: "A turning operation (e.g. `turn_rough`, `face`) was used in `mill_3axis`, or a milling-only operation was used in `lathe`.",
            canonical_fix: "Match operations to `program.flavor` (`face_mill`/`pocket`/`profile_*` for milling; `face`/`turn_rough`/`bore_rough` for lathe; run `clearnc guide <flavor>`).",
        },
        DiagnosticCatalogEntry {
            code: "CNC-U10",
            family: "Tooling",
            title: "Unknown Tool Type or Tool Substrate Material",
            raised_when: "A `tool` declaration specifies an unrecognized `type:` or `material:`.",
            canonical_fix: "Use canonical tool types (`flat_end_mill`, `ball_end_mill`, `bull_nose_end_mill`, `face_mill`, `chamfer_mill`, `spot_drill`, `twist_drill`, `u_drill`, `rigid_tap`, `reamer`, `bore_head`, `od_turn`, `id_bore`, `touch_probe`) and materials (`carbide`, `coated_carbide`, `hss`, `hss_co`, `indexable_carbide`, `cbn`, `pcd`, `ceramic`).",
        },
        DiagnosticCatalogEntry {
            code: "CNC-U12",
            family: "Conflicting Fields",
            title: "Mutually Exclusive or Conflicting Parameters",
            raised_when: "Conflicting fields were specified together (e.g. both `contour` and `boundary`, or conflicting `depth` and `z_bottom`).",
            canonical_fix: "Keep only one canonical target or depth specification (`boundary: name` on pockets, `z_top` + `z_bottom` or `depth` without conflict).",
        },
        DiagnosticCatalogEntry {
            code: "CNC-U14",
            family: "Required Spec",
            title: "Missing Mandatory Geometry or Thread Specification",
            raised_when: "Required geometric target, depth, profile reference, or tap/thread `spec` (e.g. `\"M8x1.25\"`) is missing.",
            canonical_fix: "Provide explicit geometry (`boundary`/`contour`/`at` + `depth` or `z_bottom`, and `spec: \"M8x1.25\"` on taps/thread mills). Cutting speeds/feeds may be omitted for Intent-Only auto-derivation.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-G01",
            family: "Geometry",
            title: "Degenerate or Incomplete 2D Contour / Profile Geometry",
            raised_when: "A `circle`, `rect`, `slot`, `polygon`, or lathe `profile` has zero size, collinear points, self-intersection, or missing dimensions.",
            canonical_fix: "Provide positive dimensions (`circle center: (0mm, 0mm), dia: 20mm`, `rect center: (0mm, 0mm), size: (60mm, 40mm)`, `slot from: ..., to: ..., width: 12mm`).",
        },
        DiagnosticCatalogEntry {
            code: "CNC-T12",
            family: "Tool Setup",
            title: "Invalid Tool Referencing Flag or Station/Offset Conflict",
            raised_when: "`referenced:` is non-boolean or two tools claim conflicting turret/ATC stations or H/D offsets.",
            canonical_fix: "Assign unique `pocket:` / `station:` numbers per tool and boolean `referenced: true | false`.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-M01",
            family: "Milling Safety",
            title: "Non-Center-Cutting Plunge into Solid Stock",
            raised_when: "A non-center-cutting tool (or indexable cutter without helical/open-air entry) plunges axially into uncut material.",
            canonical_fix: "Set `center_cutting: true` on solid endmills, use `entry: helix(...)` / `entry: ramp(...)`, or enter from an open stock edge.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-M03",
            family: "Holemaking Safety",
            title: "Tap / Ream Pilot Hole Missing or Insufficient Blind Clearance",
            raised_when: "A `tap` or `ream` runs without a preceding pilot `drill`, or blind tap thread depth + lead threads exceeds cylindrical pilot depth above the drill point cone.",
            canonical_fix: "Drill the pilot hole deeper (typically `tap_depth + 2.5 * pitch + 0.3 * drill_dia`) or set `through: true` for through-holes.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-M05",
            family: "Milling Safety",
            title: "Tool Reach / Flute Length Exceeded",
            raised_when: "Cut depth exceeds `tool.reach` (holder rub/crash) or single-pass axial engagement exceeds `tool.flute_len`.",
            canonical_fix: "Increase tool `reach:` / `flute_len:`, use a relieved-neck tool (`neck_dia:`), or reduce `step_down:`.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-M06",
            family: "Workholding Safety",
            title: "Vise Jaw / Parallel / Fixture Keep-Out Violation",
            raised_when: "A milling operation cuts at or below `jaw_top_z` / `parallels_top_z` or enters an active strap-clamp keep-out box.",
            canonical_fix: "Raise the part in the vise (`jaw_top_z`), add `leave_floor` clearance, or split into `workholding { stages: [stage(...)] }`.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-M08",
            family: "Tool Compatibility",
            title: "Incompatible Tool Type for Operation",
            raised_when: "The selected tool's `type:` cannot perform the requested operation (e.g. `twist_drill` used in `pocket`).",
            canonical_fix: "Select a compatible tool (`flat_end_mill` / `bull_nose_end_mill` for pockets/profiles, `twist_drill` / `u_drill` for `drill`, `rigid_tap` for `tap`).",
        },
        DiagnosticCatalogEntry {
            code: "CNC-M10",
            family: "Milling Geometry",
            title: "Cutter Too Large for Pocket, Slot, or Island Gap",
            raised_when: "Tool diameter + `2 * leave_wall` exceeds the pocket width, corner throat, or gap between pocket wall and island.",
            canonical_fix: "Use a smaller diameter endmill or multi-tool rough+rest sequence (`tools: [rough_12, finish_6]`).",
        },
        DiagnosticCatalogEntry {
            code: "CNC-M11",
            family: "Holemaking Safety",
            title: "Blind Tap Bottoms into Pilot Drill Point Cone",
            raised_when: "Full-thread depth + lead threads reaches into the 118°/140° conical tip of the pilot hole.",
            canonical_fix: "Increase pilot `drill` `depth:` by at least the cone height + 2.5 pitches, or mark `through: true`.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-L09",
            family: "Lathe Coordinates",
            title: "Missing Explicit `dia` Prefix in Lathe Profile or `safe_index`",
            raised_when: "A lathe `profile` segment or `safe_index` specifies radial X without the `dia` prefix (preventing radius/diameter confusion).",
            canonical_fix: "Write `dia 40mm, z 0mm` in `profile` segments and `safe_index: (dia 160mm, z 50mm)` in lathe `safety`.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-L15",
            family: "Lathe Geometry",
            title: "Turning Insert Approach / Back-Edge Relief Gouge",
            raised_when: "Insert lead angle (`approach`) or back clearance cannot reach a steep shoulder or undercut recess without rubbing/gouging.",
            canonical_fix: "Switch from a 95° CNMG roughing insert to a 93°/55° DNMG or 35° VNMG profiling tool with adequate relief.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-5X04",
            family: "5-Axis & Stock",
            title: "Invalid 5-Axis Work Plane, Stock Envelope, or Rotary Limit",
            raised_when: "3+2 / 5-axis tilt exceeds machine rotary limits (`a_limits`/`b_limits`/`c_limits`) or specialized stock (`tube`, `cylinder`, `dovetail_block`) has invalid dimensions.",
            canonical_fix: "Check `clearnc show <machine_id>` for rotary axis limits and ensure positive stock dimensions (`0 <= id < od`).",
        },
        DiagnosticCatalogEntry {
            code: "CNC-SIM01",
            family: "3D Simulation",
            title: "Rapid Traverse (`G00`) Crash into Uncut Stock",
            raised_when: "3D/2.5D simulation detected a rapid move intersecting remaining workpiece stock.",
            canonical_fix: "Increase `retract_z` / `clearance_z`, clear overlying stock first, or check datum `z_zero` alignment.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-SIM02",
            family: "3D Simulation",
            title: "Workholding / Chuck / Vise / Clamp Collision",
            raised_when: "Cutter, shank, or holder collided with chuck jaws, vise jaws, parallels, risers, or strap clamps during simulation.",
            canonical_fix: "Adjust `jaw_face_z` / `jaw_top_z`, move strap clamps, or shorten cut depth.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-SIM03",
            family: "3D Simulation",
            title: "Non-Cutting Shank or Tool Holder Collision with Stock",
            raised_when: "Tool shank or holder rubbed/crashed against a tall workpiece wall.",
            canonical_fix: "Use a longer `reach:` / `flute_len:` or relieved-neck tool (`neck_dia:` < `dia:`).",
        },
        DiagnosticCatalogEntry {
            code: "CNC-SIM06",
            family: "Workholding Audit",
            title: "Insufficient Vise Jaw or Chuck Solid Grip Contact",
            raised_when: "Machining removes too much of the clamped wall, leaving unsafe jaw contact area.",
            canonical_fix: "Increase `grip_z` / `grip_len` or machine the grip band in a subsequent flipped setup.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-GC06",
            family: "G-Code Verification",
            title: "Post-Processed G-Code Finished-Part Gouge",
            raised_when: "Independent replay of emitted `.nc` G-code encroached past a declared finished wall, island, or floor.",
            canonical_fix: "Check cutter radius compensation (`comp_mode`), lead-in arc radius, and pocket/contour allowances.",
        },
        DiagnosticCatalogEntry {
            code: "CNC-GC12",
            family: "Controller Compliance",
            title: "Controller Dialect Lexical / Framing / Line-Length Violation",
            raised_when: "Emitted or external G-code violates target controller comment style, line length, or prohibited characters.",
            canonical_fix: "Compile with the exact target `--controller <id>` so ClearNC's controller sanitizer formats comments and headers natively.",
        },
    ]
}

pub fn explain_diagnostic(query: &str, as_json: bool) -> Result<String, String> {
    let q = query.trim().to_ascii_uppercase();
    let cat = diagnostic_catalog();
    if q == "LIST" || q == "ALL" {
        if as_json {
            return serde_json::to_string_pretty(cat).map_err(|e| e.to_string());
        }
        let mut out = String::from("ClearNC Diagnostic Code Catalog:\n");
        for e in cat {
            out.push_str(&format!("  {:<10} [{}] {}\n", e.code, e.family, e.title));
        }
        return Ok(out);
    }
    if let Some(hit) = cat.iter().find(|e| e.code.eq_ignore_ascii_case(&q)) {
        if as_json {
            return serde_json::to_string_pretty(hit).map_err(|e| e.to_string());
        }
        return Ok(format!(
            "{} — {} ({})\n\nRaised when:\n  {}\n\nCanonical fix:\n  {}\n",
            hit.code, hit.title, hit.family, hit.raised_when, hit.canonical_fix
        ));
    }
    // Prefix family fallback (e.g. CNC-M19 -> CNC-M* family)
    let prefix_matches: Vec<&DiagnosticCatalogEntry> = cat
        .iter()
        .filter(|e| {
            let fam_prefix = q.trim_end_matches(|c: char| c.is_ascii_digit());
            !fam_prefix.is_empty() && fam_prefix != "CNC-" && e.code.starts_with(fam_prefix)
        })
        .collect();
    if !prefix_matches.is_empty() {
        let mut msg = format!(
            "No exact entry for '{query}', showing related `{}` family codes:\n",
            prefix_matches[0].family
        );
        for e in prefix_matches {
            msg.push_str(&format!("  {}: {} — {}\n", e.code, e.title, e.canonical_fix));
        }
        return Ok(msg);
    }
    Err(format!(
        "Unknown diagnostic code '{query}'. Run `clearnc explain list` to list documented code families."
    ))
}

pub fn render_guide(topic_opt: Option<&str>) -> Result<String, String> {
    let topic = topic_opt.unwrap_or("list").trim().to_ascii_lowercase();
    match topic.as_str() {
        "list" | "" => Ok(
            "ClearNC Offline Guides (`clearnc guide <topic>`):\n\
             \x20 quickstart   Canonical program layout, inner loop (`check` -> `compile` -> `certify`), and Write-This/Not-That rules\n\
             \x20 mill3        3-axis milling (`stock`, `contour`, `workholding`, `datum`, `pocket`, `profile_*`, holes)\n\
             \x20 lathe        2-axis turning (`round_bar`, `profile (side: od|id)` with `dia`, rough/finish/groove/thread/part_off)\n\
             \x20 mill5        3+2 indexed `work_plane` and simultaneous `sampled_5axis` (`rtcp: true`)\n\
             \x20 millturn     Mill-turn dual-spindle (`main_chuck`, turning + live-tool `work_plane` + `part_transfer`)\n\
             \x20 contours     All canonical 2D `contour` constructors (`rect`, `circle`, `slot`, `polygon`, `start/line/arc`)\n\
             \x20 intent-only  Omitting speeds/feeds/stepdowns safely & multi-tool `tools: [rough, finish]` / `tools: auto`\n"
                .into(),
        ),
        "quickstart" => Ok(
            "# ClearNC Quickstart & Canonical Rules\n\n\
             Agent inner loop:\n\
             \x20 1. Fast check (~15-40ms): `clearnc check part.cnc --controller mitsubishi_m80 --json`\n\
             \x20 2. Compact compile:       `clearnc compile part.cnc --controller mitsubishi_m80 --compact --json`\n\
             \x20 3. Formal safety gate:    `clearnc certify part.cnc --controller mitsubishi_m80 --json`\n\n\
             Write this (Canonical)                         | Not this\n\
             -----------------------------------------------|------------------------------------------\n\
             `clearnc v1` on line 1                         | missing version header\n\
             `params { width = 80mm }` (`=`)                | `params { width: 80mm }` (`:`)\n\
             `pocket { boundary: cav, depth: 10mm }` (`:`)  | `pocket { boundary = cav }` (`=`)\n\
             `contour c { rect center: (0mm,0mm), size: (60mm,40mm) }` | `rect { ... }` or `rect(...)` or `width:`/`height:`\n\
             `profile od (side: od) { start dia 40mm, z 0mm }` | `start 40mm, z 0mm` (missing `dia`)\n\
             `step \"Rough\" { pocket { ... } }`              | bare `pocket { ... }` directly inside `setup`\n\
             `material: hss_co` or `coated_carbide`         | `hss_cobalt`\n\
             `sampled_5axis { rtcp: true, moves: [...] }`   | `swarf` or `tool_axis`\n"
                .into(),
        ),
        "mill3" => Ok(
            "# 3-Axis Milling (`flavor: mill_3axis`)\n\n\
             clearnc v1\n\
             program \"Bracket_Op1\" {\n\
             \x20 flavor: mill_3axis\n\
             \x20 units: metric\n\
             \x20 material: \"AL6061-T6\" (95 HB)\n\
             }\n\
             stock { form: block, size: (100mm, 80mm, 25mm) }\n\
             tools {\n\
             \x20 tool em10 { pocket: 1, type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 28mm, reach: 35mm, shank_dia: 10mm, holder_dia: 32mm, center_cutting: true, material: coated_carbide }\n\
             }\n\
             contour cav { rect center: (0mm, 0mm), size: (60mm, 44mm), corner_rad: 6mm }\n\
             setup \"Op 1\" (axis: +Z) {\n\
             \x20 workholding { type: vise, jaw_top_z: -18mm }\n\
             \x20 datum { work_offset: \"G54\", x_zero: stock_center, y_zero: stock_center, z_zero: stock_top }\n\
             \x20 safety { retract_z: 30mm, clearance_z: 2.0mm, cut_direction: climb }\n\
             \x20 defaults { coolant: flood }\n\
             \x20 step \"Rough & finish pocket\" {\n\
             \x20   pocket         { tool: em10, boundary: cav, z_top: 0mm, z_bottom: -10mm, leave_wall: 0.2mm }\n\
             \x20   profile_inside { tool: em10, contour:  cav, z_top: 0mm, z_bottom: -10mm, comp_mode: wear }\n\
             \x20 }\n\
             }\n"
                .into(),
        ),
        "lathe" => Ok(
            "# 2-Axis Turning (`flavor: lathe`)\n\n\
             clearnc v1\n\
             program \"Shaft_Op1\" {\n\
             \x20 flavor: lathe\n\
             \x20 units: metric\n\
             \x20 material: \"4140\" (220 HB)\n\
             }\n\
             stock { form: round_bar, dia: 50mm, stick_out: 85mm }\n\
             tools {\n\
             \x20 tool t_rough  { station: 1, type: od_turn, hand: right, insert: \"CNMG120408\", nose_rad: 0.8mm, approach: 95deg, material: coated_carbide }\n\
             \x20 tool t_finish { station: 2, type: od_turn, hand: right, insert: \"DNMG150604\", nose_rad: 0.4mm, approach: 93deg, material: coated_carbide }\n\
             }\n\
             profile shaft_od (side: od) {\n\
             \x20 start dia 24mm, z 0mm, chamfer: 1.0mm\n\
             \x20 line  dia 24mm, z -30mm, fillet: 2.0mm\n\
             \x20 line  dia 46mm, z -30mm\n\
             \x20 line  dia 46mm, z -65mm\n\
             }\n\
             setup \"Op 1\" {\n\
             \x20 workholding { chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -80mm }\n\
             \x20 datum { z_zero: finished_front_face }\n\
             \x20 safety { safe_index: (dia 160mm, z 40mm), clearance_z: 2mm, max_spindle: 3200 rpm }\n\
             \x20 step \"Face & Turn OD\" {\n\
             \x20   face        { tool: t_rough, from_z: 1.0mm, to_z: 0mm }\n\
             \x20   turn_rough  { tool: t_rough, profile: shaft_od, leave_dia: 0.4mm, leave_z: 0.1mm }\n\
             \x20   turn_finish { tool: t_finish, profile: shaft_od }\n\
             \x20 }\n\
             }\n"
                .into(),
        ),
        "mill5" => Ok(
            "# 5-Axis Milling (`flavor: mill_5axis`)\n\
             - 3+2 indexed planes inside `setup`: `work_plane \"Side\" (tilt_a: -90deg, rot_c: 0deg, origin: (0mm, -40mm, -15mm)) { pocket { ... } }`\n\
             - Simultaneous 5-axis inside `step`: `sampled_5axis { tool: ball8, rtcp: true, feed_mode: inverse_time, moves: [rapid(pos: ..., axis: ...), line(pos: ..., axis: ..., feed: ...)] }`\n\
             - Check rotary travel & dialect support via `clearnc machines --flavor mill_5axis`.\n"
                .into(),
        ),
        "millturn" => Ok(
            "# Mill-Turn (`flavor: mill_turn`)\n\
             - Workholding uses `main_chuck: hard_3jaw, grip_len: 25mm, jaw_face_z: -80mm` (and optional `sub_spindle: true, sub_jaw_face_z: ...`).\n\
             - Combines turning ops (`face`, `turn_rough`, `turn_finish`, `groove`, `thread`), centerline holes (`spot_drill`, `drill`, `tap`), tilted/radial B-axis `work_plane` milling, `part_transfer`, and `back_face`.\n"
                .into(),
        ),
        "contours" => Ok(
            "# Canonical 2D `contour` Constructors\n\
             - Rectangle:       `contour r { rect center: (0mm, 0mm), size: (80mm, 50mm), corner_rad: 6mm }`\n\
             \x20                  (also supports `from: (-40mm, -25mm), to: (40mm, 25mm)` or `angle: 30deg`)\n\
             - Circle:          `contour c { circle center: (0mm, 0mm), dia: 32mm }` (or `rad: 16mm`)\n\
             - Obround Slot:    `contour s { slot from: (-20mm, 0mm), to: (20mm, 0mm), width: 14mm }`\n\
             - Polygon:         `contour p { polygon points: [(-30mm, -20mm), (30mm, -20mm), (0mm, 25mm)], corner_rad: 3mm }`\n\
             - Regular Polygon: `contour hex { polygon sides: 6, center: (0mm, 0mm), across_flats: 24mm }`\n\
             - Path (Line/Arc): `contour l { start (0mm, 0mm)  line (50mm, 0mm), fillet: 4mm  arc (50mm, 30mm), rad: 15mm ccw  line (0mm, 0mm) }`\n"
                .into(),
        ),
        "intent-only" => Ok(
            "# Intent-Only Auto-Parameters & Multi-Tool Planning\n\
             - You may OMIT `speed`, `feed`, `step_down`, `step_over`, `doc`, `peck`, and `lead_in`: ClearNC's physics engine derives material- and tool-safe cutting parameters automatically from `program.material`, tool substrate/geometry, and machine spindle power/torque!\n\
             - Multi-tool rough + rest-rough + finish in one op: `pocket { tools: [rough_12, finish_6], optimize: balanced, boundary: cav, z_top: 0mm, z_bottom: -15mm }` (or `tools: auto`).\n\
             - Inspect derived parameters via `clearnc check part.cnc --controller mitsubishi_m80 --json` (`auto_derived_ops`).\n"
                .into(),
        ),
        other => Err(format!(
            "Unknown guide topic '{other}'. Run `clearnc guide list` to see available topics."
        )),
    }
}

pub fn show_symbol(target: &str, as_json: bool) -> Result<String, String> {
    let q = target.trim();
    let schema = build_schema();

    // 1. Operations (may exist across multiple flavors, e.g. `drill` in mill_3axis & lathe)
    let ops: Vec<_> = schema
        .operations
        .iter()
        .filter(|o| o.name.eq_ignore_ascii_case(q))
        .collect();
    if !ops.is_empty() {
        if as_json {
            return serde_json::to_string_pretty(&ops).map_err(|e| e.to_string());
        }
        let mut out = String::new();
        for o in ops {
            out.push_str(&format!(
                "Operation `{}` (flavor: {}, category: {})\n  {}\n  Parameters:\n",
                o.name, o.flavor, o.category, o.summary
            ));
            for p in &o.params {
                let req = if p.required { "required" } else { "optional" };
                let def = p
                    .default_value
                    .as_deref()
                    .map(|d| format!(", default: {d}"))
                    .unwrap_or_default();
                let choices = if p.choices.is_empty() {
                    String::new()
                } else {
                    format!(" [choices: {}]", p.choices.join(" | "))
                };
                out.push_str(&format!(
                    "    {:<18} {:<12} ({req}{def}) — {}{choices}\n",
                    p.name, p.unit_type, p.description
                ));
            }
            out.push('\n');
        }
        return Ok(out);
    }

    // 2. Structural blocks (`stock`, `workholding`, `datum`, `safety`, `tools`, `program`, etc.)
    if let Some(b) = schema.blocks.iter().find(|b| b.name.eq_ignore_ascii_case(q)) {
        if as_json {
            return serde_json::to_string_pretty(b).map_err(|e| e.to_string());
        }
        let mut out = format!("Block `{}` — {}\n  Parameters:\n", b.name, b.summary);
        for p in &b.params {
            let choices = if p.choices.is_empty() {
                String::new()
            } else {
                format!(" [choices: {}]", p.choices.join(" | "))
            };
            out.push_str(&format!(
                "    {:<18} {:<12} — {}{choices}\n",
                p.name, p.unit_type, p.description
            ));
        }
        return Ok(out);
    }

    // 3. Machine profiles (`mitsubishi_m80`, `haas_vf2ss`, etc.)
    if let Some(m) = schema.machines.iter().find(|m| m.id.eq_ignore_ascii_case(q)) {
        if as_json {
            return serde_json::to_string_pretty(m).map_err(|e| e.to_string());
        }
        return Ok(format!(
            "Machine `{}` — {} {} ({})\n  Flavor: {} | Dialect: {} ({}) | Ext: {}\n  Max RPM: {} | Envelope: {:.0} x {:.0} x {:.0} mm | Taper: {} | Summary: {}\n",
            m.id,
            m.manufacturer,
            m.model,
            m.controller_display,
            m.flavor,
            m.dialect.as_str(),
            m.dialect.display_name(),
            m.file_extension,
            m.kinematics.max_spindle_rpm,
            m.kinematics.x_travel_mm,
            m.kinematics.y_travel_mm,
            m.kinematics.z_travel_mm,
            m.kinematics.taper,
            m.summary
        ));
    }

    Err(format!(
        "Unknown symbol '{q}'. Pass an operation name (e.g. `pocket`), block name (e.g. `workholding`), or machine ID (e.g. `mitsubishi_m80`)."
    ))
}

pub fn list_machines(
    flavor_opt: Option<&str>,
    dialect_opt: Option<&str>,
    as_json: bool,
) -> String {
    let schema = build_schema();
    let filtered: Vec<_> = schema
        .machines
        .iter()
        .filter(|m| {
            flavor_opt.is_none_or(|f| m.flavor.eq_ignore_ascii_case(f))
                && dialect_opt.is_none_or(|d| m.dialect.as_str().eq_ignore_ascii_case(d))
        })
        .collect();
    if as_json {
        return serde_json::to_string_pretty(&filtered).unwrap_or_else(|_| "[]".into());
    }
    let mut out = format!("ClearNC Built-In Machines ({} matched):\n", filtered.len());
    for m in filtered {
        out.push_str(&format!(
            "  {:<30} {:<12} {:<16} max {:>5} rpm  ({} {})\n",
            m.id,
            m.flavor,
            m.dialect.as_str(),
            m.kinematics.max_spindle_rpm,
            m.manufacturer,
            m.model
        ));
    }
    out
}

/// Build an LLM-friendly compact JSON receipt (~5-15 KB) from a full `CompileResult`,
/// omitting multi-megabyte raw `motion_plan` moves, `simulation` segments/heightfields,
/// and `gcode_verification.gcode_simulation`.
pub fn compact_compile_json(res: &CompileResult) -> serde_json::Value {
    let sim_summary = res.simulation.as_ref().map(|s| {
        serde_json::json!({
            "ok": s.ok,
            "flavor": s.flavor,
            "collision_count": s.collision_count,
            "collisions": s.collisions,
            "setup_count": s.setups.len(),
        })
    });
    let gv_summary = res.gcode_verification.as_ref().map(|gv| {
        serde_json::json!({
            "ok": gv.ok,
            "controller": gv.controller,
            "programs_checked": gv.programs_checked,
            "total_replayed_moves": gv.total_replayed_moves,
            "max_deviation_mm": gv.max_deviation_mm,
            "sim_collisions_total": gv.sim_collisions_total,
            "error_count": gv.error_count,
            "warning_count": gv.warning_count,
            "issues": gv.issues,
            "gouges": gv.gouges,
        })
    });
    serde_json::json!({
        "ok": res.ok,
        "program_name": res.program_name,
        "flavor": res.flavor,
        "controller": res.controller,
        "estimated_cycle_seconds": res.estimated_cycle_seconds,
        "validation": res.validation,
        "optimization": res.optimization,
        "simulation_summary": sim_summary,
        "gcode_verification": gv_summary,
        "auto_derived_ops": res.auto_derived_ops,
        "multi_tool_plans": res.multi_tool_plans,
        "process_health": res.process_health,
        "source_map": res.source_map,
        "setup_card": res.setup_card,
        "gcode": res.gcode,
        "tool_setup_gcode": res.tool_setup_gcode,
    })
}

/// Render the compact `<!-- BEGIN GENERATED: clearnc-ops -->` Markdown block embedded inside `skills/clearnc/SKILL.md`.
pub fn generate_skill_ops_block() -> String {
    let schema = build_schema();
    let mut out = String::from("<!-- BEGIN GENERATED: clearnc-ops -->\n");
    out.push_str("**Units:** `");
    out.push_str(&schema.units.join("`, `"));
    out.push_str("`  \n");

    out.push_str("**Blocks:** `");
    let block_names: Vec<&str> = schema.blocks.iter().map(|b| b.name.as_str()).collect();
    out.push_str(&block_names.join("`, `"));
    out.push_str("`\n\n");

    for flavor in ["mill_3axis", "lathe", "mill_5axis", "mill_turn"] {
        let mut items = Vec::new();
        for o in schema.operations.iter().filter(|o| o.flavor == flavor) {
            let req_params: Vec<&str> = o
                .params
                .iter()
                .filter(|p| p.required)
                .map(|p| p.name.as_str())
                .collect();
            if req_params.is_empty() {
                items.push(format!("`{}`", o.name));
            } else {
                items.push(format!("`{}({})`", o.name, req_params.join(", ")));
            }
        }
        out.push_str(&format!("- **`{flavor}`**: {}\n", items.join(" · ")));
    }
    out.push_str(
        "\n*(Run `clearnc show <op_or_block>` or see `references/operations.md` for all optional parameters & defaults.)*\n",
    );
    out.push_str("<!-- END GENERATED: clearnc-ops -->");
    out
}

/// Render `skills/clearnc/references/operations.md` directly from `schema::build_schema()`.
pub fn generate_operations_reference_md() -> String {
    let schema = build_schema();
    let mut out = String::from(
        "# ClearNC v1 Complete Operation & Block Reference\n\n\
         > Auto-generated from `src/schema.rs` (`build_schema()`). Do not hand-edit — run `cargo test --test skill_and_docs_drift`.\n\n",
    );
    for flavor in ["mill_3axis", "lathe", "mill_5axis", "mill_turn"] {
        out.push_str(&format!("## Flavor: `{flavor}`\n\n"));
        for o in schema.operations.iter().filter(|o| o.flavor == flavor) {
            out.push_str(&format!("### `{}` ({})\n\n{}\n\n", o.name, o.category, o.summary));
            out.push_str("| Parameter | Type / Unit | Required | Default | Description |\n");
            out.push_str("|---|---|---|---|---|\n");
            for p in &o.params {
                let req = if p.required { "yes" } else { "no" };
                let def = p.default_value.as_deref().unwrap_or("—");
                let choices = if p.choices.is_empty() {
                    String::new()
                } else {
                    format!(" *(choices: `{}`)*", p.choices.join("`, `"))
                };
                out.push_str(&format!(
                    "| `{}` | `{}` | {} | `{}` | {}{} |\n",
                    p.name,
                    p.unit_type.replace('|', "\\|"),
                    req,
                    def.replace('|', "\\|"),
                    p.description.replace('|', "\\|"),
                    choices.replace('|', "\\|")
                ));
            }
            out.push('\n');
        }
    }
    out.push_str("## Top-Level & Setup Blocks\n\n");
    for b in &schema.blocks {
        out.push_str(&format!("### `{}`\n\n{}\n\n", b.name, b.summary));
        out.push_str("| Field | Type / Unit | Default | Description |\n");
        out.push_str("|---|---|---|---|\n");
        for p in &b.params {
            let def = p.default_value.as_deref().unwrap_or("—");
            out.push_str(&format!(
                "| `{}` | `{}` | `{}` | {} |\n",
                p.name,
                p.unit_type.replace('|', "\\|"),
                def.replace('|', "\\|"),
                p.description.replace('|', "\\|")
            ));
        }
        out.push('\n');
    }
    out
}

/// Render `skills/clearnc/references/errors.md` directly from `diagnostic_catalog()`.
pub fn generate_errors_reference_md() -> String {
    let mut out = String::from(
        "# ClearNC Diagnostic Catalog & Canonical Fixes\n\n\
         > Auto-generated from `src/agent_cli.rs` (`diagnostic_catalog()`). Query any code offline via `clearnc explain <CODE>`.\n\n\
         | Code | Family | Title | Raised When | Canonical Fix |\n\
         |---|---|---|---|---|\n",
    );
    for e in diagnostic_catalog() {
        out.push_str(&format!(
            "| `{}` | {} | **{}** | {} | {} |\n",
            e.code,
            e.family,
            e.title,
            e.raised_when.replace('|', "\\|"),
            e.canonical_fix.replace('|', "\\|")
        ));
    }
    out
}

/// Render `web/llms-full.txt` combining `skills/clearnc/SKILL.md` + `traps.md` + `errors.md` + `operations.md` + `machines.md`.
pub fn generate_llms_full_txt(skill_md: &str, traps_md: &str) -> String {
    // Strip YAML frontmatter from SKILL.md for clean standalone Markdown consumption
    let body = if let Some(rest) = skill_md.strip_prefix("---\n") {
        rest.split_once("\n---\n")
            .map(|(_, after)| after.trim_start())
            .unwrap_or(skill_md)
    } else if let Some(rest) = skill_md.strip_prefix("---\r\n") {
        rest.split_once("\r\n---\r\n")
            .map(|(_, after)| after.trim_start())
            .unwrap_or(skill_md)
    } else {
        skill_md
    };
    format!(
        "{}\n\n---\n\n{}\n\n---\n\n{}\n\n---\n\n{}\n\n---\n\n{}",
        body.trim_end(),
        traps_md.trim_end(),
        generate_errors_reference_md().trim_end(),
        generate_operations_reference_md().trim_end(),
        generate_machines_reference_md().trim_end(),
    )
}

/// Render `skills/clearnc/references/machines.md` directly from `schema::build_schema().machines`.
pub fn generate_machines_reference_md() -> String {
    let schema = build_schema();
    let mut out = String::from(
        "# ClearNC Built-In Machine & Controller Profiles\n\n\
         > Auto-generated from `src/machines/`. Query live via `clearnc machines --flavor <flavor>` or `clearnc show <machine_id>`.\n\n\
         | Machine ID | Flavor | Dialect | OEM & Model | Max RPM | Envelope (X×Y×Z mm) | Ext |\n\
         |---|---|---|---|---:|---|---|\n",
    );
    for m in &schema.machines {
        out.push_str(&format!(
            "| `{}` | `{}` | `{}` | {} {} | {} | {:.0}×{:.0}×{:.0} | `{}` |\n",
            m.id,
            m.flavor,
            m.dialect.as_str(),
            m.manufacturer,
            m.model,
            m.kinematics.max_spindle_rpm,
            m.kinematics.x_travel_mm,
            m.kinematics.y_travel_mm,
            m.kinematics.z_travel_mm,
            m.file_extension
        ));
    }
    out
}
