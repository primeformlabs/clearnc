//! Canonical ClearNC v1 Operation, Block, Controller, Unit & Transform Schema Registry.
//! Single source of truth for the ClearNC Web Studio editor (syntax highlighting,
//! context-aware autocomplete, and interactive Tab-stop parameter autofill).

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

pub const LATHE_OP_NAMES: &[&str] = &[
    "face",
    "turn_rough",
    "turn_finish",
    "bore_rough",
    "bore_finish",
    "groove",
    "thread",
    "center_drill",
    "drill",
    "ream",
    "tap",
    "corner_break",
    "part_off",
    "tailstock",
    "dwell",
    "raw_toolpath",
];

pub const MILL3_OP_NAMES: &[&str] = &[
    "face_mill",
    "level_rough",
    "pocket",
    "rest_pocket",
    "profile_outside",
    "profile_inside",
    "slot",
    "spot_drill",
    "drill",
    "countersink",
    "ream",
    "bore",
    "tap",
    "thread_mill",
    "edge_break",
    "surface_finish",
    "sampled_surface",
    "raw_toolpath",
    "dwell",
    "clamp_swap",
    "datum_pickup",
    "reclamp",
    "locate_datum",
    "probe_adjust",
];

pub const BLOCK_NAMES: &[&str] = &[
    "program",
    "params",
    "coords",
    "defaults",
    "machine",
    "stock",
    "tools",
    "profile",
    "contour",
    "points",
    "macro",
    "setup",
    "work_plane",
    "step",
    "workholding",
    "datum",
    "safety",
    "apply",
    "repeat",
    "for",
    "assert",
];

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ParamSchema {
    pub name: String,
    pub unit_type: String,
    pub required: bool,
    pub default_value: Option<String>,
    pub placeholder: String,
    pub description: String,
    pub choices: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct OperationSchema {
    pub name: String,
    pub flavor: String,
    pub category: String,
    pub summary: String,
    pub params: Vec<ParamSchema>,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct ControllerSchema {
    pub id: String,
    pub name: String,
    pub default: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq, Eq)]
pub struct TransformSchema {
    pub name: String,
    pub summary: String,
    pub snippet: String,
}

#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct ClearncSchema {
    pub spec_version: String,
    pub engine_version: String,
    pub flavors: Vec<String>,
    pub controllers: BTreeMap<String, Vec<ControllerSchema>>,
    pub machines: Vec<crate::machines::MachineProfile>,
    pub units: Vec<String>,
    pub transforms: Vec<TransformSchema>,
    pub operations: Vec<OperationSchema>,
    pub blocks: Vec<OperationSchema>,
}

fn p(
    name: &str,
    unit_type: &str,
    required: bool,
    default_value: Option<&str>,
    placeholder: &str,
    description: &str,
    choices: &[&str],
) -> ParamSchema {
    ParamSchema {
        name: name.to_string(),
        unit_type: unit_type.to_string(),
        required,
        default_value: default_value.map(str::to_string),
        placeholder: placeholder.to_string(),
        description: description.to_string(),
        choices: choices.iter().map(|s| (*s).to_string()).collect(),
    }
}

fn p_coolant() -> ParamSchema {
    p(
        "coolant",
        "enum",
        false,
        Some("flood"),
        "flood",
        "Coolant delivery mode during cutting",
        &["flood", "through_spindle", "mist", "air", "off"],
    )
}

fn op(
    name: &str,
    flavor: &str,
    category: &str,
    summary: &str,
    params: Vec<ParamSchema>,
) -> OperationSchema {
    OperationSchema {
        name: name.to_string(),
        flavor: flavor.to_string(),
        category: category.to_string(),
        summary: summary.to_string(),
        params,
    }
}

pub fn build_schema() -> ClearncSchema {
    let machines = crate::machines::builtin_machines();
    let mut controllers: BTreeMap<String, Vec<ControllerSchema>> = BTreeMap::new();
    for m in &machines {
        controllers.entry(m.flavor.clone()).or_default().push(ControllerSchema {
            id: m.id.clone(),
            name: m.name.clone(),
            default: m.default,
        });
    }

    let units = vec![
        "mm",
        "dia",
        "rad",
        "deg",
        "m/min",
        "rpm",
        "mm/rev",
        "mm/min",
        "mm/tooth",
        "%",
    ]
    .into_iter()
    .map(str::to_string)
    .collect();

    let transforms = vec![
        TransformSchema {
            name: "mirror_x".into(),
            summary: "Mirror enclosed operations across the X=0 plane (auto-preserves climb milling)".into(),
            snippet: "mirror_x".into(),
        },
        TransformSchema {
            name: "mirror_y".into(),
            summary: "Mirror enclosed operations across the Y=0 plane (auto-preserves climb milling)".into(),
            snippet: "mirror_y".into(),
        },
        TransformSchema {
            name: "rotate".into(),
            summary: "Rotate enclosed operations by an angle around a pivot point".into(),
            snippet: "rotate(angle: 90deg, around: (0mm, 0mm))".into(),
        },
        TransformSchema {
            name: "grid".into(),
            summary: "Repeat enclosed operations across an NX by NY rectangular grid".into(),
            snippet: "grid(origin: (-40mm, -25mm), nx: 2, ny: 2, dx: 80mm, dy: 50mm)".into(),
        },
        TransformSchema {
            name: "bolt_circle".into(),
            summary: "Distribute enclosed operations evenly around a bolt circle".into(),
            snippet: "bolt_circle(center: (0mm, 0mm), dia: 40mm, count: 4, start_angle: 45deg)".into(),
        },
        TransformSchema {
            name: "axial_repeat".into(),
            summary: "Repeat lathe operations along the Z axis with a fixed pitch".into(),
            snippet: "axial_repeat(count: 2, pitch_z: -12mm)".into(),
        },
    ];

    let operations = vec![
        // ==================== LATHE OPERATIONS (13) ====================
        op(
            "face",
            "lathe",
            "turning",
            "Face raw bar end from starting Z to target Z in stepped axial passes",
            vec![
                p("tool", "tool_ref", true, Some("od_rough"), "od_rough", "OD turning tool declared in tools block", &[]),
                p("from_z", "mm", true, Some("1.5mm"), "1.5mm", "Starting raw stock face Z coordinate", &[]),
                p("to_z", "mm", true, Some("0mm"), "0mm", "Finished target face Z coordinate", &[]),
                p("doc", "mm", true, Some("1.0mm"), "1.0mm", "Axial depth of cut per facing pass", &[]),
                p("speed", "m/min | rpm", true, Some("180 m/min"), "180 m/min", "Constant surface speed (m/min) or fixed rpm", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.22 mm/rev"), "0.22 mm/rev", "Facing feed rate per revolution", &[]),
                p_coolant(),
            ],
        ),
        op(
            "turn_rough",
            "lathe",
            "turning",
            "Rough turn an OD profile leaving finish allowance on diameter and Z faces",
            vec![
                p("tool", "tool_ref", true, Some("od_rough"), "od_rough", "OD roughing tool declared in tools block", &[]),
                p("profile", "profile_ref", true, Some("od_shaft"), "od_shaft", "OD profile name declared in a profile(side: od) block", &[]),
                p("doc", "mm", true, Some("2.0mm"), "2.0mm", "Radial depth of cut per roughing pass", &[]),
                p("leave_dia", "mm", false, Some("0.5mm"), "0.5mm", "Diametral stock left for finishing pass", &[]),
                p("leave_z", "mm", false, Some("0.15mm"), "0.15mm", "Axial Z stock left on shoulders for finishing", &[]),
                p("cleanup_pass", "bool", false, Some("true"), "true", "Run a final G71-style profile-following rough cleanup pass (auto-enabled on profiles with tapers, chamfers, or fillets)", &[]),
                p("speed", "m/min | rpm", true, Some("180 m/min"), "180 m/min", "Surface cutting speed (requires safety.max_spindle)", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.28 mm/rev"), "0.28 mm/rev", "Rough turning feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "turn_finish",
            "lathe",
            "turning",
            "Finish turn an OD profile to final dimensions including arcs, chamfers, and fillets",
            vec![
                p("tool", "tool_ref", true, Some("od_finish"), "od_finish", "OD finishing tool declared in tools block", &[]),
                p("profile", "profile_ref", true, Some("od_shaft"), "od_shaft", "OD profile name declared in a profile(side: od) block", &[]),
                p("speed", "m/min | rpm", true, Some("220 m/min"), "220 m/min", "Finishing cutting speed (requires safety.max_spindle for CSS)", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.12 mm/rev"), "0.12 mm/rev", "Finish turning feed rate for surface quality", &[]),
                p_coolant(),
            ],
        ),
        op(
            "bore_rough",
            "lathe",
            "boring",
            "Rough bore an ID profile inside a pre-drilled hole",
            vec![
                p("tool", "tool_ref", true, Some("bore_bar"), "bore_bar", "ID boring bar declared in tools block", &[]),
                p("profile", "profile_ref", true, Some("id_bearing_seat"), "id_bearing_seat", "ID profile name declared in a profile(side: id) block", &[]),
                p("doc", "mm", true, Some("1.0mm"), "1.0mm", "Radial depth of cut per rough boring pass", &[]),
                p("leave_dia", "mm", false, Some("0.3mm"), "0.3mm", "Diametral allowance left for bore finishing", &[]),
                p("leave_z", "mm", false, Some("0.1mm"), "0.1mm", "Axial Z allowance left on internal bore steps", &[]),
                p("cleanup_pass", "bool", false, Some("true"), "true", "Run a final G71-style profile-following rough cleanup pass (auto-enabled on profiles with tapers, chamfers, or fillets)", &[]),
                p("speed", "m/min | rpm", true, Some("140 m/min"), "140 m/min", "Cutting speed for rough boring", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.16 mm/rev"), "0.16 mm/rev", "Rough boring feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "bore_finish",
            "lathe",
            "boring",
            "Finish bore an ID profile to final tolerance and surface finish",
            vec![
                p("tool", "tool_ref", true, Some("bore_bar"), "bore_bar", "ID boring bar declared in tools block", &[]),
                p("profile", "profile_ref", true, Some("id_bearing_seat"), "id_bearing_seat", "ID profile name declared in a profile(side: id) block", &[]),
                p("speed", "m/min | rpm", true, Some("170 m/min"), "170 m/min", "Finishing surface speed", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.09 mm/rev"), "0.09 mm/rev", "Finish boring feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "groove",
            "lathe",
            "grooving",
            "Plunge-cut an OD, ID, or face groove with optional peck chip-breaking and step-over",
            vec![
                p("tool", "tool_ref", true, Some("od_groove"), "od_groove", "Grooving tool declared in tools block", &[]),
                p("side", "enum", true, Some("od"), "od", "Groove orientation on workpiece", &["od", "id", "face"]),
                p("z_start", "mm", true, Some("-23mm"), "-23mm", "Leading Z edge of the groove", &[]),
                p("width", "mm", true, Some("3.0mm"), "3.0mm", "Total groove width (must be >= insert width)", &[]),
                p("to_dia", "dia mm", true, Some("dia 21.5mm"), "dia 21.5mm", "Target root diameter using explicit 'dia' prefix", &[]),
                p("peck", "mm", false, Some("1.5mm"), "1.5mm", "Radial peck increment for chip breaking", &[]),
                p("edge_chamfer", "mm", false, Some("0.3mm"), "0.3mm", "Optional top corner chamfer width on groove walls", &[]),
                p("speed", "m/min | rpm", true, Some("110 m/min"), "110 m/min", "Grooving cutting speed", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.08 mm/rev"), "0.08 mm/rev", "Radial plunge feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "thread",
            "lathe",
            "threading",
            "Single-point synchronized OD or ID threading cycle (requires fixed rpm)",
            vec![
                p("tool", "tool_ref", true, Some("od_thread"), "od_thread", "Threading insert tool declared in tools block", &[]),
                p("side", "enum", true, Some("od"), "od", "External (od) or internal (id) thread", &["od", "id"]),
                p("spec", "string", true, Some("\"M24x2\""), "\"M24x2\"", "ISO metric thread designation (e.g. \"M24x2\")", &[]),
                p("class", "string", false, Some("\"6g\""), "\"6g\"", "Thread tolerance class", &["\"6g\"", "\"6H\"", "\"4g6g\""]),
                p("cycle", "enum", false, Some("g76"), "g76", "CNC threading cycle output format", &["g76", "g76_one_line", "g92"]),
                p("z_start", "mm", true, Some("0mm"), "0mm", "Thread start Z coordinate", &[]),
                p("z_end", "mm", true, Some("-40mm"), "-40mm", "Thread end Z coordinate (must clear chuck jaws)", &[]),
                p("run_in", "mm", false, Some("6.0mm"), "6.0mm", "Axial Z lead-in distance before z_start for servo sync (typically 2-3 pitches)", &[]),
                p("infeed", "enum", false, Some("flank_29deg"), "flank_29deg", "Infeed flank strategy", &["flank_29deg", "radial", "alternating"]),
                p("first_pass", "mm", false, Some("0.28mm"), "0.28mm", "Radial depth of first threading pass", &[]),
                p("min_pass", "mm", false, Some("0.06mm"), "0.06mm", "Minimum radial depth clamp for later passes", &[]),
                p("finish_allowance", "mm", false, Some("0.05mm"), "0.05mm", "Radial finishing pass allowance (G76 R word)", &[]),
                p("spring_passes", "count", false, Some("2"), "2", "Number of zero-infeed spring cleanup passes", &[]),
                p("chamfer", "count", false, Some("0"), "0", "Pull-out chamfer in tenths of a pitch (0 for exit into relief groove, 10 = 1.0P)", &[]),
                p("taper", "mm", false, Some("0mm"), "0mm", "Radial taper over thread length (0mm for straight threads)", &[]),
                p("infeed_angle", "deg", false, Some("60deg"), "60deg", "Included thread form angle for G76 infeed (60deg for ISO metric)", &[]),
                p("speed", "rpm", true, Some("800 rpm"), "800 rpm", "Fixed spindle speed in rpm (CSS forbidden during threading)", &[]),
                p_coolant(),
            ],
        ),
        op(
            "center_drill",
            "lathe",
            "holemaking",
            "Spot-center the bar centerline before axial drilling (fixed rpm)",
            vec![
                p("tool", "tool_ref", true, Some("center_drill_3"), "center_drill_3", "Center drill tool declared in tools block", &[]),
                p("depth", "mm", true, Some("4.0mm"), "4.0mm", "Axial center-drill depth from Z0", &[]),
                p("speed", "rpm", true, Some("1200 rpm"), "1200 rpm", "Fixed spindle speed in rpm", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.08 mm/rev"), "0.08 mm/rev", "Axial plunge feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "drill",
            "lathe",
            "holemaking",
            "Centerline axial drilling on lathe with optional G74 peck cycle (fixed rpm)",
            vec![
                p("tool", "tool_ref", true, Some("drill_14"), "drill_14", "Twist drill tool declared in tools block", &[]),
                p("depth", "mm", true, Some("40mm"), "40mm", "Axial hole depth from Z0", &[]),
                p("peck", "mm", false, Some("6mm"), "6mm", "Peck increment for chip evacuation (omit for direct drill)", &[]),
                p("speed", "rpm", true, Some("1100 rpm"), "1100 rpm", "Fixed spindle speed in rpm (CSS forbidden on centerline)", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.16 mm/rev"), "0.16 mm/rev", "Axial drilling feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "ream",
            "lathe",
            "holemaking",
            "Centerline reaming to tighten bore size and surface finish (fixed rpm)",
            vec![
                p("tool", "tool_ref", true, Some("reamer_12"), "reamer_12", "Reamer tool declared in tools block", &[]),
                p("depth", "mm", true, Some("25mm"), "25mm", "Axial reaming depth from Z0", &[]),
                p("speed", "rpm", true, Some("600 rpm"), "600 rpm", "Fixed spindle speed in rpm", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.20 mm/rev"), "0.20 mm/rev", "Axial reaming feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "tap",
            "lathe",
            "threading",
            "Centerline synchronized tapping cycle (fixed rpm)",
            vec![
                p("tool", "tool_ref", true, Some("tap_m10"), "tap_m10", "Rigid tap tool declared in tools block", &[]),
                p("depth", "mm", true, Some("20mm"), "20mm", "Axial thread depth from Z0", &[]),
                p("speed", "rpm", true, Some("400 rpm"), "400 rpm", "Fixed tapping spindle speed in rpm", &[]),
                p("feed", "mm/rev", false, Some("1.5 mm/rev"), "1.5 mm/rev", "Thread pitch feed per revolution", &[]),
                p_coolant(),
            ],
        ),
        op(
            "corner_break",
            "lathe",
            "finishing",
            "Deburr or break an explicit OD or ID shoulder corner with chamfer or fillet",
            vec![
                p("tool", "tool_ref", true, Some("od_finish"), "od_finish", "Finishing tool declared in tools block", &[]),
                p("side", "enum", true, Some("od"), "od", "External (od) or internal (id) corner", &["od", "id"]),
                p("at_dia", "dia mm", true, Some("dia 24mm"), "dia 24mm", "Corner diameter with explicit 'dia' prefix", &[]),
                p("at_z", "mm", true, Some("0mm"), "0mm", "Axial Z position of the corner", &[]),
                p("kind", "enum", true, Some("chamfer"), "chamfer", "Corner break geometry", &["chamfer", "fillet"]),
                p("size", "mm", true, Some("0.5mm"), "0.5mm", "Chamfer leg length or fillet radius", &[]),
                p("speed", "m/min | rpm", true, Some("180 m/min"), "180 m/min", "Cutting speed", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.10 mm/rev"), "0.10 mm/rev", "Corner-break feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "part_off",
            "lathe",
            "parting",
            "Part off finished component from bar stock (must be the final cutting operation)",
            vec![
                p("tool", "tool_ref", true, Some("cutoff"), "cutoff", "Parting blade tool declared in tools block", &[]),
                p("at_z", "mm", true, Some("-85mm"), "-85mm", "Part-off Z position (checked against chuck jaw face)", &[]),
                p("to_dia", "dia mm", true, Some("dia 0mm"), "dia 0mm", "Final cutoff diameter (dia 0mm for solid bar, or bore dia)", &[]),
                p("back_chamfer", "mm", false, Some("0.5mm"), "0.5mm", "Optional chamfer on the back edge before parting", &[]),
                p("slow_feed_below", "dia mm", false, Some("dia 16mm"), "dia 16mm", "Diameter below which feed halves to avoid pip/chatter", &[]),
                p("speed", "m/min | rpm", true, Some("120 m/min"), "120 m/min", "Part-off cutting speed", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.08 mm/rev"), "0.08 mm/rev", "Radial parting feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "tailstock",
            "lathe",
            "workholding",
            "Engage or retract the lathe tailstock live center mid-setup (auto OEM M-code or manual M00 stop)",
            vec![
                p("action", "enum", true, Some("engage"), "engage", "Tailstock quill action", &["engage", "advance", "in", "retract", "out"]),
                p("center_z", "mm", false, Some("0mm"), "0mm", "Z coordinate of engaged live center tip", &[]),
                p("mode", "enum", false, Some("auto"), "auto", "Override machine tailstock mode: 'auto' (OEM M-code) or 'manual' (M00 operator stop)", &["auto", "manual"]),
                p("pre_centered", "bool", false, Some("false"), "false", "Set true if bar stock was already center-drilled before this setup", &["false", "true"]),
            ],
        ),
        op(
            "dwell",
            "lathe",
            "auxiliary",
            "Programmed G04 spindle dwell in seconds",
            vec![
                p("seconds", "count", true, Some("0.5"), "0.5", "Dwell duration in seconds", &[]),
            ],
        ),
        op(
            "raw_toolpath",
            "lathe",
            "custom",
            "Verbatim lathe motion sequence (rapid/line/arc_cw/arc_ccw/dwell) inside a ClearNC setup",
            vec![
                p("tool", "tool_ref", true, Some("od_finish"), "od_finish", "Lathe tool declared in tools block", &[]),
                p("speed", "m/min | rpm", true, Some("180 m/min"), "180 m/min", "Spindle speed", &[]),
                p("feed", "mm/rev | mm/min", true, Some("0.15 mm/rev"), "0.15 mm/rev", "Default cutting feed rate", &[]),
                p("moves", "move_list", true, Some("[]"), "[]", "List of rapid/line/arc_cw/arc_ccw/dwell move calls", &[]),
                p_coolant(),
            ],
        ),
        // ==================== 3-AXIS MILLING OPERATIONS (16) ====================
        op(
            "face_mill",
            "mill_3axis",
            "facing",
            "Face-mill the top stock surface down to target Z in zig-zag passes",
            vec![
                p("tool", "tool_ref", true, Some("face_50"), "face_50", "Face mill cutter declared in tools block", &[]),
                p("from_z", "mm", true, Some("1.5mm"), "1.5mm", "Starting raw stock top Z level", &[]),
                p("to_z", "mm", true, Some("0mm"), "0mm", "Finished target face Z level", &[]),
                p("step_down", "mm", true, Some("1.5mm"), "1.5mm", "Axial depth of cut per facing level", &[]),
                p("step_over", "%", true, Some("75%"), "75%", "Lateral width-of-cut percentage of cutter diameter", &[]),
                p("pattern", "enum", false, Some("zigzag"), "zigzag", "Facing pass pattern: bidirectional zigzag (default) or unidirectional one_way climb", &["zigzag", "one_way"]),
                p("speed", "rpm | m/min", true, Some("4000 rpm"), "4000 rpm", "Spindle speed (rpm) or surface speed (m/min)", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1600 mm/min"), "1600 mm/min", "Table feed rate (mm/min) or chip load (mm/tooth)", &[]),
                p_coolant(),
            ],
        ),
        op(
            "level_rough",
            "mill_3axis",
            "roughing",
            "Z-level roughing for deep 3D cavities or stepped stock removal",
            vec![
                p("tool", "tool_ref", true, Some("rough_12"), "rough_12", "Roughing end mill declared in tools block", &[]),
                p("boundary", "contour_ref", false, Some("main_pocket"), "main_pocket", "Optional containment contour name", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Top Z level of roughing band", &[]),
                p("z_bottom", "mm", true, Some("-10mm"), "-10mm", "Bottom Z level of roughing band", &[]),
                p("step_down", "mm", true, Some("2.0mm"), "2.0mm", "Axial Z step-down per level", &[]),
                p("step_over", "%", false, Some("45%"), "45%", "Radial engagement percentage", &[]),
                p(
                    "entry",
                    "entry_call",
                    false,
                    Some("helix(dia: 10mm, ramp: 3deg)"),
                    "helix(dia: 10mm, ramp: 3deg)",
                    "Z entry strategy (helix/ramp required for non-center-cutting cutters)",
                    &["helix(dia: 10mm, ramp: 3deg)", "ramp(angle: 3deg)", "plunge", "pre_drill"],
                ),
                p("leave_stock", "mm", false, Some("0.5mm"), "0.5mm", "Uniform stock allowance left for finishing", &[]),
                p("speed", "rpm | m/min", true, Some("8000 rpm"), "8000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1600 mm/min"), "1600 mm/min", "Cutting feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "pocket",
            "mill_3axis",
            "pocketing",
            "Clear a closed 2D pocket boundary with optional islands and helical/ramp entry",
            vec![
                p("tool", "tool_ref", true, Some("rough_12"), "rough_12", "End mill declared in tools block", &[]),
                p("boundary", "contour_ref", true, Some("main_pocket"), "main_pocket", "Closed pocket contour declared in a contour block", &[]),
                p("islands", "contour_list", false, Some("[]"), "[]", "Optional list of island contours to leave standing", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Pocket top Z level", &[]),
                p("z_bottom", "mm", true, Some("-12mm"), "-12mm", "Pocket floor Z level", &[]),
                p("step_down", "mm", true, Some("3.0mm"), "3.0mm", "Axial step-down per Z pass", &[]),
                p("step_over", "%", false, Some("45%"), "45%", "Radial step-over percentage of tool diameter", &[]),
                p(
                    "strategy",
                    "enum",
                    false,
                    Some("auto"),
                    "adaptive",
                    "Clearing strategy: auto, concentric, trochoidal, adaptive, or hem (high-efficiency milling)",
                    &["auto", "concentric", "trochoidal", "adaptive", "hem"],
                ),
                p("micro_lift", "mm", false, Some("0.2mm"), "0.2mm", "Z micro-lift on open-air adaptive/trochoidal return chords (0mm disables)", &[]),
                p("max_engagement", "deg | %", false, None, "45deg", "Maximum cutter radial engagement angle (deg) or percentage (%)", &[]),
                p("chip_thinning", "bool", false, Some("true"), "true", "Enable radial chip-thinning (RCT) feed compensation when ae < 50% D", &["true", "false"]),
                p(
                    "entry",
                    "entry_call",
                    false,
                    Some("helix(dia: 10mm, ramp: 3deg)"),
                    "helix(dia: 10mm, ramp: 3deg)",
                    "Z entry strategy (required non-plunge for non-center-cutting tools)",
                    &["helix(dia: 10mm, ramp: 3deg)", "ramp(angle: 3deg)", "plunge", "pre_drill"],
                ),
                p("leave_wall", "mm", false, Some("0.25mm"), "0.25mm", "Radial wall allowance left for finish profiling", &[]),
                p("leave_floor", "mm", false, Some("0.15mm"), "0.15mm", "Axial floor allowance left for finish pass", &[]),
                p("datum_tag", "string", false, None, "\"D_CENTER_BORE\"", "Optional named datum tag published for downstream setups", &[]),
                p("verify_size", "bool | mm | record", false, None, "0.015mm", "Optional closed-loop in-process probing & wear offset compensation after finish pass (bool, tolerance length, or full record)", &[]),
                p("in_process_probe", "bool | record", false, None, "true", "Alias for verify_size: enable closed-loop in-process probing & wear adjustment", &[]),
                p("speed", "rpm | m/min", true, Some("8000 rpm"), "8000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1800 mm/min"), "1800 mm/min", "Pocket cutting feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "rest_pocket",
            "mill_3axis",
            "pocketing",
            "Rest-machine tight pocket corners left behind by a larger roughing tool",
            vec![
                p("tool", "tool_ref", true, Some("finish_6"), "finish_6", "Smaller rest-machining end mill", &[]),
                p("boundary", "contour_ref", true, Some("main_pocket"), "main_pocket", "Closed pocket contour name", &[]),
                p("islands", "contour_list", false, Some("[]"), "[]", "Optional list of island contours", &[]),
                p("from_tool", "tool_ref", false, Some("rough_12"), "rough_12", "Optional previous larger tool (automatically inferred from prior roughing operations on the same boundary when omitted)", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Pocket top Z level", &[]),
                p("z_bottom", "mm", true, Some("-12mm"), "-12mm", "Pocket floor Z level", &[]),
                p("step_down", "mm", true, Some("3.0mm"), "3.0mm", "Axial step-down per pass", &[]),
                p("step_over", "percent", false, Some("40%"), "40%", "Radial step-over % for multi-pass corner cusp peeling", &[]),
                p("leave_wall", "mm", false, Some("0.25mm"), "0.25mm", "Radial wall allowance left for final profile pass", &[]),
                p("speed", "rpm | m/min", true, Some("10000 rpm"), "10000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1200 mm/min"), "1200 mm/min", "Rest-machining feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "profile_outside",
            "mill_3axis",
            "contouring",
            "Mill outside a closed contour or along an open line path (checks vise jaw Z)",
            vec![
                p("tool", "tool_ref", true, Some("rough_12"), "rough_12", "End mill declared in tools block", &[]),
                p("contour", "contour_ref", true, Some("outer_profile"), "outer_profile", "Closed contour name (or replace with 'path: line from (...) to (...)')", &[]),
                p("sides", "enum", false, Some("all"), "x_ends", "Which outer walls to mill: all (closed loop), x_ends / left / right (non-jaw ±X ends allowed below jaw_top_z), or y_ends / front / rear", &["all", "x_ends", "left", "right", "y_ends", "front", "rear"]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Starting top Z level", &[]),
                p("z_bottom", "mm", true, Some("-12mm"), "-12mm", "Final bottom Z level (must clear vise jaw_top_z)", &[]),
                p("step_down", "mm", true, Some("4.5mm"), "4.5mm", "Axial step-down per profile pass", &[]),
                p("leave_wall", "mm", false, Some("0mm"), "0mm", "Radial stock left on outer wall (0mm for finish)", &[]),
                p("datum_tag", "string", false, None, "\"D_OUTER_WALL\"", "Optional named datum tag published for downstream setups", &[]),
                p(
                    "lead_in",
                    "lead_in_call",
                    false,
                    Some("arc(rad: 4mm)"),
                    "arc(rad: 4mm)",
                    "Lead-in/out transition geometry",
                    &["arc(rad: 4mm)", "tangent(len: 4mm)", "none"],
                ),
                p(
                    "entry",
                    "entry_call",
                    false,
                    Some("helix"),
                    "helix",
                    "Z entry mode for multi-depth closed profiles (auto-helical when omitted; specify plunge for stepped Z levels)",
                    &["helix", "helix(ramp: 3deg)", "ramp(angle: 3deg)", "plunge"],
                ),
                p("helix_ramp", "bool", false, Some("true"), "true", "Enable or disable continuous helical Z ramping on multi-depth closed profiles", &[]),
                p("speed", "rpm | m/min", true, Some("8000 rpm"), "8000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1400 mm/min"), "1400 mm/min", "Contouring feed rate", &[]),
                p("verify_size", "bool | mm | record", false, None, "0.015mm", "Optional closed-loop in-process probing & wear offset compensation after finish pass (bool, tolerance length, or full record)", &[]),
                p("in_process_probe", "bool | record", false, None, "true", "Alias for verify_size: enable closed-loop in-process probing & wear adjustment", &[]),
                p_coolant(),
            ],
        ),
        op(
            "profile_inside",
            "mill_3axis",
            "contouring",
            "Finish or step-mill the inside wall of a closed contour",
            vec![
                p("tool", "tool_ref", true, Some("finish_6"), "finish_6", "End mill declared in tools block", &[]),
                p("contour", "contour_ref", true, Some("main_pocket"), "main_pocket", "Closed internal contour name", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Top Z level of internal wall", &[]),
                p("z_bottom", "mm", true, Some("-12mm"), "-12mm", "Bottom Z level of internal wall", &[]),
                p("step_down", "mm", true, Some("6.0mm"), "6.0mm", "Axial step-down per pass", &[]),
                p("leave_wall", "mm", false, Some("0mm"), "0mm", "Radial wall allowance (0mm for finish)", &[]),
                p("datum_tag", "string", false, None, "\"D_CENTER_BORE\"", "Optional named datum tag published for downstream setups", &[]),
                p(
                    "lead_in",
                    "lead_in_call",
                    false,
                    Some("arc(rad: 3mm)"),
                    "arc(rad: 3mm)",
                    "Lead-in/out arc or tangent transition",
                    &["arc(rad: 3mm)", "tangent(len: 3mm)", "none"],
                ),
                p(
                    "entry",
                    "entry_call",
                    false,
                    Some("helix"),
                    "helix",
                    "Z entry mode for multi-depth closed internal profiles (auto-helical when omitted; specify plunge for stepped Z levels)",
                    &["helix", "helix(ramp: 3deg)", "ramp(angle: 3deg)", "plunge"],
                ),
                p("helix_ramp", "bool", false, Some("true"), "true", "Enable or disable continuous helical Z ramping on multi-depth closed internal profiles", &[]),
                p("speed", "rpm | m/min", true, Some("10000 rpm"), "10000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1100 mm/min"), "1100 mm/min", "Finishing feed rate", &[]),
                p("verify_size", "bool | mm | record", false, None, "0.015mm", "Optional closed-loop in-process probing & wear offset compensation after finish pass (bool, tolerance length, or full record)", &[]),
                p("in_process_probe", "bool | record", false, None, "true", "Alias for verify_size: enable closed-loop in-process probing & wear adjustment", &[]),
                p_coolant(),
            ],
        ),
        op(
            "slot",
            "mill_3axis",
            "contouring",
            "Mill a straight or contoured slot to full depth in stepped passes",
            vec![
                p("tool", "tool_ref", true, Some("finish_6"), "finish_6", "Slot-width end mill declared in tools block", &[]),
                p("path", "path", true, Some("line from (-20mm, 0mm) to (20mm, 0mm)"), "line from (-20mm, 0mm) to (20mm, 0mm)", "Slot centerline path (or use 'contour: <name>')", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Slot top Z level", &[]),
                p("z_bottom", "mm", true, Some("-6mm"), "-6mm", "Slot floor Z level", &[]),
                p("step_down", "mm", true, Some("2.0mm"), "2.0mm", "Axial step-down per pass", &[]),
                p(
                    "entry",
                    "entry_call",
                    false,
                    Some("ramp(angle: 3deg)"),
                    "ramp(angle: 3deg)",
                    "Z entry mode for slotting",
                    &["ramp(angle: 3deg)", "helix(dia: 5mm, ramp: 3deg)", "plunge"],
                ),
                p("speed", "rpm | m/min", true, Some("8000 rpm"), "8000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("900 mm/min"), "900 mm/min", "Slotting feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "spot_drill",
            "mill_3axis",
            "holemaking",
            "Spot-drill hole centers for drill accuracy and optional entry chamfer",
            vec![
                p("tool", "tool_ref", true, Some("spot_10"), "spot_10", "Spot drill tool declared in tools block", &[]),
                p("at", "point_list", true, Some("[(0mm, 0mm)]"), "[(0mm, 0mm)]", "List of (x, y) hole coordinates or a named points block", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Surface Z coordinate at hole top", &[]),
                p("depth", "mm", true, Some("3.0mm"), "3.0mm", "Spot-drill depth below z_top", &[]),
                p("order", "enum", false, Some("auto"), "auto", "Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order)", &["auto", "strict"]),
                p("speed", "rpm | m/min", true, Some("4500 rpm"), "4500 rpm", "Spindle speed", &[]),
                p("feed", "mm/min", true, Some("350 mm/min"), "350 mm/min", "Plunge feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "drill",
            "mill_3axis",
            "holemaking",
            "Drill holes at specified XY locations with optional peck chip-breaking",
            vec![
                p("tool", "tool_ref", true, Some("drill_5"), "drill_5", "Twist drill declared in tools block", &[]),
                p("at", "point_list", true, Some("[(0mm, 0mm)]"), "[(0mm, 0mm)]", "List of (x, y) hole coordinates or a named points block", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Surface Z coordinate at hole top", &[]),
                p("depth", "mm", true, Some("15mm"), "15mm", "Total drill depth below z_top", &[]),
                p("peck", "mm", false, Some("5mm"), "5mm", "Peck increment for chip evacuation", &[]),
                p("peck_mode", "enum", false, None, "chip_break", "Peck retract strategy ('chip_break' G73 / CYCLE83 VARI=0 or 'full_retract' G83 / CYCLE83 VARI=1; auto-selected from depth/D and material when omitted)", &["chip_break", "full_retract"]),
                p("order", "enum", false, Some("auto"), "auto", "Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order)", &["auto", "strict"]),
                p("speed", "rpm | m/min", true, Some("5000 rpm"), "5000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min", true, Some("500 mm/min"), "500 mm/min", "Axial drilling feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "countersink",
            "mill_3axis",
            "holemaking",
            "Countersink or chamfer hole openings at specified XY locations",
            vec![
                p("tool", "tool_ref", true, Some("chamfer_10"), "chamfer_10", "Countersink or chamfer tool declared in tools block", &[]),
                p("at", "point_list", true, Some("[(0mm, 0mm)]"), "[(0mm, 0mm)]", "List of (x, y) hole locations or named points block", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Surface Z coordinate at hole top", &[]),
                p("depth", "mm", true, Some("2.5mm"), "2.5mm", "Countersink plunge depth below z_top", &[]),
                p("order", "enum", false, Some("auto"), "auto", "Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order)", &["auto", "strict"]),
                p("speed", "rpm | m/min", true, Some("3000 rpm"), "3000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min", true, Some("250 mm/min"), "250 mm/min", "Countersink plunge feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "ream",
            "mill_3axis",
            "holemaking",
            "Ream pre-drilled holes to tight H7-class diameter tolerance",
            vec![
                p("tool", "tool_ref", true, Some("reamer_8"), "reamer_8", "Reamer tool declared in tools block", &[]),
                p("at", "point_list", true, Some("[(0mm, 0mm)]"), "[(0mm, 0mm)]", "List of pre-drilled (x, y) hole locations", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Surface Z coordinate at hole top", &[]),
                p("depth", "mm", true, Some("15mm"), "15mm", "Reaming depth below z_top", &[]),
                p("order", "enum", false, Some("auto"), "auto", "Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order)", &["auto", "strict"]),
                p("speed", "rpm | m/min", true, Some("1200 rpm"), "1200 rpm", "Spindle speed", &[]),
                p("feed", "mm/min", true, Some("240 mm/min"), "240 mm/min", "Reaming feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "bore",
            "mill_3axis",
            "holemaking",
            "Precision single-point boring of pre-drilled holes on a 3-axis VMC",
            vec![
                p("tool", "tool_ref", true, Some("bore_head"), "bore_head", "Fine boring head declared in tools block", &[]),
                p("at", "point_list", true, Some("[(0mm, 0mm)]"), "[(0mm, 0mm)]", "List of pre-drilled (x, y) bore locations", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Surface Z coordinate at bore top", &[]),
                p("depth", "mm", true, Some("15mm"), "15mm", "Boring depth below z_top", &[]),
                p("order", "enum", false, Some("auto"), "auto", "Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order)", &["auto", "strict"]),
                p("speed", "rpm | m/min", true, Some("1800 rpm"), "1800 rpm", "Spindle speed", &[]),
                p("feed", "mm/min", true, Some("180 mm/min"), "180 mm/min", "Boring feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "tap",
            "mill_3axis",
            "threading",
            "Rigid tap pre-drilled holes (validates ISO minor-dia pilot and blind tip clearance)",
            vec![
                p("tool", "tool_ref", true, Some("tap_m6"), "tap_m6", "Rigid tap tool with ISO spec declared in tools block", &[]),
                p("at", "point_list", true, Some("[(0mm, 0mm)]"), "[(0mm, 0mm)]", "List of pre-drilled (x, y) hole locations", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Surface Z coordinate at hole top", &[]),
                p("depth", "mm", true, Some("12mm"), "12mm", "Full-thread depth below z_top", &[]),
                p("through", "bool", false, Some("false"), "false", "Set true for through-holes to waive blind lead-thread clearance", &["false", "true"]),
                p("order", "enum", false, Some("auto"), "auto", "Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order)", &["auto", "strict"]),
                p("speed", "rpm", true, Some("800 rpm"), "800 rpm", "Synchronized rigid tapping speed in rpm", &[]),
                p_coolant(),
            ],
        ),
        op(
            "thread_mill",
            "mill_3axis",
            "threading",
            "Helical G02/G03 thread milling for internal holes or external bosses (single-point or multi-form, with G41/G42 comp and inverse-radius feed scaling)",
            vec![
                p("tool", "tool_ref", true, Some("tm_m8"), "tm_m8", "Thread mill tool declared in tools block", &[]),
                p("at", "point_list", true, Some("[(0mm, 0mm)]"), "[(0mm, 0mm)]", "List of (x, y) hole/boss center coordinates or named points block", &[]),
                p("spec", "string", false, Some("\"M8x1.25\""), "\"M8x1.25\"", "ISO metric or UNC/UNF thread designation (optional if declared on tool)", &[]),
                p("z_top", "mm", false, Some("0mm"), "0mm", "Top surface Z coordinate of the thread", &[]),
                p("depth", "mm", true, Some("14mm"), "14mm", "Thread depth below z_top", &[]),
                p("side", "enum", false, Some("inside"), "inside", "Internal hole thread (inside) or external boss thread (outside)", &["inside", "outside"]),
                p("hand", "enum", false, Some("right"), "right", "Thread helix handedness", &["right", "left"]),
                p("direction", "enum", false, Some("climb"), "climb", "Milling cut direction (climb defaults to bottom-up for internal RH threads)", &["climb", "conventional"]),
                p("passes", "count", false, Some("1"), "2", "Number of radial infeed passes (auto 2 in stainless, 3 in titanium when omitted)", &[]),
                p("spring_pass", "bool", false, Some("false"), "true", "Add a zero-infeed finishing spring pass at full depth", &["false", "true"]),
                p("comp_mode", "enum", false, Some("wear"), "wear", "Cutter radius compensation mode (cam, wear, controller)", &["cam", "wear", "controller"]),
                p("order", "enum", false, Some("auto"), "auto", "Hole visit order policy ('auto' shortest-path routing or 'strict' user-written order)", &["auto", "strict"]),
                p("speed", "rpm | m/min", true, Some("3200 rpm"), "3200 rpm", "Spindle speed (rpm) or surface speed (m/min)", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("240 mm/min"), "240 mm/min", "Peripheral cutting feed rate (auto-scaled to cutter center on concave/convex arcs)", &[]),
                p_coolant(),
            ],
        ),
        op(
            "edge_break",
            "mill_3axis",
            "finishing",
            "Chamfer or deburr outside or inside edges of a contour at a Z face",
            vec![
                p("tool", "tool_ref", true, Some("chamfer_10"), "chamfer_10", "Chamfer or corner-rounding mill declared in tools block", &[]),
                p("contour", "contour_ref", true, Some("outer_profile"), "outer_profile", "Target contour name to trace", &[]),
                p("side", "enum", false, Some("outside"), "outside", "Which side of the contour edge to break", &["outside", "inside"]),
                p("z_face", "mm", true, Some("0mm"), "0mm", "Z elevation of the top edge face", &[]),
                p("size", "mm", true, Some("0.8mm"), "0.8mm", "Chamfer width or edge-break size", &[]),
                p("floor_z", "mm", false, Some("-5mm"), "-5mm", "Optional step floor Z below edge for chamfer tip collision verification", &[]),
                p("tip_offset", "mm", false, Some("0.5mm"), "0.5mm", "Extra axial immersion of chamfer cone tip below bottom of chamfer", &[]),
                p("speed", "rpm | m/min", true, Some("8000 rpm"), "8000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1200 mm/min"), "1200 mm/min", "Edge-break feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "surface_finish",
            "mill_3axis",
            "3d_surfacing",
            "Ball-end-mill 3D surface finishing pass controlled by scallop height",
            vec![
                p("tool", "tool_ref", true, Some("ball_6"), "ball_6", "Ball end mill declared in tools block", &[]),
                p("boundary", "contour_ref", false, Some("main_pocket"), "main_pocket", "Optional containment contour name", &[]),
                p("z_top", "mm", true, Some("0mm"), "0mm", "Upper Z bound of 3D surface", &[]),
                p("z_bottom", "mm", true, Some("-8mm"), "-8mm", "Lower Z bound of 3D surface", &[]),
                p("scallop", "mm", false, Some("0.0125mm"), "0.0125mm", "Target cusp/scallop height for step-over calculation", &[]),
                p("step_over", "%", false, Some("10%"), "10%", "Optional explicit raster step-over percentage", &[]),
                p("speed", "rpm | m/min", true, Some("10000 rpm"), "10000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1200 mm/min"), "1200 mm/min", "3D surfacing feed rate", &[]),
                p_coolant(),
            ],
        ),
        op(
            "sampled_surface",
            "mill_3axis",
            "3d_surfacing",
            "Verbatim 3D ball-end-mill or multi-pass sampled toolpath block participating in validation, simulation, and SourceMap",
            vec![
                p("tool", "tool_ref", true, Some("ball_6"), "ball_6", "Cutter declared in tools block", &[]),
                p("z_top", "mm", false, Some("0mm"), "0mm", "Upper Z bound of 3D surface", &[]),
                p("z_bottom", "mm", false, Some("-8mm"), "-8mm", "Lower Z bound of 3D surface", &[]),
                p("retract_z", "mm", false, Some("25mm"), "25mm", "Safe retract plane Z", &[]),
                p("speed", "rpm | m/min", true, Some("12000 rpm"), "12000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1500 mm/min"), "1500 mm/min", "Default cutting feed rate", &[]),
                p("moves", "move_list", true, Some("[]"), "[]", "Verbatim rapid/line/arc_cw/arc_ccw/dwell moves", &[]),
                p_coolant(),
            ],
        ),
        op(
            "raw_toolpath",
            "mill_3axis",
            "3d_surfacing",
            "Verbatim 3-axis toolpath block (alias of sampled_surface for complex multi-pass geometry)",
            vec![
                p("tool", "tool_ref", true, Some("finish_6"), "finish_6", "Cutter declared in tools block", &[]),
                p("z_top", "mm", false, Some("0mm"), "0mm", "Upper Z bound", &[]),
                p("z_bottom", "mm", false, Some("-8mm"), "-8mm", "Lower Z bound", &[]),
                p("retract_z", "mm", false, Some("25mm"), "25mm", "Safe retract plane Z", &[]),
                p("speed", "rpm | m/min", true, Some("10000 rpm"), "10000 rpm", "Spindle speed", &[]),
                p("feed", "mm/min | mm/tooth", true, Some("1200 mm/min"), "1200 mm/min", "Default cutting feed rate", &[]),
                p("moves", "move_list", true, Some("[]"), "[]", "Verbatim rapid/line/arc_cw/arc_ccw/dwell moves", &[]),
                p_coolant(),
            ],
        ),
        op(
            "dwell",
            "mill_3axis",
            "auxiliary",
            "Programmed G04 spindle dwell (X seconds on M80, P ms on Fanuc)",
            vec![
                p("seconds", "count", true, Some("0.5"), "0.5", "Dwell duration in seconds", &[]),
            ],
        ),
        op(
            "clamp_swap",
            "mill_3axis",
            "workholding",
            "Retract spindle, emit M00 operator pause, and install/release keep-out clamps without moving the workpiece",
            vec![
                p("release_clamps", "string_list", true, Some("[\"left_strap\", \"right_strap\"]"), "[\"left_strap\", \"right_strap\"]", "Clamp names that will be removed during this swap", &[]),
                p("install_clamps", "clamp_list", false, None, "[clamp(name: \"inner\", edge: \"+y\", at: 110mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, mirror: [x, y])]", "New clamps tightened BEFORE releasing prior clamps (supports edge/bite/overhang or center/size + mirror)", &[]),
                p("stage_name", "string", false, None, "\"Stage 1B\"", "Target workholding stage name after swap", &[]),
                p("pause_reason", "string", true, Some("\"Move strap clamps to center tapped holes\""), "\"Move strap clamps to center tapped holes\"", "Plain-English M00 instruction shown to operator on HMI", &[]),
            ],
        ),
        op(
            "datum_pickup",
            "mill_3axis",
            "workholding",
            "Establish work offset (G55+) from an earlier setup's datum_tag via manual pickup checklist or automatic 3D touch probe",
            vec![
                p("work_offset", "string", true, Some("\"G55\""), "\"G55\"", "Target work coordinate offset to establish", &["\"G54\"", "\"G55\"", "\"G56\"", "\"G57\""]),
                p("from_datum", "string", true, Some("\"D_CENTER_BORE\""), "\"D_CENTER_BORE\"", "Named datum_tag published by an earlier setup", &[]),
                p("feature_type", "enum", true, Some("bore"), "bore", "Datum geometry type to pick up", &["bore", "boss", "corner", "web", "surface_z"]),
                p("nominal_dia", "mm", false, Some("32mm"), "32mm", "Nominal bore or boss diameter for probing", &[]),
                p("tol_dia", "mm", false, Some("0.05mm"), "0.05mm", "Allowable diameter tolerance band during auto-probe", &[]),
                p("z_surface", "mm", false, Some("4.5mm"), "4.5mm", "Expected Z height of top surface to probe", &[]),
                p("probe_tool", "tool_ref", false, Some("probe_3d"), "probe_3d", "Touch probe tool (type: touch_probe) used when With Probe mode is active", &[]),
                p("flip_note", "string", false, Some("\"Flip plate 180 deg about X (Op 1 finished face down on parallels)\""), "\"Flip plate 180 deg about X\"", "Physical part flip & clamping instruction for operator", &[]),
                p("manual_method", "string", false, Some("\"dial_indicator_bore_and_parallels_z\""), "\"dial_indicator_bore_and_parallels_z\"", "Manual datum pickup method identifier", &[]),
                p("manual_note", "string", false, Some("\"Dial-indicate Op 1 bore -> G55 X0 Y0; touch parallels -> G55 Z0\""), "\"Dial-indicate bore -> G55 X0 Y0\"", "Step-by-step manual pickup instruction printed on M00 pause", &[]),
            ],
        ),
        op(
            "reclamp",
            "mill_3axis",
            "workholding",
            "Interactive operator pause (M00) to flip, re-seat on exposed Op 1 walls, mount on dowel pins, or swap clamps",
            vec![
                p("action", "enum", true, Some("reseat_on_finished_walls"), "reseat_on_finished_walls", "Physical workholding reclamp action", &["reseat_on_finished_walls", "flip", "clamp_swap", "mount_on_pins"]),
                p("seats", "seat_list", false, Some("[seat(feature: \"D_REAR_WALL\", against: fixed_jaw), seat(feature: \"D_LEFT_WALL\", against: vise_stop)]"), "[seat(feature: \"D_REAR_WALL\", against: fixed_jaw)]", "Published Op 1 datum features seated against fixture references", &[]),
                p("release", "string_list", false, None, "[\"left_strap\", \"right_strap\"]", "Optional clamp names to release during reclamp", &[]),
                p("instruction", "string", true, Some("\"Open vise, wipe chips, seat Op 1 finished rear wall against fixed jaw & left wall against vise stop, tighten.\""), "\"Seat finished walls against fixed jaw & vise stop\"", "Plain-English operator checklist printed on M00 pause", &[]),
            ],
        ),
        op(
            "locate_datum",
            "mill_3axis",
            "workholding",
            "Lock all 6 DOF (XY, Z-rotation, Z-height) for G55+ via Manual Pickup, Guided Macro B, or Renishaw 3D Touch Probe + G68 rotation",
            vec![
                p("work_offset", "string", true, Some("\"G55\""), "\"G55\"", "Target work coordinate offset to set", &["\"G54\"", "\"G55\"", "\"G56\"", "\"G57\""]),
                p("seed", "datum_call", false, Some("known_rough"), "known_rough", "Bootstrap navigation mode before automatic probing (known_rough, operator_seed, coarse_outer_then_fine)", &["known_rough", "operator_seed(feature: \"D_HOLE_A\", note: \"Jog probe over Hole A\")", "coarse_outer_then_fine(contour: outer_profile)"]),
                p("xy", "datum_call", true, Some("bore(datum: \"D_CENTER_BORE\", dia: 32mm, tol: 0.05mm)"), "bore(datum: \"D_CENTER_BORE\", dia: 32mm, tol: 0.05mm)", "Universal XY origin lock (bore, boss, two_holes, two_bosses, two_slots, arc_three_point, rect_web, x_web, end_wall, rect_pocket, corner, slot_center, vise_stop, dowel_pins, soft_jaw_pocket)", &["bore(datum: \"D_CENTER_BORE\", dia: 32mm, tol: 0.05mm)", "boss(datum: \"D_BOSS\", dia: 26mm, tol: 0.05mm)", "two_holes(datum_a: \"D_HOLE_A\", datum_b: \"D_HOLE_B\", origin: midpoint, dia_a: 16mm, dia_b: 16mm, tol: 0.05mm)", "two_slots(datum_a: \"D_SLOT_L\", datum_b: \"D_SLOT_R\", origin: midpoint, tol: 0.05mm)", "two_bosses(datum_a: \"D_BOSS_A\", datum_b: \"D_BOSS_B\", origin: midpoint, dia_a: 20mm, dia_b: 20mm, tol: 0.05mm)", "arc_three_point(datum: \"D_ARC\", dia: 56mm, start_deg: -60deg, sweep_deg: 120deg, tol: 0.05mm)", "rect_web(datum: \"D_OUTER_WALL\", w: 120mm, h: 70mm, tol: 0.05mm)", "x_web(datum: \"D_X_ENDS\", w: 180mm, y_wall: fixed_jaw, tol: 0.05mm)", "end_wall(datum: \"D_X_ENDS\", side: left, y_wall: fixed_jaw, tol: 0.05mm)", "rect_pocket(datum: \"D_POCKET\", w: 60mm, h: 30mm, tol: 0.05mm)", "corner(datum: \"D_OUTER_WALL\", corner: back_left)", "slot_center(datum: \"D_SLOT\", width: 12mm, axis: x, tol: 0.05mm)", "vise_stop(x_datum: \"D_LEFT_WALL\", y_datum: \"D_REAR_WALL\")", "dowel_pins(datum_a: \"D_DOWEL_A\", datum_b: \"D_DOWEL_B\")", "soft_jaw_pocket(contour: outer_profile)"]),
                p("rotation", "datum_call", true, Some("fixed_jaw(datum: \"D_REAR_WALL\")"), "fixed_jaw(datum: \"D_REAR_WALL\")", "Universal Z-axis rotation lock (fixed_jaw, two_bores, two_bosses, two_features, edge_two_point, slot_angle, dowel_pins, soft_jaw_pocket, none_axisymmetric)", &["fixed_jaw(datum: \"D_REAR_WALL\")", "two_bores(datum_a: \"D_HOLE_A\", datum_b: \"D_HOLE_B\")", "two_bosses(datum_a: \"D_BOSS_A\", datum_b: \"D_BOSS_B\")", "two_features(datum_a: \"D_A\", datum_b: \"D_B\")", "edge_two_point(datum: \"D_REAR_WALL\", span: 160mm)", "slot_angle(datum: \"D_SLOT\", span: 60mm)", "dowel_pins(datum_a: \"D_DOWEL_A\", datum_b: \"D_DOWEL_B\")", "soft_jaw_pocket(contour: outer_profile)", "none_axisymmetric"]),
                p("z", "datum_call", true, Some("fresh_faced_top(z: 0mm)"), "fresh_faced_top(z: 0mm)", "Universal Z datum height reference (fresh_faced_top, surface, shelf, parallels, parallels_plus_height, subplate_face)", &["fresh_faced_top(z: 0mm)", "surface(at: (0mm, 0mm), expected_z: 0mm, tol: 0.3mm)", "shelf(datum: \"D_SHELF\", at: (30mm, 0mm), expected_z: -5mm, tol: 0.2mm)", "parallels(height: part_h)", "parallels_plus_height(height: part_h)", "subplate_face(height: part_h)"]),
                p("probe_tool", "tool_ref", false, Some("probe_3d"), "probe_3d", "Touch probe tool (type: touch_probe) used when With Probe mode is active", &[]),
                p("manual_method", "ident", false, Some("vise_stop_and_edge_finder"), "vise_stop_and_edge_finder", "Manual datum pickup method identifier", &[]),
                p("manual_note", "string", false, Some("\"Dial-indicate bore -> G55 X0 Y0; touch fresh top -> G55 Z0\""), "\"Dial-indicate bore -> G55 X0 Y0\"", "Manual pickup instruction printed on M00 pause", &[]),
            ],
        ),
        op(
            "probe_adjust",
            "mill_3axis",
            "probing",
            "Closed-loop in-process probing & adaptive D-register tool-wear compensation with max_adjust safety alarm and conditional spring recut",
            vec![
                p("contour", "contour_ref", true, Some("main_bore"), "main_bore", "Named contour (bore, boss, pocket, slot, or web) to measure", &[]),
                p("tool", "tool_ref", true, Some("finish_6"), "finish_6", "Cutting tool (with comp_mode: wear or controller) whose D-offset is adjusted", &[]),
                p("z_depth", "mm", false, Some("-4mm"), "-4mm", "Z depth at which the probe measures the feature (must clear vise jaws/parallels)", &[]),
                p("tol", "mm", false, Some("0.015mm"), "0.015mm", "Acceptable bilateral size tolerance (+/- tol) before adjusting wear offset", &[]),
                p("max_adjust", "mm", false, Some("0.05mm"), "0.05mm", "Hard safety clamp: triggers controller alarm if measured error exceeds +/- max_adjust", &[]),
                p("recut", "bool", false, Some("true"), "true", "Execute conditional finish spring pass after adjusting D-offset", &["true", "false"]),
                p("probe_tool", "tool_ref", false, Some("probe_3d"), "probe_3d", "Optional touch_probe tool override (auto-detected from tools block)", &[]),
                p("feature", "enum", false, Some("auto"), "auto", "Optional feature override: auto, bore, boss, pocket, slot, web", &["auto", "bore", "boss", "pocket", "slot", "web"]),
                p("axis", "enum", false, Some("auto"), "auto", "Optional measurement axis for slots/pockets/webs: auto, x, y", &["auto", "x", "y"]),
                p("manual_note", "string", false, None, "\"Verify bore with 3-point micrometer\"", "Optional operator note shown on manual M00 gauge stop", &[]),
            ],
        ),
        op(
            "sampled_5axis",
            "mill_5axis",
            "5axis",
            "Simultaneous 5-axis RTCP pass-through toolpath (`G43.4` / `TRAORI`) with explicit 3D + rotary moves",
            vec![
                p("tool", "tool_ref", true, Some("bm8"), "bm8", "Ball or flat end mill declared in tools block", &[]),
                p("rtcp", "bool", true, Some("true"), "true", "Enable RTCP/TCPC kinematic pivot tracking (required)", &["true"]),
                p("feed_mode", "enum", false, Some("mm_min"), "mm_min", "Simultaneous feed mode (mm_min or G93 inverse_time)", &["mm_min", "inverse_time"]),
                p("speed", "rpm", true, Some("10000 rpm"), "10000 rpm", "Spindle speed in RPM", &[]),
                p("feed", "mm/min", true, Some("900 mm/min"), "900 mm/min", "Nominal feed rate in mm/min", &[]),
                p("moves", "move_list", true, Some("[rapid(x: 0mm, y: 0mm, z: 30mm, a: 0deg, c: 0deg)]"), "[rapid(...), line(...)]", "Ordered list of 5-axis rapid()/line() moves", &[]),
                p_coolant(),
            ],
        ),
    ];

    let blocks = vec![
        op(
            "program",
            "core",
            "structure",
            "Top-level program header declaring machine flavor, units, material, and author",
            vec![
                p("flavor", "enum", true, Some("mill_3axis"), "mill_3axis", "Target CNC machine architecture", &["lathe", "mill_3axis", "mill_5axis"]),
                p("units", "enum", true, Some("metric"), "metric", "Measurement unit system (ClearNC v1 is metric)", &["metric"]),
                p("material", "string", true, Some("\"6061-T6\""), "\"6061-T6\"", "Workpiece alloy name with optional (HB) hardness", &[]),
                p("author", "enum", false, Some("engineer"), "engineer", "Program origin / author role", &["engineer", "auto_cam", "operator"]),
                p("tool_order", "enum", false, Some("batched"), "batched", "Tool-change optimization policy (batched groups same-tool ops safely; strict preserves exact order)", &["batched", "strict"]),
            ],
        ),
        op(
            "machine",
            "core",
            "declarations",
            "Optional machine layout, turning turret/mounting config, rotary limits, and clearance envelope",
            vec![
                p("turret", "enum", false, Some("rear_slant"), "rear_slant", "Lathe turret position (`rear_slant` for slant-bed CNC lathes, `front_flat` for front flat-bed)", &["rear_slant", "front_flat"]),
                p("tool_mounting", "enum", false, Some("inverted"), "inverted", "Default turning insert rake-face mounting (`inverted` = rake down/M03 on rear slant-bed, `upright` = rake up/M04 on rear slant-bed)", &["inverted", "upright"]),
                p("headstock", "enum", false, Some("left"), "left", "Main lathe headstock side (`left` = chuck in -Z, `right` = chuck in +Z)", &["left", "right"]),
                p("tailstock", "enum", false, Some("programmable"), "programmable", "Lathe tailstock actuation mode (`programmable` OEM M-codes, `manual` M00 stop, or `none`)", &["programmable", "manual", "none"]),
                p("chuck_dia", "mm", false, Some("210mm"), "210mm", "Lathe chuck outside diameter", &[]),
                p("spindle_power_kw", "count", false, Some("11"), "11", "Continuous spindle motor power rating in kW", &[]),
                p("has_sub_spindle", "bool", false, Some("false"), "false", "Whether lathe/mill-turn machine has an opposing sub-spindle", &["false", "true"]),
                p("kinematics", "enum", false, Some("trunnion_ac"), "trunnion_ac", "5-Axis / mill-turn rotary architecture", &["trunnion_ac", "trunnion_bc", "head_table_bc", "integrex_mill_turn_bc"]),
                p("a_limits", "range_deg", false, Some("-120deg..120deg"), "-120deg..120deg", "Allowed A-axis tilt range in degrees", &[]),
                p("b_limits", "range_deg", false, Some("-30deg..30deg"), "-30deg..30deg", "Allowed B-axis tilt range in degrees", &[]),
                p("c_limits", "range_deg", false, Some("-360deg..360deg"), "-360deg..360deg", "Allowed C-axis rotary range in degrees", &[]),
                p("clearance_sphere_rad", "mm", false, Some("130mm"), "130mm", "Safe indexing clearance sphere radius around part", &[]),
            ],
        ),
        op(
            "params",
            "core",
            "declarations",
            "Named typed physical parameters evaluated at compile time (name = expr)",
            vec![
                p("param_name", "expr", true, Some("10mm"), "10mm", "Parameter assignment using `name = value` syntax", &[]),
            ],
        ),
        op(
            "stock",
            "core",
            "declarations",
            "Raw workpiece stock geometry (`block`, `round_bar`, `hex_bar`, `cylinder`, `tube`, `dovetail_block`, `near_net_shape`)",
            vec![
                p("form", "enum", false, Some("block"), "block", "Raw stock shape", &["block", "round_bar", "hex_bar", "cylinder", "tube", "dovetail_block", "near_net_shape"]),
                p("size", "tuple_xyz", false, Some("(120mm, 80mm, 25mm)"), "(120mm, 80mm, 25mm)", "Block or dovetail_block X, Y, Z dimensions", &[]),
                p("dia", "mm", false, Some("45mm"), "45mm", "Outer diameter for round_bar or cylinder stock", &[]),
                p("across_flats", "mm", false, Some("32mm"), "32mm", "Flat-to-flat width (AF) for hexagonal bar stock (hex_bar)", &[]),
                p("across_corners", "mm", false, Some("36.95mm"), "36.95mm", "Optional circumscribed corner-to-corner diameter (AC) for hex_bar stock", &[]),
                p("od", "mm", false, Some("90mm"), "90mm", "Outer diameter for hollow tube stock", &[]),
                p("id", "mm", false, Some("46mm"), "46mm", "Inner bore diameter for hollow tube stock", &[]),
                p("length", "mm", false, Some("64mm"), "64mm", "Axial length for tube or cylinder stock", &[]),
                p("height", "mm", false, Some("64mm"), "64mm", "Axial height alias for cylinder stock", &[]),
                p("axis", "enum", false, Some("z"), "z", "Cylinder/tube symmetry axis", &["z", "x", "y"]),
                p("dovetail_height", "mm", false, Some("10mm"), "10mm", "Bottom dovetail grip stub height for dovetail_block", &[]),
                p("dovetail_angle", "deg", false, Some("45deg"), "45deg", "Dovetail undercut angle", &[]),
                p("allowance", "mm", false, Some("2mm"), "2mm", "Near-net-shape stock machining allowance", &[]),
                p("stick_out", "mm", false, Some("100mm"), "100mm", "Bar stick-out length from chuck jaws (lathe)", &[]),
                p("pre_bore", "mm", false, Some("0mm"), "0mm", "Optional existing tube/bore ID (lathe)", &[]),
                p("from_program", "string", false, None, "\"Drive_Shaft_Op1\"", "Reference to prior operation program for multi-op stock", &[]),
                p("orientation", "ident", false, None, "spindle_axis_along_x", "Stock orientation relative to machine axes", &[]),
            ],
        ),
        op(
            "tools",
            "core",
            "declarations",
            "Tool table declaring every cutter referenced by setup steps (`tool <name> { ... }`)",
            vec![
                p(
                    "type",
                    "enum",
                    true,
                    Some("flat_end_mill"),
                    "flat_end_mill",
                    "Cutter category",
                    &[
                        "od_turn",
                        "od_groove",
                        "id_groove",
                        "od_thread",
                        "id_thread",
                        "id_bore",
                        "part_off",
                        "face_mill",
                        "flat_end_mill",
                        "ball_end_mill",
                        "chamfer_mill",
                        "center_drill",
                        "spot_drill",
                        "twist_drill",
                        "rigid_tap",
                        "thread_mill",
                        "reamer",
                        "touch_probe",
                    ],
                ),
                p("dia", "mm", false, Some("10mm"), "10mm", "Cutter or center-drill pilot diameter", &[]),
                p("body_dia", "mm", false, Some("8mm"), "8mm", "Countersink body diameter for stepped center_drill tools (e.g. 8mm for an ISO 3.15x8 center drill)", &[]),
                p("pilot_len", "mm", false, Some("3.15mm"), "3.15mm", "Pilot tip length before the countersink cone begins on center_drill tools", &[]),
                p("angle", "deg", false, Some("118deg"), "118deg", "Included cone/point angle (defaults: 60deg center_drill, 90deg spot_drill/countersink/chamfer_mill, 118deg twist_drill — set 135deg for HSS-Co or 140deg for carbide drills)", &["60deg", "90deg", "118deg", "135deg", "140deg"]),
                p("material", "enum", false, Some("carbide"), "hss_co", "Tool cutting substrate for speed/feed/peck validation (hss, hss_co, carbide, coated_carbide, indexable, cbn, ceramic, pcd)", &["hss", "hss_co", "carbide", "coated_carbide", "indexable", "cbn", "ceramic", "pcd"]),
                p("coolant_type", "enum", false, Some("external"), "external", "Tool coolant delivery capability (external/flood vs tsc/through_spindle)", &["external", "flood", "tsc", "through_spindle", "mql", "air", "dry"]),
                p("tip_dia", "mm", false, Some("6mm"), "6mm", "Ruby stylus tip diameter for touch_probe tools", &[]),
                p("flutes", "count", false, Some("3"), "3", "Number of cutting flutes", &[]),
                p("flute_len", "mm", false, Some("24mm"), "24mm", "Maximum axial flute cutting length", &[]),
                p("reach", "mm", false, Some("35mm"), "35mm", "Maximum holder-clear projection length", &[]),
                p("shank_dia", "mm", false, Some("10mm"), "10mm", "Non-cutting shank diameter above flute_len", &[]),
                p("neck_dia", "mm", false, Some("9.2mm"), "9.2mm", "Relieved neck diameter above flute_len (< dia allows deeper wall reach up to reach)", &[]),
                p("holder_dia", "mm", false, Some("38mm"), "38mm", "Stepped tool holder / collet nut diameter (3-axis & 5-axis crash check)", &[]),
                p("holder_stages", "tuple_list", false, Some("[(28mm, 22mm), (50mm, 45mm)]"), "[(28mm, 22mm), (50mm, 45mm)]", "Stepped 3D holder/collet stages as (dia, z_from_tip) tuples for radial clearance verification", &[]),
                p("holder_len", "mm", false, Some("45mm"), "45mm", "Tool holder body length above reach (5-axis crash check)", &[]),
                p("gauge_len", "mm", false, Some("90mm"), "90mm", "Spindle gauge line to tool tip length", &[]),
                p("center_cutting", "bool", false, Some("true"), "true", "Whether end mill can plunge vertically", &["true", "false"]),
                p("max_depth", "mm", false, Some("35mm"), "35mm", "Maximum drill/tap/groove depth", &[]),
                p("spec", "string", false, None, "\"M6x1.0\"", "ISO thread spec for rigid_tap or thread_mill tools", &[]),
                p("pitch", "mm", false, Some("1.25mm"), "1.25mm", "Thread mill pitch spacing (validated against spec pitch on multi-form cutters)", &[]),
                p("teeth", "count", false, Some("1"), "1", "Number of axial thread teeth on a thread_mill (1 = single-point, N > 1 = multi-form)", &[]),
                p("insert", "string", false, Some("\"CNMG120408\""), "\"CNMG120408\"", "ISO 1832 turning/boring insert designation (e.g. CNMG120408, VNMG160404)", &[]),
                p("hand", "enum", false, Some("right"), "right", "Turning tool handedness (right, left, or neutral)", &["right", "left", "neutral"]),
                p("approach", "deg", false, Some("95deg"), "95deg", "Turning holder cutting-edge approach angle Kr (15deg..165deg)", &[]),
                p("nose_rad", "mm", false, Some("0.8mm"), "0.8mm", "Turning insert corner nose radius", &[]),
                p("tip_direction", "count", false, Some("3"), "3", "ISO imaginary tool-tip quadrant 1-8 (3=RH OD, 2=RH ID)", &["1", "2", "3", "4", "5", "6", "7", "8"]),
                p("nose_comp", "bool", false, Some("true"), "true", "Enable G40 imaginary-tip nose radius compensation", &["true", "false"]),
                p("form", "string", false, Some("\"ISO_60\""), "\"ISO_60\"", "Threading insert profile standard (od_thread / id_thread)", &["\"ISO_60\"", "\"UN_60\"", "\"BSW_55\"", "\"ACME_29\"", "\"TR_30\""]),
                p("pitch_range", "range", false, Some("1.0mm..3.0mm"), "1.0mm..3.0mm", "Supported thread pitch range min..max (od_thread / id_thread)", &[]),
                p("tip_offset", "mm", false, Some("3.0mm"), "3.0mm", "Non-cutting insert nose distance ahead of threading tip toward -Z (for shoulder, blind-bore & chuck clearance)", &[]),
                p("width", "mm", false, Some("3.0mm"), "3.0mm", "Grooving or part-off insert blade width", &[]),
                p("max_dia", "mm", false, Some("50mm"), "50mm", "Maximum bar diameter capacity for part_off blade", &[]),
                p("min_bore", "mm", false, Some("14mm"), "14mm", "Minimum pre-drilled bore diameter required for id_bore / id_thread / id_groove bar", &[]),
                p("max_reach", "mm", false, Some("50mm"), "50mm", "Maximum axial bore depth/reach for internal bars", &[]),
                p("ref_edge", "enum", false, Some("front_edge"), "front_edge", "Groove/part-off blade touch-off reference edge", &["front_edge", "back_edge", "center"]),
                p("comp_mode", "enum", false, Some("toolpath"), "toolpath", "Nose/cutter compensation mode (toolpath, wear, controller)", &["toolpath", "wear", "controller"]),
                p("mounting", "enum", false, Some("inverted"), "inverted", "Turning toolholder mounting orientation on turret", &["inverted", "upright"]),
                p("max_doc", "mm", false, Some("4.0mm"), "4.0mm", "Optional manufacturer box rating for maximum depth of cut", &[]),
                p("max_feed", "mm/rev | mm/min", false, Some("0.45 mm/rev"), "0.45 mm/rev", "Optional manufacturer box rating for maximum feed rate", &[]),
                p("max_fz", "mm/tooth", false, Some("0.08 mm/tooth"), "0.08 mm/tooth", "Optional manufacturer box rating for maximum milling chip load per tooth", &[]),
                p("vc_min", "m/min", false, Some("80 m/min"), "80 m/min", "Optional manufacturer minimum cutting speed", &[]),
                p("vc_max", "m/min", false, Some("300 m/min"), "300 m/min", "Optional manufacturer maximum cutting speed", &[]),
                p("wiper", "bool", false, Some("false"), "false", "Set true for wiper turning inserts rated for higher finishing feed per rev", &["false", "true"]),
                p("high_feed", "bool", false, Some("false"), "false", "Set true for specialty high-feed cutters/inserts", &["false", "true"]),
                p("referenced", "bool", false, Some("true"), "false", "Whether this tool is already referenced in the controller offset table; set false (per tool or at top of tools { referenced: false }) to auto-generate a companion one-time Tool Setup G-code program", &["false", "true"]),
                p("station", "count", false, Some("1"), "5", "Explicit turret station number (lathe) matching the tool's loaded position in the machine (aliases: pocket, tool_number, index)", &[]),
                p("pocket", "count", false, Some("1"), "5", "Explicit ATC magazine pocket number (mill) matching the tool's loaded position in the machine (aliases: station, tool_number, index)", &[]),
                p("offset", "count", false, Some("1"), "12", "Optional explicit controller geometry/length offset register (defaults to the tool's station/pocket number; aliases: h_offset, d_offset)", &[]),
            ],
        ),
        op(
            "profile",
            "lathe",
            "geometry",
            "Named 2D lathe turning profile (`profile <name> (side: od|id) { start ... line ... arc ... }`)",
            vec![
                p("side", "enum", true, Some("od"), "od", "Whether profile defines an OD or ID contour", &["od", "id"]),
                p("start", "tuple_dia_z", true, Some("dia 0mm, z 0mm"), "dia 0mm, z 0mm", "Starting profile point with explicit dia and z", &[]),
                p("line", "tuple_dia_z", true, Some("dia 24mm, z -20mm"), "dia 24mm, z -20mm", "Linear profile segment with optional chamfer/fillet", &[]),
            ],
        ),
        op(
            "contour",
            "mill_3axis",
            "geometry",
            "Named 2D XY contour supporting multi-way `circle`, `rect`, `slot`, and `polygon` constructors",
            vec![
                p("center", "tuple_xy", false, Some("(0mm, 0mm)"), "(0mm, 0mm)", "Center point for rect, circle, slot, or regular polygon", &[]),
                p("size", "tuple_xy", false, Some("(80mm, 50mm)"), "(80mm, 50mm)", "Width and height for rect (with center or corner)", &[]),
                p("corner", "tuple_xy", false, None, "(-40mm, -25mm)", "Bottom-left origin corner for rect (alias: origin)", &[]),
                p("from", "tuple_xy", false, None, "(-20mm, 0mm)", "First opposite corner (rect) or start endpoint (slot)", &[]),
                p("to", "tuple_xy", false, None, "(20mm, 0mm)", "Opposite corner (rect) or end endpoint (slot)", &[]),
                p("p1", "tuple_xy", false, None, "(-10mm, 0mm)", "First construction point for 2/3-point circle or 3-point rect", &[]),
                p("p2", "tuple_xy", false, None, "(10mm, 0mm)", "Second construction point for 2/3-point circle or 3-point rect", &[]),
                p("p3", "tuple_xy", false, None, "(0mm, 10mm)", "Third point for circumcircle or angled 3-point rect", &[]),
                p("through", "tuple_xy", false, None, "(15mm, 0mm)", "Perimeter point for center+through circle", &[]),
                p("dia", "mm", false, Some("20mm"), "20mm", "Diameter for circle or circumscribed regular polygon", &[]),
                p("rad", "mm", false, Some("10mm"), "10mm", "Radius for circle or circumscribed regular polygon", &[]),
                p("corner_rad", "mm", false, Some("4mm"), "4mm", "Corner fillet radius for rect or polygon", &[]),
                p("corner_chamfer", "mm", false, Some("2mm"), "2mm", "Uniform corner chamfer size for polygon", &[]),
                p("fillet", "mm", false, Some("5mm"), "5mm", "Inline tangent corner fillet radius on start/line contour corners", &[]),
                p("chamfer", "mm", false, Some("2mm"), "2mm", "Inline corner chamfer size on start/line contour corners", &[]),
                p("angle", "deg", false, Some("0deg"), "0deg", "Rotation angle for rect, slot, or regular polygon", &[]),
                p("length", "mm", false, Some("34mm"), "34mm", "Overall length for center-based obround slot", &[]),
                p("width", "mm", false, Some("12mm"), "12mm", "Width for obround slot or p1/p2+width angled rect", &[]),
                p("sides", "count", false, Some("6"), "6", "Number of sides (>=3) for regular n-gon polygon", &[]),
                p("across_flats", "mm", false, Some("24mm"), "24mm", "Across-flats wrench size for regular polygon (e.g. hex)", &[]),
                p("points", "point_list", false, None, "[(0mm, 0mm), (30mm, 0mm), (15mm, 25mm)]", "Explicit vertex list for custom polygon", &[]),
                p("mirror", "list", false, None, "[y]", "Optional symmetry mirror axes ([x], [y], [x, y]) expanding operations on this contour cleanly across symmetry planes", &["[x]", "[y]", "[x, y]"]),
                p("coords", "enum", false, Some("drawing"), "centered", "Coordinate frame override when top-level coords { origin: ... } is active ('centered' opts out of drawing-origin shift)", &["drawing", "centered"]),
            ],
        ),
        op(
            "points",
            "mill_3axis",
            "geometry",
            "Named list of (x mm, y mm) hole/feature coordinates referenced by `at:` (supports optional `mirror: [x]|[y]|[x, y]` and `coords: centered`)",
            vec![
                p("point", "tuple_xy", true, Some("(0mm, 0mm)"), "(0mm, 0mm)", "Coordinate tuple `(x mm, y mm)`", &[]),
                p("mirror", "list", false, None, "[y]", "Optional symmetry mirror axes ([x], [y], [x, y]) expanding every point across symmetry planes with on-axis deduplication", &["[x]", "[y]", "[x, y]"]),
                p("coords", "enum", false, Some("drawing"), "centered", "Coordinate frame override when top-level coords { origin: ... } is active ('centered' opts out of drawing-origin shift)", &["drawing", "centered"]),
            ],
        ),
        op(
            "coords",
            "mill_3axis",
            "geometry",
            "Optional top-level drawing-origin coordinate frame shifting all `points` and `contour` declarations into stock-center coordinates",
            vec![
                p("origin", "tuple_xy | enum", true, Some("(312.5mm, 60mm)"), "(312.5mm, 60mm)", "Drawing origin in part coordinates `(cx, cy)` or `bottom_left` (with `size: (part_x, part_y)`) to subtract from all drawing-space geometry", &["bottom_left", "center"]),
                p("size", "tuple_xy", false, None, "(part_x, part_y)", "Part XY size used with `origin: bottom_left` to auto-compute `(part_x/2, part_y/2)` shift", &[]),
            ],
        ),
        op(
            "defaults",
            "core",
            "structure",
            "Scoped operation parameter defaults inside a program, setup, or step (`defaults { coolant: flood, tool: ..., speed: ..., feed: ... }`)",
            vec![
                p_coolant(),
                p("tool", "tool_ref", false, None, "csk_10", "Default tool inherited by operations that omit `tool`", &[]),
                p("speed", "m/min | rpm", false, None, "2200 rpm", "Default spindle speed inherited by operations that omit `speed`", &[]),
                p("feed", "mm/min | mm/rev", false, None, "250 mm/min", "Default feed rate inherited by operations that omit `feed`", &[]),
            ],
        ),
        op(
            "macro",
            "core",
            "abstraction",
            "Reusable non-recursive operation template (`macro name(arg1, arg2) { ... }`)",
            vec![
                p("params", "ident_list", true, Some("locations, depth"), "locations, depth", "Macro parameter names", &[]),
            ],
        ),
        op(
            "setup",
            "core",
            "structure",
            "Physical machine setup (`setup \"Title\" (axis: +Z) { workholding, datum, safety, step... }`)",
            vec![
                p("title", "string", true, Some("\"Op 1 - Top Side\""), "\"Op 1 - Top Side\"", "Human-readable setup name", &[]),
                p("axis", "enum", false, Some("+Z"), "+Z", "Tool approach axis for milling", &["+Z", "-Z", "+X", "-X", "+Y", "-Y"]),
            ],
        ),
        op(
            "work_plane",
            "mill_5axis",
            "5axis",
            "3+2 tilted work plane (`work_plane \"Face\" (tilt_a: 90deg, rotate_c: 0deg, origin: (0mm, -38mm, -24mm)) { ... }`)",
            vec![
                p("tilt_a", "deg", false, Some("90deg"), "90deg", "A-axis tilt angle in degrees (trunnion_ac)", &[]),
                p("tilt_b", "deg", false, Some("0deg"), "0deg", "B-axis tilt angle in degrees (trunnion_bc / head_table_bc)", &[]),
                p("rotate_c", "deg", false, Some("0deg"), "0deg", "C-axis rotary index angle in degrees", &[]),
                p("origin", "tuple_xyz", true, Some("(0mm, 0mm, 0mm)"), "(0mm, -38mm, -24mm)", "Local work-plane origin in global workpiece coordinates", &[]),
            ],
        ),
        op(
            "step",
            "core",
            "structure",
            "Logical manufacturing step inside a setup; maps directly to G-code via SourceMap",
            vec![
                p("title", "string", true, Some("\"Face top surface\""), "\"Face top surface\"", "Plain-English step title shown in timeline & NC comments", &[]),
                p("order", "enum", false, Some("batched"), "batched", "Optional step header `(order: strict)` freezes step order as an optimizer barrier", &["batched", "strict"]),
            ],
        ),
        op(
            "workholding",
            "core",
            "setup_section",
            "Chuck, vise, soft jaws, dovetail vise, 5-axis vise, or strap-clamp keep-out geometry",
            vec![
                p("type", "enum", false, Some("vise"), "vise", "Milling workholding type", &["vise", "soft_jaws", "strap_clamps", "toe_clamps", "dowel_subplate", "vise_v_block", "dovetail_vise", "five_axis_vise", "riser", "pyramid", "zero_point_chuck"]),
                p("chuck", "enum", false, Some("hard_3jaw"), "hard_3jaw", "Lathe chuck type", &["hard_3jaw", "soft_3jaw", "soft_jaws", "collet", "collet_hex"]),
                p("jaw_face_z", "mm", false, Some("-95mm"), "-95mm", "Lathe chuck jaw front face Z for collision checking", &[]),
                p("grip_len", "mm", false, Some("25mm"), "25mm", "Axial chuck jaw grip length on bar stock (lathe)", &[]),
                p("steady_rest", "bool", false, Some("false"), "false", "Set true when a lathe steady rest supports slender bar stock during turning", &["false", "true"]),
                p("tailstock_pre_centered", "bool", false, Some("false"), "false", "Set true if lathe bar stock already has a center hole drilled prior to this setup", &["false", "true"]),
                p("jaw_top_z", "mm", false, Some("-24mm"), "-24mm", "Milling vise jaw top Z for collision checking", &[]),
                p("vise_top_z", "mm", false, Some("-52mm"), "-52mm", "5-axis vise / dovetail vise top face Z", &[]),
                p("grip_z", "mm", false, Some("-52mm"), "-52mm", "5-axis dovetail or jaw grip Z plane", &[]),
                p("riser_height", "mm", false, Some("45mm"), "45mm", "5-axis fixture riser height above trunnion platter", &[]),
                p("parallels_top_z", "mm", false, None, "-22mm", "Optional parallels Z level for through-hole clearance warning", &[]),
                p("from_setup", "count", false, None, "1", "Prior setup index to inherit finished CAD geometry from", &[]),
                p("workpiece", "enum", false, Some("parted"), "remaining_stock", "Lathe carried workpiece source on Setup 2+ (`parted`, `remaining_stock`, or `stock`)", &["parted", "remaining_stock", "stock"]),
                p("pause", "enum", false, Some("m00"), "m01", "Inter-setup stop mode for `remaining_stock` chains (`m00` mandatory stop, `m01` optional stop, `none` continuous run)", &["m00", "m01", "none"]),
                p(
                    "flip",
                    "string",
                    false,
                    None,
                    "\"flip_front_to_back\"",
                    "Plain-English 6-sided workpiece orientation move relative to from_setup (legacy angle aliases also accepted)",
                    &[
                        "\"flip_front_to_back\"",
                        "\"flip_left_to_right\"",
                        "\"stand_right_up\"",
                        "\"stand_left_up\"",
                        "\"stand_front_up\"",
                        "\"stand_back_up\"",
                        "\"none\"",
                        "\"turn_90_cw\"",
                        "\"turn_90_ccw\"",
                        "\"turn_180\"",
                    ],
                ),
                p("pins", "pin_list", false, None, "[pin(name: \"pin_a\", at: (-44mm, 0mm), dia: 8mm, height: 14mm)]", "Ground steel dowel pins for dowel_subplate workholding", &[]),
                p("keep_out", "clamp_list", false, None, "[clamp(name: \"c1\", edge: \"+y\", at: 0mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, mirror: [y])]", "Active strap-clamp or toe-clamp keep-out zones (supports edge: \"+x\"|\"-x\"|\"+y\"|\"-y\"|front|rear|left|right with at/width/bite/overhang, or center/size, plus mirror: [x], [y], [x, y])", &[]),
                p("stages", "stage_list | ident", false, None, "[stage(name: \"1A\", keep_out: [clamp(name: \"end\", edge: \"+x\", width: 44mm, bite: 35mm, overhang: 40mm, z_top: 18mm, mirror: [x])]), stage(name: \"1B\", keep_out: [clamp(name: \"edge\", edge: \"+y\", at: 110mm, width: 40mm, bite: 18mm, overhang: 40mm, z_top: 18mm, mirror: [x, y])])]", "Multi-stage in-place workholding stages (2, 3, or N), or `inherit` when `from_setup: N` is set to inherit Setup N's stages (re-evaluating `edge:` clamps against this setup's workpiece bounds)", &["inherit"]),
                p("clamp_clearance", "mm", false, Some("2.0mm"), "3.0mm", "Extra XY radial safety clearance beyond cutter/holder radius around active clamps", &[]),
                p("blend_overlap", "mm", false, Some("3.0mm"), "4.0mm", "XY overlap where split face_mill passes or profile contours rejoin across stages", &[]),
                p("allow_overlapping_stages", "bool", false, Some("false"), "false", "Allow consecutive stage clamp footprints to overlap (only when locating pins hold datum)", &[]),
            ],
        ),
        op(
            "datum",
            "core",
            "setup_section",
            "Work coordinate origin (G54/G55) definition for the setup",
            vec![
                p("work_offset", "string", false, Some("\"G54\""), "\"G54\"", "Work coordinate offset (G54, G55, G56, ...)", &["\"G54\"", "\"G55\"", "\"G56\"", "\"G57\""]),
                p("xy_from_datum", "string", false, None, "\"D_CENTER_BORE\"", "Published datum_tag from an earlier setup used to align XY", &[]),
                p("part_thickness", "mm", false, None, "20mm", "Finished part thickness for two-sided carry-over & breakthrough checks", &[]),
                p("x_zero", "ident", false, Some("stock_center"), "stock_center", "X datum reference: block stock is programmed from its centre (CNC-M15); op1_front_face for stock from another program", &["stock_center", "center", "part_center", "datum_bore", "op1_front_face"]),
                p("y_zero", "ident", false, Some("stock_center"), "stock_center", "Y datum reference: block stock is programmed from its centre (CNC-M15); shaft_centerline for stock from another program", &["stock_center", "center", "part_center", "datum_bore", "shaft_centerline"]),
                p("z_zero", "ident", true, Some("finished_top_face"), "finished_top_face", "Z datum reference", &["finished_top_face", "finished_front_face", "finished_bottom_face", "stock_top", "shaft_centerline"]),
            ],
        ),
        op(
            "safety",
            "core",
            "setup_section",
            "Mandatory safety planes and limits enforced at compile time (can also be declared once at top-level program scope and inherited/overridden per setup)",
            vec![
                p("retract_z", "mm", false, Some("30mm"), "30mm", "Positive rapid retract Z plane above part & clamps (mill_3axis)", &[]),
                p("clearance_z", "mm", false, Some("2mm"), "2mm", "Approach clearance plane above stock/face", &[]),
                p("cut_direction", "enum", false, Some("climb"), "climb", "Milling cut direction preserved across mirror transforms", &["climb", "conventional"]),
                p("safe_index", "tuple_dia_z", false, Some("(dia 180mm, z 50mm)"), "(dia 180mm, z 50mm)", "Mandatory lathe turret safe indexing coordinate", &[]),
                p("max_spindle", "rpm", false, Some("2500 rpm"), "2500 rpm", "Mandatory G50 spindle RPM clamp when lathe uses CSS (m/min)", &[]),
                p("clearance_rad", "mm", false, Some("2mm"), "2mm", "Lathe radial rapid clearance above stock", &[]),
                p("jaw_margin", "mm", false, Some("2mm"), "2mm", "Extra axial clearance margin from lathe chuck jaws", &[]),
                p("tool_order", "enum", false, Some("batched"), "batched", "Per-setup tool-change optimization policy (batched vs strict)", &["batched", "strict"]),
            ],
        ),
        op(
            "apply",
            "core",
            "control",
            "Apply geometric pattern/symmetry transforms (`mirror_x`, `mirror_y`, `rotate`, `grid`, `bolt_circle`, `axial_repeat`)",
            vec![
                p(
                    "transform",
                    "enum",
                    true,
                    Some("mirror_x"),
                    "mirror_x",
                    "Transform or comma-separated transform list",
                    &[
                        "mirror_x",
                        "mirror_y",
                        "rotate(angle: 90deg, around: (0mm, 0mm))",
                        "grid(origin: (-40mm, -25mm), nx: 2, ny: 2, dx: 80mm, dy: 50mm)",
                        "bolt_circle(center: (0mm, 0mm), dia: 40mm, count: 4, start_angle: 45deg)",
                        "axial_repeat(count: 2, pitch_z: -12mm)",
                    ],
                ),
            ],
        ),
        op(
            "repeat",
            "core",
            "control",
            "Bounded compile-time loop (`repeat N times as i { ... }`)",
            vec![
                p("count", "count", true, Some("2"), "2", "Number of iterations (capped at 1000)", &[]),
                p("var", "ident", false, Some("i"), "i", "Optional 0-based loop index variable", &[]),
            ],
        ),
        op(
            "for",
            "core",
            "control",
            "Bounded typed range or collection loop (`for z in -2mm..-10mm step -2mm { ... }`, `for pt in holes_A { ... }`, `for d in [1.50mm, 3.05mm] { ... }`)",
            vec![
                p("var", "ident", true, Some("i"), "i", "Loop variable name", &[]),
                p("start", "expr", true, Some("0mm"), "0mm", "Start quantity or collection (points name / literal list)", &[]),
                p("end", "expr", false, Some("20mm"), "20mm", "End quantity for range loops (same unit as start)", &[]),
                p("step", "expr", false, Some("5mm"), "5mm", "Step quantity for range loops (same unit as start)", &[]),
            ],
        ),
        op(
            "assert",
            "core",
            "safety",
            "Compile-time physical invariant check (`assert <condition> : \"message\"`)",
            vec![
                p("condition", "expr", true, Some("wall >= 2mm"), "wall >= 2mm", "Boolean physical comparison", &[]),
                p("message", "string", true, Some("\"Minimum wall thickness violated\""), "\"Minimum wall thickness violated\"", "Diagnostic message emitted when assertion fails", &[]),
            ],
        ),
    ];

    // Add mill_turn part_transfer operation
    let mut operations = operations;
    operations.push(op(
        "part_transfer",
        "mill_turn",
        "Transfer",
        "Synchronize main & sub-spindles (M511), grip part in sub-chuck (M306), part off, and retract to Op 2 (G55)",
        vec![
            p("sub_grip_len", "length", true, Some("20mm"), "20mm", "Sub-spindle chuck grip length on transferred workpiece", &[]),
            p("sync_rpm", "spindle_speed", false, Some("800 rpm"), "800 rpm", "Synchronized main/sub-spindle RPM during transfer", &[]),
            p("part_off_tool", "tool", true, Some("cutoff"), "cutoff", "Parting/cutoff tool name from tools block", &[]),
            p("at_z", "length", true, Some("-82mm"), "-82mm", "Z coordinate of parting cut along bar", &[]),
            p("speed", "surface_speed", false, Some("110 m/min"), "110 m/min", "Cutting speed for part-off", &[]),
            p("feed", "feed_rev", false, Some("0.08 mm/rev"), "0.08 mm/rev", "Part-off feed per revolution", &[]),
            p_coolant(),
        ],
    ));

    ClearncSchema {
        spec_version: "v1".into(),
        engine_version: env!("CARGO_PKG_VERSION").into(),
        flavors: vec!["lathe".into(), "mill_3axis".into(), "mill_5axis".into(), "mill_turn".into()],
        controllers,
        machines,
        units,
        transforms,
        operations,
        blocks,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashSet;

    #[test]
    fn schema_covers_all_lathe_mill3_ops_and_blocks() {
        let schema = build_schema();
        assert_eq!(schema.spec_version, "v1");
        assert_eq!(schema.flavors, vec!["lathe", "mill_3axis", "mill_5axis", "mill_turn"]);

        let lathe_ops: HashSet<&str> = schema
            .operations
            .iter()
            .filter(|o| o.flavor == "lathe")
            .map(|o| o.name.as_str())
            .collect();
        for &name in LATHE_OP_NAMES {
            assert!(lathe_ops.contains(name), "Missing lathe op in schema: {name}");
        }

        let mill_ops: HashSet<&str> = schema
            .operations
            .iter()
            .filter(|o| o.flavor == "mill_3axis")
            .map(|o| o.name.as_str())
            .collect();
        for &name in MILL3_OP_NAMES {
            assert!(mill_ops.contains(name), "Missing mill_3axis op in schema: {name}");
        }

        let blocks: HashSet<&str> = schema.blocks.iter().map(|b| b.name.as_str()).collect();
        for &name in BLOCK_NAMES {
            assert!(blocks.contains(name), "Missing block in schema: {name}");
        }

        for entry in schema.operations.iter().chain(schema.blocks.iter()) {
            assert!(!entry.summary.is_empty(), "Empty summary for {}", entry.name);
            assert!(!entry.category.is_empty(), "Empty category for {}", entry.name);
            assert!(
                matches!(entry.flavor.as_str(), "lathe" | "mill_3axis" | "mill_5axis" | "mill_turn" | "core"),
                "Invalid flavor '{}' for {}",
                entry.flavor,
                entry.name
            );
            assert!(
                !entry.params.is_empty(),
                "Entry '{}' ({}) must declare ordered params",
                entry.name,
                entry.flavor
            );
            for param in &entry.params {
                assert!(!param.name.is_empty());
                assert!(!param.unit_type.is_empty());
                assert!(!param.placeholder.is_empty());
                assert!(!param.description.is_empty());
            }
        }
    }

    #[test]
    fn schema_serializes_cleanly_to_json() {
        let schema = build_schema();
        let json = serde_json::to_value(&schema).expect("serialize schema");
        assert_eq!(json["spec_version"], "v1");
        assert!(json["operations"].as_array().unwrap().len() >= 30);
        assert!(json["blocks"].as_array().unwrap().len() >= 19);
        assert!(json["controllers"]["lathe"].as_array().unwrap().len() == 12);
        assert!(json["controllers"]["mill_3axis"].as_array().unwrap().len() == 25);
        assert!(json["controllers"]["mill_5axis"].as_array().unwrap().len() == 15);
        assert!(json["controllers"]["mill_turn"].as_array().unwrap().len() == 3);
        assert_eq!(json["machines"].as_array().unwrap().len(), 55);
    }
}
