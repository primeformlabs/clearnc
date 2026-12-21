//! Controller-neutral MotionPlan, tooling maps, post-processor options,
//! cycle-time estimator, and bidirectional SourceMap for ClearNC v2.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

/// Decoupled controller tool assignment: physical magazine/turret slot (`tool_number`),
/// optional length offset register (`length_offset_number`, defaults to `tool_number`),
/// and optional diameter/radius offset register (`diameter_offset_number`, defaults to `tool_number`).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ToolSlot {
    pub tool_number: usize,
    #[serde(default, alias = "length_offset")]
    pub length_offset_number: Option<usize>,
    #[serde(default, alias = "diameter_offset")]
    pub diameter_offset_number: Option<usize>,
}

impl ToolSlot {
    pub const fn simple(tool_number: usize) -> Self {
        Self {
            tool_number,
            length_offset_number: None,
            diameter_offset_number: None,
        }
    }

    pub const fn new(
        tool_number: usize,
        length_offset_number: Option<usize>,
        diameter_offset_number: Option<usize>,
    ) -> Self {
        Self {
            tool_number,
            length_offset_number,
            diameter_offset_number,
        }
    }

    pub const fn h_offset(self) -> usize {
        match self.length_offset_number {
            Some(h) => h,
            None => self.tool_number,
        }
    }

    pub const fn d_offset(self) -> usize {
        match self.diameter_offset_number {
            Some(d) => d,
            None => self.tool_number,
        }
    }
}

/// Maps ClearNC tool names to decoupled `(T, H, D)` controller registers.
pub type ToolingMap = HashMap<String, ToolSlot>;

/// Convert a legacy `HashMap<String, usize>` (tool name -> pocket number) into a `ToolingMap`
/// where `H` and `D` default to `T`.
pub fn tooling_map_from_pockets(pockets: &HashMap<String, usize>) -> ToolingMap {
    pockets
        .iter()
        .map(|(k, &v)| (k.clone(), ToolSlot::simple(v)))
        .collect()
}

/// Specification for emitting a soft-jaw pocket sub-program alongside a milling setup.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SoftJawSpec {
    pub contour_name: String,
    pub pocket_points: Vec<(f64, f64)>,
    pub pocket_depth_mm: f64,
    #[serde(default = "default_soft_jaw_step_down")]
    pub step_down_mm: f64,
    #[serde(default = "default_soft_jaw_retract")]
    pub retract_z_mm: f64,
    #[serde(default = "default_soft_jaw_clearance")]
    pub clearance_z_mm: f64,
    #[serde(default)]
    pub tool_name: Option<String>,
    #[serde(default = "default_soft_jaw_rpm")]
    pub spindle_rpm: f64,
    #[serde(default = "default_soft_jaw_feed")]
    pub feed_mm_min: f64,
}

fn default_soft_jaw_step_down() -> f64 {
    2.5
}
fn default_soft_jaw_retract() -> f64 {
    25.0
}
fn default_soft_jaw_clearance() -> f64 {
    2.0
}
fn default_soft_jaw_rpm() -> f64 {
    6000.0
}
fn default_soft_jaw_feed() -> f64 {
    1000.0
}

/// Optional per-stage recovery override for multi-stage 3-axis milling (`Issue #39`).
/// Lets operators skip facing/ops for a stage, specify a pre-machined Z surface (`already_at_z_mm`),
/// or override a stage's raw stock top Z (`from_z_mm`) without hand-editing G-code.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct StageRecoveryOverride {
    /// Stage selector (stage name or 1-based index, e.g. `"Stage 1A"`, `"1A"`, `"1"`).
    pub stage: String,
    /// Skip `face_mill` operations in this stage.
    pub skip_facing: bool,
    /// Skip ALL operations in this stage.
    pub skip_all_ops: bool,
    /// Pre-machined top Z height (mm) for this stage when facing is skipped (e.g. `-1.5`).
    pub already_at_z_mm: Option<f64>,
    /// Override initial raw stock top Z (mm) for this stage (e.g. `0.3` for thicker stock).
    pub from_z_mm: Option<f64>,
}

/// Production post-processor options for 3-axis VMC (`mitsubishi_m80`, `fanuc_mill`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill3PostOptions {
    /// Override active `G52 X.. Y.. Z..` vise-station shift per 1-based setup index.
    #[serde(default)]
    pub g52_shifts: HashMap<usize, [f64; 3]>,
    /// Override work offset (`G54`..`G59`) per 1-based setup index.
    #[serde(default)]
    pub work_offsets: HashMap<usize, String>,
    /// Extra datum-instruction header comments per 1-based setup index.
    #[serde(default)]
    pub datum_comments: HashMap<usize, Vec<String>>,
    /// Emit `T{next}` pre-staging block right after `T{cur} M06` for ATC double-arm changers.
    #[serde(default)]
    pub prestage_next_tool: bool,
    /// Flip `G02`/`G03` arc direction automatically on `-Z` approach setups (opt-in legacy D2O option;
    /// ClearNC already generates setup-local `+Z`-looking-down arcs for flipped setups, so flipping
    /// them turns 90° exterior corners into 270° part-crashing sweeps).
    #[serde(default)]
    pub flip_arcs_on_neg_z: bool,
    /// Emit dedicated soft-jaw pocket sub-programs (`setup_N_soft_jaws`) when a setup uses `soft_jaws`.
    #[serde(default)]
    pub emit_soft_jaw_subprograms: bool,
    /// Emit `(D..)` diameter offset annotation / G41-G42 compatibility when D != T.
    #[serde(default = "default_true")]
    pub emit_diameter_offset_comment: bool,
    /// Emit `M01` optional stop at safe Z-home before each tool change (after the first tool).
    #[serde(default)]
    pub optional_stop_on_tool_change: bool,
    /// Emit deterministic, self-contained `N`-numbered safe-restart blocks (`N100`, `N200`, ...)
    /// with full dialect-appropriate modal reset, work offset, safe Z-home, and tool/spindle/coolant
    /// restore at every tool change, workholding stage boundary (`clamp_swap`), and major step boundary.
    #[serde(default)]
    pub safe_restart_blocks: bool,
    /// First-article proving mode (`--prove`): enables `optional_stop_on_tool_change`,
    /// `safe_restart_blocks`, proving header banner, and Z-approach distance-to-go (`DTG`)
    /// checkpoint comments before the first Z plunge of each tool/step.
    #[serde(default)]
    pub prove_mode: bool,
    /// Multi-stage export filter: compile ONLY the specified stage (name or 1-based index, e.g. `"Stage 1A"` or `"1"`).
    #[serde(default)]
    pub only_stage: Option<String>,
    /// Multi-stage resume filter: skip earlier stages and resume from the specified stage (e.g. `"Stage 1B"` or `"2"`).
    #[serde(default)]
    pub resume_from_stage: Option<String>,
    /// Optional per-stage recovery overrides (skip facing/ops, pre-machined `already_at_z`, uneven `from_z`).
    #[serde(default)]
    pub stage_overrides: Vec<StageRecoveryOverride>,
    /// Override whether leading/trailing `%` tape-framing lines are emitted (`None` = dialect default:
    /// `false` on Mitsubishi M80/M80V memory `.NC` to prevent `P36` EOR alarm, `true` on Fanuc/Haas/Mazak/Brother).
    #[serde(default)]
    pub include_tape_percent: Option<bool>,
}

fn default_true() -> bool {
    true
}

impl Default for Mill3PostOptions {
    fn default() -> Self {
        Self {
            g52_shifts: HashMap::new(),
            work_offsets: HashMap::new(),
            datum_comments: HashMap::new(),
            prestage_next_tool: false,
            flip_arcs_on_neg_z: false,
            emit_soft_jaw_subprograms: false,
            emit_diameter_offset_comment: true,
            optional_stop_on_tool_change: false,
            safe_restart_blocks: false,
            prove_mode: false,
            only_stage: None,
            resume_from_stage: None,
            stage_overrides: Vec::new(),
            include_tape_percent: None,
        }
    }
}

/// Lathe threading G-code cycle format.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ThreadCycleMode {
    /// Multi-pass `G92 X.. Z.. F..` blocks (ClearNC v1 default).
    G92,
    /// Two-line Syntec 22TA / Fanuc `G76 P.. Q.. R..` + `G76 X.. Z.. R.. P.. Q.. F..`.
    G76TwoLine,
    /// One-line Fanuc `G76 X.. Z.. I.. K.. D.. A.. F..`.
    G76OneLine,
}

/// Production post-processor options for Lathe (`syntec_22ta`, `fanuc_lathe`).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LathePostOptions {
    /// Optional global override for threading cycle (`G76TwoLine`, `G76OneLine`, `G92`).
    /// When `None`, each `thread` op's own `cycle` field is honored (defaulting to `G92`).
    #[serde(default)]
    pub thread_cycle: Option<ThreadCycleMode>,
    /// M-code to engage tailstock quill (default `"M21"`).
    #[serde(default = "default_tailstock_engage")]
    pub tailstock_engage_code: String,
    /// M-code to retract tailstock quill (default `"M22"`).
    #[serde(default = "default_tailstock_retract")]
    pub tailstock_retract_code: String,
    /// If true, emit separate NC programs per setup (`CompiledGcode::Setups`) instead of a combined single file.
    #[serde(default)]
    pub split_setups: bool,
    /// Emit `G28 U0.` / `G28 W0.` before tool changes and program end (Syntec/Fanuc shop convention).
    #[serde(default)]
    pub use_g28_home: bool,
    /// First-article proving mode (`--prove`): proving banner, `M01` optional stops at every tool /
    /// stage boundary, safe-restart headers, and Z/X approach distance-to-go (`DTG`) check comments.
    #[serde(default)]
    pub prove_mode: bool,
    /// Emit self-contained `N`-numbered safe-restart headers (full modal reset, work offset,
    /// `G50 S<max>`, safe index, tool/spindle restore) at every tool and stage boundary.
    #[serde(default)]
    pub safe_restart: bool,
}

fn default_tailstock_engage() -> String {
    "M21".into()
}
fn default_tailstock_retract() -> String {
    "M22".into()
}

impl Default for LathePostOptions {
    fn default() -> Self {
        Self {
            thread_cycle: None,
            tailstock_engage_code: default_tailstock_engage(),
            tailstock_retract_code: default_tailstock_retract(),
            split_setups: false,
            use_g28_home: false,
            prove_mode: false,
            safe_restart: false,
        }
    }
}

/// Production post-processor options for 5-axis milling (`fanuc_5axis`, `siemens_5axis`, ...).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Mill5PostOptions {
    /// First-article proving mode (`--prove`): banner, `M01` at every tool change, safe-restart
    /// headers and `DTG` approach checks.
    pub prove_mode: bool,
    /// Emit self-contained `N`-numbered safe-restart headers (`G49` / `TRAFOOF` / `G69` cancel,
    /// rotary safe home, `M01`) at every tool boundary.
    pub safe_restart: bool,
    /// Override whether leading/trailing `%` tape-framing lines are emitted (`None` = dialect default).
    pub include_tape_percent: Option<bool>,
}

/// Production post-processor options for mill-turn (`mazak_integrex_*`, `okuma_multus_*`, ...).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct MillTurnPostOptions {
    /// First-article proving mode (`--prove`): banner, `M01` at every tool change, safe-restart
    /// headers and `DTG` approach checks.
    pub prove_mode: bool,
    /// Emit self-contained `N`-numbered safe-restart headers at turning / live-milling mode
    /// transitions and tool boundaries.
    pub safe_restart: bool,
}

/// Companion One-Time Tool Setup G-code generation options (`tool_setup_gcode`).
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ToolSetupOptions {
    /// When true, include all used tools in the companion one-time Tool Setup G-code program
    /// unless explicitly marked `referenced: true` in source or overridden in `tool_referenced_overrides`.
    pub include_all_tools: bool,
    /// Explicit per-tool referenced overrides from Studio UI / Tool Crib:
    /// `true` = already touched off (skip in setup program), `false` = force inclusion.
    #[serde(default)]
    pub tool_referenced_overrides: HashMap<String, bool>,
    /// Override whether leading/trailing `%` tape-framing lines are emitted (`None` = dialect default).
    #[serde(default)]
    pub include_tape_percent: Option<bool>,
}

/// Unified compile configuration for `compile_program_with_config` and `compile_ast`.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct CompileOptions {
    #[serde(default)]
    pub controller: Option<String>,
    #[serde(default)]
    pub tooling_map: Option<ToolingMap>,
    #[serde(default)]
    pub program_number: Option<u32>,
    #[serde(default)]
    pub optimize_tool_changes: Option<bool>,
    #[serde(default)]
    pub resolution: Option<String>,
    #[serde(default)]
    pub mill3_post: Mill3PostOptions,
    #[serde(default)]
    pub lathe_post: LathePostOptions,
    #[serde(default)]
    pub mill5_post: Mill5PostOptions,
    #[serde(default)]
    pub millturn_post: MillTurnPostOptions,
    #[serde(default)]
    pub tool_setup: ToolSetupOptions,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct Move {
    pub kind: String,
    pub x: Option<f64>,
    pub y: Option<f64>,
    pub z: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tx: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ty: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tz: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_plane: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_offset: Option<String>,
    pub dia: Option<f64>,
    pub i: Option<f64>,
    pub j: Option<f64>,
    pub r: Option<f64>,
    pub feed: Option<f64>,
    pub feed_mode: Option<String>,
    pub spindle_rpm: Option<f64>,
    pub surface_speed_m_min: Option<f64>,
    pub max_rpm: Option<f64>,
    pub spindle_dir: Option<String>,
    pub coolant: Option<String>,
    pub tool_name: Option<String>,
    pub meta: serde_json::Value,
    pub setup_title: String,
    pub step_index: usize,
    pub step_title: String,
    pub op_kind: String,
    pub source_line: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_line: Option<usize>,
    pub transform_label: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetupMotion {
    pub index: usize,
    pub title: String,
    pub orientation: String,
    pub work_offset: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub work_offsets: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub station_order: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub g52_shift: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub datum_comments: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub soft_jaw: Option<SoftJawSpec>,
    #[serde(default)]
    pub flipped: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_pause: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engagement_opt: Option<crate::setup_opt::EngagementModulationStats>,
    pub moves: Vec<Move>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MotionPlan {
    pub program_name: String,
    pub flavor: String,
    pub material: String,
    pub tools_used: Vec<String>,
    /// Tool names in exact top-level `tools { ... }` declaration order (1-based fallback numbering).
    #[serde(default)]
    pub tools_declared: Vec<String>,
    /// Explicit station/pocket/offset slots declared directly inside `tool { station: N, ... }`.
    #[serde(default)]
    pub tool_declared_slots: HashMap<String, ToolSlot>,
    pub setups: Vec<SetupMotion>,
}

impl MotionPlan {
    /// Resolve canonical tool station/pocket and H/D offsets with strict precedence:
    /// 1. Explicit `station` / `pocket` / `tool_number` / `index` declared directly on the tool
    ///    in the program source (`self.tool_declared_slots`) — always honored over background defaults,
    /// 2. External `tooling_map` override (e.g., Studio Tool Crib / CLI `--tooling`) for tools
    ///    without an explicit station/pocket in the program,
    /// 3. 1-based top-level `tools { ... }` declaration order (automatically skipping numbers
    ///    already claimed by explicit assignments so two tools never collide on the same station).
    /// Falls back cleanly to `tools_used` order only for synthetic plans without `tools_declared`.
    pub fn resolve_tool_slot_map(
        &self,
        tooling_map: Option<&ToolingMap>,
    ) -> HashMap<String, ToolSlot> {
        let mut map = HashMap::new();
        let mut claimed_numbers = std::collections::HashSet::new();

        // Pass 1a: register all explicitly declared tool numbers from program source (`tools { ... }`).
        // Explicit source declarations ALWAYS take precedence over background `tooling_map` entries.
        let mut declared_claimed = std::collections::HashSet::new();
        for tname in self.tools_declared.iter().chain(self.tools_used.iter()) {
            if map.contains_key(tname) {
                continue;
            }
            if let Some(slot) = self.tool_declared_slots.get(tname).copied() {
                declared_claimed.insert(slot.tool_number);
                claimed_numbers.insert(slot.tool_number);
                map.insert(tname.clone(), slot);
            }
        }

        // Pass 1b: register external `tooling_map` overrides (Studio Tool Crib / CLI `--tooling`)
        // only when the tool has no explicit source declaration AND the external slot does not
        // collide with a pocket explicitly claimed in program source.
        if let Some(tmap) = tooling_map {
            for tname in self.tools_declared.iter().chain(self.tools_used.iter()) {
                if map.contains_key(tname) {
                    continue;
                }
                if let Some(slot) = tmap.get(tname).copied() {
                    if !declared_claimed.contains(&slot.tool_number) {
                        claimed_numbers.insert(slot.tool_number);
                        map.insert(tname.clone(), slot);
                    }
                }
            }
        }

        // Second pass: assign remaining tools by 1-based declaration order (skipping claimed numbers).
        let mut next_free = 1usize;
        for (idx, tname) in self.tools_declared.iter().enumerate() {
            if map.contains_key(tname) {
                continue;
            }
            let preferred = idx + 1;
            let chosen = if !claimed_numbers.contains(&preferred) {
                preferred
            } else {
                while claimed_numbers.contains(&next_free) {
                    next_free += 1;
                }
                let n = next_free;
                next_free += 1;
                n
            };
            claimed_numbers.insert(chosen);
            map.insert(tname.clone(), ToolSlot::simple(chosen));
        }

        // Third pass: synthetic plans that populated `tools_used` without `tools_declared`.
        for tname in &self.tools_used {
            if map.contains_key(tname) {
                continue;
            }
            while claimed_numbers.contains(&next_free) {
                next_free += 1;
            }
            let chosen = next_free;
            next_free += 1;
            claimed_numbers.insert(chosen);
            map.insert(tname.clone(), ToolSlot::simple(chosen));
        }
        map
    }

    /// Resolve canonical 1-based tool pocket/station numbers using the exact same precedence as
    /// [`Self::resolve_tool_slot_map`].
    pub fn resolve_pocket_map(
        &self,
        tooling_map: Option<&HashMap<String, usize>>,
    ) -> HashMap<String, usize> {
        let tmap = tooling_map.map(tooling_map_from_pockets);
        self.resolve_tool_slot_map(tmap.as_ref())
            .into_iter()
            .map(|(k, slot)| (k, slot.tool_number))
            .collect()
    }
    pub fn estimate_cycle_seconds(&self, rapid_mm_min: f64, tool_change_s: f64) -> f64 {
        let mut total_s = 0.0;
        for setup in &self.setups {
            let (mut cx, mut cy, mut cz) = (0.0, 0.0, 0.0);
            let mut cur_feed = 300.0;
            let mut cur_rpm = 1000.0;
            for mv in &setup.moves {
                if mv.kind == "spindle" {
                    if let Some(rpm) = mv.spindle_rpm {
                        cur_rpm = rpm;
                    } else if mv.surface_speed_m_min.is_some() {
                        cur_rpm = mv.max_rpm.unwrap_or(2500.0).min(1200.0);
                    }
                    continue;
                }
                if let Some(f) = mv.feed {
                    cur_feed = if mv.feed_mode.as_deref() == Some("mm_rev") {
                        f * cur_rpm
                    } else {
                        f
                    };
                }
                let (dt, nx, ny, nz) = estimate_move_seconds(
                    mv,
                    cx,
                    cy,
                    cz,
                    cur_feed,
                    cur_rpm,
                    rapid_mm_min,
                    tool_change_s,
                );
                total_s += dt;
                cx = nx;
                cy = ny;
                cz = nz;
            }
        }
        (total_s * 100.0).round() / 100.0
    }
}

/// True circular / helical arc length for an `arc_cw` / `arc_ccw` move from `(cx, cy, cz)`
/// to `(nx, ny, nz)`, properly handling full 360° circles & helices where start XY == end XY.
pub fn estimate_arc_length_mm(mv: &Move, cx: f64, cy: f64, cz: f64, nx: f64, ny: f64, nz: f64) -> f64 {
    let chord_3d = ((nx - cx).powi(2) + (ny - cy).powi(2) + (nz - cz).powi(2)).sqrt();
    let cw = mv.kind == "arc_cw";

    // Lathe XZ plane arc (cx/nx = radius, cz/nz = Z)
    if mv.dia.is_some() {
        if let Some(r_raw) = mv.r {
            let r_abs = r_raw.abs();
            let chord_2d = (nx - cx).hypot(nz - cz);
            if r_abs > 1e-6 && chord_2d > 1e-6 {
                let half = (chord_2d * 0.5).min(r_abs);
                let minor = 2.0 * (half / r_abs).asin();
                let theta = if r_raw < 0.0 { std::f64::consts::TAU - minor } else { minor };
                return r_abs * theta;
            }
        }
        return chord_3d;
    }

    // Mill XY / helical arc via I/J incremental center offset
    if mv.i.is_some() || mv.j.is_some() {
        let iv = mv.i.unwrap_or(0.0);
        let jv = mv.j.unwrap_or(0.0);
        let rad = iv.hypot(jv);
        if rad > 1e-6 {
            let acx = cx + iv;
            let acy = cy + jv;
            let same_xy = (nx - cx).hypot(ny - cy) < 1e-4;
            let sweep = if same_xy {
                std::f64::consts::TAU
            } else {
                let a0 = (cy - acy).atan2(cx - acx);
                let a1 = (ny - acy).atan2(nx - acx);
                let mut d = a1 - a0;
                if cw {
                    while d >= -1e-6 {
                        d -= std::f64::consts::TAU;
                    }
                } else {
                    while d <= 1e-6 {
                        d += std::f64::consts::TAU;
                    }
                }
                d.abs()
            };
            return (rad * sweep).hypot(nz - cz);
        }
    }

    // Mill XY / helical arc via R radius
    if let Some(r_raw) = mv.r {
        let r_abs = r_raw.abs();
        let chord_xy = (nx - cx).hypot(ny - cy);
        if r_abs > 1e-6 && chord_xy > 1e-6 {
            let half = (chord_xy * 0.5).min(r_abs);
            let minor = 2.0 * (half / r_abs).asin();
            let theta = if r_raw < 0.0 { std::f64::consts::TAU - minor } else { minor };
            return (r_abs * theta).hypot(nz - cz);
        }
    }

    // 5-axis / tilted-plane 3D arc via meta["arc_center"]
    if let Some(arr) = mv.meta.get("arc_center").and_then(|v| v.as_array()) {
        if arr.len() == 3 {
            if let (Some(ax), Some(ay), Some(az)) = (arr[0].as_f64(), arr[1].as_f64(), arr[2].as_f64()) {
                let r0 = [cx - ax, cy - ay, cz - az];
                let r1 = [nx - ax, ny - ay, nz - az];
                let l0 = (r0[0] * r0[0] + r0[1] * r0[1] + r0[2] * r0[2]).sqrt();
                let l1 = (r1[0] * r1[0] + r1[1] * r1[1] + r1[2] * r1[2]).sqrt();
                if l0 > 1e-6 && l1 > 1e-6 {
                    let same_pt = chord_3d < 1e-4;
                    let theta = if same_pt {
                        std::f64::consts::TAU
                    } else {
                        let dot = ((r0[0] * r1[0] + r0[1] * r1[1] + r0[2] * r1[2]) / (l0 * l1)).clamp(-1.0, 1.0);
                        dot.acos()
                    };
                    return l0 * theta;
                }
            }
        }
    }

    chord_3d
}

/// Estimate execution time (seconds) and resulting `(next_x, next_y, next_z)` for a single `Move`.
/// Shared by `MotionPlan::estimate_cycle_seconds` and `process_health::estimate_op_cycle_times`.
#[allow(clippy::too_many_arguments)]
pub fn estimate_move_seconds(
    mv: &Move,
    cx: f64,
    cy: f64,
    cz: f64,
    cur_feed: f64,
    cur_rpm: f64,
    rapid_mm_min: f64,
    tool_change_s: f64,
) -> (f64, f64, f64, f64) {
    if mv.kind == "tool_change" {
        return (tool_change_s, cx, cy, cz);
    }
    if mv.kind == "dwell" {
        let secs = mv.meta["seconds"].as_f64().unwrap_or(0.0).max(0.0);
        return (secs, cx, cy, cz);
    }
    let nx = mv.dia.map(|d| d / 2.0).or(mv.x).unwrap_or(cx);
    let ny = mv.y.unwrap_or(cy);
    let nz = mv.z.unwrap_or(cz);
    let feed = cur_feed.max(1.0);
    let rapid = rapid_mm_min.max(1.0);

    let (dt, out_z) = match mv.kind.as_str() {
        "rapid" => {
            let dist = ((nx - cx).powi(2) + (ny - cy).powi(2) + (nz - cz).powi(2)).sqrt();
            ((dist / rapid) * 60.0, nz)
        }
        "linear" => {
            let dist = ((nx - cx).powi(2) + (ny - cy).powi(2) + (nz - cz).powi(2)).sqrt();
            ((dist / feed) * 60.0, nz)
        }
        "arc_cw" | "arc_ccw" => {
            let arc_len = estimate_arc_length_mm(mv, cx, cy, cz, nx, ny, nz);
            ((arc_len / feed) * 60.0, nz)
        }
        "probe" => {
            let dist = ((nx - cx).powi(2) + (ny - cy).powi(2) + (nz - cz).powi(2)).sqrt();
            ((dist / 1500.0) * 60.0 + 0.5, nz)
        }
        "cycle_drill" | "cycle_peck" | "cycle_tap" => {
            let xy_rapid = (nx - cx).hypot(ny - cy);
            let r_plane = mv.meta["r_plane_mm"].as_f64();
            let z_bot = mv.meta["z_bottom_mm"].as_f64().or(mv.z);
            let cut_depth = match (r_plane, z_bot) {
                (Some(rp), Some(zb)) => (rp - zb).abs(),
                _ => mv.meta["depth_mm"].as_f64().unwrap_or(10.0).abs(),
            };
            let return_z = if mv.meta["return_plane"].as_str() == Some("G99") {
                r_plane.unwrap_or(cz)
            } else {
                mv.meta["retract_z_mm"].as_f64().or(r_plane).unwrap_or(cz)
            };
            let z_pre_rapid = r_plane.map(|rp| (cz - rp).abs()).unwrap_or(0.0);
            let retract_dist = z_bot.map(|zb| (return_z - zb).abs()).unwrap_or(cut_depth);

            let cycle_s = if mv.kind == "cycle_tap" {
                // Rigid/floating tap feeds down AND reverses out at cutting feedrate
                let extra_ret = (return_z - r_plane.unwrap_or(return_z)).abs();
                ((xy_rapid + z_pre_rapid + extra_ret) / rapid) * 60.0 + (2.0 * cut_depth / feed) * 60.0
            } else if mv.kind == "cycle_peck" {
                let peck = mv.meta["peck_mm"].as_f64().unwrap_or(0.0);
                let is_chip_break = mv.meta["cycle_code"].as_str() == Some("G73")
                    || mv.meta["peck_mode"].as_str() == Some("chip_break");
                let mut peck_rapid_mm = retract_dist;
                if peck > 0.1 && cut_depth > peck + 1e-4 {
                    let n_pecks = (cut_depth / peck).ceil() as usize;
                    if is_chip_break {
                        peck_rapid_mm += (n_pecks.saturating_sub(1) as f64) * 2.0;
                    } else {
                        for k in 1..n_pecks {
                            let d_k = (k as f64) * peck;
                            peck_rapid_mm += 2.0 * d_k;
                        }
                    }
                }
                ((xy_rapid + z_pre_rapid + peck_rapid_mm) / rapid) * 60.0 + (cut_depth / feed) * 60.0
            } else {
                // G81: feed R -> Z_bottom, rapid retract Z_bottom -> return_z
                ((xy_rapid + z_pre_rapid + retract_dist) / rapid) * 60.0 + (cut_depth / feed) * 60.0
            };
            (cycle_s, return_z)
        }
        "cycle_thread" => {
            let passes = mv.meta["passes"].as_u64().unwrap_or(6) as f64;
            let len = mv.meta["length_mm"].as_f64().unwrap_or(20.0).abs();
            let pitch = mv.meta["pitch_mm"].as_f64().unwrap_or(1.5);
            let tfeed = (cur_rpm * pitch).max(1.0);
            (passes * ((len / tfeed) * 60.0 + 0.4), nz)
        }
        _ => (0.0, nz),
    };
    (dt, nx, ny, out_z)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TraceEntry {
    pub setup_index: usize,
    pub setup_title: String,
    pub step_index: usize,
    pub step_title: String,
    pub source_line: usize,
    pub gcode_start_line: usize,
    pub gcode_end_line: usize,
    pub tools: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SourceMap {
    pub program_name: String,
    pub controller: String,
    pub entries: Vec<TraceEntry>,
}

impl SourceMap {
    pub fn step_for_gcode_line(&self, gcode_line: usize) -> Option<&TraceEntry> {
        self.entries
            .iter()
            .find(|e| gcode_line >= e.gcode_start_line && gcode_line <= e.gcode_end_line)
    }
}

/// All 10 canonical plain-English 6-sided setup `flip` values covering all 6 block faces
/// plus flat in-vise spins.
pub const CANONICAL_FLIP_MODES: &[&str] = &[
    "none",
    "flip_front_to_back",
    "flip_left_to_right",
    "stand_right_up",
    "stand_left_up",
    "stand_front_up",
    "stand_back_up",
    "turn_90_cw",
    "turn_90_ccw",
    "turn_180",
];

/// Normalize a canonical plain-English `flip` value or legacy angle alias into its
/// canonical plain-English identifier. Returns `None` for unrecognized/typo values.
pub fn normalize_flip_mode(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "none" => Some("none"),
        "flip_front_to_back" | "180deg_about_x" | "flip_180_x" => Some("flip_front_to_back"),
        "flip_left_to_right" | "180deg_about_y" | "flip_180_y" => Some("flip_left_to_right"),
        "stand_right_up" | "-90deg_about_y" => Some("stand_right_up"),
        "stand_left_up" | "90deg_about_y" | "+90deg_about_y" => Some("stand_left_up"),
        // Right-hand rule, like the Y and Z aliases: +90 deg about X lifts +Y (the back) to +Z.
        "stand_front_up" | "-90deg_about_x" => Some("stand_front_up"),
        "stand_back_up" | "90deg_about_x" | "+90deg_about_x" => Some("stand_back_up"),
        "turn_90_cw" | "-90deg_about_z" => Some("turn_90_cw"),
        "turn_90_ccw" | "90deg_about_z" | "+90deg_about_z" | "rotate_90_z" => Some("turn_90_ccw"),
        "turn_180" | "180deg_about_z" | "flip_180_z" => Some("turn_180"),
        _ => None,
    }
}

/// Normalize a `flip` string, falling back to `"flip_front_to_back"` when omitted or unrecognized.
pub fn normalize_flip_mode_or_default(raw: Option<&str>) -> &'static str {
    raw.and_then(normalize_flip_mode)
        .unwrap_or("flip_front_to_back")
}

/// True when `raw` normalizes to `"flip_left_to_right"` (180° about Y: `x -> -x, y -> y`).
pub fn is_flip_about_y(raw: &str) -> bool {
    matches!(normalize_flip_mode(raw), Some("flip_left_to_right"))
}

/// Transform a 2D XY coordinate from the prior setup into the current setup for planar flips
/// (`flip_front_to_back`, `flip_left_to_right`) and flat table spins (`none`, `turn_90_cw`,
/// `turn_90_ccw`, `turn_180`).
pub fn transform_xy_for_flip(x: f64, y: f64, raw_flip: &str) -> (f64, f64) {
    match normalize_flip_mode(raw_flip).unwrap_or("flip_front_to_back") {
        "none" => (x, y),
        "flip_left_to_right" => (-x, y),
        "flip_front_to_back" => (x, -y),
        "turn_90_cw" => (y, -x),
        "turn_90_ccw" => (-y, x),
        "turn_180" => (-x, -y),
        _ => (x, y),
    }
}

/// Inverse of `transform_xy_for_flip`: maps a current-setup `(x, y)` coordinate back to the
/// prior setup's `(x, y)` frame (used when sampling Op 1 heightfields from Op 2).
pub fn inverse_transform_xy_for_flip(x: f64, y: f64, raw_flip: &str) -> (f64, f64) {
    match normalize_flip_mode(raw_flip).unwrap_or("flip_front_to_back") {
        "none" => (x, y),
        "flip_left_to_right" => (-x, y),
        "flip_front_to_back" => (x, -y),
        "turn_90_cw" => (-y, x),
        "turn_90_ccw" => (y, -x),
        "turn_180" => (-x, -y),
        _ => (x, y),
    }
}

/// 3×3 signed-permutation integer rotation matrix (`det = +1`) mapping a setup-local vector `s`
/// into canonical Op 1 part coordinates `p = R * s` (and inverse `s = R^T * p`).
pub type Mat3i = [[i8; 3]; 3];

pub const MAT3I_IDENTITY: Mat3i = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];

/// Canonical plain-English `orient` values specifying which Op 1 canonical part face points UP (`+Z` spindle).
pub const CANONICAL_ORIENT_MODES: &[&str] = &[
    "+x_up",
    "-x_up",
    "+y_up",
    "-y_up",
    "+z_up",
    "-z_up",
];

/// Normalize a `workholding.orient` value into its canonical `±x_up` / `±y_up` / `±z_up` form.
pub fn normalize_orient_mode(raw: &str) -> Option<&'static str> {
    match raw.trim().to_ascii_lowercase().as_str() {
        "+x_up" | "x_up" | "+x" | "right_up" => Some("+x_up"),
        "-x_up" | "-x" | "left_up" => Some("-x_up"),
        "+y_up" | "y_up" | "+y" | "rear_up" | "back_up" => Some("+y_up"),
        "-y_up" | "-y" | "front_up" => Some("-y_up"),
        "+z_up" | "z_up" | "+z" | "top_up" => Some("+z_up"),
        "-z_up" | "-z" | "bottom_up" => Some("-z_up"),
        _ => None,
    }
}

/// Map a `workholding.orient` value to the canonical part axis (`+X`, `-X`, `+Y`, `-Y`, `+Z`, `-Z`) pointing UP.
pub fn orient_to_axis(raw: &str) -> Option<&'static str> {
    match normalize_orient_mode(raw)? {
        "+x_up" => Some("+X"),
        "-x_up" => Some("-X"),
        "+y_up" => Some("+Y"),
        "-y_up" => Some("-Y"),
        "+z_up" => Some("+Z"),
        "-z_up" => Some("-Z"),
        _ => None,
    }
}

/// True when `axis` is a 3-axis side-face setup (`+X`, `-X`, `+Y`, or `-Y`).
pub fn is_side_axis(axis: &str) -> bool {
    matches!(normalize_axis_label(axis), "+X" | "-X" | "+Y" | "-Y")
}

/// Normalize an axis label (`+Z`, `Z`, `-X`, etc.) into one of `"+X"`, `"-X"`, `"+Y"`, `"-Y"`, `"+Z"`, `"-Z"`.
pub fn normalize_axis_label(raw: &str) -> &'static str {
    match raw.trim().to_ascii_uppercase().as_str() {
        "+X" | "X" => "+X",
        "-X" => "-X",
        "+Y" | "Y" => "+Y",
        "-Y" => "-Y",
        "-Z" => "-Z",
        _ => "+Z",
    }
}

/// Map a canonical axis string (`+X`, `-X`, `+Y`, `-Y`, `+Z`, `-Z`) to its unit vector.
pub fn axis_to_vec(axis: &str) -> [i8; 3] {
    match normalize_axis_label(axis) {
        "+X" => [1, 0, 0],
        "-X" => [-1, 0, 0],
        "+Y" => [0, 1, 0],
        "-Y" => [0, -1, 0],
        "-Z" => [0, 0, -1],
        _ => [0, 0, 1],
    }
}

/// Map a unit axis vector to its canonical label.
pub fn vec_to_axis_label(v: [i8; 3]) -> &'static str {
    match v {
        [1, 0, 0] => "+X",
        [-1, 0, 0] => "-X",
        [0, 1, 0] => "+Y",
        [0, -1, 0] => "-Y",
        [0, 0, -1] => "-Z",
        _ => "+Z",
    }
}

/// True when two setup axes are exact 180° opposites (`+Z <-> -Z`, `+X <-> -X`, `+Y <-> -Y`).
pub fn is_opposite_axis(a: &str, b: &str) -> bool {
    let va = axis_to_vec(a);
    let vb = axis_to_vec(b);
    va[0] * vb[0] + va[1] * vb[1] + va[2] * vb[2] == -1
}

/// True when two setup axes point along the exact same face (`+Z == +Z`, `-X == -X`, etc.).
pub fn is_same_axis(a: &str, b: &str) -> bool {
    let va = axis_to_vec(a);
    let vb = axis_to_vec(b);
    va[0] * vb[0] + va[1] * vb[1] + va[2] * vb[2] == 1
}

/// Exact right-handed 3×3 rotation matrix (`det = +1`) for all 10 canonical `flip` moves.
/// Maps **new setup local `(sx, sy, sz)`** into **prior setup local `(px, py, pz)`** via `p = R * s`.
pub fn flip_rotation_matrix(raw_flip: &str) -> Mat3i {
    match normalize_flip_mode(raw_flip).unwrap_or("none") {
        // Identity: (sx, sy, sz) -> (sx, sy, sz)
        "none" => [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
        // 180° about local X: (sx, sy, sz) -> (sx, -sy, -sz)
        "flip_front_to_back" => [[1, 0, 0], [0, -1, 0], [0, 0, -1]],
        // 180° about local Y: (sx, sy, sz) -> (-sx, sy, -sz)
        "flip_left_to_right" => [[-1, 0, 0], [0, 1, 0], [0, 0, -1]],
        // -90° about local Y: old +X -> new +Z, old +Z -> new -X, +Y stays +Y: (sz, sy, -sx)
        "stand_right_up" => [[0, 0, 1], [0, 1, 0], [-1, 0, 0]],
        // +90° about local Y: old -X -> new +Z, old +Z -> new +X, +Y stays +Y: (-sz, sy, sx)
        "stand_left_up" => [[0, 0, -1], [0, 1, 0], [1, 0, 0]],
        // +90° about local X: old -Y -> new +Z, old +Z -> new +Y, +X stays +X: (sx, -sz, sy)
        "stand_front_up" => [[1, 0, 0], [0, 0, -1], [0, 1, 0]],
        // -90° about local X: old +Y -> new +Z, old +Z -> new -Y, +X stays +X: (sx, sz, -sy)
        "stand_back_up" => [[1, 0, 0], [0, 0, 1], [0, -1, 0]],
        // -90° about local Z (part spun 90° CW): s = (py, -px, pz) => p = (-sy, sx, sz)
        "turn_90_cw" => [[0, -1, 0], [1, 0, 0], [0, 0, 1]],
        // +90° about local Z (part spun 90° CCW): s = (-py, px, pz) => p = (sy, -sx, sz)
        "turn_90_ccw" => [[0, 1, 0], [-1, 0, 0], [0, 0, 1]],
        // 180° about local Z: (-sx, -sy, sz)
        "turn_180" => [[-1, 0, 0], [0, -1, 0], [0, 0, 1]],
        _ => MAT3I_IDENTITY,
    }
}

/// Extents `(x, y, z)` of an axis-aligned block of size `dims` (Op 1 part frame) as a setup with
/// orientation `rot` (setup-local -> part, see [`flip_rotation_matrix`]) sees it. A block stood on
/// its side has its long edge along the setup's X, not the Op 1 X.
pub fn setup_local_extents(rot: Mat3i, dims: (f64, f64, f64)) -> (f64, f64, f64) {
    let d = [dims.0, dims.1, dims.2];
    let along = |i: usize| (0..3).map(|j| f64::from(rot[j][i]).abs() * d[j]).sum::<f64>();
    (along(0), along(1), along(2))
}

/// Single source-of-truth helper returning rotated `(Lx, Ly, Lz)` block stock dimensions in
/// `setup`'s local machine coordinates. When `setup_rot` is `None`, resolves it via
/// [`resolve_setup_orientations`].
pub fn setup_stock_dims(
    prog: &crate::expander::ExpandedProgram,
    setup: &crate::expander::ExpandedSetup,
    setup_rot: Option<Mat3i>,
) -> Option<(f64, f64, f64)> {
    let raw = if let Some(crate::expander::EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() != 3 {
            return None;
        }
        (
            t[0].as_qty()?.value,
            t[1].as_qty()?.value,
            t[2].as_qty()?.value,
        )
    } else if let Some(rev) = crate::turning_geom::extract_revolved_stock(prog) {
        rev.bounding_box_dims()
    } else {
        return None;
    };
    let rot = setup_rot.unwrap_or_else(|| {
        resolve_setup_orientations(&prog.setups)
            .into_iter()
            .find(|o| o.setup_index == setup.index)
            .map(|o| o.rot)
            .unwrap_or_else(|| default_rotation_for_axis(&setup.orientation))
    });
    Some(setup_local_extents(rot, raw))
}

/// Exact mapping of canonical Op 1 part faces (`+X`, `-X`, `+Y`, `-Y`, `+Z`, `-Z`) onto a setup's
/// physical machine directions (spindle UP `+Z`, parallels `-Z`, fixed jaw `+Y`, movable jaw `-Y`,
/// right `+X`, left `-X`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SetupFaceMapping {
    pub up: &'static str,
    pub down: &'static str,
    pub fixed_jaw: &'static str,
    pub movable_jaw: &'static str,
    pub right: &'static str,
    pub left: &'static str,
}

impl SetupFaceMapping {
    pub fn from_rot(rot: Mat3i) -> Self {
        let right_v = [rot[0][0], rot[1][0], rot[2][0]];
        let fixed_v = [rot[0][1], rot[1][1], rot[2][1]];
        let up_v = [rot[0][2], rot[1][2], rot[2][2]];
        Self {
            up: vec_to_axis_label(up_v),
            down: vec_to_axis_label([-up_v[0], -up_v[1], -up_v[2]]),
            fixed_jaw: vec_to_axis_label(fixed_v),
            movable_jaw: vec_to_axis_label([-fixed_v[0], -fixed_v[1], -fixed_v[2]]),
            right: vec_to_axis_label(right_v),
            left: vec_to_axis_label([-right_v[0], -right_v[1], -right_v[2]]),
        }
    }

    pub fn face_name(axis: &str) -> &'static str {
        match normalize_axis_label(axis) {
            "+X" => "+X (RIGHT)",
            "-X" => "-X (LEFT)",
            "+Y" => "+Y (REAR)",
            "-Y" => "-Y (FRONT)",
            "-Z" => "-Z (BOTTOM)",
            _ => "+Z (TOP)",
        }
    }
}

#[inline]
pub fn mat3i_mul(a: Mat3i, b: Mat3i) -> Mat3i {
    let mut out = [[0i8; 3]; 3];
    for r in 0..3 {
        for c in 0..3 {
            out[r][c] = a[r][0] * b[0][c] + a[r][1] * b[1][c] + a[r][2] * b[2][c];
        }
    }
    out
}

#[inline]
pub fn mat3i_transpose(m: Mat3i) -> Mat3i {
    [
        [m[0][0], m[1][0], m[2][0]],
        [m[0][1], m[1][1], m[2][1]],
        [m[0][2], m[1][2], m[2][2]],
    ]
}

#[inline]
pub fn mat3i_apply_f64(m: Mat3i, v: [f64; 3]) -> [f64; 3] {
    [
        (m[0][0] as f64) * v[0] + (m[0][1] as f64) * v[1] + (m[0][2] as f64) * v[2],
        (m[1][0] as f64) * v[0] + (m[1][1] as f64) * v[1] + (m[1][2] as f64) * v[2],
        (m[2][0] as f64) * v[0] + (m[2][1] as f64) * v[1] + (m[2][2] as f64) * v[2],
    ]
}

#[inline]
pub fn mat3i_apply_i8(m: Mat3i, v: [i8; 3]) -> [i8; 3] {
    [
        m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
        m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
        m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
    ]
}

/// Return the canonical Op 1 face (`+X`, `-X`, `+Y`, `-Y`, `+Z`, `-Z`) pointing UP along
/// the setup's local `+Z` spindle axis (`R * [0, 0, 1]`).
pub fn mat3i_up_axis_label(r: Mat3i) -> &'static str {
    vec_to_axis_label([r[0][2], r[1][2], r[2][2]])
}

/// Default canonical `flip` name relative to Op 1 (`+Z`) for a given setup axis.
pub fn default_flip_for_axis(axis: &str) -> &'static str {
    match normalize_axis_label(axis) {
        "-Z" => "flip_front_to_back",
        "+X" => "stand_right_up",
        "-X" => "stand_left_up",
        "-Y" => "stand_front_up",
        "+Y" => "stand_back_up",
        _ => "none",
    }
}

/// Default Op 1-relative 3×3 rotation matrix for a declared setup axis.
pub fn default_rotation_for_axis(axis: &str) -> Mat3i {
    flip_rotation_matrix(default_flip_for_axis(axis))
}

/// Find a canonical `flip` move that rotates from `r_from` to bring `target_axis` up to `+Z`.
pub fn find_flip_between(r_from: Mat3i, target_axis: &str) -> &'static str {
    let target = normalize_axis_label(target_axis);
    let from_axis = mat3i_up_axis_label(r_from);
    if from_axis == target {
        return "none";
    }
    if is_opposite_axis(from_axis, target) {
        return "flip_front_to_back";
    }
    for &f in CANONICAL_FLIP_MODES {
        let cand = mat3i_mul(r_from, flip_rotation_matrix(f));
        if mat3i_up_axis_label(cand) == target {
            return f;
        }
    }
    default_flip_for_axis(target)
}

#[derive(Debug, Clone)]
pub struct SetupFlipAxisMismatch {
    pub declared_axis: &'static str,
    pub computed_axis: &'static str,
    pub from_setup: usize,
    pub from_axis: &'static str,
    pub flip: &'static str,
    pub suggested_from_setup: Option<(usize, &'static str)>,
    pub suggested_flip_from_base: &'static str,
}

#[derive(Debug, Clone)]
pub struct ResolvedSetupOrientation {
    pub setup_index: usize,
    /// Resolved 1-based reference setup index for `flip` (`None` for Setup 1; defaults to `Some(1)` for Setup >= 2 when omitted).
    pub from_setup: Option<usize>,
    /// True when the user explicitly wrote `from_setup: K` in `workholding`.
    pub explicit_from_setup: bool,
    /// True when the user explicitly wrote an out-of-range `from_setup` (e.g. `0` or `>= setup_index`).
    pub invalid_from_setup: Option<usize>,
    /// Canonical `flip` mode (`"none"`, `"stand_left_up"`, `"flip_front_to_back"`, etc.).
    pub flip_mode: &'static str,
    /// Declared axis normalized to `+X`/`-X`/`+Y`/`-Y`/`+Z`/`-Z`.
    pub declared_axis: &'static str,
    /// Effective 3×3 orientation matrix `R_S` mapping Setup `S` local `(sx, sy, sz)` -> canonical Op 1 part `(px, py, pz)`.
    pub rot: Mat3i,
    /// Set when the user's explicit `flip` relative to `from_setup` yields a different up-axis than the declared `(axis: ...)`.
    pub flip_axis_mismatch: Option<SetupFlipAxisMismatch>,
}

/// Resolve exact 6-sided orientations and `from_setup` references for all setups in a program.
///
/// Rules:
/// - Setup 1 has `from_setup: None` and `rot = default_rotation_for_axis(declared_axis)`.
/// - Setup `S >= 2`:
///   - If `workholding { from_setup: K }` is specified (valid `1 <= K < S`), `flip` is composed onto Setup `K`'s orientation `R_K`.
///   - If `from_setup` is omitted, it defaults to **Setup 1** (`Some(1)`), NOT `S - 1`.
///   - If an explicit `flip` composed onto `R_from` yields an up-axis that disagrees with the setup's declared `(axis: ...)`,
///     `flip_axis_mismatch` is populated for diagnostics AND `rot` falls back to `default_rotation_for_axis(declared_axis)`
///     so simulation never silently corrupts the part orientation.
pub fn resolve_setup_orientations(
    setups: &[crate::expander::ExpandedSetup],
) -> Vec<ResolvedSetupOrientation> {
    let mut resolved: Vec<ResolvedSetupOrientation> = Vec::with_capacity(setups.len());
    let mut by_index: HashMap<usize, (Mat3i, &'static str)> = HashMap::new();

    for setup in setups {
        let declared_axis = normalize_axis_label(&setup.orientation);
        let raw_flip_opt = setup
            .workholding
            .get("flip")
            .and_then(crate::expander::EvalVal::as_str);
        let norm_flip_opt = raw_flip_opt.and_then(normalize_flip_mode);
        let raw_orient_opt = setup
            .workholding
            .get("orient")
            .and_then(crate::expander::EvalVal::as_str);
        let norm_orient_opt = raw_orient_opt.and_then(normalize_orient_mode);

        if setup.index <= 1 {
            let rot = default_rotation_for_axis(declared_axis);
            let flip_mode = norm_flip_opt.unwrap_or("none");
            let mismatch = norm_orient_opt.and_then(|no| {
                let oa = orient_to_axis(no).unwrap_or(declared_axis);
                if oa == declared_axis {
                    None
                } else {
                    Some(SetupFlipAxisMismatch {
                        declared_axis,
                        computed_axis: oa,
                        from_setup: 1,
                        from_axis: "+Z",
                        flip: no,
                        suggested_from_setup: None,
                        suggested_flip_from_base: default_flip_for_axis(declared_axis),
                    })
                }
            });
            by_index.insert(setup.index, (rot, declared_axis));
            resolved.push(ResolvedSetupOrientation {
                setup_index: setup.index,
                from_setup: None,
                explicit_from_setup: false,
                invalid_from_setup: None,
                flip_mode,
                declared_axis,
                rot,
                flip_axis_mismatch: mismatch,
            });
            continue;
        }

        let explicit_raw = setup
            .workholding
            .get("from_setup")
            .and_then(crate::expander::EvalVal::as_qty)
            .map(|q| q.value.round() as isize);

        let (from_idx, explicit_from_setup, invalid_from_setup) = match explicit_raw {
            Some(k) if k >= 1 && (k as usize) < setup.index && by_index.contains_key(&(k as usize)) => {
                (k as usize, true, None)
            }
            Some(k) => (1usize, true, Some(k.max(0) as usize)),
            None => (1usize, false, None),
        };

        let (r_from, from_axis) = by_index
            .get(&from_idx)
            .copied()
            .unwrap_or((MAT3I_IDENTITY, "+Z"));

        let (rot, flip_mode, mismatch) = if let Some(nf) = norm_flip_opt {
            let r_cand = mat3i_mul(r_from, flip_rotation_matrix(nf));
            let cand_axis = mat3i_up_axis_label(r_cand);
            if cand_axis == declared_axis {
                (r_cand, nf, None)
            } else {
                // Check whether another earlier setup J != from_idx yields declared_axis under `nf`
                let mut suggested_from: Option<(usize, &'static str)> = None;
                for prev in &resolved {
                    if prev.setup_index == from_idx {
                        continue;
                    }
                    let alt_cand = mat3i_mul(prev.rot, flip_rotation_matrix(nf));
                    if mat3i_up_axis_label(alt_cand) == declared_axis {
                        suggested_from = Some((prev.setup_index, mat3i_up_axis_label(prev.rot)));
                    }
                }
                let suggested_flip = find_flip_between(r_from, declared_axis);
                (
                    default_rotation_for_axis(declared_axis),
                    nf,
                    Some(SetupFlipAxisMismatch {
                        declared_axis,
                        computed_axis: cand_axis,
                        from_setup: from_idx,
                        from_axis,
                        flip: nf,
                        suggested_from_setup: suggested_from,
                        suggested_flip_from_base: suggested_flip,
                    }),
                )
            }
        } else if let Some(no) = norm_orient_opt {
            let orient_axis = orient_to_axis(no).unwrap_or(declared_axis);
            let canonical_rot = default_rotation_for_axis(declared_axis);
            let inferred_flip = find_flip_between(r_from, declared_axis);
            if orient_axis == declared_axis {
                (canonical_rot, inferred_flip, None)
            } else {
                (
                    canonical_rot,
                    inferred_flip,
                    Some(SetupFlipAxisMismatch {
                        declared_axis,
                        computed_axis: orient_axis,
                        from_setup: from_idx,
                        from_axis,
                        flip: no,
                        suggested_from_setup: None,
                        suggested_flip_from_base: inferred_flip,
                    }),
                )
            }
        } else {
            let inferred_flip = find_flip_between(r_from, declared_axis);
            let r_cand = mat3i_mul(r_from, flip_rotation_matrix(inferred_flip));
            let canonical_rot = default_rotation_for_axis(declared_axis);
            let same_extents = setup_local_extents(r_cand, (1.0, 2.0, 4.0))
                == setup_local_extents(canonical_rot, (1.0, 2.0, 4.0));
            let rot = if mat3i_up_axis_label(r_cand) == declared_axis
                && (!is_side_axis(declared_axis) || same_extents)
            {
                r_cand
            } else {
                canonical_rot
            };
            (rot, inferred_flip, None)
        };

        by_index.insert(setup.index, (rot, declared_axis));
        resolved.push(ResolvedSetupOrientation {
            setup_index: setup.index,
            from_setup: Some(from_idx),
            explicit_from_setup,
            invalid_from_setup,
            flip_mode,
            declared_axis,
            rot,
            flip_axis_mismatch: mismatch,
        });
    }

    resolved
}
