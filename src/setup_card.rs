//! Structured Pre-Flight Setup Card (`PreFlightSetupCard`) for ClearNC shop-floor readiness.
//!
//! Generates a deterministic, machine- and setup-aware pre-flight operator packet from an
//! [`ExpandedProgram`] + [`MotionPlan`], serializable to JSON and renderable to crisp Markdown
//! or plain text:
//! - Program metadata (name, flavor, material, machine/controller, cycle time, tool changes)
//! - Raw stock dimensions & datum pickup instructions (G54/G55 corner/center, visual margin)
//! - Per-setup & per-stage workholding, strap-clamp layout (positions/edges/bite/Z-top),
//!   parallels/under-supports, and `M00` swap checkpoints
//! - Tool crib & minimum required stickout table (T/H/D, type, dia, flute len, min stickout,
//!   deepest Z-min reached, max RPM, max feed)
//! - Mid-stage & first-article caliper inspection checkpoints (finished Z faces, outer profile
//!   XY dims, tightest holes/slots, part thickness)

use std::collections::{BTreeMap, BTreeSet, HashMap};
use std::fmt::Write as _;

use serde::{Deserialize, Serialize};

use crate::datum_frame::{
    resolve_mill3_xy_datum, resolve_setup_work_offsets, DatumPickupMode, XZeroKind, YZeroKind,
};
use crate::expander::{EvalVal, EvaluatedContour, ExpandedProgram, ExpandedSetup};
use crate::geom2d::{contour_to_polygon, polygon_bounds};
use crate::machines::{
    default_machine_id, resolve_machine, resolve_machine_for_flavor, resolve_machine_with_custom, MachineProfile, TailstockMode,
};
use crate::motion::{Mill3PostOptions, MotionPlan, ToolSlot, ToolingMap};
use crate::turning_geom::resolve_turning_stock;
use crate::units::Dimension;
use crate::workholding_stages::{
    compute_clamp_grip, extract_stage_config_for_setup, extract_under_supports, parse_clamp_eval,
    setup_workpiece_xy_bounds, StageClamp, WorkpieceXyBounds,
};

/// Minimum axial holder-to-workpiece clearance margin (mm) added to deepest cut depth when
/// recommending minimum tool stickout from collet/holder nose.
const STICKOUT_CLEARANCE_MM: f64 = 5.0;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct StockSetupSummary {
    pub form: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size_x_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size_y_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub size_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub od_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub length_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stickout_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub across_flats_mm: Option<f64>,
    pub summary: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetupDatumCard {
    pub work_offset: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub work_offsets: Vec<String>,
    pub x_zero: String,
    pub y_zero: String,
    pub z_zero: String,
    pub pickup_mode: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub visual_margin_mm: Option<f64>,
    pub instructions: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ParallelSupportCard {
    pub name: String,
    pub x_min_mm: f64,
    pub x_max_mm: f64,
    pub y_min_mm: f64,
    pub y_max_mm: f64,
    pub z_top_mm: f64,
    pub z_bottom_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ClampLayoutCard {
    pub name: String,
    pub center_x_mm: f64,
    pub center_y_mm: f64,
    pub size_x_mm: f64,
    pub size_y_mm: f64,
    pub z_top_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stud_z_top_mm: Option<f64>,
    pub edge: String,
    pub bite_mm: f64,
    pub overhang_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct WorkholdingStageCard {
    pub stage_index: usize,
    pub stage_name: String,
    pub clamps: Vec<ClampLayoutCard>,
    pub max_clamp_z_top_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SwapCheckpointCard {
    pub step_title: String,
    pub reason: String,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub install_clamps: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub release_clamps: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub checklist: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AxisTravelLimit {
    pub min_deg: f64,
    pub max_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LatheTailstockCard {
    pub mode: String,
    pub used_in_program: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub engage_code: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retract_code: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub dwell_sec: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub actions: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LatheMachineCard {
    pub turret_position: String,
    pub headstock_side: String,
    pub default_tool_mounting: String,
    pub turret_taper: String,
    pub x_travel_mm: f64,
    pub z_travel_mm: f64,
    pub machine_max_spindle_rpm: u32,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chuck_size_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bar_stickout_mm: Option<f64>,
    pub tailstock: LatheTailstockCard,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct LatheSetupCard {
    pub chuck_type: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grip_depth_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jaw_face_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jaw_margin_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bar_stickout_mm: Option<f64>,
    pub safe_index_dia_mm: f64,
    pub safe_index_z_mm: f64,
    pub g50_max_spindle_rpm: f64,
    pub work_offset: String,
    pub z_zero_face: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub g52_z_shift_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub tailstock_actions: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tailstock_center_z_mm: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IndexedWorkPlaneCard {
    pub name: String,
    pub tilt_a_deg: f64,
    pub tilt_b_deg: f64,
    pub rotate_c_deg: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5AxisCard {
    pub kinematics_archetype: String,
    pub x_travel_mm: f64,
    pub y_travel_mm: f64,
    pub z_travel_mm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub a_limits_deg: Option<AxisTravelLimit>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b_limits_deg: Option<AxisTravelLimit>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_limits_deg: Option<AxisTravelLimit>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance_sphere_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rtcp_code: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_plane_code: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary_clamp_mcode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rotary_unclamp_mcode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_axis_clamp_mcode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_axis_unclamp_mcode: Option<String>,
    pub uses_indexed_planes: bool,
    pub uses_simultaneous_rtcp: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rtcp_checklist: Vec<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_tool_stickout_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_tool_gauge_len_mm: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Mill5SetupCard {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub riser_height_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub vise_top_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grip_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stock_height_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stack_height_above_table_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub remaining_z_travel_mm: Option<f64>,
    pub table_clearance_summary: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance_sphere_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub work_planes: Vec<IndexedWorkPlaneCard>,
    pub uses_simultaneous_rtcp: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SpindleHandoffCard {
    pub part_off_tool: String,
    pub part_off_z_mm: f64,
    pub sub_grip_len_mm: f64,
    pub sync_rpm: f64,
    pub sub_work_offset: String,
    pub c_phase_sync: bool,
    pub c_phase_sync_policy: String,
    pub seat_mode: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MillTurnCard {
    pub kinematics_archetype: String,
    pub taper: String,
    pub has_sub_spindle: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chuck_size_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub main_chuck_type: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub b_limits_deg: Option<AxisTravelLimit>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_limits_deg: Option<AxisTravelLimit>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance_sphere_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_axis_clamp_mcode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub c_axis_unclamp_mcode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub work_plane_code: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rtcp_code: Option<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub b_axis_angles_deg: Vec<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub b_axis_clearance_notes: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub handoffs: Vec<SpindleHandoffCard>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MillTurnSetupCard {
    pub main_chuck_type: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chuck_size_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grip_depth_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jaw_face_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jaw_margin_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bar_stickout_mm: Option<f64>,
    pub sub_spindle_enabled: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sub_jaw_face_z_mm: Option<f64>,
    pub safe_index_dia_mm: f64,
    pub safe_index_z_mm: f64,
    pub g50_max_spindle_rpm: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance_sphere_rad_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub b_axis_angles_deg: Vec<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub handoffs: Vec<SpindleHandoffCard>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SetupCard {
    pub setup_index: usize,
    pub title: String,
    pub orientation: String,
    pub workholding_type: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_setup: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flip: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub retract_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parallels_top_z_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub parallels: Vec<ParallelSupportCard>,
    pub datum: SetupDatumCard,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub stages: Vec<WorkholdingStageCard>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub swap_checkpoints: Vec<SwapCheckpointCard>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lathe: Option<LatheSetupCard>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mill_5axis: Option<Mill5SetupCard>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mill_turn: Option<MillTurnSetupCard>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ToolCribEntry {
    pub tool_number: usize,
    pub h_offset: usize,
    pub d_offset: usize,
    pub name: String,
    pub tool_type: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub diameter_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub flute_length_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub declared_reach_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_dia_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub deepest_z_min_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_required_stickout_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_rpm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_feed_mm_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub setups_used: Vec<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub insert: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hand: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub nose_radius_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub width_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub min_bore_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gauge_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub holder_len_mm: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_css_m_min: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub max_feed_mm_rev: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_mode: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spindle_side: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sub_spindle_offset: Option<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct InspectionCheckpoint {
    pub setup_index: usize,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub stage: Option<String>,
    pub category: String,
    pub feature: String,
    pub nominal_mm: String,
    pub note: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PreFlightSetupCard {
    pub program_name: String,
    pub flavor: String,
    pub material: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hardness_hb: Option<f64>,
    pub controller: String,
    pub machine_label: String,
    pub estimated_cycle_seconds: f64,
    pub estimated_cycle_display: String,
    pub total_tool_changes: usize,
    pub setup_count: usize,
    pub prove_mode: bool,
    pub safe_restart_blocks: bool,
    pub stock: StockSetupSummary,
    pub setups: Vec<SetupCard>,
    pub tools: Vec<ToolCribEntry>,
    pub inspection_checkpoints: Vec<InspectionCheckpoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lathe: Option<LatheMachineCard>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mill_5axis: Option<Mill5AxisCard>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub mill_turn: Option<MillTurnCard>,
}

fn r1(v: f64) -> f64 {
    (v * 10.0).round() / 10.0
}

fn r2(v: f64) -> f64 {
    (v * 100.0).round() / 100.0
}

fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn eval_mm(v: Option<&EvalVal>) -> Option<f64> {
    v.and_then(EvalVal::as_qty)
        .filter(|q| matches!(q.dimension, Dimension::Length | Dimension::Diameter | Dimension::Count))
        .map(|q| q.value)
}

fn format_duration_display(seconds: f64) -> String {
    let total = seconds.max(0.0).round() as u64;
    let hrs = total / 3600;
    let mins = (total % 3600) / 60;
    let secs = total % 60;
    if hrs > 0 {
        format!("{hrs}h {mins:02}m {secs:02}s")
    } else if mins > 0 {
        format!("{mins}m {secs:02}s")
    } else {
        format!("{secs}s")
    }
}

fn eval_deg_range(v: Option<&EvalVal>) -> Option<AxisTravelLimit> {
    match v {
        Some(EvalVal::Range(lo, hi)) => {
            let a = lo.as_qty()?.value;
            let b = hi.as_qty()?.value;
            Some(AxisTravelLimit {
                min_deg: r2(a.min(b)),
                max_deg: r2(a.max(b)),
            })
        }
        _ => None,
    }
}

fn limit_from_arr(arr: Option<[f64; 2]>) -> Option<AxisTravelLimit> {
    arr.map(|[lo, hi]| AxisTravelLimit {
        min_deg: r2(lo.min(hi)),
        max_deg: r2(lo.max(hi)),
    })
}

fn resolve_machine_profile(controller: &str, flavor: &str) -> Option<MachineProfile> {
    resolve_machine_for_flavor(controller, flavor)
        .ok()
        .or_else(|| resolve_machine(controller))
        .or_else(|| resolve_machine(default_machine_id(flavor)))
}

fn eval_safe_index(setup: &ExpandedSetup, stock_dia: f64, front_z: f64) -> (f64, f64) {
    match setup.safety.get("safe_index") {
        Some(EvalVal::Tuple(t)) if t.len() == 2 => (
            t[0].as_qty().map(|q| q.value).unwrap_or(stock_dia + 80.0),
            t[1].as_qty().map(|q| q.value).unwrap_or(front_z + 50.0),
        ),
        _ => (stock_dia + 80.0, front_z + 50.0),
    }
}

fn build_stock_summary(prog: &ExpandedProgram) -> StockSetupSummary {
    let form = prog
        .stock
        .get("form")
        .and_then(EvalVal::as_str)
        .unwrap_or("block")
        .to_string();

    let (mut sx, mut sy, mut sz) = (None, None, None);
    if let Some(EvalVal::Tuple(t)) = prog.stock.get("size") {
        if t.len() >= 3 {
            sx = eval_mm(t.first()).map(r3);
            sy = eval_mm(t.get(1)).map(r3);
            sz = eval_mm(t.get(2)).map(r3);
        }
    }
    if let Some(rev) = crate::turning_geom::extract_revolved_stock(prog) {
        let from_note = rev
            .from_program
            .as_deref()
            .map(|fp| format!(" (from {fp})"))
            .unwrap_or_default();
        let (sx_r, sy_r, sz_r) = rev.bounding_box_dims();
        let id_rev = eval_mm(
            prog.stock
                .get("id")
                .or_else(|| prog.stock.get("pre_bore"))
                .or_else(|| prog.stock.get("bore_dia"))
                .or_else(|| prog.stock.get("bore")),
        )
        .map(r3);
        return StockSetupSummary {
            form: "revolved".to_string(),
            size_x_mm: Some(r3(sx_r)),
            size_y_mm: Some(r3(sy_r)),
            size_z_mm: Some(r3(sz_r)),
            od_mm: Some(r3(rev.max_od_mm)),
            id_mm: id_rev,
            length_mm: Some(r3(rev.length_mm)),
            stickout_mm: None,
            across_flats_mm: None,
            summary: format!(
                "revolved stepped blank (axis {}) max OD {:.1} mm x L {:.1} mm{}",
                rev.axis.to_ascii_uppercase(),
                rev.max_od_mm,
                rev.length_mm,
                from_note
            ),
        };
    }

    let is_blank = crate::turning_geom::is_round_blank_form(&form);
    let form_lbl = if is_blank {
        format!("{form} (cut disc blank)")
    } else {
        form.clone()
    };

    if prog.flavor == "mill_3axis" {
        let od = eval_mm(prog.stock.get("od").or_else(|| prog.stock.get("dia"))).map(r3);
        let id = eval_mm(prog.stock.get("id").or_else(|| prog.stock.get("bore_dia"))).map(r3);
        let len = eval_mm(prog.stock.get("length").or_else(|| prog.stock.get("len"))).map(r3);

        let summary = match (sx, sy, sz, od, id, len) {
            (Some(x), Some(y), Some(z), _, _, _) => {
                format!("{form_lbl} {x:.1} x {y:.1} x {z:.1} mm")
            }
            (_, _, _, Some(d), Some(bi), Some(l)) if bi > 0.0 => {
                format!("{form_lbl} OD {d:.1} mm x ID {bi:.1} mm x L {l:.1} mm")
            }
            (_, _, _, Some(d), _, Some(l)) => {
                format!("{form_lbl} OD {d:.1} mm x L {l:.1} mm")
            }
            (_, _, _, Some(d), _, None) => {
                format!("{form_lbl} OD {d:.1} mm")
            }
            _ => form_lbl,
        };

        return StockSetupSummary {
            form,
            size_x_mm: sx,
            size_y_mm: sy,
            size_z_mm: sz,
            od_mm: od,
            id_mm: id,
            length_mm: len,
            stickout_mm: None,
            across_flats_mm: None,
            summary,
        };
    }

    let stickout_mm = eval_mm(prog.stock.get("stick_out")).map(r3);
    let across_flats_mm = eval_mm(prog.stock.get("across_flats")).map(r3);
    let mut od = eval_mm(prog.stock.get("od").or_else(|| prog.stock.get("dia"))).map(r3);
    if od.is_none() && form == "hex_bar" {
        let ts = resolve_turning_stock(&prog.stock, 40.0);
        if ts.has_explicit_size {
            od = Some(r3(ts.envelope_dia_mm));
        }
    }
    let id = eval_mm(
        prog.stock
            .get("id")
            .or_else(|| prog.stock.get("bore_dia"))
            .or_else(|| prog.stock.get("pre_bore"))
            .or_else(|| prog.stock.get("bore")),
    )
    .map(r3);
    let len = eval_mm(
        prog.stock
            .get("length")
            .or_else(|| prog.stock.get("thickness"))
            .or_else(|| prog.stock.get("len"))
            .or_else(|| prog.stock.get("stick_out")),
    )
    .map(r3);

    let dim_lbl = if is_blank { "T" } else { "L" };
    let summary = match (sx, sy, sz, across_flats_mm, od, id, len) {
        (Some(x), Some(y), Some(z), _, _, _, _) => {
            format!("{form_lbl} {x:.1} x {y:.1} x {z:.1} mm")
        }
        (_, _, _, Some(af), Some(ac), _, Some(l)) => {
            format!("{form_lbl} AF {af:.1} mm (AC {ac:.1} mm) x {dim_lbl} {l:.1} mm")
        }
        (_, _, _, Some(af), _, _, Some(l)) => {
            format!("{form_lbl} AF {af:.1} mm x {dim_lbl} {l:.1} mm")
        }
        (_, _, _, _, Some(d), Some(bi), Some(l)) if bi > 0.0 => {
            format!("{form_lbl} OD {d:.1} mm x ID {bi:.1} mm x {dim_lbl} {l:.1} mm")
        }
        (_, _, _, _, Some(d), _, Some(l)) => {
            format!("{form_lbl} OD {d:.1} mm x {dim_lbl} {l:.1} mm")
        }
        (_, _, _, _, Some(d), _, None) => {
            format!("{form_lbl} OD {d:.1} mm")
        }
        _ => form_lbl,
    };

    StockSetupSummary {
        form,
        size_x_mm: sx,
        size_y_mm: sy,
        size_z_mm: sz,
        od_mm: od,
        id_mm: id,
        length_mm: len,
        stickout_mm,
        across_flats_mm,
        summary,
    }
}

fn describe_x_zero(x: XZeroKind) -> &'static str {
    x.canonical_str()
}

fn describe_y_zero(y: YZeroKind) -> &'static str {
    y.canonical_str()
}

fn clamp_edge_label(c: &StageClamp, bounds: &WorkpieceXyBounds) -> String {
    let cx = 0.5 * (c.x_min + c.x_max);
    let cy = 0.5 * (c.y_min + c.y_max);
    let grip = compute_clamp_grip(c, bounds);
    if grip.strictly_inside {
        return "interior".into();
    }
    match grip.axis {
        Some('x') => {
            if cx >= 0.5 * (bounds.effective[0] + bounds.effective[1]) {
                "+X".into()
            } else {
                "-X".into()
            }
        }
        Some('y') => {
            if cy >= 0.5 * (bounds.effective[2] + bounds.effective[3]) {
                "+Y".into()
            } else {
                "-Y".into()
            }
        }
        _ => {
            let dx_pos = (bounds.effective[1] - cx).abs();
            let dx_neg = (cx - bounds.effective[0]).abs();
            let dy_pos = (bounds.effective[3] - cy).abs();
            let dy_neg = (cy - bounds.effective[2]).abs();
            let min_d = dx_pos.min(dx_neg).min(dy_pos).min(dy_neg);
            if (min_d - dx_pos).abs() < 1e-6 {
                "+X".into()
            } else if (min_d - dx_neg).abs() < 1e-6 {
                "-X".into()
            } else if (min_d - dy_pos).abs() < 1e-6 {
                "+Y".into()
            } else {
                "-Y".into()
            }
        }
    }
}

fn clamp_to_card(c: &StageClamp, bounds: &WorkpieceXyBounds) -> ClampLayoutCard {
    let grip = compute_clamp_grip(c, bounds);
    ClampLayoutCard {
        name: c.name.clone(),
        center_x_mm: r2(0.5 * (c.x_min + c.x_max)),
        center_y_mm: r2(0.5 * (c.y_min + c.y_max)),
        size_x_mm: r2((c.x_max - c.x_min).max(0.0)),
        size_y_mm: r2((c.y_max - c.y_min).max(0.0)),
        z_top_mm: r2(c.z_top),
        stud_z_top_mm: c.stud_z_top.map(r2),
        edge: clamp_edge_label(c, bounds),
        bite_mm: r2(grip.bite_mm),
        overhang_mm: r2(grip.overhang_mm),
    }
}

fn extract_single_stage_clamps(setup: &ExpandedSetup) -> Vec<StageClamp> {
    let mut out = Vec::new();
    if let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") {
        for (i, item) in items.iter().enumerate() {
            if let Some(c) = parse_clamp_eval(item, i) {
                out.push(c);
            }
        }
    }
    out
}

fn resolve_tailstock_mode(prog: &ExpandedProgram, machine: Option<&MachineProfile>) -> TailstockMode {
    prog.machine
        .get("tailstock")
        .or_else(|| prog.machine.get("tailstock_mode"))
        .and_then(EvalVal::as_str)
        .and_then(|s| TailstockMode::parse(s).ok())
        .unwrap_or_else(|| machine.map(|m| m.options.tailstock_mode).unwrap_or(TailstockMode::None))
}

fn collect_setup_tailstock_actions(
    setup: &ExpandedSetup,
    setup_motion: Option<&crate::motion::SetupMotion>,
) -> (Vec<String>, Option<f64>) {
    let mut actions = Vec::new();
    let mut center_z = eval_mm(setup.workholding.get("tailstock_center_z")).map(r2);
    for st in &setup.steps {
        for op in &st.ops {
            if op.kind == "tailstock" {
                let act = op
                    .fields
                    .get("action")
                    .and_then(EvalVal::as_str)
                    .unwrap_or("retract");
                if !actions.iter().any(|a| a == act) {
                    actions.push(act.to_string());
                }
                if center_z.is_none() {
                    center_z = eval_mm(op.fields.get("center_z")).map(r2);
                }
            }
        }
    }
    if actions.is_empty() {
        if let Some(sm) = setup_motion {
            for mv in &sm.moves {
                if mv.kind == "tailstock" {
                    if let Some(act) = mv.meta["action"].as_str() {
                        if !actions.iter().any(|a| a == act) {
                            actions.push(act.to_string());
                        }
                    }
                    if center_z.is_none() {
                        center_z = mv.meta["center_z_mm"].as_f64().map(r2);
                    }
                }
            }
        }
    }
    (actions, center_z)
}

fn collect_setup_handoffs(setup_motion: Option<&crate::motion::SetupMotion>) -> Vec<SpindleHandoffCard> {
    let mut out = Vec::new();
    let Some(sm) = setup_motion else {
        return out;
    };
    for mv in &sm.moves {
        if mv.kind != "part_transfer" {
            continue;
        }
        out.push(SpindleHandoffCard {
            part_off_tool: mv.meta["part_off_tool"]
                .as_str()
                .or(mv.tool_name.as_deref())
                .unwrap_or("cutoff")
                .to_string(),
            part_off_z_mm: r2(mv.meta["physical_at_z_mm"]
                .as_f64()
                .or_else(|| mv.meta["at_z_mm"].as_f64())
                .or(mv.z)
                .unwrap_or(-80.0)),
            sub_grip_len_mm: r2(mv.meta["sub_grip_len_mm"].as_f64().unwrap_or(20.0)),
            sync_rpm: mv.meta["sync_rpm"].as_f64().unwrap_or(800.0).round(),
            sub_work_offset: mv.meta["sub_work_offset"]
                .as_str()
                .unwrap_or("G55")
                .to_string(),
            c_phase_sync: mv.meta["c_phase_sync"].as_bool().unwrap_or(false),
            c_phase_sync_policy: mv.meta["c_phase_sync_policy"]
                .as_str()
                .unwrap_or("AUTO")
                .to_string(),
            seat_mode: mv.meta["seat_mode"]
                .as_str()
                .unwrap_or("grip_len")
                .to_string(),
        });
    }
    out
}

fn build_setup_card(
    prog: &ExpandedProgram,
    setup: &ExpandedSetup,
    plan: &MotionPlan,
    mill3_post: &Mill3PostOptions,
    machine: Option<&MachineProfile>,
    stock: &StockSetupSummary,
) -> SetupCard {
    let setup_motion = plan.setups.iter().find(|s| s.index == setup.index);
    let work_offset = mill3_post
        .work_offsets
        .get(&setup.index)
        .cloned()
        .or_else(|| setup_motion.map(|s| s.work_offset.clone()))
        .or_else(|| {
            setup
                .datum
                .get("work_offset")
                .and_then(EvalVal::as_str)
                .map(str::to_string)
        })
        .unwrap_or_else(|| "G54".into());

    let work_offsets = if prog.flavor == "mill_3axis" {
        let wos = resolve_setup_work_offsets(setup);
        if wos.len() >= 2 { wos } else { Vec::new() }
    } else {
        Vec::new()
    };

    let workholding_type = setup
        .workholding
        .get("type")
        .or_else(|| setup.workholding.get("chuck"))
        .or_else(|| setup.workholding.get("main_chuck"))
        .and_then(EvalVal::as_str)
        .unwrap_or("fixture")
        .to_string();
    let from_setup = setup
        .workholding
        .get("from_setup")
        .and_then(EvalVal::as_qty)
        .map(|q| q.value.round().max(1.0) as usize);
    let flip = setup
        .workholding
        .get("flip")
        .and_then(EvalVal::as_str)
        .map(str::to_string);
    let retract_z_mm = eval_mm(setup.safety.get("retract_z")).map(r3);
    let clearance_z_mm = eval_mm(setup.safety.get("clearance_z")).map(r3);
    let parallels_top_z_mm = eval_mm(setup.workholding.get("parallels_top_z")).map(r3);

    let g52_z_shift_mm = setup_motion
        .and_then(|sm| sm.g52_shift)
        .map(|s| r3(s[2]));

    // Build datum instructions
    let mut instructions: Vec<String> = Vec::new();
    let (x_zero, y_zero, z_zero, pickup_mode, visual_margin_mm) = if prog.flavor == "mill_3axis" {
        let frame = resolve_mill3_xy_datum(prog, setup);
        let xz = setup
            .datum
            .get("x_zero")
            .and_then(EvalVal::as_str)
            .map(|s| s.to_string())
            .unwrap_or_else(|| describe_x_zero(frame.x_zero).to_string());
        let yz = setup
            .datum
            .get("y_zero")
            .and_then(EvalVal::as_str)
            .map(|s| s.to_string())
            .unwrap_or_else(|| describe_y_zero(frame.y_zero).to_string());
        let zz = setup
            .datum
            .get("z_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("finished_top_face")
            .to_string();
        let (pm, vm) = if frame.pickup_mode == DatumPickupMode::RoughVisual {
            ("rough_visual".to_string(), Some(r2(frame.visual_margin_mm)))
        } else {
            ("standard".to_string(), None)
        };

        if let Some(corner) = frame.corner_name {
            instructions.push(format!(
                "Set {work_offset} XY origin at corner '{corner}' (X={xz}, Y={yz})."
            ));
        } else {
            instructions.push(format!(
                "Set {work_offset} XY origin: X0 = {xz}, Y0 = {yz}."
            ));
        }
        if let Some(margin) = vm {
            instructions.push(format!(
                "Rough visual pickup mode active: +/-{margin:.1} mm stock margin verified clear before cutting."
            ));
        }
        if let Some(pz) = parallels_top_z_mm {
            let part_t = eval_mm(setup.datum.get("part_thickness")).unwrap_or(pz.abs());
            instructions.push(format!(
                "Set {work_offset} Z0 = {zz} (parallels top at Z={pz:.3} mm -> Z0 = parallels + {:.3} mm).",
                part_t
            ));
        } else {
            instructions.push(format!("Set {work_offset} Z0 at {zz}."));
        }
        (xz, yz, zz, pm, vm)
    } else if prog.flavor == "lathe" {
        let xz = setup
            .datum
            .get("x_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("spindle_center")
            .to_string();
        let yz = setup
            .datum
            .get("y_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("N/A")
            .to_string();
        let zz = setup
            .datum
            .get("z_zero")
            .or_else(|| setup.datum.get("z0"))
            .and_then(EvalVal::as_str)
            .unwrap_or("finished_front_face")
            .to_string();
        instructions.push(format!(
            "Set {work_offset} Z0 = {zz} (X0 = {xz}, diameter mode)."
        ));
        if let Some(gl) = eval_mm(setup.workholding.get("grip_len")) {
            if let Some(jfz) = eval_mm(setup.workholding.get("jaw_face_z")) {
                instructions.push(format!(
                    "Verify chuck jaw grip depth {gl:.1} mm with jaw face at Z={jfz:.1} mm."
                ));
            } else {
                instructions.push(format!("Verify chuck jaw grip depth {gl:.1} mm."));
            }
        }
        if let Some(z_shift) = g52_z_shift_mm {
            instructions.push(format!(
                "Remaining-stock G52 Z work shift active: Z{z_shift:.3} mm from Setup 1."
            ));
        }
        (xz, yz, zz, "standard".to_string(), None)
    } else if prog.flavor == "mill_5axis" {
        let xz = setup
            .datum
            .get("x_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("stock_center")
            .to_string();
        let yz = setup
            .datum
            .get("y_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("stock_center")
            .to_string();
        let zz = setup
            .datum
            .get("z_zero")
            .or_else(|| setup.datum.get("z0"))
            .and_then(EvalVal::as_str)
            .unwrap_or("stock_top")
            .to_string();
        instructions.push(format!(
            "Set {work_offset} datum: X0={xz}, Y0={yz}, Z0={zz}."
        ));
        if let Some(rh) = eval_mm(setup.workholding.get("riser_height")) {
            instructions.push(format!(
                "Verify {rh:.1} mm riser/fixture stack centered on rotary platter before RTCP/tilted planes."
            ));
        }
        if let Some(m) = machine {
            if let (Some(wp), Some(rtcp)) = (
                m.options.work_plane_code.as_deref(),
                m.options.rtcp_code.as_deref(),
            ) {
                instructions.push(format!(
                    "Confirm {wp} tilted work-plane & {rtcp} RTCP pivot calibration active on {work_offset}."
                ));
            }
        }
        (xz, yz, zz, "standard".to_string(), None)
    } else if prog.flavor == "mill_turn" {
        let xz = setup
            .datum
            .get("x_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("spindle_center")
            .to_string();
        let yz = setup
            .datum
            .get("y_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("spindle_center")
            .to_string();
        let zz = setup
            .datum
            .get("z_zero")
            .or_else(|| setup.datum.get("z0"))
            .and_then(EvalVal::as_str)
            .unwrap_or("finished_front_face")
            .to_string();
        let cz = setup
            .datum
            .get("c_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("arbitrary");
        instructions.push(format!(
            "Set main spindle {work_offset} datum: X0={xz}, Z0={zz}, C0={cz}."
        ));
        (xz, yz, zz, "standard".to_string(), None)
    } else {
        let xz = setup
            .datum
            .get("x_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("spindle_center")
            .to_string();
        let yz = setup
            .datum
            .get("y_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("spindle_center")
            .to_string();
        let zz = setup
            .datum
            .get("z_zero")
            .and_then(EvalVal::as_str)
            .unwrap_or("finished_front_face")
            .to_string();
        instructions.push(format!("Set {work_offset} datum: X0={xz}, Y0={yz}, Z0={zz}."));
        (xz, yz, zz, "standard".to_string(), None)
    };

    // Include explicit locate_datum manual notes and declared touch_probe specs from setup steps
    let mut noted_probes: Vec<String> = Vec::new();
    for st in &setup.steps {
        for op in &st.ops {
            if matches!(op.kind.as_str(), "locate_datum" | "datum_pickup") {
                if let Some(note) = op.fields.get("manual_note").and_then(EvalVal::as_str) {
                    if !instructions.iter().any(|existing| existing == note) {
                        instructions.push(note.to_string());
                    }
                }
                let pt = op
                    .fields
                    .get("probe_tool")
                    .and_then(EvalVal::as_str)
                    .filter(|s| !s.is_empty())
                    .map(str::to_string)
                    .or_else(|| crate::compiler_mill3::first_touch_probe_tool(prog));
                if let Some(pt_name) = pt {
                    if !noted_probes.contains(&pt_name) {
                        noted_probes.push(pt_name.clone());
                        let spec = crate::compiler_mill3::TouchProbeSpec::from_program(prog, &pt_name);
                        let note = spec.summary_note();
                        if !instructions.iter().any(|existing| existing == &note) {
                            instructions.push(note);
                        }
                    }
                }
            }
        }
    }
    if let Some(sm) = setup_motion {
        for c in &sm.datum_comments {
            if !instructions.iter().any(|existing| existing == c) {
                instructions.push(c.clone());
            }
        }
    }

    // Extract parallels / under-supports
    let parallels: Vec<ParallelSupportCard> = extract_under_supports(prog, setup)
        .into_iter()
        .map(|u| ParallelSupportCard {
            name: u.name,
            x_min_mm: r2(u.x_min),
            x_max_mm: r2(u.x_max),
            y_min_mm: r2(u.y_min),
            y_max_mm: r2(u.y_max),
            z_top_mm: r2(u.z_top),
            z_bottom_mm: r2(u.z_bottom),
        })
        .collect();

    // Extract per-stage or single-stage clamp layout
    let bounds = setup_workpiece_xy_bounds(prog, setup);
    let stages: Vec<WorkholdingStageCard> = if let Some(cfg) = extract_stage_config_for_setup(setup)
    {
        cfg.stages
            .iter()
            .enumerate()
            .map(|(idx, st)| {
                let clamps: Vec<ClampLayoutCard> = st
                    .clamps
                    .iter()
                    .map(|c| clamp_to_card(c, &bounds))
                    .collect();
                let max_z = clamps
                    .iter()
                    .map(|c| c.z_top_mm.max(c.stud_z_top_mm.unwrap_or(c.z_top_mm)))
                    .fold(0.0_f64, f64::max);
                WorkholdingStageCard {
                    stage_index: idx + 1,
                    stage_name: st.name.clone(),
                    clamps,
                    max_clamp_z_top_mm: r2(max_z),
                }
            })
            .collect()
    } else {
        let single = extract_single_stage_clamps(setup);
        if single.is_empty() {
            Vec::new()
        } else {
            let clamps: Vec<ClampLayoutCard> = single
                .iter()
                .map(|c| clamp_to_card(c, &bounds))
                .collect();
            let max_z = clamps
                .iter()
                .map(|c| c.z_top_mm.max(c.stud_z_top_mm.unwrap_or(c.z_top_mm)))
                .fold(0.0_f64, f64::max);
            vec![WorkholdingStageCard {
                stage_index: 1,
                stage_name: "Stage 1 (Single Setup)".into(),
                clamps,
                max_clamp_z_top_mm: r2(max_z),
            }]
        }
    };

    // Extract M00 swap / pause checkpoints from compiled MotionPlan
    let mut swap_checkpoints: Vec<SwapCheckpointCard> = Vec::new();
    if let Some(sm) = setup_motion {
        for mv in &sm.moves {
            if mv.kind != "pause" {
                continue;
            }
            let is_swap = mv.op_kind == "clamp_swap"
                || mv.op_kind == "reclamp"
                || mv.meta["checkpoint"]["kind"]
                    .as_str()
                    .is_some_and(|k| matches!(k, "clamp_swap" | "reclamp" | "flip"));
            if !is_swap {
                continue;
            }
            let reason = mv.meta["reason"]
                .as_str()
                .unwrap_or("OPERATOR CLAMP SWAP")
                .to_string();
            let install_clamps: Vec<String> = mv.meta["install_clamps"]
                .as_array()
                .map(|arr| {
                    arr.iter()
                        .filter_map(|v| v.as_str().map(str::to_string))
                        .collect()
                })
                .unwrap_or_default();
            let release_clamps: Vec<String> = mv.meta["release_clamps"]
                .as_array()
                .map(|arr| {
                    arr.iter()
                        .filter_map(|v| v.as_str().map(str::to_string))
                        .collect()
                })
                .unwrap_or_default();
            let checklist: Vec<String> = mv.meta["checklist"]
                .as_array()
                .map(|arr| {
                    arr.iter()
                        .filter_map(|v| v.as_str().map(str::to_string))
                        .collect()
                })
                .unwrap_or_default();
            swap_checkpoints.push(SwapCheckpointCard {
                step_title: mv.step_title.clone(),
                reason,
                install_clamps,
                release_clamps,
                checklist,
            });
        }
    }

    let lathe_setup = if prog.flavor == "lathe" {
        let stock_dia = stock.od_mm.unwrap_or(40.0);
        let bar_stickout_mm = eval_mm(prog.stock.get("stick_out"))
            .or(stock.length_mm)
            .map(r2);
        let front_z = bar_stickout_mm.unwrap_or(50.0);
        let (si_dia, si_z) = eval_safe_index(setup, stock_dia, front_z);
        let machine_max_rpm = machine.map(|m| m.kinematics.max_spindle_rpm as f64).unwrap_or(4000.0);
        let g50_max = setup
            .safety
            .get("max_spindle")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
            .unwrap_or(2500.0)
            .min(machine_max_rpm);
        let (tailstock_actions, tailstock_center_z_mm) =
            collect_setup_tailstock_actions(setup, setup_motion);
        Some(LatheSetupCard {
            chuck_type: workholding_type.clone(),
            grip_depth_mm: eval_mm(setup.workholding.get("grip_len")).map(r2),
            jaw_face_z_mm: eval_mm(setup.workholding.get("jaw_face_z")).map(r2),
            jaw_margin_mm: eval_mm(setup.safety.get("jaw_margin")).map(r2),
            bar_stickout_mm,
            safe_index_dia_mm: r2(si_dia),
            safe_index_z_mm: r2(si_z),
            g50_max_spindle_rpm: g50_max.round(),
            work_offset: work_offset.clone(),
            z_zero_face: z_zero.clone(),
            g52_z_shift_mm,
            tailstock_actions,
            tailstock_center_z_mm,
        })
    } else {
        None
    };

    let mill5_setup = if prog.flavor == "mill_5axis" {
        let riser_height_mm = eval_mm(setup.workholding.get("riser_height")).map(r2);
        let vise_top_z_mm = eval_mm(setup.workholding.get("vise_top_z")).map(r2);
        let grip_z_mm = eval_mm(setup.workholding.get("grip_z")).map(r2);
        let stock_height_mm = stock.size_z_mm.or(stock.length_mm).map(r2);
        let fixture_part_h = vise_top_z_mm.map(|v| v.abs()).or(stock_height_mm);
        let stack_height_above_table_mm = match (riser_height_mm, fixture_part_h) {
            (Some(rh), Some(fh)) => Some(r2(rh + fh)),
            (Some(rh), None) => Some(r2(rh)),
            (None, Some(fh)) => Some(r2(fh)),
            (None, None) => None,
        };
        let z_travel = machine.map(|m| m.kinematics.z_travel_mm);
        let remaining_z_travel_mm = match (z_travel, stack_height_above_table_mm) {
            (Some(zt), Some(st)) => Some(r2(zt - st)),
            _ => None,
        };
        let clr_sphere = eval_mm(setup.safety.get("clearance_sphere_rad"))
            .or_else(|| eval_mm(prog.machine.get("clearance_sphere_rad")))
            .or_else(|| machine.and_then(|m| m.kinematics.clearance_sphere_rad_mm))
            .map(r2);
        let table_clearance_summary = match (
            riser_height_mm,
            stack_height_above_table_mm,
            z_travel,
            remaining_z_travel_mm,
        ) {
            (Some(rh), Some(stack), Some(zt), Some(rem)) => format!(
                "Riser {rh:.1} mm + fixture/stock stack = {stack:.1} mm above table vs Z-travel {zt:.1} mm ({rem:.1} mm headroom before tool assembly)"
            ),
            (None, Some(stack), Some(zt), Some(rem)) => format!(
                "No riser declared; fixture/stock stack = {stack:.1} mm above platter vs Z-travel {zt:.1} mm ({rem:.1} mm headroom before tool assembly)"
            ),
            _ => "Verify fixture height vs trunnion/table clearance and Z-travel before rotary tilt.".to_string(),
        };

        let mut work_planes: Vec<IndexedWorkPlaneCard> = Vec::new();
        let mut uses_simultaneous_rtcp = false;
        if let Some(sm) = setup_motion {
            for mv in &sm.moves {
                if mv.kind == "work_plane_on" {
                    let wp_name = mv.meta["name"]
                        .as_str()
                        .or(mv.work_plane.as_deref())
                        .unwrap_or("work_plane")
                        .to_string();
                    let a = r2(mv.meta["tilt_a_deg"].as_f64().or(mv.a).unwrap_or(0.0));
                    let b = r2(mv.meta["tilt_b_deg"].as_f64().or(mv.b).unwrap_or(0.0));
                    let c = r2(mv.meta["rotate_c_deg"].as_f64().or(mv.c).unwrap_or(0.0));
                    if !work_planes.iter().any(|w| {
                        w.name == wp_name
                            && (w.tilt_a_deg - a).abs() < 1e-3
                            && (w.tilt_b_deg - b).abs() < 1e-3
                            && (w.rotate_c_deg - c).abs() < 1e-3
                    }) {
                        work_planes.push(IndexedWorkPlaneCard {
                            name: wp_name,
                            tilt_a_deg: a,
                            tilt_b_deg: b,
                            rotate_c_deg: c,
                        });
                    }
                } else if mv.kind == "rtcp_on" {
                    uses_simultaneous_rtcp = true;
                }
            }
        }
        Some(Mill5SetupCard {
            riser_height_mm,
            vise_top_z_mm,
            grip_z_mm,
            stock_height_mm,
            stack_height_above_table_mm,
            remaining_z_travel_mm,
            table_clearance_summary,
            clearance_sphere_rad_mm: clr_sphere,
            work_planes,
            uses_simultaneous_rtcp,
        })
    } else {
        None
    };

    let mill_turn_setup = if prog.flavor == "mill_turn" {
        let stock_dia = stock.od_mm.unwrap_or(50.0);
        let bar_stickout_mm = eval_mm(prog.stock.get("stick_out"))
            .or(stock.length_mm)
            .map(r2);
        let (si_dia, si_z) = eval_safe_index(setup, stock_dia, 0.0);
        let machine_max_rpm = machine.map(|m| m.kinematics.max_spindle_rpm as f64).unwrap_or(4000.0);
        let g50_max = setup
            .safety
            .get("max_spindle")
            .and_then(EvalVal::as_qty)
            .map(|q| q.value)
            .unwrap_or(3000.0)
            .min(machine_max_rpm);
        let chuck_size_mm = eval_mm(setup.workholding.get("chuck_size"))
            .or_else(|| machine.and_then(|m| m.kinematics.chuck_size_mm))
            .map(r2);
        let sub_spindle_enabled = setup
            .workholding
            .get("sub_spindle")
            .and_then(EvalVal::as_bool)
            .unwrap_or_else(|| machine.is_some_and(|m| m.kinematics.has_sub_spindle));
        let clr_sphere = eval_mm(setup.safety.get("clearance_sphere_rad"))
            .or_else(|| eval_mm(prog.machine.get("clearance_sphere_rad")))
            .or_else(|| machine.and_then(|m| m.kinematics.clearance_sphere_rad_mm))
            .map(r2);
        let mut b_angles: Vec<f64> = Vec::new();
        if let Some(sm) = setup_motion {
            for mv in &sm.moves {
                let b_opt = match mv.kind.as_str() {
                    "work_plane_on" => mv.meta["tilt_b_deg"].as_f64().or(mv.b),
                    "tool_change" => mv.meta["b_axis_flip_deg"].as_f64(),
                    "part_transfer" => mv.b,
                    _ => None,
                };
                if let Some(b) = b_opt {
                    let br = r2(b);
                    if !b_angles.iter().any(|x| (*x - br).abs() < 1e-3) {
                        b_angles.push(br);
                    }
                }
            }
        }
        b_angles.sort_by(|a, b| a.total_cmp(b));
        let handoffs = collect_setup_handoffs(setup_motion);
        Some(MillTurnSetupCard {
            main_chuck_type: workholding_type.clone(),
            chuck_size_mm,
            grip_depth_mm: eval_mm(setup.workholding.get("grip_len")).map(r2),
            jaw_face_z_mm: eval_mm(setup.workholding.get("jaw_face_z")).map(r2),
            jaw_margin_mm: eval_mm(setup.safety.get("jaw_margin")).map(r2),
            bar_stickout_mm,
            sub_spindle_enabled,
            sub_jaw_face_z_mm: eval_mm(setup.workholding.get("sub_jaw_face_z")).map(r2),
            safe_index_dia_mm: r2(si_dia),
            safe_index_z_mm: r2(si_z),
            g50_max_spindle_rpm: g50_max.round(),
            clearance_sphere_rad_mm: clr_sphere,
            b_axis_angles_deg: b_angles,
            handoffs,
        })
    } else {
        None
    };

    SetupCard {
        setup_index: setup.index,
        title: setup.title.clone(),
        orientation: setup.orientation.clone(),
        workholding_type,
        from_setup,
        flip,
        retract_z_mm,
        clearance_z_mm,
        parallels_top_z_mm,
        parallels,
        datum: SetupDatumCard {
            work_offset,
            work_offsets,
            x_zero,
            y_zero,
            z_zero,
            pickup_mode,
            visual_margin_mm,
            instructions,
        },
        stages,
        swap_checkpoints,
        lathe: lathe_setup,
        mill_5axis: mill5_setup,
        mill_turn: mill_turn_setup,
    }
}

#[derive(Default)]
struct ToolRuntimeStats {
    deepest_z: Option<f64>,
    highest_cut_z: Option<f64>,
    max_rpm: Option<f64>,
    max_css: Option<f64>,
    max_feed: Option<f64>,
    max_feed_rev: Option<f64>,
    modes: BTreeSet<String>,
    spindles: BTreeSet<String>,
    sub_offset: Option<usize>,
    setups: BTreeSet<usize>,
}

fn build_tool_crib(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    slot_map: &HashMap<String, ToolSlot>,
) -> Vec<ToolCribEntry> {
    let is_mill3 = prog.flavor == "mill_3axis";
    let mut stats: HashMap<String, ToolRuntimeStats> = HashMap::new();

    for setup in &plan.setups {
        let mut active_tool: Option<String> = None;
        for mv in &setup.moves {
            if mv.kind == "tool_change" {
                active_tool = mv.tool_name.clone();
                if let Some(ref tn) = active_tool {
                    let st = stats.entry(tn.clone()).or_default();
                    st.setups.insert(setup.index);
                    if !is_mill3 {
                        if let Some(m) = mv.meta["mt_mode"].as_str() {
                            let lbl = match m {
                                "turn" => "turning",
                                "mill" => "live_milling",
                                other => other,
                            };
                            st.modes.insert(lbl.to_string());
                        }
                        if let Some(sp) = mv.meta["spindle"].as_str() {
                            st.spindles.insert(sp.to_string());
                        }
                        if let Some(so) = mv.meta["sub_spindle_offset"].as_u64() {
                            st.sub_offset = Some(so as usize);
                        }
                    }
                }
                continue;
            }
            let Some(tn) = mv.tool_name.as_deref().or(active_tool.as_deref()) else {
                continue;
            };
            let st = stats.entry(tn.to_string()).or_default();
            st.setups.insert(setup.index);

            if let Some(rpm) = mv.spindle_rpm {
                if rpm > 0.0 {
                    st.max_rpm = Some(st.max_rpm.map_or(rpm, |cur| cur.max(rpm)));
                }
            }
            if !is_mill3 {
                if let Some(mrpm) = mv.max_rpm {
                    if mrpm > 0.0 {
                        st.max_rpm = Some(st.max_rpm.map_or(mrpm, |cur| cur.max(mrpm)));
                    }
                }
                if let Some(css) = mv.surface_speed_m_min {
                    if css > 0.0 {
                        st.max_css = Some(st.max_css.map_or(css, |cur| cur.max(css)));
                    }
                }
            }
            let is_cut = matches!(
                mv.kind.as_str(),
                "linear"
                    | "arc_cw"
                    | "arc_ccw"
                    | "cycle_drill"
                    | "cycle_peck"
                    | "cycle_tap"
                    | "thread_pass"
                    | "groove"
            ) || (!is_mill3 && mv.kind == "part_transfer");
            if is_cut {
                if let Some(f) = mv.feed {
                    if f > 0.0 {
                        if !is_mill3 && mv.feed_mode.as_deref() == Some("mm_rev") {
                            st.max_feed_rev = Some(st.max_feed_rev.map_or(f, |cur| cur.max(f)));
                        } else {
                            st.max_feed = Some(st.max_feed.map_or(f, |cur| cur.max(f)));
                        }
                    }
                }
                let cut_z = if !is_mill3 {
                    mv.meta["local_z"].as_f64().or(mv.z)
                } else {
                    mv.z
                };
                if let Some(z) = cut_z {
                    st.deepest_z = Some(st.deepest_z.map_or(z, |cur| cur.min(z)));
                    st.highest_cut_z = Some(st.highest_cut_z.map_or(z, |cur| cur.max(z)));
                }
            }
        }
    }

    // Collect every tool actually used in the plan (or declared if plan has none)
    let mut tool_names: Vec<String> = Vec::new();
    for tn in &plan.tools_used {
        if !tool_names.contains(tn) {
            tool_names.push(tn.clone());
        }
    }
    if tool_names.is_empty() {
        for tn in &prog.tools_declared {
            if !tool_names.contains(tn) {
                tool_names.push(tn.clone());
            }
        }
    }

    let mut entries: Vec<ToolCribEntry> = Vec::new();
    for tn in tool_names {
        let slot = slot_map.get(&tn).copied().unwrap_or_else(|| ToolSlot::simple(1));
        let tf = prog.tools.get(&tn);
        let tool_type = tf
            .and_then(|m| m.get("type"))
            .and_then(EvalVal::as_str)
            .unwrap_or("tool")
            .to_string();
        let diameter_mm = tf
            .and_then(|m| {
                eval_mm(
                    m.get("dia")
                        .or_else(|| m.get("stylus_dia"))
                        .or_else(|| m.get("tip_dia")),
                )
            })
            .map(r3);
        let flute_length_mm = tf
            .and_then(|m| eval_mm(m.get("flute_len").or_else(|| m.get("max_depth"))))
            .map(r2);
        let declared_reach_mm = tf
            .and_then(|m| {
                eval_mm(
                    m.get("reach")
                        .or_else(|| m.get("stylus_len"))
                        .or_else(|| m.get("length"))
                        .or_else(|| m.get("stickout"))
                        .or_else(|| m.get("max_reach")),
                )
            })
            .map(r2);
        let holder_dia_mm = tf.and_then(|m| eval_mm(m.get("holder_dia"))).map(r2);
        let material = tf
            .and_then(|m| m.get("material"))
            .and_then(EvalVal::as_str)
            .map(str::to_string);

        let rt = stats.get(&tn);
        let deepest_z_min_mm = rt.and_then(|s| s.deepest_z).map(r3);
        let min_required_stickout_mm = match deepest_z_min_mm {
            Some(z_min) => {
                let top_ref = rt
                    .and_then(|s| s.highest_cut_z)
                    .map(|z_hi| z_hi.max(0.0))
                    .unwrap_or(0.0);
                let cut_depth = (top_ref - z_min).max(z_min.abs());
                let raw_req = cut_depth + STICKOUT_CLEARANCE_MM;
                let with_flute = flute_length_mm.map_or(raw_req, |fl| raw_req.max(fl + 2.0));
                Some(r1(with_flute))
            }
            None => flute_length_mm.map(|fl| r1(fl + 2.0)),
        };

        let (
            insert,
            hand,
            nose_radius_mm,
            width_mm,
            min_bore_mm,
            gauge_len_mm,
            holder_len_mm,
            max_css_m_min,
            max_feed_mm_rev,
            tool_mode,
            spindle_side,
            sub_spindle_offset,
        ) = if is_mill3 {
            (None, None, None, None, None, None, None, None, None, None, None, None)
        } else {
            let insert = tf
                .and_then(|m| m.get("insert"))
                .and_then(EvalVal::as_str)
                .map(str::to_string);
            let hand = tf
                .and_then(|m| m.get("hand"))
                .and_then(EvalVal::as_str)
                .map(str::to_string);
            let nose_radius_mm = tf.and_then(|m| eval_mm(m.get("nose_rad"))).map(r2);
            let width_mm = tf.and_then(|m| eval_mm(m.get("width"))).map(r2);
            let min_bore_mm = tf.and_then(|m| eval_mm(m.get("min_bore"))).map(r2);
            let gauge_len_mm = tf.and_then(|m| eval_mm(m.get("gauge_len"))).map(r2);
            let holder_len_mm = tf.and_then(|m| eval_mm(m.get("holder_len"))).map(r2);
            let max_css_m_min = rt.and_then(|s| s.max_css).map(r1);
            let max_feed_mm_rev = rt.and_then(|s| s.max_feed_rev).map(r3);
            let tool_mode = if prog.flavor == "mill_turn" {
                let modes = rt.map(|s| &s.modes);
                match modes {
                    Some(m) if m.len() > 1 => Some("turning+live".to_string()),
                    Some(m) if !m.is_empty() => m.iter().next().cloned(),
                    _ => {
                        let is_turn = matches!(
                            tool_type.as_str(),
                            "od_turn"
                                | "id_bore"
                                | "od_groove"
                                | "id_groove"
                                | "od_thread"
                                | "id_thread"
                                | "part_off"
                        );
                        Some(if is_turn { "turning" } else { "live_milling" }.to_string())
                    }
                }
            } else if prog.flavor == "lathe" {
                Some("turning".to_string())
            } else {
                None
            };
            let spindle_side = if prog.flavor == "mill_turn" {
                rt.and_then(|s| {
                    if s.spindles.is_empty() {
                        None
                    } else {
                        Some(s.spindles.iter().cloned().collect::<Vec<_>>().join("+"))
                    }
                })
            } else {
                None
            };
            let sub_spindle_offset = rt.and_then(|s| s.sub_offset).or_else(|| {
                tf.and_then(|m| m.get("sub_spindle_offset"))
                    .and_then(EvalVal::as_qty)
                    .map(|q| q.value.round() as usize)
            });
            (
                insert,
                hand,
                nose_radius_mm,
                width_mm,
                min_bore_mm,
                gauge_len_mm,
                holder_len_mm,
                max_css_m_min,
                max_feed_mm_rev,
                tool_mode,
                spindle_side,
                sub_spindle_offset,
            )
        };

        entries.push(ToolCribEntry {
            tool_number: slot.tool_number,
            h_offset: slot.h_offset(),
            d_offset: slot.d_offset(),
            name: tn,
            tool_type,
            diameter_mm,
            flute_length_mm,
            declared_reach_mm,
            holder_dia_mm,
            material,
            deepest_z_min_mm,
            min_required_stickout_mm,
            max_rpm: rt.and_then(|s| s.max_rpm).map(|v| v.round()),
            max_feed_mm_min: rt.and_then(|s| s.max_feed).map(r1),
            setups_used: rt
                .map(|s| s.setups.iter().copied().collect())
                .unwrap_or_default(),
            insert,
            hand,
            nose_radius_mm,
            width_mm,
            min_bore_mm,
            gauge_len_mm,
            holder_len_mm,
            max_css_m_min,
            max_feed_mm_rev,
            tool_mode,
            spindle_side,
            sub_spindle_offset,
        });
    }

    entries.sort_by_key(|e| (e.tool_number, e.name.clone()));
    entries
}

fn contour_bbox_dims(cont: &EvaluatedContour) -> Option<(f64, f64, bool)> {
    // Check if single circle item -> return diameter
    if cont.items.len() == 1 && cont.items[0].kind == "circle" {
        let dia = eval_mm(cont.items[0].fields.get("dia"))
            .or_else(|| eval_mm(cont.items[0].fields.get("rad")).map(|r| r * 2.0))?;
        return Some((dia, dia, true));
    }
    let poly = contour_to_polygon(cont)?;
    let (x0, x1, y0, y1) = polygon_bounds(&poly)?;
    Some(((x1 - x0).abs(), (y1 - y0).abs(), false))
}

fn build_inspection_checkpoints(prog: &ExpandedProgram) -> Vec<InspectionCheckpoint> {
    let mut out: Vec<InspectionCheckpoint> = Vec::new();
    let mut seen_keys: BTreeSet<String> = BTreeSet::new();

    for setup in &prog.setups {
        let stage_cfg = extract_stage_config_for_setup(setup);
        let first_stage_name = stage_cfg
            .as_ref()
            .and_then(|c| c.stages.first())
            .map(|s| s.name.clone());
        let final_stage_name = stage_cfg
            .as_ref()
            .and_then(|c| c.stages.last())
            .map(|s| s.name.clone());

        // Track finished face Z heights per setup
        let mut face_min_to_z: Option<f64> = None;
        let mut face_max_from_z: Option<f64> = None;
        let mut drilled_dias: BTreeMap<String, (f64, f64, usize)> = BTreeMap::new(); // key -> (dia, max_depth, count)

        for step in &setup.steps {
            for op in &step.ops {
                match op.kind.as_str() {
                    "face_mill" => {
                        if let Some(tz) = eval_mm(op.fields.get("to_z")) {
                            face_min_to_z = Some(face_min_to_z.map_or(tz, |c| c.min(tz)));
                        }
                        if let Some(fz) = eval_mm(op.fields.get("from_z")) {
                            face_max_from_z = Some(face_max_from_z.map_or(fz, |c| c.max(fz)));
                        }
                    }
                    "turn_finish" | "bore_finish" if prog.flavor != "mill_3axis" => {
                        if let Some(pname) = op.fields.get("profile").and_then(EvalVal::as_str) {
                            let key = format!("S{}:prof:{pname}:{}", setup.index, op.kind);
                            if seen_keys.insert(key) {
                                if let Some(prof) = prog.profiles.get(pname) {
                                    let (mut min_d, mut max_d) = (f64::INFINITY, f64::NEG_INFINITY);
                                    let (mut min_z, mut max_z) = (f64::INFINITY, f64::NEG_INFINITY);
                                    for seg in &prof.segments {
                                        min_d = min_d.min(seg.dia_mm);
                                        max_d = max_d.max(seg.dia_mm);
                                        min_z = min_z.min(seg.z_mm);
                                        max_z = max_z.max(seg.z_mm);
                                    }
                                    if min_d.is_finite() && max_d.is_finite() {
                                        let is_id = op.kind == "bore_finish" || prof.side == "id";
                                        let cat = if is_id { "turned_id" } else { "turned_od" };
                                        let lbl = if is_id { "ID" } else { "OD" };
                                        let nom = if (max_d - min_d).abs() < 0.01 {
                                            format!("{lbl} {max_d:.2} mm, Z {max_z:.2}..{min_z:.2} mm")
                                        } else {
                                            format!("{lbl} {min_d:.2}..{max_d:.2} mm, Z {max_z:.2}..{min_z:.2} mm")
                                        };
                                        out.push(InspectionCheckpoint {
                                            setup_index: setup.index,
                                            stage: Some(format!("Setup {}", setup.index)),
                                            category: cat.into(),
                                            feature: pname.to_string(),
                                            nominal_mm: nom,
                                            note: "Measure finished diameter with micrometer/bore gauge and verify wear offset".into(),
                                        });
                                    }
                                }
                            }
                        }
                    }
                    "groove" if prog.flavor != "mill_3axis" => {
                        let root_d = eval_mm(op.fields.get("to_dia"));
                        let w = eval_mm(op.fields.get("width"));
                        let zs = eval_mm(op.fields.get("z_start"));
                        if let Some(rd) = root_d {
                            let side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or("od");
                            let z_str = zs.map(|z| format!("@ Z{z:.2}")).unwrap_or_default();
                            let w_str = w.map(|wv| format!(" x W {wv:.2} mm")).unwrap_or_default();
                            let key = format!("S{}:groove:{side}:{rd:.2}:{z_str}", setup.index);
                            if seen_keys.insert(key) {
                                out.push(InspectionCheckpoint {
                                    setup_index: setup.index,
                                    stage: Some(format!("Setup {}", setup.index)),
                                    category: "groove".into(),
                                    feature: format!("{} groove {}", side.to_ascii_uppercase(), z_str),
                                    nominal_mm: format!("DIA {rd:.2} mm{w_str}"),
                                    note: "Verify groove root diameter and width with blade mic / gauge".into(),
                                });
                            }
                        }
                    }
                    "thread" if prog.flavor != "mill_3axis" => {
                        let spec = op.fields.get("spec").and_then(EvalVal::as_str).unwrap_or("thread");
                        let cls = op.fields.get("class").and_then(EvalVal::as_str).unwrap_or("");
                        let side = op.fields.get("side").and_then(EvalVal::as_str).unwrap_or("od");
                        let z_end = eval_mm(op.fields.get("z_end"));
                        let key = format!("S{}:thread:{side}:{spec}:{cls}", setup.index);
                        if seen_keys.insert(key) {
                            let nom = if let Some(ze) = z_end {
                                format!("{spec} {cls} (to Z{ze:.2} mm)").trim().to_string()
                            } else {
                                format!("{spec} {cls}").trim().to_string()
                            };
                            out.push(InspectionCheckpoint {
                                setup_index: setup.index,
                                stage: Some(format!("Setup {}", setup.index)),
                                category: "thread".into(),
                                feature: format!("{} {spec}", side.to_ascii_uppercase()),
                                nominal_mm: nom,
                                note: "Check thread pitch diameter with GO / NO-GO ring or plug gauge".into(),
                            });
                        }
                    }
                    "part_off" | "part_transfer" if prog.flavor != "mill_3axis" => {
                        if let Some(az) = eval_mm(op.fields.get("at_z")) {
                            let key = format!("S{}:part_len:{az:.2}", setup.index);
                            if seen_keys.insert(key) {
                                out.push(InspectionCheckpoint {
                                    setup_index: setup.index,
                                    stage: Some(format!("Setup {}", setup.index)),
                                    category: "part_length".into(),
                                    feature: "Parted overall length".into(),
                                    nominal_mm: format!("{:.2} mm (part-off Z{az:.2} mm)", az.abs()),
                                    note: "Verify overall part length with caliper/micrometer on first piece".into(),
                                });
                            }
                        }
                    }
                    "profile_outside" => {
                        let leave = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                        if leave > 1e-4 {
                            continue;
                        }
                        if let Some(cname) = op.fields.get("contour").and_then(EvalVal::as_str) {
                            let key = format!("S{}:outer:{cname}", setup.index);
                            if seen_keys.insert(key) {
                                if let Some(cont) = prog.contours.get(cname) {
                                    if let Some((dx, dy, is_circ)) = contour_bbox_dims(cont) {
                                        let z_bot = eval_mm(op.fields.get("z_bottom"));
                                        let nom = if is_circ {
                                            format!("OD {:.2} mm", dx)
                                        } else {
                                            format!("{:.2} x {:.2} mm (X x Y)", dx, dy)
                                        };
                                        let depth_note = z_bot
                                            .map(|zb| format!("to Z={zb:.2} mm; verify wear offset D before full batch"))
                                            .unwrap_or_else(|| "verify wear offset D before full batch".into());
                                        let wp_stage = if prog.flavor != "mill_3axis" {
                                            op.work_plane.as_ref().map(|w| w.name.clone())
                                        } else {
                                            None
                                        };
                                        out.push(InspectionCheckpoint {
                                            setup_index: setup.index,
                                            stage: wp_stage
                                                .or_else(|| final_stage_name.clone())
                                                .or_else(|| Some(format!("Setup {}", setup.index))),
                                            category: "outer_profile".into(),
                                            feature: cname.to_string(),
                                            nominal_mm: nom,
                                            note: depth_note,
                                        });
                                    }
                                }
                            }
                        }
                    }
                    "profile_inside" | "pocket" => {
                        let leave = eval_mm(op.fields.get("leave_wall")).unwrap_or(0.0);
                        if leave > 1e-4 {
                            continue;
                        }
                        let cname_opt = op
                            .fields
                            .get("contour")
                            .or_else(|| op.fields.get("boundary"))
                            .and_then(EvalVal::as_str);
                        if let Some(cname) = cname_opt {
                            let wp_tag = if prog.flavor != "mill_3axis" {
                                op.work_plane.as_ref().map(|w| w.name.as_str()).unwrap_or("")
                            } else {
                                ""
                            };
                            let key = if wp_tag.is_empty() {
                                format!("S{}:inner:{cname}", setup.index)
                            } else {
                                format!("S{}:inner:{wp_tag}:{cname}", setup.index)
                            };
                            if seen_keys.insert(key) {
                                if let Some(cont) = prog.contours.get(cname) {
                                    if let Some((dx, dy, is_circ)) = contour_bbox_dims(cont) {
                                        let z_bot = eval_mm(op.fields.get("z_bottom"));
                                        let z_top = eval_mm(op.fields.get("z_top")).unwrap_or(0.0);
                                        let depth = z_bot.map(|zb| (z_top - zb).abs());
                                        let (cat, nom) = if is_circ {
                                            let d_str = depth
                                                .map(|dp| format!("DIA {:.2} mm x {:.2} mm deep", dx, dp))
                                                .unwrap_or_else(|| format!("DIA {:.2} mm", dx));
                                            ("hole_bore", d_str)
                                        } else {
                                            let w = dx.min(dy);
                                            let l = dx.max(dy);
                                            let d_str = depth
                                                .map(|dp| format!("W {:.2} x L {:.2} x D {:.2} mm", w, l, dp))
                                                .unwrap_or_else(|| format!("W {:.2} x L {:.2} mm", w, l));
                                            ("slot_or_pocket", d_str)
                                        };
                                        let wp_stage = if prog.flavor != "mill_3axis" {
                                            op.work_plane.as_ref().map(|w| w.name.clone())
                                        } else {
                                            None
                                        };
                                        out.push(InspectionCheckpoint {
                                            setup_index: setup.index,
                                            stage: wp_stage
                                                .or_else(|| final_stage_name.clone())
                                                .or_else(|| Some(format!("Setup {}", setup.index))),
                                            category: cat.into(),
                                            feature: cname.to_string(),
                                            nominal_mm: nom,
                                            note: "Check bore/slot width with pin gauge or caliper on first article".into(),
                                        });
                                    }
                                }
                            }
                        }
                    }
                    "drill" | "peck_drill" => {
                        if let Some(tname) = op.fields.get("tool").and_then(EvalVal::as_str) {
                            let is_spot = prog
                                .tools
                                .get(tname)
                                .and_then(|m| m.get("type"))
                                .and_then(EvalVal::as_str)
                                == Some("spot_drill");
                            if is_spot {
                                continue;
                            }
                            let dia = prog
                                .tools
                                .get(tname)
                                .and_then(|m| eval_mm(m.get("dia")))
                                .unwrap_or(0.0);
                            let depth = eval_mm(op.fields.get("depth")).unwrap_or(0.0);
                            if dia > 0.0 {
                                let count = match op.fields.get("at") {
                                    Some(EvalVal::List(pts)) => pts.len().max(1),
                                    Some(EvalVal::Ident(pname)) | Some(EvalVal::Str(pname)) => {
                                        prog.points.get(pname).map(|p| p.len()).unwrap_or(1)
                                    }
                                    _ => 1,
                                };
                                let key = format!("{dia:.2}");
                                let entry = drilled_dias.entry(key).or_insert((dia, depth, 0));
                                entry.1 = entry.1.max(depth);
                                entry.2 += count;
                            }
                        }
                    }
                    _ => {}
                }
            }
        }

        if let Some(tz) = face_min_to_z {
            let from_str = face_max_from_z
                .map(|fz| format!(" (stock +{fz:.2} -> {tz:+.3} mm)"))
                .unwrap_or_default();
            out.push(InspectionCheckpoint {
                setup_index: setup.index,
                stage: first_stage_name
                    .clone()
                    .or_else(|| Some(format!("Setup {}", setup.index))),
                category: "face_height".into(),
                feature: format!("Setup {} finished top face", setup.index),
                nominal_mm: format!("Z = {tz:.3} mm{from_str}"),
                note: if setup.index > 1 {
                    if let Some(t) = eval_mm(setup.datum.get("part_thickness")) {
                        format!("Verify overall part thickness = {t:.2} mm with micrometer across plate")
                    } else {
                        "Verify face cleanup, flatness, and step blend across clamp stages".into()
                    }
                } else {
                    "Verify face cleanup and flatness before proceeding to profile/holes".into()
                },
            });
        }

        if let Some(t) = eval_mm(setup.datum.get("part_thickness")) {
            let key = format!("S{}:thickness", setup.index);
            if seen_keys.insert(key) {
                out.push(InspectionCheckpoint {
                    setup_index: setup.index,
                    stage: final_stage_name.clone().or_else(|| Some(format!("Setup {}", setup.index))),
                    category: "thickness".into(),
                    feature: "Finished overall part thickness".into(),
                    nominal_mm: format!("{t:.2} mm"),
                    note: "Measure thickness at both ends and center after final facing pass".into(),
                });
            }
        }

        for (_k, (dia, max_d, count)) in drilled_dias {
            out.push(InspectionCheckpoint {
                setup_index: setup.index,
                stage: final_stage_name.clone().or_else(|| Some(format!("Setup {}", setup.index))),
                category: "drilled_holes".into(),
                feature: format!("{count}x DIA {dia:.2} mm drilled holes"),
                nominal_mm: format!("DIA {dia:.2} mm x max depth {max_d:.2} mm"),
                note: "Verify drill diameter, depth, and through-breakout on first article".into(),
            });
        }
    }

    // Keep checkpoint list concise & prioritized (deduped, ordered by setup then category)
    out
}

fn build_lathe_machine_card(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    machine: Option<&MachineProfile>,
    stock: &StockSetupSummary,
) -> LatheMachineCard {
    let turret_position = prog
        .machine
        .get("turret")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .unwrap_or_else(|| {
            machine
                .map(|m| m.options.turret_position.as_str().to_string())
                .unwrap_or_else(|| "rear_slant".into())
        });
    let headstock_side = prog
        .machine
        .get("headstock")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .unwrap_or_else(|| {
            machine
                .map(|m| m.options.headstock_side.as_str().to_string())
                .unwrap_or_else(|| "left".into())
        });
    let default_tool_mounting = prog
        .machine
        .get("tool_mounting")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .unwrap_or_else(|| {
            machine
                .map(|m| m.options.default_tool_mounting.as_str().to_string())
                .unwrap_or_else(|| "inverted".into())
        });
    let ts_mode = resolve_tailstock_mode(prog, machine);
    let mut actions = Vec::new();
    let mut center_z = None;
    for s in &prog.setups {
        let sm = plan.setups.iter().find(|m| m.index == s.index);
        let (sa, cz) = collect_setup_tailstock_actions(s, sm);
        for a in sa {
            if !actions.contains(&a) {
                actions.push(a);
            }
        }
        if center_z.is_none() {
            center_z = cz;
        }
    }
    let used_in_program = !actions.is_empty();
    let (engage_code, retract_code, dwell_sec) = match ts_mode {
        TailstockMode::None => (None, None, None),
        TailstockMode::ManualOperator => (
            Some("M00 (manual operator engage)".into()),
            Some("M00 (manual operator retract)".into()),
            None,
        ),
        TailstockMode::ProgrammableHydraulic | TailstockMode::ProgrammableServo => (
            machine
                .and_then(|m| m.options.tailstock_engage_mcode.clone())
                .or_else(|| Some("M21".into())),
            machine
                .and_then(|m| m.options.tailstock_retract_mcode.clone())
                .or_else(|| Some("M22".into())),
            machine.and_then(|m| m.options.tailstock_dwell_sec),
        ),
    };
    LatheMachineCard {
        turret_position,
        headstock_side,
        default_tool_mounting,
        turret_taper: machine
            .map(|m| m.kinematics.taper.clone())
            .unwrap_or_else(|| "VDI40".into()),
        x_travel_mm: machine.map(|m| m.kinematics.x_travel_mm).unwrap_or(210.0),
        z_travel_mm: machine.map(|m| m.kinematics.z_travel_mm).unwrap_or(520.0),
        machine_max_spindle_rpm: machine.map(|m| m.kinematics.max_spindle_rpm).unwrap_or(4000),
        chuck_size_mm: prog
            .setups
            .iter()
            .find_map(|s| eval_mm(s.workholding.get("chuck_size")))
            .or_else(|| machine.and_then(|m| m.kinematics.chuck_size_mm))
            .map(r2),
        bar_stickout_mm: stock.stickout_mm.or(stock.length_mm).map(r2),
        tailstock: LatheTailstockCard {
            mode: ts_mode.as_str().to_string(),
            used_in_program,
            engage_code,
            retract_code,
            dwell_sec,
            center_z_mm: center_z,
            actions,
        },
    }
}

fn build_mill5_card(
    prog: &ExpandedProgram,
    machine: Option<&MachineProfile>,
    setups: &[SetupCard],
    tools: &[ToolCribEntry],
) -> Mill5AxisCard {
    let kinematics_archetype = prog
        .machine
        .get("kinematics")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .unwrap_or_else(|| {
            machine
                .map(|m| m.kinematics.archetype.clone())
                .unwrap_or_else(|| "trunnion_ac".into())
        });
    let a_limits_deg = eval_deg_range(prog.machine.get("a_limits"))
        .or_else(|| limit_from_arr(machine.and_then(|m| m.kinematics.a_limits_deg)));
    let b_limits_deg = eval_deg_range(prog.machine.get("b_limits"))
        .or_else(|| limit_from_arr(machine.and_then(|m| m.kinematics.b_limits_deg)));
    let c_limits_deg = eval_deg_range(prog.machine.get("c_limits"))
        .or_else(|| limit_from_arr(machine.and_then(|m| m.kinematics.c_limits_deg)));
    let clearance_sphere_rad_mm = eval_mm(prog.machine.get("clearance_sphere_rad"))
        .or_else(|| machine.and_then(|m| m.kinematics.clearance_sphere_rad_mm))
        .map(r2);
    let rtcp_code = machine.and_then(|m| m.options.rtcp_code.clone());
    let work_plane_code = machine.and_then(|m| m.options.work_plane_code.clone());
    let rotary_clamp_mcode = machine.and_then(|m| m.options.rotary_clamp_mcode.clone());
    let rotary_unclamp_mcode = machine.and_then(|m| m.options.rotary_unclamp_mcode.clone());
    let c_axis_clamp_mcode = machine.and_then(|m| m.options.c_axis_clamp_mcode.clone());
    let c_axis_unclamp_mcode = machine.and_then(|m| m.options.c_axis_unclamp_mcode.clone());

    let uses_indexed_planes = setups
        .iter()
        .any(|s| s.mill_5axis.as_ref().is_some_and(|m| !m.work_planes.is_empty()));
    let uses_simultaneous_rtcp = setups
        .iter()
        .any(|s| s.mill_5axis.as_ref().is_some_and(|m| m.uses_simultaneous_rtcp));

    let max_tool_stickout_mm = tools
        .iter()
        .filter_map(|t| t.min_required_stickout_mm.or(t.declared_reach_mm))
        .reduce(f64::max)
        .map(r1);
    let max_tool_gauge_len_mm = tools
        .iter()
        .filter_map(|t| t.gauge_len_mm)
        .reduce(f64::max)
        .map(r1);

    let mut rtcp_checklist = Vec::new();
    if let Some(ref wp) = work_plane_code {
        if uses_indexed_planes {
            rtcp_checklist.push(format!(
                "Verify {wp} tilted work-plane option enabled and G54/datum anchored to trunnion/table center."
            ));
        }
    }
    if let Some(ref rtcp) = rtcp_code {
        let mode_note = if uses_simultaneous_rtcp {
            "active for simultaneous 5-axis toolpaths (verify G93 inverse-time feed & pivot length)"
        } else {
            "enabled and tool gauge/pivot lengths measured accurately"
        };
        rtcp_checklist.push(format!("Confirm {rtcp} RTCP/TCPM {mode_note}."));
    }
    match (rotary_unclamp_mcode.as_deref(), rotary_clamp_mcode.as_deref()) {
        (Some(u), Some(c)) => {
            let c_extra = match (c_axis_unclamp_mcode.as_deref(), c_axis_clamp_mcode.as_deref()) {
                (Some(cu), Some(cc)) => format!("; C-axis {cu}/{cc}"),
                _ => String::new(),
            };
            rtcp_checklist.push(format!(
                "Check rotary brake interlocks: unclamp {u} / clamp {c}{c_extra} before indexing."
            ));
        }
        _ => {
            rtcp_checklist.push("Verify rotary axis brake/clamp state transitions before tilted cuts.".into());
        }
    }
    if let Some(cs) = clearance_sphere_rad_mm {
        let tool_note = max_tool_gauge_len_mm
            .or(max_tool_stickout_mm)
            .map(|tl| format!(" (max tool len/stickout {tl:.1} mm)"))
            .unwrap_or_default();
        rtcp_checklist.push(format!(
            "Verify tool assembly + holder clears {cs:.1} mm clearance sphere{tool_note} on all rotary re-indexes."
        ));
    }

    Mill5AxisCard {
        kinematics_archetype,
        x_travel_mm: machine.map(|m| m.kinematics.x_travel_mm).unwrap_or(750.0),
        y_travel_mm: machine.map(|m| m.kinematics.y_travel_mm).unwrap_or(650.0),
        z_travel_mm: machine.map(|m| m.kinematics.z_travel_mm).unwrap_or(560.0),
        a_limits_deg,
        b_limits_deg,
        c_limits_deg,
        clearance_sphere_rad_mm,
        rtcp_code,
        work_plane_code,
        rotary_clamp_mcode,
        rotary_unclamp_mcode,
        c_axis_clamp_mcode,
        c_axis_unclamp_mcode,
        uses_indexed_planes,
        uses_simultaneous_rtcp,
        rtcp_checklist,
        max_tool_stickout_mm,
        max_tool_gauge_len_mm,
    }
}

fn build_millturn_card(
    prog: &ExpandedProgram,
    machine: Option<&MachineProfile>,
    setups: &[SetupCard],
) -> MillTurnCard {
    let kinematics_archetype = prog
        .machine
        .get("kinematics")
        .and_then(EvalVal::as_str)
        .map(str::to_string)
        .unwrap_or_else(|| {
            machine
                .map(|m| m.kinematics.archetype.clone())
                .unwrap_or_else(|| "integrex_mill_turn_bc".into())
        });
    let b_limits_deg = eval_deg_range(prog.machine.get("b_limits"))
        .or_else(|| limit_from_arr(machine.and_then(|m| m.kinematics.b_limits_deg)));
    let c_limits_deg = eval_deg_range(prog.machine.get("c_limits"))
        .or_else(|| limit_from_arr(machine.and_then(|m| m.kinematics.c_limits_deg)));
    let clearance_sphere_rad_mm = eval_mm(prog.machine.get("clearance_sphere_rad"))
        .or_else(|| machine.and_then(|m| m.kinematics.clearance_sphere_rad_mm))
        .map(r2);
    let c_axis_clamp_mcode = machine.and_then(|m| {
        m.options
            .c_axis_clamp_mcode
            .clone()
            .or_else(|| m.options.rotary_clamp_mcode.clone())
    });
    let c_axis_unclamp_mcode = machine.and_then(|m| {
        m.options
            .c_axis_unclamp_mcode
            .clone()
            .or_else(|| m.options.rotary_unclamp_mcode.clone())
    });

    let mut b_axis_angles_deg: Vec<f64> = Vec::new();
    let mut handoffs: Vec<SpindleHandoffCard> = Vec::new();
    for s in setups {
        if let Some(ref mt) = s.mill_turn {
            for &ang in &mt.b_axis_angles_deg {
                if !b_axis_angles_deg.iter().any(|x| (*x - ang).abs() < 1e-3) {
                    b_axis_angles_deg.push(ang);
                }
            }
            handoffs.extend(mt.handoffs.clone());
        }
    }
    b_axis_angles_deg.sort_by(|a, b| a.total_cmp(b));

    let mut b_axis_clearance_notes = Vec::new();
    if let Some(ref bl) = b_limits_deg {
        b_axis_clearance_notes.push(format!(
            "B-axis travel envelope [{:.1} deg .. {:.1} deg]; retract to safe index before B indexing.",
            bl.min_deg, bl.max_deg
        ));
    }
    if let Some(cs) = clearance_sphere_rad_mm {
        b_axis_clearance_notes.push(format!(
            "Clearance sphere radius {cs:.1} mm around B-head pivot; verify jaw face & sub-spindle standoff clear head swing."
        ));
    }
    if !b_axis_angles_deg.is_empty() {
        let ang_list: Vec<String> = b_axis_angles_deg.iter().map(|a| format!("B{a:.1}")).collect();
        b_axis_clearance_notes.push(format!("Programmed B-head angles: {}.", ang_list.join(", ")));
    }

    MillTurnCard {
        kinematics_archetype,
        taper: machine
            .map(|m| m.kinematics.taper.clone())
            .unwrap_or_else(|| "CAPTO C6".into()),
        has_sub_spindle: prog
            .machine
            .get("has_sub_spindle")
            .and_then(EvalVal::as_bool)
            .unwrap_or_else(|| machine.is_some_and(|m| m.kinematics.has_sub_spindle)),
        chuck_size_mm: setups
            .iter()
            .find_map(|s| s.mill_turn.as_ref().and_then(|m| m.chuck_size_mm))
            .or_else(|| machine.and_then(|m| m.kinematics.chuck_size_mm))
            .map(r2),
        main_chuck_type: setups
            .first()
            .and_then(|s| s.mill_turn.as_ref().map(|m| m.main_chuck_type.clone())),
        b_limits_deg,
        c_limits_deg,
        clearance_sphere_rad_mm,
        c_axis_clamp_mcode,
        c_axis_unclamp_mcode,
        work_plane_code: machine.and_then(|m| m.options.work_plane_code.clone()),
        rtcp_code: machine.and_then(|m| m.options.rtcp_code.clone()),
        b_axis_angles_deg,
        b_axis_clearance_notes,
        handoffs,
    }
}

/// Generate a complete [`PreFlightSetupCard`] for any compiled ClearNC program.
pub fn generate_setup_card(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    controller: &str,
    tooling_map: Option<&ToolingMap>,
    estimated_cycle_seconds: f64,
    mill3_post: &Mill3PostOptions,
) -> PreFlightSetupCard {
    let slot_map = plan.resolve_tool_slot_map(tooling_map);
    let machine_label = resolve_machine_with_custom(controller)
        .map(|m| m.header_label())
        .unwrap_or_else(|| controller.to_ascii_uppercase());
    let machine = resolve_machine_profile(controller, &prog.flavor);

    let total_tool_changes: usize = plan
        .setups
        .iter()
        .map(|s| s.moves.iter().filter(|m| m.kind == "tool_change").count())
        .sum();

    let stock = build_stock_summary(prog);
    let setups: Vec<SetupCard> = prog
        .setups
        .iter()
        .map(|s| build_setup_card(prog, s, plan, mill3_post, machine.as_ref(), &stock))
        .collect();
    let tools = build_tool_crib(prog, plan, &slot_map);
    let inspection_checkpoints = build_inspection_checkpoints(prog);

    let lathe = if prog.flavor == "lathe" {
        Some(build_lathe_machine_card(prog, plan, machine.as_ref(), &stock))
    } else {
        None
    };
    let mill_5axis = if prog.flavor == "mill_5axis" {
        Some(build_mill5_card(prog, machine.as_ref(), &setups, &tools))
    } else {
        None
    };
    let mill_turn = if prog.flavor == "mill_turn" {
        Some(build_millturn_card(prog, machine.as_ref(), &setups))
    } else {
        None
    };

    PreFlightSetupCard {
        program_name: prog.name.clone(),
        flavor: prog.flavor.clone(),
        material: prog.material.clone(),
        hardness_hb: prog.hardness_hb,
        controller: controller.to_string(),
        machine_label,
        estimated_cycle_seconds: r1(estimated_cycle_seconds),
        estimated_cycle_display: format_duration_display(estimated_cycle_seconds),
        total_tool_changes,
        setup_count: setups.len(),
        prove_mode: mill3_post.prove_mode,
        safe_restart_blocks: mill3_post.safe_restart_blocks || mill3_post.prove_mode,
        stock,
        setups,
        tools,
        inspection_checkpoints,
        lathe,
        mill_5axis,
        mill_turn,
    }
}

impl PreFlightSetupCard {
    /// Render this setup card as crisp, shop-floor-ready GitHub-Flavored Markdown.
    pub fn render_markdown(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "# Pre-Flight Setup Card: {}", self.program_name);
        let _ = writeln!(out);

        let mat_str = match self.hardness_hb {
            Some(hb) => format!("{} ({hb:.0} HB)", self.material),
            None => self.material.clone(),
        };
        let _ = writeln!(out, "## Program Metadata");
        let _ = writeln!(out, "| Field | Value |");
        let _ = writeln!(out, "|---|---|");
        let _ = writeln!(out, "| Program | `{}` |", self.program_name);
        let _ = writeln!(out, "| Flavor | `{}` |", self.flavor);
        let _ = writeln!(out, "| Material | {} |", mat_str);
        let _ = writeln!(out, "| Controller / Machine | {} (`{}`) |", self.machine_label, self.controller);
        let _ = writeln!(out, "| Raw Stock | {} |", self.stock.summary);
        let _ = writeln!(out, "| Setups | {} |", self.setup_count);
        let _ = writeln!(out, "| Total Tool Changes | {} |", self.total_tool_changes);
        let _ = writeln!(
            out,
            "| Estimated Cycle Time | {} ({:.1} s) |",
            self.estimated_cycle_display, self.estimated_cycle_seconds
        );
        if self.prove_mode || self.safe_restart_blocks {
            let mode_str = if self.prove_mode {
                "First-Article Proving (`--prove`, M01 + N-block Safe-Restart + DTG checks)"
            } else {
                "N-Block Safe-Restart (`--safe-restart`)"
            };
            let _ = writeln!(out, "| Post Mode | {mode_str} |");
        }
        let _ = writeln!(out);

        // Flavor-specific Pre-Flight Machine & Kinematics Overview
        if let Some(ref lc) = self.lathe {
            let _ = writeln!(out, "## Lathe Pre-Flight Checklist & Machine Setup");
            let _ = writeln!(out, "| Parameter | Value |");
            let _ = writeln!(out, "|---|---|");
            let _ = writeln!(out, "| Turret Position / Taper | `{}` (`{}`) |", lc.turret_position, lc.turret_taper);
            let _ = writeln!(out, "| Headstock / Tool Mounting | `{}` / `{}` |", lc.headstock_side, lc.default_tool_mounting);
            let _ = writeln!(out, "| Axis Travel (X / Z) | {:.1} mm / {:.1} mm |", lc.x_travel_mm, lc.z_travel_mm);
            let _ = writeln!(out, "| Machine Max Spindle | {} RPM |", lc.machine_max_spindle_rpm);
            if let Some(cs) = lc.chuck_size_mm {
                let _ = writeln!(out, "| Chuck Size | {:.1} mm |", cs);
            }
            if let Some(so) = lc.bar_stickout_mm {
                let _ = writeln!(out, "| Bar Stickout | {:.1} mm |", so);
            }
            let ts_used = if lc.tailstock.used_in_program { "Active in program" } else { "Not used in program" };
            let _ = writeln!(out, "| Tailstock Mode | `{}` ({}) |", lc.tailstock.mode, ts_used);
            if let (Some(ref eng), Some(ref ret)) = (lc.tailstock.engage_code.as_ref(), lc.tailstock.retract_code.as_ref()) {
                let dwell = lc.tailstock.dwell_sec.map(|d| format!(" (dwell {d:.1}s)")).unwrap_or_default();
                let _ = writeln!(out, "| Tailstock Engage / Retract | `{eng}` / `{ret}`{dwell} |");
            }
            if let Some(cz) = lc.tailstock.center_z_mm {
                let _ = writeln!(out, "| Tailstock Live-Center Z | `{cz:.2} mm` |");
            }
            let _ = writeln!(out);
        }

        if let Some(ref m5) = self.mill_5axis {
            let _ = writeln!(out, "## 5-Axis Kinematics, Limits & RTCP Pre-Flight Checklist");
            let _ = writeln!(out, "| Parameter | Value |");
            let _ = writeln!(out, "|---|---|");
            let _ = writeln!(out, "| Kinematics Archetype | `{}` |", m5.kinematics_archetype);
            let _ = writeln!(out, "| Linear Travel (X / Y / Z) | {:.1} / {:.1} / {:.1} mm |", m5.x_travel_mm, m5.y_travel_mm, m5.z_travel_mm);
            if let Some(ref al) = m5.a_limits_deg {
                let _ = writeln!(out, "| Trunnion / Head A Limits | `{:.1}° .. {:.1}°` |", al.min_deg, al.max_deg);
            }
            if let Some(ref bl) = m5.b_limits_deg {
                let _ = writeln!(out, "| Trunnion / Head B Limits | `{:.1}° .. {:.1}°` |", bl.min_deg, bl.max_deg);
            }
            if let Some(ref cl) = m5.c_limits_deg {
                let _ = writeln!(out, "| Rotary Table C Limits | `{:.1}° .. {:.1}°` |", cl.min_deg, cl.max_deg);
            }
            if let Some(cs) = m5.clearance_sphere_rad_mm {
                let _ = writeln!(out, "| Clearance Sphere Radius | `{cs:.1} mm` |");
            }
            if let Some(ms) = m5.max_tool_stickout_mm {
                let _ = writeln!(out, "| Max Required Tool Stickout | `{ms:.1} mm` |");
            }
            if let Some(mg) = m5.max_tool_gauge_len_mm {
                let _ = writeln!(out, "| Max Declared Gauge Length | `{mg:.1} mm` |");
            }
            let rtcp_str = m5.rtcp_code.as_deref().unwrap_or("-");
            let wp_str = m5.work_plane_code.as_deref().unwrap_or("-");
            let _ = writeln!(out, "| RTCP / Work Plane Codes | `{rtcp_str}` / `{wp_str}` |");
            let clamp_str = match (m5.rotary_unclamp_mcode.as_deref(), m5.rotary_clamp_mcode.as_deref()) {
                (Some(u), Some(c)) => format!("Unclamp `{u}` / Clamp `{c}`"),
                _ => "-".into(),
            };
            let c_clamp_str = match (m5.c_axis_unclamp_mcode.as_deref(), m5.c_axis_clamp_mcode.as_deref()) {
                (Some(u), Some(c)) => format!(" (C-Axis: `{u}` / `{c}`)"),
                _ => String::new(),
            };
            let _ = writeln!(out, "| Rotary Clamp Codes | {clamp_str}{c_clamp_str} |");
            let _ = writeln!(
                out,
                "| 5-Axis Modes Active | Indexed 3+2: `{}` \\| Simultaneous RTCP: `{}` |",
                if m5.uses_indexed_planes { "yes" } else { "no" },
                if m5.uses_simultaneous_rtcp { "yes" } else { "no" }
            );
            if !m5.rtcp_checklist.is_empty() {
                let _ = writeln!(out);
                let _ = writeln!(out, "**RTCP / TCPM Operator Checklist:**");
                for item in &m5.rtcp_checklist {
                    let _ = writeln!(out, "- [ ] {item}");
                }
            }
            let _ = writeln!(out);
        }

        if let Some(ref mt) = self.mill_turn {
            let _ = writeln!(out, "## Mill-Turn Kinematics, C-Axis, B-Axis & Sub-Spindle Setup");
            let _ = writeln!(out, "| Parameter | Value |");
            let _ = writeln!(out, "|---|---|");
            let _ = writeln!(out, "| Kinematics / Spindle Taper | `{}` (`{}`) |", mt.kinematics_archetype, mt.taper);
            let chuck_str = match (mt.main_chuck_type.as_deref(), mt.chuck_size_mm) {
                (Some(ct), Some(sz)) => format!("`{ct}` ({sz:.1} mm)"),
                (Some(ct), None) => format!("`{ct}` (verify jaw bore for stock)"),
                (None, Some(sz)) => format!("{sz:.1} mm"),
                (None, None) => "-".into(),
            };
            let _ = writeln!(out, "| Main Chuck / Size | {chuck_str} |");
            let _ = writeln!(out, "| Sub-Spindle Available | `{}` |", if mt.has_sub_spindle { "yes" } else { "no" });
            if let Some(ref bl) = mt.b_limits_deg {
                let _ = writeln!(out, "| B-Axis Head Limits | `{:.1}° .. {:.1}°` |", bl.min_deg, bl.max_deg);
            }
            if let Some(ref cl) = mt.c_limits_deg {
                let _ = writeln!(out, "| C-Axis Limits | `{:.1}° .. {:.1}°` |", cl.min_deg, cl.max_deg);
            }
            if let Some(cs) = mt.clearance_sphere_rad_mm {
                let _ = writeln!(out, "| B-Axis Clearance Sphere | `{cs:.1} mm` |");
            }
            let c_brake = match (mt.c_axis_unclamp_mcode.as_deref(), mt.c_axis_clamp_mcode.as_deref()) {
                (Some(u), Some(c)) => format!("Unclamp `{u}` / Clamp `{c}`"),
                _ => "-".into(),
            };
            let _ = writeln!(out, "| C-Axis Brake / Clamp M-Codes | {c_brake} |");
            let _ = writeln!(
                out,
                "| Tilted Work Plane / RTCP | `{}` / `{}` |",
                mt.work_plane_code.as_deref().unwrap_or("-"),
                mt.rtcp_code.as_deref().unwrap_or("-")
            );
            if !mt.b_axis_clearance_notes.is_empty() {
                let _ = writeln!(out);
                let _ = writeln!(out, "**B-Axis Head Clearances:**");
                for note in &mt.b_axis_clearance_notes {
                    let _ = writeln!(out, "- {note}");
                }
            }
            if !mt.handoffs.is_empty() {
                let _ = writeln!(out);
                let _ = writeln!(out, "**Main / Sub-Spindle Handoff (`part_transfer`):**");
                let _ = writeln!(out, "| Part-Off Tool | Part-Off Z (mm) | Sub Grip Len (mm) | Sync RPM | Sub Offset | C-Phase Sync | Seat Mode |");
                let _ = writeln!(out, "|---|---:|---:|---:|---|---|---|");
                for h in &mt.handoffs {
                    let _ = writeln!(
                        out,
                        "| `{}` | {:.2} | {:.1} | {:.0} | `{}` | `{}` ({}) | `{}` |",
                        h.part_off_tool,
                        h.part_off_z_mm,
                        h.sub_grip_len_mm,
                        h.sync_rpm,
                        h.sub_work_offset,
                        if h.c_phase_sync { "ON" } else { "OFF" },
                        h.c_phase_sync_policy,
                        h.seat_mode
                    );
                }
            }
            let _ = writeln!(out);
        }

        // Tool Crib & Minimum Stickout Table
        if self.flavor == "lathe" {
            let _ = writeln!(out, "## Turret Tool Crib (Station List)");
            if self.tools.is_empty() {
                let _ = writeln!(out, "_No tools declared._");
            } else {
                let _ = writeln!(
                    out,
                    "| T# / Offset | Tool Name | Type | Insert / Dia | Hand / Nose R | Reach / Min Bore | Max RPM / CSS | Max Feed | Deepest Z (mm) |"
                );
                let _ = writeln!(out, "|---|---|---|---|---|---|---|---:|---:|");
                for t in &self.tools {
                    let t_code = format!("T{:02}{:02}", t.tool_number, t.h_offset);
                    let ins_dia = match (t.insert.as_deref(), t.diameter_mm) {
                        (Some(ins), _) => format!("`{ins}`"),
                        (None, Some(d)) => format!("Ø{d:.2} mm"),
                        (None, None) => t.width_mm.map(|w| format!("W{w:.1} mm")).unwrap_or_else(|| "-".into()),
                    };
                    let hand_r = match (t.hand.as_deref(), t.nose_radius_mm) {
                        (Some(h), Some(r)) => format!("{h} / R{r:.2}"),
                        (Some(h), None) => h.to_string(),
                        (None, Some(r)) => format!("R{r:.2}"),
                        (None, None) => "-".into(),
                    };
                    let reach_bore = match (t.declared_reach_mm, t.min_bore_mm) {
                        (Some(r), Some(b)) => format!("reach {r:.1} / min Ø{b:.1}"),
                        (Some(r), None) => format!("reach {r:.1} mm"),
                        (None, Some(b)) => format!("min Ø{b:.1} mm"),
                        (None, None) => t
                            .min_required_stickout_mm
                            .map(|s| format!("min {s:.1} mm"))
                            .unwrap_or_else(|| "-".into()),
                    };
                    let spd = match (t.max_rpm, t.max_css_m_min) {
                        (Some(r), Some(c)) => format!("{r:.0} rpm / {c:.0} m/min"),
                        (Some(r), None) => format!("{r:.0} rpm"),
                        (None, Some(c)) => format!("{c:.0} m/min"),
                        (None, None) => "-".into(),
                    };
                    let feed = match (t.max_feed_mm_rev, t.max_feed_mm_min) {
                        (Some(fr), _) => format!("{fr:.3} mm/rev"),
                        (None, Some(fm)) => format!("{fm:.1} mm/min"),
                        (None, None) => "-".into(),
                    };
                    let dz = t.deepest_z_min_mm.map(|v| format!("{v:.3}")).unwrap_or_else(|| "-".into());
                    let _ = writeln!(
                        out,
                        "| `T{:02}` (`{t_code}`) | `{}` | {} | {} | {} | {} | {} | {} | {} |",
                        t.tool_number, t.name, t.tool_type, ins_dia, hand_r, reach_bore, spd, feed, dz
                    );
                }
            }
        } else if self.flavor == "mill_turn" {
            let _ = writeln!(out, "## Turret & Live-Tool Crib");
            if self.tools.is_empty() {
                let _ = writeln!(out, "_No tools declared._");
            } else {
                let _ = writeln!(
                    out,
                    "| T# | Mode | Spindle | Tool Name | Type | Insert / Dia | Min Stickout / Reach | Max RPM / CSS | Max Feed |"
                );
                let _ = writeln!(out, "|---|---|---|---|---|---|---:|---|---|");
                for t in &self.tools {
                    let mode = t.tool_mode.as_deref().unwrap_or("-");
                    let sp = match (t.spindle_side.as_deref(), t.sub_spindle_offset) {
                        (Some(s), Some(so)) => format!("{s} (off {so:02})"),
                        (Some(s), None) => s.to_string(),
                        (None, Some(so)) => format!("main+sub (off {so:02})"),
                        (None, None) => "-".into(),
                    };
                    let ins_dia = match (t.insert.as_deref(), t.diameter_mm) {
                        (Some(ins), _) => format!("`{ins}`"),
                        (None, Some(d)) => format!("Ø{d:.2} mm"),
                        (None, None) => t.width_mm.map(|w| format!("W{w:.1} mm")).unwrap_or_else(|| "-".into()),
                    };
                    let stick = t
                        .min_required_stickout_mm
                        .or(t.declared_reach_mm)
                        .map(|v| format!("{v:.1} mm"))
                        .unwrap_or_else(|| "-".into());
                    let spd = match (t.max_rpm, t.max_css_m_min) {
                        (Some(r), Some(c)) => format!("{r:.0} rpm / {c:.0} m/min"),
                        (Some(r), None) => format!("{r:.0} rpm"),
                        (None, Some(c)) => format!("{c:.0} m/min"),
                        (None, None) => "-".into(),
                    };
                    let feed = match (t.max_feed_mm_rev, t.max_feed_mm_min) {
                        (Some(fr), Some(fm)) => format!("{fr:.3} mm/rev / {fm:.0} mm/min"),
                        (Some(fr), None) => format!("{fr:.3} mm/rev"),
                        (None, Some(fm)) => format!("{fm:.1} mm/min"),
                        (None, None) => "-".into(),
                    };
                    let _ = writeln!(
                        out,
                        "| `T{:02}` | `{mode}` | {sp} | `{}` | {} | {} | **{}** | {} | {} |",
                        t.tool_number, t.name, t.tool_type, ins_dia, stick, spd, feed
                    );
                }
            }
        } else {
            let _ = writeln!(out, "## Tool Crib & Minimum Stickout");
            if self.tools.is_empty() {
                let _ = writeln!(out, "_No tools declared._");
            } else {
                let _ = writeln!(
                    out,
                    "| T# | H/D | Tool Name | Type | Dia (mm) | Flute Len (mm) | Min Stickout (mm) | Deepest Z (mm) | Max RPM | Max Feed (mm/min) |"
                );
                let _ = writeln!(out, "|---|---|---|---|---:|---:|---:|---:|---:|---:|");
                for t in &self.tools {
                    let dia = t.diameter_mm.map(|v| format!("{v:.2}")).unwrap_or_else(|| "-".into());
                    let fl = t.flute_length_mm.map(|v| format!("{v:.1}")).unwrap_or_else(|| "-".into());
                    let st = t.min_required_stickout_mm.map(|v| format!("{v:.1}")).unwrap_or_else(|| "-".into());
                    let dz = t.deepest_z_min_mm.map(|v| format!("{v:.3}")).unwrap_or_else(|| "-".into());
                    let rpm = t.max_rpm.map(|v| format!("{v:.0}")).unwrap_or_else(|| "-".into());
                    let feed = t.max_feed_mm_min.map(|v| format!("{v:.1}")).unwrap_or_else(|| "-".into());
                    let _ = writeln!(
                        out,
                        "| `T{:02}` | `H{:02}/D{:02}` | `{}` | {} | {} | {} | **{}** | {} | {} | {} |",
                        t.tool_number,
                        t.h_offset,
                        t.d_offset,
                        t.name,
                        t.tool_type,
                        dia,
                        fl,
                        st,
                        dz,
                        rpm,
                        feed
                    );
                }
            }
        }
        let _ = writeln!(out);

        // Per-Setup Workholding, Datum, Stages, Parallels, and M00 Swaps
        let _ = writeln!(out, "## Setups, Datum Pickup & Workholding Layout");
        for su in &self.setups {
            let _ = writeln!(
                out,
                "### Setup {}: {} (`{}` / `{}`)",
                su.setup_index, su.title, su.orientation, su.datum.work_offset
            );
            let mut meta_bits = vec![format!("Workholding: `{}`", su.workholding_type)];
            if let Some(fs) = su.from_setup {
                meta_bits.push(format!("From Setup {fs}"));
            }
            if let Some(ref fl) = su.flip {
                meta_bits.push(format!("Flip: `{fl}`"));
            }
            if let Some(rz) = su.retract_z_mm {
                meta_bits.push(format!("Retract Z: `{rz:.1} mm`"));
            }
            if let Some(cz) = su.clearance_z_mm {
                meta_bits.push(format!("Clearance Z: `{cz:.1} mm`"));
            }
            if let Some(pz) = su.parallels_top_z_mm {
                meta_bits.push(format!("Parallels Top Z: `{pz:.2} mm`"));
            }
            let _ = writeln!(out, "- {}", meta_bits.join(" | "));
            if !su.datum.work_offsets.is_empty() {
                let _ = writeln!(out, "- Multi-Vise Offsets: `{}`", su.datum.work_offsets.join(", "));
            }
            if let Some(vm) = su.datum.visual_margin_mm {
                let _ = writeln!(
                    out,
                    "- Datum Pickup Mode: `rough_visual` (visual margin: `+/-{vm:.1} mm`)"
                );
            }
            let _ = writeln!(out, "- **Datum Pickup Instructions:**");
            for instr in &su.datum.instructions {
                let _ = writeln!(out, "  - {instr}");
            }

            if !su.parallels.is_empty() {
                let _ = writeln!(out, "- **Parallels / Under-Supports:**");
                let _ = writeln!(out, "  | Name | X Span (mm) | Y Span (mm) | Z Top (mm) | Z Bottom (mm) |");
                let _ = writeln!(out, "  |---|---|---|---|---|");
                for p in &su.parallels {
                    let _ = writeln!(
                        out,
                        "  | `{}` | {:.1}..{:.1} | {:.1}..{:.1} | {:.2} | {:.2} |",
                        p.name, p.x_min_mm, p.x_max_mm, p.y_min_mm, p.y_max_mm, p.z_top_mm, p.z_bottom_mm
                    );
                }
            }

            if !su.stages.is_empty() {
                for st in &su.stages {
                    let _ = writeln!(
                        out,
                        "- **Stage {}: {}** ({} clamp(s), max clamp Z-top = `{:.1} mm`)",
                        st.stage_index,
                        st.stage_name,
                        st.clamps.len(),
                        st.max_clamp_z_top_mm
                    );
                    let has_studs = st.clamps.iter().any(|c| c.stud_z_top_mm.is_some());
                    if has_studs {
                        let _ = writeln!(
                            out,
                            "  | Clamp | Edge | Center (X, Y) mm | Size (X x Y) mm | Bite (mm) | Overhang (mm) | Z-Top (mm) | Stud Z-Top (mm) |"
                        );
                        let _ = writeln!(out, "  |---|---|---|---:|---:|---:|---:|---:|");
                    } else {
                        let _ = writeln!(
                            out,
                            "  | Clamp | Edge | Center (X, Y) mm | Size (X x Y) mm | Bite (mm) | Overhang (mm) | Z-Top (mm) |"
                        );
                        let _ = writeln!(out, "  |---|---|---|---:|---:|---:|---:|");
                    }
                    for c in &st.clamps {
                        if has_studs {
                            let stud_cell = c
                                .stud_z_top_mm
                                .map(|sz| format!("{sz:.1}"))
                                .unwrap_or_else(|| "-".into());
                            let _ = writeln!(
                                out,
                                "  | `{}` | {} | ({:.1}, {:.1}) | {:.1} x {:.1} | {:.1} | {:.1} | {:.1} | {} |",
                                c.name,
                                c.edge,
                                c.center_x_mm,
                                c.center_y_mm,
                                c.size_x_mm,
                                c.size_y_mm,
                                c.bite_mm,
                                c.overhang_mm,
                                c.z_top_mm,
                                stud_cell
                            );
                        } else {
                            let _ = writeln!(
                                out,
                                "  | `{}` | {} | ({:.1}, {:.1}) | {:.1} x {:.1} | {:.1} | {:.1} | {:.1} |",
                                c.name,
                                c.edge,
                                c.center_x_mm,
                                c.center_y_mm,
                                c.size_x_mm,
                                c.size_y_mm,
                                c.bite_mm,
                                c.overhang_mm,
                                c.z_top_mm
                            );
                        }
                    }
                }
            }

            if let Some(ref ls) = su.lathe {
                let mut lbits = vec![format!("Chuck: `{}`", ls.chuck_type)];
                if let Some(gd) = ls.grip_depth_mm {
                    lbits.push(format!("Jaw Grip Depth: `{gd:.1} mm`"));
                }
                if let Some(jfz) = ls.jaw_face_z_mm {
                    lbits.push(format!("Jaw Face Z: `{jfz:.1} mm`"));
                }
                if let Some(jm) = ls.jaw_margin_mm {
                    lbits.push(format!("Jaw Margin: `{jm:.1} mm`"));
                }
                if let Some(so) = ls.bar_stickout_mm {
                    lbits.push(format!("Bar Stickout: `{so:.1} mm`"));
                }
                let _ = writeln!(out, "- **Lathe Workholding:** {}", lbits.join(" | "));
                let _ = writeln!(
                    out,
                    "- **Safe Index / Spindle Clamp:** Safe Index `(X Ø{:.1} mm, Z {:.1} mm)` | Spindle Limit: `G50 S{:.0}` | Work Offset: `{}` (`Z0 = {}`)",
                    ls.safe_index_dia_mm,
                    ls.safe_index_z_mm,
                    ls.g50_max_spindle_rpm,
                    ls.work_offset,
                    ls.z_zero_face
                );
                if let Some(gs) = ls.g52_z_shift_mm {
                    let _ = writeln!(out, "- **Op 2 Work Shift:** `G52 Z{gs:.3}` mm");
                }
                if !ls.tailstock_actions.is_empty() {
                    let cz = ls
                        .tailstock_center_z_mm
                        .map(|z| format!(" (center Z={z:.1} mm)"))
                        .unwrap_or_default();
                    let _ = writeln!(
                        out,
                        "- **Tailstock Sequence:** `{}`{cz}",
                        ls.tailstock_actions.join(" -> ")
                    );
                }
            }

            if let Some(ref m5s) = su.mill_5axis {
                let _ = writeln!(out, "- **Riser / Fixture vs Table Clearance:** {}", m5s.table_clearance_summary);
                if let Some(cs) = m5s.clearance_sphere_rad_mm {
                    let _ = writeln!(
                        out,
                        "- **5-Axis Envelope:** Clearance Sphere Radius `{cs:.1} mm` | Simultaneous RTCP: `{}`",
                        if m5s.uses_simultaneous_rtcp { "yes" } else { "no" }
                    );
                }
                if !m5s.work_planes.is_empty() {
                    let _ = writeln!(out, "- **Indexed 3+2 Work Planes:**");
                    let _ = writeln!(out, "  | Work Plane | Tilt A (deg) | Tilt B (deg) | Rotate C (deg) |");
                    let _ = writeln!(out, "  |---|---:|---:|---:|");
                    for wp in &m5s.work_planes {
                        let _ = writeln!(
                            out,
                            "  | `{}` | {:.2} | {:.2} | {:.2} |",
                            wp.name, wp.tilt_a_deg, wp.tilt_b_deg, wp.rotate_c_deg
                        );
                    }
                }
            }

            if let Some(ref mts) = su.mill_turn {
                let mut mbits = vec![format!("Main Chuck: `{}`", mts.main_chuck_type)];
                if let Some(cs) = mts.chuck_size_mm {
                    mbits.push(format!("Size: `{cs:.1} mm`"));
                }
                if let Some(gd) = mts.grip_depth_mm {
                    mbits.push(format!("Grip Depth: `{gd:.1} mm`"));
                }
                if let Some(jfz) = mts.jaw_face_z_mm {
                    mbits.push(format!("Main Jaw Face Z: `{jfz:.1} mm`"));
                }
                if let Some(so) = mts.bar_stickout_mm {
                    mbits.push(format!("Bar Stickout: `{so:.1} mm`"));
                }
                let _ = writeln!(out, "- **Mill-Turn Workholding:** {}", mbits.join(" | "));
                let sub_str = match (mts.sub_spindle_enabled, mts.sub_jaw_face_z_mm) {
                    (true, Some(sj)) => format!("Enabled (`sub_jaw_face_z = {sj:.1} mm`)"),
                    (true, None) => "Enabled".into(),
                    (false, _) => "Disabled".into(),
                };
                let _ = writeln!(
                    out,
                    "- **Sub-Spindle / Safe Index / G50:** Sub-Spindle: {sub_str} | Safe Index `(X Ø{:.1} mm, Z {:.1} mm)` | Spindle Limit: `G50 S{:.0}`",
                    mts.safe_index_dia_mm, mts.safe_index_z_mm, mts.g50_max_spindle_rpm
                );
                if !mts.b_axis_angles_deg.is_empty() {
                    let b_list: Vec<String> = mts.b_axis_angles_deg.iter().map(|a| format!("B{a:.1}°")).collect();
                    let _ = writeln!(out, "- **Programmed B-Axis Angles:** {}", b_list.join(", "));
                }
            }

            if !su.swap_checkpoints.is_empty() {
                let _ = writeln!(out, "- **M00 Stage Swap / Reclamp Checkpoints:**");
                for cp in &su.swap_checkpoints {
                    let _ = writeln!(out, "  - **M00 `{}`** — {}", cp.step_title, cp.reason);
                    if !cp.install_clamps.is_empty() {
                        let _ = writeln!(out, "    - Install FIRST: `{}`", cp.install_clamps.join("`, `"));
                    }
                    if !cp.release_clamps.is_empty() {
                        let _ = writeln!(out, "    - Remove AFTER: `{}`", cp.release_clamps.join("`, `"));
                    }
                }
            }
            let _ = writeln!(out);
        }

        // Inspection Checkpoints
        let _ = writeln!(out, "## Mid-Stage & First-Article Caliper Inspection Checkpoints");
        if self.inspection_checkpoints.is_empty() {
            let _ = writeln!(out, "_No dimensional inspection checkpoints extracted._");
        } else {
            let _ = writeln!(out, "| Setup | Stage | Category | Feature | Nominal | Verification Note |");
            let _ = writeln!(out, "|---|---|---|---|---|---|");
            for ic in &self.inspection_checkpoints {
                let st_lbl = ic.stage.as_deref().unwrap_or("-");
                let _ = writeln!(
                    out,
                    "| Setup {} | {} | `{}` | {} | **{}** | {} |",
                    ic.setup_index, st_lbl, ic.category, ic.feature, ic.nominal_mm, ic.note
                );
            }
        }

        out
    }

    /// Render this setup card as clean plain text for terminal or shop-floor printout.
    pub fn render_plain_text(&self) -> String {
        let mut out = String::new();
        let _ = writeln!(out, "======================================================================");
        let _ = writeln!(out, "CLEARNC PRE-FLIGHT SETUP CARD: {}", self.program_name);
        let _ = writeln!(out, "======================================================================");
        let mat_str = match self.hardness_hb {
            Some(hb) => format!("{} ({hb:.0} HB)", self.material),
            None => self.material.clone(),
        };
        let _ = writeln!(out, "Flavor     : {}", self.flavor);
        let _ = writeln!(out, "Material   : {mat_str}");
        let _ = writeln!(out, "Controller : {} ({})", self.machine_label, self.controller);
        let _ = writeln!(out, "Raw Stock  : {}", self.stock.summary);
        let _ = writeln!(
            out,
            "Cycle Est. : {} ({:.1} s) | Setups: {} | Tool Changes: {}",
            self.estimated_cycle_display,
            self.estimated_cycle_seconds,
            self.setup_count,
            self.total_tool_changes
        );
        let _ = writeln!(out);

        if let Some(ref lc) = self.lathe {
            let _ = writeln!(out, "--- LATHE PRE-FLIGHT CHECKLIST & MACHINE SETUP ---");
            let _ = writeln!(
                out,
                "  Turret     : {} ({}) | Headstock: {} | Mounting: {}",
                lc.turret_position, lc.turret_taper, lc.headstock_side, lc.default_tool_mounting
            );
            let _ = writeln!(
                out,
                "  Travels    : X {:.1} mm / Z {:.1} mm | Machine Max RPM: {}",
                lc.x_travel_mm, lc.z_travel_mm, lc.machine_max_spindle_rpm
            );
            if let Some(so) = lc.bar_stickout_mm {
                let _ = writeln!(out, "  Stickout   : {:.1} mm", so);
            }
            if let Some(cs) = lc.chuck_size_mm {
                let _ = writeln!(out, "  Chuck Size : {:.1} mm", cs);
            }
            let _ = writeln!(
                out,
                "  Tailstock  : {} (used={}, engage={}, retract={})",
                lc.tailstock.mode,
                lc.tailstock.used_in_program,
                lc.tailstock.engage_code.as_deref().unwrap_or("-"),
                lc.tailstock.retract_code.as_deref().unwrap_or("-")
            );
            let _ = writeln!(out);
        }

        if let Some(ref m5) = self.mill_5axis {
            let _ = writeln!(out, "--- 5-AXIS KINEMATICS, LIMITS & RTCP CHECKLIST ---");
            let _ = writeln!(
                out,
                "  Archetype  : {} | XYZ Travels: {:.1} / {:.1} / {:.1} mm",
                m5.kinematics_archetype, m5.x_travel_mm, m5.y_travel_mm, m5.z_travel_mm
            );
            if let Some(ref al) = m5.a_limits_deg {
                let _ = writeln!(out, "  A Limits   : {:.1} .. {:.1} deg", al.min_deg, al.max_deg);
            }
            if let Some(ref bl) = m5.b_limits_deg {
                let _ = writeln!(out, "  B Limits   : {:.1} .. {:.1} deg", bl.min_deg, bl.max_deg);
            }
            if let Some(ref cl) = m5.c_limits_deg {
                let _ = writeln!(out, "  C Limits   : {:.1} .. {:.1} deg", cl.min_deg, cl.max_deg);
            }
            let _ = writeln!(
                out,
                "  RTCP/Plane : {} / {} | Rotary Clamp: {}/{}",
                m5.rtcp_code.as_deref().unwrap_or("-"),
                m5.work_plane_code.as_deref().unwrap_or("-"),
                m5.rotary_unclamp_mcode.as_deref().unwrap_or("-"),
                m5.rotary_clamp_mcode.as_deref().unwrap_or("-")
            );
            if let Some(cs) = m5.clearance_sphere_rad_mm {
                let _ = writeln!(out, "  Clr Sphere : {:.1} mm", cs);
            }
            for item in &m5.rtcp_checklist {
                let _ = writeln!(out, "  [ ] {item}");
            }
            let _ = writeln!(out);
        }

        if let Some(ref mt) = self.mill_turn {
            let _ = writeln!(out, "--- MILL-TURN KINEMATICS, C-AXIS, B-AXIS & SUB-SPINDLE ---");
            let _ = writeln!(
                out,
                "  Archetype  : {} ({}) | Sub-Spindle: {}",
                mt.kinematics_archetype,
                mt.taper,
                if mt.has_sub_spindle { "yes" } else { "no" }
            );
            let _ = writeln!(
                out,
                "  Chuck      : {} | Size: {}",
                mt.main_chuck_type.as_deref().unwrap_or("-"),
                mt.chuck_size_mm.map(|s| format!("{s:.1} mm")).unwrap_or_else(|| "not specified".into())
            );
            if let Some(ref bl) = mt.b_limits_deg {
                let _ = writeln!(out, "  B Limits   : {:.1} .. {:.1} deg", bl.min_deg, bl.max_deg);
            }
            if let Some(ref cl) = mt.c_limits_deg {
                let _ = writeln!(out, "  C Limits   : {:.1} .. {:.1} deg", cl.min_deg, cl.max_deg);
            }
            let _ = writeln!(
                out,
                "  C-Brake    : unclamp={} / clamp={} | Plane/RTCP: {}/{}",
                mt.c_axis_unclamp_mcode.as_deref().unwrap_or("-"),
                mt.c_axis_clamp_mcode.as_deref().unwrap_or("-"),
                mt.work_plane_code.as_deref().unwrap_or("-"),
                mt.rtcp_code.as_deref().unwrap_or("-")
            );
            for note in &mt.b_axis_clearance_notes {
                let _ = writeln!(out, "  B-Clearance: {note}");
            }
            for h in &mt.handoffs {
                let _ = writeln!(
                    out,
                    "  Handoff    : tool={} Z={:.2}mm sub_grip={:.1}mm sync={}rpm -> {} (C-phase={} / {})",
                    h.part_off_tool,
                    h.part_off_z_mm,
                    h.sub_grip_len_mm,
                    h.sync_rpm,
                    h.sub_work_offset,
                    h.c_phase_sync,
                    h.seat_mode
                );
            }
            let _ = writeln!(out);
        }

        if self.flavor == "lathe" {
            let _ = writeln!(out, "--- TURRET TOOL CRIB (STATION LIST) ---");
            for t in &self.tools {
                let ins_dia = t
                    .insert
                    .clone()
                    .or_else(|| t.diameter_mm.map(|v| format!("D{v:.2}")))
                    .unwrap_or_else(|| "-".into());
                let spd = match (t.max_rpm, t.max_css_m_min) {
                    (Some(r), Some(c)) => format!("{r:.0}rpm/{c:.0}m/min"),
                    (Some(r), None) => format!("{r:.0}rpm"),
                    (None, Some(c)) => format!("{c:.0}m/min"),
                    (None, None) => "-".into(),
                };
                let feed = match (t.max_feed_mm_rev, t.max_feed_mm_min) {
                    (Some(fr), _) => format!("{fr:.3}mm/rev"),
                    (None, Some(fm)) => format!("{fm:.0}mm/min"),
                    (None, None) => "-".into(),
                };
                let dz = t.deepest_z_min_mm.map(|v| format!("Zmin={v:.3}mm")).unwrap_or_else(|| "Zmin=-".into());
                let _ = writeln!(
                    out,
                    "  T{:02}{:02} {:<12} {:<13} {:<12} {} {} {}",
                    t.tool_number, t.h_offset, t.name, t.tool_type, ins_dia, dz, spd, feed
                );
            }
        } else if self.flavor == "mill_turn" {
            let _ = writeln!(out, "--- TURRET & LIVE-TOOL CRIB ---");
            for t in &self.tools {
                let mode = t.tool_mode.as_deref().unwrap_or("-");
                let sp = t.spindle_side.as_deref().unwrap_or("-");
                let ins_dia = t
                    .insert
                    .clone()
                    .or_else(|| t.diameter_mm.map(|v| format!("D{v:.2}")))
                    .unwrap_or_else(|| "-".into());
                let spd = match (t.max_rpm, t.max_css_m_min) {
                    (Some(r), Some(c)) => format!("{r:.0}rpm/{c:.0}m/min"),
                    (Some(r), None) => format!("{r:.0}rpm"),
                    (None, Some(c)) => format!("{c:.0}m/min"),
                    (None, None) => "-".into(),
                };
                let _ = writeln!(
                    out,
                    "  T{:02} [{:<12} | {:<8}] {:<12} {:<13} {:<12} {}",
                    t.tool_number, mode, sp, t.name, t.tool_type, ins_dia, spd
                );
            }
        } else {
            let _ = writeln!(out, "--- TOOL CRIB & MINIMUM STICKOUT ---");
            for t in &self.tools {
                let dia = t.diameter_mm.map(|v| format!("D{v:.2}")).unwrap_or_else(|| "-".into());
                let st = t
                    .min_required_stickout_mm
                    .map(|v| format!("min_stickout={v:.1}mm"))
                    .unwrap_or_else(|| "min_stickout=-".into());
                let dz = t
                    .deepest_z_min_mm
                    .map(|v| format!("Zmin={v:.3}mm"))
                    .unwrap_or_else(|| "Zmin=-".into());
                let rpm = t.max_rpm.map(|v| format!("{v:.0}rpm")).unwrap_or_else(|| "-".into());
                let feed = t.max_feed_mm_min.map(|v| format!("{v:.0}mm/min")).unwrap_or_else(|| "-".into());
                let _ = writeln!(
                    out,
                    "  T{:02} (H{:02}/D{:02}) {:<12} {:<15} {:<8} {:<20} {:<14} {} {}",
                    t.tool_number, t.h_offset, t.d_offset, t.name, t.tool_type, dia, st, dz, rpm, feed
                );
            }
        }
        let _ = writeln!(out);

        let _ = writeln!(out, "--- SETUPS & WORKHOLDING STAGES ---");
        for su in &self.setups {
            let _ = writeln!(
                out,
                "Setup {}: {} [{} | {} | {}]",
                su.setup_index, su.title, su.orientation, su.datum.work_offset, su.workholding_type
            );
            for instr in &su.datum.instructions {
                let _ = writeln!(out, "  Datum: {instr}");
            }
            for st in &su.stages {
                let _ = writeln!(
                    out,
                    "  Stage {}: {} (max clamp Z-top {:.1}mm)",
                    st.stage_index, st.stage_name, st.max_clamp_z_top_mm
                );
                for c in &st.clamps {
                    if let Some(sz) = c.stud_z_top_mm {
                        let _ = writeln!(
                            out,
                            "    - {} [{}] center=({:.1},{:.1}) size={:.1}x{:.1} bite={:.1}mm z_top={:.1}mm stud_z_top={:.1}mm",
                            c.name, c.edge, c.center_x_mm, c.center_y_mm, c.size_x_mm, c.size_y_mm, c.bite_mm, c.z_top_mm, sz
                        );
                    } else {
                        let _ = writeln!(
                            out,
                            "    - {} [{}] center=({:.1},{:.1}) size={:.1}x{:.1} bite={:.1}mm z_top={:.1}mm",
                            c.name, c.edge, c.center_x_mm, c.center_y_mm, c.size_x_mm, c.size_y_mm, c.bite_mm, c.z_top_mm
                        );
                    }
                }
            }
            if let Some(ref ls) = su.lathe {
                let _ = writeln!(
                    out,
                    "  Lathe      : chuck={} grip={:.1}mm jaw_face_z={} stickout={} safe_index=(X{:.1}, Z{:.1}) G50 S{:.0} Z0={}",
                    ls.chuck_type,
                    ls.grip_depth_mm.unwrap_or(0.0),
                    ls.jaw_face_z_mm.map(|z| format!("{z:.1}mm")).unwrap_or_else(|| "-".into()),
                    ls.bar_stickout_mm.map(|s| format!("{s:.1}mm")).unwrap_or_else(|| "-".into()),
                    ls.safe_index_dia_mm,
                    ls.safe_index_z_mm,
                    ls.g50_max_spindle_rpm,
                    ls.z_zero_face
                );
            }
            if let Some(ref m5s) = su.mill_5axis {
                let _ = writeln!(out, "  Clearance  : {}", m5s.table_clearance_summary);
                for wp in &m5s.work_planes {
                    let _ = writeln!(
                        out,
                        "    - WorkPlane {}: A={:.2} B={:.2} C={:.2}",
                        wp.name, wp.tilt_a_deg, wp.tilt_b_deg, wp.rotate_c_deg
                    );
                }
            }
            if let Some(ref mts) = su.mill_turn {
                let _ = writeln!(
                    out,
                    "  Mill-Turn  : chuck={} grip={} jaw_face_z={} sub={} safe_index=(X{:.1}, Z{:.1}) G50 S{:.0}",
                    mts.main_chuck_type,
                    mts.grip_depth_mm.map(|g| format!("{g:.1}mm")).unwrap_or_else(|| "-".into()),
                    mts.jaw_face_z_mm.map(|z| format!("{z:.1}mm")).unwrap_or_else(|| "-".into()),
                    if mts.sub_spindle_enabled { "on" } else { "off" },
                    mts.safe_index_dia_mm,
                    mts.safe_index_z_mm,
                    mts.g50_max_spindle_rpm
                );
            }
            for cp in &su.swap_checkpoints {
                let _ = writeln!(out, "  M00 Swap: {} -> {}", cp.step_title, cp.reason);
            }
        }
        let _ = writeln!(out);

        let _ = writeln!(out, "--- CALIPER INSPECTION CHECKPOINTS ---");
        for ic in &self.inspection_checkpoints {
            let _ = writeln!(
                out,
                "  [Setup {} | {}] {}: {} ({})",
                ic.setup_index, ic.category, ic.feature, ic.nominal_mm, ic.note
            );
        }

        out
    }
}
