//! Decoupled External `.nc` G-Code Verification (`clearnc verify-nc` / `clearnc_verify_nc`).
//!
//! Runs full `lexer -> control_emu -> modal/CRC/canned-cycle replay -> 2.5D/axisymmetric crash & gouge
//! checks (CNC-SIM01/02/03 + CNC-GC*)` on arbitrary external `.nc` programs with ZERO ClearNC
//! `(REF ...)` comments, resolving `T`/`H`/`D`/nose-radius offsets from an explicit
//! `ControllerOffsetTable`.

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

use crate::diagnostics::{Severity, SourceSpan};
use crate::expander::{EvalVal, ExpandedProgram, ExpandedSetup, ExpandedStep};
use crate::machines::ControllerDialect;
use crate::motion::{LathePostOptions, Mill3PostOptions, MotionPlan, ToolSlot, ToolingMap};
use crate::simulate::{
    simulate_program_with_lathe_context, simulate_program_with_resolution, SimCollision,
    SimResolution, SimulationResult,
};
use crate::units::{Dimension, Quantity};
use crate::CompiledGcode;

use super::control_emu::{emulate_program, ControlEmuOptions, DEFAULT_MAX_EMU_STEPS};
use super::{
    finalize_report, is_cutting_seg_kind, lathe, mill3, mill5, millturn, prepare_gcode_simulation,
    GcodeProgramSummary, GcodeVerificationReport, GcodeVerifyIssue,
};

fn default_controller() -> String {
    "fanuc_mill".into()
}

fn default_tool_type() -> String {
    "flat_end_mill".into()
}

fn default_dia_mm() -> f64 {
    10.0
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(default)]
pub struct ExternalToolOffset {
    pub t: usize,
    pub h: Option<usize>,
    pub d: Option<usize>,
    pub name: Option<String>,
    pub tool_type: String,
    pub dia_mm: f64,
    pub flute_len_mm: Option<f64>,
    pub reach_mm: Option<f64>,
    pub shank_dia_mm: Option<f64>,
    pub holder_dia_mm: Option<f64>,
    pub holder_len_mm: Option<f64>,
    pub nose_rad_mm: Option<f64>,
    pub corner_rad_mm: Option<f64>,
    pub flutes: Option<u32>,
    pub center_cutting: Option<bool>,
    /// Explicit D-register cutter radius override (mm). Defaults to `dia_mm / 2.0`.
    /// Set to `0.0` for wear-compensated programs where controller D register holds wear only.
    pub d_radius_mm: Option<f64>,
    /// Explicit H-register tool length offset (mm).
    pub h_length_mm: Option<f64>,
    /// Optional lathe insert hand (`"right_hand"`, `"left_hand"`, `"neutral"`).
    pub hand: Option<String>,
    /// Optional grooving / part-off insert width (mm).
    pub width_mm: Option<f64>,
}

impl Default for ExternalToolOffset {
    fn default() -> Self {
        Self {
            t: 1,
            h: None,
            d: None,
            name: None,
            tool_type: default_tool_type(),
            dia_mm: default_dia_mm(),
            flute_len_mm: None,
            reach_mm: None,
            shank_dia_mm: None,
            holder_dia_mm: None,
            holder_len_mm: None,
            nose_rad_mm: None,
            corner_rad_mm: None,
            flutes: None,
            center_cutting: None,
            d_radius_mm: None,
            h_length_mm: None,
            hand: None,
            width_mm: None,
        }
    }
}

/// Decoupled controller tool & offset lookup table (`T`, `H`, `D`, nose radius),
/// independent of ClearNC `(REF ...)` comments.
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ControllerOffsetTable {
    pub d_radii_mm: HashMap<usize, f64>,
    pub h_lengths_mm: HashMap<usize, f64>,
    pub t_tool_names: HashMap<usize, String>,
    pub d_tool_names: HashMap<usize, String>,
    pub h_tool_names: HashMap<usize, String>,
    pub nose_radii_mm: HashMap<usize, f64>,
}

impl ControllerOffsetTable {
    pub fn from_external_tools(tools: &[ExternalToolOffset]) -> Self {
        let mut tbl = Self::default();
        for et in tools {
            let station = if et.t >= 10_000 {
                (et.t / 100) % 100
            } else if et.t >= 100 {
                et.t / 100
            } else {
                et.t
            };
            let h_num = et.h.unwrap_or_else(|| {
                if et.t >= 100 {
                    et.t % 100
                } else {
                    et.t
                }
            });
            let d_num = et.d.unwrap_or(station.max(1));
            let t_name = et
                .name
                .clone()
                .filter(|s| !s.trim().is_empty())
                .unwrap_or_else(|| format!("T{:02}", station.max(et.t)));
            let radius = et
                .d_radius_mm
                .unwrap_or_else(|| (et.dia_mm * 0.5).max(0.0));
            let h_len = et
                .h_length_mm
                .unwrap_or_else(|| et.reach_mm.unwrap_or(50.0));

            tbl.t_tool_names.insert(et.t, t_name.clone());
            if station > 0 {
                tbl.t_tool_names.entry(station).or_insert_with(|| t_name.clone());
                if et.t < 100 && h_num > 0 {
                    tbl.t_tool_names
                        .entry(station * 100 + h_num)
                        .or_insert_with(|| t_name.clone());
                }
            }
            tbl.d_radii_mm.insert(d_num, radius);
            tbl.d_tool_names.insert(d_num, t_name.clone());
            if h_num > 0 {
                tbl.h_lengths_mm.insert(h_num, h_len);
                tbl.h_tool_names.insert(h_num, t_name.clone());
            }
            if let Some(nr) = et.nose_rad_mm.or(et.corner_rad_mm) {
                tbl.nose_radii_mm.insert(et.t, nr);
                if station > 0 {
                    tbl.nose_radii_mm.entry(station).or_insert(nr);
                }
            }
        }
        tbl
    }
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ExternalStockSpec {
    pub form: Option<String>,
    #[serde(alias = "size_mm")]
    pub size: Option<[f64; 3]>,
    pub width_x_mm: Option<f64>,
    pub length_y_mm: Option<f64>,
    pub height_z_mm: Option<f64>,
    #[serde(alias = "z_top")]
    pub z_top_mm: Option<f64>,
    pub center_xy_mm: Option<[f64; 2]>,
    #[serde(alias = "dia")]
    pub dia_mm: Option<f64>,
    #[serde(alias = "od_mm")]
    pub od: Option<f64>,
    #[serde(alias = "stick_out")]
    pub stick_out_mm: Option<f64>,
    pub length_mm: Option<f64>,
    #[serde(alias = "pre_bore")]
    pub pre_bore_mm: Option<f64>,
    #[serde(alias = "front_face_z")]
    pub front_face_z_mm: Option<f64>,
    pub material: Option<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ExternalClampBox {
    pub name: Option<String>,
    pub center: Option<[f64; 2]>,
    pub size: Option<[f64; 2]>,
    pub x_min: Option<f64>,
    pub x_max: Option<f64>,
    pub y_min: Option<f64>,
    pub y_max: Option<f64>,
    #[serde(alias = "z_top")]
    pub z_top_mm: Option<f64>,
    pub mount: Option<String>,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ExternalFixtureSpec {
    #[serde(alias = "type")]
    pub kind: Option<String>,
    #[serde(alias = "grip_z")]
    pub grip_z_mm: Option<f64>,
    #[serde(alias = "jaw_top_z")]
    pub jaw_top_z_mm: Option<f64>,
    #[serde(default)]
    pub clamps: Vec<ExternalClampBox>,
    #[serde(alias = "jaw_face_z")]
    pub jaw_face_z_mm: Option<f64>,
    #[serde(alias = "grip_len")]
    pub grip_len_mm: Option<f64>,
    #[serde(alias = "jaw_margin")]
    pub jaw_margin_mm: Option<f64>,
    #[serde(alias = "tailstock_center_z")]
    pub tailstock_center_z_mm: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExternalNcVerifyRequest {
    pub gcode: String,
    #[serde(default = "default_controller")]
    pub controller: String,
    #[serde(default)]
    pub flavor: String,
    #[serde(default)]
    pub stock: ExternalStockSpec,
    #[serde(default)]
    pub tools: Vec<ExternalToolOffset>,
    #[serde(default)]
    pub fixtures: Option<ExternalFixtureSpec>,
    #[serde(default)]
    pub work_offsets: Option<HashMap<String, [f64; 3]>>,
    #[serde(default)]
    pub resolution: Option<String>,
    #[serde(default)]
    pub initial_vars: Option<HashMap<u32, f64>>,
    #[serde(default)]
    pub max_emu_steps: Option<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExternalNcVerifyReport {
    pub ok: bool,
    pub controller: String,
    pub flavor: String,
    pub lines_parsed: usize,
    pub emulated_blocks: usize,
    pub emu_steps: usize,
    pub replayed_moves: usize,
    pub error_count: usize,
    pub warning_count: usize,
    pub sim_collisions_total: usize,
    pub issues: Vec<GcodeVerifyIssue>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sim_collisions: Vec<SimCollision>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sim_warnings: Vec<SimCollision>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_simulation: Option<SimulationResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub verification: Option<GcodeVerificationReport>,
    #[serde(default)]
    pub final_work_offsets: HashMap<String, [f64; 3]>,
    #[serde(default)]
    pub final_vars: HashMap<u32, f64>,
}

fn qty_len(v: f64) -> EvalVal {
    EvalVal::Qty(Quantity {
        value: v,
        dimension: Dimension::Length,
    })
}

fn normalize_external_flavor(flavor: &str, controller: &str) -> String {
    let f = flavor.trim().to_ascii_lowercase();
    if f == "lathe" || f == "turning" {
        return "lathe".into();
    }
    if f == "mill_5axis" || f == "5axis" || f == "mill5" || f == "5x" {
        return "mill_5axis".into();
    }
    if f == "mill_turn" || f == "millturn" || f == "multitasking" {
        return "mill_turn".into();
    }
    if f == "mill_3axis" || f == "mill" || f == "mill3" {
        return "mill_3axis".into();
    }
    if let Some(m) = crate::machines::resolve_machine(controller) {
        if matches!(m.flavor.as_str(), "lathe" | "mill_5axis" | "mill_turn") {
            return m.flavor.clone();
        }
    }
    let c_up = controller.to_ascii_lowercase();
    if c_up.contains("integrex") || c_up.contains("multus") || c_up.contains("ntx") || c_up.contains("millturn") || c_up.contains("mill_turn") {
        "mill_turn".into()
    } else if c_up.contains("5axis") || c_up.contains("mill5") || c_up.contains("dmu") || c_up.contains("hermle") || c_up.contains("mu5000") || c_up.contains("umc") {
        "mill_5axis".into()
    } else if c_up.contains("lathe")
        || c_up.contains("syntec_22ta")
        || c_up.contains("st20")
        || c_up.contains("lb3000")
    {
        "lathe".into()
    } else {
        "mill_3axis".into()
    }
}

fn qty_deg(v: f64) -> EvalVal {
    EvalVal::Qty(Quantity {
        value: v,
        dimension: Dimension::Angle,
    })
}

fn build_synthetic_expanded_program(
    req: &ExternalNcVerifyRequest,
    flavor: &str,
    offset_table: &ControllerOffsetTable,
) -> (ExpandedProgram, ToolingMap) {
    let mut stock = HashMap::new();
    let is_lathe = flavor == "lathe";
    let is_mill_turn = flavor == "mill_turn";
    let is_mill5 = flavor == "mill_5axis";
    let is_round_stock = is_lathe || is_mill_turn;

    if is_round_stock {
        let dia = req.stock.dia_mm.or(req.stock.od).unwrap_or(50.0).max(1.0);
        let stick_out = req
            .stock
            .stick_out_mm
            .or(req.stock.length_mm)
            .unwrap_or(80.0)
            .max(1.0);
        stock.insert("form".into(), EvalVal::Str("round_bar".into()));
        stock.insert("dia".into(), qty_len(dia));
        stock.insert("stick_out".into(), qty_len(stick_out));
        if let Some(pb) = req.stock.pre_bore_mm {
            stock.insert("pre_bore".into(), qty_len(pb.max(0.0)));
        }
    } else {
        let [lx, ly, lz] = req.stock.size.unwrap_or([
            req.stock.width_x_mm.unwrap_or(100.0),
            req.stock.length_y_mm.unwrap_or(80.0),
            req.stock.height_z_mm.unwrap_or(20.0),
        ]);
        let lx = lx.max(1.0);
        let ly = ly.max(1.0);
        let lz = lz.max(1.0);
        if let Some([cx, cy]) = req.stock.center_xy_mm {
            if cx.abs() > 1e-4 || cy.abs() > 1e-4 {
                let hx = lx * 0.5;
                let hy = ly * 0.5;
                let pts = vec![
                    EvalVal::Tuple(vec![qty_len(cx - hx), qty_len(cy - hy)]),
                    EvalVal::Tuple(vec![qty_len(cx + hx), qty_len(cy - hy)]),
                    EvalVal::Tuple(vec![qty_len(cx + hx), qty_len(cy + hy)]),
                    EvalVal::Tuple(vec![qty_len(cx - hx), qty_len(cy + hy)]),
                ];
                stock.insert("form".into(), EvalVal::Str("polygon".into()));
                stock.insert("points".into(), EvalVal::List(pts));
                stock.insert("thickness".into(), qty_len(lz));
            } else {
                stock.insert("form".into(), EvalVal::Str("block".into()));
                stock.insert(
                    "size".into(),
                    EvalVal::Tuple(vec![qty_len(lx), qty_len(ly), qty_len(lz)]),
                );
            }
        } else {
            stock.insert("form".into(), EvalVal::Str("block".into()));
            stock.insert(
                "size".into(),
                EvalVal::Tuple(vec![qty_len(lx), qty_len(ly), qty_len(lz)]),
            );
        }
    }

    let mut tools = HashMap::new();
    let mut tools_declared = Vec::new();
    let mut tool_declared_slots = HashMap::new();
    let mut tooling_map = ToolingMap::new();

    for et in &req.tools {
        let station = if et.t >= 10_000 {
            (et.t / 100) % 100
        } else if et.t >= 100 {
            et.t / 100
        } else {
            et.t
        };
        let tname = offset_table
            .t_tool_names
            .get(&et.t)
            .cloned()
            .unwrap_or_else(|| format!("T{:02}", station.max(1)));
        let mut tf = HashMap::new();
        tf.insert("type".into(), EvalVal::Str(et.tool_type.clone()));
        tf.insert("dia".into(), qty_len(et.dia_mm.max(0.1)));
        if let Some(fl) = et.flute_len_mm {
            tf.insert("flute_len".into(), qty_len(fl));
        }
        if let Some(rc) = et.reach_mm {
            tf.insert("reach".into(), qty_len(rc));
        }
        if let Some(sd) = et.shank_dia_mm {
            tf.insert("shank_dia".into(), qty_len(sd));
        }
        if let Some(hd) = et.holder_dia_mm {
            tf.insert("holder_dia".into(), qty_len(hd));
        }
        if let Some(hl) = et.holder_len_mm {
            tf.insert("holder_len".into(), qty_len(hl));
        }
        if let Some(nr) = et.nose_rad_mm {
            tf.insert("nose_rad".into(), qty_len(nr));
        }
        if let Some(cr) = et.corner_rad_mm {
            tf.insert("corner_rad".into(), qty_len(cr));
        }
        if let Some(flutes) = et.flutes {
            tf.insert(
                "flutes".into(),
                EvalVal::Qty(Quantity {
                    value: flutes as f64,
                    dimension: Dimension::Count,
                }),
            );
        }
        if let Some(cc) = et.center_cutting {
            tf.insert("center_cutting".into(), EvalVal::Bool(cc));
        }
        if let Some(ref hand) = et.hand {
            tf.insert("hand".into(), EvalVal::Str(hand.clone()));
        }
        if let Some(w) = et.width_mm {
            tf.insert("width".into(), qty_len(w));
        }
        tools.insert(tname.clone(), tf);
        if !tools_declared.contains(&tname) {
            tools_declared.push(tname.clone());
        }
        let slot = ToolSlot::new(station.max(1), et.h, et.d);
        tool_declared_slots.insert(tname.clone(), slot);
        tooling_map.insert(tname, slot);
    }

    if tools.is_empty() {
        let mut tf = HashMap::new();
        tf.insert(
            "type".into(),
            EvalVal::Str(if is_round_stock {
                "od_turn".into()
            } else {
                "flat_end_mill".into()
            }),
        );
        tf.insert("dia".into(), qty_len(10.0));
        tools.insert("T01".into(), tf);
        tools_declared.push("T01".into());
        let slot = ToolSlot::simple(1);
        tool_declared_slots.insert("T01".into(), slot);
        tooling_map.insert("T01".into(), slot);
    }

    let mut workholding = HashMap::new();
    let mut datum = HashMap::new();
    let mut safety = HashMap::new();
    let mut machine = HashMap::new();

    if is_mill5 {
        machine.insert("a_limits".into(), EvalVal::Range(Box::new(qty_deg(-120.0)), Box::new(qty_deg(120.0))));
        machine.insert("b_limits".into(), EvalVal::Range(Box::new(qty_deg(-120.0)), Box::new(qty_deg(120.0))));
        machine.insert("c_limits".into(), EvalVal::Range(Box::new(qty_deg(-360.0)), Box::new(qty_deg(360.0))));
        machine.insert("clearance_sphere_rad".into(), qty_len(140.0));
    } else if is_mill_turn {
        machine.insert("kinematics".into(), EvalVal::Str("integrex_mill_turn_bc".into()));
        machine.insert("b_limits".into(), EvalVal::Range(Box::new(qty_deg(-30.0)), Box::new(qty_deg(210.0))));
        machine.insert("c_limits".into(), EvalVal::Range(Box::new(qty_deg(-360.0)), Box::new(qty_deg(360.0))));
        machine.insert("has_sub_spindle".into(), EvalVal::Bool(true));
        machine.insert("clearance_sphere_rad".into(), qty_len(180.0));
    }

    if is_round_stock {
        let stick_out = req
            .stock
            .stick_out_mm
            .or(req.stock.length_mm)
            .unwrap_or(80.0);
        let dia = req.stock.dia_mm.or(req.stock.od).unwrap_or(50.0);
        workholding.insert(
            if is_mill_turn { "main_chuck".into() } else { "type".into() },
            EvalVal::Str(if is_mill_turn { "hard_3jaw".into() } else { "chuck".into() }),
        );
        if is_mill_turn {
            workholding.insert("type".into(), EvalVal::Str("chuck".into()));
        }
        if let Some(fx) = &req.fixtures {
            if let Some(jfz) = fx.jaw_face_z_mm {
                workholding.insert("jaw_face_z".into(), qty_len(jfz));
            } else {
                workholding.insert("jaw_face_z".into(), qty_len(-stick_out));
            }
            if let Some(gl) = fx.grip_len_mm {
                workholding.insert("grip_len".into(), qty_len(gl));
            } else if is_mill_turn {
                workholding.insert("grip_len".into(), qty_len(25.0));
            }
            if let Some(jm) = fx.jaw_margin_mm {
                safety.insert("jaw_margin".into(), qty_len(jm));
            }
            if let Some(tz) = fx.tailstock_center_z_mm {
                workholding.insert("tailstock_center_z".into(), qty_len(tz));
            }
        } else {
            workholding.insert("jaw_face_z".into(), qty_len(-stick_out));
            if is_mill_turn {
                workholding.insert("grip_len".into(), qty_len(25.0));
            }
        }
        let fz = req.stock.front_face_z_mm.unwrap_or(0.0);
        datum.insert("work_offset".into(), EvalVal::Str("G54".into()));
        datum.insert("z_zero".into(), EvalVal::Str("stock_front".into()));
        datum.insert("z0".into(), qty_len(fz));
        safety.insert(
            "safe_index".into(),
            EvalVal::Tuple(vec![qty_len(dia + 80.0), qty_len(50.0)]),
        );
        if is_mill_turn {
            safety.insert("retract_z".into(), qty_len(25.0));
            safety.insert("clearance_rad".into(), qty_len(2.0));
            safety.insert("clearance_z".into(), qty_len(2.0));
        }
    } else {
        if let Some(z_top) = req.stock.z_top_mm {
            if z_top > 0.0 {
                workholding.insert("_ms_max_initial_stock_z".into(), qty_len(z_top));
            }
        }
        if let Some(fx) = &req.fixtures {
            let kind = fx.kind.clone().unwrap_or_else(|| "vise".into());
            workholding.insert("type".into(), EvalVal::Str(kind));
            if let Some(gz) = fx.grip_z_mm {
                workholding.insert("grip_z".into(), qty_len(gz));
            }
            if let Some(jtz) = fx.jaw_top_z_mm {
                workholding.insert("jaw_top_z".into(), qty_len(jtz));
            }
            if !fx.clamps.is_empty() {
                let mut keep_out = Vec::with_capacity(fx.clamps.len());
                for (ci, cl) in fx.clamps.iter().enumerate() {
                    let (cx, cy, sx, sy) = if let (Some(c), Some(s)) = (cl.center, cl.size) {
                        (c[0], c[1], s[0].abs(), s[1].abs())
                    } else if let (Some(x0), Some(x1), Some(y0), Some(y1)) =
                        (cl.x_min, cl.x_max, cl.y_min, cl.y_max)
                    {
                        (
                            0.5 * (x0 + x1),
                            0.5 * (y0 + y1),
                            (x1 - x0).abs().max(1.0),
                            (y1 - y0).abs().max(1.0),
                        )
                    } else {
                        (0.0, 0.0, 20.0, 20.0)
                    };
                    let mut kwargs = HashMap::new();
                    kwargs.insert(
                        "name".into(),
                        EvalVal::Str(cl.name.clone().unwrap_or_else(|| format!("clamp_{}", ci + 1))),
                    );
                    kwargs.insert(
                        "center".into(),
                        EvalVal::Tuple(vec![qty_len(cx), qty_len(cy)]),
                    );
                    kwargs.insert(
                        "size".into(),
                        EvalVal::Tuple(vec![qty_len(sx), qty_len(sy)]),
                    );
                    kwargs.insert("z_top".into(), qty_len(cl.z_top_mm.unwrap_or(15.0)));
                    if let Some(ref mnt) = cl.mount {
                        kwargs.insert("mount".into(), EvalVal::Str(mnt.clone()));
                    }
                    keep_out.push(EvalVal::Call {
                        name: "clamp".into(),
                        args: Vec::new(),
                        kwargs,
                    });
                }
                workholding.insert("keep_out".into(), EvalVal::List(keep_out));
            }
        } else {
            workholding.insert("type".into(), EvalVal::Str("vise".into()));
        }
        datum.insert("work_offset".into(), EvalVal::Str("G54".into()));
        datum.insert("x_zero".into(), EvalVal::Str("stock_center".into()));
        datum.insert("y_zero".into(), EvalVal::Str("stock_center".into()));
        datum.insert("z_zero".into(), EvalVal::Str("stock_top".into()));
        safety.insert("retract_z".into(), qty_len(25.0));
        safety.insert("clearance_z".into(), qty_len(2.0));
    }

    let setup = ExpandedSetup {
        index: 1,
        title: "External NC Setup".into(),
        orientation: "+Z".into(),
        workholding,
        datum,
        safety,
        steps: vec![ExpandedStep {
            index: 1,
            title: "External NC Replay".into(),
            order: None,
            already_done: false,
            ops: Vec::new(),
            span: SourceSpan::new(1, 1),
        }],
        span: SourceSpan::new(1, 1),
    };

    let prog = ExpandedProgram {
        spec_version: "v1".into(),
        name: "external_nc".into(),
        flavor: flavor.into(),
        units: "metric".into(),
        material: req
            .stock
            .material
            .clone()
            .unwrap_or_else(|| "6061-T6".into()),
        hardness_hb: None,
        author: "external".into(),
        tool_order: None,
        params: HashMap::new(),
        machine,
        stock,
        tools,
        tools_declared,
        tool_declared_slots,
        profiles: HashMap::new(),
        contours: HashMap::new(),
        points: HashMap::new(),
        setups: vec![setup],
    };

    (prog, tooling_map)
}

pub fn verify_external_nc(req: &ExternalNcVerifyRequest) -> ExternalNcVerifyReport {
    let controller = if req.controller.trim().is_empty() {
        default_controller()
    } else {
        req.controller.trim().to_string()
    };
    let flavor = normalize_external_flavor(&req.flavor, &controller);
    let is_lathe = flavor == "lathe";
    let is_mill5 = flavor == "mill_5axis";
    let is_mill_turn = flavor == "mill_turn";
    let res = SimResolution::from_opt(req.resolution.as_deref());

    let machine_profile = crate::machines::resolve_machine(&controller);
    let dialect = machine_profile
        .as_ref()
        .map(|m| m.dialect)
        .unwrap_or(ControllerDialect::FanucIso);

    let offset_table = ControllerOffsetTable::from_external_tools(&req.tools);
    let (prog, tooling_map) = build_synthetic_expanded_program(req, &flavor, &offset_table);
    let all_tool_names: Vec<String> = prog.tools.keys().cloned().collect();

    let emu_opts = ControlEmuOptions {
        program_key: "external_nc".into(),
        setup_index: Some(1),
        dialect,
        is_lathe: is_lathe || is_mill_turn,
        max_steps: req.max_emu_steps.unwrap_or(DEFAULT_MAX_EMU_STEPS),
        max_call_depth: super::control_emu::MAX_SUBPROGRAM_DEPTH,
        retract_z_mm: 25.0,
        initial_vars: req.initial_vars.clone().unwrap_or_default(),
        initial_work_offsets: req.work_offsets.clone().unwrap_or_default(),
        external_subprograms: HashMap::new(),
        clearnc_compile_verify_mode: false,
    };

    let emu_res = emulate_program(&req.gcode, &emu_opts);
    let mut all_issues = emu_res.issues.clone();
    let lines_parsed = req.gcode.lines().count();
    let emulated_blocks = emu_res.blocks.len();

    // Standalone 5-axis and mill-turn verification delegates to the full
    // flavor-specific replay, modal-safety, rotary-limit, and 3D simulation verifiers
    // with an empty MotionPlan (skipping CNC-GC04 plan diff while keeping every NC check).
    if is_mill5 || is_mill_turn {
        let pocket_map: HashMap<String, usize> = tooling_map
            .iter()
            .map(|(name, slot)| (name.clone(), slot.tool_number))
            .collect();
        let empty_plan = MotionPlan {
            program_name: "external_nc".into(),
            flavor: flavor.clone(),
            material: prog.material.clone(),
            tools_used: prog.tools_declared.clone(),
            tools_declared: prog.tools_declared.clone(),
            tool_declared_slots: prog.tool_declared_slots.clone(),
            setups: Vec::new(),
        };
        let compiled_gcode = CompiledGcode::Single(emu_res.resolved_gcode.clone());
        let mut rep = if is_mill5 {
            mill5::verify_mill5_gcode(
                &prog,
                &empty_plan,
                &compiled_gcode,
                &controller,
                Some(&pocket_map),
                res,
            )
        } else {
            millturn::verify_millturn_gcode(
                &prog,
                &empty_plan,
                &compiled_gcode,
                &controller,
                Some(&pocket_map),
                res,
            )
        };
        all_issues.append(&mut rep.issues);
        let err_count = all_issues
            .iter()
            .filter(|i| i.severity == Severity::Error)
            .count();
        let warn_count = all_issues
            .iter()
            .filter(|i| i.severity == Severity::Warning)
            .count();
        let sim_collisions = rep
            .gcode_simulation
            .as_ref()
            .map(|s| s.collisions.clone())
            .unwrap_or_default();
        let sim_warnings = Vec::new();
        let total_replayed_moves = rep.total_replayed_moves;
        rep.issues = all_issues.clone();
        rep.error_count = err_count;
        rep.warning_count = warn_count;
        rep.ok = err_count == 0;
        let gcode_sim = rep.gcode_simulation.clone();
        return ExternalNcVerifyReport {
            ok: err_count == 0,
            controller,
            flavor,
            lines_parsed,
            emulated_blocks,
            emu_steps: emu_res.steps_executed,
            replayed_moves: total_replayed_moves,
            error_count: err_count,
            warning_count: warn_count,
            sim_collisions_total: sim_collisions.len(),
            issues: all_issues,
            sim_collisions,
            sim_warnings,
            gcode_simulation: gcode_sim,
            verification: Some(rep),
            final_work_offsets: emu_res.work_offsets,
            final_vars: emu_res.final_vars,
        };
    }

    let mut prog_summaries: Vec<GcodeProgramSummary> = Vec::new();
    let mut replayed_setups = Vec::new();
    let mut setup_key_by_idx = HashMap::new();
    setup_key_by_idx.insert(1usize, "external_nc".to_string());

    if is_lathe {
        let lathe_opts = LathePostOptions::default();
        let (summary, mut replay_issues, _divs, mut setups) = lathe::replay_and_verify_lathe_blocks(
            "external_nc",
            "external_lathe",
            &emu_res.blocks,
            lines_parsed,
            &prog,
            &[],
            &controller,
            &tooling_map,
            &all_tool_names,
            &lathe_opts,
            Some(&offset_table),
            true,
        );
        all_issues.append(&mut replay_issues);
        prog_summaries.push(summary);
        replayed_setups.append(&mut setups);
    } else {
        let mill3_opts = Mill3PostOptions::default();
        let (summary, mut replay_issues, _divs, setup_motion) = mill3::replay_and_verify_mill_blocks(
            "external_nc",
            &emu_res.blocks,
            lines_parsed,
            &controller,
            1,
            &prog,
            prog.setups.first(),
            None,
            &tooling_map,
            &all_tool_names,
            &mill3_opts,
            Some(&offset_table),
            true,
        );
        all_issues.append(&mut replay_issues);
        prog_summaries.push(summary);
        replayed_setups.push(setup_motion);
    }

    let replayed_plan = MotionPlan {
        program_name: "external_nc".into(),
        flavor: flavor.clone(),
        material: prog.material.clone(),
        tools_used: prog.tools_declared.clone(),
        tools_declared: prog.tools_declared.clone(),
        tool_declared_slots: prog.tool_declared_slots.clone(),
        setups: replayed_setups,
    };

    let compiled_gcode = CompiledGcode::Single(emu_res.resolved_gcode.clone());
    let mut sim_collisions = Vec::new();
    let mut sim_warnings = Vec::new();

    let gcode_sim = if !replayed_plan.setups.is_empty() && !prog.setups.is_empty() {
        let mut sim = if is_lathe {
            simulate_program_with_lathe_context(
                &prog,
                &replayed_plan,
                res,
                Some(&controller),
                Some(&LathePostOptions::default()),
            )
        } else {
            simulate_program_with_resolution(&prog, &replayed_plan, res)
        };
        prepare_gcode_simulation(&mut sim, &compiled_gcode, &setup_key_by_idx);
        for s in &sim.setups {
            let gc_cuts = s
                .segments
                .iter()
                .filter(|seg| is_cutting_seg_kind(&seg.kind))
                .count();
            if let Some(ps) = prog_summaries.first_mut() {
                ps.gcode_cutting_segments = gc_cuts;
            }
            if let Some(ref m) = s.mill {
                sim_warnings.extend(m.warnings.clone());
            }
        }
        for c in &sim.collisions {
            if let Some(ps) = prog_summaries.first_mut() {
                ps.sim_collisions += 1;
                ps.ok = false;
            }
            all_issues.push(GcodeVerifyIssue {
                code: "CNC-GC05".into(),
                severity: Severity::Error,
                rule: format!("gcode_{}", c.kind),
                program_key: "external_nc".into(),
                gcode_line: c.source_line,
                message: format!("[G-code Replay {}] {}", c.code, c.message),
                hint: Some(
                    "External G-code caused a simulated collision against stock, tool shank, or workholding."
                        .into(),
                ),
                setup_index: Some(c.setup_index),
                source_line: None,
            });
        }
        sim_collisions = sim.collisions.clone();
        Some(sim)
    } else {
        None
    };

    // Update program summary modal_errors and ok flag with control_emu issues
    let total_replayed_moves = prog_summaries.iter().map(|p| p.replayed_moves).sum();
    let err_count = all_issues
        .iter()
        .filter(|i| i.severity == Severity::Error)
        .count();
    let warn_count = all_issues
        .iter()
        .filter(|i| i.severity == Severity::Warning)
        .count();
    if let Some(ps) = prog_summaries.first_mut() {
        ps.modal_errors = err_count.saturating_sub(ps.sim_collisions);
        ps.ok = err_count == 0;
    }

    let report = finalize_report(
        &controller,
        &flavor,
        total_replayed_moves,
        0.0,
        prog_summaries,
        all_issues.clone(),
        None,
        gcode_sim.clone(),
    );

    ExternalNcVerifyReport {
        ok: report.ok,
        controller,
        flavor,
        lines_parsed,
        emulated_blocks,
        emu_steps: emu_res.steps_executed,
        replayed_moves: total_replayed_moves,
        error_count: err_count,
        warning_count: warn_count,
        sim_collisions_total: sim_collisions.len(),
        issues: all_issues,
        sim_collisions,
        sim_warnings,
        gcode_simulation: gcode_sim,
        verification: Some(report),
        final_work_offsets: emu_res.work_offsets,
        final_vars: emu_res.final_vars,
    }
}
