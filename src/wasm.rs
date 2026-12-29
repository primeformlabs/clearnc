//! Zero-dependency WebAssembly ABI (`wasm32-unknown-unknown`) for ClearNC v1.
//!
//! Exports pure-JSON functions matching the ClearNC Studio HTTP API 1-for-1 so the
//! web editor runs 100% client-side on static hosting with zero backend daemon:
//! - `clearnc_alloc(len: usize) -> *mut u8`
//! - `clearnc_free(ptr: *mut u8, len: usize)`
//! - `clearnc_result_ptr() -> *const u8`
//! - `clearnc_result_len() -> usize`
//! - `clearnc_schema() -> i32`
//! - `clearnc_validate(ptr: *const u8, len: usize) -> i32`
//! - `clearnc_compile(ptr: *const u8, len: usize) -> i32`
//! - `clearnc_simulate(ptr: *const u8, len: usize) -> i32`
//! - `clearnc_certify(ptr: *const u8, len: usize) -> i32`

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

use crate::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use crate::chain::{compile_and_simulate_chain, ChainRequest};
use crate::diagnostics::ValidationReport;
use crate::exact_session::{ExactSessionOptions, ExactSimSession};
use crate::expander::EvalVal;
use crate::motion::{
    tooling_map_from_pockets, CompileOptions, LathePostOptions, Mill3PostOptions, ToolSetupOptions,
    ToolingMap,
};
use crate::multi_tool_planner::MultiToolPlanSummary;
use crate::optimizer::OptimizationSummary;
use crate::schema::build_schema;
use crate::simulate::SimulationResult;
use crate::{
    compile_program_with_config_and_pickup, simulate_source_with_pickup_mode_and_plans,
    validate_source_for_controller,
};

#[derive(Debug, Clone, Deserialize)]
struct ValidateReq {
    source: String,
    #[serde(default)]
    controller: Option<String>,
}

#[derive(Debug, Clone, Deserialize)]
struct CompileReq {
    source: String,
    #[serde(default)]
    controller: Option<String>,
    #[serde(default)]
    tooling_map: Option<HashMap<String, usize>>,
    #[serde(default)]
    tool_offsets: Option<ToolingMap>,
    #[serde(default)]
    program_number: Option<u32>,
    #[serde(default)]
    optimize_tool_changes: Option<bool>,
    #[serde(default)]
    resolution: Option<String>,
    #[serde(default)]
    mill3_post: Option<Mill3PostOptions>,
    #[serde(default)]
    lathe_post: Option<LathePostOptions>,
    #[serde(default)]
    has_probe: Option<bool>,
    #[serde(default)]
    pickup_mode: Option<String>,
    #[serde(default)]
    prove_mode: Option<bool>,
    #[serde(default)]
    safe_restart_blocks: Option<bool>,
    #[serde(default)]
    include_tape_percent: Option<bool>,
    #[serde(default)]
    tool_setup: Option<ToolSetupOptions>,
}

#[derive(Debug, Clone, Deserialize)]
struct SimulateReq {
    source: String,
    #[serde(default)]
    optimize_tool_changes: Option<bool>,
    #[serde(default)]
    resolution: Option<String>,
    #[serde(default)]
    has_probe: Option<bool>,
    #[serde(default)]
    pickup_mode: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
struct ValidateOpSummary {
    kind: String,
    tool: Option<String>,
    line: usize,
    transform_label: String,
}

#[derive(Debug, Clone, Serialize)]
struct ValidateStepSummary {
    index: usize,
    title: String,
    line: usize,
    ops: Vec<ValidateOpSummary>,
}

#[derive(Debug, Clone, Serialize)]
struct ValidateSetupSummary {
    index: usize,
    title: String,
    orientation: String,
    line: usize,
    steps: Vec<ValidateStepSummary>,
}

#[derive(Debug, Clone, Serialize)]
struct ValidateResp {
    ok: bool,
    program_name: Option<String>,
    flavor: Option<String>,
    validation: ValidationReport,
    setups: Vec<ValidateSetupSummary>,
}

#[derive(Debug, Clone, Serialize)]
struct SimulateResp {
    ok: bool,
    program_name: Option<String>,
    flavor: Option<String>,
    validation: ValidationReport,
    #[serde(skip_serializing_if = "Option::is_none")]
    simulation: Option<SimulationResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    optimization: Option<OptimizationSummary>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    multi_tool_plans: Vec<MultiToolPlanSummary>,
}

pub fn schema_json() -> Result<Vec<u8>, String> {
    serde_json::to_vec(&build_schema()).map_err(|e| format!("Schema serialization failed: {e}"))
}

pub fn validate_json(input: &[u8]) -> Result<Vec<u8>, String> {
    let req: ValidateReq =
        serde_json::from_slice(input).map_err(|e| format!("Invalid validate JSON: {e}"))?;
    let (report, expanded_opt) = validate_source_for_controller(&req.source, req.controller.as_deref());
    let (program_name, flavor, setups) = match expanded_opt {
        Some(exp) => {
            let setups = exp
                .setups
                .iter()
                .map(|su| ValidateSetupSummary {
                    index: su.index,
                    title: su.title.clone(),
                    orientation: su.orientation.clone(),
                    line: su.span.line,
                    steps: su
                        .steps
                        .iter()
                        .map(|st| ValidateStepSummary {
                            index: st.index,
                            title: st.title.clone(),
                            line: st.span.line,
                            ops: st
                                .ops
                                .iter()
                                .map(|op| ValidateOpSummary {
                                    kind: op.kind.clone(),
                                    tool: op
                                        .fields
                                        .get("tool")
                                        .and_then(EvalVal::as_str)
                                        .map(str::to_string),
                                    line: op.span.line,
                                    transform_label: op.transform.label.clone(),
                                })
                                .collect(),
                        })
                        .collect(),
                })
                .collect();
            (Some(exp.name), Some(exp.flavor), setups)
        }
        None => (None, None, Vec::new()),
    };
    let resp = ValidateResp {
        ok: report.ok(),
        program_name,
        flavor,
        validation: report,
        setups,
    };
    serde_json::to_vec(&resp).map_err(|e| format!("Validate serialization failed: {e}"))
}

pub fn compile_json(input: &[u8]) -> Result<Vec<u8>, String> {
    let req: CompileReq =
        serde_json::from_slice(input).map_err(|e| format!("Invalid compile JSON: {e}"))?;
    let tmap = req
        .tool_offsets
        .or_else(|| req.tooling_map.as_ref().map(tooling_map_from_pockets));
    let mut mill3_post = req.mill3_post.unwrap_or_default();
    if let Some(p) = req.prove_mode {
        mill3_post.prove_mode = p;
    }
    if let Some(sr) = req.safe_restart_blocks {
        mill3_post.safe_restart_blocks = sr;
    }
    if req.include_tape_percent.is_some() {
        mill3_post.include_tape_percent = req.include_tape_percent;
    }
    let mut opts = CompileOptions {
        controller: req
            .controller
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_string),
        tooling_map: tmap,
        program_number: req.program_number,
        optimize_tool_changes: req.optimize_tool_changes,
        resolution: req.resolution,
        mill3_post,
        lathe_post: req.lathe_post.unwrap_or_default(),
        mill5_post: Default::default(),
        millturn_post: Default::default(),
        tool_setup: req.tool_setup.unwrap_or_default(),
    };
    if let Some(p) = req.prove_mode {
        opts.lathe_post.prove_mode = p;
        opts.mill5_post.prove_mode = p;
        opts.millturn_post.prove_mode = p;
    }
    if let Some(sr) = req.safe_restart_blocks {
        opts.lathe_post.safe_restart = sr;
        opts.mill5_post.safe_restart = sr;
        opts.millturn_post.safe_restart = sr;
    }
    let eff_tape_pct = req
        .include_tape_percent
        .or(opts.mill3_post.include_tape_percent);
    if eff_tape_pct.is_some() {
        opts.mill5_post.include_tape_percent = eff_tape_pct;
        opts.tool_setup.include_tape_percent = eff_tape_pct;
    }
    let res = compile_program_with_config_and_pickup(
        &req.source,
        &opts,
        req.has_probe,
        req.pickup_mode.as_deref(),
    );
    serde_json::to_vec(&res).map_err(|e| format!("Compile serialization failed: {e}"))
}

pub fn simulate_json(input: &[u8]) -> Result<Vec<u8>, String> {
    let req: SimulateReq =
        serde_json::from_slice(input).map_err(|e| format!("Invalid simulate JSON: {e}"))?;
    let (report, sim_opt, exp_opt, opt_summary, multi_tool_plans) =
        simulate_source_with_pickup_mode_and_plans(
            &req.source,
            req.optimize_tool_changes,
            req.resolution.as_deref(),
            req.has_probe,
            req.pickup_mode.as_deref(),
        );
    let ok = report.ok() && sim_opt.as_ref().is_none_or(|s| s.ok);
    let resp = SimulateResp {
        ok,
        program_name: exp_opt.as_ref().map(|e| e.name.clone()),
        flavor: exp_opt.as_ref().map(|e| e.flavor.clone()),
        validation: report,
        simulation: sim_opt,
        optimization: opt_summary,
        multi_tool_plans,
    };
    serde_json::to_vec(&resp).map_err(|e| format!("Simulate serialization failed: {e}"))
}

pub fn certify_json(input: &[u8]) -> Result<Vec<u8>, String> {
    let req: CertifyRequest =
        serde_json::from_slice(input).map_err(|e| format!("Invalid certify JSON: {e}"))?;
    let report = certify_program(
        &req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    serde_json::to_vec(&report).map_err(|e| format!("Certify serialization failed: {e}"))
}

pub fn compile_chain_json(input: &[u8]) -> Result<Vec<u8>, String> {
    let req: ChainRequest =
        serde_json::from_slice(input).map_err(|e| format!("Invalid chain JSON: {e}"))?;
    let res = compile_and_simulate_chain(&req);
    serde_json::to_vec(&res).map_err(|e| format!("Chain serialization failed: {e}"))
}

pub fn verify_nc_json(input: &[u8]) -> Result<Vec<u8>, String> {
    let req: crate::gcode_verify::ExternalNcVerifyRequest =
        serde_json::from_slice(input).map_err(|e| format!("Invalid verify-nc JSON: {e}"))?;
    let report = crate::gcode_verify::verify_external_nc(&req);
    serde_json::to_vec(&report).map_err(|e| format!("Verify-NC serialization failed: {e}"))
}

/// Register one or more custom shop `MachineProfile` entries from JSON.
/// Accepts a single `MachineProfile` object, `{ "profile": { ... } }`, or an array of profiles.
pub fn register_custom_machine_json(input: &[u8]) -> Result<Vec<u8>, String> {
    let val: serde_json::Value = serde_json::from_slice(input)
        .map_err(|e| format!("Invalid custom machine JSON: {e}"))?;
    let profiles: Vec<serde_json::Value> = if let Some(arr) = val.as_array() {
        arr.clone()
    } else if let Some(inner) = val.get("profile") {
        if let Some(arr) = inner.as_array() {
            arr.clone()
        } else {
            vec![inner.clone()]
        }
    } else {
        vec![val]
    };
    if profiles.is_empty() {
        return Err("Custom machine payload contained no profiles.".into());
    }
    let mut registered = Vec::with_capacity(profiles.len());
    for pval in profiles {
        let pstr = serde_json::to_string(&pval)
            .map_err(|e| format!("Failed to serialize machine profile: {e}"))?;
        let prof = crate::machines::register_custom_machine_from_json(&pstr)?;
        registered.push(serde_json::json!({
            "id": prof.id,
            "name": prof.name,
            "flavor": prof.flavor,
            "dialect": prof.dialect.as_str(),
        }));
    }
    let total_machines =
        crate::machines::builtin_machines().len() + crate::machines::custom_machines().len();
    serde_json::to_vec(&serde_json::json!({
        "ok": true,
        "registered": registered,
        "total_machines": total_machines,
    }))
    .map_err(|e| format!("Custom machine response serialization failed: {e}"))
}

#[derive(Debug, Clone, Deserialize)]
struct ExactSessionReq {
    source: String,
    #[serde(flatten)]
    options: ExactSessionOptions,
}

pub fn create_exact_session_from_json(input: &[u8]) -> Result<ExactSimSession, String> {
    let req: ExactSessionReq =
        serde_json::from_slice(input).map_err(|e| format!("Invalid exact session JSON: {e}"))?;
    ExactSimSession::from_source(&req.source, &req.options)
}

#[cfg(target_arch = "wasm32")]
mod abi {
    use super::*;
    use std::alloc::{alloc, dealloc, Layout};
    use std::cell::{Cell, RefCell};

    thread_local! {
        static RESULT_BUF: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
        static EXACT_LAST_BUF: RefCell<Vec<u8>> = const { RefCell::new(Vec::new()) };
        static EXACT_SESSIONS: RefCell<HashMap<u32, ExactSimSession>> = RefCell::new(HashMap::new());
        static NEXT_SESSION_ID: Cell<u32> = const { Cell::new(1) };
    }

    fn set_exact_buf(bytes: Vec<u8>) -> *const u8 {
        EXACT_LAST_BUF.with(|cell| {
            let mut buf = cell.borrow_mut();
            *buf = bytes;
            if buf.is_empty() {
                std::ptr::null()
            } else {
                buf.as_ptr()
            }
        })
    }

    fn set_result(bytes: Vec<u8>) {
        RESULT_BUF.with(|cell| {
            *cell.borrow_mut() = bytes;
        });
    }

    fn finish(res: Result<Vec<u8>, String>) -> i32 {
        match res {
            Ok(bytes) => {
                set_result(bytes);
                0
            }
            Err(msg) => {
                let err_json = serde_json::to_vec(&serde_json::json!({ "error": msg }))
                    .unwrap_or_else(|_| b"{\"error\":\"unknown\"}".to_vec());
                set_result(err_json);
                1
            }
        }
    }

    #[no_mangle]
    pub extern "C" fn clearnc_alloc(len: usize) -> *mut u8 {
        let size = len.max(1);
        let Ok(layout) = Layout::from_size_align(size, 1) else {
            return std::ptr::null_mut();
        };
        unsafe { alloc(layout) }
    }

    #[no_mangle]
    pub extern "C" fn clearnc_free(ptr: *mut u8, len: usize) {
        if ptr.is_null() {
            return;
        }
        let size = len.max(1);
        if let Ok(layout) = Layout::from_size_align(size, 1) {
            unsafe { dealloc(ptr, layout) };
        }
    }

    #[no_mangle]
    pub extern "C" fn clearnc_result_ptr() -> *const u8 {
        RESULT_BUF.with(|cell| cell.borrow().as_ptr())
    }

    #[no_mangle]
    pub extern "C" fn clearnc_result_len() -> usize {
        RESULT_BUF.with(|cell| cell.borrow().len())
    }

    #[no_mangle]
    pub extern "C" fn clearnc_schema() -> i32 {
        finish(schema_json())
    }

    #[no_mangle]
    pub extern "C" fn clearnc_validate(ptr: *const u8, len: usize) -> i32 {
        let slice = if ptr.is_null() || len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(ptr, len) }
        };
        finish(validate_json(slice))
    }

    #[no_mangle]
    pub extern "C" fn clearnc_compile(ptr: *const u8, len: usize) -> i32 {
        let slice = if ptr.is_null() || len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(ptr, len) }
        };
        finish(compile_json(slice))
    }

    #[no_mangle]
    pub extern "C" fn clearnc_simulate(ptr: *const u8, len: usize) -> i32 {
        let slice = if ptr.is_null() || len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(ptr, len) }
        };
        finish(simulate_json(slice))
    }

    #[no_mangle]
    pub extern "C" fn clearnc_certify(ptr: *const u8, len: usize) -> i32 {
        let slice = if ptr.is_null() || len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(ptr, len) }
        };
        finish(certify_json(slice))
    }

    #[no_mangle]
    pub extern "C" fn clearnc_compile_chain(ptr: *const u8, len: usize) -> i32 {
        let slice = if ptr.is_null() || len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(ptr, len) }
        };
        finish(compile_chain_json(slice))
    }

    #[no_mangle]
    pub extern "C" fn clearnc_verify_nc(ptr: *const u8, len: usize) -> i32 {
        let slice = if ptr.is_null() || len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(ptr, len) }
        };
        finish(verify_nc_json(slice))
    }

    #[no_mangle]
    pub extern "C" fn clearnc_register_custom_machine(ptr: *const u8, len: usize) -> i32 {
        let slice = if ptr.is_null() || len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(ptr, len) }
        };
        finish(register_custom_machine_json(slice))
    }

    // ------------------------------------------------------------------------
    // ClearNC v0.25.0 Binary Stateful Exact Playback Session C-ABI
    // ------------------------------------------------------------------------

    #[no_mangle]
    pub extern "C" fn clearnc_exact_session_create(req_ptr: *const u8, req_len: usize) -> u32 {
        let slice = if req_ptr.is_null() || req_len == 0 {
            &[]
        } else {
            unsafe { std::slice::from_raw_parts(req_ptr, req_len) }
        };
        match create_exact_session_from_json(slice) {
            Ok(session) => {
                let setup_count = session.setup_count();
                let id = NEXT_SESSION_ID.with(|cell| {
                    let cur = cell.get().max(1);
                    let next = cur.checked_add(1).unwrap_or(1);
                    cell.set(next);
                    cur
                });
                EXACT_SESSIONS.with(|map| {
                    map.borrow_mut().insert(id, session);
                });
                let meta = serde_json::to_vec(&serde_json::json!({
                    "session_id": id,
                    "setup_count": setup_count
                }))
                .unwrap_or_default();
                set_result(meta);
                id
            }
            Err(msg) => {
                let err_json = serde_json::to_vec(&serde_json::json!({ "error": msg }))
                    .unwrap_or_else(|_| b"{\"error\":\"exact session create failed\"}".to_vec());
                set_result(err_json);
                0
            }
        }
    }

    #[no_mangle]
    pub extern "C" fn clearnc_exact_session_setup_count(session_id: u32) -> u32 {
        EXACT_SESSIONS.with(|map| {
            map.borrow()
                .get(&session_id)
                .map_or(0, |s| s.setup_count() as u32)
        })
    }

    #[no_mangle]
    pub extern "C" fn clearnc_exact_eval_frame(
        session_id: u32,
        setup_idx: u32,
        seg_idx: u32,
        frac: f32,
        include_features: u32,
    ) -> *const u8 {
        let bytes = EXACT_SESSIONS.with(|map| {
            let mut guard = map.borrow_mut();
            match guard.get_mut(&session_id) {
                Some(session) => session.eval_frame(
                    setup_idx as usize,
                    seg_idx as usize,
                    frac,
                    include_features != 0,
                ),
                None => Vec::new(),
            }
        });
        set_exact_buf(bytes)
    }

    #[no_mangle]
    pub extern "C" fn clearnc_exact_step_deviation(
        session_id: u32,
        setup_idx: u32,
        seg_idx: u32,
        step_tris_ptr: *const f32,
        step_tris_floats: usize,
        tol_mm: f32,
    ) -> *const u8 {
        let step_tris_vec: Vec<f32> = if step_tris_ptr.is_null() || step_tris_floats == 0 {
            Vec::new()
        } else {
            let byte_len = step_tris_floats.saturating_mul(4);
            let raw_bytes = unsafe { std::slice::from_raw_parts(step_tris_ptr as *const u8, byte_len) };
            let mut out = Vec::with_capacity(step_tris_floats);
            for chunk in raw_bytes.chunks_exact(4) {
                out.push(f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]));
            }
            out
        };
        let bytes = EXACT_SESSIONS.with(|map| {
            let mut guard = map.borrow_mut();
            match guard.get_mut(&session_id) {
                Some(session) => session.compute_step_deviation_3d(
                    setup_idx as usize,
                    seg_idx as usize,
                    &step_tris_vec,
                    tol_mm,
                ),
                None => Vec::new(),
            }
        });
        set_exact_buf(bytes)
    }

    #[no_mangle]
    pub extern "C" fn clearnc_exact_last_len() -> usize {
        EXACT_LAST_BUF.with(|cell| cell.borrow().len())
    }

    #[no_mangle]
    pub extern "C" fn clearnc_exact_session_free(session_id: u32) {
        EXACT_SESSIONS.with(|map| {
            map.borrow_mut().remove(&session_id);
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    #[test]
    fn wasm_json_dispatchers_match_http_api_shapes() {
        let s_bytes = schema_json().unwrap();
        let s_val: serde_json::Value = serde_json::from_slice(&s_bytes).unwrap();
        assert_eq!(s_val["spec_version"], "v1");
        assert!(s_val["operations"].as_array().unwrap().len() >= 29);

        let src = std::fs::read_to_string(
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/sensor_bracket_mill3.cnc"),
        )
        .unwrap();

        let v_req = serde_json::to_vec(&serde_json::json!({ "source": src })).unwrap();
        let v_val: serde_json::Value = serde_json::from_slice(&validate_json(&v_req).unwrap()).unwrap();
        assert_eq!(v_val["ok"], true);
        assert_eq!(v_val["program_name"], "Sensor_Bracket_VMC");
        assert_eq!(v_val["setups"].as_array().unwrap().len(), 2);

        let c_req = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": "mitsubishi_m80",
            "optimize_tool_changes": true
        }))
        .unwrap();
        let c_val: serde_json::Value = serde_json::from_slice(&compile_json(&c_req).unwrap()).unwrap();
        assert_eq!(c_val["ok"], true);
        assert_eq!(c_val["optimization"]["tool_changes_before"], 32);
        assert_eq!(c_val["optimization"]["tool_changes_after"], 9);
        assert_eq!(c_val["simulation"]["collision_count"], 0);
        assert!(c_val["setup_card"]["program_name"].as_str() == Some("Sensor_Bracket_VMC"));
        assert!(!c_val["setup_card"]["tools"].as_array().unwrap().is_empty());

        let prove_req = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": "mitsubishi_m80",
            "optimize_tool_changes": true,
            "prove_mode": true
        }))
        .unwrap();
        let prove_val: serde_json::Value =
            serde_json::from_slice(&compile_json(&prove_req).unwrap()).unwrap();
        assert_eq!(prove_val["ok"], true);
        assert_eq!(prove_val["setup_card"]["prove_mode"], true);
        assert_eq!(prove_val["setup_card"]["safe_restart_blocks"], true);
        let prove_nc1 = prove_val["gcode"]["setup_1"].as_str().unwrap();
        assert!(prove_nc1.contains("FIRST-ARTICLE PROVING MODE"));
        assert!(prove_nc1.contains("N100 G17 G21 G40 G49 G80 G90 G94"));
        assert!(prove_nc1.contains("PROVE CHECK: Z-APPROACH TO Z"));

        let ts_req = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": "mitsubishi_m80",
            "tool_setup": {
                "include_all_tools": true,
                "tool_referenced_overrides": { "fm": true }
            }
        }))
        .unwrap();
        let ts_val: serde_json::Value =
            serde_json::from_slice(&compile_json(&ts_req).unwrap()).unwrap();
        assert_eq!(ts_val["ok"], true);
        let ts_nc = ts_val["tool_setup_gcode"].as_str().expect("wasm tool_setup_gcode");
        assert!(!ts_nc.contains("T1 M06 (FM)"), "wasm override must skip fm");

        let sim_val: serde_json::Value = serde_json::from_slice(&simulate_json(&v_req).unwrap()).unwrap();
        assert_eq!(sim_val["ok"], true);
        assert_eq!(sim_val["simulation"]["flavor"], "mill_3axis");
        assert_eq!(sim_val["optimization"]["tool_changes_saved"], 23);

        let cert_val: serde_json::Value = serde_json::from_slice(&certify_json(&c_req).unwrap()).unwrap();
        assert_eq!(cert_val["ok"], true);
        assert_eq!(cert_val["status"], "certified");
        assert_eq!(cert_val["engine"], "wasm_safety_gate");
        assert_eq!(cert_val["flavor"], "mill_3axis");
        assert_eq!(cert_val["sections_checked"], 2);
        assert!(!cert_val["invariants_verified"].as_array().unwrap().is_empty());

        let vnc_req = serde_json::to_vec(&serde_json::json!({
            "gcode": "O2001\nG90 G21 G17\nT01 M06\nS6000 M03\nG00 G43 H01 Z25.\nG00 X0. Y0.\nG01 Z-2. F400.\nG01 X20. F800.\nG00 Z25.\nM05\nG91 G28 Z0.\nG90\nM30\n",
            "controller": "fanuc_mill",
            "flavor": "mill_3axis",
            "stock": { "form": "block", "size": [100.0, 80.0, 20.0] },
            "tools": [{ "t": 1, "h": 1, "d": 1, "tool_type": "flat_end_mill", "dia_mm": 10.0, "flute_len_mm": 22.0, "reach_mm": 35.0, "center_cutting": true }]
        }))
        .unwrap();
        let vnc_val: serde_json::Value =
            serde_json::from_slice(&verify_nc_json(&vnc_req).unwrap()).unwrap();
        assert_eq!(vnc_val["ok"], true, "verify_nc_json failed: {vnc_val}");
        assert_eq!(vnc_val["sim_collisions_total"], 0);
    }

    #[test]
    fn register_custom_machine_appears_in_schema_and_compiles() {
        let mut base_profile = crate::machines::resolve_machine("mitsubishi_m80").unwrap();
        base_profile.id = "custom_wasm_vmc_9000".into();
        base_profile.name = "Custom WASM Test VMC-9000".into();
        base_profile.default = false;
        let payload = serde_json::to_vec(&serde_json::json!({ "profile": base_profile })).unwrap();

        let reg_bytes = register_custom_machine_json(&payload).unwrap();
        let reg_val: serde_json::Value = serde_json::from_slice(&reg_bytes).unwrap();
        assert_eq!(reg_val["ok"], true);
        assert_eq!(reg_val["registered"][0]["id"], "custom_wasm_vmc_9000");
        assert!(
            reg_val["total_machines"].as_u64().unwrap()
                > crate::machines::builtin_machines().len() as u64
                || crate::machines::custom_machines().iter().any(|m| m.id == "custom_wasm_vmc_9000")
        );

        let schema_val: serde_json::Value = serde_json::from_slice(&schema_json().unwrap()).unwrap();
        let mill_ctrls = schema_val["controllers"]["mill_3axis"].as_array().unwrap();
        assert!(
            mill_ctrls.iter().any(|c| c["id"] == "custom_wasm_vmc_9000"),
            "custom machine must appear in schema controllers"
        );

        let src = std::fs::read_to_string(
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/sensor_bracket_mill3.cnc"),
        )
        .unwrap();
        let c_req = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": "custom_wasm_vmc_9000",
        }))
        .unwrap();
        let c_val: serde_json::Value = serde_json::from_slice(&compile_json(&c_req).unwrap()).unwrap();
        assert_eq!(c_val["ok"], true, "compile with custom machine failed: {c_val}");
        assert_eq!(c_val["controller"], "custom_wasm_vmc_9000");
    }
}
