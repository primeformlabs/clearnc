//! ClearNC standalone pure-Rust compiler, static safety validator,
//! 2.5D/3D crash simulator, typed AST builder, and production post-processor library.

#![cfg_attr(not(all(feature = "wasm", target_arch = "wasm32")), forbid(unsafe_code))]

pub mod adaptive_mill;
#[cfg(not(target_arch = "wasm32"))]
pub mod agent_cli;
pub mod ast;
pub mod auto_params;
pub mod builder;
pub mod cad_csg3d;
pub mod certify;
pub mod chain;
pub mod compiler_lathe;
pub mod compiler_mill3;
pub mod compiler_mill5;
pub mod compiler_millturn;
pub mod cutting_physics;
pub mod cycle_opt;
pub mod datum_frame;
pub mod diagnostics;
pub mod engrave_tslot;
pub mod exact_bool3d;
pub mod exact_geom2d;
pub mod exact_session;
pub mod exact_zstack;
pub mod expander;
pub mod gcode_sanitize;
pub mod gcode_verify;
pub mod geom2d;
pub mod gouge_verify;
pub mod hole_opt;
pub mod inprocess_probe;
pub mod ipw25d;
pub mod lathe_opt;
pub mod lathe_path;
pub mod lexer;
pub mod machines;
#[cfg(not(target_arch = "wasm32"))]
pub mod mcp;
pub mod motion;
pub mod multi_tool_planner;
pub mod op2_stock_clip;
pub mod optimizer;
pub mod parser;
pub mod path_smoothing;
pub mod post_lathe;
pub mod post_mill3;
pub mod post_mill5;
pub mod post_millturn;
pub mod post_tool_setup;
pub mod pretty;
pub mod process_health;
pub mod profile_opt;
pub mod rest_stock2d;
pub mod schema;
#[cfg(all(feature = "serve", not(target_arch = "wasm32")))]
pub mod serve;
pub mod setup_card;
pub mod setup_opt;
pub mod simulate;
pub mod simulate_mill5;
pub mod simulate_millturn;
pub mod surf3d_opt;
pub mod thread_mill;
pub mod turning_geom;
pub mod units;
pub mod validator;
pub mod vector_font;
pub mod volumetric_mill3;
#[cfg(feature = "wasm")]
pub mod wasm;
pub mod workholding_stages;

use std::collections::{BTreeMap, HashMap};

use serde::{Deserialize, Serialize};

pub use ast::ProgramAst;
pub use auto_params::{
    audit_program_defaults, audit_program_defaults_with_context, AutoAppliedParam,
    AutoDefaultsAudit, AutoDerivedField, AutoDerivedOp, ExplicitParamDiff, OpDefaultsAudit,
    StepDefaultsSuggestion,
};
pub use builder::{
    expr, transform, OpBuilder, ProfileBuilder, ProgramBuilder, RawMove, SetupBuilder, StepBuilder,
    ToolBuilder,
};
pub use certify::{
    certify_program, certify_tool_setup_nc, check_tool_setup_wasm, format_human_certificate,
    invariants_for_flavor, tool_setup_dialect_cli, tool_setup_invariant, CertificationFailure,
    CertificationReport, CertifyExecOptions, CertifyRequest, ContextLine, GcodeOverride,
    ToolSetupCertConfig, ToolSetupSlotSpec, VerifiedInvariant, ENGINE_LEAN4, ENGINE_WASM,
};
pub use diagnostics::{Diagnostic, Severity, SourceSpan, ValidationReport};
pub use expander::ExpandedProgram;
pub use gcode_sanitize::{
    audit_gcode_controller_compliance, normalize_gcode_crlf, sanitize_comment_body,
    sanitize_controller_filename, sanitize_line_in_place, sanitize_lines_in_place,
    wrap_comment_lines, CommentStyle, ComplianceViolationKind, ControllerGcodeLimits,
    GcodeComplianceIssue,
};
pub use gcode_verify::{
    verify_compiled_gcode, verify_compiled_gcode_with_options, verify_lathe_gcode,
    verify_lathe_gcode_with_options, verify_mill5_gcode, verify_mill_gcode,
    verify_mill_gcode_with_options, verify_millturn_gcode, verify_tool_setup_gcode,
    verify_tool_setup_gcode_with_tooling, DialectSyntax, GcodeCompareSummary,
    GcodeDivergence, GcodeProgramSummary, GcodeSetupCompare, GcodeVerificationReport,
    GcodeVerifyIssue, PartGougeFinding, COMPARE_TOL_MM,
};
pub use geom2d::PolyVertex;
pub use machines::{
    builtin_machines, default_machine_id, machines_for_flavor, resolve_machine,
    resolve_machine_for_flavor, validate_machine_profile, CertificationTier, ControllerDialect,
    CustomMachineHooks, MachineKinematics, MachineOptions, MachineProfile, RigidTapStyle,
    SafeHomeStyle,
};
pub use motion::{
    inverse_transform_xy_for_flip, is_flip_about_y, is_side_axis, normalize_flip_mode,
    normalize_flip_mode_or_default, normalize_orient_mode, orient_to_axis, setup_local_extents,
    setup_stock_dims, tooling_map_from_pockets, transform_xy_for_flip, CompileOptions,
    LathePostOptions, Mill3PostOptions, Mill5PostOptions, MillTurnPostOptions, MotionPlan, Move,
    SetupFaceMapping, SetupMotion, SoftJawSpec, SourceMap, ThreadCycleMode, ToolSetupOptions,
    ToolSlot, ToolingMap, TraceEntry,
    CANONICAL_FLIP_MODES, CANONICAL_ORIENT_MODES,
};
pub use multi_tool_planner::{
    MultiToolDispatchEntry, MultiToolPlanSummary, MultiToolPolicy, MultiToolSkipEntry,
};
pub use optimizer::{optimize_program, OptimizationSummary};
pub use parser::{parse, ParseError};
pub use pretty::format_program;
pub use process_health::{
    evaluate_process_health, EditableFields, ParamGauge, ParamPreset, ParamPresets,
    ProcessHealthOp, ProcessHealthReport,
};
pub use schema::{build_schema, ClearncSchema, ControllerSchema, OperationSchema, ParamSchema, TransformSchema};
pub use setup_card::{
    generate_setup_card, ClampLayoutCard, InspectionCheckpoint, ParallelSupportCard,
    PreFlightSetupCard, SetupCard, SetupDatumCard, StockSetupSummary, SwapCheckpointCard,
    ToolCribEntry, WorkholdingStageCard,
};
pub use simulate::{
    simulate_program, simulate_program_with_lathe_context, simulate_program_with_resolution,
    SimCollision, SimResolution, SimSegment, SimulationResult, TailstockSimEvent,
};
pub use units::{Dimension, Quantity};

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(untagged)]
pub enum CompiledGcode {
    Single(String),
    Setups(BTreeMap<String, String>),
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct CompileResult {
    pub ok: bool,
    pub program_name: Option<String>,
    pub flavor: Option<String>,
    pub controller: Option<String>,
    pub estimated_cycle_seconds: Option<f64>,
    pub validation: ValidationReport,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gcode: Option<CompiledGcode>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tool_setup_gcode: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_map: Option<SourceMap>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub motion_plan: Option<MotionPlan>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub simulation: Option<SimulationResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimization: Option<OptimizationSummary>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_verification: Option<GcodeVerificationReport>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub process_health: Option<ProcessHealthReport>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub auto_derived_ops: Vec<AutoDerivedOp>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub auto_defaults_audit: Option<AutoDefaultsAudit>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_card: Option<PreFlightSetupCard>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub multi_tool_plans: Vec<MultiToolPlanSummary>,
}

/// Validate a [`ProgramAst`] directly in memory without reparsing text.
pub fn validate_ast(ast: &ProgramAst) -> (ValidationReport, ExpandedProgram) {
    validate_ast_for_controller(ast, None)
}

pub fn validate_ast_for_controller(
    ast: &ProgramAst,
    controller: Option<&str>,
) -> (ValidationReport, ExpandedProgram) {
    let (report, expanded, _, _, _) = validate_ast_for_controller_with_auto(ast, controller);
    (report, expanded)
}

fn validate_ast_for_controller_with_auto(
    ast: &ProgramAst,
    controller: Option<&str>,
) -> (
    ValidationReport,
    ExpandedProgram,
    Vec<AutoDerivedOp>,
    Option<AutoDefaultsAudit>,
    Vec<MultiToolPlanSummary>,
) {
    let mut report = ValidationReport::default();
    let mut expanded = expander::expand_program(ast, &mut report);
    let machine = controller.and_then(machines::resolve_machine_with_custom);
    let multi_tool_plans =
        multi_tool_planner::plan_multi_tool_ops(&mut expanded, machine.as_ref(), &mut report);
    let pre_auto = expanded.clone();
    let auto_ops = auto_params::apply_auto_params(&mut expanded, machine.as_ref());
    let defaults_audit = auto_params::audit_program_defaults_with_context(
        &pre_auto,
        Some(ast),
        machine.as_ref(),
        Some(&auto_ops),
    );
    validator::validate_program_for_machine(&expanded, machine.as_ref(), &mut report);
    expanded.strip_span_metadata();
    (report, expanded, auto_ops, Some(defaults_audit), multi_tool_plans)
}

pub fn validate_source(source: &str) -> (ValidationReport, Option<ExpandedProgram>) {
    validate_source_for_controller(source, None)
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FastCheckReport {
    pub ok: bool,
    pub program_name: Option<String>,
    pub flavor: Option<String>,
    pub controller: Option<String>,
    pub validation: ValidationReport,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub auto_derived_ops: Vec<AutoDerivedOp>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub multi_tool_plans: Vec<MultiToolPlanSummary>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub process_health: Option<ProcessHealthReport>,
}

pub fn check_source_fast(source: &str, controller: Option<&str>) -> FastCheckReport {
    let mut report = ValidationReport::default();
    let ast = match parser::parse_with_hint(source) {
        Ok(a) => a,
        Err((e, hint)) => {
            report.add_error("CNC-SYN", "syntax_error", e.message, Some(e.span), None, None, hint.as_deref());
            return FastCheckReport {
                ok: false,
                program_name: None,
                flavor: None,
                controller: controller.map(str::to_string),
                validation: report,
                auto_derived_ops: Vec::new(),
                multi_tool_plans: Vec::new(),
                process_health: None,
            };
        }
    };
    let mut expanded = expander::expand_program(&ast, &mut report);
    let machine = controller.and_then(machines::resolve_machine_with_custom);
    let multi_tool_plans =
        multi_tool_planner::plan_multi_tool_ops(&mut expanded, machine.as_ref(), &mut report);
    let auto_derived_ops = auto_params::apply_auto_params(&mut expanded, machine.as_ref());
    validator::validate_program_for_machine(&expanded, machine.as_ref(), &mut report);
    let process_health = Some(process_health::evaluate_process_health(
        &expanded,
        machine.as_ref(),
        None,
    ));
    FastCheckReport {
        ok: report.ok(),
        program_name: Some(expanded.name),
        flavor: Some(expanded.flavor),
        controller: machine
            .as_ref()
            .map(|m| m.id.clone())
            .or_else(|| controller.map(str::to_string)),
        validation: report,
        auto_derived_ops,
        multi_tool_plans,
        process_health,
    }
}

pub fn validate_source_for_controller(
    source: &str,
    controller: Option<&str>,
) -> (ValidationReport, Option<ExpandedProgram>) {
    let mut report = ValidationReport::default();
    let ast = match parser::parse_with_hint(source) {
        Ok(a) => a,
        Err((e, hint)) => {
            report.add_error("CNC-SYN", "syntax_error", e.message, Some(e.span), None, None, hint.as_deref());
            return (report, None);
        }
    };
    let mut expanded = expander::expand_program(&ast, &mut report);
    let machine = controller.and_then(machines::resolve_machine_with_custom);
    let _ = multi_tool_planner::plan_multi_tool_ops(&mut expanded, machine.as_ref(), &mut report);
    let _ = auto_params::apply_auto_params(&mut expanded, machine.as_ref());
    validator::validate_program_for_machine(&expanded, machine.as_ref(), &mut report);
    expanded.strip_span_metadata();
    (report, Some(expanded))
}

fn validate_source_for_controller_with_auto(
    source: &str,
    controller: Option<&str>,
) -> (
    ValidationReport,
    Option<ExpandedProgram>,
    Vec<AutoDerivedOp>,
    Option<AutoDefaultsAudit>,
    Vec<MultiToolPlanSummary>,
) {
    let mut report = ValidationReport::default();
    let ast = match parser::parse_with_hint(source) {
        Ok(a) => a,
        Err((e, hint)) => {
            report.add_error("CNC-SYN", "syntax_error", e.message, Some(e.span), None, None, hint.as_deref());
            return (report, None, Vec::new(), None, Vec::new());
        }
    };
    let mut expanded = expander::expand_program(&ast, &mut report);
    let machine = controller.and_then(machines::resolve_machine_with_custom);
    let multi_tool_plans =
        multi_tool_planner::plan_multi_tool_ops(&mut expanded, machine.as_ref(), &mut report);
    let pre_auto = expanded.clone();
    let auto_ops = auto_params::apply_auto_params(&mut expanded, machine.as_ref());
    let defaults_audit = auto_params::audit_program_defaults_with_context(
        &pre_auto,
        Some(&ast),
        machine.as_ref(),
        Some(&auto_ops),
    );
    validator::validate_program_for_machine(&expanded, machine.as_ref(), &mut report);
    expanded.strip_span_metadata();
    (report, Some(expanded), auto_ops, Some(defaults_audit), multi_tool_plans)
}

pub fn simulate_ast(
    ast: &ProgramAst,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
) -> (
    ValidationReport,
    Option<SimulationResult>,
    ExpandedProgram,
    Option<OptimizationSummary>,
) {
    let (mut report, expanded) = validate_ast(ast);
    if expanded.setups.is_empty()
        || !matches!(expanded.flavor.as_str(), "lathe" | "mill_3axis" | "mill_5axis" | "mill_turn")
    {
        return (report, None, expanded, None);
    }
    let staged = workholding_stages::distribute_multistage_program(&expanded);
    let (optimized, opt_summary) = optimizer::optimize_program(&staged, optimize_tool_changes);
    let mut plan = if optimized.flavor == "lathe" {
        compiler_lathe::compile_lathe(&optimized)
    } else if optimized.flavor == "mill_5axis" {
        compiler_mill5::compile_mill5(&optimized)
    } else if optimized.flavor == "mill_turn" {
        compiler_millturn::compile_millturn(&optimized)
    } else {
        compiler_mill3::compile_mill3(&optimized)
    };
    if optimized.flavor == "mill_3axis" {
        path_smoothing::optimize_mill3_plan(&mut plan, &optimized);
    }
    let sim = simulate::simulate_program_with_resolution(&optimized, &plan, SimResolution::from_opt(resolution));
    sim.append_diagnostics(&mut report);
    (report, Some(sim), optimized, Some(opt_summary))
}

pub fn simulate_source(source: &str) -> (ValidationReport, Option<SimulationResult>, Option<ExpandedProgram>) {
    let (report, sim, exp, _) = simulate_source_with_options(source, None);
    (report, sim, exp)
}

pub fn simulate_source_with_options(
    source: &str,
    optimize_tool_changes: Option<bool>,
) -> (
    ValidationReport,
    Option<SimulationResult>,
    Option<ExpandedProgram>,
    Option<OptimizationSummary>,
) {
    simulate_source_full(source, optimize_tool_changes, None)
}

pub fn simulate_source_full(
    source: &str,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
) -> (
    ValidationReport,
    Option<SimulationResult>,
    Option<ExpandedProgram>,
    Option<OptimizationSummary>,
) {
    simulate_source_with_all_options(source, optimize_tool_changes, resolution, None)
}

pub fn simulate_source_with_all_options(
    source: &str,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
    has_probe: Option<bool>,
) -> (
    ValidationReport,
    Option<SimulationResult>,
    Option<ExpandedProgram>,
    Option<OptimizationSummary>,
) {
    simulate_source_with_pickup_mode(source, optimize_tool_changes, resolution, has_probe, None)
}

pub fn simulate_source_with_pickup_mode(
    source: &str,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
    has_probe: Option<bool>,
    pickup_mode: Option<&str>,
) -> (
    ValidationReport,
    Option<SimulationResult>,
    Option<ExpandedProgram>,
    Option<OptimizationSummary>,
) {
    let (report, sim, exp, opt, _) = simulate_source_with_pickup_mode_and_plans(
        source,
        optimize_tool_changes,
        resolution,
        has_probe,
        pickup_mode,
    );
    (report, sim, exp, opt)
}

pub fn simulate_source_with_pickup_mode_and_plans(
    source: &str,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
    has_probe: Option<bool>,
    pickup_mode: Option<&str>,
) -> (
    ValidationReport,
    Option<SimulationResult>,
    Option<ExpandedProgram>,
    Option<OptimizationSummary>,
    Vec<MultiToolPlanSummary>,
) {
    let (mut report, expanded_opt, _, _, multi_tool_plans) =
        validate_source_for_controller_with_auto(source, None);
    let Some(expanded) = expanded_opt else {
        return (report, None, None, None, multi_tool_plans);
    };
    if expanded.setups.is_empty()
        || !matches!(expanded.flavor.as_str(), "lathe" | "mill_3axis" | "mill_5axis" | "mill_turn")
    {
        return (report, None, Some(expanded), None, multi_tool_plans);
    }
    let staged = workholding_stages::distribute_multistage_program(&expanded);
    let (optimized, opt_summary) = optimizer::optimize_program(&staged, optimize_tool_changes);
    let mut plan = if optimized.flavor == "lathe" {
        let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
        compiler_lathe::compile_lathe_with_options(&optimized, None, mode)
    } else if optimized.flavor == "mill_5axis" {
        let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
        compiler_mill5::compile_mill5_with_pickup_mode(&optimized, mode)
    } else if optimized.flavor == "mill_turn" {
        let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
        compiler_millturn::compile_millturn_with_options(&optimized, mode)
    } else {
        let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
        compiler_mill3::compile_mill3_with_pickup_mode(&optimized, mode)
    };
    if optimized.flavor == "mill_3axis" {
        path_smoothing::optimize_mill3_plan(&mut plan, &optimized);
    }
    let sim = simulate::simulate_program_with_resolution(&optimized, &plan, SimResolution::from_opt(resolution));
    sim.append_diagnostics(&mut report);
    (report, Some(sim), Some(optimized), Some(opt_summary), multi_tool_plans)
}

pub fn compile_program(
    source: &str,
    controller: Option<&str>,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: Option<u32>,
) -> CompileResult {
    compile_program_with_all_options(source, controller, tooling_map, program_number, None, None, None)
}

pub fn compile_program_with_options(
    source: &str,
    controller: Option<&str>,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: Option<u32>,
    optimize_tool_changes: Option<bool>,
) -> CompileResult {
    compile_program_with_all_options(
        source,
        controller,
        tooling_map,
        program_number,
        optimize_tool_changes,
        None,
        None,
    )
}

pub fn compile_program_full(
    source: &str,
    controller: Option<&str>,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: Option<u32>,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
) -> CompileResult {
    compile_program_with_all_options(
        source,
        controller,
        tooling_map,
        program_number,
        optimize_tool_changes,
        resolution,
        None,
    )
}

pub fn compile_program_with_all_options(
    source: &str,
    controller: Option<&str>,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: Option<u32>,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
    has_probe: Option<bool>,
) -> CompileResult {
    compile_program_with_pickup_mode(
        source,
        controller,
        tooling_map,
        program_number,
        optimize_tool_changes,
        resolution,
        has_probe,
        None,
    )
}

/// Compile a [`ProgramAst`] directly in memory with full v2 [`CompileOptions`]
/// (decoupled T/H/D `ToolingMap`, `G52` shifts, `G76` threading, soft-jaw sub-programs, etc.).
pub fn compile_ast(ast: &ProgramAst, options: &CompileOptions) -> CompileResult {
    let (report, expanded, auto_ops, auto_defaults_audit, multi_tool_plans) =
        validate_ast_for_controller_with_auto(ast, options.controller.as_deref());
    compile_expanded(
        expanded,
        report,
        auto_ops,
        auto_defaults_audit,
        multi_tool_plans,
        options,
        None,
        None,
    )
}

/// Compile ClearNC source text with full v2 [`CompileOptions`].
pub fn compile_program_with_config(source: &str, options: &CompileOptions) -> CompileResult {
    compile_program_with_config_and_pickup(source, options, None, None)
}

/// Compile ClearNC source text with full v2 [`CompileOptions`] plus optional probe/pickup mode.
pub fn compile_program_with_config_and_pickup(
    source: &str,
    options: &CompileOptions,
    has_probe: Option<bool>,
    pickup_mode: Option<&str>,
) -> CompileResult {
    let (report, expanded_opt, auto_ops, auto_defaults_audit, multi_tool_plans) =
        validate_source_for_controller_with_auto(source, options.controller.as_deref());
    let Some(expanded) = expanded_opt else {
        return CompileResult {
            ok: false,
            program_name: None,
            flavor: None,
            controller: None,
            estimated_cycle_seconds: None,
            validation: report,
            gcode: None,
            tool_setup_gcode: None,
            source_map: None,
            motion_plan: None,
            simulation: None,
            optimization: None,
            gcode_verification: None,
            process_health: None,
            auto_derived_ops: Vec::new(),
            auto_defaults_audit: None,
            setup_card: None,
            multi_tool_plans,
        };
    };
    compile_expanded(
        expanded,
        report,
        auto_ops,
        auto_defaults_audit,
        multi_tool_plans,
        options,
        has_probe,
        pickup_mode,
    )
}

#[allow(clippy::too_many_arguments)]
pub fn compile_program_with_pickup_mode(
    source: &str,
    controller: Option<&str>,
    tooling_map: Option<&HashMap<String, usize>>,
    program_number: Option<u32>,
    optimize_tool_changes: Option<bool>,
    resolution: Option<&str>,
    has_probe: Option<bool>,
    pickup_mode: Option<&str>,
) -> CompileResult {
    let opts = CompileOptions {
        controller: controller.map(str::to_string),
        tooling_map: tooling_map.map(tooling_map_from_pockets),
        program_number,
        optimize_tool_changes,
        resolution: resolution.map(str::to_string),
        mill3_post: Mill3PostOptions {
            flip_arcs_on_neg_z: false,
            ..Default::default()
        },
        lathe_post: LathePostOptions::default(),
        mill5_post: Default::default(),
        millturn_post: Default::default(),
        tool_setup: ToolSetupOptions::default(),
    };
    compile_program_with_config_and_pickup(source, &opts, has_probe, pickup_mode)
}

/// The 3-axis post writes probe and guided-macro pickups as Fanuc Macro B (`#5021`, `G10 L2`,
/// `G68 R#189`) and Renishaw `G65 P98xx` cycles for every dialect. Siemens and Okuma controls run
/// neither (the 5-axis post has native CYCLE977 / CALL OO10 cycles; the 3-axis post does not), so
/// when a mill3 plan holds such a pickup on those dialects this warns and returns the manual
/// (M00 checklist) mode to recompile with.
fn macro_free_pickup(
    plan: &motion::MotionPlan,
    mode: compiler_mill3::PickupMode,
    machine: Option<&machines::MachineProfile>,
    report: &mut ValidationReport,
) -> Option<compiler_mill3::PickupMode> {
    use compiler_mill3::PickupMode;
    use machines::ControllerDialect;
    if mode == PickupMode::Manual {
        return None;
    }
    let m = machine?;
    if !matches!(m.dialect, ControllerDialect::Siemens840d | ControllerDialect::OkumaOsp) {
        return None;
    }
    let uses_probe = plan.setups.iter().flat_map(|s| &s.moves).any(|mv| {
        mv.kind == "probe"
            || (mv.kind == "pause" && mv.meta["mode"].as_str() == Some("probe"))
    });
    let uses_guided = plan.setups.iter().flat_map(|s| &s.moves).any(|mv| {
        mv.kind == "pause" && mv.meta["mode"].as_str() == Some("guided_macro")
    });
    if !uses_probe && !uses_guided {
        return None;
    }
    let requested = if uses_probe { "Probe" } else { "Guided-macro" };
    report.add_warning(
        "CNC-GC07",
        "pickup_macro_unsupported_dialect",
        format!(
            "{requested} pickup posts Fanuc Macro B / Renishaw G65 cycles, which {} ({}) cannot run. Using the manual pickup (M00 checklist) instead.",
            m.header_label(),
            m.dialect.as_str()
        ),
        None,
        None,
        None,
        Some("Set the work offset at the M00 by hand, or post probe and guided-macro pickups to a Fanuc-macro controller."),
    );
    Some(PickupMode::Manual)
}

#[allow(clippy::too_many_arguments)]
fn compile_expanded(
    expanded: ExpandedProgram,
    report: ValidationReport,
    auto_derived_ops: Vec<AutoDerivedOp>,
    auto_defaults_audit: Option<AutoDefaultsAudit>,
    multi_tool_plans: Vec<MultiToolPlanSummary>,
    options: &CompileOptions,
    has_probe: Option<bool>,
    pickup_mode: Option<&str>,
) -> CompileResult {
    compile_expanded_with_upstream(
        expanded,
        report,
        auto_derived_ops,
        auto_defaults_audit,
        multi_tool_plans,
        options,
        has_probe,
        pickup_mode,
        None,
    )
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn compile_expanded_with_upstream(
    expanded: ExpandedProgram,
    mut report: ValidationReport,
    auto_derived_ops: Vec<AutoDerivedOp>,
    auto_defaults_audit: Option<AutoDefaultsAudit>,
    multi_tool_plans: Vec<MultiToolPlanSummary>,
    options: &CompileOptions,
    has_probe: Option<bool>,
    pickup_mode: Option<&str>,
    upstream_revolved: Option<&turning_geom::RevolvedBlankSpec>,
) -> CompileResult {
    let sim_res = SimResolution::from_opt(options.resolution.as_deref());
    let controller = options
        .controller
        .as_deref()
        .map(str::trim)
        .filter(|s| !s.is_empty());
    let pocket_map_legacy: Option<HashMap<String, usize>> = options.tooling_map.as_ref().map(|m| {
        m.iter()
            .map(|(k, slot)| (k.clone(), slot.tool_number))
            .collect()
    });

    match expanded.flavor.as_str() {
        "lathe" => {
            let ctrl = controller.unwrap_or("syntec_22ta");
            let machine = machines::resolve_machine_with_custom(ctrl);
            let (optimized, opt_summary) =
                optimizer::optimize_program(&expanded, options.optimize_tool_changes);
            let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
            let mut plan = compiler_lathe::compile_lathe_with_options(&optimized, machine.as_ref(), mode);
            auto_params::annotate_motion_plan(&auto_derived_ops, &mut plan);
            validator::validate_resolved_tool_slots(&plan, options.tooling_map.as_ref(), &mut report);
            let est = plan.estimate_cycle_seconds(15000.0, 6.0);
            let mut health_report = process_health::evaluate_process_health(
                &optimized,
                machine.as_ref(),
                Some(&plan),
            );
            auto_params::attach_to_process_health(&auto_derived_ops, &mut health_report);
            let health = Some(health_report);
            let sim = if optimized.setups.is_empty() {
                None
            } else {
                let s = simulate::simulate_program_with_upstream_revolved(
                    &optimized,
                    &plan,
                    sim_res,
                    Some(ctrl),
                    Some(&options.lathe_post),
                    upstream_revolved,
                );
                s.append_diagnostics(&mut report);
                Some(s)
            };
            if !report.ok() {
                let card = Some(setup_card::generate_setup_card(
                    &optimized,
                    &plan,
                    ctrl,
                    options.tooling_map.as_ref(),
                    est,
                    &options.mill3_post,
                ));
                return CompileResult {
                    ok: false,
                    program_name: Some(optimized.name),
                    flavor: Some(optimized.flavor),
                    controller: Some(ctrl.into()),
                    estimated_cycle_seconds: Some(est),
                    validation: report,
                    gcode: None,
                    tool_setup_gcode: None,
                    source_map: None,
                    motion_plan: Some(plan),
                    simulation: sim,
                    optimization: Some(opt_summary),
                    gcode_verification: None,
                    process_health: health,
                    auto_derived_ops,
                    auto_defaults_audit,
                    setup_card: card,
                    multi_tool_plans,
                };
            }
            let post_res = if options.lathe_post.split_setups {
                post_lathe::post_lathe_setups(
                    &plan,
                    ctrl,
                    options.tooling_map.as_ref(),
                    options.program_number.unwrap_or(5001),
                    &options.lathe_post,
                )
                .map(|(m, sm)| (CompiledGcode::Setups(m), sm))
            } else {
                post_lathe::post_lathe_with_options(
                    &plan,
                    ctrl,
                    options.tooling_map.as_ref(),
                    options.program_number.unwrap_or(5001),
                    &options.lathe_post,
                )
                .map(|(nc, sm)| (CompiledGcode::Single(nc), sm))
            };
            match post_res {
                Ok((gcode, smap)) => {
                    let mut gc_verify = gcode_verify::verify_compiled_gcode_with_plan_sim(
                        &optimized,
                        &plan,
                        &gcode,
                        ctrl,
                        options.tooling_map.as_ref(),
                        &options.mill3_post,
                        &options.lathe_post,
                        sim_res,
                        sim.as_ref(),
                    );
                    let tool_setup_gcode = post_tool_setup::generate_tool_setup_gcode(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        options.program_number.unwrap_or(5001),
                        mode,
                        &options.tool_setup,
                    );
                    if let Some(ref ts_gcode) = tool_setup_gcode {
                        if let Some(resolved_m) = machine
                            .clone()
                            .or_else(|| machines::resolve_machine_for_flavor(ctrl, &optimized.flavor).ok())
                        {
                            let (ts_summary, ts_issues) = gcode_verify::verify_tool_setup_gcode_with_tooling(
                                ts_gcode,
                                &optimized,
                                &plan,
                                &resolved_m,
                                options.tooling_map.as_ref(),
                            );
                            gc_verify.merge_program_result(ts_summary, ts_issues);
                        }
                    }
                    if !gc_verify.ok {
                        gc_verify.append_diagnostics(&mut report);
                    }
                    let ok = report.ok() && gc_verify.ok;
                    let card = Some(setup_card::generate_setup_card(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        est,
                        &options.mill3_post,
                    ));
                    CompileResult {
                        ok,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: Some(gcode),
                        tool_setup_gcode,
                        source_map: Some(smap),
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: Some(gc_verify),
                        process_health: health,
                        auto_derived_ops,
                        auto_defaults_audit,
                        setup_card: card,
                        multi_tool_plans,
                    }
                }
                Err(msg) => {
                    report.add_error("CNC-POST", "post_error", msg, None, None, None, None);
                    let card = Some(setup_card::generate_setup_card(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        est,
                        &options.mill3_post,
                    ));
                    CompileResult {
                        ok: false,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: None,
                        tool_setup_gcode: None,
                        source_map: None,
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: None,
                        process_health: health,
                        auto_derived_ops,
                        auto_defaults_audit,
                        setup_card: card,
                        multi_tool_plans,
                    }
                }
            }
        }
        "mill_3axis" => {
            let ctrl = controller.unwrap_or("mitsubishi_m80");
            let machine = machines::resolve_machine_with_custom(ctrl);
            let staged = workholding_stages::distribute_multistage_program_with_options(
                &expanded,
                &options.mill3_post,
            );
            let (optimized, opt_summary) =
                optimizer::optimize_program(&staged, options.optimize_tool_changes);
            let mut mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
            let mut plan = compiler_mill3::compile_mill3_with_pickup_mode(&optimized, mode);
            if let Some(m) = macro_free_pickup(&plan, mode, machine.as_ref(), &mut report) {
                mode = m;
                plan = compiler_mill3::compile_mill3_with_pickup_mode(&optimized, m);
            }
            auto_params::annotate_motion_plan(&auto_derived_ops, &mut plan);
            path_smoothing::optimize_mill3_plan(&mut plan, &optimized);
            validator::validate_resolved_tool_slots(&plan, options.tooling_map.as_ref(), &mut report);
            let est = plan.estimate_cycle_seconds(15000.0, 6.0);
            let mut health_report = process_health::evaluate_process_health(
                &optimized,
                machine.as_ref(),
                Some(&plan),
            );
            auto_params::attach_to_process_health(&auto_derived_ops, &mut health_report);
            let health = Some(health_report);
            let sim = if optimized.setups.is_empty() {
                None
            } else {
                let s = simulate::simulate_program_with_upstream_revolved(
                    &optimized,
                    &plan,
                    sim_res,
                    Some(ctrl),
                    Some(&options.lathe_post),
                    upstream_revolved,
                );
                s.append_diagnostics(&mut report);
                Some(s)
            };
            if !report.ok() {
                let card = Some(setup_card::generate_setup_card(
                    &optimized,
                    &plan,
                    ctrl,
                    options.tooling_map.as_ref(),
                    est,
                    &options.mill3_post,
                ));
                return CompileResult {
                    ok: false,
                    program_name: Some(optimized.name),
                    flavor: Some(optimized.flavor),
                    controller: Some(ctrl.into()),
                    estimated_cycle_seconds: Some(est),
                    validation: report,
                    gcode: None,
                    tool_setup_gcode: None,
                    source_map: None,
                    motion_plan: Some(plan),
                    simulation: sim,
                    optimization: Some(opt_summary),
                    gcode_verification: None,
                    process_health: health,
                    auto_derived_ops,
                    auto_defaults_audit,
                    setup_card: card,
                    multi_tool_plans,
                };
            }
            match post_mill3::post_mill3_with_options(
                &plan,
                ctrl,
                options.tooling_map.as_ref(),
                options.program_number.unwrap_or(1001),
                &options.mill3_post,
            ) {
                Ok((nc_map, smap)) => {
                    let gcode = CompiledGcode::Setups(nc_map);
                    let mut gc_verify = gcode_verify::verify_compiled_gcode_with_plan_sim(
                        &optimized,
                        &plan,
                        &gcode,
                        ctrl,
                        options.tooling_map.as_ref(),
                        &options.mill3_post,
                        &options.lathe_post,
                        sim_res,
                        sim.as_ref(),
                    );
                    let tool_setup_gcode = post_tool_setup::generate_tool_setup_gcode(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        options.program_number.unwrap_or(1001),
                        mode,
                        &options.tool_setup,
                    );
                    if let Some(ref ts_gcode) = tool_setup_gcode {
                        if let Some(resolved_m) = machine
                            .clone()
                            .or_else(|| machines::resolve_machine_for_flavor(ctrl, &optimized.flavor).ok())
                        {
                            let (ts_summary, ts_issues) = gcode_verify::verify_tool_setup_gcode_with_tooling(
                                ts_gcode,
                                &optimized,
                                &plan,
                                &resolved_m,
                                options.tooling_map.as_ref(),
                            );
                            gc_verify.merge_program_result(ts_summary, ts_issues);
                        }
                    }
                    if !gc_verify.ok {
                        gc_verify.append_diagnostics(&mut report);
                    }
                    let ok = report.ok() && gc_verify.ok;
                    let card = Some(setup_card::generate_setup_card(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        est,
                        &options.mill3_post,
                    ));
                    CompileResult {
                        ok,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: Some(gcode),
                        tool_setup_gcode,
                        source_map: Some(smap),
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: Some(gc_verify),
                        process_health: health,
                        auto_derived_ops,
                        auto_defaults_audit,
                        setup_card: card,
                        multi_tool_plans,
                    }
                }
                Err(msg) => {
                    report.add_error("CNC-POST", "post_error", msg, None, None, None, None);
                    let card = Some(setup_card::generate_setup_card(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        est,
                        &options.mill3_post,
                    ));
                    CompileResult {
                        ok: false,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: None,
                        tool_setup_gcode: None,
                        source_map: None,
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: None,
                        process_health: health,
                        auto_derived_ops,
                        auto_defaults_audit,
                        setup_card: card,
                        multi_tool_plans,
                    }
                }
            }
        }
        "mill_5axis" => {
            let ctrl = controller.unwrap_or("fanuc_5axis");
            let machine = machines::resolve_machine_with_custom(ctrl);
            let (optimized, opt_summary) =
                optimizer::optimize_program(&expanded, options.optimize_tool_changes);
            let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
            let mut plan = compiler_mill5::compile_mill5_with_pickup_mode(&optimized, mode);
            auto_params::annotate_motion_plan(&auto_derived_ops, &mut plan);
            validator::validate_resolved_tool_slots(&plan, options.tooling_map.as_ref(), &mut report);
            let est = plan.estimate_cycle_seconds(15000.0, 6.0);
            let mut health_report = process_health::evaluate_process_health(
                &optimized,
                machine.as_ref(),
                Some(&plan),
            );
            auto_params::attach_to_process_health(&auto_derived_ops, &mut health_report);
            let health = Some(health_report);
            let sim = if optimized.setups.is_empty() {
                None
            } else {
                let s = simulate::simulate_program_with_upstream_revolved(
                    &optimized,
                    &plan,
                    sim_res,
                    Some(ctrl),
                    Some(&options.lathe_post),
                    upstream_revolved,
                );
                s.append_diagnostics(&mut report);
                Some(s)
            };
            if !report.ok() {
                let card = Some(setup_card::generate_setup_card(
                    &optimized,
                    &plan,
                    ctrl,
                    options.tooling_map.as_ref(),
                    est,
                    &options.mill3_post,
                ));
                return CompileResult {
                    ok: false,
                    program_name: Some(optimized.name),
                    flavor: Some(optimized.flavor),
                    controller: Some(ctrl.into()),
                    estimated_cycle_seconds: Some(est),
                    validation: report,
                    gcode: None,
                    tool_setup_gcode: None,
                    source_map: None,
                    motion_plan: Some(plan),
                    simulation: sim,
                    optimization: Some(opt_summary),
                    gcode_verification: None,
                    process_health: health,
                    auto_derived_ops,
                    auto_defaults_audit,
                    setup_card: card,
                    multi_tool_plans,
                };
            }
            match post_mill5::post_mill5_with_options(
                &plan,
                ctrl,
                options.tooling_map.as_ref(),
                options.program_number.unwrap_or(5001),
                &options.mill5_post,
            ) {
                Ok((nc_map, smap)) => {
                    let gcode = CompiledGcode::Setups(nc_map);
                    let mut gc_verify = gcode_verify::verify_compiled_gcode_with_plan_sim(
                        &optimized,
                        &plan,
                        &gcode,
                        ctrl,
                        options.tooling_map.as_ref(),
                        &options.mill3_post,
                        &options.lathe_post,
                        sim_res,
                        sim.as_ref(),
                    );
                    let tool_setup_gcode = post_tool_setup::generate_tool_setup_gcode(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        options.program_number.unwrap_or(5001),
                        mode,
                        &options.tool_setup,
                    );
                    if let Some(ref ts_gcode) = tool_setup_gcode {
                        if let Some(resolved_m) = machine
                            .clone()
                            .or_else(|| machines::resolve_machine_for_flavor(ctrl, &optimized.flavor).ok())
                        {
                            let (ts_summary, ts_issues) = gcode_verify::verify_tool_setup_gcode_with_tooling(
                                ts_gcode,
                                &optimized,
                                &plan,
                                &resolved_m,
                                options.tooling_map.as_ref(),
                            );
                            gc_verify.merge_program_result(ts_summary, ts_issues);
                        }
                    }
                    if !gc_verify.ok {
                        gc_verify.append_diagnostics(&mut report);
                    }
                    let ok = report.ok() && gc_verify.ok;
                    let card = Some(setup_card::generate_setup_card(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        est,
                        &options.mill3_post,
                    ));
                    CompileResult {
                        ok,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: Some(gcode),
                        tool_setup_gcode,
                        source_map: Some(smap),
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: Some(gc_verify),
                        process_health: health,
                        auto_derived_ops,
                        auto_defaults_audit,
                        setup_card: card,
                        multi_tool_plans,
                    }
                }
                Err(msg) => {
                    report.add_error("CNC-POST", "post_error", msg, None, None, None, None);
                    let card = Some(setup_card::generate_setup_card(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        est,
                        &options.mill3_post,
                    ));
                    CompileResult {
                        ok: false,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: None,
                        tool_setup_gcode: None,
                        source_map: None,
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: None,
                        process_health: health,
                        auto_derived_ops,
                        auto_defaults_audit,
                        setup_card: card,
                        multi_tool_plans,
                    }
                }
            }
        }
        "mill_turn" => {
            let ctrl = controller.unwrap_or("mazak_integrex_i200st");
            let machine = machines::resolve_machine_with_custom(ctrl);
            let (optimized, opt_summary) = optimizer::optimize_program(&expanded, Some(false));
            let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
            let mut plan = compiler_millturn::compile_millturn_with_options(&optimized, mode);
            auto_params::annotate_motion_plan(&auto_derived_ops, &mut plan);
            validator::validate_resolved_tool_slots(&plan, options.tooling_map.as_ref(), &mut report);
            let est = plan.estimate_cycle_seconds(15000.0, 6.0);
            let mut health_report = process_health::evaluate_process_health(
                &optimized,
                machine.as_ref(),
                Some(&plan),
            );
            auto_params::attach_to_process_health(&auto_derived_ops, &mut health_report);
            let health = Some(health_report);
            let sim = if optimized.setups.is_empty() {
                None
            } else {
                let s = simulate::simulate_program_with_upstream_revolved(
                    &optimized,
                    &plan,
                    sim_res,
                    Some(ctrl),
                    Some(&options.lathe_post),
                    upstream_revolved,
                );
                s.append_diagnostics(&mut report);
                Some(s)
            };
            if !report.ok() {
                let card = Some(setup_card::generate_setup_card(
                    &optimized,
                    &plan,
                    ctrl,
                    options.tooling_map.as_ref(),
                    est,
                    &options.mill3_post,
                ));
                return CompileResult {
                    ok: false,
                    program_name: Some(optimized.name),
                    flavor: Some(optimized.flavor),
                    controller: Some(ctrl.into()),
                    estimated_cycle_seconds: Some(est),
                    validation: report,
                    gcode: None,
                    tool_setup_gcode: None,
                    source_map: None,
                    motion_plan: Some(plan),
                    simulation: sim,
                    optimization: Some(opt_summary),
                    gcode_verification: None,
                    process_health: health,
                    auto_derived_ops,
                    auto_defaults_audit,
                    setup_card: card,
                    multi_tool_plans,
                };
            }
            match post_millturn::post_millturn_with_options(
                &plan,
                ctrl,
                pocket_map_legacy.as_ref(),
                options.program_number.unwrap_or(6001),
                &options.millturn_post,
            ) {
                Ok((nc_map, smap)) => {
                    let gcode = CompiledGcode::Setups(nc_map);
                    let mut gc_verify = gcode_verify::verify_compiled_gcode_with_plan_sim(
                        &optimized,
                        &plan,
                        &gcode,
                        ctrl,
                        options.tooling_map.as_ref(),
                        &options.mill3_post,
                        &options.lathe_post,
                        sim_res,
                        sim.as_ref(),
                    );
                    let tool_setup_gcode = post_tool_setup::generate_tool_setup_gcode(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        options.program_number.unwrap_or(6001),
                        mode,
                        &options.tool_setup,
                    );
                    if let Some(ref ts_gcode) = tool_setup_gcode {
                        if let Some(resolved_m) = machine
                            .clone()
                            .or_else(|| machines::resolve_machine_for_flavor(ctrl, &optimized.flavor).ok())
                        {
                            let (ts_summary, ts_issues) = gcode_verify::verify_tool_setup_gcode_with_tooling(
                                ts_gcode,
                                &optimized,
                                &plan,
                                &resolved_m,
                                options.tooling_map.as_ref(),
                            );
                            gc_verify.merge_program_result(ts_summary, ts_issues);
                        }
                    }
                    if !gc_verify.ok {
                        gc_verify.append_diagnostics(&mut report);
                    }
                    let ok = report.ok() && gc_verify.ok;
                    let card = Some(setup_card::generate_setup_card(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        est,
                        &options.mill3_post,
                    ));
                    CompileResult {
                        ok,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: Some(gcode),
                        tool_setup_gcode,
                        source_map: Some(smap),
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: Some(gc_verify),
                        process_health: health,
                        auto_derived_ops,
                        auto_defaults_audit,
                        setup_card: card,
                        multi_tool_plans,
                    }
                }
                Err(msg) => {
                    report.add_error("CNC-POST", "post_error", msg, None, None, None, None);
                    let card = Some(setup_card::generate_setup_card(
                        &optimized,
                        &plan,
                        ctrl,
                        options.tooling_map.as_ref(),
                        est,
                        &options.mill3_post,
                    ));
                    CompileResult {
                        ok: false,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: None,
                        tool_setup_gcode: None,
                        source_map: None,
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: None,
                        process_health: health,
                        auto_derived_ops,
                        auto_defaults_audit,
                        setup_card: card,
                        multi_tool_plans,
                    }
                }
            }
        }
        other => {
            if report.ok() {
                report.add_error("CNC-U00", "unsupported_flavor", format!("Unsupported flavor '{other}'"), None, None, None, None);
            }
            CompileResult {
                ok: false,
                program_name: Some(expanded.name),
                flavor: Some(expanded.flavor),
                controller: None,
                estimated_cycle_seconds: None,
                validation: report,
                gcode: None,
                tool_setup_gcode: None,
                source_map: None,
                motion_plan: None,
                simulation: None,
                optimization: None,
                gcode_verification: None,
                process_health: None,
                auto_derived_ops,
                auto_defaults_audit,
                setup_card: None,
                multi_tool_plans,
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;

    fn example(name: &str) -> String {
        let mut p = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        p.push("examples");
        p.push(name);
        std::fs::read_to_string(p).expect("read example")
    }

    #[test]
    fn unit_type_safety() {
        assert_eq!(Quantity::mm(10.0).add(Quantity::mm(5.0)).unwrap().value, 15.0);
        assert!(Quantity::dia(20.0).add(Quantity::rad(5.0)).is_err());
        assert!(Quantity::new(100.0, Dimension::SurfaceSpeed)
            .add(Quantity::new(1000.0, Dimension::SpindleSpeed))
            .is_err());
    }

    #[test]
    fn edge_xy_datum_refused_not_ignored() {
        // Block stock is programmed from its centre. An edge origin used to compile to the very same
        // G-code as stock_center, so the datum block said one thing and the program did another.
        let m15 = |source: &str| -> Vec<String> {
            let (rep, _) = validate_source(source);
            let found = rep.diagnostics.iter().filter(|d| d.code == "CNC-M15");
            found.map(|d| d.message.clone()).collect()
        };
        let bracket = example("sensor_bracket_mill3.cnc");
        let edged = bracket
            .replacen("x_zero: stock_center", "x_zero: left_edge", 1)
            .replacen("y_zero: stock_center", "y_zero: front_edge", 1);
        let errors = m15(&edged);
        assert_eq!(errors.len(), 2, "{errors:?}");
        assert!(errors[0].contains("x_zero: left_edge") && errors[0].contains("73.0mm off in X"));
        assert!(errors[1].contains("y_zero: front_edge") && errors[1].contains("48.0mm off in Y"));
        assert!(!validate_source(&edged).0.ok());
        let five = example("manifold_5sided_mill5.cnc");
        let five = five.replacen("x_zero:      stock_center", "x_zero:      left_edge", 1);
        assert_eq!(m15(&five).len(), 1);

        // The centre, a touched-off outline (op 2 of the same part), a probed bore, dowel pins on a
        // subplate and stock from another program stay valid.
        assert_eq!(m15(&bracket), Vec::<String>::new());
        for name in [
            "manifold_flush_wall_mill3.cnc",
            "curved_link_dowel_pins_mill3.cnc",
            "drive_shaft_op2_flats.cnc",
            "manifold_5sided_mill5.cnc",
        ] {
            assert_eq!(m15(&example(name)), Vec::<String>::new(), "{name}");
        }
    }

    #[test]
    fn reserved_5axis_keyword_rejected() {
        let src = r#"
            clearnc v1
            program "FiveAxis" { flavor: mill_5axis, units: metric, material: "Al", author: engineer }
            setup "S1" { swarf { tool: em10 } }
        "#;
        let err = parse(src).unwrap_err();
        assert!(err.message.contains("swarf"));
    }

    #[test]
    fn five_axis_examples_compile_simulate_and_verify_across_all_controllers() {
        for ex_file in [
            "manifold_5sided_mill5.cnc",
            "impeller_hub_tube_mill5.cnc",
            "aerospace_rib_head_table_mill5.cnc",
        ] {
            let src = example(ex_file);
            for ctrl in ["fanuc_5axis", "mitsubishi_m80_5axis", "siemens_840d"] {
                let res = compile_program_full(&src, Some(ctrl), None, None, None, Some("standard"));
                assert!(
                    res.ok,
                    "{ex_file} ({ctrl}) failed:\n{}",
                    res.validation.format_human()
                );
                let sim = res.simulation.as_ref().expect("5-axis sim present");
                assert!(
                    sim.ok && sim.collision_count == 0,
                    "{ex_file} ({ctrl}) had collisions: {:?}",
                    sim.collisions
                );
                let mill5 = sim.setups[0].mill5.as_ref().expect("5-axis mill5 data present");
                let cad = mill5.cad.as_ref().expect("5-axis CSG CAD solid present");
                assert!(cad.initial_mesh.tri_count > 0 && cad.initial_mesh.edge_count > 0, "{ex_file} empty initial CAD mesh");
                assert!(!cad.step_meshes.is_empty(), "{ex_file} empty CAD step_meshes");
                assert!(cad.final_mesh.tri_count > 0 && cad.final_mesh.edge_count > 0, "{ex_file} empty final CAD mesh");
                assert!(cad.final_mesh.tri_count > cad.initial_mesh.tri_count, "{ex_file} final CAD mesh should have machined geometry");
                let gv = res.gcode_verification.as_ref().expect("gcode_verification present");
                assert!(gv.ok, "{ex_file} ({ctrl}) gcode verification failed: {:?}", gv.issues);
                let Some(CompiledGcode::Setups(map)) = res.gcode.as_ref() else {
                    panic!("expected setups gcode for {ex_file}");
                };
                let nc = &map["setup_1"];
                if ctrl == "siemens_840d" {
                    assert!(nc.contains("CYCLE800("), "{ex_file} missing CYCLE800");
                    if ex_file.contains("impeller") {
                        assert!(nc.contains("TRAORI"), "{ex_file} missing TRAORI");
                        assert!(nc.contains("TRAFOOF"), "{ex_file} missing TRAFOOF");
                    }
                } else {
                    assert!(nc.contains("G68.2 "), "{ex_file} ({ctrl}) missing G68.2");
                    assert!(nc.contains("G53.1"), "{ex_file} ({ctrl}) missing G53.1");
                    assert!(nc.contains("G69"), "{ex_file} ({ctrl}) missing G69");
                    if ex_file.contains("impeller") {
                        assert!(nc.contains("G43.4 "), "{ex_file} ({ctrl}) missing G43.4");
                        assert!(nc.contains("G93"), "{ex_file} ({ctrl}) missing G93");
                        assert!(nc.contains("G94"), "{ex_file} ({ctrl}) missing G94");
                    }
                }
            }
        }
    }

    #[test]
    fn five_axis_safety_validators_and_gcode_defect_injection() {
        // 1. Static validation rules CNC-5X01, CNC-5X03, CNC-5X04, CNC-5X05
        let bad_src = r#"
            clearnc v1
            program "Bad5X" { flavor: mill_5axis, units: metric, material: "6061", author: engineer }
            machine { kinematics: trunnion_ac, a_limits: -90deg..90deg, c_limits: -360deg..360deg, clearance_sphere_rad: 120mm }
            stock { form: tube, od: 50mm, id: 60mm, length: 40mm }
            tools {
              tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 12mm, reach: 15mm, holder_dia: 36mm, holder_len: 40mm, center_cutting: true }
            }
            contour p { rect center: (0mm, 0mm), size: (20mm, 20mm) }
            setup "S1" {
              safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
              step "OverTiltAndReach" {
                work_plane "TooFar" (tilt_a: 115deg, rotate_c: 0deg, origin: (0mm, -25mm, -15mm)) {
                  pocket { tool: em8, boundary: p, z_top: 0mm, z_bottom: -22mm, step_down: 5mm, speed: 8000 rpm, feed: 800 mm/min }
                }
              }
              step "NoRtcp" {
                sampled_5axis {
                  tool: em8, rtcp: false, speed: 8000 rpm, feed: 800 mm/min,
                  moves: [rapid(x: 0mm, y: 0mm, z: 30mm, a: 0deg, c: 0deg)]
                }
              }
            }
        "#;
        let (rep, _) = validate_source(bad_src);
        assert!(!rep.ok());
        for code in ["CNC-5X01", "CNC-5X03", "CNC-5X04", "CNC-5X05"] {
            assert!(
                rep.diagnostics.iter().any(|d| d.code == code),
                "Missing expected {code} in:\n{}",
                rep.format_human()
            );
        }

        // 2. Post-G-code defect injection for 5-axis (uncancelled G68.2, uncancelled G43.4, rotary limit breach, rapid crash)
        let good_src = example("impeller_hub_tube_mill5.cnc");
        let (_, exp_opt) = validate_source(&good_src);
        let exp = exp_opt.expect("expand impeller");
        let plan = compiler_mill5::compile_mill5(&exp);
        let (nc_map, _) = post_mill5::post_mill5(&plan, "fanuc_5axis", None, 5001).expect("post");

        // Defect A: drop G69 before M30 / tool change
        let mut bad_g69 = nc_map.clone();
        bad_g69.insert("setup_1".into(), nc_map["setup_1"].replace("G69 (CANCEL TILTED WORK PLANE)", "(REMOVED G69)"));
        let rep_g69 = verify_mill5_gcode(&exp, &plan, &CompiledGcode::Setups(bad_g69), "fanuc_5axis", None, SimResolution::Standard);
        assert!(!rep_g69.ok && rep_g69.issues.iter().any(|i| i.code == "CNC-GC02"), "Expected CNC-GC02 for uncancelled G68.2");

        // Defect B: drop G49 before M30
        let mut bad_g49 = nc_map.clone();
        bad_g49.insert("setup_1".into(), nc_map["setup_1"].replace("G49 (CANCEL 5-AXIS RTCP)", "(REMOVED G49)"));
        let rep_g49 = verify_mill5_gcode(&exp, &plan, &CompiledGcode::Setups(bad_g49), "fanuc_5axis", None, SimResolution::Standard);
        assert!(!rep_g49.ok && rep_g49.issues.iter().any(|i| i.code == "CNC-GC02"), "Expected CNC-GC02 for uncancelled G43.4");

        // Defect C: inject out-of-limits A145. rotary move
        let mut bad_rot = nc_map.clone();
        bad_rot.insert("setup_1".into(), nc_map["setup_1"].replace("A35.", "A145."));
        let rep_rot = verify_mill5_gcode(&exp, &plan, &CompiledGcode::Setups(bad_rot), "fanuc_5axis", None, SimResolution::Standard);
        assert!(!rep_rot.ok && rep_rot.issues.iter().any(|i| i.code == "CNC-GC03"), "Expected CNC-GC03 for rotary limit breach");
    }

    #[test]
    fn multi_way_2d_shape_constructors_canonicalize_and_validate() {
        let src = r#"
            clearnc v1
            program "Shapes2D" { flavor: mill_3axis, units: metric, material: "6061", author: engineer }
            stock { form: block, size: (140mm, 120mm, 25mm) }
            tools { tool em6 { type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true } }
            contour c_rad     { circle center: (0mm, 0mm), rad: 10mm }
            contour c_through { circle center: (0mm, 0mm), through: (12mm, 0mm) }
            contour c_2pt     { circle p1: (-10mm, 0mm), p2: (10mm, 0mm) }
            contour c_3pt     { circle p1: (10mm, 0mm), p2: (0mm, 10mm), p3: (-10mm, 0mm) }
            contour r_from_to { rect from: (-20mm, -10mm), to: (20mm, 10mm), corner_rad: 3mm }
            contour r_corner  { rect corner: (-15mm, -10mm), size: (30mm, 20mm) }
            contour r_rot     { rect center: (0mm, 0mm), size: (30mm, 16mm), angle: 30deg }
            contour r_3pt     { rect p1: (0mm, 0mm), p2: (20mm, 0mm), p3: (20mm, 14mm) }
            contour s_center  { slot center: (0mm, 0mm), length: 32mm, width: 10mm, angle: 45deg }
            contour s_ends    { slot from: (-12mm, 0mm), to: (12mm, 0mm), width: 10mm }
            contour p_hex     { polygon center: (0mm, 0mm), sides: 6, across_flats: 20mm }
            contour p_oct     { polygon center: (0mm, 0mm), sides: 8, dia: 26mm, angle: 22.5deg }
            setup "S1" {
              datum { x_zero: center, y_zero: center, z_zero: top }
              safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
              step "CutShapes" {
                pocket { tool: em6, boundary: c_3pt, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1000 mm/min }
                pocket { tool: em6, boundary: p_hex, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1000 mm/min }
                pocket { tool: em6, boundary: s_center, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1000 mm/min }
                pocket { tool: em6, boundary: r_rot, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1000 mm/min }
              }
            }
        "#;
        let (rep, exp_opt) = validate_source(src);
        assert!(rep.ok(), "{}", rep.format_human());
        let exp = exp_opt.unwrap();
        // Verify canonical circle diameters
        for (name, expected_dia) in [("c_rad", 20.0), ("c_through", 24.0), ("c_2pt", 20.0), ("c_3pt", 20.0)] {
            let item = &exp.contours[name].items[0];
            assert_eq!(item.kind, "circle");
            let d = item.fields["dia"].as_qty().unwrap().value;
            assert!((d - expected_dia).abs() < 1e-3, "{name}: expected dia {expected_dia}, got {d}");
        }
        // Verify axis-aligned rects normalized to center+size, angled/3-pt rects + slots + n-gons normalized to polygon
        assert_eq!(exp.contours["r_from_to"].items[0].kind, "rect");
        assert_eq!(exp.contours["r_corner"].items[0].kind, "rect");
        assert_eq!(exp.contours["r_rot"].items[0].kind, "polygon");
        assert_eq!(exp.contours["r_3pt"].items[0].kind, "polygon");
        assert_eq!(exp.contours["s_center"].items[0].kind, "polygon");
        assert_eq!(exp.contours["s_ends"].items[0].kind, "polygon");
        assert_eq!(exp.contours["p_hex"].items[0].kind, "polygon");
        assert_eq!(exp.contours["p_oct"].items[0].kind, "polygon");
        let res = compile_program(src, None, None, None);
        assert!(res.ok, "{}", res.validation.format_human());

        // Degenerate geometry rejected with CNC-G01
        let bad_geom = r#"
            clearnc v1
            program "BadGeom" { flavor: mill_3axis, units: metric, material: "6061", author: engineer }
            contour col_c { circle p1: (0mm, 0mm), p2: (10mm, 0mm), p3: (20mm, 0mm) }
            contour bad_p { polygon center: (0mm, 0mm), sides: 2, dia: 20mm }
            setup "S1" {
              safety { retract_z: 20mm, clearance_z: 2mm }
            }
        "#;
        let (brep, _) = validate_source(bad_geom);
        assert!(!brep.ok());
        assert!(brep.diagnostics.iter().filter(|d| d.code == "CNC-G01").count() >= 2);
    }

    #[test]
    fn macro_recursion_and_assert_blocked() {
        let src = r#"
            clearnc v1
            program "Rec" { flavor: mill_3axis, units: metric, material: "6061", author: engineer }
            params { wall = 1mm }
            assert wall >= 2mm : "Too thin"
            macro inf(x) { inf(x: x) }
            setup "S1" {
              datum { x_zero: center, y_zero: center, z_zero: top }
              safety { retract_z: 20mm, clearance_z: 2mm, cut_direction: climb }
              step "Bad" { inf(x: 1mm) }
            }
        "#;
        let (rep, _) = validate_source(src);
        assert!(!rep.ok());
        assert!(rep.diagnostics.iter().any(|d| d.code == "CNC-U05"));
        assert!(rep.diagnostics.iter().any(|d| d.code == "CNC-U07"));
    }

    #[test]
    fn mirror_preserves_climb_milling() {
        let src = r#"
            clearnc v1
            program "MirrorClimb" { flavor: mill_3axis, units: metric, material: "6061", author: engineer }
            tools { tool em6 { type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true } }
            contour p1 { rect center: (30mm, 0mm), size: (20mm, 20mm) }
            setup "S1" {
              datum { x_zero: center, y_zero: center, z_zero: top }
              safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
              step "Pockets" {
                apply mirror_x {
                  pocket { tool: em6, boundary: p1, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }
                }
              }
            }
        "#;
        let res = compile_program(src, None, None, None);
        assert!(res.ok, "{}", res.validation.format_human());
        let plan = res.motion_plan.unwrap();
        let mut loops: HashMap<String, Vec<(f64, f64)>> = HashMap::new();
        for mv in &plan.setups[0].moves {
            if mv.kind == "linear" {
                if let (Some(x), Some(y)) = (mv.x, mv.y) {
                    loops.entry(mv.transform_label.clone()).or_default().push((x, y));
                }
            }
        }
        assert_eq!(loops.len(), 2);
        for (lbl, pts) in loops {
            let ring = &pts[..pts.len() - 1];
            let area2: f64 = (0..ring.len())
                .map(|i| {
                    let j = (i + 1) % ring.len();
                    ring[i].0 * ring[j].1 - ring[j].0 * ring[i].1
                })
                .sum();
            assert!(area2 > 0.0, "Climb direction inverted on '{lbl}'");
        }
    }

    #[test]
    fn lathe_safety_guards_reject_unsafe_programs() {
        let src = r#"
            clearnc v1
            program "UnsafeLathe" { flavor: lathe, units: metric, material: "EN8", author: engineer }
            stock { form: round_bar, dia: 40mm, stick_out: 60mm }
            tools {
              tool t1 { type: od_turn, insert: "CNMG120408" }
              tool bb { type: id_bore, min_bore: 14mm, max_reach: 40mm }
              tool th { type: od_thread, form: "ISO_60" }
              tool co { type: part_off, width: 3mm, max_dia: 50mm }
            }
            profile id_p (side: id) { start dia 18mm, z 0mm; line dia 18mm, z -20mm }
            setup "Op1" {
              workholding { chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -55mm }
              safety { safe_index: (dia 150mm, z 40mm) }
              step "NoMaxRpm" { face { tool: t1, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev } }
              step "BoreNoDrill" { bore_rough { tool: bb, profile: id_p, doc: 1mm, speed: 120 m/min, feed: 0.15 mm/rev } }
              step "ThreadCSS" { thread { tool: th, side: od, spec: "M20x1.5", z_start: -1mm, z_end: -20mm, speed: 120 m/min } }
              step "PartOff" { part_off { tool: co, at_z: -40mm, to_dia: dia 0mm, speed: 100 m/min, feed: 0.08 mm/rev } }
              step "AfterPartOff" { face { tool: t1, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 150 m/min, feed: 0.2 mm/rev } }
            }
        "#;
        let (rep, _) = validate_source(src);
        assert!(!rep.ok());
        for code in ["CNC-L01", "CNC-L04", "CNC-L05", "CNC-L06"] {
            assert!(rep.diagnostics.iter().any(|d| d.code == code), "Missing {code}");
        }
    }

    #[test]
    fn mill3_safety_guards_reject_unsafe_programs() {
        let src = r#"
            clearnc v1
            program "UnsafeMill" { flavor: mill_3axis, units: metric, material: "6061", author: engineer }
            tools {
              tool em12 { type: flat_end_mill, dia: 12mm, flutes: 4, flute_len: 25mm, reach: 40mm, center_cutting: false }
              tool d5   { type: twist_drill, dia: 5.0mm, max_depth: 30mm }
              tool tap6 { type: rigid_tap, spec: "M6x1.0", lead_threads: 2.5, max_depth: 20mm }
            }
            contour p { rect center: (0mm, 0mm), size: (40mm, 40mm) }
            setup "S1" {
              workholding {
                type: strap_clamps
                keep_out: [clamp(name: "c1", center: (50mm, 0mm), size: (20mm, 20mm), z_top: 15mm)]
              }
              datum { x_zero: center, y_zero: center, z_zero: top }
              safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
              step "Plunge" { pocket { tool: em12, boundary: p, z_top: 0mm, z_bottom: -8mm, step_down: 4mm, speed: 6000 rpm, feed: 1000 mm/min } }
              step "NoPilot" { tap { tool: tap6, at: [(10mm, 10mm)], z_top: 0mm, depth: 10mm, speed: 800 rpm } }
              step "ShortBlind" {
                drill { tool: d5, at: [(0mm, 0mm)], z_top: 0mm, depth: 11mm, speed: 4000 rpm, feed: 400 mm/min }
                tap   { tool: tap6, at: [(0mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 800 rpm }
              }
              step "ClampHit" { drill { tool: d5, at: [(50mm, 0mm)], z_top: 0mm, depth: 10mm, speed: 4000 rpm, feed: 400 mm/min } }
            }
        "#;
        let (rep, _) = validate_source(src);
        assert!(!rep.ok());
        for code in ["CNC-M01", "CNC-M02", "CNC-M03", "CNC-M06"] {
            assert!(rep.diagnostics.iter().any(|d| d.code == code), "Missing {code}");
        }
    }

    #[test]
    fn golden_examples_compile_and_trace_cleanly() {
        let mut tmap = HashMap::new();
        tmap.insert("cutoff".into(), 8usize);
        let lathe = compile_program(&example("drive_shaft_lathe.cnc"), Some("syntec_22ta"), Some(&tmap), None);
        assert!(lathe.ok, "{}", lathe.validation.format_human());
        let Some(CompiledGcode::Single(nc)) = lathe.gcode else { panic!("expected lathe NC") };
        assert!(nc.contains("G50 S2500"));
        assert!(nc.contains("G96 S180 M03"));
        assert!(nc.contains("G92 X"));
        assert!(nc.contains("T0808"));
        let g92_ln = nc.lines().position(|l| l.starts_with("G92 ")).unwrap() + 1;
        let hit = lathe.source_map.unwrap().step_for_gcode_line(g92_ln).unwrap().clone();
        assert!(hit.step_title.contains("M24x1.5"));

        let vmc = compile_program(&example("sensor_bracket_mill3.cnc"), Some("mitsubishi_m80"), None, None);
        assert!(vmc.ok, "{}", vmc.validation.format_human());
        let Some(CompiledGcode::Setups(map)) = vmc.gcode else { panic!("expected VMC setups") };
        assert_eq!(map.len(), 2);
        assert!(map["setup_1"].contains("G52 X0. Y0. Z0."));
        assert_eq!(map["setup_1"].matches("G99 G84").count(), 8);

        let flats = compile_program(&example("drive_shaft_op2_flats.cnc"), Some("fanuc_mill"), None, None);
        assert!(flats.ok, "{}", flats.validation.format_human());

        let clamp = compile_program(&example("clamp_swap_plate_mill3.cnc"), Some("mitsubishi_m80"), None, None);
        assert!(clamp.ok, "{}", clamp.validation.format_human());
        let Some(CompiledGcode::Setups(cmap)) = clamp.gcode else { panic!("expected clamp setups") };
        assert!(cmap["setup_1"].contains("M00 (MOVE STRAP CLAMPS TO CENTER TAPPED HOLES)"));
    }

    #[test]
    fn program_header_accepts_quoted_author_hardness_scales_and_metadata() {
        for (mat_expr, exp_hb) in [
            (r#""Ti-6Al-4V" (36 HRC)"#, None),
            (r#""6061-T6" (95 HB)"#, Some(95.0)),
            (r#""C360 Brass" (85 HRB)"#, None),
            (r#""304 Stainless" (220 HV)"#, None),
            (r#""POM / Delrin" (85 Shore D)"#, None),
        ] {
            let src = format!(
                r#"clearnc v1
program "HeaderPolishTest" {{
  flavor:      mill_3axis
  units:       metric
  material:    {mat_expr}
  author:      "Rajesh Kumar"
  part_number: "PT-001234"
  revision:    "B"
  notes:       "Titanium bracket rev B"
}}
stock {{ form: block, size: (100mm, 80mm, 20mm) }}
tools {{ tool em10 {{ type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }} }}
contour p {{ rect center: (0mm, 0mm), size: (40mm, 30mm), corner_rad: 6mm }}
setup "Op 1" (axis: +Z) {{
  datum {{ x_zero: center, y_zero: center, z_zero: top }}
  safety {{ retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }}
  step "Pocket" {{
    pocket {{ tool: em10, boundary: p, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 6000 rpm, feed: 800 mm/min }}
  }}
}}
"#
            );
            let ast = parser::parse(&src).expect("should parse header polish fields");
            assert_eq!(ast.author, "Rajesh Kumar");
            assert_eq!(ast.hardness_hb, exp_hb);
            let (rep, exp_opt) = validate_source(&src);
            assert!(rep.ok(), "Validation failed for {mat_expr}:\n{}", rep.format_human());
            assert!(exp_opt.is_some());
        }
    }

    #[test]
    fn iso_modal_suppression_safety_resets_and_g93_explicit_feed() {
        // 1. 3-axis mill: sensor_bracket + clamp_swap_plate
        let sb = compile_program(&example("sensor_bracket_mill3.cnc"), Some("mitsubishi_m80"), None, None);
        assert!(sb.ok, "{}", sb.validation.format_human());
        let Some(CompiledGcode::Setups(sb_map)) = sb.gcode.as_ref() else { panic!("expected setups") };
        let sb_nc = &sb_map["setup_1"];
        // Modal continuation lines (starting with X/Y/Z without repeating G00/G01) must exist
        let modal_cont_3x = sb_nc
            .lines()
            .filter(|l| {
                let t = l.trim();
                (t.starts_with('X') || t.starts_with('Y') || t.starts_with('Z')) && !t.contains("G00") && !t.contains("G01")
            })
            .count();
        assert!(modal_cont_3x >= 10, "Expected >=10 modal continuation lines in sensor_bracket_mill3, got {modal_cont_3x}");
        // Must have G00/G01 explicitly emitted immediately after every tool change (G43 H..)
        let sb_lines: Vec<&str> = sb_nc.lines().collect();
        for (i, &ln) in sb_lines.iter().enumerate() {
            if ln.starts_with("G43 H") {
                let next_motion = sb_lines[i + 1..].iter().find(|l| {
                    let t = l.trim();
                    t.starts_with("G00") || t.starts_with("G01") || t.starts_with("G02") || t.starts_with("G03")
                        || t.starts_with('X') || t.starts_with('Y') || t.starts_with('Z')
                });
                if let Some(&nm) = next_motion {
                    assert!(
                        nm.starts_with("G00") || nm.starts_with("G01") || nm.starts_with("G02") || nm.starts_with("G03"),
                        "Expected explicit G00/G01 after tool change G43 at line {}, got '{nm}'",
                        i + 1
                    );
                }
            }
        }

        // Verify modal reset after M00 pause in clamp_swap_plate_mill3
        let cs = compile_program(&example("clamp_swap_plate_mill3.cnc"), Some("mitsubishi_m80"), None, None);
        assert!(cs.ok, "{}", cs.validation.format_human());
        let Some(CompiledGcode::Setups(cs_map)) = cs.gcode.as_ref() else { panic!("expected setups") };
        let cs_lines: Vec<&str> = cs_map["setup_1"].lines().collect();
        let m00_idx = cs_lines.iter().position(|l| l.starts_with("M00 ")).expect("M00 present");
        let after_m00 = cs_lines[m00_idx + 1..].iter().find(|l| {
            let t = l.trim();
            t.starts_with("G00") || t.starts_with("G01") || t.starts_with('X') || t.starts_with('Y') || t.starts_with('Z')
        }).expect("motion after M00");
        assert!(
            after_m00.starts_with("G00") || after_m00.starts_with("G01"),
            "Expected explicit G-code after M00 pause, got '{after_m00}'"
        );

        // 2. Lathe: drive_shaft_lathe
        let lathe = compile_program(&example("drive_shaft_lathe.cnc"), Some("syntec_22ta"), None, None);
        assert!(lathe.ok, "{}", lathe.validation.format_human());
        let Some(CompiledGcode::Single(l_nc)) = lathe.gcode.as_ref() else { panic!("expected lathe NC") };
        let modal_cont_lathe = l_nc
            .lines()
            .filter(|l| {
                let t = l.trim();
                (t.starts_with('X') || t.starts_with('Z')) && !t.contains("G00") && !t.contains("G01")
            })
            .count();
        assert!(modal_cont_lathe >= 10, "Expected >=10 modal continuation lines in drive_shaft_lathe, got {modal_cont_lathe}");

        // 3. 5-axis G93 inverse-time feed: EVERY cutting line while G93 is active MUST carry explicit F
        let imp_src = example("impeller_hub_tube_mill5.cnc");
        for ctrl in ["fanuc_5axis", "siemens_840d"] {
            let res = compile_program_full(&imp_src, Some(ctrl), None, None, None, Some("standard"));
            assert!(res.ok, "impeller ({ctrl}) failed: {}", res.validation.format_human());
            let Some(CompiledGcode::Setups(map)) = res.gcode.as_ref() else { panic!("expected setups") };
            let nc = &map["setup_1"];
            let mut in_g93 = false;
            let mut in_g01 = false;
            let mut g93_cut_blocks = 0usize;
            for (i, raw) in nc.lines().enumerate() {
                let t = raw.trim();
                let code = t.split('(').next().unwrap_or("").split(';').next().unwrap_or("").trim();
                if code.contains("G93") { in_g93 = true; continue; }
                if code.contains("G94") { in_g93 = false; in_g01 = false; continue; }
                if !in_g93 { continue; }
                if code.starts_with("G00") { in_g01 = false; continue; }
                if code.starts_with("G01") { in_g01 = true; }
                let has_axis = code.contains('X') || code.contains('Y') || code.contains('Z')
                    || code.contains('A') || code.contains('B') || code.contains('C');
                if in_g01 && has_axis {
                    g93_cut_blocks += 1;
                    assert!(
                        code.contains('F'),
                        "G93 block at line {} ({ctrl}) is missing mandatory explicit F word: '{raw}'",
                        i + 1
                    );
                }
            }
            assert!(g93_cut_blocks >= 10, "Expected >=10 G93 cut blocks in impeller ({ctrl}), got {g93_cut_blocks}");
        }

        // Defect injection: stripping F from a G93 cut block must trigger CNC-GC02
        let (_, exp_opt) = validate_source(&imp_src);
        let exp = exp_opt.expect("expand impeller");
        let plan = compiler_mill5::compile_mill5(&exp);
        let (nc_map, _) = post_mill5::post_mill5(&plan, "fanuc_5axis", None, 5001).expect("post");
        let mut bad_lines: Vec<String> = nc_map["setup_1"].lines().map(String::from).collect();
        let mut in_g93 = false;
        let mut stripped = false;
        for line in &mut bad_lines {
            if line.starts_with("G93") { in_g93 = true; continue; }
            if line.starts_with("G94") { in_g93 = false; continue; }
            if in_g93 && !stripped && line.contains(" F") && (line.starts_with("G01") || line.starts_with('X') || line.starts_with('Y') || line.starts_with('Z') || line.starts_with('A') || line.starts_with('C')) {
                if let Some(pos) = line.rfind(" F") {
                    line.truncate(pos);
                    stripped = true;
                }
            }
        }
        assert!(stripped, "Failed to find a G93 cut block to strip F from");
        let mut bad_map = BTreeMap::new();
        bad_map.insert("setup_1".into(), bad_lines.join("\n"));
        let rep = verify_mill5_gcode(&exp, &plan, &CompiledGcode::Setups(bad_map), "fanuc_5axis", None, SimResolution::Standard);
        assert!(
            !rep.ok && rep.issues.iter().any(|i| i.rule == "gcode_g93_missing_feed"),
            "Expected gcode_g93_missing_feed defect detection, got: {:?}",
            rep.issues
        );
    }

    #[test]
    fn true_g02_g03_circular_arcs_for_corners_circles_slots_and_mirror() {
        let src = r#"
            clearnc v1
            program "TrueArcsTest" { flavor: mill_3axis, units: metric, material: "6061", author: engineer }
            stock { form: block, size: (180mm, 120mm, 25mm) }
            tools {
              tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 35mm, center_cutting: true }
            }
            contour r_pkt  { rect center: (38mm, 22mm), size: (46mm, 28mm), corner_rad: 6mm }
            contour c_pkt  { circle center: (-45mm, 22mm), dia: 26mm }
            contour s_slot { slot center: (0mm, -26mm), length: 50mm, width: 14mm }
            contour outer  { rect center: (0mm, 0mm), size: (170mm, 110mm), corner_rad: 10mm }
            setup "Op1" (axis: +Z) {
              datum { x_zero: center, y_zero: center, z_zero: top }
              safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
              step "RoundedPocketAndMirror" {
                apply mirror_x {
                  pocket { tool: em8, boundary: r_pkt, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }
                }
              }
              step "CircularPocket" {
                pocket { tool: em8, boundary: c_pkt, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }
              }
              step "ObroundSlot" {
                pocket { tool: em8, boundary: s_slot, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }
              }
              step "OuterRoundedProfile" {
                profile_outside { tool: em8, contour: outer, z_top: 0mm, z_bottom: -5mm, step_down: 5mm, speed: 8000 rpm, feed: 1000 mm/min, coolant: flood }
              }
            }
        "#;
        let res = compile_program(src, Some("mitsubishi_m80"), None, None);
        assert!(res.ok, "{}", res.validation.format_human());
        let gv = res.gcode_verification.as_ref().expect("gcode verification");
        assert!(gv.ok, "gcode verify failed: {:?}", gv.issues);
        let sim = res.simulation.as_ref().expect("sim");
        assert_eq!(sim.collision_count, 0, "unexpected collisions: {:?}", sim.collisions);

        let Some(CompiledGcode::Setups(map)) = res.gcode.as_ref() else { panic!("expected setups") };
        let nc = &map["setup_1"];
        let g02_count = nc.lines().filter(|l| l.starts_with("G02 ")).count();
        let g03_count = nc.lines().filter(|l| l.starts_with("G03 ")).count();
        // Outside climb profile emits G02 CW corners (4 corners)
        assert!(g02_count >= 4, "Expected >=4 G02 CW corner arcs on outside profile, got {g02_count}");
        // Inside climb pockets (2 mirrored rounded rects + circle + slot) emit G03 CCW arcs
        assert!(g03_count >= 16, "Expected >=16 G03 CCW arcs on pockets/circle/slot, got {g03_count}");

        // Also check golden examples sensor_bracket_mill3 & manifold_5sided_mill5 emit true G02/G03 arcs!
        let sb = compile_program(&example("sensor_bracket_mill3.cnc"), Some("mitsubishi_m80"), None, None);
        assert!(sb.ok);
        let Some(CompiledGcode::Setups(sb_map)) = sb.gcode.as_ref() else { panic!("expected setups") };
        let sb_arcs = sb_map["setup_1"].lines().filter(|l| l.starts_with("G02 ") || l.starts_with("G03 ")).count();
        assert!(sb_arcs >= 20, "Expected >=20 G02/G03 arcs in sensor_bracket_mill3, got {sb_arcs}");

        let mf = compile_program(&example("manifold_5sided_mill5.cnc"), Some("fanuc_5axis"), None, None);
        assert!(mf.ok);
        let Some(CompiledGcode::Setups(mf_map)) = mf.gcode.as_ref() else { panic!("expected setups") };
        let mf_arcs = mf_map["setup_1"].lines().filter(|l| l.starts_with("G02 ") || l.starts_with("G03 ")).count();
        assert!(mf_arcs >= 10, "Expected >=10 G02/G03 arcs in manifold_5sided_mill5, got {mf_arcs}");
    }

    #[test]
    fn mazak_vcn700d_matrix_nexus2_verifies_all_3axis_examples_and_g05_defect() {
        for ex_file in [
            "sensor_bracket_mill3.cnc",
            "bearing_plate_two_sided_mill3.cnc",
            "clamp_swap_plate_mill3.cnc",
            "curved_arm_two_hole_g68_mill3.cnc",
            "curved_link_dowel_pins_mill3.cnc",
            "drive_shaft_op2_flats.cnc",
            "large_plate_strap_g68_mill3.cnc",
            "manifold_flush_wall_mill3.cnc",
        ] {
            let src = example(ex_file);
            let res = compile_program_full(&src, Some("mazak_matrix_nexus2"), None, None, None, Some("standard"));
            assert!(
                res.ok,
                "{ex_file} on mazak_matrix_nexus2 failed:\n{}",
                res.validation.format_human()
            );
            let gv = res.gcode_verification.as_ref().expect("gcode verification present");
            assert!(gv.ok && gv.sim_collisions_total == 0, "{ex_file} Mazak verify issues: {:?}", gv.issues);
        }

        // Verify authentic Mazak Matrix Nexus 2 dialect on sensor_bracket_mill3
        let sb_src = example("sensor_bracket_mill3.cnc");
        let sb = compile_program_full(&sb_src, Some("mazak_matrix_nexus2"), None, None, None, Some("standard"));
        assert!(sb.ok);
        let Some(CompiledGcode::Setups(map)) = sb.gcode.as_ref() else { panic!("expected setups") };
        let nc = &map["setup_1"];
        assert!(nc.contains("PRE-STAGE NEXT CAT50 TOOL"), "Missing CAT50 next-tool pre-staging");
        assert!(nc.contains("G05 P2"), "Missing Mazak G05 P2 high-speed smoothing");
        assert!(nc.contains("G05 P0"), "Missing Mazak G05 P0 smoothing cancel");
        assert!(nc.contains("M29 S"), "Missing Mazak EIA M29 rigid tap sync");
        assert!(nc.contains("G99 G84"), "Missing Mazak G84 rigid tap");

        // Defect injection: removing G05 P0 cancel must be caught as CNC-GC02
        let (_, exp_opt) = validate_source(&sb_src);
        let exp = exp_opt.expect("expand sensor bracket");
        let (opt, _) = optimizer::optimize_program(&exp, None);
        let plan = compiler_mill3::compile_mill3(&opt);
        let mut bad_map = map.clone();
        bad_map.insert("setup_1".into(), nc.replace("G05 P0 (CANCEL HIGH-SPEED SMOOTHING)", "(REMOVED G05 P0)"));
        let bad_rep = verify_mill_gcode(&opt, &plan, &CompiledGcode::Setups(bad_map), "mazak_matrix_nexus2", None, SimResolution::Standard);
        assert!(
            !bad_rep.ok && bad_rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G05 P2")),
            "Expected CNC-GC02 for uncancelled G05 P2, got: {:?}",
            bad_rep.issues
        );
    }

    #[test]
    fn mazak_integrex_i200st_mill_turn_compiles_simulates_and_verifies() {
        let src = example("drive_hub_integrex_i200st.cnc");
        let res = compile_program_full(&src, Some("mazak_integrex_i200st"), None, None, None, Some("standard"));
        assert!(
            res.ok,
            "drive_hub_integrex_i200st failed:\n{}",
            res.validation.format_human()
        );
        let sim = res.simulation.as_ref().expect("mill-turn sim present");
        assert!(sim.ok && sim.collision_count == 0, "unexpected mill-turn collisions: {:?}", sim.collisions);
        let m5 = sim.setups[0].mill5.as_ref().expect("mill5 data present for INTEGREX");
        assert_eq!(m5.kinematics, "integrex_mill_turn_bc");
        let cad = m5.cad.as_ref().expect("3D boolean CAD solid present for INTEGREX");
        assert!(cad.initial_mesh.tri_count > 0 && cad.final_mesh.tri_count > 0);
        assert!(cad.final_mesh.edge_count > 0);

        let gv = res.gcode_verification.as_ref().expect("gcode verification present");
        assert!(gv.ok && gv.sim_collisions_total == 0, "INTEGREX gcode verify failed: {:?}", gv.issues);
        assert!(gv.max_deviation_mm <= 0.01, "max_deviation too high: {}", gv.max_deviation_mm);

        let Some(CompiledGcode::Setups(map)) = res.gcode.as_ref() else { panic!("expected setups") };
        let nc = &map["setup_1"];
        for tok in [
            "M202", "G18 G99", "G50 S3000", "G96 S", "G97 S", "G92 X",
            "M200", "G17 G94", "G68.2 ", "G53.1", "G69", "M212", "M210", "M203 S", "M51",
            "M511", "M306", "M207", "G28 W0.", "G55", "G03 ",
        ] {
            assert!(nc.contains(tok), "Missing expected INTEGREX Matrix 2 token '{tok}'");
        }
    }

    #[test]
    fn mill_turn_safety_validators_and_gcode_defect_injection() {
        // 1. Static safety rules CNC-MT01..05
        let bad_src = r#"
            clearnc v1
            program "BadMillTurn" { flavor: mill_turn, units: metric, material: "4140", author: engineer }
            machine { kinematics: integrex_mill_turn_bc, b_limits: -30deg..210deg, c_limits: -360deg..360deg, has_sub_spindle: false }
            stock { form: round_bar, dia: 50mm, stick_out: 90mm }
            tools {
              tool od1 { type: od_turn, insert: "CNMG120408", nose_rad: 0.8mm }
              tool em8 { type: flat_end_mill, dia: 8mm, flutes: 4, flute_len: 20mm, reach: 30mm, center_cutting: true }
              tool th1 { type: od_thread, form: "ISO_60" }
              tool co1 { type: part_off, width: 3mm, max_dia: 60mm }
            }
            profile p_bad (side: od) { start dia 0mm, z 0mm; line dia 40mm, z -90mm }
            contour f1 { rect center: (0mm, 0mm), size: (12mm, 12mm) }
            setup "S1" {
              workholding { main_chuck: hard_3jaw, grip_len: 20mm, jaw_face_z: -85mm, sub_spindle: false }
              safety { safe_index: (dia 150mm, z 50mm), clearance_rad: 2mm, clearance_z: 2mm }
              step "BadCSSAndChuck" {
                turn_rough { tool: od1, profile: p_bad, doc: 2mm, speed: 180 m/min, feed: 0.25 mm/rev }
                thread { tool: th1, side: od, spec: "M24x1.5", z_start: -1mm, z_end: -20mm, speed: 120 m/min }
              }
              step "BadToolAndB" {
                work_plane "OverB" (tilt_b: 225deg, rotate_c: 0deg, origin: (20mm, 0mm, -30mm)) {
                  pocket { tool: od1, boundary: f1, z_top: 0mm, z_bottom: -2mm, step_down: 2mm, speed: 3000 rpm, feed: 500 mm/min }
                }
              }
              step "BadTransfer" {
                part_transfer { sub_grip_len: 0mm, sync_rpm: 800 rpm, part_off_tool: co1, at_z: -70mm, speed: 100 m/min, feed: 0.08 mm/rev }
              }
            }
        "#;
        let (rep, _) = validate_source(bad_src);
        assert!(!rep.ok());
        for code in ["CNC-MT01", "CNC-MT02", "CNC-MT03", "CNC-MT04", "CNC-MT05"] {
            assert!(
                rep.diagnostics.iter().any(|d| d.code == code),
                "Missing expected {code} in:\n{}",
                rep.format_human()
            );
        }

        // 2. Post-G-code defect injection on drive_hub_integrex_i200st
        let good_src = example("drive_hub_integrex_i200st.cnc");
        let (_, exp_opt) = validate_source(&good_src);
        let exp = exp_opt.expect("expand drive hub");
        let plan = compiler_millturn::compile_millturn(&exp);
        let (nc_map, _) = post_millturn::post_millturn(&plan, "mazak_integrex_i200st", None, 6001).expect("post");

        // Defect A: remove M200 so live milling M203/G68.2 runs in M202 turning mode
        let mut bad_mode = nc_map.clone();
        bad_mode.insert("setup_1".into(), nc_map["setup_1"].replace("M200 (MAZAK MILLING MODE / C-AXIS ENABLE)", "(REMOVED M200)"));
        let rep_mode = verify_millturn_gcode(&exp, &plan, &CompiledGcode::Setups(bad_mode), "mazak_integrex_i200st", None, SimResolution::Standard);
        assert!(!rep_mode.ok && rep_mode.issues.iter().any(|i| i.rule == "gcode_mill_in_turn_mode"), "Expected gcode_mill_in_turn_mode");

        // Defect B: remove G69 cancel
        let mut bad_g69 = nc_map.clone();
        bad_g69.insert("setup_1".into(), nc_map["setup_1"].replace("G69 (CANCEL TILTED WORK PLANE)", "(REMOVED G69)"));
        let rep_g69 = verify_millturn_gcode(&exp, &plan, &CompiledGcode::Setups(bad_g69), "mazak_integrex_i200st", None, SimResolution::Standard);
        assert!(!rep_g69.ok && rep_g69.issues.iter().any(|i| i.rule == "gcode_twp_uncancelled"), "Expected gcode_twp_uncancelled");

        // Defect C: remove G50 clamp before G96
        let mut bad_g50 = nc_map.clone();
        bad_g50.insert("setup_1".into(), nc_map["setup_1"].replace("G50 S3000", "(REMOVED G50)"));
        let rep_g50 = verify_millturn_gcode(&exp, &plan, &CompiledGcode::Setups(bad_g50), "mazak_integrex_i200st", None, SimResolution::Standard);
        assert!(!rep_g50.ok && rep_g50.issues.iter().any(|i| i.rule == "gcode_g96_without_g50"), "Expected gcode_g96_without_g50");

        // Defect D: remove M511 sync before M306 sub-chuck clamp
        let mut bad_sync = nc_map.clone();
        bad_sync.insert("setup_1".into(), nc_map["setup_1"].replace("M511 (SYNCHRONIZE MAIN AND SUB-SPINDLE PHASE/SPEED)", "(REMOVED M511)"));
        let rep_sync = verify_millturn_gcode(&exp, &plan, &CompiledGcode::Setups(bad_sync), "mazak_integrex_i200st", None, SimResolution::Standard);
        assert!(!rep_sync.ok && rep_sync.issues.iter().any(|i| i.rule == "gcode_transfer_without_sync"), "Expected gcode_transfer_without_sync");
    }
}
