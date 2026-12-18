//! Multi-program manufacturing chain compiler and simulator (e.g. Op 1 Lathe → Op 2 3-Axis Mill).
//!
//! Each process stage remains a clean, standalone ClearNC program for its own machine,
//! while `compile_and_simulate_chain` executes stages in order, extracts the exact
//! finished turned solid (outer diameter + inner bore along length) from an upstream
//! turning stage, aligns it into the downstream milling fixture orientation, optionally
//! cross-checks it against the downstream program's self-contained revolved blank
//! declaration, and initializes the downstream 3D volumetric milling simulation directly
//! from the upstream finished workpiece.

use serde::{Deserialize, Serialize};

use crate::diagnostics::ValidationReport;
use crate::expander::EvalVal;
use crate::gcode_verify::GcodeVerificationReport;
use crate::motion::CompileOptions;
use crate::setup_card::PreFlightSetupCard;
use crate::simulate::SimulationResult;
use crate::turning_geom::{self, RevolvedBlankSpec, StockHandoffCheck};
use crate::{CompiledGcode, CompileResult};

/// Optional alignment and cross-check controls when handing off finished stock
/// from an upstream stage (e.g. Op 1 Lathe) into a downstream stage (e.g. Op 2 Mill).
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ChainHandoffOptions {
    /// Target spindle/part axis in the downstream fixture (`"x"`, `"y"`, or `"z"`).
    /// When omitted, inherits `stock.axis` from the downstream program (default `"x"`).
    #[serde(default)]
    pub axis: Option<String>,
    /// Mirror the turned blank end-for-end along its axis before placing into the downstream fixture.
    #[serde(default)]
    pub flip_axial: Option<bool>,
    /// Radial/length tolerance in mm when cross-checking upstream finished stock against
    /// a downstream program's standalone declared `stock { form: revolved, ... }` (default `0.25` mm).
    #[serde(default)]
    pub match_tolerance_mm: Option<f64>,
    /// Whether to initialize the downstream 3D simulation directly from the upstream finished
    /// workpiece (default `true`). Set `false` to cross-check only while simulating the downstream
    /// program's own declared stock.
    #[serde(default)]
    pub use_upstream_stock: Option<bool>,
}

/// One ordered process stage in a multi-program manufacturing route.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChainStageInput {
    #[serde(default)]
    pub id: Option<String>,
    #[serde(default)]
    pub title: Option<String>,
    pub source: String,
    #[serde(default)]
    pub controller: Option<String>,
    #[serde(default)]
    pub program_number: Option<u32>,
    #[serde(default)]
    pub optimize_tool_changes: Option<bool>,
    #[serde(default)]
    pub has_probe: Option<bool>,
    #[serde(default)]
    pub pickup_mode: Option<String>,
    #[serde(default)]
    pub handoff: Option<ChainHandoffOptions>,
}

/// Multi-stage compilation and chained simulation request.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChainRequest {
    pub stages: Vec<ChainStageInput>,
    #[serde(default)]
    pub resolution: Option<String>,
}

/// Result for a single stage inside a [`ChainResult`].
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChainStageResult {
    pub id: String,
    pub title: String,
    pub ok: bool,
    pub program_name: Option<String>,
    pub flavor: Option<String>,
    pub controller: Option<String>,
    pub estimated_cycle_seconds: Option<f64>,
    pub validation: ValidationReport,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gcode: Option<CompiledGcode>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub gcode_verification: Option<GcodeVerificationReport>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub simulation: Option<SimulationResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub setup_card: Option<PreFlightSetupCard>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub handoff_check: Option<StockHandoffCheck>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub finished_revolved_stock: Option<RevolvedBlankSpec>,
}

/// Aggregated result for an ordered multi-program manufacturing route.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChainResult {
    pub ok: bool,
    pub handoff_ok: bool,
    pub total_cycle_seconds: f64,
    pub stages: Vec<ChainStageResult>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub handoff_checks: Vec<StockHandoffCheck>,
}

fn parse_axis_char(s: Option<&str>) -> Option<char> {
    let raw = s?.trim().to_ascii_lowercase();
    match raw.as_str() {
        "x" => Some('x'),
        "y" => Some('y'),
        "z" => Some('z'),
        _ => None,
    }
}

/// Extract the finished turned solid from the last lathe setup of a compiled stage.
fn extract_finished_lathe_revolved(
    res: &CompileResult,
    prog_name: &str,
) -> Option<RevolvedBlankSpec> {
    let sim = res.simulation.as_ref()?;
    let ldata = sim.setups.iter().rev().find_map(|s| s.lathe.as_ref())?;
    RevolvedBlankSpec::from_lathe_bins(
        &ldata.z_bins,
        &ldata.final_od_r,
        &ldata.final_id_r,
        'x',
        Some(prog_name.to_string()),
    )
}

/// Compile and simulate an ordered chain of separate ClearNC programs (for example:
/// Op 1 Lathe Turning → Op 2 3-Axis VMC Milling), handing off exact finished stock
/// and verifying consistency when downstream programs also embed their expected blank.
pub fn compile_and_simulate_chain(req: &ChainRequest) -> ChainResult {
    let mut stage_results: Vec<ChainStageResult> = Vec::with_capacity(req.stages.len());
    let mut handoff_checks: Vec<StockHandoffCheck> = Vec::new();
    let mut all_ok = !req.stages.is_empty();
    let mut handoff_ok = true;
    let mut total_cycle_seconds = 0.0_f64;

    // Tracks the most recent finished turned solid carried forward along the chain:
    // (source_stage_id, source_program_name, RevolvedBlankSpec)
    let mut upstream_revolved_state: Option<(String, String, RevolvedBlankSpec)> = None;

    for (idx, st) in req.stages.iter().enumerate() {
        let stage_id = st
            .id
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| format!("stage_{}", idx + 1));

        let opts = CompileOptions {
            controller: st
                .controller
                .as_deref()
                .map(str::trim)
                .filter(|s| !s.is_empty())
                .map(str::to_string),
            program_number: st.program_number,
            optimize_tool_changes: st.optimize_tool_changes,
            resolution: req.resolution.clone(),
            ..Default::default()
        };

        // Pre-validate/expand so we know the downstream program's flavor, axis, and standalone
        // expected revolved blank (if any) before compiling & simulating.
        let (report, expanded_opt, auto_ops, auto_defaults_audit, multi_tool_plans) =
            crate::validate_source_for_controller_with_auto(&st.source, opts.controller.as_deref());

        let mut stage_handoff_check: Option<StockHandoffCheck> = None;
        let mut aligned_upstream_for_sim: Option<RevolvedBlankSpec> = None;
        let mut extra_warning_msg: Option<(String, Option<String>)> = None;

        if let Some(ref exp) = expanded_opt {
            if exp.flavor == "mill_3axis" {
                if let Some((ref src_id, ref src_prog, ref up_rev)) = upstream_revolved_state {
                    let h_opts = st.handoff.as_ref();
                    let declared_axis = parse_axis_char(exp.stock.get("axis").and_then(EvalVal::as_str));
                    let target_axis = parse_axis_char(h_opts.and_then(|h| h.axis.as_deref()))
                        .or(declared_axis)
                        .unwrap_or('x');
                    let mut aligned = up_rev.with_axis(target_axis);
                    if h_opts.and_then(|h| h.flip_axial).unwrap_or(false) {
                        aligned = aligned.flipped_axial();
                    }

                    // Cross-check against standalone declared revolved stock if present.
                    if let Some(expected_rev) = turning_geom::extract_revolved_stock(exp) {
                        let default_tol = match req.resolution.as_deref() {
                            Some("ultra") => 0.25,
                            Some("high") => 0.35,
                            _ => 0.50,
                        };
                        let tol = h_opts
                            .and_then(|h| h.match_tolerance_mm)
                            .unwrap_or(default_tol)
                            .max(0.05);
                        let check = aligned.compare_with(
                            &expected_rev,
                            src_id,
                            &stage_id,
                            src_prog,
                            &exp.name,
                            tol,
                        );
                        if !check.matched {
                            handoff_ok = false;
                            let summary = if check.warnings.is_empty() {
                                format!(
                                    "Chained stock mismatch between '{}' and '{}': max OD diff {:.2}mm, max ID diff {:.2}mm, length diff {:.2}mm (tol {:.2}mm).",
                                    src_prog,
                                    exp.name,
                                    check.max_od_deviation_mm,
                                    check.max_id_deviation_mm,
                                    check.length_deviation_mm,
                                    check.tolerance_mm
                                )
                            } else {
                                check.warnings.join(" ")
                            };
                            extra_warning_msg = Some((
                                summary,
                                Some("Update the downstream revolved blank profile to match the finished upstream turning profile, or check axial flip/orientation.".to_string()),
                            ));
                        }
                        handoff_checks.push(check.clone());
                        stage_handoff_check = Some(check);
                    }

                    if h_opts.and_then(|h| h.use_upstream_stock).unwrap_or(true) {
                        aligned_upstream_for_sim = Some(aligned);
                    }
                }
            }
        }

        let mut compile_res = match expanded_opt {
            Some(exp) => crate::compile_expanded_with_upstream(
                exp,
                report,
                auto_ops,
                auto_defaults_audit,
                multi_tool_plans,
                &opts,
                st.has_probe,
                st.pickup_mode.as_deref(),
                aligned_upstream_for_sim.as_ref(),
            ),
            None => CompileResult {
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
            },
        };

        if let Some((msg, hint)) = extra_warning_msg {
            compile_res.validation.add_warning(
                "CNC-CHAIN01",
                "chained_stock_mismatch",
                msg,
                None,
                None,
                None,
                hint.as_deref(),
            );
        }

        let prog_label = compile_res
            .program_name
            .clone()
            .unwrap_or_else(|| stage_id.clone());
        let title = st
            .title
            .as_deref()
            .map(str::trim)
            .filter(|s| !s.is_empty())
            .map(str::to_string)
            .unwrap_or_else(|| prog_label.clone());

        let mut finished_revolved_stock = None;
        if compile_res.flavor.as_deref() == Some("lathe") {
            if let Some(rev) = extract_finished_lathe_revolved(&compile_res, &prog_label) {
                upstream_revolved_state = Some((stage_id.clone(), prog_label.clone(), rev.clone()));
                finished_revolved_stock = Some(rev);
            }
        }

        if !compile_res.ok {
            all_ok = false;
        }
        if let Some(sec) = compile_res.estimated_cycle_seconds {
            if sec.is_finite() && sec > 0.0 {
                total_cycle_seconds += sec;
            }
        }

        stage_results.push(ChainStageResult {
            id: stage_id,
            title,
            ok: compile_res.ok,
            program_name: compile_res.program_name,
            flavor: compile_res.flavor,
            controller: compile_res.controller,
            estimated_cycle_seconds: compile_res.estimated_cycle_seconds,
            validation: compile_res.validation,
            gcode: compile_res.gcode,
            gcode_verification: compile_res.gcode_verification,
            simulation: compile_res.simulation,
            setup_card: compile_res.setup_card,
            handoff_check: stage_handoff_check,
            finished_revolved_stock,
        });
    }

    ChainResult {
        ok: all_ok,
        handoff_ok,
        total_cycle_seconds: (total_cycle_seconds * 100.0).round() / 100.0,
        stages: stage_results,
        handoff_checks,
    }
}
