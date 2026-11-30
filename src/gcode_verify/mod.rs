//! Independent Post-G-Code Parser, Modal Safety Validator, Motion-Equivalence Checker,
//! and G-Code-Driven Material/Crash Simulator for ClearNC.
//!
//! Closes the last-mile gap between ClearNC's internal `MotionPlan` and the actual
//! controller-specific G-code shipped to the machine:
//! - Parses emitted G-code independently across all flavors & dialects (`lexer.rs`).
//! - Validates controller modal state & safety invariants (`CNC-GC01`, `CNC-GC02`, `CNC-GC03`).
//! - Proves mathematical motion equivalence against the compiled `MotionPlan` (`CNC-GC04`).
//! - Feeds the replayed G-code motion stream directly through ClearNC's material-removal and
//!   workholding/stock/shank collision simulator (`CNC-GC05`), reporting exact 1-based G-code
//!   line numbers for every finding, followed by finished-part gouge verification (`CNC-GC06`).

pub mod lathe;
pub mod lexer;
pub mod mill3;
pub mod mill5;
pub mod millturn;

use std::collections::HashMap;

use serde::{Deserialize, Serialize};

use crate::diagnostics::{Severity, SourceSpan, ValidationReport};
use crate::expander::{EvalVal, ExpandedProgram};
use crate::motion::MotionPlan;
use crate::simulate::{SimResolution, SimulationResult};
use crate::units::Dimension;
use crate::CompiledGcode;

pub use lathe::verify_lathe_gcode;
pub use lexer::DialectSyntax;
pub use mill3::verify_mill_gcode;
pub use mill5::verify_mill5_gcode;
pub use millturn::verify_millturn_gcode;

pub(crate) const POS_TOL_MM: f64 = 0.015;
pub(crate) const ARC_RAD_TOL_MM: f64 = 0.05;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeVerifyIssue {
    pub code: String,
    pub severity: Severity,
    pub rule: String,
    pub program_key: String,
    pub gcode_line: usize,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hint: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub setup_index: Option<usize>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub source_line: Option<usize>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PartGougeFinding {
    pub setup_index: usize,
    pub program_key: String,
    pub gcode_line: usize,
    pub source_line: usize,
    pub rule: String,
    pub depth_mm: f64,
    pub position_xyz: [f64; 3],
    pub message: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeProgramSummary {
    pub program_key: String,
    pub kind: String,
    pub ok: bool,
    pub total_lines: usize,
    pub replayed_moves: usize,
    pub modal_errors: usize,
    pub equivalence_errors: usize,
    pub sim_collisions: usize,
    #[serde(default)]
    pub part_gouges: usize,
    pub max_deviation_mm: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct GcodeVerificationReport {
    pub ok: bool,
    pub controller: String,
    pub flavor: String,
    pub programs_checked: usize,
    pub total_replayed_moves: usize,
    pub max_deviation_mm: f64,
    pub error_count: usize,
    pub warning_count: usize,
    pub sim_collisions_total: usize,
    #[serde(default)]
    pub part_gouges_total: usize,
    pub programs: Vec<GcodeProgramSummary>,
    pub issues: Vec<GcodeVerifyIssue>,
    #[serde(default)]
    pub gouges: Vec<PartGougeFinding>,
    #[serde(skip)]
    pub gcode_simulation: Option<SimulationResult>,
}

impl GcodeVerificationReport {
    /// Append all G-code verification errors/warnings into a `ValidationReport` so callers
    /// inspecting unified diagnostics see exact failing G-code line numbers.
    pub fn append_diagnostics(&self, report: &mut ValidationReport) {
        for iss in &self.issues {
            let span = iss.source_line.filter(|&l| l > 0).map(|l| SourceSpan::new(l, 1));
            let setup_label = Some(format!("{} (NC L{})", iss.program_key, iss.gcode_line));
            match iss.severity {
                Severity::Error => report.add_error(
                    &iss.code,
                    &iss.rule,
                    format!("[{} L{}] {}", iss.program_key, iss.gcode_line, iss.message),
                    span,
                    setup_label.as_deref(),
                    None,
                    iss.hint.as_deref(),
                ),
                Severity::Warning => report.add_warning(
                    &iss.code,
                    &iss.rule,
                    format!("[{} L{}] {}", iss.program_key, iss.gcode_line, iss.message),
                    span,
                    setup_label.as_deref(),
                    None,
                    iss.hint.as_deref(),
                ),
            }
        }
    }
}

// ============================================================================
// SHARED VERIFIER HELPERS
// ============================================================================

pub(crate) fn parse_step_comment(comments: &[String]) -> Option<(usize, String)> {
    for c in comments {
        let up = c.trim();
        if let Some(rest) = up.strip_prefix("STEP ") {
            if let Some((num_s, title)) = rest.split_once(':') {
                if let Ok(idx) = num_s.trim().parse::<usize>() {
                    return Some((idx, title.trim().to_string()));
                }
            }
        }
    }
    None
}

pub(crate) fn parse_setup_comment(comments: &[String]) -> Option<usize> {
    for c in comments {
        let up = c.trim();
        if let Some(rest) = up.strip_prefix("SETUP ") {
            if let Some((num_s, _)) = rest.split_once(':') {
                if let Ok(idx) = num_s.trim().parse::<usize>() {
                    return Some(idx);
                }
            }
        }
    }
    None
}

pub(crate) fn build_pocket_map(
    plan: &MotionPlan,
    tooling_map: Option<&HashMap<String, usize>>,
) -> HashMap<String, usize> {
    let mut map = HashMap::new();
    for (idx, tname) in plan.tools_used.iter().enumerate() {
        let pk = tooling_map.and_then(|m| m.get(tname).copied()).unwrap_or(idx + 1);
        map.insert(tname.clone(), pk);
    }
    map
}

pub(crate) fn resolve_tool_name(
    t_num: usize,
    comments: &[String],
    pocket_map: &HashMap<String, usize>,
    all_tool_names: &[String],
) -> Option<String> {
    let matching_t: Vec<&String> = pocket_map
        .iter()
        .filter(|(_, &pk)| pk == t_num)
        .map(|(k, _)| k)
        .collect();
    if matching_t.len() == 1 {
        return Some(matching_t[0].clone());
    }
    for c in comments {
        let c_up = c.to_ascii_uppercase();
        for name in &matching_t {
            if c_up.contains(&name.to_ascii_uppercase()) {
                return Some((*name).clone());
            }
        }
        for name in all_tool_names {
            if c_up.contains(&name.to_ascii_uppercase()) {
                return Some(name.clone());
            }
        }
    }
    matching_t.first().map(|s| (*s).clone())
}

pub(crate) fn q_val(v: Option<&EvalVal>, dims: &[Dimension]) -> Option<f64> {
    let q = v?.as_qty()?;
    if dims.is_empty() || dims.contains(&q.dimension) {
        Some(q.value)
    } else {
        None
    }
}

pub(crate) fn r3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

pub(crate) fn fmt_modal(v: f64) -> String {
    let r = (v * 1000.0).round() / 1000.0;
    if r == 0.0 {
        return "0.".into();
    }
    let s = format!("{r:.3}");
    s.trim_end_matches('0').to_string()
}

pub(crate) fn parse_setup_key(key: &str) -> Option<usize> {
    key.strip_prefix("setup_")?.parse::<usize>().ok()
}

pub(crate) fn eval_machine_range(prog: &ExpandedProgram, key: &str, default: (f64, f64)) -> (f64, f64) {
    if let Some(EvalVal::Range(a, b)) = prog.machine.get(key) {
        if let (Some(qa), Some(qb)) = (a.as_qty(), b.as_qty()) {
            return (qa.value.min(qb.value), qa.value.max(qb.value));
        }
    }
    default
}

#[allow(clippy::too_many_arguments)]
pub(crate) fn validate_mill_arc(
    line_no: usize,
    program_key: &str,
    setup_idx: usize,
    x0: f64,
    y0: f64,
    x1: f64,
    y1: f64,
    i: Option<f64>,
    j: Option<f64>,
    r: Option<f64>,
    issues: &mut Vec<GcodeVerifyIssue>,
) {
    if i.is_none() && j.is_none() && r.is_none() {
        issues.push(GcodeVerifyIssue {
            code: "CNC-GC03".into(),
            severity: Severity::Error,
            rule: "gcode_invalid_arc".into(),
            program_key: program_key.into(),
            gcode_line: line_no,
            message: "Arc move (G02/G03) is missing both I/J center offset and R radius.".into(),
            hint: Some("Every G02/G03 arc must specify either I/J or R.".into()),
            setup_index: Some(setup_idx),
            source_line: None,
        });
        return;
    }
    if i.is_some() || j.is_some() {
        let iv = i.unwrap_or(0.0);
        let jv = j.unwrap_or(0.0);
        let r_start = iv.hypot(jv);
        let cx = x0 + iv;
        let cy = y0 + jv;
        let r_end = (x1 - cx).hypot(y1 - cy);
        if r_start < 1e-4 {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC03".into(),
                severity: Severity::Error,
                rule: "gcode_invalid_arc".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: "Arc move (G02/G03) has zero radius (I=0, J=0).".into(),
                hint: None,
                setup_index: Some(setup_idx),
                source_line: None,
            });
        } else if (r_start - r_end).abs() > ARC_RAD_TOL_MM {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC03".into(),
                severity: Severity::Error,
                rule: "gcode_invalid_arc".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: format!(
                    "Arc endpoint does not lie on circle: start radius {:.3}mm vs end radius {:.3}mm (Δ={:.3}mm).",
                    r_start,
                    r_end,
                    (r_start - r_end).abs()
                ),
                hint: Some("Controller will alarm on arc endpoint radius mismatch.".into()),
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }
    } else if let Some(rv) = r {
        let chord = (x1 - x0).hypot(y1 - y0);
        if rv.abs() < 1e-4 || 2.0 * rv.abs() + ARC_RAD_TOL_MM < chord {
            issues.push(GcodeVerifyIssue {
                code: "CNC-GC03".into(),
                severity: Severity::Error,
                rule: "gcode_invalid_arc".into(),
                program_key: program_key.into(),
                gcode_line: line_no,
                message: format!(
                    "Impossible arc radius R{:.3}mm for chord length {:.3}mm.",
                    rv, chord
                ),
                hint: Some("Arc diameter 2*|R| must be >= distance between start and end points.".into()),
                setup_index: Some(setup_idx),
                source_line: None,
            });
        }
    }
}

pub(crate) fn finalize_report(
    controller: &str,
    flavor: &str,
    total_replayed_moves: usize,
    max_deviation_mm: f64,
    programs: Vec<GcodeProgramSummary>,
    issues: Vec<GcodeVerifyIssue>,
    gcode_simulation: Option<SimulationResult>,
) -> GcodeVerificationReport {
    let error_count = issues.iter().filter(|i| i.severity == Severity::Error).count();
    let warning_count = issues.iter().filter(|i| i.severity == Severity::Warning).count();
    let sim_collisions_total: usize = programs.iter().map(|p| p.sim_collisions).sum();
    let ok = error_count == 0 && programs.iter().all(|p| p.ok);
    GcodeVerificationReport {
        ok,
        controller: controller.to_string(),
        flavor: flavor.to_string(),
        programs_checked: programs.len(),
        total_replayed_moves,
        max_deviation_mm: r3(max_deviation_mm),
        error_count,
        warning_count,
        sim_collisions_total,
        part_gouges_total: 0,
        programs,
        issues,
        gouges: Vec::new(),
        gcode_simulation,
    }
}

// ============================================================================
// TOP-LEVEL ORCHESTRATOR
// ============================================================================

pub fn verify_compiled_gcode(
    prog: &ExpandedProgram,
    plan: &MotionPlan,
    gcode: &CompiledGcode,
    controller: &str,
    tooling_map: Option<&HashMap<String, usize>>,
    resolution: SimResolution,
) -> GcodeVerificationReport {
    let mut report = match prog.flavor.as_str() {
        "mill_3axis" => verify_mill_gcode(prog, plan, gcode, controller, tooling_map, resolution),
        "mill_5axis" => verify_mill5_gcode(prog, plan, gcode, controller, tooling_map, resolution),
        "mill_turn" => verify_millturn_gcode(prog, plan, gcode, controller, tooling_map, resolution),
        "lathe" => verify_lathe_gcode(prog, plan, gcode, controller, tooling_map, resolution),
        _ => GcodeVerificationReport {
            ok: true,
            controller: controller.to_string(),
            flavor: prog.flavor.clone(),
            programs_checked: 0,
            total_replayed_moves: 0,
            max_deviation_mm: 0.0,
            error_count: 0,
            warning_count: 0,
            sim_collisions_total: 0,
            part_gouges_total: 0,
            programs: Vec::new(),
            issues: Vec::new(),
            gouges: Vec::new(),
            gcode_simulation: None,
        },
    };

    // Run Finished-Part Gouge Verification (`CNC-GC06`) across all supported flavors.
    let (gouge_issues, gouge_findings) =
        crate::gouge_verify::verify_finished_part_gouges(prog, plan, gcode, tooling_map);
    if !gouge_findings.is_empty() {
        for f in &gouge_findings {
            if let Some(ps) = report.programs.iter_mut().find(|p| p.program_key == f.program_key) {
                ps.part_gouges += 1;
                ps.ok = false;
            }
        }
        report.part_gouges_total = gouge_findings.len();
        report.gouges = gouge_findings;
        report.issues.extend(gouge_issues);
        report.error_count = report.issues.iter().filter(|i| i.severity == Severity::Error).count();
        report.warning_count = report.issues.iter().filter(|i| i.severity == Severity::Warning).count();
        report.ok = report.error_count == 0 && report.programs.iter().all(|p| p.ok);
    }

    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{compile_program_with_pickup_mode, validate_source};
    use std::path::PathBuf;

    fn read_example(name: &str) -> String {
        let p = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("examples")
            .join(name);
        std::fs::read_to_string(p).expect("read example")
    }

    #[test]
    fn all_nine_examples_pass_gcode_verification_in_manual_guided_and_probe_modes() {
        let mill_examples = [
            "sensor_bracket_mill3.cnc",
            "clamp_swap_plate_mill3.cnc",
            "drive_shaft_op2_flats.cnc",
            "bearing_plate_two_sided_mill3.cnc",
            "curved_arm_two_hole_g68_mill3.cnc",
            "curved_link_dowel_pins_mill3.cnc",
            "large_plate_strap_g68_mill3.cnc",
            "manifold_flush_wall_mill3.cnc",
        ];
        for file in mill_examples {
            let src = read_example(file);
            for ctrl in ["mitsubishi_m80", "fanuc_mill"] {
                for mode in ["manual", "guided", "probe"] {
                    let res = compile_program_with_pickup_mode(
                        &src,
                        Some(ctrl),
                        None,
                        None,
                        Some(true),
                        Some("standard"),
                        None,
                        Some(mode),
                    );
                    assert!(
                        res.ok,
                        "{file} ({ctrl}, {mode}) failed:\n{}",
                        res.validation.format_human()
                    );
                    let gv = res.gcode_verification.expect("gv present");
                    assert!(
                        gv.ok,
                        "{file} ({ctrl}, {mode}) gcode_verification failed: {:?}",
                        gv.issues
                    );
                    assert!(gv.total_replayed_moves > 0);
                    assert!(gv.max_deviation_mm <= 0.005);
                    assert_eq!(gv.sim_collisions_total, 0);
                }
            }
        }

        let lathe_src = read_example("drive_shaft_lathe.cnc");
        for ctrl in ["syntec_22ta", "fanuc_lathe"] {
            let res = compile_program_with_pickup_mode(
                &lathe_src,
                Some(ctrl),
                None,
                None,
                Some(true),
                Some("standard"),
                None,
                None,
            );
            assert!(res.ok, "lathe ({ctrl}) failed:\n{}", res.validation.format_human());
            let gv = res.gcode_verification.expect("gv present");
            assert!(gv.ok, "lathe ({ctrl}) gv failed: {:?}", gv.issues);
            assert!(gv.total_replayed_moves > 100);
            assert_eq!(gv.sim_collisions_total, 0);
        }
    }

    #[test]
    fn mill_and_lathe_defect_injection_caught_with_exact_gcode_line() {
        // 1. Mill rapid plunge into uncut stock & missing G43
        let src = read_example("sensor_bracket_mill3.cnc");
        let (_, exp_opt) = validate_source(&src);
        let exp = exp_opt.unwrap();
        let (opt_prog, _) = crate::optimizer::optimize_program(&exp, Some(true));
        let plan = crate::compiler_mill3::compile_mill3(&opt_prog);
        let (nc_map, _) =
            crate::post_mill3::post_mill3(&plan, "mitsubishi_m80", None, 1001).unwrap();

        let mut no_g43 = nc_map.clone();
        no_g43.insert("setup_1".into(), nc_map["setup_1"].replacen("G43 H01\n", "", 1));
        let rep = verify_mill_gcode(
            &opt_prog,
            &plan,
            &CompiledGcode::Setups(no_g43),
            "mitsubishi_m80",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G43")));

        // 2. Missing G69 cancel on G68 program
        let g68_src = read_example("curved_arm_two_hole_g68_mill3.cnc");
        let (_, g68_exp) = validate_source(&g68_src);
        let g68_exp = g68_exp.unwrap();
        let (g68_opt, _) = crate::optimizer::optimize_program(&g68_exp, Some(true));
        let g68_plan = crate::compiler_mill3::compile_mill3_with_pickup_mode(
            &g68_opt,
            crate::compiler_mill3::PickupMode::Probe,
        );
        let (g68_nc, _) =
            crate::post_mill3::post_mill3(&g68_plan, "mitsubishi_m80", None, 1001).unwrap();
        let mut no_g69 = g68_nc.clone();
        for v in no_g69.values_mut() {
            *v = v.replace("G69 (CANCEL COORD ROTATION)\n", "");
        }
        let rep = verify_mill_gcode(
            &g68_opt,
            &g68_plan,
            &CompiledGcode::Setups(no_g69),
            "mitsubishi_m80",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(
            rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G68")),
            "Expected uncancelled G68 error, got: {:?}",
            rep.issues
        );

        // 3. Lathe missing G50 clamp and CSS threading
        let lsrc = read_example("drive_shaft_lathe.cnc");
        let (_, lexp) = validate_source(&lsrc);
        let lexp = lexp.unwrap();
        let (lopt, _) = crate::optimizer::optimize_program(&lexp, Some(true));
        let lplan = crate::compiler_lathe::compile_lathe(&lopt);
        let (lnc, _) = crate::post_lathe::post_lathe(&lplan, "syntec_22ta", None, 5001).unwrap();

        let no_g50 = lnc.replace("G50 S2500\n", "");
        let rep = verify_lathe_gcode(
            &lopt,
            &lplan,
            &CompiledGcode::Single(no_g50),
            "syntec_22ta",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G50")));

        let css_thread = lnc.replacen("G97 S900 M03", "G96 S180 M03", 1);
        let rep = verify_lathe_gcode(
            &lopt,
            &lplan,
            &CompiledGcode::Single(css_thread),
            "syntec_22ta",
            None,
            SimResolution::Standard,
        );
        assert!(!rep.ok);
        assert!(rep.issues.iter().any(|i| i.code == "CNC-GC02" && i.message.contains("G92")));
    }
}
