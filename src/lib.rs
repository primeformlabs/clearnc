//! ClearNC v1 standalone pure-Rust compiler, static safety validator, and post-processor library.

pub mod ast;
pub mod cad_csg3d;
pub mod compiler_lathe;
pub mod compiler_mill3;
pub mod compiler_mill5;
pub mod diagnostics;
pub mod expander;
pub mod gcode_verify;
pub mod lexer;
pub mod motion;
pub mod optimizer;
pub mod parser;
pub mod post_lathe;
pub mod post_mill3;
pub mod post_mill5;
pub mod schema;
#[cfg(not(target_arch = "wasm32"))]
pub mod serve;
pub mod simulate;
pub mod simulate_mill5;
pub mod units;
pub mod validator;
pub mod wasm;

use std::collections::{BTreeMap, HashMap};

use serde::{Deserialize, Serialize};

pub use diagnostics::{Diagnostic, Severity, SourceSpan, ValidationReport};
pub use expander::ExpandedProgram;
pub use gcode_verify::{
    verify_compiled_gcode, verify_lathe_gcode, verify_mill5_gcode, verify_mill_gcode,
    GcodeProgramSummary, GcodeVerificationReport, GcodeVerifyIssue,
};
pub use motion::{MotionPlan, Move, SetupMotion, SourceMap, TraceEntry};
pub use optimizer::{optimize_program, OptimizationSummary};
pub use parser::{parse, ParseError};
pub use schema::{build_schema, ClearncSchema, ControllerSchema, OperationSchema, ParamSchema, TransformSchema};
pub use simulate::{
    simulate_program, simulate_program_with_resolution, SimCollision, SimResolution, SimSegment, SimulationResult,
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
}

pub fn validate_source(source: &str) -> (ValidationReport, Option<ExpandedProgram>) {
    let mut report = ValidationReport::default();
    let ast = match parse(source) {
        Ok(a) => a,
        Err(e) => {
            report.add_error("CNC-SYN", "syntax_error", e.message, Some(e.span), None, None, None);
            return (report, None);
        }
    };
    let expanded = expander::expand_program(&ast, &mut report);
    validator::validate_program(&expanded, &mut report);
    (report, Some(expanded))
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
    let (mut report, expanded_opt) = validate_source(source);
    let Some(expanded) = expanded_opt else {
        return (report, None, None, None);
    };
    if expanded.setups.is_empty() || !matches!(expanded.flavor.as_str(), "lathe" | "mill_3axis" | "mill_5axis") {
        return (report, None, Some(expanded), None);
    }
    let (optimized, opt_summary) = optimizer::optimize_program(&expanded, optimize_tool_changes);
    let plan = if optimized.flavor == "lathe" {
        compiler_lathe::compile_lathe(&optimized)
    } else if optimized.flavor == "mill_5axis" {
        compiler_mill5::compile_mill5(&optimized)
    } else {
        let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
        compiler_mill3::compile_mill3_with_pickup_mode(&optimized, mode)
    };
    let sim = simulate::simulate_program_with_resolution(&optimized, &plan, SimResolution::from_opt(resolution));
    sim.append_diagnostics(&mut report);
    (report, Some(sim), Some(optimized), Some(opt_summary))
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
    let sim_res = SimResolution::from_opt(resolution);
    let (mut report, expanded_opt) = validate_source(source);
    let Some(expanded) = expanded_opt else {
        return CompileResult {
            ok: false,
            program_name: None,
            flavor: None,
            controller: None,
            estimated_cycle_seconds: None,
            validation: report,
            gcode: None,
            source_map: None,
            motion_plan: None,
            simulation: None,
            optimization: None,
            gcode_verification: None,
        };
    };

    match expanded.flavor.as_str() {
        "lathe" => {
            let ctrl = controller.unwrap_or("syntec_22ta");
            let (optimized, opt_summary) = optimizer::optimize_program(&expanded, optimize_tool_changes);
            let plan = compiler_lathe::compile_lathe(&optimized);
            let est = plan.estimate_cycle_seconds(15000.0, 6.0);
            let sim = if optimized.setups.is_empty() {
                None
            } else {
                let s = simulate::simulate_program_with_resolution(&optimized, &plan, sim_res);
                s.append_diagnostics(&mut report);
                Some(s)
            };
            if !report.ok() {
                return CompileResult {
                    ok: false,
                    program_name: Some(optimized.name),
                    flavor: Some(optimized.flavor),
                    controller: Some(ctrl.into()),
                    estimated_cycle_seconds: Some(est),
                    validation: report,
                    gcode: None,
                    source_map: None,
                    motion_plan: Some(plan),
                    simulation: sim,
                    optimization: Some(opt_summary),
                    gcode_verification: None,
                };
            }
            match post_lathe::post_lathe(&plan, ctrl, tooling_map, program_number.unwrap_or(5001)) {
                Ok((nc, smap)) => {
                    let gcode = CompiledGcode::Single(nc);
                    let gc_verify = gcode_verify::verify_compiled_gcode(
                        &optimized,
                        &plan,
                        &gcode,
                        ctrl,
                        tooling_map,
                        sim_res,
                    );
                    if !gc_verify.ok {
                        gc_verify.append_diagnostics(&mut report);
                    }
                    let ok = report.ok() && gc_verify.ok;
                    CompileResult {
                        ok,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: Some(gcode),
                        source_map: Some(smap),
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: Some(gc_verify),
                    }
                }
                Err(msg) => {
                    report.add_error("CNC-POST", "post_error", msg, None, None, None, None);
                    CompileResult {
                        ok: false,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: None,
                        source_map: None,
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: None,
                    }
                }
            }
        }
        "mill_3axis" => {
            let ctrl = controller.unwrap_or("mitsubishi_m80");
            let (optimized, opt_summary) = optimizer::optimize_program(&expanded, optimize_tool_changes);
            let mode = compiler_mill3::PickupMode::resolve(pickup_mode, has_probe);
            let plan = compiler_mill3::compile_mill3_with_pickup_mode(&optimized, mode);
            let est = plan.estimate_cycle_seconds(15000.0, 6.0);
            let sim = if optimized.setups.is_empty() {
                None
            } else {
                let s = simulate::simulate_program_with_resolution(&optimized, &plan, sim_res);
                s.append_diagnostics(&mut report);
                Some(s)
            };
            if !report.ok() {
                return CompileResult {
                    ok: false,
                    program_name: Some(optimized.name),
                    flavor: Some(optimized.flavor),
                    controller: Some(ctrl.into()),
                    estimated_cycle_seconds: Some(est),
                    validation: report,
                    gcode: None,
                    source_map: None,
                    motion_plan: Some(plan),
                    simulation: sim,
                    optimization: Some(opt_summary),
                    gcode_verification: None,
                };
            }
            match post_mill3::post_mill3(&plan, ctrl, tooling_map, program_number.unwrap_or(1001)) {
                Ok((nc_map, smap)) => {
                    let gcode = CompiledGcode::Setups(nc_map);
                    let gc_verify = gcode_verify::verify_compiled_gcode(
                        &optimized,
                        &plan,
                        &gcode,
                        ctrl,
                        tooling_map,
                        sim_res,
                    );
                    if !gc_verify.ok {
                        gc_verify.append_diagnostics(&mut report);
                    }
                    let ok = report.ok() && gc_verify.ok;
                    CompileResult {
                        ok,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: Some(gcode),
                        source_map: Some(smap),
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: Some(gc_verify),
                    }
                }
                Err(msg) => {
                    report.add_error("CNC-POST", "post_error", msg, None, None, None, None);
                    CompileResult {
                        ok: false,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: None,
                        source_map: None,
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: None,
                    }
                }
            }
        }
        "mill_5axis" => {
            let ctrl = controller.unwrap_or("fanuc_5axis");
            let (optimized, opt_summary) = optimizer::optimize_program(&expanded, optimize_tool_changes);
            let plan = compiler_mill5::compile_mill5(&optimized);
            let est = plan.estimate_cycle_seconds(15000.0, 6.0);
            let sim = if optimized.setups.is_empty() {
                None
            } else {
                let s = simulate::simulate_program_with_resolution(&optimized, &plan, sim_res);
                s.append_diagnostics(&mut report);
                Some(s)
            };
            if !report.ok() {
                return CompileResult {
                    ok: false,
                    program_name: Some(optimized.name),
                    flavor: Some(optimized.flavor),
                    controller: Some(ctrl.into()),
                    estimated_cycle_seconds: Some(est),
                    validation: report,
                    gcode: None,
                    source_map: None,
                    motion_plan: Some(plan),
                    simulation: sim,
                    optimization: Some(opt_summary),
                    gcode_verification: None,
                };
            }
            match post_mill5::post_mill5(&plan, ctrl, tooling_map, program_number.unwrap_or(5001)) {
                Ok((nc_map, smap)) => {
                    let gcode = CompiledGcode::Setups(nc_map);
                    let gc_verify = gcode_verify::verify_compiled_gcode(
                        &optimized,
                        &plan,
                        &gcode,
                        ctrl,
                        tooling_map,
                        sim_res,
                    );
                    if !gc_verify.ok {
                        gc_verify.append_diagnostics(&mut report);
                    }
                    let ok = report.ok() && gc_verify.ok;
                    CompileResult {
                        ok,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: Some(gcode),
                        source_map: Some(smap),
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: Some(gc_verify),
                    }
                }
                Err(msg) => {
                    report.add_error("CNC-POST", "post_error", msg, None, None, None, None);
                    CompileResult {
                        ok: false,
                        program_name: Some(optimized.name),
                        flavor: Some(optimized.flavor),
                        controller: Some(ctrl.into()),
                        estimated_cycle_seconds: Some(est),
                        validation: report,
                        gcode: None,
                        source_map: None,
                        motion_plan: Some(plan),
                        simulation: sim,
                        optimization: Some(opt_summary),
                        gcode_verification: None,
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
                source_map: None,
                motion_plan: None,
                simulation: None,
                optimization: None,
                gcode_verification: None,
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
}
