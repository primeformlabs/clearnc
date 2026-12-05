//! Standalone ClearNC v1 CLI (`clearnc validate|compile|inspect|trace|schema|serve`).

use std::env;
use std::fs;
#[cfg(feature = "serve")]
use std::path::PathBuf;
use std::process::ExitCode;

use clearnc::schema::build_schema;
#[cfg(feature = "serve")]
use clearnc::serve::{load_examples, resolve_examples_dir, serve, ServerConfig};
use clearnc::{compile_program_full, simulate_source_full, validate_source_for_controller, CompiledGcode};

fn print_usage() {
    eprintln!(
        "Usage:\n\
         \x20 clearnc <validate|compile|inspect|trace|simulate> <file.cnc> [--controller NAME] [--line N] [--strict] [--resolution standard|high|ultra] [--json]\n\
         \x20 clearnc schema\n\
         \x20 clearnc examples-json [--examples-dir examples]\n\
         \x20 clearnc serve [--port 4710] [--web-dir web] [--examples-dir examples] [--host 127.0.0.1]"
    );
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        print_usage();
        return ExitCode::FAILURE;
    }

    let cmd = args[0].as_str();

    if cmd == "schema" {
        let schema = build_schema();
        match serde_json::to_string_pretty(&schema) {
            Ok(json) => {
                println!("{json}");
                return ExitCode::SUCCESS;
            }
            Err(e) => {
                eprintln!("Failed to serialize schema: {e}");
                return ExitCode::FAILURE;
            }
        }
    }

    #[cfg(feature = "serve")]
    if cmd == "examples-json" {
        let mut ex_dir: Option<PathBuf> = None;
        let mut i = 1;
        while i < args.len() {
            if args[i] == "--examples-dir" && i + 1 < args.len() {
                ex_dir = Some(PathBuf::from(&args[i + 1]));
                i += 2;
            } else {
                i += 1;
            }
        }
        let dir = ex_dir.unwrap_or_else(|| resolve_examples_dir(PathBuf::from("web").as_path()));
        let examples = load_examples(&dir);
        match serde_json::to_string_pretty(&examples) {
            Ok(json) => {
                println!("{json}");
                return ExitCode::SUCCESS;
            }
            Err(e) => {
                eprintln!("Failed to serialize examples: {e}");
                return ExitCode::FAILURE;
            }
        }
    }

    #[cfg(feature = "serve")]
    if cmd == "serve" {
        let mut host = "127.0.0.1".to_string();
        let mut port: u16 = 4710;
        let mut web_dir = PathBuf::from("web");
        let mut examples_dir: Option<PathBuf> = None;

        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "--port" if i + 1 < args.len() => {
                    match args[i + 1].parse::<u16>() {
                        Ok(p) => port = p,
                        Err(_) => {
                            eprintln!("Invalid --port value '{}'", args[i + 1]);
                            return ExitCode::FAILURE;
                        }
                    }
                    i += 2;
                }
                "--host" if i + 1 < args.len() => {
                    host = args[i + 1].clone();
                    i += 2;
                }
                "--web-dir" if i + 1 < args.len() => {
                    web_dir = PathBuf::from(&args[i + 1]);
                    i += 2;
                }
                "--examples-dir" if i + 1 < args.len() => {
                    examples_dir = Some(PathBuf::from(&args[i + 1]));
                    i += 2;
                }
                "--help" | "-h" => {
                    print_usage();
                    return ExitCode::SUCCESS;
                }
                other => {
                    eprintln!("Unknown serve option '{other}'");
                    print_usage();
                    return ExitCode::FAILURE;
                }
            }
        }

        let ex_dir = examples_dir.unwrap_or_else(|| resolve_examples_dir(&web_dir));
        let cfg = ServerConfig::new(host, port, web_dir, ex_dir);
        return match serve(cfg) {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("Server failed: {e}");
                ExitCode::FAILURE
            }
        };
    }

    if args.len() < 2 {
        print_usage();
        return ExitCode::FAILURE;
    }

    let file = &args[1];
    let source = match fs::read_to_string(file) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("Failed to read {file}: {e}");
            return ExitCode::FAILURE;
        }
    };

    let mut controller: Option<&str> = None;
    let mut trace_line: Option<usize> = None;
    let mut as_json = false;
    let mut optimize_override: Option<bool> = None;
    let mut resolution: Option<&str> = None;
    let mut i = 2;
    while i < args.len() {
        if args[i] == "--controller" && i + 1 < args.len() {
            controller = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--line" && i + 1 < args.len() {
            trace_line = args[i + 1].parse().ok();
            i += 2;
        } else if args[i] == "--resolution" && i + 1 < args.len() {
            resolution = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--json" {
            as_json = true;
            i += 1;
        } else if args[i] == "--strict" || args[i] == "--no-optimize" {
            optimize_override = Some(false);
            i += 1;
        } else if args[i] == "--batched" {
            optimize_override = Some(true);
            i += 1;
        } else {
            i += 1;
        }
    }

    match cmd {
        "validate" => {
            // Same machine-aware checks `compile --controller` runs (spindle, travel, dialect limits).
            let (report, _) = validate_source_for_controller(&source, controller);
            println!("{}", report.format_human());
            if report.ok() { ExitCode::SUCCESS } else { ExitCode::FAILURE }
        }
        "simulate" => {
            let (report, sim_opt, exp_opt, opt_summary) =
                simulate_source_full(&source, optimize_override, resolution);
            if as_json {
                let payload = serde_json::json!({
                    "ok": report.ok() && sim_opt.as_ref().is_none_or(|s| s.ok),
                    "program_name": exp_opt.as_ref().map(|e| &e.name),
                    "flavor": exp_opt.as_ref().map(|e| &e.flavor),
                    "validation": report,
                    "simulation": sim_opt,
                    "optimization": opt_summary,
                });
                println!("{}", serde_json::to_string_pretty(&payload).unwrap_or_default());
                return if report.ok() { ExitCode::SUCCESS } else { ExitCode::FAILURE };
            }
            if let Some(sim) = sim_opt {
                println!(
                    "Simulation: {} ({}) — {} setup(s), {} collision(s)",
                    exp_opt.as_ref().map(|e| e.name.as_str()).unwrap_or("?"),
                    sim.flavor,
                    sim.setups.len(),
                    sim.collision_count
                );
                if let Some(opt) = opt_summary {
                    println!(
                        "Tool order: {} ({} -> {} tool changes, saved {} / {:.1} s)",
                        opt.policy,
                        opt.tool_changes_before,
                        opt.tool_changes_after,
                        opt.tool_changes_saved,
                        opt.time_saved_seconds
                    );
                }
                for su in &sim.setups {
                    println!(
                        "  Setup {}: {} ({} segments)",
                        su.setup_index,
                        su.title,
                        su.segments.len()
                    );
                }
                for c in &sim.collisions {
                    println!(
                        "  [{}] line {} ({} -> {}): {}",
                        c.code, c.source_line, c.setup_title, c.step_title, c.message
                    );
                }
                if sim.ok && report.ok() {
                    ExitCode::SUCCESS
                } else {
                    if !report.ok() {
                        eprintln!("{}", report.format_human());
                    }
                    ExitCode::FAILURE
                }
            } else {
                eprintln!("{}", report.format_human());
                ExitCode::FAILURE
            }
        }
        "compile" => {
            let res = compile_program_full(&source, controller, None, None, optimize_override, resolution);
            if as_json {
                println!("{}", serde_json::to_string_pretty(&res).unwrap_or_default());
                return if res.ok { ExitCode::SUCCESS } else { ExitCode::FAILURE };
            }
            if !res.ok {
                eprintln!("{}", res.validation.format_human());
                return ExitCode::FAILURE;
            }
            match res.gcode {
                Some(CompiledGcode::Single(nc)) => print!("{nc}"),
                Some(CompiledGcode::Setups(map)) => {
                    for (k, nc) in map {
                        println!("=== {k} ===\n{nc}");
                    }
                }
                None => {}
            }
            if let Some(setup_nc) = res.tool_setup_gcode {
                println!("=== tool_setup ===\n{setup_nc}");
            }
            ExitCode::SUCCESS
        }
        "inspect" => {
            let res = compile_program_full(&source, controller, None, None, optimize_override, resolution);
            if !res.ok {
                eprintln!("{}", res.validation.format_human());
                return ExitCode::FAILURE;
            }
            println!(
                "Program : {} ({})",
                res.program_name.as_deref().unwrap_or("?"),
                res.flavor.as_deref().unwrap_or("?")
            );
            println!("Est time: {:.1} s", res.estimated_cycle_seconds.unwrap_or(0.0));
            if let Some(opt) = res.optimization {
                println!(
                    "Tools   : {} ({} -> {} changes, saved {} / {:.1} s)",
                    opt.policy,
                    opt.tool_changes_before,
                    opt.tool_changes_after,
                    opt.tool_changes_saved,
                    opt.time_saved_seconds
                );
            }
            if let Some(gv) = res.gcode_verification {
                println!(
                    "G-code  : {} ({} program(s), {} replayed moves, max dev {:.3}mm, {} crash(es), {} error(s))",
                    if gv.ok { "VERIFIED" } else { "FAILED" },
                    gv.programs_checked,
                    gv.total_replayed_moves,
                    gv.max_deviation_mm,
                    gv.sim_collisions_total,
                    gv.error_count
                );
            }
            if let Some(smap) = res.source_map {
                println!("Steps   :");
                for e in smap.entries {
                    println!(
                        "  [Setup {} / Step {}] {} (src line {} -> NC lines {}-{})",
                        e.setup_index, e.step_index, e.step_title, e.source_line, e.gcode_start_line, e.gcode_end_line
                    );
                }
            }
            ExitCode::SUCCESS
        }
        "trace" => {
            let Some(ln) = trace_line else {
                eprintln!("--line <N> is required for trace");
                return ExitCode::FAILURE;
            };
            let res = compile_program_full(&source, controller, None, None, optimize_override, resolution);
            if !res.ok {
                eprintln!("{}", res.validation.format_human());
                return ExitCode::FAILURE;
            }
            if let Some(hit) = res.source_map.and_then(|s| s.step_for_gcode_line(ln).cloned()) {
                println!(
                    "G-code line {ln} -> Setup {} ({}) -> Step {}: {} (ClearNC line {})",
                    hit.setup_index, hit.setup_title, hit.step_index, hit.step_title, hit.source_line
                );
                ExitCode::SUCCESS
            } else {
                eprintln!("No step mapped for G-code line {ln}");
                ExitCode::FAILURE
            }
        }
        _ => {
            eprintln!("Unknown command '{cmd}'");
            print_usage();
            ExitCode::FAILURE
        }
    }
}
