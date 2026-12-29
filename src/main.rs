//! Standalone ClearNC v1 CLI (`clearnc validate|compile|certify|inspect|trace|schema|serve`).

use std::env;
use std::fs;
use std::io::Read;
#[cfg(feature = "serve")]
use std::path::PathBuf;
use std::process::ExitCode;

use clearnc::agent_cli::{
    compact_compile_json, explain_diagnostic, list_machines, render_guide, show_symbol,
};
use clearnc::certify::{
    certify_program, format_human_certificate, CertifyExecOptions, CertifyRequest,
};
use clearnc::schema::build_schema;
#[cfg(feature = "serve")]
use clearnc::serve::{load_examples, resolve_examples_dir, serve, ServerConfig};
use clearnc::{
    check_source_fast, compile_program_full, format_program, parse, simulate_source_full,
    CompiledGcode,
};

fn read_input_source(file_arg: &str) -> Result<String, String> {
    if file_arg == "-" {
        let mut buf = String::new();
        std::io::stdin()
            .read_to_string(&mut buf)
            .map_err(|e| format!("Failed to read stdin: {e}"))?;
        Ok(buf)
    } else {
        fs::read_to_string(file_arg).map_err(|e| format!("Failed to read {file_arg}: {e}"))
    }
}

fn print_usage() {
    eprintln!(
        "ClearNC v{} — Human-Readable, Crash-Verified CNC Compiler\n\n\
         Usage:\n\
         \x20 clearnc check <file.cnc|-> [--controller|--machine ID] [--machine-file FILE] [--json]\n\
         \x20 clearnc <validate|compile|certify|inspect|trace|simulate> <file.cnc|-> [--controller|--machine ID] [--machine-file FILE] [--out|-o FILE] [--compact] [--engine auto|lean4|rust] [--certifier PATH] [--line N] [--strict] [--prove] [--safe-restart] [--setup-card] [--tool-setup] [--resolution standard|high|ultra] [--json]\n\
         \x20 clearnc fmt <file.cnc|-> [--check] [--write]\n\
         \x20 clearnc guide [list|quickstart|mill3|lathe|mill5|millturn|contours|intent-only]\n\
         \x20 clearnc show <op|block|machine_id> [--json]\n\
         \x20 clearnc explain <CNC-CODE|list> [--json]\n\
         \x20 clearnc machines [--flavor mill_3axis|lathe|mill_5axis|mill_turn] [--dialect ID] [--json]\n\
         \x20 clearnc mcp\n\
         \x20 clearnc verify-nc <file.nc> --controller <id> --tools <tools.json> --stock <stock.json> [--fixtures <fixtures.json>] [--work-offsets <offsets.json>] [--flavor mill_3axis|lathe] [--resolution standard|high|ultra] [--json]\n\
         \x20 clearnc setup-card <file.cnc|-> [--format md|json|text] [--machine|--controller ID] [--prove] [--safe-restart]\n\
         \x20 clearnc schema\n\
         \x20 clearnc examples-json [--examples-dir examples]\n\
         \x20 clearnc serve [--port 4710] [--web-dir web] [--examples-dir examples] [--host 127.0.0.1]",
        env!("CARGO_PKG_VERSION")
    );
}

/// Apply the shared proving/safe-restart flags to every flavor's post-processor options.
fn apply_post_flags(
    opts: &mut clearnc::motion::CompileOptions,
    prove_mode: bool,
    safe_restart: bool,
) {
    opts.mill3_post.prove_mode = prove_mode;
    opts.mill3_post.safe_restart_blocks = safe_restart;
    opts.lathe_post.prove_mode = prove_mode;
    opts.lathe_post.safe_restart = safe_restart;
    opts.mill5_post.prove_mode = prove_mode;
    opts.mill5_post.safe_restart = safe_restart;
    opts.millturn_post.prove_mode = prove_mode;
    opts.millturn_post.safe_restart = safe_restart;
}

fn run_certify(
    source: &str,
    controller: Option<&str>,
    certifier_opt: Option<&str>,
    certify_engine: Option<&str>,
    optimize_override: Option<bool>,
    resolution: Option<&str>,
    mill3_post: Option<clearnc::motion::Mill3PostOptions>,
    as_json: bool,
) -> ExitCode {
    let req = CertifyRequest {
        source: source.to_string(),
        controller: controller.map(str::to_string),
        tooling_map: None,
        tool_offsets: None,
        program_number: None,
        optimize_tool_changes: optimize_override,
        resolution: resolution.map(str::to_string),
        mill3_post,
        lathe_post: None,
        has_probe: None,
        pickup_mode: None,
        gcode_override: None,
    };
    let env_req_lean = env::var("CLEARNC_REQUIRE_LEAN4")
        .ok()
        .is_some_and(|v| v == "1" || v.eq_ignore_ascii_case("true"));
    let engine = certify_engine.unwrap_or(if certifier_opt.is_some() || env_req_lean {
        "lean4"
    } else {
        "auto"
    });
    let (force_wasm_engine, require_lean4_binary) = match engine {
        "rust" | "wasm" => (true, false),
        "lean4" => (false, true),
        _ => (false, false),
    };
    let report = certify_program(
        &req,
        &CertifyExecOptions {
            explicit_certifier_bin: certifier_opt.map(str::to_string),
            force_wasm_engine,
            require_lean4_binary,
        },
    );
    if as_json {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).unwrap_or_default()
        );
    } else if report.status == "unsupported" {
        eprintln!(
            "{}",
            report
                .note
                .as_deref()
                .unwrap_or("Unsupported program flavor for formal certification.")
        );
    } else {
        print!("{}", format_human_certificate(&report));
    }
    if report.ok {
        ExitCode::SUCCESS
    } else {
        ExitCode::FAILURE
    }
}

fn main() -> ExitCode {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() {
        print_usage();
        return ExitCode::FAILURE;
    }

    let cmd = args[0].as_str();
    if matches!(cmd, "--help" | "-h" | "help") {
        print_usage();
        return ExitCode::SUCCESS;
    }
    if matches!(cmd, "--version" | "-V" | "version") {
        println!("clearnc {}", env!("CARGO_PKG_VERSION"));
        return ExitCode::SUCCESS;
    }

    if cmd == "mcp" {
        if args.iter().skip(1).any(|a| a == "--help" || a == "-h") {
            eprintln!("Usage: clearnc mcp\nStarts the zero-dependency ClearNC Model Context Protocol (MCP) JSON-RPC 2.0 server over stdio.");
            return ExitCode::SUCCESS;
        }
        return match clearnc::mcp::run_mcp_stdio() {
            Ok(()) => ExitCode::SUCCESS,
            Err(e) => {
                eprintln!("MCP server I/O error: {e}");
                ExitCode::FAILURE
            }
        };
    }

    if cmd == "guide" {
        let topic = args.get(1).map(String::as_str).filter(|s| !s.starts_with('-'));
        return match render_guide(topic) {
            Ok(txt) => {
                print!("{txt}");
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("{e}");
                ExitCode::FAILURE
            }
        };
    }

    if cmd == "show" {
        let as_json = args.iter().skip(1).any(|a| a == "--json");
        let Some(target) = args.iter().skip(1).find(|a| !a.starts_with('-')) else {
            eprintln!("Usage: clearnc show <op|block|machine_id> [--json]");
            return ExitCode::FAILURE;
        };
        return match show_symbol(target, as_json) {
            Ok(txt) => {
                println!("{}", txt.trim_end());
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("{e}");
                ExitCode::FAILURE
            }
        };
    }

    if cmd == "explain" {
        let as_json = args.iter().skip(1).any(|a| a == "--json");
        let target = args
            .iter()
            .skip(1)
            .find(|a| !a.starts_with('-'))
            .map(String::as_str)
            .unwrap_or("list");
        return match explain_diagnostic(target, as_json) {
            Ok(txt) => {
                println!("{}", txt.trim_end());
                ExitCode::SUCCESS
            }
            Err(e) => {
                eprintln!("{e}");
                ExitCode::FAILURE
            }
        };
    }

    if cmd == "machines" {
        let mut fl: Option<&str> = None;
        let mut dl: Option<&str> = None;
        let mut as_json = false;
        let mut j = 1;
        while j < args.len() {
            if args[j] == "--flavor" && j + 1 < args.len() {
                fl = Some(&args[j + 1]);
                j += 2;
            } else if args[j] == "--dialect" && j + 1 < args.len() {
                dl = Some(&args[j + 1]);
                j += 2;
            } else if args[j] == "--json" {
                as_json = true;
                j += 1;
            } else {
                eprintln!("Unknown machines option '{}'", args[j]);
                return ExitCode::FAILURE;
            }
        }
        print!("{}", list_machines(fl, dl, as_json));
        return ExitCode::SUCCESS;
    }

    if matches!(cmd, "fmt" | "format") {
        let mut check_only = false;
        let mut write_in_place = false;
        let mut target_file: Option<&str> = None;
        for a in args.iter().skip(1) {
            match a.as_str() {
                "--check" => check_only = true,
                "--write" | "-w" => write_in_place = true,
                "--help" | "-h" => {
                    eprintln!("Usage: clearnc fmt <file.cnc|-> [--check] [--write]");
                    return ExitCode::SUCCESS;
                }
                s if s.starts_with("--") => {
                    eprintln!("Unknown fmt option '{s}'");
                    return ExitCode::FAILURE;
                }
                s => target_file = Some(s),
            }
        }
        let Some(f) = target_file else {
            eprintln!("Usage: clearnc fmt <file.cnc|-> [--check] [--write]");
            return ExitCode::FAILURE;
        };
        let src = match read_input_source(f) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("{e}");
                return ExitCode::FAILURE;
            }
        };
        let ast = match parse(&src) {
            Ok(a) => a,
            Err(e) => {
                eprintln!("[ERROR CNC-SYN] (line {}:{}): {}", e.span.line, e.span.column, e.message);
                return ExitCode::FAILURE;
            }
        };
        let formatted = format_program(&ast);
        if check_only {
            return if formatted == src {
                ExitCode::SUCCESS
            } else {
                eprintln!("{f} would be reformatted by `clearnc fmt --write`");
                ExitCode::FAILURE
            };
        }
        if write_in_place && f != "-" {
            if let Err(e) = fs::write(f, &formatted) {
                eprintln!("Failed to write {f}: {e}");
                return ExitCode::FAILURE;
            }
        } else {
            print!("{formatted}");
        }
        return ExitCode::SUCCESS;
    }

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

    let mut file_opt: Option<&str> = None;
    let mut controller: Option<&str> = None;
    let mut certifier: Option<&str> = None;
    let mut trace_line: Option<usize> = None;
    let mut as_json = false;
    let mut optimize_override: Option<bool> = None;
    let mut resolution: Option<&str> = None;
    let mut only_stage: Option<String> = None;
    let mut resume_from_stage: Option<String> = None;
    let mut stage_overrides: Vec<clearnc::motion::StageRecoveryOverride> = Vec::new();
    let mut optional_stop = false;
    let mut safe_restart_blocks = false;
    let mut prove_mode = false;
    let mut emit_setup_card = false;
    let mut include_all_tool_setup = false;
    let mut output_format: Option<&str> = None;
    let mut tools_json_path: Option<&str> = None;
    let mut stock_json_path: Option<&str> = None;
    let mut fixtures_json_path: Option<&str> = None;
    let mut work_offsets_json_path: Option<&str> = None;
    let mut flavor_opt: Option<&str> = None;
    let mut machine_file: Option<&str> = None;
    let mut out_path: Option<&str> = None;
    let mut compact_json = false;
    let mut certify_engine: Option<&str> = None;
    let mut i = 1;
    while i < args.len() {
        if (args[i] == "--controller" || args[i] == "--machine") && i + 1 < args.len() {
            controller = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--tools" && i + 1 < args.len() {
            tools_json_path = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--stock" && i + 1 < args.len() {
            stock_json_path = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--fixtures" && i + 1 < args.len() {
            fixtures_json_path = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--work-offsets" && i + 1 < args.len() {
            work_offsets_json_path = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--flavor" && i + 1 < args.len() {
            flavor_opt = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--machine-file" && i + 1 < args.len() {
            machine_file = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--format" && i + 1 < args.len() {
            output_format = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--certifier" && i + 1 < args.len() {
            certifier = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--line" && i + 1 < args.len() {
            trace_line = args[i + 1].parse().ok();
            i += 2;
        } else if args[i] == "--resolution" && i + 1 < args.len() {
            resolution = Some(args[i + 1].as_str());
            i += 2;
        } else if (args[i] == "--stage" || args[i] == "--only-stage") && i + 1 < args.len() {
            only_stage = Some(args[i + 1].clone());
            i += 2;
        } else if args[i] == "--resume-from-stage" && i + 1 < args.len() {
            resume_from_stage = Some(args[i + 1].clone());
            i += 2;
        } else if args[i] == "--skip-face-stage" && i + 1 < args.len() {
            let st = args[i + 1].clone();
            if let Some(ov) = stage_overrides.iter_mut().find(|o| o.stage == st) {
                ov.skip_facing = true;
            } else {
                stage_overrides.push(clearnc::motion::StageRecoveryOverride {
                    stage: st,
                    skip_facing: true,
                    ..Default::default()
                });
            }
            i += 2;
        } else if args[i] == "--skip-stage-ops" && i + 1 < args.len() {
            let st = args[i + 1].clone();
            if let Some(ov) = stage_overrides.iter_mut().find(|o| o.stage == st) {
                ov.skip_all_ops = true;
            } else {
                stage_overrides.push(clearnc::motion::StageRecoveryOverride {
                    stage: st,
                    skip_all_ops: true,
                    ..Default::default()
                });
            }
            i += 2;
        } else if args[i] == "--stage-already-at-z" && i + 1 < args.len() {
            if let Some((st, val)) = args[i + 1].split_once('=') {
                if let Ok(z_mm) = val.trim().trim_end_matches("mm").parse::<f64>() {
                    let st_s = st.trim().to_string();
                    if let Some(ov) = stage_overrides.iter_mut().find(|o| o.stage == st_s) {
                        ov.already_at_z_mm = Some(z_mm);
                        ov.skip_facing = true;
                    } else {
                        stage_overrides.push(clearnc::motion::StageRecoveryOverride {
                            stage: st_s,
                            skip_facing: true,
                            already_at_z_mm: Some(z_mm),
                            ..Default::default()
                        });
                    }
                }
            }
            i += 2;
        } else if args[i] == "--stage-from-z" && i + 1 < args.len() {
            if let Some((st, val)) = args[i + 1].split_once('=') {
                if let Ok(z_mm) = val.trim().trim_end_matches("mm").parse::<f64>() {
                    let st_s = st.trim().to_string();
                    if let Some(ov) = stage_overrides.iter_mut().find(|o| o.stage == st_s) {
                        ov.from_z_mm = Some(z_mm);
                    } else {
                        stage_overrides.push(clearnc::motion::StageRecoveryOverride {
                            stage: st_s,
                            from_z_mm: Some(z_mm),
                            ..Default::default()
                        });
                    }
                }
            }
            i += 2;
        } else if args[i] == "--optional-stop" || args[i] == "--m01" {
            optional_stop = true;
            i += 1;
        } else if args[i] == "--safe-restart" {
            safe_restart_blocks = true;
            i += 1;
        } else if args[i] == "--prove" {
            prove_mode = true;
            i += 1;
        } else if args[i] == "--setup-card" {
            emit_setup_card = true;
            i += 1;
        } else if args[i] == "--tool-setup" {
            include_all_tool_setup = true;
            i += 1;
        } else if args[i] == "--json" {
            as_json = true;
            i += 1;
        } else if args[i] == "--strict" || args[i] == "--no-optimize" {
            optimize_override = Some(false);
            i += 1;
        } else if args[i] == "--batched" {
            optimize_override = Some(true);
            i += 1;
        } else if args[i] == "--compact" {
            compact_json = true;
            i += 1;
        } else if (args[i] == "--out" || args[i] == "-o") && i + 1 < args.len() {
            out_path = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--engine" && i + 1 < args.len() {
            certify_engine = Some(args[i + 1].as_str());
            i += 2;
        } else if args[i] == "--require-lean4" {
            certify_engine = Some("lean4");
            i += 1;
        } else if args[i] == "--help" || args[i] == "-h" {
            print_usage();
            return ExitCode::SUCCESS;
        } else if args[i].starts_with("--") {
            eprintln!("Unknown option '{}' for `clearnc {cmd}`. Run `clearnc --help` for usage.", args[i]);
            return ExitCode::FAILURE;
        } else {
            if file_opt.is_none() {
                file_opt = Some(args[i].as_str());
            }
            i += 1;
        }
    }

    let Some(file) = file_opt else {
        print_usage();
        return ExitCode::FAILURE;
    };
    let source = match read_input_source(file) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("{e}");
            return ExitCode::FAILURE;
        }
    };

    let mut custom_machine_id: Option<String> = None;
    if let Some(path) = machine_file {
        let json = match fs::read_to_string(path) {
            Ok(s) => s,
            Err(e) => {
                eprintln!("Failed to read machine profile {path}: {e}");
                return ExitCode::FAILURE;
            }
        };
        match clearnc::machines::register_custom_machine_from_json(&json) {
            Ok(profile) => custom_machine_id = Some(profile.id),
            Err(e) => {
                eprintln!("Invalid machine profile {path}: {e}");
                return ExitCode::FAILURE;
            }
        }
    }
    let controller = controller.or(custom_machine_id.as_deref());

    match cmd {
        "check" | "validate" => {
            // Fast sub-50ms machine-aware static validation + auto-derived params + static process health.
            let rep = check_source_fast(&source, controller);
            if as_json {
                println!("{}", serde_json::to_string_pretty(&rep).unwrap_or_default());
            } else {
                println!("{}", rep.validation.format_human());
            }
            if rep.ok { ExitCode::SUCCESS } else { ExitCode::FAILURE }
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
            let res = if only_stage.is_some()
                || resume_from_stage.is_some()
                || optional_stop
                || safe_restart_blocks
                || prove_mode
                || include_all_tool_setup
                || !stage_overrides.is_empty()
            {
                let mut opts = clearnc::motion::CompileOptions {
                    controller: controller.map(str::to_string),
                    optimize_tool_changes: optimize_override,
                    resolution: resolution.map(str::to_string),
                    ..Default::default()
                };
                opts.mill3_post.only_stage = only_stage.clone();
                opts.mill3_post.resume_from_stage = resume_from_stage.clone();
                opts.mill3_post.optional_stop_on_tool_change = optional_stop;
                opts.mill3_post.stage_overrides = stage_overrides.clone();
                opts.tool_setup.include_all_tools = include_all_tool_setup;
                apply_post_flags(&mut opts, prove_mode, safe_restart_blocks);
                clearnc::compile_program_with_config_and_pickup(&source, &opts, None, None)
            } else {
                compile_program_full(&source, controller, None, None, optimize_override, resolution)
            };
            if let Some(out_file) = out_path {
                if res.ok {
                    let mut out_buf = String::new();
                    match &res.gcode {
                        Some(CompiledGcode::Single(nc)) => out_buf.push_str(nc),
                        Some(CompiledGcode::Setups(map)) => {
                            if map.len() == 1 {
                                if let Some(nc) = map.values().next() {
                                    out_buf.push_str(nc);
                                }
                            } else {
                                for (k, nc) in map {
                                    out_buf.push_str(&format!("(=== {k} ===)\n{nc}\n"));
                                }
                            }
                        }
                        None => {}
                    }
                    if let Err(e) = fs::write(out_file, &out_buf) {
                        eprintln!("Failed to write output G-code to {out_file}: {e}");
                        return ExitCode::FAILURE;
                    }
                }
            }
            if as_json {
                if compact_json {
                    println!(
                        "{}",
                        serde_json::to_string_pretty(&compact_compile_json(&res)).unwrap_or_default()
                    );
                } else {
                    println!("{}", serde_json::to_string_pretty(&res).unwrap_or_default());
                }
                return if res.ok { ExitCode::SUCCESS } else { ExitCode::FAILURE };
            }
            if !res.ok {
                eprintln!("{}", res.validation.format_human());
                return ExitCode::FAILURE;
            }
            if out_path.is_some() {
                return ExitCode::SUCCESS;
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
            if emit_setup_card {
                if let Some(ref card) = res.setup_card {
                    println!("=== setup_card ===\n{}", card.render_markdown());
                }
            }
            ExitCode::SUCCESS
        }
        "setup-card" => {
            let mut opts = clearnc::motion::CompileOptions {
                controller: controller.map(str::to_string),
                optimize_tool_changes: optimize_override,
                resolution: resolution.map(str::to_string),
                ..Default::default()
            };
            opts.mill3_post.only_stage = only_stage.clone();
            opts.mill3_post.resume_from_stage = resume_from_stage.clone();
            opts.mill3_post.optional_stop_on_tool_change = optional_stop;
            opts.mill3_post.stage_overrides = stage_overrides.clone();
            apply_post_flags(&mut opts, prove_mode, safe_restart_blocks);
            let res = clearnc::compile_program_with_config_and_pickup(&source, &opts, None, None);
            let Some(card) = res.setup_card else {
                eprintln!("{}", res.validation.format_human());
                return ExitCode::FAILURE;
            };
            let fmt = if as_json {
                "json"
            } else {
                output_format.unwrap_or("md")
            };
            match fmt.to_ascii_lowercase().as_str() {
                "json" => {
                    println!("{}", serde_json::to_string_pretty(&card).unwrap_or_default());
                }
                "text" | "txt" | "plain" => {
                    print!("{}", card.render_plain_text());
                }
                "md" | "markdown" => {
                    print!("{}", card.render_markdown());
                }
                other => {
                    eprintln!("Unknown --format '{other}' (expected md, json, or text)");
                    return ExitCode::FAILURE;
                }
            }
            if res.ok { ExitCode::SUCCESS } else { ExitCode::FAILURE }
        }
        "certify" => {
            let m3_post = if only_stage.is_some()
                || resume_from_stage.is_some()
                || optional_stop
                || safe_restart_blocks
                || prove_mode
                || !stage_overrides.is_empty()
            {
                let mut m3 = clearnc::motion::Mill3PostOptions::default();
                m3.only_stage = only_stage.clone();
                m3.resume_from_stage = resume_from_stage.clone();
                m3.optional_stop_on_tool_change = optional_stop;
                m3.safe_restart_blocks = safe_restart_blocks;
                m3.prove_mode = prove_mode;
                m3.stage_overrides = stage_overrides.clone();
                Some(m3)
            } else {
                None
            };
            run_certify(&source, controller, certifier, certify_engine, optimize_override, resolution, m3_post, as_json)
        }
        "inspect" => {
            let res = if only_stage.is_some()
                || resume_from_stage.is_some()
                || optional_stop
                || safe_restart_blocks
                || prove_mode
                || include_all_tool_setup
                || !stage_overrides.is_empty()
            {
                let mut opts = clearnc::motion::CompileOptions {
                    controller: controller.map(str::to_string),
                    optimize_tool_changes: optimize_override,
                    resolution: resolution.map(str::to_string),
                    ..Default::default()
                };
                opts.mill3_post.only_stage = only_stage.clone();
                opts.mill3_post.resume_from_stage = resume_from_stage.clone();
                opts.mill3_post.optional_stop_on_tool_change = optional_stop;
                opts.mill3_post.stage_overrides = stage_overrides.clone();
                opts.tool_setup.include_all_tools = include_all_tool_setup;
                apply_post_flags(&mut opts, prove_mode, safe_restart_blocks);
                clearnc::compile_program_with_config_and_pickup(&source, &opts, None, None)
            } else {
                compile_program_full(&source, controller, None, None, optimize_override, resolution)
            };
            if as_json {
                let mut payload = compact_compile_json(&res);
                if let Some(obj) = payload.as_object_mut() {
                    obj.remove("gcode");
                    obj.remove("tool_setup_gcode");
                }
                println!("{}", serde_json::to_string_pretty(&payload).unwrap_or_else(|_| "{}".into()));
                return if res.ok { ExitCode::SUCCESS } else { ExitCode::FAILURE };
            }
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
            if emit_setup_card {
                if let Some(ref card) = res.setup_card {
                    println!("\n{}", card.render_markdown());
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
                if as_json {
                    println!("{}", serde_json::to_string_pretty(&hit).unwrap_or_default());
                } else {
                    println!(
                        "G-code line {ln} -> Setup {} ({}) -> Step {}: {} (ClearNC line {})",
                        hit.setup_index, hit.setup_title, hit.step_index, hit.step_title, hit.source_line
                    );
                }
                ExitCode::SUCCESS
            } else {
                eprintln!("No step mapped for G-code line {ln}");
                ExitCode::FAILURE
            }
        }
        "verify-nc" => {
            use clearnc::gcode_verify::{
                verify_external_nc, ExternalFixtureSpec, ExternalNcVerifyRequest,
                ExternalStockSpec, ExternalToolOffset,
            };
            let tools: Vec<ExternalToolOffset> = if let Some(tp) = tools_json_path {
                let raw = match fs::read_to_string(tp) {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("Failed to read --tools {tp}: {e}");
                        return ExitCode::FAILURE;
                    }
                };
                if let Ok(vec) = serde_json::from_str::<Vec<ExternalToolOffset>>(&raw) {
                    vec
                } else {
                    #[derive(serde::Deserialize)]
                    struct ToolsWrap {
                        tools: Vec<ExternalToolOffset>,
                    }
                    match serde_json::from_str::<ToolsWrap>(&raw) {
                        Ok(w) => w.tools,
                        Err(e) => {
                            eprintln!("Invalid --tools JSON in {tp}: {e}");
                            return ExitCode::FAILURE;
                        }
                    }
                }
            } else {
                Vec::new()
            };
            let stock: ExternalStockSpec = if let Some(sp) = stock_json_path {
                let raw = match fs::read_to_string(sp) {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("Failed to read --stock {sp}: {e}");
                        return ExitCode::FAILURE;
                    }
                };
                match serde_json::from_str(&raw) {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("Invalid --stock JSON in {sp}: {e}");
                        return ExitCode::FAILURE;
                    }
                }
            } else {
                ExternalStockSpec::default()
            };
            let fixtures: Option<ExternalFixtureSpec> = if let Some(fp) = fixtures_json_path {
                let raw = match fs::read_to_string(fp) {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("Failed to read --fixtures {fp}: {e}");
                        return ExitCode::FAILURE;
                    }
                };
                match serde_json::from_str(&raw) {
                    Ok(f) => Some(f),
                    Err(e) => {
                        eprintln!("Invalid --fixtures JSON in {fp}: {e}");
                        return ExitCode::FAILURE;
                    }
                }
            } else {
                None
            };
            let work_offsets = if let Some(wp) = work_offsets_json_path {
                let raw = match fs::read_to_string(wp) {
                    Ok(s) => s,
                    Err(e) => {
                        eprintln!("Failed to read --work-offsets {wp}: {e}");
                        return ExitCode::FAILURE;
                    }
                };
                match serde_json::from_str(&raw) {
                    Ok(w) => Some(w),
                    Err(e) => {
                        eprintln!("Invalid --work-offsets JSON in {wp}: {e}");
                        return ExitCode::FAILURE;
                    }
                }
            } else {
                None
            };
            let req = ExternalNcVerifyRequest {
                gcode: source,
                controller: controller.unwrap_or("fanuc_mill").to_string(),
                flavor: flavor_opt.unwrap_or("").to_string(),
                stock,
                tools,
                fixtures,
                work_offsets,
                resolution: resolution.map(str::to_string),
                initial_vars: None,
                max_emu_steps: None,
            };
            let report = verify_external_nc(&req);
            if as_json {
                println!(
                    "{}",
                    serde_json::to_string_pretty(&report).unwrap_or_else(|_| "{}".into())
                );
            } else {
                println!(
                    "NC Verify: {} ({}, {}) — {} emulated block(s), {} move(s), {} error(s), {} warning(s), {} collision(s)",
                    if report.ok { "PASS" } else { "FAIL" },
                    report.controller,
                    report.flavor,
                    report.emulated_blocks,
                    report.replayed_moves,
                    report.error_count,
                    report.warning_count,
                    report.sim_collisions_total
                );
                for iss in &report.issues {
                    println!("  [{}] L{}: {}", iss.code, iss.gcode_line, iss.message);
                    if let Some(ref h) = iss.hint {
                        println!("    hint: {h}");
                    }
                }
            }
            if report.ok {
                ExitCode::SUCCESS
            } else {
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
