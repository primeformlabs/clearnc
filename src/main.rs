//! Standalone ClearNC v1 CLI (`clearnc validate|compile|certify|inspect|trace|schema|serve`).

use std::env;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, ExitCode, Stdio};

use clearnc::expander::{EvalVal, ExpandedProgram, ExpandedSetup};
use clearnc::schema::build_schema;
#[cfg(feature = "serve")]
use clearnc::serve::{load_examples, resolve_examples_dir, serve, ServerConfig};
use clearnc::{
    compile_program_full, resolve_machine, simulate_source_full, validate_source,
    validate_source_for_controller, CompiledGcode,
};

fn print_usage() {
    eprintln!(
        "Usage:\n\
         \x20 clearnc <validate|compile|certify|inspect|trace|simulate> <file.cnc> [--controller NAME] [--certifier PATH] [--line N] [--strict] [--resolution standard|high|ultra] [--json]\n\
         \x20 clearnc schema\n\
         \x20 clearnc examples-json [--examples-dir examples]\n\
         \x20 clearnc serve [--port 4710] [--web-dir web] [--examples-dir examples] [--host 127.0.0.1]"
    );
}

fn resolve_certifier_bin(explicit: Option<&str>) -> Option<PathBuf> {
    if let Some(p) = explicit {
        return Some(PathBuf::from(p));
    }
    if let Ok(env_bin) = env::var("CLEARNC_CERTIFY_BIN") {
        let trimmed = env_bin.trim();
        if !trimmed.is_empty() {
            return Some(PathBuf::from(trimmed));
        }
    }
    let exe_name = if cfg!(windows) {
        "clearnc-certify.exe"
    } else {
        "clearnc-certify"
    };
    let rel_candidates = [
        PathBuf::from("proofs")
            .join(".lake")
            .join("build")
            .join("bin")
            .join(exe_name),
        PathBuf::from("..").join("proofs").join(".lake").join("build").join("bin").join(exe_name),
    ];
    for c in &rel_candidates {
        if c.is_file() {
            return Some(c.clone());
        }
    }
    if let Ok(cur_exe) = env::current_exe() {
        for anc in cur_exe.ancestors().skip(1).take(5) {
            let cand = anc
                .join("proofs")
                .join(".lake")
                .join("build")
                .join("bin")
                .join(exe_name);
            if cand.is_file() {
                return Some(cand);
            }
        }
    }
    // Fallback to PATH lookup
    if Command::new(exe_name)
        .arg("--help")
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .is_ok()
    {
        return Some(PathBuf::from(exe_name));
    }
    None
}

fn eval_qty_mm(val: Option<&EvalVal>) -> Option<f64> {
    val.and_then(|v| v.as_qty().map(|q| q.value))
}

fn extract_keep_out_flags(setup: &ExpandedSetup) -> Vec<String> {
    let mut out = Vec::new();
    let Some(EvalVal::List(items)) = setup.workholding.get("keep_out") else {
        return out;
    };
    for it in items {
        if let EvalVal::Call { name, kwargs, .. } = it {
            if name != "clamp" {
                continue;
            }
            let cname = kwargs
                .get("name")
                .and_then(EvalVal::as_str)
                .unwrap_or("clamp");
            let center = match kwargs.get("center") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                    match (eval_qty_mm(t.first()), eval_qty_mm(t.get(1))) {
                        (Some(cx), Some(cy)) => Some((cx, cy)),
                        _ => None,
                    }
                }
                _ => None,
            };
            let size = match kwargs.get("size") {
                Some(EvalVal::Tuple(t)) if t.len() >= 2 => {
                    match (eval_qty_mm(t.first()), eval_qty_mm(t.get(1))) {
                        (Some(sx), Some(sy)) => Some((sx, sy)),
                        _ => None,
                    }
                }
                _ => None,
            };
            let z_top = eval_qty_mm(kwargs.get("z_top")).unwrap_or(16.0);
            if let (Some((cx, cy)), Some((sx, sy))) = (center, size) {
                out.push(format!(
                    "{}:{:.3},{:.3},{:.3},{:.3},0.000,{:.3}",
                    cname,
                    cx - sx * 0.5,
                    cx + sx * 0.5,
                    cy - sy * 0.5,
                    cy + sy * 0.5,
                    z_top
                ));
            }
        }
    }
    out
}

fn invoke_certifier(
    certifier: &Path,
    mode: &str,
    extra_args: &[String],
    gcode: &str,
) -> Result<(bool, String, String), String> {
    let mut child = Command::new(certifier)
        .arg("--mode")
        .arg(mode)
        .args(extra_args)
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| format!("Failed to launch '{}': {e}", certifier.display()))?;
    if let Some(mut stdin) = child.stdin.take() {
        stdin
            .write_all(gcode.as_bytes())
            .map_err(|e| format!("Failed to write G-code to certifier stdin: {e}"))?;
    }
    let output = child
        .wait_with_output()
        .map_err(|e| format!("Failed waiting for certifier: {e}"))?;
    let stdout = String::from_utf8_lossy(&output.stdout).into_owned();
    let stderr = String::from_utf8_lossy(&output.stderr).into_owned();
    Ok((output.status.success(), stdout, stderr))
}

fn run_certify(
    source: &str,
    controller: Option<&str>,
    certifier_opt: Option<&str>,
    optimize_override: Option<bool>,
    resolution: Option<&str>,
) -> ExitCode {
    let res = compile_program_full(source, controller, None, None, optimize_override, resolution);
    if !res.ok {
        eprintln!("{}", res.validation.format_human());
        return ExitCode::FAILURE;
    }
    let flavor = res.flavor.as_deref().unwrap_or("");
    if !matches!(flavor, "lathe" | "mill_3axis") {
        eprintln!(
            "Formal Lean 4 G-code certification (`clearnc certify`) currently supports 'lathe' and 'mill_3axis' programs (got '{flavor}')."
        );
        return ExitCode::FAILURE;
    }
    let Some(certifier) = resolve_certifier_bin(certifier_opt) else {
        eprintln!(
            "Could not locate the Lean 4 `clearnc-certify` binary.\n\
             Build it with `cd proofs && lake build clearnc-certify`, or pass `--certifier <path>` / set `CLEARNC_CERTIFY_BIN`."
        );
        return ExitCode::FAILURE;
    };
    let (_, exp_opt) = validate_source_for_controller(source, controller);
    let Some(exp) = exp_opt else {
        eprintln!("Failed to expand ClearNC program for safety envelope extraction.");
        return ExitCode::FAILURE;
    };
    let ctrl_name = res.controller.as_deref().or(controller).unwrap_or("");
    let machine_opt = resolve_machine(ctrl_name);

    match flavor {
        "lathe" => {
            let gcode_text = match res.gcode {
                Some(CompiledGcode::Single(nc)) => nc,
                Some(CompiledGcode::Setups(map)) => map
                    .into_iter()
                    .map(|(k, v)| format!("=== {k} ===\n{v}"))
                    .collect::<Vec<_>>()
                    .join("\n"),
                None => {
                    eprintln!("Compiler produced no G-code to certify.");
                    return ExitCode::FAILURE;
                }
            };
            let args = build_lathe_certify_args(&exp, machine_opt.as_ref());
            match invoke_certifier(&certifier, "lathe", &args, &gcode_text) {
                Ok((ok, stdout, stderr)) => {
                    if !stdout.is_empty() {
                        print!("{stdout}");
                    }
                    if !stderr.is_empty() {
                        eprint!("{stderr}");
                    }
                    if ok { ExitCode::SUCCESS } else { ExitCode::FAILURE }
                }
                Err(e) => {
                    eprintln!("{e}");
                    ExitCode::FAILURE
                }
            }
        }
        "mill_3axis" => {
            let setups_map: Vec<(String, String)> = match res.gcode {
                Some(CompiledGcode::Setups(map)) => map.into_iter().collect(),
                Some(CompiledGcode::Single(nc)) => vec![("setup_1".into(), nc)],
                None => {
                    eprintln!("Compiler produced no G-code to certify.");
                    return ExitCode::FAILURE;
                }
            };
            let mut all_ok = true;
            for (key, nc) in setups_map {
                let setup_idx: Option<usize> = key
                    .strip_prefix("setup_")
                    .and_then(|s| s.split('_').next())
                    .and_then(|n| n.parse::<usize>().ok());
                let exp_setup = setup_idx
                    .and_then(|idx| exp.setups.get(idx.saturating_sub(1)))
                    .or_else(|| exp.setups.first());
                let args = build_mill3_certify_args(exp_setup);
                println!(">> Certifying {key} ({})...", res.program_name.as_deref().unwrap_or("program"));
                match invoke_certifier(&certifier, "mill3", &args, &nc) {
                    Ok((ok, stdout, stderr)) => {
                        if !stdout.is_empty() {
                            print!("{stdout}");
                        }
                        if !stderr.is_empty() {
                            eprint!("{stderr}");
                        }
                        if !ok {
                            all_ok = false;
                        }
                    }
                    Err(e) => {
                        eprintln!("{e}");
                        return ExitCode::FAILURE;
                    }
                }
            }
            if all_ok { ExitCode::SUCCESS } else { ExitCode::FAILURE }
        }
        _ => ExitCode::FAILURE,
    }
}

fn build_lathe_certify_args(
    exp: &ExpandedProgram,
    machine: Option<&clearnc::MachineProfile>,
) -> Vec<String> {
    let mut args = Vec::new();
    let stock_dia = clearnc::turning_geom::resolve_turning_stock(&exp.stock, 45.0).envelope_dia_mm;
    args.push("--stock-dia".into());
    args.push(format!("{stock_dia:.3}"));

    if let Some(setup) = exp.setups.first() {
        if let Some(jfz) = eval_qty_mm(setup.workholding.get("jaw_face_z")) {
            args.push("--chuck-z".into());
            args.push(format!("{jfz:.3}"));
        }
        if let Some(EvalVal::Tuple(t)) = setup.safety.get("safe_index") {
            if let Some(sx) = eval_qty_mm(t.first()) {
                let clear_x = (stock_dia + 20.0).min(sx);
                args.push("--safe-x".into());
                args.push(format!("{clear_x:.3}"));
            }
            if let Some(sz) = eval_qty_mm(t.get(1)) {
                args.push("--safe-z".into());
                args.push(format!("{sz:.3}"));
            }
        }
    }
    if let Some(m) = machine {
        args.push("--max-rpm".into());
        args.push(m.kinematics.max_spindle_rpm.to_string());
    }
    args
}

fn build_mill3_certify_args(setup_opt: Option<&ExpandedSetup>) -> Vec<String> {
    let mut args = Vec::new();
    if let Some(setup) = setup_opt {
        if let Some(rz) = eval_qty_mm(setup.safety.get("retract_z")) {
            args.push("--retract-z".into());
            args.push(format!("{rz:.3}"));
        }
        if let Some(cz) = eval_qty_mm(setup.safety.get("clearance_z")) {
            args.push("--clearance-z".into());
            args.push(format!("{cz:.3}"));
        }
        for ko in extract_keep_out_flags(setup) {
            args.push("--keep-out".into());
            args.push(ko);
        }
    }
    args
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
    let mut certifier: Option<&str> = None;
    let mut trace_line: Option<usize> = None;
    let mut as_json = false;
    let mut optimize_override: Option<bool> = None;
    let mut resolution: Option<&str> = None;
    let mut i = 2;
    while i < args.len() {
        if args[i] == "--controller" && i + 1 < args.len() {
            controller = Some(args[i + 1].as_str());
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
            let (report, _) = validate_source(&source);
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
        "certify" => run_certify(&source, controller, certifier, optimize_override, resolution),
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
