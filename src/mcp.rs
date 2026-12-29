//! Zero-dependency JSON-RPC 2.0 Model Context Protocol (MCP) stdio server (`clearnc mcp`).
//!
//! Supports both newline-delimited JSON-RPC messages (MCP 2024-11-05 / 2025-03-26 stdio transport)
//! and `Content-Length:` header-framed JSON-RPC messages (LSP-style stdio clients).

use std::io::{self, BufRead, Write};

use serde::{Deserialize, Serialize};
use serde_json::{json, Value};

use crate::agent_cli::{
    compact_compile_json, explain_diagnostic, list_machines, render_guide, show_symbol,
};
use crate::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use crate::motion::CompileOptions;
use crate::{check_source_fast, compile_program_with_config_and_pickup, format_program, parse};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FramingMode {
    Newline,
    ContentLength,
}

#[derive(Debug, Deserialize)]
struct JsonRpcRequest {
    #[allow(dead_code)]
    jsonrpc: Option<String>,
    id: Option<Value>,
    method: String,
    #[serde(default)]
    params: Value,
}

#[derive(Debug, Serialize)]
struct JsonRpcResponse {
    jsonrpc: &'static str,
    id: Value,
    #[serde(skip_serializing_if = "Option::is_none")]
    result: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    error: Option<Value>,
}

pub fn mcp_tools_catalog() -> Value {
    json!([
        {
            "name": "clearnc_check",
            "description": "Fast sub-50ms ClearNC (.cnc) static check: syntax hints, dimensional unit validation, tool/workholding safety rules, machine limits, and Intent-Only auto-derived speeds/feeds.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "source": { "type": "string", "description": "Full ClearNC v1 (.cnc) source text" },
                    "controller": { "type": "string", "description": "Optional target machine/controller ID (e.g. mitsubishi_m80, haas_vf2ss, syntec_22ta)" }
                },
                "required": ["source"]
            }
        },
        {
            "name": "clearnc_compile",
            "description": "Compile ClearNC (.cnc) to controller-native G-code with 3D crash simulation, closed-loop G-code replay verification, SourceMap, and compact JSON receipt.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "source": { "type": "string", "description": "Full ClearNC v1 (.cnc) source text" },
                    "controller": { "type": "string", "description": "Optional target machine/controller ID (e.g. mitsubishi_m80, fanuc_mill, syntec_22ta)" },
                    "prove": { "type": "boolean", "description": "Emit prove-mode G-code annotations" },
                    "safe_restart": { "type": "boolean", "description": "Emit safe-restart blocks at each tool/step" }
                },
                "required": ["source"]
            }
        },
        {
            "name": "clearnc_certify",
            "description": "Formally certify compiled G-code against ClearNC's machine-checked SafetyGate invariants (runs offline in Rust or via Lean 4 kernel).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "source": { "type": "string", "description": "Full ClearNC v1 (.cnc) source text" },
                    "controller": { "type": "string", "description": "Optional target machine/controller ID" },
                    "engine": { "type": "string", "enum": ["auto", "rust", "lean4"], "description": "Certification kernel selection (defaults to auto)" }
                },
                "required": ["source"]
            }
        },
        {
            "name": "clearnc_show",
            "description": "Look up exact canonical parameters, types, defaults, and choices for any ClearNC operation (e.g. pocket), block (e.g. workholding), or machine ID (e.g. mitsubishi_m80).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "target": { "type": "string", "description": "Operation name, block name, or machine ID" }
                },
                "required": ["target"]
            }
        },
        {
            "name": "clearnc_explain",
            "description": "Explain any ClearNC diagnostic error/warning code (e.g. CNC-M03, CNC-SYN, CNC-SIM01, or 'list') and its canonical fix.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "code": { "type": "string", "description": "Diagnostic code (e.g. CNC-M03) or 'list'" }
                },
                "required": ["code"]
            }
        },
        {
            "name": "clearnc_machines",
            "description": "List built-in CNC machine profiles filtered by optional flavor (mill_3axis, lathe, mill_5axis, mill_turn) or controller dialect.",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "flavor": { "type": "string", "description": "Optional program flavor filter (mill_3axis, lathe, mill_5axis, mill_turn)" },
                    "dialect": { "type": "string", "description": "Optional controller dialect filter (e.g. mitsubishi_m80, fanuc_iso, siemens_840d)" }
                }
            }
        },
        {
            "name": "clearnc_guide",
            "description": "Read an offline ClearNC canonical syntax & template guide (list, quickstart, mill3, lathe, mill5, millturn, contours, intent-only).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "topic": { "type": "string", "description": "Guide topic (defaults to quickstart)" }
                }
            }
        },
        {
            "name": "clearnc_format",
            "description": "Format ClearNC (.cnc) source code into canonical indentation and field layout (preserving fillet/chamfer contour modifiers).",
            "inputSchema": {
                "type": "object",
                "properties": {
                    "source": { "type": "string", "description": "Full ClearNC v1 (.cnc) source text" }
                },
                "required": ["source"]
            }
        }
    ])
}

fn tool_text_result(text: String, is_error: bool) -> Value {
    json!({
        "content": [{ "type": "text", "text": text }],
        "isError": is_error
    })
}

fn dispatch_tool_call(name: &str, args: &Value) -> Value {
    match name {
        "clearnc_check" => {
            let Some(source) = args.get("source").and_then(Value::as_str) else {
                return tool_text_result("Missing required string argument `source`.".into(), true);
            };
            let controller = args.get("controller").and_then(Value::as_str);
            let rep = check_source_fast(source, controller);
            let is_err = !rep.ok;
            let txt = serde_json::to_string_pretty(&rep).unwrap_or_else(|e| e.to_string());
            tool_text_result(txt, is_err)
        }
        "clearnc_compile" => {
            let Some(source) = args.get("source").and_then(Value::as_str) else {
                return tool_text_result("Missing required string argument `source`.".into(), true);
            };
            let controller = args.get("controller").and_then(Value::as_str);
            let prove = args.get("prove").and_then(Value::as_bool).unwrap_or(false);
            let safe_restart = args
                .get("safe_restart")
                .and_then(Value::as_bool)
                .unwrap_or(false);
            let mut opts = CompileOptions {
                controller: controller.map(str::to_string),
                ..Default::default()
            };
            opts.mill3_post.prove_mode = prove;
            opts.mill3_post.safe_restart_blocks = safe_restart;
            opts.lathe_post.prove_mode = prove;
            opts.lathe_post.safe_restart = safe_restart;
            opts.mill5_post.prove_mode = prove;
            opts.mill5_post.safe_restart = safe_restart;
            opts.millturn_post.prove_mode = prove;
            opts.millturn_post.safe_restart = safe_restart;
            let res = compile_program_with_config_and_pickup(source, &opts, None, None);
            let is_err = !res.ok;
            let compact = compact_compile_json(&res);
            let txt = serde_json::to_string_pretty(&compact).unwrap_or_else(|e| e.to_string());
            tool_text_result(txt, is_err)
        }
        "clearnc_certify" => {
            let Some(source) = args.get("source").and_then(Value::as_str) else {
                return tool_text_result("Missing required string argument `source`.".into(), true);
            };
            let controller = args.get("controller").and_then(Value::as_str);
            let engine = args.get("engine").and_then(Value::as_str).unwrap_or("auto");
            let (force_wasm_engine, require_lean4_binary) = match engine {
                "rust" | "wasm" => (true, false),
                "lean4" => (false, true),
                _ => (false, false),
            };
            let req = CertifyRequest {
                source: source.to_string(),
                controller: controller.map(str::to_string),
                tooling_map: None,
                tool_offsets: None,
                program_number: None,
                optimize_tool_changes: None,
                resolution: None,
                mill3_post: None,
                lathe_post: None,
                has_probe: None,
                pickup_mode: None,
                gcode_override: None,
            };
            let rep = certify_program(
                &req,
                &CertifyExecOptions {
                    explicit_certifier_bin: None,
                    force_wasm_engine,
                    require_lean4_binary,
                },
            );
            let is_err = !rep.ok;
            let txt = serde_json::to_string_pretty(&rep).unwrap_or_else(|e| e.to_string());
            tool_text_result(txt, is_err)
        }
        "clearnc_show" => {
            let Some(target) = args.get("target").and_then(Value::as_str) else {
                return tool_text_result("Missing required string argument `target`.".into(), true);
            };
            match show_symbol(target, true) {
                Ok(txt) => tool_text_result(txt, false),
                Err(e) => tool_text_result(e, true),
            }
        }
        "clearnc_explain" => {
            let code = args
                .get("code")
                .and_then(Value::as_str)
                .unwrap_or("list");
            match explain_diagnostic(code, true) {
                Ok(txt) => tool_text_result(txt, false),
                Err(e) => tool_text_result(e, true),
            }
        }
        "clearnc_machines" => {
            let flavor = args.get("flavor").and_then(Value::as_str);
            let dialect = args.get("dialect").and_then(Value::as_str);
            tool_text_result(list_machines(flavor, dialect, true), false)
        }
        "clearnc_guide" => {
            let topic = args
                .get("topic")
                .and_then(Value::as_str)
                .unwrap_or("quickstart");
            match render_guide(Some(topic)) {
                Ok(txt) => tool_text_result(txt, false),
                Err(e) => tool_text_result(e, true),
            }
        }
        "clearnc_format" => {
            let Some(source) = args.get("source").and_then(Value::as_str) else {
                return tool_text_result("Missing required string argument `source`.".into(), true);
            };
            match crate::parser::parse_with_hint(source) {
                Ok(ast) => tool_text_result(format_program(&ast), false),
                Err((e, hint)) => {
                    let h = hint.map(|s| format!("\nHint: {s}")).unwrap_or_default();
                    let _ = parse; // keep import clean
                    tool_text_result(
                        format!(
                            "[ERROR CNC-SYN] (line {}:{}): {}{}",
                            e.span.line, e.span.column, e.message, h
                        ),
                        true,
                    )
                }
            }
        }
        other => tool_text_result(format!("Unknown MCP tool '{other}'."), true),
    }
}

pub fn handle_mcp_jsonrpc_message(raw_json: &str) -> Option<String> {
    let req: JsonRpcRequest = match serde_json::from_str(raw_json) {
        Ok(r) => r,
        Err(e) => {
            let resp = JsonRpcResponse {
                jsonrpc: "2.0",
                id: Value::Null,
                result: None,
                error: Some(json!({
                    "code": -32700,
                    "message": format!("Parse error: {e}")
                })),
            };
            return serde_json::to_string(&resp).ok();
        }
    };

    // Notifications (no `id`) do not receive a JSON-RPC response.
    let id = req.id?;

    let resp = match req.method.as_str() {
        "initialize" => {
            let client_proto = req
                .params
                .get("protocolVersion")
                .and_then(Value::as_str)
                .unwrap_or("2024-11-05");
            JsonRpcResponse {
                jsonrpc: "2.0",
                id,
                result: Some(json!({
                    "protocolVersion": client_proto,
                    "capabilities": {
                        "tools": {}
                    },
                    "serverInfo": {
                        "name": "clearnc",
                        "version": env!("CARGO_PKG_VERSION")
                    },
                    "instructions": "Use clearnc_check first (~20ms) to validate .cnc syntax, units, tooling, and auto-derived speeds/feeds; use clearnc_show / clearnc_explain instead of guessing parameters; then clearnc_compile and clearnc_certify."
                })),
                error: None,
            }
        }
        "ping" => JsonRpcResponse {
            jsonrpc: "2.0",
            id,
            result: Some(json!({})),
            error: None,
        },
        "tools/list" => JsonRpcResponse {
            jsonrpc: "2.0",
            id,
            result: Some(json!({
                "tools": mcp_tools_catalog()
            })),
            error: None,
        },
        "tools/call" => {
            let Some(name) = req.params.get("name").and_then(Value::as_str) else {
                let r = JsonRpcResponse {
                    jsonrpc: "2.0",
                    id,
                    result: None,
                    error: Some(json!({
                        "code": -32602,
                        "message": "Missing tool `name` in tools/call params"
                    })),
                };
                return serde_json::to_string(&r).ok();
            };
            let args = req
                .params
                .get("arguments")
                .cloned()
                .unwrap_or_else(|| json!({}));
            JsonRpcResponse {
                jsonrpc: "2.0",
                id,
                result: Some(dispatch_tool_call(name, &args)),
                error: None,
            }
        }
        other => JsonRpcResponse {
            jsonrpc: "2.0",
            id,
            result: None,
            error: Some(json!({
                "code": -32601,
                "message": format!("Method not found: {other}")
            })),
        },
    };

    serde_json::to_string(&resp).ok()
}

fn read_next_rpc_frame<R: BufRead>(reader: &mut R) -> io::Result<Option<(String, FramingMode)>> {
    loop {
        let mut line = String::new();
        let n = reader.read_line(&mut line)?;
        if n == 0 {
            return Ok(None);
        }
        let trimmed = line.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed.starts_with('{') {
            return Ok(Some((trimmed.to_string(), FramingMode::Newline)));
        }
        if let Some((hdr, val)) = trimmed.split_once(':') {
            if hdr.trim().eq_ignore_ascii_case("Content-Length") {
                let len: usize = val.trim().parse().map_err(|e| {
                    io::Error::new(io::ErrorKind::InvalidData, format!("Bad Content-Length: {e}"))
                })?;
                // Consume remaining header lines up to blank `\r\n` / `\n`
                loop {
                    let mut hline = String::new();
                    let hn = reader.read_line(&mut hline)?;
                    if hn == 0 || hline.trim().is_empty() {
                        break;
                    }
                }
                let mut body = vec![0u8; len];
                reader.read_exact(&mut body)?;
                let s = String::from_utf8(body).map_err(|e| {
                    io::Error::new(io::ErrorKind::InvalidData, format!("Invalid UTF-8 body: {e}"))
                })?;
                return Ok(Some((s, FramingMode::ContentLength)));
            }
        }
    }
}

fn write_rpc_frame<W: Write>(writer: &mut W, payload: &str, mode: FramingMode) -> io::Result<()> {
    match mode {
        FramingMode::Newline => {
            writer.write_all(payload.as_bytes())?;
            writer.write_all(b"\n")?;
        }
        FramingMode::ContentLength => {
            write!(writer, "Content-Length: {}\r\n\r\n{}", payload.len(), payload)?;
        }
    }
    writer.flush()
}

/// Run the ClearNC MCP server over stdin/stdout until EOF.
pub fn run_mcp_stdio() -> io::Result<()> {
    let stdin = io::stdin();
    let stdout = io::stdout();
    let mut reader = stdin.lock();
    let mut writer = stdout.lock();

    while let Some((msg, mode)) = read_next_rpc_frame(&mut reader)? {
        if let Some(reply) = handle_mcp_jsonrpc_message(&msg) {
            write_rpc_frame(&mut writer, &reply, mode)?;
        }
    }
    Ok(())
}
