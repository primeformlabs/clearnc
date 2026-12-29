//! Lightweight zero-dependency HTTP/1.1 Studio server (`clearnc serve`).
//! Serves static assets from `--web-dir` and exposes:
//! - `GET  /api/schema`
//! - `GET  /api/examples`
//! - `POST /api/validate`
//! - `POST /api/compile`
//! - `POST /api/simulate`
//! - `POST /api/certify`
//! with permissive CORS headers and `OPTIONS` preflight support.

use std::collections::HashMap;
use std::fs;
use std::io::{self, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Component, Path, PathBuf};
use std::sync::Arc;
use std::thread;
use std::time::Duration;

use serde::{Deserialize, Serialize};

use crate::certify::{certify_program, CertifyExecOptions, CertifyRequest};
use crate::diagnostics::ValidationReport;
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
    compile_program_with_config_and_pickup, parse, simulate_source_with_pickup_mode_and_plans,
    validate_source_for_controller,
};

const MAX_HEADER_BYTES: usize = 64 * 1024;
const MAX_BODY_BYTES: usize = 4 * 1024 * 1024;

#[derive(Debug, Clone)]
pub struct ServerConfig {
    pub host: String,
    pub port: u16,
    pub web_dir: PathBuf,
    pub examples_dir: PathBuf,
}

impl ServerConfig {
    pub fn new(host: impl Into<String>, port: u16, web_dir: PathBuf, examples_dir: PathBuf) -> Self {
        Self {
            host: host.into(),
            port,
            web_dir,
            examples_dir,
        }
    }
}

#[derive(Debug, Clone)]
pub struct HttpRequest {
    pub method: String,
    pub path: String,
    pub headers: HashMap<String, String>,
    pub body: Vec<u8>,
}

#[derive(Debug, Clone)]
pub struct HttpResponse {
    pub status: u16,
    pub reason: &'static str,
    pub content_type: &'static str,
    pub body: Vec<u8>,
}

impl HttpResponse {
    fn json(status: u16, reason: &'static str, val: &impl Serialize) -> Self {
        let body = serde_json::to_vec(val).unwrap_or_else(|e| {
            format!(r#"{{"error":"JSON serialization failed: {e}"}}"#).into_bytes()
        });
        Self {
            status,
            reason,
            content_type: "application/json; charset=utf-8",
            body,
        }
    }

    fn error(status: u16, reason: &'static str, msg: impl Into<String>) -> Self {
        let payload = serde_json::json!({ "error": msg.into() });
        Self::json(status, reason, &payload)
    }

    fn no_content() -> Self {
        Self {
            status: 204,
            reason: "No Content",
            content_type: "text/plain; charset=utf-8",
            body: Vec::new(),
        }
    }

    pub fn to_bytes(&self) -> Vec<u8> {
        let header = format!(
            "HTTP/1.1 {} {}\r\n\
             Content-Type: {}\r\n\
             Content-Length: {}\r\n\
             Access-Control-Allow-Origin: *\r\n\
             Access-Control-Allow-Methods: GET, POST, OPTIONS\r\n\
             Access-Control-Allow-Headers: Content-Type, Authorization\r\n\
             Access-Control-Expose-Headers: X-ClearNC-Server\r\n\
             Access-Control-Max-Age: 86400\r\n\
             X-ClearNC-Server: 1\r\n\
             Cache-Control: no-cache\r\n\
             Connection: close\r\n\
             \r\n",
            self.status,
            self.reason,
            self.content_type,
            self.body.len()
        );
        let mut out = header.into_bytes();
        out.extend_from_slice(&self.body);
        out
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ExampleEntry {
    pub id: String,
    pub name: String,
    pub flavor: String,
    pub filename: String,
    pub source: String,
}

#[derive(Debug, Clone, Deserialize)]
struct ValidateRequest {
    source: String,
    #[serde(default)]
    controller: Option<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidateOpSummary {
    pub kind: String,
    pub tool: Option<String>,
    pub line: usize,
    pub transform_label: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidateStepSummary {
    pub index: usize,
    pub title: String,
    pub line: usize,
    pub ops: Vec<ValidateOpSummary>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidateSetupSummary {
    pub index: usize,
    pub title: String,
    pub orientation: String,
    pub line: usize,
    pub steps: Vec<ValidateStepSummary>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ValidateResponse {
    pub ok: bool,
    pub program_name: Option<String>,
    pub flavor: Option<String>,
    pub validation: ValidationReport,
    pub setups: Vec<ValidateSetupSummary>,
}

#[derive(Debug, Clone, Deserialize)]
struct CompileRequest {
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
    prove_mode: Option<bool>,
    #[serde(default)]
    safe_restart_blocks: Option<bool>,
    #[serde(default)]
    has_probe: Option<bool>,
    #[serde(default)]
    pickup_mode: Option<String>,
    #[serde(default)]
    tool_setup: Option<ToolSetupOptions>,
}

#[derive(Debug, Clone, Deserialize)]
struct SimulateRequest {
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

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SimulateResponse {
    pub ok: bool,
    pub program_name: Option<String>,
    pub flavor: Option<String>,
    pub validation: ValidationReport,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub simulation: Option<SimulationResult>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub optimization: Option<OptimizationSummary>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub multi_tool_plans: Vec<MultiToolPlanSummary>,
}

pub fn resolve_examples_dir(web_dir: &Path) -> PathBuf {
    let cwd_examples = PathBuf::from("examples");
    if cwd_examples.is_dir() {
        return cwd_examples;
    }
    if let Some(parent) = web_dir.parent() {
        let sibling = parent.join("examples");
        if sibling.is_dir() {
            return sibling;
        }
    }
    let manifest_examples = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
    if manifest_examples.is_dir() {
        return manifest_examples;
    }
    cwd_examples
}

pub fn load_examples(examples_dir: &Path) -> Vec<ExampleEntry> {
    let Ok(rd) = fs::read_dir(examples_dir) else {
        return Vec::new();
    };
    let mut entries = Vec::new();
    for entry in rd.flatten() {
        let path = entry.path();
        if path.extension().and_then(|e| e.to_str()) != Some("cnc") {
            continue;
        }
        let Ok(source) = fs::read_to_string(&path) else {
            continue;
        };
        let filename = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("example.cnc")
            .to_string();
        let id = path
            .file_stem()
            .and_then(|s| s.to_str())
            .unwrap_or("example")
            .to_string();
        let (name, flavor) = match parse(&source) {
            Ok(ast) => (ast.name, ast.flavor),
            Err(_) => (id.clone(), "unknown".to_string()),
        };
        entries.push(ExampleEntry {
            id,
            name,
            flavor,
            filename,
            source,
        });
    }
    entries.sort_by(|a, b| a.id.cmp(&b.id));
    entries
}

pub fn handle_http_request(req: &HttpRequest, cfg: &ServerConfig) -> HttpResponse {
    if req.method == "OPTIONS" {
        return HttpResponse::no_content();
    }

    let path = req.path.split('?').next().unwrap_or("/");

    match (req.method.as_str(), path) {
        ("GET", "/api/schema") => {
            let schema = build_schema();
            HttpResponse::json(200, "OK", &schema)
        }
        ("GET", "/api/examples") => {
            let examples = load_examples(&cfg.examples_dir);
            HttpResponse::json(200, "OK", &examples)
        }
        ("POST", "/api/validate") => {
            let body_req: ValidateRequest = match serde_json::from_slice(&req.body) {
                Ok(r) => r,
                Err(e) => return HttpResponse::error(400, "Bad Request", format!("Invalid JSON body: {e}")),
            };
            let (report, expanded_opt) =
                validate_source_for_controller(&body_req.source, body_req.controller.as_deref());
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
                                            tool: op.fields.get("tool").and_then(EvalVal::as_str).map(str::to_string),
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
            let resp = ValidateResponse {
                ok: report.ok(),
                program_name,
                flavor,
                validation: report,
                setups,
            };
            HttpResponse::json(200, "OK", &resp)
        }
        ("POST", "/api/compile") => {
            let body_req: CompileRequest = match serde_json::from_slice(&req.body) {
                Ok(r) => r,
                Err(e) => return HttpResponse::error(400, "Bad Request", format!("Invalid JSON body: {e}")),
            };
            let tmap = body_req
                .tool_offsets
                .or_else(|| body_req.tooling_map.as_ref().map(tooling_map_from_pockets));
            let mut opts = CompileOptions {
                controller: body_req
                    .controller
                    .as_deref()
                    .map(str::trim)
                    .filter(|s| !s.is_empty())
                    .map(str::to_string),
                tooling_map: tmap,
                program_number: body_req.program_number,
                optimize_tool_changes: body_req.optimize_tool_changes,
                resolution: body_req.resolution,
                mill3_post: body_req.mill3_post.unwrap_or_default(),
                lathe_post: body_req.lathe_post.unwrap_or_default(),
                mill5_post: Default::default(),
                millturn_post: Default::default(),
                tool_setup: body_req.tool_setup.unwrap_or_default(),
            };
            if let Some(p) = body_req.prove_mode {
                opts.mill3_post.prove_mode = p;
                opts.lathe_post.prove_mode = p;
                opts.mill5_post.prove_mode = p;
                opts.millturn_post.prove_mode = p;
            }
            if let Some(sr) = body_req.safe_restart_blocks {
                opts.mill3_post.safe_restart_blocks = sr;
                opts.lathe_post.safe_restart = sr;
                opts.mill5_post.safe_restart = sr;
                opts.millturn_post.safe_restart = sr;
            }
            let result = compile_program_with_config_and_pickup(
                &body_req.source,
                &opts,
                body_req.has_probe,
                body_req.pickup_mode.as_deref(),
            );
            HttpResponse::json(200, "OK", &result)
        }
        ("POST", "/api/simulate") => {
            let body_req: SimulateRequest = match serde_json::from_slice(&req.body) {
                Ok(r) => r,
                Err(e) => return HttpResponse::error(400, "Bad Request", format!("Invalid JSON body: {e}")),
            };
            let (report, sim_opt, exp_opt, opt_summary, multi_tool_plans) =
                simulate_source_with_pickup_mode_and_plans(
                    &body_req.source,
                    body_req.optimize_tool_changes,
                    body_req.resolution.as_deref(),
                    body_req.has_probe,
                    body_req.pickup_mode.as_deref(),
                );
            let ok = report.ok() && sim_opt.as_ref().is_none_or(|s| s.ok);
            let resp = SimulateResponse {
                ok,
                program_name: exp_opt.as_ref().map(|e| e.name.clone()),
                flavor: exp_opt.as_ref().map(|e| e.flavor.clone()),
                validation: report,
                simulation: sim_opt,
                optimization: opt_summary,
                multi_tool_plans,
            };
            HttpResponse::json(200, "OK", &resp)
        }
        ("POST", "/api/certify") => {
            let body_req: CertifyRequest = match serde_json::from_slice(&req.body) {
                Ok(r) => r,
                Err(e) => return HttpResponse::error(400, "Bad Request", format!("Invalid JSON body: {e}")),
            };
            let report = certify_program(&body_req, &CertifyExecOptions::default());
            HttpResponse::json(200, "OK", &report)
        }
        ("POST", "/api/verify-nc") => {
            let body_req: crate::gcode_verify::ExternalNcVerifyRequest =
                match serde_json::from_slice(&req.body) {
                    Ok(r) => r,
                    Err(e) => {
                        return HttpResponse::error(
                            400,
                            "Bad Request",
                            format!("Invalid JSON body: {e}"),
                        );
                    }
                };
            let report = crate::gcode_verify::verify_external_nc(&body_req);
            HttpResponse::json(200, "OK", &report)
        }
        ("POST", "/api/machines/custom") => {
            match crate::wasm::register_custom_machine_json(&req.body) {
                Ok(bytes) => HttpResponse {
                    status: 200,
                    reason: "OK",
                    content_type: "application/json; charset=utf-8",
                    body: bytes,
                },
                Err(e) => HttpResponse::error(400, "Bad Request", e),
            }
        }
        ("GET", p) if p.starts_with("/api/") => {
            HttpResponse::error(404, "Not Found", format!("Unknown API endpoint '{p}'"))
        }
        ("POST", p) if p.starts_with("/api/") => {
            HttpResponse::error(404, "Not Found", format!("Unknown API endpoint '{p}'"))
        }
        ("GET", p) => serve_static(&cfg.web_dir, p),
        _ => HttpResponse::error(405, "Method Not Allowed", format!("Unsupported method '{}'", req.method)),
    }
}

fn serve_static(web_dir: &Path, raw_path: &str) -> HttpResponse {
    let decoded = percent_decode(raw_path);
    if decoded.contains('\0') || decoded.contains('\\') {
        return HttpResponse::error(403, "Forbidden", "Invalid path");
    }
    let rel = decoded.trim_start_matches('/');
    let rel_path = if rel.is_empty() { "index.html" } else { rel };

    // Reject path traversal components before touching the filesystem
    let candidate_rel = Path::new(rel_path);
    for comp in candidate_rel.components() {
        match comp {
            Component::Normal(_) => {}
            _ => return HttpResponse::error(403, "Forbidden", "Path traversal denied"),
        }
    }

    let Ok(canon_root) = fs::canonicalize(web_dir) else {
        return HttpResponse::error(
            404,
            "Not Found",
            format!("Web directory '{}' not found", web_dir.display()),
        );
    };

    let mut full = canon_root.join(candidate_rel);
    if full.is_dir() {
        full = full.join("index.html");
    }

    let Ok(canon_target) = fs::canonicalize(&full) else {
        return HttpResponse::error(404, "Not Found", format!("Asset '{rel_path}' not found"));
    };

    if !canon_target.starts_with(&canon_root) {
        return HttpResponse::error(403, "Forbidden", "Path traversal denied");
    }

    match fs::read(&canon_target) {
        Ok(bytes) => HttpResponse {
            status: 200,
            reason: "OK",
            content_type: content_type_for_path(&canon_target),
            body: bytes,
        },
        Err(_) => HttpResponse::error(404, "Not Found", format!("Asset '{rel_path}' not readable")),
    }
}

fn content_type_for_path(path: &Path) -> &'static str {
    match path
        .extension()
        .and_then(|e| e.to_str())
        .map(|s| s.to_ascii_lowercase())
        .as_deref()
    {
        Some("html" | "htm") => "text/html; charset=utf-8",
        Some("js" | "mjs") => "application/javascript; charset=utf-8",
        Some("css") => "text/css; charset=utf-8",
        Some("svg") => "image/svg+xml",
        Some("json") => "application/json; charset=utf-8",
        Some("webmanifest") => "application/manifest+json",
        Some("wasm") => "application/wasm",
        Some("png") => "image/png",
        Some("ico") => "image/x-icon",
        Some("txt" | "cnc") => "text/plain; charset=utf-8",
        _ => "application/octet-stream",
    }
}

fn percent_decode(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let (Some(h), Some(l)) = (hex_val(bytes[i + 1]), hex_val(bytes[i + 2])) {
                out.push((h << 4) | l);
                i += 3;
                continue;
            }
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn hex_val(b: u8) -> Option<u8> {
    match b {
        b'0'..=b'9' => Some(b - b'0'),
        b'a'..=b'f' => Some(b - b'a' + 10),
        b'A'..=b'F' => Some(b - b'A' + 10),
        _ => None,
    }
}

fn read_http_request(stream: &mut TcpStream) -> io::Result<Option<HttpRequest>> {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(10)));

    let mut buf = Vec::with_capacity(4096);
    let mut chunk = [0u8; 4096];
    let header_end = loop {
        if let Some(pos) = find_header_end(&buf) {
            break pos;
        }
        if buf.len() > MAX_HEADER_BYTES {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "Headers too large"));
        }
        let n = stream.read(&mut chunk)?;
        if n == 0 {
            if buf.is_empty() {
                return Ok(None);
            }
            return Err(io::Error::new(io::ErrorKind::UnexpectedEof, "Incomplete HTTP headers"));
        }
        buf.extend_from_slice(&chunk[..n]);
    };

    let header_str = String::from_utf8_lossy(&buf[..header_end]);
    let mut lines = header_str.split("\r\n");
    let req_line = lines
        .next()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "Empty request line"))?;
    let mut parts = req_line.split_whitespace();
    let method = parts
        .next()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "Missing HTTP method"))?
        .to_ascii_uppercase();
    let path = parts
        .next()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "Missing request path"))?
        .to_string();

    let mut headers = HashMap::new();
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            headers.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
        }
    }

    let content_length: usize = headers
        .get("content-length")
        .and_then(|s| s.parse().ok())
        .unwrap_or(0);
    if content_length > MAX_BODY_BYTES {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "Request body too large"));
    }

    if headers
        .get("expect")
        .is_some_and(|v| v.eq_ignore_ascii_case("100-continue"))
    {
        let _ = stream.write_all(b"HTTP/1.1 100 Continue\r\n\r\n");
        let _ = stream.flush();
    }

    let body_start = header_end + 4;
    let mut body = Vec::with_capacity(content_length);
    if buf.len() > body_start {
        let take = (buf.len() - body_start).min(content_length);
        body.extend_from_slice(&buf[body_start..body_start + take]);
    }
    while body.len() < content_length {
        let remaining = content_length - body.len();
        let to_read = remaining.min(chunk.len());
        let n = stream.read(&mut chunk[..to_read])?;
        if n == 0 {
            break;
        }
        body.extend_from_slice(&chunk[..n]);
    }

    Ok(Some(HttpRequest {
        method,
        path,
        headers,
        body,
    }))
}

fn find_header_end(buf: &[u8]) -> Option<usize> {
    buf.windows(4).position(|w| w == b"\r\n\r\n")
}

fn handle_connection(mut stream: TcpStream, cfg: &ServerConfig) {
    let resp = match read_http_request(&mut stream) {
        Ok(Some(req)) => handle_http_request(&req, cfg),
        Ok(None) => return,
        Err(e) => HttpResponse::error(400, "Bad Request", format!("Malformed HTTP request: {e}")),
    };
    let _ = stream.write_all(&resp.to_bytes());
    let _ = stream.flush();
}

pub fn serve(cfg: ServerConfig) -> io::Result<()> {
    let addr = format!("{}:{}", cfg.host, cfg.port);
    let listener = TcpListener::bind(&addr)?;
    let cfg = Arc::new(cfg);
    println!(
        "ClearNC Studio listening on http://{} (web: {}, examples: {})",
        addr,
        cfg.web_dir.display(),
        cfg.examples_dir.display()
    );
    for incoming in listener.incoming() {
        match incoming {
            Ok(stream) => {
                let cfg_c = Arc::clone(&cfg);
                thread::spawn(move || handle_connection(stream, &cfg_c));
            }
            Err(e) => {
                eprintln!("Accept error: {e}");
            }
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn test_config(web_dir: PathBuf) -> ServerConfig {
        let examples_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples");
        ServerConfig::new("127.0.0.1", 0, web_dir, examples_dir)
    }

    fn make_req(method: &str, path: &str, body: &[u8]) -> HttpRequest {
        HttpRequest {
            method: method.into(),
            path: path.into(),
            headers: HashMap::new(),
            body: body.to_vec(),
        }
    }

    fn make_temp_web_dir() -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("clearnc_web_test_{nanos}"));
        fs::create_dir_all(&dir).unwrap();
        fs::write(dir.join("index.html"), "<html>ClearNC Studio</html>").unwrap();
        fs::write(dir.join("app.js"), "console.log('clearnc');").unwrap();
        fs::write(dir.join("style.css"), "body { margin: 0; }").unwrap();
        dir
    }

    #[test]
    fn api_schema_and_examples_and_cors() {
        let web_dir = make_temp_web_dir();
        let cfg = test_config(web_dir.clone());

        // OPTIONS preflight
        let opt = handle_http_request(&make_req("OPTIONS", "/api/compile", &[]), &cfg);
        assert_eq!(opt.status, 204);
        let raw_opt = String::from_utf8(opt.to_bytes()).unwrap();
        assert!(raw_opt.contains("Access-Control-Allow-Origin: *"));

        // GET /api/schema
        let s_res = handle_http_request(&make_req("GET", "/api/schema", &[]), &cfg);
        assert_eq!(s_res.status, 200);
        let s_json: serde_json::Value = serde_json::from_slice(&s_res.body).unwrap();
        assert_eq!(s_json["spec_version"], "v1");
        assert!(s_json["operations"].as_array().unwrap().len() >= 29);

        // GET /api/examples
        let e_res = handle_http_request(&make_req("GET", "/api/examples", &[]), &cfg);
        assert_eq!(e_res.status, 200);
        let e_json: serde_json::Value = serde_json::from_slice(&e_res.body).unwrap();
        let arr = e_json.as_array().unwrap();
        assert_eq!(arr.len(), 19);
        assert!(arr.iter().any(|x| x["id"] == "mocha01_bedplate_multistage_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "intent_only_manifold_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "intent_only_shaft_lathe" && x["flavor"] == "lathe"));
        assert!(arr.iter().any(|x| x["id"] == "drive_shaft_lathe" && x["flavor"] == "lathe"));
        assert!(arr.iter().any(|x| x["id"] == "hb401_threaded_body_id_lathe" && x["flavor"] == "lathe"));
        assert!(arr.iter().any(|x| x["id"] == "tailstock_shaft_lathe" && x["flavor"] == "lathe"));
        assert!(arr.iter().any(|x| x["id"] == "sensor_bracket_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "l_bracket_complex_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "bearing_plate_two_sided_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "manifold_flush_wall_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "large_plate_strap_g68_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "curved_link_dowel_pins_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "curved_arm_two_hole_g68_mill3" && x["flavor"] == "mill_3axis"));
        assert!(arr.iter().any(|x| x["id"] == "manifold_5sided_mill5" && x["flavor"] == "mill_5axis"));
        assert!(arr.iter().any(|x| x["id"] == "impeller_hub_tube_mill5" && x["flavor"] == "mill_5axis"));
        assert!(arr.iter().any(|x| x["id"] == "aerospace_rib_head_table_mill5" && x["flavor"] == "mill_5axis"));
        assert!(arr.iter().any(|x| x["id"] == "drive_hub_integrex_i200st" && x["flavor"] == "mill_turn"));

        let _ = fs::remove_dir_all(&web_dir);
    }

    #[test]
    fn api_validate_and_compile_and_error_handling() {
        let web_dir = make_temp_web_dir();
        let cfg = test_config(web_dir.clone());
        let src = fs::read_to_string(
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/sensor_bracket_mill3.cnc"),
        )
        .unwrap();

        // POST /api/validate
        let v_body = serde_json::to_vec(&serde_json::json!({ "source": src })).unwrap();
        let v_res = handle_http_request(&make_req("POST", "/api/validate", &v_body), &cfg);
        assert_eq!(v_res.status, 200);
        let v_json: serde_json::Value = serde_json::from_slice(&v_res.body).unwrap();
        assert_eq!(v_json["ok"], true);
        assert_eq!(v_json["program_name"], "Sensor_Bracket_VMC");
        assert_eq!(v_json["flavor"], "mill_3axis");
        assert_eq!(v_json["setups"].as_array().unwrap().len(), 2);

        // POST /api/compile
        let c_body = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": "mitsubishi_m80"
        }))
        .unwrap();
        let c_res = handle_http_request(&make_req("POST", "/api/compile", &c_body), &cfg);
        assert_eq!(c_res.status, 200);
        let c_json: serde_json::Value = serde_json::from_slice(&c_res.body).unwrap();
        assert_eq!(c_json["ok"], true);
        assert_eq!(c_json["controller"], "mitsubishi_m80");
        assert!(c_json["gcode"]["setup_1"].as_str().unwrap().contains("G52 X0. Y0. Z0."));
        assert!(!c_json["source_map"]["entries"].as_array().unwrap().is_empty());
        assert!(c_json["estimated_cycle_seconds"].as_f64().unwrap() > 0.0);
        assert_eq!(c_json["simulation"]["ok"], true);
        assert_eq!(c_json["simulation"]["collision_count"], 0);
        assert_eq!(c_json["simulation"]["setups"].as_array().unwrap().len(), 2);
        assert_eq!(c_json["optimization"]["policy"], "batched");
        assert_eq!(c_json["optimization"]["tool_changes_before"], 32);
        assert_eq!(c_json["optimization"]["tool_changes_after"], 9);
        assert_eq!(c_json["optimization"]["tool_changes_saved"], 23);

        // POST /api/compile with optimize_tool_changes=false -> strict
        let s_body = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": "mitsubishi_m80",
            "optimize_tool_changes": false
        }))
        .unwrap();
        let s_res = handle_http_request(&make_req("POST", "/api/compile", &s_body), &cfg);
        assert_eq!(s_res.status, 200);
        let s_json: serde_json::Value = serde_json::from_slice(&s_res.body).unwrap();
        assert_eq!(s_json["optimization"]["policy"], "strict");
        assert_eq!(s_json["optimization"]["tool_changes_saved"], 0);
        assert_eq!(s_json["optimization"]["tool_changes_after"], 32);

        // POST /api/compile with tool_setup options -> emits companion tool_setup_gcode
        let ts_body = serde_json::to_vec(&serde_json::json!({
            "source": src,
            "controller": "mitsubishi_m80",
            "tool_setup": {
                "include_all_tools": true,
                "tool_referenced_overrides": {}
            }
        }))
        .unwrap();
        let ts_res = handle_http_request(&make_req("POST", "/api/compile", &ts_body), &cfg);
        assert_eq!(ts_res.status, 200);
        let ts_json: serde_json::Value = serde_json::from_slice(&ts_res.body).unwrap();
        assert_eq!(ts_json["ok"], true);
        assert!(ts_json["tool_setup_gcode"].as_str().is_some_and(|s| s.contains("ONE-TIME TOOL SETUP")));

        // POST /api/simulate
        let sim_res = handle_http_request(&make_req("POST", "/api/simulate", &v_body), &cfg);
        assert_eq!(sim_res.status, 200);
        let sim_json: serde_json::Value = serde_json::from_slice(&sim_res.body).unwrap();
        assert_eq!(sim_json["ok"], true);
        assert_eq!(sim_json["simulation"]["flavor"], "mill_3axis");
        assert_eq!(sim_json["simulation"]["collision_count"], 0);

        // Invalid JSON -> 400
        let bad = handle_http_request(&make_req("POST", "/api/validate", b"{not json"), &cfg);
        assert_eq!(bad.status, 400);

        // Safety violation returns ok=false + structured diagnostics
        let unsafe_lathe = r#"
            clearnc v1
            program "Unsafe" { flavor: lathe, units: metric, material: "EN8", author: engineer }
            stock { form: round_bar, dia: 40mm, stick_out: 60mm }
            tools { tool t1 { type: od_turn, insert: "CNMG120408" } }
            setup "Op1" {
              safety { safe_index: (dia 150mm, z 40mm) }
              step "Face" { face { tool: t1, from_z: 1mm, to_z: 0mm, doc: 1mm, speed: 180 m/min, feed: 0.2 mm/rev } }
            }
        "#;
        let u_body = serde_json::to_vec(&serde_json::json!({ "source": unsafe_lathe })).unwrap();
        let u_res = handle_http_request(&make_req("POST", "/api/validate", &u_body), &cfg);
        assert_eq!(u_res.status, 200);
        let u_json: serde_json::Value = serde_json::from_slice(&u_res.body).unwrap();
        assert_eq!(u_json["ok"], false);
        assert!(u_json["validation"]["diagnostics"]
            .as_array()
            .unwrap()
            .iter()
            .any(|d| d["code"] == "CNC-L01"));

        let _ = fs::remove_dir_all(&web_dir);
    }

    #[test]
    fn static_files_and_path_traversal_protection() {
        let web_dir = make_temp_web_dir();
        let cfg = test_config(web_dir.clone());

        let idx = handle_http_request(&make_req("GET", "/", &[]), &cfg);
        assert_eq!(idx.status, 200);
        assert_eq!(idx.content_type, "text/html; charset=utf-8");
        assert_eq!(String::from_utf8(idx.body).unwrap(), "<html>ClearNC Studio</html>");

        let js = handle_http_request(&make_req("GET", "/app.js", &[]), &cfg);
        assert_eq!(js.status, 200);
        assert_eq!(js.content_type, "application/javascript; charset=utf-8");

        let css = handle_http_request(&make_req("GET", "/style.css", &[]), &cfg);
        assert_eq!(css.status, 200);
        assert_eq!(css.content_type, "text/css; charset=utf-8");

        fs::write(web_dir.join("manifest.webmanifest"), r#"{"name":"ClearNC Studio"}"#).unwrap();
        let mf = handle_http_request(&make_req("GET", "/manifest.webmanifest", &[]), &cfg);
        assert_eq!(mf.status, 200);
        assert_eq!(mf.content_type, "application/manifest+json");

        fs::write(web_dir.join("clearnc.wasm"), b"\0asm\x01\0\0\0").unwrap();
        let wasm = handle_http_request(&make_req("GET", "/clearnc.wasm", &[]), &cfg);
        assert_eq!(wasm.status, 200);
        assert_eq!(wasm.content_type, "application/wasm");

        // Traversal attempts must be rejected
        for evil in ["/../Cargo.toml", "/%2e%2e/Cargo.toml", "/..\\Cargo.toml"] {
            let r = handle_http_request(&make_req("GET", evil, &[]), &cfg);
            assert_eq!(r.status, 403, "Expected 403 for traversal path {evil}");
        }

        let _ = fs::remove_dir_all(&web_dir);
    }

    #[test]
    fn tcp_roundtrip_serves_schema() {
        let web_dir = make_temp_web_dir();
        let listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let port = listener.local_addr().unwrap().port();
        let cfg = test_config(web_dir.clone());

        let handle = thread::spawn(move || {
            let (stream, _) = listener.accept().unwrap();
            handle_connection(stream, &cfg);
        });

        let mut client = TcpStream::connect(("127.0.0.1", port)).unwrap();
        client
            .write_all(b"GET /api/schema HTTP/1.1\r\nHost: localhost\r\n\r\n")
            .unwrap();
        let mut resp_bytes = Vec::new();
        client.read_to_end(&mut resp_bytes).unwrap();
        handle.join().unwrap();

        let text = String::from_utf8(resp_bytes).unwrap();
        assert!(text.starts_with("HTTP/1.1 200 OK\r\n"));
        assert!(text.contains("Access-Control-Allow-Origin: *"));
        assert!(text.contains("X-ClearNC-Server: 1"));
        assert!(text.contains("Access-Control-Expose-Headers: X-ClearNC-Server"));
        let (_, body) = text.split_once("\r\n\r\n").unwrap();
        let parsed: serde_json::Value = serde_json::from_str(body).unwrap();
        assert_eq!(parsed["spec_version"], "v1");

        let _ = fs::remove_dir_all(&web_dir);
    }

    #[test]
    fn api_certify_certified_safe_and_crash_mutation_failure() {
        let web_dir = make_temp_web_dir();
        let cfg = test_config(web_dir.clone());

        // 1. Certified safe 5-axis program
        let mill5_src = fs::read_to_string(
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("examples/impeller_hub_tube_mill5.cnc"),
        )
        .unwrap();
        let ok_body = serde_json::to_vec(&serde_json::json!({
            "source": mill5_src,
            "controller": "haas_umc750"
        }))
        .unwrap();
        let ok_res = handle_http_request(&make_req("POST", "/api/certify", &ok_body), &cfg);
        assert_eq!(ok_res.status, 200);
        let ok_json: serde_json::Value = serde_json::from_slice(&ok_res.body).unwrap();
        assert_eq!(ok_json["ok"], true);
        assert_eq!(ok_json["status"], "certified");
        assert!(matches!(
            ok_json["engine"].as_str(),
            Some("lean4_kernel" | "wasm_safety_gate")
        ));
        assert_eq!(ok_json["flavor"], "mill_5axis");
        assert!(ok_json["blocks_checked"].as_u64().unwrap_or(0) > 100);
        assert!(!ok_json["invariants_verified"].as_array().unwrap().is_empty());
        assert!(ok_json["failures"].as_array().unwrap().is_empty());

        // 2. Crash-injected Haas G53 during active G254 DWO -> structured JSON failure
        let bad_haas_nc = "%\nO05001\nG53 G00 Z0.\nG254\nG53 G00 Z0.\nG255\nM30\n%\n";
        let fail_body = serde_json::to_vec(&serde_json::json!({
            "source": mill5_src,
            "controller": "haas_umc750",
            "gcode_override": bad_haas_nc
        }))
        .unwrap();
        let fail_res = handle_http_request(&make_req("POST", "/api/certify", &fail_body), &cfg);
        assert_eq!(fail_res.status, 200);
        let fail_json: serde_json::Value = serde_json::from_slice(&fail_res.body).unwrap();
        assert_eq!(fail_json["ok"], false);
        assert_eq!(fail_json["status"], "failed");
        let fails = fail_json["failures"].as_array().unwrap();
        assert_eq!(fails.len(), 1);
        assert_eq!(fails[0]["code"], "HAAS_MACHINE_MOVE_DURING_G254_DWO");
        assert_eq!(fails[0]["line"], 5);
        assert_eq!(fails[0]["gcode_line"], "G53 G00 Z0.");
        assert!(!fails[0]["context"].as_array().unwrap().is_empty());

        // 3. Invalid JSON -> 400
        let bad_req = handle_http_request(&make_req("POST", "/api/certify", b"{bad"), &cfg);
        assert_eq!(bad_req.status, 400);

        let _ = fs::remove_dir_all(&web_dir);
    }

    #[test]
    fn api_verify_nc_and_custom_machine_endpoints() {
        let web_dir = make_temp_web_dir();
        let cfg = test_config(web_dir.clone());

        // 1. POST /api/verify-nc valid mill3 NC
        let vnc_body = serde_json::to_vec(&serde_json::json!({
            "gcode": "O2001\nG90 G21 G17\nT01 M06\nS6000 M03\nG00 G43 H01 Z25.\nG00 X0. Y0.\nG01 Z-2. F400.\nG01 X20. F800.\nG00 Z25.\nM05\nG91 G28 Z0.\nG90\nM30\n",
            "controller": "fanuc_mill",
            "flavor": "mill_3axis",
            "stock": { "form": "block", "size": [100.0, 80.0, 20.0] },
            "tools": [{ "t": 1, "h": 1, "d": 1, "tool_type": "flat_end_mill", "dia_mm": 10.0, "flute_len_mm": 22.0, "reach_mm": 35.0, "center_cutting": true }]
        }))
        .unwrap();
        let vnc_res = handle_http_request(&make_req("POST", "/api/verify-nc", &vnc_body), &cfg);
        assert_eq!(vnc_res.status, 200);
        let vnc_json: serde_json::Value = serde_json::from_slice(&vnc_res.body).unwrap();
        assert_eq!(vnc_json["ok"], true, "verify-nc failed: {vnc_json}");
        assert_eq!(vnc_json["sim_collisions_total"], 0);

        let vnc_bad = handle_http_request(&make_req("POST", "/api/verify-nc", b"{bad"), &cfg);
        assert_eq!(vnc_bad.status, 400);

        // 2. POST /api/machines/custom registers a custom machine visible in /api/schema
        let mut prof = crate::machines::resolve_machine("haas_vf2ss").unwrap();
        prof.id = "custom_http_vf2_test".into();
        prof.name = "Custom HTTP VF-2".into();
        prof.default = false;
        let cm_body = serde_json::to_vec(&prof).unwrap();
        let cm_res =
            handle_http_request(&make_req("POST", "/api/machines/custom", &cm_body), &cfg);
        assert_eq!(cm_res.status, 200);
        let cm_json: serde_json::Value = serde_json::from_slice(&cm_res.body).unwrap();
        assert_eq!(cm_json["ok"], true);
        assert_eq!(cm_json["registered"][0]["id"], "custom_http_vf2_test");

        let schema_res = handle_http_request(&make_req("GET", "/api/schema", b""), &cfg);
        assert_eq!(schema_res.status, 200);
        let schema_json: serde_json::Value = serde_json::from_slice(&schema_res.body).unwrap();
        assert!(schema_json["controllers"]["mill_3axis"]
            .as_array()
            .unwrap()
            .iter()
            .any(|c| c["id"] == "custom_http_vf2_test"));

        let cm_bad =
            handle_http_request(&make_req("POST", "/api/machines/custom", b"{bad"), &cfg);
        assert_eq!(cm_bad.status, 400);

        let _ = fs::remove_dir_all(&web_dir);
    }
}
