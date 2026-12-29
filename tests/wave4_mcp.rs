//! Wave 4 regression tests: built-in zero-dependency stdio MCP server (`clearnc mcp`).
//! Verifies both newline-delimited JSON-RPC 2.0 and `Content-Length` framing over real
//! subprocess stdio pipes across `initialize`, `notifications/initialized`, `tools/list`,
//! and `tools/call` (`clearnc_check`, `clearnc_show`, `clearnc_explain`, `clearnc_compile`,
//! `clearnc_certify`, `clearnc_format`).

use std::io::{BufRead, BufReader, Read, Write};
use std::process::{Command, Stdio};

use clearnc::agent_cli::render_guide;
use serde_json::{json, Value};

#[test]
fn mcp_stdio_server_handles_newline_jsonrpc_lifecycle_and_all_core_tools() {
    let bin = env!("CARGO_BIN_EXE_clearnc");
    let mut child = Command::new(bin)
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .expect("spawn `clearnc mcp`");

    let mut stdin = child.stdin.take().expect("child stdin");
    let stdout = child.stdout.take().expect("child stdout");
    let mut reader = BufReader::new(stdout);

    fn send_and_recv(
        stdin: &mut std::process::ChildStdin,
        reader: &mut BufReader<std::process::ChildStdout>,
        req: Value,
    ) -> Value {
        let mut line = serde_json::to_string(&req).expect("serialize req");
        line.push('\n');
        stdin.write_all(line.as_bytes()).expect("write req");
        stdin.flush().expect("flush req");

        let mut resp_line = String::new();
        reader.read_line(&mut resp_line).expect("read resp");
        serde_json::from_str(&resp_line)
            .unwrap_or_else(|e| panic!("invalid JSON-RPC response `{resp_line}`: {e}"))
    }

    // 1. initialize
    let init_resp = send_and_recv(&mut stdin, &mut reader, json!({
        "jsonrpc": "2.0",
        "id": 1,
        "method": "initialize",
        "params": {
            "protocolVersion": "2024-11-05",
            "capabilities": {},
            "clientInfo": { "name": "test-client", "version": "1.0" }
        }
    }));
    assert_eq!(init_resp["id"], 1);
    assert_eq!(init_resp["result"]["serverInfo"]["name"], "clearnc");

    // 2. notifications/initialized (no id -> no reply; follow immediately with tools/list)
    let notif = "{\"jsonrpc\":\"2.0\",\"method\":\"notifications/initialized\"}\n";
    stdin.write_all(notif.as_bytes()).expect("write notif");
    stdin.flush().expect("flush notif");

    let list_resp = send_and_recv(&mut stdin, &mut reader, json!({
        "jsonrpc": "2.0",
        "id": 2,
        "method": "tools/list",
        "params": {}
    }));
    assert_eq!(list_resp["id"], 2);
    let tools = list_resp["result"]["tools"]
        .as_array()
        .expect("tools array");
    let tool_names: Vec<&str> = tools
        .iter()
        .filter_map(|t| t["name"].as_str())
        .collect();
    for expected in [
        "clearnc_check",
        "clearnc_compile",
        "clearnc_certify",
        "clearnc_show",
        "clearnc_explain",
        "clearnc_machines",
        "clearnc_guide",
        "clearnc_format",
    ] {
        assert!(
            tool_names.contains(&expected),
            "tools/list missing `{expected}`: {tool_names:?}"
        );
    }

    let valid_src = render_guide(Some("mill3"))
        .expect("mill3 guide")
        .lines()
        .skip(2)
        .collect::<Vec<_>>()
        .join("\n");

    // 3. clearnc_check (valid)
    let check_resp = send_and_recv(&mut stdin, &mut reader, json!({
        "jsonrpc": "2.0",
        "id": 3,
        "method": "tools/call",
        "params": {
            "name": "clearnc_check",
            "arguments": {
                "source": valid_src,
                "controller": "mitsubishi_m80"
            }
        }
    }));
    assert_eq!(check_resp["result"]["isError"], false);
    let check_payload: Value = serde_json::from_str(
        check_resp["result"]["content"][0]["text"]
            .as_str()
            .expect("check text"),
    )
    .expect("parse check json");
    assert_eq!(check_payload["ok"], true);

    // 4. clearnc_show & clearnc_explain
    let show_resp = send_and_recv(&mut stdin, &mut reader, json!({
        "jsonrpc": "2.0",
        "id": 4,
        "method": "tools/call",
        "params": {
            "name": "clearnc_show",
            "arguments": { "target": "pocket" }
        }
    }));
    assert_eq!(show_resp["result"]["isError"], false);
    assert!(show_resp["result"]["content"][0]["text"]
        .as_str()
        .unwrap()
        .contains("\"boundary\""));

    let exp_resp = send_and_recv(&mut stdin, &mut reader, json!({
        "jsonrpc": "2.0",
        "id": 5,
        "method": "tools/call",
        "params": {
            "name": "clearnc_explain",
            "arguments": { "code": "CNC-M03" }
        }
    }));
    assert_eq!(exp_resp["result"]["isError"], false);
    assert!(exp_resp["result"]["content"][0]["text"]
        .as_str()
        .unwrap()
        .contains("CNC-M03"));

    // 5. clearnc_compile & clearnc_certify & clearnc_format
    let comp_resp = send_and_recv(&mut stdin, &mut reader, json!({
        "jsonrpc": "2.0",
        "id": 6,
        "method": "tools/call",
        "params": {
            "name": "clearnc_compile",
            "arguments": {
                "source": valid_src,
                "controller": "mitsubishi_m80"
            }
        }
    }));
    assert_eq!(comp_resp["result"]["isError"], false);
    let comp_text = comp_resp["result"]["content"][0]["text"].as_str().unwrap();
    assert!(comp_text.len() < 45_000, "MCP compile receipt must stay compact");
    let comp_val: Value = serde_json::from_str(comp_text).expect("parse compile json");
    assert_eq!(comp_val["ok"], true);
    assert!(comp_val.get("gcode").is_some());

    let cert_resp = send_and_recv(&mut stdin, &mut reader, json!({
        "jsonrpc": "2.0",
        "id": 7,
        "method": "tools/call",
        "params": {
            "name": "clearnc_certify",
            "arguments": {
                "source": valid_src,
                "controller": "mitsubishi_m80",
                "engine": "rust"
            }
        }
    }));
    assert_eq!(cert_resp["result"]["isError"], false);

    let fmt_resp = send_and_recv(&mut stdin, &mut reader, json!({
        "jsonrpc": "2.0",
        "id": 8,
        "method": "tools/call",
        "params": {
            "name": "clearnc_format",
            "arguments": { "source": valid_src }
        }
    }));
    assert_eq!(fmt_resp["result"]["isError"], false);
    assert!(fmt_resp["result"]["content"][0]["text"]
        .as_str()
        .unwrap()
        .starts_with("clearnc v1"));

    drop(stdin);
    let status = child.wait().expect("wait child exit");
    assert!(status.success(), "`clearnc mcp` should exit 0 on EOF");
}

#[test]
fn mcp_stdio_server_also_supports_content_length_framing() {
    let bin = env!("CARGO_BIN_EXE_clearnc");
    let mut child = Command::new(bin)
        .arg("mcp")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .spawn()
        .expect("spawn `clearnc mcp`");

    let mut stdin = child.stdin.take().expect("stdin");
    let stdout = child.stdout.take().expect("stdout");
    let mut reader = BufReader::new(stdout);

    let body = serde_json::to_string(&json!({
        "jsonrpc": "2.0",
        "id": 99,
        "method": "ping"
    }))
    .unwrap();
    write!(stdin, "Content-Length: {}\r\n\r\n{}", body.len(), body).expect("write framed");
    stdin.flush().expect("flush");

    let mut hdr = String::new();
    reader.read_line(&mut hdr).expect("read Content-Length");
    assert!(hdr.starts_with("Content-Length:"), "expected Content-Length header, got: {hdr}");
    let len: usize = hdr
        .split_once(':')
        .unwrap()
        .1
        .trim()
        .parse()
        .expect("parse length");
    let mut blank = String::new();
    reader.read_line(&mut blank).expect("read blank line");

    let mut resp_buf = vec![0u8; len];
    reader.read_exact(&mut resp_buf).expect("read body");
    let resp: Value = serde_json::from_slice(&resp_buf).expect("parse json");
    assert_eq!(resp["id"], 99);

    drop(stdin);
    assert!(child.wait().unwrap().success());
}
