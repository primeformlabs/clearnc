//! Wave 3 CI zero-drift gate:
//! 1. Verifies generated sections & reference artifacts match live Rust (`src/schema.rs` & `src/agent_cli.rs`)
//!    byte-for-byte (supports `CLEARNC_BLESS_DOCS=1` to update generated files).
//! 2. Compiles/validates EVERY fenced ```clearnc code block in `README.md`, `skills/clearnc/SKILL.md`,
//!    `skills/clearnc/references/*.md`, `web/llms.txt`, `web/llms-full.txt`, and `clearnc guide mill3|lathe`.
//! 3. Verifies 100% operation parity across `src/schema.rs` and `web/clearnc-highlighter.js`.

use std::collections::HashSet;
use std::fs;
use std::path::Path;

use clearnc::agent_cli::{
    generate_errors_reference_md, generate_llms_full_txt, generate_machines_reference_md,
    generate_operations_reference_md, generate_skill_ops_block, render_guide,
};
use clearnc::check_source_fast;
use clearnc::schema::{build_schema, BLOCK_NAMES, LATHE_OP_NAMES, MILL3_OP_NAMES};

fn normalize_lf(s: &str) -> String {
    s.replace("\r\n", "\n")
}

fn replace_generated_ops_block(skill_md: &str, generated_block: &str) -> String {
    let norm = normalize_lf(skill_md);
    let start_tag = "<!-- BEGIN GENERATED: clearnc-ops -->";
    let end_tag = "<!-- END GENERATED: clearnc-ops -->";
    let start_idx = norm
        .find(start_tag)
        .expect("SKILL.md missing <!-- BEGIN GENERATED: clearnc-ops -->");
    let end_idx = norm
        .find(end_tag)
        .expect("SKILL.md missing <!-- END GENERATED: clearnc-ops -->")
        + end_tag.len();
    format!("{}{}{}", &norm[..start_idx], generated_block, &norm[end_idx..])
}

fn assert_or_bless_file(path: &str, expected: &str, bless: bool) {
    let expected_lf = normalize_lf(expected);
    if bless {
        if let Some(parent) = Path::new(path).parent() {
            fs::create_dir_all(parent).expect("create parent dirs");
        }
        fs::write(path, &expected_lf).unwrap_or_else(|e| panic!("failed writing {path}: {e}"));
        return;
    }
    let actual = fs::read_to_string(path)
        .unwrap_or_else(|e| panic!("Missing generated file {path} ({e}). Run with CLEARNC_BLESS_DOCS=1."));
    let actual_lf = normalize_lf(&actual);
    assert_eq!(
        actual_lf.trim_end(),
        expected_lf.trim_end(),
        "Drift detected in `{path}`! Re-run with `CLEARNC_BLESS_DOCS=1 cargo test --test skill_and_docs_drift`."
    );
}

#[test]
fn generated_skill_docs_and_web_schema_have_zero_drift() {
    let bless = std::env::var("CLEARNC_BLESS_DOCS")
        .ok()
        .is_some_and(|v| v == "1" || v.eq_ignore_ascii_case("true"));

    let skill_path = "skills/clearnc/SKILL.md";
    let raw_skill = fs::read_to_string(skill_path).expect("read skills/clearnc/SKILL.md");
    let expected_skill = replace_generated_ops_block(&raw_skill, &generate_skill_ops_block());
    assert_or_bless_file(skill_path, &expected_skill, bless);
    assert!(
        expected_skill.len() <= 16_384,
        "skills/clearnc/SKILL.md must stay compact (<= 16 KB), got {} bytes",
        expected_skill.len()
    );

    let agents_md = fs::read_to_string("AGENTS.md").expect("read AGENTS.md");
    assert!(
        agents_md.len() <= 6_144,
        "AGENTS.md must stay concise (<= 6 KB), got {} bytes",
        agents_md.len()
    );

    assert_or_bless_file(
        "skills/clearnc/references/operations.md",
        &generate_operations_reference_md(),
        bless,
    );
    assert_or_bless_file(
        "skills/clearnc/references/errors.md",
        &generate_errors_reference_md(),
        bless,
    );
    assert_or_bless_file(
        "skills/clearnc/references/machines.md",
        &generate_machines_reference_md(),
        bless,
    );

    let traps_md =
        fs::read_to_string("skills/clearnc/references/traps.md").expect("read traps.md");
    let expected_llms_full = generate_llms_full_txt(&expected_skill, &traps_md);
    assert_or_bless_file("web/llms-full.txt", &expected_llms_full, bless);

    let schema_json =
        serde_json::to_string_pretty(&build_schema()).expect("serialize build_schema()");
    assert_or_bless_file("web/schema.json", &schema_json, bless);
}

fn extract_clearnc_fenced_blocks(markdown: &str) -> Vec<String> {
    let mut blocks = Vec::new();
    let mut in_block = false;
    let mut cur = String::new();
    for line in normalize_lf(markdown).lines() {
        let trimmed = line.trim();
        if !in_block && (trimmed == "```clearnc" || trimmed == "```cnc") {
            in_block = true;
            cur.clear();
        } else if in_block && trimmed == "```" {
            in_block = false;
            blocks.push(cur.clone());
        } else if in_block {
            cur.push_str(line);
            cur.push('\n');
        }
    }
    blocks
}

#[test]
fn every_clearnc_code_block_in_readme_skill_llms_and_cli_guides_validates_cleanly() {
    let doc_files = [
        "README.md",
        "skills/clearnc/SKILL.md",
        "skills/clearnc/references/traps.md",
        "web/llms.txt",
    ];
    let mut checked = 0usize;
    for path in doc_files {
        let content = fs::read_to_string(path).unwrap_or_else(|e| panic!("read {path}: {e}"));
        for (idx, snippet) in extract_clearnc_fenced_blocks(&content).into_iter().enumerate() {
            let rep = check_source_fast(&snippet, None);
            assert!(
                rep.ok,
                "Fenced clearnc block #{} in `{path}` failed validation:\n{}\n--- snippet ---\n{}",
                idx + 1,
                rep.validation.format_human(),
                snippet
            );
            checked += 1;
        }
    }
    assert!(
        checked >= 6,
        "Expected at least 6 fenced clearnc examples across docs, found {checked}"
    );

    // Also verify CLI `clearnc guide mill3` and `clearnc guide lathe` embedded programs
    for topic in ["mill3", "lathe"] {
        let txt = render_guide(Some(topic)).expect("guide");
        let src = txt.lines().skip(2).collect::<Vec<_>>().join("\n");
        let rep = check_source_fast(&src, None);
        assert!(
            rep.ok,
            "`clearnc guide {topic}` program failed validation:\n{}",
            rep.validation.format_human()
        );
    }

    // Ensure README no longer advertises unimplemented `swarf` or `tool_axis`
    let readme = fs::read_to_string("README.md").expect("read README.md");
    assert!(
        !readme.contains("`swarf`") && !readme.contains("`tool_axis`"),
        "README.md must not advertise unimplemented `swarf` or `tool_axis`"
    );
}

#[test]
fn schema_and_web_syntax_highlighter_cover_all_operations_and_blocks() {
    let schema = build_schema();
    let schema_ops: HashSet<&str> = schema.operations.iter().map(|o| o.name.as_str()).collect();
    for &op in LATHE_OP_NAMES
        .iter()
        .chain(MILL3_OP_NAMES.iter())
        .chain(["sampled_5axis", "part_transfer", "back_face"].iter())
    {
        assert!(
            schema_ops.contains(op),
            "Operation `{op}` missing from `schema::build_schema().operations`"
        );
    }

    let hl = fs::read_to_string("web/clearnc-highlighter.js")
        .expect("read web/clearnc-highlighter.js");
    for &op in &schema_ops {
        assert!(
            hl.contains(&format!("'{op}'")),
            "Operation `{op}` missing from `web/clearnc-highlighter.js`"
        );
    }
    for &blk in BLOCK_NAMES {
        assert!(
            hl.contains(&format!("'{blk}'")),
            "Block keyword `{blk}` missing from `web/clearnc-highlighter.js`"
        );
    }
}
