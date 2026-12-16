//! Comprehensive Regression Suite for Universal Controller-Aware G-Code Sanitization
//! and Hard Hardware-Compliance Gate (`CNC-GC12`).

use std::collections::BTreeMap;

use clearnc::certify::{certify_program, CertifyExecOptions, CertifyRequest, GcodeOverride};
use clearnc::gcode_sanitize::{
    audit_gcode_controller_compliance, is_forbidden_iso_comment_char, CommentStyle,
    ComplianceViolationKind, ControllerGcodeLimits,
};
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::machines::{resolve_machine, ControllerDialect};
use clearnc::motion::{CompileOptions, ToolSetupOptions};
use clearnc::simulate::SimResolution;
use clearnc::{
    compile_program_with_config, compile_program_with_pickup_mode, validate_source, CompiledGcode,
};

const ADVERSARIAL_TITLE: &str = "Super-Long Aerospace Bracket Ø12.5 — ±0.02 @ 45° → ≥8.0 ≤12.0 ((nested parens)) [macro brackets] | pipe | ! & ; % # $ @ \\\\ extra words pushing well past 150 characters total length for screen scroll testing";
const ADVERSARIAL_NOTE: &str = "Clamp Ø20.0mm boss — ±0.05mm TIR @ 90° → verify ((double parens)) [G54] | check >= 15.0mm clearance! & confirm #5021 / $HOME / 100% torque before cycle start with extra padding past 150 chars";

fn assert_nc_strictly_compliant(nc: &str, dialect: ControllerDialect, label: &str) {
    let limits = ControllerGcodeLimits::for_dialect(dialect);
    let issues = audit_gcode_controller_compliance(nc, dialect);
    assert!(
        issues.is_empty(),
        "[{label} / {}] expected 0 controller compliance issues, got {:?}\n--- NC ---\n{nc}",
        dialect.display_name(),
        issues
    );

    // Belt-and-suspenders raw byte & character invariants
    for (idx, line) in nc.lines().enumerate() {
        let ln = idx + 1;
        assert!(
            line.bytes().all(|b| (0x20..=0x7E).contains(&b)),
            "[{label} L{ln}] non-ASCII or control byte found in: {line:?}"
        );
        if limits.comment_style == CommentStyle::Parens {
            let mut depth = 0usize;
            let mut has_comment = false;
            for ch in line.chars() {
                match ch {
                    '(' => {
                        has_comment = true;
                        assert_eq!(depth, 0, "[{label} L{ln}] nested '(' in: {line}");
                        depth += 1;
                    }
                    ')' => {
                        assert!(depth > 0, "[{label} L{ln}] unmatched ')' in: {line}");
                        depth -= 1;
                    }
                    other if depth > 0 => {
                        assert!(
                            !is_forbidden_iso_comment_char(other),
                            "[{label} L{ln}] forbidden ISO comment symbol '{other}' in: {line}"
                        );
                    }
                    _ => {}
                }
            }
            assert_eq!(depth, 0, "[{label} L{ln}] unclosed '(' in: {line}");
            if has_comment {
                assert!(
                    line.len() <= limits.max_comment_line_len,
                    "[{label} L{ln}] comment line len {} > {}: {line}",
                    line.len(),
                    limits.max_comment_line_len
                );
            }
        } else if line.contains(';') {
            assert!(
                line.len() <= limits.max_comment_line_len,
                "[{label} L{ln}] semicolon comment line len {} > {}: {line}",
                line.len(),
                limits.max_comment_line_len
            );
        }
    }
}

fn assert_valid_source_map(res: &clearnc::CompileResult, label: &str) {
    let smap = res.source_map.as_ref().expect("source_map present");
    let gc = res.gcode.as_ref().expect("gcode present");
    let line_counts: BTreeMap<usize, usize> = match gc {
        CompiledGcode::Single(nc) => {
            let mut m = BTreeMap::new();
            m.insert(1, nc.lines().count());
            m
        }
        CompiledGcode::Setups(map) => map
            .iter()
            .filter_map(|(k, v)| {
                let idx = k.strip_prefix("setup_")?.parse::<usize>().ok()?;
                Some((idx, v.lines().count()))
            })
            .collect(),
    };
    assert!(!smap.entries.is_empty(), "[{label}] empty SourceMap");
    for entry in &smap.entries {
        let total = line_counts
            .get(&entry.setup_index)
            .copied()
            .or_else(|| line_counts.get(&1).copied())
            .unwrap_or(0);
        assert!(
            entry.gcode_start_line >= 1
                && entry.gcode_start_line <= entry.gcode_end_line
                && entry.gcode_end_line <= total,
            "[{label}] invalid SourceMap entry {:?} vs total_lines={total}",
            entry
        );
    }
}

fn adversarial_mill3_source() -> String {
    let base = include_str!("../examples/sensor_bracket_mill3.cnc");
    let patched = base
        .replacen(
            "program \"Sensor_Bracket_VMC\"",
            &format!("program \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "setup \"Op 1 - Top Side in Vise\"",
            &format!("setup \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "step \"Face top surface to Z0\"",
            &format!("step \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "  datum {",
            &format!("  datum {{\n    notes: \"{ADVERSARIAL_NOTE}\""),
            1,
        );
    assert_ne!(base, patched);
    patched
}

fn adversarial_lathe_source() -> String {
    let base = include_str!("../examples/drive_shaft_lathe.cnc");
    let patched = base
        .replacen(
            "program \"Drive_Shaft_Op1\"",
            &format!("program \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "setup \"Op 1 - Main Turning\"",
            &format!("setup \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "step \"Face raw bar end to Z0\"",
            &format!("step \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "  datum {",
            &format!("  datum {{\n    notes: \"{ADVERSARIAL_NOTE}\""),
            1,
        );
    assert_ne!(base, patched);
    patched
}

fn adversarial_mill5_source() -> String {
    let base = include_str!("../examples/manifold_5sided_mill5.cnc");
    let patched = base
        .replacen(
            "program \"Hydraulic_Manifold_5Axis\"",
            &format!("program \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "setup \"Single Setup — 5-Sided Manifold\"",
            &format!("setup \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "step \"Top Face (+Z): Valve Cavity, Hex Seat & M8 Mount Holes\"",
            &format!("step \"{ADVERSARIAL_TITLE}\""),
            1,
        );
    assert_ne!(base, patched);
    patched
}

fn adversarial_millturn_source() -> String {
    let base = include_str!("../examples/drive_hub_integrex_i200st.cnc");
    let patched = base
        .replacen(
            "program \"Drive_Hub_INTEGREX_i200ST\"",
            &format!("program \"{ADVERSARIAL_TITLE}\""),
            1,
        )
        .replacen(
            "setup \"Single-Channel Multi-Tasking (Op 1 Main + Op 2 Sub-Spindle)\"",
            &format!("setup \"{ADVERSARIAL_TITLE}\""),
            1,
        );
    assert_ne!(base, patched);
    patched
}

#[test]
fn adversarial_mill3_all_controllers_strictly_compliant_with_valid_sourcemap() {
    let src = adversarial_mill3_source();
    let controllers = [
        "mitsubishi_m80",
        "ace_micromatic_mcv450_m80",
        "fanuc_mill",
        "dmg_mori_cmx600v",
        "haas_vf2ss",
        "mazak_matrix_nexus2",
        "syntec_21ma_vmc",
        "okuma_genos_m560v",
        "brother_speedio_s700xd1",
        "siemens_828d_mill",
        "dmg_mori_cmx600v_siemens",
    ];

    for ctrl in controllers {
        let machine = resolve_machine(ctrl).expect("machine exists");
        let opts = CompileOptions {
            controller: Some(ctrl.into()),
            optimize_tool_changes: Some(true),
            resolution: Some("standard".into()),
            tool_setup: ToolSetupOptions {
                include_all_tools: true,
                ..Default::default()
            },
            ..Default::default()
        };
        let res = compile_program_with_config(&src, &opts);
        assert!(
            res.ok,
            "[{ctrl}] compile failed:\n{}",
            res.validation.format_human()
        );
        let gv = res.gcode_verification.as_ref().expect("gv present");
        assert!(gv.ok, "[{ctrl}] gcode_verification failed: {:?}", gv.issues);
        assert!(
            !gv.issues.iter().any(|i| i.code == "CNC-GC12"),
            "[{ctrl}] unexpected CNC-GC12 issue: {:?}",
            gv.issues
        );
        match res.gcode.as_ref().expect("gcode") {
            CompiledGcode::Single(nc) => assert_nc_strictly_compliant(nc, machine.dialect, ctrl),
            CompiledGcode::Setups(map) => {
                for (k, nc) in map {
                    assert_nc_strictly_compliant(nc, machine.dialect, &format!("{ctrl}:{k}"));
                }
            }
        }
        if let Some(ref ts_nc) = res.tool_setup_gcode {
            assert_nc_strictly_compliant(ts_nc, machine.dialect, &format!("{ctrl}:tool_setup"));
        }
        assert_valid_source_map(&res, ctrl);
    }
}

#[test]
fn adversarial_lathe_all_controllers_strictly_compliant_with_valid_sourcemap() {
    let src = adversarial_lathe_source();
    let controllers = [
        "syntec_22ta",
        "fanuc_lathe",
        "dmg_mori_nlx2500_700",
        "haas_st20",
        "okuma_lb3000_ex2",
        "siemens_828d_lathe",
        "dmg_mori_nlx2500_siemens",
    ];

    for ctrl in controllers {
        let machine = resolve_machine(ctrl).expect("machine exists");
        let opts = CompileOptions {
            controller: Some(ctrl.into()),
            optimize_tool_changes: Some(true),
            resolution: Some("standard".into()),
            tool_setup: ToolSetupOptions {
                include_all_tools: true,
                ..Default::default()
            },
            ..Default::default()
        };
        let res = compile_program_with_config(&src, &opts);
        assert!(
            res.ok,
            "[{ctrl}] lathe compile failed:\n{}",
            res.validation.format_human()
        );
        let gv = res.gcode_verification.as_ref().expect("gv present");
        assert!(gv.ok, "[{ctrl}] lathe gv failed: {:?}", gv.issues);
        assert!(!gv.issues.iter().any(|i| i.code == "CNC-GC12"));
        match res.gcode.as_ref().expect("gcode") {
            CompiledGcode::Single(nc) => assert_nc_strictly_compliant(nc, machine.dialect, ctrl),
            CompiledGcode::Setups(map) => {
                for (k, nc) in map {
                    assert_nc_strictly_compliant(nc, machine.dialect, &format!("{ctrl}:{k}"));
                }
            }
        }
        if let Some(ref ts_nc) = res.tool_setup_gcode {
            assert_nc_strictly_compliant(ts_nc, machine.dialect, &format!("{ctrl}:tool_setup"));
        }
        assert_valid_source_map(&res, ctrl);
    }
}

#[test]
fn adversarial_mill5_all_controllers_strictly_compliant_with_valid_sourcemap() {
    let src = adversarial_mill5_source();
    let controllers = [
        "mitsubishi_m80_5axis",
        "fanuc_5axis",
        "haas_umc750",
        "mazak_variaxis_i600",
        "okuma_mu5000v",
        "siemens_840d",
    ];

    for ctrl in controllers {
        let machine = resolve_machine(ctrl).expect("machine exists");
        let res = compile_program_with_pickup_mode(
            &src,
            Some(ctrl),
            None,
            None,
            Some(true),
            Some("standard"),
            None,
            None,
        );
        assert!(
            res.ok,
            "[{ctrl}] mill5 compile failed:\n{}",
            res.validation.format_human()
        );
        let gv = res.gcode_verification.as_ref().expect("gv present");
        assert!(gv.ok, "[{ctrl}] mill5 gv failed: {:?}", gv.issues);
        assert!(!gv.issues.iter().any(|i| i.code == "CNC-GC12"));
        match res.gcode.as_ref().expect("gcode") {
            CompiledGcode::Single(nc) => assert_nc_strictly_compliant(nc, machine.dialect, ctrl),
            CompiledGcode::Setups(map) => {
                for (k, nc) in map {
                    assert_nc_strictly_compliant(nc, machine.dialect, &format!("{ctrl}:{k}"));
                }
            }
        }
        assert_valid_source_map(&res, ctrl);
    }
}

#[test]
fn adversarial_millturn_all_controllers_strictly_compliant_with_valid_sourcemap() {
    let src = adversarial_millturn_source();
    let controllers = [
        "mazak_integrex_i200st",
        "mazak_integrex_i300s_smoothx",
        "okuma_multus_u3000",
    ];

    for ctrl in controllers {
        let machine = resolve_machine(ctrl).expect("machine exists");
        let res = compile_program_with_pickup_mode(
            &src,
            Some(ctrl),
            None,
            None,
            Some(true),
            Some("standard"),
            None,
            None,
        );
        assert!(
            res.ok,
            "[{ctrl}] millturn compile failed:\n{}",
            res.validation.format_human()
        );
        let gv = res.gcode_verification.as_ref().expect("gv present");
        assert!(gv.ok, "[{ctrl}] millturn gv failed: {:?}", gv.issues);
        assert!(!gv.issues.iter().any(|i| i.code == "CNC-GC12"));
        match res.gcode.as_ref().expect("gcode") {
            CompiledGcode::Single(nc) => assert_nc_strictly_compliant(nc, machine.dialect, ctrl),
            CompiledGcode::Setups(map) => {
                for (k, nc) in map {
                    assert_nc_strictly_compliant(nc, machine.dialect, &format!("{ctrl}:{k}"));
                }
            }
        }
        assert_valid_source_map(&res, ctrl);
    }
}

#[test]
fn audit_gcode_controller_compliance_catches_every_broken_m80_violation() {
    let broken_m80 = [
        "\u{FEFF}%",
        "O1001 (POCKET (NESTED PARENS))",
        "(BORE Ø10.0 — ±0.05)",
        "(ROUGH [MACRO BRACKETS] | PIPE)",
        "(BAD SYMBOLS < > ! & % ; # $ @ \\ \" INSIDE COMMENT)",
        "(THIS MITSUBISHI M80 COMMENT LINE IS NINETY SIX CHARACTERS LONG AND BREAKS SCREEN SCROLLING NOW!)",
        "(UNCLOSED COMMENT LINE",
        "G00 X10.) Y20.",
        "G01\tX20. F500.",
        "M30",
        "%",
    ]
    .join("\n");

    let issues = audit_gcode_controller_compliance(&broken_m80, ControllerDialect::MitsubishiM80);

    // Line 1: UTF-8 BOM -> NonAsciiByte
    assert!(
        issues.iter().any(|i| i.line == 1 && i.kind == ComplianceViolationKind::NonAsciiByte),
        "expected BOM NonAsciiByte on L1, got: {issues:?}"
    );
    // Line 2: nested ((...))
    assert!(
        issues.iter().any(|i| i.line == 2 && i.kind == ComplianceViolationKind::NestedParenthesis),
        "expected NestedParenthesis on L2, got: {issues:?}"
    );
    // Line 3: Ø and — and ±
    assert!(
        issues.iter().any(|i| i.line == 3 && i.kind == ComplianceViolationKind::NonAsciiByte),
        "expected NonAsciiByte on L3, got: {issues:?}"
    );
    // Line 4: [ ] and |
    assert!(
        issues.iter().any(|i| {
            i.line == 4
                && i.kind == ComplianceViolationKind::ForbiddenCommentSymbol
                && i.message.contains("'['")
                && i.message.contains("']'")
                && i.message.contains("'|'")
        }),
        "expected ForbiddenCommentSymbol for [ ] | on L4, got: {issues:?}"
    );
    // Line 5: < > ! & % ; # $ @ \ "
    assert!(
        issues.iter().any(|i| i.line == 5 && i.kind == ComplianceViolationKind::ForbiddenCommentSymbol),
        "expected ForbiddenCommentSymbol on L5, got: {issues:?}"
    );
    // Line 6: 96-char comment line (> 72)
    assert!(
        issues.iter().any(|i| i.line == 6 && i.kind == ComplianceViolationKind::CommentLineTooLong),
        "expected CommentLineTooLong on L6, got: {issues:?}"
    );
    // Line 7: unclosed '('
    assert!(
        issues.iter().any(|i| i.line == 7 && i.kind == ComplianceViolationKind::UnbalancedParenthesis),
        "expected UnbalancedParenthesis on L7, got: {issues:?}"
    );
    // Line 8: stray ')'
    assert!(
        issues.iter().any(|i| i.line == 8 && i.kind == ComplianceViolationKind::UnbalancedParenthesis),
        "expected UnbalancedParenthesis on L8, got: {issues:?}"
    );
    // Line 9: tab control char
    assert!(
        issues.iter().any(|i| i.line == 9 && i.kind == ComplianceViolationKind::ControlCharacter),
        "expected ControlCharacter on L9, got: {issues:?}"
    );

    // Siemens semicolon controller must reject ISO paren comments and >100-char comments
    let broken_siemens = format!(
        "(ISO COMMENT ON SIEMENS)\n; {}\nM30\n",
        "A".repeat(105)
    );
    let siemens_issues =
        audit_gcode_controller_compliance(&broken_siemens, ControllerDialect::Siemens840d);
    assert!(siemens_issues
        .iter()
        .any(|i| i.line == 1 && i.kind == ComplianceViolationKind::ParenCommentOnSemicolonController));
    assert!(siemens_issues
        .iter()
        .any(|i| i.line == 2 && i.kind == ComplianceViolationKind::CommentLineTooLong));
}

#[test]
fn cnc_gc12_hard_gate_blocks_gcode_verify_and_certify_on_tampered_nc() {
    let src = include_str!("../examples/sensor_bracket_mill3.cnc");
    let (_, exp_opt) = validate_source(src);
    let exp = exp_opt.expect("expand sensor_bracket_mill3");
    let (opt_prog, _) = clearnc::optimizer::optimize_program(&exp, Some(true));
    let plan = clearnc::compiler_mill3::compile_mill3(&opt_prog);
    let (nc_map, _) =
        clearnc::post_mill3::post_mill3(&plan, "mitsubishi_m80", None, 1001).expect("post mill3");

    // Tamper setup_1 with the exact M80 shop-floor failure modes
    let mut tampered = nc_map.clone();
    let bad_s1 = nc_map["setup_1"].replacen(
        "G54",
        "(BAD (NESTED) Ø10 — [BRACKET] | PIPE)\nG54",
        1,
    );
    tampered.insert("setup_1".into(), bad_s1);

    let gv = verify_compiled_gcode(
        &opt_prog,
        &plan,
        &CompiledGcode::Setups(tampered.clone()),
        "mitsubishi_m80",
        None,
        SimResolution::Standard,
    );
    assert!(!gv.ok, "gcode_verify must fail on CNC-GC12 violation");
    assert!(
        gv.issues
            .iter()
            .any(|i| i.code == "CNC-GC12" && i.rule == "gcode_controller_syntax_violation"),
        "expected CNC-GC12 / gcode_controller_syntax_violation, got: {:?}",
        gv.issues
    );

    // Formal certification MUST also fail when tampered NC violates CNC-GC12
    let cert_req = CertifyRequest {
        source: src.to_string(),
        controller: Some("mitsubishi_m80".into()),
        tooling_map: None,
        tool_offsets: None,
        program_number: Some(1001),
        optimize_tool_changes: Some(true),
        resolution: Some("standard".into()),
        mill3_post: None,
        lathe_post: None,
        has_probe: None,
        pickup_mode: None,
        gcode_override: Some(GcodeOverride::Setups(tampered)),
    };
    let cert_rep = certify_program(
        &cert_req,
        &CertifyExecOptions {
            force_wasm_engine: true,
            ..Default::default()
        },
    );
    assert!(
        !cert_rep.ok && cert_rep.status == "failed",
        "certify_program MUST fail when CNC-GC12 triggers, got: {:?}",
        cert_rep
    );
    assert!(
        cert_rep.failures.iter().any(|f| f.code == "CNC-GC12"),
        "expected CNC-GC12 failure in CertificationReport, got: {:?}",
        cert_rep.failures
    );

    // Also verify CNC-GC12 triggers on tampered Lathe, Mill5, and MillTurn G-code!
    // Lathe:
    let lathe_src = include_str!("../examples/drive_shaft_lathe.cnc");
    let (_, lexp_opt) = validate_source(lathe_src);
    let lexp = lexp_opt.expect("expand lathe");
    let (lopt, _) = clearnc::optimizer::optimize_program(&lexp, Some(true));
    let lplan = clearnc::compiler_lathe::compile_lathe(&lopt);
    let (lnc, _) = clearnc::post_lathe::post_lathe(&lplan, "syntec_22ta", None, 5001).expect("post lathe");
    let bad_lathe = lnc.replacen("G54", "(BAD (NESTED) Ø40 | PIPE)\nG54", 1);
    let lgv = verify_compiled_gcode(
        &lopt,
        &lplan,
        &CompiledGcode::Single(bad_lathe),
        "syntec_22ta",
        None,
        SimResolution::Standard,
    );
    assert!(!lgv.ok && lgv.issues.iter().any(|i| i.code == "CNC-GC12"), "Lathe must reject CNC-GC12: {:?}", lgv.issues);

    // Mill5:
    let m5_src = include_str!("../examples/manifold_5sided_mill5.cnc");
    let (_, m5exp_opt) = validate_source(m5_src);
    let m5exp = m5exp_opt.expect("expand mill5");
    let (m5opt, _) = clearnc::optimizer::optimize_program(&m5exp, Some(true));
    let m5plan = clearnc::compiler_mill5::compile_mill5(&m5opt);
    let (m5nc, _) = clearnc::post_mill5::post_mill5(&m5plan, "mitsubishi_m80_5axis", None, 2001).expect("post mill5");
    let mut bad_m5 = m5nc.clone();
    bad_m5.insert(
        "setup_1".into(),
        m5nc["setup_1"].replacen("G54", "(BAD [BRACKET] Ø25 | PIPE)\nG54", 1),
    );
    let m5gv = verify_compiled_gcode(
        &m5opt,
        &m5plan,
        &CompiledGcode::Setups(bad_m5),
        "mitsubishi_m80_5axis",
        None,
        SimResolution::Standard,
    );
    assert!(!m5gv.ok && m5gv.issues.iter().any(|i| i.code == "CNC-GC12"), "Mill5 must reject CNC-GC12: {:?}", m5gv.issues);

    // MillTurn:
    let mt_src = include_str!("../examples/drive_hub_integrex_i200st.cnc");
    let (_, mtexp_opt) = validate_source(mt_src);
    let mtexp = mtexp_opt.expect("expand millturn");
    let (mtopt, _) = clearnc::optimizer::optimize_program(&mtexp, Some(true));
    let mtplan = clearnc::compiler_millturn::compile_millturn(&mtopt);
    let (mtnc, _) = clearnc::post_millturn::post_millturn(&mtplan, "mazak_integrex_i200st", None, 3001).expect("post millturn");
    let mut bad_mt = mtnc.clone();
    bad_mt.insert(
        "setup_1".into(),
        mtnc["setup_1"].replacen("G54", "(BAD (NESTED) & PIPE | 96CHARS_PADDING_0123456789_0123456789_0123456789_0123456789)\nG54", 1),
    );
    let mtgv = verify_compiled_gcode(
        &mtopt,
        &mtplan,
        &CompiledGcode::Setups(bad_mt),
        "mazak_integrex_i200st",
        None,
        SimResolution::Standard,
    );
    assert!(!mtgv.ok && mtgv.issues.iter().any(|i| i.code == "CNC-GC12"), "MillTurn must reject CNC-GC12: {:?}", mtgv.issues);
}
