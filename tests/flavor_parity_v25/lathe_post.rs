use clearnc::compiler_lathe::compile_lathe;
use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::motion::LathePostOptions;
use clearnc::optimizer::optimize_program;
use clearnc::post_lathe::{post_lathe, post_lathe_setups, post_lathe_with_options};
use clearnc::{parse, CompiledGcode, SimResolution, ValidationReport};

fn drive_shaft_src() -> String {
    std::fs::read_to_string("examples/drive_shaft_lathe.cnc").expect("read drive_shaft_lathe.cnc")
}

#[test]
fn lathe_default_post_is_byte_identical_across_dialects() {
    let src = drive_shaft_src();
    let prog = parse(&src).expect("parse");
    let mut val = ValidationReport::default();
    let exp = expand_program(&prog, &mut val);
    let (opt, _) = optimize_program(&exp, Some(true));
    let plan = compile_lathe(&opt);

    for ctrl in [
        "syntec_22ta",
        "fanuc_lathe",
        "haas_st20",
        "siemens_828d_lathe",
        "okuma_lb3000_ex2",
    ] {
        let (base_nc, _) = post_lathe(&plan, ctrl, None, 5001).expect("post_lathe");
        let (opt_nc, _) =
            post_lathe_with_options(&plan, ctrl, None, 5001, &LathePostOptions::default())
                .expect("post_lathe_with_options");
        assert_eq!(base_nc, opt_nc, "{ctrl} default output must be byte-identical");
        assert!(!base_nc.contains("SAFE RESTART"), "{ctrl} leaked SAFE RESTART");
        assert!(
            !base_nc.contains("FIRST-ARTICLE PROVING MODE"),
            "{ctrl} leaked prove banner"
        );
        assert!(!base_nc.contains("PROVE CHECK:"), "{ctrl} leaked prove check");
    }
}

#[test]
fn lathe_safe_restart_and_prove_mode_emit_valid_nc_across_dialects() {
    let src = drive_shaft_src();
    let prog = parse(&src).expect("parse");
    let mut val = ValidationReport::default();
    let exp = expand_program(&prog, &mut val);
    let (opt, _) = optimize_program(&exp, Some(true));
    let plan = compile_lathe(&opt);

    let cases = [
        ("syntec_22ta", "N100 G18 G21 G40 G80 G97 G99 G54", "G50 S", "("),
        ("fanuc_lathe", "N100 G18 G21 G40 G80 G97 G99 G54", "G50 S", "("),
        ("haas_st20", "N100 G18 G21 G40 G80 G97 G99 G54", "G50 S", "("),
        ("siemens_828d_lathe", "N100 G18 G40 G90 G71 G95 G97 DIAMON", "LIMS=", "; "),
        ("okuma_lb3000_ex2", "N100 G18 G40 G90 G95 G97 G140", "G50 S", "("),
    ];

    for (ctrl, expect_n100, expect_clamp, comment_prefix) in cases {
        let prove_opts = LathePostOptions {
            prove_mode: true,
            safe_restart: false,
            ..Default::default()
        };
        let (nc, _) =
            post_lathe_with_options(&plan, ctrl, None, 5001, &prove_opts).expect("prove post");

        assert!(
            nc.contains(&format!("{comment_prefix}=== FIRST-ARTICLE PROVING MODE")),
            "[{ctrl}] missing prove banner:\n{nc}"
        );
        assert!(
            nc.contains("SAFE RESTART N100"),
            "[{ctrl}] missing SAFE RESTART N100:\n{nc}"
        );
        assert!(
            nc.contains(expect_n100),
            "[{ctrl}] missing '{expect_n100}':\n{nc}"
        );
        assert!(
            nc.contains("N200 "),
            "[{ctrl}] expected N200 block on 2nd tool:\n{nc}"
        );
        assert!(
            nc.contains(expect_clamp),
            "[{ctrl}] missing spindle clamp '{expect_clamp}':\n{nc}"
        );
        assert!(nc.contains("M01"), "[{ctrl}] missing M01:\n{nc}");
        assert!(
            nc.contains("PROVE CHECK: APPROACH TO"),
            "[{ctrl}] missing PROVE CHECK approach comment:\n{nc}"
        );

        let gv = verify_compiled_gcode(
            &exp,
            &plan,
            &CompiledGcode::Single(nc.clone()),
            ctrl,
            None,
            SimResolution::Standard,
        );
        assert!(
            gv.ok,
            "[{ctrl}] prove_mode failed gcode_verify: {:#?}\n{nc}",
            gv.issues
        );

        // safe_restart alone should NOT emit prove banner or PROVE CHECK comments
        let sr_opts = LathePostOptions {
            safe_restart: true,
            prove_mode: false,
            ..Default::default()
        };
        let (sr_nc, _) =
            post_lathe_with_options(&plan, ctrl, None, 5001, &sr_opts).expect("safe_restart post");
        assert!(sr_nc.contains(expect_n100));
        assert!(sr_nc.contains("M01"));
        assert!(!sr_nc.contains("FIRST-ARTICLE PROVING MODE"));
        assert!(!sr_nc.contains("PROVE CHECK:"));
    }

    // Also test split_setups (`post_lathe_setups`) with prove_mode on Syntec
    let prove_opts = LathePostOptions {
        prove_mode: true,
        split_setups: true,
        ..Default::default()
    };
    let (map, _) = post_lathe_setups(&plan, "syntec_22ta", None, 5001, &prove_opts)
        .expect("post_lathe_setups");
    let s1 = map.get("setup_1").expect("setup_1");
    assert!(s1.contains("FIRST-ARTICLE PROVING MODE"));
    assert!(s1.contains("N100 G18 G21 G40 G80 G97 G99 G54"));
    assert!(s1.contains("M01"));
}
