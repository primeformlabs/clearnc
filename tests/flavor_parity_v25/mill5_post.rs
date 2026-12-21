use clearnc::compiler_mill5::compile_mill5;
use clearnc::expander::expand_program;
use clearnc::gcode_verify::verify_compiled_gcode;
use clearnc::motion::Mill5PostOptions;
use clearnc::optimizer::optimize_program;
use clearnc::post_mill5::{post_mill5, post_mill5_with_options};
use clearnc::{parse, CompiledGcode, SimResolution, ValidationReport};

fn manifold_5axis_src() -> String {
    std::fs::read_to_string("examples/manifold_5sided_mill5.cnc")
        .expect("read manifold_5sided_mill5.cnc")
}

#[test]
fn mill5_default_post_is_byte_identical_across_dialects() {
    let src = manifold_5axis_src();
    let prog = parse(&src).expect("parse");
    let mut val = ValidationReport::default();
    let exp = expand_program(&prog, &mut val);
    let (opt, _) = optimize_program(&exp, Some(true));
    let plan = compile_mill5(&opt);

    for ctrl in [
        "fanuc_5axis",
        "mitsubishi_m80_5axis",
        "haas_umc750",
        "siemens_840d",
        "okuma_mu5000v",
    ] {
        let (base_map, _) = post_mill5(&plan, ctrl, None, 5001).expect("post_mill5");
        let (opt_map, _) =
            post_mill5_with_options(&plan, ctrl, None, 5001, &Mill5PostOptions::default())
                .expect("post_mill5_with_options");
        assert_eq!(base_map, opt_map, "{ctrl} default output must be byte-identical");
        for nc in base_map.values() {
            assert!(!nc.contains("SAFE RESTART"), "{ctrl} leaked SAFE RESTART");
            assert!(
                !nc.contains("FIRST-ARTICLE PROVING MODE"),
                "{ctrl} leaked prove banner"
            );
            assert!(!nc.contains("PROVE CHECK:"), "{ctrl} leaked prove check");
        }
    }
}

#[test]
fn mill5_safe_restart_and_prove_mode_emit_valid_nc_across_dialects() {
    let src = manifold_5axis_src();
    let prog = parse(&src).expect("parse");
    let mut val = ValidationReport::default();
    let exp = expand_program(&prog, &mut val);
    let (opt, _) = optimize_program(&exp, Some(true));
    let plan = compile_mill5(&opt);

    let cases = [
        ("fanuc_5axis", "N100 G17 G21 G40 G49 G80 G90 G94", "G69", "("),
        (
            "mitsubishi_m80_5axis",
            "N100 G17 G21 G40 G49 G80 G90 G94",
            "G69",
            "(",
        ),
        ("haas_umc750", "N100 G17 G21 G40 G49 G80 G90 G94", "G255", "("),
        ("siemens_840d", "N100 G17 G40 G90 G71 G94", "TRAFOOF", "; "),
        ("okuma_mu5000v", "N100 G17 G40 G80 G90 G94", "G170", "("),
    ];

    for (ctrl, expect_n100, expect_cancel, comment_prefix) in cases {
        let prove_opts = Mill5PostOptions {
            prove_mode: true,
            safe_restart: false,
            ..Default::default()
        };
        let (nc_map, _) =
            post_mill5_with_options(&plan, ctrl, None, 5001, &prove_opts).expect("prove post");
        let s1 = nc_map.get("setup_1").expect("setup_1");

        assert!(
            s1.contains(&format!("{comment_prefix}=== FIRST-ARTICLE PROVING MODE")),
            "[{ctrl}] missing prove banner:\n{s1}"
        );
        assert!(
            s1.contains("SAFE RESTART N100"),
            "[{ctrl}] missing SAFE RESTART N100:\n{s1}"
        );
        assert!(
            s1.contains(expect_n100),
            "[{ctrl}] missing '{expect_n100}':\n{s1}"
        );
        assert!(
            s1.contains(expect_cancel),
            "[{ctrl}] missing cancel '{expect_cancel}':\n{s1}"
        );
        assert!(
            s1.contains("N200 "),
            "[{ctrl}] expected N200 block for 2nd tool:\n{s1}"
        );
        assert!(s1.contains("M01"), "[{ctrl}] missing M01:\n{s1}");
        assert!(
            s1.contains("PROVE CHECK: Z-APPROACH TO"),
            "[{ctrl}] missing PROVE CHECK Z-approach comment:\n{s1}"
        );
        assert!(
            s1.contains("G00 A0. C0.") || s1.contains("G00 B0. C0."),
            "[{ctrl}] missing rotary safe home:\n{s1}"
        );

        let gv = verify_compiled_gcode(
            &exp,
            &plan,
            &CompiledGcode::Setups(nc_map.clone()),
            ctrl,
            None,
            SimResolution::Standard,
        );
        assert!(
            gv.ok,
            "[{ctrl}] prove_mode failed gcode_verify: {:#?}\n{s1}",
            gv.issues
        );

        let sr_opts = Mill5PostOptions {
            safe_restart: true,
            prove_mode: false,
            ..Default::default()
        };
        let (sr_map, _) =
            post_mill5_with_options(&plan, ctrl, None, 5001, &sr_opts).expect("safe_restart post");
        let sr_s1 = sr_map.get("setup_1").expect("setup_1");
        assert!(sr_s1.contains(expect_n100));
        assert!(sr_s1.contains("M01"));
        assert!(!sr_s1.contains("FIRST-ARTICLE PROVING MODE"));
        assert!(!sr_s1.contains("PROVE CHECK:"));
    }
}
