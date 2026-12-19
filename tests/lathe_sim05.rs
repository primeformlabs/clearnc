use clearnc::compiler_lathe::compile_lathe;
use clearnc::expander::expand_program;
use clearnc::simulate::simulate_program;
use clearnc::{parse, ValidationReport};

fn expand(src: &str) -> clearnc::expander::ExpandedProgram {
    let ast = parse(src).expect("parse lathe source");
    let mut val = ValidationReport::default();
    let exp = expand_program(&ast, &mut val);
    assert!(val.ok(), "source expanded with errors: {}", val.format_human());
    exp
}

#[test]
fn lathe_unplanned_radial_take_emits_sim05_warning() {
    let src = include_str!("../examples/drive_shaft_lathe.cnc");
    // The same program planned for 45mm stock, but actually run on a 60mm bar: every roughing
    // pass now takes far more radial material than the planned 2mm `doc`.
    let src_big = src.replacen("bar_dia        = 45mm", "bar_dia        = 60mm", 1);
    assert_ne!(src, src_big, "failed to substitute bar_dia in example");

    let expanded = expand(src);
    let expanded_big = expand(&src_big);
    let plan = compile_lathe(&expanded);

    let nominal = simulate_program(&expanded, &plan);
    assert!(
        nominal
            .all_warnings()
            .iter()
            .all(|warning| warning.code != "CNC-SIM05"),
        "clean drive-shaft run emitted unexpected CNC-SIM05: {:#?}",
        nominal.all_warnings()
    );

    let oversized = simulate_program(&expanded_big, &plan);
    let spike = oversized
        .all_warnings()
        .into_iter()
        .find(|warning| {
            warning.code == "CNC-SIM05" && warning.kind == "unplanned_engagement_spike"
        });
    let spike = spike.expect("expected CNC-SIM05 after running a 45mm plan on 60mm stock");
    assert!(
        spike.message.contains("planned 2.00mm"),
        "warning should name the planned depth of cut: {}",
        spike.message
    );

    let mut report = ValidationReport::default();
    oversized.append_diagnostics(&mut report);
    assert!(
        report.diagnostics.iter().any(|diagnostic| {
            diagnostic.code == "CNC-SIM05"
                && diagnostic.rule == "sim_unplanned_engagement_spike"
        }),
        "append_diagnostics did not emit the lathe CNC-SIM05 warning: {:#?}",
        report.diagnostics
    );
}
