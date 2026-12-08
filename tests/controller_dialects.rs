//! Controller dialects that were handed Fanuc-only code, and the CLI ignoring `--controller`.

use clearnc::{compile_program_full, compile_program_with_pickup_mode, CompileResult, CompiledGcode};

const CURVED_ARM: &str = include_str!("../examples/curved_arm_two_hole_g68_mill3.cnc");
const MANIFOLD_5AX: &str = include_str!("../examples/manifold_5sided_mill5.cnc");

fn nc(res: &CompileResult) -> String {
    match res.gcode.as_ref().expect("gcode emitted") {
        CompiledGcode::Single(s) => s.clone(),
        CompiledGcode::Setups(m) => m.values().cloned().collect::<Vec<_>>().join("\n"),
    }
}

fn has_code(res: &CompileResult, code: &str) -> bool {
    res.validation.diagnostics.iter().any(|d| d.code == code)
}

/// The program text of a line, without its `;` or `(...)` comment.
fn code_part(line: &str) -> &str {
    let end = line.find([';', '(']).unwrap_or(line.len());
    &line[..end]
}

#[test]
fn probe_and_guided_pickups_post_no_fanuc_macros_on_siemens_or_okuma() {
    for ctrl in ["siemens_828d_mill", "okuma_genos_m560v"] {
        for mode in ["probe", "guided_macro"] {
            let res = compile_program_with_pickup_mode(CURVED_ARM, Some(ctrl), None, None, Some(false), Some("standard"), None, Some(mode));
            assert!(res.ok, "{ctrl} {mode}: {}", res.validation.format_human());
            assert!(has_code(&res, "CNC-GC07"), "{ctrl} {mode}: no fallback warning");
            let g = nc(&res);
            for l in g.lines() {
                let c = code_part(l);
                assert!(!c.contains('#') && !c.contains("G65") && !c.contains("G10 L2"), "{ctrl} {mode}: Fanuc macro line `{l}`");
            }
        }
    }
    // Fanuc-macro controls keep the guided macro.
    let res = compile_program_with_pickup_mode(CURVED_ARM, Some("fanuc_mill"), None, None, Some(false), Some("standard"), None, Some("guided_macro"));
    assert!(res.ok && !has_code(&res, "CNC-GC07"), "{}", res.validation.format_human());
    assert!(nc(&res).contains("G10 L2"));
}

/// 30 mm pocket on a 100 mm block with `g52_shift: (10mm, 5mm, 0mm)`.
const DATUM_SHIFT: &str = r#"clearnc v1
program "T" {
  flavor: mill_3axis
  units: metric
  material: "6061-T6"
}
stock { form: block, size: (100mm, 100mm, 30mm) }
tools {
  tool em10 { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 26mm, reach: 35mm, center_cutting: true }
}
contour pk { rect center: (0mm, 0mm), size: (30mm, 30mm), corner_rad: 6mm }
setup "Op 1" (axis: +Z) {
  workholding { type: vise, grip_z: 8mm, jaw_top_z: -22mm }
  datum { x_zero: stock_center, y_zero: stock_center, z_zero: finished_top_face, g52_shift: (10mm, 5mm, 0mm) }
  safety { clearance_z: 30mm, retract_z: 5mm, max_spindle: 10000 rpm, cut_direction: climb }
  step "pocket" {
    pocket { tool: em10, boundary: pk, z_top: 0mm, z_bottom: -3mm, step_down: 1.5mm, step_over: 40%, speed: 8000 rpm, feed: 1000 mm/min }
  }
}
"#;

#[test]
fn datum_shift_posts_trans_on_siemens_and_is_refused_on_okuma() {
    let res = compile_program_full(DATUM_SHIFT, Some("siemens_828d_mill"), None, None, Some(false), Some("standard"));
    assert!(res.ok, "{}", res.validation.format_human());
    let g = nc(&res);
    assert!(g.contains("TRANS X10. Y5. Z0."), "{g}");
    assert!(g.lines().any(|l| code_part(l).trim() == "TRANS"), "shift never cancelled:\n{g}");

    let res = compile_program_full(DATUM_SHIFT, Some("okuma_genos_m560v"), None, None, Some(false), Some("standard"));
    assert!(!res.ok && has_code(&res, "CNC-GC07"), "{}", res.validation.format_human());
}

#[test]
fn ac_trunnion_rotary_home_has_no_b_word() {
    for ctrl in ["fanuc_5axis", "mitsubishi_m80_5axis", "makino_d500_fanuc"] {
        let res = compile_program_full(MANIFOLD_5AX, Some(ctrl), None, None, Some(false), Some("standard"));
        assert!(res.ok, "{ctrl}: {}", res.validation.format_human());
        let g = nc(&res);
        assert!(g.contains("G00 A0. C0."), "{ctrl}");
        assert!(!g.lines().any(|l| code_part(l).contains(" B0.")), "{ctrl} posts a B word on an A/C trunnion");
    }
}

#[test]
fn cli_validate_honours_controller() {
    let path = std::path::Path::new(env!("CARGO_TARGET_TMPDIR")).join("controller_dialects_shift.cnc");
    std::fs::write(&path, DATUM_SHIFT).unwrap();
    let run = |extra: &[&str]| {
        std::process::Command::new(env!("CARGO_BIN_EXE_clearnc"))
            .arg("validate")
            .arg(&path)
            .args(extra)
            .output()
            .unwrap()
    };
    assert!(run(&[]).status.success());
    let out = run(&["--controller", "okuma_genos_m560v"]);
    assert!(!out.status.success());
    assert!(String::from_utf8_lossy(&out.stdout).contains("CNC-GC07"));
}
