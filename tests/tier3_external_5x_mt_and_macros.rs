//! Tier 3 integration tests for:
//! 1. Siemens 840D structured macros (`R0..R99`, `R[expr]`, `IF/ELSE/ENDIF`, `WHILE/ENDWHILE`,
//!    `REPEAT/UNTIL`, `GOTOF/GOTOB`, `X=R1` expressions).
//! 2. Okuma OSP macros (`V1..V32`/`VC1..VC32`, `IF [cond] N<seq>`, `CALL O<subname> ...` / `RTS`).
//! 3. Bounded-loop fuel guards on runaway Siemens & Okuma loops.
//! 4. Standalone `verify_external_nc` for `mill_5axis` and `mill_turn` flavors.

use clearnc::gcode_verify::{
    emulate_program, verify_external_nc, ControlEmuOptions, ExternalNcVerifyRequest,
};
use clearnc::machines::ControllerDialect;
use serde_json::{json, Value};

#[test]
fn siemens_r_params_while_if_else_repeat_until_and_goto() {
    let nc = r#"%_N_SIEMENS_MACRO_MPF
G90 G71 G17
R1 = 1
R2 = 0
WHILE R1 <= 5
  R2 = R2 + R1
  R1 = R1 + 1
ENDWHILE
R[2 + 1] = 10.5
IF R2 == 15
  R4 = 100
ELSE
  R4 = -999
ENDIF
IF R2 <> 15
  R5 = -999
ELSE
  R5 = 42
ENDIF
R6 = 0
REPEAT
  R6 = R6 + 1
UNTIL R6 >= 3
G00 X=R3 Y=R6*2 Z=25
G01 Z=-R6*2 F=400
IF R5 == 42 GOTOF SKIP_ALARM
R9 = 999
SKIP_ALARM:
R10 = 77
M30
"#;
    let opts = ControlEmuOptions {
        dialect: ControllerDialect::Siemens840d,
        ..Default::default()
    };
    let res = emulate_program(nc, &opts);
    assert!(res.ok, "unexpected Siemens emu issues: {:#?}", res.issues);
    assert!((res.r_vars[&2] - 15.0).abs() < 1e-6, "R2={:?}", res.r_vars.get(&2));
    assert!((res.r_vars[&3] - 10.5).abs() < 1e-6, "R3={:?}", res.r_vars.get(&3));
    assert!((res.r_vars[&4] - 100.0).abs() < 1e-6, "R4={:?}", res.r_vars.get(&4));
    assert!((res.r_vars[&5] - 42.0).abs() < 1e-6, "R5={:?}", res.r_vars.get(&5));
    assert!((res.r_vars[&6] - 3.0).abs() < 1e-6, "R6={:?}", res.r_vars.get(&6));
    assert!(!res.r_vars.contains_key(&9), "GOTOF should skip R9=999");
    assert!((res.r_vars[&10] - 77.0).abs() < 1e-6, "R10={:?}", res.r_vars.get(&10));

    let g1 = res
        .blocks
        .iter()
        .find(|b| b.parsed.has_g(1))
        .expect("G01 block");
    assert!(
        (g1.parsed.z.unwrap_or(0.0) - (-6.0)).abs() < 1e-3,
        "expected Z=-6.0, got {:?}",
        g1.parsed.z
    );
    let g0 = res
        .blocks
        .iter()
        .find(|b| b.parsed.has_g(0) && b.parsed.x.is_some())
        .expect("G00 block");
    assert!((g0.parsed.x.unwrap_or(0.0) - 10.5).abs() < 1e-3);
    assert!((g0.parsed.y.unwrap_or(0.0) - 6.0).abs() < 1e-3);
}

#[test]
fn okuma_v_vars_if_n_and_call_sub_rts() {
    let nc = r#"$OKUMA_DEMO.MIN%
G90 G21 G17
V1 = 20.0
VC2 = 5.0
IF [V1 GT 10.0] N100
V9 = 999
N100
CALL O100 PX=12.5 PY=7.5
M02

O100
V3 = V1 + VC2
G00 X=PX Y=PY Z=25.
G01 Z=VC2-10. F400.
G00 Z=25.
RTS
"#;
    let opts = ControlEmuOptions {
        dialect: ControllerDialect::OkumaOsp,
        ..Default::default()
    };
    let res = emulate_program(nc, &opts);
    assert!(res.ok, "unexpected Okuma emu issues: {:#?}", res.issues);
    assert!(!res.v_vars.contains_key(&9), "IF [V1 GT 10] N100 should skip V9");
    assert!((res.v_vars[&3] - 25.0).abs() < 1e-6, "V3={:?}", res.v_vars.get(&3));

    let g1 = res
        .blocks
        .iter()
        .find(|b| b.parsed.has_g(1))
        .expect("G01 block inside O100");
    assert!((g1.parsed.z.unwrap_or(0.0) - (-5.0)).abs() < 1e-3);
    let g0 = res
        .blocks
        .iter()
        .find(|b| b.parsed.has_g(0) && b.parsed.x.is_some())
        .expect("G00 block inside O100");
    assert!((g0.parsed.x.unwrap_or(0.0) - 12.5).abs() < 1e-3);
    assert!((g0.parsed.y.unwrap_or(0.0) - 7.5).abs() < 1e-3);
}

#[test]
fn bounded_loop_guard_catches_infinite_siemens_and_okuma_loops() {
    let siemens_inf = r#"%_N_INF_MPF
R1 = 1
WHILE R1 > 0
  R1 = R1 + 1
ENDWHILE
M30
"#;
    let s_res = emulate_program(
        siemens_inf,
        &ControlEmuOptions {
            dialect: ControllerDialect::Siemens840d,
            max_steps: 150,
            ..Default::default()
        },
    );
    assert!(!s_res.ok);
    assert!(
        s_res.issues.iter().any(|i| i.rule == "macro_runaway_loop"),
        "expected macro_runaway_loop for Siemens, got: {:#?}",
        s_res.issues
    );

    let okuma_inf = r#"$INF.MIN%
V1 = 1
N10
V1 = V1 + 1
IF [V1 GT 0] N10
M02
"#;
    let o_res = emulate_program(
        okuma_inf,
        &ControlEmuOptions {
            dialect: ControllerDialect::OkumaOsp,
            max_steps: 150,
            ..Default::default()
        },
    );
    assert!(!o_res.ok);
    assert!(
        o_res.issues.iter().any(|i| i.rule == "macro_runaway_loop"),
        "expected macro_runaway_loop for Okuma, got: {:#?}",
        o_res.issues
    );
}

fn mill5_req(gcode: &str, controller: &str) -> ExternalNcVerifyRequest {
    let payload: Value = json!({
        "gcode": gcode,
        "controller": controller,
        "flavor": "mill_5axis",
        "stock": {
            "form": "block",
            "size": [100.0, 80.0, 40.0]
        },
        "tools": [
            {
                "t": 1,
                "h": 1,
                "d": 1,
                "tool_type": "flat_end_mill",
                "dia_mm": 10.0,
                "flute_len_mm": 25.0,
                "reach_mm": 40.0,
                "center_cutting": true
            }
        ]
    });
    serde_json::from_value(payload).expect("valid mill5 request")
}

#[test]
fn external_mill5_clean_g682_passes_and_defects_fail() {
    let clean = r#"O5001
G90 G21 G17 G40 G49 G80
T01 M06
S6000 M03
G00 G43 H01 Z140.
G91 G28 Z0.
G90
G00 A0. C0.
G68.2 X0. Y0. Z0. I0. J0. K0.
G53.1
G00 X0. Y0. Z30.
G01 Z-2. F400.
G01 X20. F800.
G00 Z30.
G69
G00 Z140.
M05
G91 G28 Z0.
G90
M30
"#;
    let rep = verify_external_nc(&mill5_req(clean, "fanuc_5axis"));
    assert_eq!(rep.flavor, "mill_5axis");
    assert!(rep.ok, "clean 5x failed: {:#?}", rep.issues);
    assert!(rep.replayed_moves > 0);
    assert!(rep.gcode_simulation.is_some());

    // Rotary travel limit violation (A150 exceeds -120..120 deg)
    let rot_bad = clean.replace("G00 A0. C0.", "G00 A150. C0.");
    let rep_rot = verify_external_nc(&mill5_req(&rot_bad, "fanuc_5axis"));
    assert!(!rep_rot.ok, "expected rotary limit failure");
    assert!(
        rep_rot
            .issues
            .iter()
            .any(|i| i.code == "CNC-GC03" && i.rule == "gcode_rotary_limit"),
        "expected CNC-GC03 rotary limit error, got: {:#?}",
        rep_rot.issues
    );

    // Rapid plunge straight into solid stock (CNC-GC05)
    let crash = clean.replace("G01 Z-2. F400.", "G00 Z-10.");
    let rep_crash = verify_external_nc(&mill5_req(&crash, "fanuc_5axis"));
    assert!(!rep_crash.ok, "expected rapid-into-stock crash");
    assert!(
        rep_crash.sim_collisions_total > 0
            || rep_crash.issues.iter().any(|i| i.code == "CNC-GC05"),
        "expected CNC-GC05 collision, got: {:#?}",
        rep_crash.issues
    );
}

#[test]
fn external_millturn_clean_passes_and_g96_in_mill_mode_fails() {
    let clean = r#"O6001
G21 G40 G99
G50 S3000
G00 X130. Z50.
T0101
G96 S180 M03
G00 X54. Z2.
G01 X-1. F0.2
G00 X130. Z50.
M05
M200
M203 S3000
G94
G00 X60. Z10. C0.
G01 X40. F400.
G00 X130. Z50.
M205
M202
G91 G28 X0. Z0.
G90
M30
"#;
    let payload: Value = json!({
        "gcode": clean,
        "controller": "mazak_integrex_i200st",
        "flavor": "mill_turn",
        "stock": {
            "form": "round_bar",
            "dia_mm": 50.0,
            "stick_out_mm": 80.0
        },
        "fixtures": {
            "jaw_face_z_mm": -70.0,
            "grip_len_mm": 25.0
        },
        "tools": [
            {
                "t": 101,
                "name": "od_rough",
                "tool_type": "od_turn",
                "dia_mm": 12.0,
                "nose_rad_mm": 0.8,
                "hand": "right"
            }
        ]
    });
    let req: ExternalNcVerifyRequest = serde_json::from_value(payload).expect("valid millturn req");
    let rep = verify_external_nc(&req);
    assert_eq!(rep.flavor, "mill_turn");
    assert!(rep.ok, "clean mill_turn failed: {:#?}", rep.issues);
    assert!(rep.replayed_moves > 0);
    assert!(rep.gcode_simulation.is_some());

    // Inject G96 CSS while in live-tool milling mode (M200) -> CNC-GC02
    let bad_nc = clean.replace("M203 S3000\n", "M203 S3000\nG96 S180\n");
    let mut bad_req = req;
    bad_req.gcode = bad_nc;
    let rep_bad = verify_external_nc(&bad_req);
    assert!(!rep_bad.ok, "expected G96-in-mill-mode failure");
    assert!(
        rep_bad
            .issues
            .iter()
            .any(|i| i.code == "CNC-GC02" && i.rule == "gcode_g96_in_mill_mode"),
        "expected gcode_g96_in_mill_mode, got: {:#?}",
        rep_bad.issues
    );
}
