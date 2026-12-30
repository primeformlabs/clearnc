//! `force_kn:` / `clamp_force_kn:` reach the simulation JSON, and a split finish pass never
//! swings its tangential lead into stock that a clamp kept from being roughed.
use clearnc::compile_program_full;
use serde_json::Value;

const BEDPLATE: &str = include_str!("../examples/mocha01_bedplate_multistage_mill3.cnc");

fn compile(src: &str) -> Value {
    serde_json::to_value(compile_program_full(src, None, None, None, None, None)).unwrap()
}

#[test]
fn clamp_force_comes_from_the_clamp_or_the_workholding() {
    let src = BEDPLATE.replacen("    stages: [", "    clamp_force_kn: 17.8\n    stages: [", 1);
    let src = src.replacen("name: \"op1_edge\",", "name: \"op1_edge\", force_kn: 12,", 1);
    assert!(src.contains("force_kn: 12"), "example clamp text changed");
    let out = compile(&src);
    let mill = &out["simulation"]["setups"][0]["mill"];
    assert_eq!(mill["clamp_force_kn"], 17.8);
    let clamps = mill["clamps"].as_array().unwrap();
    assert!(!clamps.is_empty());
    for c in clamps {
        let name = c["name"].as_str().unwrap();
        if c["is_stud"] == true {
            assert!(c["force_kn"].is_null(), "{name}: a stud is not a clamp");
        } else if name.starts_with("op1_edge") {
            assert_eq!(c["force_kn"], 12.0, "{name}");
        } else {
            assert_eq!(c["force_kn"], 17.8, "{name}");
        }
    }
}

#[test]
fn no_clamp_force_leaves_the_field_out() {
    let out = compile(BEDPLATE);
    let mill = &out["simulation"]["setups"][0]["mill"];
    assert!(mill.get("clamp_force_kn").is_none());
    assert!(mill["clamps"][0].get("force_kn").is_none());
}

#[test]
fn negative_clamp_force_is_rejected() {
    let src = BEDPLATE.replacen("    stages: [", "    clamp_force_kn: -3\n    stages: [", 1);
    let out = compile(&src);
    let text = out["validation"]["diagnostics"].to_string();
    assert!(text.contains("clamp_force_kn"), "{text}");
}

#[test]
fn split_finish_pass_enters_straight_at_a_wall_end_hidden_by_a_clamp() {
    let line = 1 + BEDPLATE
        .lines()
        .position(|l| l.contains("profile_outside") && l.contains("step_down: 11.5mm"))
        .expect("finish pass");
    let out = compile(BEDPLATE);
    let segs = out["simulation"]["setups"][0]["segments"].as_array().unwrap();
    let leads = |stage: &str| {
        segs.iter()
            .filter(|s| {
                s["source_line"] == line
                    && s["kind"] == "arc_ccw"
                    && s["step_title"].as_str().is_some_and(|t| t.starts_with(stage))
            })
            .count()
    };
    let cuts = |stage: &str| {
        segs.iter()
            .filter(|s| {
                s["source_line"] == line
                    && s["step_title"].as_str().is_some_and(|t| t.starts_with(stage))
            })
            .count()
    };
    assert!(cuts("[1A") > 0 && cuts("[1B") > 0);
    // Stage 1A stops at the end clamps, where the next stock is still full depth.
    assert_eq!(leads("[1A"), 0);
    // Stage 1B starts on wall that 1A already cut, so it keeps the tangential blend.
    assert!(leads("[1B") > 0);
}

const SWAP: &str = include_str!("../examples/clamp_swap_plate_mill3.cnc");

#[test]
fn clamp_swap_without_new_clamps_is_reported() {
    let kinds = |src: &str| compile(src)["validation"]["diagnostics"].to_string();
    assert!(!kinds(SWAP).contains("gives no new clamp positions"));
    let start = SWAP.find("      install_clamps: [").expect("example installs clamps");
    let end = start + SWAP[start..].find("      ]\n").unwrap() + "      ]\n".len();
    let without = format!("{}{}", &SWAP[..start], &SWAP[end..]);
    assert!(kinds(&without).contains("gives no new clamp positions"));
}
