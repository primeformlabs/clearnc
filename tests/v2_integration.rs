//! Comprehensive integration tests for ClearNC v2 capabilities required by D2O.

use std::collections::HashMap;

use clearnc::builder::{expr, transform, ProgramBuilder, RawMove};
use clearnc::{
    compile_ast, compile_program, compile_program_with_config, format_program, parse,
    validate_source, CompileOptions, CompiledGcode, LathePostOptions, Mill3PostOptions, PolyVertex,
    ThreadCycleMode, ToolSlot, ToolingMap,
};

#[test]
fn arbitrary_polygon_and_bulge_pocket_with_polygon_island_and_polygonal_clamp() {
    // Concave L-shaped polygon pocket with an arc-bulge corner, polygonal triangular island,
    // and polygonal strap-clamp keep-out!
    let src = r#"clearnc v1
program "Polygon_Pocket_Test" {
  flavor:   mill_3axis
  units:    metric
  material: "6061-T6" (95 HB)
  author:   auto_cam
}
stock {
  form:      polygon
  points:    [(-80mm, -60mm), (80mm, -60mm), (80mm, 60mm), (-80mm, 60mm)]
  thickness: 25mm
}
tools {
  tool em8   { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 35mm, center_cutting: true }
  tool d5    { type: twist_drill, dia: 5mm, max_depth: 30mm }
}
contour l_pocket {
  polygon points: [
    (-50mm, -40mm),
    (50mm, -40mm, 0.25),
    (50mm, 10mm),
    (5mm, 10mm),
    (5mm, 40mm),
    (-50mm, 40mm)
  ]
}
contour tri_island {
  polygon points: [(-30mm, -20mm), (-10mm, -20mm), (-20mm, 0mm)]
}
setup "Op1 - L-Pocket" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [
      clamp(name: "corner_strap", polygon: [(40mm, 25mm), (78mm, 25mm), (78mm, 58mm), (40mm, 58mm)], z_top: 16mm)
    ]
  }
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Clear L-shaped pocket around triangular island" {
    pocket {
      tool:      em8
      boundary:  l_pocket
      islands:   [tri_island]
      z_top:     0mm
      z_bottom:  -8mm
      step_down: 4mm
      step_over: 50%
      speed:     9000 rpm
      feed:      1400 mm/min
      coolant:   flood
    }
  }
  step "Drill safe hole clear of polygonal clamp" {
    drill {
      tool:    d5
      at:      [(-65mm, 0mm)]
      z_top:   0mm
      depth:   10mm
      speed:   4500 rpm
      feed:    400 mm/min
      coolant: flood
    }
  }
}
"#;

    let res = compile_program(src, Some("mitsubishi_m80"), None, Some(2001));
    assert!(res.ok, "Polygon pocket failed:\n{}", res.validation.format_human());
    let sim = res.simulation.expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "Unexpected collisions: {:?}", sim.collisions);
    let mill = sim.setups[0].mill.as_ref().unwrap();
    assert_eq!(mill.clamps.len(), 1);
    assert!(mill.clamps[0].polygon.is_some());

    // Now verify that drilling INSIDE the polygonal clamp triggers CNC-M06!
    let bad_src = src.replace("(-65mm, 0mm)", "(60mm, 40mm)");
    let (rep, _) = validate_source(&bad_src);
    assert!(!rep.ok());
    assert!(rep.diagnostics.iter().any(|d| d.code == "CNC-M06"));
}

#[test]
fn path_style_contour_with_rad_arc_compiles_cleanly() {
    let src = r#"clearnc v1
program "ArcPathContour" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (120mm, 100mm, 20mm) }
tools { tool em6 { type: flat_end_mill, dia: 6mm, flutes: 3, flute_len: 18mm, reach: 30mm, center_cutting: true } }
contour stadium {
  start (-25mm, -15mm)
  line to (25mm, -15mm)
  arc to (25mm, 15mm), rad 15mm ccw
  line to (-25mm, 15mm)
  arc to (-25mm, -15mm), rad 15mm ccw
}
setup "S1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Mill stadium pocket" {
    pocket { tool: em6, boundary: stadium, z_top: 0mm, z_bottom: -6mm, step_down: 3mm, speed: 8000 rpm, feed: 1200 mm/min, coolant: flood }
  }
}
"#;
    let res = compile_program(src, Some("mitsubishi_m80"), None, None);
    assert!(res.ok, "{}", res.validation.format_human());
    assert!(res.simulation.unwrap().ok);
}

#[test]
fn sampled_surface_3d_ball_passthrough_validates_simulates_and_maps_sourcemap() {
    let src = r#"clearnc v1
program "Dish_3D_Ball" { flavor: mill_3axis, units: metric, material: "6061-T6", author: auto_cam }
stock { form: block, size: (100mm, 80mm, 25mm) }
tools {
  tool em10  { type: flat_end_mill, dia: 10mm, flutes: 3, flute_len: 25mm, reach: 40mm, center_cutting: true }
  tool ball6 { type: ball_end_mill, dia: 6mm, flutes: 2, flute_len: 18mm, reach: 35mm, center_cutting: true }
}
contour dish_bound { rect center: (0mm, 0mm), size: (50mm, 40mm), corner_rad: 6mm }
setup "Op1 - 3D Dish" (axis: +Z) {
  workholding {
    type: strap_clamps
    keep_out: [clamp(name: "left_c", center: (-42mm, 0mm), size: (14mm, 40mm), z_top: 15mm)]
  }
  datum { x_zero: center, y_zero: center, z_zero: top }
  safety { retract_z: 30mm, clearance_z: 2mm, cut_direction: climb }
  step "Rough pocket" {
    pocket { tool: em10, boundary: dish_bound, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, leave_floor: 0.5mm, speed: 8000 rpm, feed: 1500 mm/min, coolant: flood }
  }
  step "3D Ball Surface Finish" {
    sampled_surface {
      tool:      ball6
      boundary:  dish_bound
      z_top:     0mm
      z_bottom:  -6mm
      retract_z: 30mm
      speed:     12000 rpm
      feed:      1200 mm/min
      coolant:   flood
      moves: [
        rapid(x: -18mm, y: -12mm, z: 25mm),
        rapid(x: -18mm, y: -12mm, z: 2mm),
        line(x: -18mm, y: -12mm, z: -3.5mm, feed: 500 mm/min),
        line(x: 0mm, y: -12mm, z: -5.8mm, feed: 1200 mm/min),
        line(x: 18mm, y: -12mm, z: -3.5mm),
        arc_ccw(x: 18mm, y: -8mm, z: -3.5mm, i: 0mm, j: 2mm),
        line(x: 0mm, y: -8mm, z: -6.0mm),
        line(x: -18mm, y: -8mm, z: -3.5mm),
        dwell(seconds: 0.25),
        rapid(z: 30mm)
      ]
    }
  }
}
"#;
    let res = compile_program(src, Some("mitsubishi_m80"), None, Some(3001));
    assert!(res.ok, "{}", res.validation.format_human());
    let sim = res.simulation.expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);

    let Some(CompiledGcode::Setups(map)) = res.gcode else { panic!("expected setups") };
    let nc = &map["setup_1"];
    assert!(nc.contains("X0. Z-5.8 F1200.") || nc.contains("X0. Y-12. Z-5.8 F1200."), "missing 3D ball pass:\n{nc}");
    assert!(
        (nc.contains("G03 Y-8. I0. J2.") || nc.contains("G03 X18. Y-8.")) && nc.contains("I0. J2."),
        "missing 3D arc:\n{nc}"
    );
    assert!(nc.contains("G04 X0.25"));

    // SourceMap tracks the 3D Ball Surface Finish step!
    let smap = res.source_map.unwrap();
    let ball_ln = nc.lines().position(|l| l.contains("Z-5.8")).unwrap() + 1;
    let trace = smap.step_for_gcode_line(ball_ln).expect("traced line");
    assert_eq!(trace.step_title, "3D Ball Surface Finish");

    // Verify clamp collision inside sampled_surface is caught statically (CNC-M06)!
    let crash_src = src.replace("x: -18mm, y: -12mm, z: -3.5mm", "x: -42mm, y: 0mm, z: -3.5mm");
    let (rep, _) = validate_source(&crash_src);
    assert!(!rep.ok());
    assert!(rep.diagnostics.iter().any(|d| d.code == "CNC-M06"));
}

#[test]
fn ast_builder_pretty_printer_roundtrip_compile_and_simulate() {
    let mut b = ProgramBuilder::new("Builder_Bracket", "mill_3axis", "6061-T6");
    b.hardness_hb(95.0)
        .author("auto_cam")
        .stock_block(120.0, 90.0, 22.0)
        .tool("em10", "flat_end_mill", |t| {
            t.dia(10.0).flutes(3).flute_len(25.0).reach(40.0).center_cutting(true);
        })
        .tool("ball6", "ball_end_mill", |t| {
            t.dia(6.0).flutes(2).flute_len(18.0).reach(35.0).center_cutting(true);
        })
        .tool("d5", "twist_drill", |t| {
            t.dia(5.0).max_depth(30.0);
        })
        .contour_polyline(
            "oct_pocket",
            &[
                PolyVertex::new(-30.0, -20.0),
                PolyVertex::with_bulge(30.0, -20.0, 0.2),
                PolyVertex::new(30.0, 20.0),
                PolyVertex::new(-30.0, 20.0),
            ],
            false,
        )
        .setup("Op 1 - Vise", Some("+Z"), |s| {
            s.workholding_vise(-20.0, None)
                .datum_mill("stock_center", "stock_center", "finished_top_face")
                .datum_work_offset("G55")
                .datum_g52_shift(12.5, -4.0, 0.0)
                .datum_instructions(&[
                    "G55 ZERO AT FIXED JAW LEFT STOP",
                    "Z0 ON RAW STOCK TOP FACE",
                ])
                .safety_mill(30.0, 2.0, "climb")
                .step("Mill polygon pocket", None, |st| {
                    st.op("pocket", |op| {
                        op.tool("em10")
                            .boundary("oct_pocket")
                            .z_top(0.0)
                            .z_bottom(-6.0)
                            .step_down(3.0)
                            .step_over_pct(50.0)
                            .speed_rpm(8000.0)
                            .feed_mm_min(1400.0)
                            .coolant("flood");
                    });
                })
                .step("Drill symmetric holes", None, |st| {
                    st.apply(vec![transform::mirror_x()], |inner| {
                        inner.op("drill", |op| {
                            op.tool("d5")
                                .at_points(&[(45.0, 0.0)])
                                .z_top(0.0)
                                .depth(12.0)
                                .speed_rpm(4500.0)
                                .feed_mm_min(450.0)
                                .coolant("flood");
                        });
                    });
                })
                .step("Sampled 3D sweep", None, |st| {
                    st.sampled_surface(
                        "ball6",
                        &[
                            RawMove::Rapid { x: Some(-10.0), y: Some(0.0), z: Some(25.0) },
                            RawMove::Rapid { x: Some(-10.0), y: Some(0.0), z: Some(2.0) },
                            RawMove::Linear { x: Some(-10.0), y: Some(0.0), z: Some(-7.0), feed: Some(500.0) },
                            RawMove::Linear { x: Some(10.0), y: Some(0.0), z: Some(-7.5), feed: Some(1000.0) },
                            RawMove::Dwell { seconds: 0.5 },
                            RawMove::Rapid { x: None, y: None, z: Some(30.0) },
                        ],
                        |op| {
                            op.z_top(0.0)
                                .z_bottom(-8.0)
                                .speed_rpm(10000.0)
                                .feed_mm_min(1000.0)
                                .coolant("flood");
                        },
                    );
                });
        });

    let ast = b.build();
    let pretty_src = format_program(&ast);

    // Roundtrip: parse the pretty-printed source cleanly!
    let reparsed = parse(&pretty_src).expect("pretty-printed source must parse cleanly");
    assert_eq!(reparsed.name, "Builder_Bracket");
    assert_eq!(reparsed.setups.len(), 1);

    // Compile both direct AST and reparsed text with identical options!
    let mut tmap: ToolingMap = HashMap::new();
    tmap.insert("em10".into(), ToolSlot::new(3, Some(13), Some(23)));
    tmap.insert("d5".into(), ToolSlot::new(7, Some(17), None));
    tmap.insert("ball6".into(), ToolSlot::simple(9));

    let opts = CompileOptions {
        controller: Some("mitsubishi_m80".into()),
        tooling_map: Some(tmap),
        program_number: Some(4001),
        optimize_tool_changes: Some(true),
        resolution: Some("standard".into()),
        mill3_post: Mill3PostOptions {
            prestage_next_tool: true,
            ..Default::default()
        },
        lathe_post: LathePostOptions::default(),
        ..Default::default()
    };

    let res_ast = compile_ast(&ast, &opts);
    let res_src = compile_program_with_config(&pretty_src, &opts);
    assert!(res_ast.ok, "{}", res_ast.validation.format_human());
    assert!(res_src.ok, "{}", res_src.validation.format_human());
    assert!(res_ast.simulation.as_ref().unwrap().ok);

    let Some(CompiledGcode::Setups(nc_map)) = res_ast.gcode else { panic!("expected setups") };
    let nc = &nc_map["setup_1"];
    // Active G52 shift + start/end cancel
    assert!(nc.contains("G55\nG52 X12.5 Y-4. Z0."));
    assert_eq!(nc.matches("G52 X0. Y0. Z0.").count(), 2);
    // Decoupled T / H / D (combined G00 G43 H.. Z.. after XY positioning)
    assert!(nc.contains("T03 M06 (EM10 D23)"));
    assert!(nc.contains("G00 G43 H13 Z"));
    assert!(nc.contains("T07 M06 (D5)"));
    assert!(nc.contains("G00 G43 H17 Z"));
    // Next-tool pre-staging immediately after tool change
    assert!(nc.contains("T03 M06 (EM10 D23)\nT07"));
    assert!(nc.contains("T07 M06 (D5)\nT09"));
    // Datum header comments
    assert!(nc.contains("(G55 ZERO AT FIXED JAW LEFT STOP)"));
    // M80 G04 X dwell
    assert!(nc.contains("G04 X0.5"));
}

#[test]
fn mill3_fanuc_dwell_neg_z_arc_flip_and_soft_jaw_subprogram() {
    let mut b = ProgramBuilder::new("Flip_SoftJaw", "mill_3axis", "6061-T6");
    b.stock_block(100.0, 80.0, 20.0)
        .tool("em10", "flat_end_mill", |t| {
            t.dia(10.0).flutes(3).flute_len(25.0).reach(40.0).center_cutting(true);
        })
        .contour_rect("part_outer", 0.0, 0.0, 80.0, 60.0, Some(6.0))
        .setup("Op 2 - Back Side", Some("-Z"), |s| {
            s.workholding_soft_jaws("part_outer", 8.0, Some("em10"))
                .datum_mill("center", "center", "top")
                .safety_mill(25.0, 2.0, "climb")
                .step("Back arc + dwell", None, |st| {
                    st.sampled_surface(
                        "em10",
                        &[
                            RawMove::Rapid { x: Some(-10.0), y: Some(0.0), z: Some(25.0) },
                            RawMove::Rapid { x: Some(-10.0), y: Some(0.0), z: Some(2.0) },
                            RawMove::Linear { x: Some(-10.0), y: Some(0.0), z: Some(-2.0), feed: Some(500.0) },
                            RawMove::ArcCw {
                                x: 10.0,
                                y: 0.0,
                                z: Some(-2.0),
                                i: Some(10.0),
                                j: Some(0.0),
                                r: None,
                                feed: Some(1000.0),
                            },
                            RawMove::Dwell { seconds: 0.75 },
                            RawMove::Rapid { x: None, y: None, z: Some(25.0) },
                        ],
                        |op| {
                            op.z_top(0.0)
                                .z_bottom(-2.0)
                                .speed_rpm(8000.0)
                                .feed_mm_min(1000.0)
                                .coolant("flood");
                        },
                    );
                });
        });

    let opts = CompileOptions {
        controller: Some("fanuc_mill".into()),
        program_number: Some(1500),
        mill3_post: Mill3PostOptions {
            emit_soft_jaw_subprograms: true,
            flip_arcs_on_neg_z: true,
            ..Default::default()
        },
        ..Default::default()
    };
    let res = compile_ast(&b.build(), &opts);
    assert!(res.ok, "{}", res.validation.format_human());
    let Some(CompiledGcode::Setups(map)) = res.gcode else { panic!("expected setups") };

    // Main setup_1 + soft-jaw sub-program setup_1_soft_jaws
    assert!(map.contains_key("setup_1"));
    assert!(map.contains_key("setup_1_soft_jaws"));
    let nc = &map["setup_1"];
    // Fanuc G04 P milliseconds (750 ms)
    assert!(nc.contains("G04 P750"));
    // -Z setup flips ArcCw (G02) -> G03!
    assert!(nc.contains("G03 X10.") && nc.contains("I10. J0."), "missing flipped G03 arc:\n{nc}");
    assert!(!nc.contains("G02 X10."));
    // Soft-jaw cross-ref & valid sub-program
    assert!(nc.contains("(SOFT JAW SUB-PROGRAM: O1600"));
    let sj_nc = &map["setup_1_soft_jaws"];
    assert!(sj_nc.contains("O1600 (SOFT JAW POCKET SETUP 1 - PART_OUTER)"));
    assert!(sj_nc.contains("M30"));
}

#[test]
fn lathe_g76_threading_nose_comp_non_monotonic_profile_and_op1_op2_tailstock() {
    let mut b = ProgramBuilder::new("Production_Shaft_V2", "lathe", "EN8");
    b.hardness_hb(180.0)
        .stock_round_bar(50.0, 110.0, None)
        .tool("od_r", "od_turn", |t| {
            t.insert("VNMG160408")
                .hand("right")
                .nose_rad(0.8)
                .field("approach", expr::deg(93.0));
        })
        .tool("od_f", "od_turn", |t| {
            t.insert("VNMG160404")
                .hand("right")
                .nose_rad(0.4)
                .field("approach", expr::deg(93.0))
                .tip_direction(3)
                .nose_comp(true);
        })
        .tool("od_th", "od_thread", |t| {
            t.field("form", expr::str("ISO_60"));
        })
        .tool("cd3", "center_drill", |t| {
            t.dia(3.0).max_depth(10.0);
        })
        .tool("dr16", "twist_drill", |t| {
            t.dia(16.0).max_depth(60.0);
        })
        .tool("bb12", "id_bore", |t| {
            t.min_bore(14.0).max_reach(45.0).nose_rad(0.4).tip_direction(2).nose_comp(true);
        })
        // Non-monotonic OD profile: front flange Ø40 -> 45deg back-taper -> neck undercut Ø28 -> rear flange Ø46!
        .profile("od_undercut", "od", |p| {
            p.start(0.0, 0.0)
                .line(40.0, 0.0)
                .line(40.0, -15.0)
                .line(28.0, -21.0)
                .line(28.0, -38.0)
                .line(46.0, -42.0)
                .line(46.0, -75.0);
        })
        // Stepped ID bore profile
        .profile("id_stepped", "id", |p| {
            p.start(24.0, 0.0)
                .line(24.0, -15.0)
                .line(18.0, -15.0)
                .line(18.0, -30.0);
        })
        .setup("Op 1 - Main End with Tailstock", None, |s| {
            s.workholding_chuck("hard_3jaw", 25.0, -90.0, false, None)
                .datum_lathe("finished_front_face")
                .safety_lathe(180.0, 50.0, 2.0, 2.0, 2500.0)
                .step("Face & center drill before tailstock", None, |st| {
                    st.op("face", |op| {
                        op.tool("od_r")
                            .field("from_z", expr::mm(1.5))
                            .field("to_z", expr::mm(0.0))
                            .field("doc", expr::mm(1.0))
                            .speed_css(180.0)
                            .feed_mm_rev(0.22)
                            .coolant("flood");
                    });
                    st.op("center_drill", |op| {
                        op.tool("cd3")
                            .depth(4.0)
                            .speed_rpm(1200.0)
                            .feed_mm_rev(0.08)
                            .coolant("flood");
                    });
                })
                .step("Engage tailstock and rough/finish non-monotonic OD", None, |st| {
                    st.op("tailstock", |op| {
                        op.field("action", expr::ident("engage"))
                            .field("center_z", expr::mm(10.0));
                    });
                    st.op("turn_rough", |op| {
                        op.tool("od_r")
                            .profile("od_undercut")
                            .field("doc", expr::mm(2.0))
                            .field("leave_dia", expr::mm(0.5))
                            .field("leave_z", expr::mm(0.15))
                            .speed_css(180.0)
                            .feed_mm_rev(0.25)
                            .coolant("flood");
                    });
                    st.op("turn_finish", |op| {
                        op.tool("od_f")
                            .profile("od_undercut")
                            .speed_css(220.0)
                            .feed_mm_rev(0.12)
                            .coolant("flood");
                    });
                    st.op("thread", |op| {
                        op.tool("od_th")
                            .field("side", expr::ident("od"))
                            .field("spec", expr::str("M40x1.5"))
                            .field("cycle", expr::ident("g76"))
                            .field("z_start", expr::mm(-1.5))
                            .field("z_end", expr::mm(-14.0))
                            .field("first_pass", expr::mm(0.25))
                            .field("min_pass", expr::mm(0.05))
                            .field("spring_passes", expr::count(2.0))
                            .field("chamfer", expr::count(10.0))
                            .field("finish_allowance", expr::mm(0.05))
                            .speed_rpm(800.0)
                            .coolant("flood");
                    });
                    st.op("tailstock", |op| {
                        op.field("action", expr::ident("retract"));
                    });
                });
        })
        .setup("Op 2 - Chuck Flip & Bore", None, |s| {
            s.workholding_chuck("soft_jaws", 25.0, -70.0, false, None)
                .workholding_field("flipped", expr::bool(true))
                .datum_lathe("op2_back_face")
                .safety_lathe(180.0, 50.0, 2.0, 2.0, 2500.0)
                .step("Drill & stepped bore", None, |st| {
                    st.op("drill", |op| {
                        op.tool("dr16")
                            .depth(35.0)
                            .peck(8.0)
                            .speed_rpm(900.0)
                            .feed_mm_rev(0.15)
                            .coolant("flood");
                    });
                    st.op("bore_rough", |op| {
                        op.tool("bb12")
                            .profile("id_stepped")
                            .field("doc", expr::mm(1.0))
                            .field("leave_dia", expr::mm(0.3))
                            .speed_css(140.0)
                            .feed_mm_rev(0.15)
                            .coolant("flood");
                    });
                    st.op("bore_finish", |op| {
                        op.tool("bb12")
                            .profile("id_stepped")
                            .speed_css(170.0)
                            .feed_mm_rev(0.09)
                            .coolant("flood");
                    });
                });
        });

    let ast = b.build();
    let src = format_program(&ast);
    assert!(parse(&src).is_ok(), "Lathe pretty-printed source failed parse:\n{src}");

    let mut tmap: ToolingMap = HashMap::new();
    tmap.insert("od_r".into(), ToolSlot::new(1, Some(11), None));
    tmap.insert("od_f".into(), ToolSlot::new(2, Some(12), None));

    // 1. Test combined Syntec 22TA output (with G76 two-line, tailstock M21/M22, Op1->Op2 M00 flip, G40 nose comp)
    let opts = CompileOptions {
        controller: Some("syntec_22ta".into()),
        tooling_map: Some(tmap.clone()),
        program_number: Some(6001),
        lathe_post: LathePostOptions {
            use_g28_home: true,
            ..Default::default()
        },
        ..Default::default()
    };
    let res = compile_ast(&ast, &opts);
    assert!(res.ok, "Lathe compile failed:\n{}", res.validation.format_human());
    let sim = res.simulation.expect("lathe sim present");
    assert!(sim.ok && sim.collision_count == 0, "Lathe collisions: {:?}", sim.collisions);

    let Some(CompiledGcode::Single(nc)) = res.gcode else { panic!("expected single lathe NC") };
    assert!(nc.contains("(G40 PATH = IMAGINARY TOOL TIP WITH NOSE RADIUS COMPENSATION)"));
    assert!(nc.contains("T0111 (OD_R)"));
    assert!(nc.contains("T0212 (OD_F)"));
    assert!(nc.contains("M21 (TAILSTOCK ENGAGE)"));
    assert!(nc.contains("M22 (TAILSTOCK RETRACT)"));
    assert!(nc.contains("G76 P021060 Q50 R0.05"));
    assert!(nc.contains("G76 X38.16 Z-14. R0. P920 Q250 F1.5"));
    assert!(nc.contains("M00 (FLIP WORKPIECE FOR SETUP 2:"));

    // Verify non-monotonic OD undercut actually removed material inside the neck (Z=-28mm) to ~R=14mm (Ø28mm)
    // while keeping the front flange (Z=-8mm) at ~R=20mm (Ø40mm)!
    let op1_sim = sim.setups[0].lathe.as_ref().unwrap();
    let sample_od_r = |z_query: f64| -> f64 {
        let idx = op1_sim
            .z_bins
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| ((*a) - z_query).abs().partial_cmp(&((*b) - z_query).abs()).unwrap())
            .unwrap()
            .0;
        op1_sim.final_od_r[idx]
    };
    let front_flange_r = sample_od_r(-8.0);
    let neck_r = sample_od_r(-28.0);
    let rear_flange_r = sample_od_r(-55.0);
    assert!(
        (front_flange_r - 20.0).abs() < 0.8,
        "Front flange should stay at R=20mm (Ø40), got R={front_flange_r}"
    );
    assert!(
        (neck_r - 14.0).abs() < 0.8,
        "Undercut neck should be turned down to R=14mm (Ø28), got R={neck_r}"
    );
    assert!(
        (rear_flange_r - 23.0).abs() < 0.8,
        "Rear flange should stay at R=23mm (Ø46), got R={rear_flange_r}"
    );

    // 2. Test split-setup Fanuc lathe with one-line G76 override!
    let opts_split = CompileOptions {
        controller: Some("fanuc_lathe".into()),
        tooling_map: Some(tmap),
        program_number: Some(7001),
        lathe_post: LathePostOptions {
            thread_cycle: Some(ThreadCycleMode::G76OneLine),
            split_setups: true,
            ..Default::default()
        },
        ..Default::default()
    };
    let res2 = compile_ast(&ast, &opts_split);
    assert!(res2.ok, "{}", res2.validation.format_human());
    let Some(CompiledGcode::Setups(smap)) = res2.gcode else { panic!("expected split lathe setups") };
    assert_eq!(smap.len(), 2);
    assert!(smap["setup_1"].contains("G76 X38.16 Z-14. I0. K0.92 D0.25 A60 F1.5"));
    assert!(smap["setup_2"].contains("(SECOND SETUP - FLIP WORKPIECE IN CHUCK)"));
}

#[cfg(feature = "wasm")]
#[test]
fn wasm_compile_json_supports_decoupled_tool_offsets_g52_and_g76() {
    let src = r#"clearnc v1
program "WasmV2" { flavor: mill_3axis, units: metric, material: "6061-T6", author: engineer }
stock { form: block, size: (100mm, 80mm, 20mm) }
tools { tool em8 { type: flat_end_mill, dia: 8mm, flutes: 3, flute_len: 20mm, reach: 35mm, center_cutting: true } }
contour hex { polygon points: [(-20mm, -10mm), (20mm, -10mm), (25mm, 0mm), (20mm, 10mm), (-20mm, 10mm), (-25mm, 0mm)] }
setup "S1" (axis: +Z) {
  datum { x_zero: center, y_zero: center, z_zero: top, g52_shift: (5mm, -2.5mm, 0mm) }
  safety { retract_z: 25mm, clearance_z: 2mm, cut_direction: climb }
  step "Hex" { pocket { tool: em8, boundary: hex, z_top: 0mm, z_bottom: -4mm, step_down: 4mm, speed: 8000 rpm, feed: 1200 mm/min } }
}
"#;
    let req = serde_json::to_vec(&serde_json::json!({
        "source": src,
        "controller": "mitsubishi_m80",
        "tool_offsets": {
            "em8": { "tool_number": 4, "length_offset": 14, "diameter_offset": 24 }
        },
        "optimize_tool_changes": false
    }))
    .unwrap();
    let resp_bytes = clearnc::wasm::compile_json(&req).unwrap();
    let resp: serde_json::Value = serde_json::from_slice(&resp_bytes).unwrap();
    assert_eq!(resp["ok"], true, "{resp}");
    let nc = resp["gcode"]["setup_1"].as_str().unwrap();
    assert!(nc.contains("G52 X5. Y-2.5 Z0."));
    assert!(nc.contains("T04 M06 (EM8 D24)"));
    assert!(nc.contains("G43 H14"));
}

#[test]
fn lathe_op2_flipped_bore_carryover_passes_with_through_drill_and_blocks_without() {
    let build_two_setup_bearing = |op1_drill_dia: Option<f64>, op1_drill_depth: f64, with_part_off: bool| {
        let mut b = ProgramBuilder::new("Flanged_Bearing_Op1_Op2", "lathe", "EN8");
        b.stock_round_bar(50.0, 50.0, None)
            .tool("od_r", "od_turn", |t| {
                t.insert("CNMG120408").hand("right").nose_rad(0.8);
            })
            .tool("dr_pilot", "twist_drill", |t| {
                t.dia(op1_drill_dia.unwrap_or(16.0)).max_depth(60.0);
            })
            .tool("bb16", "id_bore", |t| {
                t.min_bore(14.0)
                    .max_reach(40.0)
                    .nose_rad(0.4)
                    .tip_direction(2)
                    .nose_comp(true);
            })
            .tool("cutoff", "part_off", |t| {
                t.width(3.0).max_dia(55.0);
            })
            .profile("od_op1", "od", |p| {
                p.start(0.0, 0.0)
                    .line(28.0, 0.0)
                    .line(28.0, -25.0)
                    .line(42.0, -25.0)
                    .line(42.0, -30.0);
            })
            .profile("id_op1", "id", |p| {
                p.start(18.0, 0.0).line(18.0, -30.0);
            })
            .profile("id_op2", "id", |p| {
                p.start(20.0, 0.0).line(18.0, -1.0).line(18.0, -8.0);
            })
            .setup("Op 1 - Main", None, |s| {
                s.workholding_chuck("hard_3jaw", 22.0, -37.0, false, None)
                    .datum_lathe("finished_front_face")
                    .safety_lathe(160.0, 50.0, 2.0, 2.0, 2500.0)
                    .step("Face & Turn OD", None, |st| {
                        st.op("face", |op| {
                            op.tool("od_r")
                                .field("from_z", expr::mm(1.5))
                                .field("to_z", expr::mm(0.0))
                                .field("doc", expr::mm(1.5))
                                .speed_css(200.0)
                                .feed_mm_rev(0.22)
                                .coolant("flood");
                        });
                        st.op("turn_rough", |op| {
                            op.tool("od_r")
                                .profile("od_op1")
                                .field("doc", expr::mm(2.0))
                                .field("leave_dia", expr::mm(0.5))
                                .field("leave_z", expr::mm(0.2))
                                .speed_css(200.0)
                                .feed_mm_rev(0.22)
                                .coolant("flood");
                        });
                    });
                if op1_drill_dia.is_some() {
                    s.step("Drill & Bore Op 1", None, |st| {
                        st.op("drill", |op| {
                            op.tool("dr_pilot")
                                .depth(op1_drill_depth)
                                .speed_rpm(1400.0)
                                .feed_mm_rev(0.18)
                                .coolant("flood");
                        });
                        if op1_drill_dia.unwrap_or(0.0) >= 14.0 && op1_drill_depth >= 30.0 {
                            st.op("bore_finish", |op| {
                                op.tool("bb16")
                                    .profile("id_op1")
                                    .speed_css(160.0)
                                    .feed_mm_rev(0.10)
                                    .coolant("flood");
                            });
                        }
                    });
                }
                if with_part_off {
                    s.step("Part Off", None, |st| {
                        st.op("part_off", |op| {
                            op.tool("cutoff")
                                .field("at_z", expr::mm(-30.0))
                                .field("to_dia", expr::dia(0.0))
                                .speed_css(100.0)
                                .feed_mm_rev(0.08)
                                .coolant("flood");
                        });
                    });
                }
            })
            .setup("Op 2 - Flip Bore", None, |s| {
                s.workholding_chuck("soft_jaws", 18.0, -12.0, false, None)
                    .workholding_field("flipped", expr::bool(true))
                    .datum_lathe("op2_back_face")
                    .safety_lathe(160.0, 50.0, 2.0, 2.0, 2500.0)
                    .step("Bore Op 2 Back Chamfer", None, |st| {
                        st.op("bore_rough", |op| {
                            op.tool("bb16")
                                .profile("id_op2")
                                .field("doc", expr::mm(1.0))
                                .field("leave_dia", expr::mm(0.2))
                                .speed_css(150.0)
                                .feed_mm_rev(0.15)
                                .coolant("flood");
                        });
                        st.op("bore_finish", |op| {
                            op.tool("bb16")
                                .profile("id_op2")
                                .speed_css(170.0)
                                .feed_mm_rev(0.09)
                                .coolant("flood");
                        });
                    });
            });
        b.build()
    };

    let opts = CompileOptions {
        controller: Some("syntec_22ta".into()),
        program_number: Some(6101),
        ..Default::default()
    };

    // Case A: Op 1 through-drill (Ø16, depth 32mm) + Op 1 bore (Ø18) + part_off -> Op 2 flipped bore PASSES!
    let ast_through_po = build_two_setup_bearing(Some(16.0), 32.0, true);
    let res_a = compile_ast(&ast_through_po, &opts);
    assert!(
        res_a.ok,
        "Op 2 flipped bore with Op 1 through-drill + part_off should pass:\n{}",
        res_a.validation.format_human()
    );
    let sim_a = res_a.simulation.as_ref().expect("sim present");
    assert!(sim_a.ok && sim_a.collision_count == 0, "Unexpected collisions: {:?}", sim_a.collisions);
    let gcv_a = res_a.gcode_verification.as_ref().expect("gcode_verify present");
    assert!(gcv_a.ok && gcv_a.sim_collisions_total == 0, "G-code verify failed: {:?}", gcv_a.issues);
    // Verify Op 2 simulation initialized internal bore from Op 1's flipped Ø18mm machined bore
    let op2_lathe_a = sim_a.setups[1].lathe.as_ref().unwrap();
    let z3_idx = op2_lathe_a
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a) - (-3.0)).abs().partial_cmp(&((*b) - (-3.0)).abs()).unwrap())
        .unwrap()
        .0;
    assert!(
        op2_lathe_a.initial_id_r[z3_idx] >= 8.5,
        "Expected Op 2 initial_id_r at Z=-3mm to carry over Op 1 Ø18mm bore (r~9mm), got {}",
        op2_lathe_a.initial_id_r[z3_idx]
    );

    // Case B: Op 1 through-drill (Ø16, depth 32mm) WITHOUT part_off -> Op 2 flipped bore PASSES!
    let ast_through_no_po = build_two_setup_bearing(Some(16.0), 32.0, false);
    let res_b = compile_ast(&ast_through_no_po, &opts);
    assert!(
        res_b.ok,
        "Op 2 flipped bore with Op 1 through-drill (no part_off) should pass:\n{}",
        res_b.validation.format_human()
    );
    assert!(res_b.simulation.as_ref().unwrap().ok);
    assert!(res_b.gcode_verification.as_ref().unwrap().ok);

    // Case C: NO Op 1 drill at all (solid bar) -> Op 2 bore MUST still fail CNC-L04!
    let ast_no_drill = build_two_setup_bearing(None, 0.0, true);
    let res_c = compile_ast(&ast_no_drill, &opts);
    assert!(!res_c.ok, "Op 2 bore on un-drilled solid bar must fail!");
    assert!(
        res_c.validation.diagnostics.iter().any(|d| d.code == "CNC-L04"),
        "Expected CNC-L04 on un-drilled Op 2 bore, got:\n{}",
        res_c.validation.format_human()
    );

    // Case D: BLIND Op 1 drill (depth 12mm on 30mm part) -> Op 2 face is solid, MUST still fail CNC-L04!
    let ast_blind = build_two_setup_bearing(Some(16.0), 12.0, true);
    let res_d = compile_ast(&ast_blind, &opts);
    assert!(!res_d.ok, "Op 2 bore after blind Op 1 drill must fail!");
    assert!(
        res_d.validation.diagnostics.iter().any(|d| d.code == "CNC-L04"),
        "Expected CNC-L04 on Op 2 bore after blind Op 1 drill, got:\n{}",
        res_d.validation.format_human()
    );

    // Case E: Op 1 through-drill TOO SMALL (Ø10mm < min_bore 14mm) -> MUST still fail CNC-L04!
    let ast_small_drill = build_two_setup_bearing(Some(10.0), 32.0, true);
    let res_e = compile_ast(&ast_small_drill, &opts);
    assert!(!res_e.ok, "Op 2 bore after undersized Ø10mm Op 1 through-drill must fail!");
    assert!(
        res_e.validation.diagnostics.iter().any(|d| d.code == "CNC-L04"),
        "Expected CNC-L04 on undersized Op 1 through-drill, got:\n{}",
        res_e.validation.format_human()
    );
}

#[test]
fn lathe_non_monotonic_flanged_shaft_and_valve_spool_rough_finish_pass_sim_and_gcode_verify() {
    let opts = CompileOptions {
        controller: Some("syntec_22ta".into()),
        program_number: Some(6201),
        ..Default::default()
    };

    // Case A: Stepped flanged pin with recessed Ø40mm valley behind larger Ø44mm mid-flange
    // (mirrors real STEP corpus part `pin` that previously hit CNC-SIM01 rapid into uncut stock).
    let mut b_pin = ProgramBuilder::new("Flanged_Pin_NonMonotonic", "lathe", "EN8");
    b_pin
        .stock_round_bar(50.0, 141.1, None)
        .tool("od_r", "od_turn", |t| {
            t.insert("VNMG160408")
                .hand("right")
                .nose_rad(0.8)
                .field("approach", expr::deg(93.0));
        })
        .tool("od_f", "od_turn", |t| {
            t.insert("VNMG160404")
                .hand("right")
                .nose_rad(0.4)
                .field("approach", expr::deg(93.0))
                .tip_direction(3)
                .nose_comp(true);
        })
        .profile("od_pin", "od", |p| {
            p.start(0.0, 0.0)
                .line(30.0, 0.0)
                .line(30.0, -12.5)
                .line(27.9, -14.5)
                .line(27.9, -16.5)
                .line(30.0, -16.5)
                .line(30.0, -30.0)
                .line(44.0, -30.0)
                .line(44.0, -35.0)
                .line(40.0, -38.0)
                .line(40.0, -105.0)
                .line(37.0, -108.0)
                .line(37.0, -110.0)
                .line(40.0, -110.0)
                .line(40.0, -115.0);
        })
        .setup("Op 1 - Flanged Pin", None, |s| {
            s.workholding_chuck("hard_3jaw", 22.0, -141.1, false, None)
                .datum_lathe("finished_front_face")
                .safety_lathe(70.0, 50.0, 2.0, 2.0, 3500.0)
                .step("Face", None, |st| {
                    st.op("face", |op| {
                        op.tool("od_r")
                            .field("from_z", expr::mm(2.0))
                            .field("to_z", expr::mm(0.0))
                            .field("doc", expr::mm(3.0))
                            .speed_css(215.0)
                            .feed_mm_rev(0.265)
                            .coolant("flood");
                    });
                })
                .step("Rough & Finish Non-Monotonic Pin", None, |st| {
                    st.op("turn_rough", |op| {
                        op.tool("od_r")
                            .profile("od_pin")
                            .field("doc", expr::mm(3.0))
                            .field("leave_dia", expr::mm(0.8))
                            .field("leave_z", expr::mm(0.4))
                            .speed_css(215.0)
                            .feed_mm_rev(0.25)
                            .coolant("flood");
                    });
                    st.op("turn_finish", |op| {
                        op.tool("od_f")
                            .profile("od_pin")
                            .speed_css(230.0)
                            .feed_mm_rev(0.101)
                            .coolant("flood");
                    });
                });
        });

    let res_pin = compile_ast(&b_pin.build(), &opts);
    assert!(
        res_pin.ok,
        "Non-monotonic flanged pin failed:\n{}",
        res_pin.validation.format_human()
    );
    let sim_pin = res_pin.simulation.as_ref().expect("pin sim present");
    assert!(sim_pin.ok && sim_pin.collision_count == 0, "Pin collisions: {:?}", sim_pin.collisions);
    let gcv_pin = res_pin.gcode_verification.as_ref().expect("pin gcode_verify present");
    assert!(gcv_pin.ok && gcv_pin.sim_collisions_total == 0, "Pin gcode_verify issues: {:?}", gcv_pin.issues);

    let pin_lathe = sim_pin.setups[0].lathe.as_ref().unwrap();
    let sample_r = |lathe: &clearnc::simulate::LatheSimData, zq: f64| -> f64 {
        let idx = lathe
            .z_bins
            .iter()
            .enumerate()
            .min_by(|(_, a), (_, b)| ((*a) - zq).abs().partial_cmp(&((*b) - zq).abs()).unwrap())
            .unwrap()
            .0;
        lathe.final_od_r[idx]
    };
    assert!((sample_r(pin_lathe, -20.0) - 15.0).abs() < 0.6, "Front Ø30 shaft mismatch");
    assert!((sample_r(pin_lathe, -32.5) - 22.0).abs() < 0.6, "Mid Ø44 flange mismatch");
    assert!((sample_r(pin_lathe, -70.0) - 20.0).abs() < 0.6, "Rear Ø40 valley behind flange mismatch");

    // Case B: Multi-flange valve spool with 4 recessed Ø8 valleys behind Ø12 lands + nose-comped
    // rear back-chamfer (mirrors real STEP corpus part `03_valve_spool_12` that previously hit CNC-SIM03).
    let mut b_spool = ProgramBuilder::new("Valve_Spool_12_NonMonotonic", "lathe", "EN8");
    b_spool
        .stock_round_bar(20.0, 113.7, None)
        .tool("od_f", "od_turn", |t| {
            t.insert("VNMG160404")
                .hand("right")
                .nose_rad(0.4)
                .field("approach", expr::deg(93.0))
                .tip_direction(3)
                .nose_comp(true);
        })
        .tool("cutoff", "part_off", |t| {
            t.width(3.0).max_dia(40.0);
        })
        .profile("od_spool", "od", |p| {
            p.start(0.0, 0.0)
                .line(7.2, 0.0)
                .line(8.0, -0.4)
                .line(8.0, -6.0)
                .line(12.0, -6.0)
                .line(12.0, -14.0)
                .line(8.0, -16.0)
                .line(8.0, -21.0)
                .line(12.0, -21.0)
                .line(12.0, -27.0)
                .line(8.0, -29.0)
                .line(8.0, -34.0)
                .line(12.0, -34.0)
                .line(12.0, -44.0)
                .line(8.0, -46.0)
                .line(8.0, -51.0)
                .line(12.0, -51.0)
                .line(12.0, -57.0)
                .line(8.0, -59.0)
                .line(8.0, -64.0)
                .line(12.0, -64.0)
                .line(12.0, -72.0)
                .line(8.0, -74.0)
                .line(8.0, -77.6)
                .line(7.2, -78.0);
        })
        .setup("Op 1 - Valve Spool", None, |s| {
            s.workholding_chuck("hard_3jaw", 22.0, -113.7, false, None)
                .workholding_field("tailstock_pre_centered", expr::bool(true))
                .datum_lathe("finished_front_face")
                .safety_lathe(40.0, 50.0, 2.0, 2.0, 3500.0)
                .step("Face", None, |st| {
                    st.op("face", |op| {
                        op.tool("od_f")
                            .field("from_z", expr::mm(2.0))
                            .field("to_z", expr::mm(0.0))
                            .field("doc", expr::mm(2.0))
                            .speed_css(215.0)
                            .feed_mm_rev(0.22)
                            .coolant("flood");
                    });
                })
                .step("Rough, Finish & Part-Off Valve Spool", None, |st| {
                    st.op("tailstock", |op| {
                        op.field("action", expr::ident("engage"));
                    });
                    st.op("turn_rough", |op| {
                        op.tool("od_f")
                            .profile("od_spool")
                            .field("doc", expr::mm(0.5))
                            .field("leave_dia", expr::mm(0.8))
                            .field("leave_z", expr::mm(0.4))
                            .speed_css(215.0)
                            .feed_mm_rev(0.20)
                            .coolant("flood");
                    });
                    st.op("turn_finish", |op| {
                        op.tool("od_f")
                            .profile("od_spool")
                            .speed_css(230.0)
                            .feed_mm_rev(0.101)
                            .coolant("flood");
                    });
                    st.op("tailstock", |op| {
                        op.field("action", expr::ident("retract"));
                    });
                    st.op("part_off", |op| {
                        op.tool("cutoff")
                            .field("at_z", expr::mm(-78.0))
                            .field("to_dia", expr::dia(0.0))
                            .speed_css(100.0)
                            .feed_mm_rev(0.085)
                            .coolant("flood");
                    });
                });
        });

    let res_spool = compile_ast(&b_spool.build(), &opts);
    assert!(
        res_spool.ok,
        "Multi-flange valve spool failed:\n{}",
        res_spool.validation.format_human()
    );
    let sim_spool = res_spool.simulation.as_ref().expect("spool sim present");
    assert!(sim_spool.ok && sim_spool.collision_count == 0, "Spool collisions: {:?}", sim_spool.collisions);
    let gcv_spool = res_spool.gcode_verification.as_ref().expect("spool gcode_verify present");
    assert!(gcv_spool.ok && gcv_spool.sim_collisions_total == 0, "Spool gcode_verify issues: {:?}", gcv_spool.issues);

    let spool_lathe = sim_spool.setups[0].lathe.as_ref().unwrap();
    for land_z in [-10.0, -24.0, -39.0, -54.0, -68.0] {
        let r = sample_r(spool_lathe, land_z);
        assert!((r - 6.0).abs() < 0.6, "Spool land at Z={land_z} expected R=6.0mm (Ø12), got R={r}");
    }
    for valley_z in [-17.5, -30.5, -47.5, -60.5, -75.0] {
        let r = sample_r(spool_lathe, valley_z);
        assert!((r - 4.0).abs() < 0.6, "Spool valley at Z={valley_z} expected R=4.0mm (Ø8), got R={r}");
    }

    // Case C: Terminal vertical rising shoulder right at z_min (`(20,0)->(20,-30)->(40,-30)`):
    // `turn_rough` must preserve `leave_z` finish stock on the rising shoulder wall and NEVER
    // cut to or past `z_min = -30.0` for passes below the shoulder diameter!
    let mut b_shoulder = ProgramBuilder::new("Terminal_Rising_Shoulder", "lathe", "EN8");
    b_shoulder
        .stock_round_bar(45.0, 50.0, None)
        .tool("od_r", "od_turn", |t| {
            t.insert("CNMG120408").hand("right").nose_rad(0.8);
        })
        .tool("od_f", "od_turn", |t| {
            t.insert("VNMG160404")
                .hand("right")
                .nose_rad(0.4)
                .tip_direction(3)
                .nose_comp(true);
        })
        .profile("od_shoulder", "od", |p| {
            p.start(0.0, 0.0)
                .line(20.0, 0.0)
                .line(20.0, -30.0)
                .line(40.0, -30.0);
        })
        .setup("Op 1 - Rising Shoulder", None, |s| {
            s.workholding_chuck("hard_3jaw", 20.0, -45.0, false, None)
                .datum_lathe("finished_front_face")
                .safety_lathe(120.0, 50.0, 2.0, 2.0, 2500.0)
                .step("Rough & Finish Shoulder", None, |st| {
                    st.op("turn_rough", |op| {
                        op.tool("od_r")
                            .profile("od_shoulder")
                            .field("doc", expr::mm(2.0))
                            .field("leave_dia", expr::mm(0.5))
                            .field("leave_z", expr::mm(0.5))
                            .speed_css(180.0)
                            .feed_mm_rev(0.22)
                            .coolant("flood");
                    });
                    st.op("turn_finish", |op| {
                        op.tool("od_f")
                            .profile("od_shoulder")
                            .speed_css(220.0)
                            .feed_mm_rev(0.10)
                            .coolant("flood");
                    });
                });
        });

    let res_sh = compile_ast(&b_shoulder.build(), &opts);
    assert!(
        res_sh.ok,
        "Terminal rising shoulder failed:\n{}",
        res_sh.validation.format_human()
    );
    assert!(res_sh.simulation.as_ref().unwrap().ok);
    assert!(res_sh.gcode_verification.as_ref().unwrap().ok);
    let plan_sh = res_sh.motion_plan.as_ref().expect("motion plan present");
    let mut saw_sub_shoulder_pass = false;
    for mv in &plan_sh.setups[0].moves {
        if mv.op_kind == "turn_rough" && mv.kind == "linear" {
            if let (Some(d), Some(z)) = (mv.dia, mv.z) {
                if d < 40.0 {
                    saw_sub_shoulder_pass = true;
                    assert!(
                        z >= -29.5 - 1e-4,
                        "turn_rough pass at Ø{d}mm gouged terminal rising shoulder at Z=-30mm (leave_z=0.5mm): reached Z={z}"
                    );
                }
            }
        }
    }
    assert!(saw_sub_shoulder_pass, "Expected turn_rough passes below Ø40mm shoulder");

    // Case D: Bar-fed raw stock with `stock.length: 120mm` + `part_off` at `-30mm` + Op 1 through-drill `depth: 32mm`
    // must use `part_off` (30mm) rather than raw bar `stock.length` (120mm) for Op 2 flip bore carryover!
    let mut b_barfed = ProgramBuilder::new("BarFed_PartOff_Op2_Bore", "lathe", "EN8");
    b_barfed
        .stock_round_bar(50.0, 50.0, None)
        .stock_field("length", expr::mm(120.0))
        .tool("dr16", "twist_drill", |t| {
            t.dia(16.0).max_depth(60.0);
        })
        .tool("bb14", "id_bore", |t| {
            t.min_bore(14.0).max_reach(40.0);
        })
        .tool("cutoff", "part_off", |t| {
            t.width(3.0).max_dia(55.0);
        })
        .profile("id_op2", "id", |p| {
            p.start(20.0, 0.0).line(18.0, -1.0).line(18.0, -8.0);
        })
        .setup("Op 1 - Drill & Part-Off", None, |s| {
            s.workholding_chuck("hard_3jaw", 22.0, -40.0, false, None)
                .datum_lathe("finished_front_face")
                .safety_lathe(160.0, 50.0, 2.0, 2.0, 2500.0)
                .step("Drill Through & Part Off", None, |st| {
                    st.op("drill", |op| {
                        op.tool("dr16")
                            .depth(32.0)
                            .speed_rpm(1200.0)
                            .feed_mm_rev(0.16)
                            .coolant("flood");
                    });
                    st.op("part_off", |op| {
                        op.tool("cutoff")
                            .field("at_z", expr::mm(-30.0))
                            .field("to_dia", expr::dia(0.0))
                            .speed_css(100.0)
                            .feed_mm_rev(0.08)
                            .coolant("flood");
                    });
                });
        })
        .setup("Op 2 - Flipped Bore", None, |s| {
            s.workholding_chuck("soft_jaws", 18.0, -12.0, false, None)
                .workholding_field("flipped", expr::bool(true))
                .datum_lathe("op2_back_face")
                .safety_lathe(160.0, 50.0, 2.0, 2.0, 2500.0)
                .step("Bore Op 2", None, |st| {
                    st.op("bore_finish", |op| {
                        op.tool("bb14")
                            .profile("id_op2")
                            .speed_css(160.0)
                            .feed_mm_rev(0.10)
                            .coolant("flood");
                    });
                });
        });

    let res_barfed = compile_ast(&b_barfed.build(), &opts);
    assert!(
        res_barfed.ok,
        "Bar-fed part_off Op 2 bore carryover failed (stock.length should not override part_off):\n{}",
        res_barfed.validation.format_human()
    );
    assert!(res_barfed.simulation.as_ref().unwrap().ok);
    assert!(res_barfed.gcode_verification.as_ref().unwrap().ok);
}

#[test]
fn lathe_id_groove_enters_bore_safely_cuts_outward_and_enforces_min_bore() {
    let build_id_groove = |drill_dia: Option<f64>| {
        let mut b = ProgramBuilder::new("ID_Groove_Bearing", "lathe", "EN8");
        b.stock_round_bar(50.0, 40.0, None)
            .tool("od_f", "od_turn", |t| {
                t.insert("VNMG160404").hand("right").nose_rad(0.4).tip_direction(3).nose_comp(true);
            })
            .tool("dr", "twist_drill", |t| {
                t.dia(drill_dia.unwrap_or(17.0)).max_depth(45.0).max_reach(45.0);
            })
            .tool("bb", "id_bore", |t| {
                t.nose_rad(0.4).tip_direction(2).nose_comp(true).min_bore(16.0).max_reach(50.0);
            })
            .tool("idg", "id_groove", |t| {
                t.field("width", expr::mm(2.0))
                    .field("max_depth", expr::mm(6.0))
                    .min_bore(16.0)
                    .max_reach(36.0);
            })
            .profile("od_p", "od", |p| {
                p.start(0.0, 0.0).line(28.0, 0.0).line(28.0, -30.0);
            })
            .profile("id_p", "id", |p| {
                p.start(18.0, 0.0).line(18.0, -28.0);
            })
            .setup("Op 1 - ID Groove", None, |s| {
                s.workholding_chuck("hard_3jaw", 22.0, -37.0, false, None)
                    .datum_lathe("finished_front_face")
                    .safety_lathe(70.0, 50.0, 2.0, 2.0, 3500.0)
                    .step("OD Turn", None, |st| {
                        st.op("turn_rough", |op| {
                            op.tool("od_f")
                                .profile("od_p")
                                .field("doc", expr::mm(3.0))
                                .field("leave_dia", expr::mm(0.4))
                                .field("leave_z", expr::mm(0.2))
                                .speed_css(200.0)
                                .feed_mm_rev(0.20)
                                .coolant("flood");
                        });
                        st.op("turn_finish", |op| {
                            op.tool("od_f")
                                .profile("od_p")
                                .speed_css(220.0)
                                .feed_mm_rev(0.10)
                                .coolant("flood");
                        });
                    });
                if drill_dia.is_some() {
                    s.step("Drill & Bore", None, |st| {
                        st.op("drill", |op| {
                            op.tool("dr")
                                .depth(32.0)
                                .speed_rpm(1500.0)
                                .feed_mm_rev(0.18)
                                .coolant("flood");
                        });
                        st.op("bore_finish", |op| {
                            op.tool("bb")
                                .profile("id_p")
                                .speed_css(160.0)
                                .feed_mm_rev(0.10)
                                .coolant("flood");
                        });
                    });
                }
                s.step("ID Groove", None, |st| {
                    st.op("groove", |op| {
                        op.tool("idg")
                            .field("side", expr::ident("id"))
                            .field("z_start", expr::mm(-11.8))
                            .field("width", expr::mm(3.0))
                            .field("to_dia", expr::dia(20.2))
                            .field("peck", expr::mm(1.5))
                            .speed_css(115.0)
                            .feed_mm_rev(0.085)
                            .coolant("flood");
                    });
                });
            });
        b.build()
    };

    let opts = CompileOptions {
        controller: Some("syntec_22ta".into()),
        program_number: Some(6301),
        ..Default::default()
    };

    // Valid: Ø17 drill + Ø18 bore -> Ø20.2 ID groove enters inside Ø18 bore (X14) and plunges outward to X20.2,
    // leaving Ø28 OD completely untouched!
    let res_ok = compile_ast(&build_id_groove(Some(17.0)), &opts);
    assert!(
        res_ok.ok,
        "Valid ID groove should pass validation & sim:\n{}",
        res_ok.validation.format_human()
    );
    let sim = res_ok.simulation.as_ref().expect("sim present");
    assert!(sim.ok && sim.collision_count == 0, "Unexpected collisions: {:?}", sim.collisions);
    let gcv = res_ok.gcode_verification.as_ref().expect("gcode_verify present");
    assert!(gcv.ok && gcv.sim_collisions_total == 0, "G-code verify failed: {:?}", gcv.issues);
    let Some(CompiledGcode::Single(gcode_text)) = res_ok.gcode.as_ref() else {
        panic!("expected single lathe NC");
    };
    assert!(gcode_text.contains("G00 X14. Z2."), "Expected safe bore entry at X14 Z2:\n{gcode_text}");
    assert!(gcode_text.contains("G01 X20.2"), "Expected outward ID groove plunge to X20.2:\n{gcode_text}");
    assert!(!gcode_text.contains("G00 X32. Z-11.8"), "ID groove must never approach from outside OD:\n{gcode_text}");

    let lathe_sim = sim.setups[0].lathe.as_ref().unwrap();
    let idx_grv = lathe_sim
        .z_bins
        .iter()
        .enumerate()
        .min_by(|(_, a), (_, b)| ((*a) - (-13.3)).abs().partial_cmp(&((*b) - (-13.3)).abs()).unwrap())
        .unwrap()
        .0;
    assert!(
        (lathe_sim.final_od_r[idx_grv] - 14.0).abs() <= 0.15,
        "OD at Z=-13.3 must remain Ø28 (r=14mm), got r={}",
        lathe_sim.final_od_r[idx_grv]
    );
    assert!(
        (lathe_sim.final_id_r[idx_grv] - 10.1).abs() <= 0.15,
        "ID at Z=-13.3 must widen to Ø20.2 (r=10.1mm), got r={}",
        lathe_sim.final_id_r[idx_grv]
    );

    // Invalid: ID groove on un-drilled solid bar MUST fail CNC-L04!
    let res_solid = compile_ast(&build_id_groove(None), &opts);
    assert!(!res_solid.ok, "ID groove on solid bar must fail CNC-L04");
    assert!(
        res_solid.validation.diagnostics.iter().any(|d| d.code == "CNC-L04"),
        "Expected CNC-L04 on solid-bar ID groove, got:\n{}",
        res_solid.validation.format_human()
    );
}

#[test]
fn lathe_behind_flange_od_rough_clears_circular_insert_nose_trailing_edge() {
    // Regression test for right-hand OD (tip_direction=3) circular insert nose trailing edge:
    // At imaginary-tip Z = zr, an R0.8mm tip-3 insert extends axially to zr + 2*0.8 = zr + 1.6mm.
    // Plunging into a behind-flange valley MUST start at <= z_shoulder - leave_z - 2*nose_r
    // so the back of the circular insert never gouges the descending flange wall or taper.
    let mut b_pin = ProgramBuilder::new("behind_flange_nose_clearance", "lathe", "6061-T6");
    b_pin
        .stock_round_bar(46.0, 90.0, None)
        .tool("T_ROUGH", "od_turn", |t| {
            t.insert("VNMG160408").hand("right").nose_rad(0.8).field("approach", expr::deg(93.0)).tip_direction(3);
        })
        .tool("T_FIN", "od_turn", |t| {
            t.insert("VNMG160404").hand("right").nose_rad(0.4).field("approach", expr::deg(93.0)).tip_direction(3).nose_comp(true);
        })
        .profile("od_pin", "od", |p| {
            p.start(0.0, 0.0)
                .line(44.0, 0.0)
                .line(44.0, -35.0)
                .line(26.0, -44.0)
                .line(26.0, -56.0)
                .line(44.0, -56.0)
                .line(44.0, -62.0);
        })
        .setup("Op1", None, |s| {
            s.workholding_chuck("hard_3jaw", 20.0, -68.0, false, None)
                .datum_lathe("finished_front_face")
                .safety_lathe(60.0, 30.0, 2.0, 2.0, 3000.0)
                .step("Face", None, |st| {
                    st.op("face", |op| {
                        op.tool("T_ROUGH")
                            .field("from_z", expr::mm(1.0))
                            .field("to_z", expr::mm(0.0))
                            .field("doc", expr::mm(1.0))
                            .speed_css(220.0)
                            .feed_mm_rev(0.20)
                            .coolant("flood");
                    });
                })
                .step("Rough OD Behind Flange", None, |st| {
                    st.op("turn_rough", |op| {
                        op.tool("T_ROUGH")
                            .profile("od_pin")
                            .field("doc", expr::mm(2.0))
                            .field("leave_dia", expr::mm(0.4))
                            .field("leave_z", expr::mm(0.4))
                            .speed_css(220.0)
                            .feed_mm_rev(0.22)
                            .coolant("flood");
                    });
                });
        });

    let opts = CompileOptions {
        controller: Some("fanuc_lathe".into()),
        program_number: Some(4401),
        ..Default::default()
    };
    let res = compile_ast(&b_pin.build(), &opts);
    assert!(res.ok, "Compile failed:\n{}", res.validation.format_human());
    let sim = res.simulation.as_ref().expect("simulation present");
    assert!(sim.ok && sim.collision_count == 0, "Collisions: {:?}", sim.collisions);
    let gcv = res.gcode_verification.as_ref().expect("gcode_verify present");
    assert!(gcv.ok && gcv.sim_collisions_total == 0, "G-code verify issues: {:?}", gcv.issues);

    // Inspect every turn_rough move in the behind-flange valley (dia < 44.0):
    // z_shoulder = -35.0, leave_z = 0.4, nose_r = 0.8 => zr MUST be <= -35.0 - 0.4 - 1.6 = -37.0!
    let plan = res.motion_plan.as_ref().expect("motion_plan present");
    let rough_valley_moves: Vec<&clearnc::Move> = plan.setups[0]
        .moves
        .iter()
        .filter(|m| {
            m.step_title == "Rough OD Behind Flange"
                && m.kind == "linear"
                && m.dia.is_some_and(|d| d < 43.9)
        })
        .collect();
    assert!(
        !rough_valley_moves.is_empty(),
        "Expected behind-flange OD roughing moves in valley below Ø44"
    );
    let max_z_in_valley = rough_valley_moves
        .iter()
        .filter_map(|m| m.z)
        .fold(f64::NEG_INFINITY, f64::max);
    assert!(
        max_z_in_valley <= -37.0 + 1e-6,
        "Behind-flange plunge Z ({max_z_in_valley}) must clear z_shoulder - leave_z - 2*nose_r (-37.0mm)"
    );

    // Also verify a descending conical taper (poppet-valve style stem behind valve head)
    // clears the entire circular insert nose against the descending cone.
    let mut b_poppet = ProgramBuilder::new("poppet_taper_nose_clearance", "lathe", "6061-T6");
    b_poppet
        .stock_round_bar(34.0, 75.0, None)
        .tool("T_ROUGH", "od_turn", |t| {
            t.insert("VNMG160408").hand("right").nose_rad(0.8).field("approach", expr::deg(93.0)).tip_direction(3);
        })
        .profile("od_poppet", "od", |p| {
            p.start(0.0, 0.0)
                .line(32.0, 0.0)
                .line(32.0, -10.0)
                .line(9.0, -21.5)
                .line(9.0, -48.0);
        })
        .setup("Op1", None, |s| {
            s.workholding_chuck("hard_3jaw", 18.0, -56.0, false, None)
                .datum_lathe("finished_front_face")
                .safety_lathe(50.0, 30.0, 2.0, 2.0, 3000.0)
                .step("Rough Poppet", None, |st| {
                    st.op("turn_rough", |op| {
                        op.tool("T_ROUGH")
                            .profile("od_poppet")
                            .field("doc", expr::mm(1.5))
                            .field("leave_dia", expr::mm(0.4))
                            .field("leave_z", expr::mm(0.4))
                            .speed_css(200.0)
                            .feed_mm_rev(0.18)
                            .coolant("flood");
                    });
                });
        });

    let res_p = compile_ast(&b_poppet.build(), &opts);
    assert!(res_p.ok, "Poppet compile failed:\n{}", res_p.validation.format_human());
    let gcv_p = res_p.gcode_verification.as_ref().expect("gcode_verify present");
    assert!(gcv_p.ok && gcv_p.sim_collisions_total == 0, "Poppet verify issues: {:?}", gcv_p.issues);
    let plan_p = res_p.motion_plan.as_ref().expect("motion_plan present");
    // For the final pass targeting stem dia = 9.0 + 0.4 = 9.4, profile crosses 9.0 at Z=-21.5,
    // so plunge Z must be <= -21.5 - 0.4 - 1.6 = -23.5mm!
    let stem_moves: Vec<f64> = plan_p.setups[0]
        .moves
        .iter()
        .filter(|m| m.kind == "linear" && m.dia.is_some_and(|d| (d - 9.4).abs() < 0.05))
        .filter_map(|m| m.z)
        .collect();
    assert!(!stem_moves.is_empty(), "Expected Ø9.4 roughing pass on poppet stem");
    let stem_max_z = stem_moves.into_iter().fold(f64::NEG_INFINITY, f64::max);
    assert!(
        stem_max_z <= -23.5 + 1e-6,
        "Poppet stem plunge Z ({stem_max_z}) must clear -21.5 - 0.4 - 1.6 = -23.5mm"
    );
}
