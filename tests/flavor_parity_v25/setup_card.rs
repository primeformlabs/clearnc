use clearnc::motion::CompileOptions;
use clearnc::setup_card::PreFlightSetupCard;
use clearnc::{compile_program_with_config_and_pickup, Severity};

fn compile_example(path: &str, controller: &str) -> PreFlightSetupCard {
    let src = std::fs::read_to_string(path).unwrap_or_else(|e| panic!("read {path}: {e}"));
    let opts = CompileOptions {
        controller: Some(controller.into()),
        optimize_tool_changes: Some(true),
        resolution: Some("standard".into()),
        ..Default::default()
    };
    let res = compile_program_with_config_and_pickup(&src, &opts, Some(false), Some("manual"));
    let errors: Vec<String> = res
        .validation
        .diagnostics
        .iter()
        .filter(|d| d.severity == Severity::Error)
        .map(|d| format!("{} [{}]: {}", d.code, d.rule, d.message))
        .collect();
    assert!(
        res.ok && errors.is_empty(),
        "compile {path} on {controller} failed:\n{}",
        errors.join("\n")
    );
    res.setup_card
        .expect("setup_card must be populated on CompileResult")
}

#[test]
fn lathe_setup_card_emits_rich_operator_content_and_renders() {
    // 1. Standard drive shaft with OD/ID turning, grooves, threads, drilling, part-off
    let card = compile_example("examples/drive_shaft_lathe.cnc", "syntec_22ta");
    assert_eq!(card.flavor, "lathe");
    assert!(card.mill_5axis.is_none());
    assert!(card.mill_turn.is_none());

    let lc = card.lathe.as_ref().expect("lathe machine card must be present");
    assert_eq!(lc.turret_position, "rear_slant");
    assert_eq!(lc.headstock_side, "left");
    assert_eq!(lc.turret_taper, "VDI40");
    assert_eq!(lc.bar_stickout_mm, Some(98.5));
    assert_eq!(lc.tailstock.mode, "programmable_hydraulic");
    assert!(!lc.tailstock.used_in_program);
    assert_eq!(lc.tailstock.engage_code.as_deref(), Some("M21"));
    assert_eq!(lc.tailstock.retract_code.as_deref(), Some("M22"));

    assert_eq!(card.setups.len(), 1);
    let su = &card.setups[0];
    assert_eq!(su.datum.work_offset, "G54");
    assert_eq!(su.datum.z_zero, "finished_front_face");
    let ls = su.lathe.as_ref().expect("lathe setup card must be present");
    assert_eq!(ls.chuck_type, "hard_3jaw");
    assert_eq!(ls.grip_depth_mm, Some(25.0));
    assert_eq!(ls.jaw_face_z_mm, Some(-95.0));
    assert_eq!(ls.bar_stickout_mm, Some(98.5));
    assert_eq!(ls.safe_index_dia_mm, 180.0);
    assert_eq!(ls.safe_index_z_mm, 50.0);
    assert_eq!(ls.g50_max_spindle_rpm, 2500.0);
    assert_eq!(ls.work_offset, "G54");
    assert_eq!(ls.z_zero_face, "finished_front_face");

    // Turret tool crib
    assert_eq!(card.tools.len(), 7);
    let od_rough = card.tools.iter().find(|t| t.name == "od_rough").expect("od_rough");
    assert_eq!(od_rough.insert.as_deref(), Some("CNMG120408"));
    assert_eq!(od_rough.hand.as_deref(), Some("right"));
    assert_eq!(od_rough.nose_radius_mm, Some(0.8));
    assert_eq!(od_rough.max_css_m_min, Some(180.0));
    assert!(od_rough.max_feed_mm_rev.is_some());

    // Lathe inspection checkpoints
    assert!(card.inspection_checkpoints.iter().any(|c| c.category == "turned_od"));
    assert!(card.inspection_checkpoints.iter().any(|c| c.category == "turned_id"));
    assert!(card.inspection_checkpoints.iter().any(|c| c.category == "groove"));
    assert!(card.inspection_checkpoints.iter().any(|c| c.category == "thread"));
    assert!(card.inspection_checkpoints.iter().any(|c| c.category == "part_length"));

    let md = card.render_markdown();
    assert!(md.contains("## Lathe Pre-Flight Checklist & Machine Setup"));
    assert!(md.contains("## Turret Tool Crib (Station List)"));
    assert!(md.contains("Jaw Grip Depth: `25.0 mm`"));
    assert!(md.contains("Bar Stickout: `98.5 mm`"));
    assert!(md.contains("Safe Index `(X Ø180.0 mm, Z 50.0 mm)`"));
    assert!(md.contains("G50 S2500"));
    assert!(md.contains("`G54` (`Z0 = finished_front_face`)"));

    let txt = card.render_plain_text();
    assert!(txt.contains("--- LATHE PRE-FLIGHT CHECKLIST & MACHINE SETUP ---"));
    assert!(txt.contains("--- TURRET TOOL CRIB (STATION LIST) ---"));
    assert!(txt.contains("G50 S2500"));

    // JSON round-trip
    let json = serde_json::to_string_pretty(&card).expect("serialize lathe card");
    let rt: PreFlightSetupCard = serde_json::from_str(&json).expect("deserialize lathe card");
    assert_eq!(rt.lathe.as_ref().unwrap().bar_stickout_mm, Some(98.5));

    // 2. Tailstock shaft on Haas ST-20 (chuck_size_mm + active tailstock engage/retract)
    let ts_card = compile_example("examples/tailstock_shaft_lathe.cnc", "haas_st20");
    let ts_lc = ts_card.lathe.as_ref().expect("lathe card");
    assert!(ts_lc.tailstock.used_in_program);
    assert_eq!(ts_lc.tailstock.center_z_mm, Some(8.0));
    assert_eq!(ts_lc.tailstock.engage_code.as_deref(), Some("M21"));
    assert_eq!(ts_lc.tailstock.retract_code.as_deref(), Some("M22"));
    assert!(ts_lc.tailstock.actions.contains(&"engage".to_string()));
    assert!(ts_lc.tailstock.actions.contains(&"retract".to_string()));
    let ts_ls = ts_card.setups[0].lathe.as_ref().unwrap();
    assert_eq!(ts_ls.g50_max_spindle_rpm, 2800.0);
    assert_eq!(ts_ls.grip_depth_mm, Some(28.0));
    assert!(ts_card.render_markdown().contains("Tailstock Live-Center Z"));
}

#[test]
fn mill5_setup_card_emits_limits_riser_clearance_rtcp_and_clamp_codes() {
    // 1. Head-Table B/C with explicit riser_height
    let rib = compile_example("examples/aerospace_rib_head_table_mill5.cnc", "fanuc_5axis");
    assert_eq!(rib.flavor, "mill_5axis");
    assert!(rib.lathe.is_none());
    assert!(rib.mill_turn.is_none());

    let m5 = rib.mill_5axis.as_ref().expect("mill_5axis card");
    assert_eq!(m5.kinematics_archetype, "head_table_bc");
    assert_eq!(m5.rtcp_code.as_deref(), Some("G43.4"));
    assert_eq!(m5.work_plane_code.as_deref(), Some("G68.2"));
    assert_eq!(m5.rotary_clamp_mcode.as_deref(), Some("M10"));
    assert_eq!(m5.rotary_unclamp_mcode.as_deref(), Some("M11"));
    assert_eq!(m5.clearance_sphere_rad_mm, Some(145.0));
    assert!(m5.uses_indexed_planes);
    assert!(!m5.uses_simultaneous_rtcp);
    assert!(!m5.rtcp_checklist.is_empty());
    let b_lim = m5.b_limits_deg.as_ref().expect("B limits");
    assert_eq!((b_lim.min_deg, b_lim.max_deg), (-110.0, 110.0));

    let su = rib.setups[0].mill_5axis.as_ref().expect("mill_5axis setup card");
    assert_eq!(su.riser_height_mm, Some(44.0));
    assert_eq!(su.stack_height_above_table_mm, Some(98.0));
    assert!(su.remaining_z_travel_mm.is_some_and(|r| r > 400.0));
    assert!(su.table_clearance_summary.contains("Riser 44.0 mm"));
    assert_eq!(su.work_planes.len(), 4);

    let md = rib.render_markdown();
    assert!(md.contains("## 5-Axis Kinematics, Limits & RTCP Pre-Flight Checklist"));
    assert!(md.contains("G43.4"));
    assert!(md.contains("G68.2"));
    assert!(md.contains("Unclamp `M11` / Clamp `M10`"));
    assert!(md.contains("Riser / Fixture vs Table Clearance"));
    assert!(md.contains("Indexed 3+2 Work Planes"));

    let txt = rib.render_plain_text();
    assert!(txt.contains("--- 5-AXIS KINEMATICS, LIMITS & RTCP CHECKLIST ---"));
    assert!(txt.contains("Clr Sphere : 145.0 mm"));

    // 2. Simultaneous RTCP + dual rotary brakes on Haas UMC-750
    let imp = compile_example("examples/impeller_hub_tube_mill5.cnc", "haas_umc750");
    let imp_m5 = imp.mill_5axis.as_ref().expect("mill_5axis card");
    assert!(imp_m5.uses_simultaneous_rtcp);
    assert!(imp_m5.uses_indexed_planes);
    assert_eq!(imp_m5.rtcp_code.as_deref(), Some("G234"));
    assert_eq!(imp_m5.work_plane_code.as_deref(), Some("G254"));
    assert_eq!(imp_m5.c_axis_clamp_mcode.as_deref(), Some("M12"));
    assert_eq!(imp_m5.c_axis_unclamp_mcode.as_deref(), Some("M13"));
    let imp_md = imp.render_markdown();
    assert!(imp_md.contains("Simultaneous RTCP: `yes`"));
    assert!(imp_md.contains("C-Axis: `M13` / `M12`"));

    let json = serde_json::to_string_pretty(&imp).expect("serialize 5-axis card");
    let rt: PreFlightSetupCard = serde_json::from_str(&json).expect("deserialize 5-axis card");
    assert!(rt.mill_5axis.as_ref().unwrap().uses_simultaneous_rtcp);
}

#[test]
fn mill_turn_setup_card_emits_handoff_c_brake_b_clearance_crib_and_chuck() {
    // 1. Mazak INTEGREX i-200ST
    let mazak = compile_example("examples/drive_hub_integrex_i200st.cnc", "mazak_integrex_i200st");
    assert_eq!(mazak.flavor, "mill_turn");
    assert!(mazak.lathe.is_none());
    assert!(mazak.mill_5axis.is_none());

    let mt = mazak.mill_turn.as_ref().expect("mill_turn card");
    assert!(mt.has_sub_spindle);
    assert_eq!(mt.main_chuck_type.as_deref(), Some("hard_3jaw"));
    assert_eq!(mt.c_axis_clamp_mcode.as_deref(), Some("M210"));
    assert_eq!(mt.c_axis_unclamp_mcode.as_deref(), Some("M212"));
    assert_eq!(mt.clearance_sphere_rad_mm, Some(150.0));
    assert!(mt.b_axis_angles_deg.contains(&90.0));
    assert!(mt.b_axis_angles_deg.contains(&45.0));
    assert!(mt.b_axis_angles_deg.contains(&0.0));
    assert!(!mt.b_axis_clearance_notes.is_empty());
    assert_eq!(mt.handoffs.len(), 1);
    let h = &mt.handoffs[0];
    assert_eq!(h.part_off_tool, "cutoff");
    assert_eq!(h.part_off_z_mm, -80.0);
    assert_eq!(h.sub_grip_len_mm, 20.0);
    assert_eq!(h.sync_rpm, 800.0);
    assert_eq!(h.sub_work_offset, "G55");

    // Turret + live-tool crib
    assert!(mazak
        .tools
        .iter()
        .any(|t| t.tool_mode.as_deref() == Some("turning")));
    assert!(mazak
        .tools
        .iter()
        .any(|t| t.tool_mode.as_deref() == Some("live_milling")));
    assert!(mazak
        .tools
        .iter()
        .any(|t| t.spindle_side.as_deref().is_some_and(|s| s.contains("sub"))));

    let md = mazak.render_markdown();
    assert!(md.contains("## Mill-Turn Kinematics, C-Axis, B-Axis & Sub-Spindle Setup"));
    assert!(md.contains("## Turret & Live-Tool Crib"));
    assert!(md.contains("C-Axis Brake / Clamp M-Codes"));
    assert!(md.contains("Unclamp `M212` / Clamp `M210`"));
    assert!(md.contains("Main / Sub-Spindle Handoff"));
    assert!(md.contains("B-Axis Head Clearances"));

    let txt = mazak.render_plain_text();
    assert!(txt.contains("--- MILL-TURN KINEMATICS, C-AXIS, B-AXIS & SUB-SPINDLE ---"));
    assert!(txt.contains("--- TURRET & LIVE-TOOL CRIB ---"));

    // 2. Okuma MULTUS U3000 (declares chuck_size_mm = 254.0 and M146/M147 C-axis brakes)
    let okuma = compile_example("examples/drive_hub_integrex_i200st.cnc", "okuma_multus_u3000");
    let omt = okuma.mill_turn.as_ref().expect("okuma mill_turn card");
    assert_eq!(omt.chuck_size_mm, Some(254.0));
    assert_eq!(omt.c_axis_clamp_mcode.as_deref(), Some("M147"));
    assert_eq!(omt.c_axis_unclamp_mcode.as_deref(), Some("M146"));
    assert!(okuma.render_markdown().contains("254.0 mm"));

    let json = serde_json::to_string_pretty(&okuma).expect("serialize mill_turn card");
    let rt: PreFlightSetupCard = serde_json::from_str(&json).expect("deserialize mill_turn card");
    assert_eq!(rt.mill_turn.as_ref().unwrap().chuck_size_mm, Some(254.0));
}

#[test]
fn mill3_setup_card_output_remains_unchanged_without_flavor_extensions() {
    let card = compile_example("examples/mocha01_bedplate_multistage_mill3.cnc", "mitsubishi_m80");
    assert_eq!(card.flavor, "mill_3axis");
    assert!(card.lathe.is_none());
    assert!(card.mill_5axis.is_none());
    assert!(card.mill_turn.is_none());
    assert!(card.stock.stickout_mm.is_none());
    assert!(card.stock.across_flats_mm.is_none());
    assert!(card
        .setups
        .iter()
        .all(|s| s.lathe.is_none() && s.mill_5axis.is_none() && s.mill_turn.is_none()));
    assert!(card.tools.iter().all(|t| {
        t.insert.is_none()
            && t.hand.is_none()
            && t.tool_mode.is_none()
            && t.spindle_side.is_none()
            && t.max_css_m_min.is_none()
            && t.max_feed_mm_rev.is_none()
    }));

    let json = serde_json::to_string_pretty(&card).expect("serialize 3-axis card");
    assert!(!json.contains("\"lathe\""));
    assert!(!json.contains("\"mill_5axis\""));
    assert!(!json.contains("\"mill_turn\""));
    assert!(!json.contains("\"stickout_mm\""));
    assert!(!json.contains("\"tool_mode\""));

    let md = card.render_markdown();
    assert!(md.contains("## Tool Crib & Minimum Stickout"));
    assert!(!md.contains("## Lathe Pre-Flight"));
    assert!(!md.contains("## 5-Axis Kinematics"));
    assert!(!md.contains("## Mill-Turn Kinematics"));
    assert!(!md.contains("## Turret"));

    let txt = card.render_plain_text();
    assert!(txt.contains("--- TOOL CRIB & MINIMUM STICKOUT ---"));
    assert!(!txt.contains("--- LATHE PRE-FLIGHT"));
    assert!(!txt.contains("--- 5-AXIS KINEMATICS"));
    assert!(!txt.contains("--- MILL-TURN KINEMATICS"));
}
