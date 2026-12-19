use clearnc::machines::{
    custom_machines, load_machine_from_json, register_custom_machine,
    register_custom_machine_from_json, resolve_machine, resolve_machine_for_flavor,
    resolve_machine_for_flavor_with_custom, resolve_machine_with_custom, ControllerDialect,
    MachineOptions, MachineProfile,
};

#[test]
fn machine_options_structured_fields_roundtrip_and_defaults() {
    let opts = MachineOptions::default();
    assert!(opts.high_speed_mode.is_none());
    assert!(opts.rigid_tap_mode.is_none());
    assert!(opts.tsc_bar.is_none());
    assert!(opts.probe_macro_dialect.is_none());
    assert!(opts.bar_feeder_mcode.is_none());

    let json = r#"{
        "high_speed_mode": "G05.1 Q1",
        "rigid_tap_mode": "fanuc_m29",
        "tsc_bar": 70.0,
        "probe_macro_dialect": "renishaw_inspection_plus",
        "bar_feeder_mcode": "M68"
    }"#;
    let parsed: MachineOptions = serde_json::from_str(json).expect("partial MachineOptions JSON");
    assert_eq!(parsed.high_speed_mode.as_deref(), Some("G05.1 Q1"));
    assert_eq!(parsed.rigid_tap_mode.as_deref(), Some("fanuc_m29"));
    assert_eq!(parsed.tsc_bar, Some(70.0));
    assert_eq!(
        parsed.probe_macro_dialect.as_deref(),
        Some("renishaw_inspection_plus")
    );
    assert_eq!(parsed.bar_feeder_mcode.as_deref(), Some("M68"));
    assert!(!parsed.emit_g52_reset);

    let re = serde_json::to_string(&parsed).expect("serialize");
    let round: MachineOptions = serde_json::from_str(&re).expect("reparse");
    assert_eq!(parsed, round);
}

#[test]
fn load_and_register_custom_json_machine_profiles() {
    let custom_mill3_json = r#"{
        "id": "shop_custom_vmc_fp1",
        "manufacturer": "ShopWorks",
        "model": "VMC-1000HS",
        "flavor": "mill_3axis",
        "dialect": "fanuc_iso",
        "kinematics": {
            "archetype": "vmc_3axis",
            "x_travel_mm": 1020.0,
            "y_travel_mm": 540.0,
            "z_travel_mm": 560.0,
            "max_spindle_rpm": 15000,
            "taper": "CAT40",
            "has_sub_spindle": false
        },
        "options": {
            "high_speed_mode": "G05.1 Q1",
            "rigid_tap_mode": "fanuc_m29",
            "tsc_bar": 40.0,
            "probe_macro_dialect": "renishaw_inspection_plus"
        }
    }"#;

    let loaded = load_machine_from_json(custom_mill3_json).expect("load_machine_from_json");
    assert_eq!(loaded.id, "shop_custom_vmc_fp1");
    assert_eq!(loaded.name, "ShopWorks VMC-1000HS");
    assert_eq!(loaded.controller_display, "FANUC ISO");
    assert_eq!(loaded.file_extension, ".nc");
    assert_eq!(loaded.options.tsc_bar, Some(40.0));
    assert_eq!(
        loaded.options.high_speed_mode.as_deref(),
        Some("G05.1 Q1")
    );

    register_custom_machine(loaded.clone()).expect("register_custom_machine");
    let resolved = resolve_machine_with_custom("shop_custom_vmc_fp1").expect("resolve custom");
    assert_eq!(resolved, loaded);
    assert!(resolve_machine("shop_custom_vmc_fp1").is_none());

    let by_flavor = resolve_machine_for_flavor_with_custom("shop_custom_vmc_fp1", "mill_3axis")
        .expect("resolve custom for flavor");
    assert_eq!(by_flavor.id, "shop_custom_vmc_fp1");
    assert!(resolve_machine_for_flavor_with_custom("shop_custom_vmc_fp1", "lathe").is_err());

    // Also test register_custom_machine_from_json with a custom lathe profile + bar_feeder_mcode
    let custom_lathe_json = r#"{
        "id": "shop_custom_lathe_fp2",
        "manufacturer": "ShopTurn",
        "model": "L-250",
        "flavor": "lathe",
        "dialect": "syntec_turn",
        "kinematics": {
            "archetype": "lathe_2axis",
            "x_travel_mm": 220.0,
            "y_travel_mm": 0.0,
            "z_travel_mm": 550.0,
            "max_spindle_rpm": 4500,
            "taper": "VDI40",
            "has_sub_spindle": false
        },
        "options": {
            "bar_feeder_mcode": "M68",
            "tsc_bar": 20.0
        }
    }"#;
    let lathe_prof: MachineProfile =
        register_custom_machine_from_json(custom_lathe_json).expect("register custom lathe");
    assert_eq!(lathe_prof.dialect, ControllerDialect::SyntecTurn);
    assert_eq!(lathe_prof.options.bar_feeder_mcode.as_deref(), Some("M68"));
    assert!(custom_machines()
        .iter()
        .any(|m| m.id == "shop_custom_lathe_fp2"));
    assert!(resolve_machine_for_flavor("shop_custom_lathe_fp2", "lathe").is_ok());

    // Reject invalid tsc_bar and missing required lathe/5x limits
    let invalid_tsc_json = r#"{
        "id": "bad_tsc_vmc",
        "manufacturer": "ShopWorks",
        "model": "Bad",
        "flavor": "mill_3axis",
        "dialect": "fanuc_iso",
        "kinematics": {
            "archetype": "vmc_3axis",
            "x_travel_mm": 500.0,
            "y_travel_mm": 400.0,
            "z_travel_mm": 400.0,
            "max_spindle_rpm": 10000,
            "taper": "BT40",
            "has_sub_spindle": false
        },
        "options": { "tsc_bar": -5.0 }
    }"#;
    assert!(load_machine_from_json(invalid_tsc_json).is_err());
}
