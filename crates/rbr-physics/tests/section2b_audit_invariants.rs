//! Phase 5 Section 2b regression & property-based invariant suite for `rbr-physics`
//! (drivetrain, engine/turbo/ALS, active/viscous/spool diffs, brakes, thermal ODEs,
//! damage/wear/hydrolock/puncture lifecycle, and setup/config parity).

use std::path::Path;

use glam::Vec3;
use proptest::prelude::*;
use rbr_formats::{
    lsp::LspDocument,
    setup::{CarSetupDoc, CarSetupRanges},
};
use rbr_physics::{
    ActiveDiffMap, BrakeFadeConfig, BrakeThermalWheelConfig, CarInputs, CarPhysicsConfig, DiffType,
    DrivetrainType, FIXED_DT, PowertrainState, PowertrainStepInput, StageSurface, TyreCompound,
    TyrePunctureState, VehicleDamageState, VehicleSim, WheelId, evaluate_brake_temp_cof,
    evaluate_engine_torque_full, flat_test_stage, isa_atmosphere, step_brakes_and_thermal,
    step_powertrain,
};

fn parse_doc(text: &str) -> LspDocument {
    LspDocument::parse_str(text).expect("valid LSP")
}

fn minimal_cfg(common: &str, range: Option<&str>, setup: Option<&str>) -> CarPhysicsConfig {
    let common_doc = parse_doc(common);
    let empty_surf = parse_doc("((\"PhysicsEngine\"))");
    let range_doc = range.map(parse_doc);
    let setup_doc = setup.map(parse_doc);
    CarPhysicsConfig::from_documents(
        "Section2bTest".into(),
        StageSurface::Gravel,
        &common_doc,
        &empty_surf,
        range_doc.as_ref(),
        setup_doc.as_ref(),
    )
    .expect("minimal CarPhysicsConfig")
}

fn base_cfg() -> CarPhysicsConfig {
    minimal_cfg("((\"PhysicsEngine\"))", None, None)
}

#[test]
fn call_for_help_preserves_persistent_damage_wear_and_campaign_restart_restores_baseline() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);
    let mut sim = VehicleSim::new(
        cfg.clone(),
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );

    // Frame-0 solver/snapshot alignment: fresh cool clutch fade is 0.0 (not 1.0).
    assert_eq!(sim.powertrain.clutch_thermal_fade, 0.0);
    assert_eq!(sim.state.clutch_thermal_fade, 0.0);
    assert_eq!(sim.state.clutch_engagement, sim.powertrain.clutch_engagement);

    // Campaign incoming damage baseline.
    let incoming = VehicleDamageState {
        engine_health: 0.78,
        radiator_damage: 0.25,
        oil_level: 0.85,
        gearbox_health: 0.82,
        ..VehicleDamageState::default()
    };
    sim.set_stage_start_damage(incoming);
    assert!((sim.state.gearbox_health - 0.82).abs() < 1e-6);
    assert!((sim.state.oil_level - 0.85).abs() < 1e-6);

    // Accumulate mid-stage damage, hydrolock, brake wear, coolant heat, and puncture.
    let crashed = VehicleDamageState {
        engine_health: 0.42,
        cylinder_damage: [0.35, 0.35, 0.35, 0.35],
        oil_level: 0.53,
        oil_sump_damage: 0.40,
        gearbox_health: 0.48,
        clutch_health: 0.55,
        hydrolocked: true,
        ..incoming
    };
    sim.set_damage(crashed);
    assert!(sim.state.hydrolocked, "set_damage must immediately publish hydrolocked");
    assert!(sim.state.stalled, "hydrolocked damage must immediately latch stalled");
    assert!((sim.state.gearbox_health - 0.48).abs() < 1e-6);

    sim.powertrain.brake_wear[1] = 42_000.0;
    sim.powertrain.engine_coolant_temp_k = 415.0;
    sim.powertrain.water_intake_load = 0.85;
    sim.inflict_puncture(WheelId::FrontLeft, true);
    sim.change_punctured_wheels().expect("stopped spare swap succeeds");
    sim.inflict_puncture(WheelId::FrontRight, true);
    sim.step_fixed_once(&stage, CarInputs::default());
    let time_before = sim.state.sim_time_s;
    let dmg_before_help = sim.damage();
    let coolant_before_help = sim.powertrain.engine_coolant_temp_k;
    let water_before_help = sim.powertrain.water_intake_load;
    assert!(time_before > 0.0);

    // Call-for-Help (`reset_sim_time = false`) must preserve damage, wear, temps, spares, punctures,
    // and keep a hydrolocked engine dead/stalled.
    sim.reset_to_pose(&stage, Vec3::new(1.0, -5.0, 0.0), Vec3::NEG_Y, false);
    assert_eq!(sim.state.sim_time_s, time_before);
    assert_eq!(sim.state.spare_wheels_remaining, 1);
    assert_eq!(sim.state.wheels[1].puncture_state, TyrePunctureState::Flat);
    assert!(sim.damage().hydrolocked);
    assert!(sim.state.hydrolocked);
    assert!(sim.powertrain.stalled);
    assert!(sim.state.stalled);
    assert_eq!(sim.powertrain.engine_omega, 0.0);
    assert!((sim.damage().engine_health - dmg_before_help.engine_health).abs() < 1e-6);
    assert!((sim.damage().gearbox_health - dmg_before_help.gearbox_health).abs() < 1e-6);
    assert!((sim.powertrain.brake_wear[1] - 42_000.0).abs() < 1e-3);
    assert!((sim.powertrain.engine_coolant_temp_k - coolant_before_help).abs() < 1e-4);
    assert!((sim.powertrain.water_intake_load - water_before_help).abs() < 1e-6);

    // Full stage restart (`reset`) must restore the INCOMING campaign baseline (neither pristine nor crashed).
    sim.reset(&stage);
    assert_eq!(sim.state.sim_time_s, 0.0);
    assert_eq!(sim.state.spare_wheels_remaining, 2);
    assert_eq!(sim.state.wheels[1].puncture_state, TyrePunctureState::Intact);
    assert!(!sim.damage().hydrolocked);
    assert!((sim.damage().engine_health - incoming.engine_health).abs() < 1e-6);
    assert!((sim.damage().radiator_damage - incoming.radiator_damage).abs() < 1e-6);
    assert!((sim.damage().oil_level - incoming.oil_level).abs() < 1e-6);
    assert!((sim.damage().gearbox_health - incoming.gearbox_health).abs() < 1e-6);
    assert!((sim.state.gearbox_health - incoming.gearbox_health).abs() < 1e-6);
}

#[test]
fn starter_active_snapshot_matches_solver_for_auto_and_oilless_cranking() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);
    let mut sim = VehicleSim::new(
        cfg,
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );

    // Automatic crank on stalled healthy engine: both solver and published state report active.
    sim.powertrain.engine_omega = 0.0;
    sim.powertrain.stalled = true;
    sim.powertrain.low_rpm_steps = 120;
    sim.step_fixed_once(&stage, CarInputs::default());
    assert!(sim.powertrain.starter_active);
    assert_eq!(sim.state.starter_active, sim.powertrain.starter_active);

    // Pressing manual starter on an oilless (dead) engine: solver refuses crank, snapshot matches `false`.
    sim.set_damage(VehicleDamageState {
        oil_level: 0.0,
        ..VehicleDamageState::default()
    });
    sim.powertrain.stalled = true;
    sim.step_fixed_once(
        &stage,
        CarInputs {
            ignition_starter: true,
            manual_clutch: true,
            ..CarInputs::default()
        },
    );
    assert!(!sim.powertrain.starter_active);
    assert!(!sim.state.starter_active);
}

#[test]
fn unified_gear_admission_cancels_shifts_and_locks_out_reverse_once_per_attempt() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);

    // 1. Cancel pending shift back to current gear BEFORE disengagement -> immediate clean cancel.
    let mut pt = PowertrainState::new(&cfg);
    let mut dmg = VehicleDamageState::default();
    pt.request_shift(3);
    assert_eq!((pt.current_gear, pt.target_gear, pt.gear_engaged), (2, 3, true));
    pt.request_shift(2);
    assert_eq!((pt.current_gear, pt.target_gear, pt.gear_engaged), (2, 2, true));

    // 2. Cancel pending shift back to current gear AFTER disengagement -> re-engages current gear cleanly.
    pt.request_shift(3);
    for _ in 0..10 {
        let _ = step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            PowertrainStepInput {
                auto_clutch: false,
                clutch: 1.0,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
    }
    assert!(!pt.gear_engaged, "should be in neutral disengagement window");
    pt.request_shift(2);
    for _ in 0..40 {
        let _ = step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            PowertrainStepInput {
                auto_clutch: false,
                clutch: 1.0,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
    }
    assert_eq!((pt.current_gear, pt.target_gear, pt.gear_engaged), (2, 2, true));

    // 3. Held direct_gear=Some(0) at 12 m/s charges crunch ONCE (0.92), not repeatedly to 0.15!
    let mut pt_rev = PowertrainState::new(&cfg);
    let mut dmg_rev = VehicleDamageState::default();
    let held_rev = PowertrainStepInput {
        direct_gear: Some(0),
        car_speed_mps: 12.0,
        dt: FIXED_DT,
        ..PowertrainStepInput::default()
    };
    for tick in 1..=30 {
        let _ = step_powertrain(&cfg, &mut pt_rev, &mut dmg_rev, held_rev);
        if tick == 1 {
            assert!(pt_rev.last_shift_crunched);
        } else {
            assert!(!pt_rev.last_shift_crunched, "held rejected reverse must not re-charge on tick {tick}");
        }
        assert_eq!(pt_rev.current_gear, 1);
    }
    assert!(
        (dmg_rev.gearbox_health - 0.92).abs() < 1e-5,
        "held reverse should charge exactly -0.08 once (got {})",
        dmg_rev.gearbox_health
    );

    // 4. Queued select_gear(0) at 12 m/s enforces the exact same Reverse lockout!
    let mut sim = VehicleSim::new(
        cfg.clone(),
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    sim.state.forward_speed_mps = 12.0;
    sim.select_gear(0);
    assert_eq!(sim.state.target_gear, 1, "select_gear(0) at 12 m/s must drop to Neutral");
    assert_eq!(sim.state.gear_idx, 1);
    assert!((sim.damage().gearbox_health - 0.92).abs() < 1e-5);
    assert!(sim.state.last_shift_crunched);

    // 5. Single unclutched H-shift charges crunch at most once (not again at engagement completion).
    let mut pt_h = PowertrainState::new(&cfg);
    let mut dmg_h = VehicleDamageState::default();
    pt_h.engine_omega = 500.0;
    let mut crunches = 0usize;
    for _ in 0..45 {
        let _ = step_powertrain(
            &cfg,
            &mut pt_h,
            &mut dmg_h,
            PowertrainStepInput {
                direct_gear: Some(3),
                auto_clutch: false,
                clutch: 0.0,
                wheel_omega: [0.0; 4],
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
        if pt_h.last_shift_crunched {
            crunches += 1;
        }
    }
    assert_eq!(pt_h.current_gear, 3);
    assert!(pt_h.gear_engaged);
    assert_eq!(crunches, 1, "single unclutched H-shift must charge crunch once, not twice");
}

#[test]
fn invalid_numeric_inputs_are_rejected_without_panic_or_poisoning() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);
    let mut sim = VehicleSim::new(
        cfg.clone(),
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );

    // NaN weather must not poison ambient offset or cause a panic on the next tick.
    sim.set_weather_conditions(f32::NAN, f32::NAN);
    sim.step_fixed_once(&stage, CarInputs::default());
    assert!(sim.state.cog_pos_phys.is_finite());

    // NaN / negative / infinite frame_dt must not poison accumulator.
    let t0 = sim.state.sim_time_s;
    sim.update(&stage, CarInputs::default(), f32::NAN);
    sim.update(&stage, CarInputs::default(), -0.02);
    sim.update(&stage, CarInputs::default(), f32::INFINITY);
    assert_eq!(sim.state.sim_time_s, t0);
    sim.update(&stage, CarInputs::default(), 0.04);
    assert!(sim.state.sim_time_s > t0, "valid update after NaN must advance sim time");

    // step_fixed with dt <= 0 / NaN / Inf must be no-ops without panicking.
    let pos_before = sim.state.cog_pos_phys;
    for bad_dt in [0.0, -0.01, f32::NAN, f32::INFINITY] {
        sim.step_fixed(&stage, CarInputs::default(), bad_dt);
        assert_eq!(sim.state.cog_pos_phys, pos_before);
        assert!(sim.state.sim_time_s.is_finite());
    }

    // step_powertrain with dt <= 0 / NaN / Inf does not advance shift/stall state; NaN altitude does not panic.
    let mut pt = PowertrainState::new(&cfg);
    let mut dmg = VehicleDamageState::default();
    pt.request_shift(3);
    pt.engine_omega = 20.0;
    for bad_dt in [0.0, -0.01, f32::NAN, f32::INFINITY] {
        let out = step_powertrain(
            &cfg,
            &mut pt,
            &mut dmg,
            PowertrainStepInput {
                dt: bad_dt,
                ..PowertrainStepInput::default()
            },
        );
        assert!(out.engine_omega.is_finite());
        assert_eq!(pt.shift_timer_s, 0.0);
        assert_eq!(pt.low_rpm_steps, 0);
    }
    let out_nan_alt = step_powertrain(
        &cfg,
        &mut pt,
        &mut dmg,
        PowertrainStepInput {
            altitude_m: f32::NAN,
            ambient_temp_offset_k: f32::NAN,
            throttle: f32::NAN,
            brake: f32::NAN,
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    assert!(out_nan_alt.engine_omega.is_finite());
    assert!(out_nan_alt.wheel_drive_torque.iter().all(|v| v.is_finite()));
    assert!(out_nan_alt.wheel_brake_torque_max.iter().all(|v| v.is_finite()));

    // step_brakes_and_thermal with NaN / 1550 K ambient never panics.
    for bad_amb in [f32::NAN, f32::INFINITY, 1550.0, -50.0] {
        let mut pt_b = PowertrainState::new(&cfg);
        let tq = step_brakes_and_thermal(&cfg, &mut pt_b, [50.0; 4], 20.0, bad_amb, 1.0, 0.0, FIXED_DT);
        assert!(tq.iter().all(|v| v.is_finite()));
        assert!(pt_b.brake_surf_temp_k.iter().all(|v| v.is_finite()));
    }

    // 1e40 finite f64 values in .lsp must NOT narrow to f32::INFINITY or NaN downstream!
    let huge_cfg = minimal_cfg(
        r#"(("PhysicsEngine" DefManager (("Car" ("CAR_ROOT"
            Engine ("E" MaxTorque_NGP 1e40)
            Drive ("D" MaxBrakePressureFront 1e40 GearBoxInertiaOut 1e40))))))"#,
        None,
        None,
    );
    assert!(huge_cfg.engine.max_torque_nm.is_finite());
    assert!(huge_cfg.drive.max_brake_pressure_front.is_finite());
    assert!(huge_cfg.drive.gearbox_inertia_out.is_finite());
    let mut pt_h = PowertrainState::new(&huge_cfg);
    let mut dmg_h = VehicleDamageState::default();
    let out_h = step_powertrain(
        &huge_cfg,
        &mut pt_h,
        &mut dmg_h,
        PowertrainStepInput {
            auto_clutch: false,
            brake: 1.0,
            wheel_omega: [50.0; 4],
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    assert!(out_h.engine_omega.is_finite());
    assert!(out_h.wheel_drive_torque.iter().all(|v| v.is_finite()));
    assert!(out_h.wheel_brake_torque_max.iter().all(|v| v.is_finite()));
}

#[test]
fn brake_thermal_large_dt_cools_monotonically_and_stopped_engine_does_not_heat() {
    let mut cfg = base_cfg();
    for w in &mut cfg.wheels {
        w.brake_thermal = BrakeThermalWheelConfig {
            mass_kg: 1.6,
            conv_factor: 120.0,
            layer_mass_pct: 0.03,
            spec_heat: 250.0,
            heat_abs_ratio: 0.75,
            plate_area: 0.25,
            vent_area: 0.30,
            int_convec: 5000.0,
        };
    }
    let mut pt = PowertrainState::new(&cfg);
    pt.brake_surf_temp_k = [550.0; 4];
    pt.brake_core_temp_k = [500.0; 4];
    let mut prev_surf = 550.0f32;
    for _ in 0..8 {
        let _ = step_brakes_and_thermal(&cfg, &mut pt, [250.0; 4], 80.0, 293.15, 0.0, 0.0, 0.05);
        assert!(
            pt.brake_surf_temp_k[0] <= prev_surf + 1e-4 && pt.brake_surf_temp_k[0] >= 293.15,
            "unbraked light rotor at dt=0.05 must cool monotonically (prev={prev_surf}, now={})",
            pt.brake_surf_temp_k[0]
        );
        prev_surf = pt.brake_surf_temp_k[0];
    }

    // Stopped, non-firing engine must NOT heat up from bogus 3.5 kW idle heat.
    let mut pt_cold = PowertrainState::new(&cfg);
    let mut dmg = VehicleDamageState::default();
    pt_cold.engine_omega = 0.0;
    pt_cold.stalled = true;
    pt_cold.engine_temp_k = 320.0;
    pt_cold.engine_coolant_temp_k = 320.0;
    pt_cold.radiator_coolant_temp_k = 320.0;
    let _ = step_powertrain(
        &cfg,
        &mut pt_cold,
        &mut dmg,
        PowertrainStepInput {
            auto_clutch: false,
            clutch: 1.0,
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    assert!(
        pt_cold.engine_temp_k <= 320.0,
        "stopped stalled engine must not heat above 320 K (got {})",
        pt_cold.engine_temp_k
    );
}

#[test]
fn setup_serialization_preserves_exact_thresholds_and_enforces_gear_roles_and_parity() {
    // 1. Lossless threshold round-trip immediately inside 0 and 1.
    let orig = CarSetupDoc {
        center_diff_handbrake_release: 0.99996,
        left_foot_brake_threshold: 0.00004,
        engine_features_ngp: 0x101,
        ..CarSetupDoc::default()
    };
    let reparsed = CarSetupDoc::from_lsp(&parse_doc(&orig.to_lsp_string()), "rt").unwrap();
    assert!(reparsed.center_diff_handbrake_release < 1.0);
    assert_eq!(reparsed.center_diff_handbrake_release, 0.99996);
    assert!(reparsed.left_foot_brake_threshold > 0.0);
    assert_eq!(reparsed.left_foot_brake_threshold, 0.00004);
    assert_eq!(reparsed.engine_features_ngp, 0x101);

    // 2. Integer overflow saturation & finite speed knot guard parity between CarSetupDoc and CarPhysicsConfig.
    let malformed = r#"(("CarSetup"
        Drive (":-D" GearId3 4294967300 FinalDriveId 4294967305 MaxBrakePressureFront 0.0 MaxBrakePressureRear 15000000.0)
        Engine (":-D" Features_NGP 4294967297)
        VehicleControlUnit (":-D" CenterDiffThrottle_00 0.12 CenterSpeedMapVelocity_01 1e40)))"#;
    let setup_doc = CarSetupDoc::from_lsp(&parse_doc(malformed), "malformed").unwrap();
    assert_eq!(setup_doc.gear_ids[3], u32::MAX);
    assert_eq!(setup_doc.final_drive_id, u32::MAX);
    assert_eq!(setup_doc.engine_features_ngp, u32::MAX);
    assert!(setup_doc.center_diff_speed_vel[1].is_finite());
    assert_eq!(setup_doc.center_diff_throttle[10], 0.0, "sparse VCU block defaults absent knots to 0.0");

    let cfg_direct = minimal_cfg("((\"PhysicsEngine\"))", None, Some(malformed));
    assert_eq!(cfg_direct.drive.center_diff.active_map.throttle_lock[10], 0.0);
    assert!(cfg_direct.drive.center_diff.active_map.speed_knots_mps[1].is_finite());
    assert_eq!(cfg_direct.drive.max_brake_pressure_front, 0.0);
    assert_eq!(cfg_direct.drive.max_brake_pressure_rear, CarSetupRanges::default().rear_brake_pressure.max);

    // Zero brake pressure produces zero footbrake torque.
    let mut pt = PowertrainState::new(&cfg_direct);
    let tq = step_brakes_and_thermal(&cfg_direct, &mut pt, [40.0; 4], 20.0, 293.15, 1.0, 0.0, FIXED_DT);
    assert_eq!(tq[0], 0.0);
    assert_eq!(tq[1], 0.0);

    // 3. Real shipped Citroen C3 R5 gear-role validation, LFB common.lsp default, and Fiat 126 / Aston thermal fidelity.
    let c3_dir = Path::new("../../out/rbr_game/Physics/Citroen C3 R5");
    if c3_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let common = load(&c3_dir.join("common.lsp"));
        let surf = load(&c3_dir.join("gravel.lsp"));
        let ranges = load(&c3_dir.join("r_gravel.lsp"));
        let setup_d = load(&c3_dir.join("setups/d_gravel.lsp"));

        // Cold load without VCU setup preserves common.lsp LeftFootBrakeThreshold = 0.0.
        let c3_no_setup = CarPhysicsConfig::from_documents(
            "C3".into(), StageSurface::Gravel, &common, &surf, Some(&ranges), None,
        ).unwrap();
        assert_eq!(c3_no_setup.drive.left_foot_brake_threshold, 0.0);

        let mut c3 = CarPhysicsConfig::from_documents(
            "C3".into(), StageSurface::Gravel, &common, &surf, Some(&ranges), Some(&setup_d),
        ).unwrap();
        let valid_2nd = c3.drive.gear_ratios[3];
        let valid_fd = c3.drive.final_drive_id;
        let mut bad_setup = c3.extract_setup();
        bad_setup.gear_ids[1] = bad_setup.gear_ids[2]; // Attempt driven Neutral
        bad_setup.gear_ids[3] = 999; // Out-of-bounds 2nd gear
        bad_setup.final_drive_id = bad_setup.gear_ids[2]; // Out-of-role FD
        bad_setup.max_brake_pressure_front = 0.0;
        bad_setup.engine_features_ngp = 0x101;
        c3.apply_setup(&bad_setup);

        assert_eq!(c3.drive.gear_ratios[1], 0.0, "Neutral ratio must always remain 0.0");
        assert!((c3.drive.gear_ratios[3] - valid_2nd).abs() < 1e-4, "invalid 2nd gear ID must fall back");
        assert_eq!(c3.drive.final_drive_id, valid_fd, "out-of-range FinalDriveId must fall back");
        assert_eq!(c3.drive.max_brake_pressure_front, 0.0);
        assert_eq!(c3.extract_setup().engine_features_ngp, 0x101);
    }

    let fiat_dir = Path::new("../../out/rbr_game/Physics/Fiat 126 Grp2");
    if fiat_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let fiat = CarPhysicsConfig::from_documents(
            "Fiat126".into(),
            StageSurface::Gravel,
            &load(&fiat_dir.join("common.lsp")),
            &load(&fiat_dir.join("gravel.lsp")),
            Some(&load(&fiat_dir.join("r_gravel.lsp"))),
            None,
        )
        .unwrap();
        assert!((fiat.wheels[0].brake_thermal.mass_kg - 1.587).abs() < 1e-3);
        assert_eq!(fiat.wheels[0].brake_thermal.vent_area, 0.0);
        assert!((fiat.engine.thermal.engine_mass_kg - 13.0).abs() < 1e-3);
    }

    let aston_dir = Path::new("../../out/rbr_game/Physics/Aston Martin Vantage RGT");
    if aston_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let aston = CarPhysicsConfig::from_documents(
            "Aston".into(),
            StageSurface::Gravel,
            &load(&aston_dir.join("common.lsp")),
            &load(&aston_dir.join("gravel.lsp")),
            Some(&load(&aston_dir.join("r_gravel.lsp"))),
            None,
        )
        .unwrap();
        assert!((aston.engine.thermal.radiator_coolant_mass_kg - 22.0).abs() < 1e-3);
        assert!((aston.engine.thermal.radiator_coolant_mass_max_kg - 22.0).abs() < 1e-3);
    }
}

#[test]
fn service_park_damage_channels_are_isolated_and_zero_based_cylinders_map_bijectively() {
    // Gearbox-only damage reports gearbox/gear_act, NOT clutch or diffs.
    let mut dmg_gb = VehicleDamageState {
        gearbox_health: 0.25,
        ..VehicleDamageState::default()
    };
    assert!((dmg_gb.part_damage_01("gearbox") - 0.75).abs() < 1e-5);
    assert!((dmg_gb.part_damage_01("gear_act") - 0.75).abs() < 1e-5);
    assert_eq!(dmg_gb.part_damage_01("clutch"), 0.0);
    assert_eq!(dmg_gb.part_damage_01("FrontDiff"), 0.0);
    assert_eq!(dmg_gb.part_damage_01("CenterDiff"), 0.0);
    assert_eq!(dmg_gb.part_damage_01("RearDiff"), 0.0);

    // Clutch-only damage reports clutch ONLY.
    let mut dmg_cl = VehicleDamageState {
        clutch_health: 0.40,
        gearbox_health: 0.30,
        ..VehicleDamageState::default()
    };
    assert!((dmg_cl.part_damage_01("clutch") - 0.60).abs() < 1e-5);
    assert_eq!(dmg_cl.part_damage_01("FrontDiff"), 0.0);
    dmg_cl.repair_part("clutch");
    assert_eq!(dmg_cl.clutch_health, 1.0);
    assert!((dmg_cl.gearbox_health - 0.30).abs() < 1e-5, "repairing clutch must not repair gearbox");
    dmg_gb.repair_part("gearbox");
    assert_eq!(dmg_gb.gearbox_health, 1.0);

    // oilcooler maps to oil channel (NOT radiator)!
    let mut dmg_oil = VehicleDamageState {
        oil_sump_damage: 0.60,
        radiator_damage: 0.50,
        ..VehicleDamageState::default()
    };
    assert!((dmg_oil.part_damage_01("oilcooler") - 0.60).abs() < 1e-5);
    assert!((dmg_oil.part_damage_01("radiator") - 0.50).abs() < 1e-5);
    dmg_oil.repair_part("oilcooler");
    assert_eq!(dmg_oil.oil_sump_damage, 0.0);
    assert!((dmg_oil.radiator_damage - 0.50).abs() < 1e-5, "repairing oilcooler must not clear radiator");

    // 0-based Cylinder00..03 map to indices 0..3.
    let mut dmg_cyl = VehicleDamageState {
        cylinder_damage: [0.11, 0.22, 0.33, 0.44],
        ..VehicleDamageState::default()
    };
    assert!((dmg_cyl.part_damage_01("Cylinder00") - 0.11).abs() < 1e-6);
    assert!((dmg_cyl.part_damage_01("Cylinder01") - 0.22).abs() < 1e-6);
    assert!((dmg_cyl.part_damage_01("Cylinder02") - 0.33).abs() < 1e-6);
    assert!((dmg_cyl.part_damage_01("Cylinder03") - 0.44).abs() < 1e-6);
    dmg_cyl.repair_part("Cylinder01");
    assert!((dmg_cyl.cylinder_damage[0] - 0.11).abs() < 1e-6);
    assert_eq!(dmg_cyl.cylinder_damage[1], 0.0);

    // Hydrolock surfaces as full engine damage in Service Park.
    let dmg_hydro = VehicleDamageState {
        hydrolocked: true,
        engine_health: 0.55,
        ..VehicleDamageState::default()
    };
    assert_eq!(dmg_hydro.part_damage_01("HeadGasket"), 1.0);
}

#[test]
fn tier2_binary_fidelity_isa_damage_brake_flywheel_handbrake_viscous() {
    // #1 ISA atmosphere exact NGP!0x1004b740 exponent (`f64::from(5.255_f32)`).
    let (t, p, rho) = isa_atmosphere(4500.0);
    assert!((t - 263.90).abs() < 1e-3);
    assert!((p - 57_719.492).abs() < 0.05, "got p={p}");
    assert!((rho - 0.762_081).abs() < 1e-4, "got rho={rho}");
    let (tn, pn, rn) = isa_atmosphere(f32::NAN);
    assert!(tn.is_finite() && pn.is_finite() && rn.is_finite());

    // #2 NGP!0x1004c830 4-term engine_power_multiplier.
    let d_oil = VehicleDamageState { oil_level: 0.0, ..VehicleDamageState::default() };
    assert!((d_oil.engine_power_multiplier() - 0.95).abs() < 1e-5);
    let d_eng = VehicleDamageState { engine_health: 0.0, ..VehicleDamageState::default() };
    assert!((d_eng.engine_power_multiplier() - 0.90).abs() < 1e-5);
    let d_sump = VehicleDamageState { oil_sump_damage: 1.0, ..VehicleDamageState::default() };
    assert!((d_sump.engine_power_multiplier() - 0.90).abs() < 1e-5);
    let d_rad = VehicleDamageState { radiator_damage: 1.0, ..VehicleDamageState::default() };
    assert!((d_rad.engine_power_multiplier() - 0.90).abs() < 1e-5);
    let d_turbo = VehicleDamageState { turbo_damage: 1.0, ..VehicleDamageState::default() };
    assert!((d_turbo.engine_power_multiplier() - 1.00).abs() < 1e-5);

    // #3/#4 Brake cold pad wear (`< 523.15 K` wears via wear_curve[0]) and uncapped speed fade.
    let mut cfg = base_cfg();
    cfg.drive.brake_fade = BrakeFadeConfig {
        temp_low_k: 273.15,
        temp_mid_k: 803.15,
        temp_high_k: 1103.15,
        wear_temp_low_k: 523.15,
        wear_factor: 4.0e-13,
        force_wear_factor: 50.0,
        cof_low: 0.33,
        cof_mid: 0.51,
        cof_high: 0.01,
        cof_worn: 0.10,
        wear_limit: 1_500_000_000.0,
        warmup_curve: [0.000, 0.168, 0.280, 0.362, 0.474, 0.640, 0.780, 0.890, 0.973, 1.000],
        fade_curve: [1.000, 0.998, 0.994, 0.986, 0.970, 0.950, 0.880, 0.670, 0.350, 0.000],
        wear_curve: [0.300, 0.400, 0.600, 0.900, 1.500, 3.000, 6.000, 12.00, 36.00, 180.0],
    };
    cfg.drive.max_brake_pressure_front = 1_000_000.0;
    cfg.drive.front_brake_vel_slope = 0.025;
    cfg.wheels[0].brake_piston_area = 0.005309;
    cfg.wheels[0].brake_radius_eff = 0.125;
    let mut pt_b = PowertrainState::new(&cfg);
    pt_b.brake_surf_temp_k = [260.0; 4];
    pt_b.brake_core_temp_k = [260.0; 4];
    pt_b.brake_wear = [0.0; 4];
    let _ = step_brakes_and_thermal(&cfg, &mut pt_b, [50.0, 0.0, 0.0, 0.0], 20.0, 293.15, 1.0, 0.0, 0.01);
    assert!(pt_b.brake_wear[0] > 90.0, "cold pads must wear via wear_curve[0] (got {})", pt_b.brake_wear[0]);
    // Speed fade past 0.35 (`v_disc = 150 * 0.125 = 18.75`, `v_disc * 0.025 = 0.46875`).
    pt_b.brake_surf_temp_k = [950.0; 4];
    pt_b.brake_wear = [0.0; 4];
    let cof_t = evaluate_brake_temp_cof(&cfg.drive.brake_fade, 950.0, 0.0);
    let _ = step_brakes_and_thermal(&cfg, &mut pt_b, [150.0, 0.0, 0.0, 0.0], 50.0, 293.15, 1.0, 0.0, 0.01);
    let expected_mu = (1.0 - 150.0 * 0.125 * 0.025) * cof_t;
    assert!((pt_b.brake_cof_live[0] - expected_mu).abs() < 1e-4);

    // #6 Engine `/ 1.05` boundary: hook divides by 1.05; step_powertrain restores full flywheel torque.
    let mut na_cfg = base_cfg();
    na_cfg.engine.is_turbo = false;
    na_cfg.engine.max_torque_nm = 480.0;
    na_cfg.engine.torque_curve = vec![(0.0, 480.0), (10_000.0, 480.0)];
    let omega_4k = 4_000.0 * rbr_physics::drivetrain::RAD_PER_SEC_PER_RPM;
    let hook_tq = evaluate_engine_torque_full(&na_cfg, omega_4k, 1.0, 1.0, 1.0, 1.0, false);
    assert!((hook_tq - 480.0 / 1.05).abs() < 1e-3);
    let mut pt_e = PowertrainState::new(&na_cfg);
    pt_e.engine_omega = omega_4k;
    pt_e.current_gear = 1;
    pt_e.target_gear = 1;
    let out_e = step_powertrain(
        &na_cfg,
        &mut pt_e,
        &mut VehicleDamageState::default(),
        PowertrainStepInput {
            throttle: 1.0,
            clutch: 1.0,
            auto_clutch: false,
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    assert!(
        (out_e.engine_torque_nm - 480.0).abs() < 2.0,
        "step_powertrain must restore caller *1.05 on flywheel (got {})",
        out_e.engine_torque_nm
    );

    // #7 Handbrake center-diff release strict `>` AND decoupled rear-speed invariance.
    let mut awd = base_cfg();
    awd.drive.drivetrain = DrivetrainType::Awd;
    awd.drive.center_diff.kind = DiffType::Spool;
    awd.drive.center_diff_handbrake_release = 0.5;
    let run_hb = |hb: f32, rear_w: f32| {
        let mut pt_hb = PowertrainState::new(&awd);
        pt_hb.engine_omega = 300.0;
        step_powertrain(
            &awd,
            &mut pt_hb,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                throttle: 0.8,
                handbrake: hb,
                wheel_omega: [20.0, 20.0, rear_w, rear_w],
                car_speed_mps: 12.0,
                auto_clutch: false,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        )
    };
    let at_eq = run_hb(0.5, 20.0);
    assert!(
        at_eq.wheel_drive_torque[2] + at_eq.wheel_drive_torque[3] > 0.0,
        "hb == release threshold must remain coupled"
    );
    assert!(at_eq.wheel_brake_torque_max[0] > 0.0, "spool transfers HB torque at equality");
    let above_r0 = run_hb(0.75, 0.0);
    let above_r30 = run_hb(0.75, 30.0);
    assert_eq!(above_r0.wheel_drive_torque[2], 0.0);
    assert_eq!(above_r0.wheel_brake_torque_max[0], 0.0);
    let front_r0 = above_r0.wheel_drive_torque[0] + above_r0.wheel_drive_torque[1];
    let front_r30 = above_r30.wheel_drive_torque[0] + above_r30.wheel_drive_torque[1];
    assert!(
        (front_r0 - front_r30).abs() < 1e-3,
        "when center diff is decoupled, varying rear wheel speed must not perturb front drive torque ({front_r0} vs {front_r30})"
    );

    // #8 Viscous diff lock law (`sqrt(min(|dw|, 100)) * max_torque_nm * 2 * lock + preload`, gear-invariant).
    let mut visc = base_cfg();
    visc.drive.drivetrain = DrivetrainType::Rwd;
    visc.engine.max_torque_nm = 400.0;
    visc.drive.rear_diff.kind = DiffType::Viscous;
    visc.drive.rear_diff.preload_torque = 20.0;
    visc.drive.rear_diff.lock_accel = 0.25;
    visc.drive.rear_diff.lock_decel = 0.25;
    for w in &mut visc.wheels {
        w.spin_inertia = 4.0; // keep inertial ceiling well above viscous transfer
    }
    let measure_visc = |gear: usize, dw: f32| {
        let mut pt_v = PowertrainState::new(&visc);
        pt_v.current_gear = gear;
        pt_v.target_gear = gear;
        pt_v.engine_omega = 300.0;
        let o = step_powertrain(
            &visc,
            &mut pt_v,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                throttle: 0.5,
                wheel_omega: [20.0, 20.0, 20.0 + dw, 20.0],
                car_speed_mps: 10.0,
                auto_clutch: false,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
        // Transfer = (rb - lb) / 2
        0.5 * (o.wheel_drive_torque[3] - o.wheel_drive_torque[2])
    };
    let expected_dw9 = 9.0_f32.sqrt() * 400.0 * 2.0 * 0.25 + 20.0; // 620 N·m
    let t_g2 = measure_visc(2, 9.0);
    let t_g5 = measure_visc(5, 9.0);
    assert!((t_g2 - expected_dw9).abs() < 1e-2, "got {t_g2} vs {expected_dw9}");
    assert!((t_g5 - expected_dw9).abs() < 1e-2, "viscous transfer must not vary with gear ({t_g5} vs {expected_dw9})");
    // Clamp at |dw| = 100.
    let expected_dw100 = 100.0_f32.sqrt() * 400.0 * 2.0 * 0.25 + 20.0; // 2020 N·m
    let t_dw150 = measure_visc(2, 150.0);
    assert!((t_dw150 - expected_dw100).abs() < 1e-1, "got {t_dw150} vs {expected_dw100}");
}

#[test]
fn auto_shift_reverse_braking_and_spare_speed_boundary() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);
    let mut sim = VehicleSim::new(
        cfg,
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );

    // Braking while moving backwards at -20 m/s in 3rd gear must NOT command 1st via stop shortcut.
    sim.powertrain.current_gear = 4;
    sim.powertrain.target_gear = 4;
    sim.state.gear_idx = 4;
    sim.state.target_gear = 4;
    sim.state.forward_speed_mps = -20.0;
    sim.state.engine_rpm = 4500.0;
    sim.step_fixed_once(
        &stage,
        CarInputs {
            brake: 0.9,
            auto_shift: true,
            ..CarInputs::default()
        },
    );
    assert_ne!(sim.state.target_gear, 2, "braking at -20 m/s must not trigger stop-to-1st shortcut");

    // Spare wheel swap enforces strict `< 4.0 km/h`.
    sim.inflict_puncture(WheelId::FrontLeft, true);
    sim.state.speed_kmh = 4.0;
    assert!(sim.change_punctured_wheels().is_err());
    sim.state.speed_kmh = 3.99;
    assert_eq!(sim.change_punctured_wheels(), Ok(1));
}

proptest! {
    #![proptest_config(ProptestConfig { cases: 128, failure_persistence: None, ..ProptestConfig::default() })]

    #[test]
    fn prop_handbrake_threshold_equality_and_release_invariance(
        threshold in 0.05f32..0.95,
        front_w in 1.0f32..16.0,
        rear_w_a in 0.0f32..50.0,
        rear_w_b in 0.0f32..50.0,
        throttle in 0.4f32..1.0,
    ) {
        let mut cfg = base_cfg();
        cfg.drive.drivetrain = DrivetrainType::Awd;
        cfg.drive.center_diff.kind = DiffType::Open;
        cfg.drive.center_diff_handbrake_release = threshold;

        // Equality keeps rear drive coupled.
        let mut pt_eq = PowertrainState::new(&cfg);
        pt_eq.engine_omega = 280.0;
        let out_eq = step_powertrain(
            &cfg,
            &mut pt_eq,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                handbrake: threshold,
                wheel_omega: [front_w, front_w, front_w, front_w],
                throttle,
                auto_clutch: false,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
        prop_assert!(out_eq.wheel_drive_torque[2] + out_eq.wheel_drive_torque[3] > 0.0);

        // Strictly above threshold decouples rear drive AND makes front drive torque invariant to rear wheel speed.
        let hb_hi = (threshold + 0.03).min(1.0);
        let mut pt_a = PowertrainState::new(&cfg);
        pt_a.engine_omega = 280.0;
        let out_a = step_powertrain(
            &cfg,
            &mut pt_a,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                handbrake: hb_hi,
                wheel_omega: [front_w, front_w, rear_w_a, rear_w_a],
                throttle,
                auto_clutch: false,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
        let mut pt_b = PowertrainState::new(&cfg);
        pt_b.engine_omega = 280.0;
        let out_b = step_powertrain(
            &cfg,
            &mut pt_b,
            &mut VehicleDamageState::default(),
            PowertrainStepInput {
                handbrake: hb_hi,
                wheel_omega: [front_w, front_w, rear_w_b, rear_w_b],
                throttle,
                auto_clutch: false,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
        prop_assert_eq!(out_a.wheel_drive_torque[2], 0.0);
        prop_assert_eq!(out_a.wheel_drive_torque[3], 0.0);
        prop_assert!((out_a.wheel_drive_torque[0] - out_b.wheel_drive_torque[0]).abs() < 1e-3);
    }

    #[test]
    fn prop_call_for_help_never_repairs_damage_or_wear(
        health in 0.15f32..0.99,
        oil in 0.15f32..0.99,
        gb in 0.20f32..0.99,
        brake_wear in 10.0f32..1_000_000.0,
    ) {
        let cfg = base_cfg();
        let stage = flat_test_stage(0);
        let mut sim = VehicleSim::new(
            cfg,
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        sim.set_damage(VehicleDamageState {
            engine_health: health,
            oil_level: oil,
            gearbox_health: gb,
            ..VehicleDamageState::default()
        });
        sim.powertrain.brake_wear[0] = brake_wear;
        sim.reset_to_pose(&stage, Vec3::ZERO, Vec3::NEG_Y, false);
        prop_assert!((sim.damage().engine_health - health).abs() < 1e-6);
        prop_assert!((sim.damage().oil_level - oil).abs() < 1e-6);
        prop_assert!((sim.damage().gearbox_health - gb).abs() < 1e-6);
        prop_assert!((sim.powertrain.brake_wear[0] - brake_wear).abs() < 1e-3);
    }

    #[test]
    fn prop_active_diff_map_is_finite_and_bounded(
        throttle in -2.0f32..3.0,
        brake in -2.0f32..3.0,
        speed in -100.0f32..150.0,
        lo in 0.0f32..0.5,
        span in 0.0f32..0.5,
    ) {
        let map = ActiveDiffMap {
            lock_min: lo,
            lock_max: lo + span,
            ..ActiveDiffMap::default()
        };
        let v = map.evaluate(throttle, brake, speed);
        prop_assert!(v.is_finite());
        prop_assert!(v >= lo - 1e-6 && v <= lo + span + 1e-6);
    }
}
