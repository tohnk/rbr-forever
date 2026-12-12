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

    // Accumulate mid-stage retail damage, dead engine, brake wear, and coolant heat.
    let crashed = VehicleDamageState {
        engine_health: 0.42,
        engine_alive: false,
        cylinder_damage: [0.35, 0.35, 0.35, 0.35],
        oil_level: 0.53,
        oil_sump_damage: 0.40,
        gearbox_health: 0.48,
        clutch_health: 0.55,
        steering_rod_damage: [0.40, 0.0, 0.0, 0.0],
        ..incoming
    };
    sim.set_damage(crashed);
    assert!(!sim.damage().is_engine_alive(), "set_damage must preserve dead engine");
    assert!((sim.state.gearbox_health - 0.48).abs() < 1e-6);

    sim.powertrain.brake_wear[1] = 42_000.0;
    sim.powertrain.engine_coolant_temp_k = 415.0;
    sim.step_fixed_once(&stage, CarInputs::default());
    let time_before = sim.state.sim_time_s;
    let dmg_before_help = sim.damage();
    let coolant_before_help = sim.powertrain.engine_coolant_temp_k;
    assert!(time_before > 0.0);

    // Call-for-Help (`reset_sim_time = false`) must preserve damage, wear, temps, and dead engine.
    sim.reset_to_pose(&stage, Vec3::new(1.0, -5.0, 0.0), Vec3::NEG_Y, false);
    assert_eq!(sim.state.sim_time_s, time_before);
    assert!(!sim.damage().is_engine_alive());
    assert!(sim.powertrain.stalled);
    assert!(sim.state.stalled);
    assert!((sim.damage().engine_health - dmg_before_help.engine_health).abs() < 1e-6);
    assert!((sim.damage().gearbox_health - dmg_before_help.gearbox_health).abs() < 1e-6);
    assert!((sim.damage().steering_rod_damage[0] - 0.40).abs() < 1e-6);
    assert!((sim.powertrain.brake_wear[1] - 42_000.0).abs() < 1e-3);
    assert!((sim.powertrain.engine_coolant_temp_k - coolant_before_help).abs() < 1e-4);

    // Full stage restart (`reset`) must restore the INCOMING campaign baseline (neither pristine nor crashed).
    sim.reset(&stage);
    assert_eq!(sim.state.sim_time_s, 0.0);
    assert!(sim.damage().is_engine_alive());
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

    // `A2-O3-1` (`NGP.dll!0x10045770..0x1004591a`): NGP never auto-cranks without explicit
    // `ignition_starter: true`; holding `ignition_starter` respects the `0.5..=2.5 s` crank window.
    sim.powertrain.engine_omega = 0.0;
    sim.powertrain.stalled = true;
    sim.powertrain.low_rpm_steps = 120;
    sim.powertrain.starter_hold_s = 0.0;
    let manual_start = CarInputs {
        ignition_starter: true,
        ..CarInputs::default()
    };
    sim.step_fixed_once(&stage, manual_start);
    assert!(!sim.powertrain.starter_active, "must not crank before 0.5 s hold threshold");
    assert_eq!(sim.state.starter_active, sim.powertrain.starter_active);

    // Once hold crosses 0.5 s under `ignition_starter`, starter cranks and drains `battery_health`.
    for _ in 0..160 {
        sim.powertrain.engine_omega = 0.0;
        sim.powertrain.stalled = true;
        sim.step_fixed_once(&stage, manual_start);
    }
    assert!(sim.powertrain.starter_active, "must crank inside 0.5..=2.5 s window");
    assert_eq!(sim.state.starter_active, sim.powertrain.starter_active);
    assert!(sim.damage().battery_health < 1.0, "A2-O2-9: cranking must drain battery_health");

    // Pressing manual starter on an oilless (dead) engine: solver refuses crank, snapshot matches `false`.
    sim.set_damage(VehicleDamageState {
        oil_level: 0.0,
        ..VehicleDamageState::default()
    });
    sim.powertrain.stalled = true;
    sim.powertrain.starter_hold_s = 1.0;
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

    // 3. Held direct_gear=Some(0) at 12 m/s signals crunch ONCE, drops to Neutral, and charges
    //    zero gearbox wear (`A2-O3-3`, `RBR!0x005093f2..0x00509475`, `NGP!0x1004740e..0x10047463`).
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
            assert!(!pt_rev.last_shift_crunched, "held rejected reverse must not re-fire crunch on tick {tick}");
        }
        assert_eq!(pt_rev.current_gear, 1);
    }
    assert!(
        (dmg_rev.gearbox_health - 1.0).abs() < 1e-5,
        "A2-O3-3: rejected reverse lockout does not subtract gearbox_health (got {})",
        dmg_rev.gearbox_health
    );

    // 4. Queued select_gear(0) at 12 m/s enforces the exact same Reverse lockout (zero wear)!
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
    assert!((sim.damage().gearbox_health - 1.0).abs() < 1e-5);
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
    // Gearbox-only damage reports canonical `gearbox` ONLY (NOT `gear_act`, clutch, or diffs),
    // preventing Service Park from billing gearbox damage twice.
    let mut dmg_gb = VehicleDamageState {
        gearbox_health: 0.25,
        ..VehicleDamageState::default()
    };
    assert!((dmg_gb.part_damage_01("gearbox") - 0.75).abs() < 1e-5);
    assert_eq!(dmg_gb.part_damage_01("gear_act"), 0.0);
    assert_eq!(dmg_gb.part_damage_01("clutch"), 0.0);
    assert_eq!(dmg_gb.part_damage_01("FrontDiff"), 0.0);
    assert_eq!(dmg_gb.part_damage_01("CenterDiff"), 0.0);
    assert_eq!(dmg_gb.part_damage_01("RearDiff"), 0.0);
    dmg_gb.repair_part("gear_act");
    assert!((dmg_gb.gearbox_health - 0.25).abs() < 1e-5, "unmodeled gear_act must not clear gearbox");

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

    // oilcooler maps to oil channel ONLY; radiator maps to radiator ONLY (no water_pump/intercooler/oil_pump duplicates).
    let mut dmg_oil = VehicleDamageState {
        oil_sump_damage: 0.60,
        radiator_damage: 0.50,
        ..VehicleDamageState::default()
    };
    assert!((dmg_oil.part_damage_01("oilcooler") - 0.60).abs() < 1e-5);
    assert_eq!(dmg_oil.part_damage_01("oil_pump"), 0.0);
    assert!((dmg_oil.part_damage_01("radiator") - 0.50).abs() < 1e-5);
    assert_eq!(dmg_oil.part_damage_01("water_pump"), 0.0);
    assert_eq!(dmg_oil.part_damage_01("intercooler"), 0.0);
    dmg_oil.repair_part("oilcooler");
    assert_eq!(dmg_oil.oil_sump_damage, 0.0);
    assert!((dmg_oil.radiator_damage - 0.50).abs() < 1e-5, "repairing oilcooler must not clear radiator");

    // Per-corner suspension sub-channels are isolated: repairing TopMount_LR must NOT clear damper_LB or HubLB!
    let mut dmg_corner = VehicleDamageState::default();
    dmg_corner.top_mount_damage[2] = 0.45;
    dmg_corner.damper_fade[2] = 0.65;
    dmg_corner.hub_damage[2] = 0.35;
    dmg_corner.steering_rod_damage[2] = 0.25;
    assert!((dmg_corner.part_damage_01("TopMount_LR") - 0.45).abs() < 1e-5);
    assert!((dmg_corner.part_damage_01("damper_LB") - 0.65).abs() < 1e-5);
    assert!((dmg_corner.part_damage_01("HubLB") - 0.35).abs() < 1e-5);
    assert_eq!(dmg_corner.part_severity_tier(151), 3, "A2-O2-2: CSuspensionHubDamage reads hub_damage[2]");
    assert_eq!(dmg_corner.part_severity_tier(144), 2, "A2-O2-2: CSuspensionSteeringRodDamage reads steering_rod_damage[2]");
    dmg_corner.repair_part("TopMount_LR");
    assert_eq!(dmg_corner.top_mount_damage[2], 0.0);
    assert!((dmg_corner.damper_fade[2] - 0.65).abs() < 1e-5, "TopMount_LR repair must not clear damper_LB");
    assert!((dmg_corner.hub_damage[2] - 0.35).abs() < 1e-5, "TopMount_LR repair must not clear HubLB");
    dmg_corner.repair_part("damper_LB");
    assert_eq!(dmg_corner.damper_fade[2], 0.0);
    assert!((dmg_corner.hub_damage[2] - 0.35).abs() < 1e-5);
    dmg_corner.repair_part("HubLB");
    assert_eq!(dmg_corner.hub_damage[2], 0.0);
    assert!((dmg_corner.steering_rod_damage[2] - 0.25).abs() < 1e-5, "HubLB repair must not clear steering_rod_damage");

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

    // Catastrophic engine kill surfaces as full engine damage in Service Park (`A2-R2-2`).
    let dmg_dead = VehicleDamageState {
        engine_alive: false,
        engine_health: 0.55,
        ..VehicleDamageState::default()
    };
    assert_eq!(dmg_dead.part_damage_01("HeadGasket"), 1.0);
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
    let d_pump = VehicleDamageState { oil_pump_health: 0.0, ..VehicleDamageState::default() };
    assert!((d_pump.engine_power_multiplier() - 0.90).abs() < 1e-5);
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
    // Exact `NGP.dll!0x10049572..0x1004958b`: exceeding `CenterDiffHandbrakeRelease` opens only
    // the center differential (zeroing Spool brake transfer and center diff lock) while keeping
    // the nominal `(1 - split) / split` front/rear open-diff torque split.
    assert_eq!(above_r0.wheel_brake_torque_max[0], 0.0);
    let front_r0 = above_r0.wheel_drive_torque[0] + above_r0.wheel_drive_torque[1];
    let rear_r0 = above_r0.wheel_drive_torque[2] + above_r0.wheel_drive_torque[3];
    let front_r30 = above_r30.wheel_drive_torque[0] + above_r30.wheel_drive_torque[1];
    let rear_r30 = above_r30.wheel_drive_torque[2] + above_r30.wheel_drive_torque[3];
    let r_share = awd.drive.center_torque_split_rear;
    assert!(
        rear_r0 > 0.0 && ((rear_r0 / (front_r0 + rear_r0)) - r_share).abs() < 1e-3,
        "opened center diff must preserve exact open-diff rear share {r_share:.3} (front={front_r0:.1}, rear={rear_r0:.1})"
    );
    assert!(
        rear_r30 > 0.0 && ((rear_r30 / (front_r30 + rear_r30)) - r_share).abs() < 1e-3,
        "opened center diff must hold open-diff split regardless of axle speed delta (front={front_r30:.1}, rear={rear_r30:.1})"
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

    // A2-O2-8: AuthenticNgp75 has no tyre puncture / spare-wheel swap mechanics (`inflict_puncture` is no-op).
    sim.inflict_puncture(WheelId::FrontLeft, true);
    assert_eq!(sim.state.wheels[0].puncture_state, TyrePunctureState::Intact);
    sim.state.speed_kmh = 3.99;
    assert!(sim.change_punctured_wheels().is_err());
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
        // Strictly above threshold opens the center diff (zero center lock torque) while
        // preserving the nominal `(1 - split) / split` front/rear open-diff torque share.
        prop_assert_eq!(pt_a.center_diff_lock_nm, 0.0);
        prop_assert_eq!(pt_b.center_diff_lock_nm, 0.0);
        let sum_a = out_a.wheel_drive_torque.iter().sum::<f32>();
        let sum_b = out_b.wheel_drive_torque.iter().sum::<f32>();
        let r_share = cfg.drive.center_torque_split_rear;
        if sum_a.abs() > 1e-2 {
            let rear_a = out_a.wheel_drive_torque[2] + out_a.wheel_drive_torque[3];
            prop_assert!(((rear_a / sum_a) - r_share).abs() < 1e-3);
        }
        if sum_b.abs() > 1e-2 {
            let rear_b = out_b.wheel_drive_torque[2] + out_b.wheel_drive_torque[3];
            prop_assert!(((rear_b / sum_b) - r_share).abs() < 1e-3);
        }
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
        throttle in prop_oneof![-2.0f32..3.0, Just(f32::NAN), Just(f32::INFINITY), Just(f32::NEG_INFINITY)],
        brake in prop_oneof![-2.0f32..3.0, Just(f32::NAN), Just(f32::INFINITY), Just(f32::NEG_INFINITY)],
        speed in prop_oneof![-100.0f32..150.0, Just(f32::NAN), Just(f32::INFINITY), Just(f32::NEG_INFINITY)],
        lo in prop_oneof![-0.5f32..1.5, Just(f32::NAN), Just(f32::INFINITY)],
        hi in prop_oneof![-0.5f32..1.5, Just(f32::NAN), Just(f32::INFINITY)],
        k0 in prop_oneof![-50.0f32..120.0, Just(f32::NAN), Just(f32::INFINITY)],
        k5 in prop_oneof![-50.0f32..120.0, Just(f32::NAN), Just(f32::INFINITY)],
        k10 in prop_oneof![-50.0f32..120.0, Just(f32::NAN), Just(f32::INFINITY)],
        y_bad in prop_oneof![-5.0f32..5.0, Just(f32::NAN), Just(f32::INFINITY)],
    ) {
        let mut map = ActiveDiffMap {
            lock_min: lo,
            lock_max: hi,
            throttle_lock: [y_bad, 0.2, y_bad, 0.4, 0.5, y_bad, 0.7, 0.8, y_bad, 1.0, y_bad],
            brake_lock: [0.1, y_bad, 0.3, y_bad, 0.5, 0.6, y_bad, 0.8, 0.9, y_bad, 1.0],
            speed_knots_mps: [k0, 20.0, 5.0, k5, -10.0, k5, 30.0, 15.0, 40.0, 35.0, k10],
            speed_lock: [y_bad, 0.1, 0.2, y_bad, 0.4, 0.5, y_bad, 0.7, 0.8, 0.9, y_bad],
        };
        let eff_lo = if lo.is_finite() { lo.clamp(0.0, 1.0) } else { 0.0 };
        let eff_hi = if hi.is_finite() { hi.clamp(eff_lo, 1.0) } else { 1.0 };

        // Even BEFORE sanitize_speed_knots(), evaluate() must be finite and within [eff_lo, eff_hi].
        let v = map.evaluate(throttle, brake, speed);
        prop_assert!(v.is_finite());
        prop_assert!(v >= eff_lo - 1e-6 && v <= eff_hi + 1e-6);

        // sanitize_speed_knots() must leave all 11 speed knots finite, non-negative, and monotonic.
        map.sanitize_speed_knots();
        for w in map.speed_knots_mps.windows(2) {
            prop_assert!(w[0].is_finite() && w[1].is_finite());
            prop_assert!(w[0] >= 0.0 && w[1] >= w[0]);
        }
        let v2 = map.evaluate(throttle, brake, speed);
        prop_assert!(v2.is_finite());
        prop_assert!(v2 >= eff_lo - 1e-6 && v2 <= eff_hi + 1e-6);
    }
}

#[test]
fn round2_gear_table_rejects_overflow_empty_roles_and_caps_ninth_gear() {
    let common = parse_doc("((\"PhysicsEngine\"))");
    let surf = parse_doc("((\"PhysicsEngine\"))");

    // 1. Overflowing effective ratio (`GearList03 = (1, 2e38)` * FD * DG = Inf) must never be
    //    published on cold load or hot apply, and manual-clutch ticks must remain finite.
    let overflow_range = parse_doc(
        r#"(("CarOptions"
            DriveOptions (":-D"
                Gears 8
                FinalDriveOptionsMin 9 FinalDriveOptionsMax 9
                DropGearOptionsMin 10 DropGearOptionsMax 10
                GearList01Pinion 10 GearList01Gear -32
                GearList02Pinion 0 GearList02Gear 0
                GearList03Pinion 1 GearList03Gear 2e38
                GearList04Pinion 13 GearList04Gear 31
                GearList05Pinion 15 GearList05Gear 29
                GearList06Pinion 17 GearList06Gear 26
                GearList07Pinion 19 GearList07Gear 23
                GearList08Pinion 21 GearList08Gear 20
                GearList09Pinion 13 GearList09Gear 47
                GearList10Pinion 20 GearList10Gear 18
            )))"#,
    );
    let select_slot3 = parse_doc(
        r#"(("CarSetup"
            Drive (":-D" GearId0 1 GearId1 2 GearId2 3 GearId3 4 GearId4 5 GearId5 6 GearId6 7 GearId7 8 FinalDriveId 9 DropGearId 10)))"#,
    );
    let mut cfg_cold = CarPhysicsConfig::from_documents(
        "OverflowCold".into(),
        StageSurface::Gravel,
        &common,
        &surf,
        Some(&overflow_range),
        Some(&select_slot3),
    )
    .expect("other legal forward slots exist so cold load sanitizes cleanly without Inf");
    assert!(cfg_cold.drive.gear_ratios.iter().all(|r| r.is_finite()));
    assert!(cfg_cold.drive.gear_ratios[2] > 0.1 && cfg_cold.drive.gear_ratios[2] <= 200.0);
    assert_ne!(cfg_cold.drive.gear_ids[2], 3, "overflowing slot 3 must not be selected");

    let mut pt = PowertrainState::new(&cfg_cold);
    let mut dmg = VehicleDamageState::default();
    let out = step_powertrain(
        &cfg_cold,
        &mut pt,
        &mut dmg,
        PowertrainStepInput {
            auto_clutch: false,
            throttle: 0.5,
            wheel_omega: [20.0; 4],
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    assert!(out.engine_rpm.is_finite());
    assert!(out.wheel_drive_torque.iter().all(|t| t.is_finite()));

    // Hot apply requesting overflowing slot 3 must retain prior valid 1st ratio.
    let prev_1st = cfg_cold.drive.gear_ratios[2];
    let mut bad_hot = cfg_cold.extract_setup();
    bad_hot.gear_ids[2] = 3;
    cfg_cold.apply_setup(&bad_hot);
    assert!((cfg_cold.drive.gear_ratios[2] - prev_1st).abs() < 1e-6);

    // 2. Empty Reverse role (only reverse slot made positive) -> cold load returns Err!
    let no_rev_range = parse_doc(
        r#"(("CarOptions"
            DriveOptions (":-D"
                Gears 8
                FinalDriveOptionsMin 9 FinalDriveOptionsMax 9
                DropGearOptionsMin 10 DropGearOptionsMax 10
                GearList01Pinion 10 GearList01Gear 32
                GearList02Pinion 0 GearList02Gear 0
                GearList03Pinion 11 GearList03Gear 34
                GearList09Pinion 13 GearList09Gear 47
                GearList10Pinion 20 GearList10Gear 18
            )))"#,
    );
    assert!(
        CarPhysicsConfig::from_documents(
            "NoRev".into(), StageSurface::Gravel, &common, &surf, Some(&no_rev_range), Some(&select_slot3),
        )
        .is_err(),
        "pack with no negative Reverse ratio must be rejected on cold load"
    );

    // 3. Declared FinalDriveOptions 99..=99 (no legal FD candidate) -> cold load returns Err!
    let bad_fd_range = parse_doc(
        r#"(("CarOptions"
            DriveOptions (":-D"
                Gears 8
                FinalDriveOptionsMin 99 FinalDriveOptionsMax 99
                DropGearOptionsMin 10 DropGearOptionsMax 10
                GearList01Pinion 10 GearList01Gear -32
                GearList02Pinion 0 GearList02Gear 0
                GearList03Pinion 11 GearList03Gear 34
                GearList09Pinion 13 GearList09Gear 47
                GearList10Pinion 20 GearList10Gear 18
            )))"#,
    );
    assert!(
        CarPhysicsConfig::from_documents(
            "NoFd".into(), StageSurface::Gravel, &common, &surf, Some(&bad_fd_range), Some(&select_slot3),
        )
        .is_err(),
        "pack with no legal FinalDrive candidate in declared range must be rejected on cold load"
    );

    // 4. Gears = 9 must cap to 8 (matching `gear_ids: [u32; 8]`), never reading FD slot 9 as 9th gear!
    let nine_gear_range = parse_doc(
        r#"(("CarOptions"
            DriveOptions (":-D"
                Gears 9
                FinalDriveOptionsMin 9 FinalDriveOptionsMax 9
                DropGearOptionsMin 10 DropGearOptionsMax 10
                GearList01Pinion 10 GearList01Gear -32
                GearList02Pinion 0 GearList02Gear 0
                GearList03Pinion 11 GearList03Gear 34
                GearList04Pinion 13 GearList04Gear 31
                GearList05Pinion 15 GearList05Gear 29
                GearList06Pinion 17 GearList06Gear 26
                GearList07Pinion 19 GearList07Gear 23
                GearList08Pinion 21 GearList08Gear 20
                GearList09Pinion 13 GearList09Gear 47
                GearList10Pinion 20 GearList10Gear 18
            )))"#,
    );
    let nine_cfg = CarPhysicsConfig::from_documents(
        "NineCap".into(),
        StageSurface::Gravel,
        &common,
        &surf,
        Some(&nine_gear_range),
        Some(&select_slot3),
    )
    .expect("9-gear request caps cleanly to 8 supported gears");
    assert_eq!(nine_cfg.drive.num_gears, 8);
    assert_eq!(nine_cfg.drive.gear_ratios.len(), 8);
    assert!(nine_cfg.drive.gear_ratios[0] < 0.0);
    assert_eq!(nine_cfg.drive.gear_ratios[1], 0.0);
}

#[test]
fn round2_reverse_lockout_parity_pending_and_already_engaged() {
    let cfg = base_cfg();

    // Case A: Request Reverse at rest (0 m/s), then accelerate to 3.1 m/s BEFORE engagement completes.
    // BOTH queued (`select_gear`/direct=None) and held (`direct_gear=Some(0)`) must drop to Neutral
    // and charge -0.08 gearbox wear identically.
    let mut pt_queued = PowertrainState::new(&cfg);
    let mut dmg_queued = VehicleDamageState::default();
    assert!(pt_queued.admit_gear_request(&cfg, &mut dmg_queued, 0, 0.0, 0.0, 1.0, true, false));
    assert_eq!((pt_queued.current_gear, pt_queued.target_gear, pt_queued.gear_engaged), (2, 0, true));
    for _ in 0..30 {
        let _ = step_powertrain(
            &cfg,
            &mut pt_queued,
            &mut dmg_queued,
            PowertrainStepInput {
                car_speed_mps: 3.1,
                direct_gear: None,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
    }

    let mut pt_held = PowertrainState::new(&cfg);
    let mut dmg_held = VehicleDamageState::default();
    let _ = step_powertrain(
        &cfg,
        &mut pt_held,
        &mut dmg_held,
        PowertrainStepInput {
            car_speed_mps: 0.0,
            direct_gear: Some(0),
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    assert_eq!((pt_held.current_gear, pt_held.target_gear), (2, 0));
    for _ in 0..30 {
        let _ = step_powertrain(
            &cfg,
            &mut pt_held,
            &mut dmg_held,
            PowertrainStepInput {
                car_speed_mps: 3.1,
                direct_gear: Some(0),
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
    }

    assert_eq!(pt_queued.current_gear, 1, "queued pending reverse must drop to Neutral past 3 m/s");
    assert_eq!(pt_queued.target_gear, 1);
    assert_eq!(pt_held.current_gear, 1, "held pending reverse must drop to Neutral past 3 m/s");
    assert_eq!(pt_held.target_gear, 1);
    assert!((dmg_queued.gearbox_health - 1.0).abs() < 1e-5);
    assert!((dmg_held.gearbox_health - 1.0).abs() < 1e-5);

    // Case B: Reverse ALREADY engaged `(0, 0, true)`, car rolls forward past 3.0 m/s (e.g. slope).
    // NEITHER queued (`direct_gear=None`) NOR held (`direct_gear=Some(0)`) may eject Reverse or charge wear!
    for held in [false, true] {
        let mut pt = PowertrainState::new(&cfg);
        let mut dmg = VehicleDamageState::default();
        pt.current_gear = 0;
        pt.target_gear = 0;
        pt.gear_engaged = true;
        for _ in 0..30 {
            let _ = step_powertrain(
                &cfg,
                &mut pt,
                &mut dmg,
                PowertrainStepInput {
                    car_speed_mps: 3.5,
                    direct_gear: held.then_some(0),
                    dt: FIXED_DT,
                    ..PowertrainStepInput::default()
                },
            );
        }
        assert_eq!(
            (pt.current_gear, pt.target_gear, pt.gear_engaged),
            (0, 0, true),
            "already-engaged Reverse must not be ejected at 3.5 m/s (held={held})"
        );
        assert_eq!(
            dmg.gearbox_health, 1.0,
            "already-engaged Reverse must not charge crunch wear (held={held})"
        );
    }
}

#[test]
fn round2_campaign_launch_and_restart_agree_for_all_dead_engine_causes() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);
    let cases = [
        (
            "catastrophic_kill",
            VehicleDamageState {
                engine_alive: false,
                ..VehicleDamageState::default()
            },
        ),
        (
            "oilless",
            VehicleDamageState {
                oil_level: 0.0,
                ..VehicleDamageState::default()
            },
        ),
        (
            "dead_oil_pump",
            VehicleDamageState {
                oil_pump_health: 0.05,
                ..VehicleDamageState::default()
            },
        ),
        (
            "three_dead_cylinders",
            VehicleDamageState {
                cylinder_damage: [0.85, 0.85, 0.85, 0.0],
                ..VehicleDamageState::default()
            },
        ),
    ];

    for (label, dmg) in cases {
        let mut sim = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        sim.set_stage_start_damage(dmg);
        let launch_pre = (
            sim.state.engine_rpm,
            sim.state.stalled,
            sim.powertrain.engine_omega,
            sim.powertrain.stalled,
            sim.state.starter_active,
            sim.powertrain.starter_active,
        );
        assert_eq!(
            launch_pre,
            (0.0, true, 0.0, true, false, false),
            "{label}: dead engine must launch at 0 RPM, stalled, no starter"
        );
        sim.step_fixed_once(&stage, CarInputs::default());
        let launch_post = (
            sim.state.engine_rpm,
            sim.state.stalled,
            sim.powertrain.engine_omega,
            sim.powertrain.stalled,
            sim.state.starter_active,
            sim.powertrain.starter_active,
        );

        sim.reset(&stage);
        let restart_pre = (
            sim.state.engine_rpm,
            sim.state.stalled,
            sim.powertrain.engine_omega,
            sim.powertrain.stalled,
            sim.state.starter_active,
            sim.powertrain.starter_active,
        );
        sim.step_fixed_once(&stage, CarInputs::default());
        let restart_post = (
            sim.state.engine_rpm,
            sim.state.stalled,
            sim.powertrain.engine_omega,
            sim.powertrain.stalled,
            sim.state.starter_active,
            sim.powertrain.starter_active,
        );

        assert_eq!(launch_pre, restart_pre, "{label}: launch vs restart pre-tick diverged");
        assert_eq!(launch_post, restart_post, "{label}: launch vs restart post-tick diverged");
    }
}

#[test]
fn round2_sparse_setup_import_matches_cold_load_and_preserves_explicit_zero() {
    // 1. Synthetic car with non-default common.lsp VCU thresholds (HB=1.0, LFB=0.0).
    let common = parse_doc(
        r#"(("PhysicsEngine" DefManager (("Car" ("CAR_ROOT"
            ControlUnit ("CU"
                CenterDiffHandbrakeRelease 1.0
                LeftFootBrakeThreshold 0.0
            )
            Drive ("D"
                DriveType 0
                CenterDiffMaxTorque 4000.0
            ))))))"#,
    );
    let empty_surf = parse_doc("((\"PhysicsEngine\"))");
    let stripped_vcu = parse_doc(
        r#"(("CarSetup"
            VehicleControlUnit (":-D" CenterDiffThrottle_00 0.50)))"#,
    );
    let cold_stripped = CarPhysicsConfig::from_documents(
        "SynthSparse".into(),
        StageSurface::Gravel,
        &common,
        &empty_surf,
        None,
        Some(&stripped_vcu),
    )
    .unwrap();
    let mut hot_stripped = CarPhysicsConfig::from_documents(
        "SynthSparse".into(),
        StageSurface::Gravel,
        &common,
        &empty_surf,
        None,
        None,
    )
    .unwrap();
    let sparse_doc = CarSetupDoc::from_lsp(&stripped_vcu, "stripped").unwrap();
    assert!(!sparse_doc.present.center_diff_handbrake_release);
    assert!(!sparse_doc.present.left_foot_brake_threshold);
    hot_stripped.apply_setup(&sparse_doc);
    assert_eq!(
        hot_stripped.drive.center_diff_handbrake_release,
        cold_stripped.drive.center_diff_handbrake_release
    );
    assert_eq!(hot_stripped.drive.center_diff_handbrake_release, 1.0);
    assert_eq!(
        hot_stripped.drive.left_foot_brake_threshold,
        cold_stripped.drive.left_foot_brake_threshold
    );
    assert_eq!(hot_stripped.drive.left_foot_brake_threshold, 0.0);

    // Explicit `0.0` in setup must NOT be conflated with omission!
    let explicit_zero = parse_doc(
        r#"(("CarSetup"
            VehicleControlUnit (":-D"
                CenterDiffHandbrakeRelease 0.0
                LeftFootBrakeThreshold 0.0
            )))"#,
    );
    let zero_doc = CarSetupDoc::from_lsp(&explicit_zero, "explicit_zero").unwrap();
    assert!(zero_doc.present.center_diff_handbrake_release);
    assert!(zero_doc.present.left_foot_brake_threshold);
    hot_stripped.apply_setup(&zero_doc);
    assert_eq!(hot_stripped.drive.center_diff_handbrake_release, 0.0);
    assert_eq!(hot_stripped.drive.left_foot_brake_threshold, 0.0);

    // 2. Real shipped Audi 200 quattro GrpA: stripping VCU thresholds from d_gravel.lsp must
    //    produce identical HB release (1.0), LFB (0.0), and rear axle torque at hb=0.75 cold vs hot.
    let audi_dir = Path::new("../../out/rbr_game/Physics/Audi 200 quattro GrpA");
    if audi_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let c = load(&audi_dir.join("common.lsp"));
        let s = load(&audi_dir.join("gravel.lsp"));
        let r = load(&audi_dir.join("r_gravel.lsp"));
        let full_setup_txt = std::fs::read_to_string(audi_dir.join("setups/d_gravel.lsp")).unwrap();
        let stripped_txt: String = full_setup_txt
            .lines()
            .filter(|l| {
                !l.contains("CenterDiffHandbrakeRelease") && !l.contains("LeftFootBrakeThreshold")
            })
            .map(|l| format!("{l}\n"))
            .collect();
        let full_lsp = parse_doc(&full_setup_txt);
        let stripped_lsp = parse_doc(&stripped_txt);

        let cold = CarPhysicsConfig::from_documents(
            "Audi200".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&stripped_lsp),
        ).unwrap();
        let mut hot = CarPhysicsConfig::from_documents(
            "Audi200".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&full_lsp),
        ).unwrap();
        let imported = CarSetupDoc::from_lsp(&stripped_lsp, "stripped").unwrap();
        hot.apply_setup(&imported);

        assert_eq!(hot.drive.center_diff_handbrake_release, cold.drive.center_diff_handbrake_release);
        assert_eq!(hot.drive.left_foot_brake_threshold, cold.drive.left_foot_brake_threshold);
        assert_eq!(hot.drive.center_diff_handbrake_release, 1.0);
        assert_eq!(hot.drive.left_foot_brake_threshold, 0.0);

        let step_probe = |cfg: &CarPhysicsConfig| {
            let mut pt = PowertrainState::new(cfg);
            pt.engine_omega = 500.0;
            step_powertrain(
                cfg,
                &mut pt,
                &mut VehicleDamageState::default(),
                PowertrainStepInput {
                    throttle: 1.0,
                    handbrake: 0.75,
                    wheel_omega: [40.0, 40.0, 20.0, 20.0],
                    car_speed_mps: 15.0,
                    auto_clutch: false,
                    dt: FIXED_DT,
                    ..PowertrainStepInput::default()
                },
            )
        };
        let out_cold = step_probe(&cold);
        let out_hot = step_probe(&hot);
        assert!(out_cold.wheel_drive_torque[2] > 500.0, "Audi HB=1.0 must keep rear coupled at 0.75 HB");
        assert!(
            (out_hot.wheel_drive_torque[2] - out_cold.wheel_drive_torque[2]).abs() < 1e-3,
            "cold vs hot rear torque diverged: {} vs {}",
            out_cold.wheel_drive_torque[2],
            out_hot.wheel_drive_torque[2]
        );
    }
}

#[test]
fn round2_brake_thermal_implicit_solver_cools_monotonically_at_dt_025() {
    let mut cfg = base_cfg();
    for w in &mut cfg.wheels {
        w.brake_thermal = BrakeThermalWheelConfig {
            mass_kg: 0.5,
            conv_factor: 120.0,
            layer_mass_pct: 0.03,
            spec_heat: 250.0,
            heat_abs_ratio: 0.75,
            plate_area: 0.30,
            vent_area: 0.0,
            int_convec: 5_000.0,
        };
    }
    for (t0, speed) in [(294.0f32, 110.0f32), (294.0, 800.0), (1300.0, 110.0)] {
        let mut pt = PowertrainState::new(&cfg);
        pt.brake_surf_temp_k = [t0; 4];
        pt.brake_core_temp_k = [t0; 4];
        let mut prev_max = t0;
        for step in 0..8 {
            let _ = step_brakes_and_thermal(
                &cfg,
                &mut pt,
                [speed / 0.3; 4],
                speed,
                293.15,
                0.0,
                0.0,
                0.25,
            );
            let ts = pt.brake_surf_temp_k[0];
            let tc = pt.brake_core_temp_k[0];
            assert!(
                ts.is_finite() && tc.is_finite(),
                "non-finite brake temps at t0={t0}, v={speed}, step={step}"
            );
            assert!(
                ts >= 293.15 - 1e-4 && tc >= 293.15 - 1e-4,
                "unbraked cooling undershot ambient: ts={ts}, tc={tc}"
            );
            assert!(
                ts <= prev_max + 1e-4 && tc <= prev_max + 1e-4,
                "unbraked light rotor heated up at dt=0.25, v={speed}, t0={t0}, step={step}: ts={ts}, tc={tc}, prev_max={prev_max}"
            );
            prev_max = ts.max(tc);
        }
        assert!(
            (pt.brake_surf_temp_k[0] - 293.15).abs() < 1.0,
            "should settle near ambient 293.15 K (got {})",
            pt.brake_surf_temp_k[0]
        );
    }
}

#[test]
fn round2_auto_shift_downshift_headroom_prevents_5th_6th_hunting_under_slip() {
    let mut cfg = base_cfg();
    // Aston Martin Vantage RGT-like 5th/6th overlap (`r5=5.6`, `r6=4.8`, `up5=7800`, `down6=6740`).
    cfg.drive.gear_ratios = vec![-12.0, 0.0, 14.0, 10.5, 8.0, 6.6, 5.6, 4.8];
    cfg.engine.rpm_limit = 8200.0;
    cfg.engine.upshift_rpm = [0.0, 0.0, 7800.0, 7800.0, 7800.0, 7800.0, 7800.0, 8100.0];
    cfg.engine.downshift_rpm = [0.0, 0.0, 0.0, 4200.0, 5000.0, 5800.0, 6200.0, 6740.0];
    cfg.eff_wheel_radius = 0.315;
    let stage = flat_test_stage(0);
    let mut sim = VehicleSim::new(
        cfg,
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    // Start in 6th gear (index 7) at the exact speed where 5th ground RPM is 7800 and 6th is 6686 <= 6740.
    let v_fwd = 7800.0 / (5.6 * (60.0 / std::f32::consts::TAU)) * 0.315;
    sim.powertrain.current_gear = 7;
    sim.powertrain.target_gear = 7;
    sim.powertrain.gear_engaged = true;
    sim.powertrain.engine_omega = 6686.0 * (std::f32::consts::TAU / 60.0);
    sim.state.forward_speed_mps = v_fwd;
    sim.state.engine_rpm = 6686.0;
    sim.step_fixed_once(
        &stage,
        CarInputs {
            throttle: 1.0,
            auto_shift: true,
            ..CarInputs::default()
        },
    );
    assert_eq!(
        sim.powertrain.target_gear, 7,
        "auto-shift must not downshift from 6th into 5th when 5th would immediately hit upshift/redline"
    );
}

#[test]
fn round3_sparse_roundtrip_partial_import_and_number_of_gears_match_cold_load() {
    // 1. Sparse Audi 200 setup round-trips via to_lsp_string() -> from_lsp() without inventing
    //    default HB=0.5 / LFB=0.2, and materialize_setup() populates inherited defaults cleanly.
    let audi_dir = Path::new("../../out/rbr_game/Physics/Audi 200 quattro GrpA");
    if audi_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let c = load(&audi_dir.join("common.lsp"));
        let s = load(&audi_dir.join("gravel.lsp"));
        let r = load(&audi_dir.join("r_gravel.lsp"));
        let full_setup = load(&audi_dir.join("setups/d_gravel.lsp"));
        let sparse_lsp = parse_doc(r#"(("CarSetup" Drive (":-D" MaxBrakePressureFront 4620000)))"#);

        let cold = CarPhysicsConfig::from_documents(
            "AudiCold".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&sparse_lsp),
        ).unwrap();
        let base_car = CarPhysicsConfig::from_documents(
            "AudiBase".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&full_setup),
        ).unwrap();

        let sparse_doc = CarSetupDoc::from_lsp(&sparse_lsp, "sparse").unwrap();
        let saved_txt = sparse_doc.to_lsp_string();
        assert!(!saved_txt.contains("CenterDiffHandbrakeRelease"));
        assert!(!saved_txt.contains("LeftFootBrakeThreshold"));
        let reloaded = CarSetupDoc::from_lsp(&parse_doc(&saved_txt), "reloaded").unwrap();
        assert!(!reloaded.present.center_diff_handbrake_release);
        assert!(!reloaded.present.left_foot_brake_threshold);

        let mut rt_car = base_car.clone();
        rt_car.apply_setup(&reloaded);
        assert_eq!(rt_car.drive.center_diff_handbrake_release, cold.drive.center_diff_handbrake_release);
        assert_eq!(rt_car.drive.center_diff_handbrake_release, 1.0);
        assert_eq!(rt_car.drive.left_foot_brake_threshold, 0.0);
        assert_eq!(rt_car.wheels[0].spring_stiffness, cold.wheels[0].spring_stiffness);

        // Materializing for Garage editing populates true inherited values and marks all present.
        let mat = base_car.materialize_setup(&sparse_doc);
        assert_eq!(mat.center_diff_handbrake_release, 1.0);
        assert_eq!(mat.left_foot_brake_threshold, 0.0);
        assert!(mat.present.max_brake_pressure_front);
        let mut mat_car = base_car.clone();
        mat_car.apply_setup(&mat);
        assert_eq!(mat_car.drive.center_diff_handbrake_release, 1.0);
    }

    // 2. Partial Abarth import (`SpringDamperLF DampingBump 7000`, omitting HS damping & bumpstops)
    //    must match cold load on LS damping, dependent 0.72*LS HS damping, and base bumpstop K,
    //    and `Drive NumberOfGears 5` must match cold load (`5` slots) both cold and live.
    let abarth_dir = Path::new("../../out/rbr_game/Physics/Abarth Grande Punto S2000");
    if abarth_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let c = load(&abarth_dir.join("common.lsp"));
        let s = load(&abarth_dir.join("gravel.lsp"));
        let r = load(&abarth_dir.join("r_gravel.lsp"));
        let full_setup = load(&abarth_dir.join("setups/d_gravel.lsp"));

        let partial_lsp = parse_doc(r#"(("CarSetup" SpringDamperLF (":-D" DampingBump 7000)))"#);
        let cold_p = CarPhysicsConfig::from_documents(
            "AbarthCold".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&partial_lsp),
        ).unwrap();
        let mut live_p = CarPhysicsConfig::from_documents(
            "AbarthLive".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&full_setup),
        ).unwrap();
        let partial_doc = CarSetupDoc::from_lsp(&partial_lsp, "partial").unwrap();
        live_p.apply_setup(&partial_doc);

        assert!((live_p.wheels[0].damp_bump_ls - cold_p.wheels[0].damp_bump_ls).abs() < 1e-3);
        assert!(
            (live_p.wheels[0].damp_bump_hs - cold_p.wheels[0].damp_bump_hs).abs() < 1e-3,
            "dependent HS damping mismatch: live={} vs cold={}",
            live_p.wheels[0].damp_bump_hs,
            cold_p.wheels[0].damp_bump_hs
        );
        assert!(
            (live_p.wheels[0].bumpstop_stiffness - cold_p.wheels[0].bumpstop_stiffness).abs() < 1e-3,
            "omitted bumpstop stiffness mismatch: live={} vs cold={}",
            live_p.wheels[0].bumpstop_stiffness,
            cold_p.wheels[0].bumpstop_stiffness
        );

        let five_gear_lsp = parse_doc(r#"(("CarSetup" Drive (":-D" NumberOfGears 5)))"#);
        let cold_5 = CarPhysicsConfig::from_documents(
            "Abarth5Cold".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&five_gear_lsp),
        ).unwrap();
        let mut live_5 = CarPhysicsConfig::from_documents(
            "Abarth5Live".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&full_setup),
        ).unwrap();
        live_5.apply_setup(&CarSetupDoc::from_lsp(&five_gear_lsp, "5g").unwrap());
        assert_eq!(cold_5.drive.num_gears, 5);
        assert_eq!(live_5.drive.num_gears, 5);
        assert_eq!(live_5.drive.gear_ratios.len(), 5);
    }
}

#[test]
fn round3_cancel_outgoing_reverse_and_neutral_settling_parity() {
    let cfg = base_cfg();

    // 1. Cancelling an outgoing shift from engaged Reverse (`(0, 1, true)`) at +3.1 m/s must keep
    //    Reverse engaged cleanly with ZERO crunch for both queued and held gates.
    for held in [false, true] {
        let mut pt = PowertrainState::new(&cfg);
        let mut dmg = VehicleDamageState::default();
        pt.current_gear = 0;
        pt.target_gear = 1;
        pt.gear_engaged = true;
        pt.shift_timer_s = 0.005;
        let ok = pt.admit_gear_request(&cfg, &mut dmg, 0, 3.1, 0.0, 0.0, true, held);
        assert!(ok, "cancelling outgoing shift from engaged Reverse must succeed (held={held})");
        assert_eq!((pt.current_gear, pt.target_gear, pt.gear_engaged), (0, 0, true));
        assert_eq!(dmg.gearbox_health, 1.0);
        assert!(!pt.last_shift_crunched);
    }

    // 2. Rejected pending Reverse shift at +3.000001 m/s must settle to IDENTICAL Neutral
    //    `(1, 1, true, 0.92)` for both queued (`direct_gear = None`) and held (`direct_gear = Some(0)`).
    let mut pt_q = PowertrainState::new(&cfg);
    let mut dmg_q = VehicleDamageState::default();
    assert!(pt_q.admit_gear_request(&cfg, &mut dmg_q, 0, 0.0, 0.0, 1.0, true, false));

    let mut pt_h = PowertrainState::new(&cfg);
    let mut dmg_h = VehicleDamageState::default();
    let _ = step_powertrain(
        &cfg,
        &mut pt_h,
        &mut dmg_h,
        PowertrainStepInput {
            car_speed_mps: 0.0,
            direct_gear: Some(0),
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );

    for _ in 0..60 {
        let _ = step_powertrain(
            &cfg,
            &mut pt_q,
            &mut dmg_q,
            PowertrainStepInput {
                car_speed_mps: 3.000_001,
                direct_gear: None,
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
        let _ = step_powertrain(
            &cfg,
            &mut pt_h,
            &mut dmg_h,
            PowertrainStepInput {
                car_speed_mps: 3.000_001,
                direct_gear: Some(0),
                dt: FIXED_DT,
                ..PowertrainStepInput::default()
            },
        );
    }
    assert_eq!((pt_q.current_gear, pt_q.target_gear, pt_q.gear_engaged), (1, 1, true));
    assert_eq!((pt_h.current_gear, pt_h.target_gear, pt_h.gear_engaged), (1, 1, true));
    assert!((dmg_q.gearbox_health - 1.0).abs() < 1e-5);
    assert!((dmg_h.gearbox_health - 1.0).abs() < 1e-5);
}

#[test]
fn round3_gear_fallback_searches_whole_table_viability_across_fd_candidates() {
    let common = parse_doc("((\"PhysicsEngine\"))");
    let surf = parse_doc("((\"PhysicsEngine\"))");
    // FD slot 9 has ratio 10.0 (individually legal in [0.2, 20], but Reverse -22 * 10 = -220 > 200!).
    // FD slot 10 has ratio 2.0 (Reverse -22 * 2 = -44, all forward gears finite and legal!).
    let range = parse_doc(
        r#"(("CarOptions"
            DriveOptions (":-D"
                Gears 8
                FinalDriveOptionsMin 9 FinalDriveOptionsMax 10
                GearList01Pinion 1 GearList01Gear -22
                GearList02Pinion 0 GearList02Gear 0
                GearList03Pinion 1 GearList03Gear 6
                GearList04Pinion 1 GearList04Gear 4
                GearList05Pinion 1 GearList05Gear 3
                GearList06Pinion 1 GearList06Gear 2
                GearList07Pinion 2 GearList07Gear 3
                GearList08Pinion 1 GearList08Gear 1
                GearList09Pinion 1 GearList09Gear 10
                GearList10Pinion 1 GearList10Gear 2
            )))"#,
    );
    for fd_req in [9, 999] {
        let setup = parse_doc(&format!(
            r#"(("CarSetup" Drive (":-D" GearId0 1 GearId1 2 GearId2 3 GearId3 4 GearId4 5 GearId5 6 GearId6 7 GearId7 8 FinalDriveId {fd_req})))"#
        ));
        let cfg = CarPhysicsConfig::from_documents(
            "FdSearch".into(), StageSurface::Gravel, &common, &surf, Some(&range), Some(&setup),
        )
        .expect("must fall back to viable FD slot 10 when slot 9 overflows Reverse");
        assert_eq!(cfg.drive.final_drive_id, 10);
        assert!((cfg.drive.gear_ratios[0] - (-44.0)).abs() < 1e-4);
        assert!((cfg.drive.gear_ratios[2] - 12.0).abs() < 1e-4);
    }
}

#[test]
fn round3_aston_redline_upshift_inhibits_sustained_slip_hunting_and_recovers_on_decel() {
    let mut cfg = base_cfg();
    cfg.drive.gear_ratios = vec![-12.0, 0.0, 14.0, 10.5, 8.0, 6.6, 5.6, 4.8];
    cfg.engine.rpm_limit = 8500.0;
    cfg.engine.upshift_rpm = [0.0, 0.0, 7800.0, 7800.0, 7800.0, 7800.0, 7800.0, 8400.0];
    cfg.engine.downshift_rpm = [0.0, 0.0, 0.0, 4200.0, 5000.0, 5800.0, 6200.0, 6740.0];
    cfg.eff_wheel_radius = 0.315;
    cfg.drive.upshift_delay_s = 0.05;
    cfg.drive.downshift_delay_s = 0.05;
    let stage = flat_test_stage(0);
    let mut sim = VehicleSim::new(
        cfg,
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );

    // Exact Sol repro: v = 43.884 m/s (rpm5_ground = 7450, rpm6_ground = 6385.7 <= 6740),
    // 13% wheelspin in 5th pushes rpm to 8418.5 >= 8500 * 0.99 (8415), no slip in 6th.
    let v_slip = 7450.0 / (5.6 * (60.0 / std::f32::consts::TAU)) * 0.315;
    sim.powertrain.current_gear = 6;
    sim.powertrain.target_gear = 6;
    sim.powertrain.gear_engaged = true;
    let mut transitions = Vec::new();
    let mut last_target = 6usize;
    for _ in 0..180 {
        let cur = sim.powertrain.current_gear;
        let rpm = if cur == 6 { 7450.0 * 1.13 } else { 6385.7 };
        sim.state.forward_speed_mps = v_slip;
        sim.state.engine_rpm = rpm;
        sim.powertrain.engine_omega = rpm * (std::f32::consts::TAU / 60.0);
        sim.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 1.0,
                auto_shift: true,
                ..CarInputs::default()
            },
        );
        if sim.powertrain.target_gear != last_target {
            last_target = sim.powertrain.target_gear;
            transitions.push(last_target);
        }
    }
    assert_eq!(
        transitions,
        vec![7],
        "redline upshift under sustained 13% slip must stay in 6th instead of hunting 5->6->5"
    );

    // Downshift recovery: once road speed falls below hysteresis floor (35.34 m/s), must downshift!
    let v_slow = 6000.0 / (5.6 * (60.0 / std::f32::consts::TAU)) * 0.315;
    for _ in 0..90 {
        sim.state.forward_speed_mps = v_slow;
        sim.state.engine_rpm = 5142.9;
        sim.powertrain.engine_omega = 5142.9 * (std::f32::consts::TAU / 60.0);
        sim.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 1.0,
                auto_shift: true,
                ..CarInputs::default()
            },
        );
        if sim.powertrain.target_gear == 6 {
            break;
        }
    }
    assert_eq!(
        sim.powertrain.target_gear, 6,
        "after slowing to 35.34 m/s, auto-shift must recover downshift back to 5th"
    );
}

#[test]
fn round4_gear_count_shrink_reconciles_live_actuator_and_drives_cleanly() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);
    let mut sim = VehicleSim::new(
        cfg,
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    // Engage 6th gear (index 7 in 8-entry table).
    sim.powertrain.current_gear = 7;
    sim.powertrain.target_gear = 7;
    sim.powertrain.gear_engaged = true;
    sim.state.gear_idx = 7;
    sim.state.target_gear = 7;

    let mut shorter = sim.config.extract_setup();
    shorter.number_of_gears = Some(5);
    sim.apply_setup(&shorter, None);

    assert_eq!(sim.config.drive.gear_ratios.len(), 5);
    assert_eq!(sim.powertrain.current_gear, 4);
    assert_eq!(sim.powertrain.target_gear, 4);
    assert!(sim.powertrain.gear_engaged);
    assert_eq!(sim.state.gear_idx, 4);
    assert!(sim.config.drive.total_ratio(sim.powertrain.current_gear) > 0.1);

    for _ in 0..300 {
        sim.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 1.0,
                ..CarInputs::default()
            },
        );
    }
    assert!(
        sim.state.forward_speed_mps > 2.0,
        "car must accelerate cleanly after live gear-count shrink (got {} m/s)",
        sim.state.forward_speed_mps
    );
}

#[test]
fn round4_repaired_panels_survive_unrelated_roof_impact_and_detach_on_new_relevant_hit() {
    use rbr_formats::sgc::SgcDetachablePanelKind;
    use rbr_physics::{DamageZone, apply_zone_impact_damage};

    let mut dmg = VehicleDamageState::default();
    let _ = apply_zone_impact_damage(DamageZone::SideLeft, 9_000.0, &mut dmg);
    let _ = apply_zone_impact_damage(DamageZone::RearCenter, 9_000.0, &mut dmg);
    assert!(dmg.is_panel_detached(SgcDetachablePanelKind::DoorLeft));
    assert!(dmg.is_panel_detached(SgcDetachablePanelKind::Exhaust));
    assert!(dmg.deform_zones[4] >= 0.78);
    assert!(dmg.deform_zones[2] >= 0.68);

    // Repair LeftDoor and Exhaust individually (WITHOUT repairing Bodywork / deform_zones).
    dmg.repair_part("LeftDoor");
    dmg.repair_part("exhaust");
    assert!(!dmg.is_panel_detached(SgcDetachablePanelKind::DoorLeft));
    assert!(!dmg.is_panel_detached(SgcDetachablePanelKind::Exhaust));

    // Unrelated 600 N·s roof hit must NOT re-detach LeftDoor or Exhaust from old deform_zones!
    let detached_roof = apply_zone_impact_damage(DamageZone::Roof, 600.0, &mut dmg);
    assert!(!detached_roof.contains(&SgcDetachablePanelKind::DoorLeft));
    assert!(!detached_roof.contains(&SgcDetachablePanelKind::Exhaust));
    assert!(!dmg.is_panel_detached(SgcDetachablePanelKind::DoorLeft));
    assert!(!dmg.is_panel_detached(SgcDetachablePanelKind::Exhaust));

    // Tiny glancing SideLeft graze (600 N·s) must also not immediately pop a freshly bolted door.
    let _ = apply_zone_impact_damage(DamageZone::SideLeft, 600.0, &mut dmg);
    assert!(!dmg.is_panel_detached(SgcDetachablePanelKind::DoorLeft));

    // A fresh heavy SideLeft crash DOES detach the repaired door.
    let detached_heavy = apply_zone_impact_damage(DamageZone::SideLeft, 9_000.0, &mut dmg);
    assert!(detached_heavy.contains(&SgcDetachablePanelKind::DoorLeft));
    assert!(dmg.is_panel_detached(SgcDetachablePanelKind::DoorLeft));
}

#[test]
fn round4_held_rejected_reverse_keeps_precedence_over_sequential_shift_up() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);
    let mut sim = VehicleSim::new(
        cfg,
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    let held_r = CarInputs {
        direct_gear: Some(0),
        ..CarInputs::default()
    };
    for _ in 0..60 {
        sim.state.forward_speed_mps = 3.1;
        sim.step_fixed_once(&stage, held_r);
    }
    assert_eq!((sim.powertrain.current_gear, sim.powertrain.target_gear, sim.powertrain.gear_engaged), (1, 1, true));
    assert!((sim.damage().gearbox_health - 1.0).abs() < 1e-5);

    // Queue sequential shift_up while Reverse H-gate stays continuously held at +3.1 m/s.
    sim.shift_up();
    for _ in 0..60 {
        sim.state.forward_speed_mps = 3.1;
        sim.step_fixed_once(&stage, held_r);
    }
    assert_eq!(
        (sim.powertrain.current_gear, sim.powertrain.target_gear, sim.powertrain.gear_engaged),
        (1, 1, true),
        "held rejected Reverse gate must override sequential shift_up and remain in Neutral"
    );
    assert!(
        (sim.damage().gearbox_health - 1.0).abs() < 1e-5,
        "A2-O3-3: held Reverse lockout must not subtract gearbox_health (got {})",
        sim.damage().gearbox_health
    );
}

#[test]
fn round4_partial_bumpstop_import_zero_hs_break_and_overflow_num_gears_parity() {
    // 1. Abarth incomplete 1-of-3 bumpstop file import must match cold load (265000, not 180000).
    let abarth_dir = Path::new("../../out/rbr_game/Physics/Abarth Grande Punto S2000");
    if abarth_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let c = load(&abarth_dir.join("common.lsp"));
        let s = load(&abarth_dir.join("gravel.lsp"));
        let r = load(&abarth_dir.join("r_gravel.lsp"));
        let full = load(&abarth_dir.join("setups/d_gravel.lsp"));
        let partial_bs = parse_doc(r#"(("CarSetup" Drive (":-D" BumpStopStiffnessFront_NGP 180000)))"#);

        let cold = CarPhysicsConfig::from_documents(
            "AbCold".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&partial_bs),
        ).unwrap();
        let mut live = CarPhysicsConfig::from_documents(
            "AbLive".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&full),
        ).unwrap();
        let doc = CarSetupDoc::from_lsp(&partial_bs, "partial_bs").unwrap();
        assert!(doc.present.front_bumpstop_file_invalid);
        let materialized = live.materialize_setup(&doc);
        live.apply_setup(&doc);
        assert!((cold.wheels[0].bumpstop_stiffness - 265_000.0).abs() < 1.0);
        assert!((live.wheels[0].bumpstop_stiffness - cold.wheels[0].bumpstop_stiffness).abs() < 1.0);

        let saved_lsp = parse_doc(&materialized.to_lsp_string());
        let saved_cold = CarPhysicsConfig::from_documents(
            "AbSaved".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&saved_lsp),
        ).unwrap();
        assert!((saved_cold.wheels[0].bumpstop_stiffness - cold.wheels[0].bumpstop_stiffness).abs() < 1.0);

        // Complete 3-key bumpstop triplets with any zero or negative value must also match cold load
        // (`265000 / 20000`) on direct live apply AND materialize -> save -> cold reload!
        for bad_bs_src in [
            r#"(("CarSetup" Drive (":-D" BumpStopStiffnessFront_NGP 180000 BumpStopDampingBumpFront_NGP 0 BumpStopDampingReboundFront_NGP 21500)))"#,
            r#"(("CarSetup" Drive (":-D" BumpStopStiffnessFront_NGP 0 BumpStopDampingBumpFront_NGP 20500 BumpStopDampingReboundFront_NGP 21500)))"#,
            r#"(("CarSetup" Drive (":-D" BumpStopStiffnessFront_NGP 180000 BumpStopDampingBumpFront_NGP 20500 BumpStopDampingReboundFront_NGP -100)))"#,
        ] {
            let bad_lsp = parse_doc(bad_bs_src);
            let bad_cold = CarPhysicsConfig::from_documents(
                "AbBadCold".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&bad_lsp),
            ).unwrap();
            let mut bad_live = CarPhysicsConfig::from_documents(
                "AbBadLive".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&full),
            ).unwrap();
            let bad_doc = CarSetupDoc::from_lsp(&bad_lsp, "bad_bs").unwrap();
            assert!(bad_doc.present.front_bumpstop_file_invalid);
            let bad_mat = bad_live.materialize_setup(&bad_doc);
            bad_live.apply_setup(&bad_doc);
            assert!((bad_live.wheels[0].bumpstop_stiffness - bad_cold.wheels[0].bumpstop_stiffness).abs() < 1.0);
            assert!((bad_live.wheels[0].bumpstop_damping - bad_cold.wheels[0].bumpstop_damping).abs() < 1.0);
            let bad_saved_cold = CarPhysicsConfig::from_documents(
                "AbBadSaved".into(),
                StageSurface::Gravel,
                &c,
                &s,
                Some(&r),
                Some(&parse_doc(&bad_mat.to_lsp_string())),
            ).unwrap();
            assert!((bad_saved_cold.wheels[0].bumpstop_stiffness - bad_cold.wheels[0].bumpstop_stiffness).abs() < 1.0);
            assert!((bad_saved_cold.wheels[0].bumpstop_damping - bad_cold.wheels[0].bumpstop_damping).abs() < 1.0);
        }
    }

    // 2. Citroen C2 R2 Max: BumpHighSpeedBreak=0.0 (clamps to 0.30) with omitted DampingBumpHighSpeed
    //    must keep present.damping_bump_high_speed = false and derive 5040.0 (matching cold load).
    let c2_dir = Path::new("../../out/rbr_game/Physics/Citroen C2 R2 Max");
    if c2_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let c = load(&c2_dir.join("common.lsp"));
        let s = load(&c2_dir.join("gravel.lsp"));
        let r = load(&c2_dir.join("r_gravel.lsp"));
        let full = load(&c2_dir.join("setups/d_gravel.lsp"));
        let zero_brk = parse_doc(
            r#"(("CarSetup" SpringDamperLF (":-D" DampingBump 7000 BumpHighSpeedBreak 0.0)))"#,
        );

        let cold = CarPhysicsConfig::from_documents(
            "C2Cold".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&zero_brk),
        ).unwrap();
        let mut live = CarPhysicsConfig::from_documents(
            "C2Live".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&full),
        ).unwrap();
        let doc = CarSetupDoc::from_lsp(&zero_brk, "zero_brk").unwrap();
        assert!(!doc.present.corners[0].damping_bump_high_speed);
        let saved_txt = doc.to_lsp_string();
        assert!(!saved_txt.contains("DampingBumpHighSpeed"));
        live.apply_setup(&doc);
        assert!((cold.wheels[0].damp_bump_hs - 5040.0).abs() < 1.0);
        assert!((live.wheels[0].damp_bump_hs - cold.wheels[0].damp_bump_hs).abs() < 1.0);
    }

    // 3. Audi 200 quattro GrpA (5-speed, base 7 gears): NumberOfGears=1e39 overflows f32 and must
    //    fall back identically to 7 gears on both cold load and live apply_setup.
    let audi_dir = Path::new("../../out/rbr_game/Physics/Audi 200 quattro GrpA");
    if audi_dir.exists() {
        let load = |p: &Path| LspDocument::parse_bytes(&std::fs::read(p).unwrap()).unwrap();
        let c = load(&audi_dir.join("common.lsp"));
        let s = load(&audi_dir.join("gravel.lsp"));
        let r = load(&audi_dir.join("r_gravel.lsp"));
        let full = load(&audi_dir.join("setups/d_gravel.lsp"));
        let huge_ng = parse_doc(r#"(("CarSetup" Drive (":-D" NumberOfGears 1e39)))"#);

        let cold = CarPhysicsConfig::from_documents(
            "AudiColdNg".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&huge_ng),
        ).unwrap();
        let mut live = CarPhysicsConfig::from_documents(
            "AudiLiveNg".into(), StageSurface::Gravel, &c, &s, Some(&r), Some(&full),
        ).unwrap();
        live.apply_setup(&CarSetupDoc::from_lsp(&huge_ng, "huge_ng").unwrap());
        assert_eq!(cold.drive.num_gears, 7);
        assert_eq!(live.drive.num_gears, 7);
    }
}

#[test]
fn round4_redline_latch_observes_early_lift_and_brake_during_hold_cooldown() {
    let mut cfg = base_cfg();
    cfg.drive.gear_ratios = vec![-12.0, 0.0, 14.0, 10.5, 8.0, 6.6, 5.6, 4.8];
    cfg.engine.rpm_limit = 8500.0;
    cfg.engine.upshift_rpm = [0.0, 0.0, 7800.0, 7800.0, 7800.0, 7800.0, 7800.0, 8400.0];
    cfg.engine.downshift_rpm = [0.0, 0.0, 0.0, 4200.0, 5000.0, 5800.0, 6200.0, 6740.0];
    cfg.eff_wheel_radius = 0.315;
    cfg.drive.upshift_delay_s = 0.35;
    cfg.drive.downshift_delay_s = 0.35;
    let stage = flat_test_stage(0);
    let v_slip = 7450.0 / (5.6 * (60.0 / std::f32::consts::TAU)) * 0.315;

    for mode in ["early_lift", "early_brake"] {
        let mut sim = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        sim.powertrain.current_gear = 6;
        sim.powertrain.target_gear = 6;
        sim.powertrain.gear_engaged = true;

        // Tick 0: redline protection upshifts 5 -> 6 and starts 350 ms hold timer.
        sim.state.forward_speed_mps = v_slip;
        sim.state.engine_rpm = 7450.0 * 1.13;
        sim.powertrain.engine_omega = (7450.0 * 1.13) * (std::f32::consts::TAU / 60.0);
        sim.step_fixed_once(
            &stage,
            CarInputs {
                throttle: 1.0,
                auto_shift: true,
                ..CarInputs::default()
            },
        );
        assert_eq!(sim.powertrain.target_gear, 7);

        // Next 30 ticks (~100 ms, well inside 350 ms hold): lift throttle or press brake.
        for _ in 0..30 {
            sim.state.forward_speed_mps = v_slip;
            sim.state.engine_rpm = 6385.7;
            sim.powertrain.engine_omega = 6385.7 * (std::f32::consts::TAU / 60.0);
            let inputs = if mode == "early_lift" {
                CarInputs {
                    throttle: 0.0,
                    brake: 0.0,
                    auto_shift: true,
                    ..CarInputs::default()
                }
            } else {
                CarInputs {
                    throttle: 1.0,
                    brake: 0.6,
                    auto_shift: true,
                    ..CarInputs::default()
                }
            };
            sim.step_fixed_once(&stage, inputs);
            // Must NOT bypass the 350 ms hold timer!
            assert_eq!(sim.powertrain.target_gear, 7, "{mode}: must respect shift hold timer");
        }

        // Return to WOT and let the 350 ms hold expire: cleared latch must allow downshift to 5th!
        let mut downshifted = false;
        for _ in 0..120 {
            sim.state.forward_speed_mps = v_slip;
            sim.state.engine_rpm = 6385.7;
            sim.powertrain.engine_omega = 6385.7 * (std::f32::consts::TAU / 60.0);
            sim.step_fixed_once(
                &stage,
                CarInputs {
                    throttle: 1.0,
                    auto_shift: true,
                    ..CarInputs::default()
                },
            );
            if sim.powertrain.target_gear == 6 {
                downshifted = true;
                break;
            }
        }
        assert!(
            downshifted,
            "{mode}: 100 ms input during 350 ms hold must clear redline latch so downshift occurs after hold"
        );
    }
}

#[test]
fn round5_queued_commands_preserve_held_reverse_latch_while_standalone_queues_charge() {
    let cfg = base_cfg();
    let stage = flat_test_stage(0);
    let held_r = CarInputs {
        direct_gear: Some(0),
        ..CarInputs::default()
    };

    // With Reverse continuously held at +3.1 m/s, queued Neutral, 1st, shift_up, and shift_down
    // must NEVER clear the held-gate latch or re-fire crunch; physically releasing and re-pressing
    // Reverse MUST fire `last_shift_crunched` once while keeping `gearbox_health == 1.0` (`A2-O3-3`).
    for cmd_kind in ["shift_up", "shift_down", "select_1st", "select_neutral"] {
        let mut sim = VehicleSim::new(
            cfg.clone(),
            TyreCompound::default_for(StageSurface::Gravel),
            &stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        let mut initial_crunches = 0usize;
        for _ in 0..60 {
            sim.state.forward_speed_mps = 3.1;
            sim.step_fixed_once(&stage, held_r);
            if sim.state.last_shift_crunched {
                initial_crunches += 1;
            }
        }
        assert_eq!(initial_crunches, 1, "{cmd_kind}: initial held Reverse must crunch exactly once");
        assert!((sim.damage().gearbox_health - 1.0).abs() < 1e-5);

        sim.state.forward_speed_mps = 3.1;
        match cmd_kind {
            "shift_up" => sim.shift_up(),
            "shift_down" => sim.shift_down(),
            "select_1st" => sim.select_gear(2),
            "select_neutral" => sim.select_gear(1),
            _ => unreachable!(),
        }
        let mut extra_crunches = 0usize;
        for _ in 0..60 {
            sim.state.forward_speed_mps = 3.1;
            sim.step_fixed_once(&stage, held_r);
            if sim.state.last_shift_crunched {
                extra_crunches += 1;
            }
        }
        assert_eq!(
            (sim.powertrain.current_gear, sim.powertrain.target_gear, sim.powertrain.gear_engaged),
            (1, 1, true),
            "{cmd_kind}: held Reverse must remain settled in Neutral"
        );
        assert_eq!(
            extra_crunches, 0,
            "{cmd_kind}: queued command must not re-fire crunch on continuously held Reverse"
        );
        assert!((sim.damage().gearbox_health - 1.0).abs() < 1e-5);

        // Physically release H-shifter gate for one tick, then re-slam Reverse -> crunches once!
        sim.state.forward_speed_mps = 3.1;
        sim.step_fixed_once(&stage, CarInputs::default());
        let mut repress_crunches = 0usize;
        for _ in 0..60 {
            sim.state.forward_speed_mps = 3.1;
            sim.step_fixed_once(&stage, held_r);
            if sim.state.last_shift_crunched {
                repress_crunches += 1;
            }
        }
        assert_eq!(
            repress_crunches, 1,
            "{cmd_kind}: physical release + repress must crunch once"
        );
        assert!((sim.damage().gearbox_health - 1.0).abs() < 1e-5);
    }

    // Standalone queued Reverse attempts (no held H-shifter gate) still fire crunch each attempt
    // while keeping `gearbox_health == 1.0` (`A2-O3-3`).
    let mut sim_q = VehicleSim::new(
        cfg.clone(),
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    sim_q.state.forward_speed_mps = 3.1;
    sim_q.select_gear(0);
    assert!(sim_q.state.last_shift_crunched);
    sim_q.select_gear(0);
    assert!(sim_q.state.last_shift_crunched);
    sim_q.select_gear(0);
    assert!(sim_q.state.last_shift_crunched);
    assert!((sim_q.damage().gearbox_health - 1.0).abs() < 1e-5);

    // Round 6 Finding #2A: boundary speed flutter (`3.01 -> 3.00 -> 3.01` repeated 10x) under an
    // unbroken physical Reverse hold (no release, no engagement) must crunch ONLY ONCE.
    let mut sim_flut = VehicleSim::new(
        cfg.clone(),
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    let mut flut_crunches = 0usize;
    for _ in 0..12 {
        sim_flut.state.forward_speed_mps = 3.01;
        sim_flut.step_fixed_once(&stage, held_r);
        flut_crunches += usize::from(sim_flut.state.last_shift_crunched);
        sim_flut.state.forward_speed_mps = 3.00;
        sim_flut.step_fixed_once(&stage, held_r);
        flut_crunches += usize::from(sim_flut.state.last_shift_crunched);
    }
    sim_flut.state.forward_speed_mps = 3.01;
    sim_flut.step_fixed_once(&stage, held_r);
    flut_crunches += usize::from(sim_flut.state.last_shift_crunched);
    assert_eq!(flut_crunches, 1, "unbroken held Reverse speed flutter must crunch only once");
    assert!((sim_flut.damage().gearbox_health - 1.0).abs() < 1e-5);

    // Releasing the physical shifter mid-pending-shift after prior held rejection must not re-crunch,
    // both when releasing at `> 3.0` AND when releasing at `<= 3.0` before crossing `> 3.0` on a later tick!
    sim_flut.state.forward_speed_mps = 3.00;
    sim_flut.step_fixed_once(&stage, held_r);
    sim_flut.state.forward_speed_mps = 3.01;
    sim_flut.step_fixed_once(&stage, CarInputs::default());
    assert!(
        !sim_flut.state.last_shift_crunched,
        "releasing held Reverse mid-pending-shift at 3.01 must not re-crunch"
    );

    // Round 7 Finding #1: `(3.01, R) -> (3.00, R) -> (3.00, None) -> (3.01, None)` must not re-crunch
    // (no new Reverse request), while a subsequent fresh queued `select_gear(0)` at `3.01` crunches.
    let mut sim_rel = VehicleSim::new(
        cfg.clone(),
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    sim_rel.state.forward_speed_mps = 3.01;
    sim_rel.step_fixed_once(&stage, held_r);
    assert!(sim_rel.state.last_shift_crunched);
    sim_rel.state.forward_speed_mps = 3.00;
    sim_rel.step_fixed_once(&stage, held_r);
    sim_rel.state.forward_speed_mps = 3.00;
    sim_rel.step_fixed_once(&stage, CarInputs::default());
    sim_rel.state.forward_speed_mps = 3.01;
    sim_rel.step_fixed_once(&stage, CarInputs::default());
    assert!(
        !sim_rel.state.last_shift_crunched,
        "releasing held Reverse at 3.00 then crossing 3.01 passively must not re-crunch"
    );
    // Fresh queued Reverse request after release still crunches independently!
    sim_rel.state.forward_speed_mps = 3.01;
    sim_rel.select_gear(0);
    assert!(sim_rel.state.last_shift_crunched);
    assert!((sim_rel.damage().gearbox_health - 1.0).abs() < 1e-5);

    // Round 6 Finding #2B: pending held Reverse at 3.00 + queued `select_gear(0)` at 3.01 + next
    // held Reverse tick at 3.01 must crunch ONLY ONCE.
    let mut sim_mix = VehicleSim::new(
        cfg.clone(),
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    sim_mix.state.forward_speed_mps = 3.00;
    sim_mix.step_fixed_once(&stage, held_r);
    assert!(!sim_mix.state.last_shift_crunched);
    sim_mix.state.forward_speed_mps = 3.01;
    sim_mix.select_gear(0);
    assert!(sim_mix.state.last_shift_crunched);
    sim_mix.state.forward_speed_mps = 3.01;
    sim_mix.step_fixed_once(&stage, held_r);
    assert!(
        !sim_mix.state.last_shift_crunched,
        "queued Reverse + next held Reverse tick on active hold must not double-crunch"
    );
    assert!((sim_mix.damage().gearbox_health - 1.0).abs() < 1e-5);

    // Same-tick queued `select_gear(0)` followed immediately by held Reverse tick (no prior hold)
    // also arbitrates to a single crunch with zero wear.
    let mut sim_same = VehicleSim::new(
        cfg,
        TyreCompound::default_for(StageSurface::Gravel),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    sim_same.state.forward_speed_mps = 3.01;
    sim_same.select_gear(0);
    assert!(sim_same.state.last_shift_crunched);
    sim_same.state.forward_speed_mps = 3.01;
    sim_same.step_fixed_once(&stage, held_r);
    assert!(
        !sim_same.state.last_shift_crunched,
        "same-tick queued + held Reverse must arbitrate to single crunch"
    );
    assert!((sim_same.damage().gearbox_health - 1.0).abs() < 1e-5);
}

#[test]
fn round6_bumpstop_layer_atomicity_and_garage_inheritance_preservation() {
    let ab_dir = Path::new("../../out/rbr_game/Physics/Abarth Grande Punto S2000");
    if !ab_dir.exists() {
        return;
    }
    let common_raw = std::fs::read_to_string(ab_dir.join("common.lsp")).unwrap();
    let surf_raw = std::fs::read_to_string(ab_dir.join("gravel.lsp")).unwrap();
    let range_raw = std::fs::read_to_string(ab_dir.join("r_gravel.lsp")).unwrap();
    let full_raw = std::fs::read_to_string(ab_dir.join("setups/d_gravel.lsp")).unwrap();

    // 1. Layered `common.lsp` Drive triplet (300k / 21k / 25k): partial 1-key user setup AND
    //    complete 3-key user setup with zero damping must resolve identically cold vs live to 300k.
    let common_with_drive_bs = common_raw.replacen(
        "(\"Drive\"",
        "(\"Drive\"\n\t  BumpStopStiffnessFront_NGP 300000\n\t  BumpStopDampingBumpFront_NGP 21000\n\t  BumpStopDampingReboundFront_NGP 25000",
        1,
    );
    assert_ne!(common_with_drive_bs, common_raw);
    let c_layer = parse_doc(&common_with_drive_bs);
    let s_doc = parse_doc(&surf_raw);
    let r_doc = parse_doc(&range_raw);
    let full_doc = parse_doc(&full_raw);
    for (label, txt) in [
        (
            "missing_2_keys",
            r#"(("CarSetup" Drive (":-D" BumpStopStiffnessFront_NGP 180000)))"#,
        ),
        (
            "zero_bump_damping",
            r#"(("CarSetup" Drive (":-D" BumpStopStiffnessFront_NGP 180000 BumpStopDampingBumpFront_NGP 0 BumpStopDampingReboundFront_NGP 21500)))"#,
        ),
    ] {
        let user_lsp = parse_doc(txt);
        let cold = CarPhysicsConfig::from_documents(
            "AbLayerCold".into(),
            StageSurface::Gravel,
            &c_layer,
            &s_doc,
            Some(&r_doc),
            Some(&user_lsp),
        )
        .unwrap();
        let mut live = CarPhysicsConfig::from_documents(
            "AbLayerLive".into(),
            StageSurface::Gravel,
            &c_layer,
            &s_doc,
            Some(&r_doc),
            Some(&full_doc),
        )
        .unwrap();
        let parsed = CarSetupDoc::from_lsp(&user_lsp, label).unwrap();
        live.apply_setup(&parsed);
        assert!(
            (cold.wheels[0].bumpstop_stiffness - 300_000.0).abs() < 1.0,
            "{label}: cold expected 300000, got {}",
            cold.wheels[0].bumpstop_stiffness
        );
        assert!(
            (live.wheels[0].bumpstop_stiffness - cold.wheels[0].bumpstop_stiffness).abs() < 1.0,
            "{label}: live ({}) != cold ({})",
            live.wheels[0].bumpstop_stiffness,
            cold.wheels[0].bumpstop_stiffness
        );
        assert!(
            (live.wheels[0].bumpstop_damping - cold.wheels[0].bumpstop_damping).abs() < 1.0,
            "{label}: live damp ({}) != cold ({})",
            live.wheels[0].bumpstop_damping,
            cold.wheels[0].bumpstop_damping
        );
    }

    // 2. Asymmetric LF=290k / RF=265k inherited per-wheel defaults must be preserved through
    //    Garage materialization, live apply, and `.lsp` save/reload when no explicit override exists.
    let c_base = parse_doc(&common_raw);
    let mut asym_surf = surf_raw.clone();
    // Replace only the first `BumpRubberStiffness` occurrence (CAR_WHEEL_LF) with 290000.
    let needle = "BumpRubberStiffness";
    let pos = asym_surf.find(needle).expect("gravel.lsp BumpRubberStiffness");
    let line_end = asym_surf[pos..].find('\n').map_or(asym_surf.len(), |n| pos + n);
    asym_surf.replace_range(pos..line_end, "BumpRubberStiffness\t\t290000");
    let s_asym = parse_doc(&asym_surf);
    let bad_triplet = parse_doc(
        r#"(("CarSetup" Drive (":-D" BumpStopStiffnessFront_NGP 180000 BumpStopDampingBumpFront_NGP 0 BumpStopDampingReboundFront_NGP 21500)))"#,
    );
    let asym_cold = CarPhysicsConfig::from_documents(
        "AsymCold".into(),
        StageSurface::Gravel,
        &c_base,
        &s_asym,
        Some(&r_doc),
        Some(&bad_triplet),
    )
    .unwrap();
    assert!((asym_cold.wheels[0].bumpstop_stiffness - 290_000.0).abs() < 1.0);
    assert!((asym_cold.wheels[1].bumpstop_stiffness - 265_000.0).abs() < 1.0);
    assert!(!asym_cold.front_bumpstop_override_active);

    let asym_base_full = CarPhysicsConfig::from_documents(
        "AsymLive".into(),
        StageSurface::Gravel,
        &c_base,
        &s_asym,
        Some(&r_doc),
        Some(&full_doc),
    )
    .unwrap();
    let bad_doc = CarSetupDoc::from_lsp(&bad_triplet, "bad").unwrap();
    let mat = asym_base_full.materialize_setup(&bad_doc);
    assert_eq!(mat.bumpstop_stiffness_front_ngp, None);
    let mut mat_live = asym_base_full.clone();
    mat_live.apply_setup(&mat);
    assert!((mat_live.wheels[0].bumpstop_stiffness - 290_000.0).abs() < 1.0);
    assert!((mat_live.wheels[1].bumpstop_stiffness - 265_000.0).abs() < 1.0);
    let mat_saved_cold = CarPhysicsConfig::from_documents(
        "AsymSaved".into(),
        StageSurface::Gravel,
        &c_base,
        &s_asym,
        Some(&r_doc),
        Some(&parse_doc(&mat.to_lsp_string())),
    )
    .unwrap();
    assert!((mat_saved_cold.wheels[0].bumpstop_stiffness - 290_000.0).abs() < 1.0);
    assert!((mat_saved_cold.wheels[1].bumpstop_stiffness - 265_000.0).abs() < 1.0);

    // 3. Lower adjustment max (`BumpStopStiffnessMax_NGP = 200000`) with inherited 265k default:
    //    materialized live apply and save/reload must keep 265k unclamped until explicitly edited.
    let low_max_range = range_raw.replacen("750000", "200000", 1);
    let r_low = parse_doc(&low_max_range);
    let low_cold = CarPhysicsConfig::from_documents(
        "LowMaxCold".into(),
        StageSurface::Gravel,
        &c_base,
        &s_doc,
        Some(&r_low),
        Some(&bad_triplet),
    )
    .unwrap();
    assert!((low_cold.wheels[0].bumpstop_stiffness - 265_000.0).abs() < 1.0);
    let low_full = CarPhysicsConfig::from_documents(
        "LowMaxLive".into(),
        StageSurface::Gravel,
        &c_base,
        &s_doc,
        Some(&r_low),
        Some(&full_doc),
    )
    .unwrap();
    let low_mat = low_full.materialize_setup(&bad_doc);
    assert_eq!(low_mat.bumpstop_stiffness_front_ngp, None);
    let mut low_mat_live = low_full.clone();
    low_mat_live.apply_setup(&low_mat);
    assert!((low_mat_live.wheels[0].bumpstop_stiffness - 265_000.0).abs() < 1.0);
    let low_saved_cold = CarPhysicsConfig::from_documents(
        "LowMaxSaved".into(),
        StageSurface::Gravel,
        &c_base,
        &s_doc,
        Some(&r_low),
        Some(&parse_doc(&low_mat.to_lsp_string())),
    )
    .unwrap();
    assert!((low_saved_cold.wheels[0].bumpstop_stiffness - 265_000.0).abs() < 1.0);
}
