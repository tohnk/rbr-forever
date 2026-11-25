//! Phase 5 Section 2a (`rbr-physics`: tyres, surfaces, suspension/steering kinematics, car config)
//! property-based invariants (`proptest`) and deterministic regression tests.
//!
//! Covers every Tier 1 and Tier 2 correctness finding verified against `RichardBurnsRally_SSE.exe`
//! and `NGP.dll` rev 779, plus metamorphic symmetry, friction-budget, and robustness invariants.

use std::path::Path;

use glam::Vec3;
use proptest::prelude::*;
use rbr_formats::lsp::LspDocument;
use rbr_formats::setup::{CarSetupDoc, CarSetupRanges};
use rbr_formats::vfs::RbrVfs;
use rbr_physics::*;

fn game_root() -> &'static Path {
    Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../../out/rbr_game"))
}

fn base_tyre_input<'a>(
    tyre: &'a TyreCompound,
    surface: &'a SurfaceMaterial,
) -> TyreStepInput<'a> {
    TyreStepInput {
        tyre,
        surface,
        normal_load_n: 2_900.0,
        v_long: 25.0,
        v_lat: 2.0,
        wheel_omega: 25.0 / 0.315,
        spin_angle: 0.0,
        spin_inertia: 1.2,
        drive_torque_nm: 0.0,
        brake_torque_max_nm: 0.0,
        radius: 0.315,
        pressure_pa: 215_000.0,
        ambient_temp_k: 293.15,
        weather_wetness: 0.0,
        tyre_heat_scale: 1.0,
        camber_sin_left: 0.0,
        inclination_sin_outward: 0.0,
        dt: FIXED_DT,
    }
}

// ============================================================================
// Property-based metamorphic & invariant tests (`proptest`)
// ============================================================================

proptest! {
    #![proptest_config(ProptestConfig {
        cases: 256,
        failure_persistence: None,
        ..ProptestConfig::default()
    })]

    #[test]
    fn prop_tyre_left_right_mirror_symmetry(
        surf_idx in 0usize..3,
        fz in 20.0f32..9_000.0,
        v_long in -35.0f32..55.0,
        v_lat in -15.0f32..15.0,
        slip_v in -15.0f32..15.0,
        camber_sin in -0.20f32..0.20,
        drive_torque in -1_500.0f32..2_500.0,
        brake_torque in 0.0f32..3_000.0,
    ) {
        let (tyre, surface) = match surf_idx {
            0 => (TyreCompound::default_for(StageSurface::Tarmac), SurfaceMaterial::synthetic_tarmac()),
            1 => (TyreCompound::default_for(StageSurface::Gravel), SurfaceMaterial::synthetic_gravel()),
            _ => (TyreCompound::default_for(StageSurface::Snow), SurfaceMaterial::synthetic_snow()),
        };
        let r = tyre.outer_radius();
        let inp_a = TyreStepInput {
            tyre: &tyre,
            surface: &surface,
            normal_load_n: fz,
            v_long,
            v_lat,
            wheel_omega: (v_long + slip_v) / r,
            spin_angle: 0.5,
            spin_inertia: 1.2,
            drive_torque_nm: drive_torque,
            brake_torque_max_nm: brake_torque,
            radius: r,
            pressure_pa: 215_000.0,
            ambient_temp_k: 293.15,
            weather_wetness: 0.0,
            tyre_heat_scale: 1.0,
            camber_sin_left: camber_sin,
            inclination_sin_outward: camber_sin.abs(),
            dt: FIXED_DT,
        };
        let inp_b = TyreStepInput {
            v_lat: -v_lat,
            camber_sin_left: -camber_sin,
            ..inp_a
        };

        let mut st_a = TyreDynamicState::new(tyre.optimal_temp_k);
        let mut st_b = TyreDynamicState::new(tyre.optimal_temp_k);
        let a = step_tyre_forces(&inp_a, &mut st_a);
        let b = step_tyre_forces(&inp_b, &mut st_b);

        prop_assert!(a.force_long.is_finite() && a.force_lat.is_finite() && a.aligning_torque_mz.is_finite());
        prop_assert!((a.force_long - b.force_long).abs() < 1e-3, "Fx asymmetry: {} vs {}", a.force_long, b.force_long);
        prop_assert!((a.force_lat + b.force_lat).abs() < 1e-3, "Fy mirror mismatch: {} vs {}", a.force_lat, b.force_lat);
        prop_assert!((a.aligning_torque_mz + b.aligning_torque_mz).abs() < 1e-3, "Mz mirror mismatch: {} vs {}", a.aligning_torque_mz, b.aligning_torque_mz);
        prop_assert!((a.next_wheel_omega - b.next_wheel_omega).abs() < 1e-4);
    }

    #[test]
    fn prop_tyre_combined_tarmac_friction_budget(
        fz in 20.0f32..9_000.0,
        v_long in -40.0f32..55.0,
        v_lat in -14.0f32..14.0,
        slip_v in -18.0f32..18.0,
        drive_torque in -2_000.0f32..2_500.0,
        brake_torque in 0.0f32..3_500.0,
    ) {
        let tyre = TyreCompound::default_for(StageSurface::Tarmac);
        let surface = SurfaceMaterial::synthetic_tarmac();
        let r = tyre.outer_radius();
        let inp = TyreStepInput {
            tyre: &tyre,
            surface: &surface,
            normal_load_n: fz,
            v_long,
            v_lat,
            wheel_omega: (v_long + slip_v) / r,
            spin_angle: 0.0,
            spin_inertia: 1.2,
            drive_torque_nm: drive_torque,
            brake_torque_max_nm: brake_torque,
            radius: r,
            pressure_pa: 215_000.0,
            ambient_temp_k: 293.15,
            weather_wetness: 0.0,
            tyre_heat_scale: 1.0,
            camber_sin_left: 0.0,
            inclination_sin_outward: 0.0,
            dt: FIXED_DT,
        };
        let mut st = TyreDynamicState::new(tyre.optimal_temp_k);
        let out = step_tyre_forces(&inp, &mut st);
        let a_mu = tyre.sample_load_curve(&tyre.cornering_grip_factor, fz);
        let b_mu = tyre.sample_load_curve(&tyre.traction_grip_factor, fz);
        let max_peak = 2.0 * out.effective_mu * a_mu.max(b_mu) / (a_mu + b_mu);
        let ratio = out.force_long.hypot(out.force_lat) / (max_peak * fz).max(1e-3);
        prop_assert!(
            ratio <= 1.01,
            "combined tarmac force exceeded friction budget: ratio={ratio:.4} Fz={fz} v=({v_long},{v_lat}) F=({},{})",
            out.force_long,
            out.force_lat
        );
    }

    #[test]
    fn prop_tyre_degenerate_inputs_never_panic_or_poison(
        fz in prop_oneof![Just(f32::NAN), Just(f32::INFINITY), Just(-500.0f32), Just(0.0f32), 0.0f32..10_000.0],
        radius in prop_oneof![Just(f32::NAN), Just(0.0f32), Just(0.05f32), Just(0.19f32), 0.15f32..0.50],
        v_lat in prop_oneof![Just(f32::NAN), Just(f32::NEG_INFINITY), -50.0f32..50.0],
        camber in prop_oneof![Just(f32::NAN), -2.0f32..2.0],
        dt in prop_oneof![Just(f32::NAN), Just(0.0f32), Just(-0.01f32), 0.0001f32..0.05],
        active_sec in 0usize..24,
    ) {
        let tyre = TyreCompound::default_for(StageSurface::Tarmac);
        let surface = SurfaceMaterial::synthetic_tarmac();
        let valid = base_tyre_input(&tyre, &surface);
        let bad = TyreStepInput {
            normal_load_n: fz,
            radius,
            v_lat,
            camber_sin_left: camber,
            dt,
            ..valid
        };

        let mut st = TyreDynamicState::new(tyre.optimal_temp_k);
        let out_bad = step_tyre_forces(&bad, &mut st);
        prop_assert!(out_bad.force_long.is_finite() && out_bad.force_lat.is_finite() && out_bad.next_wheel_omega.is_finite());
        prop_assert!(st.carcass_deflect_lat.is_finite() && st.carcass_deflect_tors.is_finite() && st.tread_temp_k.is_finite());

        step_tyre_thermal(&tyre, &mut st, active_sec, radius, 0.02, 0.0, 10.0, 30.0, 100.0, 20.0, 293.15, 1.0, dt);
        prop_assert!(st.surface_temp_k.is_finite() && st.gas_temp_k.is_finite());

        // Subsequent valid step must produce clean finite outputs with no poisoned state.
        let out_ok = step_tyre_forces(&valid, &mut st);
        prop_assert!(out_ok.force_long.is_finite() && out_ok.force_lat.is_finite() && out_ok.aligning_torque_mz.is_finite());
    }

    #[test]
    fn prop_eval_rbr_slip_curve_invariants(
        slip in 0.0f32..1.5,
        s_peak in 0.01f32..0.60,
        s_slide in 0.05f32..1.0,
        mu_peak in 0.2f32..2.0,
        k_ratio in 0.4f32..1.0,
        stiff in 5_000.0f32..180_000.0,
        fz in 10.0f32..12_000.0,
    ) {
        let mu_k = mu_peak * k_ratio;
        let (mu, trail, norm_slip) =
            eval_rbr_slip_curve(slip, s_peak, s_slide, mu_peak, mu_k, stiff, fz, 1.0 / 3.0, 0.05);
        prop_assert!(mu.is_finite() && trail.is_finite() && norm_slip.is_finite());
        prop_assert!(mu >= 0.0);
        prop_assert!((0.0..=2.0).contains(&norm_slip));
        let min_pk = ((mu_peak * fz) / stiff) * 1.2;
        let clamped_pk = s_peak.clamp(min_pk, min_pk * 3.0);
        if slip >= clamped_pk && slip >= s_slide {
            prop_assert!((mu - mu_k).abs() < 1e-5, "slip >= max(s_peak, s_slide) must return kinetic mu_k");
            prop_assert!((norm_slip - 2.0).abs() < 1e-5);
        }
    }

    #[test]
    fn prop_active_diff_map_clamps_knots_before_interpolation(
        lo in 0.0f32..0.6,
        span in 0.0f32..0.4,
        t_knots in prop::array::uniform11(0.0f32..1.0),
        b_knots in prop::array::uniform11(0.0f32..1.0),
        s_knots in prop::array::uniform11(0.0f32..1.0),
        throttle in 0.0f32..1.0,
        brake in 0.0f32..1.0,
        speed in 0.0f32..60.0,
    ) {
        let hi = (lo + span).min(1.0);
        let raw = ActiveDiffMap {
            throttle_lock: t_knots,
            brake_lock: b_knots,
            speed_lock: s_knots,
            lock_min: lo,
            lock_max: hi,
            ..ActiveDiffMap::default()
        };
        let mut pre_clamped = raw;
        pre_clamped.clamp_knots_to_bounds();
        let a = raw.evaluate(throttle, brake, speed);
        let b = pre_clamped.evaluate(throttle, brake, speed);
        prop_assert!((a - b).abs() < 1e-5, "pre-clamp invariant violated: {a} vs {b}");
        prop_assert!(a >= lo - 1e-5 && a <= hi + 1e-5);
    }
}

// ============================================================================
// Targeted regressions for Section 2a Tier 1 & Tier 2 findings
// ============================================================================

#[test]
fn t1_near_zero_grounded_load_preserves_spin_bleed_and_cooling() {
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let surface = SurfaceMaterial::synthetic_tarmac();
    let inp = base_tyre_input(&tyre, &surface);
    for fz in [0.0f32, 0.0204, 1.0] {
        let mut st = TyreDynamicState::new(tyre.optimal_temp_k);
        st.carcass_deflect_lat = 0.04;
        st.carcass_deflect_tors = -0.10;
        st.static_sliding = true;
        st.inflict_puncture(false, inp.pressure_pa);
        let bleed_before = st.pressure_loss_pa;
        let temp_before = st.surface_temp_k;
        let out = step_tyre_forces(&TyreStepInput { normal_load_n: fz, ..inp }, &mut st);
        assert_eq!(out.force_long, 0.0);
        assert_eq!(out.force_lat, 0.0);
        assert!(
            (out.next_wheel_omega - inp.wheel_omega).abs() < 1e-4,
            "Fz={fz} must preserve free wheel spin, got {}",
            out.next_wheel_omega
        );
        assert_eq!(st.carcass_deflect_lat, 0.0);
        assert_eq!(st.carcass_deflect_tors, 0.0);
        assert!(!st.static_sliding);
        assert!(st.pressure_loss_pa > bleed_before, "Fz={fz} must still bleed slow puncture");
        assert!(st.surface_temp_k < temp_before, "Fz={fz} must still run convective cooling");
    }
}

#[test]
fn t1_hermite_slip_curve_light_load_and_inverted_peak_match_native() {
    // Verified against Unicorn x86-32 emulation of `RichardBurnsRally_SSE.exe!0x005334d0`.
    let (mu_5, _, norm_5) = eval_rbr_slip_curve(
        0.005,
        0.15,
        0.65,
        1.0,
        0.8,
        80_000.0,
        100.0,
        1.0 / 3.0,
        0.05,
    );
    assert!(
        (mu_5 - 0.999_922_9).abs() < 1e-4,
        "light-load Fz=100 slip=0.005 expected ~0.999923, got {mu_5}"
    );
    assert!(norm_5 > 1.0 && norm_5 < 1.05);

    let (mu_4, _, norm_4) = eval_rbr_slip_curve(
        0.004,
        0.15,
        0.65,
        1.0,
        0.8,
        80_000.0,
        100.0,
        1.0 / 3.0,
        0.05,
    );
    assert!(
        (mu_4 - 1.005_213).abs() < 1e-3,
        "light-load Fz=100 slip=0.004 expected ~1.005213, got {mu_4}"
    );
    assert!(norm_4 > 0.8 && norm_4 <= 1.0);

    // High-load case where clamped `s_peak (0.90) >= s_slide (0.40)`:
    // - `slip = 0.50 < s_peak (0.90)` takes the Hermite branch (`norm_slip = 0.50 / 0.90`)
    // - `slip = 0.91 >= s_peak (0.90)` immediately falls to kinetic (`1.1`, `norm_slip = 2.0`)
    //   without an artificial `s_peak + 0.02 = 0.92` post-peak decay tail.
    let (mu_pre, _, norm_pre) = eval_rbr_slip_curve(
        0.50,
        0.15,
        0.40,
        1.5,
        1.1,
        20_000.0,
        10_000.0,
        1.0 / 3.0,
        0.05,
    );
    assert!(mu_pre > 0.5 && norm_pre > 0.5 && norm_pre < 0.6);
    let (mu_inv, trail_inv, norm_inv) = eval_rbr_slip_curve(
        0.91,
        0.15,
        0.40,
        1.5,
        1.1,
        20_000.0,
        10_000.0,
        1.0 / 3.0,
        0.05,
    );
    assert!((mu_inv - 1.1).abs() < 1e-5, "expected immediate kinetic 1.1, got {mu_inv}");
    assert_eq!(trail_inv, 0.0);
    assert!((norm_inv - 2.0).abs() < 1e-5);
}

#[test]
fn t1_low_speed_combined_friction_circle_and_damping_budget() {
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let surface = SurfaceMaterial::synthetic_tarmac();
    let r = tyre.outer_radius();
    let inp = TyreStepInput {
        tyre: &tyre,
        surface: &surface,
        normal_load_n: 330.0,
        v_long: 0.0,
        v_lat: 1.4,
        wheel_omega: 0.0,
        spin_angle: 0.0,
        spin_inertia: 1.2,
        drive_torque_nm: 500.0,
        brake_torque_max_nm: 0.0,
        radius: r,
        pressure_pa: 215_000.0,
        ambient_temp_k: 293.15,
        weather_wetness: 0.0,
        tyre_heat_scale: 1.0,
        camber_sin_left: 0.0,
        inclination_sin_outward: 0.0,
        dt: FIXED_DT,
    };
    let mut st = TyreDynamicState::new(tyre.optimal_temp_k);
    let out = step_tyre_forces(&inp, &mut st);
    let a_mu = tyre.sample_load_curve(&tyre.cornering_grip_factor, inp.normal_load_n);
    let b_mu = tyre.sample_load_curve(&tyre.traction_grip_factor, inp.normal_load_n);
    let max_peak = 2.0 * out.effective_mu * a_mu.max(b_mu) / (a_mu + b_mu);
    let ratio = out.force_long.hypot(out.force_lat) / (max_peak * inp.normal_load_n);
    assert!(
        ratio <= 1.01,
        "low-speed combined force with lateral damping must stay on friction circle: ratio={ratio:.4}"
    );
    assert!(st.static_sliding, "saturated low-speed combined demand must latch static_sliding");
}

#[test]
fn t1_t2_live_apply_setup_reload_parity_and_330_config_lossless_extract() {
    let root = game_root();
    if !root.join("physics.rbz").is_file() {
        return;
    }
    let vfs = RbrVfs::open_game_root(root).unwrap();
    let packs = list_physics_packs(root);

    // 1. Lossless extract_setup across ALL 330 shipped configs (110 cars x 3 surfaces).
    let mut checked_configs = 0usize;
    for p in &packs {
        for surface in [StageSurface::Tarmac, StageSurface::Gravel, StageSurface::Snow] {
            let cfg = CarPhysicsConfig::load(&vfs, &p.name, &p.source, surface).unwrap();
            let setup_path = format!("setups/d_{}.lsp", surface.lsp_stem());
            let Ok(asset) = p.source.read_file(&vfs, &setup_path) else {
                continue;
            };
            let actual =
                CarSetupDoc::from_lsp(&LspDocument::parse_bytes(&asset).unwrap(), &p.name).unwrap();
            let extract = cfg.extract_setup();
            assert_eq!(actual.gear_ids, extract.gear_ids, "{} {surface:?} gear_ids", p.name);
            assert_eq!(
                (actual.final_drive_id, actual.drop_gear_id),
                (extract.final_drive_id, extract.drop_gear_id),
                "{} {surface:?} final/drop IDs",
                p.name
            );
            for (ci, (a, e)) in actual.corners.iter().zip(extract.corners.iter()).enumerate() {
                assert!((a.spring_length - e.spring_length).abs() < 1e-5, "{} {surface:?} c{ci} spring_length", p.name);
                assert!((a.helper_spring_min_length - e.helper_spring_min_length).abs() < 1e-5, "{} {surface:?} c{ci} helper_min", p.name);
                assert!((a.strut_platform_height - e.strut_platform_height).abs() < 1e-5, "{} {surface:?} c{ci} platform", p.name);
                assert_eq!(a.top_mount_slot, e.top_mount_slot, "{} {surface:?} c{ci} top_mount_slot", p.name);
            }
            checked_configs += 1;
        }
    }
    assert!(checked_configs >= 300, "expected >= 300 shipped configs checked, got {checked_configs}");

    // 2. VW Polo GTI R5 live apply_setup vs from_documents reload exact parity.
    let polo = packs.iter().find(|p| p.name == "VW Polo GTI R5").unwrap();
    let cfg = CarPhysicsConfig::load(&vfs, &polo.name, &polo.source, StageSurface::Tarmac).unwrap();
    let data = polo.source.read_file(&vfs, "setups/d_tarmac.lsp").unwrap();
    let mut s = CarSetupDoc::from_lsp(&LspDocument::parse_bytes(&data).unwrap(), &polo.name).unwrap();
    s.corners[0].spring_stiffness *= 1.25;
    s.corners[0].helper_spring_stiffness = 19_000.0;
    s.corners[0].helper_spring_length = s.corners[0].helper_spring_min_length + 0.04;
    s.corners[0].strut_platform_height += 0.030;
    s.corners[0].spring_length += 0.030;
    s.corners[0].top_mount_slot = if s.corners[0].top_mount_slot == 0 { 1 } else { 0 };
    s.max_steering_lock *= 0.60;
    s.corners[0].damping_rebound *= 1.25;
    s.corners[0].tyre_pressure_pa = 400_000.0;
    s.bumpstop_damping_bump_front_ngp = None;
    s.bumpstop_damping_rebound_front_ngp = Some(cfg.wheels[0].bumpstop_damping * 0.70);
    s.front_diff_throttle[0] = 0.90;
    s.drop_gear_id = 12;

    let mut live = cfg.clone();
    live.apply_setup(&s);

    let scratch_setup = LspDocument::parse_str(&s.to_lsp_string()).unwrap();
    let scratch_common = LspDocument::parse_bytes(&polo.source.read_file(&vfs, "common.lsp").unwrap()).unwrap();
    let scratch_surf = LspDocument::parse_bytes(&polo.source.read_file(&vfs, "tarmac.lsp").unwrap()).unwrap();
    let scratch_ranges = LspDocument::parse_bytes(&polo.source.read_file(&vfs, "r_tarmac.lsp").unwrap()).unwrap();
    let fresh = CarPhysicsConfig::from_documents(
        polo.name.clone(),
        StageSurface::Tarmac,
        &scratch_common,
        &scratch_surf,
        Some(&scratch_ranges),
        Some(&scratch_setup),
    )
    .unwrap();

    assert_eq!(live.wheels[0].top_mount_vf, fresh.wheels[0].top_mount_vf);
    assert!((live.wheels[0].strut.strut_dim_z_eff - fresh.wheels[0].strut.strut_dim_z_eff).abs() < 1e-6);
    assert!((live.wheels[0].helper_travel - fresh.wheels[0].helper_travel).abs() < 1e-6);
    assert!((live.wheels[0].droop_strut_len - fresh.wheels[0].droop_strut_len).abs() < 1e-6);
    assert!((live.max_steer_angle_rad - fresh.max_steer_angle_rad).abs() < 1e-6);
    assert!((live.drive.drop_gear_ratio - fresh.drive.drop_gear_ratio).abs() < 1e-6);
    assert!((live.wheels[0].tyre_pressure_pa - 350_000.0).abs() < 1.0);
    assert!((fresh.wheels[0].tyre_pressure_pa - 350_000.0).abs() < 1.0);
    assert!((live.drive.front_diff.lock_accel - 0.75).abs() < 1e-5);
    assert!(
        (live.wheels[0].bumpstop_damping * live.wheels[0].bumpstop_rebound_scale
            - cfg.wheels[0].bumpstop_damping * 0.70)
            .abs()
            < 1.0
    );

    // 3. Passive Viscous center diff (Audi 200) updates `center_diff.lock_accel/decel`.
    let audi = packs
        .iter()
        .find(|p| p.name.contains("Audi 200"))
        .expect("Audi 200 pack present");
    let mut audi_cfg =
        CarPhysicsConfig::load(&vfs, &audi.name, &audi.source, StageSurface::Tarmac).unwrap();
    let mut s_audi = audi_cfg.extract_setup();
    s_audi.center_diff_throttle[0] = 0.81;
    s_audi.center_diff_brake[0] = 0.73;
    audi_cfg.apply_setup(&s_audi);
    assert!((audi_cfg.drive.center_diff.lock_accel - 0.81).abs() < 1e-5);
    assert!((audi_cfg.drive.center_diff.lock_decel - 0.73).abs() < 1e-5);
    let _ = CarSetupRanges::default();
}

#[test]
fn t1_resolve_physics_for_all_eight_stock_cars_ini_visuals() {
    let root = game_root();
    if !root.join("Cars/Cars.ini").is_file() {
        return;
    }
    let expected = [
        ("Cars\\impreza00\\impreza00.sgc", "Subaru Impreza 2000"),
        ("Cars\\impreza03\\impreza03.sgc", "Subaru Impreza 2003"),
        ("Cars\\xsara\\xsara.sgc", "Xsara"),
        ("Cars\\accent\\accent.sgc", "Accent"),
        ("Cars\\zr\\zr.sgc", "MG ZR"),
        ("Cars\\Lancer_EVO_VII\\lancer_evo_vII.sgc", "Lancer"),
        ("Cars\\Peugeot_206\\Peugeot_206.sgc", "206"),
        ("Cars\\Corolla\\Corolla.sgc", "Corolla"),
    ];
    for (visual, needle) in expected {
        let (name, _) = resolve_physics_for_car(root, Some(visual), None).unwrap();
        assert!(
            name.to_ascii_lowercase().contains(&needle.to_ascii_lowercase()),
            "visual '{visual}' resolved to '{name}', expected match containing '{needle}'"
        );
    }
}

#[test]
fn t1_spare_wheel_telemetry_sync_and_call_for_help_preserves_puncture() {
    let root = game_root();
    if !root.join("physics.rbz").is_file() {
        return;
    }
    let vfs = RbrVfs::open_game_root(root).unwrap();
    let db = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let (_, src) = resolve_physics_for_car(root, None, Some("VW Polo GTI R5")).unwrap();
    let cfg = CarPhysicsConfig::load(&vfs, "VW Polo GTI R5", &src, StageSurface::Tarmac).unwrap();
    let tyre = db.tyre_for_surface(StageSurface::Tarmac);
    let stage = flat_test_stage(0);

    let mut sim = VehicleSim::new(cfg, tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
    sim.inflict_puncture(WheelId::FrontLeft, true);
    for _ in 0..90 {
        sim.step_fixed_once(&stage, CarInputs::default());
    }
    let cooled_skin = sim.state.wheels[0].tyre_surface_temp_k;
    assert!(cooled_skin < tyre.optimal_temp_k - 0.5, "tyre should cool while stationary");

    let changed = sim.change_punctured_wheels().unwrap();
    assert_eq!(changed, 1);
    assert_eq!(sim.state.wheels[0].puncture_state, TyrePunctureState::Intact);
    assert!(
        (sim.state.wheels[0].tyre_surface_temp_k - tyre.optimal_temp_k).abs() < 1e-3,
        "spare wheel surface temp must sync immediately on swap"
    );
    assert!((sim.state.wheels[0].tyre_tread_temp_k - tyre.optimal_temp_k).abs() < 1e-3);
    assert!((sim.state.wheels[0].tyre_carcass_temp_k - tyre.optimal_temp_k).abs() < 1e-3);

    // Call-for-Help (`reset_sim_time: false`) must NOT heal a flat tyre for free.
    sim.inflict_puncture(WheelId::FrontLeft, true);
    let spares_before = sim.state.spare_wheels_remaining;
    sim.reset_to_pose(&stage, Vec3::ZERO, Vec3::NEG_Y, false);
    assert_eq!(sim.state.wheels[0].puncture_state, TyrePunctureState::Flat);
    assert!(sim.state.any_puncture);
    assert_eq!(sim.state.spare_wheels_remaining, spares_before);

    // Full stage reset (`reset_sim_time: true`) resets tyres and spare wheels cleanly.
    sim.reset(&stage);
    assert_eq!(sim.state.wheels[0].puncture_state, TyrePunctureState::Intact);
    assert!(!sim.state.any_puncture);
    assert_eq!(sim.state.spare_wheels_remaining, 2);
}

#[test]
fn t2_tyre_perf_pct_scales_matching_stiffness_only_and_overrides_work() {
    let tyre_tarmac = TyreCompound::default_for(StageSurface::Tarmac);
    let surf_tarmac = SurfaceMaterial::synthetic_tarmac();
    let surf_gravel = SurfaceMaterial::synthetic_gravel();

    // Small steady-state slip angle (`v_lat = 0.4` at `25 m/s` -> `0.016 rad`, well inside elastic slope)
    // so `crn_stiff * 1.15^2` directly scales steady lateral force while leaving thermal rate untouched.
    let run_steady = |surface: &SurfaceMaterial, scale: f32| {
        let mut st = TyreDynamicState::new(tyre_tarmac.optimal_temp_k);
        let inp = TyreStepInput {
            v_lat: 0.4,
            tyre_heat_scale: scale,
            ..base_tyre_input(&tyre_tarmac, surface)
        };
        let mut out = TyreForces::default();
        for _ in 0..40 {
            out = step_tyre_forces(&inp, &mut st);
        }
        (out.force_lat, st.surface_temp_k)
    };
    let (fy_100, t_100) = run_steady(&surf_tarmac, 1.0);
    let (fy_115, _t_115) = run_steady(&surf_tarmac, 1.15);
    assert!(
        fy_115.abs() > fy_100.abs() * 1.10,
        "matching (Tarmac, tarmac tyre) 115% must increase cornering stiffness: 100%={fy_100}, 115%={fy_115}"
    );
    // Single step with zero slip heat must not scale thermal heating by `tyre_heat_scale`.
    let mut st_a = TyreDynamicState::new(tyre_tarmac.optimal_temp_k);
    let mut st_b = TyreDynamicState::new(tyre_tarmac.optimal_temp_k);
    let inp_0 = TyreStepInput { v_lat: 0.0, ..base_tyre_input(&tyre_tarmac, &surf_tarmac) };
    step_tyre_forces(&TyreStepInput { tyre_heat_scale: 1.0, ..inp_0 }, &mut st_a);
    step_tyre_forces(&TyreStepInput { tyre_heat_scale: 1.15, ..inp_0 }, &mut st_b);
    assert!((st_a.surface_temp_k - st_b.surface_temp_k).abs() < 1e-5);
    let _ = t_100;

    // Mismatched (Gravel surface, Tarmac tyre index 0) must NOT scale stiffness.
    let (fy_mis_100, _) = run_steady(&surf_gravel, 1.0);
    let (fy_mis_115, _) = run_steady(&surf_gravel, 1.15);
    assert!((fy_mis_100 - fy_mis_115).abs() < 1e-3, "mismatched class must not scale stiffness");

    // `WheelTyreOverride`: `PressureFuncFtr_NGP`, nonpositive `Performance_NGP` -> 1.0, >1.5 preserved.
    let ov_neg = WheelTyreOverride {
        performance: Some(-0.5),
        pressure_func_ftr: Some(1.25),
        ..WheelTyreOverride::default()
    };
    let t_neg = tyre_tarmac.with_car_ngp_overrides(1_300.0, &ov_neg);
    assert!((t_neg.performance_scale - 1.0).abs() < 1e-5, "nonpositive Performance_NGP falls back to 1.0");
    for i in 0..4 {
        assert!((t_neg.pressure_knots_pa[i] - tyre_tarmac.pressure_knots_pa[i] * 1.25).abs() < 1e-2);
    }
    let ov_hi = WheelTyreOverride {
        performance: Some(1.65),
        ..WheelTyreOverride::default()
    };
    let t_hi = tyre_tarmac.with_car_ngp_overrides(1_300.0, &ov_hi);
    assert!((t_hi.performance_scale - 1.65).abs() < 1e-5, "Performance_NGP > 1.5 must not be artificially capped");
}

#[test]
fn t2_driven_slip_symmetry_and_single_counted_rolling_resistance() {
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let surface = SurfaceMaterial::synthetic_tarmac();
    let r = tyre.outer_radius();
    let eval_ratio = |ratio: f32| {
        let mut st = TyreDynamicState::new(tyre.optimal_temp_k);
        step_tyre_forces(
            &TyreStepInput {
                v_long: 10.0,
                v_lat: 0.0,
                wheel_omega: ratio * 10.0 / r,
                spin_inertia: 1.0e8,
                radius: r,
                ..base_tyre_input(&tyre, &surface)
            },
            &mut st,
        )
    };
    let a = eval_ratio(0.5);
    let b = eval_ratio(1.5);
    let c = eval_ratio(2.0);
    assert!((a.slip_ratio + 0.5).abs() < 1e-5);
    assert!((b.slip_ratio - 0.5).abs() < 1e-5);
    assert!((a.force_long + b.force_long).abs() < 2.0, "0.5 vs 1.5 slip force should be symmetric");
    assert!((c.slip_ratio - 1.0).abs() < 1e-5, "ratio 2.0 must reach full slide kappa=1.0");

    // Steady free-rolling wheel at 25 m/s: `force_long` ALREADY equals `rolling_resistance` (`~ -31.4 N`),
    // proving callers must not add `rolling_resistance` a second time.
    let mut st = TyreDynamicState::new(tyre.optimal_temp_k);
    let mut inp = TyreStepInput { v_lat: 0.0, ..base_tyre_input(&tyre, &surface) };
    let mut out = TyreForces::default();
    for _ in 0..300 {
        out = step_tyre_forces(&inp, &mut st);
        inp.wheel_omega = out.next_wheel_omega;
    }
    assert!(
        (out.force_long - out.rolling_resistance).abs() < 0.5,
        "steady free-rolling force_long ({}) must match single rolling_resistance ({})",
        out.force_long,
        out.rolling_resistance
    );
}

#[test]
fn t2_solved_3d_hub_xy_feeds_contact_raycast_and_suspension_fidelity() {
    let root = game_root();
    if !root.join("physics.rbz").is_file() {
        return;
    }
    let vfs = RbrVfs::open_game_root(root).unwrap();
    let db = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
    let (_, polo_src) = resolve_physics_for_car(root, None, Some("VW Polo GTI R5")).unwrap();
    let polo = CarPhysicsConfig::load(&vfs, "VW Polo GTI R5", &polo_src, StageSurface::Tarmac).unwrap();

    // 1. Polo suspension fidelity (`RBR!0x0052e090` + `NGP!0x100599d0` + `0x10059fe0`):
    let mut w_spring = polo.wheels[0];
    w_spring.spring_length = 0.22;
    let f_short = w_spring.evaluate_suspension(0.19, 0.0, 0.0).spring_force_n;
    w_spring.spring_length = 0.25;
    let f_long = w_spring.evaluate_suspension(0.19, 0.0, 0.0).spring_force_n;
    assert!(
        f_long > f_short + 500.0,
        "SpringLength +0.03 m must raise spring force at fixed travel: {f_short} -> {f_long}"
    );

    // Polo at travel=0.19, platform=0.015: cpos=0.205 >= inner_bump(0.160) -> 0 N bumpstop,
    // and Polo has `(Features_NGP & 0x10000) == 0` -> HS rebound disabled -> linear `-6260 N` at 1 m/s.
    let se_polo = polo.wheels[0].evaluate_suspension(0.19, 1.0, 0.0);
    assert_eq!(se_polo.bumpstop_spring_n, 0.0, "cpos=0.205 must not hit inner bumpstop");
    assert!(!polo.wheels[0].hs_rebound_enabled);
    assert!(
        (se_polo.damper_force_n + polo.wheels[0].damp_rebound_ls).abs() < 1e-2,
        "Polo HS rebound disabled: expected -{}, got {}",
        polo.wheels[0].damp_rebound_ls,
        se_polo.damper_force_n
    );

    // Verify a car with `(Features_NGP & 0x10000) != 0` enables HS rebound.
    let c3 = list_physics_packs(root)
        .into_iter()
        .find(|p| p.name.contains("C3 WRC"));
    if let Some(c3_pack) = c3 {
        let c3_cfg =
            CarPhysicsConfig::load(&vfs, &c3_pack.name, &c3_pack.source, StageSurface::Tarmac)
                .unwrap();
        assert!(
            (c3_cfg.features_ngp & 0x10000) != 0 && c3_cfg.wheels[0].hs_rebound_enabled,
            "Citroen C3 WRC must enable HS rebound when Features_NGP & 0x10000 is set"
        );
    }

    // 2. Solved 3D hub XY feeds terrain contact point when steering left vs right.
    let stage = flat_test_stage(0);
    let tyre = db.tyre_for_surface(StageSurface::Tarmac);
    let mut sim_l = VehicleSim::new(polo.clone(), tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
    let mut sim_r = VehicleSim::new(polo, tyre, &stage, Vec3::ZERO, Vec3::NEG_Y);
    let steer_l = CarInputs { brake: 1.0, steer: 1.0, ..CarInputs::default() };
    let steer_r = CarInputs { brake: 1.0, steer: -1.0, ..CarInputs::default() };
    for _ in 0..90 {
        sim_l.step_fixed_once(&stage, steer_l);
        sim_r.step_fixed_once(&stage, steer_r);
    }
    let cp_l = sim_l.state.wheels[0].contact_point_phys;
    let cp_r = sim_r.state.wheels[0].contact_point_phys;
    let delta_xy = (cp_l - cp_r).truncate().length();
    assert!(
        delta_xy > 0.015,
        "steering full left vs right must move LF terrain contact point via 3D strut hub arc: delta={delta_xy:.4} m"
    );
}

#[test]
fn t2_thermal_masses_initial_gas_wet_cooling_soil_plow_and_native_wear() {
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let surface = SurfaceMaterial::synthetic_tarmac();

    // 1. Exact geometry-derived thermal masses & gas cavity volume (`NGP!0x1005b053–0x1005b166`).
    let r_out = tyre.carcass_radius + tyre.tread_depth;
    let r_carc = tyre.carcass_radius;
    let two_t_carc = 2.0 * tyre.carcass_thickness;
    let r_inner = r_carc - two_t_carc;
    let r_rim_side = r_out - tyre.sidewall_height;
    let w_avg = 0.5 * (tyre.carcass_width + tyre.tread_width);
    let expected_vol = std::f32::consts::PI * (r_inner * r_inner - r_rim_side * r_rim_side) * w_avg;
    let expected_tread_tot =
        std::f32::consts::PI * tyre.tread_width * tyre.tread_coverage * (r_out * r_out - r_carc * r_carc) * 950.0;
    assert!((tyre.gas_volume_m3 - expected_vol).abs() < 1e-5);
    assert!((tyre.mass_skin_kg - expected_tread_tot * 0.05 * 0.125).abs() < 1e-5);
    assert!((tyre.mass_tread_kg - expected_tread_tot * 0.95).abs() < 1e-4);
    assert!(tyre.mass_carcass_kg > 1.0);

    // 2. Initial carcass & gas temperature equal `optimal_temp_k`, and live pressure at `optimal_temp_k`
    //    matches `setup_pressure_pa` (`NGP!0x1005b35d -> 0x100b8040`).
    let st0 = TyreDynamicState::new(tyre.optimal_temp_k);
    assert!((st0.carcass_temp_k - tyre.optimal_temp_k).abs() < 1e-4);
    assert!((st0.gas_temp_k - tyre.optimal_temp_k).abs() < 1e-4);
    assert!((st0.live_pressure_pa(215_000.0) - 215_000.0).abs() < 1.0);

    // 3. Weather wetness cools contact skin on dry base tarmac.
    let mut st_dry = TyreDynamicState::new(tyre.optimal_temp_k);
    let mut st_wet = TyreDynamicState::new(tyre.optimal_temp_k);
    step_tyre_forces(&TyreStepInput { weather_wetness: 0.0, ..base_tyre_input(&tyre, &surface) }, &mut st_dry);
    step_tyre_forces(&TyreStepInput { weather_wetness: 1.0, ..base_tyre_input(&tyre, &surface) }, &mut st_wet);
    assert!(
        st_wet.surface_temp_k < st_dry.surface_temp_k - 0.05,
        "weather wetness must cool contact skin: dry={} wet={}",
        st_dry.surface_temp_k,
        st_wet.surface_temp_k
    );

    // 4. Soil vertical plow reaction (`RBR!0x005338a0`) adds to effective Fz on loose gravel.
    let tyre_g = TyreCompound::default_for(StageSurface::Gravel);
    let surf_g = SurfaceMaterial::synthetic_gravel();
    let mut st_g0 = TyreDynamicState::new(tyre_g.optimal_temp_k);
    st_g0.carcass_deflect_lat = 0.03;
    let out_g_zero = step_tyre_forces(
        &TyreStepInput { v_lat: 0.0, ..base_tyre_input(&tyre_g, &surf_g) },
        &mut st_g0,
    );
    let mut st_g1 = TyreDynamicState::new(tyre_g.optimal_temp_k);
    st_g1.carcass_deflect_lat = 0.03;
    let out_g_lat = step_tyre_forces(
        &TyreStepInput { v_lat: 10.0, ..base_tyre_input(&tyre_g, &surf_g) },
        &mut st_g1,
    );
    assert!(out_g_lat.sink_depth_m > 0.0);
    assert!(out_g_lat.force_lat.abs() > out_g_zero.force_lat.abs() + 500.0);

    // 5. Native post-peak wear (`RBR!0x00534324–0x00534465`): zero below peak (`norm_slip <= 1.0`),
    //    exact `1.8e-8 * 0.5 * sqrt(0.5) * 1e5 * 0.01 * RubWear_T` above peak (`v_slip_sq > 0.4`).
    let mut t_unit = tyre.clone();
    t_unit.rubber_wear_temp_factor = [1.0; 8];
    let mut st_w = TyreDynamicState::new(t_unit.optimal_temp_k);
    step_tyre_wear(&t_unit, &mut st_w, 0, 100_000.0, 0.9, 0.5, 0.5, 0.01);
    assert_eq!(st_w.sector_wear[0], 0.0, "pre-peak slip must produce zero mechanical wear");
    step_tyre_wear(&t_unit, &mut st_w, 0, 100_000.0, 1.5, 0.5, 0.5, 0.01);
    let expected_wear = 1.8e-8 * 0.5 * 0.5_f32.sqrt() * 100_000.0 * 0.01;
    assert!(
        (st_w.sector_wear[0] - expected_wear).abs() < 1e-8,
        "post-peak wear mismatch: got {}, expected {expected_wear}",
        st_w.sector_wear[0]
    );
}
