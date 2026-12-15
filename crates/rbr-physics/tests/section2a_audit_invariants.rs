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
        // A2-R2-3: even if a legacy snapshot directly sets `SlowPuncture` / `pressure_loss_pa`,
        // `live_pressure_pa` must ignore puncture deflation and `step_tyre_forces` at `fz <= 1.0`
        // must clear it back to `Intact` with zero air bleed.
        st.puncture_state = TyrePunctureState::Flat;
        st.pressure_loss_pa = 20_000.0;
        assert!(
            (st.live_pressure_pa(inp.pressure_pa) - inp.pressure_pa).abs() < 1.0,
            "A2-R2-3: live_pressure_pa must ignore non-retail Flat state & pressure_loss_pa"
        );
        st.puncture_state = TyrePunctureState::SlowPuncture {
            leak_rate_pa_s: 50_000.0,
        };
        assert!(
            (st.live_pressure_pa(inp.pressure_pa) - inp.pressure_pa).abs() < 1.0,
            "A2-R2-3: live_pressure_pa must ignore non-retail SlowPuncture & pressure_loss_pa"
        );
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
        assert_eq!(st.puncture_state, TyrePunctureState::Intact, "A2-R2-3: fz<=1 must clear SlowPuncture");
        assert_eq!(st.pressure_loss_pa, 0.0, "A2-O2-8/A2-R2-3: AuthenticNgp75 has no tyre puncture air leak");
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
                // `NGP.dll!0x10059a94–0x10059ab4`: helper solid height is derived as `0.4 * helper_spring_length`.
                let expected_hmin = (a.helper_spring_length.clamp(0.0, 0.30) * 0.4).clamp(0.0, a.helper_spring_length);
                assert!((expected_hmin - e.helper_spring_min_length).abs() < 1e-5, "{} {surface:?} c{ci} helper_min", p.name);
                assert!((a.strut_platform_height - e.strut_platform_height).abs() < 1e-5, "{} {surface:?} c{ci} platform", p.name);
                assert_eq!(a.top_mount_slot, e.top_mount_slot, "{} {surface:?} c{ci} top_mount_slot", p.name);
            }
            // Full extract -> serialize -> reload round-trip preserves HS rebound & bumpstops & handbrake.
            let common_doc = LspDocument::parse_bytes(&p.source.read_file(&vfs, "common.lsp").unwrap()).unwrap();
            let surf_stem = surface.lsp_stem();
            let surf_bytes = p
                .source
                .read_file(&vfs, &format!("{surf_stem}.lsp"))
                .or_else(|_| p.source.read_file(&vfs, "gravel.lsp"))
                .or_else(|_| p.source.read_file(&vfs, "tarmac.lsp"))
                .unwrap();
            let surf_doc = LspDocument::parse_bytes(&surf_bytes).unwrap();
            let range_bytes = p
                .source
                .read_file(&vfs, &format!("r_{surf_stem}.lsp"))
                .or_else(|_| p.source.read_file(&vfs, "r_gravel.lsp"))
                .or_else(|_| p.source.read_file(&vfs, "r_tarmac.lsp"))
                .ok();
            let range_doc = range_bytes.as_deref().map(|b| LspDocument::parse_bytes(b).unwrap());
            let rt_doc = LspDocument::parse_str(&extract.to_lsp_string()).unwrap();
            let reloaded = CarPhysicsConfig::from_documents(
                p.name.clone(),
                surface,
                &common_doc,
                &surf_doc,
                range_doc.as_ref(),
                Some(&rt_doc),
            )
            .unwrap();
            assert!((cfg.drive.handbrake_percentage - reloaded.drive.handbrake_percentage).abs() < 1e-3, "{} {surface:?} handbrake", p.name);
            for ci in 0..4 {
                assert_eq!(cfg.wheels[ci].hs_rebound_enabled, reloaded.wheels[ci].hs_rebound_enabled, "{} {surface:?} c{ci} hs_reb_en", p.name);
                assert!((cfg.wheels[ci].rebound_hs_break - reloaded.wheels[ci].rebound_hs_break).abs() < 1e-4, "{} {surface:?} c{ci} hs_reb_brk", p.name);
                assert!((cfg.wheels[ci].damp_rebound_hs - reloaded.wheels[ci].damp_rebound_hs).abs() < 1.0, "{} {surface:?} c{ci} hs_reb_c", p.name);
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
        ("Cars\\impreza03\\impreza03.sgc", "Subaru Impreza GDA WRC2003"),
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
    let parked = CarInputs {
        brake: 1.0,
        clutch: 1.0,
        ..CarInputs::default()
    };
    for _ in 0..90 {
        sim.step_fixed_once(&stage, parked);
    }
    let cooled_skin = sim.state.wheels[0].tyre_surface_temp_k;
    assert!(cooled_skin < tyre.optimal_temp_k - 0.5, "tyre should cool while stationary");

    // A2-O2-8: AuthenticNgp75 has no tyre puncture / spare-wheel mechanics (`inflict_puncture` is no-op).
    assert_eq!(sim.state.wheels[0].puncture_state, TyrePunctureState::Intact);
    assert!(!sim.state.any_puncture);
    assert!(sim.change_punctured_wheels().is_err());

    // Call-for-Help (`reset_sim_time: false`) preserves cooled tyre temperatures, while full reset restores them.
    sim.reset_to_pose(&stage, Vec3::ZERO, Vec3::NEG_Y, false);
    assert!(sim.state.wheels[0].tyre_surface_temp_k < tyre.optimal_temp_k - 0.5);

    sim.reset(&stage);
    assert_eq!(sim.state.wheels[0].puncture_state, TyrePunctureState::Intact);
    assert!(!sim.state.any_puncture);
    assert!(
        (sim.state.wheels[0].tyre_surface_temp_k - tyre.optimal_temp_k).abs() < 1e-3,
        "full stage reset must restore nominal tyre temperature"
    );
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

    // Vehicle-level rolling-resistance check (`vehicle.rs` force accumulation):
    // Disable aero drag and 3D static toe/camber scrub, place the gearbox in Neutral so
    // `wheel_drive_torque == 0`, and compare 1 s coast deceleration between two pure dry-tarmac
    // surfaces with different `rolling_resistance` (`flat_test_stage(0)` synthetic tarmac `rr=0.04`
    // vs NGP `NewTarmac_Dry` surface 0). The differential `d(dv_1s) / d(sum RR_i / m)` equals `1.0`
    // with single-counted rolling resistance (`RBR!0x005366d4`) and `2.0` if double-counted.
    let root = game_root();
    if root.join("physics.rbz").is_file() {
        let vfs = RbrVfs::open_game_root(root).unwrap();
        let db_ngp = SurfaceDatabase::load_from_vfs(&vfs).unwrap();
        let (_, polo_src) = resolve_physics_for_car(root, None, Some("VW Polo GTI R5")).unwrap();
        let mut polo = CarPhysicsConfig::load(&vfs, "VW Polo GTI R5", &polo_src, StageSurface::Tarmac).unwrap();
        polo.drag_coeff = 0.0;
        polo.front_downforce_150kmh = 0.0;
        polo.rear_downforce_150kmh = 0.0;
        for w in &mut polo.wheels {
            w.strut.valid = false;
        }
        let tyre_t = db_ngp.tyre_for_surface(StageSurface::Tarmac);
        let coast = CarInputs { clutch: 1.0, manual_clutch: true, auto_shift: false, direct_gear: Some(1), ..CarInputs::default() };

        let measure_coast = |stage: &StageCollision, mat: &SurfaceMaterial| -> (f32, f32) {
            let mut sim = VehicleSim::new(polo.clone(), tyre_t.clone(), stage, Vec3::ZERO, Vec3::NEG_Y);
            sim.powertrain.current_gear = 1;
            sim.powertrain.target_gear = 1;
            for _ in 0..150 {
                sim.step_fixed_once(stage, coast);
            }
            sim.state.linear_vel_phys = Vec3::new(0.0, -25.0, 0.0);
            sim.state.angular_vel_phys = Vec3::ZERO;
            for i in 0..4 {
                sim.state.wheels[i].angular_velocity = 25.0 / polo.wheels[i].radius;
            }
            for _ in 0..150 {
                sim.step_fixed_once(stage, coast);
            }
            let mut expected_rr_n = 0.0f32;
            for i in 0..4 {
                let fz = sim.state.wheels[i].normal_load;
                let w_tyre = tyre_t.with_car_ngp_overrides(polo.mass, &polo.wheels[i].tyre_override);
                let mut st_tmp = TyreDynamicState::new(w_tyre.optimal_temp_k);
                let tf = step_tyre_forces(
                    &TyreStepInput {
                        tyre: &w_tyre,
                        surface: mat,
                        normal_load_n: fz,
                        v_long: 25.0,
                        v_lat: 0.0,
                        wheel_omega: 25.0 / polo.wheels[i].radius,
                        spin_angle: 0.0,
                        spin_inertia: polo.wheels[i].spin_inertia,
                        drive_torque_nm: 0.0,
                        brake_torque_max_nm: 0.0,
                        radius: polo.wheels[i].radius,
                        pressure_pa: polo.wheels[i].tyre_pressure_pa,
                        ambient_temp_k: 293.15,
                        weather_wetness: 0.0,
                        tyre_heat_scale: 1.0,
                        camber_sin_left: 0.0,
                        inclination_sin_outward: 0.0,
                        dt: FIXED_DT,
                    },
                    &mut st_tmp,
                );
                expected_rr_n += tf.rolling_resistance.abs();
            }
            let v0 = -sim.state.linear_vel_phys.y;
            for _ in 0..300 {
                sim.step_fixed_once(stage, coast);
            }
            let v1 = -sim.state.linear_vel_phys.y;
            (v0 - v1, expected_rr_n / polo.mass)
        };

        let stage_syn = flat_test_stage(0);
        let mat_syn = SurfaceDatabase::default().material(0).clone();
        let mat_ngp = db_ngp.material(0).clone();
        let stage_ngp = flat_test_stage_with_surfaces(0, db_ngp);
        let (dv_syn, exp_syn) = measure_coast(&stage_syn, &mat_syn);
        let (dv_ngp, exp_ngp) = measure_coast(&stage_ngp, &mat_ngp);
        let d_actual = (dv_syn - dv_ngp).abs();
        let d_expected = (exp_syn - exp_ngp).abs();
        assert!(d_expected > 0.03, "surfaces must differ in rolling resistance");
        let slope = d_actual / d_expected;
        assert!(
            (0.85..=1.15).contains(&slope),
            "vehicle rolling-resistance slope d(dv)/d(RR/m) must be 1.0x (0.85..1.15), got {slope:.3} (d_actual={d_actual:.4}, d_expected={d_expected:.4}, syn={dv_syn:.4}/{exp_syn:.4}, ngp={dv_ngp:.4}/{exp_ngp:.4})"
        );
    }
}

#[test]
fn r1_audit_regressions_tyre_clamp_ngp_damper_helper_bumpstop_cooling_and_wear_order() {
    // 1. Reversed clamp guard in `TyreCompound::recompute_thermal_masses` (`CarcassRadius=0.100, CarcassThickness=0.025`).
    let mut tiny = TyreCompound::default_for(StageSurface::Tarmac);
    tiny.carcass_radius = 0.100;
    tiny.carcass_thickness = 0.025;
    tiny.recompute_thermal_masses();
    assert!(tiny.gas_volume_m3.is_finite() && tiny.gas_volume_m3 > 0.0);
    assert!(tiny.mass_carcass_kg.is_finite() && tiny.mass_carcass_kg > 0.0);

    // 2. Exact NGP damper slope switch (`NGP!0x1005a1b3–0x1005a259`, offset=0, `>=` at breakpoint).
    let root = game_root();
    if root.join("physics.rbz").is_file() {
        let vfs = RbrVfs::open_game_root(root).unwrap();
        let (_, polo_src) = resolve_physics_for_car(root, None, Some("VW Polo GTI R5")).unwrap();
        let polo = CarPhysicsConfig::load(&vfs, "VW Polo GTI R5", &polo_src, StageSurface::Tarmac).unwrap();
        let se_polo_bump = polo.wheels[0].evaluate_suspension(0.225, -1.0, 0.0);
        assert_eq!(se_polo_bump.damper_offset_n, 0.0);
        assert!((se_polo_bump.damper_force_n - 4_470.0).abs() < 1.0, "Polo LF -1 m/s bump must be 4470 N, got {}", se_polo_bump.damper_force_n);

        if let Some(c3_pack) = list_physics_packs(root).into_iter().find(|p| p.name.contains("C3 WRC")) {
            let c3 = CarPhysicsConfig::load(&vfs, &c3_pack.name, &c3_pack.source, StageSurface::Tarmac).unwrap();
            let se_c3_brk = c3.wheels[0].evaluate_suspension(0.24, 0.30, 0.0);
            assert_eq!(se_c3_brk.damper_offset_n, 0.0);
            assert!((se_c3_brk.damper_force_n + 1_488.0).abs() < 1.0, "C3 WRC LF at +0.30 m/s rebound breakpoint must be -1488 N, got {}", se_c3_brk.damper_force_n);
        }

        // 3. HelperSpringMinLength derived as `0.4 * HelperSpringLength` (`NGP!0x10059a94–0x10059ab4`).
        let mut polo_edit = polo.clone();
        let mut s = polo_edit.extract_setup();
        s.corners[0].helper_spring_length = 0.110;
        s.corners[0].helper_spring_min_length = 0.032; // stale old min length
        polo_edit.apply_setup(&s);
        assert!((polo_edit.wheels[0].helper_spring_min_length - 0.044).abs() < 1e-5);
        let se_h = polo_edit.wheels[0].evaluate_suspension(0.20, 0.0, 0.0);
        assert!(!se_h.helper_active, "at 0.20 m travel with H_len=0.11, H_min=0.044 must coil-bind");
        assert!((se_h.spring_force_n - 3_302.4).abs() < 2.0, "expected ~3302.4 N, got {}", se_h.spring_force_n);

        // 4. Bumpstop validation: explicit K=0 rejected (retains 270k); valid Cb=5000, Cr=50000 retains Cr/Cb=10;
        //    stock car without bumpstop ranges rejects NGP bumpstop override.
        let mut s_zero = polo.extract_setup();
        s_zero.bumpstop_stiffness_front_ngp = Some(0.0);
        let mut polo_zero = polo.clone();
        polo_zero.apply_setup(&s_zero);
        assert!((polo_zero.wheels[0].bumpstop_stiffness - 270_000.0).abs() < 1.0, "explicit K=0 must retain 270000");

        let mut s_ratio = polo.extract_setup();
        s_ratio.bumpstop_damping_bump_front_ngp = Some(5_000.0);
        s_ratio.bumpstop_damping_rebound_front_ngp = Some(50_000.0);
        let mut polo_ratio = polo.clone();
        polo_ratio.apply_setup(&s_ratio);
        assert!((polo_ratio.wheels[0].bumpstop_rebound_scale - 10.0).abs() < 1e-3, "valid Cr/Cb=10 must not be truncated");

        let (_, xsara_src) = resolve_physics_for_car(root, None, Some("c_xsara")).unwrap();
        let mut xsara = CarPhysicsConfig::load(&vfs, "Citroen Xsara WRC (stock)", &xsara_src, StageSurface::Tarmac).unwrap();
        let k_orig = xsara.wheels[0].bumpstop_stiffness;
        let mut s_xs = xsara.extract_setup();
        s_xs.bumpstop_stiffness_front_ngp = Some(275_000.0);
        s_xs.bumpstop_damping_bump_front_ngp = Some(15_000.0);
        s_xs.bumpstop_damping_rebound_front_ngp = Some(20_000.0);
        xsara.apply_setup(&s_xs);
        assert!((xsara.wheels[0].bumpstop_stiffness - k_orig).abs() < 1.0, "stock car without BS ranges must ignore NGP BS override");
    }

    // 5. Road cooling matches native `RBR!0x00530c50` + `0x0053425f` (`c_p = 2000 J/(kg·K)`,
    //    `contact_conductance(130 kPa) = 1.05`: `~0.3028 K` dry, `~1.0297 K` wet at c_sec=85, A=0.024, dt=0.01).
    let mut t_cool = TyreCompound::default_for(StageSurface::Tarmac);
    t_cool.mass_skin_kg = 85.0 / 2_000.0; // exact c_sec = 85 J/K
    let cool_delta = |wet: f32| {
        let mut st_no = TyreDynamicState::new(338.15);
        let mut st_yes = TyreDynamicState::new(338.15);
        step_tyre_thermal(&t_cool, &mut st_no, 0, 0.315, 0.0, wet, 25.0, 80.0, 0.0, 0.0, 293.14, 1.0, 0.01);
        step_tyre_thermal(&t_cool, &mut st_yes, 0, 0.315, 0.024, wet, 25.0, 80.0, 0.0, 0.0, 293.14, 1.0, 0.01);
        st_no.surface_temp_k - st_yes.surface_temp_k
    };
    let d_dry = cool_delta(0.0);
    let d_wet = cool_delta(0.8);
    assert!((d_dry - 0.3028).abs() < 0.01, "dry road cooling expected ~0.303 K, got {d_dry:.4} K");
    assert!((d_wet - 1.0297).abs() < 0.02, "wet road cooling expected ~1.030 K, got {d_wet:.4} K");

    // 6. Locked-wheel wear samples pre-heat temperature bracket (`RBR!0x0053645e -> 0x0053436e`).
    let tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let surf = SurfaceMaterial::synthetic_tarmac();
    let mut st_lock = TyreDynamicState::new(382.8);
    let pre_rub_wear = tyre.sample_temp_wear(st_lock.sector_temps_k[0]);
    let inp_lock = TyreStepInput {
        v_long: 50.0,
        v_lat: 0.0,
        wheel_omega: 0.0,
        brake_torque_max_nm: 20_000.0,
        ..base_tyre_input(&tyre, &surf)
    };
    let pre_press_stiff = tyre.sample_pressure_stiffness(st_lock.live_pressure_pa(inp_lock.pressure_pa));
    let _ = step_tyre_forces(&inp_lock, &mut st_lock);
    // At 382.8 K, native road cooling exceeds hot-damped skin heating, shifting the active sector
    // downward just like Unicorn `RBR!0x00534090` (`382.8 -> ~382.55 K`); wear must still sample
    // the pre-step temperature bracket (`RubWear_T(382.8)`), NOT the post-step temperature.
    assert!(
        (st_lock.surface_temp_k - 382.8).abs() > 0.05,
        "locked wheel at 382.8 K must shift active sector temp across RubWear slope, got {}",
        st_lock.surface_temp_k
    );
    let post_rub_wear = tyre.sample_temp_wear(st_lock.surface_temp_k);
    assert!(
        (post_rub_wear - pre_rub_wear).abs() > 1e-4,
        "test should cross RubWear slope (pre={pre_rub_wear}, post={post_rub_wear})"
    );
    // Expected wear matches pre-heat RubWear bracket using the exact live-pressure `k_vert`.
    let k_vert = (tyre.carcass_stiffness_vertical * pre_press_stiff).max(40_000.0);
    let pen = (2_900.0f32 / k_vert).clamp(0.002, 0.315 * 0.28);
    let area = 2.0 * ((2.0 * 0.315 - pen) * pen).sqrt() * tyre.tread_width;
    let p_contact = 2_900.0 / area;
    let pred_pre = p_contact * 1.0 * pre_rub_wear * 50.0 * FIXED_DT * 1.8e-8;
    let pred_post = p_contact * 1.0 * post_rub_wear * 50.0 * FIXED_DT * 1.8e-8;
    assert!(
        (st_lock.sector_wear[0] - pred_pre).abs() < (st_lock.sector_wear[0] - pred_post).abs(),
        "wear ({}) must follow pre-heat bracket ({pred_pre}) rather than post-heat ({pred_post})",
        st_lock.sector_wear[0]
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

#[test]
fn r2_zero_hs_bump_thermal_overflow_range_keys_asymmetric_rebound_and_handbrake() {
    // 1. Extreme tyre geometry (`TreadWidth = 1e38`) must never overflow thermal masses or panic
    //    in `step_tyre_thermal` / `step_tyre_forces` on tick 1 or tick 2+, including width-only
    //    `with_car_ngp_overrides` and `TyreType00` LSP parsing (bounds must clamp `tread_width`).
    let base_tyre = TyreCompound::default_for(StageSurface::Tarmac);
    let ov_width_only = WheelTyreOverride {
        tread_width: Some(1.0e38),
        ..WheelTyreOverride::default()
    };
    let width_only_tyre = base_tyre.with_car_ngp_overrides(1_300.0, &ov_width_only);
    assert!(
        width_only_tyre.tread_width <= 2.0 && width_only_tyre.mass_skin_kg.is_finite(),
        "width-only override must bound tread_width ({}) and skin mass ({})",
        width_only_tyre.tread_width,
        width_only_tyre.mass_skin_kg
    );
    let ov_huge = WheelTyreOverride {
        tread_width: Some(1.0e38),
        carcass_width: Some(1.0e38),
        carcass_radius: Some(1.0e38),
        ..WheelTyreOverride::default()
    };
    let huge_tyre = base_tyre.with_car_ngp_overrides(1_300.0, &ov_huge);
    assert!(huge_tyre.tread_width <= 2.0);
    assert!(huge_tyre.mass_skin_kg.is_finite() && huge_tyre.mass_skin_kg > 0.0);
    assert!(huge_tyre.mass_tread_kg.is_finite() && huge_tyre.mass_tread_kg > 0.0);
    assert!(huge_tyre.mass_carcass_kg.is_finite() && huge_tyre.mass_carcass_kg > 0.0);
    assert!(huge_tyre.gas_volume_m3.is_finite() && huge_tyre.gas_volume_m3 > 0.0);
    let surf = SurfaceMaterial::synthetic_tarmac();
    let mut st_huge = TyreDynamicState::new(huge_tyre.optimal_temp_k);
    for _ in 0..5 {
        let out = step_tyre_forces(&base_tyre_input(&huge_tyre, &surf), &mut st_huge);
        assert!(out.force_long.is_finite() && out.force_lat.is_finite());
        assert!(st_huge.surface_temp_k.is_finite() && st_huge.tread_temp_k.is_finite());
        assert!(st_huge.carcass_temp_k.is_finite() && st_huge.gas_temp_k.is_finite());
    }
    // Even if a caller mutates struct fields directly without calling `recompute_thermal_masses`.
    let mut raw_bad = base_tyre.clone();
    raw_bad.tread_width = 1.0e38;
    raw_bad.mass_skin_kg = f32::INFINITY;
    raw_bad.mass_tread_kg = f32::NAN;
    let mut st_bad = TyreDynamicState::new(338.15);
    for _ in 0..3 {
        step_tyre_thermal(&raw_bad, &mut st_bad, 0, 0.315, 0.024, 0.2, 25.0, 80.0, 5_000.0, 100.0, 293.14, 1.0, 0.01);
        assert!(st_bad.surface_temp_k.is_finite() && st_bad.tread_temp_k.is_finite());
    }

    let root = game_root();
    if !root.join("physics.rbz").is_file() {
        return;
    }
    let vfs = RbrVfs::open_game_root(root).unwrap();

    // 2. Shipped zero `BumpHighSpeedBreak` & `DampingBumpHighSpeed` (2-way single-slope bump):
    //    Citroen DS3 R1 LF (`C_lo = 5100, C_hi = 0, break = 0`) -> 5100 N at -1 m/s, plus all
    //    468 zero-break corners across all 330 shipped configs.
    let ds3_pack = list_physics_packs(root)
        .into_iter()
        .find(|p| p.name == "Citroen DS3 R1")
        .expect("Citroen DS3 R1 physics pack present");
    let mut ds3 = CarPhysicsConfig::load(&vfs, &ds3_pack.name, &ds3_pack.source, StageSurface::Tarmac).unwrap();
    assert_eq!(ds3.wheels[0].bump_hs_break, 0.0);
    assert_eq!(ds3.wheels[0].damp_bump_hs, 0.0);
    assert_eq!(ds3.setup_ranges.corners[0].damping_bump.min, 5_100.0);
    assert_eq!(ds3.setup_ranges.corners[0].damping_bump_high_speed.max, 0.0);
    let se_ds3 = ds3.wheels[0].evaluate_suspension(0.20, -1.0, 0.0);
    assert!((se_ds3.damper_force_n - 5_100.0).abs() < 1e-2, "DS3 LF must use 5100 N LS slope, got {}", se_ds3.damper_force_n);
    let ds3_setup = ds3.extract_setup();
    assert_eq!(ds3_setup.corners[0].bump_high_speed_break, 0.0);
    assert_eq!(ds3_setup.corners[0].damping_bump_high_speed, 0.0);
    ds3.apply_setup(&ds3_setup);
    assert_eq!(ds3.wheels[0].bump_hs_break, 0.0);
    assert!((ds3.wheels[0].evaluate_suspension(0.20, -1.0, 0.0).damper_force_n - 5_100.0).abs() < 1e-2);

    let mut zero_break_corners = 0usize;
    let suffixes = ["LF", "RF", "LB", "RB"];
    for pack in list_physics_packs(root) {
        for surf_kind in [StageSurface::Tarmac, StageSurface::Gravel, StageSurface::Snow] {
            let stem = surf_kind.lsp_stem();
            let Ok(setup_bytes) = pack.source.read_file(&vfs, &format!("setups/d_{stem}.lsp")) else {
                continue;
            };
            let setup_doc = LspDocument::parse_bytes(&setup_bytes).unwrap();
            let Some(setup_root) = setup_doc.root_block() else {
                continue;
            };
            let cfg = CarPhysicsConfig::load(&vfs, &pack.name, &pack.source, surf_kind).unwrap();
            for (i, suf) in suffixes.iter().enumerate() {
                let raw_brk = setup_root
                    .sub_block(&format!("SpringDamper{suf}"))
                    .and_then(|b| b.field_f64("BumpHighSpeedBreak"));
                if raw_brk == Some(0.0) {
                    zero_break_corners += 1;
                    let w = &cfg.wheels[i];
                    assert_eq!(w.bump_hs_break, 0.0, "{} {} {suf} lost zero BumpHighSpeedBreak", pack.name, stem);
                    let f = w.evaluate_suspension(0.20, -1.0, 0.0).damper_force_n;
                    assert!(
                        (f - w.damp_bump_ls).abs() < 1e-2,
                        "{} {} {suf} expected LS force {}, got {f}",
                        pack.name, stem, w.damp_bump_ls
                    );
                }
            }
        }
    }
    assert!(zero_break_corners >= 468, "expected >=468 zero-HS-bump shipped corners, saw {zero_break_corners}");

    // 3. C3 WRC `DampBumpHiSpeedMin/Max` (`1000..=10000`), `DampBump`/`DampRebound` range keys,
    //    disabled HS rebound reload round-trip, asymmetric LF/RF HS rebound limits, and
    //    `HandbrakePercentage_NGP` `0.0 -> 1.0` & `0.02 -> 0.02` consistency across all paths.
    let c3_pack = list_physics_packs(root)
        .into_iter()
        .find(|p| p.name.contains("C3 WRC"))
        .expect("Citroen C3 WRC physics pack present");
    let c3 = CarPhysicsConfig::load(&vfs, &c3_pack.name, &c3_pack.source, StageSurface::Tarmac).unwrap();
    assert_eq!(c3.setup_ranges.corners[0].damping_bump_high_speed.min, 1_000.0);
    assert_eq!(c3.setup_ranges.corners[0].damping_bump_high_speed.max, 10_000.0);
    assert_ne!(c3.setup_ranges.corners[0].damping_bump.max, 20_000.0, "DampBump range must come from r_tarmac.lsp, not default");
    assert_ne!(c3.setup_ranges.corners[0].damping_rebound.max, 20_000.0, "DampRebound range must come from r_tarmac.lsp, not default");

    // 3a. Rebound damping ceiling clamp (`15000 -> 10000`, `-6000 N` at `+0.6 m/s`).
    let mut c3_ceil = c3.clone();
    let mut s_ceil = c3_ceil.extract_setup();
    s_ceil.high_speed_damping_rebound_front_ngp = Some(15_000.0);
    c3_ceil.apply_setup(&s_ceil);
    assert_eq!(c3_ceil.wheels[0].damp_rebound_hs, 10_000.0);
    assert!((c3_ceil.wheels[0].evaluate_suspension(0.20, 0.6, 0.0).damper_force_n + 6_000.0).abs() < 1.0);

    // 3b. Disabled HS rebound saved via `to_lsp_string()` -> reloaded via `from_lsp()` -> applied
    //     onto an enabled live C3 must disable HS rebound!
    let mut c3_dis = c3.clone();
    let mut s_zero = c3_dis.extract_setup();
    s_zero.high_speed_break_rebound_front_ngp = Some(0.0);
    s_zero.high_speed_damping_rebound_front_ngp = Some(0.0);
    c3_dis.apply_setup(&s_zero);
    assert!(!c3_dis.wheels[0].hs_rebound_enabled);
    let saved_txt = c3_dis.extract_setup().to_lsp_string();
    let reloaded_doc = CarSetupDoc::from_lsp(&LspDocument::parse_bytes(saved_txt.as_bytes()).unwrap(), "dis").unwrap();
    assert_eq!(reloaded_doc.high_speed_break_rebound_front_ngp, None);
    let mut c3_enabled = c3.clone();
    assert!(c3_enabled.wheels[0].hs_rebound_enabled);
    c3_enabled.apply_setup(&reloaded_doc);
    assert!(!c3_enabled.wheels[0].hs_rebound_enabled, "applying disabled setup onto enabled car must disable HS rebound");
    assert_eq!(c3_enabled.wheels[0].rebound_hs_break, 0.0);
    assert_eq!(c3_enabled.wheels[0].damp_rebound_hs, 0.0);

    // 3c. Asymmetric LF/RF HS rebound break limits (`LF <= 0.4, RF <= 1.0`, request `0.65`):
    //     `LF -> 0.4 (-2480 N at +0.5)`, `RF -> 0.65 (-2895 N at +0.5)`, lossless `extract -> apply`.
    let mut c3_asym = c3.clone();
    c3_asym.setup_ranges.corners[0].bump_high_speed_break.max = 0.4;
    c3_asym.setup_ranges.corners[1].bump_high_speed_break.max = 1.0;
    let mut s_asym = c3_asym.extract_setup();
    s_asym.high_speed_break_rebound_front_ngp = Some(0.65);
    c3_asym.apply_setup(&s_asym);
    assert!((c3_asym.wheels[0].rebound_hs_break - 0.4).abs() < 1e-5);
    assert!((c3_asym.wheels[1].rebound_hs_break - 0.65).abs() < 1e-5);
    assert!((c3_asym.wheels[0].evaluate_suspension(0.20, 0.5, 0.0).damper_force_n + 2_480.0).abs() < 1.0);
    assert!((c3_asym.wheels[1].evaluate_suspension(0.20, 0.5, 0.0).damper_force_n + 2_895.0).abs() < 1.0);
    let re_extracted = c3_asym.extract_setup();
    assert!((re_extracted.high_speed_break_rebound_front_ngp.unwrap() - 0.65).abs() < 1e-5);
    let mut c3_asym2 = c3_asym.clone();
    c3_asym2.apply_setup(&re_extracted);
    assert!((c3_asym2.wheels[0].rebound_hs_break - 0.4).abs() < 1e-5);
    assert!((c3_asym2.wheels[1].rebound_hs_break - 0.65).abs() < 1e-5);

    // 3d. `HandbrakePercentage_NGP`: `-1/0/NaN -> 1.0`, valid positives (`0.0004`, `0.004`, `0.02`,
    //     `0.024`, `0.71`) preserved exact across strict `from_documents`, `validate_ngp_setup_bounds`,
    //     live `apply_setup`, garage `clamp_to_ranges`, AND `to_lsp_string -> from_lsp` reload!
    let common_doc = LspDocument::parse_bytes(&c3_pack.source.read_file(&vfs, "common.lsp").unwrap()).unwrap();
    let surf_doc = LspDocument::parse_bytes(&c3_pack.source.read_file(&vfs, "tarmac.lsp").unwrap()).unwrap();
    let range_doc = LspDocument::parse_bytes(&c3_pack.source.read_file(&vfs, "r_tarmac.lsp").unwrap()).unwrap();
    for (raw, expected) in [
        (-1.0f32, 1.0f32),
        (0.0f32, 1.0f32),
        (0.0004f32, 0.0004f32),
        (0.004f32, 0.004f32),
        (0.02f32, 0.02f32),
        (0.024f32, 0.024f32),
        (0.71f32, 0.71f32),
        (1.5f32, 1.0f32),
    ] {
        let mut s_hb = c3.extract_setup();
        s_hb.handbrake_pct_ngp = raw;
        let lsp_doc = LspDocument::parse_bytes(s_hb.to_lsp_string().as_bytes()).unwrap();
        let strict = CarPhysicsConfig::from_documents(
            "c3_hb".into(),
            StageSurface::Tarmac,
            &common_doc,
            &surf_doc,
            Some(&range_doc),
            Some(&lsp_doc),
        )
        .unwrap();
        let mut live = c3.clone();
        live.apply_setup(&s_hb);
        let mut garage = s_hb.clone();
        garage.clamp_to_ranges(&c3.setup_ranges);
        let reloaded = CarSetupDoc::from_lsp(
            &LspDocument::parse_bytes(live.extract_setup().to_lsp_string().as_bytes()).unwrap(),
            "hb_rt",
        )
        .unwrap();
        assert!((strict.drive.handbrake_percentage - expected).abs() < 1e-6, "raw={raw} strict={}", strict.drive.handbrake_percentage);
        assert!((live.drive.handbrake_percentage - expected).abs() < 1e-6, "raw={raw} live={}", live.drive.handbrake_percentage);
        assert!((garage.handbrake_pct_ngp - expected).abs() < 1e-6, "raw={raw} garage={}", garage.handbrake_pct_ngp);
        assert!((reloaded.handbrake_pct_ngp - expected).abs() < 1e-6, "raw={raw} reloaded={}", reloaded.handbrake_pct_ngp);
    }
    let mut s_nan = c3.extract_setup();
    s_nan.handbrake_pct_ngp = f32::NAN;
    let _ = rbr_formats::setup::validate_ngp_setup_bounds(
        &mut s_nan,
        &c3.setup_ranges,
        rbr_formats::setup::NgpDiffTopology::Active,
        rbr_formats::setup::NgpDiffTopology::Mechanical,
        rbr_formats::setup::NgpDiffTopology::Mechanical,
    );
    assert_eq!(s_nan.handbrake_pct_ngp, 1.0, "NaN handbrake must validate to 1.0");

    // 4. Round-3 edge regressions:
    // 4a. Inf/-Inf tyre geometry overrides (`CarcassRadius_NGP=1e39`, `TreadDepth_NGP=-1e39`) must
    //     never produce `NaN` wheel radius/inertia or `NaN` spin_angle in `VehicleSim`.
    let surf_str = String::from_utf8_lossy(&c3_pack.source.read_file(&vfs, "tarmac.lsp").unwrap()).into_owned();
    let mut injected = surf_str;
    if let Some(pos) = injected.find("CarcassRadius_NGP") {
        let line_end = injected[pos..].find('\n').map_or(injected.len(), |d| pos + d);
        injected.replace_range(pos..line_end, "CarcassRadius_NGP 1e39\n    TreadDepth_NGP -1e39");
    } else {
        panic!("expected CarcassRadius_NGP in C3 tarmac.lsp");
    }
    let extreme_surf_doc = LspDocument::parse_bytes(injected.as_bytes()).unwrap();
    let c3_extreme = CarPhysicsConfig::from_documents(
        "c3_extreme_rad".into(),
        StageSurface::Tarmac,
        &common_doc,
        &extreme_surf_doc,
        Some(&range_doc),
        None,
    )
    .unwrap();
    assert!(c3_extreme.wheels[0].radius.is_finite() && c3_extreme.wheels[0].radius >= 0.22);
    assert!(c3_extreme.wheels[0].spin_inertia.is_finite() && c3_extreme.wheels[0].spin_inertia >= 0.7);
    let stage = flat_test_stage(0);
    let mut sim_ext = VehicleSim::new(
        c3_extreme,
        TyreCompound::default_for(StageSurface::Tarmac),
        &stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    for _ in 0..4 {
        sim_ext.step_fixed_once(&stage, CarInputs::default());
        assert!(sim_ext.state.cog_pos_phys.is_finite() && sim_ext.state.linear_vel_phys.is_finite());
        for w in &sim_ext.state.wheels {
            assert!(w.spin_angle.is_finite() && w.angular_velocity.is_finite());
        }
    }

    // 4b. DS3 LF edited dampers must obey authored `r_tarmac.lsp` limits (`5100/6960/0/0`) on BOTH
    //     strict `from_documents` AND live `apply_setup` (`NGP.dll!0x10059b15–0x10059bc0`).
    let ds3_common = LspDocument::parse_bytes(&ds3_pack.source.read_file(&vfs, "common.lsp").unwrap()).unwrap();
    let ds3_surf = LspDocument::parse_bytes(&ds3_pack.source.read_file(&vfs, "tarmac.lsp").unwrap()).unwrap();
    let ds3_range = LspDocument::parse_bytes(&ds3_pack.source.read_file(&vfs, "r_tarmac.lsp").unwrap()).unwrap();
    let mut s_ds3_bad = ds3.extract_setup();
    s_ds3_bad.corners[0].damping_bump = 3_000.0;
    s_ds3_bad.corners[0].damping_rebound = 4_000.0;
    s_ds3_bad.corners[0].damping_bump_high_speed = 2_000.0;
    s_ds3_bad.corners[0].bump_high_speed_break = 0.20;
    let ds3_bad_lsp = LspDocument::parse_bytes(s_ds3_bad.to_lsp_string().as_bytes()).unwrap();
    let ds3_strict = CarPhysicsConfig::from_documents(
        "ds3_bad".into(),
        StageSurface::Tarmac,
        &ds3_common,
        &ds3_surf,
        Some(&ds3_range),
        Some(&ds3_bad_lsp),
    )
    .unwrap();
    let mut ds3_live = ds3.clone();
    ds3_live.apply_setup(&s_ds3_bad);
    for (tag, cfg) in [("strict", &ds3_strict), ("live", &ds3_live)] {
        let w = &cfg.wheels[0];
        assert_eq!(w.damp_bump_ls, 5_100.0, "{tag} DS3 LF damp_bump_ls");
        assert_eq!(w.damp_rebound_ls, 6_960.0, "{tag} DS3 LF damp_rebound_ls");
        assert_eq!(w.damp_bump_hs, 0.0, "{tag} DS3 LF damp_bump_hs");
        assert_eq!(w.bump_hs_break, 0.0, "{tag} DS3 LF bump_hs_break");
        assert!((w.evaluate_suspension(0.20, -1.0, 0.0).damper_force_n - 5_100.0).abs() < 1e-2);
        assert!((w.evaluate_suspension(0.20, 1.0, 0.0).damper_force_n + 6_960.0).abs() < 1e-2);
    }

    // 4c. Zero HS bump coefficient with positive breakpoint falls through to `RBR!0x0052e162`
    //     plateau (`5370 * 0.30 = 1611 N` at `-1.0 m/s`, `1611 N` at `-0.3 m/s`, `1074 N` at `-0.2 m/s`).
    let mut w_plat = c3.wheels[0];
    w_plat.damp_bump_ls = 5_370.0;
    w_plat.damp_bump_hs = 0.0;
    w_plat.bump_hs_break = 0.30;
    let ev_m1 = w_plat.evaluate_suspension(0.20, -1.0, 0.0);
    assert!((ev_m1.damper_force_n - 1_611.0).abs() < 1e-2, "zero HS bump at -1.0 m/s must plateau at 1611 N, got {}", ev_m1.damper_force_n);
    assert!((ev_m1.damper_offset_n - 1_611.0).abs() < 1e-2 && ev_m1.damper_coeff_ns_m == 0.0);
    let ev_m03 = w_plat.evaluate_suspension(0.20, -0.30, 0.0);
    assert!((ev_m03.damper_force_n - 1_611.0).abs() < 1e-2 && ev_m03.damper_offset_n == 0.0);
    let ev_m02 = w_plat.evaluate_suspension(0.20, -0.20, 0.0);
    assert!((ev_m02.damper_force_n - 1_074.0).abs() < 1e-2);

    // 4d. Garage import (`clamp_to_ranges`) must NOT snap valid sub-grid HS rebound (`0.004`)
    //     or sub-grid `BumpHighSpeedBreak` (`0.0004`) to `0.0`.
    let mut s_sub = c3.extract_setup();
    s_sub.high_speed_break_rebound_front_ngp = Some(0.004);
    s_sub.corners[0].bump_high_speed_break = 0.0004;
    s_sub.clamp_to_ranges(&c3.setup_ranges);
    assert!(
        (s_sub.high_speed_break_rebound_front_ngp.unwrap() - 0.004).abs() < 1e-6,
        "garage import must preserve valid sub-grid HS rebound break 0.004, got {:?}",
        s_sub.high_speed_break_rebound_front_ngp
    );
    assert!(
        (s_sub.corners[0].bump_high_speed_break - 0.0004).abs() < 1e-6,
        "garage import must preserve valid sub-grid bump HS break 0.0004, got {}",
        s_sub.corners[0].bump_high_speed_break
    );
    let mut c3_sub = c3.clone();
    c3_sub.apply_setup(&s_sub);
    assert!(c3_sub.wheels[0].hs_rebound_enabled);
    assert!((c3_sub.wheels[0].evaluate_suspension(0.20, 0.5, 0.0).damper_force_n + 2_480.0).abs() < 1.0);
    assert!((c3_sub.wheels[0].evaluate_suspension(0.20, -1.0, 0.0).damper_force_n - 4_130.0).abs() < 1.0);

    // 4e. Round-4 stress edge cases: inverted strut (`inner > outer`) never panics, extreme
    //     `Performance_NGP=1e20` stays finite, `HelperSpringStiffness=1e38` stays finite on live
    //     `apply_setup`, and `DampBumpHiSpeedMin=Max=0` HS rebound matches native on both paths.
    let ov_perf = WheelTyreOverride {
        performance: Some(1.0e20),
        ..WheelTyreOverride::default()
    };
    let perf_tyre = base_tyre.with_car_ngp_overrides(1_300.0, &ov_perf);
    assert!(perf_tyre.cornering_stiffness.iter().all(|v| v.is_finite()));
    assert!(perf_tyre.traction_stiffness.iter().all(|v| v.is_finite()));

    let mut c3_inv = c3.clone();
    c3_inv.wheels[0].inner_bump_pos = 0.50;
    c3_inv.wheels[0].outer_droop_pos = 0.32;
    let mut sim_inv = VehicleSim::new(c3_inv, base_tyre.clone(), &stage, Vec3::ZERO, Vec3::NEG_Y);
    for _ in 0..4 {
        sim_inv.step_fixed_once(&stage, CarInputs::default());
        assert!(sim_inv.state.cog_pos_phys.is_finite());
    }

    let mut c3_help = c3.clone();
    c3_help.setup_ranges.corners[0].helper_spring_stiffness.max = 1.0e38;
    let mut s_help = c3_help.extract_setup();
    s_help.corners[0].helper_spring_stiffness = 1.0e38;
    c3_help.apply_setup(&s_help);
    assert!(c3_help.wheels[0].evaluate_suspension(0.20, 0.0, 0.0).spring_force_n.is_finite());

    let mut c3_zero_hs = c3.clone();
    c3_zero_hs.setup_ranges.corners[0].damping_bump_high_speed = rbr_formats::setup::RangeSpec::new(0.0, 0.0, 0.0);
    c3_zero_hs.setup_ranges.corners[1].damping_bump_high_speed = rbr_formats::setup::RangeSpec::new(0.0, 0.0, 0.0);
    let mut s_zhs = c3_zero_hs.extract_setup();
    s_zhs.high_speed_break_rebound_front_ngp = Some(0.30);
    s_zhs.high_speed_damping_rebound_front_ngp = Some(4_960.0);
    c3_zero_hs.apply_setup(&s_zhs);
    assert!(c3_zero_hs.wheels[0].hs_rebound_enabled && c3_zero_hs.wheels[0].damp_rebound_hs == 0.0);
    assert!((c3_zero_hs.wheels[0].evaluate_suspension(0.20, 1.0, 0.0).damper_force_n + 1_737.0).abs() < 1.0);
}

#[test]
fn full_game_outer_r1_a2_tyre_thermal_conductance_wear_radius_and_wet_wear() {
    use rbr_physics::surface::{TyreCompound, WheelTyreOverride};
    use rbr_physics::tyre::{
        TyreDynamicState, TyreStepInput, contact_conductance_with_knots, step_tyre_forces,
        step_tyre_thermal_full,
    };

    let base = TyreCompound::ngp75_compound(0); // tarmac_dry: r_carc=0.305, tread_d=0.01, w_tread=0.20, w_carc=0.225

    // A2-O1-2 + REG-A2-3: `NGP.dll!0x1005b060..0x1005b19e` scales conductance P_KNOTS by
    // `(0x3d8779a6 [0.066149995] / (w_avg * r_out)) * mass_scale`.
    let light = base.with_car_ngp_overrides(1_200.0, &WheelTyreOverride::default());
    let expected_scale = (f32::from_bits(0x3d87_79a6) / (0.2125 * 0.315)) * (1_200.0 * 0.000_714);
    assert!(
        (light.conductance_pressure_knots_pa[0] - 50_000.0 * expected_scale).abs() < 0.05,
        "REG-A2-3: expected exact 0x3d8779a6 scaled knot0 {}, got {}",
        50_000.0 * expected_scale,
        light.conductance_pressure_knots_pa[0]
    );
    let c_unscaled = rbr_physics::contact_conductance(60_000.0);
    let c_scaled = contact_conductance_with_knots(60_000.0, &light.conductance_pressure_knots_pa);
    assert!(
        (c_scaled - c_unscaled).abs() > 0.05,
        "scaled conductance knots must change conductance lookup at 60 kPa"
    );

    // A2-O1-3: `NGP!0x1004d480` sidewall cooling uses `carcass_radius` & per-axle cooling factor (`Front/RearTyreCoolingFtr_NGP`).
    let cool_default = base.with_car_ngp_overrides(1_400.0, &WheelTyreOverride::default());
    let cool_high = base.with_car_ngp_overrides(
        1_400.0,
        &WheelTyreOverride {
            sidewall_cooling_ftr: Some(12.0),
            ..WheelTyreOverride::default()
        },
    );
    let mut st_def = TyreDynamicState::new(370.0);
    let mut st_hi = TyreDynamicState::new(370.0);
    for _ in 0..300 {
        step_tyre_thermal_full(&cool_default, &mut st_def, 0, 0.315, 0.0, 0.0, 0.0, 0.0, 30.0, 95.0, 0.0, 0.0, 293.15, 1.0, 0.02);
        step_tyre_thermal_full(&cool_high, &mut st_hi, 0, 0.315, 0.0, 0.0, 0.0, 0.0, 30.0, 95.0, 0.0, 0.0, 293.15, 1.0, 0.02);
    }
    assert!(
        st_hi.carcass_temp_k < st_def.carcass_temp_k - 0.5,
        "sidewall_cooling_ftr=12.0 must cool carcass faster than default 6.0 ({} vs {})",
        st_hi.carcass_temp_k,
        st_def.carcass_temp_k
    );
    // Exact geometry check: `area_sidewall = TAU * (r_carc^2 - r_rim^2)` uses `r_carc` (0.305), NOT `r_outer` (0.315).
    // Verify analytical cooling rate on 1 step with equal tread/gas/carcass temp at 350 K -> only sidewall cooling cools carcass!
    let mut st_geo = TyreDynamicState::new(350.0);
    st_geo.gas_temp_k = 350.0;
    st_geo.tread_temp_k = 350.0;
    st_geo.carcass_temp_k = 350.0;
    step_tyre_thermal_full(&cool_default, &mut st_geo, 0, 0.315, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 293.15, 1.0, 0.05);
    let t_air_surf = 298.15 - 293.14 + 293.15;
    let r_rim = 0.305f32 + 0.01 - 0.09;
    let area_sw_retail = std::f32::consts::TAU * (0.305f32 * 0.305 - r_rim * r_rim);
    let expected_dt = -((350.0 - t_air_surf) * 20.0 * area_sw_retail / (cool_default.mass_carcass_kg * 2000.0)) * 0.05;
    let actual_dt = st_geo.carcass_temp_k - 350.0;
    assert!(
        (actual_dt - expected_dt).abs() < 2e-5,
        "sidewall cooling delta must match carcass_radius geometry: expected {expected_dt}, got {actual_dt}"
    );

    // A2-O1-4: Worn tread sector shrinks `worn_r_outer` and contact patch `half_len` (shortening pneumatic trail).
    let surf = rbr_physics::surface::SurfaceMaterial::synthetic_tarmac();
    let mut st_fresh = TyreDynamicState::new(338.15);
    let mut st_worn = TyreDynamicState::new(338.15);
    st_worn.sector_wear[0] = 1.0;
    let inp = TyreStepInput {
        tyre: &base,
        surface: &surf,
        normal_load_n: 3_500.0,
        v_long: 15.0,
        v_lat: 2.0,
        wheel_omega: 15.0 / 0.315,
        spin_angle: 0.0,
        spin_inertia: 1.1,
        drive_torque_nm: 0.0,
        brake_torque_max_nm: 0.0,
        radius: 0.315,
        pressure_pa: 200_000.0,
        ambient_temp_k: 293.15,
        weather_wetness: 0.0,
        tyre_heat_scale: 1.0,
        camber_sin_left: 0.0,
        inclination_sin_outward: 0.0,
        dt: 0.005,
    };
    let f_fresh = step_tyre_forces(&inp, &mut st_fresh);
    let f_worn = step_tyre_forces(&inp, &mut st_worn);
    assert!(
        f_worn.pneumatic_trail_m < f_fresh.pneumatic_trail_m * 0.99,
        "worn tread must shrink contact patch half-length & pneumatic trail ({} vs {})",
        f_worn.pneumatic_trail_m,
        f_fresh.pneumatic_trail_m
    );

    // A2-O1-5: `wet_wear_mult` (`RBR!0x0053655f`) is unclamped for modded `WetnessWearFtr` outside `[0.50, 1.10]`.
    let mut hi_ww = base.clone();
    hi_ww.wet_wear_factor = 1.40;
    let mut lo_ww = base.clone();
    lo_ww.wet_wear_factor = 1.10;
    let mut st_hi_w = TyreDynamicState::new(338.15);
    let mut st_lo_w = TyreDynamicState::new(338.15);
    st_hi_w.sector_wear[0] = 1.0;
    st_lo_w.sector_wear[0] = 1.0;
    let wet_inp = TyreStepInput {
        weather_wetness: 1.0,
        v_lat: 4.0,
        ..inp
    };
    let fh = step_tyre_forces(&TyreStepInput { tyre: &hi_ww, ..wet_inp }, &mut st_hi_w);
    let fl = step_tyre_forces(&TyreStepInput { tyre: &lo_ww, ..wet_inp }, &mut st_lo_w);
    assert!(
        fh.force_lat.abs() > fl.force_lat.abs() * 1.05,
        "unclamped wet_wear_factor=1.40 must exceed 1.10 ({} vs {})",
        fh.force_lat,
        fl.force_lat
    );

    // REG-A2-1: `CarPhysicsConfig::from_documents` parses `FrontTyreCoolingFtr_NGP`,
    // `RearTyreCoolingFtr_NGP`, and `TyreHeatFlowFtr_NGP` from `DriveOptions` (`r_*.lsp`, `NGP!0x100498d8`).
    let empty_doc = LspDocument::parse_str("((\"(null)\"))").expect("parse empty car doc");
    let ranges_doc = LspDocument::parse_str(
        "((\"(null)\"\n\
           DriveOptions\n\
           (\"(null)\"\n\
             FrontTyreCoolingFtr_NGP 12\n\
             RearTyreCoolingFtr_NGP 9.7\n\
             TyreHeatFlowFtr_NGP 650\n\
           )\n\
         ))\n",
    )
    .expect("parse synthetic DriveOptions");
    let cfg = CarPhysicsConfig::from_documents(
        "TestCar".to_string(),
        StageSurface::Tarmac,
        &empty_doc,
        &empty_doc,
        Some(&ranges_doc),
        None,
    )
    .expect("parse CarPhysicsConfig");
    assert_eq!(cfg.wheels[0].tyre_override.sidewall_cooling_ftr, Some(12.0));
    assert_eq!(cfg.wheels[1].tyre_override.sidewall_cooling_ftr, Some(12.0));
    assert_eq!(cfg.wheels[2].tyre_override.sidewall_cooling_ftr, Some(9.0));
    assert_eq!(cfg.wheels[3].tyre_override.sidewall_cooling_ftr, Some(9.0));
    assert_eq!(cfg.wheels[0].tyre_override.heat_flow_ftr, Some(650.0));
    assert_eq!(cfg.wheels[2].tyre_override.heat_flow_ftr, Some(650.0));

    // REG-A2-3 + REG-A2-R2-1/2: Worn sector (`sector_wear = 1.0`, `eff_r < rolling_r_for_tyre`)
    // in `VehicleSim::step_fixed` keeps `base_rx`, `m_tyre_world` (lat/normal/long), and `mud_delta`
    // slip velocity anchored on unworn `rolling_r_for_tyre` (`RBR!0x00532e19..0x00532e48`, `0x00533922`).
    let root = game_root();
    if root.join("physics.rbz").is_file() {
        let vfs = RbrVfs::open_game_root(root).unwrap();
        let (_, src) = resolve_physics_for_car(root, None, Some("VW Polo GTI R5")).unwrap();
        let mut cfg_sim =
            CarPhysicsConfig::load(&vfs, "VW Polo GTI R5", &src, StageSurface::Tarmac).unwrap();
        // Zero wear friction drop (`wear_factor = 1.0`) and clear `tread_depth = 0.020 m` (applied
        // via `tyre_override.tread_depth` so `VehicleSim::new` preserves it) so
        // `eff_r = rolling_r_for_tyre - 0.020` cleanly isolates the radius lever in `base_rx`,
        // `m_tyre_world` (`F_lat`, camber `F_normal`, `F_long`), and `mud_delta`.
        let mut tyre_eq = base.clone();
        tyre_eq.wear_factor = [1.0; 6];
        tyre_eq.wet_wear_factor = 1.0;
        tyre_eq.tread_depth = 0.020;
        for w in &mut cfg_sim.wheels {
            w.tyre_override.tread_depth = Some(0.020);
        }
        let r_unworn = cfg_sim.wheels[0].radius;
        let flat_stage = flat_test_stage(0);
        let mut sim_fresh = VehicleSim::new(
            cfg_sim.clone(),
            tyre_eq.clone(),
            &flat_stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        let mut sim_worn = VehicleSim::new(
            cfg_sim.clone(),
            tyre_eq.clone(),
            &flat_stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        // Pre-apply wear BEFORE settling so both cars reach identical static equilibrium load `m*g`.
        sim_worn.set_tyre_sector_wear([[1.0; 8]; 4]);
        let settled = CarInputs {
            brake: 1.0,
            direct_gear: Some(1), // Neutral
            ..CarInputs::default()
        };
        for _ in 0..400 {
            sim_fresh.step_fixed(&flat_stage, settled, 0.005);
            sim_worn.step_fixed(&flat_stage, settled, 0.005);
        }
        // 1) `base_rx` (`vehicle.rs:2932`) & longitudinal `m_tyre_world` (`:2710`):
        //    Neutral gear + large longitudinal slip (`omega = 5 rad/s` at `v = 15 m/s` -> large
        //    negative `F_long`), where `T_rr - F_long * rolling_r - I_w * alpha == 0`.
        let mut sim_rx_f = sim_fresh.clone();
        let mut sim_rx_w = sim_worn.clone();
        sim_rx_f.state.linear_vel_phys = Vec3::new(0.0, -15.0, 0.0);
        sim_rx_w.state.linear_vel_phys = Vec3::new(0.0, -15.0, 0.0);
        for i in 0..4 {
            sim_rx_f.state.wheels[i].angular_velocity = 5.0;
            sim_rx_w.state.wheels[i].angular_velocity = 5.0;
        }
        let neutral_coast = CarInputs {
            direct_gear: Some(1), // Neutral -> drive_torque = 0
            ..CarInputs::default()
        };
        sim_rx_f.step_fixed(&flat_stage, neutral_coast, 0.005);
        sim_rx_w.step_fixed(&flat_stage, neutral_coast, 0.005);
        let rx_f = sim_rx_f.state.wheels[0].long_reaction_torque_nm;
        let rx_w = sim_rx_w.state.wheels[0].long_reaction_torque_nm;
        assert!(
            sim_rx_w.state.wheels[0].slip_ratio.abs() > 0.25,
            "REG-A2-R2-2: expected large longitudinal slip for base_rx test, got {}",
            sim_rx_w.state.wheels[0].slip_ratio
        );
        assert!(
            (rx_w - rx_f).abs() < 0.5,
            "REG-A2-R2-2: neutral-gear worn base_rx must match fresh unworn rolling_r within 0.5 Nm (fresh={rx_f:.3}, worn={rx_w:.3})"
        );
        let pitch_f = sim_rx_f.state.angular_vel_phys.x;
        let pitch_w = sim_rx_w.state.angular_vel_phys.x;
        assert!(
            pitch_f.abs() > 1e-3 && ((pitch_w - pitch_f) / pitch_f).abs() < 0.015,
            "REG-A2-R2-2: worn longitudinal m_tyre_world must use unworn rolling_r (pitch_f={pitch_f:.6}, pitch_w={pitch_w:.6}, rel={:.4}%)",
            ((pitch_w - pitch_f) / pitch_f).abs() * 100.0
        );

        // 2) `m_tyre_world` lateral term (`vehicle.rs:2708`): pure lateral slip at matched static
        //    equilibrium produces `wheel_fwd * rolling_r_for_tyre * cos * F_lat` -> chassis roll
        //    `angular_vel_phys.y`. Reverting `:2708` to `eff_r` shifts roll by ~4%.
        let mut sim_lat_f = sim_fresh.clone();
        let mut sim_lat_w = sim_worn.clone();
        sim_lat_f.state.linear_vel_phys = Vec3::new(8.0, -15.0, 0.0);
        sim_lat_w.state.linear_vel_phys = Vec3::new(8.0, -15.0, 0.0);
        for i in 0..4 {
            sim_lat_f.state.wheels[i].angular_velocity = 15.0 / r_unworn;
            sim_lat_w.state.wheels[i].angular_velocity = 15.0 / r_unworn;
        }
        sim_lat_f.step_fixed(&flat_stage, neutral_coast, 0.005);
        sim_lat_w.step_fixed(&flat_stage, neutral_coast, 0.005);
        let roll_f = sim_lat_f.state.angular_vel_phys.y;
        let roll_w = sim_lat_w.state.angular_vel_phys.y;
        assert!(
            roll_f.abs() > 1e-3 && ((roll_w - roll_f) / roll_f).abs() < 0.015,
            "REG-A2-R2-1: worn lateral m_tyre_world must use unworn rolling_r (roll_f={roll_f:.6}, roll_w={roll_w:.6}, rel={:.4}%)",
            ((roll_w - roll_f) / roll_f).abs() * 100.0
        );

        // 3) `m_tyre_world` camber normal-load term (`vehicle.rs:2709`): clone settled `sim_fresh`
        //    and lower `sim_cam_w` by exact `tread_depth` along `Z` so `tyre_defl`, `normal_load`,
        //    and `r_hub × f_chassis_vec` match to `< 0.01%`, isolating `:2709` cleanly.
        let mut sim_cam_f = sim_fresh.clone();
        let mut sim_cam_w = sim_fresh.clone();
        sim_cam_w.set_tyre_sector_wear([[1.0; 8]; 4]);
        sim_cam_w.state.car_origin_phys.z -= tyre_eq.tread_depth;
        sim_cam_w.state.cog_pos_phys.z -= tyre_eq.tread_depth;
        for (idx, sign) in [(0usize, 1.0f32), (1, -1.0), (2, 1.0), (3, -1.0)] {
            sim_cam_f.config.wheels[idx].strut.wheel_axis_inclination += sign * 0.06;
            sim_cam_w.config.wheels[idx].strut.wheel_axis_inclination += sign * 0.06;
        }
        sim_cam_f.state.angular_vel_phys = Vec3::ZERO;
        sim_cam_w.state.angular_vel_phys = Vec3::ZERO;
        sim_cam_f.step_fixed(&flat_stage, neutral_coast, 0.005);
        sim_cam_w.step_fixed(&flat_stage, neutral_coast, 0.005);
        let cam_roll_f = sim_cam_f.state.angular_vel_phys.y;
        let cam_roll_w = sim_cam_w.state.angular_vel_phys.y;
        assert!(
            cam_roll_f.abs() > 1e-4 && ((cam_roll_w - cam_roll_f) / cam_roll_f).abs() < 0.002,
            "REG-A2-R2-1: worn camber normal m_tyre_world must use unworn rolling_r (fresh={cam_roll_f:.6}, worn={cam_roll_w:.6}, rel={:.4}%)",
            ((cam_roll_w - cam_roll_f) / cam_roll_f).abs() * 100.0
        );

        // 4) `mud_delta` (`vehicle.rs:2962`): on loose gravel (`flat_test_stage(17)`, `sink_depth_m > 0`)
        //    at exact zero unworn slip (`omega = v_long / r_unworn`) with `sector_wear = 1.0`,
        //    `v_slip_long` stays `< 0.5 m/s` -> `car_mud_amount == 0.0` (reverting `:2962` to worn
        //    `eff_r` yields `|v_slip_long| > 1.5 m/s > 0.5` and accumulates non-zero mud!).
        let gravel_stage = flat_test_stage(17);
        let mut sim_mud = VehicleSim::new(
            cfg_sim,
            tyre_eq,
            &gravel_stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        sim_mud.set_tyre_sector_wear([[1.0; 8]; 4]);
        for _ in 0..80 {
            sim_mud.step_fixed(&gravel_stage, settled, 0.005);
        }
        sim_mud.state.car_mud_amount = 0.0;
        sim_mud.state.linear_vel_phys = Vec3::new(0.0, -25.0, 0.0);
        for i in 0..4 {
            sim_mud.state.wheels[i].angular_velocity = 25.0 / r_unworn;
        }
        sim_mud.step_fixed(&gravel_stage, neutral_coast, 0.005);
        assert!(
            sim_mud.state.wheels[0].sink_depth_m > 0.0,
            "REG-A2-R2-2: gravel stage must produce positive sink_depth_m"
        );
        assert_eq!(
            sim_mud.state.car_mud_amount, 0.0,
            "REG-A2-R2-2: zero-slip worn wheel on loose gravel must not accumulate mud via worn eff_r"
        );
    }
}

#[test]
fn full_game_outer_r2_a2_collision_scrape_zero_zone_and_tyre_temp() {
    let root = game_root();
    if !root.join("physics.rbz").is_file() {
        return;
    }
    let vfs = RbrVfs::open_game_root(root).unwrap();
    let (_, src) = resolve_physics_for_car(root, None, Some("VW Polo GTI R5")).unwrap();
    let cfg = CarPhysicsConfig::load(&vfs, "VW Polo GTI R5", &src, StageSurface::Gravel).unwrap();
    let flat_stage = flat_test_stage(0);

    // A2-O2-3: `VehicleSim::apply_setup(..., Some(tyre))` re-seeds all 8 skin sectors, bulk tread,
    // carcass, and `init_gas_temp_k` to the new compound's `optimal_temp_k` (`NGP.dll!0x1005b35d`).
    let dry_gravel = TyreCompound::ngp75_compound(3); // ~343.15 K
    let wet_gravel = TyreCompound::ngp75_compound(5); // ~323.15 K
    assert!((dry_gravel.optimal_temp_k - wet_gravel.optimal_temp_k).abs() > 10.0);
    let mut sim = VehicleSim::new(
        cfg.clone(),
        dry_gravel,
        &flat_stage,
        Vec3::ZERO,
        Vec3::NEG_Y,
    );
    sim.set_tyre_sector_wear([[0.25; 8]; 4]);
    let setup = CarSetupDoc::default();
    sim.apply_setup(&setup, Some(wet_gravel.clone()));
    let w0 = &sim.state.wheels[0];
    assert!(
        (w0.tyre_surface_temp_k - wet_gravel.optimal_temp_k).abs() < 0.5
            && (w0.tyre_tread_temp_k - wet_gravel.optimal_temp_k).abs() < 0.5
            && (w0.tyre_carcass_temp_k - wet_gravel.optimal_temp_k).abs() < 0.5,
        "A2-O2-3: apply_setup compound swap must re-init tyre temps to wet optimal_temp_k ({}, got surf={}, tread={}, carc={})",
        wet_gravel.optimal_temp_k,
        w0.tyre_surface_temp_k,
        w0.tyre_tread_temp_k,
        w0.tyre_carcass_temp_k
    );
    assert!(
        (w0.tyre_pressure_pa - sim.config.wheels[0].tyre_pressure_pa).abs() < 10.0,
        "A2-O2-3: live_pressure_pa must equal nominal setup pressure right after compound swap"
    );
    assert!(
        (w0.tyre_sector_wear[0] - 0.25).abs() < 1e-5,
        "A2-O2-3: compound swap must preserve existing sector_wear"
    );

    // A2-O2-1 & A2-O2-2: Resting/scrape contact invokes `apply_scrape_impact_64zone` (`0.08 * |F_rest|`)
    // when an `.sgc` hull is loaded, AND a `(0, 0)` UV-padding zone impact routes through retail
    // `apply_impact_64zone(0, 0)` without fabricating synthetic 10-zone mechanical damage.
    let sgc_path = root.join("Cars/impreza_2003_kazhol/impreza03.sgc");
    if sgc_path.is_file() {
        let sgc_bytes = std::fs::read(&sgc_path).expect("read impreza03.sgc");
        let hull = ChassisHull::from_sgc_bytes(&sgc_bytes).expect("impreza03 hull");

        // A2-O2-1: Inverted car resting/sliding on roof at `-0.2 m/s` (`> -1.0` so hard-impulse
        // solver skips damage!) must still inflict scrape damage via `apply_scrape_impact_64zone`.
        let mut cfg_scrape = cfg.clone();
        cfg_scrape.chassis_hull = Some(std::sync::Arc::new(hull.clone()));
        let mut sim_scrape = VehicleSim::new(
            cfg_scrape,
            wet_gravel.clone(),
            &flat_stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        sim_scrape.state.damage.damage_difficulty = 3; // Realistic
        sim_scrape.state.orientation_phys = glam::Quat::from_rotation_y(std::f32::consts::PI);
        sim_scrape.state.car_origin_phys = Vec3::new(0.0, 0.0, 0.72);
        sim_scrape.state.cog_pos_phys = sim_scrape.state.car_origin_phys;
        sim_scrape.state.linear_vel_phys = Vec3::new(0.0, -12.0, -0.2);
        for _ in 0..4 {
            sim_scrape.step_fixed(&flat_stage, CarInputs::default(), 0.005);
        }
        let any_deform = sim_scrape.state.damage.deform_zones.iter().any(|&v| v > 0.0);
        assert!(
            any_deform || sim_scrape.state.damage.windshield_damage > 0.0,
            "A2-O2-1: resting/roof-slide contact must apply scrape damage via 0.08*|F_rest|"
        );

        // A2-O2-2: Hull whose `coll`/`coll2` damage maps return `(0, 0)` hit at moderate impulse
        // (below catastrophic kill) must NOT fabricate synthetic 10-zone `radiator_damage`/`engine_health`.
        let mut zero_hull = hull;
        zero_hull.damage_map.fill(0);
        zero_hull.deform_map.fill(0);
        let mut cfg_zero = cfg;
        cfg_zero.chassis_hull = Some(std::sync::Arc::new(zero_hull));
        let mut sim_zero = VehicleSim::new(
            cfg_zero,
            wet_gravel,
            &flat_stage,
            Vec3::ZERO,
            Vec3::NEG_Y,
        );
        sim_zero.state.damage.damage_difficulty = 3;
        sim_zero.state.car_origin_phys = Vec3::new(0.0, 0.0, 0.10);
        sim_zero.state.cog_pos_phys = sim_zero.state.car_origin_phys;
        sim_zero.state.linear_vel_phys = Vec3::new(0.0, 0.0, -3.5);
        sim_zero.step_fixed(&flat_stage, CarInputs::default(), 0.005);
        assert_eq!(
            sim_zero.state.damage.radiator_damage, 0.0,
            "A2-O2-2: (0,0) UV-padding hull impact must not fall back to synthetic 10-zone radiator damage"
        );
        assert_eq!(
            sim_zero.state.damage.engine_health, 1.0,
            "A2-O2-2: (0,0) UV-padding moderate impact must not fabricate synthetic 10-zone engine damage"
        );

        // R1-A2-1: `apply_impact_64zone(0, 0)` still executes `catastrophic_engine_kill`
        // (`zone[0].catastrophic_weight = 0.5`, `RBR!0x004f1390..0x004f13bc`) above
        // `22_000 * mass_scale` N·s while `def_zone >= 64` remains OOB-guarded (`Clio_R3`).
        let mut dmg_zero_cat = rbr_physics::VehicleDamageState {
            damage_difficulty: 3, // Realistic
            ..rbr_physics::VehicleDamageState::default()
        };
        let res_oob = rbr_physics::damage_graph::apply_impact_64zone(
            &mut dmg_zero_cat,
            0,
            64,
            25_000.0,
            1_300.0,
        );
        assert!(
            !res_oob.catastrophic_kill && dmg_zero_cat.engine_alive,
            "R1-A2-1: def_zone >= 64 must remain OOB-guarded"
        );
        let res_zero_cat = rbr_physics::damage_graph::apply_impact_64zone(
            &mut dmg_zero_cat,
            0,
            0,
            25_000.0,
            1_300.0,
        );
        assert!(
            res_zero_cat.catastrophic_kill
                && !dmg_zero_cat.engine_alive
                && dmg_zero_cat.engine_health == 0.0
                && !dmg_zero_cat.starter_intact
                && !dmg_zero_cat.electrical_intact,
            "R1-A2-1: (0,0) high-impulse impact must trigger catastrophic_engine_kill (weight=0.5)"
        );

        // R1-A2-2 + A2-O3-4: `+BENDABLE` prop contact (`CollisionObjectKind::BendableProp`) routes
        // through `apply_scrape_impact_64zone` (`0x0052bb8a -> 0x0052be51`). Under NGP 7.5
        // (`NGP!0x1004e3d0`, `0x10050480`, `0x10058975`), `Metal_Barrier` `id=64` has zeroed `eHigh`,
        // falling through `RBR!0x0052bb88` (`eHigh <= 0`) to hard resting stiffness (`m*g / 0.03`),
        // whereas `Tree_Stump` (`id=120`, `eHigh > 0`) exercises the `+BENDABLE` spring branch.
        let surfaces = rbr_physics::SurfaceDatabase::load_from_vfs(&vfs).unwrap();
        assert_eq!(
            surfaces.material(64).restitution_high,
            0.0,
            "A2-O3-4: NGP 7.5 rev 779 zeroes Metal_Barrier (id=64) eHigh"
        );
        assert!(
            surfaces.material(120).restitution_high > 0.0,
            "A2-O3-4: Tree_Stump (id=120) must have positive eHigh for +BENDABLE spring test"
        );
        let mut bend_stage = rbr_physics::flat_test_stage_with_surfaces(17, surfaces);
        bend_stage.add_synthetic_prop_box(
            Vec3::new(-2.0, -3.5, -0.2),
            Vec3::new(2.0, -1.8, 2.0),
            120, // Tree_Stump (+BENDABLE, non-zeroed NGP eHigh > 0)
            rbr_physics::CollisionObjectKind::BendableProp,
        );
        let mut cfg_bend = sim_scrape.config.clone();
        cfg_bend.chassis_hull = sim_scrape.config.chassis_hull.clone();
        let mut sim_bend = VehicleSim::new(
            cfg_bend,
            TyreCompound::default_for(StageSurface::Gravel),
            &bend_stage,
            Vec3::new(0.0, 0.0, 0.1),
            Vec3::NEG_Y,
        );
        sim_bend.state.damage.damage_difficulty = 3;
        sim_bend.state.linear_vel_phys = Vec3::new(0.0, -18.0, 0.0);
        let mut bend_peak_imp = 0.0f32;
        for _ in 0..16 {
            sim_bend.step_fixed(&bend_stage, CarInputs::default(), 0.005);
            bend_peak_imp = bend_peak_imp.max(sim_bend.state.last_impact_impulse_ns);
        }
        let bend_any_deform = sim_bend.state.damage.deform_zones.iter().any(|&v| v > 0.0);
        assert!(
            bend_any_deform
                || sim_bend.state.damage.windshield_damage > 0.0
                || sim_bend.state.damage.radiator_damage > 0.0,
            "R1-A2-2: BendableProp Tree_Stump contact must inflict scrape damage via 0.08*|F_bend|"
        );
        assert!(
            bend_peak_imp > 0.0,
            "A2-O3-2: BendableProp scrape signal must propagate non-zero last_impact_impulse_ns"
        );
    }
}

#[test]
fn a2_o3_1_to_6_physics_parity_invariants() {
    // A2-O3-5 & A2-O3-6: Wheel spin inertia = 1.0 (`RBR!0x0050562f`) & ShiftLatency_NGP default 0.05s / exact torque cut.
    let empty_doc = LspDocument::parse_str("").expect("empty lsp");
    let omitted_cfg = CarPhysicsConfig::from_documents(
        "synthetic".to_string(),
        StageSurface::Gravel,
        &empty_doc,
        &empty_doc,
        None,
        None,
    )
    .expect("synthetic car config");
    assert!(
        (omitted_cfg.drive.shift_latency_s - 0.05).abs() < 1e-6,
        "A2-O3-6: omitted ShiftLatency_NGP must default to NGP 0.05 s, got {}",
        omitted_cfg.drive.shift_latency_s
    );
    for (i, w) in omitted_cfg.wheels.iter().enumerate() {
        assert!(
            (w.spin_inertia - 1.0).abs() < 1e-6,
            "A2-O3-5: wheel {i} spin_inertia must be 1.0, got {}",
            w.spin_inertia
        );
    }
    let root = game_root();
    if root.is_dir() {
        let vfs = RbrVfs::new(root);
        let packs = list_physics_packs(root);
        if let Some(p) = packs.iter().find(|p| p.name == "VW Polo GTI R5")
            && let Ok(polo) = CarPhysicsConfig::load(&vfs, &p.name, &p.source, StageSurface::Gravel)
        {
            for (i, w) in polo.wheels.iter().enumerate() {
                assert!(
                    (w.spin_inertia - 1.0).abs() < 1e-6,
                    "A2-O3-5: VW Polo GTI R5 wheel {i} spin_inertia must be 1.0 (not 3.13), got {}",
                    w.spin_inertia
                );
            }
            assert!(
                (polo.drive.shift_latency_s - 0.110).abs() < 1e-4,
                "A2-O3-6: VW Polo GTI R5 ShiftLatency_NGP must be 0.110 s, got {}",
                polo.drive.shift_latency_s
            );
            let mut pt = PowertrainState::new(&polo);
            pt.request_shift(3);
            assert!(
                (pt.torque_cut_timer_s - 0.110).abs() < 1e-4,
                "A2-O3-6: request_shift must arm torque_cut_timer_s = ShiftLatency_NGP (0.110 s), got {}",
                pt.torque_cut_timer_s
            );
        }
    }
    // Omitted ShiftLatency_NGP defaults to NGP's 0.05 s (`NGP!0x1005d13d`).
    let mut pt_def = PowertrainState::new(&omitted_cfg);
    pt_def.request_shift(3);
    assert!((pt_def.torque_cut_timer_s - 0.05).abs() < 1e-6);

    // A2-O3-3: 720 Hz scrape cadence accumulator yields 720 ticks across 300 steps of 1/300 s.
    let mut dmg = VehicleDamageState::default();
    let mut total_ticks = 0u32;
    for _ in 0..300 {
        let t = dmg.scrape_tick_accum + FIXED_DT * 720.0;
        let n = (t.floor() as u32).min(32);
        dmg.scrape_tick_accum = (t - n as f32).clamp(0.0, 1.0);
        total_ticks += n;
    }
    assert_eq!(
        total_ticks, 720,
        "A2-O3-3: 1.0 s at 300 Hz must execute exactly 720 scrape ticks"
    );
}

#[test]
fn a2_o4_1_3_5_6_shift_latency_cancel_and_vcu_omega_signed_speed() {
    use rbr_physics::car_config::{ActiveDiffMap, DiffType};
    use rbr_physics::drivetrain::{
        PowertrainState, PowertrainStepInput, VehicleDamageState, step_powertrain,
    };

    // A2-O4-1: ShiftLatency_NGP > 0.0 preserved unclamped (`0.002` and `1.5`), <= 0 falls back to `0.05`.
    let empty_doc = LspDocument::parse_str("").expect("empty lsp");
    let mk_cfg = |lat: &str, name: &str| {
        let doc = LspDocument::parse_str(&format!(
            "((\"PhysicsEngine\" DefManager (\n\
               (\"Car\" (\"CAR_ROOT\"\n\
                 Drive (\"Drive\"\n\
                   ShiftLatency_NGP {lat}\n\
                 )\n\
               ))\n\
             )))"
        ))
        .expect("parse lsp");
        CarPhysicsConfig::from_documents(
            name.to_string(),
            StageSurface::Gravel,
            &doc,
            &empty_doc,
            None,
            None,
        )
        .expect("cfg")
    };
    let cfg_lo = mk_cfg("0.002", "lat_lo");
    let cfg_hi = mk_cfg("1.5", "lat_hi");
    let cfg_zero = mk_cfg("0.0", "lat_zero");
    assert!((cfg_lo.drive.shift_latency_s - 0.002).abs() < 1e-6, "got {}", cfg_lo.drive.shift_latency_s);
    assert!((cfg_hi.drive.shift_latency_s - 1.5).abs() < 1e-6, "got {}", cfg_hi.drive.shift_latency_s);
    assert!((cfg_zero.drive.shift_latency_s - 0.05).abs() < 1e-6, "got {}", cfg_zero.drive.shift_latency_s);

    // A2-O4-3: Mid-shift cancellation back to `current_gear` while disengaged (`!gear_engaged && !gear_popped_out`)
    // MUST still arm `torque_cut_timer_s = shift_latency_s` (`RBR!0x00537a80..0x00537b5f`).
    let mut pt = PowertrainState::new(&cfg_hi);
    pt.current_gear = 2;
    pt.target_gear = 3;
    pt.gear_engaged = false;
    pt.gear_popped_out = false;
    pt.torque_cut_timer_s = 0.0;
    pt.request_shift(2);
    assert!(
        (pt.torque_cut_timer_s - 1.5).abs() < 1e-5,
        "A2-O4-3: cancelling disengaged shift back to current_gear must arm torque_cut_timer_s = 1.5 s, got {}",
        pt.torque_cut_timer_s
    );
    // R1-A2-1: cancelling an in-flight shift BEFORE disengagement (`gear_engaged == true`,
    // `target_gear != current_gear`) MUST ALSO arm `torque_cut_timer_s = shift_latency_s` (not zero it!).
    pt.current_gear = 4;
    pt.target_gear = 3;
    pt.gear_engaged = true;
    pt.gear_popped_out = false;
    pt.torque_cut_timer_s = 0.0;
    pt.request_shift(4);
    assert!(
        (pt.torque_cut_timer_s - 1.5).abs() < 1e-5,
        "R1-A2-1: cancelling engaged in-flight shift back to current_gear must arm torque_cut_timer_s = 1.5 s, got {}",
        pt.torque_cut_timer_s
    );

    // A2-O4-6: `ActiveDiffMap::evaluate` uses signed speed (NO `.abs()`): negative speed clamps to `speed_lock[0]`.
    let map = ActiveDiffMap {
        lock_min: 0.0,
        lock_max: 1.0,
        throttle_lock: [0.0; 11],
        brake_lock: [0.0; 11],
        speed_knots_mps: [0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0, 18.0, 20.0],
        speed_lock: [0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0],
    };
    assert!(
        map.evaluate(0.0, 0.0, -12.0).abs() < 1e-6,
        "A2-O4-6: negative reverse speed -12 m/s must clamp to speed_lock[0] (0.0), got {}",
        map.evaluate(0.0, 0.0, -12.0)
    );
    assert!((map.evaluate(0.0, 0.0, 12.0) - 0.6).abs() < 1e-5);

    // A2-O4-5: VCU active diffs in `step_powertrain` use `omega_driven * 0.3`, NOT chassis `car_speed_mps`!
    let mut cfg = CarPhysicsConfig::from_documents(
        "vcu_test".to_string(),
        StageSurface::Gravel,
        &empty_doc,
        &empty_doc,
        None,
        None,
    )
    .expect("vcu cfg");
    cfg.drive.front_diff.kind = DiffType::Active;
    cfg.drive.front_diff.preload_torque = 1000.0;
    cfg.drive.front_diff.active_map = map;
    cfg.drive.center_diff.kind = DiffType::Open;
    cfg.drive.rear_diff.kind = DiffType::Open;
    let mut dmg_spin = VehicleDamageState::default();
    let mut pt_spin = PowertrainState::new(&cfg);
    pt_spin.current_gear = 1; // Neutral so engine torque = 0, isolating front active diff lock!
    pt_spin.target_gear = 1;
    let out_spin = step_powertrain(
        &cfg,
        &mut pt_spin,
        &mut dmg_spin,
        PowertrainStepInput {
            wheel_omega: [72.0, 68.0, 70.0, 70.0], // omega_driven = 70 -> vcu_speed = 21 m/s -> full 1000 Nm lock
            car_speed_mps: 0.0,                    // chassis stationary!
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    let mut dmg_lockup = VehicleDamageState::default();
    let mut pt_lockup = PowertrainState::new(&cfg);
    pt_lockup.current_gear = 1;
    pt_lockup.target_gear = 1;
    let out_lockup = step_powertrain(
        &cfg,
        &mut pt_lockup,
        &mut dmg_lockup,
        PowertrainStepInput {
            wheel_omega: [2.0, -2.0, 0.0, 0.0], // same 4 rad/s front slip, but omega_driven = 0 -> vcu_speed = 0 -> 0 Nm lock!
            car_speed_mps: 30.0,                // chassis at 30 m/s!
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    let diff_spin = (out_spin.wheel_drive_torque[1] - out_spin.wheel_drive_torque[0]).abs();
    let diff_lockup = (out_lockup.wheel_drive_torque[1] - out_lockup.wheel_drive_torque[0]).abs();
    assert!(
        diff_spin > 500.0 && diff_lockup < 50.0,
        "A2-O4-5: VCU active diff must follow omega_driven*0.3 (spin={diff_spin:.1} Nm vs lockup={diff_lockup:.1} Nm)"
    );

    // R1-A2-2 (`NGP!0x100462ec..0x1004636d`, `RBR!0x00537b78..0x00537b95`):
    // AWD `vcu_speed_mps` uses symmetric `0.5 * (omega_front + omega_rear) * 0.3` regardless of
    // asymmetric `center_torque_split_rear` (`TorqueSplit_NGP = 60%`)!
    let mut cfg_split50 = cfg.clone();
    cfg_split50.drive.drivetrain = rbr_physics::DrivetrainType::Awd;
    cfg_split50.drive.center_torque_split_rear = 0.50;
    let mut cfg_split60 = cfg_split50.clone();
    cfg_split60.drive.center_torque_split_rear = 0.60;
    let mut d50 = VehicleDamageState::default();
    let mut p50 = PowertrainState::new(&cfg_split50);
    p50.current_gear = 1;
    p50.target_gear = 1;
    let o50 = step_powertrain(
        &cfg_split50,
        &mut p50,
        &mut d50,
        PowertrainStepInput {
            // Front avg = 100 rad/s, rear avg = 20 rad/s -> symmetric avg = 60 -> vcu = 18.0 m/s
            // (vs 60%-rear weighted 52 -> 15.6 m/s!).
            wheel_omega: [102.0, 98.0, 20.0, 20.0],
            car_speed_mps: 0.0,
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    let mut d60 = VehicleDamageState::default();
    let mut p60 = PowertrainState::new(&cfg_split60);
    p60.current_gear = 1;
    p60.target_gear = 1;
    let o60 = step_powertrain(
        &cfg_split60,
        &mut p60,
        &mut d60,
        PowertrainStepInput {
            wheel_omega: [102.0, 98.0, 20.0, 20.0],
            car_speed_mps: 0.0,
            dt: FIXED_DT,
            ..PowertrainStepInput::default()
        },
    );
    let lock_50 = (o50.wheel_drive_torque[1] - o50.wheel_drive_torque[0]).abs();
    let lock_60 = (o60.wheel_drive_torque[1] - o60.wheel_drive_torque[0]).abs();
    assert!(
        (lock_50 - lock_60).abs() < 1e-3 && lock_50 > 800.0,
        "R1-A2-2: AWD VCU active diff lock must be invariant to TorqueSplit_NGP (50%={lock_50:.2} vs 60%={lock_60:.2})"
    );
}
