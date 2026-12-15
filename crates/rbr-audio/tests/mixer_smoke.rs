use std::fs;
use std::path::PathBuf;

use glam::{Quat, Vec3};
use rbr_audio::dsp::{BusDspChain, ProceduralRainSynth};
use rbr_audio::{
    AudioEngine, AudioVehicleParams, FmodBankSynth, ImpactAudioKind, load_audio_file,
};
use rbr_formats::fmod_studio::{FmodBusEffect, FmodDspEffectKind, FmodGuid, ResolvedFmodBank};
use rbr_gameplay::StageEvent;
use rbr_physics::{CarInputs, SurfaceType, VehicleState, WheelState};

fn rms(samples: &[f32]) -> f32 {
    if samples.is_empty() {
        return 0.0;
    }
    let sum_sq: f32 = samples.iter().map(|&s| s * s).sum();
    (sum_sq / samples.len() as f32).sqrt()
}

fn zero_crossing_rate_hz(mono: &[f32], sample_rate: f32) -> f32 {
    if mono.len() < 2 {
        return 0.0;
    }
    let crossings = mono
        .windows(2)
        .filter(|w| (w[0] >= 0.0 && w[1] < 0.0) || (w[0] < 0.0 && w[1] >= 0.0))
        .count();
    (crossings as f32 * 0.5) / (mono.len() as f32 / sample_rate)
}

fn make_vehicle(rpm: f32, speed_mps: f32, gear_idx: usize, boost_bar: f32) -> VehicleState {
    let wheel_omega = speed_mps / 0.31;
    VehicleState {
        cog_pos_phys: Vec3::ZERO,
        car_origin_phys: Vec3::ZERO,
        orientation_phys: Quat::IDENTITY,
        linear_vel_phys: Vec3::new(0.0, -speed_mps, 0.0),
        angular_vel_phys: Vec3::ZERO,
        forward_speed_mps: speed_mps,
        speed_kmh: speed_mps * 3.6,
        engine_rpm: rpm,
        engine_torque_nm: 320.0,
        turbo_spool: (boost_bar / 2.2).clamp(0.0, 1.0),
        boost_bar,
        gear_idx,
        shift_cooldown_s: 0.0,
        sim_time_s: 1.0,
        wheels: std::array::from_fn(|_| WheelState {
            grounded: true,
            angular_velocity: wheel_omega,
            slip_ratio: 0.25,
            slip_angle: 0.15,
            ..WheelState::default()
        }),
        ..VehicleState::default()
    }
}

#[test]
fn mixes_real_fmod_bank_stock_eng_wav_and_ogg_codriver_audio_headlessly() {
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("out/rbr_game");
    if !game_root.is_dir() {
        eprintln!("skipping real audio corpus test: out/rbr_game missing");
        return;
    }

    // 1. Verify direct WAV & OGG decoding on real RSF assets.
    let go_wav = load_audio_file(&game_root.join("Audio/Game/Go.wav")).expect("decode Go.wav");
    assert!(go_wav.sample_rate >= 8_000 && go_wav.samples.len() > 1000);
    assert!(rms(&go_wav.samples) > 0.005);

    let ogg_path = game_root.join("Plugins/PaceNote/sounds/english/male/steve/four_right.ogg");
    let ogg_clip = load_audio_file(&ogg_path).expect("decode four_right.ogg");
    assert!(ogg_clip.sample_rate >= 8_000 && ogg_clip.samples.len() > 1500);
    assert!(rms(&ogg_clip.samples) > 0.005);

    // 2. Verify a car WITH a custom RSF FMOD bank (`Citroen C2 GT S1600`) plays its native FMOD `.bank`!
    let mut fmod_engine = AudioEngine::new(&game_root, "Citroen C2 GT S1600", true);
    assert!(
        fmod_engine
            .engine_bank_label
            .eq_ignore_ascii_case("FMOD:Citroen_C2_S1600.bank"),
        "expected native FMOD:Citroen_C2_S1600.bank, got {}",
        fmod_engine.engine_bank_label
    );
    assert!(fmod_engine.fmod_bank.is_some());

    let v = make_vehicle(5600.0, 24.0, 4, 0.0);
    let inputs = CarInputs {
        throttle: 0.9,
        ..CarInputs::default()
    };

    fmod_engine.update_vehicle(&v, &inputs, SurfaceType::Gravel, false);
    fmod_engine.handle_stage_events(&[
        StageEvent::CountdownBeep(0),
        StageEvent::GearChanged {
            old_gear: 3,
            new_gear: 4,
        },
        StageEvent::TurboBlowOff { intensity: 0.8 },
        StageEvent::ExhaustBackfire { intensity: 0.95 },
        StageEvent::PaceNoteAudio {
            label: "RIGHT 4".to_string(),
            clips: vec![ogg_path],
        },
    ]);

    let mixed = fmod_engine.mix_offline(4800); // 100 ms stereo at 48 kHz
    assert_eq!(mixed.len(), 9600);
    assert!(mixed.iter().all(|s| s.is_finite() && s.abs() <= 1.0));
    let energy = rms(&mixed);
    assert!(
        energy > 0.02,
        "expected audible non-silent FMOD mixed PCM energy (>0.02), got {energy}"
    );

    // 3. Verify a car WITHOUT a custom FMOD bank (`Citroen Xsara WRC 2006`) cleanly falls back to stock `.eng`!
    let mut fallback_engine = AudioEngine::new(&game_root, "Citroen Xsara WRC 2006", true);
    assert_eq!(fallback_engine.engine_bank_label, "Saxo.eng");
    assert!(fallback_engine.fmod_bank.is_none());
    fallback_engine.update_vehicle(&v, &inputs, SurfaceType::Tarmac, false);
    let fb_mixed = fallback_engine.mix_offline(4800);
    assert!(fb_mixed.iter().all(|s| s.is_finite() && s.abs() <= 1.0));
    assert!(rms(&fb_mixed) > 0.02);
}

#[test]
fn fmod_bank_responds_to_rpm_throttle_view_and_3d_distance() {
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("out/rbr_game");
    if !game_root.is_dir() {
        eprintln!("skipping real audio corpus test: out/rbr_game missing");
        return;
    }

    let mut engine = AudioEngine::new(&game_root, "Citroen C2 GT S1600", true);
    assert_eq!(engine.engine_bank_label, "FMOD:Citroen_C2_S1600.bank");

    let wot = CarInputs {
        throttle: 1.0,
        ..CarInputs::default()
    };
    let coast = CarInputs {
        throttle: 0.0,
        ..CarInputs::default()
    };

    // A. RPM pitch tracking & layer crossfade (interior view: 1800 RPM vs 7800 RPM WOT).
    let v_low = make_vehicle(1800.0, 0.0, 2, 0.0);
    engine.update_vehicle(&v_low, &wot, SurfaceType::Tarmac, true);
    let _ = engine.mix_offline(9600); // settle 200 ms
    let pcm_low: Vec<f32> = engine.mix_offline(24_000).into_iter().step_by(2).collect();

    let v_high = make_vehicle(7800.0, 0.0, 2, 0.0);
    engine.update_vehicle(&v_high, &wot, SurfaceType::Tarmac, true);
    let _ = engine.mix_offline(9600);
    let pcm_high: Vec<f32> = engine.mix_offline(24_000).into_iter().step_by(2).collect();

    let zcr_low = zero_crossing_rate_hz(&pcm_low, 48_000.0);
    let zcr_high = zero_crossing_rate_hz(&pcm_high, 48_000.0);
    let rms_low = rms(&pcm_low);
    let rms_high = rms(&pcm_high);
    eprintln!(
        "  [Citroen C2 S1600 int RPM]: 1800 RPM rms={rms_low:.4} zcr={zcr_low:.1}Hz | 7800 RPM rms={rms_high:.4} zcr={zcr_high:.1}Hz"
    );
    assert!(rms_low > 0.003 && rms_high > 0.02);
    assert!(
        zcr_high > zcr_low * 1.4,
        "expected 7800 RPM spectral frequency ({zcr_high:.1} Hz) >> 1800 RPM ({zcr_low:.1} Hz)"
    );

    // B. Throttle modulation (5500 RPM off-throttle vs full-throttle over 1.0 s to average
    //    local dyno-recording envelope variations across the 20 s FMOD loop).
    let v_mid = make_vehicle(5500.0, 0.0, 3, 0.0);
    engine.update_vehicle(&v_mid, &coast, SurfaceType::Tarmac, true);
    let _ = engine.mix_offline(9600);
    let pcm_coast: Vec<f32> = engine.mix_offline(48_000).into_iter().step_by(2).collect();

    engine.update_vehicle(&v_mid, &wot, SurfaceType::Tarmac, true);
    let _ = engine.mix_offline(9600);
    let pcm_wot: Vec<f32> = engine.mix_offline(48_000).into_iter().step_by(2).collect();

    let rms_coast = rms(&pcm_coast);
    let rms_wot = rms(&pcm_wot);
    eprintln!(
        "  [Citroen C2 S1600 int throttle @ 5500 RPM]: coast rms={rms_coast:.4} | WOT rms={rms_wot:.4}"
    );
    assert!(rms_coast > 0.01 && rms_wot > 0.02);
    assert!(
        (rms_wot - rms_coast).abs() > 0.015,
        "expected audible throttle load modulation between coast ({rms_coast:.4}) and WOT ({rms_wot:.4})"
    );

    // C. Exterior 3D Distance attenuation (4.5 m chase cam vs 800 m far away).
    engine.update_vehicle_with_camera(&v_mid, &wot, SurfaceType::Tarmac, false, 4.5, 165.0);
    let _ = engine.mix_offline(9600);
    let pcm_near: Vec<f32> = engine.mix_offline(14_400).into_iter().step_by(2).collect();

    engine.update_vehicle_with_camera(&v_mid, &wot, SurfaceType::Tarmac, false, 800.0, 165.0);
    let _ = engine.mix_offline(9600);
    let pcm_far: Vec<f32> = engine.mix_offline(14_400).into_iter().step_by(2).collect();

    let rms_near = rms(&pcm_near);
    let rms_far = rms(&pcm_far);
    eprintln!(
        "  [Citroen C2 S1600 ext Distance]: 4.5m rms={rms_near:.4} | 800m rms={rms_far:.4}"
    );
    assert!(
        rms_near > rms_far * 2.5,
        "expected strong 3D distance attenuation: near={rms_near:.4}, far={rms_far:.4}"
    );
}

#[test]
fn engine_loops_have_no_seam_pop_discontinuities() {
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("out/rbr_game");
    if !game_root.is_dir() {
        eprintln!("skipping real audio corpus test: out/rbr_game missing");
        return;
    }

    // Cover BOTH stock `.eng` banks (Fiat 124, Citroen Xsara) AND native RSF FMOD `.bank`s
    // (Citroen C2 S1600, Skoda Fabia R5, Subaru Impreza S9, Audi Sport quattro S1)!
    for (car, rpm, throttle, interior) in [
        ("Fiat 124 Abarth Rally RGT (b)", 1100.0f32, 0.0f32, false),
        ("Fiat 124 Abarth Rally RGT (b)", 3500.0, 0.9, false),
        ("Citroen Xsara WRC 2006", 1200.0, 0.0, false),
        ("Citroen C2 GT S1600", 1200.0, 0.0, true),
        ("Citroen C2 GT S1600", 6500.0, 0.9, false),
        ("Skoda Fabia R5", 4500.0, 0.85, true),
        ("Subaru Impreza GDA WRC2003 (S9) 2006", 5000.0, 0.8, false),
        ("Audi Sport quattro GrpB", 6000.0, 0.95, true),
    ] {
        let mut engine = AudioEngine::new(&game_root, car, true);
        let v = make_vehicle(rpm, 0.0, 2, 0.8);
        let inputs = CarInputs {
            throttle,
            ..CarInputs::default()
        };
        engine.update_vehicle(&v, &inputs, SurfaceType::Tarmac, interior);

        // Warm up 150 ms so smooth_rpm & voice envelopes settle, then mix 2.5 s (multiple full loop wraps).
        let _ = engine.mix_offline(7200);
        let stereo = engine.mix_offline(48_000 * 5 / 2);
        let mono: Vec<f32> = stereo.iter().step_by(2).copied().collect();

        let mut diffs: Vec<(f32, usize)> = mono
            .windows(2)
            .enumerate()
            .map(|(i, w)| ((w[1] - w[0]).abs(), i))
            .collect();
        let (max_diff, max_idx) = diffs
            .iter()
            .copied()
            .max_by(|a, b| a.0.total_cmp(&b.0))
            .unwrap();
        diffs.sort_by(|a, b| a.0.total_cmp(&b.0));
        let p999 = diffs[(diffs.len() * 999) / 1000].0;
        let spike_ratio = max_diff / p999.max(1e-4);

        eprintln!(
            "  [{car} ({}) int={interior} @ {rpm:.0} RPM]: rms={:.4} max_diff={max_diff:.4} at t={:.3}s, p99.9={p999:.4}, ratio={spike_ratio:.2}x",
            engine.engine_bank_label,
            rms(&mono),
            max_idx as f32 / 48_000.0,
        );
        // `A3a-O3-7` (`RBR!0x004ab070`) correctly silences stock `wind.wav` in live exterior views,
        // leaving `Saxo.eng` exterior chase idle at its authentic ~0.0019 RMS.
        assert!(
            rms(&mono) > 0.001,
            "unexpectedly silent audio for {} ({}) @ {rpm} RPM",
            car,
            engine.engine_bank_label
        );
        // Full-scale unity FMOD output (`A3-O4-2`: removed spurious `0.62 * 0.62` -8.3 dB double
        // attenuation) raises normal 5000 RPM exhaust note slew proportionally; `spike_ratio < 3.8`
        // + `max_diff < 0.65` still discriminates real loop seam pops cleanly.
        assert!(
            spike_ratio < 3.8 && max_diff < 0.65,
            "detected seam pop in {} ({}) @ {rpm} RPM: max_diff={max_diff:.4} at t={:.3}s (p99.9={p999:.4}, ratio={spike_ratio:.2}x)",
            car,
            engine.engine_bank_label,
            max_idx as f32 / 48_000.0,
        );
    }
}

#[test]
fn all_57_rsf_fmod_banks_load_and_synthesize_clean_audio() {
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("out/rbr_game");
    let fmod_dir = game_root.join("AudioFMOD");
    if !fmod_dir.is_dir() {
        eprintln!("skipping 57-bank synthesis sweep: out/rbr_game/AudioFMOD missing");
        return;
    }

    let mut bank_paths: Vec<PathBuf> = fs::read_dir(&fmod_dir)
        .unwrap()
        .flatten()
        .map(|e| e.path())
        .filter(|p| {
            let name = p
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            name.ends_with(".bank") && !name.ends_with(".strings.bank") && !name.starts_with("master")
        })
        .collect();
    bank_paths.sort();
    assert_eq!(bank_paths.len(), 57, "expected all 57 RSF AudioFMOD banks");

    let mut loaded_count = 0usize;
    let mut audible_int = 0usize;
    let mut audible_ext = 0usize;

    for bank_path in &bank_paths {
        let bank_name = bank_path.file_name().unwrap().to_string_lossy().to_string();
        let stem = &bank_name[..bank_name.len() - 5];
        let strings_path = fmod_dir.join(format!("{stem}.strings.bank"));
        let resolved = ResolvedFmodBank {
            bank_name: bank_name.clone(),
            bank_path: bank_path.clone(),
            strings_path: strings_path.is_file().then_some(strings_path),
            master_volume: 1.0,
        };

        let (mut synth, summary, _oneshots) = FmodBankSynth::load(&game_root, &resolved)
            .unwrap_or_else(|| panic!("FmodBankSynth::load failed for {bank_name}"));
        assert!(summary.total_samples > 0);
        loaded_count += 1;

        for interior in [true, false] {
            let params = AudioVehicleParams {
                engine_rpm: 4800.0,
                throttle: 0.9,
                speed_mps: 25.0,
                boost_norm: 0.65,
                wheel_speed_kmh: 90.0,
                gear_idx: 4,
                camera_distance_m: if interior { 0.5 } else { 4.5 },
                camera_cone_deg: if interior { 0.0 } else { 165.0 },
                interior_view: interior,
                ..AudioVehicleParams::default()
            };
            // Warm up 60 ms, then synthesize 100 ms at 48 kHz.
            for _ in 0..2880 {
                let s = synth.next_sample(&params, 48_000.0);
                assert!(s.is_finite(), "non-finite sample in {bank_name}");
            }
            let mut out = Vec::with_capacity(4800);
            for _ in 0..4800 {
                let s = synth.next_sample(&params, 48_000.0);
                assert!(s.is_finite(), "non-finite sample in {bank_name}");
                out.push(s);
            }
            let e = rms(&out);
            assert!(
                e > 0.004,
                "silent FMOD synthesis for {bank_name} (interior={interior}): rms={e:.5}"
            );
            if interior {
                audible_int += 1;
            } else {
                audible_ext += 1;
            }
        }
    }

    assert_eq!(loaded_count, 57);
    assert_eq!(audible_int, 57);
    assert_eq!(audible_ext, 57);
    eprintln!("  [57/57 RSF AudioFMOD banks]: 100% loaded and synthesized finite audible audio in both interior and exterior views!");
}

#[test]
fn p3p3_spatial_sfx_rain_wipers_wheel_event_and_befx_dsp() {
    // 1. Unit-test BusDspChain with ThreeEq, Lowpass, Compressor, and SfxReverb.
    let effects = vec![
        FmodBusEffect {
            guid: FmodGuid([1; 16]),
            dsp_type: 28,
            kind: FmodDspEffectKind::ThreeEq {
                low_gain_db: -6.0,
                mid_gain_db: 0.0,
                high_gain_db: -9.0,
                low_crossover_hz: 400.0,
                high_crossover_hz: 3500.0,
                slope: rbr_formats::fmod_studio::ThreeEqSlope::Slope12Db,
            },
            bypassed: false,
            param_curves: Vec::new(),
        },
        FmodBusEffect {
            guid: FmodGuid([2; 16]),
            dsp_type: 20,
            kind: FmodDspEffectKind::LowpassSimple { cutoff_hz: 1800.0 },
            bypassed: false,
            param_curves: Vec::new(),
        },
        FmodBusEffect {
            guid: FmodGuid([3; 16]),
            dsp_type: 18,
            kind: FmodDspEffectKind::Compressor {
                threshold_db: -12.0,
                ratio: 4.0,
                attack_ms: 10.0,
                release_ms: 80.0,
                gain_makeup_db: 2.0,
                linked: true,
            },
            bypassed: false,
            param_curves: Vec::new(),
        },
        FmodBusEffect {
            guid: FmodGuid([4; 16]),
            dsp_type: 19,
            kind: FmodDspEffectKind::SfxReverb {
                decay_ms: 650.0,
                early_delay_ms: 15.0,
                late_delay_ms: 25.0,
                hf_ref_hz: 3200.0,
                hf_decay_pct: 50.0,
                diffusion_pct: 60.0,
                density_pct: 80.0,
                low_shelf_freq_hz: 200.0,
                low_shelf_gain_db: 0.0,
                high_cut_hz: 2500.0,
                early_late_mix_pct: 50.0,
                wet_db: -14.0,
                dry_db: 0.0,
            },
            bypassed: false,
            param_curves: Vec::new(),
        },
    ];
    let mut chain = BusDspChain::from_effects(&effects);
    assert!(chain.stage_count() >= 4, "expected >=4 active DSP stages");
    let mut dry_sig = Vec::with_capacity(4800);
    let mut wet_sig = Vec::with_capacity(4800);
    for i in 0..4800 {
        let t = i as f32 / 48_000.0;
        let x = 0.55 * (t * 220.0 * std::f32::consts::TAU).sin()
            + 0.35 * (t * 6200.0 * std::f32::consts::TAU).sin();
        dry_sig.push(x);
        let y = chain.process(x, 48_000.0);
        assert!(y.is_finite(), "BusDspChain emitted non-finite sample");
        wet_sig.push(y);
    }
    let dry_zcr = zero_crossing_rate_hz(&dry_sig, 48_000.0);
    let wet_zcr = zero_crossing_rate_hz(&wet_sig, 48_000.0);
    assert!(
        wet_zcr < dry_zcr * 0.75,
        "lowpass + 3-band EQ DSP chain should attenuate 6.2 kHz component: dry_zcr={dry_zcr:.1} wet_zcr={wet_zcr:.1}"
    );

    // 2. Procedural rain synthesizer (`RBR!0x004d17e0` / `0x004b7b90`):
    // silent at 0, audible at 0.9, and cabin-muffled (300 Hz LP) in interior view.
    let mut rain_dry = ProceduralRainSynth::default();
    let dry_rain_samples: Vec<f32> = (0..4800)
        .map(|_| rain_dry.next_sample(0.0, false, 48_000.0))
        .collect();
    assert!(rms(&dry_rain_samples) < 1e-6);

    let mut rain_ext = ProceduralRainSynth::default();
    let mut rain_int = ProceduralRainSynth::default();
    let ext_samples: Vec<f32> = (0..24_000)
        .map(|_| rain_ext.next_sample(0.9, false, 48_000.0))
        .collect();
    let int_samples: Vec<f32> = (0..24_000)
        .map(|_| rain_int.next_sample(0.9, true, 48_000.0))
        .collect();
    assert!(rms(&ext_samples) > 0.005, "exterior rain too quiet: {}", rms(&ext_samples));
    assert!(rms(&int_samples) > 0.003, "interior rain too quiet: {}", rms(&int_samples));
    let ext_zcr = zero_crossing_rate_hz(&ext_samples, 48_000.0);
    let int_zcr = zero_crossing_rate_hz(&int_samples, 48_000.0);
    // Retail `RBR!0x004d1a34..0x004d1b45` (`E30Rain::Vf08`): BOTH interior (`gain = 1.0`) and
    // exterior (`gain = 2.0`) run the 1st-order `300 Hz` LP (`0x004dde60`), keeping ZCR low.
    assert!(
        int_zcr < 1200.0 && ext_zcr < 1200.0,
        "both interior and exterior rain run retail 300 Hz 1st-order LP: ext={ext_zcr:.1}Hz int={int_zcr:.1}Hz"
    );
    assert!(
        rms(&ext_samples) > rms(&int_samples) * 1.5,
        "exterior rain gain (2.0) must exceed interior gain (1.0): ext={:.5} int={:.5}",
        rms(&ext_samples),
        rms(&int_samples)
    );

    // 3. Real RSF FMOD bank `event:/wheel` + `LIST[BEFX]` DSP chain + `audio.dat` spatial SFX.
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("out/rbr_game");
    if !game_root.join("audio.dat").is_file() {
        eprintln!("skipping live game asset audio checks: out/rbr_game/audio.dat missing");
        return;
    }

    // Verify FMOD bank loads `event:/wheel` & real BEFX DSP stages.
    let fmod_dir = game_root.join("AudioFMOD");
    let bank_path = fmod_dir.join("Citroen_C2_S1600.bank");
    if bank_path.is_file() {
        let strings_path = fmod_dir.join("Citroen_C2_S1600.strings.bank");
        let resolved = ResolvedFmodBank {
            bank_name: "Citroen_C2_S1600.bank".to_string(),
            bank_path,
            strings_path: strings_path.is_file().then_some(strings_path),
            master_volume: 1.0,
        };
        let (mut synth, _summary, _oneshots) =
            FmodBankSynth::load(&game_root, &resolved).expect("C2 S1600 bank loads");
        assert!(synth.has_wheel_event(), "expected event:/wheel in C2 S1600 bank");
        assert!(synth.dsp_stage_count() > 0, "expected real LIST[BEFX] DSP stages in C2 S1600 bank");

        // Compare spinning (100 km/h) vs locked (0 km/h) wheel_speed on C2 `event:/wheel`.
        let locked_params = AudioVehicleParams {
            engine_rpm: 1500.0,
            wheel_speed_kmh: 0.0,
            brake: 1.0,
            interior_view: false,
            camera_distance_m: 3.0,
            ..AudioVehicleParams::default()
        };
        let spin_params = AudioVehicleParams {
            wheel_speed_kmh: 100.0,
            ..locked_params
        };
        let mut locked_synth = synth.clone();
        let mut locked_buf = Vec::with_capacity(4800);
        for _ in 0..4800 {
            locked_buf.push(locked_synth.next_sample(&locked_params, 48_000.0));
        }
        let mut spin_buf = Vec::with_capacity(4800);
        for _ in 0..4800 {
            spin_buf.push(synth.next_sample(&spin_params, 48_000.0));
        }
        let wheel_diff_rms = {
            let mut s = 0.0f64;
            for (a, b) in locked_buf.iter().zip(spin_buf.iter()) {
                let d = f64::from(*b - *a);
                s += d * d;
            }
            (s / locked_buf.len() as f64).sqrt() as f32
        };
        assert!(
            spin_buf.iter().all(|s| s.is_finite())
                && rms(&spin_buf) > 0.002
                && wheel_diff_rms > 1e-4,
            "event:/wheel + BEFX synthesis must respond to wheel_speed (diff_rms={wheel_diff_rms:.5})"
        );
    }

    // Verify authored `brake` squeal modulation on a shipped bank that routes `brake` on `event:/wheel`.
    let brake_bank_path = fmod_dir.join("Fabia_R5.bank");
    if brake_bank_path.is_file() {
        let brake_strings = fmod_dir.join("Fabia_R5.strings.bank");
        let resolved = ResolvedFmodBank {
            bank_name: "Fabia_R5.bank".to_string(),
            bank_path: brake_bank_path,
            strings_path: brake_strings.is_file().then_some(brake_strings),
            master_volume: 1.0,
        };
        let (mut brake_synth, _, _) =
            FmodBankSynth::load(&game_root, &resolved).expect("Fabia R5 bank loads");
        let coast_params = AudioVehicleParams {
            engine_rpm: 1500.0,
            wheel_speed_kmh: 100.0,
            brake: 0.0,
            interior_view: false,
            camera_distance_m: 3.0,
            ..AudioVehicleParams::default()
        };
        let brake_params = AudioVehicleParams {
            brake: 1.0,
            ..coast_params
        };
        let mut coast_synth = brake_synth.clone();
        let mut diff_sq = 0.0f64;
        for _ in 0..4800 {
            let c = coast_synth.next_sample(&coast_params, 48_000.0);
            let b = brake_synth.next_sample(&brake_params, 48_000.0);
            assert!(c.is_finite() && b.is_finite());
            let d = f64::from(b - c);
            diff_sq += d * d;
        }
        let brake_diff_rms = (diff_sq / 4800.0).sqrt() as f32;
        assert!(
            brake_diff_rms > 1e-4,
            "Fabia_R5 event:/wheel must modulate audibly under braking (diff_rms={brake_diff_rms:.5})"
        );
    }

    // Verify stereo-panned one-shot SFX from `audio.dat`: impacts, wipers, splash, crowd cheer,
    // plus continuous rain, wind, gravel wheelhouse pings, water wading, and wall scrapes.
    let mut engine = AudioEngine::new(&game_root, "Citroen C2 GT S1600", true);
    let stopped = make_vehicle(0.0, 0.0, 0, 0.0);
    engine.update_vehicle(&stopped, &CarInputs::default(), SurfaceType::Tarmac, true);
    let _ = engine.mix_offline(9600);

    // Trigger hard wall impact panned right (+0.85) and verify stereo panning favors right channel.
    engine.trigger_impact(0.95, ImpactAudioKind::HardWall, 0.85);
    let stereo_r = engine.mix_offline(9600);
    let left_r: Vec<f32> = stereo_r.iter().step_by(2).copied().collect();
    let right_r: Vec<f32> = stereo_r.iter().skip(1).step_by(2).copied().collect();
    assert!(
        rms(&right_r) > rms(&left_r) * 1.4,
        "right-panned HardWall impact should favor R channel: L={:.4} R={:.4}",
        rms(&left_r),
        rms(&right_r)
    );

    // Exercise WoodFence, SoftBank, PanelDetach, Wiper strokes, WaterSplash, and CrowdCheer.
    for kind in [
        ImpactAudioKind::WoodFence,
        ImpactAudioKind::SoftBank,
        ImpactAudioKind::PanelDetach,
    ] {
        engine.trigger_impact(0.85, kind, -0.7);
        let buf = engine.mix_offline(4800);
        assert!(rms(&buf) > 0.002, "expected audible impact SFX for {kind:?}");
    }

    engine.trigger_wiper_stroke(true);
    engine.trigger_wiper_stroke(false);
    let wiper_buf = engine.mix_offline(12_000);
    assert!(rms(&wiper_buf) > 0.001, "expected audible wiper motor/swish SFX");

    engine.trigger_water_splash(0.9);
    let splash_buf = engine.mix_offline(12_000);
    assert!(rms(&splash_buf) > 0.002, "expected audible water splash SFX");

    // Reset stage one-shots so decaying water_splash doesn't mask the no-op crowd cheer test.
    engine.reset_stage_audio();
    engine.trigger_crowd_cheer(0.9);
    let crowd_buf = engine.mix_offline(12_000);
    assert_eq!(
        rms(&crowd_buf),
        0.0,
        "A3-O4-5: retail RBR has no discrete crowd-cheer stinger"
    );

    // Continuous environment + gravel debris + water wading + wall scrape.
    engine.set_environment_audio(0.9, 0.7, 0.6);
    let mut driving_gravel = make_vehicle(4500.0, 26.0, 3, 0.5);
    driving_gravel.water_depth_m = 0.25;
    driving_gravel.body_contact_count = 2;
    engine.update_vehicle(
        &driving_gravel,
        &CarInputs {
            throttle: 0.7,
            ..CarInputs::default()
        },
        SurfaceType::Gravel,
        false,
    );
    let env_buf = engine.mix_offline(24_000);
    assert!(
        env_buf.iter().all(|s| s.is_finite()) && rms(&env_buf) > 0.02,
        "combined weather + gravel debris + wading + scrape mix should be finite & audible (rms={:.4})",
        rms(&env_buf)
    );
    eprintln!(
        "  [P3P3 Audio]: DSP zcr {dry_zcr:.0}->{wet_zcr:.0}Hz | Rain zcr ext={ext_zcr:.0}Hz int={int_zcr:.0}Hz | R-pan L={:.4}/R={:.4} | Full mix rms={:.4}",
        rms(&left_r),
        rms(&right_r),
        rms(&env_buf)
    );
}

#[test]
fn p4p4_wall_reflections_doppler_service_park_music_and_ui_sfx() {
    use rbr_audio::{MusicMode, UiSfxKind};

    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../..")
        .join("out/rbr_game");
    if !game_root.is_dir() {
        return;
    }

    let mut engine = AudioEngine::new(&game_root, "Citroen C2 GT S1600", true);
    let car = make_vehicle(5200.0, 28.0, 4, 0.0);
    let inp = CarInputs {
        throttle: 0.85,
        ..CarInputs::default()
    };

    // 1. Stereo wall reflections (`RBR!0x004b1bc0` "Reflection L" / "Reflection R"):
    //    left wall proximity (`L=1.0, R=0.0`) produces distinct L-R stereo reflection difference!
    engine.set_spatial_acoustics(1.0, 0.0, 1.0);
    engine.update_vehicle(&car, &inp, SurfaceType::Tarmac, false);
    let _ = engine.mix_offline(9_600); // settle smoothing + fill 17ms/23ms delay line
    let refl_buf = engine.mix_offline(14_400);
    let lr_diff_rms = {
        let mut s = 0.0f64;
        let mut n = 0usize;
        for pair in refl_buf.as_chunks::<2>().0 {
            let d = f64::from(pair[0] - pair[1]);
            s += d * d;
            n += 1;
        }
        (s / n.max(1) as f64).sqrt() as f32
    };
    assert!(
        lr_diff_rms > 0.005,
        "left-side wall reflection must create audible stereo L-R difference, got {lr_diff_rms:.5}"
    );

    // 2. TV camera Doppler shift: approaching (`1.24x`) has measurably higher ZCR than receding (`0.80x`).
    engine.set_environment_audio(0.0, 0.0, 0.0);
    engine.set_spatial_acoustics(0.0, 0.0, 1.24);
    engine.update_vehicle(&car, &inp, SurfaceType::Tarmac, false);
    let _ = engine.mix_offline(9_600);
    let hi_pcm: Vec<f32> = engine.mix_offline(24_000).into_iter().step_by(2).collect();
    let zcr_hi = zero_crossing_rate_hz(&hi_pcm, 48_000.0);

    engine.set_spatial_acoustics(0.0, 0.0, 0.80);
    engine.update_vehicle(&car, &inp, SurfaceType::Tarmac, false);
    let _ = engine.mix_offline(9_600);
    let lo_pcm: Vec<f32> = engine.mix_offline(24_000).into_iter().step_by(2).collect();
    let zcr_lo = zero_crossing_rate_hz(&lo_pcm, 48_000.0);
    assert!(
        zcr_hi > zcr_lo * 1.05,
        "TV Doppler approaching (1.24x: {zcr_hi:.0} Hz) must pitch higher than receding (0.80x: {zcr_lo:.0} Hz)"
    );

    // 3. Vehicle pause silences engine while Service Park music (`Audio/Music/sp.ogg` in `audio.dat`)
    //    and retail UI navigation SFX (`Audio/Frontend/MenuNext.wav`) play cleanly!
    engine.set_vehicle_paused(true);
    engine.set_music_mode(MusicMode::Off);
    let _ = engine.mix_offline(9_600);
    let silent_pause = engine.mix_offline(4_800);
    assert!(
        rms(&silent_pause) < 0.002,
        "paused vehicle with music off must be silent, got rms={:.5}",
        rms(&silent_pause)
    );

    engine.set_music_mode(MusicMode::ServicePark);
    let _ = engine.mix_offline(96_000); // pass sp.ogg soft 2.0 s intro fade-in
    let sp_music = engine.mix_offline(24_000);
    assert!(
        rms(&sp_music) > 0.005 && sp_music.iter().all(|s| s.is_finite()),
        "Service Park music (`sp.ogg` from audio.dat) must be audible while paused, got rms={:.5}",
        rms(&sp_music)
    );

    engine.set_music_mode(MusicMode::Off);
    let _ = engine.mix_offline(9_600);
    engine.play_ui_sfx(UiSfxKind::Confirm);
    let ui_buf = engine.mix_offline(9_600);
    assert!(
        rms(&ui_buf) > 0.008 && ui_buf.iter().all(|s| s.is_finite()),
        "retail UI MenuNext.wav must play cleanly while paused, got rms={:.5}",
        rms(&ui_buf)
    );
}

#[test]
fn audit_b_a1_a2_a3_reflection_pause_gate_heli_smpl_loop_and_tap_crossfade() {
    use rbr_audio::mixer::{AmbientAudioClips, AudioVehicleParams, MixerState};
    use rbr_audio::{AudioClip, EngineSynth};
    use std::path::Path;
    use std::sync::Arc;

    // A-2: Full-clip RIFF `smpl` loop (`dwStart = 0, dwEnd = n - 1`, matching `heli_r`/`heli_g`)
    // with discontinuous endpoints (`+0.5` -> `-0.5`) must crossfade seamlessly without a seam pop.
    let n = 4096usize;
    let ramp: Vec<f32> = (0..n)
        .map(|i| 0.5 - (i as f32 / (n - 1) as f32))
        .collect();
    let heli_clip = Arc::new(AudioClip {
        sample_rate: 22_050,
        samples: ramp,
    });
    let ambient = AmbientAudioClips {
        heli_interior: Some(heli_clip),
        heli_interior_loop: Some((0, (n - 1) as u32)),
        ..AmbientAudioClips::default()
    };
    let mut mixer = MixerState::new(
        48_000.0,
        EngineSynth::load_for_car(Path::new("/nonexistent"), "dummy"),
        [None, None, None],
        [None, None, None],
    )
    .with_ambient_clips(ambient);
    mixer.prepare(48_000.0);
    mixer.params = AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        heli_level: 1.0,
        heli_use_cockpit_clip: true,
        wind_ambient: 0.0,
        master_volume: 1.0,
        ..AudioVehicleParams::default()
    };
    let mut buf = vec![0.0f32; 48_000 * 2]; // 1.0 s (~5+ wraps of 4096 @ 22.05 kHz)
    mixer.mix_interleaved(&mut buf, 2);
    // Measure max sample-to-sample step after initial 150 ms smoother ramp.
    let left: Vec<f32> = buf.iter().copied().step_by(2).collect();
    let max_step = left[7200..]
        .windows(2)
        .map(|w| (w[1] - w[0]).abs())
        .fold(0.0f32, f32::max);
    assert!(
        max_step < 0.02,
        "A-2: heli smpl(0, n-1) loop must crossfade seamlessly without pop (max_step={max_step:.4})"
    );
    assert!(
        rms(&left[7200..]) > 0.05,
        "A-2: heli loop must remain audible across wraps"
    );

    // A-1 & A-3: Long 190 m `.dls` wall reflection must silence quickly when `vehicle_paused = true`
    // (no 0.56 s bleed), and explicit `has_dls_refl_distances` + dual-tap crossfade must avoid
    // click spikes when switching reflection distance 150 m -> 1.6 m.
    let mut rm = MixerState::new(
        48_000.0,
        EngineSynth::load_for_car(Path::new("/nonexistent"), "dummy"),
        [None, None, None],
        [None, None, None],
    );
    rm.prepare(48_000.0);
    rm.params = AudioVehicleParams {
        engine_rpm: 5500.0,
        throttle: 0.9,
        speed_mps: 30.0,
        wall_reflection_l: 1.0,
        wall_reflection_r: 1.0,
        refl_dist_l_m: 190.0,
        refl_dist_r_m: 190.0,
        has_dls_refl_distances: true,
        wind_ambient: 0.0,
        master_volume: 1.0,
        ..AudioVehicleParams::default()
    };
    // Fill the full 559 ms delay line with loud engine audio.
    let mut warm = vec![0.0f32; 32_000 * 2];
    rm.mix_interleaved(&mut warm, 2);
    assert!(rms(&warm) > 0.05);

    // Pause vehicle: after 150 ms (>5x the 30 ms gate), the next 200 ms (still inside the 559 ms
    // delay line!) must be essentially silent instead of leaking buffered engine roar.
    rm.params.vehicle_paused = true;
    let mut gate_down = vec![0.0f32; 7_200 * 2];
    rm.mix_interleaved(&mut gate_down, 2);
    let mut paused_tail = vec![0.0f32; 9_600 * 2];
    rm.mix_interleaved(&mut paused_tail, 2);
    assert!(
        rms(&paused_tail) < 0.002,
        "A-1: paused vehicle with 190 m reflection must not bleed buffered audio (rms={:.5})",
        rms(&paused_tail)
    );

    // A-3: Unpause and jump reflection distance 190 m -> 5.78 m -> 1.6 m while checking output stays finite.
    rm.params.vehicle_paused = false;
    rm.params.refl_dist_l_m = 5.78;
    rm.params.refl_dist_r_m = 7.82;
    rm.params.has_dls_refl_distances = true;
    let mut xfade_buf = vec![0.0f32; 4_800 * 2];
    rm.mix_interleaved(&mut xfade_buf, 2);
    assert!(xfade_buf.iter().all(|s| s.is_finite()));
    rm.params.interior_view = true;
    rm.mix_interleaved(&mut xfade_buf, 2);
    assert!(xfade_buf.iter().all(|s| s.is_finite()));
}

#[test]
fn outer_r3_a3_o3_1_and_2_fmod_mutes_wind_all_views_and_environmental_reflections() {
    use rbr_audio::mixer::{AmbientAudioClips, AudioVehicleParams, MixerState};
    use rbr_audio::{AudioClip, EngineSynth};
    use std::path::PathBuf;
    use std::sync::Arc;

    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    let fmod_dir = game_root.join("AudioFMOD");
    let bank_path = fmod_dir.join("Citroen_C2_S1600.bank");
    if !bank_path.is_file() {
        return;
    }
    let strings_path = fmod_dir.join("Citroen_C2_S1600.strings.bank");
    let resolved = ResolvedFmodBank {
        bank_name: "Citroen_C2_S1600.bank".to_string(),
        bank_path,
        strings_path: strings_path.is_file().then_some(strings_path),
        master_volume: 1.0,
    };
    let (synth, _summary, _oneshots) =
        FmodBankSynth::load(&game_root, &resolved).expect("C2 S1600 bank loads");
    let engine_synth = EngineSynth::from_fmod_synth(synth);
    assert!(
        engine_synth.has_fmod_wind(),
        "expected Citroen_C2_S1600.bank to own FMOD event:/wind"
    );

    let wind_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: (0..4096)
            .map(|i| (i as f32 * 0.13).sin() * 0.8)
            .collect(),
    });
    let ambient = AmbientAudioClips {
        wind: Some(wind_clip),
        ..AmbientAudioClips::default()
    };
    let mut mixer = MixerState::new(
        48_000.0,
        engine_synth,
        [None, None, None],
        [None, None, None],
    )
    .with_ambient_clips(ambient);
    mixer.prepare(48_000.0);

    // `A3-O3-2` (`NGP.dll!0x100b32f6..0x100b3305`) + `A3a-O3-7` (`RBR!0x004ab097..0x004ab13a`):
    // whenever `event:/wind` is loaded (`56/57` banks), NGP mutes `CSoundMgr+0x10738` (`wind.wav`)
    // to `0.003f` (`-50.4 dB`) across ALL views (including live interior speed wind and exterior
    // replay weather wind). Zero `engine` gain so FMOD's own `event:/wind` doesn't mask stock `wind.wav`.
    mixer.mixer_gains.engine = 0.0;
    mixer.mixer_gains.effects = 1.0;
    for (interior_view, in_replay) in [(false, false), (true, false), (false, true)] {
        mixer.params = AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            speed_mps: 35.0,
            wind_ambient: 1.0,
            interior_view,
            in_replay,
            tv_cam_active: false,
            master_volume: 1.0,
            ..AudioVehicleParams::default()
        };
        let mut out = vec![0.0f32; 9_600 * 2];
        mixer.mix_interleaved(&mut out, 2);
        assert!(
            rms(&out[4_800..]) < 0.002,
            "A3-O3-2: FMOD event:/wind must mute stock wind.wav to 0.003 (-50.4 dB) (interior={interior_view}, replay={in_replay}, rms={:.5})",
            rms(&out[4_800..])
        );
    }

    // `A3-O3-1` (`NGP.dll!0x100b325e..0x100b329d`): whenever FMOD `event:/engine_int` is active,
    // NGP mutes `CSoundMgr+0x1073c` (`EnviormentalReflections`) to `0.003f` (`-50.4 dB`), muting
    // both delayed wall reflections and detached-door bleed relative to a dry baseline.
    let (synth_a, _, _) = FmodBankSynth::load(&game_root, &resolved).unwrap();
    let (synth_b, _, _) = FmodBankSynth::load(&game_root, &resolved).unwrap();
    let mut m_dry = MixerState::new(
        48_000.0,
        EngineSynth::from_fmod_synth(synth_a),
        [None, None, None],
        [None, None, None],
    );
    let mut m_wet = MixerState::new(
        48_000.0,
        EngineSynth::from_fmod_synth(synth_b),
        [None, None, None],
        [None, None, None],
    );
    m_dry.prepare(48_000.0);
    m_wet.prepare(48_000.0);
    let base_p = AudioVehicleParams {
        engine_rpm: 4800.0,
        engine_running: true,
        throttle: 0.85,
        speed_mps: 25.0,
        interior_view: true,
        master_volume: 1.0,
        ..AudioVehicleParams::default()
    };
    m_dry.params = base_p;
    m_wet.params = AudioVehicleParams {
        wall_reflection_l: 1.0,
        wall_reflection_r: 1.0,
        door_detached_l: true,
        door_detached_r: true,
        ..base_p
    };
    let mut buf_dry = vec![0.0f32; 8_192 * 2];
    let mut buf_wet = vec![0.0f32; 8_192 * 2];
    m_dry.mix_interleaved(&mut buf_dry, 2);
    m_wet.mix_interleaved(&mut buf_wet, 2);
    let diff_sq: f32 = buf_dry[4_096..]
        .iter()
        .zip(&buf_wet[4_096..])
        .map(|(a, b)| (a - b) * (a - b))
        .sum();
    let diff_rms = (diff_sq / (buf_dry.len() - 4_096) as f32).sqrt();
    assert!(
        diff_rms < 0.002,
        "A3-O3-1: FMOD active must mute EnviormentalReflections (wall + door bleed) to 0.003 (diff_rms={diff_rms:.5})"
    );
}
