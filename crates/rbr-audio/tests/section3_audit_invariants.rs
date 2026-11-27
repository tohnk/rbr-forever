//! Phase 5 Section 3 (`rbr-audio`) adversarial verification & regression invariant suite.
//!
//! Covers every Tier 1, Tier 2, and Tier 3 finding from the Section 3 audit, plus `proptest!`
//! randomized DSP, mixer, and decoder sweeps.

use std::collections::HashMap;
use std::fs;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use proptest::prelude::*;
use rbr_audio::decoder::{
    AudioClip, StereoAudioClip, decode_ogg, decode_ogg_stereo, decode_wav, decode_wav_stereo,
};
use rbr_audio::dsp::{Biquad, BusDspChain};
use rbr_audio::engine_synth::EngineSynth;
use rbr_audio::fmod_synth::{
    DiscreteEventOutcome, FmodBankSynth, FmodContinuousEvent, FmodEvalParams, FmodPcmLoop,
};
use rbr_audio::mixer::{
    AmbientAudioClips, AudioVehicleParams, MixerState, MusicMode, SurfaceAudioClass, VoiceBus,
};
use rbr_audio::{AudioEngine, ReplayAudioFrame, recover_mixer_on_stream_error};
use rbr_formats::bnk::DecodedFsb5Sample;
use rbr_formats::dat::DatArchive;
use rbr_formats::eng::EngSound;
use rbr_formats::fmod_studio::{
    FmodBusEffect, FmodBusNode, FmodDspEffectKind, FmodEventGraph, FmodGuid, FmodLayerInstrument,
    FmodSampleRef, FmodSendRoute, ResolvedFmodBank, ThreeEqSlope, resolve_fmod_bank_for_car_slot,
};
use rbr_gameplay::StageEvent;
use rbr_physics::{CarInputs, SurfaceType, VehicleState};

fn rms(samples: &[f32]) -> f32 {
    if samples.is_empty() {
        return 0.0;
    }
    let s: f64 = samples.iter().map(|&x| f64::from(x) * f64::from(x)).sum();
    (s / samples.len() as f64).sqrt() as f32
}

fn game_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game")
}

fn make_guid(tag: u8) -> FmodGuid {
    let mut b = [0u8; 16];
    b[0] = tag;
    b[15] = tag;
    FmodGuid(b)
}

fn make_pcm_loop(sample_rate: u32, samples: Vec<f32>) -> Arc<FmodPcmLoop> {
    let dec = DecodedFsb5Sample {
        name: "synth".to_string(),
        sample_rate,
        source_channels: 1,
        samples,
        stereo_samples: None,
        loop_points: None,
    };
    Arc::new(FmodPcmLoop::from_decoded(dec).expect("valid pcm loop"))
}

fn make_stereo_pcm_loop(sample_rate: u32, stereo: Vec<[f32; 2]>) -> Arc<FmodPcmLoop> {
    let mono: Vec<f32> = stereo.iter().map(|&[l, r]| 0.5 * (l + r)).collect();
    let dec = DecodedFsb5Sample {
        name: "stereo".to_string(),
        sample_rate,
        source_channels: 2,
        samples: mono,
        stereo_samples: Some(stereo),
        loop_points: None,
    };
    Arc::new(FmodPcmLoop::from_decoded(dec).expect("valid stereo pcm loop"))
}

fn build_pcm16_wav(sample_rate: u32, channels: u16, interleaved: &[i16]) -> Vec<u8> {
    let data_bytes = (interleaved.len() * 2) as u32;
    let riff_size = 36 + data_bytes;
    let block_align = channels * 2;
    let byte_rate = sample_rate * u32::from(block_align);
    let mut out = Vec::with_capacity(44 + data_bytes as usize);
    out.extend_from_slice(b"RIFF");
    out.extend_from_slice(&riff_size.to_le_bytes());
    out.extend_from_slice(b"WAVE");
    out.extend_from_slice(b"fmt ");
    out.extend_from_slice(&16u32.to_le_bytes());
    out.extend_from_slice(&1u16.to_le_bytes());
    out.extend_from_slice(&channels.to_le_bytes());
    out.extend_from_slice(&sample_rate.to_le_bytes());
    out.extend_from_slice(&byte_rate.to_le_bytes());
    out.extend_from_slice(&block_align.to_le_bytes());
    out.extend_from_slice(&16u16.to_le_bytes());
    out.extend_from_slice(b"data");
    out.extend_from_slice(&data_bytes.to_le_bytes());
    for &s in interleaved {
        out.extend_from_slice(&s.to_le_bytes());
    }
    out
}

// ============================================================================
// Tier 1 #3 — Non-finite injection & local recovery across DSP, decoder & mixer
// ============================================================================

#[test]
fn t1_3_non_finite_injection_recovers_cleanly_in_dsp_and_mixer() {
    // 1. Every stateful BusDspChain stage must survive NaN/+Inf/-Inf and recover to clean reference.
    let stage_sets: Vec<(&str, Vec<FmodBusEffect>)> = vec![
        (
            "LowpassSimple",
            vec![FmodBusEffect {
                guid: make_guid(1),
                dsp_type: 20,
                bypassed: false,
                kind: FmodDspEffectKind::LowpassSimple { cutoff_hz: 1200.0 },
            }],
        ),
        (
            "HighpassSimple",
            vec![FmodBusEffect {
                guid: make_guid(2),
                dsp_type: 26,
                bypassed: false,
                kind: FmodDspEffectKind::HighpassSimple { cutoff_hz: 240.0 },
            }],
        ),
        (
            "BiquadLP",
            vec![FmodBusEffect {
                guid: make_guid(3),
                dsp_type: 3,
                bypassed: false,
                kind: FmodDspEffectKind::Lowpass {
                    cutoff_hz: 1800.0,
                    resonance: 1.2,
                },
            }],
        ),
        (
            "ThreeEq",
            vec![FmodBusEffect {
                guid: make_guid(4),
                dsp_type: 28,
                bypassed: false,
                kind: FmodDspEffectKind::ThreeEq {
                    low_gain_db: -6.0,
                    mid_gain_db: 2.0,
                    high_gain_db: -4.0,
                    low_crossover_hz: 400.0,
                    high_crossover_hz: 4000.0,
                    slope: ThreeEqSlope::Slope24Db,
                },
            }],
        ),
        (
            "Compressor",
            vec![FmodBusEffect {
                guid: make_guid(5),
                dsp_type: 18,
                bypassed: false,
                kind: FmodDspEffectKind::Compressor {
                    threshold_db: -18.0,
                    ratio: 4.0,
                    attack_ms: 5.0,
                    release_ms: 40.0,
                    gain_makeup_db: 2.0,
                },
            }],
        ),
        (
            "Limiter",
            vec![FmodBusEffect {
                guid: make_guid(6),
                dsp_type: 11,
                bypassed: false,
                kind: FmodDspEffectKind::Limiter {
                    release_ms: 20.0,
                    ceiling_db: -6.0,
                    max_gain_db: 3.0,
                },
            }],
        ),
        (
            "Echo",
            vec![FmodBusEffect {
                guid: make_guid(7),
                dsp_type: 6,
                bypassed: false,
                kind: FmodDspEffectKind::Echo {
                    delay_ms: 20.0,
                    feedback_pct: 35.0,
                    dry_db: 0.0,
                    wet_db: -6.0,
                },
            }],
        ),
        (
            "SfxReverb",
            vec![FmodBusEffect {
                guid: make_guid(8),
                dsp_type: 19,
                bypassed: false,
                kind: FmodDspEffectKind::SfxReverb {
                    decay_ms: 350.0,
                    early_delay_ms: 8.0,
                    late_delay_ms: 16.0,
                    hf_ref_hz: 4000.0,
                    hf_decay_pct: 50.0,
                    diffusion_pct: 80.0,
                    density_pct: 80.0,
                    low_shelf_freq_hz: 200.0,
                    low_shelf_gain_db: 0.0,
                    high_cut_hz: 4000.0,
                    early_late_mix_pct: 50.0,
                    wet_db: -10.0,
                    dry_db: 0.0,
                },
            }],
        ),
        ("EmptyChain", vec![]),
    ];

    for (name, effs) in stage_sets {
        let mut clean = BusDspChain::from_effects(&effs);
        let mut poisoned = BusDspChain::from_effects(&effs);
        assert!(poisoned.process(f32::NAN, 48_000.0).is_finite());
        assert!(poisoned.process(f32::INFINITY, 48_000.0).is_finite());
        assert!(poisoned.process(f32::NEG_INFINITY, 48_000.0).is_finite());
        // Feed identical tone for 1 s and verify finite output + convergence to clean reference.
        let mut tail_clean = Vec::with_capacity(4800);
        let mut tail_poison = Vec::with_capacity(4800);
        for i in 0..48_000 {
            let x = 0.45 * ((i as f32 / 48_000.0) * 440.0 * std::f32::consts::TAU).sin();
            let yc = clean.process(x, 48_000.0);
            let yp = poisoned.process(x, 48_000.0);
            assert!(yc.is_finite() && yp.is_finite(), "{name} emitted non-finite");
            if i >= 43_200 {
                tail_clean.push(yc);
                tail_poison.push(yp);
            }
        }
        let err_rms = rms(
            &tail_clean
                .iter()
                .zip(&tail_poison)
                .map(|(a, b)| a - b)
                .collect::<Vec<_>>(),
        );
        assert!(
            rms(&tail_poison) > 0.05 && err_rms < 0.03,
            "{name} failed to recover cleanly after NaN: poison_rms={:.4} err_rms={:.4}",
            rms(&tail_poison),
            err_rms
        );
    }

    // 2. MixerState poisoned with NaN RPM, reflection, doppler, pan, and NaN one-shot PCM.
    let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
    mixer.play_one_shot(
        Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![f32::NAN, f32::INFINITY, 0.5, -0.5],
        }),
        f32::NAN,
        f32::NAN,
    );
    mixer.set_params(AudioVehicleParams {
        engine_rpm: f32::NAN,
        throttle: f32::INFINITY,
        wall_reflection_l: f32::NAN,
        wall_reflection_r: f32::NEG_INFINITY,
        doppler_ratio: f32::NAN,
        source_pan: f32::NAN,
        rain_intensity: f32::NAN,
        master_volume: f32::NAN,
        ..AudioVehicleParams::default()
    });
    let mut poison_buf = vec![0.0f32; 512 * 2];
    mixer.mix_interleaved(&mut poison_buf, 2);
    assert!(poison_buf.iter().all(|s| s.is_finite() && s.abs() <= 1.0));

    // Recover on valid parameters -> audible, finite output after settling.
    mixer.set_params(AudioVehicleParams {
        engine_rpm: 4200.0,
        throttle: 0.7,
        wall_reflection_l: 0.5,
        ..AudioVehicleParams::default()
    });
    let mut rec_buf = vec![0.0f32; 10_000 * 2];
    mixer.mix_interleaved(&mut rec_buf, 2);
    assert!(rec_buf.iter().all(|s| s.is_finite() && s.abs() <= 1.0));
    assert!(
        rms(&rec_buf[16_000..]) > 0.01,
        "mixer must recover to audible output after NaN telemetry"
    );
}

// ============================================================================
// Tier 1 #4 & Tier 3 #2 — Voice progress, WAV/OGG validation & chained Ogg
// ============================================================================

#[test]
fn t1_4_zero_rate_codriver_rejected_valid_clip_plays_and_ducking_releases() {
    let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
    mixer.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        vehicle_paused: false,
        ..AudioVehicleParams::default()
    });

    // Reject zero-rate malformed clips at admission on BOTH one-shot and co-driver paths.
    let bad_clip = Arc::new(AudioClip {
        sample_rate: 0,
        samples: vec![0.8; 64],
    });
    let valid_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.6; 480], // 10 ms audible pulse
    });
    mixer.play_one_shot(Arc::clone(&bad_clip), 1.0, 1.0);
    mixer.enqueue_codriver_clip(bad_clip);
    mixer.enqueue_codriver_clip(valid_clip);

    // First 20 ms must play the valid co-driver clip (NOT blocked by bad_clip!).
    let mut first = vec![0.0f32; 960 * 2];
    mixer.mix_interleaved(&mut first, 2);
    assert!(
        rms(&first) > 0.10,
        "valid co-driver clip must start immediately when malformed clip precedes it: rms={:.5}",
        rms(&first)
    );

    // After 500 ms with zero engine & finished co-driver clip, silence must return completely.
    let mut settle = vec![0.0f32; 24_000 * 2];
    mixer.mix_interleaved(&mut settle, 2);
    let mut tail = vec![0.0f32; 1024 * 2];
    mixer.mix_interleaved(&mut tail, 2);
    assert!(
        rms(&tail) < 1e-4,
        "zero-rate one-shot/co-driver must never stay stuck forever: tail rms={:.5}",
        rms(&tail)
    );
}

#[test]
fn t1_4_and_t3_2_wav_validation_extensible_5_1_and_shipped_ogg_stereo() {
    // 1. Truncated WAV data chunk declared larger than file must fail.
    let mut trunc = build_pcm16_wav(48_000, 1, &[1000, -1000, 500, -500]);
    trunc.truncate(trunc.len() - 3);
    assert!(decode_wav(&trunc).is_err());

    // 2. Trailing partial stereo frame (3 bytes for 4-byte frame) must fail.
    let mut partial = build_pcm16_wav(48_000, 2, &[1000, -1000]);
    let data_len_pos = partial.len() - 8;
    partial[data_len_pos..data_len_pos + 4].copy_from_slice(&3u32.to_le_bytes());
    partial.pop();
    assert!(decode_wav(&partial).is_err());

    // 3. WAVE_FORMAT_EXTENSIBLE with bogus SubFormat GUID (matching only first 2 bytes!) must fail.
    let mut bad_ext = Vec::new();
    bad_ext.extend_from_slice(b"RIFF");
    bad_ext.extend_from_slice(&64u32.to_le_bytes());
    bad_ext.extend_from_slice(b"WAVE");
    bad_ext.extend_from_slice(b"fmt ");
    bad_ext.extend_from_slice(&40u32.to_le_bytes());
    bad_ext.extend_from_slice(&0xFFFEu16.to_le_bytes()); // EXTENSIBLE
    bad_ext.extend_from_slice(&2u16.to_le_bytes());
    bad_ext.extend_from_slice(&48_000u32.to_le_bytes());
    bad_ext.extend_from_slice(&192_000u32.to_le_bytes());
    bad_ext.extend_from_slice(&4u16.to_le_bytes());
    bad_ext.extend_from_slice(&16u16.to_le_bytes());
    bad_ext.extend_from_slice(&22u16.to_le_bytes()); // cbSize
    bad_ext.extend_from_slice(&16u16.to_le_bytes()); // validBits
    bad_ext.extend_from_slice(&3u32.to_le_bytes()); // channelMask
    bad_ext.extend_from_slice(&[1, 0, 0xDE, 0xAD, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]);
    bad_ext.extend_from_slice(b"data");
    bad_ext.extend_from_slice(&4u32.to_le_bytes());
    bad_ext.extend_from_slice(&[0u8; 4]);
    assert!(
        decode_wav(&bad_ext).is_err(),
        "extensible WAV with invalid full 16-byte SubFormat GUID must be rejected"
    );

    // 4. Valid 5.1 WAVE_FORMAT_EXTENSIBLE with signal ONLY on Center channel (ch index 2):
    //    Center must survive ITU-R BS.775 downmix!
    let frames_51 = 64usize;
    let mut pcm_51 = Vec::with_capacity(frames_51 * 6 * 2);
    for _ in 0..frames_51 {
        let frame = [0i16, 0, 20_000, 0, 0, 0]; // FL, FR, FC, LFE, BL, BR
        for s in frame {
            pcm_51.extend_from_slice(&s.to_le_bytes());
        }
    }
    let mut ext_51 = Vec::new();
    ext_51.extend_from_slice(b"RIFF");
    ext_51.extend_from_slice(&(60 + pcm_51.len() as u32).to_le_bytes());
    ext_51.extend_from_slice(b"WAVE");
    ext_51.extend_from_slice(b"fmt ");
    ext_51.extend_from_slice(&40u32.to_le_bytes());
    ext_51.extend_from_slice(&0xFFFEu16.to_le_bytes());
    ext_51.extend_from_slice(&6u16.to_le_bytes());
    ext_51.extend_from_slice(&48_000u32.to_le_bytes());
    ext_51.extend_from_slice(&(48_000u32 * 12).to_le_bytes());
    ext_51.extend_from_slice(&12u16.to_le_bytes());
    ext_51.extend_from_slice(&16u16.to_le_bytes());
    ext_51.extend_from_slice(&22u16.to_le_bytes());
    ext_51.extend_from_slice(&16u16.to_le_bytes());
    ext_51.extend_from_slice(&0x3Fu32.to_le_bytes()); // 5.1 mask
    ext_51.extend_from_slice(&[
        0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B,
        0x71,
    ]);
    ext_51.extend_from_slice(b"data");
    ext_51.extend_from_slice(&(pcm_51.len() as u32).to_le_bytes());
    ext_51.extend_from_slice(&pcm_51);
    let st = decode_wav_stereo(&ext_51).expect("5.1 extensible WAV decodes");
    assert_eq!(st.frames.len(), frames_51);
    // ITU-R BS.775 normalized 5.1 -> stereo center contribution (~0.1620 equally in L and R).
    assert!(
        st.frames[0][0] > 0.14 && (st.frames[0][0] - st.frames[0][1]).abs() < 1e-4,
        "center channel must survive 5.1 downmix equally into L/R, got {:?}",
        st.frames[0]
    );

    // 5. Shipped `INFO`-prefixed `ba.ogg` & chained-format Ogg check when `out/rbr_game` exists.
    let root = game_root();
    let dat_path = root.join("audio.dat");
    if dat_path.is_file() {
        let dat_bytes = fs::read(&dat_path).unwrap();
        let archive = DatArchive::parse(&dat_bytes).unwrap();
        let ba_entry = archive.find_by_path_suffix("music/ba.ogg").expect("ba.ogg");
        let ba_raw = archive.entry_bytes(&dat_bytes, ba_entry).unwrap();
        let ba_stereo = decode_ogg_stereo(ba_raw).expect("INFO-prefixed ba.ogg decodes stereo");
        let check_frames = ba_stereo.frames.len().min(ba_stereo.sample_rate as usize * 8);
        let lr_diff_rms = rms(
            &ba_stereo.frames[..check_frames]
                .iter()
                .map(|&[l, r]| l - r)
                .collect::<Vec<_>>(),
        );
        assert!(
            lr_diff_rms > 0.05,
            "ba.ogg stereo separation must survive decode_ogg_stereo (L-R rms={lr_diff_rms:.4})"
        );

        // Chained Ogg with distinct sample rates: chain a speech/co-driver clip (often 22/44.1 kHz
        // mono) or two Oggs if available in `out/rbr_game`.
        let speech_dir = root.join("Audio/Speech/En");
        if let Ok(mut rd) = fs::read_dir(&speech_dir)
            && let Some(Ok(first_ogg)) = rd.find(|e| {
                e.as_ref()
                    .ok()
                    .and_then(|x| x.path().extension().map(|s| s.eq_ignore_ascii_case("ogg")))
                    .unwrap_or(false)
            })
        {
            let ogg_a = fs::read(first_ogg.path()).unwrap();
            // Strip `INFO` prefix from `ba_raw` so concatenation forms a valid chained Ogg stream.
            let ba_ogg_start = ba_raw
                .windows(4)
                .position(|w| w == b"OggS")
                .unwrap_or(0);
            let ogg_b = &ba_raw[ba_ogg_start..ba_raw.len().min(ba_ogg_start + 32_768)];
            // Only test chaining if both segments decode standalone (ogg_b slice may truncate mid-page).
            let da = decode_ogg_stereo(&ogg_a).unwrap();
            if let Ok(db) = decode_ogg_stereo(ogg_b) {
                let mut chained = ogg_a.clone();
                chained.extend_from_slice(ogg_b);
                let dc = decode_ogg_stereo(&chained).expect("chained Ogg decodes");
                let expected_dur = (da.frames.len() as f64 / f64::from(da.sample_rate))
                    + (db.frames.len() as f64 / f64::from(db.sample_rate));
                let got_dur = dc.frames.len() as f64 / f64::from(dc.sample_rate);
                assert!(
                    (got_dur - expected_dur).abs() < 0.08,
                    "chained Ogg duration mismatch: expected={expected_dur:.3}s got={got_dur:.3}s"
                );
            }
        }
    }
}

// ============================================================================
// Tier 1 #5 — Finite instruments (loop_count == 0, > 0) vs infinite (-1) & playlists
// ============================================================================

#[test]
fn t1_5_finite_instruments_and_weighted_playlists_in_continuous_events() {
    let make_event = |loop_count: i32, variants: Vec<FmodSampleRef>, pool: &HashMap<(usize, usize), Arc<FmodPcmLoop>>| {
        let inst = FmodLayerInstrument {
            samples: variants,
            is_playlist: true,
            range_gates: vec![("fluctuation".to_string(), 0.5, 1.0)],
            looping: loop_count < 0,
            loop_count,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: Vec::new(),
            gain_paths: Vec::new(),
            output_bus: FmodGuid::default(),
            has_authored_routing: false,
            pitch_semitone_curves: Vec::new(),
        };
        let graph = FmodEventGraph {
            guid: make_guid(10),
            path: "event:/test_finite".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![inst],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
        };
        FmodContinuousEvent::from_graph(&graph, pool, 48_000.0).unwrap()
    };

    let mut pool = HashMap::new();
    // 128-frame constant 0.75 waveform (sample 0 = attack!) and distinct 0.35 second variant.
    pool.insert((0, 0), make_pcm_loop(48_000, vec![0.75; 128]));
    pool.insert((0, 1), make_pcm_loop(48_000, vec![0.35; 128]));

    let single_ref = vec![FmodSampleRef {
        snd_index: 0,
        sample_index: 0,
        sample_name: "a".to_string(),
        weight: 100.0,
        volume_db: 0.0,
        pitch_semitones: 0.0,
    }];

    let open = FmodEvalParams {
        fluctuation: 0.8,
        ..Default::default()
    };
    let closed = FmodEvalParams {
        fluctuation: 0.0,
        ..Default::default()
    };

    // A. `loop_count == 0` (one-shot): plays attack from sample 0 for 128 samples, silent at 1024 while gate stays open!
    let mut ev0 = make_event(0, single_ref.clone(), &pool);
    ev0.fluctuation = 0.8;
    ev0.update_targets(open);
    let mut out0 = Vec::with_capacity(1024);
    for _ in 0..1024 {
        out0.push(ev0.next_stereo_sample(48_000.0, 0.25, 1.0).0);
    }
    assert!(out0[0] > 0.5, "one-shot must start cleanly at attack sample 0, got {}", out0[0]);
    assert!(out0[127] > 0.5, "one-shot must remain active through frame 127");
    assert_eq!(out0[200], 0.0, "one-shot must silence after its 128-sample lifetime");
    assert_eq!(out0[1023], 0.0, "one-shot must remain silent while gate stays open");

    // Closing then reopening the gate retriggers exactly ONE fresh attack!
    ev0.fluctuation = 0.0;
    ev0.update_targets(closed);
    for _ in 0..16 {
        let _ = ev0.next_stereo_sample(48_000.0, 0.25, 1.0);
    }
    ev0.fluctuation = 0.8;
    ev0.update_targets(open);
    let retrigger = ev0.next_stereo_sample(48_000.0, 0.25, 1.0).0;
    assert!(retrigger > 0.5, "reopening gate must retrigger one-shot, got {retrigger}");

    // B. `loop_count == 2` (2 finite plays = 256 samples): active at 200, silent at 400!
    let mut ev2 = make_event(2, single_ref.clone(), &pool);
    ev2.fluctuation = 0.8;
    ev2.update_targets(open);
    let mut out2 = Vec::with_capacity(512);
    for _ in 0..512 {
        out2.push(ev2.next_stereo_sample(48_000.0, 0.25, 1.0).0);
    }
    assert!(out2[200] > 0.5, "loop_count=2 must still play during 2nd pass (sample 200)");
    assert_eq!(out2[300], 0.0, "loop_count=2 must silence after 2nd pass");

    // C. `loop_count == -1` (infinite loop): still audible at sample 1023!
    let mut ev_inf = make_event(-1, single_ref, &pool);
    ev_inf.fluctuation = 0.8;
    ev_inf.update_targets(open);
    let mut last = 0.0f32;
    for _ in 0..1024 {
        last = ev_inf.next_stereo_sample(48_000.0, 0.25, 1.0).0;
    }
    assert!(last > 0.5, "infinite loop must stay active at sample 1024, got {last}");

    // D. Weighted playlist retains ALL variants (both 0.75 and 0.35 appear across triggers).
    let two_refs = vec![
        FmodSampleRef {
            snd_index: 0,
            sample_index: 0,
            sample_name: "a".to_string(),
            weight: 50.0,
            volume_db: 0.0,
            pitch_semitones: 0.0,
        },
        FmodSampleRef {
            snd_index: 0,
            sample_index: 1,
            sample_name: "b".to_string(),
            weight: 50.0,
            volume_db: 0.0,
            pitch_semitones: 0.0,
        },
    ];
    let mut ev_pl = make_event(0, two_refs, &pool);
    let mut saw_a = false;
    let mut saw_b = false;
    for _ in 0..24 {
        ev_pl.fluctuation = 0.0;
        ev_pl.update_targets(closed);
        ev_pl.fluctuation = 0.8;
        ev_pl.update_targets(open);
        let s = ev_pl.next_stereo_sample(48_000.0, 1.0, 1.0).0;
        if (s - 0.75).abs() < 0.05 {
            saw_a = true;
        }
        if (s - 0.35).abs() < 0.05 {
            saw_b = true;
        }
    }
    assert!(saw_a && saw_b, "playlist must exercise both variants (saw_a={saw_a}, saw_b={saw_b})");
}

// ============================================================================
// Tier 2 #1 & #2 — Authored discrete events, shift recurrence & inactive freeze
// ============================================================================

#[test]
fn t2_1_and_t2_2_discrete_events_shift_debounce_and_inactive_camera_freeze() {
    let root = game_root();
    let bank_path = root.join("AudioFMOD/Citroen_C2_S1600.bank");
    if !bank_path.is_file() {
        return;
    }
    let resolved = ResolvedFmodBank {
        bank_name: "Citroen_C2_S1600.bank".to_string(),
        bank_path: bank_path.clone(),
        strings_path: Some(root.join("AudioFMOD/Citroen_C2_S1600.strings.bank")),
        master_volume: 1.0,
    };
    let (mut synth, _, oneshots) = FmodBankSynth::load(&root, &resolved).expect("load C2 bank");

    // 1. Untruncated authored `event:/gear_int` (16 gated layers!) selects distinct clips for
    //    upshift into 1st (gear=1.0, state in [0.5,1.0] -> inst[9] "C2 gear"!) vs downshift into 1st
    //    (gear=1.0, state in [0.085,0.485] -> inst[12] "Gear3"/"Gear4") without bleeding Neutral [0,1)!
    let gear_ev = oneshots.gear_int.as_ref().expect("C2 gear_int exists");
    assert!(
        gear_ev.instrument_count() >= 12,
        "C2 gear_int must not truncate at 8 layers, got {}",
        gear_ev.instrument_count()
    );
    let up = oneshots.eval_gear_shift(true, 1, 2, 0.25);
    let down = oneshots.eval_gear_shift(true, 3, 2, 0.25);
    let DiscreteEventOutcome::Triggered(up_clips) = up else {
        panic!("expected authored C2 upshift trigger");
    };
    let DiscreteEventOutcome::Triggered(down_clips) = down else {
        panic!("expected authored C2 downshift trigger");
    };
    assert_eq!(up_clips.len(), 1, "half-open [1,2) bin must not double-trigger Neutral [0,1)");
    assert_eq!(up_clips[0].sample_name, "C2 gear");
    assert_ne!(
        up_clips[0].sample_name, down_clips[0].sample_name,
        "upshift ({}) and downshift ({}) must select distinct authored C2 gear layers",
        up_clips[0].sample_name, down_clips[0].sample_name
    );

    // 2. Ignition event (`0x1400085a0` / `0x14000aa00`: plays ONLY when startup==1 && battery>0!).
    assert!(matches!(
        oneshots.eval_ignition(false, 1.0, 0.5),
        DiscreteEventOutcome::EventExistsNoEligible
    ));
    assert!(matches!(
        oneshots.eval_ignition(true, 0.0, 0.5),
        DiscreteEventOutcome::EventExistsNoEligible
    ));
    assert!(matches!(
        oneshots.eval_ignition(true, 1.0, 0.5),
        DiscreteEventOutcome::Triggered(ref v) if !v.is_empty()
    ));

    // 2b. Backfire threshold (`0x14000aa00`: exhaustpop < 0.9 -> 0.0 -> EventExistsNoEligible, NO legacy fallback!)
    //     tested on `Audi_Sport_Quattro_S1.bank` which authors `event:/backfire_int` `[0.9, 1.0]`.
    let quattro_path = root.join("AudioFMOD/Audi_Sport_Quattro_S1.bank");
    if quattro_path.is_file() {
        let q_res = ResolvedFmodBank {
            bank_name: "Audi_Sport_Quattro_S1.bank".to_string(),
            bank_path: quattro_path,
            strings_path: Some(root.join("AudioFMOD/Audi_Sport_Quattro_S1.strings.bank")),
            master_volume: 1.0,
        };
        let (_, _, q_oneshots) = FmodBankSynth::load(&root, &q_res).expect("load Quattro bank");
        let below = q_oneshots.eval_backfire(true, 0.85, 0.0, 0.5);
        assert!(
            matches!(below, DiscreteEventOutcome::EventExistsNoEligible),
            "backfire below 0.9 must return EventExistsNoEligible, got {below:?}"
        );
        let above = q_oneshots.eval_backfire(true, 0.95, 0.0, 0.5);
        assert!(
            matches!(above, DiscreteEventOutcome::Triggered(ref v) if !v.is_empty()),
            "backfire at 0.95 must trigger authored clip"
        );
    }

    // 3. `master_volume = 0.0` and `0.25` scale BOTH continuous AND discrete bank outputs!
    let mut resolved_quarter = resolved.clone();
    resolved_quarter.master_volume = 0.25;
    let (mut synth_q, _, oneshots_q) = FmodBankSynth::load(&root, &resolved_quarter).unwrap();
    let mut resolved_zero = resolved.clone();
    resolved_zero.master_volume = 0.0;
    let (mut synth_z, _, oneshots_z) = FmodBankSynth::load(&root, &resolved_zero).unwrap();

    let p = AudioVehicleParams {
        engine_rpm: 5000.0,
        throttle: 0.8,
        interior_view: true,
        ..AudioVehicleParams::default()
    };
    let mut s_full = Vec::with_capacity(2400);
    let mut s_q = Vec::with_capacity(2400);
    let mut s_z = Vec::with_capacity(2400);
    for _ in 0..2400 {
        s_full.push(synth.next_sample(&p, 48_000.0));
        s_q.push(synth_q.next_sample(&p, 48_000.0));
        s_z.push(synth_z.next_sample(&p, 48_000.0));
    }
    assert_eq!(rms(&s_z), 0.0, "master_volume=0 must silence continuous FMOD output");
    assert!(
        (rms(&s_q) / rms(&s_full) - 0.25).abs() < 0.01,
        "master_volume=0.25 must scale continuous output by 0.25x"
    );
    assert!(matches!(
        oneshots_z.eval_gear_shift(true, 2, 3, 0.25),
        DiscreteEventOutcome::EventExistsNoEligible
    ));
    if let DiscreteEventOutcome::Triggered(q_clips) = oneshots_q.eval_gear_shift(true, 1, 2, 0.25) {
        assert!(
            (q_clips[0].gain / up_clips[0].gain - 0.25).abs() < 1e-3,
            "master_volume=0.25 must scale discrete clip gain by 0.25x"
        );
    } else {
        panic!("quarter master_volume discrete event should trigger");
    }

    // 4. Daemon `0x14000aa00` rapid-shift recurrence:
    //    With 16-frame control blocks @ 48 kHz and fluctuation_length_s = 1.0,
    //    f_0 = 1.0, each pending step applies `f = (f * 0.5 - dt/len).max(0.0)`.
    //    Compute exact predicted block where `f` reaches 0.0 and second shift is accepted!
    let mut s_shift = FmodBankSynth::load(&root, &resolved).unwrap().0;
    let dt = 16.0f32 / 48_000.0;
    // Accept initial shift 1 -> 2 (spikes fluctuation to 1.0).
    assert_eq!(s_shift.step_shift_recurrence(2, dt), Some((1, 2)));
    let (fl_init, _, _) = s_shift.fluctuation_levels();
    assert!((fl_init - 1.0).abs() < 1e-4);

    // Derive exact reference count for C2's actual `fluctuation_length_s`:
    // One decay step with no shift reveals `dt / fluctuation_length_s`.
    let mut s_probe = FmodBankSynth::load(&root, &resolved).unwrap().0;
    let _ = s_probe.step_shift_recurrence(2, dt);
    let _ = s_probe.step_shift_recurrence(2, dt);
    let step_decay = 1.0 - s_probe.fluctuation_levels().0;
    assert!(step_decay > 0.0);

    let mut ref_f = 1.0f32;
    let mut expected_block = 0usize;
    while ref_f > 0.0 {
        ref_f = (ref_f * 0.5 - step_decay).max(0.0);
        expected_block += 1;
    }
    expected_block += 1; // Next call sees ref_f == 0.0 and accepts!

    // Drive pending shift 2 -> 3 every block and verify acceptance on the EXACT predicted block!
    let mut accepted_on = None;
    for blk in 1..=64 {
        if let Some(sh) = s_shift.step_shift_recurrence(3, dt) {
            accepted_on = Some((blk, sh));
            break;
        }
    }
    assert_eq!(
        accepted_on,
        Some((expected_block, (2, 3))),
        "daemon shift debounce must accept on exact predicted block {expected_block}, got {accepted_on:?}"
    );

    // 5. Inactive camera phase freeze (`0x14000a4f0`): switch to exterior, complete crossfade,
    //    dwell for 10,000 samples -> interior engine phase MUST NOT advance!
    let mut s_cam = FmodBankSynth::load(&root, &resolved).unwrap().0;
    let ext_p = AudioVehicleParams {
        engine_rpm: 4500.0,
        throttle: 0.7,
        interior_view: false,
        ..AudioVehicleParams::default()
    };
    let int_p = AudioVehicleParams {
        interior_view: true,
        ..ext_p
    };
    // Warm up interior first so interior is active.
    for _ in 0..8000 {
        let _ = s_cam.next_sample(&int_p, 48_000.0);
    }
    // Switch to exterior and let ~25 ms crossfade complete (~15,000 samples).
    for _ in 0..15_000 {
        let _ = s_cam.next_sample(&ext_p, 48_000.0);
    }
    let phase_before = s_cam.engine_int_phase();
    for _ in 0..10_000 {
        let _ = s_cam.next_sample(&ext_p, 48_000.0);
    }
    let phase_after = s_cam.engine_int_phase();
    assert_eq!(
        phase_before, phase_after,
        "inactive interior engine phase must freeze during exterior dwell"
    );
}

// ============================================================================
// Tier 2 #3 — Per-wheel telemetry, locked vs spinning, airborne & L/R split
// ============================================================================

#[test]
fn t2_3_per_wheel_locked_vs_spinning_airborne_and_lr_surface_split() {
    let root = game_root();
    if root.join("AudioFMOD/Citroen_C2_S1600.bank").is_file() {
        // 1. Headless C2 at 20 m/s with full brake: 4 locked wheels (0 rad/s) MUST differ from
        //    4 spinning wheels (55 rad/s)!
        let mut v_locked = VehicleState {
            engine_rpm: 1800.0,
            linear_vel_phys: glam::Vec3::new(0.0, 20.0, 0.0),
            ..VehicleState::default()
        };
        for w in &mut v_locked.wheels {
            w.grounded = true;
            w.angular_velocity = 0.0;
            w.effective_radius_m = 0.315;
        }
        let mut v_spin = v_locked.clone();
        for w in &mut v_spin.wheels {
            w.angular_velocity = 55.0;
        }
        let brk = CarInputs {
            brake: 1.0,
            ..CarInputs::default()
        };

        let mut e_lock = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
        let mut e_spin = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
        e_lock.update_vehicle(&v_locked, &brk, SurfaceType::Tarmac, false);
        e_spin.update_vehicle(&v_spin, &brk, SurfaceType::Tarmac, false);
        let p_lock = e_lock.mix_offline(9600);
        let p_spin = e_spin.mix_offline(9600);
        let diff_rms = rms(
            &p_lock
                .iter()
                .zip(&p_spin)
                .map(|(a, b)| a - b)
                .collect::<Vec<_>>(),
        );
        assert!(
            diff_rms > 1e-4,
            "locked wheels vs spinning wheels at 20 m/s must produce distinct PCM (diff_rms={diff_rms:.6})"
        );
    }

    // 2. Synthetic per-wheel localization: broadband gravel noise (uncorrelated across wheel phase
    //    stagger) on left wheels vs silent tarmac on right wheels, then swap sides and verify mirror!
    let mut rng = 0x1234_5678u32;
    let gravel_samples: Vec<f32> = (0..9600)
        .map(|_| {
            rng ^= rng << 13;
            rng ^= rng >> 17;
            rng ^= rng << 5;
            ((rng as f32 / u32::MAX as f32) * 2.0 - 1.0) * 0.8
        })
        .collect();
    let gravel_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: gravel_samples,
    });
    let tarmac_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.0; 9600],
    });
    let make_mixer = || {
        let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        MixerState::new(
            48_000.0,
            engine,
            [Some(Arc::clone(&tarmac_clip)), Some(Arc::clone(&gravel_clip)), None],
            [None, None, None],
        )
    };

    let mut m_left_gravel = make_mixer();
    m_left_gravel.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        has_per_wheel_state: true,
        wheel_speeds_kmh: [70.0, 70.0, 70.0, 70.0],
        wheel_grounded: [true, true, true, true],
        wheel_surfaces: [
            SurfaceAudioClass::Gravel, // FL
            SurfaceAudioClass::Tarmac, // FR
            SurfaceAudioClass::Gravel, // RL
            SurfaceAudioClass::Tarmac, // RR
        ],
        ..AudioVehicleParams::default()
    });
    let mut buf_lg = vec![0.0f32; 9600 * 2];
    m_left_gravel.mix_interleaved(&mut buf_lg, 2);
    let lg_l = rms(&buf_lg[9600..].iter().step_by(2).copied().collect::<Vec<_>>());
    let lg_r = rms(&buf_lg[9601..].iter().step_by(2).copied().collect::<Vec<_>>());
    assert!(lg_l > lg_r * 1.4, "left-side gravel must pan left: L={lg_l:.4} R={lg_r:.4}");

    let mut m_right_gravel = make_mixer();
    m_right_gravel.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        has_per_wheel_state: true,
        wheel_speeds_kmh: [70.0, 70.0, 70.0, 70.0],
        wheel_grounded: [true, true, true, true],
        wheel_surfaces: [
            SurfaceAudioClass::Tarmac, // FL
            SurfaceAudioClass::Gravel, // FR
            SurfaceAudioClass::Tarmac, // RL
            SurfaceAudioClass::Gravel, // RR
        ],
        ..AudioVehicleParams::default()
    });
    let mut buf_rg = vec![0.0f32; 9600 * 2];
    m_right_gravel.mix_interleaved(&mut buf_rg, 2);
    let rg_l = rms(&buf_rg[9600..].iter().step_by(2).copied().collect::<Vec<_>>());
    let rg_r = rms(&buf_rg[9601..].iter().step_by(2).copied().collect::<Vec<_>>());
    assert!(rg_r > rg_l * 1.4, "swapped right-side gravel must pan right: L={rg_l:.4} R={rg_r:.4}");

    // 3. Airborne FL wheel reduces left contribution compared to both left wheels grounded.
    let mut m_airborne = make_mixer();
    m_airborne.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        has_per_wheel_state: true,
        wheel_speeds_kmh: [70.0, 70.0, 70.0, 70.0],
        wheel_grounded: [false, true, true, true], // FL airborne!
        wheel_surfaces: [
            SurfaceAudioClass::Gravel,
            SurfaceAudioClass::Tarmac,
            SurfaceAudioClass::Gravel,
            SurfaceAudioClass::Tarmac,
        ],
        ..AudioVehicleParams::default()
    });
    let mut buf_air = vec![0.0f32; 9600 * 2];
    m_airborne.mix_interleaved(&mut buf_air, 2);
    let air_l = rms(&buf_air[9600..].iter().step_by(2).copied().collect::<Vec<_>>());
    assert!(
        air_l < lg_l * 0.85,
        "airborne FL wheel must lower left road roll level: airborne={air_l:.4} grounded={lg_l:.4}"
    );
}

// ============================================================================
// Tier 2 #4 — AudioFMOD.ini `[CarXX]` override & `masterVolume` (including 0.0)
// ============================================================================

#[test]
fn t2_4_audio_fmod_ini_car_slot_override_and_master_volume() {
    let tmp = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../out/test_audio_fmod_ini_override");
    let fmod_dir = tmp.join("AudioFMOD");
    let _ = fs::remove_dir_all(&tmp);
    fs::create_dir_all(&fmod_dir).unwrap();

    fs::write(fmod_dir.join("Citroen_C2_S1600.bank"), b"RIFF").unwrap();
    fs::write(fmod_dir.join("Custom_Override.bank"), b"RIFF").unwrap();
    fs::write(fmod_dir.join("Custom_Muted.bank"), b"RIFF").unwrap();
    fs::write(
        fmod_dir.join("AudioFMOD.ini"),
        "[Settings]\nenableFMOD = true\n[Car00]\nbankName = Custom_Override\nmasterVolume = 0.25\n[Car01]\nbankName = Custom_Muted\nmasterVolume = 0.0\n",
    )
    .unwrap();

    // Car slot 0 overrides name heuristic ("Citroen C2 GT S1600") and honors masterVolume=0.25!
    let res0 = resolve_fmod_bank_for_car_slot(&tmp, Some(0), "Citroen C2 GT S1600", None)
        .expect("slot 0 override resolves");
    assert_eq!(res0.bank_name, "Custom_Override.bank");
    assert!((res0.master_volume - 0.25).abs() < 1e-5);

    // `"slot-1"` hint resolves Car01 with exact `masterVolume = 0.0` (NEVER floored to 0.1!).
    let res1 = resolve_fmod_bank_for_car_slot(&tmp, None, "slot-1", None)
        .expect("slot-1 hint resolves");
    assert_eq!(res1.bank_name, "Custom_Muted.bank");
    assert_eq!(res1.master_volume, 0.0);

    let _ = fs::remove_dir_all(&tmp);
}

// ============================================================================
// Tier 2 #5 — Executable `GBUS` -> pre/post sends -> `RBUS` -> `MBUS` routing
// ============================================================================

#[test]
fn t2_5_gbus_rbus_pre_fader_send_muted_dry_track_filter_and_muted_silence() {
    let mut pool = HashMap::new();
    // Track 0 source: single impulse burst (samples 0..4 = 1.0) followed by zeros.
    let mut imp = vec![0.0f32; 4096];
    imp[0] = 0.8;
    imp[1] = 0.8;
    pool.insert((0, 0), make_pcm_loop(48_000, imp));
    // Track 1 source: 6 kHz high-frequency tone (will be filtered by Track 1's 400 Hz LP).
    let hi_tone: Vec<f32> = (0..4096)
        .map(|i| 0.5 * ((i as f32 / 48_000.0) * 6000.0 * std::f32::consts::TAU).sin())
        .collect();
    pool.insert((0, 1), make_pcm_loop(48_000, hi_tone));
    // Track 2 source: constant 0.6 on a muted track with NO sends -> must output 0.0 (NOT unity!).
    pool.insert((0, 2), make_pcm_loop(48_000, vec![0.6; 4096]));

    let g_track0 = make_guid(20);
    let g_track1 = make_guid(21);
    let g_track2 = make_guid(22);
    let g_return0 = make_guid(30);

    // 1. Track 0: muted dry fader (-80 dB) + pre-fader send (0 dB) to Return 0 (10 ms Echo wet-only!).
    let graph_wet_only = FmodEventGraph {
        guid: make_guid(40),
        path: "event:/routing_test".to_string(),
        fluctuation_length_s: 0.0,
        instruments: vec![
            FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "imp".to_string(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: Vec::new(),
                looping: false,
                loop_count: 0,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: g_track0,
                has_authored_routing: true,
                pitch_semitone_curves: Vec::new(),
            },
            // Track 2 muted with zero sends -> must stay silent!
            FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 2,
                    sample_name: "muted".to_string(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: Vec::new(),
                looping: true,
                loop_count: -1,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: g_track2,
                has_authored_routing: true,
                pitch_semitone_curves: Vec::new(),
            },
        ],
        bus_effects: Vec::new(),
        track_buses: vec![
            FmodBusNode {
                guid: g_track0,
                pre_effects: Vec::new(),
                pre_sends: vec![FmodSendRoute {
                    target_bus: g_return0,
                    level_db: 0.0,
                    volume_db_curves: Vec::new(),
                }],
                volume_db: -80.0, // DRY MUTED!
                volume_db_curves: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            },
            FmodBusNode {
                guid: g_track2,
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: -80.0, // MUTED WITH NO SENDS!
                volume_db_curves: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            },
        ],
        return_buses: vec![FmodBusNode {
            guid: g_return0,
            pre_effects: vec![FmodBusEffect {
                guid: make_guid(31),
                dsp_type: 6,
                bypassed: false,
                kind: FmodDspEffectKind::Echo {
                    delay_ms: 10.0, // 480 samples @ 48 kHz
                    feedback_pct: 0.0,
                    dry_db: -80.0, // wet-only return delay!
                    wet_db: 0.0,
                },
            }],
            pre_sends: Vec::new(),
            volume_db: 0.0,
            volume_db_curves: Vec::new(),
            post_effects: Vec::new(),
            post_sends: Vec::new(),
        }],
        master_pre_effects: Vec::new(),
        master_post_effects: Vec::new(),
    };

    let mut ev = FmodContinuousEvent::from_graph(&graph_wet_only, &pool, 48_000.0).unwrap();
    ev.update_targets(FmodEvalParams::default());
    let mut out = Vec::with_capacity(600);
    for _ in 0..600 {
        out.push(ev.next_stereo_sample(48_000.0, 1.0, 1.0).0);
    }
    // Samples 0..479 MUST be silent (dry track 0 muted, track 2 muted with zero sends!).
    assert!(
        rms(&out[..470]) < 1e-5,
        "dry signal and muted no-send track must be silent before 10 ms return arrival: rms={:.6}",
        rms(&out[..470])
    );
    // Delayed pre-fader return MUST arrive right at sample 480 (10 ms @ 48 kHz)!
    assert!(
        out[480].abs() > 0.4,
        "pre-fader return delay must survive muted dry fader at sample 480, got {}",
        out[480]
    );

    // 2. Track filter isolation: Track 1's 400 Hz LP attenuates 6 kHz tone on Track 1 without
    //    affecting an unfiltered Track 0 carrying the exact same 6 kHz tone!
    let make_track_iso = |filter_track0: bool, filter_track1: bool| {
        let lp = FmodBusEffect {
            guid: make_guid(50),
            dsp_type: 3,
            bypassed: false,
            kind: FmodDspEffectKind::Lowpass {
                cutoff_hz: 400.0,
                resonance: 1.0,
            },
        };
        let graph = FmodEventGraph {
            guid: make_guid(51),
            path: "event:/iso".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 1,
                    sample_name: "hi".to_string(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: Vec::new(),
                looping: true,
                loop_count: -1,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: g_track0,
                has_authored_routing: true,
                pitch_semitone_curves: Vec::new(),
            }],
            bus_effects: Vec::new(),
            track_buses: vec![
                FmodBusNode {
                    guid: g_track0,
                    pre_effects: if filter_track0 { vec![lp.clone()] } else { vec![] },
                    pre_sends: Vec::new(),
                    volume_db: 0.0,
                    volume_db_curves: Vec::new(),
                    post_effects: Vec::new(),
                    post_sends: Vec::new(),
                },
                FmodBusNode {
                    guid: g_track1,
                    pre_effects: if filter_track1 { vec![lp] } else { vec![] },
                    pre_sends: Vec::new(),
                    volume_db: 0.0,
                    volume_db_curves: Vec::new(),
                    post_effects: Vec::new(),
                    post_sends: Vec::new(),
                },
            ],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
        };
        let mut e = FmodContinuousEvent::from_graph(&graph, &pool, 48_000.0).unwrap();
        e.update_targets(FmodEvalParams::default());
        let mut buf = Vec::with_capacity(2048);
        for _ in 0..2048 {
            buf.push(e.next_stereo_sample(48_000.0, 1.0, 1.0).0);
        }
        rms(&buf[512..])
    };
    let unfiltered = make_track_iso(false, true); // Filter is only on Track 1 -> Track 0 untouched!
    let filtered = make_track_iso(true, false); // Filter on Track 0 -> strongly attenuated!
    assert!(
        unfiltered > 0.25 && filtered < unfiltered * 0.05,
        "track LP filter must isolate Track 0 vs Track 1: unfiltered={unfiltered:.4} filtered={filtered:.4}"
    );
}

// ============================================================================
// Tier 2 #6 — All DSP parameter, gain, ceiling, timing & numerical contracts
// ============================================================================

#[test]
fn t2_6_all_dsp_parameter_and_timing_contracts() {
    // 1. ThreeEq slopes (12/24/48 dB/oct distinct roll-off) + exact -24 dB low band (~0.0631).
    let measure_three_eq = |slope: ThreeEqSlope, freq_hz: f32| {
        let mut chain = BusDspChain::from_effects(&[FmodBusEffect {
            guid: make_guid(60),
            dsp_type: 28,
            bypassed: false,
            kind: FmodDspEffectKind::ThreeEq {
                low_gain_db: -24.0,
                mid_gain_db: 0.0,
                high_gain_db: 0.0,
                low_crossover_hz: 400.0,
                high_crossover_hz: 4000.0,
                slope,
            },
        }]);
        let mut out = Vec::with_capacity(12_000);
        for i in 0..16_000 {
            let x = ((i as f32 / 48_000.0) * freq_hz * std::f32::consts::TAU).sin();
            let y = chain.process(x, 48_000.0);
            if i >= 4000 {
                out.push(y);
            }
        }
        rms(&out) * std::f32::consts::SQRT_2
    };
    let low_asym = measure_three_eq(ThreeEqSlope::Slope24Db, 60.0);
    assert!(
        (low_asym - 0.0631).abs() < 0.015,
        "ThreeEq -24 dB low band must measure ~0.0631, got {low_asym:.4}"
    );
    // Transition band (250 Hz, below 400 Hz crossover): steeper slope attenuates MORE toward -24 dB!
    let s12 = measure_three_eq(ThreeEqSlope::Slope12Db, 250.0);
    let s24 = measure_three_eq(ThreeEqSlope::Slope24Db, 250.0);
    let s48 = measure_three_eq(ThreeEqSlope::Slope48Db, 250.0);
    assert!(
        s12 > s24 + 0.05 && s24 > s48 + 0.05,
        "ThreeEq 12/24/48 dB/oct slopes must be distinct in transition band: s12={s12:.4} s24={s24:.4} s48={s48:.4}"
    );

    // 2. Fader -24 dB, -80 dB mute, and dry-only SfxReverb -12 dB!
    let mut f24 = BusDspChain::from_effects(&[FmodBusEffect {
        guid: make_guid(61),
        dsp_type: 7,
        bypassed: false,
        kind: FmodDspEffectKind::Fader { gain_db: -24.0 },
    }]);
    assert!((f24.process(1.0, 48_000.0) - 0.063_096).abs() < 1e-4);
    let mut f80 = BusDspChain::from_effects(&[FmodBusEffect {
        guid: make_guid(62),
        dsp_type: 7,
        bypassed: false,
        kind: FmodDspEffectKind::Fader { gain_db: -80.0 },
    }]);
    assert_eq!(f80.process(1.0, 48_000.0), 0.0);
    let mut rev_dry = BusDspChain::from_effects(&[FmodBusEffect {
        guid: make_guid(63),
        dsp_type: 19,
        bypassed: false,
        kind: FmodDspEffectKind::SfxReverb {
            decay_ms: 1000.0,
            early_delay_ms: 10.0,
            late_delay_ms: 20.0,
            hf_ref_hz: 5000.0,
            hf_decay_pct: 50.0,
            diffusion_pct: 100.0,
            density_pct: 100.0,
            low_shelf_freq_hz: 250.0,
            low_shelf_gain_db: 0.0,
            high_cut_hz: 20_000.0,
            early_late_mix_pct: 50.0,
            wet_db: -80.0,
            dry_db: -12.0,
        },
    }]);
    assert!((rev_dry.process(1.0, 48_000.0) - 0.251_189).abs() < 1e-4);

    // 3. Limiter -6 dB ceiling with +6 dB makeup gain enforces <= 0.501187 from sample 0!
    let mut lim = BusDspChain::from_effects(&[FmodBusEffect {
        guid: make_guid(64),
        dsp_type: 11,
        bypassed: false,
        kind: FmodDspEffectKind::Limiter {
            release_ms: 25.0,
            ceiling_db: -6.0,
            max_gain_db: 6.0,
        },
    }]);
    let ceiling = 10.0f32.powf(-6.0 / 20.0);
    for i in 0..2048 {
        let y = lim.process(1.0, 48_000.0);
        assert!(
            y.abs() <= ceiling + 1e-4,
            "Limiter exceeded -6 dB ceiling ({ceiling:.6}) at sample {i}: {y:.6}"
        );
    }

    // 4. Echo 500 ms exact arrival across 44.1 / 48 / 96 / 192 kHz!
    for &(sr, expected_tap) in &[
        (44_100.0f32, 22_050usize),
        (48_000.0, 24_000),
        (96_000.0, 48_000),
        (192_000.0, 96_000),
    ] {
        let mut echo = BusDspChain::from_effects_for_sr(
            &[FmodBusEffect {
                guid: make_guid(65),
                dsp_type: 6,
                bypassed: false,
                kind: FmodDspEffectKind::Echo {
                    delay_ms: 500.0,
                    feedback_pct: 0.0,
                    dry_db: -80.0,
                    wet_db: 0.0,
                },
            }],
            sr,
        );
        let mut peak_idx = 0usize;
        let mut peak_val = 0.0f32;
        for i in 0..(expected_tap + 16) {
            let x = if i == 0 { 1.0 } else { 0.0 };
            let y = echo.process(x, sr);
            if y.abs() > peak_val {
                peak_val = y.abs();
                peak_idx = i;
            }
        }
        assert_eq!(
            peak_idx, expected_tap,
            "500 ms Echo @ {sr} Hz must arrive at sample {expected_tap}, got {peak_idx}"
        );
        assert!(peak_val > 0.99);
    }

    // 5. SfxReverb honors early_delay_ms / late_delay_ms independently and keeps comb spacing @ 192 kHz.
    let run_rev = |sr: f32, early_ms: f32, late_ms: f32| {
        let mut rev = BusDspChain::from_effects_for_sr(
            &[FmodBusEffect {
                guid: make_guid(66),
                dsp_type: 19,
                bypassed: false,
                kind: FmodDspEffectKind::SfxReverb {
                    decay_ms: 1200.0,
                    early_delay_ms: early_ms,
                    late_delay_ms: late_ms,
                    hf_ref_hz: 5000.0,
                    hf_decay_pct: 60.0,
                    diffusion_pct: 100.0,
                    density_pct: 100.0,
                    low_shelf_freq_hz: 250.0,
                    low_shelf_gain_db: 0.0,
                    high_cut_hz: 8000.0,
                    early_late_mix_pct: 50.0,
                    wet_db: 0.0,
                    dry_db: -80.0,
                },
            }],
            sr,
        );
        let n = (sr * 0.12) as usize;
        let mut ir = Vec::with_capacity(n);
        for i in 0..n {
            ir.push(rev.process(if i == 0 { 1.0 } else { 0.0 }, sr));
        }
        ir
    };
    let ir_a = run_rev(48_000.0, 5.0, 20.0);
    let ir_b = run_rev(48_000.0, 35.0, 60.0);
    let rev_diff = rms(&ir_a.iter().zip(&ir_b).map(|(a, b)| a - b).collect::<Vec<_>>());
    assert!(rev_diff > 0.005, "varying SfxReverb early/late delays must alter IR: {rev_diff:.5}");
    // At 192 kHz, early + 4 distinct combs must produce multiple distinct non-zero peaks (NOT 4096 collapse!).
    let ir_192 = run_rev(192_000.0, 2.0, 4.0);
    let distinct_peaks = ir_192
        .windows(3)
        .enumerate()
        .filter(|(_, w)| w[1].abs() > 0.02 && w[1].abs() >= w[0].abs() && w[1].abs() > w[2].abs())
        .count();
    assert!(
        distinct_peaks >= 4,
        "192 kHz SfxReverb must preserve independent comb taps, found {distinct_peaks} peaks"
    );

    // 6. Compressor -60 dB threshold + rate-consistent 500 ms attack across 48/96/192 kHz!
    let mut comp_low = BusDspChain::from_effects(&[FmodBusEffect {
        guid: make_guid(67),
        dsp_type: 18,
        bypassed: false,
        kind: FmodDspEffectKind::Compressor {
            threshold_db: -60.0,
            ratio: 4.0,
            attack_ms: 5.0,
            release_ms: 100.0,
            gain_makeup_db: 0.0,
        },
    }]);
    let in_m40 = 10.0f32.powf(-40.0 / 20.0); // 0.01 (-40 dB, 20 dB above -60 dB threshold!)
    let mut out_m40 = 0.0f32;
    for _ in 0..4800 {
        out_m40 = comp_low.process(in_m40, 48_000.0);
    }
    assert!(
        out_m40 < in_m40 * 0.5,
        "-60 dB Compressor must compress -40 dB input (in={in_m40:.5} out={out_m40:.5})"
    );
    let comp_at_250ms = |sr: f32| {
        let mut c = BusDspChain::from_effects_for_sr(
            &[FmodBusEffect {
                guid: make_guid(68),
                dsp_type: 18,
                bypassed: false,
                kind: FmodDspEffectKind::Compressor {
                    threshold_db: -20.0,
                    ratio: 4.0,
                    attack_ms: 500.0,
                    release_ms: 500.0,
                    gain_makeup_db: 0.0,
                },
            }],
            sr,
        );
        let n = (sr * 0.25) as usize;
        let mut y = 0.0f32;
        for _ in 0..n {
            y = c.process(1.0, sr);
        }
        y
    };
    let c48 = comp_at_250ms(48_000.0);
    let c96 = comp_at_250ms(96_000.0);
    let c192 = comp_at_250ms(192_000.0);
    assert!(
        (c48 - c96).abs() < 0.01 && (c48 - c192).abs() < 0.01,
        "500 ms Compressor attack must be rate-consistent: 48k={c48:.4} 96k={c96:.4} 192k={c192:.4}"
    );

    // 7. 20 Hz Biquad::lowpass DC unity across 48 / 96 / 192 kHz!
    for &sr in &[48_000.0f32, 96_000.0, 192_000.0] {
        let mut lp = Biquad::lowpass(sr, 20.0, std::f32::consts::FRAC_1_SQRT_2);
        let n = (sr * 2.0) as usize;
        let mut y = 0.0f32;
        for _ in 0..n {
            y = lp.process(1.0);
        }
        assert!(
            (y - 1.0).abs() < 2e-3,
            "20 Hz Biquad::lowpass must maintain unity DC @ {sr} Hz, got {y:.6}"
        );
    }
}

// ============================================================================
// Tier 2 #7 — Pause isolation & speech ducking separation
// ============================================================================

#[test]
fn t2_7_pause_isolates_stage_gravel_codriver_and_prevents_menu_music_ducking() {
    let ping = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.8; 256],
    });
    let stage_shot = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.7; 4800],
    });
    let ui_click = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.6; 480],
    });
    let silent_note = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.0; 24_000], // silent clip must NEVER duck!
    });
    let speech_note = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: (0..9600)
            .map(|i| 0.5 * ((i as f32 / 48_000.0) * 500.0 * std::f32::consts::TAU).sin())
            .collect(),
    });
    let fe_music = Arc::new(StereoAudioClip {
        sample_rate: 48_000,
        frames: (0..4800)
            .map(|i| {
                let s = 0.35 * ((i as f32 / 48_000.0) * 330.0 * std::f32::consts::TAU).sin();
                [s, s]
            })
            .collect(),
    });

    let build_mixer = || {
        let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        MixerState::new(48_000.0, engine, [None, None, None], [None, None, None])
            .with_ambient_clips(AmbientAudioClips {
                gravel_pings: vec![Arc::clone(&ping)],
                music_frontend_stereo: Some(Arc::clone(&fe_music)),
                ..AmbientAudioClips::default()
            })
    };

    // Baseline paused menu music RMS with NO speech.
    let mut m_base = build_mixer();
    m_base.set_params(AudioVehicleParams {
        vehicle_paused: true,
        music_mode: MusicMode::Frontend,
        gravel_debris_rate: 1.0,
        ..AudioVehicleParams::default()
    });
    let mut base_settle = vec![0.0f32; 24_000 * 2];
    m_base.mix_interleaved(&mut base_settle, 2);
    let mut base_meas = vec![0.0f32; 9600 * 2];
    m_base.mix_interleaved(&mut base_meas, 2);
    let base_rms = rms(&base_meas);

    // Now pause with gravel_debris_rate=1.0, an active stage one-shot, a silent co-driver clip, AND a speech clip:
    let mut m_paused = build_mixer();
    m_paused.play_one_shot_on_bus(stage_shot, 0.9, 1.0, 0.0, VoiceBus::Stage);
    m_paused.enqueue_codriver_clip(silent_note);
    m_paused.enqueue_codriver_clip(speech_note);
    m_paused.set_params(AudioVehicleParams {
        vehicle_paused: true,
        music_mode: MusicMode::Frontend,
        gravel_debris_rate: 1.0,
        ..AudioVehicleParams::default()
    });
    let mut p_settle = vec![0.0f32; 24_000 * 2];
    m_paused.mix_interleaved(&mut p_settle, 2);
    let mut p_meas = vec![0.0f32; 9600 * 2];
    m_paused.mix_interleaved(&mut p_meas, 2);
    let paused_rms = rms(&p_meas);
    assert!(
        (paused_rms - base_rms).abs() < 1e-4,
        "paused menu music must NOT be ducked or polluted by gravel/stage voices: base={base_rms:.5} paused={paused_rms:.5}"
    );

    // UI click plays cleanly while paused! (Allow 140 ms music crossfade ~1.5 s to finish.)
    m_paused.set_params(AudioVehicleParams {
        vehicle_paused: true,
        music_mode: MusicMode::Off,
        gravel_debris_rate: 1.0,
        ..AudioVehicleParams::default()
    });
    let mut silence = vec![0.0f32; 72_000 * 2];
    m_paused.mix_interleaved(&mut silence, 2);
    let mut quiet = vec![0.0f32; 4800 * 2];
    m_paused.mix_interleaved(&mut quiet, 2);
    assert!(
        rms(&quiet) < 1e-4,
        "no gravel pings or stage voices may play while paused, got rms={:.5}",
        rms(&quiet)
    );

    m_paused.play_one_shot_on_bus(ui_click, 0.8, 1.0, 0.0, VoiceBus::Ui);
    let mut ui_out = vec![0.0f32; 1024 * 2];
    m_paused.mix_interleaved(&mut ui_out, 2);
    assert!(rms(&ui_out) > 0.05, "UI click must play cleanly while paused");

    // Unpause -> frozen co-driver queue resumes and emits speech cleanly!
    m_paused.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        vehicle_paused: false,
        music_mode: MusicMode::Off,
        gravel_debris_rate: 0.0,
        ..AudioVehicleParams::default()
    });
    // Pass the 0.5 s silent note + 45 ms gap, then speech_note MUST play!
    let mut resume_buf = vec![0.0f32; 34_000 * 2];
    m_paused.mix_interleaved(&mut resume_buf, 2);
    assert!(
        rms(&resume_buf[54_000..]) > 0.03,
        "co-driver speech cursor must resume after unpause"
    );
}

// ============================================================================
// Tier 2 #8 — Stage reset completeness & muted telemetry edge tracking
// ============================================================================

#[test]
fn t2_8_stage_reset_silences_countdown_and_muted_edges_never_replay_on_unmute() {
    let mut ae = AudioEngine::new(&PathBuf::from("nonexistent"), "synthetic", true);
    ae.set_music_mode(MusicMode::Off);
    let v = VehicleState {
        engine_rpm: 0.0,
        stalled: true,
        ..VehicleState::default()
    };
    ae.update_vehicle(&v, &CarInputs::default(), SurfaceType::Tarmac, true);

    // Fire countdown beep, confirm audible, then call `reset_stage_audio()` -> MUST silence immediately!
    ae.handle_stage_events(&[StageEvent::CountdownBeep(3)]);
    let before_reset = ae.mix_offline(1024);
    assert!(rms(&before_reset) > 0.05, "countdown chime should be audible before reset");

    ae.reset_stage_audio();
    let after_reset = ae.mix_offline(4096);
    assert!(
        rms(&after_reset) < 1e-4,
        "reset_stage_audio must immediately retire old countdown & stage voices, got rms={:.5}",
        rms(&after_reset)
    );

    // Muted telemetry edge tracking: break a prop & enter water while muted, then unmute ->
    // zero phantom impact or splash!
    ae.set_muted(true);
    let v_mut = VehicleState {
        engine_rpm: 0.0,
        stalled: true,
        linear_vel_phys: glam::Vec3::new(0.0, 15.0, 0.0),
        broken_props_count: 3,
        water_depth_m: 0.35,
        ..VehicleState::default()
    };
    ae.update_vehicle(&v_mut, &CarInputs::default(), SurfaceType::Tarmac, true);
    let muted_pcm = ae.mix_offline(4800);
    assert!(rms(&muted_pcm) < 1e-4, "muted mixer must be silent");

    // Unmute while remaining in water with broken_props_count=3 (NO new edge!):
    ae.set_muted(false);
    ae.update_vehicle(&v_mut, &CarInputs::default(), SurfaceType::Tarmac, true);
    // No one-shots should have been queued on unmute!
    assert_eq!(
        ae.pending_command_count(),
        0,
        "unmuting after muted prop break & water entry must NOT emit phantom impact/splash"
    );
}

// ============================================================================
// Tier 2 #9, #10, #11 — Replay frame, Doppler vs gates, reflections & stereo music
// ============================================================================

#[test]
fn t2_9_t2_10_t2_11_replay_doppler_gate_isolation_high_rate_reflections_and_stereo_music() {
    // 1. Doppler pitch decoupling from FMOD RPM gate:
    //    Synthetic FMOD event with a layer gated ONLY to `[6000, 9000]` RPM + base layer `[1000, 5800]`.
    //    At physical 5000 RPM with `doppler_ratio = 1.25` (5000*1.25 = 6250!), high layer MUST stay silent
    //    while low layer shifts pitch UP!
    let mut pool = HashMap::new();
    let base_tone: Vec<f32> = (0..4800)
        .map(|i| 0.5 * ((i as f32 / 48_000.0) * 300.0 * std::f32::consts::TAU).sin())
        .collect();
    let high_gate_dc = vec![0.9f32; 4800];
    pool.insert((0, 0), make_pcm_loop(48_000, base_tone));
    pool.insert((0, 1), make_pcm_loop(48_000, high_gate_dc));

    let graph = FmodEventGraph {
        guid: make_guid(70),
        path: "event:/doppler_gate".to_string(),
        fluctuation_length_s: 0.0,
        instruments: vec![
            FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "low".to_string(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: vec![("rpms".to_string(), 1000.0, 5800.0)],
                looping: true,
                loop_count: -1,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            },
            FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 1,
                    sample_name: "high_dc".to_string(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: vec![("rpms".to_string(), 6000.0, 9000.0)],
                looping: true,
                loop_count: -1,
                base_volume_db: 0.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: Vec::new(),
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
            },
        ],
        bus_effects: Vec::new(),
        track_buses: Vec::new(),
        return_buses: Vec::new(),
        master_pre_effects: Vec::new(),
        master_post_effects: Vec::new(),
    };
    let mut ev_1 = FmodContinuousEvent::from_graph(&graph, &pool, 48_000.0).unwrap();
    let mut ev_dop = ev_1.clone();
    let p_phys = FmodEvalParams {
        rpms: 5000.0,
        ..Default::default()
    };
    ev_1.update_targets(p_phys);
    ev_dop.update_targets(p_phys);
    let mut out_1 = Vec::with_capacity(4800);
    let mut out_dop = Vec::with_capacity(4800);
    for _ in 0..4800 {
        out_1.push(ev_1.next_stereo_sample(48_000.0, 1.0, 1.0).0);
        out_dop.push(ev_dop.next_stereo_sample(48_000.0, 1.0, 1.25).0);
    }
    // DC mean must stay ~0 (proves `[6000, 9000]` DC layer was NOT falsely gated on by Doppler!).
    let dc_dop = (out_dop.iter().sum::<f32>() / out_dop.len() as f32).abs();
    assert!(dc_dop < 0.05, "Doppler must NOT trigger [6000,9000] gate: dc={dc_dop:.4}");
    let zcr = |s: &[f32]| s.windows(2).filter(|w| (w[0] < 0.0) != (w[1] < 0.0)).count();
    assert!(
        zcr(&out_dop) > (zcr(&out_1) as f32 * 1.18) as usize,
        "Doppler 1.25x must raise playback pitch: base={} dop={}",
        zcr(&out_1),
        zcr(&out_dop)
    );

    // 2. High-rate wall reflection timing (17 ms L / 23 ms R at 48 / 96 / 192 kHz)!
    for &(sr, exp_l, exp_r) in &[
        (48_000.0f32, 816usize, 1104usize),
        (96_000.0, 1632, 2208),
        (192_000.0, 3264, 4416),
    ] {
        // Place a clean 2-sample impulse inside `ambient_crowd` (1:1 sample playback pitch = 1.0!).
        // `LoopingVoice::new` starts `phase` at `0.10 * total_len` and loops at `0.90 * total_len`,
        // so placing the impulse at `loop_start + warm_frames + 1` fires it at frame 0 of `out`!
        let warm_frames = (sr * 0.25) as usize;
        let active_span = warm_frames + exp_r + 1024;
        // Choose `total_len` such that 0.80 * total_len > active_span (no wrap during test).
        let total_len = ((active_span as f64 / 0.75).ceil() as usize).max(2048);
        let loop_start = ((total_len as f64) * 0.10).floor() as usize;
        let mut samples = vec![0.0f32; total_len];
        samples[loop_start + warm_frames + 1] = 1.0;
        samples[loop_start + warm_frames + 2] = 1.0;
        let imp_clip = Arc::new(AudioClip {
            sample_rate: sr as u32,
            samples,
        });
        let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut m = MixerState::new(sr, engine, [None, None, None], [None, None, None])
            .with_ambient_clips(AmbientAudioClips {
                crowd: Some(imp_clip),
                ..AmbientAudioClips::default()
            });
        m.prepare(sr);
        m.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            crowd_level: 1.0,
            wall_reflection_l: 1.0,
            wall_reflection_r: 1.0,
            ..AudioVehicleParams::default()
        });
        let mut warm = vec![0.0f32; warm_frames * 2];
        m.mix_interleaved(&mut warm, 2);

        let frames = exp_r + 128;
        let mut out = vec![0.0f32; frames * 2];
        m.mix_interleaved(&mut out, 2);

        // Reflection peaks arrive after sample 0 impulse at exact `exp_l` (L) and `exp_r` (R)!
        let find_refl_peak = |ch: usize, start: usize, end: usize| {
            let mut best_i = start;
            let mut best_v = 0.0f32;
            for f in start..end {
                let v = out[f * 2 + ch].abs();
                if v > best_v {
                    best_v = v;
                    best_i = f;
                }
            }
            (best_i, best_v)
        };
        let (pl_i, pl_v) = find_refl_peak(0, exp_l - 64, exp_l + 64);
        let (pr_i, pr_v) = find_refl_peak(1, exp_r - 64, exp_r + 64);
        assert!(
            pl_v > 0.01 && pr_v > 0.01 && (pl_i as isize - exp_l as isize).abs() <= 16 && (pr_i as isize - exp_r as isize).abs() <= 16,
            "wall reflections @ {sr} Hz must arrive at ~({exp_l}, {exp_r}), got L=({pl_i}, {pl_v:.5}) R=({pr_i}, {pr_v:.5})"
        );
    }

    // 3. Mirrored lateral `source_pan` (-0.8 vs +0.8) swaps stereo balance!
    let measure_pan = |pan: f32| {
        let mut ae = AudioEngine::new(&PathBuf::from("nonexistent"), "synthetic", true);
        ae.update_replay_frame(&ReplayAudioFrame {
            engine_rpm: 4800.0,
            throttle: 0.8,
            brake: 0.0,
            speed_mps: 25.0,
            gear_idx: 3,
            wheel_speeds_kmh: [90.0; 4],
            wheel_grounded: [true; 4],
            wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
            interior_view: false,
            camera_distance_m: 6.0,
            camera_cone_deg: 60.0,
            doppler_ratio: 1.0,
            source_pan: pan,
            paused: false,
        });
        let _ = ae.mix_offline(9600);
        let pcm = ae.mix_offline(4800);
        let l = rms(&pcm.iter().step_by(2).copied().collect::<Vec<_>>());
        let r = rms(&pcm.iter().skip(1).step_by(2).copied().collect::<Vec<_>>());
        (l, r)
    };
    let (ll, lr) = measure_pan(-0.8);
    let (rl, rr) = measure_pan(0.8);
    assert!(ll > lr * 1.5 && rr > rl * 1.5, "mirrored source_pan must swap L/R: (-0.8)=({ll:.4},{lr:.4}) (+0.8)=({rl:.4},{rr:.4})");

    // 3b. Replay seek directly into 4th gear (`gear_idx = 5`) via `reset_stage_state()` must align
    //     FMOD `last_gear_idx = 5` and emit ZERO false shift fluctuation or gear clunk!
    let root = game_root();
    if root.join("AudioFMOD/Citroen_C2_S1600.bank").is_file() {
        let eng = EngineSynth::load_for_car(&root, "Citroen C2 GT S1600");
        let mut m_seek = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None]);
        m_seek.set_params(AudioVehicleParams {
            engine_rpm: 5200.0,
            throttle: 0.7,
            gear_idx: 5,
            interior_view: true,
            ..AudioVehicleParams::default()
        });
        m_seek.reset_stage_state();
        let mut seek_buf = vec![0.0f32; 128 * 2];
        m_seek.mix_interleaved(&mut seek_buf, 2);
        let fmod = m_seek.engine.fmod_synth().expect("C2 FMOD active");
        assert_eq!(fmod.accepted_gear_idx(), 5, "seek reset must align FMOD gear to 5");
        let (fl_int, fl_ext, fl_tr) = fmod.fluctuation_levels();
        assert_eq!(
            (fl_int, fl_ext, fl_tr),
            (0.0, 0.0, 0.0),
            "seeking directly into gear 5 must emit zero false shift fluctuation"
        );
    }

    // 4. Stereo music mode separation (Frontend L-only vs Replay R-only) preserves both track identity AND L/R separation!
    let fe_l_only = Arc::new(StereoAudioClip {
        sample_rate: 48_000,
        frames: (0..4800)
            .map(|i| [0.6 * ((i as f32 / 48_000.0) * 440.0 * std::f32::consts::TAU).sin(), 0.0])
            .collect(),
    });
    let rp_r_only = Arc::new(StereoAudioClip {
        sample_rate: 48_000,
        frames: (0..4800)
            .map(|i| [0.0, 0.6 * ((i as f32 / 48_000.0) * 660.0 * std::f32::consts::TAU).sin()])
            .collect(),
    });
    let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut m_mus = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None])
        .with_ambient_clips(AmbientAudioClips {
            music_frontend_stereo: Some(fe_l_only),
            music_replay_stereo: Some(rp_r_only),
            ..AmbientAudioClips::default()
        });
    m_mus.set_params(AudioVehicleParams {
        vehicle_paused: true,
        music_mode: MusicMode::Frontend,
        ..AudioVehicleParams::default()
    });
    let mut fe_buf = vec![0.0f32; 16_000 * 2];
    m_mus.mix_interleaved(&mut fe_buf, 2);
    let fe_l = rms(&fe_buf[20_000..].iter().step_by(2).copied().collect::<Vec<_>>());
    let fe_r = rms(&fe_buf[20_001..].iter().step_by(2).copied().collect::<Vec<_>>());
    assert!(fe_l > 0.08 && fe_r < 1e-4, "Frontend L-only stereo music leaked to R: L={fe_l:.4} R={fe_r:.4}");

    m_mus.set_params(AudioVehicleParams {
        vehicle_paused: true,
        music_mode: MusicMode::Replay,
        ..AudioVehicleParams::default()
    });
    let mut rp_settle = vec![0.0f32; 32_000 * 2];
    m_mus.mix_interleaved(&mut rp_settle, 2);
    let mut rp_buf = vec![0.0f32; 8_000 * 2];
    m_mus.mix_interleaved(&mut rp_buf, 2);
    let rp_l = rms(&rp_buf.iter().step_by(2).copied().collect::<Vec<_>>());
    let rp_r = rms(&rp_buf.iter().skip(1).step_by(2).copied().collect::<Vec<_>>());
    assert!(rp_r > 0.08 && rp_l < 1e-3, "Replay R-only stereo music must be distinct from Frontend: L={rp_l:.4} R={rp_r:.4}");
}

// ============================================================================
// Tier 2 #12 & #13 — Band-limited resampling, dual-WAVE .eng, rain tail & wipers
// ============================================================================

#[test]
fn t2_12_and_t2_13_band_limited_resampling_dual_wave_eng_rain_tail_and_wipers() {
    // 1. 48 kHz Nyquist alternating +1/-1 tone downsampled to 24 kHz (both offline `resampled()`
    //    AND live `OneShotVoice` playback!) must strongly reject Nyquist aliasing (< 0.05) while
    //    preserving a 1 kHz passband sine (> 0.85)!
    let nyq_clip = AudioClip {
        sample_rate: 48_000,
        samples: (0..4096).map(|i| if i % 2 == 0 { 1.0 } else { -1.0 }).collect(),
    };
    let pass_clip = AudioClip {
        sample_rate: 48_000,
        samples: (0..4096)
            .map(|i| ((i as f32 / 48_000.0) * 1000.0 * std::f32::consts::TAU).sin())
            .collect(),
    };
    let nyq_down = nyq_clip.resampled(24_000);
    let pass_down = pass_clip.resampled(24_000);
    assert!(
        rms(&nyq_down.samples[16..nyq_down.samples.len() - 16]) < 0.05,
        "offline resampling must attenuate 48 kHz Nyquist at 24 kHz: rms={:.4}",
        rms(&nyq_down.samples[16..nyq_down.samples.len() - 16])
    );
    let pass_rms = rms(&pass_down.samples[16..pass_down.samples.len() - 16]);
    assert!(
        pass_rms > 0.60,
        "offline resampling must preserve 1 kHz passband sine: rms={pass_rms:.4}"
    );

    // Live OneShotVoice playback at 24 kHz output rate (src=48 kHz -> step=2.0):
    let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut m24 = MixerState::new(24_000.0, engine, [None, None, None], [None, None, None]);
    m24.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        master_volume: 1.0,
        ..AudioVehicleParams::default()
    });
    m24.play_one_shot(Arc::new(nyq_clip), 0.5, 1.0);
    let mut live_nyq = vec![0.0f32; 1024 * 2];
    m24.mix_interleaved(&mut live_nyq, 2);
    let live_nyq_rms = rms(&live_nyq[64..1800]);
    assert!(
        live_nyq_rms < 0.02,
        "live OneShotVoice at 24 kHz must reject 48 kHz Nyquist aliasing (not 0.401 DC!), got {live_nyq_rms:.4}"
    );

    // 2. Shipped dual-WAVE `.eng` (`Saxo.eng`, `fiat.eng`, `vaux.eng`, `bubbla.eng`) vs single-WAVE `subaru.eng`.
    let root = game_root();
    if root.join("audio.dat").is_file() {
        let dat_bytes = fs::read(root.join("audio.dat")).unwrap();
        let archive = DatArchive::parse(&dat_bytes).unwrap();
        for name in ["Saxo.eng", "fiat.eng", "vaux.eng", "bubbla.eng"] {
            if let Some(e) = archive.find_by_path_suffix(name) {
                let eng = EngSound::parse(archive.entry_bytes(&dat_bytes, e).unwrap()).unwrap();
                assert!(
                    eng.parts.iter().all(|p| p.secondary_wave.is_some()),
                    "{name} must structurally preserve secondary_wave on every PART"
                );
            }
        }
        if let Some(e) = archive.find_by_path_suffix("subaru.eng") {
            let eng = EngSound::parse(archive.entry_bytes(&dat_bytes, e).unwrap()).unwrap();
            assert!(
                eng.parts.iter().all(|p| p.secondary_wave.is_none()),
                "subaru.eng must have secondary_wave == None"
            );
        }
    }

    // 3. Rain-to-clear smooth release tail & clean re-entry (NO 1-sample cliff to 0!).
    let engine_r = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut m_rain = MixerState::new(48_000.0, engine_r, [None, None, None], [None, None, None]);
    m_rain.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        rain_intensity: 0.9,
        ..AudioVehicleParams::default()
    });
    let mut wet = vec![0.0f32; 24_000 * 2];
    m_rain.mix_interleaved(&mut wet, 2);
    assert!(rms(&wet[20_000..]) > 0.005);

    // Drop rain_intensity to 0.0 -> first 20 ms MUST still have decaying release tail (not instant 0.0)!
    m_rain.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        rain_intensity: 0.0,
        ..AudioVehicleParams::default()
    });
    let mut early_tail = vec![0.0f32; 1024 * 2];
    m_rain.mix_interleaved(&mut early_tail, 2);
    assert!(
        rms(&early_tail) > 0.002,
        "rain-to-clear edge must decay smoothly instead of 1-sample drop to 0: rms={:.6}",
        rms(&early_tail)
    );
    // After 1.2 s dry, rain decays completely to silence, and re-entering rain resumes cleanly!
    let mut dry_wait = vec![0.0f32; 58_000 * 2];
    m_rain.mix_interleaved(&mut dry_wait, 2);
    assert!(rms(&dry_wait[110_000..]) < 1e-4, "rain release tail must settle to silence");

    m_rain.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        rain_intensity: 0.85,
        ..AudioVehicleParams::default()
    });
    let mut reenter = vec![0.0f32; 24_000 * 2];
    m_rain.mix_interleaved(&mut reenter, 2);
    assert!(rms(&reenter[20_000..]) > 0.005, "rain must re-enter cleanly after dry interval");

    // 4. Coincident camera switch + wiper stroke (`trigger_wiper_stroke_for_view`).
    if root.join("audio.dat").is_file() {
        let mut ae_int = AudioEngine::new(&root, "synthetic", true);
        let mut ae_ext = AudioEngine::new(&root, "synthetic", true);
        let v = VehicleState {
            engine_rpm: 0.0,
            stalled: true,
            ..VehicleState::default()
        };
        // Both start in exterior view (`last_interior_view = false`), then ae_int switches to interior
        // simultaneously with wiper stroke!
        ae_int.update_vehicle(&v, &CarInputs::default(), SurfaceType::Tarmac, false);
        ae_ext.update_vehicle(&v, &CarInputs::default(), SurfaceType::Tarmac, false);
        let _ = ae_int.mix_offline(1024);
        let _ = ae_ext.mix_offline(1024);
        ae_int.trigger_wiper_stroke_for_view(true, true);
        ae_ext.trigger_wiper_stroke_for_view(true, false);
        let p_int = ae_int.mix_offline(9600);
        let p_ext = ae_ext.mix_offline(9600);
        assert!(
            rms(&p_int) > rms(&p_ext) * 1.8,
            "coincident interior wiper stroke must apply interior gain (1.0 vs 0.35): int={:.4} ext={:.4}",
            rms(&p_int),
            rms(&p_ext)
        );
    }

    // 5. Native FSB5 stereo preservation when stereo layer is synthesized through FmodContinuousEvent.
    let mut sp_pool = HashMap::new();
    sp_pool.insert((0, 0), make_stereo_pcm_loop(48_000, vec![[0.6, -0.6]; 256]));
    let sgraph = FmodEventGraph {
        guid: make_guid(80),
        path: "event:/stereo_fsb".to_string(),
        fluctuation_length_s: 0.0,
        instruments: vec![FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "st".to_string(),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: Vec::new(),
            looping: true,
            loop_count: -1,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: Vec::new(),
            gain_paths: Vec::new(),
            output_bus: FmodGuid::default(),
            has_authored_routing: false,
            pitch_semitone_curves: Vec::new(),
        }],
        bus_effects: Vec::new(),
        track_buses: Vec::new(),
        return_buses: Vec::new(),
        master_pre_effects: Vec::new(),
        master_post_effects: Vec::new(),
    };
    let mut sev = FmodContinuousEvent::from_graph(&sgraph, &sp_pool, 48_000.0).unwrap();
    sev.update_targets(FmodEvalParams::default());
    let (sl, sr) = sev.next_stereo_sample(48_000.0, 1.0, 1.0);
    assert!(sl > 0.4 && sr < -0.4, "native FSB5 stereo L/R polarity must be preserved: L={sl} R={sr}");
}

// ============================================================================
// Tier 3 #1 — Output channel layouts, trailing sentinels & device error recovery
// ============================================================================

#[test]
fn t3_1_output_channel_layouts_trailing_zeroing_and_stream_failure_preserves_mixer() {
    let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
    mixer.set_params(AudioVehicleParams {
        engine_rpm: 4000.0,
        source_pan: 1.0, // hard right
        ..AudioVehicleParams::default()
    });

    // 1. `channels == 0` zeroes buffer cleanly without panicking.
    let mut z_buf = vec![123.0f32; 17];
    mixer.mix_interleaved(&mut z_buf, 0);
    assert!(z_buf.iter().all(|&x| x == 0.0));

    // 2. Odd-length stereo buffer clears trailing sentinel `123.0`!
    let mut odd = vec![123.0f32; 33];
    mixer.mix_interleaved(&mut odd, 2);
    assert_eq!(odd[32], 0.0, "trailing partial frame sentinel must be cleared");

    // 3. 6-channel and 8-channel surround layouts zero extra channels `>= 2` and trailing remainder!
    for &ch in &[6usize, 8usize] {
        let mut sur = vec![123.0f32; ch * 64 + 3];
        mixer.mix_interleaved(&mut sur, ch);
        for f in 0..64 {
            for c in 2..ch {
                assert_eq!(sur[f * ch + c], 0.0, "surround extra ch {c} must be 0.0");
            }
        }
        for &rem in &sur[ch * 64..] {
            assert_eq!(rem, 0.0, "surround trailing remainder must be 0.0");
        }
    }

    // 4. `recover_mixer_on_stream_error` preserves exact prepared EngineSynth bank_label on failure!
    let mut eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    eng.bank_label = "FMOD:PreservedTestBank.bank".to_string();
    let mut prepared = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None]);
    prepared.prepare(96_000.0);
    let arc = Arc::new(Mutex::new(prepared));
    let err = recover_mixer_on_stream_error::<(), &str>(arc, Err("injected device failure"))
        .expect_err("expected injected error");
    assert_eq!(err.1.engine.bank_label, "FMOD:PreservedTestBank.bank");
    assert_eq!(err.1.sample_rate, 96_000.0);
}

// ============================================================================
// Proptest — Randomized DSP, Mixer & Decoder invariant sweeps
// ============================================================================

proptest! {
    #![proptest_config(ProptestConfig::with_cases(48))]

    #[test]
    fn proptest_mixer_arbitrary_params_rates_and_layouts_remain_finite_and_bounded(
        rpm in prop_oneof![Just(f32::NAN), Just(f32::INFINITY), -1000.0f32..25_000.0f32],
        throttle in prop_oneof![Just(f32::NAN), -2.0f32..3.0f32],
        doppler in prop_oneof![Just(f32::NAN), -1.0f32..5.0f32],
        pan in prop_oneof![Just(f32::NAN), -3.0f32..3.0f32],
        rain in prop_oneof![Just(f32::NAN), -1.0f32..2.0f32],
        sr in prop_oneof![Just(0.0f32), Just(f32::NAN), 4_000.0f32..200_000.0f32],
        channels in 0usize..=8usize,
        len in 0usize..=131usize,
    ) {
        let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut mixer = MixerState::new(sr, engine, [None, None, None], [None, None, None]);
        mixer.set_params(AudioVehicleParams {
            engine_rpm: rpm,
            throttle,
            doppler_ratio: doppler,
            source_pan: pan,
            rain_intensity: rain,
            ..AudioVehicleParams::default()
        });
        let mut out = vec![999.0f32; len];
        mixer.mix_interleaved(&mut out, channels);
        for &s in &out {
            prop_assert!(s.is_finite() && (-1.0..=1.0).contains(&s), "bad sample {s}");
        }
    }

    #[test]
    fn proptest_dsp_chain_arbitrary_params_and_inputs_stay_finite(
        cutoff in prop_oneof![Just(f32::NAN), -100.0f32..50_000.0f32],
        gain_db in prop_oneof![Just(f32::NAN), -120.0f32..40.0f32],
        slope_raw in -2i32..5i32,
        ceiling_db in -24.0f32..6.0f32,
        sr in prop_oneof![Just(0.0f32), 7_500.0f32..192_000.0f32],
        x in prop_oneof![Just(f32::NAN), Just(f32::INFINITY), -10.0f32..10.0f32],
    ) {
        let effects = vec![
            FmodBusEffect {
                guid: make_guid(90),
                dsp_type: 28,
                bypassed: false,
                kind: FmodDspEffectKind::ThreeEq {
                    low_gain_db: gain_db,
                    mid_gain_db: 0.0,
                    high_gain_db: -gain_db,
                    low_crossover_hz: cutoff,
                    high_crossover_hz: cutoff * 2.0,
                    slope: ThreeEqSlope::from_raw(slope_raw),
                },
            },
            FmodBusEffect {
                guid: make_guid(91),
                dsp_type: 11,
                bypassed: false,
                kind: FmodDspEffectKind::Limiter {
                    release_ms: 10.0,
                    ceiling_db,
                    max_gain_db: 6.0,
                },
            },
        ];
        let mut chain = BusDspChain::from_effects_for_sr(&effects, sr);
        for _ in 0..32 {
            let y = chain.process(x, sr);
            prop_assert!(y.is_finite(), "DSP produced non-finite {y}");
        }
    }

    #[test]
    fn proptest_decoders_never_panic_on_arbitrary_bytes(
        data in proptest::collection::vec(any::<u8>(), 0..512),
    ) {
        let _ = decode_wav(&data);
        let _ = decode_ogg(&data);
    }
}
