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
use rbr_audio::{
    AudioEngine, ReplayAudioFrame, U16_SILENCE, mix_into_i16_zero_alloc, mix_into_u16_zero_alloc,
    open_stream_with, recover_mixer_on_stream_error,
};
use rbr_formats::bnk::DecodedFsb5Sample;
use rbr_formats::dat::DatArchive;
use rbr_formats::eng::EngSound;
use rbr_formats::fmod_studio::{
    FmodBusEffect, FmodBusNode, FmodBusOp, FmodDspEffectKind, FmodEventGraph, FmodGuid,
    FmodLayerInstrument, FmodSampleRef, FmodSendRoute, FmodStudioProject, ResolvedFmodBank,
    ThreeEqSlope, resolve_fmod_bank_for_car_slot,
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
                param_curves: Vec::new(),
            }],
        ),
        (
            "HighpassSimple",
            vec![FmodBusEffect {
                guid: make_guid(2),
                dsp_type: 26,
                bypassed: false,
                kind: FmodDspEffectKind::HighpassSimple { cutoff_hz: 240.0 },
                param_curves: Vec::new(),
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
                param_curves: Vec::new(),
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
                param_curves: Vec::new(),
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
                    linked: true,
                },
                param_curves: Vec::new(),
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
                    linked: false,
                },
                param_curves: Vec::new(),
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
                param_curves: Vec::new(),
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
                param_curves: Vec::new(),
            }],
        ),
        (
            "ConvolutionReverb",
            vec![FmodBusEffect {
                guid: make_guid(9),
                dsp_type: 32,
                bypassed: false,
                kind: FmodDspEffectKind::ConvolutionReverb {
                    ir_bytes_len: 2 + 128 * 2,
                    ir: Some(Arc::new(rbr_formats::fmod_studio::FmodConvolutionIr {
                        channels: 1,
                        pcm_i16: (0..128)
                            .map(|k| {
                                let env = (-(k as f32) / 32.0).exp();
                                (env * 16_000.0 * ((k as f32 * 0.31).cos())).round() as i16
                            })
                            .collect(),
                    })),
                    wet_db: -6.0,
                    dry_db: 0.0,
                    linked: true,
                    wet_db_curves: Vec::new(),
                },
                param_curves: Vec::new(),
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

        // Chained mixed-rate Ogg (`first1.ogg` mono speech + `ba.ogg` stereo music): MUST ALWAYS
        // execute when `out/rbr_game` is present and preserve EVERY frame (no Lewton chained granule
        // tail truncation!).
        let speech_ogg = root.join("Audio/Speech/Number/first1.ogg");
        assert!(
            speech_ogg.is_file(),
            "expected shipped speech fixture at {}",
            speech_ogg.display()
        );
        let ogg_a = fs::read(&speech_ogg).unwrap();
        let ba_ogg_start = ba_raw
            .windows(4)
            .position(|w| w == b"OggS")
            .expect("ba.ogg OggS header");
        // Cut `ba.ogg` cleanly at a real OggS page boundary after >= 3 pages so segment B is a valid
        // standalone short stream (matching Sol's exact 8 kHz + 44.1 kHz mixed-rate probe!).
        let ba_clean = &ba_raw[ba_ogg_start..];
        let mut page_starts = Vec::new();
        let mut pos = 0usize;
        while pos + 27 <= ba_clean.len() && &ba_clean[pos..pos + 4] == b"OggS" {
            page_starts.push(pos);
            let nseg = usize::from(ba_clean[pos + 26]);
            if pos + 27 + nseg > ba_clean.len() {
                break;
            }
            let body: usize = ba_clean[pos + 27..pos + 27 + nseg]
                .iter()
                .map(|&b| usize::from(b))
                .sum();
            pos += 27 + nseg + body;
            if page_starts.len() >= 8 {
                break;
            }
        }
        let ogg_b = &ba_clean[..pos];
        let da = decode_ogg_stereo(&ogg_a).expect("speech ogg decodes");
        let db = decode_ogg_stereo(ogg_b).expect("ba.ogg prefix decodes");
        let mut chained = ogg_a.clone();
        chained.extend_from_slice(ogg_b);
        let dc = decode_ogg_stereo(&chained).expect("mixed-rate chained Ogg decodes");
        let expected_frames = da.frames.len()
            + if db.sample_rate == da.sample_rate {
                db.frames.len()
            } else {
                db.resampled(da.sample_rate).frames.len()
            };
        assert!(
            (dc.frames.len() as isize - expected_frames as isize).abs() <= 2,
            "mixed-rate chained Ogg lost tail samples: expected={expected_frames} got={}",
            dc.frames.len()
        );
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
            probability_pct: 100.0,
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
                    param_seek_speeds: Vec::new(),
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

    // B. `loop_count == 2` (`fmodstudio.dll!0x1800f762a..0x1800f5e85`, `A3b-O6-1`): 2 repeats
    // AFTER Play #1 = 3 finite plays = 384 samples -> active at 200 & 300, silent at 400!
    let mut ev2 = make_event(2, single_ref.clone(), &pool);
    ev2.fluctuation = 0.8;
    ev2.update_targets(open);
    let mut out2 = Vec::with_capacity(512);
    for _ in 0..512 {
        out2.push(ev2.next_stereo_sample(48_000.0, 0.25, 1.0).0);
    }
    assert!(out2[200] > 0.5, "loop_count=2 must still play during 2nd pass (sample 200)");
    assert!(out2[300] > 0.5, "loop_count=2 must still play during 3rd pass (sample 300)");
    assert_eq!(out2[400], 0.0, "loop_count=2 must silence after 3rd pass (sample 400)");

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
                probability_pct: 100.0,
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
                probability_pct: 100.0,
            },
        ],
        bus_effects: Vec::new(),
        track_buses: vec![
            FmodBusNode {
                guid: g_track0,
                pre_ops: Vec::new(),
                pre_effects: Vec::new(),
                pre_sends: vec![FmodSendRoute {
                    target_bus: g_return0,
                    level_db: 0.0,
                    volume_db_curves: Vec::new(),
                }],
                volume_db: -80.0, // DRY MUTED!
                volume_db_curves: Vec::new(),
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            },
            FmodBusNode {
                guid: g_track2,
                pre_ops: Vec::new(),
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: -80.0, // MUTED WITH NO SENDS!
                volume_db_curves: Vec::new(),
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            },
        ],
        return_buses: vec![FmodBusNode {
            guid: g_return0,
            pre_ops: Vec::new(),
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
                param_curves: Vec::new(),
            }],
            pre_sends: Vec::new(),
            volume_db: 0.0,
            volume_db_curves: Vec::new(),
            post_ops: Vec::new(),
            post_effects: Vec::new(),
            post_sends: Vec::new(),
        }],
        master_pre_effects: Vec::new(),
        master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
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
            param_curves: Vec::new(),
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
                probability_pct: 100.0,
            }],
            bus_effects: Vec::new(),
            track_buses: vec![
                FmodBusNode {
                    guid: g_track0,
                    pre_ops: Vec::new(),
                    pre_effects: if filter_track0 { vec![lp.clone()] } else { vec![] },
                    pre_sends: Vec::new(),
                    volume_db: 0.0,
                    volume_db_curves: Vec::new(),
                    post_ops: Vec::new(),
                    post_effects: Vec::new(),
                    post_sends: Vec::new(),
                },
                FmodBusNode {
                    guid: g_track1,
                    pre_ops: Vec::new(),
                    pre_effects: if filter_track1 { vec![lp] } else { vec![] },
                    pre_sends: Vec::new(),
                    volume_db: 0.0,
                    volume_db_curves: Vec::new(),
                    post_ops: Vec::new(),
                    post_effects: Vec::new(),
                    post_sends: Vec::new(),
                },
            ],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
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
            param_curves: Vec::new(),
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
        param_curves: Vec::new(),
    }]);
    assert!((f24.process(1.0, 48_000.0) - 0.063_096).abs() < 1e-4);
    let mut f80 = BusDspChain::from_effects(&[FmodBusEffect {
        guid: make_guid(62),
        dsp_type: 7,
        bypassed: false,
        kind: FmodDspEffectKind::Fader { gain_db: -80.0 },
        param_curves: Vec::new(),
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
        param_curves: Vec::new(),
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
            linked: false,
        },
        param_curves: Vec::new(),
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
                param_curves: Vec::new(),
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
                param_curves: Vec::new(),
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
            linked: true,
        },
        param_curves: Vec::new(),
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
                    linked: true,
                },
                param_curves: Vec::new(),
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
    // Use `stage_elapsed_s: 1.0` (`[CHUD+0x140] > 0.0`, `A3a-O7-5`) for live `0.0 s` gap.
    m_paused.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        vehicle_paused: false,
        music_mode: MusicMode::Off,
        gravel_debris_rate: 0.0,
        stage_elapsed_s: 1.0,
        ..AudioVehicleParams::default()
    });
    // Pass the 0.5 s silent note (`24_000` frames at 48 kHz), then speech_note MUST play!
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
                probability_pct: 100.0,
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
                probability_pct: 100.0,
            },
        ],
        bus_effects: Vec::new(),
        track_buses: Vec::new(),
        return_buses: Vec::new(),
        master_pre_effects: Vec::new(),
        master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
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

    // 1b. Verify the EXACT same Doppler-gate decoupling THROUGH production `MixerState::mix_interleaved`
    //     (kills any mutation multiplying `engine_params.engine_rpm *= self.smooth_doppler`!).
    let mut m_dop = MixerState::new(
        48_000.0,
        EngineSynth::from_fmod_synth(FmodBankSynth::from_engine_event(
            "DopplerGate.bank".to_string(),
            FmodContinuousEvent::from_graph(&graph, &pool, 48_000.0).unwrap(),
        )),
        [None, None, None],
        [None, None, None],
    );
    m_dop.set_params(AudioVehicleParams {
        engine_rpm: 5000.0,
        doppler_ratio: 1.25,
        interior_view: true,
        master_volume: 1.0,
        ..AudioVehicleParams::default()
    });
    let mut m_warm = vec![0.0f32; 9600 * 2];
    m_dop.mix_interleaved(&mut m_warm, 2);
    let mut m_meas = vec![0.0f32; 4800 * 2];
    m_dop.mix_interleaved(&mut m_meas, 2);
    let m_left: Vec<f32> = m_meas.iter().step_by(2).copied().collect();
    let m_dc = (m_left.iter().sum::<f32>() / m_left.len() as f32).abs();
    assert!(
        m_dc < 0.05 && rms(&m_left) > 0.05,
        "production MixerState must NOT Doppler-shift RPM into [6000,9000] gate: dc={m_dc:.4} rms={:.4}",
        rms(&m_left)
    );

    // 2. High-rate engine-only wall reflection timing (17 ms L / 23 ms R at 48 / 96 / 192 kHz)
    //    AND strict rejection of non-engine crowd audio from the reflection tap (`RBR!0x004b11cc`).
    for &(sr, exp_l, exp_r) in &[
        (48_000.0f32, 816usize, 1104usize),
        (96_000.0, 1632, 2208),
        (192_000.0, 3264, 4416),
    ] {
        // Place a clean 2-sample impulse inside an FMOD engine layer (1:1 sample playback pitch = 1.0!)
        // AND verify the exact same impulse on `ambient_crowd` does NOT echo off trackside walls!
        let warm_frames = (sr * 0.25) as usize;
        let active_span = warm_frames + exp_r + 1024;
        let total_len = ((active_span as f64 / 0.75).ceil() as usize).max(2048);
        let loop_start = ((total_len as f64) * 0.10).floor() as usize;
        let mut samples = vec![0.0f32; total_len];
        samples[loop_start + warm_frames + 1] = 1.0;
        samples[loop_start + warm_frames + 2] = 1.0;

        // (a) Active non-engine ambient impulse (replay exterior `wind.wav`) must produce ZERO reflection echo!
        {
            let imp_clip = Arc::new(AudioClip {
                sample_rate: sr as u32,
                samples: samples.clone(),
            });
            let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
            let mut m = MixerState::new(sr, engine, [None, None, None], [None, None, None])
                .with_ambient_clips(AmbientAudioClips {
                    wind: Some(imp_clip),
                    ..AmbientAudioClips::default()
                });
            m.prepare(sr);
            m.set_params(AudioVehicleParams {
                engine_rpm: 0.0,
                engine_running: false,
                in_replay: true,
                interior_view: false,
                speed_mps: 8.25, // `wp = 0.85 + 8.25 / 55.0 == 1.0` exact 1:1 playback rate
                camera_distance_m: 120.0,
                wind_ambient: 1.0,
                wall_reflection_l: 1.0,
                wall_reflection_r: 1.0,
                ..AudioVehicleParams::default()
            });
            let mut warm = vec![0.0f32; warm_frames * 2];
            m.mix_interleaved(&mut warm, 2);
            let mut out = vec![0.0f32; (exp_r + 128) * 2];
            m.mix_interleaved(&mut out, 2);
            let direct_peak = out[..128 * 2].iter().fold(0.0f32, |a, &x| a.max(x.abs()));
            assert!(
                direct_peak > 1e-3,
                "RA-7 precondition: non-engine wind impulse must actually fire @ {sr} Hz (peak={direct_peak:.6})"
            );
            let refl_peak = out[(exp_l - 64) * 2..(exp_r + 64) * 2]
                .iter()
                .fold(0.0f32, |a, &x| a.max(x.abs()));
            assert!(
                refl_peak < 1e-6,
                "RA-7: ambient wind audio must NOT reflect off trackside walls @ {sr} Hz (got {refl_peak:.6})"
            );
        }

        // (b) Engine impulse arrives at exact `exp_l` (L) and `exp_r` (R) across 48/96/192 kHz!
        let eng_samples = {
            // `EngLayer::from_part` sets `loop_start = 0.15 * n`, `loop_end = 0.85 * n`,
            // `phase` starts at `loop_start`, and `target_rpm == part.rpm` gives exact 1:1 pitch.
            let n = ((active_span as f64 / 0.65).ceil() as usize).max(4096);
            let ls = ((n as f64) * 0.15).floor() as usize;
            let mut s = vec![0.0f32; n];
            s[ls + warm_frames + 1] = 1.0;
            s[ls + warm_frames + 2] = 1.0;
            s
        };
        let eng_sound = rbr_formats::eng::EngSound {
            version: 2,
            parts: vec![rbr_formats::eng::EngPart {
                rpm: 1100.0,
                load: 100,
                sample_rate: sr as u32,
                samples: eng_samples,
                grain_cycles: Vec::new(),
                grain_offsets: Vec::new(),
                secondary_wave: None,
            }],
            trailing_curve_a: Vec::new(),
            trailing_curve_b: Vec::new(),
        };
        let engine = EngineSynth::from_eng("imp.eng".to_string(), &eng_sound, None);
        let mut m = MixerState::new(sr, engine, [None, None, None], [None, None, None]);
        m.prepare(sr);
        m.set_params(AudioVehicleParams {
            engine_rpm: 1100.0,
            throttle: 1.0,
            engine_running: true,
            interior_view: false,
            wind_ambient: 0.0,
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
        // Retail `RBR!0x004b0e42..0x004b0ebe -> 0x004ac8c0` (`A3a-O5-1`): camera modes `0..=8` use
        // `cam_scale = 1.0`, yielding clear reflection arrival peaks at exact `(1632, 2208)` taps.
        assert!(
            pl_v > 0.0005 && pr_v > 0.0005 && (pl_i as isize - exp_l as isize).abs() <= 16 && (pr_i as isize - exp_r as isize).abs() <= 16,
            "engine wall reflections @ {sr} Hz must arrive at ~({exp_l}, {exp_r}), got L=({pl_i}, {pl_v:.5}) R=({pr_i}, {pr_v:.5})"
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
            wheel_pans: [pan; 4],
            paused: false,
            has_turbo: false,
            all_wheels_offroad: false,
            ..ReplayAudioFrame::default()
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
            probability_pct: 100.0,
        }],
        bus_effects: Vec::new(),
        track_buses: Vec::new(),
        return_buses: Vec::new(),
        master_pre_effects: Vec::new(),
        master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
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

    // 5. >512-channel I16 & U16 conversion preserves frame 0 (matching F32) + consistent U16_SILENCE!
    let mut m_f32 = MixerState::new(
        48_000.0,
        EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic"),
        [None, None, None],
        [None, None, None],
    );
    let mut m_i16 = MixerState::new(
        48_000.0,
        EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic"),
        [None, None, None],
        [None, None, None],
    );
    let mut m_u16 = MixerState::new(
        48_000.0,
        EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic"),
        [None, None, None],
        [None, None, None],
    );
    let loud_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.8; 64],
    });
    for m in [&mut m_f32, &mut m_i16, &mut m_u16] {
        m.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            master_volume: 1.0,
            ..AudioVehicleParams::default()
        });
        m.play_one_shot(Arc::clone(&loud_clip), 0.7, 1.0);
    }
    let mut f32_513 = vec![99.0f32; 513 + 7];
    let mut i16_513 = vec![99i16; 513 + 7];
    let mut u16_513 = vec![99u16; 513 + 7];
    m_f32.mix_interleaved(&mut f32_513, 513);
    mix_into_i16_zero_alloc(&mut m_i16, &mut i16_513, 513);
    mix_into_u16_zero_alloc(&mut m_u16, &mut u16_513, 513);
    assert!(f32_513[0].abs() > 0.2);
    assert!(
        i16_513[0].abs() > 5000,
        "513-channel I16 must preserve complete frame 0 (not zeroed!), got {}",
        i16_513[0]
    );
    assert!(
        (i32::from(u16_513[0]) - i32::from(U16_SILENCE)).abs() > 5000,
        "513-channel U16 must preserve complete frame 0, got {}",
        u16_513[0]
    );
    assert!(i16_513[2..].iter().all(|&s| s == 0));
    assert!(u16_513[2..].iter().all(|&s| s == U16_SILENCE));

    let mut u16_zero_ch = vec![0u16; 8];
    mix_into_u16_zero_alloc(&mut m_u16, &mut u16_zero_ch, 0);
    assert!(u16_zero_ch.iter().all(|&s| s == U16_SILENCE));

    // 6. `open_stream_with` exercises real closure ownership drop on BOTH build AND play failure!
    struct HeldStream {
        _cb: Arc<Mutex<MixerState>>,
    }
    let make_tagged_mixer = || {
        let mut e = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        e.bank_label = "FMOD:PlayFailBank.bank".to_string();
        MixerState::new(48_000.0, e, [None, None, None], [None, None, None])
    };
    let build_err = open_stream_with(
        make_tagged_mixer(),
        96_000,
        |_cb| Err::<HeldStream, _>("injected build failure"),
        |_s| Ok::<(), &str>(()),
    )
    .err()
    .expect("build failure must return Err");
    assert_eq!(build_err.1.engine.bank_label, "FMOD:PlayFailBank.bank");
    assert_eq!(build_err.1.sample_rate, 96_000.0);

    let play_err = open_stream_with(
        make_tagged_mixer(),
        88_200,
        |cb| Ok::<_, &str>(HeldStream { _cb: cb }),
        |_s| Err::<(), _>("injected play failure"),
    )
    .err()
    .expect("play failure must drop stream closure and recover prepared mixer");
    assert_eq!(play_err.1.engine.bank_label, "FMOD:PlayFailBank.bank");
    assert_eq!(play_err.1.sample_rate, 88_200.0);
}

// ============================================================================
// Round 2 Adversarial Sign-Off Regressions & Mutation-Killing Integration Suite
// ============================================================================

#[test]
fn r2_3_discrete_fmod_stereo_bus_dsp_reverb_view_pause_and_unclamped_master_volume() {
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
    let (mut synth, _, oneshots) = FmodBankSynth::load(&root, &resolved).expect("load C2");
    assert!(
        synth.discrete_dsp_stage_count() > 0,
        "C2 discrete gear_int runtime must compile active bus DSP (reverb)"
    );

    // 1. Trigger C2 interior upshift `1 -> 2` ("C2 gear" stereo sample + active reverb) with engine paused
    //    so ONLY the discrete gear runtime contributes!
    let p_int_silent_eng = AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        starter_active: false,
        interior_view: true,
        gear_idx: 2,
        ..AudioVehicleParams::default()
    };
    // Warm interior view crossfade first (no shift yet: align gear to 2).
    synth.reset_with_gear(2);
    for _ in 0..8000 {
        let _ = synth.next_stereo_sample(&p_int_silent_eng, 48_000.0, 1.0);
    }
    assert!(synth.trigger_gear_shift(true, 1, 2, 0.25));
    let mut left = Vec::with_capacity(48_000);
    let mut right = Vec::with_capacity(48_000);
    for _ in 0..48_000 {
        let (l, r) = synth.next_stereo_sample(&p_int_silent_eng, 48_000.0, 1.0);
        left.push(l);
        right.push(r);
    }
    let diff: Vec<f32> = left.iter().zip(&right).map(|(l, r)| l - r).collect();
    let stereo_diff_rms = rms(&diff[..12_000]);
    assert!(
        stereo_diff_rms > 1e-6,
        "C2 gear_int must preserve native FSB5 stereo L/R separation (native L-R is ~5.5e-5, got {stereo_diff_rms:.7})"
    );
    // Also verify synthetic FmodDiscreteRuntime preserves strong `[+0.8, -0.8]` stereo + track DSP!
    {
        let mut dpool = HashMap::new();
        dpool.insert((0, 0), make_stereo_pcm_loop(48_000, vec![[0.8, -0.8]; 64]));
        let g_tr = make_guid(140);
        let dgraph = FmodEventGraph {
            guid: make_guid(141),
            path: "event:/gear_int".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "stereo_hit".to_string(),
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
                output_bus: g_tr,
                has_authored_routing: true,
                pitch_semitone_curves: Vec::new(),
                probability_pct: 100.0,
            }],
            bus_effects: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: g_tr,
                pre_ops: vec![FmodBusOp::Dsp(FmodBusEffect {
                    guid: make_guid(142),
                    dsp_type: 6,
                    bypassed: false,
                    kind: FmodDspEffectKind::Echo {
                        delay_ms: 10.0,
                        feedback_pct: 0.0,
                        dry_db: 0.0,
                        wet_db: 0.0,
                    },
                    param_curves: Vec::new(),
                })],
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: Vec::new(),
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut drt = rbr_audio::FmodDiscreteRuntime::from_graph(&dgraph, &dpool, 48_000.0).unwrap();
        assert!(drt.trigger(&FmodEvalParams::default(), 0.5, 1.0));
        let mut out_l = Vec::with_capacity(600);
        let mut out_r = Vec::with_capacity(600);
        for _ in 0..600 {
            let (l, r) = drt.next_stereo_sample(48_000.0, 1.0);
            out_l.push(l);
            out_r.push(r);
        }
        assert!(out_l[0] > 0.7 && out_r[0] < -0.7, "discrete runtime must preserve stereo polarity");
        assert!(
            out_l[480] > 0.7 && out_r[480] < -0.7,
            "discrete runtime must execute track Echo DSP at sample 480 (L={}, R={})",
            out_l[480],
            out_r[480]
        );
    }
    // Verify C2's authored `gear_int` track `SfxReverb` (`wet_db=-10 dB`, `early_late_mix_pct=0%`,
    // `dry_db=0 dB`) AND its live `PRPS` `pid=1008` `low_shelf_gain_db` curve (`-10.5 dB` @ 0 RPM ->
    // `+10.0 dB` @ 7500 RPM): active reverb boosts wet+dry RMS above dry-only at 0 RPM, and
    // raising `engine_rpm` to 7500 RPM increases wet reverb RMS measurably via live `BEFX` automation!
    if let DiscreteEventOutcome::Triggered(v) = oneshots.eval_gear_shift(true, 1, 2, 0.25) {
        let dry_len = v[0].clip.samples.len().min(left.len());
        let dry_ref_rms = rms(&v[0].clip.samples[..dry_len]) * (v[0].gain / 0.55) * 0.85 * 0.62;
        let wet_rms_0 = rms(&left[..dry_len]);
        assert!(
            wet_rms_0 > dry_ref_rms * 1.05,
            "C2 gear_int track SfxReverb must boost wet+dry RMS above dry-only ({dry_ref_rms:.5}), got {wet_rms_0:.5}"
        );
        let mut synth_hi = FmodBankSynth::load(&root, &resolved).unwrap().0;
        let p_int_hi = AudioVehicleParams {
            engine_rpm: 7500.0,
            ..p_int_silent_eng
        };
        synth_hi.reset_with_gear(2);
        for _ in 0..8000 {
            let _ = synth_hi.next_stereo_sample(&p_int_hi, 48_000.0, 1.0);
        }
        assert!(synth_hi.trigger_gear_shift(true, 1, 2, 0.25));
        let mut left_hi = Vec::with_capacity(dry_len);
        for _ in 0..dry_len {
            let (l, _) = synth_hi.next_stereo_sample(&p_int_hi, 48_000.0, 1.0);
            left_hi.push(l);
        }
        let wet_rms_hi = rms(&left_hi);
        assert!(
            wet_rms_hi > wet_rms_0 * 1.15,
            "RA-5: C2 gear_int SfxReverb pid=1008 low_shelf curve (+10 dB @ 7500 RPM vs -10.5 dB @ 0 RPM) must boost wet RMS: 7500={wet_rms_hi:.5} vs 0={wet_rms_0:.5}"
        );
    }

    // 2. View-specific pause lifetime (`0x14000a4f0`): trigger interior gear shift, switch to
    //    exterior view and dwell 30,000 samples -> interior discrete runtime MUST stay paused & active!
    let mut synth_pause = FmodBankSynth::load(&root, &resolved).unwrap().0;
    synth_pause.reset_with_gear(2);
    for _ in 0..8000 {
        let _ = synth_pause.next_stereo_sample(&p_int_silent_eng, 48_000.0, 1.0);
    }
    assert!(synth_pause.trigger_gear_shift(true, 1, 2, 0.25));
    assert!(synth_pause.is_discrete_int_active());
    let p_ext_silent = AudioVehicleParams {
        interior_view: false,
        ..p_int_silent_eng
    };
    for _ in 0..30_000 {
        let _ = synth_pause.next_stereo_sample(&p_ext_silent, 48_000.0, 1.0);
    }
    assert!(
        synth_pause.is_discrete_int_active(),
        "interior discrete event must pause/freeze while exterior view is active (`0x14000a4f0`)"
    );

    // 3. Unclamped `masterVolume = 3.0` (`0x14000b430` only floors at 0.0, never caps at 2.0!).
    let mut res3 = resolved.clone();
    res3.master_volume = 3.0;
    let (mut synth1, _, ones1) = FmodBankSynth::load(&root, &resolved).unwrap();
    let (mut synth3, _, ones3) = FmodBankSynth::load(&root, &res3).unwrap();
    let p_run = AudioVehicleParams {
        engine_rpm: 4500.0,
        throttle: 0.7,
        interior_view: true,
        ..AudioVehicleParams::default()
    };
    let mut b1 = Vec::with_capacity(2400);
    let mut b3 = Vec::with_capacity(2400);
    for _ in 0..2400 {
        b1.push(synth1.next_sample(&p_run, 48_000.0));
        b3.push(synth3.next_sample(&p_run, 48_000.0));
    }
    let ratio = rms(&b3) / rms(&b1).max(1e-9);
    assert!(
        (ratio - 3.0).abs() < 0.02,
        "masterVolume=3.0 must scale continuous output by 3.0x (not capped at 2.0x!), got {ratio:.4}"
    );
    if let (DiscreteEventOutcome::Triggered(c1), DiscreteEventOutcome::Triggered(c3)) = (
        ones1.eval_gear_shift(true, 1, 2, 0.25),
        ones3.eval_gear_shift(true, 1, 2, 0.25),
    ) {
        assert!(
            (c3[0].gain / c1[0].gain - 3.0).abs() < 0.02,
            "masterVolume=3.0 must scale discrete gain by 3.0x"
        );
    }
}

#[test]
fn r2_4_topological_return_sort_ordered_send_between_dsp_and_shipped_208_r2() {
    let mut pool = HashMap::new();
    pool.insert((0, 0), make_pcm_loop(48_000, vec![0.5; 1024]));
    let hi_tone: Vec<f32> = (0..2048)
        .map(|i| 0.5 * ((i as f32 / 48_000.0) * 6000.0 * std::f32::consts::TAU).sin())
        .collect();
    pool.insert((0, 1), make_pcm_loop(48_000, hi_tone));

    let g_track = make_guid(101);
    let g_ret_a = make_guid(102);
    let g_ret_b = make_guid(103);

    // 1. Sol R1 #4 exact acyclic graph: `track -> B (-6 dB ≈ 0.5)`, `track -> A (0 dB = 1.0)`, `A -> B (0 dB = 1.0)`
    //    with `return_buses` intentionally ordered `[B, A]` (reverse of dependency order!).
    //    Dry muted (-80 dB); Ret A dry muted (-80 dB) with pre-send to B!
    //    Wait: track sends 0.5*(-6dB ≈ 0.2506) directly to B AND 0.5*(0dB = 0.5) to A which sends 0.5 to B -> B emits 0.7506!
    let make_return_order_graph = |reverse_returns: bool| {
        let ret_b = FmodBusNode {
            guid: g_ret_b,
            pre_ops: Vec::new(),
            pre_effects: Vec::new(),
            pre_sends: Vec::new(),
            volume_db: 0.0,
            volume_db_curves: Vec::new(),
            post_ops: Vec::new(),
            post_effects: Vec::new(),
            post_sends: Vec::new(),
        };
        let ret_a = FmodBusNode {
            guid: g_ret_a,
            pre_ops: vec![FmodBusOp::Send(FmodSendRoute {
                target_bus: g_ret_b,
                level_db: 0.0,
                volume_db_curves: Vec::new(),
            })],
            pre_effects: Vec::new(),
            pre_sends: vec![FmodSendRoute {
                target_bus: g_ret_b,
                level_db: 0.0,
                volume_db_curves: Vec::new(),
            }],
            volume_db: -80.0, // A only feeds B!
            volume_db_curves: Vec::new(),
            post_ops: Vec::new(),
            post_effects: Vec::new(),
            post_sends: Vec::new(),
        };
        let graph = FmodEventGraph {
            guid: make_guid(104),
            path: "event:/topo_test".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "dc".to_string(),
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
                output_bus: g_track,
                has_authored_routing: true,
                pitch_semitone_curves: Vec::new(),
                probability_pct: 100.0,
            }],
            bus_effects: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: g_track,
                pre_ops: vec![
                    FmodBusOp::Send(FmodSendRoute {
                        target_bus: g_ret_b,
                        level_db: -6.0,
                        volume_db_curves: Vec::new(),
                    }),
                    FmodBusOp::Send(FmodSendRoute {
                        target_bus: g_ret_a,
                        level_db: 0.0,
                        volume_db_curves: Vec::new(),
                    }),
                ],
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: -80.0,
                volume_db_curves: Vec::new(),
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: if reverse_returns {
                vec![ret_b, ret_a]
            } else {
                vec![ret_a, ret_b]
            },
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut ev = FmodContinuousEvent::from_graph(&graph, &pool, 48_000.0).unwrap();
        ev.update_targets(FmodEvalParams::default());
        ev.next_stereo_sample(48_000.0, 1.0, 1.0).0
    };
    let forward_val = make_return_order_graph(false);
    let reverse_val = make_return_order_graph(true);
    assert!(
        (forward_val - 0.7506).abs() < 0.01 && (reverse_val - forward_val).abs() < 1e-5,
        "topological return sort must deliver identical A->B sum regardless of declaration order: fwd={forward_val:.6} rev={reverse_val:.6}"
    );

    // 2. Authored send-between-DSP ordering: `[Send, LP(400)]` delivers unfiltered 6 kHz to return,
    //    whereas `[LP(400), Send]` delivers strongly attenuated 6 kHz to return!
    let run_send_order = |send_before_lp: bool| {
        let lp = FmodBusEffect {
            guid: make_guid(105),
            dsp_type: 3,
            bypassed: false,
            kind: FmodDspEffectKind::Lowpass {
                cutoff_hz: 400.0,
                resonance: 1.0,
            },
            param_curves: Vec::new(),
        };
        let send = FmodSendRoute {
            target_bus: g_ret_b,
            level_db: 0.0,
            volume_db_curves: Vec::new(),
        };
        let pre_ops = if send_before_lp {
            vec![FmodBusOp::Send(send), FmodBusOp::Dsp(lp)]
        } else {
            vec![FmodBusOp::Dsp(lp), FmodBusOp::Send(send)]
        };
        let graph = FmodEventGraph {
            guid: make_guid(106),
            path: "event:/op_order".to_string(),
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
                output_bus: g_track,
                has_authored_routing: true,
                pitch_semitone_curves: Vec::new(),
                probability_pct: 100.0,
            }],
            bus_effects: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: g_track,
                pre_ops,
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: -80.0,
                volume_db_curves: Vec::new(),
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: vec![FmodBusNode {
                guid: g_ret_b,
                pre_ops: Vec::new(),
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: Vec::new(),
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut ev = FmodContinuousEvent::from_graph(&graph, &pool, 48_000.0).unwrap();
        ev.update_targets(FmodEvalParams::default());
        let mut out = Vec::with_capacity(2048);
        for _ in 0..2048 {
            out.push(ev.next_stereo_sample(48_000.0, 1.0, 1.0).0);
        }
        rms(&out[512..])
    };
    let pre_lp_send = run_send_order(true);
    let post_lp_send = run_send_order(false);
    assert!(
        pre_lp_send > 0.25 && post_lp_send < pre_lp_send * 0.05,
        "send position relative to bus DSP must be preserved: before_lp={pre_lp_send:.4} after_lp={post_lp_send:.4}"
    );

    // 3. Shipped `208_R2.bank` parsed return buses have ZERO backward acyclic edges after topo sort!
    let p208 = game_root().join("AudioFMOD/208_R2.bank");
    if p208.is_file() {
        let bytes = fs::read(&p208).unwrap();
        let strings = fs::read(game_root().join("AudioFMOD/208_R2.strings.bank")).ok();
        let proj = FmodStudioProject::parse(&bytes, strings.as_deref()).unwrap();
        for ev in proj.events.values() {
            let ridx: HashMap<FmodGuid, usize> = ev
                .return_buses
                .iter()
                .enumerate()
                .map(|(i, b)| (b.guid, i))
                .collect();
            for (ri, rb) in ev.return_buses.iter().enumerate() {
                for op in rb.pre_ops.iter().chain(rb.post_ops.iter()) {
                    if let FmodBusOp::Send(s) = op
                        && let Some(&dst) = ridx.get(&s.target_bus)
                        && dst != ri
                    {
                        assert!(
                            dst > ri,
                            "208_R2 {} still had backward return send {ri} -> {dst}",
                            ev.path
                        );
                    }
                }
            }
        }
    }
}

#[test]
fn r2_6_listener_relative_wheel_pan_flips_front_vs_rear_camera() {
    let mut rng = 0xCAFE_BABEu32;
    let noise: Vec<f32> = (0..9600)
        .map(|_| {
            rng ^= rng << 13;
            rng ^= rng >> 17;
            rng ^= rng << 5;
            ((rng as f32 / u32::MAX as f32) * 2.0 - 1.0) * 0.75
        })
        .collect();
    let gravel = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: noise,
    });
    let silent = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.0; 9600],
    });

    // Car at origin facing +Z, car_right = +X:
    // Centered REAR camera at (0, 1.5, -5.0) looking +Z -> cam_right = +X.
    // Centered FRONT camera at (0, 1.5, +5.0) looking -Z -> cam_right = -X.
    let rear_pans = AudioEngine::compute_wheel_pans(
        [0.0, 0.5, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.5, -5.0],
        [1.0, 0.0, 0.0],
        false,
    );
    let front_pans = AudioEngine::compute_wheel_pans(
        [0.0, 0.5, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, 1.5, 5.0],
        [-1.0, 0.0, 0.0],
        false,
    );
    assert!(rear_pans[0] < -0.1 && front_pans[0] > 0.1, "FL pan must flip sign: rear={rear_pans:?} front={front_pans:?}");

    let measure_fl = |wheel_pans: [f32; 4]| {
        let eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut m = MixerState::new(
            48_000.0,
            eng,
            [Some(Arc::clone(&silent)), Some(Arc::clone(&gravel)), None],
            [None, None, None],
        );
        m.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            has_per_wheel_state: true,
            wheel_speeds_kmh: [70.0, 0.0, 0.0, 0.0],
            wheel_grounded: [true, false, false, false], // Isolated FL wheel!
            wheel_surfaces: [SurfaceAudioClass::Gravel; 4],
            wheel_pans,
            source_pan: 0.0,
            ..AudioVehicleParams::default()
        });
        let mut buf = vec![0.0f32; 9600 * 2];
        m.mix_interleaved(&mut buf, 2);
        let l = rms(&buf[9600..].iter().step_by(2).copied().collect::<Vec<_>>());
        let r = rms(&buf[9601..].iter().step_by(2).copied().collect::<Vec<_>>());
        (l, r)
    };
    let (rl, rr) = measure_fl(rear_pans);
    let (fl, fr) = measure_fl(front_pans);
    // `A3a-O7-1` (`RBR!0x004ce45c..0x004ce57f`): unclipped `1.0x` lateral projection at 6 m behind
    // yields `pan = -0.8 / sqrt(0.8^2 + 7.3^2) = -0.109` (`L/R ~ 1.134`) from rear cam and flips Right from front cam.
    assert!(
        rl > rr * 1.10 && fr > fl * 1.15,
        "isolated FL wheel must pan Left from rear cam ({rl:.5},{rr:.5}) and flip Right from front cam ({fl:.5},{fr:.5})"
    );

    // Also verify shipped FMOD `event:/wheel` FL wheel flips L/R dominance between rear & front cameras!
    let root = game_root();
    let bank_path = root.join("AudioFMOD/Fabia_R5.bank");
    if bank_path.is_file() {
        let resolved = ResolvedFmodBank {
            bank_name: "Fabia_R5.bank".to_string(),
            bank_path,
            strings_path: Some(root.join("AudioFMOD/Fabia_R5.strings.bank")),
            master_volume: 1.0,
        };
        // Isolate pure FL `event:/wheel[0]` by subtracting the stationary-wheel baseline
        // (`A3-O4-2`: `NGP.dll!0x100b37b1` runs airborne spinning wheels without muting them).
        let measure_fmod_fl = |wheel_pans: [f32; 4]| {
            let mut s_spin = FmodBankSynth::load(&root, &resolved).unwrap().0;
            let mut s_still = s_spin.clone();
            let p_spin = AudioVehicleParams {
                engine_rpm: 0.0,
                engine_running: false,
                starter_active: false,
                brake: 1.0,
                speed_mps: 28.0,
                camera_distance_m: 3.0,
                has_per_wheel_state: true,
                wheel_speeds_kmh: [100.0, 0.0, 0.0, 0.0],
                wheel_grounded: [false, false, false, false], // airborne still renders in retail NGP!
                wheel_pans,
                interior_view: false,
                ..AudioVehicleParams::default()
            };
            let p_still = AudioVehicleParams {
                wheel_speeds_kmh: [0.0, 0.0, 0.0, 0.0],
                ..p_spin
            };
            let mut ls = Vec::with_capacity(4800);
            let mut rs = Vec::with_capacity(4800);
            for i in 0..9600 {
                let (lg, rg) = s_spin.next_stereo_sample(&p_spin, 48_000.0, 1.0);
                let (la, ra) = s_still.next_stereo_sample(&p_still, 48_000.0, 1.0);
                if i >= 4800 {
                    ls.push(lg - la);
                    rs.push(rg - ra);
                }
            }
            (rms(&ls), rms(&rs))
        };
        let (f_rl, f_rr) = measure_fmod_fl(rear_pans);
        let (f_fl, f_fr) = measure_fmod_fl(front_pans);
        // `A3b-O6-2` (`fmodstudio.dll!0x1800649f6..0x180064cbd`): `Fabia_R5.bank` `event:/wheel`
        // authors `MBUS post = [3D Pan (mode=2, blend=1.0), Output Pan (mode=0 MONO)]` into a Mono
        // `IBUS` (`in_fmt=2`), so retail FMOD collapses `Fabia_R5` `event:/wheel` to mono (`L == R`)
        // rather than double-panning it post-bank.
        assert!(
            f_rl > 1e-4
                && f_fl > 1e-4
                && (f_rl - f_rr).abs() <= f_rl * 1e-4
                && (f_fl - f_fr).abs() <= f_fl * 1e-4,
            "Fabia_R5 event:/wheel authored trailing mode=0 Mono Pan must stay mono: rear=({f_rl:.5},{f_rr:.5}) front=({f_fl:.5},{f_fr:.5})"
        );
        // Meanwhile, stereo/7.1 3D-panned events in the same shipped bank (`event:/engine_ext`
        // with `BEFB 27` `mode=2, pan_blend=0.675, smode=7` and no trailing Mono downmix) MUST
        // flip L/R dominance cleanly when listener bearing (`source_pan`) flips left vs right (`A3b-O6-2`).
        let measure_fabia_ext = |source_pan: f32| {
            let mut s = FmodBankSynth::load(&root, &resolved).unwrap().0;
            let p = AudioVehicleParams {
                engine_rpm: 4500.0,
                engine_running: true,
                throttle: 0.7,
                speed_mps: 20.0,
                camera_distance_m: 12.0,
                source_pan,
                interior_view: false,
                ..AudioVehicleParams::default()
            };
            let mut ls = Vec::with_capacity(4800);
            let mut rs = Vec::with_capacity(4800);
            for i in 0..9600 {
                let (l, r) = s.next_stereo_sample(&p, 48_000.0, 1.0);
                if i >= 4800 {
                    ls.push(l);
                    rs.push(r);
                }
            }
            (rms(&ls), rms(&rs))
        };
        let (ext_ll, ext_lr) = measure_fabia_ext(-0.9);
        let (ext_rl, ext_rr) = measure_fabia_ext(0.9);
        assert!(
            ext_ll > 1e-3 && ext_ll > ext_lr * 1.15 && ext_rr > ext_rl * 1.15,
            "A3b-O6-2: Fabia_R5 event:/engine_ext must flip L/R via BEFB 27 3D Pan between left ({ext_ll:.5},{ext_lr:.5}) and right ({ext_rl:.5},{ext_rr:.5})"
        );
        // `A3-O4-2` / `A3-R4-BLK-2`: airborne (`wheel_grounded = false`) vs grounded (`wheel_grounded = true`)
        // must produce IDENTICAL `event:/wheel` RMS (proving zero synthetic `0.14` airborne penalty).
        let mut s_gnd = FmodBankSynth::load(&root, &resolved).unwrap().0;
        let mut s_air = s_gnd.clone();
        let p_gnd = AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            starter_active: false,
            brake: 1.0,
            speed_mps: 28.0,
            camera_distance_m: 3.0,
            has_per_wheel_state: true,
            wheel_speeds_kmh: [100.0, 0.0, 0.0, 0.0],
            wheel_grounded: [true, true, true, true],
            wheel_pans: rear_pans,
            interior_view: false,
            ..AudioVehicleParams::default()
        };
        let p_air = AudioVehicleParams {
            wheel_grounded: [false, false, false, false],
            ..p_gnd
        };
        let mut max_gnd_air_diff = 0.0f32;
        for _ in 0..9600 {
            let (lg, rg) = s_gnd.next_stereo_sample(&p_gnd, 48_000.0, 1.0);
            let (la, ra) = s_air.next_stereo_sample(&p_air, 48_000.0, 1.0);
            max_gnd_air_diff = max_gnd_air_diff.max((lg - la).abs()).max((rg - ra).abs());
        }
        assert!(
            max_gnd_air_diff < 1e-6,
            "A3-O4-2: grounded vs airborne spinning wheel must produce identical FMOD output (max_diff={max_gnd_air_diff:.6})"
        );
    }
}

#[test]
fn r2_7_complete_reset_parity_and_immediate_finite_repeat_variant_controls() {
    // 1. Fresh mixer vs dirty-then-reset mixer under identical wind/crowd/wheel inputs -> EXACT parity!
    let wind_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: (0..9600)
            .map(|i| 0.5 * ((i as f32 / 48_000.0) * 180.0 * std::f32::consts::TAU).sin())
            .collect(),
    });
    let make_m = || {
        let eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        MixerState::new(48_000.0, eng, [None, None, None], [None, None, None]).with_ambient_clips(
            AmbientAudioClips {
                wind: Some(Arc::clone(&wind_clip)),
                crowd: Some(Arc::clone(&wind_clip)),
                ..AmbientAudioClips::default()
            },
        )
    };
    let p = AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        wind_ambient: 0.9,
        crowd_level: 0.7,
        speed_mps: 30.0,
        interior_view: true,
        ..AudioVehicleParams::default()
    };
    let mut fresh = make_m();
    fresh.set_params(p);
    let mut out_fresh = vec![0.0f32; 4096 * 2];
    fresh.mix_interleaved(&mut out_fresh, 2);

    let mut dirty = make_m();
    dirty.set_params(p);
    let mut warm = vec![0.0f32; 3333 * 2];
    dirty.mix_interleaved(&mut warm, 2);
    dirty.reset_stage_state();
    dirty.set_params(p);
    let mut out_reset = vec![0.0f32; 4096 * 2];
    dirty.mix_interleaved(&mut out_reset, 2);
    let diff = rms(
        &out_fresh
            .iter()
            .zip(&out_reset)
            .map(|(a, b)| a - b)
            .collect::<Vec<_>>(),
    );
    assert!(
        diff < 1e-6,
        "post-reset wind/crowd mixer must match fresh mixer bit-for-bit, got diff RMS={diff:.6}"
    );

    // 2. Finite playlist RNG reset parity + immediate repeat variant `-20 dB` gain on sample 0 of pass 2!
    let mut pool = HashMap::new();
    pool.insert((0, 0), make_pcm_loop(48_000, vec![0.25; 17]));
    pool.insert((0, 1), make_pcm_loop(48_000, vec![0.25; 17]));
    let inst = FmodLayerInstrument {
        samples: vec![
            FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "loud".to_string(),
                weight: 50.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            },
            FmodSampleRef {
                snd_index: 0,
                sample_index: 1,
                sample_name: "quiet".to_string(),
                weight: 50.0,
                volume_db: -20.0,
                pitch_semitones: 0.0,
            },
        ],
        is_playlist: true,
        range_gates: vec![("fluctuation".to_string(), 0.5, 1.0)],
        looping: false,
        loop_count: 6, // 6 consecutive finite passes (17 samples each) WITHOUT calling update_targets between passes!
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
        probability_pct: 100.0,
    };
    let graph = FmodEventGraph {
        guid: make_guid(110),
        path: "event:/repeat_var".to_string(),
        fluctuation_length_s: 0.0,
        instruments: vec![inst],
        bus_effects: Vec::new(),
        track_buses: Vec::new(),
        return_buses: Vec::new(),
        master_pre_effects: Vec::new(),
        master_post_effects: Vec::new(),
            param_seek_speeds: Vec::new(),
    };
    let open = FmodEvalParams {
        fluctuation: 0.8,
        ..Default::default()
    };
    let mut ev = FmodContinuousEvent::from_graph(&graph, &pool, 48_000.0).unwrap();
    ev.fluctuation = 0.8;
    ev.update_targets(open);
    let mut pass_starts = Vec::new();
    for i in 0..(17 * 6) {
        let s = ev.next_stereo_sample(48_000.0, 0.05, 1.0).0;
        if i % 17 == 0 {
            pass_starts.push(s);
        }
    }
    // Every repeat start MUST immediately equal either `0.25` (0 dB) or `0.025` (-20 dB), AND both
    // variants must occur across the 6 passes without waiting for a control tick!
    assert!(
        pass_starts.iter().any(|&v| (v - 0.25).abs() < 1e-3)
            && pass_starts.iter().any(|&v| (v - 0.025).abs() < 1e-3),
        "finite repeat must immediately apply new variant's -20 dB volume on sample 0: starts={pass_starts:?}"
    );
    // Reset must restore the EXACT deterministic playlist RNG sequence!
    ev.reset();
    ev.fluctuation = 0.8;
    ev.update_targets(open);
    let mut reset_starts = Vec::new();
    for i in 0..(17 * 6) {
        let s = ev.next_stereo_sample(48_000.0, 0.05, 1.0).0;
        if i % 17 == 0 {
            reset_starts.push(s);
        }
    }
    assert_eq!(
        pass_starts, reset_starts,
        "FmodContinuousEvent::reset must restore exact deterministic playlist RNG sequence"
    );
}

#[test]
fn r2_8_three_eq_flat_sum_384khz_echo_and_192_to_48_stopband_rejection() {
    // 1. Sol R1 #8a: ThreeEq all bands `-6 dB`, `1000 / 1500 Hz` crossovers -> flat `0.501187`
    //    at 1 kHz across ALL slopes (12/24/48 dB/oct, NOT 0.155!).
    // 1. Exact `fmod.dll!0x180092000..0x18009244b` (`A3b-O3-1`) parallel `ThreeEq` topology:
    //    - At default separated crossovers (`400 Hz / 4 kHz`), flat -6 dB measures `~0.501` across all 3 slopes.
    //    - At close `1 kHz / 1.5 kHz` crossovers, FMOD's parallel `low (+/-) mid + high` (with `high = HP_hi(x)`
    //      directly from `x`, zero allpass compensation) yields `~0.2807` (12 dB) and `~0.2198` (24 dB) at 1 kHz!
    for slope in [
        ThreeEqSlope::Slope12Db,
        ThreeEqSlope::Slope24Db,
        ThreeEqSlope::Slope48Db,
    ] {
        let mut chain = BusDspChain::from_effects(&[FmodBusEffect {
            guid: make_guid(120),
            dsp_type: 28,
            bypassed: false,
            kind: FmodDspEffectKind::ThreeEq {
                low_gain_db: -6.0,
                mid_gain_db: -6.0,
                high_gain_db: -6.0,
                low_crossover_hz: 400.0,
                high_crossover_hz: 4000.0,
                slope,
            },
            param_curves: Vec::new(),
        }]);
        let mut out = Vec::with_capacity(12_000);
        for i in 0..16_000 {
            let x = ((i as f32 / 48_000.0) * 1000.0 * std::f32::consts::TAU).sin();
            let y = chain.process(x, 48_000.0);
            if i >= 4000 {
                out.push(y);
            }
        }
        let gain = rms(&out) * std::f32::consts::SQRT_2;
        assert!(
            (gain - 0.501_187).abs() < 0.025,
            "ThreeEq {slope:?} flat -6 dB at 1 kHz (400/4k xo) must measure ~0.501, got {gain:.4}"
        );
    }
    for (slope, expected) in [
        (ThreeEqSlope::Slope12Db, 0.2807f32),
        (ThreeEqSlope::Slope24Db, 0.2198f32),
    ] {
        let mut chain_close = BusDspChain::from_effects(&[FmodBusEffect {
            guid: make_guid(120),
            dsp_type: 28,
            bypassed: false,
            kind: FmodDspEffectKind::ThreeEq {
                low_gain_db: -6.0,
                mid_gain_db: -6.0,
                high_gain_db: -6.0,
                low_crossover_hz: 1000.0,
                high_crossover_hz: 1500.0,
                slope,
            },
            param_curves: Vec::new(),
        }]);
        let mut out_close = Vec::with_capacity(12_000);
        for i in 0..16_000 {
            let x = ((i as f32 / 48_000.0) * 1000.0 * std::f32::consts::TAU).sin();
            let y = chain_close.process(x, 48_000.0);
            if i >= 4000 {
                out_close.push(y);
            }
        }
        let gain_close = rms(&out_close) * std::f32::consts::SQRT_2;
        assert!(
            (gain_close - expected).abs() < 0.015,
            "ThreeEq {slope:?} parallel low(+/-)mid+high at 1 kHz (1k/1.5k xo) must match fmod.dll (~{expected:.4}), got {gain_close:.4}"
        );
    }

    // 2. Sol R1 #8a: Echo 1500 ms @ 384 kHz arrives at exact sample 576_000 (not clipped to 384_000!).
    let mut echo384 = BusDspChain::from_effects_for_sr(
        &[FmodBusEffect {
            guid: make_guid(121),
            dsp_type: 6,
            bypassed: false,
            kind: FmodDspEffectKind::Echo {
                delay_ms: 1500.0,
                feedback_pct: 0.0,
                dry_db: -80.0,
                wet_db: 0.0,
            },
            param_curves: Vec::new(),
        }],
        384_000.0,
    );
    let mut peak_i = 0usize;
    let mut peak_v = 0.0f32;
    for i in 0..576_032 {
        let y = echo384.process(if i == 0 { 1.0 } else { 0.0 }, 384_000.0);
        if y.abs() > peak_v {
            peak_v = y.abs();
            peak_i = i;
        }
    }
    assert_eq!(
        peak_i, 576_000,
        "1500 ms Echo @ 384 kHz must arrive at sample 576,000, got {peak_i}"
    );

    // 3. Sol R1 #8c: 192 kHz -> 48 kHz live OneShotVoice 30 kHz stopband rejection (< 0.01 RMS,
    //    not 0.093!) while preserving 8 kHz passband tone!
    let make_192_tone = |freq_hz: f32| {
        Arc::new(AudioClip {
            sample_rate: 192_000,
            samples: (0..16_384)
                .map(|i| ((i as f32 / 192_000.0) * freq_hz * std::f32::consts::TAU).sin())
                .collect(),
        })
    };
    let run_192_live = |freq_hz: f32| {
        let eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut m = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None]);
        m.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            master_volume: 1.0,
            ..AudioVehicleParams::default()
        });
        m.play_one_shot(make_192_tone(freq_hz), 0.7, 1.0);
        let mut buf = vec![0.0f32; 2048 * 2];
        m.mix_interleaved(&mut buf, 2);
        rms(&buf[128..3500])
    };
    let stop_30k = run_192_live(30_000.0);
    let pass_8k = run_192_live(8_000.0);
    assert!(
        stop_30k < 0.01 && pass_8k > 0.30,
        "192->48 kHz live resampling must reject 30 kHz stopband ({stop_30k:.5}) and pass 8 kHz ({pass_8k:.5})"
    );
}

#[test]
fn r2_9_and_t3_2_replay_music_reselection_and_extensible_fl_fr_fc_bc_wav() {
    // 1. Sol T3 #2: 4-channel WAVE_FORMAT_EXTENSIBLE with `FL|FR|FC|BC` (`dwChannelMask = 0x0107`)
    //    and a center-only marker (`ch 2 = 20_000`) MUST decode equally into L and R (NOT `[0.303, 0]`)!
    let mut pcm4 = Vec::with_capacity(64 * 4 * 2);
    for _ in 0..64 {
        for s in [0i16, 0, 20_000, 0] {
            pcm4.extend_from_slice(&s.to_le_bytes());
        }
    }
    let mut wav_ext = Vec::new();
    wav_ext.extend_from_slice(b"RIFF");
    wav_ext.extend_from_slice(&(60 + pcm4.len() as u32).to_le_bytes());
    wav_ext.extend_from_slice(b"WAVE");
    wav_ext.extend_from_slice(b"fmt ");
    wav_ext.extend_from_slice(&40u32.to_le_bytes());
    wav_ext.extend_from_slice(&0xFFFEu16.to_le_bytes());
    wav_ext.extend_from_slice(&4u16.to_le_bytes());
    wav_ext.extend_from_slice(&48_000u32.to_le_bytes());
    wav_ext.extend_from_slice(&(48_000u32 * 8).to_le_bytes());
    wav_ext.extend_from_slice(&8u16.to_le_bytes());
    wav_ext.extend_from_slice(&16u16.to_le_bytes());
    wav_ext.extend_from_slice(&22u16.to_le_bytes());
    wav_ext.extend_from_slice(&16u16.to_le_bytes());
    wav_ext.extend_from_slice(&0x0107u32.to_le_bytes()); // FL | FR | FC | BC!
    wav_ext.extend_from_slice(&[
        0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x10, 0x00, 0x80, 0x00, 0x00, 0xAA, 0x00, 0x38, 0x9B,
        0x71,
    ]);
    wav_ext.extend_from_slice(b"data");
    wav_ext.extend_from_slice(&(pcm4.len() as u32).to_le_bytes());
    wav_ext.extend_from_slice(&pcm4);
    // Append trailing junk beyond RIFF payload size to also verify RIFF envelope enforcement!
    wav_ext.extend_from_slice(b"data\x10\x00\x00\x00\xff\xff\xff\xff\xff\xff\xff\xff");
    let st4 = decode_wav_stereo(&wav_ext).expect("FL|FR|FC|BC extensible WAV decodes");
    assert_eq!(st4.frames.len(), 64);
    assert!(
        st4.frames[0][0] > 0.15 && (st4.frames[0][0] - st4.frames[0][1]).abs() < 1e-4,
        "FL|FR|FC|BC center-only marker must downmix symmetrically to L/R, got {:?}",
        st4.frames[0]
    );

    // 2. Sol R1 #9: Replay music reselects on EVERY Replay mode entry skipping the prior replay track!
    let tmp = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/test_replay_music_reselect");
    let _ = fs::remove_dir_all(&tmp);
    fs::create_dir_all(tmp.join("Audio/Music")).unwrap();
    // Write two distinct stereo WAVs: track0 = L-only 440 Hz, track1 = R-only 660 Hz.
    let mut pcm_t0 = Vec::with_capacity(4800 * 2);
    let mut pcm_t1 = Vec::with_capacity(4800 * 2);
    for i in 0..4800 {
        let s0 = (0.6 * ((i as f32 / 48_000.0) * 440.0 * std::f32::consts::TAU).sin() * 32000.0) as i16;
        let s1 = (0.6 * ((i as f32 / 48_000.0) * 660.0 * std::f32::consts::TAU).sin() * 32000.0) as i16;
        pcm_t0.push(s0);
        pcm_t0.push(0);
        pcm_t1.push(0);
        pcm_t1.push(s1);
    }
    fs::write(tmp.join("Audio/Music/track0.wav"), build_pcm16_wav(48_000, 2, &pcm_t0)).unwrap();
    fs::write(tmp.join("Audio/Music/track1.wav"), build_pcm16_wav(48_000, 2, &pcm_t1)).unwrap();
    fs::write(
        tmp.join("Audio/Sound.ini"),
        "[MUSICPC::FRONTEND]\nMusic = \"Audio\\Music\\track0.wav\"\n[MUSICPC::REPLAY]\nRandom = false\nMusic0 = \"Audio\\Music\\track0.wav\"\nMusic1 = \"Audio\\Music\\track1.wav\"\n",
    )
    .unwrap();

    let mut ae = AudioEngine::new_with_stage_options(&tmp, None, "synthetic", true, 0, 0);
    ae.set_vehicle_paused(true);
    // Entry 1 into Replay -> selects Music0 (track0: L-only)!
    ae.set_music_mode(MusicMode::Replay);
    assert_eq!(ae.replay_music_track.as_deref(), Some("Audio/Music/track0.wav"));
    let _ = ae.mix_offline(16_000);
    let b0 = ae.mix_offline(4800);
    let b0_l = rms(&b0.iter().step_by(2).copied().collect::<Vec<_>>());
    let b0_r = rms(&b0.iter().skip(1).step_by(2).copied().collect::<Vec<_>>());
    assert!(b0_l > 0.08 && b0_r < 1e-3, "entry 1 must render track0 (L-only): L={b0_l:.4} R={b0_r:.4}");

    // Leave Replay and re-enter Replay -> MUST skip previous replay track0 and switch to Music1 (R-only)!
    ae.set_music_mode(MusicMode::Off);
    let _ = ae.mix_offline(4800);
    ae.set_music_mode(MusicMode::Replay);
    assert_eq!(ae.replay_music_track.as_deref(), Some("Audio/Music/track1.wav"));
    let _ = ae.mix_offline(16_000);
    let b1 = ae.mix_offline(4800);
    let b1_l = rms(&b1.iter().step_by(2).copied().collect::<Vec<_>>());
    let b1_r = rms(&b1.iter().skip(1).step_by(2).copied().collect::<Vec<_>>());
    assert!(b1_r > 0.08 && b1_l < 1e-3, "re-entry must switch to track1 (R-only): L={b1_l:.4} R={b1_r:.4}");

    let _ = fs::remove_dir_all(&tmp);
}

#[test]
fn r2_live_audio_engine_integration_kills_surviving_mutations() {
    let root = game_root();
    if !root.join("AudioFMOD/Citroen_C2_S1600.bank").is_file() {
        return;
    }

    // 1. Live `AudioEngine` ignition (`starter_active=true, stalled=true` vs `false`).
    let mut ae_ign = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
    let mut ae_off = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
    ae_ign.set_environment_audio(0.0, 0.0, 0.0);
    ae_off.set_environment_audio(0.0, 0.0, 0.0);
    let v_ign = VehicleState {
        engine_rpm: 0.0,
        stalled: true,
        starter_active: true,
        gear_idx: 1, // Neutral (matches initial FMOD gear so no shift fires)
        ..VehicleState::default()
    };
    let v_off = VehicleState {
        starter_active: false,
        ..v_ign.clone()
    };
    ae_ign.update_vehicle(&v_ign, &CarInputs::default(), SurfaceType::Tarmac, true);
    ae_off.update_vehicle(&v_off, &CarInputs::default(), SurfaceType::Tarmac, true);
    let p_ign = ae_ign.mix_offline(9600);
    let p_off = ae_off.mix_offline(9600);
    assert!(
        rms(&p_off) < 1e-4 && rms(&p_ign) > 0.005,
        "live AudioEngine starter_active must drive FMOD event:/ignition while stalled+off stays silent: ign={:.4} off={:.4}",
        rms(&p_ign),
        rms(&p_off)
    );

    // 2. Live `AudioEngine` RT gear shift (`StageEvent::GearChanged`) alters rendered stereo PCM!
    let mut ae_shift = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
    let mut ae_steady = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
    let v_g1 = VehicleState {
        engine_rpm: 0.0,
        stalled: true,
        starter_active: false,
        gear_idx: 2,
        ..VehicleState::default()
    };
    ae_shift.update_vehicle(&v_g1, &CarInputs::default(), SurfaceType::Tarmac, true);
    ae_steady.update_vehicle(&v_g1, &CarInputs::default(), SurfaceType::Tarmac, true);
    let _ = ae_shift.mix_offline(8000);
    let _ = ae_steady.mix_offline(8000);
    ae_shift.handle_stage_events(&[StageEvent::GearChanged {
        old_gear: 2,
        new_gear: 3,
    }]);
    let p_sh = ae_shift.mix_offline(9600);
    let p_st = ae_steady.mix_offline(9600);
    let sh_diff = rms(&p_sh.iter().zip(&p_st).map(|(a, b)| a - b).collect::<Vec<_>>());
    assert!(
        sh_diff > 1e-3,
        "live AudioEngine GearChanged must emit RT stereo+DSP FMOD gear shift audio: diff={sh_diff:.5}"
    );

    // 3a. Live `AudioEngine` replay `brake`-only propagation (`Fabia_R5.bank` has authored brake squeal!).
    if root.join("AudioFMOD/Fabia_R5.bank").is_file() {
        let mut ae_b0 = AudioEngine::new(&root, "Skoda Fabia R5", true);
        let mut ae_b1 = AudioEngine::new(&root, "Skoda Fabia R5", true);
        assert!(
            ae_b0
                .fmod_bank
                .as_ref()
                .is_some_and(|b| b.bank_name.to_ascii_lowercase().contains("fabia")),
            "expected Fabia FMOD bank, got {:?}",
            ae_b0.fmod_bank
        );
        let base_rf = ReplayAudioFrame {
            engine_rpm: 1800.0,
            throttle: 0.0,
            brake: 0.0,
            speed_mps: 25.0,
            gear_idx: 2,
            wheel_speeds_kmh: [90.0; 4],
            wheel_grounded: [true; 4],
            wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
            interior_view: false,
            camera_distance_m: 3.0,
            ..ReplayAudioFrame::default()
        };
        ae_b0.update_replay_frame(&base_rf);
        ae_b1.update_replay_frame(&ReplayAudioFrame {
            brake: 1.0,
            ..base_rf
        });
        let b0 = ae_b0.mix_offline(9600);
        let b1 = ae_b1.mix_offline(9600);
        let brake_diff = rms(&b0.iter().zip(&b1).map(|(a, b)| a - b).collect::<Vec<_>>());
        assert!(
            brake_diff > 4e-4,
            "live AudioEngine update_replay_frame must propagate brake-only delta on Fabia_R5: diff={brake_diff:.5}"
        );
    }

    // 3b. Live `AudioEngine` replay `gear_idx`-only propagation (`brake` held at 0.0 on C2!).
    let mut ae_rg0 = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
    let mut ae_rg1 = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
    let base_rf_gear = ReplayAudioFrame {
        engine_rpm: 1800.0,
        throttle: 0.0,
        brake: 0.0,
        speed_mps: 20.0,
        gear_idx: 2,
        wheel_speeds_kmh: [72.0; 4],
        wheel_grounded: [true; 4],
        wheel_surfaces: [SurfaceAudioClass::Tarmac; 4],
        interior_view: true,
        ..ReplayAudioFrame::default()
    };
    ae_rg0.update_replay_frame(&base_rf_gear);
    ae_rg1.update_replay_frame(&ReplayAudioFrame {
        gear_idx: 4,
        ..base_rf_gear
    });
    let rg0 = ae_rg0.mix_offline(9600);
    let rg1 = ae_rg1.mix_offline(9600);
    let gear_diff = rms(&rg0.iter().zip(&rg1).map(|(a, b)| a - b).collect::<Vec<_>>());
    assert!(
        gear_diff > 1e-3,
        "live AudioEngine update_replay_frame must propagate gear_idx-only delta with brake=0: diff={gear_diff:.5}"
    );

    // 4. Live `AudioEngine` muted water-edge baseline WITH shipped `water_splash` loaded!
    let mut ae_w = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
    ae_w.set_muted(true);
    let v_wet = VehicleState {
        engine_rpm: 0.0,
        stalled: true,
        linear_vel_phys: glam::Vec3::new(0.0, 15.0, 0.0),
        water_depth_m: 0.35,
        ..VehicleState::default()
    };
    ae_w.update_vehicle(&v_wet, &CarInputs::default(), SurfaceType::Tarmac, true);
    let _ = ae_w.mix_offline(1024);
    ae_w.set_muted(false);
    ae_w.update_vehicle(&v_wet, &CarInputs::default(), SurfaceType::Tarmac, true);
    assert_eq!(
        ae_w.pending_command_count(),
        0,
        "unmuting while still in water with real audio assets loaded must NOT emit phantom water splash"
    );
    // `A3a-O7-8` (`RBR!0x004d8000..0x004d8282`): retail has NO discrete water-entry one-shot
    // (only the continuous `[wheel+0xc4]` `SkidWater` loop driven by physics `water_splash_flow`).
    let v_dry = VehicleState {
        water_depth_m: 0.0,
        ..v_wet.clone()
    };
    ae_w.update_vehicle(&v_dry, &CarInputs::default(), SurfaceType::Tarmac, true);
    ae_w.update_vehicle(&v_wet, &CarInputs::default(), SurfaceType::Tarmac, true);
    assert_eq!(
        ae_w.pending_command_count(),
        0,
        "A3a-O7-8: water entry must NOT emit a fabricated discrete water_splash one-shot command"
    );
}

#[test]
fn r3_closes_all_six_signoff_r2_findings() {
    let root = game_root();

    // ------------------------------------------------------------------------
    // R2 #1: Ordered reset + destination gear handoff emits ZERO false shift
    //        on both live restart (`reset_stage_audio_with_gear` BEFORE telemetry)
    //        and replay seek on shipped `Citroen_C2_S1600.bank`!
    // ------------------------------------------------------------------------
    if root.join("AudioFMOD/Citroen_C2_S1600.bank").is_file() {
        let mut ae_live = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
        let mut ae_ref = AudioEngine::new(&root, "Citroen C2 GT S1600", true);
        ae_live.set_environment_audio(0.0, 0.0, 0.0);
        ae_ref.set_environment_audio(0.0, 0.0, 0.0);

        let v_g4 = VehicleState {
            engine_rpm: 0.0,
            stalled: true,
            starter_active: false,
            gear_idx: 4,
            ..VehicleState::default()
        };
        let v_g2 = VehicleState {
            gear_idx: 2,
            ..v_g4.clone()
        };
        // Drive ae_live in gear 4 first, then simulate `trigger_full_restart`: reset to gear 2
        // BEFORE calling `update_vehicle(&v_g2, ...)`, with a callback firing in between!
        ae_live.update_vehicle(&v_g4, &CarInputs::default(), SurfaceType::Tarmac, true);
        let _ = ae_live.mix_offline(8000);
        ae_live.reset_stage_audio_with_gear(2);
        let mid_block = ae_live.mix_offline(512);
        ae_live.update_vehicle(&v_g2, &CarInputs::default(), SurfaceType::Tarmac, true);
        let after_block = ae_live.mix_offline(9600);

        // Clean reference initialized directly to gear 2 (zero shift).
        ae_ref.reset_stage_audio_with_gear(2);
        ae_ref.update_vehicle(&v_g2, &CarInputs::default(), SurfaceType::Tarmac, true);
        let _ = ae_ref.mix_offline(512);
        let ref_block = ae_ref.mix_offline(9600);

        let mid_peak = mid_block.iter().fold(0.0f32, |a, &x| a.max(x.abs()));
        let after_diff = rms(
            &after_block
                .iter()
                .zip(&ref_block)
                .map(|(a, b)| a - b)
                .collect::<Vec<_>>(),
        );
        assert!(
            mid_peak < 1e-5 && after_diff < 1e-5,
            "live restart with reset_stage_audio_with_gear(2) must emit zero false 4->2 shift: mid_peak={mid_peak:.6} after_diff={after_diff:.6}"
        );
    }

    // ------------------------------------------------------------------------
    // R2 #2: Gravel pings run indefinitely (> 60 s / > 600 pings) with ZERO
    //        `reclaim_retired()` calls and ZERO producer commands (0 retired Arcs)!
    // ------------------------------------------------------------------------
    {
        let ping_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.6; 256],
        });
        let eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut m = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None])
            .with_ambient_clips(AmbientAudioClips {
                gravel_pings: vec![ping_clip],
                ..AmbientAudioClips::default()
            });
        m.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            wind_ambient: 0.0,
            gravel_debris_rate: 1.0,
            camera_distance_m: 1.0, // within retail `CGravelSnd::Update` (`0x004d7535`) MinDistance = 1.0 m
            master_volume: 1.0,
            ..AudioVehicleParams::default()
        });
        let mut block = vec![0.0f32; 256 * 2];
        let total_blocks = (60 * 48_000) / 256; // 60 full seconds (> 31.887 s old 512-ping wall!)
        let late_start_block = (50 * 48_000) / 256;
        let mut late_active_blocks = 0usize;
        let mut late_peak = 0.0f32;
        for b in 0..total_blocks {
            m.mix_interleaved(&mut block, 2);
            if b >= late_start_block {
                let p = block.iter().fold(0.0f32, |a, &x| a.max(x.abs()));
                if p > 0.05 {
                    late_active_blocks += 1;
                    late_peak = late_peak.max(p);
                }
            }
        }
        assert!(
            late_active_blocks >= 40 && late_peak > 0.10,
            "gravel pings must still fire past 50..60 s with zero reclaim calls: active_blocks={late_active_blocks} peak={late_peak:.4}"
        );
        assert_eq!(
            m.retired_count(),
            0,
            "scalar gravel ping voice pool must consume 0 retirement slots"
        );
    }

    // ------------------------------------------------------------------------
    // R2 #4: Exige `backfire_ext` honors live 3D listener `distance` & `event cone angle`
    //        (5 m / 0 deg audible vs 500 m / 170 deg silent) AND 192/384 kHz interior dwell
    //        fully converges to 0.0 exterior mix (zero exterior cue leak!).
    // ------------------------------------------------------------------------
    let exige_path = root.join("AudioFMOD/Exige_S_RGT.bank");
    if exige_path.is_file() {
        let resolved = ResolvedFmodBank {
            bank_name: "Exige_S_RGT.bank".to_string(),
            bank_path: exige_path,
            strings_path: Some(root.join("AudioFMOD/Exige_S_RGT.strings.bank")),
            master_volume: 1.0,
        };
        let render_backfire_at = |dist_m: f32, cone_deg: f32| {
            let mut synth = FmodBankSynth::load(&root, &resolved).unwrap().0;
            let p = AudioVehicleParams {
                engine_rpm: 4000.0,
                engine_running: true,
                starter_active: false,
                interior_view: false,
                camera_distance_m: dist_m,
                camera_cone_deg: cone_deg,
                ..AudioVehicleParams::default()
            };
            synth.sync_listener_from_params(&p);
            let mut base = synth.clone();
            assert!(synth.trigger_backfire(false, 1.0, 0.5, 0.25));
            let mut diff = Vec::with_capacity(8_000);
            for _ in 0..8_000 {
                let (l, r) = synth.next_stereo_sample(&p, 48_000.0, 1.0);
                let (bl, br) = base.next_stereo_sample(&p, 48_000.0, 1.0);
                diff.push(0.5 * ((l - bl) + (r - br)));
            }
            rms(&diff)
        };
        let near_rms = render_backfire_at(5.0, 0.0);
        let far_rms = render_backfire_at(500.0, 170.0);
        assert!(
            near_rms > 0.01 && far_rms < 1e-6,
            "Exige backfire_ext must be audible at 5 m/0 deg ({near_rms:.5}) and silent at 500 m/170 deg ({far_rms:.6})"
        );

        // Also test via full `AudioEngine` pipeline (`update_vehicle_with_camera` + `ExhaustBackfire`).
        let run_exige_ae = |dist_m: f32, cone_deg: f32| {
            let mut ae_trig = AudioEngine::new_for_slot(&root, None, "Exige_S_RGT", true);
            let mut ae_base = AudioEngine::new_for_slot(&root, None, "Exige_S_RGT", true);
            assert!(
                ae_trig
                    .fmod_bank
                    .as_ref()
                    .is_some_and(|b| b.bank_name.eq_ignore_ascii_case("Exige_S_RGT.bank")),
                "expected Exige_S_RGT.bank, got {:?}",
                ae_trig.fmod_bank
            );
            ae_trig.set_environment_audio(0.0, 0.0, 0.0);
            ae_base.set_environment_audio(0.0, 0.0, 0.0);
            let v_run = VehicleState {
                engine_rpm: 4000.0,
                stalled: false,
                starter_active: false,
                gear_idx: 2,
                ..VehicleState::default()
            };
            ae_trig.update_vehicle_with_camera(
                &v_run,
                &CarInputs::default(),
                SurfaceType::Tarmac,
                false,
                dist_m,
                cone_deg,
            );
            ae_base.update_vehicle_with_camera(
                &v_run,
                &CarInputs::default(),
                SurfaceType::Tarmac,
                false,
                dist_m,
                cone_deg,
            );
            ae_trig.handle_stage_events(&[StageEvent::ExhaustBackfire { intensity: 1.0 }]);
            let p_trig = ae_trig.mix_offline(8_000);
            let p_base = ae_base.mix_offline(8_000);
            let diff: Vec<f32> = p_trig.iter().zip(&p_base).map(|(a, b)| a - b).collect();
            rms(&diff)
        };
        let near_ae = run_exige_ae(5.0, 0.0);
        let far_ae = run_exige_ae(500.0, 170.0);
        assert!(
            near_ae > 0.005 && far_ae < 1e-6,
            "AudioEngine Exige backfire_ext 5 m ({near_ae:.5}) vs 500 m ({far_ae:.6}) must honor 3D distance"
        );

        // High-SR (192 kHz & 384 kHz) 550 ms settled interior view must NOT leak exterior backfire!
        for &sr in &[192_000.0f32, 384_000.0f32] {
            let mut s_trig = FmodBankSynth::load(&root, &resolved).unwrap().0;
            s_trig.prepare(sr);
            let p_int = AudioVehicleParams {
                engine_rpm: 4000.0,
                engine_running: true,
                starter_active: false,
                interior_view: true,
                camera_distance_m: 5.0,
                camera_cone_deg: 0.0,
                ..AudioVehicleParams::default()
            };
            let dwell = (0.550 * sr) as usize;
            for _ in 0..dwell {
                let _ = s_trig.next_stereo_sample(&p_int, sr, 1.0);
            }
            let mut s_base = s_trig.clone();
            assert!(s_trig.trigger_backfire(false, 1.0, 0.5, 0.25));
            let mut peak_delta = 0.0f32;
            for _ in 0..4096 {
                let (l0, r0) = s_base.next_stereo_sample(&p_int, sr, 1.0);
                let (l1, r1) = s_trig.next_stereo_sample(&p_int, sr, 1.0);
                peak_delta = peak_delta.max((l1 - l0).abs()).max((r1 - r0).abs());
            }
            assert_eq!(
                peak_delta, 0.0,
                "Exige exterior backfire during 550 ms settled interior @ {sr} Hz must emit 0.0 delta, got {peak_delta:.9}"
            );
        }
    }

    // ------------------------------------------------------------------------
    // R2 #5: 3,500 ms Echo exact arrival at 48 & 384 kHz + FmodDiscreteRuntime
    //        500 ms 90% feedback Echo alive at 3.0 s (~0.442867) AND cleanly
    //        cleared on silence so a silent retrigger emits 0.0!
    // ------------------------------------------------------------------------
    for &(sr, expected_idx) in &[(48_000.0f32, 168_000usize), (384_000.0f32, 1_344_000usize)] {
        let mut echo = BusDspChain::from_effects_for_sr(
            &[FmodBusEffect {
                guid: make_guid(150),
                dsp_type: 6,
                bypassed: false,
                kind: FmodDspEffectKind::Echo {
                    delay_ms: 3500.0,
                    feedback_pct: 0.0,
                    dry_db: -80.0,
                    wet_db: 0.0,
                },
                param_curves: Vec::new(),
            }],
            sr,
        );
        let mut first_wet = None;
        for i in 0..=expected_idx + 16 {
            let y = echo.process(if i == 0 { 1.0 } else { 0.0 }, sr);
            if y.abs() > 0.5 && first_wet.is_none() {
                first_wet = Some(i);
            }
        }
        assert_eq!(
            first_wet,
            Some(expected_idx),
            "3500 ms Echo @ {sr} Hz must arrive at exact sample {expected_idx}, got {first_wet:?}"
        );
    }
    {
        let echo_fx = FmodBusEffect {
            guid: make_guid(151),
            dsp_type: 6,
            bypassed: false,
            kind: FmodDspEffectKind::Echo {
                delay_ms: 500.0,
                feedback_pct: 90.0,
                dry_db: -80.0,
                wet_db: 0.0,
            },
            param_curves: Vec::new(),
        };
        let mut ref_chain = BusDspChain::from_effects_for_sr(std::slice::from_ref(&echo_fx), 48_000.0);
        let mut ref_at_3s = 0.0f32;
        for i in 0..=144_000 {
            let y = ref_chain.process(if i == 0 { 1.0 } else { 0.0 }, 48_000.0);
            if i == 144_000 {
                ref_at_3s = y;
            }
        }

        let mut dpool = HashMap::new();
        let mut imp = vec![0.0f32; 16];
        imp[0] = 1.0;
        dpool.insert((0, 0), make_pcm_loop(48_000, imp));
        dpool.insert((0, 1), make_pcm_loop(48_000, vec![0.0; 16]));
        let g_tr = make_guid(152);
        let dgraph = FmodEventGraph {
            guid: make_guid(153),
            path: "event:/echo_tail_test".to_string(),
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
                    range_gates: vec![("state".to_string(), 0.5, 1.0)],
                    looping: false,
                    loop_count: 0,
                    base_volume_db: 0.0,
                    base_pitch_semitones: 0.0,
                    autopitch_param: None,
                    autopitch_root: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: Vec::new(),
                    gain_paths: Vec::new(),
                    output_bus: g_tr,
                    has_authored_routing: true,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                },
                FmodLayerInstrument {
                    samples: vec![FmodSampleRef {
                        snd_index: 0,
                        sample_index: 1,
                        sample_name: "silent".to_string(),
                        weight: 100.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    }],
                    is_playlist: false,
                    range_gates: vec![("state".to_string(), 0.0, 0.4)],
                    looping: false,
                    loop_count: 0,
                    base_volume_db: 0.0,
                    base_pitch_semitones: 0.0,
                    autopitch_param: None,
                    autopitch_root: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: Vec::new(),
                    gain_paths: Vec::new(),
                    output_bus: g_tr,
                    has_authored_routing: true,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                },
            ],
            bus_effects: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: g_tr,
                pre_ops: vec![FmodBusOp::Dsp(echo_fx)],
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: Vec::new(),
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut drt = rbr_audio::FmodDiscreteRuntime::from_graph(&dgraph, &dpool, 48_000.0).unwrap();
        let p_imp = FmodEvalParams {
            state: 0.8,
            ..Default::default()
        };
        assert!(drt.trigger(&p_imp, 0.0, 1.0));
        let mut disc_at_3s = 0.0f32;
        for i in 0..=144_000 {
            let (l, _) = drt.next_stereo_sample(48_000.0, 1.0);
            if i == 144_000 {
                disc_at_3s = l;
            }
        }
        assert!(
            ref_at_3s > 0.40 && (disc_at_3s - ref_at_3s).abs() < 1e-4,
            "discrete 500 ms 90% Echo at 3.0 s must match standalone chain ({ref_at_3s:.6}), got {disc_at_3s:.6}"
        );
        // Drain until energy-gated tail completes & clears delay lines (90% feedback decays < 1e-6 by ~70 s).
        let mut steps = 0usize;
        while drt.is_active() && steps < 48_000 * 90 {
            let _ = drt.next_stereo_sample(48_000.0, 1.0);
            steps += 1;
        }
        assert!(!drt.is_active(), "discrete echo tail must settle to inactive once below -120 dB");
        // Retriggering with a silent clip MUST emit exact 0.0 (no stale echo!).
        let p_sil = FmodEvalParams {
            state: 0.2,
            ..Default::default()
        };
        assert!(drt.trigger(&p_sil, 0.0, 1.0));
        let mut stale_peak = 0.0f32;
        for _ in 0..48_000 {
            let (l, r) = drt.next_stereo_sample(48_000.0, 1.0);
            stale_peak = stale_peak.max(l.abs()).max(r.abs());
        }
        assert_eq!(
            stale_peak, 0.0,
            "silent retrigger after discrete echo settles must emit 0.0 (no stale echo), got {stale_peak:.6}"
        );
    }

    // ------------------------------------------------------------------------
    // R2 #6: Replay music with empty 0-frame `Music0=a.wav`, valid `Music1=b.wav (+0.2)`,
    //        and valid `Music2=c.wav (-0.2)`: slot 1 MUST report `b.wav` AND play positive `b.wav`!
    // ------------------------------------------------------------------------
    {
        let tmp = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/test_replay_music_empty_pred");
        let _ = fs::remove_dir_all(&tmp);
        fs::create_dir_all(tmp.join("Audio/Music")).unwrap();
        let empty_wav = build_pcm16_wav(48_000, 2, &[]);
        let pos_b = build_pcm16_wav(48_000, 2, &vec![(0.25 * 32767.0) as i16; 4800 * 2]);
        let neg_c = build_pcm16_wav(48_000, 2, &vec![(-0.25 * 32767.0) as i16; 4800 * 2]);
        fs::write(tmp.join("Audio/Music/a.wav"), empty_wav).unwrap();
        fs::write(tmp.join("Audio/Music/b.wav"), pos_b).unwrap();
        fs::write(tmp.join("Audio/Music/c.wav"), neg_c).unwrap();
        fs::write(
            tmp.join("Audio/Sound.ini"),
            "[MUSICPC::FRONTEND]\nMusic = \"Audio\\Music\\b.wav\"\n\
             [MUSICPC::REPLAY]\nRandom = false\n\
             Music0 = \"Audio\\Music\\a.wav\"\n\
             Music1 = \"Audio\\Music\\b.wav\"\n\
             Music2 = \"Audio\\Music\\c.wav\"\n",
        )
        .unwrap();

        let mut ae = AudioEngine::new_with_stage_options(&tmp, None, "synthetic", true, 1, 0);
        ae.set_vehicle_paused(true);
        ae.set_music_mode(MusicMode::Replay);
        assert_eq!(ae.replay_music_track.as_deref(), Some("Audio/Music/b.wav"));
        let _ = ae.mix_offline(16_000);
        let pcm = ae.mix_offline(4800);
        let mean: f32 = pcm.iter().copied().sum::<f32>() / pcm.len() as f32;
        assert!(
            mean > 0.04,
            "slot 1 with empty Music0=a.wav must report AND play positive b.wav (not negative c.wav!), got mean={mean:.6}"
        );
        let _ = fs::remove_dir_all(&tmp);
    }
}

#[test]
fn r4_closes_all_signoff_r3_findings() {
    let root = game_root();

    // ------------------------------------------------------------------------
    // R3 #4: Shipped `DS3_R1.bank` `backfire_ext` (instrument-level `distance` curve)
    //        updates mid-cue when the listener moves from 5 m to 500 m via AudioEngine!
    // ------------------------------------------------------------------------
    if root.join("AudioFMOD/DS3_R1.bank").is_file() {
        let run_ds3 = |move_far_mid_cue: bool, start_far: bool| {
            let mut ae = AudioEngine::new_for_slot(&root, None, "DS3_R1", true);
            let mut ae_base = AudioEngine::new_for_slot(&root, None, "DS3_R1", true);
            assert!(
                ae.fmod_bank
                    .as_ref()
                    .is_some_and(|b| b.bank_name.eq_ignore_ascii_case("DS3_R1.bank")),
                "expected DS3_R1.bank, got {:?}",
                ae.fmod_bank
            );
            ae.set_environment_audio(0.0, 0.0, 0.0);
            ae_base.set_environment_audio(0.0, 0.0, 0.0);
            let v_run = VehicleState {
                engine_rpm: 4000.0,
                stalled: false,
                starter_active: false,
                gear_idx: 2,
                ..VehicleState::default()
            };
            let d0 = if start_far { 500.0 } else { 5.0 };
            ae.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, d0, 0.0);
            ae_base.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, d0, 0.0);
            ae.handle_stage_events(&[StageEvent::ExhaustBackfire { intensity: 1.0 }]);
            let _head = ae.mix_offline(512);
            let _head_b = ae_base.mix_offline(512);
            if move_far_mid_cue {
                ae.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, 500.0, 0.0);
                ae_base.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, 500.0, 0.0);
            }
            let tail = ae.mix_offline(9600);
            let tail_b = ae_base.mix_offline(9600);
            let diff: Vec<f32> = tail.iter().zip(&tail_b).map(|(a, b)| a - b).collect();
            rms(&diff)
        };
        let steady_near = run_ds3(false, false);
        let steady_far = run_ds3(false, true);
        let moved_far = run_ds3(true, false);
        assert!(
            steady_near > 0.01 && steady_far < 1e-6 && moved_far < steady_near * 0.2,
            "DS3_R1 backfire_ext instrument distance curve must refresh mid-cue: near={steady_near:.6} far={steady_far:.6} moved={moved_far:.6}"
        );

        // Sol R4 #3: Triggering DS3_R1 backfire_ext OUT OF RANGE (500 m) and moving INTO RANGE
        // (5 m) after 512 frames must keep the eligible voice advancing and become audible on approach!
        let mut ae_app = AudioEngine::new_for_slot(&root, None, "DS3_R1", true);
        let mut ae_app_base = AudioEngine::new_for_slot(&root, None, "DS3_R1", true);
        ae_app.set_environment_audio(0.0, 0.0, 0.0);
        ae_app_base.set_environment_audio(0.0, 0.0, 0.0);
        let v_run = VehicleState {
            engine_rpm: 4000.0,
            stalled: false,
            starter_active: false,
            gear_idx: 2,
            ..VehicleState::default()
        };
        ae_app.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, 500.0, 0.0);
        ae_app_base.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, 500.0, 0.0);
        ae_app.handle_stage_events(&[StageEvent::ExhaustBackfire { intensity: 1.0 }]);
        let head_far_p = ae_app.mix_offline(512);
        let head_far_b = ae_app_base.mix_offline(512);
        let head_far: Vec<f32> = head_far_p.iter().zip(&head_far_b).map(|(a, b)| a - b).collect();
        ae_app.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, 5.0, 0.0);
        ae_app_base.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, 5.0, 0.0);
        let tail_near_p = ae_app.mix_offline(9600);
        let tail_near_b = ae_app_base.mix_offline(9600);
        let tail_near: Vec<f32> = tail_near_p.iter().zip(&tail_near_b).map(|(a, b)| a - b).collect();
        assert!(
            rms(&head_far) < 1e-6 && rms(&tail_near) > steady_near * 0.6,
            "DS3_R1 backfire_ext started at 500 m must be silent far ({:.6}) and audible on approach ({:.6} vs near {steady_near:.6})",
            rms(&head_far),
            rms(&tail_near)
        );
    }

    // ------------------------------------------------------------------------
    // R3 #5 & Bonus:
    // (a) Distance-muting a track bus fader MUST NOT erase a live pre-fader Echo tail!
    // (b) A rejected trigger MUST NOT mutate an existing active voice's bus gains!
    // ------------------------------------------------------------------------
    {
        let echo_fx = FmodBusEffect {
            guid: make_guid(160),
            dsp_type: 6,
            bypassed: false,
            kind: FmodDspEffectKind::Echo {
                delay_ms: 500.0,
                feedback_pct: 90.0,
                dry_db: -80.0,
                wet_db: 0.0,
            },
            param_curves: Vec::new(),
        };
        let dist_curve = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -80.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let mut dpool = HashMap::new();
        let mut imp = vec![0.0f32; 16];
        imp[0] = 0.8;
        dpool.insert((0, 0), make_pcm_loop(48_000, imp));
        dpool.insert((0, 1), make_pcm_loop(48_000, vec![0.8; 256]));
        let g_tr = make_guid(161);
        let dgraph = FmodEventGraph {
            guid: make_guid(162),
            path: "event:/prefader_echo_mute_test".to_string(),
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
                    range_gates: vec![("state".to_string(), 0.5, 1.0)],
                    looping: false,
                    loop_count: 0,
                    base_volume_db: 0.0,
                    base_pitch_semitones: 0.0,
                    autopitch_param: None,
                    autopitch_root: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: Vec::new(),
                    gain_paths: Vec::new(),
                    output_bus: g_tr,
                    has_authored_routing: true,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                },
                FmodLayerInstrument {
                    samples: vec![FmodSampleRef {
                        snd_index: 0,
                        sample_index: 1,
                        sample_name: "tone".to_string(),
                        weight: 100.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    }],
                    is_playlist: false,
                    range_gates: vec![("state".to_string(), 0.2, 0.4)],
                    looping: false,
                    loop_count: 0,
                    base_volume_db: 0.0,
                    base_pitch_semitones: 0.0,
                    autopitch_param: None,
                    autopitch_root: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: Vec::new(),
                    gain_paths: Vec::new(),
                    output_bus: g_tr,
                    has_authored_routing: true,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                },
            ],
            bus_effects: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: g_tr,
                pre_ops: vec![FmodBusOp::Dsp(echo_fx)],
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: vec![dist_curve],
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };

        // (a) Trigger near, mute via distance=500 during [1, 36000), return near at 36000 ->
        //     sample 48000 (1.0 s) MUST still emit `0.8 * 0.9 = 0.72` (NOT wiped to 0.0)!
        let mut drt = rbr_audio::FmodDiscreteRuntime::from_graph(&dgraph, &dpool, 48_000.0).unwrap();
        let p_near = FmodEvalParams {
            state: 0.8,
            distance_m: 0.0,
            ..Default::default()
        };
        let p_far = FmodEvalParams {
            distance_m: 500.0,
            ..p_near
        };
        assert!(drt.trigger(&p_near, 0.0, 1.0));
        let mut at_1s = 0.0f32;
        for i in 0..=48_000 {
            if i == 1 {
                drt.update_listener_bus_gains(&p_far);
            } else if i == 36_000 {
                drt.update_listener_bus_gains(&p_near);
            }
            let (l, _) = drt.next_stereo_sample(48_000.0, 1.0);
            if i == 48_000 {
                at_1s = l;
            }
        }
        assert!(
            (at_1s - 0.72).abs() < 1e-4,
            "distance-muting fader must NOT erase live pre-fader Echo tail: expected 0.72, got {at_1s:.6}"
        );

        // (b) Rejected trigger (`state = 0.0` ineligible, `distance_m = 500.0`) MUST NOT zero out
        //     an existing active voice's bus gains!
        let mut drt2 = rbr_audio::FmodDiscreteRuntime::from_graph(&dgraph, &dpool, 48_000.0).unwrap();
        let p_tone = FmodEvalParams {
            state: 0.3,
            distance_m: 0.0,
            ..Default::default()
        };
        assert!(drt2.trigger(&p_tone, 0.0, 1.0));
        // Advance 24000 samples (so tone finishes -> wait: sample 0..255 with dry=-80dB; check with dry=0dB via separate check below).
        let _ = drt2.next_stereo_sample(48_000.0, 1.0);
        let p_reject = FmodEvalParams {
            state: 0.0, // ineligible!
            distance_m: 500.0,
            ..Default::default()
        };
        assert!(!drt2.trigger(&p_reject, 0.0, 1.0));
        // Even without calling `update_listener_bus_gains`, sample 24000 (first echo of tone[0]=0.8) MUST stay `0.8` (not muted to 0.0 by rejected trigger!).
        let mut echo0 = 0.0f32;
        for i in 1..=24_000 {
            let (l, _) = drt2.next_stereo_sample(48_000.0, 1.0);
            if i == 24_000 {
                echo0 = l;
            }
        }
        assert!(
            (echo0 - 0.8).abs() < 1e-4,
            "rejected trigger must not mute existing active voice bus fader: expected 0.8, got {echo0:.6}"
        );
    }

    // ------------------------------------------------------------------------
    // R3 #6: Replay music empty pool returns `None` AND loose `Audio/Music/cy.ogg`
    //        is chosen before frontend fallback when configured tracks are unplayable!
    // ------------------------------------------------------------------------
    {
        let tmp_empty =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/test_replay_music_all_empty");
        let _ = fs::remove_dir_all(&tmp_empty);
        fs::create_dir_all(tmp_empty.join("Audio/Music")).unwrap();
        fs::write(tmp_empty.join("Audio/Music/empty.wav"), build_pcm16_wav(48_000, 2, &[])).unwrap();
        fs::write(
            tmp_empty.join("Audio/Sound.ini"),
            "[MUSICPC::FRONTEND]\nMusic = \"Audio\\Music\\missing_fe.wav\"\n\
             [MUSICPC::REPLAY]\nRandom = false\nMusic0 = \"Audio\\Music\\empty.wav\"\n",
        )
        .unwrap();
        let mut ae_empty = AudioEngine::new_with_stage_options(&tmp_empty, None, "synthetic", true, 0, 0);
        ae_empty.set_vehicle_paused(true);
        ae_empty.set_music_mode(MusicMode::Replay);
        assert_eq!(
            ae_empty.replay_music_track, None,
            "when zero playable replay tracks exist, replay_music_track must be None (not empty.wav!)"
        );
        let _ = fs::remove_dir_all(&tmp_empty);

        let tmp_cy =
            PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/test_replay_music_loose_cy");
        let _ = fs::remove_dir_all(&tmp_cy);
        fs::create_dir_all(tmp_cy.join("Audio/Music")).unwrap();
        // Copy a real playable `.ogg` from shipped assets if available, else write a valid WAV named `cy.ogg`?
        // Note: `load_audio_file_stereo` auto-detects RIFF/WAV vs Ogg magic!
        let pos_cy = build_pcm16_wav(48_000, 2, &vec![(0.30 * 32767.0) as i16; 4800 * 2]);
        let neg_fe = build_pcm16_wav(48_000, 2, &vec![(-0.30 * 32767.0) as i16; 4800 * 2]);
        fs::write(tmp_cy.join("Audio/Music/cy.ogg"), pos_cy).unwrap();
        fs::write(tmp_cy.join("Audio/Music/frontend.wav"), neg_fe).unwrap();
        fs::write(
            tmp_cy.join("Audio/Sound.ini"),
            "[MUSICPC::FRONTEND]\nMusic = \"Audio\\Music\\frontend.wav\"\n\
             [MUSICPC::REPLAY]\nRandom = false\nMusic0 = \"Audio\\Music\\missing.wav\"\n",
        )
        .unwrap();
        let mut ae_cy = AudioEngine::new_with_stage_options(&tmp_cy, None, "synthetic", true, 0, 0);
        ae_cy.set_vehicle_paused(true);
        ae_cy.set_music_mode(MusicMode::Replay);
        assert_eq!(
            ae_cy.replay_music_track.as_deref(),
            Some("Audio/Music/cy.ogg"),
            "loose playable Audio/Music/cy.ogg must take priority over frontend music fallback"
        );
        let _ = ae_cy.mix_offline(16_000);
        let pcm = ae_cy.mix_offline(4800);
        let mean: f32 = pcm.iter().copied().sum::<f32>() / pcm.len() as f32;
        assert!(
            mean > 0.05,
            "loose cy.ogg fallback must render positive cy.ogg (not negative frontend.wav!), got mean={mean:.6}"
        );
        let _ = fs::remove_dir_all(&tmp_cy);
    }

    // ------------------------------------------------------------------------
    // R3 #3: `ReplayRecorder` records exact 300 Hz substep-integrated `unwrapped_spin_angle`
    //        under braking (matching realized substep sum, NOT final_omega * frame_dt!).
    // ------------------------------------------------------------------------
    {
        let mut rec = rbr_gameplay::ReplayRecorder::new(
            "test_stage".to_string(),
            "test_car".to_string(),
            "test_pack".to_string(),
        );
        let mut v = VehicleState::default();
        rec.record_step(0.0, &v, &CarInputs::default(), 0.0);
        // Simulate 10 braking substeps @ 1/300 s where angular_velocity decelerates from 100 -> 55 rad/s:
        let mut expected_spin = 0.0f32;
        let sub_dt = 1.0f32 / 300.0;
        for step in 0..10 {
            let omega = 100.0 - (step as f32) * 5.0; // final step omega = 55.0 rad/s!
            expected_spin += omega * sub_dt;
            for w in &mut v.wheels {
                w.angular_velocity = omega;
                w.unwrapped_spin_angle += omega * sub_dt;
                w.spin_angle = (w.spin_angle + omega * sub_dt).rem_euclid(std::f32::consts::TAU);
            }
        }
        rec.record_step(1.0 / 30.0, &v, &CarInputs { brake: 1.0, ..CarInputs::default() }, 1.0 / 30.0);
        let finished = rec.finish(1.0 / 30.0, 0.0);
        assert_eq!(finished.frames.len(), 2);
        let recorded_delta = finished.frames[1].wheel_spin[0] - finished.frames[0].wheel_spin[0];
        assert!(
            (recorded_delta - expected_spin).abs() < 1e-5,
            "ReplayRecorder must record exact substep spin ({expected_spin:.6}), not final_omega*dt ({:.6}); got {recorded_delta:.6}",
            55.0 / 30.0
        );
    }

    // ------------------------------------------------------------------------
    // R4 #1: `VehicleSim::reset_to_pose(..., reset_sim_time = false)` (Call-for-Help /
    //        spectator recovery / .rpl respawn) preserves cumulative `unwrapped_spin_angle`
    //        while full stage `reset()` (`reset_sim_time = true`) clears it to 0.0!
    // ------------------------------------------------------------------------
    if root.join("Maps/track-4_O.col").is_file() {
        let vfs = rbr_formats::vfs::RbrVfs::open_game_root(&root).expect("vfs");
        let surfaces = rbr_physics::SurfaceDatabase::load_from_vfs(&vfs).expect("surfaces");
        let stage = rbr_physics::StageCollision::load_stage(
            &root.join("Maps/track-4_O"),
            "dry",
            "new",
            surfaces,
        )
        .expect("load track-4_O");
        let (_, src) = rbr_physics::resolve_physics_for_car(&root, Some("Cars/XSARA/XSARA.sgc"), None)
            .expect("resolve xsara physics");
        let load_lsp = |f: &str| {
            rbr_formats::lsp::LspDocument::parse_bytes(&src.read_file(&vfs, f).unwrap()).unwrap()
        };
        let cfg = rbr_physics::CarPhysicsConfig::from_documents(
            "XSARA".to_string(),
            rbr_physics::StageSurface::Gravel,
            &load_lsp("common.lsp"),
            &load_lsp("gravel.lsp"),
            Some(&load_lsp("r_gravel.lsp")),
            None,
        )
        .expect("xsara cfg");
        let mut sim = rbr_physics::VehicleSim::new(
            cfg,
            rbr_physics::TyreCompound::default_for(rbr_physics::StageSurface::Gravel),
            &stage,
            glam::Vec3::new(0.0, 0.0, 5.0),
            glam::Vec3::NEG_Y,
        );
        // Retail `CDriveState::ctor` spawns in Neutral (`1`); engage 1st gear (`2`) for in-gear spin test.
        sim.powertrain.current_gear = 2;
        sim.powertrain.target_gear = 2;
        let throttle_in = CarInputs {
            throttle: 1.0,
            ..CarInputs::default()
        };
        for _ in 0..300 {
            sim.step_fixed_once(&stage, throttle_in);
        }
        let before = std::array::from_fn::<f32, 4, _>(|i| sim.state.wheels[i].unwrapped_spin_angle);
        assert!(
            before[0].abs() > 1.0,
            "wheels must accumulate non-trivial spin before recovery, got {before:?}"
        );
        // Pose-only recovery (`reset_sim_time = false`): MUST preserve cumulative spin!
        sim.reset_to_pose(&stage, glam::Vec3::new(0.0, 0.0, 5.0), glam::Vec3::NEG_Y, false);
        let after_cfh = std::array::from_fn::<f32, 4, _>(|i| sim.state.wheels[i].unwrapped_spin_angle);
        assert_eq!(
            after_cfh, before,
            "pose-only recovery must preserve cumulative unwrapped_spin_angle (no rewind to 0!)"
        );
        // Full stage restart (`reset()` -> `reset_sim_time = true`): MUST clear to 0.0!
        sim.reset(&stage);
        let after_full = std::array::from_fn::<f32, 4, _>(|i| sim.state.wheels[i].unwrapped_spin_angle);
        assert_eq!(after_full, [0.0; 4], "full stage reset must clear unwrapped_spin_angle to 0.0");
    }

    // ------------------------------------------------------------------------
    // R5 #3: (a) Permanently muted `-80 dB` distance curve MUST be rejected so it
    //            never silences a prior audible voice sharing the track bus!
    //        (b) Converse: positive live gain (`+10 dB` at 0 m) lifting a quiet
    //            `-78 dB` instrument above cutoff MUST be admitted at 500 m and
    //            become audible upon approaching 0 m!
    // ------------------------------------------------------------------------
    {
        let mut pool = HashMap::new();
        pool.insert((0, 0), make_pcm_loop(48_000, vec![0.5; 256]));
        pool.insert((0, 1), make_pcm_loop(48_000, vec![1.0; 256]));
        let g_tr = make_guid(170);
        let track_state_curve = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "state".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.4, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.8, y: 0.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let perm_muted_dist = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let graph_perm = FmodEventGraph {
            guid: make_guid(171),
            path: "event:/perm_muted_dist_test".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![
                FmodLayerInstrument {
                    samples: vec![FmodSampleRef {
                        snd_index: 0,
                        sample_index: 0,
                        sample_name: "active".to_string(),
                        weight: 100.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    }],
                    is_playlist: false,
                    range_gates: vec![("state".to_string(), 0.8, 1.0)],
                    looping: false,
                    loop_count: 0,
                    base_volume_db: 0.0,
                    base_pitch_semitones: 0.0,
                    autopitch_param: None,
                    autopitch_root: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: Vec::new(),
                    gain_paths: Vec::new(),
                    output_bus: g_tr,
                    has_authored_routing: true,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                },
                FmodLayerInstrument {
                    samples: vec![FmodSampleRef {
                        snd_index: 0,
                        sample_index: 0,
                        sample_name: "perm_silent".to_string(),
                        weight: 100.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    }],
                    is_playlist: false,
                    range_gates: vec![("state".to_string(), 0.2, 0.4)],
                    looping: false,
                    loop_count: 0,
                    base_volume_db: 0.0,
                    base_pitch_semitones: 0.0,
                    autopitch_param: None,
                    autopitch_root: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: vec![perm_muted_dist],
                    gain_paths: Vec::new(),
                    output_bus: g_tr,
                    has_authored_routing: true,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                },
            ],
            bus_effects: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: g_tr,
                pre_ops: Vec::new(),
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: vec![track_state_curve],
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut drt_perm =
            rbr_audio::FmodDiscreteRuntime::from_graph(&graph_perm, &pool, 48_000.0).unwrap();
        let p_hi = FmodEvalParams {
            state: 0.9,
            distance_m: 5.0,
            ..Default::default()
        };
        assert!(drt_perm.trigger(&p_hi, 0.0, 1.0));
        let before = drt_perm.next_stereo_sample(48_000.0, 1.0);
        assert!((before.0 - 0.5).abs() < 1e-4);
        // Triggering the permanently `-80 dB` distance instrument MUST return false & preserve voice 1!
        let p_lo = FmodEvalParams {
            state: 0.3,
            distance_m: 5.0,
            ..Default::default()
        };
        assert!(
            !drt_perm.trigger(&p_lo, 0.0, 1.0),
            "permanently -80 dB live curve instrument must be rejected"
        );
        let after = drt_perm.next_stereo_sample(48_000.0, 1.0);
        assert!(
            (after.0 - 0.5).abs() < 1e-4,
            "permanently muted instrument must not silence prior active voice: got {after:?}"
        );

        // (b) Converse: `-78 dB` base * `0.05` extra_gain (`6.3e-6 < 1e-5` without live lift!)
        //     with live distance curve `+10 dB @ 0 m .. -80 dB @ 500 m` MUST be admitted at 500 m
        //     and become audible (`~2e-5 > 1e-5`) on approach to 0 m!
        let lift_dist = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 10.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let graph_lift = FmodEventGraph {
            guid: make_guid(172),
            path: "event:/positive_live_lift_test".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 1,
                    sample_name: "lift".to_string(),
                    weight: 100.0,
                    volume_db: 0.0,
                    pitch_semitones: 0.0,
                }],
                is_playlist: false,
                range_gates: Vec::new(),
                looping: false,
                loop_count: 0,
                base_volume_db: -78.0,
                base_pitch_semitones: 0.0,
                autopitch_param: None,
                autopitch_root: 0.0,
                fade_curves: Vec::new(),
                volume_db_curves: vec![lift_dist],
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
                probability_pct: 100.0,
            }],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut drt_lift =
            rbr_audio::FmodDiscreteRuntime::from_graph(&graph_lift, &pool, 48_000.0).unwrap();
        let p_far = FmodEvalParams {
            distance_m: 500.0,
            ..Default::default()
        };
        assert!(
            drt_lift.trigger(&p_far, 0.0, 0.05),
            "positive live gain capable of lifting above 1e-5 cutoff must be admitted at 500 m"
        );
        let far_s = drt_lift.next_stereo_sample(48_000.0, 1.0);
        assert_eq!(far_s.0, 0.0);
        drt_lift.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 0.0,
            ..Default::default()
        });
        let near_s = drt_lift.next_stereo_sample(48_000.0, 1.0);
        assert!(
            near_s.0 > 1.5e-5,
            "positive live gain must become audible upon approach to 0 m, got {}",
            near_s.0
        );

        // --------------------------------------------------------------------
        // Sol R6 #4a: Vertical `0 -> 1` step + FmodMap peak at `0.5` is silent at EVERY distance;
        //             `trigger` MUST return `false` and preserve prior voice `(0.5, 0.5)`!
        // Sol R6 #4b: Two continuous `distance` curves with disjoint audible ranges are silent at
        //             EVERY distance; `trigger` MUST return `false` and preserve `(0.5, 0.5)`!
        // --------------------------------------------------------------------
        let build_prior_plus_silent_graph = |gid: u8, curves: Vec<rbr_formats::fmod_studio::FmodBoundCurve>| {
            let g_bus = make_guid(gid);
            let bus_state = rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "state".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.4, y: -80.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.8, y: 0.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            };
            FmodEventGraph {
                guid: make_guid(gid + 1),
                path: format!("event:/r6_4_{gid}"),
                fluctuation_length_s: 0.0,
                instruments: vec![
                    FmodLayerInstrument {
                        samples: vec![FmodSampleRef {
                            snd_index: 0,
                            sample_index: 0,
                            sample_name: "prior".to_string(),
                            weight: 100.0,
                            volume_db: 0.0,
                            pitch_semitones: 0.0,
                        }],
                        is_playlist: false,
                        range_gates: vec![("state".to_string(), 0.8, 1.0)],
                        looping: false,
                        loop_count: 0,
                        base_volume_db: 0.0,
                        base_pitch_semitones: 0.0,
                        autopitch_param: None,
                        autopitch_root: 0.0,
                        fade_curves: Vec::new(),
                        volume_db_curves: Vec::new(),
                        gain_paths: Vec::new(),
                        output_bus: g_bus,
                        has_authored_routing: true,
                        pitch_semitone_curves: Vec::new(),
                        probability_pct: 100.0,
                    },
                    FmodLayerInstrument {
                        samples: vec![FmodSampleRef {
                            snd_index: 0,
                            sample_index: 0,
                            sample_name: "silent_candidate".to_string(),
                            weight: 100.0,
                            volume_db: 0.0,
                            pitch_semitones: 0.0,
                        }],
                        is_playlist: false,
                        range_gates: vec![("state".to_string(), 0.2, 0.4)],
                        looping: false,
                        loop_count: 0,
                        base_volume_db: 0.0,
                        base_pitch_semitones: 0.0,
                        autopitch_param: None,
                        autopitch_root: 0.0,
                        fade_curves: Vec::new(),
                        volume_db_curves: curves,
                        gain_paths: Vec::new(),
                        output_bus: g_bus,
                        has_authored_routing: true,
                        pitch_semitone_curves: Vec::new(),
                        probability_pct: 100.0,
                    },
                ],
                bus_effects: Vec::new(),
                track_buses: vec![FmodBusNode {
                    guid: g_bus,
                    pre_ops: Vec::new(),
                    pre_effects: Vec::new(),
                    pre_sends: Vec::new(),
                    volume_db: 0.0,
                    volume_db_curves: vec![bus_state],
                    post_ops: Vec::new(),
                    post_effects: Vec::new(),
                    post_sends: Vec::new(),
                }],
                return_buses: Vec::new(),
                master_pre_effects: Vec::new(),
                master_post_effects: Vec::new(),
                            param_seek_speeds: Vec::new(),
            }
        };

        let stepped_map_curve = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(rbr_formats::fmod_studio::FmodMap {
                points: vec![(0.0, -80.0), (0.5, 0.0), (1.0, -80.0)],
            }),
        };
        let disjoint_a = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 10.0, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let disjoint_b = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 20.0, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: 0.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        for (label, gid, curves) in [
            ("R6#4a stepped map peak", 174u8, vec![stepped_map_curve]),
            ("R6#4b disjoint same-param curves", 176u8, vec![disjoint_a, disjoint_b]),
        ] {
            let g = build_prior_plus_silent_graph(gid, curves);
            let mut drt = rbr_audio::FmodDiscreteRuntime::from_graph(&g, &pool, 48_000.0).unwrap();
            assert!(drt.trigger(&p_hi, 0.0, 1.0));
            let s_before = drt.next_stereo_sample(48_000.0, 1.0);
            assert!((s_before.0 - 0.5).abs() < 1e-4);
            assert!(
                !drt.trigger(&p_lo, 0.0, 1.0),
                "{label}: permanently silent cue must be rejected"
            );
            let s_after = drt.next_stereo_sample(48_000.0, 1.0);
            assert!(
                (s_after.0 - 0.5).abs() < 1e-4 && (s_after.1 - 0.5).abs() < 1e-4,
                "{label}: rejected cue must preserve prior voice (0.5, 0.5), got {s_after:?}"
            );
        }

        // --------------------------------------------------------------------
        // Sol R6 #5: Narrow ramp `(0.99995, -80) -> (1.0, 0)` before vertical step `(1.0, -80)`
        //            MUST be admitted at 500 m and produce `~0.2396` PCM upon moving to `0.999996 m`!
        // Plus positive controls: shaped interior overlap (`x = 250 m`) & 2-param simultaneous mute!
        // --------------------------------------------------------------------
        let narrow_ramp_curve = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.99995, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let make_single_inst_graph = |gid: u8, curves: Vec<rbr_formats::fmod_studio::FmodBoundCurve>| FmodEventGraph {
            guid: make_guid(gid),
            path: format!("event:/r6_5_{gid}"),
            fluctuation_length_s: 0.0,
            instruments: vec![FmodLayerInstrument {
                samples: vec![FmodSampleRef {
                    snd_index: 0,
                    sample_index: 0,
                    sample_name: "s".to_string(),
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
                volume_db_curves: curves,
                gain_paths: Vec::new(),
                output_bus: FmodGuid::default(),
                has_authored_routing: false,
                pitch_semitone_curves: Vec::new(),
                probability_pct: 100.0,
            }],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let g_narrow = make_single_inst_graph(178, vec![narrow_ramp_curve]);
        let mut drt_narrow =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_narrow, &pool, 48_000.0).unwrap();
        assert!(
            drt_narrow.trigger(&p_far, 0.0, 1.0),
            "R6 #5 narrow ramp before step must be admitted when triggered at 500 m"
        );
        assert_eq!(drt_narrow.next_stereo_sample(48_000.0, 1.0).0, 0.0);
        drt_narrow.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 0.999_996,
            ..Default::default()
        });
        let near_nr = drt_narrow.next_stereo_sample(48_000.0, 1.0);
        assert!(
            (near_nr.0 - 0.239_63).abs() < 0.01,
            "R6 #5 narrow ramp must produce ~0.2396 PCM at 0.999996 m, got {near_nr:?}"
        );

        // Positive control: two shaped curves on `distance` that are BOTH `-80 dB` at endpoints
        // (`0` and `500`) yet combine to `-10 dB` in the interior (`x = 250 m`)!
        let g_interior = make_single_inst_graph(
            179,
            vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: -1.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: 0.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 1.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
            ],
        );
        let mut drt_interior =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_interior, &pool, 48_000.0).unwrap();
        assert!(
            drt_interior.trigger(&p_far, 0.0, 1.0),
            "interior-only shaped overlap at 250 m must be admitted at 500 m"
        );
        drt_interior.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 250.0,
            ..Default::default()
        });
        assert!(drt_interior.next_stereo_sample(48_000.0, 1.0).0 > 0.1);

        // Positive control: two distinct live parameters (`distance` + `event cone angle`), BOTH
        // `-80 dB` at trigger time `(500 m, 180 deg)`, admitted and audible at `(0 m, 0 deg)`!
        let g_two_param = make_single_inst_graph(
            180,
            vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "event cone angle".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 180.0, y: -80.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
            ],
        );
        let mut drt_two =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_two_param, &pool, 48_000.0).unwrap();
        assert!(
            drt_two.trigger(
                &FmodEvalParams {
                    distance_m: 500.0,
                    cone_angle_deg: 180.0,
                    ..Default::default()
                },
                0.0,
                1.0,
            ),
            "2-parameter simultaneous trigger-time mute must still admit reachable (0m, 0deg) cue"
        );
        drt_two.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 0.0,
            cone_angle_deg: 0.0,
            ..Default::default()
        });
        assert!((drt_two.next_stereo_sample(48_000.0, 1.0).0 - 0.5).abs() < 1e-4);

        // --------------------------------------------------------------------
        // Sol R7 #3: Shaped `0 -> 1` curve rounding to `1.0` before final knot + map ramp-to-step
        //            at `1.0`: MUST be admitted at 500 m and audible (~0.492 PCM) at 490 m!
        // --------------------------------------------------------------------
        let g_r7_3 = make_single_inst_graph(
            181,
            vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: -1.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: Some(rbr_formats::fmod_studio::FmodMap {
                    points: vec![
                        (0.0, -80.0),
                        (0.999_9, -80.0),
                        (1.0, 0.0),
                        (1.0, -80.0),
                    ],
                }),
            }],
        );
        let mut drt_r7_3 =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_r7_3, &pool, 48_000.0).unwrap();
        assert!(
            drt_r7_3.trigger(&p_far, 0.0, 1.0),
            "R7 #3 shaped curve with map step at raw maximum must be admitted at 500 m"
        );
        drt_r7_3.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 499.95,
            ..Default::default()
        });
        let r7_3_pcm = drt_r7_3.next_stereo_sample(48_000.0, 1.0).0;
        assert!(
            r7_3_pcm > 0.45,
            "R7 #3 cue must produce ~0.470 PCM at 499.95 m under exact FMOD exp curve, got {r7_3_pcm}"
        );

        // --------------------------------------------------------------------
        // Sol R7 #4: Opposing mapped `distance` fades (AND opposing mapped dB curves) overlapping
        //            strictly over `237..245 m` MUST be admitted at 249 m and audible at 241 m!
        // --------------------------------------------------------------------
        let linear_dist_01 = rbr_formats::fmod_studio::FmodCurve {
            points: vec![
                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
            ],
        };
        let mut g_r7_4_fade = make_single_inst_graph(182, Vec::new());
        g_r7_4_fade.instruments[0].fade_curves = vec![
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: linear_dist_01.clone(),
                map: Some(rbr_formats::fmod_studio::FmodMap {
                    points: vec![
                        (0.0, 1.0),
                        (237.0 / 500.0, 1.0),
                        (245.0 / 500.0, 0.0),
                        (1.0, 0.0),
                    ],
                }),
            },
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: linear_dist_01.clone(),
                map: Some(rbr_formats::fmod_studio::FmodMap {
                    points: vec![
                        (0.0, 0.0),
                        (237.0 / 500.0, 0.0),
                        (245.0 / 500.0, 1.0),
                        (1.0, 1.0),
                    ],
                }),
            },
        ];
        let mut drt_r7_4_fade =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_r7_4_fade, &pool, 48_000.0).unwrap();
        assert!(
            drt_r7_4_fade.trigger(
                &FmodEvalParams {
                    distance_m: 249.0,
                    ..Default::default()
                },
                0.0,
                1.0,
            ),
            "R7 #4 opposing mapped distance fades over 237..245 m must be admitted at 249 m"
        );
        drt_r7_4_fade.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 241.0,
            ..Default::default()
        });
        assert!(
            (drt_r7_4_fade.next_stereo_sample(48_000.0, 1.0).0 - 0.125).abs() < 1e-3,
            "R7 #4 opposing mapped fades must produce 0.125 PCM at 241 m"
        );

        let g_r7_4_db = make_single_inst_graph(
            183,
            vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: linear_dist_01.clone(),
                    map: Some(rbr_formats::fmod_studio::FmodMap {
                        points: vec![
                            (0.0, -35.0),
                            (237.0 / 500.0, -35.0),
                            (245.0 / 500.0, -80.0),
                            (1.0, -80.0),
                        ],
                    }),
                },
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: linear_dist_01,
                    map: Some(rbr_formats::fmod_studio::FmodMap {
                        points: vec![
                            (0.0, -80.0),
                            (237.0 / 500.0, -80.0),
                            (237.5 / 500.0, -35.0),
                            (1.0, -35.0),
                        ],
                    }),
                },
            ],
        );
        let mut drt_r7_4_db =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_r7_4_db, &pool, 48_000.0).unwrap();
        assert!(
            drt_r7_4_db.trigger(
                &FmodEvalParams {
                    distance_m: 249.0,
                    ..Default::default()
                },
                0.0,
                1.0,
            ),
            "R7 #4 opposing mapped dB curves overlapping around 237.5 m must be admitted at 249 m"
        );
        drt_r7_4_db.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 237.5,
            ..Default::default()
        });
        assert!(drt_r7_4_db.next_stereo_sample(48_000.0, 1.0).0 > 1e-4);

        // --------------------------------------------------------------------
        // Sol R7 #5: Coupled multi-parameter `(fade, dB)` Pareto trade-off on `(distance, rpms)`:
        //            each parameter offers `(fade=1.0, -42 dB)` vs `(fade=0.5, -38 dB)`.
        //            Single-param factor prefers `(1.0, -42 dB)` -> `-84 dB` muted, and single
        //            coordinate flips give `-80 dB` muted, while switching BOTH gives `-76 dB`
        //            (audible)! Plus continuous trade-off variant!
        // --------------------------------------------------------------------
        let mut g_r7_5 = make_single_inst_graph(
            184,
            vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -42.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -38.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "rpms".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -42.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 5000.0, y: -38.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
            ],
        );
        g_r7_5.instruments[0].fade_curves = vec![
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 1.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.5, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "rpms".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 1.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 5000.0, y: 0.5, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ];
        let mut drt_r7_5 =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_r7_5, &pool, 48_000.0).unwrap();
        assert!(
            drt_r7_5.trigger(
                &FmodEvalParams {
                    distance_m: 0.0,
                    rpms: 0.0,
                    ..Default::default()
                },
                0.0,
                1.0,
            ),
            "R7 #5 coupled (distance, rpms) Pareto trade-off must be admitted from (-42, -42) muted seed"
        );
        drt_r7_5.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 100.0,
            rpms: 5000.0,
            ..Default::default()
        });
        assert!(
            drt_r7_5.next_stereo_sample(48_000.0, 1.0).0 > 1.5e-5,
            "R7 #5 coupled cue must become audible at (100 m, 5000 RPM)"
        );

        // Continuous interior Pareto trade-off: neither `max_fade` (-90 dB muted) nor `max_db`
        // (`fade = 0.01`, gain `3.16e-6 < 1e-5`) is audible; only the interior `(d~280, r~2800)`!
        let mut g_r7_5_cont = make_single_inst_graph(
            185,
            vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -45.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -35.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "rpms".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -45.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 5000.0, y: -35.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
            ],
        );
        g_r7_5_cont.instruments[0].fade_curves = vec![
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 1.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: 0.1, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "rpms".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 1.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 5000.0, y: 0.1, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ];
        let mut drt_r7_5_cont =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_r7_5_cont, &pool, 48_000.0).unwrap();
        assert!(
            drt_r7_5_cont.trigger(
                &FmodEvalParams {
                    distance_m: 0.0,
                    rpms: 0.0,
                    ..Default::default()
                },
                0.0,
                1.0,
            ),
            "continuous interior Pareto trade-off must be admitted from muted endpoints"
        );

        // --------------------------------------------------------------------
        // Sol R8 #3: 17-plateau non-dominated distance skyline (`j = 0..=16`, `base = -24.5 dB`,
        //            `extra_gain = 0.46`) where ONLY `j = 12` (`125 m`) clears the gain gate!
        //            Tests BOTH single-param AND 2-param (`+ rpms`) variants!
        // --------------------------------------------------------------------
        let mut sky17_fade_pts = Vec::new();
        let mut sky17_db_pts = Vec::new();
        for j in 0..=16i32 {
            let x = 10.0 * j as f32;
            let fade = 1.5f32.powi(j - 16);
            let db = -30.0 - 2.0 * j as f32;
            sky17_fade_pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x, y: fade, shape: 0.0, point_type: 0 });
            sky17_db_pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x, y: db, shape: 0.0, point_type: 0 });
            if j != 16 {
                sky17_fade_pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x: x + 10.0, y: fade, shape: 0.0, point_type: 0 });
                sky17_db_pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x: x + 10.0, y: db, shape: 0.0, point_type: 0 });
            }
        }
        let mut g_sky17 = make_single_inst_graph(
            186,
            vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve { points: sky17_db_pts },
                map: None,
            }],
        );
        g_sky17.instruments[0].base_volume_db = -24.5;
        g_sky17.instruments[0].fade_curves.push(rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve { points: sky17_fade_pts },
            map: None,
        });
        let mut drt_sky17 =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_sky17, &pool, 48_000.0).unwrap();
        assert!(
            drt_sky17.trigger(&FmodEvalParams { distance_m: 165.0, ..Default::default() }, 0.0, 0.46),
            "R8 #3 17-plateau skyline must retain j=12 witness without thinning loss"
        );
        drt_sky17.update_listener_bus_gains(&FmodEvalParams { distance_m: 125.0, ..Default::default() });
        let sky17_pcm = drt_sky17.next_stereo_sample(48_000.0, 1.0).0;
        assert!(
            sky17_pcm > 5e-6,
            "R8 #3 17-plateau skyline must produce ~5.4e-6 PCM at 125 m, got {sky17_pcm}"
        );
        // 2-param `SKYLINE_17 + rpms` variant!
        let mut g_sky17_2p = g_sky17;
        g_sky17_2p.instruments[0].volume_db_curves.push(rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "rpms".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 6000.0, y: -1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        });
        let mut drt_sky17_2p =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_sky17_2p, &pool, 48_000.0).unwrap();
        assert!(
            drt_sky17_2p.trigger(&FmodEvalParams { distance_m: 165.0, rpms: 3000.0, ..Default::default() }, 0.0, 0.46),
            "R8 #3 2-param 17-plateau skyline must also retain j=12 witness"
        );

        // --------------------------------------------------------------------
        // Sol R8 #2a: Trigger-time-muted `+15 dB` fallback route (`exhaustpop = 0`) MUST NOT
        //             hide an independently audible live fallback route at `100 m`!
        // Sol R8 #2b: Separate `common_db` and `path_db` `-79.5 dB` mute gates on fallback routing
        //             MUST NOT merge into one sum score (retains `250 m` plateau -> `8.89e-5 PCM`)!
        // --------------------------------------------------------------------
        let mut g_r8_2a = make_single_inst_graph(187, Vec::new());
        g_r8_2a.instruments[0].has_authored_routing = true;
        g_r8_2a.instruments[0].output_bus = make_guid(188); // unattached -> fallback `gain_paths`
        g_r8_2a.instruments[0].gain_paths = vec![
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![
                    rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "distance".to_string(),
                        curve: rbr_formats::fmod_studio::FmodCurve {
                            points: vec![rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 15.0, shape: 0.0, point_type: 0 }],
                        },
                        map: None,
                    },
                    rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "exhaustpop".to_string(),
                        curve: rbr_formats::fmod_studio::FmodCurve {
                            points: vec![
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    },
                ],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                }],
            },
        ];
        let mut drt_r8_2a =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_r8_2a, &pool, 48_000.0).unwrap();
        assert!(
            drt_r8_2a.trigger(&p_far, 0.0, 1.0),
            "R8 #2a fixed-muted +15 dB route must NOT hide live 100 m route"
        );
        drt_r8_2a.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, ..Default::default() });
        assert!((drt_r8_2a.next_stereo_sample(48_000.0, 1.0).0 - 0.5).abs() < 1e-4);

        let plateau3 = |a: f32, b: f32, c: f32| rbr_formats::fmod_studio::FmodCurve {
            points: vec![
                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: a, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: a, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: b, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 200.0, y: b, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 200.0, y: c, shape: 0.0, point_type: 0 },
            ],
        };
        let mut g_r8_2b = make_single_inst_graph(
            189,
            vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: plateau3(20.0, -60.0, -40.0),
                    map: None,
                },
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "rpms".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 6000.0, y: -1.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
            ],
        );
        g_r8_2b.instruments[0].base_volume_db = -20.0;
        g_r8_2b.instruments[0].has_authored_routing = true;
        g_r8_2b.instruments[0].output_bus = make_guid(190);
        g_r8_2b.instruments[0].gain_paths = vec![rbr_formats::fmod_studio::FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: plateau3(-80.0, 15.0, -15.0),
                map: None,
            }],
        }];
        let mut drt_r8_2b =
            rbr_audio::FmodDiscreteRuntime::from_graph(&g_r8_2b, &pool, 48_000.0).unwrap();
        assert!(
            drt_r8_2b.trigger(&FmodEvalParams { distance_m: 50.0, ..Default::default() }, 0.0, 1.0),
            "R8 #2b separate common_db and path_db mute gates must admit reachable 250 m plateau"
        );
        drt_r8_2b.update_listener_bus_gains(&FmodEvalParams { distance_m: 250.0, ..Default::default() });
        let r8_2b_pcm = drt_r8_2b.next_stereo_sample(48_000.0, 1.0).0;
        assert!(
            r8_2b_pcm > 8e-5,
            "R8 #2b separate-gate cue must yield ~8.89e-5 PCM at 250 m, got {r8_2b_pcm}"
        );

        // --------------------------------------------------------------------
        // Sol R9 regressions (all 6 cases from `round9_regressions.rs`):
        // 1. `FADE_GATE`: range-max must apply `fixed_fade * live_fade > 1e-5` gate BEFORE selecting winner
        // 2. `MAPPED_ROUTE_SUM`: two sub-threshold mapped paths summing above `1e-5` at interior map knot
        // 3. `ROUTE_INTERIOR`: fallback path peaking between quarter samples (`72.5 m`)
        // 4. `EPS_DOMINANCE`: zero-epsilon branch-and-bound dominance near `1e-5` fade gate
        // 5. `SORTED_KNOT`: bit-for-bit agreement between `eval`, `eval_sorted`, `max_in_range`, and runtime
        // 6. `TWO_WIDE_PARAMS`: 27 x 28 plateaus across two live params without intermediate thinning loss
        // --------------------------------------------------------------------
        // 1. FADE_GATE
        let mut g_fg = make_single_inst_graph(
            191,
            vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 10.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 10.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            }],
        );
        g_fg.instruments[0].fade_curves = vec![
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "exhaustpop".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.001, shape: 0.0, point_type: 0 }],
                },
                map: None,
            },
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.009, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.009, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.012, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 200.0, y: 0.012, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 200.0, y: 0.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ];
        let mut drt_fg = rbr_audio::FmodDiscreteRuntime::from_graph(&g_fg, &pool, 48_000.0).unwrap();
        assert!(drt_fg.trigger(&p_far, 0.0, 1.0), "R9 FADE_GATE must admit reachable 150 m plateau");
        drt_fg.update_listener_bus_gains(&FmodEvalParams { distance_m: 150.0, ..Default::default() });
        assert!((drt_fg.next_stereo_sample(48_000.0, 1.0).0 - 6e-6).abs() < 1e-7);

        // 2. MAPPED_ROUTE_SUM
        let mapped_p = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 400.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(rbr_formats::fmod_studio::FmodMap {
                points: vec![(0.0, -80.0), (0.25, -55.0), (1.0, -80.0)],
            }),
        };
        let mut g_mrs = make_single_inst_graph(192, Vec::new());
        g_mrs.instruments[0].base_volume_db = -50.0;
        g_mrs.instruments[0].has_authored_routing = true;
        g_mrs.instruments[0].output_bus = make_guid(193);
        g_mrs.instruments[0].gain_paths = vec![
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![mapped_p.clone()],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![mapped_p],
            },
        ];
        let mut drt_mrs = rbr_audio::FmodDiscreteRuntime::from_graph(&g_mrs, &pool, 48_000.0).unwrap();
        assert!(drt_mrs.trigger(&p_far, 0.0, 1.0), "R9 MAPPED_ROUTE_SUM must admit dual mapped sum at 100 m");
        drt_mrs.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, ..Default::default() });
        assert!(drt_mrs.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        // 3. ROUTE_INTERIOR
        let mut g_ri = make_single_inst_graph(194, Vec::new());
        g_ri.instruments[0].has_authored_routing = true;
        g_ri.instruments[0].output_bus = make_guid(195);
        g_ri.instruments[0].fade_curves.push(rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        });
        g_ri.instruments[0].gain_paths = vec![rbr_formats::fmod_studio::FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -60.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            }],
        }];
        let mut drt_ri = rbr_audio::FmodDiscreteRuntime::from_graph(&g_ri, &pool, 48_000.0).unwrap();
        assert!(drt_ri.trigger(&p_far, 0.0, 0.0002), "R9 ROUTE_INTERIOR must find interior peak at 72.5 m");
        drt_ri.update_listener_bus_gains(&FmodEvalParams { distance_m: 72.5, ..Default::default() });
        assert!(drt_ri.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        // 4. EPS_DOMINANCE
        let mut g_eps = make_single_inst_graph(196, Vec::new());
        g_eps.instruments[0].fade_curves.push(rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 400.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(rbr_formats::fmod_studio::FmodMap {
                points: vec![(0.0, 10.10e-6), (0.25, 10.95e-6), (1.0, 10.10e-6)],
            }),
        });
        let mut drt_eps = rbr_audio::FmodDiscreteRuntime::from_graph(&g_eps, &pool, 48_000.0).unwrap();
        assert!(drt_eps.trigger(&p_far, 0.0, 0.95), "R9 EPS_DOMINANCE must not falsely prune near 1e-5 fade gate");
        drt_eps.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, ..Default::default() });
        assert!(drt_eps.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        // 6. TWO_WIDE_PARAMS (27 x 28 plateaus across distance & rpms, unique witness at (22, 0))
        let mut g_2w = make_single_inst_graph(197, Vec::new());
        g_2w.instruments[0].base_volume_db = -24.5;
        let add_pl = |inst: &mut FmodLayerInstrument, param: &str, n: i32, w: f32, f: fn(i32) -> (f32, f32)| {
            let mut fp = Vec::new();
            let mut dp = Vec::new();
            for i in 0..n {
                let s = w * i as f32;
                let (fv, dv) = f(i);
                fp.push(rbr_formats::fmod_studio::FmodCurvePoint { x: s, y: fv, shape: 0.0, point_type: 0 });
                dp.push(rbr_formats::fmod_studio::FmodCurvePoint { x: s, y: dv, shape: 0.0, point_type: 0 });
                if i < n - 1 {
                    fp.push(rbr_formats::fmod_studio::FmodCurvePoint { x: s + w, y: fv, shape: 0.0, point_type: 0 });
                    dp.push(rbr_formats::fmod_studio::FmodCurvePoint { x: s + w, y: dv, shape: 0.0, point_type: 0 });
                }
            }
            inst.fade_curves.push(rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: param.to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve { points: fp },
                map: None,
            });
            inst.volume_db_curves.push(rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: param.to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve { points: dp },
                map: None,
            });
        };
        add_pl(&mut g_2w.instruments[0], "distance", 27, 10.0, |i| (1.4f32.powi(i - 26), -10.0 - 2.0 * i as f32));
        add_pl(&mut g_2w.instruments[0], "rpms", 28, 100.0, |i| (0.5 + 0.01 * i as f32, -1.25 * i as f32));
        let mut drt_2w = rbr_audio::FmodDiscreteRuntime::from_graph(&g_2w, &pool, 48_000.0).unwrap();
        assert!(
            drt_2w.trigger(&FmodEvalParams { distance_m: 500.0, rpms: 50.0, ..Default::default() }, 0.0, 0.68),
            "R9 TWO_WIDE_PARAMS (27x28) must retain (22, 0) witness without thinning"
        );
        drt_2w.update_listener_bus_gains(&FmodEvalParams { distance_m: 225.0, rpms: 50.0, ..Default::default() });
        assert!(drt_2w.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        // --------------------------------------------------------------------
        // Sol R10 #1 (`REPEATED_MAPPED_RAMPS` direct & path): two `0 -> 1` ramps over
        // `[128, 128.125]` (coarse f32 grid, all 8,193 values muted) and `[128.125, 256.125]`
        // (finer f32 grid hitting map peak at `192.1328125 m` -> `0.5 PCM`)!
        // --------------------------------------------------------------------
        let peak_r10 = 0.5f32 + 1.0 / 16_384.0;
        let hw_r10 = 1.0f32 / 32_768.0;
        let witness_r10 = 128.125f32 + 128.0 * peak_r10;
        let rep_curve = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 128.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 128.125, y: 1.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 128.125, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 256.125, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: Some(rbr_formats::fmod_studio::FmodMap {
                points: vec![
                    (peak_r10 - hw_r10, -80.0),
                    (peak_r10, 0.0),
                    (peak_r10 + hw_r10, -80.0),
                ],
            }),
        };
        for in_path in [false, true] {
            let mut g = make_single_inst_graph(if in_path { 199 } else { 198 }, Vec::new());
            if in_path {
                g.instruments[0].has_authored_routing = true;
                g.instruments[0].output_bus = make_guid(200);
                g.instruments[0].gain_paths = vec![rbr_formats::fmod_studio::FmodGainPath {
                    base_volume_db: 0.0,
                    volume_db_curves: vec![rep_curve.clone()],
                }];
            } else {
                g.instruments[0].volume_db_curves = vec![rep_curve.clone()];
            }
            let mut drt = rbr_audio::FmodDiscreteRuntime::from_graph(&g, &pool, 48_000.0).unwrap();
            assert!(
                drt.trigger(&p_far, 0.0, 1.0),
                "R10 #1 (in_path={in_path}) second finer-grid ramp must not be skipped"
            );
            drt.update_listener_bus_gains(&FmodEvalParams { distance_m: witness_r10, ..Default::default() });
            assert!((drt.next_stereo_sample(48_000.0, 1.0).0 - 0.5).abs() < 1e-4);
        }

        // --------------------------------------------------------------------
        // Sol R10 #2 (`FIXED_MUTED_PLUS_ADDITIVE_LIVE` AND `joint_route_overlap` @ 150 m):
        // --------------------------------------------------------------------
        let pl_r10 = |a: f32, b: f32, c: f32| rbr_formats::fmod_studio::FmodCurve {
            points: vec![
                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: a, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 75.0, y: a, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 75.0, y: b, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 175.0, y: b, shape: 0.0, point_type: 0 },
                rbr_formats::fmod_studio::FmodCurvePoint { x: 175.0, y: c, shape: 0.0, point_type: 0 },
            ],
        };
        let mut g_r10_2 = make_single_inst_graph(
            201,
            vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: pl_r10(-10.0, 0.0, 10.0),
                map: None,
            }],
        );
        g_r10_2.instruments[0].base_volume_db = -50.0;
        g_r10_2.instruments[0].has_authored_routing = true;
        g_r10_2.instruments[0].output_bus = make_guid(202);
        g_r10_2.instruments[0].gain_paths = vec![
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![
                    rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "distance".to_string(),
                        curve: pl_r10(0.0, -80.0, -80.0),
                        map: None,
                    },
                    rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "exhaustpop".to_string(),
                        curve: rbr_formats::fmod_studio::FmodCurve {
                            points: vec![
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    },
                ],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: pl_r10(-80.0, -55.0, -80.0),
                    map: None,
                }],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: pl_r10(-80.0, -54.9, -80.0),
                    map: None,
                }],
            },
        ];
        let mut drt_r10_2 = rbr_audio::FmodDiscreteRuntime::from_graph(&g_r10_2, &pool, 48_000.0).unwrap();
        assert!(
            drt_r10_2.trigger(&p_far, 0.0, 1.0),
            "R10 #2 fixed-muted route must not shadow two additive live routes at 100 m"
        );
        drt_r10_2.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, ..Default::default() });
        assert!(drt_r10_2.next_stereo_sample(48_000.0, 1.0).0 > 5.5e-6);

        // Also test attenuated-but-unmuted conditional route (`exhaustpop = 0.25 -> -60 dB` fixed!):
        // submask iteration must drop the attenuated conditional path so it never shadows 100 m!
        drt_r10_2.reset();
        let p_far_atten = FmodEvalParams {
            distance_m: 500.0,
            exhaustpop: 0.25,
            ..Default::default()
        };
        assert!(
            drt_r10_2.trigger(&p_far_atten, 0.0, 1.0),
            "attenuated conditional route (-60 dB fixed) must not shadow two additive live routes at 100 m"
        );
        drt_r10_2.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 100.0,
            exhaustpop: 0.25,
            ..Default::default()
        });
        assert!(drt_r10_2.next_stereo_sample(48_000.0, 1.0).0 > 5.5e-6);

        // Extreme `+60 dB` fixed gain + `-75 dB` live skyline (`f64` unclamped `global_prod`):
        // must never clamp `+60 dB` down to `+40 dB` and falsely reject!
        let mut g_hi_db = make_single_inst_graph(
            205,
            vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -75.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 500.0, y: -80.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            }],
        );
        g_hi_db.instruments[0].base_volume_db = 60.0;
        g_hi_db.instruments[0].fade_curves.push(rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "throttle".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0002, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        });
        let mut drt_hi = rbr_audio::FmodDiscreteRuntime::from_graph(&g_hi_db, &pool, 48_000.0).unwrap();
        assert!(
            drt_hi.trigger(&FmodEvalParams { distance_m: 500.0, throttle: 0.0, ..Default::default() }, 0.0, 1.0),
            "unclamped f64 global_prod must admit +60 dB fixed + -75 dB live (-15 dB * 0.0002 = 3.55e-5 > 1e-5)"
        );

        // Opposing linear vol curves crossing `-79.5 dB` in the interior (both endpoints muted!):
        // pure_linear_vol_only must narrow the `-79.5` overlap and admit the audible midpoint!
        let g_cross = make_single_inst_graph(
            206,
            vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -85.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 10.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 10.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -85.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
            ],
        );
        let mut drt_cross = rbr_audio::FmodDiscreteRuntime::from_graph(&g_cross, &pool, 48_000.0).unwrap();
        assert!(
            drt_cross.trigger(&FmodEvalParams { distance_m: 0.0, ..Default::default() }, 0.0, 1.0),
            "opposing linear vol curves crossing -79.5 in interior must admit midpoint (50 m -> -37.5 + -37.5 = -75 dB)"
        );
        drt_cross.update_listener_bus_gains(&FmodEvalParams { distance_m: 50.0, ..Default::default() });
        assert!(drt_cross.next_stereo_sample(48_000.0, 1.0).0 > 8e-5);

        // `joint_route_overlap`: shared mapped peak at 150 m (`-55 dB` on both routes) dominated
        // individually by `-54 dB` at 50 m / 300 m, audible ONLY in sum at 150 m!
        let make_jro_path = |p1: f32, p2: f32| rbr_formats::fmod_studio::FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 400.0, y: 1.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: Some(rbr_formats::fmod_studio::FmodMap {
                    points: vec![
                        (0.0, -80.0),
                        (0.125, p1),
                        (0.25, -80.0),
                        (0.375, -55.0),
                        (0.5, -80.0),
                        (0.75, p2),
                        (1.0, -80.0),
                    ],
                }),
            }],
        };
        let mut g_jro = make_single_inst_graph(203, Vec::new());
        g_jro.instruments[0].base_volume_db = -50.0;
        g_jro.instruments[0].has_authored_routing = true;
        g_jro.instruments[0].output_bus = make_guid(204);
        g_jro.instruments[0].gain_paths = vec![make_jro_path(-54.0, -80.0), make_jro_path(-80.0, -54.0)];
        let mut drt_jro = rbr_audio::FmodDiscreteRuntime::from_graph(&g_jro, &pool, 48_000.0).unwrap();
        assert!(
            drt_jro.trigger(&p_far, 0.0, 1.0),
            "R10 joint_route_overlap must admit shared mapped peak at 150 m"
        );
        drt_jro.update_listener_bus_gains(&FmodEvalParams { distance_m: 150.0, ..Default::default() });
        assert!(drt_jro.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        // --------------------------------------------------------------------
        // Sol R11 regressions (all 5 Tier 2 functional findings from `solver_repros.rs`
        // and `skyline_runtime_oracle.rs`; Tier 1 `rt_branch_budget` is verified in `rt_zero_alloc.rs`):
        // --------------------------------------------------------------------
        // R11 #2: `LINEAR_MUTE_CROSSING` (direct + fallback path) keeps audible bracket side!
        let cross_curves = vec![
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -85.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -75.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 10.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -40.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ];
        for (idx, as_path) in [(210u8, false), (211u8, true)] {
            let mut g_lmc = make_single_inst_graph(idx, cross_curves.clone());
            g_lmc.instruments[0].base_volume_db = 20.0;
            if as_path {
                g_lmc.instruments[0].has_authored_routing = true;
                g_lmc.instruments[0].output_bus = make_guid(idx + 10);
                g_lmc.instruments[0].gain_paths = vec![rbr_formats::fmod_studio::FmodGainPath {
                    base_volume_db: 0.0,
                    volume_db_curves: Vec::new(),
                }];
            }
            let mut drt = rbr_audio::FmodDiscreteRuntime::from_graph(&g_lmc, &pool, 48_000.0).unwrap();
            assert!(
                drt.trigger(&p_far, 0.0, 1.0),
                "R11 #2 LINEAR_MUTE_CROSSING (path={as_path}) must admit audible side of rising -79.5 crossing"
            );
            drt.update_listener_bus_gains(&FmodEvalParams { distance_m: 56.0, ..Default::default() });
            assert!(drt.next_stereo_sample(48_000.0, 1.0).0 > 6e-5);
        }

        // R11 #3: `LINEAR_ROUTE_CAP` (1-path @ 75 m and 2-path @ 50 m) preserves `route_lin.min(4.0)` peak!
        let make_cap_graph = |seed_id: u8, n_paths: usize| {
            let mut g = make_single_inst_graph(
                seed_id,
                vec![rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -18.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                }],
            );
            g.instruments[0].base_volume_db = -55.0;
            g.instruments[0].has_authored_routing = true;
            g.instruments[0].output_bus = make_guid(seed_id + 10);
            g.instruments[0].gain_paths = (0..n_paths)
                .map(|i| rbr_formats::fmod_studio::FmodGainPath {
                    base_volume_db: -0.05 * i as f32,
                    volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "distance".to_string(),
                        curve: rbr_formats::fmod_studio::FmodCurve {
                            points: vec![
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -6.0, shape: 0.0, point_type: 0 },
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 18.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    }],
                })
                .collect();
            g
        };
        let mut drt_cap1 =
            rbr_audio::FmodDiscreteRuntime::from_graph(&make_cap_graph(212, 1), &pool, 48_000.0).unwrap();
        assert!(
            drt_cap1.trigger(&p_far, 0.0, 0.008),
            "R11 #3 LINEAR_ROUTE_CAP one path must admit interior peak at 75 m"
        );
        drt_cap1.update_listener_bus_gains(&FmodEvalParams { distance_m: 75.0, ..Default::default() });
        assert!(drt_cap1.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        let mut drt_cap2 =
            rbr_audio::FmodDiscreteRuntime::from_graph(&make_cap_graph(213, 2), &pool, 48_000.0).unwrap();
        assert!(
            drt_cap2.trigger(&p_far, 0.0, 0.005),
            "R11 #3 LINEAR_ROUTE_CAP two paths must admit interior shared route-cap peak at 50 m"
        );
        drt_cap2.update_listener_bus_gains(&FmodEvalParams { distance_m: 50.0, ..Default::default() });
        assert!(drt_cap2.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        // R11 #4a (`WEIGHTED_CONDITIONAL_SUM`) & #4b (`FOUR_CONDITIONAL_PATHS`):
        let make_peak_curve = |peaks: &[(f32, f32)]| {
            let mut pts = vec![rbr_formats::fmod_studio::FmodCurvePoint {
                x: 0.0,
                y: -80.0,
                shape: 0.0,
                point_type: 0,
            }];
            for &(x, db) in peaks {
                pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x: x - 1.0, y: -80.0, shape: 0.0, point_type: 0 });
                pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x, y: db, shape: 0.0, point_type: 0 });
                pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x: x + 1.0, y: -80.0, shape: 0.0, point_type: 0 });
            }
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve { points: pts },
                map: None,
            }
        };
        let mut g_wcs = make_single_inst_graph(214, Vec::new());
        g_wcs.instruments[0].base_volume_db = -50.0;
        g_wcs.instruments[0].has_authored_routing = true;
        g_wcs.instruments[0].output_bus = make_guid(224);
        g_wcs.instruments[0].gain_paths = vec![
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![make_peak_curve(&[(100.0, -55.0), (200.0, -54.5)])],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![
                    make_peak_curve(&[(100.0, -40.0), (300.0, -37.0)]),
                    rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "exhaustpop".to_string(),
                        curve: rbr_formats::fmod_studio::FmodCurve {
                            points: vec![
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -15.0, shape: 0.0, point_type: 0 },
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    },
                ],
            },
        ];
        let mut drt_wcs = rbr_audio::FmodDiscreteRuntime::from_graph(&g_wcs, &pool, 48_000.0).unwrap();
        assert!(
            drt_wcs.trigger(&p_far, 0.0, 1.0),
            "R11 #4a WEIGHTED_CONDITIONAL_SUM (-15 dB fixed route attenuation) must admit 100 m sum"
        );
        drt_wcs.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, ..Default::default() });
        assert!(drt_wcs.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        let active_ex = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "exhaustpop".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: -80.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let inactive_ex = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "exhaustpop".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let mut g_4c = make_single_inst_graph(215, Vec::new());
        g_4c.instruments[0].base_volume_db = -50.0;
        g_4c.instruments[0].has_authored_routing = true;
        g_4c.instruments[0].output_bus = make_guid(225);
        g_4c.instruments[0].gain_paths = vec![
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![make_peak_curve(&[(100.0, -55.0), (200.0, -54.5)]), active_ex.clone()],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![make_peak_curve(&[(100.0, -55.0), (300.0, -54.5)]), active_ex],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![make_peak_curve(&[(400.0, 0.0)]), inactive_ex.clone()],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![make_peak_curve(&[(450.0, 0.0)]), inactive_ex],
            },
        ];
        let mut drt_4c = rbr_audio::FmodDiscreteRuntime::from_graph(&g_4c, &pool, 48_000.0).unwrap();
        assert!(
            drt_4c.trigger(&p_far, 0.0, 1.0),
            "R11 #4b FOUR_CONDITIONAL_PATHS must admit active pair sum at 100 m"
        );
        drt_4c.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, ..Default::default() });
        assert!(drt_4c.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);

        // R11 #5: `SMOOTH_FIXED_FADE_GATE` (arbitrary trigger-time fixed fade selects between samples):
        let mut g_sfg = make_single_inst_graph(
            216,
            vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 12.0, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -12.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            }],
        );
        g_sfg.instruments[0].base_volume_db = 5.0;
        g_sfg.instruments[0].fade_curves = vec![
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "throttle".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.000_017_25, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.1, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.9, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
        ];
        let mut drt_sfg = rbr_audio::FmodDiscreteRuntime::from_graph(&g_sfg, &pool, 48_000.0).unwrap();
        assert!(
            drt_sfg.trigger(&p_far, 0.0, 0.85),
            "R11 #5 SMOOTH_FIXED_FADE_GATE must bisect trigger-time fade crossing and admit 62.5 m"
        );
        drt_sfg.update_listener_bus_gains(&FmodEvalParams { distance_m: 62.5, ..Default::default() });
        assert!(drt_sfg.next_stereo_sample(48_000.0, 1.0).0 > 5.5e-6);

        // R11 #6: `f64` ranking must not drop an audible `f32` runner-up at 1 ULP over 1e-5!
        let mut g_f32ru = make_single_inst_graph(
            217,
            vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -25.329_117, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 10.0, y: -25.329_117, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 10.0, y: -28.395_649, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 20.0, y: -28.395_649, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 20.0, y: -80.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            }],
        );
        g_f32ru.instruments[0].base_volume_db = 9.965_012;
        g_f32ru.instruments[0].fade_curves = vec![rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 6.899_003e-5, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 10.0, y: 6.899_003e-5, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 10.0, y: 9.820_032_6e-5, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 20.0, y: 9.820_032_6e-5, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 20.0, y: 0.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        }];
        let mut drt_f32ru = rbr_audio::FmodDiscreteRuntime::from_graph(&g_f32ru, &pool, 48_000.0).unwrap();
        assert!(
            drt_f32ru.trigger(&p_far, 0.0, 0.85),
            "R11 #6 f64 product tie-break must still test audible f32 runner-up B at 15 m"
        );
        drt_f32ru.update_listener_bus_gains(&FmodEvalParams { distance_m: 15.0, ..Default::default() });
        assert!(drt_f32ru.next_stereo_sample(48_000.0, 1.0).0 > 5.0e-6);

        // --------------------------------------------------------------------
        // Sol R12 regressions (`round12_edges.rs`):
        // - R12 #3a/3b: finite route subtotal `-85 + 42 = -43 dB` (fixed-subtotal & live-subtotal)
        // - R12 #4: 520 nondominated convex-hull weighted plateaus `(sin theta_j, cos theta_j)`
        // - R12 #5: shifted route cap at 458.5 m preceded by 25 irrelevant prefix knots
        // - R12 #6a/6b: 2-param f32 tie-break & 2-param +12 dB saturation boundary
        // - R12 Retained Gap: 2-param additive routes (independent distance & RPM peaks)
        // - Silent virtual-voice isolation: never evicts audible voices or overwrites their bus fader!
        // --------------------------------------------------------------------
        // R12 #3a: fixed subtotal -85 dB + live +42 dB = -43 dB
        let mut g_r12_3a = make_single_inst_graph(230, Vec::new());
        g_r12_3a.instruments[0].base_volume_db = -60.0;
        g_r12_3a.instruments[0].has_authored_routing = true;
        g_r12_3a.instruments[0].output_bus = make_guid(231);
        g_r12_3a.instruments[0].gain_paths = vec![
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: -60.0,
                volume_db_curves: vec![
                    rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "exhaustpop".to_string(),
                        curve: rbr_formats::fmod_studio::FmodCurve {
                            points: vec![
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -25.0, shape: 0.0, point_type: 0 },
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    },
                    make_peak_curve(&[(100.0, 42.0)]),
                ],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![make_peak_curve(&[(100.0, -43.0)])],
            },
        ];
        let mut drt_3a = rbr_audio::FmodDiscreteRuntime::from_graph(&g_r12_3a, &pool, 48_000.0).unwrap();
        assert!(drt_3a.trigger(&p_far, 0.0, 0.85), "R12 #3a fixed subtotal -85 + live +42 must admit");
        drt_3a.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, ..Default::default() });
        assert!(drt_3a.next_stereo_sample(48_000.0, 1.0).0 > 6.0e-6);

        // R12 #3b: live subtotal -85 dB (-45 + -40) + fixed +42 dB = -43 dB
        let mut g_r12_3b = make_single_inst_graph(232, Vec::new());
        g_r12_3b.instruments[0].base_volume_db = -60.0;
        g_r12_3b.instruments[0].has_authored_routing = true;
        g_r12_3b.instruments[0].output_bus = make_guid(233);
        g_r12_3b.instruments[0].gain_paths = vec![
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![
                    rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "exhaustpop".to_string(),
                        curve: rbr_formats::fmod_studio::FmodCurve {
                            points: vec![
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 42.0, shape: 0.0, point_type: 0 },
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    },
                    make_peak_curve(&[(100.0, -45.0)]),
                    make_peak_curve(&[(100.0, -40.0)]),
                ],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![make_peak_curve(&[(100.0, -43.0)])],
            },
        ];
        let mut drt_3b = rbr_audio::FmodDiscreteRuntime::from_graph(&g_r12_3b, &pool, 48_000.0).unwrap();
        assert!(drt_3b.trigger(&p_far, 0.0, 0.85), "R12 #3b live subtotal -85 + fixed +42 must admit");
        drt_3b.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, ..Default::default() });
        assert!(drt_3b.next_stereo_sample(48_000.0, 1.0).0 > 6.0e-6);

        // R12 #4: 520 nondominated convex-hull weighted plateaus `(sin theta_j, cos theta_j)`!
        const R12_TARGET: usize = 43;
        let r12_angle = |j: usize| -> f32 {
            0.2 + 0.0014 * j as f32
                + if j < R12_TARGET { 0.0 } else if j == R12_TARGET { 0.025 } else { 0.05 }
        };
        let r12_scale = 1.0e-5f32 / (10.0f32.powf(-60.0 / 20.0) * 0.85) * 1.0001;
        let mut g_r12_4 = make_single_inst_graph(234, Vec::new());
        g_r12_4.instruments[0].base_volume_db = -60.0;
        g_r12_4.instruments[0].has_authored_routing = true;
        g_r12_4.instruments[0].output_bus = make_guid(235);
        g_r12_4.instruments[0].gain_paths = [f32::sin as fn(f32) -> f32, f32::cos as fn(f32) -> f32]
            .into_iter()
            .map(|shape| {
                let mut pts = Vec::with_capacity(520 * 2 + 1);
                for j in 0..520usize {
                    let db = 20.0 * (r12_scale * shape(r12_angle(j))).log10();
                    let x = 2.0 * j as f32;
                    pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x, y: db, shape: 0.0, point_type: 0 });
                    pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x: x + 2.0, y: db, shape: 0.0, point_type: 0 });
                }
                pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x: 1040.0, y: -80.0, shape: 0.0, point_type: 0 });
                rbr_formats::fmod_studio::FmodGainPath {
                    base_volume_db: 0.0,
                    volume_db_curves: vec![
                        rbr_formats::fmod_studio::FmodBoundCurve {
                            param_name: "exhaustpop".to_string(),
                            curve: rbr_formats::fmod_studio::FmodCurve {
                                points: vec![
                                    rbr_formats::fmod_studio::FmodCurvePoint {
                                        x: 0.0,
                                        y: 20.0 * shape(r12_angle(R12_TARGET)).log10(),
                                        shape: 0.0,
                                        point_type: 0,
                                    },
                                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                                ],
                            },
                            map: None,
                        },
                        rbr_formats::fmod_studio::FmodBoundCurve {
                            param_name: "distance".to_string(),
                            curve: rbr_formats::fmod_studio::FmodCurve { points: pts },
                            map: None,
                        },
                    ],
                }
            })
            .collect();
        let mut drt_r12_4 = rbr_audio::FmodDiscreteRuntime::from_graph(&g_r12_4, &pool, 48_000.0).unwrap();
        assert!(
            drt_r12_4.trigger(&FmodEvalParams { distance_m: 1400.0, ..Default::default() }, 0.0, 0.85),
            "R12 #4 520 nondominated convex-hull weighted plateaus must admit target plateau 43"
        );
        drt_r12_4.update_listener_bus_gains(&FmodEvalParams {
            distance_m: 2.0 * R12_TARGET as f32 + 1.0,
            ..Default::default()
        });
        assert!(drt_r12_4.next_stereo_sample(48_000.0, 1.0).0 > 5.0e-6);

        // R12 #5: shifted route cap at 458.5 m preceded by 25 irrelevant prefix knots!
        let mut c_pts = Vec::new();
        let mut r_pts = Vec::new();
        for j in 0..25usize {
            let t = j as f32 / 24.0;
            c_pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x: 250.0 * t, y: 15.0 - 13.0 * t, shape: 0.0, point_type: 0 });
            r_pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x: 250.0 * t, y: -75.0 + 15.0 * t, shape: 0.0, point_type: 0 });
        }
        for (x, cy, ry) in [(260.0, 2.0, -80.0), (399.0, 0.0, -80.0), (400.0, 0.0, -6.0), (500.0, -18.0, 18.0)] {
            c_pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x, y: cy, shape: 0.0, point_type: 0 });
            r_pts.push(rbr_formats::fmod_studio::FmodCurvePoint { x, y: ry, shape: 0.0, point_type: 0 });
        }
        let mut g_r12_5 = make_single_inst_graph(
            236,
            vec![rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve { points: c_pts },
                map: None,
            }],
        );
        g_r12_5.instruments[0].base_volume_db = -55.0;
        g_r12_5.instruments[0].fade_curves = vec![rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "throttle".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.005_882_353, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        }];
        g_r12_5.instruments[0].has_authored_routing = true;
        g_r12_5.instruments[0].output_bus = make_guid(237);
        g_r12_5.instruments[0].gain_paths = vec![rbr_formats::fmod_studio::FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "exhaustpop".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 4.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 0.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve { points: r_pts },
                    map: None,
                },
            ],
        }];
        let mut drt_r12_5 = rbr_audio::FmodDiscreteRuntime::from_graph(&g_r12_5, &pool, 48_000.0).unwrap();
        assert!(
            drt_r12_5.trigger(&FmodEvalParams { distance_m: 1000.0, ..Default::default() }, 0.0, 0.85),
            "R12 #5 shifted route cap after 25 prefix knots must admit 458.5 m"
        );
        drt_r12_5.update_listener_bus_gains(&FmodEvalParams { distance_m: 458.5, ..Default::default() });
        assert!(drt_r12_5.next_stereo_sample(48_000.0, 1.0).0 > 5.2e-6);

        // R12 #6a (2-param f32 tie-break) & #6b (2-param +12 dB saturation boundary) & Retained Gap (2-param additive routes):
        let rpm_gate_fade = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "rpms".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 1.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 1.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let rpm_gate_db = rbr_formats::fmod_studio::FmodBoundCurve {
            param_name: "rpms".to_string(),
            curve: rbr_formats::fmod_studio::FmodCurve {
                points: vec![
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.0, shape: 0.0, point_type: 0 },
                    rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -80.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        g_f32ru.instruments[0].fade_curves.push(rpm_gate_fade.clone());
        g_f32ru.instruments[0].volume_db_curves.push(rpm_gate_db.clone());
        let mut drt_6a = rbr_audio::FmodDiscreteRuntime::from_graph(&g_f32ru, &pool, 48_000.0).unwrap();
        assert!(drt_6a.trigger(&p_far, 0.0, 0.85), "R12 #6a 2-param f32 tie-break must admit");
        drt_6a.update_listener_bus_gains(&FmodEvalParams { distance_m: 15.0, rpms: 50.0, ..Default::default() });
        assert!(drt_6a.next_stereo_sample(48_000.0, 1.0).0 > 5.0e-6);

        let mut g_6b = make_single_inst_graph(
            238,
            vec![
                rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 20.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                },
                rpm_gate_db,
            ],
        );
        g_6b.instruments[0].fade_curves = vec![
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "throttle".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0002, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
            rbr_formats::fmod_studio::FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: rbr_formats::fmod_studio::FmodCurve {
                    points: vec![
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.1, shape: 0.0, point_type: 0 },
                        rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: 0.9, shape: 0.0, point_type: 0 },
                    ],
                },
                map: None,
            },
            rpm_gate_fade,
        ];
        let mut drt_6b = rbr_audio::FmodDiscreteRuntime::from_graph(&g_6b, &pool, 48_000.0).unwrap();
        assert!(drt_6b.trigger(&p_far, 0.0, 0.0303), "R12 #6b 2-param +12 dB saturation boundary must admit");
        drt_6b.update_listener_bus_gains(&FmodEvalParams { distance_m: 40.0, rpms: 50.0, ..Default::default() });
        assert!(drt_6b.next_stereo_sample(48_000.0, 1.0).0 > 5.0e-6);

        let mut g_2pr = make_single_inst_graph(239, Vec::new());
        g_2pr.instruments[0].base_volume_db = -60.0;
        g_2pr.instruments[0].has_authored_routing = true;
        g_2pr.instruments[0].output_bus = make_guid(240);
        g_2pr.instruments[0].gain_paths = vec![
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![make_peak_curve(&[(100.0, -43.0)])],
            },
            rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "rpms".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: -80.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 699.0, y: -80.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 700.0, y: -43.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 701.0, y: -80.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                }],
            },
        ];
        let mut drt_2pr = rbr_audio::FmodDiscreteRuntime::from_graph(&g_2pr, &pool, 48_000.0).unwrap();
        assert!(drt_2pr.trigger(&p_far, 0.0, 0.85), "R12 2-param additive routes must admit");
        drt_2pr.update_listener_bus_gains(&FmodEvalParams { distance_m: 100.0, rpms: 700.0, ..Default::default() });
        assert!(drt_2pr.next_stereo_sample(48_000.0, 1.0).0 > 6.0e-6);

        // Silent virtual-voice isolation: admitting silent virtual voices while 8 audible voices
        // are playing MUST NOT evict any audible voice or overwrite shared bus faders!
        let g_iso_bus = make_guid(241);
        let g_virt_iso = FmodEventGraph {
            guid: make_guid(242),
            path: "event:/r12_virtual_isolation".to_string(),
            fluctuation_length_s: 0.0,
            instruments: vec![
                FmodLayerInstrument {
                    samples: vec![FmodSampleRef {
                        snd_index: 0,
                        sample_index: 0,
                        sample_name: "aud".to_string(),
                        weight: 100.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    }],
                    is_playlist: false,
                    range_gates: vec![("state".to_string(), 0.8, 1.0)],
                    looping: false,
                    loop_count: 0,
                    base_volume_db: 0.0,
                    base_pitch_semitones: 0.0,
                    autopitch_param: None,
                    autopitch_root: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: Vec::new(),
                    gain_paths: Vec::new(),
                    output_bus: g_iso_bus,
                    has_authored_routing: true,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                },
                FmodLayerInstrument {
                    samples: vec![FmodSampleRef {
                        snd_index: 0,
                        sample_index: 0,
                        sample_name: "virt".to_string(),
                        weight: 100.0,
                        volume_db: 0.0,
                        pitch_semitones: 0.0,
                    }],
                    is_playlist: false,
                    range_gates: vec![("state".to_string(), 0.2, 0.4)],
                    looping: false,
                    loop_count: 0,
                    base_volume_db: 0.0,
                    base_pitch_semitones: 0.0,
                    autopitch_param: None,
                    autopitch_root: 0.0,
                    fade_curves: Vec::new(),
                    volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                        param_name: "distance".to_string(),
                        curve: rbr_formats::fmod_studio::FmodCurve {
                            points: vec![
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                                rbr_formats::fmod_studio::FmodCurvePoint { x: 100.0, y: -80.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    }],
                    gain_paths: Vec::new(),
                    output_bus: g_iso_bus,
                    has_authored_routing: true,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                },
            ],
            bus_effects: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: g_iso_bus,
                pre_ops: Vec::new(),
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: vec![rbr_formats::fmod_studio::FmodBoundCurve {
                    param_name: "state".to_string(),
                    curve: rbr_formats::fmod_studio::FmodCurve {
                        points: vec![
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.3, y: -80.0, shape: 0.0, point_type: 0 },
                            rbr_formats::fmod_studio::FmodCurvePoint { x: 0.9, y: 0.0, shape: 0.0, point_type: 0 },
                        ],
                    },
                    map: None,
                }],
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut drt_vi = rbr_audio::FmodDiscreteRuntime::from_graph(&g_virt_iso, &pool, 48_000.0).unwrap();
        let p_aud = FmodEvalParams { state: 0.9, distance_m: 0.0, ..Default::default() };
        let p_virt = FmodEvalParams { state: 0.3, distance_m: 500.0, ..Default::default() };
        assert!(drt_vi.trigger(&p_aud, 0.0, 1.0));
        assert!((drt_vi.next_stereo_sample(48_000.0, 1.0).0 - 0.5).abs() < 1e-4);
        // Trigger a silent virtual voice with bus-muting state=0.3: must NOT mute the playing voice!
        let _ = drt_vi.trigger(&p_virt, 0.0, 1.0);
        assert!(
            (drt_vi.next_stereo_sample(48_000.0, 1.0).0 - 0.5).abs() < 1e-4,
            "silent virtual voice must not overwrite playing voice bus fader"
        );
        // Fill all 8 slots with audible voices and flood 16 silent virtual triggers: sum stays 8 * 0.5 = 4.0!
        for _ in 0..7 {
            assert!(drt_vi.trigger(&p_aud, 0.0, 1.0));
        }
        for _ in 0..16 {
            let _ = drt_vi.trigger(&p_virt, 0.0, 1.0);
        }
        assert!(
            (drt_vi.next_stereo_sample(48_000.0, 1.0).0 - 4.0).abs() < 1e-3,
            "silent virtual voices must never evict actively audible voices"
        );
    }
}

#[test]
fn r14_closes_all_six_signoff_r13_findings() {
    use rbr_audio::fmod_synth::{FmodDiscreteRuntime, FmodEvalParams, FmodPcmLoop};
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodCurve, FmodCurvePoint, FmodDspEffectKind,
        FmodEventGraph, FmodGainPath, FmodGuid, FmodLayerInstrument, FmodMap, FmodSampleRef,
    };
    use std::collections::HashMap;
    use std::sync::Arc;

    const SR: f32 = 48_000.0;
    const TRACK: FmodGuid = FmodGuid([0xA5; 16]);

    let make_curve = |param: &str, pts: &[(f32, f32)], map: Option<&[(f32, f32)]>| FmodBoundCurve {
        param_name: param.to_string(),
        curve: FmodCurve {
            points: pts
                .iter()
                .map(|&(x, y)| FmodCurvePoint { x, y, shape: 0.0, point_type: 0 })
                .collect(),
        },
        map: map.map(|m| FmodMap { points: m.to_vec() }),
    };

    let make_inst = |base_db: f32, state: f32, vols: &[FmodBoundCurve], on_track: bool| {
        FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "s".to_string(),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: vec![("state".to_string(), state, state)],
            looping: false,
            loop_count: 0,
            base_volume_db: base_db,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: vols.to_vec(),
            gain_paths: Vec::new(),
            output_bus: if on_track { TRACK } else { FmodGuid::default() },
            has_authored_routing: on_track,
            pitch_semitone_curves: Vec::new(),
            probability_pct: 100.0,
        }
    };

    let make_params = |state: f32, distance_m: f32| FmodEvalParams {
        state,
        distance_m,
        ..FmodEvalParams::default()
    };

    let mut base_pool = HashMap::new();
    base_pool.insert(
        (0, 0),
        Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 64]).unwrap()),
    );

    let assert_recovers = |label: &str, inst: FmodLayerInstrument, seed: FmodEvalParams, witness: FmodEvalParams| {
        let graph = FmodEventGraph {
            guid: FmodGuid([14; 16]),
            path: format!("event:/r14_{label}"),
            fluctuation_length_s: 0.0,
            instruments: vec![inst],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &base_pool, SR).unwrap();
        assert!(rt.trigger(&witness, 0.0, 0.85), "{label}: witness must trigger");
        let direct = rt.next_stereo_sample(SR, 1.0);
        assert!(direct.0 > 5e-6, "{label}: witness must be audible");
        rt.reset();
        let admitted = rt.trigger(&seed, 0.0, 0.85);
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
        rt.update_listener_bus_gains(&witness);
        let recovered = rt.next_stereo_sample(SR, 1.0);
        assert_eq!((admitted, recovered), (true, direct), "{label}: virtual voice recovery failed");
    };

    // 1. Sol R13 #1: f32 summation reassociation at -79.5 dB mute gate (instrument & route, plus large cancellation).
    for routed in [false, true] {
        let live = make_curve("distance", &[(0.0, -20.0), (100.0, -20.0), (100.0, -80.0)], None);
        let fixed = make_curve("throttle", &[(0.0, 0.5000042_f32)], None);
        let mut inst = make_inst(if routed { 0.0 } else { -60.0 }, 0.0, &[], false);
        if routed {
            inst.output_bus = TRACK;
            inst.has_authored_routing = true;
            inst.gain_paths = vec![FmodGainPath {
                base_volume_db: -60.0,
                volume_db_curves: vec![live, fixed],
            }];
        } else {
            inst.volume_db_curves = vec![live, fixed];
        }
        assert_recovers(
            if routed { "route_db_order" } else { "inst_db_order" },
            inst,
            make_params(0.0, 500.0),
            make_params(0.0, 0.0),
        );
    }

    // 2. Sol R13 #2: FmodMap linear-interpolation overshoot above knot max (sorted & unsorted).
    for unsorted in [false, true] {
        let mut map = vec![(-4.0, -1.0), (0.0, 1e-5), (1.0, 0.0)];
        if unsorted {
            map.push((0.5, 0.0));
        }
        let fade = make_curve("distance", &[(0.0, -1.0), (100.0, 1.0)], Some(&map));
        let witness = 50.0_f32.next_down();
        let mut inst = make_inst(3.0, 0.0, &[], false);
        inst.fade_curves.push(fade);
        assert_recovers(
            if unsorted { "unsorted_map_overshoot" } else { "sorted_map_overshoot" },
            inst,
            make_params(0.0, 500.0),
            make_params(0.0, witness),
        );
    }

    // 3. Sol R13 #3: Non-finite CURV output (`shape = NaN`) passed into MAP maps to `map.points[0].1`.
    {
        let mut db = make_curve("distance", &[(1.0, 1.0), (2.0, 1.0)], Some(&[(0.0, 0.0), (1.0, -80.0)]));
        db.curve.points[0].shape = f32::NAN;
        assert_recovers(
            "nonfinite_curv_into_map",
            make_inst(0.0, 0.0, &[db], false),
            make_params(0.0, 500.0),
            make_params(0.0, 1.5),
        );
    }

    // 4. Sol R13 #4: Single unmapped affine product guard encloses IEEE-754 f32 cancellation.
    {
        let db = make_curve("distance", &[(0.0, 0.0), (1.0, 1024.13)], None);
        let fade = make_curve("distance", &[(0.0, 1.0), (1.0, 0.000067)], None);
        let lo = 0.0_f32.next_up();
        let hi = 1.0_f32.next_down();
        let d0 = f64::from(db.eval(lo));
        let dd = f64::from(db.eval(hi)) - d0;
        let f0 = f64::from(fade.eval(lo));
        let df = f64::from(fade.eval(hi)) - f0;
        let u = -20.0 / (std::f64::consts::LN_10 * dd) - f0 / df;
        let max_continuous = (f0 + df * u) * 10.0_f64.powf((d0 + dd * u - 1024.0) / 20.0);
        let fixed_fade = (1e-5 / (max_continuous * f64::from(0.85_f32)) * (1.0 - 7e-6)) as f32;
        let witness = 0.9915841_f32;
        let mut inst = make_inst(-64.0, 0.0, &[], false);
        inst.volume_db_curves = vec![make_curve("throttle", &[(0.0, -64.0)], None); 15];
        inst.volume_db_curves.push(db);
        inst.fade_curves = vec![make_curve("throttle", &[(0.0, fixed_fade)], None), fade];
        assert_recovers(
            "affine_product_f32_enclosure",
            inst,
            make_params(0.0, 0.0),
            make_params(0.0, witness),
        );
    }

    // 5. Sol R13 #5a & #5b: Virtual-voice bus-fader lifecycle (promotion + echo-tail isolation).
    let build_pair_rt = |first: FmodLayerInstrument, mut second: FmodLayerInstrument, post: Vec<f32>, echo: bool| {
        second.samples[0].sample_index = 1;
        let mut first_samples = vec![0.0; 16];
        first_samples[0] = 0.5;
        let pool = HashMap::from([
            ((0, 0), Arc::new(FmodPcmLoop::from_mono(48_000, first_samples).unwrap())),
            ((0, 1), Arc::new(FmodPcmLoop::from_mono(48_000, post).unwrap())),
        ]);
        let effects = if echo {
            vec![FmodBusEffect {
                guid: FmodGuid([2; 16]),
                dsp_type: 6,
                bypassed: false,
                kind: FmodDspEffectKind::Echo {
                    delay_ms: 10.0,
                    feedback_pct: 0.0,
                    dry_db: 0.0,
                    wet_db: 0.0,
                },
                param_curves: Vec::new(),
            }]
        } else {
            Vec::new()
        };
        let graph = FmodEventGraph {
            guid: FmodGuid([15; 16]),
            path: "event:/r14_bus_pair".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![first, second],
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            return_buses: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: TRACK,
                pre_ops: Vec::new(),
                pre_effects: effects,
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: vec![make_curve("state", &[(0.0, -80.0), (1.0, 0.0)], None)],
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
                    param_seek_speeds: Vec::new(),
        };
        FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap()
    };

    // 5a: Promoted virtual voice adopts its own bus controls (both with and without track echo DSP).
    for with_echo in [false, true] {
        let first = make_inst(0.0, 0.0, &[], false);
        let dist = make_curve("distance", &[(0.0, 0.0), (100.0, -80.0)], None);
        let second = make_inst(0.0, 1.0, &[dist], true);
        let post: Vec<f32> = (0..64).map(|i| (i + 1) as f32 / 64.0).collect();
        let mut rt = build_pair_rt(first, second, post, with_echo);
        let direct = make_params(1.0, 0.0);
        assert!(rt.trigger(&direct, 0.0, 0.85));
        for _ in 0..16 {
            let _ = rt.next_stereo_sample(SR, 1.0);
        }
        let expected = rt.next_stereo_sample(SR, 1.0);
        assert_eq!(expected, (17.0 / 64.0 * 0.85, 17.0 / 64.0 * 0.85));
        rt.reset();
        assert!(rt.trigger(&make_params(0.0, 0.0), 0.0, 0.85));
        assert!(rt.trigger(&make_params(1.0, 500.0), 0.0, 0.85));
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.425, 0.425));
        for _ in 1..16 {
            assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
        }
        rt.update_listener_bus_gains(&direct);
        assert_eq!(
            rt.next_stereo_sample(SR, 1.0),
            expected,
            "promoted virtual voice must adopt its own bus controls (with_echo={with_echo})"
        );
    }

    // 5b: Silent virtual trigger must NEVER mute an active echo tail after the one-shot finishes.
    {
        let first = make_inst(0.0, 1.0, &[], true);
        let mut second = make_inst(-50.0, 0.0, &[], true);
        second.fade_curves = vec![
            make_curve("distance", &[(0.0, 1.0), (100.0, 0.0)], None),
            make_curve("distance", &[(0.0, 0.0), (100.0, 1.0)], None),
            make_curve("throttle", &[(0.0, 0.005)], None),
        ];
        let mut rt = build_pair_rt(first, second, vec![0.5; 64], true);
        let run_trial = |rt: &mut FmodDiscreteRuntime, inject: bool| {
            rt.reset();
            assert!(rt.trigger(&make_params(1.0, 0.0), 0.0, 0.85));
            assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.425, 0.425));
            for _ in 1..16 {
                assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
            }
            assert!(rt.is_active());
            if inject {
                let _ = rt.trigger(&make_params(0.0, 0.0), 0.0, 0.85);
            }
            for _ in 16..480 {
                assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
            }
            rt.next_stereo_sample(SR, 1.0)
        };
        let reference = run_trial(&mut rt, false);
        assert_eq!(reference, (0.425, 0.425));
        assert_eq!(
            run_trial(&mut rt, true),
            reference,
            "silent virtual trigger must not overwrite bus fader of active echo tail"
        );
    }
}

#[test]
fn r15_closes_all_five_signoff_r14_findings() {
    use rbr_audio::fmod_synth::{FmodDiscreteRuntime, FmodEvalParams, FmodPcmLoop};
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodCurve, FmodCurvePoint, FmodDspEffectKind,
        FmodEventGraph, FmodGainPath, FmodGuid, FmodLayerInstrument, FmodMap, FmodSampleRef,
    };
    use std::collections::HashMap;
    use std::sync::Arc;

    const SR: f32 = 48_000.0;
    const TRACK: FmodGuid = FmodGuid([0xB6; 16]);

    let make_curve = |param: &str, pts: &[(f32, f32)], map: Option<&[(f32, f32)]>| FmodBoundCurve {
        param_name: param.to_string(),
        curve: FmodCurve {
            points: pts
                .iter()
                .map(|&(x, y)| FmodCurvePoint { x, y, shape: 0.0, point_type: 0 })
                .collect(),
        },
        map: map.map(|m| FmodMap { points: m.to_vec() }),
    };

    let make_inst = |base_db: f32, state: f32, vols: &[FmodBoundCurve], on_track: bool| {
        FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "s".to_string(),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: vec![("state".to_string(), state, state)],
            looping: false,
            loop_count: 0,
            base_volume_db: base_db,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: vols.to_vec(),
            gain_paths: Vec::new(),
            output_bus: if on_track { TRACK } else { FmodGuid::default() },
            has_authored_routing: on_track,
            pitch_semitone_curves: Vec::new(),
            probability_pct: 100.0,
        }
    };

    let make_params = |state: f32, distance_m: f32| FmodEvalParams {
        state,
        distance_m,
        ..FmodEvalParams::default()
    };

    let base_pool = HashMap::from([(
        (0, 0),
        Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 64]).unwrap()),
    )]);

    let assert_recovers = |label: &str, inst: FmodLayerInstrument, seed: FmodEvalParams, witness: FmodEvalParams| {
        let graph = FmodEventGraph {
            guid: FmodGuid([16; 16]),
            path: format!("event:/r15_{label}"),
            fluctuation_length_s: 0.0,
            instruments: vec![inst],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &base_pool, SR).unwrap();
        assert!(rt.trigger(&witness, 0.0, 0.85), "{label}: witness must trigger");
        let direct = rt.next_stereo_sample(SR, 1.0);
        assert!(direct.0 > 5e-6, "{label}: witness must be audible");
        rt.reset();
        let admitted = rt.trigger(&seed, 0.0, 0.85);
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
        rt.update_listener_bus_gains(&witness);
        let recovered = rt.next_stereo_sample(SR, 1.0);
        assert_eq!((admitted, recovered), (true, direct), "{label}: virtual recovery failed");
    };

    let with_track = |instruments: Vec<FmodLayerInstrument>,
                      pool: HashMap<(usize, usize), Arc<FmodPcmLoop>>,
                      volume: FmodBoundCurve,
                      echo: bool| {
        let graph = FmodEventGraph {
            guid: FmodGuid([17; 16]),
            path: "event:/r15_track".into(),
            fluctuation_length_s: 0.0,
            instruments,
            bus_effects: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
            return_buses: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: TRACK,
                pre_ops: Vec::new(),
                pre_effects: if echo {
                    vec![FmodBusEffect {
                        guid: FmodGuid([2; 16]),
                        dsp_type: 6,
                        bypassed: false,
                        kind: FmodDspEffectKind::Echo {
                            delay_ms: 10.0,
                            feedback_pct: 0.0,
                            dry_db: 0.0,
                            wet_db: 0.0,
                        },
                        param_curves: Vec::new(),
                    }]
                } else {
                    Vec::new()
                },
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: vec![volume],
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
                    param_seek_speeds: Vec::new(),
        };
        FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap()
    };

    // 1. Sol R14 #1: Unchanged listener refresh must NOT cut a live echo tail while an older dry voice survives.
    {
        let older = make_inst(0.0, 0.0, &[], false);
        let mut owner = make_inst(0.0, 1.0, &[], true);
        owner.samples[0].sample_index = 1;
        let mut impulse = vec![0.0; 16];
        impulse[0] = 0.5;
        let pool = HashMap::from([
            ((0, 0), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.25; 600]).unwrap())),
            ((0, 1), Arc::new(FmodPcmLoop::from_mono(48_000, impulse).unwrap())),
        ]);
        let fader = make_curve("state", &[(0.0, -80.0), (1.0, 0.0)], None);
        let mut rt = with_track(vec![older, owner], pool, fader, true);
        let run = |rt: &mut FmodDiscreteRuntime, refresh: bool| {
            rt.reset();
            assert!(rt.trigger(&make_params(0.0, 0.0), 0.0, 1.0));
            assert!(rt.trigger(&make_params(1.0, 0.0), 0.0, 1.0));
            assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.75, 0.75));
            for _ in 1..16 {
                assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.25, 0.25));
            }
            if refresh {
                rt.update_listener_bus_gains(&make_params(1.0, 0.0));
            }
            for _ in 16..480 {
                assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.25, 0.25));
            }
            rt.next_stereo_sample(SR, 1.0)
        };
        let expected = run(&mut rt, false);
        assert_eq!(expected, (0.75, 0.75));
        assert_eq!(run(&mut rt, true), expected, "R14 #1 listener refresh must preserve live echo tail");
    }

    // 2. Sol R14 #2: Compiled bus MAP with finite overflowing `dx = +Inf` preserves sequential `NaN -> mute`.
    {
        let raw = f32::MAX * 0.75;
        let mapped = make_curve(
            "state",
            &[(0.0, raw)],
            Some(&[(-f32::MAX, 0.0), (f32::MAX, -80.0)]),
        );
        let m = mapped.map.as_ref().unwrap();
        assert!(m.is_sorted_x() && m.eval(raw).is_nan() && m.eval_sorted(raw).is_nan());
        let pool = HashMap::from([
            ((0, 0), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 16]).unwrap())),
        ]);
        let mut rt = with_track(vec![make_inst(0.0, 0.0, &[], true)], pool, mapped, false);
        assert!(rt.trigger(&make_params(0.0, 0.0), 0.0, 1.0));
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
    }

    // 3a. Sol R14 #3a: type-1 CURV with `shape = NaN` has finite endpoints (1.0) and NaN interior (-> MAP 0 dB).
    for (routed, unsorted) in [(false, false), (true, true)] {
        let mut map = vec![(0.0, 0.0), (1.0, -80.0), (2.0, -80.0)];
        if unsorted {
            map.push((1.5, -80.0));
        }
        let mut db = make_curve(
            "distance",
            &[(f32::from_bits(0x3400_0000), 1.0), (3.0_f32.next_up(), 1.0)],
            Some(&map),
        );
        db.curve.points[0].shape = f32::NAN;
        db.curve.points[0].point_type = 1;
        let mut inst = make_inst(0.0, 0.0, &[], false);
        if routed {
            inst.output_bus = TRACK;
            inst.has_authored_routing = true;
            inst.gain_paths = vec![FmodGainPath {
                base_volume_db: 0.0,
                volume_db_curves: vec![db],
            }];
        } else {
            inst.volume_db_curves = vec![db];
        }
        assert_recovers(
            if routed { "r14_3a_route" } else { "r14_3a_inst" },
            inst,
            make_params(0.0, 500.0),
            make_params(0.0, 1.5),
        );
    }

    // 3b. Sol R14 #3b: Unmapped fade with a NaN knot still encloses IEEE-754 `1.001358e-5 > 1e-5` overshoot.
    {
        let mut fade = make_curve(
            "distance",
            &[(-4.0, -1.0), (1.0, 1e-5), (1.0, 0.0), (500.0, 0.0)],
            None,
        );
        fade.curve.points.insert(
            3,
            FmodCurvePoint { x: f32::NAN, y: 0.0, shape: 0.0, point_type: 0 },
        );
        let mut inst = make_inst(3.0, 0.0, &[], false);
        inst.fade_curves = vec![fade];
        assert_recovers(
            "r14_3b_unmapped_nan_overshoot",
            inst,
            make_params(0.0, 500.0),
            make_params(0.0, 1.0_f32.next_down()),
        );
    }

    // 4. Sol R14 #4: Log-space product bound survives `-3318 - 3318 + 3318 + 3318 = 0 dB` cancellation.
    {
        let mut inst = make_inst(0.0, 0.0, &[], false);
        inst.volume_db_curves
            .extend(std::iter::repeat_n(make_curve("distance", &[(0.0, -79.0)], None), 41));
        inst.volume_db_curves.push(make_curve(
            "distance",
            &[(0.0, -79.0), (1.0, -79.0), (1.0, -80.0)],
            None,
        ));
        inst.volume_db_curves
            .extend(std::iter::repeat_n(make_curve("event cone angle", &[(0.0, -79.0)], None), 42));
        inst.volume_db_curves
            .push(make_curve("car_speed", &[(0.0, 3318.0)], None));
        inst.volume_db_curves
            .push(make_curve("rpms", &[(0.0, 3318.0)], None));
        assert_recovers(
            "r14_4_logspace_cancel",
            inst,
            make_params(0.0, 500.0),
            make_params(0.0, 0.0),
        );
    }
}

#[test]
fn r16_closes_all_three_signoff_r15_regressions() {
    use rbr_audio::fmod_synth::{FmodDiscreteRuntime, FmodEvalParams, FmodPcmLoop};
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodCurve, FmodCurvePoint, FmodDspEffectKind,
        FmodEventGraph, FmodGuid, FmodLayerInstrument, FmodMap, FmodSampleRef,
    };
    use std::collections::HashMap;
    use std::sync::Arc;

    const SR: f32 = 48_000.0;
    const TRACK: FmodGuid = FmodGuid([0xC7; 16]);
    const ECHO_TRACK: FmodGuid = FmodGuid([0xC8; 16]);

    let make_curve = |param: &str, pts: &[(f32, f32)], map: Option<&[(f32, f32)]>| FmodBoundCurve {
        param_name: param.to_string(),
        curve: FmodCurve {
            points: pts
                .iter()
                .map(|&(x, y)| FmodCurvePoint { x, y, shape: 0.0, point_type: 0 })
                .collect(),
        },
        map: map.map(|m| FmodMap { points: m.to_vec() }),
    };

    let make_inst = |base_db: f32, state: f32, vols: &[FmodBoundCurve], on_track: bool| {
        FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "s".to_string(),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: vec![("state".to_string(), state, state)],
            looping: false,
            loop_count: 0,
            base_volume_db: base_db,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: vols.to_vec(),
            gain_paths: Vec::new(),
            output_bus: if on_track { TRACK } else { FmodGuid::default() },
            has_authored_routing: on_track,
            pitch_semitone_curves: Vec::new(),
            probability_pct: 100.0,
        }
    };

    let make_params = |state: f32, distance_m: f32| FmodEvalParams {
        state,
        distance_m,
        ..FmodEvalParams::default()
    };

    // 1a. Sol R15 #1a: Already-audible older voice regains its fader once newer owner ends (no DSP).
    {
        let older = make_inst(0.0, 1.0, &[], true);
        let mut owner = make_inst(0.0, 0.0, &[], false);
        owner.base_pitch_semitones = 12.0;
        let pool = HashMap::from([(
            (0, 0),
            Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 256]).unwrap()),
        )]);
        let graph = FmodEventGraph {
            guid: FmodGuid([18; 16]),
            path: "event:/r16_older_regain".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![older, owner],
            bus_effects: Vec::new(),
            track_buses: vec![FmodBusNode {
                guid: TRACK,
                pre_ops: Vec::new(),
                pre_effects: Vec::new(),
                pre_sends: Vec::new(),
                volume_db: 0.0,
                volume_db_curves: vec![make_curve("state", &[(0.0, -80.0), (1.0, 0.0)], None)],
                post_ops: Vec::new(),
                post_effects: Vec::new(),
                post_sends: Vec::new(),
            }],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
        assert!(rt.trigger(&make_params(1.0, 0.0), 0.0, 1.0));
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.5, 0.5));
        assert!(rt.trigger(&make_params(0.0, 0.0), 0.0, 0.5));
        for _ in 0..128 {
            assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.25, 0.25));
        }
        rt.update_listener_bus_gains(&make_params(0.0, 0.0));
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.5, 0.5));
    }

    // 1b. Sol R15 #1b: Early promotion during echo preserves echo AND regains fader after tail drains.
    {
        let older = make_inst(
            0.0,
            1.0,
            &[make_curve("distance", &[(0.0, 0.0), (100.0, -80.0)], None)],
            true,
        );
        let mut newer = make_inst(0.0, 0.0, &[], true);
        newer.output_bus = ECHO_TRACK;
        newer.samples[0].sample_index = 1;
        let mut impulse = vec![0.0; 16];
        impulse[0] = 0.25;
        let pool = HashMap::from([
            ((0, 0), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 13_000]).unwrap())),
            ((0, 1), Arc::new(FmodPcmLoop::from_mono(48_000, impulse).unwrap())),
        ]);
        let older_track = FmodBusNode {
            guid: TRACK,
            pre_ops: Vec::new(),
            pre_effects: Vec::new(),
            pre_sends: Vec::new(),
            volume_db: 0.0,
            volume_db_curves: vec![make_curve("state", &[(0.0, -80.0), (1.0, 0.0)], None)],
            post_ops: Vec::new(),
            post_effects: Vec::new(),
            post_sends: Vec::new(),
        };
        let echo_track = FmodBusNode {
            guid: ECHO_TRACK,
            pre_effects: vec![FmodBusEffect {
                guid: FmodGuid([19; 16]),
                dsp_type: 6,
                bypassed: false,
                kind: FmodDspEffectKind::Echo {
                    delay_ms: 10.0,
                    feedback_pct: 0.0,
                    dry_db: 0.0,
                    wet_db: 0.0,
                },
                param_curves: Vec::new(),
            }],
            volume_db_curves: Vec::new(),
            ..older_track.clone()
        };
        let graph = FmodEventGraph {
            guid: FmodGuid([20; 16]),
            path: "event:/r16_echo_drain".into(),
            fluctuation_length_s: 0.0,
            instruments: vec![older, newer],
            bus_effects: Vec::new(),
            track_buses: vec![older_track, echo_track],
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
        let far = make_params(1.0, 500.0);
        let near = make_params(1.0, 0.0);
        let run = |rt: &mut FmodDiscreteRuntime, approach_during_echo: bool| {
            rt.reset();
            assert!(rt.trigger(&far, 0.0, 1.0));
            assert!(rt.trigger(&make_params(0.0, 500.0), 0.0, 1.0));
            let mut wet = 0.0;
            for i in 0..12_000 {
                if approach_during_echo && i >= 16 && i % 16 == 0 {
                    rt.update_listener_bus_gains(&near);
                }
                let s = rt.next_stereo_sample(SR, 1.0).0;
                if i == 480 {
                    wet = s;
                }
            }
            rt.update_listener_bus_gains(&near);
            (wet, rt.next_stereo_sample(SR, 1.0))
        };
        let early = run(&mut rt, true);
        let late = run(&mut rt, false);
        assert_eq!(late, (0.25, (0.5, 0.5)));
        assert_eq!(early, late);
    }

    // 2 & 3. Sol R15 #2 (unused terminal NaN shape) & #3 (wholly overflowing partial MAP range)
    // must be rejected without evicting any of the 8 recoverable virtual voices.
    let assert_rejected_without_eviction = |label: &str, permanently_muted: FmodLayerInstrument| {
        let recoverable = make_inst(
            0.0,
            0.0,
            &[make_curve("distance", &[(0.0, 0.0), (1.0, -80.0)], None)],
            false,
        );
        let pool = HashMap::from([(
            (0, 0),
            Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 64]).unwrap()),
        )]);
        let graph = FmodEventGraph {
            guid: FmodGuid([21; 16]),
            path: format!("event:/r16_{label}"),
            fluctuation_length_s: 0.0,
            instruments: vec![recoverable, permanently_muted],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
        let far = make_params(0.0, 500.0);
        let near = make_params(0.0, 0.0);
        for _ in 0..8 {
            assert!(rt.trigger(&far, 0.0, 0.125));
        }
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
        assert!(
            !rt.trigger(&make_params(1.0, 500.0), 0.0, 1.0),
            "{label}: permanently muted cue must be rejected"
        );
        rt.update_listener_bus_gains(&near);
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.5, 0.5), "{label}: must not evict recoverable voices");
    };

    // R15 #2: Unused terminal NaN shape on disjoint-support volume curve.
    {
        let near_fade = make_curve("distance", &[(0.0, 1.0), (750.0, 1.0), (750.0, 0.0)], None);
        let mut far_vol = make_curve("distance", &[(0.0, -80.0), (750.0, -80.0), (750.0, 0.0)], None);
        far_vol.curve.points[2].shape = f32::NAN;
        let mut muted = make_inst(0.0, 1.0, &[far_vol], false);
        muted.fade_curves = vec![near_fade];
        assert_rejected_without_eviction("unused_nan_shape", muted);
    }

    // R15 #3: Wholly overflowing partial MAP range (all 4 raw floats map to `+Inf` -> mute).
    {
        let y0 = 3.0 * 2.0_f32.powi(103);
        let map = [(-1.0, y0), (0.25, f32::MAX)];
        let b = 0.25_f32.next_down();
        let a = b.next_down().next_down().next_down();
        let vc = make_curve("distance", &[(0.0, a), (1500.0, b)], Some(&map));
        assert_rejected_without_eviction("wholly_overflowing_map", make_inst(0.0, 1.0, &[vc], false));
    }
}

#[test]
fn r17_closes_all_three_signoff_r16_findings() {
    use rbr_audio::fmod_synth::{FmodDiscreteRuntime, FmodEvalParams, FmodPcmLoop};
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodCurve, FmodCurvePoint, FmodDspEffectKind,
        FmodEventGraph, FmodGainPath, FmodGuid, FmodLayerInstrument, FmodMap, FmodSampleRef,
        FmodSendRoute,
    };
    use std::collections::HashMap;
    use std::sync::Arc;

    const SR: f32 = 48_000.0;
    const TRACK: FmodGuid = FmodGuid([0xD1; 16]);
    const OWNER_TRACK: FmodGuid = FmodGuid([0xD2; 16]);
    const RETURN_BUS: FmodGuid = FmodGuid([0xD3; 16]);

    let make_curve = |param: &str, pts: &[(f32, f32)], map: Option<&[(f32, f32)]>| FmodBoundCurve {
        param_name: param.to_string(),
        curve: FmodCurve {
            points: pts
                .iter()
                .map(|&(x, y)| FmodCurvePoint { x, y, shape: 0.0, point_type: 0 })
                .collect(),
        },
        map: map.map(|m| FmodMap { points: m.to_vec() }),
    };
    let make_inst = |base_db: f32, state: f32, vols: &[FmodBoundCurve], on_track: bool| {
        FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "s".to_string(),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: vec![("state".to_string(), state, state)],
            looping: false,
            loop_count: 0,
            base_volume_db: base_db,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: vols.to_vec(),
            gain_paths: Vec::new(),
            output_bus: if on_track { TRACK } else { FmodGuid::default() },
            has_authored_routing: on_track,
            pitch_semitone_curves: Vec::new(),
            probability_pct: 100.0,
        }
    };
    let make_params = |state: f32, distance_m: f32| FmodEvalParams {
        state,
        distance_m,
        ..FmodEvalParams::default()
    };

    // 1. Sol R16 #1: Stateless (and even stateful unrelated-bus) DSP in all 7 positions must NOT
    //    pin an expired owner's fader once the owner's echo drains.
    {
        const END: usize = 6000;
        let node = |guid, volume_db_curves| FmodBusNode {
            guid,
            pre_ops: Vec::new(),
            pre_effects: Vec::new(),
            pre_sends: Vec::new(),
            volume_db: 0.0,
            volume_db_curves,
            post_ops: Vec::new(),
            post_effects: Vec::new(),
            post_sends: Vec::new(),
        };
        let fader_eff = FmodBusEffect {
            guid: FmodGuid([0xD4; 16]),
            dsp_type: 1,
            bypassed: false,
            kind: FmodDspEffectKind::Fader { gain_db: -6.0 },
            param_curves: Vec::new(),
        };
        let old = make_inst(0.0, 1.0, &[], true);
        let mut owner = make_inst(0.0, 0.0, &[], true);
        owner.output_bus = OWNER_TRACK;
        owner.samples[0].sample_index = 1;
        let mut owner_track = node(
            OWNER_TRACK,
            vec![make_curve("state", &[(0.0, 0.0), (1.0, -80.0)], None)],
        );
        owner_track.pre_effects.push(FmodBusEffect {
            guid: FmodGuid([0xD5; 16]),
            dsp_type: 6,
            bypassed: false,
            kind: FmodDspEffectKind::Echo {
                delay_ms: 10.0,
                feedback_pct: 0.0,
                dry_db: 0.0,
                wet_db: 0.0,
            },
            param_curves: Vec::new(),
        });
        let mut impulse = vec![0.0; 16];
        impulse[0] = 0.25;
        let pool = HashMap::from([
            ((0, 0), Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; END + 64]).unwrap())),
            ((0, 1), Arc::new(FmodPcmLoop::from_mono(48_000, impulse).unwrap())),
        ]);
        for loc in ["control", "track pre", "track post", "return pre", "return post", "master pre", "master post"] {
            let old_track = node(
                TRACK,
                vec![make_curve("state", &[(0.0, -12.0), (1.0, 0.0)], None)],
            );
            let mut graph = FmodEventGraph {
                guid: FmodGuid([0xD6; 16]),
                path: format!("event:/r17_{loc}"),
                fluctuation_length_s: 0.0,
                instruments: vec![old.clone(), owner.clone()],
                bus_effects: Vec::new(),
                track_buses: vec![old_track, owner_track.clone()],
                return_buses: Vec::new(),
                master_pre_effects: Vec::new(),
                master_post_effects: Vec::new(),
                            param_seek_speeds: Vec::new(),
            };
            match loc {
                "control" => {}
                "track pre" => graph.track_buses[0].pre_effects.push(fader_eff.clone()),
                "track post" => graph.track_buses[0].post_effects.push(fader_eff.clone()),
                "master pre" => graph.master_pre_effects.push(fader_eff.clone()),
                "master post" => graph.master_post_effects.push(fader_eff.clone()),
                "return pre" | "return post" => {
                    graph.track_buses[0].post_sends.push(FmodSendRoute {
                        target_bus: RETURN_BUS,
                        level_db: 0.0,
                        volume_db_curves: Vec::new(),
                    });
                    let mut ret = node(RETURN_BUS, Vec::new());
                    if loc == "return pre" {
                        ret.pre_effects.push(fader_eff.clone());
                    } else {
                        ret.post_effects.push(fader_eff.clone());
                    }
                    graph.return_buses.push(ret);
                }
                _ => unreachable!(),
            }
            let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
            assert!(rt.trigger(&make_params(1.0, 0.0), 0.0, 1.0));
            let expected = rt.next_stereo_sample(SR, 1.0);
            assert!(rt.trigger(&make_params(0.0, 0.0), 0.0, 1.0));
            let mut s479 = 0.0;
            let mut s480 = 0.0;
            for frame in 0..END {
                if frame % 16 == 0 {
                    rt.update_listener_bus_gains(&make_params(0.0, 0.0));
                }
                let pcm = rt.next_stereo_sample(SR, 1.0);
                if frame == 479 {
                    s479 = pcm.0;
                } else if frame == 480 {
                    s480 = pcm.0;
                }
            }
            rt.update_listener_bus_gains(&make_params(0.0, 0.0));
            let actual = rt.next_stereo_sample(SR, 1.0);
            assert!(s480 - s479 > 0.12, "{loc}: owner echo must be preserved");
            assert_eq!(actual, expected, "{loc}: survivor must reclaim fader after echo drains");
        }
    }

    let assert_pool_rejected = |label: &str, cue: FmodLayerInstrument| {
        let recoverable = make_inst(
            0.0,
            0.0,
            &[make_curve("distance", &[(0.0, 0.0), (1.0, -80.0)], None)],
            false,
        );
        let pool = HashMap::from([(
            (0, 0),
            Arc::new(FmodPcmLoop::from_mono(48_000, vec![0.5; 64]).unwrap()),
        )]);
        let graph = FmodEventGraph {
            guid: FmodGuid([0xD7; 16]),
            path: format!("event:/r17_{label}"),
            fluctuation_length_s: 0.0,
            instruments: vec![recoverable, cue],
            bus_effects: Vec::new(),
            track_buses: Vec::new(),
            return_buses: Vec::new(),
            master_pre_effects: Vec::new(),
            master_post_effects: Vec::new(),
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
        for _ in 0..8 {
            assert!(rt.trigger(&make_params(0.0, 500.0), 0.0, 0.125));
        }
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
        assert!(!rt.trigger(&make_params(1.0, 500.0), 0.0, 1.0), "{label}: must reject mute");
        rt.update_listener_bus_gains(&make_params(0.0, 0.0));
        assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.5, 0.5), "{label}: must not evict recoverable voices");
    };

    // 2. Sol R16 #2: Clamped ±Inf shapes behave identically to ±1.0 and reject disjoint supports.
    for point_type in [0u32, 1u32] {
        for shape in [f32::INFINITY, f32::NEG_INFINITY] {
            let near = make_curve("distance", &[(0.0, 1.0), (750.0, 1.0), (750.0, 0.0)], None);
            let mut far = make_curve("distance", &[(0.0, -80.0), (750.0, -80.0), (750.0, 0.0)], None);
            far.curve.points[0].shape = shape;
            far.curve.points[0].point_type = point_type;
            let mut cue = make_inst(0.0, 1.0, &[far], false);
            cue.fade_curves = vec![near];
            assert_pool_rejected("clamped_inf_shape", cue);
        }
    }

    // 3. Sol R16 #3: Unreachable MAP suffix does not open a wholly-overflowing partial MAP window.
    {
        let y0 = 3.0 * 2.0_f32.powi(103);
        let b = 0.25_f32.next_down();
        let a = b.next_down().next_down().next_down();
        let unsorted_map = [(-1.0, y0), (0.25, f32::MAX), (0.0, -80.0), (0.25, f32::MAX)];
        let vol = make_curve("distance", &[(0.0, a), (1500.0, b)], Some(&unsorted_map));
        assert_pool_rejected(
            "unsorted_map_overflow_db",
            make_inst(0.0, 1.0, std::slice::from_ref(&vol), false),
        );
        let mut fade_cue = make_inst(0.0, 1.0, &[], false);
        fade_cue.fade_curves = vec![vol.clone()];
        assert_pool_rejected("unsorted_map_overflow_fade", fade_cue);
        let mut route_cue = make_inst(0.0, 1.0, &[], false);
        route_cue.has_authored_routing = true;
        route_cue.output_bus = TRACK;
        route_cue.gain_paths = vec![FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: vec![vol],
        }];
        assert_pool_rejected("unsorted_map_overflow_route", route_cue);
    }
}

#[test]
fn r18_exit2_conservative_ringout_and_dynamics_idle_drain() {
    use rbr_audio::dsp::BusDspChain;
    use rbr_audio::fmod_synth::{FmodBankSynth, FmodDiscreteRuntime, FmodEvalParams, FmodPcmLoop};
    use rbr_audio::mixer::AudioVehicleParams;
    use rbr_formats::bnk::FmodVorbisCodebookTable;
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodBusOp, FmodCurve, FmodCurvePoint,
        FmodDspEffectKind, FmodEventGraph, FmodGuid, FmodLayerInstrument, FmodSampleRef,
        FmodSendRoute, FmodStudioProject, ResolvedFmodBank,
    };
    use std::collections::HashMap;
    use std::fs;
    use std::sync::Arc;

    const SR: f32 = 48_000.0;
    const OLD: FmodGuid = FmodGuid([0xE1; 16]);
    const ECHO: FmodGuid = FmodGuid([0xE2; 16]);
    const RET: FmodGuid = FmodGuid([0xE3; 16]);
    const DOWN: f32 = 0.3;
    const UP: f32 = 0.8;

    let curve = |param: &str, pts: &[(f32, f32)]| FmodBoundCurve {
        param_name: param.to_string(),
        curve: FmodCurve {
            points: pts
                .iter()
                .map(|&(x, y)| FmodCurvePoint {
                    x,
                    y,
                    shape: 0.0,
                    point_type: 0,
                })
                .collect(),
        },
        map: None,
    };
    let track = |guid: FmodGuid, volume_db_curves: Vec<FmodBoundCurve>| FmodBusNode {
        guid,
        pre_ops: Vec::new(),
        pre_effects: Vec::new(),
        pre_sends: Vec::new(),
        volume_db: 0.0,
        volume_db_curves,
        post_ops: Vec::new(),
        post_effects: Vec::new(),
        post_sends: Vec::new(),
    };
    let fx = |dsp_type: u32, kind: FmodDspEffectKind| FmodBusEffect {
        guid: FmodGuid([dsp_type as u8; 16]),
        dsp_type,
        bypassed: false,
        kind,
        param_curves: Vec::new(),
    };
    let echo_op = |delay_ms: f32| {
        FmodBusOp::Dsp(fx(
            6,
            FmodDspEffectKind::Echo {
                delay_ms,
                feedback_pct: 0.0,
                dry_db: 0.0,
                wet_db: 0.0,
            },
        ))
    };
    let send_op = |target_bus: FmodGuid, level_db: f32| {
        FmodBusOp::Send(FmodSendRoute {
            target_bus,
            level_db,
            volume_db_curves: Vec::new(),
        })
    };
    let voice = |state: f32, sample_index: usize, bus: FmodGuid, vols: Vec<FmodBoundCurve>| {
        FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index,
                sample_name: format!("v{sample_index}"),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: vec![("state".to_string(), state, state)],
            looping: false,
            loop_count: 0,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: vols,
            gain_paths: Vec::new(),
            output_bus: bus,
            has_authored_routing: true,
            pitch_semitone_curves: Vec::new(),
            probability_pct: 100.0,
        }
    };
    let params = |state: f32, distance_m: f32| FmodEvalParams {
        state,
        distance_m,
        ..FmodEvalParams::default()
    };
    let make_rt = |instruments: Vec<FmodLayerInstrument>,
                   track_buses: Vec<FmodBusNode>,
                   return_buses: Vec<FmodBusNode>,
                   master_post_effects: Vec<FmodBusEffect>,
                   samples: Vec<Vec<f32>>| {
        let graph = FmodEventGraph {
            guid: FmodGuid([0xE9; 16]),
            path: "event:/r18_exit2".to_string(),
            fluctuation_length_s: 0.0,
            instruments,
            bus_effects: Vec::new(),
            track_buses,
            return_buses,
            master_pre_effects: Vec::new(),
            master_post_effects,
                    param_seek_speeds: Vec::new(),
        };
        let pool: HashMap<_, _> = samples
            .into_iter()
            .enumerate()
            .map(|(i, pcm)| ((0, i), Arc::new(FmodPcmLoop::from_mono(SR as u32, pcm).unwrap())))
            .collect();
        FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap()
    };
    let assert_pcm = |label: &str, actual: (f32, f32), expected: f32| {
        assert!(
            (actual.0 - expected).abs() < 1e-5 && (actual.1 - expected).abs() < 1e-5,
            "{label}: expected ({expected}, {expected}), got {actual:?}"
        );
    };
    let tap = || {
        let mut s = vec![0.0; 32];
        s[0] = 0.25;
        s
    };

    // 1. Blocker #1: Compressor & Limiter release while idle across track, return, and master,
    //    plus f64 limiter release never stagnates at long release_ms (1000 ms).
    for effect in [
        fx(
            18,
            FmodDspEffectKind::Compressor {
                threshold_db: -20.0,
                ratio: 4.0,
                attack_ms: 0.1,
                release_ms: 30.0,
                gain_makeup_db: 0.0,
                linked: true,
            },
        ),
        fx(
            11,
            FmodDspEffectKind::Limiter {
                release_ms: 30.0,
                ceiling_db: -12.0,
                max_gain_db: 0.0,
                linked: false,
            },
        ),
    ] {
        for placement in ["track", "return", "master"] {
            let mut bus = track(OLD, Vec::new());
            let mut ret = track(RET, Vec::new());
            let mut master = Vec::new();
            match placement {
                "track" => bus.pre_ops.push(FmodBusOp::Dsp(effect.clone())),
                "return" => {
                    bus.pre_ops.push(send_op(RET, 0.0));
                    bus.volume_db = -80.0;
                    ret.pre_ops.push(FmodBusOp::Dsp(effect.clone()));
                }
                "master" => master.push(effect.clone()),
                _ => unreachable!(),
            }
            let samples = vec![vec![0.8; 2048], vec![0.05; 64]];
            let mut fresh = make_rt(
                vec![
                    voice(DOWN, 0, OLD, Vec::new()),
                    voice(UP, 1, OLD, Vec::new()),
                ],
                vec![bus.clone()],
                vec![ret.clone()],
                master.clone(),
                samples.clone(),
            );
            let mut used = fresh.clone();
            assert!(fresh.trigger(&params(UP, 0.0), 0.0, 1.0));
            assert!(used.trigger(&params(DOWN, 0.0), 0.0, 1.0));
            for _ in 0..2048 + SR as usize {
                used.next_stereo_sample(SR, 1.0);
            }
            assert!(
                !used.is_active(),
                "type={} {placement}: dynamics must finish releasing within 1 s",
                effect.dsp_type
            );
            assert!(used.trigger(&params(UP, 0.0), 0.0, 1.0));
            let expected = fresh.next_stereo_sample(SR, 1.0);
            let actual = used.next_stereo_sample(SR, 1.0);
            // `A3b-O4-1`: `fmod.dll!0x18007175d`/`0x180071943` initializes/resets Limiter
            // `env = 1.0`, so sample 0 at `ceiling=-12 dB` (`0.2512`), `release=30 ms`
            // (`decay = rc / (rc + dt)`) attenuates `0.05` to `~0.012568`; Compressor initializes
            // `env = 0.0` so sample 0 stays `0.05`.
            let expected_ref = if effect.dsp_type == 11 {
                let ceiling = 10.0f64.powf(-12.0 / 20.0);
                let rc = 0.030_f64;
                let decay = rc / (rc + 1.0 / f64::from(SR));
                (0.05 * (ceiling / decay).min(1.0)) as f32
            } else {
                0.05
            };
            assert_pcm("dynamics fresh", expected, expected_ref);
            assert_pcm(&format!("type={} {placement}", effect.dsp_type), actual, expected.0);
        }
    }
    {
        // Limiter with 1000 ms release at 48 kHz must recover to unity without f32 ULP stagnation.
        let mut lim = BusDspChain::from_effects_for_sr(
            &[fx(
                11,
                FmodDspEffectKind::Limiter {
                    release_ms: 1000.0,
                    ceiling_db: -12.0,
                    max_gain_db: 0.0,
                    linked: false,
                },
            )],
            SR,
        );
        let _ = lim.process(1.0, SR);
        let mut state_act = 1.0;
        for _ in 0..(SR as usize * 12) {
            state_act = lim.process_with_state_activity(0.0, SR).1;
        }
        assert!(
            state_act < 1e-6,
            "1000 ms limiter must not stagnate below unity in f32: state_act={state_act}"
        );
    }

    // 2. Blocker #2 (R16-1): Survivor on shared stateful track, shared return, and muted owner
    //    send reclaims fader after owner's conservative ringout expires.
    for route in ["distinct_track", "shared_track", "shared_return", "muted_send"] {
        let mut old_track = track(OLD, vec![curve("state", &[(DOWN, -12.0), (UP, 0.0)])]);
        let mut wet_track = track(ECHO, Vec::new());
        wet_track.pre_ops.push(echo_op(10.0));
        let mut ret = track(RET, Vec::new());
        let (owner_bus, returns) = match route {
            "distinct_track" | "shared_track" => {
                old_track.pre_ops.push(echo_op(10.0));
                (if route == "distinct_track" { ECHO } else { OLD }, Vec::new())
            }
            "shared_return" | "muted_send" => {
                old_track.pre_ops.push(send_op(RET, 0.0));
                wet_track
                    .post_ops
                    .push(send_op(RET, if route == "muted_send" { -80.0 } else { 0.0 }));
                ret.pre_ops.push(echo_op(10.0));
                (ECHO, vec![ret])
            }
            _ => unreachable!(),
        };
        let samples = vec![vec![0.125; 12_000], tap()];
        let mut reference = make_rt(
            vec![
                voice(UP, 0, OLD, Vec::new()),
                voice(DOWN, 1, owner_bus, Vec::new()),
            ],
            vec![old_track, wet_track],
            returns,
            Vec::new(),
            samples,
        );
        let mut overlap = reference.clone();
        assert!(reference.trigger(&params(UP, 0.0), 0.0, 1.0));
        assert!(overlap.trigger(&params(UP, 0.0), 0.0, 1.0));
        assert!(overlap.trigger(&params(DOWN, 0.0), 0.0, 1.0));
        let (mut end_ref, mut end_overlap) = ((0.0, 0.0), (0.0, 0.0));
        for frame in 0..=10_240 {
            if frame % 32 == 0 {
                overlap.update_listener_bus_gains(&params(DOWN, 0.0));
            }
            end_ref = reference.next_stereo_sample(SR, 1.0);
            end_overlap = overlap.next_stereo_sample(SR, 1.0);
        }
        assert!(end_ref.0 >= 0.25);
        assert_pcm(route, end_overlap, end_ref.0);
    }

    // 3. Blocker #3: Same-generation promoted virtual layer feeds a new track or return echo and
    //    holds its fader through the exact 100 ms tap.
    for on_return in [false, true] {
        const EARLIER: usize = 9600;
        const TAP: usize = 4800;
        let mut wet_track = track(ECHO, Vec::new());
        let mut wet = track(
            if on_return { RET } else { ECHO },
            vec![curve("state", &[(DOWN, 0.0), (UP, -80.0)])],
        );
        wet.pre_ops.push(echo_op(100.0));
        let (tracks, returns) = if on_return {
            wet_track.post_ops.push(send_op(RET, 0.0));
            (vec![track(OLD, Vec::new()), wet_track], vec![wet])
        } else {
            (vec![track(OLD, Vec::new()), wet], Vec::new())
        };
        let mut wet_sample = tap();
        wet_sample.resize(3200, 0.0);
        let samples = vec![
            vec![0.125; EARLIER + TAP + 512],
            vec![0.0625; 3840],
            wet_sample,
        ];
        for initially_virtual in [false, true] {
            let mut rt = make_rt(
                vec![
                    voice(UP, 0, OLD, Vec::new()),
                    voice(DOWN, 1, OLD, Vec::new()),
                    voice(
                        DOWN,
                        2,
                        ECHO,
                        vec![curve("distance", &[(0.0, 0.0), (100.0, -80.0)])],
                    ),
                ],
                tracks.clone(),
                returns.clone(),
                Vec::new(),
                samples.clone(),
            );
            assert!(rt.trigger(&params(UP, 100.0), 0.0, 1.0));
            for _ in 0..EARLIER {
                rt.next_stereo_sample(SR, 1.0);
            }
            assert!(rt.trigger(
                &params(DOWN, if initially_virtual { 100.0 } else { 0.0 }),
                0.0,
                1.0
            ));
            rt.update_listener_bus_gains(&params(DOWN, 0.0));
            assert_pcm(
                "promoted frame 0",
                rt.next_stereo_sample(SR, 1.0),
                if on_return { 0.6875 } else { 0.4375 },
            );
            let mut actual = (0.0, 0.0);
            for frame in 1..=TAP {
                if frame % 32 == 0 {
                    rt.update_listener_bus_gains(&params(DOWN, 0.0));
                }
                actual = rt.next_stereo_sample(SR, 1.0);
            }
            assert_pcm(
                &format!("same_gen_promotion on_return={on_return} virtual={initially_virtual}"),
                actual,
                0.375,
            );
        }
    }

    // 4. Blocker #4: Silent virtual trigger cannot overwrite bus faders while a preceding owner's
    //    echo tail is still draining after an intervening dry generation ended.
    {
        const LATE_TAP: usize = 28_800;
        let mut wet = track(
            ECHO,
            vec![curve("state", &[(0.2, 0.0), (0.4, 0.0), (UP, -80.0)])],
        );
        wet.pre_ops.push(echo_op(600.0));
        let mut first = tap();
        first.resize(3840, 0.0);
        let samples = vec![first, vec![0.125; 4800], vec![0.125; 4800]];
        for with_virtual in [false, true] {
            let mut rt = make_rt(
                vec![
                    voice(0.2, 0, ECHO, Vec::new()),
                    voice(0.4, 1, OLD, Vec::new()),
                    voice(
                        UP,
                        2,
                        OLD,
                        vec![curve("distance", &[(0.0, 0.0), (100.0, -80.0)])],
                    ),
                ],
                vec![wet.clone(), track(OLD, Vec::new())],
                Vec::new(),
                Vec::new(),
                samples.clone(),
            );
            for frame in 0..=LATE_TAP {
                if frame == 0 {
                    assert!(rt.trigger(&params(0.2, 100.0), 0.0, 1.0));
                } else if frame == 9600 {
                    assert!(rt.trigger(&params(0.4, 100.0), 0.0, 1.0));
                } else if frame == 19_200 && with_virtual {
                    assert!(rt.trigger(&params(UP, 100.0), 0.0, 1.0));
                }
                if frame % 32 == 0 {
                    rt.update_listener_bus_gains(&params(UP, 100.0));
                }
                let actual = rt.next_stereo_sample(SR, 1.0);
                if frame == LATE_TAP {
                    assert_pcm(
                        &format!("prior_owner_tail with_virtual={with_virtual}"),
                        actual,
                        0.25,
                    );
                }
            }
        }
    }

    // 5. Shipped RSF bank regression checks:
    //    (a) `208R2_BM.bank` `event:/gear_ext` repeats bit-for-bit after 1 s of silence.
    let root = game_root();
    let p208bm = root.join("AudioFMOD/208R2_BM.bank");
    if p208bm.is_file() {
        let codebooks = FmodVorbisCodebookTable::load_from_game_root(&root).unwrap();
        let bytes = fs::read(&p208bm).unwrap();
        let strings = fs::read(p208bm.with_extension("strings.bank")).unwrap();
        let project = FmodStudioProject::parse(&bytes, Some(&strings)).unwrap();
        let graph = project.event("event:/gear_ext").unwrap();
        let mut pool = HashMap::new();
        for s in graph.instruments.iter().flat_map(|i| &i.samples) {
            if let std::collections::hash_map::Entry::Vacant(e) =
                pool.entry((s.snd_index, s.sample_index))
                && let Ok(dec) = project
                    .bank
                    .decode_sample(&bytes, s.snd_index, s.sample_index, &codebooks)
                && let Some(pcm) = FmodPcmLoop::from_decoded(dec)
            {
                e.insert(Arc::new(pcm));
            }
        }
        let mut rt = FmodDiscreteRuntime::from_graph(graph, &pool, SR).unwrap();
        let p = FmodEvalParams {
            state: 0.8,
            gear: 2.0,
            exhaustpop: 1.0,
            valve: 1.0,
            throttle: 0.0,
            distance_m: 4.5,
            cone_angle_deg: 165.0,
            rpms: 6000.0,
            car_speed_kmh: 100.0,
            ..FmodEvalParams::default()
        };
        assert!(rt.trigger(&p, 0.5, 0.85));
        let mut first = Vec::new();
        for i in 0..(SR as usize * 8) {
            if !rt.is_active() {
                break;
            }
            if i % 16 == 0 {
                rt.update_listener_bus_gains(&p);
            }
            first.push(rt.next_stereo_sample(SR, 1.0));
        }
        assert!(!rt.is_active(), "208R2_BM gear_ext must settle to idle");
        for _ in 0..SR as usize {
            assert_eq!(rt.next_stereo_sample(SR, 1.0), (0.0, 0.0));
        }
        assert!(rt.trigger(&p, 0.5, 0.85));
        let mut max_delta = 0.0f32;
        for (i, &expected) in first.iter().enumerate() {
            if i % 16 == 0 {
                rt.update_listener_bus_gains(&p);
            }
            let x = rt.next_stereo_sample(SR, 1.0);
            max_delta = max_delta
                .max((x.0 - expected.0).abs())
                .max((x.1 - expected.1).abs());
        }
        assert!(
            max_delta < 1e-6,
            "208R2_BM gear_ext dynamics must repeat bit-for-bit after silence: max_delta={max_delta}"
        );
    }

    //    (b) `i20_R5_A.bank` & `i20_R5_B.bank` `event:/blowoff_int` via production `FmodBankSynth`
    //        never pin the surviving cue's fader after the shorter cue's LowpassSimple settles.
    for name in ["i20_R5_A", "i20_R5_B"] {
        let bank_path = root.join("AudioFMOD").join(format!("{name}.bank"));
        if !bank_path.is_file() {
            continue;
        }
        let resolved = ResolvedFmodBank {
            bank_name: name.to_string(),
            strings_path: Some(bank_path.with_extension("strings.bank")),
            bank_path,
            master_volume: 1.0,
        };
        let (mut synth, _, _) = FmodBankSynth::load(&root, &resolved).unwrap();
        synth.prepare(SR);
        let mut p = AudioVehicleParams {
            interior_view: true,
            gear_idx: 1,
            engine_running: true,
            engine_rpm: 7_600.0,
            camera_distance_m: 0.0,
            camera_cone_deg: 0.0,
            throttle: 0.0,
            ..AudioVehicleParams::default()
        };
        for _ in 0..(SR as usize / 3) {
            synth.next_stereo_sample(&p, SR, 1.0);
        }
        let mut views = [synth.clone(), synth.clone(), synth.clone(), synth];
        for idx in [1, 3] {
            views[idx].sync_listener_from_params(&p);
            assert!(views[idx].trigger_blowoff(true, 1.0, 0.0));
        }
        const SECOND: usize = 33_600;
        const OBSERVE_FROM: usize = SECOND + 27_000;
        let mut worst_delta = 0.0f32;
        let mut long_still_active = false;
        for i in 0..(SECOND + 34_000) {
            if i == 64 {
                p.interior_view = false;
            } else if i == SECOND {
                p.interior_view = true;
                p.engine_rpm = 5_400.0;
                for j in [2, 3] {
                    views[j].sync_listener_from_params(&p);
                    assert!(views[j].trigger_blowoff(true, 0.4, 0.999));
                }
            }
            let s = views.each_mut().map(|v| v.next_stereo_sample(&p, SR, 1.0).0);
            if i >= OBSERVE_FROM {
                let alone = s[1] - s[0];
                let overlap = s[3] - s[0];
                long_still_active |= views[1].is_discrete_int_active();
                worst_delta = worst_delta.max((alone - overlap).abs());
            }
        }
        assert!(long_still_active, "{name}: surviving blowoff cue should still be active");
        assert!(
            worst_delta < 1e-5,
            "{name}: surviving blowoff cue must not be pinned by expired shorter cue: delta={worst_delta}"
        );
    }
}

#[test]
fn r19_daemon_0x14000a4f0_one_sided_view_pause_isolation() {
    use rbr_audio::fmod_synth::{DiscreteEventOutcome, FmodBankSynth};
    use rbr_audio::mixer::AudioVehicleParams;
    use rbr_formats::fmod_studio::ResolvedFmodBank;

    const SR: f32 = 48_000.0;
    let root = game_root();

    // All three shipped banks with `gear_int` populated and `gear_ext` empty must keep `gear_int`
    // strictly paused and silent in exterior camera (`NgpFmodDaemon.exe` `0x14000a4f0`).
    for bank in ["126p_Grp2", "i20_R5_A", "i20_R5_B"] {
        let bank_path = root.join("AudioFMOD").join(format!("{bank}.bank"));
        if !bank_path.is_file() {
            continue;
        }
        let resolved = ResolvedFmodBank {
            bank_name: bank.to_string(),
            strings_path: Some(bank_path.with_extension("strings.bank")),
            bank_path,
            master_volume: 1.0,
        };
        let (mut synth, _, oneshots) = FmodBankSynth::load(&root, &resolved).unwrap();
        synth.prepare(SR);

        // OneShot evaluation must not fall back from exterior to interior.
        assert!(
            !matches!(
                oneshots.eval_gear_shift(false, 2, 3, 0.5),
                DiscreteEventOutcome::Triggered(_)
            ),
            "{bank}: exterior eval_gear_shift must not trigger interior gear clips"
        );

        for interior_view in [true, false] {
            let p = AudioVehicleParams {
                interior_view,
                engine_running: true,
                engine_rpm: 6000.0,
                gear_idx: 1,
                speed_mps: 100.0 / 3.6,
                camera_distance_m: if interior_view { 0.0 } else { 4.5 },
                camera_cone_deg: if interior_view { 0.0 } else { 165.0 },
                ..AudioVehicleParams::default()
            };
            let mut control = synth.clone();
            for _ in 0..16_000 {
                control.next_stereo_sample(&p, SR, 1.0);
            }

            // Telemetry-driven exterior shift must not activate `gear_int_rt`.
            if !interior_view {
                let mut live = control.clone();
                let shifted = AudioVehicleParams { gear_idx: 3, ..p };
                for _ in 0..16_000 {
                    live.next_stereo_sample(&shifted, SR, 1.0);
                    assert!(
                        !live.is_discrete_int_active(),
                        "{bank}: exterior gear telemetry must not activate interior discrete runtime"
                    );
                }
            }

            let mut triggered = control.clone();
            triggered.sync_listener_from_params(&p);
            let accepted = triggered.trigger_gear_shift(interior_view, 2, 3, 0.5);
            let mut peak = 0.0f32;
            for _ in 0..24_000 {
                let a = control.next_stereo_sample(&p, SR, 1.0);
                let b = triggered.next_stereo_sample(&p, SR, 1.0);
                peak = peak.max((a.0 - b.0).abs()).max((a.1 - b.1).abs());
            }
            if interior_view {
                assert!(accepted && peak > 0.05, "{bank}: interior gear cue must play (accepted={accepted}, peak={peak})");
            } else {
                assert!(
                    !accepted && peak == 0.0,
                    "{bank}: exterior camera must reject/silence interior-only gear cue (accepted={accepted}, peak={peak})"
                );
            }
        }

        // Triggering `gear_int` while interior, then switching to settled exterior must pause its
        // cursor and mute output until returning to interior (`0x14000a4f0`).
        let p_int = AudioVehicleParams {
            interior_view: true,
            engine_running: true,
            engine_rpm: 6000.0,
            gear_idx: 1,
            speed_mps: 100.0 / 3.6,
            camera_distance_m: 0.0,
            camera_cone_deg: 0.0,
            ..AudioVehicleParams::default()
        };
        let p_ext = AudioVehicleParams {
            interior_view: false,
            camera_distance_m: 4.5,
            camera_cone_deg: 165.0,
            ..p_int
        };
        let mut ctrl = synth.clone();
        for _ in 0..16_000 {
            ctrl.next_stereo_sample(&p_int, SR, 1.0);
        }
        let mut active = ctrl.clone();
        active.sync_listener_from_params(&p_int);
        assert!(active.trigger_gear_shift(true, 2, 3, 0.5));
        // Advance 32 samples in interior so voice is mid-clip, then settle into exterior view.
        for _ in 0..32 {
            ctrl.next_stereo_sample(&p_int, SR, 1.0);
            active.next_stereo_sample(&p_int, SR, 1.0);
        }
        for _ in 0..16_000 {
            ctrl.next_stereo_sample(&p_ext, SR, 1.0);
            active.next_stereo_sample(&p_ext, SR, 1.0);
        }
        assert!(
            active.is_discrete_int_active(),
            "{bank}: paused interior gear cue must stay frozen while in exterior view"
        );
        let mut ext_leak = 0.0f32;
        for _ in 0..12_000 {
            let a = ctrl.next_stereo_sample(&p_ext, SR, 1.0);
            let b = active.next_stereo_sample(&p_ext, SR, 1.0);
            ext_leak = ext_leak.max((a.0 - b.0).abs()).max((a.1 - b.1).abs());
        }
        assert!(
            ext_leak < 1e-6,
            "{bank}: paused interior gear cue must not leak in settled exterior view: leak={ext_leak}"
        );
    }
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
                param_curves: Vec::new(),
            },
            FmodBusEffect {
                guid: make_guid(91),
                dsp_type: 11,
                bypassed: false,
                kind: FmodDspEffectKind::Limiter {
                    release_ms: 10.0,
                    ceiling_db,
                    max_gain_db: 6.0,
                    linked: false,
                },
                param_curves: Vec::new(),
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

#[test]
fn p6_pacenote_editor_ui_bus_audition_plays_while_paused_and_isolates_stage_queue() {
    use std::path::Path;

    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    let clip_a = root.join("Plugins/PaceNote/sounds/english/male/steve/four_right.ogg");
    let clip_b = root.join("Plugins/PaceNote/sounds/english/male/steve/dontcut.ogg");
    if !clip_a.is_file() || !clip_b.is_file() {
        return;
    }

    let mut engine = AudioEngine::new(&root, "XSARA", true);
    engine.set_music_mode(MusicMode::Off);
    engine.set_vehicle_paused(true);

    // Enqueue a stage pacenote clip while paused: after vehicle gate settles, stage queue stays silent (<1e-4 RMS).
    engine.handle_stage_events(&[rbr_gameplay::StageEvent::PaceNoteAudio {
        label: "RIGHT 4".to_string(),
        clips: vec![clip_a.clone()],
    }]);
    let _settle = engine.mix_offline(24_000);
    let frozen_pcm = engine.mix_offline(4096);
    assert!(
        rms(&frozen_pcm) < 1e-4,
        "frozen stage codriver_queue must stay silent while vehicle_paused=true (rms={})",
        rms(&frozen_pcm)
    );

    // Audition on UI preview bus while still vehicle_paused=true -> strong audible RMS!
    let queued = engine.audition_codriver_clips(&[clip_a.clone(), clip_b.clone()]);
    assert_eq!(queued, 2);
    let mut peak_rms = 0.0f32;
    for _ in 0..8 {
        let pcm = engine.mix_offline(2048);
        peak_rms = peak_rms.max(rms(&pcm));
    }
    assert!(
        peak_rms > 1e-2,
        "UI-bus audition_codriver_clips must be audible while vehicle_paused=true (peak_rms={peak_rms})"
    );

    // Rapid repeated auditions + clear_codriver_preview must retire cleanly & silence immediately.
    for _ in 0..12 {
        assert_eq!(engine.audition_codriver_clips(&[clip_a.clone(), clip_b.clone()]), 2);
        let _ = engine.mix_offline(256);
    }
    engine.clear_codriver_preview();
    let _drain = engine.mix_offline(512);
    let silent_pcm = engine.mix_offline(2048);
    assert!(
        rms(&silent_pcm) < 1e-4,
        "clear_codriver_preview must immediately silence audition output (rms={})",
        rms(&silent_pcm)
    );

    // Master mute must suppress preview audition completely.
    engine.set_muted(true);
    assert_eq!(engine.audition_codriver_clips(&[clip_a]), 0);
    let _mute_ramp = engine.mix_offline(4096);
    let muted_pcm = engine.mix_offline(2048);
    assert!(rms(&muted_pcm) < 1e-4);
}

#[test]
fn p6_fmod_convolution_reverb_ir_distance_automation_stereo_width_and_empty_bypass() {
    use rbr_formats::fmod_studio::FmodConvolutionIr;

    // 1. Subnormal decay (1e-35) + reset() zero-bleed + dry-only exact attenuation on BusDspChain.
    let synth_ir = Arc::new(FmodConvolutionIr {
        channels: 1,
        pcm_i16: (0..256)
            .map(|k| if k == 0 { 24_000 } else { (12_000.0 * (-(k as f32) / 48.0).exp()) as i16 })
            .collect(),
    });
    let wet_eff = vec![FmodBusEffect {
        guid: make_guid(70),
        dsp_type: 32,
        bypassed: false,
        kind: FmodDspEffectKind::ConvolutionReverb {
            ir_bytes_len: 2 + synth_ir.pcm_i16.len() * 2,
            ir: Some(Arc::clone(&synth_ir)),
            wet_db: 0.0,
            dry_db: -80.0,
            linked: true,
            wet_db_curves: Vec::new(),
        },
        param_curves: Vec::new(),
    }];
    let mut conv = BusDspChain::from_effects_for_sr(&wet_eff, 48_000.0);
    let _ = conv.process(1.0, 48_000.0);
    for _ in 0..1024 {
        let y = conv.process(1e-35, 48_000.0);
        assert!(y.is_finite() && (y == 0.0 || y.abs() >= 1e-25));
    }
    conv.reset();
    for _ in 0..2048 {
        assert_eq!(conv.process(0.0, 48_000.0), 0.0, "reset() must leave zero wet bleed");
    }

    // Dry-only ConvolutionReverb (wet_db = -80, no curves, dry_db = -6) => exact dry gain, 0 tail.
    let dry_only_eff = vec![FmodBusEffect {
        guid: make_guid(71),
        dsp_type: 32,
        bypassed: false,
        kind: FmodDspEffectKind::ConvolutionReverb {
            ir_bytes_len: 2 + synth_ir.pcm_i16.len() * 2,
            ir: Some(synth_ir),
            wet_db: -80.0,
            dry_db: -6.0,
            linked: true,
            wet_db_curves: Vec::new(),
        },
        param_curves: Vec::new(),
    }];
    let mut dry_chain = BusDspChain::from_effects_for_sr(&dry_only_eff, 48_000.0);
    let expected_dry = 10.0f32.powf(-6.0 / 20.0);
    let y0 = dry_chain.process(1.0, 48_000.0);
    assert!(
        (y0 - expected_dry).abs() < 1e-4,
        "dry-only ConvolutionReverb must attenuate by exact -6 dB: expected={expected_dry} got={y0}"
    );
    for _ in 0..1024 {
        assert_eq!(dry_chain.process(0.0, 48_000.0), 0.0, "dry-only ConvolutionReverb must emit 0 tail");
    }

    // 2. Real shipped banks (when `out/rbr_game/AudioFMOD/` is present).
    let root = game_root();
    let c2_path = root.join("AudioFMOD/Citroen_C2_S1600.bank");
    if c2_path.is_file() {
        let bank_bytes = fs::read(&c2_path).unwrap();
        let strings_bytes = fs::read(root.join("AudioFMOD/Citroen_C2_S1600.strings.bank")).unwrap();
        let proj = FmodStudioProject::parse(&bank_bytes, Some(&strings_bytes)).unwrap();
        let ext_ev = proj.event("event:/engine_ext").expect("C2 engine_ext");
        let conv_eff = ext_ev
            .master_post_effects
            .iter()
            .chain(&ext_ev.master_pre_effects)
            .chain(ext_ev.return_buses.iter().flat_map(|b| {
                b.pre_ops.iter().chain(&b.post_ops).filter_map(|op| match op {
                    FmodBusOp::Dsp(e) => Some(e),
                    _ => None,
                })
            }))
            .find(|e| matches!(e.kind, FmodDspEffectKind::ConvolutionReverb { .. }))
            .expect("C2 engine_ext ConvolutionReverb");
        if let FmodDspEffectKind::ConvolutionReverb {
            ref ir,
            ref wet_db_curves,
            ..
        } = conv_eff.kind
        {
            assert!(ir.as_ref().is_some_and(|i| i.channels == 8), "C2 engine_ext IR must be 8ch");
            assert!(
                !wet_db_curves.is_empty(),
                "C2 engine_ext ConvolutionReverb must parse BEFF/LIST[PRPS] Distance automation"
            );
            // Evaluate the authored Distance PRPS curve directly: 250 m must be much wetter than 0 m!
            let eval_wet_db = |dist_m: f32| -> f32 {
                wet_db_curves
                    .iter()
                    .map(|c| {
                        let x = if c.param_name.eq_ignore_ascii_case("distance") {
                            dist_m
                        } else {
                            0.0
                        };
                        let raw = c.curve.eval(x);
                        c.map.as_ref().map_or(raw, |m| m.eval(raw))
                    })
                    .sum()
            };
            let db_near = eval_wet_db(0.0);
            let db_far = eval_wet_db(250.0);
            assert!(
                db_far - db_near > 15.0,
                "C2 Distance PRPS wet automation must grow > +15 dB from 0m ({db_near:.1} dB) to 250m ({db_far:.1} dB)"
            );
        }

        // Full FmodBankSynth exterior render on C2: stereo 7.1->Stereo folded IR yields L != R width.
        let resolved = ResolvedFmodBank {
            bank_name: "Citroen_C2_S1600.bank".to_string(),
            bank_path: c2_path,
            strings_path: Some(root.join("AudioFMOD/Citroen_C2_S1600.strings.bank")),
            master_volume: 1.0,
        };
        let (mut synth, _, _) = FmodBankSynth::load(&root, &resolved).unwrap();
        let p_far = AudioVehicleParams {
            engine_rpm: 6200.0,
            throttle: 0.9,
            interior_view: false,
            camera_distance_m: 180.0,
            camera_cone_deg: 0.0,
            ..AudioVehicleParams::default()
        };
        let mut diff = Vec::with_capacity(4096);
        for i in 0..8192 {
            let (l, r) = synth.next_stereo_sample(&p_far, 48_000.0, 1.0);
            assert!(l.is_finite() && r.is_finite());
            if i >= 4096 {
                diff.push(l - r);
            }
        }
        assert!(
            rms(&diff) > 1e-4,
            "C2 exterior 8ch 7.1->Stereo UPOLS convolution must produce stereo width: L-R rms={:.6}",
            rms(&diff)
        );
    }

    // 3. `Fabia_R5.bank` 2ch cabin IR (`event:/engine_int` RBUS): distinct stereo separation L != R.
    let fabia_path = root.join("AudioFMOD/Fabia_R5.bank");
    if fabia_path.is_file() {
        let resolved = ResolvedFmodBank {
            bank_name: "Fabia_R5.bank".to_string(),
            bank_path: fabia_path,
            strings_path: Some(root.join("AudioFMOD/Fabia_R5.strings.bank")),
            master_volume: 1.0,
        };
        let (mut synth, _, _) = FmodBankSynth::load(&root, &resolved).unwrap();
        let p_int = AudioVehicleParams {
            engine_rpm: 5800.0,
            throttle: 0.85,
            interior_view: true,
            ..AudioVehicleParams::default()
        };
        let mut diff = Vec::with_capacity(4096);
        let mut mono_l = Vec::with_capacity(4096);
        for i in 0..8192 {
            let (l, r) = synth.next_stereo_sample(&p_int, 48_000.0, 1.0);
            assert!(l.is_finite() && r.is_finite());
            if i >= 4096 {
                diff.push(l - r);
                mono_l.push(l);
            }
        }
        assert!(
            rms(&mono_l) > 1e-3 && rms(&diff) > 1e-4,
            "Fabia_R5 interior 2ch cabin IR must render audible stereo width: L_rms={:.6} diff_rms={:.6}",
            rms(&mono_l),
            rms(&diff)
        );
    }

    // 4. `306_maxi_B.bank` empty DATA IR graceful bypass (`gear_ext` MBUS / `wheel` GBUS).
    let p306_path = root.join("AudioFMOD/306_maxi_B.bank");
    if p306_path.is_file() {
        let resolved = ResolvedFmodBank {
            bank_name: "306_maxi_B.bank".to_string(),
            bank_path: p306_path,
            strings_path: Some(root.join("AudioFMOD/306_maxi_B.strings.bank")),
            master_volume: 1.0,
        };
        let (mut synth, _, _) = FmodBankSynth::load(&root, &resolved).unwrap();
        let p_ext = AudioVehicleParams {
            engine_rpm: 6500.0,
            throttle: 0.9,
            speed_mps: 28.0,
            wheel_speed_kmh: 100.0,
            interior_view: false,
            camera_distance_m: 12.0,
            ..AudioVehicleParams::default()
        };
        let _ = synth.trigger_gear_shift(false, 2, 3, 0.4);
        for _ in 0..4096 {
            let (l, r) = synth.next_stereo_sample(&p_ext, 48_000.0, 1.0);
            assert!(l.is_finite() && r.is_finite());
        }
    }
}

#[test]
fn heldout_rerbr_wave3_audio_parity() {
    use rbr_audio::{
        AudioEngine, BusDspChain, DistanceBus, EngineSynth, FmodContinuousEvent, FmodEvalParams,
        ImpactAudioKind, ReplayAudioFrame, SpeechPriority,
    };
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodBusEffect, FmodCurve, FmodCurvePoint, FmodDspEffectKind,
        FmodEventGraph, FmodLayerInstrument, FmodSampleRef, ThreeEqSlope,
    };
    use rbr_gameplay::{IncidentSpeechKind, StageEvent};
    use rbr_physics::{CarInputs, SurfaceType, VehicleState};
    use std::path::Path;

    let root = game_root();

    // RA-1: Default chase cone angle is 15 deg (rear/exhaust = 0 deg, front/nose = 180 deg).
    assert_eq!(AudioVehicleParams::default().camera_cone_deg, 15.0);
    assert_eq!(ReplayAudioFrame::default().camera_cone_deg, 15.0);

    // RA-3: Discrete `StageEvent::ExhaustBackfire { intensity: 0.45 }` (< 0.9, e.g. 5600 RPM lift)
    // fires FMOD `event:/backfire_ext` loudly, while raw `trigger_backfire(..., 0.5, ...)` retains
    // `NgpFmodDaemon.exe!0x14000b126` `< 0.9 -> 0.0` gating.
    let exige_path = root.join("AudioFMOD/Exige_S_RGT.bank");
    if exige_path.is_file() {
        let mut ae = AudioEngine::new_for_slot(&root, None, "Exige_S_RGT", true);
        let mut ae_base = AudioEngine::new_for_slot(&root, None, "Exige_S_RGT", true);
        ae.set_environment_audio(0.0, 0.0, 0.0);
        ae_base.set_environment_audio(0.0, 0.0, 0.0);
        let v_run = VehicleState {
            engine_rpm: 4000.0,
            stalled: false,
            gear_idx: 2,
            ..VehicleState::default()
        };
        ae.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, 5.0, 15.0);
        ae_base.update_vehicle_with_camera(&v_run, &CarInputs::default(), SurfaceType::Tarmac, false, 5.0, 15.0);
        ae.handle_stage_events(&[StageEvent::ExhaustBackfire { intensity: 0.45 }]);
        let p_trig = ae.mix_offline(8_000);
        let p_base = ae_base.mix_offline(8_000);
        let diff: Vec<f32> = p_trig.iter().zip(&p_base).map(|(a, b)| a - b).collect();
        let rms_sub_7150 = rms(&diff);
        assert!(
            rms_sub_7150 > 0.005,
            "RA-3: discrete ExhaustBackfire(0.45) must trigger FMOD backfire_ext (got rms={rms_sub_7150:.6})"
        );
    }

    // RA-4: Non-FMOD stage audio obeys 3D distance attenuation (`EXHAUST` 40..100 m, `TIRE` 10..40 m,
    // `GRAVEL` 3..10 m + >20 m hard cutoff, `heli` 50..100 m, `siren` 1..30 m).
    {
        let tone = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: (0..4800)
                .map(|i| 0.7 * ((i as f32 / 48_000.0) * 600.0 * std::f32::consts::TAU).sin())
                .collect(),
        });
        let measure_dist = |dist_m: f32, gravel: bool, heli: bool, siren: bool| {
            let eng = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
            let mut m = MixerState::new(
                48_000.0,
                eng,
                [Some(Arc::clone(&tone)), None, None],
                [None, None, None],
            )
            .with_ambient_clips(AmbientAudioClips {
                gravel_pings: if gravel { vec![Arc::clone(&tone)] } else { Vec::new() },
                heli_exterior: if heli { Some(Arc::clone(&tone)) } else { None },
                ..AmbientAudioClips::default()
            });
            m.prepare(48_000.0);
            m.set_params(AudioVehicleParams {
                engine_rpm: if !gravel && !heli && !siren { 4500.0 } else { 0.0 },
                engine_running: !gravel && !heli && !siren,
                throttle: 0.8,
                speed_mps: if !gravel && !heli && !siren { 20.0 } else { 0.0 },
                surface_class: SurfaceAudioClass::Tarmac,
                gravel_debris_rate: if gravel { 1.0 } else { 0.0 },
                heli_level: if heli { 1.0 } else { 0.0 },
                wind_ambient: 0.0,
                interior_view: false,
                camera_distance_m: dist_m,
                master_volume: 1.0,
                ..AudioVehicleParams::default()
            });
            if siren {
                assert!(
                    m.try_play_one_shot_full(
                        Arc::clone(&tone),
                        0.8,
                        1.0,
                        0.0,
                        VoiceBus::Stage,
                        true,
                        DistanceBus::Siren,
                    )
                    .is_ok()
                );
            }
            let mut buf = vec![0.0f32; 12_000 * 2];
            m.mix_interleaved(&mut buf, 2);
            rms(&buf)
        };
        assert!(measure_dist(5.0, false, false, false) > 0.05);
        assert!(measure_dist(120.0, false, false, false) < 1e-5, "EXHAUST+TIRE must silence beyond 100 m");
        assert!(measure_dist(2.0, true, false, false) > 0.01);
        assert!(measure_dist(22.0, true, false, false) < 1e-6, "GRAVEL must hard-gate past 20 m");
        assert!(measure_dist(30.0, false, true, false) > 0.05);
        // RA2-1 (`RBR!0x004d591a`): active helicopter camera is DS3DMODE_HEADRELATIVE at (0,-1,0),
        // so rotor gain stays full even when the car is 110 m away!
        assert!(
            measure_dist(110.0, false, true, false) > 0.05,
            "RA2-1: active helicopter camera must stay audible when car is 110 m away"
        );
        let siren_1m = measure_dist(1.0, false, false, true);
        let siren_5m = measure_dist(5.0, false, false, true);
        assert!(
            siren_1m > 0.15 && siren_5m > 0.02 && siren_5m < siren_1m * 0.5,
            "DistanceBus::Siren 1..30 m rolloff must attenuate cleanly (1m={siren_1m:.4}, 5m={siren_5m:.4})"
        );
        assert!(measure_dist(35.0, false, false, true) < 1e-6, "DistanceBus::Siren must attenuate to 0 past 30 m");
    }

    // RA-5: BusDspChain live parameter curves (`LowpassSimple` pid=1000, `ThreeEq` pid=1000..=1002,
    // `ParamEq` pid=1002, `SfxReverb` pid=1011) respond to `update_params` even when static base is neutral.
    {
        let lp_curve = FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: 20_000.0, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 100.0, y: 300.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        };
        let mut chain = BusDspChain::from_effects_for_sr(
            &[FmodBusEffect {
                guid: make_guid(201),
                dsp_type: 20,
                bypassed: false,
                kind: FmodDspEffectKind::LowpassSimple { cutoff_hz: 22_000.0 },
                param_curves: vec![(1000, lp_curve)],
            }],
            48_000.0,
        );
        assert_eq!(chain.stage_count(), 1, "automated 22 kHz LowpassSimple must not be pruned");
        let run_hf = |chain: &mut BusDspChain, dist: f32| {
            chain.reset();
            let mut ev = FmodContinuousEvent::from_graph(
                &FmodEventGraph {
                    guid: make_guid(202),
                    path: "event:/test_lp".to_string(),
                    fluctuation_length_s: 0.0,
                    instruments: vec![FmodLayerInstrument {
                        samples: vec![FmodSampleRef {
                            snd_index: 0,
                            sample_index: 0,
                            sample_name: "hf".to_string(),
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
                        output_bus: Default::default(),
                        has_authored_routing: false,
                        pitch_semitone_curves: Vec::new(),
                        probability_pct: 100.0,
                    }],
                    bus_effects: vec![FmodBusEffect {
                        guid: make_guid(203),
                        dsp_type: 20,
                        bypassed: false,
                        kind: FmodDspEffectKind::LowpassSimple { cutoff_hz: 22_000.0 },
                        param_curves: vec![(
                            1000,
                            FmodBoundCurve {
                                param_name: "distance".to_string(),
                                curve: FmodCurve {
                                    points: vec![
                                        FmodCurvePoint { x: 0.0, y: 20_000.0, shape: 0.0, point_type: 0 },
                                        FmodCurvePoint { x: 100.0, y: 300.0, shape: 0.0, point_type: 0 },
                                    ],
                                },
                                map: None,
                            },
                        )],
                    }],
                    track_buses: Vec::new(),
                    return_buses: Vec::new(),
                    master_pre_effects: Vec::new(),
                    master_post_effects: Vec::new(),
                                    param_seek_speeds: Vec::new(),
                },
                &HashMap::from([(
                    (0, 0),
                    make_pcm_loop(
                        48_000,
                        (0..4096)
                            .map(|i| 0.5 * ((i as f32 / 48_000.0) * 6000.0 * std::f32::consts::TAU).sin())
                            .collect(),
                    ),
                )]),
                48_000.0,
            )
            .unwrap();
            let p = FmodEvalParams { distance_m: dist, ..Default::default() };
            ev.update_targets(p);
            let mut out = Vec::with_capacity(4096);
            for _ in 0..4096 {
                out.push(ev.next_stereo_sample(48_000.0, 0.05, 1.0).0);
            }
            rms(&out[1024..])
        };
        let rms_near = run_hf(&mut chain, 0.0);
        let rms_far = run_hf(&mut chain, 100.0);
        assert!(
            rms_near > rms_far * 4.0,
            "RA-5: automated LowpassSimple must attenuate 6 kHz at 100 m (near={rms_near:.4}, far={rms_far:.4})"
        );

        // Also test automated `ThreeEq` (`pid=1000..=1002`) neutral base (`0/0/0 dB`) sweeping to `-40 dB`.
        let mut teq = BusDspChain::from_effects_for_sr(
            &[FmodBusEffect {
                guid: make_guid(204),
                dsp_type: 28,
                bypassed: false,
                kind: FmodDspEffectKind::ThreeEq {
                    low_gain_db: 0.0,
                    mid_gain_db: 0.0,
                    high_gain_db: 0.0,
                    low_crossover_hz: 400.0,
                    high_crossover_hz: 4000.0,
                    slope: ThreeEqSlope::Slope24Db,
                },
                param_curves: vec![(
                    1002,
                    FmodBoundCurve {
                        param_name: "distance".to_string(),
                        curve: FmodCurve {
                            points: vec![
                                FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                                FmodCurvePoint { x: 100.0, y: -40.0, shape: 0.0, point_type: 0 },
                            ],
                        },
                        map: None,
                    },
                )],
            }],
            48_000.0,
        );
        assert_eq!(teq.stage_count(), 1);
        let _ = teq.process(0.1, 48_000.0);
    }

    // RA-6: `INST+33` trigger probability (`probability_pct`) & looping `MUIT` playlist cycling.
    {
        let pool = HashMap::from([
            ((0, 0), make_pcm_loop(48_000, vec![0.25; 128])),
            ((0, 1), make_pcm_loop(48_000, vec![0.85; 128])),
        ]);
        // (a) 0% probability never fires; 50% fires strictly between 15% and 85% across 60 entries.
        let make_prob_ev = |prob_pct: f32| {
            FmodContinuousEvent::from_graph(
                &FmodEventGraph {
                    guid: make_guid(205),
                    path: "event:/prob".to_string(),
                    fluctuation_length_s: 0.0,
                    instruments: vec![FmodLayerInstrument {
                        samples: vec![FmodSampleRef {
                            snd_index: 0,
                            sample_index: 1,
                            sample_name: "bang".to_string(),
                            weight: 100.0,
                            volume_db: 0.0,
                            pitch_semitones: 0.0,
                        }],
                        is_playlist: false,
                        range_gates: vec![("throttle".to_string(), 0.5, 1.0)],
                        looping: false,
                        loop_count: 0,
                        base_volume_db: 0.0,
                        base_pitch_semitones: 0.0,
                        autopitch_param: None,
                        autopitch_root: 0.0,
                        fade_curves: Vec::new(),
                        volume_db_curves: Vec::new(),
                        gain_paths: Vec::new(),
                        output_bus: Default::default(),
                        has_authored_routing: false,
                        pitch_semitone_curves: Vec::new(),
                        probability_pct: prob_pct,
                    }],
                    bus_effects: Vec::new(),
                    track_buses: Vec::new(),
                    return_buses: Vec::new(),
                    master_pre_effects: Vec::new(),
                    master_post_effects: Vec::new(),
                                    param_seek_speeds: Vec::new(),
                },
                &pool,
                48_000.0,
            )
            .unwrap()
        };
        let mut ev0 = make_prob_ev(0.0);
        let mut ev50 = make_prob_ev(50.0);
        let p_off = FmodEvalParams { throttle: 0.0, ..Default::default() };
        let p_on = FmodEvalParams { throttle: 0.9, ..Default::default() };
        let mut hits0 = 0usize;
        let mut hits50 = 0usize;
        for _ in 0..60 {
            ev0.update_targets(p_off);
            ev50.update_targets(p_off);
            for _ in 0..32 {
                let _ = ev0.next_stereo_sample(48_000.0, 0.05, 1.0);
                let _ = ev50.next_stereo_sample(48_000.0, 0.05, 1.0);
            }
            ev0.update_targets(p_on);
            ev50.update_targets(p_on);
            let mut pk0 = 0.0f32;
            let mut pk50 = 0.0f32;
            for _ in 0..96 {
                pk0 = pk0.max(ev0.next_stereo_sample(48_000.0, 0.05, 1.0).0.abs());
                pk50 = pk50.max(ev50.next_stereo_sample(48_000.0, 0.05, 1.0).0.abs());
            }
            if pk0 > 0.1 { hits0 += 1; }
            if pk50 > 0.1 { hits50 += 1; }
        }
        assert_eq!(hits0, 0, "0% probability instrument must never trigger");
        assert!(
            (10..=50).contains(&hits50),
            "50% probability instrument must fire probabilistically (got {hits50}/60)"
        );

        // (b) Looping MUIT (`loop_count == -1`, 2 equal-weight variants with levels 0.25 vs 0.85)
        //     must visit BOTH variants across loop wraps!
        let mut muit_ev = FmodContinuousEvent::from_graph(
            &FmodEventGraph {
                guid: make_guid(206),
                path: "event:/muit".to_string(),
                fluctuation_length_s: 0.0,
                instruments: vec![FmodLayerInstrument {
                    samples: vec![
                        FmodSampleRef {
                            snd_index: 0,
                            sample_index: 0,
                            sample_name: "low".to_string(),
                            weight: 50.0,
                            volume_db: 0.0,
                            pitch_semitones: 0.0,
                        },
                        FmodSampleRef {
                            snd_index: 0,
                            sample_index: 1,
                            sample_name: "high".to_string(),
                            weight: 50.0,
                            volume_db: 0.0,
                            pitch_semitones: 0.0,
                        },
                    ],
                    is_playlist: true,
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
                    output_bus: Default::default(),
                    has_authored_routing: false,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                }],
                bus_effects: Vec::new(),
                track_buses: Vec::new(),
                return_buses: Vec::new(),
                master_pre_effects: Vec::new(),
                master_post_effects: Vec::new(),
                            param_seek_speeds: Vec::new(),
            },
            &pool,
            48_000.0,
        )
        .unwrap();
        muit_ev.update_targets(FmodEvalParams::default());
        let mut saw_low = false;
        let mut saw_high = false;
        for i in 0..8192 {
            let s = muit_ev.next_stereo_sample(48_000.0, 0.05, 1.0).0;
            if i >= 1024 {
                if (s - 0.25).abs() < 0.04 { saw_low = true; }
                if (s - 0.85).abs() < 0.04 { saw_high = true; }
            }
        }
        assert!(
            saw_low && saw_high,
            "RA-6: looping MUIT playlist must cycle between variants on loop wrap (low={saw_low}, high={saw_high})"
        );
    }

    // RA-8: `Damage` jumps ahead of queued `PaceNote`s; `SpectatorChopper` purges queue + active speech.
    {
        let tone_lo = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.25; 1024],
        });
        let tone_hi = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.80; 1024],
        });
        let eng = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
        let mut m = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None]);
        m.set_params(AudioVehicleParams {
            engine_rpm: 0.0,
            engine_running: false,
            wind_ambient: 0.0,
            master_volume: 1.0,
            ..AudioVehicleParams::default()
        });
        // Enqueue 2 PaceNotes, then 1 Damage -> Damage must jump to index 0!
        assert!(m.try_enqueue_codriver_clip(Arc::clone(&tone_lo)).is_ok());
        assert!(m.try_enqueue_codriver_clip(Arc::clone(&tone_lo)).is_ok());
        assert!(m.try_enqueue_speech_clip(Arc::clone(&tone_hi), SpeechPriority::Damage, 1.0).is_ok());
        let mut first = vec![0.0f32; 512 * 2];
        m.mix_interleaved(&mut first, 2);
        let peak_first = first.iter().fold(0.0f32, |a, &x| a.max(x.abs()));
        assert!(
            peak_first > 0.55,
            "RA-8: Damage priority must speak ahead of queued PaceNotes (peak={peak_first:.4})"
        );
        // SpectatorChopper (`purge_queue = true`) purges active + remaining queued PaceNotes!
        assert!(
            m.try_enqueue_speech_clip_with_purge(
                Arc::clone(&tone_lo),
                SpeechPriority::Incident,
                0.5,
                true,
            )
            .is_ok()
        );
        let mut drain_chop = vec![0.0f32; 1200 * 2];
        m.mix_interleaved(&mut drain_chop, 2);
        let mut after_chop = vec![0.0f32; 4096 * 2];
        m.mix_interleaved(&mut after_chop, 2);
        assert!(
            rms(&after_chop) < 1e-4,
            "RA-8: SpectatorChopper purge must clear all prior queued pacenotes"
        );
    }

    // RA-10 & RA-11: `[IMPACT::RANGED]` (20 clips + retail formula), `SuspensionHit` wiring,
    // `CAR::RUMBLE` gating (interior + non-tarmac only), tyre 1000 Hz interior LP, and real
    // `turbo.wav` (turbo only, silent NA) & `trans.wav` mechanical layers!
    assert_eq!(AudioEngine::ranged_impact_index(199.9, 0, 20), None);
    assert_eq!(AudioEngine::ranged_impact_index(200.0, 0, 20), Some(0));
    assert_eq!(AudioEngine::ranged_impact_index(200.0, 2, 20), Some(2));
    assert_eq!(AudioEngine::ranged_impact_index(2200.0, 0, 20), Some(10));
    // Retail `RBR!0x004b2f2a..0x004b2f40`: overflow top-caps to `len - 1 - (jitter % 3)` (`19/18/17`).
    assert_eq!(AudioEngine::ranged_impact_index(9999.0, 0, 20), Some(19));
    assert_eq!(AudioEngine::ranged_impact_index(9999.0, 1, 20), Some(18));
    assert_eq!(AudioEngine::ranged_impact_index(9999.0, 2, 20), Some(17));

    if root.join("audio.dat").is_file() {
        let mut ae = AudioEngine::new(&root, "XSARA", true);
        assert_eq!(ae.ranged_impact_count(), 20, "RA-10: must load all 20 [IMPACT::RANGED] clips");
        ae.set_environment_audio(0.0, 0.0, 0.0);
        let v_idle = VehicleState {
            engine_rpm: 0.0,
            stalled: true,
            ..VehicleState::default()
        };
        ae.update_vehicle_with_camera(&v_idle, &CarInputs::default(), SurfaceType::Gravel, true, 0.5, 0.0);
        ae.handle_stage_events(&[StageEvent::SuspensionHit {
            wheel_idx: 0,
            intensity: 0.9,
        }]);
        let sus_rms = rms(&ae.mix_offline(6000));
        assert!(sus_rms > 0.005, "RA-10: StageEvent::SuspensionHit must produce audible suspension hit (rms={sus_rms:.5})");

        // Also check `EngineSynth` stock `.eng` loads real `turbo.wav` & `trans.wav`, and NA (`boost_norm=0`)
        // differs cleanly from turbo (`boost_norm=0.95`), and `trans.wav` adds whine in gear vs neutral!
        let mut eng_stock = EngineSynth::load_for_car(&root, "XSARA");
        assert!(eng_stock.has_turbo_loop(), "RA-11: stock EngineSynth must load turbo.wav");
        assert!(eng_stock.has_trans_loop(), "RA-11: stock EngineSynth must load trans.wav");
        let p_na = AudioVehicleParams {
            engine_rpm: 5000.0,
            throttle: 0.9,
            boost_norm: 0.0,
            speed_mps: 0.0,
            gear_idx: 1,
            interior_view: false,
            ..AudioVehicleParams::default()
        };
        let p_turbo = AudioVehicleParams { boost_norm: 0.95, ..p_na };
        let mut e_na = eng_stock.clone();
        let mut e_tb = eng_stock.clone();
        let mut diff_tb = 0.0f32;
        for _ in 0..4096 {
            let a = e_na.next_sample_full(&p_na, 48_000.0);
            let b = e_tb.next_sample_full(&p_turbo, 48_000.0);
            diff_tb = diff_tb.max((a - b).abs());
        }
        // `A3a-O5-1` (`RBR!0x004b0e47..0x004b0ebe -> 0x004ac8c0`): cameras `0..=8` pass `1.0` into
        // `[esi+0x1d8]` (`CDXTurbo` `0x004b0f65`) while cameras `>= 9` pass `0.8` (`1.0 / 0.8 = 1.25x`).
        assert!(diff_tb > 0.01, "RA-11: boost_norm>0 must engage real turbo.wav layer (diff={diff_tb:.5})");
        let p_na_ext9 = AudioVehicleParams { engine_cam_scale: 0.8, ..p_na };
        let p_tb_ext9 = AudioVehicleParams { engine_cam_scale: 0.8, ..p_turbo };
        let mut e_na_c = eng_stock.clone();
        let mut e_tb_c = eng_stock.clone();
        let mut diff_tb_ext9 = 0.0f32;
        for _ in 0..4096 {
            let a = e_na_c.next_sample_full(&p_na_ext9, 48_000.0);
            let b = e_tb_c.next_sample_full(&p_tb_ext9, 48_000.0);
            diff_tb_ext9 = diff_tb_ext9.max((a - b).abs());
        }
        let tb_ratio = diff_tb / diff_tb_ext9.max(1e-9);
        assert!(
            (tb_ratio - 1.25).abs() < 0.05,
            "A3a-O5-1: turbo.wav must scale by cam_scale (1.0 / 0.8 = 1.25x): drive={diff_tb:.5}, ext9={diff_tb_ext9:.5}, ratio={tb_ratio:.3}"
        );
        // `A3a-O3-4` (`RBR!0x004d3040..0x004d3209`): `trans.wav` plays strictly inside the cabin
        // (`interior_view == true`) and is silent in exterior views (`interior_view == false`).
        let p_na_int = AudioVehicleParams { interior_view: true, ..p_na };
        let p_gear_int = AudioVehicleParams { gear_idx: 3, speed_mps: 35.0, interior_view: true, ..p_na };
        let p_gear_ext = AudioVehicleParams { gear_idx: 3, speed_mps: 35.0, interior_view: false, ..p_na };
        let mut e_n = eng_stock.clone();
        let mut e_g = eng_stock.clone();
        let mut e_ne = eng_stock.clone();
        let mut e_ge = eng_stock.clone();
        let mut diff_tr_int = 0.0f32;
        let mut diff_tr_ext = 0.0f32;
        for _ in 0..4096 {
            let a = e_n.next_sample_full(&p_na_int, 48_000.0);
            let b = e_g.next_sample_full(&p_gear_int, 48_000.0);
            diff_tr_int = diff_tr_int.max((a - b).abs());
            let ae = e_ne.next_sample_full(&p_na, 48_000.0);
            let be = e_ge.next_sample_full(&p_gear_ext, 48_000.0);
            diff_tr_ext = diff_tr_ext.max((ae - be).abs());
        }
        assert!(diff_tr_int > 0.005, "RA-11/A3a-O3-4: moving in-gear in interior must engage real trans.wav layer (diff={diff_tr_int:.5})");
        assert_eq!(diff_tr_ext, 0.0, "A3a-O3-4: trans.wav must remain strictly silent in exterior views");
        let _ = eng_stock.next_sample(4000.0, 0.8, true, 48_000.0);
    }

    // RA-11: `CAR::RUMBLE` strictly silent outside & on tarmac, audible inside on gravel!
    {
        let rumble_clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.8; 4096],
        });
        let eval_rumble = |interior: bool, surf: SurfaceAudioClass| {
            let eng = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
            let mut m = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None])
                .with_ambient_clips(AmbientAudioClips {
                    rumble: Some(Arc::clone(&rumble_clip)),
                    ..AmbientAudioClips::default()
                });
            m.set_params(AudioVehicleParams {
                engine_rpm: 0.0,
                engine_running: false,
                speed_mps: 25.0,
                surface_class: surf,
                interior_view: interior,
                wind_ambient: 0.0,
                master_volume: 1.0,
                ..AudioVehicleParams::default()
            });
            let mut buf = vec![0.0f32; 8192 * 2];
            m.mix_interleaved(&mut buf, 2);
            rms(&buf[4096..])
        };
        assert!(eval_rumble(false, SurfaceAudioClass::Gravel) < 1e-6, "CAR::RUMBLE must be silent outside");
        assert!(eval_rumble(true, SurfaceAudioClass::Tarmac) < 1e-6, "CAR::RUMBLE must be silent on tarmac");
        assert!(eval_rumble(true, SurfaceAudioClass::Gravel) > 0.05, "CAR::RUMBLE must play inside on gravel");
    }

    let _ = IncidentSpeechKind::SpectatorChopper;
    let _ = ImpactAudioKind::HardWall;
}

#[test]
fn heldout_rerbr_wave6_low_audio_ra12_ra13() {
    // 1. RA-12: Wiper SFX strictly silent outside cabin (`RBR!0x004ad4aa..0x004ad4b2`).
    let root = game_root();
    if root.join("audio.dat").is_file() {
        let mut ae_int = AudioEngine::new(&root, "synthetic", true);
        let mut ae_ext = AudioEngine::new(&root, "synthetic", true);
        let mut ae_base = AudioEngine::new(&root, "synthetic", true);
        let stopped = VehicleState {
            engine_rpm: 0.0,
            stalled: true,
            ..VehicleState::default()
        };
        ae_int.update_vehicle(&stopped, &CarInputs::default(), SurfaceType::Tarmac, false);
        ae_ext.update_vehicle(&stopped, &CarInputs::default(), SurfaceType::Tarmac, false);
        ae_base.update_vehicle(&stopped, &CarInputs::default(), SurfaceType::Tarmac, false);
        let _ = ae_int.mix_offline(1024);
        let _ = ae_ext.mix_offline(1024);
        let _ = ae_base.mix_offline(1024);
        ae_int.trigger_wiper_stroke_for_view(true, true);
        ae_ext.trigger_wiper_stroke_for_view(true, false);
        let p_int = ae_int.mix_offline(9600);
        let p_ext = ae_ext.mix_offline(9600);
        let p_base = ae_base.mix_offline(9600);
        let diff_int: Vec<f32> = p_int.iter().zip(&p_base).map(|(a, b)| a - b).collect();
        let diff_ext: Vec<f32> = p_ext.iter().zip(&p_base).map(|(a, b)| a - b).collect();
        assert!(rms(&diff_int) > 0.005, "RA-12: interior wipers must be audible");
        assert!(
            rms(&diff_ext) < 1e-6,
            "RA-12: exterior wipers must be strictly silent (got delta rms={})",
            rms(&diff_ext)
        );
    }

    // 2. RA-13: Procedural rain exterior gain must be louder (~2x) than 300 Hz-filtered interior rain.
    let mut rain_ext = rbr_audio::dsp::ProceduralRainSynth::default();
    let mut rain_int = rbr_audio::dsp::ProceduralRainSynth::default();
    let ext: Vec<f32> = (0..24_000)
        .map(|_| rain_ext.next_sample(0.9, false, 48_000.0))
        .collect();
    let int: Vec<f32> = (0..24_000)
        .map(|_| rain_int.next_sample(0.9, true, 48_000.0))
        .collect();
    let r_ext = rms(&ext[4800..]);
    let r_int = rms(&int[4800..]);
    assert!(
        r_ext > r_int * 1.5 && r_int > 0.003,
        "RA-13: exterior rain must be ~2x louder than interior filtered rain (ext={r_ext:.5}, int={r_int:.5})"
    );
}

#[test]
fn heldout_rerbr_round2_audio_ra2_1_to_ra2_3() {
    use rbr_audio::fmod_synth::{FmodContinuousEvent, FmodEvalParams, FmodPcmLoop};
    use rbr_formats::fmod_studio::{FmodEventGraph, FmodLayerInstrument, FmodSampleRef};
    use rbr_formats::ini::{AudioAmpSounds, AudioIniConfig};
    use std::collections::HashMap;
    use std::path::Path;

    let root = game_root();

    // 1. RA2-1: `AudioEngine::trigger_spectator_siren` stays audible on distant trackside TV cuts
    //    (car 80 m away from camera) because retail positions siren HEADRELATIVE at 5..20 m from camera.
    if root.join("audio.dat").is_file() {
        let mut ae_siren = AudioEngine::new(&root, "synthetic", true);
        let mut ae_base = AudioEngine::new(&root, "synthetic", true);
        let rf_far = ReplayAudioFrame {
            engine_rpm: 0.0,
            throttle: 0.0,
            speed_mps: 25.0,
            interior_view: false,
            camera_distance_m: 80.0,
            has_turbo: false,
            ..ReplayAudioFrame::default()
        };
        ae_siren.update_replay_frame(&rf_far);
        ae_base.update_replay_frame(&rf_far);
        let _ = ae_siren.mix_offline(1024);
        let _ = ae_base.mix_offline(1024);
        ae_siren.trigger_spectator_siren();
        let p_siren = ae_siren.mix_offline(12_000);
        let p_base = ae_base.mix_offline(12_000);
        let diff: Vec<f32> = p_siren.iter().zip(&p_base).map(|(a, b)| a - b).collect();
        assert!(
            rms(&diff) > 0.002,
            "RA2-1: trackside spectator siren must remain audible when car is 80 m away (rms={:.5})",
            rms(&diff)
        );
    }

    // 2. RA2-2: Multi-variant looping `MUIT` playlist without FSB5 `loop_points` plays FULL uncropped
    //    bounds `[0..len-1]` (including leading/trailing 8% impulses!) without self-loop crossfade.
    {
        let mut clip_a = vec![0.0f32; 2000];
        let mut clip_b = vec![0.0f32; 2000];
        // Put distinctive impulses inside the first 8% (indices 50..80) AND last 8% (1910..1940)
        // which the old 8%..92% crop completely deleted!
        for i in 50..80 {
            clip_a[i] = 0.8;
            clip_b[i] = 0.8;
        }
        for i in 1910..1940 {
            clip_a[i] = -0.8;
            clip_b[i] = -0.8;
        }
        let pcm_a = Arc::new(FmodPcmLoop::from_mono(48_000, clip_a).unwrap());
        let pcm_b = Arc::new(FmodPcmLoop::from_mono(48_000, clip_b).unwrap());
        assert!(!pcm_a.has_explicit_loop_points);
        let mut ev = FmodContinuousEvent::from_graph(
            &FmodEventGraph {
                guid: Default::default(),
                path: "event:/muit_test".to_string(),
                fluctuation_length_s: 0.0,
                instruments: vec![FmodLayerInstrument {
                    samples: vec![
                        FmodSampleRef {
                            snd_index: 0,
                            sample_index: 0,
                            sample_name: "a".to_string(),
                            weight: 1.0,
                            volume_db: 0.0,
                            pitch_semitones: 0.0,
                        },
                        FmodSampleRef {
                            snd_index: 0,
                            sample_index: 1,
                            sample_name: "b".to_string(),
                            weight: 1.0,
                            volume_db: 0.0,
                            pitch_semitones: 0.0,
                        },
                    ],
                    is_playlist: true,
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
                    output_bus: Default::default(),
                    has_authored_routing: false,
                    pitch_semitone_curves: Vec::new(),
                    probability_pct: 100.0,
                }],
                bus_effects: Vec::new(),
                track_buses: Vec::new(),
                return_buses: Vec::new(),
                master_pre_effects: Vec::new(),
                master_post_effects: Vec::new(),
                            param_seek_speeds: Vec::new(),
            },
            &HashMap::from([((0, 0), pcm_a), ((0, 1), pcm_b)]),
            48_000.0,
        )
        .unwrap();
        ev.update_targets(FmodEvalParams::default());
        let mut out = Vec::with_capacity(2100);
        for _ in 0..2100 {
            out.push(ev.next_stereo_sample(48_000.0, 1.0, 1.0).0);
        }
        let max_pos = out[45..95].iter().copied().fold(0.0f32, f32::max);
        let min_neg = out[1900..1950].iter().copied().fold(0.0f32, f32::min);
        assert!(
            max_pos > 0.4 && min_neg < -0.4,
            "RA2-2: looping MUIT playlist must preserve first & last 8% uncropped audio (max_pos={max_pos:.3}, min_neg={min_neg:.3})"
        );
    }

    // 3. RA2-3: Stock `.eng` / `turbo.wav` / `trans.wav` obey `audio.ini [AMP::SOUNDS]` (`Engine`,
    //    `Turbo`, `EngineTransmission`/`TransmissionDiff`), turbo is ~3x louder inside vs outside,
    //    and NA replays (`has_turbo: false`) emit ZERO turbo whistle!
    if root.join("audio.dat").is_file() {
        let eng_stock = EngineSynth::load_for_car(&root, "XSARA");
        let run_mix = |amp: AudioAmpSounds, interior: bool, boost: f32, gear: i32| {
            let mut m = MixerState::new(
                48_000.0,
                eng_stock.clone(),
                [None, None, None],
                [None, None, None],
            )
            .with_audio_ini(
                &AudioIniConfig {
                    amp,
                    ..AudioIniConfig::default()
                },
                None,
            );
            m.prepare(48_000.0);
            m.set_params(AudioVehicleParams {
                engine_rpm: 5000.0,
                engine_running: true,
                throttle: 0.9,
                boost_norm: boost,
                speed_mps: 35.0,
                gear_idx: gear,
                interior_view: interior,
                camera_distance_m: if interior { 0.5 } else { 4.5 },
                wind_ambient: 0.0,
                master_volume: 1.0,
                ..AudioVehicleParams::default()
            });
            let mut buf = vec![0.0f32; 8192 * 2];
            m.mix_interleaved(&mut buf, 2);
            buf
        };
        // Isolate turbo layer by setting `amp.engine = 0, amp.engine_transmission = 0, amp.transmission_diff = 0`:
        let amp_turbo_1 = AudioAmpSounds {
            engine: 0.0,
            engine_transmission: 0.0,
            transmission_diff: 0.0,
            turbo: 1.0,
            ..AudioAmpSounds::unity()
        };
        let amp_turbo_02 = AudioAmpSounds { turbo: 0.2, ..amp_turbo_1 };
        let tb_int = rms(&run_mix(amp_turbo_1, true, 0.95, 1)[2048..]);
        let tb_ext = rms(&run_mix(amp_turbo_1, false, 0.95, 1)[2048..]);
        let tb_int_02 = rms(&run_mix(amp_turbo_02, true, 0.95, 1)[2048..]);
        assert!(
            tb_int > tb_ext * 2.2 && tb_ext > 1e-4,
            "RA2-3: turbo must be ~3x louder inside cabin than outside (int={tb_int:.5}, ext={tb_ext:.5})"
        );
        assert!(
            (tb_int_02 / tb_int - 0.2).abs() < 0.04,
            "RA2-3: amp.turbo=0.2 must scale turbo.wav by 0.2x (ratio={:.3})",
            tb_int_02 / tb_int
        );

        // NA replay (`has_turbo: false`) vs Turbo replay (`has_turbo: true`) on stock XSARA:
        let mut ae_na = AudioEngine::new(&root, "XSARA", true);
        let mut ae_tb = AudioEngine::new(&root, "XSARA", true);
        let base_rf = ReplayAudioFrame {
            engine_rpm: 6500.0,
            throttle: 1.0,
            speed_mps: 30.0,
            gear_idx: 3,
            interior_view: true,
            has_turbo: false,
            ..ReplayAudioFrame::default()
        };
        ae_na.update_replay_frame(&base_rf);
        ae_tb.update_replay_frame(&ReplayAudioFrame { has_turbo: true, ..base_rf });
        let na_pcm = ae_na.mix_offline(8192);
        let tb_pcm = ae_tb.mix_offline(8192);
        let diff_rms = rms(&na_pcm.iter().zip(&tb_pcm).map(|(a, b)| a - b).collect::<Vec<_>>());
        assert!(
            diff_rms > 1e-3,
            "RA2-3: replay has_turbo=false must suppress turbo.wav compared to has_turbo=true (diff_rms={diff_rms:.5})"
        );
    }

    // 4. RA2-4: Wall reflection `0.5..1.0` RPM ramp applies to exterior live driving too (bypassed in
    //    Replay), and a detached cabin door leaks direct engine signal into that ear inside the cabin!
    {
        let measure_ext_refl = |rpm: f32, music_mode: rbr_audio::MusicMode| {
            let eng_a = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
            let eng_b = eng_a.clone();
            let run = |eng, refl: f32| {
                let mut m = MixerState::new(48_000.0, eng, [None, None, None], [None, None, None]);
                m.prepare(48_000.0);
                m.set_params(AudioVehicleParams {
                    engine_rpm: rpm,
                    engine_running: true,
                    throttle: 0.7,
                    interior_view: false,
                    music_mode,
                    wall_reflection_l: refl,
                    wall_reflection_r: refl,
                    refl_dist_l_m: 6.0,
                    refl_dist_r_m: 6.0,
                    wind_ambient: 0.0,
                    // Keep gain in `soft_limit` (`tanh`) linear region at full retail `cam_scale=1.0` (`A3a-O5-1`)
                    // so Replay's extra tail-on low-shelf boost doesn't compress `tanh(dry+refl) - tanh(dry)`.
                    master_volume: 0.05,
                    ..AudioVehicleParams::default()
                });
                let mut buf = vec![0.0f32; 8192 * 2];
                m.mix_interleaved(&mut buf, 2);
                buf
            };
            let dry = run(eng_a, 0.0);
            let wet = run(eng_b, 1.0);
            rms(
                &dry[4096..]
                    .iter()
                    .zip(&wet[4096..])
                    .map(|(a, b)| a - b)
                    .collect::<Vec<_>>(),
            )
        };
        // `A3a-O3-8` (`RBR!0x004ced33..0x004ced49`): reflections tap pre-`E30Engine::Vf08` MixScale
        // PCM (`CDXEngine+0x20df8`) BEFORE exterior `>2500 RPM` low-shelf boost; compare live vs
        // replay reflection delta at the same RPM to isolate the exact `0x004b1344..0x004b139c`
        // `128..256` (`0.5..1.0`) `0..4500 RPM` ramp!
        let refl_live_900 = measure_ext_refl(900.0, rbr_audio::MusicMode::Off);
        let refl_replay_900 = measure_ext_refl(900.0, rbr_audio::MusicMode::Replay).max(1e-6);
        let refl_live_4500 = measure_ext_refl(4500.0, rbr_audio::MusicMode::Off);
        let refl_replay_4500 = measure_ext_refl(4500.0, rbr_audio::MusicMode::Replay).max(1e-6);
        let ratio_low = refl_live_900 / refl_replay_900;
        let ratio_hi = refl_live_4500 / refl_replay_4500;
        assert!(
            (ratio_low - 0.60).abs() < 0.05 && (ratio_hi - 1.00).abs() < 0.05 && ratio_hi > ratio_low * 1.5,
            "RA2-4: exterior live/replay reflection ratio must ramp 0.60 -> 1.00 from 900 to 4500 RPM (low={ratio_low:.4}, hi={ratio_hi:.4})"
        );

        // Detached left door inside cabin leaks engine into left channel vs right channel:
        let eng_d = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
        let mut m_door = MixerState::new(48_000.0, eng_d, [None, None, None], [None, None, None]);
        m_door.prepare(48_000.0);
        m_door.set_params(AudioVehicleParams {
            engine_rpm: 4000.0,
            engine_running: true,
            throttle: 0.8,
            interior_view: true,
            door_detached_l: true,
            door_detached_r: false,
            wall_reflection_l: 0.0,
            wall_reflection_r: 0.0,
            wind_ambient: 0.0,
            master_volume: 1.0,
            ..AudioVehicleParams::default()
        });
        let mut dbuf = vec![0.0f32; 8192 * 2];
        m_door.mix_interleaved(&mut dbuf, 2);
        let dl = rms(&dbuf[4096..].iter().step_by(2).copied().collect::<Vec<_>>());
        let dr = rms(&dbuf[4096..].iter().skip(1).step_by(2).copied().collect::<Vec<_>>());
        // `A3-O4-2`/`A3a-O5-1`: removing spurious `0.62` on `eng_l/eng_r` keeps cabin engine and
        // detached-door bleed aligned at retail `cam_scale = 1.0` (`L/R > 1.05`).
        assert!(
            dl > dr * 1.05,
            "RA2-4: detached left door must leak engine into left cabin channel (L={dl:.4}, R={dr:.4})"
        );
    }

    // 5. RA2-5: Exterior 200 Hz additive low-shelf scales strongly above 2500 RPM (5000 vs 2500 RPM),
    //    and rescaled `[IMPACT::RANGED]` reaches `01.wav` (`idx == 0`) at live threshold `0.15`!
    {
        let mut e_2500 = EngineSynth::load_for_car(Path::new("/nonexistent"), "synthetic");
        let mut e_5000 = e_2500.clone();
        let p_2500 = AudioVehicleParams {
            engine_rpm: 2500.0,
            engine_running: true,
            throttle: 0.8,
            interior_view: false,
            ..AudioVehicleParams::default()
        };
        let p_5000 = AudioVehicleParams { engine_rpm: 5000.0, ..p_2500 };
        let s_2500: Vec<f32> = (0..4096)
            .map(|_| e_2500.next_sample_full(&p_2500, 48_000.0))
            .collect();
        let s_5000: Vec<f32> = (0..4096)
            .map(|_| e_5000.next_sample_full(&p_5000, 48_000.0))
            .collect();
        assert!(
            rms(&s_5000[1024..]) > rms(&s_2500[1024..]) * 1.5,
            "RA2-5: exterior additive 200 Hz shelf must strongly boost 5000 RPM vs 2500 RPM ({:.4} vs {:.4})",
            rms(&s_5000[1024..]),
            rms(&s_2500[1024..])
        );

        let norm_light = ((0.15f32 - 0.15).max(0.0) / 0.85).clamp(0.0, 1.0);
        assert_eq!(
            AudioEngine::ranged_impact_index(200.0 + norm_light * 3800.0, 0, 20),
            Some(0),
            "RA2-5: live minimum impact intensity 0.15 must reach 01.wav (index 0)"
        );
    }
}

#[test]
fn def_audio_return_delay_reopen_trigger_fixed_mute_and_gen_reclaim_taps() {
    use rbr_audio::fmod_synth::{FmodDiscreteRuntime, FmodEvalParams, FmodPcmLoop};
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodBusOp, FmodConvolutionIr, FmodCurve,
        FmodCurvePoint, FmodDspEffectKind, FmodEventGraph, FmodGuid, FmodLayerInstrument,
        FmodSampleRef, FmodSendRoute,
    };

    const SR: f32 = 48_000.0;
    const T_DRY: FmodGuid = FmodGuid([0xA1; 16]);
    const T_WET: FmodGuid = FmodGuid([0xA2; 16]);
    const R1: FmodGuid = FmodGuid([0xB1; 16]);
    const R2: FmodGuid = FmodGuid([0xB2; 16]);

    let curve = |param: &str, pts: &[(f32, f32)]| FmodBoundCurve {
        param_name: param.to_string(),
        curve: FmodCurve {
            points: pts
                .iter()
                .map(|&(x, y)| FmodCurvePoint {
                    x,
                    y,
                    shape: 0.0,
                    point_type: 0,
                })
                .collect(),
        },
        map: None,
    };
    let echo_wet_only = |delay_ms: f32| {
        FmodBusOp::Dsp(FmodBusEffect {
            guid: FmodGuid([0x66; 16]),
            dsp_type: 6,
            bypassed: false,
            kind: FmodDspEffectKind::Echo {
                delay_ms,
                feedback_pct: 0.0,
                dry_db: -80.0,
                wet_db: 0.0,
            },
            param_curves: Vec::new(),
        })
    };
    let conv_ir_effect = |delay_samples: usize| {
        let mut ir = vec![0i16; delay_samples + 16];
        ir[delay_samples] = i16::MAX;
        FmodBusEffect {
            guid: FmodGuid([0x77; 16]),
            dsp_type: 19,
            bypassed: false,
            kind: FmodDspEffectKind::ConvolutionReverb {
                ir_bytes_len: 2 + ir.len() * 2,
                ir: Some(Arc::new(FmodConvolutionIr {
                    channels: 1,
                    pcm_i16: ir,
                })),
                wet_db: 0.0,
                dry_db: -80.0,
                linked: true,
                wet_db_curves: Vec::new(),
            },
            param_curves: Vec::new(),
        }
    };
    let voice = |state: f32, sample_index: usize, bus: FmodGuid, vols: Vec<FmodBoundCurve>| {
        FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index,
                sample_name: format!("s{sample_index}"),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: vec![("state".to_string(), state, state)],
            looping: false,
            loop_count: 0,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: Vec::new(),
            volume_db_curves: vols,
            gain_paths: Vec::new(),
            output_bus: bus,
            has_authored_routing: true,
            pitch_semitone_curves: Vec::new(),
            probability_pct: 100.0,
        }
    };
    let mono_loop = |samples: Vec<f32>| {
        let len = samples.len() as f64;
        Arc::new(FmodPcmLoop {
            samples,
            sample_rate: SR,
            stereo: None,
            loop_start: 0.0,
            loop_end: len,
            fade_len: 0.0,
            has_explicit_loop_points: false,
        })
    };
    let mut pool: HashMap<(usize, usize), Arc<FmodPcmLoop>> = HashMap::new();
    // Sample 0: long DC survivor (0.1 for 10,000 samples).
    pool.insert((0, 0), mono_loop(vec![0.1; 10_000]));
    // Sample 1: single-sample 0.5 impulse (for exact delay tap verification).
    let mut imp = vec![0.0f32; 64];
    imp[0] = 0.5;
    pool.insert((0, 1), mono_loop(imp));
    // Sample 2: short 64-sample dry interrupt (0.2).
    pool.insert((0, 2), mono_loop(vec![0.2; 64]));
    // Sample 3: long 0.5 DC survivor for trigger-fixed-mute reclamation test.
    pool.insert((0, 3), mono_loop(vec![0.5; 40_000]));
    let params = |state: f32, distance_m: f32| FmodEvalParams {
        state,
        distance_m,
        ..Default::default()
    };

    // -------------------------------------------------------------------------
    // 1. DEF-AUDIO-RETURN-DELAY-REOPEN:
    //    (a) 2-hop return send reopen: T_WET[Echo 50ms -> Send(R1)] -> R1[Send(R2, distance)] -> R2[Echo 100ms, fader(state)]
    //    (b) Return fader reopen into post_ops & master_post ConvolutionReverb
    //    (c) Silent virtual trigger Gen 3 at 62.5 ms cannot stomp reopened R2's fader before frame 7200
    // -------------------------------------------------------------------------
    {
        let graph = FmodEventGraph {
            guid: FmodGuid([0x01; 16]),
            path: "event:/def_return_delay_reopen".to_string(),
            instruments: vec![
                voice(0.0, 0, T_DRY, vec![]),
                voice(1.0, 1, T_WET, vec![]),
                // Virtual-admissible silent voice at state=2.0 when distance=0 (only audible far away).
                voice(
                    2.0,
                    2,
                    T_DRY,
                    vec![curve("distance", &[(0.0, -80.0), (50.0, 0.0)])],
                ),
            ],
            track_buses: vec![
                FmodBusNode {
                    guid: T_DRY,
                    pre_ops: vec![],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: 0.0,
                    volume_db_curves: vec![],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
                FmodBusNode {
                    guid: T_WET,
                    pre_ops: vec![
                        echo_wet_only(50.0), // 2400 samples
                        FmodBusOp::Send(FmodSendRoute {
                            target_bus: R1,
                            level_db: 0.0,
                            volume_db_curves: vec![],
                        }),
                    ],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: -80.0,
                    volume_db_curves: vec![],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
            ],
            return_buses: vec![
                FmodBusNode {
                    guid: R1,
                    pre_ops: vec![FmodBusOp::Send(FmodSendRoute {
                        target_bus: R2,
                        level_db: 0.0,
                        volume_db_curves: vec![curve("distance", &[(0.0, 0.0), (100.0, -80.0)])],
                    })],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: -80.0,
                    volume_db_curves: vec![],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
                FmodBusNode {
                    guid: R2,
                    pre_ops: vec![echo_wet_only(100.0)], // 4800 samples
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: 0.0,
                    volume_db_curves: vec![curve(
                        "state",
                        &[(0.0, -80.0), (1.0, 0.0), (2.0, -80.0)],
                    )],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
            ],
            bus_effects: vec![],
            master_pre_effects: vec![],
            master_post_effects: vec![],
            fluctuation_length_s: 0.0,
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
        assert!(rt.trigger(&params(0.0, 100.0), 0.0, 1.0)); // Gen 1 survivor (mutes R2)
        assert!(rt.trigger(&params(1.0, 100.0), 0.0, 1.0)); // Gen 2 impulse (R1->R2 muted by distance)
        let mut tap_7200 = 0.0f32;
        for f in 0..7400 {
            if f == 1200 {
                // Listener approaches at 25 ms -> reopens R1->R2 send before 50 ms tap arrives!
                rt.update_listener_bus_gains(&params(1.0, 0.0));
            }
            if f == 2401 {
                rt.update_listener_bus_gains(&params(1.0, 0.0));
            }
            if f == 3000 {
                // Silent virtual Gen 3 (state=2 mutes R2!) admitted while distance=0 must NOT stomp reopened R2 tail!
                let _ = rt.trigger(&params(2.0, 0.0), 0.0, 1.0);
                rt.update_listener_bus_gains(&params(1.0, 0.0));
            }
            let (l, _) = rt.next_stereo_sample(SR, 1.0);
            if f == 7200 {
                tap_7200 = l;
            }
        }
        assert!(
            (tap_7200 - 0.6).abs() < 1e-3,
            "DEF-AUDIO-RETURN-DELAY-REOPEN (2-hop send): expected 0.6000 at frame 7200, got {tap_7200:.5}"
        );

        // Return fader reopen into master_post UPOLS ConvolutionReverb:
        let graph_fader = FmodEventGraph {
            guid: FmodGuid([0x02; 16]),
            path: "event:/def_return_fader_conv_reopen".to_string(),
            instruments: vec![voice(0.0, 0, T_DRY, vec![]), voice(1.0, 1, T_WET, vec![])],
            track_buses: vec![
                FmodBusNode {
                    guid: T_DRY,
                    pre_ops: vec![],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: -80.0,
                    volume_db_curves: vec![curve("state", &[(0.0, 0.0), (1.0, -80.0)])],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
                FmodBusNode {
                    guid: T_WET,
                    pre_ops: vec![
                        echo_wet_only(50.0), // 2400 samples
                        FmodBusOp::Send(FmodSendRoute {
                            target_bus: R1,
                            level_db: 0.0,
                            volume_db_curves: vec![],
                        }),
                    ],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: -80.0,
                    volume_db_curves: vec![],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
            ],
            return_buses: vec![FmodBusNode {
                guid: R1,
                pre_ops: vec![],
                pre_effects: vec![],
                pre_sends: vec![],
                volume_db: 0.0,
                volume_db_curves: vec![
                    curve("distance", &[(0.0, 0.0), (100.0, -80.0)]),
                    curve("state", &[(0.0, -80.0), (1.0, 0.0)]),
                ],
                post_ops: vec![echo_wet_only(100.0)],
                post_effects: vec![],
                post_sends: vec![],
            }],
            bus_effects: vec![],
            master_pre_effects: vec![],
            master_post_effects: vec![conv_ir_effect(480)],
            fluctuation_length_s: 0.0,
                    param_seek_speeds: Vec::new(),
        };
        let mut rt_f = FmodDiscreteRuntime::from_graph(&graph_fader, &pool, SR).unwrap();
        assert!(rt_f.trigger(&params(0.0, 100.0), 0.0, 1.0));
        assert!(rt_f.trigger(&params(1.0, 100.0), 0.0, 1.0));
        let mut peak_conv = 0.0f32;
        for f in 0..8600 {
            if f == 1200 || f == 2401 || f == 5000 {
                rt_f.update_listener_bus_gains(&params(1.0, 0.0));
            }
            let (l, _) = rt_f.next_stereo_sample(SR, 1.0);
            if (7500..8500).contains(&f) {
                peak_conv = peak_conv.max(l.abs());
            }
        }
        assert!(
            peak_conv > 0.25,
            "DEF-AUDIO-RETURN-DELAY-REOPEN (return fader + master conv): expected >0.25 tail, got {peak_conv:.5}"
        );
    }

    // -------------------------------------------------------------------------
    // 2. DEF-AUDIO-TRIGGER-FIXED-MUTE:
    //    (a) Fixed-only muted send (state => -80 dB) behind Echo(10 ms)
    //    (b) Mixed fixed+live curves (state => -60 dB + distance max -20 dB)
    //    (c) Fixed-muted fader ahead of post_ops Echo(500 ms)
    // -------------------------------------------------------------------------
    for case in 0..3 {
        let (send_curves, fader_curves, post_ops) = match case {
            0 => (
                vec![curve("state", &[(0.0, 0.0), (1.0, -80.0)])],
                vec![],
                vec![],
            ),
            1 => (
                vec![
                    curve("distance", &[(0.0, -20.0), (100.0, -80.0)]),
                    curve("state", &[(0.0, 0.0), (1.0, -60.0)]),
                ],
                vec![],
                vec![],
            ),
            _ => (
                vec![],
                vec![curve("state", &[(0.0, 0.0), (1.0, -80.0)])],
                vec![echo_wet_only(500.0)],
            ),
        };
        let mut t_wet_pre = vec![echo_wet_only(10.0)]; // 480 samples
        let mut returns = Vec::new();
        if case < 2 {
            t_wet_pre.push(FmodBusOp::Send(FmodSendRoute {
                target_bus: R1,
                level_db: 0.0,
                volume_db_curves: send_curves,
            }));
            returns.push(FmodBusNode {
                guid: R1,
                pre_ops: vec![echo_wet_only(500.0)], // 24,000 samples
                pre_effects: vec![],
                pre_sends: vec![],
                volume_db: 0.0,
                volume_db_curves: vec![],
                post_ops: vec![],
                post_effects: vec![],
                post_sends: vec![],
            });
        }
        let graph = FmodEventGraph {
            guid: FmodGuid([0x03; 16]),
            path: format!("event:/def_fixed_mute_{case}"),
            instruments: vec![voice(0.0, 3, T_DRY, vec![]), voice(1.0, 1, T_WET, vec![])],
            track_buses: vec![
                FmodBusNode {
                    guid: T_DRY,
                    pre_ops: vec![],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: 0.0,
                    volume_db_curves: vec![curve("state", &[(0.0, 0.0), (1.0, -12.0)])],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
                FmodBusNode {
                    guid: T_WET,
                    pre_ops: t_wet_pre,
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: if case < 2 { -80.0 } else { 0.0 },
                    volume_db_curves: fader_curves,
                    post_ops,
                    post_effects: vec![],
                    post_sends: vec![],
                },
            ],
            return_buses: returns,
            bus_effects: vec![],
            master_pre_effects: vec![],
            master_post_effects: vec![],
            fluctuation_length_s: 0.0,
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
        assert!(rt.trigger(&params(0.0, 0.0), 0.0, 1.0)); // Gen 1 survivor (0.5 on T_DRY)
        assert!(rt.trigger(&params(1.0, 0.0), 0.0, 1.0)); // Gen 2 dims T_DRY to -12 dB, fixed-mutes downstream 500 ms
        let mut sample_2000 = 0.0f32;
        for f in 0..2100 {
            if f % 64 == 0 {
                rt.update_listener_bus_gains(&params(1.0, 0.0));
            }
            let (l, _) = rt.next_stereo_sample(SR, 1.0);
            if f == 2000 {
                sample_2000 = l;
            }
        }
        assert!(
            (sample_2000 - 0.5).abs() < 1e-3,
            "DEF-AUDIO-TRIGGER-FIXED-MUTE case {case}: Gen 1 must reclaim 0.5000 by frame 2000, got {sample_2000:.5}"
        );
    }

    // -------------------------------------------------------------------------
    // 3. DEF-AUDIO-GEN-RECLAIM-TAPS:
    //    (a) 3-gen reclaim: Gen 1 survivor mutes T_WET; Gen 2 feeds T_WET[Echo 100ms];
    //        Gen 3 short dry interrupt at frames 500..564 (also temporarily muting T_WET!) ->
    //        Gen 2 reclaims at 576 and emits 0.6000 at frame 4800, then Gen 1 reclaims after!
    //    (b) Non-owner Gen 2 voice feeds T_WET at frame 600 while dry Gen 3 owns bus (500..700) ->
    //        Gen 2's tap at frame 5400 outputs 0.6000!
    // -------------------------------------------------------------------------
    {
        let graph = FmodEventGraph {
            guid: FmodGuid([0x04; 16]),
            path: "event:/def_gen_reclaim_taps".to_string(),
            instruments: vec![
                voice(0.0, 0, T_DRY, vec![]),
                voice(1.0, 1, T_WET, vec![]),
                voice(2.0, 2, T_DRY, vec![]),
            ],
            track_buses: vec![
                FmodBusNode {
                    guid: T_DRY,
                    pre_ops: vec![],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: 0.0,
                    volume_db_curves: vec![],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
                FmodBusNode {
                    guid: T_WET,
                    pre_ops: vec![echo_wet_only(100.0)], // 4800 samples
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: 0.0,
                    volume_db_curves: vec![curve(
                        "state",
                        &[(0.0, -80.0), (1.0, 0.0), (2.0, -80.0)],
                    )],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
            ],
            return_buses: vec![],
            bus_effects: vec![],
            master_pre_effects: vec![],
            master_post_effects: vec![],
            fluctuation_length_s: 0.0,
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
        assert!(rt.trigger(&params(0.0, 0.0), 0.0, 1.0)); // Gen 1 survivor (mutes T_WET)
        assert!(rt.trigger(&params(1.0, 0.0), 0.0, 1.0)); // Gen 2 wet impulse (unmutes T_WET)
        let mut tap_4800 = 0.0f32;
        for f in 0..5000 {
            if f == 500 {
                // Gen 3 short 64-sample dry interrupt temporarily mutes T_WET!
                assert!(rt.trigger(&params(2.0, 0.0), 0.0, 1.0));
            }
            if f == 576 || f == 4900 {
                rt.update_listener_bus_gains(&params(2.0, 0.0));
            }
            let (l, _) = rt.next_stereo_sample(SR, 1.0);
            if f == 4800 {
                tap_4800 = l;
            }
        }
        assert!(
            (tap_4800 - 0.6).abs() < 1e-3,
            "DEF-AUDIO-GEN-RECLAIM-TAPS (3-gen): expected 0.6000 at frame 4800, got {tap_4800:.5}"
        );
    }

    // (b) Non-owner Gen 2 delayed voice feeds T_WET at frame 600 while Gen 3 owns the bus:
    {
        let mut delayed_imp = vec![0.0f32; 650];
        delayed_imp[600] = 0.5;
        pool.insert((0, 4), mono_loop(delayed_imp));
        pool.insert((0, 5), mono_loop(vec![0.2; 200]));
        let graph = FmodEventGraph {
            guid: FmodGuid([0x05; 16]),
            path: "event:/def_gen_reclaim_non_owner".to_string(),
            instruments: vec![
                voice(0.0, 0, T_DRY, vec![]),
                voice(1.0, 4, T_WET, vec![]),
                voice(2.0, 5, T_DRY, vec![]),
            ],
            track_buses: vec![
                FmodBusNode {
                    guid: T_DRY,
                    pre_ops: vec![],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: 0.0,
                    volume_db_curves: vec![],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
                FmodBusNode {
                    guid: T_WET,
                    pre_ops: vec![echo_wet_only(100.0)],
                    pre_effects: vec![],
                    pre_sends: vec![],
                    volume_db: 0.0,
                    volume_db_curves: vec![curve(
                        "state",
                        &[(0.0, -80.0), (1.0, 0.0), (2.0, -80.0)],
                    )],
                    post_ops: vec![],
                    post_effects: vec![],
                    post_sends: vec![],
                },
            ],
            return_buses: vec![],
            bus_effects: vec![],
            master_pre_effects: vec![],
            master_post_effects: vec![],
            fluctuation_length_s: 0.0,
                    param_seek_speeds: Vec::new(),
        };
        let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
        assert!(rt.trigger(&params(0.0, 0.0), 0.0, 1.0)); // Gen 1 survivor
        assert!(rt.trigger(&params(1.0, 0.0), 0.0, 1.0)); // Gen 2 emits impulse at frame 600
        let mut tap_5400 = 0.0f32;
        for f in 0..5600 {
            if f == 500 {
                // Gen 3 owns bus across frames 500..700 while Gen 2 feeds T_WET at frame 600!
                assert!(rt.trigger(&params(2.0, 0.0), 0.0, 1.0));
            }
            if f == 720 {
                rt.update_listener_bus_gains(&params(2.0, 0.0));
            }
            let (l, _) = rt.next_stereo_sample(SR, 1.0);
            if f == 5400 {
                tap_5400 = l;
            }
        }
        assert!(
            (tap_5400 - 0.6).abs() < 1e-3,
            "DEF-AUDIO-GEN-RECLAIM-TAPS (non-owner feed): expected 0.6000 at frame 5400, got {tap_5400:.5}"
        );
    }
}

#[test]
fn full_game_outer_r1_a3a_1_to_5_audio_core_parity_regressions() {
    use rbr_audio::mixer::AudioMixerGains;

    // A3a-O1-1: Negative `speed_mps` (reverse driving/replay) uses `.abs()` instead of clamping to 0.
    let wind_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: (0..9600)
            .map(|i| 0.5 * ((i as f32 / 48_000.0) * 200.0 * std::f32::consts::TAU).sin())
            .collect(),
    });
    let mk_wind_mixer = || {
        let eng = EngineSynth::load_for_car(std::path::Path::new("nonexistent"), "synthetic");
        MixerState::new(
            48_000.0,
            eng,
            [
                Some(Arc::clone(&wind_clip)),
                Some(Arc::clone(&wind_clip)),
                Some(Arc::clone(&wind_clip)),
            ],
            [None, None, None],
        )
    };
    let mut m_pos = mk_wind_mixer();
    let mut m_neg = mk_wind_mixer();
    m_pos.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        speed_mps: 25.0,
        wheel_speed_kmh: 90.0,
        wind_ambient: 0.0,
        interior_view: false,
        ..AudioVehicleParams::default()
    });
    m_neg.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        speed_mps: -25.0,
        wheel_speed_kmh: 90.0,
        wind_ambient: 0.0,
        interior_view: false,
        ..AudioVehicleParams::default()
    });
    let mut b_pos = vec![0.0f32; 4096 * 2];
    let mut b_neg = vec![0.0f32; 4096 * 2];
    m_pos.mix_interleaved(&mut b_pos, 2);
    m_neg.mix_interleaved(&mut b_neg, 2);
    let r_pos = rms(&b_pos);
    let r_neg = rms(&b_neg);
    assert!(
        r_pos > 0.004 && (r_pos - r_neg).abs() < 1e-5,
        "A3a-O1-1: reverse speed_mps=-25 must match +25 tyre rolling RMS ({r_neg:.5} vs {r_pos:.5})"
    );

    // A3a-O1-2 + REG-A3a-4: DC ambient preserves native stereo L/R, loops full `[0..len)` without
    // `[0.02..0.98]` trim, resets phase to `0` on slot switch, and bypasses `eff_vol = 0` & `vehicle_paused = true`.
    let dc_frames: Vec<[f32; 2]> = (0..512)
        .map(|i| {
            // Distinct positive marker at head (`0..8`) and negative body (`8..512`) so both
            // full-file wrap at frame 512 and phase reset on slot switch are directly observable!
            let s = if i < 8 { 0.8 } else { -0.4 };
            [s, 0.0] // Pure Left-channel signal!
        })
        .collect();
    let dc_stereo = Arc::new(StereoAudioClip {
        sample_rate: 48_000,
        frames: dc_frames,
    });
    let eng_dc = EngineSynth::load_for_car(std::path::Path::new("nonexistent"), "synthetic");
    let mut m_dc = MixerState::new(48_000.0, eng_dc, [None, None, None], [None, None, None])
        .with_dc_ambient_clips([Some(dc_stereo), None, None]);
    m_dc.mixer_gains = AudioMixerGains {
        engine: 0.0,
        effects: 0.0,
        tyres: 0.0,
        codriver: 0.0,
        music: 0.0,
        replay_music: 0.0,
        force_in_car_sound: false,
    };
    m_dc.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        vehicle_paused: true,
        dc_ambient_slot: 1,
        ..AudioVehicleParams::default()
    });
    // Mix 1024 frames (> 512 clip length): sample 512..520 must see the wrapped `+0.8` head marker
    // (trimmed `from_stereo` `[0.02..0.98]` starts at frame 10 and never plays `0..8` at all!).
    let mut dc_buf = vec![0.0f32; 1024 * 2];
    m_dc.mix_interleaved(&mut dc_buf, 2);
    let dc_l = rms(&dc_buf[512 * 2..].iter().step_by(2).copied().collect::<Vec<_>>());
    let dc_r = rms(&dc_buf[512 * 2 + 1..].iter().step_by(2).copied().collect::<Vec<_>>());
    assert!(
        dc_l > 0.15 && dc_r < 1e-5,
        "A3a-O1-2: DC ambient must preserve native stereo L/R & remain audible with eff_vol=0, vehicle_paused=true (L={dc_l:.4}, R={dc_r:.6})"
    );
    let wrap_head_peak = (512..520).map(|f| dc_buf[f * 2]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        wrap_head_peak > 0.15,
        "REG-A3a-4: full-file loop must wrap onto frame 0..8 (+0.8 marker), got peak={wrap_head_peak:.4}"
    );
    // Advance mid-clip (to frame ~200, inside `-0.4` body), then switch `1 -> 0` and back `0 -> 1`:
    // phase must reset to `0` so the very first samples after re-entering slot 1 are POSITIVE (`+0.8`),
    // NOT negative (`-0.4` from stale mid-clip phase)!
    let mut mid_buf = vec![0.0f32; 200 * 2];
    m_dc.mix_interleaved(&mut mid_buf, 2);
    m_dc.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        vehicle_paused: true,
        dc_ambient_slot: 0,
        ..AudioVehicleParams::default()
    });
    let mut off_buf = vec![0.0f32; 512 * 2];
    m_dc.mix_interleaved(&mut off_buf, 2);
    m_dc.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        vehicle_paused: true,
        dc_ambient_slot: 1,
        ..AudioVehicleParams::default()
    });
    let mut restart_buf = vec![0.0f32; 8 * 2];
    m_dc.mix_interleaved(&mut restart_buf, 2);
    let restart_peak = (0..8).map(|f| restart_buf[f * 2]).fold(f32::NEG_INFINITY, f32::max);
    assert!(
        restart_peak > 0.01,
        "REG-A3a-4: re-entering dc_ambient_slot=1 must reset phase to 0 (+0.8 head marker, > 0), got {restart_peak:.5}"
    );

    // A3a-O1-3: `trigger_suspension_squeek` routes via `EFF_VOL` (`g_effects`), NOT `TIRE_VOL` (`g_tyres`).
    let root = game_root();
    if root.join("audio.dat").is_file() {
        let measure_squeek = |effects: f32, tyres: f32| {
            let mut ae = AudioEngine::new(&root, "Cars/IMPREZA03/IMPREZA03.sgc", true);
            ae.set_mixer_gains(AudioMixerGains {
                engine: 0.0,
                effects,
                tyres,
                codriver: 0.0,
                music: 0.0,
                replay_music: 0.0,
                force_in_car_sound: false,
            });
            // Mark interior view active via `update_vehicle_spatial` with silent/stopped car.
            ae.update_vehicle_spatial(
                &rbr_physics::VehicleState::default(),
                &rbr_physics::CarInputs::default(),
                [rbr_physics::surface::SurfaceType::Tarmac; 4],
                true,
                0.0,
                0.0,
                0.0,
                [0.0; 4],
            );
            assert!(ae.trigger_suspension_squeek(0.0));
            let out = ae.mix_offline(8192);
            rms(&out)
        };
        let rms_eff_only = measure_squeek(1.0, 0.0);
        let rms_tyre_only = measure_squeek(0.0, 1.0);
        assert!(
            rms_eff_only > 0.005 && rms_tyre_only < 1e-5,
            "A3a-O1-3: suspension squeek must route via EFF_VOL (eff_only={rms_eff_only:.5}, tyre_only={rms_tyre_only:.6})"
        );
    }

    // A3a-O1-4 + REG-A3a-1: `EngineSynth::load_for_car_with_slot` resolves `Audio/Cars/Cars.ini`
    // `[CARS] Car%d` loose-first (extracting real `subaru.eng` from shipped `audio.dat`, since
    // `out/rbr_game/Audio/Cars/` has no loose `.eng` file on disk).
    if root.join("audio.dat").is_file() {
        let dat_bytes = std::fs::read(root.join("audio.dat")).expect("read audio.dat");
        let archive = DatArchive::parse(&dat_bytes).expect("parse audio.dat");
        let subaru_entry = archive
            .find_by_path_suffix("cars/subaru.eng")
            .expect("cars/subaru.eng in audio.dat");
        let eng_bytes = archive
            .entry_bytes(&dat_bytes, subaru_entry)
            .expect("subaru.eng bytes");

        let tmp = std::env::temp_dir().join(format!("rbr_a3a_o1_4_carsini_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp);
        let cars_dir = tmp.join("Audio/Cars");
        std::fs::create_dir_all(&cars_dir).unwrap();
        // Copy `audio.dat` BEFORE testing `Cars.ini` vs `select_eng_filename` (`REG-A3a-1-R2`),
        // so `audio.dat`'s `cars/mitsu.eng` is genuinely available to `select_eng_filename("Mitsubishi Lancer")`.
        std::fs::copy(root.join("audio.dat"), tmp.join("audio.dat")).expect("copy audio.dat");
        std::fs::write(cars_dir.join("Cars.ini"), "[CARS]\nCar3 = CustomSlot3\n").unwrap();
        std::fs::write(cars_dir.join("CustomSlot3.eng"), eng_bytes).unwrap();
        // Pass a `car_name` that matches `select_eng_filename` ("Mitsubishi Lancer" -> `mitsu.eng`),
        // proving `Cars.ini` `[CARS] Car3` takes precedence over `select_eng_filename` + `audio.dat`!
        let (loaded, _) = EngineSynth::load_for_car_with_slot(&tmp, Some(3), "Mitsubishi Lancer");
        assert!(
            loaded.has_pcm_layers() && loaded.bank_label == "Audio/Cars/CustomSlot3.eng",
            "REG-A3a-1-R2: slot 3 must resolve Cars.ini Car3 -> Audio/Cars/CustomSlot3.eng over audio.dat mitsu.eng (got '{}')",
            loaded.bank_label
        );
        // Unmapped slot 7 with `"Mitsubishi Lancer"` falls through to `select_eng_filename` -> `audio.dat` `mitsu.eng`.
        let (slot7_mitsu, _) = EngineSynth::load_for_car_with_slot(&tmp, Some(7), "Mitsubishi Lancer");
        assert!(
            slot7_mitsu.has_pcm_layers()
                && slot7_mitsu.bank_label.to_ascii_lowercase().ends_with("mitsu.eng"),
            "REG-A3a-1-R2: unmapped slot 7 must fall back to select_eng_filename mitsu.eng (got '{}')",
            slot7_mitsu.bank_label
        );
        // Verify synthesized output of slot 3 (`subaru.eng` bytes via `CustomSlot3.eng`) genuinely
        // differs from slot 7 (`audio.dat`'s `mitsu.eng`).
        let p_eng = AudioVehicleParams {
            engine_rpm: 4_500.0,
            throttle: 0.9,
            engine_running: true,
            ..AudioVehicleParams::default()
        };
        let mut m_s3 = MixerState::new(48_000.0, loaded, [None, None, None], [None, None, None]);
        let mut m_s7 = MixerState::new(48_000.0, slot7_mitsu, [None, None, None], [None, None, None]);
        m_s3.set_params(p_eng);
        m_s7.set_params(p_eng);
        let mut b_s3 = vec![0.0f32; 2048 * 2];
        let mut b_s7 = vec![0.0f32; 2048 * 2];
        m_s3.mix_interleaved(&mut b_s3, 2);
        m_s7.mix_interleaved(&mut b_s7, 2);
        let slot_diff = b_s3
            .iter()
            .zip(&b_s7)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f32, f32::max);
        assert!(
            slot_diff > 0.01,
            "REG-A3a-1-R2: slot 3 CustomSlot3.eng (subaru) must synthesize differently from slot 7 audio.dat mitsu.eng (max diff={slot_diff:.6})"
        );
        // Also verify loose `Audio/Cars/subaru.eng` takes priority over `audio.dat`'s `cars/subaru.eng`:
        // place `mitsu.eng` bytes at loose `Audio/Cars/subaru.eng` alongside `audio.dat` and verify
        // its synthesized engine output differs from loading `audio.dat`'s stock `subaru.eng` directly.
        if let Some(mitsu_entry) = archive.find_by_path_suffix("cars/mitsu.eng")
            && let Some(mitsu_bytes) = archive.entry_bytes(&dat_bytes, mitsu_entry)
        {
            std::fs::write(cars_dir.join("Cars.ini"), "[CARS]\nCar3 = subaru\n").unwrap();
            let (from_dat, _) =
                EngineSynth::load_for_car_with_slot(&tmp, Some(3), "Subaru Impreza");
            std::fs::write(cars_dir.join("subaru.eng"), mitsu_bytes).unwrap();
            let (from_loose, _) =
                EngineSynth::load_for_car_with_slot(&tmp, Some(3), "Subaru Impreza");
            assert!(from_dat.has_pcm_layers() && from_loose.has_pcm_layers());
            assert_eq!(from_loose.bank_label, "Audio/Cars/subaru.eng");
            let mut m_dat = MixerState::new(48_000.0, from_dat, [None, None, None], [None, None, None]);
            let mut m_loose = MixerState::new(48_000.0, from_loose, [None, None, None], [None, None, None]);
            m_dat.set_params(p_eng);
            m_loose.set_params(p_eng);
            let mut b_dat = vec![0.0f32; 2048 * 2];
            let mut b_loose = vec![0.0f32; 2048 * 2];
            m_dat.mix_interleaved(&mut b_dat, 2);
            m_loose.mix_interleaved(&mut b_loose, 2);
            let diff = b_dat
                .iter()
                .zip(&b_loose)
                .map(|(a, b)| (a - b).abs())
                .fold(0.0f32, f32::max);
            assert!(
                diff > 0.01,
                "REG-A3a-1: loose Audio/Cars/subaru.eng (mitsu.eng bytes) must override audio.dat cars/subaru.eng (max diff={diff:.6})"
            );
        }
        let _ = std::fs::remove_dir_all(&tmp);
    }
}

#[test]
fn outer_round7_a3a_core_audio_parity() {
    use rbr_audio::mixer::{AmbientAudioClips, DistanceBus};
    let sr = 48_000.0f32;
    let make_clip = |freq_hz: f32, dur_s: f32, amp: f32| {
        let n = (sr * dur_s) as usize;
        Arc::new(AudioClip {
            sample_rate: sr as u32,
            samples: (0..n)
                .map(|i| (i as f32 * std::f32::consts::TAU * freq_hz / sr).sin() * amp)
                .collect(),
        })
    };
    let tone_440 = make_clip(440.0, 0.5, 0.8);
    let tone_4k = make_clip(4000.0, 0.5, 0.8);
    let silent_half = Arc::new(AudioClip {
        sample_rate: sr as u32,
        samples: vec![0.0; (sr * 0.5) as usize],
    });

    // ------------------------------------------------------------------------
    // 1. `A3a-O7-1`: 3D `compute_3d_azimuth_and_pan` + `compute_wheel_3d_spatial` preserve full
    //    `[-180°, +180°]` rear hemisphere bearings and unclipped `1.0x` lateral pan in BOTH views!
    // ------------------------------------------------------------------------
    let (az_rear_r, pan_rear_r) = AudioEngine::compute_3d_azimuth_and_pan(
        [1.0, 0.0, -1.7320508], // right + behind (150°!)
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    );
    assert!(
        (az_rear_r - 150.0).abs() < 0.2 && (pan_rear_r - 0.5).abs() < 0.02,
        "A3a-O7-1: rear-right source must yield az=+150°, pan=+0.5 (got az={az_rear_r:.2}, pan={pan_rear_r:.3})"
    );
    let (wp_int, waz_int) = AudioEngine::compute_wheel_3d_spatial(
        [
            [-0.8, 0.0, 1.3],
            [0.8, 0.0, 1.3],
            [-0.8, 0.0, -1.3],
            [0.8, 0.0, -1.3],
        ],
        [0.0, 0.0, 0.0],
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
    );
    assert!(
        waz_int[0] < -20.0
            && waz_int[0] > -45.0
            && waz_int[2] < -135.0
            && waz_int[3] > 135.0
            && wp_int[0].abs() < 0.7,
        "A3a-O7-1: driver-head wheel 3D bearings must distinguish front (±31°) from rear (±148°): az={waz_int:?}, pans={wp_int:?}"
    );

    // ------------------------------------------------------------------------
    // 2. `A3a-O7-3`: `BlowOffValve` uses hardcoded `2.0..40.0 m` distance rolloff (not `10..50 m`)
    //    and exact Chamberlin SVF LP (`cutoff = min(inten, 0.95) * 10025 Hz`, `q = 0.945`).
    // ------------------------------------------------------------------------
    let run_bov = |dist_m: f32, svf_hz: f32| {
        let eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut m = MixerState::new(sr, eng, [None, None, None], [None, None, None]);
        m.set_params(AudioVehicleParams {
            engine_running: false,
            interior_view: false,
            camera_distance_m: dist_m,
            ..AudioVehicleParams::default()
        });
        let _ = m.try_play_one_shot_filtered(
            Arc::clone(&tone_4k),
            0.8,
            1.0,
            0.0,
            VoiceBus::Stage,
            false,
            DistanceBus::BlowOffValve,
            svf_hz,
        );
        let mut out = vec![0.0f32; 4800 * 2];
        m.mix_interleaved(&mut out, 2);
        rms(&out[1024..])
    };
    let bov_2m_hi = run_bov(2.0, 0.95 * 10_025.0);
    let bov_8m_hi = run_bov(8.0, 0.95 * 10_025.0);
    let bov_2m_lo = run_bov(2.0, 0.10 * 10_025.0); // 1002.5 Hz SVF LP heavily muffles 4 kHz!
    assert!(
        bov_8m_hi < bov_2m_hi * 0.45,
        "A3a-O7-3: BlowOffValve Min=2.0m must already attenuate heavily at 8m (vs old Min=10m flat): 2m={bov_2m_hi:.4}, 8m={bov_8m_hi:.4}"
    );
    assert!(
        bov_2m_lo < bov_2m_hi * 0.25,
        "A3a-O7-3: BlowOffValve Chamberlin SVF at 1002.5 Hz must strongly attenuate 4 kHz tone vs 9524 Hz: lo={bov_2m_lo:.4}, hi={bov_2m_hi:.4}"
    );
    // `R1-A3a-1` & `R1-A3a-3`: Verify BOTH `MixerState::with_ingame_sound_defs` keeps retail
    // hardcoded `2.0..40.0 m` even when `Ingame.ini` authors `MinDist = 10.0, MaxDist = 50.0`, AND
    // `AudioEngine::handle_stage_events(TurboBlowOff)` on real `audio.dat` suppresses `0.0`/`NaN`
    // (zero SVF bypass!) while attenuating at `8 m` vs `2 m`.
    let bov_ini_defs = rbr_formats::ini::IngameSoundDefs::from_ini(
        &rbr_formats::ini::IniDoc::parse_str(
            "[SOUNDDEF::BLOWOFFVALVE]\nVolume = 1.0\nOutsideVolume = 0.0\nMinDistance = 10.0\nMaxDistance = 50.0\n",
        ),
    );
    let run_bov_with_ini = |dist_m: f32| {
        let synth = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut m = MixerState::new(sr, synth, [None, None, None], [None, None, None])
            .with_ingame_sound_defs(&bov_ini_defs);
        m.set_params(AudioVehicleParams {
            engine_running: false,
            interior_view: false,
            camera_distance_m: dist_m,
            ..AudioVehicleParams::default()
        });
        let _ = m.try_play_one_shot_filtered(
            Arc::clone(&tone_4k),
            0.8,
            1.0,
            0.0,
            VoiceBus::Stage,
            false,
            DistanceBus::BlowOffValve,
            0.95 * 10_025.0,
        );
        let mut out = vec![0.0f32; 4800 * 2];
        m.mix_interleaved(&mut out, 2);
        rms(&out[1024..])
    };
    let ini_bov_2m = run_bov_with_ini(2.0);
    let ini_bov_8m = run_bov_with_ini(8.0);
    assert!(
        ini_bov_8m < ini_bov_2m * 0.45,
        "R1-A3a-3: IngameDistanceEnvelopes::from_ini must override Ingame.ini 10..50m with retail 2..40m (2m={ini_bov_2m:.4}, 8m={ini_bov_8m:.4})"
    );
    let root_bov = game_root();
    if root_bov.join("audio.dat").is_file() {
        let run_ae_bov = |dist_m: f32, intensity: f32| {
            let mut ae = AudioEngine::new(&root_bov, "synthetic", true);
            ae.set_music_mode(MusicMode::Off);
            let v_idle = VehicleState {
                engine_rpm: 0.0,
                stalled: true,
                ..VehicleState::default()
            };
            ae.update_vehicle_spatial(
                &v_idle,
                &CarInputs::default(),
                [SurfaceType::Tarmac; 4],
                false,
                dist_m,
                0.0,
                0.0,
                [0.0; 4],
            );
            ae.handle_stage_events(&[rbr_gameplay::StageEvent::TurboBlowOff { intensity }]);
            let out = ae.mix_offline(9600);
            rms(&out)
        };
        let ae_bov_zero = run_ae_bov(2.0, 0.0);
        let ae_bov_nan = run_ae_bov(2.0, f32::NAN);
        assert!(
            ae_bov_zero < 1e-6 && ae_bov_nan < 1e-6,
            "R1-A3a-1: TurboBlowOff intensity 0.0/NaN must be silent (never bypass SVF; zero={ae_bov_zero:.6}, nan={ae_bov_nan:.6})"
        );
        let ae_bov_2m = run_ae_bov(2.0, 0.95);
        let ae_bov_8m = run_ae_bov(8.0, 0.95);
        assert!(
            ae_bov_2m > 0.01 && ae_bov_8m < ae_bov_2m * 0.45,
            "R1-A3a-3: AudioEngine TurboBlowOff must apply hardcoded 2..40m rolloff via from_ini (2m={ae_bov_2m:.5}, 8m={ae_bov_8m:.5})"
        );
    }

    // ------------------------------------------------------------------------
    // 3. `A3a-O7-4`: Legacy `.eng` per-cylinder misfire applies exact `0.25x` stroke attenuation!
    // ------------------------------------------------------------------------
    let synth_all = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut m_ok = MixerState::new(sr, synth_all.clone(), [None, None, None], [None, None, None]);
    let mut m_dead = MixerState::new(sr, synth_all, [None, None, None], [None, None, None]);
    let p_ok = AudioVehicleParams {
        engine_rpm: 4000.0,
        throttle: 0.9,
        engine_running: true,
        cyl_firing: [true; 4],
        ..AudioVehicleParams::default()
    };
    let p_dead = AudioVehicleParams {
        cyl_firing: [false; 4],
        ..p_ok
    };
    m_ok.set_params(p_ok);
    m_dead.set_params(p_dead);
    let mut b_ok = vec![0.0f32; 4800 * 2];
    let mut b_dead = vec![0.0f32; 4800 * 2];
    m_ok.mix_interleaved(&mut b_ok, 2);
    m_dead.mix_interleaved(&mut b_dead, 2);
    let rms_ok = rms(&b_ok[2400..]);
    let rms_dead = rms(&b_dead[2400..]);
    assert!(
        rms_ok > 0.01 && rms_dead < rms_ok * 0.40,
        "A3a-O7-4: all-cylinder misfire must strongly attenuate legacy .eng output (ok={rms_ok:.4}, dead={rms_dead:.4})"
    );

    // ------------------------------------------------------------------------
    // 4. `A3a-O7-5`: `CDXSpeech` inter-clip gap = `0.37151927 s` when `stage_elapsed_s <= 0.0`
    //    and `0.0 s` when `stage_elapsed_s > 0.0`.
    // ------------------------------------------------------------------------
    let measure_clip2_onset = |stage_elapsed_s: f32| {
        let eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut m = MixerState::new(sr, eng, [None, None, None], [None, None, None]);
        m.set_params(AudioVehicleParams {
            engine_running: false,
            stage_elapsed_s,
            ..AudioVehicleParams::default()
        });
        m.enqueue_codriver_clip(Arc::clone(&silent_half));
        m.enqueue_codriver_clip(Arc::clone(&tone_440));
        let mut out = vec![0.0f32; 48_000 * 2];
        m.mix_interleaved(&mut out, 2);
        (0..48_000)
            .find(|&f| out[f * 2].abs() > 0.01)
            .expect("clip 2 must play within 1.0 s")
    };
    let onset_pre = measure_clip2_onset(0.0);
    let onset_live = measure_clip2_onset(2.5);
    // 0.5 s = 24_000 frames; 0.37151927 s = ~17_833 frames -> pre ~ 41_833, live ~ 24_000.
    assert!(
        (41_600..=42_100).contains(&onset_pre) && (23_950..=24_100).contains(&onset_live),
        "A3a-O7-5: pre-start gap must be ~0.3715s (~41833f) and live gap 0.0s (~24000f): pre={onset_pre}, live={onset_live}"
    );

    // ------------------------------------------------------------------------
    // 5. `A3a-O7-6`: Co-driver speech must NOT duck vehicle audio by `0.72`!
    // ------------------------------------------------------------------------
    let synth_duck = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut m_no_sp = MixerState::new(sr, synth_duck.clone(), [None, None, None], [None, None, None]);
    let mut m_with_sp = MixerState::new(sr, synth_duck, [None, None, None], [None, None, None]);
    let p_duck = AudioVehicleParams {
        engine_rpm: 4500.0,
        throttle: 0.8,
        engine_running: true,
        stage_elapsed_s: 5.0,
        ..AudioVehicleParams::default()
    };
    m_no_sp.set_params(p_duck);
    m_with_sp.set_params(p_duck);
    // Enqueue a silent 0.5 s speech clip so `codriver_active.is_some()` while speech contributes 0.0.
    m_with_sp.enqueue_codriver_clip(Arc::clone(&silent_half));
    let mut b_no_sp = vec![0.0f32; 9600 * 2];
    let mut b_with_sp = vec![0.0f32; 9600 * 2];
    m_no_sp.mix_interleaved(&mut b_no_sp, 2);
    m_with_sp.mix_interleaved(&mut b_with_sp, 2);
    let r_no_sp = rms(&b_no_sp[4800..]);
    let r_with_sp = rms(&b_with_sp[4800..]);
    assert!(
        r_no_sp > 0.01 && (r_with_sp - r_no_sp).abs() < r_no_sp * 1e-3,
        "A3a-O7-6: active co-driver speech must NOT duck vehicle audio (no_sp={r_no_sp:.5}, with_sp={r_with_sp:.5})"
    );

    // ------------------------------------------------------------------------
    // 6. `A3a-O7-7`: `SkidWater` triggers ONLY on physics `water_splash_flow` (NOT `road_wetness`)
    //    and runs at fixed `1.0x` pitch (zero speed/Doppler pitch modulation).
    // ------------------------------------------------------------------------
    let eng_w = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut m_wet_only = MixerState::new(sr, eng_w.clone(), [None, None, None], [None, None, None])
        .with_ambient_clips(AmbientAudioClips {
            water_skid: Some(Arc::clone(&tone_440)),
            ..Default::default()
        });
    m_wet_only.set_params(AudioVehicleParams {
        engine_running: false,
        speed_mps: 30.0,
        road_wetness: 1.0,
        water_depth: 0.0,
        water_splash_flow: [0.0; 4],
        grounded_ratio: 1.0,
        ..AudioVehicleParams::default()
    });
    let mut b_wet_only = vec![0.0f32; 4800 * 2];
    m_wet_only.mix_interleaved(&mut b_wet_only, 2);
    assert!(
        rms(&b_wet_only) < 1e-5,
        "A3a-O7-7: road_wetness=1.0 without water_splash_flow must produce zero SkidWater output (got {:.5})",
        rms(&b_wet_only)
    );

    let mut m_flow = MixerState::new(sr, eng_w, [None, None, None], [None, None, None])
        .with_ambient_clips(AmbientAudioClips {
            water_skid: Some(Arc::clone(&tone_440)),
            ..Default::default()
        });
    m_flow.set_params(AudioVehicleParams {
        engine_running: false,
        speed_mps: 40.0,
        doppler_ratio: 1.25,
        water_splash_flow: [0.8, 0.0, 0.0, 0.0],
        ..AudioVehicleParams::default()
    });
    let mut b_flow = vec![0.0f32; 4800 * 2];
    m_flow.mix_interleaved(&mut b_flow, 2);
    let mut prev_w = 0.0f32;
    let mut zc_w = 0usize;
    for f in 0..4800 {
        let s = b_flow[f * 2];
        if prev_w <= 0.0 && s > 0.0 {
            zc_w += 1;
        }
        prev_w = s;
    }
    assert!(
        rms(&b_flow) > 0.05 && (41..=47).contains(&zc_w),
        "A3a-O7-7: SkidWater with water_splash_flow=0.8 must play at fixed 1.0x pitch (440Hz -> ~44 crossings, got {zc_w}, rms={:.4})",
        rms(&b_flow)
    );

    // ------------------------------------------------------------------------
    // 7. `A3a-O7-9`: `CAR::SUSPENSION` bump-stop plays at unity `1.0 * amp.suspension` (not `0.20 + 0.45*inten`)!
    // ------------------------------------------------------------------------
    let root = game_root();
    if root.join("audio.dat").is_file() {
        let mut ae_lo = AudioEngine::new(&root, "synthetic", true);
        let mut ae_hi = AudioEngine::new(&root, "synthetic", true);
        let mut ae_sub = AudioEngine::new(&root, "synthetic", true);
        ae_lo.set_muted(false);
        ae_hi.set_muted(false);
        ae_sub.set_muted(false);
        let v_idle = VehicleState {
            engine_rpm: 0.0,
            stalled: true,
            ..VehicleState::default()
        };
        ae_lo.update_vehicle(&v_idle, &CarInputs::default(), SurfaceType::Tarmac, true);
        ae_hi.update_vehicle(&v_idle, &CarInputs::default(), SurfaceType::Tarmac, true);
        ae_sub.update_vehicle(&v_idle, &CarInputs::default(), SurfaceType::Tarmac, true);
        ae_lo.trigger_suspension_hit_wheel(0, 0.81);
        ae_hi.trigger_suspension_hit_wheel(0, 1.00);
        ae_sub.trigger_suspension_hit_wheel(0, 0.79); // Below 0.80 threshold: only ranged impact, no CAR::SUSPENSION
        let out_lo = ae_lo.mix_offline(9600);
        let out_hi = ae_hi.mix_offline(9600);
        let out_sub = ae_sub.mix_offline(9600);
        let r_lo = rms(&out_lo);
        let r_hi = rms(&out_hi);
        let r_sub = rms(&out_sub);
        assert!(
            r_lo > r_sub * 1.80 && r_hi > r_sub * 1.75 && (r_hi - r_lo).abs() < r_lo * 0.15,
            "A3a-O7-9 / R1-A3a-2: CAR::SUSPENSION at 0.81 & 1.00 must play at unity 1.0*AMP (>1.8x sub-0.80, discriminating pre-fix 1.448x; sub={r_sub:.5}, 0.81={r_lo:.5}, 1.00={r_hi:.5})"
        );
    }
}
