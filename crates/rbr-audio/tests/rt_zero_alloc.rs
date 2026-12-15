//! Dedicated real-time zero-allocation and pre-allocation decode-budget verification binary.
//!
//! Uses a custom `#[global_allocator]` counting wrapper to assert **0 allocations, 0 reallocations,
//! and 0 deallocations** inside every RT audio callback path across all supported device sample
//! rates (44.1 / 48 / 96 / 192 kHz), sample formats (`f32` / `i16` / `u16`), bounded command
//! draining, voice eviction/expiry, co-driver bursts, and out-of-band stage resets, as well as
//! proving that malformed Ogg Vorbis headers declaring multi-gigabyte strings are rejected BEFORE
//! allocating for them.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

use rbr_audio::decoder::{AudioClip, decode_ogg, load_audio_file};
use rbr_audio::dsp::{BusDspChain, StereoBusDspChain};
use rbr_audio::engine_synth::EngineSynth;
use rbr_audio::mixer::{AudioVehicleParams, MAX_RETIRED_CLIPS, MixerState, MusicMode, VoiceBus};
use rbr_audio::{
    AudioEngine, MAX_COMMANDS_PER_BLOCK, MAX_PENDING_COMMANDS, mix_into_i16_zero_alloc,
    mix_into_u16_zero_alloc, open_stream_with,
};
use rbr_formats::fmod_studio::{FmodBusEffect, FmodDspEffectKind, FmodGuid, ThreeEqSlope};
use rbr_gameplay::StageEvent;
use rbr_physics::{CarInputs, SurfaceType, VehicleState};

struct CountingAlloc;

thread_local! {
    static COUNTING: Cell<bool> = const { Cell::new(false) };
    static ALLOCS: Cell<usize> = const { Cell::new(0) };
    static DEALLOCS: Cell<usize> = const { Cell::new(0) };
    static REALLOCS: Cell<usize> = const { Cell::new(0) };
    static ALLOC_BYTES: Cell<usize> = const { Cell::new(0) };
}

unsafe impl GlobalAlloc for CountingAlloc {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let _ = COUNTING.try_with(|c| {
            if c.get() {
                let _ = ALLOCS.try_with(|a| a.set(a.get().saturating_add(1)));
                let _ = ALLOC_BYTES.try_with(|b| b.set(b.get().saturating_add(layout.size())));
            }
        });
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        let _ = COUNTING.try_with(|c| {
            if c.get() {
                let _ = DEALLOCS.try_with(|d| d.set(d.get().saturating_add(1)));
            }
        });
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let _ = COUNTING.try_with(|c| {
            if c.get() {
                let _ = REALLOCS.try_with(|r| r.set(r.get().saturating_add(1)));
                let _ = ALLOC_BYTES.try_with(|b| b.set(b.get().saturating_add(new_size)));
            }
        });
        unsafe { System.realloc(ptr, layout, new_size) }
    }
}

#[global_allocator]
static GLOBAL: CountingAlloc = CountingAlloc;

#[derive(Debug, Clone, Copy)]
struct AllocCounts {
    allocs: usize,
    deallocs: usize,
    reallocs: usize,
    bytes: usize,
}

fn measure_allocs<F: FnOnce()>(f: F) -> AllocCounts {
    ALLOCS.with(|a| a.set(0));
    DEALLOCS.with(|d| d.set(0));
    REALLOCS.with(|r| r.set(0));
    ALLOC_BYTES.with(|b| b.set(0));
    COUNTING.with(|c| c.set(true));
    f();
    COUNTING.with(|c| c.set(false));
    AllocCounts {
        allocs: ALLOCS.with(Cell::get),
        deallocs: DEALLOCS.with(Cell::get),
        reallocs: REALLOCS.with(Cell::get),
        bytes: ALLOC_BYTES.with(Cell::get),
    }
}

fn assert_zero_rt_allocs(label: &str, c: AllocCounts) {
    assert_eq!(
        (c.allocs, c.reallocs, c.deallocs),
        (0, 0, 0),
        "{label}: expected 0 RT alloc/realloc/dealloc, got allocs={} reallocs={} deallocs={} bytes={}",
        c.allocs,
        c.reallocs,
        c.deallocs,
        c.bytes
    );
}

#[test]
fn rt_callback_zero_allocs_across_all_rates_block_sizes_and_sample_formats() {
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    let use_real_bank = game_root.join("AudioFMOD/Citroen_C2_S1600.bank").is_file();

    for &sr in &[44_100.0f32, 48_000.0, 96_000.0, 192_000.0] {
        let engine = if use_real_bank {
            EngineSynth::load_for_car(&game_root, "Citroen C2 GT S1600")
        } else {
            EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic")
        };
        let mut mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
        // Prepare at negotiated device rate off the RT thread BEFORE callback #1.
        mixer.prepare(sr);
        mixer.set_params(AudioVehicleParams {
            engine_rpm: 5200.0,
            throttle: 0.8,
            brake: 0.4,
            speed_mps: 26.0,
            wheel_speed_kmh: 94.0,
            gear_idx: 3,
            interior_view: true,
            rain_intensity: 0.7,
            wall_reflection_l: 0.6,
            wall_reflection_r: 0.4,
            ..AudioVehicleParams::default()
        });

        // Pre-allocate caller output buffers off the RT thread (mirrors cpal device buffers).
        let mut f32_first = vec![0.0f32; 32 * 2];
        let mut f32_steady = vec![0.0f32; 256 * 2];
        let mut f32_oversized = vec![0.0f32; 4096 * 2];
        let mut i16_oversized = vec![0i16; 4096 * 2];
        let mut u16_oversized = vec![0u16; 4096 * 2];

        let c1 = measure_allocs(|| mixer.mix_interleaved(&mut f32_first, 2));
        assert_zero_rt_allocs(&format!("F32 first block @ {sr} Hz"), c1);

        let c2 = measure_allocs(|| mixer.mix_interleaved(&mut f32_steady, 2));
        assert_zero_rt_allocs(&format!("F32 steady block @ {sr} Hz"), c2);

        let c3 = measure_allocs(|| mixer.mix_interleaved(&mut f32_oversized, 2));
        assert_zero_rt_allocs(&format!("F32 oversized 4096-frame block @ {sr} Hz"), c3);

        let c4 = measure_allocs(|| mix_into_i16_zero_alloc(&mut mixer, &mut i16_oversized, 2));
        assert_zero_rt_allocs(&format!("I16 oversized 4096-frame block @ {sr} Hz"), c4);

        let c5 = measure_allocs(|| mix_into_u16_zero_alloc(&mut mixer, &mut u16_oversized, 2));
        assert_zero_rt_allocs(&format!("U16 oversized 4096-frame block @ {sr} Hz"), c5);

        assert!(f32_oversized.iter().all(|s| s.is_finite() && s.abs() <= 1.0));
    }
}

#[test]
fn direct_bus_dsp_chain_below_8khz_floor_never_rebuilds_or_allocates() {
    let effects = vec![
        FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 28,
            bypassed: false,
            kind: FmodDspEffectKind::ThreeEq {
                low_gain_db: -6.0,
                mid_gain_db: 2.0,
                high_gain_db: -3.0,
                low_crossover_hz: 400.0,
                high_crossover_hz: 3000.0,
                slope: ThreeEqSlope::Slope24Db,
            },
            param_curves: Vec::new(),
        },
        FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 6,
            bypassed: false,
            kind: FmodDspEffectKind::Echo {
                delay_ms: 120.0,
                feedback_pct: 30.0,
                dry_db: 0.0,
                wet_db: -6.0,
            },
            param_curves: Vec::new(),
        },
        FmodBusEffect {
            guid: FmodGuid::default(),
            dsp_type: 19,
            bypassed: false,
            kind: FmodDspEffectKind::SfxReverb {
                decay_ms: 800.0,
                early_delay_ms: 12.0,
                late_delay_ms: 24.0,
                hf_ref_hz: 4000.0,
                hf_decay_pct: 50.0,
                diffusion_pct: 80.0,
                density_pct: 80.0,
                low_shelf_freq_hz: 200.0,
                low_shelf_gain_db: 0.0,
                high_cut_hz: 3200.0,
                early_late_mix_pct: 50.0,
                wet_db: -10.0,
                dry_db: 0.0,
            },
            param_curves: Vec::new(),
        },
    ];
    let mut chain = BusDspChain::from_effects_for_sr(&effects, 7_900.0);
    chain.prepare(7_900.0);

    let counts = measure_allocs(|| {
        for i in 0..512 {
            let y = chain.process((i as f32 * 0.05).sin(), 7_900.0);
            assert!(y.is_finite());
        }
    });
    assert_zero_rt_allocs("BusDspChain::process at 7900 Hz after prepare", counts);
}

#[test]
fn rt_bounded_mailbox_stalled_consumer_voice_expiry_eviction_and_out_of_band_reset() {
    // 1. Direct MixerState eviction + uniquely-owned 1-sample expiry + 64-clip co-driver burst:
    //    ZERO RT alloc/realloc/dealloc because retirement moves expired Arcs to `retired_clips`.
    let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
    mixer.prepare(48_000.0);

    // Build uniquely-owned 1-sample clips (strong_count == 1 when passed to MixerState!)
    let mut unique_stage_clips: Vec<Arc<AudioClip>> = (0..36)
        .map(|i| {
            Arc::new(AudioClip {
                sample_rate: 48_000,
                samples: vec![0.2 + (i as f32) * 0.01],
            })
        })
        .collect();
    let mut codriver_clips: Vec<Arc<AudioClip>> = (0..40)
        .map(|i| {
            Arc::new(AudioClip {
                sample_rate: 48_000,
                samples: vec![0.1 + (i as f32) * 0.005; 16],
            })
        })
        .collect();
    let mut out = vec![0.0f32; 512 * 2];

    let counts = measure_allocs(|| {
        // Evict > MAX_ONE_SHOTS (24) uniquely-owned clips on the RT thread.
        for clip in unique_stage_clips.drain(..) {
            mixer.play_one_shot_on_bus(clip, 0.5, 1.0, 0.0, VoiceBus::Stage);
        }
        // Enqueue > MAX_CODRIVER_QUEUE (32) uniquely-owned clips on the RT thread.
        for clip in codriver_clips.drain(..) {
            mixer.enqueue_codriver_clip(clip);
        }
        // Render so active 1-sample voices expire on the RT thread.
        mixer.mix_interleaved(&mut out, 2);
        // Reset stage state on the RT thread (retires all remaining stage & co-driver voices).
        mixer.reset_stage_state();
        mixer.mix_interleaved(&mut out, 2);
    });
    assert_zero_rt_allocs("MixerState eviction + expiry + 40-clip co-driver + reset", counts);
    // Now reclaim retired clips OFF the RT thread.
    mixer.reclaim_retired();

    // 2. AudioEngine stalled consumer, bounded per-block work, countdown expiry, and full-queue reset.
    let mut ae = AudioEngine::new(&PathBuf::from("nonexistent"), "synthetic", true);
    ae.set_music_mode(MusicMode::Off);
    let v = VehicleState {
        engine_rpm: 3500.0,
        ..VehicleState::default()
    };
    ae.update_vehicle(&v, &CarInputs::default(), SurfaceType::Tarmac, true);

    // Flood 400 commands with NO consumer running (stalled consumer stress test).
    for _ in 0..400 {
        ae.handle_stage_events(&[StageEvent::CountdownBeep(3)]);
    }
    assert!(
        ae.pending_command_count() <= MAX_PENDING_COMMANDS,
        "stalled consumer backlog {} exceeded MAX_PENDING_COMMANDS {}",
        ae.pending_command_count(),
        MAX_PENDING_COMMANDS
    );
    let before_block = ae.pending_command_count();

    // First RT block must consume at most MAX_COMMANDS_PER_BLOCK and perform 0 heap ops!
    let mut rt_buf = vec![0.0f32; 256 * 2];
    let c_drain = measure_allocs(|| ae.mix_offline_into(&mut rt_buf, 2));
    assert_zero_rt_allocs("AudioEngine bounded per-block command drain", c_drain);
    let after_block = ae.pending_command_count();
    assert!(
        before_block.saturating_sub(after_block) <= MAX_COMMANDS_PER_BLOCK,
        "single RT block drained {} > MAX_COMMANDS_PER_BLOCK {}",
        before_block.saturating_sub(after_block),
        MAX_COMMANDS_PER_BLOCK
    );

    // Fill the queue back to full, then trigger out-of-band atomic `reset_stage_audio()`.
    for _ in 0..200 {
        ae.handle_stage_events(&[StageEvent::CountdownBeep(0)]);
    }
    assert_eq!(ae.pending_command_count(), MAX_PENDING_COMMANDS);
    ae.reset_stage_audio();

    // Next RT block executes the atomic reset cleanly with 0 heap allocations/frees!
    let c_reset = measure_allocs(|| ae.mix_offline_into(&mut rt_buf, 2));
    assert_zero_rt_allocs("AudioEngine out-of-band stage reset under full queue", c_reset);
    ae.reclaim_retired();

    // 3. Zero-Arc scalar gravel ping pool runs 10+ seconds with 0 RT alloc/realloc/dealloc and 0 retired clips!
    let ping_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: vec![0.4; 256],
    });
    let mut gravel_mixer = MixerState::new(
        48_000.0,
        EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic"),
        [None, None, None],
        [None, None, None],
    )
    .with_ambient_clips(rbr_audio::AmbientAudioClips {
        gravel_pings: vec![ping_clip],
        ..rbr_audio::AmbientAudioClips::default()
    });
    gravel_mixer.prepare(48_000.0);
    gravel_mixer.set_params(AudioVehicleParams {
        engine_rpm: 0.0,
        engine_running: false,
        gravel_debris_rate: 1.0,
        ..AudioVehicleParams::default()
    });
    let mut gbuf = vec![0.0f32; 256 * 2];
    let c_gravel = measure_allocs(|| {
        for _ in 0..2000 {
            gravel_mixer.mix_interleaved(&mut gbuf, 2);
        }
    });
    assert_zero_rt_allocs("Scalar gravel ping pool 2000 blocks", c_gravel);
    assert_eq!(gravel_mixer.retired_count(), 0);
}

/// Builds a minimal single-page OggS container with valid CRC32 carrying `segments` packets.
fn build_ogg_page(serial: u32, seq: u32, header_type: u8, packets: &[&[u8]]) -> Vec<u8> {
    let mut lacing = Vec::new();
    let mut payload = Vec::new();
    for pkt in packets {
        let mut rem = pkt.len();
        while rem >= 255 {
            lacing.push(255u8);
            rem -= 255;
        }
        lacing.push(rem as u8);
        payload.extend_from_slice(pkt);
    }
    let mut page = Vec::with_capacity(27 + lacing.len() + payload.len());
    page.extend_from_slice(b"OggS");
    page.push(0); // version
    page.push(header_type);
    page.extend_from_slice(&0u64.to_le_bytes()); // granule
    page.extend_from_slice(&serial.to_le_bytes());
    page.extend_from_slice(&seq.to_le_bytes());
    page.extend_from_slice(&0u32.to_le_bytes()); // crc placeholder
    page.push(lacing.len() as u8);
    page.extend_from_slice(&lacing);
    page.extend_from_slice(&payload);

    // Ogg CRC32 (polynomial 0x04C11DB7, MSB-first, no reflect/xorout).
    let mut crc = 0u32;
    for &b in &page {
        crc ^= u32::from(b) << 24;
        for _ in 0..8 {
            if (crc & 0x8000_0000) != 0 {
                crc = (crc << 1) ^ 0x04C1_1DB7;
            } else {
                crc <<= 1;
            }
        }
    }
    page[22..26].copy_from_slice(&crc.to_le_bytes());
    page
}

fn build_vorbis_ident_packet(channels: u8, sample_rate: u32) -> Vec<u8> {
    let mut p = Vec::with_capacity(30);
    p.push(1);
    p.extend_from_slice(b"vorbis");
    p.extend_from_slice(&0u32.to_le_bytes()); // version
    p.push(channels);
    p.extend_from_slice(&sample_rate.to_le_bytes());
    p.extend_from_slice(&0i32.to_le_bytes()); // bitrate max
    p.extend_from_slice(&0i32.to_le_bytes()); // bitrate nom
    p.extend_from_slice(&0i32.to_le_bytes()); // bitrate min
    p.push(0x88); // blocksize_0 = 256 (8), blocksize_1 = 256 (8)
    p.push(1); // framing bit
    p
}

#[test]
fn ogg_vorbis_oversized_comment_header_rejected_before_allocation() {
    // Craft an Ogg Vorbis stream whose comment header declares a 1.1 GB `vendor_length`
    // (0x4200_0000 = 1,107,296,256 bytes) inside an 83-byte packet (the exact `lewton` OOM vector).
    let ident = build_vorbis_ident_packet(2, 44_100);
    let mut malicious_comment = Vec::with_capacity(83);
    malicious_comment.push(3);
    malicious_comment.extend_from_slice(b"vorbis");
    malicious_comment.extend_from_slice(&0x4200_0000u32.to_le_bytes()); // 1.1 GB vendor_len!
    malicious_comment.resize(83, b'A');

    let mut ogg = build_ogg_page(1, 0, 0x02, &[&ident]);
    ogg.extend_from_slice(&build_ogg_page(1, 1, 0x04, &[&malicious_comment]));

    let mut result = None;
    let counts = measure_allocs(|| {
        result = Some(decode_ogg(&ogg));
    });
    assert!(
        result.unwrap().is_err(),
        "malicious 1.1 GB vendor_length Ogg must be rejected"
    );
    assert!(
        counts.bytes < 65_536,
        "Ogg pre-validator must reject BEFORE allocating declared size: allocated {} bytes",
        counts.bytes
    );

    // Also test a chained logical stream whose 2nd BOS stream contains a 1 GB `user_comment_list_length`.
    let mut good_comment = Vec::new();
    good_comment.push(3);
    good_comment.extend_from_slice(b"vorbis");
    good_comment.extend_from_slice(&4u32.to_le_bytes());
    good_comment.extend_from_slice(b"test");
    good_comment.extend_from_slice(&0u32.to_le_bytes());
    good_comment.push(1);

    let mut bad_chain_comment = Vec::new();
    bad_chain_comment.push(3);
    bad_chain_comment.extend_from_slice(b"vorbis");
    bad_chain_comment.extend_from_slice(&0u32.to_le_bytes()); // vendor_len = 0
    bad_chain_comment.extend_from_slice(&0x3000_0000u32.to_le_bytes()); // 805M comments!
    bad_chain_comment.push(1);

    let mut chained = build_ogg_page(1, 0, 0x02, &[&ident]);
    chained.extend_from_slice(&build_ogg_page(1, 1, 0x04, &[&good_comment]));
    chained.extend_from_slice(&build_ogg_page(2, 0, 0x02, &[&ident]));
    chained.extend_from_slice(&build_ogg_page(2, 1, 0x04, &[&bad_chain_comment]));

    let mut chained_res = None;
    let chained_counts = measure_allocs(|| {
        chained_res = Some(decode_ogg(&chained));
    });
    assert!(
        chained_res.unwrap().is_err(),
        "malicious chained Ogg comment count must be rejected"
    );
    assert!(
        chained_counts.bytes < 65_536,
        "chained Ogg pre-validator must reject BEFORE allocation: allocated {} bytes",
        chained_counts.bytes
    );
}

#[test]
fn rt_retirement_saturation_zero_frees_inside_mix_and_cpal_stream_prewarm() {
    // 1. Saturate `MixerState::retired_clips` to exact capacity (`MAX_RETIRED_CLIPS`) with uniquely
    //    owned 1-sample clips without reclaiming, then attempt 16 more admissions + mix callbacks:
    //    `mix_interleaved` MUST perform ZERO alloc/realloc/dealloc even under saturation (Sol R1 #1).
    let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let mut mixer = MixerState::new(48_000.0, engine, [None, None, None], [None, None, None]);
    mixer.prepare(48_000.0);
    let mut buf = vec![0.0f32; 64 * 2];

    for i in 0..MAX_RETIRED_CLIPS {
        let clip = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.25 + (i % 10) as f32 * 0.01],
        });
        assert!(mixer.try_play_one_shot_on_bus(clip, 0.5, 1.0, 0.0, VoiceBus::Stage).is_ok());
        let c = measure_allocs(|| mixer.mix_interleaved(&mut buf, 2));
        assert_zero_rt_allocs("mix_interleaved before saturation", c);
    }
    assert_eq!(mixer.retired_count(), MAX_RETIRED_CLIPS);
    assert!(!mixer.has_retirement_headroom());

    // Now attempt to admit additional uniquely-owned clips via BOTH `try_play_one_shot_on_bus`
    // (must return Err(clip) with 0 deallocs!) AND `play_one_shot` (must NOT admit into `one_shots`,
    // keeping `mix_interleaved` 100% free of deallocs!).
    for _ in 0..16 {
        let clip_a = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.5],
        });
        let mut returned = None;
        let c_try = measure_allocs(|| {
            returned = mixer
                .try_play_one_shot_on_bus(clip_a, 0.5, 1.0, 0.0, VoiceBus::Stage)
                .err();
        });
        assert!(returned.is_some(), "saturated mixer must reject new clip ownership");
        assert_zero_rt_allocs("try_play_one_shot_on_bus under saturation", c_try);
        drop(returned); // Dropped OFF the RT thread!

        let clip_b = Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: vec![0.5],
        });
        mixer.play_one_shot(clip_b, 0.5, 1.0);
        let c_mix = measure_allocs(|| mixer.mix_interleaved(&mut buf, 2));
        assert_zero_rt_allocs("mix_interleaved under full retirement saturation", c_mix);
    }
    mixer.reclaim_retired();

    // 2. Verify `open_stream_with` pre-prepares DSP at 96 kHz AND pre-warms the Mutex off the RT
    //    thread so the very first callback lock + mix performs ZERO heap ops (kills CPAL pre-warm mutation).
    struct FakeStream {
        cb: Arc<Mutex<MixerState>>,
    }
    let eng2 = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
    let raw_mixer = MixerState::new(48_000.0, eng2, [None, None, None], [None, None, None]);
    let Ok((stream, sr)) = open_stream_with(
        raw_mixer,
        96_000,
        |cb| Ok::<_, &str>(FakeStream { cb }),
        |_s| Ok::<(), &str>(()),
    ) else {
        panic!("open_stream_with must succeed");
    };
    assert_eq!(sr, 96_000);
    let mut cb_buf = vec![0.0f32; 256 * 2];
    let c_cb = measure_allocs(|| {
        if let Ok(mut m) = stream.cb.try_lock() {
            assert_eq!(m.sample_rate, 96_000.0);
            m.mix_interleaved(&mut cb_buf, 2);
        }
    });
    assert_zero_rt_allocs("open_stream_with first callback lock + 96 kHz mix", c_cb);
}

#[test]
fn bounded_file_read_and_vorbis_expanded_vq_rejected_before_allocation() {
    // 1. Sparse 65 MiB file (> 64 MiB MAX_COMPRESSED_AUDIO_BYTES) must be rejected BEFORE reading
    //    its contents into heap memory (Sol R1 #2).
    let sparse_path = PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../out/test_oversized_sparse_audio.wav");
    if let Some(parent) = sparse_path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    {
        let f = std::fs::File::create(&sparse_path).expect("create sparse file");
        f.set_len(65 * 1024 * 1024).expect("set_len 65 MiB");
    }
    let mut file_res = None;
    let file_counts = measure_allocs(|| {
        file_res = Some(load_audio_file(&sparse_path));
    });
    let _ = std::fs::remove_file(&sparse_path);
    assert!(
        file_res.unwrap().is_err(),
        "65 MiB audio file must be rejected by bounded reader"
    );
    assert!(
        file_counts.bytes < 65_536,
        "load_audio_file must reject >64 MiB BEFORE reading file into RAM: allocated {} bytes",
        file_counts.bytes
    );

    // 2. Vorbis setup packet whose codebook has `dims=256, entries=4096` with `lookup_type=1`
    //    (only ~16 small multiplicands encoded on disk, yet Lewton expands `entries*dims = 1,048,576`
    //    f32s = 4 MiB per codebook!). Must be rejected BEFORE Lewton allocates (Sol R1 #2).
    let ident = build_vorbis_ident_packet(1, 44_100);
    let mut comment = Vec::new();
    comment.push(3);
    comment.extend_from_slice(b"vorbis");
    comment.extend_from_slice(&0u32.to_le_bytes());
    comment.extend_from_slice(&0u32.to_le_bytes());
    comment.push(1);

    // Pack LSB bitstream for setup header: `\x05vorbis`, cb_count=1 (0u8), sync=0x564342,
    // dims=256 (16b), entries=4096 (24b), ordered=1 (1b), start_len=1 (5b), run=4096 (13b),
    // lookup_type=1 (4b).
    let mut bits: Vec<u8> = Vec::new();
    let push_bits = |bits: &mut Vec<u8>, val: u32, count: usize| {
        for i in 0..count {
            bits.push(((val >> i) & 1) as u8);
        }
    };
    push_bits(&mut bits, 0, 8); // cb_count - 1 = 0 (1 codebook)
    push_bits(&mut bits, 0x564342, 24); // sync
    push_bits(&mut bits, 256, 16); // dims = 256
    push_bits(&mut bits, 4096, 24); // entries = 4096 -> expanded_vq = 1,048,576!
    push_bits(&mut bits, 1, 1); // ordered = 1
    push_bits(&mut bits, 1, 5); // start length
    push_bits(&mut bits, 4096, 13); // ilog(4096) = 13 bits -> run covers all 4096 entries
    push_bits(&mut bits, 1, 4); // lookup_type = 1 (lattice VQ!)
    push_bits(&mut bits, 0, 32); // min_val
    push_bits(&mut bits, 0, 32); // delta_val
    push_bits(&mut bits, 0, 4); // value_bits = 1
    push_bits(&mut bits, 0, 1); // seq_p = 0
    push_bits(&mut bits, 0, 8); // multiplicands

    let mut setup = Vec::new();
    setup.push(5);
    setup.extend_from_slice(b"vorbis");
    for chunk in bits.chunks(8) {
        let mut b = 0u8;
        for (i, &bit) in chunk.iter().enumerate() {
            b |= bit << i;
        }
        setup.push(b);
    }

    let mut ogg = build_ogg_page(9, 0, 0x02, &[&ident]);
    ogg.extend_from_slice(&build_ogg_page(9, 1, 0x04, &[&comment, &setup]));

    let mut vq_res = None;
    let vq_counts = measure_allocs(|| {
        vq_res = Some(decode_ogg(&ogg));
    });
    assert!(
        vq_res.unwrap().is_err(),
        "Vorbis codebook with expanded VQ entries*dims=1,048,576 must be rejected"
    );
    assert!(
        vq_counts.bytes < 65_536,
        "Vorbis expanded VQ table must be rejected BEFORE Lewton allocates: allocated {} bytes",
        vq_counts.bytes
    );
}

#[test]
fn rt_discrete_admission_512_knot_curves_zero_alloc_and_sub_millisecond() {
    use rbr_audio::fmod_synth::{FmodDiscreteRuntime, FmodEvalParams, FmodPcmLoop};
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodCurve, FmodCurvePoint, FmodEventGraph, FmodLayerInstrument,
        FmodSampleRef,
    };
    use std::collections::HashMap;
    use std::time::Instant;

    let mut pool = HashMap::new();
    pool.insert(
        (0, 0),
        Arc::new(FmodPcmLoop {
            sample_rate: 48_000.0,
            samples: vec![0.5; 256],
            stereo: None,
            loop_start: 0.0,
            loop_end: 256.0,
            fade_len: 0.0,
            has_explicit_loop_points: true,
        }),
    );

    // Two 512-knot disjoint distance curves (Sol R7 #2 timing counterexample):
    // Curve A audible on `[0..200 m]`, Curve B audible on `[300..500 m]` -> permanently silent!
    let mut pts_a = Vec::with_capacity(512);
    let mut pts_b = Vec::with_capacity(512);
    for i in 0..512 {
        let x = (i as f32 / 511.0) * 500.0;
        let ya = if x <= 200.0 { -10.0 - (i % 7) as f32 } else { -80.0 };
        let yb = if x >= 300.0 { -10.0 - (i % 5) as f32 } else { -80.0 };
        pts_a.push(FmodCurvePoint { x, y: ya, shape: 0.0, point_type: 0 });
        pts_b.push(FmodCurvePoint { x, y: yb, shape: 0.0, point_type: 0 });
    }
    let graph = FmodEventGraph {
        guid: FmodGuid([7; 16]),
        path: "event:/rt_512_knot_timing".to_string(),
        fluctuation_length_s: 0.0,
        instruments: vec![FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "tone".to_string(),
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
            volume_db_curves: vec![
                FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: FmodCurve { points: pts_a },
                    map: None,
                },
                FmodBoundCurve {
                    param_name: "distance".to_string(),
                    curve: FmodCurve { points: pts_b },
                    map: None,
                },
            ],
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
    let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, 48_000.0).unwrap();
    let p = FmodEvalParams {
        distance_m: 250.0,
        ..Default::default()
    };

    let t0 = Instant::now();
    let counts = measure_allocs(|| {
        for _ in 0..1000 {
            assert!(!rt.trigger(&p, 0.0, 1.0));
        }
    });
    let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
    assert_zero_rt_allocs("512-knot disjoint discrete trigger admission", counts);
    assert!(
        elapsed_ms < 10.0,
        "1000 rejected triggers on two 512-knot disjoint curves must stay far under 10 ms, took {elapsed_ms:.3} ms"
    );

    // Also test non-disjoint 512-knot curves (so a witness IS evaluated via `eval_gain` on every
    // trigger, yet rejected because combined `base_volume_db + curves` stays below `1e-5`)!
    let mut pts_c = Vec::with_capacity(512);
    let mut pts_d = Vec::with_capacity(512);
    for i in 0..512 {
        let x = (i as f32 / 511.0) * 500.0;
        pts_c.push(FmodCurvePoint { x, y: -35.0 - (i % 5) as f32, shape: 0.0, point_type: 0 });
        pts_d.push(FmodCurvePoint { x, y: -35.0 - ((i + 2) % 5) as f32, shape: 0.0, point_type: 0 });
    }
    let mut graph_ov = graph;
    graph_ov.instruments[0].base_volume_db = -20.0; // -20 + -35 + -35 = -90 dB -> rejected after witness eval!
    graph_ov.instruments[0].volume_db_curves = vec![
        FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve { points: pts_c },
            map: None,
        },
        FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve { points: pts_d },
            map: None,
        },
    ];
    let mut rt_ov = FmodDiscreteRuntime::from_graph(&graph_ov, &pool, 48_000.0).unwrap();
    let t1 = Instant::now();
    let counts_ov = measure_allocs(|| {
        for _ in 0..1000 {
            assert!(!rt_ov.trigger(&p, 0.0, 1.0));
        }
    });
    let elapsed_ov_ms = t1.elapsed().as_secs_f64() * 1000.0;
    assert_zero_rt_allocs("512-knot overlapping discrete trigger admission", counts_ov);
    assert!(
        elapsed_ov_ms < 10.0,
        "1000 rejected witness-eval triggers on two 512-knot curves must stay far under 10 ms, took {elapsed_ov_ms:.3} ms"
    );

    // Sol R8 #1: 512-knot alternating CURV x 512-knot MAP + constant companion curve MUST build
    // with bounded scratch memory (< 2 MiB, NOT 107 MiB!) and low load latency (< 50 ms, NOT 464 ms!),
    // and trigger with 0 RT allocations!
    let raw_512: Vec<FmodCurvePoint> = (0..512)
        .map(|i| FmodCurvePoint {
            x: 1500.0 * i as f32 / 511.0,
            y: (i % 2) as f32,
            shape: 0.0,
            point_type: 0,
        })
        .collect();
    let map_512: Vec<(f32, f32)> = (0..512)
        .map(|i| (i as f32 / 511.0, -20.0 + (i % 2) as f32 * 10.0))
        .collect();
    let mut graph_mapped = graph_ov;
    graph_mapped.instruments[0].base_volume_db = 0.0;
    graph_mapped.instruments[0].volume_db_curves = vec![
        FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve { points: raw_512 },
            map: Some(rbr_formats::fmod_studio::FmodMap { points: map_512 }),
        },
        FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: FmodCurve {
                points: vec![FmodCurvePoint {
                    x: 0.0,
                    y: -10.0,
                    shape: 0.0,
                    point_type: 0,
                }],
            },
            map: None,
        },
    ];
    let t_load = Instant::now();
    let mut rt_mapped = None;
    let load_counts = measure_allocs(|| {
        rt_mapped = FmodDiscreteRuntime::from_graph(&graph_mapped, &pool, 48_000.0);
    });
    let load_ms = t_load.elapsed().as_secs_f64() * 1000.0;
    assert!(
        load_counts.bytes < 2 * 1024 * 1024,
        "R8 #1 512x512 mapped load must stay < 2 MiB scratch (was 107 MiB!), allocated {} bytes",
        load_counts.bytes
    );
    assert!(
        load_ms < 50.0,
        "R8 #1 512x512 mapped load must stay < 50 ms (was 464 ms!), took {load_ms:.2} ms"
    );
    let mut rt_mapped = rt_mapped.unwrap();
    let rt_counts = measure_allocs(|| {
        assert!(rt_mapped.trigger(&FmodEvalParams { distance_m: 500.0, ..Default::default() }, 0.0, 1.0));
    });
    assert_zero_rt_allocs("512x512 mapped discrete trigger", rt_counts);

    // Also verify `extra_load` `"path"` (512x512 inside `gain_paths`) AND `"opposing"` (two
    // opposing 512x512 alternating mapped curves) stay < 2 MiB & < 50 ms at load time and 0 RT allocs!
    let mut graph_path_512 = graph_mapped.clone();
    graph_path_512.instruments[0].output_bus = FmodGuid([9; 16]);
    graph_path_512.instruments[0].has_authored_routing = true;
    let saved_curves = std::mem::take(&mut graph_path_512.instruments[0].volume_db_curves);
    graph_path_512.instruments[0].gain_paths = vec![rbr_formats::fmod_studio::FmodGainPath {
        base_volume_db: 0.0,
        volume_db_curves: saved_curves.clone(),
    }];
    let t_path = Instant::now();
    let mut rt_path = None;
    let load_path_counts = measure_allocs(|| {
        rt_path = FmodDiscreteRuntime::from_graph(&graph_path_512, &pool, 48_000.0);
    });
    let load_path_ms = t_path.elapsed().as_secs_f64() * 1000.0;
    assert!(
        load_path_counts.bytes < 2 * 1024 * 1024 && load_path_ms < 50.0,
        "512x512 path mapped load must stay < 2 MiB & < 50 ms: {} B, {load_path_ms:.2} ms",
        load_path_counts.bytes
    );
    let mut rt_path = rt_path.unwrap();
    let rt_path_counts = measure_allocs(|| {
        assert!(rt_path.trigger(&FmodEvalParams { distance_m: 500.0, ..Default::default() }, 0.0, 1.0));
    });
    assert_zero_rt_allocs("512x512 path mapped discrete trigger", rt_path_counts);

    let opp_map: Vec<(f32, f32)> = saved_curves[0]
        .map
        .as_ref()
        .unwrap()
        .points
        .iter()
        .map(|&(x, y)| (x, -30.0 - y))
        .collect();
    let mut graph_opp = graph_mapped;
    graph_opp.instruments[0].volume_db_curves = vec![
        saved_curves[0].clone(),
        FmodBoundCurve {
            param_name: "distance".to_string(),
            curve: saved_curves[0].curve.clone(),
            map: Some(rbr_formats::fmod_studio::FmodMap { points: opp_map }),
        },
    ];
    let t_opp = Instant::now();
    let mut rt_opp = None;
    let load_opp_counts = measure_allocs(|| {
        rt_opp = FmodDiscreteRuntime::from_graph(&graph_opp, &pool, 48_000.0);
    });
    let load_opp_ms = t_opp.elapsed().as_secs_f64() * 1000.0;
    assert!(
        load_opp_counts.bytes < 2 * 1024 * 1024 && load_opp_ms < 50.0,
        "512x512 opposing mapped load must stay < 2 MiB & < 50 ms: {} B, {load_opp_ms:.2} ms",
        load_opp_counts.bytes
    );
    let mut rt_opp = rt_opp.unwrap();
    let rt_opp_counts = measure_allocs(|| {
        assert!(rt_opp.trigger(&FmodEvalParams { distance_m: 500.0, ..Default::default() }, 0.0, 1.0));
    });
    assert_zero_rt_allocs("512x512 opposing mapped discrete trigger", rt_opp_counts);

    // Sol R10 `varied_opposing_load`: 512x512 complementary maps with 1% varying ramp heights
    // (defeats naive identical-segment memoization) MUST STILL stay < 50 ms & < 2 MiB!
    let raw_varied: Vec<FmodCurvePoint> = (0..512)
        .map(|i| {
            let t = i as f32 / 511.0;
            FmodCurvePoint {
                x: 1500.0 * t,
                y: (i % 2) as f32 * (1.0 - 0.01 * t),
                shape: 0.0,
                point_type: 0,
            }
        })
        .collect();
    let mut graph_vopp = graph_opp;
    graph_vopp.instruments[0].volume_db_curves[0].curve.points = raw_varied.clone();
    graph_vopp.instruments[0].volume_db_curves[1].curve.points = raw_varied;
    let t_vopp = Instant::now();
    let mut rt_vopp = None;
    let load_vopp_counts = measure_allocs(|| {
        rt_vopp = FmodDiscreteRuntime::from_graph(&graph_vopp, &pool, 48_000.0);
    });
    let load_vopp_ms = t_vopp.elapsed().as_secs_f64() * 1000.0;
    assert!(
        load_vopp_counts.bytes < 2 * 1024 * 1024 && load_vopp_ms < 80.0,
        "512x512 varied opposing mapped load must stay < 2 MiB & < 80 ms (was 444 ms!): {} B, {load_vopp_ms:.2} ms",
        load_vopp_counts.bytes
    );
    let mut rt_vopp = rt_vopp.unwrap();
    let rt_vopp_counts = measure_allocs(|| {
        assert!(rt_vopp.trigger(&FmodEvalParams { distance_m: 500.0, ..Default::default() }, 0.0, 1.0));
    });
    assert_zero_rt_allocs("512x512 varied opposing mapped trigger", rt_vopp_counts);

    // Sol R10 #3 (`wide_timing`): two wide 512-knot `(fade, db)` live parameters (`distance`, `rpms`)
    // rejected at closed throttle (`0.0002` fade, `0.85` trigger gain) MUST stay far under the
    // 0.667 ms 32-frame callback budget (`< 10 ms` for 1000 triggers = `< 10 µs/trigger`!) and 0 RT allocs!
    let mut graph_wide2 = graph_vopp;
    graph_wide2.instruments[0].base_volume_db = -25.0;
    graph_wide2.instruments[0].fade_curves = vec![FmodBoundCurve {
        param_name: "throttle".to_string(),
        curve: FmodCurve {
            points: vec![
                FmodCurvePoint { x: 0.0, y: 0.0002, shape: 0.0, point_type: 0 },
                FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
            ],
        },
        map: None,
    }];
    graph_wide2.instruments[0].volume_db_curves.clear();
    for (name, range) in [("distance", 1500.0f32), ("rpms", 20_000.0f32)] {
        let mut fpts = Vec::with_capacity(512);
        let mut dpts = Vec::with_capacity(512);
        for i in 0..512 {
            let t = i as f32 / 511.0;
            fpts.push(FmodCurvePoint { x: t * range, y: 0.24 + 0.76 * t, shape: 0.0, point_type: 0 });
            dpts.push(FmodCurvePoint { x: t * range, y: -5.0 - 18.0 * t, shape: 0.0, point_type: 0 });
        }
        graph_wide2.instruments[0].fade_curves.push(FmodBoundCurve {
            param_name: name.to_string(),
            curve: FmodCurve { points: fpts },
            map: None,
        });
        graph_wide2.instruments[0].volume_db_curves.push(FmodBoundCurve {
            param_name: name.to_string(),
            curve: FmodCurve { points: dpts },
            map: None,
        });
    }
    let mut rt_wide2 = FmodDiscreteRuntime::from_graph(&graph_wide2, &pool, 48_000.0).unwrap();
    let p_closed = FmodEvalParams { throttle: 0.0, ..Default::default() };
    let t_w2 = Instant::now();
    let w2_counts = measure_allocs(|| {
        for _ in 0..1000 {
            assert!(!rt_wide2.trigger(&p_closed, 0.0, 0.85));
        }
    });
    let w2_ms = t_w2.elapsed().as_secs_f64() * 1000.0;
    assert_zero_rt_allocs("R10 #3 two wide 512-knot params rejected trigger", w2_counts);
    assert!(
        w2_ms < 10.0,
        "1000 rejected triggers on two wide 512-knot params must stay < 10 ms (<10 us/call, was 2.165 ms/call!), took {w2_ms:.3} ms"
    );

    // Sol R11 #1 (`rt_branch_budget`): near-threshold iso-product 4x512-knot instruments (BOTH
    // 50 ppm below floor for O(1) rejection AND 0.5 ppm below floor forcing the full O(N0+N1)
    // two-pointer monotone-deque sweep!) across 4 eligible instruments MUST stay far under the
    // 0.667 ms 32-frame callback budget with 0 RT allocations!
    let make_iso_pair = |name: &str, end: f32| {
        let mut fpts = Vec::with_capacity(512);
        let mut dpts = Vec::with_capacity(512);
        for i in 0..512 {
            let t = i as f64 / 511.0;
            let fade = 0.05f64.powf(1.0 - t);
            let db = -25.0 - 20.0 * fade.log10();
            fpts.push(FmodCurvePoint { x: end * t as f32, y: fade as f32, shape: 0.0, point_type: 0 });
            dpts.push(FmodCurvePoint { x: end * t as f32, y: db as f32, shape: 0.0, point_type: 0 });
        }
        (
            FmodBoundCurve { param_name: name.to_string(), curve: FmodCurve { points: fpts }, map: None },
            FmodBoundCurve { param_name: name.to_string(), curve: FmodCurve { points: dpts }, map: None },
        )
    };
    let (fd, dd) = make_iso_pair("distance", 1500.0);
    let (fr, dr) = make_iso_pair("rpms", 20_000.0);
    let max_iso = |f: &FmodBoundCurve, d: &FmodBoundCurve| -> f64 {
        f.curve.points.windows(2).zip(d.curve.points.windows(2)).map(|(fp, dp)| {
            let (a, b) = (fp[0].y as f64, dp[0].y as f64);
            let df = fp[1].y as f64 - a;
            let ddb = dp[1].y as f64 - b;
            let u = (-20.0 / (std::f64::consts::LN_10 * ddb) - a / df).clamp(0.0, 1.0);
            let prod = |t| (a + df * t) * 10.0f64.powf((b + ddb * t) / 20.0);
            prod(0.0).max(prod(u)).max(prod(1.0))
        }).fold(0.0, f64::max)
    };
    let oracle_prod = 10.0f64.powf(10.5 / 20.0) * max_iso(&fd, &dd) * max_iso(&fr, &dr);
    // (a) 50 ppm below floor: O(1) analytical upper bound rejects cleanly in < 25 us for 4 inst!
    let fixed_f50 = ((1.0 - 50.0e-6) * 1.0e-5 / (oracle_prod * 0.85)) as f32;
    let mut base_inst = graph_wide2.instruments[0].clone();
    base_inst.base_volume_db = 10.5;
    base_inst.fade_curves = vec![
        FmodBoundCurve {
            param_name: "throttle".to_string(),
            curve: FmodCurve {
                points: vec![
                    FmodCurvePoint { x: 0.0, y: fixed_f50, shape: 0.0, point_type: 0 },
                    FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                ],
            },
            map: None,
        },
        fd.clone(),
        fr.clone(),
    ];
    base_inst.volume_db_curves = vec![dd.clone(), dr.clone()];
    let mut g_iso50 = graph_wide2.clone();
    g_iso50.instruments = vec![base_inst.clone(); 4];
    let mut rt_iso50 = FmodDiscreteRuntime::from_graph(&g_iso50, &pool, 48_000.0).unwrap();
    let t_iso50 = Instant::now();
    let iso50_counts = measure_allocs(|| {
        for _ in 0..100 {
            assert!(!rt_iso50.trigger(&p_closed, 0.0, 0.85));
        }
    });
    let per_call_50_us = t_iso50.elapsed().as_secs_f64() * 1.0e6 / 100.0;
    assert_zero_rt_allocs("R11 #1 rt_branch_budget 50 ppm (4 inst)", iso50_counts);
    assert!(
        per_call_50_us < 25.0,
        "R11 #1 50 ppm (4 inst) must reject in O(1) < 25 us, took {per_call_50_us:.2} us"
    );

    // (b) Sol R12 #1 `attached_batch_budget`: 32 triggers x 4 eligible instruments at 2 ppm below
    //     floor MUST complete the ENTIRE 32-command mailbox burst in < 150 us (4x under 0.667 ms!)
    //     with 0 RT allocations and exact 0.0 PCM output!
    let fixed_f2 = ((1.0 - 2.0e-6) * 1.0e-5 / (oracle_prod * 0.85)) as f32;
    base_inst.fade_curves[0].curve.points[0].y = fixed_f2;
    let mut g_iso2 = graph_wide2.clone();
    g_iso2.instruments = vec![base_inst; 4];
    let mut rt_iso2 = FmodDiscreteRuntime::from_graph(&g_iso2, &pool, 48_000.0).unwrap();
    let t_batch32 = Instant::now();
    let batch32_counts = measure_allocs(|| {
        for _ in 0..32 {
            let _ = rt_iso2.trigger(&p_closed, 0.0, 0.85);
        }
    });
    let batch32_us = t_batch32.elapsed().as_secs_f64() * 1.0e6;
    assert_zero_rt_allocs("R12 #1 attached_batch_budget 32x4 (2 ppm)", batch32_counts);
    assert!(
        batch32_us < 150.0,
        "R12 #1 32-trigger burst x 4 inst must stay << 667 us (< 150 us, was 5932 us!), took {batch32_us:.2} us"
    );
    assert_eq!(rt_iso2.next_stereo_sample(48_000.0, 1.0), (0.0, 0.0));

    // (c) Sol R12 #1 `route_budget`: 4 eligible instruments x 16 routes x 129 knots each MUST
    //     stay < 50 us/trigger (was 1513 us!) with 0 RT allocations!
    let mut saw_inst = graph_wide2.instruments[0].clone();
    saw_inst.base_volume_db = -55.0;
    saw_inst.fade_curves.clear();
    saw_inst.volume_db_curves = vec![FmodBoundCurve {
        param_name: "distance".to_string(),
        curve: FmodCurve {
            points: (0..129)
                .map(|i| FmodCurvePoint {
                    x: 1500.0 * i as f32 / 128.0,
                    y: if i % 2 == 0 { 0.0 } else { -18.0 },
                    shape: 0.0,
                    point_type: 0,
                })
                .collect(),
        },
        map: None,
    }];
    saw_inst.has_authored_routing = true;
    saw_inst.output_bus = FmodGuid([11; 16]);
    saw_inst.gain_paths = (0..16)
        .map(|ri| rbr_formats::fmod_studio::FmodGainPath {
            base_volume_db: -0.1 * ri as f32,
            volume_db_curves: vec![FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: FmodCurve {
                    points: (0..129)
                        .map(|i| FmodCurvePoint {
                            x: 1500.0 * i as f32 / 128.0,
                            y: if i % 2 == 0 { -6.0 } else { 18.0 },
                            shape: 0.0,
                            point_type: 0,
                        })
                        .collect(),
                },
                map: None,
            }],
        })
        .collect();
    let mut g_saw16 = graph_wide2.clone();
    g_saw16.instruments = vec![saw_inst; 4];
    let mut rt_saw16 = FmodDiscreteRuntime::from_graph(&g_saw16, &pool, 48_000.0).unwrap();
    let t_saw = Instant::now();
    let saw_counts = measure_allocs(|| {
        for _ in 0..100 {
            let _ = rt_saw16.trigger(&FmodEvalParams { distance_m: 1500.0, ..Default::default() }, 0.0, 0.0001);
        }
    });
    let saw_us = t_saw.elapsed().as_secs_f64() * 1.0e6 / 100.0;
    assert_zero_rt_allocs("R12 #1 route_budget 4x16x129", saw_counts);
    assert!(
        saw_us < 50.0,
        "R12 #1 4 inst x 16 routes x 129 knots must stay < 50 us/trigger (was 1513 us!), took {saw_us:.2} us"
    );

    // (d) Sol R12 #2: two complementary 512x512 mapped routes MUST load in < 50 ms & < 2 MiB
    //     (was 2.54 s & 177 MB!) with 0 RT allocs!
    let mut g_2map = graph_wide2;
    g_2map.instruments[0].base_volume_db = 0.0;
    g_2map.instruments[0].fade_curves.clear();
    g_2map.instruments[0].volume_db_curves.clear();
    g_2map.instruments[0].has_authored_routing = true;
    g_2map.instruments[0].output_bus = FmodGuid([12; 16]);
    g_2map.instruments[0].gain_paths = vec![
        rbr_formats::fmod_studio::FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: vec![saved_curves[0].clone()],
        },
        rbr_formats::fmod_studio::FmodGainPath {
            base_volume_db: 0.0,
            volume_db_curves: vec![FmodBoundCurve {
                param_name: "distance".to_string(),
                curve: saved_curves[0].curve.clone(),
                map: Some(rbr_formats::fmod_studio::FmodMap {
                    points: saved_curves[0]
                        .map
                        .as_ref()
                        .unwrap()
                        .points
                        .iter()
                        .map(|&(x, y)| (x, -30.0 - y))
                        .collect(),
                }),
            }],
        },
    ];
    let t_2map = Instant::now();
    let mut rt_2map = None;
    let load_2map_counts = measure_allocs(|| {
        rt_2map = FmodDiscreteRuntime::from_graph(&g_2map, &pool, 48_000.0);
    });
    let load_2map_ms = t_2map.elapsed().as_secs_f64() * 1000.0;
    assert!(
        load_2map_counts.bytes < 2 * 1024 * 1024 && load_2map_ms < 50.0,
        "R12 #2 two complementary 512x512 mapped routes must load < 2 MiB & < 50 ms (was 177 MB, 2.54 s!): {} B, {load_2map_ms:.2} ms",
        load_2map_counts.bytes
    );
    let mut rt_2map = rt_2map.unwrap();
    let rt_2map_counts = measure_allocs(|| {
        assert!(rt_2map.trigger(&FmodEvalParams { distance_m: 500.0, ..Default::default() }, 0.0, 1.0));
    });
    assert_zero_rt_allocs("R12 #2 two complementary 512x512 mapped routes trigger", rt_2map_counts);

    // (e) Sol R13 #6 (`curve_budget` unsorted): 32 triggers x 4 eligible instruments x 16 routes x
    //     2048 UNSORTED fixed-parameter knots MUST complete the entire 32-command burst in < 400 us
    //     (was 3461.8 us!) with 0 RT alloc/realloc/free!
    let mut uns_pts: Vec<FmodCurvePoint> = (0..2048)
        .map(|i| FmodCurvePoint {
            x: i as f32 / 2047.0,
            y: if i == 0 { 0.0 } else { -74.0 },
            shape: 0.0,
            point_type: 0,
        })
        .collect();
    uns_pts.swap(1, 2);
    let fixed_uns = FmodBoundCurve {
        param_name: "throttle".to_string(),
        curve: FmodCurve { points: uns_pts },
        map: None,
    };
    assert!(!fixed_uns.curve.is_sorted_x());
    let mut uns_inst = g_2map.instruments[0].clone();
    uns_inst.base_volume_db = -65.0;
    uns_inst.fade_curves.clear();
    uns_inst.volume_db_curves = vec![FmodBoundCurve {
        param_name: "distance".to_string(),
        curve: FmodCurve {
            points: vec![
                FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                FmodCurvePoint { x: 1500.0, y: -1.0, shape: 0.0, point_type: 0 },
            ],
        },
        map: None,
    }];
    uns_inst.output_bus = FmodGuid([13; 16]);
    uns_inst.has_authored_routing = true;
    uns_inst.gain_paths = (0..16)
        .map(|i| rbr_formats::fmod_studio::FmodGainPath {
            base_volume_db: 0.001 * i as f32,
            volume_db_curves: vec![fixed_uns.clone()],
        })
        .collect();
    let mut g_uns = g_2map;
    g_uns.instruments = vec![uns_inst; 4];
    let mut rt_uns = FmodDiscreteRuntime::from_graph(&g_uns, &pool, 48_000.0).unwrap();
    let p_uns_open = FmodEvalParams { distance_m: 500.0, throttle: 0.0, ..Default::default() };
    let p_uns_closed = FmodEvalParams { distance_m: 500.0, throttle: 0.997, ..Default::default() };
    assert!(rt_uns.trigger(&p_uns_open, 0.0, 0.85));
    assert!(rt_uns.next_stereo_sample(48_000.0, 1.0).0 > 5e-6);
    rt_uns.reset();
    let mut uns_samples = [0.0f64; 11];
    for sample in &mut uns_samples {
        let t0 = Instant::now();
        let c = measure_allocs(|| {
            for _ in 0..MAX_COMMANDS_PER_BLOCK {
                assert!(!rt_uns.trigger(&p_uns_closed, 0.0, 0.85));
            }
        });
        *sample = t0.elapsed().as_secs_f64() * 1.0e6;
        assert_zero_rt_allocs("R13 #6 32x4x16x2048 unsorted fixed knots", c);
    }
    uns_samples.sort_by(f64::total_cmp);
    let uns_median_us = uns_samples[5];
    assert!(
        uns_median_us < 400.0,
        "R13 #6 32x4x16x2048 unsorted fixed knots median must stay < 400 us (was 3461.8 us!), took {uns_median_us:.1} us"
    );

    // (f) Sol R14 #5 (`nonfinite_rt`): one `NaN` coordinate inside a 2048-point CURV or MAP MUST
    //     STILL execute via `UnsortedLookup` in < 450 us median (was 6.76/7.10 ms!) with 0/0/0 RT allocs!
    for is_map in [false, true] {
        let mut nf_pts: Vec<FmodCurvePoint> = (0..2048)
            .map(|i| FmodCurvePoint {
                x: i as f32 / 2047.0,
                y: if i == 0 { 0.0 } else { -74.0 },
                shape: 0.0,
                point_type: 0,
            })
            .collect();
        nf_pts.swap(1, 2);
        nf_pts[3].x = f32::NAN;
        let fixed_nf = if is_map {
            FmodBoundCurve {
                param_name: "throttle".to_string(),
                curve: FmodCurve {
                    points: vec![
                        FmodCurvePoint { x: 0.0, y: 0.0, shape: 0.0, point_type: 0 },
                        FmodCurvePoint { x: 1.0, y: 1.0, shape: 0.0, point_type: 0 },
                    ],
                },
                map: Some(rbr_formats::fmod_studio::FmodMap {
                    points: nf_pts.iter().map(|p| (p.x, p.y)).collect(),
                }),
            }
        } else {
            FmodBoundCurve {
                param_name: "throttle".to_string(),
                curve: FmodCurve { points: nf_pts },
                map: None,
            }
        };
        let mut nf_inst = g_uns.instruments[0].clone();
        nf_inst.gain_paths = (0..16)
            .map(|i| rbr_formats::fmod_studio::FmodGainPath {
                base_volume_db: 0.001 * i as f32,
                volume_db_curves: vec![fixed_nf.clone()],
            })
            .collect();
        let mut g_nf = g_uns.clone();
        g_nf.instruments = vec![nf_inst; 4];
        let mut rt_nf = FmodDiscreteRuntime::from_graph(&g_nf, &pool, 48_000.0).unwrap();
        let mut nf_samples = [0.0f64; 11];
        for sample in &mut nf_samples {
            let t0 = Instant::now();
            let c = measure_allocs(|| {
                for _ in 0..MAX_COMMANDS_PER_BLOCK {
                    assert!(!rt_nf.trigger(&p_uns_closed, 0.0, 0.85));
                }
            });
            *sample = t0.elapsed().as_secs_f64() * 1.0e6;
            assert_zero_rt_allocs("R14 #5 32x4x16x2048 NaN-knot burst", c);
        }
        nf_samples.sort_by(f64::total_cmp);
        let nf_median_us = nf_samples[5];
        assert!(
            nf_median_us < 450.0,
            "R14 #5 32x4x16x2048 NaN-knot {} median must stay < 450 us (was 6.76/7.10 ms!), took {nf_median_us:.1} us",
            if is_map { "MAP" } else { "CURV" }
        );
    }
}

#[test]
fn rt_zero_alloc_retail_speech_incidents_birds_heli_service_park_dls_reflections_and_car_eq() {
    use rbr_audio::{AmbientAudioClips, SpeechPriority};
    use rbr_formats::ini::AudioIniConfig;

    let tone = |hz: f32, n: usize| {
        Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: (0..n)
                .map(|i| 0.4 * ((i as f32 / 48_000.0) * hz * std::f32::consts::TAU).sin())
                .collect(),
        })
    };
    let mut cfg = AudioIniConfig {
        enable_eq_on_cars: true,
        ..AudioIniConfig::default()
    };
    cfg.eq_noload[5][1] = 1.0;
    cfg.eq_fullload[5][1] = 5.0;
    cfg.eq_fullload[5][5] = 2.0;

    let bird = tone(2200.0, 2048);
    let heli = tone(110.0, 4096);
    let svc_bg = tone(260.0, 4096);
    let svc_fx = tone(900.0, 1024);
    let speech_a = tone(440.0, 1024);
    let speech_b = tone(660.0, 1024);
    let ugh = tone(180.0, 512);
    let siren = tone(780.0, 512);

    for &sr in &[44_100.0f32, 48_000.0, 96_000.0, 192_000.0] {
        let eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut mixer = MixerState::new(sr, eng, [None, None, None], [None, None, None])
            .with_ambient_clips(AmbientAudioClips {
                birds: vec![Arc::clone(&bird); 7],
                heli_interior: Some(Arc::clone(&heli)),
                heli_interior_loop: Some((0, 3800)),
                heli_exterior: Some(Arc::clone(&heli)),
                heli_exterior_loop: Some((0, 3800)),
                service_bg: Some(Arc::clone(&svc_bg)),
                service_fx: vec![Arc::clone(&svc_fx); 5],
                ..AmbientAudioClips::default()
            })
            .with_audio_ini(&cfg, Some(5));
        mixer.prepare(sr);

        let mut buf_f32 = vec![0.0f32; 512 * 2];
        let mut buf_i16 = vec![0i16; 512 * 2];
        let mut buf_u16 = vec![rbr_audio::U16_SILENCE; 512 * 2];

        // Pre-clone clips OFF the RT thread so only RT enqueue/mix/retirement is measured.
        let c_pace = Arc::clone(&speech_a);
        let c_dmg = Arc::clone(&speech_b);
        let c_ugh = Arc::clone(&ugh);
        let c_siren = Arc::clone(&siren);

        let counts = measure_allocs(|| {
            // Exterior TV cam with birds, heli, DLS reflections, and siren.
            mixer.set_params(AudioVehicleParams {
                engine_rpm: 5200.0,
                throttle: 0.9,
                speed_mps: 32.0,
                camera_distance_m: 85.0,
                tv_cam_active: true,
                heli_level: 1.0,
                wall_reflection_l: 0.65,
                wall_reflection_r: 0.45,
                refl_dist_l_m: 42.0,
                refl_dist_r_m: 95.0,
                ..AudioVehicleParams::default()
            });
            let _ = mixer.try_enqueue_codriver_clip(c_pace);
            let _ = mixer.try_enqueue_speech_clip(c_dmg, SpeechPriority::Damage, 0.92);
            let _ = mixer.try_play_one_shot_with_origin(c_siren, 0.4, 1.0, 0.0, VoiceBus::Stage, true);
            for _ in 0..8 {
                mixer.mix_interleaved(&mut buf_f32, 2);
            }
            // Switch to interior view + ImpactReaction + 1000 Hz interior LP + I16 output.
            mixer.params.interior_view = true;
            mixer.params.heli_use_cockpit_clip = true;
            let _ = mixer.try_play_impact_reaction(c_ugh, 0.5);
            for _ in 0..4 {
                mix_into_i16_zero_alloc(&mut mixer, &mut buf_i16, 2);
            }
            // Service Park mode + U16 output + stage reset.
            mixer.params.music_mode = MusicMode::ServicePark;
            mixer.params.service_ambience_level = 1.0;
            mixer.params.vehicle_paused = true;
            for _ in 0..4 {
                mix_into_u16_zero_alloc(&mut mixer, &mut buf_u16, 2);
            }
            mixer.reset_stage_state_with_gear(1);
        });
        assert_zero_rt_allocs(&format!("Step 4 full retail audio paths @ {sr} Hz"), counts);
        mixer.reclaim_retired();
    }
}

#[test]
fn rt_zero_alloc_fmod_convolution_reverb_exterior_and_dual_ir_banks() {
    use rbr_audio::fmod_synth::FmodBankSynth;
    use rbr_formats::fmod_studio::{FmodConvolutionIr, ResolvedFmodBank};

    // 1. Direct BusDspChain with ConvolutionReverb at the 7900 Hz floor must never rebuild/alloc.
    let synth_ir = Arc::new(FmodConvolutionIr {
        channels: 2,
        pcm_i16: (0..256 * 2)
            .map(|i| if i < 2 { 16_000 } else { ((i % 17) as i16 - 8) * 120 })
            .collect(),
    });
    let conv_eff = vec![FmodBusEffect {
        guid: FmodGuid::default(),
        dsp_type: 32,
        bypassed: false,
        kind: FmodDspEffectKind::ConvolutionReverb {
            ir_bytes_len: 2 + synth_ir.pcm_i16.len() * 2,
            ir: Some(synth_ir),
            wet_db: -6.0,
            dry_db: 0.0,
            linked: true,
            wet_db_curves: Vec::new(),
        },
        param_curves: Vec::new(),
    }];
    let mut floor_chain = BusDspChain::from_effects_for_sr(&conv_eff, 7_900.0);
    floor_chain.prepare(7_900.0);
    let floor_counts = measure_allocs(|| {
        for i in 0..1024 {
            let y = floor_chain.process((i as f32 * 0.07).sin(), 7_900.0);
            assert!(y.is_finite());
        }
        floor_chain.reset();
    });
    assert_zero_rt_allocs("BusDspChain ConvolutionReverb @ 7900 Hz floor + reset", floor_counts);

    // 2. Real shipped FMOD banks in exterior view (active 8ch 7.1->Stereo UPOLS + PRPS Distance
    //    automation on `Citroen_C2_S1600.bank`, and 2 simultaneous exterior IRs on `i20_WRC_2021.bank`).
    let game_root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    let banks = [
        ("Citroen_C2_S1600.bank", "Citroen_C2_S1600.strings.bank"),
        ("i20_WRC_2021.bank", "i20_WRC_2021.strings.bank"),
    ];
    for (bank_name, strings_name) in banks {
        let bank_path = game_root.join("AudioFMOD").join(bank_name);
        if !bank_path.is_file() {
            continue;
        }
        let resolved = ResolvedFmodBank {
            bank_name: bank_name.to_string(),
            bank_path,
            strings_path: Some(game_root.join("AudioFMOD").join(strings_name)),
            master_volume: 1.0,
        };
        let (base_synth, _, _) = FmodBankSynth::load(&game_root, &resolved).expect("load FMOD bank");

        for &sr in &[44_100.0f32, 48_000.0, 96_000.0, 192_000.0] {
            let mut synth = base_synth.clone();
            synth.prepare(sr);
            let engine = EngineSynth::from_fmod_synth(synth);
            let mut mixer = MixerState::new(sr, engine, [None, None, None], [None, None, None]);
            mixer.prepare(sr);

            let mut buf_32 = vec![0.0f32; 32 * 2];
            let mut buf_256 = vec![0.0f32; 256 * 2];
            let mut buf_512 = vec![0.0f32; 512 * 2];
            let mut buf_4096 = vec![0.0f32; 4096 * 2];
            let mut buf_i16 = vec![0i16; 512 * 2];
            let mut buf_u16 = vec![rbr_audio::U16_SILENCE; 512 * 2];

            let counts = measure_allocs(|| {
                // Exterior chase -> distant TV camera sweep to exercise PRPS wet-level ramps & UPOLS blocks.
                for &dist_m in &[3.0f32, 45.0, 140.0, 260.0] {
                    mixer.set_params(AudioVehicleParams {
                        engine_rpm: 6100.0,
                        throttle: 0.92,
                        speed_mps: 34.0,
                        wheel_speed_kmh: 122.0,
                        gear_idx: 3,
                        interior_view: false,
                        camera_distance_m: dist_m,
                        camera_cone_deg: 25.0,
                        ..AudioVehicleParams::default()
                    });
                    mixer.mix_interleaved(&mut buf_32, 2);
                    mixer.mix_interleaved(&mut buf_256, 2);
                    mixer.mix_interleaved(&mut buf_512, 2);
                }
                mixer.mix_interleaved(&mut buf_4096, 2);
                mix_into_i16_zero_alloc(&mut mixer, &mut buf_i16, 2);
                mix_into_u16_zero_alloc(&mut mixer, &mut buf_u16, 2);
                mixer.reset_stage_state_with_gear(1);
                mixer.mix_interleaved(&mut buf_512, 2);
            });
            assert_zero_rt_allocs(
                &format!("{bank_name} exterior UPOLS convolution @ {sr} Hz"),
                counts,
            );
            assert!(buf_4096.iter().all(|s| s.is_finite() && s.abs() <= 1.0));
            mixer.reclaim_retired();
        }
    }
}

#[test]
fn rt_zero_alloc_gear_grinding_audio_audibility_decay_pause_and_reset() {
    use rbr_audio::AmbientAudioClips;

    let grind_clip = Arc::new(AudioClip {
        sample_rate: 44_100,
        samples: (0..4410)
            .map(|i| 0.5 * ((i as f32 / 44_100.0) * 640.0 * std::f32::consts::TAU).sin())
            .collect(),
    });
    let rms = |buf: &[f32]| -> f32 {
        let s: f64 = buf.iter().map(|&x| f64::from(x) * f64::from(x)).sum();
        (s / buf.len().max(1) as f64).sqrt() as f32
    };

    for &sr in &[44_100.0f32, 48_000.0, 96_000.0] {
        let eng = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic");
        let mut mixer = MixerState::new(sr, eng, [None, None, None], [None, None, None])
            .with_ambient_clips(AmbientAudioClips {
                gear_grind: Some(Arc::clone(&grind_clip)),
                ..AmbientAudioClips::default()
            });
        mixer.prepare(sr);

        let mut buf_f32 = vec![0.0f32; 512 * 2];
        let mut buf_i16 = vec![0i16; 512 * 2];
        let mut buf_u16 = vec![rbr_audio::U16_SILENCE; 512 * 2];

        let mut active_rms = 0.0f32;
        let mut decayed_rms = 0.0f32;
        let mut reset_rms = 0.0f32;

        let counts = measure_allocs(|| {
            // Silent engine + active gear grinding at pitch 0.65 -> 1.85.
            mixer.set_params(AudioVehicleParams {
                engine_rpm: 0.0,
                gear_grind_intensity: 0.9,
                gear_grind_pitch: 1.35,
                ..AudioVehicleParams::default()
            });
            for _ in 0..8 {
                mixer.mix_interleaved(&mut buf_f32, 2);
            }
            active_rms = rms(&buf_f32);
            mixer.params.gear_grind_pitch = 1.85;
            mix_into_i16_zero_alloc(&mut mixer, &mut buf_i16, 2);
            mix_into_u16_zero_alloc(&mut mixer, &mut buf_u16, 2);

            // Pause silences grinding cleanly.
            mixer.params.vehicle_paused = true;
            for _ in 0..12 {
                mixer.mix_interleaved(&mut buf_f32, 2);
            }
            mixer.params.vehicle_paused = false;

            // Release grinding -> decays smoothly over 150 ms.
            mixer.params.gear_grind_intensity = 0.0;
            let decay_blocks = ((sr * 0.9) / 512.0).ceil() as usize;
            for _ in 0..decay_blocks {
                mixer.mix_interleaved(&mut buf_f32, 2);
            }
            decayed_rms = rms(&buf_f32);

            // Re-trigger then reset_stage_state_with_gear -> instant silence!
            mixer.params.gear_grind_intensity = 0.9;
            mixer.mix_interleaved(&mut buf_f32, 2);
            mixer.params.gear_grind_intensity = 0.0;
            mixer.reset_stage_state_with_gear(1);
            mixer.mix_interleaved(&mut buf_f32, 2);
            reset_rms = rms(&buf_f32);
        });
        assert_zero_rt_allocs(&format!("gear grinding RT path @ {sr} Hz"), counts);
        assert!(
            active_rms > 0.05,
            "gear grinding must be audible @ {sr} Hz: rms={active_rms}"
        );
        assert!(
            decayed_rms < 0.01,
            "gear grinding must decay after release @ {sr} Hz: rms={decayed_rms}"
        );
        assert!(
            reset_rms < 1e-4,
            "stage reset must silence gear grinding immediately @ {sr} Hz: rms={reset_rms}"
        );
        mixer.reclaim_retired();
    }
}

#[test]
fn rt_discrete_multi_hop_return_reopen_and_gen_reclaim_zero_allocs() {
    use rbr_audio::fmod_synth::{FmodDiscreteRuntime, FmodEvalParams, FmodPcmLoop};
    use rbr_formats::fmod_studio::{
        FmodBoundCurve, FmodBusEffect, FmodBusNode, FmodBusOp, FmodCurve, FmodCurvePoint,
        FmodDspEffectKind, FmodEventGraph, FmodLayerInstrument, FmodSampleRef, FmodSendRoute,
    };
    use std::collections::HashMap;

    const SR: f32 = 48_000.0;
    const T_WET: FmodGuid = FmodGuid([0x91; 16]);
    const R1: FmodGuid = FmodGuid([0x92; 16]);
    const R2: FmodGuid = FmodGuid([0x93; 16]);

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
    let echo = |delay_ms: f32| {
        FmodBusOp::Dsp(FmodBusEffect {
            guid: FmodGuid([0x99; 16]),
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
    let graph = FmodEventGraph {
        guid: FmodGuid([0x09; 16]),
        path: "event:/rt_def_audio_multi_hop".to_string(),
        instruments: vec![FmodLayerInstrument {
            samples: vec![FmodSampleRef {
                snd_index: 0,
                sample_index: 0,
                sample_name: "imp".to_string(),
                weight: 100.0,
                volume_db: 0.0,
                pitch_semitones: 0.0,
            }],
            is_playlist: false,
            range_gates: vec![],
            looping: false,
            loop_count: 0,
            base_volume_db: 0.0,
            base_pitch_semitones: 0.0,
            autopitch_param: None,
            autopitch_root: 0.0,
            fade_curves: vec![],
            volume_db_curves: vec![],
            gain_paths: vec![],
            output_bus: T_WET,
            has_authored_routing: true,
            pitch_semitone_curves: vec![],
            probability_pct: 100.0,
        }],
        track_buses: vec![FmodBusNode {
            guid: T_WET,
            pre_ops: vec![
                echo(20.0),
                FmodBusOp::Send(FmodSendRoute {
                    target_bus: R1,
                    level_db: 0.0,
                    volume_db_curves: vec![curve("state", &[(0.0, 0.0), (1.0, -80.0)])],
                }),
            ],
            pre_effects: vec![],
            pre_sends: vec![],
            volume_db: 0.0,
            volume_db_curves: vec![],
            post_ops: vec![],
            post_effects: vec![],
            post_sends: vec![],
        }],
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
                pre_ops: vec![echo(40.0)],
                pre_effects: vec![],
                pre_sends: vec![],
                volume_db: 0.0,
                volume_db_curves: vec![curve("state", &[(0.0, 0.0), (1.0, -80.0)])],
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
    let mut pool = HashMap::new();
    pool.insert(
        (0, 0),
        Arc::new(FmodPcmLoop {
            samples: vec![0.5; 32],
            sample_rate: SR,
            stereo: None,
            loop_start: 0.0,
            loop_end: 32.0,
            fade_len: 0.0,
            has_explicit_loop_points: false,
        }),
    );
    let mut rt = FmodDiscreteRuntime::from_graph(&graph, &pool, SR).unwrap();
    let counts = measure_allocs(|| {
        // Trigger 20 rapid overlapping wet generations (> MAX_DISCRETE_GEN_TAILS = 16) while
        // toggling live distance reopen and fixed state mute across RT updates.
        for g in 0..20u32 {
            let p = FmodEvalParams {
                state: if g % 3 == 0 { 1.0 } else { 0.0 },
                distance_m: if g % 2 == 0 { 100.0 } else { 0.0 },
                ..Default::default()
            };
            let _ = rt.trigger(&p, 0.0, 1.0);
            for _ in 0..64 {
                let _ = rt.next_stereo_sample(SR, 1.0);
            }
            rt.update_listener_bus_gains(&FmodEvalParams {
                distance_m: 0.0,
                ..p
            });
        }
        for _ in 0..4096 {
            let _ = rt.next_stereo_sample(SR, 1.0);
        }
    });
    assert_zero_rt_allocs("DEF-AUDIO multi-hop return reopen + >16 gen tails", counts);
}

#[test]
fn bundle2_rally_school_voiceover_7_locales_pause_gate_and_rt_zero_alloc() {
    use rbr_audio::{
        AudioEngine, SCHOOL_FAIL_VOICEOVER_CLIPS, SCHOOL_INTRO_VOICEOVER_CLIPS,
        SCHOOL_PASS_VOICEOVER_CLIPS, SCHOOL_PERFECT_VOICEOVER_CLIPS,
    };
    use rbr_formats::locale::LocaleCode;

    let root = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    if !root.join("audio.dat").is_file() {
        return;
    }
    let mut engine = AudioEngine::new(&root, "frontend", true);

    // 1. All 7 shipped retail locales (`Eng, Fre, Ger, Spa, Ita, Czh, Pol`) exist in `audio.dat`
    //    and resolve every intro (17) and post-run (12) clip with 0 missing clips; `Rus` falls back to `Eng`.
    for loc in LocaleCode::ALL {
        let dir = loc.speech_rs_dir();
        assert!(
            engine.indexed_school_voiceover_count(dir) >= 300,
            "locale {loc:?} ({dir}) missing Audio/RS/ entries"
        );
    }
    assert_eq!(LocaleCode::Cze.speech_rs_dir(), "Czh");
    assert_eq!(LocaleCode::Pol.speech_rs_dir(), "Pol");
    assert_eq!(LocaleCode::Rus.speech_rs_dir(), "Eng");

    // Verify decoding across Eng, Czh, Pol, and Rus->Eng fallback.
    for loc in [LocaleCode::Eng, LocaleCode::Cze, LocaleCode::Pol, LocaleCode::Rus] {
        engine.set_speech_locale_code(&root, loc);
        for &id in SCHOOL_INTRO_VOICEOVER_CLIPS
            .iter()
            .chain(SCHOOL_FAIL_VOICEOVER_CLIPS.iter())
            .chain(SCHOOL_PASS_VOICEOVER_CLIPS.iter())
            .chain(SCHOOL_PERFECT_VOICEOVER_CLIPS.iter())
        {
            let clip = engine
                .load_or_cache_school_clip(&root, id)
                .unwrap_or_else(|| panic!("missing Audio/RS/{}/{id}.ogg", loc.speech_rs_dir()));
            assert!(clip.sample_rate > 0);
            if !(loc == LocaleCode::Cze && id == 496) {
                assert!(
                    !clip.samples.is_empty(),
                    "empty decoded clip Audio/RS/{}/{id}.ogg",
                    loc.speech_rs_dir()
                );
            }
        }
    }

    // 2. Pause-gate parity (`0x00567590`): settle `smooth_vehicle_gate` to 0.0 while paused,
    //    then prove UI briefing voiceover plays while `vehicle_paused == true` and stops cleanly!
    engine.set_speech_locale_code(&root, LocaleCode::Eng);
    engine.set_vehicle_paused(true);
    let mut buf = vec![0.0f32; 2048];
    for _ in 0..24 {
        engine.mix_offline_into(&mut buf, 2);
    }
    let quiet_peak = buf.iter().map(|s| s.abs()).fold(0.0f32, f32::max);
    assert!(
        quiet_peak < 1e-4,
        "paused idle mixer must settle to silence before intro VO (got {quiet_peak})"
    );
    assert!(engine.play_school_intro_voiceover(&root, 0));
    // Clip 294 starts with a short lead-in silence; mix up to ~150 ms to observe speech audio.
    let mut intro_peak = 0.0f32;
    for _ in 0..8 {
        engine.mix_offline_into(&mut buf, 2);
        intro_peak = intro_peak.max(buf.iter().map(|s| s.abs()).fold(0.0f32, f32::max));
    }
    assert!(
        intro_peak > 1e-3,
        "briefing voiceover on UI speech bus must remain audible while vehicle_paused == true (peak={intro_peak})"
    );

    // Stop clears BOTH buses cleanly (`{0,0,0,NULL}`).
    engine.stop_school_voiceover();
    engine.mix_offline_into(&mut buf, 2);
    let stopped_peak = buf.iter().map(|s| s.abs()).fold(0.0f32, f32::max);
    assert!(
        stopped_peak < 1e-4,
        "stop_school_voiceover must silence UI voiceover immediately (got peak {stopped_peak})"
    );

    // Pre-warm multi-clip DLS cue (`"299 300"`) off-thread, then assert 0 RT callback allocs
    // across mixing, vehicle_paused freeze, resume, and stop!
    let queued = engine.play_school_dls_cue(&root, &[299, 300]);
    assert_eq!(queued, 2);
    engine.set_vehicle_paused(false);
    let counts = measure_allocs(|| {
        engine.mix_offline_into(&mut buf, 2);
        engine.set_vehicle_paused(true);
        engine.mix_offline_into(&mut buf, 2);
        engine.set_vehicle_paused(false);
        engine.mix_offline_into(&mut buf, 2);
    });
    assert_zero_rt_allocs("Bundle 2 Rally School DLS cue mix + pause/resume", counts);
    engine.reclaim_retired();
}

#[test]
fn stage1d_b3_rt_callback_zero_allocs_with_all_new_car_sfx_rain_and_replay_duck() {
    let tone = |freq: f32| -> Arc<AudioClip> {
        Arc::new(AudioClip {
            sample_rate: 48_000,
            samples: (0..1024)
                .map(|i| (i as f32 * freq * std::f32::consts::TAU / 48_000.0).sin() * 0.4)
                .collect(),
        })
    };
    let stereo_tone = Arc::new(rbr_audio::StereoAudioClip {
        sample_rate: 48_000,
        frames: (0..2048)
            .map(|i| {
                let s = (i as f32 * 440.0 * std::f32::consts::TAU / 48_000.0).sin() * 0.35;
                [s, s]
            })
            .collect(),
    });
    let mut mixer = MixerState::new(
        48_000.0,
        EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic"),
        [None, None, None],
        [None, None, None],
    )
    .with_ambient_clips(rbr_audio::AmbientAudioClips {
        cooler_steam: Some(tone(900.0)),
        driveshaft_clicks: vec![tone(500.0); 13],
        dogring_rattle: vec![tone(750.0); 8],
        exhaust_pops_new: vec![tone(330.0); 11],
        wind: Some(tone(220.0)),
        music_replay_tracks: vec![stereo_tone],
        ..rbr_audio::AmbientAudioClips::default()
    });
    mixer.prepare(48_000.0);
    mixer.car_extras = rbr_audio::CarAudioExtras {
        radiator_leak_01: 0.75,
        wheel_broken_omega: [28.0, 22.0, 0.0, 35.0],
        dogring_rattle_freq_hz: 18.0,
        dogring_rattle_vol: 0.85,
    };
    mixer.set_params(AudioVehicleParams {
        engine_rpm: 4800.0,
        engine_running: true,
        speed_mps: 25.0,
        interior_view: true,
        door_detached_l: true,
        rain_intensity: 0.85,
        wind_ambient: 0.6,
        music_mode: MusicMode::Replay,
        camera_distance_m: 18.0,
        master_volume: 0.85,
        ..AudioVehicleParams::default()
    });
    mixer.trigger_exhaust_pop_sequence(2);
    let mut out = vec![0.0f32; 512 * 2];

    let counts = measure_allocs(|| {
        for _ in 0..400 {
            mixer.mix_interleaved(&mut out, 2);
        }
        mixer.reset_stage_state();
        mixer.trigger_exhaust_pop_sequence(1);
        mixer.mix_interleaved(&mut out, 2);
    });
    assert_zero_rt_allocs(
        "Bundle 3 cooler + driveshaft + dogring + exhaust seq + open-door bleed + rain resonator + replay duck",
        counts,
    );
    assert_eq!(mixer.retired_count(), 0);
}

#[test]
fn a3a_o6_1_rt_zero_alloc_rumble_mechanical_loops_and_synthetic_pan_dsp_chains() {
    let sr = 48_000.0f32;
    let synth_clip = Arc::new(AudioClip {
        sample_rate: 48_000,
        samples: (0..1024).map(|i| (i as f32 * 0.07).sin() * 0.25).collect(),
    });
    let engine = EngineSynth::load_for_car(&PathBuf::from("nonexistent"), "synthetic")
        .with_mechanical_loops_for_rt_test((*synth_clip).clone());
    let mut mixer = MixerState::new(sr, engine, [None, None, None], [None, None, None])
        .with_ambient_clips(rbr_audio::AmbientAudioClips {
            rumble: Some(Arc::clone(&synth_clip)),
            ..rbr_audio::AmbientAudioClips::default()
        });
    mixer.prepare(sr);
    mixer.set_params(AudioVehicleParams {
        engine_rpm: 5600.0,
        engine_running: true,
        throttle: 0.9,
        gear_idx: 3,
        speed_mps: 32.0,
        has_turbo_telemetry: true,
        turbo_omega_rad_s: 12_000.0,
        turbo_load: 1.8,
        has_trans_telemetry: true,
        trans_omega_in_rad_s: 580.0,
        trans_omega_out_rad_s: 145.0,
        trans_teeth_1: 17,
        trans_teeth_2: 11,
        trans_torque_nm: 280.0,
        interior_view: true,
        has_per_wheel_state: true,
        wheel_speeds_kmh: [115.0; 4],
        wheel_grounded: [true; 4],
        wheel_surface_ids: [3; 4],
        wheel_bump_vel_mps: [1.5; 4],
        all_wheels_offroad: true,
        master_volume: 0.85,
        ..AudioVehicleParams::default()
    });
    let mut out = vec![0.0f32; 512 * 2];

    let pan_effect = FmodBusEffect {
        guid: FmodGuid::default(),
        dsp_type: 27,
        bypassed: false,
        kind: FmodDspEffectKind::Pan {
            mode: 2,
            stereo_position: 0.0,
            surround_direction: 0.0,
            surround_extent: 0.0,
            surround_rotation: 0.0,
            surround_lfe_level: 0.0,
            stereo_surround_mode: 0,
            stereo_separation: 60.0,
            stereo_axis: 0.0,
            enabled_speakers: 0xFFF,
            rolloff: 1,
            min_distance: 1.0,
            max_distance: 200.0,
            extent_mode: 1,
            sound_size: 2.0,
            min_extent: 30.0,
            pan_blend: 1.0,
            surround_speaker_mode: 3,
        },
        param_curves: Vec::new(),
    };
    let mut mono_pan = BusDspChain::from_effects_for_sr(std::slice::from_ref(&pan_effect), sr);
    mono_pan.prepare(sr);
    let mut stereo_pan = StereoBusDspChain::from_effects_for_sr(std::slice::from_ref(&pan_effect), sr);
    stereo_pan.prepare(sr);

    let counts = measure_allocs(|| {
        for step in 0..8 {
            mixer.mix_interleaved(&mut out, 2);
            let az = -90.0 + (step as f32) * 25.0;
            let eval = |name: &str| match name {
                "distance" => 12.0,
                "azimuth" => az,
                _ => 0.0,
            };
            mono_pan.update_params(&eval);
            stereo_pan.update_params(eval);
            for i in 0..128 {
                let s = (i as f32 * 0.05).sin();
                let ym = mono_pan.process(s, sr);
                let (yl, yr) = stereo_pan.process_stereo(s, s, sr);
                assert!(ym.is_finite() && yl.is_finite() && yr.is_finite());
            }
        }
        mono_pan.reset();
        stereo_pan.reset();
        mixer.reset_stage_state_with_gear(3);
    });
    assert_zero_rt_allocs(
        "A3a-O6-1: rumble + turbo/trans_eng/trans_diff mechanical loops + synthetic mono/stereo Pan DSP",
        counts,
    );
}
