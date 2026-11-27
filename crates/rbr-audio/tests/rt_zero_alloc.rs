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
use std::sync::Arc;

use rbr_audio::decoder::{AudioClip, decode_ogg};
use rbr_audio::dsp::BusDspChain;
use rbr_audio::engine_synth::EngineSynth;
use rbr_audio::mixer::{AudioVehicleParams, MixerState, MusicMode, VoiceBus};
use rbr_audio::{
    AudioEngine, MAX_COMMANDS_PER_BLOCK, MAX_PENDING_COMMANDS, mix_into_i16_zero_alloc,
    mix_into_u16_zero_alloc,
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
        COUNTING.with(|c| {
            if c.get() {
                ALLOCS.with(|a| a.set(a.get() + 1));
                ALLOC_BYTES.with(|b| b.set(b.get() + layout.size()));
            }
        });
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        COUNTING.with(|c| {
            if c.get() {
                DEALLOCS.with(|d| d.set(d.get() + 1));
            }
        });
        unsafe { System.dealloc(ptr, layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        COUNTING.with(|c| {
            if c.get() {
                REALLOCS.with(|r| r.set(r.get() + 1));
                ALLOC_BYTES.with(|b| b.set(b.get() + new_size));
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
